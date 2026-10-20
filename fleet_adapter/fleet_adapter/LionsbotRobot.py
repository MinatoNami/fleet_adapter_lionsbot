import math
import os
import threading
import time
import uuid

import numpy as np
import rclpy
import rmf_adapter.easy_full_control as rmf_easy
import requests

from .enums.enums import CommandResult
from .enums.enums import CommandKind
from .enums.enums import CommandState
from .enums.enums import OperationStatus
from .enums.enums import RobotRuntimeStatusText
from .enums.enums import LocalizeResult
from .CommandHandle import CommandHandle
from .models.DockProcessContent import DockProcessContent
from .RobotClientAPI import RobotAPI
from .utils.Coordinate import LionsbotCoord
from .utils.Coordinate import RmfCoord
from .utils.MapTransform import MapTransform

class LionsbotRobot:
    def __init__(
        self,
        name: str,
        fleet_name: str,
        config: dict,
        rmf_config: dict,
        node,
        nav_graph,
        transforms: dict[str, MapTransform],
        map_name: str,
        robot_map_names: dict[str, str],
        position: RmfCoord,
        configuration,
        dock_paths: dict,
        api: RobotAPI,
        robot_map_levels: dict[str, str] | None = None,
        rmf_name: str | None = None,
        lift_monitor=None,
    ):
        # `name` is the LionsBot encoding ID used for every cloud API call.
        # `rmf_name` is what RMF is told, which must be a valid ROS topic
        # segment; they differ whenever the vendor ID contains a hyphen.
        self.name = name
        self.rmf_name = rmf_name or name
        self.fleet_name = fleet_name
        self.config = config
        self.rmf_config = rmf_config
        self.node = node
        self.graph = nav_graph
        self.transforms = transforms
        self.lift_monitor = lift_monitor
        self.map_name = map_name
        self.robot_map_names = robot_map_names
        self.robot_map_levels = robot_map_levels or {}
        self.position = position
        self.configuration = configuration
        self.dock_paths = dock_paths
        self.api = api

        self.update_handle = None
        self.battery_soc = 0.0
        self._lock = threading.Lock()
        self._alert_lock = threading.Lock()
        self._pending_dock_destinations = {}
        navigation_config = (
            self.config.get('robot_config', {}).get('navigation')
            or self.config.get('navigation', {})
        )
        if 'xy_goal_tolerance' not in navigation_config:
            raise KeyError(
                f'Missing navigation.xy_goal_tolerance for robot '
                f'[{self.name}]')
        self.navigation_max_retries = int(
            navigation_config.get('max_retries', 3))
        self.timeout_grace_sec = float(navigation_config.get(
            'timeout_grace_sec', 60))
        self.max_timeout_sec = float(navigation_config.get(
            'max_timeout_sec', 300))
        self.docked_not_charging_grace_sec = 5
        cleaning_config = (
            self.config.get('robot_config', {}).get('cleaning')
            or self.config.get('cleaning', {})
        )
        # Optional floor, in percent, below which a clean the robot calls a
        # success is failed here instead. 0 (the default) trusts the robot's
        # success flag: the coverage it reports goes into the task log as
        # `coverage=<n>%` and whoever dispatched the clean judges it.
        self.clean_min_coverage_percent = float(
            cleaning_config.get('min_coverage_percent', 0))
        localization_config = (
            self.config.get('robot_config', {}).get('localization')
            or self.config.get('localization', {})
        )
        # Heading sweep for the hot-localize that follows a lift ride. Set
        # sweep_steps to 0 to disable it and keep the old single-attempt
        # behaviour.
        self.localize_sweep_steps = int(
            localization_config.get('sweep_steps', 8))
        self.localize_sweep_after_attempts = int(
            localization_config.get('sweep_after_attempts', 2))
        self.localize_sweep_delay_sec = float(
            localization_config.get('sweep_delay_sec', 1.0))
        self.localize_min_confidence = float(
            localization_config.get('min_confidence',
                                    RobotAPI.LOCALIZE_MIN_CONFIDENCE))
        # How often to confirm the robot is still on the map this adapter
        # thinks it is, on top of the check after every relocalisation. Each
        # check is one GET against the account's 100 requests/minute. Set to 0
        # to check only after relocalisation.
        self.map_check_interval_sec = float(
            localization_config.get('map_check_interval_sec', 30.0))
        # Held for the whole of a map switch this adapter makes, so the map
        # watcher never "corrects" a level mid-switch to the map being left.
        self._map_lock = threading.Lock()
        self._map_check_pending = False
        self._map_check_thread = None
        self._last_map_check = time.monotonic()
        self._last_localized = None
        self._last_unmatched_map = None
        # float(navigation_config.get(
        #     'timeout_grace_sec', 60))
        self._docked_not_charging_since = None
        self._docked_not_charging_alert_sent = False
        self.rmf_web_alerts_url = os.environ.get(
            'RMF_WEB_ALERTS_URL',
            'http://127.0.0.1:8000/alerts/request')
        self.rmf_web_api_token = os.environ.get('RMF_WEB_API_TOKEN')
        self.api.set_xy_goal_tolerance(
            self.name,
            float(navigation_config.get(
                'xy_goal_tolerance')))

        self.charger_waypoint_index = None
        charger_waypoint = self.rmf_config.get('charger', {}).get('waypoint')
        if charger_waypoint is not None:
            waypoint = self.graph.find_waypoint(charger_waypoint)
            if waypoint is not None:
                self.charger_waypoint_index = waypoint.index
                self.rmf_config.setdefault(
                    'charger', {})['waypoint'] = charger_waypoint

        self.command_handle = CommandHandle(
            name=self.name,
            logger=self.node.get_logger(),
            run_command=self._run_command_event,
            stop_robot=self._stop_robot_until_success,
            wait_for_robot_terminal=self._wait_for_robot_terminal,
            timeout_grace_sec=self.timeout_grace_sec,
            max_timeout_sec=self.max_timeout_sec,
            abort_task=self._abort_rmf_task,
        )

    def _robot_map_name(self, rmf_level: str) -> str:
        return self.robot_map_names.get(rmf_level, rmf_level)

    def _robot_map_level(self, rmf_level: str):
        if rmf_level in self.robot_map_levels:
            return self.robot_map_levels[rmf_level]
        return rmf_level

    @staticmethod
    def rmf_levels_for_robot_map(
            rmf_levels,
            robot_map_names: dict,
            robot_map_levels: dict,
            map_name: str,
            map_level) -> list[str]:
        '''Every RMF level whose robot map is (map_name, map_level).

        More than one match is normal when several RMF levels share one SLAM
        map; the caller decides what that means.
        '''
        wanted_level = RobotAPI._normalize_map_level(map_level)
        return [
            level for level in rmf_levels
            if robot_map_names.get(level, level) == map_name
            and RobotAPI._normalize_map_level(
                robot_map_levels.get(level, level)) == wanted_level
        ]

    def _watch_robot_map(self):
        '''Schedule a check of the robot's real map when it may have changed.

        The adapter only ever changed its level after a lift ride, so a robot
        relocalised onto another floor by hand stayed on the old level: RMF
        planned from the wrong floor and every P2P landed on the wrong map.
        '''
        robot_status = self.api.get_robot_status(self.name)
        localized = None
        if isinstance(robot_status, dict):
            localized = robot_status.get('localized')

        now = time.monotonic()
        if localized is True and self._last_localized is not True:
            self._map_check_pending = True
        if localized is not None:
            self._last_localized = localized
        if self.map_check_interval_sec > 0 and \
                now - self._last_map_check >= self.map_check_interval_sec:
            self._map_check_pending = True

        # An unlocalized robot has no map worth adopting yet; the rising edge
        # will bring us back here once it does.
        if not self._map_check_pending or localized is not True:
            return
        if self._map_check_thread is not None and \
                self._map_check_thread.is_alive():
            return

        self._map_check_pending = False
        self._last_map_check = now
        # Off the update thread: this is an HTTP round trip.
        self._map_check_thread = threading.Thread(
            target=self._reconcile_robot_map,
            name=f'map-check-{self.name}',
            daemon=True)
        self._map_check_thread.start()

    def _reconcile_robot_map(self):
        '''Adopt the RMF level of the map the robot is actually on.'''
        if not self._map_lock.acquire(blocking=False):
            # A map switch is in flight and will set the level itself; look
            # again once it is done.
            self._map_check_pending = True
            return

        try:
            robot_map = self.api.get_current_map(self.name)
            if robot_map is None:
                return

            map_name = robot_map.get('name')
            map_level = RobotAPI.map_level(robot_map)
            levels = self.rmf_levels_for_robot_map(
                self.transforms.keys(),
                self.robot_map_names,
                self.robot_map_levels,
                map_name,
                map_level)
            if self.map_name in levels:
                self._last_unmatched_map = None
                return

            if len(levels) != 1:
                if self._last_unmatched_map != (map_name, map_level):
                    self._last_unmatched_map = (map_name, map_level)
                    self.node.get_logger().error(
                        f'Robot [{self.name}] is on robot map [{map_name}] '
                        f'level [{map_level}], but RMF has it on '
                        f'[{self.map_name}]. That map matches RMF levels '
                        f'{levels}, so the adapter cannot tell which level to '
                        'move it to. Add it to robot_maps in the fleet config '
                        '(with a map_transform), or relocalise the robot on '
                        f'[{self._robot_map_name(self.map_name)}].')
                return

            previous_level = self.map_name
            self.map_name = levels[0]
            self.api.robot_current_map[self.name] = map_name
            self._last_unmatched_map = None
        finally:
            self._map_lock.release()

        message = (
            f'Robot [{self.name}] is on robot map [{map_name}] level '
            f'[{map_level}], not on RMF level [{previous_level}] as the adapter '
            f'believed -- it was probably relocalised by hand. Moved it to RMF '
            f'level [{levels[0]}].')
        self.node.get_logger().warning(message)

        # Whatever is running was planned from the wrong floor and is sending
        # coordinates for the wrong map. Fail it so RMF replans from here.
        execution = self.command_handle.active_execution()
        if execution is not None:
            self._fail_execution(
                execution,
                f'{message} Abandoning the current command so RMF can replan.')

    def make_callbacks(self):
        return rmf_easy.RobotCallbacks(
            lambda destination, execution: self.navigate(
                destination, execution
            ),
            lambda activity: self.stop(activity),
            lambda category, description, execution: self.execute_action(
                category, description, execution
            ),
        )

    def get_position(self) -> RmfCoord:
        position = self.api.position(self.name)
        if position is None:
            self.node.get_logger().error(
                f'Unable to retrieve live position from robot [{self.name}]')
            return self.position

        transform = self.transforms.get(self.map_name)
        if transform is None:
            self.node.get_logger().error(
                f'Missing map transform for [{self.map_name}]')
            return self.position

        return transform.robot_to_rmf_meters(robot_coord=position)

    def get_battery_soc(self) -> float:
        battery_soc = self.api.battery_soc(self.name)
        if battery_soc is None:
            self.node.get_logger().error(
                f'Unable to retrieve battery data from robot [{self.name}]')
            return self.battery_soc
        return battery_soc

    def make_state(self):
        self.position = self.get_position()
        self.battery_soc = self.get_battery_soc()
        yaw = self.position.orientation_radians
        if yaw is None:
            yaw = 0.0

        return rmf_easy.RobotState(
            self.map_name,
            np.array([self.position.x, self.position.y, yaw],
                     dtype=np.float64),
            self.battery_soc,
        )

    def update(self):
        if self.update_handle is None:
            return

        self._monitor_docked_not_charging()
        self._watch_robot_map()

        execution = self.command_handle.active_execution()
        activity_identifier = (
            execution.identifier if execution is not None else None)

        self.update_handle.update(self.make_state(), activity_identifier)

    def _monitor_docked_not_charging(self):
        """Post one RMF Web alert for each docked/non-charging incident."""
        robot_status = self.api.get_robot_status(self.name)
        if not isinstance(robot_status, dict):
            return

        is_docked = (
            robot_status.get('status') == RobotRuntimeStatusText.DOCKED.value)
        is_charging = robot_status.get('charging') is True
        problem_present = is_docked and not is_charging
        now = time.monotonic()

        with self._alert_lock:
            if not problem_present:
                self._docked_not_charging_since = None
                self._docked_not_charging_alert_sent = False
                return

            if self._docked_not_charging_since is None:
                self._docked_not_charging_since = now
                return

            elapsed_sec = now - self._docked_not_charging_since
            if elapsed_sec < self.docked_not_charging_grace_sec or \
                    self._docked_not_charging_alert_sent:
                return

            self._docked_not_charging_alert_sent = True
            self.node.get_logger().warning(
                f'Robot [{self.name}] has been docked for '
                f'{elapsed_sec:.0f}s but is not charging')
            self._send_docked_not_charging_alert(elapsed_sec, robot_status)

    def _send_docked_not_charging_alert(self, elapsed_sec, robot_status):
        if not self.rmf_web_api_token:
            self.node.get_logger().error(
                'Cannot create RMF Web alert [docked_not_charging] for '
                f'[{self.name}]: RMF_WEB_API_TOKEN is not configured')
            return

        payload = {
            'id': f'docked-not-charging-{self.name}-{uuid.uuid4()}',
            'unix_millis_alert_time': int(time.time() * 1000),
            'title': 'Robot docked but not charging',
            'subtitle': f'{self.fleet_name}/{self.name}',
            'message': (
                f'Robot [{self.name}] has reported Docked for '
                f'{elapsed_sec:.0f}s but is not charging.'),
            'display': True,
            'tier': 'warning',
            'responses_available': ['Acknowledge'],
            'alert_parameters': [
                {'name': 'robot', 'value': self.name},
                {'name': 'fleet', 'value': self.fleet_name},
                {'name': 'vendor_status', 'value': str(robot_status.get('status'))},
                {'name': 'charging', 'value': str(robot_status.get('charging'))},
            ],
            'task_id': None,
        }
        headers = {'Authorization': f'Bearer {self.rmf_web_api_token}'}

        try:
            response = requests.post(
                self.rmf_web_alerts_url,
                headers=headers,
                json=payload,
                timeout=5.0)
            response.raise_for_status()
        except requests.RequestException as error:
            self.node.get_logger().error(
                'Failed to create RMF Web alert [docked_not_charging] for '
                f'[{self.name}]: {error!r}')
            return

        self.node.get_logger().warning(
            f'Created RMF Web alert [docked_not_charging] for '
            f'robot [{self.name}]')

    def navigate(self, destination, execution):
        in_lift = None
        try:
            in_lift = destination.inside_lift
        except AttributeError:
            pass
        lift_note = f' inside lift [{in_lift.name}]' if in_lift else ''

        self.node.get_logger().info(
            f'RMF navigate(): '
            f'Navigating [{self.name}] to '
            f'point [{destination.name}] '
            f'graph_index={destination.graph_index}, '
            f'position={destination.position}, '
            f'map=[{destination.map}]{lift_note}')

        dock_name = destination.dock
        if dock_name is not None:
            dock_name = str(dock_name)
            with self._lock:
                self._pending_dock_destinations[dock_name] = destination
            self.node.get_logger().info(
                f'RMF navigate() for [{self.name}] has dock=[{dock_name}] '
                f'at point {destination.position}; docking will be performed '
                'after reaching the destination')

        self.node.get_logger().info(
            f'RMF navigate() for [{self.name}] at point '
            f'{destination.position}; enqueuing P2P command')
        self.command_handle.enqueue(self.command_handle.make_event(
            CommandKind.P2P,
            execution=execution,
            destination=destination,
        ))

    def stop(self, activity):
        self.node.get_logger().debug(f'RMF stop()')
        self.command_handle.request_stop(activity)

    def execute_action(self, category: str, description: dict, execution):
        self.node.get_logger().debug(f'RMF execute_action({category})')
        if category == 'docking':
            dock_name = self._dock_name_from_action_description(description)
            if dock_name is None:
                message = (
                    'Docking action request is missing [dock_name] and no '
                    'charger waypoint is configured')
                self.node.get_logger().error(message)
                if hasattr(execution, 'error'):
                    execution.error(message)
                execution.finished()
                return

            self.node.get_logger().info(
                f'RMF execute_action() for [{self.name}] '
                f'category=[{category}] dock=[{dock_name}] '
                f'description={description}; enqueuing dock command')
            with self._lock:
                dock_destination = self._pending_dock_destinations.get(
                    dock_name)
            self.command_handle.enqueue(self.command_handle.make_event(
                CommandKind.DOCK,
                execution=execution,
                destination=dock_destination,
                description={
                    'dock_name': dock_name,
                    'source': 'execute_action(docking)',
                },
            ))
            return

        if category == 'clean':
            zone = None
            if isinstance(description, dict):
                zone = description.get('zone')

            if not zone:
                message = 'Clean action request is missing [zone]'
                self.node.get_logger().error(message)
                if hasattr(execution, 'error'):
                    execution.error(message)
                execution.finished()
                return

            self.node.get_logger().info(
                f'RMF execute_action() for [{self.name}] category=[{category}] '
                f'zone=[{zone}] description={description}; '
                'enqueuing clean command')
            self.command_handle.enqueue(self.command_handle.make_event(
                CommandKind.CLEAN,
                execution=execution,
                description={'zone': zone, 'source': 'execute_action(clean)'},
            ))
            return 
        
        message = f'Unsupported action category [{category}]'
        self.node.get_logger().error(message)
        if hasattr(execution, 'error'):
            execution.error(message)
        execution.finished()
        return

    def finish_action(self):
        self.node.get_logger().debug(
            'Ignoring legacy MODE_IDLE notice for robot [%s]; operation end '
            'status remains the command completion authority', self.name)

    def _run_command_event(self, event):
        if event.kind == CommandKind.P2P:
            self._navigate_worker(event.destination, event.execution)
            return

        if event.kind == CommandKind.DOCK:
            description = event.description
            self._dock_worker(
                description['dock_name'],
                description['source'],
                event.destination,
                event.execution)
            return

        if event.kind == CommandKind.CLEAN:
            description = event.description
            self._clean_worker(
                description['zone'],
                description['source'],
                event.execution)
            return

        self._fail_execution(
            event.execution,
            f'Unsupported queued command [{event.kind.value}]')

    def _execution_is_active(self, execution) -> bool:
        return self.command_handle.is_active(execution)

    def _finish_execution(self, execution):
        self.command_handle.finish(execution)

    def _fail_execution(
            self,
            execution,
            message: str,
            abort_task: bool = False):
        self.node.get_logger().error(message)
        self.command_handle.fail(execution, message, abort_task=abort_task)

    def _fail_clean(self, execution, zone: str, reason: str):
        """Fail a clean that did not happen, ending its RMF task as killed
        with `reason` so the task is not reported as completed."""
        self._fail_execution(
            execution,
            f'Robot [{self.name}] could not clean [{zone}]: {reason}',
            abort_task=True)

    @staticmethod
    def _coverage_token(percentage: float) -> str:
        # Fabric reads `coverage=(\d+(?:\.\d+)?)%` from the clean's log.
        return f'coverage={percentage:g}%'

    def _log_clean_coverage(
            self,
            execution,
            zone: str,
            percentage: float | None,
            finished: bool):
        """Put the coverage the robot reported on the RMF task log.

        Open RMF has no field for it, so it goes in an info line on the clean
        action. When there is more than one line, the last one counts.
        """
        if percentage is None or not hasattr(execution, 'underway'):
            return
        outcome = 'Clean finished' if finished else 'Clean attempt ended'
        execution.underway(
            f'{outcome}: {self._coverage_token(percentage)} of [{zone}]')

    def _abort_rmf_task(self, message: str, on_not_killed) -> bool:
        """Kill the robot's current RMF task with `message` as its label.

        This is the only way an action has to end its task as anything but
        completed (see CommandHandle.fail). Returns False when there is no
        task to kill, so the caller finishes the action itself.
        """
        handle = None
        if self.update_handle is not None:
            handle = self.update_handle.more()
        if handle is None:
            return False
        task_id = handle.current_task_id()
        if not task_id:
            return False

        logger = self.node.get_logger()

        def on_kill(task_was_found: bool):
            if task_was_found:
                logger.info(
                    f'Killed RMF task [{task_id}] of robot [{self.name}]: '
                    f'{message}')
                return
            logger.warning(
                f'RMF task [{task_id}] of robot [{self.name}] was not found '
                'to kill; finishing the action instead')
            on_not_killed()

        handle.kill_task(task_id, [message], on_kill)
        return True

    def _operation_result(self, execution, status) -> CommandResult:
        # Accept CommandResult temporarily for existing mock-based tests.
        if isinstance(status, OperationStatus):
            result = status.result
            eta_seconds = status.eta_seconds
        else:
            result = status
            eta_seconds = None

        if result == CommandResult.RUNNING:
            self.command_handle.update_operation_eta(execution, eta_seconds)
            if self.command_handle.operation_timed_out(execution):
                self.command_handle.clear_operation_attempt(execution)
                return CommandResult.TIMEOUT
            return result

        self.command_handle.clear_operation_attempt(execution)
        return result

    def _sleep(self, seconds: float, execution=None) -> bool:
        return self.command_handle.wait(seconds, execution)

    def _wait_for_robot_terminal(self) -> bool:
        deadline = time.monotonic() + self.max_timeout_sec
        if self._wait_for_robot_available(deadline):
            return True

        if not rclpy.ok():
            return False

        self.node.get_logger().error(
            f'Robot [{self.name}] did not reach a terminal state within '
            f'{self.max_timeout_sec:.1f}s; requesting stop')
        stop_deadline = time.monotonic() + self.max_timeout_sec
        if not self._stop_robot_until_success(stop_deadline):
            return False

        deadline = time.monotonic() + self.max_timeout_sec
        if self._wait_for_robot_available(deadline):
            return True

        self.node.get_logger().error(
            f'Robot [{self.name}] did not reach a terminal state after stop '
            f'within {self.max_timeout_sec:.1f}s')
        return False

    def _stop_robot_until_success(self, stop_deadline: float):
        while rclpy.ok() and time.monotonic() < stop_deadline:
            self.node.get_logger().info(
                f'Requesting robot [{self.name}] to stop...')
            remaining_seconds = stop_deadline - time.monotonic()
            if self.api.stop(
                    robot_encoding_id=self.name,
                    timeout_seconds=remaining_seconds):
                self.node.get_logger().info(
                    f'Robot [{self.name}] accepted stop request')
                return True
            time.sleep(min(0.2, max(0.0, remaining_seconds)))

        self.node.get_logger().error(
            f'Robot [{self.name}] did not stop within '
            f'{self.max_timeout_sec:.1f}s')
        return False
    
    def _idle_wait_summary(self, robot_status: dict | None) -> str:
        runtime_status = None
        if robot_status is not None:
            runtime_status = robot_status.get('status')

        return f'runtime_status={runtime_status}'

    def _wait_for_robot_available(self, deadline: float, execution=None) -> bool:
        last_log_at = 0.0

        while rclpy.ok() and time.monotonic() < deadline:
            if execution is not None and not self._execution_is_active(execution):
                return False

            robot_status = self.api.get_robot_status(
                robot_encoding_id=self.name)
            if RobotAPI.robot_is_available(robot_status):
                return True

            now = time.monotonic()
            if execution is not None and now - last_log_at >= 5.0:
                wait_summary = self._idle_wait_summary(robot_status)
                self.node.get_logger().info(
                    f'Waiting for robot [{self.name}] to become idle before '
                    f'next command ({wait_summary})')
                last_log_at = now

            remaining_seconds = max(0, deadline - now)
            if execution is None:
                time.sleep(min(0.5, remaining_seconds))
            elif not self._sleep(min(0.5, remaining_seconds), execution):
                return False

        return False

    def _wait_until_ready(self, execution) -> bool:
        deadline = time.monotonic() + self.max_timeout_sec
        return self._wait_for_robot_available(deadline, execution)

    def _destination_lift(self, destination):
        """The lift a destination sits inside, or None. EasyFullControl fills
        this in from the nav graph; the adapter has simply never read it."""
        try:
            return destination.inside_lift
        except AttributeError:
            return None

    def _sync_level_with_lift(self, destination, execution) -> bool:
        """Move this robot onto the level its cabin has reached.

        Returns True when the level changed, so the caller can finish the
        current execution and let RMF replan from the new floor.

        The map switch and hot-localize are exactly what _prepare_map already
        does for a normal cross-map move; all that was missing was anything to
        trigger it while the robot sits inside a lift.
        """
        lift = self._destination_lift(destination)
        if lift is None or self.lift_monitor is None:
            return False

        try:
            lift_name = lift.name
        except AttributeError:
            return False

        level = self.lift_monitor.settled_level(lift_name)
        if level is None or level == self.map_name:
            return False

        if level not in self.transforms:
            self.node.get_logger().error(
                f'Lift [{lift_name}] carrying [{self.name}] reached a floor '
                f'that maps to RMF level [{level}], which has no map_transform. '
                'Add it to the fleet config, or map the floor name with '
                'lift_floor_levels.')
            return False

        self.node.get_logger().info(
            f'Lift [{lift_name}] carrying [{self.name}] has arrived at RMF '
            f'level [{level}] (was [{self.map_name}]); switching the robot to '
            'that level')

        if not self._prepare_map(level, execution):
            self.node.get_logger().error(
                f'Robot [{self.name}] could not be moved onto level [{level}] '
                f'after riding lift [{lift_name}]. It is still reported on '
                f'[{self.map_name}] and RMF will keep replanning into the '
                'cabin until this succeeds.')
            return False

        return True

    def _prepare_map(self, target_map: str, execution) -> bool:
        with self._map_lock:
            return self._prepare_map_locked(target_map, execution)

    def _prepare_map_locked(self, target_map: str, execution) -> bool:
        if target_map == self.map_name:
            return True

        # Several RMF levels can share one robot map -- that is what
        # `robot_maps` is for, and it is how a lift between two RMF levels is
        # modelled when the robot holds a single SLAM map. Changing levels
        # within one robot map is bookkeeping, not a map switch: re-selecting
        # the map the robot already has is at best a wasted round trip to the
        # cloud, and the API answers 500 to it often enough that the retry loop
        # above would spin forever on a lift ride.
        if (self._robot_map_name(target_map) ==
                self._robot_map_name(self.map_name)
                and self._robot_map_level(target_map) ==
                self._robot_map_level(self.map_name)):
            self.node.get_logger().info(
                f'Robot [{self.name}] moved from RMF level [{self.map_name}] '
                f'to [{target_map}] within robot map '
                f'[{self._robot_map_name(target_map)}]; no map change needed')
            self.map_name = target_map
            return True

        current_transform = self.transforms.get(self.map_name)
        target_transform = self.transforms.get(target_map)
        if current_transform is None or target_transform is None:
            self.node.get_logger().error(
                f'Missing map transform while changing [{self.name}] from '
                f'[{self.map_name}] to [{target_map}]')
            return False

        current_pose_robot = self.api.position(self.name)
        if current_pose_robot is None:
            return False

        current_pose_rmf = current_transform.robot_to_rmf_meters(
            robot_coord=current_pose_robot)
        next_pose_robot = target_transform.rmf_meters_to_robot(
            rmf_coord=current_pose_rmf)

        if not self.api.change_map(
                robot_encoding_id=self.name,
                map_name=self._robot_map_name(target_map),
                map_level=self._robot_map_level(target_map)):
            return False

        last_status_wait_log = 0.0
        # The sweep is a last resort, not the first move: a hot-localize right
        # after a map change can fail simply because the robot has not settled
        # on the new map yet, and that clears on a plain retry. Sweep once,
        # after `sweep_after_attempts` plain attempts have failed.
        localize_attempts = 0
        swept = False
        while self._execution_is_active(execution):
            robot_status = self.api.get_robot_status(
                robot_encoding_id=self.name)
            if robot_status is None:
                now = time.monotonic()
                if now - last_status_wait_log >= 5.0:
                    self.node.get_logger().info(
                        f'Waiting for first status from robot [{self.name}] '
                        'before localization check')
                    last_status_wait_log = now
                if not self._sleep(0.5, execution):
                    return False
                continue

            localized = robot_status.get('localized')
            if localized is True:
                self.node.get_logger().info(
                    f'Robot [{self.name}] is already localized; skipping '
                    'hot-localize')
                self.map_name = target_map
                return True

            if localized is not False:
                self.node.get_logger().info(
                    f'Robot [{self.name}] status does not include a '
                    f'definitive localized=false value; '
                    f'status localized={localized}')
                if not self._sleep(0.5, execution):
                    return False
                continue

            if not self._ensure_undocked(execution):
                return False

            localize_attempts += 1
            allow_sweep = (
                not swept
                and self.localize_sweep_steps >= 2
                and localize_attempts >= self.localize_sweep_after_attempts)
            if self._localize_on_map(next_pose_robot, execution, allow_sweep):
                self.map_name = target_map
                return True
            if allow_sweep:
                swept = True

            if not self._sleep(0.5, execution):
                return False

        return False

    def _localize_on_map(self, pose: LionsbotCoord, execution,
                         allow_sweep: bool) -> bool:
        """hot-localize at `pose`, sweeping heading if the robot scores it
        too low to accept.

        WHY A SWEEP

        hot-localize answers with a confidence percentage, which makes heading
        a measurable parameter rather than a guess: hold x/y and walk the
        heading around the circle, and the robot scores each one. Measured on
        this site at a lift landing, a correct heading scores ~79% and every
        wrong one 0-14%, so the peak is unambiguous.

        That matters here because the heading this is called with is derived,
        never measured. `_prepare_map` takes the robot's live pose on the old
        level and pushes it through two map transforms to reach the new one,
        so any rotation the two levels disagree about lands entirely in the
        heading -- and a 180-degree disagreement has already been measured on
        this site between a marker's recorded angle and the heading
        hot-localize actually accepts at that same point. At a wrong heading
        the robot scores 0%, the ride fails, and the robot is left sitting in
        the cabin while RMF replans into it forever.
        """
        result = self.api.localize_with_result(pose, self.name)
        if result.accepted(self.localize_min_confidence):
            return True

        if result.rejected_by_robot:
            # Not a heading problem: the robot will refuse every heading the
            # same way until whatever it is objecting to clears.
            self.node.get_logger().error(
                f'Robot [{self.name}] refused hot-localize '
                f'({result.describe()}). No heading will be accepted until '
                'that clears -- check that it is undocked, idle and not in a '
                'critical state.')
            return False

        if not allow_sweep or self.localize_sweep_steps < 2:
            return False

        return self._sweep_localize_heading(pose, result, execution)

    def _sweep_localize_heading(self, pose: LionsbotCoord,
                                first: LocalizeResult, execution) -> bool:
        """Walk the heading around the circle and keep the best-scoring one.

        Applies the BEST heading rather than the first that clears the
        threshold. A mediocre match that just scrapes past leaves the robot
        confidently wrong, and a robot that is sure it is facing the wrong way
        drives somewhere nobody expects -- worth one extra API call to avoid.
        """
        steps = self.localize_sweep_steps
        base = pose.orientation_radians
        self.node.get_logger().warn(
            f'Robot [{self.name}] scored {first.percentage}% at the heading '
            f'the map transform predicted ({base:.4f} rad), below the '
            f'{self.localize_min_confidence:g}% needed. Sweeping {steps} '
            'heading(s) around the circle.')

        best_heading = base
        best_score = first.percentage or 0.0
        last_heading = base

        for step in range(1, steps):
            # Paced so a sweep cannot eat the account's 100 requests/minute,
            # and cancellable: a lift ride that is abandoned mid-sweep should
            # stop here rather than finish the circle.
            if not self._sleep(self.localize_sweep_delay_sec, execution):
                return False

            heading = MapTransform.wrap_orientation(
                base + 2.0 * math.pi * step / steps)
            result = self.api.localize_with_result(
                LionsbotCoord(x=pose.x, y=pose.y,
                              orientation_radians=heading),
                self.name)
            last_heading = heading

            if result.rejected_by_robot:
                self.node.get_logger().error(
                    f'Robot [{self.name}] refused hot-localize mid-sweep '
                    f'({result.describe()}); abandoning the sweep.')
                return False

            score = result.percentage or 0.0
            if result.success and score > best_score:
                best_heading = heading
                best_score = score

        if best_score <= self.localize_min_confidence:
            self.node.get_logger().error(
                f'Robot [{self.name}] could not localize at any of {steps} '
                f'headings; the best scored {best_score}%. hot-localize '
                'confirms a pose rather than setting one, so this usually '
                'means the robot is not physically where '
                f'({pose.x:.0f}, {pose.y:.0f}) says it is.')
            return False

        if best_heading != last_heading:
            # The robot believes whatever the last accepted call said, so the
            # winner has to be re-applied before leaving the sweep.
            confirm = self.api.localize_with_result(
                LionsbotCoord(x=pose.x, y=pose.y,
                              orientation_radians=best_heading),
                self.name)
            if not confirm.accepted(self.localize_min_confidence):
                self.node.get_logger().error(
                    f'Robot [{self.name}] scored {best_score}% at '
                    f'{best_heading:.4f} rad during the sweep but rejected it '
                    f'on re-apply ({confirm.describe()}).')
                return False
            best_score = confirm.percentage or best_score

        offset = math.degrees(
            MapTransform.wrap_orientation(best_heading - base))
        self.node.get_logger().warn(
            f'Robot [{self.name}] localized at {best_heading:.6f} rad '
            f'({math.degrees(best_heading):.1f} deg) with {best_score}% '
            f'confidence -- {offset:+.1f} deg from the heading the map '
            'transform predicted. A consistent offset across rides means the '
            "levels' map_transform rotation_degrees disagree with the "
            'robot, and fixing that there removes the need for this sweep.')
        return True

    def _ensure_undocked(self, execution=None) -> bool:
        robot_status = self.api.get_robot_status(robot_encoding_id=self.name)
        while robot_status is None and self._execution_is_active(execution):
            if not self._sleep(0.5, execution):
                return False
            robot_status = self.api.get_robot_status(
                robot_encoding_id=self.name)

        if robot_status is None:
            return False

        status = robot_status.get('status')
        if status == RobotRuntimeStatusText.RESTING.value:
            return True

        if status not in (
                RobotRuntimeStatusText.DOCKED.value,
                RobotRuntimeStatusText.CHARGING.value,
        ):
            if not self._wait_until_ready(execution):
                return False
            robot_status = self.api.get_robot_status(
                robot_encoding_id=self.name)

            if robot_status is not None and robot_status.get('status') == \
                    RobotRuntimeStatusText.RESTING.value:
                return True

        remaining_retries = self.navigation_max_retries
        while self._execution_is_active(execution):
            self.node.get_logger().info(
                f'Requesting robot [{self.name}] to undock')
            undocking_command_sent = False

            while self._execution_is_active(execution):
                if not undocking_command_sent:
                    if not self.api.send_undocking_command(self.name):
                        if remaining_retries <= 0:
                            self.node.get_logger().error(
                                f'Robot [{self.name}] failed to accept '
                                'undocking; no retries left')
                            return False
                        remaining_retries -= 1
                        self.node.get_logger().info(
                            f'Robot [{self.name}] failed to accept '
                            f'undocking; retrying ({remaining_retries} '
                            'retries left)')
                        if not self._sleep(1.0, execution):
                            return False
                        break
                    undocking_command_sent = True
                    self.command_handle.start_operation_attempt(execution)

                undock_status = self._operation_result(
                    execution, self.api.undock_robot(self.name))
                if undock_status == CommandResult.SUCCESS:
                    self.node.get_logger().info(
                        f'Robot [{self.name}] completed undocking')
                    return True

                if undock_status in (
                    CommandResult.ERROR,
                    CommandResult.TIMEOUT,
                ):
                    failure = (
                        'timed out undocking'
                        if undock_status == CommandResult.TIMEOUT
                        else 'failed to undock'
                    )
                    if remaining_retries <= 0:
                        self.node.get_logger().error(
                            f'Robot [{self.name}] {failure}; '
                            'no retries left')
                        return False
                    remaining_retries -= 1
                    self.node.get_logger().info(
                        f'Robot [{self.name}] {failure}; retrying '
                        f'({remaining_retries} retries left)')
                    break

                if not self._sleep(0.5, execution):
                    return False

        return False

    def _destination_rmf_coord(self, destination) -> RmfCoord:
        position = destination.position
        return RmfCoord(
            x=float(position[0]),
            y=float(position[1]),
            orientation_radians=float(position[2]),
        )

    def _dock_name_from_action_description(self, description) -> str | None:
        if isinstance(description, str) and description:
            return description

        if isinstance(description, dict):
            for key in (
                'dock_name',
                'dock',
                'waypoint',
                'waypoint_name',
                'name',
            ):
                dock_name = description.get(key)
                if isinstance(dock_name, str) and dock_name:
                    return dock_name

        charger_waypoint = self.rmf_config.get('charger', {}).get('waypoint')
        if isinstance(charger_waypoint, str) and charger_waypoint:
            return charger_waypoint

        return None

    def _navigate_worker(self, destination, execution):
        target_map = destination.map
        target_pose_rmf = self._destination_rmf_coord(destination)
        remaining_retries = self.navigation_max_retries

        while self._execution_is_active(execution):
            if not self._prepare_map(target_map, execution):
                if not self._sleep(1.0, execution):
                    return
                continue

            if not self._wait_until_ready(execution):
                if self._execution_is_active(execution):
                    self._fail_execution(
                        execution,
                        f'Robot [{self.name}] was not idle before navigating '
                        f'to {target_pose_rmf}')
                return

            transform = self.transforms.get(target_map)
            if transform is None:
                self._fail_execution(
                    execution,
                    f'Missing map transform for [{target_map}]')
                return

            target_pose_robot = transform.rmf_meters_to_robot(
                rmf_coord=target_pose_rmf)

            if not self._ensure_undocked(execution):
                if self._execution_is_active(execution):
                    self._fail_execution(
                        execution,
                        f'Robot [{self.name}] was not ready to navigate '
                        f'to {target_pose_rmf} as it cannot be undocked')
                return

            self.node.get_logger().info(
                f'Navigating [{self.name}] to {target_pose_rmf} = '
                f'{target_pose_robot}')

            navigation_command_sent = False
            if self.command_handle.set_state(
                    execution, CommandState.P2P_MOVE):
                self.map_name = target_map

            while self._execution_is_active(execution):
                if not navigation_command_sent:
                    if not self.api.send_navigation_command(
                            self.name,
                            target_pose_robot,
                            self._robot_map_name(target_map)):
                        if remaining_retries <= 0:
                            self._fail_execution(
                                execution,
                                f'Robot [{self.name}] failed to accept '
                                f'navigation to {target_pose_rmf}; '
                                'no retries left')
                            return
                        remaining_retries -= 1
                        self.node.get_logger().info(
                            f'Robot [{self.name}] failed to accept '
                            f'navigation to {target_pose_rmf}; retrying '
                            f'({remaining_retries} retries left)')
                        if not self._sleep(1.0, execution):
                            return
                        break
                    navigation_command_sent = True
                    self.command_handle.start_operation_attempt(execution)

                navigate_status = self._operation_result(
                    execution, self.api.navigate_robot(
                        self.name, target_pose_robot, target_map))
                if navigate_status == CommandResult.SUCCESS:
                    self.node.get_logger().info(
                        f'Robot [{self.name}] reached its destination')

                    # Standing in a cabin that has since moved? Then RMF is
                    # waiting for this robot to report itself on the new level
                    # and will not command anything there until it does. Catch
                    # up before finishing, or the two deadlock.
                    if self._sync_level_with_lift(destination, execution):
                        self._finish_execution(execution)
                        return

                    dock_name = destination.dock
                    if dock_name is not None:
                        dock_name = str(dock_name)
                        self.node.get_logger().info(
                            f'Navigation destination for [{self.name}] '
                            f'requires docking at [{dock_name}]')
                        self._dock_worker(
                            dock_name,
                            'navigate(destination.dock)',
                            destination,
                            execution)
                        return

                    self._finish_execution(execution)
                    return

                if navigate_status in (
                    CommandResult.ERROR,
                    CommandResult.TIMEOUT,
                ):
                    failure = (
                        'timed out navigating to'
                        if navigate_status == CommandResult.TIMEOUT
                        else 'failed to navigate to'
                    )
                    if remaining_retries <= 0:
                        self._fail_execution(
                            execution,
                            f'Robot [{self.name}] {failure} '
                            f'{target_pose_rmf}; no retries left')
                        return
                    remaining_retries -= 1
                    self.node.get_logger().info(
                        f'Robot [{self.name}] {failure} {target_pose_rmf}; '
                        f'retrying ({remaining_retries} retries left)')
                    break

                if not self._sleep(0.5, execution):
                    return

    def _dock_worker(
            self,
            dock_name: str,
            source: str,
            dock_destination,
            execution):
        dock_waypoint = self.graph.find_waypoint(dock_name)
        if dock_waypoint is None:
            self._fail_execution(
                execution,
                f'Unable to find dock waypoint [{dock_name}]')
            return

        self.node.get_logger().info(
            f'_dock_worker() for [{self.name}] dock=[{dock_name}] '
            f'source=[{source}] map=[{self.map_name}] '
            f'waypoint_index={dock_waypoint.index} '
            f'waypoint_location={dock_waypoint.location} '
            f'charger={dock_waypoint.charger}')

        if not dock_waypoint.charger:
            self._fail_execution(
                execution,
                f'Dock waypoint [{dock_name}] is not marked as a charger')
            return

        target_map = (
            (dock_destination.map if dock_destination is not None else None)
            or self.map_name
        )

        while self._execution_is_active(execution):
            if self._prepare_map(target_map, execution):
                break
            if not self._sleep(1.0, execution):
                return

        if dock_destination is not None:
            destination_pose_rmf = self._destination_rmf_coord(
                dock_destination)
            reversed_heading = MapTransform.wrap_orientation(
                destination_pose_rmf.orientation_radians)
        else:
            current_pose_rmf = self.get_position()
            reversed_heading = MapTransform.wrap_orientation(
                current_pose_rmf.orientation_radians + math.pi)
            if reversed_heading is None:
                reversed_heading = 0.0

        dock_position_rmf = RmfCoord(
            x=dock_waypoint.location[0],
            y=dock_waypoint.location[1],
            orientation_radians=reversed_heading,
        )
        transform = self.transforms.get(target_map)
        if transform is None:
            self._fail_execution(
                execution,
                f'Missing map transform for [{target_map}]')
            return

        dock_position_robot = transform.rmf_meters_to_robot(dock_position_rmf)

        dock_pose_content = DockProcessContent(
            x=dock_position_robot.x,
            y=dock_position_robot.y,
            orientation_radians=MapTransform.wrap_orientation(
                dock_position_robot.orientation_radians),
            dock_name=dock_name,
        )

        self.command_handle.set_state(execution, CommandState.DOCKING)

        remaining_retries = self.navigation_max_retries
        while self._execution_is_active(execution):
            self.node.get_logger().info(
                f'Requesting robot [{self.name}] to dock at '
                f'[{dock_name}]')
            docking_command_sent = False

            while self._execution_is_active(execution):
                if not docking_command_sent:
                    if not self.api.send_docking_command(
                            robot_encoding_id=self.name,
                            content=dock_pose_content):
                        if remaining_retries <= 0:
                            self._fail_execution(
                                execution,
                                f'Robot [{self.name}] failed to accept '
                                f'docking at [{dock_name}]; '
                                'no retries left')
                            return
                        remaining_retries -= 1
                        self.node.get_logger().info(
                            f'Robot [{self.name}] failed to accept docking at '
                            f'[{dock_name}]; retrying '
                            f'({remaining_retries} retries left)')
                        if not self._sleep(1.0, execution):
                            return
                        break
                    docking_command_sent = True
                    self.command_handle.start_operation_attempt(execution)

                dock_status = self._operation_result(
                    execution, self.api.dock_robot(self.name))
                if dock_status == CommandResult.SUCCESS:
                    self.node.get_logger().info(
                        f'Robot [{self.name}] completed docking')
                    self._finish_execution(execution)
                    return

                if dock_status in (
                    CommandResult.ERROR,
                    CommandResult.TIMEOUT,
                ):
                    failure = (
                        'timed out docking at'
                        if dock_status == CommandResult.TIMEOUT
                        else 'failed to dock at'
                    )
                    if remaining_retries <= 0:
                        self._fail_execution(
                            execution,
                            f'Robot [{self.name}] {failure} '
                            f'[{dock_name}]; no retries left')
                        return
                    remaining_retries -= 1
                    self.node.get_logger().info(
                        f'Robot [{self.name}] {failure} [{dock_name}]; '
                        f'retrying ({remaining_retries} retries left)')
                    break

                if not self._sleep(0.5, execution):
                    return

    def _clean_worker(self, zone: str, source: str, execution):
        self.node.get_logger().info(
            f'_clean_worker() entered for [{self.name}] zone=[{zone}] '
            f'source=[{source}] map=[{self.map_name}]')
        dock_path = self.dock_paths.get(zone)
        command_map = self.map_name
        robot_zone_name = zone
        if dock_path is not None:
            command_map = dock_path['level_name']
            robot_zone_name = dock_path.get('robot_zone_name', zone)
            self.node.get_logger().info(
                f'_clean_worker() overriding schedule for [{self.name}] '
                f'zone=[{zone}] level=[{dock_path["level_name"]}] '
                f'path={dock_path["path"]}')
            execution.override_schedule(
                dock_path['level_name'],
                dock_path['path'],
            )

        if not self._ensure_undocked(execution):
            if self._execution_is_active(execution):
                self._fail_clean(
                    execution, zone, 'the robot could not be undocked')
            return

        if not self._wait_until_ready(execution):
            if self._execution_is_active(execution):
                self._fail_clean(
                    execution, zone,
                    'the robot did not become idle before the clean')
            return

        while self._execution_is_active(execution):
            if self._prepare_map(command_map, execution):
                break
            if not self._sleep(1.0, execution):
                return

        transform = self.transforms.get(command_map)
        if transform is None:
            self._fail_clean(
                execution, zone,
                f'the adapter has no map transform for [{command_map}]')
            return

        clean_start_pose_robot = self.api.position(self.name)
        if clean_start_pose_robot is None:
            self._fail_clean(
                execution, zone,
                'the adapter could not read the robot\'s position')
            return

        clean_start_pose_rmf = transform.robot_to_rmf_meters(
            robot_coord=clean_start_pose_robot)
        if clean_start_pose_rmf.orientation_radians is None:
            self._fail_clean(
                execution, zone,
                'the robot\'s position has no heading')
            return

        return_pose_rmf = RmfCoord(
            x=clean_start_pose_rmf.x,
            y=clean_start_pose_rmf.y,
            orientation_radians=MapTransform.wrap_orientation(
                # reverse orientation for return path
                clean_start_pose_rmf.orientation_radians + math.pi),
        )
        self.node.get_logger().info(
            f'Captured cleaning start pose for [{self.name}] on map '
            f'[{command_map}]: start={clean_start_pose_rmf}, '
            f'return={return_pose_rmf}')

        remaining_retries = self.navigation_max_retries
        while self._execution_is_active(execution):
            self.node.get_logger().info(
                f'Requesting robot [{self.name}] to clean [{zone}] '
                f'on map [{command_map}] using robot zone [{robot_zone_name}]')
            cleaning_command_sent = False

            while self._execution_is_active(execution):
                if not cleaning_command_sent:
                    if not self.api.send_cleaning_command(
                            self.name,
                            robot_zone_name,
                            self._robot_map_name(command_map),
                            self._robot_map_level(command_map)):
                        if remaining_retries <= 0:
                            self._fail_clean(
                                execution, zone,
                                'the robot did not accept the clean command')
                            return
                        remaining_retries -= 1
                        self.node.get_logger().info(
                            f'Robot [{self.name}] failed to accept cleaning '
                            f'[{zone}]; retrying '
                            f'({remaining_retries} retries left)')
                        if not self._sleep(1.0, execution):
                            return
                        break
                    cleaning_command_sent = True
                    self.command_handle.set_state(
                        execution, CommandState.CLEANING)
                    self.command_handle.start_operation_attempt(execution)

                operation_status = self.api.process_completed(
                    self.name, self.clean_min_coverage_percent)
                clean_status = self._operation_result(
                    execution, operation_status)
                percentage = getattr(operation_status, 'percentage', None)
                if clean_status in (
                    CommandResult.SUCCESS,
                    CommandResult.ERROR,
                ):
                    self._log_clean_coverage(
                        execution, zone, percentage,
                        finished=clean_status == CommandResult.SUCCESS)
                if clean_status == CommandResult.SUCCESS:
                    self.node.get_logger().info(
                        f'Robot [{self.name}] completed cleaning'
                        + ('' if percentage is None else
                           f' ({self._coverage_token(percentage)})'))
                    self._return_to_clean_start_waypoint(
                        command_map,
                        return_pose_rmf,
                        execution)
                    return

                if clean_status in (
                    CommandResult.ERROR,
                    CommandResult.TIMEOUT,
                ):
                    if clean_status == CommandResult.TIMEOUT:
                        reason = 'the clean timed out'
                        retryable = True
                    else:
                        reason = getattr(operation_status, 'reason', None) \
                            or 'the robot reported the clean failed'
                        retryable = getattr(
                            operation_status, 'retryable', True)
                        if percentage is not None:
                            reason = (
                                f'{reason}, '
                                f'{self._coverage_token(percentage)}')
                    if not retryable:
                        self._fail_clean(execution, zone, reason)
                        return
                    if remaining_retries <= 0:
                        self._fail_clean(
                            execution, zone,
                            f'{reason} (no retries left)')
                        return
                    remaining_retries -= 1
                    self.node.get_logger().info(
                        f'Robot [{self.name}] did not clean [{zone}]: '
                        f'{reason}; retrying '
                        f'({remaining_retries} retries left)')
                    break

                if not self._sleep(0.5, execution):
                    return

    def _return_to_clean_start_waypoint(
            self,
            target_map: str,
            return_pose_rmf: RmfCoord,
            execution):
        if not self._wait_until_ready(execution):
            if self._execution_is_active(execution):
                self._fail_execution(
                    execution,
                    f'Robot [{self.name}] was not idle before returning to '
                    'its cleaning start pose')
            return

        transform = self.transforms.get(target_map)
        if transform is None:
            self._fail_execution(
                execution,
                f'Missing map transform for [{target_map}]')
            return

        return_pose_robot = transform.rmf_meters_to_robot(
            rmf_coord=return_pose_rmf)
        remaining_retries = self.navigation_max_retries

        while self._execution_is_active(execution):
            self.node.get_logger().info(
                f'Returning robot [{self.name}] to its cleaning start pose '
                f'{return_pose_rmf} = {return_pose_robot}')
            navigation_command_sent = False
            self.command_handle.set_state(
                execution, CommandState.P2P_MOVE)

            while self._execution_is_active(execution):
                if not navigation_command_sent:
                    if not self.api.send_navigation_command(
                            self.name,
                            return_pose_robot,
                            self._robot_map_name(target_map)):
                        if remaining_retries <= 0:
                            self._fail_execution(
                                execution,
                                f'Robot [{self.name}] failed to accept return '
                                'navigation after cleaning; no retries left')
                            return
                        remaining_retries -= 1
                        self.node.get_logger().info(
                            f'Robot [{self.name}] failed to accept return '
                            f'navigation after cleaning; retrying '
                            f'({remaining_retries} retries left)')
                        if not self._sleep(1.0, execution):
                            return
                        break
                    navigation_command_sent = True
                    self.command_handle.start_operation_attempt(execution)

                navigate_status = self._operation_result(
                    execution, self.api.navigate_robot(
                        self.name, return_pose_robot, target_map))
                if navigate_status == CommandResult.SUCCESS:
                    self.node.get_logger().info(
                        f'Robot [{self.name}] returned to its cleaning '
                        'start pose')
                    self._finish_execution(execution)
                    return

                if navigate_status in (
                    CommandResult.ERROR,
                    CommandResult.TIMEOUT,
                ):
                    failure = (
                        'timed out returning after cleaning'
                        if navigate_status == CommandResult.TIMEOUT
                        else 'failed to return after cleaning'
                    )
                    if remaining_retries <= 0:
                        self._fail_execution(
                            execution,
                            f'Robot [{self.name}] {failure}; '
                            'no retries left')
                        return
                    remaining_retries -= 1
                    self.node.get_logger().info(
                        f'Robot [{self.name}] {failure}; retrying '
                        f'({remaining_retries} retries left)')
                    break

                if not self._sleep(0.5, execution):
                    return
