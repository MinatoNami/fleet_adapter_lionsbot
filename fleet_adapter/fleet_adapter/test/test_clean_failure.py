"""A clean that did not happen must end its RMF task as failed, with why, and
every clean must put the coverage the robot reported on the task log.

The end statuses below are the ones robot R3-2200888-SCR sent on 2026-10-20
after refusing to clean with an empty clean-water tank. The adapter used to
retry until the third one and then report the clean completed.
"""

import re
import threading
from unittest.mock import MagicMock

from ..CommandHandle import CommandHandle
from ..enums.enums import CommandKind
from ..enums.enums import CommandResult
from ..enums.enums import OperationEndStatus
from ..enums.enums import OperationStatus
from ..LionsbotRobot import LionsbotRobot
from ..RobotClientAPI import RobotAPI
from ..utils import clean_outcome
from ..utils.clean_outcome import judge_clean_end_status
from ..utils.Coordinate import LionsbotCoord
from ..utils.Coordinate import RmfCoord
from .test_LionsbotRobot import FakeTransform
from .test_LionsbotRobot import make_robot

TANK_EMPTY = {
    'status': False, 'percentage': 24, 'distance': 2.97, 'time': 14,
    'response_codes': [2106],
}
FAILED_WITHOUT_CODE = {
    'status': False, 'percentage': 0, 'response_codes': [],
}
SUCCESS_AT_ZERO = {
    'status': True, 'percentage': 0, 'distance': 0, 'time': 0,
    'cleaning_efficiency': 0, 'response_codes': [],
}
REAL_SUCCESS = {
    'status': True, 'percentage': 92, 'response_codes': [],
}
# What Fabric matches on the clean's log lines; the last match wins.
FABRIC_COVERAGE = re.compile(r'coverage=(\d+(?:\.\d+)?)%')


# -- judging an end status ---------------------------------------------------

def test_empty_tank_is_named_and_not_retried():
    verdict = judge_clean_end_status(TANK_EMPTY, 50)

    assert not verdict.cleaned
    assert verdict.reason == 'Clean-water tank is empty (code 2106)'
    assert not verdict.retryable


def test_success_with_no_coverage_is_a_failure():
    verdict = judge_clean_end_status(SUCCESS_AT_ZERO, 50)

    assert not verdict.cleaned
    assert verdict.reason == (
        'the robot reported the clean finished but covered only 0% of the '
        'zone (minimum 50%)')


def test_success_above_threshold_is_cleaned():
    assert judge_clean_end_status(REAL_SUCCESS, 50).cleaned


def test_zero_threshold_trusts_the_robot():
    assert judge_clean_end_status(SUCCESS_AT_ZERO, 0).cleaned


def test_failure_without_code_is_retryable():
    verdict = judge_clean_end_status(FAILED_WITHOUT_CODE, 50)

    assert not verdict.cleaned
    assert verdict.retryable
    assert 'without a reason' in verdict.reason


def test_failure_without_code_is_explained_by_touchscreen_alert():
    verdict = judge_clean_end_status(
        FAILED_WITHOUT_CODE, 50,
        alert_codes=['SS-01-4101-1-0', 'HA-00-3072-2-1'])

    assert verdict.reason == 'Handlebar is up (code 3072)'
    assert not verdict.retryable


def test_codes_in_every_form_the_robot_uses():
    for value in (2106, '2106', 'HC-06-2106-4-1', 'CLEAN_TANK_EMPTY_REJECT',
                  {'code': 2106}):
        assert clean_outcome.lookup(value).name == 'CLEAN_TANK_EMPTY_REJECT'


def test_not_localised_dirty_tank_and_handlebar_are_not_retryable():
    for code, sentence in (
            (2304, 'Robot is not localised (code 2304)'),
            (2107, 'Dirty-water tank is full (code 2107)'),
            (3072, 'Handlebar is up (code 3072)')):
        assert clean_outcome.describe(code) == (sentence, False)


def test_unknown_codes_are_named_and_retry_unless_named_a_rejection():
    assert clean_outcome.describe(9999) == ('Robot reported code 9999', True)
    assert clean_outcome.describe('SOMETHING_NEW_REJECT') == (
        'Robot reported code SOMETHING_NEW_REJECT', False)


def test_retryable_only_when_every_code_is():
    verdict = judge_clean_end_status(
        {'status': False, 'percentage': 0, 'response_codes': [3220, 2106]})

    assert verdict.reason == (
        'Start point of the clean is blocked (code 3220); '
        'Clean-water tank is empty (code 2106)')
    assert not verdict.retryable


# -- RobotAPI.process_completed ----------------------------------------------

def make_api(end_status_content, alert_ids=()):
    api = object.__new__(RobotAPI)
    api._lock = threading.Lock()
    api.refresh_expired_token = MagicMock()
    api.robot_status = {'robot': {'status': 'Resting',
                                  'alertIds': list(alert_ids)}}
    api.robot_operation_end_status = {'robot': {
        'operation_fb': OperationEndStatus.CLEAN_END_STATUS,
        'content': end_status_content,
    }}
    return api


def test_process_completed_reports_empty_tank_as_final_error():
    status = make_api(TANK_EMPTY).process_completed('robot', 50)

    assert status.result == CommandResult.ERROR
    assert status.reason == 'Clean-water tank is empty (code 2106)'
    assert status.retryable is False


def test_process_completed_rejects_success_at_zero_percent():
    status = make_api(SUCCESS_AT_ZERO).process_completed('robot', 50)

    assert status.result == CommandResult.ERROR
    assert 'covered only 0%' in status.reason


def test_process_completed_accepts_real_success():
    status = make_api(REAL_SUCCESS).process_completed('robot', 50)

    assert status.result == CommandResult.SUCCESS
    assert status.percentage == 92


def test_process_completed_leaves_low_coverage_to_the_dispatcher():
    # With no floor configured, a success is a success at any coverage; the
    # coverage travels with it for the task log.
    status = make_api(SUCCESS_AT_ZERO).process_completed('robot')

    assert status.result == CommandResult.SUCCESS
    assert status.percentage == 0


# -- the clean worker --------------------------------------------------------

def make_clean_robot(max_retries=4):
    robot = make_robot(FakeTransform(RmfCoord(4.0, 5.0, 0.25)), max_retries)
    robot.api.position.return_value = LionsbotCoord(40.0, 50.0, 0.25)
    robot.api.send_cleaning_command.return_value = True
    robot._return_to_clean_start_waypoint = MagicMock()
    return robot


def error(reason, retryable, percentage=None):
    return OperationStatus(
        CommandResult.ERROR, reason=reason, retryable=retryable,
        percentage=percentage)


def logged_coverage(execution):
    matches = [
        FABRIC_COVERAGE.search(call.args[0])
        for call in execution.underway.call_args_list]
    matches = [match for match in matches if match]
    return float(matches[-1].group(1)) if matches else None


def test_clean_worker_fails_task_at_once_on_empty_tank():
    robot = make_clean_robot(max_retries=4)
    execution = MagicMock()
    robot.api.process_completed.return_value = error(
        'Clean-water tank is empty (code 2106)', False)

    robot._clean_worker('zone_a', 'test', execution)

    robot.api.send_cleaning_command.assert_called_once()
    robot.api.process_completed.assert_called_once_with('test_robot', 0.0)
    robot._return_to_clean_start_waypoint.assert_not_called()
    robot._fail_execution.assert_called_once_with(
        execution,
        'Robot [test_robot] could not clean [zone_a]: '
        'Clean-water tank is empty (code 2106)',
        abort_task=True)


def test_clean_worker_never_completes_the_recorded_sequence():
    # The robot's three answers in the 2026-10-20 run, as process_completed
    # now judges them. The first ends the clean; nothing reaches "completed".
    robot = make_clean_robot(max_retries=4)
    execution = MagicMock()
    robot.api.process_completed.side_effect = [
        make_api(content).process_completed('robot', 50)
        for content in (TANK_EMPTY, FAILED_WITHOUT_CODE, SUCCESS_AT_ZERO)
    ]

    robot._clean_worker('zone_a', 'test', execution)

    robot._return_to_clean_start_waypoint.assert_not_called()
    assert robot._fail_execution.call_args.kwargs == {'abort_task': True}
    assert 'Clean-water tank is empty (code 2106)' in \
        robot._fail_execution.call_args.args[1]


def test_clean_worker_logs_coverage_and_completes_a_partial_clean():
    robot = make_clean_robot()
    execution = MagicMock()
    robot.api.process_completed.return_value = OperationStatus(
        CommandResult.SUCCESS, percentage=12.5)

    robot._clean_worker('zone_a', 'test', execution)

    execution.underway.assert_called_once_with(
        'Clean finished: coverage=12.5% of [zone_a]')
    assert logged_coverage(execution) == 12.5
    robot._return_to_clean_start_waypoint.assert_called_once()
    robot._fail_execution.assert_not_called()


def test_clean_worker_kill_reason_carries_coverage():
    robot = make_clean_robot()
    execution = MagicMock()
    robot.api.process_completed.return_value = error(
        'Clean-water tank is empty (code 2106)', False, percentage=24)

    robot._clean_worker('zone_a', 'test', execution)

    execution.underway.assert_called_once_with(
        'Clean attempt ended: coverage=24% of [zone_a]')
    robot._fail_execution.assert_called_once_with(
        execution,
        'Robot [test_robot] could not clean [zone_a]: '
        'Clean-water tank is empty (code 2106), coverage=24%',
        abort_task=True)


def test_last_logged_coverage_is_the_attempt_that_finished():
    robot = make_clean_robot(max_retries=1)
    execution = MagicMock()
    robot.api.process_completed.side_effect = [
        error('the robot reported the clean failed after covering 30% of '
              'the zone without a reason', True, percentage=30),
        OperationStatus(CommandResult.SUCCESS, percentage=88),
    ]

    robot._clean_worker('zone_a', 'test', execution)

    assert logged_coverage(execution) == 88
    robot._return_to_clean_start_waypoint.assert_called_once()


def test_clean_worker_retries_a_retryable_failure_then_returns():
    robot = make_clean_robot(max_retries=1)
    execution = MagicMock()
    robot.api.process_completed.side_effect = [
        error('the robot reported the clean failed without a reason', True),
        OperationStatus(CommandResult.SUCCESS),
    ]

    robot._clean_worker('zone_a', 'test', execution)

    assert robot.api.send_cleaning_command.call_count == 2
    robot._return_to_clean_start_waypoint.assert_called_once()
    robot._fail_execution.assert_not_called()


def test_clean_worker_fails_task_with_last_reason_when_retries_run_out():
    robot = make_clean_robot(max_retries=1)
    execution = MagicMock()
    robot.api.process_completed.return_value = error(
        'the robot reported the clean finished but covered only 0% of the '
        'zone (minimum 50%)', True)

    robot._clean_worker('zone_a', 'test', execution)

    assert robot.api.send_cleaning_command.call_count == 2
    robot._return_to_clean_start_waypoint.assert_not_called()
    robot._fail_execution.assert_called_once_with(
        execution,
        'Robot [test_robot] could not clean [zone_a]: the robot reported '
        'the clean finished but covered only 0% of the zone (minimum 50%) '
        '(no retries left)',
        abort_task=True)


def test_clean_worker_fails_task_when_robot_cannot_undock():
    robot = make_clean_robot()
    robot._ensure_undocked.return_value = False
    execution = MagicMock()

    robot._clean_worker('zone_a', 'test', execution)

    robot._fail_execution.assert_called_once_with(
        execution,
        'Robot [test_robot] could not clean [zone_a]: '
        'the robot could not be undocked',
        abort_task=True)


# -- reaching Open RMF -------------------------------------------------------

def make_handle(abort_task=None):
    handle = CommandHandle(
        name='test_robot',
        logger=MagicMock(),
        run_command=MagicMock(),
        stop_robot=MagicMock(),
        wait_for_robot_terminal=MagicMock(return_value=True),
        timeout_grace_sec=60,
        max_timeout_sec=120,
        abort_task=abort_task)
    handle._running = False
    return handle


def activate(handle):
    execution = MagicMock()
    execution.okay.return_value = True
    handle._activate(handle.make_event(
        CommandKind.CLEAN, execution=execution))
    return execution


def test_fail_with_abort_kills_the_task_instead_of_finishing():
    abort_task = MagicMock(return_value=True)
    handle = make_handle(abort_task)
    execution = activate(handle)

    assert handle.fail(execution, 'tank empty', abort_task=True)

    execution.error.assert_called_once_with('tank empty')
    abort_task.assert_called_once_with('tank empty', execution.finished)
    # Open RMF would record finished() as Completed.
    execution.finished.assert_not_called()
    assert handle.active_execution() is None


def test_fail_finishes_when_there_is_no_task_to_kill():
    abort_task = MagicMock(return_value=False)
    handle = make_handle(abort_task)
    execution = activate(handle)

    handle.fail(execution, 'tank empty', abort_task=True)

    execution.finished.assert_called_once_with()


def test_fail_without_abort_keeps_old_behaviour():
    abort_task = MagicMock(return_value=True)
    handle = make_handle(abort_task)
    execution = activate(handle)

    handle.fail(execution, 'lost the dock')

    abort_task.assert_not_called()
    execution.error.assert_called_once_with('lost the dock')
    execution.finished.assert_called_once_with()


def make_abort_robot(task_id):
    robot = LionsbotRobot.__new__(LionsbotRobot)
    robot.name = 'test_robot'
    robot.node = MagicMock()
    robot.update_handle = MagicMock()
    rmf_handle = robot.update_handle.more.return_value
    rmf_handle.current_task_id.return_value = task_id
    return robot, rmf_handle


def test_abort_kills_current_task_with_reason_as_label():
    robot, rmf_handle = make_abort_robot('clean.zone_a-1')
    on_not_killed = MagicMock()

    assert robot._abort_rmf_task('tank empty', on_not_killed)

    task_id, labels, on_kill = rmf_handle.kill_task.call_args.args
    assert task_id == 'clean.zone_a-1'
    assert labels == ['tank empty']
    on_kill(True)
    on_not_killed.assert_not_called()
    on_kill(False)
    on_not_killed.assert_called_once_with()


def test_abort_without_a_task_lets_the_caller_finish():
    robot, rmf_handle = make_abort_robot('')

    assert not robot._abort_rmf_task('tank empty', MagicMock())
    rmf_handle.kill_task.assert_not_called()
