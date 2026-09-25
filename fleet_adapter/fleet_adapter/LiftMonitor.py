#!/usr/bin/env python3

"""Tracks the lifts in the building so a robot can tell which floor the cabin
it is standing in has reached.

RMF drives the lift itself: the fleet adapter publishes on
`adapter_lift_requests` via the lane events in the nav graph, the lift
supervisor arbitrates, and a lift adapter reports back on `lift_states`. None
of that tells the ROBOT anything -- it is simply asked to drive to a waypoint
that happens to be inside a cabin, and it has no idea it is about to be moved.

That is fine until the cabin arrives somewhere else. RMF then expects the robot
to report itself on the new level, and the LionsBot adapter only changes level
when a navigate command crosses maps -- which RMF will not issue until it
already believes the robot is there. The result is a deadlock that shows up as
RMF replanning into the cabin forever:

    Lift has arrived on floor [L9] and opened its doors
    Requesting replan ... because it is too far from its commanded path
    Robot [...] is lost while trying to find a plan

This class supplies the missing half of the loop.
"""

from __future__ import annotations

import threading

from rclpy.qos import qos_profile_system_default
from rmf_lift_msgs.msg import LiftState


class LiftMonitor:
    def __init__(self, node, floor_levels: dict | None = None):
        """floor_levels maps a lift's floor name to an RMF level name, per
        lift: {'lift_1': {'L8': 'L8', 'L9': 'L9'}}. A floor with no entry is
        taken to be the level of the same name, which is the common case."""
        self.node = node
        self._states: dict[str, LiftState] = {}
        self._lock = threading.Lock()
        self._floor_levels = floor_levels or {}
        self._subscription = node.create_subscription(
            LiftState,
            'lift_states',
            self._on_lift_state,
            qos_profile=qos_profile_system_default)

    def _on_lift_state(self, msg: LiftState) -> None:
        with self._lock:
            self._states[msg.lift_name] = msg

    def state(self, lift_name: str) -> LiftState | None:
        with self._lock:
            return self._states.get(lift_name)

    def level_for_floor(self, lift_name: str, floor: str) -> str:
        return self._floor_levels.get(lift_name, {}).get(floor, floor)

    def settled_level(self, lift_name: str) -> str | None:
        """The RMF level of a cabin that has arrived and opened its doors, or
        None while it is moving. Doors open is the only safe moment to hand the
        robot over: it is also when RMF considers the lift usable, and it is
        what the robot needs before it can see anything of the new floor."""
        state = self.state(lift_name)
        if state is None:
            return None
        if state.door_state != LiftState.DOOR_OPEN:
            return None
        if state.motion_state != LiftState.MOTION_STOPPED:
            return None
        if not state.current_floor:
            return None
        return self.level_for_floor(lift_name, state.current_floor)
