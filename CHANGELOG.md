# CHANGELOG

## Unreleased

### Features

- Ride lifts between floors: a robot standing in a cabin that has arrived on
  another floor is switched to that floor's map, hot-localized, and reported
  on the new level so RMF can continue the task. Configure with
  `rmf_config.robot_maps` and, if lift floor names differ from RMF levels,
  `rmf_fleet.lift_floor_levels` (`871815d`).
- Sweep the heading when hot-localize after a lift ride scores below
  `min_confidence`, and apply the best-scoring heading. Tunable under
  `robot_config.localization` (`47f6b16`).
- Pass `max_merge_lane_distance` and `max_merge_waypoint_distance` from the
  fleet config through to RMF (`1e73c78`).
- Add the two-floor `office_new` site (L8 and L9 joined by `lift_1`) with an
  R3 fleet config (`7a79188`).

### Bug Fixes

- Report a clean that did not happen as a failed task instead of a completed
  one. A robot response code that a person must deal with (clean-water tank
  empty, dirty-water tank full, handlebar up, not localised, and similar)
  fails the clean at once instead of retrying. The RMF task is killed with a
  plain reason as its label, for example "Robot [R3-...] could not clean
  [zone_a]: Clean-water tank is empty (code 2106), coverage=24%". Before
  this, `error()` followed by `finished()` was recorded as completed.
- Write the coverage the robot reports to the clean's RMF task log as
  `coverage=<n>%` (for example "Clean finished: coverage=73.5% of
  [zone_a]"), so the dispatcher can judge a partial clean. A low-coverage
  clean still completes unless `robot_config.cleaning.min_coverage_percent`
  (default 0, off) sets a floor.
- Follow the map the robot is actually on. A robot relocalised by hand on
  another floor is moved to the matching RMF level within seconds, and its
  current command is abandoned so RMF replans. At startup, a localised robot
  keeps its map instead of being switched to the configured start map
  (`f8417e1`).
- Give RMF a ROS-safe robot name, so LionsBot IDs containing hyphens no
  longer crash the adapter with `InvalidTopicNameError` (`a036bd3`).
- Detect silent robot telemetry WebSocket failures and reconnect both sockets
  so robot status and pose subscriptions are restored automatically.

### Documentation

- Step-by-step Docker quick start using the local Open-RMF stack, everyday
  operation, multi-level sites and lifts, and new troubleshooting entries
  (`5a1ca7f`).
- Multi-level and lift keys in the config template (`5aad0b7`).


## v1.1.1 (2025-03-28)

### Bug Fixes

- Remove jwt token decode to obtain jwt expiry time
  ([`d680841`](https://github.com/lionsbot-official/fleet_adapter_lionsbot/commit/d680841acc29d184c9cde09d42fb89eaf0cf457d))


## v1.1.0 (2025-03-28)

### Features

- Add github workflow to increment release versions
  ([`620ae18`](https://github.com/lionsbot-official/fleet_adapter_lionsbot/commit/620ae18cdea46a42dbd95ad2a8ff500ad3a363da))


## v1.0.0 (2025-03-12)

### Bug Fixes

- Treat navigation as success when robot is near target position
  ([`5ef78ea`](https://github.com/lionsbot-official/fleet_adapter_lionsbot/commit/5ef78ea60606573a9da4095b7b2b9c9f91b75ecc))

### Chores

- Remove unnecessary file
  ([`a9cf007`](https://github.com/lionsbot-official/fleet_adapter_lionsbot/commit/a9cf007b0eec24ceb7774e9869ca438a9a6113c6))

### Features

- Add support for scrubpro and vac robot types
  ([`ab8fc1d`](https://github.com/lionsbot-official/fleet_adapter_lionsbot/commit/ab8fc1df715646f41b600908c473a2c4e19ca633))

- Initialize repo
  ([`a088cef`](https://github.com/lionsbot-official/fleet_adapter_lionsbot/commit/a088ceff4d16b25425efe693ffae536bff487bb8))

- Update broken readme url
  ([`f4f8afd`](https://github.com/lionsbot-official/fleet_adapter_lionsbot/commit/f4f8afd73009d45bd559daede865b7088538e7f3))
