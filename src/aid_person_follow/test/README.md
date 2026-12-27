# `aid_person_follow` Unit Tests

Offline stdlib `unittest` suite covering geometry helpers, ReID target identity
state machine, ByteTrack-style `SimpleTracker`, `PersonPathPlannerNode` standoff
planning/lost-target handling/idle gating, and `PersonTrackerNode` idle gating
and lazy TF/QNN initialization.

## Running Locally (macOS / Linux, no ROS 2 runtime required)

```bash
PYTHONDONTWRITEBYTECODE=1 /usr/bin/python3 -m unittest discover -s src/aid_person_follow/test -v
```

## Suites

- `test_geometry_utils.py`: `wrap_angle`, quaternion rotation/yaw extraction,
  `transform_point`, `clamp`.
- `test_target_identity.py`: ReID feature normalization, `box_iou`, `TargetIdentity`
  lock/track/loss/reacquire confirmation, clean & separation gates, `reset()`.
- `test_simple_tracker.py`: two-stage IoU association, velocity prediction,
  appearance-assisted re-link, `max_lost` pruning and `max_tracks` cap.
- `test_path_planner.py`: `.py`/`.launch.py` parameter default alignment
  (`keep_last_goal_on_lost=False`, `close_hysteresis=0.15`,
  `cmd_vel_topic="/cmd_vel_follow"`), lazy `TransformListener` creation, idle
  `tick()`/`_rot_tick()` gating, standoff geometry, straight-line path,
  stop-on-lost (`keep_last_goal_on_lost=False`), and optional frozen-goal mode.
- `test_tracker_idle_gating.py`: `on_cloud`/`on_scan`/`on_image` idle gating
  when `enable=False & preview=False`, deferred `TransformListener` and
  `QNNPersonTracker` instantiation, `preview=True` overlay permission,
  `on_select_box` lazy initialization, and `shutdown()` safety when `tracker is None`.
