# S01 server deployment and verification — 2026-09-10

## Deployed state

- Server: user@172.168.101.64; workspace: /home/user/Haier_robot_ws.
- Running container: s01-sim; image: s01-sim:fix-20260910-final.
- Old container retained, stopped: s01-sim-backup-20260910.
- Intermediate fix retained, stopped: s01-sim-firstfix-20260910.
- Original image retained: s01-sim:backup-20260910. The old :humble tag was not overwritten.
- Source archive, original container settings, build/test/runtime evidence:
  /home/user/s01-backup-20260910-codex/

## Changes

1. Rename 50 internal hand fixed joints to avoid Gazebo link/joint frame collisions; preserve links and geometry.
2. Add ROHand installed share root to Gazebo resource lookup.
3. Runner no longer deletes the main container for verify/bash; replacement requires explicit stop/rename.
4. Optional ENABLE_GUI=true forwards the authorized DISPLAY/X11 socket; no xhost access relaxation.
5. Dashboard header reports fresh stream count instead of equating ROS import with healthy sensors.
6. Validate converted SDF XML and unique frame names, and detect conversion errors.
7. Provide a basic RViz configuration without MotionPlanning/SRDF dependency, and open_gui.sh.
8. Enable AMCL initial pose at the fixed showroom spawn (0,0,0). Simulation-only; not a hardware localization policy.
9. Add a read-only live verification script and a dependency-reusing hotfix Dockerfile.

## Verified facts

- Actual Humble image: 69 tests passed, no skips.
- Fortress conversion and `ign sdf -k`: Valid.
- All eight HTTP camera endpoints: JPEG bytes, not SVG placeholders; 640x360.
- Eight camera streams and five sensor streams fresh with advancing receive timestamps.
- Five ros2_control controllers active.
- AMCL, planner_server, controller_server, bt_navigator active after a fresh restart without manual initialpose.
- /clock publishes; map to base_footprint TF produces valid transforms after discovery/warmup.
  The bounded tf2_echo probe exits 124 by timeout intentionally; its log includes successful transforms.
- Source/install hands.xacro SHA256:
  689090b96c4ad1abf07692fd8f410e60a3c23225365661c254798e1e94007c2f
- Source/install nav2_sim.yaml SHA256:
  d3a52a5412fa13f85e1d5d9a99fd8c7b5dccc496072aa1ad399de2b9a0695c14
- RViz screenshot: Global Status OK, robot, map, laser and point cloud visible.
- Gazebo brought to foreground with user authorization: showroom, complete robot and hand meshes visually confirmed (gazebo-front.png).
- Browser refreshed and scrolled to top: all eight feeds visually present, header LIVE STREAMS 13/13 (dashboard-final.png).

## Limits / pending

- No navigation goal or robot movement was commanded; trajectory execution is not accepted by these checks.
- Wrist camera views currently show substantial robot-body occlusion; stream availability is accepted, camera viewpoint/task usefulness is not. Camera mounts and/or initial arm pose need a separate geometry check.
- Real-time factor sampled at 0.2463 with GUI and sensors running; performance is not real-time qualified.
- Startup can briefly report missing/extrapolated TF while discovery and simulated time warm up.
- Foxglove bridge is still not launched automatically; mapped port 8765 alone does not provide it. The HTTP dashboard is independent and verified.
- GUI processes are opened manually and are not automatically restored after container restart.

## Use on the server desktop

```bash
xdg-open http://127.0.0.1:8080
```

Gazebo and RViz are already open. If either has been closed, use separate terminals:

```bash
docker exec -it s01-sim bash /ws/src/s01_sim/scripts/open_gui.sh gazebo
```

```bash
docker exec -it s01-sim bash /ws/src/s01_sim/scripts/open_gui.sh rviz
```

Read-only verification (allow simulation startup to settle first):

```bash
python3 /home/user/Haier_robot_ws/src/s01_sim/scripts/verify_live.py
```

## Rollback (only if needed; stops the current simulation)

The original image has the known no-image bug. These commands restore the old container, not a healthy alternative:

```bash
docker stop -t 20 s01-sim
docker rename s01-sim s01-sim-rollback-held
docker update --restart=unless-stopped s01-sim-backup-20260910
docker start s01-sim-backup-20260910
```

The rename target must not already exist. Original source remains recoverable from s01_sim-source.tar.gz in the evidence directory; extract to a separate directory for review rather than overwriting current work blindly.
