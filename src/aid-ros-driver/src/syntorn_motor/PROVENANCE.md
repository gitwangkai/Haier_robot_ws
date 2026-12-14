# syntorn_motor provenance — BLOCKER

Status: **incomplete package, not built, not selected at runtime.**
Recorded during G2 rework (2026-10-27). Do not treat this directory as a working driver.

## What is present

An `install/`-style metadata snapshot, committed into `src/` by submodule commit
`ef250b5` ("feat(ota): update standard.yaml and import syntorn_motor from v1.0.46"):

| Item | Count / value |
|---|---|
| `package.xml` | 1 (`<name>syntorn_motor</name>`, ament_cmake, v0.1.0) |
| `CMakeLists.txt` | **0** |
| `.cpp` / `.hpp` sources | **0 / 1** (only `include/syntorn_drive_sdk.hpp`, 162 lines, header-only SDK shim) |
| `cmake/` | `syntorn_motorConfig.cmake`, `syntorn_motorConfig-version.cmake` |
| `environment/`, `hook/` | generated ament environment hooks |
| `local_setup.*`, `package.*` | generated ament package metadata |
| `config/chassis_driver_config.yaml` | 1 |
| `launch/` | `chassis_control.launch.py`, `single_motor_test.launch.py` |
| `COLCON_IGNORE` | present — `Installed metadata only, missing CMakeLists.txt; retained from existing v1.0.52 underlay` |

`include/syntorn_drive_sdk.hpp` sha256
`65602b2ae17c17aa532f21bcf3708b5ce4fc923b15a8a0bea9be71f4df0e362c`.

## What is missing

The driver implementation. With no `CMakeLists.txt` and no sources there is nothing
to build; the launch files reference an executable that this tree cannot produce.

## Where it was searched

| Location | Result |
|---|---|
| `_codeup/src/aid-ros-driver/src/syntorn_motor` | metadata only (same as here) |
| `/home/aidlux/Haier_robot_ws/src/syntorn_motor` (factory) | **absent** |
| `_codeup/vendor_1_0_52/lib/syntorn_motor` | **absent** |
| `_codeup/vendor_1_0_52/share/syntorn_motor` | **absent** |
| v1.0.52 vendor entity payload (G1 execution_v6, 201 files) | **0 matches** |
| Commit `ef250b5` diff | 35 files, all metadata/config/launch/header — no build recipe |

Remote probe was limited to one read-only pass on 2026-10-27 15:53 CST.

## What is actually selected at runtime

`syntorn_motor` is **not running**. The chassis CAN chain in production is:

```
install/dm_motor/lib/dm_motor/motor_control_node   (dm_motor_node, PID 1646)
install/ros2socketcan_bridge/lib/ros2socketcan_bridge/ros2can_bridge (can2_bridge_node, PID 2037)
```

Observed via `pgrep -af 'syntorn|dm_motor|motor_control'` — no `syntorn` process,
and `syntorn` appears nowhere in the systemd cgroup tree.

## Consequence for the merge

* `COLCON_IGNORE` keeps it out of the build, so it cannot break G3 compilation.
* It must **not** be treated as a delivered driver, and no claim may be made that the
  Syntron DS/RS servo path is available in the merged workspace.
* If a future gate needs that hardware path, the real implementation has to be
  obtained from the vendor or the original v1.0.46 OTA underlay and re-imported with
  a build recipe. That is a **blocker** for any release that claims Syntron support;
  it is not a blocker for the current chassis (`dm_motor`), which is unaffected.

## rework_v6 (2026-10-27): import fingerprint and the remaining provenance gap

Two facts verified this round, one gap that only the user/site can close:

1. **The import has not drifted**: `git diff ef250b5 HEAD -- src/syntorn_motor` touches
   only `COLCON_IGNORE` (comment text) and `PROVENANCE.md` itself. All 35 imported
   payload files are byte-identical to commit `ef250b5` today.
2. **Per-file fingerprint** (sha256 at `ef250b5`, truncated to 16 hex chars; the full
   digest is reproducible with `git show ef250b5:<path> | shasum -a 256`). When the
   v1.0.46 OTA underlay becomes available, compare these to close the provenance chain
   byte-by-byte. `include/syntorn_drive_sdk.hpp` full digest:
   `65602b2ae17c17aa532f21bcf3708b5ce4fc923b15a8a0bea9be71f4df0e362c`.

| file | sha256 (at ef250b5) |
|---|---|
| `cmake/syntorn_motorConfig-version.cmake` | `5df7fb3481e15484…` |
| `cmake/syntorn_motorConfig.cmake` | `6d13b9fd64d74771…` |
| `config/chassis_driver_config.yaml` | `73dc3f684fa86e62…` |
| `environment/ament_prefix_path.dsv` | `c4797d0a0670c70b…` |
| `environment/ament_prefix_path.sh` | `6658f14efe913e29…` |
| `environment/path.dsv` | `3f2cdf6234ea2525…` |
| `environment/path.sh` | `abe10a0452bc4b93…` |
| `hook/cmake_prefix_path.dsv` | `7ab2eb0a25c282f9…` |
| `hook/cmake_prefix_path.ps1` | `0c7394c1d89765de…` |
| `hook/cmake_prefix_path.sh` | `ee9849def404b669…` |
| `hook/ld_library_path_lib.dsv` | `038195297fbe5e22…` |
| `hook/ld_library_path_lib.ps1` | `c6e5dc5fc7ca92a5…` |
| `hook/ld_library_path_lib.sh` | `535fe00314bc8acd…` |
| `hook/path.dsv` | `0407354ecdf2f7f6…` |
| `hook/path.ps1` | `2ecc7471768db47d…` |
| `hook/path.sh` | `0cb5a19378c1ece8…` |
| `hook/pythonpath.dsv` | `cfce05cf41576f99…` |
| `hook/pythonpath.ps1` | `fa6f7248f005ec99…` |
| `hook/pythonpath.sh` | `bf815589093fe891…` |
| `hook/pythonscriptspath.dsv` | `0407354ecdf2f7f6…` |
| `hook/pythonscriptspath.ps1` | `2ecc7471768db47d…` |
| `hook/pythonscriptspath.sh` | `0cb5a19378c1ece8…` |
| `include/syntorn_drive_sdk.hpp` | `65602b2ae17c17aa…` |
| `launch/chassis_control.launch.py` | `afb124e98987b6fd…` |
| `launch/single_motor_test.launch.py` | `17c37ad3b734919b…` |
| `local_setup.bash` | `41b30b6c107da94a…` |
| `local_setup.dsv` | `a45f7427ed7f881b…` |
| `local_setup.sh` | `e83f2a534c28c5b7…` |
| `local_setup.zsh` | `56942873096201f4…` |
| `package.bash` | `6c178de82da00e22…` |
| `package.dsv` | `9bbe11eab3ce83d6…` |
| `package.ps1` | `53cef932dd4444ed…` |
| `package.sh` | `a98d680573a89ad3…` |
| `package.xml` | `e255084f768f9413…` |
| `package.zsh` | `b854dad0e4899f91…` |


3. **Remaining gap (explicit blocker for Syntron support only)**: the import source,
   the v1.0.46 OTA package / underlay, is not present in this workspace and the robot
   is unreachable this round. Until it (or a robot-side `install/syntorn_motor` tree)
   is provided, "imported from v1.0.46" rests on the commit message of `ef250b5` alone.
   Materials that would close it, in order of preference:
   - the v1.0.46 OTA package file itself (full, unmodified);
   - a robot-side tar of `~/Haier_robot_ws/install/syntorn_motor` (v1.0.46 runtime);
   - a vendor build tree / source drop with a `CMakeLists.txt` and the
     `differential_drive_node` implementation.

