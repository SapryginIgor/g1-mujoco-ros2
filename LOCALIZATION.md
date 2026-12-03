# 3D Localization on a Saved FAST-LIO Map

The robot can now find where it is inside a 3D point-cloud map that was saved earlier.

- **How it works:** the live lidar scan is matched against the saved map with ICP.
- **Output:** the result is published as the TF transform `map → camera_init`.
- **Origin:** this is a ROS 2 Jazzy port of the `global_localization.py` node from
  [HViktorTsoi/FAST_LIO_LOCALIZATION](https://github.com/HViktorTsoi/FAST_LIO_LOCALIZATION) (ROS 1).
- **Status:** it works in the MuJoCo sim. It is not yet connected to Nav2; see [Limitations / next steps](#limitations--next-steps).

## Contents

- [Why it's needed](#why-its-needed)
- [How it works](#how-it-works)
- [Files](#files)
- [Setup](#setup)
- [Usage](#usage)
- [Checking that it works](#checking-that-it-works)
- [Reference](#reference)
- [Limitations / next steps](#limitations--next-steps)
- [Ubuntu 24.04 / ROS 2 Jazzy build notes](#ubuntu-2404--ros-2-jazzy-build-notes)

## Why it's needed

FAST-LIO is odometry.
- **What it reports:** the robot's pose relative to wherever FAST-LIO was started, in the frame `camera_init`.
- **What it can't tell you:** where that start point is in a map you made earlier.
- **It also drifts:** the error grows slowly the longer it runs.

Localization answers one question: **where is `camera_init` in the saved map?** That answer is the transform `T_map_to_odom`.

```
map ──(this node, ICP)──▶ camera_init ──(FAST-LIO odometry)──▶ body (lidar)
```

TF chains the two links together. `map → body` is then the robot's pose on the saved map.

## How it works

1. **Load the map.** The saved `.pcd` is downsampled to 0.4 m voxels for ICP. A denser 0.1 m copy is published on `/global_map` for RViz.
2. **Take an initial guess** for `T_map_to_odom`. The default is identity: "FAST-LIO started where mapping started".
   - **Why that's usually right:** after a sim reset the robot is back at the mapping start pose.
   - **Other options:** pass `initial_pose:="[x, y, yaw]"`, or click *2D Pose Estimate* in RViz.
3. **Every 2 s:**
   1. Take the latest scan from FAST-LIO (`/cloud_registered`). It is already in `camera_init`.
   2. Crop the map to the area around the robot.
   3. Run coarse ICP (scale 5), then fine ICP (scale 1), starting from the current guess.
4. **Accept the match** only if *fitness* (the fraction of scan points that found a map point nearby) is above 0.95.
   - **If accepted:** update `T_map_to_odom` and use it as the next guess.
   - **If rejected:** keep the previous value.
5. **Broadcast TF** `map → camera_init` at 20 Hz.
   - **Why 20 Hz when the value changes every 2 s:** TF needs fresh timestamps.
   - **Before the first accepted match:** nothing is broadcast, so the `map` frame does not exist yet.

## Files

| File | What it is |
|---|---|
| `src/mujuco_sim/mujuco_sim/global_localization.py` | The localization node |
| `src/mujuco_sim/launch/localization.launch.py` | FAST-LIO + localization + RViz (`start_sim:=true` also starts the sim and controller) |
| `src/mujuco_sim/localization.rviz` | RViz layout: saved map, live scan, estimated pose |
| `pyproject.toml`, `uv.lock`, `.python-version` | Recipe for the Python venv (open3d) |
| `sim_env.sh` | `source` it in any terminal that talks to the sim (ROS + domain 1 + CycloneDDS) |
| `src/maps/*.pcd` | Saved FAST-LIO maps |

## Setup

These steps are done once, on top of the normal workspace build. For Jazzy-specific fixes, see the [build notes](#ubuntu-2404--ros-2-jazzy-build-notes) below.

### 1. Python venv with open3d

ROS 2 Jazzy doesn't package open3d. It lives in a [uv](https://docs.astral.sh/uv/) venv in `.venv`:

```bash
cd ~/g1-mujoco-ros2-nav-sim-G1-MuJoCo-ROS2-
uv venv --system-site-packages   # keep ROS's system Python packages visible
uv sync                          # installs open3d from uv.lock
```

The node must run with **this venv's Python**. `localization.launch.py` already does that via `prefix=`. To run the node by hand, use `ros2 run --prefix "$PWD/.venv/bin/python" ...`.

Why `--prefix` rather than relying on the script's shebang:
- **With `--symlink-install`,** colcon writes the start script with `#!/usr/bin/python3`, and that Python has no open3d.
- **Without it,** `setup.cfg` makes the shebang `#!/usr/bin/env python3`. That only finds the venv if the venv is activated.
- **`--prefix`** works in both cases.

### 2. Build

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select mujuco_sim
```

Without `--symlink-install`, rebuild after every edit to the Python files. Otherwise the old copy in `install/` keeps running.

## Usage

Run everything from the workspace root and `source sim_env.sh` in every terminal.

### Step 1: make a map (once per environment)

```bash
ros2 launch mujuco_sim map.launch.py
```

1. In the `g1_ctrl` terminal, stand the robot up: Passive → FixStand → Velocity. Then press reset in MuJoCo.
2. Walk the robot around with `w/s/a/d/q/e`. `space` stops it.
3. Save the map. Ctrl+C does **not** save it:
   ```bash
   ros2 service call /map_save std_srvs/srv/Trigger {}
   ```
   FAST-LIO writes to `./src/maps/vln_fastlio_map.pcd`, relative to the directory the launch was started from. This overwrites the existing file, so copy it to a new name if you want to keep it.
4. Before saving, make sure no old `g1_ctrl` is still running. Two controllers fight over the robot, and the resulting map is full of junk.
   - **What a bad map looks like:** points far below the floor, or tens of metres away.
   - **Automatic cleanup:** `g1_nav_sim.launch.py` now kills leftover `g1_ctrl` processes on start and on shutdown.

### Step 2: localize on the map

Start FAST-LIO only once the robot is standing still at its start pose. A MuJoCo reset teleports the robot, and a FAST-LIO that is already running can't follow that jump: it diverges (odometry hundreds of metres away), and every match is rejected with fitness 0.

1. Terminal 1, start the sim and controller:
   ```bash
   ros2 launch mujuco_sim g1_nav_sim.launch.py
   ```
2. In the `g1_ctrl` terminal: Passive → FixStand → Velocity, then press reset in MuJoCo. The robot is back at the mapping start pose. Wait until it stands still.
3. Terminal 2, start FAST-LIO, localization and RViz:
   ```bash
   ros2 launch mujuco_sim localization.launch.py
   ```

`start_sim:=true` does both in one launch, but FAST-LIO then starts on an 8 s timer, whether or not the robot is standing yet.

Optional arguments:

```bash
# a different map
ros2 launch mujuco_sim localization.launch.py map_path:=$PWD/src/maps/my_map.pcd
# FAST-LIO starts elsewhere in the map: give the guess [x, y, yaw] (m, m, rad)
ros2 launch mujuco_sim localization.launch.py initial_pose:="[2.0, -1.0, 1.57]"
# click the guess in RViz with "2D Pose Estimate" instead
ros2 launch mujuco_sim localization.launch.py wait_for_initial_pose:=true
```

To run only the node, for example next to an already running `map.launch.py`:

```bash
ros2 run --prefix "$PWD/.venv/bin/python" mujuco_sim global_localization \
  --ros-args -p map_path:=$PWD/src/maps/vln_fastlio_map.pcd
```

### What you see in RViz (`localization.rviz`)

| Display | Meaning |
|---|---|
| grey points | saved map (`/global_map`) |
| green points | live scan (`/cloud_registered`) |
| sphere | estimated robot pose: grey until the first accepted match, then magenta |
| cyan line | FAST-LIO path |
| orange points (off by default) | the part of the map ICP matched against (`/submap`) |

- **When it's working:** the green scan lies on the grey walls.
- **Until the first match is accepted:** RViz reports that frame `map` does not exist. That's expected.

## Checking that it works

- **Logs.** Every 2 s the node prints `Match OK: fitness …, map->camera_init x=… y=… yaw=…`, or `Match rejected: fitness …`.
- **TF.** `ros2 run tf2_ros tf2_echo map camera_init` shows the correction, and `tf2_echo map body` shows the robot pose in the map.
- **Known answer.** After a sim reset, `map → camera_init` should be close to identity: a few cm and a few degrees.
- **Perturbation test.** Start with a wrong `initial_pose` and see where it still converges and where it gets rejected. For example, a guess 2 m and 90° off is rejected, with fitness 0.944.
- **Ground truth (sim only).** `/odom` from `unitree_mujoco_shm_bridge` is MuJoCo's true pose. Distances travelled according to `map → body` and according to `/odom` should agree to within a few cm. The two frames have different origins and reference points (lidar vs. pelvis), so compare *changes*, not raw values.

## Reference

### Parameters

| Parameter | Default | Meaning |
|---|---|---|
| `map_path` | (required) | Absolute path to the `.pcd` map |
| `initial_pose` | `[0.0, 0.0, 0.0]` | Initial guess for `map → camera_init` as `[x, y, yaw]`. A string like `"[2, -1, 1.57]"` is also accepted. |
| `wait_for_initial_pose` | `false` | `true`: ignore `initial_pose` and wait for `/initialpose` (RViz *2D Pose Estimate*). Only valid right after FAST-LIO starts. |

Tuning constants at the top of `global_localization.py`:

| Constant | Value | Meaning |
|---|---|---|
| `MAP_VOXEL_SIZE` | 0.4 m | Map resolution for ICP |
| `SCAN_VOXEL_SIZE` | 0.1 m | Scan resolution for ICP |
| `DISPLAY_VOXEL_SIZE` | 0.1 m | Resolution of the `/global_map` copy sent to RViz |
| `FREQ_LOCALIZATION` | 0.5 Hz | How often ICP runs |
| `LOCALIZATION_TH` | 0.95 | Minimum fitness for a match to be accepted |
| `FOV` | 6.28 rad | Lidar field of view; 360° for the Mid360 |
| `FOV_FAR` | 40 m | How far from the robot map points are kept for matching |

### Topics and TF

| | Name | Type |
|---|---|---|
| in | `/cloud_registered` | `sensor_msgs/PointCloud2`: FAST-LIO scan, in `camera_init` |
| in | `/Odometry` | `nav_msgs/Odometry`: FAST-LIO `camera_init → body` |
| in | `/initialpose` | `geometry_msgs/PoseWithCovarianceStamped`: only with `wait_for_initial_pose:=true` |
| out | TF `map → camera_init` | 20 Hz, only after the first accepted match |
| out | `/map_to_odom` | `nav_msgs/Odometry`: the same correction, published after each accepted match |
| out | `/global_map` | `sensor_msgs/PointCloud2`: published once, **Transient Local** (in RViz set Durability Policy to Transient Local) |
| out | `/submap` | `sensor_msgs/PointCloud2`: map crop used for ICP (every 10th point) |
| out | `/cur_scan_in_map` | `sensor_msgs/PointCloud2`: the scan republished with frame `camera_init` |
| out | `/localization_marker` | `visualization_msgs/Marker`: sphere at the estimated pose |

## Limitations / next steps

- **Not connected to Nav2 yet.** `nav.launch.py` runs `fastlio_tf_bridge`, which publishes a fixed identity `map → odom` and uses a 2D occupancy map. To use this localization for navigation:
  1. Make the bridge publish `map → odom` from `/map_to_odom` (or from TF `map → camera_init`).
  2. Make a 2D occupancy grid that lines up with the 3D map frame.
- **Fitness doesn't discriminate well.** In this small apartment (about 16 × 11 m), good matches score 1.000, while a guess 2 m and 90° off still scores 0.944.
  - **Cause:** the fine ICP stage accepts any map point within 1 m as a match.
  - **To make rejection stricter:** use the ICP `inlier_rmse`, or recompute fitness with a tighter distance, for example 0.2 m.
- **Needs a roughly correct initial guess.** ICP finds the *nearest* good alignment, not *the* global one. Starting far from the mapping start pose needs `initial_pose` or a click.
- **`/initialpose` is treated directly as `map → camera_init`.** That's only correct right after FAST-LIO starts, while `camera_init ≈ body`. A click after the robot has walked around gives the wrong guess. The exact formula is `T_map_to_odom = T_map_to_body_clicked @ inverse(T_odom_to_body)`.
- **Sim only so far.** For the real Mid360, use `MODE = "real"` in `map.launch.py`, check `FOV`/`FOV_FAR`, and use domain 0. This hasn't been tested.
- **FAST-LIO divergence is not detected.** If FAST-LIO diverges (for example after the robot falls, or after the sim is paused for a long time), its odometry runs off to huge values and every match is rejected with fitness 0. Restart FAST-LIO; the node itself has no way to recover from that.

## Ubuntu 24.04 / ROS 2 Jazzy build notes

The upstream workspace targets Foxy/Humble. These changes were needed to build and run it on Jazzy:

| File | Change | Why |
|---|---|---|
| `src/unitree_rl_mjlab/deploy/robots/g1/CMakeLists.txt`, `src/unitree_mujoco/simulate/CMakeLists.txt` | `-Wl,--disable-new-dtags,-rpath,<unitree_sdk2 lib>` | Unitree SDK and ROS each ship a `libddsc` (CycloneDDS). Loading ROS's one crashes with `free(): invalid pointer`. DT_RPATH takes precedence over `LD_LIBRARY_PATH`, so the SDK's copy wins without any env tweaks. |
| `src/unitree_mujoco/simulate/src/joystick/jstest.cc`, `src/Livox-SDK2/sdk_core/comm/define.h`, `src/Livox-SDK2/sdk_core/logger_handler/file_manager.h` | `#include <cstdint>` | Newer GCC no longer pulls in the fixed-width integer types implicitly |
| `.gitignore` | `log/` → `/log/` | The old pattern also hid `src/unitree_sdk2/include/unitree/common/log/`, so those headers were missing from the repo (now restored) |
| `src/livox_ros_driver2/package.xml` | copy `package_ROS2.xml` to `package.xml`; build with `-DROS_EDITION=ROS2 -DDISTRO_ROS=jazzy` | Needed by FAST-LIO. `package.xml` is git-ignored by the driver (its `build.sh` normally copies it), so this step has to be repeated on a fresh clone |
| `src/mujuco_sim/launch/*.launch.py` | `WS_SRC` path points to this workspace | Paths were hard-coded to the author's machine |
| `src/mujuco_sim/launch/g1_nav_sim.launch.py` | kills leftover `g1_ctrl` on start and on shutdown | `g1_ctrl` runs in its own gnome-terminal and survives Ctrl+C. Leftover controllers fight the new one: the robot falls or moves by itself, and FAST-LIO reports "No Effective Points". |
| `src/mujuco_sim/setup.cfg` | `[build_scripts] executable = /usr/bin/env python3` | Lets an activated venv's Python run the nodes (non-symlink builds only) |

The sim uses `ROS_DOMAIN_ID=1` with CycloneDDS on loopback. A terminal on any other domain won't see its topics or services, so `source sim_env.sh` first.
