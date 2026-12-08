# ros-pyorbslam3

ROS 2 node for [ORB-SLAM3](https://github.com/UZ-SLAMLab/ORB_SLAM3) visual and
visual-inertial SLAM, built on the [pyorbslam3](https://github.com/Vulcan758/pyorbslam3)
Python bindings (`pip install pyorbslam3`). There is no ORB-SLAM3 build step: the
wheel ships it.

- All six sensor modes: mono, stereo, RGB-D, each with or without IMU
- REP-105 outputs: pose of `base_link` in `map`, `map → odom` or `map → base_link` TF
- Odometry, pose, path, tracked map points, tracking status, `/diagnostics`
- Services: reset, reset active map, localization mode, save trajectory
- Dataset player for EuRoC / TUM-VI folders (no bag conversion), with lockstep playback
- Presets for TUM-VI, EuRoC, RealSense D435i and ZED 2i
- ROS 2 **Humble** (Ubuntu 22.04) and **Jazzy** (Ubuntu 24.04)

## Install

On Ubuntu 22.04 or 24.04, `scripts/install.sh` does all of the steps below,
plus the RealSense driver and udev rules (`bash scripts/install.sh --help` lists
the options). It is safe to re-run. To do it by hand:

```bash
# 1. pyorbslam3 (manylinux wheel, includes ORB-SLAM3)
pip install 'pyorbslam3>=0.1.4'                              # Humble
pip install --break-system-packages 'pyorbslam3>=0.1.4'      # Jazzy (externally managed system Python)
sudo apt install libgl1 libegl1 libopengl0 libsm6   # runtime libs, present on any desktop

# 2. this repo
mkdir -p ~/ros_ws/src && cd ~/ros_ws/src
git clone https://github.com/Vulcan758/ros-pyorbslam3
cd ~/ros_ws
rosdep install --from-paths src --ignore-src -y --skip-keys python3-pyorbslam3-pip
colcon build
source install/setup.bash
```

pyorbslam3 is not in rosdistro. To let rosdep install it too, register the key
shipped in `rosdep/`:

```bash
echo "yaml file://$HOME/ros_ws/src/ros-pyorbslam3/rosdep/pyorbslam3.yaml" \
  | sudo tee /etc/ros/rosdep/sources.list.d/50-pyorbslam3.list
rosdep update
```

The ORB vocabulary (`ORBvoc.txt`) downloads automatically on first start to
`~/.cache/pyorbslam3`.

## Docker

The image holds everything: ROS 2 Jazzy, this node, pyorbslam3 with the ORB
vocabulary, the RealSense driver, RViz and rosbag2 with MCAP. It runs on any
x86_64 Linux host with Docker, whatever ROS the host has (or none).

One-time setup on each machine (needs sudo):

```bash
git clone https://github.com/Vulcan758/ros-pyorbslam3 && cd ros-pyorbslam3
bash docker/setup-host.sh --install-docker --data ~/datasets   # folder with your bags
docker compose pull shell     # or build it locally: docker compose build shell
```

`setup-host.sh` installs Docker if asked, installs the RealSense udev rules and
writes `.env` (your user and group ids, `DATA_DIR`, `ROS_DOMAIN_ID`). Log out and
back in once if it added you to the `docker` group.

Then, from the repository folder:

```bash
docker compose up live                       # D435i plugged in: live SLAM + RViz
SENSOR=rgbd_imu docker compose up live       # stereo_imu (default) | stereo | rgbd_imu | rgbd
BAG=stereo/<bag folder> docker compose up bag     # replay a bag from DATA_DIR
docker compose exec live save_trajectory myrun    # (or exec bag) -> results/myrun_frames.tum, _keyframes.tum
docker compose run --rm shell                # shell with ROS and the workspace sourced
```

Stop with Ctrl+C. `docker compose --profile '*' down` removes the stopped containers
(plain `docker compose down` skips services that have a profile, which all of these do).
`docker compose up bag` with no `BAG` lists the bags it finds. SLAM keeps
running after playback ends, so save the trajectory before stopping.
`RVIZ=false` runs without a window (e.g. over SSH).

- Containers run as you (`PUID`/`PGID` in `.env`), so files in `results/` are yours.
- Host networking and IPC: nodes in the container and on the host talk to each
  other, including over shared memory. Set the same `ROS_DOMAIN_ID` on both.
- `live` is privileged with `/dev` mounted, so the camera is found again after it
  resets or reconnects; it uses the host's udev permissions.
- RViz uses the GPU through `/dev/dri` (Intel/AMD). With NVIDIA's driver it falls
  back to software rendering.
- Offline machines: `docker save ghcr.io/vulcan758/ros-pyorbslam3:jazzy | gzip > pyorbslam3.tar.gz`,
  copy it over, `docker load < pyorbslam3.tar.gz`.
- The image is built and pushed to GHCR by `.github/workflows/docker.yml` on every
  push to `main` (tag `jazzy`). To use an image of another branch, run that workflow
  on the branch and set `IMAGE=ghcr.io/vulcan758/ros-pyorbslam3:jazzy-<branch>`.

## Quick start: TUM-VI or EuRoC folder

```bash
ros2 launch pyorbslam3_ros dataset.launch.py dataset:=tumvi \
    dataset_path:=/data/dataset-room1_512_16 sensor:=stereo_imu rviz:=true
```

`sensor` is `mono`, `mono_imu`, `stereo` or `stereo_imu`; `dataset:=euroc` for
EuRoC (`V1_01_easy` etc.).

Playback is **lockstep** by default: each frame is sent once the previous one
has been tracked, so results do not depend on how fast the machine is.
`lockstep:=false rate:=0.5` plays in (scaled) real time instead. ORB-SLAM3 must
then keep up, or frames are dropped. On a laptop CPU ORB-SLAM3 typically tracks
TUM-VI at 5–7 fps, below the 20 fps the camera recorded.

## Cameras

```bash
# RealSense D435i (realsense2_camera installed)
ros2 launch pyorbslam3_ros d435i.launch.py sensor:=stereo_imu start_camera:=true rviz:=true
# ...or replay a bag recorded from the driver (played with --clock once the node is ready)
ros2 launch pyorbslam3_ros d435i.launch.py sensor:=stereo_imu bag:=/path/to/bag_folder rviz:=true

# ZED 2i through the SDK-less driver from the orbulation package
ros2 launch pyorbslam3_ros zed2i.launch.py sensor:=stereo_imu start_camera:=true
```

D435i modes: `stereo_imu` (recommended: global-shutter IR pair), `stereo`,
`rgbd_imu`, `rgbd`. With `start_camera:=true` the driver is configured with
the settings SLAM needs:
- `unite_imu_method:=2`, without which there is no combined IMU topic.
- The IR emitter is off for the stereo modes, since its dot pattern ruins feature
  matching.
- `align_depth` is on for RGB-D.

The launch file subscribes to the images with reliable QoS
(`reliable_images:=true`, node parameter `reliable_image_qos`) and to the IMU
with best effort, matching what the driver publishes. Best effort is not enough
for the images. Each 640×480 IR frame is 300 KB, and the driver publishes the
left and right frames back to back. Fast DDS's shared-memory transport gives
each reader a 512 KB segment by default, so the second frame often does not
fit and a best-effort reader drops it. On USB 3 this left the right stream at
2–6 Hz of 30, and stereo tracking ran at 2–15 fps. On USB 2 the frames arrive
spaced out, which hid the problem. A reliable subscription gets every frame
(retransmitted when the segment is full). A Fast DDS profile with a larger SHM
`segment_size` also works, but every process has to load it.

The apt driver (`ros-$ROS_DISTRO-realsense2-camera`) does not install
librealsense's udev rules. Without them the IMU device is root-only, and the
inertial modes get no IMU data. Install the rules once, then replug the camera:

```bash
sudo curl -fsSL -o /etc/udev/rules.d/99-realsense-libusb.rules \
  https://raw.githubusercontent.com/IntelRealSense/librealsense/v2.56.5/config/99-realsense-libusb.rules
sudo udevadm control --reload-rules && sudo udevadm trigger
```

The bundled `d435i_*.yaml` files hold the factory calibration of one
particular unit. For a different D435i, read its calibration with
`rs-enumerate-devices -c` and update the files as their header describes.

ZED 2i bags recorded before the driver applied its −80 ms image-time
correction can be replayed with `use_sim_time:=true image_time_offset:=-0.08`
and `ros2 bag play <bag> --clock`. A 90 s handheld ZED 2i bag replayed in real
time tracked 1305 of 1306 processed frames in `stereo_imu` (IMU initialized
after about 3 s, no resets) and 1607 of 1610 in `stereo`.

Inertial modes need motion to initialize. Rotate and accelerate the camera
for a few seconds after start; poses appear once the IMU is initialized.
**Keep the camera moving (walking works best) for the first ~15–20 s after
tracking starts.** Until ORB-SLAM3's second inertial refinement (`VIBA 2`) has
run, it discards the map ("Not enough motion for initializing. Reseting...")
whenever the camera moves less than 2 cm between keyframes. Waving the camera
and then holding it still resets the map each time. Once that window has
passed, pausing is fine.

## Your own camera

```bash
ros2 launch pyorbslam3_ros slam.launch.py sensor:=stereo_imu \
    settings_file:=/path/to/my_camera.yaml \
    left_image:=/my/left/image_raw right_image:=/my/right/image_raw imu:=/my/imu
```

The settings file is a normal ORB-SLAM3 YAML (see `pyorbslam3_ros/config/orbslam3/`
for examples). The node checks it at startup for the mistakes that otherwise
crash or silently break ORB-SLAM3:
- `Camera.type: "Rectified"` with stereo, which segfaults upstream. Use `PinHole`
  with `Camera2` and `Stereo.T_c1_c2` instead.
- A missing or identity `IMU.T_b_c1`.
- Depth units that don't match `RGBD.DepthMapFactor`.

The node also needs the TF from `base_frame` to the camera's optical frame (the
image `header.frame_id`), so it can report the pose of your robot rather than
the camera.

## Interface

**Subscribed** (remap at launch; only those the `sensor` needs):

| Topic | Type | Used by |
|---|---|---|
| `image` | `sensor_msgs/Image` | mono, mono_imu |
| `left/image`, `right/image` | `sensor_msgs/Image` | stereo, stereo_imu |
| `rgb/image`, `depth/image` | `sensor_msgs/Image` | rgbd, rgbd_imu |
| `imu` | `sensor_msgs/Imu` (rad/s, m/s²) | *_imu |

Supported encodings:
- Camera images: `mono8`, `rgb8`, `bgr8`, `rgba8` and `bgra8`. All are converted
  to grayscale without cv_bridge.
- Depth images: `16UC1` (mm) and `32FC1` (m).

**Published** (node name `orbslam3`):

| Topic | Type |
|---|---|
| `~/odometry` | `nav_msgs/Odometry`: `map` → `base_frame`, finite-difference twist in the body frame. Jumps when ORB-SLAM3 corrects its map (see [Map jumps](#map-jumps-and-odometry_continuous)) |
| `~/odometry_continuous` | `nav_msgs/Odometry`: `continuous_frame` (`slam_odom`) → `base_frame`. Never jumps, drifts; for an EKF |
| `~/pose` | `geometry_msgs/PoseStamped` |
| `~/path` | `nav_msgs/Path` (published poses; not loop-closure corrected) |
| `~/tracked_points` | `sensor_msgs/PointCloud2`: map points seen in the current frame |
| `~/tracking_status` | `pyorbslam3_ros_msgs/TrackingStatus` |
| `/diagnostics` | `diagnostic_msgs/DiagnosticArray` |
| `/tf` | `map → odom` (`tf_mode: map_odom`, default) or `map → base_frame` (`map_base`) |

All outputs are stamped with the image stamp. Poses are only published while
tracking is `OK` (or `OK_KLT`): nothing while ORB-SLAM3 is lost, and in inertial
modes nothing before the IMU is initialized (`publish_before_imu_init`).
`~/tracking_status` is published for every frame; its `pose_valid` says whether this
frame had a pose, and `map_jumps` counts the jumps of the `map`-frame pose.

**Services**:

| Service | Type |
|---|---|
| `~/reset` | `std_srvs/Trigger` |
| `~/reset_active_map` | `std_srvs/Trigger` |
| `~/set_localization_mode` | `std_srvs/SetBool` |
| `~/save_trajectory` | `pyorbslam3_ros_msgs/SaveTrajectory` (`tum` / `euroc` / `kitti`, optionally keyframes only; `frame`: `sensor` or `base`) |

```bash
ros2 service call /orbslam3/save_trajectory pyorbslam3_ros_msgs/srv/SaveTrajectory \
  "{path: /tmp/traj.txt, format: tum, frame: base}"
```

ORB-SLAM3's writers differ in whose pose they save and relative to what. With
`frame: sensor` (or empty) the file is exactly what ORB-SLAM3 writes; `frame: base`
re-expresses the same poses for `base_frame`:

| Format | ORB-SLAM3 writes the pose of | relative to | With `frame: base`, `base_frame` relative to |
|---|---|---|---|
| `tum`, `kitti` | the camera (every mode) | the camera at the first keyframe | `base_frame` at the first keyframe |
| `euroc` | the IMU body (inertial), else the camera; largest map only | that sensor at the first keyframe | `base_frame` at the first keyframe |
| `tum`, `euroc` keyframes | as above | ORB-SLAM3's world | the `map` frame, like `~/odometry` |

ORB-SLAM3 can't save plain `mono` as KITTI or as per-frame TUM; those requests are
rejected.

**Parameters**: every parameter with its default and a comment is in
[`config/params/slam_node.example.yaml`](pyorbslam3_ros/config/params/slam_node.example.yaml).

### Frames

| Mode | `map` frame |
|---|---|
| Inertial | ORB-SLAM3's world after IMU initialization: gravity-aligned (z up), metric, arbitrary yaw. Poses are held back until then (`publish_before_imu_init`), because ORB-SLAM3 rotates (and for mono, rescales) the map at that point. |
| Non-inertial | The initial pose of `base_frame`, so the robot starts at the origin facing +x. It is only level if the robot started level. |

### Map jumps and `~/odometry_continuous`

ORB-SLAM3 moves its whole map when it learns something new, and the `map`-frame
pose (`~/odometry`, `~/pose`, `map → odom`) jumps with it:
- at IMU initialization and the inertial refinements about 5 and 15 s later, when
  gravity, scale and biases are re-estimated;
- at loop closures and map merges;
- after tracking loss, when a new map starts with a new origin.

Before pyorbslam3 0.1.4, the inertial refinements and the global BA after a loop
closure could also move the whole map rigidly, origin included, by metres (ORB-SLAM3
fixes no keyframe in that optimization). 0.1.4 keeps the map's first keyframe at its
position and heading, so map coordinates stay put; on a D435i the jump at the second
refinement went from 1–4.5 m to none.

That follows REP-105 (`map` may jump) and is what a global pose source should do.
It breaks anything that expects smooth odometry, such as an EKF fusing velocity or
pose differences, or a controller.

`~/odometry_continuous` chains the frame-to-frame motion instead. A step that departs
from a constant-velocity prediction by more than `jump_translation_threshold` (0.1 m)
or `jump_rotation_threshold` (0.05 rad), plus an allowance that grows with the time
step, is a map jump; the prediction replaces it. So does the first step after frames
without a pose (tracking loss). Gaps up to `twist_max_dt` are bridged at the last
velocity; longer gaps assume no motion, since the camera saw nothing. Corrections
below the thresholds pass through. The output is continuous and drifts like any
odometry; it starts out equal to the `map` pose, and `continuous_frame` isn't
published on TF. Whatever the robot does while tracking is lost is missing from it:
fuse it with an IMU (and wheel odometry, GNSS) to cover such gaps.

The twist of both `~/odometry` and `~/odometry_continuous` comes from this continuous
track, so it has no spikes at map jumps. At a jump, and after a gap, the twist is
marked unknown (covariance −1).

In an EKF such as `robot_localization`, `~/odometry_continuous` is the source of
relative motion and `~/odometry` (or GNSS) the absolute one; set `publish_tf: false`
when the EKF owns the TF tree. That integration hasn't been tested yet.

## Results

On TUM-VI `dataset-room1_512_16` through `dataset.launch.py` (lockstep),
scored against mocap with a sim(3) alignment:

| Mode | Runs | Frames tracked | Final trajectory ATE | Live `~/odometry` ATE (whole run) | Live ATE, settled ² | Live scale | Map z vs gravity |
|---|---|---|---|---|---|---|---|
| `stereo_imu` | 6 | 98.1–98.7 % | 0.74–0.77 cm | 3.1–5.2 cm | 1.01–1.05 cm | 1.001–1.006 | ≤ 0.2° |
| `mono_imu` | 4 | 95.7 % | 0.77–0.79 cm | 1.36–1.89 cm ¹ | 1.15–1.29 cm | 1.002–1.004 | ≤ 0.07° |
| `stereo` | 3 | 100 % | 7.1–7.2 cm | 0.85–1.35 cm | 0.85–1.35 cm | 1.004–1.020 | — |

¹ In 1 of 4 runs, the first IMU initialization's scale was off. Live poses
were up to about 50 cm off for the first 20 s, and 19 cm over the whole run.
They settled to 1.25 cm once ORB-SLAM3's inertial refinements ran.

² Settled means from 20 s after IMU initialization, once ORB-SLAM3 has refined
it. Non-inertial modes have no settling window.

What the ATE columns measure:
- **Final trajectory** is ORB-SLAM3's refined estimate, saved at shutdown. It
  matches running pyorbslam3 directly on the same data: 0.78 cm for
  `stereo_imu`, 1.0–1.2 cm for `mono_imu` and 7.2 cm for `stereo`. Inertial
  modes are scored from IMU initialization on. ORB-SLAM3 saves the frames
  before that with the initial map's scale, which in `mono_imu` is tens of
  centimetres off.
- **Live odometry** is the causal estimate a robot receives as it happens.
  Before later bundle adjustments it is less accurate. Direct pyorbslam3 online
  poses score 3.7 cm on `stereo_imu`.

Fisheye stereo (TUM-VI) needs pyorbslam3 ≥ 0.1.3, which fixes upstream
ORB-SLAM3 out-of-bounds reads. Earlier versions segfault intermittently in
`stereo`/`stereo_imu` on fisheye cameras. The results above were confirmed with
the 0.1.3 wheel from PyPI.

The test is `pyorbslam3_ros/test/test_dataset_acceptance.py`. Run it with
`PYORBSLAM3_ROS_TUMVI=/path/to/dataset-room1_512_16 PYORBSLAM3_ROS_MODES=stereo_imu,mono_imu,stereo`.

## Limitations

- In `mono_imu`, the scale from the first IMU initialization can be off by a
  few percent until ORB-SLAM3 refines it, after about 15 s of varied motion.
  Live poses in that window can be tens of centimetres off. Wait for that
  window to pass, or use `stereo_imu`, when early accuracy matters.
- `~/path` is the history of published poses. It is not corrected after loop
  closures, because the bindings don't expose keyframe poses yet.
- After tracking loss, ORB-SLAM3 starts a new map with a new origin. The path is
  cleared, and `map`-frame poses are not continuous across maps;
  `~/odometry_continuous` is, but it can't know the motion during the loss.
- In `stereo_imu` and `rgbd_imu`, a new map needs the IMU to initialize again, which
  needs a sharp change in acceleration ("not enough acceleration"). A robot driving
  smoothly may get no poses until it brakes, turns sharply or bumps.
- Plain monocular has no metric scale and drifts in scale.
- Bags replayed with `--loop` are not supported. Time going backwards requires
  `~/reset`.
- Python node, so it cannot be loaded as a composable component.

## License

GPL-3.0-or-later, like ORB-SLAM3 and pyorbslam3.

## TODO: hands-on hardware tests

These need a person moving a real camera, so CI can't run them. Record the
results under [Results](#results) as each one passes.

- [ ] **D435i, `stereo_imu`, handheld loop**
  - Run: `ros2 launch pyorbslam3_ros d435i.launch.py sensor:=stereo_imu start_camera:=true rviz:=true`
  - Walk a closed loop of a few metres and come back to the start.
  - Pass:
    - IMU initializes within 5 s of moving.
    - No map resets.
    - The RViz path closes on itself.
- [ ] **D435i, `stereo`**
  - Same loop with `sensor:=stereo`.
  - Pass: no map resets, and the path closes.
- [ ] **D435i, `rgbd` and `rgbd_imu`**
  - Run with `sensor:=rgbd`, then `sensor:=rgbd_imu`.
  - Pass:
    - No depth-scale warning at startup.
    - Moving the camera a measured distance (e.g. 1 m) moves the pose by that
      distance.
- [ ] **ZED 2i live, `stereo_imu`**
  - Uses orbulation's SDK-less driver. Run:
    `ros2 launch pyorbslam3_ros zed2i.launch.py sensor:=stereo_imu start_camera:=true rviz:=true`
  - Pass: IMU initializes within 5 s of moving, no map resets, and a closed loop
    closes.
  - The recorded `zed_wave` bag already passes (1305/1306 frames, no resets).
- [ ] **Settings generated from `CameraInfo` (planned)**
  - Once settings generation from `CameraInfo` + TF exists, repeat the D435i and
    ZED 2i checks with generated settings instead of the bundled YAML files.
