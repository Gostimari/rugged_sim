# rugged_sim (Unity 6 + ROS 2 Jazzy)

Unity 6 LTS (`6000.0.32f1`, URP 17, Vulkan) + `ros2-for-unity` (CycloneDDS)
simulation of off-road tracked robots in forest worlds. This branch (`unity`)
targets Unity; ROS 2 topics, TF frames, track physics, and FAST-LIO
compatibility match the original simulation.

Two robots can be simulated, selected with `robot` / `ROBOT`:

* **`bunker`** (default in Unity) — the AgileX Bunker platform
  (`urdf/bunker.xacro`, styled to match the real robot: satin white shell
  and side track fenders, matte black sensor tower/radar/electronics cage,
  glossy black Hesai QT128 drum, and dark charcoal tracks/undercarriage).
  Simulated sensors: Hesai QT128 LiDAR (`/hesai/points`, dual-return,
  calibrated intensity), ZED2i stereo camera + IMU (`/zed2/*`),
  IMU/magnetometer (`/imu/data`, `/mag`), and GPS (`/fix`).
* **`vl400`** — skid-steer tracked mulcher with full grey chassis hull
  (`2.21 × 1.36 × 1.20 m`), green hood and front mulcher, orange tubular
  frame, silver Sentry mast, animated tread plates and spinning road wheels,
  Livox HAP LiDAR (`/livox/lidar/pointcloud2` + `/livox_hap_points`,
  calibrated intensity), ZED2i stereo camera + IMU (`/zed2/*`),
  IMU/magnetometer (`/imu/data`, `/mag`), and GPS (`/fix`).

See [unity/README.md](unity/README.md) for Unity project layout and editor
internals.

## Installation

### Docker (recommended)

This is the **recommended way** to run the simulation — everything comes in a
self-contained image (`docker/unity/`) bundling ROS 2 Jazzy, CycloneDDS,
RViz2, `rugged_sim` (`-DRUGGED_SIM_BUILD_GAZEBO_PLUGINS=OFF`), prebuilt
`ros2-for-unity`, Unity Hub, and Unity `6000.0.32f1`. The host only needs
Docker and NVIDIA container runtime support.

```bash
# Allow the container to open GUI windows on your X11 display (once per login session).
xhost +local:root

cd docker/unity
cp .env.example .env          # defaults to UNITY_MODE=player (no Unity license needed)

docker compose up             # run the simulation; Ctrl-C stops it
docker compose down           # stop and remove the container
```

Override robot, world, fog, or wind from the command line or in
`docker/unity/.env`:

```bash
ROBOT=vl400 WORLD=forest_ground-100-hard.world FOG_ENABLED=true docker compose up
```

Vulkan GPU selection is configured automatically via
`VK_ICD_FILENAMES=/etc/vulkan/icd.d/nvidia_icd.json` and
`RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`.

#### Unity Launch Modes (`UNITY_MODE` in `.env`)

| mode | behavior |
|---|---|
| `player` (default in `.env.example`) | Launches the prebuilt standalone binary `UNITY_BINARY` (`unity/Builds/Linux/RuggedSim.x86_64`); no Unity license required |
| `auto` | Opens the Unity Editor if a license is present, otherwise opens Unity Hub for one-time sign-in |
| `editor` | Always opens `unity/` inside Unity Editor (`MainSimulation.unity`) |
| `hub` | Opens Unity Hub GUI |
| `shell` | Drops into an interactive bash shell with ROS 2 sourced |

## Manual Install

### Cloning this repository (git LFS)

All heavy mesh assets (`*.stl`, `*.STL`, `*.dae`, `*.obj`, `*.glb`, `*.zip` —
the robot meshes and terrain models) are stored with **git LFS**. Install and
enable it **before** cloning or pulling:

```bash
sudo apt install git-lfs
git lfs install          # once per user / per clone
git clone -b unity git@github.com:Gostimari/rugged_sim.git
```

If mesh files appear as tiny ~130-byte pointers starting with
`version https://git-lfs.github.com/spec/v1`:

```bash
git lfs pull            # fetch from remote and rewrite the working tree
git lfs checkout        # or restore from local .git/lfs cache
```

### ROS 2 Dependencies & Build

```bash
sudo apt install \
  ros-jazzy-ament-cmake \
  ros-jazzy-rosidl-default-generators ros-jazzy-rosidl-default-runtime \
  ros-jazzy-std-msgs ros-jazzy-std-srvs ros-jazzy-sensor-msgs \
  ros-jazzy-geometry-msgs ros-jazzy-nav-msgs ros-jazzy-rosgraph-msgs \
  ros-jazzy-rclcpp ros-jazzy-rclpy ros-jazzy-tf2-ros \
  ros-jazzy-ament-index-cpp ros-jazzy-xacro \
  ros-jazzy-robot-state-publisher ros-jazzy-rviz2 \
  ros-jazzy-rmw-cyclonedds-cpp \
  python3-scipy python3-numpy python3-pil
```

Build `rugged_sim` with Gazebo plugins disabled (`unity/` contains
`COLCON_IGNORE`, so `colcon` skips it automatically):

```bash
cd ~/ros2_ws
colcon build --packages-select rugged_sim \
  --cmake-args -DRUGGED_SIM_BUILD_GAZEBO_PLUGINS=OFF
source install/setup.bash
```

### Regenerating Unity Assets & Standalone Build

```bash
# 1. Export SDF world manifests (run when worlds/*.world or urdf/bunker.xacro change)
python3 scripts/export_unity_manifests.py

# 2. Sync & axis-convert meshes, GLBs, 2K textures, high-res vegetation, and CSV scan patterns
python3 scripts/sync_unity_assets.py

# 3. Generate smooth high-res terrain heightfields (Terrains_HighRes/*.bytes)
python3 scripts/generate_unity_hires_terrains.py

# 4. Generate 4x4 VFX smoke/fire atlases and terrain detail maps
python3 scripts/generate_unity_vfx_textures.py

# 5. Inside Unity Editor (menu RuggedSim -> ...) or batchmode Docker:
#    - RuggedSimSceneBuilder.BuildAll          (prefabs, materials, MainSimulation.unity)
#    - RuggedSimSceneBuilder.BuildLinuxPlayer  (unity/Builds/Linux/RuggedSim.x86_64)
```

## Launching

### Using `unity.launch.py`

```bash
# Launch ROS 2 companion nodes only (when running inside Unity Editor)
ros2 launch rugged_sim unity.launch.py robot:=bunker world:=forest_ground-50-medium.world

# Launch companion nodes + standalone Linux player
ros2 launch rugged_sim unity.launch.py \
  robot:=vl400 \
  world:=forest_ground-100-hard.world \
  fog_enabled:=true \
  unity_binary:=$HOME/ros2_ws/src/rugged_sim/unity/Builds/Linux/RuggedSim.x86_64

# Headless batchmode (offscreen rendering requires a display / Xvfb + GPU for URP 17)
ros2 launch rugged_sim unity.launch.py headless:=true \
  unity_binary:=$HOME/ros2_ws/src/rugged_sim/unity/Builds/Linux/RuggedSim.x86_64
```

Launch arguments (`launch/unity.launch.py`):

| arg | default | meaning |
|---|---|---|
| `world` | `forest_ground-50-medium.world` | world filename in `worlds/` |
| `robot` | `bunker` | robot to simulate: `bunker` or `vl400` |
| `unity_binary` | `""` | path to `RuggedSim.x86_64` (empty when running in Unity Editor) |
| `headless` | `false` | passes `-batchmode` to the standalone player |
| `fog_enabled` | `false` | enable wildfire and smoke immediately on startup |
| `fog_x` `fog_y` `fog_z` | `""` | override fire/fog generator position (ROS world frame, m) |
| `fog_intensity` | `""` | primary smoke emission rate (model default: `85`) |
| `fog_size` | `""` | primary source width in m (model default: `1.6`) |
| `wind_x` `wind_y` `wind_z` | `""` | ambient wind vector override (ROS world frame, m/s) |
| `x` `y` `z` `yaw` | `""` `""` `""` `-1.57` | robot spawn pose override |
| `gpu` | `true` | passed to `vl400.xacro` |
| `organize_cloud` | `false` | passed to `vl400.xacro` |

### Standalone Player CLI Flags

`RuggedSimConfig` and `RuggedSimBootstrap` read environment variables first,
then allow CLI flags to override them:

| flag | default | meaning |
|---|---|---|
| `--world <file.world>` | `forest_ground-50-medium.world` | world manifest to load |
| `--robot <bunker\|vl400>` | `bunker` | robot prefab to spawn |
| `--x/--y/--z/--yaw <val>` | per-world manifest pose | robot spawn pose override (5-point terrain footprint clearance check prevents uphill launch) |
| `--fog-enabled <true\|false>` | `false` | enable/disable wildfire and smoke at startup |
| `--fog-x/--fog-y/--fog-z <val>` | world manifest pose | move fog generator base |
| `--fog-intensity <rate>` | `85` | smoke emission rate (particles/s) |
| `--fog-size <meters>` | `1.6` | smoke source width (m) |
| `--wind-x/--wind-y/--wind-z <m/s>` | `0 2.0 0` | ambient wind vector |
| `--vsync <0\|1>` | `0` | enable/disable VSync |
| `--target-fps <N>` | `72` | frame rate cap when `--vsync 0` (`<= 0` for uncapped) |
| `--perf-log` | off | log rolling `[RuggedSimPerf]` FPS, `avgMs`, `p95Ms`, `rtf`, and `gc0` |
| `--zed-depth-cloud` | off | enable `/zed2/point_cloud/cloud_registered` (`57.6k` pts @ 15 Hz) |
| `--zed-all-rgb` | off | also enable `/zed2/left_raw/image_raw_color` (`2560×1440`) and `/zed2/right/image_rect_color` |
| `--screenshot <path.png>` | off | save a 1920×1080 capture of the robot after startup |
| `--screenshot-fire <path.png>` | off | save a 1920×1080 capture of the wildfire and smoke plume |

### Spectator Camera Controls

* **Right-mouse drag** — orbit around the robot (or look around in free-fly mode)
* **Mouse wheel** — zoom in/out (follow mode)
* **`F`** — toggle follow / free-fly mode
* **`W`/`A`/`S`/`D` + `Q`/`E`** — move in free-fly mode

> **Note:** Unity 6 URP 17 requires a graphics context (do not pass
> `-nographics` to `RuggedSim.x86_64`). Use a GPU display or `xvfb-run -a`.

## Choosing a Robot

```bash
# Bunker (default)
ROBOT=bunker docker compose up
# or
ros2 launch rugged_sim unity.launch.py robot:=bunker

# VL400 tracked mulcher
ROBOT=vl400 docker compose up
# or
ros2 launch rugged_sim unity.launch.py robot:=vl400
```

Both robots publish `/joint_states` directly from Unity (`TrackGrouserAnimator`
at 30 Hz -> `robot_state_publisher`). `joint_state_publisher` is never used.

### Core Unity Components (Replacing gz-sim Plugins)

| Unity Script | Replaces | Purpose |
|---|---|---|
| `SimClockManager.cs` | Gazebo world clock | 250 Hz (`0.004 s`) fixed timestep and `/clock` publisher |
| `Ros2ForUnityTransport.cs` | `ros_gz_bridge` | Native CycloneDDS ROS 2 Jazzy pub/sub/services with reusable message buffers |
| `TrackContactSurface.cs` | `TrackController` | PhysX `Physics.ContactModifyEvent` moving-contact-surface drive with zero-velocity rest bypass |
| `TrackedVehicleDrive.cs` | `TrackedVehicle` + `OdometryPublisher` | `/cmd_vel` differential track controller, `/odom`, `/odom_ground_truth`, and `/tf` |
| `TrackGrouserAnimator.cs` | `TrackVisual` | Exact convex-hull / explicit-polygon grouser animation, VL400 wheel spin, and `/joint_states` |
| `ImuSensor.cs` / `MagnetometerSensor.cs` / `NavSatSensor.cs` | gz IMU / Mag / NavSat | 400 Hz body IMU + 100 Hz ZED2i IMU with Gaussian + Ornstein-Uhlenbeck bias, 100 Hz mag, 10 Hz GPS |
| `GpuDepthLidarSensor.cs` | `gpu_lidar` + `livox_laser_simulation` | GPU depth-cubemap LiDAR + `FogRayMarch.compute` + calibrated intensities (CPU `RaycastCommand` fallback in `-nographics`) |
| `Zed2iCameraRig.cs` | gz camera / depth sensors | ZED2i RGB (`1280×720` default on right_raw @ 15 Hz) + linearized `32FC1` depth + optional depth cloud |
| `FogPlumeModel.cs` | `FogLidarEffect` | 20-node wind-bent buoyant plume, 6-stage smoke + fire + embers + flickering fire light |
| `WorldSceneLoader.cs` | SDF world loader | Loads exported JSON manifests for all 9 worlds |
| `ForestDetailPopulator.cs` | — (Unity-only) | Mossy rocks, understory on bare worlds, and frustum-culled GPU-instanced grass tufts |

### VL400 Running Gear

The belt loop is the convex hull of three circles in the track link frame — two
road wheels (`x = 0.555` and `1.005`, `z = 0.501`, `r = 0.49`) and the front
support roller (`x = 1.755`, `z = 0.25`, `r = 0.24`), each `0.03 m` outside the
wheel (`belt_offset = 0.03`). The external-tangent solver uses
`u.n = (r_a - r_b) / d`, and `belt_band.dae` matches the exact same loop with a
constant 25 mm radial section and smooth averaged loop normals.

In Unity, `VL400.prefab` uses:
* Full `chassis_link` medium-grey body (`2.21 × 1.36 × 1.20 m`) matching `urdf/vl400.xacro`
* `Hood.obj` (green), `Tubular.obj` (orange), `Mulcher_v2.obj` (green), `Sentry.obj` (silver), `wheel_v2.obj` road wheels, and front support rollers with spinning animation
* Per-side grouser lateral offsets (`leftLateralOffsetY = +0.13`, `rightLateralOffsetY = +0.15`) so all 12 grouser bars per side sit squarely centered on `belt_band.dae`

### Bunker Running Gear

The Bunker STL has tracks baked into a single mesh with no wheel links, so
`urdf/bunker.xacro` and `RuggedSimSceneBuilder.cs` rebuild the running gear
around the exact 35-point `bk_loop_poly` silhouette (`meshes/bunker_belt_band.dae`,
3 mm outside the moulded track, return run lifted to `z = +0.038`, 18 mm thick,
0.112 m wide, 12 grouser bars per side in Unity, `mu = 1.0`, 41 kg total mass).

The Unity `Bunker.prefab` splits `bunker.obj` into 3 PBR submeshes matching the
real AgileX Bunker Mini:
* **Satin white** outer side fenders and center deck (`BunkerHullMat`)
* **Matte black** sensor tower, radar box, electronics cage, and bumper trim (`BunkerTowerMat`)
* **Dark charcoal** tracks, road wheels, hubs, and underbelly (`BunkerDarkMetalMat`)
* **Glossy black** Hesai QT128 drum (`BunkerLidarMat`)

## Choosing a World

All 9 forest worlds are exported as JSON manifests in
`unity/Assets/StreamingAssets/Worlds/` and loaded dynamically at startup:

| file | description |
|---|---|
| `forest_ground-50-easy.world` | forest, 50 m, easy |
| `forest_ground-50-medium.world` | forest, 50 m, medium (**default**) |
| `forest_ground-50-hard.world` | forest, 50 m, hard |
| `forest_ground-100-easy.world` | forest, 100 m, easy |
| `forest_ground-100-medium.world` | forest, 100 m, medium |
| `forest_ground-100-hard.world` | forest, 100 m, hard |
| `forest_ground-200-easy.world` | forest, 200 m, easy |
| `forest_ground-200-medium.world` | forest, 200 m, medium |
| `forest_ground-200-hard.world` | forest, 200 m, hard |

```bash
# Example: 200 m hard forest
WORLD=forest_ground-200-hard.world docker compose up
# or
ros2 launch rugged_sim unity.launch.py world:=forest_ground-200-hard.world
```

Vegetation collision: grass tufts, bushes, and fir saplings have **no
collision** — robots drive right through them. Only tree trunks and the terrain
`MeshCollider` are solid.

### Performance & Visual Architecture

* **Graphics pipeline**: Unity 6 URP 17 on **Vulkan** (`OpenGLCore` fallback) with `graphicsJobs = true`, `maxQueuedFrames = 1`, ACES HDR tonemapping, Bloom, `SMAA Medium` (Main Camera), `Depth`-source SSAO (`Downsample = true`), and 2-cascade `2048 px` soft shadows (`65 m` distance).
* **Physics**: PhysX at **250 Hz** (`Fixed Timestep = 0.004 s`).
* **Layer separation**:
  * Layer 2 (`Ignore Raycast`): robot body/tracks/grousers (rendered by Main Camera, excluded from LiDAR/ZED2i depth so sensors never self-hit).
  * Layer 8 (`VisualDetail`): seamless **4×4 tiled** high-res heightfield terrain (`203k–403k` tris), `LOD0` hero trees (with lighter `LOD0_ShadowProxy` casters), boulders, understory, and frustum-culled GPU-instanced grass tufts (excluded from LiDAR/depth).
  * Layer 9 (`VfxSmokeFire`): soft-particle smoke, fire, and embers (excluded from LiDAR/depth).
  * Layer 10 (`SensorCollider`): decimated terrain `MeshCollider` and simplified vegetation `SensorProxy` meshes (used only by physics, LiDAR, and ZED2i depth; hidden from Main Camera and RGB).
* **Sensor staggering**: ZED2i RGB (`15 Hz`), ZED2i depth (`15 Hz`), and LiDAR (`10 Hz`) stagger across frames to avoid same-frame GPU spikes.

## Fog Generator, Fire & Wind

Each world includes a wildfire and smoke plume powered by `FogPlumeModel.cs`
(6 overlapping terrain-grounded `ParticleSystem` smoke stages, core/outer
additive fire sheets, rising embers, charred glowing logs, and flickering point
lights) coupled to `FogRayMarch.compute` (20-node wind-bent analytical plume
with `32³` turbulence lattice).

Smoke starts disabled unless `fog_enabled:=true` / `FOG_ENABLED=true`.

### Runtime Control (ROS 2 Services & Topics)

Enable / disable fog & fire via ROS 2 service:

```bash
ros2 service call /fog_generator/set_enabled std_srvs/srv/SetBool "{data: true}"
ros2 service call /fog_generator/set_enabled std_srvs/srv/SetBool "{data: false}"
```

Or via topic:

```bash
ros2 topic pub --once /fog_generator/enable std_msgs/msg/Bool "{data: true}"
```

Move the fire / fog generator at runtime (ROS world coordinates, meters):

```bash
ros2 topic pub --once /fog_generator/pose geometry_msgs/msg/Pose \
  "{position: {x: 20.0, y: 20.0, z: 4.3}, orientation: {w: 1.0}}"
```

Change smoke emission rate or source width:

```bash
ros2 topic pub --once /fog_generator/intensity std_msgs/msg/Float32 "{data: 240.0}"
ros2 topic pub --once /fog_generator/size std_msgs/msg/Float32 "{data: 2.0}"
```

Set wind vector at runtime (ROS world frame, m/s; `{0, 0, 0}` for calm):

```bash
ros2 topic pub --once /fog_generator/wind geometry_msgs/msg/Vector3 \
  "{x: 3.0, y: 1.0, z: 0.0}"
```

At launch:

```bash
ros2 launch rugged_sim unity.launch.py \
  fog_enabled:=true fog_x:=20 fog_y:=20 fog_z:=5.2 \
  fog_intensity:=180 fog_size:=1.8 \
  wind_x:=3.0 wind_y:=1.0 wind_z:=0.0
```

### Fog Effect & Calibrated Intensity on LiDAR / Depth

Both LiDARs use `FogRayMarch.compute` (`CSSampleCubemapAndFogLidar`, `56` max
march steps) on a `384×384` depth cubemap, while ZED2i depth runs
`CSProcessDepthImage` (`24` max march steps) at `1280×720`:

* **Livox HAP (`vl400`)**: `scan_patterns/HAP.csv`, `45,300` samples/frame, `min_range = 0.5 m`, `max_range = 150 m`, published on `/livox/lidar/pointcloud2` and `/livox_hap_points` (28-byte `PointXYZRTLT` step).
* **Hesai QT128 (`bunker`)**: `scan_patterns/hesai_qt128_rings.csv`, dual-return, `min_range = 0.13 m`, `max_range = 61 m`, `0.004 m` quantization, published on `/hesai/points` (`~55k–57k` pts/frame).
* **Calibrated reflectivity (fog ON and OFF)**: `ComputeSurfaceIntensity` (ground Lambertian bullseye, tree range-gain curve, through-smoke AGC shift) and `ComputeSmokeIntensity` (U-shaped range-compensated smoke reflectivity) are ported directly from `src/fog_effect/fog_lidar_effect.cc` (`4..166` intensity range matching RViz2's Intensity color transformer).

## ROS 2 Topics & Services

### Published Topics

| ROS topic | Type | Default | Source |
|---|---|---|---|
| `/clock` | `rosgraph_msgs/Clock` | ON (250 Hz) | `SimClockManager` (`use_sim_time`) |
| `/odom` | `nav_msgs/Odometry` | ON (30 Hz) | `TrackedVehicleDrive` |
| `/odom_ground_truth` | `nav_msgs/Odometry` | ON (30 Hz) | `TrackedVehicleDrive` (true pose) |
| `/tf` | `tf2_msgs/TFMessage` | ON (30 Hz) | `odom -> base_link` |
| `/joint_states` | `sensor_msgs/JointState` | ON (30 Hz) | `TrackGrouserAnimator` |
| `/imu/data` | `sensor_msgs/Imu` | ON (400 Hz target) | Body IMU (`imu` frame) |
| `/zed2/imu` | `sensor_msgs/Imu` | ON (100 Hz) | ZED2i IMU (`zed2_imu_link`) |
| `/mag` | `sensor_msgs/MagneticField` | ON (100 Hz) | Magnetometer (`imu` frame) |
| `/fix` | `sensor_msgs/NavSatFix` | ON (10 Hz) | GPS (`gps_link` / `gps`) |
| `/heading` | `std_msgs/Float64` | ON | `magnetometer_for_simulation.py` |
| `/hesai/points` | `sensor_msgs/PointCloud2` | ON (`bunker`, 10 Hz) | Hesai QT128 w/ intensity |
| `/livox/lidar/pointcloud2` | `sensor_msgs/PointCloud2` | ON (`vl400`, 10 Hz) | Livox HAP w/ intensity |
| `/livox_hap_points` | `sensor_msgs/PointCloud2` | ON (`vl400`, 10 Hz) | Livox HAP mirror cloud |
| `/zed2/right_raw/image_raw_color` | `sensor_msgs/Image` | ON (`1280×720`, 15 Hz) | ZED2i right raw RGB (`rgb8`) |
| `/zed2/depth/depth_registered` | `sensor_msgs/Image` | ON (`1280×720`, 15 Hz) | ZED2i depth (`32FC1`, optical axis m) |
| `/zed2/*/camera_info` | `sensor_msgs/CameraInfo` | ON | Intrinsics & distortion |
| `/zed2/point_cloud/cloud_registered` | `sensor_msgs/PointCloud2` | Opt-in (`--zed-depth-cloud`) | Registered depth cloud |
| `/zed2/left_raw/image_raw_color` | `sensor_msgs/Image` | Opt-in (`--zed-all-rgb`) | ZED2i left raw RGB (`2560×1440`) |
| `/zed2/right/image_rect_color` | `sensor_msgs/Image` | Opt-in (`--zed-all-rgb`) | ZED2i right rect RGB (`1280×720`) |

### Subscribed Topics & Services

| Name | Type | Purpose |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | Skid-steer velocity command |
| `/fog_generator/enable` | `std_msgs/Bool` | Toggle smoke/fire on/off |
| `/fog_generator/wind` | `geometry_msgs/Vector3` | Set ambient wind vector (m/s) |
| `/fog_generator/pose` | `geometry_msgs/Pose` | Move fog/fire generator |
| `/fog_generator/intensity` | `std_msgs/Float32` | Set smoke emission rate |
| `/fog_generator/size` | `std_msgs/Float32` | Set smoke source width (m) |
| `/fog_generator/set_enabled` | `std_srvs/srv/SetBool` | Service to toggle smoke/fire |

### Driving the Robot

```bash
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.5}}"   # forward
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{angular: {z: 0.5}}"  # turn
```

Or interactively:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

## Sensor Frames (TF, from `robot_state_publisher`)

* **Livox HAP (`vl400`)**: `livox_hap_link`
* **Hesai QT128 (`bunker`)**: `hesai_lidar` (`xyz 0.112963 0 0.388981`, `rpy 0.0008 0.000004 1.569201`)
* **ZED2i (both robots)**: `zed2_camera_center`, `zed2_left_camera_optical_frame`, `zed2_right_camera_optical_frame`, `zed2_left_camera_depth_frame`, `zed2_imu_link`, `zed2_mag_link`, `zed2_baro_link` (`xyz 0.48 0.25 0.415` on `vl400`, `xyz 0.178955 0 0.133373` on `bunker`)
* **IMU**: `imu` (both robots); ZED IMU: `zed2_imu_link`
* **GPS**: `gps_link` (`vl400`) / `gps` (`bunker`)
