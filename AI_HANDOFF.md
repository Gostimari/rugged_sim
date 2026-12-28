# rugged_sim — application and AI-session handoff

**Report created:** 2026-12-28T20:08:20Z  
**Repository:** `/home/duarte/git/rugged_sim`  
**Branch / HEAD:** `dev` / `3baa2b902c09eac8ca97ef92e833c9ee5e7366de`  
**Purpose:** a self-contained starting point for another AI working on this simulation.

> **Read this first:** the working tree contains a large amount of uncommitted work. Do not reset, clean, checkout, or recreate it casually. The simulation container was deliberately left healthy at the end of the flicker work, but **`rugged-jazzy` no longer existed when this report was written**. Only the unrelated `ubuntu` container was present. Recreate the simulation before running any `docker exec` command.

---

## 1. Evidence labels and current state

This report distinguishes four kinds of information:

- **Current files:** inspected directly at report time.
- **Verified runtime:** measured while `rugged-jazzy` existed, principally 19:43–19:59 UTC on 2026-12-28.
- **Historical experiments:** earlier A/B tests and proofs; useful, but not necessarily a benchmark of the exact final files.
- **Unresolved / changed later:** issues or state that must be rechecked rather than assumed fixed or still running.

| Item | State at report time |
|---|---|
| Git HEAD | `3baa2b902c09eac8ca97ef92e833c9ee5e7366de` — `Add fog_enabled flag and host package mounted to container.` |
| Working tree | 13 modified tracked files plus untracked GUI/RViz/texture files and Python caches. This report is also new and untracked. |
| Diff size at inventory | Approximately 2,202 insertions and 682 deletions across tracked files, excluding untracked files. |
| Simulation container | **Absent.** `docker ps -a` showed only `ubuntu` (`ubuntu:26.04`). No Gazebo/RViz windows were present. |
| Last verified simulation | Container started `2026-12-28T19:58:10.160847192Z`, reached simulation second 12, had clean targeted logs, passed the NVIDIA-only audit, and produced a complete presented frame. |
| Last verified visual | `/tmp/flicker_final_running.png` — complete terrain and smoke, GUI stats around 17.1% RTF in that single sample. |
| Commits | No commit or push was created by this AI during the work described here. The current HEAD and any external state changes must be rechecked before editing. |

### Important consequence

Container-local files under `/tmp` disappear when the container is removed. Host `/tmp` artifacts still existed at report time, but they are **ephemeral and not versioned**. Another machine or a clean environment will not have them.

---

## 2. Fast orientation for the next AI

### 2.1 Read in this order

1. This file, especially sections 13–15 for known problems, invariants, and rejected approaches.
2. `README.md` for the project’s own documentation, but read the drift table in section 13 before trusting it.
3. `launch/gazebo.launch.py` for actual defaults and startup behavior.
4. `docker/docker-compose.yml` for the actual container command and NVIDIA/X11 setup.
5. `CMakeLists.txt` for built plugins and generated assets.
6. `config/bridge.yaml` for actual active ROS↔Gazebo topic mappings.
7. `models/Fog Generator/model.sdf` and `src/fog_effect/` for the current smoke implementation.
8. The relevant `urdf/*.xacro` file before changing any sensor; do not rely only on README sensor lists.

### 2.2 Recreate and run the current setup

Prerequisites:

- NVIDIA Docker runtime and an NVIDIA GPU. The verified machine used a GeForce GTX 1650 Ti with 4 GiB VRAM.
- Docker Compose.
- X11 access for Gazebo and RViz. The project documentation uses `xhost +local:root`; use that only in a trusted local environment.
- Real Git LFS assets, not 130-byte pointer files.

```bash
cd /home/duarte/git/rugged_sim

# Preserve the current tracked work before any risky operation.
git status --short
git diff --binary > /tmp/rugged_sim_pre_handoff.diff
# This diff does not include untracked files; copy needed untracked assets separately.

# Uncomment only if mesh files are LFS pointers rather than real assets.
# git lfs pull

xhost +local:root
cd /home/duarte/git/rugged_sim/docker

# --build is appropriate because the container is currently absent and the
# Dockerfile/workspace may have changed. Plain `docker compose up` also works
# when the existing image is already suitable.
docker compose up --build
```

The Compose command itself:

1. sources `/opt/ros/jazzy/setup.bash`;
2. runs `colcon build` in `/root/ros2_ws`;
3. sources `/root/ros2_ws/install/setup.bash`;
4. starts RViz in the background with the supplied configuration;
5. runs `ros2 launch rugged_sim gazebo.launch.py fog_enabled:=true`.

The braces around the background RViz command are intentional:

```bash
{ rviz2 -d /root/ros2_ws/src/rugged_sim/docker/shared_folder/rugged_sim.rviz & } &&
ros2 launch rugged_sim gazebo.launch.py fog_enabled:=true
```

`Ctrl-C` stops the foreground Compose run. `docker compose down` removes the container and its container-local temporary scripts/state. Avoid recreation commands when container-local diagnostics still matter.

### 2.3 Manual ROS 2 build and launch

The package must be under a colcon workspace’s `src` directory.

```bash
source /opt/ros/jazzy/setup.bash
cd ~/ros2_ws
colcon build --packages-select rugged_sim
source install/setup.bash

# Actual launch-file defaults: vl400 + forest_ground-50-medium.world.
ros2 launch rugged_sim gazebo.launch.py

# Enable the smoke explicitly outside the supplied Compose command.
ros2 launch rugged_sim gazebo.launch.py fog_enabled:=true

# Server only, with offscreen sensor rendering.
ros2 launch rugged_sim gazebo.launch.py headless:=true
```

Example with explicit world and wind inside the container:

```bash
ros2 launch rugged_sim gazebo.launch.py \
  world:=/root/ros2_ws/src/rugged_sim/worlds/forest_ground-100-easy.world \
  robot:=vl400 \
  fog_enabled:=true \
  wind_x:=3.0 wind_y:=1.0 wind_z:=0.0
```

### 2.4 Actual defaults versus documentation

The **launch file is authoritative** for current behavior:

| Setting | Actual current value |
|---|---|
| World | `worlds/forest_ground-50-medium.world` |
| Robot | `vl400` |
| GUI config | `config/gazebo_gui.config` |
| GUI MSAA | **8×**, required to avoid the reproduced presentation flicker |
| Physics | DART, **250 Hz / 4 ms** |
| `fog_enabled` | `false` in the launch file; hardcoded `true` by supplied Compose |
| `headless` | `false` |
| `yaw` | `-1.57` rad |
| RMW in verified Compose runs | Fast DDS; `RMW_IMPLEMENTATION` was unset |
| Discovery range in verified runs | `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET` |

Several README statements still describe older defaults. See section 13.

---

## 3. Session chronology

This section records why the current files look the way they do.

1. **Smoke startup and shape:** the user reported that smoke was not working and supplied a long launch log. The visible `<scale>` and `<gz_frame_id>` warnings were investigated separately from the smoke behavior.
2. **Realistic plume:** the initial smoke spread as a horizontal sheet at sensor height. The user asked for realistic spreading in the same wind direction. The implementation was reworked into a buoyant, wind-bent, expanding 3-D plume with six visual stages and a shared analytical sensor volume.
3. **Background RViz:** the user asked for RViz to start in the background without disturbing ROS environment sourcing. Compose now starts it with the braced background command shown above.
4. **Smoke accepted:** the user explicitly said, “Now the smoke is good enough.” Further work therefore focused on performance and rendering rather than redesigning the plume.
5. **Optimization request:** the complete setup was slow. The user required identical sensor parameters and behavior, and later clarified that the setup should be device-agnostic apart from an NVIDIA GPU.
6. **GPU splitting rejected:** hybrid AMD/NVIDIA rendering and split GPU work were reverted. Do not re-enable `gui_gpu`, `/dev/dri/renderD129`, or an integrated-GPU requirement.
7. **Device-independent optimization:** Release build defaults, fog hot-path work, and ROS-demand-driven ZED depth inputs were retained. Several other approaches were tested and rejected; see section 15.
8. **Flicker reports:** internal Gazebo screenshots initially looked stable, but the user still saw flicker. Actual full-screen compositor captures subsequently reproduced terrain loss, floating tree trunks, and grid-only frames.
9. **Flicker isolated and fixed:** matched A/B and reverse-A/B captures proved that disabling only the Gazebo GUI’s MSAA caused the problem. GUI 8× MSAA was restored and documented. Sensor-camera anti-aliasing was not changed.
10. **Shutdown hardening:** a restart exposed a separate ROS-context shutdown exception in the demand code. The subscription path was guarded, and a controlled SIGINT then shut down cleanly.
11. **Handoff requested:** this report was created. Between the final healthy runtime check and report creation, the simulation container was removed externally; the report records that change explicitly.

---

## 4. Application architecture

### 4.1 Startup and data flow

```text
Docker Compose
  → source ROS 2 Jazzy
  → colcon build
  → source workspace
  → RViz in background
  → ros2 launch rugged_sim gazebo.launch.py fog_enabled:=true
       → Gazebo server + Gazebo GUI
       → expand robot Xacro once
       → ros_gz_sim create + robot_state_publisher
       → parameter_bridge using patched bridge YAML
       → delayed fog/wind commands
       → magnetometer helper

Gazebo sensors
  → native GZ topics
  → optional FogLidarEffect /fogged/* processing
  → ros_gz_bridge
  → ROS 2 topics
  → RViz / user nodes
```

### 4.2 Launch responsibilities

`launch/gazebo.launch.py` currently:

- selects `vl400` or `bunker`;
- sets `GZ_SIM_RESOURCE_PATH` so `package://` and `model://` assets resolve;
- sets `GZ_SIM_SYSTEM_PLUGIN_PATH` to the package’s installed plugin directory;
- chooses per-world spawn coordinates and applies a `-1.4 m` Z offset for the bunker;
- expands the selected Xacro once into `/tmp/<robot>_spawn.urdf`;
- uses that same expansion for `robot_state_publisher` and `ros_gz_sim create`;
- patches the world- and robot-specific joint-state bridge into `/tmp/<robot>_bridge.yaml`;
- starts Gazebo with the selected GUI configuration;
- validates fog position, intensity, size, and wind arguments;
- waits for actual emitter subscribers before sending one-shot fog commands;
- starts `magnetometer_for_simulation.py`.

Fog actions are wrapped in a 15-second `TimerAction`, but emitter commands additionally wait up to 120 seconds for the required subscribers and `/clock`. This avoids losing a one-shot enable during a slow world load.

### 4.3 Built targets

| CMake target / output | Source | Purpose and cautions |
|---|---|---|
| Package interfaces via `rosidl_generate_interfaces(${PROJECT_NAME})` | `msg/CustomMessage.msg`, `CustomPoint.msg`, `CustomMsg.msg` | Generates the package’s custom ROS interfaces. |
| `belt_band_generator` + `belt_band_meshes` | `src/belt_band_generator.cc` | Regenerates VL400 and bunker belt meshes on every build. Bunker geometry is read from `bk_loop_poly` in `urdf/bunker.xacro`; changing that Xacro requires CMake reconfiguration. |
| `liblivox_laser_simulation.so` | `src/livox_laser_simulation/` | Resamples a GZ depth image onto the measured HAP CSV pattern and publishes ROS `PointCloud2`. It does not publish TF. |
| `libvl400-track-visual-system.so` | `src/track_visual/TrackVisual.cc` | Animates tread plates along the same belt geometry used by the generated mesh. |
| `librugged_sim-track-controller-system.so` | `src/track_controller/` | Track controller variant that leaves contacts untouched at zero commanded velocity, avoiding triangle-terrain jitter and broadband IMU vibration at rest. |
| `libfog-lidar-effect-system.so` | `src/fog_effect/` | Six-stage plume steering, fire mirroring, analytical smoke volume, lidar/depth interaction, stream workers, and ROS-demand subscription management. Links `rclcpp`. |

The build defaults to standard CMake `Release` flags when no build type is selected. It does **not** enable fast-math or architecture-specific flags. Jazzy and Lyrical Gazebo package names are detected in `CMakeLists.txt`; `/usr/include/eigen3` is preferred to avoid an older Eigen in `/usr/local`.

### 4.4 Repository map

| Path | Contents |
|---|---|
| `launch/gazebo.launch.py` | Actual startup defaults, robot/world selection, spawn logic, bridge patching, fog/wind controls. |
| `docker/` | NVIDIA Compose setup, Dockerfile, and `shared_folder/rugged_sim.rviz`. |
| `config/bridge.yaml` | Active and commented ROS↔GZ topic mappings. |
| `config/gazebo_gui.config` | Gazebo GUI layout and the required GUI 8× MSAA setting. |
| `urdf/` | VL400, bunker, sensor macros, mounts, frames, track geometry, and sensor parameters. |
| `worlds/` | Nine forest/terrain variants. |
| `models/` | Terrain, trees, grass, bushes, fir saplings, rocks, and `Fog Generator`. |
| `meshes/` | Robot and sensor mesh assets; many are Git LFS objects. |
| `src/fog_effect/`, `include/fog_effect/` | Plume and sensor-fog implementation. |
| `src/livox_laser_simulation/`, `include/livox_laser_simulation/` | HAP pattern resampling plugin. |
| `src/track_visual/`, `src/track_controller/` | Tread animation and track contact behavior. |
| `scripts/` | Magnetometer helper and asset/world utilities. |
| `scan_patterns/HAP.csv` | Measured non-repetitive Livox HAP pattern. |
| `tools/generate_fire_textures.py` | Generates fire/smoke color and puff textures. |
| `README.md` | Extensive project documentation, with the drift noted in section 13. |
| `AI_HANDOFF.md` | This report. |

At inventory, the working tree occupied about **9.3 GiB**: approximately 3.7 GiB in `.git`, 5.5 GiB in `models`, 154 MiB in `meshes`, and 420 KiB in `worlds`. There were 81 Git LFS files.

---

## 5. Robots, tracks, and spawn behavior

### 5.1 VL400

The default `vl400` is a skid-steer tracked mulcher with:

- animated tread plates and a front mulcher;
- Livox HAP lidar;
- ZED2i stereo camera and ZED IMU;
- body IMU, magnetometer, and GPS;
- custom track control and odometry publishers.

The belt loop uses external tangents between wheel circles. The belt generator and `TrackVisual` share the corrected geometry, constant-thickness offsets, and smoothed normals. Do not independently change one side of that geometry.

### 5.2 Bunker

The bunker STL has its tracks baked into a single mesh and no exported wheel links. `urdf/bunker.xacro` reconstructs the running gear:

- tracked left/right assemblies;
- 26 cleats per side;
- a 35-point `bk_loop_poly` outline measured from the moulded track;
- a generated belt band following that same polygon;
- custom track controller, `TrackedVehicle`, `TrackVisual`, joint-state and odometry systems.

`CMakeLists.txt` reads `bk_loop_poly` and feeds it to `belt_band_generator`; `TrackVisual` uses the same outline. This prevents the plates and belt from drifting apart.

### 5.3 Actual enabled sensors

| Robot | Enabled in current Xacro | Disabled / commented out |
|---|---|---|
| VL400 | Livox HAP, ZED2i + ZED IMU, body IMU, magnetometer, GPS | VLP-16 and Ouster OS1-128 are commented out in `urdf/sentry.xacro`. |
| Bunker | Hesai QT128, ZED2i + ZED IMU, body IMU, magnetometer, GPS | No VLP-16/Ouster activation was found in the current bunker sensor path. |

Consequences:

- The README’s statement that the VL400 includes a VLP-16 is stale for the current Xacro.
- `gpu` and `organize_cloud` are passed by the launch file, but in the current VL400 path they only feed the commented-out VLP-16 block. They are effectively inert unless that sensor is re-enabled.
- Do not assume every launch argument affects both robots.

### 5.4 Spawn coordinates

The launch table uses `x=0`, `y=20` for 50/100 worlds and `y=40` for 200 worlds:

| World family | Easy Z | Medium Z | Hard Z |
|---|---:|---:|---:|
| 50 | 4.1 | 4.9 | 5.6 |
| 100 | 4.1 | 4.9 | 5.6 |
| 200 | 4.6 | 5.1 | 5.7 |

The bunker subtracts 1.4 m from the selected Z to avoid tumbling. An explicit `x`, `y`, or `z` overrides that axis independently. Default yaw is `-1.57` rad. Unknown worlds fall back to `(0, 0, 0.5)` before robot-specific offsets.

---

## 6. Worlds and rendering workload

All nine current world files use **4 ms / 250 Hz** physics. Each includes one ground model and one Fog Generator.

| World | Trees | Other vegetation | Total includes | Fog Z |
|---|---:|---:|---:|---:|
| `forest_ground-50-easy` | 18 | 0 | 20 | 5 |
| `forest_ground-50-medium` | 64 | 400 grass + 30 bush + 20 fir = 450 | **516** | 6 |
| `forest_ground-50-hard` | 22 | 0 | 24 | 7 |
| `forest_ground-100-easy` | 74 | 0 | 76 | 5 |
| `forest_ground-100-medium` | 74 | 0 | 76 | 6 |
| `forest_ground-100-hard` | 71 | 0 | 73 | 7 |
| `forest_ground-200-easy` | 280 | 0 | 282 | 5 |
| `forest_ground-200-medium` | 276 | 0 | 278 | 6 |
| `forest_ground-200-hard` | 278 | 0 | 280 | 7 |

Total includes equal trees + other vegetation + ground + Fog Generator.

The actual default, `forest_ground-50-medium`, is uniquely dense. Earlier measurement estimated roughly **20 million triangles per full render**. Rendering, not general ROS CPU work, was the dominant cost. Do not delete vegetation or reduce world density as an “optimization” without an explicit user request.

World systems include Physics, UserCommands, SceneBroadcaster, ParticleEmitter, and Sensors with `ogre2`. Vegetation/terrain shadow settings are performance-sensitive; the robot still casts shadows. Collision behavior is separate from visual density: grass, bushes, and fir saplings have no collision, while tree trunks and terrain are solid.

---

## 7. Sensors, topics, frames, and RViz

### 7.1 Body sensors

| Sensor | Rate | Frame / topic | Current noise or notes |
|---|---:|---|---|
| Body IMU, both robots | 400 Hz | `imu` / `/imu/data` | Gyro Gaussian stddev `2e-3`; acceleration stddev `0.03` per axis. Real-unit bias is not reproduced. |
| Magnetometer, both robots | 100 Hz | `imu` / `/mag` | Per-axis Gaussian stddev `0.015`. |
| GPS, VL400 | 10 Hz | `gps_link` / `/fix` | Requires `gz-sim-navsat-system`. |
| GPS, bunker | 10 Hz | `gps` / `/fix` | Requires `gz-sim-navsat-system`. |
| ZED IMU | 100 Hz | `zed2_imu_link` / `/zed2/imu` | Defined in `urdf/zed2i_camera.xacro`. |
| Magnetometer helper | Runtime | `heading` | `magnetometer_for_simulation.py` publishes compass heading in degrees. |

The body IMU frame is `imu`, matching the real robot; it is not `imu_link`.

### 7.2 ZED2i cameras

The depth sensor is deliberately on the **left** optical frame because ZED depth is registered to the left camera. Fixed-joint sublinks are lumped into `base_link` during URDF→SDF conversion, so sensors use composed poses. The housing has a small X offset to keep its front face outside the depth camera’s 0.02 m near clip.

Verified output contracts:

| ROS topic | Rate per simulation second | Frame | Format / layout |
|---|---:|---|---|
| `/zed2/left_raw/image_raw_color` | 30 Hz | `zed2_left_camera_optical_frame` | 2560×1440, `rgb8`, step 7680 |
| `/zed2/left_raw/camera_info` | 30 Hz | same | 2560×1440, `plumb_bob` |
| `/zed2/right_raw/image_raw_color` | 30 Hz | `zed2_right_camera_optical_frame` | 1280×720, `rgb8`, step 3840 |
| `/zed2/right_raw/camera_info` | 30 Hz | same | 1280×720, `plumb_bob` |
| `/zed2/right/image_rect_color` | 30 Hz | same | 1280×720, `rgb8`, step 3840 |
| `/zed2/right/camera_info` | 30 Hz | same | 1280×720, `plumb_bob` |
| `/zed2/depth/camera_info` | 15 Hz | `zed2_left_camera_depth_frame` | 1280×720, `plumb_bob` |
| `/zed2/depth/depth_registered` | Configured gate 3 Hz; measured 2.5 Hz under load | `zed2_left_camera_depth_frame` | Organized 1280×720 `32FC1`, step 5120 |
| `/zed2/point_cloud/cloud_registered` | Configured gate 10 Hz; measured 7.5 Hz under load | `zed2_left_camera_depth_frame` | Unorganized `height=1`, point step 24, fields `x,y,z,rgb` |

Additional ZED details:

- Raw depth rendering is configured at 15 Hz while consumed.
- Horizontal FOV is `1.7633` rad; near clip is 0.02 m.
- Left raw far clip is 800 m; the other current camera blocks use 300 m.
- Camera noise is Gaussian with stddev 0.007 in the current blocks.
- Left and right distortion coefficients differ. Raw and rectified right-camera renders also have independent noise. **Do not share the two right-camera renders.**
- Depth pixels are distances along the optical axis, not radial ranges. Fog processing converts to radial range internally and back.
- Depth image fog returns become close-range pixels; extinguished beams become `+inf`.
- Current clouds are dynamically unorganized with `height=1`. Do not introduce organized-cloud assertions.
- No explicit sensor `<anti_aliasing>` tags were found in current URDF files. Existing behavior comes from Gazebo defaults: normal cameras default to 4× MSAA and `DepthCameraSensor` uses 2×. This is separate from the GUI’s explicit 8× setting.

The measured depth-cloud width ranged from 920,999 to 921,341 points in the final check, with `point_step=24` and little-endian data.

### 7.3 Livox HAP

Current macro defaults in `urdf/livox_hap.xacro`:

- 10 Hz;
- depth image 245×57, horizontal ±61°, vertical ±14°;
- range 0.5–150 m, resolution 0.001 m;
- 45,300 samples per cycle and 453,000 points/s target;
- `scan_patterns/HAP.csv`: 1,048,576 points at 2.2 µs/point;
- plugin `gpu_topic` is `/fogged/livox_hap`, so the resampled ROS product receives fog through the scan stream.

The README’s fog section still mentions `min_range:=2.2`; the **current macro default is 0.5**, and the VL400 call site does not override it.

The mount joint is intentionally revolute and locked at zero, not fixed: fixed-joint lumping during URDF→SDF conversion would lose the mount pose. The sensor deliberately has no `<pose>` element because that conversion drops it; the link origin at the call site sets the lidar position. Current `cloud_type:=2` selects the Livox-style `sensor_msgs/msg/PointCloud2`. The plugin also supports XYZ-only PointCloud2 (`1`) and its custom message (`3`), but those are not the verified default.

Verified products:

| Topic | Rate | Frame | Layout |
|---|---:|---|---|
| `/livox_hap_points` | 10 Hz | `livox_hap_link` | `height=1`, point step 32, fields `x,y,z,intensity,ring`; width 13,937–13,964; `is_dense=false` |
| `/livox/lidar/pointcloud2` | 10 Hz | `livox_hap_link` | `height=1`, point step 28, fields `x,y,z,intensity,tag,line,timestamp`; width 44,517–45,281; `is_dense=true` |

These are separate products and are fogged exactly once through separate scan and cloud streams. The raw `/livox_hap/points` cloud is published by the GPU lidar, not by the resampling plugin.

### 7.4 Hesai QT128 — bunker

Current properties in `urdf/hesai_qt128.xacro`:

- 10 Hz, 128 elevation channels;
- 450 azimuth columns, approximately 0.8° spacing;
- vertical FOV ±0.918047 rad (±52.6°);
- range 0.1–60 m;
- Gaussian range-noise stddev 0.008 m;
- frame `hesai_lidar`;
- native topic `/hesai/points`, with cloud at `/hesai/points/points`;
- fog output `/fogged/hesai/points`, bridged to ROS `/hesai/points`.

Using 900 columns would match the finer real-device grid but was documented as approximately 4× heavier for the offscreen renderer. Do not change it as a free optimization.

### 7.5 Active bridge and odometry cautions

Active mappings in `config/bridge.yaml` include:

- `/cmd_vel` ROS→GZ;
- `/odom`, `/odom_ground_truth`, `/clock`, `/joint_states`;
- `/imu/data`, `/fix`, `/mag`;
- `/livox_hap_points` from `/fogged/livox_hap/points`;
- `/hesai/points` from `/fogged/hesai/points`;
- all current ZED color, camera-info, fogged depth, and ZED IMU mappings.

`/odom_ground_truth` is documented in the bridge as the true physics model pose without slip, drift, or integration error. Do not conflate it with `/odom`. `/odom_tracked`, Velodyne, and Ouster bridge entries are commented out. The README topic table is stale in this area.

The launch file patches the joint-state source using the **internal** `<world name="...">` and selected robot name. This is required because GZ scopes that topic as `/world/<world>/model/<robot>/joint_state`.

### 7.6 RViz default workload

`docker/shared_folder/rugged_sim.rviz` uses fixed frame `base_link` and a 30 fps target. Enabled displays include:

- RobotModel;
- Livox cloud on `/livox_hap_points`;
- ZED image on `/zed2/right_raw/image_raw_color`.

`Zed 2i Depth` is disabled (`Enabled: false` and `Value: false`). Therefore the default benchmark workload consumes Livox and right raw color, but not the expensive depth products. Enabling ZED Depth intentionally reactivates depth rendering and processing cost.

---

## 8. Smoke, fire, wind, and sensor-fog system

### 8.1 Visual plume

`models/Fog Generator/model.sdf` contains six overlapping smoke stages plus a fire source. All emitters start disabled.

| Stage | Rate (puffs/s) | Emitter size | Initial puff size | Lifetime (s) |
|---|---:|---|---|---:|
| Primary `fog_link` | 240 | 1.2 × 1.2 × 0.6 | 0.65 | 1.2 |
| `fog_stage_2` | 360 | 2.845 × 2.681 × 0.713 | 0.80 | 1.690 |
| `fog_stage_3` | 320 | 4.245 × 3.941 × 1.190 | 1.00 | 2.173 |
| `fog_stage_4` | 280 | 5.880 × 5.412 × 1.480 | 1.25 | 2.415 |
| `fog_stage_5` | 220 | 7.535 × 6.902 × 1.542 | 1.55 | 2.415 |
| `fog_stage_6` | 160 | 9.043 × 8.258 × 1.407 | 1.90 | 2.174 |
| Fire | 160 | 2.0 × 2.0 × 0.6 | 1.3 | 0.90 |

Native Ogre particles travel in straight lines at constant velocity. `FogLidarEffect` therefore places and aims short-lived segments along a shared curved trajectory. Primary on/off and preset changes are mirrored to secondary stages and fire. Routine secondary updates omit `particle_size`, because changing it marks the Ogre emitter dirty and recreates its particle system.

The plume:

- starts with a buoyant vertical column;
- entrains ambient `+Y` wind;
- bends downwind;
- expands in cross-wind, vertical, and axial directions;
- includes traveling 3-D meander and procedural billowing;
- fades through life-cycle color/opacity gradients;
- detaches and fades its tail when disabled instead of deleting the whole plume instantly.

`anchor_link` remains unsteered so the model’s static frame stays fixed while emitter stages move.

### 8.2 Main plume parameters

Current plugin values in `model.sdf`:

| Parameter | Value | Meaning |
|---|---:|---|
| `sigma_scale` | 0.35 | Analytical density multiplier; starting point, not a validated universal calibration. |
| `threads` | 12 | Maximum per-frame range/row workers for expensive processing. |
| `core_fraction` | 0.45 | Full-density core before soft-edge falloff. |
| `volume_scale` | 1.0 | Sensor-volume source-radius multiplier. |
| `box_offset` | `0 0 0` | Source offset in the model frame. |
| `backscatter_intensity` | -1.0 | Negative preserves each point’s original intensity. |
| `min_transmission` | 0.03 | Drop threshold for attenuated surface returns. |
| `turbulence` | 0.8 | Patchy-density strength. |
| `noise_scale` | 3.0 m | Primary billow feature size. |
| Noise-advection `wind` | `0 0.6 0` | Additional noise drift. |
| `ambient_wind` | `0 2.5 0` | Default breeze toward the robot spawn. |
| `wind_slew_tau` | 1.5 s | Wind-command smoothing. |
| `buoyancy_speed` | 1.0 | Initial buoyant rise. |
| `buoyancy_residual` | 0.08 | Residual buoyancy. |
| `buoyancy_tau` | 1.8 s | Buoyancy decay time. |
| `wind_coupling_tau` | 2.0 s | Wind entrainment time. |
| `initial_wind_frac` | 0.10 | Initial wind fraction. |
| `plume_lifetime` | 10.5 s | Total analytical age window. |
| `plume_spread` | 0.14 | Radial plume growth. |
| `vertical_spread_ratio` | 0.45 | Vertical expansion ratio. |
| `turbulent_diffusion` | 0.22 | Turbulent radial diffusion. |
| `axial_diffusion` | 0.12 | Axial puff overlap/diffusion. |
| `wind_buoyancy` | `0 0 1.0` | Legacy fallback vector; the current explicit `buoyancy_speed` takes precedence. |
| `axial_dilution` | 0.7 | Active axial density/age falloff, despite being grouped with the model’s legacy-compatibility comment. |
| `meander_amplitude` | 0.18 | Shared traveling-wave amplitude. |
| `meander_period` | 0.20 s | Shared traveling-wave period. |
| `fire_intensity` | 4.5 | Fire-light base intensity. |
| `fire_flicker` | 0.35 | Relative light-flicker amplitude. |

The fire emitter and orange point light are tied to the fog on/off state. Light flicker is driven through `/world/<world>/light_config`.

### 8.3 Launch and runtime controls

Enable at launch:

```bash
ros2 launch rugged_sim gazebo.launch.py fog_enabled:=true
```

The supplied Compose file already hardcodes `fog_enabled:=true`.

Toggle at runtime:

```bash
gz topic -t /model/fog_generator/link/fog_link/particle_emitter/emitter/cmd \
  -m gz.msgs.ParticleEmitter -p 'emitting: {data: true}'

# Use {data: false} to stop the source and let the tail fade.
```

Set wind at launch (all three components required):

```bash
ros2 launch rugged_sim gazebo.launch.py \
  wind_x:=3.0 wind_y:=1.0 wind_z:=0.0
```

Set wind at runtime:

```bash
gz topic -t /model/fog_generator/wind -m gz.msgs.Vector3d \
  -p 'x: 3.0, y: 1.0, z: 0.0'
```

A zero vector produces a calm buoyant column. Existing native particles retain their velocity; new puffs follow the slewed wind. The analytical front/tail transitions over the full plume age window.

`fog_intensity` controls the primary rate and is mirrored proportionally. `fog_size` scales the compact source ellipsoid and initial puff size; it does not directly set total plume length. Empty arguments preserve model values. Intensity must be finite and nonnegative; size must be finite and positive. Supplying a preset while `fog_enabled:=false` explicitly inserts an off command.

Fog position requires all of `fog_x`, `fog_y`, and `fog_z`. Runtime movement uses the world’s `set_pose` **service**, not a topic:

```bash
gz service -s /world/forest_ground-50-medium/set_pose \
  --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 300 \
  --req 'name: "fog_generator", position: {x: 20, y: 20, z: 4.3}, orientation: {w: 1.0}'
```

### 8.4 Analytical sensor volume

The sensor volume shares the visual plume’s centerline, gust, buoyancy, radii, and waves. It uses **20 local tangent-frame cross-sections**, not a horizontal sheet or rectangular wall.

`FogModel` implements Beer–Lambert extinction:

- integrate local density along each ray;
- scatter with probability `1 - exp(-tau)`;
- sample scatter distance by inverse CDF on cumulative optical depth;
- allow missed beams (`+inf`) to scatter, so valid returns can rise in smoke;
- attenuate or drop surface returns below `min_transmission`;
- preserve original intensity by default for fog returns.

Current hot-path details in `src/fog_effect/fog_model.cpp` and `include/fog_effect/fog_model.hh` include:

- frame-cached inverse rotation, center, reciprocal extents, and plume constants;
- precomputed symmetric ellipsoid quadratic forms;
- reusable local sensor origin;
- a slab test before density work;
- 5–14 midpoint integration steps, targeting roughly 1.3 m per step;
- lazy turbulence initialization only after a nonzero density sample;
- two turbulence evaluations per interacting ray with interpolation;
- an optical-depth cap of 6.0 for early-out;
- one shared `exp(-tau)` per ray;
- a legacy path for non-finite turbulence, including the old `0 * inf` behavior.

A fixed-seed 32³ tileable value-noise grid provides repeatable turbulence. RNGs are constructed locally inside workers; the old function-local `static thread_local` initialization bug must not be reintroduced.

### 8.5 Stream map and processing behavior

| Product | Raw input → fog output | Gate / demand |
|---|---|---|
| Livox scan | `/livox_hap` → `/fogged/livox_hap` | Permanent; consumed by the Livox resampling plugin. |
| Livox raw cloud | `/livox_hap/points` → `/fogged/livox_hap/points` | Permanent; bridged to `/livox_hap_points`. |
| Hesai cloud | `/hesai/points/points` → `/fogged/hesai/points` | Permanent; bridged to `/hesai/points`. |
| Ouster cloud | `/ouster/points/points` → `/fogged/ouster/points` | Stream exists, but current sensor and bridge are disabled. |
| ZED depth cloud | `/zed2/depth/image/points` → `/fogged/zed2/depth/points` | Gate 10 Hz; ROS demand topic `/zed2/point_cloud/cloud_registered`; pinhole model. |
| ZED depth image | `/zed2/depth/image` → `/fogged/zed2/depth/image` | Gate 3 Hz; ROS demand topic `/zed2/depth/depth_registered`; pinhole model. |

Each stream has a worker with **latest-frame-wins** pending-message behavior. Expensive clouds/images can additionally use per-frame range/row workers up to `threads=12`; these are spawned and joined for the frame. Do not replace this with a persistent pool, work stealing, RNG reuse, or reordered output without proving identical output and ordering.

Rate gates use **input message stamps**. Skipped frames publish nothing; RViz and bridges retain the last fogged frame. This lets queues drain instead of building an ever-growing backlog or republishing old data with misleading fresh stamps.

Cloud processing compacts retained points and swaps the output buffer. Depth images remain organized and write directly into output rows.

### 8.6 ROS-demand depth architecture

Only the two expensive ZED raw inputs are demand-driven:

- `/zed2/depth/image`;
- `/zed2/depth/image/points`.

A small `rclcpp` graph-query node shares the existing process-wide ROS context with the Livox plugin. The fog plugin must not shut that shared context down.

Behavior:

- ROS `count_subscribers` on the fogged ROS output controls only the corresponding raw GZ subscription.
- Camera-info and fogged output bridges remain permanently connected.
- Info-only consumption does not render depth.
- Raw image and cloud activate independently.
- Removing the last consumer idles the raw input again.
- Direct GZ-only consumers are a documented caveat: clear `<demand_driven>` in the two ZED stream blocks to restore permanent raw subscriptions.

Default idle state verified repeatedly:

```text
/zed2/depth/image:          subscribers=0
/zed2/depth/image/points:   subscribers=0
/zed2/depth/camera_info:    subscribers=1
/fogged/zed2/depth/image:   subscribers=1
/fogged/zed2/depth/points:  subscribers=1
```

Do not replace this with lazy GZ output bridging. Gazebo’s discovery and authenticated-connection registries are distinct, and one-shot UDP registration allowed a subscriber to be visible without a working data route.

The latest shutdown guard catches `spin_some` and `count_subscribers` exceptions during SIGINT/SIGTERM context invalidation. Live-graph errors retain the previous input state until the next scheduled check; shutdown disconnects normally instead of throwing through `PreUpdate`.

### 8.7 Calibration warning

The old horizontal-sheet calibration against the real Hesai smoke-cannon bag is **not valid quantitatively** for the new compact source and rising 3-D plume. `sigma_scale=0.35` is a starting point, not a claimed percentage match.

Revalidate range and valid-return statistics against the intended bag, robot, and sensor placement before using the simulation for quantitative perception claims.

---

## 9. Performance and rendering

### 9.1 Verified environment

- ROS 2 Jazzy.
- Gazebo Sim 8.16.0 in the verified container.
- `ros_gz_bridge` 1.0.25.
- NVIDIA GeForce GTX 1650 Ti, 4 GiB VRAM.
- Host also had AMD Renoir, intentionally unused.
- Fast DDS (`librmw_fastrtps_cpp.so`) in verified ROS processes.
- Default dense world approximately 20M triangles per full render.
- GPU frequently reached 100% utilization and approximately 47–50 W on a 50 W cap, around 70–75 °C, with roughly 2.3 GiB VRAM in the investigated workload.

### 9.2 Retained optimizations

| Optimization | Current state |
|---|---|
| Standard Release build | Retained; Release alone did not produce a meaningful full-setup runtime improvement. |
| Fog hot-path work | Retained: cached transforms/constants, local-origin reuse, lazy finite-noise work, optical-depth early-out, shared exponential, and cloud buffer swap. |
| ROS-demand ZED depth | Retained and verified; default idle workload avoids unused depth rendering. |
| Background RViz | Retained with the required braced shell command. |
| Six-stage realistic plume | Retained; accepted by the user. |
| GUI 8× MSAA | **Required** to prevent the reproduced presentation flicker. This intentionally gives back the earlier GUI-only AA=0 optimization. |
| NVIDIA-only rendering | Required. No AMD or integrated-GPU device is needed. |

### 9.3 Historical matched benchmarks

Normal workload meant the same world, robot, mature smoke, GUI/RViz state, default Livox + right raw image consumers, and `/tmp/benchmark_clock.py` subscribing only to `/clock`.

| Setup | Median RTF | Comment |
|---|---:|---|
| Original matched runs | 0.1394067219 | Six-run baseline. |
| First ROS-demand measurement | 0.1629070124 | +16.86%. |
| Then-final clean build | 0.1649902472 | +18.35%; runs 0.1820183178, 0.1649902472, 0.1601811454. |

These are **historical** measurements. There is no new matched benchmark proving AA=8 versus AA=0 performance after the flicker fix. The final single GUI stats sample around 17.1% is not a benchmark.

Activating depth restores its rendering and processing cost. ROS demand is a default-idle improvement, not a universal all-sensors-active speedup.

### 9.4 Benchmark cautions

- Use the same world, robot, smoke state, GUI/RViz state, and sensor configuration for comparisons.
- Use repeated runs and report medians and spread.
- `/tmp/benchmark_clock.py` subscribes only to `/clock`.
- `/tmp/benchmark_setup.py` and all-topic verifiers materially change workload.
- Use `/tmp/verify_rates_sequential.py` for one-topic-at-a-time checks.
- Do not use SIGSTOP, headless mode, or removed GUI/RViz windows as a final optimization.

---

## 10. Flicker investigation and resolution

### 10.1 Why earlier conclusions were insufficient

Early `magick import` images showed disappearing terrain, while Gazebo `/gui/screenshot` frames were complete. Those internal screenshots read a camera render texture, not necessarily final Qt/KWin presentation. They could not rule out the user’s visible flicker.

The successful reproduction used **full-screen KDE Spectacle captures of the actual compositor output**, with the active-window ID recorded for every frame. Browser-occluded frames were excluded rather than misclassified.

The initial container exit code 137 was investigated and found to be an intentional Docker stop: SIGTERM followed by SIGKILL, with `OOMKilled=false`. Exit 137 alone was not evidence of a crash.

### 10.2 Matched evidence

| Capture | Complete valid frames | Artifact |
|---|---:|---|
| GUI AA=0 baseline | 3/30 | `/tmp/flicker_full_contact.png` |
| GUI AA=0 reverse at verified fixed pose | 4/30 | `/tmp/flicker_aa0_reverse_contact.png` |
| GUI AA=8 matched pose and mature smoke | **30/30** | `/tmp/flicker_aa8_matched_contact.png` |
| Final AA=8 after shutdown-guard build | **23/23 valid**; 7 occluded excluded | `/tmp/flicker_final_soak_contact.png` |

Machine-readable counts are in `/tmp/flicker_ab_summary.json`.

### 10.3 Cause and fix

The optimization had set only MinimalScene’s GUI `<anti_aliasing>` to 0:

1. Ogre2 `TargetFSAA()` maps 0 to 1.
2. `Ogre2RenderTarget::BuildCompositor()` creates its explicit MSAA resolve only when `fsaa > 1`.
3. The non-resolved shared OpenGL texture allowed Qt/KWin to present partial scene renders.
4. Restoring MinimalScene’s default 8× MSAA reinstated the resolve and eliminated the reproduced dropouts.

Current fix: `config/gazebo_gui.config:49` contains `<anti_aliasing>8</anti_aliasing>`. Sensor-camera anti-aliasing was not changed.

For matched captures, `/tmp/reset_gui_camera.py` clears follow/track and calls `/gui/move_to/pose` with authored pose `-6 0 6 0 0.5 0`. The correct quaternion is pitch about Y: `(0, sin(0.25), 0, cos(0.25))`. An earlier reset using quaternion X/roll was rejected after image comparison.

### 10.4 Separate transport/shutdown issue

One independent Gazebo Transport discovery-thread segfault occurred during the 19:36 restart. It was followed by:

```text
could not count subscribers: rcl node's context is invalid
```

The demand path was hardened, and a controlled SIGINT later produced:

```text
[rclcpp]: signal_handler(SIGINT/SIGTERM)
[INFO] [gazebo-1]: process has finished cleanly
```

with no context exception, abort, or segfault. Log: `/tmp/flicker_sigint_test.log`.

The original Transport segfault did **not** repeat in the subsequent 19:43, 19:55, or 19:58 startups. It was not root-caused and must not be described as fixed. If it recurs, capture the complete log and Docker events before changing rendering code.

---

## 11. Verification evidence and artifacts

### 11.1 Builds and static checks

- Latest from-scratch package build after the shutdown guard: **20.6 s**, `Summary: 1 package finished [20.7s]`.
- Log: `/tmp/flicker_final_clean_build.log`.
- Earlier clean build: 27.1 s, `/tmp/final_clean_build.log`.
- The latest log places the belt generator’s two normal `wrote .../belt_band.dae` messages under colcon’s `stderr` section; the package still finished successfully.
- Passed at final checks: launch `py_compile`, wrapped GUI XML parsing, model XML, bridge YAML, Compose `config --quiet`, and `git diff --check`.
- No active `DEMAND_DIAG`, `gui_gpu`, `renderD129`, or hybrid-GPU references remained in the previously checked runtime source/configuration. This report mentions those names only as rejected approaches or audit targets.

The GUI config is Gazebo’s multi-root XML format. For generic XML validation, remove the XML declaration and wrap the content in a temporary root element; parsing it as a standalone one-root document produces a misleading error.

### 11.2 ROS-demand verification

Latest report: `/tmp/flicker_final_ros_demand_late_join.json`.

- Three complete cycles, nine activations.
- Correct raw activation/deactivation.
- Info-only remained render-idle.
- Permanent info/fogged bridges stayed connected.
- Zero duplicate stamps and zero out-of-order stamps.
- `ok: true`.
- Latest first-message latency: minimum 0.2149 s, median 0.7990 s, maximum 8.4082 s. The maximum was an info-only outlier; do not claim every latest activation was below 0.78 s.

### 11.3 Sequential sensor verification

Latest color/Livox report: `/tmp/flicker_final_color_livox_rates.json` (`ok: true`).

- All three color images and their camera-info streams: exactly 30 Hz per simulation second.
- Depth camera-info: exactly 15 Hz.
- Both Livox outputs: exactly 10 Hz.
- Topic types, frames, formats, static schemas, data lengths, and stamp ordering passed.

Latest depth report: `/tmp/flicker_final_depth_rates.json`.

- Fogged depth image: 2.5 Hz accepted under load.
- Fogged depth cloud: 7.5 Hz accepted under load.
- Configured gates remain 3 Hz and 10 Hz; they were not changed.
- The only failures are the two known rate-tolerance messages. Formats, schemas, layouts, and stamps otherwise passed.

### 11.4 Fog differential and serialization proofs

Earlier proofs remain relevant because the processing math was not changed by the later GUI/shutdown work:

- Original and optimized fog implementations were identical across **85,200 records**.
- Differential SHA256: `9a563233f1137d5b9a8ad059916982a8d4cc00eb63ce0193bd953d3f7c3848a5`.
- Seven complete `PointCloudPacked` serialization cases were identical, including empty input, binary data, pre-existing output, and approximately 22 MB payloads.

Do not rerun these solely for GUI-only changes. Rerun them if ray math, RNG behavior, ordering, or serialization changes.

### 11.5 NVIDIA-only audit

Script: `/tmp/audit_nvidia_only.py`. Output: `/tmp/flicker_final_nvidia_audit.json` (JSON followed by a final plain-text status line, so parse only the JSON object if using a strict JSON parser).

- Container nodes only `/dev/dri/card1` and `/dev/dri/renderD128`.
- Vendor/device `0x10de 0x1f95` (NVIDIA).
- AMD `card2`/`renderD129` nodes absent inside the container.
- RViz, Gazebo server, and Gazebo GUI file descriptors opened only `/dev/dri/renderD128`.
- `libdrm_amdgpu.so` could be mapped generically, but no AMD device was opened.
- Result: `NVIDIA_ONLY_DRM_NODES_OK`.

### 11.6 Hashes

| Artifact | SHA256 |
|---|---|
| Expanded `/tmp/vl400_spawn.urdf` | `a346455b5daf83cb84c5672f4813929c1837cdb0077169abbaa689cb2e717eb4` |
| Expanded `/tmp/vl400_bridge.yaml` | `aa5af75492cba392b54ea058341a33c5cbcf32579bd7c1c7abdf7c36461a3546` |
| Source `config/bridge.yaml` | `8a57d2007648f56d8e24437c555bdae00b9b4e8970954a368ce51e389a341653` |
| `docker/docker-compose.yml` | `d6f87a7751c68f0055fd96d8eea8bda7b71c56eacc5a4e9f408fecd4745c5346` |
| `launch/gazebo.launch.py` at report inventory | `6810b5fc6e363a3bb8187594b8ae1ca9bbc6c9c3342f5a293a9bfaceef88efb1` |

Recompute these after any edit or external change.

### 11.7 Useful ephemeral helpers

These existed on the host at report time but are not versioned:

| Script | Purpose |
|---|---|
| `/tmp/benchmark_clock.py` | RTF benchmark using only `/clock`. |
| `/tmp/wait_sim_ready.py` | Wait for simulation time and robot pose. |
| `/tmp/set_fog_state.py` | Enable/disable primary fog emitter. |
| `/tmp/verify_ros_demand_depth.py` | Late-join, info-only, activation, and disconnect cycles. |
| `/tmp/verify_rates_sequential.py` | One-topic-at-a-time rate/schema verification. |
| `/tmp/reset_gui_camera.py` | Clear tracking and restore the authored GUI camera pose. |
| `/tmp/audit_nvidia_only.py` | DRM node and process-FD audit. |
| `/tmp/gz_final_soak.py` | Complete internal Gazebo screenshot soak; not sufficient alone for presentation flicker. |
| `/tmp/gz_topic_counts.py` | GZ topic count diagnostics. |

Backups are under `/tmp/rugged_optimization_backup/`, including `pre_integrated_gpu_*` and `pre_demand_*`. `/tmp/pre_flicker_gazebo_gui_aa0.config` preserves the flickering configuration for reference only; **do not restore it**.

---

## 12. Current working-tree inventory

### 12.1 Modified tracked files

| File | Current work represented |
|---|---|
| `CMakeLists.txt` | Release default, `rclcpp` linkage for fog demand, existing plugin/build architecture. |
| `README.md` | Smoke, performance, demand, GUI, and usage documentation; also contains the drift listed below. |
| `docker/docker-compose.yml` | Background RViz command; NVIDIA-only setup. |
| `docker/rugged-jazzy.Dockerfile` | Host-mounted workspace approach; image-time clone/build steps commented out. |
| `include/fog_effect/fog_lidar_effect.hh` | Stream, worker, plume, and ROS-demand state. |
| `include/fog_effect/fog_model.hh` | Plume volume, cached transforms/constants, ray model. |
| `launch/gazebo.launch.py` | GUI config, validated fog presets, subscriber-ready wait, wind validation, actual defaults. |
| `models/Fog Generator/materials/textures/fire_particle.png` | Updated fire texture. |
| `models/Fog Generator/materials/textures/firecolors.png` | Updated fire gradient. |
| `models/Fog Generator/model.sdf` | Six-stage plume, fire, analytical volume, streams, and ROS demand. |
| `src/fog_effect/fog_lidar_effect.cc` | Plume steering, stream processing, demand subscriptions, shutdown guard. |
| `src/fog_effect/fog_model.cpp` | Current ray/density/noise implementation and hot paths. |
| `tools/generate_fire_textures.py` | Fire/smoke texture generation. |

### 12.2 Untracked files at inventory

- `config/gazebo_gui.config` — required GUI layout and AA=8 fix.
- `docker/shared_folder/rugged_sim.rviz` — default RViz workload.
- `models/Fog Generator/materials/textures/smoke_colors.png`.
- `models/Fog Generator/materials/textures/smoke_mid_colors.png`.
- `models/Fog Generator/materials/textures/smoke_drift_colors.png`.
- `models/Fog Generator/materials/textures/smoke_puff.png`.
- `launch/__pycache__/` — generated bytecode; should not be committed.
- `tools/__pycache__/` — generated bytecode; should not be committed.
- `AI_HANDOFF.md` — this new report.

`config/bridge.yaml` was not modified in the final state.

---

## 13. Documentation drift and known caveats

Treat current source/Xacro/launch/bridge files as authority until the intended behavior is clarified.

| Topic | Documentation or comment | Current file behavior |
|---|---|---|
| Default world | README says `forest_ground-100-easy` in several places. | Launch defaults to **`forest_ground-50-medium`**. |
| Compose fog switch | README says `FOG_ENABLED=true docker compose up`. | Compose hardcodes `fog_enabled:=true`; no `FOG_ENABLED` substitution exists. Setting `FOG_ENABLED=false` does nothing. |
| RMW | Dockerfile writes `export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` into `.bashrc`. | Noninteractive Compose did not source that line; verified processes used Fast DDS with RMW unset. Interactive shells may behave differently. |
| VL400 sensors | README introduces a VLP-16. | VLP-16 and Ouster blocks are commented out in `sentry.xacro`. |
| `gpu` / `organize_cloud` | README implies broad active behavior. | Current values only feed the disabled VLP-16 path; effectively inert. |
| Argument portability | README says every other argument works for both robots. | Launch passes `gpu` and `organize_cloud` only to VL400; bunker takes no such Xacro args. |
| Odometry topics | README describes `/odom` as slip-free and lists `/odom_tracked`; omits active ground truth. | Bridge actively maps `/odom` and `/odom_ground_truth`; `/odom_tracked` is commented. Verify semantics before using them interchangeably. |
| Other bridged sensors | README topic table lists Velodyne. | Velodyne and Ouster bridge entries are commented. |
| Livox minimum range | Fog README says plugin `min_range:=2.2`. | Current macro default is **0.5 m**, with no VL400 override. |
| Sensor anti-aliasing | GUI/README comments say it is configured in URDF. | No explicit sensor AA tags were found; Gazebo defaults apply (normal 4×, depth 2×). |
| Spawn defaults | README table gives simplified X/Y/Z values. | Actual per-world table and bunker offset in launch are authoritative. |
| Ray-step comment | `fog_model.cpp` says approximately 1.5 m and 4–12 steps. | The executable code uses 5–14 steps and `ceil(segment_length / 1.3)`; update the comment or trust the code, not the stale comment. |
| Package metadata | `package.xml` | License is `TODO` and maintainer contains placeholder information. |
| Temporary verification code | Many helpers are in `/tmp`. | They are not versioned and container-local copies are lost on container removal. |

Other known caveats:

- Numerous SDF warnings about `<scale>` under `<include>` and `<gz_frame_id>` under `<sensor>` are noisy but were not, by themselves, the flicker cause.
- NVIDIA `libEGL warning: egl: failed to create dri2 screen` messages remained present. They are a lead for future investigation, not proof of the presentation bug.
- The old smoke-bag percentages are not valid for the new plume.
- The current container is absent; all runtime commands require recreation first.
- One independent Transport segfault remains unexplained despite not recurring.

---

## 14. Invariants and constraints for future work

Unless the user explicitly requests a behavior change, preserve all of the following:

1. **NVIDIA-only device requirement.** Do not re-enable AMD, integrated GPUs, `gui_gpu`, split rendering, or `/dev/dri/renderD129`.
2. **GUI 8× MSAA.** Do not disable it as a performance optimization. Sensor-camera AA behavior is separate.
3. **Physics:** 250 Hz / 4 ms.
4. **World density:** especially the default 516-include world and its vegetation.
5. **Sensor contracts:** rates, resolutions, formats, noise, frames, topics, and output behavior.
6. **ZED independent renders:** do not share raw/rectified right-camera renders; distortion and noise differ.
7. **Cloud layout:** current verified clouds are unorganized with `height=1`.
8. **Fog gates:** ZED cloud `<rate>10</rate>` and image `<rate>3</rate>`; measured 7.5/2.5 Hz under load is established latest-wins behavior, not a reason to rewrite the gates silently.
9. **Smoke design:** six stages, emitter rates/lifetimes/sizes, plume lifetime, ray-integration quality, and noise quality unless intentionally retuning with new evidence.
10. **Demand architecture:** permanent camera-info/fogged output bridges and ROS-count-controlled raw depth inputs. Do not reintroduce lazy GZ output bridges.
11. **Shared ROS context:** do not shut down the process-wide `rclcpp` context from the fog plugin.
12. **Default benchmark workload:** Livox + right raw image in RViz, GUI enabled, ZED Depth disabled, mature smoke, and a `/clock`-only benchmark subscriber.
13. **Numerical behavior:** no fast-math, architecture-specific flags, reassociated rotations, work stealing, RNG reuse, or persistent worker pool without identical-output and ordering proof.
14. **Visual verification:** use actual presented-display captures for flicker, not only Gazebo camera textures or process liveness.
15. **Existing work:** preserve all uncommitted user work, textures, Dockerfile edits, smoke implementation, and RViz configuration.

---

## 15. Approaches tested and rejected

| Approach | Result / reason not to retry unchanged |
|---|---|
| Hybrid AMD/NVIDIA rendering | Violates device agnosticism and was associated with rendering problems. Fully reverted. |
| Lazy color-camera ROS bridging | Technically worked, but performance was within noise. `config/bridge.yaml` remains unchanged. |
| Lazy depth output using only `Publisher::HasConnections()` | Intermittent failure: authenticated-connection registry could remain false while discovery already showed a subscriber. |
| `TopicInfo OR HasConnections()` dual discovery | Could activate raw inputs while the output publisher had no authenticated route; ROS messages did not arrive. |
| Explicit Cyclone DDS | Matched median 0.1413031551 versus Fast DDS A 0.1405951378: about 0.50%, within spread. |
| Vulkan backend | Failed with `RenderSystem_Vulkan.so: undefined symbol: _ZN7glslang17InitializeProcessEv`. |
| OGRE scene worker-thread environment variables | No meaningful benefit; removed. |
| Release compilation alone | No meaningful full-setup runtime improvement, although Release remains retained. |
| SIGSTOP/headless diagnostics as final optimization | Not acceptable as the delivered setup. |
| All-topic Python rate verification | Saturates transport and produces misleading failures. Use sequential checks. |
| Organized-cloud assertions | Incorrect for the current dynamically compacted, unorganized outputs (`height=1`). |
| Sharing ZED right-camera renders | Raw distortion coefficients and independent noise differ. |
| Fast-math, reassociated rotations, work stealing, RNG reuse, persistent worker pool | Not introduced without identical-output and ordering proof. |
| GUI AA=0 for performance | **Root cause of the reproduced presented-frame flicker. Do not restore.** |

---

## 16. Recommended next steps

### Priority 0 — preserve and recreate safely

1. Recheck `git status`, HEAD, and container state; external changes occurred during this session.
2. Preserve the current diff and untracked files before any cleanup.
3. Recreate `rugged-jazzy` with the current Compose setup.
4. Copy any needed host `/tmp` verification helpers into the recreated container, or preferably promote them into versioned `tools/` scripts.

### Priority 1 — make the project reproducible for another AI

1. Decide which defaults are intended, then reconcile README, launch, Compose, and Dockerfile rather than blindly changing code to match stale documentation.
2. Clarify whether Compose should always enable fog or expose a real `FOG_ENABLED` argument.
3. Align the interactive-shell RMW configuration with the verified Fast DDS setup, or document how to select each explicitly.
4. Correct the actual sensor list, odometry table, Livox range, and sensor-AA comments.
5. Add generated `__pycache__` directories to `.gitignore` and avoid committing them.
6. Move the benchmark, demand, sequential-rate, camera-reset, and NVIDIA-audit helpers into versioned tools with usage documentation.

### Priority 2 — validate behavior quantitatively

1. Run a new matched AA=8 benchmark before making further performance claims.
2. Revalidate smoke density and return statistics against the intended real bag and sensor placement.
3. Test both robots and several world variants; most recent deep verification centered on VL400 + `forest_ground-50-medium`.
4. If the Transport segfault recurs, capture complete logs, Docker events, kernel/OOM evidence, and a reproducible timeline before changing code.

### Priority 3 — cleanup

- Resolve `package.xml` license/maintainer placeholders.
- Review which untracked textures/GUI/RViz files should be committed and create a deliberate checkpoint only after user review.
- Keep experimental backups and browser/capture artifacts out of the repository unless they are intentionally documented as test fixtures.

---

## 17. Command reference for the next AI

### Build inside an existing container

```bash
docker exec -w /root/ros2_ws rugged-jazzy bash -c \
  'source /opt/ros/jazzy/setup.bash &&
   rm -rf /root/ros2_ws/build/rugged_sim &&
   colcon build --packages-select rugged_sim'
```

### Wait for readiness

Copy `/tmp/wait_sim_ready.py` into the container first if needed:

```bash
docker cp /tmp/wait_sim_ready.py rugged-jazzy:/tmp/wait_sim_ready.py

docker exec rugged-jazzy bash -c \
  'source /opt/ros/jazzy/setup.bash;
   source /root/ros2_ws/install/setup.bash;
   export READY_TARGET_SIM=12;
   export READY_TIMEOUT=240;
   python3 /tmp/wait_sim_ready.py'
```

### Normal RTF benchmark

```bash
docker cp /tmp/benchmark_clock.py rugged-jazzy:/tmp/benchmark_clock.py

docker exec rugged-jazzy bash -c \
  'source /opt/ros/jazzy/setup.bash;
   source /root/ros2_ws/install/setup.bash;
   export BENCH_DURATION=20;
   export BENCH_OUT=/tmp/result.json;
   timeout 35 python3 /tmp/benchmark_clock.py'
```

### ROS-demand reconnect cycles

```bash
docker cp /tmp/verify_ros_demand_depth.py rugged-jazzy:/tmp/verify_ros_demand_depth.py

docker exec rugged-jazzy bash -c \
  'source /opt/ros/jazzy/setup.bash;
   source /root/ros2_ws/install/setup.bash;
   export CYCLES=3;
   python3 /tmp/verify_ros_demand_depth.py'
```

### Sequential sensor checks

```bash
docker cp /tmp/verify_rates_sequential.py rugged-jazzy:/tmp/verify_rates_sequential.py

docker exec rugged-jazzy bash -c \
  'source /opt/ros/jazzy/setup.bash;
   source /root/ros2_ws/install/setup.bash;
   export VERIFY_OUT=/tmp/sensor_rates_sequential.json;
   export VERIFY_MAX_WALL=45;
   python3 /tmp/verify_rates_sequential.py'
```

For lower transport load, set `VERIFY_TOPICS` to a comma-separated subset and run groups sequentially.

### Fog toggle

```bash
docker cp /tmp/set_fog_state.py rugged-jazzy:/tmp/set_fog_state.py

docker exec rugged-jazzy bash -c \
  'source /opt/ros/jazzy/setup.bash;
   source /root/ros2_ws/install/setup.bash;
   export FOG_VALUE=true;
   python3 /tmp/set_fog_state.py'
```

### NVIDIA-only audit

```bash
docker cp /tmp/audit_nvidia_only.py rugged-jazzy:/tmp/audit_nvidia_only.py
docker exec rugged-jazzy python3 /tmp/audit_nvidia_only.py
```

Expected final line: `NVIDIA_ONLY_DRM_NODES_OK`.

### Static checks on the host

```bash
cd /home/duarte/git/rugged_sim
python3 -m py_compile launch/gazebo.launch.py
docker compose -f docker/docker-compose.yml config --quiet
git diff --check
```

Also parse `models/Fog Generator/model.sdf` and `config/bridge.yaml`. For `config/gazebo_gui.config`, use a wrapper root as described in section 11.1.

---

## 18. Final checklist before changing the simulation

Ask and answer these before editing:

- [ ] Have I preserved the current uncommitted diff and untracked assets?
- [ ] Have I rechecked HEAD and whether `rugged-jazzy` exists?
- [ ] Am I changing current file behavior or only correcting stale documentation?
- [ ] Does the change alter sensor output, world density, physics, smoke shape, or rendering behavior?
- [ ] If performance-related, do I have a matched baseline and repeated measurements?
- [ ] If flicker-related, am I capturing the actual presented window?
- [ ] If depth-related, have I tested late join, info-only behavior, disconnect, and direct-GZ caveats?
- [ ] If ray/math/ordering-related, have I rerun differential and serialization proofs?
- [ ] Have I rerun the NVIDIA-only audit and sequential sensor checks?
- [ ] Have I left the user with a running, functional setup rather than a diagnostic-only configuration?

**Single most important warning:** the current work is valuable and uncommitted. Do not start with `git reset --hard`, `git clean`, or restoration of old backup files.
