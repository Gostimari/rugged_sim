# rugged_sim (ROS 2)

Gazebo simulation of off-road robots in forest worlds. Two robots can
be simulated, selected with the `robot` launch argument:

* **`vl400`** (default) - skid-steer tracked mulcher with animated tread
  plates, a front mulcher, a Livox HAP lidar, a ZED2i stereo camera, an
  IMU/GPS/magnetometer and a VLP-16 lidar.
* **`bunker`** - the Bunker platform (`urdf/bunker.xacro`, originally
  the SolidWorks export from `bunker_description`, now part of this
  package together with its mesh and sensor frames). The exported mesh
  has no wheel links, so the tracked running gear is rebuilt in the URDF
  with the same track/cleat system as the VL400. Simulated sensors: Hesai
  QT128 lidar (`urdf/hesai_qt128.xacro`, cloud on `/hesai/points`), ZED2i
  stereo camera + its IMU (`/zed2/*`), IMU/magnetometer (`/imu/data`, `/mag`)
  and GPS (`/fix`). The radar frame stays geometric.

## Installation

### Docker (recommended)

This is the **recommended way** to run the simulation — everything comes
in a self-contained image and the host only needs Docker.

```bash
# Let the container's root user open windows on your display. Needed
# once per login session (X forgets it on reboot/relogin); without it
# the Gazebo GUI and the sensor rendering die with
# "Authorization required, but no authorization protocol specified".
xhost +local:root

Go to the docker/ folder and run:

docker compose up             # run, creates the container; Ctrl-C stops the simulation

docker compose down           # stop, deletes the container
```

#### Jazzy and Lyrical compatibility

The package builds on both distros unmodified. `CMakeLists.txt` detects
which gz-sim configuration the distro provides — the unsuffixed vendor
configs (`gz-sim`, `gz-math`, `gz-msgs`, `gz-transport`, `gz-plugin`) on
Lyrical, the versioned ones (`gz-sim8`, `gz-math7`, `gz-msgs10`,
`gz-transport13`, `gz-plugin2`, with the plugin register in its own
`gz-plugin2-register` config) on Jazzy — and maps the link targets
automatically, so switching distros needs no edits.

## Manual install

### Cloning this repository (git LFS)

All heavy mesh assets (`*.stl`, `*.STL`, `*.dae`, `*.obj`, `*.glb`,
`*.zip` — the robot meshes and the ~3.7 GB terrain models) are stored
with **git LFS**. Install and enable it **before** the first clone or
pull, otherwise the working tree gets 130-byte LFS pointer files
instead of the real meshes:

```bash
sudo apt install git-lfs
git lfs install          # once per user / per clone
git clone git@github.com:Gostimari/rugged_sim.git   # then clone or pull
```

How to tell the pointers are there (the simulation does not launch):

- Mesh files are tiny (~130 B) and start with
  `version https://git-lfs.github.com/spec/v1`.
- gz-sim logs `Unable to read STL` / `Unable to load collada file`
  and then crashes with `ODE INTERNAL ERROR 1 ... "vertices" failed`.

Recovery if it ever happens:

```bash
git lfs pull            # fetch from remote + rewrite the working tree
git lfs checkout        # or: restore from the local cache (.git/lfs)
```

Rebuild after any pull/checkout that touches the mesh files — `install/`
holds copies, and gz-sim loads the meshes from there, not from `src/`.

### Dependencies

All dependencies are declared in `package.xml`. The recommended way to
install them is `rosdep` (it reads `package.xml` directly, so this list
can't drift out of sync):

```bash
sudo apt install python3-rosdep
rosdep init      # only the first time
rosdep update
rosdep install --from-paths src --ignore-src -r -y
```

Or install them explicitly (ROS 2):

```bash
sudo apt install \
  ros-$ROS_DISTRO-ament-cmake \
  ros-$ROS_DISTRO-rosidl-default-generators ros-$ROS_DISTRO-rosidl-default-runtime \
  ros-$ROS_DISTRO-std-msgs ros-$ROS_DISTRO-sensor-msgs ros-$ROS_DISTRO-geometry-msgs \
  ros-$ROS_DISTRO-nav-msgs ros-$ROS_DISTRO-rosgraph-msgs \
  ros-$ROS_DISTRO-rclcpp ros-$ROS_DISTRO-rclpy ros-$ROS_DISTRO-tf2-ros \
  ros-$ROS_DISTRO-ament-index-cpp \
  ros-$ROS_DISTRO-gz-sim-vendor ros-$ROS_DISTRO-gz-math-vendor \
  ros-$ROS_DISTRO-gz-msgs-vendor ros-$ROS_DISTRO-gz-transport-vendor \
  ros-$ROS_DISTRO-gz-plugin-vendor \
  ros-$ROS_DISTRO-ros-gz-sim ros-$ROS_DISTRO-ros-gz-bridge \
  ros-$ROS_DISTRO-xacro ros-$ROS_DISTRO-robot-state-publisher \
  ros-$ROS_DISTRO-joint-state-publisher ros-$ROS_DISTRO-joint-state-publisher-gui \
  ros-$ROS_DISTRO-rviz2 \
  python3-scipy
```

### Build

`rugged_sim` has no external description dependency: both robots, their
meshes and their sensor frames live in this package.

```bash
cd ~/ros2_ws
colcon build --packages-select rugged_sim
source install/setup.bash
```


```bash
# Full simulation (default world: forest_ground-100-easy)
ros2 launch rugged_sim gazebo.launch.py

# Headless (server only, offscreen sensor rendering)
ros2 launch rugged_sim gazebo.launch.py headless:=true
```

Launch arguments:

| arg | default | meaning |
|---|---|---|
| `world` | `worlds/forest_ground-100-easy.world` | world file to load |
| `robot` | `vl400` | robot to simulate: `vl400` or `bunker` |
| `headless` | `false` | no GUI, offscreen rendering |
| `gui_config` | `config/gazebo_gui.config` | GUI layout; keeps 8× MSAA in the separate GUI view to prevent presented-frame flicker; sensor cameras are independent |
| `fog_enabled` | `false` | enable smoke as soon as the robot and emitter transports are ready |
| `gpu` | `true` | GPU-accelerated sensors (lidar/camera) |
| `organize_cloud` | `false` | organize the VLP-16 cloud into rows (2D PointCloud2) |
| `x` `y` `z` `yaw` | `0` `20` `5` `-1.57` | robot spawn pose override; see below |

The spawn pose is **automatic per world**: the launch looks up the world
file in a per-world table (`spawn_poses` in `gazebo.launch.py`) and spawns
the robot at a sensible height above the terrain at (0, 20). Passing
explicit `x:=`/`y:=`/`z:=`/`yaw:=` launch arguments overrides the table.

To add a new world (or move the spawn point), measure the terrain height
`h` at the desired `x, y` and add an entry with `z ≈ h + 0.35` to the
`spawn_poses` dict in `launch/gazebo.launch.py`.

## Choosing a robot

```bash
# VL400 tracked mulcher (default)
ros2 launch rugged_sim gazebo.launch.py

# Bunker
ros2 launch rugged_sim gazebo.launch.py robot:=bunker
```

Every other argument works for both robots: `world`, `x/y/z/yaw` and the
fog presets are independent of the robot choice.

Both robots publish their joint states from Gazebo (gz
`JointStatePublisher` -> `ros_gz_bridge` -> `/joint_states` ->
`robot_state_publisher`). `joint_state_publisher` is never used: it would
publish a second, zero-valued `/joint_states` stream that fights the
simulated one.

### VL400 running gear

The belt loop is the convex hull of the three belt circles in the track
link frame - two road wheels (x 0.555 and 1.005, z 0.501, r 0.49) and the
small front roller (x 1.755, z 0.25, r 0.24), each 0.03 m outside the
visible wheel (`<wheel>` r 0.46 / 0.46 / 0.21 plus `belt_offset 0.03` in
`TrackVisual`, same numbers for `belt_band_generator`). The loop is built
from the *external tangents* between neighbouring circles plus the wheel
arcs, so the belt leaves every wheel tangentially, like a real belt.

That tangency had a sign error: the solver solved `u.n = (r_b - r_a)/d`
instead of `(r_a - r_b)/d`, which is invisible while the two radii are
equal but tilts the "tangent" by 20-34 deg as soon as they differ - the
belt then met the front roller along a chord instead of tangentially and
the crease next to it read as a hard angle. Both `belt_band_generator.cc`
and `src/track_visual/TrackVisual.cc` are fixed, so the band and the
cleats share the same corrected loop (the largest turn on the outline is
now the 5.6 deg arc sampling step, no kinks).

Two more things made that transition read as a fold in the middle of the
top run, and both are fixed in `belt_band_generator`:

* the inner ring was offset *radially* from the loop's centroid, so the
  band's thickness varied with the surface angle - 25 mm where the belt
  wraps a wheel, down to 12 mm where it runs straight. It is now offset
  perpendicular to the loop (angle bisector, scaled by 1/cos of the half
  angle), so the section is a constant 25 mm all the way round;
* every triangle carried its own flat normal, which turned each facet of
  the wheel arcs into a visible plane and put a hard shading break where
  the curvature changes. The shaded normals are now averaged along the
  loop (hard edges kept only across the belt's rim), so the band shades as
  one continuous surface.

Because the belt really is tangent now, its underside sits at z = 0.011
instead of on the sagging chord it used to follow, so the belt collision
box and the bump-catcher pad moved down with it (box underside at
z = 0.011, pad 7.5 cm above it): the machine stands on the track it
shows instead of on an invisible plane 3 cm above it, and the pad keeps
exactly the same clearance to the belt as before. The front roller stayed
at r 0.2 - the angle came from the tangent solver, not from its size.

### Bunker running gear

The Bunker STL is a single mesh with its tracks baked in and no wheel
links, so `urdf/bunker.xacro` rebuilds the tracked running gear with the
same system the VL400 uses, scaled to the platform:

```
base_link                STL visual, box collision
  track_left_wheel_link  revolute(y, locked)  belt collisions + band
    26 x (arm revolute + cleat prismatic)     animated by TrackVisual
  track_right_wheel_link revolute(y, locked)  belt collisions + band
    26 x (arm revolute + cleat prismatic)     animated by TrackVisual
```

The band and the grousers follow the **track that the CAD mesh already
moulds in**, not a simplified shape. Measured from the STL in the belt's own
lateral band (|y| 0.165..0.270) that outline is a convex silhouette
0.692 m long and 0.306 m tall - flat bottom run, the rear end as a dense
traced arc (a fitted circle was up to 33 mm outside it), a raked front ramp
climbing to a small round nose, and a flat return run at
z = +0.030, which is hidden behind the side skirt: the skirt is outboard of
the belt (y up to 0.282, belt at y 0.167..0.268) and its top edge is at
z = +0.038, so the return run and the grousers pass behind it instead of
standing on top of the metal cover. The previously used "two 54.5 mm wheels
under the fender" stadium was 10 cm shorter than the moulded track and sat
inside the hull, so the animated cleats cut through the middle of the
modelled wheels.

One adjustment is made to that outline: the moulded belt surface on the
return run reaches z = +0.036, 6 mm above the traced contour, which showed
as a grey stripe along the top of the tracks. The return run is therefore
lifted to z = +0.038 - just high enough to swallow the belt surface (1.1 mm
clear at the tightest point) and level with the top edge of the side skirt,
which starts at |y| 0.280 while the band ends at 0.2735, so the two never
touch - and drops back onto the traced contour over the last 30 mm at each
end. The band reads as one thicker tread instead of a slab sitting on the
track: the earlier 29.5 mm static cover stood 20 mm proud of the deck and
looked like a black box.

The outline is stored once, as the `bk_loop_poly` property of
`urdf/bunker.xacro` (track link frame, 35 points, **3 mm** outside the
moulded belt so the track stands proud of it instead of disappearing inside
the built-in one, and the two surfaces cannot z-fight).
`CMakeLists.txt` reads that property and feeds it to
`belt_band_generator --polygon`, and the `TrackVisual` plugin rides the
grousers along the *same* polygon, so the plates always sit on the band's
outer face - including the raised return run - and the mesh can never drift
away from the plates. The mesh is rebuilt on every `colcon build`.

| Quantity | Value |
|---|---|
| belt loop | explicit polygon `bk_loop_poly` (35 points), perimeter 1.73 m, 3 mm outside the moulded track, return run lifted to z = +0.038 |
| band | `meshes/bunker_belt_band.dae`, generated at build time from that same polygon, so the grousers ride its outer face all the way round |
| band size | follows the moulded track: x -0.331..0.363, z -0.275..0.038 |
| belt centres | y = +/-0.2175 m, band 0.112 m wide - 5.5 mm proud of the moulded belt (0.101 m) on each side, otherwise the grey mesh wins the depth test and shows through |
| band section | 18 mm thick radially - just enough to sit outside the moulded belt without looking like a slab |
| grousers | 26 per side, 0.066 m pitch; 6 mm radius, 0.114 m long bars, half embedded in the band surface |
| polar centre | x = 0.2639, z = 0.0957 (link frame), 0.362 m to the farthest loop point |
| track collisions | bottom box + two belt wheels (r 54.5 mm) + upper pad |

`TrackVisual` supports `<polygon>x,z x,z ...</polygon>` (belt surface, any
winding) and `<center>x z</center>` (polar centre of the cleat arms); the
VL400 uses `<wheel>` circles, the bunker the polygon. The grousers are
cylinders with a lateral axis: the polar arm only points along the belt
normal on the round ends, so on the long straight runs a flat cleat would
sit skewed by up to ~50 deg, while a bar symmetric about that axis looks
identical wherever it is on the loop. `belt_band_generator` takes the same
`--polygon`, so a track whose outline is not a circle hull is described
exactly. It also winds every triangle so that its geometric normal agrees
with the stored face normal: an explicit polygon and the circle hull can be
traversed in opposite directions, and a band wound the wrong way round is
culled by the renderer - it looks transparent and the moulded track shows
straight through it. Cleat positions were checked against the loop in a live run:
**0.0 mm deviation** over all 26 plates.

gz-sim systems it carries:

| system | why |
|---|---|
| `JointStatePublisher` | `/joint_states` from the simulation, same contract as the VL400 |
| `TrackController` x2 | moving contact surface for each belt |
| `TrackedVehicle` | turns `/cmd_vel` into per-track speeds (`/odom_tracked`) |
| `TrackVisual` | cleat animation along the belt loop |
| `OdometryPublisher` x2 | `/odom` and `/odom_ground_truth`, the same two topics the VL400 exposes |

Notes:

* It is a real physics body now: 41 kg split 36 kg hull + 2.5 kg per belt,
  belt friction `mu = 1.0` (the terrain models carry 2.0 and the engine
  combines the pair conservatively, so 1.0 is what the tracks get). It
  climbs until the slope exceeds `atan(1.0) = 45 deg` and then slides,
  like a small tracked platform should.
* The STL cannot lose its baked-in tracks, so the animated band covers
  them from the outside: it follows the modelled track surface 3 mm out on
  the sides and 1.1 mm clear of its top surface on the return run (close
  enough to hide it, far enough not to z-fight), 0.112 m wide against the
  0.101 m moulded belt.
* The spawn heights of the per-world table are tuned for the big VL400
  (2.4 m of track); the bunker is only 0.69 m long and 0.33 m tall, and
  dropped from the same height onto a slope it tumbles onto its back. The
  launch therefore subtracts 1.4 m from the table value for
  `robot:=bunker` (`spawn_z_offset` in `gazebo.launch.py`), which puts it
  ~0.3 m above the terrain at the spawn point of every world - enough to
  settle, small enough not to flip. Any single axis can still be
  overridden on its own, and an explicit `z:=` wins over the offset:

  ```bash
  ros2 launch rugged_sim gazebo.launch.py robot:=bunker z:=3.5
  ```

## Choosing a world

Worlds live in `worlds/`. The `model://` props (trees, ground, rocks, ...)
are resolved automatically from this package's `models/` directory, so you
only need to point the `world` argument at a `.world` file.

| file | world name (internal) | description |
|---|---|---|
| `forest_ground-50-easy.world` | `forest_ground-50-easy` | forest, 50 size, easy |
| `forest_ground-50-medium.world` | `forest_ground-50-medium` | forest, 50 size, medium |
| `forest_ground-50-hard.world` | `forest_ground-50-hard` | forest, 50 size, hard |
| `forest_ground-100-easy.world` | `forest_ground-100-easy` | forest, 100 size, easy (**default**) |
| `forest_ground-100-medium.world` | `forest_ground-100-medium` | forest, 100 size, medium |
| `forest_ground-100-hard.world` | `forest_ground-100-hard` | forest, 100 size, hard |
| `forest_ground-200-easy.world` | `forest_ground-200-easy` | forest, 200 size, easy |
| `forest_ground-200-medium.world` | `forest_ground-200-medium` | forest, 200 size, medium |
| `forest_ground-200-hard.world` | `forest_ground-200-hard` | forest, 200 size, hard |

```bash
# Example: run the 200-tree hard forest
ros2 launch rugged_sim gazebo.launch.py \
  world:=/root/ros2_ws/src/rugged_sim/worlds/forest_ground-200-hard.world
```

Vegetation collision: grass tufts, bushes and fir saplings have **no
collision** — the robot drives through them. Only tree trunks (and the
terrain) are solid.

### Performance settings

The supplied worlds use **250 Hz / 4 ms physics**. Vegetation and terrain
visuals have `<cast_shadows>false</cast_shadows>` (the robot still casts
shadows), avoiding a second render pass over the dense forest meshes;
this does not change collision geometry, lidar rays, or any sensor
parameter. The default smoke model uses six overlapping visual emitters (about
3.1k authored particles across a full steady-state cycle) driven by one
buoyant 3-D plume sampler. Short straight-line particle segments approximate
the curved plume, while soft fBm billows fade through life-cycle alpha
gradients; routine updates do not recreate the Ogre particle systems. For maximum shadow fidelity
or a smaller physics step, restore `<cast_shadows>true</cast_shadows>` and
the 500 Hz / 2 ms values in the `.world` files; expect a lower real-time
factor on dense worlds.

The supplied Compose file keeps the sensor server, Gazebo GUI, and RViz on
NVIDIA and does not require an integrated-GPU device. The build defaults to the
standard CMake `Release` flags when no build type is selected; no fast-math or
architecture-specific flags are used.

The separate Gazebo GUI retains MinimalScene's default **8× MSAA**. Do not
disable it as a performance optimization: Ogre2 skips its explicit resolve at
FSAA levels up to 1, allowing Qt/KWin to present partial scene renders and
causing terrain/grid flicker. Sensor-camera anti-aliasing is configured
independently in the URDF and is unchanged.

The ZED depth image and point-cloud inputs are **ROS-demand-driven**. When
`zed2/depth/depth_registered` and `zed2/point_cloud/cloud_registered` have no
ROS consumers, their expensive raw Gazebo subscriptions are removed and the
depth renderer idles. Camera-info and the fogged output bridges stay connected;
subscribing to either ROS output reactivates only its required raw input, and
removing the last consumer idles it again. Configured sensor rates, fog rate
gates, formats, and processing are unchanged. This opt-in is intended for ROS
consumers: a configuration that needs direct GZ-only demand should clear
`<demand_driven>` in the two depth `<stream>` blocks to restore permanent raw
subscriptions.

## Fog generator

Each forest world includes a `model://Fog Generator` next to the robot spawn
(`models/Fog Generator/model.sdf`). A compact source just above the flames
feeds **six overlapping ellipsoid stages**. Their shared analytical trajectory
starts with a buoyant vertical column, entrains the ambient `+Y` wind, and
bends downwind while expanding in cross-wind, vertical, and axial directions.
Traveling 3-D meander and procedural fBm-perturbed billowing sprites
(`materials/textures/smoke_puff.png`) make the plume turbulent rather than a
horizontal sheet. Life-cycle color/opacity gradients (`smoke_colors.png`,
`smoke_mid_colors.png`, and `smoke_drift_colors.png`, generated by
`tools/generate_fire_textures.py`) fade puffs in and out.

`fog_link/emitter` is the first emitter and the public launch/runtime control
interface. `fog_stage_2` through `fog_stage_6` are internal visual segments;
`FogLidarEffect` mirrors primary on/off and preset changes to them. Stock Ogre
particles travel in straight lines at constant velocity, so the plugin places
each short segment on the shared curve and aims it along the next chord. An
unsteered `anchor_link` is the first link only to keep Gazebo's static model
frame fixed while those stages move; it has no emitter and does not change the
public interface. The lidar/depth volume uses the same centerline, gust,
buoyancy, radii, and waves, with 20 local tangent-frame cross-sections rather
than one horizontal plane.

Primary emitter parameters (all in `model.sdf`):

| parameter | value | effect |
|---|---|---|
| `<size>` | `1.2 1.2 0.6` | compact 3-D source ellipsoid (width × height × depth) |
| `<rate>` | `240` | primary smoke puffs/s; secondary authored rates are `360, 320, 280, 220, 160` |
| `<particle_size>` | `0.65 0.65 0.65` | initial primary puff size in m; later stages use larger puffs |
| `<scale_rate>` | `0.12` | primary puff growth per second |
| `<lifetime>` | `1.2` | primary segment lifetime (s); the total plume age window is separate |
| `<min/max_velocity>` | `0.90` / `1.25` | authored fallback; the plugin updates every segment from its chord |

Plugin parameters that shape the plume (`<plugin>` block in `model.sdf`):
`ambient_wind` (default `0.0 2.5 0.0` m/s, blowing `+Y` toward the robot
spawn at `(0, 20)` / `(0, 40)`), `buoyancy_speed` / `buoyancy_residual` /
`buoyancy_tau` (`1.0`, `0.08`, `1.8 s`), `wind_coupling_tau` /
`initial_wind_frac` (`2.0 s` / `0.10`), `wind_slew_tau` (`1.5 s`), and
`plume_lifetime` (`10.5 s` total physical age window). `plume_spread` /
`vertical_spread_ratio` / `turbulent_diffusion` (`0.14`, `0.45`, `0.22`)
control radial growth, `axial_diffusion` (`0.12`) overlaps puffs along the
local tangent, and `meander_amplitude` / `meander_period` (`0.18`, `0.20 s`)
control shared lateral/vertical/axial waves. `sigma_scale` (`0.35`),
`core_fraction` (`0.45`), and `turbulence` / `noise_scale` (`0.8` / `3.0 m`)
control the analytical sensor density and patchiness. The old horizontal-sheet
real-bag percentages are not claimed for this new geometry; revalidate density
against the intended bag before using quantitative return statistics.

The `gz-sim-particle-emitter-system` plugin exposes the primary emitter command
topic. `FogLidarEffect` mirrors state and presets to the secondary stages and
fire source. Routine secondary updates carry pose, velocity, size, and enable
state but omit `particle_size`, because changing that field marks the Ogre
emitter dirty and recreates its particle system.

Smoke starts disabled by default. Enable it at launch with:

```bash
ros2 launch rugged_sim gazebo.launch.py fog_enabled:=true
```

With the supplied Docker Compose file, use `FOG_ENABLED=true docker compose up`.

Activate / deactivate the fog at runtime:

```bash
gz topic -t /model/fog_generator/link/fog_link/particle_emitter/emitter/cmd \
  -m gz.msgs.ParticleEmitter -p 'emitting: {data: true}'
```

(`{data: false}` stops the source; the existing tail detaches and fades over the plume/segment lifetimes.)

Launch the simulation with the fog in another position (all three
arguments are required; units are world coordinates, `z` should match the
terrain height at that spot):

```bash
ros2 launch rugged_sim gazebo.launch.py fog_x:=20 fog_y:=20 fog_z:=5.2
```

Move the fog while the simulation is running (note: this is a gz
*service*, not a topic, so it does not show in `gz topic -l`; replace
`forest_ground-50-easy` with the internal name of your world):

```bash
gz service -s /world/forest_ground-50-easy/set_pose \
  --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 300 \
  --req 'name: "fog_generator", position: {x: 20, y: 20, z: 4.3}, orientation: {w: 1.0}'
```

The default position is defined by the `<include><pose>` of the Fog
Generator in each `.world` file; without `fog_x/fog_y/fog_z` the fog
stays there.

Two more launch arguments retune the fog itself (empty by default, which
keeps the values from the model). Startup uses
`scripts/fog_emitter_command.py` with a persistent Gazebo transport node, so
discovery overlaps world/robot loading. The helper waits for the robot and
native emitters, and applies a requested position before publishing the preset:

- `fog_intensity` — primary emission rate in particles/s (model default: `65`);
  the plugin mirrors proportional rates to the secondary stages and the
  analytical density scales automatically
- `fog_size` — compact source width in meters (model default: `1.6`); the
  source ellipsoid and initial puff size scale with it, and the shared plume
  radii derive from that source. Plume length is controlled by wind speed and
  `plume_lifetime`, not by this argument

```bash
# Light smoke
ros2 launch rugged_sim gazebo.launch.py fog_intensity:=80 fog_size:=0.8
# Model default
ros2 launch rugged_sim gazebo.launch.py fog_intensity:=65 fog_size:=1.6
# Dense smoke
ros2 launch rugged_sim gazebo.launch.py fog_intensity:=480 fog_size:=2.0
```

### Fire source

The Fog Generator model also contains a **fire source** at the base of
the plume (`fire_link` in `model.sdf`): a small particle emitter whose
flames rise and fade through a fire color gradient
(`materials/textures/firecolors.png`, regenerated by
`tools/generate_fire_textures.py`) plus an orange point light
(`fire_light`) that flickers while burning. The fire is **tied to the
fog on/off state**: the same emitter command that turns the smoke on
lights the fire, and turning the smoke off extinguishes it (the
`FogLidarEffect` plugin mirrors the state to the fire emitter's cmd
topic and drives the light via `/world/<world>/light_config`). Flame
size/rate/lifetime are the `fire_emitter` parameters in `model.sdf`;
light brightness and flicker amount are the plugin's `fire_intensity`
and `fire_flicker` parameters.

### Wind

Wind bends the smoke plume smoothly: `FogLidarEffect` slews the effective
wind toward the commanded vector (`wind_slew_tau`, default `1.5 s`), adds
horizontal-only gust veering, and evaluates one shared 3-D trajectory for the
six visual stages and the analytical lidar/depth volume. The volume uses
20 centerline nodes with local tangent/normal frames, axial and radial
expansion, Gaussian-tapered edges, traveling lateral/vertical/axial waves,
and transient growth/detachment gating. Turning smoke on grows the active
age window downwind over `plume_lifetime`; turning it off advances the tail
instead of deleting the whole volume in one frame. Calm (zero wind vector)
produces a rising buoyant column; signed centerline meander is smoothly
suppressed as horizontal wind approaches zero so old puffs cannot reverse
below younger ones. Radial 3-D diffusion and density turbulence remain active.

At launch (applied ~15 s after start, all three required):

```bash
ros2 launch rugged_sim gazebo.launch.py wind_x:=3.0 wind_y:=1.0 wind_z:=0.0
```

At runtime (world-frame m/s; publish a zero vector for calm):

```bash
gz topic -t /model/fog_generator/wind -m gz.msgs.Vector3d \
  -p 'x: 3.0, y: 1.0, z: 0.0'
```

Native gz particles fly in straight lines at constant speed (there is no
native wind force). The six short, overlapping emitters approximate the
curved analytical path; a wind change affects newly emitted puffs after the
slew, while existing puffs retain their velocity. The visual transition thus
completes over the segment lifetimes, and the analytical front/tail over the
full plume age window. Strong wind stretches the plume far downwind — place
the fire upwind of what you want smoked. The shared meander makes the plume
wave around the mean wind direction, so returns near its edge are intermittent
like real turbulent smoke.

### Fog effect on the lidars

gz particle emitters are render-only, so lidar beams cannot see the smoke
directly. A `FogLidarEffect` system plugin (inside `models/Fog
Generator/model.sdf`) applies a Beer-Lambert interaction model to the
lidar streams and republishes them on `/fogged/*` topics (pass-through
while the emitter is off, so the topics stay alive):

- **Livox HAP** (vl400): both products are fogged, each exactly once:
  - the depth image (LaserScan): `/livox_hap` -> `/fogged/livox_hap`,
    consumed by the livox plugin via its `gpu_topic`, so the plugin's
    ROS output `/livox/lidar/pointcloud2` carries the effect;
  - the sensor's raw cloud: `/livox_hap/points` ->
    `/fogged/livox_hap/points` (bridged to ROS `livox_hap_points`) -
    this cloud is published by the gpu_lidar itself, NOT by the plugin,
    so without its own stream it would see through the smoke.
  Range/return statistics must be revalidated for the new 3-D plume.
  Caveat: the livox plugin's own `min_range:=2.2`
  (urdf/livox_hap.xacro) makes its sampler drop returns closer than
  2.2 m, so `/livox/lidar/pointcloud2` thins out when fully engulfed;
  `livox_hap_points` is not clipped. Lower `min_range` in the xacro if
  you want close-range smoke returns on the plugin output too (tradeoff:
  datasheet minimum range of the real long-range HAP).
- **Hesai QT128** (bunker): `/hesai/points/points` ->
  `/fogged/hesai/points` (bridged to ROS `/hesai/points`).
- **ZED2i depth camera** (bunker + vl400): both depth products are
  fog-processed, with pinhole direction recovery for missed pixels and
  multi-threaded processing (`<threads>` plugin param, default 12):
  - point cloud: `/zed2/depth/image/points` ->
    `/fogged/zed2/depth/points` (bridged to ROS
    `zed2/point_cloud/cloud_registered`). Rate-limited to
    `<rate>10</rate>` (10 processed frames per second of input stamps;
    skipped frames are dropped - RViz keeps showing the last fogged
    cloud). Each 1280x720 frame is ~921k rays; benchmark the local-frame
    plume math on the target machine before raising the rate. Every stream
    has a worker thread with latest-frame-wins
    dropping, so expensive frames are dropped instead of building an
    ever-growing subscription backlog; the rate limit also bounds CPU
    use. The raw cloud is configured at 15 Hz while consumed and idles with
    no ROS consumer, as described above;
  - depth image: `/zed2/depth/image` -> `/fogged/zed2/depth/image`
    (bridged to ROS `zed2/depth/depth_registered`), so the depth image
    also reacts to smoke instead of seeing through it. The image stays
    organized (1280x720 32FC1): fog returns become close-range pixels,
    extinguished beams become `+inf` (the native no-return encoding).
    Pixel values are distances along the optical axis, not radial
    ranges; the plugin converts internally (verified against the
    pointcloud: depth/x = 1.0000 at all pixels). The stream is
    **rate-limited** (`<rate>3</rate>` in the stream block = 3 processed
    frames per second of input stamps; skipped frames are dropped -
    RViz and the bridge keep showing the last fogged image) to bound
    the CPU cost of the ~921k rays per frame - raise it if your machine
    has headroom, or delete the image `<stream>` block (and restore the
    direct bridge in `config/bridge.yaml`) to disable image fogging.
- **Ouster OS1-128**: `/ouster/points/points` -> `/fogged/ouster/points`
  (stream ready; enable the sensor in `urdf/sentry.xacro` and the bridge
  block in `config/bridge.yaml` to use it).

The earlier horizontal-sheet calibration against the real Hesai QT128
smoke-cannon bag (`2026_11_25_smoke_cannon_test`) is **not** a valid quantitative
calibration for the new compact source and rising 3-D plume. Use that bag to
retune `sigma_scale` and verify return ranges/rates for the intended robot and
sensor placement; the current `0.35` value is a starting point, not a claimed
percentage match. Fog returns keep each point's original intensity by default
so they blend with the native cloud in intensity-colored views.

**The fog volume and density derive from the primary particle emitter**
(`rate`, `size`, `particle_size`, `lifetime` — read from the model SDF at
startup and updated live from its command topic), so `fog_intensity` /
`fog_size` retune both the visual stages and the analytical effect. The
analytical centerline and radii are shared with the visual sampler, although
native straight-line particles only approximate that curve. Density is graded
(full in an inner core, smoothstep ramp to zero at the local ellipsoid
boundary), so driving into the smoke thickens gradually instead of hitting a
hard wall.

The density field is **turbulent and wind-advected**: a tileable 3D value-noise
field multiplies the local density (dense billows and thin gaps), and the noise
pattern drifts with configurable wind plus slow density "breathing". The plume
uses local tangent-frame ellipsoidal cross-sections, not a rectangular wall or
a single horizontal sheet. (A separate RNG bug - a function-local `static
thread_local` `std::mt19937` whose dynamic initializer did not run on threads
created after dlopen - used to pin scattering rays to the volume entry point;
RNGs are now constructed locally inside each thread.)

Placement still controls which part of a sensor intersects the plume: a
sensor inside the dense core sees close-range scatter, a sensor to one side
sees the facing sector, and a distant sensor looking into the plume sees
returns from the volume ahead. The exact ranges and valid-return percentages
depend on the new plume tuning and must be measured rather than inferred from
the old horizontal-sheet bag results.

Tuning knobs (plugin block in `models/Fog Generator/model.sdf`):
`sigma_scale` (density multiplier, default `0.35`), `core_fraction` (full-density
core fraction before the soft-edge ramp, default `0.45`), `volume_scale`
(source-radius multiplier, default `1.0`), `box_offset` (source offset from the
generator model), `turbulence` (patchy-density strength, default `0.8`; 0 =
uniform), `noise_scale` (billow feature size, default `3.0 m`), `wind`
(noise-advection velocity, default `0.0 0.6 0`), `backscatter_intensity`
(default `-1` = keep original intensity; >= 0 overrides), and
`min_transmission` (drop threshold for attenuated surface returns). Plume
shape controls include `ambient_wind`, `buoyancy_speed`, `buoyancy_residual`,
`buoyancy_tau`, `wind_coupling_tau`, `initial_wind_frac`, `plume_lifetime`,
`plume_spread`, `vertical_spread_ratio`, `turbulent_diffusion`,
`axial_diffusion`, `meander_amplitude`, and `meander_period`.

## ROS topics

Bridged from Gazebo (`config/bridge.yaml`):

| ROS topic | Type | Source |
|---|---|---|
| `/cmd_vel` | geometry_msgs/Twist | ROS -> tracked-vehicle controller |
| `/odom` | nav_msgs/Odometry | slip-free kinematic odometry |
| `/odom_tracked` | nav_msgs/Odometry | ground-truth odometry (incl. track slip) |
| `/joint_states` | sensor_msgs/JointState | all robot joints |
| `/imu/data` | sensor_msgs/Imu | IMU (sentry box on the vl400, IMU pad on the bunker) |
| `/fix` | sensor_msgs/NavSatFix | GPS (both robots) |
| `/mag` | sensor_msgs/MagneticField | magnetometer |
| `/clock` | rosgraph_msgs/Clock | sim time (use_sim_time) |
| `/velodyne_points` | sensor_msgs/PointCloud2 | VLP-16 cloud |
| `/livox_hap_points` | sensor_msgs/PointCloud2 | raw gz ray cloud of the Livox HAP |
| `/livox/lidar/pointcloud2` | sensor_msgs/PointCloud2 | Livox-pattern cloud (published by the lidar plugin directly, no bridge) |
| `/hesai/points` | sensor_msgs/PointCloud2 | Hesai QT128 cloud (bunker only, `urdf/hesai_qt128.xacro`) |

ZED2i stereo camera (`urdf/zed2i_camera.xacro`, mounted on both robots):

| ROS topic | Type |
|---|---|
| `/zed2/left_raw/image_raw_color` | sensor_msgs/Image |
| `/zed2/left_raw/camera_info` | sensor_msgs/CameraInfo |
| `/zed2/right_raw/image_raw_color` | sensor_msgs/Image |
| `/zed2/right_raw/camera_info` | sensor_msgs/CameraInfo |
| `/zed2/right/image_rect_color` | sensor_msgs/Image |
| `/zed2/right/camera_info` | sensor_msgs/CameraInfo |
| `/zed2/depth/depth_registered` | sensor_msgs/Image (32FC1) |
| `/zed2/depth/camera_info` | sensor_msgs/CameraInfo |
| `/zed2/point_cloud/cloud_registered` | sensor_msgs/PointCloud2 |
| `/zed2/imu` | sensor_msgs/Imu |

Drive the robot (skid-steer):

```bash
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.5}}"   # forward
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{angular: {z: 0.5}}"  # turn
```
or `ros2 run teleop_twist_keyboard teleop_twist_keyboard`.

Helper node: `magnetometer_for_simulation.py` publishes the compass
heading (deg) on `heading`.

## Sensor frames (TF, from robot_state_publisher)

- Livox HAP: `livox_hap_link`
- Hesai QT128 (bunker): `hesai_lidar` (mount `base_link_to_hesai_lidar_joint`,
  `xyz 0.112963 0 0.388981`, `rpy 0.0008 0.000004 1.569201`)
- ZED2i (both robots): `zed2_camera_center`, `zed2_left_camera_optical_frame`,
  `zed2_right_camera_optical_frame`, `zed2_left_camera_depth_frame`,
  `zed2_imu_link` (ZED IMU), `zed2_mag_link`, `zed2_baro_link`.
  The mount joint `zed2_camera_center_joint` puts the camera at
  `xyz 0.48 0.25 0.415` on the vl400 and at `xyz 0.178955 0 0.133373` on
  the bunker (the OAK-D pad).
- IMU: `imu` (both robots); ZED IMU: `zed2_imu_link`
- GPS: `gps_link` (vl400) / `gps` (bunker)

## Notes

- Physics: DART engine, 250 Hz (`<max_step_size>0.004</max_step_size>`,
  `<real_time_update_rate>250</real_time_update_rate>`).
- The tread plates are animated by the custom `vl400-track-visual-system`
  gz-sim plugin; the Livox HAP scan pattern is generated by the custom
  `livox_laser_simulation` plugin (`src/`, `scan_patterns/HAP.csv`).
- The Hesai QT128 (`urdf/hesai_qt128.xacro`, housing mesh and mount frame
  taken from `hesai_description`, the QT128 uses the same drum chassis) is
  a native gz-sim `gpu_lidar`: 128 channels over +-52.6 deg (105.2 deg
  vertical FOV), 10 Hz, 8 mm gaussian range noise, 0.70 kg. The link *is*
  the scanning frame of the real sensor, i.e. 50.4 mm above the bottom of
  the housing and yawed +90 deg (in the Hesai body frame X points to the
  left), so the visual mesh is drawn offset by -50.4 mm and -90 deg.
  Every setting (topic, `hz`, `samples`, `lasers`, vertical FOV, range,
  noise, mass, housing size) is a single `xacro:property` at the top of
  `urdf/hesai_qt128.xacro`; `urdf/bunker_sensors.xacro` only gives the
  mount pose.
  Note on resolution: the datasheet grid is 0.4 deg per column for channels
  65-128 and 0.8 deg for channels 1-64. gz-sim samples a uniform grid, so
  the default `samples` = 450 (0.8 deg, 57 600 points per revolution)
  matches the coarse half; set it to 900 for the exact 0.4 deg grid
  (115 200 points, 4x heavier for the offscreen renderer).
  gz publishes the cloud on `<topic>/points` (PointCloudPacked) and a
  matching `gz.msgs.LaserScan` on `<topic>`; the bridge maps only the
  cloud, to the ROS topic `hesai/points`.
- The track belt uses anisotropic friction (low lateral `mu1`, high
  longitudinal `mu2`) so the robot skid-steers like a real tracked
  vehicle; `/odom_tracked` reports the resulting slip.
- The ZED2i depth camera publishes depth + point cloud (no color image);
  the left color image is `/zed2/left_raw/image_raw_color`.
- The ZED2i is a xacro macro (`<xacro:zed2i_camera parent="...">` +
  `<origin>`), so both robots share the same four camera sensors and IMU;
  only the mount pose differs.
- A `navsat` sensor is driven by the `gz-sim-navsat-system` plugin, not by
  the Sensors system. Every model that carries a GPS must load it (both
  `sentry.xacro` and `bunker_sensors.xacro` do); without it `/fix` simply
  stays empty.
