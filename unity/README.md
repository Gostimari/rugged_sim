# rugged_sim — Unity 6 LTS (URP) Project

This folder contains the Unity 6 LTS (`6000.0.32f1`, URP `17.0.3`) project for
the `unity` branch of `rugged_sim`. `COLCON_IGNORE` ensures `colcon build`
skips `unity/`, while Unity reuses the repository's `models/`, `meshes/`,
`scan_patterns/`, `urdf/`, and `msg/` assets.

For full Docker setup, ROS 2 launch commands, fog/wind runtime controls, and
topic/TF tables, see the root [README.md](../README.md).

## Key Implementation Details

- **Graphics & Performance** (`Editor/RuggedSimProjectSetup.cs`):
  - **Vulkan** preferred on Linux64 (`OpenGLCore` fallback) with `graphicsJobs = true` and `maxQueuedFrames = 1`.
  - ACES HDR tonemapping, Bloom, `SMAA Medium` on Main Camera, `Depth`-source SSAO (`Downsample = true`), and 2-cascade `2048 px` soft shadows (`65 m`).
  - Layer separation (`ProjectSettings/TagManager.asset`): Layer 2 (`Ignore Raycast` robot visuals), Layer 8 (`VisualDetail` 4×4 tiled high-res terrain + hero vegetation + frustum-culled GPU-instanced grass), Layer 9 (`VfxSmokeFire`), Layer 10 (`SensorCollider` terrain `MeshCollider` + simplified vegetation proxies).
- **Converted Assets** (`scripts/sync_unity_assets.py`, `scripts/generate_unity_hires_terrains.py`, `scripts/generate_unity_vfx_textures.py`):
  - All 9 seamless **4×4 tiled** high-res terrain heightfields (`203k–403k` tris) + decimated `MeshCollider` meshes (`mu = 2.0`).
  - High-res `LOD0` vegetation with lighter `LOD0_ShadowProxy` casters + `LOD1` + Layer 10 `SensorProxy`.
  - Robot meshes (`bunker.obj` split into 3 AgileX white/matte-black/dark-charcoal PBR submeshes + glossy black Hesai QT128 drum; `VL400` full grey `2.21 × 1.36 × 1.20 m` hull, hood, tubular, mulcher, Sentry, road wheels, and `belt_band.dae`).
  - Both LiDAR CSV patterns in `Assets/StreamingAssets/ScanPatterns/`.
- **Native ROS 2 Jazzy + CycloneDDS Transport** (`Scripts/ROS/Ros2ForUnityTransport.cs`):
  - Thread-safe main-thread `ConcurrentQueue` dispatch with lazily cached, reused message instances to minimize GC overhead.
  - Because `ros2-for-unity` (`feature/jazzy-support`) does not expose `Publisher.SubscriptionCount`, ZED2i streams are gated via flags on `Ros2ForUnityTransport`:
    - `publishZedRightRaw = true` (default `/zed2/right_raw/image_raw_color`, `1280×720 @ 15 Hz`)
    - `publishZedDepth = true` (default `/zed2/depth/depth_registered`, `1280×720 @ 15 Hz`)
    - `publishZedDepthCloud = false` (enable with `--zed-depth-cloud`)
    - `publishZedLeftRaw = false`, `publishZedRightRect = false` (enable with `--zed-all-rgb`)
- **GPU Sensors & Calibrated Intensity** (`Shaders/FogRayMarch.compute`, `Scripts/Sensors/`):
  - `GpuDepthLidarSensor.cs`: `384×384` depth cubemap + `56`-step fog ray-march + ported Gazebo `ComputeSurfaceIntensity` / `ComputeSmokeIntensity` (with `RaycastCommand.ScheduleBatch` fallback under `-nographics`).
  - `Zed2iCameraRig.cs`: Linearized `32FC1` depth + `24`-step fog ray-march, staggered off LiDAR capture frames.
- **Standalone Linux64 Player**:
  - Built at `unity/Builds/Linux/RuggedSim.x86_64` via `RuggedSim → Build Linux Standalone Player` (includes bundled `ros2-for-unity` native plugins & `metadata_ros2_for_unity.xml`).
  - **Note:** Unity 6 URP 17 requires a graphics context (do not pass `-nographics` to the standalone player; use a GPU display or `xvfb-run -a`).

## Quick Rebuild in Docker Batchmode

```bash
# BuildAll (prefabs, materials, MainSimulation.unity)
docker run --rm --user 1000:1000 -e HOME=/home/ubuntu \
  --entrypoint /opt/unity/Editors/6000.0.32f1/Editor/Unity \
  -v "$(pwd)":/home/ubuntu/ros2_ws/src/rugged_sim:rw \
  -v unity_unity_config:/home/ubuntu/.config/unity3d:rw \
  -v unity_unity_hub_config:/home/ubuntu/.config/unityhub:rw \
  -v unity_unity_local:/home/ubuntu/.local/share/unity3d:rw \
  -v unity_unity_keyrings:/opt/unity/data/keyrings:rw \
  -v unity_unity_cache:/home/ubuntu/.cache/unity3d:rw \
  -v unity_unity_cache:/home/ubuntu/.cache/Unity:rw \
  rugged-jazzy-unity:latest \
  -batchmode -nographics -quit \
  -projectPath /home/ubuntu/ros2_ws/src/rugged_sim/unity \
  -executeMethod RuggedSim.Editor.RuggedSimSceneBuilder.BuildAll \
  -logFile -

# Replace BuildAll with BuildLinuxPlayer to rebuild unity/Builds/Linux/RuggedSim.x86_64
```
