using System;
using System.Collections;
using System.IO;
using UnityEngine;
using UnityEngine.Rendering;
using RuggedSim.Fog;
using RuggedSim.Physics;
using RuggedSim.ROS;
using RuggedSim.Sensors;
using RuggedSim.Visuals;
using RuggedSim.World;

namespace RuggedSim.Core
{
    /// <summary>
    /// Orchestrates startup in MainSimulation.unity: loads the configured SDF world
    /// manifest, spawns the requested robot prefab (Bunker or VL400) grounded safely
    /// on the terrain MeshCollider, wires ROS 2 transport &amp; fog references, and
    /// points the spectator camera at the robot.
    /// </summary>
    public class RuggedSimBootstrap : MonoBehaviour
    {
        [Header("Scene Managers")]
        public RuggedSimConfig config;
        public SimClockManager clockManager;
        public Ros2ForUnityTransport transport;
        public WorldSceneLoader worldLoader;
        public ForestDetailPopulator forestDetailPopulator;
        public FogPlumeModel fogPlume;
        public SpectatorCameraController spectatorCamera;

        public GameObject SpawnedRobot { get; private set; }

        private string _screenshotRobotPath;
        private string _screenshotFirePath;
        private int _vsyncCount = 0;
        private int _targetFps = 72;
        private bool _perfLogEnabled;
        private bool _enableZedDepthCloud;
        private bool _enableZedAllRgb;

        private readonly float[] _frameMsRing = new float[256];
        private readonly float[] _frameMsSortBuf = new float[256];
        private int _frameMsIdx;
        private int _frameMsCount;
        private double _perfNextLogTime = 6.0;
        private double _perfLastWallTime;
        private double _perfLastSimTime;
        private int _perfLastGc0;

        private void Awake()
        {
            ParseRuntimeArgs();
            Application.runInBackground = true;
            QualitySettings.maxQueuedFrames = 1;
            QualitySettings.vSyncCount = _vsyncCount;
            Application.targetFrameRate = (_vsyncCount == 0 && _targetFps > 0) ? _targetFps : -1;
            _perfLastWallTime = Time.realtimeSinceStartupAsDouble;
            _perfLastGc0 = GC.CollectionCount(0);
        }

        private void ParseRuntimeArgs()
        {
            string[] args = Environment.GetCommandLineArgs();
            for (int i = 0; i < args.Length; i++)
            {
                if (args[i] == "--perf-log") _perfLogEnabled = true;
                else if (args[i] == "--zed-depth-cloud") _enableZedDepthCloud = true;
                else if (args[i] == "--zed-all-rgb") _enableZedAllRgb = true;
                else if (i < args.Length - 1)
                {
                    if (args[i] == "--vsync" && int.TryParse(args[i + 1], out int vs))
                        _vsyncCount = Mathf.Clamp(vs, 0, 2);
                    else if (args[i] == "--target-fps" && int.TryParse(args[i + 1], out int fps))
                        _targetFps = fps;
                }
            }
        }

        private void Update()
        {
            if (!_perfLogEnabled)
                return;

            float dtMs = Time.unscaledDeltaTime * 1000f;
            _frameMsRing[_frameMsIdx] = dtMs;
            _frameMsIdx = (_frameMsIdx + 1) & 255;
            if (_frameMsCount < 256) _frameMsCount++;

            double nowWall = Time.realtimeSinceStartupAsDouble;
            if (nowWall < _perfNextLogTime || _frameMsCount < 16)
                return;

            double simNow = clockManager != null ? clockManager.SimTimeSeconds : Time.timeAsDouble;
            double wallDt = Math.Max(1e-4, nowWall - _perfLastWallTime);
            double simDt = Math.Max(0.0, simNow - _perfLastSimTime);
            double rtf = simDt / wallDt;

            int gc0Now = GC.CollectionCount(0);
            int gc0Delta = gc0Now - _perfLastGc0;

            float sum = 0f;
            for (int i = 0; i < _frameMsCount; i++)
            {
                float v = _frameMsRing[i];
                _frameMsSortBuf[i] = v;
                sum += v;
            }
            Array.Sort(_frameMsSortBuf, 0, _frameMsCount);
            float avgMs = sum / _frameMsCount;
            float avgFps = avgMs > 1e-4f ? 1000f / avgMs : 0f;
            int p95Idx = Math.Min(_frameMsCount - 1, (int)(_frameMsCount * 0.95f));
            float p95Ms = _frameMsSortBuf[p95Idx];

            Debug.Log($"[RuggedSimPerf] api={SystemInfo.graphicsDeviceType} fps={avgFps:F1} avgMs={avgMs:F2} p95Ms={p95Ms:F2} rtf={rtf:F3} gc0={gc0Delta}");

            _perfLastWallTime = nowWall;
            _perfLastSimTime = simNow;
            _perfLastGc0 = gc0Now;
            _perfNextLogTime = nowWall + 10.0;
        }

        private void Start()
        {
            if (config == null) config = FindFirstObjectByType<RuggedSimConfig>();
            if (clockManager == null) clockManager = FindFirstObjectByType<SimClockManager>();
            if (transport == null) transport = FindFirstObjectByType<Ros2ForUnityTransport>();
            if (worldLoader == null) worldLoader = FindFirstObjectByType<WorldSceneLoader>();
            if (forestDetailPopulator == null) forestDetailPopulator = FindFirstObjectByType<ForestDetailPopulator>();
            if (fogPlume == null) fogPlume = FindFirstObjectByType<FogPlumeModel>();
            if (spectatorCamera == null) spectatorCamera = FindFirstObjectByType<SpectatorCameraController>();

            ParseScreenshotArgs();

            if (clockManager != null && transport != null)
            {
                if (_enableZedDepthCloud) transport.publishZedDepthCloud = true;
                if (_enableZedAllRgb)
                {
                    transport.publishZedRightRect = true;
                    transport.publishZedLeftRaw = true;
                }
                clockManager.transportBehaviour = transport;
                clockManager.SetTransport(transport);
            }

            if (worldLoader != null)
            {
                worldLoader.AutoLoadOnStart = false;
                worldLoader.config = config;
                worldLoader.fogPlume = fogPlume;
                string worldName = config != null ? config.NormalizeWorldName(config.worldName) : "forest_ground-50-medium";
                worldLoader.LoadWorld(worldName);

                if (forestDetailPopulator != null)
                {
                    Vector3 spawnRos = config != null ? config.ResolveSpawnPositionRos() : new Vector3(0f, 20f, 3.5f);
                    forestDetailPopulator.Populate(worldLoader.LoadedManifest, spawnRos);
                }
            }

            SpawnRobot();

            if (fogPlume != null)
            {
                fogPlume.GroundFireBaseToTerrain();
            }

            if (!string.IsNullOrEmpty(_screenshotRobotPath) || !string.IsNullOrEmpty(_screenshotFirePath))
            {
                StartCoroutine(CaptureScreenshotsRoutine());
            }
        }

        private void ParseScreenshotArgs()
        {
            string[] args = Environment.GetCommandLineArgs();
            for (int i = 0; i < args.Length - 1; i++)
            {
                if (args[i] == "--screenshot") _screenshotRobotPath = args[i + 1];
                else if (args[i] == "--screenshot-fire") _screenshotFirePath = args[i + 1];
            }
        }

        private IEnumerator CaptureScreenshotsRoutine()
        {
            yield return new WaitForSecondsRealtime(5.5f);
            if (SystemInfo.graphicsDeviceType == GraphicsDeviceType.Null)
                yield break;

            Camera cam = spectatorCamera != null ? spectatorCamera.GetComponent<Camera>() : Camera.main;
            if (cam == null)
                yield break;

            if (!string.IsNullOrEmpty(_screenshotRobotPath))
            {
                if (spectatorCamera != null)
                {
                    bool isVl400 = SpawnedRobot != null && SpawnedRobot.name == "VL400";
                    spectatorCamera.yawDeg = isVl400 ? 50f : 55f;
                    spectatorCamera.pitchDeg = isVl400 ? 14f : 16f;
                    spectatorCamera.distance = isVl400 ? 5.2f : 4.6f;
                    spectatorCamera.SnapToTarget();
                }
                yield return new WaitForEndOfFrame();
                forestDetailPopulator?.RenderGrassNow();
                CaptureCameraToPng(cam, _screenshotRobotPath, 1920, 1080);
            }

            if (!string.IsNullOrEmpty(_screenshotFirePath) && fogPlume != null)
            {
                Vector3 firePos = fogPlume.wildfireBaseRoot != null
                    ? fogPlume.wildfireBaseRoot.position
                    : fogPlume.transform.position;
                bool prevFollow = spectatorCamera != null && spectatorCamera.followMode;
                if (spectatorCamera != null) spectatorCamera.followMode = false;

                // Place camera along the unobstructed fire -> robot corridor at 8.5 m distance
                Vector3 toRobot = SpawnedRobot != null ? (SpawnedRobot.transform.position - firePos) : new Vector3(-1f, 0f, 0f);
                toRobot.y = 0f;
                if (toRobot.sqrMagnitude < 1e-4f) toRobot = Vector3.left;
                toRobot.Normalize();
                Vector3 side = Vector3.Cross(Vector3.up, toRobot).normalized;
                Vector3 camPos = firePos + toRobot * 8.5f + side * 2.2f + Vector3.up * 2.4f;
                RaycastHit[] hits = UnityEngine.Physics.RaycastAll(
                    new Vector3(camPos.x, camPos.y + 20f, camPos.z), Vector3.down, 60f, ~0, QueryTriggerInteraction.Ignore);
                float groundY = float.NegativeInfinity;
                for (int i = 0; i < hits.Length; i++)
                {
                    if (hits[i].collider is MeshCollider && hits[i].point.y > groundY)
                        groundY = hits[i].point.y;
                }
                if (groundY > float.NegativeInfinity)
                {
                    camPos.y = Mathf.Max(camPos.y, groundY + 1.9f);
                }
                cam.transform.position = camPos;
                cam.transform.LookAt(firePos + toRobot * 1.5f + Vector3.up * 1.6f);
                yield return new WaitForEndOfFrame();
                forestDetailPopulator?.RenderGrassNow();
                CaptureCameraToPng(cam, _screenshotFirePath, 1920, 1080);

                if (spectatorCamera != null) spectatorCamera.followMode = prevFollow;
            }
        }

        private static void CaptureCameraToPng(Camera cam, string outPath, int width, int height)
        {
            string dir = Path.GetDirectoryName(outPath);
            if (!string.IsNullOrEmpty(dir)) Directory.CreateDirectory(dir);

            var rt = new RenderTexture(width, height, 24, RenderTextureFormat.ARGB32);
            var prevTarget = cam.targetTexture;
            var prevActive = RenderTexture.active;
            cam.targetTexture = rt;
            cam.Render();
            RenderTexture.active = rt;
            var tex = new Texture2D(width, height, TextureFormat.RGB24, false);
            tex.ReadPixels(new Rect(0, 0, width, height), 0, 0);
            tex.Apply();
            File.WriteAllBytes(outPath, tex.EncodeToPNG());
            cam.targetTexture = prevTarget;
            RenderTexture.active = prevActive;
            Destroy(tex);
            rt.Release();
            Destroy(rt);
            Debug.Log($"[RuggedSimBootstrap] Saved screenshot: {outPath} ({width}x{height})");
        }

        private void SpawnRobot()
        {
            string robotKey = (config != null && config.robotName == "vl400") ? "VL400" : "Bunker";
            GameObject prefab = Resources.Load<GameObject>("RuggedSim/Robots/" + robotKey);
            if (prefab == null)
            {
                Debug.LogError($"[RuggedSimBootstrap] Missing robot prefab at Resources/RuggedSim/Robots/{robotKey}. Run RuggedSim/Build All Prefabs & Main Scene.");
                return;
            }

            Vector3 spawnRos = config != null ? config.ResolveSpawnPositionRos() : new Vector3(0f, 20f, 3.5f);
            float yawRad = config != null ? config.spawnYawRad : -1.57f;
            Vector3 spawnUnity = RosCoordinateConversion.RosToUnityPosition(spawnRos);
            Quaternion rotUnity = RosCoordinateConversion.RosRpyToUnityRotation(0f, 0f, yawRad);

            // Ground-safety 5-point footprint raycast filtered strictly to terrain
            // MeshColliders so tree canopies (Capsule/SphereColliders) never elevate
            // the spawn point, and uphill slopes under the corners never cause
            // initial depenetration launches.
            UnityEngine.Physics.SyncTransforms();
            float clearance = robotKey == "VL400" ? 1.70f : 0.33f;
            float halfLength = robotKey == "VL400" ? 1.8f : 0.4f;
            float halfWidth = robotKey == "VL400" ? 1.0f : 0.3f;
            Vector3[] sampleOffsets =
            {
                Vector3.zero,
                rotUnity * new Vector3( halfWidth, 0f,  halfLength),
                rotUnity * new Vector3(-halfWidth, 0f,  halfLength),
                rotUnity * new Vector3( halfWidth, 0f, -halfLength),
                rotUnity * new Vector3(-halfWidth, 0f, -halfLength),
            };
            bool foundTerrain = false;
            float maxTerrainY = float.NegativeInfinity;
            for (int s = 0; s < sampleOffsets.Length; s++)
            {
                Vector3 pt = spawnUnity + sampleOffsets[s];
                Vector3 rayOrigin = new Vector3(pt.x, spawnUnity.y + 25f, pt.z);
                RaycastHit[] hits = UnityEngine.Physics.RaycastAll(rayOrigin, Vector3.down, 80f, ~0, QueryTriggerInteraction.Ignore);
                for (int i = 0; i < hits.Length; i++)
                {
                    if (hits[i].collider is MeshCollider && hits[i].point.y > maxTerrainY)
                    {
                        maxTerrainY = hits[i].point.y;
                        foundTerrain = true;
                    }
                }
            }
            if (foundTerrain)
            {
                float initialY = spawnUnity.y;
                spawnUnity.y = Mathf.Max(spawnUnity.y, maxTerrainY + clearance);
                Debug.Log($"[RuggedSimBootstrap] Terrain MeshCollider footprint max y={maxTerrainY:F3} m (initial={initialY:F3} m); placing '{robotKey}' at y={spawnUnity.y:F3} m (clearance={clearance:F2} m).");
            }

            SpawnedRobot = Instantiate(prefab, spawnUnity, rotUnity);
            SpawnedRobot.name = robotKey;

            WireRobotComponents(SpawnedRobot);

            if (spectatorCamera != null)
            {
                spectatorCamera.target = SpawnedRobot.transform;
                spectatorCamera.SnapToTarget();
            }

            Debug.Log($"[RuggedSimBootstrap] Spawned '{robotKey}' at ROS {RosCoordinateConversion.UnityToRosPosition(spawnUnity)} (yaw={yawRad:F2} rad).");
        }

        private void WireRobotComponents(GameObject robot)
        {
            if (transport != null)
            {
                foreach (var drive in robot.GetComponentsInChildren<TrackedVehicleDrive>(true))
                {
                    drive.transportBehaviour = transport;
                    drive.SetTransport(transport);
                }
                foreach (var anim in robot.GetComponentsInChildren<TrackGrouserAnimator>(true))
                {
                    anim.transportBehaviour = transport;
                    anim.SetTransport(transport);
                }
                foreach (var imu in robot.GetComponentsInChildren<ImuSensor>(true))
                {
                    imu.transportBehaviour = transport;
                    imu.SetTransport(transport);
                }
                foreach (var mag in robot.GetComponentsInChildren<MagnetometerSensor>(true))
                {
                    mag.transportBehaviour = transport;
                    mag.SetTransport(transport);
                }
                foreach (var gps in robot.GetComponentsInChildren<NavSatSensor>(true))
                {
                    gps.transportBehaviour = transport;
                    gps.SetTransport(transport);
                }
                foreach (var lidar in robot.GetComponentsInChildren<GpuDepthLidarSensor>(true))
                {
                    lidar.transportBehaviour = transport;
                    lidar.SetTransport(transport);
                    lidar.SetFogPlume(fogPlume);
                }
                foreach (var zed in robot.GetComponentsInChildren<Zed2iCameraRig>(true))
                {
                    zed.transportBehaviour = transport;
                    zed.SetTransport(transport);
                    zed.SetFogPlume(fogPlume);
                }
            }

            if (worldLoader != null)
            {
                var navSat = robot.GetComponentInChildren<NavSatSensor>(true);
                var mag = robot.GetComponentInChildren<MagnetometerSensor>(true);
                worldLoader.ApplyEnvironmentToSensors(navSat, mag);
            }
        }
    }
}
