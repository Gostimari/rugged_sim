using System;
using System.IO;
using System.Runtime.InteropServices;
using Unity.Collections;
using UnityEngine;
using UnityEngine.Rendering;
using UnityEngine.Rendering.Universal;
using RuggedSim.Core;
using RuggedSim.Fog;
using RuggedSim.ROS;

namespace RuggedSim.Sensors
{
    /// <summary>
    /// GPU-accelerated LiDAR sensor supporting both Livox HAP (non-repetitive CSV,
    /// PointXYZRTLT 28-byte step matching livox_lidar_system.cpp) and Hesai QT128
    /// (128-ring non-uniform CSV, dual-return, 0.004 m quantization, 0.011 m noise).
    ///
    /// Uses a 6-face depth-cubemap capture + FogRayMarch.compute (CSSampleCubemapAndFogLidar)
    /// when running with a GPU so it runs smoothly on GPUs without RT cores (GTX 1650 Ti).
    /// Falls back automatically to multi-threaded PhysX RaycastCommand.ScheduleBatch under
    /// -nographics headless runs so automated tests still produce real PointCloud2 data.
    /// </summary>
    public class GpuDepthLidarSensor : MonoBehaviour
    {
        public enum LidarModel { HesaiQT128, LivoxHAP }

        [StructLayout(LayoutKind.Sequential)]
        public struct LidarPatternGpu
        {
            public Vector3 DirLocalUnity;
            public uint RingOrLine;
            public float OffsetTime;
            public float Pad;
        }

        [StructLayout(LayoutKind.Sequential)]
        public struct LidarRayGpuOutput
        {
            public float Range;
            public float Intensity;
            public uint HitType; // 0 = surface, 1 = fog, 2 = drop
            public float SecondRange;
            public uint HasSecondReturn;
            public float SecondIntensity;
            public uint Pad1;
            public uint Pad2;
        }

        [Header("Sensor Configuration")]
        public LidarModel model = LidarModel.HesaiQT128;
        public string rosTopic = "/hesai/points";
        public string rawRosTopic = "";
        public string frameId = "hesai_lidar";
        public float scanRateHz = 10.0f;
        public float minRange = 0.13f;
        public float maxRange = 61.0f;
        public float rangeNoiseStddev = 0.011f;
        public float rangeQuantization = 0.004f;
        public bool dualReturn = true;
        public int livoxSamplesPerFrame = 45300;
        public int livoxLineCount = 4;

        [Header("CSV Pattern (relative to repo scan_patterns/ or StreamingAssets)")]
        public string patternFileName = "hesai_qt128_rings.csv";

        public static int LastSensorRenderFrame = -1;

        [Header("GPU Pipeline")]
        public bool useGpuDepthCubemap = true;
        public ComputeShader fogComputeShader;
        public FogPlumeModel fogPlume;
        public LayerMask lidarLayers = ~0;
        public int depthCubemapResolution = 384;
        public Camera depthCaptureCamera;

        [Header("ROS Transport")]
        public MonoBehaviour transportBehaviour;

        private IRosTransport _transport;
        private LidarPatternRay[] _patternRays = Array.Empty<LidarPatternRay>();
        private int _livoxCursor;
        private double _lastScanTime = -1.0;
        private uint _frameCounter;
        private bool _readbackInFlight;

        private ComputeBuffer _patternBuffer;
        private ComputeBuffer _rayOutputBuffer;
        private RenderTexture[] _faceRTs; // +Z, -Z, +X, -X, +Y, -Y
        private int _activeRayCount;
        private bool _gpuCubemapReady;
        private System.Random _cpuRng = new System.Random(1337);

        private PointFieldDesc[] _qt128Fields;
        private PointFieldDesc[] _livoxFields;
        private byte[] _scratchData;
        private byte[] _exactPublishBuf;

        private static readonly Quaternion[] FaceRotations =
        {
            Quaternion.LookRotation(Vector3.forward, Vector3.up),  // +Z
            Quaternion.LookRotation(Vector3.back, Vector3.up),     // -Z
            Quaternion.LookRotation(Vector3.right, Vector3.up),    // +X
            Quaternion.LookRotation(Vector3.left, Vector3.up),     // -X
            Quaternion.LookRotation(Vector3.up, Vector3.back),     // +Y
            Quaternion.LookRotation(Vector3.down, Vector3.forward) // -Y
        };

        private static readonly string[] FaceUniformNames =
        {
            "_FacePosZ", "_FaceNegZ", "_FacePosX", "_FaceNegX", "_FacePosY", "_FaceNegY"
        };

        private void Awake()
        {
            _transport = transportBehaviour as IRosTransport;
            if (model == LidarModel.LivoxHAP)
            {
                if (string.IsNullOrEmpty(patternFileName)) patternFileName = "HAP.csv";
                if (rosTopic == "/hesai/points") rosTopic = "/livox/lidar/pointcloud2";
                if (frameId == "hesai_lidar") frameId = "livox_hap_link";
            }

            _qt128Fields = new[]
            {
                new PointFieldDesc("x", 0, PointFieldDesc.FLOAT32),
                new PointFieldDesc("y", 4, PointFieldDesc.FLOAT32),
                new PointFieldDesc("z", 8, PointFieldDesc.FLOAT32),
                new PointFieldDesc("intensity", 12, PointFieldDesc.FLOAT32),
                new PointFieldDesc("ring", 16, PointFieldDesc.UINT16),
                new PointFieldDesc("timestamp", 20, PointFieldDesc.FLOAT64),
            };

            // Matches src/livox_laser_simulation/livox_lidar_system.cpp lines 158-174 (28-byte step).
            _livoxFields = new[]
            {
                new PointFieldDesc("x", 0, PointFieldDesc.FLOAT32),
                new PointFieldDesc("y", 4, PointFieldDesc.FLOAT32),
                new PointFieldDesc("z", 8, PointFieldDesc.FLOAT32),
                new PointFieldDesc("intensity", 12, PointFieldDesc.FLOAT32),
                new PointFieldDesc("tag", 16, PointFieldDesc.UINT8),
                new PointFieldDesc("line", 17, PointFieldDesc.UINT8),
                new PointFieldDesc("timestamp", 20, PointFieldDesc.FLOAT64),
            };

            LoadPattern();
            InitGpuCubemapIfSupported();
        }

        public void SetTransport(IRosTransport transport) => _transport = transport;
        public void SetFogPlume(FogPlumeModel plume) => fogPlume = plume;

        private void LoadPattern()
        {
            string streamingPath = Path.Combine(Application.streamingAssetsPath, "ScanPatterns", patternFileName);
            string repoPath = Path.GetFullPath(Path.Combine(Application.dataPath, "..", "..", "scan_patterns", patternFileName));
            string chosen = File.Exists(streamingPath) ? streamingPath : repoPath;

            if (model == LidarModel.LivoxHAP)
            {
                _patternRays = LidarScanPattern.LoadLivoxHapCsv(chosen, livoxLineCount);
                _activeRayCount = Math.Min(livoxSamplesPerFrame, _patternRays.Length);
            }
            else
            {
                _patternRays = LidarScanPattern.LoadHesaiQt128RingsCsv(chosen, 1.0 / Math.Max(0.1, scanRateHz));
                _activeRayCount = _patternRays.Length;
            }

            if (_activeRayCount <= 0)
                return;

            if (SystemInfo.graphicsDeviceType != GraphicsDeviceType.Null && fogComputeShader != null)
            {
                var gpuPattern = new LidarPatternGpu[_patternRays.Length];
                for (int i = 0; i < _patternRays.Length; i++)
                {
                    gpuPattern[i] = new LidarPatternGpu
                    {
                        DirLocalUnity = RosCoordinateConversion.RosToUnityDirection(_patternRays[i].DirectionRos).normalized,
                        RingOrLine = _patternRays[i].RingOrLine,
                        OffsetTime = (float)_patternRays[i].OffsetTimeSec,
                        Pad = 0f,
                    };
                }

                _patternBuffer?.Release();
                _rayOutputBuffer?.Release();
                _patternBuffer = new ComputeBuffer(_patternRays.Length, Marshal.SizeOf<LidarPatternGpu>());
                _patternBuffer.SetData(gpuPattern);
                _rayOutputBuffer = new ComputeBuffer(_activeRayCount, Marshal.SizeOf<LidarRayGpuOutput>());
            }
        }

        private void InitGpuCubemapIfSupported()
        {
            if (!useGpuDepthCubemap || fogComputeShader == null || _patternBuffer == null ||
                SystemInfo.graphicsDeviceType == GraphicsDeviceType.Null)
            {
                _gpuCubemapReady = false;
                return;
            }

            if (depthCaptureCamera == null)
            {
                var camGo = new GameObject($"{name}_DepthCubemapCam");
                camGo.transform.SetParent(transform, false);
                depthCaptureCamera = camGo.AddComponent<Camera>();
            }

            depthCaptureCamera.enabled = false;
            depthCaptureCamera.fieldOfView = 90f;
            depthCaptureCamera.aspect = 1f;
            depthCaptureCamera.nearClipPlane = Mathf.Max(0.05f, minRange);
            depthCaptureCamera.farClipPlane = Mathf.Max(1f, maxRange);
            // Exclude Ignore Raycast (2), VisualDetail undergrowth (8), and VfxSmokeFire (9).
            depthCaptureCamera.cullingMask = lidarLayers.value & ~((1 << 2) | (1 << 8) | (1 << 9));
            depthCaptureCamera.clearFlags = CameraClearFlags.SolidColor;
            depthCaptureCamera.backgroundColor = Color.black;

            var camData = depthCaptureCamera.GetComponent<UniversalAdditionalCameraData>();
            if (camData == null)
                camData = depthCaptureCamera.gameObject.AddComponent<UniversalAdditionalCameraData>();
            camData.renderShadows = false;
            camData.renderPostProcessing = false;
            camData.antialiasing = AntialiasingMode.None;
            camData.requiresColorOption = CameraOverrideOption.Off;
            camData.requiresDepthOption = CameraOverrideOption.Off;

            _faceRTs = new RenderTexture[6];
            for (int f = 0; f < 6; f++)
            {
                var rt = new RenderTexture(depthCubemapResolution, depthCubemapResolution, 24, RenderTextureFormat.Depth)
                {
                    filterMode = FilterMode.Point,
                    wrapMode = TextureWrapMode.Clamp,
                };
                rt.Create();
                _faceRTs[f] = rt;
            }

            _gpuCubemapReady = true;
        }

        private void OnDestroy()
        {
            _patternBuffer?.Release();
            _rayOutputBuffer?.Release();
            if (_faceRTs != null)
            {
                for (int i = 0; i < _faceRTs.Length; i++)
                {
                    _faceRTs[i]?.Release();
                }
            }
        }

        private void Update()
        {
            if (_transport == null || _activeRayCount <= 0 || _readbackInFlight || scanRateHz <= 0f)
                return;

            double simTime = SimClockManager.Instance != null
                ? SimClockManager.Instance.SimTimeSeconds
                : Time.timeAsDouble;

            if (_lastScanTime >= 0.0 && (simTime - _lastScanTime) < (1.0 / scanRateHz) - 1e-6)
                return;

            _lastScanTime = simTime;
            CaptureAndDispatch(simTime);
        }

        private void CaptureAndDispatch(double simTime)
        {
            _frameCounter++;
            int startIdx = 0;
            if (model == LidarModel.LivoxHAP && _patternRays.Length > 0)
            {
                startIdx = _livoxCursor;
                _livoxCursor = (_livoxCursor + _activeRayCount) % _patternRays.Length;
            }

            RosTime stamp = SimClockManager.Instance != null
                ? SimClockManager.Instance.CurrentRosTime
                : RosTime.FromSeconds(simTime);

            if (_gpuCubemapReady && _faceRTs != null && depthCaptureCamera != null)
            {
                LastSensorRenderFrame = Time.frameCount;
                // Livox HAP only needs forward/left/right faces (+Z, +X, -X); Hesai needs all 6.
                // Layer 8 (VisualDetail) is excluded so depth cubemap captures only Layer 0 + Layer 10 (SensorCollider).
                int faceCount = model == LidarModel.LivoxHAP ? 4 : 6;
                for (int f = 0; f < 6; f++)
                {
                    if (f < faceCount || model != LidarModel.LivoxHAP)
                    {
                        if (model == LidarModel.LivoxHAP && f == 1) continue; // skip -Z rear face
                        depthCaptureCamera.transform.localRotation = FaceRotations[f];
                        depthCaptureCamera.targetTexture = _faceRTs[f];
                        depthCaptureCamera.Render();
                    }
                }
                depthCaptureCamera.targetTexture = null;

                int kernel = fogComputeShader.FindKernel("CSSampleCubemapAndFogLidar");
                for (int f = 0; f < 6; f++)
                {
                    fogComputeShader.SetTexture(kernel, FaceUniformNames[f], _faceRTs[f]);
                }

                fogComputeShader.SetBuffer(kernel, "_PatternBuffer", _patternBuffer);
                fogComputeShader.SetBuffer(kernel, "_RayOutputs", _rayOutputBuffer);
                fogComputeShader.SetInt("_RayCount", _activeRayCount);
                fogComputeShader.SetInt("_PatternStartIndex", startIdx);
                fogComputeShader.SetInt("_PatternTotalCount", _patternRays.Length);
                fogComputeShader.SetInt("_CubemapSize", depthCubemapResolution);
                fogComputeShader.SetInt("_IsReversedZ", SystemInfo.usesReversedZBuffer ? 1 : 0);
                fogComputeShader.SetFloat("_LidarNear", depthCaptureCamera.nearClipPlane);
                fogComputeShader.SetFloat("_LidarFar", depthCaptureCamera.farClipPlane);
                fogComputeShader.SetFloat("_LidarMinRange", minRange);
                fogComputeShader.SetFloat("_LidarMaxRange", maxRange);
                fogComputeShader.SetFloat("_RangeNoiseStddev", rangeNoiseStddev);
                fogComputeShader.SetFloat("_RangeQuantization", rangeQuantization);
                fogComputeShader.SetInt("_FrameSeed", unchecked((int)(_frameCounter * 747796405u)));
                fogComputeShader.SetMatrix("_SensorRotMatrix", Matrix4x4.Rotate(transform.rotation));
                fogComputeShader.SetVector("_SensorOriginRos", RosCoordinateConversion.UnityToRosPosition(transform.position));

                if (fogPlume != null && fogPlume.IsFogVolumeReady)
                {
                    fogPlume.BindComputeUniforms(fogComputeShader, kernel);
                }
                else
                {
                    fogComputeShader.SetInt("_FogActive", 0);
                    fogComputeShader.SetInt("_RealisticSmokeIntensity", 1);
                }

                int groups = (_activeRayCount + 63) / 64;
                fogComputeShader.Dispatch(kernel, groups, 1, 1);

                _readbackInFlight = true;
                int capturedStart = startIdx;
                double capturedTime = simTime;
                AsyncGPUReadback.Request(_rayOutputBuffer, req =>
                {
                    _readbackInFlight = false;
                    if (req.hasError || this == null)
                        return;
                    var outArr = req.GetData<LidarRayGpuOutput>();
                    PublishFromGpuOutput(outArr, capturedStart, stamp, capturedTime);
                });
            }
            else
            {
                CaptureAndPublishCpuBatch(startIdx, stamp, simTime);
            }
        }

        private void CaptureAndPublishCpuBatch(int startIdx, RosTime stamp, double simTime)
        {
            // Headless -nographics path: multi-threaded PhysX batch raycast.
            int stride = _activeRayCount > 16000 ? 4 : 1;
            int count = (_activeRayCount + stride - 1) / stride;
            var commands = new NativeArray<RaycastCommand>(count, Allocator.TempJob);
            var hits = new NativeArray<RaycastHit>(count, Allocator.TempJob);
            var qp = new QueryParameters(lidarLayers, false, QueryTriggerInteraction.Ignore, false);

            Vector3 originUnity = transform.position;
            Quaternion rotUnity = transform.rotation;

            for (int j = 0; j < count; j++)
            {
                int srcIdx = (startIdx + j * stride) % _patternRays.Length;
                Vector3 dirLocalUnity = RosCoordinateConversion.RosToUnityDirection(_patternRays[srcIdx].DirectionRos);
                commands[j] = new RaycastCommand(originUnity, rotUnity * dirLocalUnity, qp, maxRange);
            }

            var handle = RaycastCommand.ScheduleBatch(commands, hits, 64);
            handle.Complete();

            uint step = 28;
            int requiredLen = (int)(count * step);
            if (_scratchData == null || _scratchData.Length < requiredLen)
                _scratchData = new byte[requiredLen];
            byte[] data = _scratchData;
            uint written = 0;

            for (int j = 0; j < count; j++)
            {
                RaycastHit h = hits[j];
                if (h.colliderInstanceID == 0) continue;
                float r = h.distance;
                if (rangeNoiseStddev > 0f) r += NextGaussian() * rangeNoiseStddev;
                if (!float.IsFinite(r) || r < minRange || r > maxRange) continue;
                r = ApplyQuantization(r);

                LidarPatternRay ray = _patternRays[(startIdx + j * stride) % _patternRays.Length];
                Vector3 dirWorldUnity = rotUnity * RosCoordinateConversion.RosToUnityDirection(ray.DirectionRos).normalized;
                Vector3 dirWorldRos = RosCoordinateConversion.UnityToRosDirection(dirWorldUnity).normalized;
                float surfIntensity = ComputeSurfaceIntensityCpu(ray.DirectionRos.z, RosCoordinateConversion.UnityToRosPosition(originUnity), dirWorldRos, r);
                WritePoint(data, (int)(written * step), ray.DirectionRos * r, surfIntensity, ray.RingOrLine, simTime + ray.OffsetTimeSec);
                written++;
            }

            commands.Dispose();
            hits.Dispose();

            TrimAndPublish(data, written, step, stamp);
        }

        private float ComputeSurfaceIntensityCpu(float uz, Vector3 sensorPosRos, Vector3 dirWorldRos, float r)
        {
            float pz = uz * r;
            Vector3 w = sensorPosRos + dirWorldRos * r;
            float spatial =
                0.55f * Mathf.Sin(w.x * 0.73f + w.y * 0.41f) * Mathf.Cos(w.y * 0.67f - w.z * 0.53f) +
                0.45f * Mathf.Sin(w.x * 1.91f - w.z * 1.37f + 1.2f) * Mathf.Cos(w.y * 1.63f + w.x * 0.89f);
            float sinAbsEl = Mathf.Clamp01(Mathf.Abs(uz));
            float downEl = Mathf.Clamp01(-uz);
            float groundI = 22.0f + 38.0f * Mathf.Sqrt(downEl) + 14.0f * spatial;
            float logR = Mathf.Log(Mathf.Max(0.5f, r));
            float dLog = (logR - 2.35f) / 1.05f;
            float gainCurve = Mathf.Exp(-0.5f * dLog * dLog);
            float treeMean = 44.0f + 42.0f * gainCurve + 18.0f * sinAbsEl * sinAbsEl;
            float highlight = (gainCurve > 0.35f && spatial > 0.38f)
                ? (spatial - 0.38f) * 65.0f * gainCurve
                : 0.0f;
            float treeI = treeMean + 28.0f * spatial + highlight;
            float vertFrac = Mathf.Clamp01((pz + 0.35f) / 0.55f);
            float baseI = Mathf.Lerp(groundI, treeI, vertFrac);
            return Mathf.Clamp(baseI + 3.8f * NextGaussian(), 4.0f, 150.0f);
        }

        private float NextGaussian()
        {
            double u1 = Math.Max(1e-6, _cpuRng.NextDouble());
            double u2 = _cpuRng.NextDouble();
            return (float)(Math.Sqrt(-2.0 * Math.Log(u1)) * Math.Cos(2.0 * Math.PI * u2));
        }

        private void PublishFromGpuOutput(NativeArray<LidarRayGpuOutput> outputs, int startIdx, RosTime stamp, double simTime)
        {
            uint step = 28;
            int maxPoints = dualReturn ? _activeRayCount * 2 : _activeRayCount;
            int requiredLen = (int)(maxPoints * step);
            if (_scratchData == null || _scratchData.Length < requiredLen)
                _scratchData = new byte[requiredLen];
            byte[] data = _scratchData;
            uint written = 0;

            for (int i = 0; i < _activeRayCount; i++)
            {
                LidarRayGpuOutput o = outputs[i];
                if (o.HitType == 2) continue; // dropped
                if (!float.IsFinite(o.Range) || o.Range < minRange || o.Range > maxRange) continue;

                LidarPatternRay ray = _patternRays[(startIdx + i) % _patternRays.Length];
                float r1 = ApplyQuantization(o.Range);
                WritePoint(data, (int)(written * step), ray.DirectionRos * r1, o.Intensity, ray.RingOrLine, simTime + ray.OffsetTimeSec);
                written++;

                if (dualReturn && o.HasSecondReturn != 0 && float.IsFinite(o.SecondRange) && o.SecondRange >= minRange && o.SecondRange <= maxRange)
                {
                    float r2 = ApplyQuantization(o.SecondRange);
                    WritePoint(data, (int)(written * step), ray.DirectionRos * r2, o.SecondIntensity, ray.RingOrLine, simTime + ray.OffsetTimeSec);
                    written++;
                }
            }

            TrimAndPublish(data, written, step, stamp);
        }

        private float ApplyQuantization(float range)
        {
            if (rangeQuantization > 0f)
                return Mathf.Round(range / rangeQuantization) * rangeQuantization;
            return range;
        }

        private void WritePoint(byte[] buf, int offset, Vector3 ptRos, float intensity, byte ringOrLine, double timestamp)
        {
            BitConverter.TryWriteBytes(buf.AsSpan(offset + 0, 4), ptRos.x);
            BitConverter.TryWriteBytes(buf.AsSpan(offset + 4, 4), ptRos.y);
            BitConverter.TryWriteBytes(buf.AsSpan(offset + 8, 4), ptRos.z);
            BitConverter.TryWriteBytes(buf.AsSpan(offset + 12, 4), intensity);
            if (model == LidarModel.LivoxHAP)
            {
                buf[offset + 16] = 0; // tag
                buf[offset + 17] = ringOrLine;
            }
            else
            {
                BitConverter.TryWriteBytes(buf.AsSpan(offset + 16, 2), (ushort)ringOrLine);
            }
            BitConverter.TryWriteBytes(buf.AsSpan(offset + 20, 8), timestamp);
        }

        private void TrimAndPublish(byte[] raw, uint count, uint step, RosTime stamp)
        {
            int byteLen = (int)(count * step);
            if (_exactPublishBuf == null || _exactPublishBuf.Length != byteLen)
                _exactPublishBuf = new byte[byteLen];
            Buffer.BlockCopy(raw, 0, _exactPublishBuf, 0, byteLen);

            var cloud = new PointCloud2Buffer
            {
                Stamp = stamp,
                FrameId = frameId,
                Height = 1,
                Width = count,
                PointStep = step,
                IsBigEndian = false,
                IsDense = true,
                Fields = model == LidarModel.LivoxHAP ? _livoxFields : _qt128Fields,
                Data = _exactPublishBuf,
            };

            _transport.PublishPointCloud2(rosTopic, cloud);
            if (!string.IsNullOrEmpty(rawRosTopic))
            {
                _transport.PublishPointCloud2(rawRosTopic, cloud);
            }
        }
    }
}
