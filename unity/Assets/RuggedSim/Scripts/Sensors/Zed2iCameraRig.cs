using System;
using UnityEngine;
using UnityEngine.Rendering;
using UnityEngine.Rendering.Universal;
using RuggedSim.Core;
using RuggedSim.Fog;
using RuggedSim.ROS;

namespace RuggedSim.Sensors
{
    /// <summary>
    /// ZED2i stereo + depth camera rig matching urdf/zed2i_camera.xacro:
    ///   - left raw RGB: 2560x1440 @ 30 Hz
    ///   - right raw/rect RGB: 1280x720 @ 30 Hz
    ///   - depth: 1280x720 32FC1 @ 15 Hz + registered PointCloud2
    /// Implements ROS-demand-driven idling via IRosTransport.GetSubscriptionCount()
    /// so expensive GPU depth renders and fog compute passes idle when no ROS node subscribes.
    /// </summary>
    public class Zed2iCameraRig : MonoBehaviour
    {
        [Header("Cameras")]
        public Camera leftRawCamera;
        public Camera rightRawCamera;
        public Camera rightRectCamera;
        public Camera depthCamera;

        [Header("Optics (from urdf/zed2i_camera.xacro)")]
        public float horizontalFovRad = 1.7633f;
        public float nearClip = 0.02f;
        public float farClip = 300.0f;
        public double[] leftDistortionD = new[] { -0.043693598, 0.0146164996, -0.006573319, -0.000216900, 0.000084328 };
        public double[] rightDistortionD = new[] { -0.040993299, 0.009593590, -0.004429849, 0.000192024, -0.000320880 };

        [Header("Rates (Hz)")]
        public float rgbRateHz = 15.0f;
        public float depthRateHz = 15.0f;
        [Range(1, 8)] public int depthCloudStride = 4;

        [Header("Demand-Driven Rendering")]
        public bool demandDrivenDepth = true;
        public bool demandDrivenRgb = true;

        [Header("Fog Integration")]
        public ComputeShader fogComputeShader;
        public FogPlumeModel fogPlume;

        [Header("ROS Topics")]
        public string leftRawImageTopic = "/zed2/left_raw/image_raw_color";
        public string leftRawInfoTopic = "/zed2/left_raw/camera_info";
        public string rightRawImageTopic = "/zed2/right_raw/image_raw_color";
        public string rightRawInfoTopic = "/zed2/right_raw/camera_info";
        public string rightRectImageTopic = "/zed2/right/image_rect_color";
        public string rightRectInfoTopic = "/zed2/right/camera_info";
        public string depthImageTopic = "/zed2/depth/depth_registered";
        public string depthInfoTopic = "/zed2/depth/camera_info";
        public string depthCloudTopic = "/zed2/point_cloud/cloud_registered";

        public MonoBehaviour transportBehaviour;
        private IRosTransport _transport;
        private bool _publishersRegistered;
        private bool _hasGraphics;

        private RenderTexture _leftRawRT;
        private RenderTexture _rightRawRT;
        private RenderTexture _rightRectRT;
        private RenderTexture _rawDepthRT;
        private RenderTexture _depthMetersRT;

        private double _lastRgbTime = -1.0;
        private double _lastDepthTime = -1.0;
        private bool _depthReadbackInFlight;
        private int _rgbReadbacksInFlight;
        private PointFieldDesc[] _cloudFields;
        private byte[] _depthRawBytes;
        private byte[] _depthCloudScratch;
        private byte[] _depthCloudExact;
        private readonly System.Collections.Generic.Dictionary<string, byte[]> _rgbReadbackBuffers =
            new System.Collections.Generic.Dictionary<string, byte[]>();
        private readonly System.Collections.Generic.Dictionary<string, byte[]> _rgbFlipBuffers =
            new System.Collections.Generic.Dictionary<string, byte[]>();

        private void Awake()
        {
            _transport = transportBehaviour as IRosTransport;
            _hasGraphics = SystemInfo.graphicsDeviceType != GraphicsDeviceType.Null;
            _cloudFields = new[]
            {
                new PointFieldDesc("x", 0, PointFieldDesc.FLOAT32),
                new PointFieldDesc("y", 4, PointFieldDesc.FLOAT32),
                new PointFieldDesc("z", 8, PointFieldDesc.FLOAT32),
            };

            if (_hasGraphics)
            {
                AllocateTargets();
            }
            ConfigureCameraOptics(leftRawCamera, 2560, 1440, 800f, false);
            ConfigureCameraOptics(rightRawCamera, 1280, 720, farClip, false);
            ConfigureCameraOptics(rightRectCamera, 1280, 720, farClip, false);
            ConfigureCameraOptics(depthCamera, 1280, 720, farClip, true);
        }

        public void SetTransport(IRosTransport transport) => _transport = transport;
        public void SetFogPlume(FogPlumeModel plume) => fogPlume = plume;

        private void AllocateTargets()
        {
            _leftRawRT = CreateColorRT(2560, 1440);
            _rightRawRT = CreateColorRT(1280, 720);
            _rightRectRT = CreateColorRT(1280, 720);
            _rawDepthRT = new RenderTexture(1280, 720, 24, RenderTextureFormat.Depth)
            {
                filterMode = FilterMode.Point,
                wrapMode = TextureWrapMode.Clamp,
            };
            _rawDepthRT.Create();
            _depthMetersRT = new RenderTexture(1280, 720, 0, RenderTextureFormat.RFloat)
            {
                enableRandomWrite = true,
                filterMode = FilterMode.Point,
            };
            _depthMetersRT.Create();

            if (leftRawCamera != null) leftRawCamera.targetTexture = _leftRawRT;
            if (rightRawCamera != null) rightRawCamera.targetTexture = _rightRawRT;
            if (rightRectCamera != null) rightRectCamera.targetTexture = _rightRectRT;
            if (depthCamera != null) depthCamera.targetTexture = _rawDepthRT;
        }

        private static RenderTexture CreateColorRT(int w, int h)
        {
            var rt = new RenderTexture(w, h, 24, RenderTextureFormat.ARGB32);
            rt.Create();
            return rt;
        }

        private void ConfigureCameraOptics(Camera cam, int w, int h, float far, bool isDepthCamera)
        {
            if (cam == null) return;
            cam.enabled = false;
            cam.nearClipPlane = nearClip;
            cam.farClipPlane = far;
            float aspect = (float)w / h;
            float vFovRad = 2.0f * Mathf.Atan(Mathf.Tan(horizontalFovRad * 0.5f) / aspect);
            cam.fieldOfView = vFovRad * Mathf.Rad2Deg;

            var camData = cam.GetComponent<UniversalAdditionalCameraData>();
            if (camData == null)
                camData = cam.gameObject.AddComponent<UniversalAdditionalCameraData>();

            if (isDepthCamera)
            {
                // Render only Layer 0 + Layer 10 (SensorCollider); exclude robot self (2), VisualDetail (8), and VFX smoke (9).
                cam.cullingMask = ~((1 << 2) | (1 << 8) | (1 << 9));
                cam.allowHDR = false;
                camData.renderShadows = false;
                camData.renderPostProcessing = false;
                camData.antialiasing = AntialiasingMode.None;
                camData.requiresColorOption = CameraOverrideOption.Off;
                camData.requiresDepthOption = CameraOverrideOption.Off;
            }
            else
            {
                // RGB cameras render shadows, HDR, ACES post-processing, undergrowth, and realistic fire & smoke; exclude SensorCollider (10).
                cam.cullingMask = ~((1 << 2) | (1 << 10));
                cam.allowHDR = true;
                camData.renderShadows = true;
                camData.renderPostProcessing = true;
                camData.antialiasing = AntialiasingMode.None;
            }
        }

        private void OnDestroy()
        {
            _leftRawRT?.Release();
            _rightRawRT?.Release();
            _rightRectRT?.Release();
            _rawDepthRT?.Release();
            _depthMetersRT?.Release();
        }

        private void EnsurePublishers()
        {
            if (_publishersRegistered || _transport == null || !_transport.IsConnected)
                return;
            _transport.EnsureImagePublisher(leftRawImageTopic);
            _transport.EnsureImagePublisher(rightRawImageTopic);
            _transport.EnsureImagePublisher(rightRectImageTopic);
            _transport.EnsureImagePublisher(depthImageTopic);
            _transport.EnsurePointCloudPublisher(depthCloudTopic);
            _publishersRegistered = true;
        }

        private void Update()
        {
            if (_transport == null)
                return;

            EnsurePublishers();

            double simTime = SimClockManager.Instance != null
                ? SimClockManager.Instance.SimTimeSeconds
                : Time.timeAsDouble;
            RosTime stamp = SimClockManager.Instance != null
                ? SimClockManager.Instance.CurrentRosTime
                : RosTime.FromSeconds(simTime);

            bool renderedThisFrame = false;
            bool lidarRenderedThisFrame = GpuDepthLidarSensor.LastSensorRenderFrame == Time.frameCount;

            if (!lidarRenderedThisFrame && _rgbReadbacksInFlight == 0 && rgbRateHz > 0f &&
                (_lastRgbTime < 0.0 || (simTime - _lastRgbTime) >= (1.0 / rgbRateHz) - 1e-6))
            {
                _lastRgbTime = simTime;
                renderedThisFrame |= MaybeCaptureColor(leftRawCamera, _leftRawRT, 2560, 1440, leftRawImageTopic, leftRawInfoTopic, "zed2_left_camera_optical_frame", leftDistortionD, stamp);
                renderedThisFrame |= MaybeCaptureColor(rightRawCamera, _rightRawRT, 1280, 720, rightRawImageTopic, rightRawInfoTopic, "zed2_right_camera_optical_frame", rightDistortionD, stamp);
                renderedThisFrame |= MaybeCaptureColor(rightRectCamera, _rightRectRT, 1280, 720, rightRectImageTopic, rightRectInfoTopic, "zed2_right_camera_optical_frame", new double[5], stamp);
            }

            if (!_depthReadbackInFlight && depthRateHz > 0f &&
                (_lastDepthTime < 0.0 || (simTime - _lastDepthTime) >= (1.0 / depthRateHz) - 1e-6))
            {
                // Stagger ZED2i depth render by 1 frame when LiDAR or RGB already captured on this frame
                if (lidarRenderedThisFrame || renderedThisFrame)
                    return;

                _lastDepthTime = simTime;
                _transport.PublishCameraInfo(depthInfoTopic, BuildCameraInfo(1280, 720, "zed2_left_camera_depth_frame", new double[5], stamp));

                if (!_hasGraphics || depthCamera == null || _rawDepthRT == null || _depthMetersRT == null)
                    return;

                bool wantDepthImg = !demandDrivenDepth || _transport.GetSubscriptionCount(depthImageTopic) > 0;
                bool wantDepthCloud = !demandDrivenDepth || _transport.GetSubscriptionCount(depthCloudTopic) > 0;

                if ((wantDepthImg || wantDepthCloud) && fogComputeShader != null)
                {
                    // Layer 8 (VisualDetail) is excluded on depthCamera so it renders only Layer 0 + Layer 10 (SensorCollider).
                    depthCamera.Render();

                    int kernel = fogComputeShader.FindKernel("CSProcessDepthImage");
                    fogComputeShader.SetTexture(kernel, "_RawDepthTex", _rawDepthRT);
                    fogComputeShader.SetTexture(kernel, "_DepthImageRW", _depthMetersRT);
                    fogComputeShader.SetInts("_DepthSize", _depthMetersRT.width, _depthMetersRT.height);
                    fogComputeShader.SetInt("_IsReversedZ", SystemInfo.usesReversedZBuffer ? 1 : 0);
                    fogComputeShader.SetFloat("_DepthNear", depthCamera.nearClipPlane);
                    fogComputeShader.SetFloat("_DepthFar", depthCamera.farClipPlane);
                    fogComputeShader.SetFloat("_HalfHFov", horizontalFovRad * 0.5f);
                    float halfVFov = Mathf.Atan(Mathf.Tan(horizontalFovRad * 0.5f) * _depthMetersRT.height / _depthMetersRT.width);
                    fogComputeShader.SetFloat("_HalfVFov", halfVFov);
                    fogComputeShader.SetMatrix("_CameraRotMatrix", Matrix4x4.Rotate(depthCamera.transform.rotation));
                    fogComputeShader.SetVector("_SensorOriginRos", RosCoordinateConversion.UnityToRosPosition(depthCamera.transform.position));

                    if (fogPlume != null && fogPlume.IsFogVolumeReady)
                    {
                        fogPlume.BindComputeUniforms(fogComputeShader, kernel);
                    }
                    else
                    {
                        fogComputeShader.SetInt("_FogActive", 0);
                    }

                    int gx = (_depthMetersRT.width + 7) / 8;
                    int gy = (_depthMetersRT.height + 7) / 8;
                    fogComputeShader.Dispatch(kernel, gx, gy, 1);

                    _depthReadbackInFlight = true;
                    int w = _depthMetersRT.width;
                    int h = _depthMetersRT.height;
                    bool captureImg = wantDepthImg;
                    bool captureCloud = wantDepthCloud;
                    AsyncGPUReadback.Request(_depthMetersRT, 0, TextureFormat.RFloat, req =>
                    {
                        _depthReadbackInFlight = false;
                        if (req.hasError || this == null) return;

                        if (captureImg)
                        {
                            int expectedBytes = w * h * 4;
                            if (_depthRawBytes == null || _depthRawBytes.Length != expectedBytes)
                                _depthRawBytes = new byte[expectedBytes];
                            req.GetData<byte>().CopyTo(_depthRawBytes);
                            _transport.PublishImage(depthImageTopic, new ImageBuffer
                            {
                                Stamp = stamp,
                                FrameId = "zed2_left_camera_depth_frame",
                                Width = (uint)w,
                                Height = (uint)h,
                                Encoding = "32FC1",
                                IsBigEndian = false,
                                Step = (uint)(w * 4),
                                Data = _depthRawBytes,
                            });
                        }

                        if (captureCloud)
                        {
                            PublishDepthCloud(req.GetData<float>(), w, h, stamp);
                        }
                    });
                }
            }
        }

        private void PublishDepthCloud(Unity.Collections.NativeArray<float> depth, int w, int h, RosTime stamp)
        {
            double fx = w / (2.0 * Math.Tan(horizontalFovRad * 0.5));
            double fy = fx;
            double cx = w * 0.5;
            double cy = h * 0.5;
            int stride = Math.Max(1, depthCloudStride);
            int maxPts = ((w + stride - 1) / stride) * ((h + stride - 1) / stride);
            const uint step = 12;
            int scratchLen = (int)(maxPts * step);
            if (_depthCloudScratch == null || _depthCloudScratch.Length < scratchLen)
                _depthCloudScratch = new byte[scratchLen];
            byte[] raw = _depthCloudScratch;
            uint written = 0;

            for (int y = 0; y < h; y += stride)
            {
                int row = y * w;
                for (int x = 0; x < w; x += stride)
                {
                    float z = depth[row + x];
                    if (!float.IsFinite(z) || z < nearClip || z > farClip)
                        continue;

                    // Optical frame (zed2_left_camera_depth_frame): +X right, +Y down, +Z forward
                    float px = (float)((x - cx) * z / fx);
                    float py = (float)((y - cy) * z / fy);
                    int off = (int)(written * step);
                    BitConverter.TryWriteBytes(raw.AsSpan(off + 0, 4), px);
                    BitConverter.TryWriteBytes(raw.AsSpan(off + 4, 4), py);
                    BitConverter.TryWriteBytes(raw.AsSpan(off + 8, 4), z);
                    written++;
                }
            }

            int byteLen = (int)(written * step);
            if (_depthCloudExact == null || _depthCloudExact.Length != byteLen)
                _depthCloudExact = new byte[byteLen];
            Buffer.BlockCopy(raw, 0, _depthCloudExact, 0, byteLen);

            _transport.PublishPointCloud2(depthCloudTopic, new PointCloud2Buffer
            {
                Stamp = stamp,
                FrameId = "zed2_left_camera_depth_frame",
                Height = 1,
                Width = written,
                PointStep = step,
                IsBigEndian = false,
                IsDense = true,
                Fields = _cloudFields,
                Data = _depthCloudExact,
            });
        }

        private bool MaybeCaptureColor(
            Camera cam, RenderTexture rt, uint w, uint h, string imgTopic, string infoTopic,
            string frameId, double[] distD, RosTime stamp)
        {
            _transport.PublishCameraInfo(infoTopic, BuildCameraInfo(w, h, frameId, distD, stamp));

            if (!_hasGraphics || cam == null || rt == null)
                return false;
            if (demandDrivenRgb && _transport.GetSubscriptionCount(imgTopic) == 0)
                return false;

            cam.Render();
            _rgbReadbacksInFlight++;
            AsyncGPUReadback.Request(rt, 0, TextureFormat.RGB24, req =>
            {
                _rgbReadbacksInFlight = Math.Max(0, _rgbReadbacksInFlight - 1);
                if (req.hasError || this == null) return;
                int rowBytes = rt.width * 3;
                int totalBytes = rowBytes * rt.height;
                if (!_rgbReadbackBuffers.TryGetValue(imgTopic, out byte[] src) || src.Length != totalBytes)
                {
                    src = new byte[totalBytes];
                    _rgbReadbackBuffers[imgTopic] = src;
                }
                req.GetData<byte>().CopyTo(src);

                if (!_rgbFlipBuffers.TryGetValue(imgTopic, out byte[] flipped) || flipped.Length != totalBytes)
                {
                    flipped = new byte[totalBytes];
                    _rgbFlipBuffers[imgTopic] = flipped;
                }
                for (int y = 0; y < rt.height; y++)
                {
                    Buffer.BlockCopy(src, (rt.height - 1 - y) * rowBytes, flipped, y * rowBytes, rowBytes);
                }

                _transport.PublishImage(imgTopic, new ImageBuffer
                {
                    Stamp = stamp,
                    FrameId = frameId,
                    Width = (uint)rt.width,
                    Height = (uint)rt.height,
                    Encoding = "rgb8",
                    IsBigEndian = false,
                    Step = (uint)rowBytes,
                    Data = flipped,
                });
            });
            return true;
        }

        private CameraInfoParams BuildCameraInfo(uint width, uint height, string frameId, double[] d, RosTime stamp)
        {
            double fx = width / (2.0 * Math.Tan(horizontalFovRad * 0.5));
            double fy = fx;
            double cx = width * 0.5;
            double cy = height * 0.5;

            return new CameraInfoParams
            {
                Stamp = stamp,
                FrameId = frameId,
                Width = width,
                Height = height,
                DistortionModel = "plumb_bob",
                D = d,
                K = new[] { fx, 0, cx, 0, fy, cy, 0, 0, 1 },
                R = new[] { 1.0, 0, 0, 0, 1, 0, 0, 0, 1 },
                P = new[] { fx, 0, cx, 0, 0, fy, cy, 0, 0, 0, 1, 0 },
            };
        }
    }
}
