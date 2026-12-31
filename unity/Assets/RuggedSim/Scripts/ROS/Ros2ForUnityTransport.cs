using System;
using System.Collections.Concurrent;
using System.Collections.Generic;
using UnityEngine;

#if ROS2_FOR_UNITY
using ROS2;
#endif

namespace RuggedSim.ROS
{
    /// <summary>
    /// Native CycloneDDS ROS 2 transport backed by RobotecAI ros2-for-unity.
    /// Compile with scripting define symbol ROS2_FOR_UNITY once ros2-for-unity
    /// is installed in Assets/Ros2ForUnity/. Without that define, this component
    /// stays inert and provides optional keyboard teleop fallback so the project
    /// compiles cleanly out of the box.
    /// </summary>
    [DefaultExecutionOrder(-900)]
    public class Ros2ForUnityTransport : MonoBehaviour, IRosTransport
    {
        [Header("ROS 2 Node")]
        public string nodeName = "rugged_sim_unity";
        public string cmdVelTopic = "/cmd_vel";
        public string fogEnableTopic = "/fog_generator/enable";
        public string fogWindTopic = "/fog_generator/wind";
        public string fogPoseTopic = "/fog_generator/pose";
        public string fogIntensityTopic = "/fog_generator/intensity";
        public string fogSizeTopic = "/fog_generator/size";
        public string fogSetEnabledService = "/fog_generator/set_enabled";

        [Header("ROS 2 Jazzy Stream Gating (ros2-for-unity lacks publisher sub-count API)")]
        public bool publishZedRightRaw = true;   // RViz2 default /zed2/right_raw/image_raw_color (1280x720)
        public bool publishZedRightRect = false; // opt-in via --zed-all-rgb
        public bool publishZedLeftRaw = false;   // 2560x1440 opt-in via --zed-all-rgb
        public bool publishZedDepth = true;      // RViz2 DepthCloud /zed2/depth/depth_registered
        public bool publishZedDepthCloud = false;

        [Header("Fallback (when ROS2_FOR_UNITY is not defined)")]
        public bool enableKeyboardFallback = true;
        public float keyboardLinearSpeed = 1.0f;
        public float keyboardAngularSpeed = 1.0f;

        public event Action<TwistCmd> OnCmdVelReceived;
        public event Action<bool> OnFogEnableReceived;
        public event Action<Vector3> OnFogWindReceived;
        public event Action<Vector3> OnFogPoseReceived;
        public event Action<FogControlCmd> OnFogParamsReceived;

        private readonly Dictionary<string, int> _mockSubscriberCounts = new Dictionary<string, int>();

#if ROS2_FOR_UNITY
        private ROS2UnityComponent _ros2Unity;
        private ROS2Node _node;
        private readonly ConcurrentQueue<Action> _mainThreadQueue = new ConcurrentQueue<Action>();

        private Publisher<rosgraph_msgs.msg.Clock> _clockPub;
        private Publisher<sensor_msgs.msg.JointState> _jointStatePub;
        private Publisher<tf2_msgs.msg.TFMessage> _tfPub;
        private readonly Dictionary<string, Publisher<nav_msgs.msg.Odometry>> _odomPubs = new Dictionary<string, Publisher<nav_msgs.msg.Odometry>>();
        private readonly Dictionary<string, Publisher<sensor_msgs.msg.Imu>> _imuPubs = new Dictionary<string, Publisher<sensor_msgs.msg.Imu>>();
        private readonly Dictionary<string, Publisher<sensor_msgs.msg.MagneticField>> _magPubs = new Dictionary<string, Publisher<sensor_msgs.msg.MagneticField>>();
        private readonly Dictionary<string, Publisher<sensor_msgs.msg.NavSatFix>> _gpsPubs = new Dictionary<string, Publisher<sensor_msgs.msg.NavSatFix>>();
        private readonly Dictionary<string, Publisher<sensor_msgs.msg.PointCloud2>> _cloudPubs = new Dictionary<string, Publisher<sensor_msgs.msg.PointCloud2>>();
        private readonly Dictionary<string, Publisher<sensor_msgs.msg.Image>> _imagePubs = new Dictionary<string, Publisher<sensor_msgs.msg.Image>>();
        private readonly Dictionary<string, Publisher<sensor_msgs.msg.CameraInfo>> _camInfoPubs = new Dictionary<string, Publisher<sensor_msgs.msg.CameraInfo>>();

        // Pre-allocated reusable ROS 2 message instances to eliminate per-publish GC churn
        // (lazily initialized so Edit-mode AddComponent doesn't trigger native ROS2 library loads)
        private rosgraph_msgs.msg.Clock _clockMsg;
        private geometry_msgs.msg.TransformStamped _tfStamped;
        private tf2_msgs.msg.TFMessage _tfMsg;
        private sensor_msgs.msg.JointState _jointStateMsg;
        private readonly Dictionary<string, nav_msgs.msg.Odometry> _odomMsgs = new Dictionary<string, nav_msgs.msg.Odometry>();
        private readonly Dictionary<string, sensor_msgs.msg.Imu> _imuMsgs = new Dictionary<string, sensor_msgs.msg.Imu>();
        private readonly Dictionary<string, sensor_msgs.msg.MagneticField> _magMsgs = new Dictionary<string, sensor_msgs.msg.MagneticField>();
        private readonly Dictionary<string, sensor_msgs.msg.NavSatFix> _gpsMsgs = new Dictionary<string, sensor_msgs.msg.NavSatFix>();
        private readonly Dictionary<string, sensor_msgs.msg.PointCloud2> _cloudMsgs = new Dictionary<string, sensor_msgs.msg.PointCloud2>();
        private readonly Dictionary<string, sensor_msgs.msg.Image> _imageMsgs = new Dictionary<string, sensor_msgs.msg.Image>();
        private readonly Dictionary<string, sensor_msgs.msg.CameraInfo> _camInfoMsgs = new Dictionary<string, sensor_msgs.msg.CameraInfo>();

        public bool IsConnected => _ros2Unity != null && _ros2Unity.Ok() && _node != null;

        private void Awake()
        {
            _ros2Unity = GetComponent<ROS2UnityComponent>();
            if (_ros2Unity == null)
            {
                _ros2Unity = gameObject.AddComponent<ROS2UnityComponent>();
            }
        }

        private void Update()
        {
            if (_node == null && _ros2Unity != null && _ros2Unity.Ok())
            {
                _node = _ros2Unity.CreateNode(nodeName);
                SetupDefaultSubscriptions();
                Debug.Log($"[RuggedSim] ROS 2 node '{nodeName}' initialized via ros2-for-unity.");
            }

            while (_mainThreadQueue.TryDequeue(out var action))
            {
                action?.Invoke();
            }
        }

        private void SetupDefaultSubscriptions()
        {
            _node.CreateSubscription<geometry_msgs.msg.Twist>(cmdVelTopic, msg =>
            {
                var cmd = new TwistCmd
                {
                    LinearRos = new Vector3((float)msg.Linear.X, (float)msg.Linear.Y, (float)msg.Linear.Z),
                    AngularRos = new Vector3((float)msg.Angular.X, (float)msg.Angular.Y, (float)msg.Angular.Z),
                };
                _mainThreadQueue.Enqueue(() => OnCmdVelReceived?.Invoke(cmd));
            });

            _node.CreateSubscription<std_msgs.msg.Bool>(fogEnableTopic, msg =>
            {
                bool enabled = msg.Data;
                _mainThreadQueue.Enqueue(() => OnFogEnableReceived?.Invoke(enabled));
            });

            _node.CreateSubscription<geometry_msgs.msg.Vector3>(fogWindTopic, msg =>
            {
                var wind = new Vector3((float)msg.X, (float)msg.Y, (float)msg.Z);
                _mainThreadQueue.Enqueue(() => OnFogWindReceived?.Invoke(wind));
            });

            _node.CreateSubscription<geometry_msgs.msg.Pose>(fogPoseTopic, msg =>
            {
                var pos = new Vector3((float)msg.Position.X, (float)msg.Position.Y, (float)msg.Position.Z);
                _mainThreadQueue.Enqueue(() => OnFogPoseReceived?.Invoke(pos));
            });

            _node.CreateSubscription<std_msgs.msg.Float32>(fogIntensityTopic, msg =>
            {
                float rate = msg.Data;
                _mainThreadQueue.Enqueue(() => OnFogParamsReceived?.Invoke(new FogControlCmd
                {
                    HasRate = true,
                    Rate = rate,
                }));
            });

            _node.CreateSubscription<std_msgs.msg.Float32>(fogSizeTopic, msg =>
            {
                float size = msg.Data;
                _mainThreadQueue.Enqueue(() => OnFogParamsReceived?.Invoke(new FogControlCmd
                {
                    HasSize = true,
                    SizeRos = new Vector3(size, size, 0.9f),
                }));
            });

            _node.CreateService<std_srvs.srv.SetBool_Request, std_srvs.srv.SetBool_Response>(
                fogSetEnabledService,
                req =>
                {
                    bool enabled = req.Data;
                    _mainThreadQueue.Enqueue(() => OnFogEnableReceived?.Invoke(enabled));
                    return new std_srvs.srv.SetBool_Response
                    {
                        Success = true,
                        Message = enabled ? "Fog enabled" : "Fog disabled",
                    };
                });
        }

        public void EnsurePointCloudPublisher(string topic)
        {
            if (!IsConnected || string.IsNullOrEmpty(topic)) return;
            if (!_cloudPubs.ContainsKey(topic))
            {
                _cloudPubs[topic] = _node.CreatePublisher<sensor_msgs.msg.PointCloud2>(topic);
            }
        }

        public void EnsureImagePublisher(string topic)
        {
            if (!IsConnected || string.IsNullOrEmpty(topic)) return;
            if (!_imagePubs.ContainsKey(topic))
            {
                _imagePubs[topic] = _node.CreatePublisher<sensor_msgs.msg.Image>(topic);
            }
        }

        public int GetSubscriptionCount(string topicName)
        {
            if (!IsConnected || string.IsNullOrEmpty(topicName))
                return 0;

            if (topicName.Contains("/zed2/depth/"))
                return publishZedDepth ? 1 : 0;
            if (topicName.Contains("/zed2/point_cloud/"))
                return publishZedDepthCloud ? 1 : 0;
            if (topicName.Contains("/zed2/right_raw/image"))
                return publishZedRightRaw ? 1 : 0;
            if (topicName.Contains("/zed2/right/image"))
                return publishZedRightRect ? 1 : 0;
            if (topicName.Contains("/zed2/left_raw/image"))
                return publishZedLeftRaw ? 1 : 0;

            if (_cloudPubs.ContainsKey(topicName) || _imagePubs.ContainsKey(topicName) || _camInfoPubs.ContainsKey(topicName))
                return 1;
            return 0;
        }

        public void PublishTf(RosTime stamp, string parentFrame, string childFrame, Vector3 translationRos, Quaternion rotationRos)
        {
            if (!IsConnected) return;
            if (_tfPub == null) _tfPub = _node.CreatePublisher<tf2_msgs.msg.TFMessage>("/tf");
            if (_tfMsg == null)
            {
                _tfStamped = new geometry_msgs.msg.TransformStamped();
                _tfMsg = new tf2_msgs.msg.TFMessage
                {
                    Transforms = new[] { _tfStamped }
                };
            }
            _tfStamped.Header.Stamp.Sec = stamp.Sec;
            _tfStamped.Header.Stamp.Nanosec = stamp.Nanosec;
            _tfStamped.Header.Frame_id = parentFrame;
            _tfStamped.Child_frame_id = childFrame;
            _tfStamped.Transform.Translation.X = translationRos.x;
            _tfStamped.Transform.Translation.Y = translationRos.y;
            _tfStamped.Transform.Translation.Z = translationRos.z;
            _tfStamped.Transform.Rotation.X = rotationRos.x;
            _tfStamped.Transform.Rotation.Y = rotationRos.y;
            _tfStamped.Transform.Rotation.Z = rotationRos.z;
            _tfStamped.Transform.Rotation.W = rotationRos.w;
            _tfPub.Publish(_tfMsg);
        }

        public void PublishClock(RosTime stamp)
        {
            if (!IsConnected) return;
            if (_clockPub == null) _clockPub = _node.CreatePublisher<rosgraph_msgs.msg.Clock>("/clock");
            if (_clockMsg == null) _clockMsg = new rosgraph_msgs.msg.Clock();
            _clockMsg.Clock_.Sec = stamp.Sec;
            _clockMsg.Clock_.Nanosec = stamp.Nanosec;
            _clockPub.Publish(_clockMsg);
        }

        public void PublishOdometry(string topic, OdometrySample sample)
        {
            if (!IsConnected) return;
            if (!_odomPubs.TryGetValue(topic, out var pub))
            {
                pub = _node.CreatePublisher<nav_msgs.msg.Odometry>(topic);
                _odomPubs[topic] = pub;
            }
            if (!_odomMsgs.TryGetValue(topic, out var msg))
            {
                msg = new nav_msgs.msg.Odometry();
                _odomMsgs[topic] = msg;
            }
            msg.Header.Stamp.Sec = sample.Stamp.Sec;
            msg.Header.Stamp.Nanosec = sample.Stamp.Nanosec;
            msg.Header.Frame_id = sample.FrameId;
            msg.Child_frame_id = sample.ChildFrameId;
            msg.Pose.Pose.Position.X = sample.PositionRos.x;
            msg.Pose.Pose.Position.Y = sample.PositionRos.y;
            msg.Pose.Pose.Position.Z = sample.PositionRos.z;
            msg.Pose.Pose.Orientation.X = sample.OrientationRos.x;
            msg.Pose.Pose.Orientation.Y = sample.OrientationRos.y;
            msg.Pose.Pose.Orientation.Z = sample.OrientationRos.z;
            msg.Pose.Pose.Orientation.W = sample.OrientationRos.w;
            msg.Twist.Twist.Linear.X = sample.LinearVelocityRos.x;
            msg.Twist.Twist.Linear.Y = sample.LinearVelocityRos.y;
            msg.Twist.Twist.Linear.Z = sample.LinearVelocityRos.z;
            msg.Twist.Twist.Angular.X = sample.AngularVelocityRos.x;
            msg.Twist.Twist.Angular.Y = sample.AngularVelocityRos.y;
            msg.Twist.Twist.Angular.Z = sample.AngularVelocityRos.z;
            pub.Publish(msg);
        }

        public void PublishJointStates(JointStateSample sample)
        {
            if (!IsConnected) return;
            if (_jointStatePub == null) _jointStatePub = _node.CreatePublisher<sensor_msgs.msg.JointState>("/joint_states");
            if (_jointStateMsg == null) _jointStateMsg = new sensor_msgs.msg.JointState();
            _jointStateMsg.Header.Stamp.Sec = sample.Stamp.Sec;
            _jointStateMsg.Header.Stamp.Nanosec = sample.Stamp.Nanosec;
            _jointStateMsg.Name = sample.Names;
            _jointStateMsg.Position = sample.Positions;
            _jointStateMsg.Velocity = sample.Velocities ?? Array.Empty<double>();
            _jointStateMsg.Effort = sample.Efforts ?? Array.Empty<double>();
            _jointStatePub.Publish(_jointStateMsg);
        }

        public void PublishImu(string topic, ImuSample sample)
        {
            if (!IsConnected) return;
            if (!_imuPubs.TryGetValue(topic, out var pub))
            {
                pub = _node.CreatePublisher<sensor_msgs.msg.Imu>(topic);
                _imuPubs[topic] = pub;
            }
            if (!_imuMsgs.TryGetValue(topic, out var msg))
            {
                msg = new sensor_msgs.msg.Imu();
                _imuMsgs[topic] = msg;
            }
            msg.Header.Stamp.Sec = sample.Stamp.Sec;
            msg.Header.Stamp.Nanosec = sample.Stamp.Nanosec;
            msg.Header.Frame_id = sample.FrameId;
            msg.Orientation.X = sample.OrientationRos.x;
            msg.Orientation.Y = sample.OrientationRos.y;
            msg.Orientation.Z = sample.OrientationRos.z;
            msg.Orientation.W = sample.OrientationRos.w;
            msg.Angular_velocity.X = sample.AngularVelocityRos.x;
            msg.Angular_velocity.Y = sample.AngularVelocityRos.y;
            msg.Angular_velocity.Z = sample.AngularVelocityRos.z;
            msg.Linear_acceleration.X = sample.LinearAccelerationRos.x;
            msg.Linear_acceleration.Y = sample.LinearAccelerationRos.y;
            msg.Linear_acceleration.Z = sample.LinearAccelerationRos.z;
            pub.Publish(msg);
        }

        public void PublishMagneticField(string topic, MagneticFieldSample sample)
        {
            if (!IsConnected) return;
            if (!_magPubs.TryGetValue(topic, out var pub))
            {
                pub = _node.CreatePublisher<sensor_msgs.msg.MagneticField>(topic);
                _magPubs[topic] = pub;
            }
            if (!_magMsgs.TryGetValue(topic, out var msg))
            {
                msg = new sensor_msgs.msg.MagneticField();
                _magMsgs[topic] = msg;
            }
            msg.Header.Stamp.Sec = sample.Stamp.Sec;
            msg.Header.Stamp.Nanosec = sample.Stamp.Nanosec;
            msg.Header.Frame_id = sample.FrameId;
            msg.Magnetic_field.X = sample.MagneticFieldTesla.x;
            msg.Magnetic_field.Y = sample.MagneticFieldTesla.y;
            msg.Magnetic_field.Z = sample.MagneticFieldTesla.z;
            pub.Publish(msg);
        }

        public void PublishNavSatFix(string topic, NavSatFixSample sample)
        {
            if (!IsConnected) return;
            if (!_gpsPubs.TryGetValue(topic, out var pub))
            {
                pub = _node.CreatePublisher<sensor_msgs.msg.NavSatFix>(topic);
                _gpsPubs[topic] = pub;
            }
            if (!_gpsMsgs.TryGetValue(topic, out var msg))
            {
                msg = new sensor_msgs.msg.NavSatFix();
                _gpsMsgs[topic] = msg;
            }
            msg.Header.Stamp.Sec = sample.Stamp.Sec;
            msg.Header.Stamp.Nanosec = sample.Stamp.Nanosec;
            msg.Header.Frame_id = sample.FrameId;
            msg.Status.Status = sample.Status;
            msg.Latitude = sample.LatitudeDeg;
            msg.Longitude = sample.LongitudeDeg;
            msg.Altitude = sample.AltitudeM;
            pub.Publish(msg);
        }

        public void PublishPointCloud2(string topic, PointCloud2Buffer cloud)
        {
            if (!IsConnected) return;
            if (!_cloudPubs.TryGetValue(topic, out var pub))
            {
                pub = _node.CreatePublisher<sensor_msgs.msg.PointCloud2>(topic);
                _cloudPubs[topic] = pub;
            }
            if (!_cloudMsgs.TryGetValue(topic, out var msg))
            {
                msg = new sensor_msgs.msg.PointCloud2();
                _cloudMsgs[topic] = msg;
            }
            if (msg.Fields == null || msg.Fields.Length != cloud.Fields.Length)
            {
                var fields = new sensor_msgs.msg.PointField[cloud.Fields.Length];
                for (int i = 0; i < cloud.Fields.Length; i++)
                {
                    fields[i] = new sensor_msgs.msg.PointField
                    {
                        Name = cloud.Fields[i].Name,
                        Offset = cloud.Fields[i].Offset,
                        Datatype = cloud.Fields[i].Datatype,
                        Count = cloud.Fields[i].Count
                    };
                }
                msg.Fields = fields;
            }
            msg.Height = cloud.Height;
            msg.Width = cloud.Width;
            msg.Is_bigendian = cloud.IsBigEndian;
            msg.Point_step = cloud.PointStep;
            msg.Row_step = cloud.PointStep * cloud.Width;
            msg.Data = cloud.Data;
            msg.Is_dense = cloud.IsDense;
            msg.Header.Stamp.Sec = cloud.Stamp.Sec;
            msg.Header.Stamp.Nanosec = cloud.Stamp.Nanosec;
            msg.Header.Frame_id = cloud.FrameId;
            pub.Publish(msg);
        }

        public void PublishImage(string topic, ImageBuffer image)
        {
            if (!IsConnected) return;
            if (!_imagePubs.TryGetValue(topic, out var pub))
            {
                pub = _node.CreatePublisher<sensor_msgs.msg.Image>(topic);
                _imagePubs[topic] = pub;
            }
            if (!_imageMsgs.TryGetValue(topic, out var msg))
            {
                msg = new sensor_msgs.msg.Image();
                _imageMsgs[topic] = msg;
            }
            msg.Height = image.Height;
            msg.Width = image.Width;
            msg.Encoding = image.Encoding;
            msg.Is_bigendian = image.IsBigEndian ? (byte)1 : (byte)0;
            msg.Step = image.Step;
            msg.Data = image.Data;
            msg.Header.Stamp.Sec = image.Stamp.Sec;
            msg.Header.Stamp.Nanosec = image.Stamp.Nanosec;
            msg.Header.Frame_id = image.FrameId;
            pub.Publish(msg);
        }

        public void PublishCameraInfo(string topic, CameraInfoParams info)
        {
            if (!IsConnected) return;
            if (!_camInfoPubs.TryGetValue(topic, out var pub))
            {
                pub = _node.CreatePublisher<sensor_msgs.msg.CameraInfo>(topic);
                _camInfoPubs[topic] = pub;
            }
            if (!_camInfoMsgs.TryGetValue(topic, out var msg))
            {
                msg = new sensor_msgs.msg.CameraInfo();
                _camInfoMsgs[topic] = msg;
            }
            msg.Width = info.Width;
            msg.Height = info.Height;
            msg.Distortion_model = info.DistortionModel;
            msg.D = info.D;
            if (info.K != null && msg.K != null) Array.Copy(info.K, msg.K, Math.Min(info.K.Length, msg.K.Length));
            if (info.R != null && msg.R != null) Array.Copy(info.R, msg.R, Math.Min(info.R.Length, msg.R.Length));
            if (info.P != null && msg.P != null) Array.Copy(info.P, msg.P, Math.Min(info.P.Length, msg.P.Length));
            msg.Header.Stamp.Sec = info.Stamp.Sec;
            msg.Header.Stamp.Nanosec = info.Stamp.Nanosec;
            msg.Header.Frame_id = info.FrameId;
            pub.Publish(msg);
        }
#else
        public bool IsConnected => false;

        private void Awake()
        {
            Debug.LogWarning(
                "[RuggedSim] ROS2_FOR_UNITY is not defined. Running in standalone fallback mode " +
                "(WASD/Arrows drive /cmd_vel). See unity/README.md to enable native ROS 2 Jazzy CycloneDDS."
            );
        }

        private void Update()
        {
            if (!enableKeyboardFallback)
                return;

            float lin = 0f;
            float ang = 0f;
            if (Input.GetKey(KeyCode.W) || Input.GetKey(KeyCode.UpArrow)) lin += keyboardLinearSpeed;
            if (Input.GetKey(KeyCode.S) || Input.GetKey(KeyCode.DownArrow)) lin -= keyboardLinearSpeed;
            if (Input.GetKey(KeyCode.A) || Input.GetKey(KeyCode.LeftArrow)) ang += keyboardAngularSpeed;
            if (Input.GetKey(KeyCode.D) || Input.GetKey(KeyCode.RightArrow)) ang -= keyboardAngularSpeed;

            OnCmdVelReceived?.Invoke(new TwistCmd
            {
                LinearRos = new Vector3(lin, 0f, 0f),
                AngularRos = new Vector3(0f, 0f, ang),
            });
        }

        public void SetMockSubscriberCount(string topicName, int count)
        {
            _mockSubscriberCounts[topicName] = Mathf.Max(0, count);
        }

        public int GetSubscriptionCount(string topicName)
        {
            return _mockSubscriberCounts.TryGetValue(topicName, out int c) ? c : 0;
        }

        public void EnsurePointCloudPublisher(string topic) { }
        public void EnsureImagePublisher(string topic) { }
        public void PublishClock(RosTime stamp) { }
        public void PublishOdometry(string topic, OdometrySample sample) { }
        public void PublishTf(RosTime stamp, string parentFrame, string childFrame, Vector3 translationRos, Quaternion rotationRos) { }
        public void PublishJointStates(JointStateSample sample) { }
        public void PublishImu(string topic, ImuSample sample) { }
        public void PublishMagneticField(string topic, MagneticFieldSample sample) { }
        public void PublishNavSatFix(string topic, NavSatFixSample sample) { }
        public void PublishPointCloud2(string topic, PointCloud2Buffer cloud) { }
        public void PublishImage(string topic, ImageBuffer image) { }
        public void PublishCameraInfo(string topic, CameraInfoParams info) { }
#endif

        public void EmitFogParams(FogControlCmd cmd)
        {
            OnFogParamsReceived?.Invoke(cmd);
        }
    }
}
