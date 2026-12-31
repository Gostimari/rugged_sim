using System;
using UnityEngine;

namespace RuggedSim.ROS
{
    public struct RosTime
    {
        public int Sec;
        public uint Nanosec;

        public RosTime(int sec, uint nanosec)
        {
            Sec = sec;
            Nanosec = nanosec;
        }

        public double ToSeconds() => Sec + Nanosec * 1e-9;

        public static RosTime FromSeconds(double seconds)
        {
            if (seconds < 0.0) seconds = 0.0;
            int sec = (int)Math.Floor(seconds);
            uint nsec = (uint)Math.Clamp(Math.Round((seconds - sec) * 1e9), 0.0, 999999999.0);
            return new RosTime(sec, nsec);
        }

        public static RosTime FromNanoseconds(long ns)
        {
            if (ns < 0) ns = 0;
            return new RosTime((int)(ns / 1_000_000_000L), (uint)(ns % 1_000_000_000L));
        }
    }

    public struct TwistCmd
    {
        public Vector3 LinearRos;
        public Vector3 AngularRos;
    }

    public struct OdometrySample
    {
        public RosTime Stamp;
        public string FrameId;
        public string ChildFrameId;
        public Vector3 PositionRos;
        public Quaternion OrientationRos;
        public Vector3 LinearVelocityRos;
        public Vector3 AngularVelocityRos;
    }

    public struct JointStateSample
    {
        public RosTime Stamp;
        public string[] Names;
        public double[] Positions;
        public double[] Velocities;
        public double[] Efforts;
    }

    public struct ImuSample
    {
        public RosTime Stamp;
        public string FrameId;
        public Quaternion OrientationRos;
        public Vector3 AngularVelocityRos;
        public Vector3 LinearAccelerationRos;
    }

    public struct MagneticFieldSample
    {
        public RosTime Stamp;
        public string FrameId;
        public Vector3 MagneticFieldTesla;
    }

    public struct NavSatFixSample
    {
        public RosTime Stamp;
        public string FrameId;
        public double LatitudeDeg;
        public double LongitudeDeg;
        public double AltitudeM;
        public sbyte Status;
    }

    public struct PointFieldDesc
    {
        public const byte INT8 = 1;
        public const byte UINT8 = 2;
        public const byte INT16 = 3;
        public const byte UINT16 = 4;
        public const byte INT32 = 5;
        public const byte UINT32 = 6;
        public const byte FLOAT32 = 7;
        public const byte FLOAT64 = 8;

        public string Name;
        public uint Offset;
        public byte Datatype;
        public uint Count;

        public PointFieldDesc(string name, uint offset, byte datatype, uint count = 1)
        {
            Name = name;
            Offset = offset;
            Datatype = datatype;
            Count = count;
        }
    }

    public struct PointCloud2Buffer
    {
        public RosTime Stamp;
        public string FrameId;
        public uint Height;
        public uint Width;
        public uint PointStep;
        public bool IsBigEndian;
        public bool IsDense;
        public PointFieldDesc[] Fields;
        public byte[] Data;
    }

    public struct ImageBuffer
    {
        public RosTime Stamp;
        public string FrameId;
        public uint Height;
        public uint Width;
        public string Encoding;
        public bool IsBigEndian;
        public uint Step;
        public byte[] Data;
    }

    public struct CameraInfoParams
    {
        public RosTime Stamp;
        public string FrameId;
        public uint Width;
        public uint Height;
        public string DistortionModel;
        public double[] D; // [k1, k2, t1, t2, k3]
        public double[] K; // 3x3 row-major
        public double[] R; // 3x3 row-major
        public double[] P; // 3x4 row-major
    }

    public struct FogControlCmd
    {
        public bool HasEmitting;
        public bool Emitting;
        public bool HasRate;
        public float Rate;
        public bool HasSize;
        public Vector3 SizeRos;
        public bool HasParticleSize;
        public Vector3 ParticleSizeRos;
    }

    /// <summary>
    /// Middleware abstraction mirroring all topics in config/bridge.yaml
    /// plus direct ROS 2 Livox output and runtime fog control topics.
    /// </summary>
    public interface IRosTransport
    {
        bool IsConnected { get; }

        // Events for inbound ROS 2 commands
        event Action<TwistCmd> OnCmdVelReceived;
        event Action<bool> OnFogEnableReceived;
        event Action<Vector3> OnFogWindReceived;
        event Action<Vector3> OnFogPoseReceived;
        event Action<FogControlCmd> OnFogParamsReceived;

        // Subscription introspection for ROS-demand-driven sensor idling
        int GetSubscriptionCount(string topicName);
        void EnsurePointCloudPublisher(string topic);
        void EnsureImagePublisher(string topic);

        // Outbound publishers
        void PublishClock(RosTime stamp);
        void PublishOdometry(string topic, OdometrySample sample);
        void PublishTf(RosTime stamp, string parentFrame, string childFrame, Vector3 translationRos, Quaternion rotationRos);
        void PublishJointStates(JointStateSample sample);
        void PublishImu(string topic, ImuSample sample);
        void PublishMagneticField(string topic, MagneticFieldSample sample);
        void PublishNavSatFix(string topic, NavSatFixSample sample);
        void PublishPointCloud2(string topic, PointCloud2Buffer cloud);
        void PublishImage(string topic, ImageBuffer image);
        void PublishCameraInfo(string topic, CameraInfoParams info);
    }
}
