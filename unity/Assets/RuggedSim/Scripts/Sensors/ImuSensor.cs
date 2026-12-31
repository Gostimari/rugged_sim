using System;
using UnityEngine;
using RuggedSim.Core;
using RuggedSim.ROS;

namespace RuggedSim.Sensors
{
    /// <summary>
    /// High-rate IMU sensor supporting per-axis Gaussian white noise, static bias,
    /// and Ornstein-Uhlenbeck dynamic bias random walk. Presets match
    /// urdf/bunker_sensors.xacro, urdf/sentry.xacro, and urdf/zed2i_camera.xacro.
    /// </summary>
    public class ImuSensor : MonoBehaviour
    {
        public enum ImuPreset { Custom, BunkerBody400Hz, VL400Body400Hz, Zed2i100Hz }

        [Header("ROS Output")]
        public ImuPreset preset = ImuPreset.BunkerBody400Hz;
        public string topic = "/imu/data";
        public string frameId = "imu";
        public float updateRateHz = 400.0f;
        public MonoBehaviour transportBehaviour;

        [Header("Angular Velocity Noise (rad/s)")]
        public Vector3 gyroStddev = new Vector3(0.00210f, 0.00235f, 0.00167f);
        public Vector3 gyroBiasMean = new Vector3(0.00167f, 0.00100f, 0.00068f);
        public Vector3 gyroBiasStddev = new Vector3(0.00010f, 0.00010f, 0.00010f);
        public Vector3 gyroDynamicBiasStddev = new Vector3(0.00006f, 0.00006f, 0.00006f);
        public float gyroCorrelationTime = 300.0f;

        [Header("Linear Acceleration Noise (m/s^2)")]
        public Vector3 accelStddev = new Vector3(0.0282f, 0.0381f, 0.0233f);
        public Vector3 accelBiasMean = Vector3.zero;
        public Vector3 accelBiasStddev = Vector3.zero;
        public Vector3 accelDynamicBiasStddev = new Vector3(0.0015f, 0.0015f, 0.0015f);
        public float accelCorrelationTime = 300.0f;

        [Header("Physics Source")]
        public Rigidbody sourceBody;
        public int randomSeed = 42;

        private IRosTransport _transport;
        private System.Random _rng;
        private bool _hasSpareGaussian;
        private double _spareGaussian;

        private Vector3 _gyroStaticBias;
        private Vector3 _gyroDynBias;
        private Vector3 _accelStaticBias;
        private Vector3 _accelDynBias;

        private Vector3 _prevWorldVel;
        private Vector3 _prevWorldPos;
        private Quaternion _prevWorldRot;
        private bool _hasPrevState;
        private double _lastPublishTime = -1.0;

        private void Awake()
        {
            ApplyPreset();
            if (sourceBody == null)
                sourceBody = GetComponentInParent<Rigidbody>();
            _transport = transportBehaviour as IRosTransport;
            _rng = new System.Random(randomSeed);

            _gyroStaticBias = new Vector3(
                gyroBiasMean.x + gyroBiasStddev.x * NextGaussian(),
                gyroBiasMean.y + gyroBiasStddev.y * NextGaussian(),
                gyroBiasMean.z + gyroBiasStddev.z * NextGaussian()
            );
            _accelStaticBias = new Vector3(
                accelBiasMean.x + accelBiasStddev.x * NextGaussian(),
                accelBiasMean.y + accelBiasStddev.y * NextGaussian(),
                accelBiasMean.z + accelBiasStddev.z * NextGaussian()
            );
        }

        public void SetTransport(IRosTransport transport)
        {
            _transport = transport;
        }

        public void ApplyPreset()
        {
            switch (preset)
            {
                case ImuPreset.BunkerBody400Hz:
                    topic = "/imu/data";
                    frameId = "imu";
                    updateRateHz = 400f;
                    gyroStddev = new Vector3(0.00210f, 0.00235f, 0.00167f);
                    gyroBiasMean = new Vector3(0.00167f, 0.00100f, 0.00068f);
                    gyroBiasStddev = new Vector3(0.00010f, 0.00010f, 0.00010f);
                    gyroDynamicBiasStddev = new Vector3(0.00006f, 0.00006f, 0.00006f);
                    gyroCorrelationTime = 300f;
                    accelStddev = new Vector3(0.0282f, 0.0381f, 0.0233f);
                    accelBiasMean = Vector3.zero;
                    accelBiasStddev = Vector3.zero;
                    accelDynamicBiasStddev = new Vector3(0.0015f, 0.0015f, 0.0015f);
                    accelCorrelationTime = 300f;
                    break;

                case ImuPreset.VL400Body400Hz:
                    topic = "/imu/data";
                    frameId = "imu";
                    updateRateHz = 400f;
                    gyroStddev = new Vector3(2e-3f, 2e-3f, 2e-3f);
                    gyroBiasMean = Vector3.zero;
                    gyroBiasStddev = Vector3.zero;
                    gyroDynamicBiasStddev = Vector3.zero;
                    accelStddev = new Vector3(0.03f, 0.03f, 0.03f);
                    accelBiasMean = Vector3.zero;
                    accelBiasStddev = Vector3.zero;
                    accelDynamicBiasStddev = Vector3.zero;
                    break;

                case ImuPreset.Zed2i100Hz:
                    topic = "/zed2/imu";
                    frameId = "zed2_imu_link";
                    updateRateHz = 100f;
                    gyroStddev = new Vector3(2e-4f, 2e-4f, 2e-4f);
                    gyroBiasMean = new Vector3(7.5e-6f, 7.5e-6f, 7.5e-6f);
                    gyroBiasStddev = new Vector3(8e-7f, 8e-7f, 8e-7f);
                    gyroDynamicBiasStddev = Vector3.zero;
                    accelStddev = new Vector3(1.7e-2f, 1.7e-2f, 1.7e-2f);
                    accelBiasMean = new Vector3(0.1f, 0.1f, 0.1f);
                    accelBiasStddev = new Vector3(0.001f, 0.001f, 0.001f);
                    accelDynamicBiasStddev = Vector3.zero;
                    break;
            }
        }

        private void FixedUpdate()
        {
            float dt = Time.fixedDeltaTime;
            if (dt <= 1e-6f)
                return;

            Vector3 worldPos = transform.position;
            Quaternion worldRot = transform.rotation;

            Vector3 worldVel;
            Vector3 worldAngVel;
            if (sourceBody != null)
            {
                worldVel = sourceBody.GetPointVelocity(worldPos);
                worldAngVel = sourceBody.angularVelocity;
            }
            else if (_hasPrevState)
            {
                worldVel = (worldPos - _prevWorldPos) / dt;
                Quaternion dq = worldRot * Quaternion.Inverse(_prevWorldRot);
                dq.ToAngleAxis(out float angleDeg, out Vector3 axis);
                if (angleDeg > 180f) angleDeg -= 360f;
                worldAngVel = (axis.sqrMagnitude > 1e-6f)
                    ? axis.normalized * (angleDeg * Mathf.Deg2Rad / dt)
                    : Vector3.zero;
            }
            else
            {
                worldVel = Vector3.zero;
                worldAngVel = Vector3.zero;
            }

            if (!_hasPrevState)
            {
                _prevWorldPos = worldPos;
                _prevWorldRot = worldRot;
                _prevWorldVel = worldVel;
                _hasPrevState = true;
                return;
            }

            // Specific force = linear acceleration - gravity (matches Gazebo Imu sensor)
            Vector3 worldAccel = (worldVel - _prevWorldVel) / dt;
            Vector3 specificForceWorld = worldAccel - UnityEngine.Physics.gravity;

            _prevWorldPos = worldPos;
            _prevWorldRot = worldRot;
            _prevWorldVel = worldVel;

            double simTime = SimClockManager.Instance != null
                ? SimClockManager.Instance.SimTimeSeconds
                : Time.fixedTimeAsDouble;

            // Ornstein-Uhlenbeck dynamic bias update
            UpdateDynamicBias(ref _gyroDynBias, gyroDynamicBiasStddev, gyroCorrelationTime, dt);
            UpdateDynamicBias(ref _accelDynBias, accelDynamicBiasStddev, accelCorrelationTime, dt);

            if (_transport == null || updateRateHz <= 0f)
                return;

            double period = 1.0 / updateRateHz;
            // When physics runs at 250 Hz and IMU targets 400 Hz, publish every step
            // (or raise TimeManager Fixed Timestep to 0.0025 s for native 400 Hz).
            if (_lastPublishTime >= 0.0 && (simTime - _lastPublishTime) < period - 1e-6 && period >= dt)
                return;
            _lastPublishTime = simTime;

            Vector3 localForceUnity = Quaternion.Inverse(worldRot) * specificForceWorld;
            Vector3 localAngVelUnity = Quaternion.Inverse(worldRot) * worldAngVel;

            Vector3 accRos = RosCoordinateConversion.UnityToRosLinearVelocity(localForceUnity)
                + _accelStaticBias + _accelDynBias
                + new Vector3(
                    accelStddev.x * NextGaussian(),
                    accelStddev.y * NextGaussian(),
                    accelStddev.z * NextGaussian());

            Vector3 gyroRos = RosCoordinateConversion.UnityToRosAngularVelocity(localAngVelUnity)
                + _gyroStaticBias + _gyroDynBias
                + new Vector3(
                    gyroStddev.x * NextGaussian(),
                    gyroStddev.y * NextGaussian(),
                    gyroStddev.z * NextGaussian());

            Quaternion oriRos = RosCoordinateConversion.UnityToRosRotation(worldRot);

            _transport.PublishImu(topic, new ImuSample
            {
                Stamp = SimClockManager.Instance != null
                    ? SimClockManager.Instance.CurrentRosTime
                    : RosTime.FromSeconds(simTime),
                FrameId = frameId,
                OrientationRos = oriRos,
                AngularVelocityRos = gyroRos,
                LinearAccelerationRos = accRos,
            });
        }

        private void UpdateDynamicBias(ref Vector3 bias, Vector3 sigma, float tau, float dt)
        {
            if (sigma.sqrMagnitude <= 0f || tau <= 0f)
                return;

            float phi = Mathf.Exp(-dt / tau);
            float q = Mathf.Sqrt(Mathf.Max(0f, 1f - phi * phi));
            bias.x = phi * bias.x + sigma.x * q * NextGaussian();
            bias.y = phi * bias.y + sigma.y * q * NextGaussian();
            bias.z = phi * bias.z + sigma.z * q * NextGaussian();
        }

        private float NextGaussian()
        {
            if (_hasSpareGaussian)
            {
                _hasSpareGaussian = false;
                return (float)_spareGaussian;
            }
            double u, v, s;
            do
            {
                u = _rng.NextDouble() * 2.0 - 1.0;
                v = _rng.NextDouble() * 2.0 - 1.0;
                s = u * u + v * v;
            } while (s >= 1.0 || s == 0.0);
            s = Math.Sqrt(-2.0 * Math.Log(s) / s);
            _spareGaussian = v * s;
            _hasSpareGaussian = true;
            return (float)(u * s);
        }
    }
}
