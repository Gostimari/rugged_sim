using System;
using UnityEngine;
using RuggedSim.Core;
using RuggedSim.ROS;

namespace RuggedSim.Sensors
{
    /// <summary>
    /// 100 Hz Magnetometer matching worlds/*.world magnetic_field and
    /// urdf/bunker_sensors.xacro / urdf/sentry.xacro noise specs.
    /// </summary>
    public class MagnetometerSensor : MonoBehaviour
    {
        public string topic = "/mag";
        public string frameId = "imu";
        public float updateRateHz = 100.0f;

        [Tooltip("World ENU magnetic field in Tesla (matches worlds/*.world).")]
        public Vector3 worldMagneticFieldRosTesla = new Vector3(5.5645e-6f, 22.8758e-6f, -42.3884e-6f);

        [Tooltip("Gaussian noise stddev per axis (bunker: 0.0142, 0.0098, 0.0192 | vl400: 0.015).")]
        public Vector3 noiseStddev = new Vector3(0.0142f, 0.0098f, 0.0192f);

        public MonoBehaviour transportBehaviour;
        public int randomSeed = 101;

        private IRosTransport _transport;
        private System.Random _rng;
        private double _lastPublishTime = -1.0;

        private void Awake()
        {
            _transport = transportBehaviour as IRosTransport;
            _rng = new System.Random(randomSeed);
        }

        public void SetTransport(IRosTransport transport) => _transport = transport;

        private void FixedUpdate()
        {
            if (_transport == null || updateRateHz <= 0f)
                return;

            double simTime = SimClockManager.Instance != null
                ? SimClockManager.Instance.SimTimeSeconds
                : Time.fixedTimeAsDouble;

            if (_lastPublishTime >= 0.0 && (simTime - _lastPublishTime) < (1.0 / updateRateHz) - 1e-6)
                return;
            _lastPublishTime = simTime;

            Quaternion sensorRotRos = RosCoordinateConversion.UnityToRosRotation(transform.rotation);
            Vector3 fieldLocal = Quaternion.Inverse(sensorRotRos) * worldMagneticFieldRosTesla;
            fieldLocal.x += noiseStddev.x * NextGaussian();
            fieldLocal.y += noiseStddev.y * NextGaussian();
            fieldLocal.z += noiseStddev.z * NextGaussian();

            _transport.PublishMagneticField(topic, new MagneticFieldSample
            {
                Stamp = SimClockManager.Instance != null
                    ? SimClockManager.Instance.CurrentRosTime
                    : RosTime.FromSeconds(simTime),
                FrameId = frameId,
                MagneticFieldTesla = fieldLocal,
            });
        }

        private float NextGaussian()
        {
            double u1 = 1.0 - _rng.NextDouble();
            double u2 = 1.0 - _rng.NextDouble();
            return (float)(Math.Sqrt(-2.0 * Math.Log(u1)) * Math.Sin(2.0 * Math.PI * u2));
        }
    }
}
