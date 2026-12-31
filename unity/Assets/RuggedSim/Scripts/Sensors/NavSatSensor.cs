using System;
using UnityEngine;
using RuggedSim.Core;
using RuggedSim.ROS;

namespace RuggedSim.Sensors
{
    /// <summary>
    /// 10 Hz WGS84 NavSatFix sensor converting local ENU coordinates to
    /// lat/lon/alt anchored at the world spherical_coordinates origin.
    /// </summary>
    public class NavSatSensor : MonoBehaviour
    {
        public string topic = "/fix";
        public string frameId = "gps";
        public float updateRateHz = 10.0f;

        [Header("WGS84 Origin (matches worlds/*.world)")]
        public double originLatitudeDeg = 40.191740;
        public double originLongitudeDeg = -8.415919;
        public double originAltitudeM = 0.0;

        public MonoBehaviour transportBehaviour;

        private const double Wgs84SemiMajorM = 6378137.0;
        private const double Wgs84Flattening = 1.0 / 298.257223563;
        private const double Wgs84E2 = Wgs84Flattening * (2.0 - Wgs84Flattening);

        private IRosTransport _transport;
        private double _lastPublishTime = -1.0;

        private void Awake()
        {
            _transport = transportBehaviour as IRosTransport;
        }

        public void SetTransport(IRosTransport transport) => _transport = transport;

        public void SetOrigin(double latDeg, double lonDeg, double altM)
        {
            originLatitudeDeg = latDeg;
            originLongitudeDeg = lonDeg;
            originAltitudeM = altM;
        }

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

            Vector3 enu = RosCoordinateConversion.UnityToRosPosition(transform.position);

            double latRad = originLatitudeDeg * Math.PI / 180.0;
            double sinLat = Math.Sin(latRad);
            double cosLat = Math.Cos(latRad);
            double denom = Math.Sqrt(1.0 - Wgs84E2 * sinLat * sinLat);
            double nRadius = Wgs84SemiMajorM / denom;
            double mRadius = Wgs84SemiMajorM * (1.0 - Wgs84E2) / (denom * denom * denom);

            double latDeg = originLatitudeDeg + (enu.y / (mRadius + originAltitudeM)) * (180.0 / Math.PI);
            double lonDeg = originLongitudeDeg + (enu.x / ((nRadius + originAltitudeM) * cosLat)) * (180.0 / Math.PI);
            double altM = originAltitudeM + enu.z;

            _transport.PublishNavSatFix(topic, new NavSatFixSample
            {
                Stamp = SimClockManager.Instance != null
                    ? SimClockManager.Instance.CurrentRosTime
                    : RosTime.FromSeconds(simTime),
                FrameId = frameId,
                LatitudeDeg = latDeg,
                LongitudeDeg = lonDeg,
                AltitudeM = altM,
                Status = 0, // STATUS_FIX
            });
        }
    }
}
