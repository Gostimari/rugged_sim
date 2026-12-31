using UnityEngine;
using RuggedSim.Core;
using RuggedSim.ROS;

namespace RuggedSim.Physics
{
    /// <summary>
    /// Port of gz::sim::systems::TrackedVehicle + gz::sim::systems::OdometryPublisher.
    /// Converts /cmd_vel (geometry_msgs/Twist) into left/right TrackContactSurface
    /// velocities and world-space center of rotation, and publishes /odom and
    /// /odom_ground_truth at 30 Hz.
    /// </summary>
    public class TrackedVehicleDrive : MonoBehaviour
    {
        public enum RobotPreset { Custom, VL400, Bunker }

        [Header("Preset")]
        public RobotPreset preset = RobotPreset.Bunker;

        [Header("Tracked Geometry")]
        [Tooltip("VL400: 1.66 m | Bunker: 0.449 m")]
        public float tracksSeparation = 0.449f;
        [Tooltip("VL400: 0.92 m | Bunker: 0.30 m")]
        public float tracksHeight = 0.30f;
        public float steeringEfficiency = 0.5f;
        [Tooltip("VL400: 2.0 m/s | Bunker: 1.5 m/s")]
        public float maxTrackSpeed = 1.5f;

        [Header("References")]
        public Rigidbody chassisBody;
        public TrackContactSurface leftTrack;
        public TrackContactSurface rightTrack;
        public MonoBehaviour transportBehaviour;

        [Header("Odometry Publishing")]
        public string odomTopic = "/odom";
        public string groundTruthOdomTopic = "/odom_ground_truth";
        public string odomFrameId = "odom";
        public string childFrameId = "base_link";
        public float odomPublishRateHz = 30.0f;

        private IRosTransport _transport;
        private float _cmdLinearX;
        private float _cmdAngularZ;
        private double _lastOdomPublishTime = -1.0;
        private bool _loggedFirstCmd;

        public float LeftCommandVelocity { get; private set; }
        public float RightCommandVelocity { get; private set; }

        private void Awake()
        {
            ApplyPresetIfNeeded();
            if (chassisBody == null)
                chassisBody = GetComponent<Rigidbody>();
            _transport = transportBehaviour as IRosTransport;
        }

        private void OnEnable()
        {
            if (_transport == null && transportBehaviour != null)
                _transport = transportBehaviour as IRosTransport;
            if (_transport != null)
                _transport.OnCmdVelReceived += HandleCmdVel;
        }

        private void OnDisable()
        {
            if (_transport != null)
                _transport.OnCmdVelReceived -= HandleCmdVel;
        }

        public void SetTransport(IRosTransport transport)
        {
            if (_transport != null)
                _transport.OnCmdVelReceived -= HandleCmdVel;
            _transport = transport;
            if (_transport != null && isActiveAndEnabled)
                _transport.OnCmdVelReceived += HandleCmdVel;
        }

        public void ApplyPresetIfNeeded()
        {
            if (preset == RobotPreset.VL400)
            {
                tracksSeparation = 1.66f;
                tracksHeight = 0.92f;
                steeringEfficiency = 0.5f;
                maxTrackSpeed = 2.0f;
            }
            else if (preset == RobotPreset.Bunker)
            {
                tracksSeparation = 0.449f;
                tracksHeight = 0.30f;
                steeringEfficiency = 0.5f;
                maxTrackSpeed = 1.5f;
            }

            if (leftTrack != null)
            {
                leftTrack.minVelocity = -maxTrackSpeed;
                leftTrack.maxVelocity = maxTrackSpeed;
            }
            if (rightTrack != null)
            {
                rightTrack.minVelocity = -maxTrackSpeed;
                rightTrack.maxVelocity = maxTrackSpeed;
            }
        }

        private void HandleCmdVel(TwistCmd twist)
        {
            _cmdLinearX = twist.LinearRos.x;
            _cmdAngularZ = twist.AngularRos.z;
            if (!_loggedFirstCmd && (Mathf.Abs(_cmdLinearX) > 1e-4f || Mathf.Abs(_cmdAngularZ) > 1e-4f))
            {
                _loggedFirstCmd = true;
                Debug.Log($"[TrackedVehicleDrive] First nonzero /cmd_vel received: lin.x={_cmdLinearX:F3}, ang.z={_cmdAngularZ:F3}");
            }
        }

        private void FixedUpdate()
        {
            float simTime = SimClockManager.Instance != null
                ? (float)SimClockManager.Instance.SimTimeSeconds
                : Time.fixedTime;

            float effSep = tracksSeparation / Mathf.Max(0.01f, steeringEfficiency);
            float vL = _cmdLinearX - 0.5f * _cmdAngularZ * effSep;
            float vR = _cmdLinearX + 0.5f * _cmdAngularZ * effSep;

            // Preserve turn ratio when saturating track speeds
            float maxAbs = Mathf.Max(Mathf.Abs(vL), Mathf.Abs(vR));
            if (maxAbs > maxTrackSpeed && maxAbs > 1e-6f)
            {
                float scale = maxTrackSpeed / maxAbs;
                vL *= scale;
                vR *= scale;
            }

            LeftCommandVelocity = vL;
            RightCommandVelocity = vR;

            if (chassisBody != null && (Mathf.Abs(vL) > 1e-4f || Mathf.Abs(vR) > 1e-4f))
            {
                chassisBody.WakeUp();
            }

            bool isTurning = Mathf.Abs(_cmdAngularZ) > 1e-4f;
            Vector3 corWorld = Vector3.zero;
            if (isTurning)
            {
                // ROS +Y (left) maps to Unity -X (left).
                float turnRadiusRosY = _cmdLinearX / _cmdAngularZ;
                Vector3 corLocalUnity = RosCoordinateConversion.RosToUnityPosition(new Vector3(0f, turnRadiusRosY, 0f));
                corWorld = transform.TransformPoint(corLocalUnity);
            }

            if (leftTrack != null)
            {
                leftTrack.SetVelocityCommand(vL, simTime);
                if (isTurning) leftTrack.SetCenterOfRotationUnity(corWorld);
                else leftTrack.ClearCenterOfRotation();
                leftTrack.StepLimits(Time.fixedDeltaTime, simTime);
            }

            if (rightTrack != null)
            {
                rightTrack.SetVelocityCommand(vR, simTime);
                if (isTurning) rightTrack.SetCenterOfRotationUnity(corWorld);
                else rightTrack.ClearCenterOfRotation();
                rightTrack.StepLimits(Time.fixedDeltaTime, simTime);
            }

            MaybePublishOdometry();
        }

        private void MaybePublishOdometry()
        {
            if (_transport == null || chassisBody == null || odomPublishRateHz <= 0f)
                return;

            double simTime = SimClockManager.Instance != null
                ? SimClockManager.Instance.SimTimeSeconds
                : Time.fixedTimeAsDouble;

            double period = 1.0 / odomPublishRateHz;
            if (_lastOdomPublishTime >= 0.0 && (simTime - _lastOdomPublishTime) < period - 1e-6)
                return;
            _lastOdomPublishTime = simTime;

            RosTime stamp = SimClockManager.Instance != null
                ? SimClockManager.Instance.CurrentRosTime
                : RosTime.FromSeconds(simTime);

            Vector3 posRos = RosCoordinateConversion.UnityToRosPosition(chassisBody.position);
            Quaternion rotRos = RosCoordinateConversion.UnityToRosRotation(chassisBody.rotation);
            Vector3 worldLinVelRos = RosCoordinateConversion.UnityToRosLinearVelocity(chassisBody.linearVelocity);
            Vector3 worldAngVelRos = RosCoordinateConversion.UnityToRosAngularVelocity(chassisBody.angularVelocity);

            // ROS nav_msgs/Odometry twist is expressed in child_frame_id
            Quaternion invRot = Quaternion.Inverse(rotRos);
            OdometrySample gtSample = new OdometrySample
            {
                Stamp = stamp,
                FrameId = odomFrameId,
                ChildFrameId = childFrameId,
                PositionRos = posRos,
                OrientationRos = rotRos,
                LinearVelocityRos = invRot * worldLinVelRos,
                AngularVelocityRos = invRot * worldAngVelRos,
            };

            _transport.PublishOdometry(odomTopic, gtSample);
            _transport.PublishOdometry(groundTruthOdomTopic, gtSample);
            _transport.PublishTf(stamp, odomFrameId, childFrameId, posRos, rotRos);
        }
    }
}
