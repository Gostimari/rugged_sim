using System.Collections.Generic;
using Unity.Collections;
using UnityEngine;

namespace RuggedSim.Physics
{
    /// <summary>
    /// Unity PhysX port of rugged_sim::systems::TrackController (src/track_controller/TrackController.cc).
    /// Implements the Pecka et al. (IROS 2017) moving-contact-surface model using
    /// Physics.ContactModifyEvent (ModifiableContactPair.SetTargetVelocity).
    ///
    /// Preserves the crucial rugged_sim zero-velocity bypass: when the commanded
    /// velocity is zero, contacts are left completely untouched so triangle-mesh
    /// normal variation does not induce broadband IMU vibration at rest.
    /// </summary>
    public class TrackContactSurface : MonoBehaviour
    {
        [Header("Track Identity")]
        public string linkName = "track_left_wheel_link";
        public Collider[] trackColliders;
        public Rigidbody trackBody;

        [Header("Motion Limits (m/s, m/s^2, m/s^3)")]
        public float minVelocity = -2.0f;
        public float maxVelocity = 2.0f;
        public bool limitAcceleration = false;
        public float minAcceleration = -5.0f;
        public float maxAcceleration = 5.0f;
        public bool limitJerk = false;
        public float minJerk = -50.0f;
        public float maxJerk = 50.0f;

        [Header("Orientation & Sign")]
        [Tooltip("Additional orientation offset so local +Z is track forward and +X is track right.")]
        public Vector3 trackOrientationEulerDeg = Vector3.zero;
        public bool invertTargetVelocitySign = false;

        [Header("Runtime State (Read-Only)")]
        [SerializeField] private float _commandedVelocity;
        [SerializeField] private float _limitedVelocity;
        [SerializeField] private float _integratedPosition;

        private float _prevVelocity;
        private float _prevPrevVelocity;
        private float _lastCommandTime = -1e9f;
        public float maxCommandAgeSeconds = float.PositiveInfinity;

        private Vector3 _centerOfRotationUnity = new Vector3(float.PositiveInfinity, float.PositiveInfinity, float.PositiveInfinity);
        private readonly HashSet<int> _colliderInstanceIds = new HashSet<int>();
        private readonly object _cmdLock = new object();
        private bool _loggedFirstModify;

        // Cached in FixedUpdate so the ContactModifyEvent callback reads stable transforms
        private Vector3 _cachedRightWorld;
        private Vector3 _cachedBodyCenterWorld;
        private Quaternion _cachedOrientationOffset = Quaternion.identity;

        public float LimitedVelocity => _limitedVelocity;
        public float IntegratedPosition => _integratedPosition;

        private void OnEnable()
        {
            RefreshColliderRegistry();
            UnityEngine.Physics.ContactModifyEvent += OnContactModify;
        }

        private void OnDisable()
        {
            UnityEngine.Physics.ContactModifyEvent -= OnContactModify;
        }

        public void RefreshColliderRegistry()
        {
            _colliderInstanceIds.Clear();
            if (trackBody == null)
            {
                trackBody = GetComponentInParent<Rigidbody>();
            }
            if (trackColliders == null || trackColliders.Length == 0)
            {
                trackColliders = GetComponentsInChildren<Collider>();
            }
            if (trackColliders == null)
                return;

            foreach (var col in trackColliders)
            {
                if (col == null) continue;
                col.hasModifiableContacts = true;
                _colliderInstanceIds.Add(col.GetInstanceID());
            }
        }

        public void SetVelocityCommand(float velocityMps, float simTime)
        {
            lock (_cmdLock)
            {
                _commandedVelocity = velocityMps;
                _lastCommandTime = simTime;
            }
        }

        public void SetCenterOfRotationUnity(Vector3 corWorld)
        {
            lock (_cmdLock)
            {
                _centerOfRotationUnity = corWorld;
            }
        }

        public void ClearCenterOfRotation()
        {
            lock (_cmdLock)
            {
                _centerOfRotationUnity = new Vector3(float.PositiveInfinity, float.PositiveInfinity, float.PositiveInfinity);
            }
        }

        public void StepLimits(float dt, float simTime)
        {
            if (dt <= 1e-7f)
                return;

            float desired;
            float cmdAge;
            lock (_cmdLock)
            {
                desired = _commandedVelocity;
                cmdAge = simTime - _lastCommandTime;
            }

            if (float.IsFinite(maxCommandAgeSeconds) && cmdAge > maxCommandAgeSeconds)
            {
                desired = 0f;
            }

            float v = Mathf.Clamp(desired, minVelocity, maxVelocity);

            if (limitAcceleration)
            {
                float a = (v - _prevVelocity) / dt;
                a = Mathf.Clamp(a, minAcceleration, maxAcceleration);
                v = _prevVelocity + a * dt;
            }

            if (limitJerk)
            {
                float prevA = (_prevVelocity - _prevPrevVelocity) / dt;
                float a = (v - _prevVelocity) / dt;
                float j = (a - prevA) / dt;
                j = Mathf.Clamp(j, minJerk, maxJerk);
                a = prevA + j * dt;
                v = _prevVelocity + a * dt;
            }

            _prevPrevVelocity = _prevVelocity;
            _prevVelocity = v;
            _limitedVelocity = v;
            _integratedPosition += v * dt;

            _cachedOrientationOffset = Quaternion.Euler(trackOrientationEulerDeg);
            Quaternion trackRot = transform.rotation * _cachedOrientationOffset;
            _cachedRightWorld = trackRot * Vector3.right;
            _cachedBodyCenterWorld = trackBody != null ? trackBody.worldCenterOfMass : transform.position;
        }

        private void OnContactModify(PhysicsScene scene, NativeArray<ModifiableContactPair> pairs)
        {
            // Rugged_sim modification: leave contacts completely untouched at zero velocity
            // so standing tracks behave as plain friction contacts without IMU jitter.
            float speed = _limitedVelocity;
            if (Mathf.Abs(speed) < 1e-6f)
                return;

            Vector3 cor;
            lock (_cmdLock)
            {
                cor = _centerOfRotationUnity;
            }
            bool hasFiniteCor = float.IsFinite(cor.x) && float.IsFinite(cor.y) && float.IsFinite(cor.z);

            for (int p = 0; p < pairs.Length; p++)
            {
                ModifiableContactPair pair = pairs[p];
                bool isTrackA = _colliderInstanceIds.Contains(pair.colliderInstanceID);
                bool isTrackB = _colliderInstanceIds.Contains(pair.otherColliderInstanceID);
                if (!isTrackA && !isTrackB)
                    continue;

                float bodySign = isTrackA ? 1f : -1f;
                if (invertTargetVelocitySign)
                    bodySign = -bodySign;

                int count = pair.contactCount;
                for (int i = 0; i < count; i++)
                {
                    Vector3 point = pair.GetPoint(i);
                    Vector3 normal = pair.GetNormal(i);
                    if (normal.sqrMagnitude < 1e-10f)
                        continue;
                    normal.Normalize();

                    // Ensure normal points toward the track body center (matching TrackController.cc).
                    if (Vector3.Dot(normal, _cachedBodyCenterWorld - point) < 0f)
                    {
                        normal = -normal;
                    }

                    // Unity left-handed rule: right x up = forward (+Z).
                    Vector3 beltDir = Vector3.Cross(_cachedRightWorld, normal);
                    if (beltDir.sqrMagnitude < 1e-10f)
                        continue;
                    beltDir.Normalize();

                    Vector3 tangentDir;
                    if (hasFiniteCor)
                    {
                        Vector3 corToContact = point - cor;
                        if (corToContact.sqrMagnitude > 1e-8f)
                        {
                            corToContact.Normalize();
                            tangentDir = Vector3.Cross(corToContact, normal);
                            if (tangentDir.sqrMagnitude > 1e-10f)
                            {
                                tangentDir.Normalize();
                                if (Vector3.Dot(tangentDir, beltDir) < 0f)
                                    tangentDir = -tangentDir;
                            }
                            else
                            {
                                tangentDir = beltDir;
                            }
                        }
                        else
                        {
                            tangentDir = beltDir;
                        }
                    }
                    else
                    {
                        tangentDir = beltDir;
                    }

                    // Set target contact velocity for the moving belt surface relative to ground.
                    Vector3 targetVel = tangentDir * (speed * bodySign);
                    pair.SetTargetVelocity(i, targetVel);
                    if (!_loggedFirstModify)
                    {
                        _loggedFirstModify = true;
                        Debug.Log($"[TrackContactSurface:{linkName}] ContactModify firing: isTrackA={isTrackA}, contacts={count}, speed={speed:F3}, targetVel={targetVel}");
                    }
                }

                pairs[p] = pair;
            }
        }
    }
}
