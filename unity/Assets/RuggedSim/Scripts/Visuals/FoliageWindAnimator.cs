using UnityEngine;
using RuggedSim.Fog;

namespace RuggedSim.Visuals
{
    /// <summary>
    /// Subtle, wind-coupled canopy/bush sway applied strictly to the Visual child
    /// of vegetation prefabs so trunk CapsuleColliders remain completely stationary.
    /// </summary>
    public class FoliageWindAnimator : MonoBehaviour
    {
        [Tooltip("Maximum sway angle in degrees at moderate wind (~3 m/s).")]
        public float baseAmplitudeDeg = 1.1f;

        [Tooltip("Base oscillation frequency (Hz).")]
        public float frequencyHz = 0.28f;

        private const float MaxWindDistSq = 45f * 45f;
        private const float MidWindDistSq = 22f * 22f;

        private Quaternion _baseLocalRot;
        private Transform _parent;
        private bool _hasParent;
        private Vector3 _worldPos;
        private float _phase;
        private float _freqScale;
        private int _parity;

        private static FogPlumeModel _cachedFog;
        private static Camera _cachedCam;
        private static int _cachedFrame = -1;
        private static Vector3 _frameTiltAxis = Vector3.forward;
        private static float _frameWindScale = 1f;
        private static bool _frameHasCam;
        private static Vector3 _frameCamPos;

        private void Awake()
        {
            _baseLocalRot = transform.localRotation;
            _parent = transform.parent;
            _hasParent = _parent != null;
            _worldPos = transform.position;
            float hash = Mathf.Abs(Mathf.Sin(_worldPos.x * 12.9898f + _worldPos.z * 78.233f) * 43758.5453f);
            _phase = (hash - Mathf.Floor(hash)) * Mathf.PI * 2f;
            _freqScale = 0.80f + 0.40f * ((hash * 3.17f) - Mathf.Floor(hash * 3.17f));
            _parity = Mathf.FloorToInt(hash * 100f) & 1;
        }

        private static void UpdateFrameCache()
        {
            if (Time.frameCount == _cachedFrame)
                return;
            _cachedFrame = Time.frameCount;

            if (_cachedFog == null)
                _cachedFog = FindFirstObjectByType<FogPlumeModel>();
            if (_cachedCam == null || !_cachedCam.isActiveAndEnabled)
                _cachedCam = Camera.main;

            _frameHasCam = _cachedCam != null;
            if (_frameHasCam)
                _frameCamPos = _cachedCam.transform.position;

            Vector3 wind = _cachedFog != null ? _cachedFog.EffectiveWindUnity : new Vector3(-2f, 0f, 0f);
            float windSpeed = new Vector2(wind.x, wind.z).magnitude;
            Vector3 windDir = windSpeed > 0.05f
                ? new Vector3(wind.x / windSpeed, 0f, wind.z / windSpeed)
                : Vector3.right;
            _frameTiltAxis = Vector3.Cross(Vector3.up, windDir).normalized;
            _frameWindScale = Mathf.Clamp(0.35f + windSpeed * 0.35f, 0.3f, 2.2f);
        }

        private void Update()
        {
            UpdateFrameCache();

            if (_frameHasCam)
            {
                float distSq = (_worldPos - _frameCamPos).sqrMagnitude;
                if (distSq > MaxWindDistSq)
                    return;
                if (distSq > MidWindDistSq && ((Time.frameCount + _parity) & 1) != 0)
                    return;
            }

            float ampDeg = baseAmplitudeDeg * _frameWindScale;
            float t = Time.time * frequencyHz * _freqScale * Mathf.PI * 2f + _phase;
            float gust = 0.65f * Mathf.Sin(t) + 0.35f * Mathf.Sin(t * 2.13f + 0.7f);

            Quaternion swayWorld = Quaternion.AngleAxis(gust * ampDeg, _frameTiltAxis);
            if (_hasParent)
            {
                Quaternion localSway = Quaternion.Inverse(_parent.rotation) * swayWorld * _parent.rotation;
                transform.localRotation = localSway * _baseLocalRot;
            }
            else
            {
                transform.localRotation = swayWorld * _baseLocalRot;
            }
        }
    }
}
