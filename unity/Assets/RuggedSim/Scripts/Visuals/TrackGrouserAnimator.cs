using System;
using System.Collections.Generic;
using System.Globalization;
using UnityEngine;
using RuggedSim.Core;
using RuggedSim.Physics;
using RuggedSim.ROS;

namespace RuggedSim.Visuals
{
    /// <summary>
    /// Kinematic Unity port of vl400::systems::TrackVisual (src/track_visual/TrackVisual.cc).
    /// Animates grouser Transforms purely kinematically (no physics joints) along
    /// either a wheel-circle convex hull (VL400) or an explicit polygon (Bunker bk_loop_poly),
    /// using the exact fixed external-tangent solver and 2048-sample arc-length table.
    /// Also publishes matching track_anim_{left,right}_{arm,slide}_j_{i} states to /joint_states.
    /// </summary>
    public class TrackGrouserAnimator : MonoBehaviour
    {
        public enum LoopMode { CircleHull, ExplicitPolygon }

        [Serializable]
        public struct BeltCircle
        {
            public float x;
            public float z;
            public float r;

            public BeltCircle(float x, float z, float r)
            {
                this.x = x;
                this.z = z;
                this.r = r;
            }
        }

        [Header("Loop Geometry (URDF Track Link Frame: x fwd, z up)")]
        public LoopMode loopMode = LoopMode.ExplicitPolygon;
        public float beltOffset = 0.0f;
        public int plateCount = 12;
        public bool overridePolarCenter = true;
        public Vector2 explicitCenterXZ = new Vector2(0.2639f, 0.0957f);

        [Tooltip("Used when loopMode == CircleHull (VL400 defaults).")]
        public BeltCircle[] circles = new BeltCircle[]
        {
            new BeltCircle(0.555f, 0.501f, 0.46f),
            new BeltCircle(1.005f, 0.501f, 0.46f),
            new BeltCircle(1.755f, 0.25f, 0.21f),
        };

        [TextArea(2, 4)]
        [Tooltip("Used when loopMode == ExplicitPolygon (Bunker bk_loop_poly from urdf/bunker.xacro).")]
        public string polygonXZ =
            "-0.0833,0.1202 -0.0821,0.1023 -0.0778,0.0876 -0.0684,0.0683 -0.0126,-0.0221 " +
            "-0.0001,-0.0385 0.0111,-0.0467 0.0187,-0.0509 0.0330,-0.0560 0.4303,-0.0586 " +
            "0.4519,-0.0560 0.4645,-0.0504 0.4728,-0.0443 0.4819,-0.0356 0.5995,0.1475 " +
            "0.6084,0.1654 0.6112,0.1865 0.6079,0.2066 0.6011,0.2220 0.5975,0.2281 " +
            "0.5876,0.2388 0.5707,0.2493 0.5560,0.2545 0.5380,0.2568 0.5150,0.2575 " +
            "0.1250,0.2578 0.1000,0.2579 0.0880,0.2572 0.0800,0.2558 0.0751,0.2526 " +
            "-0.0462,0.1837 -0.0583,0.1753 -0.0686,0.1627 -0.0795,0.1409 -0.0826,0.1263";

        [Header("Grouser Visual Settings")]
        public float grouserRadius = 0.006f;
        public float grouserLength = 0.114f;
        public float leftLateralOffsetY = 0.0f;
        public float rightLateralOffsetY = 0.0f;
        public Material grouserMaterial;
        public string[] extraZeroJoints = Array.Empty<string>();

        [Header("Track Sources")]
        public TrackContactSurface leftTrack;
        public TrackContactSurface rightTrack;
        public Transform leftTrackVisualRoot;
        public Transform rightTrackVisualRoot;
        public string leftPrefix = "track_anim_left";
        public string rightPrefix = "track_anim_right";

        [Header("Optional Road Wheel Spin Visuals")]
        public Transform[] leftSpinWheels;
        public Transform[] rightSpinWheels;
        public float[] wheelRadii;

        [Header("Joint States Publishing")]
        public MonoBehaviour transportBehaviour;
        public float jointStatePublishRateHz = 30.0f;

        private const int TableSamples = 2048;
        private double _loopLength;
        private double _pitch;
        private Vector2 _centerXZ;
        private double[] _psiTab;
        private double[] _rTab;

        private Transform[] _leftPlates;
        private Transform[] _rightPlates;
        private double _leftPhase;
        private double _rightPhase;
        private double[] _leftArmAngles;
        private double[] _leftSlideDists;
        private double[] _rightArmAngles;
        private double[] _rightSlideDists;

        private IRosTransport _transport;
        private string[] _jointNames;
        private double[] _jointPositions;
        private double _lastPublishTime = -1.0;

        private void Start()
        {
            _transport = transportBehaviour as IRosTransport;
            BuildGeometryTables();
            SpawnGrouserTransforms();
            InitJointStateArrays();
        }

        public void SetTransport(IRosTransport transport)
        {
            _transport = transport;
        }

        private void Update()
        {
            float dt = Time.deltaTime;
            float vL = leftTrack != null ? leftTrack.LimitedVelocity : 0f;
            float vR = rightTrack != null ? rightTrack.LimitedVelocity : 0f;
            _leftPhase += vL * dt;
            _rightPhase += vR * dt;

            UpdateTrackPlates(_leftPhase, _leftPlates, _leftArmAngles, _leftSlideDists, leftLateralOffsetY);
            UpdateTrackPlates(_rightPhase, _rightPlates, _rightArmAngles, _rightSlideDists, rightLateralOffsetY);
            SpinRoadWheels(leftSpinWheels, vL, dt);
            SpinRoadWheels(rightSpinWheels, vR, dt);
            MaybePublishJointStates();
        }

        private void SpinRoadWheels(Transform[] wheels, float linearVel, float dt)
        {
            if (wheels == null || wheels.Length == 0 || Mathf.Abs(linearVel) < 1e-5f)
                return;

            for (int i = 0; i < wheels.Length; i++)
            {
                Transform w = wheels[i];
                if (w == null) continue;
                float r = (wheelRadii != null && i < wheelRadii.Length && wheelRadii[i] > 1e-3f)
                    ? wheelRadii[i]
                    : 0.45f;
                // Forward in Unity is +Z; positive rotation around local +X rolls top toward +Z.
                float deg = (linearVel / r) * Mathf.Rad2Deg * dt;
                w.Rotate(Vector3.right, deg, Space.Self);
            }
        }

        private void BuildGeometryTables()
        {
            List<Vector2> pts;
            float cx = 0f, cz = 0f;

            if (loopMode == LoopMode.ExplicitPolygon && TryParsePolygon(polygonXZ, out List<Vector2> polyPts))
            {
                NormalizeWinding(polyPts);
                foreach (var p in polyPts) { cx += p.x; cz += p.y; }
                cx /= polyPts.Count;
                cz /= polyPts.Count;
                pts = OffsetLoop(polyPts, beltOffset);
            }
            else
            {
                var inflated = new List<BeltCircle>(circles.Length);
                foreach (var c in circles)
                {
                    inflated.Add(new BeltCircle(c.x, c.z, c.r + beltOffset));
                    cx += c.x;
                    cz += c.z;
                }
                if (inflated.Count > 0)
                {
                    cx /= inflated.Count;
                    cz /= inflated.Count;
                }
                pts = BuildCircleHullPolygon(inflated, 32);
            }

            if (overridePolarCenter)
            {
                cx = explicitCenterXZ.x;
                cz = explicitCenterXZ.y;
            }
            _centerXZ = new Vector2(cx, cz);

            if (pts.Count < 3)
            {
                Debug.LogError("[TrackGrouserAnimator] Failed to construct valid belt loop polygon.");
                return;
            }

            int n = pts.Count;
            double[] cum = new double[n];
            double total = 0.0;
            for (int i = 0; i < n; i++)
            {
                Vector2 p = pts[i];
                Vector2 q = pts[(i + 1) % n];
                total += Math.Sqrt((q.x - p.x) * (q.x - p.x) + (q.y - p.y) * (q.y - p.y));
                cum[i] = total;
            }
            _loopLength = total;
            _pitch = _loopLength / Math.Max(1, plateCount);

            _psiTab = new double[TableSamples];
            _rTab = new double[TableSamples];

            double[] psiRaw = new double[n];
            double prev = 0.0;
            for (int i = 0; i < n; i++)
            {
                double psi = Math.Atan2(-(pts[i].y - cz), pts[i].x - cx);
                if (i > 0)
                {
                    double d = Mod(psi - prev, 2.0 * Math.PI);
                    if (d > Math.PI) d -= 2.0 * Math.PI;
                    psi = prev + d;
                }
                psiRaw[i] = psi;
                prev = psi;
            }

            int seg = 0;
            for (int k = 0; k < TableSamples; k++)
            {
                double u = total * k / TableSamples;
                while (seg + 1 < n && cum[seg] < u) seg++;
                double segStart = seg == 0 ? 0.0 : cum[seg - 1];
                double segLen = cum[seg] - segStart;
                double frac = segLen > 1e-12 ? Math.Clamp((u - segStart) / segLen, 0.0, 1.0) : 0.0;

                Vector2 p = pts[seg];
                Vector2 q = pts[(seg + 1) % n];
                double px = p.x + frac * (q.x - p.x);
                double pz = p.y + frac * (q.y - p.y);

                double psi = Math.Atan2(-(pz - cz), px - cx);
                double nextRaw = psiRaw[(seg + 1) % n] + ((seg + 1 == n) ? 2.0 * Math.PI : 0.0);
                double refPsi = psiRaw[seg] + frac * (nextRaw - psiRaw[seg]);
                double d = Mod(psi - refPsi + Math.PI, 2.0 * Math.PI) - Math.PI;
                _psiTab[k] = refPsi + d;
                _rTab[k] = Math.Sqrt((px - cx) * (px - cx) + (pz - cz) * (pz - cz));
            }
        }

        private void SpawnGrouserTransforms()
        {
            _leftArmAngles = new double[plateCount];
            _leftSlideDists = new double[plateCount];
            _rightArmAngles = new double[plateCount];
            _rightSlideDists = new double[plateCount];

            _leftPlates = CreatePlateSet(leftTrackVisualRoot, leftPrefix);
            _rightPlates = CreatePlateSet(rightTrackVisualRoot, rightPrefix);
        }

        private Transform[] CreatePlateSet(Transform parent, string prefix)
        {
            if (parent == null || plateCount <= 0)
                return Array.Empty<Transform>();

            Transform[] arr = new Transform[plateCount];
            for (int i = 0; i < plateCount; i++)
            {
                GameObject go = GameObject.CreatePrimitive(PrimitiveType.Cylinder);
                go.name = $"{prefix}_plate_{i}";
                go.layer = 2; // Ignore Raycast so LiDAR/depth never self-hit grousers while RGB & Main Camera render them
                go.transform.SetParent(parent, false);
                // Destroy default collider: grousers are visual-only
                Collider col = go.GetComponent<Collider>();
                if (col != null) Destroy(col);
                // Unity cylinder height is along local Y; orient along X (lateral axis)
                go.transform.localScale = new Vector3(grouserRadius * 2f, grouserLength * 0.5f, grouserRadius * 2f);
                if (grouserMaterial != null)
                {
                    Renderer r = go.GetComponent<Renderer>();
                    if (r != null) r.sharedMaterial = grouserMaterial;
                }
                arr[i] = go.transform;
            }
            return arr;
        }

        private void UpdateTrackPlates(double phase, Transform[] plates, double[] armOut, double[] slideOut, float yOff)
        {
            if (_loopLength <= 1e-6 || _psiTab == null || plates == null)
                return;

            for (int i = 0; i < plateCount; i++)
            {
                double u = Mod(phase + i * _pitch, _loopLength);
                double fIdx = (u / _loopLength) * TableSamples;
                int k0 = (int)Math.Floor(fIdx) % TableSamples;
                int k1 = (k0 + 1) % TableSamples;
                double frac = fIdx - Math.Floor(fIdx);

                double psi0 = _psiTab[k0];
                double psi1 = _psiTab[k1] + (k1 == 0 ? 2.0 * Math.PI : 0.0);
                double psi = psi0 + (psi1 - psi0) * frac;
                double r = _rTab[k0] + (_rTab[k1] - _rTab[k0]) * frac;

                if (i < armOut.Length) armOut[i] = psi;
                if (i < slideOut.Length) slideOut[i] = r;

                if (i < plates.Length && plates[i] != null)
                {
                    float tx = _centerXZ.x + (float)(r * Math.Cos(psi));
                    float tz = _centerXZ.y - (float)(r * Math.Sin(psi));
                    plates[i].localPosition = RosCoordinateConversion.TrackXZToUnityLocal(tx, tz, yOff);
                    plates[i].localRotation = Quaternion.Euler(0f, 0f, 90f);
                }
            }
        }

        private void InitJointStateArrays()
        {
            int perSide = plateCount * 2;
            int extraCount = extraZeroJoints != null ? extraZeroJoints.Length : 0;
            _jointNames = new string[perSide * 2 + 2 + extraCount];
            _jointPositions = new double[_jointNames.Length];

            int idx = 0;
            _jointNames[idx++] = "track_left_wheel_joint";
            _jointNames[idx++] = "track_right_wheel_joint";
            for (int i = 0; i < plateCount; i++)
            {
                _jointNames[idx++] = $"{leftPrefix}_arm_j_{i}";
                _jointNames[idx++] = $"{leftPrefix}_slide_j_{i}";
            }
            for (int i = 0; i < plateCount; i++)
            {
                _jointNames[idx++] = $"{rightPrefix}_arm_j_{i}";
                _jointNames[idx++] = $"{rightPrefix}_slide_j_{i}";
            }
            for (int i = 0; i < extraCount; i++)
            {
                _jointNames[idx++] = extraZeroJoints[i];
                _jointPositions[idx - 1] = 0.0;
            }
        }

        private void MaybePublishJointStates()
        {
            if (_transport == null || _jointNames == null || jointStatePublishRateHz <= 0f)
                return;

            double simTime = SimClockManager.Instance != null
                ? SimClockManager.Instance.SimTimeSeconds
                : Time.timeAsDouble;

            if (_lastPublishTime >= 0.0 && (simTime - _lastPublishTime) < (1.0 / jointStatePublishRateHz) - 1e-6)
                return;
            _lastPublishTime = simTime;

            int idx = 2;
            for (int i = 0; i < plateCount; i++)
            {
                _jointPositions[idx++] = _leftArmAngles[i];
                _jointPositions[idx++] = _leftSlideDists[i];
            }
            for (int i = 0; i < plateCount; i++)
            {
                _jointPositions[idx++] = _rightArmAngles[i];
                _jointPositions[idx++] = _rightSlideDists[i];
            }

            _transport.PublishJointStates(new JointStateSample
            {
                Stamp = SimClockManager.Instance != null
                    ? SimClockManager.Instance.CurrentRosTime
                    : RosTime.FromSeconds(simTime),
                Names = _jointNames,
                Positions = _jointPositions,
                Velocities = Array.Empty<double>(),
                Efforts = Array.Empty<double>(),
            });
        }

        /// <summary>
        /// External tangent between two circles with the fixed sign u.n = (r_a - r_b) / d
        /// (matches src/track_visual/TrackVisual.cc CircleTangent).
        /// </summary>
        private static void CircleTangent(
            BeltCircle a, BeltCircle b, bool upper,
            out Vector2 pa, out Vector2 pb, out float nx, out float nz)
        {
            float dx = b.x - a.x;
            float dz = b.z - a.z;
            float d = Mathf.Sqrt(dx * dx + dz * dz);
            float k = (a.r - b.r) / d;
            float s = Mathf.Sqrt(Mathf.Max(1.0f - k * k, 0.0f));
            float dhx = dx / d;
            float dhz = dz / d;
            float n1x = k * dhx - s * dhz;
            float n1z = k * dhz + s * dhx;
            float n2x = k * dhx + s * dhz;
            float n2z = k * dhz - s * dhx;
            if (upper ? (n1z > n2z) : (n1z < n2z))
            {
                nx = n1x; nz = n1z;
            }
            else
            {
                nx = n2x; nz = n2z;
            }
            pa = new Vector2(a.x + a.r * nx, a.z + a.r * nz);
            pb = new Vector2(b.x + b.r * nx, b.z + b.r * nz);
        }

        private static List<Vector2> BuildCircleHullPolygon(List<BeltCircle> circles, int arcSamples)
        {
            var result = new List<Vector2>();
            if (circles.Count < 2)
                return result;

            var c = new List<BeltCircle>(circles);
            c.Sort((a, b) => a.x.CompareTo(b.x));

            List<int> BuildChain(bool upper)
            {
                var chain = new List<int>();
                for (int i = 0; i < c.Count; i++)
                {
                    while (chain.Count >= 2)
                    {
                        var a = c[chain[chain.Count - 2]];
                        var b = c[chain[chain.Count - 1]];
                        CircleTangent(a, c[i], upper, out Vector2 pa, out _, out float nx, out float nz);
                        float f = (b.x - pa.x) * nx + (b.z - pa.y) * nz;
                        if (f <= -b.r + 1e-6f) chain.RemoveAt(chain.Count - 1);
                        else break;
                    }
                    chain.Add(i);
                }
                return chain;
            }

            var lower = BuildChain(false);
            var upperChain = BuildChain(true);

            double angle = -0.5 * Math.PI;
            var right = c[lower[lower.Count - 1]];
            result.Add(new Vector2(right.x, right.z - right.r));

            void AppendArc(BeltCircle circ, double theta)
            {
                double target = theta;
                while (target > angle) target -= 2.0 * Math.PI;
                double span = angle - target;
                for (int k = 1; k <= arcSamples; k++)
                {
                    double a = angle - span * k / arcSamples;
                    result.Add(new Vector2(
                        circ.x + circ.r * (float)Math.Cos(a),
                        circ.z + circ.r * (float)Math.Sin(a)
                    ));
                }
                angle = target;
            }

            for (int k = lower.Count - 1; k > 0; k--)
            {
                CircleTangent(c[lower[k]], c[lower[k - 1]], false, out _, out Vector2 pb, out float nx, out float nz);
                AppendArc(c[lower[k]], Math.Atan2(nz, nx));
                result.Add(pb);
            }

            for (int k = 0; k + 1 < upperChain.Count; k++)
            {
                CircleTangent(c[upperChain[k]], c[upperChain[k + 1]], true, out _, out Vector2 pb, out float nx, out float nz);
                AppendArc(c[upperChain[k]], Math.Atan2(nz, nx));
                result.Add(pb);
            }

            AppendArc(c[upperChain[upperChain.Count - 1]], -0.5 * Math.PI - 2.0 * Math.PI);
            return result;
        }

        public static bool TryParsePolygon(string text, out List<Vector2> pts)
        {
            pts = new List<Vector2>();
            if (string.IsNullOrWhiteSpace(text))
                return false;

            string[] tokens = text.Split(new[] { ' ', '\t', '\r', '\n' }, StringSplitOptions.RemoveEmptyEntries);
            foreach (string tok in tokens)
            {
                string[] pair = tok.Split(',');
                if (pair.Length != 2) return false;
                if (!float.TryParse(pair[0], NumberStyles.Float, CultureInfo.InvariantCulture, out float x) ||
                    !float.TryParse(pair[1], NumberStyles.Float, CultureInfo.InvariantCulture, out float z))
                {
                    return false;
                }
                Vector2 v = new Vector2(x, z);
                if (pts.Count == 0 || Vector2.Distance(v, pts[pts.Count - 1]) >= 1e-6f)
                    pts.Add(v);
            }

            if (pts.Count >= 2 && Vector2.Distance(pts[0], pts[pts.Count - 1]) < 1e-6f)
                pts.RemoveAt(pts.Count - 1);

            return pts.Count >= 3;
        }

        private static void NormalizeWinding(List<Vector2> pts)
        {
            double area = 0.0;
            for (int i = 0; i < pts.Count; i++)
            {
                Vector2 a = pts[i];
                Vector2 b = pts[(i + 1) % pts.Count];
                area += a.x * b.y - b.x * a.y;
            }
            if (area > 0.0) pts.Reverse();
        }

        private static List<Vector2> OffsetLoop(List<Vector2> pts, float d)
        {
            var outPts = new List<Vector2>(pts);
            if (Mathf.Abs(d) < 1e-7f || pts.Count < 3)
                return outPts;

            for (int i = 0; i < pts.Count; i++)
            {
                Vector2 prev = pts[(i + pts.Count - 1) % pts.Count];
                Vector2 curr = pts[i];
                Vector2 next = pts[(i + 1) % pts.Count];

                Vector2 d1 = curr - prev;
                Vector2 d2 = next - curr;
                if (d1.sqrMagnitude < 1e-12f || d2.sqrMagnitude < 1e-12f) continue;
                d1.Normalize();
                d2.Normalize();

                Vector2 n = new Vector2(-d1.y - d2.y, d1.x + d2.x);
                if (n.sqrMagnitude < 1e-12f) continue;
                n.Normalize();
                outPts[i] = curr + d * n;
            }
            return outPts;
        }

        private static double Mod(double x, double m)
        {
            double r = x % m;
            return r < 0.0 ? r + m : r;
        }
    }
}
