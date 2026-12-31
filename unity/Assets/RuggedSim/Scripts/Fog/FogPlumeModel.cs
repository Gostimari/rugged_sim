using System;
using System.Runtime.InteropServices;
using UnityEngine;
using UnityEngine.Rendering;
using UnityEngine.VFX;
using RuggedSim.Core;
using RuggedSim.ROS;

namespace RuggedSim.Fog
{
    /// <summary>
    /// Unity port of fog_effect::FogLidarEffect plume kinematics and fire source
    /// (src/fog_effect/fog_lidar_effect.cc, models/Fog Generator/model.sdf).
    /// Computes the 20-node buoyant wind-bent plume centerline, precomputed local
    /// ellipsoid quadratic forms, and deterministic 32^3 noise lattice on CPU,
    /// then uploads them as GPU ComputeBuffers for FogRayMarch.compute.
    /// </summary>
    public class FogPlumeModel : MonoBehaviour
    {
        public const int PlumeNodes = 20;
        private const int NoiseGridDim = 32;

        [StructLayout(LayoutKind.Sequential)]
        public struct PlumeNodeGpu
        {
            public float CenterY;
            public float CenterZ;
            public float RadiusX;
            public float RadiusY;
            public float RadiusZ;
            public float Sigma;
            public float Qxx, Qxy, Qxz, Qyy, Qyz, Qzz;
        }

        [Header("Primary Emitter State (ROS Frame)")]
        public bool fogEnabled = false;
        public float emitterRate = 85.0f;
        public Vector3 emitterSizeRos = new Vector3(1.6f, 1.6f, 0.9f);
        public Vector3 emitterParticleSizeRos = new Vector3(1.30f, 1.30f, 1.30f);
        public float emitterLifetime = 1.40f;

        [Header("Analytical Plume Params (from models/Fog Generator/model.sdf)")]
        public float sigmaScale = 0.075f;
        public float coreFraction = 0.50f;
        public float volumeScale = 1.0f;
        public float backscatterIntensity = -1.0f;
        public float minTransmission = 0.03f;
        public float turbulence = 0.90f;
        public float noiseScale = 1.25f;
        public bool coherentSmoke = true;
        public float coherentTauThreshold = 0.24f;
        public bool dualReturn = true;
        public float secondReturnTauScale = 1.25f;
        public bool realisticSmokeIntensity = true;
        public float minScatterRange = 0.0f;
        public Vector3 extraNoiseWindRos = new Vector3(0.0f, 0.3f, 0.0f);

        [Header("Wind & Buoyancy (ROS World Frame, m/s)")]
        public Vector3 ambientWindRos = new Vector3(0.0f, 2.0f, 0.0f);
        public float windSlewTau = 1.5f;
        public float buoyancySpeed = 0.35f;
        public float buoyancyResidual = 0.02f;
        public float buoyancyTau = 1.4f;
        public float windCouplingTau = 2.0f;
        public float initialWindFrac = 0.10f;
        public float plumeLifetime = 9.5f;
        public float plumeSpread = 0.18f;
        public float verticalSpreadRatio = 0.60f;
        public float turbulentDiffusion = 0.22f;
        public float axialDiffusion = 0.12f;
        public float meanderAmplitude = 0.18f;
        public float meanderPeriod = 0.20f;
        public float axialDilution = 0.55f;

        [Header("Visuals & Fire Source")]
        public VisualEffect vfxSmoke;
        public Transform wildfireBaseRoot;
        public Renderer[] glowingCoalRenderers;
        public ParticleSystem[] smokeStageParticles;
        public ParticleSystem smokeParticles;
        public ParticleSystem fireParticles;
        public ParticleSystem fireCoreParticles;
        public ParticleSystem fireOuterParticles;
        public ParticleSystem emberSparksParticles;
        public ParticleSystem fireSootParticles;
        public Light fireLight;
        public Light fireFillLight;
        public float fireIntensity = 16.5f;
        public float fireFillIntensity = 5.5f;
        public float fireFlicker = 0.35f;

        [Header("ROS Transport")]
        public MonoBehaviour transportBehaviour;

        private IRosTransport _transport;
        private Vector3 _targetWindRos;
        private Vector3 _effectiveWindRos;
        private float _activeMinAge;
        private float _activeMaxAge;
        private double _lastUpdateSimT = -1.0;
        private bool _baseGrounded;
        private float _groundedLocalY = -2.5f;
        private int _startupFrames;
        private MaterialPropertyBlock _coalMpb;
        private static readonly int EmissionColorId = Shader.PropertyToID("_EmissionColor");

        private static readonly float[] StageAgeFracs = { 0.04f, 0.16f, 0.32f, 0.50f, 0.68f, 0.85f };
        private static readonly float[] StageBaseRates = { 10f, 12f, 10f, 9f, 7f, 5f };

        public Vector3 EffectiveWindUnity => RosCoordinateConversion.RosToUnityDirection(_effectiveWindRos);

        private PlumeNodeGpu[] _nodes = new PlumeNodeGpu[PlumeNodes];
        private readonly Vector3[] _centersLocal = new Vector3[PlumeNodes];
        private bool _wasActive;
        private ComputeBuffer _plumeNodesBuffer;
        private ComputeBuffer _noiseGridBuffer;

        private Vector3 _volumeCenterRos;
        private Quaternion _volumeRotRos = Quaternion.identity;
        private Vector3 _volumeHalfSizeRos = new Vector3(5f, 5f, 3f);
        private float _plumeOriginX;
        private float _plumeChordLength = 10f;
        private float _sigmaMax = 1.0f;
        private Vector3 _noiseOffsetRos;

        public bool IsFogVolumeReady => _plumeNodesBuffer != null && _noiseGridBuffer != null;
        public bool IsActive => _startupFrames >= 3 && (fogEnabled || (_activeMaxAge > _activeMinAge + 1e-4f));

        private void Awake()
        {
            _targetWindRos = ambientWindRos;
            _effectiveWindRos = ambientWindRos;
            _transport = transportBehaviour as IRosTransport;
            _coalMpb = new MaterialPropertyBlock();

            AllocateGpuBuffers();
        }

        private void Start()
        {
            GroundFireBaseToTerrain();
        }

        private void OnEnable()
        {
            if (_transport == null && transportBehaviour != null)
                _transport = transportBehaviour as IRosTransport;
            if (_transport != null)
            {
                _transport.OnFogEnableReceived += SetFogEnabled;
                _transport.OnFogWindReceived += SetTargetWindRos;
                _transport.OnFogPoseReceived += SetGeneratorPositionRos;
                _transport.OnFogParamsReceived += ApplyControlCmd;
            }
        }

        private void OnDisable()
        {
            if (_transport != null)
            {
                _transport.OnFogEnableReceived -= SetFogEnabled;
                _transport.OnFogWindReceived -= SetTargetWindRos;
                _transport.OnFogPoseReceived -= SetGeneratorPositionRos;
                _transport.OnFogParamsReceived -= ApplyControlCmd;
            }
        }

        private void OnDestroy()
        {
            _plumeNodesBuffer?.Release();
            _noiseGridBuffer?.Release();
        }

        private void AllocateGpuBuffers()
        {
            if (SystemInfo.graphicsDeviceType == GraphicsDeviceType.Null)
                return;

            _plumeNodesBuffer?.Release();
            _noiseGridBuffer?.Release();

            _plumeNodesBuffer = new ComputeBuffer(PlumeNodes, Marshal.SizeOf<PlumeNodeGpu>());
            _noiseGridBuffer = new ComputeBuffer(NoiseGridDim * NoiseGridDim * NoiseGridDim, sizeof(float));

            // Deterministic 32^3 lattice (matches seed 12345 concept in fog_model.cpp).
            float[] grid = new float[NoiseGridDim * NoiseGridDim * NoiseGridDim];
            var rng = new System.Random(12345);
            for (int i = 0; i < grid.Length; i++)
            {
                grid[i] = (float)rng.NextDouble();
            }
            _noiseGridBuffer.SetData(grid);
        }

        public void SetFogEnabled(bool enabled) => fogEnabled = enabled;
        public void SetTargetWindRos(Vector3 windRos) => _targetWindRos = windRos;

        public void SetGeneratorPositionRos(Vector3 posRos)
        {
            transform.position = RosCoordinateConversion.RosToUnityPosition(posRos);
            _baseGrounded = false;
            GroundFireBaseToTerrain();
        }

        public void GroundFireBaseToTerrain()
        {
            UnityEngine.Physics.SyncTransforms();
            Vector3 origin = transform.position + Vector3.up * 10f;
            RaycastHit[] hits = UnityEngine.Physics.RaycastAll(origin, Vector3.down, 40f, ~0, QueryTriggerInteraction.Ignore);
            float bestY = float.NegativeInfinity;
            bool found = false;
            for (int i = 0; i < hits.Length; i++)
            {
                if (hits[i].collider is MeshCollider && hits[i].point.y > bestY)
                {
                    bestY = hits[i].point.y;
                    found = true;
                }
            }

            _groundedLocalY = found ? (bestY - transform.position.y) : -2.5f;
            _baseGrounded = found;

            if (wildfireBaseRoot != null)
            {
                wildfireBaseRoot.localPosition = new Vector3(0f, _groundedLocalY, 0f);
            }
            if (fireLight != null)
            {
                fireLight.transform.localPosition = new Vector3(0f, _groundedLocalY + 1.25f, 0f);
            }
            if (fireFillLight != null)
            {
                fireFillLight.transform.localPosition = new Vector3(0f, _groundedLocalY + 0.50f, 0f);
            }
        }

        public void ApplyControlCmd(FogControlCmd cmd)
        {
            if (cmd.HasEmitting) fogEnabled = cmd.Emitting;
            if (cmd.HasRate) emitterRate = Mathf.Max(0f, cmd.Rate);
            if (cmd.HasSize) emitterSizeRos = cmd.SizeRos;
            if (cmd.HasParticleSize) emitterParticleSizeRos = cmd.ParticleSizeRos;
        }

        private void Update()
        {
            double simT = SimClockManager.Instance != null
                ? SimClockManager.Instance.SimTimeSeconds
                : Time.timeAsDouble;

            float dt = _lastUpdateSimT < 0.0 ? Time.deltaTime : (float)Math.Max(0.0, simT - _lastUpdateSimT);
            _lastUpdateSimT = simT;

            // Defer initial emitter/light activation by a few frames so URP 17
            // RenderGraph finishes OpenGL pipeline init cleanly when --fog-enabled true.
            if (_startupFrames < 3)
            {
                _startupFrames++;
                return;
            }

            // Slew effective wind smoothly
            if (windSlewTau > 1e-4f)
            {
                float alpha = 1.0f - Mathf.Exp(-dt / windSlewTau);
                _effectiveWindRos = Vector3.Lerp(_effectiveWindRos, _targetWindRos, alpha);
            }
            else
            {
                _effectiveWindRos = _targetWindRos;
            }

            // Transient growth / detachment window
            if (fogEnabled)
            {
                _activeMinAge = 0f;
                _activeMaxAge = Mathf.Min(plumeLifetime, _activeMaxAge + dt);
            }
            else
            {
                if (_activeMaxAge > 0f)
                {
                    _activeMinAge = Mathf.Min(_activeMaxAge, _activeMinAge + dt);
                    if (_activeMinAge >= _activeMaxAge - 1e-4f)
                    {
                        _activeMinAge = 0f;
                        _activeMaxAge = 0f;
                    }
                }
            }

            if (!_baseGrounded)
            {
                GroundFireBaseToTerrain();
            }

            bool active = IsActive;
            if (active || _wasActive)
            {
                UpdatePlumeNodes((float)simT);
            }
            _wasActive = active;
            UpdateVisualsAndFire((float)simT);
        }

        private void UpdatePlumeNodes(float simT)
        {
            Vector3 genPosRos = RosCoordinateConversion.UnityToRosPosition(transform.position);
            Vector3 horizWind = new Vector3(_effectiveWindRos.x, _effectiveWindRos.y, 0f);
            float hSpeed = horizWind.magnitude;

            // Volume local +X aligns with downwind horizontal direction (or +X if calm)
            Vector3 xAxisRos = hSpeed > 1e-3f ? horizWind / hSpeed : Vector3.right;
            float yaw = Mathf.Atan2(xAxisRos.y, xAxisRos.x);
            _volumeRotRos = Quaternion.Euler(0f, 0f, yaw * Mathf.Rad2Deg);

            Vector3 tipOffset = EvalPlumeOffsetRos(plumeLifetime, simT);
            float chord = Mathf.Max(2.0f, Vector3.Dot(tipOffset, xAxisRos));
            _plumeOriginX = -0.5f * chord;
            _plumeChordLength = chord;

            float baseRadius = Mathf.Max(0.4f, 0.5f * emitterSizeRos.x * volumeScale);
            float densityBase = sigmaScale * (emitterRate / 85.0f) * (1.6f / Mathf.Max(0.4f, emitterSizeRos.x));
            _sigmaMax = Mathf.Max(0.05f, densityBase * 2.5f);

            float maxY = 1.0f;
            float maxZ = 1.0f;
            Quaternion invVolRot = Quaternion.Inverse(_volumeRotRos);

            for (int i = 0; i < PlumeNodes; i++)
            {
                float frac = (float)i / (PlumeNodes - 1);
                float age = frac * plumeLifetime;
                Vector3 offWorld = EvalPlumeOffsetRos(age, simT);
                Vector3 offLocal = invVolRot * offWorld;
                _centersLocal[i] = offLocal;

                float arc = Mathf.Max(0f, offLocal.x);
                float rY = baseRadius + plumeSpread * arc + turbulentDiffusion * Mathf.Pow(age, 0.75f);
                float rZ = Mathf.Max(0.35f, rY * verticalSpreadRatio);
                float rX = Mathf.Max(0.4f, baseRadius + axialDiffusion * Mathf.Pow(age, 0.75f));

                float activeGate = (age >= _activeMinAge && age <= _activeMaxAge) ? 1.0f : 0.0f;
                float dilution = 1.0f - axialDilution * frac;
                float sig = _sigmaMax * Mathf.Max(0.05f, dilution) * activeGate;

                _nodes[i].CenterY = offLocal.y;
                _nodes[i].CenterZ = offLocal.z;
                _nodes[i].RadiusX = rX;
                _nodes[i].RadiusY = rY;
                _nodes[i].RadiusZ = rZ;
                _nodes[i].Sigma = sig;

                maxY = Mathf.Max(maxY, Mathf.Abs(offLocal.y) + rY);
                maxZ = Mathf.Max(maxZ, Mathf.Abs(offLocal.z) + rZ);
            }

            // Compute local tangent frames and symmetric quadratic forms {XX, XY, XZ, YY, YZ, ZZ}
            for (int i = 0; i < PlumeNodes; i++)
            {
                Vector3 t = (i == 0)
                    ? (_centersLocal[1] - _centersLocal[0])
                    : (i == PlumeNodes - 1)
                        ? (_centersLocal[i] - _centersLocal[i - 1])
                        : (_centersLocal[i + 1] - _centersLocal[i - 1]);
                if (t.sqrMagnitude < 1e-6f) t = Vector3.right;
                t.Normalize();

                Vector3 upRef = Mathf.Abs(t.z) < 0.9f ? Vector3.forward : Vector3.up;
                Vector3 ny = Vector3.Cross(upRef, t).normalized;
                Vector3 nz = Vector3.Cross(t, ny).normalized;

                float ix2 = 1.0f / Mathf.Max(1e-4f, _nodes[i].RadiusX * _nodes[i].RadiusX);
                float iy2 = 1.0f / Mathf.Max(1e-4f, _nodes[i].RadiusY * _nodes[i].RadiusY);
                float iz2 = 1.0f / Mathf.Max(1e-4f, _nodes[i].RadiusZ * _nodes[i].RadiusZ);

                _nodes[i].Qxx = t.x * t.x * ix2 + ny.x * ny.x * iy2 + nz.x * nz.x * iz2;
                _nodes[i].Qxy = t.x * t.y * ix2 + ny.x * ny.y * iy2 + nz.x * nz.y * iz2;
                _nodes[i].Qxz = t.x * t.z * ix2 + ny.x * ny.z * iy2 + nz.x * nz.z * iz2;
                _nodes[i].Qyy = t.y * t.y * ix2 + ny.y * ny.y * iy2 + nz.y * nz.y * iz2;
                _nodes[i].Qyz = t.y * t.z * ix2 + ny.y * ny.z * iy2 + nz.y * nz.z * iz2;
                _nodes[i].Qzz = t.z * t.z * ix2 + ny.z * ny.z * iy2 + nz.z * nz.z * iz2;
            }

            float centerOffsetX = 0.5f * chord;
            _volumeCenterRos = genPosRos + xAxisRos * centerOffsetX;
            _volumeHalfSizeRos = new Vector3(0.5f * chord + baseRadius + 2.0f, maxY + 1.0f, maxZ + 1.0f);

            float invScale = noiseScale > 1e-4f ? 1.0f / noiseScale : 0f;
            Vector3 totalAdvect = _effectiveWindRos + extraNoiseWindRos;
            _noiseOffsetRos = (invVolRot * totalAdvect) * (simT * invScale);

            if (_plumeNodesBuffer != null)
            {
                _plumeNodesBuffer.SetData(_nodes);
            }
        }

        private Vector3 EvalPlumeOffsetRos(float age, float simT)
        {
            // Analytical buoyant rise + exponential wind entrainment
            float rise = buoyancyResidual * age + (buoyancySpeed - buoyancyResidual) * buoyancyTau * (1.0f - Mathf.Exp(-age / Mathf.Max(0.05f, buoyancyTau)));
            float windFracIntegral = age - (1.0f - initialWindFrac) * windCouplingTau * (1.0f - Mathf.Exp(-age / Mathf.Max(0.05f, windCouplingTau)));
            Vector3 pos = _effectiveWindRos * Mathf.Max(0f, windFracIntegral) + new Vector3(0f, 0f, rise);

            // Suppress lateral meander as horizontal wind approaches zero
            float hSpeed = new Vector2(_effectiveWindRos.x, _effectiveWindRos.y).magnitude;
            float meanderGate = Mathf.Clamp01(hSpeed / 0.5f);
            float phase = 2.0f * Mathf.PI * (simT / Mathf.Max(0.05f, meanderPeriod) - age * 0.35f);
            float waveLat = meanderAmplitude * meanderGate * Mathf.Sin(phase) * (age / Mathf.Max(0.1f, plumeLifetime));
            float waveVert = 0.35f * meanderAmplitude * meanderGate * Mathf.Sin(phase * 1.37f + 1.1f) * (age / Mathf.Max(0.1f, plumeLifetime));

            Vector3 crossAxis = hSpeed > 1e-3f ? new Vector3(-_effectiveWindRos.y / hSpeed, _effectiveWindRos.x / hSpeed, 0f) : Vector3.up;
            return pos + crossAxis * waveLat + new Vector3(0f, 0f, waveVert);
        }

        private void UpdateVisualsAndFire(float simT)
        {
            Vector3 windUnity = RosCoordinateConversion.RosToUnityDirection(_effectiveWindRos);
            float rateScale = Mathf.Clamp(emitterRate / 85f, 0.25f, 3.0f);
            float sizeScale = Mathf.Clamp(emitterSizeRos.x / 1.6f, 0.4f, 2.5f);

            if (vfxSmoke != null)
            {
                vfxSmoke.enabled = fogEnabled;
                if (vfxSmoke.HasVector3("Wind"))
                    vfxSmoke.SetVector3("Wind", windUnity);
                if (vfxSmoke.HasFloat("Rate"))
                    vfxSmoke.SetFloat("Rate", fogEnabled ? emitterRate : 0f);
            }

            // Couple 6 overlapping lit smoke stages directly to EvalPlumeOffsetRos centerline.
            if (smokeStageParticles != null && smokeStageParticles.Length > 0)
            {
                int count = Mathf.Min(smokeStageParticles.Length, StageAgeFracs.Length);
                for (int s = 0; s < count; s++)
                {
                    ParticleSystem ps = smokeStageParticles[s];
                    if (ps == null) continue;

                    float frac = StageAgeFracs[s];
                    float age = frac * plumeLifetime;
                    Vector3 offRos = EvalPlumeOffsetRos(age, simT);
                    Vector3 offNextRos = EvalPlumeOffsetRos(age + 0.6f, simT);
                    Vector3 localPos = RosCoordinateConversion.RosToUnityPosition(offRos);
                    // Anchor stage 0 at the terrain-grounded fire base, blending up to analytical plume height
                    float baseOffsetY = Mathf.Lerp(_groundedLocalY + 0.85f, 0f, Mathf.Clamp01(frac / 0.35f));
                    localPos.y += baseOffsetY;
                    ps.transform.localPosition = localPos;

                    var em = ps.emission;
                    em.enabled = fogEnabled;
                    em.rateOverTime = StageBaseRates[s] * rateScale;

                    var shape = ps.shape;
                    shape.radius = (0.75f + frac * 3.6f) * sizeScale;

                    Vector3 tanUnity = RosCoordinateConversion.RosToUnityDirection(offNextRos - offRos);
                    if (tanUnity.sqrMagnitude > 1e-5f)
                    {
                        var vel = ps.velocityOverLifetime;
                        vel.enabled = true;
                        vel.space = ParticleSystemSimulationSpace.World;
                        Vector3 drift = tanUnity.normalized * Mathf.Max(0.45f, windUnity.magnitude * 0.65f);
                        vel.x = drift.x;
                        vel.y = drift.y + buoyancySpeed * (1.25f - 0.65f * frac);
                        vel.z = drift.z;
                    }
                }
            }

            if (smokeParticles != null)
            {
                var emission = smokeParticles.emission;
                emission.enabled = fogEnabled;
                emission.rateOverTime = emitterRate;

                var vel = smokeParticles.velocityOverLifetime;
                vel.enabled = true;
                vel.space = ParticleSystemSimulationSpace.World;
                vel.x = windUnity.x;
                vel.y = windUnity.y + buoyancySpeed;
                vel.z = windUnity.z;
            }

            SetPsEmitting(fireParticles, fogEnabled);
            SetPsEmitting(fireCoreParticles, fogEnabled);
            SetPsEmitting(fireOuterParticles, fogEnabled);
            SetPsEmitting(fireSootParticles, fogEnabled);

            if (emberSparksParticles != null)
            {
                SetPsEmitting(emberSparksParticles, fogEnabled);
                var vel = emberSparksParticles.velocityOverLifetime;
                vel.enabled = true;
                vel.space = ParticleSystemSimulationSpace.World;
                vel.x = windUnity.x * 0.95f;
                vel.y = 2.2f + windUnity.y;
                vel.z = windUnity.z * 0.95f;
            }

            // Smooth multi-harmonic Perlin firelight flicker + subtle shadow dance
            float p1 = Mathf.PerlinNoise(simT * 6.5f, 0.3f);
            float p2 = Mathf.PerlinNoise(simT * 17.3f, 1.7f);
            float flickerNorm = (p1 * 0.65f + p2 * 0.35f) * 2f - 1f; // [-1, 1]

            if (glowingCoalRenderers != null && glowingCoalRenderers.Length > 0)
            {
                Color emColor = fogEnabled
                    ? new Color(3.6f, 0.85f, 0.08f) * (1.0f + 0.30f * flickerNorm)
                    : new Color(0.03f, 0.01f, 0.0f);
                _coalMpb.SetColor(EmissionColorId, emColor);
                for (int i = 0; i < glowingCoalRenderers.Length; i++)
                {
                    if (glowingCoalRenderers[i] != null)
                        glowingCoalRenderers[i].SetPropertyBlock(_coalMpb);
                }
            }

            if (fireLight != null)
            {
                if (fogEnabled)
                {
                    fireLight.intensity = Mathf.Max(0f, fireIntensity * (1.0f + flickerNorm * fireFlicker));
                    float dx = (Mathf.PerlinNoise(simT * 4.2f, 2.1f) - 0.5f) * 0.20f;
                    float dy = (Mathf.PerlinNoise(simT * 5.7f, 4.3f) - 0.5f) * 0.16f;
                    float dz = (Mathf.PerlinNoise(simT * 4.9f, 6.7f) - 0.5f) * 0.20f;
                    fireLight.transform.localPosition = new Vector3(dx, _groundedLocalY + 1.25f + dy, dz);
                    fireLight.enabled = true;
                }
                else
                {
                    fireLight.intensity = 0f;
                    fireLight.enabled = false;
                }
            }

            if (fireFillLight != null)
            {
                if (fogEnabled)
                {
                    fireFillLight.intensity = Mathf.Max(0f, fireFillIntensity * (1.0f + flickerNorm * fireFlicker * 0.7f));
                    fireFillLight.enabled = true;
                }
                else
                {
                    fireFillLight.intensity = 0f;
                    fireFillLight.enabled = false;
                }
            }
        }

        private static void SetPsEmitting(ParticleSystem ps, bool emitting)
        {
            if (ps == null) return;
            var em = ps.emission;
            em.enabled = emitting;
        }

        public void BindComputeUniforms(ComputeShader shader, int kernel)
        {
            shader.SetInt("_FogActive", IsActive ? 1 : 0);
            shader.SetVector("_VolumeCenterRos", _volumeCenterRos);
            Quaternion invQ = Quaternion.Inverse(_volumeRotRos);
            shader.SetVector("_VolumeInvRotQuat", new Vector4(invQ.x, invQ.y, invQ.z, invQ.w));
            shader.SetVector("_VolumeHalfSize", _volumeHalfSizeRos);
            shader.SetVector("_NoiseOffset", _noiseOffsetRos);

            shader.SetFloat("_SigmaMax", _sigmaMax);
            shader.SetFloat("_CoreFraction", coreFraction);
            shader.SetFloat("_Turbulence", turbulence);
            shader.SetFloat("_InvNoiseScale", noiseScale > 1e-5f ? 1.0f / noiseScale : 0f);
            shader.SetFloat("_MinTransmission", minTransmission);
            shader.SetFloat("_BackscatterIntensity", backscatterIntensity);
            shader.SetInt("_CoherentSmoke", coherentSmoke ? 1 : 0);
            shader.SetFloat("_CoherentTauThreshold", coherentTauThreshold);
            shader.SetInt("_DualReturn", dualReturn ? 1 : 0);
            shader.SetFloat("_SecondReturnTauScale", secondReturnTauScale);
            shader.SetInt("_RealisticSmokeIntensity", realisticSmokeIntensity ? 1 : 0);
            shader.SetFloat("_MinScatterRange", minScatterRange);
            shader.SetFloat("_PlumeOriginX", _plumeOriginX);
            shader.SetFloat("_PlumeChordLength", _plumeChordLength);
            shader.SetFloat("_DensityMod", 1.0f);

            shader.SetBuffer(kernel, "_PlumeNodes", _plumeNodesBuffer);
            shader.SetBuffer(kernel, "_NoiseGrid", _noiseGridBuffer);
        }
    }
}
