using System;
using System.Collections.Generic;
using UnityEngine;
using UnityEngine.Rendering;
using RuggedSim.Core;
using RuggedSim.Visuals;

namespace RuggedSim.World
{
    /// <summary>
    /// Deterministically populates Unity-only forest floor richness across all 9 worlds:
    ///   - Mossy forest boulders (Resources/RuggedSim/WorldModels/rock)
    ///   - Understory bushes &amp; fir saplings on bare worlds (&lt; 5 manifest bushes/saplings)
    ///   - 1,800-2,800 GPU-instanced grass tufts via Graphics.RenderMeshInstanced
    /// All decorative assets live on Layer 8 (VisualDetail) so they enrich RGB cameras
    /// and the spectator view while staying excluded from LiDAR depth cubemaps and
    /// never interfering with robot spawn raycasts.
    /// </summary>
    public class ForestDetailPopulator : MonoBehaviour
    {
        public const int VisualDetailLayer = 8;
        private const int MaxBatchSize = 1023;
        private const int GridCellsPerSide = 4;
        private const float MaxGrassDrawDistance = 52f;

        private sealed class GrassChunk
        {
            public Mesh Mesh;
            public Matrix4x4[] Matrices;
            public Bounds WorldBounds;
            public RenderParams RenderParams;
        }

        private sealed class GrassTypeTemplate
        {
            public Mesh Mesh;
            public Material Material;
        }

        private readonly List<GrassChunk> _grassChunks = new List<GrassChunk>();
        private readonly List<Material> _grassMaterials = new List<Material>();
        private readonly Plane[] _frustumPlanes = new Plane[6];
        private Camera _cachedMainCam;
        private GameObject _detailRoot;
        private bool _hasGraphics;

        private static readonly string[] GrassKeys =
        {
            "grass_tuft_large_a", "grass_tuft_large_b",
            "grass_tuft_mid_a", "grass_tuft_mid_b", "grass_tuft_mid_c",
            "grass_tuft_small_a", "grass_tuft_tall_a", "grass_tuft_tall_b",
        };

        private static readonly string[] UnderstoryKeys =
        {
            "bush_small", "bush_medium", "bush_large",
            "fir_sapling_a", "fir_sapling_b", "fir_sapling_c",
        };

        public void Populate(WorldManifestData manifest, Vector3 robotSpawnRos)
        {
            Clear();
            _hasGraphics = SystemInfo.graphicsDeviceType != GraphicsDeviceType.Null;

            string worldName = manifest != null ? manifest.worldName : "forest_ground-50-medium";
            int seed = StableHash(worldName);
            var rng = new System.Random(seed);

            _detailRoot = new GameObject("ForestDetailRoot");
            _detailRoot.transform.SetParent(transform, false);

            bool isSmallWorld = worldName.Contains("-50-");
            float radius = isSmallWorld ? 36f : 52f;
            Vector3 robotUnity = RosCoordinateConversion.RosToUnityPosition(robotSpawnRos);
            Vector3 fireUnity = RosCoordinateConversion.RosToUnityPosition(GetFirePosRos(manifest));
            Vector3 scatterCenter = (robotUnity + fireUnity) * 0.5f;

            UnityEngine.Physics.SyncTransforms();

            // 1. Scattered mossy boulders
            int rockCount = isSmallWorld ? 18 : 30;
            SpawnRocks(rng, rockCount, radius, scatterCenter, robotUnity, fireUnity);

            // 2. Understory bushes & saplings on worlds lacking them
            int existingUnderstory = CountManifestUnderstory(manifest);
            if (existingUnderstory < 5)
            {
                int understoryCount = isSmallWorld ? 26 : 38;
                SpawnUnderstory(rng, understoryCount, radius, scatterCenter, robotUnity, fireUnity);
            }

            // 3. Dense GPU-instanced grass tufts
            if (_hasGraphics)
            {
                int grassCount = isSmallWorld ? 1200 : 1600;
                BuildGrassInstances(rng, grassCount, radius, scatterCenter, fireUnity);
            }

            int totalGrass = 0;
            foreach (var c in _grassChunks) totalGrass += c.Matrices.Length;
            Debug.Log($"[ForestDetailPopulator] Populated '{worldName}' (radius={radius:F0} m, rocks={rockCount}, existingUnderstory={existingUnderstory}, grassInstances={totalGrass}, grassChunks={_grassChunks.Count}).");
        }

        public void Clear()
        {
            if (_detailRoot != null)
            {
                Destroy(_detailRoot);
                _detailRoot = null;
            }
            foreach (var mat in _grassMaterials)
            {
                if (mat != null) Destroy(mat);
            }
            _grassMaterials.Clear();
            _grassChunks.Clear();
        }

        private void OnDestroy()
        {
            Clear();
        }

        private void Update()
        {
            RenderGrassNow();
        }

        public void RenderGrassNow()
        {
            if (!_hasGraphics || _grassChunks.Count == 0)
                return;

            if (_cachedMainCam == null || !_cachedMainCam.isActiveAndEnabled)
                _cachedMainCam = Camera.main;

            bool hasCam = _cachedMainCam != null;
            Vector3 camPos = Vector3.zero;
            float maxDistSq = MaxGrassDrawDistance * MaxGrassDrawDistance;
            if (hasCam)
            {
                camPos = _cachedMainCam.transform.position;
                GeometryUtility.CalculateFrustumPlanes(_cachedMainCam, _frustumPlanes);
            }

            for (int i = 0; i < _grassChunks.Count; i++)
            {
                GrassChunk chunk = _grassChunks[i];
                if (hasCam)
                {
                    Vector3 closest = chunk.WorldBounds.ClosestPoint(camPos);
                    if ((closest - camPos).sqrMagnitude > maxDistSq)
                        continue;
                    if (!GeometryUtility.TestPlanesAABB(_frustumPlanes, chunk.WorldBounds))
                        continue;
                }

                Graphics.RenderMeshInstanced(chunk.RenderParams, chunk.Mesh, 0, chunk.Matrices, chunk.Matrices.Length);
            }
        }

        private void SpawnRocks(System.Random rng, int count, float radius, Vector3 scatterCenter, Vector3 robotUnity, Vector3 fireUnity)
        {
            GameObject rockPrefab = Resources.Load<GameObject>("RuggedSim/WorldModels/rock");
            if (rockPrefab == null)
                return;

            int spawned = 0;
            int attempts = 0;
            while (spawned < count && attempts < count * 8)
            {
                attempts++;
                Vector2 xz = SampleDisc(rng, radius);
                Vector3 candidate = new Vector3(scatterCenter.x + xz.x, 0f, scatterCenter.z + xz.y);
                if (HorizontalDistSq(candidate, robotUnity) < 4.5f * 4.5f) continue;
                if (HorizontalDistSq(candidate, fireUnity) < 3.8f * 3.8f) continue;
                if (!RaycastTerrain(candidate.x, candidate.z, out Vector3 hitPt, out Vector3 hitNormal)) continue;
                if (hitNormal.y < 0.65f) continue;

                float scale = 0.45f + (float)rng.NextDouble() * 0.90f;
                Vector3 pos = hitPt - Vector3.up * (0.15f * scale);
                Quaternion tilt = Quaternion.FromToRotation(Vector3.up, Vector3.Lerp(Vector3.up, hitNormal, 0.45f));
                Quaternion yaw = Quaternion.Euler(0f, (float)rng.NextDouble() * 360f, 0f);

                GameObject go = Instantiate(rockPrefab, pos, tilt * yaw, _detailRoot.transform);
                go.name = $"rock_{spawned}";
                go.transform.localScale = Vector3.one * scale;
                SetLayerRecursive(go, VisualDetailLayer);
                foreach (var r in go.GetComponentsInChildren<Renderer>(true))
                {
                    r.shadowCastingMode = ShadowCastingMode.On;
                    r.receiveShadows = true;
                }
                spawned++;
            }
        }

        private void SpawnUnderstory(System.Random rng, int count, float radius, Vector3 scatterCenter, Vector3 robotUnity, Vector3 fireUnity)
        {
            var prefabs = new List<GameObject>();
            foreach (string key in UnderstoryKeys)
            {
                GameObject p = Resources.Load<GameObject>("RuggedSim/WorldModels/" + key);
                if (p != null) prefabs.Add(p);
            }
            if (prefabs.Count == 0)
                return;

            int spawned = 0;
            int attempts = 0;
            while (spawned < count && attempts < count * 8)
            {
                attempts++;
                Vector2 xz = SampleDisc(rng, radius);
                Vector3 candidate = new Vector3(scatterCenter.x + xz.x, 0f, scatterCenter.z + xz.y);
                if (HorizontalDistSq(candidate, robotUnity) < 4.5f * 4.5f) continue;
                if (HorizontalDistSq(candidate, fireUnity) < 4.2f * 4.2f) continue;
                if (!RaycastTerrain(candidate.x, candidate.z, out Vector3 hitPt, out Vector3 hitNormal)) continue;
                if (hitNormal.y < 0.72f) continue;

                GameObject prefab = prefabs[rng.Next(prefabs.Count)];
                float scale = 0.75f + (float)rng.NextDouble() * 0.55f;
                Quaternion tilt = Quaternion.FromToRotation(Vector3.up, Vector3.Lerp(Vector3.up, hitNormal, 0.25f));
                Quaternion yaw = Quaternion.Euler(0f, (float)rng.NextDouble() * 360f, 0f);

                GameObject go = Instantiate(prefab, hitPt, tilt * yaw, _detailRoot.transform);
                go.name = $"{prefab.name}_{spawned}";
                go.transform.localScale = Vector3.one * scale;
                // Remove SensorProxy before switching layer so decorative understory never double-renders
                Transform sensorProxy = go.transform.Find("Visual/SensorProxy");
                if (sensorProxy != null) Destroy(sensorProxy.gameObject);
                SetLayerRecursive(go, VisualDetailLayer);
                foreach (var r in go.GetComponentsInChildren<Renderer>(true))
                {
                    if (r.shadowCastingMode == ShadowCastingMode.ShadowsOnly) continue;
                    r.receiveShadows = true;
                }
                spawned++;
            }
        }

        private void BuildGrassInstances(System.Random rng, int totalTarget, float spreadRadius, Vector3 scatterCenter, Vector3 fireUnity)
        {
            var templates = new List<GrassTypeTemplate>();
            foreach (string key in GrassKeys)
            {
                GameObject prefab = Resources.Load<GameObject>("RuggedSim/WorldModels/" + key);
                if (prefab == null) continue;
                var mf = prefab.GetComponentInChildren<MeshFilter>(true);
                var mr = prefab.GetComponentInChildren<MeshRenderer>(true);
                if (mf == null || mf.sharedMesh == null || mr == null || mr.sharedMaterial == null) continue;

                Material instMat = new Material(mr.sharedMaterial)
                {
                    enableInstancing = true,
                };
                _grassMaterials.Add(instMat);
                templates.Add(new GrassTypeTemplate
                {
                    Mesh = mf.sharedMesh,
                    Material = instMat,
                });
            }

            if (templates.Count == 0)
                return;

            int cellCount = GridCellsPerSide * GridCellsPerSide;
            var buckets = new List<Matrix4x4>[templates.Count, cellCount];
            var bucketBounds = new Bounds[templates.Count, cellCount];
            var hasBounds = new bool[templates.Count, cellCount];

            float minX = scatterCenter.x - spreadRadius;
            float minZ = scatterCenter.z - spreadRadius;
            float cellSize = (spreadRadius * 2f) / GridCellsPerSide;
            float fireClearSq = 3.0f * 3.0f;
            int placed = 0;
            int attempts = 0;

            while (placed < totalTarget && attempts < totalTarget * 5)
            {
                attempts++;
                Vector2 xz = SampleDisc(rng, spreadRadius);
                Vector3 candidate = new Vector3(scatterCenter.x + xz.x, 0f, scatterCenter.z + xz.y);
                if (HorizontalDistSq(candidate, fireUnity) < fireClearSq) continue;
                if (!RaycastTerrain(candidate.x, candidate.z, out Vector3 hitPt, out Vector3 hitNormal)) continue;
                if (hitNormal.y < 0.72f) continue;

                int tIdx = rng.Next(templates.Count);
                int cx = Mathf.Clamp((int)((hitPt.x - minX) / cellSize), 0, GridCellsPerSide - 1);
                int cz = Mathf.Clamp((int)((hitPt.z - minZ) / cellSize), 0, GridCellsPerSide - 1);
                int cIdx = cz * GridCellsPerSide + cx;

                if (buckets[tIdx, cIdx] == null)
                    buckets[tIdx, cIdx] = new List<Matrix4x4>();

                float scale = 1.45f + (float)rng.NextDouble() * 1.15f;
                Vector3 pos = hitPt - Vector3.up * 0.03f;
                Quaternion align = Quaternion.FromToRotation(Vector3.up, Vector3.Lerp(Vector3.up, hitNormal, 0.7f));
                Quaternion yaw = Quaternion.Euler(0f, (float)rng.NextDouble() * 360f, 0f);
                // grass_tuft_*.glb meshes are already Y-up; keep identity basis.
                Matrix4x4 mtx = Matrix4x4.TRS(pos, align * yaw, Vector3.one * scale);
                buckets[tIdx, cIdx].Add(mtx);

                Bounds tuftB = new Bounds(pos + Vector3.up * (0.35f * scale), Vector3.one * (0.9f * scale));
                if (!hasBounds[tIdx, cIdx])
                {
                    bucketBounds[tIdx, cIdx] = tuftB;
                    hasBounds[tIdx, cIdx] = true;
                }
                else
                {
                    bucketBounds[tIdx, cIdx].Encapsulate(tuftB);
                }
                placed++;
            }

            for (int tIdx = 0; tIdx < templates.Count; tIdx++)
            {
                GrassTypeTemplate tpl = templates[tIdx];
                for (int cIdx = 0; cIdx < cellCount; cIdx++)
                {
                    List<Matrix4x4> list = buckets[tIdx, cIdx];
                    if (list == null || list.Count == 0) continue;
                    Bounds wb = bucketBounds[tIdx, cIdx];
                    int batchCount = (list.Count + MaxBatchSize - 1) / MaxBatchSize;
                    for (int b = 0; b < batchCount; b++)
                    {
                        int start = b * MaxBatchSize;
                        int len = Math.Min(MaxBatchSize, list.Count - start);
                        var arr = new Matrix4x4[len];
                        list.CopyTo(start, arr, 0, len);
                        var rp = new RenderParams(tpl.Material)
                        {
                            layer = VisualDetailLayer,
                            shadowCastingMode = ShadowCastingMode.Off,
                            receiveShadows = true,
                            worldBounds = wb,
                            camera = null,
                        };
                        _grassChunks.Add(new GrassChunk
                        {
                            Mesh = tpl.Mesh,
                            Matrices = arr,
                            WorldBounds = wb,
                            RenderParams = rp,
                        });
                    }
                }
            }
        }

        private static bool RaycastTerrain(float x, float z, out Vector3 hitPt, out Vector3 hitNormal)
        {
            hitPt = Vector3.zero;
            hitNormal = Vector3.up;
            RaycastHit[] hits = UnityEngine.Physics.RaycastAll(
                new Vector3(x, 80f, z), Vector3.down, 160f, ~0, QueryTriggerInteraction.Ignore);
            float bestY = float.NegativeInfinity;
            bool found = false;
            for (int i = 0; i < hits.Length; i++)
            {
                if (hits[i].collider is MeshCollider && hits[i].point.y > bestY)
                {
                    bestY = hits[i].point.y;
                    hitPt = hits[i].point;
                    hitNormal = hits[i].normal;
                    found = true;
                }
            }
            return found;
        }

        private static Vector2 SampleDisc(System.Random rng, float radius)
        {
            float angle = (float)(rng.NextDouble() * Math.PI * 2.0);
            float r = Mathf.Sqrt((float)rng.NextDouble()) * radius;
            return new Vector2(Mathf.Cos(angle) * r, Mathf.Sin(angle) * r);
        }

        private static float HorizontalDistSq(Vector3 a, Vector3 b)
        {
            float dx = a.x - b.x;
            float dz = a.z - b.z;
            return dx * dx + dz * dz;
        }

        private static int CountManifestUnderstory(WorldManifestData manifest)
        {
            if (manifest?.includes == null) return 0;
            int count = 0;
            foreach (var inc in manifest.includes)
            {
                if (string.IsNullOrEmpty(inc.uri)) continue;
                string lower = inc.uri.ToLowerInvariant();
                if (lower.Contains("bush") || lower.Contains("sapling")) count++;
            }
            return count;
        }

        private static Vector3 GetFirePosRos(WorldManifestData manifest)
        {
            if (manifest?.includes != null)
            {
                foreach (var inc in manifest.includes)
                {
                    if (inc.isFogGenerator && inc.pose != null && inc.pose.Length >= 3)
                        return new Vector3(inc.pose[0], inc.pose[1], inc.pose[2]);
                }
            }
            return Vector3.zero;
        }

        private static int StableHash(string s)
        {
            unchecked
            {
                int hash = 17;
                for (int i = 0; i < s.Length; i++) hash = hash * 31 + s[i];
                return hash;
            }
        }

        private static void SetLayerRecursive(GameObject go, int layer)
        {
            go.layer = layer;
            foreach (Transform child in go.transform)
            {
                SetLayerRecursive(child.gameObject, layer);
            }
        }
    }
}
