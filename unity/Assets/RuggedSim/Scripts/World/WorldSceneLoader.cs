using System;
using System.IO;
using UnityEngine;
using RuggedSim.Core;
using RuggedSim.Fog;
using RuggedSim.Sensors;

namespace RuggedSim.World
{
    [Serializable]
    public class SphericalCoordsData
    {
        public string surfaceModel;
        public double latitudeDeg;
        public double longitudeDeg;
        public double elevationM;
        public double headingDeg;
    }

    [Serializable]
    public class VisualData
    {
        public string name;
        public float[] pose;
        public bool castShadows;
        public string meshUri;
        public string albedoMap;
        public string normalMap;
    }

    [Serializable]
    public class CollisionData
    {
        public string name;
        public float[] pose;
        public string shape;
        public float[] size;
        public float radius;
        public float length;
        public string meshUri;
        public float mu;
        public float mu2;
    }

    [Serializable]
    public class WorldIncludeData
    {
        public string name;
        public string uri;
        public float[] pose;
        public float[] scale;
        public bool isFogGenerator;
        public bool isStatic;
        public VisualData[] visuals;
        public CollisionData[] collisions;
    }

    [Serializable]
    public class WorldManifestData
    {
        public string worldName;
        public string sourceFile;
        public float physicsStepSeconds;
        public float[] gravityRos;
        public float[] magneticFieldRosTesla;
        public SphericalCoordsData sphericalCoordinates;
        public float[] defaultSpawnPosRos;
        public WorldIncludeData[] includes;
    }

    /// <summary>
    /// Dynamically loads exported SDF world manifests from
    /// Assets/StreamingAssets/Worlds/&lt;world&gt;.json, configures gravity,
    /// magnetic field, GPS origin, and Fog Generator, and spawns geometry
    /// with primitive collision proxies matching Gazebo SDF definitions.
    /// </summary>
    public class WorldSceneLoader : MonoBehaviour
    {
        [Header("References")]
        public RuggedSimConfig config;
        public FogPlumeModel fogPlume;
        public NavSatSensor navSatSensor;
        public MagnetometerSensor magnetometerSensor;
        public Transform worldRoot;

        [Header("Prefab Mapping (optional; assign converted mesh prefabs by URI)")]
        public GameObject terrainFallbackPrefab;
        public GameObject treeFallbackPrefab;
        public GameObject bushFallbackPrefab;
        public GameObject grassFallbackPrefab;
        public GameObject rockFallbackPrefab;

        public event Action<WorldManifestData> OnWorldLoaded;
        public WorldManifestData LoadedManifest { get; private set; }
        public bool AutoLoadOnStart = true;

        private void Start()
        {
            if (!AutoLoadOnStart)
                return;

            if (config == null)
                config = FindFirstObjectByType<RuggedSimConfig>();
            if (worldRoot == null)
                worldRoot = transform;

            string worldName = config != null ? config.NormalizeWorldName(config.worldName) : "forest_ground-50-medium";
            LoadWorld(worldName);
        }

        public bool LoadWorld(string worldName)
        {
            string jsonPath = Path.Combine(Application.streamingAssetsPath, "Worlds", worldName + ".json");
            if (!File.Exists(jsonPath))
            {
                Debug.LogError($"[WorldSceneLoader] World manifest not found: {jsonPath}. Run scripts/export_unity_manifests.py.");
                return false;
            }

            string json = File.ReadAllText(jsonPath);
            LoadedManifest = JsonUtility.FromJson<WorldManifestData>(json);
            if (LoadedManifest == null)
            {
                Debug.LogError($"[WorldSceneLoader] Failed to parse manifest: {jsonPath}");
                return false;
            }

            ApplyEnvironment(LoadedManifest);
            SpawnIncludes(LoadedManifest);
            Debug.Log($"[WorldSceneLoader] Loaded world '{LoadedManifest.worldName}' ({LoadedManifest.includes?.Length ?? 0} includes).");
            OnWorldLoaded?.Invoke(LoadedManifest);
            return true;
        }

        public void ApplyEnvironmentToSensors(NavSatSensor navSat, MagnetometerSensor mag)
        {
            navSatSensor = navSat;
            magnetometerSensor = mag;
            if (LoadedManifest != null)
            {
                ApplyEnvironment(LoadedManifest);
            }
        }

        private void ApplyEnvironment(WorldManifestData m)
        {
            if (m.gravityRos != null && m.gravityRos.Length == 3)
            {
                Vector3 gRos = new Vector3(m.gravityRos[0], m.gravityRos[1], m.gravityRos[2]);
                UnityEngine.Physics.gravity = RosCoordinateConversion.RosToUnityDirection(gRos);
            }

            if (magnetometerSensor != null && m.magneticFieldRosTesla != null && m.magneticFieldRosTesla.Length == 3)
            {
                magnetometerSensor.worldMagneticFieldRosTesla = new Vector3(
                    m.magneticFieldRosTesla[0],
                    m.magneticFieldRosTesla[1],
                    m.magneticFieldRosTesla[2]
                );
            }

            if (navSatSensor != null && m.sphericalCoordinates != null)
            {
                navSatSensor.SetOrigin(
                    m.sphericalCoordinates.latitudeDeg,
                    m.sphericalCoordinates.longitudeDeg,
                    m.sphericalCoordinates.elevationM
                );
            }
        }

        private void SpawnIncludes(WorldManifestData m)
        {
            if (m.includes == null) return;

            foreach (var inc in m.includes)
            {
                Vector3 posRos = (inc.pose != null && inc.pose.Length >= 3)
                    ? new Vector3(inc.pose[0], inc.pose[1], inc.pose[2])
                    : Vector3.zero;
                float roll = (inc.pose != null && inc.pose.Length >= 4) ? inc.pose[3] : 0f;
                float pitch = (inc.pose != null && inc.pose.Length >= 5) ? inc.pose[4] : 0f;
                float yaw = (inc.pose != null && inc.pose.Length >= 6) ? inc.pose[5] : 0f;
                Vector3 scaleRos = (inc.scale != null && inc.scale.Length >= 3)
                    ? new Vector3(inc.scale[0], inc.scale[1], inc.scale[2])
                    : Vector3.one;

                if (inc.isFogGenerator)
                {
                    if (fogPlume != null)
                    {
                        Vector3 fogPos = (config != null && config.overrideFogPosition)
                            ? config.fogPositionRos
                            : posRos;
                        fogPlume.SetGeneratorPositionRos(fogPos);
                        if (config != null)
                        {
                            fogPlume.SetFogEnabled(config.fogEnabled);
                            if (config.overrideFogIntensity) fogPlume.emitterRate = config.fogIntensity;
                            if (config.overrideFogSize) fogPlume.emitterSizeRos = new Vector3(config.fogSize, config.fogSize, fogPlume.emitterSizeRos.z);
                            if (config.overrideWind) fogPlume.SetTargetWindRos(config.windRos);
                        }
                    }
                    continue;
                }

                GameObject go = new GameObject(inc.name);
                go.transform.SetParent(worldRoot, false);
                go.transform.position = RosCoordinateConversion.RosToUnityPosition(posRos);
                go.transform.rotation = RosCoordinateConversion.RosRpyToUnityRotation(roll, pitch, yaw);
                go.transform.localScale = RosCoordinateConversion.RosToUnityScale(scaleRos);

                GameObject visualPrefab = LoadModelPrefab(inc.uri);
                if (visualPrefab != null)
                {
                    Instantiate(visualPrefab, go.transform, false);
                }

                AttachPrimitiveCollisions(go, inc.collisions);
            }
        }

        private GameObject LoadModelPrefab(string uri)
        {
            if (!string.IsNullOrEmpty(uri))
            {
                string key = uri.Replace("model://", "").Trim('/');
                if (key.Contains('/'))
                {
                    string[] parts = key.Split('/');
                    key = parts[parts.Length - 1];
                }
                GameObject loaded = Resources.Load<GameObject>("RuggedSim/WorldModels/" + key);
                if (loaded != null)
                    return loaded;
            }
            return SelectFallbackPrefab(uri);
        }

        private GameObject SelectFallbackPrefab(string uri)
        {
            if (string.IsNullOrEmpty(uri)) return null;
            string lower = uri.ToLowerInvariant();
            if (lower.Contains("ground")) return terrainFallbackPrefab;
            if (lower.Contains("tree") || lower.Contains("sapling")) return treeFallbackPrefab;
            if (lower.Contains("bush")) return bushFallbackPrefab;
            if (lower.Contains("grass")) return grassFallbackPrefab;
            if (lower.Contains("rock")) return rockFallbackPrefab;
            return null;
        }

        private static void AttachPrimitiveCollisions(GameObject parent, CollisionData[] collisions)
        {
            if (collisions == null || collisions.Length == 0)
                return;

            foreach (var col in collisions)
            {
                if (string.IsNullOrEmpty(col.shape) || col.shape == "mesh")
                    continue; // Terrain mesh colliders are attached via converted mesh prefabs

                GameObject child = new GameObject(string.IsNullOrEmpty(col.name) ? "collision" : col.name);
                child.transform.SetParent(parent.transform, false);

                if (col.pose != null && col.pose.Length >= 6)
                {
                    child.transform.localPosition = RosCoordinateConversion.RosToUnityPosition(
                        new Vector3(col.pose[0], col.pose[1], col.pose[2]));
                    child.transform.localRotation = RosCoordinateConversion.RosRpyToUnityRotation(
                        col.pose[3], col.pose[4], col.pose[5]);
                }

                if (col.shape == "box" && col.size != null && col.size.Length == 3)
                {
                    var box = child.AddComponent<BoxCollider>();
                    box.size = RosCoordinateConversion.RosToUnityScale(
                        new Vector3(col.size[0], col.size[1], col.size[2]));
                }
                else if (col.shape == "sphere")
                {
                    var sph = child.AddComponent<SphereCollider>();
                    sph.radius = col.radius;
                }
                else if (col.shape == "cylinder")
                {
                    // Capsule approximation avoids expensive MeshCollider for tree trunks.
                    var cap = child.AddComponent<CapsuleCollider>();
                    cap.radius = col.radius;
                    cap.height = Mathf.Max(col.length, col.radius * 2f);
                }
            }
        }
    }
}
