using System;
using System.IO;
using System.Linq;
using UnityEditor;
using UnityEditor.Build;
using UnityEditor.Build.Reporting;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.Rendering;
using UnityEngine.Rendering.Universal;
using UnityEngine.SceneManagement;
using RuggedSim.Core;
using RuggedSim.Fog;
using RuggedSim.Physics;
using RuggedSim.ROS;
using RuggedSim.Sensors;
using RuggedSim.Visuals;
using RuggedSim.World;

namespace RuggedSim.Editor
{
    /// <summary>
    /// Automates full Unity scene/prefab generation for rugged_sim:
    ///   - Enables ROS2_FOR_UNITY scripting define
    ///   - Creates PhysicsMaterials and URP Materials (terrain, robots, smoke/fire)
    ///   - Generates 9 terrain prefabs + 8 vegetation prefabs in Resources/RuggedSim/WorldModels/
    ///   - Generates Bunker.prefab, VL400.prefab, FogGenerator.prefab
    ///   - Builds Assets/RuggedSim/Scenes/MainSimulation.unity and adds it to Build Settings
    ///   - Builds standalone Linux64 executable at Builds/Linux/RuggedSim.x86_64
    /// </summary>
    public static class RuggedSimSceneBuilder
    {
        private const string ImportedRoot = "Assets/RuggedSim/ImportedAssets";
        private const string CustomTexRoot = "Assets/RuggedSim/Textures";
        private const string MatFolder = "Assets/RuggedSim/Materials";
        private const string SettingsFolder = "Assets/RuggedSim/Settings";
        private const string PhysMatFolder = "Assets/RuggedSim/PhysicsMaterials";
        private const string SceneFolder = "Assets/RuggedSim/Scenes";
        private const string MainScenePath = SceneFolder + "/MainSimulation.unity";
        private const string WorldPrefabsFolder = "Assets/Resources/RuggedSim/WorldModels";
        private const string RobotPrefabsFolder = "Assets/Resources/RuggedSim/Robots";
        private const string ResourcesRoot = "Assets/Resources/RuggedSim";
        private const string FogShaderPath = "Assets/RuggedSim/Shaders/FogRayMarch.compute";

        private const int VisualDetailLayer = 8;
        private const int VfxSmokeFireLayer = 9;
        private const int SensorColliderLayer = 10;

        private static readonly Quaternion DaeRosToUnityRot =
            Quaternion.Euler(0f, 90f, 0f) * Quaternion.Euler(-90f, 0f, 0f);

        private static readonly string[] TerrainNames =
        {
            "ground-50-easy", "ground-50-medium", "ground-50-hard",
            "ground-100-easy", "ground-100-medium", "ground-100-hard",
            "ground-200-easy", "ground-200-medium", "ground-200-hard",
        };

        private static readonly (string key, string relGlb, string hiResRelGlb, float lod0Height, float lod1Height)[] LodVegetationModels =
        {
            ("tree", "tree/tree.glb", "tree/tree_hi.glb", 0.48f, 0.015f),
            ("bush_small", "bush/bush_small.glb", "bush/bush_small_hi.glb", 0.30f, 0.04f),
            ("bush_medium", "bush/bush_medium.glb", "bush/bush_medium_hi.glb", 0.30f, 0.04f),
            ("bush_large", "bush/bush_large.glb", "bush/bush_large_hi.glb", 0.30f, 0.04f),
            ("fir_sapling_a", "fir_sapling/fir_sapling_a.glb", "fir_sapling/fir_sapling_a_hi.glb", 0.30f, 0.04f),
            ("fir_sapling_b", "fir_sapling/fir_sapling_b.glb", "fir_sapling/fir_sapling_b_hi.glb", 0.30f, 0.04f),
            ("fir_sapling_c", "fir_sapling/fir_sapling_c.glb", "fir_sapling/fir_sapling_c_hi.glb", 0.30f, 0.04f),
        };

        private static readonly string[] GrassTuftKeys =
        {
            "grass_tuft_large_a", "grass_tuft_large_b",
            "grass_tuft_mid_a", "grass_tuft_mid_b", "grass_tuft_mid_c",
            "grass_tuft_small_a", "grass_tuft_tall_a", "grass_tuft_tall_b",
        };

        private static readonly string[] GrassChunkRelGlbs =
        {
            "grass_chunks_50_medium/chunk_0_0.glb",
            "grass_chunks_50_medium/chunk_0_1.glb",
            "grass_chunks_50_medium/chunk_0_2.glb",
            "grass_chunks_50_medium/chunk_1_0.glb",
            "grass_chunks_50_medium/chunk_1_1.glb",
            "grass_chunks_50_medium/chunk_1_2.glb",
            "grass_chunks_50_medium/chunk_2_0.glb",
            "grass_chunks_50_medium/chunk_2_1.glb",
            "grass_chunks_50_medium/chunk_2_2.glb",
        };

        [MenuItem("RuggedSim/Enable ROS2_FOR_UNITY Define")]
        public static void EnableRos2Define()
        {
            var target = NamedBuildTarget.Standalone;
            string current = PlayerSettings.GetScriptingDefineSymbols(target);
            var list = current.Split(new[] { ';' }, StringSplitOptions.RemoveEmptyEntries).ToList();
            if (!list.Contains("ROS2_FOR_UNITY"))
            {
                list.Add("ROS2_FOR_UNITY");
                PlayerSettings.SetScriptingDefineSymbols(target, string.Join(";", list));
                AssetDatabase.SaveAssets();
                Debug.Log("[RuggedSimSceneBuilder] Added ROS2_FOR_UNITY scripting define symbol for Standalone.");
            }
            else
            {
                Debug.Log("[RuggedSimSceneBuilder] ROS2_FOR_UNITY define already present.");
            }
        }

        [MenuItem("RuggedSim/Build All Prefabs & Main Scene")]
        public static void BuildAll()
        {
            EnableRos2Define();
            RuggedSimProjectSetup.SetupUrp();

            EnsureFolder(MatFolder);
            EnsureFolder(SettingsFolder);
            EnsureFolder(PhysMatFolder);
            EnsureFolder(SceneFolder);
            EnsureFolder(WorldPrefabsFolder);
            EnsureFolder(RobotPrefabsFolder);

            ConfigureTexturesAndModels();

            var terrainSoil = CreateOrUpdatePhysMat(PhysMatFolder + "/TerrainSoil.physicMaterial", 2.0f);
            var trackBunker = CreateOrUpdatePhysMat(PhysMatFolder + "/TrackBunker.physicMaterial", 1.0f);
            var trackVl400 = CreateOrUpdatePhysMat(PhysMatFolder + "/TrackVL400.physicMaterial", 2.0f);
            var hullSteel = CreateOrUpdatePhysMat(PhysMatFolder + "/HullSteel.physicMaterial", 0.3f);

            var terrainMat = CreateTerrainMaterial();
            var bunkerHullMat = CreateLitMaterial(MatFolder + "/BunkerHullMat.mat", new Color(0.88f, 0.89f, 0.90f), 0.42f, 0.06f);
            var bunkerTowerMat = CreateLitMaterial(MatFolder + "/BunkerTowerMat.mat", new Color(0.10f, 0.105f, 0.115f), 0.34f, 0.18f);
            var bunkerDarkMetalMat = CreateLitMaterial(MatFolder + "/BunkerDarkMetalMat.mat", new Color(0.14f, 0.145f, 0.155f), 0.25f, 0.25f);
            var bunkerLidarMat = CreateLitMaterial(MatFolder + "/BunkerLidarMat.mat", new Color(0.055f, 0.06f, 0.07f), 0.84f, 0.25f);
            var treadMat = CreateLitMaterial(MatFolder + "/TrackTreadMat.mat", new Color(0.09f, 0.095f, 0.10f), 0.20f, 0.02f);
            var greenMat = CreateLitMaterial(MatFolder + "/VL400GreenMat.mat", new Color(0.08f, 0.50f, 0.14f), 0.55f, 0.25f);
            var orangeMat = CreateLitMaterial(MatFolder + "/VL400OrangeMat.mat", new Color(0.88f, 0.42f, 0.04f), 0.50f, 0.15f);
            var silverMat = CreateLitMaterial(MatFolder + "/VL400SilverMat.mat", new Color(0.76f, 0.78f, 0.80f), 0.45f, 0.28f);
            var chassisMat = CreateLitMaterial(MatFolder + "/VL400ChassisMat.mat", new Color(0.56f, 0.57f, 0.58f), 0.30f, 0.10f);
            var wheelMat = CreateLitMaterial(MatFolder + "/TrackWheelMat.mat", new Color(0.24f, 0.24f, 0.26f), 0.30f, 0.22f);
            var sensorMat = CreateLitMaterial(MatFolder + "/SensorBodyMat.mat", new Color(0.18f, 0.19f, 0.21f), 0.60f, 0.55f);
            var smokeLitMat = CreateSmokeLitMaterial();
            var fireAddMat = CreateFireAdditiveMaterial();
            var emberMat = CreateEmberMaterial();
            var charredLogMat = CreateCharredLogMaterial();

            var fogShader = AssetDatabase.LoadAssetAtPath<ComputeShader>(FogShaderPath);
            if (fogShader == null)
            {
                Debug.LogWarning($"[RuggedSimSceneBuilder] Fog compute shader not found at {FogShaderPath}");
            }

            BuildTerrainPrefabs(terrainMat, terrainSoil);
            BuildVegetationPrefabs();
            var fogPrefab = BuildFogGeneratorPrefab(smokeLitMat, fireAddMat, emberMat, charredLogMat);
            BuildBunkerPrefab(bunkerHullMat, bunkerTowerMat, bunkerDarkMetalMat, bunkerLidarMat, treadMat, sensorMat, trackBunker, hullSteel, fogShader);
            BuildVl400Prefab(greenMat, orangeMat, silverMat, chassisMat, wheelMat, treadMat, sensorMat, trackVl400, hullSteel, fogShader);
            BuildMainScene(fogPrefab);

            AssetDatabase.SaveAssets();
            AssetDatabase.Refresh();
            Debug.Log("[RuggedSimSceneBuilder] Completed BuildAll: all prefabs, materials, and MainSimulation.unity generated.");
        }

        [MenuItem("RuggedSim/Build Linux Standalone Player")]
        public static void BuildLinuxPlayer()
        {
            string outDir = Path.GetFullPath(Path.Combine(Application.dataPath, "..", "Builds", "Linux"));
            if (Directory.Exists(outDir))
            {
                Directory.Delete(outDir, true);
            }
            Directory.CreateDirectory(outDir);

            string outExe = Path.Combine(outDir, "RuggedSim.x86_64");
            var options = new BuildPlayerOptions
            {
                scenes = new[] { MainScenePath },
                locationPathName = outExe,
                target = BuildTarget.StandaloneLinux64,
                options = BuildOptions.None,
            };

            BuildReport report = BuildPipeline.BuildPlayer(options);
            BuildSummary summary = report.summary;
            if (summary.result == BuildResult.Succeeded)
            {
                Debug.Log($"[RuggedSimSceneBuilder] Linux64 build SUCCEEDED: {outExe} ({summary.totalSize / (1024 * 1024)} MB)");
            }
            else
            {
                Debug.LogError($"[RuggedSimSceneBuilder] Linux64 build FAILED: {summary.result} (errors={summary.totalErrors})");
                if (Application.isBatchMode)
                {
                    EditorApplication.Exit(1);
                }
            }
        }

        private static void ConfigureTexturesAndModels()
        {
            ConfigureNormalMap(ImportedRoot + "/Textures/povrch1projekt_fin_u1_v1_normal.png", 2048, 8);
            ConfigureNormalMap(ImportedRoot + "/Textures/tree_bark_39_normal.png", 2048, 8);
            ConfigureNormalMap(CustomTexRoot + "/Terrain/ForestDetailNormal.png", 1024, 8);
            ConfigureNormalMap(CustomTexRoot + "/VFX/SmokeSheet_4x4_Normal.png", 1024, 4);

            ConfigureColorTex(ImportedRoot + "/Textures/povrch1projekt_fin_u1_v1_diffuse_2.png", 2048, 8, false, TextureWrapMode.Repeat);
            ConfigureColorTex(ImportedRoot + "/Textures/tree_bark_39_color.png", 2048, 8, false, TextureWrapMode.Repeat);
            ConfigureColorTex(CustomTexRoot + "/Terrain/ForestDetailAlbedo.png", 1024, 8, false, TextureWrapMode.Repeat);
            ConfigureColorTex(CustomTexRoot + "/Terrain/CharredBarkEmissive.png", 1024, 4, false, TextureWrapMode.Repeat);

            string msPath = CustomTexRoot + "/Terrain/TerrainMetallicSmoothness.png";
            if (AssetImporter.GetAtPath(msPath) is TextureImporter msi)
            {
                bool dirty = false;
                if (msi.sRGBTexture) { msi.sRGBTexture = false; dirty = true; }
                if (msi.maxTextureSize != 2048) { msi.maxTextureSize = 2048; dirty = true; }
                if (msi.anisoLevel != 8) { msi.anisoLevel = 8; dirty = true; }
                if (dirty) msi.SaveAndReimport();
            }

            ConfigureColorTex(CustomTexRoot + "/VFX/SmokeSheet_4x4.png", 1024, 4, true, TextureWrapMode.Clamp);
            ConfigureColorTex(CustomTexRoot + "/VFX/FireSheet_4x4.png", 1024, 4, true, TextureWrapMode.Clamp);
            ConfigureColorTex(CustomTexRoot + "/VFX/EmberSpark.png", 256, 2, true, TextureWrapMode.Clamp);

            foreach (string name in TerrainNames)
            {
                string path = $"{ImportedRoot}/Terrains/{name}.obj";
                if (AssetImporter.GetAtPath(path) is ModelImporter mi)
                {
                    bool dirty = false;
                    if (!mi.isReadable) { mi.isReadable = true; dirty = true; }
                    if (mi.materialImportMode != ModelImporterMaterialImportMode.None)
                    {
                        mi.materialImportMode = ModelImporterMaterialImportMode.None;
                        dirty = true;
                    }
                    if (mi.importNormals != ModelImporterNormals.Calculate)
                    {
                        mi.importNormals = ModelImporterNormals.Calculate;
                        dirty = true;
                    }
                    if (mi.normalCalculationMode != ModelImporterNormalCalculationMode.AngleWeighted)
                    {
                        mi.normalCalculationMode = ModelImporterNormalCalculationMode.AngleWeighted;
                        dirty = true;
                    }
                    if (Mathf.Abs(mi.normalSmoothingAngle - 85f) > 0.5f)
                    {
                        mi.normalSmoothingAngle = 85f;
                        dirty = true;
                    }
                    if (dirty) mi.SaveAndReimport();
                }
            }
        }

        private static void ConfigureNormalMap(string path, int maxSize, int aniso)
        {
            if (AssetImporter.GetAtPath(path) is TextureImporter ti)
            {
                bool dirty = false;
                if (ti.textureType != TextureImporterType.NormalMap) { ti.textureType = TextureImporterType.NormalMap; dirty = true; }
                if (ti.maxTextureSize != maxSize) { ti.maxTextureSize = maxSize; dirty = true; }
                if (ti.anisoLevel != aniso) { ti.anisoLevel = aniso; dirty = true; }
                if (dirty) ti.SaveAndReimport();
            }
        }

        private static void ConfigureColorTex(string path, int maxSize, int aniso, bool alphaIsTransparency, TextureWrapMode wrap)
        {
            if (AssetImporter.GetAtPath(path) is TextureImporter ti)
            {
                bool dirty = false;
                if (ti.maxTextureSize != maxSize) { ti.maxTextureSize = maxSize; dirty = true; }
                if (ti.anisoLevel != aniso) { ti.anisoLevel = aniso; dirty = true; }
                if (!ti.mipmapEnabled) { ti.mipmapEnabled = true; dirty = true; }
                if (ti.alphaIsTransparency != alphaIsTransparency) { ti.alphaIsTransparency = alphaIsTransparency; dirty = true; }
                if (ti.wrapMode != wrap) { ti.wrapMode = wrap; dirty = true; }
                if (dirty) ti.SaveAndReimport();
            }
        }

        private static PhysicsMaterial CreateOrUpdatePhysMat(string path, float mu)
        {
            var pm = AssetDatabase.LoadAssetAtPath<PhysicsMaterial>(path);
            if (pm == null)
            {
                pm = new PhysicsMaterial(Path.GetFileNameWithoutExtension(path));
                AssetDatabase.CreateAsset(pm, path);
            }
            pm.staticFriction = mu;
            pm.dynamicFriction = mu;
            pm.bounciness = 0f;
            pm.frictionCombine = PhysicsMaterialCombine.Minimum;
            pm.bounceCombine = PhysicsMaterialCombine.Minimum;
            EditorUtility.SetDirty(pm);
            AssetDatabase.SaveAssetIfDirty(pm);
            return pm;
        }

        private static Material CreateTerrainMaterial()
        {
            string path = MatFolder + "/TerrainMat.mat";
            var mat = AssetDatabase.LoadAssetAtPath<Material>(path);
            if (mat == null)
            {
                mat = new Material(Shader.Find("Universal Render Pipeline/Lit"));
                AssetDatabase.CreateAsset(mat, path);
            }
            var albedo = AssetDatabase.LoadAssetAtPath<Texture2D>(ImportedRoot + "/Textures/povrch1projekt_fin_u1_v1_diffuse_2.png");
            var normal = AssetDatabase.LoadAssetAtPath<Texture2D>(ImportedRoot + "/Textures/povrch1projekt_fin_u1_v1_normal.png");
            var detailAlbedo = AssetDatabase.LoadAssetAtPath<Texture2D>(CustomTexRoot + "/Terrain/ForestDetailAlbedo.png");
            var detailNormal = AssetDatabase.LoadAssetAtPath<Texture2D>(CustomTexRoot + "/Terrain/ForestDetailNormal.png");

            if (albedo != null)
            {
                mat.SetTexture("_BaseMap", albedo);
                mat.SetTextureScale("_BaseMap", new Vector2(10f, 10f));
            }
            mat.SetColor("_BaseColor", new Color(0.96f, 0.95f, 0.92f, 1f));
            if (normal != null)
            {
                mat.SetTexture("_BumpMap", normal);
                mat.SetTextureScale("_BumpMap", new Vector2(10f, 10f));
                mat.SetFloat("_BumpScale", 0.60f);
                mat.EnableKeyword("_NORMALMAP");
            }
            mat.SetTexture("_MetallicGlossMap", null);
            mat.DisableKeyword("_METALLICSPECGLOSSMAP");
            mat.SetFloat("_Smoothness", 0.06f);
            mat.SetFloat("_Metallic", 0.0f);
            if (detailAlbedo != null && detailNormal != null)
            {
                mat.SetTexture("_DetailAlbedoMap", detailAlbedo);
                mat.SetTextureScale("_DetailAlbedoMap", new Vector2(32f, 32f));
                mat.SetFloat("_DetailAlbedoMapScale", 0.16f);
                mat.SetTexture("_DetailNormalMap", detailNormal);
                mat.SetFloat("_DetailNormalMapScale", 0.30f);
                mat.EnableKeyword("_DETAIL_MULX2");
            }
            EditorUtility.SetDirty(mat);
            return mat;
        }

        private static Material CreateLitMaterial(string path, Color color, float smoothness, float metallic)
        {
            var mat = AssetDatabase.LoadAssetAtPath<Material>(path);
            if (mat == null)
            {
                mat = new Material(Shader.Find("Universal Render Pipeline/Lit"));
                AssetDatabase.CreateAsset(mat, path);
            }
            mat.SetColor("_BaseColor", color);
            mat.SetFloat("_Smoothness", smoothness);
            mat.SetFloat("_Metallic", metallic);
            EditorUtility.SetDirty(mat);
            return mat;
        }

        private static Material CreateSmokeLitMaterial()
        {
            string path = MatFolder + "/SmokeLitMat.mat";
            var mat = AssetDatabase.LoadAssetAtPath<Material>(path);
            Shader sh = Shader.Find("Universal Render Pipeline/Particles/Unlit");
            if (mat == null)
            {
                mat = new Material(sh);
                AssetDatabase.CreateAsset(mat, path);
            }
            else
            {
                mat.shader = sh;
            }
            var albedo = AssetDatabase.LoadAssetAtPath<Texture2D>(CustomTexRoot + "/VFX/SmokeSheet_4x4.png");
            if (albedo != null) mat.SetTexture("_BaseMap", albedo);
            mat.SetTexture("_BumpMap", null);
            mat.DisableKeyword("_NORMALMAP");
            mat.SetColor("_BaseColor", Color.white);
            mat.SetFloat("_ColorMode", 0f);
            mat.SetFloat("_Surface", 1f); // Transparent
            mat.SetFloat("_Blend", 0f);   // Alpha
            mat.SetFloat("_SrcBlend", (float)BlendMode.SrcAlpha);
            mat.SetFloat("_DstBlend", (float)BlendMode.OneMinusSrcAlpha);
            mat.SetFloat("_ZWrite", 0f);
            mat.SetFloat("_Cull", 0f);
            mat.SetFloat("_SoftParticlesEnabled", 1f);
            mat.SetFloat("_SoftParticlesNearFadeDistance", 0.25f);
            mat.SetFloat("_SoftParticlesFarFadeDistance", 2.0f);
            mat.SetVector("_SoftParticleFadeParams", new Vector4(0.25f, 1f / (2.0f - 0.25f), 0f, 0f));
            mat.EnableKeyword("_SURFACE_TYPE_TRANSPARENT");
            mat.EnableKeyword("_SOFTPARTICLES_ON");
            mat.SetOverrideTag("RenderType", "Transparent");
            mat.renderQueue = 3000;
            EditorUtility.SetDirty(mat);
            return mat;
        }

        private static Material CreateFireAdditiveMaterial()
        {
            string path = MatFolder + "/FireAdditiveMat.mat";
            var mat = AssetDatabase.LoadAssetAtPath<Material>(path);
            Shader sh = Shader.Find("Universal Render Pipeline/Particles/Unlit");
            if (mat == null)
            {
                mat = new Material(sh);
                AssetDatabase.CreateAsset(mat, path);
            }
            else
            {
                mat.shader = sh;
            }
            var tex = AssetDatabase.LoadAssetAtPath<Texture2D>(CustomTexRoot + "/VFX/FireSheet_4x4.png");
            if (tex != null) mat.SetTexture("_BaseMap", tex);
            mat.SetColor("_BaseColor", new Color(2.6f, 1.5f, 0.55f, 1.0f));
            mat.SetFloat("_Surface", 1f);
            mat.SetFloat("_Blend", 2f); // Additive
            mat.SetFloat("_SrcBlend", (float)BlendMode.SrcAlpha);
            mat.SetFloat("_DstBlend", (float)BlendMode.One);
            mat.SetFloat("_ZWrite", 0f);
            mat.SetFloat("_Cull", 0f);
            mat.SetFloat("_SoftParticlesEnabled", 1f);
            mat.SetFloat("_SoftParticlesNearFadeDistance", 0.15f);
            mat.SetFloat("_SoftParticlesFarFadeDistance", 1.2f);
            mat.SetVector("_SoftParticleFadeParams", new Vector4(0.15f, 1f / (1.2f - 0.15f), 0f, 0f));
            mat.EnableKeyword("_SURFACE_TYPE_TRANSPARENT");
            mat.EnableKeyword("_SOFTPARTICLES_ON");
            mat.EnableKeyword("_BLENDMODE_ADD");
            mat.SetOverrideTag("RenderType", "Transparent");
            mat.renderQueue = 3005;
            EditorUtility.SetDirty(mat);
            return mat;
        }

        private static Material CreateEmberMaterial()
        {
            string path = MatFolder + "/EmberMat.mat";
            var mat = AssetDatabase.LoadAssetAtPath<Material>(path);
            Shader sh = Shader.Find("Universal Render Pipeline/Particles/Unlit");
            if (mat == null)
            {
                mat = new Material(sh);
                AssetDatabase.CreateAsset(mat, path);
            }
            else
            {
                mat.shader = sh;
            }
            var tex = AssetDatabase.LoadAssetAtPath<Texture2D>(CustomTexRoot + "/VFX/EmberSpark.png");
            if (tex != null) mat.SetTexture("_BaseMap", tex);
            mat.SetColor("_BaseColor", new Color(4.0f, 1.9f, 0.4f, 1.0f));
            mat.SetFloat("_Surface", 1f);
            mat.SetFloat("_Blend", 2f);
            mat.SetFloat("_SrcBlend", (float)BlendMode.SrcAlpha);
            mat.SetFloat("_DstBlend", (float)BlendMode.One);
            mat.SetFloat("_ZWrite", 0f);
            mat.SetFloat("_Cull", 0f);
            mat.EnableKeyword("_SURFACE_TYPE_TRANSPARENT");
            mat.EnableKeyword("_BLENDMODE_ADD");
            mat.SetOverrideTag("RenderType", "Transparent");
            mat.renderQueue = 3010;
            EditorUtility.SetDirty(mat);
            return mat;
        }

        private static Material CreateCharredLogMaterial()
        {
            string path = MatFolder + "/CharredLogMat.mat";
            var mat = AssetDatabase.LoadAssetAtPath<Material>(path);
            if (mat == null)
            {
                mat = new Material(Shader.Find("Universal Render Pipeline/Lit"));
                AssetDatabase.CreateAsset(mat, path);
            }
            var barkAlbedo = AssetDatabase.LoadAssetAtPath<Texture2D>(ImportedRoot + "/Textures/tree_bark_39_color.png");
            var barkNormal = AssetDatabase.LoadAssetAtPath<Texture2D>(ImportedRoot + "/Textures/tree_bark_39_normal.png");
            var emissive = AssetDatabase.LoadAssetAtPath<Texture2D>(CustomTexRoot + "/Terrain/CharredBarkEmissive.png");
            if (barkAlbedo != null) mat.SetTexture("_BaseMap", barkAlbedo);
            mat.SetColor("_BaseColor", new Color(0.14f, 0.12f, 0.11f, 1f));
            if (barkNormal != null)
            {
                mat.SetTexture("_BumpMap", barkNormal);
                mat.EnableKeyword("_NORMALMAP");
            }
            if (emissive != null)
            {
                mat.SetTexture("_EmissionMap", emissive);
                mat.SetColor("_EmissionColor", new Color(3.5f, 0.85f, 0.08f));
                mat.EnableKeyword("_EMISSION");
                mat.globalIlluminationFlags = MaterialGlobalIlluminationFlags.RealtimeEmissive;
            }
            mat.SetFloat("_Smoothness", 0.08f);
            mat.SetFloat("_Metallic", 0.0f);
            EditorUtility.SetDirty(mat);
            return mat;
        }

        private static void BuildTerrainPrefabs(Material terrainMat, PhysicsMaterial soilPhysMat)
        {
            string smoothMeshFolder = MatFolder + "/TerrainMeshes";
            EnsureFolder(smoothMeshFolder);

            foreach (string name in TerrainNames)
            {
                string objPath = $"{ImportedRoot}/Terrains/{name}.obj";
                var src = AssetDatabase.LoadAssetAtPath<GameObject>(objPath);
                if (src == null)
                {
                    Debug.LogError($"[RuggedSimSceneBuilder] Missing terrain OBJ: {objPath}");
                    continue;
                }

                var root = new GameObject(name);

                var meshInst = (GameObject)PrefabUtility.InstantiatePrefab(src);
                meshInst.name = "LOD1_Collider";
                meshInst.transform.SetParent(root.transform, false);
                SetLayerRecursive(meshInst, SensorColliderLayer);

                Bounds colBounds = new Bounds();
                bool hasBounds = false;
                int meshIdx = 0;
                foreach (var mf in meshInst.GetComponentsInChildren<MeshFilter>(true))
                {
                    if (mf.sharedMesh == null) continue;
                    Mesh smoothed = CreateSmoothedTerrainMesh(mf.sharedMesh, $"{smoothMeshFolder}/{name}_{meshIdx}.asset");
                    meshIdx++;
                    mf.sharedMesh = smoothed;

                    var mr = mf.GetComponent<MeshRenderer>();
                    if (mr != null)
                    {
                        mr.sharedMaterial = terrainMat;
                        mr.shadowCastingMode = ShadowCastingMode.Off;
                        mr.receiveShadows = false;
                        mr.gameObject.layer = SensorColliderLayer;
                        if (!hasBounds) { colBounds = mr.bounds; hasBounds = true; }
                        else colBounds.Encapsulate(mr.bounds);
                    }
                    var mc = mf.gameObject.AddComponent<MeshCollider>();
                    mc.sharedMesh = smoothed;
                    mc.material = soilPhysMat;
                    mc.convex = false;
                }

                // Clean up legacy monolithic high-res terrain asset if present
                string legacyHiPath = $"{smoothMeshFolder}/{name}_hires.asset";
                if (AssetDatabase.LoadAssetAtPath<Mesh>(legacyHiPath) != null)
                {
                    AssetDatabase.DeleteAsset(legacyHiPath);
                }

                // Seamless 4x4 tiled high-density heightfield visuals on VisualDetailLayer (Layer 8)
                // so URP frustum culling skips off-screen terrain in Main, SSAO, and shadow passes.
                string bytesPath = Path.GetFullPath(Path.Combine(Application.dataPath, "..", "Assets", "RuggedSim", "ImportedAssets", "Terrains_HighRes", $"{name}.bytes"));
                int tileCount = 0;
                Bounds hiBounds = new Bounds();
                bool hasHiBounds = false;
                if (File.Exists(bytesPath))
                {
                    Mesh[] tileMeshes = CreateHighResTerrainTilesFromBytes(bytesPath, smoothMeshFolder, name, 4);
                    tileCount = tileMeshes.Length;
                    int idx = 0;
                    for (int ty = 0; ty < 4; ty++)
                    {
                        for (int tx = 0; tx < 4; tx++)
                        {
                            var tileGo = new GameObject($"LOD0_Tile_{tx}_{ty}");
                            tileGo.layer = VisualDetailLayer;
                            tileGo.transform.SetParent(root.transform, false);
                            var tileMf = tileGo.AddComponent<MeshFilter>();
                            tileMf.sharedMesh = tileMeshes[idx++];
                            var tileMr = tileGo.AddComponent<MeshRenderer>();
                            tileMr.sharedMaterial = terrainMat;
                            tileMr.shadowCastingMode = ShadowCastingMode.On;
                            tileMr.receiveShadows = true;
                            if (!hasHiBounds) { hiBounds = tileMr.bounds; hasHiBounds = true; }
                            else hiBounds.Encapsulate(tileMr.bounds);
                        }
                    }
                }

                string prefabPath = $"{WorldPrefabsFolder}/{name}.prefab";
                PrefabUtility.SaveAsPrefabAsset(root, prefabPath);
                if (name == "ground-50-medium" || name == "ground-100-hard")
                {
                    Debug.Log($"[BoundsCheck] {name}: colliderBounds={colBounds.center}/{colBounds.size} | hiResTiles={tileCount} bounds={hiBounds.center}/{hiBounds.size}");
                }
                UnityEngine.Object.DestroyImmediate(root);
            }
        }

        private static Mesh[] CreateHighResTerrainTilesFromBytes(string bytesPath, string folder, string name, int tilesPerSide)
        {
            byte[] data = File.ReadAllBytes(bytesPath);
            int nx, ny;
            float minX, maxX, minY, maxY;
            float[] heights;

            using (var ms = new MemoryStream(data))
            using (var br = new BinaryReader(ms))
            {
                nx = br.ReadInt32();
                ny = br.ReadInt32();
                minX = br.ReadSingle();
                maxX = br.ReadSingle();
                minY = br.ReadSingle();
                maxY = br.ReadSingle();
                heights = new float[nx * ny];
                for (int i = 0; i < heights.Length; i++)
                    heights[i] = br.ReadSingle();
            }

            float dx = (maxX - minX) / (nx - 1);
            float dy = (maxY - minY) / (ny - 1);

            var globalVerts = new Vector3[nx * ny];
            var globalUvs = new Vector2[nx * ny];
            var globalNorms = new Vector3[nx * ny];

            for (int iy = 0; iy < ny; iy++)
            {
                float ry = minY + iy * dy;
                float vCoord = (float)iy / (ny - 1);
                for (int ix = 0; ix < nx; ix++)
                {
                    float rx = minX + ix * dx;
                    int idx = iy * nx + ix;
                    float rz = heights[idx];
                    globalVerts[idx] = RosCoordinateConversion.RosToUnityPosition(new Vector3(rx, ry, rz));
                    globalUvs[idx] = new Vector2((float)ix / (nx - 1), vCoord);
                }
            }

            // Exact continuous central-difference normals computed globally so tile borders have 0 mm seam
            for (int iy = 0; iy < ny; iy++)
            {
                int ym = Math.Max(0, iy - 1);
                int yp = Math.Min(ny - 1, iy + 1);
                for (int ix = 0; ix < nx; ix++)
                {
                    int xm = Math.Max(0, ix - 1);
                    int xp = Math.Min(nx - 1, ix + 1);
                    Vector3 tX = globalVerts[iy * nx + xp] - globalVerts[iy * nx + xm];
                    Vector3 tY = globalVerts[yp * nx + ix] - globalVerts[ym * nx + ix];
                    Vector3 n = Vector3.Cross(tY, tX);
                    if (n.y < 0f) n = -n;
                    globalNorms[iy * nx + ix] = n.sqrMagnitude > 1e-10f ? n.normalized : Vector3.up;
                }
            }

            var result = new Mesh[tilesPerSide * tilesPerSide];
            int outIdx = 0;
            for (int ty = 0; ty < tilesPerSide; ty++)
            {
                int y0 = ty * (ny - 1) / tilesPerSide;
                int y1 = (ty + 1) * (ny - 1) / tilesPerSide;
                int subNy = y1 - y0 + 1;

                for (int tx = 0; tx < tilesPerSide; tx++)
                {
                    int x0 = tx * (nx - 1) / tilesPerSide;
                    int x1 = (tx + 1) * (nx - 1) / tilesPerSide;
                    int subNx = x1 - x0 + 1;

                    int vCount = subNx * subNy;
                    var subVerts = new Vector3[vCount];
                    var subUvs = new Vector2[vCount];
                    var subNorms = new Vector3[vCount];

                    for (int sy = 0; sy < subNy; sy++)
                    {
                        int gy = y0 + sy;
                        for (int sx = 0; sx < subNx; sx++)
                        {
                            int gx = x0 + sx;
                            int gIdx = gy * nx + gx;
                            int sIdx = sy * subNx + sx;
                            subVerts[sIdx] = globalVerts[gIdx];
                            subUvs[sIdx] = globalUvs[gIdx];
                            subNorms[sIdx] = globalNorms[gIdx];
                        }
                    }

                    int[] tris = new int[(subNx - 1) * (subNy - 1) * 6];
                    int t = 0;
                    for (int sy = 0; sy < subNy - 1; sy++)
                    {
                        for (int sx = 0; sx < subNx - 1; sx++)
                        {
                            int i00 = sy * subNx + sx;
                            int i10 = i00 + 1;
                            int i01 = i00 + subNx;
                            int i11 = i01 + 1;

                            tris[t++] = i00;
                            tris[t++] = i01;
                            tris[t++] = i10;

                            tris[t++] = i10;
                            tris[t++] = i01;
                            tris[t++] = i11;
                        }
                    }

                    string tilePath = $"{folder}/{name}_hires_t{tx}_{ty}.asset";
                    var mesh = new Mesh
                    {
                        name = Path.GetFileNameWithoutExtension(tilePath),
                        indexFormat = vCount > 65535 ? IndexFormat.UInt32 : IndexFormat.UInt16,
                        vertices = subVerts,
                        normals = subNorms,
                        uv = subUvs,
                        triangles = tris,
                    };
                    mesh.RecalculateTangents();
                    mesh.RecalculateBounds();

                    var existing = AssetDatabase.LoadAssetAtPath<Mesh>(tilePath);
                    if (existing != null) AssetDatabase.DeleteAsset(tilePath);
                    AssetDatabase.CreateAsset(mesh, tilePath);
                    result[outIdx++] = mesh;
                }
            }

            return result;
        }

        private static Mesh CreateSmoothedTerrainMesh(Mesh src, string assetPath)
        {
            var mesh = UnityEngine.Object.Instantiate(src);
            mesh.name = Path.GetFileNameWithoutExtension(assetPath);

            Vector3[] verts = mesh.vertices;
            int[] tris = mesh.triangles;
            var accum = new System.Collections.Generic.Dictionary<Vector3Int, Vector3>(verts.Length);

            // Accumulate area-weighted face normals across vertices sharing the same quantized position (1 mm)
            for (int t = 0; t + 2 < tris.Length; t += 3)
            {
                Vector3 v0 = verts[tris[t]];
                Vector3 v1 = verts[tris[t + 1]];
                Vector3 v2 = verts[tris[t + 2]];
                Vector3 fn = Vector3.Cross(v1 - v0, v2 - v0);
                for (int k = 0; k < 3; k++)
                {
                    Vector3 v = verts[tris[t + k]];
                    var key = new Vector3Int(
                        Mathf.RoundToInt(v.x * 1000f),
                        Mathf.RoundToInt(v.y * 1000f),
                        Mathf.RoundToInt(v.z * 1000f));
                    if (accum.TryGetValue(key, out Vector3 prev))
                        accum[key] = prev + fn;
                    else
                        accum[key] = fn;
                }
            }

            Vector3[] smoothNormals = new Vector3[verts.Length];
            for (int i = 0; i < verts.Length; i++)
            {
                Vector3 v = verts[i];
                var key = new Vector3Int(
                    Mathf.RoundToInt(v.x * 1000f),
                    Mathf.RoundToInt(v.y * 1000f),
                    Mathf.RoundToInt(v.z * 1000f));
                Vector3 n = accum.TryGetValue(key, out Vector3 sum) ? sum : Vector3.up;
                smoothNormals[i] = n.sqrMagnitude > 1e-10f ? n.normalized : Vector3.up;
            }

            mesh.normals = smoothNormals;
            mesh.RecalculateTangents();
            mesh.RecalculateBounds();

            var existing = AssetDatabase.LoadAssetAtPath<Mesh>(assetPath);
            if (existing != null) AssetDatabase.DeleteAsset(assetPath);
            AssetDatabase.CreateAsset(mesh, assetPath);
            return mesh;
        }

        private static void BuildVegetationPrefabs()
        {
            // Maps ROS Z-up (+X fwd, +Y left, +Z up) to Unity Y-up (-Y right, +Z up->+Y, +X fwd->+Z).
            Quaternion rosToUnityBasis = Quaternion.Euler(0f, -90f, 0f) * Quaternion.Euler(-90f, 0f, 0f);

            // 1. High-res LOD0 + optimized LOD1 trees, bushes, saplings with wind sway & shadows
            foreach (var (key, relGlb, hiResRelGlb, lod0Height, lod1Height) in LodVegetationModels)
            {
                var root = new GameObject(key);
                var visual = new GameObject("Visual");
                visual.transform.SetParent(root.transform, false);
                visual.transform.localRotation = rosToUnityBasis;
                var wind = visual.AddComponent<FoliageWindAnimator>();
                wind.baseAmplitudeDeg = key == "tree" ? 0.9f : 1.5f;

                var lodGroup = visual.AddComponent<LODGroup>();
                lodGroup.fadeMode = LODFadeMode.None;
                lodGroup.animateCrossFading = false;

                string hiPath = $"{ImportedRoot}/Models_HighRes/{hiResRelGlb}";
                string loPath = $"{ImportedRoot}/Models/{relGlb}";
                var hiSrc = AssetDatabase.LoadAssetAtPath<GameObject>(hiPath);
                var loSrc = AssetDatabase.LoadAssetAtPath<GameObject>(loPath);

                Renderer[] hiRenderers = Array.Empty<Renderer>();
                Renderer[] shadowProxyRenderers = Array.Empty<Renderer>();
                Renderer[] loRenderers = Array.Empty<Renderer>();
                Bounds b = new Bounds();
                bool hasBounds = false;

                if (hiSrc != null)
                {
                    var hiInst = (GameObject)PrefabUtility.InstantiatePrefab(hiSrc);
                    hiInst.name = "LOD0";
                    hiInst.transform.SetParent(visual.transform, false);
                    SetLayerRecursive(hiInst, VisualDetailLayer);
                    hiRenderers = hiInst.GetComponentsInChildren<Renderer>(true);
                    foreach (var r in hiRenderers)
                    {
                        r.shadowCastingMode = loSrc != null ? ShadowCastingMode.Off : ShadowCastingMode.On;
                        r.receiveShadows = true;
                        if (!hasBounds) { b = r.bounds; hasBounds = true; }
                        else b.Encapsulate(r.bounds);
                    }

                    if (loSrc != null)
                    {
                        var shadowProxy = (GameObject)PrefabUtility.InstantiatePrefab(loSrc);
                        shadowProxy.name = "LOD0_ShadowProxy";
                        shadowProxy.transform.SetParent(visual.transform, false);
                        SetLayerRecursive(shadowProxy, VisualDetailLayer);
                        shadowProxyRenderers = shadowProxy.GetComponentsInChildren<Renderer>(true);
                        foreach (var r in shadowProxyRenderers)
                        {
                            r.shadowCastingMode = ShadowCastingMode.ShadowsOnly;
                            r.receiveShadows = false;
                        }
                    }
                }

                if (loSrc != null)
                {
                    var loInst = (GameObject)PrefabUtility.InstantiatePrefab(loSrc);
                    loInst.name = hiSrc != null ? "LOD1" : "LOD0";
                    loInst.transform.SetParent(visual.transform, false);
                    SetLayerRecursive(loInst, VisualDetailLayer);
                    loRenderers = loInst.GetComponentsInChildren<Renderer>(true);
                    foreach (var r in loRenderers)
                    {
                        r.shadowCastingMode = ShadowCastingMode.On;
                        r.receiveShadows = true;
                        if (!hasBounds) { b = r.bounds; hasBounds = true; }
                        else b.Encapsulate(r.bounds);
                    }
                }
                else
                {
                    Debug.LogWarning($"[RuggedSimSceneBuilder] Missing GLB asset: {loPath}");
                }

                // Dedicated SensorProxy on Layer 10 (outside LODGroup) for LiDAR/ZED2i depth only
                var sensorSrc = loSrc != null ? loSrc : hiSrc;
                if (sensorSrc != null)
                {
                    var sensorProxy = (GameObject)PrefabUtility.InstantiatePrefab(sensorSrc);
                    sensorProxy.name = "SensorProxy";
                    sensorProxy.transform.SetParent(visual.transform, false);
                    SetLayerRecursive(sensorProxy, SensorColliderLayer);
                    foreach (var r in sensorProxy.GetComponentsInChildren<Renderer>(true))
                    {
                        r.shadowCastingMode = ShadowCastingMode.Off;
                        r.receiveShadows = false;
                    }
                }

                if (hiRenderers.Length > 0 && loRenderers.Length > 0)
                {
                    var lod0Combined = new Renderer[hiRenderers.Length + shadowProxyRenderers.Length];
                    Array.Copy(hiRenderers, 0, lod0Combined, 0, hiRenderers.Length);
                    if (shadowProxyRenderers.Length > 0)
                        Array.Copy(shadowProxyRenderers, 0, lod0Combined, hiRenderers.Length, shadowProxyRenderers.Length);

                    lodGroup.SetLODs(new[]
                    {
                        new LOD(lod0Height, lod0Combined),
                        new LOD(lod1Height, loRenderers),
                    });
                }
                else if (loRenderers.Length > 0)
                {
                    lodGroup.SetLODs(new[] { new LOD(lod1Height, loRenderers) });
                }
                lodGroup.RecalculateBounds();

                string prefabPath = $"{WorldPrefabsFolder}/{key}.prefab";
                PrefabUtility.SaveAsPrefabAsset(root, prefabPath);
                if (key == "tree" || key == "bush_medium")
                {
                    Debug.Log($"[BoundsCheck] {key} (hiLOD={hiRenderers.Length > 0}): center={b.center}, size={b.size}");
                }
                UnityEngine.Object.DestroyImmediate(root);
            }

            // 2. Mossy forest boulder prefab
            {
                string rockPath = $"{ImportedRoot}/Models/rock/rock.glb";
                var rockSrc = AssetDatabase.LoadAssetAtPath<GameObject>(rockPath);
                if (rockSrc != null)
                {
                    var root = new GameObject("rock");
                    var visual = new GameObject("Visual");
                    visual.transform.SetParent(root.transform, false);
                    visual.transform.localRotation = rosToUnityBasis;
                    var inst = (GameObject)PrefabUtility.InstantiatePrefab(rockSrc);
                    inst.transform.SetParent(visual.transform, false);
                    foreach (var r in inst.GetComponentsInChildren<Renderer>(true))
                    {
                        r.shadowCastingMode = ShadowCastingMode.On;
                        r.receiveShadows = true;
                    }
                    PrefabUtility.SaveAsPrefabAsset(root, $"{WorldPrefabsFolder}/rock.prefab");
                    UnityEngine.Object.DestroyImmediate(root);
                }
                else
                {
                    Debug.LogWarning($"[RuggedSimSceneBuilder] Missing rock GLB: {rockPath}");
                }
            }

            // 3. Individual grass tuft prefabs (used by GPU-instanced ForestDetailPopulator)
            foreach (string gKey in GrassTuftKeys)
            {
                string glbPath = $"{ImportedRoot}/Models/grass_tuft/{gKey}.glb";
                var src = AssetDatabase.LoadAssetAtPath<GameObject>(glbPath);
                if (src == null)
                {
                    Debug.LogWarning($"[RuggedSimSceneBuilder] Missing grass tuft GLB: {glbPath}");
                    continue;
                }
                var root = new GameObject(gKey);
                var visual = new GameObject("Visual");
                visual.transform.SetParent(root.transform, false);
                visual.transform.localRotation = Quaternion.identity; // grass_tuft_*.glb meshes are already Y-up
                var inst = (GameObject)PrefabUtility.InstantiatePrefab(src);
                inst.transform.SetParent(visual.transform, false);
                SetLayerRecursive(root, VisualDetailLayer);
                foreach (var r in inst.GetComponentsInChildren<Renderer>(true))
                {
                    r.shadowCastingMode = ShadowCastingMode.Off;
                    r.receiveShadows = true;
                    if (r.sharedMaterial != null)
                    {
                        r.sharedMaterial.enableInstancing = true;
                    }
                }
                PrefabUtility.SaveAsPrefabAsset(root, $"{WorldPrefabsFolder}/{gKey}.prefab");
                UnityEngine.Object.DestroyImmediate(root);
            }

            // 4. Existing chunked grass prefab for forest_ground-50-medium (on Layer 8 VisualDetail)
            {
                var root = new GameObject("grass_chunks_50_medium");
                var visual = new GameObject("Visual");
                visual.transform.SetParent(root.transform, false);
                visual.transform.localRotation = rosToUnityBasis;
                Bounds b = new Bounds();
                bool hasBounds = false;
                foreach (string rel in GrassChunkRelGlbs)
                {
                    string glbPath = $"{ImportedRoot}/Models/{rel}";
                    var src = AssetDatabase.LoadAssetAtPath<GameObject>(glbPath);
                    if (src == null) continue;
                    var inst = (GameObject)PrefabUtility.InstantiatePrefab(src);
                    inst.transform.SetParent(visual.transform, false);
                    foreach (var r in inst.GetComponentsInChildren<Renderer>(true))
                    {
                        r.shadowCastingMode = ShadowCastingMode.Off;
                        r.receiveShadows = true;
                        if (!hasBounds) { b = r.bounds; hasBounds = true; }
                        else b.Encapsulate(r.bounds);
                    }
                }
                SetLayerRecursive(root, VisualDetailLayer);
                PrefabUtility.SaveAsPrefabAsset(root, $"{WorldPrefabsFolder}/grass_chunks_50_medium.prefab");
                Debug.Log($"[BoundsCheck] grass_chunks_50_medium: center={b.center}, size={b.size}");
                UnityEngine.Object.DestroyImmediate(root);
            }
        }

        private static GameObject BuildFogGeneratorPrefab(
            Material smokeLitMat, Material fireAddMat, Material emberMat, Material charredLogMat)
        {
            var root = new GameObject("FogGenerator");
            var fog = root.AddComponent<FogPlumeModel>();

            // WildfireBase: crossed charred logs + glowing coal bed + flames + sparks + lights
            var baseGo = new GameObject("WildfireBase");
            baseGo.transform.SetParent(root.transform, false);
            baseGo.transform.localPosition = new Vector3(0f, -2.5f, 0f);
            fog.wildfireBaseRoot = baseGo.transform;

            var coalRenderers = new System.Collections.Generic.List<Renderer>();
            var coalGo = GameObject.CreatePrimitive(PrimitiveType.Cylinder);
            coalGo.name = "CoalBed";
            coalGo.transform.SetParent(baseGo.transform, false);
            coalGo.transform.localPosition = new Vector3(0f, 0.06f, 0f);
            coalGo.transform.localScale = new Vector3(2.2f, 0.08f, 2.2f);
            coalGo.layer = VisualDetailLayer;
            UnityEngine.Object.DestroyImmediate(coalGo.GetComponent<Collider>());
            var coalRen = coalGo.GetComponent<Renderer>();
            coalRen.sharedMaterial = charredLogMat;
            coalRen.shadowCastingMode = ShadowCastingMode.Off;
            coalRen.receiveShadows = true;
            coalRenderers.Add(coalRen);

            Vector3[] logPos =
            {
                new Vector3( 0.00f, 0.16f,  0.00f),
                new Vector3( 0.25f, 0.20f, -0.18f),
                new Vector3(-0.30f, 0.19f,  0.22f),
                new Vector3( 0.12f, 0.28f,  0.25f),
                new Vector3(-0.22f, 0.26f, -0.26f),
            };
            Vector3[] logRot =
            {
                new Vector3(84f,  15f, 0f),
                new Vector3(78f,  72f, 0f),
                new Vector3(80f, 138f, 0f),
                new Vector3(72f, 210f, 0f),
                new Vector3(75f, 295f, 0f),
            };
            for (int i = 0; i < logPos.Length; i++)
            {
                var log = GameObject.CreatePrimitive(PrimitiveType.Cylinder);
                log.name = $"CharredLog_{i}";
                log.transform.SetParent(baseGo.transform, false);
                log.transform.localPosition = logPos[i];
                log.transform.localRotation = Quaternion.Euler(logRot[i]);
                log.transform.localScale = new Vector3(0.22f, 0.95f + (i % 2) * 0.18f, 0.22f);
                log.layer = VisualDetailLayer;
                UnityEngine.Object.DestroyImmediate(log.GetComponent<Collider>());
                var lr = log.GetComponent<Renderer>();
                lr.sharedMaterial = charredLogMat;
                lr.shadowCastingMode = ShadowCastingMode.On;
                lr.receiveShadows = true;
                coalRenderers.Add(lr);
            }
            fog.glowingCoalRenderers = coalRenderers.ToArray();

            // 1. FireCoreParticles (intense incandescent core tongues)
            var fireCoreGo = new GameObject("FireCoreParticles");
            fireCoreGo.transform.SetParent(baseGo.transform, false);
            fireCoreGo.transform.localPosition = new Vector3(0f, 0.25f, 0f);
            fireCoreGo.layer = VfxSmokeFireLayer;
            var fireCorePs = fireCoreGo.AddComponent<ParticleSystem>();
            ConfigureFirePs(fireCorePs, fireAddMat, rate: 55f, lifeMin: 0.45f, lifeMax: 0.78f, sizeMin: 0.95f, sizeMax: 1.55f, speedMin: 1.4f, speedMax: 2.8f, radius: 0.65f, tint: new Color(1.0f, 0.92f, 0.72f, 1.0f));
            fog.fireCoreParticles = fireCorePs;

            // 2. FireOuterParticles (wider turbulent orange-crimson outer flames)
            var fireOuterGo = new GameObject("FireOuterParticles");
            fireOuterGo.transform.SetParent(baseGo.transform, false);
            fireOuterGo.transform.localPosition = new Vector3(0f, 0.22f, 0f);
            fireOuterGo.layer = VfxSmokeFireLayer;
            var fireOuterPs = fireOuterGo.AddComponent<ParticleSystem>();
            ConfigureFirePs(fireOuterPs, fireAddMat, rate: 65f, lifeMin: 0.60f, lifeMax: 1.05f, sizeMin: 1.35f, sizeMax: 2.25f, speedMin: 1.1f, speedMax: 2.4f, radius: 1.05f, tint: new Color(1.0f, 0.45f, 0.14f, 0.92f));
            fog.fireOuterParticles = fireOuterPs;

            // 3. EmberSparksParticles (HDR glowing sparks drifting downwind)
            var emberGo = new GameObject("EmberSparksParticles");
            emberGo.transform.SetParent(baseGo.transform, false);
            emberGo.transform.localPosition = new Vector3(0f, 0.45f, 0f);
            emberGo.layer = VfxSmokeFireLayer;
            var emberPs = emberGo.AddComponent<ParticleSystem>();
            ConfigureEmberPs(emberPs, emberMat);
            fog.emberSparksParticles = emberPs;

            // 4. FireSootParticles (dark wispy soot immediately above flames)
            var sootGo = new GameObject("FireSootParticles");
            sootGo.transform.SetParent(baseGo.transform, false);
            sootGo.transform.localPosition = new Vector3(0f, 1.05f, 0f);
            sootGo.layer = VfxSmokeFireLayer;
            var sootPs = sootGo.AddComponent<ParticleSystem>();
            ConfigureSmokeStagePs(sootPs, smokeLitMat, rate: 16f, lifeMin: 1.4f, lifeMax: 2.2f, sizeMin: 1.3f, sizeMax: 2.0f, radius: 0.9f, maxParticles: 80, noiseStrength: 0.45f, tintStart: new Color(0.42f, 0.26f, 0.18f, 0.58f), tintEnd: new Color(0.38f, 0.35f, 0.32f, 0.0f));
            fog.fireSootParticles = sootPs;

            // 5. Six overlapping soft-particle smoke plume stages coupled to EvalPlumeOffsetRos
            var stages = new ParticleSystem[6];
            float[] stageLives = { 2.0f, 2.5f, 3.0f, 3.4f, 3.6f, 3.8f };
            float[] stageSizeMin = { 1.3f, 1.8f, 2.3f, 2.8f, 3.2f, 3.6f };
            float[] stageSizeMax = { 2.0f, 2.6f, 3.2f, 3.8f, 4.4f, 4.8f };
            float[] stageNoise = { 0.40f, 0.50f, 0.62f, 0.72f, 0.80f, 0.88f };
            Color[] stageTintStart =
            {
                new Color(0.58f, 0.38f, 0.24f, 0.56f), // warm fire-lit soot near base
                new Color(0.62f, 0.56f, 0.50f, 0.52f),
                new Color(0.72f, 0.71f, 0.68f, 0.46f),
                new Color(0.78f, 0.78f, 0.76f, 0.40f),
                new Color(0.84f, 0.84f, 0.83f, 0.34f),
                new Color(0.88f, 0.88f, 0.87f, 0.26f),
            };
            Color[] stageTintEnd =
            {
                new Color(0.58f, 0.54f, 0.50f, 0.0f),
                new Color(0.74f, 0.72f, 0.69f, 0.0f),
                new Color(0.82f, 0.81f, 0.79f, 0.0f),
                new Color(0.86f, 0.86f, 0.84f, 0.0f),
                new Color(0.90f, 0.90f, 0.89f, 0.0f),
                new Color(0.92f, 0.92f, 0.91f, 0.0f),
            };
            for (int s = 0; s < 6; s++)
            {
                var stGo = new GameObject($"SmokeStage_{s}");
                stGo.transform.SetParent(root.transform, false);
                stGo.layer = VfxSmokeFireLayer;
                var ps = stGo.AddComponent<ParticleSystem>();
                ConfigureSmokeStagePs(
                    ps, smokeLitMat, rate: 10f,
                    lifeMin: stageLives[s] * 0.8f, lifeMax: stageLives[s] * 1.15f,
                    sizeMin: stageSizeMin[s], sizeMax: stageSizeMax[s],
                    radius: 0.75f + s * 0.55f, maxParticles: 45,
                    noiseStrength: stageNoise[s],
                    tintStart: stageTintStart[s], tintEnd: stageTintEnd[s]);
                stages[s] = ps;
            }
            fog.smokeStageParticles = stages;

            // Warm unshadowed main fire Point Light (avoids 6-face shadow pass cost on GTX 1650 Ti)
            var lightGo = new GameObject("FireLight");
            lightGo.transform.SetParent(root.transform, false);
            lightGo.transform.localPosition = new Vector3(0f, -1.25f, 0f);
            var fireLight = lightGo.AddComponent<Light>();
            fireLight.type = LightType.Point;
            fireLight.color = new Color(1.0f, 0.50f, 0.14f);
            fireLight.range = 28f;
            fireLight.shadows = LightShadows.None;
            fireLight.intensity = 0f;
            fireLight.enabled = false;
            fog.fireLight = fireLight;

            // Soft low ember fill light
            var fillGo = new GameObject("FireFillLight");
            fillGo.transform.SetParent(root.transform, false);
            fillGo.transform.localPosition = new Vector3(0f, -2.0f, 0f);
            var fillLight = fillGo.AddComponent<Light>();
            fillLight.type = LightType.Point;
            fillLight.color = new Color(1.0f, 0.36f, 0.08f);
            fillLight.range = 8f;
            fillLight.shadows = LightShadows.None;
            fillLight.intensity = 0f;
            fillLight.enabled = false;
            fog.fireFillLight = fillLight;

            string prefabPath = ResourcesRoot + "/FogGenerator.prefab";
            var saved = PrefabUtility.SaveAsPrefabAsset(root, prefabPath);
            UnityEngine.Object.DestroyImmediate(root);
            return saved;
        }

        private static void ConfigureFirePs(
            ParticleSystem ps, Material mat, float rate, float lifeMin, float lifeMax,
            float sizeMin, float sizeMax, float speedMin, float speedMax, float radius, Color tint)
        {
            var main = ps.main;
            main.loop = true;
            main.startLifetime = new ParticleSystem.MinMaxCurve(lifeMin, lifeMax);
            main.startSpeed = new ParticleSystem.MinMaxCurve(speedMin, speedMax);
            main.startSize = new ParticleSystem.MinMaxCurve(sizeMin, sizeMax);
            main.startColor = tint;
            main.simulationSpace = ParticleSystemSimulationSpace.World;
            main.maxParticles = 120;

            var em = ps.emission;
            em.enabled = false;
            em.rateOverTime = rate;

            var shape = ps.shape;
            shape.shapeType = ParticleSystemShapeType.Circle;
            shape.radius = radius;
            shape.rotation = new Vector3(-90f, 0f, 0f);

            var tsa = ps.textureSheetAnimation;
            tsa.enabled = true;
            tsa.mode = ParticleSystemAnimationMode.Grid;
            tsa.numTilesX = 4;
            tsa.numTilesY = 4;
            tsa.animation = ParticleSystemAnimationType.WholeSheet;
            tsa.startFrame = new ParticleSystem.MinMaxCurve(0f, 1f);
            tsa.frameOverTime = new ParticleSystem.MinMaxCurve(0f, 0.25f);

            var sol = ps.sizeOverLifetime;
            sol.enabled = true;
            var sc = new AnimationCurve(
                new Keyframe(0f, 0.65f),
                new Keyframe(0.35f, 1.15f),
                new Keyframe(1f, 0.45f));
            sol.size = new ParticleSystem.MinMaxCurve(1f, sc);

            var col = ps.colorOverLifetime;
            col.enabled = true;
            var grad = new Gradient();
            grad.SetKeys(
                new[]
                {
                    new GradientColorKey(new Color(1.0f, 0.95f, 0.72f), 0.0f),
                    new GradientColorKey(new Color(1.0f, 0.56f, 0.14f), 0.45f),
                    new GradientColorKey(new Color(0.75f, 0.16f, 0.03f), 0.85f),
                    new GradientColorKey(new Color(0.18f, 0.04f, 0.01f), 1.0f),
                },
                new[]
                {
                    new GradientAlphaKey(0.0f, 0.0f),
                    new GradientAlphaKey(1.0f, 0.15f),
                    new GradientAlphaKey(0.85f, 0.65f),
                    new GradientAlphaKey(0.0f, 1.0f),
                });
            col.color = grad;

            var noise = ps.noise;
            noise.enabled = true;
            noise.quality = ParticleSystemNoiseQuality.Low;
            noise.strength = 0.55f;
            noise.frequency = 0.85f;
            noise.scrollSpeed = 0.7f;

            var ren = ps.GetComponent<ParticleSystemRenderer>();
            ren.sharedMaterial = mat;
            ren.renderMode = ParticleSystemRenderMode.Billboard;
            ren.shadowCastingMode = ShadowCastingMode.Off;
            ren.receiveShadows = false;
        }

        private static void ConfigureEmberPs(ParticleSystem ps, Material mat)
        {
            var main = ps.main;
            main.loop = true;
            main.startLifetime = new ParticleSystem.MinMaxCurve(1.4f, 3.2f);
            main.startSpeed = new ParticleSystem.MinMaxCurve(1.2f, 2.8f);
            main.startSize = new ParticleSystem.MinMaxCurve(0.04f, 0.11f);
            main.startColor = Color.white;
            main.simulationSpace = ParticleSystemSimulationSpace.World;
            main.maxParticles = 150;

            var em = ps.emission;
            em.enabled = false;
            em.rateOverTime = 45f;

            var shape = ps.shape;
            shape.shapeType = ParticleSystemShapeType.Circle;
            shape.radius = 1.0f;
            shape.rotation = new Vector3(-90f, 0f, 0f);

            var col = ps.colorOverLifetime;
            col.enabled = true;
            var grad = new Gradient();
            grad.SetKeys(
                new[]
                {
                    new GradientColorKey(new Color(1.0f, 0.90f, 0.45f), 0.0f),
                    new GradientColorKey(new Color(1.0f, 0.42f, 0.08f), 0.7f),
                    new GradientColorKey(new Color(0.5f, 0.10f, 0.02f), 1.0f),
                },
                new[]
                {
                    new GradientAlphaKey(0.0f, 0.0f),
                    new GradientAlphaKey(1.0f, 0.1f),
                    new GradientAlphaKey(0.9f, 0.75f),
                    new GradientAlphaKey(0.0f, 1.0f),
                });
            col.color = grad;

            var noise = ps.noise;
            noise.enabled = true;
            noise.quality = ParticleSystemNoiseQuality.Low;
            noise.strength = 1.25f;
            noise.frequency = 0.75f;
            noise.scrollSpeed = 0.9f;

            var ren = ps.GetComponent<ParticleSystemRenderer>();
            ren.sharedMaterial = mat;
            ren.renderMode = ParticleSystemRenderMode.Stretch;
            ren.velocityScale = 0.06f;
            ren.lengthScale = 1.6f;
            ren.shadowCastingMode = ShadowCastingMode.Off;
        }

        private static void ConfigureSmokeStagePs(
            ParticleSystem ps, Material mat, float rate, float lifeMin, float lifeMax,
            float sizeMin, float sizeMax, float radius, int maxParticles,
            float noiseStrength, Color tintStart, Color tintEnd)
        {
            var main = ps.main;
            main.loop = true;
            main.startLifetime = new ParticleSystem.MinMaxCurve(lifeMin, lifeMax);
            main.startSpeed = new ParticleSystem.MinMaxCurve(0.25f, 0.65f);
            main.startSize = new ParticleSystem.MinMaxCurve(sizeMin, sizeMax);
            main.startRotation = new ParticleSystem.MinMaxCurve(0f, Mathf.PI * 2f);
            main.startColor = Color.white;
            main.simulationSpace = ParticleSystemSimulationSpace.World;
            main.maxParticles = maxParticles;

            var em = ps.emission;
            em.enabled = false;
            em.rateOverTime = rate;

            var shape = ps.shape;
            shape.shapeType = ParticleSystemShapeType.Sphere;
            shape.radius = radius;

            var tsa = ps.textureSheetAnimation;
            tsa.enabled = true;
            tsa.mode = ParticleSystemAnimationMode.Grid;
            tsa.numTilesX = 4;
            tsa.numTilesY = 4;
            tsa.animation = ParticleSystemAnimationType.WholeSheet;
            tsa.startFrame = new ParticleSystem.MinMaxCurve(0f, 1f);
            tsa.frameOverTime = new ParticleSystem.MinMaxCurve(0f, 0.12f);

            var sol = ps.sizeOverLifetime;
            sol.enabled = true;
            var sc = new AnimationCurve(
                new Keyframe(0f, 0.65f),
                new Keyframe(0.5f, 1.10f),
                new Keyframe(1f, 1.45f));
            sol.size = new ParticleSystem.MinMaxCurve(1f, sc);

            var rol = ps.rotationOverLifetime;
            rol.enabled = true;
            rol.z = new ParticleSystem.MinMaxCurve(-25f * Mathf.Deg2Rad, 25f * Mathf.Deg2Rad);

            var noise = ps.noise;
            noise.enabled = true;
            noise.quality = ParticleSystemNoiseQuality.Low;
            noise.strength = noiseStrength;
            noise.frequency = 0.35f;
            noise.scrollSpeed = 0.25f;

            var col = ps.colorOverLifetime;
            col.enabled = true;
            var grad = new Gradient();
            grad.SetKeys(
                new[]
                {
                    new GradientColorKey(new Color(tintStart.r, tintStart.g, tintStart.b), 0.0f),
                    new GradientColorKey(new Color((tintStart.r + tintEnd.r) * 0.5f, (tintStart.g + tintEnd.g) * 0.5f, (tintStart.b + tintEnd.b) * 0.5f), 0.55f),
                    new GradientColorKey(new Color(tintEnd.r, tintEnd.g, tintEnd.b), 1.0f),
                },
                new[]
                {
                    new GradientAlphaKey(0.0f, 0.0f),
                    new GradientAlphaKey(tintStart.a, 0.22f),
                    new GradientAlphaKey(tintStart.a * 0.72f, 0.65f),
                    new GradientAlphaKey(0.0f, 1.0f),
                });
            col.color = grad;

            var ren = ps.GetComponent<ParticleSystemRenderer>();
            ren.sharedMaterial = mat;
            ren.renderMode = ParticleSystemRenderMode.Billboard;
            ren.sortMode = ParticleSystemSortMode.Distance;
            ren.shadowCastingMode = ShadowCastingMode.Off;
            ren.receiveShadows = false;
        }

        private static void SetLayerRecursive(GameObject go, int layer)
        {
            go.layer = layer;
            foreach (Transform child in go.transform)
            {
                SetLayerRecursive(child.gameObject, layer);
            }
        }

        private static void BuildBunkerPrefab(
            Material hullWhiteMat, Material towerBlackMat, Material darkMetalMat, Material lidarBlackMat,
            Material treadMat, Material sensorMat,
            PhysicsMaterial trackPhysMat, PhysicsMaterial hullPhysMat, ComputeShader fogShader)
        {
            var root = new GameObject("Bunker");
            var rb = root.AddComponent<Rigidbody>();
            rb.mass = 41.0f;
            rb.centerOfMass = RosCoordinateConversion.RosToUnityPosition(new Vector3(0.0027f, 0f, -0.105f));
            rb.linearDamping = 0.05f;
            rb.angularDamping = 0.2f;
            rb.interpolation = RigidbodyInterpolation.Interpolate;
            rb.collisionDetectionMode = CollisionDetectionMode.ContinuousDynamic;

            // Hull visual (3-submesh AgileX Bunker: white shell/fenders, matte black tower/radar/bumper, dark charcoal tracks/wheels)
            AddRobotMesh(root.transform, "hull_visual", ImportedRoot + "/Robots/bunker.obj", Vector3.zero, Quaternion.identity, Vector3.one, hullWhiteMat, true);
            Transform hullVis = root.transform.Find("hull_visual");
            if (hullVis != null)
            {
                var mf = hullVis.GetComponentInChildren<MeshFilter>(true);
                var mr = hullVis.GetComponentInChildren<MeshRenderer>(true);
                if (mf != null && mf.sharedMesh != null && mr != null)
                {
                    Mesh colored = CreateColoredBunkerMesh(mf.sharedMesh, MatFolder + "/BunkerColoredHull.asset");
                    mf.sharedMesh = colored;
                    mr.sharedMaterials = new[] { hullWhiteMat, towerBlackMat, darkMetalMat };
                    mr.shadowCastingMode = ShadowCastingMode.On;
                    mr.receiveShadows = true;
                }
            }

            // Hull collision proxy matching bunker.xacro: box(0.66, 0.324, 0.25) at (-0.003, 0, -0.065)
            var hullColGo = new GameObject("hull_collision");
            hullColGo.transform.SetParent(root.transform, false);
            hullColGo.layer = 2; // Ignore Raycast for LiDAR self-filtering
            hullColGo.transform.localPosition = RosCoordinateConversion.RosToUnityPosition(new Vector3(-0.003f, 0f, -0.065f));
            var hullBox = hullColGo.AddComponent<BoxCollider>();
            hullBox.size = RosCoordinateConversion.RosToUnityScale(new Vector3(0.66f, 0.324f, 0.25f));
            hullBox.material = hullPhysMat;

            // Tracks
            var leftTrack = CreateBunkerTrack(root.transform, "track_left_wheel_link", +0.2175f, rb, trackPhysMat, treadMat);
            var rightTrack = CreateBunkerTrack(root.transform, "track_right_wheel_link", -0.2175f, rb, trackPhysMat, treadMat);

            // Drive & Grouser Animator
            var drive = root.AddComponent<TrackedVehicleDrive>();
            drive.preset = TrackedVehicleDrive.RobotPreset.Bunker;
            drive.chassisBody = rb;
            drive.leftTrack = leftTrack;
            drive.rightTrack = rightTrack;
            drive.ApplyPresetIfNeeded();

            var anim = root.AddComponent<TrackGrouserAnimator>();
            anim.loopMode = TrackGrouserAnimator.LoopMode.ExplicitPolygon;
            anim.plateCount = 12;
            anim.beltOffset = 0.0f;
            anim.overridePolarCenter = true;
            anim.explicitCenterXZ = new Vector2(0.2639f, 0.0957f);
            anim.grouserRadius = 0.006f;
            anim.grouserLength = 0.114f;
            anim.grouserMaterial = treadMat;
            anim.leftTrack = leftTrack;
            anim.rightTrack = rightTrack;
            anim.leftTrackVisualRoot = leftTrack.transform;
            anim.rightTrackVisualRoot = rightTrack.transform;

            // IMU + Mag (urdf/bunker_sensors.xacro)
            var imuGo = new GameObject("imu");
            imuGo.transform.SetParent(root.transform, false);
            imuGo.transform.localPosition = RosCoordinateConversion.RosToUnityPosition(new Vector3(0.095502f, 0.03989f, 0.1158f));
            imuGo.transform.localRotation = RosCoordinateConversion.RosRpyToUnityRotation(0.0007927f, 0.000005f, 1.572388f);
            var imu = imuGo.AddComponent<ImuSensor>();
            imu.preset = ImuSensor.ImuPreset.BunkerBody400Hz;
            imu.sourceBody = rb;
            imu.ApplyPreset();
            var mag = imuGo.AddComponent<MagnetometerSensor>();
            mag.topic = "/mag";
            mag.frameId = "imu";

            // GPS
            var gpsGo = new GameObject("gps");
            gpsGo.transform.SetParent(root.transform, false);
            gpsGo.transform.localPosition = RosCoordinateConversion.RosToUnityPosition(new Vector3(-0.1369f, -0.1365f, 0.19f));
            var gps = gpsGo.AddComponent<NavSatSensor>();
            gps.topic = "/fix";
            gps.frameId = "gps";

            // Hesai QT128 LiDAR
            var hesaiGo = new GameObject("hesai_lidar");
            hesaiGo.transform.SetParent(root.transform, false);
            hesaiGo.transform.localPosition = RosCoordinateConversion.RosToUnityPosition(new Vector3(0.112963f, 0f, 0.388981f));
            hesaiGo.transform.localRotation = RosCoordinateConversion.RosRpyToUnityRotation(0.0008f, 0.000004f, 1.569201f);
            AddRobotMesh(hesaiGo.transform, "hesai_housing", ImportedRoot + "/Robots/hesai_qt128.dae",
                RosCoordinateConversion.RosToUnityPosition(new Vector3(0f, 0f, -0.0504f)),
                RosCoordinateConversion.RosRpyToUnityRotation(0f, 0f, -Mathf.PI * 0.5f) * DaeRosToUnityRot, Vector3.one, lidarBlackMat, true);
            var hesai = hesaiGo.AddComponent<GpuDepthLidarSensor>();
            hesai.model = GpuDepthLidarSensor.LidarModel.HesaiQT128;
            hesai.rosTopic = "/hesai/points";
            hesai.frameId = "hesai_lidar";
            hesai.patternFileName = "hesai_qt128_rings.csv";
            hesai.minRange = 0.13f;
            hesai.maxRange = 61.0f;
            hesai.rangeNoiseStddev = 0.011f;
            hesai.rangeQuantization = 0.004f;
            hesai.dualReturn = true;
            hesai.fogComputeShader = fogShader;
            hesai.lidarLayers = ~(1 << 2);

            // ZED2i stereo + depth rig
            AddZed2iRig(root.transform,
                new Vector3(0.178955f, 0f, 0.133373f),
                new Vector3(-0.000806f, -0.000004f, 0f),
                rb, sensorMat, fogShader);

            PrefabUtility.SaveAsPrefabAsset(root, RobotPrefabsFolder + "/Bunker.prefab");
            UnityEngine.Object.DestroyImmediate(root);
        }

        private static TrackContactSurface CreateBunkerTrack(
            Transform parent, string name, float yRos, Rigidbody rb, PhysicsMaterial physMat, Material treadMat)
        {
            var go = new GameObject(name);
            go.transform.SetParent(parent, false);
            go.layer = 2;
            go.transform.localPosition = RosCoordinateConversion.RosToUnityPosition(new Vector3(-0.248f, yRos, -0.220f));

            AddRobotMesh(go.transform, "belt_band", ImportedRoot + "/Robots/bunker_belt_band.dae",
                Vector3.zero, DaeRosToUnityRot, Vector3.one, treadMat, true);

            // Flat bottom box: size(0.35, 0.101, 0.05) at (0.205, 0, -0.0295)
            var bot = AddBoxCollider(go.transform, "belt_bottom",
                new Vector3(0.205f, 0f, -0.0295f), new Vector3(0.35f, 0.101f, 0.05f), physMat);
            // Upper bump pad
            var pad = AddBoxCollider(go.transform, "belt_pad",
                new Vector3(0.2383f, 0f, 0.02f), new Vector3(0.25f, 0.09f, 0.02f), physMat);
            // Rear & front wheel cylinders approximated with X-aligned capsules
            var rear = AddWheelCapsule(go.transform, "rear_wheel", new Vector3(0f, 0f, 0f), 0.0545f, 0.101f, physMat);
            var front = AddWheelCapsule(go.transform, "front_wheel", new Vector3(0.4766f, 0f, 0f), 0.0545f, 0.101f, physMat);

            var tcs = go.AddComponent<TrackContactSurface>();
            tcs.linkName = name;
            tcs.trackBody = rb;
            tcs.trackColliders = new Collider[] { bot, pad, rear, front };
            tcs.minVelocity = -1.5f;
            tcs.maxVelocity = 1.5f;
            return tcs;
        }

        private static void BuildVl400Prefab(
            Material greenMat, Material orangeMat, Material silverMat, Material chassisMat,
            Material wheelMat, Material treadMat, Material sensorMat,
            PhysicsMaterial trackPhysMat, PhysicsMaterial hullPhysMat, ComputeShader fogShader)
        {
            var root = new GameObject("VL400");
            var rb = root.AddComponent<Rigidbody>();
            rb.mass = 1900.0f;
            rb.centerOfMass = RosCoordinateConversion.RosToUnityPosition(new Vector3(0f, 0f, -1.05f));
            rb.linearDamping = 0.05f;
            rb.angularDamping = 0.2f;
            rb.interpolation = RigidbodyInterpolation.Interpolate;
            rb.collisionDetectionMode = CollisionDetectionMode.ContinuousDynamic;

            // chassis_link offset from base_link: (0, 0, -0.8)
            var chassis = new GameObject("chassis_link");
            chassis.transform.SetParent(root.transform, false);
            chassis.layer = 2;
            chassis.transform.localPosition = RosCoordinateConversion.RosToUnityPosition(new Vector3(0f, 0f, -0.8f));
            AddBoxCollider(chassis.transform, "chassis_col", Vector3.zero, new Vector3(2.21f, 1.36f, 1.2f), hullPhysMat);

            // Full chassis_link grey body box matching urdf/vl400.xacro (2.21 x 1.36 x 1.20 m at origin)
            AddVisualBox(chassis.transform, "chassis_hull_visual",
                Vector3.zero, new Vector3(2.21f, 1.36f, 1.20f), chassisMat);

            // Cross-axles & track bogie side frames (visual-only, Layer 2)
            AddVisualBox(chassis.transform, "rear_cross_axle",
                new Vector3(-0.45f, 0f, -0.35f), new Vector3(0.14f, 1.66f, 0.14f), wheelMat);
            AddVisualBox(chassis.transform, "mid_cross_axle",
                new Vector3(0.00f, 0f, -0.35f), new Vector3(0.14f, 1.66f, 0.14f), wheelMat);
            AddVisualBox(chassis.transform, "bogie_beam_left",
                new Vector3(0.15f, +0.83f, -0.46f), new Vector3(1.30f, 0.14f, 0.16f), wheelMat);
            AddVisualBox(chassis.transform, "bogie_beam_right",
                new Vector3(0.15f, -0.83f, -0.46f), new Vector3(1.30f, 0.14f, 0.16f), wheelMat);

            // Road wheels (wheel_v2.obj) & front support/idler rollers (matching vl400.xacro)
            Transform rearWheelLeft = CreateVl400RoadWheel(chassis.transform, "rear_wheel_left",
                new Vector3(-0.45f, +0.83f, -0.35f), -0.185f, -1.5707f, wheelMat, true);
            Transform midWheelLeft = CreateVl400RoadWheel(chassis.transform, "mid_wheel_left",
                new Vector3(0.00f, +0.83f, -0.35f), -0.185f, -1.5707f, wheelMat, false);
            Transform frontRollerLeft = CreateVl400SupportRoller(chassis.transform, "support_roller_left",
                new Vector3(+0.75f, +0.83f, -0.60f), wheelMat, silverMat);

            Transform rearWheelRight = CreateVl400RoadWheel(chassis.transform, "rear_wheel_right",
                new Vector3(-0.45f, -0.83f, -0.35f), +0.185f, +1.5707f, wheelMat, true);
            Transform midWheelRight = CreateVl400RoadWheel(chassis.transform, "mid_wheel_right",
                new Vector3(0.00f, -0.83f, -0.35f), +0.185f, +1.5707f, wheelMat, false);
            Transform frontRollerRight = CreateVl400SupportRoller(chassis.transform, "support_roller_right",
                new Vector3(+0.75f, -0.83f, -0.60f), wheelMat, silverMat);

            // Body visual meshes from urdf/vl400.xacro (axis-converted OBJs)
            AddRobotMesh(chassis.transform, "hood", ImportedRoot + "/Robots/Hood.obj",
                RosCoordinateConversion.RosToUnityPosition(new Vector3(-0.20f, -0.73f, 0.05f)),
                RosCoordinateConversion.RosRpyToUnityRotation(1.5707f, 0f, 1.5707f),
                RosCoordinateConversion.RosToUnityScale(new Vector3(0.002f, 0.0015f, 0.0015f)), greenMat, true);

            AddRobotMesh(chassis.transform, "tubular", ImportedRoot + "/Robots/Tubular.obj",
                RosCoordinateConversion.RosToUnityPosition(new Vector3(-0.40f, -0.82f, -0.15f)),
                RosCoordinateConversion.RosRpyToUnityRotation(1.5707f, 0f, 1.5707f),
                RosCoordinateConversion.RosToUnityScale(new Vector3(0.0023f, 0.001f, 0.003f)), orangeMat, true);

            var toolGo = new GameObject("tool_link");
            toolGo.transform.SetParent(chassis.transform, false);
            toolGo.layer = 2;
            toolGo.transform.localPosition = RosCoordinateConversion.RosToUnityPosition(new Vector3(2.305f, 0.98f, -0.45f));
            toolGo.transform.localRotation = RosCoordinateConversion.RosRpyToUnityRotation(1.5707f, 0f, -1.5707f);
            AddRobotMesh(toolGo.transform, "mulcher_mesh", ImportedRoot + "/Robots/Mulcher_v2.obj",
                Vector3.zero, Quaternion.identity,
                RosCoordinateConversion.RosToUnityScale(new Vector3(0.0012f, 0.0012f, 0.0012f)), greenMat, true);
            AddBoxCollider(toolGo.transform, "tool_col", new Vector3(0.99f, 0.265f, 0.634f), new Vector3(1.98f, 0.53f, 1.27f), hullPhysMat);

            // Tail stabilizer box
            AddBoxCollider(chassis.transform, "stabilizer_col", new Vector3(-1.105f, 0f, -0.7f), new Vector3(0.2f, 0.2f, 0.2f), trackPhysMat);

            // Sentry sensor mast
            var sentryGo = new GameObject("sentry_link");
            sentryGo.transform.SetParent(chassis.transform, false);
            sentryGo.layer = 2;
            sentryGo.transform.localPosition = RosCoordinateConversion.RosToUnityPosition(new Vector3(-0.95f, 0.4f, 0.6f));
            sentryGo.transform.localRotation = RosCoordinateConversion.RosRpyToUnityRotation(1.5707f, 0f, 0f);
            AddRobotMesh(sentryGo.transform, "sentry_mesh", ImportedRoot + "/Robots/Sentry.obj",
                Vector3.zero, Quaternion.identity,
                RosCoordinateConversion.RosToUnityScale(new Vector3(0.0012f, 0.0012f, 0.0012f)), silverMat, true);

            // Tracks
            var leftTrack = CreateVl400Track(chassis.transform, "track_left_wheel_link", +0.70f, +0.13f, rb, trackPhysMat, treadMat);
            var rightTrack = CreateVl400Track(chassis.transform, "track_right_wheel_link", -0.98f, +0.15f, rb, trackPhysMat, treadMat);

            // Drive & Grouser Animator
            var drive = root.AddComponent<TrackedVehicleDrive>();
            drive.preset = TrackedVehicleDrive.RobotPreset.VL400;
            drive.chassisBody = rb;
            drive.leftTrack = leftTrack;
            drive.rightTrack = rightTrack;
            drive.ApplyPresetIfNeeded();

            var anim = root.AddComponent<TrackGrouserAnimator>();
            anim.loopMode = TrackGrouserAnimator.LoopMode.CircleHull;
            anim.plateCount = 12;
            anim.beltOffset = 0.03f;
            anim.overridePolarCenter = true;
            anim.explicitCenterXZ = new Vector2(1.105f, 0.4173f);
            anim.grouserRadius = 0.015f;
            anim.grouserLength = 0.30f;
            anim.leftLateralOffsetY = +0.13f;
            anim.rightLateralOffsetY = +0.15f;
            anim.grouserMaterial = treadMat;
            anim.extraZeroJoints = new[] { "left_wheel_joint", "right_wheel_joint", "livox_hap_joint" };
            anim.leftTrack = leftTrack;
            anim.rightTrack = rightTrack;
            anim.leftTrackVisualRoot = leftTrack.transform;
            anim.rightTrackVisualRoot = rightTrack.transform;
            anim.leftSpinWheels = new[] { rearWheelLeft, midWheelLeft, frontRollerLeft };
            anim.rightSpinWheels = new[] { rearWheelRight, midWheelRight, frontRollerRight };
            anim.wheelRadii = new[] { 0.45f, 0.45f, 0.20f };

            // Sensors on sentry_link (urdf/sentry.xacro)
            var imuGo = new GameObject("imu");
            imuGo.transform.SetParent(sentryGo.transform, false);
            imuGo.transform.localPosition = RosCoordinateConversion.RosToUnityPosition(new Vector3(0.27f, 0.30f, 0.41f));
            imuGo.transform.localRotation = RosCoordinateConversion.RosRpyToUnityRotation(-1.5707f, 0f, 0f);
            var imu = imuGo.AddComponent<ImuSensor>();
            imu.preset = ImuSensor.ImuPreset.VL400Body400Hz;
            imu.sourceBody = rb;
            imu.ApplyPreset();
            var mag = imuGo.AddComponent<MagnetometerSensor>();
            mag.topic = "/mag";
            mag.frameId = "imu";

            var gpsGo = new GameObject("gps_link");
            gpsGo.transform.SetParent(sentryGo.transform, false);
            gpsGo.transform.localPosition = RosCoordinateConversion.RosToUnityPosition(new Vector3(0.27f, 0.45f, 0.41f));
            var gps = gpsGo.AddComponent<NavSatSensor>();
            gps.topic = "/fix";
            gps.frameId = "gps_link";

            var livoxGo = new GameObject("livox_hap_link");
            livoxGo.transform.SetParent(sentryGo.transform, false);
            livoxGo.transform.localPosition = RosCoordinateConversion.RosToUnityPosition(new Vector3(0.45f, 0.33f, 0.41f));
            livoxGo.transform.localRotation = RosCoordinateConversion.RosRpyToUnityRotation(-1.5707f, 0f, 0f);
            var livox = livoxGo.AddComponent<GpuDepthLidarSensor>();
            livox.model = GpuDepthLidarSensor.LidarModel.LivoxHAP;
            livox.rosTopic = "/livox/lidar/pointcloud2";
            livox.rawRosTopic = "/livox_hap_points";
            livox.frameId = "livox_hap_link";
            livox.patternFileName = "HAP.csv";
            livox.minRange = 0.5f;
            livox.maxRange = 150.0f;
            livox.rangeNoiseStddev = 0.01f;
            livox.rangeQuantization = 0.001f;
            livox.dualReturn = false;
            livox.livoxSamplesPerFrame = 45300;
            livox.livoxLineCount = 4;
            livox.fogComputeShader = fogShader;
            livox.lidarLayers = ~(1 << 2);

            AddZed2iRig(sentryGo.transform,
                new Vector3(0.48f, 0.25f, 0.415f),
                new Vector3(1.57f, 3.172637657f, 3.14f),
                rb, sensorMat, fogShader);

            PrefabUtility.SaveAsPrefabAsset(root, RobotPrefabsFolder + "/VL400.prefab");
            UnityEngine.Object.DestroyImmediate(root);
        }

        private static TrackContactSurface CreateVl400Track(
            Transform parent, string name, float linkYRos, float yOffRos, Rigidbody rb, PhysicsMaterial physMat, Material treadMat)
        {
            var go = new GameObject(name);
            go.transform.SetParent(parent, false);
            go.layer = 2;
            go.transform.localPosition = RosCoordinateConversion.RosToUnityPosition(new Vector3(-1.005f, linkYRos, -0.85f));

            AddRobotMesh(go.transform, "belt_band", ImportedRoot + "/Robots/belt_band.dae",
                RosCoordinateConversion.RosToUnityPosition(new Vector3(0f, yOffRos, 0f)),
                DaeRosToUnityRot, Vector3.one, treadMat, true);

            var bot = AddBoxCollider(go.transform, "belt_bottom",
                new Vector3(1.155f, yOffRos, 0.061f), new Vector3(1.2f, 0.3f, 0.1f), physMat);
            var pad = AddBoxCollider(go.transform, "belt_pad",
                new Vector3(1.155f, yOffRos, 0.106f), new Vector3(0.9f, 0.28f, 0.04f), physMat);
            var rear = AddWheelCapsule(go.transform, "rear_wheel", new Vector3(1.005f, yOffRos, 0.501f), 0.46f, 0.3f, physMat);
            var front = AddWheelCapsule(go.transform, "front_wheel", new Vector3(1.755f, yOffRos, 0.25f), 0.21f, 0.3f, physMat);

            var tcs = go.AddComponent<TrackContactSurface>();
            tcs.linkName = name;
            tcs.trackBody = rb;
            tcs.trackColliders = new Collider[] { bot, pad, rear, front };
            tcs.minVelocity = -2.0f;
            tcs.maxVelocity = 2.0f;
            return tcs;
        }

        private static void AddZed2iRig(
            Transform parent, Vector3 posRos, Vector3 rpyRos,
            Rigidbody rb, Material sensorMat, ComputeShader fogShader)
        {
            var center = new GameObject("zed2_camera_center");
            center.transform.SetParent(parent, false);
            center.transform.localPosition = RosCoordinateConversion.RosToUnityPosition(posRos);
            center.transform.localRotation = RosCoordinateConversion.RosRpyToUnityRotation(rpyRos.x, rpyRos.y, rpyRos.z);

            AddRobotMesh(center.transform, "zed_housing", ImportedRoot + "/Robots/ZED2.dae",
                RosCoordinateConversion.RosToUnityPosition(new Vector3(-0.02f, 0f, 0f)),
                DaeRosToUnityRot, Vector3.one, sensorMat, true);

            var rig = center.AddComponent<Zed2iCameraRig>();
            rig.fogComputeShader = fogShader;
            rig.leftRawCamera = CreateSensorCamera(center.transform, "left_raw_cam", new Vector3(0f, +0.06f, 0f));
            rig.depthCamera = CreateSensorCamera(center.transform, "depth_cam", new Vector3(0f, +0.06f, 0f));
            rig.rightRawCamera = CreateSensorCamera(center.transform, "right_raw_cam", new Vector3(0f, -0.06f, 0f));
            rig.rightRectCamera = CreateSensorCamera(center.transform, "right_rect_cam", new Vector3(0f, -0.06f, 0f));

            var imuGo = new GameObject("zed2_imu_link");
            imuGo.transform.SetParent(center.transform, false);
            var zedImu = imuGo.AddComponent<ImuSensor>();
            zedImu.preset = ImuSensor.ImuPreset.Zed2i100Hz;
            zedImu.sourceBody = rb;
            zedImu.ApplyPreset();
        }

        private static Camera CreateSensorCamera(Transform parent, string name, Vector3 posRos)
        {
            var go = new GameObject(name);
            go.transform.SetParent(parent, false);
            go.transform.localPosition = RosCoordinateConversion.RosToUnityPosition(posRos);
            var cam = go.AddComponent<Camera>();
            cam.enabled = false;
            cam.cullingMask = ~(1 << 2);
            return cam;
        }

        private static void AddRobotMesh(
            Transform parent, string name, string assetPath, Vector3 localPos, Quaternion localRot,
            Vector3 localScale, Material mat, bool logBounds)
        {
            var src = AssetDatabase.LoadAssetAtPath<GameObject>(assetPath);
            if (src == null)
            {
                Debug.LogWarning($"[RuggedSimSceneBuilder] Missing robot mesh: {assetPath}");
                return;
            }
            var go = (GameObject)PrefabUtility.InstantiatePrefab(src);
            go.name = name;
            go.transform.SetParent(parent, false);
            go.transform.localPosition = localPos;
            go.transform.localRotation = localRot;
            go.transform.localScale = localScale;
            go.layer = 2; // Ignore Raycast for LiDAR self-filtering

            foreach (var r in go.GetComponentsInChildren<Renderer>(true))
            {
                r.sharedMaterial = mat;
                r.gameObject.layer = 2;
                if (logBounds && (name == "hull_visual" || name == "belt_band" || name == "hesai_housing" || name == "zed_housing"))
                {
                    Debug.Log($"[BoundsCheck] {parent.name}/{name}: center={r.bounds.center}, size={r.bounds.size}");
                }
            }
        }

        private static void AddVisualBox(Transform parent, string name, Vector3 posRos, Vector3 sizeRos, Material mat)
        {
            var go = GameObject.CreatePrimitive(PrimitiveType.Cube);
            go.name = name;
            go.layer = 2;
            go.transform.SetParent(parent, false);
            go.transform.localPosition = RosCoordinateConversion.RosToUnityPosition(posRos);
            go.transform.localScale = RosCoordinateConversion.RosToUnityScale(sizeRos);
            var col = go.GetComponent<Collider>();
            if (col != null) UnityEngine.Object.DestroyImmediate(col);
            var r = go.GetComponent<Renderer>();
            if (r != null)
            {
                r.sharedMaterial = mat;
                r.shadowCastingMode = ShadowCastingMode.On;
                r.receiveShadows = true;
            }
        }

        private static Transform CreateVl400RoadWheel(
            Transform parent, string name, Vector3 pivotPosRos, float meshYOffRos, float yawRad,
            Material wheelMat, bool logBounds)
        {
            var pivot = new GameObject(name);
            pivot.layer = 2;
            pivot.transform.SetParent(parent, false);
            pivot.transform.localPosition = RosCoordinateConversion.RosToUnityPosition(pivotPosRos);

            string wheelPath = ImportedRoot + "/Robots/wheel_v2.obj";
            var src = AssetDatabase.LoadAssetAtPath<GameObject>(wheelPath);
            if (src != null)
            {
                var inst = (GameObject)PrefabUtility.InstantiatePrefab(src);
                inst.name = "wheel_mesh";
                inst.layer = 2;
                inst.transform.SetParent(pivot.transform, false);
                inst.transform.localPosition = RosCoordinateConversion.RosToUnityPosition(new Vector3(0f, meshYOffRos, 0f));
                inst.transform.localRotation = RosCoordinateConversion.RosRpyToUnityRotation(0f, 0f, yawRad);
                inst.transform.localScale = RosCoordinateConversion.RosToUnityScale(new Vector3(0.0013f, 0.0015f, 0.0015f));
                foreach (var r in inst.GetComponentsInChildren<Renderer>(true))
                {
                    r.sharedMaterial = wheelMat;
                    r.gameObject.layer = 2;
                    r.shadowCastingMode = ShadowCastingMode.On;
                    r.receiveShadows = true;
                    if (logBounds)
                    {
                        Debug.Log($"[BoundsCheck] VL400/{name}: center={r.bounds.center}, size={r.bounds.size}");
                    }
                }
            }
            else
            {
                Debug.LogWarning($"[RuggedSimSceneBuilder] Missing wheel mesh: {wheelPath}");
            }
            return pivot.transform;
        }

        private static Transform CreateVl400SupportRoller(
            Transform parent, string name, Vector3 pivotPosRos, Material wheelMat, Material hubMat)
        {
            var pivot = new GameObject(name);
            pivot.layer = 2;
            pivot.transform.SetParent(parent, false);
            pivot.transform.localPosition = RosCoordinateConversion.RosToUnityPosition(pivotPosRos);

            // Outer rubber/steel roller (radius 0.20 m, width 0.30 m)
            var roller = GameObject.CreatePrimitive(PrimitiveType.Cylinder);
            roller.name = "roller_drum";
            roller.layer = 2;
            roller.transform.SetParent(pivot.transform, false);
            roller.transform.localRotation = Quaternion.Euler(0f, 0f, 90f);
            roller.transform.localScale = new Vector3(0.40f, 0.15f, 0.40f);
            UnityEngine.Object.DestroyImmediate(roller.GetComponent<Collider>());
            var rr = roller.GetComponent<Renderer>();
            rr.sharedMaterial = wheelMat;
            rr.shadowCastingMode = ShadowCastingMode.On;
            rr.receiveShadows = true;

            // Brushed steel center hub cap
            var hub = GameObject.CreatePrimitive(PrimitiveType.Cylinder);
            hub.name = "roller_hub";
            hub.layer = 2;
            hub.transform.SetParent(pivot.transform, false);
            hub.transform.localRotation = Quaternion.Euler(0f, 0f, 90f);
            hub.transform.localScale = new Vector3(0.16f, 0.165f, 0.16f);
            UnityEngine.Object.DestroyImmediate(hub.GetComponent<Collider>());
            var hr = hub.GetComponent<Renderer>();
            hr.sharedMaterial = hubMat;
            hr.shadowCastingMode = ShadowCastingMode.On;
            hr.receiveShadows = true;

            return pivot.transform;
        }

        private static BoxCollider AddBoxCollider(Transform parent, string name, Vector3 posRos, Vector3 sizeRos, PhysicsMaterial pm)
        {
            var go = new GameObject(name);
            go.transform.SetParent(parent, false);
            go.layer = 2;
            go.transform.localPosition = RosCoordinateConversion.RosToUnityPosition(posRos);
            var box = go.AddComponent<BoxCollider>();
            box.size = RosCoordinateConversion.RosToUnityScale(sizeRos);
            box.material = pm;
            return box;
        }

        private static CapsuleCollider AddWheelCapsule(Transform parent, string name, Vector3 posRos, float radius, float width, PhysicsMaterial pm)
        {
            var go = new GameObject(name);
            go.transform.SetParent(parent, false);
            go.layer = 2;
            go.transform.localPosition = RosCoordinateConversion.RosToUnityPosition(posRos);
            var cap = go.AddComponent<CapsuleCollider>();
            cap.direction = 0; // X axis = lateral axle in Unity
            cap.radius = radius;
            cap.height = Mathf.Max(width, radius * 2f);
            cap.material = pm;
            return cap;
        }

        private static void BuildMainScene(GameObject fogPrefab)
        {
            Scene scene = EditorSceneManager.NewScene(NewSceneSetup.EmptyScene, NewSceneMode.Single);

            // Procedural forest skybox
            var skyMat = CreateOrUpdateSkyboxMaterial();
            RenderSettings.skybox = skyMat;

            // Golden-hour directional sun light
            var lightGo = new GameObject("Directional Light");
            var light = lightGo.AddComponent<Light>();
            light.type = LightType.Directional;
            light.intensity = 2.6f;
            light.color = new Color(1.0f, 0.94f, 0.82f);
            light.shadows = LightShadows.Soft;
            light.shadowStrength = 0.78f;
            light.shadowBias = 0.04f;
            light.shadowNormalBias = 0.35f;
            lightGo.transform.rotation = Quaternion.Euler(34f, -42f, 0f);
            RenderSettings.sun = light;

            RenderSettings.ambientMode = AmbientMode.Trilight;
            RenderSettings.ambientSkyColor = new Color(0.64f, 0.74f, 0.88f);
            RenderSettings.ambientEquatorColor = new Color(0.54f, 0.53f, 0.45f);
            RenderSettings.ambientGroundColor = new Color(0.28f, 0.26f, 0.20f);
            RenderSettings.fog = true;
            RenderSettings.fogMode = FogMode.ExponentialSquared;
            RenderSettings.fogColor = new Color(0.60f, 0.66f, 0.68f);
            RenderSettings.fogDensity = 0.0075f;

            // Global post-processing volume (ACES Tonemapping, Bloom, Color Grading, White Balance, Vignette)
            var profile = CreateOrUpdatePostProcessProfile();
            var volGo = new GameObject("Global Volume");
            var vol = volGo.AddComponent<Volume>();
            vol.isGlobal = true;
            vol.priority = 1f;
            vol.sharedProfile = profile;

            // Realtime OnAwake reflection probe for metallic robot & sensor surfaces
            var probeGo = new GameObject("ForestReflectionProbe");
            probeGo.transform.position = new Vector3(0f, 10f, 0f);
            var probe = probeGo.AddComponent<ReflectionProbe>();
            probe.mode = ReflectionProbeMode.Realtime;
            probe.refreshMode = ReflectionProbeRefreshMode.OnAwake;
            probe.resolution = 256;
            probe.size = new Vector3(250f, 100f, 250f);

            // Main spectator camera
            var camGo = new GameObject("Main Camera");
            camGo.tag = "MainCamera";
            var cam = camGo.AddComponent<Camera>();
            cam.nearClipPlane = 0.1f;
            cam.farClipPlane = 500f;
            cam.allowHDR = true;
            cam.clearFlags = CameraClearFlags.Skybox;
            // Exclude only Layer 10 (SensorCollider); keep Layer 2 so the robot body/tracks render on Main Camera.
            cam.cullingMask = ~(1 << SensorColliderLayer);
            var camData = camGo.AddComponent<UniversalAdditionalCameraData>();
            camData.renderPostProcessing = true;
            camData.renderShadows = true;
            camData.antialiasing = AntialiasingMode.SubpixelMorphologicalAntiAliasing;
            camData.antialiasingQuality = AntialiasingQuality.Medium;
            var spectator = camGo.AddComponent<SpectatorCameraController>();

            // FogGenerator instance
            FogPlumeModel fogPlume = null;
            if (fogPrefab != null)
            {
                var fogInst = (GameObject)PrefabUtility.InstantiatePrefab(fogPrefab);
                fogInst.name = "FogGenerator";
                fogPlume = fogInst.GetComponent<FogPlumeModel>();
            }

            // SimManager
            var simGo = new GameObject("SimManager");
            var cfg = simGo.AddComponent<RuggedSimConfig>();
            var transport = simGo.AddComponent<Ros2ForUnityTransport>();
            var clock = simGo.AddComponent<SimClockManager>();
            clock.transportBehaviour = transport;
            clock.fixedStepSeconds = 0.004f;
            var worldLoader = simGo.AddComponent<WorldSceneLoader>();
            worldLoader.config = cfg;
            worldLoader.fogPlume = fogPlume;
            worldLoader.AutoLoadOnStart = false;
            var detailPop = simGo.AddComponent<ForestDetailPopulator>();
            var bootstrap = simGo.AddComponent<RuggedSimBootstrap>();
            bootstrap.config = cfg;
            bootstrap.clockManager = clock;
            bootstrap.transport = transport;
            bootstrap.worldLoader = worldLoader;
            bootstrap.forestDetailPopulator = detailPop;
            bootstrap.fogPlume = fogPlume;
            bootstrap.spectatorCamera = spectator;

            if (fogPlume != null)
            {
                fogPlume.transportBehaviour = transport;
            }

            EditorSceneManager.SaveScene(scene, MainScenePath);
            EditorBuildSettings.scenes = new[]
            {
                new EditorBuildSettingsScene(MainScenePath, true)
            };
        }

        private static Material CreateOrUpdateSkyboxMaterial()
        {
            string path = MatFolder + "/ForestSkyboxMat.mat";
            var mat = AssetDatabase.LoadAssetAtPath<Material>(path);
            Shader sh = Shader.Find("Skybox/Procedural");
            if (mat == null)
            {
                mat = new Material(sh);
                AssetDatabase.CreateAsset(mat, path);
            }
            else
            {
                mat.shader = sh;
            }
            mat.SetFloat("_SunSize", 0.035f);
            mat.SetFloat("_SunSizeConvergence", 6f);
            mat.SetFloat("_AtmosphereThickness", 1.15f);
            mat.SetColor("_SkyTint", new Color(0.48f, 0.56f, 0.68f, 1f));
            mat.SetColor("_GroundColor", new Color(0.30f, 0.33f, 0.27f, 1f));
            mat.SetFloat("_Exposure", 1.25f);
            EditorUtility.SetDirty(mat);
            return mat;
        }

        private static VolumeProfile CreateOrUpdatePostProcessProfile()
        {
            string path = SettingsFolder + "/ForestPostProcessProfile.asset";
            if (AssetDatabase.LoadAssetAtPath<VolumeProfile>(path) != null)
            {
                AssetDatabase.DeleteAsset(path);
            }
            var profile = ScriptableObject.CreateInstance<VolumeProfile>();
            AssetDatabase.CreateAsset(profile, path);

            var tone = AddProfileComponent<Tonemapping>(profile);
            tone.mode.Override(TonemappingMode.ACES);

            var bloom = AddProfileComponent<Bloom>(profile);
            bloom.threshold.Override(1.05f);
            bloom.intensity.Override(0.38f);
            bloom.scatter.Override(0.68f);

            var colorAdj = AddProfileComponent<ColorAdjustments>(profile);
            colorAdj.postExposure.Override(0.12f);
            colorAdj.contrast.Override(12f);
            colorAdj.saturation.Override(10f);

            var wb = AddProfileComponent<WhiteBalance>(profile);
            wb.temperature.Override(5f);
            wb.tint.Override(2f);

            var vig = AddProfileComponent<Vignette>(profile);
            vig.intensity.Override(0.18f);
            vig.smoothness.Override(0.45f);

            EditorUtility.SetDirty(profile);
            AssetDatabase.SaveAssets();
            return profile;
        }

        private static T AddProfileComponent<T>(VolumeProfile profile) where T : VolumeComponent
        {
            var comp = profile.Add<T>(true);
            comp.name = typeof(T).Name;
            AssetDatabase.AddObjectToAsset(comp, profile);
            EditorUtility.SetDirty(comp);
            return comp;
        }

        private static Mesh CreateColoredBunkerMesh(Mesh src, string assetPath)
        {
            var mesh = UnityEngine.Object.Instantiate(src);
            mesh.name = Path.GetFileNameWithoutExtension(assetPath);

            Vector3[] verts = mesh.vertices;
            int[] allTris = mesh.triangles;
            var whiteTris = new System.Collections.Generic.List<int>(allTris.Length / 3);
            var towerTris = new System.Collections.Generic.List<int>(allTris.Length / 2);
            var darkTris = new System.Collections.Generic.List<int>(allTris.Length / 3);

            for (int t = 0; t + 2 < allTris.Length; t += 3)
            {
                int i0 = allTris[t];
                int i1 = allTris[t + 1];
                int i2 = allTris[t + 2];
                Vector3 c = (verts[i0] + verts[i1] + verts[i2]) * (1f / 3f);
                float ax = Mathf.Abs(c.x);

                // Keep only the slim matte-black front bumper bezel (+Z is front in bunker.obj);
                // the entire center chassis body between the tracked wheels (including the full
                // back middle panel from top to bottom) is solid white.
                bool isFrontBumperTrim =
                    (ax <= 0.148f && c.z > 0.295f && c.y >= -0.120f && c.y <= -0.035f);

                bool isWhite =
                    (ax > 0.269f) ||
                    (ax > 0.158f && c.y > 0.030f) ||
                    (ax <= 0.160f && c.y <= 0.042f && !isFrontBumperTrim);

                bool isTower = !isWhite && (
                    (ax <= 0.162f && c.y > 0.042f) ||
                    isFrontBumperTrim);

                if (isWhite)
                {
                    whiteTris.Add(i0);
                    whiteTris.Add(i1);
                    whiteTris.Add(i2);
                }
                else if (isTower)
                {
                    towerTris.Add(i0);
                    towerTris.Add(i1);
                    towerTris.Add(i2);
                }
                else
                {
                    darkTris.Add(i0);
                    darkTris.Add(i1);
                    darkTris.Add(i2);
                }
            }

            mesh.subMeshCount = 3;
            mesh.SetTriangles(whiteTris, 0);
            mesh.SetTriangles(towerTris, 1);
            mesh.SetTriangles(darkTris, 2);
            mesh.RecalculateBounds();

            var existing = AssetDatabase.LoadAssetAtPath<Mesh>(assetPath);
            if (existing != null) AssetDatabase.DeleteAsset(assetPath);
            AssetDatabase.CreateAsset(mesh, assetPath);
            Debug.Log($"[RuggedSimSceneBuilder] BunkerColoredHull submeshes: white={whiteTris.Count / 3} tris, tower={towerTris.Count / 3} tris, dark={darkTris.Count / 3} tris");
            return mesh;
        }

        private static void EnsureFolder(string assetFolderPath)
        {
            if (AssetDatabase.IsValidFolder(assetFolderPath))
                return;

            string[] parts = assetFolderPath.Split('/');
            string current = parts[0];
            for (int i = 1; i < parts.Length; i++)
            {
                string next = current + "/" + parts[i];
                if (!AssetDatabase.IsValidFolder(next))
                {
                    AssetDatabase.CreateFolder(current, parts[i]);
                }
                current = next;
            }
        }
    }
}
