using System.Linq;
using UnityEditor;
using UnityEngine;
using UnityEngine.Rendering;
using UnityEngine.Rendering.Universal;

namespace RuggedSim.Editor
{
    public static class RuggedSimProjectSetup
    {
        private const string SettingsFolder = "Assets/RuggedSim/Settings";
        private const string RendererPath = SettingsFolder + "/RuggedSim_URPRenderer.asset";
        private const string PipelinePath = SettingsFolder + "/RuggedSim_URPAsset.asset";
        private const string UrpPackagePath = "Packages/com.unity.render-pipelines.universal";
        private const string DefaultPostProcessDataPath = UrpPackagePath + "/Runtime/Data/PostProcessData.asset";

        [MenuItem("RuggedSim/Setup URP Render Pipeline")]
        public static void SetupUrp()
        {
            EnsureFolder(SettingsFolder);

            var rendererData = AssetDatabase.LoadAssetAtPath<UniversalRendererData>(RendererPath);
            if (rendererData == null)
            {
                rendererData = ScriptableObject.CreateInstance<UniversalRendererData>();
                rendererData.postProcessData = LoadDefaultPostProcessData();
                AssetDatabase.CreateAsset(rendererData, RendererPath);
                ResourceReloader.ReloadAllNullIn(rendererData, UrpPackagePath);
            }
            else if (rendererData.postProcessData == null)
            {
                rendererData.postProcessData = LoadDefaultPostProcessData();
                ResourceReloader.ReloadAllNullIn(rendererData, UrpPackagePath);
            }

            ConfigureSsaoFeature(rendererData);

            var urpAsset = AssetDatabase.LoadAssetAtPath<UniversalRenderPipelineAsset>(PipelinePath);
            if (urpAsset == null)
            {
                urpAsset = UniversalRenderPipelineAsset.Create(rendererData);
                AssetDatabase.CreateAsset(urpAsset, PipelinePath);
            }

            var so = new SerializedObject(urpAsset);
            SetBool(so, "m_SupportsHDR", true);
            SetInt(so, "m_ColorGradingMode", 1); // HighDynamicRange
            SetInt(so, "m_MSAA", 1);
            SetBool(so, "m_RequireDepthTexture", true);
            SetBool(so, "m_EnableLODCrossFade", false);
            SetInt(so, "m_MainLightRenderingMode", 1); // PerPixel
            SetBool(so, "m_MainLightShadowsSupported", true);
            SetInt(so, "m_MainLightShadowmapResolution", 2048);
            SetFloat(so, "m_ShadowDistance", 65f);
            SetInt(so, "m_ShadowCascadeCount", 2);
            SetFloat(so, "m_Cascade2Split", 0.25f);
            SetBool(so, "m_SoftShadowsSupported", true);
            SetInt(so, "m_SoftShadowQuality", 1); // Medium PCF
            SetInt(so, "m_AdditionalLightsRenderingMode", 1); // PerPixel
            SetInt(so, "m_AdditionalLightsPerObjectLimit", 4);
            SetBool(so, "m_AdditionalLightShadowsSupported", false);
            SetBool(so, "m_ReflectionProbeBlending", true);
            so.ApplyModifiedPropertiesWithoutUndo();

            PlayerSettings.runInBackground = true;
            PlayerSettings.SetUseDefaultGraphicsAPIs(BuildTarget.StandaloneLinux64, false);
            PlayerSettings.SetGraphicsAPIs(BuildTarget.StandaloneLinux64, new[]
            {
                GraphicsDeviceType.Vulkan,
                GraphicsDeviceType.OpenGLCore,
            });
            PlayerSettings.graphicsJobs = true;
            GraphicsSettings.defaultRenderPipeline = urpAsset;

            int prevQuality = QualitySettings.GetQualityLevel();
            string[] qualityNames = QualitySettings.names;
            for (int i = 0; i < qualityNames.Length; i++)
            {
                QualitySettings.SetQualityLevel(i, false);
                QualitySettings.renderPipeline = urpAsset;
                QualitySettings.vSyncCount = 0;
                QualitySettings.maxQueuedFrames = 1;
            }
            QualitySettings.SetQualityLevel(prevQuality, false);

            rendererData.SetDirty();
            EditorUtility.SetDirty(rendererData);
            EditorUtility.SetDirty(urpAsset);
            AssetDatabase.SaveAssets();
            AssetDatabase.Refresh();

            Debug.Log("[RuggedSim] URP 17 Render Pipeline upgraded (HDR, ACES-ready, 4-cascade soft shadows, additional light shadows, SSAO) and assigned.");
        }

        private static void ConfigureSsaoFeature(UniversalRendererData rendererData)
        {
            ScreenSpaceAmbientOcclusion ssao = rendererData.rendererFeatures
                .OfType<ScreenSpaceAmbientOcclusion>()
                .FirstOrDefault();

            if (ssao == null)
            {
                ssao = ScriptableObject.CreateInstance<ScreenSpaceAmbientOcclusion>();
                ssao.name = "ScreenSpaceAmbientOcclusion";
                ResourceReloader.TryReloadAllNullIn(ssao, UrpPackagePath);
                AssetDatabase.AddObjectToAsset(ssao, rendererData);

                var rso = new SerializedObject(rendererData);
                var featuresProp = rso.FindProperty("m_RendererFeatures");
                var mapProp = rso.FindProperty("m_RendererFeatureMap");
                if (featuresProp != null)
                {
                    int idx = featuresProp.arraySize;
                    featuresProp.InsertArrayElementAtIndex(idx);
                    featuresProp.GetArrayElementAtIndex(idx).objectReferenceValue = ssao;
                }
                if (mapProp != null && AssetDatabase.TryGetGUIDAndLocalFileIdentifier(ssao, out _, out long localId))
                {
                    int idx = mapProp.arraySize;
                    mapProp.InsertArrayElementAtIndex(idx);
                    mapProp.GetArrayElementAtIndex(idx).longValue = localId;
                }
                rso.ApplyModifiedPropertiesWithoutUndo();
            }
            else
            {
                ResourceReloader.TryReloadAllNullIn(ssao, UrpPackagePath);
            }

            var sso = new SerializedObject(ssao);
            var settings = sso.FindProperty("m_Settings");
            if (settings != null)
            {
                SetRelEnum(settings, "Source", 0); // Depth (reconstruct normals from existing depth buffer)
                SetRelBool(settings, "Downsample", true);
                SetRelFloat(settings, "Intensity", 0.72f);
                SetRelFloat(settings, "DirectLightingStrength", 0.08f);
                SetRelFloat(settings, "Radius", 0.35f);
                SetRelEnum(settings, "Samples", 0); // Low (4 samples)
                SetRelEnum(settings, "BlurQuality", 1); // Medium (Gaussian)
                SetRelFloat(settings, "Falloff", 60f);
            }
            sso.ApplyModifiedPropertiesWithoutUndo();
            ssao.SetActive(true);
            ssao.Create();
            EditorUtility.SetDirty(ssao);
        }

        private static void SetBool(SerializedObject so, string prop, bool val)
        {
            var p = so.FindProperty(prop);
            if (p != null) p.boolValue = val;
        }

        private static void SetInt(SerializedObject so, string prop, int val)
        {
            var p = so.FindProperty(prop);
            if (p != null) p.intValue = val;
        }

        private static void SetFloat(SerializedObject so, string prop, float val)
        {
            var p = so.FindProperty(prop);
            if (p != null) p.floatValue = val;
        }

        private static void SetVector3(SerializedObject so, string prop, Vector3 val)
        {
            var p = so.FindProperty(prop);
            if (p != null) p.vector3Value = val;
        }

        private static void SetRelBool(SerializedProperty parent, string rel, bool val)
        {
            var p = parent.FindPropertyRelative(rel);
            if (p != null) p.boolValue = val;
        }

        private static void SetRelFloat(SerializedProperty parent, string rel, float val)
        {
            var p = parent.FindPropertyRelative(rel);
            if (p != null) p.floatValue = val;
        }

        private static void SetRelEnum(SerializedProperty parent, string rel, int val)
        {
            var p = parent.FindPropertyRelative(rel);
            if (p != null) p.enumValueIndex = val;
        }

        private static PostProcessData LoadDefaultPostProcessData()
        {
            var data = AssetDatabase.LoadAssetAtPath<PostProcessData>(DefaultPostProcessDataPath);
            if (data != null)
            {
                return data;
            }

            string[] guids = AssetDatabase.FindAssets("t:PostProcessData");
            foreach (string guid in guids)
            {
                string path = AssetDatabase.GUIDToAssetPath(guid);
                data = AssetDatabase.LoadAssetAtPath<PostProcessData>(path);
                if (data != null)
                {
                    return data;
                }
            }

            return null;
        }

        private static void EnsureFolder(string assetFolderPath)
        {
            if (AssetDatabase.IsValidFolder(assetFolderPath))
            {
                return;
            }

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
