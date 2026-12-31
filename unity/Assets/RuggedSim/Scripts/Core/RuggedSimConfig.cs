using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using UnityEngine;

namespace RuggedSim.Core
{
    /// <summary>
    /// Runtime simulation configuration matching launch/gazebo.launch.py arguments.
    /// Parses CLI arguments when launched as a standalone player and exposes
    /// per-world spawn poses and robot height offsets.
    /// </summary>
    public class RuggedSimConfig : MonoBehaviour
    {
        public static readonly Dictionary<string, Vector3> SpawnPosesRos = new Dictionary<string, Vector3>(StringComparer.OrdinalIgnoreCase)
        {
            { "forest_ground-50-easy",    new Vector3(0.0f, 20.0f, 4.1f) },
            { "forest_ground-50-medium",  new Vector3(0.0f, 20.0f, 4.9f) },
            { "forest_ground-50-hard",    new Vector3(0.0f, 20.0f, 5.6f) },
            { "forest_ground-100-easy",   new Vector3(0.0f, 20.0f, 4.1f) },
            { "forest_ground-100-medium", new Vector3(0.0f, 20.0f, 4.9f) },
            { "forest_ground-100-hard",   new Vector3(0.0f, 20.0f, 5.6f) },
            { "forest_ground-200-easy",   new Vector3(0.0f, 40.0f, 4.6f) },
            { "forest_ground-200-medium", new Vector3(0.0f, 40.0f, 5.1f) },
            { "forest_ground-200-hard",   new Vector3(0.0f, 40.0f, 5.7f) },
        };

        public static readonly Dictionary<string, float> SpawnZOffset = new Dictionary<string, float>(StringComparer.OrdinalIgnoreCase)
        {
            { "vl400",  0.0f },
            { "bunker", -1.4f },
        };

        [Header("World & Robot")]
        public string worldName = "forest_ground-50-medium";
        public string robotName = "bunker";
        public bool headless = false;

        [Header("Spawn Pose Override (ROS ENU)")]
        public bool overrideX = false;
        public bool overrideY = false;
        public bool overrideZ = false;
        public Vector3 spawnPositionRos = Vector3.zero;
        public float spawnYawRad = -1.57f;

        [Header("Fog Generator Override")]
        public bool fogEnabled = false;
        public bool overrideFogPosition = false;
        public Vector3 fogPositionRos = Vector3.zero;
        public bool overrideFogIntensity = false;
        public float fogIntensity = 85.0f;
        public bool overrideFogSize = false;
        public float fogSize = 1.6f;

        [Header("Wind Override (ROS World m/s)")]
        public bool overrideWind = false;
        public Vector3 windRos = new Vector3(0.0f, 2.0f, 0.0f);

        private void Awake()
        {
            ApplyEnvironmentVariables();
            ParseCommandLineArgs(Environment.GetCommandLineArgs());
        }

        private void ApplyEnvironmentVariables()
        {
            string envWorld = Environment.GetEnvironmentVariable("WORLD");
            if (!string.IsNullOrWhiteSpace(envWorld))
                worldName = NormalizeWorldName(envWorld);

            string envRobot = Environment.GetEnvironmentVariable("ROBOT");
            if (!string.IsNullOrWhiteSpace(envRobot))
                robotName = envRobot.Trim().ToLowerInvariant();

            string envHeadless = Environment.GetEnvironmentVariable("HEADLESS");
            if (string.Equals(envHeadless, "true", StringComparison.OrdinalIgnoreCase) || envHeadless == "1")
                headless = true;

            string envFog = Environment.GetEnvironmentVariable("FOG_ENABLED");
            if (!string.IsNullOrWhiteSpace(envFog))
                fogEnabled = string.Equals(envFog, "true", StringComparison.OrdinalIgnoreCase) || envFog == "1";

            if (TryParseFloat(Environment.GetEnvironmentVariable("FOG_INTENSITY"), out float fi))
            {
                fogIntensity = fi;
                overrideFogIntensity = true;
            }
            if (TryParseFloat(Environment.GetEnvironmentVariable("FOG_SIZE"), out float fs))
            {
                fogSize = fs;
                overrideFogSize = true;
            }

            bool hasWx = TryParseFloat(Environment.GetEnvironmentVariable("WIND_X"), out float wx);
            bool hasWy = TryParseFloat(Environment.GetEnvironmentVariable("WIND_Y"), out float wy);
            bool hasWz = TryParseFloat(Environment.GetEnvironmentVariable("WIND_Z"), out float wz);
            if (hasWx && hasWy && hasWz)
            {
                windRos = new Vector3(wx, wy, wz);
                overrideWind = true;
            }
        }

        public string NormalizeWorldName(string raw)
        {
            if (string.IsNullOrEmpty(raw))
                return "forest_ground-50-medium";
            string name = Path.GetFileName(raw);
            if (name.EndsWith(".world", StringComparison.OrdinalIgnoreCase))
                name = name.Substring(0, name.Length - 6);
            if (name.EndsWith(".json", StringComparison.OrdinalIgnoreCase))
                name = name.Substring(0, name.Length - 5);
            return name;
        }

        public Vector3 ResolveSpawnPositionRos()
        {
            string key = NormalizeWorldName(worldName);
            Vector3 basePos = SpawnPosesRos.TryGetValue(key, out Vector3 tablePos)
                ? tablePos
                : new Vector3(0.0f, 0.0f, 0.5f);

            float zOffset = SpawnZOffset.TryGetValue(robotName, out float off) ? off : 0.0f;
            basePos.z += zOffset;

            return new Vector3(
                overrideX ? spawnPositionRos.x : basePos.x,
                overrideY ? spawnPositionRos.y : basePos.y,
                overrideZ ? spawnPositionRos.z : basePos.z
            );
        }

        public void ParseCommandLineArgs(string[] args)
        {
            bool hasFogX = false, hasFogY = false, hasFogZ = false;
            bool hasWindX = false, hasWindY = false, hasWindZ = false;

            for (int i = 0; i < args.Length; i++)
            {
                string arg = args[i];
                if (arg == "--headless" || arg == "-batchmode")
                {
                    headless = true;
                    continue;
                }

                if (i + 1 >= args.Length)
                    continue;

                string next = args[i + 1];
                switch (arg)
                {
                    case "--world":
                        worldName = NormalizeWorldName(next);
                        i++;
                        break;
                    case "--robot":
                        robotName = next.Trim().ToLowerInvariant();
                        i++;
                        break;
                    case "--x":
                        if (TryParseFloat(next, out float x)) { spawnPositionRos.x = x; overrideX = true; }
                        i++;
                        break;
                    case "--y":
                        if (TryParseFloat(next, out float y)) { spawnPositionRos.y = y; overrideY = true; }
                        i++;
                        break;
                    case "--z":
                        if (TryParseFloat(next, out float z)) { spawnPositionRos.z = z; overrideZ = true; }
                        i++;
                        break;
                    case "--yaw":
                        if (TryParseFloat(next, out float yaw)) { spawnYawRad = yaw; }
                        i++;
                        break;
                    case "--fog-enabled":
                        fogEnabled = string.Equals(next, "true", StringComparison.OrdinalIgnoreCase) || next == "1";
                        i++;
                        break;
                    case "--fog-x":
                        if (TryParseFloat(next, out float fx)) { fogPositionRos.x = fx; hasFogX = true; }
                        i++;
                        break;
                    case "--fog-y":
                        if (TryParseFloat(next, out float fy)) { fogPositionRos.y = fy; hasFogY = true; }
                        i++;
                        break;
                    case "--fog-z":
                        if (TryParseFloat(next, out float fz)) { fogPositionRos.z = fz; hasFogZ = true; }
                        i++;
                        break;
                    case "--fog-intensity":
                        if (TryParseFloat(next, out float fi)) { fogIntensity = fi; overrideFogIntensity = true; }
                        i++;
                        break;
                    case "--fog-size":
                        if (TryParseFloat(next, out float fs)) { fogSize = fs; overrideFogSize = true; }
                        i++;
                        break;
                    case "--wind-x":
                        if (TryParseFloat(next, out float wx)) { windRos.x = wx; hasWindX = true; }
                        i++;
                        break;
                    case "--wind-y":
                        if (TryParseFloat(next, out float wy)) { windRos.y = wy; hasWindY = true; }
                        i++;
                        break;
                    case "--wind-z":
                        if (TryParseFloat(next, out float wz)) { windRos.z = wz; hasWindZ = true; }
                        i++;
                        break;
                }
            }

            overrideFogPosition = hasFogX && hasFogY && hasFogZ;
            overrideWind = hasWindX && hasWindY && hasWindZ;
        }

        private static bool TryParseFloat(string s, out float value)
        {
            return float.TryParse(s, NumberStyles.Float, CultureInfo.InvariantCulture, out value);
        }
    }
}
