using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using UnityEngine;

namespace RuggedSim.Sensors
{
    public struct LidarPatternRay
    {
        public float AzimuthRad;
        public float ElevationRad;
        public Vector3 DirectionRos;
        public double OffsetTimeSec;
        public byte RingOrLine;
    }

    /// <summary>
    /// Parses scan_patterns/HAP.csv (Livox non-repetitive pattern) and
    /// scan_patterns/hesai_qt128_rings.csv (Hesai QT128 128-ring pattern).
    /// </summary>
    public static class LidarScanPattern
    {
        public static LidarPatternRay[] LoadLivoxHapCsv(string csvPath, int lineCount = 4)
        {
            if (!File.Exists(csvPath))
            {
                Debug.LogError($"[LidarScanPattern] Missing Livox HAP CSV: {csvPath}");
                return Array.Empty<LidarPatternRay>();
            }

            var rays = new List<LidarPatternRay>(1048576);
            using var reader = new StreamReader(csvPath);
            string header = reader.ReadLine(); // Time/s,Azimuth/deg,Zenith/deg
            if (header == null)
                return Array.Empty<LidarPatternRay>();

            int idx = 0;
            string line;
            while ((line = reader.ReadLine()) != null)
            {
                if (string.IsNullOrWhiteSpace(line)) continue;
                string[] parts = line.Split(',');
                if (parts.Length < 3) continue;

                if (!double.TryParse(parts[0], NumberStyles.Float, CultureInfo.InvariantCulture, out double tSec) ||
                    !float.TryParse(parts[1], NumberStyles.Float, CultureInfo.InvariantCulture, out float azDeg) ||
                    !float.TryParse(parts[2], NumberStyles.Float, CultureInfo.InvariantCulture, out float zenDeg))
                {
                    continue;
                }

                // Match Livox convention: elevation = 90 - zenith
                float elDeg = 90.0f - zenDeg;
                float az = azDeg * Mathf.Deg2Rad;
                float el = elDeg * Mathf.Deg2Rad;
                float cosEl = Mathf.Cos(el);

                rays.Add(new LidarPatternRay
                {
                    AzimuthRad = az,
                    ElevationRad = el,
                    DirectionRos = new Vector3(cosEl * Mathf.Cos(az), cosEl * Mathf.Sin(az), Mathf.Sin(el)),
                    OffsetTimeSec = tSec,
                    RingOrLine = (byte)(idx % Math.Max(1, lineCount)),
                });
                idx++;
            }

            return rays.ToArray();
        }

        public static LidarPatternRay[] LoadHesaiQt128RingsCsv(string csvPath, double scanPeriodSec = 0.1)
        {
            if (!File.Exists(csvPath))
            {
                Debug.LogError($"[LidarScanPattern] Missing Hesai QT128 CSV: {csvPath}");
                return Array.Empty<LidarPatternRay>();
            }

            var rays = new List<LidarPatternRay>(128 * 900);
            var rings = new List<(byte ring, float elRad, int azSamples)>(128);
            int maxSamples = 1;

            using (var reader = new StreamReader(csvPath))
            {
                reader.ReadLine(); // ring,elevation_deg,azimuth_samples
                string line;
                while ((line = reader.ReadLine()) != null)
                {
                    if (string.IsNullOrWhiteSpace(line)) continue;
                    string[] parts = line.Split(',');
                    if (parts.Length < 3) continue;

                    if (!int.TryParse(parts[0], NumberStyles.Integer, CultureInfo.InvariantCulture, out int ring) ||
                        !float.TryParse(parts[1], NumberStyles.Float, CultureInfo.InvariantCulture, out float elDeg) ||
                        !int.TryParse(parts[2], NumberStyles.Integer, CultureInfo.InvariantCulture, out int azCount))
                    {
                        continue;
                    }

                    rings.Add(((byte)ring, elDeg * Mathf.Deg2Rad, Math.Max(1, azCount)));
                    if (azCount > maxSamples) maxSamples = azCount;
                }
            }

            for (int r = 0; r < rings.Count; r++)
            {
                var (ring, el, azCount) = rings[r];
                float cosEl = Mathf.Cos(el);
                float sinEl = Mathf.Sin(el);
                for (int c = 0; c < azCount; c++)
                {
                    float frac = (float)c / azCount;
                    float az = -Mathf.PI + 2.0f * Mathf.PI * frac;
                    rays.Add(new LidarPatternRay
                    {
                        AzimuthRad = az,
                        ElevationRad = el,
                        DirectionRos = new Vector3(cosEl * Mathf.Cos(az), cosEl * Mathf.Sin(az), sinEl),
                        OffsetTimeSec = frac * scanPeriodSec,
                        RingOrLine = ring,
                    });
                }
            }

            return rays.ToArray();
        }
    }
}
