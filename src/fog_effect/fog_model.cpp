#include "fog_effect/fog_model.hh"

#include <algorithm>
#include <cmath>
#include <limits>

namespace fog_effect
{

//////////////////////////////////////////////////
const std::array<float, 32 * 32 * 32> &FogModel::NoiseGrid()
{
  static const std::array<float, 32 * 32 * 32> grid = []()
  {
    std::array<float, 32 * 32 * 32> g;
    std::mt19937 rng(12345);  // fixed seed: reproducible smoke pattern
    std::uniform_real_distribution<float> dist(0.0f, 1.0f);
    for (auto &v : g)
      v = dist(rng);
    return g;
  }();
  return grid;
}

//////////////////////////////////////////////////
double FogModel::NoiseMultiplier(const gz::math::Vector3d &_p) const
{
  const double turb = this->volume.turbulence;
  if (turb <= 0.0)
    return 1.0;

  // Sample coordinate in noise-cell units, advected by the wind offset.
  const double inv = this->volume.invNoiseScale;
  const auto &off = this->volume.noiseOffset;
  const double x = _p.X() * inv - off.X();
  const double y = _p.Y() * inv - off.Y();
  const double z = _p.Z() * inv - off.Z();

  constexpr int kN = 32;
  const auto &g = NoiseGrid();
  const auto at = [&g](int _x, int _y, int _z) -> double
  { return g[(_z * kN + _y) * kN + _x]; };

  const auto sampleGrid = [&at](double _x, double _y, double _z) -> double
  {
    const int ix = static_cast<int>(std::floor(_x));
    const int iy = static_cast<int>(std::floor(_y));
    const int iz = static_cast<int>(std::floor(_z));
    double fx = _x - ix, fy = _y - iy, fz = _z - iz;
    // Smoothstep the fractions: removes grid-aligned artifacts.
    fx = fx * fx * (3.0 - 2.0 * fx);
    fy = fy * fy * (3.0 - 2.0 * fy);
    fz = fz * fz * (3.0 - 2.0 * fz);

    // Wrapped lattice indices (tileable in all axes).
    const int x0 = ((ix % kN) + kN) % kN, x1 = (x0 + 1) % kN;
    const int y0 = ((iy % kN) + kN) % kN, y1 = (y0 + 1) % kN;
    const int z0 = ((iz % kN) + kN) % kN, z1 = (z0 + 1) % kN;

    // Trilinear interpolation.
    const double c00 = at(x0, y0, z0) + (at(x1, y0, z0) - at(x0, y0, z0)) * fx;
    const double c10 = at(x0, y1, z0) + (at(x1, y1, z0) - at(x0, y1, z0)) * fx;
    const double c01 = at(x0, y0, z1) + (at(x1, y0, z1) - at(x0, y0, z1)) * fx;
    const double c11 = at(x0, y1, z1) + (at(x1, y1, z1) - at(x0, y1, z1)) * fx;
    const double c0 = c00 + (c10 - c00) * fy;
    const double c1 = c01 + (c11 - c01) * fy;
    return c0 + (c1 - c0) * fz;  // in [0,1], mean ~0.5
  };

  // Two-octave fBm: large rolling billows plus finer wispy gaps.
  double n = 0.72 * sampleGrid(x, y, z) +
             0.28 * sampleGrid(x * 2.13 + 7.1, y * 2.13 + 3.7, z * 2.13 + 11.3);

  // Contrast expansion: trilinear/octave averaging pulls values toward 0.5,
  // which would make the patchiness too mild. Push towards 0/1 so there
  // are real gaps and real dense billows.
  n = std::min(1.0, std::max(0.0, 0.5 + (n - 0.5) * 2.5));

  // Map to a density multiplier: mean ~1, range ~[1-1.2*turb, 1+1.2*turb].
  const double m = 1.0 + turb * (2.0 * n - 1.0) * 1.2;
  return std::max(m, 0.03);
}

//////////////////////////////////////////////////
double FogModel::SigmaAt(const gz::math::Vector3d &_p) const
{
  // Bent-over expanding plume: O(1) lookup along a chord-aligned 20-node
  // centerline table with local tangent frames, axial/radial elliptical
  // cross-sections, and a Gaussian-tapered smoothstep profile.
  if (this->volume.plumeShape)
  {
    const auto &v = this->volume;
    const double u = _p.X() - v.plumeOriginX;
    const double rStart = this->plumeRStart;
    const double rEnd = this->plumeREnd;
    const double chord = this->plumeChord;
    if (u < -rStart || u > chord + rEnd)
      return 0.0;

    const double uClamped = std::min(chord, std::max(0.0, u));
    const double sIdx = (uClamped / chord) * (FogVolume::kPlumeNodes - 1);
    int idx = static_cast<int>(sIdx);
    if (idx >= FogVolume::kPlumeNodes - 1)
      idx = FogVolume::kPlumeNodes - 2;
    const double frac = sIdx - static_cast<double>(idx);

    const double sig = v.plumeSigma[idx] +
        (v.plumeSigma[idx + 1] - v.plumeSigma[idx]) * frac;
    if (sig <= 1e-9)
      return 0.0;

    const double cx = uClamped + v.plumeOriginX;
    const double cy = v.plumeCenterY[idx] +
        (v.plumeCenterY[idx + 1] - v.plumeCenterY[idx]) * frac;
    const double cz = v.plumeCenterZ[idx] +
        (v.plumeCenterZ[idx + 1] - v.plumeCenterZ[idx]) * frac;
    // Evaluate the precomputed local ellipsoid quadratic form. The six
    // coefficients are interpolated between adjacent nodes, which is a
    // positive-definite blend and avoids per-ray vector normalization,
    // cross products, and temporary Vector3d objects.
    const auto &qa = v.plumeQuadratic[idx];
    const auto &qb = v.plumeQuadratic[idx + 1];
    const double qxx = qa[0] + (qb[0] - qa[0]) * frac;
    const double qxy = qa[1] + (qb[1] - qa[1]) * frac;
    const double qxz = qa[2] + (qb[2] - qa[2]) * frac;
    const double qyy = qa[3] + (qb[3] - qa[3]) * frac;
    const double qyz = qa[4] + (qb[4] - qa[4]) * frac;
    const double qzz = qa[5] + (qb[5] - qa[5]) * frac;
    const double dx = _p.X() - cx;
    const double dy = _p.Y() - cy;
    const double dz = _p.Z() - cz;
    double q2 = 0.0;
    if (qxx + qyy + qzz > 1e-12)
    {
      q2 = qxx * dx * dx + qyy * dy * dy + qzz * dz * dz +
          2.0 * (qxy * dx * dy + qxz * dx * dz + qyz * dy * dz);
    }
    else
    {
      // Compatibility fallback for a manually constructed legacy volume
      // that has no precomputed local frames. These radii are needed only
      // on this uncommon path, not for every density sample.
      const double rx = std::max(1e-6, v.plumeRadiusX[idx] +
          (v.plumeRadiusX[idx + 1] - v.plumeRadiusX[idx]) * frac);
      const double ry = std::max(1e-6, v.plumeRadiusY[idx] +
          (v.plumeRadiusY[idx + 1] - v.plumeRadiusY[idx]) * frac);
      const double rz = std::max(1e-6, v.plumeRadiusZ[idx] +
          (v.plumeRadiusZ[idx + 1] - v.plumeRadiusZ[idx]) * frac);
      const double ax = dx / rx;
      const double ay = dy / ry;
      const double az = dz / rz;
      q2 = ax * ax + ay * ay + az * az;
    }
    // Smooth hemispherical end-cap terms at source and downwind tip. The
    // axial term above handles interior puff overlap; these terms tighten
    // the two exterior caps without a hard cutoff.
    if (u < 0.0)
    {
      const double du = u / std::max(1e-6, v.plumeRadiusX[0]);
      q2 += du * du;
    }
    else if (u > chord)
    {
      const double du = (u - chord) /
          std::max(1e-6, v.plumeRadiusX[FogVolume::kPlumeNodes - 1]);
      q2 += du * du;
    }
    if (q2 >= 1.0)
      return 0.0;

    const double core2 = this->plumeCore2;
    if (q2 <= core2)
      return sig * v.densityMod;
    const double t = (q2 - core2) / (1.0 - core2);
    const double smooth = 1.0 - t * t * (3.0 - 2.0 * t);
    const double radialProfile = smooth * std::exp(-1.5 * t);
    return sig * radialProfile * v.densityMod;
  }

  // Cone/plume shape: density inside a cone from the source (local -X
  // end) widening downwind. Used for fanning plumes, where an ellipsoid
  // would under-cover the wide downwind end of the smoke cloud.
  if (this->volume.coneShape)
  {
    const auto &v = this->volume;
    // Axial distance from the source: 0 at the source, coneLength at
    // the far end. The source sits at local x = -(halfSize.X - r0).
    const double axial = _p.X() + v.halfSize.X() - v.coneRadius0;
    if (axial < -v.coneRadius0 ||
        axial > v.coneLength + v.coneRadius0)
      return 0.0;
    const double lat2 = _p.Y() * _p.Y() + _p.Z() * _p.Z();
    const double radius = v.coneRadius0 +
        v.coneSpread * std::max(0.0, axial);
    // Reject rays outside the cone before taking the square root. For
    // the normal positive-radius case this is exactly the old q >= 1
    // test; the fallback below retains the degenerate-radius behavior.
    if (radius > 1e-6 && lat2 >= radius * radius)
      return 0.0;
    const double q = std::sqrt(lat2) / std::max(1e-6, radius);
    if (q >= 1.0)
      return 0.0;
    double base = v.sigmaMax * v.densityMod;
    // Axial dilution: thin from the source toward the far end.
    if (v.axialDilution > 0.0)
      base *= 1.0 - v.axialDilution *
          std::min(1.0, std::max(0.0, axial / std::max(1e-6, v.coneLength)));
    // Soft caps at both axial ends (no hard edges at the source or at
    // the far end of the plume).
    if (axial < 0.0)
      base *= 1.0 + axial / v.coneRadius0;
    else if (axial > v.coneLength)
      base *= 1.0 - (axial - v.coneLength) / v.coneRadius0;
    // Lateral falloff: full density inside the core fraction, smoothstep
    // ramp to zero at the cone surface.
    const double core = v.coreFraction;
    if (q <= core)
      return base;
    const double t = (q - core) / (1.0 - core);
    return base * (1.0 - t * t * (3.0 - 2.0 * t));
  }

  const auto &ih = this->volume.invHalfSize;
  // Squared ELIPSOID norm from the center: 0 at the core, 1 at the
  // surface. Iso-density surfaces are ellipsoids, so the smoke has no
  // rectangular faces (a box norm would render as a rectangular wall).
  // No sqrt needed: the ramp below works directly in squared space.
  const double ax = _p.X() * ih.X();
  const double ay = _p.Y() * ih.Y();
  const double az = _p.Z() * ih.Z();
  const double q2 = ax * ax + ay * ay + az * az;
  if (q2 >= 1.0)
    return 0.0;
  const double core = this->volume.coreFraction;
  const double core2 = core * core;
  double base = this->volume.sigmaMax * this->volume.densityMod;
  // Axial dilution: thin the density from the source end (local -X)
  // toward the downwind end (local +X). Nearly free: ax is already
  // computed above, and the multiplier is exactly 1 when disabled.
  if (this->volume.axialDilution > 0.0)
    base *= 1.0 - this->volume.axialDilution * (ax + 1.0) * 0.5;
  if (q2 <= core2)
    return base;
  // Smoothstep ramp from full density at the core boundary to zero at
  // the ellipsoid surface: soft edges, so driving into the smoke
  // thickens gradually.
  const double t = (q2 - core2) / (1.0 - core2);
  return base * (1.0 - t * t * (3.0 - 2.0 * t));
}

//////////////////////////////////////////////////
RayResult FogModel::ApplyRay(const gz::math::Vector3d &_origin,
                             const gz::math::Vector3d &_dir, double _range,
                             std::mt19937 &_rng) const
{
  RayResult result;
  result.range = _range;
  if (!this->Active() || std::isnan(_range) || _range <= 0.0)
    return result;
  return this->ApplyRayWithLocalOrigin(
      this->LocalOrigin(_origin), _dir, _range, _rng);
}

//////////////////////////////////////////////////
RayResult FogModel::ApplyRayWithLocalOrigin(
    const gz::math::Vector3d &_localOrigin,
    const gz::math::Vector3d &_dir, double _range,
    std::mt19937 &_rng) const
{
  RayResult result;
  result.range = _range;
  // NaN or non-positive ranges are unusable; +inf (missed beam) is
  // allowed so the beam can still scatter off the fog.
  if (!this->Active() || std::isnan(_range) || _range <= 0.0)
    return result;

  // Ray into the box local frame. invRot/center are cached by SetVolume
  // (a quaternion RotateVector per ray was a substantial hot-path cost).
  // Batch callers supply the already transformed origin once per frame.
  const gz::math::Vector3d &o = _localOrigin;
  const gz::math::Vector3d d = this->invRot * _dir;
  const auto &h = this->volume.halfSize;

  // Slab test: parametric interval [tEnter, tExit] inside the box.
  double tEnter = -std::numeric_limits<double>::infinity();
  double tExit = std::numeric_limits<double>::infinity();
  for (int axis = 0; axis < 3; ++axis)
  {
    const double oa = o[axis];
    const double da = d[axis];
    const double ha = h[axis];
    if (std::abs(da) < 1e-12)
    {
      if (std::abs(oa) > ha)
        return result;  // parallel and outside: no fog on this ray
      continue;
    }
    double t1 = (-ha - oa) / da;
    double t2 = (ha - oa) / da;
    if (t1 > t2)
      std::swap(t1, t2);
    tEnter = std::max(tEnter, t1);
    tExit = std::min(tExit, t2);
  }
  if (tExit <= std::max(tEnter, 0.0))
    return result;  // box behind the ray origin or missed

  // Fog segment actually traveled before hitting the surface.
  const double t0 = std::max(tEnter, 0.0);
  const double t1 = std::min(tExit, _range);
  if (t1 <= t0)
    return result;  // fog entirely behind the geometry hit

  // Integrate the graded, turbulent density along the segment
  // (midpoint rule). Adaptive step count (~1.5 m resolution, 4..12
  // steps) keeps the per-point cost low enough for real-time processing
  // of high-resolution clouds.
  const double segLen = t1 - t0;
  const int kSteps = std::max(5, std::min(14,
      static_cast<int>(std::ceil(segLen / 1.3))));
  const double dt = segLen / kSteps;
  // Patchy density: sample the turbulence multiplier at 1/3 and 2/3 of
  // the segment and interpolate across the steps. Two noise evaluations
  // per ray instead of one per step keeps the cost low while still
  // giving along-ray variation (dense billows and thin gaps), which is
  // what breaks the uniform "wall" of returns at the volume face.
  double mA = 1.0, mB = 1.0;
  // Non-finite turbulence can make the noise multiplier infinite. Keep
  // the legacy evaluation and zero-density multiplication for that
  // degenerate case (including 0 * inf); finite configurations retain
  // the lazy noise evaluation and zero-density skip below. The Boolean
  // form also preserves the legacy guard's false result for NaN.
  const bool legacyNonFiniteTurbulence =
      !std::isfinite(this->volume.turbulence);
  if (legacyNonFiniteTurbulence && this->volume.turbulence > 0.0)
  {
    mA = this->NoiseMultiplier(o + d * (t0 + segLen * 0.33));
    mB = this->NoiseMultiplier(o + d * (t0 + segLen * 0.66));
  }
  bool noiseInitialized = legacyNonFiniteTurbulence ||
      !(this->volume.turbulence > 0.0);
  double cum[15];
  cum[0] = 0.0;
  // Early-out: once the cumulative optical depth passes kTauCap the
  // transmission exp(-tau) <= 0.0025 is far below minTransmission, so
  // the outcome is already decided (scatter inside the integrated part,
  // or drop/miss) and integrating further would only burn CPU. This
  // bounds the per-ray cost exactly in the expensive case (sensor
  // engulfed in dense smoke, where every ray used to run all 12 steps).
  constexpr double kTauCap = 6.0;
  int kActual = kSteps;
  for (int i = 0; i < kSteps; ++i)
  {
    const double tm = t0 + (i + 0.5) * dt;
    const double sigma = this->SigmaAt(o + d * tm);
    if (sigma == 0.0 && !legacyNonFiniteTurbulence)
    {
      cum[i + 1] = cum[i];
      continue;
    }
    if (!noiseInitialized)
    {
      // Rays crossing the broad bounding box but missing the actual plume
      // need no noise work. Initialize at the original positions only when
      // the first nonzero density sample proves the ray intersects it.
      mA = this->NoiseMultiplier(o + d * (t0 + segLen * 0.33));
      mB = this->NoiseMultiplier(o + d * (t0 + segLen * 0.66));
      noiseInitialized = true;
    }
    const double frac = (static_cast<double>(i) + 0.5) / kSteps;
    const double m = mA + (mB - mA) * frac;
    cum[i + 1] = cum[i] + sigma * m * dt;
    if (cum[i + 1] >= kTauCap)
    {
      kActual = i + 1;
      break;
    }
  }
  const double tau = cum[kActual];
  if (tau <= 1e-12)
    return result;  // ray only grazes the soft edge: no fog interaction

  const double transmission = std::exp(-tau);
  std::uniform_real_distribution<double> uniform(0.0, 1.0);
  if (uniform(_rng) < 1.0 - transmission)
  {
    // Backscatter: sample the scatter position by inverse CDF on the
    // cumulative optical depth (truncated at the segment end, or at the
    // tau cap when the integration early-outed - the remaining path has
    // negligible transmission anyway).
    const double u = uniform(_rng);
    const double target = -std::log(1.0 - u * (1.0 - transmission));
    double s = (kActual < kSteps) ? t0 + kActual * dt : t1;
    for (int i = 0; i < kActual; ++i)
    {
      if (cum[i + 1] >= target)
      {
        const double seg = cum[i + 1] - cum[i];
        const double frac = seg > 1e-12 ? (target - cum[i]) / seg : 0.0;
        s = t0 + (i + frac) * dt;
        break;
      }
    }
    result.type = RayResult::Type::kFog;
    result.range = s;
    result.intensity = this->volume.backscatterIntensity;
    return result;
  }

  // Transmitted beam: attenuated surface return, dropped below threshold.
  // A missed beam (_range = inf) that does not scatter stays a miss.
  if (transmission < this->volume.minTransmission &&
      std::isfinite(_range))
  {
    result.type = RayResult::Type::kDrop;
    return result;
  }
  result.type = RayResult::Type::kSurface;
  result.intensityScale = this->volume.attenuateSurfaceIntensity
      ? transmission : 1.0;
  return result;
}

}  // namespace fog_effect
