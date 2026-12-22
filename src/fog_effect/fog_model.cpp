#include "fog_effect/fog_model.hh"

#include <algorithm>
#include <cmath>
#include <limits>

namespace fog_effect
{

//////////////////////////////////////////////////
double FogModel::SigmaAt(const gz::math::Vector3d &_p) const
{
  const auto &ih = this->volume.invHalfSize;
  // Box-norm distance from the center: 0 at the core, 1 at the faces.
  // Multiplications only (invHalfSize precomputed) - this runs millions
  // of times per second for high-resolution clouds.
  double q = std::abs(_p.X()) * ih.X();
  q = std::max(q, std::abs(_p.Y()) * ih.Y());
  q = std::max(q, std::abs(_p.Z()) * ih.Z());
  if (q >= 1.0)
    return 0.0;
  const double core = this->volume.coreFraction;
  if (q <= core)
    return this->volume.sigmaMax;
  // Smoothstep ramp from full density at the core boundary to zero at
  // the face: soft edges, so driving into the smoke thickens gradually.
  const double t = (q - core) / (1.0 - core);
  return this->volume.sigmaMax * (1.0 - t * t * (3.0 - 2.0 * t));
}

//////////////////////////////////////////////////
RayResult FogModel::ApplyRay(const gz::math::Vector3d &_origin,
                             const gz::math::Vector3d &_dir, double _range,
                             std::mt19937 &_rng) const
{
  RayResult result;
  result.range = _range;
  // NaN or non-positive ranges are unusable; +inf (missed beam) is
  // allowed so the beam can still scatter off the fog.
  if (!this->Active() || std::isnan(_range) || _range <= 0.0)
    return result;

  // Ray into the box local frame.
  const auto invRot = this->volume.pose.Rot().Inverse();
  const gz::math::Vector3d o =
      invRot.RotateVector(_origin - this->volume.pose.Pos());
  const gz::math::Vector3d d = invRot.RotateVector(_dir);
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

  // Integrate the graded density along the segment (midpoint rule).
  // Adaptive step count (~1.5 m resolution, 4..12 steps) keeps the
  // per-point cost low enough for real-time processing of 57k-point
  // clouds at 10 Hz.
  const double segLen = t1 - t0;
  const int kSteps = std::max(4, std::min(12,
      static_cast<int>(std::ceil(segLen / 1.5))));
  const double dt = segLen / kSteps;
  double cum[13];
  cum[0] = 0.0;
  for (int i = 0; i < kSteps; ++i)
  {
    const double tm = t0 + (i + 0.5) * dt;
    cum[i + 1] = cum[i] + this->SigmaAt(o + d * tm) * dt;
  }
  const double tau = cum[kSteps];
  if (tau <= 1e-12)
    return result;  // ray only grazes the soft edge: no fog interaction

  std::uniform_real_distribution<double> uniform(0.0, 1.0);
  if (uniform(_rng) < 1.0 - std::exp(-tau))
  {
    // Backscatter: sample the scatter position by inverse CDF on the
    // cumulative optical depth (truncated at the segment end).
    const double u = uniform(_rng);
    const double target = -std::log(1.0 - u * (1.0 - std::exp(-tau)));
    double s = t1;
    for (int i = 0; i < kSteps; ++i)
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
  const double transmission = std::exp(-tau);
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
