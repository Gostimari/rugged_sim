#ifndef FOG_EFFECT__FOG_MODEL_HH_
#define FOG_EFFECT__FOG_MODEL_HH_

#include <gz/math/Pose3.hh>
#include <gz/math/Vector3.hh>

#include <random>

namespace fog_effect
{

// A box-shaped participating medium (smoke/fog) in the world, with a
// graded density: full extinction in an inner core, ramping smoothly to
// zero at the box faces (soft edges), so a sensor driving into the smoke
// sees a gradual thickening instead of a hard wall.
struct FogVolume
{
  // World pose of the box center.
  gz::math::Pose3d pose{gz::math::Pose3d::Zero};
  // Box half extents in the box frame.
  gz::math::Vector3d halfSize{5.0, 10.0, 3.0};
  // Reciprocal of halfSize (0 for degenerate axes), computed by
  // FogModel::SetVolume so SigmaAt uses multiplications instead of
  // divisions (major per-ray cost saving for high-resolution clouds).
  gz::math::Vector3d invHalfSize{0.2, 0.1, 0.333333};
  // Peak extinction coefficient [1/m] at the core. Calibrated against a
  // real Hesai QT128 smoke-cannon bag: dense smoke gives a median scatter
  // range of ~0.14 m with ~80% of returns inside 0.3 m.
  double sigmaMax = 6.0;
  // Fraction of the box (box-norm distance from the center, 0..1) that
  // keeps full density before the smoothstep ramp down to zero at the
  // faces. 0 = hard-edged box, higher = narrower ramp (effect starts
  // closer to the dense core). Default 0.75 keeps the onset within ~1-2 m
  // of the volume face for typical emitter sizes.
  double coreFraction = 0.75;
  // Intensity reported for fog (backscatter) returns, in the sensor's
  // own intensity scale. Negative (default) = keep the original point's
  // intensity, so fog returns blend with the rest of the cloud (the real
  // QT128 bag shows smoke returns at intensity comparable to surfaces).
  // A >= 0 value overrides with a fixed intensity.
  double backscatterIntensity = -1.0;
  // Surface returns attenuated below this transmission fraction are
  // dropped (models the detector threshold in dense fog).
  double minTransmission = 0.03;
  // Whether surviving surface returns have their intensity scaled by the
  // transmission. Disabled by default: the real QT128 bag shows no
  // dimming of the returns that penetrate smoke (its intensity metric is
  // a reflectivity estimate with AGC, not a photon count).
  bool attenuateSurfaceIntensity = false;
};

struct RayResult
{
  enum class Type
  {
    kSurface,  // geometry return, possibly attenuated
    kFog,      // backscatter return from a smoke particle
    kDrop      // return below detection threshold
  };
  Type type = Type::kSurface;
  double range = 0.0;           // range along the ray (kFog: scatter distance)
  double intensityScale = 1.0;  // kSurface: attenuation factor
  double intensity = 0.0;       // kFog: absolute fog return intensity
};

// Beer-Lambert fog interaction model for a single lidar ray, in a
// graded-density box volume.
//
// The optical depth of a ray is the integral of the local extinction
// sigma along its path through the box (sigma is full in the inner core
// and ramps to zero at the faces). With probability 1 - exp(-tau) the
// beam scatters off a smoke particle and returns from inside the fog at
// a random distance (inverse-CDF sampling on the cumulative optical
// depth) - this produces the close-range shell around a sensor engulfed
// in smoke, with a gradual onset as the sensor drives into the volume.
// With the remaining probability exp(-tau) the beam reaches the surface;
// returns attenuated below minTransmission are dropped.
//
// Beams that miss all geometry (range = +inf) can also scatter off the
// fog: in the real QT128 bag the valid return rate *rises* in smoke
// (57% -> 75%) because beams that previously hit nothing now return from
// smoke particles. Pass _range = infinity for such beams; a kSurface
// result then means "still no return" and the caller leaves the point
// invalid.
class FogModel
{
  public: void SetVolume(const FogVolume &_volume)
  {
    this->volume = _volume;
    const auto &h = _volume.halfSize;
    this->volume.invHalfSize = gz::math::Vector3d(
        h.X() > 1e-9 ? 1.0 / h.X() : 0.0,
        h.Y() > 1e-9 ? 1.0 / h.Y() : 0.0,
        h.Z() > 1e-9 ? 1.0 / h.Z() : 0.0);
  }
  public: const FogVolume &Volume() const { return this->volume; }
  public: void SetActive(bool _active) { this->active = _active; }
  public: bool Active() const
  {
    return this->active && this->volume.sigmaMax > 0.0;
  }

  // Local extinction at a box-frame position (0 outside the box).
  public: double SigmaAt(const gz::math::Vector3d &_localPos) const;

  // origin/dir in world frame, dir normalized, range = geometry hit
  // distance along the ray (use +infinity for beams that miss all
  // geometry). rng is used for the stochastic scatter.
  public: RayResult ApplyRay(const gz::math::Vector3d &_origin,
                             const gz::math::Vector3d &_dir, double _range,
                             std::mt19937 &_rng) const;

  private: FogVolume volume;
  private: bool active = false;
};

}  // namespace fog_effect

#endif  // FOG_EFFECT__FOG_MODEL_HH_
