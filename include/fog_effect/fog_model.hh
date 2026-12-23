#ifndef FOG_EFFECT__FOG_MODEL_HH_
#define FOG_EFFECT__FOG_MODEL_HH_

#include <gz/math/Matrix3.hh>
#include <gz/math/Pose3.hh>
#include <gz/math/Vector3.hh>

#include <array>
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

  // --- Turbulence: patchy, wind-advected density ---
  // Real smoke is not a uniform box: it has dense patches and thin gaps
  // that move and change shape with the wind. Without turbulence every
  // beam crossing the volume scatters at nearly the same distance, which
  // renders as a solid rectangular "wall" of points at the volume face.
  // Turbulence multiplies the local density by a spatially-correlated
  // noise field, so some beams scatter close, others penetrate through
  // gaps and reach the surfaces behind.
  // 0 = legacy uniform density; ~0.7 = strongly patchy.
  double turbulence = 0.0;
  // Noise feature size [m]: larger = bigger smoke billows.
  double noiseScale = 2.5;
  // Reciprocal of noiseScale, precomputed by FogModel::SetVolume.
  double invNoiseScale = 0.4;
  // Advection offset in noise-cell units (wind * time / noiseScale,
  // volume-local frame), updated by the plugin every iteration. The
  // noise is sampled at (p * invNoiseScale - noiseOffset), so the
  // patch pattern drifts with the wind and changes shape over time.
  gz::math::Vector3d noiseOffset{0.0, 0.0, 0.0};
  // Slow global density modulation ("breathing"), updated by the plugin
  // every iteration so the smoke thickens and thins gently.
  double densityMod = 1.0;
  // Axial dilution along the volume's local X axis (the plume axis when
  // wind steering is active): the density multiplier goes from 1.0 at
  // the local -X end (the source) to 1-axialDilution at the +X end
  // (downwind), modeling a plume that thins as it travels and expands.
  // 0 = uniform along the axis (legacy box behavior).
  double axialDilution = 0.0;

  // --- Cone/plume shape (alternative to the ellipsoid) ---
  // When the plume fans out (turbulent meander), the smoke occupies a
  // CONE from the source that widens downwind - an ellipsoid would
  // under-cover the wide downwind end. In cone mode the density lives
  // in a cone along local +X: the source sits at local x =
  // -(halfSize.X - coneRadius0), the far end at coneLength downwind,
  // and the radius grows from coneRadius0 by coneSpread per meter.
  // halfSize must still bound the cone for the ray slab test:
  // halfSize.X >= coneLength/2 + coneRadius0 and halfSize.Y/Z >= the
  // maximum cone radius.
  bool coneShape = false;
  double coneRadius0 = 0.75;   // radius at the source [m]
  double coneSpread = 0.5;     // radius growth per meter downwind
  double coneLength = 5.0;     // axial length from the source [m]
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
// graded-density, turbulent volume.
//
// The optical depth of a ray is the integral of the local extinction
// sigma along its path through the volume. The base density follows a
// smooth ELIPSOIDAL falloff (squared norm, no rectangular faces) with a
// full-density core, and is multiplied by a patchy noise field that
// advects with the wind, so the smoke has billows and gaps instead of a
// uniform rectangular wall. With probability 1 - exp(-tau) the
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
//
// Cost control: the noise field is evaluated only TWICE per ray (at
// 1/3 and 2/3 of the fog segment) and linearly interpolated across the
// integration steps, instead of once per step - this keeps the
// per-point cost low enough for real-time processing of high-resolution
// clouds while still giving along-ray density variation.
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
    this->volume.invNoiseScale =
        _volume.noiseScale > 1e-9 ? 1.0 / _volume.noiseScale : 0.0;
    // ApplyRay is called for every point in a cloud. The volume pose is
    // constant for the whole frame, so do the quaternion inversion and
    // conversion to a rotation matrix once here rather than once per ray.
    this->invRot = gz::math::Matrix3d(_volume.pose.Rot().Inverse());
    this->center = _volume.pose.Pos();
  }
  public: const FogVolume &Volume() const { return this->volume; }
  public: void SetActive(bool _active) { this->active = _active; }
  public: bool Active() const
  {
    return this->active && this->volume.sigmaMax > 0.0;
  }

  // Local extinction at a box-frame position (0 outside the volume).
  // Base density only (ellipsoidal falloff); the turbulence multiplier
  // is applied by ApplyRay, which evaluates the noise field per ray.
  public: double SigmaAt(const gz::math::Vector3d &_localPos) const;

  // Patchy-density multiplier at a volume-local position: 1 = average
  // density, >1 = dense billow, <1 = thin gap. Evaluated from a
  // tileable 3D value-noise grid, advected by volume.noiseOffset.
  // Returns exactly 1 when turbulence is 0 (legacy uniform behavior).
  public: double NoiseMultiplier(const gz::math::Vector3d &_localPos) const;

  // origin/dir in world frame, dir normalized, range = geometry hit
  // distance along the ray (use +infinity for beams that miss all
  // geometry). rng is used for the stochastic scatter.
  public: RayResult ApplyRay(const gz::math::Vector3d &_origin,
                             const gz::math::Vector3d &_dir, double _range,
                             std::mt19937 &_rng) const;

  private: FogVolume volume;
  private: bool active = false;
  // Frame-constant world->volume transform, initialized by SetVolume.
  private: gz::math::Matrix3d invRot{gz::math::Matrix3d::Identity};
  private: gz::math::Vector3d center{gz::math::Vector3d::Zero};

  // Tileable 3D value-noise lattice (32^3 cells, wraps at the edges so
  // the wind can advect the pattern indefinitely). Initialized once
  // with a fixed seed so runs are reproducible.
  private: static const std::array<float, 32 * 32 * 32> &NoiseGrid();
};

}  // namespace fog_effect

#endif  // FOG_EFFECT__FOG_MODEL_HH_
