#ifndef FOG_EFFECT__FOG_LIDAR_EFFECT_HH_
#define FOG_EFFECT__FOG_LIDAR_EFFECT_HH_

#include <gz/msgs/image.pb.h>
#include <gz/msgs/laserscan.pb.h>
#include <gz/msgs/particle_emitter.pb.h>
#include <gz/msgs/pointcloud_packed.pb.h>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/System.hh>
#include <gz/transport/Node.hh>

#include <map>
#include <atomic>
#include <mutex>
#include <random>
#include <string>
#include <vector>

#include "fog_effect/fog_model.hh"

namespace fog_effect
{

// One lidar stream to process: subscribe <input>, apply the fog model,
// republish on <output>. When the fog is inactive the input is republished
// unchanged (pass-through), so /fogged/* topics always stay alive as long
// as the fog generator model exists in the world.
struct StreamConfig
{
  enum class Type { kScan, kCloud, kImage };
  Type type = Type::kCloud;
  std::string input;
  std::string output;
  std::string sensorName;  // gz entity name of the sensor, for its world pose
  gz::transport::Node::Publisher pub;

  // Optional angular FoV of an ORGANIZED cloud (height > 1), used to
  // recover the ray direction of points that missed all geometry (NaN)
  // so those beams can also scatter off the fog - matching the real
  // sensor behavior where the valid return rate rises in smoke.
  // Angles in radians, row 0 = elMin, column 0 = azMin.
  bool hasFov = false;
  double azMin = 0.0, azMax = 0.0, elMin = 0.0, elMax = 0.0;

  // Pinhole camera model (depth/RGB cameras): when true, az/el min/max
  // are the half horizontal/vertical FoV and directions are recovered
  // with the pinhole model (uniform in tan(angle)) instead of linearly
  // in angle (gpu_lidar convention). Frame convention: +X forward,
  // +Y left, +Z up; image column increases to the right (-Y), row
  // increases downward (-Z).
  // Also required by kImage streams: every pixel keeps its place in the
  // organized image, so the ray direction always comes from the pinhole
  // model. Depth images (R_FLOAT32) store the distance along the optical
  // axis (+X), NOT the radial range: radial = value * |dir| with
  // dir = (1, -(col-cx)/fx, -(row-cy)/fy) unnormalized (verified against
  // /zed2/depth/image/points: depth/x = 1.0000 at all pixels).
  bool pinhole = false;

  // Rate limiting for expensive streams (kImage): process at most this
  // many frames per second of INPUT MESSAGE STAMPS (0 = every frame).
  // The decision uses the message header stamp, not the wall clock, so
  // the processing rate stays bounded even when the subscription queue
  // is backlogged. Skipped frames publish nothing (drop): RViz and the
  // ROS bridge keep displaying the last fogged frame, and the queue
  // drains instead of growing without bound.
  double rateHz = 0.0;
  double lastProcStamp = 0.0;
  bool hasLastProc = false;
};

// Model-attached system plugin (lives inside the Fog Generator model, so it
// loads automatically in every world that includes it). Applies the FogModel
// to lidar streams and republishes them on /fogged/* topics.
//
// The fog volume and density DERIVE from the particle emitter in the same
// model (rate, size, particle_size, lifetime), read from the SDF at startup
// and updated live from the emitter command topic - so the fog_intensity /
// fog_size launch presets retune the lidar effect automatically, and the
// effect volume matches the visual emission volume.
//
// SDF configuration (inside the <plugin> block of the fog generator model):
//   <sigma_scale>1.0</sigma_scale>        multiplier on the derived density
//   <core_fraction>0.35</core_fraction>   full-density core fraction (soft edges)
//   <backscatter_intensity>-1</...>       fog return intensity (-1 = keep original)
//   <min_transmission>0.03</...>         drop surface returns below this
//   <box_offset>0 0 0</box_offset>        box center offset, model frame
//   <turbulence>0.7</turbulence>          patchy density (0 = uniform)
//   <noise_scale>2.5</noise_scale>        billow feature size [m]
//   <wind>0.6 0.25 0</wind>               wind advecting the pattern, m/s
//   <link_name>fog_link</link_name>       emitter link (cmd topic)
//   <emitter_name>emitter</emitter_name>
//   <stream>
//     <type>scan|cloud|image</type>
//     <sensor>livox_hap</sensor>          gz entity name of the sensor
//     <input>/livox_hap</input>
//     <output>/fogged/livox_hap</output>
//     <rate>5</rate>                       optional max processing rate (Hz)
//   </stream>
// image streams process R_FLOAT32 depth images (gz depth camera): each
// pixel stays in place (organized output), fog scatter returns are
// written as close-range depth and extinguished beams as +inf (the
// native no-return encoding).
class FogLidarEffect : public gz::sim::System,
                       public gz::sim::ISystemConfigure,
                       public gz::sim::ISystemPostUpdate
{
  public: void Configure(
      const gz::sim::Entity &_entity,
      const std::shared_ptr<const sdf::Element> &_sdf,
      gz::sim::EntityComponentManager &_ecm,
      gz::sim::EventManager &_eventMgr) override;

  public: void PostUpdate(
      const gz::sim::UpdateInfo &_info,
      const gz::sim::EntityComponentManager &_ecm) override;

  private: void OnScan(const gz::msgs::LaserScan &_msg,
                       StreamConfig &_cfg);
  private: void OnCloud(const gz::msgs::PointCloudPacked &_msg,
                        StreamConfig &_cfg);
  private: void OnImage(const gz::msgs::Image &_msg,
                        StreamConfig &_cfg);
  private: void OnEmitterCmd(const gz::msgs::ParticleEmitter &_msg);
  // Recomputes the derived fog volume (half extents, peak density) from
  // the emitter parameters. Call with the mutex held (or from Configure).
  private: void UpdateDerivedParams();

  private: gz::sim::Entity modelEntity = gz::sim::kNullEntity;
  private: gz::transport::Node node;
  private: FogModel fog;
  private: gz::math::Vector3d boxOffset = gz::math::Vector3d::Zero;
  private: bool emitting = false;

  // Plugin calibration parameters.
  private: double sigmaScale = 1.0;
  private: double coreFraction = 0.75;
  private: double volumeScale = 1.0;
  private: double backscatterIntensity = -1.0;
  private: double minTransmission = 0.03;

  // Turbulence: patchy, wind-advected density (breaks the uniform
  // "wall" of returns at the volume face into billows and gaps that
  // drift and change shape over time).
  private: double turbulence = 0.7;       // 0 = legacy uniform density
  private: double noiseScale = 2.5;       // billow feature size [m]
  private: gz::math::Vector3d windWorld{0.6, 0.25, 0.0};  // world m/s

  // Emitter parameters (initial values from the model SDF, updated live
  // from the emitter command topic).
  private: double emitterRate = 150.0;
  private: gz::math::Vector3d emitterSize{10.0, 6.0, 20.0};
  private: gz::math::Vector3d emitterParticleSize{2.5, 2.5, 2.5};
  private: double emitterLifetime = 3.0;

  // Derived fog volume parameters (recomputed by UpdateDerivedParams).
  private: gz::math::Vector3d derivedHalfSize{5.0, 10.0, 3.0};
  private: double derivedSigmaMax = 6.0;

  // Max threads used to process one cloud (1 = single-threaded).
  private: unsigned int maxThreads = 4;

  // Seed counter for the per-call/per-worker RNGs. The RNGs are
  // constructed LOCALLY inside each thread on purpose: a function-local
  // 'static thread_local std::mt19937' has a dynamic initializer that
  // does NOT run for threads created after this plugin is dlopened
  // (observed: the engine then outputs 0 forever, which made every
  // scattering ray return at exactly the volume entry point - a
  // rectangular "wall" of returns, and all-zero ranges when the sensor
  // is inside the volume). Local construction always runs.
  private: std::atomic<unsigned int> seedCounter{0};

  private: std::vector<StreamConfig> streams;
  private: std::map<std::string, gz::sim::Entity> sensorEntities;
  private: std::map<std::string, gz::math::Pose3d> sensorPoses;

  // Guards fog state, poses, emitting flag and emitter parameters
  // against the transport callback threads. Callback processing itself
  // is lock-free (state is snapshotted under this mutex, then processed
  // with a local FogModel copy and a thread_local RNG).
  private: std::mutex mutex;
};

}  // namespace fog_effect

#endif  // FOG_EFFECT__FOG_LIDAR_EFFECT_HH_
