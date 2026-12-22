#ifndef FOG_EFFECT__FOG_LIDAR_EFFECT_HH_
#define FOG_EFFECT__FOG_LIDAR_EFFECT_HH_

#include <gz/msgs/laserscan.pb.h>
#include <gz/msgs/particle_emitter.pb.h>
#include <gz/msgs/pointcloud_packed.pb.h>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/System.hh>
#include <gz/transport/Node.hh>

#include <map>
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
  enum class Type { kScan, kCloud };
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
  bool pinhole = false;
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
//   <link_name>fog_link</link_name>       emitter link (cmd topic)
//   <emitter_name>emitter</emitter_name>
//   <stream>
//     <type>scan|cloud</type>
//     <sensor>livox_hap</sensor>          gz entity name of the sensor
//     <input>/livox_hap</input>
//     <output>/fogged/livox_hap</output>
//   </stream>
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
