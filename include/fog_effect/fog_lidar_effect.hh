#ifndef FOG_EFFECT__FOG_LIDAR_EFFECT_HH_
#define FOG_EFFECT__FOG_LIDAR_EFFECT_HH_

#include <gz/msgs/image.pb.h>
#include <gz/msgs/laserscan.pb.h>
#include <gz/msgs/light.pb.h>
#include <gz/msgs/particle_emitter.pb.h>
#include <gz/msgs/pointcloud_packed.pb.h>
#include <gz/msgs/vector3d.pb.h>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/System.hh>
#include <gz/transport/Node.hh>

#include <map>
#include <atomic>
#include <condition_variable>
#include <memory>
#include <thread>
#include <chrono>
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
  // Skipped frames publish nothing (drop): RViz and the ROS bridge keep
  // displaying the last fogged frame.
  double rateHz = 0.0;
  double lastProcStamp = 0.0;
  bool hasLastProc = false;

  // Worker-thread dispatch. gz transport invokes ALL subscription
  // callbacks of the process serially on a single reception thread
  // (NodeShared is a singleton), so the subscription callbacks only
  // enqueue the newest message here and return immediately; the worker
  // thread below does the expensive processing and publishing off the
  // reception thread. Latest-wins: a message that arrives while the
  // worker is busy replaces the pending one, so stale frames are
  // dropped instead of backlogging without bound (processing inline on
  // the reception thread caused multi-second, ever-growing lag on every
  // /fogged/* topic once the per-frame cost exceeded the input rate,
  // e.g. with a long diluted plume in strong wind).
  std::mutex mtx;
  std::condition_variable cv;
  bool stopWorker = false;
  bool hasPending = false;
  std::thread worker;
  std::shared_ptr<const gz::msgs::LaserScan> pendingScan;
  std::shared_ptr<const gz::msgs::PointCloudPacked> pendingCloud;
  std::shared_ptr<const gz::msgs::Image> pendingImage;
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
//   <wind_topic>/model/fog_generator/wind</wind_topic>
//                                         gz.msgs.Vector3d wind commands
//   <wind_buoyancy>0 0 0.4</wind_buoyancy> rise added to commanded wind
//   <fire_intensity>3.0</fire_intensity>  fire light base intensity
//   <fire_flicker>0.35</fire_flicker>     fire light flicker amplitude
//   <link_name>fog_link</link_name>       emitter link (cmd topic)
//   <emitter_name>emitter</emitter_name>
//
// Wind steering: the fog link is permanently steered so the emitter's
// +X (the particle emission direction) points along the plume (user
// wind + buoyancy, with a slow turbulent meander), the emission speed
// follows the wind speed via the emitter cmd topic, and the lidar
// density volume extends from the fire source downwind, expanding and
// diluting, so the pointcloud smoke follows the visual plume. Calm
// (zero user wind) gives a rising column from the fire. The fire source
// (fire_link/fire_emitter/fire_light in the same model) mirrors the fog
// emitter on/off state and flickers its point light via
// /world/<world>/light_config while the fog is on.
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
                       public gz::sim::ISystemPreUpdate,
                       public gz::sim::ISystemPostUpdate
{
  public: ~FogLidarEffect() override;

  public: void Configure(
      const gz::sim::Entity &_entity,
      const std::shared_ptr<const sdf::Element> &_sdf,
      gz::sim::EntityComponentManager &_ecm,
      gz::sim::EventManager &_eventMgr) override;

  // Applies the wind steering rotation to the fog link pose (mutable
  // ECM access is only available here, not in PostUpdate).
  public: void PreUpdate(
      const gz::sim::UpdateInfo &_info,
      gz::sim::EntityComponentManager &_ecm) override;

  public: void PostUpdate(
      const gz::sim::UpdateInfo &_info,
      const gz::sim::EntityComponentManager &_ecm) override;

  // Subscription callbacks: enqueue only (see StreamConfig::mtx).
  private: void OnScan(const gz::msgs::LaserScan &_msg,
                       StreamConfig &_cfg);
  private: void OnCloud(const gz::msgs::PointCloudPacked &_msg,
                        StreamConfig &_cfg);
  private: void OnImage(const gz::msgs::Image &_msg,
                        StreamConfig &_cfg);
  // Worker threads: dequeue the newest message and process it.
  private: void ScanWorker(StreamConfig &_cfg);
  private: void CloudWorker(StreamConfig &_cfg);
  private: void ImageWorker(StreamConfig &_cfg);
  // Actual fog processing + publish, runs on the worker threads.
  private: void ProcessScan(const gz::msgs::LaserScan &_msg,
                            StreamConfig &_cfg);
  private: void ProcessCloud(const gz::msgs::PointCloudPacked &_msg,
                             StreamConfig &_cfg);
  private: void ProcessImage(const gz::msgs::Image &_msg,
                             StreamConfig &_cfg);
  private: void OnEmitterCmd(const gz::msgs::ParticleEmitter &_msg);
  private: void OnWindCmd(const gz::msgs::Vector3d &_msg);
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

  private: std::vector<std::unique_ptr<StreamConfig>> streams;
  private: std::map<std::string, gz::sim::Entity> sensorEntities;
  private: std::map<std::string, gz::math::Pose3d> sensorPoses;

  // --- Plume steering (always active) ---
  // The fog link is permanently steered so the emitter's +X (particle
  // emission direction) points along the plume = wind + buoyancy, with a
  // slow turbulent meander (sum-of-sines wobble) so the plume waves and
  // fans out non-uniformly. The wind defaults to a gentle ambient breeze
  // (ambient_wind) so the smoke always drifts sideways; wind topic
  // commands replace it (zero vector = pure buoyancy column). The density
  // volume follows: a cone from the fire extending downwind by
  // speed*lifetime, expanding laterally (plume_spread) and diluting
  // along the axis (axial_dilution, applied in FogModel::SigmaAt).
  private: gz::math::Vector3d userWindWorld{1.5, 0.3, 0.0};  // default = ambient breeze
  private: gz::math::Vector3d ambientWind{1.5, 0.3, 0.0};
  private: bool windDirty = false;       // steering needs re-applying
  private: bool windCmdDirty = false;    // velocity cmd needs publishing
  private: gz::math::Vector3d windBuoyancy{0.0, 0.0, 1.2};
  private: double plumeSpread = 0.25;     // lateral expansion per meter downwind
  private: double meanderYaw = 0.25;      // turbulent wobble amplitude [rad]
  private: double meanderPitch = 0.10;
  private: double meanderPeriod = 0.25;   // steering update period [s]
  private: double axialDilution = 0.7;    // downwind density thinning
  private: std::string fogLinkName{"fog_link"};
  private: gz::sim::Entity fogLinkEntity = gz::sim::kNullEntity;
  private: bool initialStateRead = false;
  private: gz::math::Pose3d fogLinkAuthoredPose{gz::math::Pose3d::Zero};
  private: double emitterMinVelocity = 1.0;  // authored calm defaults
  private: double emitterMaxVelocity = 1.4;
  private: double emitterScaleRate = 0.0;    // puff growth per second
  private: gz::transport::Node::Publisher emitterCmdPub;
  private: double lastSteerTime = -1.0;
  private: double lastSteerPublishTime = -1.0;

  // --- Fire source (fire_link / fire_emitter / fire_light) ---
  // The fire emitter mirrors the fog emitter on/off state; the fire
  // light flickers via /world/<world>/light_config while the fog is on.
  private: gz::sim::Entity fireEmitterEntity = gz::sim::kNullEntity;
  private: gz::sim::Entity fireLightEntity = gz::sim::kNullEntity;
  private: gz::transport::Node::Publisher fireCmdPub;
  private: gz::transport::Node::Publisher lightCmdPub;
  private: std::string fireEmitterName{"fire_emitter"};
  private: std::string fireLightName{"fire_light"};
  private: double fireIntensity = 3.0;
  private: double fireFlicker = 0.35;
  private: bool fireDirty = true;
  private: bool lastFireEmitting = false;
  private: double lastFirePublishTime = -1.0;
  private: std::string worldName;
  private: bool entitiesResolved = false;
  private: std::string fogEmitterName{"emitter"};

  // Guards fog state, poses, emitting flag and emitter parameters
  // against the transport callback threads. Callback processing itself
  // is lock-free (state is snapshotted under this mutex, then processed
  // with a local FogModel copy and a thread_local RNG).
  private: std::mutex mutex;
};

}  // namespace fog_effect

#endif  // FOG_EFFECT__FOG_LIDAR_EFFECT_HH_
