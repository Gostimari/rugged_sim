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
#include <rclcpp/rclcpp.hpp>

#include <array>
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
// unchanged (pass-through). Output publishers remain advertised while the
// model exists; opted-in demand-driven streams publish only with consumers.
struct StreamConfig
{
  enum class Type { kScan, kCloud, kImage };
  Type type = Type::kCloud;
  std::string input;
  std::string output;
  std::string sensorName;  // gz entity name of the sensor, for its world pose
  gz::transport::Node::Publisher pub;

  // Optional demand-driven input. With demandRosTopic set, the raw
  // subscription exists only while that ROS topic has consumers. This lets
  // Gazebo idle an unused rendering sensor without relying on Gazebo's
  // one-shot lazy-discovery route. With no ROS topic, output publisher
  // connections are used instead. The subscription handle is managed by the
  // simulation thread; inputActive and pending messages are guarded by mtx.
  // Streams without this opt-in retain permanent subscriptions.
  bool demandDriven = false;
  std::string demandRosTopic;
  gz::transport::Node::Subscriber subscriber;
  bool inputActive = false;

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

  // Optional non-uniform ring pattern CSV resampler (e.g., Hesai QT128
  // 128-ring 86,400-ray dual-return layout from real bag).
  struct PatternRing
  {
    uint16_t ring = 0;
    double elRad = 0.0;
    uint32_t azSamples = 450;
  };
  struct PatternRay
  {
    uint16_t ring = 0;
    uint32_t srcRow = 0;
    uint32_t srcCol = 0;
    uint32_t srcCol1 = 0;
    float colFrac = 0.0f;
    float ux = 0.0f, uy = 0.0f, uz = 0.0f;
    double dtOffset = 0.0;
  };
  std::string scanPatternCsv;
  std::vector<PatternRing> patternRings;
  std::vector<PatternRay> patternRays;
  uint32_t patternSrcWidth = 0;
  uint32_t patternSrcHeight = 0;
  bool dualReturn = false;
  double secondReturnTauScale = 2.2;
  bool realisticIntensity = false;
  double rangeQuantization = 0.0;
  double minRange = 0.13;
  double scanPeriod = 0.1;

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

// One visual segment of the bent-over plume. Stock gz particles travel in
// straight lines, so several short, overlapping emitters approximate the
// curved analytical trajectory instead of one emitter shooting through it.
struct EmitterStage
{
  std::string linkName;
  std::string emitterName;
  gz::sim::Entity linkEntity = gz::sim::kNullEntity;
  gz::sim::Entity emitterEntity = gz::sim::kNullEntity;
  gz::math::Pose3d authoredPose{gz::math::Pose3d::Zero};
  gz::transport::Node::Publisher cmdPub;
  std::string cmdTopic;

  // Age interval as a fraction of the total analytical plume lifetime.
  double ageBegin = 0.0;
  double ageEnd = 1.0;
  double rateScale = 1.0;
  double particleSizeScale = 1.0;
  double scaleRateScale = 1.0;
  double lifetimeScale = 1.0;

  // Authored values are retained so primary-emitter presets can be mirrored
  // proportionally to every secondary stage without a second control API.
  double authoredRate = 0.0;
  double authoredLifetime = 1.0;
  double authoredScaleRate = 0.0;
  gz::math::Vector3d authoredSize{1.0, 1.0, 1.0};
  gz::math::Vector3d authoredParticleSize{1.0, 1.0, 1.0};

  bool emitting = false;
  bool lastEmitting = false;
  bool paramsDirty = true;  // initial full configuration
  unsigned int dirtyFields = 0;  // bitmask of changed primary preset fields
  bool hasLastSpeed = false;
  double lastSpeed = 0.0;
  bool hasLastPose = false;
  gz::math::Vector3d lastDirection{gz::math::Vector3d::UnitX};
  gz::math::Vector3d lastPosition{gz::math::Vector3d::Zero};
};

// Model-attached system plugin (lives inside the Fog Generator model, so it
// loads automatically in every world that includes it). Applies the FogModel
// to lidar streams and republishes them on /fogged/* topics.
//
// The fog volume and density derive from the primary particle emitter
// (rate, size, particle_size, lifetime), read from the SDF at startup and
// updated live from its command topic. fog_intensity / fog_size therefore
// retune both the visual stages and the analytical effect. Six short visual
// emitters approximate the shared curved trajectory because native Ogre
// particles travel in straight lines; the sensor volume uses the same 3-D
// sampler and local tangent-frame cross-sections.
//
// SDF configuration (inside the <plugin> block of the fog generator model):
//   <sigma_scale>0.35</sigma_scale>       multiplier on the derived density
//   <core_fraction>0.45</core_fraction>   full-density core fraction (soft edges)
//   <backscatter_intensity>-1</...>       fog return intensity (-1 = keep original)
//   <min_transmission>0.03</...>         drop surface returns below this
//   <box_offset>0 0 0</box_offset>        source offset, model frame
//   <turbulence>0.8</turbulence>          patchy density (0 = uniform)
//   <noise_scale>3.0</noise_scale>        billow feature size [m]
//   <wind>0.0 0.6 0</wind>                wind advecting the pattern, m/s
//   <wind_topic>/model/fog_generator/wind</wind_topic>
//                                         gz.msgs.Vector3d wind commands
//   <ambient_wind>0.0 2.5 0</ambient_wind> default +Y breeze
//   <buoyancy_speed>1.0</buoyancy_speed>  initial buoyant rise, m/s
//   <plume_lifetime>10.5</plume_lifetime> total analytical age window, s
//   <fire_intensity>4.5</fire_intensity>  fire light base intensity
//   <fire_flicker>0.35</fire_flicker>     fire light flicker amplitude
//   <link_name>fog_link</link_name>       primary emitter link (cmd topic)
//   <emitter_name>emitter</emitter_name>
//
// PreUpdate positions every visual stage at EvalPlumeOffset(ageBegin), aims
// its +X axis along the chord to ageEnd, and mirrors primary presets to the
// secondary command publishers. PostUpdate builds the analytical plume from
// the same offset/radius functions. Calm wind gives a rising column; the
// signed centerline meander is smoothly suppressed at zero horizontal wind.
// The fire source (fire_link/fire_emitter/fire_light) mirrors the primary
// on/off state and flickers via /world/<world>/light_config while fog is on.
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

  // Updates all visual-stage poses and command publishers (mutable ECM
  // access is only available here, not in PostUpdate).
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
  // Follow ROS/output demand for opted-in streams, creating or destroying
  // only their raw input subscription. Called before the fog mutex in
  // PreUpdate.
  private: void UpdateStreamSubscriptions();
  // Initialize only the graph-query node used by ROS-demand streams. The
  // process-wide rclcpp context is shared with the Livox plugin and is not
  // shut down here.
  private: void InitializeRosDemandNode(gz::sim::Entity _entity);
  private: void OnEmitterCmd(const gz::msgs::ParticleEmitter &_msg);
  private: void OnWindCmd(const gz::msgs::Vector3d &_msg);
  // Recomputes the derived fog volume (half extents, peak density) from
  // the emitter parameters. Call with the mutex held (or from Configure).
  private: void UpdateDerivedParams();

  // Analytical bent-over plume trajectory helpers (shared by PreUpdate
  // emitter steering and PostUpdate lidar volume generation).
  private: gz::math::Vector3d EvalGustWind(double _simT) const;
  private: gz::math::Vector3d EvalCrossAxis(
      const gz::math::Vector3d &_wind) const;
  private: gz::math::Vector3d EvalPlumeVel(
      double _age, const gz::math::Vector3d &_wind, double _buoyMod) const;
  private: gz::math::Vector3d EvalPlumePos(
      double _age, const gz::math::Vector3d &_wind, double _buoyMod) const;
  // Shared visual/lidar sampler. The offset includes the same gust,
  // buoyancy modulation and 3-D meander for every consumer.
  private: gz::math::Vector3d EvalPlumeOffset(double _age, double _simT) const;
  private: gz::math::Vector3d EvalPlumeVelocity(double _age, double _simT) const;
  private: double EvalPlumeArcLength(double _age, double _simT) const;
  // Returns (axial, cross-wind, vertical) radii for the shared sampler.
  private: gz::math::Vector3d EvalPlumeRadii(
      double _age, double _arcLen) const;
  private: double EvalLateralWave(double _age, double _simT) const;
  private: double EvalVerticalWave(double _age, double _simT) const;
  private: double EvalAxialWave(double _age, double _simT) const;
  private: double EvalBuoyancyMod(double _simT) const;
  private: double EffectivePlumeLifetime() const;
  private: void UpdateStageCommands(double _simT, double _plumeLifetime);
  private: void MirrorPrimaryParams(unsigned int _fields);

  private: gz::sim::Entity modelEntity = gz::sim::kNullEntity;
  private: gz::transport::Node node;
  private: FogModel fog;
  private: gz::math::Vector3d boxOffset = gz::math::Vector3d::Zero;
  private: bool emitting = false;
  private: bool emittingCmdReceived = false;
  private: bool emitterParamsCmdReceived = false;

  // Plugin calibration parameters.
  private: double sigmaScale = 0.35;
  private: double coreFraction = 0.45;
  private: double volumeScale = 1.0;
  private: double backscatterIntensity = -1.0;
  private: double minTransmission = 0.03;

  // Turbulence: patchy, wind-advected density (breaks the uniform
  // "wall" of returns at the volume face into billows and gaps that
  // drift and change shape over time).
  private: double turbulence = 0.8;       // 0 = legacy uniform density
  private: double noiseScale = 3.0;       // billow feature size [m]
  private: bool coherentSmoke = false;
  private: double coherentTauThreshold = 0.22;
  private: gz::math::Vector3d windWorld{0.0, 0.6, 0.0};  // world m/s

  // Emitter parameters (initial values from the model SDF, updated live
  // from the emitter command topic).
  private: double emitterRate = 240.0;
  private: gz::math::Vector3d emitterSize{1.2, 1.2, 0.6};
  private: gz::math::Vector3d emitterParticleSize{0.65, 0.65, 0.65};
  private: double emitterLifetime = 1.2;

  // Derived fog volume parameters (recomputed by UpdateDerivedParams).
  private: gz::math::Vector3d derivedHalfSize{0.3, 0.6, 0.6};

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
  private: bool hasDemandDrivenStreams = false;
  private: bool hasRosDemandStreams = false;
  private: rclcpp::Node::SharedPtr rosDemandNode;
  private: std::chrono::steady_clock::time_point nextSubscriptionCheck{};
  private: std::map<std::string, gz::sim::Entity> sensorEntities;
  private: std::map<std::string, gz::math::Pose3d> sensorPoses;

  // --- Shared bent-over plume physics and visual stages (always active) ---
  // The mean wind remains world-frame and defaults to +Y. Buoyancy is strong
  // at the fire and decays as the plume entrains wind, producing a rising
  // column that bends over instead of a horizontal sheet at sensor height.
  private: gz::math::Vector3d userWindWorld{0.0, 2.5, 0.0};
  private: gz::math::Vector3d ambientWind{0.0, 2.5, 0.0};
  private: gz::math::Vector3d effectiveWindWorld{0.0, 2.5, 0.0};
  private: bool windDirty = false;
  private: bool windCmdDirty = false;
  private: double windSlewTau = 1.5;
  private: gz::math::Vector3d windBuoyancy{0.0, 0.0, 1.0};  // legacy fallback
  private: double buoyancySpeed = 1.0;
  private: double buoyancyResidual = 0.08;
  private: double buoyancyTau = 1.8;
  private: double windCouplingTau = 2.0;
  private: double initialWindFrac = 0.10;
  private: double plumeLifetime = 10.5;   // total physical plume age [s]
  private: double authoredEmitterLifetime = 1.2;  // primary segment SDF lifetime
  private: double plumeSpread = 0.14;
  private: double verticalSpreadRatio = 0.45;
  private: double turbulentDiffusion = 0.22;
  private: double axialDiffusion = 0.12;  // axial puff/cloud spread [m/s^0.75]
  private: double meanderAmplitude = 0.18;
  private: double meanderPeriod = 0.20;
  private: double axialDilution = 0.7;
  private: std::string fogLinkName{"fog_link"};
  private: gz::sim::Entity fogLinkEntity = gz::sim::kNullEntity;
  private: bool initialStateRead = false;
  private: gz::math::Pose3d fogLinkAuthoredPose{gz::math::Pose3d::Zero};
  private: double emitterMinVelocity = 0.9;
  private: double emitterMaxVelocity = 1.25;
  private: double emitterScaleRate = 0.12;
  private: gz::transport::Node::Publisher emitterCmdPub;
  private: std::vector<std::unique_ptr<EmitterStage>> stages;
  private: double lastSteerTime = -1.0;
  private: gz::math::Pose3d lastSteerModelPose{gz::math::Pose3d::Zero};
  private: bool hasLastSteerModelPose = false;
  private: bool poseResyncNeeded = false;
  private: bool hasPostSimT = false;
  private: double prevPostSimT = 0.0;
  private: double lastVolumeUpdateSimT = -1.0;
  private: bool hasLastVolume = false;
  private: bool lastPlumeActive = false;
  private: bool volumeDirty = true;
  private: gz::math::Pose3d lastVolumeModelPose{gz::math::Pose3d::Zero};
  private: double lastStageCommandTime = -1.0;
  // Transient plume growth/dissipation age window [activeMinAge, activeMaxAge].
  // When emitting turns on, activeMaxAge grows smoothly downwind from 0;
  // when emitting turns off, activeMinAge advances downwind so the plume
  // detaches and drifts away instead of popping out in one frame.
  private: double activeMinAge = 0.0;
  private: double activeMaxAge = 0.0;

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
  private: bool fireDirty = false;
  private: bool lastFireEmitting = false;
  private: double lastFirePublishTime = -1.0;
  private: double lastFireEmitKeepaliveTime = -1.0;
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
