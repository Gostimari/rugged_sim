#include "fog_effect/fog_lidar_effect.hh"

#include <gz/common/Filesystem.hh>
#include <gz/math/Matrix3.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/components/ParticleEmitter.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/sim/components/SourceFilePath.hh>
#include <gz/sim/Util.hh>
#include <gz/plugin/Register.hh>

#include <algorithm>
#include <cmath>
#include <chrono>
#include <cstring>
#include <limits>
#include <thread>

namespace fog_effect
{

namespace
{
// Minimal rotation that maps +X onto the given direction (used to align
// the fog link's emission axis with the wind). Handles the parallel and
// antiparallel degenerate cases.
gz::math::Quaterniond RotationFromXTo(const gz::math::Vector3d &_dir)
{
  const gz::math::Vector3d v = _dir.Normalized();
  const double dot = std::max(-1.0, std::min(1.0, v.X()));
  if (dot >= 1.0 - 1e-12)
    return gz::math::Quaterniond::Identity;
  if (dot <= -1.0 + 1e-12)
    // antiparallel: 180 deg about Z (any axis perpendicular to X works)
    return gz::math::Quaterniond(0.0, 0.0, GZ_PI);
  gz::math::Vector3d axis = gz::math::Vector3d::UnitX.Cross(v);
  axis.Normalize();
  return gz::math::Quaterniond(axis, std::acos(dot));
}
}  // namespace

//////////////////////////////////////////////////
void FogLidarEffect::Configure(
    const gz::sim::Entity &_entity,
    const std::shared_ptr<const sdf::Element> &_sdf,
    gz::sim::EntityComponentManager &_ecm,
    gz::sim::EventManager &)
{
  this->modelEntity = _entity;

  auto modelName = _ecm.Component<gz::sim::components::Name>(_entity);
  const std::string model =
      modelName ? modelName->Data() : std::string("fog_generator");

  // Plugin calibration parameters. The fog volume and density themselves
  // derive from the particle emitter (see UpdateDerivedParams), so the
  // fog_intensity / fog_size launch presets retune the lidar effect.
  this->sigmaScale =
      _sdf->Get<double>("sigma_scale", this->sigmaScale).first;
  this->coreFraction =
      _sdf->Get<double>("core_fraction", this->coreFraction).first;
  this->volumeScale =
      _sdf->Get<double>("volume_scale", this->volumeScale).first;
  this->maxThreads = static_cast<unsigned int>(std::max(1,
      _sdf->Get<int>("threads", static_cast<int>(this->maxThreads)).first));
  this->backscatterIntensity =
      _sdf->Get<double>("backscatter_intensity", this->backscatterIntensity).first;
  this->minTransmission =
      _sdf->Get<double>("min_transmission", this->minTransmission).first;
  this->boxOffset =
      _sdf->Get<gz::math::Vector3d>("box_offset", this->boxOffset).first;
  this->turbulence =
      _sdf->Get<double>("turbulence", this->turbulence).first;
  this->noiseScale =
      _sdf->Get<double>("noise_scale", this->noiseScale).first;
  this->windWorld =
      _sdf->Get<gz::math::Vector3d>("wind", this->windWorld).first;

  const std::string linkName =
      _sdf->Get<std::string>("link_name", "fog_link").first;
  const std::string emitterName =
      _sdf->Get<std::string>("emitter_name", "emitter").first;
  this->fogLinkName = linkName;
  this->fogEmitterName = emitterName;
  const std::string cmdTopic = _sdf->Get<std::string>("cmd_topic",
      "/model/" + model + "/link/" + linkName + "/particle_emitter/" +
      emitterName + "/cmd").first;

  // Streams. The Configure signature receives a const SDF element, but
  // element iteration is non-const in sdformat, hence the const_cast.
  auto *sdf = const_cast<sdf::Element *>(_sdf.get());
  if (sdf->HasElement("stream"))
  {
    auto elem = sdf->FindElement("stream");
    while (elem)
    {
      auto cfg = std::make_unique<StreamConfig>();
      StreamConfig *cfgPtr = cfg.get();
      const std::string type = elem->Get<std::string>("type", "cloud").first;
      cfgPtr->type = (type == "scan") ? StreamConfig::Type::kScan
               : (type == "image") ? StreamConfig::Type::kImage
                                   : StreamConfig::Type::kCloud;
      cfgPtr->sensorName = elem->Get<std::string>("sensor", "").first;
      cfgPtr->input = elem->Get<std::string>("input", "").first;
      cfgPtr->output = elem->Get<std::string>("output", "").first;
      cfgPtr->rateHz = elem->Get<double>("rate", 0.0).first;
      if (elem->HasElement("az_min") && elem->HasElement("az_max") &&
          elem->HasElement("el_min") && elem->HasElement("el_max"))
      {
        cfgPtr->hasFov = true;
        cfgPtr->azMin = elem->Get<double>("az_min", 0.0).first;
        cfgPtr->azMax = elem->Get<double>("az_max", 0.0).first;
        cfgPtr->elMin = elem->Get<double>("el_min", 0.0).first;
        cfgPtr->elMax = elem->Get<double>("el_max", 0.0).first;
      }
      cfgPtr->pinhole = elem->Get<bool>("pinhole", false).first;
      if (cfgPtr->input.empty() || cfgPtr->output.empty())
      {
        gzerr << "[FogLidarEffect] stream missing <input> or <output>, "
              << "skipping.\n";
        elem = elem->GetNextElement("stream");
        continue;
      }
      // The callback captures the StreamConfig by POINTER (the object
      // is owned by this->streams and never moves), so the callback,
      // the worker thread and the pose loop below all share one
      // StreamConfig instance.
      if (cfgPtr->type == StreamConfig::Type::kScan)
      {
        cfgPtr->pub = this->node.Advertise<gz::msgs::LaserScan>(cfgPtr->output);
        std::function<void(const gz::msgs::LaserScan &)> cb =
            [this, cfgPtr](const gz::msgs::LaserScan &_msg)
            { this->OnScan(_msg, *cfgPtr); };
        this->node.Subscribe(cfgPtr->input, cb);
        cfgPtr->worker = std::thread(&FogLidarEffect::ScanWorker,
                                     this, std::ref(*cfgPtr));
      }
      else if (cfgPtr->type == StreamConfig::Type::kImage)
      {
        cfgPtr->pub = this->node.Advertise<gz::msgs::Image>(cfgPtr->output);
        std::function<void(const gz::msgs::Image &)> cb =
            [this, cfgPtr](const gz::msgs::Image &_msg)
            { this->OnImage(_msg, *cfgPtr); };
        this->node.Subscribe(cfgPtr->input, cb);
        cfgPtr->worker = std::thread(&FogLidarEffect::ImageWorker,
                                     this, std::ref(*cfgPtr));
      }
      else
      {
        cfgPtr->pub = this->node.Advertise<gz::msgs::PointCloudPacked>(cfgPtr->output);
        std::function<void(const gz::msgs::PointCloudPacked &)> cb =
            [this, cfgPtr](const gz::msgs::PointCloudPacked &_msg)
            { this->OnCloud(_msg, *cfgPtr); };
        this->node.Subscribe(cfgPtr->input, cb);
        cfgPtr->worker = std::thread(&FogLidarEffect::CloudWorker,
                                     this, std::ref(*cfgPtr));
      }
      gzmsg << "[FogLidarEffect] stream " << cfgPtr->input << " -> "
            << cfgPtr->output << " (sensor '" << cfgPtr->sensorName << "')\n";
      this->streams.push_back(std::move(cfg));
      elem = elem->GetNextElement("stream");
    }
  }

  // Fog on/off state follows the emitter command topic.
  this->node.Subscribe(cmdTopic,
      &FogLidarEffect::OnEmitterCmd, this);

  // We also publish to the same cmd topic (wind speed steering); our own
  // commands only carry min/max_velocity, which OnEmitterCmd ignores, so
  // there is no feedback loop.
  this->emitterCmdPub =
      this->node.Advertise<gz::msgs::ParticleEmitter>(cmdTopic);

  // --- Plume steering ---
  this->ambientWind = _sdf->Get<gz::math::Vector3d>(
      "ambient_wind", this->ambientWind).first;
  // The commanded wind defaults to the ambient breeze (so the smoke
  // always drifts sideways); wind topic commands replace it.
  this->userWindWorld = this->ambientWind;
  this->windBuoyancy = _sdf->Get<gz::math::Vector3d>(
      "wind_buoyancy", this->windBuoyancy).first;
  this->plumeSpread = _sdf->Get<double>(
      "plume_spread", this->plumeSpread).first;
  this->meanderYaw = _sdf->Get<double>(
      "meander_yaw", this->meanderYaw).first;
  this->meanderPitch = _sdf->Get<double>(
      "meander_pitch", this->meanderPitch).first;
  this->meanderPeriod = std::max(0.05, _sdf->Get<double>(
      "meander_period", this->meanderPeriod).first);
  this->axialDilution = _sdf->Get<double>(
      "axial_dilution", this->axialDilution).first;
  const std::string windTopic = _sdf->Get<std::string>("wind_topic",
      "/model/" + model + "/wind").first;
  this->node.Subscribe(windTopic, &FogLidarEffect::OnWindCmd, this);

  // --- Fire source ---
  const std::string fireLinkName = _sdf->Get<std::string>(
      "fire_link_name", "fire_link").first;
  this->fireEmitterName = _sdf->Get<std::string>(
      "fire_emitter_name", this->fireEmitterName).first;
  this->fireLightName = _sdf->Get<std::string>(
      "fire_light_name", this->fireLightName).first;
  this->fireIntensity = _sdf->Get<double>(
      "fire_intensity", this->fireIntensity).first;
  this->fireFlicker = _sdf->Get<double>(
      "fire_flicker", this->fireFlicker).first;
  const std::string fireCmdTopic = "/model/" + model + "/link/" +
      fireLinkName + "/particle_emitter/" + this->fireEmitterName + "/cmd";
  this->fireCmdPub =
      this->node.Advertise<gz::msgs::ParticleEmitter>(fireCmdTopic);

  // gz-sim 8.16 can pass a model-relative color_range_image through to
  // Ogre2 unchanged, which makes the renderer look for it relative to its
  // working directory instead of this model. Resolve it while the emitter
  // component is still mutable, before the initial render scene is created.
  const auto fireLink = _ecm.EntityByComponents(
      gz::sim::components::Name(fireLinkName),
      gz::sim::components::ParentEntity(this->modelEntity));
  const auto fireEmitter = fireLink == gz::sim::kNullEntity
      ? gz::sim::kNullEntity
      : _ecm.EntityByComponents(
          gz::sim::components::Name(this->fireEmitterName),
          gz::sim::components::ParentEntity(fireLink));
  auto fireEmitterComp = fireEmitter == gz::sim::kNullEntity
      ? nullptr
      : _ecm.Component<gz::sim::components::ParticleEmitter>(fireEmitter);
  if (fireEmitterComp)
  {
    auto &emitterMsg = fireEmitterComp->Data();
    const std::string image = emitterMsg.color_range_image().data();
    if (!image.empty() && gz::common::isRelativePath(image))
    {
      const auto sourceFile =
          _ecm.Component<gz::sim::components::SourceFilePath>(this->modelEntity);
      const std::string modelFile = sourceFile
          ? sourceFile->Data() : _sdf->FilePath();
      const std::string fullPath = gz::common::joinPaths(
          gz::common::parentPath(modelFile), image);
      if (gz::common::isFile(fullPath))
      {
        emitterMsg.mutable_color_range_image()->set_data(fullPath);
        _ecm.SetChanged(fireEmitter,
            gz::sim::components::ParticleEmitter::typeId,
            gz::sim::ComponentState::OneTimeChange);
        gzmsg << "[FogLidarEffect] resolved fire color texture [" << image
              << "] to [" << fullPath << "]\n";
      }
      else
      {
        gzerr << "[FogLidarEffect] fire color texture [" << fullPath
              << "] does not exist or is not a file\n";
      }
    }
  }

  // The light cmd topic needs the world name, resolved in PostUpdate.

  gzmsg << "[FogLidarEffect] wind topic [" << windTopic
        << "], fire cmd topic [" << fireCmdTopic << "]\n";

  // Initial emitter state is read from the ECM components on the first
  // PreUpdate (see ReadInitialState there) - navigating the SDF element
  // tree here proved fragile (the parent/attribute lookups silently
  // failed and left the hardcoded defaults in place).
  this->UpdateDerivedParams();
  gzmsg << "[FogLidarEffect] attached to model '" << model
        << "', cmd topic [" << cmdTopic << "]\n";
}

//////////////////////////////////////////////////
void FogLidarEffect::UpdateDerivedParams()
{
  // World extents from the emitter size, following ogre's AreaEmitter
  // genAreaAxes(): mXRange = (up x direction) * size.x/2,
  // mYRange = up * size.y/2, mZRange = direction * size.z/2.
  // gz sets direction = world +X and up = world +Z (ogre Y-up), so:
  //   size.x (width) -> world Y, size.y (height) -> world Z (vertical),
  //   size.z (depth) -> world X.
  const auto &s = this->emitterSize;
  this->derivedHalfSize =
      gz::math::Vector3d(s.Z() * 0.5, s.X() * 0.5, s.Y() * 0.5)
      * this->volumeScale;

  // Peak density from the emitter parameters: particle number density
  // (rate x lifetime / volume) times the particle cross-section (p^2).
  // Calibrated so the model defaults (rate 150, lifetime 3 s, particle
  // size 2.5 m, size 10x6x20) give sigmaMax = 6 1/m at the core, which
  // matches the real Hesai QT128 smoke-cannon bag. This makes the
  // fog_intensity / fog_size presets retune the lidar effect
  // automatically: more particles or smaller puffs -> denser fog.
  const double volume = std::max(1e-6, s.X() * s.Y() * s.Z());
  const double p = std::max({this->emitterParticleSize.X(),
                             this->emitterParticleSize.Y(),
                             this->emitterParticleSize.Z()});
  constexpr double kDensityCalibration = 2.56;
  this->derivedSigmaMax = kDensityCalibration * this->emitterRate *
      this->emitterLifetime * p * p / volume * this->sigmaScale;
}

//////////////////////////////////////////////////
void FogLidarEffect::OnWindCmd(const gz::msgs::Vector3d &_msg)
{
  std::lock_guard<std::mutex> lock(this->mutex);
  this->userWindWorld.Set(_msg.x(), _msg.y(), _msg.z());
  this->windDirty = true;
  this->windCmdDirty = true;
}

//////////////////////////////////////////////////
void FogLidarEffect::PreUpdate(
    const gz::sim::UpdateInfo &_info,
    gz::sim::EntityComponentManager &_ecm)
{
  std::lock_guard<std::mutex> lock(this->mutex);

  // One-time initial state read from the ECM components (robust; the
  // SDF element tree navigation proved fragile). Must run BEFORE any
  // steering write so the authored link pose is captured unchanged.
  if (!this->initialStateRead)
  {
    this->fogLinkEntity = _ecm.EntityByComponents(
        gz::sim::components::Name(this->fogLinkName),
        gz::sim::components::ParentEntity(this->modelEntity));
    if (this->fogLinkEntity == gz::sim::kNullEntity)
      return;  // retry next iteration
    const auto linkPoseComp =
        _ecm.Component<gz::sim::components::Pose>(this->fogLinkEntity);
    if (linkPoseComp)
      this->fogLinkAuthoredPose = linkPoseComp->Data();
    const auto emitterEntity = _ecm.EntityByComponents(
        gz::sim::components::Name(this->fogEmitterName),
        gz::sim::components::ParentEntity(this->fogLinkEntity));
    const auto emitterComp = emitterEntity == gz::sim::kNullEntity
        ? nullptr
        : _ecm.Component<gz::sim::components::ParticleEmitter>(emitterEntity);
    if (!emitterComp)
      return;  // retry next iteration
    const auto &pe = emitterComp->Data();
    this->emitting = pe.emitting().data();
    this->emitterRate = pe.rate().data();
    this->emitterSize = gz::math::Vector3d(
        pe.size().x(), pe.size().y(), pe.size().z());
    this->emitterParticleSize = gz::math::Vector3d(
        pe.particle_size().x(), pe.particle_size().y(), pe.particle_size().z());
    this->emitterLifetime = pe.lifetime().data();
    this->emitterMinVelocity = pe.min_velocity().data();
    this->emitterMaxVelocity = pe.max_velocity().data();
    this->emitterScaleRate = pe.scale_rate().data();
    this->initialStateRead = true;
    this->UpdateDerivedParams();
    gzmsg << "[FogLidarEffect] initial state from ECM: emitting="
          << this->emitting << " rate=" << this->emitterRate
          << " size=" << this->emitterSize
          << " lifetime=" << this->emitterLifetime
          << " link authored pose=" << this->fogLinkAuthoredPose << "\n";
  }

  const double simT =
      std::chrono::duration<double>(_info.simTime).count();
  // Steer on command and periodically (the meander needs continuous
  // updates to wave the plume around).
  const bool periodic = simT - this->lastSteerTime >= this->meanderPeriod;
  if (!this->windDirty && !periodic)
    return;
  this->windDirty = false;
  this->lastSteerTime = simT;

  auto poseComp =
      _ecm.Component<gz::sim::components::Pose>(this->fogLinkEntity);
  if (!poseComp)
    return;

  // Plume velocity in the world frame: commanded wind plus buoyancy, so
  // smoke rises from the fire when calm and bends with the wind.
  gz::math::Vector3d plume = this->userWindWorld + this->windBuoyancy;
  double speed = plume.Length();
  if (speed < 1e-9)
  {
    plume = this->windBuoyancy;
    speed = plume.Length();
  }
  if (speed < 1e-9)
    return;
  gz::math::Vector3d u = plume / speed;

  // Turbulent meander: slow sum-of-sines wobble of the emission
  // direction. The rotation frame is built RELATIVE to the plume
  // direction (not world Z): when calm the plume is vertical and world-Z
  // rotations would be no-ops (that made the plume a perfect vertical
  // pillar). With a u-relative frame the emission tilts sideways in any
  // direction, so the plume fans out and spreads laterally.
  const double yaw = this->meanderYaw *
      (std::sin(0.7 * simT) + 0.5 * std::sin(1.3 * simT + 1.7) +
       0.3 * std::sin(2.9 * simT + 0.4)) / 1.8;
  const double pitch = this->meanderPitch *
      (std::sin(0.9 * simT + 2.1) + 0.5 * std::sin(1.7 * simT + 0.8)) / 1.5;
  if (std::abs(yaw) > 1e-9 || std::abs(pitch) > 1e-9)
  {
    const gz::math::Vector3d ref = std::abs(u.Z()) < 0.9
        ? gz::math::Vector3d(0.0, 0.0, 1.0)
        : gz::math::Vector3d(1.0, 0.0, 0.0);
    gz::math::Vector3d e1 = u.Cross(ref);
    if (e1.Length() > 1e-9)
    {
      e1.Normalize();
      const gz::math::Vector3d e2 = u.Cross(e1).Normalized();
      const gz::math::Quaterniond qYaw(e2, yaw);
      const gz::math::Quaterniond qPitch(e1, pitch);
      u = (qYaw * qPitch).RotateVector(u).Normalized();
    }
  }

  // Wind direction in the model frame (the link pose is relative to the
  // model), then into the link's authored frame.
  const auto modelPose = gz::sim::worldPose(this->modelEntity, _ecm);
  const gz::math::Vector3d uModel =
      modelPose.Rot().Inverse().RotateVector(u);
  const gz::math::Vector3d uLocal =
      this->fogLinkAuthoredPose.Rot().Inverse().RotateVector(uModel);
  poseComp->Data().Pos() = this->fogLinkAuthoredPose.Pos();
  poseComp->Data().Rot() = this->fogLinkAuthoredPose.Rot() *
      RotationFromXTo(uLocal);
  _ecm.SetChanged(this->fogLinkEntity,
      gz::sim::components::Pose::typeId,
      gz::sim::ComponentState::OneTimeChange);
}

//////////////////////////////////////////////////
void FogLidarEffect::PostUpdate(
    const gz::sim::UpdateInfo &_info,
    const gz::sim::EntityComponentManager &_ecm)
{
  std::lock_guard<std::mutex> lock(this->mutex);

  // Fog volume follows the model's world pose; extents and density come
  // from the emitter parameters (updated live by OnEmitterCmd). The fog
  // link's local pose is composed in: it carries the wind steering
  // rotation applied in PreUpdate (authored/identity when calm).
  const auto modelPose = gz::sim::worldPose(this->modelEntity, _ecm);
  gz::math::Pose3d linkLocalPose = this->fogLinkAuthoredPose;
  if (this->fogLinkEntity != gz::sim::kNullEntity)
  {
    const auto poseComp =
        _ecm.Component<gz::sim::components::Pose>(this->fogLinkEntity);
    if (poseComp)
      linkLocalPose = poseComp->Data();
  }
  FogVolume volume;
  volume.pose = modelPose * linkLocalPose * gz::math::Pose3d(
      this->boxOffset, gz::math::Quaterniond::Identity);
  volume.halfSize = this->derivedHalfSize;
  volume.sigmaMax = this->derivedSigmaMax;
  volume.coreFraction = this->coreFraction;
  volume.backscatterIntensity = this->backscatterIntensity;
  volume.minTransmission = this->minTransmission;

  // --- Plume volume: cone from the fire, fanning downwind ---
  // The link steering (PreUpdate) aligns the volume's local +X with the
  // plume direction, and the link origin sits at the fire, so the cone
  // starts at the source. The plume extends downwind by speed*lifetime
  // and fans out laterally (plume_spread, sized to cover the meander
  // fan), thinning along the axis (axial_dilution). Density follows a
  // steady streamtube: n = rate / (speed * mid cross-section area),
  // extinction = n * puff cross-section (mid-life puff size).
  gz::math::Vector3d totalWind = this->windWorld;
  {
    gz::math::Vector3d plume = this->userWindWorld + this->windBuoyancy;
    double speed = plume.Length();
    if (speed < 1e-9)
    {
      plume = this->windBuoyancy;
      speed = plume.Length();
    }
    speed = std::max(speed, 0.3);  // keep the math sane in degenerate calm
    if (speed > 1e-9)
    {
      totalWind += plume;
      const gz::math::Vector3d u = plume.Normalized();
      const double L = speed * this->emitterLifetime;
      const auto &h0 = this->derivedHalfSize;
      const double r0 = std::max({h0.X(), h0.Y(), h0.Z()});
      const double spread = this->plumeSpread;
      const double rMax = r0 + spread * L;
      const double rMid = r0 + spread * L * 0.5;
      volume.coneShape = true;
      volume.coneRadius0 = r0;
      volume.coneSpread = spread;
      volume.coneLength = L;
      // Slab-test bounds must contain the whole cone (source margin r0
      // on both axial ends, max radius laterally).
      volume.halfSize.X() = r0 + L * 0.5;
      volume.halfSize.Y() = rMax;
      volume.halfSize.Z() = rMax;
      volume.pose.Pos() += u * (L * 0.5);
      const double pMid = this->emitterParticleSize.X() *
          (1.0 + this->emitterScaleRate * this->emitterLifetime * 0.5);
      const double area = GZ_PI * rMid * rMid;
      volume.sigmaMax = this->sigmaScale * this->emitterRate * pMid * pMid /
          (speed * std::max(1e-6, area));
      volume.axialDilution = this->axialDilution;
    }
  }

  // Turbulence: advect the patch pattern with the wind and let the
  // overall density breathe slowly, so the smoke changes shape over
  // time instead of sitting as a static box.
  volume.turbulence = this->turbulence;
  volume.noiseScale = this->noiseScale;
  const double t = std::chrono::duration<double>(_info.simTime).count();
  const gz::math::Vector3d windLocal =
      volume.pose.Rot().Inverse().RotateVector(totalWind);
  volume.noiseOffset =
      windLocal * (t / std::max(1e-6, this->noiseScale));
  volume.densityMod =
      1.0 + 0.10 * std::sin(0.9 * t) + 0.06 * std::sin(2.3 * t + 1.7);

  this->fog.SetVolume(volume);
  this->fog.SetActive(this->emitting);

  // Sensor world poses. The entity lookup is cached, but the POSE must be
  // recomputed every iteration: the robot drives, and a stale sensor pose
  // makes the fog interaction be computed from the wrong origin (rays
  // would intersect the fog box at wrong distances -> wrong-shaped
  // pointclouds whenever the robot moves).
  for (const auto &cfgPtr : this->streams)
  {
    const StreamConfig &cfg = *cfgPtr;
    if (cfg.sensorName.empty())
      continue;
    auto entity = this->sensorEntities.find(cfg.sensorName);
    if (entity == this->sensorEntities.end())
    {
      const auto found = _ecm.EntityByName(cfg.sensorName);
      if (!found)
        continue;
      entity = this->sensorEntities.emplace(cfg.sensorName, *found).first;
    }
    const bool firstResolve =
        this->sensorPoses.find(cfg.sensorName) == this->sensorPoses.end();
    this->sensorPoses[cfg.sensorName] =
        gz::sim::worldPose(entity->second, _ecm);
    if (firstResolve)
      gzmsg << "[FogLidarEffect] sensor '" << cfg.sensorName
            << "' pose resolved, fog interaction active for this stream\n";
  }

  // --- Fire source + wind velocity commands (throttled) ---
  const double simT =
      std::chrono::duration<double>(_info.simTime).count();

  // One-time resolution of the world name, fire entities and the light
  // command publisher. If the model has no fire link, this simply
  // resolves to null entities once and never retries.
  if (!this->entitiesResolved)
  {
    this->entitiesResolved = true;
    const auto worldEnt = gz::sim::worldEntity(this->modelEntity, _ecm);
    const auto nameComp =
        _ecm.Component<gz::sim::components::Name>(worldEnt);
    if (nameComp)
    {
      this->worldName = nameComp->Data();
      this->lightCmdPub = this->node.Advertise<gz::msgs::Light>(
          "/world/" + this->worldName + "/light_config");
    }
    const auto fireEmitter = _ecm.EntityByName(this->fireEmitterName);
    if (fireEmitter)
      this->fireEmitterEntity = *fireEmitter;
    const auto fireLight = _ecm.EntityByName(this->fireLightName);
    if (fireLight)
      this->fireLightEntity = *fireLight;
    gzmsg << "[FogLidarEffect] fire emitter entity "
          << this->fireEmitterEntity << ", fire light entity "
          << this->fireLightEntity << ", world '" << this->worldName
          << "'\n";
  }

  // Builds a complete fire light command (all fields restated so the
  // message->SDF conversion cannot zero anything out).
  auto buildLightCmd = [this](double _intensity, bool _off)
  {
    gz::msgs::Light cmd;
    cmd.set_id(this->fireLightEntity);
    cmd.set_name(this->fireLightName);
    cmd.set_type(gz::msgs::Light::POINT);
    cmd.mutable_diffuse()->set_r(1.0f);
    cmd.mutable_diffuse()->set_g(0.45f);
    cmd.mutable_diffuse()->set_b(0.12f);
    cmd.mutable_diffuse()->set_a(1.0f);
    cmd.mutable_specular()->set_r(0.8f);
    cmd.mutable_specular()->set_g(0.3f);
    cmd.mutable_specular()->set_b(0.1f);
    cmd.mutable_specular()->set_a(1.0f);
    cmd.set_attenuation_constant(0.35f);
    cmd.set_attenuation_linear(0.06f);
    cmd.set_attenuation_quadratic(0.02f);
    cmd.set_range(18.0f);
    cmd.set_cast_shadows(false);
    cmd.set_intensity(static_cast<float>(_intensity));
    cmd.set_is_light_off(_off);
    return cmd;
  };

  // Fire emitter on/off mirrors the fog emitter state (10 Hz throttle).
  if (simT - this->lastFirePublishTime >= 0.1)
  {
    const bool stateChanged = this->emitting != this->lastFireEmitting;
    if (this->fireDirty || stateChanged)
    {
      this->lastFirePublishTime = simT;
      this->fireDirty = false;
      this->lastFireEmitting = this->emitting;
      if (this->fireCmdPub)
      {
        gz::msgs::ParticleEmitter cmd;
        cmd.set_name(this->fireEmitterName);
        cmd.mutable_emitting()->set_data(this->emitting);
        this->fireCmdPub.Publish(cmd);
      }
      if (!this->emitting && this->lightCmdPub &&
          this->fireLightEntity != gz::sim::kNullEntity)
      {
        this->lightCmdPub.Publish(buildLightCmd(0.0, true));
      }
    }
    // Flicker the fire light while the fog (and therefore the fire) is
    // on: random flicker plus two slow sines so it never looks periodic.
    if (this->emitting && this->lightCmdPub &&
        this->fireLightEntity != gz::sim::kNullEntity)
    {
      this->lastFirePublishTime = simT;
      // Local RNG, constructed on every call (see seedCounter comment in
      // the header: function-local static thread_local engines do not
      // initialize on threads created after dlopen).
      std::mt19937 rng{std::random_device{}() ^
          (this->seedCounter.fetch_add(1u) * 2654435761u)};
      std::uniform_real_distribution<double> uni(0.0, 1.0);
      const double flick = 1.0 - this->fireFlicker +
          2.0 * this->fireFlicker * uni(rng);
      const double breathe = 1.0 + 0.08 * std::sin(7.3 * simT) +
          0.05 * std::sin(13.1 * simT + 2.0);
      this->lightCmdPub.Publish(buildLightCmd(
          this->fireIntensity * flick * breathe, false));
    }
  }

  // Wind emission-speed commands. Re-published every second with a
  // gust modulation so the plume speed varies non-uniformly, and
  // immediately on wind commands (windCmdDirty is set by OnWindCmd).
  if (this->windCmdDirty || simT - this->lastSteerPublishTime >= 1.0)
  {
    this->windCmdDirty = false;
    this->lastSteerPublishTime = simT;
    gz::math::Vector3d plume = this->userWindWorld + this->windBuoyancy;
    double speed = plume.Length();
    if (speed < 1e-9)
    {
      plume = this->windBuoyancy;
      speed = plume.Length();
    }
    speed = std::max(speed, 0.3);
    // Gust modulation: the plume speed breathes non-uniformly.
    const double gust = 1.0 + 0.15 * std::sin(0.53 * simT + 1.1) +
        0.10 * std::sin(1.9 * simT + 0.3);
    gz::msgs::ParticleEmitter cmd;
    cmd.set_name(this->fogEmitterName);
    // Spread around the gusty speed: particles fan out longitudinally.
    cmd.mutable_min_velocity()->set_data(speed * gust * 0.7);
    cmd.mutable_max_velocity()->set_data(speed * gust * 1.3);
    this->emitterCmdPub.Publish(cmd);
  }
}

//////////////////////////////////////////////////
void FogLidarEffect::OnEmitterCmd(const gz::msgs::ParticleEmitter &_msg)
{
  std::lock_guard<std::mutex> lock(this->mutex);
  bool densityChanged = false;

  // Only update the on/off state when the command actually carries the
  // emitting field. The launch file's fog presets (fog_intensity /
  // fog_size) send rate/size-only commands, and gz applies those
  // field-by-field without touching the emission state - this plugin
  // must do the same, otherwise a preset command would silently turn
  // the lidar effect off while the visual smoke keeps burning.
  if (_msg.has_emitting())
  {
    this->emitting = _msg.emitting().data();
    this->fireDirty = true;  // the fire source follows the fog state
  }

  // Track the emitter parameters so the lidar effect follows the visual
  // smoke when the fog_intensity / fog_size presets retune the emitter.
  if (_msg.has_rate())
  {
    this->emitterRate = _msg.rate().data();
    densityChanged = true;
  }
  if (_msg.has_size())
  {
    this->emitterSize = gz::math::Vector3d(
        _msg.size().x(), _msg.size().y(), _msg.size().z());
    densityChanged = true;
  }
  if (_msg.has_particle_size())
  {
    this->emitterParticleSize = gz::math::Vector3d(
        _msg.particle_size().x(), _msg.particle_size().y(),
        _msg.particle_size().z());
    densityChanged = true;
  }
  if (_msg.has_lifetime())
  {
    this->emitterLifetime = _msg.lifetime().data();
    densityChanged = true;
  }
  if (_msg.has_scale_rate())
  {
    this->emitterScaleRate = _msg.scale_rate().data();
    densityChanged = true;
  }
  if (densityChanged)
    this->UpdateDerivedParams();
}

//////////////////////////////////////////////////
void FogLidarEffect::OnScan(const gz::msgs::LaserScan &_msg,
                            StreamConfig &_cfg)
{
  // Enqueue only: gz transport runs every subscription callback of the
  // process serially on ONE reception thread, so the expensive work
  // happens on the stream's worker thread (see StreamConfig::mtx).
  {
    std::lock_guard<std::mutex> lock(_cfg.mtx);
    _cfg.pendingScan = std::make_shared<gz::msgs::LaserScan>(_msg);
    _cfg.hasPending = true;
  }
  _cfg.cv.notify_one();
}

//////////////////////////////////////////////////
void FogLidarEffect::ScanWorker(StreamConfig &_cfg)
{
  while (true)
  {
    std::shared_ptr<const gz::msgs::LaserScan> msg;
    {
      std::unique_lock<std::mutex> lock(_cfg.mtx);
      _cfg.cv.wait(lock, [&_cfg]
      { return _cfg.stopWorker || _cfg.hasPending; });
      if (_cfg.stopWorker)
        return;
      msg = _cfg.pendingScan;
      _cfg.pendingScan.reset();
      _cfg.hasPending = false;
    }
    if (msg)
      this->ProcessScan(*msg, _cfg);
  }
}

//////////////////////////////////////////////////
void FogLidarEffect::ProcessScan(const gz::msgs::LaserScan &_msg,
                            StreamConfig &_cfg)
{
  // Snapshot the fog state and sensor pose under a SHORT lock, then
  // process lock-free. Holding the mutex during the whole scan
  // processing starves PostUpdate (pose/volume updates), which made the
  // effect lag behind a moving robot.
  FogVolume vol;
  gz::math::Pose3d sensorPose;
  bool active = false;
  bool havePose = false;
  {
    std::lock_guard<std::mutex> lock(this->mutex);
    active = this->fog.Active();
    vol = this->fog.Volume();
    const auto it = this->sensorPoses.find(_cfg.sensorName);
    if (it != this->sensorPoses.end())
    {
      sensorPose = it->second;
      havePose = true;
    }
  }

  // Pass-through when the fog is off or the sensor pose is unknown.
  if (!active || !havePose)
  {
    _cfg.pub.Publish(_msg);
    return;
  }

  FogModel model;
  model.SetVolume(vol);
  model.SetActive(true);
  // Local RNG, constructed on every call: a function-local static
  // thread_local engine does not get its dynamic initializer run on
  // threads created after this plugin is dlopened (it then outputs 0
  // forever - see seedCounter comment in the header).
  std::mt19937 rng{std::random_device{}() ^
      (this->seedCounter.fetch_add(1u) * 2654435761u)};

  const unsigned int width = _msg.count();
  const unsigned int height = std::max(1u, _msg.vertical_count());
  const size_t pixels = static_cast<size_t>(width) * height;
  if (width < 2 || static_cast<size_t>(_msg.ranges_size()) < pixels)
  {
    _cfg.pub.Publish(_msg);
    return;
  }

  gz::msgs::LaserScan out = _msg;
  auto *ranges = out.mutable_ranges();
  const bool hasIntensity =
      _msg.intensities_size() >= static_cast<int>(pixels);
  const double azMin = _msg.angle_min();
  const double azMax = _msg.angle_max();
  const double elMin = _msg.vertical_angle_min();
  const double elMax = _msg.vertical_angle_max();
  const gz::math::Vector3d origin = sensorPose.Pos();
  const gz::math::Matrix3d rotMatrix(sensorPose.Rot());

  for (unsigned int row = 0; row < height; ++row)
  {
    const double el = elMin + (height > 1
        ? static_cast<double>(row) / (height - 1) : 0.0) * (elMax - elMin);
    for (unsigned int col = 0; col < width; ++col)
    {
      const size_t i = static_cast<size_t>(row) * width + col;
      const double range = _msg.ranges(static_cast<int>(i));
      // NaN/negative ranges are unusable; +inf (beam missed all geometry)
      // still gets a chance to scatter off the fog.
      if (std::isnan(range) || range <= 0.0)
        continue;
      const bool missed = !std::isfinite(range);
      const double az = azMin + (width > 1
          ? static_cast<double>(col) / (width - 1) : 0.0) * (azMax - azMin);
      const gz::math::Vector3d dirSensor(
          std::cos(el) * std::cos(az),
          std::cos(el) * std::sin(az),
          std::sin(el));
      const gz::math::Vector3d dirWorld = rotMatrix * dirSensor;
      const auto res = model.ApplyRay(origin, dirWorld, range, rng);
      switch (res.type)
      {
        case RayResult::Type::kSurface:
          // A missed beam that did not scatter stays a miss.
          if (!missed && hasIntensity && res.intensityScale < 1.0)
            out.set_intensities(static_cast<int>(i),
                _msg.intensities(static_cast<int>(i)) * res.intensityScale);
          break;
        case RayResult::Type::kFog:
          ranges->Set(static_cast<int>(i), res.range);
          // Keep the original intensity unless a fixed override is
          // configured (backscatterIntensity >= 0), so fog returns
          // blend with the rest of the cloud in intensity coloring.
          if (hasIntensity && vol.backscatterIntensity >= 0.0)
            out.set_intensities(static_cast<int>(i),
                vol.backscatterIntensity);
          break;
        case RayResult::Type::kDrop:
          ranges->Set(static_cast<int>(i),
              std::numeric_limits<double>::infinity());
          if (hasIntensity)
            out.set_intensities(static_cast<int>(i), 0.0);
          break;
      }
    }
  }
  _cfg.pub.Publish(out);
}

//////////////////////////////////////////////////
void FogLidarEffect::OnCloud(const gz::msgs::PointCloudPacked &_msg,
                             StreamConfig &_cfg)
{
  // Enqueue only (see OnScan): the copy is a few ms for the largest
  // clouds, versus >100 ms of processing that would otherwise block
  // the shared reception thread.
  {
    std::lock_guard<std::mutex> lock(_cfg.mtx);
    _cfg.pendingCloud = std::make_shared<gz::msgs::PointCloudPacked>(_msg);
    _cfg.hasPending = true;
  }
  _cfg.cv.notify_one();
}

//////////////////////////////////////////////////
void FogLidarEffect::CloudWorker(StreamConfig &_cfg)
{
  while (true)
  {
    std::shared_ptr<const gz::msgs::PointCloudPacked> msg;
    {
      std::unique_lock<std::mutex> lock(_cfg.mtx);
      _cfg.cv.wait(lock, [&_cfg]
      { return _cfg.stopWorker || _cfg.hasPending; });
      if (_cfg.stopWorker)
        return;
      msg = _cfg.pendingCloud;
      _cfg.pendingCloud.reset();
      _cfg.hasPending = false;
    }
    if (msg)
      this->ProcessCloud(*msg, _cfg);
  }
}

//////////////////////////////////////////////////
void FogLidarEffect::ProcessCloud(const gz::msgs::PointCloudPacked &_msg,
                             StreamConfig &_cfg)
{
  // Snapshot the fog state and sensor pose under a SHORT lock, then
  // process lock-free (see OnScan): holding the mutex during the whole
  // cloud processing starves PostUpdate and makes the effect lag behind
  // a moving robot.
  FogVolume vol;
  gz::math::Pose3d sensorPose;
  bool active = false;
  bool havePose = false;
  {
    std::lock_guard<std::mutex> lock(this->mutex);
    active = this->fog.Active();
    vol = this->fog.Volume();
    const auto it = this->sensorPoses.find(_cfg.sensorName);
    if (it != this->sensorPoses.end())
    {
      sensorPose = it->second;
      havePose = true;
    }
  }
  if (!active || !havePose)
  {
    _cfg.pub.Publish(_msg);
    return;
  }

  // Rate limiting (same stamp-based scheme as OnImage): skipped frames
  // publish nothing, so the subscription queue drains instead of growing
  // without bound when processing cannot keep up with the input rate.
  double stamp = 0.0;
  if (_msg.header().has_stamp())
  {
    stamp = static_cast<double>(_msg.header().stamp().sec()) +
            1e-9 * static_cast<double>(_msg.header().stamp().nsec());
  }
  if (_cfg.hasLastProc && _cfg.rateHz > 0.0)
  {
    const double dt = stamp - _cfg.lastProcStamp;
    if (dt >= 0.0 && dt < 1.0 / _cfg.rateHz)
      return;  // stamp-rate gate: drop, publish nothing for this frame
  }

  FogModel model;
  model.SetVolume(vol);
  model.SetActive(true);
  std::mt19937 rng{std::random_device{}() ^
      (this->seedCounter.fetch_add(1u) * 2654435761u)};

  // Locate x/y/z (and optionally intensity) fields; all must be FLOAT32
  // except intensity which may also be UINT8.
  constexpr int kFloat32 = 6;
  constexpr int kUint8 = 1;
  uint32_t offX = 0, offY = 0, offZ = 0, offIntensity = 0;
  int intensityType = -1;
  bool haveX = false, haveY = false, haveZ = false;
  for (const auto &field : _msg.field())
  {
    if (field.name() == "x" && field.datatype() == kFloat32)
    { offX = field.offset(); haveX = true; }
    else if (field.name() == "y" && field.datatype() == kFloat32)
    { offY = field.offset(); haveY = true; }
    else if (field.name() == "z" && field.datatype() == kFloat32)
    { offZ = field.offset(); haveZ = true; }
    else if ((field.name() == "intensity" || field.name() == "reflectivity") &&
             (field.datatype() == kFloat32 || field.datatype() == kUint8))
    { offIntensity = field.offset(); intensityType = field.datatype(); }
  }
  const uint32_t count = _msg.width() * _msg.height();
  const uint32_t step = _msg.point_step();
  if (!haveX || !haveY || !haveZ || step == 0 || count == 0 ||
      _msg.data().size() < static_cast<size_t>(count) * step)
  {
    _cfg.pub.Publish(_msg);
    return;
  }

  const gz::math::Vector3d origin = sensorPose.Pos();
  const gz::math::Matrix3d rotMatrix(sensorPose.Rot());
  // Pinhole intrinsics are constant for the whole cloud. In particular,
  // do not evaluate tan() again for every missed pixel in smoke.
  double camCx = 0.0, camCy = 0.0, camFx = 1.0, camFy = 1.0;
  if (_cfg.pinhole && _cfg.hasFov && _msg.width() > 1 && _msg.height() > 1)
  {
    camCx = (_msg.width() - 1) * 0.5;
    camCy = (_msg.height() - 1) * 0.5;
    camFx = camCx / std::tan(_cfg.azMax);
    camFy = camCy / std::tan(_cfg.elMax);
  }

  if (step > 1024)
  {
    _cfg.pub.Publish(_msg);
    return;
  }

  gz::msgs::PointCloudPacked out;
  // Copy only the metadata (header + field layout). CopyFrom() would
  // duplicate the multi-MB data buffer here only to have it overwritten
  // below - pure memory-bandwidth waste on every frame.
  out.mutable_header()->CopyFrom(_msg.header());
  *out.mutable_field() = _msg.field();
  out.set_point_step(step);
  out.set_height(1);

  // Per-range processing, shared by the single- and multi-threaded paths.
  // Each worker writes its own buffer; results are concatenated in order
  // after the join. All captured state is read-only during processing.
  // The RNG is passed in (constructed locally by each caller/thread).
  auto processRange = [&](uint32_t begin, uint32_t end, std::string &outData,
                          uint32_t &outKept, std::mt19937 &rng)
  {
    outData.reserve(static_cast<size_t>(end - begin) * step);
    for (uint32_t i = begin; i < end; ++i)
    {
    const char *point = _msg.data().data() + static_cast<size_t>(i) * step;
    float x, y, z;
    std::memcpy(&x, point + offX, sizeof(float));
    std::memcpy(&y, point + offY, sizeof(float));
    std::memcpy(&z, point + offZ, sizeof(float));
    const double range = std::sqrt(
        static_cast<double>(x) * x + static_cast<double>(y) * y +
        static_cast<double>(z) * z);
    const bool valid = std::isfinite(range) && range > 0.0;

    gz::math::Vector3d dirSensor;
    double surfRange = range;
    if (valid)
    {
      dirSensor = gz::math::Vector3d(x / range, y / range, z / range);
    }
    else if (_cfg.hasFov && _msg.height() > 1 && _msg.width() > 1)
    {
      // Missed beam (NaN point) in an organized cloud: recover the ray
      // direction from its pixel so the beam can still scatter off the
      // fog. This reproduces the real-sensor behavior where the valid
      // return rate rises in smoke.
      const uint32_t col = i % _msg.width();
      const uint32_t row = i / _msg.width();
      if (_cfg.pinhole)
      {
        // Pinhole camera (depth/RGB): uniform in tan(angle). Frame:
        // +X forward, +Y left, +Z up; column increases rightward (-Y),
        // row increases downward (-Z). azMax/elMax are the half FoVs.
        dirSensor = gz::math::Vector3d(
            1.0, -(static_cast<double>(col) - camCx) / camFx,
            -(static_cast<double>(row) - camCy) / camFy).Normalized();
      }
      else
      {
        // gpu_lidar convention: samples uniform in angle.
        const double az = _cfg.azMin +
            static_cast<double>(col) / (_msg.width() - 1) *
            (_cfg.azMax - _cfg.azMin);
        const double el = _cfg.elMin +
            static_cast<double>(row) / (_msg.height() - 1) *
            (_cfg.elMax - _cfg.elMin);
        dirSensor = gz::math::Vector3d(
            std::cos(el) * std::cos(az),
            std::cos(el) * std::sin(az),
            std::sin(el));
      }
      surfRange = std::numeric_limits<double>::infinity();
    }
    else
    {
      outData.append(point, step);
      ++outKept;
      continue;
    }
    const gz::math::Vector3d dirWorld = rotMatrix * dirSensor;
    const auto res = model.ApplyRay(origin, dirWorld, surfRange, rng);
    if (res.type == RayResult::Type::kDrop)
      continue;  // compacted out of the output cloud
    if (res.type == RayResult::Type::kSurface && !valid)
    {
      // Missed beam that did not scatter: keep the original invalid point.
      outData.append(point, step);
      ++outKept;
      continue;
    }

    char buffer[1024];
    std::memcpy(buffer, point, step);
    if (res.type == RayResult::Type::kFog)
    {
      const float fx = static_cast<float>(dirSensor.X() * res.range);
      const float fy = static_cast<float>(dirSensor.Y() * res.range);
      const float fz = static_cast<float>(dirSensor.Z() * res.range);
      std::memcpy(buffer + offX, &fx, sizeof(float));
      std::memcpy(buffer + offY, &fy, sizeof(float));
      std::memcpy(buffer + offZ, &fz, sizeof(float));
      // Intensity: by default (backscatterIntensity < 0) fog returns
      // KEEP the original point's intensity, so they blend with the
      // rest of the cloud in intensity-colored visualizations (the real
      // QT128 bag shows smoke returns at intensity comparable to
      // surfaces). A >= 0 value overrides with a fixed intensity.
      // Missed beams have no meaningful original intensity: force 0
      // when it is not finite so the point stays renderable.
      if (vol.backscatterIntensity >= 0.0)
      {
        if (intensityType == kFloat32)
        {
          const float intensity = static_cast<float>(vol.backscatterIntensity);
          std::memcpy(buffer + offIntensity, &intensity, sizeof(float));
        }
        else if (intensityType == kUint8)
        {
          const uint8_t intensity = static_cast<uint8_t>(
              std::min(255.0, std::max(0.0, vol.backscatterIntensity)));
          std::memcpy(buffer + offIntensity, &intensity, sizeof(uint8_t));
        }
      }
      else if (!valid && intensityType == kFloat32)
      {
        float intensity;
        std::memcpy(&intensity, buffer + offIntensity, sizeof(float));
        if (!std::isfinite(intensity))
        {
          intensity = 0.0f;
          std::memcpy(buffer + offIntensity, &intensity, sizeof(float));
        }
      }
    }
    else if (intensityType >= 0 && res.intensityScale < 1.0)
    {
      if (intensityType == kFloat32)
      {
        float intensity;
        std::memcpy(&intensity, point + offIntensity, sizeof(float));
        intensity = static_cast<float>(intensity * res.intensityScale);
        std::memcpy(buffer + offIntensity, &intensity, sizeof(float));
      }
      else
      {
        uint8_t intensity;
        std::memcpy(&intensity, point + offIntensity, sizeof(uint8_t));
        intensity = static_cast<uint8_t>(intensity * res.intensityScale);
        std::memcpy(buffer + offIntensity, &intensity, sizeof(uint8_t));
      }
    }
    outData.append(buffer, step);
    ++outKept;
    }
  };

  // Dispatch: single-threaded for small clouds, parallel otherwise.
  std::string data;
  uint32_t kept = 0;
  const unsigned int nThreads = std::max(1u, std::min(this->maxThreads,
      (count + 16383u) / 16384u));
  if (nThreads <= 1 || count < 8192)
  {
    processRange(0, count, data, kept, rng);
  }
  else
  {
    std::vector<std::string> parts(nThreads);
    std::vector<uint32_t> partKept(nThreads, 0);
    std::vector<std::thread> workers;
    const uint32_t chunk = (count + nThreads - 1) / nThreads;
    for (unsigned int t = 0; t < nThreads; ++t)
    {
      const uint32_t b = t * chunk;
      const uint32_t e = std::min(count, b + chunk);
      if (b >= e)
        break;
      // Each worker constructs its own RNG locally (see seedCounter
      // comment in the header: thread_local dynamic init does not run
      // on threads created after this plugin is dlopened).
      workers.emplace_back([&, t, b, e]()
      {
        std::mt19937 wrng{std::random_device{}() ^
            (this->seedCounter.fetch_add(1u) * 2654435761u)};
        processRange(b, e, parts[t], partKept[t], wrng);
      });
    }
    for (auto &w : workers)
      w.join();
    size_t total = 0;
    for (const auto &p : parts)
      total += p.size();
    data.reserve(total);
    for (unsigned int t = 0; t < parts.size(); ++t)
    {
      data += parts[t];
      kept += partKept[t];
    }
  }

  out.set_width(kept);
  out.set_row_step(kept * step);
  out.set_data(data);
  out.set_is_dense(false);
  if (_cfg.rateHz > 0.0)
    _cfg.lastProcStamp = stamp;
  _cfg.hasLastProc = true;
  _cfg.pub.Publish(out);
}

//////////////////////////////////////////////////
void FogLidarEffect::OnImage(const gz::msgs::Image &_msg,
                             StreamConfig &_cfg)
{
  // Enqueue only (see OnScan).
  {
    std::lock_guard<std::mutex> lock(_cfg.mtx);
    _cfg.pendingImage = std::make_shared<gz::msgs::Image>(_msg);
    _cfg.hasPending = true;
  }
  _cfg.cv.notify_one();
}

//////////////////////////////////////////////////
void FogLidarEffect::ImageWorker(StreamConfig &_cfg)
{
  while (true)
  {
    std::shared_ptr<const gz::msgs::Image> msg;
    {
      std::unique_lock<std::mutex> lock(_cfg.mtx);
      _cfg.cv.wait(lock, [&_cfg]
      { return _cfg.stopWorker || _cfg.hasPending; });
      if (_cfg.stopWorker)
        return;
      msg = _cfg.pendingImage;
      _cfg.pendingImage.reset();
      _cfg.hasPending = false;
    }
    if (msg)
      this->ProcessImage(*msg, _cfg);
  }
}

//////////////////////////////////////////////////
void FogLidarEffect::ProcessImage(const gz::msgs::Image &_msg,
                             StreamConfig &_cfg)
{
  // Depth-image variant of OnCloud (R_FLOAT32 gz depth camera). The
  // image stays ORGANIZED: every pixel keeps its place, fog scatter
  // returns are written as close-range depth, extinguished beams as
  // +inf (the native no-return encoding of the depth camera).
  //
  // Convention (verified against /zed2/depth/image/points): the pixel
  // value is the distance along the optical axis (+X), not the radial
  // range. With the pinhole ray dir = (1, vx, vy) unnormalized,
  // vx = -(col-cx)/fx, vy = -(row-cy)/fy:
  //   point = (d, vx*d, vy*d),  radial range = d * |dir|.
  // Fog scatter ranges (radial) are converted back with / |dir|.
  FogVolume vol;
  gz::math::Pose3d sensorPose;
  bool active = false;
  bool havePose = false;
  {
    std::lock_guard<std::mutex> lock(this->mutex);
    active = this->fog.Active();
    vol = this->fog.Volume();
    const auto it = this->sensorPoses.find(_cfg.sensorName);
    if (it != this->sensorPoses.end())
    {
      sensorPose = it->second;
      havePose = true;
    }
  }
  if (!active || !havePose)
  {
    _cfg.pub.Publish(_msg);
    return;
  }

  // Rate limiting: process at most rateHz frames per second of input
  // message stamps. Skipped frames publish nothing - RViz (and the ROS
  // bridge) keep displaying the last fogged frame, so the effect stays
  // visible without the full CPU cost (a 1280x720 image is ~921k rays),
  // without republishing multi-MB held frames with misleading fresh
  // stamps, and without see-through flicker. Stamp-based, so the
  // processing rate stays bounded even when the subscription queue is
  // backlogged; dropping (instead of holding) lets the queue drain.
  double stamp = 0.0;
  if (_msg.header().has_stamp())
  {
    stamp = static_cast<double>(_msg.header().stamp().sec()) +
            1e-9 * static_cast<double>(_msg.header().stamp().nsec());
  }
  if (_cfg.hasLastProc && _cfg.rateHz > 0.0)
  {
    const double dt = stamp - _cfg.lastProcStamp;
    if (dt >= 0.0 && dt < 1.0 / _cfg.rateHz)
      return;  // drop: publish nothing for this frame (stamp-rate gate)
  }

  constexpr int kRFloat32 = 13;  // gz.msgs.PixelFormatType.R_FLOAT32
  const uint32_t width = _msg.width();
  const uint32_t height = _msg.height();
  const uint32_t step = _msg.step();
  if (static_cast<int>(_msg.pixel_format_type()) != kRFloat32 ||
      width < 2 || height < 2 || step < width * 4 ||
      _msg.data().size() < static_cast<size_t>(step) * height ||
      !_cfg.pinhole || !_cfg.hasFov)
  {
    _cfg.pub.Publish(_msg);
    return;
  }

  FogModel model;
  model.SetVolume(vol);
  model.SetActive(true);

  const double cx = (width - 1) * 0.5;
  const double cy = (height - 1) * 0.5;
  const double fx = cx / std::tan(_cfg.azMax);
  const double fy = cy / std::tan(_cfg.elMax);
  const gz::math::Vector3d origin = sensorPose.Pos();
  const gz::math::Matrix3d rotMatrix(sensorPose.Rot());
  const double inf = std::numeric_limits<double>::infinity();

  gz::msgs::Image out = _msg;
  std::string *outData = out.mutable_data();

  // Row-range worker: writes directly into its own rows of the output
  // image (fixed layout, no compaction). The RNG is constructed locally
  // inside each thread (see the seedCounter comment in the header).
  auto processRange = [&](uint32_t rowBegin, uint32_t rowEnd,
                          std::mt19937 &rng)
  {
    for (uint32_t row = rowBegin; row < rowEnd; ++row)
    {
      const double vy = -(static_cast<double>(row) - cy) / fy;
      const char *inRow = _msg.data().data() + static_cast<size_t>(row) * step;
      char *outRow = &(*outData)[static_cast<size_t>(row) * step];
      for (uint32_t col = 0; col < width; ++col)
      {
        float d;
        std::memcpy(&d, inRow + col * 4, sizeof(float));
        const double vx = -(static_cast<double>(col) - cx) / fx;
        const double norm = std::sqrt(1.0 + vx * vx + vy * vy);
        const gz::math::Vector3d dirSensor(1.0 / norm, vx / norm, vy / norm);
        // Non-finite or non-positive pixels are missed beams: they still
        // get a chance to scatter off the fog (the valid return rate
        // rises in smoke, like on the real sensors).
        const bool valid = std::isfinite(d) && d > 0.0f;
        const double surfRange = valid ? static_cast<double>(d) * norm : inf;
        const gz::math::Vector3d dirWorld = rotMatrix * dirSensor;
        const auto res = model.ApplyRay(origin, dirWorld, surfRange, rng);
        float outValue = d;  // kSurface: keep the original depth
        if (res.type == RayResult::Type::kFog)
          outValue = static_cast<float>(res.range / norm);
        else if (res.type == RayResult::Type::kDrop)
          outValue = std::numeric_limits<float>::infinity();
        std::memcpy(outRow + col * 4, &outValue, sizeof(float));
      }
    }
  };

  const uint32_t count = width * height;
  const unsigned int nThreads = std::max(1u, std::min(this->maxThreads,
      (count + 16383u) / 16384u));
  if (nThreads <= 1)
  {
    std::mt19937 rng{std::random_device{}() ^
        (this->seedCounter.fetch_add(1u) * 2654435761u)};
    processRange(0, height, rng);
  }
  else
  {
    std::vector<std::thread> workers;
    const uint32_t chunk = (height + nThreads - 1) / nThreads;
    for (unsigned int t = 0; t < nThreads; ++t)
    {
      const uint32_t b = t * chunk;
      const uint32_t e = std::min(height, b + chunk);
      if (b >= e)
        break;
      workers.emplace_back([&, b, e]()
      {
        std::mt19937 wrng{std::random_device{}() ^
            (this->seedCounter.fetch_add(1u) * 2654435761u)};
        processRange(b, e, wrng);
      });
    }
    for (auto &w : workers)
      w.join();
  }

  if (_cfg.rateHz > 0.0)
    _cfg.lastProcStamp = stamp;
  _cfg.hasLastProc = true;
  _cfg.pub.Publish(out);
}

//////////////////////////////////////////////////
FogLidarEffect::~FogLidarEffect()
{
  // Stop and join the stream worker threads before the StreamConfig
  // objects (and this plugin) are destroyed.
  for (auto &cfg : this->streams)
  {
    {
      std::lock_guard<std::mutex> lock(cfg->mtx);
      cfg->stopWorker = true;
    }
    cfg->cv.notify_one();
  }
  for (auto &cfg : this->streams)
  {
    if (cfg->worker.joinable())
      cfg->worker.join();
  }
}

}  // namespace fog_effect

GZ_ADD_PLUGIN(fog_effect::FogLidarEffect,
              gz::sim::System,
              fog_effect::FogLidarEffect::ISystemConfigure,
              fog_effect::FogLidarEffect::ISystemPreUpdate,
              fog_effect::FogLidarEffect::ISystemPostUpdate)

GZ_ADD_PLUGIN_ALIAS(fog_effect::FogLidarEffect,
                    "fog_effect::FogLidarEffect")
