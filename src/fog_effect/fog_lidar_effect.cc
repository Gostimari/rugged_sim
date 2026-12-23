#include "fog_effect/fog_lidar_effect.hh"

#include <gz/sim/components/Name.hh>
#include <gz/sim/Util.hh>
#include <gz/plugin/Register.hh>

#include <cmath>
#include <chrono>
#include <cstring>
#include <limits>
#include <thread>

namespace fog_effect
{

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
      StreamConfig cfg;
      const std::string type = elem->Get<std::string>("type", "cloud").first;
      cfg.type = (type == "scan") ? StreamConfig::Type::kScan
               : (type == "image") ? StreamConfig::Type::kImage
                                   : StreamConfig::Type::kCloud;
      cfg.sensorName = elem->Get<std::string>("sensor", "").first;
      cfg.input = elem->Get<std::string>("input", "").first;
      cfg.output = elem->Get<std::string>("output", "").first;
      cfg.rateHz = elem->Get<double>("rate", 0.0).first;
      if (elem->HasElement("az_min") && elem->HasElement("az_max") &&
          elem->HasElement("el_min") && elem->HasElement("el_max"))
      {
        cfg.hasFov = true;
        cfg.azMin = elem->Get<double>("az_min", 0.0).first;
        cfg.azMax = elem->Get<double>("az_max", 0.0).first;
        cfg.elMin = elem->Get<double>("el_min", 0.0).first;
        cfg.elMax = elem->Get<double>("el_max", 0.0).first;
      }
      cfg.pinhole = elem->Get<bool>("pinhole", false).first;
      if (cfg.input.empty() || cfg.output.empty())
      {
        gzerr << "[FogLidarEffect] stream missing <input> or <output>, "
              << "skipping.\n";
        elem = elem->GetNextElement("stream");
        continue;
      }
      if (cfg.type == StreamConfig::Type::kScan)
      {
        cfg.pub = this->node.Advertise<gz::msgs::LaserScan>(cfg.output);
        std::function<void(const gz::msgs::LaserScan &)> cb =
            [this, cfg](const gz::msgs::LaserScan &_msg) mutable
            { this->OnScan(_msg, cfg); };
        this->node.Subscribe(cfg.input, cb);
      }
      else if (cfg.type == StreamConfig::Type::kImage)
      {
        cfg.pub = this->node.Advertise<gz::msgs::Image>(cfg.output);
        std::function<void(const gz::msgs::Image &)> cb =
            [this, cfg](const gz::msgs::Image &_msg) mutable
            { this->OnImage(_msg, cfg); };
        this->node.Subscribe(cfg.input, cb);
      }
      else
      {
        cfg.pub = this->node.Advertise<gz::msgs::PointCloudPacked>(cfg.output);
        std::function<void(const gz::msgs::PointCloudPacked &)> cb =
            [this, cfg](const gz::msgs::PointCloudPacked &_msg) mutable
            { this->OnCloud(_msg, cfg); };
        this->node.Subscribe(cfg.input, cb);
      }
      gzmsg << "[FogLidarEffect] stream " << cfg.input << " -> "
            << cfg.output << " (sensor '" << cfg.sensorName << "')\n";
      this->streams.push_back(cfg);
      elem = elem->GetNextElement("stream");
    }
  }

  // Fog on/off state follows the emitter command topic.
  this->node.Subscribe(cmdTopic,
      &FogLidarEffect::OnEmitterCmd, this);

  // Initial state: read <emitting> from the emitter's own SDF so a model
  // authored with <emitting>true</emitting> works without any command.
  {
    auto *modelElem = const_cast<sdf::Element *>(_sdf->GetParent().get());
    if (modelElem)
    {
      auto linkElem = modelElem->FindElement("link");
      while (linkElem)
      {
        if (linkElem->Get<std::string>("name", "").first == linkName)
        {
          auto peElem = linkElem->FindElement("particle_emitter");
          while (peElem)
          {
            if (peElem->Get<std::string>("name", "").first == emitterName)
            {
              this->emitting = peElem->Get<bool>("emitting", false).first;
              this->emitterRate = peElem->Get<double>("rate", this->emitterRate).first;
              this->emitterSize = peElem->Get<gz::math::Vector3d>("size", this->emitterSize).first;
              this->emitterParticleSize = peElem->Get<gz::math::Vector3d>(
                  "particle_size", this->emitterParticleSize).first;
              this->emitterLifetime = peElem->Get<double>("lifetime", this->emitterLifetime).first;
              break;
            }
            peElem = peElem->GetNextElement("particle_emitter");
          }
          break;
        }
        linkElem = linkElem->GetNextElement("link");
      }
    }
  }
  this->UpdateDerivedParams();
  gzmsg << "[FogLidarEffect] attached to model '" << model
        << "', cmd topic [" << cmdTopic << "], emitter rate=" << this->emitterRate
        << " size=" << this->emitterSize << " sigmaMax=" << this->derivedSigmaMax
        << " half extents=" << this->derivedHalfSize << "\n";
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
void FogLidarEffect::PostUpdate(
    const gz::sim::UpdateInfo &_info,
    const gz::sim::EntityComponentManager &_ecm)
{
  std::lock_guard<std::mutex> lock(this->mutex);

  // Fog volume follows the model's world pose; extents and density come
  // from the emitter parameters (updated live by OnEmitterCmd).
  const auto modelPose = gz::sim::worldPose(this->modelEntity, _ecm);
  FogVolume volume;
  volume.pose = modelPose * gz::math::Pose3d(
      this->boxOffset, gz::math::Quaterniond::Identity);
  volume.halfSize = this->derivedHalfSize;
  volume.sigmaMax = this->derivedSigmaMax;
  volume.coreFraction = this->coreFraction;
  volume.backscatterIntensity = this->backscatterIntensity;
  volume.minTransmission = this->minTransmission;

  // Turbulence: advect the patch pattern with the wind and let the
  // overall density breathe slowly, so the smoke changes shape over
  // time instead of sitting as a static box.
  volume.turbulence = this->turbulence;
  volume.noiseScale = this->noiseScale;
  const double t = std::chrono::duration<double>(_info.simTime).count();
  const gz::math::Vector3d windLocal =
      volume.pose.Rot().Inverse().RotateVector(this->windWorld);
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
  for (const auto &cfg : this->streams)
  {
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
    this->emitting = _msg.emitting().data();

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
  if (densityChanged)
    this->UpdateDerivedParams();
}

//////////////////////////////////////////////////
void FogLidarEffect::OnScan(const gz::msgs::LaserScan &_msg,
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
  const auto rot = sensorPose.Rot();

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
      const gz::math::Vector3d dirWorld = rot.RotateVector(dirSensor);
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
  if (_cfg.rateHz > 0.0 && _cfg.hasLastProc)
  {
    const double dt = stamp - _cfg.lastProcStamp;
    if (dt >= 0.0 && dt < 1.0 / _cfg.rateHz)
      return;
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
  const auto rot = sensorPose.Rot();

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
        const double cx = (_msg.width() - 1) * 0.5;
        const double cy = (_msg.height() - 1) * 0.5;
        const double fx = cx / std::tan(_cfg.azMax);
        const double fy = cy / std::tan(_cfg.elMax);
        dirSensor = gz::math::Vector3d(
            1.0, -(static_cast<double>(col) - cx) / fx,
            -(static_cast<double>(row) - cy) / fy).Normalized();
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
    const gz::math::Vector3d dirWorld = rot.RotateVector(dirSensor);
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
  {
    _cfg.lastProcStamp = stamp;
    _cfg.hasLastProc = true;
  }
  _cfg.pub.Publish(out);
}

//////////////////////////////////////////////////
void FogLidarEffect::OnImage(const gz::msgs::Image &_msg,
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
  if (_cfg.rateHz > 0.0 && _cfg.hasLastProc)
  {
    const double dt = stamp - _cfg.lastProcStamp;
    if (dt >= 0.0 && dt < 1.0 / _cfg.rateHz)
      return;  // drop: publish nothing for this frame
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
  const auto rot = sensorPose.Rot();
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
        const gz::math::Vector3d dirWorld = rot.RotateVector(dirSensor);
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
  {
    _cfg.lastProcStamp = stamp;
    _cfg.hasLastProc = true;
  }
  _cfg.pub.Publish(out);
}

}  // namespace fog_effect

GZ_ADD_PLUGIN(fog_effect::FogLidarEffect,
              gz::sim::System,
              fog_effect::FogLidarEffect::ISystemConfigure,
              fog_effect::FogLidarEffect::ISystemPostUpdate)

GZ_ADD_PLUGIN_ALIAS(fog_effect::FogLidarEffect,
                    "fog_effect::FogLidarEffect")
