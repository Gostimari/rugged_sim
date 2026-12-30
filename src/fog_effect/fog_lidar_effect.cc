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

#include <ament_index_cpp/get_package_share_directory.hpp>

#include <algorithm>
#include <cmath>
#include <chrono>
#include <cstring>
#include <fstream>
#include <limits>
#include <sstream>
#include <thread>

namespace fog_effect
{

namespace
{
// Zero-roll rotation that maps +X onto the given direction (used to align
// each smoke link's emission axis with the wind). Matches SDF (0, pitch, yaw)
// authored poses exactly so there is zero roll jump on wind changes.
gz::math::Quaterniond RotationFromXTo(const gz::math::Vector3d &_dir)
{
  const gz::math::Vector3d v = _dir.Normalized();
  const double hLen = std::hypot(v.X(), v.Y());
  if (hLen > 1e-6)
  {
    const double yaw = std::atan2(v.Y(), v.X());
    const double pitch = -std::asin(std::max(-1.0, std::min(1.0, v.Z())));
    return gz::math::Quaterniond(0.0, pitch, yaw);
  }
  return gz::math::Quaterniond(0.0, v.Z() >= 0.0 ? -GZ_PI * 0.5 : GZ_PI * 0.5, 0.0);
}

// Primary preset fields are mirrored independently. In particular, a
// rate-only command must not resend particle_size and recreate Ogre systems.
constexpr unsigned int kEmitterRateField = 1u << 0;
constexpr unsigned int kEmitterSizeField = 1u << 1;
constexpr unsigned int kEmitterParticleSizeField = 1u << 2;
constexpr unsigned int kEmitterLifetimeField = 1u << 3;
constexpr unsigned int kEmitterScaleRateField = 1u << 4;
constexpr unsigned int kAllEmitterFields = kEmitterRateField |
    kEmitterSizeField | kEmitterParticleSizeField | kEmitterLifetimeField |
    kEmitterScaleRateField;

// Shared calibrated lidar reflectivity model (ground Lambertian bullseye +
// tree range-gain curve + through-smoke AGC shift), reused by Hesai QT128
// and Livox HAP scan/cloud streams.
float ComputeSurfaceIntensity(double _uz,
                              const gz::math::Vector3d &_sensorPos,
                              const gz::math::Vector3d &_dirWorld,
                              double _r, double _physTau,
                              std::mt19937 &_rng)
{
  const double pz = _uz * _r;
  const double wx = _sensorPos.X() + _dirWorld.X() * _r;
  const double wy = _sensorPos.Y() + _dirWorld.Y() * _r;
  const double wz = _sensorPos.Z() + _dirWorld.Z() * _r;
  const double spatial =
      0.55 * std::sin(wx * 0.73 + wy * 0.41) * std::cos(wy * 0.67 - wz * 0.53) +
      0.45 * std::sin(wx * 1.91 - wz * 1.37 + 1.2) * std::cos(wy * 1.63 + wx * 0.89);

  const double sinAbsEl = std::min(1.0, std::max(0.0, std::abs(_uz)));
  const double downEl = std::min(1.0, std::max(0.0, -_uz));
  const double groundI = 22.0 + 38.0 * std::sqrt(downEl) + 14.0 * spatial;

  const double logR = std::log(std::max(0.5, _r));
  const double dLog = (logR - 2.35) / 1.05;
  const double gainCurve = std::exp(-0.5 * dLog * dLog);
  const double treeMean = 44.0 + 42.0 * gainCurve + 18.0 * sinAbsEl * sinAbsEl;
  const double highlight = (gainCurve > 0.35 && spatial > 0.38)
      ? (spatial - 0.38) * 65.0 * gainCurve
      : 0.0;
  const double treeI = treeMean + 28.0 * spatial + highlight;

  const double vertFrac = std::min(1.0, std::max(0.0, (pz + 0.35) / 0.55));
  double baseI = groundI * (1.0 - vertFrac) + treeI * vertFrac;

  if (_physTau > 0.55 && _r > 2.0)
  {
    const double farW = std::min(1.0, std::max(0.0, (_r - 2.0) / 2.0));
    const double farSmooth = farW * farW * (3.0 - 2.0 * farW);
    const double tauExcess = _physTau - 0.55;
    const double tauBlend = (1.0 - std::exp(-tauExcess * 1.6)) * farSmooth;
    const double smokeBgI = 114.0 + 14.0 * spatial + 12.0 * sinAbsEl * sinAbsEl;
    baseI = baseI * (1.0 - tauBlend) + smokeBgI * tauBlend;
  }

  std::normal_distribution<double> noise(0.0, 3.8);
  const double maxI = (_physTau > 0.55) ? 166.0 : 150.0;
  return static_cast<float>(std::min(maxI, std::max(4.0, baseI + noise(_rng))));
}

// Shared U-shaped range-compensated smoke reflectivity model verified against
// the real smoke bag across 0.13..15 m (green/cyan/blue when far, orange/yellow
// when approaching/close, orange-yellow-green core when covered).
float ComputeSmokeIntensity(double _uz,
                            const gz::math::Vector3d &_sensorPos,
                            const gz::math::Vector3d &_dirWorld,
                            double _r, double _hitLocalSig,
                            std::mt19937 &_rng)
{
  const double wx = _sensorPos.X() + _dirWorld.X() * _r;
  const double wy = _sensorPos.Y() + _dirWorld.Y() * _r;
  const double wz = _sensorPos.Z() + _dirWorld.Z() * _r;
  const double swirl =
      0.60 * std::sin(wx * 2.3 + wy * 1.7 + wz * 1.9) * std::cos(wy * 2.1 - wx * 1.4 + wz * 1.3) +
      0.40 * std::sin(wx * 4.7 - wz * 3.9 + 0.8) * std::cos(wy * 4.1 + wx * 2.7 - 0.5);
  const double sinAbsEl = std::min(1.0, std::max(0.0, std::abs(_uz)));
  const double elGain = 0.82 + 0.80 * sinAbsEl * sinAbsEl;
  const double nearTerm = 9.0 / (0.14 + 0.85 * _r);
  const double farGain = 88.0 * (1.0 - std::exp(-std::max(0.0, _r - 1.1) / 5.5));
  const double baseRangeI = 10.0 + nearTerm + farGain;
  const double sigFactor = 0.80 + 0.18 * std::min(2.4, _hitLocalSig);
  const double swirlFactor = 1.0 + 0.30 * swirl;
  const double meanI = baseRangeI * elGain * sigFactor * swirlFactor;
  std::normal_distribution<double> intNoise(0.0, 2.8);
  return static_cast<float>(std::min(125.0, std::max(3.0, meanI + intNoise(_rng))));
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
  this->coherentSmoke =
      _sdf->Get<bool>("coherent_smoke", this->coherentSmoke).first;
  this->coherentTauThreshold =
      _sdf->Get<double>("coherent_tau_threshold", this->coherentTauThreshold).first;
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
      cfgPtr->demandDriven =
          elem->Get<bool>("demand_driven", false).first;
      cfgPtr->demandRosTopic =
          elem->Get<std::string>("demand_ros_topic", "").first;
      cfgPtr->scanPatternCsv =
          elem->Get<std::string>("scan_pattern_csv", "").first;
      cfgPtr->dualReturn =
          elem->Get<bool>("dual_return", false).first;
      cfgPtr->secondReturnTauScale =
          elem->Get<double>("second_return_tau_scale", 2.2).first;
      cfgPtr->realisticIntensity =
          elem->Get<bool>("realistic_intensity", false).first;
      cfgPtr->rangeQuantization =
          elem->Get<double>("range_quantization", 0.0).first;
      cfgPtr->minRange =
          elem->Get<double>("min_range", 0.13).first;
      cfgPtr->scanPeriod =
          elem->Get<double>("scan_period", 0.1).first;
      if (!cfgPtr->scanPatternCsv.empty())
      {
        std::string csvPath = cfgPtr->scanPatternCsv;
        if (!gz::common::isFile(csvPath))
        {
          try
          {
            const std::string shareDir =
                ament_index_cpp::get_package_share_directory("rugged_sim");
            const std::string pkgPath = gz::common::joinPaths(shareDir, csvPath);
            if (gz::common::isFile(pkgPath))
              csvPath = pkgPath;
          }
          catch (const std::exception &)
          {
          }
        }
        std::ifstream ifs(csvPath);
        if (ifs.is_open())
        {
          std::string line;
          while (std::getline(ifs, line))
          {
            if (line.empty() || line[0] == '#' || line.find("ring") != std::string::npos)
              continue;
            std::stringstream ss(line);
            std::string tok;
            StreamConfig::PatternRing pr;
            double elDeg = 0.0;
            if (!std::getline(ss, tok, ',')) continue;
            pr.ring = static_cast<uint16_t>(std::stoi(tok));
            if (!std::getline(ss, tok, ',')) continue;
            elDeg = std::stod(tok);
            pr.elRad = elDeg * (GZ_PI / 180.0);
            if (!std::getline(ss, tok, ',')) continue;
            pr.azSamples = static_cast<uint32_t>(std::stoul(tok));
            cfgPtr->patternRings.push_back(pr);
          }
          gzmsg << "[FogLidarEffect] loaded " << cfgPtr->patternRings.size()
                << " scan pattern rings from [" << csvPath << "]\n";
        }
        else
        {
          gzerr << "[FogLidarEffect] failed to open scan_pattern_csv ["
                << csvPath << "]\n";
        }
      }
      if (cfgPtr->input.empty() || cfgPtr->output.empty())
      {
        gzerr << "[FogLidarEffect] stream missing <input> or <output>, "
              << "skipping.\n";
        elem = elem->GetNextElement("stream");
        continue;
      }
      this->hasDemandDrivenStreams =
          this->hasDemandDrivenStreams || cfgPtr->demandDriven;
      this->hasRosDemandStreams = this->hasRosDemandStreams ||
          (cfgPtr->demandDriven && !cfgPtr->demandRosTopic.empty());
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
        if (!cfgPtr->demandDriven)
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
        if (!cfgPtr->demandDriven)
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
        if (!cfgPtr->demandDriven)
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

  this->InitializeRosDemandNode(_entity);

  // Fog on/off state follows the emitter command topic.
  this->node.Subscribe(cmdTopic,
      &FogLidarEffect::OnEmitterCmd, this);

  // We also publish to the same cmd topic (wind speed steering); our own
  // commands only carry min/max_velocity, which OnEmitterCmd ignores, so
  // there is no feedback loop.
  this->emitterCmdPub =
      this->node.Advertise<gz::msgs::ParticleEmitter>(cmdTopic);

  // --- Plume steering & bent-over wildfire physics ---
  this->ambientWind = _sdf->Get<gz::math::Vector3d>(
      "ambient_wind", this->ambientWind).first;
  // The commanded wind defaults to the ambient breeze (so the smoke
  // always drifts sideways); wind topic commands replace it.
  this->userWindWorld = this->ambientWind;
  this->effectiveWindWorld = this->ambientWind;
  this->windSlewTau = std::max(0.05, _sdf->Get<double>(
      "wind_slew_tau", this->windSlewTau).first);
  this->windBuoyancy = _sdf->Get<gz::math::Vector3d>(
      "wind_buoyancy", this->windBuoyancy).first;
  if (_sdf->HasElement("buoyancy_speed"))
  {
    this->buoyancySpeed = std::max(0.05, _sdf->Get<double>(
        "buoyancy_speed", this->buoyancySpeed).first);
  }
  else if (_sdf->HasElement("wind_buoyancy"))
  {
    this->buoyancySpeed = std::max(0.1, this->windBuoyancy.Z());
  }
  this->buoyancyResidual = std::max(0.0, _sdf->Get<double>(
      "buoyancy_residual", this->buoyancyResidual).first);
  this->buoyancyTau = std::max(0.1, _sdf->Get<double>(
      "buoyancy_tau", this->buoyancyTau).first);
  this->windCouplingTau = std::max(0.05, _sdf->Get<double>(
      "wind_coupling_tau", this->windCouplingTau).first);
  this->initialWindFrac = std::min(1.0, std::max(0.0, _sdf->Get<double>(
      "initial_wind_frac", this->initialWindFrac).first));
  this->plumeLifetime = std::max(0.5, _sdf->Get<double>(
      "plume_lifetime", this->plumeLifetime).first);
  this->plumeSpread = std::max(0.01, _sdf->Get<double>(
      "plume_spread", this->plumeSpread).first);
  this->verticalSpreadRatio = std::max(0.2, std::min(2.0, _sdf->Get<double>(
      "vertical_spread_ratio", this->verticalSpreadRatio).first));
  this->turbulentDiffusion = std::max(0.0, _sdf->Get<double>(
      "turbulent_diffusion", this->turbulentDiffusion).first);
  this->meanderAmplitude = std::max(0.0, _sdf->Get<double>(
      "meander_amplitude", this->meanderAmplitude).first);
  this->meanderPeriod = std::max(0.05, _sdf->Get<double>(
      "meander_period", this->meanderPeriod).first);
  this->axialDiffusion = std::max(0.0, _sdf->Get<double>(
      "axial_diffusion", this->axialDiffusion).first);
  this->axialDilution = std::max(0.0, _sdf->Get<double>(
      "axial_dilution", this->axialDilution).first);

  // Native Ogre particles travel in straight lines.  Approximate the shared
  // curved trajectory with short, overlapping emitter segments.  The first
  // stage is the authored fog_link/emitter and remains the public control
  // interface; all other stages are driven by this plugin.
  const std::array<double, 7> ageFractions{{0.0, 0.10, 0.24, 0.42,
      0.62, 0.82, 1.0}};
  for (std::size_t i = 0; i < ageFractions.size() - 1; ++i)
  {
    auto stage = std::make_unique<EmitterStage>();
    if (i == 0)
    {
      stage->linkName = this->fogLinkName;
      stage->emitterName = this->fogEmitterName;
      stage->cmdTopic = cmdTopic;
      stage->cmdPub = this->emitterCmdPub;
    }
    else
    {
      const std::string suffix = std::to_string(i + 1);
      stage->linkName = "fog_stage_" + suffix;
      stage->emitterName = "emitter_" + suffix;
      stage->cmdTopic = "/model/" + model + "/link/" + stage->linkName +
          "/particle_emitter/" + stage->emitterName + "/cmd";
      stage->cmdPub = this->node.Advertise<gz::msgs::ParticleEmitter>(
          stage->cmdTopic);
    }
    stage->ageBegin = ageFractions[i];
    stage->ageEnd = ageFractions[i + 1];
    this->stages.push_back(std::move(stage));
  }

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
  // components are still mutable, before the initial render scene is created.
  auto resolveEmitterColorTexture =
      [&](const std::string &_linkName, const std::string &_emName)
  {
    const auto linkEnt = _ecm.EntityByComponents(
        gz::sim::components::Name(_linkName),
        gz::sim::components::ParentEntity(this->modelEntity));
    const auto emEnt = linkEnt == gz::sim::kNullEntity
        ? gz::sim::kNullEntity
        : _ecm.EntityByComponents(
            gz::sim::components::Name(_emName),
            gz::sim::components::ParentEntity(linkEnt));
    auto emComp = emEnt == gz::sim::kNullEntity
        ? nullptr
        : _ecm.Component<gz::sim::components::ParticleEmitter>(emEnt);
    if (!emComp)
      return;
    auto &emitterMsg = emComp->Data();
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
        _ecm.SetChanged(emEnt,
            gz::sim::components::ParticleEmitter::typeId,
            gz::sim::ComponentState::OneTimeChange);
        gzmsg << "[FogLidarEffect] resolved color texture for [" << _emName
              << "] (" << image << ") to [" << fullPath << "]\n";
      }
      else
      {
        gzerr << "[FogLidarEffect] color texture [" << fullPath
              << "] for [" << _emName << "] does not exist or is not a file\n";
      }
    }
  };
  resolveEmitterColorTexture(fireLinkName, this->fireEmitterName);
  for (const auto &stage : this->stages)
    resolveEmitterColorTexture(stage->linkName, stage->emitterName);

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

  // Peak extinction is computed in PostUpdate from these source radii,
  // particle cross-section, emission rate and local plume speed. No fixed
  // real-bag percentage is assumed after changing the plume geometry;
  // fog_intensity / fog_size still retune that equation through the primary
  // emitter command.
}

//////////////////////////////////////////////////
double FogLidarEffect::EffectivePlumeLifetime() const
{
  const double base = std::max(0.1, this->authoredEmitterLifetime);
  const double ratio = std::min(3.0, std::max(0.2, this->emitterLifetime / base));
  return std::max(0.5, this->plumeLifetime * ratio);
}

//////////////////////////////////////////////////
gz::math::Vector3d FogLidarEffect::EvalGustWind(double _simT) const
{
  const double speedMod = 1.0 +
      0.16 * std::sin(0.47 * _simT + 1.1) +
      0.10 * std::sin(1.31 * _simT + 0.3);
  // Horizontal yaw-only wind wander around world +Z so gusts veer without
  // pushing smoke downward into the terrain.
  double gustYaw = 0.14 * std::sin(0.31 * _simT + 0.7) +
      0.08 * std::sin(0.83 * _simT + 2.1);
  gustYaw = std::max(-0.22, std::min(0.22, gustYaw));
  const double c = std::cos(gustYaw);
  const double s = std::sin(gustYaw);
  const auto &w = this->effectiveWindWorld;
  return gz::math::Vector3d(
      (c * w.X() - s * w.Y()) * speedMod,
      (s * w.X() + c * w.Y()) * speedMod,
      w.Z() * speedMod);
}

//////////////////////////////////////////////////
gz::math::Vector3d FogLidarEffect::EvalCrossAxis(
    const gz::math::Vector3d &_wind) const
{
  const double hLen = std::hypot(_wind.X(), _wind.Y());
  // Blend the wind-aligned frame into a fixed calm frame over a finite
  // interval instead of switching axes at an epsilon. The smoothstep has
  // zero slope at both ends and is exactly wind-aligned above 0.5 m/s.
  const double blend = std::min(1.0, hLen / 0.5);
  const double smooth = blend * blend * (3.0 - 2.0 * blend);
  auto cross = gz::math::Vector3d::UnitY * (1.0 - smooth);
  if (hLen > 1e-9)
  {
    cross += gz::math::Vector3d(-_wind.Y() / hLen, _wind.X() / hLen, 0.0) *
        smooth;
  }
  if (cross.Length() < 1e-9)
    return gz::math::Vector3d::UnitY;
  return cross.Normalized();
}

//////////////////////////////////////////////////
gz::math::Vector3d FogLidarEffect::EvalPlumeVel(
    double _age, const gz::math::Vector3d &_wind, double _buoyMod) const
{
  const double age = std::max(0.0, _age);
  const double windFrac = 1.0 -
      (1.0 - this->initialWindFrac) * std::exp(-age / this->windCouplingTau);
  const double vzBuoy = (this->buoyancyResidual +
      (this->buoyancySpeed - this->buoyancyResidual) *
      std::exp(-age / this->buoyancyTau)) * _buoyMod;
  // Keep the vertical wind non-negative in both the velocity and its
  // integral.  A negative wind Z must not make the two samplers disagree.
  const double verticalWind = std::max(0.0, _wind.Z());
  gz::math::Vector3d v = _wind * windFrac;
  v.Z() = verticalWind * windFrac + vzBuoy;
  return v;
}

//////////////////////////////////////////////////
gz::math::Vector3d FogLidarEffect::EvalPlumePos(
    double _age, const gz::math::Vector3d &_wind, double _buoyMod) const
{
  const double age = std::max(0.0, _age);
  // Exact analytical integral of windFrac(t) = 1 - (1 - f0) * exp(-t / tau_w)
  const double intWind = age -
      (1.0 - this->initialWindFrac) * this->windCouplingTau *
      (1.0 - std::exp(-age / this->windCouplingTau));
  // Exact analytical integral of vzBuoy(t).  This is the integral of the
  // same clamped vertical wind used by EvalPlumeVel, not a second clamp.
  const double intBuoy = (this->buoyancyResidual * age +
      (this->buoyancySpeed - this->buoyancyResidual) * this->buoyancyTau *
      (1.0 - std::exp(-age / this->buoyancyTau))) * _buoyMod;
  const double verticalWind = std::max(0.0, _wind.Z());
  gz::math::Vector3d p = _wind * intWind;
  p.Z() = verticalWind * intWind + intBuoy;
  return p;
}

//////////////////////////////////////////////////
double FogLidarEffect::EvalBuoyancyMod(double _simT) const
{
  return std::max(0.35, 1.0 +
      0.22 * std::sin(0.73 * _simT + 0.4) +
      0.12 * std::sin(1.91 * _simT + 2.0));
}

//////////////////////////////////////////////////
double FogLidarEffect::EvalLateralWave(double _age, double _simT) const
{
  const double T = this->EffectivePlumeLifetime();
  const double frac = std::max(0.0, _age) / std::max(1e-3, T);
  const double env = this->meanderAmplitude * std::pow(frac, 1.2) *
      std::max(1.0, T * 0.35);
  return env * (0.6 * std::sin(0.55 * _simT - 0.9 * _age) +
                0.4 * std::sin(1.25 * _simT - 1.7 * _age + 1.3));
}

//////////////////////////////////////////////////
double FogLidarEffect::EvalVerticalWave(double _age, double _simT) const
{
  const double T = this->EffectivePlumeLifetime();
  const double frac = std::max(0.0, _age) / std::max(1e-3, T);
  const double env = this->meanderAmplitude * std::pow(frac, 1.2) *
      std::max(1.0, T * 0.35);
  return env * (0.55 * std::sin(0.83 * _simT - 1.15 * _age + 0.7) +
                0.25 * std::sin(1.70 * _simT - 0.60 * _age));
}

//////////////////////////////////////////////////
double FogLidarEffect::EvalAxialWave(double _age, double _simT) const
{
  const double T = this->EffectivePlumeLifetime();
  const double frac = std::max(0.0, _age) / std::max(1e-3, T);
  const double env = this->meanderAmplitude * std::pow(frac, 1.2) *
      std::max(1.0, T * 0.35);
  return 0.35 * env * std::sin(0.67 * _simT + 0.8 * _age + 2.1);
}

//////////////////////////////////////////////////
gz::math::Vector3d FogLidarEffect::EvalPlumeOffset(
    double _age, double _simT) const
{
  const double age = std::max(0.0, _age);
  const auto wind = this->EvalGustWind(_simT);
  auto p = this->EvalPlumePos(age, wind, this->EvalBuoyancyMod(_simT));
  const double hLen = std::hypot(wind.X(), wind.Y());
  const auto crossAxis = this->EvalCrossAxis(wind);
  // Fade every signed centerline wave near calm, not only the vertical one:
  // otherwise lateral/axial waves can reverse the chord at low nonzero wind.
  // Radial 3-D diffusion and density turbulence remain active in the column.
  const double meanderGain = (hLen * hLen) / (hLen * hLen + 1.0);
  p += crossAxis * (this->EvalLateralWave(age, _simT) * meanderGain);
  p.Z() += this->EvalVerticalWave(age, _simT) * meanderGain;
  // crossAxis is UnitZ x axial for every nonzero wind, and UnitY x UnitZ
  // is UnitX in the calm fallback. Deriving one from the other keeps the
  // frame orthonormal and continuous through the calm transition.
  const auto axial = crossAxis.Cross(gz::math::Vector3d::UnitZ).Normalized();
  p += axial * (this->EvalAxialWave(age, _simT) * meanderGain);
  return p;
}

//////////////////////////////////////////////////
gz::math::Vector3d FogLidarEffect::EvalPlumeVelocity(
    double _age, double _simT) const
{
  // Differentiate the actual shared offset, including the 3-D waves.  A
  // central difference is used away from the source and a forward difference
  // at age zero, so stage chords and lidar tangents cannot use different
  // trajectories.
  const double age = std::max(0.0, _age);
  const double eps = 0.04;
  const double a0 = std::max(0.0, age - eps);
  const double a1 = age + eps;
  return (this->EvalPlumeOffset(a1, _simT) -
      this->EvalPlumeOffset(a0, _simT)) / (a1 - a0);
}

//////////////////////////////////////////////////
double FogLidarEffect::EvalPlumeArcLength(double _age, double _simT) const
{
  const double age = std::max(0.0, _age);
  if (age <= 1e-6)
    return 0.0;
  constexpr int kSteps = 8;
  auto previous = this->EvalPlumeOffset(0.0, _simT);
  double length = 0.0;
  for (int i = 1; i <= kSteps; ++i)
  {
    const auto current = this->EvalPlumeOffset(age * i / kSteps, _simT);
    length += (current - previous).Length();
    previous = current;
  }
  return length;
}

//////////////////////////////////////////////////
gz::math::Vector3d FogLidarEffect::EvalPlumeRadii(
    double _age, double _arcLen) const
{
  const double age = std::max(0.0, _age);
  const double arcLen = std::max(0.0, _arcLen);
  const double r0Y = std::max(0.30, this->derivedHalfSize.Y());
  const double r0Z = std::max(0.30, this->derivedHalfSize.Z());
  const double expand = this->plumeSpread * std::pow(arcLen, 0.85) +
      this->turbulentDiffusion * std::pow(age, 0.75);
  // Axial diffusion is deliberately softer than radial diffusion.  It
  // overlaps neighboring puffs and prevents a beaded centerline while the
  // cross-wind and vertical radii produce the visible turbulent billows.
  const double rx = std::max(0.80, 0.10 * arcLen +
      this->axialDiffusion * std::pow(age, 0.75));
  return gz::math::Vector3d(rx, r0Y + expand,
      r0Z + this->verticalSpreadRatio * expand);
}

//////////////////////////////////////////////////
void FogLidarEffect::OnWindCmd(const gz::msgs::Vector3d &_msg)
{
  if (!std::isfinite(_msg.x()) || !std::isfinite(_msg.y()) ||
      !std::isfinite(_msg.z()))
  {
    gzerr << "[FogLidarEffect] ignoring non-finite wind command\n";
    return;
  }
  std::lock_guard<std::mutex> lock(this->mutex);
  this->userWindWorld.Set(_msg.x(), _msg.y(), _msg.z());
  this->windDirty = true;
  this->windCmdDirty = true;
  this->volumeDirty = true;
}

//////////////////////////////////////////////////
void FogLidarEffect::InitializeRosDemandNode(gz::sim::Entity _entity)
{
  if (!this->hasRosDemandStreams)
    return;

  // The Livox plugin uses the same process-wide context later during robot
  // spawning. Initialize it here only if needed, and never shut it down from
  // this plugin because other systems may still be using it.
  if (!rclcpp::ok())
  {
    int argc = 0;
    char **argv = nullptr;
    rclcpp::init(argc, argv);
  }
  this->rosDemandNode = std::make_shared<rclcpp::Node>(
      "fog_lidar_effect_demand_" + std::to_string(_entity));
}

//////////////////////////////////////////////////
void FogLidarEffect::UpdateStreamSubscriptions()
{
  if (!this->hasDemandDrivenStreams)
    return;

  const auto now = std::chrono::steady_clock::now();
  if (now < this->nextSubscriptionCheck)
    return;
  this->nextSubscriptionCheck = now + std::chrono::milliseconds(200);

  if (this->rosDemandNode && rclcpp::ok())
  {
    try
    {
      rclcpp::spin_some(this->rosDemandNode);
    }
    catch (const std::exception &_e)
    {
      // SIGINT/SIGTERM can invalidate the shared context between the check
      // and the call. Shutdown must not escape an exception through PreUpdate.
      if (rclcpp::ok())
        gzerr << "[FogLidarEffect] ROS demand spin failed: "
              << _e.what() << "\n";
    }
  }

  for (auto &cfg : this->streams)
  {
    StreamConfig *cfgPtr = cfg.get();
    if (!cfgPtr->demandDriven)
      continue;

    bool needed = false;
    if (!cfgPtr->demandRosTopic.empty())
    {
      // The output bridge stays permanently connected in this mode. ROS graph
      // demand therefore controls only the expensive raw input, avoiding
      // Gazebo's one-shot UDP registration for a newly lazy output route.
      try
      {
        needed = this->rosDemandNode && rclcpp::ok() &&
            this->rosDemandNode->count_subscribers(
                cfgPtr->demandRosTopic) > 0u;
      }
      catch (const std::exception &_e)
      {
        if (rclcpp::ok())
        {
          // Retain the previous state on a live-graph error and retry at the
          // next scheduled check instead of flapping the raw sensor input.
          gzerr << "[FogLidarEffect] ROS subscriber query failed for ["
                << cfgPtr->demandRosTopic << "]: " << _e.what()
                << "; retaining previous input state\n";
          continue;
        }
        // The context was shut down concurrently with the query. Disconnect
        // the raw input normally; do not terminate the simulation process.
        needed = false;
      }
    }
    else
    {
      // Generic GZ-only opt-in for configurations without a ROS demand topic.
      needed = cfgPtr->pub.HasConnections();
    }
    {
      std::lock_guard<std::mutex> lock(cfgPtr->mtx);
      if (needed == cfgPtr->inputActive)
        continue;
      cfgPtr->inputActive = needed;
      cfgPtr->hasPending = false;
      cfgPtr->pendingScan.reset();
      cfgPtr->pendingCloud.reset();
      cfgPtr->pendingImage.reset();
    }

    // Unsubscribe outside cfg.mtx: transport may wait for an in-flight
    // callback which itself needs that mutex. Move assignment is only used
    // with an invalid handle, so it cannot orphan an older subscription.
    cfgPtr->subscriber.Unsubscribe();
    if (!needed)
    {
      gzmsg << "[FogLidarEffect] demand input disconnected ["
            << cfgPtr->input << "]\n";
      continue;
    }

    if (cfgPtr->type == StreamConfig::Type::kScan)
    {
      std::function<void(const gz::msgs::LaserScan &)> cb =
          [this, cfgPtr](const gz::msgs::LaserScan &_msg)
          { this->OnScan(_msg, *cfgPtr); };
      cfgPtr->subscriber = this->node.CreateSubscriber(cfgPtr->input, cb);
    }
    else if (cfgPtr->type == StreamConfig::Type::kImage)
    {
      std::function<void(const gz::msgs::Image &)> cb =
          [this, cfgPtr](const gz::msgs::Image &_msg)
          { this->OnImage(_msg, *cfgPtr); };
      cfgPtr->subscriber = this->node.CreateSubscriber(cfgPtr->input, cb);
    }
    else
    {
      std::function<void(const gz::msgs::PointCloudPacked &)> cb =
          [this, cfgPtr](const gz::msgs::PointCloudPacked &_msg)
          { this->OnCloud(_msg, *cfgPtr); };
      cfgPtr->subscriber = this->node.CreateSubscriber(cfgPtr->input, cb);
    }

    if (!cfgPtr->subscriber.Valid())
    {
      std::lock_guard<std::mutex> lock(cfgPtr->mtx);
      cfgPtr->inputActive = false;
      cfgPtr->hasPending = false;
      cfgPtr->pendingScan.reset();
      cfgPtr->pendingCloud.reset();
      cfgPtr->pendingImage.reset();
      gzerr << "[FogLidarEffect] failed to create demand input ["
            << cfgPtr->input << "]\n";
      continue;
    }
    gzmsg << "[FogLidarEffect] demand input connected ["
          << cfgPtr->input << "]\n";
  }
}

//////////////////////////////////////////////////
void FogLidarEffect::PreUpdate(
    const gz::sim::UpdateInfo &_info,
    gz::sim::EntityComponentManager &_ecm)
{
  this->UpdateStreamSubscriptions();
  std::lock_guard<std::mutex> lock(this->mutex);

  // Read every authored emitter before writing any pose.  In particular,
  // the primary pose is the fixed fire-source anchor, not a previously
  // steered pose from an earlier simulation iteration.
  if (!this->initialStateRead)
  {
    bool allResolved = true;
    for (std::size_t i = 0; i < this->stages.size(); ++i)
    {
      auto &stage = this->stages[i];
      stage->linkEntity = _ecm.EntityByComponents(
          gz::sim::components::Name(stage->linkName),
          gz::sim::components::ParentEntity(this->modelEntity));
      if (stage->linkEntity == gz::sim::kNullEntity)
      {
        allResolved = false;
        break;
      }
      const auto linkPoseComp =
          _ecm.Component<gz::sim::components::Pose>(stage->linkEntity);
      if (linkPoseComp)
        stage->authoredPose = linkPoseComp->Data();
      stage->emitterEntity = _ecm.EntityByComponents(
          gz::sim::components::Name(stage->emitterName),
          gz::sim::components::ParentEntity(stage->linkEntity));
      const auto emitterComp = stage->emitterEntity == gz::sim::kNullEntity
          ? nullptr
          : _ecm.Component<gz::sim::components::ParticleEmitter>(
              stage->emitterEntity);
      if (!emitterComp)
      {
        allResolved = false;
        break;
      }
      const auto &pe = emitterComp->Data();
      stage->authoredRate = pe.rate().data();
      stage->authoredSize = gz::math::Vector3d(
          pe.size().x(), pe.size().y(), pe.size().z());
      stage->authoredParticleSize = gz::math::Vector3d(
          pe.particle_size().x(), pe.particle_size().y(),
          pe.particle_size().z());
      stage->authoredLifetime = std::max(0.1,
          static_cast<double>(pe.lifetime().data()));
      stage->authoredScaleRate = pe.scale_rate().data();
      stage->emitting = pe.emitting().data();
      if (i == 0)
      {
        this->fogLinkEntity = stage->linkEntity;
        this->fogLinkAuthoredPose = stage->authoredPose;
        if (!this->emittingCmdReceived)
          this->emitting = stage->emitting;
        // A command can arrive while the render scene is still being
        // created.  Do not overwrite such a live preset with stale SDF data.
        if (!this->emitterParamsCmdReceived)
        {
          this->emitterRate = stage->authoredRate;
          this->emitterSize = stage->authoredSize;
          this->emitterParticleSize = stage->authoredParticleSize;
          this->emitterLifetime = stage->authoredLifetime;
          this->emitterMinVelocity = pe.min_velocity().data();
          this->emitterMaxVelocity = pe.max_velocity().data();
          this->emitterScaleRate = stage->authoredScaleRate;
        }
      }
    }
    if (!allResolved)
      return;  // retry next iteration

    const auto &primary = this->stages.front();
    this->authoredEmitterLifetime = primary->authoredLifetime;
    for (std::size_t i = 1; i < this->stages.size(); ++i)
    {
      auto &stage = this->stages[i];
      stage->rateScale = primary->authoredRate > 1e-6
          ? stage->authoredRate / primary->authoredRate : 1.0;
      stage->particleSizeScale =
          primary->authoredParticleSize.X() > 1e-6
          ? stage->authoredParticleSize.X() /
              primary->authoredParticleSize.X() : 1.0;
      stage->scaleRateScale = std::abs(primary->authoredScaleRate) > 1e-6
          ? stage->authoredScaleRate / primary->authoredScaleRate : 1.0;
      stage->lifetimeScale = stage->authoredLifetime /
          std::max(0.1, primary->authoredLifetime);
      stage->paramsDirty = true;
    }
    this->initialStateRead = true;
    this->volumeDirty = true;
    this->UpdateDerivedParams();
    gzmsg << "[FogLidarEffect] initial state from ECM: emitting="
          << this->emitting << " rate=" << this->emitterRate
          << " size=" << this->emitterSize
          << " lifetime=" << this->emitterLifetime
          << " visual stages=" << this->stages.size()
          << " source pose=" << this->fogLinkAuthoredPose << "\n";
  }

  // Smoothly slew effectiveWindWorld toward userWindWorld so wind changes
  // bend the plume organically instead of snapping in a single frame.
  const double stepDt =
      std::min(0.25, std::max(0.0,
          std::chrono::duration<double>(_info.dt).count()));
  if (!_info.paused && stepDt > 0.0)
  {
    const double alpha = 1.0 - std::exp(-stepDt / this->windSlewTau);
    this->effectiveWindWorld +=
        (this->userWindWorld - this->effectiveWindWorld) * alpha;
  }

  const double simT =
      std::chrono::duration<double>(_info.simTime).count();
  const double T = this->EffectivePlumeLifetime();
  const bool periodic = simT - this->lastSteerTime >= this->meanderPeriod;
  // Detect model motion on every iteration, including while paused.  A pure
  // model yaw must counter-rotate the local stage poses immediately; waiting
  // for the next periodic steer would leave the world-space plume attached
  // to the old model frame in the meantime.
  const auto modelPose = gz::sim::worldPose(this->modelEntity, _ecm);
  const bool modelPoseChanged = !this->hasLastSteerModelPose ||
      (modelPose.Pos() - this->lastSteerModelPose.Pos()).Length() > 1e-6 ||
      std::abs(modelPose.Rot().Dot(this->lastSteerModelPose.Rot())) <
          1.0 - 1e-8;
  const bool steer = this->windDirty || this->poseResyncNeeded || periodic ||
      modelPoseChanged;
  if (steer)
  {
    const bool forcePoseSync = this->poseResyncNeeded ||
        this->lastSteerTime < 0.0;
    this->poseResyncNeeded = false;
    this->windDirty = false;
    this->lastSteerTime = simT;

    const auto modelRotInv = modelPose.Rot().Inverse();
    const auto sourceWorld =
        (modelPose * this->fogLinkAuthoredPose *
         gz::math::Pose3d(this->boxOffset,
             gz::math::Quaterniond::Identity)).Pos();

    // Each stage starts at the same analytical offset used by the lidar
    // volume and points along the chord to the next offset.  Existing Ogre
    // particles keep their world-space velocity; moving a link only affects
    // newly emitted particles, which is exactly the desired puff history.
    for (auto &stagePtr : this->stages)
    {
      auto &stage = *stagePtr;
      const double age0 = stage.ageBegin * T;
      const double age1 = stage.ageEnd * T;
      const auto offset0 = this->EvalPlumeOffset(age0, simT);
      const auto offset1 = this->EvalPlumeOffset(age1, simT);
      auto direction = offset1 - offset0;
      if (direction.Length() < 1e-6)
        direction = this->EvalPlumeVelocity(age0, simT);
      if (direction.Length() < 1e-6)
        continue;
      direction.Normalize();
      const auto worldPosition = sourceWorld + offset0;
      bool update = forcePoseSync || modelPoseChanged || !stage.hasLastPose;
      if (!update)
      {
        const double dot = std::max(-1.0, std::min(1.0,
            direction.Dot(stage.lastDirection)));
        update = std::acos(dot) > 0.005 ||
            (worldPosition - stage.lastPosition).Length() > 0.015;
      }
      if (!update)
        continue;
      auto poseComp =
          _ecm.Component<gz::sim::components::Pose>(stage.linkEntity);
      if (!poseComp)
        continue;
      poseComp->Data().Pos() =
          modelRotInv.RotateVector(worldPosition - modelPose.Pos());
      poseComp->Data().Rot() = RotationFromXTo(
          modelRotInv.RotateVector(direction));
      _ecm.SetChanged(stage.linkEntity,
          gz::sim::components::Pose::typeId,
          gz::sim::ComponentState::OneTimeChange);
      stage.lastDirection = direction;
      stage.lastPosition = worldPosition;
      stage.hasLastPose = true;
    }
    this->lastSteerModelPose = modelPose;
    this->hasLastSteerModelPose = true;
  }

  // Command publication is separate from pose steering so a steady wind
  // still receives the initial secondary-emitter configuration.
  this->UpdateStageCommands(simT, T);
}

//////////////////////////////////////////////////
void FogLidarEffect::MirrorPrimaryParams(unsigned int _fields)
{
  // The primary topic is the sole public preset interface. Secondary
  // stages retain their authored ratios and receive only the fields that
  // actually changed; particle_size is never included for a rate-only update.
  for (std::size_t i = 1; i < this->stages.size(); ++i)
    this->stages[i]->dirtyFields |= _fields;
}

//////////////////////////////////////////////////
void FogLidarEffect::UpdateStageCommands(double _simT, double _plumeLifetime)
{
  if (!this->initialStateRead || this->stages.empty())
    return;

  const double T = std::max(0.5, _plumeLifetime);
  const bool plumeEngaged = this->emitting || this->activeMaxAge > 0.0;
  const bool routineDue = plumeEngaged &&
      (this->lastStageCommandTime < 0.0 ||
       _simT - this->lastStageCommandTime >= 0.20);
  bool publishedRoutine = false;

  for (std::size_t i = 0; i < this->stages.size(); ++i)
  {
    auto &stage = *this->stages[i];
    const double age0 = stage.ageBegin * T;
    const double age1 = stage.ageEnd * T;
    const double duration = std::max(0.05, age1 - age0);
    const auto offset0 = this->EvalPlumeOffset(age0, _simT);
    const auto offset1 = this->EvalPlumeOffset(age1, _simT);
    const double chord = (offset1 - offset0).Length();
    const double speed = std::max(0.05, chord / duration);
    const double minSpeed = speed * 0.85;
    const double maxSpeed = speed * 1.15;

    // Follow the same growing/detaching age window as the analytical
    // volume. Once the tail reaches a stage's source age, stop injecting
    // new puffs there; already emitted puffs finish their short native
    // lifetimes while the analytical tail continues downwind.
    const bool tailPassedSource = i == 0
        ? this->activeMinAge > 1e-3
        : this->activeMinAge >= age0;
    const bool stageEmitting = plumeEngaged &&
        this->activeMaxAge + 1e-3 >= age0 && !tailPassedSource;
    const bool emittingChanged = stageEmitting != stage.lastEmitting;
    const bool speedChanged = !stage.hasLastSpeed ||
        std::abs(speed - stage.lastSpeed) > 0.035;

    if (i == 0)
    {
      // Never echo rate/size/particle_size back to the public primary
      // topic: doing so would feed OnEmitterCmd and could recreate Ogre's
      // particle system.  The native primary emitter already received the
      // user's command; only its straight-line segment velocity is ours.
      stage.paramsDirty = false;
      stage.dirtyFields = 0;
      if (speedChanged || emittingChanged || this->windCmdDirty)
      {
        gz::msgs::ParticleEmitter cmd;
        cmd.set_name(stage.emitterName);
        cmd.mutable_min_velocity()->set_data(minSpeed);
        cmd.mutable_max_velocity()->set_data(maxSpeed);
        stage.cmdPub.Publish(cmd);
        stage.lastSpeed = speed;
        stage.hasLastSpeed = true;
        stage.lastEmitting = stageEmitting;
        publishedRoutine = true;
      }
      continue;
    }

    const unsigned int dirtyFields = stage.paramsDirty
        ? kAllEmitterFields : stage.dirtyFields;
    const bool paramsChanged = dirtyFields != 0;
    if (!paramsChanged && !routineDue && !emittingChanged && !speedChanged)
      continue;

    // Arc length and radii are needed only for a command that will actually
    // be published, not for every skipped periodic iteration.
    const double midAge = 0.5 * (age0 + age1);
    const double arc = this->EvalPlumeArcLength(midAge, _simT);
    const auto radii = this->EvalPlumeRadii(midAge, arc);
    const double axialSize = std::max(0.40,
        std::min(2.0 * radii.X(), chord * 0.45));
    const double sizeX = 2.0 * radii.Y();
    const double sizeY = 2.0 * radii.Z();

    gz::msgs::ParticleEmitter cmd;
    cmd.set_name(stage.emitterName);
    cmd.mutable_min_velocity()->set_data(minSpeed);
    cmd.mutable_max_velocity()->set_data(maxSpeed);
    // Size is safe to update routinely and also covers kEmitterSizeField.
    cmd.mutable_size()->set_x(sizeX);
    cmd.mutable_size()->set_y(sizeY);
    cmd.mutable_size()->set_z(axialSize);
    if (stage.paramsDirty || emittingChanged)
      cmd.mutable_emitting()->set_data(stageEmitting);
    if (dirtyFields & kEmitterRateField)
    {
      cmd.mutable_rate()->set_data(
          std::max(0.0, this->emitterRate * stage.rateScale));
    }
    if (dirtyFields & kEmitterLifetimeField)
    {
      cmd.mutable_lifetime()->set_data(
          std::max(0.1, this->emitterLifetime * stage.lifetimeScale));
    }
    if (dirtyFields & kEmitterScaleRateField)
    {
      cmd.mutable_scale_rate()->set_data(
          std::max(0.0, this->emitterScaleRate * stage.scaleRateScale));
    }
    if (dirtyFields & kEmitterParticleSizeField)
    {
      // particle_size marks the Ogre emitter dirty and recreates its
      // particle system. Send it for initial configuration or when the
      // primary command explicitly changes that field, never for rate-only
      // or periodic updates.
      const auto particle = this->emitterParticleSize * stage.particleSizeScale;
      cmd.mutable_particle_size()->set_x(particle.X());
      cmd.mutable_particle_size()->set_y(particle.Y());
      cmd.mutable_particle_size()->set_z(particle.Z());
    }
    stage.paramsDirty = false;
    stage.dirtyFields = 0;
    stage.cmdPub.Publish(cmd);
    stage.lastSpeed = speed;
    stage.hasLastSpeed = true;
    stage.lastEmitting = stageEmitting;
    publishedRoutine = true;
  }
  if (publishedRoutine)
    this->lastStageCommandTime = _simT;
  this->windCmdDirty = false;
}

//////////////////////////////////////////////////
void FogLidarEffect::PostUpdate(
    const gz::sim::UpdateInfo &_info,
    const gz::sim::EntityComponentManager &_ecm)
{
  std::lock_guard<std::mutex> lock(this->mutex);

  const double simT =
      std::chrono::duration<double>(_info.simTime).count();
  double dt = 0.0;
  if (this->hasPostSimT && !_info.paused)
    dt = std::min(0.25, std::max(0.0, simT - this->prevPostSimT));
  this->prevPostSimT = simT;
  this->hasPostSimT = true;

  const double T = this->EffectivePlumeLifetime();

  // Transient plume growth and downwind detachment/dissipation.
  if (this->emitting)
  {
    this->activeMinAge = 0.0;
    this->activeMaxAge = std::min(T, this->activeMaxAge + dt);
  }
  else if (this->activeMaxAge > this->activeMinAge)
  {
    this->activeMinAge = std::min(this->activeMaxAge, this->activeMinAge + dt);
    if (this->activeMinAge >= this->activeMaxAge - 1e-4)
    {
      this->activeMinAge = 0.0;
      this->activeMaxAge = 0.0;
    }
  }
  const bool plumeActive = (this->activeMaxAge > this->activeMinAge + 0.05);
  const bool plumeActiveChanged = (plumeActive != this->lastPlumeActive);
  this->lastPlumeActive = plumeActive;

  if (plumeActive)
  {
    const auto modelPose = gz::sim::worldPose(this->modelEntity, _ecm);
    const bool modelPoseChanged = !this->hasLastVolume ||
        (modelPose.Pos() - this->lastVolumeModelPose.Pos()).Length() > 1e-6 ||
        std::abs(modelPose.Rot().Dot(this->lastVolumeModelPose.Rot())) <
            1.0 - 1e-8;
    const bool shouldRebuildVolume = this->volumeDirty || !this->hasLastVolume ||
        plumeActiveChanged || modelPoseChanged ||
        (simT - this->lastVolumeUpdateSimT >= 0.05);
    if (shouldRebuildVolume)
    {
      this->volumeDirty = false;
      this->hasLastVolume = true;
      this->lastVolumeUpdateSimT = simT;
      this->lastVolumeModelPose = modelPose;
    // Anchor the lidar plume strictly at the static fire source in world
    // frame (NOT using the meandered fog_link orientation, which previously
    // caused the entire lidar cone to pivot wildly around its midpoint).
    const gz::math::Vector3d fireOriginWorld =
        (modelPose * this->fogLinkAuthoredPose *
         gz::math::Pose3d(this->boxOffset, gz::math::Quaterniond::Identity)).Pos();

    const gz::math::Vector3d gustWind = this->EvalGustWind(simT);
    const double buoyMod = this->EvalBuoyancyMod(simT);

    // Base source radii & calibrated core extinction from emitter params.
    // h0.Y() is cross-wind half-width (size.x), h0.Z() is vertical half-height
    // (size.y) per Ogre AreaEmitter axis mapping in UpdateDerivedParams.
    const auto &h0 = this->derivedHalfSize;
    const double r0Y = std::max(0.3, h0.Y());
    const double r0Z = std::max(0.3, h0.Z());
    const double r0Eq = std::sqrt(r0Y * r0Z);
    const double p0 = std::max(0.1, std::max({this->emitterParticleSize.X(),
                                              this->emitterParticleSize.Y(),
                                              this->emitterParticleSize.Z()}));
    const double v0 = std::max(0.6,
        this->EvalPlumeVel(0.0, gustWind, buoyMod).Length());
    const double sigmaBase = this->sigmaScale * this->emitterRate * p0 * p0 /
        (v0 * GZ_PI * r0Y * r0Z);

    // Sample the bent-over trajectory at N nodes across age [0, T].
    constexpr int kN = FogVolume::kPlumeNodes;
    std::array<gz::math::Vector3d, kN> posWorld;
    std::array<double, kN> nodeRx{};
    std::array<double, kN> nodeRy{};
    std::array<double, kN> nodeRz{};
    std::array<double, kN> nodeSig{};

    for (int k = 0; k < kN; ++k)
    {
      const double age = T * static_cast<double>(k) / (kN - 1);
      const gz::math::Vector3d pWorld = fireOriginWorld +
          this->EvalPlumeOffset(age, simT);
      posWorld[k] = pWorld;
      const double arcLen = this->EvalPlumeArcLength(age, simT);

      const auto radii = this->EvalPlumeRadii(age, arcLen);
      const double rx = radii.X();
      const double ry = radii.Y();
      const double rz = radii.Z();
      nodeRx[k] = rx;
      nodeRy[k] = ry;
      nodeRz[k] = rz;

      const double vk = std::max(0.5,
          this->EvalPlumeVelocity(age, simT).Length());
      const double geomDil = std::pow(r0Eq / std::sqrt(ry * rz), 1.30);
      const double velDil = std::pow(v0 / vk, 0.45);
      const double ageFade = std::exp(-0.5 * this->axialDilution * age /
          std::max(1e-3, T));

      // Smooth 0.6 s transient front/tail gating against [activeMinAge, activeMaxAge].
      double gate = 1.0;
      if (this->activeMaxAge < T)
      {
        const double front = std::min(1.0, std::max(0.0,
            (this->activeMaxAge - age) / 0.6));
        gate *= front * front * (3.0 - 2.0 * front);
      }
      if (this->activeMinAge > 0.0)
      {
        const double tail = std::min(1.0, std::max(0.0,
            (age - this->activeMinAge) / 0.6));
        gate *= tail * tail * (3.0 - 2.0 * tail);
      }
      nodeSig[k] = sigmaBase * geomDil * velDil * ageFade * gate;
    }

    // Construct a chord-aligned broad-phase frame. The density lookup remains
    // O(1) in chord X, while each node below carries its own local tangent and
    // cross-wind normal for the actual 3-D cross-section.
    gz::math::Vector3d chordVec = posWorld[kN - 1] - posWorld[0];
    double chordLen = chordVec.Length();
    gz::math::Vector3d uChord(0.0, 0.0, 1.0);
    if (chordLen > 1e-4)
      uChord = chordVec / chordLen;
    else
      chordLen = 1e-4;

    gz::math::Vector3d eY = gz::math::Vector3d::UnitZ.Cross(uChord);
    if (eY.Length() < 1e-3)
      eY = gz::math::Vector3d::UnitY;
    else
      eY.Normalize();
    const gz::math::Vector3d eZ = uChord.Cross(eY).Normalized();

    const gz::math::Matrix3d rotChord(
        uChord.X(), eY.X(), eZ.X(),
        uChord.Y(), eY.Y(), eZ.Y(),
        uChord.Z(), eY.Z(), eZ.Z());
    const gz::math::Quaterniond qChord(rotChord);
    const gz::math::Matrix3d invRotChord = rotChord.Transposed();

    // Project nodes into the chord frame (origin at fireOriginWorld) and
    // resample uniformly in chord X. Small wave-induced reversals are clamped
    // only for the lookup parameter; the unclamped 3-D centers and local
    // frames retain the actual curved geometry.
    std::array<double, kN> projX{};
    std::array<double, kN> projY{};
    std::array<double, kN> projZ{};
    for (int k = 0; k < kN; ++k)
    {
      const gz::math::Vector3d d = invRotChord * (posWorld[k] - posWorld[0]);
      projX[k] = (k == 0) ? 0.0 : std::max(projX[k - 1], d.X());
      projY[k] = d.Y();
      projZ[k] = d.Z();
    }
    const double maxChordX = std::max(1e-4, projX[kN - 1]);

    FogVolume volume;
    volume.plumeShape = true;
    volume.plumeChordLength = maxChordX;
    volume.coreFraction = this->coreFraction;
    volume.backscatterIntensity = this->backscatterIntensity;
    volume.minTransmission = this->minTransmission;
    volume.sigmaMax = sigmaBase;

    std::array<gz::math::Vector3d, kN> centers;
    int src = 0;
    for (int i = 0; i < kN; ++i)
    {
      const double u = maxChordX * static_cast<double>(i) / (kN - 1);
      while (src + 1 < kN - 1 && projX[src + 1] < u)
        ++src;
      const double dx = projX[src + 1] - projX[src];
      const double f = dx > 1e-9
          ? std::min(1.0, std::max(0.0, (u - projX[src]) / dx))
          : 0.0;
      const double cy = projY[src] + (projY[src + 1] - projY[src]) * f;
      const double cz = projZ[src] + (projZ[src + 1] - projZ[src]) * f;
      const double rx = nodeRx[src] + (nodeRx[src + 1] - nodeRx[src]) * f;
      const double ry = nodeRy[src] + (nodeRy[src + 1] - nodeRy[src]) * f;
      const double rz = nodeRz[src] + (nodeRz[src + 1] - nodeRz[src]) * f;
      const double sig = nodeSig[src] + (nodeSig[src + 1] - nodeSig[src]) * f;

      centers[i] = gz::math::Vector3d(u, cy, cz);
      volume.plumeCenterY[i] = cy;
      volume.plumeCenterZ[i] = cz;
      volume.plumeRadiusX[i] = std::max(0.05, rx);
      volume.plumeRadiusY[i] = std::max(0.05, ry);
      volume.plumeRadiusZ[i] = std::max(0.05, rz);
      volume.plumeSigma[i] = sig;
    }

    // Build local tangent/normal frames from neighboring resampled centers.
    // normalZ is reconstructed as tangent x normalY in SigmaAt, avoiding a
    // third interpolated vector and keeping the per-ray work bounded.
    double maxSegmentLength = 0.0;
    for (int i = 0; i < kN; ++i)
    {
      const auto &previous = centers[std::max(0, i - 1)];
      const auto &next = centers[std::min(kN - 1, i + 1)];
      auto tangent = next - previous;
      if (tangent.Length() < 1e-6)
        tangent = gz::math::Vector3d::UnitX;
      tangent.Normalize();
      auto normalY = gz::math::Vector3d::UnitY -
          tangent * gz::math::Vector3d::UnitY.Dot(tangent);
      if (normalY.Length() < 1e-4)
      {
        normalY = gz::math::Vector3d::UnitZ -
            tangent * gz::math::Vector3d::UnitZ.Dot(tangent);
      }
      if (normalY.Length() < 1e-4)
      {
        normalY = gz::math::Vector3d::UnitX -
            tangent * gz::math::Vector3d::UnitX.Dot(tangent);
      }
      normalY.Normalize();
      volume.plumeTangent[i] = tangent;
      volume.plumeNormalY[i] = normalY;
      const auto normalZ = tangent.Cross(normalY).Normalized();
      const double rx = volume.plumeRadiusX[i];
      const double ry = volume.plumeRadiusY[i];
      const double rz = volume.plumeRadiusZ[i];
      const double irx = 1.0 / (rx * rx);
      const double iry = 1.0 / (ry * ry);
      const double irz = 1.0 / (rz * rz);
      auto &q = volume.plumeQuadratic[i];
      q[0] = tangent.X() * tangent.X() * irx +
          normalY.X() * normalY.X() * iry + normalZ.X() * normalZ.X() * irz;
      q[1] = tangent.X() * tangent.Y() * irx +
          normalY.X() * normalY.Y() * iry + normalZ.X() * normalZ.Y() * irz;
      q[2] = tangent.X() * tangent.Z() * irx +
          normalY.X() * normalY.Z() * iry + normalZ.X() * normalZ.Z() * irz;
      q[3] = tangent.Y() * tangent.Y() * irx +
          normalY.Y() * normalY.Y() * iry + normalZ.Y() * normalZ.Y() * irz;
      q[4] = tangent.Y() * tangent.Z() * irx +
          normalY.Y() * normalY.Z() * iry + normalZ.Y() * normalZ.Z() * irz;
      q[5] = tangent.Z() * tangent.Z() * irx +
          normalY.Z() * normalY.Z() * iry + normalZ.Z() * normalZ.Z() * irz;
      if (i > 0)
        maxSegmentLength = std::max(maxSegmentLength,
            (centers[i] - centers[i - 1]).Length());
    }

    // Bound the tilted ellipsoids, not just their horizontal projections.
    // The small segment pad covers interpolation between adjacent nodes.
    double minX = std::numeric_limits<double>::max();
    double maxX = std::numeric_limits<double>::lowest();
    double minY = std::numeric_limits<double>::max();
    double maxY = std::numeric_limits<double>::lowest();
    double minZ = std::numeric_limits<double>::max();
    double maxZ = std::numeric_limits<double>::lowest();
    const double pad = 0.15 * maxSegmentLength;
    for (int i = 0; i < kN; ++i)
    {
      const auto &t = volume.plumeTangent[i];
      const auto &ny = volume.plumeNormalY[i];
      const auto nz = t.Cross(ny).Normalized();
      const double rx = volume.plumeRadiusX[i];
      const double ry = volume.plumeRadiusY[i];
      const double rz = volume.plumeRadiusZ[i];
      const double ex = std::sqrt(std::pow(rx * t.X(), 2) +
          std::pow(ry * ny.X(), 2) + std::pow(rz * nz.X(), 2)) + pad;
      const double ey = std::sqrt(std::pow(rx * t.Y(), 2) +
          std::pow(ry * ny.Y(), 2) + std::pow(rz * nz.Y(), 2)) + pad;
      const double ez = std::sqrt(std::pow(rx * t.Z(), 2) +
          std::pow(ry * ny.Z(), 2) + std::pow(rz * nz.Z(), 2)) + pad;
      const auto &c = centers[i];
      minX = std::min(minX, c.X() - ex);
      maxX = std::max(maxX, c.X() + ex);
      minY = std::min(minY, c.Y() - ey);
      maxY = std::max(maxY, c.Y() + ey);
      minZ = std::min(minZ, c.Z() - ez);
      maxZ = std::max(maxZ, c.Z() + ez);
    }

    const double midX = 0.5 * (minX + maxX);
    const double midY = 0.5 * (minY + maxY);
    const double midZ = 0.5 * (minZ + maxZ);
    volume.plumeOriginX = -midX;
    volume.halfSize = gz::math::Vector3d(
        std::max(0.1, 0.5 * (maxX - minX)),
        std::max(0.1, 0.5 * (maxY - minY)),
        std::max(0.1, 0.5 * (maxZ - minZ)));
    // Shift centers relative to the AABB midpoint in Y/Z. Center X is
    // reconstructed as u + plumeOriginX in SigmaAt.
    for (int i = 0; i < kN; ++i)
    {
      volume.plumeCenterY[i] -= midY;
      volume.plumeCenterZ[i] -= midZ;
    }
    volume.pose = gz::math::Pose3d(
        posWorld[0] + rotChord * gz::math::Vector3d(midX, midY, midZ),
        qChord);

    // Turbulence: advect the 2-octave patch pattern with the effective wind
    // plus gentle buoyant drift and slow density breathing.
    const gz::math::Vector3d totalWind = this->windWorld + gustWind +
        gz::math::Vector3d(0.0, 0.0, this->buoyancyResidual + 0.35 * this->buoyancySpeed);
    volume.turbulence = this->turbulence;
    volume.noiseScale = this->noiseScale;
    volume.coherentSmoke = this->coherentSmoke;
    volume.coherentTauThreshold = this->coherentTauThreshold;
    const gz::math::Vector3d windLocal = invRotChord * totalWind;
    volume.noiseOffset =
        windLocal * (simT / std::max(1e-6, this->noiseScale));
    volume.densityMod =
        1.0 + 0.22 * std::sin(0.65 * simT) + 0.12 * std::sin(1.55 * simT + 1.7);

    this->fog.SetVolume(volume);
    this->fog.SetActive(true);
    }
  }
  else
  {
    this->hasLastVolume = false;
    this->fog.SetActive(false);
  }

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

  // --- Fire source + wind/stage velocity commands (throttled) ---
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
    cmd.set_range(20.0f);
    cmd.set_cast_shadows(false);
    cmd.set_intensity(static_cast<float>(_intensity));
    cmd.set_is_light_off(_off);
    return cmd;
  };

  // Fire emitter on/off mirrors the fog emitter state (immediate state
  // transitions; 1 Hz emitting:true keepalive so a late-joining GUI always
  // picks up the flames; 5 Hz flicker throttle while lit).
  const bool fireStateChanged = this->emitting != this->lastFireEmitting;
  const bool fireEmitKeepaliveDue = this->emitting &&
      (this->lastFireEmitKeepaliveTime < 0.0 ||
       simT < this->lastFireEmitKeepaliveTime ||
       simT - this->lastFireEmitKeepaliveTime >= 1.0);
  if (this->fireDirty || fireStateChanged || fireEmitKeepaliveDue ||
      simT - this->lastFirePublishTime >= 0.2)
  {
    if (this->fireDirty || fireStateChanged)
    {
      this->lastFirePublishTime = simT;
      this->lastFireEmitKeepaliveTime = simT;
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
    else if (fireEmitKeepaliveDue && this->fireCmdPub)
    {
      this->lastFireEmitKeepaliveTime = simT;
      gz::msgs::ParticleEmitter cmd;
      cmd.set_name(this->fireEmitterName);
      cmd.mutable_emitting()->set_data(true);
      this->fireCmdPub.Publish(cmd);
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

  // Visual stage velocity and secondary-emitter commands are published from
  // PreUpdate by UpdateStageCommands, using the same trajectory as this
  // analytical volume.  No separate single-emitter steering command remains.
}

//////////////////////////////////////////////////
void FogLidarEffect::OnEmitterCmd(const gz::msgs::ParticleEmitter &_msg)
{
  std::lock_guard<std::mutex> lock(this->mutex);
  unsigned int changedFields = 0;

  // Only update the on/off state when the command actually carries the
  // emitting field. Repeated emitting:true messages must NOT reset the
  // expanding plume front.
  if (_msg.has_emitting())
  {
    const bool newEmitting = _msg.emitting().data();
    this->emittingCmdReceived = true;
    if (newEmitting != this->emitting)
    {
      this->emitting = newEmitting;
      this->fireDirty = true;  // the fire source follows the fog state
      this->poseResyncNeeded = true;  // sync all stages after scene changes
    }
  }

  // Track only finite, physically usable emitter parameters. Invalid fields
  // are rejected independently so one bad value cannot poison the plume.
  if (_msg.has_rate())
  {
    const double value = _msg.rate().data();
    if (std::isfinite(value) && value >= 0.0)
    {
      this->emitterRate = value;
      changedFields |= kEmitterRateField;
    }
    else
      gzerr << "[FogLidarEffect] ignoring invalid emitter rate\n";
  }
  if (_msg.has_size())
  {
    const gz::math::Vector3d value(
        _msg.size().x(), _msg.size().y(), _msg.size().z());
    if (std::isfinite(value.X()) && std::isfinite(value.Y()) &&
        std::isfinite(value.Z()) && value.X() >= 0.0 &&
        value.Y() >= 0.0 && value.Z() >= 0.0)
    {
      this->emitterSize = value;
      changedFields |= kEmitterSizeField;
    }
    else
      gzerr << "[FogLidarEffect] ignoring invalid emitter size\n";
  }
  if (_msg.has_particle_size())
  {
    const gz::math::Vector3d value(
        _msg.particle_size().x(), _msg.particle_size().y(),
        _msg.particle_size().z());
    if (std::isfinite(value.X()) && std::isfinite(value.Y()) &&
        std::isfinite(value.Z()) && value.X() >= 0.0 &&
        value.Y() >= 0.0 && value.Z() >= 0.0)
    {
      this->emitterParticleSize = value;
      changedFields |= kEmitterParticleSizeField;
    }
    else
      gzerr << "[FogLidarEffect] ignoring invalid particle size\n";
  }
  if (_msg.has_lifetime())
  {
    const double value = _msg.lifetime().data();
    if (std::isfinite(value) && value > 0.0)
    {
      this->emitterLifetime = value;
      changedFields |= kEmitterLifetimeField;
    }
    else
      gzerr << "[FogLidarEffect] ignoring invalid emitter lifetime\n";
  }
  if (_msg.has_scale_rate())
  {
    const double value = _msg.scale_rate().data();
    if (std::isfinite(value) && value >= 0.0)
    {
      this->emitterScaleRate = value;
      changedFields |= kEmitterScaleRateField;
    }
    else
      gzerr << "[FogLidarEffect] ignoring invalid emitter scale rate\n";
  }
  if (changedFields != 0)
  {
    this->emitterParamsCmdReceived = true;
    this->volumeDirty = true;
    this->UpdateDerivedParams();
    this->MirrorPrimaryParams(changedFields);
  }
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
    if (_cfg.demandDriven && !_cfg.inputActive)
      return;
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

  const bool applyFog = active && havePose;
  // Pass-through when fog is off and realistic intensity is not requested.
  if (!applyFog && !_cfg.realisticIntensity)
  {
    _cfg.pub.Publish(_msg);
    return;
  }

  FogModel model;
  if (applyFog)
  {
    vol.realisticSmokeIntensity = _cfg.realisticIntensity;
    vol.minScatterRange = _cfg.minRange;
    model.SetVolume(vol);
    model.SetActive(true);
  }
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
  if (_cfg.realisticIntensity && static_cast<size_t>(out.intensities_size()) < pixels)
  {
    out.mutable_intensities()->Resize(static_cast<int>(pixels), 0.0);
  }
  const bool hasIntensity =
      out.intensities_size() >= static_cast<int>(pixels);
  const double azMin = _msg.angle_min();
  const double azMax = _msg.angle_max();
  const double elMin = _msg.vertical_angle_min();
  const double elMax = _msg.vertical_angle_max();
  const gz::math::Vector3d origin =
      havePose ? sensorPose.Pos() : gz::math::Vector3d::Zero;
  const gz::math::Matrix3d rotMatrix =
      havePose ? gz::math::Matrix3d(sensorPose.Rot())
               : gz::math::Matrix3d::Identity;
  const gz::math::Vector3d localOrigin =
      applyFog ? model.LocalOrigin(origin) : gz::math::Vector3d::Zero;

  std::vector<double> cosAz(width);
  std::vector<double> sinAz(width);
  for (unsigned int col = 0; col < width; ++col)
  {
    const double az = azMin + (width > 1
        ? static_cast<double>(col) / (width - 1) : 0.0) * (azMax - azMin);
    cosAz[col] = std::cos(az);
    sinAz[col] = std::sin(az);
  }

  for (unsigned int row = 0; row < height; ++row)
  {
    const double el = elMin + (height > 1
        ? static_cast<double>(row) / (height - 1) : 0.0) * (elMax - elMin);
    const double cosEl = std::cos(el);
    const double sinEl = std::sin(el);
    for (unsigned int col = 0; col < width; ++col)
    {
      const size_t i = static_cast<size_t>(row) * width + col;
      const double range = _msg.ranges(static_cast<int>(i));
      // NaN/negative ranges are unusable; +inf (beam missed all geometry)
      // still gets a chance to scatter off the fog.
      if (std::isnan(range) || range <= 0.0)
      {
        if (_cfg.realisticIntensity && hasIntensity)
          out.set_intensities(static_cast<int>(i), 0.0);
        continue;
      }
      const bool missed = !std::isfinite(range);
      const gz::math::Vector3d dirSensor(
          cosEl * cosAz[col],
          cosEl * sinAz[col],
          sinEl);
      const gz::math::Vector3d dirWorld = rotMatrix * dirSensor;
      if (!applyFog)
      {
        if (!missed && hasIntensity)
        {
          out.set_intensities(static_cast<int>(i),
              static_cast<double>(ComputeSurfaceIntensity(
                  sinEl, origin, dirWorld, range, 0.0, rng)));
        }
        else if (hasIntensity)
        {
          out.set_intensities(static_cast<int>(i), 0.0);
        }
        continue;
      }
      const auto res = model.ApplyRayWithLocalOrigin(localOrigin, dirWorld, range, rng);
      switch (res.type)
      {
        case RayResult::Type::kSurface:
          // A missed beam that did not scatter stays a miss.
          if (!missed && hasIntensity)
          {
            if (_cfg.realisticIntensity)
            {
              out.set_intensities(static_cast<int>(i),
                  static_cast<double>(ComputeSurfaceIntensity(
                      sinEl, origin, dirWorld, range, res.opticalDepth, rng)));
            }
            else if (res.intensityScale < 1.0)
            {
              out.set_intensities(static_cast<int>(i),
                  _msg.intensities(static_cast<int>(i)) * res.intensityScale);
            }
          }
          else if (missed && _cfg.realisticIntensity && hasIntensity)
          {
            out.set_intensities(static_cast<int>(i), 0.0);
          }
          break;
        case RayResult::Type::kFog:
          ranges->Set(static_cast<int>(i), res.range);
          if (hasIntensity)
          {
            if (_cfg.realisticIntensity)
            {
              out.set_intensities(static_cast<int>(i),
                  static_cast<double>(ComputeSmokeIntensity(
                      sinEl, origin, dirWorld, res.range, res.hitLocalSig, rng)));
            }
            else if (vol.backscatterIntensity >= 0.0)
            {
              out.set_intensities(static_cast<int>(i),
                  vol.backscatterIntensity);
            }
          }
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
    if (_cfg.demandDriven && !_cfg.inputActive)
      return;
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
  // Optional non-uniform QT128 pattern resampling path: runs both with and
  // without fog so clean and fogged frames share the exact real QT128 schema
  // (point_step=26: x,y,z,intensity,ring(u16),timestamp(f64)) and intensities.
  if (!_cfg.patternRings.empty() && _cfg.hasFov &&
      _msg.width() > 1 && _msg.height() > 1)
  {
    constexpr int kFloat32 = 6;
    uint32_t offX = 0, offY = 0, offZ = 0;
    bool haveX = false, haveY = false, haveZ = false;
    for (const auto &field : _msg.field())
    {
      if (field.name() == "x" && field.datatype() == kFloat32)
      { offX = field.offset(); haveX = true; }
      else if (field.name() == "y" && field.datatype() == kFloat32)
      { offY = field.offset(); haveY = true; }
      else if (field.name() == "z" && field.datatype() == kFloat32)
      { offZ = field.offset(); haveZ = true; }
    }
    const uint32_t inW = _msg.width();
    const uint32_t inH = _msg.height();
    const uint32_t inStep = _msg.point_step();
    const uint32_t inCount = inW * inH;
    if (!haveX || !haveY || !haveZ || inStep == 0 ||
        _msg.data().size() < static_cast<size_t>(inCount) * inStep)
    {
      _cfg.pub.Publish(_msg);
      return;
    }

    if (_cfg.patternRays.empty() ||
        _cfg.patternSrcWidth != inW || _cfg.patternSrcHeight != inH)
    {
      _cfg.patternRays.clear();
      const double elSpan = std::max(1e-9, _cfg.elMax - _cfg.elMin);
      for (const auto &pr : _cfg.patternRings)
      {
        const double rowF = (pr.elRad - _cfg.elMin) / elSpan * (inH - 1);
        const uint32_t srcRow = static_cast<uint32_t>(
            std::min(static_cast<double>(inH - 1), std::max(0.0, std::round(rowF))));
        const double cosEl = std::cos(pr.elRad);
        const double sinEl = std::sin(pr.elRad);
        for (uint32_t j = 0; j < pr.azSamples; ++j)
        {
          const double az = -GZ_PI +
              (2.0 * GZ_PI * static_cast<double>(j)) / static_cast<double>(pr.azSamples);
          const double colF = (az - _cfg.azMin) /
              std::max(1e-9, _cfg.azMax - _cfg.azMin) * (inW - 1);
          double colWrapped = std::fmod(colF, static_cast<double>(inW));
          if (colWrapped < 0.0)
            colWrapped += static_cast<double>(inW);
          const uint32_t c0 = static_cast<uint32_t>(std::floor(colWrapped)) % inW;
          const uint32_t c1 = (c0 + 1) % inW;
          StreamConfig::PatternRay ray;
          ray.ring = pr.ring;
          ray.srcRow = srcRow;
          ray.srcCol = c0;
          ray.srcCol1 = c1;
          ray.colFrac = static_cast<float>(colWrapped - std::floor(colWrapped));
          ray.ux = static_cast<float>(cosEl * std::cos(az));
          ray.uy = static_cast<float>(cosEl * std::sin(az));
          ray.uz = static_cast<float>(sinEl);
          ray.dtOffset = _cfg.scanPeriod *
              static_cast<double>(j) / static_cast<double>(pr.azSamples);
          _cfg.patternRays.push_back(ray);
        }
      }
      _cfg.patternSrcWidth = inW;
      _cfg.patternSrcHeight = inH;
      gzmsg << "[FogLidarEffect] built " << _cfg.patternRays.size()
            << " resampled QT128 rays from " << inW << "x" << inH
            << " input grid\n";
    }

    double scanStamp = 0.0;
    if (_msg.header().has_stamp())
    {
      scanStamp = static_cast<double>(_msg.header().stamp().sec()) +
          1e-9 * static_cast<double>(_msg.header().stamp().nsec());
    }
    if (_cfg.hasLastProc && _cfg.rateHz > 0.0)
    {
      const double dt = scanStamp - _cfg.lastProcStamp;
      if (dt >= 0.0 && dt < 1.0 / _cfg.rateHz)
        return;
    }

    std::vector<double> inRange(inCount, std::numeric_limits<double>::infinity());
    const char *rawIn = _msg.data().data();
    for (uint32_t i = 0; i < inCount; ++i)
    {
      const char *p = rawIn + static_cast<size_t>(i) * inStep;
      float x, y, z;
      std::memcpy(&x, p + offX, sizeof(float));
      std::memcpy(&y, p + offY, sizeof(float));
      std::memcpy(&z, p + offZ, sizeof(float));
      const double r = std::sqrt(
          static_cast<double>(x) * x + static_cast<double>(y) * y +
          static_cast<double>(z) * z);
      if (std::isfinite(r) && r > 0.0)
        inRange[i] = r;
    }

    const bool applyFog = active && havePose;
    FogModel model;
    gz::math::Vector3d localOrigin;
    const gz::math::Vector3d sensorPos =
        havePose ? sensorPose.Pos() : gz::math::Vector3d::Zero;
    const gz::math::Matrix3d rotMatrix =
        havePose ? gz::math::Matrix3d(sensorPose.Rot())
                 : gz::math::Matrix3d::Identity;
    if (applyFog)
    {
      vol.dualReturn = _cfg.dualReturn;
      vol.secondReturnTauScale = _cfg.secondReturnTauScale;
      vol.realisticSmokeIntensity = _cfg.realisticIntensity;
      vol.minScatterRange = _cfg.minRange;
      model.SetVolume(vol);
      model.SetActive(true);
      localOrigin = model.LocalOrigin(sensorPos);
    }

    constexpr uint32_t kOutStep = 26;
    gz::msgs::PointCloudPacked out;
    out.mutable_header()->CopyFrom(_msg.header());
    auto addField = [&](const char *_name, uint32_t _offset,
                        gz::msgs::PointCloudPacked_Field_DataType _dt)
    {
      auto *f = out.add_field();
      f->set_name(_name);
      f->set_offset(_offset);
      f->set_datatype(_dt);
      f->set_count(1);
    };
    addField("x", 0, gz::msgs::PointCloudPacked_Field_DataType_FLOAT32);
    addField("y", 4, gz::msgs::PointCloudPacked_Field_DataType_FLOAT32);
    addField("z", 8, gz::msgs::PointCloudPacked_Field_DataType_FLOAT32);
    addField("intensity", 12, gz::msgs::PointCloudPacked_Field_DataType_FLOAT32);
    addField("ring", 16, gz::msgs::PointCloudPacked_Field_DataType_UINT16);
    addField("timestamp", 18, gz::msgs::PointCloudPacked_Field_DataType_FLOAT64);
    out.set_point_step(kOutStep);
    out.set_height(1);
    out.set_is_bigendian(false);
    out.set_is_dense(false);

    const double qStep = _cfg.rangeQuantization;
    const double minR = _cfg.minRange;
    const auto &rays = _cfg.patternRays;
    const size_t nRays = rays.size();

    auto processPatternRange = [&](size_t begin, size_t end,
                                   std::string &outData, uint32_t &outKept,
                                   std::mt19937 &rng)
    {
      outData.reserve((end - begin) * kOutStep);
      auto surfaceIntensity = [&](const StreamConfig::PatternRay &_ray,
                                  const gz::math::Vector3d &_dirWorld,
                                  double _r, double _physTau,
                                  std::mt19937 &_rng) -> float
      {
        return ComputeSurfaceIntensity(
            static_cast<double>(_ray.uz), sensorPos, _dirWorld, _r, _physTau, _rng);
      };
      auto smokeIntensity = [&](const StreamConfig::PatternRay &_ray,
                                const gz::math::Vector3d &_dirWorld,
                                double _r, double _hitLocalSig,
                                std::mt19937 &_rng) -> float
      {
        return ComputeSmokeIntensity(
            static_cast<double>(_ray.uz), sensorPos, _dirWorld, _r, _hitLocalSig, _rng);
      };
      auto quantize = [qStep](double _r) -> double
      {
        return qStep > 0.0 ? std::round(_r / qStep) * qStep : _r;
      };
      auto emitPoint = [&](const StreamConfig::PatternRay &_ray,
                           double _r, float _intensity)
      {
        char buf[kOutStep];
        const float px = static_cast<float>(_ray.ux * _r);
        const float py = static_cast<float>(_ray.uy * _r);
        const float pz = static_cast<float>(_ray.uz * _r);
        const double pts = scanStamp + _ray.dtOffset;
        std::memcpy(buf + 0, &px, sizeof(float));
        std::memcpy(buf + 4, &py, sizeof(float));
        std::memcpy(buf + 8, &pz, sizeof(float));
        std::memcpy(buf + 12, &_intensity, sizeof(float));
        std::memcpy(buf + 16, &_ray.ring, sizeof(uint16_t));
        std::memcpy(buf + 18, &pts, sizeof(double));
        outData.append(buf, kOutStep);
        ++outKept;
      };
      for (size_t i = begin; i < end; ++i)
      {
        const auto &ray = rays[i];
        const size_t rowOff = static_cast<size_t>(ray.srcRow) * inW;
        const double r0 = inRange[rowOff + ray.srcCol];
        const double r1c = inRange[rowOff + ray.srcCol1];
        double surfRange;
        if (std::isfinite(r0) && std::isfinite(r1c) && std::abs(r0 - r1c) < 0.25)
          surfRange = r0 + (r1c - r0) * ray.colFrac;
        else
          surfRange = (ray.colFrac < 0.5f) ? r0 : r1c;
        const gz::math::Vector3d dirSensor(ray.ux, ray.uy, ray.uz);
        const gz::math::Vector3d dirWorld =
            havePose ? (rotMatrix * dirSensor) : dirSensor;
        if (!applyFog)
        {
          if (std::isfinite(surfRange) && surfRange >= minR)
          {
            emitPoint(ray, quantize(surfRange),
                surfaceIntensity(ray, dirWorld, surfRange, 0.0, rng));
          }
          continue;
        }
        const auto res = model.ApplyRayWithLocalOrigin(
            localOrigin, dirWorld, surfRange, rng);
        if (res.type == RayResult::Type::kFog)
        {
          const double r1 = quantize(res.range);
          if (r1 >= minR)
          {
            const float i1 = _cfg.realisticIntensity
                ? smokeIntensity(ray, dirWorld, r1, res.hitLocalSig, rng)
                : static_cast<float>(res.intensity);
            emitPoint(ray, r1, i1);
          }
          if (res.hasSecondReturn && std::isfinite(res.secondRange) &&
              res.secondRange >= minR)
          {
            emitPoint(ray, quantize(res.secondRange),
                surfaceIntensity(ray, dirWorld, res.secondRange,
                    std::max(0.6, res.opticalDepth), rng));
          }
        }
        else if (res.type == RayResult::Type::kSurface &&
                 std::isfinite(surfRange) && surfRange >= minR)
        {
          emitPoint(ray, quantize(surfRange),
              surfaceIntensity(ray, dirWorld, surfRange, res.opticalDepth, rng));
        }
      }
    };

    std::string data;
    uint32_t kept = 0;
    const unsigned int nThreads = std::max(1u, std::min(this->maxThreads,
        static_cast<unsigned int>((nRays + 16383u) / 16384u)));
    if (nThreads <= 1 || nRays < 8192)
    {
      std::mt19937 rng{std::random_device{}() ^
          (this->seedCounter.fetch_add(1u) * 2654435761u)};
      processPatternRange(0, nRays, data, kept, rng);
    }
    else
    {
      std::vector<std::string> parts(nThreads);
      std::vector<uint32_t> partKept(nThreads, 0);
      std::vector<std::thread> workers;
      const size_t chunk = (nRays + nThreads - 1) / nThreads;
      for (unsigned int t = 0; t < nThreads; ++t)
      {
        const size_t b = t * chunk;
        const size_t e = std::min(nRays, b + chunk);
        if (b >= e)
          break;
        workers.emplace_back([&, t, b, e]()
        {
          std::mt19937 wrng{std::random_device{}() ^
              (this->seedCounter.fetch_add(1u) * 2654435761u)};
          processPatternRange(b, e, parts[t], partKept[t], wrng);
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
    out.set_row_step(kept * kOutStep);
    out.mutable_data()->swap(data);
    if (_cfg.rateHz > 0.0)
      _cfg.lastProcStamp = scanStamp;
    _cfg.hasLastProc = true;
    _cfg.pub.Publish(out);
    return;
  }

  const bool applyFog = active && havePose;
  if (!applyFog && !_cfg.realisticIntensity)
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
  if (applyFog)
  {
    vol.realisticSmokeIntensity = _cfg.realisticIntensity;
    vol.minScatterRange = _cfg.minRange;
    model.SetVolume(vol);
    model.SetActive(true);
  }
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

  const gz::math::Vector3d origin =
      havePose ? sensorPose.Pos() : gz::math::Vector3d::Zero;
  const gz::math::Matrix3d rotMatrix =
      havePose ? gz::math::Matrix3d(sensorPose.Rot())
               : gz::math::Matrix3d::Identity;
  const gz::math::Vector3d localOrigin =
      applyFog ? model.LocalOrigin(origin) : gz::math::Vector3d::Zero;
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
    RayResult res;
    if (applyFog)
    {
      res = model.ApplyRayWithLocalOrigin(localOrigin, dirWorld, surfRange, rng);
    }
    else
    {
      res.type = RayResult::Type::kSurface;
      res.range = surfRange;
    }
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
    auto writeIntensityVal = [&](float _val)
    {
      if (intensityType == kFloat32)
      {
        std::memcpy(buffer + offIntensity, &_val, sizeof(float));
      }
      else if (intensityType == kUint8)
      {
        const uint8_t u = static_cast<uint8_t>(
            std::min(255.0f, std::max(0.0f, _val)));
        std::memcpy(buffer + offIntensity, &u, sizeof(uint8_t));
      }
    };
    if (res.type == RayResult::Type::kFog)
    {
      const float fx = static_cast<float>(dirSensor.X() * res.range);
      const float fy = static_cast<float>(dirSensor.Y() * res.range);
      const float fz = static_cast<float>(dirSensor.Z() * res.range);
      std::memcpy(buffer + offX, &fx, sizeof(float));
      std::memcpy(buffer + offY, &fy, sizeof(float));
      std::memcpy(buffer + offZ, &fz, sizeof(float));
      if (_cfg.realisticIntensity && intensityType >= 0)
      {
        writeIntensityVal(ComputeSmokeIntensity(
            dirSensor.Z(), origin, dirWorld, res.range, res.hitLocalSig, rng));
      }
      else if (vol.backscatterIntensity >= 0.0)
      {
        writeIntensityVal(static_cast<float>(vol.backscatterIntensity));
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
    else if (intensityType >= 0)
    {
      if (_cfg.realisticIntensity)
      {
        writeIntensityVal(ComputeSurfaceIntensity(
            dirSensor.Z(), origin, dirWorld, surfRange, res.opticalDepth, rng));
      }
      else if (res.intensityScale < 1.0)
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
  out.mutable_data()->swap(data);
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
    if (_cfg.demandDriven && !_cfg.inputActive)
      return;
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
  const gz::math::Vector3d localOrigin = model.LocalOrigin(origin);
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
        const auto res = model.ApplyRayWithLocalOrigin(localOrigin, dirWorld, surfRange, rng);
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
  // Prevent new demand-driven callbacks before stopping the workers. As in
  // UpdateStreamSubscriptions, unsubscribe without holding cfg.mtx.
  for (auto &cfg : this->streams)
  {
    if (!cfg->demandDriven)
      continue;
    {
      std::lock_guard<std::mutex> lock(cfg->mtx);
      cfg->inputActive = false;
      cfg->hasPending = false;
      cfg->pendingScan.reset();
      cfg->pendingCloud.reset();
      cfg->pendingImage.reset();
    }
    cfg->subscriber.Unsubscribe();
  }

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
  this->rosDemandNode.reset();
}

}  // namespace fog_effect

GZ_ADD_PLUGIN(fog_effect::FogLidarEffect,
              gz::sim::System,
              fog_effect::FogLidarEffect::ISystemConfigure,
              fog_effect::FogLidarEffect::ISystemPreUpdate,
              fog_effect::FogLidarEffect::ISystemPostUpdate)

GZ_ADD_PLUGIN_ALIAS(fog_effect::FogLidarEffect,
                    "fog_effect::FogLidarEffect")
