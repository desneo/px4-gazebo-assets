#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <iomanip>
#include <limits>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>

#include <gz/msgs/image.pb.h>
#include <gz/msgs/stringmsg.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/math/AxisAlignedBox.hh>
#include <gz/math/Pose3.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/World.hh>
#include <gz/sim/components/Camera.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/JointAxis.hh>
#include <gz/sim/components/JointPosition.hh>
#include <gz/sim/components/JointVelocity.hh>
#include <gz/sim/components/JointVelocityCmd.hh>
#include <gz/sim/components/Geometry.hh>
#include <gz/sim/components/Link.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Visual.hh>
#include <gz/sim/components/World.hh>
#include <gz/transport/Node.hh>
#include <sdf/Box.hh>
#include <sdf/Camera.hh>
#include <sdf/Capsule.hh>
#include <sdf/Cone.hh>
#include <sdf/Cylinder.hh>
#include <sdf/Geometry.hh>
#include <sdf/Sphere.hh>

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include "zhongke_d80/control.hh"
#include "zhongke_d80/control_schedule.hh"
#include "zhongke_d80/kinematics.hh"
#include "zhongke_d80/telemetry.hh"
#include "zhongke_d80/inertial_los.hh"
#include "zhongke_d80/truth_tracking.hh"
#include "zhongke_core/mini_json.hh"

namespace zhongke_d80
{
namespace json = zhongke_core::json;

namespace
{
constexpr double kRad2Deg = 180.0 / M_PI;
constexpr double kDeg2Rad = M_PI / 180.0;

/// 关节 -> 轴索引：0 yaw, 1 pitch
struct AxisJoints
{
  std::array<std::string, 2> names{"yaw_joint", "pitch_joint"};
};

struct Frame
{
  bool valid{false};
  std::string rgb;
  int width{0};
  int height{0};
  double simStamp{0.0};
  double arrive{0.0};
  std::int64_t seq{0};
};

struct TruthTargetPose
{
  gz::sim::Entity entity{gz::sim::kNullEntity};
  std::string name;
  gz::math::Vector3d position;
  bool hasBounds{false};
  std::array<gz::math::Vector3d, 8> worldCorners{};
};

std::optional<gz::math::Vector3d> GeometryHalfExtents(const sdf::Geometry &geometry)
{
  switch (geometry.Type())
  {
    case sdf::GeometryType::BOX:
      if (const auto *shape = geometry.BoxShape())
        return shape->Size() / 2.0;
      break;
    case sdf::GeometryType::CYLINDER:
      if (const auto *shape = geometry.CylinderShape())
        return gz::math::Vector3d(shape->Radius(), shape->Radius(), shape->Length() / 2.0);
      break;
    case sdf::GeometryType::SPHERE:
      if (const auto *shape = geometry.SphereShape())
        return gz::math::Vector3d(shape->Radius(), shape->Radius(), shape->Radius());
      break;
    case sdf::GeometryType::CONE:
      if (const auto *shape = geometry.ConeShape())
        return gz::math::Vector3d(shape->Radius(), shape->Radius(), shape->Length() / 2.0);
      break;
    case sdf::GeometryType::CAPSULE:
      if (const auto *shape = geometry.CapsuleShape())
        return gz::math::Vector3d(shape->Radius(), shape->Radius(),
                                  shape->Length() / 2.0 + shape->Radius());
      break;
    default: break;
  }
  return std::nullopt;
}

void MergeAxisBox(gz::math::Vector3d &bmin, gz::math::Vector3d &bmax,
                  const gz::math::AxisAlignedBox &box, bool &valid)
{
  if (!box.Min().IsFinite() || !box.Max().IsFinite() ||
      box.Min().X() > box.Max().X() || box.Min().Y() > box.Max().Y() ||
      box.Min().Z() > box.Max().Z())
    return;
  bmin.X(std::min(bmin.X(), box.Min().X()));
  bmin.Y(std::min(bmin.Y(), box.Min().Y()));
  bmin.Z(std::min(bmin.Z(), box.Min().Z()));
  bmax.X(std::max(bmax.X(), box.Max().X()));
  bmax.Y(std::max(bmax.Y(), box.Max().Y()));
  bmax.Z(std::max(bmax.Z(), box.Max().Z()));
  valid = true;
}

std::optional<gz::math::AxisAlignedBox> ComputeModelLocalBounds(
  gz::sim::Entity model, const gz::math::Pose3d &modelPose,
  const gz::sim::EntityComponentManager &ecm)
{
  const double inf = std::numeric_limits<double>::infinity();
  gz::math::Vector3d bmin(inf, inf, inf);
  gz::math::Vector3d bmax(-inf, -inf, -inf);
  bool valid = false;
  const gz::math::Pose3d invModelPose = modelPose.Inverse();
  for (const auto desc : ecm.Descendants(model))
  {
    if (ecm.Component<gz::sim::components::Link>(desc))
    {
      const gz::sim::Link link(desc);
      const auto local = link.ComputeAxisAlignedBox(ecm);
      if (local)
      {
        const auto relPose = invModelPose * gz::sim::worldPose(desc, ecm);
        MergeAxisBox(bmin, bmax, gz::sim::transformAxisAlignedBox(*local, relPose), valid);
      }
    }
    if (!ecm.Component<gz::sim::components::Visual>(desc))
      continue;
    const auto *geometry = ecm.Component<gz::sim::components::Geometry>(desc);
    if (!geometry)
      continue;
    const auto relPose = invModelPose * gz::sim::worldPose(desc, ecm);
    const auto localBox = geometry->Data().AxisAlignedBox(
      [](const sdf::Mesh &mesh) { return gz::sim::meshAxisAlignedBox(mesh); });
    if (localBox)
    {
      MergeAxisBox(bmin, bmax, gz::sim::transformAxisAlignedBox(*localBox, relPose), valid);
      continue;
    }
    const auto half = GeometryHalfExtents(geometry->Data());
    if (!half)
      continue;
    for (const double x : {-half->X(), half->X()})
      for (const double y : {-half->Y(), half->Y()})
        for (const double z : {-half->Z(), half->Z()})
        {
          const auto pt = relPose.Pos() + relPose.Rot().RotateVector({x, y, z});
          bmin.X(std::min(bmin.X(), pt.X()));
          bmin.Y(std::min(bmin.Y(), pt.Y()));
          bmin.Z(std::min(bmin.Z(), pt.Z()));
          bmax.X(std::max(bmax.X(), pt.X()));
          bmax.Y(std::max(bmax.Y(), pt.Y()));
          bmax.Z(std::max(bmax.Z(), pt.Z()));
          valid = true;
        }
  }
  if (!valid)
    return std::nullopt;
  return gz::math::AxisAlignedBox(bmin, bmax);
}

std::array<gz::math::Vector3d, 8> WorldCornersFromLocalBounds(
  const gz::math::AxisAlignedBox &localBox, const gz::math::Pose3d &modelPose)
{
  std::array<gz::math::Vector3d, 8> corners{};
  std::size_t idx = 0;
  for (const double x : {localBox.Min().X(), localBox.Max().X()})
    for (const double y : {localBox.Min().Y(), localBox.Max().Y()})
      for (const double z : {localBox.Min().Z(), localBox.Max().Z()})
        corners[idx++] = modelPose.Pos() + modelPose.Rot().RotateVector({x, y, z});
  return corners;
}

struct TruthSnapshot
{
  std::uint64_t seq{0};
  double simStamp{0};
  gz::math::Pose3d cameraPose;
  std::vector<TruthTargetPose> targets;
};

struct ProcessedFrame
{
  std::int64_t seq{0};
  cv::Mat bgr;
  double arrive{0.0};
  bool truthSynchronized{false};
  std::vector<TruthProjection> truthTargets;
  std::optional<TruthSnapshot> snapshot;
};
}  // namespace

class GimbalController : public gz::sim::System,
  public gz::sim::ISystemConfigure,
  public gz::sim::ISystemPreUpdate,
  public gz::sim::ISystemPostUpdate
{
public:
  void Configure(const gz::sim::Entity &_entity,
                 const std::shared_ptr<const sdf::Element> &_sdf,
                 gz::sim::EntityComponentManager &_ecm,
                 gz::sim::EventManager &_eventMgr) override;

  void PreUpdate(const gz::sim::UpdateInfo &_info,
                 gz::sim::EntityComponentManager &_ecm) override;

  void PostUpdate(const gz::sim::UpdateInfo &_info,
                  const gz::sim::EntityComponentManager &_ecm) override;

private:
  void OnImage(const gz::msgs::Image &_msg);
  void OnCommand(const gz::msgs::StringMsg &_msg);
  void PublishResult(const std::string &_cmd, bool _ok,
                     const std::string &_message,
                     const std::string &_requestId = "");
  void PublishTelemetry(double _now, const JointSample &_js,
                        const std::array<double, 2> &_accel, int _width,
                        int _height, const Frame &_frame);
  void UpdateTargetLos(double _now,
                       const gz::sim::EntityComponentManager &_ecm);

  // SDF 配置
  ControlConfig cfg_;
  AxisJoints axes_;
  std::string mountLinkName_{"mount_link"};
  std::string linkName_{"camera_link"};
  std::string sensorName_{"camera"};
  std::string commandTopic_{"/zhongke_d80/command"};
  std::string telemetryTopic_{"/zhongke_d80/telemetry"};
  std::string resultTopic_{"/zhongke_d80/command_result"};
  std::string mountMode_{"upright"};
  bool mountDynamic_{false};
  Mat3 mountWorldRotation_;
  MountRateFallback mountRateFallback_;
  double controlHz_{100.0};
  double telemetryHz_{0.0};
  TrackingBackend trackingBackend_{TrackingBackend::SIM_TRUTH};
  std::vector<std::string> truthTargetNames_;
  std::optional<Vec3> losObserverCgModel_;
  std::string losTargetName_;
  gz::sim::Entity losBoundEntity_{gz::sim::kNullEntity};
  std::string losBindingReason_{"target_unbound"};
  TargetLosEstimator targetLosEstimator_;
  TargetLosSample targetLos_;
  std::string targetLosName_;
  double cameraHfov_{0}, cameraNear_{0}, cameraFar_{0};
  int cameraWidth_{0}, cameraHeight_{0};
  double discoveryRange_{300};
  std::string configHash_, modelName_;

  gz::sim::Entity modelEntity_{gz::sim::kNullEntity};
  gz::sim::Entity mountEntity_{gz::sim::kNullEntity};
  gz::sim::Entity sensorEntity_{gz::sim::kNullEntity};
  gz::sim::Entity worldEntity_{gz::sim::kNullEntity};
  std::array<gz::sim::Entity, 2> jointEntities_
  {
    gz::sim::kNullEntity, gz::sim::kNullEntity};

  gz::transport::Node node_;
  gz::transport::Node::Publisher telemetryPub_;
  gz::transport::Node::Publisher resultPub_;

  // 图像（transport 线程写入）
  std::mutex imgMutex_;
  Frame frame_;
  std::int64_t imgCounter_{0};

  // 控制（sim 线程 + 指令线程）
  std::mutex ctrlMutex_;
  GimbalControl control_;
  cv::Mat latestBgr_;
  int latestWidth_{0};
  int latestHeight_{0};
  std::deque<ProcessedFrame> processedFrames_;
  std::int64_t lastProcessedSeq_{-1};
  std::int64_t meanSeq_{0};
  std::chrono::steady_clock::time_point manualReceived_{};
  gz::sim::Entity boundTruthEntity_{gz::sim::kNullEntity};
  std::string boundTruthName_;
  Box truthInitialBox_;
  double truthInitialDepth_{0};

  // PostUpdate 只记录真值快照；图像线程和指令线程都不直接读取 ECM。
  std::mutex truthMutex_;
  std::deque<TruthSnapshot> truthHistory_;
  std::unordered_map<gz::sim::Entity, gz::math::AxisAlignedBox> modelLocalBoundsCache_;
  std::uint64_t truthCounter_{0};

  // 计时
  double startTime_{-1.0};
  ControlSchedule controlSchedule_;
  TelemetrySchedule telemetrySchedule_;
  bool configured_{false};
  std::array<double, 2> lastCmd_{{0.0, 0.0}};

  // 关节遥测（角加速度平滑）
  JointSample latestJointSample_;
  bool hasJointSample_{false};
  JointSample prevJs_;
  bool hasPrevJs_{false};
  std::array<double, 2> accel_{{0.0, 0.0}};
};

void GimbalController::Configure(
  const gz::sim::Entity &_entity,
  const std::shared_ptr<const sdf::Element> &_sdf,
  gz::sim::EntityComponentManager &_ecm, gz::sim::EventManager &)
{
  this->modelEntity_ = _entity;

  // ---------------- SDF 参数 ----------------
  auto getStr = [&](const char *_k, const std::string & _def)
  {
    return _sdf->HasElement(_k) ? _sdf->Get<std::string>(_k) : _def;
  };
  auto getDouble = [&](const char *_k, double _def)
  {
    return _sdf->HasElement(_k) ? _sdf->Get<double>(_k) : _def;
  };

  axes_.names[0] = getStr("yaw_joint", axes_.names[0]);
  axes_.names[1] = getStr("pitch_joint", axes_.names[1]);
  mountLinkName_ = getStr("mount_link", mountLinkName_);
  linkName_ = getStr("camera_link", linkName_);
  sensorName_ = getStr("camera_sensor", sensorName_);
  losTargetName_ = getStr("los_target_name", "");
  if (_sdf->HasElement("los_observer_cg_model"))
  {
    const std::string text = _sdf->Get<std::string>("los_observer_cg_model");
    std::istringstream input(text);
    Vec3 offset;
    if ((input >> offset.x >> offset.y >> offset.z) &&
        (input >> std::ws).eof() && std::isfinite(offset.x) &&
        std::isfinite(offset.y) && std::isfinite(offset.z))
      losObserverCgModel_ = offset;
    else
      gzerr << "[zhongke_d80] los_observer_cg_model必须为模型坐标中三个有限数值，目标LOS无效\n";
  }
  if (!losObserverCgModel_)
    targetLos_ = targetLosEstimator_.Reset("observer_cg_unconfigured");
  commandTopic_ = getStr("command_topic", commandTopic_);
  telemetryTopic_ = getStr("telemetry_topic", telemetryTopic_);
  resultTopic_ = getStr("command_result_topic", resultTopic_);
  const std::string backendText = getStr("tracking_backend", "sim_truth");
  if (!ParseTrackingBackend(backendText, trackingBackend_))
  {
    gzerr << "[zhongke_d80] tracking_backend 必须为 sim_truth 或 csrt，插件禁用\n";
    return;
  }
  for (auto target = _sdf->GetFirstElement(); target;
       target = target->GetNextElement())
  {
    if (target->GetName() != "sim_truth_target_name")
      continue;
    const auto name = target->Get<std::string>();
    if (!name.empty() &&
        std::find(truthTargetNames_.begin(), truthTargetNames_.end(), name) ==
          truthTargetNames_.end())
      truthTargetNames_.push_back(name);
  }
  controlHz_ = getDouble("control_rate", controlHz_);
  if (!std::isfinite(controlHz_) || controlHz_ <= 0.0)
  {
    gzerr << "[zhongke_d80] control_rate必须为有限正数，插件禁用\n";
    return;
  }
  controlHz_ = std::max(1.0, controlHz_);
  if (!controlSchedule_.Configure(controlHz_))
  {
    gzerr << "[zhongke_d80] control_rate必须为有限正数，插件禁用\n";
    return;
  }
  telemetryHz_ = getDouble("telemetry_hz", 60.0);
  if (!telemetrySchedule_.Configure(telemetryHz_))
  {
    gzerr << "[zhongke_d80] telemetry_hz必须为有效正数，插件禁用\n";
    return;
  }
  configHash_ = getStr("config_hash", "");
  modelName_ = getStr("model_name", "zhongke_d80");
  discoveryRange_ = getDouble("discovery_range_m", 300.0);
  if (!std::isfinite(discoveryRange_) || discoveryRange_ <= 0 || configHash_.empty())
  {
    gzerr << "[zhongke_d80] 配置hash或发现距离无效，插件禁用\n";
    return;
  }

  mountMode_ = getStr("mount_mode", mountMode_);
  mountDynamic_ = _sdf->HasElement("mount_dynamic") &&
    _sdf->Get<bool>("mount_dynamic");
  if (mountMode_ != "upright")
  {
    gzerr << "[zhongke_d80] mount_mode 必须为 upright\n";
    return;
  }
  // 安装外参包括模型姿态；动态载机在每步仿真中更新。
  gz::sim::Model model(this->modelEntity_);
  const auto mountEntity = model.LinkByName(_ecm, mountLinkName_);
  mountEntity_ = mountEntity;
  if (mountEntity == gz::sim::kNullEntity)
  {
    gzerr << "[gimbal] 未找到安装 link [" << mountLinkName_ << "]，插件禁用\n";
    return;
  }
  gz::sim::Link mountLink(mountEntity);
  mountLink.EnableVelocityChecks(_ecm, true);
  const auto staticRotation = gz::sim::worldPose(mountEntity, _ecm).Rot();
  mountWorldRotation_ = MatMul(Rz(staticRotation.Yaw()),
                               MatMul(Ry(staticRotation.Pitch()), Rx(staticRotation.Roll())));
  cfg_.mount_world_rotation = mountWorldRotation_;
  mountRateFallback_.Observe(mountWorldRotation_);
  const auto cameraLinkEntity = model.LinkByName(_ecm, linkName_);
  gz::sim::Link cameraLink(cameraLinkEntity);
  const auto sensorEntity = cameraLink.SensorByName(_ecm, sensorName_);
  if (cameraLinkEntity == gz::sim::kNullEntity || sensorEntity == gz::sim::kNullEntity ||
      !_ecm.Component<gz::sim::components::Camera>(sensorEntity))
  {
    gzerr << "[gimbal] 未找到实际相机sensor，插件禁用\n";
    return;
  }
  sensorEntity_ = sensorEntity;
  const auto *cameraComponent =
    _ecm.Component<gz::sim::components::Camera>(sensorEntity);
  const auto *camera = cameraComponent->Data().CameraSensor();
  if (!camera)
  {
    gzerr << "[zhongke_d80] camera sensor 缺少相机内参，插件禁用\n";
    return;
  }
  if (!camera->HasLensIntrinsics())
  {
    gzerr << "[zhongke_d80] 实际相机缺少统一fx/fy内参，插件禁用\n";
    return;
  }
  cfg_.fx = camera->LensIntrinsicsFx();
  cfg_.fy = camera->LensIntrinsicsFy();
  cfg_.cx = camera->LensIntrinsicsCx();
  cfg_.cy = camera->LensIntrinsicsCy();
  cameraWidth_ = camera->ImageWidth();
  cameraHeight_ = camera->ImageHeight();
  if (!std::isfinite(cfg_.fx) || !std::isfinite(cfg_.fy) ||
      !std::isfinite(cfg_.cx) || !std::isfinite(cfg_.cy) ||
      cfg_.fx <= 0 || cfg_.fy <= 0 || cameraWidth_ <= 0 || cameraHeight_ <= 0)
  {
    gzerr << "[zhongke_d80] 实际相机内参无效，插件禁用\n";
    return;
  }
  cameraHfov_ = 2 * std::atan(cameraWidth_ / (2 * cfg_.fx));
  cameraNear_ = camera->NearClip();
  cameraFar_ = camera->FarClip();
  if (!std::isfinite(cameraHfov_) || cameraHfov_ <= 0 || cameraHfov_ >= M_PI ||
      !std::isfinite(cameraNear_) || !std::isfinite(cameraFar_) ||
      cameraNear_ <= 0 || cameraFar_ <= cameraNear_)
  {
    gzerr << "[zhongke_d80] camera sensor 相机内参无效，插件禁用\n";
    return;
  }
  const auto optical = (gz::sim::worldPose(cameraLinkEntity, _ecm).Rot().Inverse() *
                        gz::sim::worldPose(sensorEntity, _ecm).Rot());
  cfg_.sensor_rotation = MatMul(Rz(optical.Yaw()), MatMul(Ry(optical.Pitch()), Rx(optical.Roll())));
  if (!ValidSensorRotation(cfg_.sensor_rotation))
  {
    gzerr << "[zhongke_d80] camera sensor 光学旋转必须为 RPY=(0,-pi/2,0)，插件禁用\n";
    return;
  }

  cfg_.max_rate_dps = getDouble("max_rate_dps", cfg_.max_rate_dps);
  cfg_.max_acc_dps2 = getDouble("max_acc_dps2", cfg_.max_acc_dps2);
  cfg_.kp = getDouble("servo_kp", cfg_.kp);
  cfg_.stop_margin_deg = getDouble("stop_margin_deg", cfg_.stop_margin_deg);
  cfg_.manual_timeout_s = getDouble("manual_timeout_s", cfg_.manual_timeout_s);
  cfg_.yaw_min_deg = getDouble("yaw_min_deg", cfg_.yaw_min_deg);
  cfg_.yaw_max_deg = getDouble("yaw_max_deg", cfg_.yaw_max_deg);
  cfg_.pitch_min_deg = getDouble("pitch_min_deg", cfg_.pitch_min_deg);
  cfg_.pitch_max_deg = getDouble("pitch_max_deg", cfg_.pitch_max_deg);
  cfg_.occlusion_timeout_s =
    getDouble("occlusion_timeout_s", cfg_.occlusion_timeout_s);
  if (!std::isfinite(cfg_.max_rate_dps) || !std::isfinite(cfg_.max_acc_dps2) ||
      !std::isfinite(cfg_.kp) || cfg_.max_rate_dps <= 0 || cfg_.max_acc_dps2 <= 0 ||
      cfg_.kp <= 0 || !std::isfinite(cfg_.yaw_min_deg) || !std::isfinite(cfg_.yaw_max_deg) ||
      !std::isfinite(cfg_.pitch_min_deg) || !std::isfinite(cfg_.pitch_max_deg) ||
      cfg_.yaw_min_deg >= cfg_.yaw_max_deg || cfg_.pitch_min_deg >= cfg_.pitch_max_deg ||
      cfg_.yaw_min_deg > 0 || cfg_.yaw_max_deg < 0 ||
      cfg_.pitch_min_deg > 0 || cfg_.pitch_max_deg < 0 ||
      !std::isfinite(cfg_.stop_margin_deg) || cfg_.stop_margin_deg < 0 ||
      2 * cfg_.stop_margin_deg >= std::min(cfg_.yaw_max_deg - cfg_.yaw_min_deg,
                                        cfg_.pitch_max_deg - cfg_.pitch_min_deg) ||
      !std::isfinite(cfg_.manual_timeout_s) || cfg_.manual_timeout_s <= 0)
  {
    gzerr << "[zhongke_d80] 无效控制参数或限位不包含机械零位，插件禁用\n";
    return;
  }
  cfg_.max_rate_dps = JointRateLimit(cfg_.max_rate_dps);
  control_.Configure(cfg_);

  // ---------------- 实体与关节 ----------------
  for (std::size_t i = 0; i < 2; ++i)
  {
    const auto j = model.JointByName(_ecm, axes_.names[i]);
    if (j == gz::sim::kNullEntity)
    {
      gzerr << "[gimbal] 未找到关节 [" << axes_.names[i] << "]，插件禁用\n";
      return;
    }
    const auto *axisComponent = _ecm.Component<gz::sim::components::JointAxis>(j);
    if (!axisComponent || !axisComponent->Data().XyzExpressedIn().empty())
    {
      gzerr << "[zhongke_d80] 关节 [" << axes_.names[i]
            << "] 必须提供 joint 局部轴向，插件禁用\n";
      return;
    }
    const auto direction = axisComponent->Data().Xyz();
    if (!ValidJointAxis(i, {direction.X(), direction.Y(), direction.Z()}))
    {
      gzerr << "[zhongke_d80] 关节 [" << axes_.names[i]
            << "] 轴向不符合 yaw=+X / pitch=-Y、左负右正约定，插件禁用\n";
      return;
    }
    jointEntities_[i] = j;
    if (!_ecm.Component<gz::sim::components::JointPosition>(j))
      _ecm.CreateComponent(j, gz::sim::components::JointPosition(std::vector<double>{}));
    if (!_ecm.Component<gz::sim::components::JointVelocity>(j))
      _ecm.CreateComponent(j, gz::sim::components::JointVelocity(std::vector<double>{}));
    if (!_ecm.Component<gz::sim::components::JointVelocityCmd>(j))
      _ecm.CreateComponent(j, gz::sim::components::JointVelocityCmd({0.0}));
  }

  // ---------------- 话题名 ----------------
  std::string worldName;
  const auto world = gz::sim::worldEntity(_ecm);
  worldEntity_ = world;
  if (world != gz::sim::kNullEntity)
  {
    if (auto *n = _ecm.Component<gz::sim::components::Name>(world))
      worldName = n->Data();
  }
  std::string modelName;
  if (auto *n = _ecm.Component<gz::sim::components::Name>(this->modelEntity_))
    modelName = n->Data();

  const std::string imageTopic = getStr("image_topic",
    "/world/" + worldName + "/model/" + modelName + "/link/" + linkName_ +
    "/sensor/" + sensorName_ + "/image");

  this->node_.Subscribe(imageTopic, &GimbalController::OnImage, this);
  this->node_.Subscribe(commandTopic_, &GimbalController::OnCommand, this);
  this->telemetryPub_ =
    this->node_.Advertise<gz::msgs::StringMsg>(telemetryTopic_);
  this->resultPub_ =
    this->node_.Advertise<gz::msgs::StringMsg>(resultTopic_);

  configured_ = true;
  gzmsg << "[gimbal] 插件已配置: 模型=" << modelName << " 图像=" << imageTopic
        << " 指令=" << commandTopic_ << " 遥测=" << telemetryTopic_
        << " 控制=" << controlHz_ << "Hz 跟踪后端="
        << ToString(trackingBackend_) << "\n";
}

void GimbalController::OnImage(const gz::msgs::Image &_msg)
{
  std::int64_t seq = -1;
  for (int i = 0; i < _msg.header().data_size(); ++i)
  {
    const auto &entry = _msg.header().data(i);
    if (entry.key() == "seq" && entry.value_size() > 0)
    {
      try
      {
        seq = std::stoll(entry.value(0));
      }
      catch (...)
      {
        seq = -1;
      }
    }
  }
  if (seq < 0)
    seq = this->imgCounter_ + 1;

  std::lock_guard<std::mutex> lock(this->imgMutex_);
  ++this->imgCounter_;
  this->frame_.valid = true;
  this->frame_.rgb = _msg.data();
  this->frame_.width = static_cast<int>(_msg.width());
  this->frame_.height = static_cast<int>(_msg.height());
  this->frame_.simStamp =
    _msg.header().stamp().sec() + _msg.header().stamp().nsec() * 1e-9;
  this->frame_.arrive = std::chrono::duration<double>(
                          std::chrono::steady_clock::now().time_since_epoch())
                        .count();
  this->frame_.seq = seq;
}

void GimbalController::PostUpdate(
  const gz::sim::UpdateInfo &_info,
  const gz::sim::EntityComponentManager &_ecm)
{
  if (!configured_)
    return;
  if (_info.paused)
  {
    std::lock_guard<std::mutex> lock(ctrlMutex_);
    targetLos_ = targetLosEstimator_.Reset("time_paused");
    return;
  }
  // 独立于图像后端，同一物理状态同时采样目标及载机固定名义重心。
  UpdateTargetLos(std::chrono::duration<double>(_info.simTime).count(), _ecm);
  if (sensorEntity_ == gz::sim::kNullEntity || worldEntity_ == gz::sim::kNullEntity)
    return;

  TruthSnapshot snapshot;
  snapshot.seq = ++truthCounter_;
  snapshot.simStamp = std::chrono::duration<double>(_info.simTime).count();
  snapshot.cameraPose = gz::sim::worldPose(sensorEntity_, _ecm);
  const gz::sim::World world(worldEntity_);
  const std::vector<std::string> names = trackingBackend_ == TrackingBackend::SIM_TRUTH ?
    truthTargetNames_ : std::vector<std::string>{losTargetName_};
  for (const auto &name : names)
  {
    if (name.empty())
      continue;
    const auto entity = world.ModelByName(_ecm, name);
    if (entity == gz::sim::kNullEntity || entity == modelEntity_ ||
        !_ecm.HasEntity(entity))
      continue;
    const auto modelPose = gz::sim::worldPose(entity, _ecm);
    const auto position = modelPose.Pos();
    if (position.IsFinite())
    {
      TruthTargetPose poseEntry{entity, name, position, false, {}};
      auto it = modelLocalBoundsCache_.find(entity);
      if (it == modelLocalBoundsCache_.end())
      {
        if (const auto localBox = ComputeModelLocalBounds(entity, modelPose, _ecm))
          it = modelLocalBoundsCache_.emplace(entity, *localBox).first;
      }
      if (it != modelLocalBoundsCache_.end())
      {
        poseEntry.hasBounds = true;
        poseEntry.worldCorners = WorldCornersFromLocalBounds(it->second, modelPose);
      }
      snapshot.targets.push_back(std::move(poseEntry));
    }
  }

  std::lock_guard<std::mutex> lock(truthMutex_);
  if (!truthHistory_.empty() && snapshot.simStamp <= truthHistory_.back().simStamp)
    truthHistory_.clear();
  truthHistory_.push_back(std::move(snapshot));
  while (!truthHistory_.empty() &&
         truthHistory_.front().simStamp <
           truthHistory_.back().simStamp - 0.75)
    truthHistory_.pop_front();
}

void GimbalController::UpdateTargetLos(
  double _now, const gz::sim::EntityComponentManager &_ecm)
{
  std::lock_guard<std::mutex> lock(ctrlMutex_);
  auto invalidate = [&](const std::string &reason)
  {
    targetLos_ = targetLosEstimator_.Reset(reason);
  };
  targetLosName_ = trackingBackend_ == TrackingBackend::SIM_TRUTH ?
    boundTruthName_ : losTargetName_;
  if (!losObserverCgModel_)
  {
    invalidate("observer_cg_unconfigured");
    return;
  }
  if (control_.mode() != Mode::TRACK)
  {
    invalidate("target_unbound");
    return;
  }
  if (worldEntity_ == gz::sim::kNullEntity || !_ecm.HasEntity(modelEntity_))
  {
    invalidate("observer_missing");
    return;
  }
  const gz::sim::World world(worldEntity_);
  const auto target = trackingBackend_ == TrackingBackend::SIM_TRUTH ?
    boundTruthEntity_ : losBoundEntity_;
  if (targetLosName_.empty())
  {
    invalidate(trackingBackend_ == TrackingBackend::SIM_TRUTH ?
      "target_unbound" : "target_unconfigured");
    return;
  }
  if (trackingBackend_ == TrackingBackend::CSRT && target == gz::sim::kNullEntity)
  {
    invalidate(losBindingReason_);
    return;
  }
  if (target == gz::sim::kNullEntity || !_ecm.HasEntity(target) ||
      target == modelEntity_)
  {
    invalidate("target_missing");
    return;
  }
  const auto modelPose = gz::sim::worldPose(modelEntity_, _ecm);
  const auto &q = modelPose.Rot();
  const double quaternionNorm = q.W() * q.W() + q.X() * q.X() +
    q.Y() * q.Y() + q.Z() * q.Z();
  if (!modelPose.IsFinite() || !std::isfinite(quaternionNorm) ||
      std::abs(quaternionNorm - 1.0) > 1e-3)
  {
    invalidate("nonfinite_sample");
    return;
  }
  const Mat3 rotation = MatMul(Rz(q.Yaw()), MatMul(Ry(q.Pitch()), Rx(q.Roll())));
  const auto &p = modelPose.Pos();
  const auto cg = NominalCgWorld({p.X(), p.Y(), p.Z()}, rotation,
                                 *losObserverCgModel_);
  const auto targetPosition = gz::sim::worldPose(target, _ecm).Pos();
  const auto spherical = world.SphericalCoordinates(_ecm);
  auto ned = [&](const gz::math::Vector3d &position)
  {
    // LOCAL2包含世界heading；位置向量仅旋转，不引入地球半径平移。
    const auto enu = spherical ? spherical->VelocityTransform(position,
      gz::math::SphericalCoordinates::LOCAL2,
      gz::math::SphericalCoordinates::GLOBAL) : position;
    return Vec3{enu.Y(), enu.X(), -enu.Z()};
  };
  targetLos_ = targetLosEstimator_.Update(_now,
    std::to_string(target) + ":" + targetLosName_,
    ned({cg.x, cg.y, cg.z}), ned(targetPosition));
}

void GimbalController::PublishResult(const std::string &_cmd, bool _ok,
                                     const std::string &_message,
                                     const std::string &_requestId)
{
  std::ostringstream os;
  os << "{\"type\":\"command_result\",\"cmd\":\"" << json::Escape(_cmd)
     << "\",\"ok\":" << (_ok ? "true" : "false") << ",\"message\":";
  if (_message.empty())
    os << "null";
  else
    os << "\"" << json::Escape(_message) << "\"";
  if (!_requestId.empty())
    os << ",\"request_id\":\"" << json::Escape(_requestId) << "\"";
  os << "}";
  gz::msgs::StringMsg msg;
  msg.set_data(os.str());
  this->resultPub_.Publish(msg);
}

void GimbalController::OnCommand(const gz::msgs::StringMsg &_msg)
{
  json::Value v;
  if (!json::Parse(_msg.data(), v) || v.type != json::Value::Type::OBJ)
  {
    this->PublishResult("", false, "无效 JSON");
    return;
  }
  const json::Value *cmdV = v.Find("cmd");
  const std::string cmd = cmdV ? cmdV->AsStr() : "";
  const json::Value *idV = v.Find("request_id");
  const std::string requestId = idV ? idV->AsStr() : "";
  auto reply = [&](bool ok, const std::string & message)
  {
    this->PublishResult(cmd, ok, message, requestId);
  };
  {
    std::lock_guard<std::mutex> lock(this->ctrlMutex_);
    if (cmd != "stop" && cmd != "reset_fault" && cmd != "ping" &&
        !this->control_.fault_reason().empty())
    {
      reply(false, "请先复位故障");
      return;
    }
  }
  if (cmd == "track_entity")
  {
    const auto *nameV = v.Find("entity_name");
    const auto *seqV = v.Find("frame_seq");
    const std::string name = nameV ? nameV->AsStr() : "";
    if (name.empty() || !seqV || seqV->type != json::Value::Type::NUM ||
        !std::isfinite(seqV->num) || seqV->num < 0 || std::floor(seqV->num) != seqV->num)
    {
      reply(false, "实体绑定需要名称和有效frame_seq"); return;
    }
    std::lock_guard<std::mutex> lock(this->ctrlMutex_);
    const auto frame = std::find_if(processedFrames_.rbegin(), processedFrames_.rend(),
      [&](const ProcessedFrame &f) { return f.seq == seqV->num; });
    const double wall = std::chrono::duration<double>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
    if (frame == processedFrames_.rend() || !frame->truthSynchronized ||
        wall - frame->arrive >= cfg_.frame_stop_timeout_s || processedFrames_.empty())
    {
      reply(false, "候选帧过期或尚未与真值同步"); return;
    }
    const auto findTarget = [&](const ProcessedFrame &f) {
      return std::find_if(f.truthTargets.begin(), f.truthTargets.end(),
        [&](const TruthProjection &target) { return target.name == name; });
    };
    const auto selected = findTarget(*frame);
    const auto &latest = processedFrames_.back();
    const auto current = findTarget(latest);
    if (selected == frame->truthTargets.end() || current == latest.truthTargets.end() ||
        !latest.truthSynchronized || wall - latest.arrive >= cfg_.frame_stop_timeout_s ||
        selected->entity != current->entity ||
        !CanAcquire(*selected, frame->bgr.cols, frame->bgr.rows, discoveryRange_) ||
        !CanAcquire(*current, latest.bgr.cols, latest.bgr.rows, discoveryRange_))
    {
      reply(false, "目标身份、画面或发现距离不满足新绑定条件"); return;
    }
    if (const auto *id = v.Find("entity_id"))
      if (id->type != json::Value::Type::NUM || id->num != current->entity)
      { reply(false, "目标实体身份不一致"); return; }
    const double w = latest.bgr.cols, h = latest.bgr.rows;
    const double bw = std::min(32.0, w), bh = std::min(32.0, h);
    Box box{std::clamp(current->center_x - bw/2, 0.0, w-bw),
            std::clamp(current->center_y - bh/2, 0.0, h-bh), bw, bh};
    if (current->projected_box)
    {
      const auto initObs = MakeTruthObservation(
        *current, box, current->depth, static_cast<int>(w), static_cast<int>(h), latest.seq);
      if (initObs.status == TruthStatus::VISIBLE && initObs.box.w > 0.0 && initObs.box.h > 0.0)
        box = initObs.box;
    }
    const double nx = std::clamp(box.x / w, 0.0, 1.0);
    const double ny = std::clamp(box.y / h, 0.0, 1.0);
    const double nw = std::clamp(box.w / w, 1e-6, 1.0 - nx);
    const double nh = std::clamp(box.h / h, 1e-6, 1.0 - ny);
    const auto result = control_.StartTruthTracking({nx, ny, nw, nh}, static_cast<int>(w), static_cast<int>(h));
    if (result.first)
    {
      boundTruthEntity_ = static_cast<gz::sim::Entity>(current->entity);
      boundTruthName_ = current->name;
      truthInitialBox_ = box;
      truthInitialDepth_ = current->depth;
      targetLos_ = targetLosEstimator_.Reset("target_changed");
    }
    reply(result.first, result.second);
  }
  else if (cmd == "set_angles")
  {
    const auto *yaw = v.Find("yaw"), *pitch = v.Find("pitch");
    if (!yaw || !pitch || yaw->type != json::Value::Type::NUM || pitch->type != json::Value::Type::NUM)
    { reply(false, "指定角需要yaw和pitch"); return; }
    std::lock_guard<std::mutex> lock(this->ctrlMutex_);
    const bool ok = control_.SetAngles(yaw->num, pitch->num);
    reply(ok, ok ? "" : "指定角非有限或超出机械行程");
  }
  else if (cmd == "track")
  {
    const json::Value *boxV = v.Find("box");
    if (!boxV || boxV->type != json::Value::Type::ARR || boxV->arr.size() != 4)
    {
      reply(false, "缺少选框参数");
      return;
    }
    std::array<double, 4> box{};
    for (int i = 0; i < 4; ++i)
    {
      if (boxV->arr[i].type != json::Value::Type::NUM ||
          !std::isfinite(boxV->arr[i].num))
      {
        reply(false, "选框必须为有限数值");
        return;
      }
      box[i] = boxV->arr[i].AsNum();
    }
    if (box[0] < 0 || box[1] < 0 || box[2] <= 0 || box[3] <= 0 ||
        box[0] + box[2] > 1 || box[1] + box[3] > 1)
    {
      reply(false, "选框必须位于归一化图像范围内");
      return;
    }
    std::optional<std::int64_t> requestedFrameSeq;
    if (const json::Value *seqV = v.Find("frame_seq"))
    {
      if (seqV->type != json::Value::Type::NUM || !std::isfinite(seqV->num) ||
          std::floor(seqV->num) != seqV->num || seqV->num < 0 ||
          seqV->num > static_cast<double>(std::numeric_limits<std::int64_t>::max()))
      {
        reply(false, "frame_seq 必须是非负整数");
        return;
      }
      requestedFrameSeq = static_cast<std::int64_t>(seqV->num);
    }
    double frameAge;
    {
      std::lock_guard<std::mutex> imgLock(this->imgMutex_);
      frameAge = std::chrono::duration<double>(
                   std::chrono::steady_clock::now().time_since_epoch()).count() -
                 this->frame_.arrive;
    }
    if (frameAge >= 0.5)
    {
      reply(false, "视频帧已超时，请等待新视频帧");
      return;
    }
    std::lock_guard<std::mutex> lock(this->ctrlMutex_);
    const ProcessedFrame *selectedFrame = this->processedFrames_.empty() ?
      nullptr : &this->processedFrames_.back();
    if (requestedFrameSeq)
    {
      const auto it = std::find_if(this->processedFrames_.rbegin(),
        this->processedFrames_.rend(), [&](const ProcessedFrame &_frame)
        {
          return _frame.seq == *requestedFrameSeq;
        });
      if (it == this->processedFrames_.rend())
      {
        reply(false, "指定视频帧已过期或尚未处理");
        return;
      }
      const double selectedAge = std::chrono::duration<double>(
        std::chrono::steady_clock::now().time_since_epoch()).count() - it->arrive;
      if (selectedAge >= 0.5)
      {
        reply(false, "指定视频帧已超时");
        return;
      }
      selectedFrame = &*it;
    }
    if (!selectedFrame || selectedFrame->bgr.empty())
    {
      reply(false, "尚无视频帧");
      return;
    }
    std::pair<bool, std::string> result;
    if (trackingBackend_ == TrackingBackend::SIM_TRUTH)
    {
      if (!selectedFrame->truthSynchronized)
      {
        reply(false, "选框视频帧尚未与仿真真值同步");
        return;
      }
      const Box selection{box[0] * selectedFrame->bgr.cols,
                          box[1] * selectedFrame->bgr.rows,
                          box[2] * selectedFrame->bgr.cols,
                          box[3] * selectedFrame->bgr.rows};
      const auto selected = SelectTruthTarget(
        selectedFrame->truthTargets, selection,
        selectedFrame->bgr.cols, selectedFrame->bgr.rows);
      if (!selected)
      {
        reply(false, "选框内没有飞机真值候选");
        return;
      }
      const auto &target = selectedFrame->truthTargets[*selected];
      if (!CanAcquire(target, selectedFrame->bgr.cols, selectedFrame->bgr.rows, discoveryRange_))
      { reply(false, "目标超过发现距离或不在画面内"); return; }
      const int frameW = selectedFrame->bgr.cols;
      const int frameH = selectedFrame->bgr.rows;
      std::array<double, 4> initNorm = box;
      Box initBox = selection;
      if (target.projected_box)
      {
        const auto initObs = MakeTruthObservation(
          target, selection, target.depth, frameW, frameH, selectedFrame->seq);
        if (initObs.status == TruthStatus::VISIBLE && initObs.box.w > 0.0 && initObs.box.h > 0.0)
        {
          initBox = initObs.box;
          const double nx = std::clamp(initBox.x / frameW, 0.0, 1.0);
          const double ny = std::clamp(initBox.y / frameH, 0.0, 1.0);
          const double nw = std::clamp(initBox.w / frameW, 1e-6, 1.0 - nx);
          const double nh = std::clamp(initBox.h / frameH, 1e-6, 1.0 - ny);
          initNorm = {nx, ny, nw, nh};
        }
      }
      result = this->control_.StartTruthTracking(initNorm, frameW, frameH);
      if (result.first)
      {
        boundTruthEntity_ = static_cast<gz::sim::Entity>(target.entity);
        boundTruthName_ = target.name;
        truthInitialBox_ = initBox;
        truthInitialDepth_ = target.depth;
        targetLos_ = targetLosEstimator_.Reset("target_changed");
        targetLosName_ = boundTruthName_;
      }
    }
    else
    {
      result = this->control_.StartTracking(
        selectedFrame->bgr, box, selectedFrame->bgr.cols,
        selectedFrame->bgr.rows);
      if (result.first)
      {
        boundTruthEntity_ = gz::sim::kNullEntity;
        boundTruthName_.clear();
        losBoundEntity_ = gz::sim::kNullEntity;
        losBindingReason_ = losTargetName_.empty() ? "target_unconfigured" :
          !selectedFrame->truthSynchronized ? "target_unsynchronized" :
          "target_selection_mismatch";
        if (!losTargetName_.empty() && selectedFrame->truthSynchronized)
        {
          const Box selection{box[0] * selectedFrame->bgr.cols,
                              box[1] * selectedFrame->bgr.rows,
                              box[2] * selectedFrame->bgr.cols,
                              box[3] * selectedFrame->bgr.rows};
          const auto selected = SelectTruthTarget(selectedFrame->truthTargets,
            selection, selectedFrame->bgr.cols, selectedFrame->bgr.rows);
          if (selected && selectedFrame->truthTargets[*selected].name == losTargetName_)
          {
            losBoundEntity_ = static_cast<gz::sim::Entity>(
              selectedFrame->truthTargets[*selected].entity);
            losBindingReason_ = "ok";
          }
        }
        targetLos_ = targetLosEstimator_.Reset("target_changed");
        targetLosName_ = losTargetName_;
      }
    }
    const auto &[ok, message] = result;
    reply(ok, message);
  }
  else if (cmd == "stop")
  {
    std::lock_guard<std::mutex> lock(this->ctrlMutex_);
    this->control_.Stop();
    reply(true, "");
  }
  else if (cmd == "home")
  {
    std::lock_guard<std::mutex> lock(this->ctrlMutex_);
    this->control_.GoHome();
    reply(true, "");
  }
  else if (cmd == "reset")
  {
    std::lock_guard<std::mutex> lock(this->ctrlMutex_);
    this->control_.GoHome();
    reply(true, "");
  }
  else if (cmd == "reset_axis")
  {
    const json::Value *axisV = v.Find("axis");
    const std::string axis = axisV ? axisV->AsStr() : "";
    if (axis != "yaw" && axis != "pitch")
    {
      reply(false, "axis 必须为 yaw 或 pitch");
      return;
    }
    std::lock_guard<std::mutex> lock(this->ctrlMutex_);
    if (!this->hasJointSample_)
    {
      reply(false, "尚无关节采样");
      return;
    }
    if (!this->control_.ResetAxis(axis, this->latestJointSample_))
    {
      reply(false, "轴零位不可达");
      return;
    }
    reply(true, "");
  }
  else if (cmd == "manual")
  {
    if (v.Find("roll"))
    {
      reply(false, "两轴吊舱不支持 roll");
      return;
    }
    for (const char *key :
         {"yaw", "pitch"
         })
    {
      const json::Value *x = v.Find(key);
      if (x && (x->type != json::Value::Type::NUM || !std::isfinite(x->num)))
      {
        reply(false, "手动角速度必须为有限数值");
        return;
      }
    }
    auto num = [&](const char *_k)
    {
      const json::Value *x = v.Find(_k);
      return x ? x->AsNum() : 0.0;
    };
    std::lock_guard<std::mutex> lock(this->ctrlMutex_);
    if (!this->hasJointSample_)
    {
      reply(false, "尚无关节采样");
      return;
    }
    const double watchdogNow = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
    this->control_.Manual(num("yaw"), num("pitch"), watchdogNow);
    reply(true, "");
    this->manualReceived_ = std::chrono::steady_clock::now();
  }
  else if (cmd == "reset_fault")
  {
    std::lock_guard<std::mutex> lock(this->ctrlMutex_);
    this->control_.ResetFault();
    reply(true, "");
  }
  else if (cmd == "ping")
  {
    reply(true, "");
  }
  else
  {
    reply(false, "未知指令 " + cmd);
  }
}

void GimbalController::PreUpdate(const gz::sim::UpdateInfo &_info,
                                 gz::sim::EntityComponentManager &_ecm)
{
  if (!configured_ || this->modelEntity_ == gz::sim::kNullEntity)
    return;

  const double now =
    std::chrono::duration<double>(_info.simTime).count();
  const double dt = std::chrono::duration<double>(_info.dt).count();
  if (_info.paused)
  {
    this->controlSchedule_.Update(now, true);
    this->telemetrySchedule_.Update(std::chrono::steady_clock::now(), now, true);
    std::lock_guard<std::mutex> lock(this->ctrlMutex_);
    this->targetLos_ = this->targetLosEstimator_.Reset("time_paused");
    return;
  }
  if (this->startTime_ < 0.0)
    this->startTime_ = now;

  // ---- 读取关节 ----
  JointSample js;
  bool mechanicalValid = true;
  double *pos[2] = {&js.yaw, &js.pitch};
  double *vel[2] = {&js.yaw_vel, &js.pitch_vel};
  for (int i = 0; i < 2; ++i)
  {
    const auto *p = _ecm.Component<gz::sim::components::JointPosition>(jointEntities_[i]);
    const auto *v = _ecm.Component<gz::sim::components::JointVelocity>(jointEntities_[i]);
    if (!p || !v || p->Data().empty() || v->Data().empty() ||
        !std::isfinite(p->Data()[0]) || !std::isfinite(v->Data()[0]))
      mechanicalValid = false;
    else
    {
      *pos[i] = p->Data()[0];
      *vel[i] = v->Data()[0];
    }
  }
  if (!mechanicalValid)
  {
    // 缺少真实物理测量时停车，不把初始化的零值发布为机械遥测。
    std::lock_guard<std::mutex> lock(this->ctrlMutex_);
    this->hasJointSample_ = false;
    this->hasPrevJs_ = false;
    this->lastCmd_ = {0.0, 0.0};
    for (const auto joint : jointEntities_)
      if (auto *cmd = _ecm.Component<gz::sim::components::JointVelocityCmd>(joint))
        cmd->Data() = {0.0};
    return;
  }

  {
    std::lock_guard<std::mutex> lock(this->ctrlMutex_);
    if (this->mountDynamic_)
    {
      const auto rotation = gz::sim::worldPose(this->mountEntity_, _ecm).Rot();
      const auto current = MatMul(Rz(rotation.Yaw()),
        MatMul(Ry(rotation.Pitch()), Rx(rotation.Roll())));
      gz::sim::Link mountLink(this->mountEntity_);
      const auto worldVelocity = mountLink.WorldAngularVelocity(_ecm);
      if (worldVelocity && std::isfinite(worldVelocity->X()) &&
          std::isfinite(worldVelocity->Y()) && std::isfinite(worldVelocity->Z()))
      {
        this->cfg_.mount_angular_velocity = WorldAngularVelocityInMount(
          current, {worldVelocity->X(), worldVelocity->Y(), worldVelocity->Z()});
        this->mountRateFallback_.Observe(current);
      }
      else
      {
        this->cfg_.mount_angular_velocity =
          this->mountRateFallback_.Update(current, dt);
      }
      this->mountWorldRotation_ = current;
      this->cfg_.mount_world_rotation = this->mountWorldRotation_;
      this->control_.Configure(this->cfg_);
    }
    this->latestJointSample_ = js;
    this->hasJointSample_ = true;
  }

  // 角加速度（平滑）
  if (this->hasPrevJs_ && dt > 1e-6)
  {
    const double a[2] = {(js.yaw_vel - this->prevJs_.yaw_vel) / dt,
                         (js.pitch_vel - this->prevJs_.pitch_vel) / dt
                        };
    for (int i = 0; i < 2; ++i)
      this->accel_[i] = 0.85 * this->accel_[i] + 0.15 * a[i];
  }
  this->prevJs_ = js;
  this->hasPrevJs_ = true;

  // ---- 控制循环 ----
  std::array<double, 2> cmd{0.0, 0.0};
  const bool ranControl = this->controlSchedule_.Update(now);
  if (ranControl)
  {
    // 取最新图像 -> BGR（仅在新帧时转换）
    cv::Mat bgr;
    std::int64_t processedSeq{-1};
    double processedArrive{0.0};
    double processedSimStamp{0.0};
    {
      std::lock_guard<std::mutex> imgLock(this->imgMutex_);
      if (this->frame_.valid && this->frame_.seq != this->lastProcessedSeq_ &&
          this->frame_.width > 0 && this->frame_.height > 0)
      {
        const int w = this->frame_.width;
        const int h = this->frame_.height;
        const std::size_t need =
          static_cast<std::size_t>(w) * h * 3u;
        if (this->frame_.rgb.size() >= need)
        {
          const cv::Mat rgb(h, w, CV_8UC3,
                            const_cast<char *>(this->frame_.rgb.data()));
          cv::cvtColor(rgb, bgr, cv::COLOR_RGB2BGR);
          processedSeq = this->frame_.seq;
          processedArrive = this->frame_.arrive;
          processedSimStamp = this->frame_.simStamp;
        }
        this->lastProcessedSeq_ = this->frame_.seq;
        this->meanSeq_ = this->frame_.seq;
      }
    }

    bool truthSynchronized = false;
    std::vector<TruthProjection> truthTargets;
    std::optional<TruthSnapshot> snapshot;
    if (!bgr.empty())
    {
      {
        std::lock_guard<std::mutex> truthLock(this->truthMutex_);
        if (!this->truthHistory_.empty())
        {
          const auto closest = std::min_element(
            this->truthHistory_.begin(), this->truthHistory_.end(),
            [&](const TruthSnapshot &a, const TruthSnapshot &b)
            {
              return std::abs(a.simStamp - processedSimStamp) <
                     std::abs(b.simStamp - processedSimStamp);
            });
          if (std::abs(closest->simStamp - processedSimStamp) <= 0.05)
            snapshot = *closest;
        }
      }
      if (snapshot)
      {
        truthSynchronized = true;
        for (const auto &target : snapshot->targets)
        {
          const auto relative = snapshot->cameraPose.Rot().RotateVectorReverse(
            target.position - snapshot->cameraPose.Pos());
          std::optional<TruthProjection> projection;
          if (target.hasBounds)
          {
            std::array<Vec3, 8> sensorCorners{};
            for (std::size_t i = 0; i < target.worldCorners.size(); ++i)
            {
              const auto cornerRel = snapshot->cameraPose.Rot().RotateVectorReverse(
                target.worldCorners[i] - snapshot->cameraPose.Pos());
              sensorCorners[i] = {cornerRel.X(), cornerRel.Y(), cornerRel.Z()};
            }
            projection = ProjectTruthTargetCalibratedBounds(
              static_cast<std::uint64_t>(target.entity), target.name,
              {relative.X(), relative.Y(), relative.Z()}, sensorCorners,
              bgr.cols, bgr.rows, cfg_.fx, cfg_.fy, cfg_.cx, cfg_.cy,
              cameraNear_, cameraFar_);
          }
          else
          {
            projection = ProjectTruthTargetCalibrated(
              static_cast<std::uint64_t>(target.entity), target.name,
              {relative.X(), relative.Y(), relative.Z()}, bgr.cols, bgr.rows,
              cfg_.fx, cfg_.fy, cfg_.cx, cfg_.cy, cameraNear_, cameraFar_);
          }
          if (projection)
            truthTargets.push_back(*projection);
        }
      }
    }

    std::lock_guard<std::mutex> lock(this->ctrlMutex_);
    if (!bgr.empty())
    {
      this->latestBgr_ = bgr.clone();
      this->latestWidth_ = bgr.cols;
      this->latestHeight_ = bgr.rows;
      this->processedFrames_.push_back(
        ProcessedFrame{processedSeq, this->latestBgr_, processedArrive,
                       truthSynchronized, truthTargets, snapshot});
      while (this->processedFrames_.size() > 4)
        this->processedFrames_.pop_front();
    }
    const bool newFrame = !bgr.empty();
    const cv::Mat &useImg = newFrame ? bgr : this->latestBgr_;
    const int useW = newFrame ? bgr.cols : this->latestWidth_;
    const int useH = newFrame ? bgr.rows : this->latestHeight_;
    const auto steadyNow = std::chrono::steady_clock::now();
    const double watchdogNow = std::chrono::duration<double>(
                                 steadyNow.time_since_epoch()).count();
    if (this->control_.mode() == Mode::MANUAL &&
        std::chrono::duration<double>(steadyNow - this->manualReceived_).count()
        >= cfg_.manual_timeout_s)
      this->control_.WatchdogStop();
    TruthObservation truthObservation;
    const TruthObservation *truth = nullptr;
    if (trackingBackend_ == TrackingBackend::SIM_TRUTH && newFrame)
    {
      truth = &truthObservation;
      if (truthSynchronized)
      {
        truthObservation.status = TruthStatus::INVISIBLE;
        truthObservation.frame_seq = processedSeq;
        const auto target = std::find_if(
          truthTargets.begin(), truthTargets.end(),
          [&](const TruthProjection &projection)
          {
            return projection.entity ==
              static_cast<std::uint64_t>(boundTruthEntity_);
          });
        if (target != truthTargets.end())
          truthObservation = MakeTruthObservation(
            *target, truthInitialBox_, truthInitialDepth_, useW, useH,
            processedSeq);
      }
    }
    cmd = this->control_.Step(now, newFrame && !useImg.empty(), useImg, useW,
                              useH, js, watchdogNow, processedSeq, truth);
    if (this->control_.mode() != Mode::TRACK)
    {
      boundTruthEntity_ = gz::sim::kNullEntity;
      boundTruthName_.clear();
      truthInitialDepth_ = 0;
      losBoundEntity_ = gz::sim::kNullEntity;
      losBindingReason_ = "target_unbound";
    }
  }

  // ---- 写入关节速度指令（每步写入，物理系统在 Update 中应用后清零）----
  if (ranControl)
  {
    for (int i = 0; i < 2; ++i)
      this->lastCmd_[i] = cmd[i];
  }
  for (int i = 0; i < 2; ++i)
  {
    const double rateLimit = JointRateLimit(this->cfg_.max_rate_dps);
    this->lastCmd_[i] = std::isfinite(this->lastCmd_[i]) ?
      std::clamp(this->lastCmd_[i], -rateLimit, rateLimit) : 0.0;
    const double v = this->lastCmd_[i] * kDeg2Rad;
    auto comp =
      _ecm.Component<gz::sim::components::JointVelocityCmd>(jointEntities_[i]);
    if (!comp)
    {
      _ecm.CreateComponent(jointEntities_[i],
                           gz::sim::components::JointVelocityCmd({v}));
    }
    else
    {
      auto &d = comp->Data();
      if (d.empty())
        d.push_back(v);
      else
        d[0] = v;
    }
  }

  // ---- 遥测 ----
  const auto telemetryTick = this->telemetrySchedule_.Update(
    std::chrono::steady_clock::now(), now);
  if (telemetryTick.warn_rate_limited)
    gzwarn << "[zhongke_d80] 真实物理更新频率约 " << telemetryTick.physical_step_hz
           << " Hz，低于遥测配置 " << telemetryHz_
           << " Hz；仅发布每步最新姿态，无法达到配置频率\n";
  if (telemetryTick.publish)
  {
    Frame f;
    {
      std::lock_guard<std::mutex> imgLock(this->imgMutex_);
      f = this->frame_;
    }
    this->PublishTelemetry(now, js, this->accel_, f.width, f.height, f);
  }
}

void GimbalController::PublishTelemetry(double _now, const JointSample &_js,
                                        const std::array<double, 2> &_accel,
                                        int _width, int _height,
                                        const Frame &_frame)
{
  using json::Num;
  std::lock_guard<std::mutex> lock(this->ctrlMutex_);
  GimbalControl &c = this->control_;
  if (!losObserverCgModel_)
    targetLos_ = targetLosEstimator_.Reset("observer_cg_unconfigured");
  else if (c.mode() != Mode::TRACK)
    targetLos_ = targetLosEstimator_.Reset("target_unbound");
  else if (targetLos_.sim_stamp && *targetLos_.sim_stamp > _now)
    targetLos_ = targetLosEstimator_.Reset("time_reset");
  else if (targetLos_.sim_stamp && _now - *targetLos_.sim_stamp > 0.5)
    targetLos_ = targetLosEstimator_.Reset("time_gap");

  const Mat3 rCam = OpticalRotation(_js.yaw, _js.pitch, cfg_.sensor_rotation);
  const auto qBody = QuatFromR(rCam), qWorld = QuatFromR(MatMul(mountWorldRotation_, rCam)), qMount = QuatFromR(mountWorldRotation_);
  const auto rpyBody = RToRpyDeg(rCam), rpyWorld = RToRpyDeg(MatMul(mountWorldRotation_, rCam));
  const auto los = MatVec(rCam, {1, 0, 0});
  const bool singular = Singular(_js.pitch);
  const auto &lf = c.limit_flags();
  const auto &cmd = c.cmd();

  std::ostringstream os;
  os << std::setprecision(std::numeric_limits<double>::max_digits10);
  os << "{\"type\":\"telemetry\",\"source\":\"gazebo_plugin\""
     << ",\"model_name\":\"" << json::Escape(modelName_)
     << "\",\"config_hash\":\"" << json::Escape(configHash_) << "\""
     << ",\"configured\":true,\"motor_enabled\":true"
     << ",\"mechanical_valid\":"
     << (std::isfinite(_js.yaw) && std::isfinite(_js.pitch) &&
         std::isfinite(_js.yaw_vel) && std::isfinite(_js.pitch_vel) ? "true" : "false")
     << ",\"camera_ready\":" << (_frame.valid &&
       std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count() - _frame.arrive < .5 ? "true" : "false")
     << ",\"image_width\":" << cameraWidth_ << ",\"image_height\":" << cameraHeight_
     << ",\"optics\":{\"fx\":" << cfg_.fx << ",\"fy\":" << cfg_.fy
     << ",\"cx\":" << cfg_.cx << ",\"cy\":" << cfg_.cy
     << ",\"hfov_deg\":" << cameraHfov_*kRad2Deg
     << ",\"vfov_deg\":" << 2*std::atan(cameraHeight_/(2*cfg_.fy))*kRad2Deg << "}"
     << ",\"telemetry_hz\":"
     << std::setprecision(std::numeric_limits<double>::max_digits10) << telemetryHz_
     << ",\"telemetry_clock\":\"steady\""
     << ",\"mount\":{\"mode\":\"" << mountMode_ << "\",\"static\":"
     << (mountDynamic_ ? "false" : "true") << ",\"quat_world\":["
     << PreciseNumber(qMount[0]) << "," << PreciseNumber(qMount[1]) << ","
     << PreciseNumber(qMount[2]) << "," << PreciseNumber(qMount[3]) << "]}"
     << ",\"ts_mono\":" << Num(_now, 6)
     << ",\"sim_uptime\":" << Num(_now - this->startTime_, 1)
     << ",\"mode\":\"" << ToString(c.mode()) << "\""
     << ",\"tracking\":{\"state\":\"" << ToString(c.track_state())
     << "\",\"backend\":\"" << ToString(trackingBackend_)
     << "\",\"fault\":";
  if (c.fault_reason().empty())
    os << "null";
  else
    os << "\"" << json::Escape(c.fault_reason()) << "\"";
  os << ",\"message\":";
  if (c.client_message().empty())
    os << "null";
  else
    os << "\"" << json::Escape(c.client_message()) << "\"";
  os << ",\"valid_frames\":" << c.valid_frames()
     << ",\"invalid_frames\":" << c.invalid_frames();
  const char *constraint = c.mode() != Mode::TRACK ? "NONE" :
    singular ? "SINGULAR" : (lf[0] || lf[1]) ? "LIMITED" :
    c.saturated() ? "RATE_LIMITED" : "NONE";
  os << ",\"constraint\":\"" << constraint << "\"}";

  os << ",\"stability\":{\"state\":\"" << ToString(c.stability())
     << "\",\"center_err_deg\":" << Num(c.center_err_deg(), 3) << "}";

  os << ",\"target\":{\"valid\":" << (c.target_valid() ? "true" : "false")
     << ",\"entity_id\":";
  if (boundTruthEntity_ == gz::sim::kNullEntity)
    os << "null";
  else
    os << static_cast<std::uint64_t>(boundTruthEntity_);
  os << ",\"entity_name\":";
  if (boundTruthName_.empty())
    os << "null";
  else
    os << "\"" << json::Escape(boundTruthName_) << "\"";
  if (c.has_target_box())
  {
    const Box &b = c.target_box();
    os << ",\"box_px\":[" << Num(b.x, 1) << "," << Num(b.y, 1) << ","
       << Num(b.w, 1) << "," << Num(b.h, 1) << "]";
    if (_width > 0 && _height > 0)
      os << ",\"box_norm\":[" << Num(b.x / _width, 5) << ","
         << Num(b.y / _height, 5) << "," << Num(b.w / _width, 5) << ","
         << Num(b.h / _height, 5) << "]";
    else
      os << ",\"box_norm\":null";
  }
  else
  {
    os << ",\"box_px\":null,\"box_norm\":null";
  }
  const auto &miss = c.target_miss();
  os << ",\"miss\":{\"valid\":" << (miss.valid ? "true" : "false");
  if (miss.valid)
  {
    os << ",\"center_px\":[" << Num(miss.center_px[0], 2) << ","
       << Num(miss.center_px[1], 2) << "]"
       << ",\"offset_px\":[" << Num(miss.offset_px[0], 2) << ","
       << Num(miss.offset_px[1], 2) << "]"
       << ",\"offset_deg\":[" << Num(miss.offset_deg[0], 4) << ","
       << Num(miss.offset_deg[1], 4) << "]"
       << ",\"frame_seq\":";
    if (miss.frame_seq >= 0)
      os << miss.frame_seq;
    else
      os << "null";
  }
  else
    os << ",\"center_px\":null,\"offset_px\":null,\"offset_deg\":null,\"frame_seq\":null";
  os << "}}";

  os << ",\"truth_candidates\":[";
  bool firstCandidate = true;
  if (!processedFrames_.empty())
  {
    const auto &f = processedFrames_.back();
    const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
    if (f.truthSynchronized && f.snapshot && wall - f.arrive < cfg_.frame_stop_timeout_s)
      for (const auto &target : f.snapshot->targets)
      {
        const auto projection = std::find_if(f.truthTargets.begin(), f.truthTargets.end(),
          [&](const TruthProjection &p) { return p.entity == target.entity; });
        const auto relative = f.snapshot->cameraPose.Rot().RotateVectorReverse(
          target.position - f.snapshot->cameraPose.Pos());
        const bool visible = projection != f.truthTargets.end() &&
          CanAcquire(*projection, f.bgr.cols, f.bgr.rows, std::numeric_limits<double>::max());
        if (!firstCandidate) os << ",";
        firstCandidate = false;
        os << "{\"name\":\"" << json::Escape(target.name) << "\",\"entity_id\":"
           << target.entity << ",\"frame_seq\":" << f.seq
           << ",\"snapshot_seq\":" << f.snapshot->seq
           << ",\"sim_time\":" << Num(f.snapshot->simStamp,9)
           << ",\"arrival_monotonic\":" << Num(f.arrive,9)
           << ",\"entity_position\":[" << PreciseNumber(target.position.X()) << ","
           << PreciseNumber(target.position.Y()) << "," << PreciseNumber(target.position.Z())
           << "],\"camera_optical_center\":[" << PreciseNumber(f.snapshot->cameraPose.Pos().X()) << ","
           << PreciseNumber(f.snapshot->cameraPose.Pos().Y()) << "," << PreciseNumber(f.snapshot->cameraPose.Pos().Z())
           << "],\"center_px\":";
        if (projection != f.truthTargets.end())
          os << "[" << Num(projection->center_x,6) << "," << Num(projection->center_y,6) << "]";
        else os << "null";
        os << ",\"box_px\":";
        if (visible)
        {
          const auto box = MakeTruthObservation(*projection,
            {0,0,std::min(32.0,static_cast<double>(f.bgr.cols)),std::min(32.0,static_cast<double>(f.bgr.rows))},
            projection->depth,f.bgr.cols,f.bgr.rows,f.seq).box;
          os << "[" << Num(box.x,6) << "," << Num(box.y,6) << ","
             << Num(box.w,6) << "," << Num(box.h,6) << "]";
        }
        else os << "null";
        const double sourceRange = projection != f.truthTargets.end() ? projection->range_m :
          std::hypot(relative.X(), relative.Y(), relative.Z());
        os << ",\"range_m\":" << PreciseNumber(CanonicalDiscoveryRange(sourceRange, discoveryRange_))
           << ",\"depth_m\":" << PreciseNumber(relative.X())
           << ",\"valid\":" << (visible ? "true" : "false") << "}";
      }
  }
  os << "]";
  os << ",\"protocol_version\":1,\"angle_convention\":\"motion_head_joint_right_positive\",\"singular\":" << (singular ? "true" : "false")
     << ",\"los_mount\":[" << Num(los.x, 6) << "," << Num(los.y, 6) << "," << Num(los.z, 6) << "]";
  os << ",\"target_los\":{\"valid\":" << (targetLos_.valid ? "true" : "false")
     << ",\"frame\":\"NED\",\"observer_reference\":\"aircraft_nominal_cg\",\"target_name\":";
  if (targetLosName_.empty())
    os << "null";
  else
    os << "\"" << json::Escape(targetLosName_) << "\"";
  auto numberOrNull = [&](const std::optional<double> &value)
  {
    if (value && std::isfinite(*value))
      os << Num(*value, 9);
    else
      os << "null";
  };
  auto vectorOrNull = [&](const std::optional<Vec3> &value)
  {
    if (value && std::isfinite(value->x) && std::isfinite(value->y) &&
        std::isfinite(value->z))
      os << "[" << Num(value->x, 9) << "," << Num(value->y, 9)
         << "," << Num(value->z, 9) << "]";
    else
      os << "null";
  };
  os << ",\"sim_stamp\":";
  numberOrNull(targetLos_.sim_stamp);
  os << ",\"yaw_rate_dps\":";
  numberOrNull(targetLos_.yaw_rate_dps);
  os << ",\"pitch_rate_dps\":";
  numberOrNull(targetLos_.pitch_rate_dps);
  os << ",\"omega_valid\":" << (targetLos_.omega_valid ? "true" : "false")
     << ",\"omega_reason\":\"" << json::Escape(targetLos_.omega_reason)
     << "\",\"omega_ned_dps\":";
  vectorOrNull(targetLos_.omega_ned_dps);
  os << ",\"relative_position_ned_m\":";
  vectorOrNull(targetLos_.relative_position_ned_m);
  os << ",\"relative_velocity_ned_mps\":";
  vectorOrNull(targetLos_.relative_velocity_ned_mps);
  os << ",\"reason\":\"" << json::Escape(targetLos_.reason) << "\"}";
  const double positions[2] = {_js.yaw, _js.pitch}, velocities[2] = {_js.yaw_vel, _js.pitch_vel};
  const char *names[2] = {"yaw", "pitch"};
  for (const char *field :
       {"attitude_deg", "joints_deg"
       })
  {
    os << ",\"" << field << "\":{";
    for (int i = 0; i < 2; ++i)
    {
      if (i)
        os << ",";
      os << "\"" << names[i] << "\":{\"pos\":" << Num(positions[i]*kRad2Deg, 9)
         << ",\"vel\":" << Num(velocities[i]*kRad2Deg, 9) << ",\"acc\":" << Num(_accel[i]*kRad2Deg, 9) << "}";
    }
    os << "}";
  }
  os << ",\"camera\":{\"quat_body\":[" << PreciseNumber(qBody[0]) << ","
     << PreciseNumber(qBody[1]) << "," << PreciseNumber(qBody[2]) << "," << PreciseNumber(qBody[3])
     << "],\"rpy_body_deg\":[" << Num(rpyBody[0], 3) << ","
     << Num(rpyBody[1], 3) << "," << Num(rpyBody[2], 3)
     << "],\"quat_world\":[" << PreciseNumber(qWorld[0]) << "," << PreciseNumber(qWorld[1])
     << "," << PreciseNumber(qWorld[2]) << "," << PreciseNumber(qWorld[3])
     << "],\"rpy_world_deg\":[" << Num(rpyWorld[0], 3) << ","
     << Num(rpyWorld[1], 3) << "," << Num(rpyWorld[2], 3)
     << "],\"frame_seq\":" << this->meanSeq_ << "}";

  os << ",\"limits\":{\"yaw\":" << (lf[0] ? "true" : "false")
     << ",\"pitch\":" << (lf[1] ? "true" : "false")
     << ",\"saturated\":" << (c.saturated() ? "true" : "false") << "}";

  os << ",\"cmd_dps\":{\"yaw\":" << Num(cmd[0], 3)
     << ",\"pitch\":" << Num(cmd[1], 3)
     << "}";

  os << ",\"frame\":{\"seq\":" << _frame.seq
     << ",\"sim_stamp\":" << Num(_frame.simStamp, 6)
     << ",\"t0_mono\":" << Num(_frame.simStamp, 6)
     << ",\"arrive_mono\":" << Num(_frame.arrive, 6) << "}}";

  gz::msgs::StringMsg msg;
  msg.set_data(os.str());
  this->telemetryPub_.Publish(msg);
}

}  // namespace zhongke_d80

GZ_ADD_PLUGIN(zhongke_d80::GimbalController, gz::sim::System,
              gz::sim::ISystemConfigure, gz::sim::ISystemPreUpdate,
              gz::sim::ISystemPostUpdate)
GZ_ADD_PLUGIN_ALIAS(zhongke_d80::GimbalController, "zhongke_d80::GimbalController")
