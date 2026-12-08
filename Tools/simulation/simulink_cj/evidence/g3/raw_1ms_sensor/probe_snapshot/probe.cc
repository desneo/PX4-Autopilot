// Gazebo 8 外部根运动探针：命令只在 PreUpdate 写入，PostUpdate 只读测量。
// 本探针不修正物理步后的误差，不驱动云台关节，也不将模型设为 static。
#include <gz/common/Console.hh>
#include <gz/math/Pose3.hh>
#include <gz/math/Quaternion.hh>
#include <gz/math/Vector3.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Camera.hh>
#include <gz/sim/components/JointPosition.hh>
#include <gz/sim/components/JointVelocity.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <sdf/Element.hh>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <limits>
#include <memory>
#include <string>

namespace cj_g3
{
namespace
{
using gz::math::Pose3d;
using gz::math::Quaterniond;
using gz::math::Vector3d;
using gz::sim::Entity;
constexpr double kDerivativeStep = 1e-5;

double Seconds(const std::chrono::steady_clock::duration &_time)
{
  return std::chrono::duration<double>(_time).count();
}

template <typename T>
T Option(const std::shared_ptr<const sdf::Element> &_sdf,
         const std::string &_name, const T &_fallback)
{
  return _sdf && _sdf->HasElement(_name) ? _sdf->Get<T>(_name) : _fallback;
}

Pose3d TrajectoryPose(double _time)
{
  if (_time < 2.0)
    return Pose3d(0, 0, 5, 0, 0, 0);
  const double tau = std::min(_time, 10.0) - 2.0;
  return Pose3d(0.3 * (1.0 - std::cos(0.5 * tau)), 0, 5,
                0.08 * std::sin(0.8 * tau),
                0.06 * std::sin(0.6 * tau),
                0.1 * std::sin(0.5 * tau));
}

struct State
{
  Pose3d pose;
  Vector3d linear{0, 0, 0};
  Vector3d angular{0, 0, 0};
};

State Trajectory(double _time)
{
  State result;
  result.pose = TrajectoryPose(_time);
  if (_time < 2.0 || _time >= 10.0)
    return result;

  // 在运动段端点使用单边差分；世界角速度由 q(t+h)*q(t-h)^-1 求得。
  const double before = std::max(2.0, _time - kDerivativeStep);
  const double after = std::min(10.0, _time + kDerivativeStep);
  const double span = after - before;
  const auto a = TrajectoryPose(before);
  const auto b = TrajectoryPose(after);
  result.linear = (b.Pos() - a.Pos()) / span;
  Quaterniond delta = b.Rot() * a.Rot().Inverse();
  delta.Normalize();
  if (delta.W() < 0)
    delta = Quaterniond(-delta.W(), -delta.X(), -delta.Y(), -delta.Z());
  const Vector3d vector(delta.X(), delta.Y(), delta.Z());
  const double norm = vector.Length();
  if (norm > 1e-14)
    result.angular = vector * (2.0 * std::atan2(norm, delta.W()) / (span * norm));
  else
    result.angular = vector * (2.0 / span);
  return result;
}

Vector3d MissingVector()
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  return Vector3d(nan, nan, nan);
}

void PoseHeader(std::ostream &_out, const std::string &_prefix)
{
  for (const auto *field : {"px", "py", "pz", "qw", "qx", "qy", "qz"})
    _out << ',' << _prefix << '_' << field;
}

void VectorHeader(std::ostream &_out, const std::string &_prefix)
{
  for (const auto *field : {"x", "y", "z"})
    _out << ',' << _prefix << '_' << field;
}

void WriteVector(std::ostream &_out, const Vector3d &_value)
{
  _out << ',' << _value.X() << ',' << _value.Y() << ',' << _value.Z();
}

void WritePose(std::ostream &_out, const Pose3d &_value)
{
  WriteVector(_out, _value.Pos());
  _out << ',' << _value.Rot().W() << ',' << _value.Rot().X()
       << ',' << _value.Rot().Y() << ',' << _value.Rot().Z();
}

void WriteMissingPose(std::ostream &_out)
{
  for (int i = 0; i < 7; ++i)
    _out << ',' << std::numeric_limits<double>::quiet_NaN();
}

struct LinkSample
{
  Pose3d pose;
  Vector3d linear;
  Vector3d angular;
  bool velocityAvailable{false};
};

LinkSample SampleLink(Entity _entity,
                      const gz::sim::EntityComponentManager &_ecm)
{
  const gz::sim::Link link(_entity);
  const auto linear = link.WorldLinearVelocity(_ecm);
  const auto angular = link.WorldAngularVelocity(_ecm);
  return {link.WorldPose(_ecm).value_or(gz::sim::worldPose(_entity, _ecm)),
          linear.value_or(MissingVector()), angular.value_or(MissingVector()),
          linear.has_value() && angular.has_value()};
}

void WriteLink(std::ostream &_out, const LinkSample &_sample)
{
  WritePose(_out, _sample.pose);
  WriteVector(_out, _sample.linear);
  WriteVector(_out, _sample.angular);
}

double JointValue(Entity _entity,
                  const gz::sim::EntityComponentManager &_ecm, bool _velocity)
{
  if (_velocity)
  {
    const auto *component = _ecm.Component<gz::sim::components::JointVelocity>(_entity);
    if (component && !component->Data().empty())
      return component->Data()[0];
  }
  else
  {
    const auto *component = _ecm.Component<gz::sim::components::JointPosition>(_entity);
    if (component && !component->Data().empty())
      return component->Data()[0];
  }
  return std::numeric_limits<double>::quiet_NaN();
}
}  // namespace

class Probe final : public gz::sim::System,
                    public gz::sim::ISystemConfigure,
                    public gz::sim::ISystemConfigurePriority,
                    public gz::sim::ISystemPreUpdate,
                    public gz::sim::ISystemPostUpdate
{
 public:
  gz::sim::System::PriorityType ConfigurePriority() override { return -100; }

  void Configure(const Entity &_entity,
                 const std::shared_ptr<const sdf::Element> &_sdf,
                 gz::sim::EntityComponentManager &_ecm,
                 gz::sim::EventManager &) override
  {
    this->model = gz::sim::Model(_entity);
    const auto mode = Option<std::string>(_sdf, "mode", "raw");
    const auto log = Option<std::string>(_sdf, "log", "");
    if (!this->model.Valid(_ecm) || mode != "raw" || log.empty())
    {
      gzerr << "G3PrescribedProbe 需要挂在 model、mode=raw，并指定 <log>。\n";
      return;
    }
    this->base = this->model.LinkByName(_ecm,
        Option<std::string>(_sdf, "base_link", "base_link"));
    this->mount = this->model.LinkByName(_ecm,
        Option<std::string>(_sdf, "mount_link", "mount_link"));
    this->camera = this->model.LinkByName(_ecm,
        Option<std::string>(_sdf, "camera_link", "camera_link"));
    this->yaw = this->model.JointByName(_ecm,
        Option<std::string>(_sdf, "yaw_joint", "yaw_joint"));
    this->pitch = this->model.JointByName(_ecm,
        Option<std::string>(_sdf, "pitch_joint", "pitch_joint"));
    this->sensorName = Option<std::string>(_sdf, "camera_sensor_name", "");
    if (this->base == gz::sim::kNullEntity || this->mount == gz::sim::kNullEntity ||
        this->camera == gz::sim::kNullEntity || this->yaw == gz::sim::kNullEntity ||
        this->pitch == gz::sim::kNullEntity)
    {
      gzerr << "G3PrescribedProbe 未找到三个 link 或两个 joint；请核对可配置名称。\n";
      return;
    }
    this->forceX = Option<double>(_sdf, "force_x", 3.0);
    this->forceY = Option<double>(_sdf, "force_y", -2.0);
    this->torqueZ = Option<double>(_sdf, "torque_z", 0.2);
    for (const Entity entity : {this->base, this->mount, this->camera})
      gz::sim::Link(entity).EnableVelocityChecks(_ecm);
    for (const Entity entity : {this->yaw, this->pitch})
    {
      if (!_ecm.Component<gz::sim::components::JointPosition>(entity))
        _ecm.CreateComponent(entity, gz::sim::components::JointPosition());
      if (!_ecm.Component<gz::sim::components::JointVelocity>(entity))
        _ecm.CreateComponent(entity, gz::sim::components::JointVelocity());
    }
    this->stream.open(log, std::ios::out | std::ios::trunc);
    if (!this->stream)
    {
      gzerr << "G3PrescribedProbe 无法打开 CSV：" << log << '\n';
      return;
    }
    this->stream << std::setprecision(17);
    this->stream << "time,dt,command_time,disturbance_id";
    PoseHeader(this->stream, "expected_root");
    VectorHeader(this->stream, "expected_root_vw");
    VectorHeader(this->stream, "expected_root_ww");
    PoseHeader(this->stream, "command_root");
    VectorHeader(this->stream, "command_root_vw");
    VectorHeader(this->stream, "command_root_ww");
    PoseHeader(this->stream, "actual_model");
    for (const auto *name : {"root", "mount", "camera"})
    {
      PoseHeader(this->stream, std::string("actual_") + name);
      VectorHeader(this->stream, std::string("actual_") + name + "_vw");
      VectorHeader(this->stream, std::string("actual_") + name + "_ww");
    }
    this->stream << ",camera_sensor_present";
    PoseHeader(this->stream, "actual_camera_sensor");
    VectorHeader(this->stream, "actual_camera_sensor_x_axis_w");
    VectorHeader(this->stream, "rigid_mount_vw_from_actual_root");
    VectorHeader(this->stream, "rigid_mount_vw_from_expected_root");
    this->stream << ",yaw_position,yaw_velocity,pitch_position,pitch_velocity";
    VectorHeader(this->stream, "disturbance_force_w");
    VectorHeader(this->stream, "disturbance_torque_w");
    this->stream << ",root_velocity_available,mount_velocity_available,camera_velocity_available\n";
    this->stream.flush();
    this->ready = true;
    gzmsg << "G3PrescribedProbe raw CSV：" << log << "；默认系统优先级 -100。\n";
  }

  void PreUpdate(const gz::sim::UpdateInfo &_info,
                 gz::sim::EntityComponentManager &_ecm) override
  {
    if (!this->ready || _info.paused || _info.dt <= _info.dt.zero())
      return;
    this->commandTime = std::max(0.0, Seconds(_info.simTime) - Seconds(_info.dt));
    this->command = Trajectory(this->commandTime);
    this->model.SetWorldPoseCmd(_ecm, this->command.pose);
    const auto inverse = this->command.pose.Rot().Inverse();
    gz::sim::Link baseLink(this->base);
    // Link 的 API 接实体坐标速度；没有使用无人消费的 World*VelocityCmd。
    baseLink.SetLinearVelocity(_ecm, inverse.RotateVector(this->command.linear));
    baseLink.SetAngularVelocity(_ecm, inverse.RotateVector(this->command.angular));
    this->disturbance = 0;
    this->force = Vector3d::Zero;
    this->torque = Vector3d::Zero;
    if (this->commandTime >= 4.0 && this->commandTime < 5.0)
    {
      if (this->commandTime < 4.0 + 1.0 / 3.0)
      {
        this->disturbance = 1;
        this->force.X(this->forceX);
      }
      else if (this->commandTime < 4.0 + 2.0 / 3.0)
      {
        this->disturbance = 2;
        this->force.Y(this->forceY);
      }
      else
      {
        this->disturbance = 3;
        this->torque.Z(this->torqueZ);
      }
      baseLink.AddWorldWrench(_ecm, this->force, this->torque);
    }
  }

  void PostUpdate(const gz::sim::UpdateInfo &_info,
                  const gz::sim::EntityComponentManager &_ecm) override
  {
    if (!this->ready || _info.paused || _info.dt <= _info.dt.zero())
      return;
    const double time = Seconds(_info.simTime);
    const auto expected = Trajectory(time);
    const auto root = SampleLink(this->base, _ecm);
    const auto mount = SampleLink(this->mount, _ecm);
    const auto camera = SampleLink(this->camera, _ecm);
    this->stream << time << ',' << Seconds(_info.dt) << ',' << this->commandTime
                 << ',' << this->disturbance;
    WritePose(this->stream, expected.pose);
    WriteVector(this->stream, expected.linear);
    WriteVector(this->stream, expected.angular);
    WritePose(this->stream, this->command.pose);
    WriteVector(this->stream, this->command.linear);
    WriteVector(this->stream, this->command.angular);
    WritePose(this->stream, gz::sim::worldPose(this->model.Entity(), _ecm));
    WriteLink(this->stream, root);
    WriteLink(this->stream, mount);
    WriteLink(this->stream, camera);

    Entity sensor = gz::sim::kNullEntity;
    if (!this->sensorName.empty())
      sensor = gz::sim::Link(this->camera).SensorByName(_ecm, this->sensorName);
    else
    {
      const auto sensors = _ecm.EntitiesByComponents(
          gz::sim::components::ParentEntity(this->camera));
      for (const auto candidate : sensors)
      {
        if (!_ecm.Component<gz::sim::components::Camera>(candidate))
          continue;
        if (sensor != gz::sim::kNullEntity)
        {
          sensor = gz::sim::kNullEntity;
          break;
        }
        sensor = candidate;
      }
    }
    if (sensor != gz::sim::kNullEntity &&
        !_ecm.Component<gz::sim::components::Camera>(sensor))
      sensor = gz::sim::kNullEntity;
    this->stream << ',' << (sensor != gz::sim::kNullEntity ? 1 : 0);
    if (sensor != gz::sim::kNullEntity)
    {
      const auto sensorPose = gz::sim::worldPose(sensor, _ecm);
      WritePose(this->stream, sensorPose);
      WriteVector(this->stream, sensorPose.Rot().RotateVector(Vector3d::UnitX));
    }
    else
    {
      WriteMissingPose(this->stream);
      WriteVector(this->stream, MissingVector());
    }
    // 固定 mount 的速度闭合式；若 fixture 将 mount 放在活动关节之后，则仅作诊断。
    WriteVector(this->stream, root.linear + root.angular.Cross(mount.pose.Pos() - root.pose.Pos()));
    WriteVector(this->stream, expected.linear + expected.angular.Cross(mount.pose.Pos() - expected.pose.Pos()));
    this->stream << ',' << JointValue(this->yaw, _ecm, false)
                 << ',' << JointValue(this->yaw, _ecm, true)
                 << ',' << JointValue(this->pitch, _ecm, false)
                 << ',' << JointValue(this->pitch, _ecm, true);
    WriteVector(this->stream, this->force);
    WriteVector(this->stream, this->torque);
    this->stream << ',' << root.velocityAvailable << ',' << mount.velocityAvailable
                 << ',' << camera.velocityAvailable << '\n';
    if (++this->rows % 1000 == 0)
      this->stream.flush();
  }

 private:
  gz::sim::Model model;
  Entity base{gz::sim::kNullEntity};
  Entity mount{gz::sim::kNullEntity};
  Entity camera{gz::sim::kNullEntity};
  Entity yaw{gz::sim::kNullEntity};
  Entity pitch{gz::sim::kNullEntity};
  std::string sensorName;
  std::ofstream stream;
  State command;
  double commandTime{0};
  double forceX{3};
  double forceY{-2};
  double torqueZ{0.2};
  Vector3d force{0, 0, 0};
  Vector3d torque{0, 0, 0};
  int disturbance{0};
  std::uint64_t rows{0};
  bool ready{false};
};
}  // namespace cj_g3

GZ_ADD_PLUGIN(cj_g3::Probe, gz::sim::System,
              cj_g3::Probe::ISystemConfigure,
              cj_g3::Probe::ISystemConfigurePriority,
              cj_g3::Probe::ISystemPreUpdate,
              cj_g3::Probe::ISystemPostUpdate)
GZ_ADD_PLUGIN_ALIAS(cj_g3::Probe, "G3PrescribedProbe")
