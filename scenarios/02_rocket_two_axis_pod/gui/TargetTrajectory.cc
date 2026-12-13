// 场景 02 靶机航迹控制器：按仿真时间推进一组视觉模型位姿。
#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

#include <gz/msgs/stringmsg.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/transport/Node.hh>

namespace scenario02
{
class TargetTrajectory final : public gz::sim::System,
                               public gz::sim::ISystemConfigure,
                               public gz::sim::ISystemPreUpdate
{
  enum class Trajectory {Line, Continuous, Circle, Sine, Stationary};

  struct GroupConfig
  {
    Trajectory trajectory{Trajectory::Line};
    std::vector<std::string> models;
    double startX{0.0};
    double startY{0.0};
    double z{0.0};
    double endX{0.0};
    double endY{0.0};
    double speed{0.0};
    double yaw{0.0};
    double shape1{0.0};
    double shape2{0.0};
    double lateralSpacing{0.0};
    double altitudeStep{0.0};
  };

  struct Command
  {
    enum class Action {Start, StopAll, StopMember, FreezeMember, CrashMember};
    Action action{Action::StopAll};
    GroupConfig group;
    std::string model;
    double groundZ{0.0};
    std::string signature;
  };

  struct Member
  {
    std::string model;
    gz::sim::Entity entity{gz::sim::kNullEntity};
    double lateralOffset{0.0};
    double altitudeOffset{0.0};
    double x{0.0};
    double y{0.0};
    double z{0.0};
    double roll{0.0};
    double pitch{0.0};
    double yaw{0.0};
    double vx{0.0};
    double vy{0.0};
    double vz{0.0};
    double groundZ{0.0};
    double rollRate{0.0};
    double yawRate{0.0};
    double crashElapsed{0.0};
    bool hasPose{false};
    bool active{true};
    bool frozen{false};
    bool crashing{false};
    bool crashed{false};
  };

  static constexpr double kGravity = 9.81;
  static constexpr double kCrashDrag = 0.015;
  static constexpr double kCrashHorizontalRetention = 0.75;
  static constexpr double kCrashInitialVz = -2.0;
  static constexpr double kCrashRollRate = 3.6;
  static constexpr double kCrashYawRate = 1.1;

public:
  void Configure(const gz::sim::Entity &,
                 const std::shared_ptr<const sdf::Element> &_sdf,
                 gz::sim::EntityComponentManager &,
                 gz::sim::EventManager &) override
  {
    this->commandTopic = _sdf->Get<std::string>(
        "command_topic", "/scenario/02/target/trajectory/command").first;
    this->statusTopic = _sdf->Get<std::string>(
        "status_topic", "/scenario/02/target/trajectory/status").first;
    this->statusPublisher =
        this->node.Advertise<gz::msgs::StringMsg>(this->statusTopic);
    this->node.Subscribe(this->commandTopic, &TargetTrajectory::OnCommand, this);
  }

  void PreUpdate(const gz::sim::UpdateInfo &_info,
                 gz::sim::EntityComponentManager &_ecm) override
  {
    std::vector<Command> commands;
    {
      std::lock_guard<std::mutex> guard(this->mutex);
      commands.swap(this->pending);
    }
    for (const auto &command : commands)
      this->Apply(command, _info);

    if (!this->active || _info.paused)
      return;

    const double dt = std::max(
        0.0, std::chrono::duration<double>(_info.dt).count());
    this->Advance(dt);

    bool hasActiveMember = false;
    for (auto &member : this->members)
    {
      if (!member.active)
        continue;
      hasActiveMember = true;
      if (member.entity == gz::sim::kNullEntity)
      {
        member.entity = _ecm.EntityByComponents(
            gz::sim::components::Name(member.model),
            gz::sim::components::Model());
      }
      if (member.entity == gz::sim::kNullEntity)
        continue;

      bool justCrashed = false;
      if (member.crashing && !member.crashed)
      {
        justCrashed = this->AdvanceCrash(member, dt);
      }
      else if (!member.frozen && !member.crashed)
      {
        const double normalX = -std::sin(this->referenceYaw);
        const double normalY = std::cos(this->referenceYaw);
        const double nextX = this->referenceX + member.lateralOffset * normalX;
        const double nextY = this->referenceY + member.lateralOffset * normalY;
        const double nextZ = this->current.z + member.altitudeOffset;
        const double nextYaw = this->referenceYaw;
        if (member.hasPose && dt > 0.0)
        {
          member.vx = (nextX - member.x) / dt;
          member.vy = (nextY - member.y) / dt;
          member.vz = (nextZ - member.z) / dt;
        }
        else
        {
          const double initSpeed = (this->done ||
              this->current.trajectory == Trajectory::Stationary) ?
              0.0 : this->current.speed;
          member.vx = initSpeed * std::cos(nextYaw);
          member.vy = initSpeed * std::sin(nextYaw);
          member.vz = 0.0;
        }
        member.x = nextX;
        member.y = nextY;
        member.z = nextZ;
        member.roll = 0.0;
        member.pitch = 0.0;
        member.yaw = nextYaw;
        member.hasPose = true;
      }
      const gz::math::Pose3d pose(
          member.x, member.y, member.z, member.roll, member.pitch, member.yaw);
      gz::sim::Model(member.entity).SetWorldPoseCmd(_ecm, pose);
      if (justCrashed)
      {
        this->PublishPose(member);
        this->PublishCrashed(member);
      }
    }
    if (!hasActiveMember)
      this->active = false;

    if (_info.simTime - this->lastPublish >= std::chrono::milliseconds(50))
    {
      for (const auto &member : this->members)
      {
        if (!member.active || member.entity == gz::sim::kNullEntity)
          continue;
        this->PublishPose(member);
      }
      this->lastPublish = _info.simTime;
    }
  }

private:
  static bool Finite(const GroupConfig &_group)
  {
    return std::isfinite(_group.startX) && std::isfinite(_group.startY) &&
        std::isfinite(_group.z) && std::isfinite(_group.endX) &&
        std::isfinite(_group.endY) && std::isfinite(_group.speed) &&
        std::isfinite(_group.yaw) && std::isfinite(_group.shape1) &&
        std::isfinite(_group.shape2) &&
        std::isfinite(_group.lateralSpacing) &&
        std::isfinite(_group.altitudeStep);
  }

  static bool Valid(const GroupConfig &_group)
  {
    if (_group.models.empty() || _group.models.size() > 4 ||
        !Finite(_group))
      return false;
    if (_group.trajectory == Trajectory::Stationary ?
        _group.speed != 0.0 : _group.speed <= 0.0)
      return false;
    std::unordered_set<std::string> names;
    for (const auto &model : _group.models)
    {
      if (model.empty() || !names.insert(model).second)
        return false;
    }
    if (_group.trajectory == Trajectory::Circle)
      return _group.shape1 > 0.0 && _group.shape2 != 0.0;
    if (_group.trajectory == Trajectory::Sine)
      return _group.shape1 >= 0.0 && _group.shape2 > 0.0 &&
          std::hypot(_group.endX - _group.startX,
                     _group.endY - _group.startY) > 0.0;
    return true;
  }

  static bool ParseTrajectory(const std::string &_value,
                              Trajectory &_trajectory)
  {
    if (_value == "line")
      _trajectory = Trajectory::Line;
    else if (_value == "continuous")
      _trajectory = Trajectory::Continuous;
    else if (_value == "circle")
      _trajectory = Trajectory::Circle;
    else if (_value == "sine")
      _trajectory = Trajectory::Sine;
    else if (_value == "stationary")
      _trajectory = Trajectory::Stationary;
    else
      return false;
    return true;
  }

  bool ParseStartGroup(std::istringstream &_stream, GroupConfig &_group)
  {
    std::string type;
    int count = 0;
    _stream >> type >> count >> _group.startX >> _group.startY >> _group.z
            >> _group.endX >> _group.endY >> _group.speed >> _group.yaw
            >> _group.shape1 >> _group.shape2 >> _group.lateralSpacing
            >> _group.altitudeStep;
    if (!_stream || count < 1 || count > 4 ||
        !ParseTrajectory(type, _group.trajectory))
      return false;
    _group.models.resize(static_cast<std::size_t>(count));
    for (auto &model : _group.models)
      _stream >> model;
    std::string extra;
    return _stream && !(_stream >> extra) && Valid(_group);
  }

  bool ParseLegacy(const std::string &_action,
                   std::istringstream &_stream,
                   GroupConfig &_group)
  {
    std::string model;
    _stream >> model >> _group.startX >> _group.startY >> _group.z;
    if (_action == "START")
    {
      _group.trajectory = Trajectory::Line;
      _stream >> _group.endX >> _group.endY;
    }
    else
    {
      _group.trajectory = Trajectory::Continuous;
    }
    _stream >> _group.speed >> _group.yaw;
    std::string extra;
    if (!_stream || _stream >> extra)
      return false;
    _group.models = {model};
    return Valid(_group);
  }

  void OnCommand(const gz::msgs::StringMsg &_message)
  {
    std::istringstream stream(_message.data());
    std::string action;
    stream >> action;
    Command command;
    if (action == "START" || action == "START_CONTINUOUS")
    {
      command.action = Command::Action::Start;
      if (!this->ParseLegacy(action, stream, command.group))
        return;
    }
    else if (action == "START_GROUP")
    {
      command.action = Command::Action::Start;
      if (!this->ParseStartGroup(stream, command.group))
        return;
    }
    else if (action == "FREEZE")
    {
      command.action = Command::Action::FreezeMember;
      std::string extra;
      if (!(stream >> command.model) || command.model.empty() || stream >> extra)
        return;
    }
    else if (action == "CRASH")
    {
      command.action = Command::Action::CrashMember;
      std::string extra;
      if (!(stream >> command.model >> command.groundZ) ||
          command.model.empty() || !std::isfinite(command.groundZ) ||
          stream >> extra)
        return;
    }
    else if (action == "STOP")
    {
      std::string extra;
      if (stream >> command.model)
      {
        command.action = Command::Action::StopMember;
        if (command.model.empty() || stream >> extra)
          return;
      }
      else
      {
        command.action = Command::Action::StopAll;
      }
    }
    else if (action == "STOP_ALL")
    {
      std::string extra;
      if (stream >> extra)
        return;
      command.action = Command::Action::StopAll;
    }
    else
    {
      return;
    }

    command.signature = _message.data();
    std::lock_guard<std::mutex> guard(this->mutex);
    // 管理服务会重发启动命令，直到收到 POSE；同一组不能因此跳回起点。
    if (command.action == Command::Action::Start)
    {
      if (command.signature == this->lastStartSignature)
        return;
      this->lastStartSignature = command.signature;
    }
    else if (command.action == Command::Action::StopAll)
    {
      this->lastStartSignature.clear();
    }
    this->pending.push_back(std::move(command));
  }

  void Apply(const Command &_command, const gz::sim::UpdateInfo &_info)
  {
    if (_command.action == Command::Action::StopAll)
    {
      this->active = false;
      for (auto &member : this->members)
      {
        member.active = false;
        member.entity = gz::sim::kNullEntity;
      }
      return;
    }
    if (_command.action == Command::Action::StopMember ||
        _command.action == Command::Action::FreezeMember ||
        _command.action == Command::Action::CrashMember)
    {
      for (auto &member : this->members)
      {
        if (member.model != _command.model)
          continue;
        if (_command.action == Command::Action::StopMember)
        {
          member.active = false;
          member.entity = gz::sim::kNullEntity;
        }
        else if (_command.action == Command::Action::FreezeMember)
        {
          member.frozen = true;
          member.crashing = false;
        }
        else if (member.active && !member.crashing && !member.crashed)
        {
          if (!member.hasPose)
          {
            const double normalX = -std::sin(this->referenceYaw);
            const double normalY = std::cos(this->referenceYaw);
            member.x = this->referenceX + member.lateralOffset * normalX;
            member.y = this->referenceY + member.lateralOffset * normalY;
            member.z = this->current.z + member.altitudeOffset;
            member.yaw = this->referenceYaw;
            const double initSpeed = (this->done ||
                this->current.trajectory == Trajectory::Stationary) ?
                0.0 : this->current.speed;
            member.vx = initSpeed * std::cos(member.yaw);
            member.vy = initSpeed * std::sin(member.yaw);
            member.vz = 0.0;
            member.hasPose = true;
          }
          member.frozen = false;
          member.crashing = true;
          member.crashed = false;
          member.groundZ = _command.groundZ;
          member.crashElapsed = 0.0;
          member.vx *= kCrashHorizontalRetention;
          member.vy *= kCrashHorizontalRetention;
          member.vz = kCrashInitialVz;
          member.rollRate = kCrashRollRate;
          member.yawRate = kCrashYawRate;
        }
        break;
      }
      return;
    }

    this->current = _command.group;
    this->members.clear();
    this->members.reserve(this->current.models.size());
    for (std::size_t index = 0; index < this->current.models.size(); ++index)
    {
      Member member;
      member.model = this->current.models[index];
      member.lateralOffset = static_cast<double>(index) *
          this->current.lateralSpacing;
      member.altitudeOffset = static_cast<double>(index) *
          this->current.altitudeStep;
      this->members.push_back(std::move(member));
    }
    this->progress = 0.0;
    this->referenceX = this->current.startX;
    this->referenceY = this->current.startY;
    this->referenceYaw = this->InitialYaw();
    this->done = false;
    this->active = true;
    this->lastPublish = _info.simTime - std::chrono::seconds(1);
  }

  bool AdvanceCrash(Member &_member, double _dt)
  {
    if (_member.z <= _member.groundZ)
    {
      _member.z = _member.groundZ;
      _member.vx = 0.0;
      _member.vy = 0.0;
      _member.vz = 0.0;
      _member.crashing = false;
      _member.crashed = true;
      return true;
    }
    if (_dt <= 0.0)
      return false;

    const double speed = std::sqrt(
        _member.vx * _member.vx +
        _member.vy * _member.vy +
        _member.vz * _member.vz);
    const double ax = -kCrashDrag * speed * _member.vx;
    const double ay = -kCrashDrag * speed * _member.vy;
    const double az = -kGravity - kCrashDrag * speed * _member.vz;
    _member.vx += ax * _dt;
    _member.vy += ay * _dt;
    _member.vz += az * _dt;
    _member.x += _member.vx * _dt;
    _member.y += _member.vy * _dt;
    _member.z += _member.vz * _dt;
    _member.crashElapsed += _dt;

    const double horiz = std::hypot(_member.vx, _member.vy);
    const double divePitch = std::atan2(-_member.vz, std::max(0.5, horiz));
    const double blend = std::min(1.0, _dt * 4.0);
    _member.pitch += (divePitch - _member.pitch) * blend;
    _member.roll += _member.rollRate * _dt;
    _member.yaw += _member.yawRate * _dt;

    if (_member.z <= _member.groundZ)
    {
      _member.z = _member.groundZ;
      _member.vx = 0.0;
      _member.vy = 0.0;
      _member.vz = 0.0;
      _member.crashing = false;
      _member.crashed = true;
      return true;
    }
    return false;
  }

  void PublishPose(const Member &_member)
  {
    gz::msgs::StringMsg status;
    std::ostringstream stream;
    const bool memberDone =
        _member.crashed || _member.frozen || (!_member.crashing && this->done);
    const double reportedSpeed = _member.crashing ?
        std::sqrt(_member.vx * _member.vx +
                  _member.vy * _member.vy +
                  _member.vz * _member.vz) :
        (memberDone ? 0.0 : this->current.speed);
    stream << std::setprecision(12) << "POSE " << _member.model << ' '
           << _member.x << ' ' << _member.y << ' ' << _member.z << ' '
           << reportedSpeed << ' ' << (memberDone ? 1 : 0) << ' '
           << _member.yaw;
    status.set_data(stream.str());
    this->statusPublisher.Publish(status);
  }

  void PublishCrashed(const Member &_member)
  {
    gz::msgs::StringMsg status;
    std::ostringstream stream;
    stream << std::setprecision(12) << "CRASHED " << _member.model << ' '
           << _member.x << ' ' << _member.y << ' ' << _member.z;
    status.set_data(stream.str());
    this->statusPublisher.Publish(status);
  }

  double InitialYaw() const
  {
    if (this->current.trajectory == Trajectory::Line ||
        this->current.trajectory == Trajectory::Sine)
    {
      const double dx = this->current.endX - this->current.startX;
      const double dy = this->current.endY - this->current.startY;
      if (std::hypot(dx, dy) > 0.0)
        return std::atan2(dy, dx);
    }
    return this->current.yaw;
  }

  void Advance(double _dt)
  {
    if (this->current.trajectory == Trajectory::Stationary)
      return;
    const double dx = this->current.endX - this->current.startX;
    const double dy = this->current.endY - this->current.startY;
    const double length = std::hypot(dx, dy);
    if (this->current.trajectory == Trajectory::Continuous)
    {
      this->progress += this->current.speed * _dt;
      this->referenceX = this->current.startX +
          this->progress * std::cos(this->current.yaw);
      this->referenceY = this->current.startY +
          this->progress * std::sin(this->current.yaw);
      this->referenceYaw = this->current.yaw;
      return;
    }
    if (this->current.trajectory == Trajectory::Circle)
    {
      this->progress += this->current.speed * _dt;
      const double radius = this->current.shape1;
      const double turn = this->current.shape2 > 0.0 ? 1.0 : -1.0;
      const double angle = turn * this->progress / radius;
      const double normalX = -std::sin(this->current.yaw);
      const double normalY = std::cos(this->current.yaw);
      const double centerX = this->current.startX + turn * radius * normalX;
      const double centerY = this->current.startY + turn * radius * normalY;
      const double radialX = this->current.startX - centerX;
      const double radialY = this->current.startY - centerY;
      this->referenceX = centerX + radialX * std::cos(angle) -
          radialY * std::sin(angle);
      this->referenceY = centerY + radialX * std::sin(angle) +
          radialY * std::cos(angle);
      this->referenceYaw = this->current.yaw + angle;
      return;
    }

    double advance = this->current.speed * _dt;
    if (this->current.trajectory == Trajectory::Sine)
    {
      constexpr double kPi = 3.14159265358979323846;
      const double wave = 2.0 * kPi / this->current.shape2;
      const double slope = this->current.shape1 * wave *
          std::cos(wave * this->progress);
      // progress 是主轴距离。按局部弧长换算，避免摆幅越大实际速度越快。
      advance /= std::hypot(1.0, slope);
    }
    if (!this->done && length > 0.0)
    {
      this->progress = std::min(
          length, this->progress + advance);
      this->done = this->progress >= length;
    }
    else if (length <= 0.0)
    {
      this->done = true;
    }
    const double tangentX = length > 0.0 ? dx / length :
        std::cos(this->current.yaw);
    const double tangentY = length > 0.0 ? dy / length :
        std::sin(this->current.yaw);
    if (this->current.trajectory == Trajectory::Sine)
    {
      const double normalX = -tangentY;
      const double normalY = tangentX;
      constexpr double kPi = 3.14159265358979323846;
      const double wave = 2.0 * kPi / this->current.shape2;
      const double offset = this->current.shape1 *
          std::sin(wave * this->progress);
      const double slope = this->current.shape1 * wave *
          std::cos(wave * this->progress);
      this->referenceX = this->current.startX + tangentX * this->progress +
          normalX * offset;
      this->referenceY = this->current.startY + tangentY * this->progress +
          normalY * offset;
      this->referenceYaw = std::atan2(
          tangentY + normalY * slope, tangentX + normalX * slope);
    }
    else
    {
      this->referenceX = this->current.startX + tangentX * this->progress;
      this->referenceY = this->current.startY + tangentY * this->progress;
      this->referenceYaw = std::atan2(tangentY, tangentX);
    }
  }

  gz::transport::Node node;
  gz::transport::Node::Publisher statusPublisher;
  std::string commandTopic;
  std::string statusTopic;
  std::mutex mutex;
  std::vector<Command> pending;
  std::string lastStartSignature;
  GroupConfig current;
  std::vector<Member> members;
  std::chrono::steady_clock::duration lastPublish{};
  double progress{0.0};
  double referenceX{0.0};
  double referenceY{0.0};
  double referenceYaw{0.0};
  bool active{false};
  bool done{false};
};
}  // namespace scenario02

GZ_ADD_PLUGIN(scenario02::TargetTrajectory,
              gz::sim::System,
              scenario02::TargetTrajectory::ISystemConfigure,
              scenario02::TargetTrajectory::ISystemPreUpdate)
