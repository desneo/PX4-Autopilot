#include "cj_kinematic.h"
#include "World.hh"
#include <gz/plugin/Loader.hh>
#include <gz/physics/RequestEngine.hh>
#include <gz/physics/GetEntities.hh>
#include <gz/physics/GetContacts.hh>
#include <gz/physics/ForwardStep.hh>
#include <gz/physics/FrameSemantics.hh>
#include <gz/physics/Shape.hh>
#include <gz/physics/sdf/ConstructWorld.hh>
#include <sdf/Root.hh>
#include <dart/dynamics/FreeJoint.hpp>
#include <dart/constraint/ConstraintSolver.hpp>
#include <dart/collision/CollisionDetector.hpp>
#include <dart/collision/CollisionGroup.hpp>
#include <dart/collision/CollisionObject.hpp>
#include <dart/collision/CollisionResult.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <iomanip>
#include <sstream>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
void Require(bool condition, const std::string &message) {
  if (!condition) throw std::runtime_error(message);
}
void Near(double actual, double expected, double tolerance, const char *label) {
  std::ostringstream detail;
  detail << std::setprecision(17) << label << "：actual=" << actual
         << " expected=" << expected << " abs_error=" << std::abs(actual - expected)
         << " tolerance=" << tolerance;
  Require(std::isfinite(actual) && std::abs(actual - expected) <= tolerance,
          detail.str());
}
CJKinematicsState Motion(int64_t ns) {
  CJKinematicsState state{};
  const double t = ns * 1e-9;
  state.p[0] = .3 * t * t; state.p[2] = 2;
  state.q[0] = std::cos(.05 * t * t);
  state.q[3] = std::sin(.05 * t * t);
  state.v[0] = .6 * t; state.a[0] = .6;
  state.w[2] = .2 * t; state.alpha[2] = .2;
  return state;
}
CJKinematicsFrame Frame(uint64_t seq, int64_t start, int64_t dt) {
  CJKinematicsFrame frame{};
  frame.abi_version = CJ_KINEMATIC_ABI_VERSION;
  frame.struct_size = sizeof(frame); frame.seq = seq;
  frame.start_ns = start; frame.end_ns = start + dt;
  frame.start = Motion(start); frame.end = Motion(start + dt);
  return frame;
}
double AngleError(const CJKinematicsState &actual, const CJKinematicsState &expected) {
  const Eigen::Quaterniond a(actual.q[0], actual.q[1], actual.q[2], actual.q[3]);
  const Eigen::Quaterniond b(expected.q[0], expected.q[1], expected.q[2], expected.q[3]);
  const auto relative = (a.normalized() * b.normalized().conjugate()).normalized();
  // atan2 在小角度处避免 acos(dot) 的精度损失，并兼容 q 与 -q 双覆盖。
  return 2 * std::atan2(relative.vec().norm(), std::abs(relative.w()));
}

void BridgeTest() {
  const char *world = "bridge_test", *model = "aircraft";
  Require(cj_kinematic_abi_version() == CJ_KINEMATIC_ABI_VERSION, "ABI版本");
  Require(cj_kinematic_register(world, model, "base_link") == 0, "登记");
  Require(cj_kinematic_register(world, model, "base_link") == 0, "重复登记幂等");
  Require(cj_kinematic_register(world, model, "other") != 0, "拒绝隐式改根");
  auto frame = Frame(1, 0, 1000000);
  auto bad = frame; bad.start.q[0] = 2;
  Require(cj_kinematic_submit(world, model, &bad) == CJ_KINEMATIC_INVALID_FRAME, "拒绝非单位四元数");
  bad = frame; bad.end.v[0] = std::numeric_limits<double>::quiet_NaN();
  Require(cj_kinematic_submit(world, model, &bad) == CJ_KINEMATIC_INVALID_FRAME, "拒绝NaN");
  bad = frame; bad.abi_version = 0;
  Require(cj_kinematic_submit(world, model, &bad) == CJ_KINEMATIC_INVALID_ARGUMENT, "拒绝错误ABI");
  bad = frame; bad.seq = 2;
  Require(cj_kinematic_submit(world, model, &bad) == CJ_KINEMATIC_SEQUENCE, "拒绝丢首帧");
  Require(cj_kinematic_submit(world, model, &frame) == 0, "提交");
  Require(cj_kinematic_submit(world, model, &frame) == CJ_KINEMATIC_PENDING, "拒绝覆盖pending");
  CJKinematicsFrame copied{};
  Require(cj_kinematic_copy_pending(world, model, &copied) == 0 && copied.seq == 1, "只读pending");
  Require(cj_kinematic_take(world, model, 1, 1000001, &copied) == CJ_KINEMATIC_TIMING, "拒绝错时消费");
  Require(cj_kinematic_take(world, model, 0, 1000000, &copied) == 0, "精确时间消费");
  Require(cj_kinematic_take(world, model, 0, 1000000, &copied) == CJ_KINEMATIC_NOT_FOUND, "只消费一次");
  auto next = Frame(2, 1000000, 1000000);
  Require(cj_kinematic_submit(world, model, &next) == 0, "下一帧可提交");
  CJKinematicsObservation observation{};
  observation.abi_version = CJ_KINEMATIC_ABI_VERSION;
  observation.struct_size = sizeof(observation); observation.seq = 1;
  observation.start_ns = 0; observation.end_ns = 1000000;
  observation.native_step = 1; observation.actuator_type = 4; observation.is_kinematic = 1;
  observation.start = frame.start; observation.end = frame.end; observation.integrated = frame.end;
  Require(cj_kinematic_observe(world, model, &observation) == 0, "观测匹配已消费帧而非后续pending");
  CJKinematicsObservation observed{};
  Require(cj_kinematic_copy_observed(world, model, &observed) == 0 && observed.seq == 1, "观测读取");
  Require(cj_kinematic_copy_observed("other_world", model, &observed) == CJ_KINEMATIC_NOT_FOUND, "world隔离");
  Require(cj_kinematic_fail(world, model, CJ_KINEMATIC_TIMING, "错时") == 0, "记录错误");
  Require(cj_kinematic_submit(world, model, &next) == CJ_KINEMATIC_FAILED, "错误后关闭提交");
  CJKinematicsStatus status{};
  Require(cj_kinematic_status(world, model, &status) == 0 && status.error_code, "错误可观测");
  const std::string longName(300, 'n');
  Require(cj_kinematic_status(longName.c_str(), model, &status) == CJ_KINEMATIC_NOT_FOUND,
          "未登记长world名称应查无登记");
  Require(cj_kinematic_status(world, longName.c_str(), &status) == CJ_KINEMATIC_NOT_FOUND,
          "未登记长model名称应查无登记");
  Require(cj_kinematic_status(nullptr, model, &status) == CJ_KINEMATIC_INVALID_ARGUMENT &&
          cj_kinematic_status(world, "", &status) == CJ_KINEMATIC_INVALID_ARGUMENT,
          "查询仍拒绝空指针和空名称");
  Require(cj_kinematic_register(world, longName.c_str(), "base_link") == CJ_KINEMATIC_INVALID_ARGUMENT,
          "登记长度限制保持不变");
  Require(cj_kinematic_reset(world, model) == 0, "显式reset");
  Require(cj_kinematic_copy_observed(world, model, &observed) == CJ_KINEMATIC_NOT_FOUND, "reset清旧观测");
  Require(cj_kinematic_submit(world, model, &frame) == 0, "reset后序列重启");
  Require(cj_kinematic_unregister(world, model) == 0, "撤销登记");
  Require(cj_kinematic_submit(world, model, &frame) == CJ_KINEMATIC_NOT_FOUND, "未登记不接收命令");
  std::cout << "bridge：非法输入、序列、错时、pending、隔离、错误和reset通过\n";
}

struct TestFeatures : gz::physics::FeatureList<
    gz::physics::GetEntities, gz::physics::LinkFrameSemantics,
    gz::physics::ForwardStep, gz::physics::GetContactsFromLastStepFeature,
    gz::physics::CollisionFilterMaskFeature,
    gz::physics::dartsim::RetrieveWorld, gz::physics::sdf::ConstructSdfWorld> {};

std::string WorldSdf(const std::string &name, const std::string &controlled = "controlled") {
  return "<sdf version='1.9'><world name='" + name + "'><gravity>0 0 -9.81</gravity>"
    "<model name='" + controlled + "'><pose>0 0 2 0 0 0</pose><link name='base_link'>"
    "<inertial><mass>1</mass><inertia><ixx>1</ixx><iyy>1</iyy><izz>1</izz></inertia></inertial>"
    "<collision name='collision'><geometry><box><size>1 1 1</size></box></geometry></collision>"
    "</link></model>"
    "<model name='dynamic'><pose>5 0 2 0 0 0</pose><link name='base_link'>"
    "<inertial><mass>1</mass><inertia><ixx>1</ixx><iyy>1</iyy><izz>1</izz></inertia></inertial>"
    "<collision name='collision'><geometry><box><size>1 1 1</size></box></geometry></collision>"
    "</link></model>"
    "<model name='ground'><static>true</static><pose>0 0 -.5 0 0 0</pose><link name='ground_link'>"
    "<collision name='collision'><geometry><box><size>20 20 1</size></box></geometry></collision>"
    "</link></model></world></sdf>";
}

void LongUnregisteredNames(gz::physics::Engine3dPtr<TestFeatures> engine) {
  for (bool longWorld : {true, false}) {
    const std::string name = longWorld ? "world_" + std::string(300, 'w') : "long_model_world";
    const std::string modelName = longWorld ? "controlled" : "model_" + std::string(300, 'm');
    sdf::Root sdf;
    const auto errors = sdf.LoadSdfString(WorldSdf(name, modelName));
    Require(errors.empty(), "合法长名SDF解析");
    auto world = engine->ConstructWorld(*sdf.WorldByIndex(0));
    Require(static_cast<bool>(world), "长名world构造");
    auto ordinary = world->GetDartsimWorld()->getSkeleton(modelName);
    Require(static_cast<bool>(ordinary), "长名普通模型构造");
    constexpr int64_t dt = 1000000;
    gz::physics::ForwardStep::Output output;
    gz::physics::ForwardStep::State state;
    gz::physics::ForwardStep::Input input;
    input.Get<std::chrono::steady_clock::duration>() = std::chrono::nanoseconds(dt);
    for (int step = 1; step <= 10; ++step) {
      world->Step(output, state, input);
      Require(!ordinary->getRootJoint()->isKinematic() &&
              ordinary->getRootJoint()->getActuatorType() == dart::dynamics::Joint::FORCE,
              "长名未登记模型保持FORCE");
      Near(ordinary->getRootBodyNode()->getLinearVelocity()[2], -9.81 * step * dt * 1e-9,
           1e-12, "长名普通模型真实重力积分");
      Require(ordinary->getRootBodyNode()->getWorldTransform().translation()[2] < 2,
              "长名普通模型下落");
    }
    std::cout << (longWorld ? "长world名" : "长model名")
              << "：未登记模型保持动态并正常重力积分\n";
  }
}

void EndpointManifold(gz::physics::Engine3dPtr<TestFeatures> engine) {
  const std::string name = "endpoint_manifold";
  sdf::Root sdf;
  Require(sdf.LoadSdfString(WorldSdf(name)).empty(), "manifold场景SDF");
  auto world = engine->ConstructWorld(*sdf.WorldByIndex(0));
  auto native = world->GetDartsimWorld();
  auto *body = native->getSkeleton("controlled")->getRootBodyNode();
  auto *ground = native->getSkeleton("ground")->getRootBodyNode();
  auto bodyShape = world->GetModel("controlled")->GetLink("base_link")->GetShape("collision");
  auto groundShape = world->GetModel("ground")->GetLink("ground_link")->GetShape("collision");
  const auto bodyID = bodyShape->EntityID(), groundID = groundShape->EntityID();
  Require(cj_kinematic_register(name.c_str(), "controlled", "base_link") == 0, "manifold登记");
  auto frame = Frame(1, 0, 1000000);
  frame.start = CJKinematicsState{}; frame.start.q[0] = 1; frame.start.p[2] = 2;
  frame.end = frame.start; frame.end.p[2] = .25;
  Require(cj_kinematic_submit(name.c_str(), "controlled", &frame) == 0, "manifold端点帧");
  gz::physics::ForwardStep::Output output;
  gz::physics::ForwardStep::State state;
  gz::physics::ForwardStep::Input input;
  input.Get<std::chrono::steady_clock::duration>() = std::chrono::nanoseconds(1000000);
  world->Step(output, state, input);
  Require(native->getLastCollisionResult().getContacts().empty(),
          "接触在native端点约束后才发生，原solver无此pair");
  struct Point { Eigen::Vector3d position; Eigen::Vector3d normal; double depth; };
  std::vector<Point> expected;
  dart::collision::CollisionResult exact;
  auto *solver = native->getConstraintSolver();
  solver->getCollisionDetector()->collide(solver->getCollisionGroup().get(),
                                         solver->getCollisionOption(), &exact);
  for (const auto &contact : exact.getContacts()) {
    const auto *first = contact.collisionObject1->getShapeFrame()->asShapeNode()->getBodyNodePtr().get();
    const auto *second = contact.collisionObject2->getShapeFrame()->asShapeNode()->getBodyNodePtr().get();
    if ((first == body && second == ground) || (first == ground && second == body)) {
      Eigen::Vector3d normal = contact.normal;
      if (first != body) normal = -normal;
      expected.push_back({contact.point, normal, contact.penetrationDepth});
    }
  }
  Require(expected.size() > 1, "回归夹具必须真实产生多个narrow-phase接触点");
  const auto contacts = world->GetContactsFromLastStep();
  std::vector<bool> used(expected.size(), false);
  std::size_t actualCount = 0;
  for (const auto &contact : contacts) {
    const auto &point = contact.Get<gz::physics::World3d<TestFeatures>::ContactPoint>();
    const auto first = point.collision1->EntityID(), second = point.collision2->EntityID();
    if (!((first == bodyID && second == groundID) || (first == groundID && second == bodyID))) continue;
    const auto *detail = contact.Query<gz::physics::World3d<TestFeatures>::ExtraContactData>();
    Require(detail != nullptr, "端点接触保留normal/depth/force字段");
    Eigen::Vector3d normal = detail->normal;
    if (first != bodyID) normal = -normal;
    bool matched = false;
    for (std::size_t i = 0; i < expected.size(); ++i) {
      if (!used[i] && (point.point - expected[i].position).norm() <= 1e-10 &&
          (normal - expected[i].normal).norm() <= 1e-10 &&
          std::abs(detail->depth - expected[i].depth) <= 1e-10) {
        used[i] = true; matched = true; break;
      }
    }
    Require(matched, "接触点位置/normal/depth与真实narrow-phase逐点一致");
    Near(detail->force.norm(), 0, 1e-12, "新增几何事件不伪造接触力");
    ++actualCount;
  }
  Require(actualCount == expected.size() &&
          std::all_of(used.begin(), used.end(), [](bool value) { return value; }),
          "新增pair保留完整manifold");
  Near(body->getWorldTransform().translation()[2], .25, 1e-12, "补充manifold不推开kinematic root");
  bodyShape->SetCollisionFilterMask(0);
  frame.seq = 2; frame.start_ns = 1000000; frame.end_ns = 2000000; frame.start = frame.end;
  Require(cj_kinematic_submit(name.c_str(), "controlled", &frame) == 0, "manifold过滤帧");
  world->Step(output, state, input);
  Require(world->GetContactsFromLastStep().empty(), "完整manifold查询仍遵守bitmask");

  // 普通动态箱体落地后的 solver manifold 应原样保留，不能被端点查询零力覆盖。
  bool forcePreserved = false;
  for (uint64_t seq = 3; seq <= 650 && !forcePreserved; ++seq) {
    frame.seq = seq; frame.start_ns = (seq - 1) * 1000000; frame.end_ns = seq * 1000000;
    Require(cj_kinematic_submit(name.c_str(), "controlled", &frame) == 0, "原solver接触力对照帧");
    world->Step(output, state, input);
    const auto &original = native->getLastCollisionResult().getContacts();
    const auto returned = world->GetContactsFromLastStep();
    for (const auto &contact : original) {
      if (contact.force.norm() <= 1e-6) continue;
      for (const auto &candidate : returned) {
        const auto &point = candidate.Get<gz::physics::World3d<TestFeatures>::ContactPoint>();
        const auto *detail = candidate.Query<gz::physics::World3d<TestFeatures>::ExtraContactData>();
        if (detail && (point.point - contact.point).norm() <= 1e-10 &&
            (detail->force - contact.force).norm() <= 1e-10 &&
            std::abs(detail->depth - contact.penetrationDepth) <= 1e-10) forcePreserved = true;
      }
    }
  }
  Require(forcePreserved, "原solver非零接触力保持不变");
  Require(cj_kinematic_unregister(name.c_str(), "controlled") == 0, "manifold撤销登记");
  std::cout << "新增端点pair：完整narrow-phase点数=" << actualCount
            << "，位置/法向/深度、bitmask及原solver非零力通过\n";
}

std::vector<CJKinematicsState> BackendRun(
    gz::physics::Engine3dPtr<TestFeatures> engine, const std::string &name,
    int64_t dt, bool force) {
  sdf::Root sdf;
  const auto errors = sdf.LoadSdfString(WorldSdf(name));
  for (const auto &error : errors) std::cerr << error << '\n';
  Require(errors.empty(), "SDF解析");
  auto world = engine->ConstructWorld(*sdf.WorldByIndex(0));
  Require(static_cast<bool>(world), "构造world");
  auto native = world->GetDartsimWorld();
  auto controlled = native->getSkeleton("controlled");
  auto dynamic = native->getSkeleton("dynamic");
  Require(controlled && dynamic, "原生模型存在");
  auto *root = controlled->getRootBodyNode();
  auto *joint = root->getParentJoint();
  const auto controlledLinkID = world->GetModel("controlled")->GetLink("base_link")->EntityID();
  Require(!joint->isKinematic(), "默认root为动态");
  Require(cj_kinematic_register(name.c_str(), "controlled", "base_link") == 0, "backend登记");
  std::vector<CJKinematicsState> integrated;
  double maxEndpointAngle = 0;
  for (uint64_t seq = 1; seq <= 30; ++seq) {
    const int64_t start = (seq - 1) * dt;
    auto frame = Frame(seq, start, dt);
    Require(cj_kinematic_submit(name.c_str(), "controlled", &frame) == 0, "backend帧提交");
    if (force) {
      root->addExtForce(Eigen::Vector3d(1000, -700, 900), Eigen::Vector3d::Zero(), false, true);
      root->addExtTorque(Eigen::Vector3d(400, -500, 600), false);
    }
    gz::physics::ForwardStep::Output output;
    gz::physics::ForwardStep::State state;
    gz::physics::ForwardStep::Input input;
    input.Get<std::chrono::steady_clock::duration>() = std::chrono::nanoseconds(dt);
    world->Step(output, state, input);
    CJKinematicsObservation observation{};
    Require(cj_kinematic_copy_observed(name.c_str(), "controlled", &observation) == 0,
            "共享桥收到native观测");
    Require(observation.seq == seq && observation.start_ns == start && observation.end_ns == start + dt,
            "native时间和seq");
    Require(observation.is_kinematic && observation.actuator_type == dart::dynamics::Joint::ACCELERATION,
            "native ACCELERATION 模式");
    for (int i = 0; i < 3; ++i) {
      Near(observation.end.p[i], frame.end.p[i], 1e-12, "根端点位置");
      Near(observation.end.v[i], frame.end.v[i], 1e-12, "根端点世界速度");
      Near(observation.end.w[i], frame.end.w[i], 1e-12, "根端点世界角速度");
      Near(observation.start.a[i], frame.start.a[i], 1e-12, "初态经典线加速度转换");
      Near(observation.end.a[i], frame.end.a[i], 1e-12, "端点经典线加速度转换");
      Near(observation.end.alpha[i], frame.end.alpha[i], 1e-12, "端点角加速度转换");
    }
    const double angleError = AngleError(observation.end, frame.end);
    maxEndpointAngle = std::max(maxEndpointAngle, angleError);
    // 使用规定的 1e-6 rad 姿态门槛；真实小角度往返精度单独记录，
    // 不把 DART matrix↔rotation-vector 的数值实现当作数学恒等映射。
    Near(angleError, 0, 1e-6, "根端点姿态角误差(rad)");
    Require(!dynamic->getRootJoint()->isKinematic(), "未登记模型保持动态");
    Require(dynamic->getRootBodyNode()->getWorldTransform().translation()[2] < 2, "未登记模型受重力");
    const auto &changed = output.Get<gz::physics::ChangedWorldPoses>().entries;
    Require(std::any_of(changed.begin(), changed.end(), [controlledLinkID](const auto &entry) {
      return entry.body == controlledLinkID;
    }), "受控link每步上报");
    integrated.push_back(observation.integrated);
  }
  // 静止端点与真实接触：root保持kinematic，事件仍由精确碰撞几何产生。
  auto contactFrame = Frame(31, 30 * dt, dt);
  contactFrame.start = CJKinematicsState{}; contactFrame.start.q[0] = 1;
  contactFrame.start.p[2] = .25; contactFrame.end = contactFrame.start;
  Require(cj_kinematic_submit(name.c_str(), "controlled", &contactFrame) == 0, "接触命令");
  gz::physics::ForwardStep::Output output;
  gz::physics::ForwardStep::State state;
  gz::physics::ForwardStep::Input input;
  input.Get<std::chrono::steady_clock::duration>() = std::chrono::nanoseconds(dt);
  world->Step(output, state, input);
  Require(!world->GetContactsFromLastStep().empty(), "运动学root和静态地面接触保留");
  Near(root->getWorldTransform().translation()[2], .25, 1e-12, "接触不推开root");
  auto shape = world->GetModel("controlled")->GetLink("base_link")->GetShape("collision");
  shape->SetCollisionFilterMask(0);
  contactFrame.seq = 32; contactFrame.start_ns += dt; contactFrame.end_ns += dt;
  Require(cj_kinematic_submit(name.c_str(), "controlled", &contactFrame) == 0, "过滤接触命令");
  world->Step(output, state, input);
  // dynamic仍远离地面，故碰撞过滤后应没有任何接触。
  Require(world->GetContactsFromLastStep().empty(), "精确接触查询遵循原collide bitmask");
  const auto &changed = output.Get<gz::physics::ChangedWorldPoses>().entries;
  Require(std::any_of(changed.begin(), changed.end(), [controlledLinkID](const auto &entry) {
    return entry.body == controlledLinkID;
  }), "静止root仍上报");
  // 非零加速度端点会在 native step 清命令之后留下 ACC commands。
  // 撤销登记后必须只受真实重力作用，不能将旧加速度数值误当成力/力矩。
  auto releaseFrame = Frame(33, 32 * dt, dt);
  Require(cj_kinematic_submit(name.c_str(), "controlled", &releaseFrame) == 0, "非零加速度撤销准备");
  world->Step(output, state, input);
  Require(joint->getCommands().norm() > .1, "撤销前确有非零ACC端点命令");
  const Eigen::Vector3d releaseLinear = root->getLinearVelocity();
  const Eigen::Vector3d releaseAngular = root->getAngularVelocity();
  bool rejected = false;
  try { world->Step(output, state, input); }
  catch (const std::runtime_error &) { rejected = true; }
  Require(rejected, "缺帧fail-closed");
  CJKinematicsStatus status{};
  Require(cj_kinematic_status(name.c_str(), "controlled", &status) == 0 && status.error_code,
          "缺帧错误可观测");
  Require(cj_kinematic_unregister(name.c_str(), "controlled") == 0, "撤销控制");
  world->Step(output, state, input);
  Require(!joint->isKinematic(), "撤销后恢复原动态模式");
  for (int axis = 0; axis < 3; ++axis) {
    const double expectedVelocity = releaseLinear[axis] +
        (axis == 2 ? -9.81 * dt * 1e-9 : 0.0);
    Near(root->getLinearVelocity()[axis], expectedVelocity, 1e-10, "撤销后无虚假线力");
    Near(root->getAngularVelocity()[axis], releaseAngular[axis], 1e-10, "撤销后无虚假力矩");
  }
  std::cout << std::setprecision(17) << name
            << "：外力/重力、native模式/时钟、坐标转换、接触过滤、静止上报、缺帧通过；max_endpoint_angle_rad="
            << maxEndpointAngle << '\n';
  return integrated;
}
}  // namespace

int main(int argc, char **argv) {
  try {
    Require(argc == 2, "用法：cj-backend-test 私有backend.so");
    BridgeTest();
    gz::plugin::Loader loader;
    Require(!loader.LoadLib(argv[1]).empty(), "加载私有backend");
    auto plugin = loader.Instantiate("cj::physics::Plugin");
    Require(static_cast<bool>(plugin), "独立plugin注册名");
    auto engine = gz::physics::RequestEngine3d<TestFeatures>::From(plugin);
    Require(static_cast<bool>(engine), "backend完整feature兼容");
    LongUnregisteredNames(engine);
    EndpointManifold(engine);
    for (const int64_t dt : {1000000LL, 4000000LL}) {
      const auto baseline = BackendRun(engine, "unforced_" + std::to_string(dt), dt, false);
      const auto forced = BackendRun(engine, "forced_" + std::to_string(dt), dt, true);
      for (std::size_t i = 0; i < baseline.size(); ++i) {
        Near(AngleError(forced[i], baseline[i]), 0, 1e-12, "native积分姿态不受外力影响");
        for (int axis = 0; axis < 3; ++axis) {
          Near(forced[i].p[axis], baseline[i].p[axis], 1e-12, "native积分位置不受外力影响");
          Near(forced[i].v[axis], baseline[i].v[axis], 1e-12, "native积分速度不受外力影响");
          Near(forced[i].w[axis], baseline[i].w[axis], 1e-12, "native积分角速度不受外力影响");
        }
      }
    }
    std::cout << "全部私有backend直接验证通过\n";
    return 0;
  } catch (const std::exception &error) {
    std::cerr << "backend验证失败：" << error.what() << '\n';
    return 1;
  }
}
