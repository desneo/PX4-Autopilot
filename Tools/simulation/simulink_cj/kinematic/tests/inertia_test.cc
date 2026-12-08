#include "cj_kinematic.h"
#include "World.hh"
#include <gz/plugin/Loader.hh>
#include <gz/physics/RequestEngine.hh>
#include <gz/physics/GetEntities.hh>
#include <gz/physics/ForwardStep.hh>
#include <gz/physics/FrameSemantics.hh>
#include <gz/physics/sdf/ConstructWorld.hh>
#include <sdf/Root.hh>
#include <dart/dynamics/FreeJoint.hpp>
#include <dart/dynamics/RevoluteJoint.hpp>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>

namespace {
void Require(bool value, const std::string &message) {
  if (!value) throw std::runtime_error(message);
}
void Near(double actual, double expected, double tolerance, const char *label) {
  if (!std::isfinite(actual) || std::abs(actual - expected) > tolerance) {
    std::cerr << label << "：actual=" << actual << " expected=" << expected
              << " tolerance=" << tolerance << '\n';
    throw std::runtime_error(label);
  }
}

// 不命名为 Features，避免遮蔽 FeatureList 的同名类型成员。
struct InertiaFeatureList : gz::physics::FeatureList<
    gz::physics::GetEntities, gz::physics::LinkFrameSemantics,
    gz::physics::ForwardStep, gz::physics::dartsim::RetrieveWorld,
    gz::physics::sdf::ConstructSdfWorld> {};

struct Case {
  const char *name;
  double acceleration;
  double gravity;
  double angle;
  double spin;
};

std::string WorldSdf(const std::string &name, double gravity) {
  // bob 的 link 原点就是铰链，COM 在初始原点下方 1m。
  // 绕 +Y 的正角度将 COM 转向 -X，因此 +X 基座加速对应正关节加速度。
  return "<sdf version='1.9'><world name='" + name + "'><gravity>0 0 " +
    std::to_string(-gravity) + "</gravity><model name='controlled'>"
    "<link name='base_link'><inertial><mass>10</mass><inertia>"
    "<ixx>1</ixx><iyy>1</iyy><izz>1</izz></inertia></inertial></link>"
    "<link name='bob'><inertial><pose>0 0 -1 0 0 0</pose><mass>1</mass>"
    "<inertia><ixx>0.001</ixx><iyy>0.001</iyy><izz>0.001</izz></inertia>"
    "</inertial></link><joint name='hinge' type='revolute'>"
    "<parent>base_link</parent><child>bob</child><axis><xyz>0 1 0</xyz>"
    "<dynamics><damping>0</damping><friction>0</friction></dynamics>"
    "</axis></joint></model></world></sdf>";
}

CJKinematicsState Motion(const Case &test, int64_t ns) {
  const double t = ns * 1e-9;
  CJKinematicsState state{};
  state.p[0] = .5 * test.acceleration * t * t;
  state.v[0] = test.acceleration * t;
  state.a[0] = test.acceleration;
  state.q[0] = std::cos(.5 * test.spin * t);
  state.q[3] = std::sin(.5 * test.spin * t);
  state.w[2] = test.spin;
  return state;
}

void Run(gz::physics::Engine3dPtr<InertiaFeatureList> engine,
         const Case &test, int64_t dt) {
  const std::string name = std::string(test.name) + "_" + std::to_string(dt);
  sdf::Root sdf;
  const auto errors = sdf.LoadSdfString(WorldSdf(name, test.gravity));
  for (const auto &error : errors) std::cerr << error << '\n';
  Require(errors.empty(), "SDF解析失败");
  auto world = engine->ConstructWorld(*sdf.WorldByIndex(0));
  Require(static_cast<bool>(world), "构造world失败");
  auto native = world->GetDartsimWorld();
  auto skeleton = native->getSkeleton("controlled");
  Require(static_cast<bool>(skeleton), "原生模型缺失");
  auto *root = skeleton->getRootBodyNode();
  auto *rootJoint = dynamic_cast<dart::dynamics::FreeJoint *>(root->getParentJoint());
  auto *hinge = dynamic_cast<dart::dynamics::RevoluteJoint *>(skeleton->getJoint("hinge"));
  Require(rootJoint && hinge, "FreeJoint或原生RevoluteJoint缺失");
  hinge->setActuatorType(dart::dynamics::Joint::PASSIVE);
  // 只在初始时设置关节状态；步进过程中从不重置 q/dq/ddq。
  hinge->setPosition(0, test.angle);
  hinge->setVelocity(0, 0);
  Require(cj_kinematic_register(name.c_str(), "controlled", "base_link") == 0, "登记失败");

  // m=L=1，Iyy=.001。各向同性的 COM 惯量使绕 Z 的自转项不额外依赖 q。
  const double expectedFirst = (test.acceleration * std::cos(test.angle) -
      test.gravity * std::sin(test.angle) + test.spin * test.spin *
      std::sin(test.angle) * std::cos(test.angle)) / 1.001;
  std::cout << "用例=" << name << " 首步理论qdd=" << expectedFirst << '\n';
  double previousQ = test.angle, previousDq = 0, firstDq = 0;
  constexpr uint64_t steps = 100;
  for (uint64_t seq = 1; seq <= steps; ++seq) {
    const int64_t start = static_cast<int64_t>(seq - 1) * dt;
    CJKinematicsFrame frame{};
    frame.abi_version = CJ_KINEMATIC_ABI_VERSION;
    frame.struct_size = sizeof(frame);
    frame.seq = seq; frame.start_ns = start; frame.end_ns = start + dt;
    frame.start = Motion(test, start); frame.end = Motion(test, start + dt);
    Require(cj_kinematic_submit(name.c_str(), "controlled", &frame) == 0, "提交失败");
    gz::physics::ForwardStep::Output output;
    gz::physics::ForwardStep::State state;
    gz::physics::ForwardStep::Input input;
    input.Get<std::chrono::steady_clock::duration>() = std::chrono::nanoseconds(dt);
    world->Step(output, state, input);
    CJKinematicsObservation observation{};
    Require(cj_kinematic_copy_observed(name.c_str(), "controlled", &observation) == 0,
            "原生观测缺失");
    Require(observation.seq == seq && observation.start_ns == start &&
            observation.end_ns == start + dt && observation.native_step == seq,
            "桥和原生步进时钟不一致");
    Require(observation.is_kinematic &&
            observation.actuator_type == dart::dynamics::Joint::ACCELERATION &&
            rootJoint->getActuatorType() == dart::dynamics::Joint::ACCELERATION,
            "root未保持ACCELERATION模式");
    Require(hinge->getActuatorType() == dart::dynamics::Joint::PASSIVE,
            "下游关节被改为非PASSIVE");
    const double q = hinge->getPosition(0), dq = hinge->getVelocity(0);
    const double ddq = hinge->getAcceleration(0);
    Require(std::isfinite(q) && std::isfinite(dq) && std::isfinite(ddq), "原生关节非有限");
    if (seq == 1) {
      Near(ddq, expectedFirst, 1e-8, "首步原生关节加速度");
      Near((dq - previousDq) / (dt * 1e-9), expectedFirst, 1e-8, "首步速度积分");
      firstDq = dq;
    }
    // DART 采用半隐式 Euler；该断言同时证明下一步确实继承了上一步的 dq/q。
    Near(dq, previousDq + ddq * dt * 1e-9, 1e-10, "关节速度连续积分");
    Near(q, previousQ + dq * dt * 1e-9, 1e-10, "关节位置连续积分");
    for (int i = 0; i < 3; ++i) {
      Near(observation.start.a[i], frame.start.a[i], 1e-10, "native初态根线加速度");
      Near(observation.integrated.a[i], frame.start.a[i], 1e-10, "native解算根线加速度");
      Near(observation.end.p[i], frame.end.p[i], 1e-10, "native根端点位置");
      Near(root->getWorldTransform().translation()[i], frame.end.p[i], 1e-10,
           "实际根端点位置");
      Near(observation.end.v[i], frame.end.v[i], 1e-10, "native根端点线速度");
      Near(observation.end.w[i], frame.end.w[i], 1e-10, "native根端点角速度");
      Near(observation.end.a[i], frame.end.a[i], 1e-10, "native根端点线加速度");
    }
    for (int i = 0; i < 4; ++i)
      Near(observation.end.q[i], frame.end.q[i], 1e-10, "native根端点四元数");
    if (expectedFirst == 0) {
      Near(q, test.angle, 1e-11, "无激励关节位置");
      Near(dq, 0, 1e-11, "无激励关节速度");
      Near(ddq, 0, 1e-11, "无激励关节加速度");
    }
    std::cout << name << ',' << seq << ',' << frame.end_ns << ',' << q << ',' << dq
              << ',' << ddq << ',' << observation.end.p[0] << ','
              << observation.end.v[0] << ',' << observation.integrated.a[0] << '\n';
    previousQ = q; previousDq = dq;
  }
  if (expectedFirst != 0) {
    Require(std::abs(previousDq) > std::abs(firstDq) * 20,
            "下游速度没有跨步累积，可能被重置");
    Require((previousQ - test.angle) * expectedFirst > 1e-4,
            "下游自由关节没有按惯性响应");
  }
  Require(cj_kinematic_unregister(name.c_str(), "controlled") == 0, "撤销登记失败");
  std::cout << "通过=" << name << " 最终q=" << previousQ << " 最终dq=" << previousDq << '\n';
}
}  // namespace

int main(int argc, char **argv) {
  try {
    std::cout << std::setprecision(17);
    Require(argc == 2, "用法：cj-inertia-test 私有backend.so");
    gz::plugin::Loader loader;
    Require(!loader.LoadLib(argv[1]).empty(), "私有backend加载失败");
    auto plugin = loader.Instantiate("cj::physics::Plugin");
    auto engine = gz::physics::RequestEngine3d<InertiaFeatureList>::From(plugin);
    Require(static_cast<bool>(engine), "backend不支持所需features");
    const Case cases[] = {
      {"translation_zero", 0, 0, 0, 0},
      {"translation_acceleration", 1, 0, 0, 0},
      {"gravity_pendulum", 0, 9.81, .2, 0},
      {"spin_zero", 0, 0, .2, 0},
      {"spin_centrifugal", 0, 0, .2, 2},
    };
    std::cout << "列=用例,seq,end_ns,q,dq,ddq,root_px,root_vx,integrated_ax\n";
    for (const int64_t dt : {1000000LL, 4000000LL})
      for (const auto &test : cases) Run(engine, test, dt);
    std::cout << "全部通过：1ms/4ms根加速度惯性、零激励、重力自由摆、离心项和连续原生关节状态\n";
    return 0;
  } catch (const std::exception &error) {
    std::cerr << "惯性测试失败：" << error.what() << '\n';
    return 1;
  }
}
