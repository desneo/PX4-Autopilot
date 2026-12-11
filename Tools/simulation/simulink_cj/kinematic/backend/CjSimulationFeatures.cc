#include "CjSimulationFeatures.hh"

#include <dart/collision/CollisionDetector.hpp>
#include <dart/collision/CollisionGroup.hpp>
#include <dart/collision/CollisionObject.hpp>
#include <dart/collision/CollisionResult.hpp>
#include <dart/collision/Contact.hpp>
#include <dart/dynamics/Frame.hpp>
#include <gz/common/Console.hh>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <unordered_set>

namespace cj::physics {
namespace {
using Joint = dart::dynamics::Joint;
using FreeJoint = dart::dynamics::FreeJoint;
using BodyNode = dart::dynamics::BodyNode;
using gz::physics::dartsim::SimulationFeatures;

Eigen::Vector3d Vector(const double (&value)[3]) {
  return Eigen::Vector3d(value[0], value[1], value[2]);
}
void Copy(const Eigen::Vector3d &value, double (&out)[3]) {
  for (int i = 0; i < 3; ++i) out[i] = value[i];
}
void Apply(FreeJoint *joint, const CJKinematicsState &state) {
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  pose.linear() = Eigen::Quaterniond(state.q[0], state.q[1], state.q[2], state.q[3])
                      .normalized().toRotationMatrix();
  pose.translation() = Vector(state.p);
  joint->setTransform(pose);
  joint->setLinearVelocity(Vector(state.v));
  joint->setAngularVelocity(Vector(state.w));
  // 使用 DART 的 classical→spatial→generalized 转换，包含 omega×v。
  joint->setLinearAcceleration(Vector(state.a));
  joint->setAngularAcceleration(Vector(state.alpha));
  joint->setCommands(joint->getAccelerations());
}
CJKinematicsState Native(const BodyNode *body) {
  CJKinematicsState result{};
  const auto pose = body->getWorldTransform();
  Copy(pose.translation(), result.p);
  const Eigen::Quaterniond quaternion(pose.linear());
  result.q[0] = quaternion.w(); result.q[1] = quaternion.x();
  result.q[2] = quaternion.y(); result.q[3] = quaternion.z();
  Copy(body->getLinearVelocity(), result.v);
  Copy(body->getAngularVelocity(), result.w);
  Copy(body->getLinearAcceleration(), result.a);
  Copy(body->getAngularAcceleration(), result.alpha);
  return result;
}
[[noreturn]] void Fail(const std::string &world, const std::string &model,
                       int code, const std::string &message) {
  cj_kinematic_fail(world.c_str(), model.c_str(), code, message.c_str());
  throw std::runtime_error("CJ kinematic backend：" + world + "/" + model + "：" + message);
}
struct Controlled {
  std::string model;
  dart::dynamics::SkeletonPtr skeleton;
  BodyNode *root;
  FreeJoint *joint;
  CJKinematicsFrame frame;
  CJKinematicsState start;
};
}  // namespace

void CjSimulationFeatures::WorldForwardStep(
    const gz::physics::Identity &worldID,
    gz::physics::ForwardStep::Output &output,
    gz::physics::ForwardStep::State &state,
    const gz::physics::ForwardStep::Input &input) {
  auto *world = this->ReferenceInterface<DartWorld>(worldID);
  const auto worldName = world->getName();
  const auto *duration = input.Query<std::chrono::steady_clock::duration>();
  const int64_t dt = duration ?
      std::chrono::duration_cast<std::chrono::nanoseconds>(*duration).count() :
      std::llround(world->getTimeStep() * 1e9);
  if (dt <= 0) throw std::runtime_error("CJ kinematic backend：物理步长必须为正");
  // DART 的 double 时间长期累加会漂移几个 ns；以实际步长整数累加。
  // native frame/time 改变则视为显式 reset/外部改时，重新建立时间原点。
  const auto timeline = this->timelines.find(worldID.id);
  const bool consecutive = timeline != this->timelines.end() &&
      timeline->second.native_frame == static_cast<uint64_t>(world->getSimFrames()) &&
      timeline->second.native_time == world->getTime();
  const int64_t start = consecutive ? timeline->second.end_ns : std::llround(world->getTime() * 1e9);
  if (start < 0 || dt > std::numeric_limits<int64_t>::max() - start)
    throw std::runtime_error("CJ kinematic backend：仿真纳秒时间越界");
  const int64_t end = start + dt;
  using cj::diagnostics::Scope;using cj::diagnostics::Span;
  cj::diagnostics::Recorder *profile=nullptr;
  if(cj::diagnostics::Requested()) {
    auto &entry=this->performance[worldID.id];
    if(!entry)entry=std::make_unique<cj::diagnostics::Recorder>("backend",worldName);
    profile=entry.get();profile->Context(world->getSimFrames()+1,end,false,this->models.idToObject.size());
  }
  Scope total(profile,Span::BackendTotal);
  const auto finish=[&] {total.Stop();if(profile)profile->Flush();};
  Scope scan(profile,Span::ModelScanAndStart);
  std::vector<Controlled> controlled;
  std::unordered_set<const dart::dynamics::Skeleton *> skeletons;
  const uint64_t currentGen = cj_kinematic_generation();
  const std::size_t totalModels = this->models.idToObject.size();
  const std::size_t totalLinks = this->links.idToObject.size();
  const std::size_t skeletonCount = world->getNumSkeletons();
  const void *lastSkeleton = skeletonCount > 0 ?
      static_cast<const void *>(world->getSkeleton(skeletonCount - 1).get()) : nullptr;
  auto &cache = this->worldModelCaches[worldID.id];
  if (cache.generation != currentGen || cache.model_count != totalModels ||
      cache.link_count != totalLinks ||
      cache.skeleton_count != skeletonCount || cache.last_skeleton != lastSkeleton) {
    cache.registered_ids.clear();
    cache.fluid_link_ids.clear();
    cache.mobile_model_ids.clear();
    cache.mobile_link_ids.clear();
    cache.static_link_ids.clear();
    cache.static_poses_emitted = false;
    for (const auto &[id, info] : this->models.idToObject) {
      if (!info || !info->model || this->GetWorldOfModelImpl(id) != worldID.id) continue;
      if (info->model->isMobile() && info->model->getNumDofs() > 0) {
        cache.mobile_model_ids.push_back(id);
      }
      // DART skeleton 名保留嵌套模型的 :: scope，避免同名子模型串机。
      const auto modelName = info->model->getName();
      CJKinematicsStatus status{};
      const int registered = cj_kinematic_status(worldName.c_str(), modelName.c_str(), &status);
      if (registered == CJ_KINEMATIC_NOT_FOUND) {
        // 显式撤销登记后恢复原模式；未登记模型从未改变模式。
        auto old = this->originalModes.find(id);
        if (old != this->originalModes.end() && info->model->getNumTrees() == 1) {
          auto *joint = info->model->getRootJoint();
          joint->setActuatorType(old->second);
          // 端点约束在上次 world->step 清命令后写入了加速度命令。
          // 撤销时不能将这些数值重新解释为 FORCE/SERVO 的输入。
          joint->resetCommands();
          this->originalModes.erase(old);
        }
        continue;
      }
      cache.registered_ids.push_back(id);
    }
    for (const auto &[id, info] : this->links.idToObject) {
      if (!info || !info->link) continue;
      const auto containerIt = this->links.idToContainerID.find(id);
      if (containerIt == this->links.idToContainerID.end() ||
          this->GetWorldOfModelImpl(containerIt->second) != worldID.id) continue;
      if (info->inertial.has_value() && info->inertial->FluidAddedMass().has_value()) {
        cache.fluid_link_ids.push_back(id);
      }
      const auto skel = info->link->getSkeleton();
      if (skel && skel->isMobile()) {
        cache.mobile_link_ids.push_back(id);
      } else {
        cache.static_link_ids.push_back(id);
      }
    }
    cache.prev_link_poses.reserve(cache.mobile_link_ids.size() + cache.static_link_ids.size());
    cache.generation = currentGen;
    cache.model_count = totalModels;
    cache.link_count = totalLinks;
    cache.skeleton_count = skeletonCount;
    cache.last_skeleton = lastSkeleton;
  }
  controlled.reserve(cache.registered_ids.size());
  skeletons.reserve(cache.registered_ids.size());
  for (const std::size_t id : cache.registered_ids) {
    const auto modelIt = this->models.idToObject.find(id);
    if (modelIt == this->models.idToObject.end() ||
        this->GetWorldOfModelImpl(id) != worldID.id) {
      cache.generation = 0;
      continue;
    }
    const auto &info = modelIt->second;
    const auto modelName = info->model->getName();
    CJKinematicsStatus status{};
    const int registered = cj_kinematic_status(worldName.c_str(), modelName.c_str(), &status);
    if (registered == CJ_KINEMATIC_NOT_FOUND) {
      cache.generation = 0;
      auto old = this->originalModes.find(id);
      if (old != this->originalModes.end() && info->model->getNumTrees() == 1) {
        auto *joint = info->model->getRootJoint();
        joint->setActuatorType(old->second);
        joint->resetCommands();
        this->originalModes.erase(old);
      }
      continue;
    }
    if (registered || status.error_code)
      Fail(worldName, modelName, CJ_KINEMATIC_FAILED, "状态桥存在错误或无法读取登记");
    if (!info->model->isMobile() || info->model->getNumTrees() != 1)
      Fail(worldName, modelName, CJ_KINEMATIC_INVALID_FRAME,
           "受控模型必须为 mobile 且只有一棵装配完成的运动学树");
    auto *root = info->model->getRootBodyNode();
    auto *joint = dynamic_cast<FreeJoint *>(root->getParentJoint());
    if (!joint || !this->links.HasEntity(root))
      Fail(worldName, modelName, CJ_KINEMATIC_INVALID_FRAME, "模型根不是已登记的 native FreeJoint");
    const auto linkInfo = this->links.at(root);
    if (linkInfo->name != status.root_link)
      Fail(worldName, modelName, CJ_KINEMATIC_INVALID_FRAME,
           "登记 root_link 与装配完成后的模型根不一致");
    CJKinematicsFrame frame{};
    const int taken = cj_kinematic_take(worldName.c_str(), modelName.c_str(), start, end, &frame);
    if (taken)
      Fail(worldName, modelName, taken, "缺少当前物理步的完整命令，或命令时间不匹配");
    Scope native(profile,Span::NativeStart);
    this->originalModes.emplace(id, joint->getActuatorType());
    joint->setActuatorType(Joint::ACCELERATION);
    Apply(joint, frame.start);
    controlled.push_back({modelName, info->model, root, joint, frame, Native(root)});
    skeletons.insert(info->model.get());
  }
  scan.Stop();
  if(profile)profile->Context(world->getSimFrames()+1,end,false,this->models.idToObject.size(),controlled.size());

  if (controlled.empty()) {
    {Scope span(profile,Span::UpstreamSolveAndSync);
      SimulationFeatures::WorldForwardStep(worldID, output, state, input);}
    this->timelines[worldID.id] = {static_cast<uint64_t>(world->getSimFrames()), world->getTime(), end};
    this->contacts[worldID.id] = SimulationFeatures::GetContactsFromLastStep(worldID);
    finish();
    return;
  }

  // 沿用上游的 added mass、求解、NaN恢复流程；静态网格不在每步重复拷贝姿态映射。
  // 受控根在这次 dynamics/constraint solve 内已经是 ACCELERATION。
  {
    Scope span(profile,Span::UpstreamSolveAndSync);
    if (duration) {
      const std::chrono::duration<double> dtSec = *duration;
      if (std::fabs(dtSec.count() - world->getTimeStep()) > 1e-6) {
        world->setTimeStep(dtSec.count());
        gzdbg << "Simulation timestep set to: " << world->getTimeStep() << std::endl;
      }
    }
    for (const std::size_t id : cache.fluid_link_ids) {
      const auto linkIt = this->links.idToObject.find(id);
      if (linkIt == this->links.idToObject.end() || !linkIt->second ||
          !linkIt->second->inertial.has_value()) continue;
      const auto &info = linkIt->second;
      const Eigen::Vector3d com(info->inertial->Pose().Pos().X(),
                                info->inertial->Pose().Pos().Y(),
                                info->inertial->Pose().Pos().Z());
      info->link->addExtForce(info->inertial->MassMatrix().Mass() * world->getGravity(),
                              com, false, true);
    }
    world->step();
    for (const std::size_t id : cache.mobile_model_ids) {
      const auto modelIt = this->models.idToObject.find(id);
      if (modelIt == this->models.idToObject.end() || !modelIt->second) continue;
      auto &modelInfo = modelIt->second;
      const Eigen::VectorXd &positions = modelInfo->model->getPositions();
      if (positions.hasNaN()) {
        std::stringstream ss;
        ss << "Some links in model '" << modelInfo->localName << "' have invalid poses. ";
        if (modelInfo->lastGoodPositions) {
          ss << "Resetting to last known poses.";
          modelInfo->model->setPositions(*modelInfo->lastGoodPositions);
        } else {
          ss << "Resetting to zero poses.";
          modelInfo->model->resetPositions();
        }
        gzerr << ss.str() << " Also resetting velocities and accelerations to zero." << std::endl;
        modelInfo->model->resetVelocities();
        modelInfo->model->resetAccelerations();
      } else {
        modelInfo->lastGoodPositions = positions;
      }
    }
  }
  this->timelines[worldID.id] = {static_cast<uint64_t>(world->getSimFrames()), world->getTime(), end};

  for (auto &item : controlled) {
    Scope span(profile,Span::NativeEndpoint);
    if (!item.joint->isKinematic() || item.joint->getActuatorType() != Joint::ACCELERATION)
      Fail(worldName, item.model, CJ_KINEMATIC_FAILED, "求解期间 root actuator mode 被改变");
    // 外部端点是 native DART 状态约束，子关节 q/dq 和机械链均保留。
    // 随后的 Gazebo Physics 从这些 native FrameData 同步 ECM。
    const auto integrated = Native(item.root);
    Apply(item.joint, item.frame.end);
    CJKinematicsObservation observation{};
    observation.abi_version = CJ_KINEMATIC_ABI_VERSION;
    observation.struct_size = sizeof(observation);
    observation.seq = item.frame.seq;
    observation.start_ns = start; observation.end_ns = end;
    observation.native_step = world->getSimFrames();
    observation.actuator_type = item.joint->getActuatorType();
    observation.is_kinematic = item.joint->isKinematic();
    observation.start = item.start; observation.end = Native(item.root);
    observation.integrated = integrated;
    if (cj_kinematic_observe(worldName.c_str(), item.model.c_str(), &observation))
      Fail(worldName, item.model, CJ_KINEMATIC_FAILED, "native 观测提交失败");
  }
  {Scope span(profile,Span::WriteRequiredData);this->WriteRequiredData(output);}
  {
    Scope changed(profile,Span::ChangedPoseRefresh);
    auto &changes = output.Get<gz::physics::ChangedWorldPoses>();
    changes.entries.clear();
    changes.entries.reserve(
        (cache.static_poses_emitted ? 0 : cache.static_link_ids.size()) +
        cache.mobile_link_ids.size());
    if (!cache.static_poses_emitted) {
      for (const std::size_t id : cache.static_link_ids) {
        const auto linkIt = this->links.idToObject.find(id);
        if (linkIt == this->links.idToObject.end() || !linkIt->second || !linkIt->second->link)
          continue;
        gz::physics::WorldPose wp;
        wp.body = id;
        wp.pose = gz::math::eigen3::convert(linkIt->second->link->getWorldTransform());
        const auto prevIt = cache.prev_link_poses.find(id);
        if (prevIt == cache.prev_link_poses.end() ||
            !prevIt->second.Pos().Equal(wp.pose.Pos(), 1e-6) ||
            !prevIt->second.Rot().Equal(wp.pose.Rot(), 1e-6)) {
          changes.entries.push_back(wp);
          cache.prev_link_poses[id] = wp.pose;
        }
      }
      cache.static_poses_emitted = true;
    }
    for (const std::size_t id : cache.mobile_link_ids) {
      const auto linkIt = this->links.idToObject.find(id);
      if (linkIt == this->links.idToObject.end() || !linkIt->second || !linkIt->second->link)
        continue;
      auto *bn = linkIt->second->link.get();
      gz::physics::WorldPose wp;
      wp.body = id;
      wp.pose = gz::math::eigen3::convert(bn->getWorldTransform());
      const bool forceReport = skeletons.count(bn->getSkeleton().get()) != 0;
      const auto prevIt = cache.prev_link_poses.find(id);
      if (forceReport || prevIt == cache.prev_link_poses.end() ||
          !prevIt->second.Pos().Equal(wp.pose.Pos(), 1e-6) ||
          !prevIt->second.Rot().Equal(wp.pose.Rot(), 1e-6)) {
        changes.entries.push_back(wp);
        cache.prev_link_poses[id] = wp.pose;
      }
    }
  }

  auto &contacts = this->contacts[worldID.id];
  contacts = SimulationFeatures::GetContactsFromLastStep(worldID);
  // 端点几何做真实 narrow-phase 查询，复用原 bitmask/self/adjacency filter。
  // 查询结果只补充接触事件，不进入求解器，不向 prescribed root 反馈反作用。
  dart::collision::CollisionResult result;
  auto *solver = world->getConstraintSolver();
  const auto option = solver->getCollisionOption();
  {Scope span(profile,Span::EndpointCollision);
    solver->getCollisionDetector()->collide(solver->getCollisionGroup().get(), option, &result);}
  Scope merge(profile,Span::ContactMerge);
  // 只与原 solver manifold 去重，不能用循环中持续增长的 contacts 去重，
  // 否则新增 pair 的第一点会遮掉该 pair 的其余 narrow-phase 点。
  std::set<std::pair<std::size_t, std::size_t>> solverPairs;
  for (const auto &contact : contacts)
    solverPairs.emplace(std::min(contact.collision1.id, contact.collision2.id),
                        std::max(contact.collision1.id, contact.collision2.id));
  for (const auto &contact : result.getContacts()) {
    const auto *shape1 = contact.collisionObject1->getShapeFrame()->asShapeNode();
    const auto *shape2 = contact.collisionObject2->getShapeFrame()->asShapeNode();
    if (!shape1 || !shape2 || !this->shapes.HasEntity(shape1) || !this->shapes.HasEntity(shape2))
      continue;
    if (!skeletons.count(shape1->getBodyNodePtr()->getSkeleton().get()) &&
        !skeletons.count(shape2->getBodyNodePtr()->getSkeleton().get()))
      continue;
    const auto id1 = this->shapes.IdentityOf(shape1);
    const auto id2 = this->shapes.IdentityOf(shape2);
    // 已有求解器接触保留原 force；新几何事件 force=0，不伪造接触力。
    if (solverPairs.count({std::min(id1, id2), std::max(id1, id2)})) continue;
    gz::physics::CompositeData extra;
    auto &detail = extra.Get<SimulationFeatures::ExtraContactData>();
    detail.force = Eigen::Vector3d::Zero();
    detail.normal = contact.normal; detail.depth = contact.penetrationDepth;
    contacts.push_back({this->GenerateIdentity(id1, this->shapes.at(id1)),
                        this->GenerateIdentity(id2, this->shapes.at(id2)), contact.point, extra});
  }
  merge.Stop();finish();
}

std::vector<CjSimulationFeatures::ContactInternal>
CjSimulationFeatures::GetContactsFromLastStep(const gz::physics::Identity &world) const {
  const auto it = this->contacts.find(world.id);
  return it == this->contacts.end() ? SimulationFeatures::GetContactsFromLastStep(world) : it->second;
}
}  // namespace cj::physics
