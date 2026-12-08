#include <gz/physics/Register.hh>
#include <dart/collision/CollisionDetector.hpp>
#include "AddedMassFeatures.hh"
#include "CustomFeatures.hh"
#include "JointFeatures.hh"
#include "KinematicsFeatures.hh"
#include "LinkFeatures.hh"
#include "SDFFeatures.hh"
#include "ShapeFeatures.hh"
#include "EntityManagementFeatures.hh"
#include "FreeGroupFeatures.hh"
#include "ModelFeatures.hh"
#include "WorldFeatures.hh"
#include "CjSimulationFeatures.hh"

namespace cj::physics {
using namespace gz::physics;
using namespace gz::physics::dartsim;
// 类名不能为 Features，否则遮蔽 FeatureList::Features tuple，Registrar会递归。
struct CjFeatures : FeatureList<AddedMassFeatureList, CustomFeatureList,
    EntityManagementFeatureList, FreeGroupFeatureList, JointFeatureList,
    ModelFeatureList, KinematicsFeatureList, LinkFeatureList, SDFFeatureList,
    ShapeFeatureList, SimulationFeatureList, WorldFeatureList> {};

class Plugin : public virtual Base, public virtual AddedMassFeatures,
    public virtual CustomFeatures, public virtual EntityManagementFeatures,
    public virtual FreeGroupFeatures, public virtual JointFeatures,
    public virtual ModelFeatures, public virtual KinematicsFeatures,
    public virtual LinkFeatures, public virtual SDFFeatures,
    public virtual ShapeFeatures, public virtual CjSimulationFeatures,
    public virtual WorldFeatures {};

// 保留上游插件卸载时的 collision factory 生命周期保护（gz-physics issue 442）。
namespace {
struct UnregisterCollisionDetectors {
  ~UnregisterCollisionDetectors() {
    dart::collision::CollisionDetector::getFactory()->unregisterAllCreators();
  }
} unregisterAtUnload;
}
GZ_PHYSICS_ADD_PLUGIN(Plugin, FeaturePolicy3d, CjFeatures)
}  // namespace cj::physics
