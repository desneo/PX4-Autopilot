#ifndef CJ_SIMULATION_FEATURES_HH
#define CJ_SIMULATION_FEATURES_HH

#include "SimulationFeatures.hh"
#include "cj_kinematic.h"
#include "cj_performance.h"
#include <map>
#include <memory>
#include <set>
#include <unordered_map>
#include <vector>

namespace cj::physics {
/* 在现有 DART 求解器内规定 root。所有未登记模型沿用上游行为。
 * backend 只输出 native 状态，Gazebo PostUpdate 不参与状态修正。 */
class CjSimulationFeatures : public virtual gz::physics::dartsim::SimulationFeatures {
 public:
  void WorldForwardStep(const gz::physics::Identity &world,
                       gz::physics::ForwardStep::Output &output,
                       gz::physics::ForwardStep::State &state,
                       const gz::physics::ForwardStep::Input &input) override;
  std::vector<ContactInternal> GetContactsFromLastStep(
      const gz::physics::Identity &world) const override;

 private:
  struct Timeline {
    uint64_t native_frame;
    double native_time;
    int64_t end_ns;
  };
  struct WorldModelCache {
    uint64_t generation{0};
    std::size_t model_count{0};
    std::size_t link_count{0};
    std::size_t skeleton_count{0};
    const void *last_skeleton{nullptr};
    bool static_poses_emitted{false};
    std::vector<std::size_t> registered_ids;
    std::vector<std::size_t> fluid_link_ids;
    std::vector<std::size_t> mobile_model_ids;
    std::vector<std::size_t> mobile_link_ids;
    std::vector<std::size_t> static_link_ids;
    std::unordered_map<std::size_t, gz::math::Pose3d> prev_link_poses;
  };
  std::map<std::size_t, Timeline> timelines;
  std::map<std::size_t, WorldModelCache> worldModelCaches;
  std::map<std::size_t, dart::dynamics::Joint::ActuatorType> originalModes;
  std::map<std::size_t, std::vector<ContactInternal>> contacts;
  std::map<std::size_t, std::unique_ptr<cj::diagnostics::Recorder>> performance;
};
}  // namespace cj::physics
#endif
