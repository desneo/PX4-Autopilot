#ifndef CJ_SIMULATION_FEATURES_HH
#define CJ_SIMULATION_FEATURES_HH

#include "SimulationFeatures.hh"
#include "cj_kinematic.h"
#include <map>
#include <set>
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
  std::map<std::size_t, Timeline> timelines;
  std::map<std::size_t, dart::dynamics::Joint::ActuatorType> originalModes;
  std::map<std::size_t, std::vector<ContactInternal>> contacts;
};
}  // namespace cj::physics
#endif
