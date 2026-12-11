#include "cj_kinematic.h"

#include <atomic>
#include <cmath>
#include <cstring>
#include <map>
#include <mutex>
#include <string>
#include <utility>

namespace {
struct Entry {
  std::string root;
  CJKinematicsFrame pending{};
  CJKinematicsObservation observation{};
  uint64_t submitted{0};
  uint64_t taken{0};
  int64_t last_end{0};
  int64_t last_start{0};
  bool has_pending{false};
  bool has_observation{false};
  int error{0};
  std::string message;
};
std::mutex mutex;
std::map<std::pair<std::string, std::string>, Entry> entries;
std::atomic<uint64_t> generation{1};

bool Name(const char *value) {
  return value && value[0] && std::strlen(value) < CJ_KINEMATIC_NAME_CAPACITY;
}
bool Key(const char *world, const char *model) { return Name(world) && Name(model); }
// 普通未登记模型也会查询状态，不能将登记长度上限施加于这些合法名称。
bool LookupKey(const char *world, const char *model) {
  return world && world[0] && model && model[0];
}
bool State(const CJKinematicsState &state) {
  for (const double *data : {state.p, state.v, state.w, state.a, state.alpha})
    for (int i = 0; i < 3; ++i)
      if (!std::isfinite(data[i])) return false;
  double squared = 0;
  for (double value : state.q) {
    if (!std::isfinite(value)) return false;
    squared += value * value;
  }
  return std::fabs(squared - 1.0) <= 1e-9;
}
template <typename T> bool Header(const T *value) {
  return value && value->abi_version == CJ_KINEMATIC_ABI_VERSION &&
         value->struct_size == sizeof(T);
}
template <size_t N> void Text(char (&buffer)[N], const std::string &value) {
  std::strncpy(buffer, value.c_str(), N - 1);
  buffer[N - 1] = 0;
}
}  // namespace

extern "C" {
uint32_t cj_kinematic_abi_version(void) { return CJ_KINEMATIC_ABI_VERSION; }
uint64_t cj_kinematic_generation(void) { return generation.load(std::memory_order_acquire); }

int cj_kinematic_register(const char *world, const char *model, const char *root) {
  if (!Key(world, model) || !Name(root)) return CJ_KINEMATIC_INVALID_ARGUMENT;
  std::lock_guard<std::mutex> lock(mutex);
  const auto key = std::make_pair(std::string(world), std::string(model));
  auto it = entries.find(key);
  if (it != entries.end())
    return it->second.root == root ? CJ_KINEMATIC_OK : CJ_KINEMATIC_INVALID_ARGUMENT;
  Entry entry;
  entry.root = root;
  entries.emplace(key, std::move(entry));
  generation.fetch_add(1, std::memory_order_acq_rel);
  return CJ_KINEMATIC_OK;
}
int cj_kinematic_unregister(const char *world, const char *model) {
  if (!Key(world, model)) return CJ_KINEMATIC_INVALID_ARGUMENT;
  std::lock_guard<std::mutex> lock(mutex);
  if (!entries.erase({world, model})) return CJ_KINEMATIC_NOT_FOUND;
  generation.fetch_add(1, std::memory_order_acq_rel);
  return CJ_KINEMATIC_OK;
}
int cj_kinematic_reset(const char *world, const char *model) {
  if (!Key(world, model)) return CJ_KINEMATIC_INVALID_ARGUMENT;
  std::lock_guard<std::mutex> lock(mutex);
  auto it = entries.find({world, model});
  if (it == entries.end()) return CJ_KINEMATIC_NOT_FOUND;
  const auto root = it->second.root;
  it->second = Entry{};
  it->second.root = root;
  generation.fetch_add(1, std::memory_order_acq_rel);
  return CJ_KINEMATIC_OK;
}
int cj_kinematic_submit(const char *world, const char *model,
                        const CJKinematicsFrame *frame) {
  if (!Key(world, model) || !Header(frame)) return CJ_KINEMATIC_INVALID_ARGUMENT;
  if (frame->start_ns < 0 || frame->end_ns <= frame->start_ns ||
      !State(frame->start) || !State(frame->end)) return CJ_KINEMATIC_INVALID_FRAME;
  std::lock_guard<std::mutex> lock(mutex);
  auto it = entries.find({world, model});
  if (it == entries.end()) return CJ_KINEMATIC_NOT_FOUND;
  auto &entry = it->second;
  if (entry.error) return CJ_KINEMATIC_FAILED;
  if (entry.has_pending) return CJ_KINEMATIC_PENDING;
  if (frame->seq != entry.submitted + 1 || frame->seq == 0)
    return CJ_KINEMATIC_SEQUENCE;
  if (entry.taken && frame->start_ns != entry.last_end) return CJ_KINEMATIC_TIMING;
  entry.pending = *frame;
  entry.has_pending = true;
  entry.submitted = frame->seq;
  return CJ_KINEMATIC_OK;
}
int cj_kinematic_copy_pending(const char *world, const char *model,
                              CJKinematicsFrame *frame) {
  if (!Key(world, model) || !frame) return CJ_KINEMATIC_INVALID_ARGUMENT;
  std::lock_guard<std::mutex> lock(mutex);
  auto it = entries.find({world, model});
  if (it == entries.end() || !it->second.has_pending) return CJ_KINEMATIC_NOT_FOUND;
  if (it->second.error) return CJ_KINEMATIC_FAILED;
  *frame = it->second.pending;
  return CJ_KINEMATIC_OK;
}
int cj_kinematic_take(const char *world, const char *model, int64_t start_ns,
                      int64_t end_ns, CJKinematicsFrame *frame) {
  if (!Key(world, model) || !frame) return CJ_KINEMATIC_INVALID_ARGUMENT;
  std::lock_guard<std::mutex> lock(mutex);
  auto it = entries.find({world, model});
  if (it == entries.end()) return CJ_KINEMATIC_NOT_FOUND;
  auto &entry = it->second;
  if (entry.error) return CJ_KINEMATIC_FAILED;
  if (!entry.has_pending) return CJ_KINEMATIC_NOT_FOUND;
  if (entry.pending.start_ns != start_ns || entry.pending.end_ns != end_ns)
    return CJ_KINEMATIC_TIMING;
  *frame = entry.pending;
  entry.has_pending = false;
  entry.taken = frame->seq;
  entry.last_start = start_ns;
  entry.last_end = end_ns;
  return CJ_KINEMATIC_OK;
}
int cj_kinematic_observe(const char *world, const char *model,
                         const CJKinematicsObservation *observation) {
  if (!Key(world, model) || !Header(observation)) return CJ_KINEMATIC_INVALID_ARGUMENT;
  if (!State(observation->start) || !State(observation->end) || !State(observation->integrated))
    return CJ_KINEMATIC_INVALID_FRAME;
  std::lock_guard<std::mutex> lock(mutex);
  auto it = entries.find({world, model});
  if (it == entries.end()) return CJ_KINEMATIC_NOT_FOUND;
  auto &entry = it->second;
  if (entry.error) return CJ_KINEMATIC_FAILED;
  if (!entry.taken || observation->seq != entry.taken) return CJ_KINEMATIC_SEQUENCE;
  if (observation->end_ns != entry.last_end ||
      observation->start_ns != entry.last_start) return CJ_KINEMATIC_TIMING;
  if (observation->is_kinematic != 1 || observation->native_step == 0)
    return CJ_KINEMATIC_INVALID_FRAME;
  entry.observation = *observation;
  entry.has_observation = true;
  return CJ_KINEMATIC_OK;
}
int cj_kinematic_copy_observed(const char *world, const char *model,
                               CJKinematicsObservation *observation) {
  if (!Key(world, model) || !observation) return CJ_KINEMATIC_INVALID_ARGUMENT;
  std::lock_guard<std::mutex> lock(mutex);
  auto it = entries.find({world, model});
  if (it == entries.end() || !it->second.has_observation) return CJ_KINEMATIC_NOT_FOUND;
  if (it->second.error) return CJ_KINEMATIC_FAILED;
  *observation = it->second.observation;
  return CJ_KINEMATIC_OK;
}
int cj_kinematic_status(const char *world, const char *model, CJKinematicsStatus *status) {
  if (!LookupKey(world, model) || !status) return CJ_KINEMATIC_INVALID_ARGUMENT;
  std::lock_guard<std::mutex> lock(mutex);
  auto it = entries.find({world, model});
  if (it == entries.end()) return CJ_KINEMATIC_NOT_FOUND;
  const auto &entry = it->second;
  *status = CJKinematicsStatus{};
  status->abi_version = CJ_KINEMATIC_ABI_VERSION;
  status->struct_size = sizeof(*status);
  status->submitted_seq = entry.submitted;
  status->taken_seq = entry.taken;
  status->observed_seq = entry.has_observation ? entry.observation.seq : 0;
  status->has_pending = entry.has_pending;
  status->error_code = entry.error;
  Text(status->root_link, entry.root);
  Text(status->error_message, entry.message);
  return CJ_KINEMATIC_OK;
}
int cj_kinematic_fail(const char *world, const char *model, int code, const char *message) {
  if (!Key(world, model) || code <= 0 || !message) return CJ_KINEMATIC_INVALID_ARGUMENT;
  std::lock_guard<std::mutex> lock(mutex);
  auto it = entries.find({world, model});
  if (it == entries.end()) return CJ_KINEMATIC_NOT_FOUND;
  it->second.error = code;
  it->second.message = message;
  generation.fetch_add(1, std::memory_order_acq_rel);
  return CJ_KINEMATIC_OK;
}
}  // extern "C"
