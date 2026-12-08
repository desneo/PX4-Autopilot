#include "cj_gazebo_environment.h"
#include <cmath>
#include <cstring>
#include <map>
#include <mutex>
#include <string>

namespace {
std::mutex mutex;
std::map<std::string,CJWorldEnvironmentSnapshot> snapshots;
bool Name(const char *name) {return name && name[0] && std::strlen(name)<256;}
bool Valid(const CJWorldEnvironmentSnapshot &s)
{
  if(s.version!=CJ_ENVIRONMENT_VERSION || s.struct_size!=sizeof(s) || s.environment_time_ns<0) return false;
  for(const auto *v:{s.gravity_enu,s.wind_enu}) for(int i=0;i<3;++i) if(!std::isfinite(v[i])) return false;
  for(const auto value:{s.temperature_sea_level_K,s.pressure_sea_level_Pa,s.temperature_gradient_K_per_m,
      s.latitude_deg,s.longitude_deg,s.elevation_m,s.heading_deg}) if(!std::isfinite(value)) return false;
  return s.temperature_sea_level_K>0 && s.pressure_sea_level_Pa>0 &&
    std::abs(s.latitude_deg)<=90 && std::abs(s.longitude_deg)<=180 && std::abs(s.heading_deg)<1e-12;
}
}
extern "C" {
int cj_world_environment_publish(const char *world,const CJWorldEnvironmentSnapshot *snapshot)
{
  if(!Name(world) || !snapshot || !Valid(*snapshot)) return 2;
  std::lock_guard<std::mutex> lock(mutex); snapshots[world]=*snapshot; return 0;
}
int cj_world_environment_copy(const char *world,CJWorldEnvironmentSnapshot *snapshot)
{
  if(!Name(world) || !snapshot) return 2;
  std::lock_guard<std::mutex> lock(mutex); const auto found=snapshots.find(world);
  if(found==snapshots.end()) return 1;
  *snapshot=found->second; return 0;
}
int cj_world_environment_remove(const char *world)
{
  if(!Name(world)) return 2;
  std::lock_guard<std::mutex> lock(mutex); return snapshots.erase(world)?0:1;
}
}
