// 只读取真实 World 组件。采样早于逐机 driver；不驱动机体、不等待任何worker。
#include "cj_gazebo_environment.h"
#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>
#include <gz/sim/World.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/LinearVelocity.hh>
#include <gz/sim/components/Wind.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <cmath>
#include <stdexcept>
#include <string>

namespace cj_runtime {
class GazeboEnvironment final:public gz::sim::System,public gz::sim::ISystemConfigure,
    public gz::sim::ISystemConfigurePriority,public gz::sim::ISystemPreUpdate
{
 public:
  gz::sim::System::PriorityType ConfigurePriority() override {return -200;}
  ~GazeboEnvironment() override {if(!name.empty())cj_world_environment_remove(name.c_str());}
  void Configure(const gz::sim::Entity &entity,const std::shared_ptr<const sdf::Element> &,
      gz::sim::EntityComponentManager &ecm,gz::sim::EventManager &) override
  {
    world=gz::sim::World(entity);
    const auto worldName=world.Name(ecm);
    if(!world.Valid(ecm) || !worldName)throw std::runtime_error("CJ环境采集器必须挂在有名称的world");
    name=*worldName;
    Publish(0,ecm);
  }
  void PreUpdate(const gz::sim::UpdateInfo &info,gz::sim::EntityComponentManager &ecm) override
  {
    const auto time=std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime).count();
    const auto dt=std::chrono::duration_cast<std::chrono::nanoseconds>(info.dt).count();
    Publish(info.paused?time:time-dt,ecm);
  }
 private:
  void Publish(std::int64_t time,const gz::sim::EntityComponentManager &ecm)
  {
    const auto gravity=world.Gravity(ecm);
    const auto atmosphere=world.Atmosphere(ecm);
    const auto coordinates=world.SphericalCoordinates(ecm);
    if(!gravity || !atmosphere || !coordinates)
      throw std::runtime_error("CJ环境缺少World gravity/Atmosphere/spherical_coordinates真实组件");
    if(atmosphere->Type()!=sdf::AtmosphereType::ADIABATIC ||
       coordinates->Surface()!=gz::math::SphericalCoordinates::EARTH_WGS84)
      throw std::runtime_error("CJ环境只接受WGS84与adiabatic大气");
    CJWorldEnvironmentSnapshot s{}; s.version=CJ_ENVIRONMENT_VERSION;
    s.struct_size=sizeof(s);s.environment_time_ns=time;
    for(int i=0;i<3;++i)s.gravity_enu[i]=(*gravity)[i];
    const auto winds=ecm.EntitiesByComponents(gz::sim::components::Wind());
    bool found=false;
    for(const auto wind:winds)
    {
      const auto *parent=ecm.Component<gz::sim::components::ParentEntity>(wind);
      if(parent && parent->Data()!=world.Entity())continue;
      if(found)throw std::runtime_error("CJ环境world中存在多个wind实体，拒绝猜测风源");
      const auto *worldWind=ecm.Component<gz::sim::components::WorldLinearVelocity>(wind);
      const auto *localWind=ecm.Component<gz::sim::components::LinearVelocity>(wind);
      if(!worldWind && !localWind)throw std::runtime_error("CJ环境wind实体没有速度组件");
      const auto value=worldWind?worldWind->Data():localWind->Data();
      for(int i=0;i<3;++i)s.wind_enu[i]=value[i];found=true;
    }
    s.temperature_sea_level_K=atmosphere->Temperature().Kelvin();
    s.pressure_sea_level_Pa=atmosphere->Pressure();
    s.temperature_gradient_K_per_m=atmosphere->TemperatureGradient();
    s.latitude_deg=coordinates->LatitudeReference().Degree();
    s.longitude_deg=coordinates->LongitudeReference().Degree();
    s.elevation_m=coordinates->ElevationReference();s.heading_deg=coordinates->HeadingOffset().Degree();
    if(cj_world_environment_publish(name.c_str(),&s)!=0)
      throw std::runtime_error("CJ环境快照无效，禁止忽略或回退固定环境");
  }
  gz::sim::World world;std::string name;
};
}
GZ_ADD_PLUGIN(cj_runtime::GazeboEnvironment,gz::sim::System,cj_runtime::GazeboEnvironment::ISystemConfigure,
  cj_runtime::GazeboEnvironment::ISystemConfigurePriority,cj_runtime::GazeboEnvironment::ISystemPreUpdate)
