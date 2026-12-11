// 外部运动只通过共享桥提交；PostUpdate 对 ECM 和物理后端均只读。
#include "cj_kinematic.h"
#include "cj_gazebo_environment.h"
#include "cj_performance.h"
#include "cj_parallel_requests.h"
#include <gz/common/Console.hh>
#include <gz/math/Pose3.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Camera.hh>
#include <gz/sim/components/JointPosition.hh>
#include <gz/sim/components/JointVelocity.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/World.hh>
#include <sdf/Element.hh>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <deque>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>
#include <sys/socket.h>
#include <sys/time.h>
#include <sys/un.h>
#include <unistd.h>

namespace cj_kinematic
{
using gz::math::Pose3d;
using gz::math::Quaterniond;
using gz::math::Vector3d;
using gz::sim::Entity;
constexpr double kPi = 3.14159265358979323846;
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

double Seconds(std::int64_t ns) { return static_cast<double>(ns) * 1e-9; }
std::int64_t Nanoseconds(double seconds)
{
  if (!std::isfinite(seconds) || std::abs(seconds) > 1e9)
    throw std::runtime_error("时间超出可表示范围");
  return std::llround(seconds * 1e9);
}
template <class T> T Option(const std::shared_ptr<const sdf::Element> &sdf,
                            const std::string &key, const T &fallback)
{
  return sdf && sdf->HasElement(key) ? sdf->Get<T>(key) : fallback;
}
void Store(double out[3], const Vector3d &v)
{ out[0]=v.X(); out[1]=v.Y(); out[2]=v.Z(); }
Vector3d Vec(const double v[3]) { return {v[0],v[1],v[2]}; }
Pose3d Pose(const CJKinematicsState &s)
{ return {Vec(s.p), Quaterniond(s.q[0],s.q[1],s.q[2],s.q[3])}; }
CJKinematicsState Translate(CJKinematicsState state,const Vector3d &offset)
{
  // 多机仅平移世界原点，不改变姿态或任何运动导数。
  Store(state.p,Vec(state.p)+offset);
  return state;
}

CJKinematicsState Synthetic(double time)
{
  // 五次时间窗使起动和停止时速度、加速度连续，并保留非零最终位置/姿态。
  const double u=std::clamp((time-2.0)/8.0,0.0,1.0);
  const double s=u*u*u*(10+u*(-15+6*u));
  const double sd=(time>2 && time<10) ? 30*u*u*(1-u)*(1-u)/8 : 0;
  const double sdd=(time>2 && time<10) ? 60*u*(1-u)*(1-2*u)/64 : 0;
  const double a=2*kPi*s, b=kPi*s;
  CJKinematicsState result{};
  Store(result.p,{.6*s,.1*std::sin(b),5+.1*std::sin(a)});
  const Vector3d dp(.6,.1*kPi*std::cos(b),.2*kPi*std::cos(a));
  const Vector3d ddp(0,-.1*kPi*kPi*std::sin(b),-.4*kPi*kPi*std::sin(a));
  Store(result.v,dp*sd); Store(result.a,ddp*sd*sd+dp*sdd);
  const double roll=.08*std::sin(a), pitch=.06*std::sin(b), yaw=.2*s+.1*std::sin(a);
  const double rd=.16*kPi*std::cos(a)*sd;
  const double pd=.06*kPi*std::cos(b)*sd;
  const double yd=(.2+.2*kPi*std::cos(a))*sd;
  const double rdd=-.32*kPi*kPi*std::sin(a)*sd*sd+.16*kPi*std::cos(a)*sdd;
  const double pdd=-.06*kPi*kPi*std::sin(b)*sd*sd+.06*kPi*std::cos(b)*sdd;
  const double ydd=-.4*kPi*kPi*std::sin(a)*sd*sd+(.2+.2*kPi*std::cos(a))*sdd;
  const Quaterniond q(roll,pitch,yaw);
  result.q[0]=q.W(); result.q[1]=q.X(); result.q[2]=q.Y(); result.q[3]=q.Z();
  const Vector3d ar(std::cos(yaw)*std::cos(pitch),std::sin(yaw)*std::cos(pitch),-std::sin(pitch));
  const Vector3d ap(-std::sin(yaw),std::cos(yaw),0), az(0,0,1);
  const Vector3d ard=Vector3d(-std::sin(yaw)*std::cos(pitch),std::cos(yaw)*std::cos(pitch),0)*yd
    +Vector3d(-std::cos(yaw)*std::sin(pitch),-std::sin(yaw)*std::sin(pitch),-std::cos(pitch))*pd;
  const Vector3d apd=Vector3d(-std::cos(yaw),-std::sin(yaw),0)*yd;
  Store(result.w,ar*rd+ap*pd+az*yd);
  Store(result.alpha,ar*rdd+ard*rd+ap*pdd+apd*pd+az*ydd);
  return result;
}

std::vector<std::string> Split(const std::string &line)
{
  std::vector<std::string> result; std::stringstream input(line); std::string item;
  while (std::getline(input,item,','))
  {
    const auto begin=item.find_first_not_of(" \t\r");
    const auto end=item.find_last_not_of(" \t\r");
    result.push_back(begin==std::string::npos ? "" : item.substr(begin,end-begin+1));
  }
  return result;
}
class CsvSource
{
 public:
  void Load(const std::string &path)
  {
    std::ifstream file(path); std::string line;
    if (!file || !std::getline(file,line)) throw std::runtime_error("无法读取轨迹 CSV："+path);
    const auto header=Split(line); std::map<std::string,std::size_t> fields;
    for (std::size_t i=0;i<header.size();++i)
      if (!fields.emplace(header[i],i).second) throw std::runtime_error("CSV 列名重复");
    const std::array<std::string,20> names={"time","px","py","pz","qw","qx","qy","qz",
      "vx","vy","vz","wx","wy","wz","ax","ay","az","alphax","alphay","alphaz"};
    for (const auto &name:names)
      if (!fields.count(name)) throw std::runtime_error("CSV 缺少列："+name);
    std::int64_t previous=-1;
    while (std::getline(file,line))
    {
      if (line.find_first_not_of(" \t\r")==std::string::npos) continue;
      const auto row=Split(line);
      if (row.size()!=header.size()) throw std::runtime_error("CSV 行列数不一致");
      std::array<double,20> values{};
      for (std::size_t i=0;i<names.size();++i)
      {
        const auto &text=row[fields.at(names[i])]; std::size_t used=0;
        values[i]=std::stod(text,&used);
        if (used!=text.size() || !std::isfinite(values[i])) throw std::runtime_error("CSV 存在非法数值");
      }
      const auto ns=Nanoseconds(values[0]);
      if (ns<0 || ns<=previous || std::abs(Seconds(ns)-values[0])>1e-10)
        throw std::runtime_error("CSV 时间须非负、严格递增且可按纳秒对齐");
      previous=ns; CJKinematicsState state{};
      std::copy_n(values.begin()+1,3,state.p); std::copy_n(values.begin()+4,4,state.q);
      std::copy_n(values.begin()+8,3,state.v); std::copy_n(values.begin()+11,3,state.w);
      std::copy_n(values.begin()+14,3,state.a); std::copy_n(values.begin()+17,3,state.alpha);
      double qnorm=0; for (const double q:state.q) qnorm+=q*q;
      if (std::abs(qnorm-1)>1e-6) throw std::runtime_error("CSV 四元数必须归一化");
      samples.emplace(ns,state);
    }
    if (samples.size()<2 || samples.begin()->first!=0)
      throw std::runtime_error("CSV 至少需要两点并从 0 秒开始");
  }
  CJKinematicsState At(std::int64_t ns) const
  {
    const auto found=samples.find(ns);
    if (found==samples.end()) throw std::runtime_error("CSV 缺少物理步端点，禁止外推或重复末帧："+std::to_string(ns));
    return found->second;
  }
 private: std::map<std::int64_t,CJKinematicsState> samples;
};

void SocketReadExact(int socket,void *buffer,std::size_t bytes)
{
  auto *cursor=static_cast<char *>(buffer); std::size_t received=0;
  while (received<bytes)
  {
    const auto count=::recv(socket,cursor+received,bytes-received,0);
    if(count>0) {received+=static_cast<std::size_t>(count);continue;}
    if(count<0 && errno==EINTR) continue;
    if(count==0) throw std::runtime_error("CJ worker EOF：响应不足 "+std::to_string(bytes)+" 字节");
    throw std::runtime_error("CJ worker 接收失败/超时："+std::string(std::strerror(errno)));
  }
}
void SocketWriteExact(int socket,const void *buffer,std::size_t bytes)
{
  const auto *cursor=static_cast<const char *>(buffer); std::size_t sent=0;
  while(sent<bytes)
  {
    const auto count=::send(socket,cursor+sent,bytes-sent,MSG_NOSIGNAL);
    if(count>0) {sent+=static_cast<std::size_t>(count);continue;}
    if(count<0 && errno==EINTR) continue;
    throw std::runtime_error("CJ worker 发送失败/超时："+std::string(std::strerror(errno)));
  }
}
void ValidateSocketFrame(const CJKinematicsFrame &frame,std::uint64_t sequence,
                         std::int64_t start,std::int64_t end)
{
  if(frame.abi_version!=CJ_KINEMATIC_ABI_VERSION || frame.struct_size!=sizeof(frame))
    throw std::runtime_error("CJ worker 响应 ABI/struct_size 不符");
  if(frame.seq!=sequence || frame.start_ns!=start || frame.end_ns!=end || start<0 || end<=start)
    throw std::runtime_error("CJ worker 响应 seq/起止时间不符，拒绝重放或外推");
}
class SocketSource
{
 public:
  SocketSource()=default;
  SocketSource(const SocketSource &)=delete;
  SocketSource &operator=(const SocketSource &)=delete;
  ~SocketSource() {if(socket>=0)::close(socket);}
  int Descriptor() const {return socket;}
  void SetRecorder(cj::diagnostics::Recorder *value) {profile=value;}
  void Connect(const std::string &path)
  {
    static_assert(sizeof(CJKinematicsState)==152 && sizeof(CJKinematicsFrame)==336,
                  "本机 CJ worker 约定需要 152/336 字节原生 ABI");
    static_assert(offsetof(CJKinematicsFrame,start)==32 && offsetof(CJKinematicsFrame,end)==184,
                  "CJ worker 原生 ABI 字段偏移不符");
    const std::uint16_t byteOrder=1;
    if(*reinterpret_cast<const unsigned char *>(&byteOrder)!=1)
      throw std::runtime_error("CJ worker 原生协议仅支持 little-endian Linux");
    if(socket>=0) throw std::runtime_error("CJ worker socket 禁止重连");
    sockaddr_un address{}; address.sun_family=AF_UNIX;
    if(path.empty() || path.size()>=sizeof(address.sun_path))
      throw std::runtime_error("CJ worker socket 路径为空或超过 Unix socket 长度限制");
    std::memcpy(address.sun_path,path.c_str(),path.size()+1);
    socket=::socket(AF_UNIX,SOCK_STREAM|SOCK_CLOEXEC,0);
    if(socket<0) throw std::runtime_error("无法创建 CJ worker socket");
    const timeval timeout{5,0};
    if(::setsockopt(socket,SOL_SOCKET,SO_RCVTIMEO,&timeout,sizeof(timeout))!=0 ||
       ::setsockopt(socket,SOL_SOCKET,SO_SNDTIMEO,&timeout,sizeof(timeout))!=0)
      throw std::runtime_error("无法设置 CJ worker 5 秒收发超时");
    if(::connect(socket,reinterpret_cast<sockaddr *>(&address),sizeof(address))!=0)
      throw std::runtime_error("无法连接 CJ worker："+std::string(std::strerror(errno)));
  }
  CJKinematicsFrame Request(std::uint64_t sequence,std::int64_t start,std::int64_t end)
  {
    using cj::diagnostics::Scope;using cj::diagnostics::Span;
    Scope total(profile,Span::RpcTotal);
    if(socket<0) throw std::runtime_error("CJ worker 尚未连接");
    const std::int64_t request[2]={start,end};
    {Scope span(profile,Span::RpcSend);SocketWriteExact(socket,request,sizeof(request));}
    CJKinematicsFrame frame{};
    {Scope span(profile,Span::RpcReceive);SocketReadExact(socket,&frame,sizeof(frame));}
    {Scope span(profile,Span::RpcValidate);ValidateSocketFrame(frame,sequence,start,end);}
    return frame;
  }
  void BeginEnvironment(const CJEnvironmentRequestV1 &request)
  {
    static_assert(sizeof(CJEnvironmentRequestV1)==256 && offsetof(CJEnvironmentRequestV1,base_position_enu)==48,
                  "env_v1 请求布局必须与 Python <4IQ3q26d 一致");
    if(socket<0||pending||broken)throw std::runtime_error("CJ环境socket未连接、仍有请求或已经失效");
    try {
      cj::diagnostics::Scope span(profile,cj::diagnostics::Span::RpcSend);
      SocketWriteExact(socket,&request,sizeof(request));pendingRequest=request;pending=true;
    }catch(...){broken=true;throw;}
  }
  CJKinematicsFrame FinishEnvironment()
  {
    if(!pending||broken)throw std::runtime_error("CJ环境socket没有可接收的请求");
    try {
      CJKinematicsFrame frame{};
      {cj::diagnostics::Scope span(profile,cj::diagnostics::Span::RpcReceive);SocketReadExact(socket,&frame,sizeof(frame));}
      {cj::diagnostics::Scope span(profile,cj::diagnostics::Span::RpcValidate);
        ValidateSocketFrame(frame,pendingRequest.seq,pendingRequest.start_ns,pendingRequest.end_ns);}
      pending=false;return frame;
    }catch(...){pending=false;broken=true;throw;}
  }
  CJKinematicsFrame RequestEnvironment(const CJEnvironmentRequestV1 &request)
  {
    cj::diagnostics::Scope total(profile,cj::diagnostics::Span::RpcTotal);
    BeginEnvironment(request);return FinishEnvironment();
  }
 private:
  int socket{-1};cj::diagnostics::Recorder *profile{nullptr};
  bool pending{false},broken{false};CJEnvironmentRequestV1 pendingRequest{};
};

struct LinkSample
{
  Pose3d pose{Vector3d(kNaN,kNaN,kNaN),Quaterniond(kNaN,kNaN,kNaN,kNaN)};
  Vector3d linear{kNaN,kNaN,kNaN},angular{kNaN,kNaN,kNaN};
  bool available{false};
};
LinkSample Sample(Entity entity,const gz::sim::EntityComponentManager &ecm)
{
  if (entity==gz::sim::kNullEntity) return {};
  const gz::sim::Link link(entity); const auto v=link.WorldLinearVelocity(ecm),w=link.WorldAngularVelocity(ecm);
  return {link.WorldPose(ecm).value_or(gz::sim::worldPose(entity,ecm)),
    v.value_or(Vector3d(kNaN,kNaN,kNaN)),w.value_or(Vector3d(kNaN,kNaN,kNaN)),v.has_value()&&w.has_value()};
}
CJEnvironmentRequestV1 EnvironmentRequest(const CJWorldEnvironmentSnapshot &s,const LinkSample &root,
    std::uint64_t sequence,std::int64_t start,std::int64_t end)
{
  if(s.version!=CJ_ENVIRONMENT_VERSION || s.struct_size!=sizeof(s) || s.environment_time_ns!=start)
    throw std::runtime_error("CJ world环境未按当前物理步刷新，禁止回退legacy请求");
  if(!root.available || !root.pose.IsFinite() || !root.linear.IsFinite() || !root.angular.IsFinite())
    throw std::runtime_error("CJ环境请求缺少实际base位姿/速度");
  CJEnvironmentRequestV1 request{};request.magic=CJ_ENVIRONMENT_MAGIC;request.version=CJ_ENVIRONMENT_VERSION;
  request.struct_size=sizeof(request);request.flags=CJ_ENVIRONMENT_BASE_VELOCITY_VALID;
  request.seq=sequence;request.start_ns=start;request.end_ns=end;request.environment_time_ns=s.environment_time_ns;
  Store(request.base_position_enu,root.pose.Pos());Store(request.base_linear_velocity_enu,root.linear);
  Store(request.base_angular_velocity_enu,root.angular);
  request.base_quaternion_wxyz[0]=root.pose.Rot().W();request.base_quaternion_wxyz[1]=root.pose.Rot().X();
  request.base_quaternion_wxyz[2]=root.pose.Rot().Y();request.base_quaternion_wxyz[3]=root.pose.Rot().Z();
  std::copy_n(s.gravity_enu,3,request.gravity_enu);std::copy_n(s.wind_enu,3,request.wind_enu);
  request.temperature_sea_level_K=s.temperature_sea_level_K;request.pressure_sea_level_Pa=s.pressure_sea_level_Pa;
  request.temperature_gradient_K_per_m=s.temperature_gradient_K_per_m;
  request.latitude_deg=s.latitude_deg;request.longitude_deg=s.longitude_deg;
  request.elevation_m=s.elevation_m;request.heading_deg=s.heading_deg;return request;
}
double Joint(Entity entity,const gz::sim::EntityComponentManager &ecm,bool velocity)
{
  if (entity==gz::sim::kNullEntity) return kNaN;
  if (velocity)
  { const auto *c=ecm.Component<gz::sim::components::JointVelocity>(entity); return c&&!c->Data().empty()?c->Data()[0]:kNaN; }
  const auto *c=ecm.Component<gz::sim::components::JointPosition>(entity); return c&&!c->Data().empty()?c->Data()[0]:kNaN;
}
void PoseHeader(std::ostream &out,const std::string &prefix)
{ for (const auto *f:{"px","py","pz","qw","qx","qy","qz"}) out<<','<<prefix<<'_'<<f; }
void VecHeader(std::ostream &out,const std::string &prefix)
{ for (const auto *f:{"x","y","z"}) out<<','<<prefix<<'_'<<f; }
void WriteVec(std::ostream &out,const Vector3d &v) { out<<','<<v.X()<<','<<v.Y()<<','<<v.Z(); }
void WritePose(std::ostream &out,const Pose3d &p)
{ WriteVec(out,p.Pos()); out<<','<<p.Rot().W()<<','<<p.Rot().X()<<','<<p.Rot().Y()<<','<<p.Rot().Z(); }
void WriteLink(std::ostream &out,const LinkSample &s)
{ WritePose(out,s.pose); WriteVec(out,s.linear); WriteVec(out,s.angular); }
void WriteState(std::ostream &out,const CJKinematicsState &s)
{ WritePose(out,Pose(s)); WriteVec(out,Vec(s.v)); WriteVec(out,Vec(s.w)); }
void JsonNumber(std::ostream &out,double value)
{ if (std::isfinite(value)) out<<value; else out<<"null"; }
void JsonVector(std::ostream &out,const Vector3d &v)
{ out<<'['; JsonNumber(out,v.X()); out<<','; JsonNumber(out,v.Y()); out<<','; JsonNumber(out,v.Z()); out<<']'; }
void JsonPose(std::ostream &out,const Pose3d &p)
{
  out<<"{\"position\":"; JsonVector(out,p.Pos()); out<<",\"quaternion_wxyz\":[";
  const auto q=p.Rot(); const double values[]={q.W(),q.X(),q.Y(),q.Z()};
  for (int i=0;i<4;++i) {if(i)out<<','; JsonNumber(out,values[i]);} out<<"]}";
}
Entity FindWorld(Entity entity,const gz::sim::EntityComponentManager &ecm)
{
  const auto ancestor=gz::sim::worldEntity(entity,ecm);
  if (ancestor!=gz::sim::kNullEntity && ecm.Component<gz::sim::components::World>(ancestor))
    return ancestor;
  // model 插件 Configure 时父链可能尚未连齐；只接受本 ECM 唯一的 world。
  const auto worlds=ecm.EntitiesByComponents(gz::sim::components::World());
  if (worlds.size()!=1)
    throw std::runtime_error("CJ 驱动父链未就绪且当前 ECM 无唯一 world，拒绝猜测世界");
  return worlds.front();
}

// 同一world只有一个协调器；暂停回调不采样、不发送、不改变序号。
class Coordinator final:public gz::sim::System,public gz::sim::ISystemConfigure,
  public gz::sim::ISystemConfigurePriority,public gz::sim::ISystemPreUpdate
{
 public:
  gz::sim::System::PriorityType ConfigurePriority() override{return -150;}
  ~Coordinator() override{if(batch)batch->Detach(this);batch.reset();ParallelRegistry::Prune();}
  void Configure(const Entity &entity,const std::shared_ptr<const sdf::Element> &sdf,
      gz::sim::EntityComponentManager &ecm,gz::sim::EventManager &) override
  {
    if(!ecm.Component<gz::sim::components::World>(entity))throw std::runtime_error("CJ Coordinator必须挂在world上");
    const auto *name=ecm.Component<gz::sim::components::Name>(entity);
    if(!name)throw std::runtime_error("CJ Coordinator缺少world名称");
    worldName=name->Data();
    const auto count=Option<unsigned int>(sdf,"expected_models",0);
    const auto step=Nanoseconds(Option<double>(sdf,"step_size",.001));
    targetRtf=Option<double>(sdf,"real_time_factor",0.0);
    if(!std::isfinite(targetRtf)||targetRtf<0.0)
      throw std::runtime_error("CJ Coordinator real_time_factor 必须为非负有限数");
    const double catchupS=Option<double>(sdf,"max_catchup_s",0.05);
    if(!std::isfinite(catchupS)||catchupS<0.0)
      throw std::runtime_error("CJ Coordinator max_catchup_s 必须为非负有限数");
    maxCatchupNs=std::chrono::nanoseconds(static_cast<std::int64_t>(std::llround(catchupS*1e9)));
    batch=ParallelRegistry::Acquire(&ecm,entity,worldName);batch->Attach(this,count,step);
    if(cj::diagnostics::Requested())profile=std::make_unique<cj::diagnostics::Recorder>("coordinator",worldName);
  }
  void PreUpdate(const gz::sim::UpdateInfo &info,gz::sim::EntityComponentManager &) override
  {
    if(info.paused){paceActive=false;return;}
    if(!batch)throw std::runtime_error("CJ Coordinator尚未配置");
    const auto dtNs=std::chrono::duration_cast<std::chrono::nanoseconds>(info.dt).count();
    const auto simEndNs=std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime).count();
    PaceRealTime(dtNs,simEndNs);
    CJWorldEnvironmentSnapshot environment{};
    if(cj_world_environment_copy(worldName.c_str(),&environment)!=0)
      batch->Poison("CJ Coordinator没有当前world环境快照");
    batch->Step(this,dtNs,simEndNs,environment,false,profile.get());
  }
 private:
  void PaceRealTime(std::int64_t dtNs,std::int64_t simEndNs)
  {
    if(targetRtf<=0.0) return;
    auto now=std::chrono::steady_clock::now();
    if(!paceActive || simEndNs<=lastPaceSimEndNs || dtNs<=0)
    {
      paceTarget=now;
      lastPaceSimEndNs=simEndNs;
      paceActive=true;
      return;
    }
    const std::int64_t simAdvanceNs=simEndNs-lastPaceSimEndNs;
    lastPaceSimEndNs=simEndNs;
    const std::int64_t wallStepNs=(std::abs(targetRtf-1.0)<=1e-12)
        ? simAdvanceNs
        : static_cast<std::int64_t>(std::llround(static_cast<double>(simAdvanceNs)/targetRtf));
    paceTarget+=std::chrono::nanoseconds(wallStepNs);
    if(paceTarget>now)
    {
      if(paceTarget-now>std::chrono::microseconds(100))
        std::this_thread::sleep_until(paceTarget-std::chrono::microseconds(80));
      while(std::chrono::steady_clock::now()<paceTarget) {}
    }
    else if(now-paceTarget>maxCatchupNs)
    {
      paceTarget=now-maxCatchupNs;
    }
  }
  std::string worldName;std::shared_ptr<ParallelBatch>batch;
  std::unique_ptr<cj::diagnostics::Recorder>profile;
  double targetRtf{0.0};
  std::chrono::nanoseconds maxCatchupNs{50000000};
  std::chrono::steady_clock::time_point paceTarget{};
  std::int64_t lastPaceSimEndNs{0};
  bool paceActive{false};
};

class Driver final:public gz::sim::System,public gz::sim::ISystemConfigure,
  public gz::sim::ISystemConfigurePriority,public gz::sim::ISystemPreUpdate,
  public gz::sim::ISystemPostUpdate
{
 public:
  gz::sim::System::PriorityType ConfigurePriority() override { return -100; }
  ~Driver() override
  {
    StopIo();
    if(parallelRegistered)ParallelRegistry::Remove(batch,this);
    batch.reset();ParallelRegistry::Prune();
    if(registered)cj_kinematic_unregister(worldName.c_str(),modelName.c_str());
  }
  void CheckBridge(std::uint64_t next)const
  {
    CJKinematicsStatus status{};
    if(!next||next!=frameSequence+1||cj_kinematic_status(worldName.c_str(),modelName.c_str(),&status)!=0||
       status.error_code||status.has_pending||status.submitted_seq!=next-1||
       status.taken_seq!=next-1||status.observed_seq!=next-1)
      throw std::runtime_error("并行Driver共享桥序号/消费/观测状态不一致，禁止发布批次");
  }
  void Configure(const Entity &entity,const std::shared_ptr<const sdf::Element> &sdf,
      gz::sim::EntityComponentManager &ecm,gz::sim::EventManager &) override
  {
    model=gz::sim::Model(entity);
    if (!model.Valid(ecm)) throw std::runtime_error("CJ 驱动必须挂在 model 上");
    modelName=model.Name(ecm);
    const auto world=FindWorld(entity,ecm);
    const auto *name=ecm.Component<gz::sim::components::Name>(world);
    if (!name) throw std::runtime_error("CJ 驱动无法定位 world");
    worldName=name->Data();
    if(cj::diagnostics::Requested())
      profile=std::make_unique<cj::diagnostics::Recorder>("driver",worldName+"::"+modelName);
    live.SetRecorder(profile.get());
    const auto rootName=Option<std::string>(sdf,"base_link","base_link");
    base=model.LinkByName(ecm,rootName);
    mount=model.LinkByName(ecm,Option<std::string>(sdf,"mount_link","mount_link"));
    camera=model.LinkByName(ecm,Option<std::string>(sdf,"camera_link","camera_link"));
    const auto yawName=Option<std::string>(sdf,"yaw_joint","yaw_joint");
    const auto pitchName=Option<std::string>(sdf,"pitch_joint","pitch_joint");
    yaw=yawName.empty()?gz::sim::kNullEntity:model.JointByName(ecm,yawName);
    pitch=pitchName.empty()?gz::sim::kNullEntity:model.JointByName(ecm,pitchName);
    sensorName=Option<std::string>(sdf,"camera_sensor_name","camera");
    if (base==gz::sim::kNullEntity || mount==gz::sim::kNullEntity || camera==gz::sim::kNullEntity)
      throw std::runtime_error("CJ 驱动缺少配置的 root/mount/camera link");
    for (const auto link:{base,mount,camera}) gz::sim::Link(link).EnableVelocityChecks(ecm);
    for (const auto joint:{yaw,pitch}) if (joint!=gz::sim::kNullEntity)
    {
      if (!ecm.Component<gz::sim::components::JointPosition>(joint))
        ecm.CreateComponent(joint,gz::sim::components::JointPosition());
      if (!ecm.Component<gz::sim::components::JointVelocity>(joint))
        ecm.CreateComponent(joint,gz::sim::components::JointVelocity());
    }
    stepNs=Nanoseconds(Option<double>(sdf,"step_size",.001));
    if (stepNs<=0) throw std::runtime_error("step_size 必须为正");
    sourcePath=Option<std::string>(sdf,"source_csv","");
    socketPath=Option<std::string>(sdf,"source_socket","");
    sourceProtocol=Option<std::string>(sdf,"source_protocol","legacy");
    parallelRequests=Option<bool>(sdf,"parallel_requests",false);
    if(parallelRequests&&(sourceProtocol!="env_v1"||socketPath.empty()))
      throw std::runtime_error("parallel_requests只支持env_v1 socket源");
    if(sourceProtocol!="legacy" && sourceProtocol!="env_v1")throw std::runtime_error("未知CJ请求协议");
    if(sourceProtocol=="env_v1" && socketPath.empty())throw std::runtime_error("env_v1 必须配置source_socket");
    if(!sourcePath.empty() && !socketPath.empty())
      throw std::runtime_error("source_csv 与 source_socket 不可同时指定");
    if (!sourcePath.empty()) csv.Load(sourcePath);
    if (!socketPath.empty()&&!parallelRequests) live.Connect(socketPath);
    positionOffset=Option<Vector3d>(sdf,"position_offset",Vector3d::Zero);
    if (!positionOffset.IsFinite()) throw std::runtime_error("position_offset 必须为有限 ENU 位移");
    disturbances=Option<bool>(sdf,"disturbance",true);
    forceX=Option<double>(sdf,"force_x",3); forceY=Option<double>(sdf,"force_y",-2);
    torqueZ=Option<double>(sdf,"torque_z",.2);
    if(parallelRequests)
    {
      CJKinematicsStatus existing{};
      if(cj_kinematic_status(worldName.c_str(),modelName.c_str(),&existing)==CJ_KINEMATIC_OK)
        throw std::runtime_error("并行Driver的world/model桥key已存在，拒绝重复接管");
      batch=ParallelRegistry::Acquire(&ecm,world,worldName);
      ParallelClient client;client.owner=this;client.model=modelName;client.socket=socketPath;client.step=stepNs;
      client.sample=[this,&ecm](const CJWorldEnvironmentSnapshot &environment,std::uint64_t seq,std::int64_t start,std::int64_t end){
        CheckBridge(seq);if(profile)profile->Context(seq,end);
        {cj::diagnostics::Scope span(profile.get(),cj::diagnostics::Span::PreSample);
          preRoot=Sample(base,ecm);preMount=Sample(mount,ecm);preCamera=Sample(camera,ecm);}
        return EnvironmentRequest(environment,preRoot,seq,start,end);
      };
      client.begin=[this](const CJEnvironmentRequestV1 &request){live.BeginEnvironment(request);};
      client.finish=[this](){return live.FinishEnvironment();};
      client.validate=[this](const CJKinematicsFrame &candidate){
        CheckBridge(candidate.seq);
        ValidateParallelState(Translate(candidate.start,positionOffset));
        ValidateParallelState(Translate(candidate.end,positionOffset));
      };
      client.descriptor=[this](){return live.Descriptor();};
      ParallelRegistry::Add(batch,std::move(client));parallelRegistered=true;
    }
    const auto log=Option<std::string>(sdf,"log","");
    if (log.empty()) throw std::runtime_error("CJ 驱动必须指定 log");
    observerPath=Option<std::string>(sdf,"observer",(std::filesystem::path(log).parent_path()/"observer.json").string());
    const auto schemaPath=Option<std::string>(sdf,"schema",(std::filesystem::path(log).parent_path()/"schema.json").string());
    csvBuffer.resize(262144);
    stream.rdbuf()->pubsetbuf(csvBuffer.data(),static_cast<std::streamsize>(csvBuffer.size()));
    stream.open(log,std::ios::trunc); if (!stream) throw std::runtime_error("无法写入状态 CSV："+log);
    stream<<std::setprecision(17); Header();
    std::ofstream schema(schemaPath); if (!schema) throw std::runtime_error("无法写入 schema");
    schema<<"{\"schema_version\":1,\"frame\":\"ENU/FLU\",\"quaternion\":\"wxyz\","
      "\"linear_velocity\":\"world ENU, root原点\",\"angular_velocity\":\"world ENU\","
      "\"pre_time\":\"simTime-dt, controller之前\",\"post_time\":\"simTime\","
      "\"native\":\"共享桥读取物理后端，非命令回显\",\"paused\":\"observer.json持续采样，states.csv仅物理步\"}\n";
    if (cj_kinematic_register(worldName.c_str(),modelName.c_str(),rootName.c_str())!=0)
      throw std::runtime_error("共享桥模型注册失败");
    registered=true;
    if(parallelRequests)live.Connect(socketPath);
    StartIo();
    ready=true;
  }
  void PreUpdate(const gz::sim::UpdateInfo &info,gz::sim::EntityComponentManager &ecm) override
  {
    if (!ready || info.paused) return;
    using cj::diagnostics::Scope;using cj::diagnostics::Span;
    Scope total(profile.get(),Span::PreTotal);
    const auto dt=std::chrono::duration_cast<std::chrono::nanoseconds>(info.dt).count();
    if (dt!=stepNs) throw std::runtime_error("CJ 驱动物理步长与 step_size 不符");
    const auto end=std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime).count();
    if (end<dt) throw std::runtime_error("CJ 驱动时间小于一个物理步");
    const auto sequence=frameSequence+1;
    if(profile)profile->Context(sequence,end);
    if(!parallelRequests){Scope span(profile.get(),Span::PreSample);
      preRoot=Sample(base,ecm);preMount=Sample(mount,ecm);preCamera=Sample(camera,ecm);}
    if(parallelRequests)
    {
      frame=batch->Consume(this,modelName,sequence,end-dt,end);
      frame.start=Translate(frame.start,positionOffset);frame.end=Translate(frame.end,positionOffset);
    }
    else if(!socketPath.empty())
    {
      if(sourceProtocol=="env_v1")
      {
        CJWorldEnvironmentSnapshot environment{};
        if(cj_world_environment_copy(worldName.c_str(),&environment)!=0)
          throw std::runtime_error("CJ没有当前world环境采集快照");
        frame=live.RequestEnvironment(EnvironmentRequest(environment,preRoot,sequence,end-dt,end));
      }
      else frame=live.Request(sequence,end-dt,end);
      frame.start=Translate(frame.start,positionOffset); frame.end=Translate(frame.end,positionOffset);
    }
    else
    {
      frame={}; frame.abi_version=CJ_KINEMATIC_ABI_VERSION; frame.struct_size=sizeof(frame);
      frame.seq=sequence; frame.start_ns=end-dt; frame.end_ns=end;
      frame.start=At(frame.start_ns); frame.end=At(frame.end_ns);
    }
    frameSequence=sequence;
    Scope submit(profile.get(),Span::PreSubmit);
    if (cj_kinematic_submit(worldName.c_str(),modelName.c_str(),&frame)!=0)
      throw std::runtime_error("CJ 共享桥拒绝端点帧");
    force=Vector3d::Zero; torque=Vector3d::Zero; disturbance=0;
    const double t=Seconds(frame.start_ns);
    if (disturbances && t>=4 && t<5)
    {
      if(t<4+1.0/3) { force.X(forceX); disturbance=1; }
      else if(t<4+2.0/3) { force.Y(forceY); disturbance=2; }
      else { torque.Z(torqueZ); disturbance=3; }
      gz::sim::Link(base).AddWorldWrench(ecm,force,torque);
    }
  }
  void PostUpdate(const gz::sim::UpdateInfo &info,const gz::sim::EntityComponentManager &ecm) override
  {
    if (!ready) return;
    using cj::diagnostics::Scope;using cj::diagnostics::Span;
    const bool physical=!info.paused&&info.dt>info.dt.zero();
    Scope total(profile.get(),Span::PostTotal,physical);
    Scope sample(profile.get(),Span::PostSample,physical);
    const auto root=Sample(base,ecm), installation=Sample(mount,ecm), optical=Sample(camera,ecm);
    const auto sensor=gz::sim::Link(camera).SensorByName(ecm,sensorName);
    const bool sensorPresent=sensor!=gz::sim::kNullEntity && ecm.Component<gz::sim::components::Camera>(sensor);
    const auto sensorPose=sensorPresent?gz::sim::worldPose(sensor,ecm):LinkSample{}.pose;
    CJKinematicsObservation native{};
    const bool nativeValid=cj_kinematic_copy_observed(worldName.c_str(),modelName.c_str(),&native)==0;
    sample.Stop();
    RethrowIoError();
    WriteObserver(info,root,installation,optical,sensorPresent,sensorPose,ecm,native,nativeValid);
    if (info.paused || info.dt<=info.dt.zero()) return;
    Scope csvSpan(profile.get(),Span::CsvWrite);
    CsvRecord record{};
    record.frame=frame; record.stepNs=stepNs; record.disturbance=disturbance;
    record.modelPose=gz::sim::worldPose(model.Entity(),ecm);
    record.root=root; record.installation=installation; record.optical=optical;
    record.sensorPresent=sensorPresent; record.sensorPose=sensorPose;
    record.joints[0]=Joint(yaw,ecm,false); record.joints[1]=Joint(yaw,ecm,true);
    record.joints[2]=Joint(pitch,ecm,false); record.joints[3]=Joint(pitch,ecm,true);
    record.force=force; record.torque=torque;
    record.preRoot=preRoot; record.preMount=preMount; record.preCamera=preCamera;
    record.native=native; record.nativeValid=nativeValid;
    EnqueueCsv(record);
    csvSpan.Stop();total.Stop();
    if(profile)profile->Flush();
  }
 private:
  struct CsvRecord
  {
    CJKinematicsFrame frame{};
    std::int64_t stepNs{0};
    int disturbance{0};
    Pose3d modelPose;
    LinkSample root,installation,optical,preRoot,preMount,preCamera;
    bool sensorPresent{false};
    Pose3d sensorPose;
    double joints[4]{};
    Vector3d force{0,0,0},torque{0,0,0};
    CJKinematicsObservation native{};
    bool nativeValid{false};
  };
  struct ObserverRecord
  {
    std::uint64_t seq{0},frameSeq{0};
    double wallMono{0},simTime{0};
    bool paused{false};
    LinkSample root,installation,optical;
    bool sensorPresent{false};
    Pose3d sensorPose;
    double joints[4]{};
    CJKinematicsObservation native{};
    bool nativeValid{false};
  };
  void FormatCsvRecord(std::ostream &out,const CsvRecord &r)
  {
    out<<Seconds(r.frame.end_ns)<<','<<Seconds(r.stepNs)<<','<<Seconds(r.frame.start_ns)<<','<<r.disturbance;
    WriteState(out,r.frame.end); WriteState(out,r.frame.start);
    WritePose(out,r.modelPose);
    WriteLink(out,r.root); WriteLink(out,r.installation); WriteLink(out,r.optical);
    out<<','<<r.sensorPresent; WritePose(out,r.sensorPose);
    WriteVec(out,r.sensorPresent?r.sensorPose.Rot().RotateVector(Vector3d::UnitX):Vector3d(kNaN,kNaN,kNaN));
    WriteVec(out,r.root.linear+r.root.angular.Cross(r.installation.pose.Pos()-r.root.pose.Pos()));
    WriteVec(out,Vec(r.frame.end.v)+Vec(r.frame.end.w).Cross(r.installation.pose.Pos()-Vec(r.frame.end.p)));
    out<<','<<r.joints[0]<<','<<r.joints[1]<<','<<r.joints[2]<<','<<r.joints[3];
    WriteVec(out,r.force); WriteVec(out,r.torque);
    out<<','<<r.root.available<<','<<r.installation.available<<','<<r.optical.available
      <<','<<r.frame.seq<<','<<Seconds(r.frame.start_ns);
    WriteLink(out,r.preRoot); WriteLink(out,r.preMount); WriteLink(out,r.preCamera);
    const bool nativeFresh=r.nativeValid && r.native.seq==r.frame.seq &&
      r.native.start_ns==r.frame.start_ns && r.native.end_ns==r.frame.end_ns;
    out<<','<<r.nativeValid<<','<<nativeFresh<<','<<(r.nativeValid?r.native.seq:0)<<','
      <<(r.nativeValid?Seconds(r.native.end_ns):kNaN);
    if (r.nativeValid) WriteState(out,r.native.end);
    else for(int i=0;i<13;++i) out<<','<<kNaN;
    if (r.nativeValid) WriteState(out,r.native.start);
    else for(int i=0;i<13;++i) out<<','<<kNaN;
    if (r.nativeValid)
    { WriteState(out,r.native.integrated); WriteVec(out,Vec(r.native.integrated.a)); WriteVec(out,Vec(r.native.integrated.alpha)); }
    else for(int i=0;i<19;++i) out<<','<<kNaN;
    out<<','<<(r.nativeValid?r.native.native_step:0)<<','<<(r.nativeValid?r.native.actuator_type:-1)
      <<','<<(r.nativeValid?r.native.is_kinematic:-1)<<','<<r.preRoot.available<<','<<r.preMount.available<<','<<r.preCamera.available;
    out<<'\n';
  }
  void WriteObserverRecord(const ObserverRecord &r)
  {
    const auto temporary=observerPath+".new"; std::ofstream out(temporary,std::ios::trunc);
    if (!out) throw std::runtime_error("无法写入暂停观测文件");
    out<<std::setprecision(17)<<"{\"seq\":"<<r.seq<<",\"wall_mono\":"<<r.wallMono
      <<",\"sim_time\":"<<r.simTime<<",\"paused\":"<<(r.paused?"true":"false");
    const LinkSample samples[]={r.root,r.installation,r.optical}; const char *names[]={"root","mount","camera"};
    for(int i=0;i<3;++i)
    { out<<",\""<<names[i]<<"\":{\"pose\":"; JsonPose(out,samples[i].pose);
      out<<",\"linear\":"; JsonVector(out,samples[i].linear); out<<",\"angular\":";
      JsonVector(out,samples[i].angular); out<<",\"velocity_available\":"<<(samples[i].available?"true":"false")<<'}'; }
    out<<",\"sensor_present\":"<<(r.sensorPresent?"true":"false")<<",\"sensor_pose\":"; JsonPose(out,r.sensorPose);
    out<<",\"joint\":[";
    for(int i=0;i<4;++i) {if(i)out<<','; JsonNumber(out,r.joints[i]);}
    out<<"],\"frame_seq\":"<<r.frameSeq<<",\"native_valid\":"<<(r.nativeValid?"true":"false");
    if(r.nativeValid)
    { out<<",\"native_seq\":"<<r.native.seq<<",\"native_time\":"<<Seconds(r.native.end_ns)<<",\"native_pose\":";
      JsonPose(out,Pose(r.native.end)); out<<",\"native_linear\":"; JsonVector(out,Vec(r.native.end.v));
      out<<",\"native_angular\":"; JsonVector(out,Vec(r.native.end.w));
      out<<",\"native_step\":"<<r.native.native_step<<",\"native_is_kinematic\":"<<r.native.is_kinematic
        <<",\"native_actuator_type\":"<<r.native.actuator_type; }
    out<<"}\n"; out.close(); if(!out) throw std::runtime_error("暂停观测文件写入失败");
    std::filesystem::rename(temporary,observerPath);
  }
  void StartIo()
  {
    ioStopping=false;
    ioThread=std::thread([this](){
      std::deque<CsvRecord> localCsv;
      std::deque<ObserverRecord> localObs;
      while(true)
      {
        {
          std::unique_lock<std::mutex> lock(ioMutex);
          ioCv.wait(lock,[this]{return ioStopping || !csvQueue.empty() || !observerQueue.empty();});
          if(ioStopping && csvQueue.empty() && observerQueue.empty()) break;
          localCsv.swap(csvQueue);
          localObs.swap(observerQueue);
        }
        try
        {
          while(!localObs.empty())
          {
            // 多条积压时只保留最新墙钟快照即可代表当前最新观测，但仍顺序落盘最后一条。
            if(localObs.size()>1){localObs.erase(localObs.begin(),localObs.end()-1);}
            WriteObserverRecord(localObs.front());
            localObs.pop_front();
          }
          while(!localCsv.empty())
          {
            FormatCsvRecord(stream,localCsv.front());
            localCsv.pop_front();
            if(++rows%100==0) stream.flush();
          }
          if(!stream) throw std::runtime_error("状态 CSV 写入失败");
        }
        catch(...)
        {
          std::lock_guard<std::mutex> lock(ioMutex);
          if(!ioError) ioError=std::current_exception();
          localCsv.clear(); localObs.clear();
        }
      }
    });
  }
  void StopIo()
  {
    if(ioThread.joinable())
    {
      {std::lock_guard<std::mutex> lock(ioMutex); ioStopping=true;}
      ioCv.notify_all();
      ioThread.join();
    }
    if(stream.is_open()) {stream.flush(); stream.close();}
  }
  void RethrowIoError()
  {
    std::lock_guard<std::mutex> lock(ioMutex);
    if(ioError) std::rethrow_exception(ioError);
  }
  void EnqueueCsv(const CsvRecord &record)
  {
    {
      std::lock_guard<std::mutex> lock(ioMutex);
      if(ioError) std::rethrow_exception(ioError);
      csvQueue.push_back(record);
    }
    ioCv.notify_one();
  }
  void EnqueueObserver(const ObserverRecord &record)
  {
    {
      std::lock_guard<std::mutex> lock(ioMutex);
      if(ioError) std::rethrow_exception(ioError);
      observerQueue.push_back(record);
    }
    ioCv.notify_one();
  }
  CJKinematicsState At(std::int64_t ns) const
  { return Translate(sourcePath.empty()?Synthetic(Seconds(ns)):csv.At(ns),positionOffset); }
  void Header()
  {
    stream<<"time,dt,command_time,disturbance_id";
    for(const auto *prefix:{"expected_root","command_root"})
    { PoseHeader(stream,prefix); VecHeader(stream,std::string(prefix)+"_vw"); VecHeader(stream,std::string(prefix)+"_ww"); }
    PoseHeader(stream,"actual_model");
    for(const auto *prefix:{"actual_root","actual_mount","actual_camera"})
    { PoseHeader(stream,prefix); VecHeader(stream,std::string(prefix)+"_vw"); VecHeader(stream,std::string(prefix)+"_ww"); }
    stream<<",camera_sensor_present"; PoseHeader(stream,"actual_camera_sensor");
    VecHeader(stream,"actual_camera_sensor_x_axis_w");
    VecHeader(stream,"rigid_mount_vw_from_actual_root"); VecHeader(stream,"rigid_mount_vw_from_expected_root");
    stream<<",yaw_position,yaw_velocity,pitch_position,pitch_velocity";
    VecHeader(stream,"disturbance_force_w"); VecHeader(stream,"disturbance_torque_w");
    stream<<",root_velocity_available,mount_velocity_available,camera_velocity_available,frame_seq,pre_time";
    for(const auto *prefix:{"pre_root","pre_mount","pre_camera"})
    { PoseHeader(stream,prefix); VecHeader(stream,std::string(prefix)+"_vw"); VecHeader(stream,std::string(prefix)+"_ww"); }
    stream<<",native_valid,native_fresh,native_seq,native_time"; PoseHeader(stream,"native_root");
    VecHeader(stream,"native_root_vw"); VecHeader(stream,"native_root_ww");
    PoseHeader(stream,"native_start_root"); VecHeader(stream,"native_start_root_vw"); VecHeader(stream,"native_start_root_ww");
    PoseHeader(stream,"native_integrated_root"); VecHeader(stream,"native_integrated_root_vw"); VecHeader(stream,"native_integrated_root_ww");
    VecHeader(stream,"native_integrated_root_aw"); VecHeader(stream,"native_integrated_root_alphaw");
    stream<<",native_step,native_actuator_type,native_is_kinematic,pre_root_velocity_available,pre_mount_velocity_available,pre_camera_velocity_available\n";
    stream.flush();
  }
  void WriteObserver(const gz::sim::UpdateInfo &info,const LinkSample &root,const LinkSample &installation,
      const LinkSample &optical,bool sensorPresent,const Pose3d &sensorPose,
      const gz::sim::EntityComponentManager &ecm,const CJKinematicsObservation &native,bool nativeValid)
  {
    const auto wall=std::chrono::steady_clock::now(); ++observerSequence;
    // 每次 PostUpdate 都采样；墙钟最多 50 Hz 落盘，暂停时仍产生新的序号。
    if (hasObserver && wall-lastObserver<std::chrono::milliseconds(20)) return;
    cj::diagnostics::Scope span(profile.get(),cj::diagnostics::Span::ObserverWrite,!info.paused);
    ObserverRecord record{};
    record.seq=observerSequence; record.frameSeq=frame.seq;
    record.wallMono=std::chrono::duration<double>(wall.time_since_epoch()).count();
    record.simTime=std::chrono::duration<double>(info.simTime).count();
    record.paused=info.paused;
    record.root=root; record.installation=installation; record.optical=optical;
    record.sensorPresent=sensorPresent; record.sensorPose=sensorPose;
    record.joints[0]=Joint(yaw,ecm,false); record.joints[1]=Joint(yaw,ecm,true);
    record.joints[2]=Joint(pitch,ecm,false); record.joints[3]=Joint(pitch,ecm,true);
    record.native=native; record.nativeValid=nativeValid;
    if (!hasObserver)
      WriteObserverRecord(record);
    else
      EnqueueObserver(record);
    lastObserver=wall; hasObserver=true;
  }
  gz::sim::Model model; Entity base{gz::sim::kNullEntity},mount{gz::sim::kNullEntity},camera{gz::sim::kNullEntity};
  Entity yaw{gz::sim::kNullEntity},pitch{gz::sim::kNullEntity};
  std::string worldName,modelName,sensorName,observerPath,sourcePath,socketPath,sourceProtocol;
  std::unique_ptr<cj::diagnostics::Recorder> profile;
  std::shared_ptr<ParallelBatch>batch;bool parallelRequests{false},parallelRegistered{false};
  CsvSource csv; SocketSource live; std::vector<char> csvBuffer; std::ofstream stream; CJKinematicsFrame frame{};
  std::mutex ioMutex; std::condition_variable ioCv;
  std::deque<CsvRecord> csvQueue; std::deque<ObserverRecord> observerQueue;
  std::exception_ptr ioError; std::thread ioThread; bool ioStopping{false};
  LinkSample preRoot,preMount,preCamera;
  std::int64_t stepNs{1000000}; std::uint64_t frameSequence{0},observerSequence{0},rows{0};
  Vector3d force{0,0,0},torque{0,0,0},positionOffset{0,0,0};
  double forceX{3},forceY{-2},torqueZ{.2}; int disturbance{0};
  std::chrono::steady_clock::time_point lastObserver;
  bool ready{false},registered{false},disturbances{true},hasObserver{false};
};
} // namespace cj_kinematic

#ifndef CJ_KINEMATIC_DRIVER_TEST
GZ_ADD_PLUGIN(cj_kinematic::Coordinator,gz::sim::System,cj_kinematic::Coordinator::ISystemConfigure,
  cj_kinematic::Coordinator::ISystemConfigurePriority,cj_kinematic::Coordinator::ISystemPreUpdate)
GZ_ADD_PLUGIN(cj_kinematic::Driver,gz::sim::System,cj_kinematic::Driver::ISystemConfigure,
  cj_kinematic::Driver::ISystemConfigurePriority,cj_kinematic::Driver::ISystemPreUpdate,
  cj_kinematic::Driver::ISystemPostUpdate)
#endif
