// 无 Gazebo 进程的轨迹导数、停止端点与 CSV 边界测试。
#define CJ_KINEMATIC_DRIVER_TEST
#include "../driver.cc"
#include <gz/sim/components/ParentEntity.hh>
#include <iostream>
#include <future>
#include <optional>
#include <thread>

namespace
{
void Check(bool pass,const std::string &message)
{ if (!pass) throw std::runtime_error(message); }
template <class F> void Reject(F function,const std::string &message)
{
  bool rejected=false;
  try { function(); } catch (const std::exception &) { rejected=true; }
  Check(rejected,message);
}
void WriteRow(std::ostream &out,double time)
{
  const auto state=cj_kinematic::Synthetic(time);
  out<<std::setprecision(17)<<time;
  for (const auto *array:{state.p,state.q,state.v,state.w,state.a,state.alpha})
  {
    const int count=array==state.q?4:3;
    for(int i=0;i<count;++i) out<<','<<array[i];
  }
  out<<'\n';
}
struct SocketPair
{
  int fd[2]{-1,-1};
  SocketPair() {Check(::socketpair(AF_UNIX,SOCK_STREAM,0,fd)==0,"无法创建测试 socketpair");}
  ~SocketPair() {for(const auto socket:fd)if(socket>=0)::close(socket);}
};
struct ProfileEnvironment
{
  std::map<std::string,std::optional<std::string>> saved;
  ProfileEnvironment(const std::filesystem::path &directory)
  {
    for(const auto *key:{"CJ_GZ_PROFILE","CJ_GZ_PROFILE_DIR","CJ_GZ_PROFILE_PERIOD_S"})
    {const auto *value=std::getenv(key);saved[key]=value?std::optional<std::string>(value):std::nullopt;}
    ::setenv("CJ_GZ_PROFILE","1",1);::setenv("CJ_GZ_PROFILE_DIR",directory.c_str(),1);
    ::setenv("CJ_GZ_PROFILE_PERIOD_S","1",1);
  }
  ~ProfileEnvironment()
  {for(const auto &[key,value]:saved){if(value)::setenv(key.c_str(),value->c_str(),1);else ::unsetenv(key.c_str());}}
};
}
int main()
{
  using namespace cj_kinematic;
  std::filesystem::path temporary;
  try
  {
    {
      CJWorldEnvironmentSnapshot environment{};
      environment.version=CJ_ENVIRONMENT_VERSION;environment.struct_size=sizeof(environment);
      environment.gravity_enu[2]=-9.7;environment.wind_enu[0]=3;environment.wind_enu[1]=4;
      environment.temperature_sea_level_K=295;environment.pressure_sea_level_Pa=98000;
      environment.temperature_gradient_K_per_m=-.005;environment.latitude_deg=32;
      environment.longitude_deg=119;environment.elevation_m=4;
      Check(cj_world_environment_publish("driver_environment_test",&environment)==0,"环境快照登记失败");
      CJWorldEnvironmentSnapshot copied{};
      Check(cj_world_environment_copy("driver_environment_test",&copied)==0,"环境快照未共享");
      LinkSample actual{Pose3d(1,2,5,.1,-.1,.2),{0,0,0},{0,0,0},true};
      const auto request=EnvironmentRequest(copied,actual,1,0,1000000);
      Check(sizeof(request)==256 && request.magic==CJ_ENVIRONMENT_MAGIC && request.flags==1,
            "env_v1 ABI或有效标志不正确");
      Check(request.base_position_enu[0]==1 && request.wind_enu[1]==4 && request.temperature_sea_level_K==295,
            "请求必须携带实际base与原始ENU环境，不能硬编码固定值");
      copied.environment_time_ns=1;
      Reject([&]{EnvironmentRequest(copied,actual,1,0,1000000);},"陈旧环境不得进入worker或回退legacy");
      actual.available=false;
      Reject([&]{EnvironmentRequest(environment,actual,1,0,1000000);},"缺少实际base速度必须拒绝");
      Check(cj_world_environment_remove("driver_environment_test")==0,"环境缓存清理失败");
    }
    {
      gz::sim::EntityComponentManager ecm;
      const auto model=ecm.CreateEntity();
      Reject([&]{FindWorld(model,ecm);},"没有world时必须拒绝");
      const auto first=ecm.CreateEntity();
      ecm.CreateComponent(first,gz::sim::components::World());
      ecm.CreateComponent(first,gz::sim::components::Name("独立世界"));
      Check(FindWorld(model,ecm)==first,"父链尚未建立时应采用唯一world marker");
      const auto second=ecm.CreateEntity();
      ecm.CreateComponent(second,gz::sim::components::World());
      ecm.CreateComponent(second,gz::sim::components::Name("另一世界"));
      Reject([&]{FindWorld(model,ecm);},"多world且无父链时必须拒绝误取");
      ecm.CreateComponent(model,gz::sim::components::ParentEntity(first));
      Check(FindWorld(model,ecm)==first,"父链明确时应优先采用实际所属world");
    }
    {
      CJKinematicsFrame frame{};
      frame.abi_version=CJ_KINEMATIC_ABI_VERSION; frame.struct_size=sizeof(frame);
      frame.seq=1; frame.start_ns=0; frame.end_ns=1000000;
      frame.start=Synthetic(0); frame.end=Synthetic(.001);
      SocketPair pair;
      auto writer=std::async(std::launch::async,[&]
      {
        const auto *bytes=reinterpret_cast<const char *>(&frame);
        // 强制分片跨越 header 和 state 字段边界，接收端必须读满原生 frame。
        for(std::size_t offset=0;offset<sizeof(frame);offset+=13)
        { SocketWriteExact(pair.fd[1],bytes+offset,std::min<std::size_t>(13,sizeof(frame)-offset));
          std::this_thread::sleep_for(std::chrono::milliseconds(1)); }
      });
      CJKinematicsFrame received{}; SocketReadExact(pair.fd[0],&received,sizeof(received)); writer.get();
      ValidateSocketFrame(received,1,0,1000000);
      Check(std::memcmp(&frame,&received,sizeof(frame))==0,"分片接收不能丢字节或改变状态");
      for(int field=0;field<5;++field)
      {
        auto bad=frame;
        if(field==0)++bad.abi_version;
        if(field==1)--bad.struct_size;
        if(field==2)++bad.seq;
        if(field==3)++bad.start_ns;
        if(field==4)++bad.end_ns;
        Reject([&]{ValidateSocketFrame(bad,1,0,1000000);},"socket 错误 ABI/size/seq/time 必须拒绝");
      }
      SocketPair truncated;
      SocketWriteExact(truncated.fd[1],&frame,19);
      ::shutdown(truncated.fd[1],SHUT_WR);
      Reject([&]{SocketReadExact(truncated.fd[0],&received,sizeof(received));},"部分响应后 EOF 必须拒绝");
      SocketPair request;
      const std::int64_t sent[2]={1000000,2000000}; std::int64_t got[2]{};
      SocketWriteExact(request.fd[0],sent,sizeof(sent)); SocketReadExact(request.fd[1],got,sizeof(got));
      Check(got[0]==sent[0] && got[1]==sent[1],"16字节请求时间不得截断或改变");
    }
    for(const double t:{0.,1.,2.,10.,10.001,30.})
    {
      const auto state=Synthetic(t);
      Check(Vec(state.v).Length()==0 && Vec(state.w).Length()==0 &&
            Vec(state.a).Length()==0 && Vec(state.alpha).Length()==0,"静止段导数必须严格为零");
    }
    Check((Pose(Synthetic(0)).Pos()-Vector3d(0,0,5)).Length()<1e-15,"初始位置不符");
    Check((Pose(Synthetic(10)).Pos()-Pose(Synthetic(20)).Pos()).Length()==0,"停止后不得漂移");
    const double h=1e-5;
    for(const double t:{0.,3.,6.,10.,15.})
    {
      const auto state=Synthetic(t),translated=Translate(state,{5,0,0});
      Check((Vec(translated.p)-Vec(state.p)-Vector3d(5,0,0)).Length()<1e-14,"多机位置平移不符");
      Check(Vec(translated.v)==Vec(state.v) && Vec(translated.w)==Vec(state.w) &&
        Vec(translated.a)==Vec(state.a) && Vec(translated.alpha)==Vec(state.alpha),"位置平移不得改变导数");
      Check(Pose(translated).Rot()==Pose(state).Rot(),"位置平移不得改变姿态");
    }
    for(double t=2.01;t<9.99;t+=.113)
    {
      const auto before=Synthetic(t-h),now=Synthetic(t),after=Synthetic(t+h);
      Check(((Vec(after.p)-Vec(before.p))/(2*h)-Vec(now.v)).Length()<1e-8,"位置导数与线速度不一致");
      Check(((Vec(after.v)-Vec(before.v))/(2*h)-Vec(now.a)).Length()<1e-8,"线速度导数与加速度不一致");
      auto delta=Pose(after).Rot()*Pose(before).Rot().Inverse();
      if(delta.W()<0) delta=Quaterniond(-delta.W(),-delta.X(),-delta.Y(),-delta.Z());
      const Vector3d derivative(delta.X()/h,delta.Y()/h,delta.Z()/h);
      Check((derivative-Vec(now.w)).Length()<1e-8,"姿态导数与世界角速度不一致");
      Check(((Vec(after.w)-Vec(before.w))/(2*h)-Vec(now.alpha)).Length()<1e-8,"角速度导数与角加速度不一致");
    }
    for(const double t:{2.+1e-6,10.-1e-6})
    {
      const auto s=Synthetic(t);
      Check(Vec(s.v).Length()<1e-10 && Vec(s.w).Length()<1e-10,"端点速度不连续");
      Check(Vec(s.a).Length()<1e-6 && Vec(s.alpha).Length()<1e-6,"端点加速度不连续");
    }
    temporary=std::filesystem::temp_directory_path()/
      ("cj_driver_test_"+std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    Check(std::filesystem::create_directory(temporary),"无法创建测试临时目录");
    {
      // 真实Unix socket验证有/无性能scope均不改变两种请求和336B响应。
      ProfileEnvironment environment(temporary);
      cj::diagnostics::Recorder recorder("driver_socket_test","independent");
      const auto socketPath=(temporary/"source.sock").string();
      SocketPair descriptors; // 复用RAII关闭两个fd，替换其中一个为监听socket。
      ::close(descriptors.fd[0]);descriptors.fd[0]=::socket(AF_UNIX,SOCK_STREAM,0);
      sockaddr_un address{};address.sun_family=AF_UNIX;
      Check(socketPath.size()<sizeof(address.sun_path),"测试socket路径过长");
      std::memcpy(address.sun_path,socketPath.c_str(),socketPath.size()+1);
      Check(::bind(descriptors.fd[0],reinterpret_cast<sockaddr*>(&address),sizeof(address))==0&&
            ::listen(descriptors.fd[0],1)==0,"测试socket监听失败");
      const timeval timeout{2,0};
      ::setsockopt(descriptors.fd[0],SOL_SOCKET,SO_RCVTIMEO,&timeout,sizeof(timeout));
      auto server=std::async(std::launch::async,[&]
      {
        const int peer=::accept(descriptors.fd[0],nullptr,nullptr);
        Check(peer>=0,"测试socket accept失败");
        ::setsockopt(peer,SOL_SOCKET,SO_RCVTIMEO,&timeout,sizeof(timeout));
        try
        {
          for(int i=0;i<2;++i)
          {
            std::int64_t start=0,end=0;
            if(i==0){std::int64_t request[2]{};SocketReadExact(peer,request,sizeof(request));start=request[0];end=request[1];}
            else{CJEnvironmentRequestV1 request{};SocketReadExact(peer,&request,sizeof(request));
              Check(request.magic==CJ_ENVIRONMENT_MAGIC&&request.seq==2,"env_v1头被性能采集改变");
              start=request.start_ns;end=request.end_ns;}
            Check(start==i*1000000&&end==(i+1)*1000000,"请求时间被性能采集改变");
            CJKinematicsFrame response{CJ_KINEMATIC_ABI_VERSION,sizeof(CJKinematicsFrame),
              static_cast<std::uint64_t>(i+1),start,end,Synthetic(Seconds(start)),Synthetic(Seconds(end))};
            SocketWriteExact(peer,&response,sizeof(response));
          }
        }catch(...){::close(peer);throw;}
        ::close(peer);
      });
      SocketSource live;live.Connect(socketPath);
      const auto first=live.Request(1,0,1000000); // 默认无Recorder。
      ValidateSocketFrame(first,1,0,1000000);
      live.SetRecorder(&recorder);recorder.Context(2,2000000);
      CJWorldEnvironmentSnapshot snapshot{};snapshot.version=CJ_ENVIRONMENT_VERSION;
      snapshot.struct_size=sizeof(snapshot);snapshot.environment_time_ns=1000000;
      snapshot.gravity_enu[2]=-9.8;snapshot.temperature_sea_level_K=288.15;
      snapshot.pressure_sea_level_Pa=101325;snapshot.temperature_gradient_K_per_m=-.0065;
      snapshot.latitude_deg=32;snapshot.longitude_deg=119;
      LinkSample actual{Pose3d(0,0,5,0,0,0),{0,0,0},{0,0,0},true};
      const auto request=EnvironmentRequest(snapshot,actual,2,1000000,2000000);
      const auto second=live.RequestEnvironment(request);server.get();
      ValidateSocketFrame(second,2,1000000,2000000);recorder.Flush(true);
      std::ifstream input(recorder.Path());const std::string result((std::istreambuf_iterator<char>(input)),{});
      for(const auto *span:{"rpc_total","rpc_send","rpc_receive","rpc_validate"})
        Check(result.find(std::string("\"")+span+"\":{\"count\":1")!=std::string::npos,
              "启用性能采集后缺少RPC分项，或无Recorder请求被错误计入");
    }
    const auto path=temporary/"有空格 trajectory.csv";
    const std::string header="time,px,py,pz,qw,qx,qy,qz,vx,vy,vz,wx,wy,wz,ax,ay,az,alphax,alphay,alphaz\n";
    { std::ofstream out(path); out<<header; WriteRow(out,0); WriteRow(out,.001); }
    CsvSource source; source.Load(path.string());
    Check((Pose(source.At(1000000)).Pos()-Vector3d(0,0,5)).Length()<1e-15,"CSV 数值读取不符");
    Check((Pose(Translate(source.At(1000000),{5,0,0})).Pos()-Vector3d(5,0,5)).Length()<1e-15,
          "CSV 轨迹也必须应用多机位置平移");
    Reject([&]{source.At(500000);},"缺少端点时不得隐式插值");
    Reject([&]{source.At(2000000);},"超过末帧时不得无限保持");
    { std::ofstream out(path); out<<header; WriteRow(out,0); WriteRow(out,0); }
    Reject([&]{CsvSource bad;bad.Load(path.string());},"重复时间必须拒绝");
    { std::ofstream out(path); out<<header; WriteRow(out,.001); WriteRow(out,.002); }
    Reject([&]{CsvSource bad;bad.Load(path.string());},"CSV 必须从零时刻开始");
    { std::ofstream out(path); out<<"time,px\n0,0\n.001,0\n"; }
    Reject([&]{CsvSource bad;bad.Load(path.string());},"缺少状态列必须拒绝");
    { std::ofstream out(path); out<<header; WriteRow(out,0); out<<".001,nan,0,5,1,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0\n"; }
    Reject([&]{CsvSource bad;bad.Load(path.string());},"非有限状态必须拒绝");
    std::filesystem::remove_all(temporary);
    std::cout<<"驱动单元测试通过：平滑导数/静止保持/CSV时序/Socket分片、EOF与错误帧拒绝。\n";
    return 0;
  }
  catch(const std::exception &error)
  {
    if(!temporary.empty()) std::filesystem::remove_all(temporary);
    std::cerr<<"驱动单元测试失败："<<error.what()<<'\n'; return 1;
  }
}
