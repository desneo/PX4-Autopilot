// 不启动Gazebo：真实Unix socket的整批并发、失败关闭和registry生命周期测试。
#define CJ_KINEMATIC_DRIVER_TEST
#include "../driver.cc"
#include <gz/sim/EventManager.hh>
#include <gz/sim/components/Link.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <sdf/parser.hh>
#include <atomic>
#include <condition_variable>
#include <future>
#include <iostream>
#include <thread>

namespace {
using namespace cj_kinematic;
void Check(bool value,const char *message){if(!value)throw std::runtime_error(message);}
template<class F>void Reject(F fn,const char *message){bool rejected=false;try{fn();}catch(const std::exception &){rejected=true;}Check(rejected,message);}
CJWorldEnvironmentSnapshot Environment(){CJWorldEnvironmentSnapshot e{};e.version=1;e.struct_size=sizeof(e);e.gravity_enu[2]=-9.80665;
 e.temperature_sea_level_K=288.15;e.pressure_sea_level_Pa=101325;e.temperature_gradient_K_per_m=-.0065;return e;}
CJEnvironmentRequestV1 Request(const CJWorldEnvironmentSnapshot &e,std::uint64_t seq,std::int64_t start,std::int64_t end){
 LinkSample root{Pose3d(0,0,5,0,0,0),Vector3d::Zero,Vector3d::Zero,true};return EnvironmentRequest(e,root,seq,start,end);}
CJKinematicsFrame Frame(){CJKinematicsFrame f{};f.abi_version=1;f.struct_size=sizeof(f);f.seq=1;f.start_ns=0;f.end_ns=4000000;
 f.start=Synthetic(0);f.end=Synthetic(.004);return f;}
ParallelClient Stub(const void *owner,const std::string &model,const std::string &socket,int &requests){
 ParallelClient c;c.owner=owner;c.model=model;c.socket=socket;c.step=4000000;c.sample=Request;
 c.begin=[&requests](const auto &){++requests;};c.finish=Frame;c.validate=[](const auto &){};return c;}
struct Gate{std::mutex mutex;std::condition_variable cv;int received{};};
struct Worker{
 int listener{-1};std::string path;std::thread thread;std::exception_ptr error;std::atomic<int>requests{0};
 Worker(const std::string &name):path(name){listener=::socket(AF_UNIX,SOCK_STREAM|SOCK_CLOEXEC,0);Check(listener>=0,"建立listener失败");
  sockaddr_un address{};address.sun_family=AF_UNIX;std::memcpy(address.sun_path,path.c_str(),path.size()+1);
  Check(::bind(listener,reinterpret_cast<sockaddr*>(&address),sizeof(address))==0,"绑定listener失败");Check(::listen(listener,1)==0,"监听失败");}
 void Start(Gate &gate,bool bad){thread=std::thread([this,&gate,bad]{int fd=-1;try{
  fd=::accept4(listener,nullptr,nullptr,SOCK_CLOEXEC);Check(fd>=0,"接受连接失败");const timeval timeout{1,0};::setsockopt(fd,SOL_SOCKET,SO_RCVTIMEO,&timeout,sizeof(timeout));
  CJEnvironmentRequestV1 request{};SocketReadExact(fd,&request,sizeof(request));ValidateParallelRequest(request,1,0,4000000);++requests;
  {std::unique_lock<std::mutex>lock(gate.mutex);++gate.received;gate.cv.notify_all();
   // 串行send/recv会在第一个worker等第二个请求时超时，此断言证明先send-all。
   Check(gate.cv.wait_for(lock,std::chrono::seconds(1),[&]{return gate.received==2;}),"两个worker未同时收到请求，疑似串行RPC");}
  auto frame=Frame();if(bad)frame.end.q[0]=.5;
  // 强制分片，确保并发收取仍严格读满完整响应。
  const auto *data=reinterpret_cast<const char*>(&frame);for(std::size_t at=0;at<sizeof(frame);at+=17)
   SocketWriteExact(fd,data+at,std::min<std::size_t>(17,sizeof(frame)-at));
 }catch(...){error=std::current_exception();}if(fd>=0)::close(fd);});}
 void Join(){if(thread.joinable())thread.join();if(error)std::rethrow_exception(error);}
 ~Worker(){if(thread.joinable())thread.join();if(listener>=0)::close(listener);::unlink(path.c_str());}
};
void Sockets(const std::filesystem::path &dir,bool bad){
 int ecm=0,coordinator=0,owners[2]{};auto batch=ParallelRegistry::Acquire(&ecm,1,bad?"bad_frames":"parallel_frames");batch->Attach(&coordinator,2,4000000);
 Gate gate;Worker workers[2]={(dir/(bad?"bad_a":"good_a")).string(),(dir/(bad?"bad_b":"good_b")).string()};SocketSource sources[2];int dummy=0;
 for(int i=0;i<2;++i){sources[i].Connect(workers[i].path);auto client=Stub(&owners[i],std::to_string(i),workers[i].path,dummy);
  client.begin=[&,i](const auto &r){sources[i].BeginEnvironment(r);};client.finish=[&,i](){return sources[i].FinishEnvironment();};
  ParallelRegistry::Add(batch,std::move(client));workers[i].Start(gate,bad&&i==1);}
 const auto environment=Environment();batch->Step(&coordinator,4000000,4000000,environment,true);
 Check(workers[0].requests==0&&workers[1].requests==0,"暂停不得请求worker");
 if(bad){Reject([&]{batch->Step(&coordinator,4000000,4000000,environment);},"坏四元数必须拒绝整批");
  for(int i=0;i<2;++i)Reject([&]{batch->Consume(&owners[i],std::to_string(i),1,0,4000000);},"失败批次不得发布任何机的新端点");
  Reject([&]{batch->Step(&coordinator,4000000,4000000,environment);},"失败禁止回退或重试旧批次");
 }else{batch->Step(&coordinator,4000000,4000000,environment);
  for(int i=0;i<2;++i){auto f=batch->Consume(&owners[i],std::to_string(i),1,0,4000000);Check(f.seq==1,"收到错误帧");}
  batch->Step(&coordinator,4000000,4000000,environment,true);
  Check(workers[0].requests==1&&workers[1].requests==1,"暂停后序号不得推进");
  Reject([&]{batch->Step(&coordinator,4000000,4000000,environment);},"世界reset/时间倒退必须拒绝");}
 for(auto &worker:workers)worker.Join();
 for(int i=0;i<2;++i)ParallelRegistry::Remove(batch,&owners[i]);batch->Detach(&coordinator);batch.reset();Check(ParallelRegistry::Prune()==0,"registry必须释放批次和socket登记");
}
void ConfigureOwnership(const std::filesystem::path &dir){
 gz::sim::EntityComponentManager ecm;gz::sim::EventManager events;
 const auto world=ecm.CreateEntity();ecm.CreateComponent(world,gz::sim::components::World());
 ecm.CreateComponent(world,gz::sim::components::Name("configure_ownership"));
 const auto model=ecm.CreateEntity();ecm.CreateComponent(model,gz::sim::components::Model());
 ecm.CreateComponent(model,gz::sim::components::Name("aircraft"));ecm.CreateComponent(model,gz::sim::components::ParentEntity(world));
 for(const auto *name:{"base_link","mount_link","camera_link"}){const auto link=ecm.CreateEntity();
  ecm.CreateComponent(link,gz::sim::components::Link());ecm.CreateComponent(link,gz::sim::components::Name(name));
  ecm.CreateComponent(link,gz::sim::components::ParentEntity(model));}
 Worker listener((dir/"configure").string());
 auto document=std::make_shared<sdf::SDF>();sdf::init(document);
 const std::string xml="<sdf version='1.9'><world name='test'><plugin name='test' filename='test'>"
  "<parallel_requests>true</parallel_requests><source_protocol>env_v1</source_protocol><step_size>0.004</step_size>"
  "<source_socket>"+listener.path+"</source_socket><log>"+(dir/"configure.csv").string()+"</log></plugin></world></sdf>";
 Check(sdf::readString(xml,document),"解析测试插件SDF失败");auto plugin=document->Root()->GetElement("world")->GetElement("plugin");
 {Driver first;first.Configure(model,plugin,ecm,events);
  {Driver duplicate;Reject([&]{duplicate.Configure(model,plugin,ecm,events);},"实际重复Configure必须被拒绝");}
  CJKinematicsStatus status{};Check(cj_kinematic_status("configure_ownership","aircraft",&status)==0,
    "被拒绝Driver析构不得删除原Driver桥key");
  // 原Driver登记必须仍有效，不能仅保留一个残缺registry条目。
  first.CheckBridge(1);
 }
 CJKinematicsStatus status{};Check(cj_kinematic_status("configure_ownership","aircraft",&status)==CJ_KINEMATIC_NOT_FOUND,
   "真正owner析构应释放桥key");Check(ParallelRegistry::Prune()==0,"Configure对象析构应释放registry");
}
void Contracts(const std::filesystem::path &dir){
 int ecm1=0,ecm2=0,coordinator=0,owners[3]{},requests=0;
 {auto a=ParallelRegistry::Acquire(&ecm1,1,"isolation_a");auto b=ParallelRegistry::Acquire(&ecm2,1,"isolation_b");Check(a!=b,"不同ECM不得共享缓存");
  Reject([&]{ParallelRegistry::Acquire(&ecm2,2,"isolation_a");},"同名world的底层C桥不能跨ECM复用");
  a->Attach(&coordinator,2,4000000);ParallelRegistry::Add(a,Stub(&owners[0],"a",(dir/"a").string(),requests));
  ParallelRegistry::Add(b,Stub(&owners[1],"b",(dir/"b").string(),requests));
  Reject([&]{a->Step(&coordinator,4000000,4000000,Environment());},"人数不足必须拒绝发送");Check(requests==0,"人数失败不得发送");
  ParallelRegistry::Remove(a,&owners[0]);ParallelRegistry::Remove(b,&owners[1]);}
 Check(ParallelRegistry::Prune()==0,"ECM释放后不得保留强引用");
 {auto a=ParallelRegistry::Acquire(&ecm1,1,"duplicates");a->Attach(&coordinator,2,4000000);
  ParallelRegistry::Add(a,Stub(&owners[0],"a",(dir/"same").string(),requests));
  Reject([&]{ParallelRegistry::Add(a,Stub(&owners[1],"b",(dir/"same").string(),requests));},"socket重复必须拒绝");ParallelRegistry::Remove(a,&owners[0]);}
 Check(ParallelRegistry::Prune()==0,"失败注册也须清理弱引用");
 {auto a=ParallelRegistry::Acquire(&ecm1,1,"wrong_step");a->Attach(&coordinator,1,4000000);auto c=Stub(&owners[0],"a",(dir/"step").string(),requests);c.step=1000000;
  Reject([&]{ParallelRegistry::Add(a,std::move(c));},"不同步长必须拒绝");}
 {auto a=ParallelRegistry::Acquire(&ecm1,1,"prevalidate");a->Attach(&coordinator,2,4000000);auto c=Stub(&owners[0],"a",(dir/"valid").string(),requests);
  ParallelRegistry::Add(a,std::move(c));c=Stub(&owners[1],"b",(dir/"invalid").string(),requests);
  c.sample=[](const auto &e,auto seq,auto start,auto end){auto r=Request(e,seq,start,end);r.wind_enu[0]=NAN;return r;};ParallelRegistry::Add(a,std::move(c));requests=0;
  Reject([&]{a->Step(&coordinator,4000000,4000000,Environment());},"任一采样无效必须拒绝");Check(requests==0,"必须全部采样有效后才能发送");
  ParallelRegistry::Remove(a,&owners[0]);ParallelRegistry::Remove(a,&owners[1]);}
 {auto a=ParallelRegistry::Acquire(&ecm1,1,"sequence");a->Attach(&coordinator,1,4000000);ParallelRegistry::Add(a,Stub(&owners[0],"a",(dir/"seq").string(),requests));
  a->Step(&coordinator,4000000,4000000,Environment());Reject([&]{a->Consume(&owners[0],"a",2,0,4000000);},"消费序号错配必须拒绝");
  Reject([&]{a->Consume(&owners[0],"a",1,0,4000000);},"消费错配后不得重用旧缓存");ParallelRegistry::Remove(a,&owners[0]);}
 {auto a=ParallelRegistry::Acquire(&ecm1,1,"remove");a->Attach(&coordinator,1,4000000);ParallelRegistry::Add(a,Stub(&owners[0],"a",(dir/"remove").string(),requests));
  a->Step(&coordinator,4000000,4000000,Environment());ParallelRegistry::Remove(a,&owners[0]);Reject([&]{a->Consume(&owners[0],"a",1,0,4000000);},"卸载Driver必须废弃缓存");}
 Check(ParallelRegistry::Prune()==0,"全部测试结束registry应为空");
}
}
int main(){std::filesystem::path dir;try{char pattern[]="/tmp/cj-parallel-XXXXXX";const auto *value=::mkdtemp(pattern);Check(value,"创建临时目录失败");dir=value;
 Sockets(dir,false);Sockets(dir,true);Contracts(dir);ConfigureOwnership(dir);std::filesystem::remove_all(dir);std::cout<<"并行请求：双worker先收齐后回复、坏帧整批关闭、暂停、隔离、人数/步长/序号、清理全部通过\n";return 0;
 }catch(const std::exception &e){if(!dir.empty())std::filesystem::remove_all(dir);std::cerr<<e.what()<<'\n';return 1;}}
