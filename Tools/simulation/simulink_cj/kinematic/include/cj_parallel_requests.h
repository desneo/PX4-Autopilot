#ifndef CJ_PARALLEL_REQUESTS_H
#define CJ_PARALLEL_REQUESTS_H
// 同world整批请求：先全部采样、发送，再收齐验证后发布；缓存不替代物理桥。
#include "cj_kinematic.h"
#include "cj_gazebo_environment.h"
#include "cj_performance.h"
#include <cerrno>
#include <cmath>
#include <filesystem>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <poll.h>
#include <stdexcept>
#include <string>
#include <tuple>
#include <vector>

namespace cj_kinematic {
inline void ValidateParallelState(const CJKinematicsState &state) {
  for(const double *v:{state.p,state.v,state.w,state.a,state.alpha})
    for(int i=0;i<3;++i)if(!std::isfinite(v[i]))throw std::runtime_error("CJ并行响应包含非有限状态");
  double squared=0;for(double value:state.q){if(!std::isfinite(value))throw std::runtime_error("CJ并行响应四元数非有限");squared+=value*value;}
  if(std::abs(squared-1.)>1e-9)throw std::runtime_error("CJ并行响应四元数未归一化");
}
inline void ValidateParallelFrame(const CJKinematicsFrame &f,std::uint64_t seq,std::int64_t start,std::int64_t end) {
  if(f.abi_version!=CJ_KINEMATIC_ABI_VERSION||f.struct_size!=sizeof(f)||f.seq!=seq||!seq||f.start_ns!=start||f.end_ns!=end||start<0||end<=start)
    throw std::runtime_error("CJ并行响应ABI/序号/时间不匹配");
  ValidateParallelState(f.start);ValidateParallelState(f.end);
}
inline void ValidateParallelRequest(const CJEnvironmentRequestV1 &r,std::uint64_t seq,std::int64_t start,std::int64_t end) {
  if(r.magic!=CJ_ENVIRONMENT_MAGIC||r.version!=CJ_ENVIRONMENT_VERSION||r.struct_size!=sizeof(r)||
     r.flags!=CJ_ENVIRONMENT_BASE_VELOCITY_VALID||r.seq!=seq||r.start_ns!=start||r.end_ns!=end||r.environment_time_ns!=start)
    throw std::runtime_error("CJ并行请求头或环境时刻无效");
  for(const double *v:{r.base_position_enu,r.base_linear_velocity_enu,r.base_angular_velocity_enu,r.gravity_enu,r.wind_enu})
    for(int i=0;i<3;++i)if(!std::isfinite(v[i]))throw std::runtime_error("CJ并行请求向量非有限");
  double squared=0;for(double value:r.base_quaternion_wxyz){if(!std::isfinite(value))throw std::runtime_error("CJ并行请求四元数非有限");squared+=value*value;}
  if(std::abs(squared-1.)>1e-9)throw std::runtime_error("CJ并行请求四元数未归一化");
  for(double value:{r.temperature_sea_level_K,r.pressure_sea_level_Pa,r.temperature_gradient_K_per_m,r.latitude_deg,r.longitude_deg,r.elevation_m,r.heading_deg})
    if(!std::isfinite(value))throw std::runtime_error("CJ并行请求环境非有限");
  if(r.temperature_sea_level_K<=0||r.pressure_sea_level_Pa<=0)throw std::runtime_error("CJ并行请求大气无效");
}
struct ParallelClient {
  const void *owner{};std::string model,socket;std::int64_t step{};
  std::function<CJEnvironmentRequestV1(const CJWorldEnvironmentSnapshot &,std::uint64_t,std::int64_t,std::int64_t)> sample;
  std::function<void(const CJEnvironmentRequestV1 &)> begin;
  std::function<CJKinematicsFrame()> finish;
  std::function<void(const CJKinematicsFrame &)> validate;
  std::function<int()> descriptor;
};
class ParallelBatch {
 public:
  explicit ParallelBatch(std::string world):world(std::move(world)){}
  const std::string &World()const{return world;}
  void Attach(const void *owner,std::size_t count,std::int64_t step) {
    std::lock_guard<std::mutex> lock(mutex);Healthy();
    if(coordinator||!owner||count==0||step<=0||started)Reject("Coordinator重复或配置无效");
    for(const auto &[name,entry]:clients)if(entry.client.step!=step)Reject("Coordinator与Driver步长不一致");
    coordinator=owner;expected=count;stepNs=step;
  }
  void Detach(const void *owner) {
    std::lock_guard<std::mutex> lock(mutex);
    if(coordinator!=owner)return;
    coordinator=nullptr;available=false;if(started)failure="Coordinator已移除，须重新创建运行";
  }
  void Add(ParallelClient client) {
    std::lock_guard<std::mutex> lock(mutex);Healthy();
    if(started||!client.owner||client.model.empty()||client.socket.empty()||client.step<=0||!client.sample||!client.begin||!client.finish||!client.validate)
      Reject("并行Driver登记不完整或拓扑已冻结");
    if(clients.count(client.model))Reject("并行Driver模型重复");
    if(coordinator&&client.step!=stepNs)Reject("并行Driver步长不一致");
    for(const auto &[name,entry]:clients)if(entry.client.socket==client.socket)Reject("并行Driver socket重复");
    const auto name=client.model;clients.emplace(name,Entry{std::move(client)});
  }
  void Remove(const void *owner) {
    std::lock_guard<std::mutex> lock(mutex);
    for(auto it=clients.begin();it!=clients.end();++it)if(it->second.client.owner==owner){
      clients.erase(it);available=false;if(started)failure="运行期间Driver已移除，禁止复用旧批次";return;}
  }
  void Poison(const std::string &reason) {std::lock_guard<std::mutex> lock(mutex);Reject(reason);}
  void Step(const void *owner,std::int64_t dt,std::int64_t end,const CJWorldEnvironmentSnapshot &environment,
            bool paused=false,cj::diagnostics::Recorder *profile=nullptr) {
    std::lock_guard<std::mutex> lock(mutex);
    if(paused)return;
    using cj::diagnostics::Scope;using cj::diagnostics::Span;
    Scope total(profile,Span::BatchTotal);
    try {
      Healthy();
      if(!coordinator||coordinator!=owner||clients.size()!=expected)Reject("并行Coordinator/Driver人数不匹配");
      if(dt!=stepNs||end<dt||end-dt!=lastEnd||sequence==UINT64_MAX)Reject("并行时间/步长/reset无效，须重新创建运行");
      if(available)for(const auto &[name,entry]:clients)if(!entry.consumed)Reject("上一批次未被全部Driver消费");
      started=true;available=false;
      const auto next=sequence+1;const auto start=end-dt;
      if(profile)profile->Context(next,end,false,clients.size(),clients.size());
      struct Pending {Entry *entry;CJEnvironmentRequestV1 request;CJKinematicsFrame frame{};};
      std::vector<Pending> pending;pending.reserve(clients.size());
      {Scope span(profile,Span::BatchSample);
        for(auto &[name,entry]:clients){auto request=entry.client.sample(environment,next,start,end);
          ValidateParallelRequest(request,next,start,end);pending.push_back({&entry,request,{}});}}
      {Scope span(profile,Span::BatchSendAll);for(auto &item:pending)item.entry->client.begin(item.request);}
      {Scope span(profile,Span::BatchReceiveAll);
        std::vector<int> descriptors;
        descriptors.reserve(pending.size());
        bool canPoll = pending.size() > 1;
        for (const auto &item : pending) {
          const int fd = item.entry->client.descriptor ? item.entry->client.descriptor() : -1;
          if (fd < 0) { canPoll = false; break; }
          descriptors.push_back(fd);
        }
        if (canPoll) {
          std::vector<bool> done(pending.size(), false);
          std::size_t remaining = pending.size();
          std::vector<pollfd> fds;
          std::vector<std::size_t> indices;
          fds.reserve(pending.size());
          indices.reserve(pending.size());
          while (remaining > 0) {
            fds.clear();
            indices.clear();
            for (std::size_t i = 0; i < pending.size(); ++i) {
              if (!done[i]) {
                fds.push_back(pollfd{descriptors[i], POLLIN | POLLERR | POLLHUP, 0});
                indices.push_back(i);
              }
            }
            const int ready = ::poll(fds.data(), fds.size(), 5000);
            if (ready < 0 && errno == EINTR) continue;
            if (ready <= 0) {
              const std::size_t idx = indices.front();
              pending[idx].frame = pending[idx].entry->client.finish();
              done[idx] = true;
              --remaining;
              continue;
            }
            for (std::size_t k = 0; k < fds.size(); ++k) {
              if (fds[k].revents != 0) {
                const std::size_t idx = indices[k];
                pending[idx].frame = pending[idx].entry->client.finish();
                done[idx] = true;
                --remaining;
              }
            }
          }
        } else {
          for(auto &item:pending)item.frame=item.entry->client.finish();
        }
        for(const auto &item:pending)ValidateParallelFrame(item.frame,next,start,end);
        for(const auto &item:pending)item.entry->client.validate(item.frame);}
      // 所有检查成功后，才一次性开放新批次；此处只复制POD，不提交任何桥端点。
      for(auto &item:pending){item.entry->frame=item.frame;item.entry->consumed=false;}
      sequence=next;lastEnd=end;available=true;total.Stop();if(profile)profile->Flush();
    }catch(const std::exception &error){available=false;failure=error.what();throw;}
    catch(...){available=false;failure="并行批次未知错误";throw;}
  }
  CJKinematicsFrame Consume(const void *owner,const std::string &model,std::uint64_t seq,std::int64_t start,std::int64_t end) {
    std::lock_guard<std::mutex> lock(mutex);Healthy();
    auto it=clients.find(model);
    if(!coordinator||!available||it==clients.end()||it->second.client.owner!=owner||it->second.consumed)
      Reject("并行Driver缺少唯一完整批次，禁止回退旧帧");
    try{ValidateParallelFrame(it->second.frame,seq,start,end);}catch(const std::exception &error){Reject(error.what());}
    it->second.consumed=true;return it->second.frame;
  }
 private:
  struct Entry{ParallelClient client;CJKinematicsFrame frame{};bool consumed{true};};
  void Healthy()const{if(!failure.empty())throw std::runtime_error("CJ并行批次已关闭："+failure);}
  [[noreturn]] void Reject(const std::string &reason){available=false;failure=reason;throw std::runtime_error(reason);}
  std::mutex mutex;std::string world,failure;const void *coordinator{};
  std::size_t expected{};std::int64_t stepNs{},lastEnd{};std::uint64_t sequence{};
  bool started{false},available{false};std::map<std::string,Entry>clients;
};
// 全局仅持弱引用；ECM/world实体组成缓存键。底层C ABI仍用world名，因此同名跨ECM明确拒绝。
class ParallelRegistry {
 public:
  using Key=std::pair<const void *,std::uint64_t>;
  static std::shared_ptr<ParallelBatch> Acquire(const void *ecm,std::uint64_t entity,const std::string &world) {
    std::lock_guard<std::mutex> lock(Mutex());PruneLocked();Key key{ecm,entity};
    if(!ecm||world.empty())throw std::runtime_error("并行registry缺少ECM/world身份");
    auto it=Batches().find(key);
    if(it!=Batches().end())if(auto current=it->second.lock()){
      if(current->World()!=world)throw std::runtime_error("并行world实体名称变化，禁止复用registry");return current;}
    for(const auto &[other,weak]:Batches())if(auto batch=weak.lock())if(batch->World()==world)
      throw std::runtime_error("不同ECM/world使用相同world名，底层桥无法隔离，拒绝并行接管");
    auto result=std::make_shared<ParallelBatch>(world);Batches()[key]=result;return result;
  }
  static void Add(const std::shared_ptr<ParallelBatch> &batch,ParallelClient client) {
    std::lock_guard<std::mutex> lock(Mutex());PruneLocked();
    const auto path=std::filesystem::path(client.socket);
    if(!path.is_absolute())batch->Poison("并行socket必须是绝对路径");
    client.socket=std::filesystem::weakly_canonical(path).string();
    if(Sockets().count(client.socket))batch->Poison("并行socket已被其他Driver登记");
    const auto socket=client.socket;const auto owner=client.owner;batch->Add(std::move(client));
    Sockets()[socket]={batch,owner};
  }
  static void Remove(const std::shared_ptr<ParallelBatch> &batch,const void *owner) {
    std::lock_guard<std::mutex> lock(Mutex());batch->Remove(owner);
    for(auto it=Sockets().begin();it!=Sockets().end();)
      if(it->second.owner==owner)it=Sockets().erase(it);else ++it;
  }
  static std::size_t Prune() {std::lock_guard<std::mutex> lock(Mutex());PruneLocked();return Batches().size();}
 private:
  struct Reservation{std::weak_ptr<ParallelBatch>batch;const void *owner;};
  static std::mutex &Mutex(){static std::mutex value;return value;}
  struct KeyLess {bool operator()(const Key &a,const Key &b)const {
    const std::less<const void *> less;
    return less(a.first,b.first)||(!less(b.first,a.first)&&a.second<b.second);
  }};
  static std::map<Key,std::weak_ptr<ParallelBatch>,KeyLess>&Batches(){static std::map<Key,std::weak_ptr<ParallelBatch>,KeyLess>value;return value;}
  static std::map<std::string,Reservation>&Sockets(){static std::map<std::string,Reservation>value;return value;}
  static void PruneLocked(){for(auto it=Batches().begin();it!=Batches().end();)if(it->second.expired())it=Batches().erase(it);else ++it;
    for(auto it=Sockets().begin();it!=Sockets().end();)if(it->second.batch.expired())it=Sockets().erase(it);else ++it;}
};
}
#endif
