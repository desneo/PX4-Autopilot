#ifndef CJ_PERFORMANCE_H
#define CJ_PERFORMANCE_H
// 默认关闭的私有诊断；只记录墙钟/当前线程CPU时间，不改变仿真时间或状态。
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstdint>
#include <filesystem>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <fcntl.h>
#include <time.h>
#include <unistd.h>

namespace cj::diagnostics {
enum class Span : std::size_t {
  PreTotal, PreSample, RpcTotal, RpcSend, RpcReceive, RpcValidate, PreSubmit,
  PostTotal, PostSample, ObserverWrite, CsvWrite,
  BackendTotal, ModelScanAndStart, NativeStart, UpstreamSolveAndSync,
  NativeEndpoint, WriteRequiredData, ChangedPoseRefresh, EndpointCollision,
  ContactMerge, BatchTotal, BatchSample, BatchSendAll, BatchReceiveAll, Count
};
inline constexpr std::array<const char *,static_cast<std::size_t>(Span::Count)> Names={
  "pre_total","pre_sample","rpc_total","rpc_send","rpc_receive","rpc_validate","pre_submit",
  "post_total","post_sample","observer_write","csv_write",
  "backend_total","model_scan_and_start","native_start","upstream_solve_and_sync",
  "native_endpoint","write_required_data","changed_pose_refresh","endpoint_collision","contact_merge","batch_total","batch_sample","batch_send_all","batch_receive_all"};
inline std::string Quote(const std::string &value) {
  std::ostringstream out;out<<'"';
  for(const auto ch:value) {
    const auto c=static_cast<unsigned char>(ch);
    if(ch=='"'||ch=='\\')out<<'\\'<<ch;
    else if(c<32){const char hex[]="0123456789abcdef";out<<"\\u00"<<hex[c>>4]<<hex[c&15];}
    else out<<ch;
  }
  out<<'"';return out.str();
}
inline bool Requested() {const auto *v=std::getenv("CJ_GZ_PROFILE");return v&&std::string(v)=="1";}
inline std::uint64_t ThreadCpuNs() noexcept {
  timespec value{};if(::clock_gettime(CLOCK_THREAD_CPUTIME_ID,&value)!=0)return 0;
  return static_cast<std::uint64_t>(value.tv_sec)*1000000000ULL+value.tv_nsec;
}
class Recorder {
 public:
  using Clock=std::chrono::steady_clock;
  Recorder(const std::string &component,const std::string &identity):component(component),identity(identity) {
    if(!Requested())return;
    const auto *directory=std::getenv("CJ_GZ_PROFILE_DIR");
    if(!directory||!*directory||!std::filesystem::path(directory).is_absolute())
      throw std::runtime_error("启用CJ_GZ_PROFILE须提供绝对路径CJ_GZ_PROFILE_DIR");
    if(const auto *value=std::getenv("CJ_GZ_PROFILE_PERIOD_S")) {
      std::size_t used=0;period=std::stod(value,&used);
      if(used!=std::string(value).size()||!std::isfinite(period)||period<.1||period>60)
        throw std::runtime_error("CJ_GZ_PROFILE_PERIOD_S须为0.1..60秒");
    }
    std::filesystem::create_directories(directory);
    std::string label=component+"_"+identity;
    for(auto &ch:label)if(!((ch>='a'&&ch<='z')||(ch>='A'&&ch<='Z')||(ch>='0'&&ch<='9')||ch=='_'||ch=='-'))ch='_';
    label=label.substr(0,120);
    static std::atomic<std::uint64_t> serial{0};
    for(int attempt=0;attempt<100;++attempt) {
      path=std::filesystem::path(directory)/("gz_profile_"+std::to_string(::getpid())+"_"+label+"_"+std::to_string(++serial)+".jsonl");
      const int fd=::open(path.c_str(),O_WRONLY|O_CREAT|O_EXCL|O_CLOEXEC,0600);
      if(fd<0)continue;
      file=::fdopen(fd,"w");if(!file){::close(fd);throw std::runtime_error("无法打开CJ性能文件流");}break;
    }
    if(!file)throw std::runtime_error("无法创建独立CJ性能文件");
    enabled=true;windowStart=Clock::now();
  }
  Recorder(const Recorder&)=delete;Recorder &operator=(const Recorder&)=delete;
  ~Recorder() noexcept {if(file){try{Flush(true);}catch(...){}::fclose(file);}}
  bool Enabled()const noexcept{return enabled;}
  const std::filesystem::path &Path()const noexcept{return path;}
  void Context(std::uint64_t sequence,std::int64_t simEnd,bool paused=false,std::size_t models=0,std::size_t controlled=0) {
    if(!enabled)return;
    lastSequence=sequence;lastSimEnd=simEnd;lastPaused=paused;modelCount=models;controlledCount=controlled;
  }
  void Record(Span span,std::uint64_t wall,std::uint64_t cpu)noexcept {
    if(!enabled)return;
    auto &s=stats[static_cast<std::size_t>(span)];++s.count;s.wall+=wall;s.cpu+=cpu;
    if(wall<s.minimum)s.minimum=wall;
    if(wall>s.maximum){s.maximum=wall;s.maxSequence=lastSequence;}
    std::size_t bin=0;std::uint64_t limit=1000;
    while(bin+1<s.histogram.size()&&wall>limit){++bin;limit*=2;}
    ++s.histogram[bin];
  }
  // 由系统回调末尾调用；默认每墙钟秒汇总一次，Record本身没有IO。
  void Flush(bool force=false) {
    if(!enabled)return;
    const auto now=Clock::now();const double elapsed=std::chrono::duration<double>(now-windowStart).count();
    if(!force&&elapsed<period)return;
    bool any=false;for(const auto &s:stats)any|=s.count>0;if(!any)return;
    std::ostringstream out;out.precision(17);
    out<<"{\"schema_version\":1,\"pid\":"<<::getpid()<<",\"component\":"<<Quote(component)
      <<",\"identity\":"<<Quote(identity)<<",\"wall_mono\":"<<std::chrono::duration<double>(now.time_since_epoch()).count()
      <<",\"window_wall_s\":"<<elapsed<<",\"last_seq\":"<<lastSequence<<",\"last_sim_end_ns\":"<<lastSimEnd
      <<",\"paused\":"<<(lastPaused?"true":"false")<<",\"model_count\":"<<modelCount<<",\"controlled_count\":"<<controlledCount
      <<",\"final\":"<<(force?"true":"false")<<",\"histogram_upper_us\":[1,2,4,8,16,32,64,128,256,512,1024,2048,4096,8192,16384,null],\"spans\":{";
    bool first=true;
    for(std::size_t i=0;i<stats.size();++i){const auto &s=stats[i];if(!s.count)continue;
      if(!first)out<<',';first=false;
      out<<Quote(Names[i])<<":{\"count\":"<<s.count<<",\"wall_sum_ns\":"<<s.wall<<",\"cpu_sum_ns\":"<<s.cpu
        <<",\"wall_min_ns\":"<<s.minimum<<",\"wall_max_ns\":"<<s.maximum<<",\"max_seq\":"<<s.maxSequence<<",\"histogram\":[";
      for(std::size_t j=0;j<s.histogram.size();++j){if(j)out<<',';out<<s.histogram[j];}out<<"]}";
    }
    out<<"}}\n";const auto text=out.str();
    if(::fwrite(text.data(),1,text.size(),file)!=text.size()||::fflush(file)!=0)
      throw std::runtime_error("CJ性能汇总写入失败");
    stats={};windowStart=now;
  }
 private:
  struct Stats {std::uint64_t count{0},wall{0},cpu{0},minimum{std::numeric_limits<std::uint64_t>::max()},maximum{0},maxSequence{0};std::array<std::uint64_t,16>histogram{};};
  bool enabled{false};FILE *file{nullptr};std::filesystem::path path;
  std::string component,identity;double period{1};Clock::time_point windowStart{};
  std::uint64_t lastSequence{0};std::int64_t lastSimEnd{0};bool lastPaused{false};std::size_t modelCount{0},controlledCount{0};
  std::array<Stats,static_cast<std::size_t>(Span::Count)>stats{};
};
class Scope {
 public:
  Scope(Recorder *recorder,Span span,bool active=true):recorder(recorder&&recorder->Enabled()&&active?recorder:nullptr),span(span) {
    if(this->recorder){wall=Recorder::Clock::now();cpu=ThreadCpuNs();}
  }
  Scope(const Scope&)=delete;Scope &operator=(const Scope&)=delete;
  ~Scope()noexcept{Stop();}
  void Stop()noexcept {
    if(!recorder)return;
    const auto wallEnd=Recorder::Clock::now();const auto cpuEnd=ThreadCpuNs();
    recorder->Record(span,std::chrono::duration_cast<std::chrono::nanoseconds>(wallEnd-wall).count(),cpuEnd>=cpu?cpuEnd-cpu:0);
    recorder=nullptr;
  }
 private:Recorder *recorder;Span span;Recorder::Clock::time_point wall{};std::uint64_t cpu{0};
};
}
#endif
