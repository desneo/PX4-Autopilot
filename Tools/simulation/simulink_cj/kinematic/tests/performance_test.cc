// 仅检验性能采集的开关、低频汇总与CPU/墙钟语义，不启动Gazebo或渲染器。
#include "cj_performance.h"
#include <fstream>
#include <iostream>
#include <map>
#include <optional>
#include <regex>
#include <thread>

namespace {
void Check(bool value,const char *message){if(!value)throw std::runtime_error(message);}
struct Environment {
  std::map<std::string,std::optional<std::string>> saved;
  Environment(){for(const auto *key:{"CJ_GZ_PROFILE","CJ_GZ_PROFILE_DIR","CJ_GZ_PROFILE_PERIOD_S"}){
    const auto *v=std::getenv(key);saved[key]=v?std::optional<std::string>(v):std::nullopt;::unsetenv(key);}}
  ~Environment(){for(const auto &[key,value]:saved){if(value)::setenv(key.c_str(),value->c_str(),1);else ::unsetenv(key.c_str());}}
};
}
int main(){
  Environment environment;
  const auto directory=std::filesystem::temp_directory_path()/("cj_profile_test_"+std::to_string(::getpid()));
  try {
    using namespace cj::diagnostics;
    ::setenv("CJ_GZ_PROFILE_DIR","not-an-absolute-path",1);
    {Recorder off("test","disabled");off.Record(Span::PreTotal,100,50);off.Flush(true);
      Check(!off.Enabled()&&off.Path().empty(),"默认关闭不得创建诊断文件或验证无关目录");}
    ::setenv("CJ_GZ_PROFILE","1",1);
    bool rejected=false;try{Recorder invalid("test","invalid");}catch(const std::exception&){rejected=true;}
    Check(rejected,"显式启用时必须拒绝相对目录");
    ::setenv("CJ_GZ_PROFILE_DIR",directory.c_str(),1);
    ::setenv("CJ_GZ_PROFILE_PERIOD_S","0",1);
    rejected=false;try{Recorder invalid("test","invalid");}catch(const std::exception&){rejected=true;}
    Check(rejected,"不得接受逐帧刷新周期");
    ::setenv("CJ_GZ_PROFILE_PERIOD_S","1",1);
    {
      Recorder recorder("test","world/model\"quoted");
      Recorder other("test","world/model\"quoted");
      Check(recorder.Enabled()&&recorder.Path()!=other.Path(),"同进程同标签不得覆盖已有证据");
      recorder.Context(42,8000000);
      recorder.Record(Span::PreTotal,1000,100);
      recorder.Record(Span::PreTotal,2000,200);
      recorder.Record(Span::PreTotal,3000,300);
      recorder.Flush();
      Check(std::filesystem::file_size(recorder.Path())==0,"记录本身不得逐帧落盘");
      {Scope wait(&recorder,Span::RpcReceive);std::this_thread::sleep_for(std::chrono::milliseconds(2));}
      recorder.Flush(true);
      std::ifstream input(recorder.Path());const std::string data((std::istreambuf_iterator<char>(input)),{});
      Check(data.find("\"pre_total\":{\"count\":3,\"wall_sum_ns\":6000,\"cpu_sum_ns\":600")!=std::string::npos,
            "汇总不能遗漏样本或混淆CPU与墙钟");
      Check(data.find("world/model\\\"quoted")!=std::string::npos,"身份标签必须正确编码JSON");
      std::smatch match;
      Check(std::regex_search(data,match,std::regex("\\\"rpc_receive\\\":\\{\\\"count\\\":1,\\\"wall_sum_ns\\\":([0-9]+),\\\"cpu_sum_ns\\\":([0-9]+)")),
            "Scope缺少收包等待统计");
      const auto wall=std::stoull(match[1]),cpu=std::stoull(match[2]);
      Check(wall>=1000000&&cpu<wall,"睡眠应计入墙钟，不能伪装成CPU计算");
    }
    std::filesystem::remove_all(directory);
    std::cout<<"性能采集测试通过：默认关闭、显式开关校验、独立文件、低频汇总、CPU/墙钟区分。\n";
    return 0;
  } catch(const std::exception &error){std::filesystem::remove_all(directory);std::cerr<<error.what()<<'\n';return 1;}
}
