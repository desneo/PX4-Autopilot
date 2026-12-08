#ifndef CJ_MODEL_API_H
#define CJ_MODEL_API_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CJ_MODEL_ABI_VERSION 2u
#define CJ_MODEL_STEP_NS 1000000LL

/* 动力学环境真值；NED，SI单位。terrain[0]为CJ的CG支撑参考面，
 * bridge由真实地形和名义底部支撑点转换；原始地面高度另行记录。 */
typedef struct {
  double gravity_ned_mps2[3];
  double wind_ned_mps[3];
  double temperature_K;
  double pressure_Pa;
  double density_kgpm3;
  double speed_of_sound_mps;
  double terrain15_m[15];
} CJModelEnvironment;

/* 仅在initialize时读取；q为FRD机体到NED的wxyz姿态，LLA为度、度、米。 */
typedef struct {
  double position_ned_m[3];
  double velocity_body_mps[3];
  double attitude_q_nb[4];
  double body_rates_rps[3];
  double origin_lla[3];
} CJModelNavInit;

/* 与PlantOutputInterface的字段排列一致，state含61个double。
 * 公开布局与生成类型之间在构建时校验，旧G2库不能当作本ABI加载。 */
typedef struct {
  double state[61];
  double atmosphere[4];
  double force_moment[6];
  double rpm[4];
} CJModelOutput;

uint32_t cj_model_abi_version(void);
size_t cj_model_environment_size(void);
size_t cj_model_nav_size(void);
size_t cj_model_output_size(void);
int64_t cj_model_step_ns(void);
double cj_model_time(void);
/* 每进程一次；t=0输出不积分，不得用initialize实现运行中重置。 */
int cj_model_initialize(const CJModelNavInit *nav, const double motors[4],
                        const CJModelEnvironment *environment, CJModelOutput *out);
/* MINOR预览：切换步边界环境并求连续输出，不提交离散电机状态。 */
int cj_model_evaluate(const double motors[4], const CJModelEnvironment *environment,
                      CJModelOutput *out);
/* 真实输入确定后，当前时刻MAJOR仅提交一次；同输入重复prepare幂等。 */
int cj_model_prepare(const double motors[4], const CJModelEnvironment *environment,
                     CJModelOutput *out);
/* 每次恰好推进1ms；返回推进后主步端点，不隐藏推进下一步。 */
int cj_model_advance(const double motors[4], const CJModelEnvironment *environment,
                     CJModelOutput *out);

#ifdef __cplusplus
}
#endif
#endif
