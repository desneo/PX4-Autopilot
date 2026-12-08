/* CJ正式独立进程接口；生成代码只读，不复用G2测试seed函数。 */
#include "cj_model_api.h"
#include "CJ_Gazebo_Plant.h"
#include <math.h>
#include <string.h>

_Static_assert(sizeof(CJModelEnvironment) == 25 * sizeof(double), "environment ABI");
_Static_assert(sizeof(CJModelNavInit) == 16 * sizeof(double), "navigation ABI");
_Static_assert(sizeof(ExtY_CJ_Gazebo_Plant_T) == sizeof(CJModelOutput), "output ABI");
_Static_assert(offsetof(ExtY_CJ_Gazebo_Plant_T, atmosphere) == 61 * sizeof(double), "state ABI");
_Static_assert(offsetof(ExtY_CJ_Gazebo_Plant_T, force_moment) == 65 * sizeof(double), "atmosphere ABI");
_Static_assert(offsetof(ExtY_CJ_Gazebo_Plant_T, rpm) == 71 * sizeof(double), "force ABI");

static int initialized;
static int prepared;
static CJModelOutput cached;
static double current_motors[4];
static CJModelEnvironment current_environment;

uint32_t cj_model_abi_version(void) { return CJ_MODEL_ABI_VERSION; }
size_t cj_model_environment_size(void) { return sizeof(CJModelEnvironment); }
size_t cj_model_nav_size(void) { return sizeof(CJModelNavInit); }
size_t cj_model_output_size(void) { return sizeof(CJModelOutput); }
int64_t cj_model_step_ns(void) { return CJ_MODEL_STEP_NS; }
double cj_model_time(void) { return initialized ? rtmGetT(CJ_Gazebo_Plant_M) : 0.0; }

static int finite_values(const double *values, size_t count)
{
  for (size_t i = 0; i < count; ++i) if (!isfinite(values[i])) return 0;
  return 1;
}

static int valid_inputs(const double motors[4], const CJModelEnvironment *env)
{
  if (!motors || !env || !finite_values(motors, 4) ||
      !finite_values((const double *)env, 25)) return 0;
  for (size_t i = 0; i < 4; ++i) if (motors[i] < 0 || motors[i] > 1) return 0;
  return hypot(hypot(env->gravity_ned_mps2[0], env->gravity_ned_mps2[1]),
               env->gravity_ned_mps2[2]) > 0 && env->temperature_K > 0 && env->pressure_Pa > 0 &&
         env->density_kgpm3 > 0 && env->speed_of_sound_mps > 0;
}

static void assign_inputs(const double motors[4], const CJModelEnvironment *env)
{
  CJ_Gazebo_Plant_U.pwm1 = motors[0];
  CJ_Gazebo_Plant_U.pwm2 = motors[1];
  CJ_Gazebo_Plant_U.pwm3 = motors[2];
  CJ_Gazebo_Plant_U.pwm4 = motors[3];
  /* 按名称赋值，避免对MATLAB Bus内部排列作未经验证的假设。 */
  memcpy(CJ_Gazebo_Plant_U.environment.gravity_ned_mps2, env->gravity_ned_mps2, 3 * sizeof(double));
  memcpy(CJ_Gazebo_Plant_U.environment.wind_ned_mps, env->wind_ned_mps, 3 * sizeof(double));
  CJ_Gazebo_Plant_U.environment.temperature_K = env->temperature_K;
  CJ_Gazebo_Plant_U.environment.pressure_Pa = env->pressure_Pa;
  CJ_Gazebo_Plant_U.environment.density_kgpm3 = env->density_kgpm3;
  CJ_Gazebo_Plant_U.environment.speed_of_sound_mps = env->speed_of_sound_mps;
  memcpy(CJ_Gazebo_Plant_U.environment.terrain15_m, env->terrain15_m, 15 * sizeof(double));
  memcpy(current_motors, motors, sizeof(current_motors));
  current_environment = *env;
}

static int snapshot(CJModelOutput *out)
{
  if (rtmGetErrorStatus(CJ_Gazebo_Plant_M)) return -3;
  memcpy(&cached, &CJ_Gazebo_Plant_Y, sizeof(cached));
  if (!finite_values((const double *)&cached, 75)) return -4;
  *out = cached;
  return 0;
}

static int inputs_changed(const double motors[4], const CJModelEnvironment *env)
{
  return memcmp(current_motors, motors, sizeof(current_motors)) ||
         memcmp(&current_environment, env, sizeof(*env));
}

static void minor_output(void)
{
  /* ColdStart在MAJOR/10ms分支修改persistent。端点只预览连续量，
   * 不能在实际下一控制未知时提前提交未来离散采样。 */
  const SimTimeStep saved = CJ_Gazebo_Plant_M->Timing.simTimeStep;
  CJ_Gazebo_Plant_M->Timing.simTimeStep = MINOR_TIME_STEP;
  CJ_Gazebo_Plant_output();
  CJ_Gazebo_Plant_M->Timing.simTimeStep = saved;
}

int cj_model_initialize(const CJModelNavInit *nav, const double motors[4],
                        const CJModelEnvironment *env, CJModelOutput *out)
{
  if (initialized || !nav || !out || !valid_inputs(motors, env) ||
      !finite_values((const double *)nav, 16)) return -1;
  double norm = 0;
  for (size_t i = 0; i < 4; ++i) norm += nav->attitude_q_nb[i] * nav->attitude_q_nb[i];
  if (fabs(norm - 1.0) > 1e-8 || fabs(nav->origin_lla[0]) >= 90 ||
      fabs(nav->origin_lla[1]) > 180) return -2;
  /* initialize可能清U，因此所有输入必须在其后、首次output之前设置。 */
  CJ_Gazebo_Plant_initialize();
  initialized = 1;
  memcpy(CJ_Gazebo_Plant_U.nav_init.position_ned_m, nav->position_ned_m, 3 * sizeof(double));
  memcpy(CJ_Gazebo_Plant_U.nav_init.velocity_body_mps, nav->velocity_body_mps, 3 * sizeof(double));
  memcpy(CJ_Gazebo_Plant_U.nav_init.attitude_q_nb, nav->attitude_q_nb, 4 * sizeof(double));
  memcpy(CJ_Gazebo_Plant_U.nav_init.body_rates_rps, nav->body_rates_rps, 3 * sizeof(double));
  memcpy(CJ_Gazebo_Plant_U.nav_init.origin_lla, nav->origin_lla, 3 * sizeof(double));
  assign_inputs(motors, env);
  CJ_Gazebo_Plant_output();
  prepared = 1;
  if (fabs(CJ_Gazebo_Plant_M->Timing.stepSize0 - .001) > 1e-12 ||
      fabs(cj_model_time()) > 1e-12) return -5;
  return snapshot(out);
}

int cj_model_evaluate(const double motors[4], const CJModelEnvironment *env,
                      CJModelOutput *out)
{
  if (!initialized || !out || !valid_inputs(motors, env)) return -1;
  if (prepared && inputs_changed(motors, env)) return -6;
  if (prepared) { *out = cached; return 0; }
  assign_inputs(motors, env);
  minor_output();
  return snapshot(out);
}

int cj_model_prepare(const double motors[4], const CJModelEnvironment *env,
                     CJModelOutput *out)
{
  if (!initialized || !out || !valid_inputs(motors, env)) return -1;
  if (prepared) {
    if (inputs_changed(motors, env)) return -6;
    *out = cached;
    return 0;
  }
  assign_inputs(motors, env);
  CJ_Gazebo_Plant_output();
  prepared = 1;
  return snapshot(out);
}

int cj_model_advance(const double motors[4], const CJModelEnvironment *env,
                     CJModelOutput *out)
{
  const int result = cj_model_prepare(motors, env, out);
  if (result) return result;
  const double start = cj_model_time();
  CJ_Gazebo_Plant_update();
  prepared = 0;
  minor_output();
  if (fabs(cj_model_time() - start - .001) > 1e-10) return -5;
  return snapshot(out);
}
