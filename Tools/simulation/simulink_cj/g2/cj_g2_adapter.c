/* 独立验证适配层；单个进程只承载一个生成模型实例，不是正式平台 ABI。 */
#include "G2_CJ_Plant_Export.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

static int initialized;
static double sample_time;

int cj_g2_initialize(void)
{
    /* 生成 initialize 依赖进程的零初始化，不能当作重复 reset。 */
    if (initialized) return -1;
    G2_CJ_Plant_Export_initialize();
    initialized = 1;
    return rtmGetErrorStatus(G2_CJ_Plant_Export_M) ? -2 : 0;
}

static int execute_step(const double motors[4], const double terrain[15],
                        const double wind_ned[3], ExtY_G2_CJ_Plant_Export_T *output)
{
    if (!initialized || !motors || !terrain || !output) return -1;
    for (size_t i = 0; i < 4; ++i)
        if (!isfinite(motors[i]) || motors[i] < 0 || motors[i] > 1) return -2;
    for (size_t i = 0; i < 15; ++i)
        if (!isfinite(terrain[i])) return -2;
#ifdef CJ_G2_WIND_INPUT
    if (!wind_ned) return -1;
    for (size_t i = 0; i < 3; ++i)
        if (!isfinite(wind_ned[i])) return -2;
    memcpy(G2_CJ_Plant_Export_U.wind_ned, wind_ned, sizeof(G2_CJ_Plant_Export_U.wind_ned));
#else
    (void)wind_ned;
#endif
    G2_CJ_Plant_Export_U.pwm1 = motors[0];
    G2_CJ_Plant_Export_U.pwm2 = motors[1];
    G2_CJ_Plant_Export_U.pwm3 = motors[2];
    G2_CJ_Plant_Export_U.pwm4 = motors[3];
    memcpy(G2_CJ_Plant_Export_U.terrain, terrain, sizeof(G2_CJ_Plant_Export_U.terrain));
#ifdef CJ_G2_SPLIT_OUTPUTS
    G2_CJ_Plant_Export_output();
    sample_time = rtmGetT(G2_CJ_Plant_Export_M);
    /* update 的积分中间步骤会覆盖全局 Y，必须在此保存快照。 */
    *output = G2_CJ_Plant_Export_Y;
    G2_CJ_Plant_Export_update();
#else
    G2_CJ_Plant_Export_step();
    sample_time = rtmGetT(G2_CJ_Plant_Export_M);
    *output = G2_CJ_Plant_Export_Y;
    /* 本份 step-only 产物的返回输出具有 minor-stage 语义，尚非主步快照。 */
#endif
    return rtmGetErrorStatus(G2_CJ_Plant_Export_M) ? -3 : 0;
}

int cj_g2_step(const double motors[4], const double terrain[15],
               ExtY_G2_CJ_Plant_Export_T *output)
{
    const double no_wind[3] = {0.0, 0.0, 0.0};
    return execute_step(motors, terrain, no_wind, output);
}

#ifdef CJ_G2_WIND_INPUT
int cj_g2_step_wind(const double motors[4], const double terrain[15],
                    const double wind_ned[3], ExtY_G2_CJ_Plant_Export_T *output)
{
    return execute_step(motors, terrain, wind_ned, output);
}
#endif

double cj_g2_time(void) { return rtmGetT(G2_CJ_Plant_Export_M); }
double cj_g2_sample_time(void) { return sample_time; }
double cj_g2_step_size(void) { return G2_CJ_Plant_Export_M->Timing.stepSize0; }
size_t cj_g2_output_size(void) { return sizeof(ExtY_G2_CJ_Plant_Export_T); }

void cj_g2_continuous_state(X_G2_CJ_Plant_Export_T *out)
{
    if (out) *out = G2_CJ_Plant_Export_X;
}

void cj_g2_ground_force(double out[6])
{
    memcpy(out, G2_CJ_Plant_Export_B.F1, 3 * sizeof(double));
    memcpy(out + 3, G2_CJ_Plant_Export_B.M1, 3 * sizeof(double));
}

/* 测试夹具：首次计算完成后设置刚体状态，用于已知姿态/速度的接口核验。
 * 不作为运行时初值或调参能力，不改变电机状态、模型代码或参数。 */
int cj_g2_seed_rigid_body(const double q[4], const double pos[3],
                         const double vel[3], const double rate[3])
{
    if (!initialized || G2_CJ_Plant_Export_M->Timing.clockTick0 == 0) return -1;
    memcpy(G2_CJ_Plant_Export_X.Integrator4_CSTATE, q, 4 * sizeof(double));
    memcpy(G2_CJ_Plant_Export_X.Integrator_PosE_CSTATE, pos, 3 * sizeof(double));
    memcpy(G2_CJ_Plant_Export_X.Integrator_VelB_CSTATE, vel, 3 * sizeof(double));
    memcpy(G2_CJ_Plant_Export_X.Integrator_RateB_CSTATE, rate, 3 * sizeof(double));
    return 0;
}
