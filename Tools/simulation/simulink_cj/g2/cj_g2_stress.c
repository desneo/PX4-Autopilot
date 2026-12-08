/* 检查多次延迟环形缓冲区回绕时的内存安全。 */
#include "G2_CJ_Plant_Export.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
extern int cj_g2_initialize(void);
extern int cj_g2_step(const double[4], const double[15], ExtY_G2_CJ_Plant_Export_T *);

int main(void)
{
    double motors[4] = {0};
    double terrain[15] = {10000};
    ExtY_G2_CJ_Plant_Export_T output;
    if (cj_g2_initialize() != 0) return 1;
    for (int i = 0; i < 10000; ++i) {
        /* 对称输入变化，覆盖有信号历史的多次回绕。 */
        for (int j = 0; j < 4; ++j) motors[j] = (i / 500) % 2 ? 0.24 : 0.29;
        if (cj_g2_step(motors, terrain, &output) != 0 ||
            !isfinite(output.state.z_n_m) || !isfinite(output.rpm.RPM1)) return 2;
    }
    puts("10000 步环形缓冲区内存检查通过");
    return 0;
}
