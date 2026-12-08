#ifndef CJ_GAZEBO_ENVIRONMENT_H
#define CJ_GAZEBO_ENVIRONMENT_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

#define CJ_ENVIRONMENT_MAGIC 0x434a4531u
#define CJ_ENVIRONMENT_VERSION 1u
#define CJ_ENVIRONMENT_BASE_VELOCITY_VALID 1u

/* World 原始环境：向量均为 world ENU，T/P 为 SDFormat 海平面配置值。
 * 气体密度、声速、当地大气及 terrain 由唯一的 Python 环境适配器计算。 */
typedef struct CJWorldEnvironmentSnapshot {
  uint32_t version;
  uint32_t struct_size;
  int64_t environment_time_ns;
  double gravity_enu[3];
  double wind_enu[3];
  double temperature_sea_level_K;
  double pressure_sea_level_Pa;
  double temperature_gradient_K_per_m;
  double latitude_deg;
  double longitude_deg;
  double elevation_m;
  double heading_deg;
} CJWorldEnvironmentSnapshot;

/* env_v1 为显式选择的本机 little-endian 请求；固定 256 B。
 * Python 唯一解码布局：<4IQ3q26d。默认 legacy 请求仍是两个 int64（16 B）。 */
typedef struct CJEnvironmentRequestV1 {
  uint32_t magic;
  uint32_t version;
  uint32_t struct_size;
  uint32_t flags;
  uint64_t seq;
  int64_t start_ns;
  int64_t end_ns;
  int64_t environment_time_ns;
  double base_position_enu[3];
  double base_quaternion_wxyz[4];
  double base_linear_velocity_enu[3];
  double base_angular_velocity_enu[3];
  double gravity_enu[3];
  double wind_enu[3];
  double temperature_sea_level_K;
  double pressure_sea_level_Pa;
  double temperature_gradient_K_per_m;
  double latitude_deg;
  double longitude_deg;
  double elevation_m;
  double heading_deg;
} CJEnvironmentRequestV1;

/* 缓存与现有运动学桥同属一个共享 DSO；返回0表示成功，不阻塞等待其他机。 */
int cj_world_environment_publish(const char *world, const CJWorldEnvironmentSnapshot *snapshot);
int cj_world_environment_copy(const char *world, CJWorldEnvironmentSnapshot *snapshot);
int cj_world_environment_remove(const char *world);
#ifdef __cplusplus
}
#endif
#endif
