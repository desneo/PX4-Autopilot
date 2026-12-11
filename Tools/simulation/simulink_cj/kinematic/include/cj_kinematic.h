#ifndef CJ_KINEMATIC_H
#define CJ_KINEMATIC_H

#include <stddef.h>
#include <stdint.h>

#if defined(__GNUC__)
#define CJ_KINEMATIC_API __attribute__((visibility("default")))
#else
#define CJ_KINEMATIC_API
#endif

#ifdef __cplusplus
extern "C" {
#endif

#define CJ_KINEMATIC_ABI_VERSION 1u
#define CJ_KINEMATIC_NAME_CAPACITY 256u

/* 坐标均为 Gazebo world ENU；p 为根 link 原点，q 为 body→world，顺序 wxyz。
 * v/a 为原点的经典世界线速度/加速度；w/alpha 为世界角速度/角加速度。
 * 这些量不是 DART generalized/spatial acceleration，转换由 backend 完成。 */
typedef struct CJKinematicsState {
  double p[3];
  double q[4];
  double v[3];
  double w[3];
  double a[3];
  double alpha[3];
} CJKinematicsState;

typedef struct CJKinematicsFrame {
  uint32_t abi_version;
  uint32_t struct_size;
  uint64_t seq;
  int64_t start_ns;
  int64_t end_ns;
  CJKinematicsState start;
  CJKinematicsState end;
} CJKinematicsFrame;

/* 两份 state 均从 native DART 读取，不能用命令冒充观测。
 * start 在本步 prescribed 初态写入后、DART forward dynamics 前采样；
 * end 在本步 native 端点约束后采样。actuator_type 使用 DART 原生枚举值。 */
typedef struct CJKinematicsObservation {
  uint32_t abi_version;
  uint32_t struct_size;
  uint64_t seq;
  int64_t start_ns;
  int64_t end_ns;
  uint64_t native_step;
  int32_t actuator_type;
  int32_t is_kinematic;
  CJKinematicsState start;
  CJKinematicsState end;
  /* DART 求解后、native 端点约束前，便于区分真正运动学求解与端点命中。 */
  CJKinematicsState integrated;
} CJKinematicsObservation;

typedef struct CJKinematicsStatus {
  uint32_t abi_version;
  uint32_t struct_size;
  uint64_t submitted_seq;
  uint64_t taken_seq;
  uint64_t observed_seq;
  int32_t has_pending;
  int32_t error_code;
  char root_link[CJ_KINEMATIC_NAME_CAPACITY];
  char error_message[CJ_KINEMATIC_NAME_CAPACITY];
} CJKinematicsStatus;

enum CJKinematicsResult {
  CJ_KINEMATIC_OK = 0,
  CJ_KINEMATIC_NOT_FOUND = 1,
  CJ_KINEMATIC_INVALID_ARGUMENT = 2,
  CJ_KINEMATIC_INVALID_FRAME = 3,
  CJ_KINEMATIC_PENDING = 4,
  CJ_KINEMATIC_TIMING = 5,
  CJ_KINEMATIC_SEQUENCE = 6,
  CJ_KINEMATIC_FAILED = 7
};

/* 所有函数 0 为成功，非 0 为明确错误；不得静态复制 bridge.cc 到多个 DSO。
 * 相同 key/root 重复 register 幂等，换 root 必须先 unregister。
 * 首帧 seq=1，之后严格 +1 且时间连续；每帧只允许一个未消费提交。 */
CJ_KINEMATIC_API int cj_kinematic_register(const char *world, const char *model,
                                          const char *root_link);
CJ_KINEMATIC_API int cj_kinematic_unregister(const char *world, const char *model);
/* reset 只用于显式 world reset/重建：清帧/观测/错误及序列，保留登记。
 * 普通暂停与恢复不调用 reset，保持 seq 连续。reset 后首帧 seq=1。 */
CJ_KINEMATIC_API int cj_kinematic_reset(const char *world, const char *model);
CJ_KINEMATIC_API int cj_kinematic_submit(const char *world, const char *model,
                                        const CJKinematicsFrame *frame);
CJ_KINEMATIC_API int cj_kinematic_copy_pending(const char *world, const char *model,
                                              CJKinematicsFrame *frame);
/* 精确匹配 [start_ns,end_ns] 后原子消费；错时不消费帧。 */
CJ_KINEMATIC_API int cj_kinematic_take(const char *world, const char *model,
                                      int64_t start_ns, int64_t end_ns,
                                      CJKinematicsFrame *frame);
CJ_KINEMATIC_API int cj_kinematic_observe(const char *world, const char *model,
                                         const CJKinematicsObservation *observation);
/* 返回最新观测，重复读取幂等；调用方用 seq 判断是否为本步新值。 */
CJ_KINEMATIC_API int cj_kinematic_copy_observed(const char *world, const char *model,
                                               CJKinematicsObservation *observation);
CJ_KINEMATIC_API int cj_kinematic_status(const char *world, const char *model,
                                        CJKinematicsStatus *status);
/* backend fail-closed 的可观测错误；reset 前拒绝后续 submit/take。 */
CJ_KINEMATIC_API int cj_kinematic_fail(const char *world, const char *model,
                                      int code, const char *message);
CJ_KINEMATIC_API uint32_t cj_kinematic_abi_version(void);
CJ_KINEMATIC_API uint64_t cj_kinematic_generation(void);

#ifdef __cplusplus
}
#endif
#endif
