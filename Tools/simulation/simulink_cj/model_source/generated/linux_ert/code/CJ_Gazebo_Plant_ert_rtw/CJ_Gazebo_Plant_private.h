/*
 * File: CJ_Gazebo_Plant_private.h
 *
 * Code generated for Simulink model 'CJ_Gazebo_Plant'.
 *
 * Model version                  : 1.7
 * Simulink Coder version         : 25.2 (R2025b) 28-Jul-2025
 * C/C++ source code generated on : Tue Dec  8 16:39:35 2026
 *
 * Target selection: ert.tlc
 * Embedded hardware selection: Intel->x86-64 (Linux 64)
 * Code generation objectives: Unspecified
 * Validation result: Not run
 */

#ifndef CJ_Gazebo_Plant_private_h_
#define CJ_Gazebo_Plant_private_h_
#include "rtwtypes.h"
#include "CJ_Gazebo_Plant.h"
#include "CJ_Gazebo_Plant_types.h"
#include "rtw_continuous.h"
#include "rtw_solver.h"

/* Private macros used by the generated code to access rtModel */
#ifndef rtmSetFirstInitCond
#define rtmSetFirstInitCond(rtm, val)  ((rtm)->Timing.firstInitCondFlag = (val))
#endif

#ifndef rtmIsFirstInitCond
#define rtmIsFirstInitCond(rtm)        ((rtm)->Timing.firstInitCondFlag)
#endif

#ifndef rtmIsMajorTimeStep
#define rtmIsMajorTimeStep(rtm)        (((rtm)->Timing.simTimeStep) == MAJOR_TIME_STEP)
#endif

#ifndef rtmIsMinorTimeStep
#define rtmIsMinorTimeStep(rtm)        (((rtm)->Timing.simTimeStep) == MINOR_TIME_STEP)
#endif

#ifndef rtmSetTPtr
#define rtmSetTPtr(rtm, val)           ((rtm)->Timing.t = (val))
#endif

extern real_T rt_powd_snf(real_T u0, real_T u1);
extern real_T rt_atan2d_snf(real_T u0, real_T u1);
extern real_T rt_hypotd_snf(real_T u0, real_T u1);
real_T rt_TDelayInterpolate(
  real_T tMinusDelay,                 /* tMinusDelay = currentSimTime - delay */
  real_T tStart,
  real_T *uBuf,
  int_T bufSz,
  int_T *lastIdx,
  int_T oldestIdx,
  int_T newIdx,
  real_T initOutput,
  boolean_T discrete,
  boolean_T minorStepAndTAtLastMajorOutput)
  ;
extern real_T look1_binlcapw(real_T u0, const real_T bp0[], const real_T table[],
  uint32_T maxIndex);
extern real_T look2_binlcapw(real_T u0, real_T u1, const real_T bp0[], const
  real_T bp1[], const real_T table[], const uint32_T maxIndex[], uint32_T stride);
extern uint32_T plook_binca(real_T u, const real_T bp[], uint32_T maxIndex,
  real_T *fraction);
extern real_T intrp3d_la_pw(const uint32_T bpIndex[], const real_T frac[], const
  real_T table[], const uint32_T stride[], const uint32_T maxIndex[]);
extern uint32_T binsearch_u32d(real_T u, const real_T bp[], uint32_T startIndex,
  uint32_T maxIndex);
extern void CJ_Gazebo_Plant_PositiveTrace(real_T rtu_traceDCM, const real_T
  rtu_DCM[9], real_T *rty_1, real_T rty_2[3]);
extern void CJ_Gazebo_Pl_NegativeTrace_Init(DW_NegativeTrace_CJ_Gazebo_Pl_T
  *localDW);
extern void CJ_Gazebo_Plant_NegativeTrace(RT_MODEL_CJ_Gazebo_Plant_T * const
  CJ_Gazebo_Plant_M, const real_T rtu_DCM[9], real_T *rty_1, real_T *rty_2,
  real_T *rty_3, real_T *rty_4, real_T *rty_5, real_T *rty_6, real_T *rty_7,
  real_T *rty_8, real_T *rty_9, real_T *rty_10, real_T *rty_11, real_T *rty_12,
  DW_NegativeTrace_CJ_Gazebo_Pl_T *localDW);
extern void CJ_Gazebo_Plant_IfWarningError(const real_T rtu_dcm[9], uint8_T
  rtp_action, real_T rtp_tolerance);
extern void CJ_Gaz_ColdStartClosedloopSync1(real_T rtu_running_speed, real_T
  rtu_throttle, real_T rtu_time, real_T *rty_rpm,
  DW_ColdStartClosedloopSync1_C_T *localDW);
extern void CJ_Gazebo_Pla_VoltageCorrection(real_T rtu_exponent, real_T
  rtu_voltage, real_T *rty_factor);

/* private model entry point functions */
extern void CJ_Gazebo_Plant_derivatives(void);

#endif                                 /* CJ_Gazebo_Plant_private_h_ */

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
