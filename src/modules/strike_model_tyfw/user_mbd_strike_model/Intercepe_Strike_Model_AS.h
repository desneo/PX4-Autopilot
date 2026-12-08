/*
 * File: Intercepe_Strike_Model_AS.h
 *
 * Code generated for Simulink model 'Intercepe_Strike_Model_AS'.
 *
 * Model version                  : 1.189
 * Simulink Coder version         : 25.2 (R2025b) 28-Jul-2025
 * C/C++ source code generated on : Wed Dec  2 18:45:07 2026
 *
 * Target selection: ert.tlc
 * Embedded hardware selection: ARM Compatible->ARM Cortex
 * Code generation objectives: Unspecified
 * Validation result: Not run
 */

#ifndef Intercepe_Strike_Model_AS_h_
#define Intercepe_Strike_Model_AS_h_
#ifndef Intercepe_Strike_Model_AS_COMMON_INCLUDES_
#define Intercepe_Strike_Model_AS_COMMON_INCLUDES_
#include "rtwtypes.h"
#endif                          /* Intercepe_Strike_Model_AS_COMMON_INCLUDES_ */

#include "Intercepe_Strike_Model_AS_types.h"
#include <string.h>

/* Block states (default storage) for system '<S16>/MATLAB Function1' */
typedef struct {
  real32_T x_prev;                     /* '<S16>/MATLAB Function1' */
  real32_T y_prev;                     /* '<S16>/MATLAB Function1' */
  boolean_T x_prev_not_empty;          /* '<S16>/MATLAB Function1' */
} DW_MATLABFunction1_Intercepe__T;

/* Block signals (default storage) */
typedef struct {
  VehicleCommandBus Merge;             /* '<S1>/Merge' */
  uint8_T guided_state;                /* '<S2>/Chart' */
} B_Intercepe_Strike_Model_AS_T;

/* Block states (default storage) for system '<Root>' */
typedef struct {
  real_T DiscreteTimeIntegrator_DSTATE;/* '<S5>/Discrete-Time Integrator' */
  real_T DiscreteTimeIntegrator_DSTATE_g;/* '<S6>/Discrete-Time Integrator' */
  real_T DiscreteTimeIntegrator_DSTATE_k;/* '<S4>/Discrete-Time Integrator' */
  real_T DiscreteTimeIntegrator_DSTATE_d;/* '<S7>/Discrete-Time Integrator' */
  uint64_T last_timestamp;             /* '<S2>/Chart' */
  real32_T Delay_DSTATE;               /* '<S10>/Delay' */
  real32_T Delay1_DSTATE;              /* '<S10>/Delay1' */
  real32_T Delay_DSTATE_i;             /* '<S9>/Delay' */
  real32_T Delay1_DSTATE_c;            /* '<S9>/Delay1' */
  real32_T time_gate;                  /* '<S2>/Chart' */
  real32_T delta_alt;                  /* '<S2>/Chart' */
  real32_T init_alt;                   /* '<S2>/Chart' */
  real32_T PrevY;                      /* '<S15>/Rate Limiter2' */
  real32_T PrevY_l;                    /* '<S15>/Rate Limiter1' */
  real32_T x_prev;                     /* '<S16>/MATLAB Function4' */
  real32_T y_prev;                     /* '<S16>/MATLAB Function4' */
  real32_T x_prev_b;                   /* '<S12>/MATLAB Function' */
  real32_T y_prev_g;                   /* '<S12>/MATLAB Function' */
  real32_T PrevY_b;                    /* '<S9>/Rate Limiter2' */
  uint16_T temporalCounter_i1;         /* '<S2>/Chart' */
  uint8_T stale_count;                 /* '<S2>/Chart' */
  uint8_T is_active_c3_Intercepe_Strike_M;/* '<S2>/Chart' */
  uint8_T is_c3_Intercepe_Strike_Model_AS;/* '<S2>/Chart' */
  boolean_T start_flag;                /* '<S2>/Chart' */
  boolean_T icLoad;                    /* '<S10>/Delay' */
  boolean_T icLoad_n;                  /* '<S10>/Delay1' */
  boolean_T x_prev_not_empty;          /* '<S16>/MATLAB Function4' */
  boolean_T x_prev_not_empty_a;        /* '<S12>/MATLAB Function' */
  boolean_T icLoad_i;                  /* '<S9>/Delay' */
  boolean_T icLoad_p;                  /* '<S9>/Delay1' */
  DW_MATLABFunction1_Intercepe__T sf_MATLABFunction2;/* '<S16>/MATLAB Function2' */
  DW_MATLABFunction1_Intercepe__T sf_MATLABFunction1_g;/* '<S16>/MATLAB Function1' */
} DW_Intercepe_Strike_Model_AS_T;

/* Invariant block signals (default storage) */
typedef struct {
  const real32_T Transpose[9];         /* '<S14>/Transpose' */
} ConstB_Intercepe_Strike_Model_T;

/* Constant parameters (default storage) */
typedef struct {
  /* Computed Parameter: Constant_Value_l
   * Referenced by: '<S14>/Constant'
   */
  real32_T Constant_Value_l[9];

  /* Expression: single([0;0;9.81])
   * Referenced by: '<S15>/Constant'
   */
  real32_T Constant_Value_f[3];
} ConstP_Intercepe_Strike_Model_T;

/* External inputs (root inport signals with default storage) */
typedef struct {
  SeekerGuidanceBus SeekerData;        /* '<Root>/SeekerData' */
  boolean_T bool_search;               /* '<Root>/bool_search' */
  boolean_T bool_request;              /* '<Root>/bool_request' */
  uint8_T arming_state;                /* '<Root>/arming_state' */
  real32_T current_roll;               /* '<Root>/current_roll' */
  real32_T current_pitch;              /* '<Root>/current_pitch' */
  real32_T current_yaw;                /* '<Root>/current_yaw' */
  real32_T current_vz;                 /* '<Root>/current_vz' */
  real32_T current_posn;               /* '<Root>/current_posn' */
  real32_T current_pose;               /* '<Root>/current_pose' */
  real32_T current_posd;               /* '<Root>/current_posd' */
  real32_T current_thr;                /* '<Root>/current_thr' */
  real32_T current_vel_mag;            /* '<Root>/current_vel_mag' */
  real32_T current_vx;                 /* '<Root>/current_vx' */
  real32_T current_vy;                 /* '<Root>/current_vy' */
  real32_T hover_thr;                  /* '<Root>/hover_thr' */
  real32_T current_p;                  /* '<Root>/current_p' */
  real32_T current_q;                  /* '<Root>/current_q' */
  real32_T current_r;                  /* '<Root>/current_r' */
} ExtU_Intercepe_Strike_Model_A_T;

/* External outputs (root outports fed by signals with default storage) */
typedef struct {
  VehicleCommandBus VehicleCommand;    /* '<Root>/VehicleCommand' */
} ExtY_Intercepe_Strike_Model_A_T;

/* Block signals (default storage) */
extern B_Intercepe_Strike_Model_AS_T Intercepe_Strike_Model_AS_B;

/* Block states (default storage) */
extern DW_Intercepe_Strike_Model_AS_T Intercepe_Strike_Model_AS_DW;

/* External inputs (root inport signals with default storage) */
extern ExtU_Intercepe_Strike_Model_A_T Intercepe_Strike_Model_AS_U;

/* External outputs (root outports fed by signals with default storage) */
extern ExtY_Intercepe_Strike_Model_A_T Intercepe_Strike_Model_AS_Y;

/* External data declarations for dependent source files */
extern const VehicleCommandBus Intercepe_Strike_Model_AS_rtZVe;/* VehicleCommandBus ground */
extern const ConstB_Intercepe_Strike_Model_T Intercepe_Strike_Model_A_ConstB;/* constant block i/o */

/* Constant parameters (default storage) */
extern const ConstP_Intercepe_Strike_Model_T Intercepe_Strike_Model_A_ConstP;

/*
 * Exported Global Parameters
 *
 * Note: Exported global parameters are tunable parameters with an exported
 * global storage class designation.  Code generation will declare the memory for
 * these parameters and exports their symbols.
 *
 */
extern STRIKE_PARAM_t STRIKE_PARAM;    /* Variable: STRIKE_PARAM
                                        * Referenced by:
                                        *   '<S11>/Constant'
                                        *   '<S15>/Thrust factor'
                                        *   '<S16>/cutoff frequency'
                                        * 打击模式控制器参数结构体，支持运行时调参
                                        */

/* Model entry point functions */
extern void Intercepe_Strike_Model_AS_initialize(void);
extern void Intercepe_Strike_Model_AS_step(void);
extern void Intercepe_Strike_Model_AS_terminate(void);

/*-
 * The generated code includes comments that allow you to trace directly
 * back to the appropriate location in the model.  The basic format
 * is <system>/block_name, where system is the system number (uniquely
 * assigned by Simulink) and block_name is the name of the block.
 *
 * Use the MATLAB hilite_system command to trace the generated code back
 * to the model.  For example,
 *
 * hilite_system('<S3>')    - opens system 3
 * hilite_system('<S3>/Kp') - opens and selects block Kp which resides in S3
 *
 * Here is the system hierarchy for this model
 *
 * '<Root>' : 'Intercepe_Strike_Model_AS'
 * '<S1>'   : 'Intercepe_Strike_Model_AS/制导控制'
 * '<S2>'   : 'Intercepe_Strike_Model_AS/制导状态机'
 * '<S3>'   : 'Intercepe_Strike_Model_AS/制导控制/NED Vel to Body Vel'
 * '<S4>'   : 'Intercepe_Strike_Model_AS/制导控制/Subsystem1'
 * '<S5>'   : 'Intercepe_Strike_Model_AS/制导控制/Subsystem2'
 * '<S6>'   : 'Intercepe_Strike_Model_AS/制导控制/Subsystem4'
 * '<S7>'   : 'Intercepe_Strike_Model_AS/制导控制/Subsystem6'
 * '<S8>'   : 'Intercepe_Strike_Model_AS/制导控制/NED Vel to Body Vel/MATLAB Function'
 * '<S9>'   : 'Intercepe_Strike_Model_AS/制导控制/Subsystem1/Takeoff'
 * '<S10>'  : 'Intercepe_Strike_Model_AS/制导控制/Subsystem2/Smooth_Ctl'
 * '<S11>'  : 'Intercepe_Strike_Model_AS/制导控制/Subsystem4/FOV_Constrained_PN'
 * '<S12>'  : 'Intercepe_Strike_Model_AS/制导控制/Subsystem4/Instead of Vc'
 * '<S13>'  : 'Intercepe_Strike_Model_AS/制导控制/Subsystem4/LOS_to_NED_Transform'
 * '<S14>'  : 'Intercepe_Strike_Model_AS/制导控制/Subsystem4/Seeker yaw angle'
 * '<S15>'  : 'Intercepe_Strike_Model_AS/制导控制/Subsystem4/Thrust_Vectoring'
 * '<S16>'  : 'Intercepe_Strike_Model_AS/制导控制/Subsystem4/transform to LOS'
 * '<S17>'  : 'Intercepe_Strike_Model_AS/制导控制/Subsystem4/Instead of Vc/MATLAB Function'
 * '<S18>'  : 'Intercepe_Strike_Model_AS/制导控制/Subsystem4/Seeker yaw angle/MATLAB Function'
 * '<S19>'  : 'Intercepe_Strike_Model_AS/制导控制/Subsystem4/Seeker yaw angle/MATLAB Function1'
 * '<S20>'  : 'Intercepe_Strike_Model_AS/制导控制/Subsystem4/Thrust_Vectoring/MATLAB Function'
 * '<S21>'  : 'Intercepe_Strike_Model_AS/制导控制/Subsystem4/transform to LOS/MATLAB Function1'
 * '<S22>'  : 'Intercepe_Strike_Model_AS/制导控制/Subsystem4/transform to LOS/MATLAB Function2'
 * '<S23>'  : 'Intercepe_Strike_Model_AS/制导控制/Subsystem4/transform to LOS/MATLAB Function4'
 * '<S24>'  : 'Intercepe_Strike_Model_AS/制导状态机/Chart'
 */
#endif                                 /* Intercepe_Strike_Model_AS_h_ */

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
