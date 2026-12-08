/*
 * File: Intercepe_Strike_Model_AS.c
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

#include "Intercepe_Strike_Model_AS.h"
#include "rtwtypes.h"
#include "Intercepe_Strike_Model_AS_private.h"
#include <math.h>
#include "Intercepe_Strike_Model_AS_types.h"
#include <string.h>

/* Named constants for Chart: '<S2>/Chart' */
#define Intercepe_St_IN_NO_ACTIVE_CHILD ((uint8_T)0U)
#define Intercepe_Strike_Mode_IN_SMOOTH ((uint8_T)3U)
#define Intercepe_Strike_Mode_IN_STRIKE ((uint8_T)4U)
#define Intercepe_Strike_Model_IN_Ready ((uint8_T)2U)
#define Intercepe_Strike_Model__IN_IDLE ((uint8_T)1U)

/* Exported block parameters */
STRIKE_PARAM_t STRIKE_PARAM = {
  0.2F,
  0.1F,
  0.2F,
  0.1F,
  5.0F,
  0.0F,
  0.5F,
  3.0F,
  0.0F,
  0.0F
} ;                                    /* Variable: STRIKE_PARAM
                                        * Referenced by:
                                        *   '<S11>/Constant'
                                        *   '<S15>/Thrust factor'
                                        *   '<S16>/cutoff frequency'
                                        * 打击模式控制器参数结构体，支持运行时调参
                                        */

/* Block signals (default storage) */
B_Intercepe_Strike_Model_AS_T Intercepe_Strike_Model_AS_B;

/* Block states (default storage) */
DW_Intercepe_Strike_Model_AS_T Intercepe_Strike_Model_AS_DW;

/* External inputs (root inport signals with default storage) */
ExtU_Intercepe_Strike_Model_A_T Intercepe_Strike_Model_AS_U;

/* External outputs (root outports fed by signals with default storage) */
ExtY_Intercepe_Strike_Model_A_T Intercepe_Strike_Model_AS_Y;
const VehicleCommandBus Intercepe_Strike_Model_AS_rtZVe = { 0ULL,/* timestamp */
  0U,                                  /* command */
  0.0F,                                /* param1 */
  0.0F,                                /* param2 */
  0.0F,                                /* param3 */
  0.0F,                                /* param4 */
  0.0F,                                /* param5 */
  0.0F,                                /* param6 */
  0.0F,                                /* param7 */
  false                                /* cmd_valid */
};

/*
 * Output and update for atomic system:
 *    '<S3>/MATLAB Function'
 *    '<S14>/MATLAB Function'
 */
void Intercepe_Strike_MATLABFunction(real32_T rtu_angles_rad, real32_T
  rtu_angles_rad_k, real32_T rtu_angles_rad_j, real32_T rty_DCM[9])
{
  real32_T c1;
  real32_T c2;
  real32_T c3;
  real32_T s1;
  real32_T s2;
  real32_T s3;
  real32_T tmp;

  /* SignalConversion generated from: '<S8>/ SFunction ' */
  c1 = cosf(rtu_angles_rad);
  s1 = sinf(rtu_angles_rad);
  c2 = cosf(rtu_angles_rad_k);
  s2 = sinf(rtu_angles_rad_k);
  c3 = cosf(rtu_angles_rad_j);
  s3 = sinf(rtu_angles_rad_j);
  rty_DCM[0] = c2 * c1;
  rty_DCM[3] = c2 * s1;
  rty_DCM[6] = -s2;
  tmp = s3 * s2;
  rty_DCM[1] = tmp * c1 - c3 * s1;
  rty_DCM[4] = tmp * s1 + c3 * c1;
  rty_DCM[7] = s3 * c2;
  tmp = c3 * s2;
  rty_DCM[2] = tmp * c1 + s3 * s1;
  rty_DCM[5] = tmp * s1 - s3 * c1;
  rty_DCM[8] = c3 * c2;
}

/*
 * System initialize for atomic system:
 *    '<S16>/MATLAB Function1'
 *    '<S16>/MATLAB Function2'
 */
void Intercepe__MATLABFunction1_Init(DW_MATLABFunction1_Intercepe__T *localDW)
{
  localDW->x_prev_not_empty = false;
}

/*
 * Output and update for atomic system:
 *    '<S16>/MATLAB Function1'
 *    '<S16>/MATLAB Function2'
 */
void Intercepe_Strik_MATLABFunction1(real32_T rtu_u, real32_T rtu_fc, real32_T
  rtu_Ts, real32_T *rty_y, DW_MATLABFunction1_Intercepe__T *localDW)
{
  real32_T C;
  real32_T tmp;
  C = rtu_fc;
  if (!localDW->x_prev_not_empty) {
    localDW->x_prev = rtu_u;
    localDW->x_prev_not_empty = true;
    localDW->y_prev = rtu_u;
  }

  if (rtu_fc < 0.1F) {
    C = 0.1F;
  }

  C = 6.28318548F * C * rtu_Ts;
  tmp = C / (C + 2.0F);
  *rty_y = (tmp * rtu_u + tmp * localDW->x_prev) - (C - 2.0F) / (C + 2.0F) *
    localDW->y_prev;
  localDW->x_prev = rtu_u;
  localDW->y_prev = *rty_y;
}

/* Model step function */
void Intercepe_Strike_Model_AS_step(void)
{
  real_T tmp;
  int32_T i;
  int32_T rtb_DCM_tmp;
  int32_T rtb_DCM_tmp_0;
  int32_T rtb_MatrixMultiply1_tmp;
  int32_T tmp_1;
  real32_T rtb_DCM[9];
  real32_T rtb_DCM_0[9];
  real32_T rtb_DCM_c[9];
  real32_T rtb_DCM_j[9];
  real32_T rtb_MatrixMultiply1[9];
  real32_T rtb_D2R[3];
  real32_T c2;
  real32_T c3;
  real32_T rtb_DCM_1;
  real32_T rtb_DCM_2;
  real32_T rtb_DCM_c_0;
  real32_T s2;
  real32_T s3;
  uint32_T tmp_0;
  boolean_T seeker_data_valid;

  /* MATLAB Function: '<S3>/MATLAB Function' incorporates:
   *  Inport: '<Root>/current_pitch'
   *  Inport: '<Root>/current_roll'
   *  Inport: '<Root>/current_yaw'
   */
  Intercepe_Strike_MATLABFunction(Intercepe_Strike_Model_AS_U.current_yaw,
    Intercepe_Strike_Model_AS_U.current_pitch,
    Intercepe_Strike_Model_AS_U.current_roll, rtb_DCM_j);

  /* Chart: '<S2>/Chart' incorporates:
   *  BusCreator generated from: '<S2>/Chart'
   *  Inport: '<Root>/SeekerData'
   *  Inport: '<Root>/arming_state'
   *  Inport: '<Root>/bool_request'
   *  Inport: '<Root>/current_posd'
   *  Inport: '<Root>/current_roll'
   */
  if (Intercepe_Strike_Model_AS_DW.temporalCounter_i1 < 511) {
    Intercepe_Strike_Model_AS_DW.temporalCounter_i1++;
  }

  if (Intercepe_Strike_Model_AS_DW.is_active_c3_Intercepe_Strike_M == 0) {
    Intercepe_Strike_Model_AS_DW.is_active_c3_Intercepe_Strike_M = 1U;
    Intercepe_Strike_Model_AS_DW.is_c3_Intercepe_Strike_Model_AS =
      Intercepe_Strike_Model__IN_IDLE;
    seeker_data_valid = ((Intercepe_Strike_Model_AS_B.guided_state != 6) &&
                         Intercepe_Strike_Model_AS_DW.start_flag);
    Intercepe_Strike_Model_AS_B.guided_state = 1U;
  } else {
    switch (Intercepe_Strike_Model_AS_DW.is_c3_Intercepe_Strike_Model_AS) {
     case Intercepe_Strike_Model__IN_IDLE:
      if (Intercepe_Strike_Model_AS_U.arming_state == 2) {
        Intercepe_Strike_Model_AS_DW.is_c3_Intercepe_Strike_Model_AS =
          Intercepe_Strike_Model_IN_Ready;
        Intercepe_Strike_Model_AS_B.guided_state = 9U;
        seeker_data_valid = true;
        Intercepe_Strike_Model_AS_DW.delta_alt = 0.0F;
        Intercepe_Strike_Model_AS_DW.init_alt =
          Intercepe_Strike_Model_AS_U.current_posd;
      } else {
        seeker_data_valid = false;
        Intercepe_Strike_Model_AS_DW.start_flag = true;
      }
      break;

     case Intercepe_Strike_Model_IN_Ready:
      if (Intercepe_Strike_Model_AS_U.bool_request &&
          (Intercepe_Strike_Model_AS_U.arming_state == 2) &&
          ((Intercepe_Strike_Model_AS_U.SeekerData.workStatus & 1U) != 0U) &&
          (fabsf(Intercepe_Strike_Model_AS_DW.delta_alt) >= 10.0F)) {
        Intercepe_Strike_Model_AS_DW.is_c3_Intercepe_Strike_Model_AS =
          Intercepe_Strike_Mode_IN_STRIKE;
        Intercepe_Strike_Model_AS_DW.last_timestamp =
          Intercepe_Strike_Model_AS_U.SeekerData.timestamp;
        Intercepe_Strike_Model_AS_DW.time_gate = 0.0F;
        Intercepe_Strike_Model_AS_B.guided_state = 5U;
        seeker_data_valid = true;
      } else {
        seeker_data_valid = false;
        Intercepe_Strike_Model_AS_DW.delta_alt =
          Intercepe_Strike_Model_AS_U.current_posd -
          Intercepe_Strike_Model_AS_DW.init_alt;
        if ((Intercepe_Strike_Model_AS_U.arming_state == 2) &&
            ((Intercepe_Strike_Model_AS_U.SeekerData.workStatus & 1U) != 0U)) {
          if (fabsf(Intercepe_Strike_Model_AS_DW.delta_alt) >= 10.0F) {
            Intercepe_Strike_Model_AS_B.guided_state = 100U;
          } else {
            Intercepe_Strike_Model_AS_B.guided_state = 9U;
          }
        } else {
          Intercepe_Strike_Model_AS_B.guided_state = 9U;
        }
      }
      break;

     case Intercepe_Strike_Mode_IN_SMOOTH:
      if ((fabsf(Intercepe_Strike_Model_AS_U.current_roll) < 0.0872664601F) &&
          (fabsf(Intercepe_Strike_Model_AS_U.current_pitch) < 0.0872664601F) &&
          (fabsf(Intercepe_Strike_Model_AS_U.current_vz) < 0.5F)) {
        seeker_data_valid = true;
      } else {
        seeker_data_valid = (Intercepe_Strike_Model_AS_DW.temporalCounter_i1 >=
                             300);
      }

      if (seeker_data_valid) {
        Intercepe_Strike_Model_AS_DW.is_c3_Intercepe_Strike_Model_AS =
          Intercepe_Strike_Model__IN_IDLE;
        seeker_data_valid = ((Intercepe_Strike_Model_AS_B.guided_state != 6) &&
                             Intercepe_Strike_Model_AS_DW.start_flag);
        Intercepe_Strike_Model_AS_B.guided_state = 1U;
      } else {
        seeker_data_valid = false;
      }
      break;

     default:
      /* case IN_STRIKE: */
      if ((!Intercepe_Strike_Model_AS_U.bool_request) ||
          (Intercepe_Strike_Model_AS_DW.time_gate >= 0.5F)) {
        Intercepe_Strike_Model_AS_DW.temporalCounter_i1 = 0U;
        Intercepe_Strike_Model_AS_DW.is_c3_Intercepe_Strike_Model_AS =
          Intercepe_Strike_Mode_IN_SMOOTH;
        Intercepe_Strike_Model_AS_B.guided_state = 6U;
        seeker_data_valid = true;
      } else {
        if ((Intercepe_Strike_Model_AS_U.SeekerData.timestamp !=
             Intercepe_Strike_Model_AS_DW.last_timestamp) &&
            (Intercepe_Strike_Model_AS_U.SeekerData.timestamp > 0ULL)) {
          Intercepe_Strike_Model_AS_DW.last_timestamp =
            Intercepe_Strike_Model_AS_U.SeekerData.timestamp;
          Intercepe_Strike_Model_AS_DW.stale_count = 0U;
          seeker_data_valid = true;
        } else {
          tmp_0 = Intercepe_Strike_Model_AS_DW.stale_count + 1U;
          if (Intercepe_Strike_Model_AS_DW.stale_count + 1U > 255U) {
            tmp_0 = 255U;
          }

          Intercepe_Strike_Model_AS_DW.stale_count = (uint8_T)tmp_0;
          seeker_data_valid = (Intercepe_Strike_Model_AS_DW.stale_count < 4);
        }

        if ((!seeker_data_valid) ||
            (((Intercepe_Strike_Model_AS_U.SeekerData.workStatus & 1U) == 0U) ||
             (Intercepe_Strike_Model_AS_U.SeekerData.selfCheckResult != 1))) {
          Intercepe_Strike_Model_AS_DW.time_gate += 0.01F;
        } else {
          Intercepe_Strike_Model_AS_DW.time_gate = 0.0F;
        }

        seeker_data_valid = false;
      }
      break;
    }
  }

  /* End of Chart: '<S2>/Chart' */

  /* SwitchCase: '<S1>/Switch Case' */
  switch (Intercepe_Strike_Model_AS_B.guided_state) {
   case 1:
    /* Outputs for IfAction SubSystem: '<S1>/Subsystem6' incorporates:
     *  ActionPort: '<S7>/Action Port'
     */
    /* DataTypeConversion: '<S7>/Data Type Conversion' incorporates:
     *  DiscreteIntegrator: '<S7>/Discrete-Time Integrator'
     */
    tmp = fmod(floor
               (Intercepe_Strike_Model_AS_DW.DiscreteTimeIntegrator_DSTATE_d),
               1.8446744073709552E+19);

    /* BusAssignment: '<S7>/Bus Assignment' incorporates:
     *  Constant: '<S7>/Constant4'
     *  Constant: '<S7>/Constant5'
     *  Constant: '<S7>/Constant6'
     *  Constant: '<S7>/Constant7'
     *  Constant: '<S7>/Constant8'
     *  Constant: '<S7>/Constant9'
     *  Constant: '<S7>/NAVIGATION_STATE_AUTO_LOITER'
     *  Constant: '<S7>/VEHICLE_CMD_SET_NAV_STATE'
     *  DataTypeConversion: '<S7>/Data Type Conversion'
     *  Merge: '<S1>/Merge'
     */
    Intercepe_Strike_Model_AS_B.Merge.timestamp = tmp < 0.0 ? (uint64_T)
      -(int64_T)(uint64_T)-tmp : (uint64_T)tmp;
    Intercepe_Strike_Model_AS_B.Merge.command = 100001U;
    Intercepe_Strike_Model_AS_B.Merge.param1 = 4.0F;
    Intercepe_Strike_Model_AS_B.Merge.param2 = 0.0F;
    Intercepe_Strike_Model_AS_B.Merge.param3 = 0.0F;
    Intercepe_Strike_Model_AS_B.Merge.param4 = 0.0F;
    Intercepe_Strike_Model_AS_B.Merge.param5 = 0.0F;
    Intercepe_Strike_Model_AS_B.Merge.param6 = 0.0F;
    Intercepe_Strike_Model_AS_B.Merge.param7 = 0.0F;
    Intercepe_Strike_Model_AS_B.Merge.cmd_valid = seeker_data_valid;

    /* Update for DiscreteIntegrator: '<S7>/Discrete-Time Integrator' incorporates:
     *  Constant: '<S7>/Constant1'
     */
    Intercepe_Strike_Model_AS_DW.DiscreteTimeIntegrator_DSTATE_d += 10000.0;

    /* End of Outputs for SubSystem: '<S1>/Subsystem6' */
    break;

   case 7:
    /* Outputs for IfAction SubSystem: '<S1>/Subsystem1' incorporates:
     *  ActionPort: '<S4>/Action Port'
     */
    /* Delay: '<S9>/Delay' incorporates:
     *  Inport: '<Root>/current_roll'
     */
    if (Intercepe_Strike_Model_AS_DW.icLoad_i) {
      Intercepe_Strike_Model_AS_DW.Delay_DSTATE_i =
        Intercepe_Strike_Model_AS_U.current_roll;
    }

    /* Delay: '<S9>/Delay1' incorporates:
     *  Inport: '<Root>/current_pitch'
     */
    if (Intercepe_Strike_Model_AS_DW.icLoad_p) {
      Intercepe_Strike_Model_AS_DW.Delay1_DSTATE_c =
        Intercepe_Strike_Model_AS_U.current_pitch;
    }

    /* RateLimiter: '<S9>/Rate Limiter2' incorporates:
     *  Constant: '<S9>/Constant'
     */
    if (0.4F - Intercepe_Strike_Model_AS_DW.PrevY_b > 0.008F) {
      /* RateLimiter: '<S9>/Rate Limiter2' */
      Intercepe_Strike_Model_AS_DW.PrevY_b += 0.008F;
    } else if (0.4F - Intercepe_Strike_Model_AS_DW.PrevY_b < -0.008F) {
      /* RateLimiter: '<S9>/Rate Limiter2' */
      Intercepe_Strike_Model_AS_DW.PrevY_b -= 0.008F;
    } else {
      /* RateLimiter: '<S9>/Rate Limiter2' */
      Intercepe_Strike_Model_AS_DW.PrevY_b = 0.4F;
    }

    /* End of RateLimiter: '<S9>/Rate Limiter2' */

    /* DataTypeConversion: '<S4>/Data Type Conversion' incorporates:
     *  DiscreteIntegrator: '<S4>/Discrete-Time Integrator'
     */
    tmp = fmod(floor
               (Intercepe_Strike_Model_AS_DW.DiscreteTimeIntegrator_DSTATE_k),
               1.8446744073709552E+19);

    /* BusAssignment: '<S4>/Bus Assignment' incorporates:
     *  Constant: '<S4>/NAVIGATION_STATE_OFFBOARD'
     *  Constant: '<S4>/VEHICLE_CMD_SET_NAV_STATE'
     *  Constant: '<S4>/pass1'
     *  Constant: '<S4>/pass2'
     *  DataTypeConversion: '<S4>/Data Type Conversion'
     *  Delay: '<S9>/Delay'
     *  Delay: '<S9>/Delay1'
     *  Inport: '<Root>/current_yaw'
     *  Merge: '<S1>/Merge'
     */
    Intercepe_Strike_Model_AS_B.Merge.timestamp = tmp < 0.0 ? (uint64_T)
      -(int64_T)(uint64_T)-tmp : (uint64_T)tmp;
    Intercepe_Strike_Model_AS_B.Merge.command = 100001U;
    Intercepe_Strike_Model_AS_B.Merge.param1 = 12.0F;
    Intercepe_Strike_Model_AS_B.Merge.param2 =
      Intercepe_Strike_Model_AS_DW.Delay_DSTATE_i;
    Intercepe_Strike_Model_AS_B.Merge.param3 =
      Intercepe_Strike_Model_AS_DW.Delay1_DSTATE_c;
    Intercepe_Strike_Model_AS_B.Merge.param4 =
      Intercepe_Strike_Model_AS_U.current_yaw;
    Intercepe_Strike_Model_AS_B.Merge.param5 =
      Intercepe_Strike_Model_AS_DW.PrevY_b;
    Intercepe_Strike_Model_AS_B.Merge.param6 = 0.0F;
    Intercepe_Strike_Model_AS_B.Merge.param7 = 0.0F;
    Intercepe_Strike_Model_AS_B.Merge.cmd_valid = seeker_data_valid;

    /* Update for DiscreteIntegrator: '<S4>/Discrete-Time Integrator' incorporates:
     *  Constant: '<S4>/Constant1'
     */
    Intercepe_Strike_Model_AS_DW.DiscreteTimeIntegrator_DSTATE_k += 10000.0;

    /* Update for Delay: '<S9>/Delay' */
    Intercepe_Strike_Model_AS_DW.icLoad_i = false;

    /* Update for Delay: '<S9>/Delay1' */
    Intercepe_Strike_Model_AS_DW.icLoad_p = false;

    /* End of Outputs for SubSystem: '<S1>/Subsystem1' */
    break;

   case 5:
    /* Outputs for IfAction SubSystem: '<S1>/Subsystem4' incorporates:
     *  ActionPort: '<S6>/Action Port'
     */
    /* MATLAB Function: '<S14>/MATLAB Function' incorporates:
     *  Inport: '<Root>/current_pitch'
     *  Inport: '<Root>/current_roll'
     *  Inport: '<Root>/current_yaw'
     */
    Intercepe_Strike_MATLABFunction(Intercepe_Strike_Model_AS_U.current_yaw,
      Intercepe_Strike_Model_AS_U.current_pitch,
      Intercepe_Strike_Model_AS_U.current_roll, rtb_MatrixMultiply1);

    /* Gain: '<S14>/D2R' incorporates:
     *  Inport: '<Root>/SeekerData'
     */
    rtb_D2R[1] = 0.0174532924F *
      Intercepe_Strike_Model_AS_U.SeekerData.frameAnglePitch;
    rtb_D2R[2] = 0.0174532924F *
      Intercepe_Strike_Model_AS_U.SeekerData.frameAngleYaw;

    /* MATLAB Function: '<S14>/MATLAB Function1' */
    c2 = cosf(rtb_D2R[1]);
    s2 = sinf(rtb_D2R[1]);
    c3 = cosf(rtb_D2R[2]);
    s3 = sinf(rtb_D2R[2]);
    rtb_DCM[0] = c3 * c2;
    rtb_DCM[3] = s3;
    rtb_DCM[6] = -c3 * s2;
    rtb_DCM[1] = -s3 * c2;
    rtb_DCM[4] = c3;
    rtb_DCM[7] = s3 * s2;
    rtb_DCM[2] = s2;
    rtb_DCM[5] = 0.0F;
    rtb_DCM[8] = c2;

    /* End of Outputs for SubSystem: '<S1>/Subsystem4' */

    /* SignalConversion generated from: '<S3>/MatrixMultiply' incorporates:
     *  Inport: '<Root>/current_vx'
     *  Inport: '<Root>/current_vy'
     *  Inport: '<Root>/current_vz'
     */
    rtb_D2R[0] = Intercepe_Strike_Model_AS_U.current_vx;
    rtb_D2R[1] = Intercepe_Strike_Model_AS_U.current_vy;
    rtb_D2R[2] = Intercepe_Strike_Model_AS_U.current_vz;

    /* Product: '<S3>/MatrixMultiply' */
    c3 = 0.0F;
    s3 = 0.0F;
    rtb_DCM_c_0 = 0.0F;

    /* Outputs for IfAction SubSystem: '<S1>/Subsystem4' incorporates:
     *  ActionPort: '<S6>/Action Port'
     */
    for (i = 0; i < 3; i++) {
      /* Product: '<S14>/MatrixMultiply2' incorporates:
       *  Math: '<S14>/Transpose'
       *  Product: '<S3>/MatrixMultiply'
       */
      s2 = 0.0F;
      rtb_DCM_1 = 0.0F;
      rtb_DCM_2 = 0.0F;
      for (rtb_DCM_tmp_0 = 0; rtb_DCM_tmp_0 < 3; rtb_DCM_tmp_0++) {
        c2 = Intercepe_Strike_Model_A_ConstB.Transpose[3 * i + rtb_DCM_tmp_0];
        s2 += rtb_DCM[3 * rtb_DCM_tmp_0] * c2;
        rtb_DCM_1 += rtb_DCM[3 * rtb_DCM_tmp_0 + 1] * c2;
        rtb_DCM_2 += rtb_DCM[3 * rtb_DCM_tmp_0 + 2] * c2;
      }

      rtb_DCM_tmp_0 = 3 * i + 2;
      rtb_DCM_0[rtb_DCM_tmp_0] = rtb_DCM_2;
      rtb_DCM_tmp = 3 * i + 1;
      rtb_DCM_0[rtb_DCM_tmp] = rtb_DCM_1;
      rtb_DCM_0[3 * i] = s2;

      /* End of Product: '<S14>/MatrixMultiply2' */

      /* Product: '<S3>/MatrixMultiply' */
      c2 = rtb_D2R[i];
      c3 += rtb_DCM_j[3 * i] * c2;
      s3 += rtb_DCM_j[rtb_DCM_tmp] * c2;
      rtb_DCM_c_0 += rtb_DCM_j[rtb_DCM_tmp_0] * c2;
    }

    /* End of Outputs for SubSystem: '<S1>/Subsystem4' */

    /* Product: '<S3>/MatrixMultiply' */
    rtb_D2R[2] = rtb_DCM_c_0;
    rtb_D2R[1] = s3;
    rtb_D2R[0] = c3;

    /* Outputs for IfAction SubSystem: '<S1>/Subsystem4' incorporates:
     *  ActionPort: '<S6>/Action Port'
     */
    /* Product: '<S12>/MatrixMultiply' */
    c2 = 0.0F;
    for (i = 0; i < 3; i++) {
      c2 += rtb_DCM_0[3 * i] * rtb_D2R[i];
    }

    /* MATLAB Function: '<S12>/MATLAB Function' incorporates:
     *  Product: '<S12>/MatrixMultiply'
     */
    if (!Intercepe_Strike_Model_AS_DW.x_prev_not_empty_a) {
      Intercepe_Strike_Model_AS_DW.x_prev_b = c2;
      Intercepe_Strike_Model_AS_DW.x_prev_not_empty_a = true;
      Intercepe_Strike_Model_AS_DW.y_prev_g = c2;
    }

    Intercepe_Strike_Model_AS_DW.y_prev_g = (0.0591174F * c2 + 0.0591174F *
      Intercepe_Strike_Model_AS_DW.x_prev_b) - -0.881765187F *
      Intercepe_Strike_Model_AS_DW.y_prev_g;
    Intercepe_Strike_Model_AS_DW.x_prev_b = c2;

    /* End of MATLAB Function: '<S12>/MATLAB Function' */

    /* Saturate: '<S12>/Saturation' */
    if (Intercepe_Strike_Model_AS_DW.y_prev_g > 80.0F) {
      s2 = 80.0F;
    } else if (Intercepe_Strike_Model_AS_DW.y_prev_g < 3.0F) {
      s2 = 3.0F;
    } else {
      s2 = Intercepe_Strike_Model_AS_DW.y_prev_g;
    }

    /* End of Saturate: '<S12>/Saturation' */
    for (i = 0; i < 3; i++) {
      /* Math: '<S14>/Transpose2' incorporates:
       *  Math: '<S13>/Transpose1'
       *  Product: '<S14>/MatrixMultiply1'
       */
      rtb_DCM_j[3 * i] = rtb_MatrixMultiply1[i];
      rtb_DCM_j[3 * i + 1] = rtb_MatrixMultiply1[i + 3];
      rtb_DCM_j[3 * i + 2] = rtb_MatrixMultiply1[i + 6];
    }

    for (i = 0; i < 3; i++) {
      /* Math: '<S14>/Transpose1' incorporates:
       *  Math: '<S13>/Transpose'
       */
      rtb_MatrixMultiply1[3 * i] = rtb_DCM[i];

      /* Product: '<S14>/MatrixMultiply' incorporates:
       *  Math: '<S14>/Transpose1'
       */
      rtb_DCM_tmp = 3 * i + 1;

      /* Math: '<S14>/Transpose1' incorporates:
       *  Math: '<S13>/Transpose'
       */
      rtb_MatrixMultiply1[rtb_DCM_tmp] = rtb_DCM[i + 3];

      /* Product: '<S14>/MatrixMultiply' incorporates:
       *  Math: '<S14>/Transpose1'
       */
      rtb_MatrixMultiply1_tmp = 3 * i + 2;

      /* Math: '<S14>/Transpose1' incorporates:
       *  Math: '<S13>/Transpose'
       */
      rtb_MatrixMultiply1[rtb_MatrixMultiply1_tmp] = rtb_DCM[i + 6];

      /* Product: '<S14>/MatrixMultiply' incorporates:
       *  Constant: '<S14>/Constant'
       *  Math: '<S14>/Transpose2'
       */
      c3 = 0.0F;
      s3 = 0.0F;
      rtb_DCM_c_0 = 0.0F;
      for (rtb_DCM_tmp_0 = 0; rtb_DCM_tmp_0 < 3; rtb_DCM_tmp_0++) {
        /* Product: '<S14>/MatrixMultiply1' incorporates:
         *  Constant: '<S14>/Constant'
         */
        tmp_1 = 3 * i + rtb_DCM_tmp_0;
        c2 = Intercepe_Strike_Model_A_ConstP.Constant_Value_l[tmp_1];
        c3 += rtb_DCM_j[3 * rtb_DCM_tmp_0] * c2;
        s3 += rtb_DCM_j[3 * rtb_DCM_tmp_0 + 1] * c2;
        rtb_DCM_c_0 += rtb_DCM_j[3 * rtb_DCM_tmp_0 + 2] * c2;

        /* Product: '<S14>/MatrixMultiply1' incorporates:
         *  Constant: '<S14>/Constant'
         *  Math: '<S14>/Transpose2'
         */
        rtb_DCM_c[tmp_1] = 0.0F;
      }

      rtb_DCM_0[rtb_MatrixMultiply1_tmp] = rtb_DCM_c_0;
      rtb_DCM_0[rtb_DCM_tmp] = s3;
      rtb_DCM_0[3 * i] = c3;
    }

    /* Product: '<S14>/MatrixMultiply1' incorporates:
     *  Math: '<S14>/Transpose1'
     */
    for (i = 0; i < 3; i++) {
      c3 = rtb_DCM_c[3 * i];
      rtb_DCM_tmp = 3 * i + 1;
      s3 = rtb_DCM_c[rtb_DCM_tmp];
      rtb_MatrixMultiply1_tmp = 3 * i + 2;
      rtb_DCM_c_0 = rtb_DCM_c[rtb_MatrixMultiply1_tmp];
      for (rtb_DCM_tmp_0 = 0; rtb_DCM_tmp_0 < 3; rtb_DCM_tmp_0++) {
        c2 = rtb_MatrixMultiply1[3 * i + rtb_DCM_tmp_0];
        c3 += rtb_DCM_0[3 * rtb_DCM_tmp_0] * c2;
        s3 += rtb_DCM_0[3 * rtb_DCM_tmp_0 + 1] * c2;
        rtb_DCM_c_0 += rtb_DCM_0[3 * rtb_DCM_tmp_0 + 2] * c2;
      }

      rtb_DCM_c[rtb_MatrixMultiply1_tmp] = rtb_DCM_c_0;
      rtb_DCM_c[rtb_DCM_tmp] = s3;
      rtb_DCM_c[3 * i] = c3;
    }

    /* Trigonometry: '<S14>/Trigonometric Function' incorporates:
     *  Selector: '<S14>/Selector2'
     *  UnaryMinus: '<S14>/Unary Minus'
     */
    if (-rtb_DCM_c[2] > 1.0F) {
      c2 = 1.0F;
    } else if (-rtb_DCM_c[2] < -1.0F) {
      c2 = -1.0F;
    } else {
      c2 = -rtb_DCM_c[2];
    }

    /* Product: '<S16>/Product' incorporates:
     *  Gain: '<S16>/D2R1'
     *  Inport: '<Root>/SeekerData'
     *  Trigonometry: '<S14>/Trigonometric Function'
     *  Trigonometry: '<S16>/Cos2'
     */
    c2 = 0.0174532924F * Intercepe_Strike_Model_AS_U.SeekerData.losRateYaw *
      cosf(asinf(c2));

    /* MATLAB Function: '<S16>/MATLAB Function4' incorporates:
     *  Constant: '<S16>/DYT frequency'
     *  Constant: '<S16>/cutoff frequency'
     */
    c3 = STRIKE_PARAM.STRIKE_LOWPASS_HZ;
    if (!Intercepe_Strike_Model_AS_DW.x_prev_not_empty) {
      Intercepe_Strike_Model_AS_DW.x_prev = c2;
      Intercepe_Strike_Model_AS_DW.x_prev_not_empty = true;
      Intercepe_Strike_Model_AS_DW.y_prev = c2;
    }

    if (STRIKE_PARAM.STRIKE_LOWPASS_HZ < 0.1F) {
      c3 = 0.1F;
    }

    c3 = 6.28318548F * c3 * 0.02F;
    s3 = c3 / (c3 + 2.0F);
    Intercepe_Strike_Model_AS_DW.y_prev = (s3 * c2 + s3 *
      Intercepe_Strike_Model_AS_DW.x_prev) - (c3 - 2.0F) / (c3 + 2.0F) *
      Intercepe_Strike_Model_AS_DW.y_prev;
    Intercepe_Strike_Model_AS_DW.x_prev = c2;

    /* End of MATLAB Function: '<S16>/MATLAB Function4' */

    /* Product: '<S16>/Product2' incorporates:
     *  Gain: '<S16>/D2R2'
     *  Gain: '<S16>/D2R3'
     *  Inport: '<Root>/SeekerData'
     *  Trigonometry: '<S16>/Cos'
     *  Trigonometry: '<S16>/Cos1'
     */
    c3 = cosf(0.0174532924F *
              Intercepe_Strike_Model_AS_U.SeekerData.misalignPitch) * cosf
      (0.0174532924F * Intercepe_Strike_Model_AS_U.SeekerData.misalignYaw);

    /* Saturate: '<S16>/Saturation1' */
    if (c3 < 0.9F) {
      c3 = 0.9F;
    }

    /* MATLAB Function: '<S16>/MATLAB Function2' incorporates:
     *  Constant: '<S16>/Constant2'
     *  Constant: '<S16>/Constant3'
     *  Saturate: '<S16>/Saturation1'
     */
    Intercepe_Strik_MATLABFunction1(c3, 5.0F, 0.01F, &s3,
      &Intercepe_Strike_Model_AS_DW.sf_MATLABFunction2);

    /* MATLAB Function: '<S16>/MATLAB Function1' incorporates:
     *  Constant: '<S16>/DYT frequency'
     *  Constant: '<S16>/cutoff frequency'
     *  Gain: '<S16>/D2R'
     *  Inport: '<Root>/SeekerData'
     */
    Intercepe_Strik_MATLABFunction1(0.0174532924F *
      Intercepe_Strike_Model_AS_U.SeekerData.losRatePitch,
      STRIKE_PARAM.STRIKE_LOWPASS_HZ, 0.02F, &c3,
      &Intercepe_Strike_Model_AS_DW.sf_MATLABFunction1_g);

    /* SignalConversion generated from: '<S13>/Matrix Multiply' incorporates:
     *  Constant: '<S11>/Constant'
     */
    rtb_D2R[0] = STRIKE_PARAM.param3;

    /* Product: '<S11>/Product' incorporates:
     *  Constant: '<S11>/Navigation Ratio'
     *  Product: '<S11>/Product1'
     *  UnaryMinus: '<S11>/Unary Minus'
     */
    c2 = 3.0F * s2;

    /* SignalConversion generated from: '<S13>/Matrix Multiply' incorporates:
     *  Product: '<S11>/Product'
     *  Product: '<S11>/Product1'
     *  Product: '<S16>/Divide'
     *  Product: '<S16>/Divide1'
     *  UnaryMinus: '<S11>/Unary Minus'
     */
    rtb_D2R[1] = Intercepe_Strike_Model_AS_DW.y_prev / s3 * c2;
    rtb_D2R[2] = -(c3 / s3 * c2);

    /* Product: '<S13>/Matrix Multiply' incorporates:
     *  Math: '<S13>/Transpose'
     */
    s2 = 0.0F;
    c3 = 0.0F;
    s3 = 0.0F;
    for (i = 0; i < 3; i++) {
      c2 = rtb_D2R[i];
      s2 += rtb_MatrixMultiply1[3 * i] * c2;
      c3 += rtb_MatrixMultiply1[3 * i + 1] * c2;
      s3 += rtb_MatrixMultiply1[3 * i + 2] * c2;
    }

    rtb_D2R[2] = s3;
    rtb_D2R[1] = c3;
    rtb_D2R[0] = s2;

    /* End of Product: '<S13>/Matrix Multiply' */

    /* Product: '<S13>/Matrix Multiply2' incorporates:
     *  Constant: '<S14>/Constant'
     */
    s2 = 0.0F;
    c3 = 0.0F;
    s3 = 0.0F;
    for (i = 0; i < 3; i++) {
      c2 = rtb_D2R[i];
      s2 += Intercepe_Strike_Model_A_ConstP.Constant_Value_l[3 * i] * c2;
      c3 += Intercepe_Strike_Model_A_ConstP.Constant_Value_l[3 * i + 1] * c2;
      s3 += Intercepe_Strike_Model_A_ConstP.Constant_Value_l[3 * i + 2] * c2;
    }

    /* End of Product: '<S13>/Matrix Multiply2' */

    /* Sum: '<S15>/Subtract' incorporates:
     *  Constant: '<S15>/Constant'
     *  Math: '<S13>/Transpose1'
     *  Product: '<S13>/Matrix Multiply1'
     */
    for (i = 0; i < 3; i++) {
      rtb_D2R[i] = ((rtb_DCM_j[i + 3] * c3 + rtb_DCM_j[i] * s2) + rtb_DCM_j[i +
                    6] * s3) -
        Intercepe_Strike_Model_A_ConstP.Constant_Value_f[i];
    }

    /* End of Sum: '<S15>/Subtract' */

    /* Sum: '<S15>/Add2' incorporates:
     *  Inport: '<Root>/current_yaw'
     *  Product: '<S15>/Product'
     *  Product: '<S15>/Product1'
     *  Trigonometry: '<S15>/Cos'
     *  Trigonometry: '<S15>/Cos1'
     */
    c3 = rtb_D2R[0] * cosf(Intercepe_Strike_Model_AS_U.current_yaw) + rtb_D2R[1]
      * sinf(Intercepe_Strike_Model_AS_U.current_yaw);

    /* Math: '<S15>/Square1' incorporates:
     *  MATLAB Function: '<S15>/MATLAB Function'
     */
    c2 = rtb_D2R[2] * rtb_D2R[2];

    /* Trigonometry: '<S15>/Atan1' incorporates:
     *  Inport: '<Root>/current_yaw'
     *  Math: '<S15>/Square'
     *  Math: '<S15>/Square1'
     *  Product: '<S15>/Product2'
     *  Product: '<S15>/Product4'
     *  Sqrt: '<S15>/Sqrt'
     *  Sum: '<S15>/Add'
     *  Sum: '<S15>/Add3'
     *  Trigonometry: '<S15>/Cos2'
     *  Trigonometry: '<S15>/Cos3'
     *  UnaryMinus: '<S15>/Unary Minus'
     */
    s2 = atan2f(-rtb_D2R[0] * sinf(Intercepe_Strike_Model_AS_U.current_yaw) +
                rtb_D2R[1] * cosf(Intercepe_Strike_Model_AS_U.current_yaw),
                sqrtf(c3 * c3 + c2));

    /* Saturate: '<S15>/Saturation2' */
    if (s2 > 1.13446403F) {
      s2 = 1.13446403F;
    } else if (s2 < -1.13446403F) {
      s2 = -1.13446403F;
    }

    /* End of Saturate: '<S15>/Saturation2' */

    /* RateLimiter: '<S15>/Rate Limiter2' */
    s3 = s2 - Intercepe_Strike_Model_AS_DW.PrevY;
    if (s3 > 0.04F) {
      s2 = Intercepe_Strike_Model_AS_DW.PrevY + 0.04F;
    } else if (s3 < -0.04F) {
      s2 = Intercepe_Strike_Model_AS_DW.PrevY - 0.04F;
    }

    Intercepe_Strike_Model_AS_DW.PrevY = s2;

    /* End of RateLimiter: '<S15>/Rate Limiter2' */

    /* Trigonometry: '<S15>/Atan2' incorporates:
     *  UnaryMinus: '<S15>/Unary Minus1'
     *  UnaryMinus: '<S15>/Unary Minus2'
     */
    c3 = atan2f(-c3, -rtb_D2R[2]);

    /* Saturate: '<S15>/Saturation1' */
    if (c3 > 1.13446403F) {
      c3 = 1.13446403F;
    } else if (c3 < -1.13446403F) {
      c3 = -1.13446403F;
    }

    /* End of Saturate: '<S15>/Saturation1' */

    /* RateLimiter: '<S15>/Rate Limiter1' */
    s3 = c3 - Intercepe_Strike_Model_AS_DW.PrevY_l;
    if (s3 > 0.04F) {
      c3 = Intercepe_Strike_Model_AS_DW.PrevY_l + 0.04F;
    } else if (s3 < -0.04F) {
      c3 = Intercepe_Strike_Model_AS_DW.PrevY_l - 0.04F;
    }

    Intercepe_Strike_Model_AS_DW.PrevY_l = c3;

    /* End of RateLimiter: '<S15>/Rate Limiter1' */

    /* MATLAB Function: '<S15>/MATLAB Function' incorporates:
     *  Constant: '<S15>/Thrust factor'
     *  Inport: '<Root>/hover_thr'
     */
    if (STRIKE_PARAM.param2 < 0.0001) {
      c2 = sqrtf((rtb_D2R[0] * rtb_D2R[0] + rtb_D2R[1] * rtb_D2R[1]) + c2) /
        9.81F * ((1.0F - STRIKE_PARAM.param2) *
                 Intercepe_Strike_Model_AS_U.hover_thr +
                 Intercepe_Strike_Model_AS_U.hover_thr *
                 Intercepe_Strike_Model_AS_U.hover_thr * STRIKE_PARAM.param2);
    } else {
      c2 = (sqrtf(fmaxf(sqrtf((rtb_D2R[0] * rtb_D2R[0] + rtb_D2R[1] * rtb_D2R[1])
               + c2) / 9.81F * ((1.0F - STRIKE_PARAM.param2) *
               Intercepe_Strike_Model_AS_U.hover_thr +
               Intercepe_Strike_Model_AS_U.hover_thr *
               Intercepe_Strike_Model_AS_U.hover_thr * STRIKE_PARAM.param2) *
                        (4.0F * STRIKE_PARAM.param2) + (1.0F -
               STRIKE_PARAM.param2) * (1.0F - STRIKE_PARAM.param2), 0.0F)) -
            (1.0F - STRIKE_PARAM.param2)) / (2.0F * STRIKE_PARAM.param2);
    }

    /* DataTypeConversion: '<S6>/Data Type Conversion' incorporates:
     *  DiscreteIntegrator: '<S6>/Discrete-Time Integrator'
     */
    tmp = fmod(floor
               (Intercepe_Strike_Model_AS_DW.DiscreteTimeIntegrator_DSTATE_g),
               1.8446744073709552E+19);

    /* BusAssignment: '<S6>/Bus Assignment' incorporates:
     *  Constant: '<S6>/NAVIGATION_STATE_OFFBOARD'
     *  Constant: '<S6>/VEHICLE_CMD_SET_NAV_STATE'
     *  DataTypeConversion: '<S6>/Data Type Conversion'
     *  Inport: '<Root>/current_yaw'
     *  Merge: '<S1>/Merge'
     */
    Intercepe_Strike_Model_AS_B.Merge.timestamp = tmp < 0.0 ? (uint64_T)
      -(int64_T)(uint64_T)-tmp : (uint64_T)tmp;
    Intercepe_Strike_Model_AS_B.Merge.command = 100001U;
    Intercepe_Strike_Model_AS_B.Merge.param1 = 12.0F;
    Intercepe_Strike_Model_AS_B.Merge.param2 = s2;
    Intercepe_Strike_Model_AS_B.Merge.param3 = c3;
    Intercepe_Strike_Model_AS_B.Merge.param4 =
      Intercepe_Strike_Model_AS_U.current_yaw;

    /* MATLAB Function: '<S15>/MATLAB Function' */
    c2 = fminf(fmaxf(c2, 0.0F), 1.0F);

    /* Saturate: '<S15>/Saturation3' */
    if (c2 > 0.6F) {
      /* BusAssignment: '<S6>/Bus Assignment' incorporates:
       *  Merge: '<S1>/Merge'
       */
      Intercepe_Strike_Model_AS_B.Merge.param5 = 0.6F;
    } else if (c2 < 0.1F) {
      /* BusAssignment: '<S6>/Bus Assignment' incorporates:
       *  Merge: '<S1>/Merge'
       */
      Intercepe_Strike_Model_AS_B.Merge.param5 = 0.1F;
    } else {
      /* BusAssignment: '<S6>/Bus Assignment' incorporates:
       *  Merge: '<S1>/Merge'
       */
      Intercepe_Strike_Model_AS_B.Merge.param5 = c2;
    }

    /* End of Saturate: '<S15>/Saturation3' */

    /* BusAssignment: '<S6>/Bus Assignment' incorporates:
     *  Constant: '<S6>/pass1'
     *  Constant: '<S6>/pass2'
     *  Merge: '<S1>/Merge'
     */
    Intercepe_Strike_Model_AS_B.Merge.param6 = 0.0F;
    Intercepe_Strike_Model_AS_B.Merge.param7 = 0.0F;
    Intercepe_Strike_Model_AS_B.Merge.cmd_valid = seeker_data_valid;

    /* Update for DiscreteIntegrator: '<S6>/Discrete-Time Integrator' incorporates:
     *  Constant: '<S6>/Constant1'
     */
    Intercepe_Strike_Model_AS_DW.DiscreteTimeIntegrator_DSTATE_g += 10000.0;

    /* End of Outputs for SubSystem: '<S1>/Subsystem4' */
    break;

   case 6:
    /* Outputs for IfAction SubSystem: '<S1>/Subsystem2' incorporates:
     *  ActionPort: '<S5>/Action Port'
     */
    /* Delay: '<S10>/Delay' */
    if (Intercepe_Strike_Model_AS_DW.icLoad) {
      /* Switch: '<S10>/Switch' incorporates:
       *  Inport: '<Root>/current_roll'
       */
      Intercepe_Strike_Model_AS_DW.Delay_DSTATE =
        Intercepe_Strike_Model_AS_U.current_roll;
    }

    /* Switch: '<S10>/Switch' incorporates:
     *  Abs: '<S10>/Abs'
     *  Delay: '<S10>/Delay'
     */
    if (fabsf(Intercepe_Strike_Model_AS_DW.Delay_DSTATE) > 0.0104719764F) {
      /* Signum: '<S10>/Sign' */
      if (Intercepe_Strike_Model_AS_DW.Delay_DSTATE < 0.0F) {
        i = -1;
      } else {
        i = (Intercepe_Strike_Model_AS_DW.Delay_DSTATE > 0.0F);
      }

      /* Switch: '<S10>/Switch' incorporates:
       *  Constant: '<S10>/Constant'
       *  Product: '<S10>/Product1'
       *  Signum: '<S10>/Sign'
       *  Sum: '<S10>/Sum'
       */
      Intercepe_Strike_Model_AS_DW.Delay_DSTATE -= (real32_T)i * 0.0104719764F;
    } else {
      /* Switch: '<S10>/Switch' incorporates:
       *  Constant: '<S10>/Constant2'
       */
      Intercepe_Strike_Model_AS_DW.Delay_DSTATE = 0.0F;
    }

    /* End of Switch: '<S10>/Switch' */

    /* Delay: '<S10>/Delay1' */
    if (Intercepe_Strike_Model_AS_DW.icLoad_n) {
      /* Switch: '<S10>/Switch1' incorporates:
       *  Inport: '<Root>/current_pitch'
       */
      Intercepe_Strike_Model_AS_DW.Delay1_DSTATE =
        Intercepe_Strike_Model_AS_U.current_pitch;
    }

    /* Switch: '<S10>/Switch1' incorporates:
     *  Abs: '<S10>/Abs1'
     *  Delay: '<S10>/Delay1'
     */
    if (fabsf(Intercepe_Strike_Model_AS_DW.Delay1_DSTATE) > 0.0104719764F) {
      /* Signum: '<S10>/Sign1' */
      if (Intercepe_Strike_Model_AS_DW.Delay1_DSTATE < 0.0F) {
        i = -1;
      } else {
        i = (Intercepe_Strike_Model_AS_DW.Delay1_DSTATE > 0.0F);
      }

      /* Switch: '<S10>/Switch1' incorporates:
       *  Constant: '<S10>/Constant1'
       *  Product: '<S10>/Product2'
       *  Signum: '<S10>/Sign1'
       *  Sum: '<S10>/Sum1'
       */
      Intercepe_Strike_Model_AS_DW.Delay1_DSTATE -= (real32_T)i * 0.0104719764F;
    } else {
      /* Switch: '<S10>/Switch1' incorporates:
       *  Constant: '<S10>/Constant3'
       */
      Intercepe_Strike_Model_AS_DW.Delay1_DSTATE = 0.0F;
    }

    /* End of Switch: '<S10>/Switch1' */

    /* Sum: '<S10>/Sum2' incorporates:
     *  Inport: '<Root>/current_thr'
     *  Inport: '<Root>/hover_thr'
     */
    c2 = Intercepe_Strike_Model_AS_U.current_thr -
      Intercepe_Strike_Model_AS_U.hover_thr;

    /* Switch: '<S10>/Switch2' incorporates:
     *  Abs: '<S10>/Abs2'
     */
    if (fabsf(c2) > 0.05F) {
      /* Signum: '<S10>/Sign2' */
      if (c2 < 0.0F) {
        i = -1;
      } else {
        i = (c2 > 0.0F);
      }

      /* BusAssignment: '<S5>/Bus Assignment' incorporates:
       *  Constant: '<S10>/Constant4'
       *  Inport: '<Root>/current_thr'
       *  Merge: '<S1>/Merge'
       *  Product: '<S10>/Product3'
       *  Signum: '<S10>/Sign2'
       *  Sum: '<S10>/Sum4'
       */
      Intercepe_Strike_Model_AS_B.Merge.param5 =
        Intercepe_Strike_Model_AS_U.current_thr - (real32_T)i * 0.003F;
    } else {
      /* BusAssignment: '<S5>/Bus Assignment' incorporates:
       *  Inport: '<Root>/hover_thr'
       *  Merge: '<S1>/Merge'
       */
      Intercepe_Strike_Model_AS_B.Merge.param5 =
        Intercepe_Strike_Model_AS_U.hover_thr;
    }

    /* End of Switch: '<S10>/Switch2' */

    /* DataTypeConversion: '<S5>/Data Type Conversion' incorporates:
     *  DiscreteIntegrator: '<S5>/Discrete-Time Integrator'
     */
    tmp = fmod(floor(Intercepe_Strike_Model_AS_DW.DiscreteTimeIntegrator_DSTATE),
               1.8446744073709552E+19);

    /* BusAssignment: '<S5>/Bus Assignment' incorporates:
     *  Constant: '<S5>/NAVIGATION_STATE_OFFBOARD'
     *  Constant: '<S5>/VEHICLE_CMD_SET_NAV_STATE'
     *  Constant: '<S5>/pass1'
     *  Constant: '<S5>/pass2'
     *  DataTypeConversion: '<S5>/Data Type Conversion'
     *  Inport: '<Root>/current_yaw'
     *  Merge: '<S1>/Merge'
     */
    Intercepe_Strike_Model_AS_B.Merge.timestamp = tmp < 0.0 ? (uint64_T)
      -(int64_T)(uint64_T)-tmp : (uint64_T)tmp;
    Intercepe_Strike_Model_AS_B.Merge.command = 100001U;
    Intercepe_Strike_Model_AS_B.Merge.param1 = 12.0F;
    Intercepe_Strike_Model_AS_B.Merge.param2 =
      Intercepe_Strike_Model_AS_DW.Delay_DSTATE;
    Intercepe_Strike_Model_AS_B.Merge.param3 =
      Intercepe_Strike_Model_AS_DW.Delay1_DSTATE;
    Intercepe_Strike_Model_AS_B.Merge.param4 =
      Intercepe_Strike_Model_AS_U.current_yaw;
    Intercepe_Strike_Model_AS_B.Merge.param6 = 0.0F;
    Intercepe_Strike_Model_AS_B.Merge.param7 = 0.0F;
    Intercepe_Strike_Model_AS_B.Merge.cmd_valid = seeker_data_valid;

    /* Update for DiscreteIntegrator: '<S5>/Discrete-Time Integrator' incorporates:
     *  Constant: '<S5>/Constant1'
     */
    Intercepe_Strike_Model_AS_DW.DiscreteTimeIntegrator_DSTATE += 10000.0;

    /* Update for Delay: '<S10>/Delay' */
    Intercepe_Strike_Model_AS_DW.icLoad = false;

    /* Update for Delay: '<S10>/Delay1' */
    Intercepe_Strike_Model_AS_DW.icLoad_n = false;

    /* End of Outputs for SubSystem: '<S1>/Subsystem2' */
    break;
  }

  /* End of SwitchCase: '<S1>/Switch Case' */

  /* Outport: '<Root>/VehicleCommand' incorporates:
   *  Merge: '<S1>/Merge'
   */
  Intercepe_Strike_Model_AS_Y.VehicleCommand = Intercepe_Strike_Model_AS_B.Merge;
}

/* Model initialize function */
void Intercepe_Strike_Model_AS_initialize(void)
{
  /* Registration code */

  /* block I/O */
  (void) memset(((void *) &Intercepe_Strike_Model_AS_B), 0,
                sizeof(B_Intercepe_Strike_Model_AS_T));

  /* states (dwork) */
  (void) memset((void *)&Intercepe_Strike_Model_AS_DW, 0,
                sizeof(DW_Intercepe_Strike_Model_AS_T));

  /* external inputs */
  (void)memset(&Intercepe_Strike_Model_AS_U, 0, sizeof
               (ExtU_Intercepe_Strike_Model_A_T));

  /* external outputs */
  Intercepe_Strike_Model_AS_Y.VehicleCommand = Intercepe_Strike_Model_AS_rtZVe;

  /* SystemInitialize for Chart: '<S2>/Chart' */
  Intercepe_Strike_Model_AS_DW.temporalCounter_i1 = 0U;
  Intercepe_Strike_Model_AS_DW.last_timestamp = 0ULL;
  Intercepe_Strike_Model_AS_DW.time_gate = 0.0F;
  Intercepe_Strike_Model_AS_B.guided_state = 0U;
  Intercepe_Strike_Model_AS_DW.stale_count = 3U;
  Intercepe_Strike_Model_AS_DW.start_flag = false;
  Intercepe_Strike_Model_AS_DW.delta_alt = 0.0F;
  Intercepe_Strike_Model_AS_DW.init_alt = 0.0F;
  Intercepe_Strike_Model_AS_DW.is_active_c3_Intercepe_Strike_M = 0U;
  Intercepe_Strike_Model_AS_DW.is_c3_Intercepe_Strike_Model_AS =
    Intercepe_St_IN_NO_ACTIVE_CHILD;

  /* SystemInitialize for IfAction SubSystem: '<S1>/Subsystem1' */
  /* InitializeConditions for Delay: '<S9>/Delay' */
  Intercepe_Strike_Model_AS_DW.icLoad_i = true;

  /* InitializeConditions for Delay: '<S9>/Delay1' */
  Intercepe_Strike_Model_AS_DW.icLoad_p = true;

  /* InitializeConditions for RateLimiter: '<S9>/Rate Limiter2' */
  Intercepe_Strike_Model_AS_DW.PrevY_b = 0.0F;

  /* End of SystemInitialize for SubSystem: '<S1>/Subsystem1' */

  /* SystemInitialize for IfAction SubSystem: '<S1>/Subsystem4' */
  /* InitializeConditions for RateLimiter: '<S15>/Rate Limiter2' */
  Intercepe_Strike_Model_AS_DW.PrevY = 0.0F;

  /* InitializeConditions for RateLimiter: '<S15>/Rate Limiter1' */
  Intercepe_Strike_Model_AS_DW.PrevY_l = 0.0F;

  /* SystemInitialize for MATLAB Function: '<S12>/MATLAB Function' */
  Intercepe_Strike_Model_AS_DW.x_prev_not_empty_a = false;

  /* SystemInitialize for MATLAB Function: '<S16>/MATLAB Function4' */
  Intercepe_Strike_Model_AS_DW.x_prev_not_empty = false;

  /* SystemInitialize for MATLAB Function: '<S16>/MATLAB Function2' */
  Intercepe__MATLABFunction1_Init
    (&Intercepe_Strike_Model_AS_DW.sf_MATLABFunction2);

  /* SystemInitialize for MATLAB Function: '<S16>/MATLAB Function1' */
  Intercepe__MATLABFunction1_Init
    (&Intercepe_Strike_Model_AS_DW.sf_MATLABFunction1_g);

  /* End of SystemInitialize for SubSystem: '<S1>/Subsystem4' */

  /* SystemInitialize for IfAction SubSystem: '<S1>/Subsystem2' */
  /* InitializeConditions for Delay: '<S10>/Delay' */
  Intercepe_Strike_Model_AS_DW.icLoad = true;

  /* InitializeConditions for Delay: '<S10>/Delay1' */
  Intercepe_Strike_Model_AS_DW.icLoad_n = true;

  /* End of SystemInitialize for SubSystem: '<S1>/Subsystem2' */

  /* SystemInitialize for Merge: '<S1>/Merge' */
  memset(&Intercepe_Strike_Model_AS_B.Merge, 0, sizeof(VehicleCommandBus));
}

/* Model terminate function */
void Intercepe_Strike_Model_AS_terminate(void)
{
  /* (no terminate code required) */
}

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
