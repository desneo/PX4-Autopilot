/*
 * File: CJ_Gazebo_Plant.c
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

#include "CJ_Gazebo_Plant.h"
#include "rtwtypes.h"
#include "CJ_Gazebo_Plant_private.h"
#include <math.h>
#include <emmintrin.h>
#include "rt_assert.h"
#include <string.h>
#include "rt_nonfinite.h"
#include "rt_defines.h"

/* Block signals (default storage) */
B_CJ_Gazebo_Plant_T CJ_Gazebo_Plant_B;

/* Continuous states */
X_CJ_Gazebo_Plant_T CJ_Gazebo_Plant_X;

/* Disabled State Vector */
XDis_CJ_Gazebo_Plant_T CJ_Gazebo_Plant_XDis;

/* Block states (default storage) */
DW_CJ_Gazebo_Plant_T CJ_Gazebo_Plant_DW;

/* External inputs (root inport signals with default storage) */
ExtU_CJ_Gazebo_Plant_T CJ_Gazebo_Plant_U;

/* External outputs (root outports fed by signals with default storage) */
ExtY_CJ_Gazebo_Plant_T CJ_Gazebo_Plant_Y;

/* Real-time model */
static RT_MODEL_CJ_Gazebo_Plant_T CJ_Gazebo_Plant_M_;
RT_MODEL_CJ_Gazebo_Plant_T *const CJ_Gazebo_Plant_M = &CJ_Gazebo_Plant_M_;
static void rate_scheduler(void);

/*
 * Time delay interpolation routine
 *
 * The linear interpolation is performed using the formula:
 *
 * (t2 - tMinusDelay)         (tMinusDelay - t1)
 * u(t)  =  ----------------- * u1  +  ------------------- * u2
 * (t2 - t1)                  (t2 - t1)
 */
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
{
  int_T i;
  real_T yout, t1, t2, u1, u2;
  real_T* tBuf = uBuf + bufSz;

  /*
   * If there is only one data point in the buffer, this data point must be
   * the t= 0 and tMinusDelay > t0, it ask for something unknown. The best
   * guess if initial output as well
   */
  if ((newIdx == 0) && (oldestIdx ==0 ) && (tMinusDelay > tStart))
    return initOutput;

  /*
   * If tMinusDelay is less than zero, should output initial value
   */
  if (tMinusDelay <= tStart)
    return initOutput;

  /* For fixed buffer extrapolation:
   * if tMinusDelay is small than the time at oldestIdx, if discrete, output
   * tailptr value,  else use tailptr and tailptr+1 value to extrapolate
   * It is also for fixed buffer. Note: The same condition can happen for transport delay block where
   * use tStart and and t[tail] other than using t[tail] and t[tail+1].
   * See below
   */
  if ((tMinusDelay <= tBuf[oldestIdx] ) ) {
    if (discrete) {
      return(uBuf[oldestIdx]);
    } else {
      int_T tempIdx= oldestIdx + 1;
      if (oldestIdx == bufSz-1)
        tempIdx = 0;
      t1= tBuf[oldestIdx];
      t2= tBuf[tempIdx];
      u1= uBuf[oldestIdx];
      u2= uBuf[tempIdx];
      if (t2 == t1) {
        if (tMinusDelay >= t2) {
          yout = u2;
        } else {
          yout = u1;
        }
      } else {
        real_T f1 = (t2-tMinusDelay) / (t2-t1);
        real_T f2 = 1.0 - f1;

        /*
         * Use Lagrange's interpolation formula.  Exact outputs at t1, t2.
         */
        yout = f1*u1 + f2*u2;
      }

      return yout;
    }
  }

  /*
   * When block does not have direct feedthrough, we use the table of
   * values to extrapolate off the end of the table for delays that are less
   * than 0 (less then step size).  This is not completely accurate.  The
   * chain of events is as follows for a given time t.  Major output - look
   * in table.  Update - add entry to table.  Now, if we call the output at
   * time t again, there is a new entry in the table. For very small delays,
   * this means that we will have a different answer from the previous call
   * to the output fcn at the same time t.  The following code prevents this
   * from happening.
   */
  if (minorStepAndTAtLastMajorOutput) {
    /* pretend that the new entry has not been added to table */
    if (newIdx != 0) {
      if (*lastIdx == newIdx) {
        (*lastIdx)--;
      }

      newIdx--;
    } else {
      if (*lastIdx == newIdx) {
        *lastIdx = bufSz-1;
      }

      newIdx = bufSz - 1;
    }
  }

  i = *lastIdx;
  if (tBuf[i] < tMinusDelay) {
    /* Look forward starting at last index */
    while (tBuf[i] < tMinusDelay) {
      /* May occur if the delay is less than step-size - extrapolate */
      if (i == newIdx)
        break;
      i = ( i < (bufSz-1) ) ? (i+1) : 0;/* move through buffer */
    }
  } else {
    /*
     * Look backwards starting at last index which can happen when the
     * delay time increases.
     */
    while (tBuf[i] >= tMinusDelay) {
      /*
       * Due to the entry condition at top of function, we
       * should never hit the end.
       */
      i = (i > 0) ? i-1 : (bufSz-1);   /* move through buffer */
    }

    i = ( i < (bufSz-1) ) ? (i+1) : 0;
  }

  *lastIdx = i;
  if (discrete) {
    /*
     * tempEps = 128 * eps;
     * localEps = max(tempEps, tempEps*fabs(tBuf[i]))/2;
     */
    double tempEps = (DBL_EPSILON) * 128.0;
    double localEps = tempEps * fabs(tBuf[i]);
    if (tempEps > localEps) {
      localEps = tempEps;
    }

    localEps = localEps / 2.0;
    if (tMinusDelay >= (tBuf[i] - localEps)) {
      yout = uBuf[i];
    } else {
      if (i == 0) {
        yout = uBuf[bufSz-1];
      } else {
        yout = uBuf[i-1];
      }
    }
  } else {
    if (i == 0) {
      t1 = tBuf[bufSz-1];
      u1 = uBuf[bufSz-1];
    } else {
      t1 = tBuf[i-1];
      u1 = uBuf[i-1];
    }

    t2 = tBuf[i];
    u2 = uBuf[i];
    if (t2 == t1) {
      if (tMinusDelay >= t2) {
        yout = u2;
      } else {
        yout = u1;
      }
    } else {
      real_T f1 = (t2-tMinusDelay) / (t2-t1);
      real_T f2 = 1.0 - f1;

      /*
       * Use Lagrange's interpolation formula.  Exact outputs at t1, t2.
       */
      yout = f1*u1 + f2*u2;
    }
  }

  return(yout);
}

real_T look1_binlcapw(real_T u0, const real_T bp0[], const real_T table[],
                      uint32_T maxIndex)
{
  real_T frac;
  real_T y;
  uint32_T iLeft;

  /* Column-major Lookup 1-D
     Search method: 'binary'
     Use previous index: 'off'
     Interpolation method: 'Linear point-slope'
     Extrapolation method: 'Clip'
     Use last breakpoint for index at or above upper limit: 'on'
     Remove protection against out-of-range input in generated code: 'off'
   */
  /* Prelookup - Index and Fraction
     Index Search method: 'binary'
     Extrapolation method: 'Clip'
     Use previous index: 'off'
     Use last breakpoint for index at or above upper limit: 'on'
     Remove protection against out-of-range input in generated code: 'off'
   */
  if (u0 <= bp0[0U]) {
    iLeft = 0U;
    frac = 0.0;
  } else if (u0 < bp0[maxIndex]) {
    uint32_T bpIdx;
    uint32_T iRght;

    /* Binary Search */
    bpIdx = maxIndex >> 1U;
    iLeft = 0U;
    iRght = maxIndex;
    while (iRght - iLeft > 1U) {
      if (u0 < bp0[bpIdx]) {
        iRght = bpIdx;
      } else {
        iLeft = bpIdx;
      }

      bpIdx = (iRght + iLeft) >> 1U;
    }

    frac = (u0 - bp0[iLeft]) / (bp0[iLeft + 1U] - bp0[iLeft]);
  } else {
    iLeft = maxIndex;
    frac = 0.0;
  }

  /* Column-major Interpolation 1-D
     Interpolation method: 'Linear point-slope'
     Use last breakpoint for index at or above upper limit: 'on'
     Overflow mode: 'portable wrapping'
   */
  if (iLeft == maxIndex) {
    y = table[iLeft];
  } else {
    real_T yL_0d0;
    yL_0d0 = table[iLeft];
    y = (table[iLeft + 1U] - yL_0d0) * frac + yL_0d0;
  }

  return y;
}

real_T look2_binlcapw(real_T u0, real_T u1, const real_T bp0[], const real_T
                      bp1[], const real_T table[], const uint32_T maxIndex[],
                      uint32_T stride)
{
  real_T fractions[2];
  real_T frac;
  real_T y;
  real_T yL_0d0;
  uint32_T bpIndices[2];
  uint32_T bpIdx;
  uint32_T iLeft;
  uint32_T iRght;

  /* Column-major Lookup 2-D
     Search method: 'binary'
     Use previous index: 'off'
     Interpolation method: 'Linear point-slope'
     Extrapolation method: 'Clip'
     Use last breakpoint for index at or above upper limit: 'on'
     Remove protection against out-of-range input in generated code: 'off'
   */
  /* Prelookup - Index and Fraction
     Index Search method: 'binary'
     Extrapolation method: 'Clip'
     Use previous index: 'off'
     Use last breakpoint for index at or above upper limit: 'on'
     Remove protection against out-of-range input in generated code: 'off'
   */
  if (u0 <= bp0[0U]) {
    iLeft = 0U;
    frac = 0.0;
  } else if (u0 < bp0[maxIndex[0U]]) {
    /* Binary Search */
    bpIdx = maxIndex[0U] >> 1U;
    iLeft = 0U;
    iRght = maxIndex[0U];
    while (iRght - iLeft > 1U) {
      if (u0 < bp0[bpIdx]) {
        iRght = bpIdx;
      } else {
        iLeft = bpIdx;
      }

      bpIdx = (iRght + iLeft) >> 1U;
    }

    frac = (u0 - bp0[iLeft]) / (bp0[iLeft + 1U] - bp0[iLeft]);
  } else {
    iLeft = maxIndex[0U];
    frac = 0.0;
  }

  fractions[0U] = frac;
  bpIndices[0U] = iLeft;

  /* Prelookup - Index and Fraction
     Index Search method: 'binary'
     Extrapolation method: 'Clip'
     Use previous index: 'off'
     Use last breakpoint for index at or above upper limit: 'on'
     Remove protection against out-of-range input in generated code: 'off'
   */
  if (u1 <= bp1[0U]) {
    iLeft = 0U;
    frac = 0.0;
  } else if (u1 < bp1[maxIndex[1U]]) {
    /* Binary Search */
    bpIdx = maxIndex[1U] >> 1U;
    iLeft = 0U;
    iRght = maxIndex[1U];
    while (iRght - iLeft > 1U) {
      if (u1 < bp1[bpIdx]) {
        iRght = bpIdx;
      } else {
        iLeft = bpIdx;
      }

      bpIdx = (iRght + iLeft) >> 1U;
    }

    frac = (u1 - bp1[iLeft]) / (bp1[iLeft + 1U] - bp1[iLeft]);
  } else {
    iLeft = maxIndex[1U];
    frac = 0.0;
  }

  /* Column-major Interpolation 2-D
     Interpolation method: 'Linear point-slope'
     Use last breakpoint for index at or above upper limit: 'on'
     Overflow mode: 'portable wrapping'
   */
  bpIdx = iLeft * stride + bpIndices[0U];
  if (bpIndices[0U] == maxIndex[0U]) {
    y = table[bpIdx];
  } else {
    yL_0d0 = table[bpIdx];
    y = (table[bpIdx + 1U] - yL_0d0) * fractions[0U] + yL_0d0;
  }

  if (iLeft == maxIndex[1U]) {
  } else {
    bpIdx += stride;
    if (bpIndices[0U] == maxIndex[0U]) {
      yL_0d0 = table[bpIdx];
    } else {
      yL_0d0 = table[bpIdx];
      yL_0d0 += (table[bpIdx + 1U] - yL_0d0) * fractions[0U];
    }

    y += (yL_0d0 - y) * frac;
  }

  return y;
}

uint32_T plook_binca(real_T u, const real_T bp[], uint32_T maxIndex, real_T
                     *fraction)
{
  uint32_T bpIndex;

  /* Prelookup - Index and Fraction
     Index Search method: 'binary'
     Extrapolation method: 'Clip'
     Use previous index: 'off'
     Use last breakpoint for index at or above upper limit: 'on'
     Remove protection against out-of-range input in generated code: 'off'
   */
  if (u <= bp[0U]) {
    bpIndex = 0U;
    *fraction = 0.0;
  } else if (u < bp[maxIndex]) {
    bpIndex = binsearch_u32d(u, bp, maxIndex >> 1U, maxIndex);
    *fraction = (u - bp[bpIndex]) / (bp[bpIndex + 1U] - bp[bpIndex]);
  } else {
    bpIndex = maxIndex;
    *fraction = 0.0;
  }

  return bpIndex;
}

real_T intrp3d_la_pw(const uint32_T bpIndex[], const real_T frac[], const real_T
                     table[], const uint32_T stride[], const uint32_T maxIndex[])
{
  real_T y;
  real_T yL_0d0;
  uint32_T offset_0d;
  uint32_T offset_2d;

  /* Column-major Interpolation 3-D
     Interpolation method: 'Linear point-slope'
     Use last breakpoint for index at or above upper limit: 'on'
     Overflow mode: 'portable wrapping'
   */
  offset_2d = (bpIndex[2U] * stride[2U] + bpIndex[1U] * stride[1U]) + bpIndex[0U];
  if (bpIndex[0U] == maxIndex[0U]) {
    y = table[offset_2d];
  } else {
    yL_0d0 = table[offset_2d];
    y = (table[offset_2d + 1U] - yL_0d0) * frac[0U] + yL_0d0;
  }

  if (bpIndex[1U] == maxIndex[1U]) {
  } else {
    offset_0d = offset_2d + stride[1U];
    if (bpIndex[0U] == maxIndex[0U]) {
      yL_0d0 = table[offset_0d];
    } else {
      yL_0d0 = table[offset_0d];
      yL_0d0 += (table[offset_0d + 1U] - yL_0d0) * frac[0U];
    }

    y += (yL_0d0 - y) * frac[1U];
  }

  if (bpIndex[2U] == maxIndex[2U]) {
  } else {
    real_T yL_1d;
    offset_2d += stride[2U];
    if (bpIndex[0U] == maxIndex[0U]) {
      yL_1d = table[offset_2d];
    } else {
      yL_0d0 = table[offset_2d];
      yL_1d = (table[offset_2d + 1U] - yL_0d0) * frac[0U] + yL_0d0;
    }

    if (bpIndex[1U] == maxIndex[1U]) {
    } else {
      offset_0d = offset_2d + stride[1U];
      if (bpIndex[0U] == maxIndex[0U]) {
        yL_0d0 = table[offset_0d];
      } else {
        yL_0d0 = table[offset_0d];
        yL_0d0 += (table[offset_0d + 1U] - yL_0d0) * frac[0U];
      }

      yL_1d += (yL_0d0 - yL_1d) * frac[1U];
    }

    y += (yL_1d - y) * frac[2U];
  }

  return y;
}

uint32_T binsearch_u32d(real_T u, const real_T bp[], uint32_T startIndex,
  uint32_T maxIndex)
{
  uint32_T bpIdx;
  uint32_T bpIndex;
  uint32_T iRght;

  /* Binary Search */
  bpIdx = startIndex;
  bpIndex = 0U;
  iRght = maxIndex;
  while (iRght - bpIndex > 1U) {
    if (u < bp[bpIdx]) {
      iRght = bpIdx;
    } else {
      bpIndex = bpIdx;
    }

    bpIdx = (iRght + bpIndex) >> 1U;
  }

  return bpIndex;
}

/*
 *         This function updates active task flag for each subrate.
 *         The function is called at model base rate, hence the
 *         generated code self-manages all its subrates.
 */
static void rate_scheduler(void)
{
  /* Compute which subrates run during the next base time step.  Subrates
   * are an integer multiple of the base rate counter.  Therefore, the subtask
   * counter is reset when it reaches its limit (zero means run).
   */
  (CJ_Gazebo_Plant_M->Timing.TaskCounters.TID[2])++;
  if ((CJ_Gazebo_Plant_M->Timing.TaskCounters.TID[2]) > 9) {/* Sample time: [0.01s, 0.0s] */
    CJ_Gazebo_Plant_M->Timing.TaskCounters.TID[2] = 0;
  }
}

/*
 * This function updates continuous states using the ODE4 fixed-step
 * solver algorithm
 */
static void rt_ertODEUpdateContinuousStates(RTWSolverInfo *si )
{
  time_T t = rtsiGetT(si);
  time_T tnew = rtsiGetSolverStopTime(si);
  time_T h = rtsiGetStepSize(si);
  real_T *x = rtsiGetContStates(si);
  ODE4_IntgData *id = (ODE4_IntgData *)rtsiGetSolverData(si);
  real_T *y = id->y;
  real_T *f0 = id->f[0];
  real_T *f1 = id->f[1];
  real_T *f2 = id->f[2];
  real_T *f3 = id->f[3];
  real_T temp;
  int_T i;
  int_T nXc = 21;
  rtsiSetSimTimeStep(si,MINOR_TIME_STEP);

  /* Save the state values at time t in y, we'll use x as ynew. */
  (void) memcpy(y, x,
                (uint_T)nXc*sizeof(real_T));

  /* Assumes that rtsiSetT and ModelOutputs are up-to-date */
  /* f0 = f(t,y) */
  rtsiSetdX(si, f0);
  CJ_Gazebo_Plant_derivatives();

  /* f1 = f(t + (h/2), y + (h/2)*f0) */
  temp = 0.5 * h;
  for (i = 0; i < nXc; i++) {
    x[i] = y[i] + (temp*f0[i]);
  }

  rtsiSetT(si, t + temp);
  rtsiSetdX(si, f1);
  CJ_Gazebo_Plant_output();
  CJ_Gazebo_Plant_derivatives();

  /* f2 = f(t + (h/2), y + (h/2)*f1) */
  for (i = 0; i < nXc; i++) {
    x[i] = y[i] + (temp*f1[i]);
  }

  rtsiSetdX(si, f2);
  CJ_Gazebo_Plant_output();
  CJ_Gazebo_Plant_derivatives();

  /* f3 = f(t + h, y + h*f2) */
  for (i = 0; i < nXc; i++) {
    x[i] = y[i] + (h*f2[i]);
  }

  rtsiSetT(si, tnew);
  rtsiSetdX(si, f3);
  CJ_Gazebo_Plant_output();
  CJ_Gazebo_Plant_derivatives();

  /* tnew = t + h
     ynew = y + (h/6)*(f0 + 2*f1 + 2*f2 + 2*f3) */
  temp = h / 6.0;
  for (i = 0; i < nXc; i++) {
    x[i] = y[i] + temp*(f0[i] + 2.0*f1[i] + 2.0*f2[i] + f3[i]);
  }

  rtsiSetSimTimeStep(si,MAJOR_TIME_STEP);
}

/*
 * Output and update for action system:
 *    '<S31>/Positive Trace'
 *    '<S32>/Positive Trace'
 */
void CJ_Gazebo_Plant_PositiveTrace(real_T rtu_traceDCM, const real_T rtu_DCM[9],
  real_T *rty_1, real_T rty_2[3])
{
  __m128d tmp;
  real_T rtb_sqrt;

  /* Sqrt: '<S39>/sqrt' incorporates:
   *  Constant: '<S39>/Constant'
   *  Sum: '<S39>/Sum'
   */
  rtb_sqrt = sqrt(rtu_traceDCM + 1.0);

  /* Gain: '<S39>/Gain' */
  *rty_1 = 0.5 * rtb_sqrt;

  /* Gain: '<S39>/Gain1' */
  rtb_sqrt *= 2.0;

  /* Sum: '<S61>/Add' incorporates:
   *  Product: '<S39>/Product'
   *  Sum: '<S62>/Add'
   */
  tmp = _mm_div_pd(_mm_sub_pd(_mm_set_pd(rtu_DCM[2], rtu_DCM[7]), _mm_loadu_pd
    (&rtu_DCM[5])), _mm_set1_pd(rtb_sqrt));

  /* Product: '<S39>/Product' incorporates:
   *  Sum: '<S63>/Add'
   */
  _mm_storeu_pd(&rty_2[0], tmp);
  rty_2[2] = (rtu_DCM[3] - rtu_DCM[1]) / rtb_sqrt;
}

/*
 * System initialize for action system:
 *    '<S31>/Negative Trace'
 *    '<S32>/Negative Trace'
 */
void CJ_Gazebo_Pl_NegativeTrace_Init(DW_NegativeTrace_CJ_Gazebo_Pl_T *localDW)
{
  /* Start for If: '<S38>/Find Maximum Diagonal Value' */
  localDW->FindMaximumDiagonalValue_Active = -1;
}

/*
 * Output and update for action system:
 *    '<S31>/Negative Trace'
 *    '<S32>/Negative Trace'
 */
void CJ_Gazebo_Plant_NegativeTrace(RT_MODEL_CJ_Gazebo_Plant_T * const
  CJ_Gazebo_Plant_M, const real_T rtu_DCM[9], real_T *rty_1, real_T *rty_2,
  real_T *rty_3, real_T *rty_4, real_T *rty_5, real_T *rty_6, real_T *rty_7,
  real_T *rty_8, real_T *rty_9, real_T *rty_10, real_T *rty_11, real_T *rty_12,
  DW_NegativeTrace_CJ_Gazebo_Pl_T *localDW)
{
  __m128d tmp_0;
  real_T tmp[2];
  real_T rtb_Switch_a_idx_0;
  real_T rtb_Switch_a_idx_1;
  real_T rtb_VectorConcatenate_k_idx_2;
  real_T rtb_sqrt;
  int8_T rtAction;
  int8_T rtPrevAction;

  /* If: '<S38>/Find Maximum Diagonal Value' incorporates:
   *  Sum: '<S46>/Add'
   *  Sum: '<S48>/Add'
   *  Sum: '<S52>/Add'
   *  Sum: '<S53>/Add'
   *  Sum: '<S56>/Add'
   *  Sum: '<S57>/Add'
   */
  rtPrevAction = localDW->FindMaximumDiagonalValue_Active;
  if (rtsiIsModeUpdateTimeStep(&CJ_Gazebo_Plant_M->solverInfo)) {
    if ((rtu_DCM[4] > rtu_DCM[0]) && (rtu_DCM[4] > rtu_DCM[8])) {
      rtAction = 0;
    } else if (rtu_DCM[8] > rtu_DCM[0]) {
      rtAction = 1;
    } else {
      rtAction = 2;
    }

    localDW->FindMaximumDiagonalValue_Active = rtAction;
  } else {
    rtAction = localDW->FindMaximumDiagonalValue_Active;
  }

  if (rtPrevAction != rtAction) {
    rtsiSetBlockStateForSolverChangedAtMajorStep(&CJ_Gazebo_Plant_M->solverInfo,
      true);
  }

  switch (rtAction) {
   case 0:
    /* Outputs for IfAction SubSystem: '<S38>/Maximum Value at DCM(2,2)' incorporates:
     *  ActionPort: '<S43>/Action Port'
     */
    tmp_0 = _mm_add_pd(_mm_set_pd(rtu_DCM[5], rtu_DCM[1]), _mm_set_pd(rtu_DCM[7],
      rtu_DCM[3]));

    /* End of Outputs for SubSystem: '<S38>/Maximum Value at DCM(2,2)' */
    _mm_storeu_pd(&tmp[0], tmp_0);

    /* Outputs for IfAction SubSystem: '<S38>/Maximum Value at DCM(2,2)' incorporates:
     *  ActionPort: '<S43>/Action Port'
     */
    /* Sum: '<S51>/Add' incorporates:
     *  Sum: '<S52>/Add'
     *  Sum: '<S53>/Add'
     */
    rtb_VectorConcatenate_k_idx_2 = rtu_DCM[2] - rtu_DCM[6];

    /* Sum: '<S55>/Add' incorporates:
     *  Constant: '<S55>/Constant'
     */
    rtb_sqrt = ((rtu_DCM[4] - rtu_DCM[0]) - rtu_DCM[8]) + 1.0;

    /* Sqrt: '<S43>/sqrt' */
    rtb_sqrt = sqrt(rtb_sqrt);

    /* Switch: '<S54>/Switch' incorporates:
     *  Abs: '<S54>/Abs'
     *  Constant: '<S54>/Constant1'
     *  Constant: '<S54>/Constant2'
     */
    if (rtb_sqrt > 0.0) {
      rtb_Switch_a_idx_0 = 0.5;
      rtb_Switch_a_idx_1 = rtb_sqrt;
    } else {
      rtb_Switch_a_idx_0 = 0.0;
      rtb_Switch_a_idx_1 = 1.0;
    }

    /* End of Switch: '<S54>/Switch' */

    /* Product: '<S54>/Product' */
    rtb_Switch_a_idx_0 /= rtb_Switch_a_idx_1;

    /* SignalConversion generated from: '<S43>/Vector Concatenate1' incorporates:
     *  Product: '<S43>/Product'
     */
    *rty_1 = rtb_VectorConcatenate_k_idx_2 * rtb_Switch_a_idx_0;

    /* SignalConversion generated from: '<S43>/Vector Concatenate1' incorporates:
     *  Product: '<S43>/Product'
     */
    *rty_2 = tmp[0] * rtb_Switch_a_idx_0;

    /* SignalConversion generated from: '<S43>/Vector Concatenate1' incorporates:
     *  Product: '<S43>/Product'
     */
    *rty_4 = tmp[1] * rtb_Switch_a_idx_0;

    /* Gain: '<S43>/Gain' */
    *rty_3 = 0.5 * rtb_sqrt;

    /* End of Outputs for SubSystem: '<S38>/Maximum Value at DCM(2,2)' */
    break;

   case 1:
    /* Outputs for IfAction SubSystem: '<S38>/Maximum Value at DCM(3,3)' incorporates:
     *  ActionPort: '<S44>/Action Port'
     */
    tmp_0 = _mm_add_pd(_mm_set_pd(rtu_DCM[5], rtu_DCM[2]), _mm_loadu_pd
                       (&rtu_DCM[6]));

    /* End of Outputs for SubSystem: '<S38>/Maximum Value at DCM(3,3)' */
    _mm_storeu_pd(&tmp[0], tmp_0);

    /* Outputs for IfAction SubSystem: '<S38>/Maximum Value at DCM(3,3)' incorporates:
     *  ActionPort: '<S44>/Action Port'
     */
    /* Sum: '<S58>/Add' incorporates:
     *  Sum: '<S56>/Add'
     *  Sum: '<S57>/Add'
     */
    rtb_VectorConcatenate_k_idx_2 = rtu_DCM[3] - rtu_DCM[1];

    /* Sum: '<S60>/Add' incorporates:
     *  Constant: '<S60>/Constant'
     */
    rtb_sqrt = ((rtu_DCM[8] - rtu_DCM[0]) - rtu_DCM[4]) + 1.0;

    /* Sqrt: '<S44>/sqrt' */
    rtb_sqrt = sqrt(rtb_sqrt);

    /* Switch: '<S59>/Switch' incorporates:
     *  Abs: '<S59>/Abs'
     *  Constant: '<S59>/Constant1'
     *  Constant: '<S59>/Constant2'
     */
    if (rtb_sqrt > 0.0) {
      rtb_Switch_a_idx_0 = 0.5;
      rtb_Switch_a_idx_1 = rtb_sqrt;
    } else {
      rtb_Switch_a_idx_0 = 0.0;
      rtb_Switch_a_idx_1 = 1.0;
    }

    /* End of Switch: '<S59>/Switch' */

    /* Product: '<S59>/Product' */
    rtb_Switch_a_idx_0 /= rtb_Switch_a_idx_1;

    /* SignalConversion generated from: '<S44>/Vector Concatenate1' incorporates:
     *  Product: '<S44>/Product'
     */
    *rty_5 = rtb_VectorConcatenate_k_idx_2 * rtb_Switch_a_idx_0;

    /* SignalConversion generated from: '<S44>/Vector Concatenate1' incorporates:
     *  Product: '<S44>/Product'
     */
    *rty_6 = tmp[0] * rtb_Switch_a_idx_0;

    /* SignalConversion generated from: '<S44>/Vector Concatenate1' incorporates:
     *  Product: '<S44>/Product'
     */
    *rty_7 = tmp[1] * rtb_Switch_a_idx_0;

    /* Gain: '<S44>/Gain' */
    *rty_8 = 0.5 * rtb_sqrt;

    /* End of Outputs for SubSystem: '<S38>/Maximum Value at DCM(3,3)' */
    break;

   default:
    /* Outputs for IfAction SubSystem: '<S38>/Maximum Value at DCM(1,1)' incorporates:
     *  ActionPort: '<S42>/Action Port'
     */
    /* Sum: '<S50>/Add' incorporates:
     *  Constant: '<S50>/Constant'
     */
    rtb_sqrt = ((rtu_DCM[0] - rtu_DCM[4]) - rtu_DCM[8]) + 1.0;

    /* Sqrt: '<S42>/sqrt' */
    rtb_sqrt = sqrt(rtb_sqrt);

    /* Switch: '<S49>/Switch' incorporates:
     *  Abs: '<S49>/Abs'
     *  Constant: '<S49>/Constant1'
     *  Constant: '<S49>/Constant2'
     */
    if (rtb_sqrt > 0.0) {
      rtb_Switch_a_idx_0 = 0.5;
      rtb_Switch_a_idx_1 = rtb_sqrt;
    } else {
      rtb_Switch_a_idx_0 = 0.0;
      rtb_Switch_a_idx_1 = 1.0;
    }

    /* End of Switch: '<S49>/Switch' */

    /* Product: '<S49>/Product' */
    rtb_Switch_a_idx_0 /= rtb_Switch_a_idx_1;
    tmp_0 = _mm_add_pd(_mm_loadu_pd(&rtu_DCM[1]), _mm_set_pd(rtu_DCM[6],
      rtu_DCM[3]));

    /* End of Outputs for SubSystem: '<S38>/Maximum Value at DCM(1,1)' */
    _mm_storeu_pd(&tmp[0], tmp_0);

    /* Outputs for IfAction SubSystem: '<S38>/Maximum Value at DCM(1,1)' incorporates:
     *  ActionPort: '<S42>/Action Port'
     */
    /* Sum: '<S47>/Add' incorporates:
     *  Sum: '<S46>/Add'
     *  Sum: '<S48>/Add'
     */
    rtb_VectorConcatenate_k_idx_2 = rtu_DCM[7] - rtu_DCM[5];

    /* SignalConversion generated from: '<S42>/Vector Concatenate1' incorporates:
     *  Product: '<S42>/Product'
     */
    *rty_9 = rtb_Switch_a_idx_0 * rtb_VectorConcatenate_k_idx_2;

    /* SignalConversion generated from: '<S42>/Vector Concatenate1' incorporates:
     *  Product: '<S42>/Product'
     */
    *rty_11 = rtb_Switch_a_idx_0 * tmp[0];

    /* SignalConversion generated from: '<S42>/Vector Concatenate1' incorporates:
     *  Product: '<S42>/Product'
     */
    *rty_12 = rtb_Switch_a_idx_0 * tmp[1];

    /* Gain: '<S42>/Gain' */
    *rty_10 = 0.5 * rtb_sqrt;

    /* End of Outputs for SubSystem: '<S38>/Maximum Value at DCM(1,1)' */
    break;
  }

  /* End of If: '<S38>/Find Maximum Diagonal Value' */
}

/*
 * Output and update for action system:
 *    '<S40>/If Warning//Error'
 *    '<S81>/If Warning//Error'
 */
void CJ_Gazebo_Plant_IfWarningError(const real_T rtu_dcm[9], uint8_T rtp_action,
  real_T rtp_tolerance)
{
  real_T rtu_dcm_0[9];
  int32_T i;
  int32_T i_0;
  boolean_T rtb_Compare_j[9];
  boolean_T tmp;

  /* Bias: '<S68>/Bias1' incorporates:
   *  Math: '<S68>/Math Function'
   *  Product: '<S68>/Product'
   */
  for (i = 0; i < 3; i++) {
    for (i_0 = 0; i_0 < 3; i_0++) {
      int32_T rtu_dcm_tmp;
      rtu_dcm_tmp = 3 * i_0 + i;
      rtu_dcm_0[rtu_dcm_tmp] = ((rtu_dcm[3 * i + 1] * rtu_dcm[3 * i_0 + 1] +
        rtu_dcm[3 * i] * rtu_dcm[3 * i_0]) + rtu_dcm[3 * i + 2] * rtu_dcm[3 *
        i_0 + 2]) + CJ_Gazebo_Plant_ConstP.pooled8[rtu_dcm_tmp];
    }
  }

  /* End of Bias: '<S68>/Bias1' */

  /* RelationalOperator: '<S76>/Compare' incorporates:
   *  Abs: '<S68>/Abs2'
   *  Constant: '<S76>/Constant'
   */
  for (i = 0; i < 9; i++) {
    rtb_Compare_j[i] = (fabs(rtu_dcm_0[i]) > rtp_tolerance);
  }

  /* End of RelationalOperator: '<S76>/Compare' */

  /* Logic: '<S68>/Logical Operator1' incorporates:
   *  RelationalOperator: '<S76>/Compare'
   */
  tmp = rtb_Compare_j[0];
  for (i = 0; i < 8; i++) {
    tmp = (tmp || rtb_Compare_j[i + 1]);
  }

  /* If: '<S64>/If' incorporates:
   *  Abs: '<S69>/Abs1'
   *  Bias: '<S69>/Bias'
   *  Constant: '<S78>/Constant'
   *  Logic: '<S68>/Logical Operator1'
   *  Product: '<S77>/Product'
   *  Product: '<S77>/Product1'
   *  Product: '<S77>/Product2'
   *  Product: '<S77>/Product3'
   *  Product: '<S77>/Product4'
   *  Product: '<S77>/Product5'
   *  RelationalOperator: '<S78>/Compare'
   *  Reshape: '<S77>/Reshape'
   *  Sum: '<S77>/Sum'
   */
  if (fabs((((((rtu_dcm[0] * rtu_dcm[4] * rtu_dcm[8] - rtu_dcm[0] * rtu_dcm[5] *
                rtu_dcm[7]) - rtu_dcm[1] * rtu_dcm[3] * rtu_dcm[8]) + rtu_dcm[2]
              * rtu_dcm[3] * rtu_dcm[7]) + rtu_dcm[1] * rtu_dcm[5] * rtu_dcm[6])
            - rtu_dcm[2] * rtu_dcm[4] * rtu_dcm[6]) - 1.0) > rtp_tolerance) {
    /* Outputs for IfAction SubSystem: '<S64>/If Not Proper' incorporates:
     *  ActionPort: '<S67>/Action Port'
     */
    /* If: '<S67>/If' incorporates:
     *  Constant: '<S67>/Constant'
     */
    if (rtp_action == 2) {
      /* Outputs for IfAction SubSystem: '<S67>/Warning' incorporates:
       *  ActionPort: '<S75>/Action Port'
       */
      /* Assertion: '<S75>/Assertion' incorporates:
       *  Constant: '<S67>/Constant1'
       */
      utAssert(false);

      /* End of Outputs for SubSystem: '<S67>/Warning' */
    } else if (rtp_action == 3) {
      /* Outputs for IfAction SubSystem: '<S67>/Error' incorporates:
       *  ActionPort: '<S73>/Action Port'
       */
      /* Assertion: '<S73>/Assertion' incorporates:
       *  Constant: '<S67>/Constant1'
       */
      utAssert(false);

      /* End of Outputs for SubSystem: '<S67>/Error' */
    }

    /* End of If: '<S67>/If' */
    /* End of Outputs for SubSystem: '<S64>/If Not Proper' */
  } else if (tmp) {
    /* Outputs for IfAction SubSystem: '<S64>/Else If Not Orthogonal' incorporates:
     *  ActionPort: '<S65>/Action Port'
     */
    /* If: '<S65>/If' incorporates:
     *  Constant: '<S65>/Constant'
     */
    if (rtp_action == 2) {
      /* Outputs for IfAction SubSystem: '<S65>/Warning' incorporates:
       *  ActionPort: '<S72>/Action Port'
       */
      /* Assertion: '<S72>/Assertion' incorporates:
       *  Constant: '<S65>/Constant1'
       */
      utAssert(false);

      /* End of Outputs for SubSystem: '<S65>/Warning' */
    } else if (rtp_action == 3) {
      /* Outputs for IfAction SubSystem: '<S65>/Error' incorporates:
       *  ActionPort: '<S70>/Action Port'
       */
      /* Assertion: '<S70>/Assertion' incorporates:
       *  Constant: '<S65>/Constant1'
       */
      utAssert(false);

      /* End of Outputs for SubSystem: '<S65>/Error' */
    }

    /* End of If: '<S65>/If' */
    /* End of Outputs for SubSystem: '<S64>/Else If Not Orthogonal' */
  }

  /* End of If: '<S64>/If' */
}

/*
 * Output and update for atomic system:
 *    '<S136>/Cold Start & Closed-loop Sync1'
 *    '<S137>/Cold Start & Closed-loop Sync1'
 *    '<S138>/Cold Start & Closed-loop Sync1'
 *    '<S139>/Cold Start & Closed-loop Sync1'
 */
void CJ_Gaz_ColdStartClosedloopSync1(real_T rtu_running_speed, real_T
  rtu_throttle, real_T rtu_time, real_T *rty_rpm,
  DW_ColdStartClosedloopSync1_C_T *localDW)
{
  boolean_T active;
  active = (rtu_throttle > 0.040441377924248616);
  if (!localDW->initialized_not_empty) {
    localDW->initialized_not_empty = true;
    localDW->previous_active = active;
    localDW->previous_rpm = 0.0;
    localDW->has_start = active;
    localDW->start_time = rtu_time;
    localDW->coast_start_time = rtu_time;
    *rty_rpm = 0.0;
  } else {
    boolean_T tmp;
    if (active && (!localDW->previous_active) && (localDW->previous_rpm <= 1.0))
    {
      localDW->start_time = rtu_time;
      localDW->has_start = true;
    }

    tmp = !active;
    if (tmp && localDW->previous_active) {
      localDW->coast_start_time = rtu_time;
    }

    if (localDW->has_start) {
      real_T age;
      real_T gate;
      age = rtu_time - localDW->start_time;
      gate = 1.0 / (exp(fmin(100.0, fmax(-100.0, -(age - 0.35) / 0.04))) + 1.0);
      if (tmp) {
        real_T coast_age;
        coast_age = rtu_time - localDW->coast_start_time;
        if (coast_age < 2.1) {
          *rty_rpm = fmax((1.0 - exp(-age / 0.069999999999999993)) * 0.0 * (1.0
            - gate) + rtu_running_speed * gate, exp(-coast_age / 0.55) * 400.0 +
                          162.0);
        } else {
          *rty_rpm = 0.0;
        }
      } else {
        *rty_rpm = (1.0 - exp(-age / 0.069999999999999993)) * 250.0 * (1.0 -
          gate) + rtu_running_speed * gate;
      }
    } else {
      *rty_rpm = rtu_running_speed;
    }

    localDW->previous_active = active;
    localDW->previous_rpm = *rty_rpm;
  }
}

real_T rt_powd_snf(real_T u0, real_T u1)
{
  real_T y;
  if (rtIsNaN(u0) || rtIsNaN(u1)) {
    y = (rtNaN);
  } else {
    real_T tmp;
    real_T tmp_0;
    tmp = fabs(u0);
    tmp_0 = fabs(u1);
    if (rtIsInf(u1)) {
      if (tmp == 1.0) {
        y = 1.0;
      } else if (tmp > 1.0) {
        if (u1 > 0.0) {
          y = (rtInf);
        } else {
          y = 0.0;
        }
      } else if (u1 > 0.0) {
        y = 0.0;
      } else {
        y = (rtInf);
      }
    } else if (tmp_0 == 0.0) {
      y = 1.0;
    } else if (tmp_0 == 1.0) {
      if (u1 > 0.0) {
        y = u0;
      } else {
        y = 1.0 / u0;
      }
    } else if (u1 == 2.0) {
      y = u0 * u0;
    } else if ((u1 == 0.5) && (u0 >= 0.0)) {
      y = sqrt(u0);
    } else if ((u0 < 0.0) && (u1 > floor(u1))) {
      y = (rtNaN);
    } else {
      y = pow(u0, u1);
    }
  }

  return y;
}

/*
 * Output and update for atomic system:
 *    '<S142>/VoltageCorrection'
 *    '<S148>/VoltageCorrection'
 *    '<S154>/VoltageCorrection'
 *    '<S160>/VoltageCorrection'
 */
void CJ_Gazebo_Pla_VoltageCorrection(real_T rtu_exponent, real_T rtu_voltage,
  real_T *rty_factor)
{
  *rty_factor = rt_powd_snf(rtu_voltage / 48.0, rtu_exponent);
}

real_T rt_atan2d_snf(real_T u0, real_T u1)
{
  real_T y;
  if (rtIsNaN(u0) || rtIsNaN(u1)) {
    y = (rtNaN);
  } else if (rtIsInf(u0) && rtIsInf(u1)) {
    int32_T tmp;
    int32_T tmp_0;
    if (u0 > 0.0) {
      tmp = 1;
    } else {
      tmp = -1;
    }

    if (u1 > 0.0) {
      tmp_0 = 1;
    } else {
      tmp_0 = -1;
    }

    y = atan2(tmp, tmp_0);
  } else if (u1 == 0.0) {
    if (u0 > 0.0) {
      y = RT_PI / 2.0;
    } else if (u0 < 0.0) {
      y = -(RT_PI / 2.0);
    } else {
      y = 0.0;
    }
  } else {
    y = atan2(u0, u1);
  }

  return y;
}

real_T rt_hypotd_snf(real_T u0, real_T u1)
{
  real_T a;
  real_T b;
  real_T y;
  a = fabs(u0);
  b = fabs(u1);
  if (a < b) {
    a /= b;
    y = sqrt(a * a + 1.0) * b;
  } else if (a > b) {
    b /= a;
    y = sqrt(b * b + 1.0) * a;
  } else if (rtIsNaN(b)) {
    y = (rtNaN);
  } else {
    y = a * 1.4142135623730951;
  }

  return y;
}

/* Model output function */
void CJ_Gazebo_Plant_output(void)
{
  __m128d tmp_4;
  __m128d tmp_6;
  __m128d tmp_7;
  __m128d tmp_8;
  __m128d tmp_9;
  __m128d tmp_a;
  __m128d tmp_b;
  __m128d tmp_c;
  real_T tmp_2[16];
  real_T VectorConcatenate[9];
  real_T VectorConcatenate_o[9];
  real_T rtb_ElementProduct_c[9];
  real_T rtb_Transpose1[9];
  real_T rtb_ElementProduct[6];
  real_T rtb_ElementProduct_b[6];
  real_T rtb_q_norm[4];
  real_T Integrator_RateB[3];
  real_T Product1[3];
  real_T fractions[3];
  real_T rtb_Add2[3];
  real_T rtb_Add4[3];
  real_T rtb_Add_ah[3];
  real_T rtb_Add_gl[3];
  real_T rtb_F_b_N[3];
  real_T rtb_Integrator_VelB[3];
  real_T rtb_M_b_Nm[3];
  real_T rtb_MatrixMultiply1_k[3];
  real_T rtb_MatrixMultiply3[3];
  real_T tmp_5[2];
  real_T F1;
  real_T Integrator;
  real_T Integrator_PosE_idx_0;
  real_T Integrator_PosE_idx_1;
  real_T Integrator_PosE_idx_2;
  real_T Integrator_ks;
  real_T Product1_0;
  real_T Product1_1;
  real_T Product1_2;
  real_T VectorConcatenate_0;
  real_T absxk;
  real_T environment_gravity_ned_mps2;
  real_T environment_gravity_ned_mps2_0;
  real_T environment_gravity_ned_mps2_1;
  real_T rtb_Add2_tmp;
  real_T rtb_Add2_tmp_0;
  real_T rtb_Add2_tmp_1;
  real_T rtb_Add2_tmp_2;
  real_T rtb_Add4_0;
  real_T rtb_Add4_1;
  real_T rtb_Atan;
  real_T rtb_Atan2;
  real_T rtb_Divide1;
  real_T rtb_Gain_e;
  real_T rtb_Gain_eh;
  real_T rtb_Gain_i;
  real_T rtb_Gain_m;
  real_T rtb_Integrator_VelB_tmp;
  real_T rtb_MatrixMultiply1_k_0;
  real_T rtb_MatrixMultiply1_k_1;
  real_T rtb_MatrixMultiply1_k_2;
  real_T rtb_MatrixMultiply2_0;
  real_T rtb_MatrixMultiply2_1;
  real_T rtb_MatrixMultiply2_2;
  real_T rtb_MatrixMultiply3_0;
  real_T rtb_MatrixMultiply3_1;
  real_T rtb_MatrixMultiply3_2;
  real_T rtb_Sqrt;
  real_T rtb_Switch;
  real_T rtb_Switch_bm;
  real_T rtb_Switch_j;
  real_T rtb_Switch_p;
  real_T rtb_Transpose1_tmp;
  real_T rtb_Transpose1_tmp_0;
  real_T rtb_Transpose1_tmp_1;
  real_T rtb_Transpose1_tmp_2;
  real_T rtb_UnaryMinus_f;
  real_T rtb_sincos_o1_0;
  real_T rtb_sincos_o1_1;
  real_T rtb_sincos_o1_idx_0;
  real_T rtb_sincos_o2_idx_0;
  real_T rtb_sincos_o2_idx_1;
  real_T scale;
  real_T t;
  real_T tmp_3;
  real_T z;
  int32_T Product1_tmp;
  int32_T i;
  uint32_T bpIndices[3];
  uint32_T bpIndices_0[3];
  uint32_T bpIndices_1[3];
  uint32_T bpIndices_2[3];
  int8_T rtAction;
  int8_T rtPrevAction;
  boolean_T tmp;
  boolean_T tmp_0;
  boolean_T tmp_1;
  if (rtmIsMajorTimeStep(CJ_Gazebo_Plant_M)) {
    /* set solver stop time */
    rtsiSetSolverStopTime(&CJ_Gazebo_Plant_M->solverInfo,
                          ((CJ_Gazebo_Plant_M->Timing.clockTick0+1)*
      CJ_Gazebo_Plant_M->Timing.stepSize0));
  }                                    /* end MajorTimeStep */

  /* Update absolute time of base rate at minor time step */
  if (rtmIsMinorTimeStep(CJ_Gazebo_Plant_M)) {
    CJ_Gazebo_Plant_M->Timing.t[0] = rtsiGetT(&CJ_Gazebo_Plant_M->solverInfo);
  }

  /* Integrator: '<S27>/Integrator4' incorporates:
   *  Inport: '<Root>/nav_init'
   */
  if (CJ_Gazebo_Plant_DW.Integrator4_DWORK1) {
    CJ_Gazebo_Plant_X.Integrator4_CSTATE[0] =
      CJ_Gazebo_Plant_U.nav_init.attitude_q_nb[0];
    CJ_Gazebo_Plant_X.Integrator4_CSTATE[1] =
      CJ_Gazebo_Plant_U.nav_init.attitude_q_nb[1];
    CJ_Gazebo_Plant_X.Integrator4_CSTATE[2] =
      CJ_Gazebo_Plant_U.nav_init.attitude_q_nb[2];
    CJ_Gazebo_Plant_X.Integrator4_CSTATE[3] =
      CJ_Gazebo_Plant_U.nav_init.attitude_q_nb[3];
  }

  /* MATLAB Function: '<S27>/MATLAB Function2' incorporates:
   *  Integrator: '<S27>/Integrator4'
   */
  scale = 3.3121686421112381E-170;
  absxk = fabs(CJ_Gazebo_Plant_X.Integrator4_CSTATE[0]);
  if (absxk > 3.3121686421112381E-170) {
    Integrator_PosE_idx_0 = 1.0;
    scale = absxk;
  } else {
    t = absxk / 3.3121686421112381E-170;
    Integrator_PosE_idx_0 = t * t;
  }

  absxk = fabs(CJ_Gazebo_Plant_X.Integrator4_CSTATE[1]);
  if (absxk > scale) {
    t = scale / absxk;
    Integrator_PosE_idx_0 = Integrator_PosE_idx_0 * t * t + 1.0;
    scale = absxk;
  } else {
    t = absxk / scale;
    Integrator_PosE_idx_0 += t * t;
  }

  absxk = fabs(CJ_Gazebo_Plant_X.Integrator4_CSTATE[2]);
  if (absxk > scale) {
    t = scale / absxk;
    Integrator_PosE_idx_0 = Integrator_PosE_idx_0 * t * t + 1.0;
    scale = absxk;
  } else {
    t = absxk / scale;
    Integrator_PosE_idx_0 += t * t;
  }

  absxk = fabs(CJ_Gazebo_Plant_X.Integrator4_CSTATE[3]);
  if (absxk > scale) {
    t = scale / absxk;
    Integrator_PosE_idx_0 = Integrator_PosE_idx_0 * t * t + 1.0;
    scale = absxk;
  } else {
    t = absxk / scale;
    Integrator_PosE_idx_0 += t * t;
  }

  tmp_7 = _mm_set1_pd(scale * sqrt(Integrator_PosE_idx_0));

  /* Integrator: '<S27>/Integrator4' */
  tmp_6 = _mm_div_pd(_mm_loadu_pd(&CJ_Gazebo_Plant_X.Integrator4_CSTATE[0]),
                     tmp_7);

  /* MATLAB Function: '<S27>/MATLAB Function2' */
  _mm_storeu_pd(&rtb_q_norm[0], tmp_6);

  /* Integrator: '<S27>/Integrator4' */
  tmp_7 = _mm_div_pd(_mm_loadu_pd(&CJ_Gazebo_Plant_X.Integrator4_CSTATE[2]),
                     tmp_7);

  /* MATLAB Function: '<S27>/MATLAB Function2' */
  _mm_storeu_pd(&rtb_q_norm[2], tmp_7);

  /* MATLAB Function: '<S27>/MATLAB Function3' */
  t = rtb_q_norm[2] * rtb_q_norm[2];
  scale = rt_atan2d_snf((rtb_q_norm[0] * rtb_q_norm[1] + rtb_q_norm[2] *
    rtb_q_norm[3]) * 2.0, 1.0 - (rtb_q_norm[1] * rtb_q_norm[1] + t) * 2.0);
  absxk = asin((rtb_q_norm[0] * rtb_q_norm[2] - rtb_q_norm[1] * rtb_q_norm[3]) *
               2.0);
  t = rt_atan2d_snf((rtb_q_norm[0] * rtb_q_norm[3] + rtb_q_norm[1] * rtb_q_norm
                     [2]) * 2.0, 1.0 - (rtb_q_norm[3] * rtb_q_norm[3] + t) * 2.0);

  /* Trigonometry: '<S21>/sincos' incorporates:
   *  Constant: '<S5>/ModelParam.uavMass'
   *  Inport: '<Root>/environment'
   *  MATLAB Function: '<S5>/MATLAB Function'
   *  Product: '<S6>/Product1'
   *  SignalConversion generated from: '<S21>/sincos'
   *  Trigonometry: '<S33>/sincos'
   */
  z = sin(t);
  rtb_Add2_tmp = cos(t);
  rtb_Integrator_VelB[1] = sin(absxk);
  rtb_Add2_tmp_2 = cos(absxk);
  rtb_Integrator_VelB_tmp = sin(scale);
  rtb_Add2_tmp_1 = cos(scale);
  _mm_storeu_pd(&tmp_5[0], _mm_mul_pd(_mm_set_pd(rtb_Add2_tmp, 5.0), _mm_set_pd
    (rtb_Add2_tmp_2, CJ_Gazebo_Plant_U.environment.gravity_ned_mps2[2])));

  /* Product: '<S6>/Product1' */
  Product1[2] = tmp_5[0];

  /* Concatenate: '<S26>/Vector Concatenate' incorporates:
   *  Fcn: '<S21>/Fcn11'
   */
  VectorConcatenate[0] = tmp_5[1];

  /* Trigonometry: '<S21>/sincos' */
  tmp_7 = _mm_set_pd(rtb_Add2_tmp_1, rtb_Integrator_VelB_tmp);

  /* Fcn: '<S21>/Fcn21' */
  tmp_6 = _mm_mul_pd(_mm_set1_pd(rtb_Integrator_VelB[1]), tmp_7);

  /* Trigonometry: '<S21>/sincos' */
  tmp_8 = _mm_set1_pd(z);
  tmp_9 = _mm_set1_pd(rtb_Add2_tmp);
  tmp_a = _mm_set_pd(rtb_Integrator_VelB_tmp, rtb_Add2_tmp_1);
  tmp_c = _mm_set_pd(1.0, -1.0);

  /* Concatenate: '<S26>/Vector Concatenate' incorporates:
   *  Fcn: '<S21>/Fcn21'
   */
  _mm_storeu_pd(&VectorConcatenate[1], _mm_add_pd(_mm_mul_pd(tmp_6, tmp_9),
    _mm_mul_pd(_mm_mul_pd(tmp_8, tmp_a), tmp_c)));

  /* Fcn: '<S21>/Fcn12' incorporates:
   *  Concatenate: '<S26>/Vector Concatenate'
   *  Trigonometry: '<S21>/sincos'
   */
  VectorConcatenate[3] = z * rtb_Add2_tmp_2;
  tmp_b = _mm_set_pd(-1.0, 1.0);

  /* Concatenate: '<S26>/Vector Concatenate' incorporates:
   *  Fcn: '<S21>/Fcn22'
   */
  _mm_storeu_pd(&VectorConcatenate[4], _mm_add_pd(_mm_mul_pd(tmp_6, tmp_8),
    _mm_mul_pd(_mm_mul_pd(tmp_9, tmp_a), tmp_b)));

  /* Fcn: '<S21>/Fcn13' incorporates:
   *  Concatenate: '<S26>/Vector Concatenate'
   */
  VectorConcatenate[6] = -rtb_Integrator_VelB[1];

  /* Concatenate: '<S26>/Vector Concatenate' incorporates:
   *  Fcn: '<S21>/Fcn23'
   *  Trigonometry: '<S21>/sincos'
   */
  _mm_storeu_pd(&VectorConcatenate[7], _mm_mul_pd(_mm_set1_pd(rtb_Add2_tmp_2),
    tmp_7));

  /* Integrator: '<S5>/Integrator_RateB' incorporates:
   *  Inport: '<Root>/nav_init'
   */
  if (CJ_Gazebo_Plant_DW.Integrator_RateB_DWORK1) {
    CJ_Gazebo_Plant_X.Integrator_RateB_CSTATE[0] =
      CJ_Gazebo_Plant_U.nav_init.body_rates_rps[0];
    CJ_Gazebo_Plant_X.Integrator_RateB_CSTATE[1] =
      CJ_Gazebo_Plant_U.nav_init.body_rates_rps[1];
    CJ_Gazebo_Plant_X.Integrator_RateB_CSTATE[2] =
      CJ_Gazebo_Plant_U.nav_init.body_rates_rps[2];
  }

  /* Integrator: '<S5>/Integrator_RateB' */
  Integrator_RateB[0] = CJ_Gazebo_Plant_X.Integrator_RateB_CSTATE[0];
  Integrator_RateB[1] = CJ_Gazebo_Plant_X.Integrator_RateB_CSTATE[1];
  Integrator_RateB[2] = CJ_Gazebo_Plant_X.Integrator_RateB_CSTATE[2];

  /* Integrator: '<S5>/Integrator_PosE' incorporates:
   *  Inport: '<Root>/nav_init'
   */
  if (CJ_Gazebo_Plant_DW.Integrator_PosE_DWORK1) {
    CJ_Gazebo_Plant_X.Integrator_PosE_CSTATE[0] =
      CJ_Gazebo_Plant_U.nav_init.position_ned_m[0];
    CJ_Gazebo_Plant_X.Integrator_PosE_CSTATE[1] =
      CJ_Gazebo_Plant_U.nav_init.position_ned_m[1];
    CJ_Gazebo_Plant_X.Integrator_PosE_CSTATE[2] =
      CJ_Gazebo_Plant_U.nav_init.position_ned_m[2];
  }

  /* Integrator: '<S5>/Integrator_PosE' */
  Integrator_PosE_idx_0 = CJ_Gazebo_Plant_X.Integrator_PosE_CSTATE[0];
  Integrator_PosE_idx_1 = CJ_Gazebo_Plant_X.Integrator_PosE_CSTATE[1];
  Integrator_PosE_idx_2 = CJ_Gazebo_Plant_X.Integrator_PosE_CSTATE[2];

  /* Integrator: '<S5>/Integrator_VelB' incorporates:
   *  Inport: '<Root>/nav_init'
   */
  if (CJ_Gazebo_Plant_DW.Integrator_VelB_DWORK1) {
    CJ_Gazebo_Plant_X.Integrator_VelB_CSTATE[0] =
      CJ_Gazebo_Plant_U.nav_init.velocity_body_mps[0];
    CJ_Gazebo_Plant_X.Integrator_VelB_CSTATE[1] =
      CJ_Gazebo_Plant_U.nav_init.velocity_body_mps[1];
    CJ_Gazebo_Plant_X.Integrator_VelB_CSTATE[2] =
      CJ_Gazebo_Plant_U.nav_init.velocity_body_mps[2];
  }

  for (i = 0; i < 3; i++) {
    rtb_Integrator_VelB[i] = CJ_Gazebo_Plant_X.Integrator_VelB_CSTATE[i];

    /* Product: '<S5>/Matrix Multiply2' incorporates:
     *  Concatenate: '<S26>/Vector Concatenate'
     *  Math: '<S5>/Transpose'
     */
    CJ_Gazebo_Plant_B.MatrixMultiply2[i] = (VectorConcatenate[3 * i + 1] *
      CJ_Gazebo_Plant_X.Integrator_VelB_CSTATE[1] + VectorConcatenate[3 * i] *
      CJ_Gazebo_Plant_X.Integrator_VelB_CSTATE[0]) + VectorConcatenate[3 * i + 2]
      * CJ_Gazebo_Plant_X.Integrator_VelB_CSTATE[2];
  }

  /* End of Integrator: '<S5>/Integrator_VelB' */

  /* Product: '<S120>/u(5)*u(6)' incorporates:
   *  Concatenate: '<S129>/Vector Concatenate'
   */
  VectorConcatenate_o[0] = rtb_Add2_tmp;

  /* Product: '<S123>/u(6)*u(1)*u(2)' incorporates:
   *  Product: '<S126>/u(2)*u(4)*u(6)'
   *  Product: '<S127>/u(1)*u(6)'
   */
  rtb_sincos_o1_idx_0 = 0.0 * rtb_Add2_tmp;

  /* Sum: '<S123>/Sum' incorporates:
   *  Concatenate: '<S129>/Vector Concatenate'
   *  Product: '<S123>/u(6)*u(1)*u(2)'
   */
  VectorConcatenate_o[1] = rtb_sincos_o1_idx_0 * 0.0 - z;

  /* Product: '<S126>/u(1)*u(3)' incorporates:
   *  Product: '<S124>/u(1)*u(2)*u(3)'
   *  Product: '<S127>/u(2)*u(3)*u(4)'
   */
  Integrator_ks = 0.0 * z;

  /* Sum: '<S126>/Sum' incorporates:
   *  Concatenate: '<S129>/Vector Concatenate'
   *  Product: '<S126>/u(1)*u(3)'
   */
  VectorConcatenate_o[2] = Integrator_ks + rtb_sincos_o1_idx_0;

  /* Product: '<S121>/u(3)*u(5)' incorporates:
   *  Concatenate: '<S129>/Vector Concatenate'
   */
  VectorConcatenate_o[3] = z;

  /* Sum: '<S124>/Sum' incorporates:
   *  Concatenate: '<S129>/Vector Concatenate'
   */
  VectorConcatenate_o[4] = Integrator_ks + rtb_Add2_tmp;

  /* Sum: '<S127>/Sum' incorporates:
   *  Concatenate: '<S129>/Vector Concatenate'
   */
  VectorConcatenate_o[5] = Integrator_ks - rtb_sincos_o1_idx_0;

  /* UnaryMinus: '<S122>/Unary Minus' incorporates:
   *  Concatenate: '<S129>/Vector Concatenate'
   */
  VectorConcatenate_o[6] = -0.0;

  /* Product: '<S125>/u(1)*u(5)' incorporates:
   *  Concatenate: '<S129>/Vector Concatenate'
   */
  VectorConcatenate_o[7] = 0.0;

  /* Product: '<S128>/u(4)*u(5)' incorporates:
   *  Concatenate: '<S129>/Vector Concatenate'
   */
  VectorConcatenate_o[8] = 1.0;

  /* Sum: '<S82>/Add' */
  rtb_Add2_tmp += VectorConcatenate_o[4];

  /* If: '<S32>/If' */
  rtPrevAction = CJ_Gazebo_Plant_DW.If_ActiveSubsystem;

  /* If: '<S40>/If1' incorporates:
   *  If: '<S31>/If'
   *  If: '<S32>/If'
   *  If: '<S81>/If1'
   */
  tmp = rtsiIsModeUpdateTimeStep(&CJ_Gazebo_Plant_M->solverInfo);

  /* If: '<S32>/If' incorporates:
   *  Merge: '<S32>/Merge'
   *  Sum: '<S82>/Add'
   */
  if (tmp) {
    rtAction = (int8_T)!(rtb_Add2_tmp + 1.0 > 0.0);
    CJ_Gazebo_Plant_DW.If_ActiveSubsystem = rtAction;
  } else {
    rtAction = CJ_Gazebo_Plant_DW.If_ActiveSubsystem;
  }

  if (rtPrevAction != rtAction) {
    rtsiSetBlockStateForSolverChangedAtMajorStep(&CJ_Gazebo_Plant_M->solverInfo,
      true);
  }

  if (rtAction == 0) {
    /* Outputs for IfAction SubSystem: '<S32>/Positive Trace' incorporates:
     *  ActionPort: '<S80>/Action Port'
     */
    CJ_Gazebo_Plant_PositiveTrace(rtb_Add2_tmp + 1.0, VectorConcatenate_o,
      &CJ_Gazebo_Plant_B.Merge[0], &CJ_Gazebo_Plant_B.Merge[1]);

    /* End of Outputs for SubSystem: '<S32>/Positive Trace' */
  } else {
    /* Outputs for IfAction SubSystem: '<S32>/Negative Trace' incorporates:
     *  ActionPort: '<S79>/Action Port'
     */
    CJ_Gazebo_Plant_NegativeTrace(CJ_Gazebo_Plant_M, VectorConcatenate_o,
      &CJ_Gazebo_Plant_B.Merge[0], &CJ_Gazebo_Plant_B.Merge[1],
      &CJ_Gazebo_Plant_B.Merge[2], &CJ_Gazebo_Plant_B.Merge[3],
      &CJ_Gazebo_Plant_B.Merge[0], &CJ_Gazebo_Plant_B.Merge[1],
      &CJ_Gazebo_Plant_B.Merge[2], &CJ_Gazebo_Plant_B.Merge[3],
      &CJ_Gazebo_Plant_B.Merge[0], &CJ_Gazebo_Plant_B.Merge[1],
      &CJ_Gazebo_Plant_B.Merge[2], &CJ_Gazebo_Plant_B.Merge[3],
      &CJ_Gazebo_Plant_DW.NegativeTrace_b);

    /* End of Outputs for SubSystem: '<S32>/Negative Trace' */
  }

  /* Sum: '<S131>/Sum' incorporates:
   *  Product: '<S131>/Product'
   *  Product: '<S131>/Product1'
   *  Product: '<S131>/Product2'
   *  Product: '<S131>/Product3'
   */
  rtb_Atan = ((CJ_Gazebo_Plant_B.Merge[0] * CJ_Gazebo_Plant_B.Merge[0] +
               CJ_Gazebo_Plant_B.Merge[1] * CJ_Gazebo_Plant_B.Merge[1]) +
              CJ_Gazebo_Plant_B.Merge[2] * CJ_Gazebo_Plant_B.Merge[2]) +
    CJ_Gazebo_Plant_B.Merge[3] * CJ_Gazebo_Plant_B.Merge[3];

  /* Product: '<S35>/Divide' */
  rtb_Divide1 = CJ_Gazebo_Plant_B.Merge[0] / rtb_Atan;

  /* Sum: '<S41>/Add' */
  rtb_Add2_tmp = (VectorConcatenate[0] + VectorConcatenate[4]) +
    VectorConcatenate[8];

  /* If: '<S31>/If' incorporates:
   *  Merge: '<S31>/Merge'
   *  Sum: '<S41>/Add'
   */
  rtPrevAction = CJ_Gazebo_Plant_DW.If_ActiveSubsystem_j;
  if (tmp) {
    rtAction = (int8_T)!(rtb_Add2_tmp > 0.0);
    CJ_Gazebo_Plant_DW.If_ActiveSubsystem_j = rtAction;
  } else {
    rtAction = CJ_Gazebo_Plant_DW.If_ActiveSubsystem_j;
  }

  if (rtPrevAction != rtAction) {
    rtsiSetBlockStateForSolverChangedAtMajorStep(&CJ_Gazebo_Plant_M->solverInfo,
      true);
  }

  if (rtAction == 0) {
    /* Outputs for IfAction SubSystem: '<S31>/Positive Trace' incorporates:
     *  ActionPort: '<S39>/Action Port'
     */
    CJ_Gazebo_Plant_PositiveTrace(rtb_Add2_tmp, VectorConcatenate,
      &CJ_Gazebo_Plant_B.Merge_e[0], &CJ_Gazebo_Plant_B.Merge_e[1]);

    /* End of Outputs for SubSystem: '<S31>/Positive Trace' */
  } else {
    /* Outputs for IfAction SubSystem: '<S31>/Negative Trace' incorporates:
     *  ActionPort: '<S38>/Action Port'
     */
    CJ_Gazebo_Plant_NegativeTrace(CJ_Gazebo_Plant_M, VectorConcatenate,
      &CJ_Gazebo_Plant_B.Merge_e[0], &CJ_Gazebo_Plant_B.Merge_e[1],
      &CJ_Gazebo_Plant_B.Merge_e[2], &CJ_Gazebo_Plant_B.Merge_e[3],
      &CJ_Gazebo_Plant_B.Merge_e[0], &CJ_Gazebo_Plant_B.Merge_e[1],
      &CJ_Gazebo_Plant_B.Merge_e[2], &CJ_Gazebo_Plant_B.Merge_e[3],
      &CJ_Gazebo_Plant_B.Merge_e[0], &CJ_Gazebo_Plant_B.Merge_e[1],
      &CJ_Gazebo_Plant_B.Merge_e[2], &CJ_Gazebo_Plant_B.Merge_e[3],
      &CJ_Gazebo_Plant_DW.NegativeTrace);

    /* End of Outputs for SubSystem: '<S31>/Negative Trace' */
  }

  /* UnaryMinus: '<S130>/Unary Minus1' incorporates:
   *  Product: '<S35>/Divide1'
   *  UnaryMinus: '<S130>/Unary Minus'
   */
  _mm_storeu_pd(&tmp_5[0], _mm_div_pd(_mm_set_pd(-CJ_Gazebo_Plant_B.Merge[2],
    -CJ_Gazebo_Plant_B.Merge[1]), _mm_set1_pd(rtb_Atan)));

  /* Product: '<S35>/Divide3' incorporates:
   *  UnaryMinus: '<S130>/Unary Minus2'
   */
  rtb_Gain_i = -CJ_Gazebo_Plant_B.Merge[3] / rtb_Atan;
  tmp_1 = (rtmIsMajorTimeStep(CJ_Gazebo_Plant_M) &&
           CJ_Gazebo_Plant_M->Timing.TaskCounters.TID[1] == 0);
  if (tmp_1) {
    /* MATLAB Function: '<S6>/MATLAB Function' incorporates:
     *  Inport: '<Root>/environment'
     *  Product: '<S133>/Product'
     *  Product: '<S133>/Product1'
     *  Product: '<S133>/Product2'
     *  Product: '<S133>/Product3'
     *  Product: '<S134>/Product1'
     *  Product: '<S134>/Product2'
     *  Product: '<S134>/Product3'
     *  Product: '<S135>/Product'
     *  Product: '<S135>/Product1'
     *  Product: '<S135>/Product2'
     *  Product: '<S135>/Product3'
     *  Sum: '<S135>/Sum'
     */
    z = Integrator_PosE_idx_2 - CJ_Gazebo_Plant_U.environment.terrain15_m[0];
    if ((z < -0.3) && (CJ_Gazebo_Plant_B.MatrixMultiply2[2] < -0.1) &&
        (CJ_Gazebo_Plant_DW.takeoffFlag < 0.5)) {
      CJ_Gazebo_Plant_DW.takeoffFlag = 1;
      CJ_Gazebo_Plant_DW.landFlag = 0;
    }

    if ((z > -0.05) && (CJ_Gazebo_Plant_B.MatrixMultiply2[2] > 0.1) &&
        (CJ_Gazebo_Plant_DW.landFlag < 0.5)) {
      CJ_Gazebo_Plant_DW.landFlag = 1;
      CJ_Gazebo_Plant_DW.takeoffFlag = 0;
    }

    CJ_Gazebo_Plant_B.F1[0] = 0.0;
    CJ_Gazebo_Plant_B.M1[0] = 0.0;
    CJ_Gazebo_Plant_B.F1[1] = 0.0;
    CJ_Gazebo_Plant_B.M1[1] = 0.0;
    CJ_Gazebo_Plant_B.F1[2] = 0.0;
    CJ_Gazebo_Plant_B.M1[2] = 0.0;
    if (z >= 0.0) {
      if (z < 0.01) {
        CJ_Gazebo_Plant_B.F1[2] = (-Product1[2] - 200.0 * z) - 200.0 *
          CJ_Gazebo_Plant_B.MatrixMultiply2[2];
      } else if (z < 0.03) {
        CJ_Gazebo_Plant_B.F1[2] = (-Product1[2] - 500.0 * z) - 500.0 *
          CJ_Gazebo_Plant_B.MatrixMultiply2[2];
      } else {
        CJ_Gazebo_Plant_B.F1[2] = (-Product1[2] - 1000.0 * z) - 1000.0 *
          CJ_Gazebo_Plant_B.MatrixMultiply2[2];
      }

      tmp_7 = _mm_mul_pd(_mm_set1_pd(-50.0), _mm_loadu_pd
                         (&CJ_Gazebo_Plant_B.MatrixMultiply2[0]));
      _mm_storeu_pd(&CJ_Gazebo_Plant_B.F1[0], tmp_7);
      z = fabs(Product1[2]);
      tmp_7 = _mm_mul_pd(_mm_mul_pd(_mm_sub_pd(_mm_mul_pd(_mm_add_pd(_mm_add_pd
        (_mm_add_pd(_mm_mul_pd(_mm_set1_pd(rtb_Divide1), _mm_loadu_pd
        (&CJ_Gazebo_Plant_B.Merge_e[1])), _mm_mul_pd(_mm_mul_pd(_mm_set1_pd
        (tmp_5[0]), _mm_set_pd(CJ_Gazebo_Plant_B.Merge_e[3],
        CJ_Gazebo_Plant_B.Merge_e[0])), tmp_b)), _mm_mul_pd(_mm_set1_pd(tmp_5[1]),
        _mm_set_pd(CJ_Gazebo_Plant_B.Merge_e[0], CJ_Gazebo_Plant_B.Merge_e[3]))),
        _mm_mul_pd(_mm_mul_pd(_mm_set1_pd(rtb_Gain_i), _mm_set_pd
        (CJ_Gazebo_Plant_B.Merge_e[1], CJ_Gazebo_Plant_B.Merge_e[2])), tmp_c)),
        _mm_set1_pd(-20.0)), _mm_mul_pd(_mm_set1_pd(5.0), _mm_loadu_pd
        (&Integrator_RateB[0]))), _mm_set1_pd(z)), _mm_set1_pd(0.0333));
      _mm_storeu_pd(&CJ_Gazebo_Plant_B.M1[0], tmp_7);
      CJ_Gazebo_Plant_B.M1[2] = ((((rtb_Divide1 * CJ_Gazebo_Plant_B.Merge_e[3] +
        tmp_5[0] * CJ_Gazebo_Plant_B.Merge_e[2]) - tmp_5[1] *
        CJ_Gazebo_Plant_B.Merge_e[1]) + rtb_Gain_i * CJ_Gazebo_Plant_B.Merge_e[0])
        * -20.0 - 5.0 * Integrator_RateB[2]) * z * 0.0333;
    }

    /* End of MATLAB Function: '<S6>/MATLAB Function' */
  }

  /* Product: '<S183>/Element Product' incorporates:
   *  Constant: '<S174>/Constant'
   */
  tmp_7 = _mm_set_pd(Integrator_RateB[2], 0.0);
  _mm_storeu_pd(&rtb_Transpose1[0], _mm_mul_pd(_mm_set_pd(0.0, Integrator_RateB
    [1]), tmp_7));
  tmp_6 = _mm_set_pd(0.0, Integrator_RateB[0]);
  _mm_storeu_pd(&rtb_Transpose1[2], _mm_mul_pd(tmp_6, tmp_7));
  _mm_storeu_pd(&rtb_Transpose1[4], _mm_mul_pd(tmp_6, _mm_set_pd
    (Integrator_RateB[1], 0.0)));

  /* Product: '<S5>/Matrix Multiply4' incorporates:
   *  Inport: '<Root>/environment'
   */
  z = CJ_Gazebo_Plant_U.environment.wind_ned_mps[1];
  rtb_sincos_o1_idx_0 = CJ_Gazebo_Plant_U.environment.wind_ned_mps[0];
  Integrator_ks = CJ_Gazebo_Plant_U.environment.wind_ned_mps[2];
  for (i = 0; i <= 0; i += 2) {
    /* Sum: '<S5>/Add2' incorporates:
     *  Concatenate: '<S26>/Vector Concatenate'
     *  Product: '<S5>/Matrix Multiply4'
     */
    tmp_7 = _mm_loadu_pd(&VectorConcatenate[i + 3]);
    tmp_6 = _mm_loadu_pd(&VectorConcatenate[i]);
    tmp_8 = _mm_loadu_pd(&VectorConcatenate[i + 6]);
    tmp_9 = _mm_loadu_pd(&rtb_Integrator_VelB[i]);
    tmp_7 = _mm_sub_pd(tmp_9, _mm_add_pd(_mm_add_pd(_mm_mul_pd(tmp_7,
      _mm_set1_pd(z)), _mm_mul_pd(tmp_6, _mm_set1_pd(rtb_sincos_o1_idx_0))),
      _mm_mul_pd(tmp_8, _mm_set1_pd(Integrator_ks))));
    _mm_storeu_pd(&rtb_Add2[i], tmp_7);

    /* Sum: '<S183>/Sum' incorporates:
     *  Product: '<S5>/Matrix Multiply4'
     *  Sum: '<S5>/Add2'
     */
    tmp_6 = _mm_loadu_pd(&rtb_Transpose1[i]);
    tmp_8 = _mm_loadu_pd(&rtb_Transpose1[i + 3]);

    /* Sum: '<S174>/Add' incorporates:
     *  Product: '<S5>/Matrix Multiply4'
     *  Sum: '<S183>/Sum'
     *  Sum: '<S5>/Add2'
     */
    _mm_storeu_pd(&rtb_F_b_N[i], _mm_add_pd(_mm_sub_pd(tmp_6, tmp_8), tmp_7));

    /* Product: '<S174>/Matrix Multiply' incorporates:
     *  Product: '<S5>/Matrix Multiply4'
     *  Sum: '<S5>/Add2'
     */
    _mm_storeu_pd(&rtb_MatrixMultiply3[i], _mm_set1_pd(0.0));
  }

  for (i = 2; i < 3; i++) {
    /* Sum: '<S5>/Add2' incorporates:
     *  Concatenate: '<S26>/Vector Concatenate'
     *  Product: '<S5>/Matrix Multiply4'
     */
    Integrator = rtb_Integrator_VelB[i] - ((VectorConcatenate[i + 3] * z +
      VectorConcatenate[i] * rtb_sincos_o1_idx_0) + VectorConcatenate[i + 6] *
      Integrator_ks);
    rtb_Add2[i] = Integrator;

    /* Sum: '<S174>/Add' incorporates:
     *  Sum: '<S183>/Sum'
     */
    rtb_F_b_N[i] = (rtb_Transpose1[i] - rtb_Transpose1[i + 3]) + Integrator;
  }

  /* Product: '<S174>/Matrix Multiply' incorporates:
   *  Concatenate: '<S191>/Vector Concatenate'
   */
  rtb_MatrixMultiply3_0 = 0.0;
  rtb_MatrixMultiply3_1 = 0.0;
  rtb_MatrixMultiply3_2 = 0.0;
  for (i = 0; i < 3; i++) {
    _mm_storeu_pd(&tmp_5[0], _mm_add_pd(_mm_mul_pd(_mm_loadu_pd
      (&CJ_Gazebo_Plant_ConstB.VectorConcatenate[3 * i]), _mm_set1_pd
      (rtb_F_b_N[i])), _mm_set_pd(rtb_MatrixMultiply3_1, rtb_MatrixMultiply3_0)));
    rtb_MatrixMultiply3_0 = tmp_5[0];
    rtb_MatrixMultiply3_1 = tmp_5[1];
    rtb_MatrixMultiply3_2 += CJ_Gazebo_Plant_ConstB.VectorConcatenate[3 * i + 2]
      * rtb_F_b_N[i];
  }

  /* Math: '<S190>/Square' incorporates:
   *  Math: '<S189>/Square2'
   *  Product: '<S174>/Matrix Multiply'
   */
  rtb_Add2_tmp = rtb_MatrixMultiply3_0 * rtb_MatrixMultiply3_0;

  /* Math: '<S190>/Square1' incorporates:
   *  Math: '<S189>/Square'
   *  Product: '<S174>/Matrix Multiply'
   */
  rtb_Gain_m = rtb_MatrixMultiply3_2 * rtb_MatrixMultiply3_2;

  /* Trigonometry: '<S190>/Atan' incorporates:
   *  Gain: '<S185>/Gain'
   *  Gain: '<S186>/Gain'
   *  Math: '<S190>/Square'
   *  Math: '<S190>/Square1'
   *  Product: '<S174>/Matrix Multiply'
   *  Sqrt: '<S190>/Sqrt'
   *  Sum: '<S190>/Add'
   *  Trigonometry: '<S188>/Atan2'
   */
  _mm_storeu_pd(&tmp_5[0], _mm_mul_pd(_mm_set_pd(rt_atan2d_snf
    (rtb_MatrixMultiply3_1, sqrt(rtb_Add2_tmp + rtb_Gain_m)), 57.295779513082323),
    _mm_set_pd(57.295779513082323, rt_atan2d_snf(rtb_MatrixMultiply3_2,
    rtb_MatrixMultiply3_0))));

  /* Gain: '<S186>/Gain' */
  rtb_Gain_i = tmp_5[0];

  /* Gain: '<S185>/Gain' */
  rtb_Gain_eh = tmp_5[1];

  /* SignalConversion generated from: '<S212>/sincos' incorporates:
   *  Gain: '<S209>/Gain1'
   *  Gain: '<S210>/Gain1'
   */
  rtb_sincos_o1_idx_0 = 0.017453292519943295 * tmp_5[0];
  z = 0.017453292519943295 * tmp_5[1];

  /* Trigonometry: '<S212>/sincos' */
  rtb_sincos_o2_idx_0 = cos(rtb_sincos_o1_idx_0);
  rtb_sincos_o1_0 = sin(rtb_sincos_o1_idx_0);
  rtb_sincos_o2_idx_1 = cos(z);
  rtb_sincos_o1_1 = sin(z);

  /* Product: '<S214>/u(3)*u(4)' incorporates:
   *  Product: '<S195>/u(3)*u(4)'
   */
  rtb_Transpose1_tmp = rtb_sincos_o2_idx_0 * rtb_sincos_o2_idx_1;
  rtb_Transpose1[0] = rtb_Transpose1_tmp;

  /* UnaryMinus: '<S217>/Unary Minus' incorporates:
   *  Product: '<S217>/u(2)*u(3)'
   *  Trigonometry: '<S212>/sincos'
   *  UnaryMinus: '<S198>/Unary Minus'
   */
  rtb_Transpose1_tmp_0 = -(rtb_sincos_o2_idx_0 * rtb_sincos_o1_1);
  rtb_Transpose1[1] = rtb_Transpose1_tmp_0;

  /* UnaryMinus: '<S220>/Unary Minus' incorporates:
   *  Trigonometry: '<S212>/sincos'
   */
  rtb_Transpose1[2] = -rtb_sincos_o1_0;

  /* SignalConversion generated from: '<S223>/Vector Concatenate' incorporates:
   *  Trigonometry: '<S212>/sincos'
   */
  rtb_Transpose1[3] = rtb_sincos_o1_1;

  /* SignalConversion generated from: '<S223>/Vector Concatenate' */
  rtb_Transpose1[4] = rtb_sincos_o2_idx_1;

  /* SignalConversion generated from: '<S223>/Vector Concatenate' incorporates:
   *  Constant: '<S221>/Constant'
   */
  rtb_Transpose1[5] = 0.0;

  /* Product: '<S216>/u(1)*u(4)' incorporates:
   *  Product: '<S197>/u(1)*u(4)'
   *  Trigonometry: '<S212>/sincos'
   */
  rtb_Transpose1_tmp_1 = rtb_sincos_o1_0 * rtb_sincos_o2_idx_1;
  rtb_Transpose1[6] = rtb_Transpose1_tmp_1;

  /* UnaryMinus: '<S219>/Unary Minus' incorporates:
   *  Product: '<S219>/u(1)*u(2)'
   *  Trigonometry: '<S212>/sincos'
   *  UnaryMinus: '<S200>/Unary Minus'
   */
  rtb_Transpose1_tmp_2 = -(rtb_sincos_o1_0 * rtb_sincos_o1_1);
  rtb_Transpose1[7] = rtb_Transpose1_tmp_2;

  /* SignalConversion generated from: '<S223>/Vector Concatenate' */
  rtb_Transpose1[8] = rtb_sincos_o2_idx_0;

  /* Sqrt: '<S189>/Sqrt' incorporates:
   *  Math: '<S189>/Square1'
   *  Product: '<S174>/Matrix Multiply'
   *  Sum: '<S189>/Add'
   */
  rtb_UnaryMinus_f = sqrt((rtb_MatrixMultiply3_1 * rtb_MatrixMultiply3_1 +
    rtb_Add2_tmp) + rtb_Gain_m);

  /* Lookup_n-D: '<S168>/CY delta' incorporates:
   *  UnaryMinus: '<S5>/Unary Minus'
   */
  bpIndices[0U] = plook_binca(tmp_5[0], CJ_Gazebo_Plant_ConstP.pooled26, 12U,
    &rtb_MatrixMultiply3_1);
  rtb_M_b_Nm[0U] = rtb_MatrixMultiply3_1;
  bpIndices[1U] = plook_binca(tmp_5[1], CJ_Gazebo_Plant_ConstP.pooled27, 10U,
    &rtb_MatrixMultiply3_1);
  rtb_M_b_Nm[1U] = rtb_MatrixMultiply3_1;
  bpIndices[2U] = plook_binca(rtb_UnaryMinus_f, CJ_Gazebo_Plant_ConstP.pooled28,
    4U, &rtb_MatrixMultiply3_1);
  rtb_M_b_Nm[2U] = rtb_MatrixMultiply3_1;

  /* SignalConversion generated from: '<S180>/Matrix Multiply' incorporates:
   *  Constant: '<S172>/Constant'
   *  Constant: '<S177>/Constant'
   *  Constant: '<S178>/Constant'
   *  Gain: '<S181>/Gain'
   *  Gain: '<S205>/Gain'
   *  Gain: '<S206>/Gain'
   *  Inport: '<Root>/environment'
   *  Lookup_n-D: '<S166>/CD base'
   *  Lookup_n-D: '<S166>/CD delta'
   *  Lookup_n-D: '<S167>/CL base'
   *  Lookup_n-D: '<S167>/CL delta'
   *  Lookup_n-D: '<S168>/CY delta'
   *  Product: '<S172>/Product'
   *  Product: '<S177>/Product'
   *  Product: '<S178>/Product'
   *  Product: '<S181>/Product'
   *  Product: '<S205>/Product'
   *  Product: '<S206>/Product'
   *  Sum: '<S166>/Add'
   *  Sum: '<S167>/Add'
   *  UnaryMinus: '<S164>/Unary Minus1'
   *  UnaryMinus: '<S164>/Unary Minus2'
   */
  rtb_Gain_m = -(CJ_Gazebo_Plant_U.environment.density_kgpm3 * rtb_UnaryMinus_f *
                 rtb_UnaryMinus_f * 0.5 * 0.092 * (look1_binlcapw(tmp_5[0],
    CJ_Gazebo_Plant_ConstP.pooled26, CJ_Gazebo_Plant_ConstP.CDbase_tableData,
    12U) + look2_binlcapw(tmp_5[0], tmp_5[1], CJ_Gazebo_Plant_ConstP.pooled26,
    CJ_Gazebo_Plant_ConstP.pooled27, CJ_Gazebo_Plant_ConstP.CDdelta_tableData,
    CJ_Gazebo_Plant_ConstP.pooled44, 13U)));
  tmp_3 = CJ_Gazebo_Plant_U.environment.density_kgpm3 * rtb_UnaryMinus_f *
    rtb_UnaryMinus_f * 0.5 * 0.092 * intrp3d_la_pw(bpIndices, rtb_M_b_Nm,
    CJ_Gazebo_Plant_ConstP.CYdelta_tableData, CJ_Gazebo_Plant_ConstP.pooled46,
    CJ_Gazebo_Plant_ConstP.pooled45);
  rtb_Add2_tmp = -(CJ_Gazebo_Plant_U.environment.density_kgpm3 *
                   rtb_UnaryMinus_f * rtb_UnaryMinus_f * 0.5 * 0.092 *
                   (look1_binlcapw(tmp_5[0], CJ_Gazebo_Plant_ConstP.pooled26,
    CJ_Gazebo_Plant_ConstP.CLbase_tableData, 12U) + look2_binlcapw(tmp_5[0],
    tmp_5[1], CJ_Gazebo_Plant_ConstP.pooled26, CJ_Gazebo_Plant_ConstP.pooled27,
    CJ_Gazebo_Plant_ConstP.CLdelta_tableData, CJ_Gazebo_Plant_ConstP.pooled44,
    13U)));

  /* Product: '<S180>/Matrix Multiply2' */
  rtb_MatrixMultiply3_0 = 0.0;
  rtb_MatrixMultiply3_1 = 0.0;
  rtb_MatrixMultiply3_2 = 0.0;
  for (i = 0; i < 3; i++) {
    /* Product: '<S180>/Matrix Multiply' incorporates:
     *  Concatenate: '<S204>/Vector Concatenate'
     *  Math: '<S180>/Transpose1'
     *  Product: '<S180>/Matrix Multiply2'
     */
    Product1_tmp = 3 * i + 2;
    Product1[i] = (rtb_Transpose1[3 * i + 1] * tmp_3 + rtb_Transpose1[3 * i] *
                   rtb_Gain_m) + rtb_Transpose1[Product1_tmp] * rtb_Add2_tmp;

    /* Math: '<S180>/Transpose' incorporates:
     *  Product: '<S180>/Matrix Multiply2'
     */
    _mm_storeu_pd(&tmp_5[0], _mm_add_pd(_mm_mul_pd(_mm_loadu_pd
      (&CJ_Gazebo_Plant_ConstB.Transpose[3 * i]), _mm_set1_pd(Product1[i])),
      _mm_set_pd(rtb_MatrixMultiply3_1, rtb_MatrixMultiply3_0)));

    /* Product: '<S180>/Matrix Multiply2' incorporates:
     *  Math: '<S180>/Transpose'
     */
    rtb_MatrixMultiply3_0 = tmp_5[0];
    rtb_MatrixMultiply3_1 = tmp_5[1];
    rtb_MatrixMultiply3_2 += CJ_Gazebo_Plant_ConstB.Transpose[Product1_tmp] *
      Product1[i];
  }

  /* Product: '<S180>/Matrix Multiply2' */
  rtb_MatrixMultiply3[2] = rtb_MatrixMultiply3_2;
  rtb_MatrixMultiply3[1] = rtb_MatrixMultiply3_1;
  rtb_MatrixMultiply3[0] = rtb_MatrixMultiply3_0;

  /* Integrator: '<S144>/Integrator' */
  Integrator = CJ_Gazebo_Plant_X.Integrator_CSTATE;
  tmp_0 = (rtmIsMajorTimeStep(CJ_Gazebo_Plant_M) &&
           CJ_Gazebo_Plant_M->Timing.TaskCounters.TID[2] == 0);
  if (tmp_0) {
    /* MATLAB Function: '<S136>/Cold Start & Closed-loop Sync1' incorporates:
     *  Clock: '<S136>/Clock1'
     *  Inport: '<Root>/motor1'
     *  Integrator: '<S144>/Integrator'
     */
    CJ_Gaz_ColdStartClosedloopSync1(CJ_Gazebo_Plant_X.Integrator_CSTATE,
      CJ_Gazebo_Plant_U.pwm1, CJ_Gazebo_Plant_M->Timing.t[0], &rtb_Gain_m,
      &CJ_Gazebo_Plant_DW.sf_ColdStartClosedloopSync1);

    /* Switch: '<S136>/Switch' */
    rtb_Switch = rtb_Gain_m;

    /* Gain: '<S235>/Gain' incorporates:
     *  Switch: '<S136>/Switch'
     */
    rtb_Switch_p = 0.016666666666666666 * rtb_Gain_m;

    /* Math: '<S235>/Square' */
    CJ_Gazebo_Plant_B.Square = rtb_Switch_p * rtb_Switch_p;
  }

  /* Product: '<S243>/Element Product' incorporates:
   *  Constant: '<S234>/Constant'
   *  Product: '<S289>/Element Product'
   */
  Integrator_ks = Integrator_RateB[1] * 0.09095;

  /* Sum: '<S234>/Add' incorporates:
   *  Constant: '<S234>/Constant'
   *  Product: '<S243>/Element Product'
   *  Sum: '<S243>/Sum'
   *  Sum: '<S257>/Add'
   */
  rtb_Add2_tmp = (Integrator_ks - 0.208151023177884 * Integrator_RateB[2]) +
    rtb_Add2[0];
  rtb_F_b_N[0] = rtb_Add2_tmp;

  /* Product: '<S243>/Element Product' incorporates:
   *  Constant: '<S234>/Constant'
   *  Product: '<S266>/Element Product'
   */
  rtb_Atan = Integrator_RateB[0] * 0.09095;

  /* Sum: '<S234>/Add' incorporates:
   *  Constant: '<S234>/Constant'
   *  Product: '<S243>/Element Product'
   *  Sum: '<S243>/Sum'
   *  Sum: '<S303>/Add'
   */
  rtb_Gain_e = (0.2087025664672095 * Integrator_RateB[2] - rtb_Atan) + rtb_Add2
    [1];
  rtb_F_b_N[1] = rtb_Gain_e;

  /* Product: '<S243>/Element Product' incorporates:
   *  Constant: '<S234>/Constant'
   *  Product: '<S266>/Element Product'
   *  Product: '<S312>/Element Product'
   */
  tmp_3 = Integrator_RateB[0] * 0.208151023177884;
  rtb_Add2_tmp_0 = 0.2087025664672095 * Integrator_RateB[1];

  /* Sum: '<S234>/Add' incorporates:
   *  Product: '<S243>/Element Product'
   *  Sum: '<S243>/Sum'
   */
  rtb_F_b_N[2] = (tmp_3 - rtb_Add2_tmp_0) + rtb_Add2[2];

  /* Product: '<S234>/Matrix Multiply' incorporates:
   *  Concatenate: '<S251>/Vector Concatenate'
   */
  rtb_MatrixMultiply2_0 = 0.0;
  rtb_MatrixMultiply2_1 = 0.0;
  rtb_MatrixMultiply2_2 = 0.0;
  for (i = 0; i < 3; i++) {
    _mm_storeu_pd(&tmp_5[0], _mm_add_pd(_mm_mul_pd(_mm_loadu_pd
      (&CJ_Gazebo_Plant_ConstB.VectorConcatenate_h[3 * i]), _mm_set1_pd
      (rtb_F_b_N[i])), _mm_set_pd(rtb_MatrixMultiply2_1, rtb_MatrixMultiply2_0)));
    rtb_MatrixMultiply2_0 = tmp_5[0];
    rtb_MatrixMultiply2_1 = tmp_5[1];
    rtb_MatrixMultiply2_2 += CJ_Gazebo_Plant_ConstB.VectorConcatenate_h[3 * i +
      2] * rtb_F_b_N[i];
  }

  /* Sqrt: '<S249>/Sqrt' incorporates:
   *  Math: '<S249>/Square'
   *  Math: '<S249>/Square1'
   *  Math: '<S249>/Square2'
   *  Product: '<S234>/Matrix Multiply'
   *  Sum: '<S249>/Add'
   */
  rtb_Sqrt = sqrt((rtb_MatrixMultiply2_0 * rtb_MatrixMultiply2_0 +
                   rtb_MatrixMultiply2_1 * rtb_MatrixMultiply2_1) +
                  rtb_MatrixMultiply2_2 * rtb_MatrixMultiply2_2);
  if (tmp_0) {
    /* Gain: '<S225>/Gain' */
    rtb_Switch_p = 0.016666666666666666 * rtb_Switch;

    /* MinMax: '<S225>/MinMax' incorporates:
     *  Constant: '<S225>/Constant5'
     */
    CJ_Gazebo_Plant_B.MinMax = fmax(rtb_Switch_p, 1.0E-6);
  }

  /* Product: '<S225>/Product' incorporates:
   *  Constant: '<S225>/Constant'
   *  Constant: '<S229>/Constant'
   *  Gain: '<S230>/Gain1'
   *  Gain: '<S246>/Gain'
   *  Product: '<S225>/Divide'
   *  Product: '<S225>/Product1'
   *  Product: '<S234>/Matrix Multiply'
   *  RelationalOperator: '<S229>/Compare'
   *  Trigonometry: '<S225>/Sin'
   *  Trigonometry: '<S248>/Atan2'
   */
  rtb_Divide1 = rtb_Sqrt / 0.381 / CJ_Gazebo_Plant_B.MinMax * (real_T)(rtb_Sqrt >
    0.0) * sin(57.295779513082323 * rt_atan2d_snf(rtb_MatrixMultiply2_2,
    rtb_MatrixMultiply2_0) * 0.017453292519943295);

  /* SignalConversion generated from: '<S231>/Matrix Multiply2' incorporates:
   *  Constant: '<S225>/Constant1'
   *  Constant: '<S225>/Constant2'
   *  Inport: '<Root>/environment'
   *  Lookup_n-D: '<S232>/1-D Lookup Table'
   *  Product: '<S235>/Product'
   *  Product: '<S5>/Divide1'
   */
  rtb_F_b_N[0] = 0.0;
  rtb_F_b_N[1] = 0.0;
  rtb_F_b_N[2] = CJ_Gazebo_Plant_U.environment.density_kgpm3 *
    CJ_Gazebo_Plant_B.Square * CJ_Gazebo_Plant_ConstB.Square2_g * look1_binlcapw
    (rtb_Divide1, CJ_Gazebo_Plant_ConstP.pooled31,
     CJ_Gazebo_Plant_ConstP.pooled30, 49U);

  /* Product: '<S231>/Matrix Multiply2' incorporates:
   *  Math: '<S231>/Transpose'
   */
  rtb_MatrixMultiply2_0 = 0.0;
  rtb_MatrixMultiply2_1 = 0.0;
  rtb_MatrixMultiply2_2 = 0.0;
  for (i = 0; i < 3; i++) {
    _mm_storeu_pd(&tmp_5[0], _mm_add_pd(_mm_mul_pd(_mm_loadu_pd
      (&CJ_Gazebo_Plant_ConstB.Transpose_p[3 * i]), _mm_set1_pd(rtb_F_b_N[i])),
      _mm_set_pd(rtb_MatrixMultiply2_1, rtb_MatrixMultiply2_0)));
    rtb_MatrixMultiply2_0 = tmp_5[0];
    rtb_MatrixMultiply2_1 = tmp_5[1];
    rtb_MatrixMultiply2_2 += CJ_Gazebo_Plant_ConstB.Transpose_p[3 * i + 2] *
      rtb_F_b_N[i];
  }

  rtb_M_b_Nm[2] = rtb_MatrixMultiply2_2;
  rtb_M_b_Nm[1] = rtb_MatrixMultiply2_1;
  rtb_M_b_Nm[0] = rtb_MatrixMultiply2_0;

  /* Integrator: '<S150>/Integrator' */
  rtb_sincos_o1_idx_0 = CJ_Gazebo_Plant_X.Integrator_CSTATE_p;
  if (tmp_0) {
    /* MATLAB Function: '<S137>/Cold Start & Closed-loop Sync1' incorporates:
     *  Clock: '<S137>/Clock1'
     *  Inport: '<Root>/motor2'
     *  Integrator: '<S150>/Integrator'
     */
    CJ_Gaz_ColdStartClosedloopSync1(CJ_Gazebo_Plant_X.Integrator_CSTATE_p,
      CJ_Gazebo_Plant_U.pwm2, CJ_Gazebo_Plant_M->Timing.t[0], &rtb_Gain_m,
      &CJ_Gazebo_Plant_DW.sf_ColdStartClosedloopSync1_j);

    /* Switch: '<S137>/Switch' */
    rtb_Switch_p = rtb_Gain_m;

    /* Gain: '<S258>/Gain' incorporates:
     *  Switch: '<S137>/Switch'
     */
    rtb_Switch_bm = 0.016666666666666666 * rtb_Gain_m;

    /* Math: '<S258>/Square' */
    CJ_Gazebo_Plant_B.Square_k = rtb_Switch_bm * rtb_Switch_bm;
  }

  /* Sum: '<S257>/Add' incorporates:
   *  Constant: '<S257>/Constant'
   *  Product: '<S266>/Element Product'
   *  Sum: '<S266>/Sum'
   *  Sum: '<S280>/Add'
   */
  rtb_F_b_N[0] = rtb_Add2_tmp;
  rtb_Add2_tmp = (-0.20849043443285356 * Integrator_RateB[2] - rtb_Atan) +
    rtb_Add2[1];
  rtb_F_b_N[1] = rtb_Add2_tmp;

  /* Product: '<S266>/Element Product' incorporates:
   *  Constant: '<S257>/Constant'
   *  Product: '<S289>/Element Product'
   */
  rtb_Atan = -0.20849043443285356 * Integrator_RateB[1];

  /* Sum: '<S257>/Add' incorporates:
   *  Product: '<S266>/Element Product'
   *  Sum: '<S266>/Sum'
   */
  rtb_F_b_N[2] = (tmp_3 - rtb_Atan) + rtb_Add2[2];

  /* Product: '<S257>/Matrix Multiply' incorporates:
   *  Concatenate: '<S274>/Vector Concatenate'
   */
  Product1_0 = 0.0;
  Product1_1 = 0.0;
  Product1_2 = 0.0;
  for (i = 0; i < 3; i++) {
    _mm_storeu_pd(&tmp_5[0], _mm_add_pd(_mm_mul_pd(_mm_loadu_pd
      (&CJ_Gazebo_Plant_ConstB.VectorConcatenate_e[3 * i]), _mm_set1_pd
      (rtb_F_b_N[i])), _mm_set_pd(Product1_1, Product1_0)));
    Product1_0 = tmp_5[0];
    Product1_1 = tmp_5[1];
    Product1_2 += CJ_Gazebo_Plant_ConstB.VectorConcatenate_e[3 * i + 2] *
      rtb_F_b_N[i];
  }

  /* Sqrt: '<S272>/Sqrt' incorporates:
   *  Math: '<S272>/Square'
   *  Math: '<S272>/Square1'
   *  Math: '<S272>/Square2'
   *  Product: '<S257>/Matrix Multiply'
   *  Sum: '<S272>/Add'
   */
  rtb_Sqrt = sqrt((Product1_0 * Product1_0 + Product1_1 * Product1_1) +
                  Product1_2 * Product1_2);
  if (tmp_0) {
    /* Gain: '<S226>/Gain' */
    rtb_Switch_bm = 0.016666666666666666 * rtb_Switch_p;

    /* MinMax: '<S226>/MinMax' incorporates:
     *  Constant: '<S226>/Constant5'
     */
    CJ_Gazebo_Plant_B.MinMax_m = fmax(rtb_Switch_bm, 1.0E-6);
  }

  /* Product: '<S226>/Product' incorporates:
   *  Constant: '<S226>/Constant'
   *  Constant: '<S252>/Constant'
   *  Gain: '<S253>/Gain1'
   *  Gain: '<S269>/Gain'
   *  Product: '<S226>/Divide'
   *  Product: '<S226>/Product1'
   *  Product: '<S257>/Matrix Multiply'
   *  RelationalOperator: '<S252>/Compare'
   *  Trigonometry: '<S226>/Sin'
   *  Trigonometry: '<S271>/Atan2'
   */
  rtb_Atan2 = rtb_Sqrt / 0.381 / CJ_Gazebo_Plant_B.MinMax_m * (real_T)(rtb_Sqrt >
    0.0) * sin(57.295779513082323 * rt_atan2d_snf(Product1_2, Product1_0) *
               0.017453292519943295);

  /* SignalConversion generated from: '<S254>/Matrix Multiply2' incorporates:
   *  Constant: '<S226>/Constant1'
   *  Constant: '<S226>/Constant2'
   *  Inport: '<Root>/environment'
   *  Lookup_n-D: '<S255>/1-D Lookup Table'
   *  Product: '<S258>/Product'
   *  Trigonometry: '<S22>/Atan2'
   */
  rtb_F_b_N[0] = 0.0;
  rtb_F_b_N[1] = 0.0;
  rtb_F_b_N[2] = CJ_Gazebo_Plant_U.environment.density_kgpm3 *
    CJ_Gazebo_Plant_B.Square_k * CJ_Gazebo_Plant_ConstB.Square2_i *
    look1_binlcapw(rtb_Atan2, CJ_Gazebo_Plant_ConstP.pooled31,
                   CJ_Gazebo_Plant_ConstP.pooled30, 49U);

  /* Product: '<S254>/Matrix Multiply2' incorporates:
   *  Math: '<S254>/Transpose'
   */
  rtb_MatrixMultiply1_k_0 = 0.0;
  rtb_MatrixMultiply1_k_1 = 0.0;
  rtb_MatrixMultiply1_k_2 = 0.0;
  for (i = 0; i < 3; i++) {
    _mm_storeu_pd(&tmp_5[0], _mm_add_pd(_mm_mul_pd(_mm_loadu_pd
      (&CJ_Gazebo_Plant_ConstB.Transpose_a[3 * i]), _mm_set1_pd(rtb_F_b_N[i])),
      _mm_set_pd(rtb_MatrixMultiply1_k_1, rtb_MatrixMultiply1_k_0)));
    rtb_MatrixMultiply1_k_0 = tmp_5[0];
    rtb_MatrixMultiply1_k_1 = tmp_5[1];
    rtb_MatrixMultiply1_k_2 += CJ_Gazebo_Plant_ConstB.Transpose_a[3 * i + 2] *
      rtb_F_b_N[i];
  }

  rtb_MatrixMultiply1_k[2] = rtb_MatrixMultiply1_k_2;
  rtb_MatrixMultiply1_k[1] = rtb_MatrixMultiply1_k_1;
  rtb_MatrixMultiply1_k[0] = rtb_MatrixMultiply1_k_0;

  /* Integrator: '<S156>/Integrator' */
  z = CJ_Gazebo_Plant_X.Integrator_CSTATE_m;
  if (tmp_0) {
    /* MATLAB Function: '<S138>/Cold Start & Closed-loop Sync1' incorporates:
     *  Clock: '<S138>/Clock1'
     *  Inport: '<Root>/motor3'
     *  Integrator: '<S156>/Integrator'
     */
    CJ_Gaz_ColdStartClosedloopSync1(CJ_Gazebo_Plant_X.Integrator_CSTATE_m,
      CJ_Gazebo_Plant_U.pwm3, CJ_Gazebo_Plant_M->Timing.t[0], &rtb_Gain_m,
      &CJ_Gazebo_Plant_DW.sf_ColdStartClosedloopSync1_b);

    /* Switch: '<S138>/Switch' */
    rtb_Switch_bm = rtb_Gain_m;

    /* Gain: '<S281>/Gain' incorporates:
     *  Switch: '<S138>/Switch'
     */
    rtb_Switch_j = 0.016666666666666666 * rtb_Gain_m;

    /* Math: '<S281>/Square' */
    CJ_Gazebo_Plant_B.Square_ky = rtb_Switch_j * rtb_Switch_j;
  }

  /* Sum: '<S280>/Add' incorporates:
   *  Constant: '<S280>/Constant'
   *  Product: '<S289>/Element Product'
   *  Sum: '<S289>/Sum'
   *  Sum: '<S303>/Add'
   */
  tmp_3 = (Integrator_ks - -0.20904197772217906 * Integrator_RateB[2]) +
    rtb_Add2[0];
  rtb_F_b_N[0] = tmp_3;
  rtb_F_b_N[1] = rtb_Add2_tmp;

  /* Product: '<S289>/Element Product' incorporates:
   *  Constant: '<S280>/Constant'
   *  Product: '<S312>/Element Product'
   */
  rtb_Add2_tmp = Integrator_RateB[0] * -0.20904197772217906;

  /* Sum: '<S280>/Add' incorporates:
   *  Product: '<S289>/Element Product'
   *  Sum: '<S289>/Sum'
   */
  rtb_F_b_N[2] = (rtb_Add2_tmp - rtb_Atan) + rtb_Add2[2];

  /* Product: '<S280>/Matrix Multiply' incorporates:
   *  Concatenate: '<S297>/Vector Concatenate'
   */
  rtb_Add4_0 = 0.0;
  rtb_Sqrt = 0.0;
  rtb_Add4_1 = 0.0;
  for (i = 0; i < 3; i++) {
    _mm_storeu_pd(&tmp_5[0], _mm_add_pd(_mm_mul_pd(_mm_loadu_pd
      (&CJ_Gazebo_Plant_ConstB.VectorConcatenate_pw[3 * i]), _mm_set1_pd
      (rtb_F_b_N[i])), _mm_set_pd(rtb_Sqrt, rtb_Add4_0)));
    rtb_Add4_0 = tmp_5[0];
    rtb_Sqrt = tmp_5[1];
    rtb_Add4_1 += CJ_Gazebo_Plant_ConstB.VectorConcatenate_pw[3 * i + 2] *
      rtb_F_b_N[i];
  }

  /* Sqrt: '<S295>/Sqrt' incorporates:
   *  Math: '<S295>/Square'
   *  Math: '<S295>/Square1'
   *  Math: '<S295>/Square2'
   *  Product: '<S280>/Matrix Multiply'
   *  Sum: '<S295>/Add'
   */
  rtb_Sqrt = sqrt((rtb_Add4_0 * rtb_Add4_0 + rtb_Sqrt * rtb_Sqrt) + rtb_Add4_1 *
                  rtb_Add4_1);
  if (tmp_0) {
    /* Gain: '<S227>/Gain' */
    rtb_Switch_j = 0.016666666666666666 * rtb_Switch_bm;

    /* MinMax: '<S227>/MinMax' incorporates:
     *  Constant: '<S227>/Constant5'
     */
    CJ_Gazebo_Plant_B.MinMax_k = fmax(rtb_Switch_j, 1.0E-6);
  }

  /* Product: '<S227>/Product' incorporates:
   *  Constant: '<S227>/Constant'
   *  Constant: '<S275>/Constant'
   *  Gain: '<S276>/Gain1'
   *  Gain: '<S292>/Gain'
   *  Product: '<S227>/Divide'
   *  Product: '<S227>/Product1'
   *  Product: '<S280>/Matrix Multiply'
   *  RelationalOperator: '<S275>/Compare'
   *  Trigonometry: '<S227>/Sin'
   *  Trigonometry: '<S294>/Atan2'
   */
  rtb_Atan = rtb_Sqrt / 0.381 / CJ_Gazebo_Plant_B.MinMax_k * (real_T)(rtb_Sqrt >
    0.0) * sin(57.295779513082323 * rt_atan2d_snf(rtb_Add4_1, rtb_Add4_0) *
               0.017453292519943295);

  /* SignalConversion generated from: '<S277>/Matrix Multiply2' incorporates:
   *  Constant: '<S227>/Constant1'
   *  Constant: '<S227>/Constant2'
   *  Inport: '<Root>/environment'
   *  Lookup_n-D: '<S278>/1-D Lookup Table'
   *  Product: '<S281>/Product'
   *  Trigonometry: '<S24>/Atan'
   */
  rtb_F_b_N[0] = 0.0;
  rtb_F_b_N[1] = 0.0;
  rtb_F_b_N[2] = CJ_Gazebo_Plant_U.environment.density_kgpm3 *
    CJ_Gazebo_Plant_B.Square_ky * CJ_Gazebo_Plant_ConstB.Square2_p *
    look1_binlcapw(rtb_Atan, CJ_Gazebo_Plant_ConstP.pooled31,
                   CJ_Gazebo_Plant_ConstP.pooled30, 49U);

  /* Product: '<S277>/Matrix Multiply2' incorporates:
   *  Math: '<S277>/Transpose'
   */
  Product1_0 = 0.0;
  Product1_1 = 0.0;
  Product1_2 = 0.0;
  for (i = 0; i < 3; i++) {
    _mm_storeu_pd(&tmp_5[0], _mm_add_pd(_mm_mul_pd(_mm_loadu_pd
      (&CJ_Gazebo_Plant_ConstB.Transpose_n[3 * i]), _mm_set1_pd(rtb_F_b_N[i])),
      _mm_set_pd(Product1_1, Product1_0)));
    Product1_0 = tmp_5[0];
    Product1_1 = tmp_5[1];
    Product1_2 += CJ_Gazebo_Plant_ConstB.Transpose_n[3 * i + 2] * rtb_F_b_N[i];
  }

  Product1[2] = Product1_2;
  Product1[1] = Product1_1;
  Product1[0] = Product1_0;

  /* Integrator: '<S162>/Integrator' */
  Integrator_ks = CJ_Gazebo_Plant_X.Integrator_CSTATE_k;
  if (tmp_0) {
    /* MATLAB Function: '<S139>/Cold Start & Closed-loop Sync1' incorporates:
     *  Clock: '<S139>/Clock1'
     *  Inport: '<Root>/motor4'
     *  Integrator: '<S162>/Integrator'
     */
    CJ_Gaz_ColdStartClosedloopSync1(CJ_Gazebo_Plant_X.Integrator_CSTATE_k,
      CJ_Gazebo_Plant_U.pwm4, CJ_Gazebo_Plant_M->Timing.t[0], &rtb_Gain_m,
      &CJ_Gazebo_Plant_DW.sf_ColdStartClosedloopSync1_l);

    /* Switch: '<S139>/Switch' */
    rtb_Switch_j = rtb_Gain_m;

    /* Gain: '<S305>/Gain' incorporates:
     *  Gain: '<S304>/Gain'
     *  Switch: '<S139>/Switch'
     */
    rtb_Gain_m *= 0.016666666666666666;

    /* Math: '<S304>/Square' */
    CJ_Gazebo_Plant_B.Square_f = rtb_Gain_m * rtb_Gain_m;
  }

  /* Sum: '<S303>/Add' incorporates:
   *  Sum: '<S312>/Sum'
   */
  rtb_F_b_N[0] = tmp_3;
  rtb_F_b_N[1] = rtb_Gain_e;
  rtb_F_b_N[2] = (rtb_Add2_tmp - rtb_Add2_tmp_0) + rtb_Add2[2];

  /* Product: '<S303>/Matrix Multiply' incorporates:
   *  Concatenate: '<S320>/Vector Concatenate'
   */
  rtb_Gain_m = 0.0;
  rtb_Add2_tmp = 0.0;
  tmp_3 = 0.0;
  for (i = 0; i < 3; i++) {
    _mm_storeu_pd(&tmp_5[0], _mm_add_pd(_mm_mul_pd(_mm_loadu_pd
      (&CJ_Gazebo_Plant_ConstB.VectorConcatenate_j[3 * i]), _mm_set1_pd
      (rtb_F_b_N[i])), _mm_set_pd(rtb_Add2_tmp, rtb_Gain_m)));
    rtb_Gain_m = tmp_5[0];
    rtb_Add2_tmp = tmp_5[1];
    tmp_3 += CJ_Gazebo_Plant_ConstB.VectorConcatenate_j[3 * i + 2] * rtb_F_b_N[i];
  }

  /* Sqrt: '<S318>/Sqrt' incorporates:
   *  Math: '<S318>/Square'
   *  Math: '<S318>/Square1'
   *  Math: '<S318>/Square2'
   *  Product: '<S303>/Matrix Multiply'
   *  Sum: '<S318>/Add'
   */
  rtb_Sqrt = sqrt((rtb_Gain_m * rtb_Gain_m + rtb_Add2_tmp * rtb_Add2_tmp) +
                  tmp_3 * tmp_3);
  if (tmp_0) {
    /* MinMax: '<S228>/MinMax' incorporates:
     *  Constant: '<S228>/Constant5'
     *  Gain: '<S228>/Gain'
     */
    CJ_Gazebo_Plant_B.MinMax_a = fmax(0.016666666666666666 * rtb_Switch_j,
      1.0E-6);
  }

  /* Product: '<S228>/Product' incorporates:
   *  Constant: '<S228>/Constant'
   *  Constant: '<S298>/Constant'
   *  Gain: '<S299>/Gain1'
   *  Gain: '<S315>/Gain'
   *  Product: '<S228>/Divide'
   *  Product: '<S228>/Product1'
   *  Product: '<S303>/Matrix Multiply'
   *  RelationalOperator: '<S298>/Compare'
   *  Trigonometry: '<S228>/Sin'
   *  Trigonometry: '<S317>/Atan2'
   */
  rtb_Gain_e = rtb_Sqrt / 0.381 / CJ_Gazebo_Plant_B.MinMax_a * (real_T)(rtb_Sqrt
    > 0.0) * sin(57.295779513082323 * rt_atan2d_snf(tmp_3, rtb_Gain_m) *
                 0.017453292519943295);

  /* SignalConversion generated from: '<S300>/Matrix Multiply2' incorporates:
   *  Constant: '<S228>/Constant1'
   *  Constant: '<S228>/Constant2'
   *  Gain: '<S16>/Gain'
   *  Inport: '<Root>/environment'
   *  Lookup_n-D: '<S301>/1-D Lookup Table'
   *  Product: '<S304>/Product'
   */
  rtb_F_b_N[0] = 0.0;
  rtb_F_b_N[1] = 0.0;
  rtb_F_b_N[2] = CJ_Gazebo_Plant_U.environment.density_kgpm3 *
    CJ_Gazebo_Plant_B.Square_f * CJ_Gazebo_Plant_ConstB.Square2_b *
    look1_binlcapw(rtb_Gain_e, CJ_Gazebo_Plant_ConstP.pooled31,
                   CJ_Gazebo_Plant_ConstP.pooled30, 49U);

  /* Product: '<S300>/Matrix Multiply2' incorporates:
   *  Math: '<S300>/Transpose'
   */
  rtb_Add4_0 = 0.0;
  rtb_Sqrt = 0.0;
  rtb_Add4_1 = 0.0;
  for (i = 0; i < 3; i++) {
    _mm_storeu_pd(&tmp_5[0], _mm_add_pd(_mm_mul_pd(_mm_loadu_pd
      (&CJ_Gazebo_Plant_ConstB.Transpose_g[3 * i]), _mm_set1_pd(rtb_F_b_N[i])),
      _mm_set_pd(rtb_Sqrt, rtb_Add4_0)));
    rtb_Add4_0 = tmp_5[0];
    rtb_Sqrt = tmp_5[1];
    rtb_Add4_1 += CJ_Gazebo_Plant_ConstB.Transpose_g[3 * i + 2] * rtb_F_b_N[i];
  }

  rtb_Add4[2] = rtb_Add4_1;
  rtb_Add4[1] = rtb_Sqrt;
  rtb_Add4[0] = rtb_Add4_0;

  /* Product: '<S9>/Element Product' */
  _mm_storeu_pd(&rtb_ElementProduct_c[0], _mm_mul_pd(_mm_set_pd
    (rtb_Integrator_VelB[0], Integrator_RateB[1]), _mm_set_pd(Integrator_RateB[2],
    rtb_Integrator_VelB[2])));
  _mm_storeu_pd(&rtb_ElementProduct_c[2], _mm_mul_pd(_mm_set_pd
    (rtb_Integrator_VelB[1], Integrator_RateB[0]), _mm_set_pd(Integrator_RateB[2],
    rtb_Integrator_VelB[1])));
  _mm_storeu_pd(&rtb_ElementProduct_c[4], _mm_mul_pd(_mm_set_pd
    (rtb_Integrator_VelB[0], Integrator_RateB[0]), _mm_set_pd(Integrator_RateB[1],
    rtb_Integrator_VelB[2])));

  /* Product: '<S6>/Product' */
  tmp_3 = CJ_Gazebo_Plant_B.F1[0];
  rtb_Add2_tmp_0 = CJ_Gazebo_Plant_B.F1[1];
  F1 = CJ_Gazebo_Plant_B.F1[2];

  /* Product: '<S5>/Matrix Multiply' incorporates:
   *  Inport: '<Root>/environment'
   */
  environment_gravity_ned_mps2 = CJ_Gazebo_Plant_U.environment.gravity_ned_mps2
    [0];
  environment_gravity_ned_mps2_0 =
    CJ_Gazebo_Plant_U.environment.gravity_ned_mps2[1];
  environment_gravity_ned_mps2_1 =
    CJ_Gazebo_Plant_U.environment.gravity_ned_mps2[2];
  for (i = 0; i <= 0; i += 2) {
    /* Sum: '<S1>/Add' incorporates:
     *  Concatenate: '<S26>/Vector Concatenate'
     *  Product: '<S6>/Product'
     *  Sum: '<S165>/Add'
     *  Sum: '<S8>/Add'
     */
    tmp_7 = _mm_loadu_pd(&VectorConcatenate[i]);
    tmp_6 = _mm_loadu_pd(&VectorConcatenate[i + 3]);
    tmp_8 = _mm_loadu_pd(&rtb_M_b_Nm[i]);
    tmp_9 = _mm_loadu_pd(&rtb_MatrixMultiply1_k[i]);
    tmp_a = _mm_loadu_pd(&Product1[i]);
    tmp_c = _mm_loadu_pd(&rtb_Add4[i]);
    tmp_b = _mm_loadu_pd(&rtb_MatrixMultiply3[i]);
    tmp_4 = _mm_loadu_pd(&VectorConcatenate[i + 6]);
    tmp_8 = _mm_add_pd(_mm_add_pd(_mm_add_pd(_mm_add_pd(_mm_add_pd(tmp_8, tmp_9),
      tmp_a), tmp_c), tmp_b), _mm_add_pd(_mm_mul_pd(tmp_4, _mm_set1_pd(F1)),
      _mm_add_pd(_mm_mul_pd(tmp_6, _mm_set1_pd(rtb_Add2_tmp_0)), _mm_mul_pd
                 (tmp_7, _mm_set1_pd(tmp_3)))));
    _mm_storeu_pd(&rtb_F_b_N[i], tmp_8);

    /* Sum: '<S5>/Add' incorporates:
     *  Product: '<S6>/Product'
     *  Sum: '<S1>/Add'
     *  Sum: '<S9>/Sum'
     */
    tmp_9 = _mm_loadu_pd(&rtb_ElementProduct_c[i]);
    tmp_a = _mm_loadu_pd(&rtb_ElementProduct_c[i + 3]);

    /* Sum: '<S5>/Add' incorporates:
     *  Constant: '<S5>/ModelParam.Mass'
     *  Product: '<S5>/Divide'
     *  Product: '<S5>/Matrix Multiply'
     *  Product: '<S6>/Product'
     *  Sum: '<S1>/Add'
     *  Sum: '<S9>/Sum'
     */
    _mm_storeu_pd(&CJ_Gazebo_Plant_B.Add[i], _mm_sub_pd(_mm_add_pd(_mm_add_pd
      (_mm_mul_pd(tmp_4, _mm_set1_pd(environment_gravity_ned_mps2_1)),
       _mm_add_pd(_mm_mul_pd(tmp_6, _mm_set1_pd(environment_gravity_ned_mps2_0)),
                  _mm_mul_pd(tmp_7, _mm_set1_pd(environment_gravity_ned_mps2)))),
      _mm_div_pd(tmp_8, _mm_set1_pd(5.0))), _mm_sub_pd(tmp_9, tmp_a)));
  }

  for (i = 2; i < 3; i++) {
    /* Sum: '<S1>/Add' incorporates:
     *  Concatenate: '<S26>/Vector Concatenate'
     *  Product: '<S6>/Product'
     */
    VectorConcatenate_0 = VectorConcatenate[i];
    rtb_Add2_tmp = VectorConcatenate_0 * tmp_3;

    /* Sum: '<S5>/Add' incorporates:
     *  Product: '<S5>/Matrix Multiply'
     */
    rtb_Gain_m = VectorConcatenate_0 * environment_gravity_ned_mps2;

    /* Sum: '<S1>/Add' incorporates:
     *  Concatenate: '<S26>/Vector Concatenate'
     *  Product: '<S6>/Product'
     */
    VectorConcatenate_0 = VectorConcatenate[i + 3];
    rtb_Add2_tmp += VectorConcatenate_0 * rtb_Add2_tmp_0;

    /* Sum: '<S5>/Add' incorporates:
     *  Product: '<S5>/Matrix Multiply'
     */
    rtb_Gain_m += VectorConcatenate_0 * environment_gravity_ned_mps2_0;

    /* Sum: '<S1>/Add' incorporates:
     *  Concatenate: '<S26>/Vector Concatenate'
     *  Product: '<S6>/Product'
     *  Sum: '<S165>/Add'
     *  Sum: '<S8>/Add'
     */
    VectorConcatenate_0 = VectorConcatenate[i + 6];
    rtb_Add2_tmp = ((((rtb_M_b_Nm[i] + rtb_MatrixMultiply1_k[i]) + Product1[i])
                     + rtb_Add4[i]) + rtb_MatrixMultiply3[i]) +
      (VectorConcatenate_0 * F1 + rtb_Add2_tmp);
    rtb_F_b_N[i] = rtb_Add2_tmp;

    /* Sum: '<S5>/Add' incorporates:
     *  Constant: '<S5>/ModelParam.Mass'
     *  Product: '<S5>/Divide'
     *  Product: '<S5>/Matrix Multiply'
     *  Sum: '<S9>/Sum'
     */
    CJ_Gazebo_Plant_B.Add[i] = ((VectorConcatenate_0 *
      environment_gravity_ned_mps2_1 + rtb_Gain_m) + rtb_Add2_tmp / 5.0) -
      (rtb_ElementProduct_c[i] - rtb_ElementProduct_c[i + 3]);
  }

  /* Product: '<S180>/Matrix Multiply2' incorporates:
   *  Constant: '<S180>/Constant'
   *  Product: '<S208>/Element Product'
   */
  tmp_7 = _mm_mul_pd(_mm_set_pd(rtb_MatrixMultiply3_0, 0.0), _mm_set_pd(0.0,
    rtb_MatrixMultiply3_2));

  /* Product: '<S208>/Element Product' incorporates:
   *  Constant: '<S180>/Constant'
   *  Product: '<S180>/Matrix Multiply2'
   */
  _mm_storeu_pd(&rtb_ElementProduct_c[0], tmp_7);
  _mm_storeu_pd(&rtb_ElementProduct_c[2], _mm_mul_pd(_mm_set_pd
    (rtb_MatrixMultiply3_1, 0.0), _mm_set_pd(0.0, rtb_MatrixMultiply3_1)));
  _mm_storeu_pd(&rtb_ElementProduct_c[4], tmp_7);

  /* Lookup_n-D: '<S169>/Cl delta' incorporates:
   *  Gain: '<S17>/Gain'
   *  Gain: '<S18>/Gain'
   *  UnaryMinus: '<S5>/Unary Minus'
   */
  bpIndices_0[0U] = plook_binca(rtb_Gain_i, CJ_Gazebo_Plant_ConstP.pooled26, 12U,
    &rtb_MatrixMultiply3_1);
  rtb_Add_gl[0U] = rtb_MatrixMultiply3_1;
  bpIndices_0[1U] = plook_binca(rtb_Gain_eh, CJ_Gazebo_Plant_ConstP.pooled27,
    10U, &rtb_MatrixMultiply3_1);
  rtb_Add_gl[1U] = rtb_MatrixMultiply3_1;
  bpIndices_0[2U] = plook_binca(rtb_UnaryMinus_f,
    CJ_Gazebo_Plant_ConstP.pooled28, 4U, &rtb_MatrixMultiply3_1);
  rtb_Add_gl[2U] = rtb_MatrixMultiply3_1;

  /* Lookup_n-D: '<S170>/Cm delta' incorporates:
   *  Gain: '<S17>/Gain'
   *  Gain: '<S18>/Gain'
   *  UnaryMinus: '<S5>/Unary Minus'
   */
  bpIndices_1[0U] = plook_binca(rtb_Gain_i, CJ_Gazebo_Plant_ConstP.pooled26, 12U,
    &rtb_MatrixMultiply3_1);
  rtb_Add_ah[0U] = rtb_MatrixMultiply3_1;
  bpIndices_1[1U] = plook_binca(rtb_Gain_eh, CJ_Gazebo_Plant_ConstP.pooled27,
    10U, &rtb_MatrixMultiply3_1);
  rtb_Add_ah[1U] = rtb_MatrixMultiply3_1;
  bpIndices_1[2U] = plook_binca(rtb_UnaryMinus_f,
    CJ_Gazebo_Plant_ConstP.pooled28, 4U, &rtb_MatrixMultiply3_1);
  rtb_Add_ah[2U] = rtb_MatrixMultiply3_1;

  /* Lookup_n-D: '<S171>/Cn delta' incorporates:
   *  Gain: '<S17>/Gain'
   *  Gain: '<S18>/Gain'
   *  UnaryMinus: '<S5>/Unary Minus'
   */
  bpIndices_2[0U] = plook_binca(rtb_Gain_i, CJ_Gazebo_Plant_ConstP.pooled26, 12U,
    &rtb_MatrixMultiply3_1);
  fractions[0U] = rtb_MatrixMultiply3_1;
  bpIndices_2[1U] = plook_binca(rtb_Gain_eh, CJ_Gazebo_Plant_ConstP.pooled27,
    10U, &rtb_MatrixMultiply3_1);
  fractions[1U] = rtb_MatrixMultiply3_1;
  bpIndices_2[2U] = plook_binca(rtb_UnaryMinus_f,
    CJ_Gazebo_Plant_ConstP.pooled28, 4U, &rtb_MatrixMultiply3_1);
  fractions[2U] = rtb_MatrixMultiply3_1;

  /* SignalConversion generated from: '<S180>/Matrix Multiply1' incorporates:
   *  Constant: '<S173>/Constant'
   *  Constant: '<S173>/Constant1'
   *  Constant: '<S175>/Constant'
   *  Constant: '<S175>/Constant1'
   *  Constant: '<S179>/Constant'
   *  Constant: '<S179>/Constant1'
   *  Gain: '<S17>/Gain'
   *  Gain: '<S182>/Gain'
   *  Gain: '<S192>/Gain'
   *  Gain: '<S207>/Gain'
   *  Inport: '<Root>/environment'
   *  Lookup_n-D: '<S169>/Cl delta'
   *  Lookup_n-D: '<S170>/Cm base'
   *  Lookup_n-D: '<S170>/Cm delta'
   *  Lookup_n-D: '<S171>/Cn delta'
   *  Product: '<S173>/Product'
   *  Product: '<S175>/Product'
   *  Product: '<S179>/Product'
   *  Product: '<S182>/Product'
   *  Product: '<S192>/Product'
   *  Product: '<S207>/Product'
   *  Sum: '<S170>/Add'
   *  UnaryMinus: '<S5>/Unary Minus'
   */
  rtb_Gain_m = CJ_Gazebo_Plant_U.environment.density_kgpm3 * rtb_UnaryMinus_f *
    rtb_UnaryMinus_f * 0.5 * 0.092 * intrp3d_la_pw(bpIndices_0, rtb_Add_gl,
    CJ_Gazebo_Plant_ConstP.Cldelta_tableData, CJ_Gazebo_Plant_ConstP.pooled46,
    CJ_Gazebo_Plant_ConstP.pooled45) * 0.48839;
  tmp_3 = CJ_Gazebo_Plant_U.environment.density_kgpm3 * rtb_UnaryMinus_f *
    rtb_UnaryMinus_f * 0.5 * 0.092 * (look2_binlcapw(rtb_Gain_i,
    rtb_UnaryMinus_f, CJ_Gazebo_Plant_ConstP.pooled26,
    CJ_Gazebo_Plant_ConstP.pooled28, CJ_Gazebo_Plant_ConstP.Cmbase_tableData,
    CJ_Gazebo_Plant_ConstP.Cmbase_maxIndex, 13U) + intrp3d_la_pw(bpIndices_1,
    rtb_Add_ah, CJ_Gazebo_Plant_ConstP.Cmdelta_tableData,
    CJ_Gazebo_Plant_ConstP.pooled46, CJ_Gazebo_Plant_ConstP.pooled45)) *
    0.086750000000000008;
  rtb_Add2_tmp = CJ_Gazebo_Plant_U.environment.density_kgpm3 * rtb_UnaryMinus_f *
    rtb_UnaryMinus_f * 0.5 * 0.092 * intrp3d_la_pw(bpIndices_2, fractions,
    CJ_Gazebo_Plant_ConstP.Cndelta_tableData, CJ_Gazebo_Plant_ConstP.pooled46,
    CJ_Gazebo_Plant_ConstP.pooled45) * 0.48839;

  /* Sum: '<S180>/Add' incorporates:
   *  Math: '<S180>/Transpose'
   *  Product: '<S180>/Matrix Multiply1'
   *  Sum: '<S208>/Sum'
   */
  for (i = 0; i <= 0; i += 2) {
    /* Sum: '<S208>/Sum' incorporates:
     *  Product: '<S180>/Matrix Multiply1'
     */
    tmp_7 = _mm_loadu_pd(&rtb_ElementProduct_c[i]);
    tmp_6 = _mm_loadu_pd(&rtb_ElementProduct_c[i + 3]);
    _mm_storeu_pd(&rtb_MatrixMultiply3[i], _mm_add_pd(_mm_add_pd(_mm_add_pd
      (_mm_mul_pd(_mm_loadu_pd(&CJ_Gazebo_Plant_ConstB.Transpose[i + 3]),
                  _mm_set1_pd(tmp_3)), _mm_mul_pd(_mm_loadu_pd
      (&CJ_Gazebo_Plant_ConstB.Transpose[i]), _mm_set1_pd(rtb_Gain_m))),
      _mm_mul_pd(_mm_loadu_pd(&CJ_Gazebo_Plant_ConstB.Transpose[i + 6]),
                 _mm_set1_pd(rtb_Add2_tmp))), _mm_sub_pd(tmp_7, tmp_6)));
  }

  for (i = 2; i < 3; i++) {
    rtb_MatrixMultiply3[i] = ((CJ_Gazebo_Plant_ConstB.Transpose[i + 3] * tmp_3 +
      CJ_Gazebo_Plant_ConstB.Transpose[i] * rtb_Gain_m) +
      CJ_Gazebo_Plant_ConstB.Transpose[i + 6] * rtb_Add2_tmp) +
      (rtb_ElementProduct_c[i] - rtb_ElementProduct_c[i + 3]);
  }

  /* End of Sum: '<S180>/Add' */

  /* Product: '<S195>/u(3)*u(4)' */
  rtb_Transpose1[0] = rtb_Transpose1_tmp;

  /* UnaryMinus: '<S198>/Unary Minus' */
  rtb_Transpose1[1] = rtb_Transpose1_tmp_0;

  /* UnaryMinus: '<S201>/Unary Minus' incorporates:
   *  Trigonometry: '<S194>/sincos'
   */
  rtb_Transpose1[2] = -rtb_sincos_o1_0;

  /* SignalConversion generated from: '<S204>/Vector Concatenate' incorporates:
   *  Trigonometry: '<S194>/sincos'
   */
  rtb_Transpose1[3] = rtb_sincos_o1_1;

  /* SignalConversion generated from: '<S204>/Vector Concatenate' incorporates:
   *  Trigonometry: '<S194>/sincos'
   */
  rtb_Transpose1[4] = rtb_sincos_o2_idx_1;

  /* SignalConversion generated from: '<S204>/Vector Concatenate' incorporates:
   *  Constant: '<S202>/Constant'
   */
  rtb_Transpose1[5] = 0.0;

  /* Product: '<S197>/u(1)*u(4)' */
  rtb_Transpose1[6] = rtb_Transpose1_tmp_1;

  /* UnaryMinus: '<S200>/Unary Minus' */
  rtb_Transpose1[7] = rtb_Transpose1_tmp_2;

  /* SignalConversion generated from: '<S204>/Vector Concatenate' incorporates:
   *  Trigonometry: '<S194>/sincos'
   */
  rtb_Transpose1[8] = rtb_sincos_o2_idx_0;

  /* Lookup_n-D: '<S176>/1-D Lookup Table' incorporates:
   *  Gain: '<S17>/Gain'
   */
  rtb_Gain_i = look1_binlcapw(rtb_Gain_i,
    CJ_Gazebo_Plant_ConstP.uDLookupTable_bp01Data,
    CJ_Gazebo_Plant_ConstP.uDLookupTable_tableData, 4U);

  /* Product: '<S176>/MatrixMultiply' */
  rtb_Gain_m = 0.0;
  rtb_Add2_tmp = 0.0;
  tmp_3 = 0.0;
  for (i = 0; i < 3; i++) {
    /* Math: '<S176>/Transpose' incorporates:
     *  Concatenate: '<S204>/Vector Concatenate'
     *  Product: '<S176>/MatrixMultiply'
     *  Product: '<S262>/Element Product'
     */
    rtb_ElementProduct_c[3 * i] = rtb_Transpose1[i];
    rtb_ElementProduct_c[3 * i + 1] = rtb_Transpose1[i + 3];
    Product1_tmp = 3 * i + 2;
    rtb_ElementProduct_c[Product1_tmp] = rtb_Transpose1[i + 6];

    /* Product: '<S176>/MatrixMultiply' incorporates:
     *  Concatenate: '<S204>/Vector Concatenate'
     */
    tmp_7 = _mm_add_pd(_mm_mul_pd(_mm_loadu_pd(&rtb_Transpose1[3 * i]),
      _mm_set1_pd(Integrator_RateB[i])), _mm_set_pd(rtb_Add2_tmp, rtb_Gain_m));
    _mm_storeu_pd(&tmp_5[0], tmp_7);

    /* Product: '<S176>/MatrixMultiply' incorporates:
     *  Concatenate: '<S204>/Vector Concatenate'
     */
    rtb_Gain_m = tmp_5[0];
    rtb_Add2_tmp = tmp_5[1];
    tmp_3 += rtb_Transpose1[Product1_tmp] * Integrator_RateB[i];
  }

  /* Sum: '<S176>/Add' incorporates:
   *  Product: '<S176>/MatrixMultiply'
   *  Product: '<S176>/Product'
   *  Product: '<S176>/Product14'
   *  Product: '<S176>/Product6'
   *  Product: '<S176>/Product9'
   *  Sum: '<S176>/Add1'
   */
  rtb_MatrixMultiply3_1 = rtb_Gain_i * tmp_3;
  rtb_sincos_o2_idx_0 = rtb_Gain_i * rtb_Gain_m;

  /* SignalConversion generated from: '<S176>/MatrixMultiply1' incorporates:
   *  Constant: '<S176>/Constant'
   *  Constant: '<S176>/Constant1'
   *  Constant: '<S176>/Constant10'
   *  Constant: '<S176>/Constant12'
   *  Constant: '<S176>/Constant14'
   *  Constant: '<S176>/Constant3'
   *  Constant: '<S176>/Constant4'
   *  Constant: '<S176>/Constant6'
   *  Constant: '<S176>/Constant7'
   *  Constant: '<S176>/Constant9'
   *  Gain: '<S176>/Gain'
   *  Gain: '<S176>/Gain1'
   *  Gain: '<S176>/Gain2'
   *  Gain: '<S176>/Gain3'
   *  Gain: '<S176>/Gain4'
   *  Inport: '<Root>/environment'
   *  Product: '<S176>/MatrixMultiply'
   *  Product: '<S176>/Product'
   *  Product: '<S176>/Product1'
   *  Product: '<S176>/Product10'
   *  Product: '<S176>/Product11'
   *  Product: '<S176>/Product12'
   *  Product: '<S176>/Product13'
   *  Product: '<S176>/Product14'
   *  Product: '<S176>/Product2'
   *  Product: '<S176>/Product3'
   *  Product: '<S176>/Product4'
   *  Product: '<S176>/Product5'
   *  Product: '<S176>/Product6'
   *  Product: '<S176>/Product7'
   *  Product: '<S176>/Product8'
   *  Product: '<S176>/Product9'
   *  Sum: '<S176>/Add'
   *  Sum: '<S176>/Add1'
   */
  rtb_Gain_eh = 0.25 * CJ_Gazebo_Plant_U.environment.density_kgpm3 *
    rtb_UnaryMinus_f * 0.092 * CJ_Gazebo_Plant_ConstB.Square *
    (rtb_sincos_o2_idx_0 * -0.114) + 0.25 *
    CJ_Gazebo_Plant_U.environment.density_kgpm3 * rtb_UnaryMinus_f * 0.092 *
    CJ_Gazebo_Plant_ConstB.Square3 * (rtb_MatrixMultiply3_1 * 0.0);
  rtb_Gain_i = 0.25 * CJ_Gazebo_Plant_U.environment.density_kgpm3 *
    rtb_UnaryMinus_f * 0.092 * CJ_Gazebo_Plant_ConstB.Square1 * (rtb_Gain_i *
    rtb_Add2_tmp * -3.67157);
  rtb_UnaryMinus_f = 0.25 * CJ_Gazebo_Plant_U.environment.density_kgpm3 *
    rtb_UnaryMinus_f * 0.092 * CJ_Gazebo_Plant_ConstB.Square2 *
    (rtb_MatrixMultiply3_1 * -0.00598581) + 0.25 *
    CJ_Gazebo_Plant_U.environment.density_kgpm3 * rtb_UnaryMinus_f * 0.092 *
    CJ_Gazebo_Plant_ConstB.Square4 * (rtb_sincos_o2_idx_0 * 0.0);

  /* Sum: '<S164>/Add' incorporates:
   *  Product: '<S176>/MatrixMultiply1'
   *  Product: '<S262>/Element Product'
   */
  for (i = 0; i <= 0; i += 2) {
    tmp_7 = _mm_loadu_pd(&rtb_ElementProduct_c[i + 3]);
    tmp_6 = _mm_loadu_pd(&rtb_ElementProduct_c[i]);
    tmp_8 = _mm_loadu_pd(&rtb_ElementProduct_c[i + 6]);
    tmp_9 = _mm_loadu_pd(&rtb_MatrixMultiply3[i]);
    _mm_storeu_pd(&rtb_Add_gl[i], _mm_add_pd(_mm_add_pd(_mm_add_pd(_mm_mul_pd
      (tmp_7, _mm_set1_pd(rtb_Gain_i)), _mm_mul_pd(tmp_6, _mm_set1_pd
      (rtb_Gain_eh))), _mm_mul_pd(tmp_8, _mm_set1_pd(rtb_UnaryMinus_f))), tmp_9));
  }

  for (i = 2; i < 3; i++) {
    rtb_Add_gl[i] = ((rtb_ElementProduct_c[i + 3] * rtb_Gain_i +
                      rtb_ElementProduct_c[i] * rtb_Gain_eh) +
                     rtb_ElementProduct_c[i + 6] * rtb_UnaryMinus_f) +
      rtb_MatrixMultiply3[i];
  }

  /* End of Sum: '<S164>/Add' */

  /* Product: '<S239>/Element Product' incorporates:
   *  Constant: '<S231>/Constant'
   *  Product: '<S231>/Matrix Multiply2'
   */
  _mm_storeu_pd(&rtb_ElementProduct_c[0], _mm_mul_pd(_mm_set_pd
    (rtb_MatrixMultiply2_0, 0.208151023177884), _mm_set_pd(0.09095,
    rtb_MatrixMultiply2_2)));
  _mm_storeu_pd(&rtb_ElementProduct_c[2], _mm_mul_pd(_mm_set_pd
    (rtb_MatrixMultiply2_1, 0.2087025664672095), _mm_set_pd(0.09095,
    rtb_MatrixMultiply2_1)));
  _mm_storeu_pd(&rtb_ElementProduct_c[4], _mm_mul_pd(_mm_set_pd
    (rtb_MatrixMultiply2_0, 0.2087025664672095), _mm_set_pd(0.208151023177884,
    rtb_MatrixMultiply2_2)));
  if (tmp_0) {
    /* Gain: '<S305>/Gain' incorporates:
     *  Gain: '<S236>/Gain'
     */
    rtb_Gain_m = 0.016666666666666666 * rtb_Switch;

    /* Math: '<S236>/Square' */
    CJ_Gazebo_Plant_B.Square_c = rtb_Gain_m * rtb_Gain_m;
  }

  /* SignalConversion generated from: '<S231>/Matrix Multiply1' incorporates:
   *  Constant: '<S236>/Constant'
   *  Inport: '<Root>/environment'
   *  Lookup_n-D: '<S233>/1-D Lookup Table'
   *  Product: '<S236>/Product'
   *  Product: '<S5>/Divide1'
   *  UnaryMinus: '<S225>/Unary Minus'
   */
  rtb_Add2_tmp = -(CJ_Gazebo_Plant_U.environment.density_kgpm3 *
                   CJ_Gazebo_Plant_B.Square_c * CJ_Gazebo_Plant_ConstB.Square2_a
                   * 0.381 * look1_binlcapw(rtb_Divide1,
    CJ_Gazebo_Plant_ConstP.pooled31, CJ_Gazebo_Plant_ConstP.pooled33, 49U));

  /* Sum: '<S231>/Add' incorporates:
   *  Math: '<S231>/Transpose'
   *  Product: '<S231>/Matrix Multiply1'
   *  Sum: '<S239>/Sum'
   */
  for (i = 0; i <= 0; i += 2) {
    tmp_7 = _mm_set1_pd(0.0);

    /* Sum: '<S239>/Sum' incorporates:
     *  Product: '<S231>/Matrix Multiply1'
     */
    tmp_6 = _mm_loadu_pd(&rtb_ElementProduct_c[i]);
    tmp_8 = _mm_loadu_pd(&rtb_ElementProduct_c[i + 3]);
    _mm_storeu_pd(&rtb_Add_ah[i], _mm_add_pd(_mm_add_pd(_mm_add_pd(_mm_mul_pd
      (_mm_loadu_pd(&CJ_Gazebo_Plant_ConstB.Transpose_p[i + 3]), tmp_7),
      _mm_mul_pd(_mm_loadu_pd(&CJ_Gazebo_Plant_ConstB.Transpose_p[i]), tmp_7)),
      _mm_mul_pd(_mm_loadu_pd(&CJ_Gazebo_Plant_ConstB.Transpose_p[i + 6]),
                 _mm_set1_pd(rtb_Add2_tmp))), _mm_sub_pd(tmp_6, tmp_8)));
  }

  for (i = 2; i < 3; i++) {
    rtb_Add_ah[i] = ((CJ_Gazebo_Plant_ConstB.Transpose_p[i + 3] * 0.0 +
                      CJ_Gazebo_Plant_ConstB.Transpose_p[i] * 0.0) +
                     CJ_Gazebo_Plant_ConstB.Transpose_p[i + 6] * rtb_Add2_tmp) +
      (rtb_ElementProduct_c[i] - rtb_ElementProduct_c[i + 3]);
  }

  /* End of Sum: '<S231>/Add' */

  /* Product: '<S262>/Element Product' incorporates:
   *  Constant: '<S254>/Constant'
   *  Product: '<S254>/Matrix Multiply2'
   */
  _mm_storeu_pd(&rtb_ElementProduct_c[0], _mm_mul_pd(_mm_set_pd
    (rtb_MatrixMultiply1_k_0, 0.208151023177884), _mm_set_pd(0.09095,
    rtb_MatrixMultiply1_k_2)));
  _mm_storeu_pd(&rtb_ElementProduct_c[2], _mm_mul_pd(_mm_set_pd
    (rtb_MatrixMultiply1_k_1, -0.20849043443285356), _mm_set_pd(0.09095,
    rtb_MatrixMultiply1_k_1)));
  _mm_storeu_pd(&rtb_ElementProduct_c[4], _mm_mul_pd(_mm_set_pd
    (rtb_MatrixMultiply1_k_0, -0.20849043443285356), _mm_set_pd
    (0.208151023177884, rtb_MatrixMultiply1_k_2)));
  if (tmp_0) {
    /* Gain: '<S305>/Gain' incorporates:
     *  Gain: '<S259>/Gain'
     */
    rtb_Gain_m = 0.016666666666666666 * rtb_Switch_p;

    /* Math: '<S259>/Square' */
    CJ_Gazebo_Plant_B.Square_h = rtb_Gain_m * rtb_Gain_m;

    /* Gain: '<S305>/Gain' incorporates:
     *  Gain: '<S282>/Gain'
     */
    rtb_Gain_m = 0.016666666666666666 * rtb_Switch_bm;

    /* Math: '<S282>/Square' */
    CJ_Gazebo_Plant_B.Square_a = rtb_Gain_m * rtb_Gain_m;

    /* Gain: '<S305>/Gain' */
    rtb_Gain_m = 0.016666666666666666 * rtb_Switch_j;

    /* Math: '<S305>/Square' */
    CJ_Gazebo_Plant_B.Square_a1 = rtb_Gain_m * rtb_Gain_m;
  }

  /* Product: '<S285>/Element Product' incorporates:
   *  Constant: '<S277>/Constant'
   *  Product: '<S277>/Matrix Multiply2'
   */
  _mm_storeu_pd(&rtb_ElementProduct_b[0], _mm_mul_pd(_mm_set_pd(Product1_0,
    -0.20904197772217906), _mm_set_pd(0.09095, Product1_2)));
  _mm_storeu_pd(&rtb_ElementProduct_b[2], _mm_mul_pd(_mm_set_pd(Product1_1,
    -0.20849043443285356), _mm_set_pd(0.09095, Product1_1)));
  _mm_storeu_pd(&rtb_ElementProduct_b[4], _mm_mul_pd(_mm_set_pd(Product1_0,
    -0.20849043443285356), _mm_set_pd(-0.20904197772217906, Product1_2)));

  /* Product: '<S282>/Product' incorporates:
   *  Constant: '<S282>/Constant'
   *  Inport: '<Root>/environment'
   *  Lookup_n-D: '<S279>/1-D Lookup Table'
   *  Trigonometry: '<S24>/Atan'
   */
  rtb_Atan = CJ_Gazebo_Plant_U.environment.density_kgpm3 *
    CJ_Gazebo_Plant_B.Square_a * CJ_Gazebo_Plant_ConstB.Square2_gn * 0.381 *
    look1_binlcapw(rtb_Atan, CJ_Gazebo_Plant_ConstP.pooled31,
                   CJ_Gazebo_Plant_ConstP.pooled33, 49U);

  /* Product: '<S308>/Element Product' incorporates:
   *  Constant: '<S300>/Constant'
   *  Product: '<S300>/Matrix Multiply2'
   */
  _mm_storeu_pd(&rtb_ElementProduct[0], _mm_mul_pd(_mm_set_pd(rtb_Add4_0,
    -0.20904197772217906), _mm_set_pd(0.09095, rtb_Add4_1)));
  _mm_storeu_pd(&rtb_ElementProduct[2], _mm_mul_pd(_mm_set_pd(rtb_Sqrt,
    0.2087025664672095), _mm_set_pd(0.09095, rtb_Sqrt)));
  _mm_storeu_pd(&rtb_ElementProduct[4], _mm_mul_pd(_mm_set_pd(rtb_Add4_0,
    0.2087025664672095), _mm_set_pd(-0.20904197772217906, rtb_Add4_1)));

  /* SignalConversion generated from: '<S254>/Matrix Multiply1' incorporates:
   *  Constant: '<S259>/Constant'
   *  Inport: '<Root>/environment'
   *  Lookup_n-D: '<S256>/1-D Lookup Table'
   *  Product: '<S259>/Product'
   *  Trigonometry: '<S22>/Atan2'
   */
  rtb_Add2_tmp = CJ_Gazebo_Plant_U.environment.density_kgpm3 *
    CJ_Gazebo_Plant_B.Square_h * CJ_Gazebo_Plant_ConstB.Square2_l * 0.381 *
    look1_binlcapw(rtb_Atan2, CJ_Gazebo_Plant_ConstP.pooled31,
                   CJ_Gazebo_Plant_ConstP.pooled33, 49U);

  /* SignalConversion generated from: '<S300>/Matrix Multiply1' incorporates:
   *  Constant: '<S305>/Constant'
   *  Gain: '<S16>/Gain'
   *  Inport: '<Root>/environment'
   *  Lookup_n-D: '<S302>/1-D Lookup Table'
   *  Product: '<S305>/Product'
   */
  rtb_Atan2 = CJ_Gazebo_Plant_U.environment.density_kgpm3 *
    CJ_Gazebo_Plant_B.Square_a1 * CJ_Gazebo_Plant_ConstB.Square2_lh * 0.381 *
    look1_binlcapw(rtb_Gain_e, CJ_Gazebo_Plant_ConstP.pooled31,
                   CJ_Gazebo_Plant_ConstP.pooled33, 49U);

  /* Product: '<S5>/Matrix Multiply1' */
  rtb_MatrixMultiply3_0 = 0.0;
  rtb_MatrixMultiply3_1 = 0.0;
  rtb_MatrixMultiply3_2 = 0.0;
  for (i = 0; i < 3; i++) {
    /* Sum: '<S1>/Add1' incorporates:
     *  Math: '<S254>/Transpose'
     *  Math: '<S277>/Transpose'
     *  Math: '<S300>/Transpose'
     *  Product: '<S254>/Matrix Multiply1'
     *  Product: '<S277>/Matrix Multiply1'
     *  Product: '<S300>/Matrix Multiply1'
     *  Sum: '<S165>/Add1'
     *  Sum: '<S254>/Add'
     *  Sum: '<S262>/Sum'
     *  Sum: '<S277>/Add'
     *  Sum: '<S285>/Sum'
     *  Sum: '<S300>/Add'
     *  Sum: '<S308>/Sum'
     *  Sum: '<S8>/Add1'
     *  UnaryMinus: '<S227>/Unary Minus'
     */
    rtb_M_b_Nm[i] = (((((((CJ_Gazebo_Plant_ConstB.Transpose_a[i + 3] * 0.0 +
      CJ_Gazebo_Plant_ConstB.Transpose_a[i] * 0.0) +
                          CJ_Gazebo_Plant_ConstB.Transpose_a[i + 6] *
                          rtb_Add2_tmp) + (rtb_ElementProduct_c[i] -
      rtb_ElementProduct_c[i + 3])) + rtb_Add_ah[i]) +
                       (((CJ_Gazebo_Plant_ConstB.Transpose_n[i + 3] * 0.0 +
                          CJ_Gazebo_Plant_ConstB.Transpose_n[i] * 0.0) +
                         CJ_Gazebo_Plant_ConstB.Transpose_n[i + 6] * -rtb_Atan)
                        + (rtb_ElementProduct_b[i] - rtb_ElementProduct_b[i + 3])))
                      + (((CJ_Gazebo_Plant_ConstB.Transpose_g[i + 3] * 0.0 +
      CJ_Gazebo_Plant_ConstB.Transpose_g[i] * 0.0) +
                          CJ_Gazebo_Plant_ConstB.Transpose_g[i + 6] * rtb_Atan2)
                         + (rtb_ElementProduct[i] - rtb_ElementProduct[i + 3])))
                     + rtb_Add_gl[i]) + CJ_Gazebo_Plant_B.M1[i];

    /* Product: '<S5>/Matrix Multiply1' incorporates:
     *  Constant: '<S5>/Inertial Matrix'
     */
    _mm_storeu_pd(&tmp_5[0], _mm_add_pd(_mm_mul_pd(_mm_loadu_pd
      (&CJ_Gazebo_Plant_ConstP.InertialMatrix_Value[3 * i]), _mm_set1_pd
      (Integrator_RateB[i])), _mm_set_pd(rtb_MatrixMultiply3_1,
      rtb_MatrixMultiply3_0)));
    rtb_MatrixMultiply3_0 = tmp_5[0];
    rtb_MatrixMultiply3_1 = tmp_5[1];
    rtb_MatrixMultiply3_2 += CJ_Gazebo_Plant_ConstP.InertialMatrix_Value[3 * i +
      2] * Integrator_RateB[i];
  }

  /* Sum: '<S5>/Add1' incorporates:
   *  Product: '<S10>/Element Product'
   *  Product: '<S5>/Matrix Multiply1'
   *  Sum: '<S10>/Sum'
   */
  rtb_Add_gl[0] = rtb_M_b_Nm[0] - (Integrator_RateB[1] * rtb_MatrixMultiply3_2 -
    rtb_MatrixMultiply3_1 * Integrator_RateB[2]);

  /* Product: '<S5>/Product1' */
  CJ_Gazebo_Plant_B.Product1_f[0] = 0.0;

  /* Sum: '<S5>/Add1' incorporates:
   *  Product: '<S10>/Element Product'
   *  Product: '<S5>/Matrix Multiply1'
   *  Sum: '<S10>/Sum'
   */
  rtb_Add_gl[1] = rtb_M_b_Nm[1] - (rtb_MatrixMultiply3_0 * Integrator_RateB[2] -
    Integrator_RateB[0] * rtb_MatrixMultiply3_2);

  /* Product: '<S5>/Product1' */
  CJ_Gazebo_Plant_B.Product1_f[1] = 0.0;

  /* Sum: '<S5>/Add1' incorporates:
   *  Product: '<S10>/Element Product'
   *  Product: '<S5>/Matrix Multiply1'
   *  Sum: '<S10>/Sum'
   */
  rtb_Add_gl[2] = rtb_M_b_Nm[2] - (Integrator_RateB[0] * rtb_MatrixMultiply3_1 -
    rtb_MatrixMultiply3_0 * Integrator_RateB[1]);

  /* Product: '<S5>/Product1' incorporates:
   *  Product: '<S5>/Product'
   */
  CJ_Gazebo_Plant_B.Product1_f[2] = 0.0;
  rtb_Atan2 = CJ_Gazebo_Plant_B.Product1_f[0];
  rtb_Atan = CJ_Gazebo_Plant_B.Product1_f[1];
  rtb_Divide1 = CJ_Gazebo_Plant_B.Product1_f[2];
  for (i = 0; i < 3; i++) {
    _mm_storeu_pd(&tmp_5[0], _mm_add_pd(_mm_mul_pd(_mm_loadu_pd
      (&CJ_Gazebo_Plant_ConstB.Product[3 * i]), _mm_set1_pd(rtb_Add_gl[i])),
      _mm_set_pd(rtb_Atan, rtb_Atan2)));
    rtb_Atan2 = tmp_5[0];
    rtb_Atan = tmp_5[1];
    rtb_Divide1 += CJ_Gazebo_Plant_ConstB.Product[3 * i + 2] * rtb_Add_gl[i];
  }

  CJ_Gazebo_Plant_B.Product1_f[2] = rtb_Divide1;
  CJ_Gazebo_Plant_B.Product1_f[1] = rtb_Atan;
  CJ_Gazebo_Plant_B.Product1_f[0] = rtb_Atan2;

  /* MATLAB Function: '<S5>/MATLAB Function' */
  rtb_Atan2 = tan(absxk);
  rtb_Transpose1[0] = 1.0;
  rtb_Transpose1[3] = rtb_Integrator_VelB_tmp * rtb_Atan2;
  rtb_Transpose1[6] = rtb_Add2_tmp_1 * rtb_Atan2;
  rtb_Transpose1[1] = 0.0;
  rtb_Transpose1[4] = rtb_Add2_tmp_1;
  rtb_Transpose1[7] = -rtb_Integrator_VelB_tmp;
  rtb_Transpose1[2] = 0.0;
  rtb_Add2_tmp = 1.0 / rtb_Add2_tmp_2;
  rtb_Transpose1[5] = rtb_Add2_tmp * rtb_Integrator_VelB_tmp;
  rtb_Transpose1[8] = rtb_Add2_tmp * rtb_Add2_tmp_1;

  /* Math: '<S23>/Square2' incorporates:
   *  Math: '<S24>/Square'
   */
  rtb_Add2_tmp_2 = rtb_Add2[0] * rtb_Add2[0];

  /* Math: '<S23>/Square' incorporates:
   *  Math: '<S24>/Square1'
   */
  rtb_Integrator_VelB_tmp = rtb_Add2[2] * rtb_Add2[2];

  /* Sqrt: '<S23>/Sqrt' incorporates:
   *  Math: '<S23>/Square'
   *  Math: '<S23>/Square1'
   *  Math: '<S23>/Square2'
   *  Sum: '<S23>/Add'
   */
  rtb_Sqrt = sqrt((rtb_Add2[1] * rtb_Add2[1] + rtb_Add2_tmp_2) +
                  rtb_Integrator_VelB_tmp);

  /* Trigonometry: '<S22>/Atan2' */
  rtb_Atan2 = rt_atan2d_snf(rtb_Add2[2], rtb_Add2[0]);

  /* Trigonometry: '<S24>/Atan' incorporates:
   *  Sqrt: '<S24>/Sqrt'
   *  Sum: '<S24>/Add'
   */
  rtb_Atan = rt_atan2d_snf(rtb_Add2[1], sqrt(rtb_Add2_tmp_2 +
    rtb_Integrator_VelB_tmp));

  /* Product: '<S11>/Element Product' */
  _mm_storeu_pd(&rtb_ElementProduct_b[0], _mm_mul_pd(_mm_set_pd
    (Integrator_RateB[0], rtb_Integrator_VelB[1]), _mm_set_pd
    (rtb_Integrator_VelB[2], Integrator_RateB[2])));
  _mm_storeu_pd(&rtb_ElementProduct_b[2], _mm_mul_pd(_mm_set_pd
    (Integrator_RateB[1], rtb_Integrator_VelB[0]), _mm_set_pd
    (rtb_Integrator_VelB[2], Integrator_RateB[1])));
  _mm_storeu_pd(&rtb_ElementProduct_b[4], _mm_mul_pd(_mm_set_pd
    (Integrator_RateB[0], rtb_Integrator_VelB[0]), _mm_set_pd
    (rtb_Integrator_VelB[1], Integrator_RateB[2])));

  /* Angle2Quat: '<S5>/Rotation Angles to Quaternions' incorporates:
   *  Outport: '<Root>/state'
   *  SignalConversion generated from: '<S21>/sincos'
   */
  rtb_Divide1 = scale / 2.0;
  rtb_Add2_tmp_1 = cos(rtb_Divide1);
  rtb_MatrixMultiply2_0 = absxk / 2.0;
  rtb_Integrator_VelB_tmp = cos(rtb_MatrixMultiply2_0);
  rtb_Gain_i = t / 2.0;
  rtb_Add2_tmp_2 = cos(rtb_Gain_i);
  rtb_Divide1 = sin(rtb_Divide1);
  rtb_MatrixMultiply2_0 = sin(rtb_MatrixMultiply2_0);
  rtb_Gain_i = sin(rtb_Gain_i);
  rtb_Add2_tmp = rtb_Add2_tmp_1 * rtb_Integrator_VelB_tmp;
  rtb_Gain_m = rtb_Divide1 * rtb_MatrixMultiply2_0;
  CJ_Gazebo_Plant_Y.state.q[0] = rtb_Add2_tmp * rtb_Add2_tmp_2 + rtb_Gain_m *
    rtb_Gain_i;
  rtb_Add2_tmp_1 *= rtb_MatrixMultiply2_0;
  rtb_Integrator_VelB_tmp *= rtb_Divide1;
  CJ_Gazebo_Plant_Y.state.q[1] = rtb_Integrator_VelB_tmp * rtb_Add2_tmp_2 -
    rtb_Add2_tmp_1 * rtb_Gain_i;
  CJ_Gazebo_Plant_Y.state.q[2] = rtb_Add2_tmp_1 * rtb_Add2_tmp_2 +
    rtb_Integrator_VelB_tmp * rtb_Gain_i;
  CJ_Gazebo_Plant_Y.state.q[3] = rtb_Add2_tmp * rtb_Gain_i - rtb_Gain_m *
    rtb_Add2_tmp_2;

  /* Outport: '<Root>/state' incorporates:
   *  BusCreator generated from: '<Root>/state'
   *  Gain: '<S14>/Gain'
   *  Gain: '<S15>/Gain'
   *  Gain: '<S16>/Gain'
   *  Gain: '<S17>/Gain'
   *  Gain: '<S18>/Gain'
   *  Inport: '<Root>/environment'
   *  Product: '<S5>/Divide1'
   *  UnaryMinus: '<S5>/Unary Minus'
   */
  CJ_Gazebo_Plant_Y.state.u_b_dot = CJ_Gazebo_Plant_B.Add[0];
  CJ_Gazebo_Plant_Y.state.v_b_dot = CJ_Gazebo_Plant_B.Add[1];
  CJ_Gazebo_Plant_Y.state.w_b_dot = CJ_Gazebo_Plant_B.Add[2];
  CJ_Gazebo_Plant_Y.state.p_b_dot = CJ_Gazebo_Plant_B.Product1_f[0];
  CJ_Gazebo_Plant_Y.state.q_b_dot = CJ_Gazebo_Plant_B.Product1_f[1];
  CJ_Gazebo_Plant_Y.state.r_b_dot = CJ_Gazebo_Plant_B.Product1_f[2];
  CJ_Gazebo_Plant_Y.state.x_n_dot = CJ_Gazebo_Plant_B.MatrixMultiply2[0];
  CJ_Gazebo_Plant_Y.state.y_n_dot = CJ_Gazebo_Plant_B.MatrixMultiply2[1];
  CJ_Gazebo_Plant_Y.state.z_n_dot = CJ_Gazebo_Plant_B.MatrixMultiply2[2];
  CJ_Gazebo_Plant_Y.state.u_b_mps = rtb_Integrator_VelB[0];
  CJ_Gazebo_Plant_Y.state.v_b_mps = rtb_Integrator_VelB[1];
  CJ_Gazebo_Plant_Y.state.w_b_mps = rtb_Integrator_VelB[2];
  CJ_Gazebo_Plant_Y.state.p_b_rps = Integrator_RateB[0];
  CJ_Gazebo_Plant_Y.state.q_b_rps = Integrator_RateB[1];
  CJ_Gazebo_Plant_Y.state.r_b_rps = Integrator_RateB[2];
  CJ_Gazebo_Plant_Y.state.phi_rad = scale;
  CJ_Gazebo_Plant_Y.state.theta_rad = absxk;
  CJ_Gazebo_Plant_Y.state.psi_rad = t;
  CJ_Gazebo_Plant_Y.state.phi_deg = 57.295779513082323 * scale;
  CJ_Gazebo_Plant_Y.state.theta_deg = 57.295779513082323 * absxk;
  CJ_Gazebo_Plant_Y.state.psi_deg = 57.295779513082323 * t;
  CJ_Gazebo_Plant_Y.state.x_n_m = Integrator_PosE_idx_0;
  CJ_Gazebo_Plant_Y.state.y_n_m = Integrator_PosE_idx_1;
  CJ_Gazebo_Plant_Y.state.z_n_m = Integrator_PosE_idx_2;
  CJ_Gazebo_Plant_Y.state.h_m = -Integrator_PosE_idx_2;
  CJ_Gazebo_Plant_Y.state.V_TAS_mps = rtb_Sqrt;
  CJ_Gazebo_Plant_Y.state.Mach = rtb_Sqrt /
    CJ_Gazebo_Plant_U.environment.speed_of_sound_mps;
  CJ_Gazebo_Plant_Y.state.alpha_rad = rtb_Atan2;
  CJ_Gazebo_Plant_Y.state.beta_rad = rtb_Atan;
  CJ_Gazebo_Plant_Y.state.alpha_deg = 57.295779513082323 * rtb_Atan2;
  CJ_Gazebo_Plant_Y.state.beta_deg = 57.295779513082323 * rtb_Atan;

  /* Gain: '<S20>/Gain' incorporates:
   *  Math: '<S5>/Hypot'
   *  Trigonometry: '<S5>/Atan1'
   *  Trigonometry: '<S5>/Atan2'
   *  UnaryMinus: '<S5>/Unary Minus1'
   */
  _mm_storeu_pd(&tmp_5[0], _mm_mul_pd(_mm_set1_pd(57.295779513082323),
    _mm_set_pd(rt_atan2d_snf(CJ_Gazebo_Plant_B.MatrixMultiply2[1],
    CJ_Gazebo_Plant_B.MatrixMultiply2[0]), rt_atan2d_snf
               (-CJ_Gazebo_Plant_B.MatrixMultiply2[2], rt_hypotd_snf
                (CJ_Gazebo_Plant_B.MatrixMultiply2[1],
                 CJ_Gazebo_Plant_B.MatrixMultiply2[0])))));

  /* Outport: '<Root>/state' incorporates:
   *  Inport: '<Root>/nav_init'
   *  MATLAB Function: '<S5>/ExternalOriginFlatEarthToLLA'
   */
  CJ_Gazebo_Plant_Y.state.gamma_n_deg = tmp_5[0];
  CJ_Gazebo_Plant_Y.state.chi_n_deg = tmp_5[1];
  CJ_Gazebo_Plant_Y.state.PosGPS_vec[0] = Integrator_PosE_idx_0 / 6.378137E+6 *
    180.0 / 3.1415926535897931 + CJ_Gazebo_Plant_U.nav_init.origin_lla[0];
  CJ_Gazebo_Plant_Y.state.PosGPS_vec[1] = Integrator_PosE_idx_1 / (cos
    (CJ_Gazebo_Plant_U.nav_init.origin_lla[0] * 3.1415926535897931 / 180.0) *
    6.378137E+6) * 180.0 / 3.1415926535897931 +
    CJ_Gazebo_Plant_U.nav_init.origin_lla[1];
  CJ_Gazebo_Plant_Y.state.PosGPS_vec[2] = CJ_Gazebo_Plant_U.nav_init.origin_lla
    [2] - Integrator_PosE_idx_2;

  /* Product: '<S5>/Matrix Multiply3' */
  rtb_MatrixMultiply3_0 = 0.0;
  rtb_MatrixMultiply3_1 = 0.0;
  rtb_MatrixMultiply3_2 = 0.0;
  for (i = 0; i < 3; i++) {
    tmp_7 = _mm_add_pd(_mm_mul_pd(_mm_loadu_pd(&rtb_Transpose1[3 * i]),
      _mm_set1_pd(Integrator_RateB[i])), _mm_set_pd(rtb_MatrixMultiply3_1,
      rtb_MatrixMultiply3_0));
    _mm_storeu_pd(&tmp_5[0], tmp_7);
    rtb_MatrixMultiply3_0 = tmp_5[0];
    rtb_MatrixMultiply3_1 = tmp_5[1];
    rtb_MatrixMultiply3_2 += rtb_Transpose1[3 * i + 2] * Integrator_RateB[i];

    /* Outport: '<Root>/state' incorporates:
     *  BusCreator generated from: '<Root>/state'
     *  Inport: '<Root>/environment'
     *  Sum: '<S11>/Sum'
     *  Sum: '<S5>/Add4'
     */
    CJ_Gazebo_Plant_Y.state.WindB_vec[i] = rtb_Add2[i];
    CJ_Gazebo_Plant_Y.state.Accb_mps2[i] = CJ_Gazebo_Plant_B.Add[i] -
      (rtb_ElementProduct_b[i] - rtb_ElementProduct_b[i + 3]);
    CJ_Gazebo_Plant_Y.state.gravity_vec[i] =
      CJ_Gazebo_Plant_U.environment.gravity_ned_mps2[i];
  }

  /* Outport: '<Root>/state' incorporates:
   *  BusCreator generated from: '<Root>/state'
   *  Concatenate: '<S26>/Vector Concatenate'
   *  Product: '<S5>/Matrix Multiply3'
   */
  CJ_Gazebo_Plant_Y.state.phi_dot = rtb_MatrixMultiply3_0;
  CJ_Gazebo_Plant_Y.state.theta_dot = rtb_MatrixMultiply3_1;
  CJ_Gazebo_Plant_Y.state.psi_dot = rtb_MatrixMultiply3_2;
  memcpy(&CJ_Gazebo_Plant_Y.state.DCM_n2b[0], &VectorConcatenate[0], 9U * sizeof
         (real_T));

  /* Outport: '<Root>/atmosphere' incorporates:
   *  BusCreator generated from: '<Root>/atmosphere'
   *  Inport: '<Root>/environment'
   */
  CJ_Gazebo_Plant_Y.atmosphere.Temperature_K =
    CJ_Gazebo_Plant_U.environment.temperature_K;
  CJ_Gazebo_Plant_Y.atmosphere.SoundSpeed_mps =
    CJ_Gazebo_Plant_U.environment.speed_of_sound_mps;
  CJ_Gazebo_Plant_Y.atmosphere.AirPressure_Pa =
    CJ_Gazebo_Plant_U.environment.pressure_Pa;
  CJ_Gazebo_Plant_Y.atmosphere.AirDensity_kgpm3 =
    CJ_Gazebo_Plant_U.environment.density_kgpm3;

  /* Outport: '<Root>/force_moment' incorporates:
   *  BusCreator generated from: '<Root>/force_moment'
   */
  CJ_Gazebo_Plant_Y.force_moment.F_b_N[0] = rtb_F_b_N[0];
  CJ_Gazebo_Plant_Y.force_moment.M_b_Nm[0] = rtb_M_b_Nm[0];
  CJ_Gazebo_Plant_Y.force_moment.F_b_N[1] = rtb_F_b_N[1];
  CJ_Gazebo_Plant_Y.force_moment.M_b_Nm[1] = rtb_M_b_Nm[1];
  CJ_Gazebo_Plant_Y.force_moment.F_b_N[2] = rtb_F_b_N[2];
  CJ_Gazebo_Plant_Y.force_moment.M_b_Nm[2] = rtb_M_b_Nm[2];
  if (tmp_0) {
    /* Outport: '<Root>/rpm' incorporates:
     *  BusCreator generated from: '<Root>/rpm'
     */
    CJ_Gazebo_Plant_Y.rpm.RPM1 = rtb_Switch;
    CJ_Gazebo_Plant_Y.rpm.RPM2 = rtb_Switch_p;
    CJ_Gazebo_Plant_Y.rpm.RPM3 = rtb_Switch_bm;
    CJ_Gazebo_Plant_Y.rpm.RPM4 = rtb_Switch_j;
  }

  /* MATLAB Function: '<S27>/MATLAB Function1' */
  tmp_2[0] = 0.0;
  tmp_7 = _mm_set1_pd(0.5);
  _mm_storeu_pd(&tmp_5[0], _mm_mul_pd(tmp_7, _mm_set_pd(-Integrator_RateB[1],
    -Integrator_RateB[0])));
  tmp_2[4] = tmp_5[0];
  tmp_2[8] = tmp_5[1];
  _mm_storeu_pd(&tmp_5[0], _mm_mul_pd(tmp_7, _mm_set_pd(Integrator_RateB[0],
    -Integrator_RateB[2])));
  tmp_2[12] = tmp_5[0];
  tmp_2[1] = tmp_5[1];
  tmp_2[5] = 0.0;
  _mm_storeu_pd(&tmp_5[0], _mm_mul_pd(tmp_7, _mm_set_pd(-Integrator_RateB[1],
    Integrator_RateB[2])));
  tmp_2[9] = tmp_5[0];
  tmp_2[13] = tmp_5[1];
  _mm_storeu_pd(&tmp_5[0], _mm_mul_pd(tmp_7, _mm_set_pd(-Integrator_RateB[2],
    Integrator_RateB[1])));
  tmp_2[2] = tmp_5[0];
  tmp_2[6] = tmp_5[1];
  tmp_2[10] = 0.0;
  _mm_storeu_pd(&tmp_5[0], _mm_mul_pd(tmp_7, _mm_set_pd(Integrator_RateB[2],
    Integrator_RateB[0])));
  tmp_2[14] = tmp_5[0];
  tmp_2[3] = tmp_5[1];
  _mm_storeu_pd(&tmp_5[0], _mm_mul_pd(tmp_7, _mm_set_pd(-Integrator_RateB[0],
    Integrator_RateB[1])));
  tmp_2[7] = tmp_5[0];
  tmp_2[11] = tmp_5[1];
  tmp_2[15] = 0.0;
  rtb_Gain_m = 0.0;
  tmp_3 = 0.0;
  rtb_Add2_tmp = 0.0;
  rtb_Switch = 0.0;
  for (i = 0; i < 4; i++) {
    Product1_tmp = i << 2;
    tmp_7 = _mm_set1_pd(rtb_q_norm[i]);
    tmp_6 = _mm_add_pd(_mm_mul_pd(_mm_loadu_pd(&tmp_2[Product1_tmp]), tmp_7),
                       _mm_set_pd(tmp_3, rtb_Gain_m));
    _mm_storeu_pd(&tmp_5[0], tmp_6);
    rtb_Gain_m = tmp_5[0];
    tmp_3 = tmp_5[1];
    tmp_7 = _mm_add_pd(_mm_mul_pd(_mm_loadu_pd(&tmp_2[Product1_tmp + 2]), tmp_7),
                       _mm_set_pd(rtb_Switch, rtb_Add2_tmp));
    _mm_storeu_pd(&tmp_5[0], tmp_7);
    rtb_Add2_tmp = tmp_5[0];
    rtb_Switch = tmp_5[1];
  }

  CJ_Gazebo_Plant_B.dq[0] = rtb_Gain_m;
  CJ_Gazebo_Plant_B.dq[1] = tmp_3;
  CJ_Gazebo_Plant_B.dq[2] = rtb_Add2_tmp;
  CJ_Gazebo_Plant_B.dq[3] = rtb_Switch;

  /* End of MATLAB Function: '<S27>/MATLAB Function1' */
  if (tmp_1) {
    /* If: '<S40>/If1' */
    rtAction = -1;
    if (tmp) {
      CJ_Gazebo_Plant_DW.If1_ActiveSubsystem = -1;
    } else {
      rtAction = CJ_Gazebo_Plant_DW.If1_ActiveSubsystem;
    }

    if (rtAction == 0) {
      /* Outputs for IfAction SubSystem: '<S40>/If Warning//Error' incorporates:
       *  ActionPort: '<S64>/if'
       */
      CJ_Gazebo_Plant_IfWarningError(VectorConcatenate, 1,
        4.4408920985006262E-16);

      /* End of Outputs for SubSystem: '<S40>/If Warning//Error' */
    }

    /* If: '<S81>/If1' */
    rtAction = -1;
    if (tmp) {
      CJ_Gazebo_Plant_DW.If1_ActiveSubsystem_p = -1;
    } else {
      rtAction = CJ_Gazebo_Plant_DW.If1_ActiveSubsystem_p;
    }

    if (rtAction == 0) {
      /* Outputs for IfAction SubSystem: '<S81>/If Warning//Error' incorporates:
       *  ActionPort: '<S105>/if'
       */
      CJ_Gazebo_Plant_IfWarningError(VectorConcatenate_o, 1,
        4.4408920985006262E-16);

      /* End of Outputs for SubSystem: '<S81>/If Warning//Error' */
    }
  }

  /* TransportDelay: '<S141>/delayed_target ' */
  rtb_Switch_p = rt_TDelayInterpolate(CJ_Gazebo_Plant_M->Timing.t[0] -
    0.017999999999998906,CJ_Gazebo_Plant_DW.delayed_target_RWORK[0],(real_T *)
    CJ_Gazebo_Plant_DW.delayed_target_PWORK[0],
    CJ_Gazebo_Plant_DW.delayed_target_IWORK[3],
    &CJ_Gazebo_Plant_DW.delayed_target_IWORK[2],
    CJ_Gazebo_Plant_DW.delayed_target_IWORK[0],
    CJ_Gazebo_Plant_DW.delayed_target_IWORK[1],0.0,false,rtmIsMinorTimeStep
    (CJ_Gazebo_Plant_M) && (((real_T *)CJ_Gazebo_Plant_DW.delayed_target_PWORK[0])
    [CJ_Gazebo_Plant_DW.delayed_target_IWORK[1] +
    CJ_Gazebo_Plant_DW.delayed_target_IWORK[3]] == CJ_Gazebo_Plant_M->Timing.t[0]));

  /* TransportDelay: '<S141>/startup_delay_target ' */
  rtb_Switch = rt_TDelayInterpolate(CJ_Gazebo_Plant_M->Timing.t[0] - 0.35,
    CJ_Gazebo_Plant_DW.startup_delay_target_RWORK[0],(real_T *)
    CJ_Gazebo_Plant_DW.startup_delay_target_PWORK[0],
    CJ_Gazebo_Plant_DW.startup_delay_target_IWORK[3],
    &CJ_Gazebo_Plant_DW.startup_delay_target_IWORK[2],
    CJ_Gazebo_Plant_DW.startup_delay_target_IWORK[0],
    CJ_Gazebo_Plant_DW.startup_delay_target_IWORK[1],0.0,false,
    rtmIsMinorTimeStep(CJ_Gazebo_Plant_M) && (((real_T *)
    CJ_Gazebo_Plant_DW.startup_delay_target_PWORK[0])
    [CJ_Gazebo_Plant_DW.startup_delay_target_IWORK[1] +
    CJ_Gazebo_Plant_DW.startup_delay_target_IWORK[3]] ==
    CJ_Gazebo_Plant_M->Timing.t[0]));

  /* Switch: '<S141>/Switch' */
  if (!(Integrator > 500.0)) {
    rtb_Switch_p = rtb_Switch;
  }

  /* End of Switch: '<S141>/Switch' */

  /* Integrator: '<S143>/Integrator' */
  rtb_Switch = CJ_Gazebo_Plant_X.Integrator_CSTATE_f;

  /* Sum: '<S143>/Add' incorporates:
   *  Integrator: '<S143>/Integrator'
   */
  rtb_Switch_j = rtb_Switch_p - CJ_Gazebo_Plant_X.Integrator_CSTATE_f;

  /* TransportDelay: '<S141>/delayed_throttle' */
  rtb_Switch_p = rt_TDelayInterpolate(CJ_Gazebo_Plant_M->Timing.t[0] -
    0.017999999999998906,CJ_Gazebo_Plant_DW.delayed_throttle_RWORK[0],(real_T *)
    CJ_Gazebo_Plant_DW.delayed_throttle_PWORK[0],
    CJ_Gazebo_Plant_DW.delayed_throttle_IWORK[3],
    &CJ_Gazebo_Plant_DW.delayed_throttle_IWORK[2],
    CJ_Gazebo_Plant_DW.delayed_throttle_IWORK[0],
    CJ_Gazebo_Plant_DW.delayed_throttle_IWORK[1],0.0,false,rtmIsMinorTimeStep
    (CJ_Gazebo_Plant_M) && (((real_T *)
    CJ_Gazebo_Plant_DW.delayed_throttle_PWORK[0])
    [CJ_Gazebo_Plant_DW.delayed_throttle_IWORK[1] +
    CJ_Gazebo_Plant_DW.delayed_throttle_IWORK[3]] == CJ_Gazebo_Plant_M->
    Timing.t[0]));

  /* TransportDelay: '<S141>/startup_delay_throttle' */
  rtb_Switch_bm = rt_TDelayInterpolate(CJ_Gazebo_Plant_M->Timing.t[0] - 0.35,
    CJ_Gazebo_Plant_DW.startup_delay_throttle_RWORK[0],(real_T *)
    CJ_Gazebo_Plant_DW.startup_delay_throttle_PWORK[0],
    CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK[3],
    &CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK[2],
    CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK[0],
    CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK[1],0.0,false,
    rtmIsMinorTimeStep(CJ_Gazebo_Plant_M) && (((real_T *)
    CJ_Gazebo_Plant_DW.startup_delay_throttle_PWORK[0])
    [CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK[1] +
    CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK[3]] ==
    CJ_Gazebo_Plant_M->Timing.t[0]));

  /* Switch: '<S141>/Switch1' */
  if (Integrator > 500.0) {
    rtb_Switch_bm = rtb_Switch_p;
  }

  /* Switch: '<S143>/Switch' incorporates:
   *  Constant: '<S143>/Constant'
   *  Constant: '<S143>/Constant1'
   *  Switch: '<S141>/Switch1'
   */
  if (rtb_Switch_bm > 0.040441377924248616) {
    rtb_Add2_tmp = 0.0069930069930068438;
  } else {
    rtb_Add2_tmp = 0.35;
  }

  /* Product: '<S143>/Divide1' incorporates:
   *  Constant: '<S143>/Constant2'
   *  Product: '<S143>/Divide'
   *  Switch: '<S143>/Switch'
   */
  CJ_Gazebo_Plant_B.Saturation = 1.0 / rtb_Add2_tmp * rtb_Switch_j;

  /* Saturate: '<S143>/Saturation' */
  if (CJ_Gazebo_Plant_B.Saturation > 68127.0000000037) {
    /* Product: '<S143>/Divide1' incorporates:
     *  Saturate: '<S143>/Saturation'
     */
    CJ_Gazebo_Plant_B.Saturation = 68127.0000000037;
  } else if (CJ_Gazebo_Plant_B.Saturation < -78341.500000001659) {
    /* Product: '<S143>/Divide1' incorporates:
     *  Saturate: '<S143>/Saturation'
     */
    CJ_Gazebo_Plant_B.Saturation = -78341.500000001659;
  }

  /* End of Saturate: '<S143>/Saturation' */

  /* Product: '<S144>/Divide' incorporates:
   *  Constant: '<S144>/Constant1'
   *  Sum: '<S144>/Add'
   */
  CJ_Gazebo_Plant_B.Divide = (rtb_Switch - Integrator) / 0.0069930069930068438;

  /* MATLAB Function: '<S142>/VoltageCorrection' incorporates:
   *  Constant: '<S7>/Constant'
   *  Inport: '<Root>/motor1'
   *  Lookup_n-D: '<S142>/VoltageExponent'
   */
  CJ_Gazebo_Pla_VoltageCorrection(look1_binlcapw(CJ_Gazebo_Plant_U.pwm1,
    CJ_Gazebo_Plant_ConstP.pooled43, CJ_Gazebo_Plant_ConstP.pooled42, 2U), 48.0,
    &rtb_Switch);

  /* Product: '<S142>/ApplyVoltage' incorporates:
   *  Inport: '<Root>/motor1'
   *  Lookup_n-D: '<S142>/BaseRPM_48V'
   */
  CJ_Gazebo_Plant_B.ApplyVoltage = look1_binlcapw(CJ_Gazebo_Plant_U.pwm1,
    CJ_Gazebo_Plant_ConstP.pooled41, CJ_Gazebo_Plant_ConstP.pooled40, 15U) *
    rtb_Switch;

  /* TransportDelay: '<S147>/delayed_target ' */
  rtb_Switch_p = rt_TDelayInterpolate(CJ_Gazebo_Plant_M->Timing.t[0] -
    0.017999999999998906,CJ_Gazebo_Plant_DW.delayed_target_RWORK_n[0],(real_T *)
    CJ_Gazebo_Plant_DW.delayed_target_PWORK_k[0],
    CJ_Gazebo_Plant_DW.delayed_target_IWORK_c[3],
    &CJ_Gazebo_Plant_DW.delayed_target_IWORK_c[2],
    CJ_Gazebo_Plant_DW.delayed_target_IWORK_c[0],
    CJ_Gazebo_Plant_DW.delayed_target_IWORK_c[1],0.0,false,rtmIsMinorTimeStep
    (CJ_Gazebo_Plant_M) && (((real_T *)
    CJ_Gazebo_Plant_DW.delayed_target_PWORK_k[0])
    [CJ_Gazebo_Plant_DW.delayed_target_IWORK_c[1] +
    CJ_Gazebo_Plant_DW.delayed_target_IWORK_c[3]] == CJ_Gazebo_Plant_M->
    Timing.t[0]));

  /* TransportDelay: '<S147>/startup_delay_target ' */
  rtb_Switch = rt_TDelayInterpolate(CJ_Gazebo_Plant_M->Timing.t[0] - 0.35,
    CJ_Gazebo_Plant_DW.startup_delay_target_RWORK_c[0],(real_T *)
    CJ_Gazebo_Plant_DW.startup_delay_target_PWORK_m[0],
    CJ_Gazebo_Plant_DW.startup_delay_target_IWORK_m[3],
    &CJ_Gazebo_Plant_DW.startup_delay_target_IWORK_m[2],
    CJ_Gazebo_Plant_DW.startup_delay_target_IWORK_m[0],
    CJ_Gazebo_Plant_DW.startup_delay_target_IWORK_m[1],0.0,false,
    rtmIsMinorTimeStep(CJ_Gazebo_Plant_M) && (((real_T *)
    CJ_Gazebo_Plant_DW.startup_delay_target_PWORK_m[0])
    [CJ_Gazebo_Plant_DW.startup_delay_target_IWORK_m[1] +
    CJ_Gazebo_Plant_DW.startup_delay_target_IWORK_m[3]] ==
    CJ_Gazebo_Plant_M->Timing.t[0]));

  /* Switch: '<S147>/Switch' */
  if (!(rtb_sincos_o1_idx_0 > 500.0)) {
    rtb_Switch_p = rtb_Switch;
  }

  /* End of Switch: '<S147>/Switch' */

  /* Integrator: '<S149>/Integrator' */
  rtb_Switch = CJ_Gazebo_Plant_X.Integrator_CSTATE_n;

  /* Sum: '<S149>/Add' incorporates:
   *  Integrator: '<S149>/Integrator'
   */
  rtb_Switch_j = rtb_Switch_p - CJ_Gazebo_Plant_X.Integrator_CSTATE_n;

  /* TransportDelay: '<S147>/delayed_throttle' */
  rtb_Switch_p = rt_TDelayInterpolate(CJ_Gazebo_Plant_M->Timing.t[0] -
    0.017999999999998906,CJ_Gazebo_Plant_DW.delayed_throttle_RWORK_o[0],(real_T *)
    CJ_Gazebo_Plant_DW.delayed_throttle_PWORK_l[0],
    CJ_Gazebo_Plant_DW.delayed_throttle_IWORK_e[3],
    &CJ_Gazebo_Plant_DW.delayed_throttle_IWORK_e[2],
    CJ_Gazebo_Plant_DW.delayed_throttle_IWORK_e[0],
    CJ_Gazebo_Plant_DW.delayed_throttle_IWORK_e[1],0.0,false,rtmIsMinorTimeStep
    (CJ_Gazebo_Plant_M) && (((real_T *)
    CJ_Gazebo_Plant_DW.delayed_throttle_PWORK_l[0])
    [CJ_Gazebo_Plant_DW.delayed_throttle_IWORK_e[1] +
    CJ_Gazebo_Plant_DW.delayed_throttle_IWORK_e[3]] ==
    CJ_Gazebo_Plant_M->Timing.t[0]));

  /* TransportDelay: '<S147>/startup_delay_throttle' */
  rtb_Switch_bm = rt_TDelayInterpolate(CJ_Gazebo_Plant_M->Timing.t[0] - 0.35,
    CJ_Gazebo_Plant_DW.startup_delay_throttle_RWORK_a[0],(real_T *)
    CJ_Gazebo_Plant_DW.startup_delay_throttle_PWORK_f[0],
    CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK_b[3],
    &CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK_b[2],
    CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK_b[0],
    CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK_b[1],0.0,false,
    rtmIsMinorTimeStep(CJ_Gazebo_Plant_M) && (((real_T *)
    CJ_Gazebo_Plant_DW.startup_delay_throttle_PWORK_f[0])
    [CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK_b[1] +
    CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK_b[3]] ==
    CJ_Gazebo_Plant_M->Timing.t[0]));

  /* Switch: '<S147>/Switch1' */
  if (rtb_sincos_o1_idx_0 > 500.0) {
    rtb_Switch_bm = rtb_Switch_p;
  }

  /* Switch: '<S149>/Switch' incorporates:
   *  Constant: '<S149>/Constant'
   *  Constant: '<S149>/Constant1'
   *  Switch: '<S147>/Switch1'
   */
  if (rtb_Switch_bm > 0.040441377924248616) {
    rtb_Add2_tmp = 0.0069930069930068438;
  } else {
    rtb_Add2_tmp = 0.35;
  }

  /* Product: '<S149>/Divide1' incorporates:
   *  Constant: '<S149>/Constant2'
   *  Product: '<S149>/Divide'
   *  Switch: '<S149>/Switch'
   */
  CJ_Gazebo_Plant_B.Saturation_h = 1.0 / rtb_Add2_tmp * rtb_Switch_j;

  /* Saturate: '<S149>/Saturation' */
  if (CJ_Gazebo_Plant_B.Saturation_h > 68127.0000000037) {
    /* Product: '<S149>/Divide1' incorporates:
     *  Saturate: '<S149>/Saturation'
     */
    CJ_Gazebo_Plant_B.Saturation_h = 68127.0000000037;
  } else if (CJ_Gazebo_Plant_B.Saturation_h < -78341.500000001659) {
    /* Product: '<S149>/Divide1' incorporates:
     *  Saturate: '<S149>/Saturation'
     */
    CJ_Gazebo_Plant_B.Saturation_h = -78341.500000001659;
  }

  /* End of Saturate: '<S149>/Saturation' */

  /* Product: '<S150>/Divide' incorporates:
   *  Constant: '<S150>/Constant1'
   *  Sum: '<S150>/Add'
   */
  CJ_Gazebo_Plant_B.Divide_a = (rtb_Switch - rtb_sincos_o1_idx_0) /
    0.0069930069930068438;

  /* MATLAB Function: '<S148>/VoltageCorrection' incorporates:
   *  Constant: '<S7>/Constant'
   *  Inport: '<Root>/motor2'
   *  Lookup_n-D: '<S148>/VoltageExponent'
   */
  CJ_Gazebo_Pla_VoltageCorrection(look1_binlcapw(CJ_Gazebo_Plant_U.pwm2,
    CJ_Gazebo_Plant_ConstP.pooled43, CJ_Gazebo_Plant_ConstP.pooled42, 2U), 48.0,
    &rtb_Switch);

  /* Product: '<S148>/ApplyVoltage' incorporates:
   *  Inport: '<Root>/motor2'
   *  Lookup_n-D: '<S148>/BaseRPM_48V'
   */
  CJ_Gazebo_Plant_B.ApplyVoltage_l = look1_binlcapw(CJ_Gazebo_Plant_U.pwm2,
    CJ_Gazebo_Plant_ConstP.pooled41, CJ_Gazebo_Plant_ConstP.pooled40, 15U) *
    rtb_Switch;

  /* TransportDelay: '<S153>/delayed_target ' */
  rtb_Switch_p = rt_TDelayInterpolate(CJ_Gazebo_Plant_M->Timing.t[0] -
    0.017999999999998906,CJ_Gazebo_Plant_DW.delayed_target_RWORK_l[0],(real_T *)
    CJ_Gazebo_Plant_DW.delayed_target_PWORK_n[0],
    CJ_Gazebo_Plant_DW.delayed_target_IWORK_p[3],
    &CJ_Gazebo_Plant_DW.delayed_target_IWORK_p[2],
    CJ_Gazebo_Plant_DW.delayed_target_IWORK_p[0],
    CJ_Gazebo_Plant_DW.delayed_target_IWORK_p[1],0.0,false,rtmIsMinorTimeStep
    (CJ_Gazebo_Plant_M) && (((real_T *)
    CJ_Gazebo_Plant_DW.delayed_target_PWORK_n[0])
    [CJ_Gazebo_Plant_DW.delayed_target_IWORK_p[1] +
    CJ_Gazebo_Plant_DW.delayed_target_IWORK_p[3]] == CJ_Gazebo_Plant_M->
    Timing.t[0]));

  /* TransportDelay: '<S153>/startup_delay_target ' */
  rtb_Switch = rt_TDelayInterpolate(CJ_Gazebo_Plant_M->Timing.t[0] - 0.35,
    CJ_Gazebo_Plant_DW.startup_delay_target_RWORK_f[0],(real_T *)
    CJ_Gazebo_Plant_DW.startup_delay_target_PWORK_l[0],
    CJ_Gazebo_Plant_DW.startup_delay_target_IWORK_i[3],
    &CJ_Gazebo_Plant_DW.startup_delay_target_IWORK_i[2],
    CJ_Gazebo_Plant_DW.startup_delay_target_IWORK_i[0],
    CJ_Gazebo_Plant_DW.startup_delay_target_IWORK_i[1],0.0,false,
    rtmIsMinorTimeStep(CJ_Gazebo_Plant_M) && (((real_T *)
    CJ_Gazebo_Plant_DW.startup_delay_target_PWORK_l[0])
    [CJ_Gazebo_Plant_DW.startup_delay_target_IWORK_i[1] +
    CJ_Gazebo_Plant_DW.startup_delay_target_IWORK_i[3]] ==
    CJ_Gazebo_Plant_M->Timing.t[0]));

  /* Switch: '<S153>/Switch' */
  if (!(z > 500.0)) {
    rtb_Switch_p = rtb_Switch;
  }

  /* End of Switch: '<S153>/Switch' */

  /* Integrator: '<S155>/Integrator' */
  rtb_Switch = CJ_Gazebo_Plant_X.Integrator_CSTATE_mw;

  /* Sum: '<S155>/Add' incorporates:
   *  Integrator: '<S155>/Integrator'
   */
  rtb_Switch_j = rtb_Switch_p - CJ_Gazebo_Plant_X.Integrator_CSTATE_mw;

  /* TransportDelay: '<S153>/delayed_throttle' */
  rtb_Switch_p = rt_TDelayInterpolate(CJ_Gazebo_Plant_M->Timing.t[0] -
    0.017999999999998906,CJ_Gazebo_Plant_DW.delayed_throttle_RWORK_h[0],(real_T *)
    CJ_Gazebo_Plant_DW.delayed_throttle_PWORK_n[0],
    CJ_Gazebo_Plant_DW.delayed_throttle_IWORK_j[3],
    &CJ_Gazebo_Plant_DW.delayed_throttle_IWORK_j[2],
    CJ_Gazebo_Plant_DW.delayed_throttle_IWORK_j[0],
    CJ_Gazebo_Plant_DW.delayed_throttle_IWORK_j[1],0.0,false,rtmIsMinorTimeStep
    (CJ_Gazebo_Plant_M) && (((real_T *)
    CJ_Gazebo_Plant_DW.delayed_throttle_PWORK_n[0])
    [CJ_Gazebo_Plant_DW.delayed_throttle_IWORK_j[1] +
    CJ_Gazebo_Plant_DW.delayed_throttle_IWORK_j[3]] ==
    CJ_Gazebo_Plant_M->Timing.t[0]));

  /* TransportDelay: '<S153>/startup_delay_throttle' */
  rtb_Switch_bm = rt_TDelayInterpolate(CJ_Gazebo_Plant_M->Timing.t[0] - 0.35,
    CJ_Gazebo_Plant_DW.startup_delay_throttle_RWORK_m[0],(real_T *)
    CJ_Gazebo_Plant_DW.startup_delay_throttle_PWORK_h[0],
    CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK_c[3],
    &CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK_c[2],
    CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK_c[0],
    CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK_c[1],0.0,false,
    rtmIsMinorTimeStep(CJ_Gazebo_Plant_M) && (((real_T *)
    CJ_Gazebo_Plant_DW.startup_delay_throttle_PWORK_h[0])
    [CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK_c[1] +
    CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK_c[3]] ==
    CJ_Gazebo_Plant_M->Timing.t[0]));

  /* Switch: '<S153>/Switch1' */
  if (z > 500.0) {
    rtb_Switch_bm = rtb_Switch_p;
  }

  /* Switch: '<S155>/Switch' incorporates:
   *  Constant: '<S155>/Constant'
   *  Constant: '<S155>/Constant1'
   *  Switch: '<S153>/Switch1'
   */
  if (rtb_Switch_bm > 0.040441377924248616) {
    rtb_Add2_tmp = 0.0069930069930068438;
  } else {
    rtb_Add2_tmp = 0.35;
  }

  /* Product: '<S155>/Divide1' incorporates:
   *  Constant: '<S155>/Constant2'
   *  Product: '<S155>/Divide'
   *  Switch: '<S155>/Switch'
   */
  CJ_Gazebo_Plant_B.Saturation_j = 1.0 / rtb_Add2_tmp * rtb_Switch_j;

  /* Saturate: '<S155>/Saturation' */
  if (CJ_Gazebo_Plant_B.Saturation_j > 68127.0000000037) {
    /* Product: '<S155>/Divide1' incorporates:
     *  Saturate: '<S155>/Saturation'
     */
    CJ_Gazebo_Plant_B.Saturation_j = 68127.0000000037;
  } else if (CJ_Gazebo_Plant_B.Saturation_j < -78341.500000001659) {
    /* Product: '<S155>/Divide1' incorporates:
     *  Saturate: '<S155>/Saturation'
     */
    CJ_Gazebo_Plant_B.Saturation_j = -78341.500000001659;
  }

  /* End of Saturate: '<S155>/Saturation' */

  /* Product: '<S156>/Divide' incorporates:
   *  Constant: '<S156>/Constant1'
   *  Sum: '<S156>/Add'
   */
  CJ_Gazebo_Plant_B.Divide_f = (rtb_Switch - z) / 0.0069930069930068438;

  /* MATLAB Function: '<S154>/VoltageCorrection' incorporates:
   *  Constant: '<S7>/Constant'
   *  Inport: '<Root>/motor3'
   *  Lookup_n-D: '<S154>/VoltageExponent'
   */
  CJ_Gazebo_Pla_VoltageCorrection(look1_binlcapw(CJ_Gazebo_Plant_U.pwm3,
    CJ_Gazebo_Plant_ConstP.pooled43, CJ_Gazebo_Plant_ConstP.pooled42, 2U), 48.0,
    &rtb_Switch);

  /* Product: '<S154>/ApplyVoltage' incorporates:
   *  Inport: '<Root>/motor3'
   *  Lookup_n-D: '<S154>/BaseRPM_48V'
   */
  CJ_Gazebo_Plant_B.ApplyVoltage_o = look1_binlcapw(CJ_Gazebo_Plant_U.pwm3,
    CJ_Gazebo_Plant_ConstP.pooled41, CJ_Gazebo_Plant_ConstP.pooled40, 15U) *
    rtb_Switch;

  /* TransportDelay: '<S159>/delayed_target ' */
  rtb_Switch_p = rt_TDelayInterpolate(CJ_Gazebo_Plant_M->Timing.t[0] -
    0.017999999999998906,CJ_Gazebo_Plant_DW.delayed_target_RWORK_o[0],(real_T *)
    CJ_Gazebo_Plant_DW.delayed_target_PWORK_e[0],
    CJ_Gazebo_Plant_DW.delayed_target_IWORK_e[3],
    &CJ_Gazebo_Plant_DW.delayed_target_IWORK_e[2],
    CJ_Gazebo_Plant_DW.delayed_target_IWORK_e[0],
    CJ_Gazebo_Plant_DW.delayed_target_IWORK_e[1],0.0,false,rtmIsMinorTimeStep
    (CJ_Gazebo_Plant_M) && (((real_T *)
    CJ_Gazebo_Plant_DW.delayed_target_PWORK_e[0])
    [CJ_Gazebo_Plant_DW.delayed_target_IWORK_e[1] +
    CJ_Gazebo_Plant_DW.delayed_target_IWORK_e[3]] == CJ_Gazebo_Plant_M->
    Timing.t[0]));

  /* TransportDelay: '<S159>/startup_delay_target ' */
  rtb_Switch = rt_TDelayInterpolate(CJ_Gazebo_Plant_M->Timing.t[0] - 0.35,
    CJ_Gazebo_Plant_DW.startup_delay_target_RWORK_i[0],(real_T *)
    CJ_Gazebo_Plant_DW.startup_delay_target_PWORK_c[0],
    CJ_Gazebo_Plant_DW.startup_delay_target_IWORK_f[3],
    &CJ_Gazebo_Plant_DW.startup_delay_target_IWORK_f[2],
    CJ_Gazebo_Plant_DW.startup_delay_target_IWORK_f[0],
    CJ_Gazebo_Plant_DW.startup_delay_target_IWORK_f[1],0.0,false,
    rtmIsMinorTimeStep(CJ_Gazebo_Plant_M) && (((real_T *)
    CJ_Gazebo_Plant_DW.startup_delay_target_PWORK_c[0])
    [CJ_Gazebo_Plant_DW.startup_delay_target_IWORK_f[1] +
    CJ_Gazebo_Plant_DW.startup_delay_target_IWORK_f[3]] ==
    CJ_Gazebo_Plant_M->Timing.t[0]));

  /* Switch: '<S159>/Switch' */
  if (!(Integrator_ks > 500.0)) {
    rtb_Switch_p = rtb_Switch;
  }

  /* End of Switch: '<S159>/Switch' */

  /* Integrator: '<S161>/Integrator' */
  rtb_Switch = CJ_Gazebo_Plant_X.Integrator_CSTATE_e;

  /* Sum: '<S161>/Add' incorporates:
   *  Integrator: '<S161>/Integrator'
   */
  rtb_Switch_j = rtb_Switch_p - CJ_Gazebo_Plant_X.Integrator_CSTATE_e;

  /* TransportDelay: '<S159>/delayed_throttle' */
  rtb_Switch_p = rt_TDelayInterpolate(CJ_Gazebo_Plant_M->Timing.t[0] -
    0.017999999999998906,CJ_Gazebo_Plant_DW.delayed_throttle_RWORK_n[0],(real_T *)
    CJ_Gazebo_Plant_DW.delayed_throttle_PWORK_p[0],
    CJ_Gazebo_Plant_DW.delayed_throttle_IWORK_m[3],
    &CJ_Gazebo_Plant_DW.delayed_throttle_IWORK_m[2],
    CJ_Gazebo_Plant_DW.delayed_throttle_IWORK_m[0],
    CJ_Gazebo_Plant_DW.delayed_throttle_IWORK_m[1],0.0,false,rtmIsMinorTimeStep
    (CJ_Gazebo_Plant_M) && (((real_T *)
    CJ_Gazebo_Plant_DW.delayed_throttle_PWORK_p[0])
    [CJ_Gazebo_Plant_DW.delayed_throttle_IWORK_m[1] +
    CJ_Gazebo_Plant_DW.delayed_throttle_IWORK_m[3]] ==
    CJ_Gazebo_Plant_M->Timing.t[0]));

  /* TransportDelay: '<S159>/startup_delay_throttle' */
  rtb_Switch_bm = rt_TDelayInterpolate(CJ_Gazebo_Plant_M->Timing.t[0] - 0.35,
    CJ_Gazebo_Plant_DW.startup_delay_throttle_RWORK_ac[0],(real_T *)
    CJ_Gazebo_Plant_DW.startup_delay_throttle_PWORK_fd[0],
    CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK_j[3],
    &CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK_j[2],
    CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK_j[0],
    CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK_j[1],0.0,false,
    rtmIsMinorTimeStep(CJ_Gazebo_Plant_M) && (((real_T *)
    CJ_Gazebo_Plant_DW.startup_delay_throttle_PWORK_fd[0])
    [CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK_j[1] +
    CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK_j[3]] ==
    CJ_Gazebo_Plant_M->Timing.t[0]));

  /* Switch: '<S159>/Switch1' */
  if (Integrator_ks > 500.0) {
    rtb_Switch_bm = rtb_Switch_p;
  }

  /* Switch: '<S161>/Switch' incorporates:
   *  Constant: '<S161>/Constant'
   *  Constant: '<S161>/Constant1'
   *  Switch: '<S159>/Switch1'
   */
  if (rtb_Switch_bm > 0.040441377924248616) {
    rtb_Add2_tmp = 0.0069930069930068438;
  } else {
    rtb_Add2_tmp = 0.35;
  }

  /* Product: '<S161>/Divide1' incorporates:
   *  Constant: '<S161>/Constant2'
   *  Product: '<S161>/Divide'
   *  Switch: '<S161>/Switch'
   */
  CJ_Gazebo_Plant_B.Saturation_m = 1.0 / rtb_Add2_tmp * rtb_Switch_j;

  /* Saturate: '<S161>/Saturation' */
  if (CJ_Gazebo_Plant_B.Saturation_m > 68127.0000000037) {
    /* Product: '<S161>/Divide1' incorporates:
     *  Saturate: '<S161>/Saturation'
     */
    CJ_Gazebo_Plant_B.Saturation_m = 68127.0000000037;
  } else if (CJ_Gazebo_Plant_B.Saturation_m < -78341.500000001659) {
    /* Product: '<S161>/Divide1' incorporates:
     *  Saturate: '<S161>/Saturation'
     */
    CJ_Gazebo_Plant_B.Saturation_m = -78341.500000001659;
  }

  /* End of Saturate: '<S161>/Saturation' */

  /* Product: '<S162>/Divide' incorporates:
   *  Constant: '<S162>/Constant1'
   *  Sum: '<S162>/Add'
   */
  CJ_Gazebo_Plant_B.Divide_e = (rtb_Switch - Integrator_ks) /
    0.0069930069930068438;

  /* MATLAB Function: '<S160>/VoltageCorrection' incorporates:
   *  Constant: '<S7>/Constant'
   *  Inport: '<Root>/motor4'
   *  Lookup_n-D: '<S160>/VoltageExponent'
   */
  CJ_Gazebo_Pla_VoltageCorrection(look1_binlcapw(CJ_Gazebo_Plant_U.pwm4,
    CJ_Gazebo_Plant_ConstP.pooled43, CJ_Gazebo_Plant_ConstP.pooled42, 2U), 48.0,
    &rtb_Switch);

  /* Product: '<S160>/ApplyVoltage' incorporates:
   *  Inport: '<Root>/motor4'
   *  Lookup_n-D: '<S160>/BaseRPM_48V'
   */
  CJ_Gazebo_Plant_B.ApplyVoltage_n = look1_binlcapw(CJ_Gazebo_Plant_U.pwm4,
    CJ_Gazebo_Plant_ConstP.pooled41, CJ_Gazebo_Plant_ConstP.pooled40, 15U) *
    rtb_Switch;
}

/* Model update function */
void CJ_Gazebo_Plant_update(void)
{
  real_T tmp;

  /* Update for Integrator: '<S27>/Integrator4' */
  CJ_Gazebo_Plant_DW.Integrator4_DWORK1 = false;

  /* Update for Integrator: '<S5>/Integrator_RateB' */
  CJ_Gazebo_Plant_DW.Integrator_RateB_DWORK1 = false;

  /* Update for Integrator: '<S5>/Integrator_PosE' */
  CJ_Gazebo_Plant_DW.Integrator_PosE_DWORK1 = false;

  /* Update for Integrator: '<S5>/Integrator_VelB' */
  CJ_Gazebo_Plant_DW.Integrator_VelB_DWORK1 = false;

  /* Update for TransportDelay: '<S141>/delayed_target ' incorporates:
   *  TransportDelay: '<S141>/delayed_throttle'
   *  TransportDelay: '<S141>/startup_delay_target '
   *  TransportDelay: '<S141>/startup_delay_throttle'
   *  TransportDelay: '<S147>/delayed_target '
   *  TransportDelay: '<S147>/delayed_throttle'
   *  TransportDelay: '<S147>/startup_delay_target '
   *  TransportDelay: '<S147>/startup_delay_throttle'
   *  TransportDelay: '<S153>/delayed_target '
   *  TransportDelay: '<S153>/delayed_throttle'
   *  TransportDelay: '<S153>/startup_delay_target '
   *  TransportDelay: '<S153>/startup_delay_throttle'
   *  TransportDelay: '<S159>/delayed_target '
   *  TransportDelay: '<S159>/delayed_throttle'
   *  TransportDelay: '<S159>/startup_delay_target '
   *  TransportDelay: '<S159>/startup_delay_throttle'
   */
  if (CJ_Gazebo_Plant_DW.delayed_target_IWORK[1] <
      CJ_Gazebo_Plant_DW.delayed_target_IWORK[3] - 1) {
    CJ_Gazebo_Plant_DW.delayed_target_IWORK[1]++;
  } else {
    CJ_Gazebo_Plant_DW.delayed_target_IWORK[1] = 0;
  }

  if (CJ_Gazebo_Plant_DW.delayed_target_IWORK[0] ==
      CJ_Gazebo_Plant_DW.delayed_target_IWORK[1]) {
    if (CJ_Gazebo_Plant_DW.delayed_target_IWORK[0] <
        CJ_Gazebo_Plant_DW.delayed_target_IWORK[3] - 1) {
      CJ_Gazebo_Plant_DW.delayed_target_IWORK[0]++;
    } else {
      CJ_Gazebo_Plant_DW.delayed_target_IWORK[0] = 0;
    }
  }

  ((real_T *)CJ_Gazebo_Plant_DW.delayed_target_PWORK[0])
    [CJ_Gazebo_Plant_DW.delayed_target_IWORK[1]] =
    CJ_Gazebo_Plant_B.ApplyVoltage;
  tmp = CJ_Gazebo_Plant_M->Timing.t[0];
  ((real_T *)CJ_Gazebo_Plant_DW.delayed_target_PWORK[0])
    [CJ_Gazebo_Plant_DW.delayed_target_IWORK[1] +
    CJ_Gazebo_Plant_DW.delayed_target_IWORK[3]] = tmp;

  /* End of Update for TransportDelay: '<S141>/delayed_target ' */

  /* Update for TransportDelay: '<S141>/startup_delay_target ' */
  if (CJ_Gazebo_Plant_DW.startup_delay_target_IWORK[1] <
      CJ_Gazebo_Plant_DW.startup_delay_target_IWORK[3] - 1) {
    CJ_Gazebo_Plant_DW.startup_delay_target_IWORK[1]++;
  } else {
    CJ_Gazebo_Plant_DW.startup_delay_target_IWORK[1] = 0;
  }

  if (CJ_Gazebo_Plant_DW.startup_delay_target_IWORK[0] ==
      CJ_Gazebo_Plant_DW.startup_delay_target_IWORK[1]) {
    if (CJ_Gazebo_Plant_DW.startup_delay_target_IWORK[0] <
        CJ_Gazebo_Plant_DW.startup_delay_target_IWORK[3] - 1) {
      CJ_Gazebo_Plant_DW.startup_delay_target_IWORK[0]++;
    } else {
      CJ_Gazebo_Plant_DW.startup_delay_target_IWORK[0] = 0;
    }
  }

  ((real_T *)CJ_Gazebo_Plant_DW.startup_delay_target_PWORK[0])
    [CJ_Gazebo_Plant_DW.startup_delay_target_IWORK[1]] =
    CJ_Gazebo_Plant_B.ApplyVoltage;
  ((real_T *)CJ_Gazebo_Plant_DW.startup_delay_target_PWORK[0])
    [CJ_Gazebo_Plant_DW.startup_delay_target_IWORK[1] +
    CJ_Gazebo_Plant_DW.startup_delay_target_IWORK[3]] = tmp;

  /* Update for TransportDelay: '<S141>/delayed_throttle' incorporates:
   *  Inport: '<Root>/motor1'
   */
  if (CJ_Gazebo_Plant_DW.delayed_throttle_IWORK[1] <
      CJ_Gazebo_Plant_DW.delayed_throttle_IWORK[3] - 1) {
    CJ_Gazebo_Plant_DW.delayed_throttle_IWORK[1]++;
  } else {
    CJ_Gazebo_Plant_DW.delayed_throttle_IWORK[1] = 0;
  }

  if (CJ_Gazebo_Plant_DW.delayed_throttle_IWORK[0] ==
      CJ_Gazebo_Plant_DW.delayed_throttle_IWORK[1]) {
    if (CJ_Gazebo_Plant_DW.delayed_throttle_IWORK[0] <
        CJ_Gazebo_Plant_DW.delayed_throttle_IWORK[3] - 1) {
      CJ_Gazebo_Plant_DW.delayed_throttle_IWORK[0]++;
    } else {
      CJ_Gazebo_Plant_DW.delayed_throttle_IWORK[0] = 0;
    }
  }

  ((real_T *)CJ_Gazebo_Plant_DW.delayed_throttle_PWORK[0])
    [CJ_Gazebo_Plant_DW.delayed_throttle_IWORK[1]] = CJ_Gazebo_Plant_U.pwm1;
  ((real_T *)CJ_Gazebo_Plant_DW.delayed_throttle_PWORK[0])
    [CJ_Gazebo_Plant_DW.delayed_throttle_IWORK[1] +
    CJ_Gazebo_Plant_DW.delayed_throttle_IWORK[3]] = tmp;

  /* Update for TransportDelay: '<S141>/startup_delay_throttle' incorporates:
   *  Inport: '<Root>/motor1'
   */
  if (CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK[1] <
      CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK[3] - 1) {
    CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK[1]++;
  } else {
    CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK[1] = 0;
  }

  if (CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK[0] ==
      CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK[1]) {
    if (CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK[0] <
        CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK[3] - 1) {
      CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK[0]++;
    } else {
      CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK[0] = 0;
    }
  }

  ((real_T *)CJ_Gazebo_Plant_DW.startup_delay_throttle_PWORK[0])
    [CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK[1]] =
    CJ_Gazebo_Plant_U.pwm1;
  ((real_T *)CJ_Gazebo_Plant_DW.startup_delay_throttle_PWORK[0])
    [CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK[1] +
    CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK[3]] = tmp;

  /* Update for TransportDelay: '<S147>/delayed_target ' */
  if (CJ_Gazebo_Plant_DW.delayed_target_IWORK_c[1] <
      CJ_Gazebo_Plant_DW.delayed_target_IWORK_c[3] - 1) {
    CJ_Gazebo_Plant_DW.delayed_target_IWORK_c[1]++;
  } else {
    CJ_Gazebo_Plant_DW.delayed_target_IWORK_c[1] = 0;
  }

  if (CJ_Gazebo_Plant_DW.delayed_target_IWORK_c[0] ==
      CJ_Gazebo_Plant_DW.delayed_target_IWORK_c[1]) {
    if (CJ_Gazebo_Plant_DW.delayed_target_IWORK_c[0] <
        CJ_Gazebo_Plant_DW.delayed_target_IWORK_c[3] - 1) {
      CJ_Gazebo_Plant_DW.delayed_target_IWORK_c[0]++;
    } else {
      CJ_Gazebo_Plant_DW.delayed_target_IWORK_c[0] = 0;
    }
  }

  ((real_T *)CJ_Gazebo_Plant_DW.delayed_target_PWORK_k[0])
    [CJ_Gazebo_Plant_DW.delayed_target_IWORK_c[1]] =
    CJ_Gazebo_Plant_B.ApplyVoltage_l;
  ((real_T *)CJ_Gazebo_Plant_DW.delayed_target_PWORK_k[0])
    [CJ_Gazebo_Plant_DW.delayed_target_IWORK_c[1] +
    CJ_Gazebo_Plant_DW.delayed_target_IWORK_c[3]] = tmp;

  /* Update for TransportDelay: '<S147>/startup_delay_target ' */
  if (CJ_Gazebo_Plant_DW.startup_delay_target_IWORK_m[1] <
      CJ_Gazebo_Plant_DW.startup_delay_target_IWORK_m[3] - 1) {
    CJ_Gazebo_Plant_DW.startup_delay_target_IWORK_m[1]++;
  } else {
    CJ_Gazebo_Plant_DW.startup_delay_target_IWORK_m[1] = 0;
  }

  if (CJ_Gazebo_Plant_DW.startup_delay_target_IWORK_m[0] ==
      CJ_Gazebo_Plant_DW.startup_delay_target_IWORK_m[1]) {
    if (CJ_Gazebo_Plant_DW.startup_delay_target_IWORK_m[0] <
        CJ_Gazebo_Plant_DW.startup_delay_target_IWORK_m[3] - 1) {
      CJ_Gazebo_Plant_DW.startup_delay_target_IWORK_m[0]++;
    } else {
      CJ_Gazebo_Plant_DW.startup_delay_target_IWORK_m[0] = 0;
    }
  }

  ((real_T *)CJ_Gazebo_Plant_DW.startup_delay_target_PWORK_m[0])
    [CJ_Gazebo_Plant_DW.startup_delay_target_IWORK_m[1]] =
    CJ_Gazebo_Plant_B.ApplyVoltage_l;
  ((real_T *)CJ_Gazebo_Plant_DW.startup_delay_target_PWORK_m[0])
    [CJ_Gazebo_Plant_DW.startup_delay_target_IWORK_m[1] +
    CJ_Gazebo_Plant_DW.startup_delay_target_IWORK_m[3]] = tmp;

  /* Update for TransportDelay: '<S147>/delayed_throttle' incorporates:
   *  Inport: '<Root>/motor2'
   */
  if (CJ_Gazebo_Plant_DW.delayed_throttle_IWORK_e[1] <
      CJ_Gazebo_Plant_DW.delayed_throttle_IWORK_e[3] - 1) {
    CJ_Gazebo_Plant_DW.delayed_throttle_IWORK_e[1]++;
  } else {
    CJ_Gazebo_Plant_DW.delayed_throttle_IWORK_e[1] = 0;
  }

  if (CJ_Gazebo_Plant_DW.delayed_throttle_IWORK_e[0] ==
      CJ_Gazebo_Plant_DW.delayed_throttle_IWORK_e[1]) {
    if (CJ_Gazebo_Plant_DW.delayed_throttle_IWORK_e[0] <
        CJ_Gazebo_Plant_DW.delayed_throttle_IWORK_e[3] - 1) {
      CJ_Gazebo_Plant_DW.delayed_throttle_IWORK_e[0]++;
    } else {
      CJ_Gazebo_Plant_DW.delayed_throttle_IWORK_e[0] = 0;
    }
  }

  ((real_T *)CJ_Gazebo_Plant_DW.delayed_throttle_PWORK_l[0])
    [CJ_Gazebo_Plant_DW.delayed_throttle_IWORK_e[1]] = CJ_Gazebo_Plant_U.pwm2;
  ((real_T *)CJ_Gazebo_Plant_DW.delayed_throttle_PWORK_l[0])
    [CJ_Gazebo_Plant_DW.delayed_throttle_IWORK_e[1] +
    CJ_Gazebo_Plant_DW.delayed_throttle_IWORK_e[3]] = tmp;

  /* Update for TransportDelay: '<S147>/startup_delay_throttle' incorporates:
   *  Inport: '<Root>/motor2'
   */
  if (CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK_b[1] <
      CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK_b[3] - 1) {
    CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK_b[1]++;
  } else {
    CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK_b[1] = 0;
  }

  if (CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK_b[0] ==
      CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK_b[1]) {
    if (CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK_b[0] <
        CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK_b[3] - 1) {
      CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK_b[0]++;
    } else {
      CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK_b[0] = 0;
    }
  }

  ((real_T *)CJ_Gazebo_Plant_DW.startup_delay_throttle_PWORK_f[0])
    [CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK_b[1]] =
    CJ_Gazebo_Plant_U.pwm2;
  ((real_T *)CJ_Gazebo_Plant_DW.startup_delay_throttle_PWORK_f[0])
    [CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK_b[1] +
    CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK_b[3]] = tmp;

  /* Update for TransportDelay: '<S153>/delayed_target ' */
  if (CJ_Gazebo_Plant_DW.delayed_target_IWORK_p[1] <
      CJ_Gazebo_Plant_DW.delayed_target_IWORK_p[3] - 1) {
    CJ_Gazebo_Plant_DW.delayed_target_IWORK_p[1]++;
  } else {
    CJ_Gazebo_Plant_DW.delayed_target_IWORK_p[1] = 0;
  }

  if (CJ_Gazebo_Plant_DW.delayed_target_IWORK_p[0] ==
      CJ_Gazebo_Plant_DW.delayed_target_IWORK_p[1]) {
    if (CJ_Gazebo_Plant_DW.delayed_target_IWORK_p[0] <
        CJ_Gazebo_Plant_DW.delayed_target_IWORK_p[3] - 1) {
      CJ_Gazebo_Plant_DW.delayed_target_IWORK_p[0]++;
    } else {
      CJ_Gazebo_Plant_DW.delayed_target_IWORK_p[0] = 0;
    }
  }

  ((real_T *)CJ_Gazebo_Plant_DW.delayed_target_PWORK_n[0])
    [CJ_Gazebo_Plant_DW.delayed_target_IWORK_p[1]] =
    CJ_Gazebo_Plant_B.ApplyVoltage_o;
  ((real_T *)CJ_Gazebo_Plant_DW.delayed_target_PWORK_n[0])
    [CJ_Gazebo_Plant_DW.delayed_target_IWORK_p[1] +
    CJ_Gazebo_Plant_DW.delayed_target_IWORK_p[3]] = tmp;

  /* Update for TransportDelay: '<S153>/startup_delay_target ' */
  if (CJ_Gazebo_Plant_DW.startup_delay_target_IWORK_i[1] <
      CJ_Gazebo_Plant_DW.startup_delay_target_IWORK_i[3] - 1) {
    CJ_Gazebo_Plant_DW.startup_delay_target_IWORK_i[1]++;
  } else {
    CJ_Gazebo_Plant_DW.startup_delay_target_IWORK_i[1] = 0;
  }

  if (CJ_Gazebo_Plant_DW.startup_delay_target_IWORK_i[0] ==
      CJ_Gazebo_Plant_DW.startup_delay_target_IWORK_i[1]) {
    if (CJ_Gazebo_Plant_DW.startup_delay_target_IWORK_i[0] <
        CJ_Gazebo_Plant_DW.startup_delay_target_IWORK_i[3] - 1) {
      CJ_Gazebo_Plant_DW.startup_delay_target_IWORK_i[0]++;
    } else {
      CJ_Gazebo_Plant_DW.startup_delay_target_IWORK_i[0] = 0;
    }
  }

  ((real_T *)CJ_Gazebo_Plant_DW.startup_delay_target_PWORK_l[0])
    [CJ_Gazebo_Plant_DW.startup_delay_target_IWORK_i[1]] =
    CJ_Gazebo_Plant_B.ApplyVoltage_o;
  ((real_T *)CJ_Gazebo_Plant_DW.startup_delay_target_PWORK_l[0])
    [CJ_Gazebo_Plant_DW.startup_delay_target_IWORK_i[1] +
    CJ_Gazebo_Plant_DW.startup_delay_target_IWORK_i[3]] = tmp;

  /* Update for TransportDelay: '<S153>/delayed_throttle' incorporates:
   *  Inport: '<Root>/motor3'
   */
  if (CJ_Gazebo_Plant_DW.delayed_throttle_IWORK_j[1] <
      CJ_Gazebo_Plant_DW.delayed_throttle_IWORK_j[3] - 1) {
    CJ_Gazebo_Plant_DW.delayed_throttle_IWORK_j[1]++;
  } else {
    CJ_Gazebo_Plant_DW.delayed_throttle_IWORK_j[1] = 0;
  }

  if (CJ_Gazebo_Plant_DW.delayed_throttle_IWORK_j[0] ==
      CJ_Gazebo_Plant_DW.delayed_throttle_IWORK_j[1]) {
    if (CJ_Gazebo_Plant_DW.delayed_throttle_IWORK_j[0] <
        CJ_Gazebo_Plant_DW.delayed_throttle_IWORK_j[3] - 1) {
      CJ_Gazebo_Plant_DW.delayed_throttle_IWORK_j[0]++;
    } else {
      CJ_Gazebo_Plant_DW.delayed_throttle_IWORK_j[0] = 0;
    }
  }

  ((real_T *)CJ_Gazebo_Plant_DW.delayed_throttle_PWORK_n[0])
    [CJ_Gazebo_Plant_DW.delayed_throttle_IWORK_j[1]] = CJ_Gazebo_Plant_U.pwm3;
  ((real_T *)CJ_Gazebo_Plant_DW.delayed_throttle_PWORK_n[0])
    [CJ_Gazebo_Plant_DW.delayed_throttle_IWORK_j[1] +
    CJ_Gazebo_Plant_DW.delayed_throttle_IWORK_j[3]] = tmp;

  /* Update for TransportDelay: '<S153>/startup_delay_throttle' incorporates:
   *  Inport: '<Root>/motor3'
   */
  if (CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK_c[1] <
      CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK_c[3] - 1) {
    CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK_c[1]++;
  } else {
    CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK_c[1] = 0;
  }

  if (CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK_c[0] ==
      CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK_c[1]) {
    if (CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK_c[0] <
        CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK_c[3] - 1) {
      CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK_c[0]++;
    } else {
      CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK_c[0] = 0;
    }
  }

  ((real_T *)CJ_Gazebo_Plant_DW.startup_delay_throttle_PWORK_h[0])
    [CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK_c[1]] =
    CJ_Gazebo_Plant_U.pwm3;
  ((real_T *)CJ_Gazebo_Plant_DW.startup_delay_throttle_PWORK_h[0])
    [CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK_c[1] +
    CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK_c[3]] = tmp;

  /* Update for TransportDelay: '<S159>/delayed_target ' */
  if (CJ_Gazebo_Plant_DW.delayed_target_IWORK_e[1] <
      CJ_Gazebo_Plant_DW.delayed_target_IWORK_e[3] - 1) {
    CJ_Gazebo_Plant_DW.delayed_target_IWORK_e[1]++;
  } else {
    CJ_Gazebo_Plant_DW.delayed_target_IWORK_e[1] = 0;
  }

  if (CJ_Gazebo_Plant_DW.delayed_target_IWORK_e[0] ==
      CJ_Gazebo_Plant_DW.delayed_target_IWORK_e[1]) {
    if (CJ_Gazebo_Plant_DW.delayed_target_IWORK_e[0] <
        CJ_Gazebo_Plant_DW.delayed_target_IWORK_e[3] - 1) {
      CJ_Gazebo_Plant_DW.delayed_target_IWORK_e[0]++;
    } else {
      CJ_Gazebo_Plant_DW.delayed_target_IWORK_e[0] = 0;
    }
  }

  ((real_T *)CJ_Gazebo_Plant_DW.delayed_target_PWORK_e[0])
    [CJ_Gazebo_Plant_DW.delayed_target_IWORK_e[1]] =
    CJ_Gazebo_Plant_B.ApplyVoltage_n;
  ((real_T *)CJ_Gazebo_Plant_DW.delayed_target_PWORK_e[0])
    [CJ_Gazebo_Plant_DW.delayed_target_IWORK_e[1] +
    CJ_Gazebo_Plant_DW.delayed_target_IWORK_e[3]] = tmp;

  /* Update for TransportDelay: '<S159>/startup_delay_target ' */
  if (CJ_Gazebo_Plant_DW.startup_delay_target_IWORK_f[1] <
      CJ_Gazebo_Plant_DW.startup_delay_target_IWORK_f[3] - 1) {
    CJ_Gazebo_Plant_DW.startup_delay_target_IWORK_f[1]++;
  } else {
    CJ_Gazebo_Plant_DW.startup_delay_target_IWORK_f[1] = 0;
  }

  if (CJ_Gazebo_Plant_DW.startup_delay_target_IWORK_f[0] ==
      CJ_Gazebo_Plant_DW.startup_delay_target_IWORK_f[1]) {
    if (CJ_Gazebo_Plant_DW.startup_delay_target_IWORK_f[0] <
        CJ_Gazebo_Plant_DW.startup_delay_target_IWORK_f[3] - 1) {
      CJ_Gazebo_Plant_DW.startup_delay_target_IWORK_f[0]++;
    } else {
      CJ_Gazebo_Plant_DW.startup_delay_target_IWORK_f[0] = 0;
    }
  }

  ((real_T *)CJ_Gazebo_Plant_DW.startup_delay_target_PWORK_c[0])
    [CJ_Gazebo_Plant_DW.startup_delay_target_IWORK_f[1]] =
    CJ_Gazebo_Plant_B.ApplyVoltage_n;
  ((real_T *)CJ_Gazebo_Plant_DW.startup_delay_target_PWORK_c[0])
    [CJ_Gazebo_Plant_DW.startup_delay_target_IWORK_f[1] +
    CJ_Gazebo_Plant_DW.startup_delay_target_IWORK_f[3]] = tmp;

  /* Update for TransportDelay: '<S159>/delayed_throttle' incorporates:
   *  Inport: '<Root>/motor4'
   */
  if (CJ_Gazebo_Plant_DW.delayed_throttle_IWORK_m[1] <
      CJ_Gazebo_Plant_DW.delayed_throttle_IWORK_m[3] - 1) {
    CJ_Gazebo_Plant_DW.delayed_throttle_IWORK_m[1]++;
  } else {
    CJ_Gazebo_Plant_DW.delayed_throttle_IWORK_m[1] = 0;
  }

  if (CJ_Gazebo_Plant_DW.delayed_throttle_IWORK_m[0] ==
      CJ_Gazebo_Plant_DW.delayed_throttle_IWORK_m[1]) {
    if (CJ_Gazebo_Plant_DW.delayed_throttle_IWORK_m[0] <
        CJ_Gazebo_Plant_DW.delayed_throttle_IWORK_m[3] - 1) {
      CJ_Gazebo_Plant_DW.delayed_throttle_IWORK_m[0]++;
    } else {
      CJ_Gazebo_Plant_DW.delayed_throttle_IWORK_m[0] = 0;
    }
  }

  ((real_T *)CJ_Gazebo_Plant_DW.delayed_throttle_PWORK_p[0])
    [CJ_Gazebo_Plant_DW.delayed_throttle_IWORK_m[1]] = CJ_Gazebo_Plant_U.pwm4;
  ((real_T *)CJ_Gazebo_Plant_DW.delayed_throttle_PWORK_p[0])
    [CJ_Gazebo_Plant_DW.delayed_throttle_IWORK_m[1] +
    CJ_Gazebo_Plant_DW.delayed_throttle_IWORK_m[3]] = tmp;

  /* Update for TransportDelay: '<S159>/startup_delay_throttle' incorporates:
   *  Inport: '<Root>/motor4'
   */
  if (CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK_j[1] <
      CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK_j[3] - 1) {
    CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK_j[1]++;
  } else {
    CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK_j[1] = 0;
  }

  if (CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK_j[0] ==
      CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK_j[1]) {
    if (CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK_j[0] <
        CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK_j[3] - 1) {
      CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK_j[0]++;
    } else {
      CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK_j[0] = 0;
    }
  }

  ((real_T *)CJ_Gazebo_Plant_DW.startup_delay_throttle_PWORK_fd[0])
    [CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK_j[1]] =
    CJ_Gazebo_Plant_U.pwm4;
  ((real_T *)CJ_Gazebo_Plant_DW.startup_delay_throttle_PWORK_fd[0])
    [CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK_j[1] +
    CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK_j[3]] = tmp;
  if (rtmIsMajorTimeStep(CJ_Gazebo_Plant_M)) {
    rt_ertODEUpdateContinuousStates(&CJ_Gazebo_Plant_M->solverInfo);
  }

  /* Update absolute time for base rate */
  /* The "clockTick0" counts the number of times the code of this task has
   * been executed. The absolute time is the multiplication of "clockTick0"
   * and "Timing.stepSize0". Size of "clockTick0" ensures timer will not
   * overflow during the application lifespan selected.
   */
  ++CJ_Gazebo_Plant_M->Timing.clockTick0;
  CJ_Gazebo_Plant_M->Timing.t[0] = rtsiGetSolverStopTime
    (&CJ_Gazebo_Plant_M->solverInfo);

  {
    /* Update absolute timer for sample time: [0.001s, 0.0s] */
    /* The "clockTick1" counts the number of times the code of this task has
     * been executed. The resolution of this integer timer is 0.001, which is the step size
     * of the task. Size of "clockTick1" ensures timer will not overflow during the
     * application lifespan selected.
     */
    CJ_Gazebo_Plant_M->Timing.clockTick1++;
  }

  rate_scheduler();
}

/* Derivatives for root system: '<Root>' */
void CJ_Gazebo_Plant_derivatives(void)
{
  XDot_CJ_Gazebo_Plant_T *_rtXdot;
  _rtXdot = ((XDot_CJ_Gazebo_Plant_T *) CJ_Gazebo_Plant_M->derivs);

  /* Derivatives for Integrator: '<S27>/Integrator4' */
  _rtXdot->Integrator4_CSTATE[0] = CJ_Gazebo_Plant_B.dq[0];
  _rtXdot->Integrator4_CSTATE[1] = CJ_Gazebo_Plant_B.dq[1];
  _rtXdot->Integrator4_CSTATE[2] = CJ_Gazebo_Plant_B.dq[2];
  _rtXdot->Integrator4_CSTATE[3] = CJ_Gazebo_Plant_B.dq[3];

  /* Derivatives for Integrator: '<S5>/Integrator_RateB' */
  _rtXdot->Integrator_RateB_CSTATE[0] = CJ_Gazebo_Plant_B.Product1_f[0];

  /* Derivatives for Integrator: '<S5>/Integrator_PosE' */
  _rtXdot->Integrator_PosE_CSTATE[0] = CJ_Gazebo_Plant_B.MatrixMultiply2[0];

  /* Derivatives for Integrator: '<S5>/Integrator_VelB' */
  _rtXdot->Integrator_VelB_CSTATE[0] = CJ_Gazebo_Plant_B.Add[0];

  /* Derivatives for Integrator: '<S5>/Integrator_RateB' */
  _rtXdot->Integrator_RateB_CSTATE[1] = CJ_Gazebo_Plant_B.Product1_f[1];

  /* Derivatives for Integrator: '<S5>/Integrator_PosE' */
  _rtXdot->Integrator_PosE_CSTATE[1] = CJ_Gazebo_Plant_B.MatrixMultiply2[1];

  /* Derivatives for Integrator: '<S5>/Integrator_VelB' */
  _rtXdot->Integrator_VelB_CSTATE[1] = CJ_Gazebo_Plant_B.Add[1];

  /* Derivatives for Integrator: '<S5>/Integrator_RateB' */
  _rtXdot->Integrator_RateB_CSTATE[2] = CJ_Gazebo_Plant_B.Product1_f[2];

  /* Derivatives for Integrator: '<S5>/Integrator_PosE' */
  _rtXdot->Integrator_PosE_CSTATE[2] = CJ_Gazebo_Plant_B.MatrixMultiply2[2];

  /* Derivatives for Integrator: '<S5>/Integrator_VelB' */
  _rtXdot->Integrator_VelB_CSTATE[2] = CJ_Gazebo_Plant_B.Add[2];

  /* Derivatives for Integrator: '<S144>/Integrator' */
  _rtXdot->Integrator_CSTATE = CJ_Gazebo_Plant_B.Divide;

  /* Derivatives for Integrator: '<S150>/Integrator' */
  _rtXdot->Integrator_CSTATE_p = CJ_Gazebo_Plant_B.Divide_a;

  /* Derivatives for Integrator: '<S156>/Integrator' */
  _rtXdot->Integrator_CSTATE_m = CJ_Gazebo_Plant_B.Divide_f;

  /* Derivatives for Integrator: '<S162>/Integrator' */
  _rtXdot->Integrator_CSTATE_k = CJ_Gazebo_Plant_B.Divide_e;

  /* Derivatives for Integrator: '<S143>/Integrator' */
  _rtXdot->Integrator_CSTATE_f = CJ_Gazebo_Plant_B.Saturation;

  /* Derivatives for Integrator: '<S149>/Integrator' */
  _rtXdot->Integrator_CSTATE_n = CJ_Gazebo_Plant_B.Saturation_h;

  /* Derivatives for Integrator: '<S155>/Integrator' */
  _rtXdot->Integrator_CSTATE_mw = CJ_Gazebo_Plant_B.Saturation_j;

  /* Derivatives for Integrator: '<S161>/Integrator' */
  _rtXdot->Integrator_CSTATE_e = CJ_Gazebo_Plant_B.Saturation_m;
}

/* Model initialize function */
void CJ_Gazebo_Plant_initialize(void)
{
  /* Registration code */
  {
    /* Setup solver object */
    rtsiSetSimTimeStepPtr(&CJ_Gazebo_Plant_M->solverInfo,
                          &CJ_Gazebo_Plant_M->Timing.simTimeStep);
    rtsiSetTPtr(&CJ_Gazebo_Plant_M->solverInfo, &rtmGetTPtr(CJ_Gazebo_Plant_M));
    rtsiSetStepSizePtr(&CJ_Gazebo_Plant_M->solverInfo,
                       &CJ_Gazebo_Plant_M->Timing.stepSize0);
    rtsiSetdXPtr(&CJ_Gazebo_Plant_M->solverInfo, &CJ_Gazebo_Plant_M->derivs);
    rtsiSetContStatesPtr(&CJ_Gazebo_Plant_M->solverInfo, (real_T **)
                         &CJ_Gazebo_Plant_M->contStates);
    rtsiSetNumContStatesPtr(&CJ_Gazebo_Plant_M->solverInfo,
      &CJ_Gazebo_Plant_M->Sizes.numContStates);
    rtsiSetNumPeriodicContStatesPtr(&CJ_Gazebo_Plant_M->solverInfo,
      &CJ_Gazebo_Plant_M->Sizes.numPeriodicContStates);
    rtsiSetPeriodicContStateIndicesPtr(&CJ_Gazebo_Plant_M->solverInfo,
      &CJ_Gazebo_Plant_M->periodicContStateIndices);
    rtsiSetPeriodicContStateRangesPtr(&CJ_Gazebo_Plant_M->solverInfo,
      &CJ_Gazebo_Plant_M->periodicContStateRanges);
    rtsiSetContStateDisabledPtr(&CJ_Gazebo_Plant_M->solverInfo, (boolean_T**)
      &CJ_Gazebo_Plant_M->contStateDisabled);
    rtsiSetErrorStatusPtr(&CJ_Gazebo_Plant_M->solverInfo, (&rtmGetErrorStatus
      (CJ_Gazebo_Plant_M)));
    rtsiSetRTModelPtr(&CJ_Gazebo_Plant_M->solverInfo, CJ_Gazebo_Plant_M);
  }

  rtsiSetSimTimeStep(&CJ_Gazebo_Plant_M->solverInfo, MAJOR_TIME_STEP);
  rtsiSetIsMinorTimeStepWithModeChange(&CJ_Gazebo_Plant_M->solverInfo, false);
  rtsiSetIsContModeFrozen(&CJ_Gazebo_Plant_M->solverInfo, false);
  CJ_Gazebo_Plant_M->intgData.y = CJ_Gazebo_Plant_M->odeY;
  CJ_Gazebo_Plant_M->intgData.f[0] = CJ_Gazebo_Plant_M->odeF[0];
  CJ_Gazebo_Plant_M->intgData.f[1] = CJ_Gazebo_Plant_M->odeF[1];
  CJ_Gazebo_Plant_M->intgData.f[2] = CJ_Gazebo_Plant_M->odeF[2];
  CJ_Gazebo_Plant_M->intgData.f[3] = CJ_Gazebo_Plant_M->odeF[3];
  CJ_Gazebo_Plant_M->contStates = ((X_CJ_Gazebo_Plant_T *) &CJ_Gazebo_Plant_X);
  CJ_Gazebo_Plant_M->contStateDisabled = ((XDis_CJ_Gazebo_Plant_T *)
    &CJ_Gazebo_Plant_XDis);
  CJ_Gazebo_Plant_M->Timing.tStart = (0.0);
  rtsiSetSolverData(&CJ_Gazebo_Plant_M->solverInfo, (void *)
                    &CJ_Gazebo_Plant_M->intgData);
  rtsiSetSolverName(&CJ_Gazebo_Plant_M->solverInfo,"ode4");
  rtmSetTPtr(CJ_Gazebo_Plant_M, &CJ_Gazebo_Plant_M->Timing.tArray[0]);
  CJ_Gazebo_Plant_M->Timing.stepSize0 = 0.001;
  rtmSetFirstInitCond(CJ_Gazebo_Plant_M, 1);

  {
    real_T tmp;

    /* Start for If: '<S32>/If' */
    CJ_Gazebo_Plant_DW.If_ActiveSubsystem = -1;

    /* Start for If: '<S31>/If' */
    CJ_Gazebo_Plant_DW.If_ActiveSubsystem_j = -1;

    /* Start for If: '<S40>/If1' */
    CJ_Gazebo_Plant_DW.If1_ActiveSubsystem = -1;

    /* Start for If: '<S81>/If1' */
    CJ_Gazebo_Plant_DW.If1_ActiveSubsystem_p = -1;

    /* Start for TransportDelay: '<S141>/delayed_target ' incorporates:
     *  TransportDelay: '<S141>/delayed_throttle'
     *  TransportDelay: '<S141>/startup_delay_target '
     *  TransportDelay: '<S141>/startup_delay_throttle'
     *  TransportDelay: '<S147>/delayed_target '
     *  TransportDelay: '<S147>/delayed_throttle'
     *  TransportDelay: '<S147>/startup_delay_target '
     *  TransportDelay: '<S147>/startup_delay_throttle'
     *  TransportDelay: '<S153>/delayed_target '
     *  TransportDelay: '<S153>/delayed_throttle'
     *  TransportDelay: '<S153>/startup_delay_target '
     *  TransportDelay: '<S153>/startup_delay_throttle'
     *  TransportDelay: '<S159>/delayed_target '
     *  TransportDelay: '<S159>/delayed_throttle'
     *  TransportDelay: '<S159>/startup_delay_target '
     *  TransportDelay: '<S159>/startup_delay_throttle'
     */
    CJ_Gazebo_Plant_DW.delayed_target_RWORK[0] = 0.0;
    CJ_Gazebo_Plant_DW.delayed_target_IWORK[0] = 0;
    CJ_Gazebo_Plant_DW.delayed_target_IWORK[1] = 0;
    CJ_Gazebo_Plant_DW.delayed_target_IWORK[2] = 0;
    CJ_Gazebo_Plant_DW.delayed_target_IWORK[3] = 3072;
    CJ_Gazebo_Plant_DW.delayed_target_PWORK[0] =
      &CJ_Gazebo_Plant_DW.delayed_target_RWORK[1];
    ((real_T *)CJ_Gazebo_Plant_DW.delayed_target_PWORK[0])[0] = 0.0;
    tmp = CJ_Gazebo_Plant_M->Timing.t[0];
    ((real_T *)CJ_Gazebo_Plant_DW.delayed_target_PWORK[0])[3072] = tmp;

    /* Start for TransportDelay: '<S141>/startup_delay_target ' */
    CJ_Gazebo_Plant_DW.startup_delay_target_RWORK[0] = 0.0;
    CJ_Gazebo_Plant_DW.startup_delay_target_IWORK[0] = 0;
    CJ_Gazebo_Plant_DW.startup_delay_target_IWORK[1] = 0;
    CJ_Gazebo_Plant_DW.startup_delay_target_IWORK[2] = 0;
    CJ_Gazebo_Plant_DW.startup_delay_target_IWORK[3] = 3072;
    CJ_Gazebo_Plant_DW.startup_delay_target_PWORK[0] =
      &CJ_Gazebo_Plant_DW.startup_delay_target_RWORK[1];
    ((real_T *)CJ_Gazebo_Plant_DW.startup_delay_target_PWORK[0])[0] = 0.0;
    ((real_T *)CJ_Gazebo_Plant_DW.startup_delay_target_PWORK[0])[3072] = tmp;

    /* Start for TransportDelay: '<S141>/delayed_throttle' */
    CJ_Gazebo_Plant_DW.delayed_throttle_RWORK[0] = 0.0;
    CJ_Gazebo_Plant_DW.delayed_throttle_IWORK[0] = 0;
    CJ_Gazebo_Plant_DW.delayed_throttle_IWORK[1] = 0;
    CJ_Gazebo_Plant_DW.delayed_throttle_IWORK[2] = 0;
    CJ_Gazebo_Plant_DW.delayed_throttle_IWORK[3] = 3072;
    CJ_Gazebo_Plant_DW.delayed_throttle_PWORK[0] =
      &CJ_Gazebo_Plant_DW.delayed_throttle_RWORK[1];
    ((real_T *)CJ_Gazebo_Plant_DW.delayed_throttle_PWORK[0])[0] = 0.0;
    ((real_T *)CJ_Gazebo_Plant_DW.delayed_throttle_PWORK[0])[3072] = tmp;

    /* Start for TransportDelay: '<S141>/startup_delay_throttle' */
    CJ_Gazebo_Plant_DW.startup_delay_throttle_RWORK[0] = 0.0;
    CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK[0] = 0;
    CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK[1] = 0;
    CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK[2] = 0;
    CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK[3] = 3072;
    CJ_Gazebo_Plant_DW.startup_delay_throttle_PWORK[0] =
      &CJ_Gazebo_Plant_DW.startup_delay_throttle_RWORK[1];
    ((real_T *)CJ_Gazebo_Plant_DW.startup_delay_throttle_PWORK[0])[0] = 0.0;
    ((real_T *)CJ_Gazebo_Plant_DW.startup_delay_throttle_PWORK[0])[3072] = tmp;

    /* Start for TransportDelay: '<S147>/delayed_target ' */
    CJ_Gazebo_Plant_DW.delayed_target_RWORK_n[0] = 0.0;
    CJ_Gazebo_Plant_DW.delayed_target_IWORK_c[0] = 0;
    CJ_Gazebo_Plant_DW.delayed_target_IWORK_c[1] = 0;
    CJ_Gazebo_Plant_DW.delayed_target_IWORK_c[2] = 0;
    CJ_Gazebo_Plant_DW.delayed_target_IWORK_c[3] = 3072;
    CJ_Gazebo_Plant_DW.delayed_target_PWORK_k[0] =
      &CJ_Gazebo_Plant_DW.delayed_target_RWORK_n[1];
    ((real_T *)CJ_Gazebo_Plant_DW.delayed_target_PWORK_k[0])[0] = 0.0;
    ((real_T *)CJ_Gazebo_Plant_DW.delayed_target_PWORK_k[0])[3072] = tmp;

    /* Start for TransportDelay: '<S147>/startup_delay_target ' */
    CJ_Gazebo_Plant_DW.startup_delay_target_RWORK_c[0] = 0.0;
    CJ_Gazebo_Plant_DW.startup_delay_target_IWORK_m[0] = 0;
    CJ_Gazebo_Plant_DW.startup_delay_target_IWORK_m[1] = 0;
    CJ_Gazebo_Plant_DW.startup_delay_target_IWORK_m[2] = 0;
    CJ_Gazebo_Plant_DW.startup_delay_target_IWORK_m[3] = 3072;
    CJ_Gazebo_Plant_DW.startup_delay_target_PWORK_m[0] =
      &CJ_Gazebo_Plant_DW.startup_delay_target_RWORK_c[1];
    ((real_T *)CJ_Gazebo_Plant_DW.startup_delay_target_PWORK_m[0])[0] = 0.0;
    ((real_T *)CJ_Gazebo_Plant_DW.startup_delay_target_PWORK_m[0])[3072] = tmp;

    /* Start for TransportDelay: '<S147>/delayed_throttle' */
    CJ_Gazebo_Plant_DW.delayed_throttle_RWORK_o[0] = 0.0;
    CJ_Gazebo_Plant_DW.delayed_throttle_IWORK_e[0] = 0;
    CJ_Gazebo_Plant_DW.delayed_throttle_IWORK_e[1] = 0;
    CJ_Gazebo_Plant_DW.delayed_throttle_IWORK_e[2] = 0;
    CJ_Gazebo_Plant_DW.delayed_throttle_IWORK_e[3] = 3072;
    CJ_Gazebo_Plant_DW.delayed_throttle_PWORK_l[0] =
      &CJ_Gazebo_Plant_DW.delayed_throttle_RWORK_o[1];
    ((real_T *)CJ_Gazebo_Plant_DW.delayed_throttle_PWORK_l[0])[0] = 0.0;
    ((real_T *)CJ_Gazebo_Plant_DW.delayed_throttle_PWORK_l[0])[3072] = tmp;

    /* Start for TransportDelay: '<S147>/startup_delay_throttle' */
    CJ_Gazebo_Plant_DW.startup_delay_throttle_RWORK_a[0] = 0.0;
    CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK_b[0] = 0;
    CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK_b[1] = 0;
    CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK_b[2] = 0;
    CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK_b[3] = 3072;
    CJ_Gazebo_Plant_DW.startup_delay_throttle_PWORK_f[0] =
      &CJ_Gazebo_Plant_DW.startup_delay_throttle_RWORK_a[1];
    ((real_T *)CJ_Gazebo_Plant_DW.startup_delay_throttle_PWORK_f[0])[0] = 0.0;
    ((real_T *)CJ_Gazebo_Plant_DW.startup_delay_throttle_PWORK_f[0])[3072] = tmp;

    /* Start for TransportDelay: '<S153>/delayed_target ' */
    CJ_Gazebo_Plant_DW.delayed_target_RWORK_l[0] = 0.0;
    CJ_Gazebo_Plant_DW.delayed_target_IWORK_p[0] = 0;
    CJ_Gazebo_Plant_DW.delayed_target_IWORK_p[1] = 0;
    CJ_Gazebo_Plant_DW.delayed_target_IWORK_p[2] = 0;
    CJ_Gazebo_Plant_DW.delayed_target_IWORK_p[3] = 3072;
    CJ_Gazebo_Plant_DW.delayed_target_PWORK_n[0] =
      &CJ_Gazebo_Plant_DW.delayed_target_RWORK_l[1];
    ((real_T *)CJ_Gazebo_Plant_DW.delayed_target_PWORK_n[0])[0] = 0.0;
    ((real_T *)CJ_Gazebo_Plant_DW.delayed_target_PWORK_n[0])[3072] = tmp;

    /* Start for TransportDelay: '<S153>/startup_delay_target ' */
    CJ_Gazebo_Plant_DW.startup_delay_target_RWORK_f[0] = 0.0;
    CJ_Gazebo_Plant_DW.startup_delay_target_IWORK_i[0] = 0;
    CJ_Gazebo_Plant_DW.startup_delay_target_IWORK_i[1] = 0;
    CJ_Gazebo_Plant_DW.startup_delay_target_IWORK_i[2] = 0;
    CJ_Gazebo_Plant_DW.startup_delay_target_IWORK_i[3] = 3072;
    CJ_Gazebo_Plant_DW.startup_delay_target_PWORK_l[0] =
      &CJ_Gazebo_Plant_DW.startup_delay_target_RWORK_f[1];
    ((real_T *)CJ_Gazebo_Plant_DW.startup_delay_target_PWORK_l[0])[0] = 0.0;
    ((real_T *)CJ_Gazebo_Plant_DW.startup_delay_target_PWORK_l[0])[3072] = tmp;

    /* Start for TransportDelay: '<S153>/delayed_throttle' */
    CJ_Gazebo_Plant_DW.delayed_throttle_RWORK_h[0] = 0.0;
    CJ_Gazebo_Plant_DW.delayed_throttle_IWORK_j[0] = 0;
    CJ_Gazebo_Plant_DW.delayed_throttle_IWORK_j[1] = 0;
    CJ_Gazebo_Plant_DW.delayed_throttle_IWORK_j[2] = 0;
    CJ_Gazebo_Plant_DW.delayed_throttle_IWORK_j[3] = 3072;
    CJ_Gazebo_Plant_DW.delayed_throttle_PWORK_n[0] =
      &CJ_Gazebo_Plant_DW.delayed_throttle_RWORK_h[1];
    ((real_T *)CJ_Gazebo_Plant_DW.delayed_throttle_PWORK_n[0])[0] = 0.0;
    ((real_T *)CJ_Gazebo_Plant_DW.delayed_throttle_PWORK_n[0])[3072] = tmp;

    /* Start for TransportDelay: '<S153>/startup_delay_throttle' */
    CJ_Gazebo_Plant_DW.startup_delay_throttle_RWORK_m[0] = 0.0;
    CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK_c[0] = 0;
    CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK_c[1] = 0;
    CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK_c[2] = 0;
    CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK_c[3] = 3072;
    CJ_Gazebo_Plant_DW.startup_delay_throttle_PWORK_h[0] =
      &CJ_Gazebo_Plant_DW.startup_delay_throttle_RWORK_m[1];
    ((real_T *)CJ_Gazebo_Plant_DW.startup_delay_throttle_PWORK_h[0])[0] = 0.0;
    ((real_T *)CJ_Gazebo_Plant_DW.startup_delay_throttle_PWORK_h[0])[3072] = tmp;

    /* Start for TransportDelay: '<S159>/delayed_target ' */
    CJ_Gazebo_Plant_DW.delayed_target_RWORK_o[0] = 0.0;
    CJ_Gazebo_Plant_DW.delayed_target_IWORK_e[0] = 0;
    CJ_Gazebo_Plant_DW.delayed_target_IWORK_e[1] = 0;
    CJ_Gazebo_Plant_DW.delayed_target_IWORK_e[2] = 0;
    CJ_Gazebo_Plant_DW.delayed_target_IWORK_e[3] = 3072;
    CJ_Gazebo_Plant_DW.delayed_target_PWORK_e[0] =
      &CJ_Gazebo_Plant_DW.delayed_target_RWORK_o[1];
    ((real_T *)CJ_Gazebo_Plant_DW.delayed_target_PWORK_e[0])[0] = 0.0;
    ((real_T *)CJ_Gazebo_Plant_DW.delayed_target_PWORK_e[0])[3072] = tmp;

    /* Start for TransportDelay: '<S159>/startup_delay_target ' */
    CJ_Gazebo_Plant_DW.startup_delay_target_RWORK_i[0] = 0.0;
    CJ_Gazebo_Plant_DW.startup_delay_target_IWORK_f[0] = 0;
    CJ_Gazebo_Plant_DW.startup_delay_target_IWORK_f[1] = 0;
    CJ_Gazebo_Plant_DW.startup_delay_target_IWORK_f[2] = 0;
    CJ_Gazebo_Plant_DW.startup_delay_target_IWORK_f[3] = 3072;
    CJ_Gazebo_Plant_DW.startup_delay_target_PWORK_c[0] =
      &CJ_Gazebo_Plant_DW.startup_delay_target_RWORK_i[1];
    ((real_T *)CJ_Gazebo_Plant_DW.startup_delay_target_PWORK_c[0])[0] = 0.0;
    ((real_T *)CJ_Gazebo_Plant_DW.startup_delay_target_PWORK_c[0])[3072] = tmp;

    /* Start for TransportDelay: '<S159>/delayed_throttle' */
    CJ_Gazebo_Plant_DW.delayed_throttle_RWORK_n[0] = 0.0;
    CJ_Gazebo_Plant_DW.delayed_throttle_IWORK_m[0] = 0;
    CJ_Gazebo_Plant_DW.delayed_throttle_IWORK_m[1] = 0;
    CJ_Gazebo_Plant_DW.delayed_throttle_IWORK_m[2] = 0;
    CJ_Gazebo_Plant_DW.delayed_throttle_IWORK_m[3] = 3072;
    CJ_Gazebo_Plant_DW.delayed_throttle_PWORK_p[0] =
      &CJ_Gazebo_Plant_DW.delayed_throttle_RWORK_n[1];
    ((real_T *)CJ_Gazebo_Plant_DW.delayed_throttle_PWORK_p[0])[0] = 0.0;
    ((real_T *)CJ_Gazebo_Plant_DW.delayed_throttle_PWORK_p[0])[3072] = tmp;

    /* Start for TransportDelay: '<S159>/startup_delay_throttle' */
    CJ_Gazebo_Plant_DW.startup_delay_throttle_RWORK_ac[0] = 0.0;
    CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK_j[0] = 0;
    CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK_j[1] = 0;
    CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK_j[2] = 0;
    CJ_Gazebo_Plant_DW.startup_delay_throttle_IWORK_j[3] = 3072;
    CJ_Gazebo_Plant_DW.startup_delay_throttle_PWORK_fd[0] =
      &CJ_Gazebo_Plant_DW.startup_delay_throttle_RWORK_ac[1];
    ((real_T *)CJ_Gazebo_Plant_DW.startup_delay_throttle_PWORK_fd[0])[0] = 0.0;
    ((real_T *)CJ_Gazebo_Plant_DW.startup_delay_throttle_PWORK_fd[0])[3072] =
      tmp;

    /* InitializeConditions for Integrator: '<S27>/Integrator4' incorporates:
     *  Integrator: '<S5>/Integrator_PosE'
     *  Integrator: '<S5>/Integrator_RateB'
     *  Integrator: '<S5>/Integrator_VelB'
     */
    if (rtmIsFirstInitCond(CJ_Gazebo_Plant_M)) {
      CJ_Gazebo_Plant_X.Integrator4_CSTATE[0] = 0.0;
      CJ_Gazebo_Plant_X.Integrator4_CSTATE[1] = 0.0;
      CJ_Gazebo_Plant_X.Integrator4_CSTATE[2] = 0.0;
      CJ_Gazebo_Plant_X.Integrator4_CSTATE[3] = 0.0;
      CJ_Gazebo_Plant_X.Integrator_RateB_CSTATE[0] = 0.0;
      CJ_Gazebo_Plant_X.Integrator_RateB_CSTATE[1] = 0.0;
      CJ_Gazebo_Plant_X.Integrator_RateB_CSTATE[2] = 0.0;
      CJ_Gazebo_Plant_X.Integrator_PosE_CSTATE[0] = 0.0;
      CJ_Gazebo_Plant_X.Integrator_PosE_CSTATE[1] = 0.0;
      CJ_Gazebo_Plant_X.Integrator_PosE_CSTATE[2] = 0.0;
      CJ_Gazebo_Plant_X.Integrator_VelB_CSTATE[0] = 0.0;
      CJ_Gazebo_Plant_X.Integrator_VelB_CSTATE[1] = 0.0;
      CJ_Gazebo_Plant_X.Integrator_VelB_CSTATE[2] = 0.0;
    }

    CJ_Gazebo_Plant_DW.Integrator4_DWORK1 = true;

    /* End of InitializeConditions for Integrator: '<S27>/Integrator4' */

    /* InitializeConditions for Integrator: '<S5>/Integrator_RateB' */
    CJ_Gazebo_Plant_DW.Integrator_RateB_DWORK1 = true;

    /* InitializeConditions for Integrator: '<S5>/Integrator_PosE' */
    CJ_Gazebo_Plant_DW.Integrator_PosE_DWORK1 = true;

    /* InitializeConditions for Integrator: '<S5>/Integrator_VelB' */
    CJ_Gazebo_Plant_DW.Integrator_VelB_DWORK1 = true;

    /* InitializeConditions for Integrator: '<S144>/Integrator' */
    CJ_Gazebo_Plant_X.Integrator_CSTATE = 0.0;

    /* InitializeConditions for Integrator: '<S150>/Integrator' */
    CJ_Gazebo_Plant_X.Integrator_CSTATE_p = 0.0;

    /* InitializeConditions for Integrator: '<S156>/Integrator' */
    CJ_Gazebo_Plant_X.Integrator_CSTATE_m = 0.0;

    /* InitializeConditions for Integrator: '<S162>/Integrator' */
    CJ_Gazebo_Plant_X.Integrator_CSTATE_k = 0.0;

    /* InitializeConditions for Integrator: '<S143>/Integrator' */
    CJ_Gazebo_Plant_X.Integrator_CSTATE_f = 0.0;

    /* InitializeConditions for Integrator: '<S149>/Integrator' */
    CJ_Gazebo_Plant_X.Integrator_CSTATE_n = 0.0;

    /* InitializeConditions for Integrator: '<S155>/Integrator' */
    CJ_Gazebo_Plant_X.Integrator_CSTATE_mw = 0.0;

    /* InitializeConditions for Integrator: '<S161>/Integrator' */
    CJ_Gazebo_Plant_X.Integrator_CSTATE_e = 0.0;

    /* SystemInitialize for IfAction SubSystem: '<S32>/Negative Trace' */
    CJ_Gazebo_Pl_NegativeTrace_Init(&CJ_Gazebo_Plant_DW.NegativeTrace_b);

    /* End of SystemInitialize for SubSystem: '<S32>/Negative Trace' */

    /* SystemInitialize for Merge: '<S32>/Merge' */
    CJ_Gazebo_Plant_B.Merge[0] = 1.0;
    CJ_Gazebo_Plant_B.Merge[1] = 0.0;
    CJ_Gazebo_Plant_B.Merge[2] = 0.0;
    CJ_Gazebo_Plant_B.Merge[3] = 0.0;

    /* SystemInitialize for IfAction SubSystem: '<S31>/Negative Trace' */
    CJ_Gazebo_Pl_NegativeTrace_Init(&CJ_Gazebo_Plant_DW.NegativeTrace);

    /* End of SystemInitialize for SubSystem: '<S31>/Negative Trace' */

    /* SystemInitialize for Merge: '<S31>/Merge' */
    CJ_Gazebo_Plant_B.Merge_e[0] = 1.0;
    CJ_Gazebo_Plant_B.Merge_e[1] = 0.0;
    CJ_Gazebo_Plant_B.Merge_e[2] = 0.0;
    CJ_Gazebo_Plant_B.Merge_e[3] = 0.0;

    /* SystemInitialize for MATLAB Function: '<S6>/MATLAB Function' */
    CJ_Gazebo_Plant_DW.landFlag = 1;
  }

  /* set "at time zero" to false */
  if (rtmIsFirstInitCond(CJ_Gazebo_Plant_M)) {
    rtmSetFirstInitCond(CJ_Gazebo_Plant_M, 0);
  }
}

/* Model terminate function */
void CJ_Gazebo_Plant_terminate(void)
{
  /* (no terminate code required) */
}

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
