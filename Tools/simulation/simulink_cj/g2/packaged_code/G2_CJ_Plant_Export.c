/*
 * File: G2_CJ_Plant_Export.c
 *
 * Code generated for Simulink model 'G2_CJ_Plant_Export'.
 *
 * Model version                  : 1.2
 * Simulink Coder version         : 25.2 (R2025b) 28-Jul-2025
 * C/C++ source code generated on : Mon Dec  7 16:26:27 2026
 *
 * Target selection: ert.tlc
 * Embedded hardware selection: Intel->x86-64 (Linux 64)
 * Code generation objectives: Unspecified
 * Validation result: Not run
 */

#include "G2_CJ_Plant_Export.h"
#include "rtwtypes.h"
#include "G2_CJ_Plant_Export_private.h"
#include <math.h>
#include <emmintrin.h>
#include "rt_assert.h"
#include "rt_nonfinite.h"
#include <string.h>
#include "rtGetNaN.h"
#include "rtGetInf.h"
#include "rt_defines.h"
#include <float.h>

/* Block signals (default storage) */
B_G2_CJ_Plant_Export_T G2_CJ_Plant_Export_B;

/* Continuous states */
X_G2_CJ_Plant_Export_T G2_CJ_Plant_Export_X;

/* Disabled State Vector */
XDis_G2_CJ_Plant_Export_T G2_CJ_Plant_Export_XDis;

/* Block states (default storage) */
DW_G2_CJ_Plant_Export_T G2_CJ_Plant_Export_DW;

/* External inputs (root inport signals with default storage) */
ExtU_G2_CJ_Plant_Export_T G2_CJ_Plant_Export_U;

/* External outputs (root outports fed by signals with default storage) */
ExtY_G2_CJ_Plant_Export_T G2_CJ_Plant_Export_Y;

/* Real-time model */
static RT_MODEL_G2_CJ_Plant_Export_T G2_CJ_Plant_Export_M_;
RT_MODEL_G2_CJ_Plant_Export_T *const G2_CJ_Plant_Export_M =
  &G2_CJ_Plant_Export_M_;
static void rate_scheduler(void);

/*         Initialize pressure and temperature tables. */
void InitCalcAtmosCOESA(real_T *temperature76, real_T *pressureRatio76)
{
  if (temperature76[0] != TEMPERATURE0 ) {
    int_T k;
    temperature76[0] = TEMPERATURE0;
    pressureRatio76[0] = 1.0;

    /* set up the data at the 1976 altitude breakpoints */
    for (k=0; k<(NUM1976PTS-1); k++) {
      if (tempGradient76[k] != 0.0) {
        temperature76[k+1] = temperature76[k] +
          tempGradient76[k]*(altitude76[k+1] - altitude76[k]);
        pressureRatio76[k+1] = pressureRatio76[k] *
          exp(log(temperature76[k]/temperature76[k+1]) * GMR/tempGradient76[k]);
      } else {
        temperature76[k+1] = temperature76[k];
        pressureRatio76[k+1] = pressureRatio76[k] *
          exp((-GMR)*(altitude76[k+1] - altitude76[k])/temperature76[k]);
      }
    }
  }
}

/*
 *         Taylor Series expansion approximation of WGS84 model of
 *         ellipsoid normal gravity
 */
void wgs84_taylor_series(real_T *h, real_T *phi, real_T opt_m2ft, real_T *y,
  int_T k)
{
  real_T gamma_ts, m, sinphi, sin2phi;
  int_T i;
  for (i = 0; i < k; i++ ) {
    sinphi = sin(phi[i]);
    sin2phi = sinphi*sinphi;

    /* Calculate theoretical normal gravity (gamma) /eq. 4-1/ */
    gamma_ts = (WGS84_G_E)*( 1.0 + (WGS84_K)*sin2phi )/( sqrt(1.0 - (WGS84_E_2)*
      sin2phi) );
    m = (WGS84_A)*(WGS84_A)*(WGS84_B)*(WGS84_W_DEF)*(WGS84_W_DEF)/
      (WGS84_GM_DEF);

    /* Return normal gravity as the output /eq. 4-3/ */
    y[i] = opt_m2ft*gamma_ts*( 1.0 - 2.0*( 1.0 + 1.0/(WGS84_INV_F) + m -
      2.0*sin2phi/(WGS84_INV_F) )*h[i]/(WGS84_A) + 3.0*h[i]*h[i]/(
      (WGS84_A)*(WGS84_A)) );
  }
}

/*
 *         Using cached pressure and temperature tables, find the
 *         working interval and perform logarithmic interpolation.
 */
void CalcAtmosCOESA(const real_T *altitude, real_T *temp, real_T *pressure,
                    real_T *density, real_T *speedofsound, real_T *temperature76,
                    real_T *pressureRatio76, int_T numPoints)
{
  int_T i;
  for (i=0; i < numPoints; i++) {
    int_T bottom = 0;
    int_T top = NUM1976PTS-1;
    int_T idx;

    /* Find altitude interval using binary search
     *
     * Deal with the extreme cases first:
     *   if altitude <= altitude76[bottom] then return idx = bottom
     *   if altitude >= altitude76[top]    then return idx = top
     */
    if (altitude[i] <= altitude76[bottom]) {
      idx = bottom;
    } else if (altitude[i] >= altitude76[top]) {
      idx = NUM1976PTS-2;
    } else {
      for (;;) {
        idx = (bottom + top)/2;
        if (altitude[i] < altitude76[idx]) {
          top = idx - 1;
        } else if (altitude[i] >= altitude76[idx+1]) {
          bottom = idx + 1;
        } else {
          /* we have altitude76[idx] <= altitude[i] < altitude76[idx+1],
           * so break and just use idx
           */
          break;
        }
      }
    }

    /* Interval has been obtained, now do linear temperature
     * interpolation and log pressure interpolation.
     */
    if (tempGradient76[idx] != 0.0 ) {
      temp[i] = temperature76[idx] +
        tempGradient76[idx] * (altitude[i] - altitude76[idx]);
      pressure[i] = PRESSURE0 * pressureRatio76[idx] *
        (rt_powd_snf(temperature76[idx]/temp[i], GMR/tempGradient76[idx]));
    } else {
      temp[i] = temperature76[idx];
      pressure[i] = PRESSURE0 * pressureRatio76[idx] *
        exp((-GMR)*(altitude[i] - altitude76[idx]) / temperature76[idx]);
    }

    density[i] = pressure[i] / ((R_HAT/MOL_WT)*temp[i]);
    speedofsound[i] = sqrt(GAMMA*temp[i]*(R_HAT/MOL_WT));
  }
}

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
  (G2_CJ_Plant_Export_M->Timing.TaskCounters.TID[2])++;
  if ((G2_CJ_Plant_Export_M->Timing.TaskCounters.TID[2]) > 9) {/* Sample time: [0.01s, 0.0s] */
    G2_CJ_Plant_Export_M->Timing.TaskCounters.TID[2] = 0;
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
  G2_CJ_Plant_Export_derivatives();

  /* f1 = f(t + (h/2), y + (h/2)*f0) */
  temp = 0.5 * h;
  for (i = 0; i < nXc; i++) {
    x[i] = y[i] + (temp*f0[i]);
  }

  rtsiSetT(si, t + temp);
  rtsiSetdX(si, f1);
  G2_CJ_Plant_Export_step();
  G2_CJ_Plant_Export_derivatives();

  /* f2 = f(t + (h/2), y + (h/2)*f1) */
  for (i = 0; i < nXc; i++) {
    x[i] = y[i] + (temp*f1[i]);
  }

  rtsiSetdX(si, f2);
  G2_CJ_Plant_Export_step();
  G2_CJ_Plant_Export_derivatives();

  /* f3 = f(t + h, y + h*f2) */
  for (i = 0; i < nXc; i++) {
    x[i] = y[i] + (h*f2[i]);
  }

  rtsiSetT(si, tnew);
  rtsiSetdX(si, f3);
  G2_CJ_Plant_Export_step();
  G2_CJ_Plant_Export_derivatives();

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
 *    '<S33>/Positive Trace'
 *    '<S34>/Positive Trace'
 */
void G2_CJ_Plant_Expor_PositiveTrace(real_T rtu_traceDCM, const real_T rtu_DCM[9],
  real_T *rty_1, real_T rty_2[3])
{
  __m128d tmp;
  real_T rtb_sqrt;

  /* Sqrt: '<S41>/sqrt' incorporates:
   *  Constant: '<S41>/Constant'
   *  Sum: '<S41>/Sum'
   */
  rtb_sqrt = sqrt(rtu_traceDCM + 1.0);

  /* Gain: '<S41>/Gain' */
  *rty_1 = 0.5 * rtb_sqrt;

  /* Gain: '<S41>/Gain1' */
  rtb_sqrt *= 2.0;

  /* Sum: '<S63>/Add' incorporates:
   *  Product: '<S41>/Product'
   *  Sum: '<S64>/Add'
   */
  tmp = _mm_div_pd(_mm_sub_pd(_mm_set_pd(rtu_DCM[2], rtu_DCM[7]), _mm_loadu_pd
    (&rtu_DCM[5])), _mm_set1_pd(rtb_sqrt));

  /* Product: '<S41>/Product' incorporates:
   *  Sum: '<S65>/Add'
   */
  _mm_storeu_pd(&rty_2[0], tmp);
  rty_2[2] = (rtu_DCM[3] - rtu_DCM[1]) / rtb_sqrt;
}

/*
 * System initialize for action system:
 *    '<S33>/Negative Trace'
 *    '<S34>/Negative Trace'
 */
void G2_CJ_Plant__NegativeTrace_Init(DW_NegativeTrace_G2_CJ_Plant__T *localDW)
{
  /* Start for If: '<S40>/Find Maximum Diagonal Value' */
  localDW->FindMaximumDiagonalValue_Active = -1;
}

/*
 * Output and update for action system:
 *    '<S33>/Negative Trace'
 *    '<S34>/Negative Trace'
 */
void G2_CJ_Plant_Expor_NegativeTrace(RT_MODEL_G2_CJ_Plant_Export_T * const
  G2_CJ_Plant_Export_M, const real_T rtu_DCM[9], real_T *rty_1, real_T *rty_2,
  real_T *rty_3, real_T *rty_4, real_T *rty_5, real_T *rty_6, real_T *rty_7,
  real_T *rty_8, real_T *rty_9, real_T *rty_10, real_T *rty_11, real_T *rty_12,
  DW_NegativeTrace_G2_CJ_Plant__T *localDW)
{
  __m128d tmp_0;
  real_T tmp[2];
  real_T rtb_Switch_o_idx_0;
  real_T rtb_Switch_o_idx_1;
  real_T rtb_VectorConcatenate_o1_idx_2;
  real_T rtb_sqrt;
  int8_T rtAction;
  int8_T rtPrevAction;

  /* If: '<S40>/Find Maximum Diagonal Value' incorporates:
   *  Sum: '<S48>/Add'
   *  Sum: '<S50>/Add'
   *  Sum: '<S54>/Add'
   *  Sum: '<S55>/Add'
   *  Sum: '<S58>/Add'
   *  Sum: '<S59>/Add'
   */
  rtPrevAction = localDW->FindMaximumDiagonalValue_Active;
  if (rtsiIsModeUpdateTimeStep(&G2_CJ_Plant_Export_M->solverInfo)) {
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
    rtsiSetBlockStateForSolverChangedAtMajorStep
      (&G2_CJ_Plant_Export_M->solverInfo, true);
  }

  switch (rtAction) {
   case 0:
    /* Outputs for IfAction SubSystem: '<S40>/Maximum Value at DCM(2,2)' incorporates:
     *  ActionPort: '<S45>/Action Port'
     */
    tmp_0 = _mm_add_pd(_mm_set_pd(rtu_DCM[5], rtu_DCM[1]), _mm_set_pd(rtu_DCM[7],
      rtu_DCM[3]));

    /* End of Outputs for SubSystem: '<S40>/Maximum Value at DCM(2,2)' */
    _mm_storeu_pd(&tmp[0], tmp_0);

    /* Outputs for IfAction SubSystem: '<S40>/Maximum Value at DCM(2,2)' incorporates:
     *  ActionPort: '<S45>/Action Port'
     */
    /* Sum: '<S53>/Add' incorporates:
     *  Sum: '<S54>/Add'
     *  Sum: '<S55>/Add'
     */
    rtb_VectorConcatenate_o1_idx_2 = rtu_DCM[2] - rtu_DCM[6];

    /* Sum: '<S57>/Add' incorporates:
     *  Constant: '<S57>/Constant'
     */
    rtb_sqrt = ((rtu_DCM[4] - rtu_DCM[0]) - rtu_DCM[8]) + 1.0;

    /* Sqrt: '<S45>/sqrt' */
    rtb_sqrt = sqrt(rtb_sqrt);

    /* Switch: '<S56>/Switch' incorporates:
     *  Abs: '<S56>/Abs'
     *  Constant: '<S56>/Constant1'
     *  Constant: '<S56>/Constant2'
     */
    if (rtb_sqrt > 0.0) {
      rtb_Switch_o_idx_0 = 0.5;
      rtb_Switch_o_idx_1 = rtb_sqrt;
    } else {
      rtb_Switch_o_idx_0 = 0.0;
      rtb_Switch_o_idx_1 = 1.0;
    }

    /* End of Switch: '<S56>/Switch' */

    /* Product: '<S56>/Product' */
    rtb_Switch_o_idx_0 /= rtb_Switch_o_idx_1;

    /* SignalConversion generated from: '<S45>/Vector Concatenate1' incorporates:
     *  Product: '<S45>/Product'
     */
    *rty_1 = rtb_VectorConcatenate_o1_idx_2 * rtb_Switch_o_idx_0;

    /* SignalConversion generated from: '<S45>/Vector Concatenate1' incorporates:
     *  Product: '<S45>/Product'
     */
    *rty_2 = tmp[0] * rtb_Switch_o_idx_0;

    /* SignalConversion generated from: '<S45>/Vector Concatenate1' incorporates:
     *  Product: '<S45>/Product'
     */
    *rty_4 = tmp[1] * rtb_Switch_o_idx_0;

    /* Gain: '<S45>/Gain' */
    *rty_3 = 0.5 * rtb_sqrt;

    /* End of Outputs for SubSystem: '<S40>/Maximum Value at DCM(2,2)' */
    break;

   case 1:
    /* Outputs for IfAction SubSystem: '<S40>/Maximum Value at DCM(3,3)' incorporates:
     *  ActionPort: '<S46>/Action Port'
     */
    tmp_0 = _mm_add_pd(_mm_set_pd(rtu_DCM[5], rtu_DCM[2]), _mm_loadu_pd
                       (&rtu_DCM[6]));

    /* End of Outputs for SubSystem: '<S40>/Maximum Value at DCM(3,3)' */
    _mm_storeu_pd(&tmp[0], tmp_0);

    /* Outputs for IfAction SubSystem: '<S40>/Maximum Value at DCM(3,3)' incorporates:
     *  ActionPort: '<S46>/Action Port'
     */
    /* Sum: '<S60>/Add' incorporates:
     *  Sum: '<S58>/Add'
     *  Sum: '<S59>/Add'
     */
    rtb_VectorConcatenate_o1_idx_2 = rtu_DCM[3] - rtu_DCM[1];

    /* Sum: '<S62>/Add' incorporates:
     *  Constant: '<S62>/Constant'
     */
    rtb_sqrt = ((rtu_DCM[8] - rtu_DCM[0]) - rtu_DCM[4]) + 1.0;

    /* Sqrt: '<S46>/sqrt' */
    rtb_sqrt = sqrt(rtb_sqrt);

    /* Switch: '<S61>/Switch' incorporates:
     *  Abs: '<S61>/Abs'
     *  Constant: '<S61>/Constant1'
     *  Constant: '<S61>/Constant2'
     */
    if (rtb_sqrt > 0.0) {
      rtb_Switch_o_idx_0 = 0.5;
      rtb_Switch_o_idx_1 = rtb_sqrt;
    } else {
      rtb_Switch_o_idx_0 = 0.0;
      rtb_Switch_o_idx_1 = 1.0;
    }

    /* End of Switch: '<S61>/Switch' */

    /* Product: '<S61>/Product' */
    rtb_Switch_o_idx_0 /= rtb_Switch_o_idx_1;

    /* SignalConversion generated from: '<S46>/Vector Concatenate1' incorporates:
     *  Product: '<S46>/Product'
     */
    *rty_5 = rtb_VectorConcatenate_o1_idx_2 * rtb_Switch_o_idx_0;

    /* SignalConversion generated from: '<S46>/Vector Concatenate1' incorporates:
     *  Product: '<S46>/Product'
     */
    *rty_6 = tmp[0] * rtb_Switch_o_idx_0;

    /* SignalConversion generated from: '<S46>/Vector Concatenate1' incorporates:
     *  Product: '<S46>/Product'
     */
    *rty_7 = tmp[1] * rtb_Switch_o_idx_0;

    /* Gain: '<S46>/Gain' */
    *rty_8 = 0.5 * rtb_sqrt;

    /* End of Outputs for SubSystem: '<S40>/Maximum Value at DCM(3,3)' */
    break;

   default:
    /* Outputs for IfAction SubSystem: '<S40>/Maximum Value at DCM(1,1)' incorporates:
     *  ActionPort: '<S44>/Action Port'
     */
    /* Sum: '<S52>/Add' incorporates:
     *  Constant: '<S52>/Constant'
     */
    rtb_sqrt = ((rtu_DCM[0] - rtu_DCM[4]) - rtu_DCM[8]) + 1.0;

    /* Sqrt: '<S44>/sqrt' */
    rtb_sqrt = sqrt(rtb_sqrt);

    /* Switch: '<S51>/Switch' incorporates:
     *  Abs: '<S51>/Abs'
     *  Constant: '<S51>/Constant1'
     *  Constant: '<S51>/Constant2'
     */
    if (rtb_sqrt > 0.0) {
      rtb_Switch_o_idx_0 = 0.5;
      rtb_Switch_o_idx_1 = rtb_sqrt;
    } else {
      rtb_Switch_o_idx_0 = 0.0;
      rtb_Switch_o_idx_1 = 1.0;
    }

    /* End of Switch: '<S51>/Switch' */

    /* Product: '<S51>/Product' */
    rtb_Switch_o_idx_0 /= rtb_Switch_o_idx_1;
    tmp_0 = _mm_add_pd(_mm_loadu_pd(&rtu_DCM[1]), _mm_set_pd(rtu_DCM[6],
      rtu_DCM[3]));

    /* End of Outputs for SubSystem: '<S40>/Maximum Value at DCM(1,1)' */
    _mm_storeu_pd(&tmp[0], tmp_0);

    /* Outputs for IfAction SubSystem: '<S40>/Maximum Value at DCM(1,1)' incorporates:
     *  ActionPort: '<S44>/Action Port'
     */
    /* Sum: '<S49>/Add' incorporates:
     *  Sum: '<S48>/Add'
     *  Sum: '<S50>/Add'
     */
    rtb_VectorConcatenate_o1_idx_2 = rtu_DCM[7] - rtu_DCM[5];

    /* SignalConversion generated from: '<S44>/Vector Concatenate1' incorporates:
     *  Product: '<S44>/Product'
     */
    *rty_9 = rtb_Switch_o_idx_0 * rtb_VectorConcatenate_o1_idx_2;

    /* SignalConversion generated from: '<S44>/Vector Concatenate1' incorporates:
     *  Product: '<S44>/Product'
     */
    *rty_11 = rtb_Switch_o_idx_0 * tmp[0];

    /* SignalConversion generated from: '<S44>/Vector Concatenate1' incorporates:
     *  Product: '<S44>/Product'
     */
    *rty_12 = rtb_Switch_o_idx_0 * tmp[1];

    /* Gain: '<S44>/Gain' */
    *rty_10 = 0.5 * rtb_sqrt;

    /* End of Outputs for SubSystem: '<S40>/Maximum Value at DCM(1,1)' */
    break;
  }

  /* End of If: '<S40>/Find Maximum Diagonal Value' */
}

/*
 * Output and update for action system:
 *    '<S42>/If Warning//Error'
 *    '<S83>/If Warning//Error'
 */
void G2_CJ_Plant_Expo_IfWarningError(const real_T rtu_dcm[9], uint8_T rtp_action,
  real_T rtp_tolerance)
{
  real_T rtu_dcm_0[9];
  int32_T i;
  int32_T i_0;
  boolean_T rtb_Compare_f[9];
  boolean_T tmp;

  /* Bias: '<S70>/Bias1' incorporates:
   *  Math: '<S70>/Math Function'
   *  Product: '<S70>/Product'
   */
  for (i = 0; i < 3; i++) {
    for (i_0 = 0; i_0 < 3; i_0++) {
      int32_T rtu_dcm_tmp;
      rtu_dcm_tmp = 3 * i_0 + i;
      rtu_dcm_0[rtu_dcm_tmp] = ((rtu_dcm[3 * i + 1] * rtu_dcm[3 * i_0 + 1] +
        rtu_dcm[3 * i] * rtu_dcm[3 * i_0]) + rtu_dcm[3 * i + 2] * rtu_dcm[3 *
        i_0 + 2]) + G2_CJ_Plant_Export_ConstP.pooled8[rtu_dcm_tmp];
    }
  }

  /* End of Bias: '<S70>/Bias1' */

  /* RelationalOperator: '<S78>/Compare' incorporates:
   *  Abs: '<S70>/Abs2'
   *  Constant: '<S78>/Constant'
   */
  for (i = 0; i < 9; i++) {
    rtb_Compare_f[i] = (fabs(rtu_dcm_0[i]) > rtp_tolerance);
  }

  /* End of RelationalOperator: '<S78>/Compare' */

  /* Logic: '<S70>/Logical Operator1' incorporates:
   *  RelationalOperator: '<S78>/Compare'
   */
  tmp = rtb_Compare_f[0];
  for (i = 0; i < 8; i++) {
    tmp = (tmp || rtb_Compare_f[i + 1]);
  }

  /* If: '<S66>/If' incorporates:
   *  Abs: '<S71>/Abs1'
   *  Bias: '<S71>/Bias'
   *  Constant: '<S80>/Constant'
   *  Logic: '<S70>/Logical Operator1'
   *  Product: '<S79>/Product'
   *  Product: '<S79>/Product1'
   *  Product: '<S79>/Product2'
   *  Product: '<S79>/Product3'
   *  Product: '<S79>/Product4'
   *  Product: '<S79>/Product5'
   *  RelationalOperator: '<S80>/Compare'
   *  Reshape: '<S79>/Reshape'
   *  Sum: '<S79>/Sum'
   */
  if (fabs((((((rtu_dcm[0] * rtu_dcm[4] * rtu_dcm[8] - rtu_dcm[0] * rtu_dcm[5] *
                rtu_dcm[7]) - rtu_dcm[1] * rtu_dcm[3] * rtu_dcm[8]) + rtu_dcm[2]
              * rtu_dcm[3] * rtu_dcm[7]) + rtu_dcm[1] * rtu_dcm[5] * rtu_dcm[6])
            - rtu_dcm[2] * rtu_dcm[4] * rtu_dcm[6]) - 1.0) > rtp_tolerance) {
    /* Outputs for IfAction SubSystem: '<S66>/If Not Proper' incorporates:
     *  ActionPort: '<S69>/Action Port'
     */
    /* If: '<S69>/If' incorporates:
     *  Constant: '<S69>/Constant'
     */
    if (rtp_action == 2) {
      /* Outputs for IfAction SubSystem: '<S69>/Warning' incorporates:
       *  ActionPort: '<S77>/Action Port'
       */
      /* Assertion: '<S77>/Assertion' incorporates:
       *  Constant: '<S69>/Constant1'
       */
      utAssert(false);

      /* End of Outputs for SubSystem: '<S69>/Warning' */
    } else if (rtp_action == 3) {
      /* Outputs for IfAction SubSystem: '<S69>/Error' incorporates:
       *  ActionPort: '<S75>/Action Port'
       */
      /* Assertion: '<S75>/Assertion' incorporates:
       *  Constant: '<S69>/Constant1'
       */
      utAssert(false);

      /* End of Outputs for SubSystem: '<S69>/Error' */
    }

    /* End of If: '<S69>/If' */
    /* End of Outputs for SubSystem: '<S66>/If Not Proper' */
  } else if (tmp) {
    /* Outputs for IfAction SubSystem: '<S66>/Else If Not Orthogonal' incorporates:
     *  ActionPort: '<S67>/Action Port'
     */
    /* If: '<S67>/If' incorporates:
     *  Constant: '<S67>/Constant'
     */
    if (rtp_action == 2) {
      /* Outputs for IfAction SubSystem: '<S67>/Warning' incorporates:
       *  ActionPort: '<S74>/Action Port'
       */
      /* Assertion: '<S74>/Assertion' incorporates:
       *  Constant: '<S67>/Constant1'
       */
      utAssert(false);

      /* End of Outputs for SubSystem: '<S67>/Warning' */
    } else if (rtp_action == 3) {
      /* Outputs for IfAction SubSystem: '<S67>/Error' incorporates:
       *  ActionPort: '<S72>/Action Port'
       */
      /* Assertion: '<S72>/Assertion' incorporates:
       *  Constant: '<S67>/Constant1'
       */
      utAssert(false);

      /* End of Outputs for SubSystem: '<S67>/Error' */
    }

    /* End of If: '<S67>/If' */
    /* End of Outputs for SubSystem: '<S66>/Else If Not Orthogonal' */
  }

  /* End of If: '<S66>/If' */
}

/*
 * Output and update for atomic system:
 *    '<S144>/Cold Start & Closed-loop Sync1'
 *    '<S145>/Cold Start & Closed-loop Sync1'
 *    '<S146>/Cold Start & Closed-loop Sync1'
 *    '<S147>/Cold Start & Closed-loop Sync1'
 */
void G2_CJ__ColdStartClosedloopSync1(real_T rtu_running_speed, real_T
  rtu_throttle, real_T rtu_time, real_T *rty_rpm,
  DW_ColdStartClosedloopSync1_G_T *localDW)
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
 *    '<S150>/VoltageCorrection'
 *    '<S156>/VoltageCorrection'
 *    '<S162>/VoltageCorrection'
 *    '<S168>/VoltageCorrection'
 */
void G2_CJ_Plant_E_VoltageCorrection(real_T rtu_exponent, real_T rtu_voltage,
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

real_T rt_modd_snf(real_T u0, real_T u1)
{
  real_T y;
  y = u0;
  if (u1 == 0.0) {
    if (u0 == 0.0) {
      y = u1;
    }
  } else if (rtIsNaN(u0) || rtIsNaN(u1) || rtIsInf(u0)) {
    y = (rtNaN);
  } else if (u0 == 0.0) {
    y = 0.0 / u1;
  } else if (rtIsInf(u1)) {
    if ((u1 < 0.0) != (u0 < 0.0)) {
      y = u1;
    }
  } else {
    boolean_T yEq;
    y = fmod(u0, u1);
    yEq = (y == 0.0);
    if ((!yEq) && (u1 > floor(u1))) {
      real_T q;
      q = fabs(u0 / u1);
      yEq = !(fabs(q - floor(q + 0.5)) > DBL_EPSILON * q);
    }

    if (yEq) {
      y = u1 * 0.0;
    } else if ((u0 < 0.0) != (u1 < 0.0)) {
      y += u1;
    }
  }

  return y;
}

real_T rt_remd_snf(real_T u0, real_T u1)
{
  real_T y;
  if (rtIsNaN(u0) || rtIsNaN(u1) || rtIsInf(u0)) {
    y = (rtNaN);
  } else if (rtIsInf(u1)) {
    y = u0;
  } else if ((u1 != 0.0) && (u1 != trunc(u1))) {
    real_T q;
    q = fabs(u0 / u1);
    if (!(fabs(q - floor(q + 0.5)) > DBL_EPSILON * q)) {
      y = 0.0 * u0;
    } else {
      y = fmod(u0, u1);
    }
  } else {
    y = fmod(u0, u1);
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

/* Model step function */
void G2_CJ_Plant_Export_step(void)
{
  if (rtmIsMajorTimeStep(G2_CJ_Plant_Export_M)) {
    /* set solver stop time */
    rtsiSetSolverStopTime(&G2_CJ_Plant_Export_M->solverInfo,
                          ((G2_CJ_Plant_Export_M->Timing.clockTick0+1)*
      G2_CJ_Plant_Export_M->Timing.stepSize0));
  }                                    /* end MajorTimeStep */

  /* Update absolute time of base rate at minor time step */
  if (rtmIsMinorTimeStep(G2_CJ_Plant_Export_M)) {
    G2_CJ_Plant_Export_M->Timing.t[0] = rtsiGetT
      (&G2_CJ_Plant_Export_M->solverInfo);
  }

  {
    __m128d tmp_4;
    __m128d tmp_5;
    __m128d tmp_6;
    __m128d tmp_7;
    __m128d tmp_9;
    __m128d tmp_a;
    __m128d tmp_b;
    __m128d tmp_c;
    real_T tmp_2[16];
    real_T VectorConcatenate[9];
    real_T VectorConcatenate_m[9];
    real_T rtb_ElementProduct_k[9];
    real_T rtb_Transpose1[9];
    real_T rtb_ElementProduct_e[6];
    real_T rtb_ElementProduct_i[6];
    real_T rtb_q_norm[4];
    real_T Integrator_RateB[3];
    real_T Product1[3];
    real_T fractions[3];
    real_T fractions_0[3];
    real_T rtb_Add2[3];
    real_T rtb_Add_dv[3];
    real_T rtb_F_b_N[3];
    real_T rtb_Integrator_VelB[3];
    real_T rtb_MatrixMultiply1_h[3];
    real_T rtb_MatrixMultiply2[3];
    real_T rtb_MatrixMultiply3[3];
    real_T tmp_8[2];
    real_T F1;
    real_T Integrator;
    real_T MatrixConcatenate;
    real_T MatrixConcatenate_0;
    real_T MatrixConcatenate_1;
    real_T Product1_0;
    real_T Product1_1;
    real_T Product1_2;
    real_T Sum_n;
    real_T VectorConcatenate_0;
    real_T absxk;
    real_T rtb_Add2_0;
    real_T rtb_Add2_1;
    real_T rtb_Atan;
    real_T rtb_Atan2;
    real_T rtb_Divide1;
    real_T rtb_FlatEarthtoLLA1_o1_idx_0;
    real_T rtb_FlatEarthtoLLA1_o1_idx_1;
    real_T rtb_FlatEarthtoLLA1_o2;
    real_T rtb_Gain_c;
    real_T rtb_Gain_e;
    real_T rtb_Gain_hf;
    real_T rtb_Gain_j0;
    real_T rtb_Gain_jr;
    real_T rtb_Integrator_VelB_tmp;
    real_T rtb_Integrator_VelB_tmp_0;
    real_T rtb_MatrixMultiply1_g;
    real_T rtb_MatrixMultiply1_g_0;
    real_T rtb_MatrixMultiply1_g_1;
    real_T rtb_MatrixMultiply2_0;
    real_T rtb_MatrixMultiply2_1;
    real_T rtb_MatrixMultiply2_2;
    real_T rtb_MatrixMultiply2_tmp;
    real_T rtb_MatrixMultiply3_0;
    real_T rtb_MatrixMultiply3_1;
    real_T rtb_MatrixMultiply3_2;
    real_T rtb_PosGPS_vec_idx_0;
    real_T rtb_PosGPS_vec_idx_1;
    real_T rtb_PosGPS_vec_idx_1_tmp;
    real_T rtb_PosGPS_vec_idx_2;
    real_T rtb_PosGPS_vec_idx_2_tmp;
    real_T rtb_Sqrt;
    real_T rtb_Switch;
    real_T rtb_Switch_fw;
    real_T rtb_Switch_g;
    real_T rtb_Switch_k;
    real_T rtb_Transpose1_tmp;
    real_T rtb_Transpose1_tmp_0;
    real_T rtb_Transpose1_tmp_1;
    real_T rtb_Transpose1_tmp_2;
    real_T rtb_sincos_o1_0;
    real_T rtb_sincos_o1_1;
    real_T rtb_sincos_o2_idx_0;
    real_T rtb_sincos_o2_idx_1;
    real_T rtb_startup_delay_throttle;
    real_T scale;
    real_T t;
    real_T tmp_3;
    real_T z;
    int32_T i;
    int32_T rtb_MatrixMultiply2_tmp_0;
    uint32_T bpIndices[3];
    uint32_T bpIndices_0[3];
    uint32_T bpIndices_1[3];
    uint32_T bpIndices_2[3];
    int8_T rtAction;
    int8_T rtPrevAction;
    boolean_T tmp;
    boolean_T tmp_0;
    boolean_T tmp_1;

    /* Integrator: '<S25>/Integrator4' */
    if (G2_CJ_Plant_Export_DW.Integrator4_DWORK1) {
      G2_CJ_Plant_Export_X.Integrator4_CSTATE[0] =
        G2_CJ_Plant_Export_ConstB.RotationAnglestoQuaternions[0];
      G2_CJ_Plant_Export_X.Integrator4_CSTATE[1] =
        G2_CJ_Plant_Export_ConstB.RotationAnglestoQuaternions[1];
      G2_CJ_Plant_Export_X.Integrator4_CSTATE[2] =
        G2_CJ_Plant_Export_ConstB.RotationAnglestoQuaternions[2];
      G2_CJ_Plant_Export_X.Integrator4_CSTATE[3] =
        G2_CJ_Plant_Export_ConstB.RotationAnglestoQuaternions[3];
    }

    /* MATLAB Function: '<S25>/MATLAB Function2' incorporates:
     *  Integrator: '<S25>/Integrator4'
     */
    scale = 3.3121686421112381E-170;
    absxk = fabs(G2_CJ_Plant_Export_X.Integrator4_CSTATE[0]);
    if (absxk > 3.3121686421112381E-170) {
      rtb_PosGPS_vec_idx_0 = 1.0;
      scale = absxk;
    } else {
      t = absxk / 3.3121686421112381E-170;
      rtb_PosGPS_vec_idx_0 = t * t;
    }

    absxk = fabs(G2_CJ_Plant_Export_X.Integrator4_CSTATE[1]);
    if (absxk > scale) {
      t = scale / absxk;
      rtb_PosGPS_vec_idx_0 = rtb_PosGPS_vec_idx_0 * t * t + 1.0;
      scale = absxk;
    } else {
      t = absxk / scale;
      rtb_PosGPS_vec_idx_0 += t * t;
    }

    absxk = fabs(G2_CJ_Plant_Export_X.Integrator4_CSTATE[2]);
    if (absxk > scale) {
      t = scale / absxk;
      rtb_PosGPS_vec_idx_0 = rtb_PosGPS_vec_idx_0 * t * t + 1.0;
      scale = absxk;
    } else {
      t = absxk / scale;
      rtb_PosGPS_vec_idx_0 += t * t;
    }

    absxk = fabs(G2_CJ_Plant_Export_X.Integrator4_CSTATE[3]);
    if (absxk > scale) {
      t = scale / absxk;
      rtb_PosGPS_vec_idx_0 = rtb_PosGPS_vec_idx_0 * t * t + 1.0;
      scale = absxk;
    } else {
      t = absxk / scale;
      rtb_PosGPS_vec_idx_0 += t * t;
    }

    tmp_a = _mm_set1_pd(scale * sqrt(rtb_PosGPS_vec_idx_0));

    /* Integrator: '<S25>/Integrator4' */
    tmp_9 = _mm_div_pd(_mm_loadu_pd(&G2_CJ_Plant_Export_X.Integrator4_CSTATE[0]),
                       tmp_a);

    /* MATLAB Function: '<S25>/MATLAB Function2' */
    _mm_storeu_pd(&rtb_q_norm[0], tmp_9);

    /* Integrator: '<S25>/Integrator4' */
    tmp_a = _mm_div_pd(_mm_loadu_pd(&G2_CJ_Plant_Export_X.Integrator4_CSTATE[2]),
                       tmp_a);

    /* MATLAB Function: '<S25>/MATLAB Function2' */
    _mm_storeu_pd(&rtb_q_norm[2], tmp_a);

    /* MATLAB Function: '<S25>/MATLAB Function3' */
    t = rtb_q_norm[2] * rtb_q_norm[2];
    scale = rt_atan2d_snf((rtb_q_norm[0] * rtb_q_norm[1] + rtb_q_norm[2] *
      rtb_q_norm[3]) * 2.0, 1.0 - (rtb_q_norm[1] * rtb_q_norm[1] + t) * 2.0);
    absxk = asin((rtb_q_norm[0] * rtb_q_norm[2] - rtb_q_norm[1] * rtb_q_norm[3])
                 * 2.0);
    t = rt_atan2d_snf((rtb_q_norm[0] * rtb_q_norm[3] + rtb_q_norm[1] *
                       rtb_q_norm[2]) * 2.0, 1.0 - (rtb_q_norm[3] * rtb_q_norm[3]
      + t) * 2.0);

    /* Trigonometry: '<S18>/sincos' incorporates:
     *  MATLAB Function: '<S2>/MATLAB Function'
     *  SignalConversion generated from: '<S18>/sincos'
     *  Trigonometry: '<S35>/sincos'
     */
    Sum_n = sin(t);
    z = cos(t);
    rtb_MatrixMultiply2[1] = sin(absxk);
    rtb_PosGPS_vec_idx_1_tmp = cos(absxk);
    rtb_MatrixMultiply2_tmp = sin(scale);
    rtb_PosGPS_vec_idx_2_tmp = cos(scale);

    /* Fcn: '<S18>/Fcn11' incorporates:
     *  Concatenate: '<S24>/Vector Concatenate'
     *  Trigonometry: '<S18>/sincos'
     */
    VectorConcatenate[0] = z * rtb_PosGPS_vec_idx_1_tmp;

    /* Fcn: '<S18>/Fcn21' incorporates:
     *  Trigonometry: '<S18>/sincos'
     */
    tmp_a = _mm_mul_pd(_mm_set1_pd(rtb_MatrixMultiply2[1]), _mm_set_pd
                       (rtb_PosGPS_vec_idx_2_tmp, rtb_MatrixMultiply2_tmp));

    /* Trigonometry: '<S18>/sincos' */
    tmp_9 = _mm_set1_pd(Sum_n);
    tmp_b = _mm_set1_pd(z);
    tmp_c = _mm_set_pd(rtb_MatrixMultiply2_tmp, rtb_PosGPS_vec_idx_2_tmp);

    /* Concatenate: '<S24>/Vector Concatenate' incorporates:
     *  Fcn: '<S18>/Fcn21'
     */
    _mm_storeu_pd(&VectorConcatenate[1], _mm_add_pd(_mm_mul_pd(tmp_a, tmp_b),
      _mm_mul_pd(_mm_mul_pd(tmp_9, tmp_c), _mm_set_pd(1.0, -1.0))));

    /* Fcn: '<S18>/Fcn12' incorporates:
     *  Concatenate: '<S24>/Vector Concatenate'
     *  Trigonometry: '<S18>/sincos'
     */
    VectorConcatenate[3] = Sum_n * rtb_PosGPS_vec_idx_1_tmp;

    /* Concatenate: '<S24>/Vector Concatenate' incorporates:
     *  Fcn: '<S18>/Fcn22'
     */
    _mm_storeu_pd(&VectorConcatenate[4], _mm_add_pd(_mm_mul_pd(tmp_a, tmp_9),
      _mm_mul_pd(_mm_mul_pd(tmp_b, tmp_c), _mm_set_pd(-1.0, 1.0))));

    /* Fcn: '<S18>/Fcn13' incorporates:
     *  Concatenate: '<S24>/Vector Concatenate'
     */
    VectorConcatenate[6] = -rtb_MatrixMultiply2[1];

    /* Fcn: '<S18>/Fcn23' incorporates:
     *  Concatenate: '<S24>/Vector Concatenate'
     *  Trigonometry: '<S18>/sincos'
     */
    VectorConcatenate[7] = rtb_PosGPS_vec_idx_1_tmp * rtb_MatrixMultiply2_tmp;

    /* Fcn: '<S18>/Fcn33' incorporates:
     *  Concatenate: '<S24>/Vector Concatenate'
     *  Trigonometry: '<S18>/sincos'
     */
    VectorConcatenate[8] = rtb_PosGPS_vec_idx_1_tmp * rtb_PosGPS_vec_idx_2_tmp;

    /* Integrator: '<S2>/Integrator_PosE' */
    if (G2_CJ_Plant_Export_DW.Integrator_PosE_DWORK1) {
      G2_CJ_Plant_Export_X.Integrator_PosE_CSTATE[0] =
        G2_CJ_Plant_Export_ConstB.Constant[0];
      G2_CJ_Plant_Export_X.Integrator_PosE_CSTATE[1] =
        G2_CJ_Plant_Export_ConstB.Constant[1];
      G2_CJ_Plant_Export_X.Integrator_PosE_CSTATE[2] =
        G2_CJ_Plant_Export_ConstB.Constant[2];
    }

    /* Integrator: '<S2>/Integrator_PosE' */
    rtb_PosGPS_vec_idx_0 = G2_CJ_Plant_Export_X.Integrator_PosE_CSTATE[0];
    rtb_PosGPS_vec_idx_1 = G2_CJ_Plant_Export_X.Integrator_PosE_CSTATE[1];
    rtb_PosGPS_vec_idx_2 = G2_CJ_Plant_Export_X.Integrator_PosE_CSTATE[2];

    /* FlatEarth2LLA: '<S2>/Flat Earth to LLA1' incorporates:
     *  Integrator: '<S2>/Integrator_PosE'
     */
    rtb_FlatEarthtoLLA1_o1_idx_0 = fabs
      ((G2_CJ_Plant_Export_X.Integrator_PosE_CSTATE[0] - 0.0 *
        G2_CJ_Plant_Export_X.Integrator_PosE_CSTATE[1]) / 6.3619855076232608E+6
       + 0.70082003493523726);
    rtb_FlatEarthtoLLA1_o2 = (G2_CJ_Plant_Export_X.Integrator_PosE_CSTATE[0] -
      0.0 * G2_CJ_Plant_Export_X.Integrator_PosE_CSTATE[1]) /
      6.3619855076232608E+6 + 0.70082003493523726;
    rtb_FlatEarthtoLLA1_o1_idx_1 = (0.0 *
      G2_CJ_Plant_Export_X.Integrator_PosE_CSTATE[0] +
      G2_CJ_Plant_Export_X.Integrator_PosE_CSTATE[1]) / 4.88169646085535E+6 +
      2.0291087631237228;
    if (rtb_FlatEarthtoLLA1_o1_idx_0 > 3.1415926535897931) {
      rtb_FlatEarthtoLLA1_o2 = rt_modd_snf
        (((G2_CJ_Plant_Export_X.Integrator_PosE_CSTATE[0] - 0.0 *
           G2_CJ_Plant_Export_X.Integrator_PosE_CSTATE[1]) /
          6.3619855076232608E+6 + 0.70082003493523726) + 3.1415926535897931,
         6.2831853071795862) - 3.1415926535897931;
      rtb_FlatEarthtoLLA1_o1_idx_0 = fabs(rtb_FlatEarthtoLLA1_o2);
    }

    if (rtb_FlatEarthtoLLA1_o1_idx_0 > 1.5707963267948966) {
      rtb_FlatEarthtoLLA1_o1_idx_1 = ((0.0 *
        G2_CJ_Plant_Export_X.Integrator_PosE_CSTATE[0] +
        G2_CJ_Plant_Export_X.Integrator_PosE_CSTATE[1]) / 4.88169646085535E+6 +
        2.0291087631237228) + 3.1415926535897931;
      if (rtIsNaN(rtb_FlatEarthtoLLA1_o2)) {
        rtb_Integrator_VelB_tmp = (rtNaN);
      } else if (rtb_FlatEarthtoLLA1_o2 < 0.0) {
        rtb_Integrator_VelB_tmp = -1.0;
      } else {
        rtb_Integrator_VelB_tmp = (rtb_FlatEarthtoLLA1_o2 > 0.0);
      }

      rtb_FlatEarthtoLLA1_o2 = (1.5707963267948966 -
        (rtb_FlatEarthtoLLA1_o1_idx_0 - 1.5707963267948966)) *
        rtb_Integrator_VelB_tmp;
    }

    if (fabs(rtb_FlatEarthtoLLA1_o1_idx_1) > 3.1415926535897931) {
      rtb_FlatEarthtoLLA1_o1_idx_0 = rt_remd_snf(rtb_FlatEarthtoLLA1_o1_idx_1,
        6.2831853071795862);
      rtb_FlatEarthtoLLA1_o1_idx_1 = rtb_FlatEarthtoLLA1_o1_idx_0 - trunc
        (rtb_FlatEarthtoLLA1_o1_idx_0 / 3.1415926535897931) * 6.2831853071795862;
    }

    rtb_FlatEarthtoLLA1_o1_idx_0 = rtb_FlatEarthtoLLA1_o2 * 180.0 /
      3.1415926535897931;
    rtb_FlatEarthtoLLA1_o1_idx_1 = rtb_FlatEarthtoLLA1_o1_idx_1 * 180.0 /
      3.1415926535897931;
    rtb_FlatEarthtoLLA1_o2 = -(G2_CJ_Plant_Export_X.Integrator_PosE_CSTATE[2] -
      50.0);

    /* UnitConversion: '<S30>/Unit Conversion' incorporates:
     *  SignalConversion generated from: '<S23>/Selector'
     */
    /* Unit Conversion - from: deg to: rad
       Expression: output = (0.0174533*input) + (0) */
    rtb_Gain_jr = 0.017453292519943295 * rtb_FlatEarthtoLLA1_o1_idx_0;

    /* UnitConversion: '<S32>/Unit Conversion' incorporates:
     *  SignalConversion generated from: '<S23>/Selector'
     */
    /* Unit Conversion - from: deg to: rad
       Expression: output = (0.0174533*input) + (0) */
    rtb_Gain_e = 0.017453292519943295 * rtb_FlatEarthtoLLA1_o1_idx_1;

    /* Saturate: '<S2>/Saturation1' incorporates:
     *  FlatEarth2LLA: '<S2>/Flat Earth to LLA1'
     *  Integrator: '<S2>/Integrator_PosE'
     */
    if (-(G2_CJ_Plant_Export_X.Integrator_PosE_CSTATE[2] - 50.0) > 100000.0) {
      /* Selector: '<S23>/Selector' */
      rtb_Atan = 100000.0;
    } else if (-(G2_CJ_Plant_Export_X.Integrator_PosE_CSTATE[2] - 50.0) < 0.0) {
      /* Selector: '<S23>/Selector' */
      rtb_Atan = 0.0;
    } else {
      /* Selector: '<S23>/Selector' */
      rtb_Atan = -(G2_CJ_Plant_Export_X.Integrator_PosE_CSTATE[2] - 50.0);
    }

    /* End of Saturate: '<S2>/Saturation1' */

    /* S-Function (saerogravity2): '<S23>/WGS84 Gravity S-Function' incorporates:
     *  Constant: '<S23>/Julian Date'
     */

    /* S-Function Block: <S23>/WGS84 Gravity S-Function */
    {
      int_T i;
      real_T GM, opt_m2ft, deg2rad;
      real_T *phi_ptr, *height_ptr;
      boolean_T phi_wrapped = false;
      real_T *phi = (real_T *) &G2_CJ_Plant_Export_DW.WGS84GravitySFunction_phi;
      real_T *h = (real_T *) &G2_CJ_Plant_Export_DW.WGS84GravitySFunction_h;
      height_ptr = (real_T *) &rtb_Atan;
      phi_ptr = (real_T *) &rtb_Gain_jr;

      /* get unit conversion factor  */
      opt_m2ft = 1.0;
      deg2rad = 1.0;

      /* Use Earth's Atmosphere in Gravitational Const? */
      GM = ( 1.0 == 0 ) ? WGS84_GM_DEF : WGS84_GM_PRM;

      /* WGS84TAYLORSERIES */
      {
        for (i = 0; i < 1; i++ ) {
          real_T fphi, pi_2;

          /* create short variables for latitude (phi) and height (h) */
          phi[i] = phi_ptr[i] * deg2rad;
          h[i] = height_ptr[i] / opt_m2ft;
          if (phi[i] > AERO_PI || phi[i] < -AERO_PI) {
            phi[i] = fmod(phi[i]+AERO_PI, 2.0*AERO_PI) - AERO_PI;
          }

          fphi = fabs(phi[i]);
          pi_2 = AERO_PI/2.0;
          if (fphi > pi_2 ) {
            real_T sign = phi[i]/fphi;
            phi_wrapped = true;
            phi[i] = sign*(pi_2 - (fphi - pi_2));
          } else {
            phi_wrapped = false;
          }
        }

        wgs84_taylor_series(h, phi, opt_m2ft,
                            &G2_CJ_Plant_Export_B.MatrixConcatenate[2], 1);

        /* north and east components are zero */
        G2_CJ_Plant_Export_B.MatrixConcatenate[0] =
          G2_CJ_Plant_Export_DW.WGS84GravitySFunction_gamma_phi;
        G2_CJ_Plant_Export_B.MatrixConcatenate[1] =
          G2_CJ_Plant_Export_DW.WGS84GravitySFunction_gamma_phi;
      }
    }

    /* Product: '<S3>/Product1' incorporates:
     *  Constant: '<S2>/ModelParam.uavMass'
     */
    Product1[2] = 5.0 * G2_CJ_Plant_Export_B.MatrixConcatenate[2];

    /* Integrator: '<S2>/Integrator_RateB' */
    if (G2_CJ_Plant_Export_DW.Integrator_RateB_DWORK1) {
      G2_CJ_Plant_Export_X.Integrator_RateB_CSTATE[0] =
        G2_CJ_Plant_Export_ConstB.Constant3[0];
      G2_CJ_Plant_Export_X.Integrator_RateB_CSTATE[1] =
        G2_CJ_Plant_Export_ConstB.Constant3[1];
      G2_CJ_Plant_Export_X.Integrator_RateB_CSTATE[2] =
        G2_CJ_Plant_Export_ConstB.Constant3[2];
    }

    for (i = 0; i < 3; i++) {
      /* Integrator: '<S2>/Integrator_RateB' */
      Integrator_RateB[i] = G2_CJ_Plant_Export_X.Integrator_RateB_CSTATE[i];

      /* Math: '<S2>/Transpose' incorporates:
       *  Concatenate: '<S24>/Vector Concatenate'
       *  Math: '<S188>/Transpose1'
       */
      rtb_Transpose1[3 * i] = VectorConcatenate[i];
      rtb_Transpose1[3 * i + 1] = VectorConcatenate[i + 3];
      rtb_Transpose1[3 * i + 2] = VectorConcatenate[i + 6];
    }

    /* Integrator: '<S2>/Integrator_VelB' */
    if (G2_CJ_Plant_Export_DW.Integrator_VelB_DWORK1) {
      G2_CJ_Plant_Export_X.Integrator_VelB_CSTATE[0] =
        G2_CJ_Plant_Export_ConstB.Constant1[0];
      G2_CJ_Plant_Export_X.Integrator_VelB_CSTATE[1] =
        G2_CJ_Plant_Export_ConstB.Constant1[1];
      G2_CJ_Plant_Export_X.Integrator_VelB_CSTATE[2] =
        G2_CJ_Plant_Export_ConstB.Constant1[2];
    }

    rtb_Integrator_VelB[0] = G2_CJ_Plant_Export_X.Integrator_VelB_CSTATE[0];

    /* Product: '<S2>/Matrix Multiply2' */
    G2_CJ_Plant_Export_B.MatrixMultiply2[0] = 0.0;

    /* Integrator: '<S2>/Integrator_VelB' */
    rtb_Integrator_VelB[1] = G2_CJ_Plant_Export_X.Integrator_VelB_CSTATE[1];

    /* Product: '<S2>/Matrix Multiply2' */
    G2_CJ_Plant_Export_B.MatrixMultiply2[1] = 0.0;

    /* Integrator: '<S2>/Integrator_VelB' */
    rtb_Integrator_VelB[2] = G2_CJ_Plant_Export_X.Integrator_VelB_CSTATE[2];

    /* Product: '<S2>/Matrix Multiply2' incorporates:
     *  Integrator: '<S2>/Integrator_VelB'
     *  Math: '<S188>/Transpose1'
     */
    G2_CJ_Plant_Export_B.MatrixMultiply2[2] = 0.0;
    rtb_Gain_jr = G2_CJ_Plant_Export_B.MatrixMultiply2[0];
    Integrator = G2_CJ_Plant_Export_B.MatrixMultiply2[1];
    rtb_Atan = G2_CJ_Plant_Export_B.MatrixMultiply2[2];
    for (i = 0; i < 3; i++) {
      tmp_a = _mm_add_pd(_mm_mul_pd(_mm_loadu_pd(&rtb_Transpose1[3 * i]),
        _mm_set1_pd(G2_CJ_Plant_Export_X.Integrator_VelB_CSTATE[i])), _mm_set_pd
                         (Integrator, rtb_Gain_jr));
      _mm_storeu_pd(&tmp_8[0], tmp_a);
      rtb_Gain_jr = tmp_8[0];
      Integrator = tmp_8[1];
      rtb_Atan += rtb_Transpose1[3 * i + 2] *
        G2_CJ_Plant_Export_X.Integrator_VelB_CSTATE[i];
    }

    G2_CJ_Plant_Export_B.MatrixMultiply2[2] = rtb_Atan;
    G2_CJ_Plant_Export_B.MatrixMultiply2[1] = Integrator;
    G2_CJ_Plant_Export_B.MatrixMultiply2[0] = rtb_Gain_jr;

    /* Product: '<S122>/u(5)*u(6)' incorporates:
     *  Concatenate: '<S131>/Vector Concatenate'
     */
    VectorConcatenate_m[0] = z;

    /* Product: '<S125>/u(6)*u(1)*u(2)' incorporates:
     *  Product: '<S128>/u(2)*u(4)*u(6)'
     *  Product: '<S129>/u(1)*u(6)'
     */
    rtb_Gain_jr = 0.0 * z;
    rtb_Atan = rtb_Gain_jr * 0.0;

    /* Sum: '<S125>/Sum' incorporates:
     *  Concatenate: '<S131>/Vector Concatenate'
     */
    VectorConcatenate_m[1] = rtb_Atan - Sum_n;

    /* Product: '<S128>/u(1)*u(3)' */
    rtb_Atan = 0.0 * Sum_n;

    /* Sum: '<S128>/Sum' incorporates:
     *  Concatenate: '<S131>/Vector Concatenate'
     */
    VectorConcatenate_m[2] = rtb_Gain_jr + rtb_Atan;

    /* Product: '<S123>/u(3)*u(5)' incorporates:
     *  Concatenate: '<S131>/Vector Concatenate'
     */
    VectorConcatenate_m[3] = Sum_n;

    /* Sum: '<S126>/Sum' incorporates:
     *  Concatenate: '<S131>/Vector Concatenate'
     */
    VectorConcatenate_m[4] = rtb_Atan + z;

    /* Sum: '<S129>/Sum' incorporates:
     *  Concatenate: '<S131>/Vector Concatenate'
     *  Product: '<S129>/u(2)*u(3)*u(4)'
     */
    VectorConcatenate_m[5] = rtb_Atan - rtb_Gain_jr;

    /* UnaryMinus: '<S124>/Unary Minus' incorporates:
     *  Concatenate: '<S131>/Vector Concatenate'
     */
    VectorConcatenate_m[6] = -0.0;

    /* Product: '<S127>/u(1)*u(5)' incorporates:
     *  Concatenate: '<S131>/Vector Concatenate'
     */
    VectorConcatenate_m[7] = 0.0;

    /* Product: '<S130>/u(4)*u(5)' incorporates:
     *  Concatenate: '<S131>/Vector Concatenate'
     */
    VectorConcatenate_m[8] = 1.0;

    /* Sum: '<S84>/Add' */
    rtb_Integrator_VelB_tmp = z + VectorConcatenate_m[4];

    /* If: '<S34>/If' */
    rtPrevAction = G2_CJ_Plant_Export_DW.If_ActiveSubsystem;

    /* If: '<S42>/If1' incorporates:
     *  If: '<S33>/If'
     *  If: '<S34>/If'
     *  If: '<S83>/If1'
     */
    tmp = rtsiIsModeUpdateTimeStep(&G2_CJ_Plant_Export_M->solverInfo);

    /* If: '<S34>/If' incorporates:
     *  Merge: '<S34>/Merge'
     *  Sum: '<S84>/Add'
     */
    if (tmp) {
      rtAction = (int8_T)!(rtb_Integrator_VelB_tmp + 1.0 > 0.0);
      G2_CJ_Plant_Export_DW.If_ActiveSubsystem = rtAction;
    } else {
      rtAction = G2_CJ_Plant_Export_DW.If_ActiveSubsystem;
    }

    if (rtPrevAction != rtAction) {
      rtsiSetBlockStateForSolverChangedAtMajorStep
        (&G2_CJ_Plant_Export_M->solverInfo, true);
    }

    if (rtAction == 0) {
      /* Outputs for IfAction SubSystem: '<S34>/Positive Trace' incorporates:
       *  ActionPort: '<S82>/Action Port'
       */
      G2_CJ_Plant_Expor_PositiveTrace(rtb_Integrator_VelB_tmp + 1.0,
        VectorConcatenate_m, &G2_CJ_Plant_Export_B.Merge[0],
        &G2_CJ_Plant_Export_B.Merge[1]);

      /* End of Outputs for SubSystem: '<S34>/Positive Trace' */
    } else {
      /* Outputs for IfAction SubSystem: '<S34>/Negative Trace' incorporates:
       *  ActionPort: '<S81>/Action Port'
       */
      G2_CJ_Plant_Expor_NegativeTrace(G2_CJ_Plant_Export_M, VectorConcatenate_m,
        &G2_CJ_Plant_Export_B.Merge[0], &G2_CJ_Plant_Export_B.Merge[1],
        &G2_CJ_Plant_Export_B.Merge[2], &G2_CJ_Plant_Export_B.Merge[3],
        &G2_CJ_Plant_Export_B.Merge[0], &G2_CJ_Plant_Export_B.Merge[1],
        &G2_CJ_Plant_Export_B.Merge[2], &G2_CJ_Plant_Export_B.Merge[3],
        &G2_CJ_Plant_Export_B.Merge[0], &G2_CJ_Plant_Export_B.Merge[1],
        &G2_CJ_Plant_Export_B.Merge[2], &G2_CJ_Plant_Export_B.Merge[3],
        &G2_CJ_Plant_Export_DW.NegativeTrace_p);

      /* End of Outputs for SubSystem: '<S34>/Negative Trace' */
    }

    /* Product: '<S133>/Product' */
    rtb_Atan = G2_CJ_Plant_Export_B.Merge[0] * G2_CJ_Plant_Export_B.Merge[0];

    /* Sum: '<S133>/Sum' incorporates:
     *  Product: '<S133>/Product1'
     *  Product: '<S133>/Product2'
     *  Product: '<S133>/Product3'
     */
    rtb_Atan = ((G2_CJ_Plant_Export_B.Merge[1] * G2_CJ_Plant_Export_B.Merge[1] +
                 rtb_Atan) + G2_CJ_Plant_Export_B.Merge[2] *
                G2_CJ_Plant_Export_B.Merge[2]) + G2_CJ_Plant_Export_B.Merge[3] *
      G2_CJ_Plant_Export_B.Merge[3];

    /* Product: '<S37>/Divide' */
    rtb_Atan2 = G2_CJ_Plant_Export_B.Merge[0] / rtb_Atan;

    /* Sum: '<S43>/Add' */
    rtb_Integrator_VelB_tmp = (VectorConcatenate[0] + VectorConcatenate[4]) +
      VectorConcatenate[8];

    /* If: '<S33>/If' incorporates:
     *  Merge: '<S33>/Merge'
     *  Sum: '<S43>/Add'
     */
    rtPrevAction = G2_CJ_Plant_Export_DW.If_ActiveSubsystem_j;
    if (tmp) {
      rtAction = (int8_T)!(rtb_Integrator_VelB_tmp > 0.0);
      G2_CJ_Plant_Export_DW.If_ActiveSubsystem_j = rtAction;
    } else {
      rtAction = G2_CJ_Plant_Export_DW.If_ActiveSubsystem_j;
    }

    if (rtPrevAction != rtAction) {
      rtsiSetBlockStateForSolverChangedAtMajorStep
        (&G2_CJ_Plant_Export_M->solverInfo, true);
    }

    if (rtAction == 0) {
      /* Outputs for IfAction SubSystem: '<S33>/Positive Trace' incorporates:
       *  ActionPort: '<S41>/Action Port'
       */
      G2_CJ_Plant_Expor_PositiveTrace(rtb_Integrator_VelB_tmp, VectorConcatenate,
        &G2_CJ_Plant_Export_B.Merge_i[0], &G2_CJ_Plant_Export_B.Merge_i[1]);

      /* End of Outputs for SubSystem: '<S33>/Positive Trace' */
    } else {
      /* Outputs for IfAction SubSystem: '<S33>/Negative Trace' incorporates:
       *  ActionPort: '<S40>/Action Port'
       */
      G2_CJ_Plant_Expor_NegativeTrace(G2_CJ_Plant_Export_M, VectorConcatenate,
        &G2_CJ_Plant_Export_B.Merge_i[0], &G2_CJ_Plant_Export_B.Merge_i[1],
        &G2_CJ_Plant_Export_B.Merge_i[2], &G2_CJ_Plant_Export_B.Merge_i[3],
        &G2_CJ_Plant_Export_B.Merge_i[0], &G2_CJ_Plant_Export_B.Merge_i[1],
        &G2_CJ_Plant_Export_B.Merge_i[2], &G2_CJ_Plant_Export_B.Merge_i[3],
        &G2_CJ_Plant_Export_B.Merge_i[0], &G2_CJ_Plant_Export_B.Merge_i[1],
        &G2_CJ_Plant_Export_B.Merge_i[2], &G2_CJ_Plant_Export_B.Merge_i[3],
        &G2_CJ_Plant_Export_DW.NegativeTrace);

      /* End of Outputs for SubSystem: '<S33>/Negative Trace' */
    }

    /* UnaryMinus: '<S132>/Unary Minus1' incorporates:
     *  Product: '<S37>/Divide1'
     *  UnaryMinus: '<S132>/Unary Minus'
     */
    _mm_storeu_pd(&tmp_8[0], _mm_div_pd(_mm_set_pd(-G2_CJ_Plant_Export_B.Merge[2],
      -G2_CJ_Plant_Export_B.Merge[1]), _mm_set1_pd(rtb_Atan)));

    /* Product: '<S37>/Divide3' incorporates:
     *  UnaryMinus: '<S132>/Unary Minus2'
     */
    rtb_Gain_c = -G2_CJ_Plant_Export_B.Merge[3] / rtb_Atan;

    /* Product: '<S135>/Product2' */
    rtb_Atan = tmp_8[1] * G2_CJ_Plant_Export_B.Merge_i[3];

    /* Sum: '<S135>/Sum' incorporates:
     *  Product: '<S135>/Product'
     *  Product: '<S135>/Product1'
     *  Product: '<S135>/Product3'
     */
    Sum_n = ((rtb_Atan2 * G2_CJ_Plant_Export_B.Merge_i[1] + tmp_8[0] *
              G2_CJ_Plant_Export_B.Merge_i[0]) + rtb_Atan) - rtb_Gain_c *
      G2_CJ_Plant_Export_B.Merge_i[2];

    /* Product: '<S136>/Product2' */
    rtb_Atan = G2_CJ_Plant_Export_B.Merge_i[0] * tmp_8[1];
    tmp_1 = (rtmIsMajorTimeStep(G2_CJ_Plant_Export_M) &&
             G2_CJ_Plant_Export_M->Timing.TaskCounters.TID[1] == 0);
    if (tmp_1) {
      /* MATLAB Function: '<S3>/MATLAB Function' incorporates:
       *  Inport: '<Root>/terrain'
       *  Product: '<S136>/Product'
       *  Product: '<S136>/Product1'
       *  Product: '<S136>/Product3'
       *  Product: '<S137>/Product'
       *  Product: '<S137>/Product1'
       *  Product: '<S137>/Product2'
       *  Product: '<S137>/Product3'
       *  SignalConversion generated from: '<S36>/ SFunction '
       *  Sum: '<S136>/Sum'
       *  Sum: '<S137>/Sum'
       */
      z = rtb_PosGPS_vec_idx_2 - G2_CJ_Plant_Export_U.terrain[0];
      if ((z < -0.3) && (G2_CJ_Plant_Export_B.MatrixMultiply2[2] < -0.1) &&
          (G2_CJ_Plant_Export_DW.takeoffFlag < 0.5)) {
        G2_CJ_Plant_Export_DW.takeoffFlag = 1;
        G2_CJ_Plant_Export_DW.landFlag = 0;
      }

      if ((z > -0.05) && (G2_CJ_Plant_Export_B.MatrixMultiply2[2] > 0.1) &&
          (G2_CJ_Plant_Export_DW.landFlag < 0.5)) {
        G2_CJ_Plant_Export_DW.landFlag = 1;
        G2_CJ_Plant_Export_DW.takeoffFlag = 0;
      }

      G2_CJ_Plant_Export_B.F1[0] = 0.0;
      G2_CJ_Plant_Export_B.M1[0] = 0.0;
      G2_CJ_Plant_Export_B.F1[1] = 0.0;
      G2_CJ_Plant_Export_B.M1[1] = 0.0;
      G2_CJ_Plant_Export_B.F1[2] = 0.0;
      G2_CJ_Plant_Export_B.M1[2] = 0.0;
      if (z >= 0.0) {
        if (z < 0.01) {
          G2_CJ_Plant_Export_B.F1[2] = (-Product1[2] - 200.0 * z) - 200.0 *
            G2_CJ_Plant_Export_B.MatrixMultiply2[2];
        } else if (z < 0.03) {
          G2_CJ_Plant_Export_B.F1[2] = (-Product1[2] - 500.0 * z) - 500.0 *
            G2_CJ_Plant_Export_B.MatrixMultiply2[2];
        } else {
          G2_CJ_Plant_Export_B.F1[2] = (-Product1[2] - 1000.0 * z) - 1000.0 *
            G2_CJ_Plant_Export_B.MatrixMultiply2[2];
        }

        tmp_a = _mm_mul_pd(_mm_set1_pd(-50.0), _mm_loadu_pd
                           (&G2_CJ_Plant_Export_B.MatrixMultiply2[0]));
        _mm_storeu_pd(&G2_CJ_Plant_Export_B.F1[0], tmp_a);
        z = fabs(Product1[2]);
        G2_CJ_Plant_Export_B.M1[0] = (-20.0 * Sum_n - 5.0 * Integrator_RateB[0])
          * z * 0.0333;
        G2_CJ_Plant_Export_B.M1[1] = ((((rtb_Atan2 *
          G2_CJ_Plant_Export_B.Merge_i[2] - tmp_8[0] *
          G2_CJ_Plant_Export_B.Merge_i[3]) + rtb_Atan) + rtb_Gain_c *
          G2_CJ_Plant_Export_B.Merge_i[1]) * -20.0 - 5.0 * Integrator_RateB[1]) *
          z * 0.0333;
        G2_CJ_Plant_Export_B.M1[2] = ((((rtb_Atan2 *
          G2_CJ_Plant_Export_B.Merge_i[3] + tmp_8[0] *
          G2_CJ_Plant_Export_B.Merge_i[2]) - tmp_8[1] *
          G2_CJ_Plant_Export_B.Merge_i[1]) + rtb_Gain_c *
          G2_CJ_Plant_Export_B.Merge_i[0]) * -20.0 - 5.0 * Integrator_RateB[2]) *
          z * 0.0333;
      }

      /* End of MATLAB Function: '<S3>/MATLAB Function' */
    }

    /* Product: '<S191>/Element Product' incorporates:
     *  Constant: '<S182>/Constant'
     */
    rtb_startup_delay_throttle = 0.0 * Integrator_RateB[2];
    rtb_Gain_jr = Integrator_RateB[1] * 0.0;

    /* Sum: '<S182>/Add' incorporates:
     *  Product: '<S191>/Element Product'
     *  Sum: '<S191>/Sum'
     */
    rtb_F_b_N[0] = (rtb_Gain_jr - rtb_startup_delay_throttle) +
      rtb_Integrator_VelB[0];

    /* Product: '<S191>/Element Product' incorporates:
     *  Constant: '<S182>/Constant'
     */
    rtb_Integrator_VelB_tmp = Integrator_RateB[0] * 0.0;

    /* Sum: '<S182>/Add' incorporates:
     *  Product: '<S191>/Element Product'
     *  Sum: '<S191>/Sum'
     */
    rtb_F_b_N[1] = (rtb_startup_delay_throttle - rtb_Integrator_VelB_tmp) +
      rtb_Integrator_VelB[1];
    rtb_F_b_N[2] = (rtb_Integrator_VelB_tmp - rtb_Gain_jr) +
      rtb_Integrator_VelB[2];

    /* Product: '<S182>/Matrix Multiply' incorporates:
     *  Concatenate: '<S199>/Vector Concatenate'
     */
    rtb_MatrixMultiply3_0 = 0.0;
    rtb_MatrixMultiply3_1 = 0.0;
    rtb_MatrixMultiply3_2 = 0.0;
    for (i = 0; i < 3; i++) {
      _mm_storeu_pd(&tmp_8[0], _mm_add_pd(_mm_mul_pd(_mm_loadu_pd
        (&G2_CJ_Plant_Export_ConstB.VectorConcatenate[3 * i]), _mm_set1_pd
        (rtb_F_b_N[i])), _mm_set_pd(rtb_MatrixMultiply3_1, rtb_MatrixMultiply3_0)));
      rtb_MatrixMultiply3_0 = tmp_8[0];
      rtb_MatrixMultiply3_1 = tmp_8[1];
      rtb_MatrixMultiply3_2 += G2_CJ_Plant_Export_ConstB.VectorConcatenate[3 * i
        + 2] * rtb_F_b_N[i];
    }

    /* Math: '<S198>/Square' incorporates:
     *  Math: '<S197>/Square2'
     *  Product: '<S182>/Matrix Multiply'
     */
    rtb_Integrator_VelB_tmp = rtb_MatrixMultiply3_0 * rtb_MatrixMultiply3_0;

    /* Math: '<S198>/Square1' incorporates:
     *  Math: '<S197>/Square'
     *  Product: '<S182>/Matrix Multiply'
     */
    rtb_Gain_hf = rtb_MatrixMultiply3_2 * rtb_MatrixMultiply3_2;

    /* Trigonometry: '<S198>/Atan' incorporates:
     *  Gain: '<S193>/Gain'
     *  Gain: '<S194>/Gain'
     *  Math: '<S198>/Square'
     *  Math: '<S198>/Square1'
     *  Product: '<S182>/Matrix Multiply'
     *  Sqrt: '<S198>/Sqrt'
     *  Sum: '<S198>/Add'
     *  Trigonometry: '<S196>/Atan2'
     */
    _mm_storeu_pd(&tmp_8[0], _mm_mul_pd(_mm_set_pd(rt_atan2d_snf
      (rtb_MatrixMultiply3_1, sqrt(rtb_Integrator_VelB_tmp + rtb_Gain_hf)),
      57.295779513082323), _mm_set_pd(57.295779513082323, rt_atan2d_snf
      (rtb_MatrixMultiply3_2, rtb_MatrixMultiply3_0))));

    /* Gain: '<S194>/Gain' */
    rtb_Gain_c = tmp_8[0];

    /* Gain: '<S193>/Gain' */
    rtb_Gain_j0 = tmp_8[1];

    /* SignalConversion generated from: '<S220>/sincos' incorporates:
     *  Gain: '<S217>/Gain1'
     *  Gain: '<S218>/Gain1'
     */
    z = 0.017453292519943295 * tmp_8[0];
    Sum_n = 0.017453292519943295 * tmp_8[1];

    /* Trigonometry: '<S220>/sincos' */
    rtb_sincos_o2_idx_0 = cos(z);
    rtb_sincos_o1_0 = sin(z);
    rtb_sincos_o2_idx_1 = cos(Sum_n);
    rtb_sincos_o1_1 = sin(Sum_n);

    /* Product: '<S222>/u(3)*u(4)' incorporates:
     *  Product: '<S203>/u(3)*u(4)'
     */
    rtb_Transpose1_tmp = rtb_sincos_o2_idx_0 * rtb_sincos_o2_idx_1;
    rtb_Transpose1[0] = rtb_Transpose1_tmp;

    /* UnaryMinus: '<S225>/Unary Minus' incorporates:
     *  Product: '<S225>/u(2)*u(3)'
     *  Trigonometry: '<S220>/sincos'
     *  UnaryMinus: '<S206>/Unary Minus'
     */
    rtb_Transpose1_tmp_0 = -(rtb_sincos_o2_idx_0 * rtb_sincos_o1_1);
    rtb_Transpose1[1] = rtb_Transpose1_tmp_0;

    /* UnaryMinus: '<S228>/Unary Minus' incorporates:
     *  Trigonometry: '<S220>/sincos'
     */
    rtb_Transpose1[2] = -rtb_sincos_o1_0;

    /* SignalConversion generated from: '<S231>/Vector Concatenate' incorporates:
     *  Trigonometry: '<S220>/sincos'
     */
    rtb_Transpose1[3] = rtb_sincos_o1_1;

    /* SignalConversion generated from: '<S231>/Vector Concatenate' */
    rtb_Transpose1[4] = rtb_sincos_o2_idx_1;

    /* SignalConversion generated from: '<S231>/Vector Concatenate' incorporates:
     *  Constant: '<S229>/Constant'
     */
    rtb_Transpose1[5] = 0.0;

    /* Product: '<S224>/u(1)*u(4)' incorporates:
     *  Product: '<S205>/u(1)*u(4)'
     *  Trigonometry: '<S220>/sincos'
     */
    rtb_Transpose1_tmp_1 = rtb_sincos_o1_0 * rtb_sincos_o2_idx_1;
    rtb_Transpose1[6] = rtb_Transpose1_tmp_1;

    /* UnaryMinus: '<S227>/Unary Minus' incorporates:
     *  Product: '<S227>/u(1)*u(2)'
     *  Trigonometry: '<S220>/sincos'
     *  UnaryMinus: '<S208>/Unary Minus'
     */
    rtb_Transpose1_tmp_2 = -(rtb_sincos_o1_0 * rtb_sincos_o1_1);
    rtb_Transpose1[7] = rtb_Transpose1_tmp_2;

    /* SignalConversion generated from: '<S231>/Vector Concatenate' */
    rtb_Transpose1[8] = rtb_sincos_o2_idx_0;

    /* UnaryMinus: '<S2>/Unary Minus' */
    G2_CJ_Plant_Export_B.UnaryMinus = -rtb_PosGPS_vec_idx_2;

    /* S-Function (saeroatmos): '<S138>/S-Function' */
    {
      /* S-Function Block: <S138>/S-Function */
      real_T *temp_table = (real_T *)
        &G2_CJ_Plant_Export_DW.SFunction_temp_table[0];
      real_T *pres_table = (real_T *)
        &G2_CJ_Plant_Export_DW.SFunction_pres_table[0];

      /* COESA */
      CalcAtmosCOESA( &G2_CJ_Plant_Export_B.UnaryMinus,
                     &G2_CJ_Plant_Export_B.SFunction_o1,
                     &G2_CJ_Plant_Export_B.SFunction_o3,
                     &G2_CJ_Plant_Export_B.SFunction_o4,
                     &G2_CJ_Plant_Export_B.SFunction_o2, temp_table, pres_table,
                     1);
    }

    /* Sqrt: '<S197>/Sqrt' incorporates:
     *  Math: '<S197>/Square1'
     *  Product: '<S182>/Matrix Multiply'
     *  Sum: '<S197>/Add'
     */
    rtb_Sqrt = sqrt((rtb_MatrixMultiply3_1 * rtb_MatrixMultiply3_1 +
                     rtb_Integrator_VelB_tmp) + rtb_Gain_hf);

    /* Lookup_n-D: '<S176>/CY delta' incorporates:
     *  Sqrt: '<S20>/Sqrt'
     */
    bpIndices[0U] = plook_binca(tmp_8[0], G2_CJ_Plant_Export_ConstP.pooled29,
      12U, &rtb_Integrator_VelB_tmp);
    rtb_MatrixMultiply3[0U] = rtb_Integrator_VelB_tmp;
    bpIndices[1U] = plook_binca(tmp_8[1], G2_CJ_Plant_Export_ConstP.pooled30,
      10U, &rtb_Integrator_VelB_tmp);
    rtb_MatrixMultiply3[1U] = rtb_Integrator_VelB_tmp;
    bpIndices[2U] = plook_binca(rtb_Sqrt, G2_CJ_Plant_Export_ConstP.pooled31, 4U,
      &rtb_Integrator_VelB_tmp);
    rtb_MatrixMultiply3[2U] = rtb_Integrator_VelB_tmp;

    /* SignalConversion generated from: '<S188>/Matrix Multiply' incorporates:
     *  Constant: '<S180>/Constant'
     *  Constant: '<S185>/Constant'
     *  Constant: '<S186>/Constant'
     *  Gain: '<S189>/Gain'
     *  Gain: '<S213>/Gain'
     *  Gain: '<S214>/Gain'
     *  Lookup_n-D: '<S174>/CD base'
     *  Lookup_n-D: '<S174>/CD delta'
     *  Lookup_n-D: '<S175>/CL base'
     *  Lookup_n-D: '<S175>/CL delta'
     *  Lookup_n-D: '<S176>/CY delta'
     *  Product: '<S180>/Product'
     *  Product: '<S185>/Product'
     *  Product: '<S186>/Product'
     *  Product: '<S189>/Product'
     *  Product: '<S213>/Product'
     *  Product: '<S214>/Product'
     *  Sum: '<S174>/Add'
     *  Sum: '<S175>/Add'
     *  UnaryMinus: '<S172>/Unary Minus1'
     *  UnaryMinus: '<S172>/Unary Minus2'
     */
    rtb_Gain_hf = -(G2_CJ_Plant_Export_B.SFunction_o4 * rtb_Sqrt * rtb_Sqrt *
                    0.5 * 0.092 * (look1_binlcapw(tmp_8[0],
      G2_CJ_Plant_Export_ConstP.pooled29,
      G2_CJ_Plant_Export_ConstP.CDbase_tableData, 12U) + look2_binlcapw(tmp_8[0],
      tmp_8[1], G2_CJ_Plant_Export_ConstP.pooled29,
      G2_CJ_Plant_Export_ConstP.pooled30,
      G2_CJ_Plant_Export_ConstP.CDdelta_tableData,
      G2_CJ_Plant_Export_ConstP.pooled47, 13U)));
    tmp_3 = G2_CJ_Plant_Export_B.SFunction_o4 * rtb_Sqrt * rtb_Sqrt * 0.5 *
      0.092 * intrp3d_la_pw(bpIndices, rtb_MatrixMultiply3,
      G2_CJ_Plant_Export_ConstP.CYdelta_tableData,
      G2_CJ_Plant_Export_ConstP.pooled49, G2_CJ_Plant_Export_ConstP.pooled48);
    rtb_Integrator_VelB_tmp = -(G2_CJ_Plant_Export_B.SFunction_o4 * rtb_Sqrt *
      rtb_Sqrt * 0.5 * 0.092 * (look1_binlcapw(tmp_8[0],
      G2_CJ_Plant_Export_ConstP.pooled29,
      G2_CJ_Plant_Export_ConstP.CLbase_tableData, 12U) + look2_binlcapw(tmp_8[0],
      tmp_8[1], G2_CJ_Plant_Export_ConstP.pooled29,
      G2_CJ_Plant_Export_ConstP.pooled30,
      G2_CJ_Plant_Export_ConstP.CLdelta_tableData,
      G2_CJ_Plant_Export_ConstP.pooled47, 13U)));

    /* Product: '<S188>/Matrix Multiply2' */
    rtb_MatrixMultiply3_0 = 0.0;
    rtb_MatrixMultiply3_1 = 0.0;
    rtb_MatrixMultiply3_2 = 0.0;
    for (i = 0; i < 3; i++) {
      /* Product: '<S188>/Matrix Multiply' incorporates:
       *  Concatenate: '<S212>/Vector Concatenate'
       *  Math: '<S188>/Transpose1'
       *  Product: '<S188>/Matrix Multiply2'
       */
      rtb_MatrixMultiply2_tmp_0 = 3 * i + 2;
      rtb_MatrixMultiply2[i] = (rtb_Transpose1[3 * i + 1] * tmp_3 +
        rtb_Transpose1[3 * i] * rtb_Gain_hf) +
        rtb_Transpose1[rtb_MatrixMultiply2_tmp_0] * rtb_Integrator_VelB_tmp;

      /* Math: '<S188>/Transpose' incorporates:
       *  Product: '<S188>/Matrix Multiply2'
       */
      _mm_storeu_pd(&tmp_8[0], _mm_add_pd(_mm_mul_pd(_mm_loadu_pd
        (&G2_CJ_Plant_Export_ConstB.Transpose[3 * i]), _mm_set1_pd
        (rtb_MatrixMultiply2[i])), _mm_set_pd(rtb_MatrixMultiply3_1,
        rtb_MatrixMultiply3_0)));

      /* Product: '<S188>/Matrix Multiply2' incorporates:
       *  Math: '<S188>/Transpose'
       */
      rtb_MatrixMultiply3_0 = tmp_8[0];
      rtb_MatrixMultiply3_1 = tmp_8[1];
      rtb_MatrixMultiply3_2 +=
        G2_CJ_Plant_Export_ConstB.Transpose[rtb_MatrixMultiply2_tmp_0] *
        rtb_MatrixMultiply2[i];
    }

    /* Product: '<S188>/Matrix Multiply2' */
    rtb_MatrixMultiply3[2] = rtb_MatrixMultiply3_2;
    rtb_MatrixMultiply3[1] = rtb_MatrixMultiply3_1;
    rtb_MatrixMultiply3[0] = rtb_MatrixMultiply3_0;

    /* Integrator: '<S152>/Integrator' */
    Integrator = G2_CJ_Plant_Export_X.Integrator_CSTATE;
    tmp_0 = (rtmIsMajorTimeStep(G2_CJ_Plant_Export_M) &&
             G2_CJ_Plant_Export_M->Timing.TaskCounters.TID[2] == 0);
    if (tmp_0) {
      /* MATLAB Function: '<S144>/Cold Start & Closed-loop Sync1' incorporates:
       *  Clock: '<S144>/Clock1'
       *  Inport: '<Root>/motor1'
       *  Integrator: '<S152>/Integrator'
       */
      G2_CJ__ColdStartClosedloopSync1(G2_CJ_Plant_Export_X.Integrator_CSTATE,
        G2_CJ_Plant_Export_U.pwm1, G2_CJ_Plant_Export_M->Timing.t[0],
        &rtb_Gain_hf, &G2_CJ_Plant_Export_DW.sf_ColdStartClosedloopSync1);

      /* Switch: '<S144>/Switch' */
      rtb_Switch = rtb_Gain_hf;

      /* Gain: '<S243>/Gain' incorporates:
       *  Switch: '<S144>/Switch'
       */
      rtb_Switch_k = 0.016666666666666666 * rtb_Gain_hf;

      /* Math: '<S243>/Square' */
      G2_CJ_Plant_Export_B.Square = rtb_Switch_k * rtb_Switch_k;
    }

    /* Product: '<S251>/Element Product' incorporates:
     *  Constant: '<S242>/Constant'
     *  Product: '<S297>/Element Product'
     */
    rtb_Gain_e = Integrator_RateB[1] * 0.09095;

    /* Sum: '<S242>/Add' incorporates:
     *  Constant: '<S242>/Constant'
     *  Product: '<S251>/Element Product'
     *  Sum: '<S251>/Sum'
     *  Sum: '<S265>/Add'
     */
    rtb_startup_delay_throttle = (rtb_Gain_e - 0.208151023177884 *
      Integrator_RateB[2]) + rtb_Integrator_VelB[0];
    rtb_F_b_N[0] = rtb_startup_delay_throttle;

    /* Product: '<S251>/Element Product' incorporates:
     *  Constant: '<S242>/Constant'
     *  Product: '<S274>/Element Product'
     */
    rtb_Gain_jr = Integrator_RateB[0] * 0.09095;

    /* Sum: '<S242>/Add' incorporates:
     *  Constant: '<S242>/Constant'
     *  Product: '<S251>/Element Product'
     *  Sum: '<S251>/Sum'
     *  Sum: '<S311>/Add'
     */
    rtb_Integrator_VelB_tmp = (0.2087025664672095 * Integrator_RateB[2] -
      rtb_Gain_jr) + rtb_Integrator_VelB[1];
    rtb_F_b_N[1] = rtb_Integrator_VelB_tmp;

    /* Product: '<S251>/Element Product' incorporates:
     *  Constant: '<S242>/Constant'
     *  Product: '<S274>/Element Product'
     *  Product: '<S320>/Element Product'
     */
    tmp_3 = Integrator_RateB[0] * 0.208151023177884;
    rtb_Integrator_VelB_tmp_0 = 0.2087025664672095 * Integrator_RateB[1];

    /* Sum: '<S242>/Add' incorporates:
     *  Product: '<S251>/Element Product'
     *  Sum: '<S251>/Sum'
     */
    rtb_F_b_N[2] = (tmp_3 - rtb_Integrator_VelB_tmp_0) + rtb_Integrator_VelB[2];

    /* Product: '<S242>/Matrix Multiply' incorporates:
     *  Concatenate: '<S259>/Vector Concatenate'
     */
    rtb_MatrixMultiply2_0 = 0.0;
    rtb_MatrixMultiply2_1 = 0.0;
    rtb_MatrixMultiply2_2 = 0.0;
    for (i = 0; i < 3; i++) {
      _mm_storeu_pd(&tmp_8[0], _mm_add_pd(_mm_mul_pd(_mm_loadu_pd
        (&G2_CJ_Plant_Export_ConstB.VectorConcatenate_e[3 * i]), _mm_set1_pd
        (rtb_F_b_N[i])), _mm_set_pd(rtb_MatrixMultiply2_1, rtb_MatrixMultiply2_0)));
      rtb_MatrixMultiply2_0 = tmp_8[0];
      rtb_MatrixMultiply2_1 = tmp_8[1];
      rtb_MatrixMultiply2_2 += G2_CJ_Plant_Export_ConstB.VectorConcatenate_e[3 *
        i + 2] * rtb_F_b_N[i];
    }

    /* Math: '<S257>/Square' incorporates:
     *  Product: '<S242>/Matrix Multiply'
     */
    rtb_Atan = rtb_MatrixMultiply2_2 * rtb_MatrixMultiply2_2;

    /* Sqrt: '<S257>/Sqrt' incorporates:
     *  Math: '<S257>/Square1'
     *  Math: '<S257>/Square2'
     *  Product: '<S242>/Matrix Multiply'
     *  Sum: '<S257>/Add'
     */
    rtb_Divide1 = sqrt((rtb_MatrixMultiply2_0 * rtb_MatrixMultiply2_0 +
                        rtb_MatrixMultiply2_1 * rtb_MatrixMultiply2_1) +
                       rtb_Atan);
    if (tmp_0) {
      /* Gain: '<S233>/Gain' */
      rtb_Switch_k = 0.016666666666666666 * rtb_Switch;

      /* MinMax: '<S233>/MinMax' incorporates:
       *  Constant: '<S233>/Constant5'
       */
      G2_CJ_Plant_Export_B.MinMax = fmax(rtb_Switch_k, 1.0E-6);
    }

    /* Product: '<S233>/Product' incorporates:
     *  Constant: '<S233>/Constant'
     *  Constant: '<S237>/Constant'
     *  Gain: '<S238>/Gain1'
     *  Gain: '<S254>/Gain'
     *  Product: '<S233>/Divide'
     *  Product: '<S233>/Product1'
     *  Product: '<S242>/Matrix Multiply'
     *  RelationalOperator: '<S237>/Compare'
     *  Trigonometry: '<S233>/Sin'
     *  Trigonometry: '<S256>/Atan2'
     */
    rtb_Atan2 = rtb_Divide1 / 0.381 / G2_CJ_Plant_Export_B.MinMax * (real_T)
      (rtb_Divide1 > 0.0) * sin(57.295779513082323 * rt_atan2d_snf
      (rtb_MatrixMultiply2_2, rtb_MatrixMultiply2_0) * 0.017453292519943295);

    /* SignalConversion generated from: '<S239>/Matrix Multiply2' incorporates:
     *  Constant: '<S233>/Constant1'
     *  Constant: '<S233>/Constant2'
     *  Lookup_n-D: '<S240>/1-D Lookup Table'
     *  Product: '<S243>/Product'
     *  Trigonometry: '<S19>/Atan2'
     */
    rtb_F_b_N[0] = 0.0;
    rtb_F_b_N[1] = 0.0;
    rtb_F_b_N[2] = G2_CJ_Plant_Export_B.SFunction_o4 *
      G2_CJ_Plant_Export_B.Square * G2_CJ_Plant_Export_ConstB.Square2_b *
      look1_binlcapw(rtb_Atan2, G2_CJ_Plant_Export_ConstP.pooled34,
                     G2_CJ_Plant_Export_ConstP.pooled33, 49U);

    /* Product: '<S239>/Matrix Multiply2' incorporates:
     *  Math: '<S239>/Transpose'
     */
    rtb_MatrixMultiply2_0 = 0.0;
    rtb_MatrixMultiply2_1 = 0.0;
    rtb_MatrixMultiply2_2 = 0.0;
    for (i = 0; i < 3; i++) {
      _mm_storeu_pd(&tmp_8[0], _mm_add_pd(_mm_mul_pd(_mm_loadu_pd
        (&G2_CJ_Plant_Export_ConstB.Transpose_e[3 * i]), _mm_set1_pd(rtb_F_b_N[i])),
        _mm_set_pd(rtb_MatrixMultiply2_1, rtb_MatrixMultiply2_0)));
      rtb_MatrixMultiply2_0 = tmp_8[0];
      rtb_MatrixMultiply2_1 = tmp_8[1];
      rtb_MatrixMultiply2_2 += G2_CJ_Plant_Export_ConstB.Transpose_e[3 * i + 2] *
        rtb_F_b_N[i];
    }

    rtb_MatrixMultiply2[2] = rtb_MatrixMultiply2_2;
    rtb_MatrixMultiply2[1] = rtb_MatrixMultiply2_1;
    rtb_MatrixMultiply2[0] = rtb_MatrixMultiply2_0;

    /* Integrator: '<S158>/Integrator' */
    z = G2_CJ_Plant_Export_X.Integrator_CSTATE_c;
    if (tmp_0) {
      /* MATLAB Function: '<S145>/Cold Start & Closed-loop Sync1' incorporates:
       *  Clock: '<S145>/Clock1'
       *  Inport: '<Root>/motor2'
       *  Integrator: '<S158>/Integrator'
       */
      G2_CJ__ColdStartClosedloopSync1(G2_CJ_Plant_Export_X.Integrator_CSTATE_c,
        G2_CJ_Plant_Export_U.pwm2, G2_CJ_Plant_Export_M->Timing.t[0],
        &rtb_Gain_hf, &G2_CJ_Plant_Export_DW.sf_ColdStartClosedloopSync1_f);

      /* Switch: '<S145>/Switch' */
      rtb_Switch_k = rtb_Gain_hf;

      /* Gain: '<S266>/Gain' incorporates:
       *  Switch: '<S145>/Switch'
       */
      rtb_Switch_fw = 0.016666666666666666 * rtb_Gain_hf;

      /* Math: '<S266>/Square' */
      G2_CJ_Plant_Export_B.Square_l = rtb_Switch_fw * rtb_Switch_fw;
    }

    /* Sum: '<S265>/Add' incorporates:
     *  Constant: '<S265>/Constant'
     *  Product: '<S274>/Element Product'
     *  Sum: '<S274>/Sum'
     *  Sum: '<S288>/Add'
     */
    rtb_F_b_N[0] = rtb_startup_delay_throttle;
    rtb_startup_delay_throttle = (-0.20849043443285356 * Integrator_RateB[2] -
      rtb_Gain_jr) + rtb_Integrator_VelB[1];
    rtb_F_b_N[1] = rtb_startup_delay_throttle;

    /* Product: '<S274>/Element Product' incorporates:
     *  Constant: '<S265>/Constant'
     *  Product: '<S297>/Element Product'
     */
    rtb_Gain_jr = -0.20849043443285356 * Integrator_RateB[1];

    /* Sum: '<S265>/Add' incorporates:
     *  Product: '<S274>/Element Product'
     *  Sum: '<S274>/Sum'
     */
    rtb_F_b_N[2] = (tmp_3 - rtb_Gain_jr) + rtb_Integrator_VelB[2];

    /* Product: '<S265>/Matrix Multiply' incorporates:
     *  Concatenate: '<S282>/Vector Concatenate'
     */
    Product1_0 = 0.0;
    Product1_1 = 0.0;
    Product1_2 = 0.0;
    for (i = 0; i < 3; i++) {
      _mm_storeu_pd(&tmp_8[0], _mm_add_pd(_mm_mul_pd(_mm_loadu_pd
        (&G2_CJ_Plant_Export_ConstB.VectorConcatenate_eg[3 * i]), _mm_set1_pd
        (rtb_F_b_N[i])), _mm_set_pd(Product1_1, Product1_0)));
      Product1_0 = tmp_8[0];
      Product1_1 = tmp_8[1];
      Product1_2 += G2_CJ_Plant_Export_ConstB.VectorConcatenate_eg[3 * i + 2] *
        rtb_F_b_N[i];
    }

    /* Math: '<S280>/Square1' incorporates:
     *  Product: '<S265>/Matrix Multiply'
     */
    rtb_Atan = Product1_1 * Product1_1;

    /* Sqrt: '<S280>/Sqrt' incorporates:
     *  Math: '<S280>/Square'
     *  Math: '<S280>/Square2'
     *  Product: '<S265>/Matrix Multiply'
     *  Sum: '<S280>/Add'
     */
    rtb_Divide1 = sqrt((Product1_0 * Product1_0 + rtb_Atan) + Product1_2 *
                       Product1_2);
    if (tmp_0) {
      /* Gain: '<S234>/Gain' */
      rtb_Switch_fw = 0.016666666666666666 * rtb_Switch_k;

      /* MinMax: '<S234>/MinMax' incorporates:
       *  Constant: '<S234>/Constant5'
       */
      G2_CJ_Plant_Export_B.MinMax_h = fmax(rtb_Switch_fw, 1.0E-6);
    }

    /* Product: '<S234>/Product1' incorporates:
     *  Constant: '<S234>/Constant'
     *  Constant: '<S260>/Constant'
     *  Product: '<S234>/Divide'
     *  RelationalOperator: '<S260>/Compare'
     */
    rtb_Atan = rtb_Divide1 / 0.381 / G2_CJ_Plant_Export_B.MinMax_h * (real_T)
      (rtb_Divide1 > 0.0);

    /* Product: '<S234>/Product' incorporates:
     *  Gain: '<S261>/Gain1'
     *  Gain: '<S277>/Gain'
     *  Product: '<S265>/Matrix Multiply'
     *  Trigonometry: '<S234>/Sin'
     *  Trigonometry: '<S279>/Atan2'
     */
    rtb_Atan *= sin(57.295779513082323 * rt_atan2d_snf(Product1_2, Product1_0) *
                    0.017453292519943295);

    /* SignalConversion generated from: '<S262>/Matrix Multiply2' incorporates:
     *  Constant: '<S234>/Constant1'
     *  Constant: '<S234>/Constant2'
     *  Lookup_n-D: '<S263>/1-D Lookup Table'
     *  Product: '<S266>/Product'
     *  Trigonometry: '<S21>/Atan'
     */
    rtb_F_b_N[0] = 0.0;
    rtb_F_b_N[1] = 0.0;
    rtb_F_b_N[2] = G2_CJ_Plant_Export_B.SFunction_o4 *
      G2_CJ_Plant_Export_B.Square_l * G2_CJ_Plant_Export_ConstB.Square2_bd *
      look1_binlcapw(rtb_Atan, G2_CJ_Plant_Export_ConstP.pooled34,
                     G2_CJ_Plant_Export_ConstP.pooled33, 49U);

    /* Product: '<S262>/Matrix Multiply2' incorporates:
     *  Math: '<S262>/Transpose'
     */
    rtb_MatrixMultiply1_g = 0.0;
    rtb_MatrixMultiply1_g_0 = 0.0;
    rtb_MatrixMultiply1_g_1 = 0.0;
    for (i = 0; i < 3; i++) {
      _mm_storeu_pd(&tmp_8[0], _mm_add_pd(_mm_mul_pd(_mm_loadu_pd
        (&G2_CJ_Plant_Export_ConstB.Transpose_n[3 * i]), _mm_set1_pd(rtb_F_b_N[i])),
        _mm_set_pd(rtb_MatrixMultiply1_g_0, rtb_MatrixMultiply1_g)));
      rtb_MatrixMultiply1_g = tmp_8[0];
      rtb_MatrixMultiply1_g_0 = tmp_8[1];
      rtb_MatrixMultiply1_g_1 += G2_CJ_Plant_Export_ConstB.Transpose_n[3 * i + 2]
        * rtb_F_b_N[i];
    }

    rtb_MatrixMultiply1_h[2] = rtb_MatrixMultiply1_g_1;
    rtb_MatrixMultiply1_h[1] = rtb_MatrixMultiply1_g_0;
    rtb_MatrixMultiply1_h[0] = rtb_MatrixMultiply1_g;

    /* Integrator: '<S164>/Integrator' */
    Sum_n = G2_CJ_Plant_Export_X.Integrator_CSTATE_b;
    if (tmp_0) {
      /* MATLAB Function: '<S146>/Cold Start & Closed-loop Sync1' incorporates:
       *  Clock: '<S146>/Clock1'
       *  Inport: '<Root>/motor3'
       *  Integrator: '<S164>/Integrator'
       */
      G2_CJ__ColdStartClosedloopSync1(G2_CJ_Plant_Export_X.Integrator_CSTATE_b,
        G2_CJ_Plant_Export_U.pwm3, G2_CJ_Plant_Export_M->Timing.t[0],
        &rtb_Gain_hf, &G2_CJ_Plant_Export_DW.sf_ColdStartClosedloopSync1_i);

      /* Switch: '<S146>/Switch' */
      rtb_Switch_fw = rtb_Gain_hf;

      /* Gain: '<S289>/Gain' incorporates:
       *  Switch: '<S146>/Switch'
       */
      rtb_Switch_g = 0.016666666666666666 * rtb_Gain_hf;

      /* Math: '<S289>/Square' */
      G2_CJ_Plant_Export_B.Square_lv = rtb_Switch_g * rtb_Switch_g;
    }

    /* Sum: '<S288>/Add' incorporates:
     *  Constant: '<S288>/Constant'
     *  Product: '<S297>/Element Product'
     *  Sum: '<S297>/Sum'
     *  Sum: '<S311>/Add'
     */
    tmp_3 = (rtb_Gain_e - -0.20904197772217906 * Integrator_RateB[2]) +
      rtb_Integrator_VelB[0];
    rtb_F_b_N[0] = tmp_3;
    rtb_F_b_N[1] = rtb_startup_delay_throttle;

    /* Product: '<S297>/Element Product' incorporates:
     *  Constant: '<S288>/Constant'
     *  Product: '<S320>/Element Product'
     */
    rtb_startup_delay_throttle = Integrator_RateB[0] * -0.20904197772217906;

    /* Sum: '<S288>/Add' incorporates:
     *  Product: '<S297>/Element Product'
     *  Sum: '<S297>/Sum'
     */
    rtb_F_b_N[2] = (rtb_startup_delay_throttle - rtb_Gain_jr) +
      rtb_Integrator_VelB[2];

    /* Product: '<S288>/Matrix Multiply' incorporates:
     *  Concatenate: '<S305>/Vector Concatenate'
     */
    rtb_Add2_0 = 0.0;
    rtb_Divide1 = 0.0;
    rtb_Add2_1 = 0.0;
    for (i = 0; i < 3; i++) {
      _mm_storeu_pd(&tmp_8[0], _mm_add_pd(_mm_mul_pd(_mm_loadu_pd
        (&G2_CJ_Plant_Export_ConstB.VectorConcatenate_f[3 * i]), _mm_set1_pd
        (rtb_F_b_N[i])), _mm_set_pd(rtb_Divide1, rtb_Add2_0)));
      rtb_Add2_0 = tmp_8[0];
      rtb_Divide1 = tmp_8[1];
      rtb_Add2_1 += G2_CJ_Plant_Export_ConstB.VectorConcatenate_f[3 * i + 2] *
        rtb_F_b_N[i];
    }

    /* Sqrt: '<S303>/Sqrt' incorporates:
     *  Math: '<S303>/Square'
     *  Math: '<S303>/Square1'
     *  Math: '<S303>/Square2'
     *  Product: '<S288>/Matrix Multiply'
     *  Sum: '<S303>/Add'
     */
    rtb_Divide1 = sqrt((rtb_Add2_0 * rtb_Add2_0 + rtb_Divide1 * rtb_Divide1) +
                       rtb_Add2_1 * rtb_Add2_1);
    if (tmp_0) {
      /* Gain: '<S235>/Gain' */
      rtb_Switch_g = 0.016666666666666666 * rtb_Switch_fw;

      /* MinMax: '<S235>/MinMax' incorporates:
       *  Constant: '<S235>/Constant5'
       */
      G2_CJ_Plant_Export_B.MinMax_a = fmax(rtb_Switch_g, 1.0E-6);
    }

    /* Product: '<S235>/Product' incorporates:
     *  Constant: '<S235>/Constant'
     *  Constant: '<S283>/Constant'
     *  Gain: '<S284>/Gain1'
     *  Gain: '<S300>/Gain'
     *  Product: '<S235>/Divide'
     *  Product: '<S235>/Product1'
     *  Product: '<S288>/Matrix Multiply'
     *  RelationalOperator: '<S283>/Compare'
     *  Trigonometry: '<S235>/Sin'
     *  Trigonometry: '<S302>/Atan2'
     */
    rtb_Gain_e = rtb_Divide1 / 0.381 / G2_CJ_Plant_Export_B.MinMax_a * (real_T)
      (rtb_Divide1 > 0.0) * sin(57.295779513082323 * rt_atan2d_snf(rtb_Add2_1,
      rtb_Add2_0) * 0.017453292519943295);

    /* SignalConversion generated from: '<S285>/Matrix Multiply2' incorporates:
     *  Constant: '<S235>/Constant1'
     *  Constant: '<S235>/Constant2'
     *  Gain: '<S11>/Gain'
     *  Lookup_n-D: '<S286>/1-D Lookup Table'
     *  Product: '<S289>/Product'
     */
    rtb_F_b_N[0] = 0.0;
    rtb_F_b_N[1] = 0.0;
    rtb_F_b_N[2] = G2_CJ_Plant_Export_B.SFunction_o4 *
      G2_CJ_Plant_Export_B.Square_lv * G2_CJ_Plant_Export_ConstB.Square2_a *
      look1_binlcapw(rtb_Gain_e, G2_CJ_Plant_Export_ConstP.pooled34,
                     G2_CJ_Plant_Export_ConstP.pooled33, 49U);

    /* Product: '<S285>/Matrix Multiply2' incorporates:
     *  Math: '<S285>/Transpose'
     */
    Product1_0 = 0.0;
    Product1_1 = 0.0;
    Product1_2 = 0.0;
    for (i = 0; i < 3; i++) {
      _mm_storeu_pd(&tmp_8[0], _mm_add_pd(_mm_mul_pd(_mm_loadu_pd
        (&G2_CJ_Plant_Export_ConstB.Transpose_c[3 * i]), _mm_set1_pd(rtb_F_b_N[i])),
        _mm_set_pd(Product1_1, Product1_0)));
      Product1_0 = tmp_8[0];
      Product1_1 = tmp_8[1];
      Product1_2 += G2_CJ_Plant_Export_ConstB.Transpose_c[3 * i + 2] *
        rtb_F_b_N[i];
    }

    Product1[2] = Product1_2;
    Product1[1] = Product1_1;
    Product1[0] = Product1_0;

    /* Integrator: '<S170>/Integrator' */
    rtb_Gain_jr = G2_CJ_Plant_Export_X.Integrator_CSTATE_a;
    if (tmp_0) {
      /* MATLAB Function: '<S147>/Cold Start & Closed-loop Sync1' incorporates:
       *  Clock: '<S147>/Clock1'
       *  Inport: '<Root>/motor4'
       *  Integrator: '<S170>/Integrator'
       */
      G2_CJ__ColdStartClosedloopSync1(G2_CJ_Plant_Export_X.Integrator_CSTATE_a,
        G2_CJ_Plant_Export_U.pwm4, G2_CJ_Plant_Export_M->Timing.t[0],
        &rtb_Gain_hf, &G2_CJ_Plant_Export_DW.sf_ColdStartClosedloopSync1_h);

      /* Switch: '<S147>/Switch' */
      rtb_Switch_g = rtb_Gain_hf;

      /* Gain: '<S313>/Gain' incorporates:
       *  Gain: '<S312>/Gain'
       *  Switch: '<S147>/Switch'
       */
      rtb_Gain_hf *= 0.016666666666666666;

      /* Math: '<S312>/Square' */
      G2_CJ_Plant_Export_B.Square_h = rtb_Gain_hf * rtb_Gain_hf;
    }

    /* Sum: '<S311>/Add' incorporates:
     *  Sum: '<S320>/Sum'
     */
    rtb_F_b_N[0] = tmp_3;
    rtb_F_b_N[1] = rtb_Integrator_VelB_tmp;
    rtb_F_b_N[2] = (rtb_startup_delay_throttle - rtb_Integrator_VelB_tmp_0) +
      rtb_Integrator_VelB[2];

    /* Product: '<S311>/Matrix Multiply' incorporates:
     *  Concatenate: '<S328>/Vector Concatenate'
     */
    rtb_Gain_hf = 0.0;
    rtb_Integrator_VelB_tmp = 0.0;
    tmp_3 = 0.0;
    for (i = 0; i < 3; i++) {
      _mm_storeu_pd(&tmp_8[0], _mm_add_pd(_mm_mul_pd(_mm_loadu_pd
        (&G2_CJ_Plant_Export_ConstB.VectorConcatenate_m[3 * i]), _mm_set1_pd
        (rtb_F_b_N[i])), _mm_set_pd(rtb_Integrator_VelB_tmp, rtb_Gain_hf)));
      rtb_Gain_hf = tmp_8[0];
      rtb_Integrator_VelB_tmp = tmp_8[1];
      tmp_3 += G2_CJ_Plant_Export_ConstB.VectorConcatenate_m[3 * i + 2] *
        rtb_F_b_N[i];
    }

    /* Sqrt: '<S326>/Sqrt' incorporates:
     *  Math: '<S326>/Square'
     *  Math: '<S326>/Square1'
     *  Math: '<S326>/Square2'
     *  Product: '<S311>/Matrix Multiply'
     *  Sum: '<S326>/Add'
     */
    rtb_Divide1 = sqrt((rtb_Gain_hf * rtb_Gain_hf + rtb_Integrator_VelB_tmp *
                        rtb_Integrator_VelB_tmp) + tmp_3 * tmp_3);
    if (tmp_0) {
      /* MinMax: '<S236>/MinMax' incorporates:
       *  Constant: '<S236>/Constant5'
       *  Gain: '<S236>/Gain'
       */
      G2_CJ_Plant_Export_B.MinMax_o = fmax(0.016666666666666666 * rtb_Switch_g,
        1.0E-6);
    }

    /* Product: '<S236>/Product' incorporates:
     *  Constant: '<S236>/Constant'
     *  Constant: '<S306>/Constant'
     *  Gain: '<S307>/Gain1'
     *  Gain: '<S323>/Gain'
     *  Product: '<S236>/Divide'
     *  Product: '<S236>/Product1'
     *  Product: '<S311>/Matrix Multiply'
     *  RelationalOperator: '<S306>/Compare'
     *  Trigonometry: '<S236>/Sin'
     *  Trigonometry: '<S325>/Atan2'
     */
    rtb_startup_delay_throttle = rtb_Divide1 / 0.381 /
      G2_CJ_Plant_Export_B.MinMax_o * (real_T)(rtb_Divide1 > 0.0) * sin
      (57.295779513082323 * rt_atan2d_snf(tmp_3, rtb_Gain_hf) *
       0.017453292519943295);

    /* SignalConversion generated from: '<S308>/Matrix Multiply2' incorporates:
     *  Constant: '<S236>/Constant1'
     *  Constant: '<S236>/Constant2'
     *  Lookup_n-D: '<S309>/1-D Lookup Table'
     *  Product: '<S312>/Product'
     *  TransportDelay: '<S167>/startup_delay_throttle'
     */
    rtb_F_b_N[0] = 0.0;
    rtb_F_b_N[1] = 0.0;
    rtb_F_b_N[2] = G2_CJ_Plant_Export_B.SFunction_o4 *
      G2_CJ_Plant_Export_B.Square_h * G2_CJ_Plant_Export_ConstB.Square2_n *
      look1_binlcapw(rtb_startup_delay_throttle,
                     G2_CJ_Plant_Export_ConstP.pooled34,
                     G2_CJ_Plant_Export_ConstP.pooled33, 49U);

    /* Product: '<S308>/Matrix Multiply2' incorporates:
     *  Math: '<S308>/Transpose'
     */
    rtb_Add2_0 = 0.0;
    rtb_Divide1 = 0.0;
    rtb_Add2_1 = 0.0;
    for (i = 0; i < 3; i++) {
      _mm_storeu_pd(&tmp_8[0], _mm_add_pd(_mm_mul_pd(_mm_loadu_pd
        (&G2_CJ_Plant_Export_ConstB.Transpose_d[3 * i]), _mm_set1_pd(rtb_F_b_N[i])),
        _mm_set_pd(rtb_Divide1, rtb_Add2_0)));
      rtb_Add2_0 = tmp_8[0];
      rtb_Divide1 = tmp_8[1];
      rtb_Add2_1 += G2_CJ_Plant_Export_ConstB.Transpose_d[3 * i + 2] *
        rtb_F_b_N[i];
    }

    rtb_Add2[2] = rtb_Add2_1;
    rtb_Add2[1] = rtb_Divide1;
    rtb_Add2[0] = rtb_Add2_0;

    /* Product: '<S7>/Element Product' */
    _mm_storeu_pd(&rtb_ElementProduct_k[0], _mm_mul_pd(_mm_set_pd
      (rtb_Integrator_VelB[0], Integrator_RateB[1]), _mm_set_pd
      (Integrator_RateB[2], rtb_Integrator_VelB[2])));
    _mm_storeu_pd(&rtb_ElementProduct_k[2], _mm_mul_pd(_mm_set_pd
      (rtb_Integrator_VelB[1], Integrator_RateB[0]), _mm_set_pd
      (Integrator_RateB[2], rtb_Integrator_VelB[1])));
    _mm_storeu_pd(&rtb_ElementProduct_k[4], _mm_mul_pd(_mm_set_pd
      (rtb_Integrator_VelB[0], Integrator_RateB[0]), _mm_set_pd
      (Integrator_RateB[1], rtb_Integrator_VelB[2])));

    /* Product: '<S3>/Product' */
    tmp_3 = G2_CJ_Plant_Export_B.F1[0];
    rtb_Integrator_VelB_tmp_0 = G2_CJ_Plant_Export_B.F1[1];
    F1 = G2_CJ_Plant_Export_B.F1[2];

    /* Product: '<S2>/Matrix Multiply' */
    MatrixConcatenate = G2_CJ_Plant_Export_B.MatrixConcatenate[0];
    MatrixConcatenate_0 = G2_CJ_Plant_Export_B.MatrixConcatenate[1];
    MatrixConcatenate_1 = G2_CJ_Plant_Export_B.MatrixConcatenate[2];
    for (i = 0; i <= 0; i += 2) {
      /* Sum: '<S1>/Add' incorporates:
       *  Concatenate: '<S24>/Vector Concatenate'
       *  Product: '<S3>/Product'
       *  Sum: '<S173>/Add'
       *  Sum: '<S6>/Add'
       */
      tmp_a = _mm_loadu_pd(&VectorConcatenate[i]);
      tmp_9 = _mm_loadu_pd(&VectorConcatenate[i + 3]);
      tmp_b = _mm_loadu_pd(&rtb_MatrixMultiply2[i]);
      tmp_c = _mm_loadu_pd(&rtb_MatrixMultiply1_h[i]);
      tmp_4 = _mm_loadu_pd(&Product1[i]);
      tmp_5 = _mm_loadu_pd(&rtb_Add2[i]);
      tmp_6 = _mm_loadu_pd(&rtb_MatrixMultiply3[i]);
      tmp_7 = _mm_loadu_pd(&VectorConcatenate[i + 6]);
      tmp_b = _mm_add_pd(_mm_add_pd(_mm_add_pd(_mm_add_pd(_mm_add_pd(tmp_b,
        tmp_c), tmp_4), tmp_5), tmp_6), _mm_add_pd(_mm_mul_pd(tmp_7, _mm_set1_pd
        (F1)), _mm_add_pd(_mm_mul_pd(tmp_9, _mm_set1_pd
        (rtb_Integrator_VelB_tmp_0)), _mm_mul_pd(tmp_a, _mm_set1_pd(tmp_3)))));
      _mm_storeu_pd(&rtb_F_b_N[i], tmp_b);

      /* Sum: '<S2>/Add' incorporates:
       *  Product: '<S3>/Product'
       *  Sum: '<S1>/Add'
       *  Sum: '<S7>/Sum'
       */
      tmp_c = _mm_loadu_pd(&rtb_ElementProduct_k[i]);
      tmp_4 = _mm_loadu_pd(&rtb_ElementProduct_k[i + 3]);

      /* Sum: '<S2>/Add' incorporates:
       *  Constant: '<S2>/ModelParam.Mass'
       *  Product: '<S2>/Divide'
       *  Product: '<S2>/Matrix Multiply'
       *  Product: '<S3>/Product'
       *  Sum: '<S1>/Add'
       *  Sum: '<S7>/Sum'
       */
      _mm_storeu_pd(&G2_CJ_Plant_Export_B.Add[i], _mm_sub_pd(_mm_add_pd
        (_mm_add_pd(_mm_mul_pd(tmp_7, _mm_set1_pd(MatrixConcatenate_1)),
                    _mm_add_pd(_mm_mul_pd(tmp_9, _mm_set1_pd(MatrixConcatenate_0)),
        _mm_mul_pd(tmp_a, _mm_set1_pd(MatrixConcatenate)))), _mm_div_pd(tmp_b,
        _mm_set1_pd(5.0))), _mm_sub_pd(tmp_c, tmp_4)));
    }

    for (i = 2; i < 3; i++) {
      /* Sum: '<S1>/Add' incorporates:
       *  Concatenate: '<S24>/Vector Concatenate'
       *  Product: '<S3>/Product'
       */
      VectorConcatenate_0 = VectorConcatenate[i];
      rtb_Integrator_VelB_tmp = VectorConcatenate_0 * tmp_3;

      /* Sum: '<S2>/Add' incorporates:
       *  Product: '<S2>/Matrix Multiply'
       */
      rtb_Gain_hf = VectorConcatenate_0 * MatrixConcatenate;

      /* Sum: '<S1>/Add' incorporates:
       *  Concatenate: '<S24>/Vector Concatenate'
       *  Product: '<S3>/Product'
       */
      VectorConcatenate_0 = VectorConcatenate[i + 3];
      rtb_Integrator_VelB_tmp += VectorConcatenate_0 * rtb_Integrator_VelB_tmp_0;

      /* Sum: '<S2>/Add' incorporates:
       *  Product: '<S2>/Matrix Multiply'
       */
      rtb_Gain_hf += VectorConcatenate_0 * MatrixConcatenate_0;

      /* Sum: '<S1>/Add' incorporates:
       *  Concatenate: '<S24>/Vector Concatenate'
       *  Product: '<S3>/Product'
       *  Sum: '<S173>/Add'
       *  Sum: '<S6>/Add'
       */
      VectorConcatenate_0 = VectorConcatenate[i + 6];
      rtb_Integrator_VelB_tmp = ((((rtb_MatrixMultiply2[i] +
        rtb_MatrixMultiply1_h[i]) + Product1[i]) + rtb_Add2[i]) +
        rtb_MatrixMultiply3[i]) + (VectorConcatenate_0 * F1 +
        rtb_Integrator_VelB_tmp);
      rtb_F_b_N[i] = rtb_Integrator_VelB_tmp;

      /* Sum: '<S2>/Add' incorporates:
       *  Constant: '<S2>/ModelParam.Mass'
       *  Product: '<S2>/Divide'
       *  Product: '<S2>/Matrix Multiply'
       *  Sum: '<S7>/Sum'
       */
      G2_CJ_Plant_Export_B.Add[i] = ((VectorConcatenate_0 * MatrixConcatenate_1
        + rtb_Gain_hf) + rtb_Integrator_VelB_tmp / 5.0) -
        (rtb_ElementProduct_k[i] - rtb_ElementProduct_k[i + 3]);
    }

    /* Product: '<S188>/Matrix Multiply2' incorporates:
     *  Constant: '<S188>/Constant'
     *  Product: '<S216>/Element Product'
     */
    tmp_a = _mm_mul_pd(_mm_set_pd(rtb_MatrixMultiply3_0, 0.0), _mm_set_pd(0.0,
      rtb_MatrixMultiply3_2));

    /* Product: '<S216>/Element Product' incorporates:
     *  Constant: '<S188>/Constant'
     *  Product: '<S188>/Matrix Multiply2'
     */
    _mm_storeu_pd(&rtb_ElementProduct_k[0], tmp_a);
    _mm_storeu_pd(&rtb_ElementProduct_k[2], _mm_mul_pd(_mm_set_pd
      (rtb_MatrixMultiply3_1, 0.0), _mm_set_pd(0.0, rtb_MatrixMultiply3_1)));
    _mm_storeu_pd(&rtb_ElementProduct_k[4], tmp_a);

    /* Lookup_n-D: '<S177>/Cl delta' incorporates:
     *  Gain: '<S14>/Gain'
     *  Gain: '<S15>/Gain'
     *  Sqrt: '<S20>/Sqrt'
     */
    bpIndices_0[0U] = plook_binca(rtb_Gain_c, G2_CJ_Plant_Export_ConstP.pooled29,
      12U, &rtb_Integrator_VelB_tmp);
    rtb_Add_dv[0U] = rtb_Integrator_VelB_tmp;
    bpIndices_0[1U] = plook_binca(rtb_Gain_j0,
      G2_CJ_Plant_Export_ConstP.pooled30, 10U, &rtb_Integrator_VelB_tmp);
    rtb_Add_dv[1U] = rtb_Integrator_VelB_tmp;
    bpIndices_0[2U] = plook_binca(rtb_Sqrt, G2_CJ_Plant_Export_ConstP.pooled31,
      4U, &rtb_Integrator_VelB_tmp);
    rtb_Add_dv[2U] = rtb_Integrator_VelB_tmp;

    /* Lookup_n-D: '<S178>/Cm delta' incorporates:
     *  Gain: '<S14>/Gain'
     *  Gain: '<S15>/Gain'
     *  Sqrt: '<S20>/Sqrt'
     */
    bpIndices_1[0U] = plook_binca(rtb_Gain_c, G2_CJ_Plant_Export_ConstP.pooled29,
      12U, &rtb_Integrator_VelB_tmp);
    fractions[0U] = rtb_Integrator_VelB_tmp;
    bpIndices_1[1U] = plook_binca(rtb_Gain_j0,
      G2_CJ_Plant_Export_ConstP.pooled30, 10U, &rtb_Integrator_VelB_tmp);
    fractions[1U] = rtb_Integrator_VelB_tmp;
    bpIndices_1[2U] = plook_binca(rtb_Sqrt, G2_CJ_Plant_Export_ConstP.pooled31,
      4U, &rtb_Integrator_VelB_tmp);
    fractions[2U] = rtb_Integrator_VelB_tmp;

    /* Lookup_n-D: '<S179>/Cn delta' incorporates:
     *  Gain: '<S14>/Gain'
     *  Gain: '<S15>/Gain'
     *  Sqrt: '<S20>/Sqrt'
     */
    bpIndices_2[0U] = plook_binca(rtb_Gain_c, G2_CJ_Plant_Export_ConstP.pooled29,
      12U, &rtb_Integrator_VelB_tmp);
    fractions_0[0U] = rtb_Integrator_VelB_tmp;
    bpIndices_2[1U] = plook_binca(rtb_Gain_j0,
      G2_CJ_Plant_Export_ConstP.pooled30, 10U, &rtb_Integrator_VelB_tmp);
    fractions_0[1U] = rtb_Integrator_VelB_tmp;
    bpIndices_2[2U] = plook_binca(rtb_Sqrt, G2_CJ_Plant_Export_ConstP.pooled31,
      4U, &rtb_Integrator_VelB_tmp);
    fractions_0[2U] = rtb_Integrator_VelB_tmp;

    /* SignalConversion generated from: '<S188>/Matrix Multiply1' incorporates:
     *  Constant: '<S181>/Constant'
     *  Constant: '<S181>/Constant1'
     *  Constant: '<S183>/Constant'
     *  Constant: '<S183>/Constant1'
     *  Constant: '<S187>/Constant'
     *  Constant: '<S187>/Constant1'
     *  Gain: '<S14>/Gain'
     *  Gain: '<S190>/Gain'
     *  Gain: '<S200>/Gain'
     *  Gain: '<S215>/Gain'
     *  Lookup_n-D: '<S177>/Cl delta'
     *  Lookup_n-D: '<S178>/Cm base'
     *  Lookup_n-D: '<S178>/Cm delta'
     *  Lookup_n-D: '<S179>/Cn delta'
     *  Product: '<S181>/Product'
     *  Product: '<S183>/Product'
     *  Product: '<S187>/Product'
     *  Product: '<S190>/Product'
     *  Product: '<S200>/Product'
     *  Product: '<S215>/Product'
     *  Sqrt: '<S20>/Sqrt'
     *  Sum: '<S178>/Add'
     */
    rtb_Gain_hf = G2_CJ_Plant_Export_B.SFunction_o4 * rtb_Sqrt * rtb_Sqrt * 0.5 *
      0.092 * intrp3d_la_pw(bpIndices_0, rtb_Add_dv,
      G2_CJ_Plant_Export_ConstP.Cldelta_tableData,
      G2_CJ_Plant_Export_ConstP.pooled49, G2_CJ_Plant_Export_ConstP.pooled48) *
      0.48839;
    tmp_3 = G2_CJ_Plant_Export_B.SFunction_o4 * rtb_Sqrt * rtb_Sqrt * 0.5 *
      0.092 * (look2_binlcapw(rtb_Gain_c, rtb_Sqrt,
                G2_CJ_Plant_Export_ConstP.pooled29,
                G2_CJ_Plant_Export_ConstP.pooled31,
                G2_CJ_Plant_Export_ConstP.Cmbase_tableData,
                G2_CJ_Plant_Export_ConstP.Cmbase_maxIndex, 13U) + intrp3d_la_pw
               (bpIndices_1, fractions,
                G2_CJ_Plant_Export_ConstP.Cmdelta_tableData,
                G2_CJ_Plant_Export_ConstP.pooled49,
                G2_CJ_Plant_Export_ConstP.pooled48)) * 0.086750000000000008;
    rtb_Integrator_VelB_tmp = G2_CJ_Plant_Export_B.SFunction_o4 * rtb_Sqrt *
      rtb_Sqrt * 0.5 * 0.092 * intrp3d_la_pw(bpIndices_2, fractions_0,
      G2_CJ_Plant_Export_ConstP.Cndelta_tableData,
      G2_CJ_Plant_Export_ConstP.pooled49, G2_CJ_Plant_Export_ConstP.pooled48) *
      0.48839;

    /* Sum: '<S188>/Add' incorporates:
     *  Math: '<S188>/Transpose'
     *  Product: '<S188>/Matrix Multiply1'
     *  Sum: '<S216>/Sum'
     */
    for (i = 0; i <= 0; i += 2) {
      /* Sum: '<S216>/Sum' incorporates:
       *  Product: '<S188>/Matrix Multiply1'
       */
      tmp_a = _mm_loadu_pd(&rtb_ElementProduct_k[i]);
      tmp_9 = _mm_loadu_pd(&rtb_ElementProduct_k[i + 3]);
      _mm_storeu_pd(&rtb_MatrixMultiply3[i], _mm_add_pd(_mm_add_pd(_mm_add_pd
        (_mm_mul_pd(_mm_loadu_pd(&G2_CJ_Plant_Export_ConstB.Transpose[i + 3]),
                    _mm_set1_pd(tmp_3)), _mm_mul_pd(_mm_loadu_pd
        (&G2_CJ_Plant_Export_ConstB.Transpose[i]), _mm_set1_pd(rtb_Gain_hf))),
        _mm_mul_pd(_mm_loadu_pd(&G2_CJ_Plant_Export_ConstB.Transpose[i + 6]),
                   _mm_set1_pd(rtb_Integrator_VelB_tmp))), _mm_sub_pd(tmp_a,
        tmp_9)));
    }

    for (i = 2; i < 3; i++) {
      rtb_MatrixMultiply3[i] = ((G2_CJ_Plant_Export_ConstB.Transpose[i + 3] *
        tmp_3 + G2_CJ_Plant_Export_ConstB.Transpose[i] * rtb_Gain_hf) +
        G2_CJ_Plant_Export_ConstB.Transpose[i + 6] * rtb_Integrator_VelB_tmp) +
        (rtb_ElementProduct_k[i] - rtb_ElementProduct_k[i + 3]);
    }

    /* End of Sum: '<S188>/Add' */

    /* Product: '<S203>/u(3)*u(4)' */
    rtb_Transpose1[0] = rtb_Transpose1_tmp;

    /* UnaryMinus: '<S206>/Unary Minus' */
    rtb_Transpose1[1] = rtb_Transpose1_tmp_0;

    /* UnaryMinus: '<S209>/Unary Minus' incorporates:
     *  Trigonometry: '<S202>/sincos'
     */
    rtb_Transpose1[2] = -rtb_sincos_o1_0;

    /* SignalConversion generated from: '<S212>/Vector Concatenate' incorporates:
     *  Trigonometry: '<S202>/sincos'
     */
    rtb_Transpose1[3] = rtb_sincos_o1_1;

    /* SignalConversion generated from: '<S212>/Vector Concatenate' incorporates:
     *  Trigonometry: '<S202>/sincos'
     */
    rtb_Transpose1[4] = rtb_sincos_o2_idx_1;

    /* SignalConversion generated from: '<S212>/Vector Concatenate' incorporates:
     *  Constant: '<S210>/Constant'
     */
    rtb_Transpose1[5] = 0.0;

    /* Product: '<S205>/u(1)*u(4)' */
    rtb_Transpose1[6] = rtb_Transpose1_tmp_1;

    /* UnaryMinus: '<S208>/Unary Minus' */
    rtb_Transpose1[7] = rtb_Transpose1_tmp_2;

    /* SignalConversion generated from: '<S212>/Vector Concatenate' incorporates:
     *  Trigonometry: '<S202>/sincos'
     */
    rtb_Transpose1[8] = rtb_sincos_o2_idx_0;

    /* Lookup_n-D: '<S184>/1-D Lookup Table' incorporates:
     *  Gain: '<S14>/Gain'
     */
    rtb_Gain_c = look1_binlcapw(rtb_Gain_c,
      G2_CJ_Plant_Export_ConstP.uDLookupTable_bp01Data,
      G2_CJ_Plant_Export_ConstP.uDLookupTable_tableData, 4U);

    /* Product: '<S184>/MatrixMultiply' */
    rtb_Gain_hf = 0.0;
    rtb_Integrator_VelB_tmp = 0.0;
    tmp_3 = 0.0;
    for (i = 0; i < 3; i++) {
      /* Math: '<S184>/Transpose' incorporates:
       *  Concatenate: '<S212>/Vector Concatenate'
       *  Product: '<S184>/MatrixMultiply'
       *  Product: '<S270>/Element Product'
       */
      rtb_ElementProduct_k[3 * i] = rtb_Transpose1[i];
      rtb_ElementProduct_k[3 * i + 1] = rtb_Transpose1[i + 3];
      rtb_MatrixMultiply2_tmp_0 = 3 * i + 2;
      rtb_ElementProduct_k[rtb_MatrixMultiply2_tmp_0] = rtb_Transpose1[i + 6];

      /* Product: '<S184>/MatrixMultiply' incorporates:
       *  Concatenate: '<S212>/Vector Concatenate'
       */
      tmp_a = _mm_add_pd(_mm_mul_pd(_mm_loadu_pd(&rtb_Transpose1[3 * i]),
        _mm_set1_pd(Integrator_RateB[i])), _mm_set_pd(rtb_Integrator_VelB_tmp,
        rtb_Gain_hf));
      _mm_storeu_pd(&tmp_8[0], tmp_a);

      /* Product: '<S184>/MatrixMultiply' incorporates:
       *  Concatenate: '<S212>/Vector Concatenate'
       */
      rtb_Gain_hf = tmp_8[0];
      rtb_Integrator_VelB_tmp = tmp_8[1];
      tmp_3 += rtb_Transpose1[rtb_MatrixMultiply2_tmp_0] * Integrator_RateB[i];
    }

    /* Sum: '<S184>/Add' incorporates:
     *  Product: '<S184>/MatrixMultiply'
     *  Product: '<S184>/Product'
     *  Product: '<S184>/Product14'
     *  Product: '<S184>/Product6'
     *  Product: '<S184>/Product9'
     *  Sum: '<S184>/Add1'
     */
    rtb_MatrixMultiply3_1 = rtb_Gain_c * tmp_3;
    rtb_sincos_o2_idx_0 = rtb_Gain_c * rtb_Gain_hf;

    /* SignalConversion generated from: '<S184>/MatrixMultiply1' incorporates:
     *  Constant: '<S184>/Constant'
     *  Constant: '<S184>/Constant1'
     *  Constant: '<S184>/Constant10'
     *  Constant: '<S184>/Constant12'
     *  Constant: '<S184>/Constant14'
     *  Constant: '<S184>/Constant3'
     *  Constant: '<S184>/Constant4'
     *  Constant: '<S184>/Constant6'
     *  Constant: '<S184>/Constant7'
     *  Constant: '<S184>/Constant9'
     *  Gain: '<S184>/Gain'
     *  Gain: '<S184>/Gain1'
     *  Gain: '<S184>/Gain2'
     *  Gain: '<S184>/Gain3'
     *  Gain: '<S184>/Gain4'
     *  Product: '<S184>/MatrixMultiply'
     *  Product: '<S184>/Product'
     *  Product: '<S184>/Product1'
     *  Product: '<S184>/Product10'
     *  Product: '<S184>/Product11'
     *  Product: '<S184>/Product12'
     *  Product: '<S184>/Product13'
     *  Product: '<S184>/Product14'
     *  Product: '<S184>/Product2'
     *  Product: '<S184>/Product3'
     *  Product: '<S184>/Product4'
     *  Product: '<S184>/Product5'
     *  Product: '<S184>/Product6'
     *  Product: '<S184>/Product7'
     *  Product: '<S184>/Product8'
     *  Product: '<S184>/Product9'
     *  Sum: '<S184>/Add'
     *  Sum: '<S184>/Add1'
     */
    rtb_Gain_j0 = 0.25 * G2_CJ_Plant_Export_B.SFunction_o4 * rtb_Sqrt * 0.092 *
      G2_CJ_Plant_Export_ConstB.Square * (rtb_sincos_o2_idx_0 * -0.114) + 0.25 *
      G2_CJ_Plant_Export_B.SFunction_o4 * rtb_Sqrt * 0.092 *
      G2_CJ_Plant_Export_ConstB.Square3 * (rtb_MatrixMultiply3_1 * 0.0);
    rtb_Gain_c = 0.25 * G2_CJ_Plant_Export_B.SFunction_o4 * rtb_Sqrt * 0.092 *
      G2_CJ_Plant_Export_ConstB.Square1 * (rtb_Gain_c * rtb_Integrator_VelB_tmp *
      -3.67157);
    rtb_Sqrt = 0.25 * G2_CJ_Plant_Export_B.SFunction_o4 * rtb_Sqrt * 0.092 *
      G2_CJ_Plant_Export_ConstB.Square2 * (rtb_MatrixMultiply3_1 * -0.00598581)
      + 0.25 * G2_CJ_Plant_Export_B.SFunction_o4 * rtb_Sqrt * 0.092 *
      G2_CJ_Plant_Export_ConstB.Square4 * (rtb_sincos_o2_idx_0 * 0.0);

    /* Sum: '<S172>/Add' incorporates:
     *  Product: '<S184>/MatrixMultiply1'
     *  Product: '<S270>/Element Product'
     */
    for (i = 0; i <= 0; i += 2) {
      tmp_a = _mm_loadu_pd(&rtb_ElementProduct_k[i + 3]);
      tmp_9 = _mm_loadu_pd(&rtb_ElementProduct_k[i]);
      tmp_b = _mm_loadu_pd(&rtb_ElementProduct_k[i + 6]);
      tmp_c = _mm_loadu_pd(&rtb_MatrixMultiply3[i]);
      _mm_storeu_pd(&rtb_Add_dv[i], _mm_add_pd(_mm_add_pd(_mm_add_pd(_mm_mul_pd
        (tmp_a, _mm_set1_pd(rtb_Gain_c)), _mm_mul_pd(tmp_9, _mm_set1_pd
        (rtb_Gain_j0))), _mm_mul_pd(tmp_b, _mm_set1_pd(rtb_Sqrt))), tmp_c));
    }

    for (i = 2; i < 3; i++) {
      rtb_Add_dv[i] = ((rtb_ElementProduct_k[i + 3] * rtb_Gain_c +
                        rtb_ElementProduct_k[i] * rtb_Gain_j0) +
                       rtb_ElementProduct_k[i + 6] * rtb_Sqrt) +
        rtb_MatrixMultiply3[i];
    }

    /* End of Sum: '<S172>/Add' */

    /* Product: '<S247>/Element Product' incorporates:
     *  Constant: '<S239>/Constant'
     *  Product: '<S239>/Matrix Multiply2'
     */
    _mm_storeu_pd(&rtb_ElementProduct_k[0], _mm_mul_pd(_mm_set_pd
      (rtb_MatrixMultiply2_0, 0.208151023177884), _mm_set_pd(0.09095,
      rtb_MatrixMultiply2_2)));
    _mm_storeu_pd(&rtb_ElementProduct_k[2], _mm_mul_pd(_mm_set_pd
      (rtb_MatrixMultiply2_1, 0.2087025664672095), _mm_set_pd(0.09095,
      rtb_MatrixMultiply2_1)));
    _mm_storeu_pd(&rtb_ElementProduct_k[4], _mm_mul_pd(_mm_set_pd
      (rtb_MatrixMultiply2_0, 0.2087025664672095), _mm_set_pd(0.208151023177884,
      rtb_MatrixMultiply2_2)));
    if (tmp_0) {
      /* Gain: '<S313>/Gain' incorporates:
       *  Gain: '<S244>/Gain'
       */
      rtb_Gain_hf = 0.016666666666666666 * rtb_Switch;

      /* Math: '<S244>/Square' */
      G2_CJ_Plant_Export_B.Square_g = rtb_Gain_hf * rtb_Gain_hf;
    }

    /* SignalConversion generated from: '<S239>/Matrix Multiply1' incorporates:
     *  Constant: '<S244>/Constant'
     *  Lookup_n-D: '<S241>/1-D Lookup Table'
     *  Product: '<S244>/Product'
     *  Trigonometry: '<S19>/Atan2'
     *  UnaryMinus: '<S233>/Unary Minus'
     */
    rtb_Integrator_VelB_tmp = -(G2_CJ_Plant_Export_B.SFunction_o4 *
      G2_CJ_Plant_Export_B.Square_g * G2_CJ_Plant_Export_ConstB.Square2_j *
      0.381 * look1_binlcapw(rtb_Atan2, G2_CJ_Plant_Export_ConstP.pooled34,
      G2_CJ_Plant_Export_ConstP.pooled36, 49U));

    /* Sum: '<S239>/Add' incorporates:
     *  Math: '<S239>/Transpose'
     *  Product: '<S239>/Matrix Multiply1'
     *  Sum: '<S247>/Sum'
     */
    for (i = 0; i <= 0; i += 2) {
      tmp_a = _mm_set1_pd(0.0);

      /* Sum: '<S247>/Sum' incorporates:
       *  Product: '<S239>/Matrix Multiply1'
       */
      tmp_9 = _mm_loadu_pd(&rtb_ElementProduct_k[i]);
      tmp_b = _mm_loadu_pd(&rtb_ElementProduct_k[i + 3]);
      _mm_storeu_pd(&rtb_MatrixMultiply2[i], _mm_add_pd(_mm_add_pd(_mm_add_pd
        (_mm_mul_pd(_mm_loadu_pd(&G2_CJ_Plant_Export_ConstB.Transpose_e[i + 3]),
                    tmp_a), _mm_mul_pd(_mm_loadu_pd
        (&G2_CJ_Plant_Export_ConstB.Transpose_e[i]), tmp_a)), _mm_mul_pd
        (_mm_loadu_pd(&G2_CJ_Plant_Export_ConstB.Transpose_e[i + 6]),
         _mm_set1_pd(rtb_Integrator_VelB_tmp))), _mm_sub_pd(tmp_9, tmp_b)));
    }

    for (i = 2; i < 3; i++) {
      rtb_MatrixMultiply2[i] = ((G2_CJ_Plant_Export_ConstB.Transpose_e[i + 3] *
        0.0 + G2_CJ_Plant_Export_ConstB.Transpose_e[i] * 0.0) +
        G2_CJ_Plant_Export_ConstB.Transpose_e[i + 6] * rtb_Integrator_VelB_tmp)
        + (rtb_ElementProduct_k[i] - rtb_ElementProduct_k[i + 3]);
    }

    /* End of Sum: '<S239>/Add' */

    /* Product: '<S270>/Element Product' incorporates:
     *  Constant: '<S262>/Constant'
     *  Product: '<S262>/Matrix Multiply2'
     */
    _mm_storeu_pd(&rtb_ElementProduct_k[0], _mm_mul_pd(_mm_set_pd
      (rtb_MatrixMultiply1_g, 0.208151023177884), _mm_set_pd(0.09095,
      rtb_MatrixMultiply1_g_1)));
    _mm_storeu_pd(&rtb_ElementProduct_k[2], _mm_mul_pd(_mm_set_pd
      (rtb_MatrixMultiply1_g_0, -0.20849043443285356), _mm_set_pd(0.09095,
      rtb_MatrixMultiply1_g_0)));
    _mm_storeu_pd(&rtb_ElementProduct_k[4], _mm_mul_pd(_mm_set_pd
      (rtb_MatrixMultiply1_g, -0.20849043443285356), _mm_set_pd
      (0.208151023177884, rtb_MatrixMultiply1_g_1)));
    if (tmp_0) {
      /* Gain: '<S313>/Gain' incorporates:
       *  Gain: '<S267>/Gain'
       */
      rtb_Gain_hf = 0.016666666666666666 * rtb_Switch_k;

      /* Math: '<S267>/Square' */
      G2_CJ_Plant_Export_B.Square_m = rtb_Gain_hf * rtb_Gain_hf;

      /* Gain: '<S313>/Gain' incorporates:
       *  Gain: '<S290>/Gain'
       */
      rtb_Gain_hf = 0.016666666666666666 * rtb_Switch_fw;

      /* Math: '<S290>/Square' */
      G2_CJ_Plant_Export_B.Square_n = rtb_Gain_hf * rtb_Gain_hf;

      /* Gain: '<S313>/Gain' */
      rtb_Gain_hf = 0.016666666666666666 * rtb_Switch_g;

      /* Math: '<S313>/Square' */
      G2_CJ_Plant_Export_B.Square_i = rtb_Gain_hf * rtb_Gain_hf;
    }

    /* Product: '<S293>/Element Product' incorporates:
     *  Constant: '<S285>/Constant'
     *  Product: '<S285>/Matrix Multiply2'
     */
    _mm_storeu_pd(&rtb_ElementProduct_i[0], _mm_mul_pd(_mm_set_pd(Product1_0,
      -0.20904197772217906), _mm_set_pd(0.09095, Product1_2)));
    _mm_storeu_pd(&rtb_ElementProduct_i[2], _mm_mul_pd(_mm_set_pd(Product1_1,
      -0.20849043443285356), _mm_set_pd(0.09095, Product1_1)));
    _mm_storeu_pd(&rtb_ElementProduct_i[4], _mm_mul_pd(_mm_set_pd(Product1_0,
      -0.20849043443285356), _mm_set_pd(-0.20904197772217906, Product1_2)));

    /* Product: '<S316>/Element Product' incorporates:
     *  Constant: '<S308>/Constant'
     *  Product: '<S308>/Matrix Multiply2'
     */
    _mm_storeu_pd(&rtb_ElementProduct_e[0], _mm_mul_pd(_mm_set_pd(rtb_Add2_0,
      -0.20904197772217906), _mm_set_pd(0.09095, rtb_Add2_1)));
    _mm_storeu_pd(&rtb_ElementProduct_e[2], _mm_mul_pd(_mm_set_pd(rtb_Divide1,
      0.2087025664672095), _mm_set_pd(0.09095, rtb_Divide1)));
    _mm_storeu_pd(&rtb_ElementProduct_e[4], _mm_mul_pd(_mm_set_pd(rtb_Add2_0,
      0.2087025664672095), _mm_set_pd(-0.20904197772217906, rtb_Add2_1)));

    /* SignalConversion generated from: '<S262>/Matrix Multiply1' incorporates:
     *  Constant: '<S267>/Constant'
     *  Lookup_n-D: '<S264>/1-D Lookup Table'
     *  Product: '<S267>/Product'
     *  Trigonometry: '<S21>/Atan'
     */
    rtb_Integrator_VelB_tmp = G2_CJ_Plant_Export_B.SFunction_o4 *
      G2_CJ_Plant_Export_B.Square_m * G2_CJ_Plant_Export_ConstB.Square2_m *
      0.381 * look1_binlcapw(rtb_Atan, G2_CJ_Plant_Export_ConstP.pooled34,
      G2_CJ_Plant_Export_ConstP.pooled36, 49U);

    /* SignalConversion generated from: '<S285>/Matrix Multiply1' incorporates:
     *  Constant: '<S290>/Constant'
     *  Gain: '<S11>/Gain'
     *  Lookup_n-D: '<S287>/1-D Lookup Table'
     *  Product: '<S290>/Product'
     *  UnaryMinus: '<S235>/Unary Minus'
     */
    rtb_Atan = -(G2_CJ_Plant_Export_B.SFunction_o4 *
                 G2_CJ_Plant_Export_B.Square_n *
                 G2_CJ_Plant_Export_ConstB.Square2_k * 0.381 * look1_binlcapw
                 (rtb_Gain_e, G2_CJ_Plant_Export_ConstP.pooled34,
                  G2_CJ_Plant_Export_ConstP.pooled36, 49U));

    /* SignalConversion generated from: '<S308>/Matrix Multiply1' incorporates:
     *  Constant: '<S313>/Constant'
     *  Lookup_n-D: '<S310>/1-D Lookup Table'
     *  Product: '<S313>/Product'
     *  TransportDelay: '<S167>/startup_delay_throttle'
     */
    rtb_Atan2 = G2_CJ_Plant_Export_B.SFunction_o4 *
      G2_CJ_Plant_Export_B.Square_i * G2_CJ_Plant_Export_ConstB.Square2_km *
      0.381 * look1_binlcapw(rtb_startup_delay_throttle,
      G2_CJ_Plant_Export_ConstP.pooled34, G2_CJ_Plant_Export_ConstP.pooled36,
      49U);

    /* Product: '<S2>/Matrix Multiply1' */
    rtb_MatrixMultiply3_0 = 0.0;
    rtb_MatrixMultiply3_1 = 0.0;
    rtb_MatrixMultiply3_2 = 0.0;
    for (i = 0; i < 3; i++) {
      /* Sum: '<S1>/Add1' incorporates:
       *  Math: '<S262>/Transpose'
       *  Math: '<S285>/Transpose'
       *  Math: '<S308>/Transpose'
       *  Product: '<S262>/Matrix Multiply1'
       *  Product: '<S285>/Matrix Multiply1'
       *  Product: '<S308>/Matrix Multiply1'
       *  Sum: '<S173>/Add1'
       *  Sum: '<S262>/Add'
       *  Sum: '<S270>/Sum'
       *  Sum: '<S285>/Add'
       *  Sum: '<S293>/Sum'
       *  Sum: '<S308>/Add'
       *  Sum: '<S316>/Sum'
       *  Sum: '<S6>/Add1'
       */
      rtb_MatrixMultiply3[i] = (((((((G2_CJ_Plant_Export_ConstB.Transpose_n[i +
        3] * 0.0 + G2_CJ_Plant_Export_ConstB.Transpose_n[i] * 0.0) +
        G2_CJ_Plant_Export_ConstB.Transpose_n[i + 6] * rtb_Integrator_VelB_tmp)
        + (rtb_ElementProduct_k[i] - rtb_ElementProduct_k[i + 3])) +
        rtb_MatrixMultiply2[i]) + (((G2_CJ_Plant_Export_ConstB.Transpose_c[i + 3]
        * 0.0 + G2_CJ_Plant_Export_ConstB.Transpose_c[i] * 0.0) +
        G2_CJ_Plant_Export_ConstB.Transpose_c[i + 6] * rtb_Atan) +
        (rtb_ElementProduct_i[i] - rtb_ElementProduct_i[i + 3]))) +
        (((G2_CJ_Plant_Export_ConstB.Transpose_d[i + 3] * 0.0 +
           G2_CJ_Plant_Export_ConstB.Transpose_d[i] * 0.0) +
          G2_CJ_Plant_Export_ConstB.Transpose_d[i + 6] * rtb_Atan2) +
         (rtb_ElementProduct_e[i] - rtb_ElementProduct_e[i + 3]))) +
        rtb_Add_dv[i]) + G2_CJ_Plant_Export_B.M1[i];

      /* Product: '<S2>/Matrix Multiply1' incorporates:
       *  Constant: '<S2>/Inertial Matrix'
       */
      _mm_storeu_pd(&tmp_8[0], _mm_add_pd(_mm_mul_pd(_mm_loadu_pd
        (&G2_CJ_Plant_Export_ConstP.InertialMatrix_Value[3 * i]), _mm_set1_pd
        (Integrator_RateB[i])), _mm_set_pd(rtb_MatrixMultiply3_1,
        rtb_MatrixMultiply3_0)));
      rtb_MatrixMultiply3_0 = tmp_8[0];
      rtb_MatrixMultiply3_1 = tmp_8[1];
      rtb_MatrixMultiply3_2 += G2_CJ_Plant_Export_ConstP.InertialMatrix_Value[3 *
        i + 2] * Integrator_RateB[i];
    }

    /* Sum: '<S2>/Add1' incorporates:
     *  Product: '<S2>/Matrix Multiply1'
     *  Product: '<S8>/Element Product'
     *  Sum: '<S8>/Sum'
     */
    rtb_Add_dv[0] = rtb_MatrixMultiply3[0] - (Integrator_RateB[1] *
      rtb_MatrixMultiply3_2 - rtb_MatrixMultiply3_1 * Integrator_RateB[2]);

    /* Product: '<S2>/Product1' */
    G2_CJ_Plant_Export_B.Product1_j[0] = 0.0;

    /* Sum: '<S2>/Add1' incorporates:
     *  Product: '<S2>/Matrix Multiply1'
     *  Product: '<S8>/Element Product'
     *  Sum: '<S8>/Sum'
     */
    rtb_Add_dv[1] = rtb_MatrixMultiply3[1] - (rtb_MatrixMultiply3_0 *
      Integrator_RateB[2] - Integrator_RateB[0] * rtb_MatrixMultiply3_2);

    /* Product: '<S2>/Product1' */
    G2_CJ_Plant_Export_B.Product1_j[1] = 0.0;

    /* Sum: '<S2>/Add1' incorporates:
     *  Product: '<S2>/Matrix Multiply1'
     *  Product: '<S8>/Element Product'
     *  Sum: '<S8>/Sum'
     */
    rtb_Add_dv[2] = rtb_MatrixMultiply3[2] - (Integrator_RateB[0] *
      rtb_MatrixMultiply3_1 - rtb_MatrixMultiply3_0 * Integrator_RateB[1]);

    /* Product: '<S2>/Product1' incorporates:
     *  Product: '<S2>/Product'
     */
    G2_CJ_Plant_Export_B.Product1_j[2] = 0.0;
    rtb_Atan = G2_CJ_Plant_Export_B.Product1_j[0];
    rtb_Atan2 = G2_CJ_Plant_Export_B.Product1_j[1];
    rtb_Sqrt = G2_CJ_Plant_Export_B.Product1_j[2];
    for (i = 0; i < 3; i++) {
      _mm_storeu_pd(&tmp_8[0], _mm_add_pd(_mm_mul_pd(_mm_loadu_pd
        (&G2_CJ_Plant_Export_ConstB.Product[3 * i]), _mm_set1_pd(rtb_Add_dv[i])),
        _mm_set_pd(rtb_Atan2, rtb_Atan)));
      rtb_Atan = tmp_8[0];
      rtb_Atan2 = tmp_8[1];
      rtb_Sqrt += G2_CJ_Plant_Export_ConstB.Product[3 * i + 2] * rtb_Add_dv[i];
    }

    G2_CJ_Plant_Export_B.Product1_j[2] = rtb_Sqrt;
    G2_CJ_Plant_Export_B.Product1_j[1] = rtb_Atan2;
    G2_CJ_Plant_Export_B.Product1_j[0] = rtb_Atan;

    /* MATLAB Function: '<S2>/MATLAB Function' */
    rtb_Atan = tan(absxk);
    rtb_Transpose1[0] = 1.0;
    rtb_Transpose1[3] = rtb_MatrixMultiply2_tmp * rtb_Atan;
    rtb_Transpose1[6] = rtb_PosGPS_vec_idx_2_tmp * rtb_Atan;
    rtb_Transpose1[1] = 0.0;
    rtb_Transpose1[4] = rtb_PosGPS_vec_idx_2_tmp;
    rtb_Transpose1[7] = -rtb_MatrixMultiply2_tmp;
    rtb_Transpose1[2] = 0.0;
    rtb_Integrator_VelB_tmp = 1.0 / rtb_PosGPS_vec_idx_1_tmp;
    rtb_Transpose1[5] = rtb_Integrator_VelB_tmp * rtb_MatrixMultiply2_tmp;
    rtb_Transpose1[8] = rtb_Integrator_VelB_tmp * rtb_PosGPS_vec_idx_2_tmp;

    /* Math: '<S20>/Square2' incorporates:
     *  Math: '<S21>/Square'
     */
    rtb_Atan = rtb_Integrator_VelB[0] * rtb_Integrator_VelB[0];

    /* Math: '<S20>/Square' incorporates:
     *  Math: '<S21>/Square1'
     */
    rtb_PosGPS_vec_idx_1_tmp = rtb_Integrator_VelB[2] * rtb_Integrator_VelB[2];

    /* Sqrt: '<S20>/Sqrt' incorporates:
     *  Math: '<S20>/Square'
     *  Math: '<S20>/Square1'
     *  Math: '<S20>/Square2'
     *  Sum: '<S20>/Add'
     */
    rtb_Sqrt = sqrt((rtb_Integrator_VelB[1] * rtb_Integrator_VelB[1] + rtb_Atan)
                    + rtb_PosGPS_vec_idx_1_tmp);

    /* Trigonometry: '<S19>/Atan2' */
    rtb_Atan2 = rt_atan2d_snf(rtb_Integrator_VelB[2], rtb_Integrator_VelB[0]);

    /* Trigonometry: '<S21>/Atan' incorporates:
     *  Sqrt: '<S21>/Sqrt'
     *  Sum: '<S21>/Add'
     */
    rtb_Atan = rt_atan2d_snf(rtb_Integrator_VelB[1], sqrt
      (rtb_PosGPS_vec_idx_1_tmp + rtb_Atan));

    /* Product: '<S9>/Element Product' */
    _mm_storeu_pd(&rtb_ElementProduct_e[0], _mm_mul_pd(_mm_set_pd
      (Integrator_RateB[0], rtb_Integrator_VelB[1]), _mm_set_pd
      (rtb_Integrator_VelB[2], Integrator_RateB[2])));
    _mm_storeu_pd(&rtb_ElementProduct_e[2], _mm_mul_pd(_mm_set_pd
      (Integrator_RateB[1], rtb_Integrator_VelB[0]), _mm_set_pd
      (rtb_Integrator_VelB[2], Integrator_RateB[1])));
    _mm_storeu_pd(&rtb_ElementProduct_e[4], _mm_mul_pd(_mm_set_pd
      (Integrator_RateB[0], rtb_Integrator_VelB[0]), _mm_set_pd
      (rtb_Integrator_VelB[1], Integrator_RateB[2])));

    /* Angle2Quat: '<S2>/Rotation Angles to Quaternions' incorporates:
     *  Outport: '<Root>/state'
     *  SignalConversion generated from: '<S18>/sincos'
     */
    rtb_Gain_c = scale / 2.0;
    rtb_PosGPS_vec_idx_2_tmp = cos(rtb_Gain_c);
    rtb_MatrixMultiply2_0 = absxk / 2.0;
    rtb_MatrixMultiply2_tmp = cos(rtb_MatrixMultiply2_0);
    rtb_Gain_e = t / 2.0;
    rtb_PosGPS_vec_idx_1_tmp = cos(rtb_Gain_e);
    rtb_Gain_c = sin(rtb_Gain_c);
    rtb_MatrixMultiply2_0 = sin(rtb_MatrixMultiply2_0);
    rtb_Gain_e = sin(rtb_Gain_e);
    rtb_Integrator_VelB_tmp = rtb_PosGPS_vec_idx_2_tmp * rtb_MatrixMultiply2_tmp;
    rtb_Gain_hf = rtb_Gain_c * rtb_MatrixMultiply2_0;
    G2_CJ_Plant_Export_Y.state.q[0] = rtb_Integrator_VelB_tmp *
      rtb_PosGPS_vec_idx_1_tmp + rtb_Gain_hf * rtb_Gain_e;
    rtb_PosGPS_vec_idx_2_tmp *= rtb_MatrixMultiply2_0;
    rtb_MatrixMultiply2_tmp *= rtb_Gain_c;
    G2_CJ_Plant_Export_Y.state.q[1] = rtb_MatrixMultiply2_tmp *
      rtb_PosGPS_vec_idx_1_tmp - rtb_PosGPS_vec_idx_2_tmp * rtb_Gain_e;
    G2_CJ_Plant_Export_Y.state.q[2] = rtb_PosGPS_vec_idx_2_tmp *
      rtb_PosGPS_vec_idx_1_tmp + rtb_MatrixMultiply2_tmp * rtb_Gain_e;
    G2_CJ_Plant_Export_Y.state.q[3] = rtb_Integrator_VelB_tmp * rtb_Gain_e -
      rtb_Gain_hf * rtb_PosGPS_vec_idx_1_tmp;

    /* Outport: '<Root>/state' incorporates:
     *  BusCreator generated from: '<Root>/state'
     *  Gain: '<S11>/Gain'
     *  Gain: '<S12>/Gain'
     *  Gain: '<S13>/Gain'
     *  Gain: '<S14>/Gain'
     *  Gain: '<S15>/Gain'
     *  Product: '<S2>/Divide1'
     */
    G2_CJ_Plant_Export_Y.state.u_b_dot = G2_CJ_Plant_Export_B.Add[0];
    G2_CJ_Plant_Export_Y.state.v_b_dot = G2_CJ_Plant_Export_B.Add[1];
    G2_CJ_Plant_Export_Y.state.w_b_dot = G2_CJ_Plant_Export_B.Add[2];
    G2_CJ_Plant_Export_Y.state.p_b_dot = G2_CJ_Plant_Export_B.Product1_j[0];
    G2_CJ_Plant_Export_Y.state.q_b_dot = G2_CJ_Plant_Export_B.Product1_j[1];
    G2_CJ_Plant_Export_Y.state.r_b_dot = G2_CJ_Plant_Export_B.Product1_j[2];
    G2_CJ_Plant_Export_Y.state.x_n_dot = G2_CJ_Plant_Export_B.MatrixMultiply2[0];
    G2_CJ_Plant_Export_Y.state.y_n_dot = G2_CJ_Plant_Export_B.MatrixMultiply2[1];
    G2_CJ_Plant_Export_Y.state.z_n_dot = G2_CJ_Plant_Export_B.MatrixMultiply2[2];
    G2_CJ_Plant_Export_Y.state.u_b_mps = rtb_Integrator_VelB[0];
    G2_CJ_Plant_Export_Y.state.v_b_mps = rtb_Integrator_VelB[1];
    G2_CJ_Plant_Export_Y.state.w_b_mps = rtb_Integrator_VelB[2];
    G2_CJ_Plant_Export_Y.state.p_b_rps = Integrator_RateB[0];
    G2_CJ_Plant_Export_Y.state.q_b_rps = Integrator_RateB[1];
    G2_CJ_Plant_Export_Y.state.r_b_rps = Integrator_RateB[2];
    G2_CJ_Plant_Export_Y.state.phi_rad = scale;
    G2_CJ_Plant_Export_Y.state.theta_rad = absxk;
    G2_CJ_Plant_Export_Y.state.psi_rad = t;
    G2_CJ_Plant_Export_Y.state.phi_deg = 57.295779513082323 * scale;
    G2_CJ_Plant_Export_Y.state.theta_deg = 57.295779513082323 * absxk;
    G2_CJ_Plant_Export_Y.state.psi_deg = 57.295779513082323 * t;
    G2_CJ_Plant_Export_Y.state.x_n_m = rtb_PosGPS_vec_idx_0;
    G2_CJ_Plant_Export_Y.state.y_n_m = rtb_PosGPS_vec_idx_1;
    G2_CJ_Plant_Export_Y.state.z_n_m = rtb_PosGPS_vec_idx_2;
    G2_CJ_Plant_Export_Y.state.h_m = G2_CJ_Plant_Export_B.UnaryMinus;
    G2_CJ_Plant_Export_Y.state.V_TAS_mps = rtb_Sqrt;
    G2_CJ_Plant_Export_Y.state.Mach = rtb_Sqrt /
      G2_CJ_Plant_Export_B.SFunction_o2;
    G2_CJ_Plant_Export_Y.state.alpha_rad = rtb_Atan2;
    G2_CJ_Plant_Export_Y.state.beta_rad = rtb_Atan;
    G2_CJ_Plant_Export_Y.state.alpha_deg = 57.295779513082323 * rtb_Atan2;
    G2_CJ_Plant_Export_Y.state.beta_deg = 57.295779513082323 * rtb_Atan;

    /* Gain: '<S17>/Gain' incorporates:
     *  Math: '<S2>/Hypot'
     *  Trigonometry: '<S2>/Atan1'
     *  Trigonometry: '<S2>/Atan2'
     *  UnaryMinus: '<S2>/Unary Minus1'
     */
    _mm_storeu_pd(&tmp_8[0], _mm_mul_pd(_mm_set1_pd(57.295779513082323),
      _mm_set_pd(rt_atan2d_snf(G2_CJ_Plant_Export_B.MatrixMultiply2[1],
      G2_CJ_Plant_Export_B.MatrixMultiply2[0]), rt_atan2d_snf
                 (-G2_CJ_Plant_Export_B.MatrixMultiply2[2], rt_hypotd_snf
                  (G2_CJ_Plant_Export_B.MatrixMultiply2[1],
                   G2_CJ_Plant_Export_B.MatrixMultiply2[0])))));

    /* Outport: '<Root>/state' */
    G2_CJ_Plant_Export_Y.state.gamma_n_deg = tmp_8[0];
    G2_CJ_Plant_Export_Y.state.chi_n_deg = tmp_8[1];

    /* Product: '<S2>/Matrix Multiply3' */
    rtb_MatrixMultiply3_0 = 0.0;
    rtb_MatrixMultiply3_1 = 0.0;
    rtb_MatrixMultiply3_2 = 0.0;
    for (i = 0; i < 3; i++) {
      tmp_a = _mm_add_pd(_mm_mul_pd(_mm_loadu_pd(&rtb_Transpose1[3 * i]),
        _mm_set1_pd(Integrator_RateB[i])), _mm_set_pd(rtb_MatrixMultiply3_1,
        rtb_MatrixMultiply3_0));
      _mm_storeu_pd(&tmp_8[0], tmp_a);
      rtb_MatrixMultiply3_0 = tmp_8[0];
      rtb_MatrixMultiply3_1 = tmp_8[1];
      rtb_MatrixMultiply3_2 += rtb_Transpose1[3 * i + 2] * Integrator_RateB[i];

      /* Outport: '<Root>/state' incorporates:
       *  Concatenate: '<S24>/Vector Concatenate'
       *  Constant: '<S1>/WindDist'
       *  Product: '<S2>/Matrix Multiply4'
       *  Sum: '<S2>/Add2'
       *  Sum: '<S2>/Add4'
       *  Sum: '<S9>/Sum'
       */
      G2_CJ_Plant_Export_Y.state.WindB_vec[i] = rtb_Integrator_VelB[i] -
        ((VectorConcatenate[i + 3] * 0.0 + VectorConcatenate[i] * 0.0) +
         VectorConcatenate[i + 6] * 0.0);
      G2_CJ_Plant_Export_Y.state.Accb_mps2[i] = G2_CJ_Plant_Export_B.Add[i] -
        (rtb_ElementProduct_e[i] - rtb_ElementProduct_e[i + 3]);
    }

    /* Outport: '<Root>/state' incorporates:
     *  Concatenate: '<S24>/Vector Concatenate'
     *  Product: '<S2>/Matrix Multiply3'
     *  SignalConversion generated from: '<Root>/state'
     */
    G2_CJ_Plant_Export_Y.state.phi_dot = rtb_MatrixMultiply3_0;
    G2_CJ_Plant_Export_Y.state.theta_dot = rtb_MatrixMultiply3_1;
    G2_CJ_Plant_Export_Y.state.psi_dot = rtb_MatrixMultiply3_2;
    G2_CJ_Plant_Export_Y.state.PosGPS_vec[0] = rtb_FlatEarthtoLLA1_o1_idx_0;
    G2_CJ_Plant_Export_Y.state.PosGPS_vec[1] = rtb_FlatEarthtoLLA1_o1_idx_1;
    G2_CJ_Plant_Export_Y.state.PosGPS_vec[2] = rtb_FlatEarthtoLLA1_o2;
    G2_CJ_Plant_Export_Y.state.gravity_vec[0] =
      G2_CJ_Plant_Export_B.MatrixConcatenate[0];
    G2_CJ_Plant_Export_Y.state.gravity_vec[1] =
      G2_CJ_Plant_Export_B.MatrixConcatenate[1];
    G2_CJ_Plant_Export_Y.state.gravity_vec[2] =
      G2_CJ_Plant_Export_B.MatrixConcatenate[2];
    memcpy(&G2_CJ_Plant_Export_Y.state.DCM_n2b[0], &VectorConcatenate[0], 9U *
           sizeof(real_T));

    /* Outport: '<Root>/atmosphere' incorporates:
     *  BusCreator generated from: '<Root>/atmosphere'
     */
    G2_CJ_Plant_Export_Y.atmosphere.Temperature_K =
      G2_CJ_Plant_Export_B.SFunction_o1;
    G2_CJ_Plant_Export_Y.atmosphere.SoundSpeed_mps =
      G2_CJ_Plant_Export_B.SFunction_o2;
    G2_CJ_Plant_Export_Y.atmosphere.AirPressure_Pa =
      G2_CJ_Plant_Export_B.SFunction_o3;
    G2_CJ_Plant_Export_Y.atmosphere.AirDensity_kgpm3 =
      G2_CJ_Plant_Export_B.SFunction_o4;

    /* Outport: '<Root>/force_moment' incorporates:
     *  BusCreator generated from: '<Root>/force_moment'
     */
    G2_CJ_Plant_Export_Y.force_moment.F_b_N[0] = rtb_F_b_N[0];
    G2_CJ_Plant_Export_Y.force_moment.M_b_Nm[0] = rtb_MatrixMultiply3[0];
    G2_CJ_Plant_Export_Y.force_moment.F_b_N[1] = rtb_F_b_N[1];
    G2_CJ_Plant_Export_Y.force_moment.M_b_Nm[1] = rtb_MatrixMultiply3[1];
    G2_CJ_Plant_Export_Y.force_moment.F_b_N[2] = rtb_F_b_N[2];
    G2_CJ_Plant_Export_Y.force_moment.M_b_Nm[2] = rtb_MatrixMultiply3[2];
    if (tmp_0) {
      /* Outport: '<Root>/rpm' incorporates:
       *  BusCreator generated from: '<Root>/rpm'
       */
      G2_CJ_Plant_Export_Y.rpm.RPM1 = rtb_Switch;
      G2_CJ_Plant_Export_Y.rpm.RPM2 = rtb_Switch_k;
      G2_CJ_Plant_Export_Y.rpm.RPM3 = rtb_Switch_fw;
      G2_CJ_Plant_Export_Y.rpm.RPM4 = rtb_Switch_g;
    }

    /* MATLAB Function: '<S25>/MATLAB Function1' */
    tmp_2[0] = 0.0;
    tmp_a = _mm_set1_pd(0.5);
    _mm_storeu_pd(&tmp_8[0], _mm_mul_pd(tmp_a, _mm_set_pd(-Integrator_RateB[1],
      -Integrator_RateB[0])));
    tmp_2[4] = tmp_8[0];
    tmp_2[8] = tmp_8[1];
    _mm_storeu_pd(&tmp_8[0], _mm_mul_pd(tmp_a, _mm_set_pd(Integrator_RateB[0],
      -Integrator_RateB[2])));
    tmp_2[12] = tmp_8[0];
    tmp_2[1] = tmp_8[1];
    tmp_2[5] = 0.0;
    _mm_storeu_pd(&tmp_8[0], _mm_mul_pd(tmp_a, _mm_set_pd(-Integrator_RateB[1],
      Integrator_RateB[2])));
    tmp_2[9] = tmp_8[0];
    tmp_2[13] = tmp_8[1];
    _mm_storeu_pd(&tmp_8[0], _mm_mul_pd(tmp_a, _mm_set_pd(-Integrator_RateB[2],
      Integrator_RateB[1])));
    tmp_2[2] = tmp_8[0];
    tmp_2[6] = tmp_8[1];
    tmp_2[10] = 0.0;
    _mm_storeu_pd(&tmp_8[0], _mm_mul_pd(tmp_a, _mm_set_pd(Integrator_RateB[2],
      Integrator_RateB[0])));
    tmp_2[14] = tmp_8[0];
    tmp_2[3] = tmp_8[1];
    _mm_storeu_pd(&tmp_8[0], _mm_mul_pd(tmp_a, _mm_set_pd(-Integrator_RateB[0],
      Integrator_RateB[1])));
    tmp_2[7] = tmp_8[0];
    tmp_2[11] = tmp_8[1];
    tmp_2[15] = 0.0;
    rtb_Gain_hf = 0.0;
    tmp_3 = 0.0;
    rtb_Integrator_VelB_tmp = 0.0;
    rtb_Switch = 0.0;
    for (i = 0; i < 4; i++) {
      rtb_MatrixMultiply2_tmp_0 = i << 2;
      tmp_a = _mm_set1_pd(rtb_q_norm[i]);
      tmp_9 = _mm_add_pd(_mm_mul_pd(_mm_loadu_pd
        (&tmp_2[rtb_MatrixMultiply2_tmp_0]), tmp_a), _mm_set_pd(tmp_3,
        rtb_Gain_hf));
      _mm_storeu_pd(&tmp_8[0], tmp_9);
      rtb_Gain_hf = tmp_8[0];
      tmp_3 = tmp_8[1];
      tmp_a = _mm_add_pd(_mm_mul_pd(_mm_loadu_pd
        (&tmp_2[rtb_MatrixMultiply2_tmp_0 + 2]), tmp_a), _mm_set_pd(rtb_Switch,
        rtb_Integrator_VelB_tmp));
      _mm_storeu_pd(&tmp_8[0], tmp_a);
      rtb_Integrator_VelB_tmp = tmp_8[0];
      rtb_Switch = tmp_8[1];
    }

    G2_CJ_Plant_Export_B.dq[0] = rtb_Gain_hf;
    G2_CJ_Plant_Export_B.dq[1] = tmp_3;
    G2_CJ_Plant_Export_B.dq[2] = rtb_Integrator_VelB_tmp;
    G2_CJ_Plant_Export_B.dq[3] = rtb_Switch;

    /* End of MATLAB Function: '<S25>/MATLAB Function1' */
    if (tmp_1) {
      /* If: '<S42>/If1' */
      rtAction = -1;
      if (tmp) {
        G2_CJ_Plant_Export_DW.If1_ActiveSubsystem = -1;
      } else {
        rtAction = G2_CJ_Plant_Export_DW.If1_ActiveSubsystem;
      }

      if (rtAction == 0) {
        /* Outputs for IfAction SubSystem: '<S42>/If Warning//Error' incorporates:
         *  ActionPort: '<S66>/if'
         */
        G2_CJ_Plant_Expo_IfWarningError(VectorConcatenate, 1,
          4.4408920985006262E-16);

        /* End of Outputs for SubSystem: '<S42>/If Warning//Error' */
      }

      /* If: '<S83>/If1' */
      rtAction = -1;
      if (tmp) {
        G2_CJ_Plant_Export_DW.If1_ActiveSubsystem_h = -1;
      } else {
        rtAction = G2_CJ_Plant_Export_DW.If1_ActiveSubsystem_h;
      }

      if (rtAction == 0) {
        /* Outputs for IfAction SubSystem: '<S83>/If Warning//Error' incorporates:
         *  ActionPort: '<S107>/if'
         */
        G2_CJ_Plant_Expo_IfWarningError(VectorConcatenate_m, 1,
          4.4408920985006262E-16);

        /* End of Outputs for SubSystem: '<S83>/If Warning//Error' */
      }
    }

    /* TransportDelay: '<S149>/delayed_target ' */
    rtb_Switch_k = rt_TDelayInterpolate(G2_CJ_Plant_Export_M->Timing.t[0] -
      0.017999999999998906,G2_CJ_Plant_Export_DW.delayed_target_RWORK[0],(real_T
      *)G2_CJ_Plant_Export_DW.delayed_target_PWORK[0],
      G2_CJ_Plant_Export_DW.delayed_target_IWORK[3],
      &G2_CJ_Plant_Export_DW.delayed_target_IWORK[2],
      G2_CJ_Plant_Export_DW.delayed_target_IWORK[0],
      G2_CJ_Plant_Export_DW.delayed_target_IWORK[1],0.0,false,rtmIsMinorTimeStep
      (G2_CJ_Plant_Export_M) && (((real_T *)
      G2_CJ_Plant_Export_DW.delayed_target_PWORK[0])
      [G2_CJ_Plant_Export_DW.delayed_target_IWORK[1] +
      G2_CJ_Plant_Export_DW.delayed_target_IWORK[3]] ==
      G2_CJ_Plant_Export_M->Timing.t[0]));

    /* TransportDelay: '<S149>/startup_delay_target ' */
    rtb_Switch = rt_TDelayInterpolate(G2_CJ_Plant_Export_M->Timing.t[0] - 0.35,
      G2_CJ_Plant_Export_DW.startup_delay_target_RWORK[0],(real_T *)
      G2_CJ_Plant_Export_DW.startup_delay_target_PWORK[0],
      G2_CJ_Plant_Export_DW.startup_delay_target_IWORK[3],
      &G2_CJ_Plant_Export_DW.startup_delay_target_IWORK[2],
      G2_CJ_Plant_Export_DW.startup_delay_target_IWORK[0],
      G2_CJ_Plant_Export_DW.startup_delay_target_IWORK[1],0.0,false,
      rtmIsMinorTimeStep(G2_CJ_Plant_Export_M) && (((real_T *)
      G2_CJ_Plant_Export_DW.startup_delay_target_PWORK[0])
      [G2_CJ_Plant_Export_DW.startup_delay_target_IWORK[1] +
      G2_CJ_Plant_Export_DW.startup_delay_target_IWORK[3]] ==
      G2_CJ_Plant_Export_M->Timing.t[0]));

    /* Switch: '<S149>/Switch' */
    if (!(Integrator > 500.0)) {
      rtb_Switch_k = rtb_Switch;
    }

    /* End of Switch: '<S149>/Switch' */

    /* Integrator: '<S151>/Integrator' */
    rtb_Switch = G2_CJ_Plant_Export_X.Integrator_CSTATE_h;

    /* Sum: '<S151>/Add' incorporates:
     *  Integrator: '<S151>/Integrator'
     */
    rtb_Switch_fw = rtb_Switch_k - G2_CJ_Plant_Export_X.Integrator_CSTATE_h;

    /* TransportDelay: '<S149>/delayed_throttle' */
    rtb_Switch_k = rt_TDelayInterpolate(G2_CJ_Plant_Export_M->Timing.t[0] -
      0.017999999999998906,G2_CJ_Plant_Export_DW.delayed_throttle_RWORK[0],
      (real_T *)G2_CJ_Plant_Export_DW.delayed_throttle_PWORK[0],
      G2_CJ_Plant_Export_DW.delayed_throttle_IWORK[3],
      &G2_CJ_Plant_Export_DW.delayed_throttle_IWORK[2],
      G2_CJ_Plant_Export_DW.delayed_throttle_IWORK[0],
      G2_CJ_Plant_Export_DW.delayed_throttle_IWORK[1],0.0,false,
      rtmIsMinorTimeStep(G2_CJ_Plant_Export_M) && (((real_T *)
      G2_CJ_Plant_Export_DW.delayed_throttle_PWORK[0])
      [G2_CJ_Plant_Export_DW.delayed_throttle_IWORK[1] +
      G2_CJ_Plant_Export_DW.delayed_throttle_IWORK[3]] ==
      G2_CJ_Plant_Export_M->Timing.t[0]));

    /* TransportDelay: '<S149>/startup_delay_throttle' */
    rtb_startup_delay_throttle = rt_TDelayInterpolate
      (G2_CJ_Plant_Export_M->Timing.t[0] - 0.35,
       G2_CJ_Plant_Export_DW.startup_delay_throttle_RWORK[0],(real_T *)
       G2_CJ_Plant_Export_DW.startup_delay_throttle_PWORK[0],
       G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK[3],
       &G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK[2],
       G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK[0],
       G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK[1],0.0,false,
       rtmIsMinorTimeStep(G2_CJ_Plant_Export_M) && (((real_T *)
         G2_CJ_Plant_Export_DW.startup_delay_throttle_PWORK[0])
        [G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK[1] +
        G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK[3]] ==
        G2_CJ_Plant_Export_M->Timing.t[0]));

    /* Switch: '<S149>/Switch1' */
    if (Integrator > 500.0) {
      rtb_startup_delay_throttle = rtb_Switch_k;
    }

    /* Switch: '<S151>/Switch' incorporates:
     *  Constant: '<S151>/Constant'
     *  Constant: '<S151>/Constant1'
     *  Switch: '<S149>/Switch1'
     */
    if (rtb_startup_delay_throttle > 0.040441377924248616) {
      rtb_Integrator_VelB_tmp = 0.0069930069930068438;
    } else {
      rtb_Integrator_VelB_tmp = 0.35;
    }

    /* Product: '<S151>/Divide1' incorporates:
     *  Constant: '<S151>/Constant2'
     *  Product: '<S151>/Divide'
     *  Switch: '<S151>/Switch'
     */
    G2_CJ_Plant_Export_B.Saturation = 1.0 / rtb_Integrator_VelB_tmp *
      rtb_Switch_fw;

    /* Saturate: '<S151>/Saturation' */
    if (G2_CJ_Plant_Export_B.Saturation > 68127.0000000037) {
      /* Product: '<S151>/Divide1' incorporates:
       *  Saturate: '<S151>/Saturation'
       */
      G2_CJ_Plant_Export_B.Saturation = 68127.0000000037;
    } else if (G2_CJ_Plant_Export_B.Saturation < -78341.500000001659) {
      /* Product: '<S151>/Divide1' incorporates:
       *  Saturate: '<S151>/Saturation'
       */
      G2_CJ_Plant_Export_B.Saturation = -78341.500000001659;
    }

    /* End of Saturate: '<S151>/Saturation' */

    /* Product: '<S152>/Divide' incorporates:
     *  Constant: '<S152>/Constant1'
     *  Sum: '<S152>/Add'
     */
    G2_CJ_Plant_Export_B.Divide = (rtb_Switch - Integrator) /
      0.0069930069930068438;

    /* MATLAB Function: '<S150>/VoltageCorrection' incorporates:
     *  Constant: '<S5>/Constant'
     *  Inport: '<Root>/motor1'
     *  Lookup_n-D: '<S150>/VoltageExponent'
     */
    G2_CJ_Plant_E_VoltageCorrection(look1_binlcapw(G2_CJ_Plant_Export_U.pwm1,
      G2_CJ_Plant_Export_ConstP.pooled46, G2_CJ_Plant_Export_ConstP.pooled45, 2U),
      48.0, &rtb_Switch);

    /* Product: '<S150>/ApplyVoltage' incorporates:
     *  Inport: '<Root>/motor1'
     *  Lookup_n-D: '<S150>/BaseRPM_48V'
     */
    G2_CJ_Plant_Export_B.ApplyVoltage = look1_binlcapw(G2_CJ_Plant_Export_U.pwm1,
      G2_CJ_Plant_Export_ConstP.pooled44, G2_CJ_Plant_Export_ConstP.pooled43,
      15U) * rtb_Switch;

    /* TransportDelay: '<S155>/delayed_target ' */
    rtb_Switch_k = rt_TDelayInterpolate(G2_CJ_Plant_Export_M->Timing.t[0] -
      0.017999999999998906,G2_CJ_Plant_Export_DW.delayed_target_RWORK_p[0],
      (real_T *)G2_CJ_Plant_Export_DW.delayed_target_PWORK_c[0],
      G2_CJ_Plant_Export_DW.delayed_target_IWORK_e[3],
      &G2_CJ_Plant_Export_DW.delayed_target_IWORK_e[2],
      G2_CJ_Plant_Export_DW.delayed_target_IWORK_e[0],
      G2_CJ_Plant_Export_DW.delayed_target_IWORK_e[1],0.0,false,
      rtmIsMinorTimeStep(G2_CJ_Plant_Export_M) && (((real_T *)
      G2_CJ_Plant_Export_DW.delayed_target_PWORK_c[0])
      [G2_CJ_Plant_Export_DW.delayed_target_IWORK_e[1] +
      G2_CJ_Plant_Export_DW.delayed_target_IWORK_e[3]] ==
      G2_CJ_Plant_Export_M->Timing.t[0]));

    /* TransportDelay: '<S155>/startup_delay_target ' */
    rtb_Switch = rt_TDelayInterpolate(G2_CJ_Plant_Export_M->Timing.t[0] - 0.35,
      G2_CJ_Plant_Export_DW.startup_delay_target_RWORK_d[0],(real_T *)
      G2_CJ_Plant_Export_DW.startup_delay_target_PWORK_j[0],
      G2_CJ_Plant_Export_DW.startup_delay_target_IWORK_d[3],
      &G2_CJ_Plant_Export_DW.startup_delay_target_IWORK_d[2],
      G2_CJ_Plant_Export_DW.startup_delay_target_IWORK_d[0],
      G2_CJ_Plant_Export_DW.startup_delay_target_IWORK_d[1],0.0,false,
      rtmIsMinorTimeStep(G2_CJ_Plant_Export_M) && (((real_T *)
      G2_CJ_Plant_Export_DW.startup_delay_target_PWORK_j[0])
      [G2_CJ_Plant_Export_DW.startup_delay_target_IWORK_d[1] +
      G2_CJ_Plant_Export_DW.startup_delay_target_IWORK_d[3]] ==
      G2_CJ_Plant_Export_M->Timing.t[0]));

    /* Switch: '<S155>/Switch' */
    if (!(z > 500.0)) {
      rtb_Switch_k = rtb_Switch;
    }

    /* End of Switch: '<S155>/Switch' */

    /* Integrator: '<S157>/Integrator' */
    rtb_Switch = G2_CJ_Plant_Export_X.Integrator_CSTATE_p;

    /* Sum: '<S157>/Add' incorporates:
     *  Integrator: '<S157>/Integrator'
     */
    rtb_Switch_fw = rtb_Switch_k - G2_CJ_Plant_Export_X.Integrator_CSTATE_p;

    /* TransportDelay: '<S155>/delayed_throttle' */
    rtb_Switch_k = rt_TDelayInterpolate(G2_CJ_Plant_Export_M->Timing.t[0] -
      0.017999999999998906,G2_CJ_Plant_Export_DW.delayed_throttle_RWORK_k[0],
      (real_T *)G2_CJ_Plant_Export_DW.delayed_throttle_PWORK_f[0],
      G2_CJ_Plant_Export_DW.delayed_throttle_IWORK_o[3],
      &G2_CJ_Plant_Export_DW.delayed_throttle_IWORK_o[2],
      G2_CJ_Plant_Export_DW.delayed_throttle_IWORK_o[0],
      G2_CJ_Plant_Export_DW.delayed_throttle_IWORK_o[1],0.0,false,
      rtmIsMinorTimeStep(G2_CJ_Plant_Export_M) && (((real_T *)
      G2_CJ_Plant_Export_DW.delayed_throttle_PWORK_f[0])
      [G2_CJ_Plant_Export_DW.delayed_throttle_IWORK_o[1] +
      G2_CJ_Plant_Export_DW.delayed_throttle_IWORK_o[3]] ==
      G2_CJ_Plant_Export_M->Timing.t[0]));

    /* TransportDelay: '<S155>/startup_delay_throttle' */
    rtb_startup_delay_throttle = rt_TDelayInterpolate
      (G2_CJ_Plant_Export_M->Timing.t[0] - 0.35,
       G2_CJ_Plant_Export_DW.startup_delay_throttle_RWORK_a[0],(real_T *)
       G2_CJ_Plant_Export_DW.startup_delay_throttle_PWORK_g[0],
       G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK_o[3],
       &G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK_o[2],
       G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK_o[0],
       G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK_o[1],0.0,false,
       rtmIsMinorTimeStep(G2_CJ_Plant_Export_M) && (((real_T *)
         G2_CJ_Plant_Export_DW.startup_delay_throttle_PWORK_g[0])
        [G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK_o[1] +
        G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK_o[3]] ==
        G2_CJ_Plant_Export_M->Timing.t[0]));

    /* Switch: '<S155>/Switch1' */
    if (z > 500.0) {
      rtb_startup_delay_throttle = rtb_Switch_k;
    }

    /* Switch: '<S157>/Switch' incorporates:
     *  Constant: '<S157>/Constant'
     *  Constant: '<S157>/Constant1'
     *  Switch: '<S155>/Switch1'
     */
    if (rtb_startup_delay_throttle > 0.040441377924248616) {
      rtb_Integrator_VelB_tmp = 0.0069930069930068438;
    } else {
      rtb_Integrator_VelB_tmp = 0.35;
    }

    /* Product: '<S157>/Divide1' incorporates:
     *  Constant: '<S157>/Constant2'
     *  Product: '<S157>/Divide'
     *  Switch: '<S157>/Switch'
     */
    G2_CJ_Plant_Export_B.Saturation_f = 1.0 / rtb_Integrator_VelB_tmp *
      rtb_Switch_fw;

    /* Saturate: '<S157>/Saturation' */
    if (G2_CJ_Plant_Export_B.Saturation_f > 68127.0000000037) {
      /* Product: '<S157>/Divide1' incorporates:
       *  Saturate: '<S157>/Saturation'
       */
      G2_CJ_Plant_Export_B.Saturation_f = 68127.0000000037;
    } else if (G2_CJ_Plant_Export_B.Saturation_f < -78341.500000001659) {
      /* Product: '<S157>/Divide1' incorporates:
       *  Saturate: '<S157>/Saturation'
       */
      G2_CJ_Plant_Export_B.Saturation_f = -78341.500000001659;
    }

    /* End of Saturate: '<S157>/Saturation' */

    /* Product: '<S158>/Divide' incorporates:
     *  Constant: '<S158>/Constant1'
     *  Sum: '<S158>/Add'
     */
    G2_CJ_Plant_Export_B.Divide_a = (rtb_Switch - z) / 0.0069930069930068438;

    /* MATLAB Function: '<S156>/VoltageCorrection' incorporates:
     *  Constant: '<S5>/Constant'
     *  Inport: '<Root>/motor2'
     *  Lookup_n-D: '<S156>/VoltageExponent'
     */
    G2_CJ_Plant_E_VoltageCorrection(look1_binlcapw(G2_CJ_Plant_Export_U.pwm2,
      G2_CJ_Plant_Export_ConstP.pooled46, G2_CJ_Plant_Export_ConstP.pooled45, 2U),
      48.0, &rtb_Switch);

    /* Product: '<S156>/ApplyVoltage' incorporates:
     *  Inport: '<Root>/motor2'
     *  Lookup_n-D: '<S156>/BaseRPM_48V'
     */
    G2_CJ_Plant_Export_B.ApplyVoltage_l = look1_binlcapw
      (G2_CJ_Plant_Export_U.pwm2, G2_CJ_Plant_Export_ConstP.pooled44,
       G2_CJ_Plant_Export_ConstP.pooled43, 15U) * rtb_Switch;

    /* TransportDelay: '<S161>/delayed_target ' */
    rtb_Switch_k = rt_TDelayInterpolate(G2_CJ_Plant_Export_M->Timing.t[0] -
      0.017999999999998906,G2_CJ_Plant_Export_DW.delayed_target_RWORK_n[0],
      (real_T *)G2_CJ_Plant_Export_DW.delayed_target_PWORK_g[0],
      G2_CJ_Plant_Export_DW.delayed_target_IWORK_f[3],
      &G2_CJ_Plant_Export_DW.delayed_target_IWORK_f[2],
      G2_CJ_Plant_Export_DW.delayed_target_IWORK_f[0],
      G2_CJ_Plant_Export_DW.delayed_target_IWORK_f[1],0.0,false,
      rtmIsMinorTimeStep(G2_CJ_Plant_Export_M) && (((real_T *)
      G2_CJ_Plant_Export_DW.delayed_target_PWORK_g[0])
      [G2_CJ_Plant_Export_DW.delayed_target_IWORK_f[1] +
      G2_CJ_Plant_Export_DW.delayed_target_IWORK_f[3]] ==
      G2_CJ_Plant_Export_M->Timing.t[0]));

    /* TransportDelay: '<S161>/startup_delay_target ' */
    rtb_Switch = rt_TDelayInterpolate(G2_CJ_Plant_Export_M->Timing.t[0] - 0.35,
      G2_CJ_Plant_Export_DW.startup_delay_target_RWORK_h[0],(real_T *)
      G2_CJ_Plant_Export_DW.startup_delay_target_PWORK_a[0],
      G2_CJ_Plant_Export_DW.startup_delay_target_IWORK_m[3],
      &G2_CJ_Plant_Export_DW.startup_delay_target_IWORK_m[2],
      G2_CJ_Plant_Export_DW.startup_delay_target_IWORK_m[0],
      G2_CJ_Plant_Export_DW.startup_delay_target_IWORK_m[1],0.0,false,
      rtmIsMinorTimeStep(G2_CJ_Plant_Export_M) && (((real_T *)
      G2_CJ_Plant_Export_DW.startup_delay_target_PWORK_a[0])
      [G2_CJ_Plant_Export_DW.startup_delay_target_IWORK_m[1] +
      G2_CJ_Plant_Export_DW.startup_delay_target_IWORK_m[3]] ==
      G2_CJ_Plant_Export_M->Timing.t[0]));

    /* Switch: '<S161>/Switch' */
    if (!(Sum_n > 500.0)) {
      rtb_Switch_k = rtb_Switch;
    }

    /* End of Switch: '<S161>/Switch' */

    /* Integrator: '<S163>/Integrator' */
    rtb_Switch = G2_CJ_Plant_Export_X.Integrator_CSTATE_g;

    /* Sum: '<S163>/Add' incorporates:
     *  Integrator: '<S163>/Integrator'
     */
    rtb_Switch_fw = rtb_Switch_k - G2_CJ_Plant_Export_X.Integrator_CSTATE_g;

    /* TransportDelay: '<S161>/delayed_throttle' */
    rtb_Switch_k = rt_TDelayInterpolate(G2_CJ_Plant_Export_M->Timing.t[0] -
      0.017999999999998906,G2_CJ_Plant_Export_DW.delayed_throttle_RWORK_ka[0],
      (real_T *)G2_CJ_Plant_Export_DW.delayed_throttle_PWORK_l[0],
      G2_CJ_Plant_Export_DW.delayed_throttle_IWORK_i[3],
      &G2_CJ_Plant_Export_DW.delayed_throttle_IWORK_i[2],
      G2_CJ_Plant_Export_DW.delayed_throttle_IWORK_i[0],
      G2_CJ_Plant_Export_DW.delayed_throttle_IWORK_i[1],0.0,false,
      rtmIsMinorTimeStep(G2_CJ_Plant_Export_M) && (((real_T *)
      G2_CJ_Plant_Export_DW.delayed_throttle_PWORK_l[0])
      [G2_CJ_Plant_Export_DW.delayed_throttle_IWORK_i[1] +
      G2_CJ_Plant_Export_DW.delayed_throttle_IWORK_i[3]] ==
      G2_CJ_Plant_Export_M->Timing.t[0]));

    /* TransportDelay: '<S161>/startup_delay_throttle' */
    rtb_startup_delay_throttle = rt_TDelayInterpolate
      (G2_CJ_Plant_Export_M->Timing.t[0] - 0.35,
       G2_CJ_Plant_Export_DW.startup_delay_throttle_RWORK_e[0],(real_T *)
       G2_CJ_Plant_Export_DW.startup_delay_throttle_PWORK_k[0],
       G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK_j[3],
       &G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK_j[2],
       G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK_j[0],
       G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK_j[1],0.0,false,
       rtmIsMinorTimeStep(G2_CJ_Plant_Export_M) && (((real_T *)
         G2_CJ_Plant_Export_DW.startup_delay_throttle_PWORK_k[0])
        [G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK_j[1] +
        G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK_j[3]] ==
        G2_CJ_Plant_Export_M->Timing.t[0]));

    /* Switch: '<S161>/Switch1' */
    if (Sum_n > 500.0) {
      rtb_startup_delay_throttle = rtb_Switch_k;
    }

    /* Switch: '<S163>/Switch' incorporates:
     *  Constant: '<S163>/Constant'
     *  Constant: '<S163>/Constant1'
     *  Switch: '<S161>/Switch1'
     */
    if (rtb_startup_delay_throttle > 0.040441377924248616) {
      rtb_Integrator_VelB_tmp = 0.0069930069930068438;
    } else {
      rtb_Integrator_VelB_tmp = 0.35;
    }

    /* Product: '<S163>/Divide1' incorporates:
     *  Constant: '<S163>/Constant2'
     *  Product: '<S163>/Divide'
     *  Switch: '<S163>/Switch'
     */
    G2_CJ_Plant_Export_B.Saturation_k = 1.0 / rtb_Integrator_VelB_tmp *
      rtb_Switch_fw;

    /* Saturate: '<S163>/Saturation' */
    if (G2_CJ_Plant_Export_B.Saturation_k > 68127.0000000037) {
      /* Product: '<S163>/Divide1' incorporates:
       *  Saturate: '<S163>/Saturation'
       */
      G2_CJ_Plant_Export_B.Saturation_k = 68127.0000000037;
    } else if (G2_CJ_Plant_Export_B.Saturation_k < -78341.500000001659) {
      /* Product: '<S163>/Divide1' incorporates:
       *  Saturate: '<S163>/Saturation'
       */
      G2_CJ_Plant_Export_B.Saturation_k = -78341.500000001659;
    }

    /* End of Saturate: '<S163>/Saturation' */

    /* Product: '<S164>/Divide' incorporates:
     *  Constant: '<S164>/Constant1'
     *  Sum: '<S164>/Add'
     */
    G2_CJ_Plant_Export_B.Divide_ai = (rtb_Switch - Sum_n) /
      0.0069930069930068438;

    /* MATLAB Function: '<S162>/VoltageCorrection' incorporates:
     *  Constant: '<S5>/Constant'
     *  Inport: '<Root>/motor3'
     *  Lookup_n-D: '<S162>/VoltageExponent'
     */
    G2_CJ_Plant_E_VoltageCorrection(look1_binlcapw(G2_CJ_Plant_Export_U.pwm3,
      G2_CJ_Plant_Export_ConstP.pooled46, G2_CJ_Plant_Export_ConstP.pooled45, 2U),
      48.0, &rtb_Switch);

    /* Product: '<S162>/ApplyVoltage' incorporates:
     *  Inport: '<Root>/motor3'
     *  Lookup_n-D: '<S162>/BaseRPM_48V'
     */
    G2_CJ_Plant_Export_B.ApplyVoltage_i = look1_binlcapw
      (G2_CJ_Plant_Export_U.pwm3, G2_CJ_Plant_Export_ConstP.pooled44,
       G2_CJ_Plant_Export_ConstP.pooled43, 15U) * rtb_Switch;

    /* TransportDelay: '<S167>/delayed_target ' */
    rtb_Switch_k = rt_TDelayInterpolate(G2_CJ_Plant_Export_M->Timing.t[0] -
      0.017999999999998906,G2_CJ_Plant_Export_DW.delayed_target_RWORK_l[0],
      (real_T *)G2_CJ_Plant_Export_DW.delayed_target_PWORK_c1[0],
      G2_CJ_Plant_Export_DW.delayed_target_IWORK_i[3],
      &G2_CJ_Plant_Export_DW.delayed_target_IWORK_i[2],
      G2_CJ_Plant_Export_DW.delayed_target_IWORK_i[0],
      G2_CJ_Plant_Export_DW.delayed_target_IWORK_i[1],0.0,false,
      rtmIsMinorTimeStep(G2_CJ_Plant_Export_M) && (((real_T *)
      G2_CJ_Plant_Export_DW.delayed_target_PWORK_c1[0])
      [G2_CJ_Plant_Export_DW.delayed_target_IWORK_i[1] +
      G2_CJ_Plant_Export_DW.delayed_target_IWORK_i[3]] ==
      G2_CJ_Plant_Export_M->Timing.t[0]));

    /* TransportDelay: '<S167>/startup_delay_target ' */
    rtb_Switch = rt_TDelayInterpolate(G2_CJ_Plant_Export_M->Timing.t[0] - 0.35,
      G2_CJ_Plant_Export_DW.startup_delay_target_RWORK_m[0],(real_T *)
      G2_CJ_Plant_Export_DW.startup_delay_target_PWORK_d[0],
      G2_CJ_Plant_Export_DW.startup_delay_target_IWORK_i[3],
      &G2_CJ_Plant_Export_DW.startup_delay_target_IWORK_i[2],
      G2_CJ_Plant_Export_DW.startup_delay_target_IWORK_i[0],
      G2_CJ_Plant_Export_DW.startup_delay_target_IWORK_i[1],0.0,false,
      rtmIsMinorTimeStep(G2_CJ_Plant_Export_M) && (((real_T *)
      G2_CJ_Plant_Export_DW.startup_delay_target_PWORK_d[0])
      [G2_CJ_Plant_Export_DW.startup_delay_target_IWORK_i[1] +
      G2_CJ_Plant_Export_DW.startup_delay_target_IWORK_i[3]] ==
      G2_CJ_Plant_Export_M->Timing.t[0]));

    /* Switch: '<S167>/Switch' */
    if (!(rtb_Gain_jr > 500.0)) {
      rtb_Switch_k = rtb_Switch;
    }

    /* End of Switch: '<S167>/Switch' */

    /* Integrator: '<S169>/Integrator' */
    rtb_Switch = G2_CJ_Plant_Export_X.Integrator_CSTATE_d;

    /* Sum: '<S169>/Add' incorporates:
     *  Integrator: '<S169>/Integrator'
     */
    rtb_Switch_fw = rtb_Switch_k - G2_CJ_Plant_Export_X.Integrator_CSTATE_d;

    /* TransportDelay: '<S167>/delayed_throttle' */
    rtb_Switch_k = rt_TDelayInterpolate(G2_CJ_Plant_Export_M->Timing.t[0] -
      0.017999999999998906,G2_CJ_Plant_Export_DW.delayed_throttle_RWORK_j[0],
      (real_T *)G2_CJ_Plant_Export_DW.delayed_throttle_PWORK_o[0],
      G2_CJ_Plant_Export_DW.delayed_throttle_IWORK_m[3],
      &G2_CJ_Plant_Export_DW.delayed_throttle_IWORK_m[2],
      G2_CJ_Plant_Export_DW.delayed_throttle_IWORK_m[0],
      G2_CJ_Plant_Export_DW.delayed_throttle_IWORK_m[1],0.0,false,
      rtmIsMinorTimeStep(G2_CJ_Plant_Export_M) && (((real_T *)
      G2_CJ_Plant_Export_DW.delayed_throttle_PWORK_o[0])
      [G2_CJ_Plant_Export_DW.delayed_throttle_IWORK_m[1] +
      G2_CJ_Plant_Export_DW.delayed_throttle_IWORK_m[3]] ==
      G2_CJ_Plant_Export_M->Timing.t[0]));

    /* TransportDelay: '<S167>/startup_delay_throttle' */
    rtb_startup_delay_throttle = rt_TDelayInterpolate
      (G2_CJ_Plant_Export_M->Timing.t[0] - 0.35,
       G2_CJ_Plant_Export_DW.startup_delay_throttle_RWORK_ai[0],(real_T *)
       G2_CJ_Plant_Export_DW.startup_delay_throttle_PWORK_f[0],
       G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK_c[3],
       &G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK_c[2],
       G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK_c[0],
       G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK_c[1],0.0,false,
       rtmIsMinorTimeStep(G2_CJ_Plant_Export_M) && (((real_T *)
         G2_CJ_Plant_Export_DW.startup_delay_throttle_PWORK_f[0])
        [G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK_c[1] +
        G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK_c[3]] ==
        G2_CJ_Plant_Export_M->Timing.t[0]));

    /* Switch: '<S167>/Switch1' */
    if (rtb_Gain_jr > 500.0) {
      rtb_startup_delay_throttle = rtb_Switch_k;
    }

    /* Switch: '<S169>/Switch' incorporates:
     *  Constant: '<S169>/Constant'
     *  Constant: '<S169>/Constant1'
     *  Switch: '<S167>/Switch1'
     */
    if (rtb_startup_delay_throttle > 0.040441377924248616) {
      rtb_Integrator_VelB_tmp = 0.0069930069930068438;
    } else {
      rtb_Integrator_VelB_tmp = 0.35;
    }

    /* Product: '<S169>/Divide1' incorporates:
     *  Constant: '<S169>/Constant2'
     *  Product: '<S169>/Divide'
     *  Switch: '<S169>/Switch'
     */
    G2_CJ_Plant_Export_B.Saturation_e = 1.0 / rtb_Integrator_VelB_tmp *
      rtb_Switch_fw;

    /* Saturate: '<S169>/Saturation' */
    if (G2_CJ_Plant_Export_B.Saturation_e > 68127.0000000037) {
      /* Product: '<S169>/Divide1' incorporates:
       *  Saturate: '<S169>/Saturation'
       */
      G2_CJ_Plant_Export_B.Saturation_e = 68127.0000000037;
    } else if (G2_CJ_Plant_Export_B.Saturation_e < -78341.500000001659) {
      /* Product: '<S169>/Divide1' incorporates:
       *  Saturate: '<S169>/Saturation'
       */
      G2_CJ_Plant_Export_B.Saturation_e = -78341.500000001659;
    }

    /* End of Saturate: '<S169>/Saturation' */

    /* Product: '<S170>/Divide' incorporates:
     *  Constant: '<S170>/Constant1'
     *  Sum: '<S170>/Add'
     */
    G2_CJ_Plant_Export_B.Divide_n = (rtb_Switch - rtb_Gain_jr) /
      0.0069930069930068438;

    /* MATLAB Function: '<S168>/VoltageCorrection' incorporates:
     *  Constant: '<S5>/Constant'
     *  Inport: '<Root>/motor4'
     *  Lookup_n-D: '<S168>/VoltageExponent'
     */
    G2_CJ_Plant_E_VoltageCorrection(look1_binlcapw(G2_CJ_Plant_Export_U.pwm4,
      G2_CJ_Plant_Export_ConstP.pooled46, G2_CJ_Plant_Export_ConstP.pooled45, 2U),
      48.0, &rtb_Switch);

    /* Product: '<S168>/ApplyVoltage' incorporates:
     *  Inport: '<Root>/motor4'
     *  Lookup_n-D: '<S168>/BaseRPM_48V'
     */
    G2_CJ_Plant_Export_B.ApplyVoltage_o = look1_binlcapw
      (G2_CJ_Plant_Export_U.pwm4, G2_CJ_Plant_Export_ConstP.pooled44,
       G2_CJ_Plant_Export_ConstP.pooled43, 15U) * rtb_Switch;
  }

  if (rtmIsMajorTimeStep(G2_CJ_Plant_Export_M)) {
    real_T tmp;

    /* Update for Integrator: '<S25>/Integrator4' */
    G2_CJ_Plant_Export_DW.Integrator4_DWORK1 = false;

    /* Update for Integrator: '<S2>/Integrator_PosE' */
    G2_CJ_Plant_Export_DW.Integrator_PosE_DWORK1 = false;

    /* Update for Integrator: '<S2>/Integrator_RateB' */
    G2_CJ_Plant_Export_DW.Integrator_RateB_DWORK1 = false;

    /* Update for Integrator: '<S2>/Integrator_VelB' */
    G2_CJ_Plant_Export_DW.Integrator_VelB_DWORK1 = false;

    /* Update for TransportDelay: '<S149>/delayed_target ' incorporates:
     *  TransportDelay: '<S149>/delayed_throttle'
     *  TransportDelay: '<S149>/startup_delay_target '
     *  TransportDelay: '<S149>/startup_delay_throttle'
     *  TransportDelay: '<S155>/delayed_target '
     *  TransportDelay: '<S155>/delayed_throttle'
     *  TransportDelay: '<S155>/startup_delay_target '
     *  TransportDelay: '<S155>/startup_delay_throttle'
     *  TransportDelay: '<S161>/delayed_target '
     *  TransportDelay: '<S161>/delayed_throttle'
     *  TransportDelay: '<S161>/startup_delay_target '
     *  TransportDelay: '<S161>/startup_delay_throttle'
     *  TransportDelay: '<S167>/delayed_target '
     *  TransportDelay: '<S167>/delayed_throttle'
     *  TransportDelay: '<S167>/startup_delay_target '
     *  TransportDelay: '<S167>/startup_delay_throttle'
     */
    if (G2_CJ_Plant_Export_DW.delayed_target_IWORK[1] <
        G2_CJ_Plant_Export_DW.delayed_target_IWORK[3] - 1) {
      G2_CJ_Plant_Export_DW.delayed_target_IWORK[1]++;
    } else {
      G2_CJ_Plant_Export_DW.delayed_target_IWORK[1] = 0;
    }

    if (G2_CJ_Plant_Export_DW.delayed_target_IWORK[0] ==
        G2_CJ_Plant_Export_DW.delayed_target_IWORK[1]) {
      if (G2_CJ_Plant_Export_DW.delayed_target_IWORK[0] <
          G2_CJ_Plant_Export_DW.delayed_target_IWORK[3] - 1) {
        G2_CJ_Plant_Export_DW.delayed_target_IWORK[0]++;
      } else {
        G2_CJ_Plant_Export_DW.delayed_target_IWORK[0] = 0;
      }
    }

    ((real_T *)G2_CJ_Plant_Export_DW.delayed_target_PWORK[0])
      [G2_CJ_Plant_Export_DW.delayed_target_IWORK[1]] =
      G2_CJ_Plant_Export_B.ApplyVoltage;
    tmp = G2_CJ_Plant_Export_M->Timing.t[0];
    ((real_T *)G2_CJ_Plant_Export_DW.delayed_target_PWORK[0])
      [G2_CJ_Plant_Export_DW.delayed_target_IWORK[1] +
      G2_CJ_Plant_Export_DW.delayed_target_IWORK[3]] = tmp;

    /* End of Update for TransportDelay: '<S149>/delayed_target ' */

    /* Update for TransportDelay: '<S149>/startup_delay_target ' */
    if (G2_CJ_Plant_Export_DW.startup_delay_target_IWORK[1] <
        G2_CJ_Plant_Export_DW.startup_delay_target_IWORK[3] - 1) {
      G2_CJ_Plant_Export_DW.startup_delay_target_IWORK[1]++;
    } else {
      G2_CJ_Plant_Export_DW.startup_delay_target_IWORK[1] = 0;
    }

    if (G2_CJ_Plant_Export_DW.startup_delay_target_IWORK[0] ==
        G2_CJ_Plant_Export_DW.startup_delay_target_IWORK[1]) {
      if (G2_CJ_Plant_Export_DW.startup_delay_target_IWORK[0] <
          G2_CJ_Plant_Export_DW.startup_delay_target_IWORK[3] - 1) {
        G2_CJ_Plant_Export_DW.startup_delay_target_IWORK[0]++;
      } else {
        G2_CJ_Plant_Export_DW.startup_delay_target_IWORK[0] = 0;
      }
    }

    ((real_T *)G2_CJ_Plant_Export_DW.startup_delay_target_PWORK[0])
      [G2_CJ_Plant_Export_DW.startup_delay_target_IWORK[1]] =
      G2_CJ_Plant_Export_B.ApplyVoltage;
    ((real_T *)G2_CJ_Plant_Export_DW.startup_delay_target_PWORK[0])
      [G2_CJ_Plant_Export_DW.startup_delay_target_IWORK[1] +
      G2_CJ_Plant_Export_DW.startup_delay_target_IWORK[3]] = tmp;

    /* Update for TransportDelay: '<S149>/delayed_throttle' incorporates:
     *  Inport: '<Root>/motor1'
     */
    if (G2_CJ_Plant_Export_DW.delayed_throttle_IWORK[1] <
        G2_CJ_Plant_Export_DW.delayed_throttle_IWORK[3] - 1) {
      G2_CJ_Plant_Export_DW.delayed_throttle_IWORK[1]++;
    } else {
      G2_CJ_Plant_Export_DW.delayed_throttle_IWORK[1] = 0;
    }

    if (G2_CJ_Plant_Export_DW.delayed_throttle_IWORK[0] ==
        G2_CJ_Plant_Export_DW.delayed_throttle_IWORK[1]) {
      if (G2_CJ_Plant_Export_DW.delayed_throttle_IWORK[0] <
          G2_CJ_Plant_Export_DW.delayed_throttle_IWORK[3] - 1) {
        G2_CJ_Plant_Export_DW.delayed_throttle_IWORK[0]++;
      } else {
        G2_CJ_Plant_Export_DW.delayed_throttle_IWORK[0] = 0;
      }
    }

    ((real_T *)G2_CJ_Plant_Export_DW.delayed_throttle_PWORK[0])
      [G2_CJ_Plant_Export_DW.delayed_throttle_IWORK[1]] =
      G2_CJ_Plant_Export_U.pwm1;
    ((real_T *)G2_CJ_Plant_Export_DW.delayed_throttle_PWORK[0])
      [G2_CJ_Plant_Export_DW.delayed_throttle_IWORK[1] +
      G2_CJ_Plant_Export_DW.delayed_throttle_IWORK[3]] = tmp;

    /* Update for TransportDelay: '<S149>/startup_delay_throttle' incorporates:
     *  Inport: '<Root>/motor1'
     */
    if (G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK[1] <
        G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK[3] - 1) {
      G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK[1]++;
    } else {
      G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK[1] = 0;
    }

    if (G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK[0] ==
        G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK[1]) {
      if (G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK[0] <
          G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK[3] - 1) {
        G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK[0]++;
      } else {
        G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK[0] = 0;
      }
    }

    ((real_T *)G2_CJ_Plant_Export_DW.startup_delay_throttle_PWORK[0])
      [G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK[1]] =
      G2_CJ_Plant_Export_U.pwm1;
    ((real_T *)G2_CJ_Plant_Export_DW.startup_delay_throttle_PWORK[0])
      [G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK[1] +
      G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK[3]] = tmp;

    /* Update for TransportDelay: '<S155>/delayed_target ' */
    if (G2_CJ_Plant_Export_DW.delayed_target_IWORK_e[1] <
        G2_CJ_Plant_Export_DW.delayed_target_IWORK_e[3] - 1) {
      G2_CJ_Plant_Export_DW.delayed_target_IWORK_e[1]++;
    } else {
      G2_CJ_Plant_Export_DW.delayed_target_IWORK_e[1] = 0;
    }

    if (G2_CJ_Plant_Export_DW.delayed_target_IWORK_e[0] ==
        G2_CJ_Plant_Export_DW.delayed_target_IWORK_e[1]) {
      if (G2_CJ_Plant_Export_DW.delayed_target_IWORK_e[0] <
          G2_CJ_Plant_Export_DW.delayed_target_IWORK_e[3] - 1) {
        G2_CJ_Plant_Export_DW.delayed_target_IWORK_e[0]++;
      } else {
        G2_CJ_Plant_Export_DW.delayed_target_IWORK_e[0] = 0;
      }
    }

    ((real_T *)G2_CJ_Plant_Export_DW.delayed_target_PWORK_c[0])
      [G2_CJ_Plant_Export_DW.delayed_target_IWORK_e[1]] =
      G2_CJ_Plant_Export_B.ApplyVoltage_l;
    ((real_T *)G2_CJ_Plant_Export_DW.delayed_target_PWORK_c[0])
      [G2_CJ_Plant_Export_DW.delayed_target_IWORK_e[1] +
      G2_CJ_Plant_Export_DW.delayed_target_IWORK_e[3]] = tmp;

    /* Update for TransportDelay: '<S155>/startup_delay_target ' */
    if (G2_CJ_Plant_Export_DW.startup_delay_target_IWORK_d[1] <
        G2_CJ_Plant_Export_DW.startup_delay_target_IWORK_d[3] - 1) {
      G2_CJ_Plant_Export_DW.startup_delay_target_IWORK_d[1]++;
    } else {
      G2_CJ_Plant_Export_DW.startup_delay_target_IWORK_d[1] = 0;
    }

    if (G2_CJ_Plant_Export_DW.startup_delay_target_IWORK_d[0] ==
        G2_CJ_Plant_Export_DW.startup_delay_target_IWORK_d[1]) {
      if (G2_CJ_Plant_Export_DW.startup_delay_target_IWORK_d[0] <
          G2_CJ_Plant_Export_DW.startup_delay_target_IWORK_d[3] - 1) {
        G2_CJ_Plant_Export_DW.startup_delay_target_IWORK_d[0]++;
      } else {
        G2_CJ_Plant_Export_DW.startup_delay_target_IWORK_d[0] = 0;
      }
    }

    ((real_T *)G2_CJ_Plant_Export_DW.startup_delay_target_PWORK_j[0])
      [G2_CJ_Plant_Export_DW.startup_delay_target_IWORK_d[1]] =
      G2_CJ_Plant_Export_B.ApplyVoltage_l;
    ((real_T *)G2_CJ_Plant_Export_DW.startup_delay_target_PWORK_j[0])
      [G2_CJ_Plant_Export_DW.startup_delay_target_IWORK_d[1] +
      G2_CJ_Plant_Export_DW.startup_delay_target_IWORK_d[3]] = tmp;

    /* Update for TransportDelay: '<S155>/delayed_throttle' incorporates:
     *  Inport: '<Root>/motor2'
     */
    if (G2_CJ_Plant_Export_DW.delayed_throttle_IWORK_o[1] <
        G2_CJ_Plant_Export_DW.delayed_throttle_IWORK_o[3] - 1) {
      G2_CJ_Plant_Export_DW.delayed_throttle_IWORK_o[1]++;
    } else {
      G2_CJ_Plant_Export_DW.delayed_throttle_IWORK_o[1] = 0;
    }

    if (G2_CJ_Plant_Export_DW.delayed_throttle_IWORK_o[0] ==
        G2_CJ_Plant_Export_DW.delayed_throttle_IWORK_o[1]) {
      if (G2_CJ_Plant_Export_DW.delayed_throttle_IWORK_o[0] <
          G2_CJ_Plant_Export_DW.delayed_throttle_IWORK_o[3] - 1) {
        G2_CJ_Plant_Export_DW.delayed_throttle_IWORK_o[0]++;
      } else {
        G2_CJ_Plant_Export_DW.delayed_throttle_IWORK_o[0] = 0;
      }
    }

    ((real_T *)G2_CJ_Plant_Export_DW.delayed_throttle_PWORK_f[0])
      [G2_CJ_Plant_Export_DW.delayed_throttle_IWORK_o[1]] =
      G2_CJ_Plant_Export_U.pwm2;
    ((real_T *)G2_CJ_Plant_Export_DW.delayed_throttle_PWORK_f[0])
      [G2_CJ_Plant_Export_DW.delayed_throttle_IWORK_o[1] +
      G2_CJ_Plant_Export_DW.delayed_throttle_IWORK_o[3]] = tmp;

    /* Update for TransportDelay: '<S155>/startup_delay_throttle' incorporates:
     *  Inport: '<Root>/motor2'
     */
    if (G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK_o[1] <
        G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK_o[3] - 1) {
      G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK_o[1]++;
    } else {
      G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK_o[1] = 0;
    }

    if (G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK_o[0] ==
        G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK_o[1]) {
      if (G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK_o[0] <
          G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK_o[3] - 1) {
        G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK_o[0]++;
      } else {
        G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK_o[0] = 0;
      }
    }

    ((real_T *)G2_CJ_Plant_Export_DW.startup_delay_throttle_PWORK_g[0])
      [G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK_o[1]] =
      G2_CJ_Plant_Export_U.pwm2;
    ((real_T *)G2_CJ_Plant_Export_DW.startup_delay_throttle_PWORK_g[0])
      [G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK_o[1] +
      G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK_o[3]] = tmp;

    /* Update for TransportDelay: '<S161>/delayed_target ' */
    if (G2_CJ_Plant_Export_DW.delayed_target_IWORK_f[1] <
        G2_CJ_Plant_Export_DW.delayed_target_IWORK_f[3] - 1) {
      G2_CJ_Plant_Export_DW.delayed_target_IWORK_f[1]++;
    } else {
      G2_CJ_Plant_Export_DW.delayed_target_IWORK_f[1] = 0;
    }

    if (G2_CJ_Plant_Export_DW.delayed_target_IWORK_f[0] ==
        G2_CJ_Plant_Export_DW.delayed_target_IWORK_f[1]) {
      if (G2_CJ_Plant_Export_DW.delayed_target_IWORK_f[0] <
          G2_CJ_Plant_Export_DW.delayed_target_IWORK_f[3] - 1) {
        G2_CJ_Plant_Export_DW.delayed_target_IWORK_f[0]++;
      } else {
        G2_CJ_Plant_Export_DW.delayed_target_IWORK_f[0] = 0;
      }
    }

    ((real_T *)G2_CJ_Plant_Export_DW.delayed_target_PWORK_g[0])
      [G2_CJ_Plant_Export_DW.delayed_target_IWORK_f[1]] =
      G2_CJ_Plant_Export_B.ApplyVoltage_i;
    ((real_T *)G2_CJ_Plant_Export_DW.delayed_target_PWORK_g[0])
      [G2_CJ_Plant_Export_DW.delayed_target_IWORK_f[1] +
      G2_CJ_Plant_Export_DW.delayed_target_IWORK_f[3]] = tmp;

    /* Update for TransportDelay: '<S161>/startup_delay_target ' */
    if (G2_CJ_Plant_Export_DW.startup_delay_target_IWORK_m[1] <
        G2_CJ_Plant_Export_DW.startup_delay_target_IWORK_m[3] - 1) {
      G2_CJ_Plant_Export_DW.startup_delay_target_IWORK_m[1]++;
    } else {
      G2_CJ_Plant_Export_DW.startup_delay_target_IWORK_m[1] = 0;
    }

    if (G2_CJ_Plant_Export_DW.startup_delay_target_IWORK_m[0] ==
        G2_CJ_Plant_Export_DW.startup_delay_target_IWORK_m[1]) {
      if (G2_CJ_Plant_Export_DW.startup_delay_target_IWORK_m[0] <
          G2_CJ_Plant_Export_DW.startup_delay_target_IWORK_m[3] - 1) {
        G2_CJ_Plant_Export_DW.startup_delay_target_IWORK_m[0]++;
      } else {
        G2_CJ_Plant_Export_DW.startup_delay_target_IWORK_m[0] = 0;
      }
    }

    ((real_T *)G2_CJ_Plant_Export_DW.startup_delay_target_PWORK_a[0])
      [G2_CJ_Plant_Export_DW.startup_delay_target_IWORK_m[1]] =
      G2_CJ_Plant_Export_B.ApplyVoltage_i;
    ((real_T *)G2_CJ_Plant_Export_DW.startup_delay_target_PWORK_a[0])
      [G2_CJ_Plant_Export_DW.startup_delay_target_IWORK_m[1] +
      G2_CJ_Plant_Export_DW.startup_delay_target_IWORK_m[3]] = tmp;

    /* Update for TransportDelay: '<S161>/delayed_throttle' incorporates:
     *  Inport: '<Root>/motor3'
     */
    if (G2_CJ_Plant_Export_DW.delayed_throttle_IWORK_i[1] <
        G2_CJ_Plant_Export_DW.delayed_throttle_IWORK_i[3] - 1) {
      G2_CJ_Plant_Export_DW.delayed_throttle_IWORK_i[1]++;
    } else {
      G2_CJ_Plant_Export_DW.delayed_throttle_IWORK_i[1] = 0;
    }

    if (G2_CJ_Plant_Export_DW.delayed_throttle_IWORK_i[0] ==
        G2_CJ_Plant_Export_DW.delayed_throttle_IWORK_i[1]) {
      if (G2_CJ_Plant_Export_DW.delayed_throttle_IWORK_i[0] <
          G2_CJ_Plant_Export_DW.delayed_throttle_IWORK_i[3] - 1) {
        G2_CJ_Plant_Export_DW.delayed_throttle_IWORK_i[0]++;
      } else {
        G2_CJ_Plant_Export_DW.delayed_throttle_IWORK_i[0] = 0;
      }
    }

    ((real_T *)G2_CJ_Plant_Export_DW.delayed_throttle_PWORK_l[0])
      [G2_CJ_Plant_Export_DW.delayed_throttle_IWORK_i[1]] =
      G2_CJ_Plant_Export_U.pwm3;
    ((real_T *)G2_CJ_Plant_Export_DW.delayed_throttle_PWORK_l[0])
      [G2_CJ_Plant_Export_DW.delayed_throttle_IWORK_i[1] +
      G2_CJ_Plant_Export_DW.delayed_throttle_IWORK_i[3]] = tmp;

    /* Update for TransportDelay: '<S161>/startup_delay_throttle' incorporates:
     *  Inport: '<Root>/motor3'
     */
    if (G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK_j[1] <
        G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK_j[3] - 1) {
      G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK_j[1]++;
    } else {
      G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK_j[1] = 0;
    }

    if (G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK_j[0] ==
        G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK_j[1]) {
      if (G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK_j[0] <
          G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK_j[3] - 1) {
        G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK_j[0]++;
      } else {
        G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK_j[0] = 0;
      }
    }

    ((real_T *)G2_CJ_Plant_Export_DW.startup_delay_throttle_PWORK_k[0])
      [G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK_j[1]] =
      G2_CJ_Plant_Export_U.pwm3;
    ((real_T *)G2_CJ_Plant_Export_DW.startup_delay_throttle_PWORK_k[0])
      [G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK_j[1] +
      G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK_j[3]] = tmp;

    /* Update for TransportDelay: '<S167>/delayed_target ' */
    if (G2_CJ_Plant_Export_DW.delayed_target_IWORK_i[1] <
        G2_CJ_Plant_Export_DW.delayed_target_IWORK_i[3] - 1) {
      G2_CJ_Plant_Export_DW.delayed_target_IWORK_i[1]++;
    } else {
      G2_CJ_Plant_Export_DW.delayed_target_IWORK_i[1] = 0;
    }

    if (G2_CJ_Plant_Export_DW.delayed_target_IWORK_i[0] ==
        G2_CJ_Plant_Export_DW.delayed_target_IWORK_i[1]) {
      if (G2_CJ_Plant_Export_DW.delayed_target_IWORK_i[0] <
          G2_CJ_Plant_Export_DW.delayed_target_IWORK_i[3] - 1) {
        G2_CJ_Plant_Export_DW.delayed_target_IWORK_i[0]++;
      } else {
        G2_CJ_Plant_Export_DW.delayed_target_IWORK_i[0] = 0;
      }
    }

    ((real_T *)G2_CJ_Plant_Export_DW.delayed_target_PWORK_c1[0])
      [G2_CJ_Plant_Export_DW.delayed_target_IWORK_i[1]] =
      G2_CJ_Plant_Export_B.ApplyVoltage_o;
    ((real_T *)G2_CJ_Plant_Export_DW.delayed_target_PWORK_c1[0])
      [G2_CJ_Plant_Export_DW.delayed_target_IWORK_i[1] +
      G2_CJ_Plant_Export_DW.delayed_target_IWORK_i[3]] = tmp;

    /* Update for TransportDelay: '<S167>/startup_delay_target ' */
    if (G2_CJ_Plant_Export_DW.startup_delay_target_IWORK_i[1] <
        G2_CJ_Plant_Export_DW.startup_delay_target_IWORK_i[3] - 1) {
      G2_CJ_Plant_Export_DW.startup_delay_target_IWORK_i[1]++;
    } else {
      G2_CJ_Plant_Export_DW.startup_delay_target_IWORK_i[1] = 0;
    }

    if (G2_CJ_Plant_Export_DW.startup_delay_target_IWORK_i[0] ==
        G2_CJ_Plant_Export_DW.startup_delay_target_IWORK_i[1]) {
      if (G2_CJ_Plant_Export_DW.startup_delay_target_IWORK_i[0] <
          G2_CJ_Plant_Export_DW.startup_delay_target_IWORK_i[3] - 1) {
        G2_CJ_Plant_Export_DW.startup_delay_target_IWORK_i[0]++;
      } else {
        G2_CJ_Plant_Export_DW.startup_delay_target_IWORK_i[0] = 0;
      }
    }

    ((real_T *)G2_CJ_Plant_Export_DW.startup_delay_target_PWORK_d[0])
      [G2_CJ_Plant_Export_DW.startup_delay_target_IWORK_i[1]] =
      G2_CJ_Plant_Export_B.ApplyVoltage_o;
    ((real_T *)G2_CJ_Plant_Export_DW.startup_delay_target_PWORK_d[0])
      [G2_CJ_Plant_Export_DW.startup_delay_target_IWORK_i[1] +
      G2_CJ_Plant_Export_DW.startup_delay_target_IWORK_i[3]] = tmp;

    /* Update for TransportDelay: '<S167>/delayed_throttle' incorporates:
     *  Inport: '<Root>/motor4'
     */
    if (G2_CJ_Plant_Export_DW.delayed_throttle_IWORK_m[1] <
        G2_CJ_Plant_Export_DW.delayed_throttle_IWORK_m[3] - 1) {
      G2_CJ_Plant_Export_DW.delayed_throttle_IWORK_m[1]++;
    } else {
      G2_CJ_Plant_Export_DW.delayed_throttle_IWORK_m[1] = 0;
    }

    if (G2_CJ_Plant_Export_DW.delayed_throttle_IWORK_m[0] ==
        G2_CJ_Plant_Export_DW.delayed_throttle_IWORK_m[1]) {
      if (G2_CJ_Plant_Export_DW.delayed_throttle_IWORK_m[0] <
          G2_CJ_Plant_Export_DW.delayed_throttle_IWORK_m[3] - 1) {
        G2_CJ_Plant_Export_DW.delayed_throttle_IWORK_m[0]++;
      } else {
        G2_CJ_Plant_Export_DW.delayed_throttle_IWORK_m[0] = 0;
      }
    }

    ((real_T *)G2_CJ_Plant_Export_DW.delayed_throttle_PWORK_o[0])
      [G2_CJ_Plant_Export_DW.delayed_throttle_IWORK_m[1]] =
      G2_CJ_Plant_Export_U.pwm4;
    ((real_T *)G2_CJ_Plant_Export_DW.delayed_throttle_PWORK_o[0])
      [G2_CJ_Plant_Export_DW.delayed_throttle_IWORK_m[1] +
      G2_CJ_Plant_Export_DW.delayed_throttle_IWORK_m[3]] = tmp;

    /* Update for TransportDelay: '<S167>/startup_delay_throttle' incorporates:
     *  Inport: '<Root>/motor4'
     */
    if (G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK_c[1] <
        G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK_c[3] - 1) {
      G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK_c[1]++;
    } else {
      G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK_c[1] = 0;
    }

    if (G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK_c[0] ==
        G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK_c[1]) {
      if (G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK_c[0] <
          G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK_c[3] - 1) {
        G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK_c[0]++;
      } else {
        G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK_c[0] = 0;
      }
    }

    ((real_T *)G2_CJ_Plant_Export_DW.startup_delay_throttle_PWORK_f[0])
      [G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK_c[1]] =
      G2_CJ_Plant_Export_U.pwm4;
    ((real_T *)G2_CJ_Plant_Export_DW.startup_delay_throttle_PWORK_f[0])
      [G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK_c[1] +
      G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK_c[3]] = tmp;
  }                                    /* end MajorTimeStep */

  if (rtmIsMajorTimeStep(G2_CJ_Plant_Export_M)) {
    rt_ertODEUpdateContinuousStates(&G2_CJ_Plant_Export_M->solverInfo);

    /* Update absolute time for base rate */
    /* The "clockTick0" counts the number of times the code of this task has
     * been executed. The absolute time is the multiplication of "clockTick0"
     * and "Timing.stepSize0". Size of "clockTick0" ensures timer will not
     * overflow during the application lifespan selected.
     */
    ++G2_CJ_Plant_Export_M->Timing.clockTick0;
    G2_CJ_Plant_Export_M->Timing.t[0] = rtsiGetSolverStopTime
      (&G2_CJ_Plant_Export_M->solverInfo);

    {
      /* Update absolute timer for sample time: [0.001s, 0.0s] */
      /* The "clockTick1" counts the number of times the code of this task has
       * been executed. The resolution of this integer timer is 0.001, which is the step size
       * of the task. Size of "clockTick1" ensures timer will not overflow during the
       * application lifespan selected.
       */
      G2_CJ_Plant_Export_M->Timing.clockTick1++;
    }

    rate_scheduler();
  }                                    /* end MajorTimeStep */
}

/* Derivatives for root system: '<Root>' */
void G2_CJ_Plant_Export_derivatives(void)
{
  XDot_G2_CJ_Plant_Export_T *_rtXdot;
  _rtXdot = ((XDot_G2_CJ_Plant_Export_T *) G2_CJ_Plant_Export_M->derivs);

  /* Derivatives for Integrator: '<S25>/Integrator4' */
  _rtXdot->Integrator4_CSTATE[0] = G2_CJ_Plant_Export_B.dq[0];
  _rtXdot->Integrator4_CSTATE[1] = G2_CJ_Plant_Export_B.dq[1];
  _rtXdot->Integrator4_CSTATE[2] = G2_CJ_Plant_Export_B.dq[2];
  _rtXdot->Integrator4_CSTATE[3] = G2_CJ_Plant_Export_B.dq[3];

  /* Derivatives for Integrator: '<S2>/Integrator_PosE' */
  _rtXdot->Integrator_PosE_CSTATE[0] = G2_CJ_Plant_Export_B.MatrixMultiply2[0];

  /* Derivatives for Integrator: '<S2>/Integrator_RateB' */
  _rtXdot->Integrator_RateB_CSTATE[0] = G2_CJ_Plant_Export_B.Product1_j[0];

  /* Derivatives for Integrator: '<S2>/Integrator_VelB' */
  _rtXdot->Integrator_VelB_CSTATE[0] = G2_CJ_Plant_Export_B.Add[0];

  /* Derivatives for Integrator: '<S2>/Integrator_PosE' */
  _rtXdot->Integrator_PosE_CSTATE[1] = G2_CJ_Plant_Export_B.MatrixMultiply2[1];

  /* Derivatives for Integrator: '<S2>/Integrator_RateB' */
  _rtXdot->Integrator_RateB_CSTATE[1] = G2_CJ_Plant_Export_B.Product1_j[1];

  /* Derivatives for Integrator: '<S2>/Integrator_VelB' */
  _rtXdot->Integrator_VelB_CSTATE[1] = G2_CJ_Plant_Export_B.Add[1];

  /* Derivatives for Integrator: '<S2>/Integrator_PosE' */
  _rtXdot->Integrator_PosE_CSTATE[2] = G2_CJ_Plant_Export_B.MatrixMultiply2[2];

  /* Derivatives for Integrator: '<S2>/Integrator_RateB' */
  _rtXdot->Integrator_RateB_CSTATE[2] = G2_CJ_Plant_Export_B.Product1_j[2];

  /* Derivatives for Integrator: '<S2>/Integrator_VelB' */
  _rtXdot->Integrator_VelB_CSTATE[2] = G2_CJ_Plant_Export_B.Add[2];

  /* Derivatives for Integrator: '<S152>/Integrator' */
  _rtXdot->Integrator_CSTATE = G2_CJ_Plant_Export_B.Divide;

  /* Derivatives for Integrator: '<S158>/Integrator' */
  _rtXdot->Integrator_CSTATE_c = G2_CJ_Plant_Export_B.Divide_a;

  /* Derivatives for Integrator: '<S164>/Integrator' */
  _rtXdot->Integrator_CSTATE_b = G2_CJ_Plant_Export_B.Divide_ai;

  /* Derivatives for Integrator: '<S170>/Integrator' */
  _rtXdot->Integrator_CSTATE_a = G2_CJ_Plant_Export_B.Divide_n;

  /* Derivatives for Integrator: '<S151>/Integrator' */
  _rtXdot->Integrator_CSTATE_h = G2_CJ_Plant_Export_B.Saturation;

  /* Derivatives for Integrator: '<S157>/Integrator' */
  _rtXdot->Integrator_CSTATE_p = G2_CJ_Plant_Export_B.Saturation_f;

  /* Derivatives for Integrator: '<S163>/Integrator' */
  _rtXdot->Integrator_CSTATE_g = G2_CJ_Plant_Export_B.Saturation_k;

  /* Derivatives for Integrator: '<S169>/Integrator' */
  _rtXdot->Integrator_CSTATE_d = G2_CJ_Plant_Export_B.Saturation_e;
}

/* Model initialize function */
void G2_CJ_Plant_Export_initialize(void)
{
  /* Registration code */
  {
    /* Setup solver object */
    rtsiSetSimTimeStepPtr(&G2_CJ_Plant_Export_M->solverInfo,
                          &G2_CJ_Plant_Export_M->Timing.simTimeStep);
    rtsiSetTPtr(&G2_CJ_Plant_Export_M->solverInfo, &rtmGetTPtr
                (G2_CJ_Plant_Export_M));
    rtsiSetStepSizePtr(&G2_CJ_Plant_Export_M->solverInfo,
                       &G2_CJ_Plant_Export_M->Timing.stepSize0);
    rtsiSetdXPtr(&G2_CJ_Plant_Export_M->solverInfo,
                 &G2_CJ_Plant_Export_M->derivs);
    rtsiSetContStatesPtr(&G2_CJ_Plant_Export_M->solverInfo, (real_T **)
                         &G2_CJ_Plant_Export_M->contStates);
    rtsiSetNumContStatesPtr(&G2_CJ_Plant_Export_M->solverInfo,
      &G2_CJ_Plant_Export_M->Sizes.numContStates);
    rtsiSetNumPeriodicContStatesPtr(&G2_CJ_Plant_Export_M->solverInfo,
      &G2_CJ_Plant_Export_M->Sizes.numPeriodicContStates);
    rtsiSetPeriodicContStateIndicesPtr(&G2_CJ_Plant_Export_M->solverInfo,
      &G2_CJ_Plant_Export_M->periodicContStateIndices);
    rtsiSetPeriodicContStateRangesPtr(&G2_CJ_Plant_Export_M->solverInfo,
      &G2_CJ_Plant_Export_M->periodicContStateRanges);
    rtsiSetContStateDisabledPtr(&G2_CJ_Plant_Export_M->solverInfo, (boolean_T**)
      &G2_CJ_Plant_Export_M->contStateDisabled);
    rtsiSetErrorStatusPtr(&G2_CJ_Plant_Export_M->solverInfo, (&rtmGetErrorStatus
      (G2_CJ_Plant_Export_M)));
    rtsiSetRTModelPtr(&G2_CJ_Plant_Export_M->solverInfo, G2_CJ_Plant_Export_M);
  }

  rtsiSetSimTimeStep(&G2_CJ_Plant_Export_M->solverInfo, MAJOR_TIME_STEP);
  rtsiSetIsMinorTimeStepWithModeChange(&G2_CJ_Plant_Export_M->solverInfo, false);
  rtsiSetIsContModeFrozen(&G2_CJ_Plant_Export_M->solverInfo, false);
  G2_CJ_Plant_Export_M->intgData.y = G2_CJ_Plant_Export_M->odeY;
  G2_CJ_Plant_Export_M->intgData.f[0] = G2_CJ_Plant_Export_M->odeF[0];
  G2_CJ_Plant_Export_M->intgData.f[1] = G2_CJ_Plant_Export_M->odeF[1];
  G2_CJ_Plant_Export_M->intgData.f[2] = G2_CJ_Plant_Export_M->odeF[2];
  G2_CJ_Plant_Export_M->intgData.f[3] = G2_CJ_Plant_Export_M->odeF[3];
  G2_CJ_Plant_Export_M->contStates = ((X_G2_CJ_Plant_Export_T *)
    &G2_CJ_Plant_Export_X);
  G2_CJ_Plant_Export_M->contStateDisabled = ((XDis_G2_CJ_Plant_Export_T *)
    &G2_CJ_Plant_Export_XDis);
  G2_CJ_Plant_Export_M->Timing.tStart = (0.0);
  rtsiSetSolverData(&G2_CJ_Plant_Export_M->solverInfo, (void *)
                    &G2_CJ_Plant_Export_M->intgData);
  rtsiSetSolverName(&G2_CJ_Plant_Export_M->solverInfo,"ode4");
  rtmSetTPtr(G2_CJ_Plant_Export_M, &G2_CJ_Plant_Export_M->Timing.tArray[0]);
  G2_CJ_Plant_Export_M->Timing.stepSize0 = 0.001;
  rtmSetFirstInitCond(G2_CJ_Plant_Export_M, 1);

  {
    real_T tmp;

    /* Start for If: '<S34>/If' */
    G2_CJ_Plant_Export_DW.If_ActiveSubsystem = -1;

    /* Start for If: '<S33>/If' */
    G2_CJ_Plant_Export_DW.If_ActiveSubsystem_j = -1;

    /* Start for S-Function (saeroatmos): '<S138>/S-Function' */
    {
      real_T *temp_table = (real_T *)
        &G2_CJ_Plant_Export_DW.SFunction_temp_table[0];
      real_T *pres_table = (real_T *)
        &G2_CJ_Plant_Export_DW.SFunction_pres_table[0];

      /* COESA */
      /*
       * Initialize COESA pressure and temperature tables.
       */
      InitCalcAtmosCOESA( temp_table, pres_table );
    }

    /* Start for If: '<S42>/If1' */
    G2_CJ_Plant_Export_DW.If1_ActiveSubsystem = -1;

    /* Start for If: '<S83>/If1' */
    G2_CJ_Plant_Export_DW.If1_ActiveSubsystem_h = -1;

    /* Start for TransportDelay: '<S149>/delayed_target ' incorporates:
     *  TransportDelay: '<S149>/delayed_throttle'
     *  TransportDelay: '<S149>/startup_delay_target '
     *  TransportDelay: '<S149>/startup_delay_throttle'
     *  TransportDelay: '<S155>/delayed_target '
     *  TransportDelay: '<S155>/delayed_throttle'
     *  TransportDelay: '<S155>/startup_delay_target '
     *  TransportDelay: '<S155>/startup_delay_throttle'
     *  TransportDelay: '<S161>/delayed_target '
     *  TransportDelay: '<S161>/delayed_throttle'
     *  TransportDelay: '<S161>/startup_delay_target '
     *  TransportDelay: '<S161>/startup_delay_throttle'
     *  TransportDelay: '<S167>/delayed_target '
     *  TransportDelay: '<S167>/delayed_throttle'
     *  TransportDelay: '<S167>/startup_delay_target '
     *  TransportDelay: '<S167>/startup_delay_throttle'
     */
    G2_CJ_Plant_Export_DW.delayed_target_RWORK[0] = 0.0;
    G2_CJ_Plant_Export_DW.delayed_target_IWORK[0] = 0;
    G2_CJ_Plant_Export_DW.delayed_target_IWORK[1] = 0;
    G2_CJ_Plant_Export_DW.delayed_target_IWORK[2] = 0;
    G2_CJ_Plant_Export_DW.delayed_target_IWORK[3] = 3072;
    G2_CJ_Plant_Export_DW.delayed_target_PWORK[0] =
      &G2_CJ_Plant_Export_DW.delayed_target_RWORK[1];
    ((real_T *)G2_CJ_Plant_Export_DW.delayed_target_PWORK[0])[0] = 0.0;
    tmp = G2_CJ_Plant_Export_M->Timing.t[0];
    ((real_T *)G2_CJ_Plant_Export_DW.delayed_target_PWORK[0])[3072] = tmp;

    /* Start for TransportDelay: '<S149>/startup_delay_target ' */
    G2_CJ_Plant_Export_DW.startup_delay_target_RWORK[0] = 0.0;
    G2_CJ_Plant_Export_DW.startup_delay_target_IWORK[0] = 0;
    G2_CJ_Plant_Export_DW.startup_delay_target_IWORK[1] = 0;
    G2_CJ_Plant_Export_DW.startup_delay_target_IWORK[2] = 0;
    G2_CJ_Plant_Export_DW.startup_delay_target_IWORK[3] = 3072;
    G2_CJ_Plant_Export_DW.startup_delay_target_PWORK[0] =
      &G2_CJ_Plant_Export_DW.startup_delay_target_RWORK[1];
    ((real_T *)G2_CJ_Plant_Export_DW.startup_delay_target_PWORK[0])[0] = 0.0;
    ((real_T *)G2_CJ_Plant_Export_DW.startup_delay_target_PWORK[0])[3072] = tmp;

    /* Start for TransportDelay: '<S149>/delayed_throttle' */
    G2_CJ_Plant_Export_DW.delayed_throttle_RWORK[0] = 0.0;
    G2_CJ_Plant_Export_DW.delayed_throttle_IWORK[0] = 0;
    G2_CJ_Plant_Export_DW.delayed_throttle_IWORK[1] = 0;
    G2_CJ_Plant_Export_DW.delayed_throttle_IWORK[2] = 0;
    G2_CJ_Plant_Export_DW.delayed_throttle_IWORK[3] = 3072;
    G2_CJ_Plant_Export_DW.delayed_throttle_PWORK[0] =
      &G2_CJ_Plant_Export_DW.delayed_throttle_RWORK[1];
    ((real_T *)G2_CJ_Plant_Export_DW.delayed_throttle_PWORK[0])[0] = 0.0;
    ((real_T *)G2_CJ_Plant_Export_DW.delayed_throttle_PWORK[0])[3072] = tmp;

    /* Start for TransportDelay: '<S149>/startup_delay_throttle' */
    G2_CJ_Plant_Export_DW.startup_delay_throttle_RWORK[0] = 0.0;
    G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK[0] = 0;
    G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK[1] = 0;
    G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK[2] = 0;
    G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK[3] = 3072;
    G2_CJ_Plant_Export_DW.startup_delay_throttle_PWORK[0] =
      &G2_CJ_Plant_Export_DW.startup_delay_throttle_RWORK[1];
    ((real_T *)G2_CJ_Plant_Export_DW.startup_delay_throttle_PWORK[0])[0] = 0.0;
    ((real_T *)G2_CJ_Plant_Export_DW.startup_delay_throttle_PWORK[0])[3072] =
      tmp;

    /* Start for TransportDelay: '<S155>/delayed_target ' */
    G2_CJ_Plant_Export_DW.delayed_target_RWORK_p[0] = 0.0;
    G2_CJ_Plant_Export_DW.delayed_target_IWORK_e[0] = 0;
    G2_CJ_Plant_Export_DW.delayed_target_IWORK_e[1] = 0;
    G2_CJ_Plant_Export_DW.delayed_target_IWORK_e[2] = 0;
    G2_CJ_Plant_Export_DW.delayed_target_IWORK_e[3] = 3072;
    G2_CJ_Plant_Export_DW.delayed_target_PWORK_c[0] =
      &G2_CJ_Plant_Export_DW.delayed_target_RWORK_p[1];
    ((real_T *)G2_CJ_Plant_Export_DW.delayed_target_PWORK_c[0])[0] = 0.0;
    ((real_T *)G2_CJ_Plant_Export_DW.delayed_target_PWORK_c[0])[3072] = tmp;

    /* Start for TransportDelay: '<S155>/startup_delay_target ' */
    G2_CJ_Plant_Export_DW.startup_delay_target_RWORK_d[0] = 0.0;
    G2_CJ_Plant_Export_DW.startup_delay_target_IWORK_d[0] = 0;
    G2_CJ_Plant_Export_DW.startup_delay_target_IWORK_d[1] = 0;
    G2_CJ_Plant_Export_DW.startup_delay_target_IWORK_d[2] = 0;
    G2_CJ_Plant_Export_DW.startup_delay_target_IWORK_d[3] = 3072;
    G2_CJ_Plant_Export_DW.startup_delay_target_PWORK_j[0] =
      &G2_CJ_Plant_Export_DW.startup_delay_target_RWORK_d[1];
    ((real_T *)G2_CJ_Plant_Export_DW.startup_delay_target_PWORK_j[0])[0] = 0.0;
    ((real_T *)G2_CJ_Plant_Export_DW.startup_delay_target_PWORK_j[0])[3072] =
      tmp;

    /* Start for TransportDelay: '<S155>/delayed_throttle' */
    G2_CJ_Plant_Export_DW.delayed_throttle_RWORK_k[0] = 0.0;
    G2_CJ_Plant_Export_DW.delayed_throttle_IWORK_o[0] = 0;
    G2_CJ_Plant_Export_DW.delayed_throttle_IWORK_o[1] = 0;
    G2_CJ_Plant_Export_DW.delayed_throttle_IWORK_o[2] = 0;
    G2_CJ_Plant_Export_DW.delayed_throttle_IWORK_o[3] = 3072;
    G2_CJ_Plant_Export_DW.delayed_throttle_PWORK_f[0] =
      &G2_CJ_Plant_Export_DW.delayed_throttle_RWORK_k[1];
    ((real_T *)G2_CJ_Plant_Export_DW.delayed_throttle_PWORK_f[0])[0] = 0.0;
    ((real_T *)G2_CJ_Plant_Export_DW.delayed_throttle_PWORK_f[0])[3072] = tmp;

    /* Start for TransportDelay: '<S155>/startup_delay_throttle' */
    G2_CJ_Plant_Export_DW.startup_delay_throttle_RWORK_a[0] = 0.0;
    G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK_o[0] = 0;
    G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK_o[1] = 0;
    G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK_o[2] = 0;
    G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK_o[3] = 3072;
    G2_CJ_Plant_Export_DW.startup_delay_throttle_PWORK_g[0] =
      &G2_CJ_Plant_Export_DW.startup_delay_throttle_RWORK_a[1];
    ((real_T *)G2_CJ_Plant_Export_DW.startup_delay_throttle_PWORK_g[0])[0] = 0.0;
    ((real_T *)G2_CJ_Plant_Export_DW.startup_delay_throttle_PWORK_g[0])[3072] =
      tmp;

    /* Start for TransportDelay: '<S161>/delayed_target ' */
    G2_CJ_Plant_Export_DW.delayed_target_RWORK_n[0] = 0.0;
    G2_CJ_Plant_Export_DW.delayed_target_IWORK_f[0] = 0;
    G2_CJ_Plant_Export_DW.delayed_target_IWORK_f[1] = 0;
    G2_CJ_Plant_Export_DW.delayed_target_IWORK_f[2] = 0;
    G2_CJ_Plant_Export_DW.delayed_target_IWORK_f[3] = 3072;
    G2_CJ_Plant_Export_DW.delayed_target_PWORK_g[0] =
      &G2_CJ_Plant_Export_DW.delayed_target_RWORK_n[1];
    ((real_T *)G2_CJ_Plant_Export_DW.delayed_target_PWORK_g[0])[0] = 0.0;
    ((real_T *)G2_CJ_Plant_Export_DW.delayed_target_PWORK_g[0])[3072] = tmp;

    /* Start for TransportDelay: '<S161>/startup_delay_target ' */
    G2_CJ_Plant_Export_DW.startup_delay_target_RWORK_h[0] = 0.0;
    G2_CJ_Plant_Export_DW.startup_delay_target_IWORK_m[0] = 0;
    G2_CJ_Plant_Export_DW.startup_delay_target_IWORK_m[1] = 0;
    G2_CJ_Plant_Export_DW.startup_delay_target_IWORK_m[2] = 0;
    G2_CJ_Plant_Export_DW.startup_delay_target_IWORK_m[3] = 3072;
    G2_CJ_Plant_Export_DW.startup_delay_target_PWORK_a[0] =
      &G2_CJ_Plant_Export_DW.startup_delay_target_RWORK_h[1];
    ((real_T *)G2_CJ_Plant_Export_DW.startup_delay_target_PWORK_a[0])[0] = 0.0;
    ((real_T *)G2_CJ_Plant_Export_DW.startup_delay_target_PWORK_a[0])[3072] =
      tmp;

    /* Start for TransportDelay: '<S161>/delayed_throttle' */
    G2_CJ_Plant_Export_DW.delayed_throttle_RWORK_ka[0] = 0.0;
    G2_CJ_Plant_Export_DW.delayed_throttle_IWORK_i[0] = 0;
    G2_CJ_Plant_Export_DW.delayed_throttle_IWORK_i[1] = 0;
    G2_CJ_Plant_Export_DW.delayed_throttle_IWORK_i[2] = 0;
    G2_CJ_Plant_Export_DW.delayed_throttle_IWORK_i[3] = 3072;
    G2_CJ_Plant_Export_DW.delayed_throttle_PWORK_l[0] =
      &G2_CJ_Plant_Export_DW.delayed_throttle_RWORK_ka[1];
    ((real_T *)G2_CJ_Plant_Export_DW.delayed_throttle_PWORK_l[0])[0] = 0.0;
    ((real_T *)G2_CJ_Plant_Export_DW.delayed_throttle_PWORK_l[0])[3072] = tmp;

    /* Start for TransportDelay: '<S161>/startup_delay_throttle' */
    G2_CJ_Plant_Export_DW.startup_delay_throttle_RWORK_e[0] = 0.0;
    G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK_j[0] = 0;
    G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK_j[1] = 0;
    G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK_j[2] = 0;
    G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK_j[3] = 3072;
    G2_CJ_Plant_Export_DW.startup_delay_throttle_PWORK_k[0] =
      &G2_CJ_Plant_Export_DW.startup_delay_throttle_RWORK_e[1];
    ((real_T *)G2_CJ_Plant_Export_DW.startup_delay_throttle_PWORK_k[0])[0] = 0.0;
    ((real_T *)G2_CJ_Plant_Export_DW.startup_delay_throttle_PWORK_k[0])[3072] =
      tmp;

    /* Start for TransportDelay: '<S167>/delayed_target ' */
    G2_CJ_Plant_Export_DW.delayed_target_RWORK_l[0] = 0.0;
    G2_CJ_Plant_Export_DW.delayed_target_IWORK_i[0] = 0;
    G2_CJ_Plant_Export_DW.delayed_target_IWORK_i[1] = 0;
    G2_CJ_Plant_Export_DW.delayed_target_IWORK_i[2] = 0;
    G2_CJ_Plant_Export_DW.delayed_target_IWORK_i[3] = 3072;
    G2_CJ_Plant_Export_DW.delayed_target_PWORK_c1[0] =
      &G2_CJ_Plant_Export_DW.delayed_target_RWORK_l[1];
    ((real_T *)G2_CJ_Plant_Export_DW.delayed_target_PWORK_c1[0])[0] = 0.0;
    ((real_T *)G2_CJ_Plant_Export_DW.delayed_target_PWORK_c1[0])[3072] = tmp;

    /* Start for TransportDelay: '<S167>/startup_delay_target ' */
    G2_CJ_Plant_Export_DW.startup_delay_target_RWORK_m[0] = 0.0;
    G2_CJ_Plant_Export_DW.startup_delay_target_IWORK_i[0] = 0;
    G2_CJ_Plant_Export_DW.startup_delay_target_IWORK_i[1] = 0;
    G2_CJ_Plant_Export_DW.startup_delay_target_IWORK_i[2] = 0;
    G2_CJ_Plant_Export_DW.startup_delay_target_IWORK_i[3] = 3072;
    G2_CJ_Plant_Export_DW.startup_delay_target_PWORK_d[0] =
      &G2_CJ_Plant_Export_DW.startup_delay_target_RWORK_m[1];
    ((real_T *)G2_CJ_Plant_Export_DW.startup_delay_target_PWORK_d[0])[0] = 0.0;
    ((real_T *)G2_CJ_Plant_Export_DW.startup_delay_target_PWORK_d[0])[3072] =
      tmp;

    /* Start for TransportDelay: '<S167>/delayed_throttle' */
    G2_CJ_Plant_Export_DW.delayed_throttle_RWORK_j[0] = 0.0;
    G2_CJ_Plant_Export_DW.delayed_throttle_IWORK_m[0] = 0;
    G2_CJ_Plant_Export_DW.delayed_throttle_IWORK_m[1] = 0;
    G2_CJ_Plant_Export_DW.delayed_throttle_IWORK_m[2] = 0;
    G2_CJ_Plant_Export_DW.delayed_throttle_IWORK_m[3] = 3072;
    G2_CJ_Plant_Export_DW.delayed_throttle_PWORK_o[0] =
      &G2_CJ_Plant_Export_DW.delayed_throttle_RWORK_j[1];
    ((real_T *)G2_CJ_Plant_Export_DW.delayed_throttle_PWORK_o[0])[0] = 0.0;
    ((real_T *)G2_CJ_Plant_Export_DW.delayed_throttle_PWORK_o[0])[3072] = tmp;

    /* Start for TransportDelay: '<S167>/startup_delay_throttle' */
    G2_CJ_Plant_Export_DW.startup_delay_throttle_RWORK_ai[0] = 0.0;
    G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK_c[0] = 0;
    G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK_c[1] = 0;
    G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK_c[2] = 0;
    G2_CJ_Plant_Export_DW.startup_delay_throttle_IWORK_c[3] = 3072;
    G2_CJ_Plant_Export_DW.startup_delay_throttle_PWORK_f[0] =
      &G2_CJ_Plant_Export_DW.startup_delay_throttle_RWORK_ai[1];
    ((real_T *)G2_CJ_Plant_Export_DW.startup_delay_throttle_PWORK_f[0])[0] = 0.0;
    ((real_T *)G2_CJ_Plant_Export_DW.startup_delay_throttle_PWORK_f[0])[3072] =
      tmp;

    /* InitializeConditions for Integrator: '<S25>/Integrator4' incorporates:
     *  Integrator: '<S2>/Integrator_PosE'
     *  Integrator: '<S2>/Integrator_RateB'
     *  Integrator: '<S2>/Integrator_VelB'
     */
    if (rtmIsFirstInitCond(G2_CJ_Plant_Export_M)) {
      G2_CJ_Plant_Export_X.Integrator4_CSTATE[0] = 0.0;
      G2_CJ_Plant_Export_X.Integrator4_CSTATE[1] = 0.0;
      G2_CJ_Plant_Export_X.Integrator4_CSTATE[2] = 0.0;
      G2_CJ_Plant_Export_X.Integrator4_CSTATE[3] = 0.0;
      G2_CJ_Plant_Export_X.Integrator_PosE_CSTATE[0] = 0.0;
      G2_CJ_Plant_Export_X.Integrator_PosE_CSTATE[1] = 0.0;
      G2_CJ_Plant_Export_X.Integrator_PosE_CSTATE[2] = 0.0;
      G2_CJ_Plant_Export_X.Integrator_RateB_CSTATE[0] = 0.0;
      G2_CJ_Plant_Export_X.Integrator_RateB_CSTATE[1] = 0.0;
      G2_CJ_Plant_Export_X.Integrator_RateB_CSTATE[2] = 0.0;
      G2_CJ_Plant_Export_X.Integrator_VelB_CSTATE[0] = 0.0;
      G2_CJ_Plant_Export_X.Integrator_VelB_CSTATE[1] = 0.0;
      G2_CJ_Plant_Export_X.Integrator_VelB_CSTATE[2] = 0.0;
    }

    G2_CJ_Plant_Export_DW.Integrator4_DWORK1 = true;

    /* End of InitializeConditions for Integrator: '<S25>/Integrator4' */

    /* InitializeConditions for Integrator: '<S2>/Integrator_PosE' */
    G2_CJ_Plant_Export_DW.Integrator_PosE_DWORK1 = true;

    /* InitializeConditions for Integrator: '<S2>/Integrator_RateB' */
    G2_CJ_Plant_Export_DW.Integrator_RateB_DWORK1 = true;

    /* InitializeConditions for Integrator: '<S2>/Integrator_VelB' */
    G2_CJ_Plant_Export_DW.Integrator_VelB_DWORK1 = true;

    /* InitializeConditions for Integrator: '<S152>/Integrator' */
    G2_CJ_Plant_Export_X.Integrator_CSTATE = 0.0;

    /* InitializeConditions for Integrator: '<S158>/Integrator' */
    G2_CJ_Plant_Export_X.Integrator_CSTATE_c = 0.0;

    /* InitializeConditions for Integrator: '<S164>/Integrator' */
    G2_CJ_Plant_Export_X.Integrator_CSTATE_b = 0.0;

    /* InitializeConditions for Integrator: '<S170>/Integrator' */
    G2_CJ_Plant_Export_X.Integrator_CSTATE_a = 0.0;

    /* InitializeConditions for Integrator: '<S151>/Integrator' */
    G2_CJ_Plant_Export_X.Integrator_CSTATE_h = 0.0;

    /* InitializeConditions for Integrator: '<S157>/Integrator' */
    G2_CJ_Plant_Export_X.Integrator_CSTATE_p = 0.0;

    /* InitializeConditions for Integrator: '<S163>/Integrator' */
    G2_CJ_Plant_Export_X.Integrator_CSTATE_g = 0.0;

    /* InitializeConditions for Integrator: '<S169>/Integrator' */
    G2_CJ_Plant_Export_X.Integrator_CSTATE_d = 0.0;

    /* SystemInitialize for IfAction SubSystem: '<S34>/Negative Trace' */
    G2_CJ_Plant__NegativeTrace_Init(&G2_CJ_Plant_Export_DW.NegativeTrace_p);

    /* End of SystemInitialize for SubSystem: '<S34>/Negative Trace' */

    /* SystemInitialize for Merge: '<S34>/Merge' */
    G2_CJ_Plant_Export_B.Merge[0] = 1.0;
    G2_CJ_Plant_Export_B.Merge[1] = 0.0;
    G2_CJ_Plant_Export_B.Merge[2] = 0.0;
    G2_CJ_Plant_Export_B.Merge[3] = 0.0;

    /* SystemInitialize for IfAction SubSystem: '<S33>/Negative Trace' */
    G2_CJ_Plant__NegativeTrace_Init(&G2_CJ_Plant_Export_DW.NegativeTrace);

    /* End of SystemInitialize for SubSystem: '<S33>/Negative Trace' */

    /* SystemInitialize for Merge: '<S33>/Merge' */
    G2_CJ_Plant_Export_B.Merge_i[0] = 1.0;
    G2_CJ_Plant_Export_B.Merge_i[1] = 0.0;
    G2_CJ_Plant_Export_B.Merge_i[2] = 0.0;
    G2_CJ_Plant_Export_B.Merge_i[3] = 0.0;

    /* SystemInitialize for MATLAB Function: '<S3>/MATLAB Function' */
    G2_CJ_Plant_Export_DW.landFlag = 1;
  }

  /* set "at time zero" to false */
  if (rtmIsFirstInitCond(G2_CJ_Plant_Export_M)) {
    rtmSetFirstInitCond(G2_CJ_Plant_Export_M, 0);
  }
}

/* Model terminate function */
void G2_CJ_Plant_Export_terminate(void)
{
  /* (no terminate code required) */
}

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
