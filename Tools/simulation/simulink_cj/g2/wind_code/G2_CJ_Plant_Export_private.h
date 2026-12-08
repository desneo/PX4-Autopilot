/*
 * File: G2_CJ_Plant_Export_private.h
 *
 * Code generated for Simulink model 'G2_CJ_Plant_Export'.
 *
 * Model version                  : 1.5
 * Simulink Coder version         : 25.2 (R2025b) 28-Jul-2025
 * C/C++ source code generated on : Mon Dec  7 17:58:16 2026
 *
 * Target selection: ert.tlc
 * Embedded hardware selection: Intel->x86-64 (Linux 64)
 * Code generation objectives: Unspecified
 * Validation result: Not run
 */

#ifndef G2_CJ_Plant_Export_private_h_
#define G2_CJ_Plant_Export_private_h_
#include "rtwtypes.h"
#include "G2_CJ_Plant_Export.h"
#include "G2_CJ_Plant_Export_types.h"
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

#ifndef GRAVITY2_TYPEDEF

typedef enum { WGS84TAYLORSERIES = 1, WGS84CLOSEAPPROX,
  WGS84EXACT } GravityTypeIdx;

typedef enum { METRIC = 1, ENGLISH } UnitIdx;

typedef enum { JANUARY = 1, FEBRUARY, MARCH, APRIL, MAY, JUNE, JULY,
  AUGUST, SEPTEMBER, OCTOBER, NOVEMBER, DECEMBER } MonthIdx;

#define GRAVITY2_TYPEDEF
#endif                                 /* GRAVITY2_TYPEDEF */

#ifndef WGS84_DEFINE
#define WGS84_A                        6378137.0                 /* Semi-major Axis (m) */
#define WGS84_INV_F                    298.257223563             /* Reciprocal of Flattening */
#define WGS84_W_DEF                    7292115.0e-11             /* WGS 84 Angular Velocity of Earth (rad/sec)*/
#define WGS84_GM_DEF                   3986004.418e+8            /* Earth's Gravitational Const. (m^3/sec^2) */
#define WGS84_GM_PRM                   3986000.9e+8              /* Earth's Grav. Const. (m^3/sec^2) [no atmos]*/
#define WGS84_W_PRM                    7292115.1467e-11          /* IAU Angular Velocity of Earth (rad/sec) */
#define WGS84_G_E                      9.7803253359              /* Theoretical (Normal) Gravity at the Equator
                                                                    (on the Ellipsoid) (m/s^2) */
#define WGS84_K                        0.00193185265241          /* Theoretical (Normal) Gravity Formula Const.*/
#define WGS84_E_2                      6.69437999014e-3          /* First Eccentricity Squared */
#define WGS84_EL                       5.2185400842339e+5        /* Linear Eccentricity */
#define WGS84_B                        6356752.3142              /* Semi-minor Axis (m) */
#define WGS84_B_A                      0.996647189335            /* Axis Ratio */
#define M2FT                           1.0/0.3048
#define AERO_PI                        3.14159265358979323846
#define DEG2RAD                        AERO_PI/180.0
#define YEAR2000                       2000
#define WGS84_DEFINE
#endif                                 /* WGS84_DEFINE */

#ifndef ATMOS_TYPEDEF

typedef enum { COESA = 1, MILHDBK310, MILSTD210C } AtmosTypeIdx;

typedef enum { PROFILE = 1, ENVELOPE } ModelIdx;

typedef enum { HIGHTEMP = 1, LOWTEMP, HIGHDENSITY,
  LOWDENSITY, HIGHPRESSURE, LOWPRESSURE } VarIdx;

typedef enum { PP1 = 1, PP10 } PPercentIdx;

typedef enum { K5 = 1, K10, K20, K30, K40 } PAltIdx;

typedef enum { EXTREME = 1, P1, P5, P10, P20 } EPercentIdx;

#define ATMOS_TYPEDEF
#endif                                 /* ATMOS_TYPEDEF */

#ifndef ATMOS_DEFINE
#define PRESSURE0                      101325.0                  /*  N/m^2                  */
#define TEMPERATURE0                   288.15                    /*  K                      */
#define GRAV_CONST                     9.80665                   /*  m/s^2                  */
#define MOL_WT                         28.9644                   /*  kg/kgmol (air)         */
#define R_HAT                          8314.32                   /*  J/kgmol.K (gas const.) */
#define GAMMA                          1.4                       /*  (specific heat ratio) */
#define GMR                            ( GRAV_CONST * MOL_WT / R_HAT )
#define ATMOS_DEFINE
#endif                                 /* ATMOS_DEFINE */

#ifndef COESA76_DEFINE_DATA

/* 1976 COESA atmosphere model */
#define NUM1976PTS                     8

static real_T altitude76[NUM1976PTS] = {/* in meters (m) */
  0.0, 11000.0, 20000.0, 32000.0, 47000.0, 51000.0, 71000.0, 84852.0 };

static real_T tempGradient76[NUM1976PTS] = {/* in K/m  */
  (-0.0065), 0.0, 0.0010, 0.0028, 0.0, -0.0028, -0.0020, -0.0020 };

#define COESA76_DEFINE_DATA
#endif                                 /* COESA76_DEFINE_DATA */

extern real_T rt_powd_snf(real_T u0, real_T u1);
extern real_T rt_atan2d_snf(real_T u0, real_T u1);
extern real_T rt_modd_snf(real_T u0, real_T u1);
extern real_T rt_remd_snf(real_T u0, real_T u1);
extern real_T rt_hypotd_snf(real_T u0, real_T u1);
void InitCalcAtmosCOESA(real_T *temperature76, real_T *pressureRatio76);
void wgs84_taylor_series(real_T *h, real_T *phi, real_T opt_m2ft, real_T *y,
  int_T k);
void CalcAtmosCOESA(const real_T *altitude, real_T *temp, real_T *pressure,
                    real_T *density, real_T *speedofsound, real_T *temperature76,
                    real_T *pressureRatio76, int_T numPoints);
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
extern void G2_CJ_Plant_Expor_PositiveTrace(real_T rtu_traceDCM, const real_T
  rtu_DCM[9], real_T *rty_1, real_T rty_2[3]);
extern void G2_CJ_Plant__NegativeTrace_Init(DW_NegativeTrace_G2_CJ_Plant__T
  *localDW);
extern void G2_CJ_Plant_Expor_NegativeTrace(RT_MODEL_G2_CJ_Plant_Export_T *
  const G2_CJ_Plant_Export_M, const real_T rtu_DCM[9], real_T *rty_1, real_T
  *rty_2, real_T *rty_3, real_T *rty_4, real_T *rty_5, real_T *rty_6, real_T
  *rty_7, real_T *rty_8, real_T *rty_9, real_T *rty_10, real_T *rty_11, real_T
  *rty_12, DW_NegativeTrace_G2_CJ_Plant__T *localDW);
extern void G2_CJ_Plant_Expo_IfWarningError(const real_T rtu_dcm[9], uint8_T
  rtp_action, real_T rtp_tolerance);
extern void G2_CJ__ColdStartClosedloopSync1(real_T rtu_running_speed, real_T
  rtu_throttle, real_T rtu_time, real_T *rty_rpm,
  DW_ColdStartClosedloopSync1_G_T *localDW);
extern void G2_CJ_Plant_E_VoltageCorrection(real_T rtu_exponent, real_T
  rtu_voltage, real_T *rty_factor);

/* private model entry point functions */
extern void G2_CJ_Plant_Export_derivatives(void);

#endif                                 /* G2_CJ_Plant_Export_private_h_ */

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
