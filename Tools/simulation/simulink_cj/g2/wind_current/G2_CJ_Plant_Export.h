/*
 * File: G2_CJ_Plant_Export.h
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

#ifndef G2_CJ_Plant_Export_h_
#define G2_CJ_Plant_Export_h_
#ifndef G2_CJ_Plant_Export_COMMON_INCLUDES_
#define G2_CJ_Plant_Export_COMMON_INCLUDES_
#include "rtwtypes.h"
#include "rtw_continuous.h"
#include "rtw_solver.h"
#include "rt_nonfinite.h"
#include "math.h"
#endif                                 /* G2_CJ_Plant_Export_COMMON_INCLUDES_ */

#include "G2_CJ_Plant_Export_types.h"
#include <math.h>
#include <float.h>
#include "rtGetInf.h"
#include "rtGetNaN.h"
#include <string.h>

/* Macros for accessing real-time model data structure */
#ifndef rtmGetErrorStatus
#define rtmGetErrorStatus(rtm)         ((rtm)->errorStatus)
#endif

#ifndef rtmSetErrorStatus
#define rtmSetErrorStatus(rtm, val)    ((rtm)->errorStatus = (val))
#endif

#ifndef rtmGetStopRequested
#define rtmGetStopRequested(rtm)       ((rtm)->Timing.stopRequestedFlag)
#endif

#ifndef rtmSetStopRequested
#define rtmSetStopRequested(rtm, val)  ((rtm)->Timing.stopRequestedFlag = (val))
#endif

#ifndef rtmGetStopRequestedPtr
#define rtmGetStopRequestedPtr(rtm)    (&((rtm)->Timing.stopRequestedFlag))
#endif

#ifndef rtmGetT
#define rtmGetT(rtm)                   (rtmGetTPtr((rtm))[0])
#endif

#ifndef rtmGetTPtr
#define rtmGetTPtr(rtm)                ((rtm)->Timing.t)
#endif

#ifndef rtmGetTStart
#define rtmGetTStart(rtm)              ((rtm)->Timing.tStart)
#endif

/* Block states (default storage) for system '<S33>/Negative Trace' */
typedef struct {
  int8_T FindMaximumDiagonalValue_Active;/* '<S40>/Find Maximum Diagonal Value' */
} DW_NegativeTrace_G2_CJ_Plant__T;

/* Block states (default storage) for system '<S144>/Cold Start & Closed-loop Sync1' */
typedef struct {
  real_T previous_rpm;             /* '<S144>/Cold Start & Closed-loop Sync1' */
  real_T start_time;               /* '<S144>/Cold Start & Closed-loop Sync1' */
  real_T coast_start_time;         /* '<S144>/Cold Start & Closed-loop Sync1' */
  boolean_T initialized_not_empty; /* '<S144>/Cold Start & Closed-loop Sync1' */
  boolean_T previous_active;       /* '<S144>/Cold Start & Closed-loop Sync1' */
  boolean_T has_start;             /* '<S144>/Cold Start & Closed-loop Sync1' */
} DW_ColdStartClosedloopSync1_G_T;

/* Block signals (default storage) */
typedef struct {
  real_T MatrixConcatenate[3];         /* '<S23>/Matrix Concatenate' */
  real_T MatrixMultiply2[3];           /* '<S2>/Matrix Multiply2' */
  real_T Merge[4];                     /* '<S34>/Merge' */
  real_T Merge_i[4];                   /* '<S33>/Merge' */
  real_T UnaryMinus;                   /* '<S2>/Unary Minus' */
  real_T SFunction_o1;                 /* '<S138>/S-Function' */
  real_T SFunction_o2;                 /* '<S138>/S-Function' */
  real_T SFunction_o3;                 /* '<S138>/S-Function' */
  real_T SFunction_o4;                 /* '<S138>/S-Function' */
  real_T Square;                       /* '<S243>/Square' */
  real_T MinMax;                       /* '<S233>/MinMax' */
  real_T Square_l;                     /* '<S266>/Square' */
  real_T MinMax_h;                     /* '<S234>/MinMax' */
  real_T Square_lv;                    /* '<S289>/Square' */
  real_T MinMax_a;                     /* '<S235>/MinMax' */
  real_T Square_h;                     /* '<S312>/Square' */
  real_T MinMax_o;                     /* '<S236>/MinMax' */
  real_T Add[3];                       /* '<S2>/Add' */
  real_T Square_g;                     /* '<S244>/Square' */
  real_T Square_m;                     /* '<S267>/Square' */
  real_T Square_n;                     /* '<S290>/Square' */
  real_T Square_i;                     /* '<S313>/Square' */
  real_T Product1_j[3];                /* '<S2>/Product1' */
  real_T Saturation;                   /* '<S151>/Saturation' */
  real_T Divide;                       /* '<S152>/Divide' */
  real_T ApplyVoltage;                 /* '<S150>/ApplyVoltage' */
  real_T Saturation_f;                 /* '<S157>/Saturation' */
  real_T Divide_a;                     /* '<S158>/Divide' */
  real_T ApplyVoltage_l;               /* '<S156>/ApplyVoltage' */
  real_T Saturation_k;                 /* '<S163>/Saturation' */
  real_T Divide_ai;                    /* '<S164>/Divide' */
  real_T ApplyVoltage_i;               /* '<S162>/ApplyVoltage' */
  real_T Saturation_e;                 /* '<S169>/Saturation' */
  real_T Divide_n;                     /* '<S170>/Divide' */
  real_T ApplyVoltage_o;               /* '<S168>/ApplyVoltage' */
  real_T F1[3];                        /* '<S3>/MATLAB Function' */
  real_T M1[3];                        /* '<S3>/MATLAB Function' */
  real_T dq[4];                        /* '<S25>/MATLAB Function1' */
} B_G2_CJ_Plant_Export_T;

/* Block states (default storage) for system '<Root>' */
typedef struct {
  real_T Product_DWORK4[9];            /* '<S2>/Product' */
  real_T WGS84GravitySFunction_h;      /* '<S23>/WGS84 Gravity S-Function' */
  real_T WGS84GravitySFunction_phi;    /* '<S23>/WGS84 Gravity S-Function' */
  real_T WGS84GravitySFunction_lambda; /* '<S23>/WGS84 Gravity S-Function' */
  real_T WGS84GravitySFunction_gamma_h;/* '<S23>/WGS84 Gravity S-Function' */
  real_T WGS84GravitySFunction_gamma_phi;/* '<S23>/WGS84 Gravity S-Function' */
  real_T SFunction_temp_table[8];      /* '<S138>/S-Function' */
  real_T SFunction_pres_table[8];      /* '<S138>/S-Function' */
  real_T delayed_target_RWORK[6145];   /* '<S149>/delayed_target ' */
  real_T startup_delay_target_RWORK[6145];/* '<S149>/startup_delay_target ' */
  real_T delayed_throttle_RWORK[6145]; /* '<S149>/delayed_throttle' */
  real_T startup_delay_throttle_RWORK[6145];/* '<S149>/startup_delay_throttle' */
  real_T delayed_target_RWORK_p[6145]; /* '<S155>/delayed_target ' */
  real_T startup_delay_target_RWORK_d[6145];/* '<S155>/startup_delay_target ' */
  real_T delayed_throttle_RWORK_k[6145];/* '<S155>/delayed_throttle' */
  real_T startup_delay_throttle_RWORK_a[6145];/* '<S155>/startup_delay_throttle' */
  real_T delayed_target_RWORK_n[6145]; /* '<S161>/delayed_target ' */
  real_T startup_delay_target_RWORK_h[6145];/* '<S161>/startup_delay_target ' */
  real_T delayed_throttle_RWORK_ka[6145];/* '<S161>/delayed_throttle' */
  real_T startup_delay_throttle_RWORK_e[6145];/* '<S161>/startup_delay_throttle' */
  real_T delayed_target_RWORK_l[6145]; /* '<S167>/delayed_target ' */
  real_T startup_delay_target_RWORK_m[6145];/* '<S167>/startup_delay_target ' */
  real_T delayed_throttle_RWORK_j[6145];/* '<S167>/delayed_throttle' */
  real_T startup_delay_throttle_RWORK_ai[6145];/* '<S167>/startup_delay_throttle' */
  void *delayed_target_PWORK[2];       /* '<S149>/delayed_target ' */
  void *startup_delay_target_PWORK[2]; /* '<S149>/startup_delay_target ' */
  void *delayed_throttle_PWORK[2];     /* '<S149>/delayed_throttle' */
  void *startup_delay_throttle_PWORK[2];/* '<S149>/startup_delay_throttle' */
  void *delayed_target_PWORK_c[2];     /* '<S155>/delayed_target ' */
  void *startup_delay_target_PWORK_j[2];/* '<S155>/startup_delay_target ' */
  void *delayed_throttle_PWORK_f[2];   /* '<S155>/delayed_throttle' */
  void *startup_delay_throttle_PWORK_g[2];/* '<S155>/startup_delay_throttle' */
  void *delayed_target_PWORK_g[2];     /* '<S161>/delayed_target ' */
  void *startup_delay_target_PWORK_a[2];/* '<S161>/startup_delay_target ' */
  void *delayed_throttle_PWORK_l[2];   /* '<S161>/delayed_throttle' */
  void *startup_delay_throttle_PWORK_k[2];/* '<S161>/startup_delay_throttle' */
  void *delayed_target_PWORK_c1[2];    /* '<S167>/delayed_target ' */
  void *startup_delay_target_PWORK_d[2];/* '<S167>/startup_delay_target ' */
  void *delayed_throttle_PWORK_o[2];   /* '<S167>/delayed_throttle' */
  void *startup_delay_throttle_PWORK_f[2];/* '<S167>/startup_delay_throttle' */
  int_T delayed_target_IWORK[4];       /* '<S149>/delayed_target ' */
  int_T startup_delay_target_IWORK[4]; /* '<S149>/startup_delay_target ' */
  int_T delayed_throttle_IWORK[4];     /* '<S149>/delayed_throttle' */
  int_T startup_delay_throttle_IWORK[4];/* '<S149>/startup_delay_throttle' */
  int_T delayed_target_IWORK_e[4];     /* '<S155>/delayed_target ' */
  int_T startup_delay_target_IWORK_d[4];/* '<S155>/startup_delay_target ' */
  int_T delayed_throttle_IWORK_o[4];   /* '<S155>/delayed_throttle' */
  int_T startup_delay_throttle_IWORK_o[4];/* '<S155>/startup_delay_throttle' */
  int_T delayed_target_IWORK_f[4];     /* '<S161>/delayed_target ' */
  int_T startup_delay_target_IWORK_m[4];/* '<S161>/startup_delay_target ' */
  int_T delayed_throttle_IWORK_i[4];   /* '<S161>/delayed_throttle' */
  int_T startup_delay_throttle_IWORK_j[4];/* '<S161>/startup_delay_throttle' */
  int_T delayed_target_IWORK_i[4];     /* '<S167>/delayed_target ' */
  int_T startup_delay_target_IWORK_i[4];/* '<S167>/startup_delay_target ' */
  int_T delayed_throttle_IWORK_m[4];   /* '<S167>/delayed_throttle' */
  int_T startup_delay_throttle_IWORK_c[4];/* '<S167>/startup_delay_throttle' */
  int8_T If_ActiveSubsystem;           /* '<S34>/If' */
  int8_T If_ActiveSubsystem_j;         /* '<S33>/If' */
  int8_T If1_ActiveSubsystem;          /* '<S42>/If1' */
  int8_T If1_ActiveSubsystem_h;        /* '<S83>/If1' */
  int8_T takeoffFlag;                  /* '<S3>/MATLAB Function' */
  int8_T landFlag;                     /* '<S3>/MATLAB Function' */
  boolean_T Integrator4_DWORK1;        /* '<S25>/Integrator4' */
  boolean_T Integrator_PosE_DWORK1;    /* '<S2>/Integrator_PosE' */
  boolean_T Integrator_RateB_DWORK1;   /* '<S2>/Integrator_RateB' */
  boolean_T Integrator_VelB_DWORK1;    /* '<S2>/Integrator_VelB' */
  DW_ColdStartClosedloopSync1_G_T sf_ColdStartClosedloopSync1_h;
                                   /* '<S147>/Cold Start & Closed-loop Sync1' */
  DW_ColdStartClosedloopSync1_G_T sf_ColdStartClosedloopSync1_i;
                                   /* '<S146>/Cold Start & Closed-loop Sync1' */
  DW_ColdStartClosedloopSync1_G_T sf_ColdStartClosedloopSync1_f;
                                   /* '<S145>/Cold Start & Closed-loop Sync1' */
  DW_ColdStartClosedloopSync1_G_T sf_ColdStartClosedloopSync1;
                                   /* '<S144>/Cold Start & Closed-loop Sync1' */
  DW_NegativeTrace_G2_CJ_Plant__T NegativeTrace_p;/* '<S34>/Negative Trace' */
  DW_NegativeTrace_G2_CJ_Plant__T NegativeTrace;/* '<S33>/Negative Trace' */
} DW_G2_CJ_Plant_Export_T;

/* Continuous states (default storage) */
typedef struct {
  real_T Integrator4_CSTATE[4];        /* '<S25>/Integrator4' */
  real_T Integrator_PosE_CSTATE[3];    /* '<S2>/Integrator_PosE' */
  real_T Integrator_RateB_CSTATE[3];   /* '<S2>/Integrator_RateB' */
  real_T Integrator_VelB_CSTATE[3];    /* '<S2>/Integrator_VelB' */
  real_T Integrator_CSTATE;            /* '<S152>/Integrator' */
  real_T Integrator_CSTATE_c;          /* '<S158>/Integrator' */
  real_T Integrator_CSTATE_b;          /* '<S164>/Integrator' */
  real_T Integrator_CSTATE_a;          /* '<S170>/Integrator' */
  real_T Integrator_CSTATE_h;          /* '<S151>/Integrator' */
  real_T Integrator_CSTATE_p;          /* '<S157>/Integrator' */
  real_T Integrator_CSTATE_g;          /* '<S163>/Integrator' */
  real_T Integrator_CSTATE_d;          /* '<S169>/Integrator' */
} X_G2_CJ_Plant_Export_T;

/* State derivatives (default storage) */
typedef struct {
  real_T Integrator4_CSTATE[4];        /* '<S25>/Integrator4' */
  real_T Integrator_PosE_CSTATE[3];    /* '<S2>/Integrator_PosE' */
  real_T Integrator_RateB_CSTATE[3];   /* '<S2>/Integrator_RateB' */
  real_T Integrator_VelB_CSTATE[3];    /* '<S2>/Integrator_VelB' */
  real_T Integrator_CSTATE;            /* '<S152>/Integrator' */
  real_T Integrator_CSTATE_c;          /* '<S158>/Integrator' */
  real_T Integrator_CSTATE_b;          /* '<S164>/Integrator' */
  real_T Integrator_CSTATE_a;          /* '<S170>/Integrator' */
  real_T Integrator_CSTATE_h;          /* '<S151>/Integrator' */
  real_T Integrator_CSTATE_p;          /* '<S157>/Integrator' */
  real_T Integrator_CSTATE_g;          /* '<S163>/Integrator' */
  real_T Integrator_CSTATE_d;          /* '<S169>/Integrator' */
} XDot_G2_CJ_Plant_Export_T;

/* State disabled  */
typedef struct {
  boolean_T Integrator4_CSTATE[4];     /* '<S25>/Integrator4' */
  boolean_T Integrator_PosE_CSTATE[3]; /* '<S2>/Integrator_PosE' */
  boolean_T Integrator_RateB_CSTATE[3];/* '<S2>/Integrator_RateB' */
  boolean_T Integrator_VelB_CSTATE[3]; /* '<S2>/Integrator_VelB' */
  boolean_T Integrator_CSTATE;         /* '<S152>/Integrator' */
  boolean_T Integrator_CSTATE_c;       /* '<S158>/Integrator' */
  boolean_T Integrator_CSTATE_b;       /* '<S164>/Integrator' */
  boolean_T Integrator_CSTATE_a;       /* '<S170>/Integrator' */
  boolean_T Integrator_CSTATE_h;       /* '<S151>/Integrator' */
  boolean_T Integrator_CSTATE_p;       /* '<S157>/Integrator' */
  boolean_T Integrator_CSTATE_g;       /* '<S163>/Integrator' */
  boolean_T Integrator_CSTATE_d;       /* '<S169>/Integrator' */
} XDis_G2_CJ_Plant_Export_T;

/* Invariant block signals (default storage) */
typedef struct {
  const real_T Constant[3];            /* '<S2>/Constant' */
  const real_T Constant1[3];           /* '<S2>/Constant1' */
  const real_T Constant3[3];           /* '<S2>/Constant3' */
  const real_T Product[9];             /* '<S2>/Product' */
  const real_T TmpSignalConversionAtRotati[3];
  const real_T RotationAnglestoQuaternions[4];
                                    /* '<S25>/Rotation Angles to Quaternions' */
  const real_T Gain1[3];               /* '<S192>/Gain1' */
  const real_T TmpSignalConversionAtsincos[3];
  const real_T sincos_o1[3];           /* '<S195>/sincos' */
  const real_T sincos_o2[3];           /* '<S195>/sincos' */
  const real_T Fcn11;                  /* '<S195>/Fcn11' */
  const real_T Fcn21;                  /* '<S195>/Fcn21' */
  const real_T Fcn31;                  /* '<S195>/Fcn31' */
  const real_T Fcn12;                  /* '<S195>/Fcn12' */
  const real_T Fcn22;                  /* '<S195>/Fcn22' */
  const real_T Fcn32;                  /* '<S195>/Fcn32' */
  const real_T Fcn13;                  /* '<S195>/Fcn13' */
  const real_T Fcn23;                  /* '<S195>/Fcn23' */
  const real_T Fcn33;                  /* '<S195>/Fcn33' */
  const real_T VectorConcatenate[9];   /* '<S199>/Vector Concatenate' */
  const real_T Square;                 /* '<S184>/Square' */
  const real_T Square1;                /* '<S184>/Square1' */
  const real_T Square2;                /* '<S184>/Square2' */
  const real_T Square3;                /* '<S184>/Square3' */
  const real_T Square4;                /* '<S184>/Square4' */
  const real_T Gain1_n[3];             /* '<S219>/Gain1' */
  const real_T TmpSignalConversionAtsinc_l[3];
  const real_T sincos_o1_a[3];         /* '<S221>/sincos' */
  const real_T sincos_o2_o[3];         /* '<S221>/sincos' */
  const real_T Fcn11_k;                /* '<S221>/Fcn11' */
  const real_T Fcn21_j;                /* '<S221>/Fcn21' */
  const real_T Fcn31_o;                /* '<S221>/Fcn31' */
  const real_T Fcn12_f;                /* '<S221>/Fcn12' */
  const real_T Fcn22_i;                /* '<S221>/Fcn22' */
  const real_T Fcn32_l;                /* '<S221>/Fcn32' */
  const real_T Fcn13_a;                /* '<S221>/Fcn13' */
  const real_T Fcn23_b;                /* '<S221>/Fcn23' */
  const real_T Fcn33_p;                /* '<S221>/Fcn33' */
  const real_T VectorConcatenate_p[9]; /* '<S232>/Vector Concatenate' */
  const real_T Transpose[9];           /* '<S188>/Transpose' */
  const real_T Gain1_k[3];             /* '<S248>/Gain1' */
  const real_T TmpSignalConversionAtsinc_d[3];
  const real_T sincos_o1_b[3];         /* '<S249>/sincos' */
  const real_T sincos_o2_d[3];         /* '<S249>/sincos' */
  const real_T Fcn11_g;                /* '<S249>/Fcn11' */
  const real_T Fcn21_o;                /* '<S249>/Fcn21' */
  const real_T Fcn31_l;                /* '<S249>/Fcn31' */
  const real_T Fcn12_l;                /* '<S249>/Fcn12' */
  const real_T Fcn22_j;                /* '<S249>/Fcn22' */
  const real_T Fcn32_a;                /* '<S249>/Fcn32' */
  const real_T Fcn13_e;                /* '<S249>/Fcn13' */
  const real_T Fcn23_j;                /* '<S249>/Fcn23' */
  const real_T Fcn33_j;                /* '<S249>/Fcn33' */
  const real_T VectorConcatenate_n[9]; /* '<S250>/Vector Concatenate' */
  const real_T Transpose_e[9];         /* '<S239>/Transpose' */
  const real_T Gain1_p[3];             /* '<S252>/Gain1' */
  const real_T TmpSignalConversionAtsinc_m[3];
  const real_T sincos_o1_k[3];         /* '<S255>/sincos' */
  const real_T sincos_o2_b[3];         /* '<S255>/sincos' */
  const real_T Fcn11_kp;               /* '<S255>/Fcn11' */
  const real_T Fcn21_h;                /* '<S255>/Fcn21' */
  const real_T Fcn31_c;                /* '<S255>/Fcn31' */
  const real_T Fcn12_o;                /* '<S255>/Fcn12' */
  const real_T Fcn22_il;               /* '<S255>/Fcn22' */
  const real_T Fcn32_h;                /* '<S255>/Fcn32' */
  const real_T Fcn13_p;                /* '<S255>/Fcn13' */
  const real_T Fcn23_n;                /* '<S255>/Fcn23' */
  const real_T Fcn33_i;                /* '<S255>/Fcn33' */
  const real_T VectorConcatenate_e[9]; /* '<S259>/Vector Concatenate' */
  const real_T Square1_d;              /* '<S243>/Square1' */
  const real_T Square2_b;              /* '<S243>/Square2' */
  const real_T Square1_a;              /* '<S244>/Square1' */
  const real_T Square2_j;              /* '<S244>/Square2' */
  const real_T Gain1_b[3];             /* '<S271>/Gain1' */
  const real_T TmpSignalConversionAtsinc_f[3];
  const real_T sincos_o1_e[3];         /* '<S272>/sincos' */
  const real_T sincos_o2_n[3];         /* '<S272>/sincos' */
  const real_T Fcn11_b;                /* '<S272>/Fcn11' */
  const real_T Fcn21_l;                /* '<S272>/Fcn21' */
  const real_T Fcn31_p;                /* '<S272>/Fcn31' */
  const real_T Fcn12_e;                /* '<S272>/Fcn12' */
  const real_T Fcn22_k;                /* '<S272>/Fcn22' */
  const real_T Fcn32_g;                /* '<S272>/Fcn32' */
  const real_T Fcn13_l;                /* '<S272>/Fcn13' */
  const real_T Fcn23_bl;               /* '<S272>/Fcn23' */
  const real_T Fcn33_l;                /* '<S272>/Fcn33' */
  const real_T VectorConcatenate_k[9]; /* '<S273>/Vector Concatenate' */
  const real_T Transpose_n[9];         /* '<S262>/Transpose' */
  const real_T Gain1_i[3];             /* '<S275>/Gain1' */
  const real_T TmpSignalConversionAtsinc_o[3];
  const real_T sincos_o1_bb[3];        /* '<S278>/sincos' */
  const real_T sincos_o2_ou[3];        /* '<S278>/sincos' */
  const real_T Fcn11_d;                /* '<S278>/Fcn11' */
  const real_T Fcn21_p;                /* '<S278>/Fcn21' */
  const real_T Fcn31_d;                /* '<S278>/Fcn31' */
  const real_T Fcn12_c;                /* '<S278>/Fcn12' */
  const real_T Fcn22_f;                /* '<S278>/Fcn22' */
  const real_T Fcn32_hz;               /* '<S278>/Fcn32' */
  const real_T Fcn13_l3;               /* '<S278>/Fcn13' */
  const real_T Fcn23_g;                /* '<S278>/Fcn23' */
  const real_T Fcn33_ix;               /* '<S278>/Fcn33' */
  const real_T VectorConcatenate_eg[9];/* '<S282>/Vector Concatenate' */
  const real_T Square1_dp;             /* '<S266>/Square1' */
  const real_T Square2_bd;             /* '<S266>/Square2' */
  const real_T Square1_k;              /* '<S267>/Square1' */
  const real_T Square2_m;              /* '<S267>/Square2' */
  const real_T Gain1_g[3];             /* '<S294>/Gain1' */
  const real_T TmpSignalConversionAtsinc_b[3];
  const real_T sincos_o1_l[3];         /* '<S295>/sincos' */
  const real_T sincos_o2_h[3];         /* '<S295>/sincos' */
  const real_T Fcn11_n;                /* '<S295>/Fcn11' */
  const real_T Fcn21_b;                /* '<S295>/Fcn21' */
  const real_T Fcn31_g;                /* '<S295>/Fcn31' */
  const real_T Fcn12_fr;               /* '<S295>/Fcn12' */
  const real_T Fcn22_c;                /* '<S295>/Fcn22' */
  const real_T Fcn32_m;                /* '<S295>/Fcn32' */
  const real_T Fcn13_n;                /* '<S295>/Fcn13' */
  const real_T Fcn23_h;                /* '<S295>/Fcn23' */
  const real_T Fcn33_m;                /* '<S295>/Fcn33' */
  const real_T VectorConcatenate_i[9]; /* '<S296>/Vector Concatenate' */
  const real_T Transpose_c[9];         /* '<S285>/Transpose' */
  const real_T Gain1_l[3];             /* '<S298>/Gain1' */
  const real_T TmpSignalConversionAtsinc_e[3];
  const real_T sincos_o1_l0[3];        /* '<S301>/sincos' */
  const real_T sincos_o2_l[3];         /* '<S301>/sincos' */
  const real_T Fcn11_a;                /* '<S301>/Fcn11' */
  const real_T Fcn21_a;                /* '<S301>/Fcn21' */
  const real_T Fcn31_dg;               /* '<S301>/Fcn31' */
  const real_T Fcn12_p;                /* '<S301>/Fcn12' */
  const real_T Fcn22_b;                /* '<S301>/Fcn22' */
  const real_T Fcn32_e;                /* '<S301>/Fcn32' */
  const real_T Fcn13_a5;               /* '<S301>/Fcn13' */
  const real_T Fcn23_o;                /* '<S301>/Fcn23' */
  const real_T Fcn33_n;                /* '<S301>/Fcn33' */
  const real_T VectorConcatenate_f[9]; /* '<S305>/Vector Concatenate' */
  const real_T Square1_n;              /* '<S289>/Square1' */
  const real_T Square2_a;              /* '<S289>/Square2' */
  const real_T Square1_o;              /* '<S290>/Square1' */
  const real_T Square2_k;              /* '<S290>/Square2' */
  const real_T Gain1_h[3];             /* '<S317>/Gain1' */
  const real_T TmpSignalConversionAtsinc_h[3];
  const real_T sincos_o1_o[3];         /* '<S318>/sincos' */
  const real_T sincos_o2_c[3];         /* '<S318>/sincos' */
  const real_T Fcn11_h;                /* '<S318>/Fcn11' */
  const real_T Fcn21_n;                /* '<S318>/Fcn21' */
  const real_T Fcn31_oa;               /* '<S318>/Fcn31' */
  const real_T Fcn12_la;               /* '<S318>/Fcn12' */
  const real_T Fcn22_i2;               /* '<S318>/Fcn22' */
  const real_T Fcn32_o;                /* '<S318>/Fcn32' */
  const real_T Fcn13_c;                /* '<S318>/Fcn13' */
  const real_T Fcn23_n2;               /* '<S318>/Fcn23' */
  const real_T Fcn33_i1;               /* '<S318>/Fcn33' */
  const real_T VectorConcatenate_o[9]; /* '<S319>/Vector Concatenate' */
  const real_T Transpose_d[9];         /* '<S308>/Transpose' */
  const real_T Gain1_kp[3];            /* '<S321>/Gain1' */
  const real_T TmpSignalConversionAtsinc_g[3];
  const real_T sincos_o1_h[3];         /* '<S324>/sincos' */
  const real_T sincos_o2_j[3];         /* '<S324>/sincos' */
  const real_T Fcn11_i;                /* '<S324>/Fcn11' */
  const real_T Fcn21_p4;               /* '<S324>/Fcn21' */
  const real_T Fcn31_n;                /* '<S324>/Fcn31' */
  const real_T Fcn12_ow;               /* '<S324>/Fcn12' */
  const real_T Fcn22_n;                /* '<S324>/Fcn22' */
  const real_T Fcn32_d;                /* '<S324>/Fcn32' */
  const real_T Fcn13_lv;               /* '<S324>/Fcn13' */
  const real_T Fcn23_m;                /* '<S324>/Fcn23' */
  const real_T Fcn33_c;                /* '<S324>/Fcn33' */
  const real_T VectorConcatenate_m[9]; /* '<S328>/Vector Concatenate' */
  const real_T Square1_kw;             /* '<S312>/Square1' */
  const real_T Square2_n;              /* '<S312>/Square2' */
  const real_T Square1_b;              /* '<S313>/Square1' */
  const real_T Square2_km;             /* '<S313>/Square2' */
} ConstB_G2_CJ_Plant_Export_T;

#ifndef ODE4_INTG
#define ODE4_INTG

/* ODE4 Integration Data */
typedef struct {
  real_T *y;                           /* output */
  real_T *f[4];                        /* derivatives */
} ODE4_IntgData;

#endif

/* Constant parameters (default storage) */
typedef struct {
  /* Pooled Parameter (Expression: -eye(3))
   * Referenced by:
   *   '<S70>/Bias1'
   *   '<S111>/Bias1'
   */
  real_T pooled8[9];

  /* Expression: J
   * Referenced by: '<S2>/Inertial Matrix'
   */
  real_T InertialMatrix_Value[9];

  /* Expression: Aerodata.CD_base_TBL
   * Referenced by: '<S174>/CD base'
   */
  real_T CDbase_tableData[13];

  /* Pooled Parameter (Mixed Expressions)
   * Referenced by:
   *   '<S174>/CD base'
   *   '<S174>/CD delta'
   *   '<S175>/CL base'
   *   '<S175>/CL delta'
   *   '<S176>/CY delta'
   *   '<S177>/Cl delta'
   *   '<S178>/Cm base'
   *   '<S178>/Cm delta'
   *   '<S179>/Cn delta'
   */
  real_T pooled29[13];

  /* Expression: Aerodata.CD_delta_TBL
   * Referenced by: '<S174>/CD delta'
   */
  real_T CDdelta_tableData[143];

  /* Pooled Parameter (Mixed Expressions)
   * Referenced by:
   *   '<S174>/CD delta'
   *   '<S175>/CL delta'
   *   '<S176>/CY delta'
   *   '<S177>/Cl delta'
   *   '<S178>/Cm delta'
   *   '<S179>/Cn delta'
   */
  real_T pooled30[11];

  /* Expression: Aerodata.CY_delta_TBL
   * Referenced by: '<S176>/CY delta'
   */
  real_T CYdelta_tableData[715];

  /* Pooled Parameter (Mixed Expressions)
   * Referenced by:
   *   '<S176>/CY delta'
   *   '<S177>/Cl delta'
   *   '<S178>/Cm base'
   *   '<S178>/Cm delta'
   *   '<S179>/Cn delta'
   */
  real_T pooled31[5];

  /* Expression: Aerodata.CL_base_TBL
   * Referenced by: '<S175>/CL base'
   */
  real_T CLbase_tableData[13];

  /* Expression: Aerodata.CL_delta_TBL
   * Referenced by: '<S175>/CL delta'
   */
  real_T CLdelta_tableData[143];

  /* Pooled Parameter (Expression: Propdata.Ct_TBL)
   * Referenced by:
   *   '<S240>/1-D Lookup Table'
   *   '<S263>/1-D Lookup Table'
   *   '<S286>/1-D Lookup Table'
   *   '<S309>/1-D Lookup Table'
   */
  real_T pooled33[50];

  /* Pooled Parameter (Expression: Propdata.J_BP)
   * Referenced by:
   *   '<S240>/1-D Lookup Table'
   *   '<S241>/1-D Lookup Table'
   *   '<S263>/1-D Lookup Table'
   *   '<S264>/1-D Lookup Table'
   *   '<S286>/1-D Lookup Table'
   *   '<S287>/1-D Lookup Table'
   *   '<S309>/1-D Lookup Table'
   *   '<S310>/1-D Lookup Table'
   */
  real_T pooled34[50];

  /* Expression: Aerodata.Cl_delta_TBL
   * Referenced by: '<S177>/Cl delta'
   */
  real_T Cldelta_tableData[715];

  /* Expression: Aerodata.Cm_base_TBL
   * Referenced by: '<S178>/Cm base'
   */
  real_T Cmbase_tableData[65];

  /* Expression: Aerodata.Cm_delta_TBL
   * Referenced by: '<S178>/Cm delta'
   */
  real_T Cmdelta_tableData[715];

  /* Expression: Aerodata.Cn_delta_TBL
   * Referenced by: '<S179>/Cn delta'
   */
  real_T Cndelta_tableData[715];

  /* Expression: [1 1 0.5 0 0]
   * Referenced by: '<S184>/1-D Lookup Table'
   */
  real_T uDLookupTable_tableData[5];

  /* Expression: [-90 -80 -60 -30 30]
   * Referenced by: '<S184>/1-D Lookup Table'
   */
  real_T uDLookupTable_bp01Data[5];

  /* Pooled Parameter (Expression: Propdata.Cq_TBL)
   * Referenced by:
   *   '<S241>/1-D Lookup Table'
   *   '<S264>/1-D Lookup Table'
   *   '<S287>/1-D Lookup Table'
   *   '<S310>/1-D Lookup Table'
   */
  real_T pooled36[50];

  /* Pooled Parameter (Expression: Motordata.BaseRPM_Table)
   * Referenced by:
   *   '<S150>/BaseRPM_48V'
   *   '<S156>/BaseRPM_48V'
   *   '<S162>/BaseRPM_48V'
   *   '<S168>/BaseRPM_48V'
   */
  real_T pooled43[16];

  /* Pooled Parameter (Expression: Motordata.Throttle_BP)
   * Referenced by:
   *   '<S150>/BaseRPM_48V'
   *   '<S156>/BaseRPM_48V'
   *   '<S162>/BaseRPM_48V'
   *   '<S168>/BaseRPM_48V'
   */
  real_T pooled44[16];

  /* Pooled Parameter (Expression: Motordata.VoltageExp_Table)
   * Referenced by:
   *   '<S150>/VoltageExponent'
   *   '<S156>/VoltageExponent'
   *   '<S162>/VoltageExponent'
   *   '<S168>/VoltageExponent'
   */
  real_T pooled45[3];

  /* Pooled Parameter (Expression: Motordata.VoltageExp_BP)
   * Referenced by:
   *   '<S150>/VoltageExponent'
   *   '<S156>/VoltageExponent'
   *   '<S162>/VoltageExponent'
   *   '<S168>/VoltageExponent'
   */
  real_T pooled46[3];

  /* Pooled Parameter (Expression: )
   * Referenced by:
   *   '<S174>/CD delta'
   *   '<S175>/CL delta'
   */
  uint32_T pooled47[2];

  /* Pooled Parameter (Expression: )
   * Referenced by:
   *   '<S176>/CY delta'
   *   '<S177>/Cl delta'
   *   '<S178>/Cm delta'
   *   '<S179>/Cn delta'
   */
  uint32_T pooled48[3];

  /* Pooled Parameter (Expression: )
   * Referenced by:
   *   '<S176>/CY delta'
   *   '<S177>/Cl delta'
   *   '<S178>/Cm delta'
   *   '<S179>/Cn delta'
   */
  uint32_T pooled49[3];

  /* Computed Parameter: Cmbase_maxIndex
   * Referenced by: '<S178>/Cm base'
   */
  uint32_T Cmbase_maxIndex[2];
} ConstP_G2_CJ_Plant_Export_T;

/* External inputs (root inport signals with default storage) */
typedef struct {
  real_T pwm1;                         /* '<Root>/motor1' */
  real_T pwm2;                         /* '<Root>/motor2' */
  real_T pwm3;                         /* '<Root>/motor3' */
  real_T pwm4;                         /* '<Root>/motor4' */
  real_T terrain[15];                  /* '<Root>/terrain' */
  real_T wind_ned[3];                  /* '<Root>/wind_ned' */
} ExtU_G2_CJ_Plant_Export_T;

/* External outputs (root outports fed by signals with default storage) */
typedef struct {
  slBus1 state;                        /* '<Root>/state' */
  slBus2 atmosphere;                   /* '<Root>/atmosphere' */
  slBus3 force_moment;                 /* '<Root>/force_moment' */
  slBus4 rpm;                          /* '<Root>/rpm' */
} ExtY_G2_CJ_Plant_Export_T;

/* Real-time Model Data Structure */
struct tag_RTM_G2_CJ_Plant_Export_T {
  const char_T *errorStatus;
  RTWSolverInfo solverInfo;
  X_G2_CJ_Plant_Export_T *contStates;
  int_T *periodicContStateIndices;
  real_T *periodicContStateRanges;
  real_T *derivs;
  XDis_G2_CJ_Plant_Export_T *contStateDisabled;
  boolean_T zCCacheNeedsReset;
  boolean_T derivCacheNeedsReset;
  boolean_T CTOutputIncnstWithState;
  real_T odeY[21];
  real_T odeF[4][21];
  ODE4_IntgData intgData;

  /*
   * Sizes:
   * The following substructure contains sizes information
   * for many of the model attributes such as inputs, outputs,
   * dwork, sample times, etc.
   */
  struct {
    int_T numContStates;
    int_T numPeriodicContStates;
    int_T numSampTimes;
  } Sizes;

  /*
   * Timing:
   * The following substructure contains information regarding
   * the timing information for the model.
   */
  struct {
    uint32_T clockTick0;
    time_T stepSize0;
    uint32_T clockTick1;
    boolean_T firstInitCondFlag;
    struct {
      uint8_T TID[3];
    } TaskCounters;

    time_T tStart;
    SimTimeStep simTimeStep;
    boolean_T stopRequestedFlag;
    time_T *t;
    time_T tArray[3];
  } Timing;
};

/* Block signals (default storage) */
extern B_G2_CJ_Plant_Export_T G2_CJ_Plant_Export_B;

/* Continuous states (default storage) */
extern X_G2_CJ_Plant_Export_T G2_CJ_Plant_Export_X;

/* Disabled states (default storage) */
extern XDis_G2_CJ_Plant_Export_T G2_CJ_Plant_Export_XDis;

/* Block states (default storage) */
extern DW_G2_CJ_Plant_Export_T G2_CJ_Plant_Export_DW;

/* External inputs (root inport signals with default storage) */
extern ExtU_G2_CJ_Plant_Export_T G2_CJ_Plant_Export_U;

/* External outputs (root outports fed by signals with default storage) */
extern ExtY_G2_CJ_Plant_Export_T G2_CJ_Plant_Export_Y;
extern const ConstB_G2_CJ_Plant_Export_T G2_CJ_Plant_Export_ConstB;/* constant block i/o */

/* Constant parameters (default storage) */
extern const ConstP_G2_CJ_Plant_Export_T G2_CJ_Plant_Export_ConstP;

/* Model entry point functions */
extern void G2_CJ_Plant_Export_initialize(void);
extern void G2_CJ_Plant_Export_output(void);
extern void G2_CJ_Plant_Export_update(void);
extern void G2_CJ_Plant_Export_terminate(void);

/* Real-time Model object */
extern RT_MODEL_G2_CJ_Plant_Export_T *const G2_CJ_Plant_Export_M;

/*-
 * These blocks were eliminated from the model due to optimizations:
 *
 * Block '<S253>/Gain' : Unused code path elimination
 * Block '<S258>/Add' : Unused code path elimination
 * Block '<S258>/Atan' : Unused code path elimination
 * Block '<S258>/Sqrt' : Unused code path elimination
 * Block '<S258>/Square' : Unused code path elimination
 * Block '<S258>/Square1' : Unused code path elimination
 * Block '<S245>/Constant' : Unused code path elimination
 * Block '<S245>/Gain' : Unused code path elimination
 * Block '<S245>/Product' : Unused code path elimination
 * Block '<S245>/Square' : Unused code path elimination
 * Block '<S245>/Square1' : Unused code path elimination
 * Block '<S245>/Square2' : Unused code path elimination
 * Block '<S246>/1-D Lookup Table' : Unused code path elimination
 * Block '<S276>/Gain' : Unused code path elimination
 * Block '<S281>/Add' : Unused code path elimination
 * Block '<S281>/Atan' : Unused code path elimination
 * Block '<S281>/Sqrt' : Unused code path elimination
 * Block '<S281>/Square' : Unused code path elimination
 * Block '<S281>/Square1' : Unused code path elimination
 * Block '<S268>/Constant' : Unused code path elimination
 * Block '<S268>/Gain' : Unused code path elimination
 * Block '<S268>/Product' : Unused code path elimination
 * Block '<S268>/Square' : Unused code path elimination
 * Block '<S268>/Square1' : Unused code path elimination
 * Block '<S268>/Square2' : Unused code path elimination
 * Block '<S269>/1-D Lookup Table' : Unused code path elimination
 * Block '<S299>/Gain' : Unused code path elimination
 * Block '<S304>/Add' : Unused code path elimination
 * Block '<S304>/Atan' : Unused code path elimination
 * Block '<S304>/Sqrt' : Unused code path elimination
 * Block '<S304>/Square' : Unused code path elimination
 * Block '<S304>/Square1' : Unused code path elimination
 * Block '<S291>/Constant' : Unused code path elimination
 * Block '<S291>/Gain' : Unused code path elimination
 * Block '<S291>/Product' : Unused code path elimination
 * Block '<S291>/Square' : Unused code path elimination
 * Block '<S291>/Square1' : Unused code path elimination
 * Block '<S291>/Square2' : Unused code path elimination
 * Block '<S292>/1-D Lookup Table' : Unused code path elimination
 * Block '<S322>/Gain' : Unused code path elimination
 * Block '<S327>/Add' : Unused code path elimination
 * Block '<S327>/Atan' : Unused code path elimination
 * Block '<S327>/Sqrt' : Unused code path elimination
 * Block '<S327>/Square' : Unused code path elimination
 * Block '<S327>/Square1' : Unused code path elimination
 * Block '<S314>/Constant' : Unused code path elimination
 * Block '<S314>/Gain' : Unused code path elimination
 * Block '<S314>/Product' : Unused code path elimination
 * Block '<S314>/Square' : Unused code path elimination
 * Block '<S314>/Square1' : Unused code path elimination
 * Block '<S314>/Square2' : Unused code path elimination
 * Block '<S315>/1-D Lookup Table' : Unused code path elimination
 * Block '<S2>/Reshape1' : Reshape block reduction
 * Block '<S24>/Reshape (9) to [3x3] column-major' : Reshape block reduction
 * Block '<S29>/Unit Conversion' : Eliminated nontunable gain of 1
 * Block '<S31>/Unit Conversion' : Eliminated nontunable gain of 1
 * Block '<S33>/Reshape 3x3 -> 9' : Reshape block reduction
 * Block '<S70>/Reshape' : Reshape block reduction
 * Block '<S34>/Reshape 3x3 -> 9' : Reshape block reduction
 * Block '<S111>/Reshape' : Reshape block reduction
 * Block '<S131>/Reshape (9) to [3x3] column-major' : Reshape block reduction
 * Block '<S139>/Unit Conversion' : Eliminated nontunable gain of 1
 * Block '<S140>/Unit Conversion' : Eliminated nontunable gain of 1
 * Block '<S141>/Unit Conversion' : Eliminated nontunable gain of 1
 * Block '<S142>/Unit Conversion' : Eliminated nontunable gain of 1
 * Block '<S143>/Unit Conversion' : Eliminated nontunable gain of 1
 * Block '<S199>/Reshape (9) to [3x3] column-major' : Reshape block reduction
 * Block '<S212>/Reshape (9) to [3x3] column-major' : Reshape block reduction
 * Block '<S231>/Reshape (9) to [3x3] column-major' : Reshape block reduction
 * Block '<S232>/Reshape (9) to [3x3] column-major' : Reshape block reduction
 * Block '<S250>/Reshape (9) to [3x3] column-major' : Reshape block reduction
 * Block '<S259>/Reshape (9) to [3x3] column-major' : Reshape block reduction
 * Block '<S273>/Reshape (9) to [3x3] column-major' : Reshape block reduction
 * Block '<S282>/Reshape (9) to [3x3] column-major' : Reshape block reduction
 * Block '<S296>/Reshape (9) to [3x3] column-major' : Reshape block reduction
 * Block '<S305>/Reshape (9) to [3x3] column-major' : Reshape block reduction
 * Block '<S319>/Reshape (9) to [3x3] column-major' : Reshape block reduction
 * Block '<S328>/Reshape (9) to [3x3] column-major' : Reshape block reduction
 * Block '<S144>/Constant' : Unused code path elimination
 * Block '<S145>/Constant' : Unused code path elimination
 * Block '<S146>/Constant' : Unused code path elimination
 * Block '<S147>/Constant' : Unused code path elimination
 */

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
 * '<Root>' : 'G2_CJ_Plant_Export'
 * '<S1>'   : 'G2_CJ_Plant_Export/CJ_Core'
 * '<S2>'   : 'G2_CJ_Plant_Export/CJ_Core/Equation of Motion'
 * '<S3>'   : 'G2_CJ_Plant_Export/CJ_Core/Ground Support'
 * '<S4>'   : 'G2_CJ_Plant_Export/CJ_Core/Subsystem15'
 * '<S5>'   : 'G2_CJ_Plant_Export/CJ_Core/Subsystem2'
 * '<S6>'   : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model'
 * '<S7>'   : 'G2_CJ_Plant_Export/CJ_Core/Equation of Motion/Cross Product'
 * '<S8>'   : 'G2_CJ_Plant_Export/CJ_Core/Equation of Motion/Cross Product1'
 * '<S9>'   : 'G2_CJ_Plant_Export/CJ_Core/Equation of Motion/Cross Product3'
 * '<S10>'  : 'G2_CJ_Plant_Export/CJ_Core/Equation of Motion/MATLAB Function'
 * '<S11>'  : 'G2_CJ_Plant_Export/CJ_Core/Equation of Motion/Radians to Degrees'
 * '<S12>'  : 'G2_CJ_Plant_Export/CJ_Core/Equation of Motion/Radians to Degrees1'
 * '<S13>'  : 'G2_CJ_Plant_Export/CJ_Core/Equation of Motion/Radians to Degrees2'
 * '<S14>'  : 'G2_CJ_Plant_Export/CJ_Core/Equation of Motion/Radians to Degrees3'
 * '<S15>'  : 'G2_CJ_Plant_Export/CJ_Core/Equation of Motion/Radians to Degrees4'
 * '<S16>'  : 'G2_CJ_Plant_Export/CJ_Core/Equation of Motion/Radians to Degrees5'
 * '<S17>'  : 'G2_CJ_Plant_Export/CJ_Core/Equation of Motion/Radians to Degrees6'
 * '<S18>'  : 'G2_CJ_Plant_Export/CJ_Core/Equation of Motion/Rotation Angles to Direction Cosine Matrix'
 * '<S19>'  : 'G2_CJ_Plant_Export/CJ_Core/Equation of Motion/Subsystem6'
 * '<S20>'  : 'G2_CJ_Plant_Export/CJ_Core/Equation of Motion/Subsystem7'
 * '<S21>'  : 'G2_CJ_Plant_Export/CJ_Core/Equation of Motion/Subsystem8'
 * '<S22>'  : 'G2_CJ_Plant_Export/CJ_Core/Equation of Motion/Variant Subsystem'
 * '<S23>'  : 'G2_CJ_Plant_Export/CJ_Core/Equation of Motion/WGS84 Gravity Model 1'
 * '<S24>'  : 'G2_CJ_Plant_Export/CJ_Core/Equation of Motion/Rotation Angles to Direction Cosine Matrix/Create 3x3 Matrix'
 * '<S25>'  : 'G2_CJ_Plant_Export/CJ_Core/Equation of Motion/Variant Subsystem/Quat_Simulation'
 * '<S26>'  : 'G2_CJ_Plant_Export/CJ_Core/Equation of Motion/Variant Subsystem/Quat_Simulation/MATLAB Function1'
 * '<S27>'  : 'G2_CJ_Plant_Export/CJ_Core/Equation of Motion/Variant Subsystem/Quat_Simulation/MATLAB Function2'
 * '<S28>'  : 'G2_CJ_Plant_Export/CJ_Core/Equation of Motion/Variant Subsystem/Quat_Simulation/MATLAB Function3'
 * '<S29>'  : 'G2_CJ_Plant_Export/CJ_Core/Equation of Motion/WGS84 Gravity Model 1/Acceleration Conversion'
 * '<S30>'  : 'G2_CJ_Plant_Export/CJ_Core/Equation of Motion/WGS84 Gravity Model 1/Angle Conversion'
 * '<S31>'  : 'G2_CJ_Plant_Export/CJ_Core/Equation of Motion/WGS84 Gravity Model 1/Length Conversion'
 * '<S32>'  : 'G2_CJ_Plant_Export/CJ_Core/Equation of Motion/WGS84 Gravity Model 1/Velocity Conversion2'
 * '<S33>'  : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions'
 * '<S34>'  : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions1'
 * '<S35>'  : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Euler to DCM'
 * '<S36>'  : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/MATLAB Function'
 * '<S37>'  : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Quaternion Inverse'
 * '<S38>'  : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Quaternion Multiplication'
 * '<S39>'  : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Subsystem'
 * '<S40>'  : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions/Negative Trace'
 * '<S41>'  : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions/Positive Trace'
 * '<S42>'  : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions/Validate DCM'
 * '<S43>'  : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions/trace(DCM)'
 * '<S44>'  : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions/Negative Trace/Maximum Value at DCM(1,1)'
 * '<S45>'  : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions/Negative Trace/Maximum Value at DCM(2,2)'
 * '<S46>'  : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions/Negative Trace/Maximum Value at DCM(3,3)'
 * '<S47>'  : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions/Negative Trace/diag(DCM)'
 * '<S48>'  : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions/Negative Trace/Maximum Value at DCM(1,1)/cos(phi)sin(theta)cos(psi) + sin(phi)sin(psi) -sin(theta)'
 * '<S49>'  : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions/Negative Trace/Maximum Value at DCM(1,1)/cos(theta)sin(phi) - (cos(phi)sin(theta)sin(psi) - sin(phi)cos(psi))'
 * '<S50>'  : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions/Negative Trace/Maximum Value at DCM(1,1)/cos(theta)sin(psi) + (sin(phi)sin(theta)cos(psi) - cos(phi)sin(psi))'
 * '<S51>'  : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions/Negative Trace/Maximum Value at DCM(1,1)/if s~=0; s=0.5//s'
 * '<S52>'  : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions/Negative Trace/Maximum Value at DCM(1,1)/u(1) -(u(5)+u(9)) +1'
 * '<S53>'  : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions/Negative Trace/Maximum Value at DCM(2,2)/cos(phi)sin(theta)cos(psi) + sin(phi)sin(psi) +sin(theta)'
 * '<S54>'  : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions/Negative Trace/Maximum Value at DCM(2,2)/cos(theta)sin(phi) + (cos(phi)sin(theta)sin(psi) - sin(phi)cos(psi))'
 * '<S55>'  : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions/Negative Trace/Maximum Value at DCM(2,2)/cos(theta)sin(psi) + (sin(phi)sin(theta)cos(psi) - cos(phi)sin(psi))'
 * '<S56>'  : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions/Negative Trace/Maximum Value at DCM(2,2)/if s~=0; s=0.5//s'
 * '<S57>'  : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions/Negative Trace/Maximum Value at DCM(2,2)/u(5) -(u(1)+u(9)) +1'
 * '<S58>'  : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions/Negative Trace/Maximum Value at DCM(3,3)/cos(phi)sin(theta)cos(psi) + sin(phi)sin(psi) -sin(theta)'
 * '<S59>'  : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions/Negative Trace/Maximum Value at DCM(3,3)/cos(theta)sin(phi) + (cos(phi)sin(theta)sin(psi) - sin(phi)cos(psi))'
 * '<S60>'  : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions/Negative Trace/Maximum Value at DCM(3,3)/cos(theta)sin(psi) - (sin(phi)sin(theta)cos(psi) - cos(phi)sin(psi))'
 * '<S61>'  : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions/Negative Trace/Maximum Value at DCM(3,3)/if s~=0; s=0.5//s'
 * '<S62>'  : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions/Negative Trace/Maximum Value at DCM(3,3)/u(9) -(u(1)+u(5)) +1'
 * '<S63>'  : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions/Positive Trace/cos(phi)sin(theta)cos(psi) + sin(phi)sin(psi) +sin(theta)'
 * '<S64>'  : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions/Positive Trace/cos(theta)sin(phi) - (cos(phi)sin(theta)sin(psi) - sin(phi)cos(psi))'
 * '<S65>'  : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions/Positive Trace/cos(theta)sin(psi) - (sin(phi)sin(theta)cos(psi) - cos(phi)sin(psi))'
 * '<S66>'  : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions/Validate DCM/If Warning//Error'
 * '<S67>'  : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions/Validate DCM/If Warning//Error/Else If Not Orthogonal'
 * '<S68>'  : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions/Validate DCM/If Warning//Error/Else No Action'
 * '<S69>'  : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions/Validate DCM/If Warning//Error/If Not Proper'
 * '<S70>'  : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions/Validate DCM/If Warning//Error/isNotOrthogonal'
 * '<S71>'  : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions/Validate DCM/If Warning//Error/isNotProper'
 * '<S72>'  : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions/Validate DCM/If Warning//Error/Else If Not Orthogonal/Error'
 * '<S73>'  : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions/Validate DCM/If Warning//Error/Else If Not Orthogonal/None'
 * '<S74>'  : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions/Validate DCM/If Warning//Error/Else If Not Orthogonal/Warning'
 * '<S75>'  : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions/Validate DCM/If Warning//Error/If Not Proper/Error'
 * '<S76>'  : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions/Validate DCM/If Warning//Error/If Not Proper/None'
 * '<S77>'  : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions/Validate DCM/If Warning//Error/If Not Proper/Warning'
 * '<S78>'  : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions/Validate DCM/If Warning//Error/isNotOrthogonal/transpose*dcm ~= eye(3)'
 * '<S79>'  : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions/Validate DCM/If Warning//Error/isNotProper/Determinant of 3x3 Matrix'
 * '<S80>'  : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions/Validate DCM/If Warning//Error/isNotProper/determinant does not equal 1'
 * '<S81>'  : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions1/Negative Trace'
 * '<S82>'  : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions1/Positive Trace'
 * '<S83>'  : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions1/Validate DCM'
 * '<S84>'  : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions1/trace(DCM)'
 * '<S85>'  : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions1/Negative Trace/Maximum Value at DCM(1,1)'
 * '<S86>'  : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions1/Negative Trace/Maximum Value at DCM(2,2)'
 * '<S87>'  : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions1/Negative Trace/Maximum Value at DCM(3,3)'
 * '<S88>'  : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions1/Negative Trace/diag(DCM)'
 * '<S89>'  : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions1/Negative Trace/Maximum Value at DCM(1,1)/cos(phi)sin(theta)cos(psi) + sin(phi)sin(psi) -sin(theta)'
 * '<S90>'  : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions1/Negative Trace/Maximum Value at DCM(1,1)/cos(theta)sin(phi) - (cos(phi)sin(theta)sin(psi) - sin(phi)cos(psi))'
 * '<S91>'  : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions1/Negative Trace/Maximum Value at DCM(1,1)/cos(theta)sin(psi) + (sin(phi)sin(theta)cos(psi) - cos(phi)sin(psi))'
 * '<S92>'  : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions1/Negative Trace/Maximum Value at DCM(1,1)/if s~=0; s=0.5//s'
 * '<S93>'  : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions1/Negative Trace/Maximum Value at DCM(1,1)/u(1) -(u(5)+u(9)) +1'
 * '<S94>'  : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions1/Negative Trace/Maximum Value at DCM(2,2)/cos(phi)sin(theta)cos(psi) + sin(phi)sin(psi) +sin(theta)'
 * '<S95>'  : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions1/Negative Trace/Maximum Value at DCM(2,2)/cos(theta)sin(phi) + (cos(phi)sin(theta)sin(psi) - sin(phi)cos(psi))'
 * '<S96>'  : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions1/Negative Trace/Maximum Value at DCM(2,2)/cos(theta)sin(psi) + (sin(phi)sin(theta)cos(psi) - cos(phi)sin(psi))'
 * '<S97>'  : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions1/Negative Trace/Maximum Value at DCM(2,2)/if s~=0; s=0.5//s'
 * '<S98>'  : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions1/Negative Trace/Maximum Value at DCM(2,2)/u(5) -(u(1)+u(9)) +1'
 * '<S99>'  : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions1/Negative Trace/Maximum Value at DCM(3,3)/cos(phi)sin(theta)cos(psi) + sin(phi)sin(psi) -sin(theta)'
 * '<S100>' : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions1/Negative Trace/Maximum Value at DCM(3,3)/cos(theta)sin(phi) + (cos(phi)sin(theta)sin(psi) - sin(phi)cos(psi))'
 * '<S101>' : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions1/Negative Trace/Maximum Value at DCM(3,3)/cos(theta)sin(psi) - (sin(phi)sin(theta)cos(psi) - cos(phi)sin(psi))'
 * '<S102>' : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions1/Negative Trace/Maximum Value at DCM(3,3)/if s~=0; s=0.5//s'
 * '<S103>' : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions1/Negative Trace/Maximum Value at DCM(3,3)/u(9) -(u(1)+u(5)) +1'
 * '<S104>' : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions1/Positive Trace/cos(phi)sin(theta)cos(psi) + sin(phi)sin(psi) +sin(theta)'
 * '<S105>' : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions1/Positive Trace/cos(theta)sin(phi) - (cos(phi)sin(theta)sin(psi) - sin(phi)cos(psi))'
 * '<S106>' : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions1/Positive Trace/cos(theta)sin(psi) - (sin(phi)sin(theta)cos(psi) - cos(phi)sin(psi))'
 * '<S107>' : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions1/Validate DCM/If Warning//Error'
 * '<S108>' : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions1/Validate DCM/If Warning//Error/Else If Not Orthogonal'
 * '<S109>' : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions1/Validate DCM/If Warning//Error/Else No Action'
 * '<S110>' : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions1/Validate DCM/If Warning//Error/If Not Proper'
 * '<S111>' : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions1/Validate DCM/If Warning//Error/isNotOrthogonal'
 * '<S112>' : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions1/Validate DCM/If Warning//Error/isNotProper'
 * '<S113>' : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions1/Validate DCM/If Warning//Error/Else If Not Orthogonal/Error'
 * '<S114>' : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions1/Validate DCM/If Warning//Error/Else If Not Orthogonal/None'
 * '<S115>' : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions1/Validate DCM/If Warning//Error/Else If Not Orthogonal/Warning'
 * '<S116>' : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions1/Validate DCM/If Warning//Error/If Not Proper/Error'
 * '<S117>' : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions1/Validate DCM/If Warning//Error/If Not Proper/None'
 * '<S118>' : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions1/Validate DCM/If Warning//Error/If Not Proper/Warning'
 * '<S119>' : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions1/Validate DCM/If Warning//Error/isNotOrthogonal/transpose*dcm ~= eye(3)'
 * '<S120>' : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions1/Validate DCM/If Warning//Error/isNotProper/Determinant of 3x3 Matrix'
 * '<S121>' : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Direction Cosine Matrix  to Quaternions1/Validate DCM/If Warning//Error/isNotProper/determinant does not equal 1'
 * '<S122>' : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Euler to DCM/A11'
 * '<S123>' : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Euler to DCM/A12'
 * '<S124>' : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Euler to DCM/A13'
 * '<S125>' : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Euler to DCM/A21'
 * '<S126>' : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Euler to DCM/A22'
 * '<S127>' : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Euler to DCM/A23'
 * '<S128>' : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Euler to DCM/A31'
 * '<S129>' : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Euler to DCM/A32'
 * '<S130>' : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Euler to DCM/A33'
 * '<S131>' : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Euler to DCM/Create Transformation Matrix'
 * '<S132>' : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Quaternion Inverse/Quaternion Conjugate'
 * '<S133>' : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Quaternion Inverse/Quaternion Norm'
 * '<S134>' : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Quaternion Multiplication/q0'
 * '<S135>' : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Quaternion Multiplication/q1'
 * '<S136>' : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Quaternion Multiplication/q2'
 * '<S137>' : 'G2_CJ_Plant_Export/CJ_Core/Ground Support/Quaternion Multiplication/q3'
 * '<S138>' : 'G2_CJ_Plant_Export/CJ_Core/Subsystem15/Atmosphere'
 * '<S139>' : 'G2_CJ_Plant_Export/CJ_Core/Subsystem15/Atmosphere/Density Conversion'
 * '<S140>' : 'G2_CJ_Plant_Export/CJ_Core/Subsystem15/Atmosphere/Length Conversion'
 * '<S141>' : 'G2_CJ_Plant_Export/CJ_Core/Subsystem15/Atmosphere/Pressure Conversion'
 * '<S142>' : 'G2_CJ_Plant_Export/CJ_Core/Subsystem15/Atmosphere/Temperature Conversion'
 * '<S143>' : 'G2_CJ_Plant_Export/CJ_Core/Subsystem15/Atmosphere/Velocity Conversion'
 * '<S144>' : 'G2_CJ_Plant_Export/CJ_Core/Subsystem2/Motor Model'
 * '<S145>' : 'G2_CJ_Plant_Export/CJ_Core/Subsystem2/Motor Model1'
 * '<S146>' : 'G2_CJ_Plant_Export/CJ_Core/Subsystem2/Motor Model2'
 * '<S147>' : 'G2_CJ_Plant_Export/CJ_Core/Subsystem2/Motor Model3'
 * '<S148>' : 'G2_CJ_Plant_Export/CJ_Core/Subsystem2/Motor Model/Cold Start & Closed-loop Sync1'
 * '<S149>' : 'G2_CJ_Plant_Export/CJ_Core/Subsystem2/Motor Model/MotorDynamics1'
 * '<S150>' : 'G2_CJ_Plant_Export/CJ_Core/Subsystem2/Motor Model/SteadyMap1'
 * '<S151>' : 'G2_CJ_Plant_Export/CJ_Core/Subsystem2/Motor Model/MotorDynamics1/DriverResponse'
 * '<S152>' : 'G2_CJ_Plant_Export/CJ_Core/Subsystem2/Motor Model/MotorDynamics1/RotorResponse'
 * '<S153>' : 'G2_CJ_Plant_Export/CJ_Core/Subsystem2/Motor Model/SteadyMap1/VoltageCorrection'
 * '<S154>' : 'G2_CJ_Plant_Export/CJ_Core/Subsystem2/Motor Model1/Cold Start & Closed-loop Sync1'
 * '<S155>' : 'G2_CJ_Plant_Export/CJ_Core/Subsystem2/Motor Model1/MotorDynamics1'
 * '<S156>' : 'G2_CJ_Plant_Export/CJ_Core/Subsystem2/Motor Model1/SteadyMap1'
 * '<S157>' : 'G2_CJ_Plant_Export/CJ_Core/Subsystem2/Motor Model1/MotorDynamics1/DriverResponse'
 * '<S158>' : 'G2_CJ_Plant_Export/CJ_Core/Subsystem2/Motor Model1/MotorDynamics1/RotorResponse'
 * '<S159>' : 'G2_CJ_Plant_Export/CJ_Core/Subsystem2/Motor Model1/SteadyMap1/VoltageCorrection'
 * '<S160>' : 'G2_CJ_Plant_Export/CJ_Core/Subsystem2/Motor Model2/Cold Start & Closed-loop Sync1'
 * '<S161>' : 'G2_CJ_Plant_Export/CJ_Core/Subsystem2/Motor Model2/MotorDynamics1'
 * '<S162>' : 'G2_CJ_Plant_Export/CJ_Core/Subsystem2/Motor Model2/SteadyMap1'
 * '<S163>' : 'G2_CJ_Plant_Export/CJ_Core/Subsystem2/Motor Model2/MotorDynamics1/DriverResponse'
 * '<S164>' : 'G2_CJ_Plant_Export/CJ_Core/Subsystem2/Motor Model2/MotorDynamics1/RotorResponse'
 * '<S165>' : 'G2_CJ_Plant_Export/CJ_Core/Subsystem2/Motor Model2/SteadyMap1/VoltageCorrection'
 * '<S166>' : 'G2_CJ_Plant_Export/CJ_Core/Subsystem2/Motor Model3/Cold Start & Closed-loop Sync1'
 * '<S167>' : 'G2_CJ_Plant_Export/CJ_Core/Subsystem2/Motor Model3/MotorDynamics1'
 * '<S168>' : 'G2_CJ_Plant_Export/CJ_Core/Subsystem2/Motor Model3/SteadyMap1'
 * '<S169>' : 'G2_CJ_Plant_Export/CJ_Core/Subsystem2/Motor Model3/MotorDynamics1/DriverResponse'
 * '<S170>' : 'G2_CJ_Plant_Export/CJ_Core/Subsystem2/Motor Model3/MotorDynamics1/RotorResponse'
 * '<S171>' : 'G2_CJ_Plant_Export/CJ_Core/Subsystem2/Motor Model3/SteadyMap1/VoltageCorrection'
 * '<S172>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Aircraft body'
 * '<S173>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop'
 * '<S174>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Aircraft body/CD cal'
 * '<S175>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Aircraft body/CL cal'
 * '<S176>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Aircraft body/CY cal'
 * '<S177>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Aircraft body/Cl cal'
 * '<S178>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Aircraft body/Cm cal'
 * '<S179>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Aircraft body/Cn cal'
 * '<S180>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Aircraft body/Subsystem'
 * '<S181>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Aircraft body/Subsystem11'
 * '<S182>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Aircraft body/Subsystem12'
 * '<S183>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Aircraft body/Subsystem13'
 * '<S184>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Aircraft body/Subsystem2'
 * '<S185>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Aircraft body/Subsystem6'
 * '<S186>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Aircraft body/Subsystem8'
 * '<S187>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Aircraft body/Subsystem9'
 * '<S188>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Aircraft body/Vehicle element'
 * '<S189>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Aircraft body/Subsystem/ '
 * '<S190>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Aircraft body/Subsystem11/ '
 * '<S191>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Aircraft body/Subsystem12/Cross Product'
 * '<S192>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Aircraft body/Subsystem12/Degrees to Radians'
 * '<S193>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Aircraft body/Subsystem12/Radians to Degrees1'
 * '<S194>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Aircraft body/Subsystem12/Radians to Degrees2'
 * '<S195>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Aircraft body/Subsystem12/Rotation Angles to Direction Cosine Matrix'
 * '<S196>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Aircraft body/Subsystem12/Subsystem6'
 * '<S197>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Aircraft body/Subsystem12/Subsystem7'
 * '<S198>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Aircraft body/Subsystem12/Subsystem8'
 * '<S199>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Aircraft body/Subsystem12/Rotation Angles to Direction Cosine Matrix/Create 3x3 Matrix'
 * '<S200>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Aircraft body/Subsystem13/ '
 * '<S201>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Aircraft body/Subsystem2/Degrees to Radians'
 * '<S202>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Aircraft body/Subsystem2/Direction Cosine Matrix Body to Wind'
 * '<S203>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Aircraft body/Subsystem2/Direction Cosine Matrix Body to Wind/A11'
 * '<S204>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Aircraft body/Subsystem2/Direction Cosine Matrix Body to Wind/A12'
 * '<S205>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Aircraft body/Subsystem2/Direction Cosine Matrix Body to Wind/A13'
 * '<S206>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Aircraft body/Subsystem2/Direction Cosine Matrix Body to Wind/A21'
 * '<S207>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Aircraft body/Subsystem2/Direction Cosine Matrix Body to Wind/A22'
 * '<S208>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Aircraft body/Subsystem2/Direction Cosine Matrix Body to Wind/A23'
 * '<S209>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Aircraft body/Subsystem2/Direction Cosine Matrix Body to Wind/A31'
 * '<S210>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Aircraft body/Subsystem2/Direction Cosine Matrix Body to Wind/A32'
 * '<S211>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Aircraft body/Subsystem2/Direction Cosine Matrix Body to Wind/A33'
 * '<S212>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Aircraft body/Subsystem2/Direction Cosine Matrix Body to Wind/Create Transformation Matrix'
 * '<S213>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Aircraft body/Subsystem6/ '
 * '<S214>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Aircraft body/Subsystem8/ '
 * '<S215>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Aircraft body/Subsystem9/ '
 * '<S216>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Aircraft body/Vehicle element/Cross Product'
 * '<S217>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Aircraft body/Vehicle element/Degrees to Radians'
 * '<S218>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Aircraft body/Vehicle element/Degrees to Radians1'
 * '<S219>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Aircraft body/Vehicle element/Degrees to Radians2'
 * '<S220>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Aircraft body/Vehicle element/Direction Cosine Matrix Body to Wind1'
 * '<S221>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Aircraft body/Vehicle element/Rotation Angles to Direction Cosine Matrix'
 * '<S222>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Aircraft body/Vehicle element/Direction Cosine Matrix Body to Wind1/A11'
 * '<S223>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Aircraft body/Vehicle element/Direction Cosine Matrix Body to Wind1/A12'
 * '<S224>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Aircraft body/Vehicle element/Direction Cosine Matrix Body to Wind1/A13'
 * '<S225>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Aircraft body/Vehicle element/Direction Cosine Matrix Body to Wind1/A21'
 * '<S226>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Aircraft body/Vehicle element/Direction Cosine Matrix Body to Wind1/A22'
 * '<S227>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Aircraft body/Vehicle element/Direction Cosine Matrix Body to Wind1/A23'
 * '<S228>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Aircraft body/Vehicle element/Direction Cosine Matrix Body to Wind1/A31'
 * '<S229>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Aircraft body/Vehicle element/Direction Cosine Matrix Body to Wind1/A32'
 * '<S230>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Aircraft body/Vehicle element/Direction Cosine Matrix Body to Wind1/A33'
 * '<S231>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Aircraft body/Vehicle element/Direction Cosine Matrix Body to Wind1/Create Transformation Matrix'
 * '<S232>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Aircraft body/Vehicle element/Rotation Angles to Direction Cosine Matrix/Create 3x3 Matrix'
 * '<S233>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop1'
 * '<S234>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop2'
 * '<S235>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop3'
 * '<S236>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop4'
 * '<S237>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop1/Compare To Constant'
 * '<S238>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop1/Degrees to Radians'
 * '<S239>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop1/Motor'
 * '<S240>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop1/Subsystem'
 * '<S241>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop1/Subsystem1'
 * '<S242>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop1/Subsystem12'
 * '<S243>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop1/Subsystem17'
 * '<S244>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop1/Subsystem18'
 * '<S245>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop1/Subsystem2'
 * '<S246>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop1/Subsystem3'
 * '<S247>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop1/Motor/Cross Product'
 * '<S248>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop1/Motor/Degrees to Radians2'
 * '<S249>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop1/Motor/Rotation Angles to Direction Cosine Matrix'
 * '<S250>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop1/Motor/Rotation Angles to Direction Cosine Matrix/Create 3x3 Matrix'
 * '<S251>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop1/Subsystem12/Cross Product'
 * '<S252>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop1/Subsystem12/Degrees to Radians'
 * '<S253>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop1/Subsystem12/Radians to Degrees1'
 * '<S254>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop1/Subsystem12/Radians to Degrees2'
 * '<S255>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop1/Subsystem12/Rotation Angles to Direction Cosine Matrix'
 * '<S256>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop1/Subsystem12/Subsystem6'
 * '<S257>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop1/Subsystem12/Subsystem7'
 * '<S258>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop1/Subsystem12/Subsystem8'
 * '<S259>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop1/Subsystem12/Rotation Angles to Direction Cosine Matrix/Create 3x3 Matrix'
 * '<S260>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop2/Compare To Constant'
 * '<S261>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop2/Degrees to Radians'
 * '<S262>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop2/Motor'
 * '<S263>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop2/Subsystem'
 * '<S264>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop2/Subsystem1'
 * '<S265>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop2/Subsystem12'
 * '<S266>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop2/Subsystem17'
 * '<S267>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop2/Subsystem18'
 * '<S268>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop2/Subsystem2'
 * '<S269>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop2/Subsystem3'
 * '<S270>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop2/Motor/Cross Product'
 * '<S271>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop2/Motor/Degrees to Radians2'
 * '<S272>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop2/Motor/Rotation Angles to Direction Cosine Matrix'
 * '<S273>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop2/Motor/Rotation Angles to Direction Cosine Matrix/Create 3x3 Matrix'
 * '<S274>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop2/Subsystem12/Cross Product'
 * '<S275>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop2/Subsystem12/Degrees to Radians'
 * '<S276>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop2/Subsystem12/Radians to Degrees1'
 * '<S277>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop2/Subsystem12/Radians to Degrees2'
 * '<S278>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop2/Subsystem12/Rotation Angles to Direction Cosine Matrix'
 * '<S279>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop2/Subsystem12/Subsystem6'
 * '<S280>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop2/Subsystem12/Subsystem7'
 * '<S281>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop2/Subsystem12/Subsystem8'
 * '<S282>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop2/Subsystem12/Rotation Angles to Direction Cosine Matrix/Create 3x3 Matrix'
 * '<S283>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop3/Compare To Constant'
 * '<S284>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop3/Degrees to Radians'
 * '<S285>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop3/Motor'
 * '<S286>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop3/Subsystem'
 * '<S287>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop3/Subsystem1'
 * '<S288>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop3/Subsystem12'
 * '<S289>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop3/Subsystem17'
 * '<S290>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop3/Subsystem18'
 * '<S291>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop3/Subsystem2'
 * '<S292>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop3/Subsystem3'
 * '<S293>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop3/Motor/Cross Product'
 * '<S294>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop3/Motor/Degrees to Radians2'
 * '<S295>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop3/Motor/Rotation Angles to Direction Cosine Matrix'
 * '<S296>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop3/Motor/Rotation Angles to Direction Cosine Matrix/Create 3x3 Matrix'
 * '<S297>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop3/Subsystem12/Cross Product'
 * '<S298>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop3/Subsystem12/Degrees to Radians'
 * '<S299>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop3/Subsystem12/Radians to Degrees1'
 * '<S300>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop3/Subsystem12/Radians to Degrees2'
 * '<S301>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop3/Subsystem12/Rotation Angles to Direction Cosine Matrix'
 * '<S302>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop3/Subsystem12/Subsystem6'
 * '<S303>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop3/Subsystem12/Subsystem7'
 * '<S304>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop3/Subsystem12/Subsystem8'
 * '<S305>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop3/Subsystem12/Rotation Angles to Direction Cosine Matrix/Create 3x3 Matrix'
 * '<S306>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop4/Compare To Constant'
 * '<S307>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop4/Degrees to Radians'
 * '<S308>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop4/Motor'
 * '<S309>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop4/Subsystem'
 * '<S310>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop4/Subsystem1'
 * '<S311>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop4/Subsystem12'
 * '<S312>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop4/Subsystem17'
 * '<S313>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop4/Subsystem18'
 * '<S314>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop4/Subsystem2'
 * '<S315>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop4/Subsystem3'
 * '<S316>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop4/Motor/Cross Product'
 * '<S317>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop4/Motor/Degrees to Radians2'
 * '<S318>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop4/Motor/Rotation Angles to Direction Cosine Matrix'
 * '<S319>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop4/Motor/Rotation Angles to Direction Cosine Matrix/Create 3x3 Matrix'
 * '<S320>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop4/Subsystem12/Cross Product'
 * '<S321>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop4/Subsystem12/Degrees to Radians'
 * '<S322>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop4/Subsystem12/Radians to Degrees1'
 * '<S323>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop4/Subsystem12/Radians to Degrees2'
 * '<S324>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop4/Subsystem12/Rotation Angles to Direction Cosine Matrix'
 * '<S325>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop4/Subsystem12/Subsystem6'
 * '<S326>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop4/Subsystem12/Subsystem7'
 * '<S327>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop4/Subsystem12/Subsystem8'
 * '<S328>' : 'G2_CJ_Plant_Export/CJ_Core/Vehicle Model/Prop/Prop4/Subsystem12/Rotation Angles to Direction Cosine Matrix/Create 3x3 Matrix'
 */
#endif                                 /* G2_CJ_Plant_Export_h_ */

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
