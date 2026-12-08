/*
 * File: CJ_Gazebo_Plant.h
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

#ifndef CJ_Gazebo_Plant_h_
#define CJ_Gazebo_Plant_h_
#ifndef CJ_Gazebo_Plant_COMMON_INCLUDES_
#define CJ_Gazebo_Plant_COMMON_INCLUDES_
#include "rtwtypes.h"
#include "rtw_continuous.h"
#include "rtw_solver.h"
#include "rt_nonfinite.h"
#include "math.h"
#endif                                 /* CJ_Gazebo_Plant_COMMON_INCLUDES_ */

#include "CJ_Gazebo_Plant_types.h"
#include <float.h>
#include <math.h>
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

/* Block states (default storage) for system '<S31>/Negative Trace' */
typedef struct {
  int8_T FindMaximumDiagonalValue_Active;/* '<S38>/Find Maximum Diagonal Value' */
} DW_NegativeTrace_CJ_Gazebo_Pl_T;

/* Block states (default storage) for system '<S136>/Cold Start & Closed-loop Sync1' */
typedef struct {
  real_T previous_rpm;             /* '<S136>/Cold Start & Closed-loop Sync1' */
  real_T start_time;               /* '<S136>/Cold Start & Closed-loop Sync1' */
  real_T coast_start_time;         /* '<S136>/Cold Start & Closed-loop Sync1' */
  boolean_T initialized_not_empty; /* '<S136>/Cold Start & Closed-loop Sync1' */
  boolean_T previous_active;       /* '<S136>/Cold Start & Closed-loop Sync1' */
  boolean_T has_start;             /* '<S136>/Cold Start & Closed-loop Sync1' */
} DW_ColdStartClosedloopSync1_C_T;

/* Block signals (default storage) */
typedef struct {
  real_T MatrixMultiply2[3];           /* '<S5>/Matrix Multiply2' */
  real_T Merge[4];                     /* '<S32>/Merge' */
  real_T Merge_e[4];                   /* '<S31>/Merge' */
  real_T Square;                       /* '<S235>/Square' */
  real_T MinMax;                       /* '<S225>/MinMax' */
  real_T Square_k;                     /* '<S258>/Square' */
  real_T MinMax_m;                     /* '<S226>/MinMax' */
  real_T Square_ky;                    /* '<S281>/Square' */
  real_T MinMax_k;                     /* '<S227>/MinMax' */
  real_T Square_f;                     /* '<S304>/Square' */
  real_T MinMax_a;                     /* '<S228>/MinMax' */
  real_T Add[3];                       /* '<S5>/Add' */
  real_T Square_c;                     /* '<S236>/Square' */
  real_T Square_h;                     /* '<S259>/Square' */
  real_T Square_a;                     /* '<S282>/Square' */
  real_T Square_a1;                    /* '<S305>/Square' */
  real_T Product1_f[3];                /* '<S5>/Product1' */
  real_T Saturation;                   /* '<S143>/Saturation' */
  real_T Divide;                       /* '<S144>/Divide' */
  real_T ApplyVoltage;                 /* '<S142>/ApplyVoltage' */
  real_T Saturation_h;                 /* '<S149>/Saturation' */
  real_T Divide_a;                     /* '<S150>/Divide' */
  real_T ApplyVoltage_l;               /* '<S148>/ApplyVoltage' */
  real_T Saturation_j;                 /* '<S155>/Saturation' */
  real_T Divide_f;                     /* '<S156>/Divide' */
  real_T ApplyVoltage_o;               /* '<S154>/ApplyVoltage' */
  real_T Saturation_m;                 /* '<S161>/Saturation' */
  real_T Divide_e;                     /* '<S162>/Divide' */
  real_T ApplyVoltage_n;               /* '<S160>/ApplyVoltage' */
  real_T F1[3];                        /* '<S6>/MATLAB Function' */
  real_T M1[3];                        /* '<S6>/MATLAB Function' */
  real_T dq[4];                        /* '<S27>/MATLAB Function1' */
} B_CJ_Gazebo_Plant_T;

/* Block states (default storage) for system '<Root>' */
typedef struct {
  real_T Product_DWORK4[9];            /* '<S5>/Product' */
  real_T delayed_target_RWORK[6145];   /* '<S141>/delayed_target ' */
  real_T startup_delay_target_RWORK[6145];/* '<S141>/startup_delay_target ' */
  real_T delayed_throttle_RWORK[6145]; /* '<S141>/delayed_throttle' */
  real_T startup_delay_throttle_RWORK[6145];/* '<S141>/startup_delay_throttle' */
  real_T delayed_target_RWORK_n[6145]; /* '<S147>/delayed_target ' */
  real_T startup_delay_target_RWORK_c[6145];/* '<S147>/startup_delay_target ' */
  real_T delayed_throttle_RWORK_o[6145];/* '<S147>/delayed_throttle' */
  real_T startup_delay_throttle_RWORK_a[6145];/* '<S147>/startup_delay_throttle' */
  real_T delayed_target_RWORK_l[6145]; /* '<S153>/delayed_target ' */
  real_T startup_delay_target_RWORK_f[6145];/* '<S153>/startup_delay_target ' */
  real_T delayed_throttle_RWORK_h[6145];/* '<S153>/delayed_throttle' */
  real_T startup_delay_throttle_RWORK_m[6145];/* '<S153>/startup_delay_throttle' */
  real_T delayed_target_RWORK_o[6145]; /* '<S159>/delayed_target ' */
  real_T startup_delay_target_RWORK_i[6145];/* '<S159>/startup_delay_target ' */
  real_T delayed_throttle_RWORK_n[6145];/* '<S159>/delayed_throttle' */
  real_T startup_delay_throttle_RWORK_ac[6145];/* '<S159>/startup_delay_throttle' */
  void *delayed_target_PWORK[2];       /* '<S141>/delayed_target ' */
  void *startup_delay_target_PWORK[2]; /* '<S141>/startup_delay_target ' */
  void *delayed_throttle_PWORK[2];     /* '<S141>/delayed_throttle' */
  void *startup_delay_throttle_PWORK[2];/* '<S141>/startup_delay_throttle' */
  void *delayed_target_PWORK_k[2];     /* '<S147>/delayed_target ' */
  void *startup_delay_target_PWORK_m[2];/* '<S147>/startup_delay_target ' */
  void *delayed_throttle_PWORK_l[2];   /* '<S147>/delayed_throttle' */
  void *startup_delay_throttle_PWORK_f[2];/* '<S147>/startup_delay_throttle' */
  void *delayed_target_PWORK_n[2];     /* '<S153>/delayed_target ' */
  void *startup_delay_target_PWORK_l[2];/* '<S153>/startup_delay_target ' */
  void *delayed_throttle_PWORK_n[2];   /* '<S153>/delayed_throttle' */
  void *startup_delay_throttle_PWORK_h[2];/* '<S153>/startup_delay_throttle' */
  void *delayed_target_PWORK_e[2];     /* '<S159>/delayed_target ' */
  void *startup_delay_target_PWORK_c[2];/* '<S159>/startup_delay_target ' */
  void *delayed_throttle_PWORK_p[2];   /* '<S159>/delayed_throttle' */
  void *startup_delay_throttle_PWORK_fd[2];/* '<S159>/startup_delay_throttle' */
  int_T delayed_target_IWORK[4];       /* '<S141>/delayed_target ' */
  int_T startup_delay_target_IWORK[4]; /* '<S141>/startup_delay_target ' */
  int_T delayed_throttle_IWORK[4];     /* '<S141>/delayed_throttle' */
  int_T startup_delay_throttle_IWORK[4];/* '<S141>/startup_delay_throttle' */
  int_T delayed_target_IWORK_c[4];     /* '<S147>/delayed_target ' */
  int_T startup_delay_target_IWORK_m[4];/* '<S147>/startup_delay_target ' */
  int_T delayed_throttle_IWORK_e[4];   /* '<S147>/delayed_throttle' */
  int_T startup_delay_throttle_IWORK_b[4];/* '<S147>/startup_delay_throttle' */
  int_T delayed_target_IWORK_p[4];     /* '<S153>/delayed_target ' */
  int_T startup_delay_target_IWORK_i[4];/* '<S153>/startup_delay_target ' */
  int_T delayed_throttle_IWORK_j[4];   /* '<S153>/delayed_throttle' */
  int_T startup_delay_throttle_IWORK_c[4];/* '<S153>/startup_delay_throttle' */
  int_T delayed_target_IWORK_e[4];     /* '<S159>/delayed_target ' */
  int_T startup_delay_target_IWORK_f[4];/* '<S159>/startup_delay_target ' */
  int_T delayed_throttle_IWORK_m[4];   /* '<S159>/delayed_throttle' */
  int_T startup_delay_throttle_IWORK_j[4];/* '<S159>/startup_delay_throttle' */
  int8_T If_ActiveSubsystem;           /* '<S32>/If' */
  int8_T If_ActiveSubsystem_j;         /* '<S31>/If' */
  int8_T If1_ActiveSubsystem;          /* '<S40>/If1' */
  int8_T If1_ActiveSubsystem_p;        /* '<S81>/If1' */
  int8_T takeoffFlag;                  /* '<S6>/MATLAB Function' */
  int8_T landFlag;                     /* '<S6>/MATLAB Function' */
  boolean_T Integrator4_DWORK1;        /* '<S27>/Integrator4' */
  boolean_T Integrator_RateB_DWORK1;   /* '<S5>/Integrator_RateB' */
  boolean_T Integrator_PosE_DWORK1;    /* '<S5>/Integrator_PosE' */
  boolean_T Integrator_VelB_DWORK1;    /* '<S5>/Integrator_VelB' */
  DW_ColdStartClosedloopSync1_C_T sf_ColdStartClosedloopSync1_l;
                                   /* '<S139>/Cold Start & Closed-loop Sync1' */
  DW_ColdStartClosedloopSync1_C_T sf_ColdStartClosedloopSync1_b;
                                   /* '<S138>/Cold Start & Closed-loop Sync1' */
  DW_ColdStartClosedloopSync1_C_T sf_ColdStartClosedloopSync1_j;
                                   /* '<S137>/Cold Start & Closed-loop Sync1' */
  DW_ColdStartClosedloopSync1_C_T sf_ColdStartClosedloopSync1;
                                   /* '<S136>/Cold Start & Closed-loop Sync1' */
  DW_NegativeTrace_CJ_Gazebo_Pl_T NegativeTrace_b;/* '<S32>/Negative Trace' */
  DW_NegativeTrace_CJ_Gazebo_Pl_T NegativeTrace;/* '<S31>/Negative Trace' */
} DW_CJ_Gazebo_Plant_T;

/* Continuous states (default storage) */
typedef struct {
  real_T Integrator4_CSTATE[4];        /* '<S27>/Integrator4' */
  real_T Integrator_RateB_CSTATE[3];   /* '<S5>/Integrator_RateB' */
  real_T Integrator_PosE_CSTATE[3];    /* '<S5>/Integrator_PosE' */
  real_T Integrator_VelB_CSTATE[3];    /* '<S5>/Integrator_VelB' */
  real_T Integrator_CSTATE;            /* '<S144>/Integrator' */
  real_T Integrator_CSTATE_p;          /* '<S150>/Integrator' */
  real_T Integrator_CSTATE_m;          /* '<S156>/Integrator' */
  real_T Integrator_CSTATE_k;          /* '<S162>/Integrator' */
  real_T Integrator_CSTATE_f;          /* '<S143>/Integrator' */
  real_T Integrator_CSTATE_n;          /* '<S149>/Integrator' */
  real_T Integrator_CSTATE_mw;         /* '<S155>/Integrator' */
  real_T Integrator_CSTATE_e;          /* '<S161>/Integrator' */
} X_CJ_Gazebo_Plant_T;

/* State derivatives (default storage) */
typedef struct {
  real_T Integrator4_CSTATE[4];        /* '<S27>/Integrator4' */
  real_T Integrator_RateB_CSTATE[3];   /* '<S5>/Integrator_RateB' */
  real_T Integrator_PosE_CSTATE[3];    /* '<S5>/Integrator_PosE' */
  real_T Integrator_VelB_CSTATE[3];    /* '<S5>/Integrator_VelB' */
  real_T Integrator_CSTATE;            /* '<S144>/Integrator' */
  real_T Integrator_CSTATE_p;          /* '<S150>/Integrator' */
  real_T Integrator_CSTATE_m;          /* '<S156>/Integrator' */
  real_T Integrator_CSTATE_k;          /* '<S162>/Integrator' */
  real_T Integrator_CSTATE_f;          /* '<S143>/Integrator' */
  real_T Integrator_CSTATE_n;          /* '<S149>/Integrator' */
  real_T Integrator_CSTATE_mw;         /* '<S155>/Integrator' */
  real_T Integrator_CSTATE_e;          /* '<S161>/Integrator' */
} XDot_CJ_Gazebo_Plant_T;

/* State disabled  */
typedef struct {
  boolean_T Integrator4_CSTATE[4];     /* '<S27>/Integrator4' */
  boolean_T Integrator_RateB_CSTATE[3];/* '<S5>/Integrator_RateB' */
  boolean_T Integrator_PosE_CSTATE[3]; /* '<S5>/Integrator_PosE' */
  boolean_T Integrator_VelB_CSTATE[3]; /* '<S5>/Integrator_VelB' */
  boolean_T Integrator_CSTATE;         /* '<S144>/Integrator' */
  boolean_T Integrator_CSTATE_p;       /* '<S150>/Integrator' */
  boolean_T Integrator_CSTATE_m;       /* '<S156>/Integrator' */
  boolean_T Integrator_CSTATE_k;       /* '<S162>/Integrator' */
  boolean_T Integrator_CSTATE_f;       /* '<S143>/Integrator' */
  boolean_T Integrator_CSTATE_n;       /* '<S149>/Integrator' */
  boolean_T Integrator_CSTATE_mw;      /* '<S155>/Integrator' */
  boolean_T Integrator_CSTATE_e;       /* '<S161>/Integrator' */
} XDis_CJ_Gazebo_Plant_T;

/* Invariant block signals (default storage) */
typedef struct {
  const real_T Product[9];             /* '<S5>/Product' */
  const real_T Gain1[3];               /* '<S184>/Gain1' */
  const real_T TmpSignalConversionAtsincos[3];
  const real_T sincos_o1[3];           /* '<S187>/sincos' */
  const real_T sincos_o2[3];           /* '<S187>/sincos' */
  const real_T Fcn11;                  /* '<S187>/Fcn11' */
  const real_T Fcn21;                  /* '<S187>/Fcn21' */
  const real_T Fcn31;                  /* '<S187>/Fcn31' */
  const real_T Fcn12;                  /* '<S187>/Fcn12' */
  const real_T Fcn22;                  /* '<S187>/Fcn22' */
  const real_T Fcn32;                  /* '<S187>/Fcn32' */
  const real_T Fcn13;                  /* '<S187>/Fcn13' */
  const real_T Fcn23;                  /* '<S187>/Fcn23' */
  const real_T Fcn33;                  /* '<S187>/Fcn33' */
  const real_T VectorConcatenate[9];   /* '<S191>/Vector Concatenate' */
  const real_T Square;                 /* '<S176>/Square' */
  const real_T Square1;                /* '<S176>/Square1' */
  const real_T Square2;                /* '<S176>/Square2' */
  const real_T Square3;                /* '<S176>/Square3' */
  const real_T Square4;                /* '<S176>/Square4' */
  const real_T Gain1_m[3];             /* '<S211>/Gain1' */
  const real_T TmpSignalConversionAtsinc_h[3];
  const real_T sincos_o1_h[3];         /* '<S213>/sincos' */
  const real_T sincos_o2_e[3];         /* '<S213>/sincos' */
  const real_T Fcn11_l;                /* '<S213>/Fcn11' */
  const real_T Fcn21_k;                /* '<S213>/Fcn21' */
  const real_T Fcn31_p;                /* '<S213>/Fcn31' */
  const real_T Fcn12_p;                /* '<S213>/Fcn12' */
  const real_T Fcn22_d;                /* '<S213>/Fcn22' */
  const real_T Fcn32_a;                /* '<S213>/Fcn32' */
  const real_T Fcn13_e;                /* '<S213>/Fcn13' */
  const real_T Fcn23_f;                /* '<S213>/Fcn23' */
  const real_T Fcn33_j;                /* '<S213>/Fcn33' */
  const real_T VectorConcatenate_f[9]; /* '<S224>/Vector Concatenate' */
  const real_T Transpose[9];           /* '<S180>/Transpose' */
  const real_T Gain1_c[3];             /* '<S240>/Gain1' */
  const real_T TmpSignalConversionAtsinc_k[3];
  const real_T sincos_o1_d[3];         /* '<S241>/sincos' */
  const real_T sincos_o2_b[3];         /* '<S241>/sincos' */
  const real_T Fcn11_p;                /* '<S241>/Fcn11' */
  const real_T Fcn21_d;                /* '<S241>/Fcn21' */
  const real_T Fcn31_k;                /* '<S241>/Fcn31' */
  const real_T Fcn12_k;                /* '<S241>/Fcn12' */
  const real_T Fcn22_c;                /* '<S241>/Fcn22' */
  const real_T Fcn32_l;                /* '<S241>/Fcn32' */
  const real_T Fcn13_d;                /* '<S241>/Fcn13' */
  const real_T Fcn23_d;                /* '<S241>/Fcn23' */
  const real_T Fcn33_p;                /* '<S241>/Fcn33' */
  const real_T VectorConcatenate_d[9]; /* '<S242>/Vector Concatenate' */
  const real_T Transpose_p[9];         /* '<S231>/Transpose' */
  const real_T Gain1_a[3];             /* '<S244>/Gain1' */
  const real_T TmpSignalConversionAtsinc_a[3];
  const real_T sincos_o1_a[3];         /* '<S247>/sincos' */
  const real_T sincos_o2_m[3];         /* '<S247>/sincos' */
  const real_T Fcn11_k;                /* '<S247>/Fcn11' */
  const real_T Fcn21_m;                /* '<S247>/Fcn21' */
  const real_T Fcn31_n;                /* '<S247>/Fcn31' */
  const real_T Fcn12_o;                /* '<S247>/Fcn12' */
  const real_T Fcn22_h;                /* '<S247>/Fcn22' */
  const real_T Fcn32_p;                /* '<S247>/Fcn32' */
  const real_T Fcn13_i;                /* '<S247>/Fcn13' */
  const real_T Fcn23_g;                /* '<S247>/Fcn23' */
  const real_T Fcn33_p3;               /* '<S247>/Fcn33' */
  const real_T VectorConcatenate_h[9]; /* '<S251>/Vector Concatenate' */
  const real_T Square1_g;              /* '<S235>/Square1' */
  const real_T Square2_g;              /* '<S235>/Square2' */
  const real_T Square1_i;              /* '<S236>/Square1' */
  const real_T Square2_a;              /* '<S236>/Square2' */
  const real_T Gain1_e[3];             /* '<S263>/Gain1' */
  const real_T TmpSignalConversionAtsinc_d[3];
  const real_T sincos_o1_l[3];         /* '<S264>/sincos' */
  const real_T sincos_o2_o[3];         /* '<S264>/sincos' */
  const real_T Fcn11_b;                /* '<S264>/Fcn11' */
  const real_T Fcn21_g;                /* '<S264>/Fcn21' */
  const real_T Fcn31_g;                /* '<S264>/Fcn31' */
  const real_T Fcn12_i;                /* '<S264>/Fcn12' */
  const real_T Fcn22_o;                /* '<S264>/Fcn22' */
  const real_T Fcn32_c;                /* '<S264>/Fcn32' */
  const real_T Fcn13_h;                /* '<S264>/Fcn13' */
  const real_T Fcn23_k;                /* '<S264>/Fcn23' */
  const real_T Fcn33_k;                /* '<S264>/Fcn33' */
  const real_T VectorConcatenate_p[9]; /* '<S265>/Vector Concatenate' */
  const real_T Transpose_a[9];         /* '<S254>/Transpose' */
  const real_T Gain1_f[3];             /* '<S267>/Gain1' */
  const real_T TmpSignalConversionAtsin_dy[3];
  const real_T sincos_o1_k[3];         /* '<S270>/sincos' */
  const real_T sincos_o2_mz[3];        /* '<S270>/sincos' */
  const real_T Fcn11_h;                /* '<S270>/Fcn11' */
  const real_T Fcn21_o;                /* '<S270>/Fcn21' */
  const real_T Fcn31_j;                /* '<S270>/Fcn31' */
  const real_T Fcn12_l;                /* '<S270>/Fcn12' */
  const real_T Fcn22_b;                /* '<S270>/Fcn22' */
  const real_T Fcn32_n;                /* '<S270>/Fcn32' */
  const real_T Fcn13_l;                /* '<S270>/Fcn13' */
  const real_T Fcn23_fo;               /* '<S270>/Fcn23' */
  const real_T Fcn33_h;                /* '<S270>/Fcn33' */
  const real_T VectorConcatenate_e[9]; /* '<S274>/Vector Concatenate' */
  const real_T Square1_c;              /* '<S258>/Square1' */
  const real_T Square2_i;              /* '<S258>/Square2' */
  const real_T Square1_ch;             /* '<S259>/Square1' */
  const real_T Square2_l;              /* '<S259>/Square2' */
  const real_T Gain1_mg[3];            /* '<S286>/Gain1' */
  const real_T TmpSignalConversionAtsinc_i[3];
  const real_T sincos_o1_i[3];         /* '<S287>/sincos' */
  const real_T sincos_o2_br[3];        /* '<S287>/sincos' */
  const real_T Fcn11_a;                /* '<S287>/Fcn11' */
  const real_T Fcn21_i;                /* '<S287>/Fcn21' */
  const real_T Fcn31_e;                /* '<S287>/Fcn31' */
  const real_T Fcn12_j;                /* '<S287>/Fcn12' */
  const real_T Fcn22_i;                /* '<S287>/Fcn22' */
  const real_T Fcn32_pi;               /* '<S287>/Fcn32' */
  const real_T Fcn13_ln;               /* '<S287>/Fcn13' */
  const real_T Fcn23_k3;               /* '<S287>/Fcn23' */
  const real_T Fcn33_f;                /* '<S287>/Fcn33' */
  const real_T VectorConcatenate_k[9]; /* '<S288>/Vector Concatenate' */
  const real_T Transpose_n[9];         /* '<S277>/Transpose' */
  const real_T Gain1_i[3];             /* '<S290>/Gain1' */
  const real_T TmpSignalConversionAtsinc_p[3];
  const real_T sincos_o1_o[3];         /* '<S293>/sincos' */
  const real_T sincos_o2_g[3];         /* '<S293>/sincos' */
  const real_T Fcn11_ba;               /* '<S293>/Fcn11' */
  const real_T Fcn21_e;                /* '<S293>/Fcn21' */
  const real_T Fcn31_es;               /* '<S293>/Fcn31' */
  const real_T Fcn12_ki;               /* '<S293>/Fcn12' */
  const real_T Fcn22_h4;               /* '<S293>/Fcn22' */
  const real_T Fcn32_o;                /* '<S293>/Fcn32' */
  const real_T Fcn13_c;                /* '<S293>/Fcn13' */
  const real_T Fcn23_ff;               /* '<S293>/Fcn23' */
  const real_T Fcn33_b;                /* '<S293>/Fcn33' */
  const real_T VectorConcatenate_pw[9];/* '<S297>/Vector Concatenate' */
  const real_T Square1_f;              /* '<S281>/Square1' */
  const real_T Square2_p;              /* '<S281>/Square2' */
  const real_T Square1_gs;             /* '<S282>/Square1' */
  const real_T Square2_gn;             /* '<S282>/Square2' */
  const real_T Gain1_d[3];             /* '<S309>/Gain1' */
  const real_T TmpSignalConversionAtsinc_n[3];
  const real_T sincos_o1_p[3];         /* '<S310>/sincos' */
  const real_T sincos_o2_k[3];         /* '<S310>/sincos' */
  const real_T Fcn11_k2;               /* '<S310>/Fcn11' */
  const real_T Fcn21_n;                /* '<S310>/Fcn21' */
  const real_T Fcn31_m;                /* '<S310>/Fcn31' */
  const real_T Fcn12_m;                /* '<S310>/Fcn12' */
  const real_T Fcn22_m;                /* '<S310>/Fcn22' */
  const real_T Fcn32_k;                /* '<S310>/Fcn32' */
  const real_T Fcn13_i0;               /* '<S310>/Fcn13' */
  const real_T Fcn23_p;                /* '<S310>/Fcn23' */
  const real_T Fcn33_n;                /* '<S310>/Fcn33' */
  const real_T VectorConcatenate_o[9]; /* '<S311>/Vector Concatenate' */
  const real_T Transpose_g[9];         /* '<S300>/Transpose' */
  const real_T Gain1_o[3];             /* '<S313>/Gain1' */
  const real_T TmpSignalConversionAtsinc_c[3];
  const real_T sincos_o1_kt[3];        /* '<S316>/sincos' */
  const real_T sincos_o2_mn[3];        /* '<S316>/sincos' */
  const real_T Fcn11_lt;               /* '<S316>/Fcn11' */
  const real_T Fcn21_p;                /* '<S316>/Fcn21' */
  const real_T Fcn31_f;                /* '<S316>/Fcn31' */
  const real_T Fcn12_f;                /* '<S316>/Fcn12' */
  const real_T Fcn22_f;                /* '<S316>/Fcn22' */
  const real_T Fcn32_e;                /* '<S316>/Fcn32' */
  const real_T Fcn13_c3;               /* '<S316>/Fcn13' */
  const real_T Fcn23_fp;               /* '<S316>/Fcn23' */
  const real_T Fcn33_c;                /* '<S316>/Fcn33' */
  const real_T VectorConcatenate_j[9]; /* '<S320>/Vector Concatenate' */
  const real_T Square1_l;              /* '<S304>/Square1' */
  const real_T Square2_b;              /* '<S304>/Square2' */
  const real_T Square1_j;              /* '<S305>/Square1' */
  const real_T Square2_lh;             /* '<S305>/Square2' */
} ConstB_CJ_Gazebo_Plant_T;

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
   *   '<S68>/Bias1'
   *   '<S109>/Bias1'
   */
  real_T pooled8[9];

  /* Expression: J
   * Referenced by: '<S5>/Inertial Matrix'
   */
  real_T InertialMatrix_Value[9];

  /* Expression: Aerodata.CD_base_TBL
   * Referenced by: '<S166>/CD base'
   */
  real_T CDbase_tableData[13];

  /* Pooled Parameter (Mixed Expressions)
   * Referenced by:
   *   '<S166>/CD base'
   *   '<S166>/CD delta'
   *   '<S167>/CL base'
   *   '<S167>/CL delta'
   *   '<S168>/CY delta'
   *   '<S169>/Cl delta'
   *   '<S170>/Cm base'
   *   '<S170>/Cm delta'
   *   '<S171>/Cn delta'
   */
  real_T pooled26[13];

  /* Expression: Aerodata.CD_delta_TBL
   * Referenced by: '<S166>/CD delta'
   */
  real_T CDdelta_tableData[143];

  /* Pooled Parameter (Mixed Expressions)
   * Referenced by:
   *   '<S166>/CD delta'
   *   '<S167>/CL delta'
   *   '<S168>/CY delta'
   *   '<S169>/Cl delta'
   *   '<S170>/Cm delta'
   *   '<S171>/Cn delta'
   */
  real_T pooled27[11];

  /* Expression: Aerodata.CY_delta_TBL
   * Referenced by: '<S168>/CY delta'
   */
  real_T CYdelta_tableData[715];

  /* Pooled Parameter (Mixed Expressions)
   * Referenced by:
   *   '<S168>/CY delta'
   *   '<S169>/Cl delta'
   *   '<S170>/Cm base'
   *   '<S170>/Cm delta'
   *   '<S171>/Cn delta'
   */
  real_T pooled28[5];

  /* Expression: Aerodata.CL_base_TBL
   * Referenced by: '<S167>/CL base'
   */
  real_T CLbase_tableData[13];

  /* Expression: Aerodata.CL_delta_TBL
   * Referenced by: '<S167>/CL delta'
   */
  real_T CLdelta_tableData[143];

  /* Pooled Parameter (Expression: Propdata.Ct_TBL)
   * Referenced by:
   *   '<S232>/1-D Lookup Table'
   *   '<S255>/1-D Lookup Table'
   *   '<S278>/1-D Lookup Table'
   *   '<S301>/1-D Lookup Table'
   */
  real_T pooled30[50];

  /* Pooled Parameter (Expression: Propdata.J_BP)
   * Referenced by:
   *   '<S232>/1-D Lookup Table'
   *   '<S233>/1-D Lookup Table'
   *   '<S255>/1-D Lookup Table'
   *   '<S256>/1-D Lookup Table'
   *   '<S278>/1-D Lookup Table'
   *   '<S279>/1-D Lookup Table'
   *   '<S301>/1-D Lookup Table'
   *   '<S302>/1-D Lookup Table'
   */
  real_T pooled31[50];

  /* Expression: Aerodata.Cl_delta_TBL
   * Referenced by: '<S169>/Cl delta'
   */
  real_T Cldelta_tableData[715];

  /* Expression: Aerodata.Cm_base_TBL
   * Referenced by: '<S170>/Cm base'
   */
  real_T Cmbase_tableData[65];

  /* Expression: Aerodata.Cm_delta_TBL
   * Referenced by: '<S170>/Cm delta'
   */
  real_T Cmdelta_tableData[715];

  /* Expression: Aerodata.Cn_delta_TBL
   * Referenced by: '<S171>/Cn delta'
   */
  real_T Cndelta_tableData[715];

  /* Expression: [1 1 0.5 0 0]
   * Referenced by: '<S176>/1-D Lookup Table'
   */
  real_T uDLookupTable_tableData[5];

  /* Expression: [-90 -80 -60 -30 30]
   * Referenced by: '<S176>/1-D Lookup Table'
   */
  real_T uDLookupTable_bp01Data[5];

  /* Pooled Parameter (Expression: Propdata.Cq_TBL)
   * Referenced by:
   *   '<S233>/1-D Lookup Table'
   *   '<S256>/1-D Lookup Table'
   *   '<S279>/1-D Lookup Table'
   *   '<S302>/1-D Lookup Table'
   */
  real_T pooled33[50];

  /* Pooled Parameter (Expression: Motordata.BaseRPM_Table)
   * Referenced by:
   *   '<S142>/BaseRPM_48V'
   *   '<S148>/BaseRPM_48V'
   *   '<S154>/BaseRPM_48V'
   *   '<S160>/BaseRPM_48V'
   */
  real_T pooled40[16];

  /* Pooled Parameter (Expression: Motordata.Throttle_BP)
   * Referenced by:
   *   '<S142>/BaseRPM_48V'
   *   '<S148>/BaseRPM_48V'
   *   '<S154>/BaseRPM_48V'
   *   '<S160>/BaseRPM_48V'
   */
  real_T pooled41[16];

  /* Pooled Parameter (Expression: Motordata.VoltageExp_Table)
   * Referenced by:
   *   '<S142>/VoltageExponent'
   *   '<S148>/VoltageExponent'
   *   '<S154>/VoltageExponent'
   *   '<S160>/VoltageExponent'
   */
  real_T pooled42[3];

  /* Pooled Parameter (Expression: Motordata.VoltageExp_BP)
   * Referenced by:
   *   '<S142>/VoltageExponent'
   *   '<S148>/VoltageExponent'
   *   '<S154>/VoltageExponent'
   *   '<S160>/VoltageExponent'
   */
  real_T pooled43[3];

  /* Pooled Parameter (Expression: )
   * Referenced by:
   *   '<S166>/CD delta'
   *   '<S167>/CL delta'
   */
  uint32_T pooled44[2];

  /* Pooled Parameter (Expression: )
   * Referenced by:
   *   '<S168>/CY delta'
   *   '<S169>/Cl delta'
   *   '<S170>/Cm delta'
   *   '<S171>/Cn delta'
   */
  uint32_T pooled45[3];

  /* Pooled Parameter (Expression: )
   * Referenced by:
   *   '<S168>/CY delta'
   *   '<S169>/Cl delta'
   *   '<S170>/Cm delta'
   *   '<S171>/Cn delta'
   */
  uint32_T pooled46[3];

  /* Computed Parameter: Cmbase_maxIndex
   * Referenced by: '<S170>/Cm base'
   */
  uint32_T Cmbase_maxIndex[2];
} ConstP_CJ_Gazebo_Plant_T;

/* External inputs (root inport signals with default storage) */
typedef struct {
  real_T pwm1;                         /* '<Root>/motor1' */
  real_T pwm2;                         /* '<Root>/motor2' */
  real_T pwm3;                         /* '<Root>/motor3' */
  real_T pwm4;                         /* '<Root>/motor4' */
  CJ_ExternalEnvironmentBus environment;/* '<Root>/environment' */
  CJ_NavigationInitializationBus nav_init;/* '<Root>/nav_init' */
} ExtU_CJ_Gazebo_Plant_T;

/* External outputs (root outports fed by signals with default storage) */
typedef struct {
  CJ_StateBus state;                   /* '<Root>/state' */
  CJ_AtmosphereBus atmosphere;         /* '<Root>/atmosphere' */
  CJ_ForceMomentBus force_moment;      /* '<Root>/force_moment' */
  CJ_RpmBus rpm;                       /* '<Root>/rpm' */
} ExtY_CJ_Gazebo_Plant_T;

/* Real-time Model Data Structure */
struct tag_RTM_CJ_Gazebo_Plant_T {
  const char_T *errorStatus;
  RTWSolverInfo solverInfo;
  X_CJ_Gazebo_Plant_T *contStates;
  int_T *periodicContStateIndices;
  real_T *periodicContStateRanges;
  real_T *derivs;
  XDis_CJ_Gazebo_Plant_T *contStateDisabled;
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
extern B_CJ_Gazebo_Plant_T CJ_Gazebo_Plant_B;

/* Continuous states (default storage) */
extern X_CJ_Gazebo_Plant_T CJ_Gazebo_Plant_X;

/* Disabled states (default storage) */
extern XDis_CJ_Gazebo_Plant_T CJ_Gazebo_Plant_XDis;

/* Block states (default storage) */
extern DW_CJ_Gazebo_Plant_T CJ_Gazebo_Plant_DW;

/* External inputs (root inport signals with default storage) */
extern ExtU_CJ_Gazebo_Plant_T CJ_Gazebo_Plant_U;

/* External outputs (root outports fed by signals with default storage) */
extern ExtY_CJ_Gazebo_Plant_T CJ_Gazebo_Plant_Y;
extern const ConstB_CJ_Gazebo_Plant_T CJ_Gazebo_Plant_ConstB;/* constant block i/o */

/* Constant parameters (default storage) */
extern const ConstP_CJ_Gazebo_Plant_T CJ_Gazebo_Plant_ConstP;

/* Model entry point functions */
extern void CJ_Gazebo_Plant_initialize(void);
extern void CJ_Gazebo_Plant_output(void);
extern void CJ_Gazebo_Plant_update(void);
extern void CJ_Gazebo_Plant_terminate(void);

/* Real-time Model object */
extern RT_MODEL_CJ_Gazebo_Plant_T *const CJ_Gazebo_Plant_M;

/*-
 * These blocks were eliminated from the model due to optimizations:
 *
 * Block '<S5>/Constant' : Unused code path elimination
 * Block '<S5>/Constant1' : Unused code path elimination
 * Block '<S5>/Constant3' : Unused code path elimination
 * Block '<S5>/ModelParam.envAltitude1' : Unused code path elimination
 * Block '<S5>/Saturation1' : Unused code path elimination
 * Block '<S27>/Constant3' : Unused code path elimination
 * Block '<S27>/Rotation Angles to Quaternions' : Unused code path elimination
 * Block '<S245>/Gain' : Unused code path elimination
 * Block '<S250>/Add' : Unused code path elimination
 * Block '<S250>/Atan' : Unused code path elimination
 * Block '<S250>/Sqrt' : Unused code path elimination
 * Block '<S250>/Square' : Unused code path elimination
 * Block '<S250>/Square1' : Unused code path elimination
 * Block '<S237>/Constant' : Unused code path elimination
 * Block '<S237>/Gain' : Unused code path elimination
 * Block '<S237>/Product' : Unused code path elimination
 * Block '<S237>/Square' : Unused code path elimination
 * Block '<S237>/Square1' : Unused code path elimination
 * Block '<S237>/Square2' : Unused code path elimination
 * Block '<S238>/1-D Lookup Table' : Unused code path elimination
 * Block '<S268>/Gain' : Unused code path elimination
 * Block '<S273>/Add' : Unused code path elimination
 * Block '<S273>/Atan' : Unused code path elimination
 * Block '<S273>/Sqrt' : Unused code path elimination
 * Block '<S273>/Square' : Unused code path elimination
 * Block '<S273>/Square1' : Unused code path elimination
 * Block '<S260>/Constant' : Unused code path elimination
 * Block '<S260>/Gain' : Unused code path elimination
 * Block '<S260>/Product' : Unused code path elimination
 * Block '<S260>/Square' : Unused code path elimination
 * Block '<S260>/Square1' : Unused code path elimination
 * Block '<S260>/Square2' : Unused code path elimination
 * Block '<S261>/1-D Lookup Table' : Unused code path elimination
 * Block '<S291>/Gain' : Unused code path elimination
 * Block '<S296>/Add' : Unused code path elimination
 * Block '<S296>/Atan' : Unused code path elimination
 * Block '<S296>/Sqrt' : Unused code path elimination
 * Block '<S296>/Square' : Unused code path elimination
 * Block '<S296>/Square1' : Unused code path elimination
 * Block '<S283>/Constant' : Unused code path elimination
 * Block '<S283>/Gain' : Unused code path elimination
 * Block '<S283>/Product' : Unused code path elimination
 * Block '<S283>/Square' : Unused code path elimination
 * Block '<S283>/Square1' : Unused code path elimination
 * Block '<S283>/Square2' : Unused code path elimination
 * Block '<S284>/1-D Lookup Table' : Unused code path elimination
 * Block '<S314>/Gain' : Unused code path elimination
 * Block '<S319>/Add' : Unused code path elimination
 * Block '<S319>/Atan' : Unused code path elimination
 * Block '<S319>/Sqrt' : Unused code path elimination
 * Block '<S319>/Square' : Unused code path elimination
 * Block '<S319>/Square1' : Unused code path elimination
 * Block '<S306>/Constant' : Unused code path elimination
 * Block '<S306>/Gain' : Unused code path elimination
 * Block '<S306>/Product' : Unused code path elimination
 * Block '<S306>/Square' : Unused code path elimination
 * Block '<S306>/Square1' : Unused code path elimination
 * Block '<S306>/Square2' : Unused code path elimination
 * Block '<S307>/1-D Lookup Table' : Unused code path elimination
 * Block '<S5>/Reshape1' : Reshape block reduction
 * Block '<S26>/Reshape (9) to [3x3] column-major' : Reshape block reduction
 * Block '<S31>/Reshape 3x3 -> 9' : Reshape block reduction
 * Block '<S68>/Reshape' : Reshape block reduction
 * Block '<S32>/Reshape 3x3 -> 9' : Reshape block reduction
 * Block '<S109>/Reshape' : Reshape block reduction
 * Block '<S129>/Reshape (9) to [3x3] column-major' : Reshape block reduction
 * Block '<S191>/Reshape (9) to [3x3] column-major' : Reshape block reduction
 * Block '<S204>/Reshape (9) to [3x3] column-major' : Reshape block reduction
 * Block '<S223>/Reshape (9) to [3x3] column-major' : Reshape block reduction
 * Block '<S224>/Reshape (9) to [3x3] column-major' : Reshape block reduction
 * Block '<S242>/Reshape (9) to [3x3] column-major' : Reshape block reduction
 * Block '<S251>/Reshape (9) to [3x3] column-major' : Reshape block reduction
 * Block '<S265>/Reshape (9) to [3x3] column-major' : Reshape block reduction
 * Block '<S274>/Reshape (9) to [3x3] column-major' : Reshape block reduction
 * Block '<S288>/Reshape (9) to [3x3] column-major' : Reshape block reduction
 * Block '<S297>/Reshape (9) to [3x3] column-major' : Reshape block reduction
 * Block '<S311>/Reshape (9) to [3x3] column-major' : Reshape block reduction
 * Block '<S320>/Reshape (9) to [3x3] column-major' : Reshape block reduction
 * Block '<S136>/Constant' : Unused code path elimination
 * Block '<S137>/Constant' : Unused code path elimination
 * Block '<S138>/Constant' : Unused code path elimination
 * Block '<S139>/Constant' : Unused code path elimination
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
 * '<Root>' : 'CJ_Gazebo_Plant'
 * '<S1>'   : 'CJ_Gazebo_Plant/CJ_PlantCore'
 * '<S2>'   : 'CJ_Gazebo_Plant/ExternalEnvironmentInterface'
 * '<S3>'   : 'CJ_Gazebo_Plant/NavigationInitialization'
 * '<S4>'   : 'CJ_Gazebo_Plant/PlantOutputInterface'
 * '<S5>'   : 'CJ_Gazebo_Plant/CJ_PlantCore/Equation of Motion'
 * '<S6>'   : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support'
 * '<S7>'   : 'CJ_Gazebo_Plant/CJ_PlantCore/Subsystem2'
 * '<S8>'   : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model'
 * '<S9>'   : 'CJ_Gazebo_Plant/CJ_PlantCore/Equation of Motion/Cross Product'
 * '<S10>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Equation of Motion/Cross Product1'
 * '<S11>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Equation of Motion/Cross Product3'
 * '<S12>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Equation of Motion/ExternalOriginFlatEarthToLLA'
 * '<S13>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Equation of Motion/MATLAB Function'
 * '<S14>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Equation of Motion/Radians to Degrees'
 * '<S15>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Equation of Motion/Radians to Degrees1'
 * '<S16>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Equation of Motion/Radians to Degrees2'
 * '<S17>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Equation of Motion/Radians to Degrees3'
 * '<S18>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Equation of Motion/Radians to Degrees4'
 * '<S19>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Equation of Motion/Radians to Degrees5'
 * '<S20>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Equation of Motion/Radians to Degrees6'
 * '<S21>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Equation of Motion/Rotation Angles to Direction Cosine Matrix'
 * '<S22>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Equation of Motion/Subsystem6'
 * '<S23>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Equation of Motion/Subsystem7'
 * '<S24>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Equation of Motion/Subsystem8'
 * '<S25>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Equation of Motion/Variant Subsystem'
 * '<S26>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Equation of Motion/Rotation Angles to Direction Cosine Matrix/Create 3x3 Matrix'
 * '<S27>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Equation of Motion/Variant Subsystem/Quat_Simulation'
 * '<S28>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Equation of Motion/Variant Subsystem/Quat_Simulation/MATLAB Function1'
 * '<S29>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Equation of Motion/Variant Subsystem/Quat_Simulation/MATLAB Function2'
 * '<S30>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Equation of Motion/Variant Subsystem/Quat_Simulation/MATLAB Function3'
 * '<S31>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions'
 * '<S32>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions1'
 * '<S33>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Euler to DCM'
 * '<S34>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/MATLAB Function'
 * '<S35>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Quaternion Inverse'
 * '<S36>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Quaternion Multiplication'
 * '<S37>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Subsystem'
 * '<S38>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions/Negative Trace'
 * '<S39>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions/Positive Trace'
 * '<S40>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions/Validate DCM'
 * '<S41>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions/trace(DCM)'
 * '<S42>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions/Negative Trace/Maximum Value at DCM(1,1)'
 * '<S43>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions/Negative Trace/Maximum Value at DCM(2,2)'
 * '<S44>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions/Negative Trace/Maximum Value at DCM(3,3)'
 * '<S45>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions/Negative Trace/diag(DCM)'
 * '<S46>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions/Negative Trace/Maximum Value at DCM(1,1)/cos(phi)sin(theta)cos(psi) + sin(phi)sin(psi) -sin(theta)'
 * '<S47>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions/Negative Trace/Maximum Value at DCM(1,1)/cos(theta)sin(phi) - (cos(phi)sin(theta)sin(psi) - sin(phi)cos(psi))'
 * '<S48>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions/Negative Trace/Maximum Value at DCM(1,1)/cos(theta)sin(psi) + (sin(phi)sin(theta)cos(psi) - cos(phi)sin(psi))'
 * '<S49>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions/Negative Trace/Maximum Value at DCM(1,1)/if s~=0; s=0.5//s'
 * '<S50>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions/Negative Trace/Maximum Value at DCM(1,1)/u(1) -(u(5)+u(9)) +1'
 * '<S51>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions/Negative Trace/Maximum Value at DCM(2,2)/cos(phi)sin(theta)cos(psi) + sin(phi)sin(psi) +sin(theta)'
 * '<S52>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions/Negative Trace/Maximum Value at DCM(2,2)/cos(theta)sin(phi) + (cos(phi)sin(theta)sin(psi) - sin(phi)cos(psi))'
 * '<S53>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions/Negative Trace/Maximum Value at DCM(2,2)/cos(theta)sin(psi) + (sin(phi)sin(theta)cos(psi) - cos(phi)sin(psi))'
 * '<S54>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions/Negative Trace/Maximum Value at DCM(2,2)/if s~=0; s=0.5//s'
 * '<S55>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions/Negative Trace/Maximum Value at DCM(2,2)/u(5) -(u(1)+u(9)) +1'
 * '<S56>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions/Negative Trace/Maximum Value at DCM(3,3)/cos(phi)sin(theta)cos(psi) + sin(phi)sin(psi) -sin(theta)'
 * '<S57>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions/Negative Trace/Maximum Value at DCM(3,3)/cos(theta)sin(phi) + (cos(phi)sin(theta)sin(psi) - sin(phi)cos(psi))'
 * '<S58>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions/Negative Trace/Maximum Value at DCM(3,3)/cos(theta)sin(psi) - (sin(phi)sin(theta)cos(psi) - cos(phi)sin(psi))'
 * '<S59>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions/Negative Trace/Maximum Value at DCM(3,3)/if s~=0; s=0.5//s'
 * '<S60>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions/Negative Trace/Maximum Value at DCM(3,3)/u(9) -(u(1)+u(5)) +1'
 * '<S61>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions/Positive Trace/cos(phi)sin(theta)cos(psi) + sin(phi)sin(psi) +sin(theta)'
 * '<S62>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions/Positive Trace/cos(theta)sin(phi) - (cos(phi)sin(theta)sin(psi) - sin(phi)cos(psi))'
 * '<S63>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions/Positive Trace/cos(theta)sin(psi) - (sin(phi)sin(theta)cos(psi) - cos(phi)sin(psi))'
 * '<S64>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions/Validate DCM/If Warning//Error'
 * '<S65>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions/Validate DCM/If Warning//Error/Else If Not Orthogonal'
 * '<S66>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions/Validate DCM/If Warning//Error/Else No Action'
 * '<S67>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions/Validate DCM/If Warning//Error/If Not Proper'
 * '<S68>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions/Validate DCM/If Warning//Error/isNotOrthogonal'
 * '<S69>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions/Validate DCM/If Warning//Error/isNotProper'
 * '<S70>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions/Validate DCM/If Warning//Error/Else If Not Orthogonal/Error'
 * '<S71>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions/Validate DCM/If Warning//Error/Else If Not Orthogonal/None'
 * '<S72>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions/Validate DCM/If Warning//Error/Else If Not Orthogonal/Warning'
 * '<S73>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions/Validate DCM/If Warning//Error/If Not Proper/Error'
 * '<S74>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions/Validate DCM/If Warning//Error/If Not Proper/None'
 * '<S75>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions/Validate DCM/If Warning//Error/If Not Proper/Warning'
 * '<S76>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions/Validate DCM/If Warning//Error/isNotOrthogonal/transpose*dcm ~= eye(3)'
 * '<S77>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions/Validate DCM/If Warning//Error/isNotProper/Determinant of 3x3 Matrix'
 * '<S78>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions/Validate DCM/If Warning//Error/isNotProper/determinant does not equal 1'
 * '<S79>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions1/Negative Trace'
 * '<S80>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions1/Positive Trace'
 * '<S81>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions1/Validate DCM'
 * '<S82>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions1/trace(DCM)'
 * '<S83>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions1/Negative Trace/Maximum Value at DCM(1,1)'
 * '<S84>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions1/Negative Trace/Maximum Value at DCM(2,2)'
 * '<S85>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions1/Negative Trace/Maximum Value at DCM(3,3)'
 * '<S86>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions1/Negative Trace/diag(DCM)'
 * '<S87>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions1/Negative Trace/Maximum Value at DCM(1,1)/cos(phi)sin(theta)cos(psi) + sin(phi)sin(psi) -sin(theta)'
 * '<S88>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions1/Negative Trace/Maximum Value at DCM(1,1)/cos(theta)sin(phi) - (cos(phi)sin(theta)sin(psi) - sin(phi)cos(psi))'
 * '<S89>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions1/Negative Trace/Maximum Value at DCM(1,1)/cos(theta)sin(psi) + (sin(phi)sin(theta)cos(psi) - cos(phi)sin(psi))'
 * '<S90>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions1/Negative Trace/Maximum Value at DCM(1,1)/if s~=0; s=0.5//s'
 * '<S91>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions1/Negative Trace/Maximum Value at DCM(1,1)/u(1) -(u(5)+u(9)) +1'
 * '<S92>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions1/Negative Trace/Maximum Value at DCM(2,2)/cos(phi)sin(theta)cos(psi) + sin(phi)sin(psi) +sin(theta)'
 * '<S93>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions1/Negative Trace/Maximum Value at DCM(2,2)/cos(theta)sin(phi) + (cos(phi)sin(theta)sin(psi) - sin(phi)cos(psi))'
 * '<S94>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions1/Negative Trace/Maximum Value at DCM(2,2)/cos(theta)sin(psi) + (sin(phi)sin(theta)cos(psi) - cos(phi)sin(psi))'
 * '<S95>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions1/Negative Trace/Maximum Value at DCM(2,2)/if s~=0; s=0.5//s'
 * '<S96>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions1/Negative Trace/Maximum Value at DCM(2,2)/u(5) -(u(1)+u(9)) +1'
 * '<S97>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions1/Negative Trace/Maximum Value at DCM(3,3)/cos(phi)sin(theta)cos(psi) + sin(phi)sin(psi) -sin(theta)'
 * '<S98>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions1/Negative Trace/Maximum Value at DCM(3,3)/cos(theta)sin(phi) + (cos(phi)sin(theta)sin(psi) - sin(phi)cos(psi))'
 * '<S99>'  : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions1/Negative Trace/Maximum Value at DCM(3,3)/cos(theta)sin(psi) - (sin(phi)sin(theta)cos(psi) - cos(phi)sin(psi))'
 * '<S100>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions1/Negative Trace/Maximum Value at DCM(3,3)/if s~=0; s=0.5//s'
 * '<S101>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions1/Negative Trace/Maximum Value at DCM(3,3)/u(9) -(u(1)+u(5)) +1'
 * '<S102>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions1/Positive Trace/cos(phi)sin(theta)cos(psi) + sin(phi)sin(psi) +sin(theta)'
 * '<S103>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions1/Positive Trace/cos(theta)sin(phi) - (cos(phi)sin(theta)sin(psi) - sin(phi)cos(psi))'
 * '<S104>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions1/Positive Trace/cos(theta)sin(psi) - (sin(phi)sin(theta)cos(psi) - cos(phi)sin(psi))'
 * '<S105>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions1/Validate DCM/If Warning//Error'
 * '<S106>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions1/Validate DCM/If Warning//Error/Else If Not Orthogonal'
 * '<S107>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions1/Validate DCM/If Warning//Error/Else No Action'
 * '<S108>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions1/Validate DCM/If Warning//Error/If Not Proper'
 * '<S109>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions1/Validate DCM/If Warning//Error/isNotOrthogonal'
 * '<S110>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions1/Validate DCM/If Warning//Error/isNotProper'
 * '<S111>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions1/Validate DCM/If Warning//Error/Else If Not Orthogonal/Error'
 * '<S112>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions1/Validate DCM/If Warning//Error/Else If Not Orthogonal/None'
 * '<S113>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions1/Validate DCM/If Warning//Error/Else If Not Orthogonal/Warning'
 * '<S114>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions1/Validate DCM/If Warning//Error/If Not Proper/Error'
 * '<S115>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions1/Validate DCM/If Warning//Error/If Not Proper/None'
 * '<S116>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions1/Validate DCM/If Warning//Error/If Not Proper/Warning'
 * '<S117>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions1/Validate DCM/If Warning//Error/isNotOrthogonal/transpose*dcm ~= eye(3)'
 * '<S118>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions1/Validate DCM/If Warning//Error/isNotProper/Determinant of 3x3 Matrix'
 * '<S119>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Direction Cosine Matrix  to Quaternions1/Validate DCM/If Warning//Error/isNotProper/determinant does not equal 1'
 * '<S120>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Euler to DCM/A11'
 * '<S121>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Euler to DCM/A12'
 * '<S122>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Euler to DCM/A13'
 * '<S123>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Euler to DCM/A21'
 * '<S124>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Euler to DCM/A22'
 * '<S125>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Euler to DCM/A23'
 * '<S126>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Euler to DCM/A31'
 * '<S127>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Euler to DCM/A32'
 * '<S128>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Euler to DCM/A33'
 * '<S129>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Euler to DCM/Create Transformation Matrix'
 * '<S130>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Quaternion Inverse/Quaternion Conjugate'
 * '<S131>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Quaternion Inverse/Quaternion Norm'
 * '<S132>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Quaternion Multiplication/q0'
 * '<S133>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Quaternion Multiplication/q1'
 * '<S134>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Quaternion Multiplication/q2'
 * '<S135>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Ground Support/Quaternion Multiplication/q3'
 * '<S136>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Subsystem2/Motor Model'
 * '<S137>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Subsystem2/Motor Model1'
 * '<S138>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Subsystem2/Motor Model2'
 * '<S139>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Subsystem2/Motor Model3'
 * '<S140>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Subsystem2/Motor Model/Cold Start & Closed-loop Sync1'
 * '<S141>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Subsystem2/Motor Model/MotorDynamics1'
 * '<S142>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Subsystem2/Motor Model/SteadyMap1'
 * '<S143>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Subsystem2/Motor Model/MotorDynamics1/DriverResponse'
 * '<S144>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Subsystem2/Motor Model/MotorDynamics1/RotorResponse'
 * '<S145>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Subsystem2/Motor Model/SteadyMap1/VoltageCorrection'
 * '<S146>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Subsystem2/Motor Model1/Cold Start & Closed-loop Sync1'
 * '<S147>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Subsystem2/Motor Model1/MotorDynamics1'
 * '<S148>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Subsystem2/Motor Model1/SteadyMap1'
 * '<S149>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Subsystem2/Motor Model1/MotorDynamics1/DriverResponse'
 * '<S150>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Subsystem2/Motor Model1/MotorDynamics1/RotorResponse'
 * '<S151>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Subsystem2/Motor Model1/SteadyMap1/VoltageCorrection'
 * '<S152>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Subsystem2/Motor Model2/Cold Start & Closed-loop Sync1'
 * '<S153>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Subsystem2/Motor Model2/MotorDynamics1'
 * '<S154>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Subsystem2/Motor Model2/SteadyMap1'
 * '<S155>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Subsystem2/Motor Model2/MotorDynamics1/DriverResponse'
 * '<S156>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Subsystem2/Motor Model2/MotorDynamics1/RotorResponse'
 * '<S157>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Subsystem2/Motor Model2/SteadyMap1/VoltageCorrection'
 * '<S158>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Subsystem2/Motor Model3/Cold Start & Closed-loop Sync1'
 * '<S159>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Subsystem2/Motor Model3/MotorDynamics1'
 * '<S160>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Subsystem2/Motor Model3/SteadyMap1'
 * '<S161>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Subsystem2/Motor Model3/MotorDynamics1/DriverResponse'
 * '<S162>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Subsystem2/Motor Model3/MotorDynamics1/RotorResponse'
 * '<S163>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Subsystem2/Motor Model3/SteadyMap1/VoltageCorrection'
 * '<S164>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Aircraft body'
 * '<S165>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop'
 * '<S166>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Aircraft body/CD cal'
 * '<S167>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Aircraft body/CL cal'
 * '<S168>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Aircraft body/CY cal'
 * '<S169>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Aircraft body/Cl cal'
 * '<S170>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Aircraft body/Cm cal'
 * '<S171>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Aircraft body/Cn cal'
 * '<S172>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Aircraft body/Subsystem'
 * '<S173>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Aircraft body/Subsystem11'
 * '<S174>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Aircraft body/Subsystem12'
 * '<S175>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Aircraft body/Subsystem13'
 * '<S176>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Aircraft body/Subsystem2'
 * '<S177>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Aircraft body/Subsystem6'
 * '<S178>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Aircraft body/Subsystem8'
 * '<S179>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Aircraft body/Subsystem9'
 * '<S180>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Aircraft body/Vehicle element'
 * '<S181>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Aircraft body/Subsystem/ '
 * '<S182>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Aircraft body/Subsystem11/ '
 * '<S183>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Aircraft body/Subsystem12/Cross Product'
 * '<S184>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Aircraft body/Subsystem12/Degrees to Radians'
 * '<S185>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Aircraft body/Subsystem12/Radians to Degrees1'
 * '<S186>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Aircraft body/Subsystem12/Radians to Degrees2'
 * '<S187>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Aircraft body/Subsystem12/Rotation Angles to Direction Cosine Matrix'
 * '<S188>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Aircraft body/Subsystem12/Subsystem6'
 * '<S189>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Aircraft body/Subsystem12/Subsystem7'
 * '<S190>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Aircraft body/Subsystem12/Subsystem8'
 * '<S191>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Aircraft body/Subsystem12/Rotation Angles to Direction Cosine Matrix/Create 3x3 Matrix'
 * '<S192>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Aircraft body/Subsystem13/ '
 * '<S193>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Aircraft body/Subsystem2/Degrees to Radians'
 * '<S194>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Aircraft body/Subsystem2/Direction Cosine Matrix Body to Wind'
 * '<S195>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Aircraft body/Subsystem2/Direction Cosine Matrix Body to Wind/A11'
 * '<S196>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Aircraft body/Subsystem2/Direction Cosine Matrix Body to Wind/A12'
 * '<S197>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Aircraft body/Subsystem2/Direction Cosine Matrix Body to Wind/A13'
 * '<S198>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Aircraft body/Subsystem2/Direction Cosine Matrix Body to Wind/A21'
 * '<S199>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Aircraft body/Subsystem2/Direction Cosine Matrix Body to Wind/A22'
 * '<S200>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Aircraft body/Subsystem2/Direction Cosine Matrix Body to Wind/A23'
 * '<S201>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Aircraft body/Subsystem2/Direction Cosine Matrix Body to Wind/A31'
 * '<S202>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Aircraft body/Subsystem2/Direction Cosine Matrix Body to Wind/A32'
 * '<S203>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Aircraft body/Subsystem2/Direction Cosine Matrix Body to Wind/A33'
 * '<S204>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Aircraft body/Subsystem2/Direction Cosine Matrix Body to Wind/Create Transformation Matrix'
 * '<S205>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Aircraft body/Subsystem6/ '
 * '<S206>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Aircraft body/Subsystem8/ '
 * '<S207>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Aircraft body/Subsystem9/ '
 * '<S208>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Aircraft body/Vehicle element/Cross Product'
 * '<S209>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Aircraft body/Vehicle element/Degrees to Radians'
 * '<S210>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Aircraft body/Vehicle element/Degrees to Radians1'
 * '<S211>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Aircraft body/Vehicle element/Degrees to Radians2'
 * '<S212>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Aircraft body/Vehicle element/Direction Cosine Matrix Body to Wind1'
 * '<S213>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Aircraft body/Vehicle element/Rotation Angles to Direction Cosine Matrix'
 * '<S214>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Aircraft body/Vehicle element/Direction Cosine Matrix Body to Wind1/A11'
 * '<S215>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Aircraft body/Vehicle element/Direction Cosine Matrix Body to Wind1/A12'
 * '<S216>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Aircraft body/Vehicle element/Direction Cosine Matrix Body to Wind1/A13'
 * '<S217>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Aircraft body/Vehicle element/Direction Cosine Matrix Body to Wind1/A21'
 * '<S218>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Aircraft body/Vehicle element/Direction Cosine Matrix Body to Wind1/A22'
 * '<S219>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Aircraft body/Vehicle element/Direction Cosine Matrix Body to Wind1/A23'
 * '<S220>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Aircraft body/Vehicle element/Direction Cosine Matrix Body to Wind1/A31'
 * '<S221>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Aircraft body/Vehicle element/Direction Cosine Matrix Body to Wind1/A32'
 * '<S222>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Aircraft body/Vehicle element/Direction Cosine Matrix Body to Wind1/A33'
 * '<S223>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Aircraft body/Vehicle element/Direction Cosine Matrix Body to Wind1/Create Transformation Matrix'
 * '<S224>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Aircraft body/Vehicle element/Rotation Angles to Direction Cosine Matrix/Create 3x3 Matrix'
 * '<S225>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop1'
 * '<S226>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop2'
 * '<S227>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop3'
 * '<S228>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop4'
 * '<S229>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop1/Compare To Constant'
 * '<S230>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop1/Degrees to Radians'
 * '<S231>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop1/Motor'
 * '<S232>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop1/Subsystem'
 * '<S233>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop1/Subsystem1'
 * '<S234>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop1/Subsystem12'
 * '<S235>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop1/Subsystem17'
 * '<S236>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop1/Subsystem18'
 * '<S237>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop1/Subsystem2'
 * '<S238>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop1/Subsystem3'
 * '<S239>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop1/Motor/Cross Product'
 * '<S240>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop1/Motor/Degrees to Radians2'
 * '<S241>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop1/Motor/Rotation Angles to Direction Cosine Matrix'
 * '<S242>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop1/Motor/Rotation Angles to Direction Cosine Matrix/Create 3x3 Matrix'
 * '<S243>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop1/Subsystem12/Cross Product'
 * '<S244>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop1/Subsystem12/Degrees to Radians'
 * '<S245>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop1/Subsystem12/Radians to Degrees1'
 * '<S246>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop1/Subsystem12/Radians to Degrees2'
 * '<S247>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop1/Subsystem12/Rotation Angles to Direction Cosine Matrix'
 * '<S248>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop1/Subsystem12/Subsystem6'
 * '<S249>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop1/Subsystem12/Subsystem7'
 * '<S250>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop1/Subsystem12/Subsystem8'
 * '<S251>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop1/Subsystem12/Rotation Angles to Direction Cosine Matrix/Create 3x3 Matrix'
 * '<S252>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop2/Compare To Constant'
 * '<S253>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop2/Degrees to Radians'
 * '<S254>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop2/Motor'
 * '<S255>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop2/Subsystem'
 * '<S256>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop2/Subsystem1'
 * '<S257>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop2/Subsystem12'
 * '<S258>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop2/Subsystem17'
 * '<S259>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop2/Subsystem18'
 * '<S260>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop2/Subsystem2'
 * '<S261>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop2/Subsystem3'
 * '<S262>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop2/Motor/Cross Product'
 * '<S263>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop2/Motor/Degrees to Radians2'
 * '<S264>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop2/Motor/Rotation Angles to Direction Cosine Matrix'
 * '<S265>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop2/Motor/Rotation Angles to Direction Cosine Matrix/Create 3x3 Matrix'
 * '<S266>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop2/Subsystem12/Cross Product'
 * '<S267>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop2/Subsystem12/Degrees to Radians'
 * '<S268>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop2/Subsystem12/Radians to Degrees1'
 * '<S269>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop2/Subsystem12/Radians to Degrees2'
 * '<S270>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop2/Subsystem12/Rotation Angles to Direction Cosine Matrix'
 * '<S271>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop2/Subsystem12/Subsystem6'
 * '<S272>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop2/Subsystem12/Subsystem7'
 * '<S273>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop2/Subsystem12/Subsystem8'
 * '<S274>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop2/Subsystem12/Rotation Angles to Direction Cosine Matrix/Create 3x3 Matrix'
 * '<S275>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop3/Compare To Constant'
 * '<S276>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop3/Degrees to Radians'
 * '<S277>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop3/Motor'
 * '<S278>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop3/Subsystem'
 * '<S279>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop3/Subsystem1'
 * '<S280>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop3/Subsystem12'
 * '<S281>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop3/Subsystem17'
 * '<S282>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop3/Subsystem18'
 * '<S283>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop3/Subsystem2'
 * '<S284>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop3/Subsystem3'
 * '<S285>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop3/Motor/Cross Product'
 * '<S286>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop3/Motor/Degrees to Radians2'
 * '<S287>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop3/Motor/Rotation Angles to Direction Cosine Matrix'
 * '<S288>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop3/Motor/Rotation Angles to Direction Cosine Matrix/Create 3x3 Matrix'
 * '<S289>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop3/Subsystem12/Cross Product'
 * '<S290>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop3/Subsystem12/Degrees to Radians'
 * '<S291>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop3/Subsystem12/Radians to Degrees1'
 * '<S292>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop3/Subsystem12/Radians to Degrees2'
 * '<S293>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop3/Subsystem12/Rotation Angles to Direction Cosine Matrix'
 * '<S294>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop3/Subsystem12/Subsystem6'
 * '<S295>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop3/Subsystem12/Subsystem7'
 * '<S296>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop3/Subsystem12/Subsystem8'
 * '<S297>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop3/Subsystem12/Rotation Angles to Direction Cosine Matrix/Create 3x3 Matrix'
 * '<S298>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop4/Compare To Constant'
 * '<S299>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop4/Degrees to Radians'
 * '<S300>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop4/Motor'
 * '<S301>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop4/Subsystem'
 * '<S302>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop4/Subsystem1'
 * '<S303>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop4/Subsystem12'
 * '<S304>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop4/Subsystem17'
 * '<S305>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop4/Subsystem18'
 * '<S306>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop4/Subsystem2'
 * '<S307>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop4/Subsystem3'
 * '<S308>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop4/Motor/Cross Product'
 * '<S309>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop4/Motor/Degrees to Radians2'
 * '<S310>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop4/Motor/Rotation Angles to Direction Cosine Matrix'
 * '<S311>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop4/Motor/Rotation Angles to Direction Cosine Matrix/Create 3x3 Matrix'
 * '<S312>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop4/Subsystem12/Cross Product'
 * '<S313>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop4/Subsystem12/Degrees to Radians'
 * '<S314>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop4/Subsystem12/Radians to Degrees1'
 * '<S315>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop4/Subsystem12/Radians to Degrees2'
 * '<S316>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop4/Subsystem12/Rotation Angles to Direction Cosine Matrix'
 * '<S317>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop4/Subsystem12/Subsystem6'
 * '<S318>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop4/Subsystem12/Subsystem7'
 * '<S319>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop4/Subsystem12/Subsystem8'
 * '<S320>' : 'CJ_Gazebo_Plant/CJ_PlantCore/Vehicle Model/Prop/Prop4/Subsystem12/Rotation Angles to Direction Cosine Matrix/Create 3x3 Matrix'
 */
#endif                                 /* CJ_Gazebo_Plant_h_ */

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
