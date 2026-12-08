/*
 * File: G2_CJ_Plant_Export_types.h
 *
 * Code generated for Simulink model 'G2_CJ_Plant_Export'.
 *
 * Model version                  : 1.3
 * Simulink Coder version         : 25.2 (R2025b) 28-Jul-2025
 * C/C++ source code generated on : Mon Dec  7 16:46:29 2026
 *
 * Target selection: ert.tlc
 * Embedded hardware selection: Intel->x86-64 (Linux 64)
 * Code generation objectives: Unspecified
 * Validation result: Not run
 */

#ifndef G2_CJ_Plant_Export_types_h_
#define G2_CJ_Plant_Export_types_h_
#include "rtwtypes.h"
#ifndef DEFINED_TYPEDEF_FOR_slBus1_
#define DEFINED_TYPEDEF_FOR_slBus1_

typedef struct {
  real_T u_b_dot;
  real_T v_b_dot;
  real_T w_b_dot;
  real_T p_b_dot;
  real_T q_b_dot;
  real_T r_b_dot;
  real_T phi_dot;
  real_T theta_dot;
  real_T psi_dot;
  real_T x_n_dot;
  real_T y_n_dot;
  real_T z_n_dot;
  real_T u_b_mps;
  real_T v_b_mps;
  real_T w_b_mps;
  real_T p_b_rps;
  real_T q_b_rps;
  real_T r_b_rps;
  real_T phi_rad;
  real_T theta_rad;
  real_T psi_rad;
  real_T phi_deg;
  real_T theta_deg;
  real_T psi_deg;
  real_T x_n_m;
  real_T y_n_m;
  real_T z_n_m;
  real_T h_m;
  real_T V_TAS_mps;
  real_T Mach;
  real_T alpha_rad;
  real_T beta_rad;
  real_T alpha_deg;
  real_T beta_deg;
  real_T gamma_n_deg;
  real_T chi_n_deg;
  real_T WindB_vec[3];
  real_T Accb_mps2[3];
  real_T PosGPS_vec[3];
  real_T gravity_vec[3];
  real_T DCM_n2b[9];
  real_T q[4];
} slBus1;

#endif

#ifndef DEFINED_TYPEDEF_FOR_slBus2_
#define DEFINED_TYPEDEF_FOR_slBus2_

typedef struct {
  real_T Temperature_K;
  real_T SoundSpeed_mps;
  real_T AirPressure_Pa;
  real_T AirDensity_kgpm3;
} slBus2;

#endif

#ifndef DEFINED_TYPEDEF_FOR_slBus3_
#define DEFINED_TYPEDEF_FOR_slBus3_

typedef struct {
  real_T F_b_N[3];
  real_T M_b_Nm[3];
} slBus3;

#endif

#ifndef DEFINED_TYPEDEF_FOR_slBus4_
#define DEFINED_TYPEDEF_FOR_slBus4_

typedef struct {
  real_T RPM1;
  real_T RPM2;
  real_T RPM3;
  real_T RPM4;
} slBus4;

#endif

/* Forward declaration for rtModel */
typedef struct tag_RTM_G2_CJ_Plant_Export_T RT_MODEL_G2_CJ_Plant_Export_T;

#endif                                 /* G2_CJ_Plant_Export_types_h_ */

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
