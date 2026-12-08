/*
 * File: CJ_Gazebo_Plant_types.h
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

#ifndef CJ_Gazebo_Plant_types_h_
#define CJ_Gazebo_Plant_types_h_
#include "rtwtypes.h"
#ifndef DEFINED_TYPEDEF_FOR_CJ_ExternalEnvironmentBus_
#define DEFINED_TYPEDEF_FOR_CJ_ExternalEnvironmentBus_

typedef struct {
  real_T gravity_ned_mps2[3];
  real_T wind_ned_mps[3];
  real_T temperature_K;
  real_T pressure_Pa;
  real_T density_kgpm3;
  real_T speed_of_sound_mps;
  real_T terrain15_m[15];
} CJ_ExternalEnvironmentBus;

#endif

#ifndef DEFINED_TYPEDEF_FOR_CJ_NavigationInitializationBus_
#define DEFINED_TYPEDEF_FOR_CJ_NavigationInitializationBus_

typedef struct {
  real_T position_ned_m[3];
  real_T velocity_body_mps[3];
  real_T attitude_q_nb[4];
  real_T body_rates_rps[3];
  real_T origin_lla[3];
} CJ_NavigationInitializationBus;

#endif

#ifndef DEFINED_TYPEDEF_FOR_CJ_AtmosphereBus_
#define DEFINED_TYPEDEF_FOR_CJ_AtmosphereBus_

typedef struct {
  real_T Temperature_K;
  real_T SoundSpeed_mps;
  real_T AirPressure_Pa;
  real_T AirDensity_kgpm3;
} CJ_AtmosphereBus;

#endif

#ifndef DEFINED_TYPEDEF_FOR_CJ_StateBus_
#define DEFINED_TYPEDEF_FOR_CJ_StateBus_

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
} CJ_StateBus;

#endif

#ifndef DEFINED_TYPEDEF_FOR_CJ_ForceMomentBus_
#define DEFINED_TYPEDEF_FOR_CJ_ForceMomentBus_

typedef struct {
  real_T F_b_N[3];
  real_T M_b_Nm[3];
} CJ_ForceMomentBus;

#endif

#ifndef DEFINED_TYPEDEF_FOR_CJ_RpmBus_
#define DEFINED_TYPEDEF_FOR_CJ_RpmBus_

typedef struct {
  real_T RPM1;
  real_T RPM2;
  real_T RPM3;
  real_T RPM4;
} CJ_RpmBus;

#endif

/* Forward declaration for rtModel */
typedef struct tag_RTM_CJ_Gazebo_Plant_T RT_MODEL_CJ_Gazebo_Plant_T;

#endif                                 /* CJ_Gazebo_Plant_types_h_ */

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
