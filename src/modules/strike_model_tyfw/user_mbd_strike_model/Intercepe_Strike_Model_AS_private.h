/*
 * File: Intercepe_Strike_Model_AS_private.h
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

#ifndef Intercepe_Strike_Model_AS_private_h_
#define Intercepe_Strike_Model_AS_private_h_
#include "rtwtypes.h"
#include "Intercepe_Strike_Model_AS.h"
#include "Intercepe_Strike_Model_AS_types.h"

extern void Intercepe_Strike_MATLABFunction(real32_T rtu_angles_rad, real32_T
  rtu_angles_rad_k, real32_T rtu_angles_rad_j, real32_T rty_DCM[9]);
extern void Intercepe__MATLABFunction1_Init(DW_MATLABFunction1_Intercepe__T
  *localDW);
extern void Intercepe_Strik_MATLABFunction1(real32_T rtu_u, real32_T rtu_fc,
  real32_T rtu_Ts, real32_T *rty_y, DW_MATLABFunction1_Intercepe__T *localDW);

#endif                                /* Intercepe_Strike_Model_AS_private_h_ */

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
