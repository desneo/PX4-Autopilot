//
// Academic License - for use in teaching, academic research, and meeting
// course requirements at degree granting institutions only.  Not for
// government, commercial, or other organizational use.
//
// File: CJ_RFlySim.h
//
// Code generated for Simulink model 'CJ_RFlySim'.
//
// Model version                  : 17.15
// Simulink Coder version         : 25.2 (R2025b) 28-Jul-2025
// C/C++ source code generated on : Mon Nov  9 15:13:41 2026
//
// Target selection: ert.tlc
// Embedded hardware selection: Intel->x86-64 (Windows64)
// Code generation objectives: Unspecified
// Validation result: Not run
//
#ifndef CJ_RFlySim_h_
#define CJ_RFlySim_h_
#include "rtwtypes.h"
#include "rtw_continuous.h"
#include "rtw_solver.h"
#include <cmath>
#include <cfloat>
#include <cstring>
#include <stddef.h>

// Forward declaration for rtModel
typedef struct tag_RTM_CJ_RFlySim_T RT_MODEL_CJ_RFlySim_T;

#ifndef DEFINED_TYPEDEF_FOR_struct_wv4np2SjNBjeWCTZVDUpKE_
#define DEFINED_TYPEDEF_FOR_struct_wv4np2SjNBjeWCTZVDUpKE_

struct struct_wv4np2SjNBjeWCTZVDUpKE
{
  real_T bw_m;
  real_T MACw_m;
};

#endif

#ifndef DEFINED_TYPEDEF_FOR_struct_NQeabWLoEXoZ9Oj588L3BD_
#define DEFINED_TYPEDEF_FOR_struct_NQeabWLoEXoZ9Oj588L3BD_

struct struct_NQeabWLoEXoZ9Oj588L3BD
{
  real_T D;
};

#endif

#ifndef DEFINED_TYPEDEF_FOR_struct_VwqDNiN01NZiV4OEA1dBKB_
#define DEFINED_TYPEDEF_FOR_struct_VwqDNiN01NZiV4OEA1dBKB_

struct struct_VwqDNiN01NZiV4OEA1dBKB
{
  real_T Xac;
  real_T Yac;
  real_T Zac;
  real_T installangle[3];
  real_T cg2ac[3];
};

#endif

#ifndef DEFINED_TYPEDEF_FOR_struct_30o6ZcaWxKvTQWjlSFEHCF_
#define DEFINED_TYPEDEF_FOR_struct_30o6ZcaWxKvTQWjlSFEHCF_

struct struct_30o6ZcaWxKvTQWjlSFEHCF
{
  real_T Mass_kg;
  real_T Jxx_kgm2;
  real_T Jxy_kgm2;
  real_T Jxz_kgm2;
  real_T Jyy_kgm2;
  real_T Jyz_kgm2;
  real_T Jzz_kgm2;
  real_T J_kgm2[9];
  real_T ReferenceArea_m2;
  struct_wv4np2SjNBjeWCTZVDUpKE Wing;
  real_T Xcg;
  real_T Ycg;
  real_T Zcg;
  struct_NQeabWLoEXoZ9Oj588L3BD Prop;
  struct_VwqDNiN01NZiV4OEA1dBKB Prop1;
  struct_VwqDNiN01NZiV4OEA1dBKB Prop2;
  struct_VwqDNiN01NZiV4OEA1dBKB Prop3;
  struct_VwqDNiN01NZiV4OEA1dBKB Prop4;
};

#endif

#ifndef DEFINED_TYPEDEF_FOR_struct_DoTwW2PgcFaMDFFvZGFW4B_
#define DEFINED_TYPEDEF_FOR_struct_DoTwW2PgcFaMDFFvZGFW4B_

struct struct_DoTwW2PgcFaMDFFvZGFW4B
{
  real_T Ts;
  real_T dead_zone;
  real_T reference_voltage;
  real_T Throttle_BP[15];
  real_T BaseRPM_Table[15];
  real_T VoltageExp_BP[3];
  real_T VoltageExp_Table[3];
  real_T accel_limit_rpm_s;
  real_T decel_limit_rpm_s;
  real_T delay_s;
  real_T time_constant_s;
  real_T coast_time_constant_s;
  real_T speed_grid[10];
  real_T slow_grid[10];
  real_T startup_idle_rpm;
  real_T startup_delay_s;
  real_T startup_width_s;
  real_T initial_rpm;
};

#endif

#ifndef DEFINED_TYPEDEF_FOR_struct_S64i4Em3sURP6ktKubL3tH_
#define DEFINED_TYPEDEF_FOR_struct_S64i4Em3sURP6ktKubL3tH_

struct struct_S64i4Em3sURP6ktKubL3tH
{
  real_T Cm_delta_TBL[143];
  real_T CY_delta_TBL[143];
  real_T Cl_delta_TBL[143];
  real_T Cn_delta_TBL[143];
};

#endif

#ifndef DEFINED_TYPEDEF_FOR_struct_2mfUMBDE3JTXGzC5MlDT5G_
#define DEFINED_TYPEDEF_FOR_struct_2mfUMBDE3JTXGzC5MlDT5G_

struct struct_2mfUMBDE3JTXGzC5MlDT5G
{
  real_T Cmq;
  real_T Clp;
  real_T Cnr;
  real_T Clr;
  real_T Cnp;
  real_T CD_base_TBL[13];
  real_T CD_base_BP[13];
  real_T CL_base_TBL[13];
  real_T CL_base_BP[13];
  real_T Cm_base_TBL[65];
  real_T Cm_base_BP1[13];
  real_T Cm_base_BP2[5];
  real_T CD_delta_TBL[143];
  real_T CD_delta_BP1[13];
  real_T CD_delta_BP2[11];
  real_T CL_delta_TBL[143];
  real_T CL_delta_BP1[13];
  real_T CL_delta_BP2[11];
  struct_S64i4Em3sURP6ktKubL3tH V5;
  struct_S64i4Em3sURP6ktKubL3tH V20;
  struct_S64i4Em3sURP6ktKubL3tH V40;
  struct_S64i4Em3sURP6ktKubL3tH V60;
  struct_S64i4Em3sURP6ktKubL3tH V80;
  real_T Cm_delta_TBL[715];
  real_T Cm_delta_BP1[13];
  real_T Cm_delta_BP2[11];
  real_T Cm_delta_BP3[5];
  real_T CY_base_TBL[65];
  real_T CY_delta_TBL[715];
  real_T CY_delta_BP1[13];
  real_T CY_delta_BP2[11];
  real_T CY_delta_BP3[5];
  real_T Cl_base_TBL[65];
  real_T Cl_delta_TBL[715];
  real_T Cl_delta_BP1[13];
  real_T Cl_delta_BP2[11];
  real_T Cl_delta_BP3[5];
  real_T Cn_base_TBL[65];
  real_T Cn_delta_TBL[715];
  real_T Cn_delta_BP1[13];
  real_T Cn_delta_BP2[11];
  real_T Cn_delta_BP3[5];
};

#endif

#ifndef DEFINED_TYPEDEF_FOR_struct_i6xtP0QkyT3nz2FCsaCggD_
#define DEFINED_TYPEDEF_FOR_struct_i6xtP0QkyT3nz2FCsaCggD_

struct struct_i6xtP0QkyT3nz2FCsaCggD
{
  real_T V_BP[18];
  real_T RPM_BP[27];
  real_T Ct_TBL[486];
  real_T Cm_TBL[486];
  real_T Cp_TBL[486];
};

#endif

// Block states (default storage) for system '<S5>/Negative Trace'
struct DW_NegativeTrace_CJ_RFlySim_T {
  int8_T FindMaximumDiagonalValue_Active;// '<S7>/Find Maximum Diagonal Value'
};

// Block signals for system '<S50>/MATLAB Function'
struct B_MATLABFunction_CJ_RFlySim_T {
  real_T throttle;                     // '<S50>/MATLAB Function'
};

// Block signals for system '<S188>/Cold Start & Closed-loop Sync'
struct B_ColdStartClosedloopSync_CJ__T {
  real_T rpm;                         // '<S188>/Cold Start & Closed-loop Sync'
};

// Block states (default storage) for system '<S188>/Cold Start & Closed-loop Sync' 
struct DW_ColdStartClosedloopSync_CJ_T {
  real_T previous_rpm;                // '<S188>/Cold Start & Closed-loop Sync'
  real_T start_time;                  // '<S188>/Cold Start & Closed-loop Sync'
  boolean_T initialized_not_empty;    // '<S188>/Cold Start & Closed-loop Sync'
  boolean_T previous_active;          // '<S188>/Cold Start & Closed-loop Sync'
  boolean_T has_start;                // '<S188>/Cold Start & Closed-loop Sync'
};

// Block signals for system '<S194>/VoltageCorrection'
struct B_VoltageCorrection_CJ_RFlySi_T {
  real_T factor;                       // '<S194>/VoltageCorrection'
};

// Block signals (default storage)
struct B_CJ_RFlySim_T {
  real_T RotationAnglestoQuaternions[4];
                                      // '<S71>/Rotation Angles to Quaternions'
  real_T Constant[3];                  // '<S48>/Constant'
  real_T MatrixConcatenate[3];         // '<S69>/Matrix Concatenate'
  real_T Constant3[3];                 // '<S48>/Constant3'
  real_T Constant1[3];                 // '<S48>/Constant1'
  real_T MatrixMultiply2[3];           // '<S48>/Matrix Multiply2'
  real_T Merge[4];                     // '<S80>/Merge'
  real_T Merge_h[4];                   // '<S79>/Merge'
  real_T Transpose[9];                 // '<S238>/Transpose'
  real_T VectorConcatenate_o[9];       // '<S249>/Vector Concatenate'
  real_T VectorConcatenate_oc[9];      // '<S281>/Vector Concatenate'
  real_T UnaryMinus;                   // '<S48>/Unary Minus'
  real_T SFunction_o1;                 // '<S216>/S-Function'
  real_T SFunction_o2;                 // '<S216>/S-Function'
  real_T SFunction_o3;                 // '<S216>/S-Function'
  real_T SFunction_o4;                 // '<S216>/S-Function'
  real_T Transpose_a[9];               // '<S289>/Transpose'
  real_T Square;                       // '<S293>/Square'
  real_T Square2;                      // '<S293>/Square2'
  real_T VectorConcatenate_j[9];       // '<S309>/Vector Concatenate'
  real_T Transpose_b[9];               // '<S312>/Transpose'
  real_T Square_k;                     // '<S316>/Square'
  real_T Square2_e;                    // '<S316>/Square2'
  real_T VectorConcatenate_i[9];       // '<S332>/Vector Concatenate'
  real_T Transpose_ax[9];              // '<S335>/Transpose'
  real_T Square_n;                     // '<S339>/Square'
  real_T Square2_l;                    // '<S339>/Square2'
  real_T VectorConcatenate_h[9];       // '<S355>/Vector Concatenate'
  real_T Transpose_k[9];               // '<S358>/Transpose'
  real_T Square_j;                     // '<S362>/Square'
  real_T Square2_k;                    // '<S362>/Square2'
  real_T VectorConcatenate_j5[9];      // '<S378>/Vector Concatenate'
  real_T Add[3];                       // '<S48>/Add'
  real_T Gain[3];                      // '<S404>/Gain'
  real_T Product[9];                   // '<S48>/Product'
  real_T VectorConcatenate_g1[9];      // '<S262>/Vector Concatenate'
  real_T Square_h;                     // '<S234>/Square'
  real_T Square3;                      // '<S234>/Square3'
  real_T Square1;                      // '<S234>/Square1'
  real_T Square2_lm;                   // '<S234>/Square2'
  real_T Square4;                      // '<S234>/Square4'
  real_T Square_f;                     // '<S294>/Square'
  real_T Square2_j;                    // '<S294>/Square2'
  real_T Square_o;                     // '<S317>/Square'
  real_T Square2_jq;                   // '<S317>/Square2'
  real_T Square_d;                     // '<S340>/Square'
  real_T Square2_h;                    // '<S340>/Square2'
  real_T Square_kp;                    // '<S363>/Square'
  real_T Square2_n;                    // '<S363>/Square2'
  real_T Product1_d[3];                // '<S48>/Product1'
  real_T Product4[3];                  // '<S385>/Product4'
  real_T Product4_d[3];                // '<S386>/Product4'
  real_T Switch;                       // '<S434>/Switch'
  real_T Merge_k;                      // '<S436>/Merge'
  real_T Switch_m;                     // '<S433>/Switch'
  real_T olat;                         // '<S446>/olat'
  real_T Gain_j;                       // '<S393>/Gain'
  real_T oalt;                         // '<S446>/oalt'
  real_T Product4_g[3];                // '<S387>/Product4'
  real_T Product4_dh;                  // '<S388>/Product4'
  real_T Product4_a;                   // '<S389>/Product4'
  real_T Product4_f[3];                // '<S381>/Product4'
  real_T eph;                          // '<S379>/Gain6'
  real_T epv;                          // '<S379>/Gain8'
  real_T vehicleType;                  // '<S4>/Data Type Conversion2'
  real_T Merge_o[4];                   // '<S5>/Merge'
  real_T Memory[4];                    // '<S4>/Memory'
  real_T Saturation;                   // '<S195>/Saturation'
  real_T Divide;                       // '<S196>/Divide'
  real_T ApplyVoltage;                 // '<S194>/ApplyVoltage'
  real_T Saturation_d;                 // '<S201>/Saturation'
  real_T Divide_n;                     // '<S202>/Divide'
  real_T ApplyVoltage_e;               // '<S200>/ApplyVoltage'
  real_T Saturation_c;                 // '<S207>/Saturation'
  real_T Divide_l;                     // '<S208>/Divide'
  real_T ApplyVoltage_n;               // '<S206>/ApplyVoltage'
  real_T Saturation_h;                 // '<S213>/Saturation'
  real_T Divide_c;                     // '<S214>/Divide'
  real_T ApplyVoltage_d;               // '<S212>/ApplyVoltage'
  real_T BiasGain1[3];                 // '<S379>/BiasGain1'
  real_T Sum2[3];                      // '<S410>/Sum2'
  real_T Sum2_p[3];                    // '<S421>/Sum2'
  real_T Gain_n[11];                   // '<S444>/Gain'
  real_T Gain1[11];                    // '<S444>/Gain1'
  real_T OutportBufferForcp13[13];
  real_T OutportBufferForsp13[13];
  real_T b2;                           // '<S443>/b2'
  real_T a2;                           // '<S443>/a2'
  real_T c2;                           // '<S486>/Sum1'
  real_T a4;                           // '<S488>/a4'
  real_T c4;                           // '<S488>/Sum9'
  real_T sqrt_n;                       // '<S443>/sqrt'
  real_T Product11;                    // '<S483>/Product11'
  real_T Product4_n;                   // '<S484>/Product4'
  real_T c2_g;                         // '<S489>/Sum1'
  real_T Product12;                    // '<S489>/Product12'
  real_T sqrt_m;                       // '<S490>/sqrt'
  real_T Sum1[4];                      // '<S442>/Sum1'
  real_T Sum1_g;                       // '<S451>/Sum1'
  real_T Sum2_pr;                      // '<S451>/Sum2'
  real_T Sum3;                         // '<S451>/Sum3'
  real_T Sum5;                         // '<S451>/Sum5'
  real_T Assignment[169];              // '<S453>/Assignment'
  real_T Sum2_g[169];                  // '<S453>/Sum2'
  real_T Assignment2[169];             // '<S481>/Assignment2'
  real_T Merge1_n;                     // '<S452>/Merge1'
  real_T Assignment_f[169];            // '<S452>/Assignment'
  real_T Merge_m;                      // '<S452>/Merge'
  real_T Assignment_snorm[169];        // '<S452>/Assignment_snorm'
  real_T Product2;                     // '<S454>/Product2'
  real_T Assignment2_h[13];            // '<S459>/Assignment2'
  real_T Assignment2_m[13];            // '<S458>/Assignment2'
  real_T F1[3];                        // '<S49>/MATLAB Function'
  real_T M1[3];                        // '<S49>/MATLAB Function'
  real_T dq[4];                        // '<S71>/MATLAB Function1'
  real_T q_out[4];                     // '<S4>/fix_quat_sign'
  B_VoltageCorrection_CJ_RFlySi_T sf_VoltageCorrection_j;// '<S212>/VoltageCorrection' 
  B_ColdStartClosedloopSync_CJ__T sf_ColdStartClosedloopSync_m;
                                      // '<S191>/Cold Start & Closed-loop Sync'
  B_VoltageCorrection_CJ_RFlySi_T sf_VoltageCorrection_a;// '<S206>/VoltageCorrection' 
  B_ColdStartClosedloopSync_CJ__T sf_ColdStartClosedloopSync_d;
                                      // '<S190>/Cold Start & Closed-loop Sync'
  B_VoltageCorrection_CJ_RFlySi_T sf_VoltageCorrection_i;// '<S200>/VoltageCorrection' 
  B_ColdStartClosedloopSync_CJ__T sf_ColdStartClosedloopSync_i;
                                      // '<S189>/Cold Start & Closed-loop Sync'
  B_VoltageCorrection_CJ_RFlySi_T sf_VoltageCorrection;// '<S194>/VoltageCorrection' 
  B_ColdStartClosedloopSync_CJ__T sf_ColdStartClosedloopSync;
                                      // '<S188>/Cold Start & Closed-loop Sync'
  B_MATLABFunction_CJ_RFlySim_T sf_MATLABFunction3_n;// '<S50>/MATLAB Function3' 
  B_MATLABFunction_CJ_RFlySim_T sf_MATLABFunction2_a;// '<S50>/MATLAB Function2' 
  B_MATLABFunction_CJ_RFlySim_T sf_MATLABFunction1_k;// '<S50>/MATLAB Function1' 
  B_MATLABFunction_CJ_RFlySim_T sf_MATLABFunction_o;// '<S50>/MATLAB Function'
};

// Block states (default storage) for system '<Root>'
struct DW_CJ_RFlySim_T {
  real_T UnitDelay1_DSTATE[2];         // '<S491>/Unit Delay1'
  real_T UnitDelay_DSTATE_f[169];      // '<S453>/Unit Delay'
  real_T UnitDelay_DSTATE_l[169];      // '<S480>/Unit Delay'
  real_T UnitDelay_DSTATE_p[169];      // '<S452>/Unit Delay'
  real_T UnitDelay1_DSTATE_m[169];     // '<S452>/Unit Delay1'
  real_T UnitDelay1_DSTATE_p[13];      // '<S454>/Unit Delay1'
  real_T WGS84GravitySFunction_h;      // '<S69>/WGS84 Gravity S-Function'
  real_T WGS84GravitySFunction_phi;    // '<S69>/WGS84 Gravity S-Function'
  real_T WGS84GravitySFunction_lambda; // '<S69>/WGS84 Gravity S-Function'
  real_T WGS84GravitySFunction_gamma_h;// '<S69>/WGS84 Gravity S-Function'
  real_T WGS84GravitySFunction_gamma_phi;// '<S69>/WGS84 Gravity S-Function'
  real_T SFunction_temp_table[8];      // '<S216>/S-Function'
  real_T SFunction_pres_table[8];      // '<S216>/S-Function'
  real_T Product_DWORK4[9];            // '<S48>/Product'
  real_T UniformRandomNumber1_NextOutput[3];// '<S380>/Uniform Random Number1'
  real_T UniformRandomNumber2_NextOutput[3];// '<S380>/Uniform Random Number2'
  real_T otime_PreviousInput;          // '<S448>/otime'
  real_T olon_PreviousInput;           // '<S447>/olon'
  real_T olat_PreviousInput;           // '<S446>/olat'
  real_T oalt_PreviousInput;           // '<S446>/oalt'
  real_T UniformRandomNumber3_NextOutput[3];// '<S380>/Uniform Random Number3'
  real_T UniformRandomNumber_NextOutput;// '<S380>/Uniform Random Number'
  real_T UniformRandomNumber4_NextOutput;// '<S380>/Uniform Random Number4'
  real_T UniformRandomNumber2_NextOutp_l[3];// '<S379>/Uniform Random Number2'
  real_T Memory_PreviousInput[4];      // '<S4>/Memory'
  real_T UniformRandomNumber4_NextOutp_n[3];// '<S379>/Uniform Random Number4'
  real_T delayed_target_RWORK[2049];   // '<S193>/delayed_target '
  real_T delayed_throttle_RWORK[2049]; // '<S193>/delayed_throttle'
  real_T delayed_target_RWORK_a[2049]; // '<S199>/delayed_target '
  real_T delayed_throttle_RWORK_c[2049];// '<S199>/delayed_throttle'
  real_T delayed_target_RWORK_i[2049]; // '<S205>/delayed_target '
  real_T delayed_throttle_RWORK_n[2049];// '<S205>/delayed_throttle'
  real_T delayed_target_RWORK_id[2049];// '<S211>/delayed_target '
  real_T delayed_throttle_RWORK_nw[2049];// '<S211>/delayed_throttle'
  void *delayed_target_PWORK[2];       // '<S193>/delayed_target '
  void *delayed_throttle_PWORK[2];     // '<S193>/delayed_throttle'
  void *delayed_target_PWORK_c[2];     // '<S199>/delayed_target '
  void *delayed_throttle_PWORK_d[2];   // '<S199>/delayed_throttle'
  void *delayed_target_PWORK_i[2];     // '<S205>/delayed_target '
  void *delayed_throttle_PWORK_b[2];   // '<S205>/delayed_throttle'
  void *delayed_target_PWORK_m[2];     // '<S211>/delayed_target '
  void *delayed_throttle_PWORK_d2[2];  // '<S211>/delayed_throttle'
  uint32_T RandSeed[3];                // '<S380>/Uniform Random Number1'
  uint32_T RandSeed_d[3];              // '<S380>/Uniform Random Number2'
  uint32_T RandSeed_f[3];              // '<S380>/Uniform Random Number3'
  uint32_T RandSeed_n;                 // '<S380>/Uniform Random Number'
  uint32_T RandSeed_a;                 // '<S380>/Uniform Random Number4'
  uint32_T RandSeed_e[3];              // '<S379>/Uniform Random Number2'
  uint32_T RandSeed_k[3];              // '<S379>/Uniform Random Number4'
  int_T delayed_target_IWORK[4];       // '<S193>/delayed_target '
  int_T delayed_throttle_IWORK[4];     // '<S193>/delayed_throttle'
  int_T delayed_target_IWORK_i[4];     // '<S199>/delayed_target '
  int_T delayed_throttle_IWORK_o[4];   // '<S199>/delayed_throttle'
  int_T delayed_target_IWORK_n[4];     // '<S205>/delayed_target '
  int_T delayed_throttle_IWORK_m[4];   // '<S205>/delayed_throttle'
  int_T delayed_target_IWORK_i2[4];    // '<S211>/delayed_target '
  int_T delayed_throttle_IWORK_n[4];   // '<S211>/delayed_throttle'
  int_T IntegratorSecondOrderLimited_MO[3];
                                   // '<S410>/Integrator, Second-Order Limited'
  int_T IntegratorSecondOrderLimited__f[3];
                                   // '<S421>/Integrator, Second-Order Limited'
  int8_T If_ActiveSubsystem;           // '<S80>/If'
  int8_T If_ActiveSubsystem_a;         // '<S79>/If'
  int8_T If_ActiveSubsystem_j;         // '<S436>/If'
  int8_T If_ActiveSubsystem_f;         // '<S5>/If'
  int8_T If1_ActiveSubsystem;          // '<S9>/If1'
  int8_T If1_ActiveSubsystem_d;        // '<S88>/If1'
  int8_T If1_ActiveSubsystem_j;        // '<S129>/If1'
  int8_T takeoffFlag;                  // '<S49>/MATLAB Function'
  int8_T landFlag;                     // '<S49>/MATLAB Function'
  boolean_T IntegratorSecondOrderLimited_DW;
                                   // '<S410>/Integrator, Second-Order Limited'
  boolean_T Integrator4_DWORK1;        // '<S71>/Integrator4'
  boolean_T Integrator_PosE_DWORK1;    // '<S48>/Integrator_PosE'
  boolean_T Integrator_RateB_DWORK1;   // '<S48>/Integrator_RateB'
  boolean_T Integrator_VelB_DWORK1;    // '<S48>/Integrator_VelB'
  boolean_T IntegratorSecondOrderLimited__j;
                                   // '<S421>/Integrator, Second-Order Limited'
  boolean_T Convertfromgeodetictosphericalc;
                   // '<S431>/Convert from geodetic to  spherical coordinates '
  boolean_T Convertfromgeodetictospherica_a;
                    // '<S431>/Convert from geodetic to  spherical coordinates'
  boolean_T SpecialcaseNorthSouthGeographic;
                        // '<S451>/Special case - North//South Geographic Pole'
  DW_ColdStartClosedloopSync_CJ_T sf_ColdStartClosedloopSync_m;
                                      // '<S191>/Cold Start & Closed-loop Sync'
  DW_ColdStartClosedloopSync_CJ_T sf_ColdStartClosedloopSync_d;
                                      // '<S190>/Cold Start & Closed-loop Sync'
  DW_ColdStartClosedloopSync_CJ_T sf_ColdStartClosedloopSync_i;
                                      // '<S189>/Cold Start & Closed-loop Sync'
  DW_ColdStartClosedloopSync_CJ_T sf_ColdStartClosedloopSync;
                                      // '<S188>/Cold Start & Closed-loop Sync'
  DW_NegativeTrace_CJ_RFlySim_T NegativeTrace_p;// '<S80>/Negative Trace'
  DW_NegativeTrace_CJ_RFlySim_T NegativeTrace_e;// '<S79>/Negative Trace'
  DW_NegativeTrace_CJ_RFlySim_T NegativeTrace;// '<S5>/Negative Trace'
};

// Continuous states (default storage)
struct X_CJ_RFlySim_T {
  real_T IntegratorSecondOrderLimited_CS[6];
                                   // '<S410>/Integrator, Second-Order Limited'
  real_T Integrator4_CSTATE[4];        // '<S71>/Integrator4'
  real_T Integrator_PosE_CSTATE[3];    // '<S48>/Integrator_PosE'
  real_T Integrator_RateB_CSTATE[3];   // '<S48>/Integrator_RateB'
  real_T Integrator_VelB_CSTATE[3];    // '<S48>/Integrator_VelB'
  real_T Integrator_CSTATE;            // '<S196>/Integrator'
  real_T Integrator_CSTATE_b;          // '<S202>/Integrator'
  real_T Integrator_CSTATE_h;          // '<S208>/Integrator'
  real_T Integrator_CSTATE_l;          // '<S214>/Integrator'
  real_T IntegratorSecondOrderLimited__e[6];
                                   // '<S421>/Integrator, Second-Order Limited'
  real_T TransferFcn4_CSTATE;          // '<S382>/Transfer Fcn4'
  real_T TransferFcn1_CSTATE;          // '<S382>/Transfer Fcn1'
  real_T TransferFcn2_CSTATE;          // '<S382>/Transfer Fcn2'
  real_T Integrator_CSTATE_f;          // '<S195>/Integrator'
  real_T Integrator_CSTATE_a;          // '<S201>/Integrator'
  real_T Integrator_CSTATE_d;          // '<S207>/Integrator'
  real_T Integrator_CSTATE_g;          // '<S213>/Integrator'
};

// State derivatives (default storage)
struct XDot_CJ_RFlySim_T {
  real_T IntegratorSecondOrderLimited_CS[6];
                                   // '<S410>/Integrator, Second-Order Limited'
  real_T Integrator4_CSTATE[4];        // '<S71>/Integrator4'
  real_T Integrator_PosE_CSTATE[3];    // '<S48>/Integrator_PosE'
  real_T Integrator_RateB_CSTATE[3];   // '<S48>/Integrator_RateB'
  real_T Integrator_VelB_CSTATE[3];    // '<S48>/Integrator_VelB'
  real_T Integrator_CSTATE;            // '<S196>/Integrator'
  real_T Integrator_CSTATE_b;          // '<S202>/Integrator'
  real_T Integrator_CSTATE_h;          // '<S208>/Integrator'
  real_T Integrator_CSTATE_l;          // '<S214>/Integrator'
  real_T IntegratorSecondOrderLimited__e[6];
                                   // '<S421>/Integrator, Second-Order Limited'
  real_T TransferFcn4_CSTATE;          // '<S382>/Transfer Fcn4'
  real_T TransferFcn1_CSTATE;          // '<S382>/Transfer Fcn1'
  real_T TransferFcn2_CSTATE;          // '<S382>/Transfer Fcn2'
  real_T Integrator_CSTATE_f;          // '<S195>/Integrator'
  real_T Integrator_CSTATE_a;          // '<S201>/Integrator'
  real_T Integrator_CSTATE_d;          // '<S207>/Integrator'
  real_T Integrator_CSTATE_g;          // '<S213>/Integrator'
};

// State disabled
struct XDis_CJ_RFlySim_T {
  boolean_T IntegratorSecondOrderLimited_CS[6];
                                   // '<S410>/Integrator, Second-Order Limited'
  boolean_T Integrator4_CSTATE[4];     // '<S71>/Integrator4'
  boolean_T Integrator_PosE_CSTATE[3]; // '<S48>/Integrator_PosE'
  boolean_T Integrator_RateB_CSTATE[3];// '<S48>/Integrator_RateB'
  boolean_T Integrator_VelB_CSTATE[3]; // '<S48>/Integrator_VelB'
  boolean_T Integrator_CSTATE;         // '<S196>/Integrator'
  boolean_T Integrator_CSTATE_b;       // '<S202>/Integrator'
  boolean_T Integrator_CSTATE_h;       // '<S208>/Integrator'
  boolean_T Integrator_CSTATE_l;       // '<S214>/Integrator'
  boolean_T IntegratorSecondOrderLimited__e[6];
                                   // '<S421>/Integrator, Second-Order Limited'
  boolean_T TransferFcn4_CSTATE;       // '<S382>/Transfer Fcn4'
  boolean_T TransferFcn1_CSTATE;       // '<S382>/Transfer Fcn1'
  boolean_T TransferFcn2_CSTATE;       // '<S382>/Transfer Fcn2'
  boolean_T Integrator_CSTATE_f;       // '<S195>/Integrator'
  boolean_T Integrator_CSTATE_a;       // '<S201>/Integrator'
  boolean_T Integrator_CSTATE_d;       // '<S207>/Integrator'
  boolean_T Integrator_CSTATE_g;       // '<S213>/Integrator'
};

#ifndef ODE4_INTG
#define ODE4_INTG

// ODE4 Integration Data
struct ODE4_IntgData {
  real_T *y;                           // output
  real_T *f[4];                        // derivatives
};

#endif

// External inputs (root inport signals with default storage)
struct ExtU_CJ_RFlySim_T {
  real_T inPWMs[16];                   // '<Root>/inPWMs'
  real_T TerrainIn15d[15];             // '<Root>/TerrainIn15d'
};

// External outputs (root outports fed by signals with default storage)
struct ExtY_CJ_RFlySim_T {
  real_T HILSensor30d[30];             // '<Root>/HILSensor30d'
  real_T HILGPS30d[30];                // '<Root>/HILGPS30d'
  real_T VehileInfo60d[60];            // '<Root>/VehileInfo60d'
};

// Parameters for system: '<S5>/Positive Trace'
struct P_PositiveTrace_CJ_RFlySim_T_ {
  real_T Constant_Value;               // Expression: 1
                                          //  Referenced by: '<S8>/Constant'

  real_T Gain_Gain;                    // Expression: 0.5
                                          //  Referenced by: '<S8>/Gain'

  real_T Gain1_Gain;                   // Expression: 2
                                          //  Referenced by: '<S8>/Gain1'

};

// Parameters for system: '<S5>/Positive Trace'
typedef struct P_PositiveTrace_CJ_RFlySim_T_ P_PositiveTrace_CJ_RFlySim_T;

// Parameters for system: '<S5>/Negative Trace'
struct P_NegativeTrace_CJ_RFlySim_T_ {
  real_T Constant1_Value;              // Expression: 0.5
                                          //  Referenced by: '<S23>/Constant1'

  real_T Constant_Value;               // Expression: 1
                                          //  Referenced by: '<S24>/Constant'

  real_T Constant2_Value[2];           // Expression: [0 1]
                                          //  Referenced by: '<S23>/Constant2'

  real_T Switch_Threshold;             // Expression: 0
                                          //  Referenced by: '<S23>/Switch'

  real_T Gain_Gain;                    // Expression: 0.5
                                          //  Referenced by: '<S12>/Gain'

  real_T Constant1_Value_m;            // Expression: 0.5
                                          //  Referenced by: '<S28>/Constant1'

  real_T Constant_Value_n;             // Expression: 1
                                          //  Referenced by: '<S29>/Constant'

  real_T Constant2_Value_o[2];         // Expression: [0 1]
                                          //  Referenced by: '<S28>/Constant2'

  real_T Switch_Threshold_a;           // Expression: 0
                                          //  Referenced by: '<S28>/Switch'

  real_T Gain_Gain_k;                  // Expression: 0.5
                                          //  Referenced by: '<S13>/Gain'

  real_T Constant1_Value_j;            // Expression: 0.5
                                          //  Referenced by: '<S18>/Constant1'

  real_T Constant_Value_o;             // Expression: 1
                                          //  Referenced by: '<S19>/Constant'

  real_T Constant2_Value_k[2];         // Expression: [0 1]
                                          //  Referenced by: '<S18>/Constant2'

  real_T Switch_Threshold_j;           // Expression: 0
                                          //  Referenced by: '<S18>/Switch'

  real_T Gain_Gain_p;                  // Expression: 0.5
                                          //  Referenced by: '<S11>/Gain'

};

// Parameters for system: '<S5>/Negative Trace'
typedef struct P_NegativeTrace_CJ_RFlySim_T_ P_NegativeTrace_CJ_RFlySim_T;

// Parameters for system: '<S9>/If Warning//Error'
struct P_IfWarningError_CJ_RFlySim_T_ {
  real_T Constant1_Value;              // Expression: 0
                                          //  Referenced by: '<S36>/Constant1'

  real_T Constant1_Value_c;            // Expression: 0
                                          //  Referenced by: '<S34>/Constant1'

  real_T Bias_Bias;                    // Expression: -1
                                          //  Referenced by: '<S38>/Bias'

  real_T Bias1_Bias[9];                // Expression: -eye(3)
                                          //  Referenced by: '<S37>/Bias1'

  boolean_T Assertion_Enabled;         // Computed Parameter: Assertion_Enabled
                                          //  Referenced by: '<S44>/Assertion'

  boolean_T Assertion_Enabled_e;      // Computed Parameter: Assertion_Enabled_e
                                         //  Referenced by: '<S42>/Assertion'

  boolean_T Assertion_Enabled_h;      // Computed Parameter: Assertion_Enabled_h
                                         //  Referenced by: '<S41>/Assertion'

  boolean_T Assertion_Enabled_hm;    // Computed Parameter: Assertion_Enabled_hm
                                        //  Referenced by: '<S39>/Assertion'

};

// Parameters for system: '<S9>/If Warning//Error'
typedef struct P_IfWarningError_CJ_RFlySim_T_ P_IfWarningError_CJ_RFlySim_T;

// Parameters (default storage)
struct P_CJ_RFlySim_T_ {
  struct_2mfUMBDE3JTXGzC5MlDT5G Aerodata;// Variable: Aerodata
                                            //  Referenced by:
                                            //    '<S224>/CD base'
                                            //    '<S224>/CD delta'
                                            //    '<S225>/CL base'
                                            //    '<S225>/CL delta'
                                            //    '<S226>/CY delta'
                                            //    '<S227>/Cl delta'
                                            //    '<S228>/Cm base'
                                            //    '<S228>/Cm delta'
                                            //    '<S229>/Cn delta'
                                            //    '<S234>/Constant'
                                            //    '<S234>/Constant14'
                                            //    '<S234>/Constant3'
                                            //    '<S234>/Constant6'
                                            //    '<S234>/Constant9'

  struct_i6xtP0QkyT3nz2FCsaCggD Propdata;// Variable: Propdata
                                            //  Referenced by:
                                            //    '<S290>/2-D Lookup Table'
                                            //    '<S291>/2-D Lookup Table'
                                            //    '<S313>/2-D Lookup Table'
                                            //    '<S314>/2-D Lookup Table'
                                            //    '<S336>/2-D Lookup Table'
                                            //    '<S337>/2-D Lookup Table'
                                            //    '<S359>/2-D Lookup Table'
                                            //    '<S360>/2-D Lookup Table'

  struct_DoTwW2PgcFaMDFFvZGFW4B Motordata;// Variable: Motordata
                                             //  Referenced by:
                                             //    '<S193>/delayed_target '
                                             //    '<S193>/delayed_throttle'
                                             //    '<S194>/BaseRPM_48V'
                                             //    '<S194>/VoltageExponent'
                                             //    '<S199>/delayed_target '
                                             //    '<S199>/delayed_throttle'
                                             //    '<S200>/BaseRPM_48V'
                                             //    '<S200>/VoltageExponent'
                                             //    '<S205>/delayed_target '
                                             //    '<S205>/delayed_throttle'
                                             //    '<S206>/BaseRPM_48V'
                                             //    '<S206>/VoltageExponent'
                                             //    '<S211>/delayed_target '
                                             //    '<S211>/delayed_throttle'
                                             //    '<S212>/BaseRPM_48V'
                                             //    '<S212>/VoltageExponent'
                                             //    '<S195>/Constant'
                                             //    '<S195>/Constant1'
                                             //    '<S195>/Saturation'
                                             //    '<S195>/Switch'
                                             //    '<S196>/Constant1'
                                             //    '<S201>/Constant'
                                             //    '<S201>/Constant1'
                                             //    '<S201>/Saturation'
                                             //    '<S201>/Switch'
                                             //    '<S202>/Constant1'
                                             //    '<S207>/Constant'
                                             //    '<S207>/Constant1'
                                             //    '<S207>/Saturation'
                                             //    '<S207>/Switch'
                                             //    '<S208>/Constant1'
                                             //    '<S213>/Constant'
                                             //    '<S213>/Constant1'
                                             //    '<S213>/Saturation'
                                             //    '<S213>/Switch'
                                             //    '<S214>/Constant1'

  struct_30o6ZcaWxKvTQWjlSFEHCF Geom;  // Variable: Geom
                                          //  Referenced by:
                                          //    '<S48>/Inertial Matrix'
                                          //    '<S48>/ModelParam.Mass'
                                          //    '<S48>/ModelParam.uavMass'
                                          //    '<S230>/Constant'
                                          //    '<S231>/Constant'
                                          //    '<S231>/Constant1'
                                          //    '<S233>/Constant'
                                          //    '<S233>/Constant1'
                                          //    '<S234>/Constant1'
                                          //    '<S234>/Constant10'
                                          //    '<S234>/Constant11'
                                          //    '<S234>/Constant12'
                                          //    '<S234>/Constant13'
                                          //    '<S234>/Constant2'
                                          //    '<S234>/Constant4'
                                          //    '<S234>/Constant5'
                                          //    '<S234>/Constant7'
                                          //    '<S234>/Constant8'
                                          //    '<S235>/Constant'
                                          //    '<S236>/Constant'
                                          //    '<S237>/Constant'
                                          //    '<S237>/Constant1'
                                          //    '<S289>/Constant'
                                          //    '<S289>/Constant1'
                                          //    '<S292>/Constant'
                                          //    '<S292>/Constant1'
                                          //    '<S293>/Constant'
                                          //    '<S294>/Constant'
                                          //    '<S312>/Constant'
                                          //    '<S312>/Constant1'
                                          //    '<S315>/Constant'
                                          //    '<S315>/Constant1'
                                          //    '<S316>/Constant'
                                          //    '<S317>/Constant'
                                          //    '<S335>/Constant'
                                          //    '<S335>/Constant1'
                                          //    '<S338>/Constant'
                                          //    '<S338>/Constant1'
                                          //    '<S339>/Constant'
                                          //    '<S340>/Constant'
                                          //    '<S358>/Constant'
                                          //    '<S358>/Constant1'
                                          //    '<S361>/Constant'
                                          //    '<S361>/Constant1'
                                          //    '<S362>/Constant'
                                          //    '<S363>/Constant'

  real_T ModelInit_AngEuler[3];        // Variable: ModelInit_AngEuler
                                          //  Referenced by: '<S71>/Constant3'

  real_T ModelInit_PosE[3];            // Variable: ModelInit_PosE
                                          //  Referenced by: '<S48>/Constant'

  real_T ModelInit_RateB[3];           // Variable: ModelInit_RateB
                                          //  Referenced by: '<S48>/Constant3'

  real_T ModelInit_VelB[3];            // Variable: ModelInit_VelB
                                          //  Referenced by: '<S48>/Constant1'

  real_T ModelParam_GPSLatLong[2];     // Variable: ModelParam_GPSLatLong
                                          //  Referenced by: '<S48>/Flat Earth to LLA1'

  real_T ModelParam_envAltitude;       // Variable: ModelParam_envAltitude
                                          //  Referenced by: '<S48>/ModelParam.envAltitude1'

  int16_T ModelParam_3DType;           // Variable: ModelParam_3DType
                                          //  Referenced by: '<Root>/UAVType'

  real_T SensorOutput_Param_GlobalNoiseG;
                              // Mask Parameter: SensorOutput_Param_GlobalNoiseG
                                 //  Referenced by:
                                 //    '<S381>/Constant1'
                                 //    '<S385>/Constant1'
                                 //    '<S386>/Constant1'
                                 //    '<S387>/Constant1'
                                 //    '<S388>/Constant1'
                                 //    '<S389>/Constant1'

  real_T ThreeaxisInertialMeasurementUni[3];
                              // Mask Parameter: ThreeaxisInertialMeasurementUni
                                 //  Referenced by: '<S404>/Measurement bias'

  real_T ThreeaxisInertialMeasurementU_b[9];
                              // Mask Parameter: ThreeaxisInertialMeasurementU_b
                                 //  Referenced by: '<S404>/Scale factors & Cross-coupling  errors'

  real_T Atmosphere_action;            // Mask Parameter: Atmosphere_action
                                          //  Referenced by: '<S216>/S-Function'

  real_T CompareToConstant_const;     // Mask Parameter: CompareToConstant_const
                                         //  Referenced by: '<S440>/Constant'

  real_T CompareToConstant_const_l; // Mask Parameter: CompareToConstant_const_l
                                       //  Referenced by: '<S435>/Constant'

  real_T CompareToConstant_const_i; // Mask Parameter: CompareToConstant_const_i
                                       //  Referenced by: '<S441>/Constant'

  real_T ThreeaxisInertialMeasurementU_k[3];
                              // Mask Parameter: ThreeaxisInertialMeasurementU_k
                                 //  Referenced by: '<S405>/Measurement bias'

  real_T ThreeaxisInertialMeasurementU_p[3];
                              // Mask Parameter: ThreeaxisInertialMeasurementU_p
                                 //  Referenced by: '<S405>/g-sensitive bias'

  real_T ThreeaxisInertialMeasurement_by[9];
                              // Mask Parameter: ThreeaxisInertialMeasurement_by
                                 //  Referenced by: '<S405>/Scale factors & Cross-coupling  errors '

  real_T ThreeaxisInertialMeasurementU_g[3];
                              // Mask Parameter: ThreeaxisInertialMeasurementU_g
                                 //  Referenced by: '<S404>/wl_ins'

  real_T Vehicleelement_install_angle[3];
                                 // Mask Parameter: Vehicleelement_install_angle
                                    //  Referenced by: '<S238>/Constant1'

  real_T Subsystem12_install_angle[3];
                                    // Mask Parameter: Subsystem12_install_angle
                                       //  Referenced by: '<S232>/Constant1'

  real_T Subsystem12_r_cg2ac[3];       // Mask Parameter: Subsystem12_r_cg2ac
                                          //  Referenced by: '<S232>/Constant'

  real_T Vehicleelement_r_cg2ac[3];    // Mask Parameter: Vehicleelement_r_cg2ac
                                          //  Referenced by: '<S238>/Constant'

  real_T DirectionCosineMatrixtoQuaterni;
                              // Mask Parameter: DirectionCosineMatrixtoQuaterni
                                 //  Referenced by: '<S9>/If Warning//Error'

  real_T DirectionCosineMatrixtoQuater_f;
                              // Mask Parameter: DirectionCosineMatrixtoQuater_f
                                 //  Referenced by: '<S88>/If Warning//Error'

  real_T DirectionCosineMatrixtoQuater_p;
                              // Mask Parameter: DirectionCosineMatrixtoQuater_p
                                 //  Referenced by: '<S129>/If Warning//Error'

  real_T ThreeaxisInertialMeasurementU_o;
                              // Mask Parameter: ThreeaxisInertialMeasurementU_o
                                 //  Referenced by:
                                 //    '<S410>/2*zeta * wn'
                                 //    '<S410>/wn^2'

  real_T ThreeaxisInertialMeasurement_p2;
                              // Mask Parameter: ThreeaxisInertialMeasurement_p2
                                 //  Referenced by:
                                 //    '<S421>/2*zeta * wn'
                                 //    '<S421>/wn^2'

  real_T ThreeaxisInertialMeasurement_on;
                              // Mask Parameter: ThreeaxisInertialMeasurement_on
                                 //  Referenced by: '<S410>/2*zeta * wn'

  real_T ThreeaxisInertialMeasurement_oj;
                              // Mask Parameter: ThreeaxisInertialMeasurement_oj
                                 //  Referenced by: '<S421>/2*zeta * wn'

  uint8_T DirectionCosineMatrixtoQuater_n;
                              // Mask Parameter: DirectionCosineMatrixtoQuater_n
                                 //  Referenced by:
                                 //    '<S9>/If Warning//Error'
                                 //    '<S9>/Constant'

  uint8_T DirectionCosineMatrixtoQuater_a;
                              // Mask Parameter: DirectionCosineMatrixtoQuater_a
                                 //  Referenced by:
                                 //    '<S88>/If Warning//Error'
                                 //    '<S88>/Constant'

  uint8_T DirectionCosineMatrixtoQuater_h;
                              // Mask Parameter: DirectionCosineMatrixtoQuater_h
                                 //  Referenced by:
                                 //    '<S129>/If Warning//Error'
                                 //    '<S129>/Constant'

  real_T Constant_Value;               // Expression: 0
                                          //  Referenced by: '<S439>/Constant'

  real_T Bias_Bias;                    // Expression: -90
                                          //  Referenced by: '<S433>/Bias'

  real_T Gain_Gain;                    // Expression: -1
                                          //  Referenced by: '<S433>/Gain'

  real_T Bias1_Bias;                   // Expression: +90
                                          //  Referenced by: '<S433>/Bias1'

  real_T Bias_Bias_a;                  // Expression: 180
                                          //  Referenced by: '<S437>/Bias'

  real_T Bias1_Bias_b;                 // Expression: -180
                                          //  Referenced by: '<S437>/Bias1'

  real_T Bias_Bias_d;                  // Expression: 180
                                          //  Referenced by: '<S434>/Bias'

  real_T Bias1_Bias_l;                 // Expression: -180
                                          //  Referenced by: '<S434>/Bias1'

  real_T pp13_Y0[13];                  // Expression: ones(1,maxdef+1)
                                          //  Referenced by: '<S458>/pp[13]'

  real_T Constant_Value_a;             // Expression: 1
                                          //  Referenced by: '<S458>/Constant'

  real_T pp13_Y0_k[13];                // Expression: ones(1,maxdef+1)
                                          //  Referenced by: '<S459>/pp[13]'

  real_T k1313_Value[169];             // Expression: k
                                          //  Referenced by: '<S459>/k[13][13]'

  real_T bpp_Y0;                       // Expression: 0
                                          //  Referenced by: '<S454>/bpp'

  real_T Constant_Value_e;             // Expression: fm(2)
                                          //  Referenced by: '<S454>/Constant'

  real_T Constant1_Value;              // Expression: 1
                                          //  Referenced by: '<S454>/Constant1'

  real_T UnitDelay1_InitialCondition[13];// Expression: ones(1,maxdef+1)
                                            //  Referenced by: '<S454>/Unit Delay1'

  real_T Constant_Value_i;             // Expression: 1
                                          //  Referenced by: '<S462>/Constant'

  real_T Gain1_Gain;                   // Expression: 1
                                          //  Referenced by: '<S462>/Gain1'

  real_T Gain2_Gain;                   // Expression: 1
                                          //  Referenced by: '<S462>/Gain2'

  real_T Constant_Value_b;             // Expression: 1
                                          //  Referenced by: '<S464>/Constant'

  real_T Constant_Value_g;             // Expression: 1
                                          //  Referenced by: '<S465>/Constant'

  real_T Constant1_Value_j;            // Expression: 0
                                          //  Referenced by: '<S468>/Constant1'

  real_T Constant_Value_j;             // Expression: 0
                                          //  Referenced by: '<S468>/Constant'

  real_T k1313_Value_h[169];           // Expression: k
                                          //  Referenced by: '<S468>/k[13][13]'

  real_T dp1313_Y0[169];               // Expression: zeros(maxdef+1,maxdef+1)
                                          //  Referenced by: '<S452>/dp[13][13]'

  real_T snorm169_Y0[169];             // Expression: snorm
                                          //  Referenced by: '<S452>/snorm[169]'

  real_T UnitDelay_InitialCondition[169];// Expression: zeros(maxdef+1,maxdef+1)
                                            //  Referenced by: '<S452>/Unit Delay'

  real_T UnitDelay1_InitialCondition_k[169];// Expression: snorm
                                               //  Referenced by: '<S452>/Unit Delay1'

  real_T Merge1_InitialOutput;         // Expression: 0
                                          //  Referenced by: '<S452>/Merge1'

  real_T Merge_InitialOutput;          // Expression: 0
                                          //  Referenced by: '<S452>/Merge'

  real_T Gain_Gain_k;                  // Expression: 1
                                          //  Referenced by: '<S481>/Gain'

  real_T zerosmaxdef1maxdef1_Value[169];// Expression: zeros(maxdef+1,maxdef+1)
                                           //  Referenced by: '<S480>/zeros(maxdef+1,maxdef+1)'

  real_T tc1313_Y0[169];               // Expression: zeros(maxdef+1,maxdef+1)
                                          //  Referenced by: '<S453>/tc[13][13]'

  real_T UnitDelay_InitialCondition_b[169];// Expression: zeros(maxdef+1,maxdef+1)
                                              //  Referenced by: '<S453>/Unit Delay'

  real_T cmaxdefmaxdef_Value[169];     // Expression: c
                                          //  Referenced by: '<S453>/c[maxdef][maxdef]'

  real_T cdmaxdefmaxdef_Value[169];    // Expression: cd
                                          //  Referenced by: '<S453>/cd[maxdef][maxdef]'

  real_T UnitDelay_InitialCondition_f[169];// Expression: zeros(maxdef+1,maxdef+1)
                                              //  Referenced by: '<S480>/Unit Delay'

  real_T bt_Y0;                        // Expression: 0
                                          //  Referenced by: '<S450>/bt'

  real_T bp_Y0;                        // Expression: 0
                                          //  Referenced by: '<S450>/bp'

  real_T br_Y0;                        // Expression: 0
                                          //  Referenced by: '<S450>/br'

  real_T bpp_Y0_o;                     // Expression: 0
                                          //  Referenced by: '<S450>/bpp'

  real_T Constant1_Value_n;            // Expression: 1
                                          //  Referenced by: '<S456>/Constant1'

  real_T Merge_InitialOutput_e;        // Expression: 0
                                          //  Referenced by: '<S456>/Merge'

  real_T fm_Value[13];                 // Expression: fm
                                          //  Referenced by: '<S451>/fm'

  real_T Merge1_InitialOutput_a;       // Expression: 0
                                          //  Referenced by: '<S456>/Merge1'

  real_T fn_Value[13];                 // Expression: fn
                                          //  Referenced by: '<S451>/fn'

  real_T Constant1_Value_jg;           // Expression: 0
                                          //  Referenced by: '<S457>/Constant1'

  real_T UnitDelay1_InitialCondition_d;// Expression: 0
                                          //  Referenced by: '<S451>/Unit Delay1'

  real_T UnitDelay3_InitialCondition;  // Expression: 0
                                          //  Referenced by: '<S451>/Unit Delay3'

  real_T UnitDelay2_InitialCondition;  // Expression: 0
                                          //  Referenced by: '<S451>/Unit Delay2'

  real_T UnitDelay4_InitialCondition;  // Expression: 0
                                          //  Referenced by: '<S451>/Unit Delay4'

  real_T btbpbrbpp_Y0[4];              // Expression: [0 0 0 0]
                                          //  Referenced by: '<S442>/bt,bp,br,bpp'

  real_T UnitDelay_InitialCondition_o; // Expression: 0
                                          //  Referenced by: '<S442>/Unit Delay'

  real_T UnitDelay2_InitialCondition_e[4];// Expression: [0 0 0 0]
                                             //  Referenced by: '<S442>/Unit Delay2'

  real_T r_Y0;                         // Expression: 6378.137
                                          //  Referenced by: '<S443>/r'

  real_T ct_Y0;                        // Expression: 1
                                          //  Referenced by: '<S443>/ct'

  real_T st_Y0;                        // Expression: 0
                                          //  Referenced by: '<S443>/st'

  real_T sa_Y0;                        // Expression: 0
                                          //  Referenced by: '<S443>/sa'

  real_T ca_Y0;                        // Expression: 0
                                          //  Referenced by: '<S443>/ca'

  real_T b_Value;                      // Expression: 6356.7523142
                                          //  Referenced by: '<S443>/b'

  real_T a_Value;                      // Expression: 6378.137
                                          //  Referenced by: '<S443>/a'

  real_T Gain_Gain_p;                  // Expression: 2
                                          //  Referenced by: '<S488>/Gain'

  real_T Constant_Value_j5;            // Expression: 1
                                          //  Referenced by: '<S490>/Constant'

  real_T sp11_Y0[11];                  // Expression: (1:(maxdef-1))
                                          //  Referenced by: '<S491>/sp[11]'

  real_T cp11_Y0[11];                  // Expression: (1:(maxdef-1))
                                          //  Referenced by: '<S491>/cp[11]'

  real_T ForIterator_IterationLimit;   // Expression: maxdef-1
                                          //  Referenced by: '<S491>/For Iterator'

  real_T Constant_Value_ip[11];        // Expression: [1:maxdef-1]
                                          //  Referenced by: '<S491>/Constant'

  real_T UnitDelay1_InitialCondition_c;// Expression: 0
                                          //  Referenced by: '<S491>/Unit Delay1'

  real_T cpm1spm1_Threshold;           // Expression: 1
                                          //  Referenced by: '<S491>/cp[m-1] sp[m-1]'

  real_T Constant1_Value_e[11];        // Expression: [1:maxdef-1]
                                          //  Referenced by: '<S491>/Constant1'

  real_T sp13_Y0[13];                  // Expression: [0 0 (1:(maxdef-1))]
                                          //  Referenced by: '<S444>/sp[13]'

  real_T cp13_Y0[13];                  // Expression: [1 1 (1:(maxdef-1))]
                                          //  Referenced by: '<S444>/cp[13]'

  real_T Gain_Gain_o;                  // Expression: 1
                                          //  Referenced by: '<S444>/Gain'

  real_T Gain1_Gain_e;                 // Expression: 1
                                          //  Referenced by: '<S444>/Gain1'

  real_T cp1_Value;                    // Expression: 1
                                          //  Referenced by: '<S444>/cp[1]'

  real_T sp1_Value;                    // Expression: 0
                                          //  Referenced by: '<S444>/sp[1]'

  real_T Gain_clock_Gain;              // Expression: 1E6
                                          //  Referenced by: '<S3>/Gain_clock'

  real_T IntegratorSecondOrderLimited_IC;// Expression: 0
                                            //  Referenced by: '<S410>/Integrator, Second-Order Limited'

  real_T IntegratorSecondOrderLimited__e;// Expression: 0
                                            //  Referenced by: '<S410>/Integrator, Second-Order Limited'

  real_T Constant_Value_h;             // Expression: dtype_a
                                          //  Referenced by: '<S406>/Constant'

  real_T FlatEarthtoLLA1_psi;          // Expression: 0
                                          //  Referenced by: '<S48>/Flat Earth to LLA1'

  real_T Saturation1_UpperSat;         // Expression: 100000
                                          //  Referenced by: '<S48>/Saturation1'

  real_T Saturation1_LowerSat;         // Expression: 0
                                          //  Referenced by: '<S48>/Saturation1'

  real_T JulianDate_Value;             // Expression: juliandate(year,month,day)
                                          //  Referenced by: '<S69>/Julian Date'

  real_T ModelInit_GroundSlope_Value[2];// Expression: [0,0]
                                           //  Referenced by: '<S85>/ModelInit_GroundSlope'

  real_T Merge_InitialOutput_n[4];     // Expression: [1 0 0 0]
                                          //  Referenced by: '<S80>/Merge'

  real_T Merge_InitialOutput_o[4];     // Expression: [1 0 0 0]
                                          //  Referenced by: '<S79>/Merge'

  real_T Gain1_Gain_o;                 // Expression: pi/180
                                          //  Referenced by: '<S269>/Gain1'

  real_T Gain1_Gain_b;                 // Expression: pi/180
                                          //  Referenced by: '<S242>/Gain1'

  real_T Gain_Gain_g;                  // Expression: 180/pi
                                          //  Referenced by: '<S244>/Gain'

  real_T Gain1_Gain_n;                 // Expression: pi/180
                                          //  Referenced by: '<S267>/Gain1'

  real_T Gain_Gain_d;                  // Expression: 180/pi
                                          //  Referenced by: '<S243>/Gain'

  real_T Gain1_Gain_k;                 // Expression: pi/180
                                          //  Referenced by: '<S268>/Gain1'

  real_T Constant_Value_n;             // Expression: 0
                                          //  Referenced by: '<S279>/Constant'

  real_T Gain_Gain_i;                  // Expression: 0.5
                                          //  Referenced by: '<S263>/Gain'

  real_T Gain_Gain_ir;                 // Expression: 0.5
                                          //  Referenced by: '<S264>/Gain'

  real_T Gain_Gain_b;                  // Expression: 0.5
                                          //  Referenced by: '<S239>/Gain'

  real_T Gain1_Gain_bh;                // Expression: pi/180
                                          //  Referenced by: '<S298>/Gain1'

  real_T Constant1_Value_g;            // Expression: 0
                                          //  Referenced by: '<S283>/Constant1'

  real_T Constant2_Value;              // Expression: 0
                                          //  Referenced by: '<S283>/Constant2'

  real_T Integrator_IC;                // Expression: 0
                                          //  Referenced by: '<S196>/Integrator'

  real_T Gain_Gain_l;                  // Expression: 1/60
                                          //  Referenced by: '<S293>/Gain'

  real_T Gain1_Gain_i;                 // Expression: pi/180
                                          //  Referenced by: '<S302>/Gain1'

  real_T Gain_Gain_f;                  // Expression: 180/pi
                                          //  Referenced by: '<S304>/Gain'

  real_T Gain1_Gain_h;                 // Expression: pi/180
                                          //  Referenced by: '<S288>/Gain1'

  real_T Gain1_Gain_m;                 // Expression: pi/180
                                          //  Referenced by: '<S321>/Gain1'

  real_T Constant1_Value_jn;           // Expression: 0
                                          //  Referenced by: '<S284>/Constant1'

  real_T Constant2_Value_d;            // Expression: 0
                                          //  Referenced by: '<S284>/Constant2'

  real_T Integrator_IC_m;              // Expression: 0
                                          //  Referenced by: '<S202>/Integrator'

  real_T Gain_Gain_c;                  // Expression: 1/60
                                          //  Referenced by: '<S316>/Gain'

  real_T Gain1_Gain_es;                // Expression: pi/180
                                          //  Referenced by: '<S325>/Gain1'

  real_T Gain_Gain_l0;                 // Expression: 180/pi
                                          //  Referenced by: '<S327>/Gain'

  real_T Gain1_Gain_bs;                // Expression: pi/180
                                          //  Referenced by: '<S311>/Gain1'

  real_T Gain1_Gain_nx;                // Expression: pi/180
                                          //  Referenced by: '<S344>/Gain1'

  real_T Constant1_Value_m;            // Expression: 0
                                          //  Referenced by: '<S285>/Constant1'

  real_T Constant2_Value_i;            // Expression: 0
                                          //  Referenced by: '<S285>/Constant2'

  real_T Integrator_IC_b;              // Expression: 0
                                          //  Referenced by: '<S208>/Integrator'

  real_T Gain_Gain_l03;                // Expression: 1/60
                                          //  Referenced by: '<S339>/Gain'

  real_T Gain1_Gain_g;                 // Expression: pi/180
                                          //  Referenced by: '<S348>/Gain1'

  real_T Gain_Gain_a;                  // Expression: 180/pi
                                          //  Referenced by: '<S350>/Gain'

  real_T Gain1_Gain_d;                 // Expression: pi/180
                                          //  Referenced by: '<S334>/Gain1'

  real_T Gain1_Gain_f;                 // Expression: pi/180
                                          //  Referenced by: '<S367>/Gain1'

  real_T Constant1_Value_d;            // Expression: 0
                                          //  Referenced by: '<S286>/Constant1'

  real_T Constant2_Value_m;            // Expression: 0
                                          //  Referenced by: '<S286>/Constant2'

  real_T Integrator_IC_p;              // Expression: 0
                                          //  Referenced by: '<S214>/Integrator'

  real_T Gain_Gain_lz;                 // Expression: 1/60
                                          //  Referenced by: '<S362>/Gain'

  real_T Gain1_Gain_c;                 // Expression: pi/180
                                          //  Referenced by: '<S371>/Gain1'

  real_T Gain_Gain_du;                 // Expression: 180/pi
                                          //  Referenced by: '<S373>/Gain'

  real_T Gain1_Gain_md;                // Expression: pi/180
                                          //  Referenced by: '<S357>/Gain1'

  real_T ZeroOrderHold1_Gain;          // Expression: 1
                                          //  Referenced by: '<S404>/Zero-Order Hold1'

  real_T ZeroOrderHold2_Gain;          // Expression: 1
                                          //  Referenced by: '<S404>/Zero-Order Hold2'

  real_T ZeroOrderHold_Gain;           // Expression: 1
                                          //  Referenced by: '<S404>/Zero-Order Hold'

  real_T centerofgravity_Value[3];     // Expression: [0 0 0]
                                          //  Referenced by: '<S380>/center of gravity'

  real_T ZeroOrderHold4_Gain;          // Expression: 1
                                          //  Referenced by: '<S404>/Zero-Order Hold4'

  real_T Gain_Gain_o1[3];              // Expression: [1 -1 1]
                                          //  Referenced by: '<S404>/Gain'

  real_T Gain_Gain_fj;                 // Expression: 0.5
                                          //  Referenced by: '<S265>/Gain'

  real_T Gain_Gain_pr;                 // Expression: 0.5
                                          //  Referenced by: '<S240>/Gain'

  real_T Gain_Gain_m;                  // Expression: 0.5
                                          //  Referenced by: '<S250>/Gain'

  real_T Gain1_Gain_m1;                // Expression: pi/180
                                          //  Referenced by: '<S251>/Gain1'

  real_T Constant_Value_h5;            // Expression: 0
                                          //  Referenced by: '<S260>/Constant'

  real_T uDLookupTable_tableData[5];   // Expression: [1 1 0.5 0 0]
                                          //  Referenced by: '<S234>/1-D Lookup Table'

  real_T uDLookupTable_bp01Data[5];    // Expression: [-90 -80 -60 -30 30]
                                          //  Referenced by: '<S234>/1-D Lookup Table'

  real_T Gain_Gain_fe;                 // Expression: 1/4
                                          //  Referenced by: '<S234>/Gain'

  real_T Gain3_Gain;                   // Expression: 1/4
                                          //  Referenced by: '<S234>/Gain3'

  real_T Gain1_Gain_p;                 // Expression: 1/4
                                          //  Referenced by: '<S234>/Gain1'

  real_T Gain2_Gain_p;                 // Expression: 1/4
                                          //  Referenced by: '<S234>/Gain2'

  real_T Gain4_Gain;                   // Expression: 1/4
                                          //  Referenced by: '<S234>/Gain4'

  real_T Constant3_Value;              // Expression: 0
                                          //  Referenced by: '<S283>/Constant3'

  real_T Constant4_Value;              // Expression: 0
                                          //  Referenced by: '<S283>/Constant4'

  real_T Gain_Gain_j;                  // Expression: 1/60
                                          //  Referenced by: '<S294>/Gain'

  real_T Constant3_Value_h;            // Expression: 0
                                          //  Referenced by: '<S284>/Constant3'

  real_T Constant4_Value_p;            // Expression: 0
                                          //  Referenced by: '<S284>/Constant4'

  real_T Gain_Gain_os;                 // Expression: 1/60
                                          //  Referenced by: '<S317>/Gain'

  real_T Constant3_Value_hu;           // Expression: 0
                                          //  Referenced by: '<S285>/Constant3'

  real_T Constant4_Value_e;            // Expression: 0
                                          //  Referenced by: '<S285>/Constant4'

  real_T Gain_Gain_ay;                 // Expression: 1/60
                                          //  Referenced by: '<S340>/Gain'

  real_T Constant3_Value_i;            // Expression: 0
                                          //  Referenced by: '<S286>/Constant3'

  real_T Constant4_Value_l;            // Expression: 0
                                          //  Referenced by: '<S286>/Constant4'

  real_T Gain_Gain_lw;                 // Expression: 1/60
                                          //  Referenced by: '<S363>/Gain'

  real_T ZeroOrderHold3_Gain;          // Expression: 1
                                          //  Referenced by: '<S404>/Zero-Order Hold3'

  real_T Switch_Threshold;             // Expression: 0.5
                                          //  Referenced by: '<S406>/Switch'

  real_T Saturation_UpperSat[3];       // Expression: a_sath
                                          //  Referenced by: '<S404>/Saturation'

  real_T Saturation_LowerSat[3];       // Expression: a_satl
                                          //  Referenced by: '<S404>/Saturation'

  real_T UniformRandomNumber1_Minimum[3];// Expression: -[0.1,0.1,0.2]
                                            //  Referenced by: '<S380>/Uniform Random Number1'

  real_T UniformRandomNumber1_Maximum[3];// Expression: [0.1,0.1,0.2]
                                            //  Referenced by: '<S380>/Uniform Random Number1'

  real_T UniformRandomNumber1_Seed[3]; // Expression: [12233,645554,678766]
                                          //  Referenced by: '<S380>/Uniform Random Number1'

  real_T Gain6_Gain;                   // Expression: 5
                                          //  Referenced by: '<S380>/Gain6'

  real_T Gain2_Gain_g;                 // Expression: 0.8
                                          //  Referenced by: '<S385>/Gain2'

  real_T Constant2_Value_m5;           // Expression: 0.2
                                          //  Referenced by: '<S385>/Constant2'

  real_T IntegratorSecondOrderLimited__f;// Expression: 0
                                            //  Referenced by: '<S421>/Integrator, Second-Order Limited'

  real_T IntegratorSecondOrderLimited_fh;// Expression: 0
                                            //  Referenced by: '<S421>/Integrator, Second-Order Limited'

  real_T Constant_Value_d;             // Expression: dtype_g
                                          //  Referenced by: '<S419>/Constant'

  real_T ZeroOrderHold_Gain_g;         // Expression: 1
                                          //  Referenced by: '<S405>/Zero-Order Hold'

  real_T ZeroOrderHold1_Gain_i;        // Expression: 1
                                          //  Referenced by: '<S405>/Zero-Order Hold1'

  real_T Switch_Threshold_b;           // Expression: 0.5
                                          //  Referenced by: '<S419>/Switch'

  real_T Saturation_UpperSat_i[3];     // Expression: g_sath
                                          //  Referenced by: '<S405>/Saturation'

  real_T Saturation_LowerSat_g[3];     // Expression: g_satl
                                          //  Referenced by: '<S405>/Saturation'

  real_T UniformRandomNumber2_Minimum[3];// Expression: -[0.01,0.01,0.01]
                                            //  Referenced by: '<S380>/Uniform Random Number2'

  real_T UniformRandomNumber2_Maximum[3];// Expression: [0.01,0.01,0.01]
                                            //  Referenced by: '<S380>/Uniform Random Number2'

  real_T UniformRandomNumber2_Seed[3]; // Expression: [3243,44556,2334343]
                                          //  Referenced by: '<S380>/Uniform Random Number2'

  real_T Gain7_Gain;                   // Expression: 5
                                          //  Referenced by: '<S380>/Gain7'

  real_T Gain2_Gain_ph;                // Expression: 0.8
                                          //  Referenced by: '<S386>/Gain2'

  real_T Constant2_Value_a;            // Expression: 0.2
                                          //  Referenced by: '<S386>/Constant2'

  real_T epoch_Value;                  // Expression: epoch
                                          //  Referenced by: '<S431>/epoch'

  real_T DecimalYear_Value;            // Expression: dyear
                                          //  Referenced by: '<S393>/Decimal Year'

  real_T otime_InitialCondition;       // Expression: -1000
                                          //  Referenced by: '<S448>/otime'

  real_T Constant_Value_j5v;           // Expression: 180
                                          //  Referenced by: '<S427>/Constant'

  real_T Constant2_Value_k;            // Expression: 360
                                          //  Referenced by: '<S437>/Constant2'

  real_T Constant1_Value_l;            // Expression: 0
                                          //  Referenced by: '<S427>/Constant1'

  real_T Constant2_Value_l;            // Expression: 360
                                          //  Referenced by: '<S434>/Constant2'

  real_T Merge_InitialOutput_l;        // Expression: 1
                                          //  Referenced by: '<S436>/Merge'

  real_T olon_InitialCondition;        // Expression: -1000
                                          //  Referenced by: '<S447>/olon'

  real_T olat_InitialCondition;        // Expression: -1000
                                          //  Referenced by: '<S446>/olat'

  real_T Saturation1_UpperSat_i;       // Expression: 100000
                                          //  Referenced by: '<S380>/Saturation1'

  real_T Saturation1_LowerSat_l;       // Expression: 0
                                          //  Referenced by: '<S380>/Saturation1'

  real_T Gain_Gain_lzd;                // Expression: 0.001
                                          //  Referenced by: '<S393>/Gain'

  real_T oalt_InitialCondition;        // Expression: -1000
                                          //  Referenced by: '<S446>/oalt'

  real_T re_Value;                     // Expression: 6371.2
                                          //  Referenced by: '<S431>/re'

  real_T Gain_Mag_Gain;                // Expression: 1
                                          //  Referenced by: '<S380>/Gain_Mag'

  real_T nT2Gauss_Gain;                // Expression: 1E-5
                                          //  Referenced by: '<S380>/nT2Gauss'

  real_T UniformRandomNumber3_Minimum[3];// Expression: -[0.01,0.01,0.01]
                                            //  Referenced by: '<S380>/Uniform Random Number3'

  real_T UniformRandomNumber3_Maximum[3];// Expression: [0.01,0.01,0.01]
                                            //  Referenced by: '<S380>/Uniform Random Number3'

  real_T UniformRandomNumber3_Seed[3]; // Expression: [45465,454534,1234232]
                                          //  Referenced by: '<S380>/Uniform Random Number3'

  real_T Gain8_Gain;                   // Expression: 2
                                          //  Referenced by: '<S380>/Gain8'

  real_T Gain2_Gain_d;                 // Expression: 0.8
                                          //  Referenced by: '<S387>/Gain2'

  real_T Constant2_Value_c;            // Expression: 0.2
                                          //  Referenced by: '<S387>/Constant2'

  real_T SeaLevelTemperature_Value;    // Expression: T0
                                          //  Referenced by: '<S399>/Sea Level  Temperature'

  real_T UniformRandomNumber_Minimum;  // Expression: -2
                                          //  Referenced by: '<S380>/Uniform Random Number'

  real_T UniformRandomNumber_Maximum;  // Expression: 2
                                          //  Referenced by: '<S380>/Uniform Random Number'

  real_T UniformRandomNumber_Seed;     // Expression: 15634
                                          //  Referenced by: '<S380>/Uniform Random Number'

  real_T Gain5_Gain;                   // Expression: 0.2
                                          //  Referenced by: '<S380>/Gain5'

  real_T Gain2_Gain_a;                 // Expression: 0.7
                                          //  Referenced by: '<S388>/Gain2'

  real_T Constant2_Value_o;            // Expression: 0.3
                                          //  Referenced by: '<S388>/Constant2'

  real_T Saturation2_UpperSat;         // Expression: 100000
                                          //  Referenced by: '<S380>/Saturation2'

  real_T Saturation2_LowerSat;         // Expression: 0
                                          //  Referenced by: '<S380>/Saturation2'

  real_T Limitaltitudetotroposhere_Upper;// Expression: h_trop
                                            //  Referenced by: '<S399>/Limit  altitude  to troposhere'

  real_T Limitaltitudetotroposhere_Lower;// Expression: h0
                                            //  Referenced by: '<S399>/Limit  altitude  to troposhere'

  real_T LapseRate_Gain;               // Expression: L
                                          //  Referenced by: '<S399>/Lapse Rate'

  real_T uT0_Gain;                     // Expression: 1/T0
                                          //  Referenced by: '<S399>/1//T0'

  real_T Constant_Value_m;             // Expression: g/(L*R)
                                          //  Referenced by: '<S399>/Constant'

  real_T P0_Gain;                      // Expression: P0
                                          //  Referenced by: '<S399>/P0'

  real_T AltitudeofTroposphere_Value;  // Expression: h_trop
                                          //  Referenced by: '<S399>/Altitude of Troposphere'

  real_T LimitaltitudetoStratosphere_Upp;// Expression: 0
                                            //  Referenced by: '<S399>/Limit  altitude  to Stratosphere'

  real_T LimitaltitudetoStratosphere_Low;// Expression: h_trop-h_strat
                                            //  Referenced by: '<S399>/Limit  altitude  to Stratosphere'

  real_T gR_Gain;                      // Expression: g/R
                                          //  Referenced by: '<S399>/g//R'

  real_T Gain_Gain_n;                  // Expression: 0.01
                                          //  Referenced by: '<S380>/Gain'

  real_T UniformRandomNumber4_Minimum; // Expression: -1
                                          //  Referenced by: '<S380>/Uniform Random Number4'

  real_T UniformRandomNumber4_Maximum; // Expression: 1
                                          //  Referenced by: '<S380>/Uniform Random Number4'

  real_T UniformRandomNumber4_Seed;    // Expression: 25634
                                          //  Referenced by: '<S380>/Uniform Random Number4'

  real_T Gain9_Gain;                   // Expression: 0.01
                                          //  Referenced by: '<S380>/Gain9'

  real_T Gain2_Gain_l;                 // Expression: 0.7
                                          //  Referenced by: '<S389>/Gain2'

  real_T Constant2_Value_p;            // Expression: 0.3
                                          //  Referenced by: '<S389>/Constant2'

  real_T WindDist_Value[3];            // Expression: [0,0,0]
                                          //  Referenced by: '<S2>/WindDist'

  real_T rho0_Gain;                    // Expression: rho0
                                          //  Referenced by: '<S399>/rho0'

  real_T u2rhoV2_Gain;                 // Expression: 1/2
                                          //  Referenced by: '<S384>/1//2rhoV^2'

  real_T Gain1_Gain_n2;                // Expression: 0.01
                                          //  Referenced by: '<S380>/Gain1'

  real_T Constant_Value_i0;            // Expression: 8191
                                          //  Referenced by: '<S380>/Constant'

  real_T Constant1_Value_i[15];        // Expression: zeros(15,1)
                                          //  Referenced by: '<S380>/Constant1'

  real_T UniformRandomNumber2_Minimum_d[3];// Expression: [-2.5e-6,-2.5e-6,-0.4]
                                              //  Referenced by: '<S379>/Uniform Random Number2'

  real_T UniformRandomNumber2_Maximum_b[3];// Expression: [2.5e-6,2.5e-6,0.4]
                                              //  Referenced by: '<S379>/Uniform Random Number2'

  real_T UniformRandomNumber2_Seed_l[3];// Expression: [1452,787,69]
                                           //  Referenced by: '<S379>/Uniform Random Number2'

  real_T Gain2_Gain_gn;                // Expression: 0.7
                                          //  Referenced by: '<S381>/Gain2'

  real_T Constant2_Value_n;            // Expression: 0.3
                                          //  Referenced by: '<S381>/Constant2'

  real_T latScale_Gain;                // Expression: 1E7
                                          //  Referenced by: '<S379>/latScale'

  real_T lonScale_Gain;                // Expression: 1E7
                                          //  Referenced by: '<S379>/lonScale'

  real_T altScale_Gain;                // Expression: 1E3
                                          //  Referenced by: '<S379>/altScale'

  real_T ModelParamGPSEphFinal_Value;  // Expression: 0.3
                                          //  Referenced by: '<S379>/ModelParam.GPSEphFinal'

  real_T Gain6_Gain_l;                 // Expression: 100
                                          //  Referenced by: '<S379>/Gain6'

  real_T ModelParamGPSEpvFinal_Value;  // Expression: 0.4
                                          //  Referenced by: '<S379>/ModelParam.GPSEpvFinal'

  real_T Gain8_Gain_m;                 // Expression: 100
                                          //  Referenced by: '<S379>/Gain8'

  real_T TransferFcn4_A;               // Computed Parameter: TransferFcn4_A
                                          //  Referenced by: '<S382>/Transfer Fcn4'

  real_T TransferFcn4_C;               // Computed Parameter: TransferFcn4_C
                                          //  Referenced by: '<S382>/Transfer Fcn4'

  real_T TransferFcn1_A;               // Computed Parameter: TransferFcn1_A
                                          //  Referenced by: '<S382>/Transfer Fcn1'

  real_T TransferFcn1_C;               // Computed Parameter: TransferFcn1_C
                                          //  Referenced by: '<S382>/Transfer Fcn1'

  real_T TransferFcn2_A;               // Computed Parameter: TransferFcn2_A
                                          //  Referenced by: '<S382>/Transfer Fcn2'

  real_T TransferFcn2_C;               // Computed Parameter: TransferFcn2_C
                                          //  Referenced by: '<S382>/Transfer Fcn2'

  real_T VelScale_Gain;                // Expression: 1E2
                                          //  Referenced by: '<S379>/VelScale'

  real_T VeScale_Gain;                 // Expression: 1E2
                                          //  Referenced by: '<S379>/VeScale'

  real_T Constant_Value_es;            // Expression: 0
                                          //  Referenced by: '<S383>/Constant'

  real_T Switch_Threshold_b1;          // Expression: 1
                                          //  Referenced by: '<S383>/Switch'

  real_T Constant1_Value_o;            // Expression: 360
                                          //  Referenced by: '<S383>/Constant1'

  real_T Switch1_Threshold;            // Expression: 0
                                          //  Referenced by: '<S383>/Switch1'

  real_T AngleScale_Gain;              // Expression: 1E2
                                          //  Referenced by: '<S379>/AngleScale'

  real_T ModelParam_GPSFix3DFix_Value; // Expression: 3
                                          //  Referenced by: '<S379>/ModelParam_GPSFix3DFix'

  real_T ModelParamGPSSatsVisible_Value;// Expression: 10
                                           //  Referenced by: '<S379>/ModelParam.GPSSatsVisible'

  real_T Constant_Value_hy[17];        // Expression: zeros(17,1)
                                          //  Referenced by: '<S379>/Constant'

  real_T CopterID_Value;               // Expression: 1
                                          //  Referenced by: '<S4>/CopterID'

  real_T Merge_InitialOutput_oo[4];    // Expression: [1 0 0 0]
                                          //  Referenced by: '<S5>/Merge'

  real_T Memory_InitialCondition[4];   // Expression: [0;0;0;0]
                                          //  Referenced by: '<S4>/Memory'

  real_T Constant_Value_o[31];         // Expression: zeros(31,1)
                                          //  Referenced by: '<S4>/Constant'

  real_T Constant_Value_dc;            // Expression: 48
                                          //  Referenced by: '<S50>/Constant'

  real_T delayed_target_InitOutput;    // Expression: 0
                                          //  Referenced by: '<S193>/delayed_target '

  real_T Integrator_IC_g;              // Expression: 0
                                          //  Referenced by: '<S195>/Integrator'

  real_T Constant2_Value_n5;           // Expression: 1
                                          //  Referenced by: '<S195>/Constant2'

  real_T delayed_throttle_InitOutput;  // Expression: 0
                                          //  Referenced by: '<S193>/delayed_throttle'

  real_T delayed_target_InitOutput_o;  // Expression: 0
                                          //  Referenced by: '<S199>/delayed_target '

  real_T Integrator_IC_o;              // Expression: 0
                                          //  Referenced by: '<S201>/Integrator'

  real_T Constant2_Value_np;           // Expression: 1
                                          //  Referenced by: '<S201>/Constant2'

  real_T delayed_throttle_InitOutput_b;// Expression: 0
                                          //  Referenced by: '<S199>/delayed_throttle'

  real_T delayed_target_InitOutput_b;  // Expression: 0
                                          //  Referenced by: '<S205>/delayed_target '

  real_T Integrator_IC_ot;             // Expression: 0
                                          //  Referenced by: '<S207>/Integrator'

  real_T Constant2_Value_dt;           // Expression: 1
                                          //  Referenced by: '<S207>/Constant2'

  real_T delayed_throttle_InitOutput_n;// Expression: 0
                                          //  Referenced by: '<S205>/delayed_throttle'

  real_T delayed_target_InitOutput_ox; // Expression: 0
                                          //  Referenced by: '<S211>/delayed_target '

  real_T Integrator_IC_h;              // Expression: 0
                                          //  Referenced by: '<S213>/Integrator'

  real_T Constant2_Value_j;            // Expression: 1
                                          //  Referenced by: '<S213>/Constant2'

  real_T delayed_throttle_InitOutput_p;// Expression: 0
                                          //  Referenced by: '<S211>/delayed_throttle'

  real_T UniformRandomNumber4_Minimum_k[3];// Expression: [-1,-1,-2]
                                              //  Referenced by: '<S379>/Uniform Random Number4'

  real_T UniformRandomNumber4_Maximum_i[3];// Expression: [1,1,2]
                                              //  Referenced by: '<S379>/Uniform Random Number4'

  real_T UniformRandomNumber4_Seed_l[3];// Expression: [5445,45433,33433]
                                           //  Referenced by: '<S379>/Uniform Random Number4'

  real_T BiasGain1_Gain;               // Expression: 0.1
                                          //  Referenced by: '<S379>/BiasGain1'

  int32_T Constant1_Value_gk;          // Computed Parameter: Constant1_Value_gk
                                          //  Referenced by: '<S460>/Constant1'

  int32_T Constant_Value_ht;           // Computed Parameter: Constant_Value_ht
                                          //  Referenced by: '<S461>/Constant'

  int32_T Constant_Value_p;            // Computed Parameter: Constant_Value_p
                                          //  Referenced by: '<S459>/Constant'

  int32_T Constant_Value_po;           // Computed Parameter: Constant_Value_po
                                          //  Referenced by: '<S470>/Constant'

  int32_T Gain_Gain_ar;                // Computed Parameter: Gain_Gain_ar
                                          //  Referenced by: '<S470>/Gain'

  int32_T Constant_Value_f;            // Computed Parameter: Constant_Value_f
                                          //  Referenced by: '<S473>/Constant'

  int32_T Gain_Gain_or;                // Computed Parameter: Gain_Gain_or
                                          //  Referenced by: '<S472>/Gain'

  int32_T Constant_Value_k;            // Computed Parameter: Constant_Value_k
                                          //  Referenced by: '<S476>/Constant'

  int32_T Constant1_Value_h;           // Computed Parameter: Constant1_Value_h
                                          //  Referenced by: '<S476>/Constant1'

  int32_T Constant1_Value_gc;          // Computed Parameter: Constant1_Value_gc
                                          //  Referenced by: '<S477>/Constant1'

  int32_T Constant_Value_c;            // Computed Parameter: Constant_Value_c
                                          //  Referenced by: '<S475>/Constant'

  int32_T Constant1_Value_lc;          // Computed Parameter: Constant1_Value_lc
                                          //  Referenced by: '<S474>/Constant1'

  int32_T Gain_Gain_af;                // Computed Parameter: Gain_Gain_af
                                          //  Referenced by: '<S474>/Gain'

  int32_T Constant1_Value_a;           // Computed Parameter: Constant1_Value_a
                                          //  Referenced by: '<S478>/Constant1'

  int32_T Constant_Value_kb;           // Computed Parameter: Constant_Value_kb
                                          //  Referenced by: '<S452>/Constant'

  int32_T Constant_Value_jz;           // Computed Parameter: Constant_Value_jz
                                          //  Referenced by: '<S469>/Constant'

  int32_T Gain_Gain_aa;                // Computed Parameter: Gain_Gain_aa
                                          //  Referenced by: '<S469>/Gain'

  int32_T Constant_Value_je;           // Computed Parameter: Constant_Value_je
                                          //  Referenced by: '<S479>/Constant'

  int32_T Constant1_Value_f;           // Computed Parameter: Constant1_Value_f
                                          //  Referenced by: '<S479>/Constant1'

  int32_T Constant_Value_ge;           // Computed Parameter: Constant_Value_ge
                                          //  Referenced by: '<S481>/Constant'

  int32_T tc_old_Threshold;            // Computed Parameter: tc_old_Threshold
                                          //  Referenced by: '<S480>/tc_old'

  int32_T Constant_Value_cy;           // Computed Parameter: Constant_Value_cy
                                          //  Referenced by: '<S451>/Constant'

  int32_T Constant1_Value_ff;          // Computed Parameter: Constant1_Value_ff
                                          //  Referenced by: '<S451>/Constant1'

  int32_T Constant_Value_pa;           // Computed Parameter: Constant_Value_pa
                                          //  Referenced by: '<S450>/Constant'

  int32_T Constant_Value_eg;           // Computed Parameter: Constant_Value_eg
                                          //  Referenced by: '<S455>/Constant'

  int32_T Gain_Gain_ory;               // Computed Parameter: Gain_Gain_ory
                                          //  Referenced by: '<S455>/Gain'

  int32_T Constant_Value_bq;           // Computed Parameter: Constant_Value_bq
                                          //  Referenced by: '<S457>/Constant'

  int32_T ForIterator_IterationLimit_i;
                             // Computed Parameter: ForIterator_IterationLimit_i
                                //  Referenced by: '<S442>/For Iterator'

  int32_T Constant_Value_j1;           // Computed Parameter: Constant_Value_j1
                                          //  Referenced by: '<S442>/Constant'

  int32_T arn_Threshold;               // Computed Parameter: arn_Threshold
                                          //  Referenced by: '<S442>/ar(n)'

  uint32_T CDdelta_maxIndex[2];        // Computed Parameter: CDdelta_maxIndex
                                          //  Referenced by: '<S224>/CD delta'

  uint32_T CYdelta_maxIndex[3];        // Computed Parameter: CYdelta_maxIndex
                                          //  Referenced by: '<S226>/CY delta'

  uint32_T CYdelta_dimSizes[3];        // Computed Parameter: CYdelta_dimSizes
                                          //  Referenced by: '<S226>/CY delta'

  uint32_T CLdelta_maxIndex[2];        // Computed Parameter: CLdelta_maxIndex
                                          //  Referenced by: '<S225>/CL delta'

  uint32_T uDLookupTable_maxIndex[2];
                                   // Computed Parameter: uDLookupTable_maxIndex
                                      //  Referenced by: '<S290>/2-D Lookup Table'

  uint32_T uDLookupTable_maxIndex_b[2];
                                 // Computed Parameter: uDLookupTable_maxIndex_b
                                    //  Referenced by: '<S313>/2-D Lookup Table'

  uint32_T uDLookupTable_maxIndex_m[2];
                                 // Computed Parameter: uDLookupTable_maxIndex_m
                                    //  Referenced by: '<S336>/2-D Lookup Table'

  uint32_T uDLookupTable_maxIndex_g[2];
                                 // Computed Parameter: uDLookupTable_maxIndex_g
                                    //  Referenced by: '<S359>/2-D Lookup Table'

  uint32_T Cldelta_maxIndex[3];        // Computed Parameter: Cldelta_maxIndex
                                          //  Referenced by: '<S227>/Cl delta'

  uint32_T Cldelta_dimSizes[3];        // Computed Parameter: Cldelta_dimSizes
                                          //  Referenced by: '<S227>/Cl delta'

  uint32_T Cmbase_maxIndex[2];         // Computed Parameter: Cmbase_maxIndex
                                          //  Referenced by: '<S228>/Cm base'

  uint32_T Cmdelta_maxIndex[3];        // Computed Parameter: Cmdelta_maxIndex
                                          //  Referenced by: '<S228>/Cm delta'

  uint32_T Cmdelta_dimSizes[3];        // Computed Parameter: Cmdelta_dimSizes
                                          //  Referenced by: '<S228>/Cm delta'

  uint32_T Cndelta_maxIndex[3];        // Computed Parameter: Cndelta_maxIndex
                                          //  Referenced by: '<S229>/Cn delta'

  uint32_T Cndelta_dimSizes[3];        // Computed Parameter: Cndelta_dimSizes
                                          //  Referenced by: '<S229>/Cn delta'

  uint32_T uDLookupTable_maxIndex_p[2];
                                 // Computed Parameter: uDLookupTable_maxIndex_p
                                    //  Referenced by: '<S291>/2-D Lookup Table'

  uint32_T uDLookupTable_maxIndex_e[2];
                                 // Computed Parameter: uDLookupTable_maxIndex_e
                                    //  Referenced by: '<S314>/2-D Lookup Table'

  uint32_T uDLookupTable_maxIndex_i[2];
                                 // Computed Parameter: uDLookupTable_maxIndex_i
                                    //  Referenced by: '<S337>/2-D Lookup Table'

  uint32_T uDLookupTable_maxIndex_mj[2];
                                // Computed Parameter: uDLookupTable_maxIndex_mj
                                   //  Referenced by: '<S360>/2-D Lookup Table'

  P_IfWarningError_CJ_RFlySim_T IfWarningError_o;// '<S129>/If Warning//Error'
  P_NegativeTrace_CJ_RFlySim_T NegativeTrace_p;// '<S80>/Negative Trace'
  P_PositiveTrace_CJ_RFlySim_T PositiveTrace_j;// '<S80>/Positive Trace'
  P_IfWarningError_CJ_RFlySim_T IfWarningError_a;// '<S88>/If Warning//Error'
  P_NegativeTrace_CJ_RFlySim_T NegativeTrace_e;// '<S79>/Negative Trace'
  P_PositiveTrace_CJ_RFlySim_T PositiveTrace_f;// '<S79>/Positive Trace'
  P_IfWarningError_CJ_RFlySim_T IfWarningError;// '<S9>/If Warning//Error'
  P_NegativeTrace_CJ_RFlySim_T NegativeTrace;// '<S5>/Negative Trace'
  P_PositiveTrace_CJ_RFlySim_T PositiveTrace;// '<S5>/Positive Trace'
};

// Parameters (default storage)
typedef struct P_CJ_RFlySim_T_ P_CJ_RFlySim_T;

// Real-time Model Data Structure
typedef real_T odeFSubArray[36];
struct tag_RTM_CJ_RFlySim_T {
  const char_T *errorStatus;
  RTWSolverInfo solverInfo;
  X_CJ_RFlySim_T *contStates;
  int_T *periodicContStateIndices;
  real_T *periodicContStateRanges;
  real_T *derivs;
  XDis_CJ_RFlySim_T *contStateDisabled;
  boolean_T zCCacheNeedsReset;
  boolean_T derivCacheNeedsReset;
  boolean_T CTOutputIncnstWithState;
  real_T odeY[36];
  real_T odeF[4][36];
  ODE4_IntgData intgData;

  //
  //  Sizes:
  //  The following substructure contains sizes information
  //  for many of the model attributes such as inputs, outputs,
  //  dwork, sample times, etc.

  struct {
    int_T numContStates;
    int_T numPeriodicContStates;
    int_T numSampTimes;
  } Sizes;

  //
  //  Timing:
  //  The following substructure contains information regarding
  //  the timing information for the model.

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

  boolean_T getStopRequested() const;
  void setStopRequested(boolean_T aStopRequested);
  void setFirstInitCond(boolean_T aFirstInitCond);
  boolean_T &isFirstInitCond();
  const char_T* getErrorStatus() const;
  void setErrorStatus(const char_T* const aErrorStatus);
  time_T* getTPtr() const;
  void setTPtr(time_T* aTPtr);
  boolean_T* getStopRequestedPtr();
  const char_T** getErrorStatusPtr();
  boolean_T isMajorTimeStep() const;
  boolean_T isMinorTimeStep() const;
  time_T** getTPtrPtr();
  time_T getTStart() const;
};

extern "C"
{
  static real_T rtGetInf(void);
  static real32_T rtGetInfF(void);
  static real_T rtGetMinusInf(void);
  static real32_T rtGetMinusInfF(void);
}                                      // extern "C"

extern "C"
{
  static real_T rtGetNaN(void);
  static real32_T rtGetNaNF(void);
}                                      // extern "C"

#define NOT_USING_NONFINITE_LITERALS   1

extern "C"
{
  extern real_T rtInf;
  extern real_T rtMinusInf;
  extern real_T rtNaN;
  extern real32_T rtInfF;
  extern real32_T rtMinusInfF;
  extern real32_T rtNaNF;
  static void rt_InitInfAndNaN(size_t realSize);
  static boolean_T rtIsInf(real_T value);
  static boolean_T rtIsInfF(real32_T value);
  static boolean_T rtIsNaN(real_T value);
  static boolean_T rtIsNaNF(real32_T value);
  struct BigEndianIEEEDouble {
    struct {
      uint32_T wordH;
      uint32_T wordL;
    } words;
  };

  struct LittleEndianIEEEDouble {
    struct {
      uint32_T wordL;
      uint32_T wordH;
    } words;
  };

  struct IEEESingle {
    union {
      real32_T wordLreal;
      uint32_T wordLuint;
    } wordL;
  };
}                                      // extern "C"

// Class declaration for model CJ_RFlySim
class MulticopterModelClass
{
  // public data and function members
 public:
  // Real-Time Model get method
  RT_MODEL_CJ_RFlySim_T * getRTM();

  // External inputs
  ExtU_CJ_RFlySim_T CJ_RFlySim_U;

  // External outputs
  ExtY_CJ_RFlySim_T CJ_RFlySim_Y;

  // Tunable parameters
  static P_CJ_RFlySim_T CJ_RFlySim_P;

  // model initialize function
  void initialize();

  // model step function
  void step();

  // model terminate function
  static void terminate();

  // Constructor
  MulticopterModelClass();

  // Destructor
  ~MulticopterModelClass();

  // private data and function members
 private:
  // Block signals
  B_CJ_RFlySim_T CJ_RFlySim_B;

  // Block states
  DW_CJ_RFlySim_T CJ_RFlySim_DW;

  // Block continuous states
  X_CJ_RFlySim_T CJ_RFlySim_X;

  // Block Continuous state disabled vector
  XDis_CJ_RFlySim_T CJ_RFlySim_XDis;

  // private member function(s) for subsystem '<S5>/Positive Trace'
  static void CJ_RFlySim_PositiveTrace(real_T rtu_traceDCM, const real_T
    rtu_DCM[9], real_T rty_qwqxqyqz[4], P_PositiveTrace_CJ_RFlySim_T *localP);

  // private member function(s) for subsystem '<S5>/Negative Trace'
  static void CJ_RFlySim_NegativeTrace_Init(DW_NegativeTrace_CJ_RFlySim_T
    *localDW);
  void CJ_RFlySim_NegativeTrace(const real_T rtu_DCM[9], real_T rty_qwqxqyqz[4],
    DW_NegativeTrace_CJ_RFlySim_T *localDW, P_NegativeTrace_CJ_RFlySim_T *localP);

  // private member function(s) for subsystem '<S9>/If Warning//Error'
  static void CJ_RFlySim_IfWarningError(const real_T rtu_dcm[9], uint8_T
    rtp_action, real_T rtp_tolerance, P_IfWarningError_CJ_RFlySim_T *localP);

  // private member function(s) for subsystem '<S50>/MATLAB Function'
  static void CJ_RFlySim_MATLABFunction(real_T rtu_pwm,
    B_MATLABFunction_CJ_RFlySim_T *localB);

  // private member function(s) for subsystem '<S188>/Cold Start & Closed-loop Sync'
  static void CJ_RFly_ColdStartClosedloopSync(real_T rtu_running_speed, real_T
    rtu_throttle, real_T rtu_time, B_ColdStartClosedloopSync_CJ__T *localB,
    DW_ColdStartClosedloopSync_CJ_T *localDW);

  // private member function(s) for subsystem '<S194>/VoltageCorrection'
  static void CJ_RFlySim_VoltageCorrection(real_T rtu_exponent, real_T
    rtu_voltage, B_VoltageCorrection_CJ_RFlySi_T *localB);

  // Global mass matrix

  // Continuous states update member function
  void rt_ertODEUpdateContinuousStates(RTWSolverInfo *si );

  // Derivatives member function
  void CJ_RFlySim_derivatives();

  // Real-Time Model
  RT_MODEL_CJ_RFlySim_T CJ_RFlySim_M;
};

//-
//  These blocks were eliminated from the model due to optimizations:
//
//  Block '<S48>/Atan1' : Unused code path elimination
//  Block '<S48>/Atan2' : Unused code path elimination
//  Block '<S48>/Divide1' : Unused code path elimination
//  Block '<S48>/Hypot' : Unused code path elimination
//  Block '<S48>/Matrix Multiply3' : Unused code path elimination
//  Block '<S57>/Gain' : Unused code path elimination
//  Block '<S58>/Gain' : Unused code path elimination
//  Block '<S59>/Gain' : Unused code path elimination
//  Block '<S60>/Gain' : Unused code path elimination
//  Block '<S61>/Gain' : Unused code path elimination
//  Block '<S62>/Gain' : Unused code path elimination
//  Block '<S63>/Gain' : Unused code path elimination
//  Block '<S48>/Rotation Angles to Quaternions' : Unused code path elimination
//  Block '<S65>/Atan2' : Unused code path elimination
//  Block '<S66>/Add' : Unused code path elimination
//  Block '<S66>/Sqrt' : Unused code path elimination
//  Block '<S66>/Square' : Unused code path elimination
//  Block '<S66>/Square1' : Unused code path elimination
//  Block '<S66>/Square2' : Unused code path elimination
//  Block '<S67>/Add' : Unused code path elimination
//  Block '<S67>/Atan' : Unused code path elimination
//  Block '<S67>/Sqrt' : Unused code path elimination
//  Block '<S67>/Square' : Unused code path elimination
//  Block '<S67>/Square1' : Unused code path elimination
//  Block '<S48>/Unary Minus1' : Unused code path elimination
//  Block '<S219>/Unit Conversion' : Unused code path elimination
//  Block '<S220>/Unit Conversion' : Unused code path elimination
//  Block '<S221>/Unit Conversion' : Unused code path elimination
//  Block '<S287>/Compare' : Unused code path elimination
//  Block '<S287>/Constant' : Unused code path elimination
//  Block '<S283>/Constant' : Unused code path elimination
//  Block '<S283>/Divide' : Unused code path elimination
//  Block '<S283>/Gain' : Unused code path elimination
//  Block '<S283>/Product1' : Unused code path elimination
//  Block '<S303>/Gain' : Unused code path elimination
//  Block '<S308>/Add' : Unused code path elimination
//  Block '<S308>/Atan' : Unused code path elimination
//  Block '<S308>/Sqrt' : Unused code path elimination
//  Block '<S308>/Square' : Unused code path elimination
//  Block '<S308>/Square1' : Unused code path elimination
//  Block '<S295>/Constant' : Unused code path elimination
//  Block '<S295>/Gain' : Unused code path elimination
//  Block '<S295>/Product' : Unused code path elimination
//  Block '<S295>/Square' : Unused code path elimination
//  Block '<S295>/Square1' : Unused code path elimination
//  Block '<S295>/Square2' : Unused code path elimination
//  Block '<S296>/2-D Lookup Table' : Unused code path elimination
//  Block '<S310>/Compare' : Unused code path elimination
//  Block '<S310>/Constant' : Unused code path elimination
//  Block '<S284>/Constant' : Unused code path elimination
//  Block '<S284>/Divide' : Unused code path elimination
//  Block '<S284>/Gain' : Unused code path elimination
//  Block '<S284>/Product1' : Unused code path elimination
//  Block '<S326>/Gain' : Unused code path elimination
//  Block '<S331>/Add' : Unused code path elimination
//  Block '<S331>/Atan' : Unused code path elimination
//  Block '<S331>/Sqrt' : Unused code path elimination
//  Block '<S331>/Square' : Unused code path elimination
//  Block '<S331>/Square1' : Unused code path elimination
//  Block '<S318>/Constant' : Unused code path elimination
//  Block '<S318>/Gain' : Unused code path elimination
//  Block '<S318>/Product' : Unused code path elimination
//  Block '<S318>/Square' : Unused code path elimination
//  Block '<S318>/Square1' : Unused code path elimination
//  Block '<S318>/Square2' : Unused code path elimination
//  Block '<S319>/2-D Lookup Table' : Unused code path elimination
//  Block '<S333>/Compare' : Unused code path elimination
//  Block '<S333>/Constant' : Unused code path elimination
//  Block '<S285>/Constant' : Unused code path elimination
//  Block '<S285>/Divide' : Unused code path elimination
//  Block '<S285>/Gain' : Unused code path elimination
//  Block '<S285>/Product1' : Unused code path elimination
//  Block '<S349>/Gain' : Unused code path elimination
//  Block '<S354>/Add' : Unused code path elimination
//  Block '<S354>/Atan' : Unused code path elimination
//  Block '<S354>/Sqrt' : Unused code path elimination
//  Block '<S354>/Square' : Unused code path elimination
//  Block '<S354>/Square1' : Unused code path elimination
//  Block '<S341>/Constant' : Unused code path elimination
//  Block '<S341>/Gain' : Unused code path elimination
//  Block '<S341>/Product' : Unused code path elimination
//  Block '<S341>/Square' : Unused code path elimination
//  Block '<S341>/Square1' : Unused code path elimination
//  Block '<S341>/Square2' : Unused code path elimination
//  Block '<S342>/2-D Lookup Table' : Unused code path elimination
//  Block '<S356>/Compare' : Unused code path elimination
//  Block '<S356>/Constant' : Unused code path elimination
//  Block '<S286>/Constant' : Unused code path elimination
//  Block '<S286>/Divide' : Unused code path elimination
//  Block '<S286>/Gain' : Unused code path elimination
//  Block '<S286>/Product1' : Unused code path elimination
//  Block '<S372>/Gain' : Unused code path elimination
//  Block '<S377>/Add' : Unused code path elimination
//  Block '<S377>/Atan' : Unused code path elimination
//  Block '<S377>/Sqrt' : Unused code path elimination
//  Block '<S377>/Square' : Unused code path elimination
//  Block '<S377>/Square1' : Unused code path elimination
//  Block '<S364>/Constant' : Unused code path elimination
//  Block '<S364>/Gain' : Unused code path elimination
//  Block '<S364>/Product' : Unused code path elimination
//  Block '<S364>/Square' : Unused code path elimination
//  Block '<S364>/Square1' : Unused code path elimination
//  Block '<S364>/Square2' : Unused code path elimination
//  Block '<S365>/2-D Lookup Table' : Unused code path elimination
//  Block '<S380>/Data Type Conversion1' : Unused code path elimination
//  Block '<S390>/Add' : Unused code path elimination
//  Block '<S390>/Constant' : Unused code path elimination
//  Block '<S390>/Constant1' : Unused code path elimination
//  Block '<S390>/Divide' : Unused code path elimination
//  Block '<S390>/Divide1' : Unused code path elimination
//  Block '<S396>/DynVisc Conversion' : Unused code path elimination
//  Block '<S390>/Gain' : Unused code path elimination
//  Block '<S398>/KineVisc Conversion' : Unused code path elimination
//  Block '<S399>/a' : Unused code path elimination
//  Block '<S399>/gamma*R' : Unused code path elimination
//  Block '<S390>/Power' : Unused code path elimination
//  Block '<S401>/Speed Conversion' : Unused code path elimination
//  Block '<S422>/Assertion' : Unused code path elimination
//  Block '<S422>/conjunction' : Unused code path elimination
//  Block '<S422>/max_relop' : Unused code path elimination
//  Block '<S422>/max_val' : Unused code path elimination
//  Block '<S422>/min_relop' : Unused code path elimination
//  Block '<S422>/min_val' : Unused code path elimination
//  Block '<S423>/Assertion' : Unused code path elimination
//  Block '<S423>/conjunction' : Unused code path elimination
//  Block '<S423>/max_relop' : Unused code path elimination
//  Block '<S423>/max_val' : Unused code path elimination
//  Block '<S423>/min_relop' : Unused code path elimination
//  Block '<S423>/min_val' : Unused code path elimination
//  Block '<S424>/Assertion' : Unused code path elimination
//  Block '<S424>/conjunction' : Unused code path elimination
//  Block '<S424>/max_relop' : Unused code path elimination
//  Block '<S424>/max_val' : Unused code path elimination
//  Block '<S424>/min_relop' : Unused code path elimination
//  Block '<S424>/min_val' : Unused code path elimination
//  Block '<S426>/Assertion' : Unused code path elimination
//  Block '<S426>/conjunction' : Unused code path elimination
//  Block '<S426>/max_relop' : Unused code path elimination
//  Block '<S426>/max_val' : Unused code path elimination
//  Block '<S426>/maxtype' : Unused code path elimination
//  Block '<S426>/min_relop' : Unused code path elimination
//  Block '<S426>/min_val' : Unused code path elimination
//  Block '<S426>/mintype' : Unused code path elimination
//  Block '<S429>/Unit Conversion' : Unused code path elimination
//  Block '<S430>/Unit Conversion' : Unused code path elimination
//  Block '<S380>/magDecGain' : Unused code path elimination
//  Block '<S5>/Reshape 3x3 -> 9' : Reshape block reduction
//  Block '<S37>/Reshape' : Reshape block reduction
//  Block '<S48>/Reshape1' : Reshape block reduction
//  Block '<S70>/Reshape (9) to [3x3] column-major' : Reshape block reduction
//  Block '<S75>/Unit Conversion' : Eliminated nontunable gain of 1
//  Block '<S77>/Unit Conversion' : Eliminated nontunable gain of 1
//  Block '<S79>/Reshape 3x3 -> 9' : Reshape block reduction
//  Block '<S116>/Reshape' : Reshape block reduction
//  Block '<S80>/Reshape 3x3 -> 9' : Reshape block reduction
//  Block '<S157>/Reshape' : Reshape block reduction
//  Block '<S177>/Reshape (9) to [3x3] column-major' : Reshape block reduction
//  Block '<S217>/Unit Conversion' : Eliminated nontunable gain of 1
//  Block '<S218>/Unit Conversion' : Eliminated nontunable gain of 1
//  Block '<S249>/Reshape (9) to [3x3] column-major' : Reshape block reduction
//  Block '<S262>/Reshape (9) to [3x3] column-major' : Reshape block reduction
//  Block '<S281>/Reshape (9) to [3x3] column-major' : Reshape block reduction
//  Block '<S282>/Reshape (9) to [3x3] column-major' : Reshape block reduction
//  Block '<S300>/Reshape (9) to [3x3] column-major' : Reshape block reduction
//  Block '<S309>/Reshape (9) to [3x3] column-major' : Reshape block reduction
//  Block '<S323>/Reshape (9) to [3x3] column-major' : Reshape block reduction
//  Block '<S332>/Reshape (9) to [3x3] column-major' : Reshape block reduction
//  Block '<S346>/Reshape (9) to [3x3] column-major' : Reshape block reduction
//  Block '<S355>/Reshape (9) to [3x3] column-major' : Reshape block reduction
//  Block '<S369>/Reshape (9) to [3x3] column-major' : Reshape block reduction
//  Block '<S378>/Reshape (9) to [3x3] column-major' : Reshape block reduction
//  Block '<S395>/Density Conversion' : Eliminated nontunable gain of 1
//  Block '<S397>/Height Conversion' : Eliminated nontunable gain of 1
//  Block '<S400>/Pressure Conversion' : Eliminated nontunable gain of 1
//  Block '<S402>/Temperature Conversion' : Eliminated nontunable gain of 1
//  Block '<S404>/Reshape1' : Reshape block reduction
//  Block '<S428>/Unit Conversion' : Eliminated nontunable gain of 1
//  Block '<S393>/Unit Conversion2' : Eliminated nontunable gain of 1
//  Block '<S459>/Reshape' : Reshape block reduction
//  Block '<S466>/Reshape' : Reshape block reduction
//  Block '<S467>/Reshape' : Reshape block reduction
//  Block '<S468>/Reshape' : Reshape block reduction
//  Block '<S468>/Reshape1' : Reshape block reduction


//-
//  The generated code includes comments that allow you to trace directly
//  back to the appropriate location in the model.  The basic format
//  is <system>/block_name, where system is the system number (uniquely
//  assigned by Simulink) and block_name is the name of the block.
//
//  Use the MATLAB hilite_system command to trace the generated code back
//  to the model.  For example,
//
//  hilite_system('<S3>')    - opens system 3
//  hilite_system('<S3>/Kp') - opens and selects block Kp which resides in S3
//
//  Here is the system hierarchy for this model
//
//  '<Root>' : 'CJ_RFlySim'
//  '<S1>'   : 'CJ_RFlySim/3DOutput'
//  '<S2>'   : 'CJ_RFlySim/Aerodynamic_CJ1'
//  '<S3>'   : 'CJ_RFlySim/SensorOutput'
//  '<S4>'   : 'CJ_RFlySim/3DOutput/Vehile3DModel'
//  '<S5>'   : 'CJ_RFlySim/3DOutput/Vehile3DModel/Direction Cosine Matrix  to Quaternions1'
//  '<S6>'   : 'CJ_RFlySim/3DOutput/Vehile3DModel/fix_quat_sign'
//  '<S7>'   : 'CJ_RFlySim/3DOutput/Vehile3DModel/Direction Cosine Matrix  to Quaternions1/Negative Trace'
//  '<S8>'   : 'CJ_RFlySim/3DOutput/Vehile3DModel/Direction Cosine Matrix  to Quaternions1/Positive Trace'
//  '<S9>'   : 'CJ_RFlySim/3DOutput/Vehile3DModel/Direction Cosine Matrix  to Quaternions1/Validate DCM'
//  '<S10>'  : 'CJ_RFlySim/3DOutput/Vehile3DModel/Direction Cosine Matrix  to Quaternions1/trace(DCM)'
//  '<S11>'  : 'CJ_RFlySim/3DOutput/Vehile3DModel/Direction Cosine Matrix  to Quaternions1/Negative Trace/Maximum Value at DCM(1,1)'
//  '<S12>'  : 'CJ_RFlySim/3DOutput/Vehile3DModel/Direction Cosine Matrix  to Quaternions1/Negative Trace/Maximum Value at DCM(2,2)'
//  '<S13>'  : 'CJ_RFlySim/3DOutput/Vehile3DModel/Direction Cosine Matrix  to Quaternions1/Negative Trace/Maximum Value at DCM(3,3)'
//  '<S14>'  : 'CJ_RFlySim/3DOutput/Vehile3DModel/Direction Cosine Matrix  to Quaternions1/Negative Trace/diag(DCM)'
//  '<S15>'  : 'CJ_RFlySim/3DOutput/Vehile3DModel/Direction Cosine Matrix  to Quaternions1/Negative Trace/Maximum Value at DCM(1,1)/cos(phi)sin(theta)cos(psi) + sin(phi)sin(psi) -sin(theta)'
//  '<S16>'  : 'CJ_RFlySim/3DOutput/Vehile3DModel/Direction Cosine Matrix  to Quaternions1/Negative Trace/Maximum Value at DCM(1,1)/cos(theta)sin(phi) - (cos(phi)sin(theta)sin(psi) - sin(phi)cos(psi))'
//  '<S17>'  : 'CJ_RFlySim/3DOutput/Vehile3DModel/Direction Cosine Matrix  to Quaternions1/Negative Trace/Maximum Value at DCM(1,1)/cos(theta)sin(psi) + (sin(phi)sin(theta)cos(psi) - cos(phi)sin(psi))'
//  '<S18>'  : 'CJ_RFlySim/3DOutput/Vehile3DModel/Direction Cosine Matrix  to Quaternions1/Negative Trace/Maximum Value at DCM(1,1)/if s~=0; s=0.5//s'
//  '<S19>'  : 'CJ_RFlySim/3DOutput/Vehile3DModel/Direction Cosine Matrix  to Quaternions1/Negative Trace/Maximum Value at DCM(1,1)/u(1) -(u(5)+u(9)) +1'
//  '<S20>'  : 'CJ_RFlySim/3DOutput/Vehile3DModel/Direction Cosine Matrix  to Quaternions1/Negative Trace/Maximum Value at DCM(2,2)/cos(phi)sin(theta)cos(psi) + sin(phi)sin(psi) +sin(theta)'
//  '<S21>'  : 'CJ_RFlySim/3DOutput/Vehile3DModel/Direction Cosine Matrix  to Quaternions1/Negative Trace/Maximum Value at DCM(2,2)/cos(theta)sin(phi) + (cos(phi)sin(theta)sin(psi) - sin(phi)cos(psi))'
//  '<S22>'  : 'CJ_RFlySim/3DOutput/Vehile3DModel/Direction Cosine Matrix  to Quaternions1/Negative Trace/Maximum Value at DCM(2,2)/cos(theta)sin(psi) + (sin(phi)sin(theta)cos(psi) - cos(phi)sin(psi))'
//  '<S23>'  : 'CJ_RFlySim/3DOutput/Vehile3DModel/Direction Cosine Matrix  to Quaternions1/Negative Trace/Maximum Value at DCM(2,2)/if s~=0; s=0.5//s'
//  '<S24>'  : 'CJ_RFlySim/3DOutput/Vehile3DModel/Direction Cosine Matrix  to Quaternions1/Negative Trace/Maximum Value at DCM(2,2)/u(5) -(u(1)+u(9)) +1'
//  '<S25>'  : 'CJ_RFlySim/3DOutput/Vehile3DModel/Direction Cosine Matrix  to Quaternions1/Negative Trace/Maximum Value at DCM(3,3)/cos(phi)sin(theta)cos(psi) + sin(phi)sin(psi) -sin(theta)'
//  '<S26>'  : 'CJ_RFlySim/3DOutput/Vehile3DModel/Direction Cosine Matrix  to Quaternions1/Negative Trace/Maximum Value at DCM(3,3)/cos(theta)sin(phi) + (cos(phi)sin(theta)sin(psi) - sin(phi)cos(psi))'
//  '<S27>'  : 'CJ_RFlySim/3DOutput/Vehile3DModel/Direction Cosine Matrix  to Quaternions1/Negative Trace/Maximum Value at DCM(3,3)/cos(theta)sin(psi) - (sin(phi)sin(theta)cos(psi) - cos(phi)sin(psi))'
//  '<S28>'  : 'CJ_RFlySim/3DOutput/Vehile3DModel/Direction Cosine Matrix  to Quaternions1/Negative Trace/Maximum Value at DCM(3,3)/if s~=0; s=0.5//s'
//  '<S29>'  : 'CJ_RFlySim/3DOutput/Vehile3DModel/Direction Cosine Matrix  to Quaternions1/Negative Trace/Maximum Value at DCM(3,3)/u(9) -(u(1)+u(5)) +1'
//  '<S30>'  : 'CJ_RFlySim/3DOutput/Vehile3DModel/Direction Cosine Matrix  to Quaternions1/Positive Trace/cos(phi)sin(theta)cos(psi) + sin(phi)sin(psi) +sin(theta)'
//  '<S31>'  : 'CJ_RFlySim/3DOutput/Vehile3DModel/Direction Cosine Matrix  to Quaternions1/Positive Trace/cos(theta)sin(phi) - (cos(phi)sin(theta)sin(psi) - sin(phi)cos(psi))'
//  '<S32>'  : 'CJ_RFlySim/3DOutput/Vehile3DModel/Direction Cosine Matrix  to Quaternions1/Positive Trace/cos(theta)sin(psi) - (sin(phi)sin(theta)cos(psi) - cos(phi)sin(psi))'
//  '<S33>'  : 'CJ_RFlySim/3DOutput/Vehile3DModel/Direction Cosine Matrix  to Quaternions1/Validate DCM/If Warning//Error'
//  '<S34>'  : 'CJ_RFlySim/3DOutput/Vehile3DModel/Direction Cosine Matrix  to Quaternions1/Validate DCM/If Warning//Error/Else If Not Orthogonal'
//  '<S35>'  : 'CJ_RFlySim/3DOutput/Vehile3DModel/Direction Cosine Matrix  to Quaternions1/Validate DCM/If Warning//Error/Else No Action'
//  '<S36>'  : 'CJ_RFlySim/3DOutput/Vehile3DModel/Direction Cosine Matrix  to Quaternions1/Validate DCM/If Warning//Error/If Not Proper'
//  '<S37>'  : 'CJ_RFlySim/3DOutput/Vehile3DModel/Direction Cosine Matrix  to Quaternions1/Validate DCM/If Warning//Error/isNotOrthogonal'
//  '<S38>'  : 'CJ_RFlySim/3DOutput/Vehile3DModel/Direction Cosine Matrix  to Quaternions1/Validate DCM/If Warning//Error/isNotProper'
//  '<S39>'  : 'CJ_RFlySim/3DOutput/Vehile3DModel/Direction Cosine Matrix  to Quaternions1/Validate DCM/If Warning//Error/Else If Not Orthogonal/Error'
//  '<S40>'  : 'CJ_RFlySim/3DOutput/Vehile3DModel/Direction Cosine Matrix  to Quaternions1/Validate DCM/If Warning//Error/Else If Not Orthogonal/None'
//  '<S41>'  : 'CJ_RFlySim/3DOutput/Vehile3DModel/Direction Cosine Matrix  to Quaternions1/Validate DCM/If Warning//Error/Else If Not Orthogonal/Warning'
//  '<S42>'  : 'CJ_RFlySim/3DOutput/Vehile3DModel/Direction Cosine Matrix  to Quaternions1/Validate DCM/If Warning//Error/If Not Proper/Error'
//  '<S43>'  : 'CJ_RFlySim/3DOutput/Vehile3DModel/Direction Cosine Matrix  to Quaternions1/Validate DCM/If Warning//Error/If Not Proper/None'
//  '<S44>'  : 'CJ_RFlySim/3DOutput/Vehile3DModel/Direction Cosine Matrix  to Quaternions1/Validate DCM/If Warning//Error/If Not Proper/Warning'
//  '<S45>'  : 'CJ_RFlySim/3DOutput/Vehile3DModel/Direction Cosine Matrix  to Quaternions1/Validate DCM/If Warning//Error/isNotOrthogonal/transpose*dcm ~= eye(3)'
//  '<S46>'  : 'CJ_RFlySim/3DOutput/Vehile3DModel/Direction Cosine Matrix  to Quaternions1/Validate DCM/If Warning//Error/isNotProper/Determinant of 3x3 Matrix'
//  '<S47>'  : 'CJ_RFlySim/3DOutput/Vehile3DModel/Direction Cosine Matrix  to Quaternions1/Validate DCM/If Warning//Error/isNotProper/determinant does not equal 1'
//  '<S48>'  : 'CJ_RFlySim/Aerodynamic_CJ1/Equation of Motion'
//  '<S49>'  : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support'
//  '<S50>'  : 'CJ_RFlySim/Aerodynamic_CJ1/Subsystem'
//  '<S51>'  : 'CJ_RFlySim/Aerodynamic_CJ1/Subsystem15'
//  '<S52>'  : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model'
//  '<S53>'  : 'CJ_RFlySim/Aerodynamic_CJ1/Equation of Motion/Cross Product'
//  '<S54>'  : 'CJ_RFlySim/Aerodynamic_CJ1/Equation of Motion/Cross Product1'
//  '<S55>'  : 'CJ_RFlySim/Aerodynamic_CJ1/Equation of Motion/Cross Product3'
//  '<S56>'  : 'CJ_RFlySim/Aerodynamic_CJ1/Equation of Motion/MATLAB Function'
//  '<S57>'  : 'CJ_RFlySim/Aerodynamic_CJ1/Equation of Motion/Radians to Degrees'
//  '<S58>'  : 'CJ_RFlySim/Aerodynamic_CJ1/Equation of Motion/Radians to Degrees1'
//  '<S59>'  : 'CJ_RFlySim/Aerodynamic_CJ1/Equation of Motion/Radians to Degrees2'
//  '<S60>'  : 'CJ_RFlySim/Aerodynamic_CJ1/Equation of Motion/Radians to Degrees3'
//  '<S61>'  : 'CJ_RFlySim/Aerodynamic_CJ1/Equation of Motion/Radians to Degrees4'
//  '<S62>'  : 'CJ_RFlySim/Aerodynamic_CJ1/Equation of Motion/Radians to Degrees5'
//  '<S63>'  : 'CJ_RFlySim/Aerodynamic_CJ1/Equation of Motion/Radians to Degrees6'
//  '<S64>'  : 'CJ_RFlySim/Aerodynamic_CJ1/Equation of Motion/Rotation Angles to Direction Cosine Matrix'
//  '<S65>'  : 'CJ_RFlySim/Aerodynamic_CJ1/Equation of Motion/Subsystem6'
//  '<S66>'  : 'CJ_RFlySim/Aerodynamic_CJ1/Equation of Motion/Subsystem7'
//  '<S67>'  : 'CJ_RFlySim/Aerodynamic_CJ1/Equation of Motion/Subsystem8'
//  '<S68>'  : 'CJ_RFlySim/Aerodynamic_CJ1/Equation of Motion/Variant Subsystem'
//  '<S69>'  : 'CJ_RFlySim/Aerodynamic_CJ1/Equation of Motion/WGS84 Gravity Model 1'
//  '<S70>'  : 'CJ_RFlySim/Aerodynamic_CJ1/Equation of Motion/Rotation Angles to Direction Cosine Matrix/Create 3x3 Matrix'
//  '<S71>'  : 'CJ_RFlySim/Aerodynamic_CJ1/Equation of Motion/Variant Subsystem/Quat_Simulation'
//  '<S72>'  : 'CJ_RFlySim/Aerodynamic_CJ1/Equation of Motion/Variant Subsystem/Quat_Simulation/MATLAB Function1'
//  '<S73>'  : 'CJ_RFlySim/Aerodynamic_CJ1/Equation of Motion/Variant Subsystem/Quat_Simulation/MATLAB Function2'
//  '<S74>'  : 'CJ_RFlySim/Aerodynamic_CJ1/Equation of Motion/Variant Subsystem/Quat_Simulation/MATLAB Function3'
//  '<S75>'  : 'CJ_RFlySim/Aerodynamic_CJ1/Equation of Motion/WGS84 Gravity Model 1/Acceleration Conversion'
//  '<S76>'  : 'CJ_RFlySim/Aerodynamic_CJ1/Equation of Motion/WGS84 Gravity Model 1/Angle Conversion'
//  '<S77>'  : 'CJ_RFlySim/Aerodynamic_CJ1/Equation of Motion/WGS84 Gravity Model 1/Length Conversion'
//  '<S78>'  : 'CJ_RFlySim/Aerodynamic_CJ1/Equation of Motion/WGS84 Gravity Model 1/Velocity Conversion2'
//  '<S79>'  : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions'
//  '<S80>'  : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions1'
//  '<S81>'  : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Euler to DCM'
//  '<S82>'  : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/MATLAB Function'
//  '<S83>'  : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Quaternion Inverse'
//  '<S84>'  : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Quaternion Multiplication'
//  '<S85>'  : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Subsystem'
//  '<S86>'  : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions/Negative Trace'
//  '<S87>'  : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions/Positive Trace'
//  '<S88>'  : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions/Validate DCM'
//  '<S89>'  : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions/trace(DCM)'
//  '<S90>'  : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions/Negative Trace/Maximum Value at DCM(1,1)'
//  '<S91>'  : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions/Negative Trace/Maximum Value at DCM(2,2)'
//  '<S92>'  : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions/Negative Trace/Maximum Value at DCM(3,3)'
//  '<S93>'  : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions/Negative Trace/diag(DCM)'
//  '<S94>'  : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions/Negative Trace/Maximum Value at DCM(1,1)/cos(phi)sin(theta)cos(psi) + sin(phi)sin(psi) -sin(theta)'
//  '<S95>'  : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions/Negative Trace/Maximum Value at DCM(1,1)/cos(theta)sin(phi) - (cos(phi)sin(theta)sin(psi) - sin(phi)cos(psi))'
//  '<S96>'  : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions/Negative Trace/Maximum Value at DCM(1,1)/cos(theta)sin(psi) + (sin(phi)sin(theta)cos(psi) - cos(phi)sin(psi))'
//  '<S97>'  : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions/Negative Trace/Maximum Value at DCM(1,1)/if s~=0; s=0.5//s'
//  '<S98>'  : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions/Negative Trace/Maximum Value at DCM(1,1)/u(1) -(u(5)+u(9)) +1'
//  '<S99>'  : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions/Negative Trace/Maximum Value at DCM(2,2)/cos(phi)sin(theta)cos(psi) + sin(phi)sin(psi) +sin(theta)'
//  '<S100>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions/Negative Trace/Maximum Value at DCM(2,2)/cos(theta)sin(phi) + (cos(phi)sin(theta)sin(psi) - sin(phi)cos(psi))'
//  '<S101>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions/Negative Trace/Maximum Value at DCM(2,2)/cos(theta)sin(psi) + (sin(phi)sin(theta)cos(psi) - cos(phi)sin(psi))'
//  '<S102>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions/Negative Trace/Maximum Value at DCM(2,2)/if s~=0; s=0.5//s'
//  '<S103>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions/Negative Trace/Maximum Value at DCM(2,2)/u(5) -(u(1)+u(9)) +1'
//  '<S104>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions/Negative Trace/Maximum Value at DCM(3,3)/cos(phi)sin(theta)cos(psi) + sin(phi)sin(psi) -sin(theta)'
//  '<S105>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions/Negative Trace/Maximum Value at DCM(3,3)/cos(theta)sin(phi) + (cos(phi)sin(theta)sin(psi) - sin(phi)cos(psi))'
//  '<S106>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions/Negative Trace/Maximum Value at DCM(3,3)/cos(theta)sin(psi) - (sin(phi)sin(theta)cos(psi) - cos(phi)sin(psi))'
//  '<S107>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions/Negative Trace/Maximum Value at DCM(3,3)/if s~=0; s=0.5//s'
//  '<S108>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions/Negative Trace/Maximum Value at DCM(3,3)/u(9) -(u(1)+u(5)) +1'
//  '<S109>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions/Positive Trace/cos(phi)sin(theta)cos(psi) + sin(phi)sin(psi) +sin(theta)'
//  '<S110>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions/Positive Trace/cos(theta)sin(phi) - (cos(phi)sin(theta)sin(psi) - sin(phi)cos(psi))'
//  '<S111>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions/Positive Trace/cos(theta)sin(psi) - (sin(phi)sin(theta)cos(psi) - cos(phi)sin(psi))'
//  '<S112>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions/Validate DCM/If Warning//Error'
//  '<S113>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions/Validate DCM/If Warning//Error/Else If Not Orthogonal'
//  '<S114>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions/Validate DCM/If Warning//Error/Else No Action'
//  '<S115>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions/Validate DCM/If Warning//Error/If Not Proper'
//  '<S116>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions/Validate DCM/If Warning//Error/isNotOrthogonal'
//  '<S117>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions/Validate DCM/If Warning//Error/isNotProper'
//  '<S118>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions/Validate DCM/If Warning//Error/Else If Not Orthogonal/Error'
//  '<S119>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions/Validate DCM/If Warning//Error/Else If Not Orthogonal/None'
//  '<S120>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions/Validate DCM/If Warning//Error/Else If Not Orthogonal/Warning'
//  '<S121>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions/Validate DCM/If Warning//Error/If Not Proper/Error'
//  '<S122>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions/Validate DCM/If Warning//Error/If Not Proper/None'
//  '<S123>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions/Validate DCM/If Warning//Error/If Not Proper/Warning'
//  '<S124>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions/Validate DCM/If Warning//Error/isNotOrthogonal/transpose*dcm ~= eye(3)'
//  '<S125>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions/Validate DCM/If Warning//Error/isNotProper/Determinant of 3x3 Matrix'
//  '<S126>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions/Validate DCM/If Warning//Error/isNotProper/determinant does not equal 1'
//  '<S127>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions1/Negative Trace'
//  '<S128>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions1/Positive Trace'
//  '<S129>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions1/Validate DCM'
//  '<S130>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions1/trace(DCM)'
//  '<S131>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions1/Negative Trace/Maximum Value at DCM(1,1)'
//  '<S132>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions1/Negative Trace/Maximum Value at DCM(2,2)'
//  '<S133>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions1/Negative Trace/Maximum Value at DCM(3,3)'
//  '<S134>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions1/Negative Trace/diag(DCM)'
//  '<S135>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions1/Negative Trace/Maximum Value at DCM(1,1)/cos(phi)sin(theta)cos(psi) + sin(phi)sin(psi) -sin(theta)'
//  '<S136>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions1/Negative Trace/Maximum Value at DCM(1,1)/cos(theta)sin(phi) - (cos(phi)sin(theta)sin(psi) - sin(phi)cos(psi))'
//  '<S137>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions1/Negative Trace/Maximum Value at DCM(1,1)/cos(theta)sin(psi) + (sin(phi)sin(theta)cos(psi) - cos(phi)sin(psi))'
//  '<S138>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions1/Negative Trace/Maximum Value at DCM(1,1)/if s~=0; s=0.5//s'
//  '<S139>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions1/Negative Trace/Maximum Value at DCM(1,1)/u(1) -(u(5)+u(9)) +1'
//  '<S140>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions1/Negative Trace/Maximum Value at DCM(2,2)/cos(phi)sin(theta)cos(psi) + sin(phi)sin(psi) +sin(theta)'
//  '<S141>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions1/Negative Trace/Maximum Value at DCM(2,2)/cos(theta)sin(phi) + (cos(phi)sin(theta)sin(psi) - sin(phi)cos(psi))'
//  '<S142>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions1/Negative Trace/Maximum Value at DCM(2,2)/cos(theta)sin(psi) + (sin(phi)sin(theta)cos(psi) - cos(phi)sin(psi))'
//  '<S143>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions1/Negative Trace/Maximum Value at DCM(2,2)/if s~=0; s=0.5//s'
//  '<S144>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions1/Negative Trace/Maximum Value at DCM(2,2)/u(5) -(u(1)+u(9)) +1'
//  '<S145>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions1/Negative Trace/Maximum Value at DCM(3,3)/cos(phi)sin(theta)cos(psi) + sin(phi)sin(psi) -sin(theta)'
//  '<S146>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions1/Negative Trace/Maximum Value at DCM(3,3)/cos(theta)sin(phi) + (cos(phi)sin(theta)sin(psi) - sin(phi)cos(psi))'
//  '<S147>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions1/Negative Trace/Maximum Value at DCM(3,3)/cos(theta)sin(psi) - (sin(phi)sin(theta)cos(psi) - cos(phi)sin(psi))'
//  '<S148>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions1/Negative Trace/Maximum Value at DCM(3,3)/if s~=0; s=0.5//s'
//  '<S149>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions1/Negative Trace/Maximum Value at DCM(3,3)/u(9) -(u(1)+u(5)) +1'
//  '<S150>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions1/Positive Trace/cos(phi)sin(theta)cos(psi) + sin(phi)sin(psi) +sin(theta)'
//  '<S151>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions1/Positive Trace/cos(theta)sin(phi) - (cos(phi)sin(theta)sin(psi) - sin(phi)cos(psi))'
//  '<S152>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions1/Positive Trace/cos(theta)sin(psi) - (sin(phi)sin(theta)cos(psi) - cos(phi)sin(psi))'
//  '<S153>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions1/Validate DCM/If Warning//Error'
//  '<S154>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions1/Validate DCM/If Warning//Error/Else If Not Orthogonal'
//  '<S155>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions1/Validate DCM/If Warning//Error/Else No Action'
//  '<S156>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions1/Validate DCM/If Warning//Error/If Not Proper'
//  '<S157>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions1/Validate DCM/If Warning//Error/isNotOrthogonal'
//  '<S158>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions1/Validate DCM/If Warning//Error/isNotProper'
//  '<S159>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions1/Validate DCM/If Warning//Error/Else If Not Orthogonal/Error'
//  '<S160>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions1/Validate DCM/If Warning//Error/Else If Not Orthogonal/None'
//  '<S161>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions1/Validate DCM/If Warning//Error/Else If Not Orthogonal/Warning'
//  '<S162>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions1/Validate DCM/If Warning//Error/If Not Proper/Error'
//  '<S163>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions1/Validate DCM/If Warning//Error/If Not Proper/None'
//  '<S164>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions1/Validate DCM/If Warning//Error/If Not Proper/Warning'
//  '<S165>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions1/Validate DCM/If Warning//Error/isNotOrthogonal/transpose*dcm ~= eye(3)'
//  '<S166>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions1/Validate DCM/If Warning//Error/isNotProper/Determinant of 3x3 Matrix'
//  '<S167>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Direction Cosine Matrix  to Quaternions1/Validate DCM/If Warning//Error/isNotProper/determinant does not equal 1'
//  '<S168>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Euler to DCM/A11'
//  '<S169>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Euler to DCM/A12'
//  '<S170>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Euler to DCM/A13'
//  '<S171>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Euler to DCM/A21'
//  '<S172>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Euler to DCM/A22'
//  '<S173>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Euler to DCM/A23'
//  '<S174>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Euler to DCM/A31'
//  '<S175>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Euler to DCM/A32'
//  '<S176>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Euler to DCM/A33'
//  '<S177>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Euler to DCM/Create Transformation Matrix'
//  '<S178>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Quaternion Inverse/Quaternion Conjugate'
//  '<S179>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Quaternion Inverse/Quaternion Norm'
//  '<S180>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Quaternion Multiplication/q0'
//  '<S181>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Quaternion Multiplication/q1'
//  '<S182>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Quaternion Multiplication/q2'
//  '<S183>' : 'CJ_RFlySim/Aerodynamic_CJ1/Ground Support/Quaternion Multiplication/q3'
//  '<S184>' : 'CJ_RFlySim/Aerodynamic_CJ1/Subsystem/MATLAB Function'
//  '<S185>' : 'CJ_RFlySim/Aerodynamic_CJ1/Subsystem/MATLAB Function1'
//  '<S186>' : 'CJ_RFlySim/Aerodynamic_CJ1/Subsystem/MATLAB Function2'
//  '<S187>' : 'CJ_RFlySim/Aerodynamic_CJ1/Subsystem/MATLAB Function3'
//  '<S188>' : 'CJ_RFlySim/Aerodynamic_CJ1/Subsystem/Motor Model'
//  '<S189>' : 'CJ_RFlySim/Aerodynamic_CJ1/Subsystem/Motor Model1'
//  '<S190>' : 'CJ_RFlySim/Aerodynamic_CJ1/Subsystem/Motor Model2'
//  '<S191>' : 'CJ_RFlySim/Aerodynamic_CJ1/Subsystem/Motor Model3'
//  '<S192>' : 'CJ_RFlySim/Aerodynamic_CJ1/Subsystem/Motor Model/Cold Start & Closed-loop Sync'
//  '<S193>' : 'CJ_RFlySim/Aerodynamic_CJ1/Subsystem/Motor Model/MotorDynamics'
//  '<S194>' : 'CJ_RFlySim/Aerodynamic_CJ1/Subsystem/Motor Model/SteadyMap'
//  '<S195>' : 'CJ_RFlySim/Aerodynamic_CJ1/Subsystem/Motor Model/MotorDynamics/DriverResponse'
//  '<S196>' : 'CJ_RFlySim/Aerodynamic_CJ1/Subsystem/Motor Model/MotorDynamics/RotorResponse'
//  '<S197>' : 'CJ_RFlySim/Aerodynamic_CJ1/Subsystem/Motor Model/SteadyMap/VoltageCorrection'
//  '<S198>' : 'CJ_RFlySim/Aerodynamic_CJ1/Subsystem/Motor Model1/Cold Start & Closed-loop Sync'
//  '<S199>' : 'CJ_RFlySim/Aerodynamic_CJ1/Subsystem/Motor Model1/MotorDynamics'
//  '<S200>' : 'CJ_RFlySim/Aerodynamic_CJ1/Subsystem/Motor Model1/SteadyMap'
//  '<S201>' : 'CJ_RFlySim/Aerodynamic_CJ1/Subsystem/Motor Model1/MotorDynamics/DriverResponse'
//  '<S202>' : 'CJ_RFlySim/Aerodynamic_CJ1/Subsystem/Motor Model1/MotorDynamics/RotorResponse'
//  '<S203>' : 'CJ_RFlySim/Aerodynamic_CJ1/Subsystem/Motor Model1/SteadyMap/VoltageCorrection'
//  '<S204>' : 'CJ_RFlySim/Aerodynamic_CJ1/Subsystem/Motor Model2/Cold Start & Closed-loop Sync'
//  '<S205>' : 'CJ_RFlySim/Aerodynamic_CJ1/Subsystem/Motor Model2/MotorDynamics'
//  '<S206>' : 'CJ_RFlySim/Aerodynamic_CJ1/Subsystem/Motor Model2/SteadyMap'
//  '<S207>' : 'CJ_RFlySim/Aerodynamic_CJ1/Subsystem/Motor Model2/MotorDynamics/DriverResponse'
//  '<S208>' : 'CJ_RFlySim/Aerodynamic_CJ1/Subsystem/Motor Model2/MotorDynamics/RotorResponse'
//  '<S209>' : 'CJ_RFlySim/Aerodynamic_CJ1/Subsystem/Motor Model2/SteadyMap/VoltageCorrection'
//  '<S210>' : 'CJ_RFlySim/Aerodynamic_CJ1/Subsystem/Motor Model3/Cold Start & Closed-loop Sync'
//  '<S211>' : 'CJ_RFlySim/Aerodynamic_CJ1/Subsystem/Motor Model3/MotorDynamics'
//  '<S212>' : 'CJ_RFlySim/Aerodynamic_CJ1/Subsystem/Motor Model3/SteadyMap'
//  '<S213>' : 'CJ_RFlySim/Aerodynamic_CJ1/Subsystem/Motor Model3/MotorDynamics/DriverResponse'
//  '<S214>' : 'CJ_RFlySim/Aerodynamic_CJ1/Subsystem/Motor Model3/MotorDynamics/RotorResponse'
//  '<S215>' : 'CJ_RFlySim/Aerodynamic_CJ1/Subsystem/Motor Model3/SteadyMap/VoltageCorrection'
//  '<S216>' : 'CJ_RFlySim/Aerodynamic_CJ1/Subsystem15/Atmosphere'
//  '<S217>' : 'CJ_RFlySim/Aerodynamic_CJ1/Subsystem15/Atmosphere/Density Conversion'
//  '<S218>' : 'CJ_RFlySim/Aerodynamic_CJ1/Subsystem15/Atmosphere/Length Conversion'
//  '<S219>' : 'CJ_RFlySim/Aerodynamic_CJ1/Subsystem15/Atmosphere/Pressure Conversion'
//  '<S220>' : 'CJ_RFlySim/Aerodynamic_CJ1/Subsystem15/Atmosphere/Temperature Conversion'
//  '<S221>' : 'CJ_RFlySim/Aerodynamic_CJ1/Subsystem15/Atmosphere/Velocity Conversion'
//  '<S222>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Aircraft body'
//  '<S223>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop'
//  '<S224>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Aircraft body/CD cal'
//  '<S225>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Aircraft body/CL cal'
//  '<S226>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Aircraft body/CY cal'
//  '<S227>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Aircraft body/Cl cal'
//  '<S228>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Aircraft body/Cm cal'
//  '<S229>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Aircraft body/Cn cal'
//  '<S230>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Aircraft body/Subsystem'
//  '<S231>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Aircraft body/Subsystem11'
//  '<S232>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Aircraft body/Subsystem12'
//  '<S233>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Aircraft body/Subsystem13'
//  '<S234>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Aircraft body/Subsystem2'
//  '<S235>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Aircraft body/Subsystem6'
//  '<S236>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Aircraft body/Subsystem8'
//  '<S237>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Aircraft body/Subsystem9'
//  '<S238>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Aircraft body/Vehicle element'
//  '<S239>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Aircraft body/Subsystem/ '
//  '<S240>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Aircraft body/Subsystem11/ '
//  '<S241>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Aircraft body/Subsystem12/Cross Product'
//  '<S242>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Aircraft body/Subsystem12/Degrees to Radians'
//  '<S243>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Aircraft body/Subsystem12/Radians to Degrees1'
//  '<S244>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Aircraft body/Subsystem12/Radians to Degrees2'
//  '<S245>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Aircraft body/Subsystem12/Rotation Angles to Direction Cosine Matrix'
//  '<S246>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Aircraft body/Subsystem12/Subsystem6'
//  '<S247>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Aircraft body/Subsystem12/Subsystem7'
//  '<S248>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Aircraft body/Subsystem12/Subsystem8'
//  '<S249>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Aircraft body/Subsystem12/Rotation Angles to Direction Cosine Matrix/Create 3x3 Matrix'
//  '<S250>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Aircraft body/Subsystem13/ '
//  '<S251>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Aircraft body/Subsystem2/Degrees to Radians'
//  '<S252>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Aircraft body/Subsystem2/Direction Cosine Matrix Body to Wind'
//  '<S253>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Aircraft body/Subsystem2/Direction Cosine Matrix Body to Wind/A11'
//  '<S254>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Aircraft body/Subsystem2/Direction Cosine Matrix Body to Wind/A12'
//  '<S255>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Aircraft body/Subsystem2/Direction Cosine Matrix Body to Wind/A13'
//  '<S256>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Aircraft body/Subsystem2/Direction Cosine Matrix Body to Wind/A21'
//  '<S257>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Aircraft body/Subsystem2/Direction Cosine Matrix Body to Wind/A22'
//  '<S258>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Aircraft body/Subsystem2/Direction Cosine Matrix Body to Wind/A23'
//  '<S259>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Aircraft body/Subsystem2/Direction Cosine Matrix Body to Wind/A31'
//  '<S260>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Aircraft body/Subsystem2/Direction Cosine Matrix Body to Wind/A32'
//  '<S261>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Aircraft body/Subsystem2/Direction Cosine Matrix Body to Wind/A33'
//  '<S262>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Aircraft body/Subsystem2/Direction Cosine Matrix Body to Wind/Create Transformation Matrix'
//  '<S263>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Aircraft body/Subsystem6/ '
//  '<S264>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Aircraft body/Subsystem8/ '
//  '<S265>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Aircraft body/Subsystem9/ '
//  '<S266>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Aircraft body/Vehicle element/Cross Product'
//  '<S267>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Aircraft body/Vehicle element/Degrees to Radians'
//  '<S268>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Aircraft body/Vehicle element/Degrees to Radians1'
//  '<S269>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Aircraft body/Vehicle element/Degrees to Radians2'
//  '<S270>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Aircraft body/Vehicle element/Direction Cosine Matrix Body to Wind1'
//  '<S271>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Aircraft body/Vehicle element/Rotation Angles to Direction Cosine Matrix'
//  '<S272>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Aircraft body/Vehicle element/Direction Cosine Matrix Body to Wind1/A11'
//  '<S273>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Aircraft body/Vehicle element/Direction Cosine Matrix Body to Wind1/A12'
//  '<S274>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Aircraft body/Vehicle element/Direction Cosine Matrix Body to Wind1/A13'
//  '<S275>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Aircraft body/Vehicle element/Direction Cosine Matrix Body to Wind1/A21'
//  '<S276>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Aircraft body/Vehicle element/Direction Cosine Matrix Body to Wind1/A22'
//  '<S277>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Aircraft body/Vehicle element/Direction Cosine Matrix Body to Wind1/A23'
//  '<S278>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Aircraft body/Vehicle element/Direction Cosine Matrix Body to Wind1/A31'
//  '<S279>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Aircraft body/Vehicle element/Direction Cosine Matrix Body to Wind1/A32'
//  '<S280>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Aircraft body/Vehicle element/Direction Cosine Matrix Body to Wind1/A33'
//  '<S281>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Aircraft body/Vehicle element/Direction Cosine Matrix Body to Wind1/Create Transformation Matrix'
//  '<S282>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Aircraft body/Vehicle element/Rotation Angles to Direction Cosine Matrix/Create 3x3 Matrix'
//  '<S283>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop1'
//  '<S284>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop2'
//  '<S285>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop3'
//  '<S286>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop4'
//  '<S287>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop1/Compare To Constant'
//  '<S288>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop1/Degrees to Radians'
//  '<S289>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop1/Motor'
//  '<S290>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop1/Subsystem'
//  '<S291>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop1/Subsystem1'
//  '<S292>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop1/Subsystem12'
//  '<S293>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop1/Subsystem17'
//  '<S294>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop1/Subsystem18'
//  '<S295>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop1/Subsystem2'
//  '<S296>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop1/Subsystem3'
//  '<S297>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop1/Motor/Cross Product'
//  '<S298>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop1/Motor/Degrees to Radians2'
//  '<S299>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop1/Motor/Rotation Angles to Direction Cosine Matrix'
//  '<S300>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop1/Motor/Rotation Angles to Direction Cosine Matrix/Create 3x3 Matrix'
//  '<S301>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop1/Subsystem12/Cross Product'
//  '<S302>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop1/Subsystem12/Degrees to Radians'
//  '<S303>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop1/Subsystem12/Radians to Degrees1'
//  '<S304>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop1/Subsystem12/Radians to Degrees2'
//  '<S305>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop1/Subsystem12/Rotation Angles to Direction Cosine Matrix'
//  '<S306>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop1/Subsystem12/Subsystem6'
//  '<S307>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop1/Subsystem12/Subsystem7'
//  '<S308>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop1/Subsystem12/Subsystem8'
//  '<S309>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop1/Subsystem12/Rotation Angles to Direction Cosine Matrix/Create 3x3 Matrix'
//  '<S310>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop2/Compare To Constant'
//  '<S311>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop2/Degrees to Radians'
//  '<S312>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop2/Motor'
//  '<S313>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop2/Subsystem'
//  '<S314>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop2/Subsystem1'
//  '<S315>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop2/Subsystem12'
//  '<S316>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop2/Subsystem17'
//  '<S317>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop2/Subsystem18'
//  '<S318>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop2/Subsystem2'
//  '<S319>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop2/Subsystem3'
//  '<S320>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop2/Motor/Cross Product'
//  '<S321>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop2/Motor/Degrees to Radians2'
//  '<S322>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop2/Motor/Rotation Angles to Direction Cosine Matrix'
//  '<S323>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop2/Motor/Rotation Angles to Direction Cosine Matrix/Create 3x3 Matrix'
//  '<S324>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop2/Subsystem12/Cross Product'
//  '<S325>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop2/Subsystem12/Degrees to Radians'
//  '<S326>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop2/Subsystem12/Radians to Degrees1'
//  '<S327>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop2/Subsystem12/Radians to Degrees2'
//  '<S328>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop2/Subsystem12/Rotation Angles to Direction Cosine Matrix'
//  '<S329>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop2/Subsystem12/Subsystem6'
//  '<S330>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop2/Subsystem12/Subsystem7'
//  '<S331>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop2/Subsystem12/Subsystem8'
//  '<S332>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop2/Subsystem12/Rotation Angles to Direction Cosine Matrix/Create 3x3 Matrix'
//  '<S333>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop3/Compare To Constant'
//  '<S334>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop3/Degrees to Radians'
//  '<S335>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop3/Motor'
//  '<S336>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop3/Subsystem'
//  '<S337>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop3/Subsystem1'
//  '<S338>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop3/Subsystem12'
//  '<S339>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop3/Subsystem17'
//  '<S340>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop3/Subsystem18'
//  '<S341>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop3/Subsystem2'
//  '<S342>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop3/Subsystem3'
//  '<S343>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop3/Motor/Cross Product'
//  '<S344>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop3/Motor/Degrees to Radians2'
//  '<S345>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop3/Motor/Rotation Angles to Direction Cosine Matrix'
//  '<S346>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop3/Motor/Rotation Angles to Direction Cosine Matrix/Create 3x3 Matrix'
//  '<S347>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop3/Subsystem12/Cross Product'
//  '<S348>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop3/Subsystem12/Degrees to Radians'
//  '<S349>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop3/Subsystem12/Radians to Degrees1'
//  '<S350>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop3/Subsystem12/Radians to Degrees2'
//  '<S351>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop3/Subsystem12/Rotation Angles to Direction Cosine Matrix'
//  '<S352>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop3/Subsystem12/Subsystem6'
//  '<S353>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop3/Subsystem12/Subsystem7'
//  '<S354>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop3/Subsystem12/Subsystem8'
//  '<S355>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop3/Subsystem12/Rotation Angles to Direction Cosine Matrix/Create 3x3 Matrix'
//  '<S356>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop4/Compare To Constant'
//  '<S357>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop4/Degrees to Radians'
//  '<S358>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop4/Motor'
//  '<S359>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop4/Subsystem'
//  '<S360>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop4/Subsystem1'
//  '<S361>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop4/Subsystem12'
//  '<S362>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop4/Subsystem17'
//  '<S363>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop4/Subsystem18'
//  '<S364>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop4/Subsystem2'
//  '<S365>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop4/Subsystem3'
//  '<S366>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop4/Motor/Cross Product'
//  '<S367>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop4/Motor/Degrees to Radians2'
//  '<S368>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop4/Motor/Rotation Angles to Direction Cosine Matrix'
//  '<S369>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop4/Motor/Rotation Angles to Direction Cosine Matrix/Create 3x3 Matrix'
//  '<S370>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop4/Subsystem12/Cross Product'
//  '<S371>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop4/Subsystem12/Degrees to Radians'
//  '<S372>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop4/Subsystem12/Radians to Degrees1'
//  '<S373>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop4/Subsystem12/Radians to Degrees2'
//  '<S374>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop4/Subsystem12/Rotation Angles to Direction Cosine Matrix'
//  '<S375>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop4/Subsystem12/Subsystem6'
//  '<S376>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop4/Subsystem12/Subsystem7'
//  '<S377>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop4/Subsystem12/Subsystem8'
//  '<S378>' : 'CJ_RFlySim/Aerodynamic_CJ1/Vehicle Model/Prop/Prop4/Subsystem12/Rotation Angles to Direction Cosine Matrix/Create 3x3 Matrix'
//  '<S379>' : 'CJ_RFlySim/SensorOutput/HILGPSModel'
//  '<S380>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel'
//  '<S381>' : 'CJ_RFlySim/SensorOutput/HILGPSModel/GyroNoiseSwitch1'
//  '<S382>' : 'CJ_RFlySim/SensorOutput/HILGPSModel/NoiseFilter1'
//  '<S383>' : 'CJ_RFlySim/SensorOutput/HILGPSModel/Subsystem'
//  '<S384>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/Dynamic Pressure'
//  '<S385>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/GyroNoiseSwitch0'
//  '<S386>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/GyroNoiseSwitch1'
//  '<S387>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/GyroNoiseSwitch2'
//  '<S388>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/GyroNoiseSwitch3'
//  '<S389>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/GyroNoiseSwitch4'
//  '<S390>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/ISA Atmosphere Model'
//  '<S391>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/Temperature Conversion'
//  '<S392>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/Three-axis Inertial Measurement Unit3'
//  '<S393>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015'
//  '<S394>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/Dynamic Pressure/dot'
//  '<S395>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/ISA Atmosphere Model/Density Subsystem'
//  '<S396>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/ISA Atmosphere Model/DynVisc Subsystem'
//  '<S397>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/ISA Atmosphere Model/Height Subsystem'
//  '<S398>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/ISA Atmosphere Model/KineVisc Subsystem'
//  '<S399>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/ISA Atmosphere Model/Modelling'
//  '<S400>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/ISA Atmosphere Model/Pressure Subsystem'
//  '<S401>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/ISA Atmosphere Model/Speed Subsystem'
//  '<S402>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/ISA Atmosphere Model/Temperature Subsystem'
//  '<S403>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/Three-axis Inertial Measurement Unit3/Acceleration Conversion'
//  '<S404>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/Three-axis Inertial Measurement Unit3/Three-axis Accelerometer'
//  '<S405>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/Three-axis Inertial Measurement Unit3/Three-axis Gyroscope'
//  '<S406>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/Three-axis Inertial Measurement Unit3/Three-axis Accelerometer/Dynamics'
//  '<S407>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/Three-axis Inertial Measurement Unit3/Three-axis Accelerometer/w x (w x d)'
//  '<S408>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/Three-axis Inertial Measurement Unit3/Three-axis Accelerometer/wdot x d'
//  '<S409>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/Three-axis Inertial Measurement Unit3/Three-axis Accelerometer/Dynamics/No Dynamics'
//  '<S410>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/Three-axis Inertial Measurement Unit3/Three-axis Accelerometer/Dynamics/Second-order Dynamics'
//  '<S411>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/Three-axis Inertial Measurement Unit3/Three-axis Accelerometer/w x (w x d)/w x (w x d)'
//  '<S412>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/Three-axis Inertial Measurement Unit3/Three-axis Accelerometer/w x (w x d)/w x d'
//  '<S413>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/Three-axis Inertial Measurement Unit3/Three-axis Accelerometer/w x (w x d)/w x (w x d)/Subsystem'
//  '<S414>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/Three-axis Inertial Measurement Unit3/Three-axis Accelerometer/w x (w x d)/w x (w x d)/Subsystem1'
//  '<S415>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/Three-axis Inertial Measurement Unit3/Three-axis Accelerometer/w x (w x d)/w x d/Subsystem'
//  '<S416>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/Three-axis Inertial Measurement Unit3/Three-axis Accelerometer/w x (w x d)/w x d/Subsystem1'
//  '<S417>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/Three-axis Inertial Measurement Unit3/Three-axis Accelerometer/wdot x d/Subsystem'
//  '<S418>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/Three-axis Inertial Measurement Unit3/Three-axis Accelerometer/wdot x d/Subsystem1'
//  '<S419>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/Three-axis Inertial Measurement Unit3/Three-axis Gyroscope/Dynamics'
//  '<S420>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/Three-axis Inertial Measurement Unit3/Three-axis Gyroscope/Dynamics/No Dynamics'
//  '<S421>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/Three-axis Inertial Measurement Unit3/Three-axis Gyroscope/Dynamics/Second-order Dynamics'
//  '<S422>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/Check Altitude'
//  '<S423>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/Check Latitude'
//  '<S424>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/Check Longitude'
//  '<S425>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/Compute x,y,z, and h components of magnetic field'
//  '<S426>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/Is time within model limits'
//  '<S427>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/LatLong wrap'
//  '<S428>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/Length Conversion'
//  '<S429>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/MagField Conversion'
//  '<S430>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/MagField Conversion1'
//  '<S431>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/geomag'
//  '<S432>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/Compute x,y,z, and h components of magnetic field/Angle Conversion'
//  '<S433>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/LatLong wrap/Latitude Wrap 90'
//  '<S434>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/LatLong wrap/Wrap Longitude'
//  '<S435>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/LatLong wrap/Latitude Wrap 90/Compare To Constant'
//  '<S436>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/LatLong wrap/Latitude Wrap 90/Sign1 Or Zero'
//  '<S437>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/LatLong wrap/Latitude Wrap 90/Wrap Angle 180'
//  '<S438>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/LatLong wrap/Latitude Wrap 90/Sign1 Or Zero/If Action Subsystem'
//  '<S439>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/LatLong wrap/Latitude Wrap 90/Sign1 Or Zero/If Action Subsystem1'
//  '<S440>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/LatLong wrap/Latitude Wrap 90/Wrap Angle 180/Compare To Constant'
//  '<S441>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/LatLong wrap/Wrap Longitude/Compare To Constant'
//  '<S442>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/geomag/Compute magnetic vector in spherical coordinates'
//  '<S443>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/geomag/Convert from geodetic to  spherical coordinates'
//  '<S444>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/geomag/Convert from geodetic to  spherical coordinates '
//  '<S445>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/geomag/Get Cosine and Sine  of Latitude and Longitude'
//  '<S446>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/geomag/Has altitude or latitude changed'
//  '<S447>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/geomag/Has longitude changed '
//  '<S448>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/geomag/Has time changed'
//  '<S449>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/geomag/Rotate magnetic vector components  to geodetic from spherical and  compute declination, inclination  and total intensity'
//  '<S450>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/geomag/Compute magnetic vector in spherical coordinates/For Iterator Subsystem'
//  '<S451>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/geomag/Compute magnetic vector in spherical coordinates/For Iterator Subsystem/Accumulate terms of the  spherical harmonic expansion'
//  '<S452>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/geomag/Compute magnetic vector in spherical coordinates/For Iterator Subsystem/Compute unnormalized associated  legendre polynomials and  derivatives via recursion relations'
//  '<S453>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/geomag/Compute magnetic vector in spherical coordinates/For Iterator Subsystem/Time adjust the gauss coefficients'
//  '<S454>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/geomag/Compute magnetic vector in spherical coordinates/For Iterator Subsystem/Accumulate terms of the  spherical harmonic expansion/Special case - North//South Geographic Pole'
//  '<S455>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/geomag/Compute magnetic vector in spherical coordinates/For Iterator Subsystem/Accumulate terms of the  spherical harmonic expansion/calculate  index'
//  '<S456>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/geomag/Compute magnetic vector in spherical coordinates/For Iterator Subsystem/Accumulate terms of the  spherical harmonic expansion/calculate temp values'
//  '<S457>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/geomag/Compute magnetic vector in spherical coordinates/For Iterator Subsystem/Accumulate terms of the  spherical harmonic expansion/special case'
//  '<S458>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/geomag/Compute magnetic vector in spherical coordinates/For Iterator Subsystem/Accumulate terms of the  spherical harmonic expansion/Special case - North//South Geographic Pole/If Action Subsystem1'
//  '<S459>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/geomag/Compute magnetic vector in spherical coordinates/For Iterator Subsystem/Accumulate terms of the  spherical harmonic expansion/Special case - North//South Geographic Pole/If Action Subsystem2'
//  '<S460>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/geomag/Compute magnetic vector in spherical coordinates/For Iterator Subsystem/Accumulate terms of the  spherical harmonic expansion/Special case - North//South Geographic Pole/If Action Subsystem2/calculate  indices'
//  '<S461>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/geomag/Compute magnetic vector in spherical coordinates/For Iterator Subsystem/Accumulate terms of the  spherical harmonic expansion/Special case - North//South Geographic Pole/If Action Subsystem2/calculate  row and column'
//  '<S462>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/geomag/Compute magnetic vector in spherical coordinates/For Iterator Subsystem/Accumulate terms of the  spherical harmonic expansion/calculate temp values/If Action Subsystem'
//  '<S463>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/geomag/Compute magnetic vector in spherical coordinates/For Iterator Subsystem/Accumulate terms of the  spherical harmonic expansion/calculate temp values/If Action Subsystem1'
//  '<S464>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/geomag/Compute magnetic vector in spherical coordinates/For Iterator Subsystem/Accumulate terms of the  spherical harmonic expansion/calculate temp values/If Action Subsystem1/m,n'
//  '<S465>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/geomag/Compute magnetic vector in spherical coordinates/For Iterator Subsystem/Accumulate terms of the  spherical harmonic expansion/calculate temp values/If Action Subsystem1/n,m-1'
//  '<S466>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/geomag/Compute magnetic vector in spherical coordinates/For Iterator Subsystem/Compute unnormalized associated  legendre polynomials and  derivatives via recursion relations/If Action Subsystem'
//  '<S467>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/geomag/Compute magnetic vector in spherical coordinates/For Iterator Subsystem/Compute unnormalized associated  legendre polynomials and  derivatives via recursion relations/If Action Subsystem1'
//  '<S468>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/geomag/Compute magnetic vector in spherical coordinates/For Iterator Subsystem/Compute unnormalized associated  legendre polynomials and  derivatives via recursion relations/If Action Subsystem2'
//  '<S469>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/geomag/Compute magnetic vector in spherical coordinates/For Iterator Subsystem/Compute unnormalized associated  legendre polynomials and  derivatives via recursion relations/calculate  index'
//  '<S470>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/geomag/Compute magnetic vector in spherical coordinates/For Iterator Subsystem/Compute unnormalized associated  legendre polynomials and  derivatives via recursion relations/If Action Subsystem/calculate  index'
//  '<S471>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/geomag/Compute magnetic vector in spherical coordinates/For Iterator Subsystem/Compute unnormalized associated  legendre polynomials and  derivatives via recursion relations/If Action Subsystem/calculate  row and column'
//  '<S472>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/geomag/Compute magnetic vector in spherical coordinates/For Iterator Subsystem/Compute unnormalized associated  legendre polynomials and  derivatives via recursion relations/If Action Subsystem1/calculate  index'
//  '<S473>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/geomag/Compute magnetic vector in spherical coordinates/For Iterator Subsystem/Compute unnormalized associated  legendre polynomials and  derivatives via recursion relations/If Action Subsystem1/calculate  row and column'
//  '<S474>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/geomag/Compute magnetic vector in spherical coordinates/For Iterator Subsystem/Compute unnormalized associated  legendre polynomials and  derivatives via recursion relations/If Action Subsystem2/calculate  indices'
//  '<S475>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/geomag/Compute magnetic vector in spherical coordinates/For Iterator Subsystem/Compute unnormalized associated  legendre polynomials and  derivatives via recursion relations/If Action Subsystem2/calculate  row and column1'
//  '<S476>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/geomag/Compute magnetic vector in spherical coordinates/For Iterator Subsystem/Compute unnormalized associated  legendre polynomials and  derivatives via recursion relations/If Action Subsystem2/calculate  row and column2'
//  '<S477>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/geomag/Compute magnetic vector in spherical coordinates/For Iterator Subsystem/Compute unnormalized associated  legendre polynomials and  derivatives via recursion relations/If Action Subsystem2/m<n-2'
//  '<S478>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/geomag/Compute magnetic vector in spherical coordinates/For Iterator Subsystem/Compute unnormalized associated  legendre polynomials and  derivatives via recursion relations/If Action Subsystem2/m<n-2 '
//  '<S479>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/geomag/Compute magnetic vector in spherical coordinates/For Iterator Subsystem/Time adjust the gauss coefficients/If Action Subsystem'
//  '<S480>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/geomag/Compute magnetic vector in spherical coordinates/For Iterator Subsystem/Time adjust the gauss coefficients/if (m~=0)'
//  '<S481>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/geomag/Compute magnetic vector in spherical coordinates/For Iterator Subsystem/Time adjust the gauss coefficients/if (m~=0)/If Action Subsystem1'
//  '<S482>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/geomag/Compute magnetic vector in spherical coordinates/For Iterator Subsystem/Time adjust the gauss coefficients/if (m~=0)/If Action Subsystem2'
//  '<S483>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/geomag/Convert from geodetic to  spherical coordinates/calculate ca'
//  '<S484>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/geomag/Convert from geodetic to  spherical coordinates/calculate ct'
//  '<S485>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/geomag/Convert from geodetic to  spherical coordinates/calculate d'
//  '<S486>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/geomag/Convert from geodetic to  spherical coordinates/calculate q'
//  '<S487>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/geomag/Convert from geodetic to  spherical coordinates/calculate q2'
//  '<S488>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/geomag/Convert from geodetic to  spherical coordinates/calculate r2'
//  '<S489>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/geomag/Convert from geodetic to  spherical coordinates/calculate sa'
//  '<S490>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/geomag/Convert from geodetic to  spherical coordinates/calculate st'
//  '<S491>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/geomag/Convert from geodetic to  spherical coordinates /For Iterator Subsystem'
//  '<S492>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/geomag/Get Cosine and Sine  of Latitude and Longitude/Angle Conversion2'
//  '<S493>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/geomag/Rotate magnetic vector components  to geodetic from spherical and  compute declination, inclination  and total intensity/Calculate bx'
//  '<S494>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/geomag/Rotate magnetic vector components  to geodetic from spherical and  compute declination, inclination  and total intensity/Calculate by'
//  '<S495>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/geomag/Rotate magnetic vector components  to geodetic from spherical and  compute declination, inclination  and total intensity/Calculate bz'
//  '<S496>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/geomag/Rotate magnetic vector components  to geodetic from spherical and  compute declination, inclination  and total intensity/Compute declination, inclination,  and total intensity'
//  '<S497>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/geomag/Rotate magnetic vector components  to geodetic from spherical and  compute declination, inclination  and total intensity/Compute declination, inclination,  and total intensity/Angle Conversion'
//  '<S498>' : 'CJ_RFlySim/SensorOutput/HILSensorMavModel/World Magnetic Model 2015/geomag/Rotate magnetic vector components  to geodetic from spherical and  compute declination, inclination  and total intensity/Compute declination, inclination,  and total intensity/Angle Conversion1'

#endif                                 // CJ_RFlySim_h_

//
// File trailer for generated code.
//
// [EOF]
//
