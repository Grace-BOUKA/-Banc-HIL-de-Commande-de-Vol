/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * File: Controlleur_HIL.c
 *
 * Code generated for Simulink model 'Controlleur_HIL'.
 *
 * Model version                  : 1.40
 * Simulink Coder version         : 24.2 (R2024b) 21-Jun-2024
 * C/C++ source code generated on : Sun Dec 13 18:40:45 2026
 *
 * Target selection: ert.tlc
 * Embedded hardware selection: ARM Compatible->ARM Cortex-M
 * Code generation objectives: Unspecified
 * Validation result: Not run
 */

#include "Controlleur_HIL.h"
#include "rtwtypes.h"

/* Block states (default storage) */
DW_Controlleur_HIL_T Controlleur_HIL_DW;

/* External inputs (root inport signals with default storage) */
ExtU_Controlleur_HIL_T Controlleur_HIL_U;

/* External outputs (root outports fed by signals with default storage) */
ExtY_Controlleur_HIL_T Controlleur_HIL_Y;

/* Real-time model */
static RT_MODEL_Controlleur_HIL_T Controlleur_HIL_M_;
RT_MODEL_Controlleur_HIL_T *const Controlleur_HIL_M = &Controlleur_HIL_M_;

/* Model step function */
void Controlleur_HIL_step(void)
{
  real32_T rtb_theta;

  /* Outputs for Atomic SubSystem: '<Root>/Controlleur_HIL' */
  /* Sum: '<S1>/Sum3' incorporates:
   *  DiscreteIntegrator: '<S1>/Discrete-Time Integrator'
   *  Gain: '<S1>/Gain5'
   *  Gain: '<S1>/Gain6'
   *  Inport: '<Root>/etat_x'
   */
  rtb_theta = 22.6133327F * Controlleur_HIL_DW.DiscreteTimeIntegrator_DSTATE -
    (0.0760416687F * Controlleur_HIL_U.etat_x[0] + 0.146916673F *
     Controlleur_HIL_U.etat_x[1]);

  /* Saturate: '<S1>/Saturation1' */
  if (rtb_theta > 5.0F) {
    /* Saturate: '<S1>/Saturation1' */
    Controlleur_HIL_Y.u_cmd = 5.0F;
  } else if (rtb_theta < -5.0F) {
    /* Saturate: '<S1>/Saturation1' */
    Controlleur_HIL_Y.u_cmd = -5.0F;
  } else {
    /* Saturate: '<S1>/Saturation1' */
    Controlleur_HIL_Y.u_cmd = rtb_theta;
  }

  /* End of Saturate: '<S1>/Saturation1' */

  /* Update for DiscreteIntegrator: '<S1>/Discrete-Time Integrator' incorporates:
   *  Gain: '<S1>/ '
   *  Gain: '<S1>/Gain6'
   *  Gain: '<S1>/Gain7'
   *  Inport: '<Root>/etat_x'
   *  Inport: '<Root>/theta_r'
   *  Sum: '<S1>/Sum4'
   *  Sum: '<S1>/Sum5'
   *  Sum: '<S1>/Sum6'
   */
  Controlleur_HIL_DW.DiscreteTimeIntegrator_DSTATE +=
    ((Controlleur_HIL_U.theta_r - (0.0F * Controlleur_HIL_U.etat_x[1] +
       Controlleur_HIL_U.etat_x[0])) + (Controlleur_HIL_Y.u_cmd - rtb_theta) *
     0.353773594F) * 0.01F;

  /* End of Outputs for SubSystem: '<Root>/Controlleur_HIL' */
}

/* Model initialize function */
void Controlleur_HIL_initialize(void)
{
  /* (no initialization code required) */
}

/* Model terminate function */
void Controlleur_HIL_terminate(void)
{
  /* (no terminate code required) */
}

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
