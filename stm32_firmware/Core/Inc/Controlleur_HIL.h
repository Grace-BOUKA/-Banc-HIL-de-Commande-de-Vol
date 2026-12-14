/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * File: Controlleur_HIL.h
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

#ifndef Controlleur_HIL_h_
#define Controlleur_HIL_h_
#ifndef Controlleur_HIL_COMMON_INCLUDES_
#define Controlleur_HIL_COMMON_INCLUDES_
#include "rtwtypes.h"
#include "math.h"
#endif                                 /* Controlleur_HIL_COMMON_INCLUDES_ */

#include "Controlleur_HIL_types.h"

/* Macros for accessing real-time model data structure */
#ifndef rtmGetErrorStatus
#define rtmGetErrorStatus(rtm)         ((rtm)->errorStatus)
#endif

#ifndef rtmSetErrorStatus
#define rtmSetErrorStatus(rtm, val)    ((rtm)->errorStatus = (val))
#endif

/* Block states (default storage) for system '<Root>' */
typedef struct {
  real32_T DiscreteTimeIntegrator_DSTATE;/* '<S1>/Discrete-Time Integrator' */
} DW_Controlleur_HIL_T;

/* External inputs (root inport signals with default storage) */
typedef struct {
  real32_T theta_r;                    /* '<Root>/theta_r' */
  real32_T etat_x[2];                  /* '<Root>/etat_x' */
} ExtU_Controlleur_HIL_T;

/* External outputs (root outports fed by signals with default storage) */
typedef struct {
  real32_T u_cmd;                      /* '<Root>/u_cmd' */
} ExtY_Controlleur_HIL_T;

/* Real-time Model Data Structure */
struct tag_RTM_Controlleur_HIL_T {
  const char_T * volatile errorStatus;
};

/* Block states (default storage) */
extern DW_Controlleur_HIL_T Controlleur_HIL_DW;

/* External inputs (root inport signals with default storage) */
extern ExtU_Controlleur_HIL_T Controlleur_HIL_U;

/* External outputs (root outports fed by signals with default storage) */
extern ExtY_Controlleur_HIL_T Controlleur_HIL_Y;

/* Model entry point functions */
extern void Controlleur_HIL_initialize(void);
extern void Controlleur_HIL_step(void);
extern void Controlleur_HIL_terminate(void);

/* Real-time Model object */
extern RT_MODEL_Controlleur_HIL_T *const Controlleur_HIL_M;

/*-
 * The generated code includes comments that allow you to trace directly
 * back to the appropriate location in the model.  The basic format
 * is <system>/block_name, where system is the system number (uniquely
 * assigned by Simulink) and block_name is the name of the block.
 *
 * Note that this particular code originates from a subsystem build,
 * and has its own system numbers different from the parent model.
 * Refer to the system hierarchy for this subsystem below, and use the
 * MATLAB hilite_system command to trace the generated code back
 * to the parent model.  For example,
 *
 * hilite_system('modele_gouverne_HIL_discret/Controlleur_HIL')    - opens subsystem modele_gouverne_HIL_discret/Controlleur_HIL
 * hilite_system('modele_gouverne_HIL_discret/Controlleur_HIL/Kp') - opens and selects block Kp
 *
 * Here is the system hierarchy for this model
 *
 * '<Root>' : 'modele_gouverne_HIL_discret'
 * '<S1>'   : 'modele_gouverne_HIL_discret/Controlleur_HIL'
 */
#endif                                 /* Controlleur_HIL_h_ */

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
