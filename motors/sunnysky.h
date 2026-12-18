/* SunnySky motor parameters and controller gains.
 *
 * Values copied from the working MCSDK baseline (reference/mcsdk-baseline,
 * built from MC Workbench project sunnysky_test, 2026-12-15).
 * Gains are in MCSDK's fixed-point units for now; convert to physical
 * units when the own controller in control/foc is written.
 */
#ifndef MOTORS_SUNNYSKY_H
#define MOTORS_SUNNYSKY_H

/* Electrical */
#define MOTOR_POLE_PAIRS          7
#define MOTOR_RS_OHM              0.6f      /* stator resistance */
#define MOTOR_LS_H                0.0003f   /* stator inductance */
#define MOTOR_KE_VRMS_PER_KRPM    2.1f      /* back-EMF constant, ph-ph */
#define MOTOR_NOMINAL_CURRENT_A   5.0f

/* Limits */
#define MOTOR_IQ_MAX_A            5.0f
#define MOTOR_MAX_SPEED_RPM       4000
#define BUS_NOMINAL_V             15.0f
#define BUS_OVERVOLTAGE_V         18.4f
#define BUS_UNDERVOLTAGE_V        8.0f

/* Default operation */
#define DEFAULT_TARGET_SPEED_RPM  1200
#define PWM_FREQUENCY_HZ          16000

/* Gains (MCSDK units, see reference/mcsdk-baseline/README.md) */
#define MCSDK_SPEED_KP            2698
#define MCSDK_SPEED_KI            30
#define MCSDK_CURRENT_KP          1000      /* torque (Iq) and flux (Id) */
#define MCSDK_CURRENT_KI          4000
#define MCSDK_PLL_KP              931
#define MCSDK_PLL_KI              41

/* Open-loop rev-up: 5 steps of 1 s at 2 A, final speeds in rpm */
#define REVUP_STEP_MS             1000
#define REVUP_CURRENT_A           2.0f
static const int REVUP_SPEEDS_RPM[5] = { 0, 300, 600, 900, 1200 };

#endif /* MOTORS_SUNNYSKY_H */
