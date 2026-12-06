/*
 * motor_step_test.h
 *
 * 10 kHz current-loop step-response recorder and analyzer (Id / Iq).
 */

#ifndef INC_MOTOR_STEP_TEST_H_
#define INC_MOTOR_STEP_TEST_H_

#include <stdint.h>
#include <stdbool.h>
#include "motor_types.h"

typedef enum
{
    STEP_AXIS_ID = 0,
    STEP_AXIS_IQ = 1
} StepAxis_t;

void MotorStepTest_Arm(StepAxis_t axis, float amplitude_A, uint16_t duration_ms);
void MotorStepTest_Abort(void);
bool MotorStepTest_IsRunning(void);
bool MotorStepTest_IsDone(void);
bool MotorStepTest_WasAborted(void);
bool MotorStepTest_HasData(void);

/* Called inside 10 kHz MotorControl_OnCurrentSampleISR() */
void MotorStepTest_PreUpdateISR(volatile Motor_References_t *g_ref, MotorState_t motor_state);
void MotorStepTest_PostUpdateISR(const volatile Motor_Telemetry_t *telem, float v_bus, MotorState_t motor_state);

/* Output helpers (call from main/CLI context after completion) */
void MotorStepTest_PrintReport(void);
void MotorStepTest_PrintCSV(void);

#endif /* INC_MOTOR_STEP_TEST_H_ */
