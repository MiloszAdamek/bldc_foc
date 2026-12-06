/*
 * motor_control.h
 *
 *  Created on: Nov 11, 2025
 *      Author: Milosz Adamek
 */

#ifndef INC_MOTOR_CONTROL_H_
#define INC_MOTOR_CONTROL_H_

#include "board.h"
#include "motor_types.h"
#include "motor_step_test.h"

extern BoardHandleTypeDef board;

void MotorControl_Init(BoardHandleTypeDef* p_board);

void MotorControl_SetPosition(float position);

void MotorControl_SetSpeed(float rpm);

void MotorControl_SetTorque_Iq(float iq);

void MotorControl_SetTorque_mNm(float torque_mNm);

float MotorControl_GetActualSpeed();

void MotorControl_Start(void);

void MotorControl_Stop(void);

void MotorControl_RequestCalibration(void);

void MotorControl_Process(void);

typedef void (*MotorParam_ResponseCb_t)(uint16_t param_id, uint8_t status, uint8_t value_type, const uint8_t value[4]);
void MotorControl_RegisterParamResponseCallback(MotorParam_ResponseCb_t cb);
void MotorControl_OnCANSetParam(uint16_t param_id, uint8_t value_type, uint8_t flags, const uint8_t value[4]);
void MotorControl_OnCANGetParam(uint16_t param_id);
void MotorControl_OnCANConfigCmd(uint8_t cmd);
uint8_t MotorControl_ApplyConfig(void);
uint8_t MotorControl_SetParamAndApply(uint16_t param_id, uint8_t value_type, const uint8_t value[4]);
uint8_t MotorControl_LoadProfileRAM(const ControllerConfig_t *profile);
uint8_t MotorControl_SaveConfig(void);
uint8_t MotorControl_LoadDefaultConfig(void);

void MotorControl_Reboot(void);

void MotorControl_SetState(MotorState_t new_state);

void MotorControl_SetSpeedLimit(float speed_limit_rpm);

void MotorControl_SetTorqueLimit_A(float torque_limit_A);

void MotorControl_SetTorqueLimit_Nm(float torque_limit_Nm);

// Motor control callbacks for ISRs
void MotorControl_OnCurrentSampleISR(void);
void MotorControl_OnEncoderSampleISR(void);
void MotorControl_OnSpeedISR(void);
void MotorControl_OnPositionISR(void);
void MotorControl_OnCommandISR(void);
void MotorControl_SlowLoopMeasurementsISR(void);
void MotorControl_OnCANISR(void);
void MotorControl_OnBrakeChopperISR(void);
void MotorControl_WatchdogCAN(void);
void MotorControl_SetWatchdog(uint16_t timeout_ms);

void MotorControl_GetCANTelemetry(float *pos_rev, float *vel_rpm);
void MotorControl_GetCANHeartbeat(uint16_t *state, uint16_t *faults);

void MotorControl_GetMeasurements(Motor_Measurements_t *meas);

void MotorControl_CheckFaults(void);

void MotorControl_RunStepTest(StepAxis_t axis, float amplitude_A, uint16_t duration_ms, bool dump_csv);

#endif /* INC_MOTOR_CONTROL_H_ */
