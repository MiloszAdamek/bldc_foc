/*
 * speed_control.h
 *
 *  Created on: Nov 14, 2025
 *      Author: Milosz Adamek
 */

#ifndef INC_FOC_SPEED_CONTROL_H_
#define INC_FOC_SPEED_CONTROL_H_

#include <stdint.h>
#include "motor_types.h"

typedef enum {
    SPEED_MODE_DIRECT = 0,
    SPEED_MODE_RAMP
} SpeedMode_t;

void SpeedController_Init(void);
void SpeedControl_Init(Motor_References_t *ref);

// Aktualizacja regulatora prędkości (wywoływane w pętli 1 kHz)
void SpeedController_Update();

void SpeedController_LinearRamp();

void SpeedController_SetReference(float rpm); // Dla regulatora pozycji

void SpeedController_SetTarget(float new_target_rpm); // Bez rampy liniowej

void SpeedController_SetTarget_Ramp(float new_target_rpm);

void SpeedController_Reset();

#endif /* INC_FOC_SPEED_CONTROL_H_ */
