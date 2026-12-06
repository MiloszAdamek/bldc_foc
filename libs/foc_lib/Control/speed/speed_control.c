/*
 * speed_control.c
 *
 *  Created on: Nov 14, 2025
 *      Author: Milosz Adamek
 */

#include "speed_control.h"
#include "foc_utils.h"
#include "speed_estimator.h"
#include "motor_alignment.h"
#include "config.h"
#include "controller_config.h"

volatile float speed_ref_rpm = 0.0f;
static SpeedMode_t speed_mode = SPEED_MODE_DIRECT;

// RAMPA
volatile bool speed_ramp_active = false;
static const float speed_step = 0.8f; // przyrost prędkości na 1 krok przy aktywacji rampy liniowej
volatile float speed_ramp_out = 0.0f;

static PI_Controller pi_speed = {.kp = 0.0f, .ki = 0.0f, .limit = 0.0f, .integral = 0.0f, .dt = SPEED_PERIOD_SEC};

void SpeedController_Init(void)
{
    pi_speed.kp       = g_cfg.gains.kp_speed;
    pi_speed.ki       = g_cfg.gains.ki_speed;
    pi_speed.limit    = g_cfg.limits.current_limit_A;
    pi_speed.integral = 0.0f;
    pi_speed.dt       = SPEED_PERIOD_SEC;
}

volatile float g_speed_target = 0.0f; // debug
volatile float g_speed_error = 0.0f;  // debug

void SpeedController_Update(Motor_References_t *ref)
{
    if (speed_mode == SPEED_MODE_RAMP) {
        SpeedController_LinearRamp();
    }
	// float target_speed = (speed_mode == SPEED_MODE_RAMP) ? speed_ramp_out : speed_ref_rpm;
    g_speed_target = (speed_mode == SPEED_MODE_RAMP)
                   ? speed_ramp_out
                   : speed_ref_rpm;

    // Prędkość w układzie osi elektrycznej (+iq zawsze zwiększa omega_foc_rpm)
    float estimated_speed_rpm = (float)g_motor_calib.direction * SpeedEstimator_GetOmegaRPM();
    g_speed_error = g_speed_target - estimated_speed_rpm;

    float iq_ref = pi_control(&pi_speed, g_speed_error);

	// Przepisanie wartości zadanej prądu Iq do struktury referencji dla algorytmu sterowania
	ref->torque_iq_ref = iq_ref;
}

void SpeedController_SetTarget_Ramp(float new_target_rpm)
{
	speed_mode = SPEED_MODE_RAMP;
	speed_ramp_out = (float)g_motor_calib.direction * SpeedEstimator_GetOmegaRPM(); // start rampy od aktualnej prędkości w układzie FOC
    speed_ref_rpm = new_target_rpm;
    speed_ramp_active = true;
}

void SpeedController_SetTarget(float new_target_rpm)
{
    speed_mode = SPEED_MODE_DIRECT;
    speed_ref_rpm = new_target_rpm;
    speed_ramp_active = false;
    speed_ramp_out = new_target_rpm;
}

// Ref z regulatora pozycji
void SpeedController_SetReference(float rpm)
{
    speed_ref_rpm = rpm;
}

void SpeedController_LinearRamp()
{
    if (!speed_ramp_active){
    	 return;
    }

	if (speed_ramp_out < speed_ref_rpm)
	{
		speed_ramp_out += speed_step;
		if (speed_ramp_out > speed_ref_rpm) {
			speed_ramp_out = speed_ref_rpm;
			speed_ramp_active = false; // Zakończ rampę
		}
	}
	else if (speed_ramp_out > speed_ref_rpm)
	{
		speed_ramp_out -= speed_step;
		if (speed_ramp_out < speed_ref_rpm) {
			speed_ramp_out = speed_ref_rpm;
			speed_ramp_active = false; // Zakończ rampę
		}
	}
	else
	{
		speed_ramp_active = false;
	}
}

void SpeedController_Reset(void)
{
    pi_speed.integral = 0.0f;
}

