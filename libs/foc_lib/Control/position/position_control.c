/*
 * position_control.c
 *
 *  Created on: Mar 22, 2026
 *      Author: Miloush
 */
#include "position_control.h"
#include "speed_control.h"
#include "foc_utils.h"
#include "encoder_hub.h"
#include "motor_alignment.h"
#include "math_consts.h"
#include "config.h"
#include "controller_config.h"

#define POS_DEADBAND 0.005f
#define POS_ERROR_LPF_ALPHA 0.85f
#define POS_INTEGRAL_DECAY  0.999f

static PI_Controller pi_position = { .kp = 0.0f, .ki = 0.0f, .limit = 0.0f, .integral = 0.0f, .dt = POSITION_PERIOD_SEC };
static PositionUnit_t position_unit = POSITION_UNIT_RAD;
volatile float position_ref = 0.0f;
static float error_lpf = 0.0f;

//debug
volatile float position_err;
volatile float position_reg_out;
volatile float position_current_pos;

static float PositionController_GetPosition(void)
{
	AngleSnapshot_t snap = EncoderHub_GetAngleSnapshot();
    // Pozycja w układzie osi elektrycznej (+velocity_ref zawsze zwiększa theta_foc)
    float theta_foc = (g_motor_calib.direction >= 0)
                    ? snap.theta_mech
                    : normalize_angle(-snap.theta_mech);

    if (position_unit == POSITION_UNIT_RAD)
        return theta_foc;
    else
        return theta_foc * RAD_TO_DEG;
}

void PositionController_Init(PositionUnit_t unit)
{
    position_unit        = unit;
    pi_position.kp       = g_cfg.gains.kp_pos;
    pi_position.ki       = g_cfg.gains.ki_pos;
    pi_position.limit    = g_cfg.gains.pos_limit_rad_s;
    pi_position.integral = 0.0f;
    pi_position.dt       = POSITION_PERIOD_SEC;
}

void PositionController_Update()
{
	float current = PositionController_GetPosition(); // rad [0, 2pi]
	float raw_error = wrap_pi(position_ref - current); // rad [-pi, pi]

	error_lpf = POS_ERROR_LPF_ALPHA * error_lpf + (1.0f - POS_ERROR_LPF_ALPHA) * raw_error;

	float error = error_lpf;

	if(fabs(error) < POS_DEADBAND){
        error *= (fabsf(error) / POS_DEADBAND);  // skaluj liniowo do 0
        pi_position.integral *= POS_INTEGRAL_DECAY;
	}

    float velocity_ref = pi_control(&pi_position, error); // rad/s
    velocity_ref *= RAD_S_TO_RPM; // RPM

	position_err = error;
	position_reg_out = velocity_ref;

	SpeedController_SetReference(velocity_ref); //RPM
}

void PositionController_SetTarget(float new_target_position){
	position_ref = new_target_position;
}

void PositionController_Reset(void)
{
    pi_position.integral = 0.0f;
}


