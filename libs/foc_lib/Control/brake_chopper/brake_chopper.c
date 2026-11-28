/*
 * brake_chopper.c
 *
 *  Created on: Oct 11, 2026
 *      Author: Milosz Adamek
 */

#include "brake_chopper.h"
#include "board.h"
#include "foc_utils.h"
#include "config.h"
#include "controller_config.h"

extern BoardHandleTypeDef board;

static BrakeChopperState_t s_chopper;

static void prv_set_pwm(float duty)
{
    duty = clampf(duty, 0.0f, g_cfg.brake_chopper.duty_max);
    s_chopper.duty = duty;

    uint32_t arr = __HAL_TIM_GET_AUTORELOAD(board.htim_brake_chopper);
    uint32_t ccr = (uint32_t)((float)arr * duty);
    __HAL_TIM_SET_COMPARE(board.htim_brake_chopper, TIM_CHANNEL_1, ccr);
}

void BrakeChopper_Init(void)
{
    s_chopper.running = false;
    s_chopper.latched = false;
    s_chopper.duty    = 0.0f;
    s_chopper.integ   = 0.0f;
    s_chopper.power_w = 0.0f;
    s_chopper.temp_c  = 0.0f;

    if (!g_cfg.brake_chopper.enabled)
        return;

    HAL_TIM_Base_Start_IT(board.htim_brake_chopper);
    __HAL_TIM_SET_COMPARE(board.htim_brake_chopper, TIM_CHANNEL_1, 0);
    HAL_TIM_PWM_Start(board.htim_brake_chopper, TIM_CHANNEL_1);
}

void BrakeChopper_Reset(void)
{
    if (s_chopper.temp_c < (g_cfg.brake_chopper.temp_max_trip - g_cfg.brake_chopper.temp_hyst) && s_chopper.temp_c > -10.0f)
    {
        s_chopper.latched = false;
    }
}

void BrakeChopper_Update(Motor_Measurements_t *meas, float dt)
{
    if (!g_cfg.brake_chopper.enabled || !meas || dt <= 0.0f) return;

    s_chopper.temp_c = meas->motor_temp;
    const float v = meas->v_bus;

    // Overtemperature lub wypięty NTC (poniżej -10°C) - wyłącz i zatrzaśnij błąd
    if (s_chopper.temp_c >= g_cfg.brake_chopper.temp_max_trip || s_chopper.temp_c < -10.0f)
    {
        s_chopper.latched = true;
    }

    if (s_chopper.latched)
    {
        s_chopper.running = false;
        s_chopper.integ   = 0.0f;
        s_chopper.power_w = 0.0f;
        prv_set_pwm(0.0f);
        return;
    }

    // Histereza załączania na podstawie VBUS
    if (!s_chopper.running)
    {
        if (v > g_cfg.brake_chopper.v_on)
        {
            s_chopper.running = true;
            s_chopper.integ   = 0.0f;
        }
        else
        {
            return;
        }
    }
    else
    {
        if (v < g_cfg.brake_chopper.v_off)
        {
            s_chopper.running = false;
            s_chopper.integ   = 0.0f;
            s_chopper.power_w = 0.0f;
            prv_set_pwm(0.0f);
            return;
        }
    }

    // Regulator PI napięcia szyny DC
    float err = v - g_cfg.brake_chopper.v_target;

    s_chopper.integ += (g_cfg.brake_chopper.ki * err * dt);
    s_chopper.integ = clampf(s_chopper.integ, 0.0f, g_cfg.brake_chopper.duty_max);

    float duty_cmd = (g_cfg.brake_chopper.kp * err) + s_chopper.integ;
    prv_set_pwm(duty_cmd);

    if (g_cfg.brake_chopper.r_ohm > 0.0f)
    {
        s_chopper.power_w = s_chopper.duty * (v * v) / g_cfg.brake_chopper.r_ohm;
    }
}


