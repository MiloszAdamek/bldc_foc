/*
 * encoder_incremental.c
 *
 *  Created on: Oct 3, 2026
 *      Author: Milosz Adamek
 */

#include "math_consts.h"
#include "encoder_incremental.h"
#include "controller_config.h"

#define ENCODER_INCREMENTAL_DEFAULT_PPR  2048U // AMT102-V
#define ENCODER_INCREMENTAL_DEFAULT_MULT 4U    // Kwadratura TI12 (4x)

static TIM_HandleTypeDef *s_htim;
static uint32_t s_cpr = ENCODER_INCREMENTAL_DEFAULT_PPR * ENCODER_INCREMENTAL_DEFAULT_MULT;
static float s_cnt_to_rad = (2.0f * (float)M_PI) / (float)(ENCODER_INCREMENTAL_DEFAULT_PPR * ENCODER_INCREMENTAL_DEFAULT_MULT);

void EncoderIncremental_Init(TIM_HandleTypeDef *htim)
{
    if (htim == NULL)
    {
        return;
    }

    s_htim = htim;

    uint32_t ppr  = (g_cfg.encoder_inc.ppr > 0U) ? g_cfg.encoder_inc.ppr : ENCODER_INCREMENTAL_DEFAULT_PPR;
    uint32_t mult = (g_cfg.encoder_inc.quadrature_mult > 0U) ? (uint32_t)g_cfg.encoder_inc.quadrature_mult : ENCODER_INCREMENTAL_DEFAULT_MULT;

    uint32_t cpr = ppr * mult;
    if (cpr < 4U)
    {
        cpr = ENCODER_INCREMENTAL_DEFAULT_PPR * ENCODER_INCREMENTAL_DEFAULT_MULT;
    }
    if (cpr > 65536U)
    {
        cpr = 65536U; // Limit 16-bitowego licznika TIM3 (ARR max 65535)
    }

    s_cpr = cpr;
    s_cnt_to_rad = (2.0f * (float)M_PI) / (float)s_cpr;

    HAL_TIM_Encoder_Stop(s_htim, TIM_CHANNEL_ALL);

    /* Dopasuj tryb kwadratury (2x = TI1, 4x = TI12) oraz okres ARR = CPR - 1 */
    uint32_t enc_mode = (mult == 2U) ? TIM_ENCODERMODE_TI1 : TIM_ENCODERMODE_TI12;
    MODIFY_REG(s_htim->Instance->SMCR, TIM_SMCR_SMS, enc_mode);
    __HAL_TIM_SET_AUTORELOAD(s_htim, s_cpr - 1U);
    __HAL_TIM_SET_COUNTER(s_htim, 0U);

    HAL_TIM_Encoder_Start(s_htim, TIM_CHANNEL_ALL);
}

float EncoderIncremental_GetMechanicalAngle(void)
{
    return ((float)__HAL_TIM_GET_COUNTER(s_htim) * s_cnt_to_rad); // Zakres 0 do 2*PI
}

void EncoderIncremental_SetZero(void)
{
    __HAL_TIM_SET_COUNTER(s_htim, 0U);
}
