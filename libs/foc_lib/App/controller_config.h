/*
 * controller_config.h
 *
 * Runtime configuration storage and parameter update API for BLDC FOC controller.
 * Shared types (ControllerConfig_t, CAN_ParamId_t, etc.) live in motor_driver_config.
 */

#ifndef INC_CONTROLLER_CONFIG_H_
#define INC_CONTROLLER_CONFIG_H_

#include <stdint.h>
#include <stdbool.h>
#include "foc_config_types.h"
#include "foc_param_defs.h"

extern ControllerConfig_t g_cfg;

void ControllerConfig_Init(const ControllerConfig_t *profile);
void ControllerConfig_LoadProfileRAM(const ControllerConfig_t *profile);
void ControllerConfig_FinalizeDefaults(void);
void ControllerConfig_LoadDefaults(void);
void ControllerConfig_Print(void);

bool    ControllerConfig_LoadFromFlash(ControllerConfig_t *out_cfg);
uint8_t ControllerConfig_SaveToFlash(void);
uint8_t ControllerConfig_EraseFlash(void);
bool    ControllerConfig_IsLoadedFromFlash(void);

uint8_t  ControllerConfig_SetParam(uint16_t param_id, uint8_t value_type, const uint8_t value[4], uint8_t out_value[4]);
uint8_t  ControllerConfig_GetParam(uint16_t param_id, uint8_t *out_type, uint8_t out_value[4]);
uint32_t ControllerConfig_ConsumeDirtyMask(void);

float ControllerConfig_GetCurrentSenseGain(void);
float ControllerConfig_GetVoltageMax(void);

static inline float ControllerConfig_GetDirectionSign(void)
{
    return g_cfg.motor.invert_direction ? -1.0f : 1.0f;
}

#endif /* INC_CONTROLLER_CONFIG_H_ */
