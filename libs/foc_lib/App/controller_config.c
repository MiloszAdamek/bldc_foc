/*
 * controller_config.c
 *
 * Runtime configuration storage and helpers for BLDC FOC controller.
 */

#include "controller_config.h"
#include "math_consts.h"
#include <string.h>
#include <stdio.h>

ControllerConfig_t g_cfg;

void ControllerConfig_Init(const ControllerConfig_t *profile)
{
    if (profile == NULL)
    {
        return;
    }

    memcpy(&g_cfg, profile, sizeof(ControllerConfig_t));

    // Auto-compute default speed limit if left as 0.0f
    if (g_cfg.limits.speed_limit_rpm <= 0.0f && g_cfg.motor.velocity_constant_kv > 0.0f)
    {
        g_cfg.limits.speed_limit_rpm = 0.75f * g_cfg.motor.velocity_constant_kv * ControllerConfig_GetVoltageMax();
    }

    // Auto-compute default over/undervoltage thresholds if left as 0.0f
    if (g_cfg.limits.overvoltage_threshold <= 0.0f)
    {
        g_cfg.limits.overvoltage_threshold = 1.20f * g_cfg.limits.voltage_supply;
    }
    if (g_cfg.limits.undervoltage_threshold <= 0.0f)
    {
        g_cfg.limits.undervoltage_threshold = 0.70f * g_cfg.limits.voltage_supply;
    }

    printf("\r\n=== Controller Profile: %s (CAN ID: %u) ===\r\n",
           g_cfg.name ? g_cfg.name : "UNNAMED",
           (unsigned int)g_cfg.node_id);
}

float ControllerConfig_GetCurrentSenseGain(void)
{
    switch (g_cfg.drv8353.csa_gain)
    {
        case DRV8353_CSA_GAIN_5V:  return 5.0f;
        case DRV8353_CSA_GAIN_10V: return 10.0f;
        case DRV8353_CSA_GAIN_20V: return 20.0f;
        case DRV8353_CSA_GAIN_40V: return 40.0f;
        default:                   return 20.0f;
    }
}

float ControllerConfig_GetVoltageMax(void)
{
    return 0.95f * g_cfg.limits.voltage_supply;
}
