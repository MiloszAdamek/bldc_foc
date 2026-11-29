/*
 * controller_config.c
 *
 * Runtime configuration storage, parameter descriptor table, and helpers
 * for BLDC FOC controller.
 */

#include "controller_config.h"
#include "math_consts.h"
#include <stddef.h>
#include <string.h>
#include <stdio.h>
#include <math.h>

ControllerConfig_t g_cfg;
static ControllerConfig_t s_default_cfg;
static uint32_t s_dirty_mask = CFG_DIRTY_NONE;

typedef struct
{
    uint16_t param_id;
    uint16_t offset;
    uint8_t  field_size;
    uint8_t  value_type;
    uint32_t dirty_flag;
    float    min_val;
    float    max_val;
} ParamDesc_t;

#define PARAM_ENTRY(id, field, vtype, dflag, minv, maxv) \
    { (id), (uint16_t)offsetof(ControllerConfig_t, field), \
      (uint8_t)sizeof(((ControllerConfig_t *)0)->field), (vtype), (dflag), (minv), (maxv) }

static const ParamDesc_t s_param_table[] = {
    /* Motor & Encoder (0x0100..) */
    PARAM_ENTRY(0x0100, encoder_type,                  CFG_TYPE_UINT32, CFG_DIRTY_ENCODER | CFG_DIRTY_ALIGNMENT, 0.0f, 1.0f),
    PARAM_ENTRY(0x0101, motor.pole_pairs,              CFG_TYPE_UINT32, CFG_DIRTY_ALIGNMENT,                     1.0f, 64.0f),
    PARAM_ENTRY(0x0102, motor.torque_constant_kt,      CFG_TYPE_FLOAT,  CFG_DIRTY_LIMITS,                        0.0f, 10.0f),
    PARAM_ENTRY(0x0103, motor.velocity_constant_kv,    CFG_TYPE_FLOAT,  CFG_DIRTY_LIMITS,                        0.0f, 10000.0f),
    PARAM_ENTRY(0x0104, motor.align_voltage,           CFG_TYPE_FLOAT,  CFG_DIRTY_NONE,                          0.05f, 24.0f),

    /* Control Gains (0x0200..) */
    PARAM_ENTRY(0x0200, gains.kp_id,                   CFG_TYPE_FLOAT,  CFG_DIRTY_GAINS, 0.0f, 1000.0f),
    PARAM_ENTRY(0x0201, gains.ki_id,                   CFG_TYPE_FLOAT,  CFG_DIRTY_GAINS, 0.0f, 100000.0f),
    PARAM_ENTRY(0x0202, gains.kp_iq,                   CFG_TYPE_FLOAT,  CFG_DIRTY_GAINS, 0.0f, 1000.0f),
    PARAM_ENTRY(0x0203, gains.ki_iq,                   CFG_TYPE_FLOAT,  CFG_DIRTY_GAINS, 0.0f, 100000.0f),
    PARAM_ENTRY(0x0204, gains.kp_speed,                CFG_TYPE_FLOAT,  CFG_DIRTY_GAINS, 0.0f, 100.0f),
    PARAM_ENTRY(0x0205, gains.ki_speed,                CFG_TYPE_FLOAT,  CFG_DIRTY_GAINS, 0.0f, 1000.0f),
    PARAM_ENTRY(0x0206, gains.kp_pos,                  CFG_TYPE_FLOAT,  CFG_DIRTY_GAINS, 0.0f, 1000.0f),
    PARAM_ENTRY(0x0207, gains.ki_pos,                  CFG_TYPE_FLOAT,  CFG_DIRTY_GAINS, 0.0f, 1000.0f),
    PARAM_ENTRY(0x0208, gains.pos_limit_rad_s,         CFG_TYPE_FLOAT,  CFG_DIRTY_GAINS, 0.0f, 10000.0f),
    PARAM_ENTRY(0x0209, gains.kp_fw,                   CFG_TYPE_FLOAT,  CFG_DIRTY_GAINS, 0.0f, 100.0f),
    PARAM_ENTRY(0x020A, gains.ki_fw,                   CFG_TYPE_FLOAT,  CFG_DIRTY_GAINS, 0.0f, 100000.0f),
    PARAM_ENTRY(0x020B, gains.limit_fw,                CFG_TYPE_FLOAT,  CFG_DIRTY_GAINS, 0.0f, 100.0f),

    /* Limits (0x0300..) */
    PARAM_ENTRY(0x0300, limits.voltage_supply,         CFG_TYPE_FLOAT,  CFG_DIRTY_LIMITS | CFG_DIRTY_GAINS, 5.0f, 80.0f),
    PARAM_ENTRY(0x0301, limits.overvoltage_threshold,  CFG_TYPE_FLOAT,  CFG_DIRTY_LIMITS,                   0.0f, 100.0f),
    PARAM_ENTRY(0x0302, limits.undervoltage_threshold, CFG_TYPE_FLOAT,  CFG_DIRTY_LIMITS,                   0.0f, 80.0f),
    PARAM_ENTRY(0x0303, limits.current_limit_A,        CFG_TYPE_FLOAT,  CFG_DIRTY_LIMITS | CFG_DIRTY_GAINS, 0.1f, 200.0f),
    PARAM_ENTRY(0x0304, limits.speed_limit_rpm,        CFG_TYPE_FLOAT,  CFG_DIRTY_LIMITS,                   0.0f, 50000.0f),
    PARAM_ENTRY(0x0305, limits.motor_max_temp_c,       CFG_TYPE_FLOAT,  CFG_DIRTY_LIMITS,                   20.0f, 150.0f),
    PARAM_ENTRY(0x0306, limits.mosfet_max_temp_c,      CFG_TYPE_FLOAT,  CFG_DIRTY_LIMITS,                   20.0f, 150.0f),

    /* Brake Chopper (0x0400..) */
    PARAM_ENTRY(0x0400, brake_chopper.enabled,         CFG_TYPE_BOOL,   CFG_DIRTY_BRAKE, 0.0f, 1.0f),
    PARAM_ENTRY(0x0401, brake_chopper.duty_max,        CFG_TYPE_FLOAT,  CFG_DIRTY_BRAKE, 0.0f, 1.0f),
    PARAM_ENTRY(0x0402, brake_chopper.v_on,            CFG_TYPE_FLOAT,  CFG_DIRTY_BRAKE, 5.0f, 90.0f),
    PARAM_ENTRY(0x0403, brake_chopper.v_target,        CFG_TYPE_FLOAT,  CFG_DIRTY_BRAKE, 5.0f, 90.0f),
    PARAM_ENTRY(0x0404, brake_chopper.v_off,           CFG_TYPE_FLOAT,  CFG_DIRTY_BRAKE, 5.0f, 90.0f),
    PARAM_ENTRY(0x0405, brake_chopper.temp_max_trip,   CFG_TYPE_FLOAT,  CFG_DIRTY_BRAKE, 20.0f, 200.0f),
    PARAM_ENTRY(0x0406, brake_chopper.temp_hyst,       CFG_TYPE_FLOAT,  CFG_DIRTY_BRAKE, 1.0f, 50.0f),
    PARAM_ENTRY(0x0407, brake_chopper.kp,              CFG_TYPE_FLOAT,  CFG_DIRTY_BRAKE, 0.0f, 100.0f),
    PARAM_ENTRY(0x0408, brake_chopper.ki,              CFG_TYPE_FLOAT,  CFG_DIRTY_BRAKE, 0.0f, 100.0f),
    PARAM_ENTRY(0x0409, brake_chopper.r_ohm,           CFG_TYPE_FLOAT,  CFG_DIRTY_BRAKE, 0.1f, 1000.0f),

    /* DRV8353 Driver (0x0500..) */
    PARAM_ENTRY(0x0500, drv8353.csa_gain,              CFG_TYPE_UINT32, CFG_DIRTY_DRV8353, 0.0f, 3.0f),
    PARAM_ENTRY(0x0501, drv8353.idrivep_hs,            CFG_TYPE_UINT32, CFG_DIRTY_DRV8353, 1.0f, 15.0f),
    PARAM_ENTRY(0x0502, drv8353.idriven_hs,            CFG_TYPE_UINT32, CFG_DIRTY_DRV8353, 1.0f, 15.0f),
    PARAM_ENTRY(0x0503, drv8353.idrivep_ls,            CFG_TYPE_UINT32, CFG_DIRTY_DRV8353, 1.0f, 15.0f),
    PARAM_ENTRY(0x0504, drv8353.idriven_ls,            CFG_TYPE_UINT32, CFG_DIRTY_DRV8353, 1.0f, 15.0f),
    PARAM_ENTRY(0x0505, drv8353.drive_time,            CFG_TYPE_UINT32, CFG_DIRTY_DRV8353, 0.0f, 3.0f),
    PARAM_ENTRY(0x0506, drv8353.dead_time,             CFG_TYPE_UINT32, CFG_DIRTY_DRV8353, 0.0f, 3.0f),
    PARAM_ENTRY(0x0507, drv8353.ocp_level,             CFG_TYPE_UINT32, CFG_DIRTY_DRV8353, 0.0f, 15.0f),
    PARAM_ENTRY(0x0508, drv8353.ocp_mode,              CFG_TYPE_UINT32, CFG_DIRTY_DRV8353, 0.0f, 3.0f),
    PARAM_ENTRY(0x0509, drv8353.ocp_deg,               CFG_TYPE_UINT32, CFG_DIRTY_DRV8353, 0.0f, 3.0f),
};

static const ParamDesc_t *find_param(uint16_t param_id)
{
    for (size_t i = 0; i < sizeof(s_param_table) / sizeof(s_param_table[0]); i++)
    {
        if (s_param_table[i].param_id == param_id)
        {
            return &s_param_table[i];
        }
    }
    return NULL;
}

void ControllerConfig_FinalizeDefaults(void)
{
    if (g_cfg.limits.speed_limit_rpm <= 0.0f && g_cfg.motor.velocity_constant_kv > 0.0f)
    {
        g_cfg.limits.speed_limit_rpm = 0.75f * g_cfg.motor.velocity_constant_kv * ControllerConfig_GetVoltageMax();
    }

    if (g_cfg.limits.overvoltage_threshold <= 0.0f)
    {
        g_cfg.limits.overvoltage_threshold = 1.20f * g_cfg.limits.voltage_supply;
    }

    if (g_cfg.limits.undervoltage_threshold <= 0.0f)
    {
        g_cfg.limits.undervoltage_threshold = 0.70f * g_cfg.limits.voltage_supply;
    }
}

void ControllerConfig_Init(const ControllerConfig_t *profile)
{
    if (profile == NULL)
    {
        return;
    }

    memcpy(&s_default_cfg, profile, sizeof(ControllerConfig_t));
    memcpy(&g_cfg, profile, sizeof(ControllerConfig_t));
    ControllerConfig_FinalizeDefaults();
    s_dirty_mask = CFG_DIRTY_NONE;

    printf("\r\n=== Controller Profile: %s (CAN ID: %u) ===\r\n",
           g_cfg.name ? g_cfg.name : "UNNAMED",
           (unsigned int)g_cfg.node_id);
}

void ControllerConfig_LoadDefaults(void)
{
    memcpy(&g_cfg, &s_default_cfg, sizeof(ControllerConfig_t));
    ControllerConfig_FinalizeDefaults();
    s_dirty_mask = CFG_DIRTY_ALL;
}

uint8_t ControllerConfig_SetParam(uint16_t param_id, uint8_t value_type, const uint8_t value[4], uint8_t out_value[4])
{
    const ParamDesc_t *desc = find_param(param_id);
    if (desc == NULL)
    {
        return CFG_STATUS_ERR_INVALID_ID;
    }

    if (value_type != desc->value_type)
    {
        return CFG_STATUS_ERR_TYPE;
    }

    uint8_t *field_ptr = ((uint8_t *)&g_cfg) + desc->offset;

    if (desc->value_type == CFG_TYPE_FLOAT)
    {
        float fval = 0.0f;
        memcpy(&fval, value, sizeof(float));
        if (isnan(fval) || fval < desc->min_val || fval > desc->max_val)
        {
            return CFG_STATUS_ERR_OUT_OF_RANGE;
        }
        memcpy(field_ptr, &fval, sizeof(float));
        if (out_value != NULL)
        {
            memcpy(out_value, &fval, sizeof(float));
        }
    }
    else if (desc->value_type == CFG_TYPE_UINT32)
    {
        uint32_t uval = 0;
        memcpy(&uval, value, sizeof(uint32_t));
        if ((float)uval < desc->min_val || (float)uval > desc->max_val)
        {
            return CFG_STATUS_ERR_OUT_OF_RANGE;
        }
        if (desc->field_size == 1)
        {
            uint8_t b = (uint8_t)uval;
            memcpy(field_ptr, &b, 1);
        }
        else if (desc->field_size == 2)
        {
            uint16_t h = (uint16_t)uval;
            memcpy(field_ptr, &h, 2);
        }
        else
        {
            memcpy(field_ptr, &uval, 4);
        }
        if (out_value != NULL)
        {
            memcpy(out_value, &uval, sizeof(uint32_t));
        }
    }
    else if (desc->value_type == CFG_TYPE_BOOL)
    {
        bool bval = (value[0] != 0);
        memcpy(field_ptr, &bval, sizeof(bool));
        if (out_value != NULL)
        {
            memset(out_value, 0, 4);
            out_value[0] = bval ? 1U : 0U;
        }
    }
    else
    {
        return CFG_STATUS_ERR_TYPE;
    }

    s_dirty_mask |= desc->dirty_flag;

    // Nie zostawiaj 0.0f w progach auto-wyliczanych (ISR 10 kHz od razu zgłosiłby VBUS_OVERVOLTAGE!)
    if (param_id == 0x0300 || param_id == 0x0301 || param_id == 0x0302 || param_id == 0x0304)
    {
        ControllerConfig_FinalizeDefaults();
    }

    return CFG_STATUS_OK;
}

uint8_t ControllerConfig_GetParam(uint16_t param_id, uint8_t *out_type, uint8_t out_value[4])
{
    const ParamDesc_t *desc = find_param(param_id);
    if (desc == NULL)
    {
        return CFG_STATUS_ERR_INVALID_ID;
    }

    const uint8_t *field_ptr = ((const uint8_t *)&g_cfg) + desc->offset;
    if (out_type != NULL)
    {
        *out_type = desc->value_type;
    }
    if (out_value != NULL)
    {
        memset(out_value, 0, 4);
        if (desc->value_type == CFG_TYPE_FLOAT)
        {
            memcpy(out_value, field_ptr, sizeof(float));
        }
        else if (desc->value_type == CFG_TYPE_UINT32)
        {
            uint32_t uval = 0;
            if (desc->field_size == 1)
            {
                uval = *field_ptr;
            }
            else if (desc->field_size == 2)
            {
                uint16_t h = 0;
                memcpy(&h, field_ptr, 2);
                uval = h;
            }
            else
            {
                memcpy(&uval, field_ptr, 4);
            }
            memcpy(out_value, &uval, sizeof(uint32_t));
        }
        else if (desc->value_type == CFG_TYPE_BOOL)
        {
            bool bval = false;
            memcpy(&bval, field_ptr, sizeof(bool));
            out_value[0] = bval ? 1U : 0U;
        }
    }

    return CFG_STATUS_OK;
}

uint32_t ControllerConfig_ConsumeDirtyMask(void)
{
    uint32_t mask = s_dirty_mask;
    s_dirty_mask = CFG_DIRTY_NONE;
    return mask;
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

void ControllerConfig_Print(void)
{
    printf("\r\n=== Active ControllerConfig (CAN ID: %u, %s) ===\r\n",
           (unsigned int)g_cfg.node_id,
           g_cfg.name ? g_cfg.name : "UNNAMED");
    printf("Encoder: %s | Poles: %u | Kt: %.4f | Kv: %.1f | AlignV: %.2f V\r\n",
           (g_cfg.encoder_type == ENCODER_INCREMENTAL) ? "INCREMENTAL" : "AS5048A",
           (unsigned int)g_cfg.motor.pole_pairs,
           g_cfg.motor.torque_constant_kt,
           g_cfg.motor.velocity_constant_kv,
           g_cfg.motor.align_voltage);
    printf("Gains Id/Iq : Kp=%.4f Ki=%.2f | Kp=%.4f Ki=%.2f\r\n",
           g_cfg.gains.kp_id, g_cfg.gains.ki_id,
           g_cfg.gains.kp_iq, g_cfg.gains.ki_iq);
    printf("Gains Spd/Pos: Kp_v=%.5f Ki_v=%.5f | Kp_p=%.2f Ki_p=%.2f Lim_p=%.2f\r\n",
           g_cfg.gains.kp_speed, g_cfg.gains.ki_speed,
           g_cfg.gains.kp_pos, g_cfg.gains.ki_pos, g_cfg.gains.pos_limit_rad_s);
    printf("Limits      : Vbus=%.2f V (OV=%.2f, UV=%.2f) | Imax=%.2f A | Vmax=%.1f RPM\r\n",
           g_cfg.limits.voltage_supply,
           g_cfg.limits.overvoltage_threshold,
           g_cfg.limits.undervoltage_threshold,
           g_cfg.limits.current_limit_A,
           g_cfg.limits.speed_limit_rpm);
    printf("Temp limits : Motor=%.1f C | MOSFET=%.1f C\r\n",
           g_cfg.limits.motor_max_temp_c,
           g_cfg.limits.mosfet_max_temp_c);
    printf("BrakeChopper: %s | Von=%.2f Vtgt=%.2f Voff=%.2f | Kp=%.2f Ki=%.2f R=%.1f\r\n",
           g_cfg.brake_chopper.enabled ? "ON" : "OFF",
           g_cfg.brake_chopper.v_on,
           g_cfg.brake_chopper.v_target,
           g_cfg.brake_chopper.v_off,
           g_cfg.brake_chopper.kp,
           g_cfg.brake_chopper.ki,
           g_cfg.brake_chopper.r_ohm);
    printf("DRV8353     : CSA=%.0fV/V | OCP=%u | DeadTime=%u | DriveTime=%u\r\n",
           ControllerConfig_GetCurrentSenseGain(),
           (unsigned int)g_cfg.drv8353.ocp_level,
           (unsigned int)g_cfg.drv8353.dead_time,
           (unsigned int)g_cfg.drv8353.drive_time);
    printf("================================================\r\n");
}
