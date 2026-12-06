/*
 * controller_config.c
 *
 * Runtime configuration storage, parameter descriptor table (generated from
 * motor_driver_config/foc_param_defs.h), and helpers for BLDC FOC controller.
 */

#include "controller_config.h"
#include "math_consts.h"
#include "main.h"
#include <stddef.h>
#include <string.h>
#include <stdio.h>
#include <math.h>

/* Last 4 KB of 512 KB STM32G474RE Flash (reserved in STM32G474XX_FLASH.ld) */
#define CFG_FLASH_ADDR     0x0807F000UL
#define CFG_FLASH_MAGIC    0x464F4331UL  /* "FOC1" */
#define CFG_FLASH_VERSION  3U

typedef struct
{
    uint32_t           magic;
    uint16_t           version;
    uint16_t           payload_size;
    ControllerConfig_t cfg;
    uint32_t           crc32;
} FlashConfigPayload_t;

#define CFG_FLASH_PADDED_SIZE (((sizeof(FlashConfigPayload_t) + 7U) / 8U) * 8U)

typedef union __attribute__((aligned(8)))
{
    FlashConfigPayload_t fields;
    uint64_t             dwords[CFG_FLASH_PADDED_SIZE / 8U];
    uint8_t              bytes[CFG_FLASH_PADDED_SIZE];
} FlashConfigStorage_t;

_Static_assert((sizeof(FlashConfigStorage_t) % 8U) == 0U, "FlashConfigStorage_t must be 8-byte aligned");
_Static_assert(sizeof(FlashConfigStorage_t) <= 2048U, "FlashConfigStorage_t must fit in a single 2 KB Flash page");

ControllerConfig_t g_cfg;
static ControllerConfig_t s_default_cfg;
static uint32_t s_dirty_mask = CFG_DIRTY_NONE;
static bool s_speed_limit_auto = true;
static bool s_loaded_from_flash = false;

static uint32_t prv_crc32(const uint8_t *data, size_t len)
{
    uint32_t crc = 0xFFFFFFFFUL;
    for (size_t i = 0; i < len; i++)
    {
        crc ^= (uint32_t)data[i];
        for (int bit = 0; bit < 8; bit++)
        {
            if (crc & 1UL)
            {
                crc = (crc >> 1) ^ 0xEDB88320UL;
            }
            else
            {
                crc >>= 1;
            }
        }
    }
    return ~crc;
}

static void prv_fill_erase_init(FLASH_EraseInitTypeDef *erase)
{
    erase->TypeErase = FLASH_TYPEERASE_PAGES;
    erase->NbPages   = 1U;
#if defined(FLASH_OPTR_DBANK)
    if (READ_BIT(FLASH->OPTR, FLASH_OPTR_DBANK) != 0U)
    {
        /* Dual-bank mode (256 KB + 256 KB, 2 KB pages): 0x0807F000 = Bank 2, Page 126 */
        erase->Banks = FLASH_BANK_2;
        erase->Page  = (CFG_FLASH_ADDR - (FLASH_BASE + 0x40000UL)) / FLASH_PAGE_SIZE;
    }
    else
    {
        /* Single-bank mode (512 KB, 4 KB pages): 0x0807F000 = Bank 1, Page 127 */
        erase->Banks = FLASH_BANK_1;
        erase->Page  = (CFG_FLASH_ADDR - FLASH_BASE) / FLASH_PAGE_SIZE_128_BITS;
    }
#else
    erase->Banks = FLASH_BANK_1;
    erase->Page  = (CFG_FLASH_ADDR - FLASH_BASE) / FLASH_PAGE_SIZE;
#endif
}

static void prv_build_flash_record(FlashConfigStorage_t *out, const ControllerConfig_t *cfg)
{
    memset(out, 0, sizeof(*out));
    out->fields.magic        = CFG_FLASH_MAGIC;
    out->fields.version      = CFG_FLASH_VERSION;
    out->fields.payload_size = (uint16_t)sizeof(ControllerConfig_t);
    out->fields.cfg          = *cfg;
    out->fields.cfg.name     = NULL; /* Never store raw pointer to .rodata */
    out->fields.crc32        = prv_crc32(out->bytes, offsetof(FlashConfigPayload_t, crc32));
}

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

static const ParamDesc_t s_param_table[] = {
#define X(name, id, field, vtype, dflag, minv, maxv, cli) \
    { (uint16_t)(id), (uint16_t)offsetof(ControllerConfig_t, field), \
      (uint8_t)sizeof(((ControllerConfig_t *)0)->field), (uint8_t)(vtype), (dflag), (minv), (maxv) },
    FOC_PARAM_LIST(X)
#undef X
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
    if (g_cfg.encoder_inc.ppr == 0U)
    {
        g_cfg.encoder_inc.ppr = 2048U;
    }

    if (g_cfg.encoder_inc.quadrature_mult == 0U)
    {
        g_cfg.encoder_inc.quadrature_mult = 4U;
    }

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

    ControllerConfig_t flash_cfg;
    if (ControllerConfig_LoadFromFlash(&flash_cfg))
    {
        memcpy(&g_cfg, &flash_cfg, sizeof(ControllerConfig_t));
        g_cfg.node_id = s_default_cfg.node_id; /* Keep compile-time CAN Node ID */
        g_cfg.name    = "FLASH (saved)";
        s_loaded_from_flash = true;
    }
    else
    {
        memcpy(&g_cfg, profile, sizeof(ControllerConfig_t));
        s_loaded_from_flash = false;
    }

    s_speed_limit_auto = (g_cfg.limits.speed_limit_rpm <= 0.0f);
    ControllerConfig_FinalizeDefaults();
    s_dirty_mask = CFG_DIRTY_NONE;

    printf("\r\n=== Controller Profile: %s (CAN ID: %u, source: %s) ===\r\n",
           g_cfg.name ? g_cfg.name : "UNNAMED",
           (unsigned int)g_cfg.node_id,
           s_loaded_from_flash ? "FLASH" : "DEFAULT");
}

bool ControllerConfig_LoadFromFlash(ControllerConfig_t *out_cfg)
{
    if (out_cfg == NULL)
    {
        return false;
    }

    FlashConfigStorage_t storage;
    memcpy(&storage, (const void *)CFG_FLASH_ADDR, sizeof(storage));

    if (storage.fields.magic != CFG_FLASH_MAGIC ||
        storage.fields.version != CFG_FLASH_VERSION ||
        storage.fields.payload_size != (uint16_t)sizeof(ControllerConfig_t))
    {
        return false;
    }

    uint32_t expected_crc = prv_crc32(storage.bytes, offsetof(FlashConfigPayload_t, crc32));
    if (storage.fields.crc32 != expected_crc)
    {
        return false;
    }

    *out_cfg = storage.fields.cfg;
    out_cfg->name = "FLASH (saved)";
    return true;
}

uint8_t ControllerConfig_SaveToFlash(void)
{
    FlashConfigStorage_t storage;
    prv_build_flash_record(&storage, &g_cfg);

    /* Skip erase/write if Flash already contains identical record */
    if (memcmp((const void *)CFG_FLASH_ADDR, &storage, sizeof(storage)) == 0)
    {
        s_loaded_from_flash = true;
        printf("FLASH: Config unchanged, skipping write.\r\n");
        return (uint8_t)CAN_PARAM_OK;
    }

    if (HAL_FLASH_Unlock() != HAL_OK)
    {
        return (uint8_t)CAN_PARAM_ERR_HW;
    }

    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS);

    FLASH_EraseInitTypeDef erase = {0};
    prv_fill_erase_init(&erase);
    uint32_t page_error = 0U;

    HAL_StatusTypeDef hal_st = HAL_FLASHEx_Erase(&erase, &page_error);
    if (hal_st == HAL_OK)
    {
        for (size_t i = 0; i < (sizeof(storage.dwords) / sizeof(storage.dwords[0])); i++)
        {
            hal_st = HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD,
                                       CFG_FLASH_ADDR + (uint32_t)(i * 8U),
                                       storage.dwords[i]);
            if (hal_st != HAL_OK)
            {
                break;
            }
        }
    }

    HAL_FLASH_Lock();

    if (hal_st != HAL_OK || memcmp((const void *)CFG_FLASH_ADDR, &storage, sizeof(storage)) != 0)
    {
        printf("FLASH: Save FAILED (hal=%d, page_err=0x%lX)\r\n", (int)hal_st, (unsigned long)page_error);
        return (uint8_t)CAN_PARAM_ERR_HW;
    }

    s_loaded_from_flash = true;
    g_cfg.name = "FLASH (saved)";
    printf("FLASH: Saved full config (%u bytes, CRC=0x%08lX)\r\n",
           (unsigned int)sizeof(storage), (unsigned long)storage.fields.crc32);
    return (uint8_t)CAN_PARAM_OK;
}

uint8_t ControllerConfig_EraseFlash(void)
{
    if (HAL_FLASH_Unlock() != HAL_OK)
    {
        return (uint8_t)CAN_PARAM_ERR_HW;
    }

    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS);

    FLASH_EraseInitTypeDef erase = {0};
    prv_fill_erase_init(&erase);
    uint32_t page_error = 0U;

    HAL_StatusTypeDef hal_st = HAL_FLASHEx_Erase(&erase, &page_error);
    HAL_FLASH_Lock();

    if (hal_st != HAL_OK)
    {
        printf("FLASH: Erase FAILED (hal=%d, page_err=0x%lX)\r\n", (int)hal_st, (unsigned long)page_error);
        return (uint8_t)CAN_PARAM_ERR_HW;
    }

    s_loaded_from_flash = false;
    printf("FLASH: Config page erased.\r\n");
    return (uint8_t)CAN_PARAM_OK;
}

bool ControllerConfig_IsLoadedFromFlash(void)
{
    return s_loaded_from_flash;
}

void ControllerConfig_LoadDefaults(void)
{
    memcpy(&g_cfg, &s_default_cfg, sizeof(ControllerConfig_t));
    s_speed_limit_auto = (s_default_cfg.limits.speed_limit_rpm <= 0.0f);
    ControllerConfig_FinalizeDefaults();
    s_dirty_mask = CFG_DIRTY_ALL;
}

void ControllerConfig_LoadProfileRAM(const ControllerConfig_t *profile)
{
    if (profile == NULL)
    {
        return;
    }

    uint8_t keep_node_id = g_cfg.node_id;
    memcpy(&g_cfg, profile, sizeof(ControllerConfig_t));
    g_cfg.node_id = keep_node_id;
    s_speed_limit_auto = (profile->limits.speed_limit_rpm <= 0.0f);
    ControllerConfig_FinalizeDefaults();
    s_dirty_mask = CFG_DIRTY_ALL;
}

uint8_t ControllerConfig_SetParam(uint16_t param_id, uint8_t value_type, const uint8_t value[4], uint8_t out_value[4])
{
    const ParamDesc_t *desc = find_param(param_id);
    if (desc == NULL)
    {
        return (uint8_t)CAN_PARAM_ERR_INVALID_ID;
    }

    if (value_type != desc->value_type)
    {
        return (uint8_t)CAN_PARAM_ERR_TYPE;
    }

    uint8_t *field_ptr = ((uint8_t *)&g_cfg) + desc->offset;

    if (desc->value_type == (uint8_t)CAN_PARAM_FLOAT)
    {
        float fval = 0.0f;
        memcpy(&fval, value, sizeof(float));
        if (isnan(fval) || fval < desc->min_val || fval > desc->max_val)
        {
            return (uint8_t)CAN_PARAM_ERR_OUT_OF_RANGE;
        }

        // Wylicz auto-progi PRZED zapisem do g_cfg (ISR 10 kHz nie zobaczy chwilowego 0.0f)
        if (param_id == CAN_PARAM_LIMIT_OVERVOLTAGE && fval <= 0.0f)
        {
            fval = 1.20f * g_cfg.limits.voltage_supply;
        }
        else if (param_id == CAN_PARAM_LIMIT_UNDERVOLTAGE && fval <= 0.0f)
        {
            fval = 0.70f * g_cfg.limits.voltage_supply;
        }
        else if (param_id == CAN_PARAM_LIMIT_SPEED_RPM)
        {
            s_speed_limit_auto = (fval <= 0.0f);
            if (s_speed_limit_auto && g_cfg.motor.velocity_constant_kv > 0.0f)
            {
                fval = 0.75f * g_cfg.motor.velocity_constant_kv * ControllerConfig_GetVoltageMax();
            }
        }

        memcpy(field_ptr, &fval, sizeof(float));
        if (out_value != NULL)
        {
            memcpy(out_value, &fval, sizeof(float));
        }
    }
    else if (desc->value_type == (uint8_t)CAN_PARAM_UINT32)
    {
        uint32_t uval = 0;
        memcpy(&uval, value, sizeof(uint32_t));
        if ((float)uval < desc->min_val || (float)uval > desc->max_val)
        {
            return (uint8_t)CAN_PARAM_ERR_OUT_OF_RANGE;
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
    else if (desc->value_type == (uint8_t)CAN_PARAM_BOOL)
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
        return (uint8_t)CAN_PARAM_ERR_TYPE;
    }

    s_dirty_mask |= desc->dirty_flag;

    // Po zmianie voltage_supply przelicz automatycznie progi OV/UV (oraz auto speed_limit)
    if (param_id == CAN_PARAM_LIMIT_VOLTAGE_SUPPLY)
    {
        g_cfg.limits.overvoltage_threshold  = 1.20f * g_cfg.limits.voltage_supply;
        g_cfg.limits.undervoltage_threshold = 0.70f * g_cfg.limits.voltage_supply;
        if (s_speed_limit_auto && g_cfg.motor.velocity_constant_kv > 0.0f)
        {
            g_cfg.limits.speed_limit_rpm = 0.75f * g_cfg.motor.velocity_constant_kv * ControllerConfig_GetVoltageMax();
        }
    }
    else if (param_id == CAN_PARAM_MOTOR_KV && s_speed_limit_auto && g_cfg.motor.velocity_constant_kv > 0.0f)
    {
        g_cfg.limits.speed_limit_rpm = 0.75f * g_cfg.motor.velocity_constant_kv * ControllerConfig_GetVoltageMax();
    }

    return (uint8_t)CAN_PARAM_OK;
}

uint8_t ControllerConfig_GetParam(uint16_t param_id, uint8_t *out_type, uint8_t out_value[4])
{
    const ParamDesc_t *desc = find_param(param_id);
    if (desc == NULL)
    {
        return (uint8_t)CAN_PARAM_ERR_INVALID_ID;
    }

    const uint8_t *field_ptr = ((const uint8_t *)&g_cfg) + desc->offset;
    if (out_type != NULL)
    {
        *out_type = desc->value_type;
    }
    if (out_value != NULL)
    {
        memset(out_value, 0, 4);
        if (desc->value_type == (uint8_t)CAN_PARAM_FLOAT)
        {
            memcpy(out_value, field_ptr, sizeof(float));
        }
        else if (desc->value_type == (uint8_t)CAN_PARAM_UINT32)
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
        else if (desc->value_type == (uint8_t)CAN_PARAM_BOOL)
        {
            bool bval = false;
            memcpy(&bval, field_ptr, sizeof(bool));
            out_value[0] = bval ? 1U : 0U;
        }
    }

    return (uint8_t)CAN_PARAM_OK;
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
    printf("Encoder: %s (PPR=%lu x%u -> CPR=%lu) | Poles: %u | Kt: %.4f | Kv: %.1f | AlignV: %.2f V | InvertDir: %s\r\n",
           (g_cfg.encoder_type == ENCODER_INCREMENTAL) ? "INCREMENTAL" : "AS5048A",
           (unsigned long)g_cfg.encoder_inc.ppr,
           (unsigned int)g_cfg.encoder_inc.quadrature_mult,
           (unsigned long)(g_cfg.encoder_inc.ppr * (uint32_t)g_cfg.encoder_inc.quadrature_mult),
           (unsigned int)g_cfg.motor.pole_pairs,
           g_cfg.motor.torque_constant_kt,
           g_cfg.motor.velocity_constant_kv,
           g_cfg.motor.align_voltage,
           g_cfg.motor.invert_direction ? "YES" : "NO");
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
