/*
 * controller_config.h
 *
 * Runtime configuration structure for BLDC FOC controller.
 * Supports runtime parameter updates (e.g. via CAN) via a descriptor table.
 */

#ifndef INC_CONTROLLER_CONFIG_H_
#define INC_CONTROLLER_CONFIG_H_

#include <stdint.h>
#include <stdbool.h>
#include "encoder_types.h"
#include "drv8353.h"

typedef struct
{
    uint8_t pole_pairs;
    float   torque_constant_kt;      // Nm/A
    float   velocity_constant_kv;    // RPM/V
    float   align_voltage;           // V (voltage applied during sensor alignment)
} MotorParams_t;

typedef struct
{
    float kp_id;
    float ki_id;
    float kp_iq;
    float ki_iq;

    float kp_speed;
    float ki_speed;

    float kp_pos;
    float ki_pos;
    float pos_limit_rad_s;           // max velocity command from position loop [rad/s]

    float kp_fw;
    float ki_fw;
    float limit_fw;
} ControlGains_t;

typedef struct
{
    float voltage_supply;            // Nominal Vbus [V]
    float overvoltage_threshold;     // Overvoltage trip [V]
    float undervoltage_threshold;    // Undervoltage trip [V]
    float current_limit_A;           // Phase current / Iq limit [A]
    float speed_limit_rpm;           // Speed limit [RPM]
    float motor_max_temp_c;          // Motor overtemp trip [degC]
    float mosfet_max_temp_c;         // MOSFET overtemp trip [degC]
} LimitsConfig_t;

typedef struct
{
    bool  enabled;
    float duty_max;
    float v_on;
    float v_target;
    float v_off;
    float temp_max_trip;
    float temp_hyst;
    float kp;
    float ki;
    float r_ohm;
} BrakeChopperConfig_t;

typedef struct
{
    uint8_t              node_id;        // CAN Node ID (1..63)
    const char          *name;           // Human-readable node/profile name
    EncoderType_t        encoder_type;   // ENCODER_INCREMENTAL / ENCODER_AS5048A_ABSOLUTE
    MotorParams_t        motor;
    ControlGains_t       gains;
    LimitsConfig_t       limits;
    BrakeChopperConfig_t brake_chopper;
    DRV8353_Config_t     drv8353;
} ControllerConfig_t;

/* Dirty flags indicating which subsystems need re-initialization on Apply */
#define CFG_DIRTY_NONE       0U
#define CFG_DIRTY_GAINS      (1U << 0)
#define CFG_DIRTY_LIMITS     (1U << 1)
#define CFG_DIRTY_BRAKE      (1U << 2)
#define CFG_DIRTY_DRV8353    (1U << 3)
#define CFG_DIRTY_ENCODER    (1U << 4)
#define CFG_DIRTY_ALIGNMENT  (1U << 5)
#define CFG_DIRTY_ALL        (CFG_DIRTY_GAINS | CFG_DIRTY_LIMITS | CFG_DIRTY_BRAKE | \
                              CFG_DIRTY_DRV8353 | CFG_DIRTY_ENCODER | CFG_DIRTY_ALIGNMENT)

/* Value types & status codes matching stm32_can_lib/can_params.h */
#define CFG_TYPE_FLOAT       0U
#define CFG_TYPE_UINT32      1U
#define CFG_TYPE_BOOL        2U

#define CFG_STATUS_OK               0U
#define CFG_STATUS_ERR_INVALID_ID   1U
#define CFG_STATUS_ERR_NOT_IDLE     2U
#define CFG_STATUS_ERR_OUT_OF_RANGE 3U
#define CFG_STATUS_ERR_TYPE         4U
#define CFG_STATUS_ERR_HW           5U

extern ControllerConfig_t g_cfg;

void ControllerConfig_Init(const ControllerConfig_t *profile);
void ControllerConfig_FinalizeDefaults(void);
void ControllerConfig_LoadDefaults(void);
void ControllerConfig_Print(void);

uint8_t ControllerConfig_SetParam(uint16_t param_id, uint8_t value_type, const uint8_t value[4], uint8_t out_value[4]);
uint8_t ControllerConfig_GetParam(uint16_t param_id, uint8_t *out_type, uint8_t out_value[4]);
uint32_t ControllerConfig_ConsumeDirtyMask(void);

float ControllerConfig_GetCurrentSenseGain(void);
float ControllerConfig_GetVoltageMax(void);

#endif /* INC_CONTROLLER_CONFIG_H_ */
