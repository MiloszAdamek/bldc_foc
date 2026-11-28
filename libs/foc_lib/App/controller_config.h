/*
 * controller_config.h
 *
 * Runtime configuration structure for BLDC FOC controller.
 * Replaces compile-time #ifdef motor/node macros so all nodes share
 * identical foc_lib code and parameters can be updated at runtime (e.g. via CAN).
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

extern ControllerConfig_t g_cfg;

void ControllerConfig_Init(const ControllerConfig_t *profile);
float ControllerConfig_GetCurrentSenseGain(void);
float ControllerConfig_GetVoltageMax(void);

#endif /* INC_CONTROLLER_CONFIG_H_ */
