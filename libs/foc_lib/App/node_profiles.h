/*
 * node_profiles.h
 *
 * Central configuration of all 5 BLDC FOC controller nodes.
 * Select the active profile via CMake preset (-DNODE_PROFILE=NODE_PROFILE_1..5).
 */

#ifndef INC_NODE_PROFILES_H_
#define INC_NODE_PROFILES_H_

#include "controller_config.h"
#include "math_consts.h"

/* =========================================================================
 * Wspólne szablony konfiguracji sprzętowej DRV8353 (używane w profilach)
 * ========================================================================= */

#define DRV8353_CFG_HIGH_POWER_20V                                 \
    {                                                              \
        .pwm_mode   = DRV8353_PWM_MODE_3PWM,                       \
        .csa_gain   = DRV8353_CSA_GAIN_20V,                        \
        .idrivep_hs = DRV8353_IDRIVEP_300mA,                       \
        .idriven_hs = DRV8353_IDRIVEN_600mA,                       \
        .idrivep_ls = DRV8353_IDRIVEP_300mA,                       \
        .idriven_ls = DRV8353_IDRIVEN_600mA,                       \
        .drive_time = DRV8353_DRIVETIME_4000ns,                    \
        .dead_time  = DRV8353_DEADTIME_200ns,                      \
        .ocp_level  = DRV8353_VDS_OCP_300mV,                       \
        .ocp_mode   = DRV8353_OCP_MODE_LATCHED,                    \
        .ocp_deg    = DRV8353_OCP_DEG_8us                          \
    }

#define DRV8353_CFG_LOW_POWER_40V                                  \
    {                                                              \
        .pwm_mode   = DRV8353_PWM_MODE_3PWM,                       \
        .csa_gain   = DRV8353_CSA_GAIN_40V,                        \
        .idrivep_hs = DRV8353_IDRIVEP_150mA,                       \
        .idriven_hs = DRV8353_IDRIVEN_300mA,                       \
        .idrivep_ls = DRV8353_IDRIVEP_150mA,                       \
        .idriven_ls = DRV8353_IDRIVEN_300mA,                       \
        .drive_time = DRV8353_DRIVETIME_1000ns,                    \
        .dead_time  = DRV8353_DEADTIME_100ns,                      \
        .ocp_level  = DRV8353_VDS_OCP_60mV,                        \
        .ocp_mode   = DRV8353_OCP_MODE_LATCHED,                    \
        .ocp_deg    = DRV8353_OCP_DEG_4us                          \
    }

/* =========================================================================
 * Szablony brake choppera (25V lab PSU vs 13S Li-Ion)
 * ========================================================================= */

#define BRAKE_CHOPPER_DISABLED                                     \
    { .enabled = false }

#define BRAKE_CHOPPER_LAB_25V                                      \
    {                                                              \
        .enabled       = true,                                     \
        .duty_max      = 0.95f,                                    \
        .v_on          = 26.2f,                                    \
        .v_target      = 25.8f,                                    \
        .v_off         = 25.6f,                                    \
        .temp_max_trip = 100.0f,                                   \
        .temp_hyst     = 10.0f,                                    \
        .kp            = 0.45f,                                    \
        .ki            = 0.00f,                                    \
        .r_ohm         = 8.0f                                      \
    }

#define BRAKE_CHOPPER_BATTERY_13S                                  \
    {                                                              \
        .enabled       = true,                                     \
        .duty_max      = 0.95f,                                    \
        .v_on          = 55.2f,                                    \
        .v_target      = 54.8f,                                    \
        .v_off         = 54.6f,                                    \
        .temp_max_trip = 100.0f,                                   \
        .temp_hyst     = 10.0f,                                    \
        .kp            = 0.45f,                                    \
        .ki            = 0.00f,                                    \
        .r_ohm         = 8.0f                                      \
    }

/* =========================================================================
 * Profile sterowników (do dostosowania pod konkretne node_id i sprzęt)
 * ========================================================================= */

/* NODE 1: */
static const ControllerConfig_t PROFILE_NODE_1 = {
    .node_id      = 1,
    .name         = "NODE_1 (M8325S template)",
    .encoder_type = ENCODER_INCREMENTAL,
    .motor = {
        .pole_pairs           = 20,
        .torque_constant_kt   = 0.083f,
        .velocity_constant_kv = 100.0f,
        .align_voltage        = 0.5f,
    },
    .gains = {
        .kp_id           = 0.008f,
        .ki_id           = 10.0f,
        .kp_iq           = 0.008f,
        .ki_iq           = 10.0f,
        .kp_speed        = 0.00089f,
        .ki_speed        = 0.001f,
        .kp_pos          = 10.0f,
        .ki_pos          = 2.0f,
        .pos_limit_rad_s = 1000.0f * 2.0f * (float)M_PI / 60.0f,
        .kp_fw           = 0.09155f,
        .ki_fw           = 1500.0f,
        .limit_fw        = 0.5f,
    },
    .limits = {
        .voltage_supply         = 25.0f,
        .overvoltage_threshold  = 0.0f, // 0 = auto (1.20 * voltage_supply)
        .undervoltage_threshold = 0.0f, // 0 = auto (0.70 * voltage_supply)
        .current_limit_A        = 10.0f,
        .speed_limit_rpm        = 0.0f, // 0 = auto (0.75 * Kv * Vmax)
        .motor_max_temp_c       = 60.0f,
        .mosfet_max_temp_c      = 70.0f,
    },
    .brake_chopper = BRAKE_CHOPPER_LAB_25V,
    .drv8353       = DRV8353_CFG_HIGH_POWER_20V,
};

/* NODE 2: */
static const ControllerConfig_t PROFILE_NODE_2 = {
    .node_id      = 2,
    .name         = "NODE_2 (M8325S template)",
    .encoder_type = ENCODER_INCREMENTAL,
    .motor = {
        .pole_pairs           = 20,
        .torque_constant_kt   = 0.083f,
        .velocity_constant_kv = 100.0f,
        .align_voltage        = 0.5f,
    },
    .gains = {
        .kp_id           = 0.008f,
        .ki_id           = 10.0f,
        .kp_iq           = 0.008f,
        .ki_iq           = 10.0f,
        .kp_speed        = 0.00089f,
        .ki_speed        = 0.001f,
        .kp_pos          = 10.0f,
        .ki_pos          = 2.0f,
        .pos_limit_rad_s = 1000.0f * 2.0f * (float)M_PI / 60.0f,
        .kp_fw           = 0.09155f,
        .ki_fw           = 1500.0f,
        .limit_fw        = 0.5f,
    },
    .limits = {
        .voltage_supply         = 25.0f,
        .overvoltage_threshold  = 0.0f, // 0 = auto (1.20 * voltage_supply)
        .undervoltage_threshold = 0.0f, // 0 = auto (0.70 * voltage_supply)
        .current_limit_A        = 10.0f,
        .speed_limit_rpm        = 0.0f, // 0 = auto (0.75 * Kv * Vmax)
        .motor_max_temp_c       = 60.0f,
        .mosfet_max_temp_c      = 70.0f,
    },
    .brake_chopper = BRAKE_CHOPPER_LAB_25V,
    .drv8353       = DRV8353_CFG_HIGH_POWER_20V,
};


/* NODE 3: */
static const ControllerConfig_t PROFILE_NODE_3 = {
    .node_id      = 3,
    .name         = "NODE_3 (M8325S template)",
    .encoder_type = ENCODER_INCREMENTAL,
    .motor = {
        .pole_pairs           = 20,
        .torque_constant_kt   = 0.083f,
        .velocity_constant_kv = 100.0f,
        .align_voltage        = 0.5f,
    },
    .gains = {
        .kp_id           = 0.008f,
        .ki_id           = 10.0f,
        .kp_iq           = 0.008f,
        .ki_iq           = 10.0f,
        .kp_speed        = 0.00089f,
        .ki_speed        = 0.001f,
        .kp_pos          = 10.0f,
        .ki_pos          = 2.0f,
        .pos_limit_rad_s = 1000.0f * 2.0f * (float)M_PI / 60.0f,
        .kp_fw           = 0.09155f,
        .ki_fw           = 1500.0f,
        .limit_fw        = 0.5f,
    },
    .limits = {
        .voltage_supply         = 25.0f,
        .overvoltage_threshold  = 0.0f, // 0 = auto (1.20 * voltage_supply)
        .undervoltage_threshold = 0.0f, // 0 = auto (0.70 * voltage_supply)
        .current_limit_A        = 10.0f,
        .speed_limit_rpm        = 0.0f, // 0 = auto (0.75 * Kv * Vmax)
        .motor_max_temp_c       = 60.0f,
        .mosfet_max_temp_c      = 70.0f,
    },
    .brake_chopper = BRAKE_CHOPPER_LAB_25V,
    .drv8353       = DRV8353_CFG_HIGH_POWER_20V,
};

/* NODE 4: */
static const ControllerConfig_t PROFILE_NODE_4 = {
    .node_id      = 4,
    .name         = "NODE_4",
    .encoder_type = ENCODER_INCREMENTAL,
    .motor = {
        .pole_pairs           = 20,
        .torque_constant_kt   = 0.083f,
        .velocity_constant_kv = 100.0f,
        .align_voltage        = 0.5f,
    },
    .gains = {
        .kp_id           = 0.008f,
        .ki_id           = 10.0f,
        .kp_iq           = 0.008f,
        .ki_iq           = 10.0f,
        .kp_speed        = 0.00089f,
        .ki_speed        = 0.001f,
        .kp_pos          = 10.0f,
        .ki_pos          = 2.0f,
        .pos_limit_rad_s = 1000.0f * 2.0f * (float)M_PI / 60.0f,
        .kp_fw           = 0.09155f,
        .ki_fw           = 1500.0f,
        .limit_fw        = 0.5f,
    },
    .limits = {
        .voltage_supply         = 25.0f,
        .overvoltage_threshold  = 0.0f, // 0 = auto (1.20 * voltage_supply)
        .undervoltage_threshold = 0.0f, // 0 = auto (0.70 * voltage_supply)
        .current_limit_A        = 10.0f,
        .speed_limit_rpm        = 0.0f, // 0 = auto (0.75 * Kv * Vmax)
        .motor_max_temp_c       = 60.0f,
        .mosfet_max_temp_c      = 70.0f,
    },
    .brake_chopper = BRAKE_CHOPPER_LAB_25V,
    .drv8353       = DRV8353_CFG_HIGH_POWER_20V,
};

/* NODE 5: */
static const ControllerConfig_t PROFILE_NODE_5 = {
    .node_id      = 5,
    .name         = "NODE_5",
    .encoder_type = ENCODER_INCREMENTAL,
    .motor = {
        .pole_pairs           = 20,
        .torque_constant_kt   = 0.083f,
        .velocity_constant_kv = 100.0f,
        .align_voltage        = 0.5f,
    },
    .gains = {
        .kp_id           = 0.008f,
        .ki_id           = 10.0f,
        .kp_iq           = 0.008f,
        .ki_iq           = 10.0f,
        .kp_speed        = 0.00089f,
        .ki_speed        = 0.001f,
        .kp_pos          = 10.0f,
        .ki_pos          = 2.0f,
        .pos_limit_rad_s = 1000.0f * 2.0f * (float)M_PI / 60.0f,
        .kp_fw           = 0.09155f,
        .ki_fw           = 1500.0f,
        .limit_fw        = 0.5f,
    },
    .limits = {
        .voltage_supply         = 25.0f,
        .overvoltage_threshold  = 0.0f, // 0 = auto (1.20 * voltage_supply)
        .undervoltage_threshold = 0.0f, // 0 = auto (0.70 * voltage_supply)
        .current_limit_A        = 10.0f,
        .speed_limit_rpm        = 0.0f, // 0 = auto (0.75 * Kv * Vmax)
        .motor_max_temp_c       = 60.0f,
        .mosfet_max_temp_c      = 70.0f,
    },
    .brake_chopper = BRAKE_CHOPPER_LAB_25V,
    .drv8353       = DRV8353_CFG_HIGH_POWER_20V,
};

/* Default configuration for M8325S */
static const ControllerConfig_t PROFILE_M8325S = {
    .node_id      = 1,
    .name         = "M8325S template",
    .encoder_type = ENCODER_INCREMENTAL,
    .motor = {
        .pole_pairs           = 20,
        .torque_constant_kt   = 0.083f,
        .velocity_constant_kv = 100.0f,
        .align_voltage        = 0.5f,
    },
    .gains = {
        .kp_id           = 0.008f,
        .ki_id           = 10.0f,
        .kp_iq           = 0.008f,
        .ki_iq           = 10.0f,
        .kp_speed        = 0.00089f,
        .ki_speed        = 0.001f,
        .kp_pos          = 10.0f,
        .ki_pos          = 2.0f,
        .pos_limit_rad_s = 1000.0f * 2.0f * (float)M_PI / 60.0f,
        .kp_fw           = 0.09155f,
        .ki_fw           = 1500.0f,
        .limit_fw        = 0.5f,
    },
    .limits = {
        .voltage_supply         = 25.0f,
        .overvoltage_threshold  = 0.0f,
        .undervoltage_threshold = 0.0f,
        .current_limit_A        = 10.0f,
        .speed_limit_rpm        = 0.0f,
        .motor_max_temp_c       = 60.0f,
        .mosfet_max_temp_c      = 70.0f,
    },
    .brake_chopper = BRAKE_CHOPPER_LAB_25V,
    .drv8353       = DRV8353_CFG_HIGH_POWER_20V,
};

/* Default configuration for TL50M10 */
static const ControllerConfig_t PROFILE_TL50M10 = {
    .node_id      = 1,
    .name         = "TL50M10 template",
    .encoder_type = ENCODER_AS5048A_ABSOLUTE,
    .motor = {
        .pole_pairs           = 14,
        .torque_constant_kt   = 0.05f,
        .velocity_constant_kv = 130.0f,
        .align_voltage        = 1.5f,
    },
    .gains = {
        .kp_id           = 0.64f,
        .ki_id           = 10.0f,
        .kp_iq           = 0.64f,
        .ki_iq           = 10.0f,
        .kp_speed        = 0.00089f,
        .ki_speed        = 0.001f,
        .kp_pos          = 10.0f,
        .ki_pos          = 2.0f,
        .pos_limit_rad_s = 1000.0f * 2.0f * (float)M_PI / 60.0f,
        .kp_fw           = 0.09155f,
        .ki_fw           = 1500.0f,
        .limit_fw        = 0.5f,
    },
    .limits = {
        .voltage_supply         = 25.0f,
        .overvoltage_threshold  = 0.0f,
        .undervoltage_threshold = 0.0f,
        .current_limit_A        = 10.0f,
        .speed_limit_rpm        = 0.0f,
        .motor_max_temp_c       = 60.0f,
        .mosfet_max_temp_c      = 70.0f,
    },
    .brake_chopper = BRAKE_CHOPPER_DISABLED,
    .drv8353       = DRV8353_CFG_HIGH_POWER_20V,
};

/* Default configuration for GM2804 */
static const ControllerConfig_t PROFILE_GM2804 = {
    .node_id      = 1,
    .name         = "GM2804 template",
    .encoder_type = ENCODER_AS5048A_ABSOLUTE,
    .motor = {
        .pole_pairs           = 7,
        .torque_constant_kt   = 0.0306f,
        .velocity_constant_kv = 168.0f,
        .align_voltage        = 4.0f,
    },
    .gains = {
        .kp_id           = 1.2f,
        .ki_id           = 200.0f,
        .kp_iq           = 1.2f,
        .ki_iq           = 200.0f,
        .kp_speed        = 0.00089f,
        .ki_speed        = 0.001f,
        .kp_pos          = 10.0f,
        .ki_pos          = 2.0f,
        .pos_limit_rad_s = 1000.0f * 2.0f * (float)M_PI / 60.0f,
        .kp_fw           = 0.09155f,
        .ki_fw           = 1500.0f,
        .limit_fw        = 0.5f,
    },
    .limits = {
        .voltage_supply         = 25.0f,
        .overvoltage_threshold  = 0.0f,
        .undervoltage_threshold = 0.0f,
        .current_limit_A        = 5.0f,
        .speed_limit_rpm        = 0.0f,
        .motor_max_temp_c       = 60.0f,
        .mosfet_max_temp_c      = 70.0f,
    },
    .brake_chopper = BRAKE_CHOPPER_DISABLED,
    .drv8353       = DRV8353_CFG_LOW_POWER_40V,
};

/* Default configuration for D5312S */
static const ControllerConfig_t PROFILE_D5312S = {
    .node_id      = 1,
    .name         = "D5312S template",
    .encoder_type = ENCODER_INCREMENTAL,
    .motor = {
        .pole_pairs           = 7,
        .torque_constant_kt   = 0.025f,
        .velocity_constant_kv = 330.0f,
        .align_voltage        = 0.5f,
    },
    .gains = {
        .kp_id           = 0.32f,
        .ki_id           = 5.0f,
        .kp_iq           = 0.32f,
        .ki_iq           = 5.0f,
        .kp_speed        = 0.00089f,
        .ki_speed        = 0.001f,
        .kp_pos          = 10.0f,
        .ki_pos          = 2.0f,
        .pos_limit_rad_s = 1000.0f * 2.0f * (float)M_PI / 60.0f,
        .kp_fw           = 0.09155f,
        .ki_fw           = 1500.0f,
        .limit_fw        = 0.5f,
    },
    .limits = {
        .voltage_supply         = 25.0f,
        .overvoltage_threshold  = 0.0f,
        .undervoltage_threshold = 0.0f,
        .current_limit_A        = 10.0f,
        .speed_limit_rpm        = 0.0f,
        .motor_max_temp_c       = 60.0f,
        .mosfet_max_temp_c      = 70.0f,
    },
    .brake_chopper = BRAKE_CHOPPER_DISABLED,
    .drv8353       = DRV8353_CFG_HIGH_POWER_20V,
};

static inline const ControllerConfig_t *NodeProfiles_GetActive(void)
{
#if defined(NODE_PROFILE_1)
    return &PROFILE_NODE_1;
#elif defined(NODE_PROFILE_2)
    return &PROFILE_NODE_2;
#elif defined(NODE_PROFILE_3)
    return &PROFILE_NODE_3;
#elif defined(NODE_PROFILE_4)
    return &PROFILE_NODE_4;
#elif defined(NODE_PROFILE_5)
    return &PROFILE_NODE_5;
#elif defined(NODE_PROFILE_GM2804)
    return &PROFILE_GM2804;
#elif defined(NODE_PROFILE_TL50M10)
    return &PROFILE_TL50M10;
#elif defined(NODE_PROFILE_D5312S)
    return &PROFILE_D5312S;
#elif defined(NODE_PROFILE_M8325S)
    return &PROFILE_M8325S;
#else
    #error "No NODE_PROFILE_x defined! Select a CMake preset (node1-debug .. node5-debug)."
#endif
}

#endif /* INC_NODE_PROFILES_H_ */
