/*
 * drv8353.h
 *
 *  Created on: Jul 17, 2026
 *      Author: Milosz Adamek
 */

#ifndef DRV8353_H
#define DRV8353_H

#include "main.h"
#include "foc_config_types.h"
#include <stdbool.h>

#define DRV8353_STATUS1_FAULT_Msk     (1U << 10) // Logic OR of FAULT status registers, mirrors nFAULT pin
#define DRV8353_STATUS1_VDS_OCP_Msk   (1U << 9)  // VDS overcurrent fault
#define DRV8353_STATUS1_GDF_Msk       (1U << 8)  // Gate drive fault
#define DRV8353_STATUS1_UVLO_Msk      (1U << 7)  // Undervoltage lockout
#define DRV8353_STATUS1_OTSD_Msk      (1U << 6)  // Overtemperature shutdown

// GVDS overcurrent fault on specified mosfet
#define DRV8353_STATUS1_VDS_HA_Msk    (1U << 5)
#define DRV8353_STATUS1_VDS_LA_Msk    (1U << 4)
#define DRV8353_STATUS1_VDS_HB_Msk    (1U << 3)
#define DRV8353_STATUS1_VDS_LB_Msk    (1U << 2)
#define DRV8353_STATUS1_VDS_HC_Msk    (1U << 1)
#define DRV8353_STATUS1_VDS_LC_Msk    (1U << 0)

#define DRV8353_STATUS2_SA_OCP_Msk    (1U << 10) // Overcurrent on phase A sense amplifier
#define DRV8353_STATUS2_SB_OCP_Msk    (1U << 9)  // Overcurrent on phase B sense amplifier
#define DRV8353_STATUS2_SC_OCP_Msk    (1U << 8)  // Overcurrent on phase C sense amplifier
#define DRV8353_STATUS2_OTW_Msk       (1U << 7)  // Overtemperature warning
#define DRV8353_STATUS2_GDUV_Msk      (1U << 6)  // VCP charge pump and/or VGLS undervoltage fault

// Gate drive fault on specified mosfet
#define DRV8353_STATUS1_VGS_HA_Msk    (1U << 5)
#define DRV8353_STATUS1_VGS_LA_Msk    (1U << 4)
#define DRV8353_STATUS1_VGS_HB_Msk    (1U << 3)
#define DRV8353_STATUS1_VGS_LB_Msk    (1U << 2)
#define DRV8353_STATUS1_VGS_HC_Msk    (1U << 1)
#define DRV8353_STATUS1_VGS_LC_Msk    (1U << 0)

// Masks for control settings
#define DRV8353_CLR_FLT_Pos    0U
#define DRV8353_CLR_FLT_Msk    (0x01U << DRV8353_CLR_FLT_Pos)

#define DRV8353_PWM_MODE_Pos   5U
#define DRV8353_PWM_MODE_Msk   (0x03U << DRV8353_PWM_MODE_Pos)

#define DRV8353_CSA_GAIN_Pos   6U
#define DRV8353_CSA_GAIN_Msk   (0x03U << DRV8353_CSA_GAIN_Pos)

#define DRV8353_COAST_Pos      2U
#define DRV8353_COAST_Msk      (1U << DRV8353_COAST_Pos)

#define DRV8353_BRAKE_Pos      1U
#define DRV8353_BRAKE_Msk      (1U << DRV8353_BRAKE_Pos)

#define DRV8353_IDRIVEP_Pos    4U
#define DRV8353_IDRIVEP_Msk    (0x0FU << DRV8353_IDRIVEP_Pos)

#define DRV8353_IDRIVEN_Pos    0U
#define DRV8353_IDRIVEN_Msk    (0x0FU << DRV8353_IDRIVEN_Pos)

#define DRV8353_DEADTIME_Pos   8U
#define DRV8353_DEADTIME_Msk   (0x03U << DRV8353_DEADTIME_Pos)

#define DRV8353_VDS_OCP_Pos    0U
#define DRV8353_VDS_OCP_Msk    (0x0FU << DRV8353_VDS_OCP_Pos)

#define DRV8353_OCP_DEG_Pos    4U
#define DRV8353_OCP_DEG_Msk    (0x03U << DRV8353_OCP_DEG_Pos)
#define DRV8353_OCP_MODE_Pos   6U
#define DRV8353_OCP_MODE_Msk   (0x03U << DRV8353_OCP_MODE_Pos)

#define DRV8353_DRIVETIME_Pos  8U
#define DRV8353_DRIVETIME_Msk  (0x03U << DRV8353_DRIVETIME_Pos)

#define DRV8353_CSA_CAL_Pos    2U
#define DRV8353_CSA_CAL_Msk    (0x07U << DRV8353_CSA_CAL_Pos)

typedef enum {
    DRV8353_OK = 0,
    DRV8353_ERROR = 1
} DRV8353_Status_t;

typedef struct
{
    bool fault;
    bool gate_fault;
    bool overcurrent;
    bool overtemperature;
    bool undervoltage;
} DRV8353_Faults_t;

/* DRV8353_PWM_Mode_t, DRV8353_CSA_Gain_t, DRV8353_IDRIVEP_t, DRV8353_IDRIVEN_t,
 * DRV8353_DeadTime_t, DRV8353_DriveTime_t, DRV8353_VDS_OCP_t, DRV8353_OCP_Deg_t,
 * DRV8353_OCP_Mode_t, and DRV8353_Config_t are defined in motor_driver_config/foc_config_types.h */

typedef enum{
    DRV8353_REG_STATUS1         = 0x00,
    DRV8353_REG_STATUS2         = 0x01,
    DRV8353_REG_DRIVER_CONTROL  = 0x02,
    DRV8353_REG_GATE_DRIVE_HS   = 0x03,
    DRV8353_REG_GATE_DRIVE_LS   = 0x04,
    DRV8353_REG_OCP_CONTROL     = 0x05,
    DRV8353_REG_CSA_CONTROL     = 0x06,
    DRV8353_REG_DRIVER_CONF     = 0x07,
} DRV8353_Register_t;

typedef enum
{
    DRV_OUTPUT_RUN = 0,
    DRV_OUTPUT_COAST,
    DRV_OUTPUT_BRAKE
} DRV8353_OutputState_t;

typedef struct {

    TIM_HandleTypeDef *htim;

    SPI_HandleTypeDef *hspi;

    GPIO_TypeDef *cs_port;
    uint16_t cs_pin;

    GPIO_TypeDef *enable_port;
    uint16_t enable_pin;

    GPIO_TypeDef *fault_port;
    uint16_t fault_pin;

    bool initialized;

    DRV8353_Faults_t faults;

} DRV8353_HandleTypeDef;

void DRV8353_PrintFaults(DRV8353_Faults_t *faults);

void DRV8353_PrintPWMMode(DRV8353_HandleTypeDef *drv);

DRV8353_Status_t DRV8353_Init(DRV8353_HandleTypeDef *drv, SPI_HandleTypeDef *hspi, TIM_HandleTypeDef *htim, DRV8353_PWM_Mode_t pwm_mode);

DRV8353_Status_t DRV8353_InitConfig(DRV8353_HandleTypeDef *drv, DRV8353_Config_t *config);

DRV8353_Status_t DRV8353_VerifyConfig(DRV8353_HandleTypeDef *drv, DRV8353_Config_t *cfg);

DRV8353_Status_t DRV8353_WriteRegister(DRV8353_HandleTypeDef *drv, DRV8353_Register_t reg, uint16_t data);

DRV8353_Status_t DRV8353_ReadRegister(DRV8353_HandleTypeDef *drv, DRV8353_Register_t reg, uint16_t *data);

DRV8353_Status_t DRV8353_Enable(DRV8353_HandleTypeDef *drv);

DRV8353_Status_t DRV8353_Disable(DRV8353_HandleTypeDef *drv);

DRV8353_Status_t DRV8353_CheckFaultPin(DRV8353_HandleTypeDef *drv);

DRV8353_Status_t DRV8353_GetFaults(DRV8353_HandleTypeDef *drv, DRV8353_Faults_t *faults);

DRV8353_Status_t DRV8353_ClearFaults(DRV8353_HandleTypeDef *drv);

DRV8353_Status_t DRV8353_SetPWMMode(DRV8353_HandleTypeDef *drv, DRV8353_PWM_Mode_t pwm_mode);

DRV8353_Status_t DRV8353_SetAmplifierGain(DRV8353_HandleTypeDef *drv, DRV8353_CSA_Gain_t gain);

DRV8353_Status_t DRV8353_SetDeadTime(DRV8353_HandleTypeDef *drv, DRV8353_DeadTime_t dead_time);

DRV8353_Status_t DRV8353_SetOvercurrentProtection(DRV8353_HandleTypeDef *drv, DRV8353_VDS_OCP_t ocp, DRV8353_OCP_Mode_t ocp_mode, DRV8353_OCP_Deg_t ocp_deg);

DRV8353_Status_t DRV8353_SetGateDriveCurrent(DRV8353_HandleTypeDef *drv, DRV8353_IDRIVEP_t idrivep_hs, DRV8353_IDRIVEN_t idriven_hs, DRV8353_IDRIVEP_t idrivep_ls, DRV8353_IDRIVEN_t idriven_ls, DRV8353_DriveTime_t drive_time);

DRV8353_Status_t DRV8353_SetOutputState(DRV8353_HandleTypeDef *drv, DRV8353_OutputState_t state);

DRV8353_Status_t DRV8353_SetCalibrationMode(DRV8353_HandleTypeDef *drv, bool enable);

static inline void DRV8353_CS_LOW(DRV8353_HandleTypeDef *drv)  { drv->cs_port->BSRR = ((uint32_t)drv->cs_pin << 16U); }

static inline void DRV8353_CS_HIGH(DRV8353_HandleTypeDef *drv) { drv->cs_port->BSRR = drv->cs_pin; }

#endif /* DRV8353_H */
