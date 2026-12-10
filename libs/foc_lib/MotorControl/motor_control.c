/*
 * motor_control.c
 *
 *  Created on: Nov 11, 2025
 *      Author: Milosz Adamek
 */

#include "motor_control.h"
#include "motor_algorithm.h"
#include "motor_alignment.h"
#include "motor_types.h"
#include "motor_control_faults.h"
#include "motor_step_test.h"
#include "config.h"
#include "controller_config.h"
#include "board.h"
#include "foc_loop.h"
#include "speed_control.h"
#include "speed_estimator.h"
#include "position_control.h"
#include "as5048a.h"
#include "encoder.h"
#include "encoder_hub.h"
#include "svpwm.h"
#include "current_sense.h"
// #include "voltage_sense.h"
#include "slow_adc.h"
#include "stdio.h"
#include "string.h"
#include "brake_chopper.h"

#define ENCODER_TIMEOUT_LIMIT 100

volatile bool g_cmd_flag = false; // Flaga ustawiona w przerwaniu TIM, komenda przetwarzana w pętli while()

volatile Motor_References_t g_ref; // Volatile, bo może być modyfikowane w ISR Commander_Process() i w ISR MotorControl_SlowLoopMeasurementsISR()
volatile Motor_Telemetry_t g_telem; // Zapisywane w ISR MotorControl_OnCurrentSampleISR() i odczytywane w ISR MotorControl_SlowLoopMeasurementsISR()

volatile Motor_Limits_t g_limits;

volatile Motor_Stats_t g_stats; // Volatile, bo może być modyfikowane w ISR

static ControlAlgorithm_t active_algorithm;

volatile MotorState_t g_motor_state = STATE_IDLE;
static volatile bool g_calib_requested = false;

/* ISR-safe ring buffer for CAN parameter requests */
#define PARAM_REQ_QUEUE_SIZE 16U

typedef enum
{
    PARAM_REQ_SET = 0,
    PARAM_REQ_GET = 1,
    PARAM_REQ_CMD = 2
} ParamReqKind_t;

typedef struct
{
    uint8_t  kind;
    uint16_t param_id;
    uint8_t  value_type;
    uint8_t  flags;
    uint8_t  value[4];
} ParamReq_t;

static volatile ParamReq_t s_param_queue[PARAM_REQ_QUEUE_SIZE];
static volatile uint8_t s_param_q_head = 0;
static volatile uint8_t s_param_q_tail = 0;
static MotorParam_ResponseCb_t s_param_resp_cb = NULL;

static void MotorControl_ProcessParamQueue(void);

extern volatile MotorFaults_t g_motor_faults;

volatile uint32_t spi_ready_err = 0;
volatile uint32_t spi_ready_ok = 0;

volatile bool speed_loop_enabled = false;
volatile bool position_loop_enabled = false;

extern volatile bool slow_adc_ready;

volatile Motor_Measurements_t meas;
volatile Motor_References_t ref;
volatile Motor_Output_t out;

// Debug - cubemonitor
volatile MonitorData_t monitor_data __attribute__((section(".fixed_logs_section")));

static inline void MotorControl_LogCubeMonitor(const Motor_Measurements_t *meas);
static inline bool MotorControl_BuildMeasurements(Motor_Measurements_t *meas);
static inline void MotorControl_BuildReferences(Motor_References_t *ref);
static void MotorControl_Reset(void);

void MotorControl_Init(BoardHandleTypeDef* p_board)
{
	// === Wybór algorytmu sterowania ===
	active_algorithm = PI_FOC_Create();
	if(active_algorithm.Init) {
        active_algorithm.Init(active_algorithm.ctx);
    }

	HAL_TIM_Base_Start_IT(p_board->htim_speed);
    HAL_TIM_Base_Start_IT(p_board->htim_pos);
    HAL_TIM_Base_Start_IT(p_board->htim_slow_loop);
	SpeedController_Init();
	PositionController_Init(POSITION_UNIT_RAD); // Wybór jednostki w regulatorze pozycji
	SpeedEstimator_Init(SPEED_PERIOD_SEC);
	Board_Init(p_board);
	SVPWM_Init(p_board->htim_pwm);

    // default limits from active ControllerConfig_t
    g_limits = (Motor_Limits_t){
            .speed_limit_rpm = g_cfg.limits.speed_limit_rpm,
            .torque_limit_A  = g_cfg.limits.current_limit_A,
            .torque_limit_Nm = g_cfg.limits.current_limit_A * g_cfg.motor.torque_constant_kt
        };

    g_motor_state = STATE_IDLE;
    MotorControl_Reset();
    Board_StartPeripherals(p_board);
}

static inline void MotorControl_LogCubeMonitor(const Motor_Measurements_t *meas)
{
    monitor_data.current_a      = meas->currents.a;
    monitor_data.current_b      = meas->currents.b;
    monitor_data.current_c      = meas->currents.c;
    monitor_data.theta_el       = meas->theta_el;
    monitor_data.theta_mech     = meas->theta_mech;
    monitor_data.speed          = (float)g_motor_calib.direction * meas->omega_mech_rpm;
    monitor_data.speed_ref      = g_ref.speed_ref;

    monitor_data.id             = g_telem.id_meas;
    monitor_data.iq             = g_telem.iq_meas;
    monitor_data.iq_ref         = g_telem.iq_ref;
    monitor_data.id_ref         = g_telem.id_ref;
    monitor_data.vd_out         = g_telem.vd_out;
    monitor_data.vq_out         = g_telem.vq_out;

    monitor_data.vbus           = meas->v_bus;
    monitor_data.motor_temp     = meas->motor_temp;
    monitor_data.mosfet_temp    = meas->mosfet_temp;

    // Błędy nadrzędnych regulatorów logowane tak jak poprzednio
    // monitor_data.position_err = position_err;
    // monitor_data.position_ref = position_ref;
    // monitor_data.position_reg_out = position_reg_out;
}

void MotorControl_Start(void)
{
    if (g_motor_state == STATE_RUN || g_motor_state == STATE_FAULT || g_motor_state == STATE_ALIGNMENT)
        return;

    if (!MotorAlignment_IsAligned())
    {
        MOTOR_FAULT_SET(g_motor_faults, MOTOR_FAULT_NOT_ALIGNED);
        g_motor_state = STATE_FAULT;
        return;
    }

    Board_StartMotor(&board);
    Board_StartPeripherals(&board);

    if (active_algorithm.Start)
        active_algorithm.Start(active_algorithm.ctx);

    MotorControl_Reset();
    g_motor_state = STATE_RUN;
}

void MotorControl_RequestCalibration(void)
{
    if (g_motor_state == STATE_ALIGNMENT)
        return;

    // Nie uruchamiaj kalibracji przy aktywnych błędach innych niż brak kalibracji
    if (g_motor_state == STATE_FAULT && (g_motor_faults & ~MOTOR_FAULT_NOT_ALIGNED) != MOTOR_FAULT_NONE)
        return;

    g_calib_requested = true;
}

void MotorControl_RegisterParamResponseCallback(MotorParam_ResponseCb_t cb)
{
    s_param_resp_cb = cb;
}

static void prv_enqueue_param_req(const ParamReq_t *req)
{
    uint8_t next = (uint8_t)((s_param_q_head + 1U) % PARAM_REQ_QUEUE_SIZE);
    if (next == s_param_q_tail)
    {
        return; // Queue full
    }
    s_param_queue[s_param_q_head] = *req;
    __DMB();
    s_param_q_head = next;
}

void MotorControl_OnCANSetParam(uint16_t param_id, uint8_t value_type, uint8_t flags, const uint8_t value[4])
{
    ParamReq_t req = {
        .kind       = PARAM_REQ_SET,
        .param_id   = param_id,
        .value_type = value_type,
        .flags      = flags,
        .value      = {0}
    };
    if (value != NULL)
    {
        memcpy(req.value, value, 4);
    }
    prv_enqueue_param_req(&req);
}

void MotorControl_OnCANGetParam(uint16_t param_id)
{
    ParamReq_t req = {
        .kind     = PARAM_REQ_GET,
        .param_id = param_id
    };
    prv_enqueue_param_req(&req);
}

void MotorControl_OnCANConfigCmd(uint8_t cmd)
{
    ParamReq_t req = {
        .kind     = PARAM_REQ_CMD,
        .param_id = (uint16_t)cmd
    };
    prv_enqueue_param_req(&req);
}

uint8_t MotorControl_ApplyConfig(void)
{
    if (g_motor_state == STATE_RUN || g_motor_state == STATE_ALIGNMENT)
    {
        return (uint8_t)CAN_PARAM_ERR_NOT_IDLE;
    }

    uint32_t dirty = ControllerConfig_ConsumeDirtyMask();
    ControllerConfig_FinalizeDefaults();

    if (dirty & CFG_DIRTY_LIMITS)
    {
        g_limits.speed_limit_rpm = g_cfg.limits.speed_limit_rpm;
        g_limits.torque_limit_A  = g_cfg.limits.current_limit_A;
        g_limits.torque_limit_Nm = g_cfg.limits.current_limit_A * g_cfg.motor.torque_constant_kt;
    }

    if (dirty & (CFG_DIRTY_GAINS | CFG_DIRTY_LIMITS))
    {
        if (active_algorithm.Init)
        {
            active_algorithm.Init(active_algorithm.ctx);
        }
        SpeedController_Init();
        PositionController_Init(POSITION_UNIT_RAD);
    }

    if (dirty & CFG_DIRTY_DRV8353)
    {
        DRV8353_Config_t drv_cfg = g_cfg.drv8353;
        drv_cfg.pwm_mode = (DRV8353_PWM_Mode_t)board.powerstage.pwm_mode;
        DRV8353_SetOutputState(&board.powerstage.drv, DRV_OUTPUT_COAST);
        if (DRV8353_InitConfig(&board.powerstage.drv, &drv_cfg) != DRV8353_OK ||
            DRV8353_VerifyConfig(&board.powerstage.drv, &drv_cfg) != DRV8353_OK)
        {
            return (uint8_t)CAN_PARAM_ERR_HW;
        }
        CurrentSense_UpdateADCCoefficient(board.vdd_voltage);
    }

    if (dirty & CFG_DIRTY_ENCODER)
    {
        board.encoder_type = g_cfg.encoder_type;
        Encoder_Init();
        MotorAlignment_Reset();
    }
    else if (dirty & CFG_DIRTY_ALIGNMENT)
    {
        MotorAlignment_Reset();
    }

    if (dirty & CFG_DIRTY_BRAKE)
    {
        if (g_cfg.brake_chopper.enabled)
        {
            BrakeChopper_Init();
        }
        else if (board.htim_brake_chopper != NULL)
        {
            __HAL_TIM_SET_COMPARE(board.htim_brake_chopper, TIM_CHANNEL_1, 0);
            HAL_TIM_PWM_Stop(board.htim_brake_chopper, TIM_CHANNEL_1);
            HAL_TIM_Base_Stop_IT(board.htim_brake_chopper);
        }
    }

    return (uint8_t)CAN_PARAM_OK;
}

uint8_t MotorControl_SetParamAndApply(uint16_t param_id, uint8_t value_type, const uint8_t value[4])
{
    if (g_motor_state == STATE_RUN || g_motor_state == STATE_ALIGNMENT)
    {
        return (uint8_t)CAN_PARAM_ERR_NOT_IDLE;
    }

    uint8_t status = ControllerConfig_SetParam(param_id, value_type, value, NULL);
    if (status != (uint8_t)CAN_PARAM_OK)
    {
        return status;
    }

    return MotorControl_ApplyConfig();
}

uint8_t MotorControl_LoadProfileRAM(const ControllerConfig_t *profile)
{
    if (profile == NULL)
    {
        return (uint8_t)CAN_PARAM_ERR_INVALID_ID;
    }

    if (g_motor_state == STATE_RUN || g_motor_state == STATE_ALIGNMENT)
    {
        return (uint8_t)CAN_PARAM_ERR_NOT_IDLE;
    }

    ControllerConfig_LoadProfileRAM(profile);
    return MotorControl_ApplyConfig();
}

uint8_t MotorControl_SaveConfig(void)
{
    if (g_motor_state == STATE_RUN || g_motor_state == STATE_ALIGNMENT)
    {
        return (uint8_t)CAN_PARAM_ERR_NOT_IDLE;
    }

    uint8_t status = MotorControl_ApplyConfig();
    if (status != (uint8_t)CAN_PARAM_OK)
    {
        return status;
    }

    return ControllerConfig_SaveToFlash();
}

uint8_t MotorControl_LoadDefaultConfig(void)
{
    if (g_motor_state == STATE_RUN || g_motor_state == STATE_ALIGNMENT)
    {
        return (uint8_t)CAN_PARAM_ERR_NOT_IDLE;
    }

    ControllerConfig_LoadDefaults();
    uint8_t status = MotorControl_ApplyConfig();
    if (status != (uint8_t)CAN_PARAM_OK)
    {
        return status;
    }

    return ControllerConfig_EraseFlash();
}

static void MotorControl_ProcessParamQueue(void)
{
    while (s_param_q_tail != s_param_q_head)
    {
        ParamReq_t req = s_param_queue[s_param_q_tail];
        __DMB();
        s_param_q_tail = (uint8_t)((s_param_q_tail + 1U) % PARAM_REQ_QUEUE_SIZE);

        uint8_t resp_val[4] = {0};
        uint8_t resp_type = req.value_type;
        uint8_t status = (uint8_t)CAN_PARAM_OK;

        if (req.kind == PARAM_REQ_SET)
        {
            if (g_motor_state == STATE_RUN || g_motor_state == STATE_ALIGNMENT)
            {
                status = (uint8_t)CAN_PARAM_ERR_NOT_IDLE;
            }
            else
            {
                status = ControllerConfig_SetParam(req.param_id, req.value_type, req.value, resp_val);
                if (status == (uint8_t)CAN_PARAM_OK && (req.flags & CAN_PARAM_FLAG_APPLY))
                {
                    status = MotorControl_ApplyConfig();
                }
            }
        }
        else if (req.kind == PARAM_REQ_GET)
        {
            status = ControllerConfig_GetParam(req.param_id, &resp_type, resp_val);
        }
        else if (req.kind == PARAM_REQ_CMD)
        {
            resp_type = (uint8_t)CAN_PARAM_UINT32;
            if (g_motor_state == STATE_RUN || g_motor_state == STATE_ALIGNMENT)
            {
                status = (uint8_t)CAN_PARAM_ERR_NOT_IDLE;
            }
            else if (req.param_id == (uint16_t)CAN_CONFIG_CMD_APPLY)
            {
                status = MotorControl_ApplyConfig();
            }
            else if (req.param_id == (uint16_t)CAN_CONFIG_CMD_LOAD_DEFAULTS)
            {
                status = MotorControl_LoadDefaultConfig();
            }
            else if (req.param_id == (uint16_t)CAN_CONFIG_CMD_SAVE_FLASH)
            {
                status = MotorControl_SaveConfig();
            }
            else
            {
                status = (uint8_t)CAN_PARAM_ERR_INVALID_ID;
            }
        }

        if (s_param_resp_cb != NULL)
        {
            s_param_resp_cb(req.param_id, status, resp_type, resp_val);
        }
    }
}

void MotorControl_Process(void)
{
    MotorControl_ProcessParamQueue();

    if (!g_calib_requested)
        return;

    g_calib_requested = false;

    if (g_motor_state == STATE_FAULT && (g_motor_faults & ~MOTOR_FAULT_NOT_ALIGNED) != MOTOR_FAULT_NONE)
    {
        printf("Calibration rejected: active motor faults (0x%04X)\r\n", (unsigned int)g_motor_faults);
        return;
    }

    MOTOR_FAULT_CLEAR(g_motor_faults, MOTOR_FAULT_NOT_ALIGNED);

    MotorControl_Stop();
    MotorControl_Reset();

    MotorAlignment_Reset();
    g_motor_state = STATE_ALIGNMENT;

    if (!MotorAlignment_AlignSensor())
    {
        Board_StopMotor(&board);
        MOTOR_FAULT_SET(g_motor_faults, MOTOR_FAULT_ENCODER);
        g_motor_state = STATE_FAULT;
        return;
    }

    Board_StopMotor(&board);
    if (g_motor_state != STATE_FAULT)
    {
        g_motor_state = STATE_IDLE;
    }
}

void MotorControl_Stop(void)
{
    MotorStepTest_Abort();
    g_ref.torque_id_ref = 0.0f;
    g_ref.torque_iq_ref = 0.0f;
	Board_StopMotor(&board);
	// Board_StopPeripherals(&board);
    if (active_algorithm.Stop) {
        active_algorithm.Stop(active_algorithm.ctx);
    }
    // W przypadku fault nie zmieniamy stanu, by uniemożliwić ponowne uruchomienie silnika
    if (g_motor_state != STATE_FAULT) { 
        g_motor_state = STATE_IDLE;
    }
}

void MotorControl_Reset(void)
{
    speed_loop_enabled = false;
    position_loop_enabled = false;
    
    g_ref.torque_id_ref = 0.0f;
    g_ref.torque_iq_ref = 0.0f;
    g_ref.speed_ref = 0.0f;
    g_ref.position_ref = 0.0f;
    
    SpeedController_Reset();
    PositionController_Reset();
}

void MotorControl_SetPosition(float position)
{
    if (g_motor_state == STATE_FAULT || g_motor_state == STATE_ALIGNMENT)
        return;

    if (g_motor_state == STATE_IDLE)
    {
        MotorControl_Start();

        if (g_motor_state != STATE_RUN)
            return;
    }

    speed_loop_enabled = true;
    position_loop_enabled = true;

	// WYŁĄCZ rampę momentu (pracuje regulator pozycji i prędkości)
    g_ref.iq_ramp_enabled = false;
    g_ref.torque_id_ref = 0.0f;

    float pos_foc = g_cfg.motor.invert_direction
                  ? normalize_angle(-position)
                  : normalize_angle(position);
	g_ref.position_ref = pos_foc;
    PositionController_Reset();
    PositionController_SetTarget(pos_foc); // Aktywacja rampy tylko przy zmianie wartości zadanej w wierszu poleceń
    g_motor_state = STATE_RUN;
}

void MotorControl_SetSpeed(float rpm)
{
    if (g_motor_state == STATE_FAULT || g_motor_state == STATE_ALIGNMENT)
        return;

    if (g_motor_state == STATE_IDLE)
    {
        MotorControl_Start();

        if (g_motor_state != STATE_RUN)
            return;
    }

    speed_loop_enabled = true;
    position_loop_enabled = false;

	// WYŁĄCZ rampę momentu (pracuje tylko rampa regulatora prędkości)
    g_ref.iq_ramp_enabled = false;
    g_ref.torque_id_ref = 0.0f;

    float rpm_foc = rpm * ControllerConfig_GetDirectionSign();
    g_ref.speed_ref = clampf(rpm_foc, -g_limits.speed_limit_rpm, g_limits.speed_limit_rpm);

    SpeedController_SetTarget_Ramp(g_ref.speed_ref); // Aktywacja rampy tylko przy zmianie wartości zadanej w wierszu poleceń
    g_motor_state = STATE_RUN;
}

void MotorControl_SetTorque_Iq(float iq)
{
    if (g_motor_state == STATE_FAULT || g_motor_state == STATE_ALIGNMENT)
        return;

    if (g_motor_state == STATE_IDLE)
    {
        MotorControl_Start();

        if (g_motor_state != STATE_RUN)
            return;
    }

    speed_loop_enabled = false;
    position_loop_enabled = false;

	// Włącz rampę momentu
    g_ref.iq_ramp_enabled = true;
    g_ref.torque_id_ref = 0.0f;

	g_ref.torque_iq_ref = iq * ControllerConfig_GetDirectionSign(); // Algorytm sam zajmie się rampą wewnątrz swojej funkcji Update()
    g_motor_state = STATE_RUN;
}

void MotorControl_SetTorque_Nm(float torque_Nm)
{
    if (g_cfg.motor.torque_constant_kt <= 0.0f)
        return;
    // Iq = T_Nm / Kt
    float target_iq = torque_Nm / g_cfg.motor.torque_constant_kt;
	MotorControl_SetTorque_Iq(target_iq);
}

void MotorControl_Reboot(void)
{
	HAL_NVIC_SystemReset();
}

void MotorControl_SetState(MotorState_t new_state)
{
	g_motor_state = new_state;
}

void MotorControl_GetMeasurements(Motor_Measurements_t *meas)
{
    MotorControl_BuildMeasurements(meas);
}

void MotorControl_SetSpeedLimit(float speed_limit_rpm)
{
    g_limits.speed_limit_rpm = speed_limit_rpm;
}

void MotorControl_SetTorqueLimit_Nm(float torque_limit_Nm)
{
    g_limits.torque_limit_Nm = torque_limit_Nm;
    if (g_cfg.motor.torque_constant_kt > 0.0f)
    {
        g_limits.torque_limit_A = torque_limit_Nm / g_cfg.motor.torque_constant_kt;
    }
}

void MotorControl_SetTorqueLimit_A(float torque_limit_A)
{
    g_limits.torque_limit_A = clampf(torque_limit_A, 0.0f, g_cfg.limits.current_limit_A);
    g_limits.torque_limit_Nm = g_limits.torque_limit_A * g_cfg.motor.torque_constant_kt;
}

static inline void MotorControl_BuildReferences(Motor_References_t *ref)
{
    ref->torque_id_ref   = g_ref.torque_id_ref;
    ref->torque_iq_ref   = g_ref.torque_iq_ref;
    ref->speed_ref       = g_ref.speed_ref;
    ref->position_ref    = g_ref.position_ref;
    ref->iq_ramp_enabled = g_ref.iq_ramp_enabled;
}

static inline bool MotorControl_BuildMeasurements(Motor_Measurements_t *meas)
{
    // Currents
    CurrentSense_Process_ISR();
    CurrentSense_CalculatePhases();
    CurrentSense_Read(&meas->currents);

    // Speed
    meas->omega_mech_rpm = SpeedEstimator_GetOmegaRPM_ISR();
    meas->omega_mech_rad_s = SpeedEstimator_GetOmegaRad_s_ISR();

    // Angle
    static uint32_t encoder_timeout = 0;

    EncoderAngle_t encoder;

    if (!Encoder_GetAngle(
            &encoder,
            meas->omega_mech_rad_s))
    {
        encoder_timeout++;

        if (encoder_timeout > ENCODER_TIMEOUT_LIMIT)
        {
            MotorControl_Stop();
            g_motor_state = STATE_FAULT;
            MOTOR_FAULT_SET(g_motor_faults, MOTOR_FAULT_INVALID_MEASUREMENTS);

            return false;
        }
    }
    else
    {
        // Reset timeout if we got a new sample
        if (encoder.new_sample)
        {
            encoder_timeout = 0;
        }

        // Publish raw angle for speed and position control loops
        float theta_el_raw = MotorAlignment_GetElectricalAngle(encoder.theta_raw);
        Encoder_PublishAngle(encoder.theta_raw, theta_el_raw);

        if(board.encoder_type == ENCODER_INCREMENTAL) {
            // For incremental encoder, we only have raw angle, no predicted angle
            meas->theta_mech = encoder.theta_raw;
            meas->theta_el = theta_el_raw;
        } else {
            // For absolute encoder (AS5048A), we use predicted angle for current control loops
            meas->theta_mech = encoder.theta_predicted;
            meas->theta_el = MotorAlignment_GetElectricalAngle(meas->theta_mech);
        }
    }

    // Vbus and temperatures
    meas->v_bus = SlowADC_GetVBusVoltage_ISR();

    meas->motor_temp = SlowADC_GetMotorTemperature_ISR();

    meas->mosfet_temp = SlowADC_GetMosfetTemperature_ISR();

    return true;
}

void MotorControl_CheckFaults(void)
{
    if (g_motor_faults != MOTOR_FAULT_NONE)
    {
        MotorControl_PrintFaults(g_motor_faults);
    }
    else
    {
        printf("No motor faults detected.\r\n");
    }
}

void MotorControl_RunStepTest(StepAxis_t axis, float amplitude_A, uint16_t duration_ms, bool dump_csv)
{
    if (g_motor_state == STATE_FAULT)
    {
        printf("StepTest rejected: active faults (0x%04X). Run 'C' first.\r\n", (unsigned int)g_motor_faults);
        return;
    }
    if (g_motor_state == STATE_ALIGNMENT)
    {
        printf("StepTest rejected: alignment in progress.\r\n");
        return;
    }
    if (!MotorAlignment_IsAligned())
    {
        printf("StepTest rejected: motor not aligned. Run 'A' first.\r\n");
        return;
    }
    if (fabsf(amplitude_A) < 0.05f)
    {
        printf("StepTest rejected: amplitude must be >= 0.05 A.\r\n");
        return;
    }

    float max_i = g_limits.torque_limit_A;
    if (fabsf(amplitude_A) > max_i)
    {
        float clamped = (amplitude_A > 0.0f) ? max_i : -max_i;
        printf("StepTest: clamping %.2f A -> %.2f A (Imax limit)\r\n", amplitude_A, clamped);
        amplitude_A = clamped;
    }

    bool was_idle = (g_motor_state == STATE_IDLE);

    speed_loop_enabled    = false;
    position_loop_enabled = false;
    g_ref.iq_ramp_enabled = false;
    g_ref.torque_id_ref   = 0.0f;
    g_ref.torque_iq_ref   = 0.0f;

    if (was_idle)
    {
        MotorControl_Start();
        if (g_motor_state != STATE_RUN)
        {
            printf("StepTest failed: motor did not enter RUN state (faults=0x%04X).\r\n", (unsigned int)g_motor_faults);
            return;
        }
        HAL_Delay(5);
        MotorControl_OnFaultDetected();
        if (g_motor_state != STATE_RUN)
        {
            printf("StepTest aborted during startup (faults=0x%04X).\r\n", (unsigned int)g_motor_faults);
            return;
        }
    }

    MotorStepTest_Arm(axis, amplitude_A, duration_ms);

    uint32_t t0 = HAL_GetTick();
    while (!MotorStepTest_IsDone())
    {
        MotorControl_OnFaultDetected();
        if ((HAL_GetTick() - t0) > 250U)
        {
            MotorStepTest_Abort();
            printf("StepTest: Timeout waiting for 10 kHz ISR!\r\n");
            break;
        }
    }

    g_ref.torque_id_ref = 0.0f;
    g_ref.torque_iq_ref = 0.0f;
    MotorControl_OnFaultDetected();

    if (was_idle && g_motor_state != STATE_FAULT)
    {
        MotorControl_Stop();
    }

    if (dump_csv)
    {
        MotorStepTest_PrintCSV();
    }
    else
    {
        MotorStepTest_PrintReport();
    }
}

void MotorControl_OnCurrentSampleISR(void)
{	
	if (!MotorControl_BuildMeasurements(&meas))
	{
		return;
	}

    MotorControl_ProcessControlFaults(&meas);

    MotorStepTest_PreUpdateISR(&g_ref, g_motor_state);

	MotorControl_BuildReferences(&ref);

	// === Pętla wybranego algorytmu sterowania ===
    if (g_motor_state == STATE_RUN && active_algorithm.Update)
    {
        active_algorithm.Update(
            active_algorithm.ctx,
            &meas,
            &ref,
            &out
        );
    }

	// === Wysterowanie wyjść PWM ===

	// === Aktualizacja telemetrii ====

    if (active_algorithm.GetTelemetry)
    {
        active_algorithm.GetTelemetry(
            active_algorithm.ctx,
            &g_telem
        );
    }

    MotorStepTest_PostUpdateISR(&g_telem, meas.v_bus, g_motor_state);

    g_telem.theta_mech = meas.theta_mech;
    g_telem.omega_mech_rpm = meas.omega_mech_rpm;
    g_telem.motor_state = (uint16_t)g_motor_state;

	MotorControl_LogCubeMonitor(&meas);

	// === Sygnalizacja wykonania przerwania - obserwacja oscyloskopem ===

	// ADC_Conv_Flag_GPIO_Port->BSRR = ADC_Conv_Flag_Pin; // GPIO_PIN_SET
	// ADC_Conv_Flag_GPIO_Port->BSRR = (uint32_t)ADC_Conv_Flag_Pin << 16; // GPIO_PIN_RESET
}

#if defined(USE_AS5048A_ENCODER)
    void MotorControl_OnEncoderSampleISR(void)
    {
        if (spi_ready) {
            // SPI_Flag_GPIO_Port->BSRR = SPI_Flag_Pin; // GPIO_PIN_SET
            AS5048_ReadAngleDMA();
            /* CS_HIGH and spi_ready=true in DMA callback */
        }
    }
#endif

void MotorControl_OnSpeedISR(void)
{
	SpeedEstimator_Update();
	if (speed_loop_enabled){
		SpeedController_Update(&g_ref);
	}
}

void MotorControl_OnPositionISR(void)
{
	if (position_loop_enabled){
		PositionController_Update();
	}
}

void MotorControl_OnCommandISR(void)
{
    g_cmd_flag = true;
    // W przerwaniu tylko ustawienie flagi,
    // a przetwarzanie komend w while(1)
}

void MotorControl_SlowLoopMeasurementsISR(void)
{
    SlowADC_Trigger();
    // if(slow_adc_ready)
    // {
    //     slow_adc_ready = false;
    //     SlowADC_CalculateMeasurements();
    // }
}

void MotorControl_OnBrakeChopperISR(void)
{
    BrakeChopper_Update(&meas, 0.001f); // dt = 1ms
}