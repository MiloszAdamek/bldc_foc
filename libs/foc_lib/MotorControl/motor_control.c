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
#include "config.h"
#include "controller_config.h"
#include "board.h"
#include "foc_loop.h"
#include "speed_control.h"
#include "speed_estimator.h"
#include "position_control.h"
#include "as5048a.h"
#include "encoder_hub.h"
#include "svpwm.h"
#include "current_sense.h"
// #include "voltage_sense.h"
#include "slow_adc.h"
#include "stdio.h"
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
    monitor_data.speed          = meas->omega_mech_rpm;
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

void MotorControl_Process(void)
{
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

	g_ref.position_ref = position;
    PositionController_Reset();
    PositionController_SetTarget(position); // Aktywacja rampy tylko przy zmianie wartości zadanej w wierszu poleceń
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
	g_ref.speed_ref = rpm;
    
    // SpeedController_SetTarget(rpm);
    g_ref.speed_ref = clampf(rpm, -g_limits.speed_limit_rpm, g_limits.speed_limit_rpm);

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

	g_ref.torque_iq_ref = iq; // Algorytm sam zajmie się rampą wewnątrz swojej funkcji Update()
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
    g_limits.torque_limit_A = torque_limit_A;
    g_limits.torque_limit_Nm = torque_limit_A * g_cfg.motor.torque_constant_kt;
}

static inline void MotorControl_BuildReferences(Motor_References_t *ref)
{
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

void MotorControl_OnCurrentSampleISR(void)
{	
	if (!MotorControl_BuildMeasurements(&meas))
	{
		return;
	}

    MotorControl_ProcessControlFaults(&meas);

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