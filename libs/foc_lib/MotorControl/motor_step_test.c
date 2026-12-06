/*
 * motor_step_test.c
 *
 * 10 kHz current-loop step-response recorder and analyzer (Id / Iq).
 */

#include "motor_step_test.h"
#include "config.h"
#include "controller_config.h"
#include "foc_utils.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

#define STEP_BUF_MAX_SAMPLES   300U  /* 30.0 ms at 10 kHz */
#define STEP_PRE_SAMPLES        20U  /* 2.0 ms baseline before step */
#define STEP_POST_SAMPLES       30U  /* 3.0 ms after return to 0 A */
#define STEP_MIN_MS              2U
#define STEP_MAX_MS             25U
#define STEP_DT_MS             (1000.0f / FOC_FREQ_HZ)

typedef enum
{
    STEP_STATE_IDLE = 0,
    STEP_STATE_RUNNING,
    STEP_STATE_DONE
} StepState_t;

typedef struct
{
    float ref;
    float meas;
    float cross;
    float v_out;
} StepSample_t;

static StepSample_t s_buf[STEP_BUF_MAX_SAMPLES];

static volatile StepState_t s_state        = STEP_STATE_IDLE;
static volatile bool        s_aborted      = false;
static volatile uint16_t    s_idx          = 0U;
static volatile uint16_t    s_captured     = 0U;
static volatile float       s_vbus_sum     = 0.0f;

static StepAxis_t s_axis         = STEP_AXIS_ID;
static float      s_amplitude    = 0.0f;
static uint16_t   s_pre_samples  = STEP_PRE_SAMPLES;
static uint16_t   s_step_samples = 150U;
static uint16_t   s_total_samples = 200U;
static bool       s_has_data     = false;

void MotorStepTest_Arm(StepAxis_t axis, float amplitude_A, uint16_t duration_ms)
{
    if (duration_ms < STEP_MIN_MS) duration_ms = STEP_MIN_MS;
    if (duration_ms > STEP_MAX_MS) duration_ms = STEP_MAX_MS;

    uint16_t step_cnt = (uint16_t)((float)duration_ms / STEP_DT_MS + 0.5f);
    if (step_cnt == 0U) step_cnt = 10U;

    uint16_t total = (uint16_t)(STEP_PRE_SAMPLES + step_cnt + STEP_POST_SAMPLES);
    if (total > STEP_BUF_MAX_SAMPLES)
    {
        total = STEP_BUF_MAX_SAMPLES;
    }

    s_state         = STEP_STATE_IDLE;
    __DMB();

    s_axis          = axis;
    s_amplitude     = amplitude_A;
    s_pre_samples   = STEP_PRE_SAMPLES;
    s_step_samples  = step_cnt;
    s_total_samples = total;
    s_idx           = 0U;
    s_captured      = 0U;
    s_vbus_sum      = 0.0f;
    s_aborted       = false;
    s_has_data      = false;

    __DMB();
    s_state = STEP_STATE_RUNNING;
}

void MotorStepTest_Abort(void)
{
    if (s_state == STEP_STATE_RUNNING)
    {
        s_aborted  = true;
        s_captured = s_idx;
        __DMB();
        s_state    = STEP_STATE_DONE;
    }
}

bool MotorStepTest_IsRunning(void)
{
    return (s_state == STEP_STATE_RUNNING);
}

bool MotorStepTest_IsDone(void)
{
    return (s_state == STEP_STATE_DONE);
}

bool MotorStepTest_WasAborted(void)
{
    return s_aborted;
}

bool MotorStepTest_HasData(void)
{
    return (s_has_data && s_captured > s_pre_samples);
}

void MotorStepTest_PreUpdateISR(volatile Motor_References_t *g_ref, MotorState_t motor_state)
{
    if (s_state != STEP_STATE_RUNNING)
    {
        return;
    }

    if (motor_state != STATE_RUN)
    {
        g_ref->torque_id_ref = 0.0f;
        g_ref->torque_iq_ref = 0.0f;
        s_aborted            = true;
        s_captured           = s_idx;
        __DMB();
        s_state              = STEP_STATE_DONE;
        return;
    }

    uint16_t idx = s_idx;
    float target = (idx >= s_pre_samples && idx < (uint16_t)(s_pre_samples + s_step_samples))
                 ? s_amplitude
                 : 0.0f;

    g_ref->iq_ramp_enabled = false;
    if (s_axis == STEP_AXIS_ID)
    {
        g_ref->torque_id_ref = target;
        g_ref->torque_iq_ref = 0.0f;
    }
    else
    {
        g_ref->torque_id_ref = 0.0f;
        g_ref->torque_iq_ref = target;
    }
}

void MotorStepTest_PostUpdateISR(const volatile Motor_Telemetry_t *telem, float v_bus, MotorState_t motor_state)
{
    if (s_state != STEP_STATE_RUNNING)
    {
        return;
    }

    if (motor_state != STATE_RUN)
    {
        s_aborted  = true;
        s_captured = s_idx;
        __DMB();
        s_state    = STEP_STATE_DONE;
        return;
    }

    uint16_t idx = s_idx;
    if (idx < STEP_BUF_MAX_SAMPLES)
    {
        if (s_axis == STEP_AXIS_ID)
        {
            s_buf[idx].ref   = telem->id_ref;
            s_buf[idx].meas  = telem->id_meas;
            s_buf[idx].cross = telem->iq_meas;
            s_buf[idx].v_out = telem->vd_out;
        }
        else
        {
            s_buf[idx].ref   = telem->iq_ref;
            s_buf[idx].meas  = telem->iq_meas;
            s_buf[idx].cross = telem->id_meas;
            s_buf[idx].v_out = telem->vq_out;
        }
        s_vbus_sum += v_bus;
    }

    idx++;
    s_idx = idx;

    if (idx >= s_total_samples)
    {
        s_captured = idx;
        s_has_data = true;
        __DMB();
        s_state = STEP_STATE_DONE;
    }
}

static float prv_interp_crossing_ms(uint16_t pre, uint16_t end_excl, float sign, float threshold)
{
    for (uint16_t k = pre; k < end_excl; k++)
    {
        float y = s_buf[k].meas * sign;
        if (y >= threshold)
        {
            if (k == pre)
            {
                return 0.0f;
            }
            float y_prev = s_buf[k - 1U].meas * sign;
            float dy = y - y_prev;
            float frac = (dy > 1e-6f) ? ((threshold - y_prev) / dy) : 0.0f;
            frac = clampf(frac, 0.0f, 1.0f);
            return ((float)(k - 1U - pre) + frac) * STEP_DT_MS;
        }
    }
    return -1.0f;
}

static void prv_print_ascii_row(uint16_t k, uint16_t pre, float sign, float mag)
{
    float t_ms = ((float)k - (float)pre) * STEP_DT_MS;
    float norm = (mag > 1e-6f) ? ((s_buf[k].meas * sign) / mag) : 0.0f;

    /* 35 chars: col 0 = 0%, col 25 = 100%, col 34 = 136% */
    char bar[36];
    memset(bar, ' ', 35);
    bar[35] = '\0';
    bar[25] = '|';

    int col = (int)roundf(norm * 25.0f);
    char marker = '*';
    if (col < 0)
    {
        col = 0;
        marker = '<';
    }
    else if (col > 34)
    {
        col = 34;
        marker = '>';
    }
    bar[col] = marker;

    printf("%5.1f  %6.2f  %6.2f  %6.2f  |%s\r\n",
           t_ms, s_buf[k].ref, s_buf[k].meas, s_buf[k].v_out, bar);
}

void MotorStepTest_PrintReport(void)
{
    uint16_t captured = s_captured;
    if (captured <= s_pre_samples)
    {
        printf("StepTest: No data captured.\r\n");
        return;
    }

    s_has_data = true;

    const char *axis_str  = (s_axis == STEP_AXIS_ID) ? "Id" : "Iq";
    const char *cross_str = (s_axis == STEP_AXIS_ID) ? "Iq" : "Id";
    float kp = (s_axis == STEP_AXIS_ID) ? g_cfg.gains.kp_id : g_cfg.gains.kp_iq;
    float ki = (s_axis == STEP_AXIS_ID) ? g_cfg.gains.ki_id : g_cfg.gains.ki_iq;

    uint16_t pre      = s_pre_samples;
    uint16_t step_end = (uint16_t)(pre + s_step_samples);
    if (step_end > captured) step_end = captured;
    uint16_t step_len = (step_end > pre) ? (uint16_t)(step_end - pre) : 0U;

    float sign = (s_amplitude >= 0.0f) ? 1.0f : -1.0f;
    float mag  = fabsf(s_amplitude);
    float vbus_avg = (captured > 0U) ? (s_vbus_sum / (float)captured) : g_cfg.limits.voltage_supply;
    float v_max = vbus_avg * INV_SQRT3;

    /* Rise time 10% -> 90% */
    float t10 = prv_interp_crossing_ms(pre, step_end, sign, 0.10f * mag);
    float t90 = prv_interp_crossing_ms(pre, step_end, sign, 0.90f * mag);
    float tr_ms = (t10 >= 0.0f && t90 >= t10) ? (t90 - t10) : -1.0f;

    /* Peak, overshoot, Vout peak, cross-axis peak */
    float y_peak = -1e9f;
    uint16_t k_peak = pre;
    float v_peak = 0.0f;
    float cross_peak = 0.0f;

    for (uint16_t k = pre; k < step_end; k++)
    {
        float y = s_buf[k].meas * sign;
        if (y > y_peak)
        {
            y_peak = y;
            k_peak = k;
        }
        float va = fabsf(s_buf[k].v_out);
        if (va > v_peak) v_peak = va;
        float ca = fabsf(s_buf[k].cross);
        if (ca > cross_peak) cross_peak = ca;
    }

    float os_pct = (mag > 1e-6f && y_peak > mag) ? ((y_peak - mag) / mag * 100.0f) : 0.0f;
    float tp_ms  = (float)(k_peak - pre) * STEP_DT_MS;

    /* Steady-state mean and RMS noise over last 30% of step */
    uint16_t ss_start = (uint16_t)(pre + (step_len * 7U) / 10U);
    if (ss_start >= step_end) ss_start = pre;
    uint16_t ss_cnt = (uint16_t)(step_end - ss_start);

    float ss_sum = 0.0f;
    for (uint16_t k = ss_start; k < step_end; k++)
    {
        ss_sum += s_buf[k].meas;
    }
    float ss_mean = (ss_cnt > 0U) ? (ss_sum / (float)ss_cnt) : 0.0f;
    float ss_err_pct = (mag > 1e-6f) ? ((ss_mean - s_amplitude) / mag * 100.0f) : 0.0f;

    float var_sum = 0.0f;
    for (uint16_t k = ss_start; k < step_end; k++)
    {
        float d = s_buf[k].meas - ss_mean;
        var_sum += d * d;
    }
    float noise_rms = (ss_cnt > 0U) ? sqrtf(var_sum / (float)ss_cnt) : 0.0f;

    /* Settling time (last sample outside +-5% band around target) */
    float band = 0.05f * mag;
    int32_t last_out = -1;
    for (uint16_t k = pre; k < step_end; k++)
    {
        if (fabsf(s_buf[k].meas - s_amplitude) > band)
        {
            last_out = (int32_t)k;
        }
    }
    bool settled = (last_out < (int32_t)(step_end - 1U));
    float ts_ms = (last_out < (int32_t)pre) ? 0.0f : (float)(last_out + 1 - (int32_t)pre) * STEP_DT_MS;

    printf("\r\n=== Step Response (%s: 0 -> %.2f A, %.1f ms @ %.0f kHz) ===\r\n",
           axis_str, s_amplitude, (float)step_len * STEP_DT_MS, FOC_FREQ_HZ * 0.001f);
    if (s_aborted)
    {
        printf("WARNING: Aborted early (fault or stop) after %u/%u samples!\r\n",
               (unsigned int)captured, (unsigned int)s_total_samples);
    }
    printf("Gains     : Kp=%.4f  Ki=%.2f  | Vbus=%.2f V (Vmax=%.2f V)\r\n",
           kp, ki, vbus_avg, v_max);

    if (tr_ms >= 0.0f)
        printf("Rise 10-90: %.2f ms  | ", tr_ms);
    else
        printf("Rise 10-90: N/A (<90%%) | ");

    printf("Peak: %.2f A @ %.1f ms (OS: %.1f%%)\r\n", y_peak * sign, tp_ms, os_pct);

    if (settled)
        printf("Settling5%%: %.2f ms  | ", ts_ms);
    else
        printf("Settling5%%: >%.1f ms | ", (float)step_len * STEP_DT_MS);

    printf("SS: %.2f A (err %+.1f%%) | Noise: %.2f A rms\r\n",
           ss_mean, ss_err_pct, noise_rms);

    printf("Peak |V|  : %.2f V %s | Cross |%s|_max: %.2f A\r\n",
           v_peak,
           (v_peak >= 0.98f * v_max) ? "[SATURATED!]" : "(OK)",
           cross_str,
           cross_peak);

    /* Compact ASCII plot: 0.1 ms steps from -0.3 ms to +3.0 ms, then 0.5 ms to step end */
    printf("\r\n t(ms)    ref    meas   v_out  |0%%                       100%%     136%%\r\n");
    uint16_t k_start = (pre >= 3U) ? (uint16_t)(pre - 3U) : 0U;
    uint16_t k_fine_end = (uint16_t)(pre + 30U);
    if (k_fine_end > step_end) k_fine_end = step_end;

    for (uint16_t k = k_start; k < k_fine_end; k++)
    {
        prv_print_ascii_row(k, pre, sign, mag);
    }

    if (step_end > k_fine_end)
    {
        for (uint16_t k = (uint16_t)(k_fine_end + 4U); k < step_end; k = (uint16_t)(k + 5U))
        {
            prv_print_ascii_row(k, pre, sign, mag);
        }
        /* Always show last sample of step */
        if (((step_end - 1U - k_fine_end) % 5U) != 4U)
        {
            prv_print_ascii_row((uint16_t)(step_end - 1U), pre, sign, mag);
        }
    }

    /* Show 5 samples (0.5 ms) of falling edge if captured */
    uint16_t fall_end = (uint16_t)(step_end + 5U);
    if (fall_end > captured) fall_end = captured;
    for (uint16_t k = step_end; k < fall_end; k++)
    {
        prv_print_ascii_row(k, pre, sign, mag);
    }

    printf("Tip: type 'step csv' to dump all %u raw 10 kHz samples.\r\n", (unsigned int)captured);
}

void MotorStepTest_PrintCSV(void)
{
    if (!MotorStepTest_HasData())
    {
        printf("StepTest: No captured data yet. Run e.g. 'step d 5' first.\r\n");
        return;
    }

    const char *axis_str  = (s_axis == STEP_AXIS_ID) ? "id" : "iq";
    const char *cross_str = (s_axis == STEP_AXIS_ID) ? "iq" : "id";
    const char *v_str     = (s_axis == STEP_AXIS_ID) ? "vd" : "vq";

    printf("t_ms,%s_ref_A,%s_meas_A,%s_cross_A,%s_out_V\r\n",
           axis_str, axis_str, cross_str, v_str);

    uint16_t captured = s_captured;
    uint16_t pre = s_pre_samples;
    for (uint16_t k = 0U; k < captured; k++)
    {
        float t_ms = ((float)k - (float)pre) * STEP_DT_MS;
        printf("%.2f,%.4f,%.4f,%.4f,%.4f\r\n",
               t_ms, s_buf[k].ref, s_buf[k].meas, s_buf[k].cross, s_buf[k].v_out);
    }
}
