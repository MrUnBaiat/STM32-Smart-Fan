/**
  ******************************************************************************
  * @file    app_main.c
  * @brief   Application scheduler and module wiring. See app_main.h.
  ******************************************************************************
  */

#include "app_main.h"
#include "app_config.h"
#include "app_pid.h"

#include "adc_reader.h"
#include "temp_sensor.h"
#include "fan_driver.h"
#include "fan_monitor.h"
#include "ui_input.h"
#include "ui_display.h"

#include "INA219.h"

#include <stddef.h>

/* -------------------------------------------------------------------------- */
/* Module state                                                               */
/* -------------------------------------------------------------------------- */

static pid_ctx_t    s_pid;
static INA219_t     s_ina219;
static adc_sample_t s_adc;          /**< most recent acquisition             */
static bool         s_adc_valid;

/* Scheduler bookkeeping: last dispatch time per task. */
static uint32_t s_last_input_ms;
static uint32_t s_last_control_ms;
static uint32_t s_last_fan_ms;
static uint32_t s_last_monitor_ms;
static uint32_t s_last_display_ms;

/* Actual interval between control iterations, handed to the PID as dt. */
static uint32_t s_control_prev_ms;
static bool     s_control_started;

/* -------------------------------------------------------------------------- */
/* Local helpers                                                              */
/* -------------------------------------------------------------------------- */

static inline uint32_t elapsed_ms(uint32_t now, uint32_t since)
{
    return now - since;   /* wrap-safe */
}

/**
 * @brief Decide whether a periodic task is due, and advance its schedule.
 *
 * Advancing by exactly one period keeps the long-run rate free of drift. If
 * dispatch has fallen more than one period behind -- a debugger halt, or a
 * long display repaint -- the schedule resynchronises to the present instead
 * of firing repeatedly to "catch up", which would burst several control
 * iterations back to back with meaningless dt values.
 */
static bool task_due(uint32_t now, uint32_t *last, uint32_t period)
{
    const uint32_t since = elapsed_ms(now, *last);

    if (since < period)
    {
        return false;
    }

    *last = (since > (2u * period)) ? now : (*last + period);
    return true;
}

/* -------------------------------------------------------------------------- */
/* Periodic tasks                                                             */
/* -------------------------------------------------------------------------- */

/**
 * @brief Acquire both analogue channels and service the user interface.
 *
 * The acquisition happens here, at the fastest task rate, because the joystick
 * needs to feel responsive. The thermistor half of the sample is cached for
 * the control task rather than being filtered at this rate.
 */
static void task_input(uint32_t now_ms)
{
    adc_sample_t sample;

    if (Adc_ReadAll(&sample))
    {
        s_adc       = sample;
        s_adc_valid = true;
    }

    Ui_Input_Task(now_ms, s_adc_valid ? s_adc.joystick : APP_JOY_NEUTRAL_COUNTS);
}

/**
 * @brief Sample the temperature and run one PID iteration.
 */
static void task_control(uint32_t now_ms)
{
    /* Measure the real interval rather than assuming the nominal period. The
     * PID takes dt as an argument precisely so that a late dispatch scales the
     * integral and derivative correctly instead of silently retuning the loop. */
    float dt_s = APP_PID_DT_S;

    if (s_control_started)
    {
        dt_s = (float)elapsed_ms(now_ms, s_control_prev_ms) / 1000.0f;
    }
    s_control_prev_ms = now_ms;
    s_control_started = true;

    if (s_adc_valid)
    {
        (void)Temp_Update(s_adc.thermistor);
    }

    const bool sensor_ok = Temp_IsValid();

    Display_SetFault(!sensor_ok);

    if (!sensor_ok)
    {
        /* Fail toward cooling. With no trustworthy reading the controller has
         * nothing to act on, so it holds a fixed moderate duty rather than
         * integrating against a fabricated error. Resetting the PID also means
         * that when the sensor recovers, control resumes from a clean state
         * instead of from an integrator loaded during the outage. */
        PID_Preload(&s_pid, APP_TEMP_FAULT_DUTY_PCT);
        Fan_SetDuty(APP_TEMP_FAULT_DUTY_PCT);
        return;
    }

    const float measured = Temp_GetCelsius();
    const float setpoint = Ui_GetSetpointC();

    /* Control runs in both operating modes. The original firmware gated its
     * decision on being in monitor mode and did not sample the thermistor at
     * all while the setpoint was being edited, so the fan held its last speed
     * for as long as the user stayed on that screen. */
    const float duty = PID_Update(&s_pid, setpoint, measured, dt_s);

    Fan_SetDuty(duty);

    Display_SetTemperature(measured);
    Display_SetSetpoint(setpoint);
}

/* -------------------------------------------------------------------------- */
/* Public API                                                                 */
/* -------------------------------------------------------------------------- */

void App_Init(ADC_HandleTypeDef *hadc, I2C_HandleTypeDef *hi2c, TIM_HandleTypeDef *htim)
{
    /* ---- Interrupt priority ---------------------------------------------
     *
     * CubeMX assigns EXTI2_3 and SysTick both priority 0. The Cortex-M0+ has
     * no sub-priority field, so equal priority means neither preempts the
     * other: while the button handler runs, SysTick cannot. SysTick has a
     * single pending bit, so every tick that elapses during that window is
     * lost rather than deferred, and HAL_GetTick() falls permanently behind.
     *
     * The scheduler above derives every task period, and the PID's dt, from
     * that counter. Lowering EXTI to the least urgent level costs nothing --
     * the handler only sets a flag -- and guarantees the timebase stays true.
     *
     * Done here rather than in the .ioc so that the CubeMX project file and
     * the generated code it produces remain consistent with one another. */
    HAL_NVIC_SetPriority(JoyStickButton_EXTI_IRQn, APP_IRQ_PRIO_EXTI, 0u);

    /* ---- Sensors and inputs --------------------------------------------- */
    Adc_Init(hadc);
    s_adc_valid = Adc_ReadAll(&s_adc);

    Temp_Init(APP_SETPOINT_DEFAULT_C);
    if (s_adc_valid)
    {
        /* Seed the filter from a real reading so the first control iteration
         * acts on the actual temperature rather than on a default. */
        (void)Temp_Update(s_adc.thermistor);
    }

    Ui_Input_Init();

    /* ---- Actuator -------------------------------------------------------- */
    Fan_Init(htim, TIM_CHANNEL_1);

    /* ---- Controller ------------------------------------------------------ */
    const pid_params_t params = {
        .kp             = APP_PID_KP,
        .ki             = APP_PID_KI,
        .kd             = APP_PID_KD,
        .out_min        = APP_PID_OUT_MIN_PCT,
        .out_max        = APP_PID_OUT_MAX_PCT,
        .deriv_filter_n = APP_PID_DERIV_N,
        .deadband       = APP_PID_DEADBAND_C,
    };
    PID_Init(&s_pid, &params);

    /* ---- Current supervision --------------------------------------------
     *
     * Bounded retries. The original loop was `while(!INA219_Init(...)){}`,
     * which hung the whole product before the display was even initialised if
     * the I2C bus was unhealthy -- a diagnostic sensor taking the system down
     * with it. Here a missing sensor simply disables supervision. */
    bool ina_ready = false;
    for (uint8_t attempt = 0u; (attempt < 3u) && !ina_ready; attempt++)
    {
        ina_ready = (INA219_Init(&s_ina219, hi2c, INA219_ADDRESS) != 0u);
    }
    Monitor_Init(ina_ready ? &s_ina219 : NULL);

    /* ---- Display --------------------------------------------------------- */
    Display_Init();
    Display_SetTemperature(Temp_GetCelsius());
    Display_SetSetpoint(Ui_GetSetpointC());

    /* ---- Scheduler ------------------------------------------------------- */
    const uint32_t now = HAL_GetTick();

    s_last_input_ms   = now;
    s_last_control_ms = now;
    s_last_fan_ms     = now;
    s_last_monitor_ms = now;
    s_last_display_ms = now;
    s_control_prev_ms = now;
    s_control_started = false;
}

void App_Task(void)
{
    const uint32_t now = HAL_GetTick();

    if (task_due(now, &s_last_input_ms,   APP_TASK_INPUT_PERIOD_MS))   { task_input(now);    }
    if (task_due(now, &s_last_control_ms, APP_TASK_CONTROL_PERIOD_MS)) { task_control(now);  }
    if (task_due(now, &s_last_fan_ms,     APP_TASK_FAN_PERIOD_MS))     { Fan_Task(now);      }
    if (task_due(now, &s_last_monitor_ms, APP_TASK_MONITOR_PERIOD_MS)) { Monitor_Task(now);  }
    if (task_due(now, &s_last_display_ms, APP_TASK_DISPLAY_PERIOD_MS)) { Display_Task();     }
}

void App_ButtonIsr(void)
{
    Ui_ButtonIsr();
}