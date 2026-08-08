/**
  ******************************************************************************
  * @file    fan_driver.c
  * @brief   PWM fan actuator. See fan_driver.h for the contract.
  ******************************************************************************
  */

#include "fan_driver.h"
#include "app_config.h"

#include <stddef.h>

/* -------------------------------------------------------------------------- */
/* Module state                                                               */
/* -------------------------------------------------------------------------- */

static TIM_HandleTypeDef *s_htim;
static uint32_t           s_channel;

static float       s_requested_pct;   /**< what the controller asked for      */
static float       s_applied_pct;     /**< what the timer is actually doing   */
static fan_state_t s_state;
static uint32_t    s_kick_started_ms;
static uint32_t    s_last_task_ms;
static bool        s_have_timebase;   /**< false until the first Fan_Task()   */

/* -------------------------------------------------------------------------- */
/* Local helpers                                                              */
/* -------------------------------------------------------------------------- */

static inline float clampf(float v, float lo, float hi)
{
    if (v < lo) { return lo; }
    if (v > hi) { return hi; }
    return v;
}

/**
 * @brief Write a duty percentage to the capture/compare register.
 *
 * Full scale is ARR + 1, not ARR: in PWM mode 1 the output is high while the
 * counter is below CCR, so CCR == ARR still produces one count of off time
 * (639/640 = 99.84 %). Allowing CCR to reach ARR + 1 gives a genuine 100 %.
 */
static void apply_to_timer(float duty_pct)
{
    const float    full  = (float)(APP_FAN_PWM_ARR + 1u);
    const float    duty  = clampf(duty_pct, 0.0f, 100.0f);
    const uint32_t compare = (uint32_t)((duty * full) / 100.0f);

    __HAL_TIM_SET_COMPARE(s_htim, s_channel,
                          (compare > (APP_FAN_PWM_ARR + 1u))
                              ? (APP_FAN_PWM_ARR + 1u)
                              : compare);
}

/**
 * @brief Elapsed milliseconds, wrap-safe.
 *
 * HAL_GetTick() is a uint32_t that wraps after ~49.7 days. Unsigned
 * subtraction yields the correct interval across the wrap; comparing the
 * timestamps directly would not.
 */
static inline uint32_t elapsed_ms(uint32_t now, uint32_t since)
{
    return now - since;
}

/* -------------------------------------------------------------------------- */
/* Public API                                                                 */
/* -------------------------------------------------------------------------- */

void Fan_Init(TIM_HandleTypeDef *htim, uint32_t channel)
{
    s_htim            = htim;
    s_channel         = channel;
    s_requested_pct   = 0.0f;
    s_applied_pct     = 0.0f;
    s_state           = FAN_STATE_STOPPED;
    s_kick_started_ms = 0u;
    s_last_task_ms    = 0u;
    s_have_timebase   = false;

    if (s_htim == NULL)
    {
        return;
    }

    /* ---- PWM frequency override -------------------------------------------
     *
     * CubeMX generates PSC = 63, ARR = 19999 against a 16 MHz timer clock,
     * which is 12.5 Hz. That is unusable for a DC motor: the rotor visibly
     * pulses, and the INA219 current sensor -- whose conversion takes 532 us
     * against an 80 ms PWM period -- samples the ON phase or the OFF phase at
     * random, producing readings that look like noise rather than current.
     *
     * PSC = 0, ARR = 639 gives 16 MHz / 640 = 25 kHz: above audibility, and
     * short enough per period that a single INA219 conversion spans about
     * thirteen of them and averages naturally.
     *
     * The correction is made here, at run time, rather than in the .ioc. That
     * is a deliberate trade-off.
     *
     * NOTE: PA8 is configured GPIO_SPEED_FREQ_LOW by CubeMX. That was
     * irrelevant at 12.5 Hz. At 25 kHz a slow gate edge keeps the MOSFET in
     * its linear region for a larger fraction of each period, which means
     * switching loss. If the FET runs warm on hardware, either raise the pin
     * speed or fall back to APP_FAN_PWM_PSC = 15 / APP_FAN_PWM_ARR = 799
     * (1250 Hz) -- audible, but far gentler on an ungated drive.
     */
    __HAL_TIM_DISABLE(s_htim);

    s_htim->Instance->PSC = APP_FAN_PWM_PSC;
    s_htim->Instance->ARR = APP_FAN_PWM_ARR;

    /* Keep the handle's cached init values consistent with the registers, so
     * any later HAL call that consults them agrees with reality. */
    s_htim->Init.Prescaler = APP_FAN_PWM_PSC;
    s_htim->Init.Period    = APP_FAN_PWM_ARR;

    apply_to_timer(0.0f);

    /* The prescaler is buffered: it loads on the next update event. Force one
     * now so the new frequency is live before the output is enabled, then
     * clear the flag the forced event raised. */
    s_htim->Instance->EGR = TIM_EGR_UG;
    __HAL_TIM_CLEAR_FLAG(s_htim, TIM_FLAG_UPDATE);

    (void)HAL_TIM_PWM_Start(s_htim, s_channel);
}

void Fan_SetDuty(float duty_pct)
{
    s_requested_pct = clampf(duty_pct, 0.0f, 100.0f);
}

void Fan_Stop(void)
{
    s_requested_pct = 0.0f;
    s_applied_pct   = 0.0f;
    s_state         = FAN_STATE_STOPPED;

    if (s_htim != NULL)
    {
        apply_to_timer(0.0f);
    }
}

void Fan_Fault(void)
{
    Fan_Stop();
    s_state = FAN_STATE_FAULT;
}

void Fan_ClearFault(void)
{
    if (s_state == FAN_STATE_FAULT)
    {
        s_state = FAN_STATE_STOPPED;
    }
}

void Fan_Task(uint32_t now_ms)
{
    if (s_htim == NULL)
    {
        return;
    }

    /* Derive dt from the timestamps rather than assuming the nominal period.
     * If the scheduler runs late the ramp still advances by the right amount,
     * and if it runs early the ramp does not jump ahead. */
    float dt_s = 0.0f;

    if (s_have_timebase)
    {
        dt_s = (float)elapsed_ms(now_ms, s_last_task_ms) / 1000.0f;
    }
    else
    {
        s_have_timebase = true;
    }
    s_last_task_ms = now_ms;

    switch (s_state)
    {
        case FAN_STATE_FAULT:
            /* Latched. Only Fan_ClearFault() gets us out of here. */
            apply_to_timer(0.0f);
            return;

        case FAN_STATE_STOPPED:
            if (s_requested_pct >= APP_FAN_DUTY_MIN_RUN_PCT)
            {
                /* Break-away pulse. The rotor is at rest and static friction
                 * is higher than the running friction, so the minimum running
                 * duty will not start it -- the motor would sit stalled,
                 * drawing locked-rotor current and heating up. Full power for
                 * a few hundred milliseconds gets it turning, after which the
                 * slew limiter walks it back down to the requested duty. */
                s_state           = FAN_STATE_KICKSTART;
                s_kick_started_ms = now_ms;
                s_applied_pct     = APP_FAN_KICKSTART_PCT;
            }
            else
            {
                s_applied_pct = 0.0f;
            }
            break;

        case FAN_STATE_KICKSTART:
            if (s_requested_pct < APP_FAN_DUTY_STOP_PCT)
            {
                /* Request withdrawn mid-pulse. Abandon the start. */
                s_state       = FAN_STATE_STOPPED;
                s_applied_pct = 0.0f;
            }
            else if (elapsed_ms(now_ms, s_kick_started_ms) >= APP_FAN_KICKSTART_MS)
            {
                s_state = FAN_STATE_RUNNING;
            }
            else
            {
                s_applied_pct = APP_FAN_KICKSTART_PCT;
            }
            break;

        case FAN_STATE_RUNNING:
        default:
            if (s_requested_pct < APP_FAN_DUTY_STOP_PCT)
            {
                /* Two thresholds, not one. Stopping at the same duty that
                 * starts the fan would make it chatter on and off whenever the
                 * controller sat near the boundary; the gap between
                 * APP_FAN_DUTY_STOP_PCT and APP_FAN_DUTY_MIN_RUN_PCT is the
                 * hysteresis that prevents it. */
                s_state       = FAN_STATE_STOPPED;
                s_applied_pct = 0.0f;
            }
            else
            {
                /* Floor the target: between the stop and minimum-run
                 * thresholds the fan keeps turning at its minimum rather than
                 * stalling at a duty too low to sustain rotation. */
                const float target = (s_requested_pct < APP_FAN_DUTY_MIN_RUN_PCT)
                                         ? APP_FAN_DUTY_MIN_RUN_PCT
                                         : s_requested_pct;

                const float max_step = APP_FAN_SLEW_PCT_PER_S * dt_s;
                const float delta    = target - s_applied_pct;

                if (delta > max_step)
                {
                    s_applied_pct += max_step;
                }
                else if (delta < -max_step)
                {
                    s_applied_pct -= max_step;
                }
                else
                {
                    s_applied_pct = target;
                }
            }
            break;
    }

    s_applied_pct = clampf(s_applied_pct, 0.0f, 100.0f);
    apply_to_timer(s_applied_pct);
}

float Fan_GetAppliedDuty(void)
{
    return s_applied_pct;
}

float Fan_GetRequestedDuty(void)
{
    return s_requested_pct;
}

fan_state_t Fan_GetState(void)
{
    return s_state;
}

bool Fan_IsSpinning(void)
{
    return (s_state == FAN_STATE_RUNNING) || (s_state == FAN_STATE_KICKSTART);
}