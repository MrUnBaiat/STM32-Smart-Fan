/**
  ******************************************************************************
  * @file    ui_input.c
  * @brief   Joystick, button and setpoint handling. See ui_input.h.
  ******************************************************************************
  */

#include "ui_input.h"
#include "app_config.h"

/* -------------------------------------------------------------------------- */
/* Module state                                                               */
/* -------------------------------------------------------------------------- */

/* Written by the ISR, read by the task. A plain bool is the only shared
 * object, and a single-byte store is atomic on Cortex-M0+, so no critical
 * section is needed. Note that 'volatile' is what stops the compiler from
 * caching the read across the task's loop -- the original firmware shared
 * eState, temp, goal and flag between the EXTI handler and main() with no
 * qualifier at all. */
static volatile bool s_button_pressed;

static ui_mode_t s_mode;
static float     s_setpoint_c;

static bool      s_mode_changed;
static bool      s_setpoint_changed;

static uint32_t  s_last_button_ms;
static bool      s_button_seen;

/* Auto-repeat state for the joystick axis. */
static int8_t    s_last_direction;   /**< -1, 0 or +1                        */
static uint32_t  s_next_repeat_ms;

/* -------------------------------------------------------------------------- */
/* Local helpers                                                              */
/* -------------------------------------------------------------------------- */

static inline float clampf(float v, float lo, float hi)
{
    if (v < lo) { return lo; }
    if (v > hi) { return hi; }
    return v;
}

static inline uint32_t elapsed_ms(uint32_t now, uint32_t since)
{
    return now - since;   /* wrap-safe on unsigned arithmetic */
}

/**
 * @brief Decode the joystick axis into a direction and a step size.
 *
 * Four regions, matching the original firmware's thresholds: full deflection
 * either way gives the coarse step, partial deflection the fine step, and the
 * centre band gives nothing.
 */
static int8_t decode_axis(uint16_t raw, float *step_c)
{
    if (raw >= APP_JOY_FAST_HIGH_COUNTS)
    {
        *step_c = APP_SETPOINT_STEP_FAST_C;
        return 1;
    }
    if (raw <= APP_JOY_FAST_LOW_COUNTS)
    {
        *step_c = APP_SETPOINT_STEP_FAST_C;
        return -1;
    }
    if (raw > (APP_JOY_NEUTRAL_COUNTS + APP_JOY_DEADBAND_COUNTS))
    {
        *step_c = APP_SETPOINT_STEP_SLOW_C;
        return 1;
    }
    if (raw < (APP_JOY_NEUTRAL_COUNTS - APP_JOY_DEADBAND_COUNTS))
    {
        *step_c = APP_SETPOINT_STEP_SLOW_C;
        return -1;
    }

    *step_c = 0.0f;
    return 0;
}

static void adjust_setpoint(float delta_c)
{
    const float updated = clampf(s_setpoint_c + delta_c,
                                 APP_SETPOINT_MIN_C, APP_SETPOINT_MAX_C);

    /* Only report a change if the value actually moved. Sitting against a
     * limit with the stick held should not repaint the display fifty times a
     * second. */
    if (updated != s_setpoint_c)
    {
        s_setpoint_c       = updated;
        s_setpoint_changed = true;
    }
}

/* -------------------------------------------------------------------------- */
/* Public API                                                                 */
/* -------------------------------------------------------------------------- */

void Ui_Input_Init(void)
{
    s_button_pressed   = false;
    s_mode             = UI_MODE_MONITOR;
    s_setpoint_c       = APP_SETPOINT_DEFAULT_C;
    s_mode_changed     = true;    /* force an initial full redraw */
    s_setpoint_changed = true;
    s_last_button_ms   = 0u;
    s_button_seen      = false;
    s_last_direction   = 0;
    s_next_repeat_ms   = 0u;
}

void Ui_ButtonIsr(void)
{
    s_button_pressed = true;
}

void Ui_Input_Task(uint32_t now_ms, uint16_t joystick_raw)
{
    /* ---- Button ---------------------------------------------------------- */
    if (s_button_pressed)
    {
        s_button_pressed = false;

        /* Debounce against the task's timestamp rather than the interrupt's.
         * A contact bounce burst lasts a few milliseconds, so every edge in a
         * burst collapses into the single flag this task then consumes -- and
         * the window below rejects a second burst arriving shortly after.
         *
         * This replaces the original handler's counter, which started at 0,
         * underflowed to 255 on the first press, and thereafter acted on every
         * second press by way of an 8-bit wraparound. */
        if (!s_button_seen ||
            (elapsed_ms(now_ms, s_last_button_ms) >= APP_BUTTON_DEBOUNCE_MS))
        {
            s_last_button_ms = now_ms;
            s_button_seen    = true;

            s_mode = (s_mode == UI_MODE_MONITOR) ? UI_MODE_SETUP : UI_MODE_MONITOR;
            s_mode_changed = true;
        }
    }

    /* ---- Joystick -------------------------------------------------------- */
    if (s_mode != UI_MODE_SETUP)
    {
        s_last_direction = 0;
        return;
    }

    float        step_c    = 0.0f;
    const int8_t direction = decode_axis(joystick_raw, &step_c);

    if (direction == 0)
    {
        s_last_direction = 0;
        return;
    }

    if (direction != s_last_direction)
    {
        /* First deflection in this direction: act at once, then wait out the
         * initial delay before repeating. Without the delay the setpoint would
         * slew at the task rate -- the original loop had no rate limiting at
         * all and ran free, so a brief nudge drove the target straight to its
         * limit. */
        s_last_direction = direction;
        s_next_repeat_ms = now_ms + APP_JOY_REPEAT_DELAY_MS;
        adjust_setpoint((float)direction * step_c);
    }
    else if ((int32_t)(now_ms - s_next_repeat_ms) >= 0)
    {
        s_next_repeat_ms = now_ms + APP_JOY_REPEAT_PERIOD_MS;
        adjust_setpoint((float)direction * step_c);
    }
    else
    {
        /* Holding, but not yet time to repeat. */
    }
}

ui_mode_t Ui_GetMode(void)
{
    return s_mode;
}

float Ui_GetSetpointC(void)
{
    return s_setpoint_c;
}

bool Ui_ConsumeModeChanged(void)
{
    const bool changed = s_mode_changed;
    s_mode_changed = false;
    return changed;
}

bool Ui_ConsumeSetpointChanged(void)
{
    const bool changed = s_setpoint_changed;
    s_setpoint_changed = false;
    return changed;
}