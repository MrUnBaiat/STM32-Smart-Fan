/**
  ******************************************************************************
  * @file    fan_monitor.c
  * @brief   INA219 motor-current supervision. See fan_monitor.h.
  ******************************************************************************
  */

#include "fan_monitor.h"
#include "fan_driver.h"
#include "app_config.h"

#include <stddef.h>
#include <math.h>

/* -------------------------------------------------------------------------- */
/* Module state                                                               */
/* -------------------------------------------------------------------------- */

static INA219_t        *s_ina;
static fan_mon_status_t s_status;
static int16_t          s_current_ma;

static float    s_last_duty_pct;
static uint32_t s_duty_changed_ms;
static uint32_t s_out_of_band_run;
static uint32_t s_fault_latched_ms;
static bool     s_have_timebase;

/* -------------------------------------------------------------------------- */
/* Local helpers                                                              */
/* -------------------------------------------------------------------------- */

static inline uint32_t elapsed_ms(uint32_t now, uint32_t since)
{
    return now - since;
}

/** @brief Current the fan is expected to draw at a given duty, mA. */
static float expected_current_ma(float duty_pct)
{
    return APP_CURRENT_OFFSET_MA + (APP_CURRENT_SLOPE_MA_PER_PCT * duty_pct);
}

/* -------------------------------------------------------------------------- */
/* Public API                                                                 */
/* -------------------------------------------------------------------------- */

void Monitor_Init(INA219_t *ina)
{
    s_ina              = ina;
    s_status           = (ina == NULL) ? FAN_MON_DISABLED : FAN_MON_UNKNOWN;
    s_current_ma       = 0;
    s_last_duty_pct    = 0.0f;
    s_duty_changed_ms  = 0u;
    s_out_of_band_run  = 0u;
    s_fault_latched_ms = 0u;
    s_have_timebase    = false;
}

void Monitor_Task(uint32_t now_ms)
{
    if (s_ina == NULL)
    {
        s_status = FAN_MON_DISABLED;
        return;
    }

    if (!s_have_timebase)
    {
        s_duty_changed_ms = now_ms;
        s_have_timebase   = true;
    }

    /* ---- Latched fault: wait out the cooldown, then allow a retry -------- */
    if (s_status == FAN_MON_FAULT)
    {
        if (elapsed_ms(now_ms, s_fault_latched_ms) >= APP_FAULT_RETRY_MS)
        {
            Fan_ClearFault();
            s_out_of_band_run = 0u;
            s_duty_changed_ms = now_ms;
            s_status          = FAN_MON_UNKNOWN;
        }
        return;
    }

    /* ---- Only judge a fan that is actually running ----------------------- */
    if (!Fan_IsSpinning())
    {
        s_out_of_band_run = 0u;
        s_status          = FAN_MON_UNKNOWN;
        s_last_duty_pct   = Fan_GetAppliedDuty();
        s_duty_changed_ms = now_ms;
        return;
    }

    /* ---- Allow the motor to settle after any change in duty -------------- */
    const float duty = Fan_GetAppliedDuty();

    if (fabsf(duty - s_last_duty_pct) > 0.5f)
    {
        s_last_duty_pct   = duty;
        s_duty_changed_ms = now_ms;
    }

    if (elapsed_ms(now_ms, s_duty_changed_ms) < APP_CURRENT_SETTLE_MS)
    {
        /* Inrush during acceleration is legitimately far above the steady
         * draw. Judging it would trip the fault on every speed change. */
        s_status = FAN_MON_UNKNOWN;
        return;
    }

    /* ---- Read and evaluate ---------------------------------------------- */
    int16_t reading = INA219_ReadCurrent(s_ina);

#if APP_CURRENT_INVERTED
    /* The shunt is wired with reversed polarity, so readings come back
     * negative. The original code stored them in unsigned variables, which is
     * why its calibration table held values like 65410 -- that is -126 mA
     * reinterpreted. Correcting the sign here keeps the rest of the module
     * working in ordinary signed milliamps. */
    reading = (int16_t)(-reading);
#endif

    s_current_ma = reading;

    const float expected = expected_current_ma(duty);
    const float error    = fabsf((float)reading - expected);

    if (error > APP_CURRENT_TOLERANCE_MA)
    {
        /* Require several consecutive bad samples. A single noisy I2C
         * transaction should not stop the motor. */
        s_out_of_band_run++;

        if (s_out_of_band_run >= APP_CURRENT_FAULT_COUNT)
        {
            Fan_Fault();
            s_status           = FAN_MON_FAULT;
            s_fault_latched_ms = now_ms;
        }
    }
    else
    {
        s_out_of_band_run = 0u;
        s_status          = FAN_MON_OK;
    }
}

fan_mon_status_t Monitor_GetStatus(void)
{
    return s_status;
}

int16_t Monitor_GetCurrentMa(void)
{
    return s_current_ma;
}