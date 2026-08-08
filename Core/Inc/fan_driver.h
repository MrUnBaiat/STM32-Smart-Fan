/**
  ******************************************************************************
  * @file    fan_driver.h
  * @brief   PWM fan actuator: duty in percent, with the real motor's
  *          behaviour handled here rather than inside the controller.
  *
  *          A 2-wire DC motor driven through a MOSFET is not the ideal linear
  *          actuator a PID assumes. It has three inconvenient properties:
  *
  *            1. It will not turn at all below some minimum duty.
  *            2. The duty needed to START it from standstill is well above the
  *               duty needed to KEEP it turning, because static friction
  *               exceeds kinetic friction.
  *            3. Stepping the duty abruptly is audible and mechanically harsh.
  *
  *          Confronting the PID with any of that would mean contaminating a
  *          clean linear controller with plant-specific special cases. Instead
  *          the controller sees an ideal 0-100 % actuator and this module owns
  *          the compensation: an on/off hysteresis band, a full-power
  *          break-away pulse when starting, and a slew limit on every change.
  ******************************************************************************
  */

#ifndef FAN_DRIVER_H
#define FAN_DRIVER_H

#include "main.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Observable state of the actuator, for the UI and for logging. */
typedef enum
{
    FAN_STATE_STOPPED = 0,   /**< Output at 0 %, rotor assumed at rest.       */
    FAN_STATE_KICKSTART,     /**< Break-away pulse in progress.               */
    FAN_STATE_RUNNING,       /**< Tracking the requested duty via the slew.   */
    FAN_STATE_FAULT          /**< Latched off by Fan_Fault(); ignores duty.   */
} fan_state_t;

/**
 * @brief Configure the timer for fan PWM and start the output at 0 %.
 *
 * Reprograms the prescaler and auto-reload to APP_FAN_PWM_PSC / APP_FAN_PWM_ARR
 * (25 kHz) before starting, overriding the 12.5 Hz that CubeMX generated.
 * See the extended rationale in the implementation.
 *
 * @param htim    Initialised timer handle (MX_TIM1_Init must already have run).
 * @param channel TIM_CHANNEL_x carrying the fan output.
 */
void Fan_Init(TIM_HandleTypeDef *htim, uint32_t channel);

/**
 * @brief Request a duty cycle. Takes effect gradually via Fan_Task().
 * @param duty_pct Target duty, 0..100. Values outside are clamped.
 *
 * This is the only entry point the controller needs. It is safe to call at any
 * rate, including faster than Fan_Task() runs; only the most recent request
 * matters.
 */
void Fan_SetDuty(float duty_pct);

/**
 * @brief Advance the slew limiter and the start-up state machine.
 * @param now_ms Millisecond timestamp (HAL_GetTick()).
 *
 * Call every APP_TASK_FAN_PERIOD_MS. Timing is taken from @p now_ms rather
 * than assumed from the call period, so a late call ramps by the correct
 * amount instead of stalling the ramp.
 */
void Fan_Task(uint32_t now_ms);

/**
 * @brief Stop immediately, bypassing the slew limit.
 *
 * For fault paths only. Normal stopping should go through Fan_SetDuty(0.0f) so
 * the motor spins down gracefully.
 */
void Fan_Stop(void);

/**
 * @brief Latch the fan off until Fan_ClearFault(). Duty requests are ignored
 *        while latched.
 */
void Fan_Fault(void);

/** @brief Release a latched fault and return to FAN_STATE_STOPPED. */
void Fan_ClearFault(void);

/** @brief Duty currently applied to the timer, %. Differs from the requested
 *         duty while slewing, during kickstart, and when below the minimum. */
float Fan_GetAppliedDuty(void);

/** @brief Duty most recently requested by the controller, %. */
float Fan_GetRequestedDuty(void);

/** @brief Current actuator state. */
fan_state_t Fan_GetState(void);

/** @brief True when the rotor should be turning; used to decide whether the
 *         current monitor's readings are meaningful. */
bool Fan_IsSpinning(void);

#ifdef __cplusplus
}
#endif

#endif /* FAN_DRIVER_H */