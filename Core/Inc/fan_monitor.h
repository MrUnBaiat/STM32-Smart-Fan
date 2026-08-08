/**
  ******************************************************************************
  * @file    fan_monitor.h
  * @brief   INA219 motor-current supervision: stall and open-circuit detection.
  *
  *          Compares measured current against a linear model of what the
  *          present duty cycle ought to draw. A rotor that has jammed draws
  *          locked-rotor current and heats rapidly; a disconnected motor draws
  *          essentially none. Both show up as the measurement leaving the band
  *          around the expected value.
  *
  *          The original implementation compared against a three-entry lookup
  *          table indexed by a speed code. Two things made that unusable for
  *          continuous control: the index was computed as (duty / 5000) - 1,
  *          which yields 255 for any duty below 5000 and reads far outside the
  *          array, and the table itself was calibrated while PWM ran at
  *          12.5 Hz, where each 532 us INA219 conversion sampled the ON or the
  *          OFF phase at random. Its three constants decreased in magnitude as
  *          speed increased -- aliasing, not current.
  ******************************************************************************
  */

#ifndef FAN_MONITOR_H
#define FAN_MONITOR_H

/* main.h must precede INA219.h: the imported driver header references
 * I2C_HandleTypeDef and uint8_t without including anything that declares
 * them, so it only compiles when something else has pulled in the HAL first.
 * Including main.h here makes this header self-contained regardless of
 * include order at the call site. */
#include "main.h"
#include "INA219.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
    FAN_MON_DISABLED = 0,  /**< No sensor; supervision inactive.             */
    FAN_MON_UNKNOWN,       /**< Fan stopped or duty still settling.          */
    FAN_MON_OK,            /**< Current matches the expected draw.           */
    FAN_MON_FAULT          /**< Out of band; fan has been latched off.       */
} fan_mon_status_t;

/**
 * @brief Bind to an INA219 instance.
 * @param ina Initialised sensor, or NULL to run with supervision disabled.
 *
 * Passing NULL is a supported configuration: if the sensor fails to
 * enumerate, temperature control should still work, just without the safety
 * net. The original code spun forever in its init retry loop instead.
 */
void Monitor_Init(INA219_t *ina);

/**
 * @brief Sample the current and evaluate it. Call every
 *        APP_TASK_MONITOR_PERIOD_MS.
 * @param now_ms Millisecond timestamp.
 */
void Monitor_Task(uint32_t now_ms);

/** @brief Current supervision status. */
fan_mon_status_t Monitor_GetStatus(void);

/** @brief Most recent current reading in mA, sign-corrected. */
int16_t Monitor_GetCurrentMa(void);

#ifdef __cplusplus
}
#endif

#endif /* FAN_MONITOR_H */