/**
  ******************************************************************************
  * @file    temp_sensor.h
  * @brief   NTC thermistor ADC counts -> degrees Celsius.
  *
  *          Wraps the original calibration polynomial with three things it was
  *          missing: a validity range, a smoothing filter, and single-precision
  *          evaluation.
  *
  *          The original implementation called pow() three times per reading.
  *          pow() takes and returns double; the Cortex-M0+ has no FPU, so that
  *          pulled the soft-double library into a project that otherwise needs
  *          only single precision, for a polynomial that Horner's method
  *          evaluates in three multiplies and three adds.
  *
  *          Like adc_reader, this module is deliberately free of any dependency
  *          on how the counts were acquired -- it is fed raw counts and has no
  *          opinion about DMA, polling, or test injection.
  ******************************************************************************
  */

#ifndef TEMP_SENSOR_H
#define TEMP_SENSOR_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Reset the filter and seed it with a plausible starting value.
 * @param initial_c Assumed temperature before the first real sample, degC.
 *                  Seeding avoids the filter ramping up from 0 degC and
 *                  briefly commanding full fan speed at power-on.
 */
void Temp_Init(float initial_c);

/**
 * @brief Feed one raw ADC reading and advance the filter.
 *
 * @param adc_counts Raw 12-bit thermistor reading.
 * @return true if the reading was inside the calibrated range and the filter
 *         was updated; false if it was rejected, in which case the previous
 *         filtered value is retained.
 *
 * Readings outside [APP_TEMP_ADC_VALID_MIN, APP_TEMP_ADC_VALID_MAX] are
 * rejected rather than clamped. A cubic fitted over a limited span diverges
 * rapidly outside it, and an open or shorted thermistor lands exactly there --
 * so an out-of-range count is far more likely to mean a broken sensor than an
 * extreme temperature.
 */
bool Temp_Update(uint16_t adc_counts);

/** @brief Latest filtered temperature in degrees Celsius. */
float Temp_GetCelsius(void);

/**
 * @brief Whether the filtered value is currently trustworthy.
 *
 * False after APP_TEMP_FAULT_COUNT consecutive rejected readings, and until
 * the first accepted reading after Temp_Init().
 */
bool Temp_IsValid(void);

/**
 * @brief Convert raw counts to degrees Celsius with no filtering or state.
 *
 * Exposed for unit testing and for one-off diagnostics.
 */
float Temp_ConvertRaw(uint16_t adc_counts);

#ifdef __cplusplus
}
#endif

#endif /* TEMP_SENSOR_H */