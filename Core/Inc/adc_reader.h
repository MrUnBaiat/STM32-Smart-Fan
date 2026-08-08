/**
  ******************************************************************************
  * @file    adc_reader.h
  * @brief   Deterministic dual-channel ADC acquisition for the Smart Fan.
  *
  *          ADC1 is configured by CubeMX with ScanConvMode enabled,
  *          DiscontinuousConvMode enabled and NbrOfConversion = 2, so each
  *          HAL_ADC_Start() converts exactly one rank and advances the
  *          sequencer:
  *
  *              rank 1 -> ADC_CHANNEL_0 -> PA0 -> NTC thermistor
  *              rank 2 -> ADC_CHANNEL_4 -> PA4 -> joystick axis
  *
  *          The original application read these ranks in a different order
  *          depending on which UI mode was active, relying on an untracked
  *          "dummy read" to keep the sequencer aligned. Any missed or extra
  *          conversion silently swapped the thermistor and the joystick, which
  *          would have fed a joystick position into the temperature
  *          polynomial. This module removes the ambiguity: every acquisition
  *          resets the sequencer, reads both ranks in a fixed order, and
  *          returns them together or fails as a unit.
  ******************************************************************************
  */

#ifndef ADC_READER_H
#define ADC_READER_H

#include "main.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** One consistent acquisition of both analogue inputs, raw 12-bit counts. */
typedef struct
{
    uint16_t thermistor;   /**< PA0 / ADC1_IN0, rank 1. */
    uint16_t joystick;     /**< PA4 / ADC1_IN4, rank 2. */
} adc_sample_t;

/**
 * @brief Bind the module to an ADC handle. Does not start a conversion.
 * @param hadc Initialised ADC handle (MX_ADC1_Init must already have run).
 */
void Adc_Init(ADC_HandleTypeDef *hadc);

/**
 * @brief Acquire both channels, median-filtered.
 *
 * Performs APP_ADC_BURST_SAMPLES back-to-back acquisitions of the pair and
 * returns the per-channel median, which rejects isolated spikes without the
 * latency of an averaging filter. Total blocking time is roughly
 * APP_ADC_BURST_SAMPLES * 13 us at the configured sampling time -- short
 * enough to run from the cooperative scheduler without disturbing it.
 *
 * @param[out] out Destination. Untouched on failure.
 * @return true on success; false if any conversion timed out, in which case
 *         the caller should treat the reading as missing rather than stale.
 */
bool Adc_ReadAll(adc_sample_t *out);

/**
 * @brief Number of consecutive failed acquisitions since the last success.
 *        Lets the application escalate from "one bad read" to "sensor fault".
 */
uint32_t Adc_GetErrorCount(void);

#ifdef __cplusplus
}
#endif

#endif /* ADC_READER_H */