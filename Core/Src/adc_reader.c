/**
  ******************************************************************************
  * @file    adc_reader.c
  * @brief   Deterministic dual-channel ADC acquisition. See adc_reader.h.
  ******************************************************************************
  */

#include "adc_reader.h"
#include "app_config.h"

#include <stddef.h>

/* -------------------------------------------------------------------------- */
/* Module state                                                               */
/* -------------------------------------------------------------------------- */

static ADC_HandleTypeDef *s_hadc;
static uint32_t           s_error_count;

/* -------------------------------------------------------------------------- */
/* Local helpers                                                              */
/* -------------------------------------------------------------------------- */

/**
 * @brief Median of a small array, by insertion sort on a local copy.
 *
 * N is fixed at APP_ADC_BURST_SAMPLES (5 by default), so an insertion sort is
 * both the fastest option and the smallest. Sorting a copy keeps the caller's
 * acquisition order intact, which is useful when stepping through in a
 * debugger.
 */
static uint16_t median_u16(const uint16_t *values, uint32_t count)
{
    uint16_t sorted[APP_ADC_BURST_SAMPLES];

    if ((count == 0u) || (count > APP_ADC_BURST_SAMPLES))
    {
        return 0u;
    }

    for (uint32_t i = 0u; i < count; i++)
    {
        uint16_t key = values[i];
        uint32_t j   = i;

        while ((j > 0u) && (sorted[j - 1u] > key))
        {
            sorted[j] = sorted[j - 1u];
            j--;
        }
        sorted[j] = key;
    }

    return sorted[count / 2u];
}

/**
 * @brief Convert one rank and return its result.
 * @return true on success; false on timeout.
 */
static bool convert_one(uint16_t *out)
{
    if (HAL_ADC_Start(s_hadc) != HAL_OK)
    {
        return false;
    }

    /* A bounded timeout rather than HAL_MAX_DELAY. The original code would
     * have blocked the entire application forever on a stalled ADC; here the
     * failure propagates upward and the fan falls back to a safe duty. */
    if (HAL_ADC_PollForConversion(s_hadc, APP_ADC_TIMEOUT_MS) != HAL_OK)
    {
        return false;
    }

    *out = (uint16_t)HAL_ADC_GetValue(s_hadc);
    return true;
}

/**
 * @brief Read rank 1 then rank 2 as an atomic pair.
 *
 * The leading HAL_ADC_Stop() is the important part: it returns the sequencer
 * to rank 1 regardless of how many conversions ran previously, so this
 * function cannot inherit a misaligned sequencer from an aborted call.
 */
static bool read_pair(uint16_t *thermistor, uint16_t *joystick)
{
    (void)HAL_ADC_Stop(s_hadc);

    if (!convert_one(thermistor)) { (void)HAL_ADC_Stop(s_hadc); return false; }
    if (!convert_one(joystick))   { (void)HAL_ADC_Stop(s_hadc); return false; }

    (void)HAL_ADC_Stop(s_hadc);
    return true;
}

/* -------------------------------------------------------------------------- */
/* Public API                                                                 */
/* -------------------------------------------------------------------------- */

void Adc_Init(ADC_HandleTypeDef *hadc)
{
    s_hadc        = hadc;
    s_error_count = 0u;
}

bool Adc_ReadAll(adc_sample_t *out)
{
    uint16_t therm[APP_ADC_BURST_SAMPLES];
    uint16_t joy[APP_ADC_BURST_SAMPLES];

    if ((s_hadc == NULL) || (out == NULL))
    {
        return false;
    }

    for (uint32_t i = 0u; i < APP_ADC_BURST_SAMPLES; i++)
    {
        if (!read_pair(&therm[i], &joy[i]))
        {
            s_error_count++;
            return false;
        }
    }

    out->thermistor = median_u16(therm, APP_ADC_BURST_SAMPLES);
    out->joystick   = median_u16(joy,   APP_ADC_BURST_SAMPLES);

    s_error_count = 0u;
    return true;
}

uint32_t Adc_GetErrorCount(void)
{
    return s_error_count;
}