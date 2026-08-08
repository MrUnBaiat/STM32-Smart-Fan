/**
  ******************************************************************************
  * @file    temp_sensor.c
  * @brief   NTC thermistor conversion and filtering. See temp_sensor.h.
  ******************************************************************************
  */

#include "temp_sensor.h"
#include "app_config.h"

/* -------------------------------------------------------------------------- */
/* Module state                                                               */
/* -------------------------------------------------------------------------- */

static float    s_filtered_c;
static uint32_t s_reject_run;    /**< consecutive rejected readings           */
static bool     s_seeded;        /**< true once a real sample has been taken  */

/* -------------------------------------------------------------------------- */
/* Local helpers                                                              */
/* -------------------------------------------------------------------------- */

static inline float clampf(float v, float lo, float hi)
{
    if (v < lo) { return lo; }
    if (v > hi) { return hi; }
    return v;
}

/* -------------------------------------------------------------------------- */
/* Public API                                                                 */
/* -------------------------------------------------------------------------- */

void Temp_Init(float initial_c)
{
    s_filtered_c = clampf(initial_c, APP_TEMP_MIN_C, APP_TEMP_MAX_C);
    s_reject_run = 0u;
    s_seeded     = false;
}

float Temp_ConvertRaw(uint16_t adc_counts)
{
    const float x = (float)adc_counts;

    /* Horner's method: c0 + x*(c1 + x*(c2 + x*c3)).
     *
     * Identical mathematics to the original
     *     c3*pow(x,3) + c2*pow(x,2) + c1*x + c0
     * but three multiplies and three adds instead of three pow() calls, and
     * entirely in single precision. Every constant carries an 'f' suffix; a
     * single missing one would promote the whole expression to double and pull
     * in the soft-double library on a core with no FPU at all. */
    float tenths_c = APP_TEMP_POLY_C3;
    tenths_c = (tenths_c * x) + APP_TEMP_POLY_C2;
    tenths_c = (tenths_c * x) + APP_TEMP_POLY_C1;
    tenths_c = (tenths_c * x) + APP_TEMP_POLY_C0;

    /* The original polynomial returned tenths of a degree (241 == 24.1 degC).
     * Everything downstream works in degrees, so the scaling happens once,
     * here, rather than being rediscovered at each call site. */
    return clampf(tenths_c * APP_TEMP_POLY_SCALE, APP_TEMP_MIN_C, APP_TEMP_MAX_C);
}

bool Temp_Update(uint16_t adc_counts)
{
    if ((adc_counts < APP_TEMP_ADC_VALID_MIN) ||
        (adc_counts > APP_TEMP_ADC_VALID_MAX))
    {
        /* Saturate the counter rather than let it wrap. A sensor that has been
         * disconnected for an hour must not momentarily look healthy again
         * when the count rolls over. */
        if (s_reject_run < APP_TEMP_FAULT_COUNT)
        {
            s_reject_run++;
        }
        return false;
    }

    const float sample_c = Temp_ConvertRaw(adc_counts);

    if (!s_seeded)
    {
        /* Adopt the first good sample outright. Running it through the IIR
         * would make the reading crawl from the seed value toward reality over
         * several seconds, and the controller would act on the difference. */
        s_filtered_c = sample_c;
        s_seeded     = true;
    }
    else
    {
        s_filtered_c += APP_TEMP_IIR_ALPHA * (sample_c - s_filtered_c);
    }

    s_reject_run = 0u;
    return true;
}

float Temp_GetCelsius(void)
{
    return s_filtered_c;
}

bool Temp_IsValid(void)
{
    return s_seeded && (s_reject_run < APP_TEMP_FAULT_COUNT);
}