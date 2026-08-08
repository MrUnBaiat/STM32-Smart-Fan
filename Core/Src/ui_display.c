/**
  ******************************************************************************
  * @file    ui_display.c
  * @brief   ILI9341 rendering. See ui_display.h.
  ******************************************************************************
  */

#include "ui_display.h"
#include "app_config.h"

#include "ili9341.h"

#include "fonts.h"

/* -------------------------------------------------------------------------- */
/* Types                                                                      */
/* -------------------------------------------------------------------------- */

/**
 * @brief One "NN.N C" readout at a fixed vertical position.
 *
 * @c shown holds the value currently on the glass, in tenths of a degree, so
 * the renderer can compare digit by digit. @c painted distinguishes "nothing
 * drawn yet" from "drawing 0.0", which matters after a full-screen clear.
 */
typedef struct
{
    uint16_t y;
    int16_t  shown_tenths;
    bool     painted;
} readout_t;

/* -------------------------------------------------------------------------- */
/* Module state                                                               */
/* -------------------------------------------------------------------------- */

static readout_t s_primary;     /**< measured temperature                    */
static readout_t s_secondary;   /**< target temperature, UI_MODE_SETUP only  */

static float s_temperature_c;
static float s_setpoint_c;
static bool  s_fault;
static bool  s_fault_shown;

/* -------------------------------------------------------------------------- */
/* Local helpers                                                              */
/* -------------------------------------------------------------------------- */

/**
 * @brief Convert degrees to tenths, constrained to what the layout can show.
 *
 * The three-digit layout covers 0.0 to 99.9 degC. The original code assumed
 * that range implicitly: a negative temperature assigned to its uint16_t
 * would have wrapped to roughly 65000 and rendered as garbage.
 */
static int16_t to_display_tenths(float celsius)
{
    float tenths = celsius * 10.0f;

    if (tenths <   0.0f) { tenths =   0.0f; }
    if (tenths > 999.0f) { tenths = 999.0f; }

    return (int16_t)(tenths + 0.5f);
}

static void write_char_at(uint16_t x, uint16_t y, char c)
{
    ILI9341_Select();
    ILI9341_WriteChar(x, y, c, Font_64x104, ILI9341_WHITE, ILI9341_BLACK);
    ILI9341_Unselect();
}

/** @brief Draw the parts of a readout that never change: the point and unit. */
static void paint_static(uint16_t y)
{
    write_char_at(APP_DISP_X_DECIMAL_POINT, y, '.');
    write_char_at(APP_DISP_X_UNIT_SYMBOL,   y, 'C');
}

/**
 * @brief Redraw only the digits that differ from what is displayed.
 *
 * Each digit is compared against the same position in the previous value.
 * The original implementation compared the tens digit of the new value with
 * the *units* digit of the old one ((prev % 100) % 10 rather than / 10), and
 * used that same expression again for the hundreds place, so two of the three
 * digits refreshed on the wrong condition and could be left stale.
 */
static void paint_readout(readout_t *r, int16_t tenths)
{
    if (r->painted && (r->shown_tenths == tenths))
    {
        return;
    }

    const int16_t old = r->shown_tenths;
    const bool    all = !r->painted;

    const int16_t d_tens   = (tenths / 100) % 10;
    const int16_t d_units  = (tenths / 10)  % 10;
    const int16_t d_tenths =  tenths        % 10;

    if (all || (d_tens != ((old / 100) % 10)))
    {
        write_char_at(APP_DISP_X_DIGIT_TENS, r->y, (char)('0' + d_tens));
    }
    if (all || (d_units != ((old / 10) % 10)))
    {
        write_char_at(APP_DISP_X_DIGIT_UNITS, r->y, (char)('0' + d_units));
    }
    if (all || (d_tenths != (old % 10)))
    {
        write_char_at(APP_DISP_X_DIGIT_TENTHS, r->y, (char)('0' + d_tenths));
    }

    r->shown_tenths = tenths;
    r->painted      = true;
}

/** @brief Clear the screen and lay out the fields for the given mode. */
static void repaint_all(ui_mode_t mode)
{
    ILI9341_FillScreen(ILI9341_BLACK);

    s_primary.painted   = false;
    s_secondary.painted = false;

    if (mode == UI_MODE_SETUP)
    {
        s_primary.y   = APP_DISP_Y_SETUP_ACTUAL;
        s_secondary.y = APP_DISP_Y_SETUP_TARGET;
        paint_static(s_primary.y);
        paint_static(s_secondary.y);
    }
    else
    {
        s_primary.y = APP_DISP_Y_MONITOR;
        paint_static(s_primary.y);
    }

    s_fault_shown = !s_fault;   /* force the indicator to be re-evaluated */
}

/* -------------------------------------------------------------------------- */
/* Public API                                                                 */
/* -------------------------------------------------------------------------- */

void Display_Init(void)
{
    s_temperature_c = 0.0f;
    s_setpoint_c    = APP_SETPOINT_DEFAULT_C;
    s_fault         = false;
    s_fault_shown   = false;

    s_primary.painted   = false;
    s_secondary.painted = false;

    /* Deselect before initialising: the chip-select line is driven low by
     * MX_GPIO_Init's default output state, and the panel needs a clean
     * transition at the start of its reset sequence. */
    ILI9341_Unselect();
    ILI9341_Init();

    repaint_all(Ui_GetMode());
}

void Display_SetTemperature(float celsius)
{
    s_temperature_c = celsius;
}

void Display_SetSetpoint(float celsius)
{
    s_setpoint_c = celsius;
}

void Display_SetFault(bool fault)
{
    s_fault = fault;
}

void Display_Task(void)
{
    const ui_mode_t mode = Ui_GetMode();

    if (Ui_ConsumeModeChanged())
    {
        repaint_all(mode);
    }

    /* The measured temperature is shown in both modes. The original firmware
     * updated only the target while editing, so the actual reading froze on
     * screen for as long as the user stayed in setup. */
    paint_readout(&s_primary, to_display_tenths(s_temperature_c));

    if (mode == UI_MODE_SETUP)
    {
        paint_readout(&s_secondary, to_display_tenths(s_setpoint_c));
    }

    if (s_fault != s_fault_shown)
    {
        /* A marker in place of the unit symbol on the primary readout: '?'
         * when the sensor cannot be trusted, 'C' otherwise. Cheap, and it
         * avoids the reading looking authoritative when it is not. */
        write_char_at(APP_DISP_X_UNIT_SYMBOL, s_primary.y, s_fault ? '?' : 'C');
        s_fault_shown = s_fault;
    }
}