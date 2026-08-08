/**
  ******************************************************************************
  * @file    app_config.h
  * @brief   Central tuning and configuration for the Smart Fan application.
  *
  *          Every magic number in the application lives here. Control gains,
  *          task periods, actuator limits and sensor calibration are all
  *          editable from this one file, so commissioning never requires
  *          touching control or driver logic.
  *
  *          Target: STM32G071RBTx (Cortex-M0+, no FPU).
  *          All floating-point constants are single precision ('f' suffix).
  *          A missing 'f' promotes the whole expression to double and drags in
  *          the soft-double library -- do not omit it.
  ******************************************************************************
  */

#ifndef APP_CONFIG_H
#define APP_CONFIG_H

#ifdef __cplusplus
extern "C" {
#endif

/*=============================================================================
 * 1. SCHEDULER / TASK TIMING
 *
 * The cooperative scheduler dispatches each task at a fixed period. The PID
 * relies on APP_TASK_CONTROL_PERIOD_MS being honoured: Ki and Kd are only
 * meaningful against a known, constant dt.
 *===========================================================================*/

#define APP_TASK_INPUT_PERIOD_MS      20u   /* joystick + button polling      */
#define APP_TASK_CONTROL_PERIOD_MS   500u   /* temperature sample + PID       */
#define APP_TASK_FAN_PERIOD_MS        50u   /* duty slew / kickstart timing   */
#define APP_TASK_MONITOR_PERIOD_MS   200u   /* INA219 current supervision     */
#define APP_TASK_DISPLAY_PERIOD_MS   200u   /* ILI9341 refresh                */

/** Control loop sample interval in seconds, as seen by the PID. */
#define APP_PID_DT_S   ((float)APP_TASK_CONTROL_PERIOD_MS / 1000.0f)

/*=============================================================================
 * 2. PID CONTROLLER
 *
 * Error convention: e = T_measured - T_setpoint
 *   e > 0  ->  too hot  ->  increase fan duty
 * The actuator is one-sided: the fan can remove heat but never add it, so the
 * output floor is 0 %. This makes anti-windup mandatory, not optional -- when
 * ambient sits above the setpoint the loop saturates at 100 % indefinitely.
 *
 * Units: error in degrees Celsius, output in percent.
 *===========================================================================*/

#define APP_PID_KP            15.0f   /* %/degC     : 2 degC error -> 30 %    */
#define APP_PID_KI             0.25f  /* %/(degC*s) : Kp/Ti with Ti = 60 s    */
#define APP_PID_KD             0.0f   /* %*s/degC   : commission as PI first  */

/** Derivative filter coefficient N. Filter time constant = (Kd/Kp)/N.
 *  Typical 3..10. Ignored while Kd is 0. */
#define APP_PID_DERIV_N        5.0f

/** Symmetric deadband around the setpoint, in degC. Stops the loop hunting on
 *  ADC quantisation noise. Set to 0.0f to disable. */
#define APP_PID_DEADBAND_C     0.2f

#define APP_PID_OUT_MIN_PCT    0.0f
#define APP_PID_OUT_MAX_PCT  100.0f

/*=============================================================================
 * 3. FAN ACTUATOR (2-wire DC motor, low-side MOSFET on PA8 / TIM1_CH1)
 *
 * TIM1 clock = PCLK1 = 16 MHz.
 *   CubeMX configures PSC = 63, ARR = 19999  ->  12.5 Hz. That is far too slow
 *   for a DC motor: it produces visible speed pulsation, torque ripple, and it
 *   aliases the INA219 current readings (each 532 us conversion lands randomly
 *   in either the ON or the OFF phase of an 80 ms period).
 *
 *   Fan_Init() reprograms the timer at run time to:
 *   PSC = 0, ARR = 639  ->  16 MHz / 640 = 25 kHz, 640 duty steps.
 *
 * The override lives in fan_driver.c rather than in the .ioc so that the
 * CubeMX project file and the generated code stay consistent with each other.
 * See the commentary in Fan_Init() for the full rationale.
 *===========================================================================*/

#define APP_FAN_PWM_PSC                0u    /* TIM1 prescaler, applied at run time */
#define APP_FAN_PWM_ARR              639u    /* TIM1 auto-reload, applied at run time */

/** Lowest duty at which the motor keeps turning once already spinning. */
#define APP_FAN_DUTY_MIN_RUN_PCT     22.0f

/** Duty below which the fan is commanded fully off. Must be < MIN_RUN to give
 *  hysteresis, otherwise the fan chatters on/off around the threshold. */
#define APP_FAN_DUTY_STOP_PCT        16.0f

/** Break-away pulse applied when starting from standstill. A 2-wire DC motor
 *  will not start at 22 % duty -- it needs full voltage to overcome stiction,
 *  after which it will happily run down at the minimum. */
#define APP_FAN_KICKSTART_PCT       100.0f
#define APP_FAN_KICKSTART_MS         250u

/** Output slew limit. Produces the "soft transitions" requirement:
 *  40 %/s ramps the full range in 2.5 s. */
#define APP_FAN_SLEW_PCT_PER_S       40.0f

/*=============================================================================
 * 4. TEMPERATURE SENSOR (NTC thermistor, PA0 / ADC1_IN0, rank 1)
 *
 * Original calibration polynomial, preserved. It returned tenths of a degree
 * (241 = 24.1 degC); here it is scaled to return degC directly as a float, and
 * evaluated by Horner's method rather than three pow() calls.
 *===========================================================================*/

#define APP_TEMP_POLY_C3     (-0.000000042f)
#define APP_TEMP_POLY_C2     ( 0.000312f)
#define APP_TEMP_POLY_C1     (-0.97977f)
#define APP_TEMP_POLY_C0     ( 1303.87f)
#define APP_TEMP_POLY_SCALE  ( 0.1f)      /* tenths of degC -> degC          */

/** ADC range over which the polynomial fit is valid. Outside this window the
 *  cubic diverges wildly, so the input is clamped before evaluation. */
#define APP_TEMP_ADC_VALID_MIN   400u
#define APP_TEMP_ADC_VALID_MAX  3800u

/** Hard clamp on the reported temperature, degC. */
#define APP_TEMP_MIN_C          (-10.0f)
#define APP_TEMP_MAX_C          (120.0f)

/** Consecutive out-of-range readings before the sensor is declared faulty. */
#define APP_TEMP_FAULT_COUNT        5u

/** Fan duty commanded when the temperature reading cannot be trusted, %.
 *  Fails safe toward cooling: a dead thermistor must not leave the fan off. */
#define APP_TEMP_FAULT_DUTY_PCT    60.0f

/** Software despiking. The ADC is read APP_ADC_BURST_SAMPLES times back to
 *  back (~13 us per pair) and the median is taken, which rejects single-sample
 *  spikes without adding latency. A first-order IIR then smooths across
 *  control periods. Hardware oversampling would do the first job for free, but
 *  enabling it requires a CubeMX regeneration, so it is done in software. */
#define APP_ADC_BURST_SAMPLES       5u      /* must be odd, <= 9             */
#define APP_TEMP_IIR_ALPHA          0.30f   /* 0..1; lower = smoother        */

/** Bounded timeout for a single ADC conversion, ms. Replaces HAL_MAX_DELAY:
 *  a stuck ADC should surface as a fault, not as a silent hang. */
#define APP_ADC_TIMEOUT_MS          10u

/*=============================================================================
 * 5. SETPOINT AND USER INPUT (joystick axis on PA4 / ADC1_IN4, rank 2)
 *===========================================================================*/

#define APP_SETPOINT_MIN_C          15.0f
#define APP_SETPOINT_MAX_C          45.0f
#define APP_SETPOINT_DEFAULT_C      20.0f

#define APP_SETPOINT_STEP_SLOW_C     0.1f
#define APP_SETPOINT_STEP_FAST_C     1.0f

/** Joystick axis, raw 12-bit ADC counts. */
#define APP_JOY_NEUTRAL_COUNTS      2200u
#define APP_JOY_DEADBAND_COUNTS      600u   /* slow region threshold          */
#define APP_JOY_FAST_HIGH_COUNTS    4000u   /* full deflection up             */
#define APP_JOY_FAST_LOW_COUNTS      300u   /* full deflection down           */

/** Auto-repeat: first step, then accelerating repeats while held. */
#define APP_JOY_REPEAT_DELAY_MS      400u
#define APP_JOY_REPEAT_PERIOD_MS     120u

/** Button debounce window, ms. */
#define APP_BUTTON_DEBOUNCE_MS        50u

/*=============================================================================
 * 6. CURRENT SUPERVISION (INA219, I2C1)
 *
 * NOTE: the original calibration table {65410, 65444, 65460} is int16 negative
 * current (-126, -92, -76 mA) reinterpreted as unsigned -- the shunt is wired
 * backwards. Set APP_CURRENT_INVERTED to 1 to correct in software, or swap the
 * shunt leads and set it to 0.
 *
 * Those numbers are ALSO invalid once PWM moves to 25 kHz: at 12.5 Hz each
 * INA219 conversion was a random snapshot of either the ON or OFF phase.
 * Recalibrate the two constants below after the timer change.
 *===========================================================================*/

#define APP_CURRENT_INVERTED            1

/** Expected current model: I_mA ~= OFFSET + SLOPE * duty_pct. Measure at two
 *  duty points on your hardware and fill these in. */
#define APP_CURRENT_OFFSET_MA           0.0f
#define APP_CURRENT_SLOPE_MA_PER_PCT    1.6f

/** Absolute tolerance band around the expected current before a fault counts. */
#define APP_CURRENT_TOLERANCE_MA       40.0f

/** Consecutive out-of-band samples required to latch a fault. Prevents a single
 *  noisy I2C read from stopping the fan. */
#define APP_CURRENT_FAULT_COUNT         5u

/** Settling time after a duty change before current is judged, ms. */
#define APP_CURRENT_SETTLE_MS         500u

/** Cooldown before the controller retries after a latched fault, ms. */
#define APP_FAULT_RETRY_MS           5000u

/*=============================================================================
 * 6b. INTERRUPT PRIORITIES
 *
 * CubeMX assigns EXTI2_3 and SysTick BOTH priority 0. The Cortex-M0+ has no
 * sub-priority levels, so equal priority means neither can preempt the other:
 * any time spent in the button handler is time SysTick cannot run, and because
 * SysTick has a single pending bit, every tick missed during that window is
 * lost outright, not merely deferred.
 *
 * App_Init() lowers EXTI2_3 to APP_IRQ_PRIO_EXTI so SysTick always wins. This
 * matters because the scheduler derives the PID sample interval from
 * HAL_GetTick(), and a drifting dt silently rescales ki and kd.
 *===========================================================================*/

#define APP_IRQ_PRIO_EXTI            3u     /* lowest on Cortex-M0+ (0..3)   */

/*=============================================================================
 * 7. DISPLAY LAYOUT (ILI9341, 320x240 landscape, Font_64x104)
 *===========================================================================*/

#define APP_DISP_Y_SETUP_ACTUAL     11u
#define APP_DISP_Y_SETUP_TARGET    115u
#define APP_DISP_Y_MONITOR          68u

#define APP_DISP_X_DIGIT_TENS       16u
#define APP_DISP_X_DIGIT_UNITS      80u
#define APP_DISP_X_DECIMAL_POINT   144u
#define APP_DISP_X_DIGIT_TENTHS    176u
#define APP_DISP_X_UNIT_SYMBOL     240u

#ifdef __cplusplus
}
#endif

#endif /* APP_CONFIG_H */