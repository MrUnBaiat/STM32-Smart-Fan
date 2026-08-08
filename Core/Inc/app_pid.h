/**
  ******************************************************************************
  * @file    app_pid.h
  * @brief   Discrete-time PID controller with anti-windup and filtered
  *          derivative, intended for slow thermal plants driving a one-sided
  *          actuator (a fan can cool but never heat).
  *
  *          This module has NO dependency on the STM32 HAL, on CMSIS, or on
  *          any global state. dt is passed in explicitly rather than read from
  *          a tick counter. That makes it compilable and testable on a host PC
  *          against a simulated plant, which is the only practical way to tune
  *          a loop whose time constants are measured in minutes.
  *
  *          Sign convention:
  *              error = measurement - setpoint
  *              error > 0  =>  too hot  =>  larger positive output
  *
  *          All arithmetic is single precision. The Cortex-M0+ has no FPU, so
  *          float operations are emulated (~50-150 cycles each); at a 2 Hz
  *          sample rate a full update costs well under 100 us, which is
  *          irrelevant. Using double, however, would pull in a second and much
  *          larger soft-float library -- so every literal here carries an 'f'.
  ******************************************************************************
  */

#ifndef APP_PID_H
#define APP_PID_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Tuning parameters. Held by value inside the context so a controller
 *        is fully self-contained and can be copied or instantiated more than
 *        once without aliasing.
 */
typedef struct
{
    float kp;             /**< Proportional gain, output-units per error-unit.  */
    float ki;             /**< Integral gain, output-units per error-unit-sec.  */
    float kd;             /**< Derivative gain, output-units*sec per error-unit.*/

    float out_min;        /**< Lower output clamp.                             */
    float out_max;        /**< Upper output clamp.                             */

    /** Derivative filter coefficient N. The derivative of the measurement is
     *  low-pass filtered with time constant (kd/kp)/N. Typical 3..10. Values
     *  <= 0 disable filtering (not recommended with a noisy sensor). */
    float deriv_filter_n;

    /** Symmetric deadband around the setpoint, in error units. Errors inside
     *  the band are treated as zero, which stops the loop hunting on sensor
     *  quantisation noise. 0 disables. */
    float deadband;
} pid_params_t;

/**
 * @brief Controller state. Treat the fields as read-only from application code;
 *        they are exposed for logging and on-target debugging.
 */
typedef struct
{
    pid_params_t p;

    float integrator;      /**< Accumulated integral term, in output units.    */
    float prev_meas;       /**< Previous measurement, for derivative-on-meas.  */
    float deriv_filtered;  /**< Low-pass filtered d(measurement)/dt.           */

    float error;           /**< Last error after deadband, for telemetry.      */
    float term_p;          /**< Last proportional contribution.                */
    float term_i;          /**< Last integral contribution.                    */
    float term_d;          /**< Last derivative contribution.                  */
    float output;          /**< Last clamped output.                           */

    bool  first_update;    /**< True until the first update seeds prev_meas.   */
    bool  saturated;       /**< True if the last output hit a clamp.           */
} pid_ctx_t;

/**
 * @brief Initialise a controller and clear its state.
 * @param ctx     Controller context.
 * @param params  Tuning parameters, copied into the context. Must not be NULL.
 */
void PID_Init(pid_ctx_t *ctx, const pid_params_t *params);

/**
 * @brief Clear integrator and derivative history without changing gains.
 *
 * Call this whenever the loop has been disabled and is being re-enabled, or
 * after a fault stop. Leaving a stale integrator across a disabled interval is
 * a classic source of a fan slamming to full speed on re-enable.
 */
void PID_Reset(pid_ctx_t *ctx);

/**
 * @brief Reset, then preload the integrator so the next output starts at
 *        @p output_now. Gives bumpless transfer back to automatic control.
 * @param ctx         Controller context.
 * @param output_now  Current actuator output, in output units.
 */
void PID_Preload(pid_ctx_t *ctx, float output_now);

/**
 * @brief Run one control iteration.
 *
 * @param ctx          Controller context.
 * @param setpoint     Desired value (degC).
 * @param measurement  Measured value (degC).
 * @param dt_s         Elapsed time since the previous call, in seconds.
 *                     Must be > 0; a non-positive dt returns the previous
 *                     output unchanged rather than dividing by zero.
 * @return Clamped controller output, in [out_min, out_max].
 *
 * Implementation notes:
 *  - Derivative acts on the measurement, not the error, so a setpoint change
 *    produces no derivative kick. Nudging the joystick will not spike the fan.
 *  - Anti-windup is conditional integration plus a clamp on the integrator
 *    itself: the integral only accumulates when doing so would not push the
 *    output deeper into a limit it is already against, and is confined to
 *    [out_min, out_max] regardless. Integration resumes the moment the error
 *    reverses, so the loop leaves saturation without a slow unwind.
 *    Back-calculation is deliberately avoided -- see the commentary in
 *    app_pid.c for why it misbehaves on a high-kp one-sided plant.
 */
float PID_Update(pid_ctx_t *ctx, float setpoint, float measurement, float dt_s);

/**
 * @brief Update gains at run time (for on-target tuning).
 *
 * The integrator is rescaled so the output does not jump when ki changes.
 */
void PID_SetGains(pid_ctx_t *ctx, float kp, float ki, float kd);

/**
 * @brief Update the output clamps at run time. The integrator is re-clamped
 *        to the new range.
 */
void PID_SetOutputLimits(pid_ctx_t *ctx, float out_min, float out_max);

#ifdef __cplusplus
}
#endif

#endif /* APP_PID_H */