/**
  ******************************************************************************
  * @file    app_pid.c
  * @brief   Discrete-time PID controller. See app_pid.h for the contract.
  ******************************************************************************
  */

#include "app_pid.h"

#include <math.h>
#include <stddef.h>

/* -------------------------------------------------------------------------- */
/* Local helpers                                                              */
/* -------------------------------------------------------------------------- */

static inline float pid_clampf(float value, float lo, float hi)
{
    if (value < lo) { return lo; }
    if (value > hi) { return hi; }
    return value;
}

/**
 * @brief Apply a symmetric deadband, preserving continuity.
 *
 * Errors inside the band become exactly zero; errors outside are shifted
 * toward zero by the band width. Without the shift the output would jump by
 * kp*deadband the instant the error left the band.
 */
static inline float pid_apply_deadband(float error, float band)
{
    if (band <= 0.0f)  { return error; }
    if (error >  band) { return error - band; }
    if (error < -band) { return error + band; }
    return 0.0f;
}

/* -------------------------------------------------------------------------- */
/* Public API                                                                 */
/* -------------------------------------------------------------------------- */

void PID_Init(pid_ctx_t *ctx, const pid_params_t *params)
{
    if ((ctx == NULL) || (params == NULL)) { return; }

    ctx->p = *params;

    /* Guard against a reversed or degenerate clamp range supplied by the
     * caller: a controller with out_min > out_max would clamp everything to a
     * single arbitrary value and silently do nothing. */
    if (ctx->p.out_max < ctx->p.out_min)
    {
        const float tmp  = ctx->p.out_min;
        ctx->p.out_min   = ctx->p.out_max;
        ctx->p.out_max   = tmp;
    }

    PID_Reset(ctx);
}

void PID_Reset(pid_ctx_t *ctx)
{
    if (ctx == NULL) { return; }

    ctx->integrator     = 0.0f;
    ctx->prev_meas      = 0.0f;
    ctx->deriv_filtered = 0.0f;

    ctx->error   = 0.0f;
    ctx->term_p  = 0.0f;
    ctx->term_i  = 0.0f;
    ctx->term_d  = 0.0f;
    ctx->output  = pid_clampf(0.0f, ctx->p.out_min, ctx->p.out_max);

    ctx->first_update = true;
    ctx->saturated    = false;
}

void PID_Preload(pid_ctx_t *ctx, float output_now)
{
    if (ctx == NULL) { return; }

    PID_Reset(ctx);

    /* On the first update after a preload the P and D terms are zero (D is
     * skipped while seeding prev_meas), so seeding the integrator with the
     * current actuator output makes that first output match it exactly. */
    ctx->integrator = pid_clampf(output_now, ctx->p.out_min, ctx->p.out_max);
    ctx->output     = ctx->integrator;
}

void PID_SetGains(pid_ctx_t *ctx, float kp, float ki, float kd)
{
    if (ctx == NULL) { return; }

    /* The integrator is stored pre-multiplied by ki (it carries output units,
     * not error-seconds). Changing ki would therefore step the output unless
     * the stored value is rescaled to represent the same accumulated error. */
    if ((ki > 0.0f) && (ctx->p.ki > 0.0f))
    {
        ctx->integrator *= (ki / ctx->p.ki);
        ctx->integrator  = pid_clampf(ctx->integrator, ctx->p.out_min, ctx->p.out_max);
    }
    else if (ki <= 0.0f)
    {
        ctx->integrator = 0.0f;
    }

    ctx->p.kp = kp;
    ctx->p.ki = ki;
    ctx->p.kd = kd;
}

void PID_SetOutputLimits(pid_ctx_t *ctx, float out_min, float out_max)
{
    if (ctx == NULL) { return; }
    if (out_max < out_min) { return; }

    ctx->p.out_min  = out_min;
    ctx->p.out_max  = out_max;
    ctx->integrator = pid_clampf(ctx->integrator, out_min, out_max);
    ctx->output     = pid_clampf(ctx->output,     out_min, out_max);
}

float PID_Update(pid_ctx_t *ctx, float setpoint, float measurement, float dt_s)
{
    if (ctx == NULL)   { return 0.0f; }

    /* A non-positive or absurd dt means the caller's timebase misbehaved
     * (missed ticks, a wrapped counter, a debugger halt). Holding the previous
     * output is far safer than dividing by zero or integrating a garbage
     * interval. */
    if ((dt_s <= 0.0f) || !isfinite(dt_s)) { return ctx->output; }

    /* ---- Error, with deadband ------------------------------------------- */
    const float raw_error = measurement - setpoint;
    const float error     = pid_apply_deadband(raw_error, ctx->p.deadband);
    ctx->error            = error;

    /* ---- Proportional --------------------------------------------------- */
    const float term_p = ctx->p.kp * error;

    /* ---- Derivative on measurement, low-pass filtered -------------------- */
    float term_d = 0.0f;

    if (ctx->first_update)
    {
        /* Seed the history. Taking a derivative against an uninitialised
         * prev_meas would produce an enormous spike on the very first call. */
        ctx->prev_meas      = measurement;
        ctx->deriv_filtered = 0.0f;
        ctx->first_update   = false;
    }
    else if (ctx->p.kd != 0.0f)
    {
        const float d_meas = (measurement - ctx->prev_meas) / dt_s;

        /* Filter time constant tau = Td / N, where Td = kd / kp. */
        float tau = 0.0f;
        if ((ctx->p.deriv_filter_n > 0.0f) && (ctx->p.kp > 0.0f))
        {
            tau = (ctx->p.kd / ctx->p.kp) / ctx->p.deriv_filter_n;
        }

        /* Discrete first-order low pass. alpha -> 1 as tau -> 0, which
         * degrades gracefully to an unfiltered derivative. */
        const float alpha = dt_s / (tau + dt_s);
        ctx->deriv_filtered += alpha * (d_meas - ctx->deriv_filtered);

        /* Because error = measurement - setpoint, d(error)/dt equals
         * d(measurement)/dt for a constant setpoint, so the sign is positive:
         * a rising temperature drives the fan harder. */
        term_d = ctx->p.kd * ctx->deriv_filtered;
    }

    ctx->prev_meas = measurement;

    /* ---- Integral with anti-windup -------------------------------------- *
     *
     * Conditional integration plus a hard clamp on the integrator itself.
     *
     * Textbook back-calculation -- rewinding the integrator to satisfy
     * (term_p + I + term_d == clamp) -- is deliberately NOT used here. It
     * assumes the integrator is what drove the output into saturation. On this
     * plant that assumption fails: with kp = 15 %/degC, a 10 degC deviation
     * makes term_p alone worth 150 % of the entire output range, so the
     * proportional term saturates the actuator routinely and on its own.
     * Back-calculating against it slams the integrator onto the OPPOSITE rail
     * -- sitting well below setpoint with the fan stopped would park the
     * integrator at out_max, and the fan would jump to full speed the instant
     * the temperature returned to the setpoint. The rule below cannot do that:
     * the integrator only ever moves when doing so eases saturation, and it is
     * clamped to the output range in every case.
     */
    const float i_delta = ctx->p.ki * error * dt_s;
    float integrator    = ctx->integrator;

    /* Probe the output the new integrator would produce, then refuse the
     * update only if it would drive further into the clamp it is already
     * against. When the error reverses, integration resumes immediately, so
     * the loop leaves saturation without a long unwind. */
    const float probe = term_p + (integrator + i_delta) + term_d;

    const bool deeper_into_high = (probe > ctx->p.out_max) && (error > 0.0f);
    const bool deeper_into_low  = (probe < ctx->p.out_min) && (error < 0.0f);

    if (!deeper_into_high && !deeper_into_low)
    {
        integrator += i_delta;
    }

    integrator = pid_clampf(integrator, ctx->p.out_min, ctx->p.out_max);

    /* ---- Sum and clamp --------------------------------------------------- */
    float output   = term_p + integrator + term_d;
    ctx->saturated = false;

    if (output > ctx->p.out_max)
    {
        output         = ctx->p.out_max;
        ctx->saturated = true;
    }
    else if (output < ctx->p.out_min)
    {
        output         = ctx->p.out_min;
        ctx->saturated = true;
    }

    ctx->integrator = integrator;

    ctx->term_p = term_p;
    ctx->term_i = integrator;
    ctx->term_d = term_d;
    ctx->output = output;

    return output;
}