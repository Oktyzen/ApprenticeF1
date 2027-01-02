/**
 * @file    pid.c
 * @brief   Discrete PID controller implementation. See pid.h.
 */
#include "pid.h"

#include <math.h>
#include <stddef.h>

static float clampf(float x, float lo, float hi) {
    if (x < lo) { return lo; }
    if (x > hi) { return hi; }
    return x;
}

PID_Config_t PID_ConfigDefault(void) {
    PID_Config_t cfg = {
        .kp = 0.0f, .ki = 0.0f, .kd = 0.0f,
        .out_min = -1.0f, .out_max = 1.0f,
        .d_alpha = 1.0f,
    };
    return cfg;
}

bool PID_ConfigIsValid(const PID_Config_t* cfg) {
    if (cfg == NULL) {
        return false;
    }
    if (!isfinite(cfg->kp) || !isfinite(cfg->ki) || !isfinite(cfg->kd) ||
        !isfinite(cfg->out_min) || !isfinite(cfg->out_max) || !isfinite(cfg->d_alpha)) {
        return false;
    }
    if ((cfg->kp < 0.0f) || (cfg->ki < 0.0f) || (cfg->kd < 0.0f)) {
        return false;
    }
    if (cfg->out_min >= cfg->out_max) {
        return false;
    }
    if ((cfg->d_alpha <= 0.0f) || (cfg->d_alpha > 1.0f)) {
        return false;
    }
    return true;
}

void PID_Reset(PID_State_t* st) {
    if (st == NULL) {
        return;
    }
    st->integral  = 0.0f;
    st->prev_meas = 0.0f;
    st->rate_filt = 0.0f;
    st->has_prev  = false;
    st->p_term    = 0.0f;
    st->i_term    = 0.0f;
    st->d_term    = 0.0f;
    st->output    = 0.0f;
}

float PID_Update(const PID_Config_t* cfg, PID_State_t* st,
                 float setpoint, float measurement, float dt_s) {
    if ((cfg == NULL) || (st == NULL)) {
        return 0.0f;
    }
    if (!PID_ConfigIsValid(cfg)) {
        return 0.0f;                       /* unsafe settings: motor off */
    }
    if (!isfinite(dt_s) || (dt_s <= 0.0f) || !isfinite(setpoint) || !isfinite(measurement)) {
        return st->output;                 /* ignore this call entirely */
    }

    float error = setpoint - measurement;

    /* P */
    float p = cfg->kp * error;

    /* D on measurement (no derivative kick), low-pass filtered against noise */
    float d = 0.0f;
    if (st->has_prev) {
        float rate = (measurement - st->prev_meas) / dt_s;            /* deg/s */
        st->rate_filt += cfg->d_alpha * (rate - st->rate_filt);
        d = -cfg->kd * st->rate_filt;
    }
    st->prev_meas = measurement;
    st->has_prev  = true;

    /* I with anti-windup: only integrate if it would not push a saturated
     * output further into saturation. */
    float i_candidate = st->integral + cfg->ki * error * dt_s;
    i_candidate       = clampf(i_candidate, cfg->out_min, cfg->out_max);
    float unsat       = p + i_candidate + d;

    bool pushing_high = (unsat > cfg->out_max) && (error > 0.0f);
    bool pushing_low  = (unsat < cfg->out_min) && (error < 0.0f);
    if (!pushing_high && !pushing_low) {
        st->integral = i_candidate;
    } else {
        /* keep the old integral, but still respect the limits */
        st->integral = clampf(st->integral, cfg->out_min, cfg->out_max);
    }

    float out = clampf(p + st->integral + d, cfg->out_min, cfg->out_max);

    st->p_term = p;
    st->i_term = st->integral;
    st->d_term = d;
    st->output = out;
    return out;
}
