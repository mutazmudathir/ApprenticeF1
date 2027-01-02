#include "pid.h"

#include <math.h>
#include <stddef.h>

static float clampf(float value, float min, float max) {
    if (value < min) return min;
    if (value > max) return max;
    return value;
}

bool PID_ConfigIsValid(const PID_Config_t* cfg) {
    if (!cfg) return false;
    if (!isfinite(cfg->kp) || !isfinite(cfg->ki) || !isfinite(cfg->kd)) return false;
    if (!isfinite(cfg->out_min) || !isfinite(cfg->out_max)) return false;
    return cfg->kp >= 0.0f && cfg->ki >= 0.0f && cfg->kd >= 0.0f && cfg->out_min < cfg->out_max;
}

void PID_Reset(PID_State_t* state) {
    if (!state) return;
    state->p      = 0.0f;
    state->i      = 0.0f;
    state->d      = 0.0f;
    state->output = 0.0f;
}

bool PID_Update(const PID_Config_t* cfg, PID_State_t* state, float setpoint,
                float measured, float measured_rate, float dt_s) {
    if (!state || !PID_ConfigIsValid(cfg)) return false;
    if (!isfinite(setpoint) || !isfinite(measured) || !isfinite(measured_rate)) return false;
    if (!isfinite(dt_s) || dt_s <= 0.0f) return false;

    float error = setpoint - measured;

        float p      = cfg->kp * error;
    float d      = -cfg->kd * measured_rate;
    float i_next = state->i + cfg->ki * error * dt_s;

    /* Anti-windup: keep the old i if it would only push further past a limit */
    float raw       = p + i_next + d;
    bool  push_high = raw > cfg->out_max && error > 0.0f;
    bool  push_low  = raw < cfg->out_min && error < 0.0f;
    if (push_high || push_low) {
        i_next = state->i;
    }

    state->p      = p;
    state->i      = clampf(i_next, cfg->out_min, cfg->out_max);
    state->d      = d;
    state->output = clampf(p + state->i + d, cfg->out_min, cfg->out_max);
    return true;
}