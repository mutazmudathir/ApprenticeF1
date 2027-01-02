#ifndef PID_H
#define PID_H

/**
 * @file pid.h
 * @brief Discrete PID controller in pure C, with no hardware or RTOS dependencies.
 *
 *     error  = setpoint - measured
 *     p      = kp * error
 *     i      = i + ki * error * dt_s
 *     d      = -kd * measured_rate
 *     output = clamp(p + i + d, out_min, out_max)
 *
 * Units: setpoint and measured share one unit, for example deg. The output has
 * its own unit, for example normalized motor effort. Then:
 *   kp [out/deg], ki [out/(deg*s)], kd [out/(deg/s)], measured_rate [deg/s].
 *
 * Sign convention: gains are >= 0. A positive error gives a positive output, so
 * a positive output must move the measurement up.
 *
 * No derivative kick: d uses the measured rate and not the error, so a setpoint
 * step does not change d. The caller should filter a noisy rate first.
 *
 * Anti-windup: i stops growing while the output is saturated and the error would
 * push it further past the limit. It can still shrink. i is also clamped to
 * [out_min, out_max]. It is stored in output units, so changing ki while running
 * does not make the output jump.
 *
 * Not thread-safe: one task must own both the config and the state.
 */

#include <stdbool.h>

/** Tunable settings. Can be changed while running. */
typedef struct {
    float kp;      /**< Proportional gain, >= 0 */
    float ki;      /**< Integral gain, >= 0 */
    float kd;      /**< Derivative gain, >= 0 */
    float out_min; /**< Lowest output */
    float out_max; /**< Highest output, must be > out_min */
} PID_Config_t;

/** Runtime state. Read only, all fields are in output units. */
typedef struct {
    float p;      /**< Last proportional term */
    float i;      /**< Integral term, kept between updates */
    float d;      /**< Last derivative term */
    float output; /**< Last output, after saturation */
} PID_State_t;

/**
 * @brief Checks that all values are finite, gains are >= 0 and out_min < out_max.
 * @return true if cfg can be used. false if not, or if cfg is NULL.
 */
bool PID_ConfigIsValid(const PID_Config_t* cfg);

/**
 * @brief Sets every term and the output to 0. Call it before the first update
 *        and after the motor was disabled.
 * @param state Controller state. NULL is ignored.
 */
void PID_Reset(PID_State_t* state);

/**
 * @brief Runs one control step. The result is in state->output.
 * @pre PID_Reset() was called once on state.
 * @param cfg           Settings.
 * @param state         Controller state.
 * @param setpoint      Wanted value.
 * @param measured      Measured value [same unit as setpoint].
 * @param measured_rate Rate of change of measured [unit/s].
 * @param dt_s          Time since the previous step [s]. Must be finite and > 0.
 * @return true if updated. false if a pointer is NULL, cfg is invalid, dt_s is
 *         not > 0, or any input is NaN or infinite. The state is then unchanged.
 */
bool PID_Update(const PID_Config_t* cfg, PID_State_t* state, float setpoint,
                float measured, float measured_rate, float dt_s);

#endif /* PID_H */
