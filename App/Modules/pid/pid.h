/**
 * @file    pid.h
 * @brief   Discrete PID controller (pure C: no HAL, FreeRTOS, QEI or EMA headers).
 *
 * Tunable configuration (PID_Config_t) is kept separate from runtime state
 * (PID_State_t): you can change gains live without touching the state, and
 * reset the state without losing the gains.
 *
 * Units and sign convention (as used for the arm):
 *   - setpoint, measurement : degrees [deg]
 *   - dt_s                  : seconds [s]
 *   - output (effort)       : normalised motor effort, clamped to [out_min, out_max]
 *                             (default [-1, +1]; the motor maps +-1 to +-6 Nm)
 *   - error = setpoint - measurement. A POSITIVE output drives the measurement UP.
 *   - kp : effort per deg of error             [1/deg]
 *   - ki : effort per (deg * s) of error       [1/(deg*s)]
 *   - kd : effort per (deg/s) of measured rate [s/deg]
 *
 * Control law, once per Update call:
 *   P = kp * error
 *   I = I + ki * error * dt            (stored directly in effort units)
 *   D = -kd * d(measurement)/dt        (on MEASUREMENT, low-pass filtered)
 *   output = clamp(P + I + D, out_min, out_max)
 *
 * No derivative kick: D uses the rate of change of the measurement, not of
 * the error, so a step in the setpoint does not create a spike in D.
 *
 * Anti-windup (conditional integration + clamping):
 *   - If the output is saturated AND the new error would push it further into
 *     saturation, the integral is NOT increased on that step.
 *   - The integral term itself is always kept inside [out_min, out_max].
 *   So when the arm is held back or the motor is maxed out, I does not keep
 *   growing, and there is no large "slingshot" overshoot on release.
 *
 * Storing I in effort units means a live change of ki does not make the
 * output jump: only future accumulation uses the new ki.
 *
 * Invalid input handling:
 *   - dt_s <= 0, or dt_s / setpoint / measurement not finite: the call is
 *     ignored, state is unchanged, and the previous output is returned.
 *   - Invalid configuration (see PID_ConfigIsValid): output 0 (motor off),
 *     state unchanged.
 *   - NULL pointers: return 0.
 */
#ifndef PID_H
#define PID_H

#include <stdbool.h>

/** Tunable settings. Fill with PID_ConfigDefault() then change what you need. */
typedef struct {
    float kp;             /**< Proportional gain [1/deg], >= 0. */
    float ki;             /**< Integral gain [1/(deg*s)], >= 0. */
    float kd;             /**< Derivative gain [s/deg], >= 0. */
    float out_min;        /**< Lowest allowed output [effort], < out_max. */
    float out_max;        /**< Highest allowed output [effort], > out_min. */
    float d_alpha;        /**< Low-pass on measured rate, 0 < d_alpha <= 1 (1 = no filtering). */
} PID_Config_t;

/** Runtime memory. Reset with PID_Reset(). Fields are read-only for callers. */
typedef struct {
    float integral;       /**< Accumulated I term [effort]. */
    float prev_meas;      /**< Measurement at the previous valid update [deg]. */
    float rate_filt;      /**< Filtered measurement rate [deg/s]. */
    bool  has_prev;       /**< false until the first valid update (no D on first call). */
    float p_term;         /**< Last P contribution [effort] (for telemetry). */
    float i_term;         /**< Last I contribution [effort] (for telemetry). */
    float d_term;         /**< Last D contribution [effort] (for telemetry). */
    float output;         /**< Last clamped output [effort]. */
} PID_State_t;

/**
 * @brief  Default config: all gains 0, output range [-1, +1], no D filtering.
 * @return A valid configuration.
 */
PID_Config_t PID_ConfigDefault(void);

/**
 * @brief  Check a configuration.
 * @param  cfg  Configuration to check (NULL is invalid).
 * @return true if all values are finite, gains >= 0, out_min < out_max and
 *         0 < d_alpha <= 1.
 */
bool PID_ConfigIsValid(const PID_Config_t* cfg);

/**
 * @brief  Clear the runtime state (integral, derivative history, last terms).
 * @param  st  State to clear. Does nothing if NULL.
 */
void PID_Reset(PID_State_t* st);

/**
 * @brief  Run one controller step.
 * @param  cfg          Valid configuration.
 * @param  st           Runtime state (PID_Reset it before first use).
 * @param  setpoint     Desired value [deg].
 * @param  measurement  Measured value [deg].
 * @param  dt_s         Time since the previous call [s], finite and > 0.
 * @return Clamped output [effort]. See the file comment for invalid input.
 */
float PID_Update(const PID_Config_t* cfg, PID_State_t* st,
                 float setpoint, float measurement, float dt_s);

#endif /* PID_H */
