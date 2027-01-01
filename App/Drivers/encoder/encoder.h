/**
 * @file    encoder.h
 * @brief   Rotary encoder driver (quadrature / QEI timer) for the 1-DOF arm.
 *
 * The driver turns the raw 16-bit hardware counter into:
 *   - a continuous ("unwrapped") shaft angle in degrees, and
 *   - an angular velocity in degrees per second.
 *
 * Dependencies: only the BSP QEI header (qei.h) and a timer handle.
 * The driver never reads the system tick: the caller measures the time
 * between updates and passes it in as @p dt_s.
 *
 * Units used everywhere in this module:
 *   - counts : raw encoder ticks (4x quadrature), ENCODER_COUNTS_PER_REV per turn
 *   - deg    : degrees of shaft angle
 *   - deg_s  : degrees per second
 *   - s      : seconds
 *
 * Overflow assumptions:
 *   - The hardware counter is 16 bits and wraps 65535 <-> 0. The driver
 *     handles this in both directions, as long as the shaft moves less than
 *     32767 counts (= 8 revolutions) between two calls to Encoder_Update().
 *     At 100 Hz that would be 288 000 deg/s, far beyond this arm.
 *   - The unwrapped position is a signed 32-bit count, so it stays valid
 *     for +/- 524 287 revolutions from start-up.
 */
#ifndef ENCODER_H
#define ENCODER_H

#include "qei.h"

#include <stdbool.h>
#include <stdint.h>

/** Encoder resolution after 4x quadrature decoding [counts per revolution]. */
#define ENCODER_COUNTS_PER_REV  4096

/** Degrees represented by one count [deg/count] (360 / 4096 = 0.087890625). */
#define ENCODER_DEG_PER_COUNT   (360.0f / (float)ENCODER_COUNTS_PER_REV)

/** Return codes of the encoder API. */
typedef enum {
    ENCODER_OK          = 0,   /**< Call succeeded. */
    ENCODER_ERR_NULL    = -1,  /**< A required pointer was NULL. */
    ENCODER_ERR_NOT_INIT = -2, /**< Encoder_Init() was not called (or failed). */
    ENCODER_ERR_BAD_DT  = -3   /**< dt_s was zero, negative, NaN or infinite. */
} Encoder_Status_t;

/**
 * @brief Encoder instance. Treat the fields as private: use the getters.
 */
typedef struct {
    TIM_HandleTypeDef* htim;          /**< Timer running in encoder mode (e.g. TIM3). */
    uint16_t           last_count;    /**< Raw counter value read at the previous update [counts]. */
    int32_t            position_counts; /**< Unwrapped position since init [counts]. */
    int32_t            last_delta_counts; /**< Change in position during the last update [counts]. */
    float              angle_deg;     /**< Unwrapped shaft angle since init [deg]. */
    float              omega_deg_s;   /**< Angular velocity from the last update [deg/s]. */
    bool               initialized;   /**< true once Encoder_Init() succeeded. */
} Encoder_t;

/**
 * @brief  Initialise the encoder and zero its angle.
 *
 * Calls QEI_Init() on the timer, then takes the current counter value as
 * the 0 deg reference.
 *
 * @param  enc   Encoder instance to set up. Must not be NULL.
 * @param  htim  Timer handle configured for encoder mode. Must not be NULL
 *               and must have a valid Instance.
 * @return ENCODER_OK, or ENCODER_ERR_NULL if a pointer is NULL (enc is left
 *         marked as not initialised when it is non-NULL).
 */
Encoder_Status_t Encoder_Init(Encoder_t* enc, TIM_HandleTypeDef* htim);

/**
 * @brief  Read the counter and update angle and velocity.
 *
 * Call this periodically (e.g. every 10 ms). The 16-bit wraparound is
 * handled by taking the counter difference as a signed 16-bit value.
 *
 * @param  enc   Initialised encoder instance.
 * @param  dt_s  Time since the previous call [s]. Must be finite and > 0.
 * @return ENCODER_OK on success.
 *         ENCODER_ERR_NULL / ENCODER_ERR_NOT_INIT / ENCODER_ERR_BAD_DT on
 *         invalid input. On any error the encoder state is left unchanged,
 *         so the next valid call still counts all the movement.
 */
Encoder_Status_t Encoder_Update(Encoder_t* enc, float dt_s);

/**
 * @brief  Get the unwrapped shaft angle.
 * @param  enc  Encoder instance.
 * @return Angle since init [deg]; 0.0f if enc is NULL or not initialised.
 */
float Encoder_GetAngleDeg(const Encoder_t* enc);

/**
 * @brief  Get the angular velocity computed by the last Encoder_Update().
 * @param  enc  Encoder instance.
 * @return Velocity [deg/s]; 0.0f if enc is NULL or not initialised.
 */
float Encoder_GetVelocityDegS(const Encoder_t* enc);

/**
 * @brief  Get the unwrapped position in raw counts.
 * @param  enc  Encoder instance.
 * @return Position since init [counts]; 0 if enc is NULL or not initialised.
 */
int32_t Encoder_GetPositionCounts(const Encoder_t* enc);

#endif /* ENCODER_H */
