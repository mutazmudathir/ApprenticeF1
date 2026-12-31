#ifndef ENCODER_H
#define ENCODER_H

/**
 * @file encoder.h
 * @brief Quadrature encoder driver: continuous angle and angular velocity.
 *
 * The timer counter is 16-bit and wraps between 0 and 65535. The driver adds up
 * the signed change between readings, so the angle is continuous in both
 * directions.
 *
 * Overflow assumptions:
 * - The shaft moves fewer than 32768 ticks (8 revolutions) between two calls to
 *   Encoder_Update(). A larger move is read as a move the other way.
 * - The total stays within int32_t, about +/-524000 revolutions from zero.
 *
 * Not thread-safe: each Encoder_t must be used by one task only.
 */

#include "qei.h"

#include <stdbool.h>
#include <stdint.h>

/** Counts per revolution after 4x quadrature decoding. */
#define ENCODER_TICKS_PER_REV  4096.0f

/** Encoder state. Read angle_deg and omega_deg_s, do not write any field. */
typedef struct {
    TIM_HandleTypeDef* htim;        /**< Timer in encoder mode */
    uint16_t           last_count;  /**< Counter value at the last update */
    int32_t            total_ticks; /**< Signed ticks since init */
    float              angle_deg;   /**< Continuous angle since init [deg] */
    float              omega_deg_s; /**< Unfiltered angular velocity [deg/s] */
} Encoder_t;

/**
 * @brief Starts the timer and sets the current position as 0 deg.
 * @param enc  Encoder state to initialise.
 * @param htim Timer handle. It must stay valid while the encoder is used.
 * @return true on success, false if enc or htim is NULL.
 */
bool Encoder_Init(Encoder_t* enc, TIM_HandleTypeDef* htim);

/**
 * @brief Reads the counter and updates angle_deg and omega_deg_s.
 * @pre Encoder_Init() returned true.
 * @param enc  Encoder state.
 * @param dt_s Time since the previous update [s]. Must be finite and > 0.
 * @return true if updated. false if enc is invalid or dt_s is NaN, infinite,
 *         zero or negative. The state is then unchanged, so no movement is lost:
 *         the next valid call includes it.
 */
bool Encoder_Update(Encoder_t* enc, float dt_s);

#endif /* ENCODER_H */
