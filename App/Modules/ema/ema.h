#ifndef EMA_H
#define EMA_H

/**
 * @file ema.h
 * @brief Exponential moving average (first-order low-pass filter).
 *
 *     value = value + alpha * (sample - value)
 *
 * Pure C with no hardware or RTOS dependencies. The output has the same unit as
 * the samples. For a sample period T, the time constant is about T / alpha when
 * alpha is small, so the same alpha smooths differently at another update rate.
 *
 * Overflow assumption: samples stay below FLT_MAX / 2 in magnitude, so
 * (sample - value) cannot overflow.
 *
 * Not thread-safe: each Ema_t must be used by one task only.
 */

#include <stdbool.h>

/** Filter state. Read value, do not write any field. */
typedef struct {
    float alpha;  /**< Smoothing factor in (0, 1], no unit. Smaller is smoother */
    float value;  /**< Filtered output [same unit as the samples] */
    bool  primed; /**< true once the first valid sample was taken */
} Ema_t;

/**
 * @brief Sets the smoothing factor and clears the filter.
 * @param ema   Filter state to initialise.
 * @param alpha Smoothing factor, 0 < alpha <= 1. A value of 1 means no filtering.
 * @return true on success. false if ema is NULL, or alpha is NaN or out of
 *         range, in which case the state is unchanged.
 */
bool Ema_Init(Ema_t* ema, float alpha);

/**
 * @brief Clears the output to 0 and keeps alpha.
 *        The next valid sample becomes the new starting value.
 * @param ema Filter state. NULL is ignored.
 */
void Ema_Reset(Ema_t* ema);

/**
 * @brief Adds one sample. The first sample after init or reset sets the output
 *        directly, so the filter does not have to climb from 0.
 * @pre Ema_Init() returned true.
 * @param ema    Filter state.
 * @param sample New sample.
 * @return true if used. false if ema is NULL or sample is NaN or infinite, in
 *         which case the output keeps its last value.
 */
bool Ema_Update(Ema_t* ema, float sample);

#endif /* EMA_H */
