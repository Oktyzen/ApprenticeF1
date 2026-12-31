/**
 * @file    ema.h
 * @brief   Exponential Moving Average (EMA) low-pass filter.
 *
 * Pure C: no HAL, RTOS, QEI or encoder dependencies, so it can filter any
 * signal (here: encoder velocity in deg/s) and be unit-tested on a PC.
 *
 * Formula, applied once per new sample x:
 *
 *     y_new = y_old + alpha * (x - y_old)
 *
 *   - alpha close to 1.0 : follows the input quickly, little smoothing.
 *   - alpha close to 0.0 : very smooth, but reacts slowly (more lag).
 *
 * Units: the output has the same unit as the input (deg/s in, deg/s out).
 * alpha is unitless. Because the filter has no dt argument, its time
 * constant depends on how often you call Ema_Update(): call it at a fixed
 * rate (e.g. 100 Hz) for consistent behaviour.
 *
 * Invalid-input handling:
 *   - alpha outside (0, 1] or not finite -> rejected, filter unchanged.
 *   - NaN / infinite sample             -> ignored, output unchanged.
 *   - NULL filter pointer               -> functions do nothing / return 0.
 */
#ifndef EMA_H
#define EMA_H

#include <stdbool.h>

/** Return codes of the EMA API. */
typedef enum {
    EMA_OK            = 0,   /**< Call succeeded. */
    EMA_ERR_NULL      = -1,  /**< Filter pointer was NULL. */
    EMA_ERR_BAD_ALPHA = -2   /**< alpha not finite or outside (0, 1]. */
} Ema_Status_t;

/**
 * @brief EMA filter instance. Treat the fields as private: use the functions.
 */
typedef struct {
    float alpha;   /**< Smoothing factor, 0 < alpha <= 1 [unitless]. */
    float value;   /**< Current filtered output [same unit as input]. */
    bool  seeded;  /**< false until the first valid sample is received. */
    bool  valid;   /**< true once Ema_Init() succeeded with a good alpha. */
} Ema_t;

/**
 * @brief  Set up a filter. Its output starts at 0 and the first valid
 *         sample is copied straight to the output (no start-up lag).
 * @param  ema    Filter to set up. Must not be NULL.
 * @param  alpha  Smoothing factor. Precondition: finite and 0 < alpha <= 1.
 * @return EMA_OK, EMA_ERR_NULL, or EMA_ERR_BAD_ALPHA (the filter is then
 *         marked not valid and Ema_Update() only returns 0).
 */
Ema_Status_t Ema_Init(Ema_t* ema, float alpha);

/**
 * @brief  Change alpha while running (e.g. while tuning). Output is kept.
 * @param  ema    Filter. Must not be NULL.
 * @param  alpha  New smoothing factor, finite and 0 < alpha <= 1.
 * @return EMA_OK, EMA_ERR_NULL, or EMA_ERR_BAD_ALPHA (old alpha is kept).
 */
Ema_Status_t Ema_SetAlpha(Ema_t* ema, float alpha);

/**
 * @brief  Feed one new sample and get the filtered value.
 * @param  ema     Initialised filter.
 * @param  sample  New input value [any unit]. NaN/inf samples are ignored.
 * @return The filtered output after this sample. Returns the previous output
 *         if the sample was NaN/inf, and 0.0f if ema is NULL or not valid.
 */
float Ema_Update(Ema_t* ema, float sample);

/**
 * @brief  Get the current filtered output without adding a sample.
 * @param  ema  Filter.
 * @return Current output, or 0.0f if ema is NULL or not valid.
 */
float Ema_Get(const Ema_t* ema);

/**
 * @brief  Clear the history: output goes back to 0 and the next valid
 *         sample re-seeds the filter. alpha is kept.
 * @param  ema  Filter. Does nothing if NULL.
 */
void Ema_Reset(Ema_t* ema);

#endif /* EMA_H */
