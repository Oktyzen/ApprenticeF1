/**
 * @file    ema.c
 * @brief   Exponential Moving Average filter implementation. See ema.h.
 */
#include "ema.h"

#include <math.h>
#include <stddef.h>

/* true if alpha is a usable smoothing factor: finite and in (0, 1]. */
static bool alpha_is_valid(float alpha) {
    return isfinite(alpha) && (alpha > 0.0f) && (alpha <= 1.0f);
}

Ema_Status_t Ema_Init(Ema_t* ema, float alpha) {
    if (ema == NULL) {
        return EMA_ERR_NULL;
    }

    ema->value  = 0.0f;
    ema->seeded = false;

    if (!alpha_is_valid(alpha)) {
        ema->alpha = 0.0f;
        ema->valid = false;
        return EMA_ERR_BAD_ALPHA;
    }

    ema->alpha = alpha;
    ema->valid = true;
    return EMA_OK;
}

Ema_Status_t Ema_SetAlpha(Ema_t* ema, float alpha) {
    if (ema == NULL) {
        return EMA_ERR_NULL;
    }
    if (!alpha_is_valid(alpha)) {
        return EMA_ERR_BAD_ALPHA;
    }
    ema->alpha = alpha;
    ema->valid = true;
    return EMA_OK;
}

float Ema_Update(Ema_t* ema, float sample) {
    if ((ema == NULL) || !ema->valid) {
        return 0.0f;
    }
    if (!isfinite(sample)) {
        return ema->value;              /* ignore bad sample, keep output */
    }

    if (!ema->seeded) {
        ema->value  = sample;           /* first sample: no start-up lag */
        ema->seeded = true;
    } else {
        ema->value += ema->alpha * (sample - ema->value);
    }
    return ema->value;
}

float Ema_Get(const Ema_t* ema) {
    if ((ema == NULL) || !ema->valid) {
        return 0.0f;
    }
    return ema->value;
}

void Ema_Reset(Ema_t* ema) {
    if (ema == NULL) {
        return;
    }
    ema->value  = 0.0f;
    ema->seeded = false;
}
