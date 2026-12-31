/**
 * @file    encoder.c
 * @brief   Rotary encoder driver implementation. See encoder.h for the API.
 */
#include "encoder.h"

#include <math.h>
#include <stddef.h>

Encoder_Status_t Encoder_Init(Encoder_t* enc, TIM_HandleTypeDef* htim) {
    if (enc == NULL) {
        return ENCODER_ERR_NULL;
    }

    /* Start from a clean, "not ready" state so a failed init is obvious. */
    enc->htim              = NULL;
    enc->last_count        = 0U;
    enc->position_counts   = 0;
    enc->last_delta_counts = 0;
    enc->angle_deg         = 0.0f;
    enc->omega_deg_s       = 0.0f;
    enc->initialized       = false;

    if ((htim == NULL) || (htim->Instance == NULL)) {
        return ENCODER_ERR_NULL;
    }

    QEI_Init(htim);

    enc->htim        = htim;
    enc->last_count  = QEI_GetCount(htim);  /* this reading becomes 0 deg */
    enc->initialized = true;
    return ENCODER_OK;
}

Encoder_Status_t Encoder_Update(Encoder_t* enc, float dt_s) {
    if (enc == NULL) {
        return ENCODER_ERR_NULL;
    }
    if (!enc->initialized) {
        return ENCODER_ERR_NOT_INIT;
    }
    if (!isfinite(dt_s) || (dt_s <= 0.0f)) {
        return ENCODER_ERR_BAD_DT;
    }

    uint16_t count_now = QEI_GetCount(enc->htim);

    /*
     * Wraparound trick: subtract as unsigned 16-bit (always well defined,
     * wraps modulo 65536), then read the result as signed 16-bit.
     *   e.g. last = 65535, now = 2      -> 0x0003 ->  +3 counts (forward)
     *        last = 1,     now = 65534  -> 0xFFFD ->  -3 counts (backward)
     * Valid while the real move between calls is under 32767 counts.
     */
    uint16_t diff_u16    = (uint16_t)(count_now - enc->last_count);
    int32_t  delta_counts = (int32_t)(int16_t)diff_u16;

    enc->last_count         = count_now;
    enc->last_delta_counts  = delta_counts;
    enc->position_counts   += delta_counts;
    enc->angle_deg          = (float)enc->position_counts * ENCODER_DEG_PER_COUNT;
    enc->omega_deg_s        = ((float)delta_counts * ENCODER_DEG_PER_COUNT) / dt_s;

    return ENCODER_OK;
}

float Encoder_GetAngleDeg(const Encoder_t* enc) {
    if ((enc == NULL) || !enc->initialized) {
        return 0.0f;
    }
    return enc->angle_deg;
}

float Encoder_GetVelocityDegS(const Encoder_t* enc) {
    if ((enc == NULL) || !enc->initialized) {
        return 0.0f;
    }
    return enc->omega_deg_s;
}

int32_t Encoder_GetPositionCounts(const Encoder_t* enc) {
    if ((enc == NULL) || !enc->initialized) {
        return 0;
    }
    return enc->position_counts;
}
