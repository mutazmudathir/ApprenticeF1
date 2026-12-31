#include "encoder.h"

#include <math.h>
#include <stddef.h>

#define DEG_PER_TICK  (360.0f / ENCODER_TICKS_PER_REV)

bool Encoder_Init(Encoder_t* enc, TIM_HandleTypeDef* htim) {
    if (!enc || !htim) return false;

    QEI_Init(htim);
    enc->htim        = htim;
    enc->last_count  = QEI_GetCount(htim);
    enc->total_ticks = 0;
    enc->angle_deg   = 0.0f;
    enc->omega_deg_s = 0.0f;
    return true;
}

bool Encoder_Update(Encoder_t* enc, float dt_s) {
    if (!enc || !enc->htim) return false;
    if (!isfinite(dt_s) || dt_s <= 0.0f) return false;

    /* 16-bit subtraction wraps like the counter, the signed cast gives direction */
    uint16_t now_count   = QEI_GetCount(enc->htim);
    int16_t  delta_ticks = (int16_t)(uint16_t)(now_count - enc->last_count);

    enc->last_count   = now_count;
    enc->total_ticks += delta_ticks;
    enc->angle_deg    = (float)enc->total_ticks * DEG_PER_TICK;
    enc->omega_deg_s  = ((float)delta_ticks * DEG_PER_TICK) / dt_s;
    return true;
}
