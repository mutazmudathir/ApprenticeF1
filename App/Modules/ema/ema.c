#include "ema.h"

#include <math.h>
#include <stddef.h>

bool Ema_Init(Ema_t* ema, float alpha) {
    /* NaN fails both comparisons, so it is rejected here too */
    if (!ema || !(alpha > 0.0f && alpha <= 1.0f)) return false;

    ema->alpha = alpha;
    Ema_Reset(ema);
    return true;
}

void Ema_Reset(Ema_t* ema) {
    if (!ema) return;
    ema->value  = 0.0f;
    ema->primed = false;
}

bool Ema_Update(Ema_t* ema, float sample) {
    if (!ema || !isfinite(sample)) return false;

    if (!ema->primed) {
        ema->value  = sample;
        ema->primed = true;
    } else {
        ema->value += ema->alpha * (sample - ema->value);
    }
    return true;
}
