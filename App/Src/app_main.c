#include "app_main.h"
#include "ema.h"
#include "encoder.h"
#include "gpio_ext.h"
#include "profiler.h"
#include "servo.h"
#include "telemetry.h"
#include "uart_tx.h"
#include "stm32f1xx_hal.h"
#include "cmsis_os2.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#define LED_ACTIVE_PORT  GPIOC
#define LED_ACTIVE_PIN   GPIO_PIN_13   // led_0 (green)
#define LED_SAFETY_PORT  GPIOA
#define LED_SAFETY_PIN   GPIO_PIN_1    // led_1 (red)

#define BTN_CYCLE_PORT   GPIOB
#define BTN_CYCLE_PIN    GPIO_PIN_0    // btn 0: cycle target
#define BTN_LIMIT_PORT   GPIOB
#define BTN_LIMIT_PIN    GPIO_PIN_1    // btn 1: limit switch

/* Timing parameters */
#define MOTION_PERIOD_MS  10U          /* 100 Hz */
#define SAFETY_PERIOD_MS  20U          /*  50 Hz */
#define BLINK_HALF_MS    250U          /*   2 Hz */
#define DEBOUNCE_MS       20U

#define ARM_MAX_RATE_DPS  60.0f
#define ARM_SAFE_ANGLE     0.0f

/* Velocity filter: at 100 Hz this is a time constant of about 0.1 s */
#define VEL_EMA_ALPHA      0.1f

/* Overspeed guard: normal moves peak near 66 deg/s, a 30 deg shove near 300 */
#define OVERSPEED_TRIP_DEG_S   100.0f
#define OVERSPEED_CLEAR_DEG_S   20.0f
#define OVERSPEED_CLEAR_MS     200U    /* must stay slow this long to clear */

/* Frozen encoder guard: commanded travel allowed without a single encoder tick */
#define STALE_TRAVEL_DEG         6.0f

static const float k_waypoints_deg[] = { 0.0f, 45.0f, 80.0f, -80.0f };

#define NUM_WAYPOINTS (sizeof(k_waypoints_deg) / sizeof(k_waypoints_deg[0]))

/* Shared hardware handles */
static TIM_HandleTypeDef  s_htim2  = { .Instance = TIM2 };
static TIM_HandleTypeDef  s_htim3  = { .Instance = TIM3 };     /* arm encoder */
static UART_HandleTypeDef s_huart1 = { .Instance = USART1 };   /* telemetry */
static Servo_t            s_arm;
static Encoder_t          s_encoder;               /* used by MotionTask only */
static osThreadId_t       s_motion_thread = NULL;  /* set once in App_Init */
static osThreadId_t       s_safety_thread = NULL;  /* set once in App_Init */

#define FLAG_SAFETY_TRIP  0x0001U              /* SafetyTask -> MotionTask */
#define FLAG_GUARD_ACTIVE 0x0001U              /* MotionTask -> SafetyTask, sent every tick while active */

typedef struct {
    bool     stable;
    bool     last_raw;
    uint32_t last_change_ms;
} Debounce_t;

static void Debounce_Init(Debounce_t* db, bool initial, uint32_t now_ms) {
    db->stable         = initial;
    db->last_raw       = initial;
    db->last_change_ms = now_ms;
}

// Returns true on rising edge (unpressed -> pressed)
static bool Debounce_Update(Debounce_t* db, bool raw, uint32_t now_ms) {
    bool prev_stable = db->stable;
    if (raw != db->last_raw) {
        db->last_raw       = raw;
        db->last_change_ms = now_ms;
    } else if ((now_ms - db->last_change_ms) >= DEBOUNCE_MS) {
        db->stable = raw;
    }
    return (!prev_stable && db->stable);
}

typedef enum {
    GUARD_OK,
    GUARD_OVERSPEED,   /* arm moved faster than any commanded move */
    GUARD_STALE,       /* arm was commanded to move but the encoder did not change */
} Guard_t;

/* True if any of the given flags was set since the last call. Never blocks. */
static bool Flag_Take(uint32_t flag) {
    uint32_t flags = osThreadFlagsWait(flag, osFlagsWaitAny, 0U);
    return ((flags & osFlagsError) == 0U) && ((flags & flag) != 0U);
}

/* Channel order must match: --fields angle,raw_vel,ema_vel */
static void Telemetry_Send(uint32_t now_ms, float angle_deg, float raw_deg_s, float ema_deg_s) {
    const float channels[] = { angle_deg, raw_deg_s, ema_deg_s };
    uint8_t     frame[TELEMETRY_FRAME_SIZE(3)];

    size_t len = Telemetry_PackFrame(frame, sizeof(frame), now_ms, channels, 3U);
    if (len > 0U) {
        UART_SendBytes(&s_huart1, frame, (uint16_t)len);
    }
}

static void MotionTask(void* arg) {
    (void)arg;

    Profiler_t prof;
    Profiler_Init(&prof, ARM_SAFE_ANGLE, ARM_MAX_RATE_DPS);

    Ema_t vel_filter;
    (void)Ema_Init(&vel_filter, VEL_EMA_ALPHA);

    Guard_t guard            = GUARD_OK;
    int32_t last_ticks       = 0;
    float   last_cmd_deg     = ARM_SAFE_ANGLE;
    float   blind_travel_deg = 0.0f;   /* commanded travel since the last encoder change */

    uint32_t   next_tick  = osKernelGetTickCount();
    uint32_t   last_tick  = next_tick;
    uint32_t   last_blink = next_tick;
    uint32_t   last_fast_ms = next_tick;   /* last tick the arm was not slow */
    uint8_t    step       = 0U;
    Debounce_t cycle_btn;

    Debounce_Init(&cycle_btn, false, next_tick);

    for (;;) {
        uint32_t now = osKernelGetTickCount();
        float    dt  = (float)(now - last_tick) / 1000.0f;
        last_tick    = now;

        if ((now - last_blink) >= BLINK_HALF_MS) {
            last_blink = now;
            GPIOExt_TogglePin(LED_ACTIVE_PORT, LED_ACTIVE_PIN);
        }

        if (Encoder_Update(&s_encoder, dt)) {
            (void)Ema_Update(&vel_filter, s_encoder.omega_deg_s);
            Telemetry_Send(now, s_encoder.angle_deg, s_encoder.omega_deg_s, vel_filter.value);
        }

        /* Counting commanded travel, not time, means a parked arm never trips */
        blind_travel_deg += fabsf(prof.current - last_cmd_deg);
        last_cmd_deg      = prof.current;
        if (s_encoder.total_ticks != last_ticks) {
            last_ticks       = s_encoder.total_ticks;
            blind_travel_deg = 0.0f;
        }

        float speed_deg_s = fabsf(vel_filter.value);
        if (speed_deg_s > OVERSPEED_CLEAR_DEG_S) {
            last_fast_ms = now;
        }
        if (blind_travel_deg > STALE_TRAVEL_DEG) {
            guard = GUARD_STALE;
        } else if (speed_deg_s > OVERSPEED_TRIP_DEG_S && guard != GUARD_STALE) {
            guard = GUARD_OVERSPEED;
        } else if (guard == GUARD_OVERSPEED && prof.current == ARM_SAFE_ANGLE &&
                   (now - last_fast_ms) >= OVERSPEED_CLEAR_MS) {
            guard = GUARD_OK;
        }

        bool raw_cycle = (GPIOExt_ReadPin(BTN_CYCLE_PORT, BTN_CYCLE_PIN) != 0U);
        bool tapped    = Debounce_Update(&cycle_btn, raw_cycle, now);
        /* A stale fault stays on until the operator taps again with the arm at 0 deg.
           If the encoder is still frozen, that move trips it again. */
        if (tapped && guard == GUARD_STALE && prof.current == ARM_SAFE_ANGLE) {
            guard            = GUARD_OK;
            blind_travel_deg = 0.0f;
        }
        if (tapped && guard == GUARD_OK) {
            step = (uint8_t)((step + 1U) % NUM_WAYPOINTS);
            Profiler_SetTarget(&prof, k_waypoints_deg[step]);
        }

        /* Safety trip: retract through the profiler so its state stays truthful */
        bool limit_trip = Flag_Take(FLAG_SAFETY_TRIP);
        if (limit_trip || guard != GUARD_OK) {
            step = 0U;
            Profiler_SetTarget(&prof, ARM_SAFE_ANGLE);
        }

        if (guard != GUARD_OK) {
            (void)osThreadFlagsSet(s_safety_thread, FLAG_GUARD_ACTIVE);   /* led_1 on */
        }

        float cmd_deg = Profiler_Update(&prof, dt);
        Servo_SetAngle(&s_arm, cmd_deg);   /* MotionTask is the sole servo owner */

        next_tick += MOTION_PERIOD_MS;
        (void)osDelayUntil(next_tick);
    }
}

static void SafetyTask(void* arg) {
    (void)arg;

    uint32_t   next_tick = osKernelGetTickCount();
    Debounce_t limit_btn;

    Debounce_Init(&limit_btn, false, next_tick);

    for (;;) {
        uint32_t now       = osKernelGetTickCount();
        bool     raw_limit = (GPIOExt_ReadPin(BTN_LIMIT_PORT, BTN_LIMIT_PIN) != 0U);

        (void)Debounce_Update(&limit_btn, raw_limit, now);

        bool guard_active = Flag_Take(FLAG_GUARD_ACTIVE);

        if (limit_btn.stable) {
            (void)osThreadFlagsSet(s_motion_thread, FLAG_SAFETY_TRIP);
        }
        if (limit_btn.stable || guard_active) {
            GPIOExt_SetPin(LED_SAFETY_PORT, LED_SAFETY_PIN);
        } else {
            GPIOExt_ClearPin(LED_SAFETY_PORT, LED_SAFETY_PIN);
        }

        next_tick += SAFETY_PERIOD_MS;
        (void)osDelayUntil(next_tick);
    }
}

static const osThreadAttr_t s_motion_attr = {
    .name       = "MotionTask",
    .stack_size = 1024U,
    .priority   = osPriorityNormal,
};

static const osThreadAttr_t s_safety_attr = {
    .name       = "SafetyTask",
    .stack_size = 1024U,
    .priority   = (osPriority_t)(osPriorityAboveNormal),
};

void App_Init(void) {
    Servo_Init(&s_arm, &s_htim2, TIM_CHANNEL_1);
    (void)Encoder_Init(&s_encoder, &s_htim3);
    GPIOExt_ClearPin(LED_ACTIVE_PORT, LED_ACTIVE_PIN);
    GPIOExt_ClearPin(LED_SAFETY_PORT, LED_SAFETY_PIN);

    s_motion_thread = osThreadNew(MotionTask, NULL, &s_motion_attr);
    s_safety_thread = osThreadNew(SafetyTask, NULL, &s_safety_attr);
}