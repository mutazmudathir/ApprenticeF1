#include "app_main.h"
#include "cmd_parser.h"
#include "ema.h"
#include "encoder.h"
#include "gpio_ext.h"
#include "motor.h"
#include "pid.h"
#include "profiler.h"
#include "telemetry.h"
#include "uart_rx.h"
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

#define ARM_SAFE_ANGLE_DEG   0.0f      /* upright, where gravity does not turn the arm */
#define ARM_RATE_DEG_S      60.0f      /* default speed limit, also used to retract */

/* Tuned gains, in motor effort [-1, +1] per deg, deg*s and deg/s.
   Change them while running with: kp <val>, ki <val>, kd <val> */
#define PID_KP             0.1f
#define PID_KI             0.2f
#define PID_KD             0.012f

/* Speed filter for the d term: at 100 Hz this is a time constant of about 0.03 s */
#define VEL_EMA_ALPHA      0.3f

/* Holding the arm needs at most 0.47 effort. More than this without any encoder
   movement means the arm is stuck or the encoder is dead. */
#define STUCK_EFFORT       0.7f
#define STUCK_MS         300U

/* Retracting from the limit switch takes about 1.5 s. If it takes much longer,
   the gains cannot hold the arm. */
#define RETRACT_MAX_MS  4000U
#define RETRACT_DONE_DEG   5.0f

static const float k_waypoints_deg[] = { 0.0f, 45.0f, -45.0f };

#define NUM_WAYPOINTS (sizeof(k_waypoints_deg) / sizeof(k_waypoints_deg[0]))

/* Shared hardware handles */
static TIM_HandleTypeDef  s_htim2  = { .Instance = TIM2 };
static TIM_HandleTypeDef  s_htim3  = { .Instance = TIM3 };     /* arm encoder */
static UART_HandleTypeDef s_huart1 = { .Instance = USART1 };   /* TX: MotionTask, RX: CommTask */
static Motor_t            s_motor;                 /* used by MotionTask only */
static Encoder_t          s_encoder;               /* used by MotionTask only */
static osMessageQueueId_t s_cmd_queue     = NULL;  /* CMD_t, CommTask -> MotionTask */
static osThreadId_t       s_motion_thread = NULL;  /* set once in App_Init */
static osThreadId_t       s_safety_thread = NULL;  /* set once in App_Init */

#define FLAG_SAFETY_TRIP  0x0001U              /* SafetyTask -> MotionTask */
#define FLAG_FAULT_ACTIVE 0x0001U              /* MotionTask -> SafetyTask, sent every tick while active */

#define CMD_QUEUE_LEN     8U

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
    MODE_RUN,       /* follow the target */
    MODE_RETRACT,   /* limit was hit: move slowly to the safe angle, ignore targets */
    MODE_MOTOR_OFF  /* stuck or cannot retract: no effort until a new target or a tap */
} Mode_t;

/* True if any of the given flags was set since the last call. Never blocks. */
static bool Flag_Take(uint32_t flag) {
    uint32_t flags = osThreadFlagsWait(flag, osFlagsWaitAny, 0U);
    return ((flags & osFlagsError) == 0U) && ((flags & flag) != 0U);
}

/* Channel order must match: --fields target,angle,effort,p,i,d */
static void Telemetry_Send(uint32_t now_ms, float target_deg, float angle_deg, const PID_State_t* pid) {
    const float channels[] = { target_deg, angle_deg, pid->output, pid->p, pid->i, pid->d };
    uint8_t     frame[TELEMETRY_FRAME_SIZE(6)];

    size_t len = Telemetry_PackFrame(frame, sizeof(frame), now_ms, channels, 6U);
    if (len > 0U) {
        UART_SendBytes(&s_huart1, frame, (uint16_t)len);
    }
}

/* rate_deg_s = 0 means a raw step */
static void Apply_Rate(Profiler_t* prof, float rate_deg_s) {
    prof->max_rate = rate_deg_s;
    Profiler_SetMode(prof, rate_deg_s > 0.0f);
}

/* Receives tuning commands. It only passes them on: MotionTask applies them. */
static void CommTask(void* arg) {
    (void)arg;

    CMD_Parser_t parser;
    CMD_t        cmd;
    uint8_t      rx[16];
    CMD_Reset(&parser);

    for (;;) {
        uint16_t count = UART_ReceiveBytes(&s_huart1, rx, sizeof(rx), osWaitForever);
        for (uint16_t k = 0U; k < count; ++k) {
            /* Invalid lines are dropped here and change nothing */
            if (CMD_PushByte(&parser, rx[k], &cmd) == CMD_RESULT_OK) {
                (void)osMessageQueuePut(s_cmd_queue, &cmd, 0U, osWaitForever);
            }
        }
    }
}

static void MotionTask(void* arg) {
    (void)arg;

    Profiler_t prof;
    Profiler_Init(&prof, ARM_SAFE_ANGLE_DEG, ARM_RATE_DEG_S);

    Ema_t vel_filter;
    (void)Ema_Init(&vel_filter, VEL_EMA_ALPHA);

    PID_Config_t gains = { .kp = PID_KP, .ki = PID_KI, .kd = PID_KD, .out_min = -1.0f, .out_max = 1.0f };
    PID_State_t  pid;
    PID_Reset(&pid);

    Mode_t   mode       = MODE_RUN;
    float    target_deg = ARM_SAFE_ANGLE_DEG;
    float    rate_deg_s = ARM_RATE_DEG_S;
    int32_t  last_ticks = 0;

    uint32_t   next_tick     = osKernelGetTickCount();
    uint32_t   last_tick     = next_tick;
    uint32_t   last_blink    = next_tick;
    uint32_t   last_free_ms  = next_tick;   /* last tick the arm was not stuck */
    uint32_t   retract_start = next_tick;
    uint8_t    step          = 0U;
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

        /* 1. Measure */
        if (Encoder_Update(&s_encoder, dt)) {
            (void)Ema_Update(&vel_filter, s_encoder.omega_deg_s);
        }

        /* 2. New commands. Gains apply in every mode, targets only when it is safe. */
        bool  new_target = false;
        CMD_t cmd;
        while (osMessageQueueGet(s_cmd_queue, &cmd, NULL, 0U) == osOK) {
            switch (cmd.type) {
                case CMD_KP:     gains.kp   = cmd.value; break;
                case CMD_KI:     gains.ki   = cmd.value; break;
                case CMD_KD:     gains.kd   = cmd.value; break;
                case CMD_RATE:   rate_deg_s = cmd.value; break;
                case CMD_TARGET: target_deg = cmd.value; new_target = true; break;
            }
        }
        bool raw_cycle = (GPIOExt_ReadPin(BTN_CYCLE_PORT, BTN_CYCLE_PIN) != 0U);
        if (Debounce_Update(&cycle_btn, raw_cycle, now)) {
            step       = (uint8_t)((step + 1U) % NUM_WAYPOINTS);
            target_deg = k_waypoints_deg[step];
            new_target = true;
        }

        /* 3. Safety */
        bool limit_trip = Flag_Take(FLAG_SAFETY_TRIP);

        if (s_encoder.total_ticks != last_ticks || fabsf(pid.output) < STUCK_EFFORT) {
            last_ticks   = s_encoder.total_ticks;
            last_free_ms = now;
        }
        bool stuck = (now - last_free_ms) >= STUCK_MS;

        if (mode == MODE_RETRACT && prof.current == ARM_SAFE_ANGLE_DEG &&
            fabsf(s_encoder.angle_deg - ARM_SAFE_ANGLE_DEG) < RETRACT_DONE_DEG) {
            mode = MODE_RUN;
        }
        if (stuck || (mode == MODE_RETRACT && (now - retract_start) >= RETRACT_MAX_MS)) {
            mode = MODE_MOTOR_OFF;
        } else if ((mode == MODE_RUN && limit_trip) || (mode == MODE_MOTOR_OFF && new_target)) {
            /* Start from where the arm is, so the motion is slow and not a jump */
            mode          = MODE_RETRACT;
            retract_start = now;
            prof.current  = s_encoder.angle_deg;
        }

        /* 4. Target. After a fault the arm stays at the safe angle until a new one. */
        if (mode == MODE_RUN) {
            Apply_Rate(&prof, rate_deg_s);
        } else {
            step       = 0U;
            target_deg = ARM_SAFE_ANGLE_DEG;
            Apply_Rate(&prof, ARM_RATE_DEG_S);
            (void)osThreadFlagsSet(s_safety_thread, FLAG_FAULT_ACTIVE);   /* led_1 on */
        }
        Profiler_SetTarget(&prof, target_deg);
        float setpoint_deg = Profiler_Update(&prof, dt);

        /* 5. Control. If the PID rejects its input, the last output is kept. */
        if (mode == MODE_MOTOR_OFF) {
            PID_Reset(&pid);
        } else {
            (void)PID_Update(&gains, &pid, setpoint_deg, s_encoder.angle_deg, vel_filter.value, dt);
        }
        Motor_SetEffort(&s_motor, pid.output);   /* MotionTask is the sole motor owner */
        Telemetry_Send(now, setpoint_deg, s_encoder.angle_deg, &pid);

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

        bool fault_active = Flag_Take(FLAG_FAULT_ACTIVE);

        if (limit_btn.stable) {
            (void)osThreadFlagsSet(s_motion_thread, FLAG_SAFETY_TRIP);
        }
        if (limit_btn.stable || fault_active) {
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

static const osThreadAttr_t s_comm_attr = {
    .name       = "CommTask",
    .stack_size = 512U,
    .priority   = osPriorityBelowNormal,
};

void App_Init(void) {
    Motor_Init(&s_motor, &s_htim2, TIM_CHANNEL_1);
    (void)Encoder_Init(&s_encoder, &s_htim3);
    GPIOExt_ClearPin(LED_ACTIVE_PORT, LED_ACTIVE_PIN);
    GPIOExt_ClearPin(LED_SAFETY_PORT, LED_SAFETY_PIN);

    s_cmd_queue     = osMessageQueueNew(CMD_QUEUE_LEN, sizeof(CMD_t), NULL);
    s_motion_thread = osThreadNew(MotionTask, NULL, &s_motion_attr);
    s_safety_thread = osThreadNew(SafetyTask, NULL, &s_safety_attr);
    (void)osThreadNew(CommTask, NULL, &s_comm_attr);
}
