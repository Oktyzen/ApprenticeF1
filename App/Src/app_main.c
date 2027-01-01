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

/* Task 2: encoder velocity smoothing (tuned in PlotJuggler) */
#define VEL_EMA_ALPHA      0.2f

/* Task 2.3: overspeed / disturbance guard, based on the FILTERED encoder velocity.
 * Normal profiled moves run at 60 deg/s (EMA peaks ~70 deg/s with jitter),
 * a shove jumps >= 10 deg in one step (hundreds of deg/s), so 100 deg/s
 * separates them with margin on both sides. */
#define OVERSPEED_DEG_S          100.0f  /* trip when |ema velocity| exceeds this [deg/s] */
#define GUARD_CLEAR_ANGLE_DEG      2.0f  /* clear once within this of 0 deg [deg]          */
#define GUARD_CLEAR_VEL_DEG_S      5.0f  /* ... and slower than this [deg/s]               */

/* Task 2.4: stale / frozen encoder detection (e.g. loose cable).
 * If the profiler is commanding motion but the encoder count has not changed
 * for STALE_TIMEOUT_MS, the encoder cannot be trusted. At 60 deg/s the arm
 * moves ~12 deg (~136 counts) in 200 ms, so "no change at all" means dead.
 * Parked arms (0 or +45 deg) command no motion, so they can never false-trip. */
#define STALE_CMD_VEL_DEG_S       20.0f  /* "commanding motion" above this [deg/s]  */
#define STALE_TIMEOUT_MS         200U    /* no encoder change for this long -> fault [ms] */

/* Telemetry channels, in order (use the same order in telemetry_bridge --fields) */
#define TELEM_CHANNELS     5U          /* angle, raw_vel, ema_vel, cmd_vel, fault (0 ok, 1 overspeed, 2 encoder stale) */

static const float k_waypoints_deg[] = { 0.0f, 45.0f, 80.0f, -80.0f };

#define NUM_WAYPOINTS (sizeof(k_waypoints_deg) / sizeof(k_waypoints_deg[0]))

/* Shared hardware handles */
static TIM_HandleTypeDef s_htim2 = { .Instance = TIM2 };
static TIM_HandleTypeDef  s_htim3  = { .Instance = TIM3 };     /* encoder (QEI) */
static UART_HandleTypeDef s_huart1 = { .Instance = USART1 };   /* telemetry out */
static Servo_t           s_arm;
static osThreadId_t      s_motion_thread = NULL;   /* set once in App_Init */
static osThreadId_t      s_safety_thread = NULL;   /* set once in App_Init */

#define FLAG_SAFETY_TRIP  0x0001U              /* SafetyTask -> MotionTask */
#define FLAG_FAULT_SET    0x0002U              /* MotionTask -> SafetyTask: guard tripped, led_1 ON  */
#define FLAG_FAULT_CLEAR  0x0004U              /* MotionTask -> SafetyTask: guard cleared, led_1 may go OFF */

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

static void MotionTask(void* arg) {
    (void)arg;

    Profiler_t prof;
    Profiler_Init(&prof, ARM_SAFE_ANGLE, ARM_MAX_RATE_DPS);

    Encoder_t enc;
    Ema_t     vel_filter;
    (void)Encoder_Init(&enc, &s_htim3);
    (void)Ema_Init(&vel_filter, VEL_EMA_ALPHA);

    uint32_t   next_tick  = osKernelGetTickCount();
    uint32_t   last_tick  = next_tick;
    uint32_t   last_blink = next_tick;
    uint8_t    step       = 0U;
    Debounce_t cycle_btn;
    bool       guard_tripped = false;            /* overspeed guard latched (local, not shared) */
    float      prev_cmd_deg  = ARM_SAFE_ANGLE;   /* last servo command, for cmd_vel telemetry */
    float      prev_cmd_vel_deg_s = 0.0f;        /* profiler speed from the previous cycle */
    bool       enc_stale     = false;            /* encoder declared dead (latched) */
    uint32_t   enc_still_ms  = 0U;               /* how long the count has not changed while moving */
    bool       fault_reported = false;           /* what SafetyTask was last told */
    int32_t    last_pos_counts = Encoder_GetPositionCounts(&enc);

    Debounce_Init(&cycle_btn, false, next_tick);

    for (;;) {
        uint32_t now = osKernelGetTickCount();
        float    dt  = (float)(now - last_tick) / 1000.0f;
        last_tick    = now;

        if ((now - last_blink) >= BLINK_HALF_MS) {
            last_blink = now;
            GPIOExt_TogglePin(LED_ACTIVE_PORT, LED_ACTIVE_PIN);
        }

        bool raw_cycle = (GPIOExt_ReadPin(BTN_CYCLE_PORT, BTN_CYCLE_PIN) != 0U);
        if (Debounce_Update(&cycle_btn, raw_cycle, now)) {
            /* Task 2.4: a press while parked at 0 deg re-arms after an encoder fault.
             * If the encoder is still dead, the stale check trips again within
             * STALE_TIMEOUT_MS and retracts, so this is always safe. */
            if (enc_stale && (fabsf(prev_cmd_deg - ARM_SAFE_ANGLE) < 0.5f) &&
                (fabsf(prev_cmd_vel_deg_s) < 1.0f)) {
                enc_stale    = false;
                enc_still_ms = 0U;
                Ema_Reset(&vel_filter);
            }
            if (!guard_tripped && !enc_stale) {
                step = (uint8_t)((step + 1U) % NUM_WAYPOINTS);
                Profiler_SetTarget(&prof, k_waypoints_deg[step]);
            }
        }

        /* Safety trip: retract through the profiler so its state stays truthful */
        uint32_t flags = osThreadFlagsWait(FLAG_SAFETY_TRIP, osFlagsWaitAny, 0U);
        if (((flags & osFlagsError) == 0U) && ((flags & FLAG_SAFETY_TRIP) != 0U)) {
            step = 0U;
            Profiler_SetTarget(&prof, ARM_SAFE_ANGLE);
        }

        /* Task 2: measure the real arm */
        bool    enc_ok        = (Encoder_Update(&enc, dt) == ENCODER_OK);
        float   angle_deg     = Encoder_GetAngleDeg(&enc);
        float   raw_vel_deg_s = Encoder_GetVelocityDegS(&enc);
        int32_t pos_counts    = Encoder_GetPositionCounts(&enc);
        bool    enc_moved     = (pos_counts != last_pos_counts);
        last_pos_counts       = pos_counts;

        /* Task 2.4: stale encoder detection */
        bool just_recovered = false;
        if (enc_ok && !enc_stale) {
            bool commanding_motion = (fabsf(prev_cmd_vel_deg_s) > STALE_CMD_VEL_DEG_S);
            if (commanding_motion && !enc_moved) {
                enc_still_ms += (uint32_t)(dt * 1000.0f + 0.5f);
            } else {
                enc_still_ms = 0U;
            }
            if (enc_still_ms >= STALE_TIMEOUT_MS) {
                enc_stale     = true;
                guard_tripped = false;           /* superseded: overspeed data is meaningless now */
                step          = 0U;
                /* Do NOT restart the profiler from the (frozen) encoder angle: the servo
                 * follows the COMMAND, so ramping from the last command back to 0 deg is
                 * the only trustworthy retract when the encoder is blind. */
                Profiler_SetTarget(&prof, ARM_SAFE_ANGLE);
            }
        } else if (enc_ok && enc_stale && enc_moved &&
                   (fabsf(prev_cmd_deg - ARM_SAFE_ANGLE) < 0.5f) &&
                   (fabsf(prev_cmd_vel_deg_s) < 1.0f)) {
            /* Encoder is alive again (count changed, e.g. cable re-seated / sim reset)
             * while the arm is commanded idle at 0 deg: clear the fault. The jump in
             * count on reconnection is not real motion, so restart the filter. */
            enc_stale      = false;
            enc_still_ms   = 0U;
            just_recovered = true;
            Ema_Reset(&vel_filter);
        }

        float ema_vel_deg_s = (enc_ok && !just_recovered) ? Ema_Update(&vel_filter, raw_vel_deg_s)
                                                          : Ema_Get(&vel_filter);

        /* Task 2.3: overspeed guard. The profiler only knows what it commanded,
         * so an external shove is invisible to it; the encoder sees it.
         * Skipped while the encoder is stale (its velocity is not real). */
        if (enc_ok && !enc_stale && !just_recovered && !guard_tripped &&
            (fabsf(ema_vel_deg_s) > OVERSPEED_DEG_S)) {
            guard_tripped = true;
            step          = 0U;
            /* Restart the ramp from where the arm REALLY is, then retract to 0 deg.
             * MotionTask stays the sole servo owner (Task 1 rule). */
            Profiler_Init(&prof, angle_deg, ARM_MAX_RATE_DPS);
            Profiler_SetTarget(&prof, ARM_SAFE_ANGLE);
        } else if (enc_ok && guard_tripped &&
                   (fabsf(angle_deg - ARM_SAFE_ANGLE) < GUARD_CLEAR_ANGLE_DEG) &&
                   (fabsf(ema_vel_deg_s) < GUARD_CLEAR_VEL_DEG_S)) {
            guard_tripped = false;                 /* back at 0 deg and still */
        }

        /* Tell SafetyTask (sole led_1 owner) only when the combined fault changes */
        bool fault_now = guard_tripped || enc_stale;
        if (fault_now != fault_reported) {
            (void)osThreadFlagsSet(s_safety_thread, fault_now ? FLAG_FAULT_SET : FLAG_FAULT_CLEAR);
            fault_reported = fault_now;
        }

        float cmd_deg = Profiler_Update(&prof, dt);
        Servo_SetAngle(&s_arm, cmd_deg);   /* MotionTask is the sole servo owner */

        /* Profiler's own idea of speed: stays 0 during a shove */
        float cmd_vel_deg_s = (dt > 0.0f) ? ((cmd_deg - prev_cmd_deg) / dt) : 0.0f;
        prev_cmd_deg        = cmd_deg;
        prev_cmd_vel_deg_s  = cmd_vel_deg_s;

        if (enc_ok) {
            const float telem[TELEM_CHANNELS] = {
                angle_deg, raw_vel_deg_s, ema_vel_deg_s, cmd_vel_deg_s,
                enc_stale ? 2.0f : (guard_tripped ? 1.0f : 0.0f)
            };
            uint8_t frame[TELEMETRY_FRAME_SIZE(TELEM_CHANNELS)];
            size_t  frame_len = Telemetry_PackFrame(frame, sizeof(frame), now,
                                                    telem, (uint8_t)TELEM_CHANNELS);
            if (frame_len > 0U) {
                UART_SendBytes(&s_huart1, frame, (uint16_t)frame_len);
            }
        }

        next_tick += MOTION_PERIOD_MS;
        (void)osDelayUntil(next_tick);
    }
}

static void SafetyTask(void* arg) {
    (void)arg;

    uint32_t   next_tick    = osKernelGetTickCount();
    Debounce_t limit_btn;
    bool       fault_active = false;   /* overspeed fault reported by MotionTask (local) */

    Debounce_Init(&limit_btn, false, next_tick);

    for (;;) {
        uint32_t now       = osKernelGetTickCount();
        bool     raw_limit = (GPIOExt_ReadPin(BTN_LIMIT_PORT, BTN_LIMIT_PIN) != 0U);

        (void)Debounce_Update(&limit_btn, raw_limit, now);

        /* Fault events from MotionTask (CLEAR first, so a SET in the same period wins) */
        uint32_t flags = osThreadFlagsWait(FLAG_FAULT_SET | FLAG_FAULT_CLEAR, osFlagsWaitAny, 0U);
        if ((flags & osFlagsError) == 0U) {
            if ((flags & FLAG_FAULT_CLEAR) != 0U) { fault_active = false; }
            if ((flags & FLAG_FAULT_SET)   != 0U) { fault_active = true;  }
        }

        if (limit_btn.stable) {
            (void)osThreadFlagsSet(s_motion_thread, FLAG_SAFETY_TRIP);
        }

        /* SafetyTask is the sole owner of led_1: ON for limit switch OR overspeed fault */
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

void App_Init(void) {
    Servo_Init(&s_arm, &s_htim2, TIM_CHANNEL_1);
    GPIOExt_ClearPin(LED_ACTIVE_PORT, LED_ACTIVE_PIN);
    GPIOExt_ClearPin(LED_SAFETY_PORT, LED_SAFETY_PIN);

    s_motion_thread = osThreadNew(MotionTask, NULL, &s_motion_attr);
    s_safety_thread = osThreadNew(SafetyTask, NULL, &s_safety_attr);
}