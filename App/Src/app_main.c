/**
 * @file    app_main.c
 * @brief   Task 3: closed-loop PID position control of the 1-DOF motor arm,
 *          with live tuning over UART.
 *
 * Tasks and ownership (each piece of state has exactly one owner):
 *   ControlTask (100 Hz) - owns encoder, profiler, PID config + state, motor.
 *                          Only task that calls Motor_SetEffort().
 *   RxTask      (event)  - owns the UART RX line buffer and the parser.
 *                          Sends parsed commands to ControlTask via a queue.
 *   SafetyTask  (50 Hz)  - owns led_1 and the limit-switch debounce.
 *                          Signals a trip to ControlTask with a thread flag.
 * The only links between tasks are the command queue and the thread flag:
 * no shared mutable globals.
 */
#include "app_main.h"
#include "cmd_parser.h"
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

/* Pin map */
#define LED_ACTIVE_PORT  GPIOC
#define LED_ACTIVE_PIN   GPIO_PIN_13   /* led_0 (green): heartbeat */
#define LED_SAFETY_PORT  GPIOA
#define LED_SAFETY_PIN   GPIO_PIN_1    /* led_1 (red): limit switch */
#define BTN_CYCLE_PORT   GPIOB
#define BTN_CYCLE_PIN    GPIO_PIN_0    /* btn_0: cycle target */
#define BTN_LIMIT_PORT   GPIOB
#define BTN_LIMIT_PIN    GPIO_PIN_1    /* +-75 deg limit switch */

/* Timing */
#define CONTROL_PERIOD_MS 10U          /* 100 Hz */
#define SAFETY_PERIOD_MS  20U          /*  50 Hz */
#define BLINK_HALF_MS    250U          /*   2 Hz */
#define DEBOUNCE_MS       20U

/* Tuned gains (see PR for the tuning log). Units: effort per deg, per deg*s, per deg/s. */
#define PID_KP_DEFAULT     0.16f
#define PID_KI_DEFAULT     0.25f
#define PID_KD_DEFAULT     0.016f
#define PID_D_ALPHA        0.50f      /* low-pass on the D term: halves D chatter from +-1 tick encoder noise */

#define ARM_SAFE_ANGLE     0.0f       /* retract here on a limit trip [deg] */
#define RATE_DEFAULT_DPS  60.0f       /* target ramp rate at start-up [deg/s]; 0 = raw step */

#define CMD_QUEUE_LEN      8U

/* Telemetry channels, in order (same order in telemetry_bridge --fields) */
#define TELEM_CHANNELS     7U         /* target, setpoint, angle, effort, p, i, d */

static const float k_waypoints_deg[] = { 0.0f, 45.0f, -45.0f };
#define NUM_WAYPOINTS (sizeof(k_waypoints_deg) / sizeof(k_waypoints_deg[0]))

/* Hardware handles */
static TIM_HandleTypeDef  s_htim2  = { .Instance = TIM2 };     /* motor PWM */
static TIM_HandleTypeDef  s_htim3  = { .Instance = TIM3 };     /* encoder (QEI) */
static UART_HandleTypeDef s_huart1 = { .Instance = USART1 };   /* telemetry out + commands in */

/* RTOS objects (created once in App_Init, never reassigned) */
static osThreadId_t       s_control_thread = NULL;
static osMessageQueueId_t s_cmd_queue      = NULL;   /* RxTask -> ControlTask, Cmd_t items */

#define FLAG_SAFETY_TRIP  0x0001U                    /* SafetyTask -> ControlTask */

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

/* Returns true on rising edge (unpressed -> pressed) */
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

/* Apply one tuning command. Called only from ControlTask (the owner). */
static void apply_command(const Cmd_t* cmd, PID_Config_t* cfg, PID_State_t* st,
                          Profiler_t* prof, float* target_deg) {
    switch (cmd->type) {
        case CMD_KP: cfg->kp = cmd->value; break;
        case CMD_KI:
            cfg->ki = cmd->value;
            if (cmd->value == 0.0f) {
                st->integral = 0.0f;      /* switching I off also clears what it stored */
            }
            break;
        case CMD_KD: cfg->kd = cmd->value; break;
        case CMD_TARGET:
            *target_deg = cmd->value;
            Profiler_SetTarget(prof, cmd->value);
            break;
        case CMD_RATE:
            prof->max_rate = cmd->value;
            Profiler_SetMode(prof, cmd->value > 0.0f);   /* 0 = raw step */
            break;
        default: break;
    }
}

static void ControlTask(void* arg) {
    (void)arg;

    Motor_t arm_motor;
    Motor_Init(&arm_motor, &s_htim2, TIM_CHANNEL_1);
    Motor_SetEffort(&arm_motor, 0.0f);

    Encoder_t enc;
    (void)Encoder_Init(&enc, &s_htim3);

    PID_Config_t pid_cfg = PID_ConfigDefault();
    pid_cfg.kp      = PID_KP_DEFAULT;
    pid_cfg.ki      = PID_KI_DEFAULT;
    pid_cfg.kd      = PID_KD_DEFAULT;
    pid_cfg.d_alpha = PID_D_ALPHA;
    PID_State_t pid_st;
    PID_Reset(&pid_st);

    Profiler_t prof;
    Profiler_Init(&prof, ARM_SAFE_ANGLE, RATE_DEFAULT_DPS);
    float target_deg = ARM_SAFE_ANGLE;

    uint32_t   next_tick  = osKernelGetTickCount();
    uint32_t   last_tick  = next_tick;
    uint32_t   last_blink = next_tick;
    uint8_t    step       = 0U;
    Debounce_t cycle_btn;
    Debounce_Init(&cycle_btn, false, next_tick);

    for (;;) {
        uint32_t now = osKernelGetTickCount();
        float    dt  = (float)(now - last_tick) / 1000.0f;   /* [s] */
        last_tick    = now;

        if ((now - last_blink) >= BLINK_HALF_MS) {
            last_blink = now;
            GPIOExt_TogglePin(LED_ACTIVE_PORT, LED_ACTIVE_PIN);
        }

        /* Live tuning commands from RxTask (non-blocking, drain all) */
        Cmd_t cmd;
        while (osMessageQueueGet(s_cmd_queue, &cmd, NULL, 0U) == osOK) {
            apply_command(&cmd, &pid_cfg, &pid_st, &prof, &target_deg);
        }

        /* Button cycles 0 -> +45 -> -45 -> 0 ... */
        bool raw_cycle = (GPIOExt_ReadPin(BTN_CYCLE_PORT, BTN_CYCLE_PIN) != 0U);
        if (Debounce_Update(&cycle_btn, raw_cycle, now)) {
            step       = (uint8_t)((step + 1U) % NUM_WAYPOINTS);
            target_deg = k_waypoints_deg[step];
            Profiler_SetTarget(&prof, target_deg);
        }

        /* Limit switch: retract to 0 deg and drop the integral so it cannot push
         * the arm back into the switch. */
        uint32_t flags = osThreadFlagsWait(FLAG_SAFETY_TRIP, osFlagsWaitAny, 0U);
        if (((flags & osFlagsError) == 0U) && ((flags & FLAG_SAFETY_TRIP) != 0U)) {
            step            = 0U;
            target_deg      = ARM_SAFE_ANGLE;
            Profiler_SetTarget(&prof, ARM_SAFE_ANGLE);
            pid_st.integral = 0.0f;
        }

        /* Measure -> ramp the setpoint -> PID -> motor */
        (void)Encoder_Update(&enc, dt);
        float angle_deg    = Encoder_GetAngleDeg(&enc);
        float setpoint_deg = Profiler_Update(&prof, dt);
        float effort       = PID_Update(&pid_cfg, &pid_st, setpoint_deg, angle_deg, dt);
        Motor_SetEffort(&arm_motor, effort);                 /* sole motor owner */

        /* Telemetry for PlotJuggler */
        const float telem[TELEM_CHANNELS] = {
            target_deg, setpoint_deg, angle_deg, effort,
            pid_st.p_term, pid_st.i_term, pid_st.d_term
        };
        uint8_t frame[TELEMETRY_FRAME_SIZE(TELEM_CHANNELS)];
        size_t  frame_len = Telemetry_PackFrame(frame, sizeof(frame), now,
                                                telem, (uint8_t)TELEM_CHANNELS);
        if (frame_len > 0U) {
            UART_SendBytes(&s_huart1, frame, (uint16_t)frame_len);
        }

        next_tick += CONTROL_PERIOD_MS;
        (void)osDelayUntil(next_tick);
    }
}

static void RxTask(void* arg) {
    (void)arg;

    Cmd_LineBuf_t line;
    Cmd_LineBufInit(&line);
    uint8_t chunk[32];

    for (;;) {
        /* Blocks until at least one byte arrives (DMA + ring buffer style) */
        uint16_t n = UART_ReceiveBytes(&s_huart1, chunk, (uint16_t)sizeof(chunk), osWaitForever);
        for (uint16_t k = 0U; k < n; ++k) {
            if (Cmd_LineBufPush(&line, (char)chunk[k]) == CMD_OK) {
                Cmd_t cmd;
                if (Cmd_ParseLine(line.buf, &cmd) == CMD_OK) {
                    (void)osMessageQueuePut(s_cmd_queue, &cmd, 0U, 0U);   /* drop if full */
                }
                /* invalid lines are simply ignored; the arm keeps its last settings */
            }
        }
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

        if (limit_btn.stable) {
            GPIOExt_SetPin(LED_SAFETY_PORT, LED_SAFETY_PIN);          /* sole led_1 owner */
            (void)osThreadFlagsSet(s_control_thread, FLAG_SAFETY_TRIP);
        } else {
            GPIOExt_ClearPin(LED_SAFETY_PORT, LED_SAFETY_PIN);
        }

        next_tick += SAFETY_PERIOD_MS;
        (void)osDelayUntil(next_tick);
    }
}

static const osThreadAttr_t s_control_attr = {
    .name       = "ControlTask",
    .stack_size = 2048U,
    .priority   = osPriorityNormal,
};

static const osThreadAttr_t s_rx_attr = {
    .name       = "RxTask",
    .stack_size = 1024U,
    .priority   = osPriorityBelowNormal,
};

static const osThreadAttr_t s_safety_attr = {
    .name       = "SafetyTask",
    .stack_size = 1024U,
    .priority   = (osPriority_t)(osPriorityAboveNormal),
};

void App_Init(void) {
    GPIOExt_ClearPin(LED_ACTIVE_PORT, LED_ACTIVE_PIN);
    GPIOExt_ClearPin(LED_SAFETY_PORT, LED_SAFETY_PIN);

    s_cmd_queue      = osMessageQueueNew(CMD_QUEUE_LEN, sizeof(Cmd_t), NULL);
    s_control_thread = osThreadNew(ControlTask, NULL, &s_control_attr);
    (void)osThreadNew(RxTask, NULL, &s_rx_attr);
    (void)osThreadNew(SafetyTask, NULL, &s_safety_attr);
}
