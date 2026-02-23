/**
 * @file    rotary_encoder.c
 * @brief   Platform-independent ISR-based Mechanical Rotary Encoder Driver
 * @version 6.0.0
 *
 * =============================================================================
 * Architecture
 * =============================================================================
 *
 * All platform dependencies are resolved through function pointers stored in
 * rotary_encoder_config_t.  There is no separate HAL translation unit.
 *
 *   config.fn_read_pin_a      → samples channel A GPIO
 *   config.fn_read_pin_b      → samples channel B GPIO
 *   config.fn_read_pin_sw     → samples switch GPIO
 *   config.fn_get_time_ms     → millisecond clock source
 *   config.fn_enter_critical  → interrupt lock
 *   config.fn_exit_critical   → interrupt unlock
 *
 * =============================================================================
 * Quadrature Decode  [ISR driven]
 * =============================================================================
 *
 * Both channels produce square waves 90° out of phase:
 *
 *   Clockwise (A leads B):
 *       A: _____|‾‾‾|_____|‾‾‾|_____
 *       B: ___|‾‾‾|_____|‾‾‾|_______
 *
 *   Counter-Clockwise (B leads A):
 *       A: ___|‾‾‾|_____|‾‾‾|_______
 *       B: _____|‾‾‾|_____|‾‾‾|_____
 *
 * A 2-bit state is formed:  state = (A << 1) | B
 * A lookup table maps (prev_state << 2) | curr_state  →  +1 / -1 / 0
 *
 * FULL_STEP  — one count per physical detent  (fires only at detent endpoint)
 * HALF_STEP  — four counts per physical detent (fires on every A or B edge)
 *
 * =============================================================================
 * Button Handling  [polling driven — no ISR involved]
 * =============================================================================
 *
 * rotary_encoder_isr_pin_sw() does NOT exist in this version.
 *
 * rotary_encoder_process() reads the switch pin directly on every call and
 * performs edge detection by comparing the current pin level against the
 * previously sampled level stored in btn_last_pin_state.
 *
 *   Polling interval requirement:
 *     Call period must be shorter than the shortest expected press duration.
 *     ≤ 10 ms recommended for reliable short-press detection.
 *
 * =============================================================================
 * Button FSM  [runs entirely in rotary_encoder_process — task context only]
 * =============================================================================
 *
 *  ┌──────────────────────────────────────────────────────────────────────┐
 *  │  State: IDLE                                                         │
 *  │    process(): pin LOW && debounce pass (falling edge detected)       │
 *  │    → State: PRESSED                                                  │
 *  │    → fires ROTARY_BTN_PRESS                                          │
 *  └─────────────────┬────────────────────────────────────────────────────┘
 *                    │
 *  ┌─────────────────▼────────────────────────────────────────────────────┐
 *  │  State: PRESSED                                                      │
 *  │    process(): pin HIGH && debounce pass (rising edge detected)       │
 *  │    → State: IDLE                                                     │
 *  │    → fires ROTARY_BTN_RELEASE                                        │
 *  │                                                                      │
 *  │    process(): held ≥ LONGPRESS_MS (no edge needed)                   │
 *  │    → State: LONG_PRESS_DONE                                          │
 *  │    → fires ROTARY_BTN_LONG_PRESS                                     │
 *  └─────────────────┬────────────────────────────────────────────────────┘
 *                    │
 *  ┌─────────────────▼────────────────────────────────────────────────────┐
 *  │  State: LONG_PRESS_DONE                                              │
 *  │    process(): pin HIGH && debounce pass (rising edge detected)       │
 *  │    → State: IDLE                                                     │
 *  │    → fires ROTARY_BTN_RELEASE                                        │
 *  └──────────────────────────────────────────────────────────────────────┘
 *
 * =============================================================================
 * RPM Calculation
 * =============================================================================
 *
 * A circular buffer of ROTARY_ENCODER_RPM_WINDOW_SIZE timestamps (ms) is
 * maintained.  On each valid quadrature pulse the current timestamp is pushed.
 *
 * RPM formula (N = number of buffered samples, t in ms):
 *
 *   RPM = ((N - 1) × 60000) / ((t_newest - t_oldest) × pulses_per_rev)
 *
 * Returns 0.0 f when N < 2.
 *
 * =============================================================================
 * Position Calculation
 * =============================================================================
 *
 *   pos_count = count mod ppr          (normalised to [0, ppr) for CCW)
 *   degrees   = pos_count × (360 / ppr)
 *   radians   = degrees × (π / 180)
 */

#include "rotary_encoder.h"

#include <string.h>   /* memset */
#include <stdint.h>
#include <stdbool.h>

/* ===========================================================================
 * Private constants
 * =========================================================================== */

#define RE_PI_F             (3.14159265358979323846f)
#define RE_DEG_PER_REV_F    (360.0f)
#define RE_MS_PER_MIN_F     (60000.0f)

/* ===========================================================================
 * Quadrature lookup tables
 * ===========================================================================
 *
 *  Index = (prev_ab << 2) | curr_ab
 *  where ab = (pin_a_high << 1) | pin_b_high
 *
 *  Value:  +1 = CW,   -1 = CCW,   0 = invalid / do not count
 *
 * FULL_STEP — counts only at the detent endpoint (state 00).
 *   One pulse is generated per complete quadrature cycle (per physical detent).
 *
 *   CW  arrival  at 00: prev=01 → curr=00  → +1
 *   CCW arrival  at 00: prev=10 → curr=00  → -1
 *   All other transitions                  →  0
 *
 *    prev \ curr |  00   01   10   11
 *    ────────────┼─────────────────────
 *       00       |   0    0    0    0
 *       01       |  +1    0    0    0
 *       10       |  -1    0    0    0
 *       11       |   0    0    0    0
 *
 * HALF_STEP — counts on every valid quadrature edge transition.
 *   Four pulses are generated per complete quadrature cycle.
 *
 *    prev \ curr |  00   01   10   11
 *    ────────────┼─────────────────────
 *       00       |   0   -1   +1    0
 *       01       |  +1    0    0   -1
 *       10       |  -1    0    0   +1
 *       11       |   0   +1   -1    0
 *
 * pulses_per_rev configuration:
 *   FULL_STEP → pulses_per_rev = PPR          (e.g. EC11: 20)
 *   HALF_STEP → pulses_per_rev = PPR × 4      (e.g. EC11: 80)
 */
static const int8_t s_full_step_table[16] =
{
    /*        curr_ab:   00   01   10   11  */
    /* prev 00 */         0,   0,   0,   0,
    /* prev 01 */         1,   0,   0,   0,
    /* prev 10 */        -1,   0,   0,   0,
    /* prev 11 */         0,   0,   0,   0
};

static const int8_t s_half_step_table[16] =
{
    /*        curr_ab:   00   01   10   11  */
    /* prev 00 */         0,  -1,   1,   0,
    /* prev 01 */         1,   0,   0,  -1,
    /* prev 10 */        -1,   0,   0,   1,
    /* prev 11 */         0,   1,  -1,   0
};

/* ===========================================================================
 * Private types
 * =========================================================================== */

/** Internal button FSM states */
typedef enum
{
    BTN_FSM_IDLE            = 0,
    BTN_FSM_PRESSED         = 1,
    BTN_FSM_LONG_PRESS_DONE = 2
} btn_fsm_state_t;

/** Per-instance runtime state */
typedef struct
{
    bool                    active;       /**< Slot in use                      */
    rotary_encoder_config_t cfg;          /**< Copy of user configuration       */

    /* Quadrature decoder */
    uint8_t                 ab_state;     /**< Last known (A<<1)|B state        */
    int32_t                 count;        /**< Absolute pulse accumulator       */
    rotary_direction_t      direction;    /**< Last detected direction          */

    /* RPM sliding window */
    uint32_t rpm_ts_buf[ROTARY_ENCODER_RPM_WINDOW_SIZE]; /**< Timestamp ring   */
    uint8_t  rpm_head;                    /**< Next write index                 */
    uint8_t  rpm_count;                   /**< Valid entries in ring            */

    /* Button FSM — runs entirely in process(), no ISR involvement */
    btn_fsm_state_t    btn_fsm;
    uint32_t           btn_press_ts_ms;    /**< Timestamp of last confirmed PRESS  */
    uint32_t           btn_last_edge_ms;   /**< Timestamp of last debounced edge   */
    bool               btn_last_pin_state; /**< Pin level sampled on previous call */
    rotary_btn_event_t btn_pending_evt;    /**< Unread event (polling API)         */
} rotary_encoder_instance_t;

/* ===========================================================================
 * Private data
 * =========================================================================== */

static rotary_encoder_instance_t s_inst[ROTARY_ENCODER_MAX_INSTANCES];
static bool                      s_pool_initialized = false;

/* ===========================================================================
 * Private helpers
 * =========================================================================== */

/**
 * @brief Return true when handle is in range and the slot is active.
 */
static bool is_valid_handle(rotary_encoder_handle_t h)
{
    return ((h < (rotary_encoder_handle_t)ROTARY_ENCODER_MAX_INSTANCES) &&
            (s_inst[h].active));
}

/**
 * @brief Clamp a signed 32-bit value to [lo, hi].
 */
static int32_t clamp_i32(int32_t v, int32_t lo, int32_t hi)
{
    int32_t result = v;

    if (result < lo)
    {
        result = lo;
    }
    else if (result > hi)
    {
        result = hi;
    }
    else
    {
        /* already within bounds */
    }

    return result;
}

/**
 * @brief Elapsed milliseconds, safe for UINT32 wrap-around.
 */
static uint32_t elapsed_ms(uint32_t t_start, uint32_t t_end)
{
    return (t_end - t_start);   /* unsigned subtraction wraps correctly */
}

/**
 * @brief Select the decode table matching the instance step mode.
 */
static const int8_t *select_quad_table(const rotary_encoder_instance_t *inst)
{
    const int8_t *tbl = NULL;

    if (inst->cfg.step_mode == ROTARY_STEP_HALF)
    {
        tbl = s_half_step_table;
    }
    else
    {
        tbl = s_full_step_table;
    }

    return tbl;
}

/**
 * @brief Append a pulse timestamp to the RPM ring buffer.
 *
 * Called from ISR — no locking needed (single writer).
 */
static void rpm_push(rotary_encoder_instance_t *inst, uint32_t ts_ms)
{
    inst->rpm_ts_buf[inst->rpm_head] = ts_ms;
    inst->rpm_head = (uint8_t)((inst->rpm_head + 1U) %
                               (uint8_t)ROTARY_ENCODER_RPM_WINDOW_SIZE);

    if (inst->rpm_count < (uint8_t)ROTARY_ENCODER_RPM_WINDOW_SIZE)
    {
        inst->rpm_count++;
    }
}

/**
 * @brief Deliver a button event via callback and pending-event slot.
 *
 * Called exclusively from rotary_encoder_process() — task context only.
 * Safe to use blocking RTOS APIs inside on_btn_event callback.
 */
static void btn_deliver(rotary_encoder_instance_t *inst,
                        rotary_btn_event_t          event)
{
    rotary_encoder_handle_t h;

    inst->btn_pending_evt = event;

    if (inst->cfg.on_btn_event != NULL)
    {
        h = (rotary_encoder_handle_t)(inst - &s_inst[0]);
        inst->cfg.on_btn_event(h, event);
    }
}

/**
 * @brief Poll the switch pin, debounce, and drive the button FSM.
 *
 * Called exclusively from rotary_encoder_process().
 * Encapsulates the complete button pipeline for a single instance:
 *   - Edge detection via pin state comparison
 *   - Timestamp-gate software debounce
 *   - FSM transitions: IDLE ↔ PRESSED ↔ LONG_PRESS_DONE
 *   - Event delivery via btn_deliver()
 *
 * @param inst    Pointer to the encoder instance to update.
 * @param now_ms  Current millisecond timestamp (caller-supplied to avoid
 *                redundant fn_get_time_ms() calls within the same process tick).
 */
static void process_button(rotary_encoder_instance_t *inst, uint32_t now_ms)
{
    bool curr_pin_state;
    bool edge_detected;
    bool pin_is_low;
    uint32_t held_ms;

    /* -----------------------------------------------------------------------
     * Step 1 & 2: Poll pin and detect edge by comparing with previous sample.
     * ----------------------------------------------------------------------- */
    curr_pin_state = inst->cfg.fn_read_pin_sw();
    edge_detected  = (curr_pin_state != inst->btn_last_pin_state);

    /* -----------------------------------------------------------------------
     * Step 3 & 4: Debounce + FSM — only on a detected edge.
     * ----------------------------------------------------------------------- */
    if (edge_detected)
    {
        if (elapsed_ms(inst->btn_last_edge_ms, now_ms) >=
            (uint32_t)ROTARY_ENCODER_BTN_DEBOUNCE_MS)
        {
            /* Debounce passed — latch new pin state and process */
            inst->btn_last_pin_state = curr_pin_state;
            inst->btn_last_edge_ms   = now_ms;

            /* Active-low: pin LOW = button pressed */
            pin_is_low = !curr_pin_state;

            switch (inst->btn_fsm)
            {
                case BTN_FSM_IDLE:
                {
                    if (pin_is_low)
                    {
                        inst->btn_fsm         = BTN_FSM_PRESSED;
                        inst->btn_press_ts_ms = now_ms;
                        btn_deliver(inst, ROTARY_BTN_PRESS);
                    }
                    /* Rising edge in IDLE → stale release, ignore */
                    break;
                }

                case BTN_FSM_PRESSED:
                case BTN_FSM_LONG_PRESS_DONE:
                {
                    if (!pin_is_low)
                    {
                        inst->btn_fsm = BTN_FSM_IDLE;
                        btn_deliver(inst, ROTARY_BTN_RELEASE);
                    }
                    /* Falling edge while pressed → bounce, ignore */
                    break;
                }

                default:
                {
                    /* Defensive reset */
                    inst->btn_fsm = BTN_FSM_IDLE;
                    break;
                }
            }
        }
        else
        {
            /*
             * Debounce rejected.
             * Advance the timestamp reference so cascading bounce edges
             * do not permanently block the debounce window.
             * btn_last_pin_state is NOT updated — keep the last stable level.
             */
            inst->btn_last_edge_ms = now_ms;
        }
    }

    /* -----------------------------------------------------------------------
     * Step 5: LONG_PRESS timeout — checked every call, independent of edges.
     * ----------------------------------------------------------------------- */
    if (inst->btn_fsm == BTN_FSM_PRESSED)
    {
        held_ms = elapsed_ms(inst->btn_press_ts_ms, now_ms);

        if (held_ms >= (uint32_t)ROTARY_ENCODER_BTN_LONGPRESS_MS)
        {
            inst->btn_fsm = BTN_FSM_LONG_PRESS_DONE;
            btn_deliver(inst, ROTARY_BTN_LONG_PRESS);
        }
    }
}

/**
 * @brief Core quadrature decode — shared by pin_a and pin_b ISR paths.
 *
 * Reads both A and B through their respective fn_read_pin callbacks,
 * looks up the direction, updates count and RPM buffer, fires on_rotation.
 */
static void decode_quadrature(rotary_encoder_instance_t *inst)
{
    uint8_t         a;
    uint8_t         b;
    uint8_t         new_ab;
    uint8_t         tbl_idx;
    int8_t          dir_raw;
    int32_t         new_count;
    uint32_t        now_ms;
    const int8_t   *tbl    = NULL;
    rotary_encoder_handle_t h;

    /* Sample both channels at the same logical instant */
    a = inst->cfg.fn_read_pin_a() ? 1U : 0U;
    b = inst->cfg.fn_read_pin_b() ? 1U : 0U;

    new_ab = (uint8_t)((a << 1U) | b);

    /* Spurious interrupt — state unchanged */
    if (new_ab == inst->ab_state)
    {
        return;
    }

    tbl     = select_quad_table(inst);
    tbl_idx = (uint8_t)((inst->ab_state << 2U) | new_ab);
    dir_raw = tbl[tbl_idx];

    /* Always advance state to stay in sync, even on invalid transitions */
    inst->ab_state = new_ab;

    if (dir_raw == 0)
    {
        /* Invalid / noisy transition — do not count */
        return;
    }

    /* Update count and direction */
    if (dir_raw > 0)
    {
        inst->direction = ROTARY_DIR_CLOCKWISE;
        new_count       = inst->count + inst->cfg.count_step;
    }
    else
    {
        inst->direction = ROTARY_DIR_COUNTER_CW;
        new_count       = inst->count - inst->cfg.count_step;
    }

    inst->count = clamp_i32(new_count, inst->cfg.count_min, inst->cfg.count_max);

    /* Push timestamp into RPM window */
    now_ms = inst->cfg.fn_get_time_ms();
    rpm_push(inst, now_ms);

    /* Fire application rotation callback */
    if (inst->cfg.on_rotation != NULL)
    {
        h = (rotary_encoder_handle_t)(inst - &s_inst[0]);
        inst->cfg.on_rotation(h, inst->direction, inst->count);
    }
}

/* ===========================================================================
 * Public API — lifecycle
 * =========================================================================== */

/**
 * @brief Initialise a new encoder instance from a configuration struct.
 *
 * The driver performs a deep copy of *config; the caller may free or reuse
 * the original after this function returns.
 *
 * @param config      Fully populated configuration (non-NULL).
 * @param handle_out  Receives the instance handle on success (non-NULL).
 * @return            ROTARY_OK, or an error code on failure.
 */
rotary_status_t rotary_encoder_init(const rotary_encoder_config_t *config,
                                    rotary_encoder_handle_t       *handle_out)
{
    uint8_t  slot;
    uint8_t  a;
    uint8_t  b;
    uint32_t now_ms;

    if ((config == NULL) || (handle_out == NULL))
    {
        return ROTARY_ERR_NULL_PTR;
    }

    /* Validate required platform callbacks */
    if ((config->fn_read_pin_a     == NULL) ||
        (config->fn_read_pin_b     == NULL) ||
        (config->fn_get_time_ms    == NULL) ||
        (config->fn_enter_critical == NULL) ||
        (config->fn_exit_critical  == NULL))
    {
        return ROTARY_ERR_NULL_PTR;
    }

    /* Validate switch config consistency */
    if (config->has_switch && (config->fn_read_pin_sw == NULL))
    {
        return ROTARY_ERR_NULL_PTR;
    }

    if (config->pulses_per_rev == 0U)
    {
        return ROTARY_ERR_PARAM;
    }

    /* One-time pool initialisation */
    if (!s_pool_initialized)
    {
        (void)memset(s_inst, 0, sizeof(s_inst));
        s_pool_initialized = true;
    }

    /* Find a free slot */
    slot = (uint8_t)ROTARY_ENCODER_MAX_INSTANCES;
    for (uint8_t i = 0U; i < (uint8_t)ROTARY_ENCODER_MAX_INSTANCES; i++)
    {
        if (!s_inst[i].active)
        {
            slot = i;
            break;
        }
    }

    if (slot == (uint8_t)ROTARY_ENCODER_MAX_INSTANCES)
    {
        return ROTARY_ERR_NO_SLOT;
    }

    /* Initialise slot */
    (void)memset(&s_inst[slot], 0, sizeof(rotary_encoder_instance_t));
    s_inst[slot].cfg    = *config;
    s_inst[slot].active = true;

    /* Guard against zero step */
    if (s_inst[slot].cfg.count_step == 0)
    {
        s_inst[slot].cfg.count_step = 1;
    }

    /* Seed quadrature FSM with live pin levels */
    a = s_inst[slot].cfg.fn_read_pin_a() ? 1U : 0U;
    b = s_inst[slot].cfg.fn_read_pin_b() ? 1U : 0U;
    s_inst[slot].ab_state = (uint8_t)((a << 1U) | b);

    /* Initialise timestamps */
    now_ms = s_inst[slot].cfg.fn_get_time_ms();
    s_inst[slot].btn_last_edge_ms  = now_ms;
    s_inst[slot].btn_press_ts_ms   = now_ms;

    /* Seed button pin state so the first process() call has a valid baseline */
    if (s_inst[slot].cfg.has_switch)
    {
        s_inst[slot].btn_last_pin_state = s_inst[slot].cfg.fn_read_pin_sw();
    }

    *handle_out = (rotary_encoder_handle_t)slot;
    return ROTARY_OK;
}

/**
 * @brief Release an encoder instance.
 *
 * Disable GPIO interrupts for this encoder before calling this function.
 *
 * @param handle  Valid encoder handle.
 * @return        ROTARY_OK on success.
 */
rotary_status_t rotary_encoder_deinit(rotary_encoder_handle_t handle)
{
    if (!is_valid_handle(handle))
    {
        return ROTARY_ERR_INVALID;
    }

    (void)memset(&s_inst[handle], 0, sizeof(rotary_encoder_instance_t));
    return ROTARY_OK;
}

/* ===========================================================================
 * Public API — ISR entry points
 * =========================================================================== */

/**
 * @brief GPIO ISR entry — channel A, both edges.
 *
 * Call from your platform interrupt handler:
 *
 *   STM32 example:
 *     void HAL_GPIO_EXTI_Callback(uint16_t pin)
 *     {
 *         if (pin == ENC_A_PIN) { rotary_encoder_isr_pin_a(g_enc); }
 *     }
 *
 * @param handle  Target encoder handle.
 */
void rotary_encoder_isr_pin_a(rotary_encoder_handle_t handle)
{
    if (is_valid_handle(handle))
    {
        decode_quadrature(&s_inst[handle]);
    }
}

/**
 * @brief GPIO ISR entry — channel B, both edges.
 *
 * @param handle  Target encoder handle.
 */
void rotary_encoder_isr_pin_b(rotary_encoder_handle_t handle)
{
    if (is_valid_handle(handle))
    {
        decode_quadrature(&s_inst[handle]);
    }
}

/* ===========================================================================
 * Public API — periodic task
 * =========================================================================== */

/**
 * @brief Periodic processing — call from main loop or task (≤ 10 ms interval).
 *
 * Delegates the complete button pipeline to process_button().
 *
 * Call interval constraint:
 *   The polling period must be short enough to detect the fastest expected
 *   button press.  ≤ 10 ms is recommended; ≤ 5 ms for fast-click use cases.
 *
 * @param handle  Encoder handle.
 */
void rotary_encoder_process(rotary_encoder_handle_t handle)
{
    uint32_t now_ms;

    if (!is_valid_handle(handle))
    {
        return;
    }

    if (!s_inst[handle].cfg.has_switch)
    {
        return;
    }

    now_ms = s_inst[handle].cfg.fn_get_time_ms();
    process_button(&s_inst[handle], now_ms);
}

/* ===========================================================================
 * Public API — data accessors
 * =========================================================================== */

/**
 * @brief Read the current pulse count (protected by critical section).
 */
rotary_status_t rotary_encoder_get_count(rotary_encoder_handle_t  handle,
                                         int32_t                 *count_out)
{
    if (count_out == NULL)
    {
        return ROTARY_ERR_NULL_PTR;
    }

    if (!is_valid_handle(handle))
    {
        return ROTARY_ERR_INVALID;
    }

    s_inst[handle].cfg.fn_enter_critical();
    *count_out = s_inst[handle].count;
    s_inst[handle].cfg.fn_exit_critical();

    return ROTARY_OK;
}

/**
 * @brief Set the pulse count to an arbitrary value (clamped to [min, max]).
 */
rotary_status_t rotary_encoder_set_count(rotary_encoder_handle_t handle,
                                         int32_t                 count)
{
    if (!is_valid_handle(handle))
    {
        return ROTARY_ERR_INVALID;
    }

    s_inst[handle].cfg.fn_enter_critical();
    s_inst[handle].count = clamp_i32(count,
                                      s_inst[handle].cfg.count_min,
                                      s_inst[handle].cfg.count_max);
    s_inst[handle].cfg.fn_exit_critical();

    return ROTARY_OK;
}

/**
 * @brief Reset the pulse count to zero.
 */
rotary_status_t rotary_encoder_reset_count(rotary_encoder_handle_t handle)
{
    return rotary_encoder_set_count(handle, 0);
}

/**
 * @brief Read the last detected rotation direction.
 */
rotary_status_t rotary_encoder_get_direction(rotary_encoder_handle_t  handle,
                                             rotary_direction_t      *dir_out)
{
    if (dir_out == NULL)
    {
        return ROTARY_ERR_NULL_PTR;
    }

    if (!is_valid_handle(handle))
    {
        return ROTARY_ERR_INVALID;
    }

    s_inst[handle].cfg.fn_enter_critical();
    *dir_out = s_inst[handle].direction;
    s_inst[handle].cfg.fn_exit_critical();

    return ROTARY_OK;
}

/**
 * @brief Compute angular position in degrees [0.0 .. 360.0).
 *
 * Uses count modulo pulses_per_rev, normalised to handle negative (CCW) counts.
 */
rotary_status_t rotary_encoder_get_position_deg(rotary_encoder_handle_t  handle,
                                                float                   *deg_out)
{
    int32_t count;
    int32_t ppr;
    int32_t pos;

    if (deg_out == NULL)
    {
        return ROTARY_ERR_NULL_PTR;
    }

    if (!is_valid_handle(handle))
    {
        return ROTARY_ERR_INVALID;
    }

    s_inst[handle].cfg.fn_enter_critical();
    count = s_inst[handle].count;
    s_inst[handle].cfg.fn_exit_critical();

    ppr = (int32_t)s_inst[handle].cfg.pulses_per_rev;
    pos = count % ppr;

    if (pos < 0)
    {
        pos += ppr;   /* Normalise C's signed modulo to [0, ppr) */
    }

    *deg_out = (float)pos * (RE_DEG_PER_REV_F / (float)ppr);
    return ROTARY_OK;
}

/**
 * @brief Compute angular position in radians [0.0 .. 2π).
 */
rotary_status_t rotary_encoder_get_position_rad(rotary_encoder_handle_t  handle,
                                                float                   *rad_out)
{
    float           deg    = 0.0f;
    rotary_status_t status;

    if (rad_out == NULL)
    {
        return ROTARY_ERR_NULL_PTR;
    }

    status = rotary_encoder_get_position_deg(handle, &deg);

    if (status == ROTARY_OK)
    {
        *rad_out = deg * (RE_PI_F / 180.0f);
    }

    return status;
}

/**
 * @brief Calculate shaft speed in RPM from the sliding-window pulse buffer.
 *
 * Formula:
 *   RPM = ((N-1) × 60000) / (elapsed_ms × ppr)
 *
 * where N  = number of buffered samples,
 *       elapsed_ms = t_newest - t_oldest.
 */
rotary_status_t rotary_encoder_get_rpm(rotary_encoder_handle_t  handle,
                                       float                   *rpm_out)
{
    uint8_t  filled;
    uint8_t  oldest_idx;
    uint8_t  newest_idx;
    uint32_t t_oldest;
    uint32_t t_newest;
    uint32_t elapsed;
    uint32_t ppr;

    if (rpm_out == NULL)
    {
        return ROTARY_ERR_NULL_PTR;
    }

    if (!is_valid_handle(handle))
    {
        return ROTARY_ERR_INVALID;
    }

    s_inst[handle].cfg.fn_enter_critical();
    filled = s_inst[handle].rpm_count;

    if (filled < 2U)
    {
        s_inst[handle].cfg.fn_exit_critical();
        *rpm_out = 0.0f;
        return ROTARY_OK;
    }

    /*
     * The ring buffer head always points to the NEXT write slot (oldest data).
     * newest entry = (head + filled - 1) % WINDOW_SIZE
     */
    oldest_idx = s_inst[handle].rpm_head;
    newest_idx = (uint8_t)((oldest_idx + filled - 1U) %
                           (uint8_t)ROTARY_ENCODER_RPM_WINDOW_SIZE);

    t_oldest = s_inst[handle].rpm_ts_buf[oldest_idx];
    t_newest = s_inst[handle].rpm_ts_buf[newest_idx];
    ppr      = (uint32_t)s_inst[handle].cfg.pulses_per_rev;

    s_inst[handle].cfg.fn_exit_critical();

    elapsed = elapsed_ms(t_oldest, t_newest);

    if (elapsed == 0U)
    {
        *rpm_out = 0.0f;
        return ROTARY_OK;
    }

    *rpm_out = ((float)(filled - 1U) * RE_MS_PER_MIN_F) /
               ((float)elapsed * (float)ppr);

    return ROTARY_OK;
}

/**
 * @brief Read and consume the pending button event (polling API).
 *
 * Clears the stored event to ROTARY_BTN_NONE after reading.
 * Only the most recent event is retained; use the callback for lossless capture.
 *
 * @param handle     Encoder handle.
 * @param event_out  Receives the pending event.
 * @return           ROTARY_OK on success.
 */
rotary_status_t rotary_encoder_get_btn_event(rotary_encoder_handle_t  handle,
                                             rotary_btn_event_t      *event_out)
{
    if (event_out == NULL)
    {
        return ROTARY_ERR_NULL_PTR;
    }

    if (!is_valid_handle(handle))
    {
        return ROTARY_ERR_INVALID;
    }

    s_inst[handle].cfg.fn_enter_critical();
    *event_out = s_inst[handle].btn_pending_evt;
    s_inst[handle].btn_pending_evt = ROTARY_BTN_NONE;
    s_inst[handle].cfg.fn_exit_critical();

    return ROTARY_OK;
}
