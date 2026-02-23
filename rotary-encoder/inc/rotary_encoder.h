/**
 * @file    rotary_encoder.h
 * @brief   Platform-independent ISR-based Mechanical Rotary Encoder Driver
 * @version 6.0.0
 *
 * Platform abstraction is achieved entirely through function pointers
 * embedded in rotary_encoder_config_t.  No separate HAL header or
 * translation unit is required.
 *
 * Porting to a new platform = filling the function pointers:
 *   fn_read_pin_a      — read channel A GPIO level
 *   fn_read_pin_b      — read channel B GPIO level
 *   fn_read_pin_sw     — read switch GPIO level  (ignored when has_switch=false)
 *   fn_get_time_ms     — millisecond timestamp source
 *   fn_enter_critical  — disable interrupts / lock mutex
 *   fn_exit_critical   — re-enable interrupts / unlock mutex
 *
 * Features:
 *   - FULL_STEP and HALF_STEP quadrature decode tables
 *   - Angular position calculation (degrees and radians)
 *   - RPM calculation via sliding-window pulse timestamps
 *   - Button FSM: PRESS / RELEASE / LONG_PRESS with software debounce
 *   - Button handled entirely by polling in rotary_encoder_process()
 *   - No ISR required for button — rotary_encoder_isr_pin_sw() removed
 *   - Multi-instance support (static allocation, no heap)
 *   - Unit-testable: inject mock callbacks without any hardware
 *
 * Naming convention : snake_case  (types carry _t suffix)
 * Code format       : BSD Allman  (braces on next line, all blocks mandatory)
 * MISRA C           : No dynamic allocation, explicit casts, no unreachable code
 */

#ifndef ROTARY_ENCODER_H
#define ROTARY_ENCODER_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>

/* ===========================================================================
 * Compile-time tunables  (override via -D compiler flag or config header)
 * =========================================================================== */

/** Maximum simultaneous encoder instances. */
#ifndef ROTARY_ENCODER_MAX_INSTANCES
    #define ROTARY_ENCODER_MAX_INSTANCES    (4U)
#endif

/**
 * Button debounce window [ms].
 * Any edge arriving sooner than this after the previous confirmed edge
 * is treated as contact bounce and discarded.
 */
#ifndef ROTARY_ENCODER_BTN_DEBOUNCE_MS
    #define ROTARY_ENCODER_BTN_DEBOUNCE_MS  (20U)
#endif

/**
 * Long-press threshold [ms].
 * A press held longer than this value causes a ROTARY_BTN_LONG_PRESS event.
 * Detection runs inside rotary_encoder_process() — call it regularly.
 */
#ifndef ROTARY_ENCODER_BTN_LONGPRESS_MS
    #define ROTARY_ENCODER_BTN_LONGPRESS_MS (800U)
#endif

/**
 * RPM sliding-window depth (number of pulse timestamps retained).
 * Larger values → smoother RPM reading, more RAM per instance.
 * Minimum useful value: 2.
 */
#ifndef ROTARY_ENCODER_RPM_WINDOW_SIZE
    #define ROTARY_ENCODER_RPM_WINDOW_SIZE  (8U)
#endif

/** Returned by rotary_encoder_init() on failure; never a valid handle. */
#define ROTARY_ENCODER_INVALID_HANDLE       (0xFFU)

/* ===========================================================================
 * Enumerations
 * =========================================================================== */

/** Opaque per-instance handle (index into internal pool). */
typedef uint8_t rotary_encoder_handle_t;

/** Quadrature decode resolution. */
typedef enum
{
    ROTARY_STEP_FULL = 0, /**< 1 count per detent  — standard mechanical ENC */
    ROTARY_STEP_HALF = 1  /**< 2 counts per detent — higher resolution        */
} rotary_step_mode_t;

/** Shaft rotation direction. */
typedef enum
{
    ROTARY_DIR_NONE       = 0, /**< No movement detected yet   */
    ROTARY_DIR_CLOCKWISE  = 1, /**< CW  — counter increments   */
    ROTARY_DIR_COUNTER_CW = 2  /**< CCW — counter decrements   */
} rotary_direction_t;

/** Button event codes. */
typedef enum
{
    ROTARY_BTN_NONE       = 0, /**< No pending event                          */
    ROTARY_BTN_PRESS      = 1, /**< Falling edge confirmed after debounce     */
    ROTARY_BTN_RELEASE    = 2, /**< Rising  edge confirmed after debounce     */
    ROTARY_BTN_LONG_PRESS = 3  /**< Button held ≥ ROTARY_ENCODER_BTN_LONGPRESS_MS */
} rotary_btn_event_t;

/** Function return codes. */
typedef enum
{
    ROTARY_OK           =  0, /**< Success                           */
    ROTARY_ERR_NULL_PTR = -1, /**< Required pointer argument is NULL */
    ROTARY_ERR_NO_SLOT  = -2, /**< Instance pool exhausted           */
    ROTARY_ERR_INVALID  = -3, /**< Handle out of range or inactive   */
    ROTARY_ERR_PARAM    = -4  /**< Invalid configuration parameter   */
} rotary_status_t;

/* ===========================================================================
 * Platform callback signatures
 * =========================================================================== */

/**
 * GPIO pin read callback.
 *
 * The driver calls this to sample a single digital input.
 * Implement one function per pin, or one shared function with a
 * user_data context pointer — both patterns are shown in the example.
 *
 * @return true  → logic HIGH
 *         false → logic LOW
 */
typedef bool (*rotary_fn_read_pin_t)(void);

/**
 * Millisecond timestamp callback.
 *
 * Must return a monotonically increasing value with at least 1 ms resolution.
 * Wrapping at UINT32_MAX (~49.7 days) is handled inside the driver.
 *
 * Typical implementations:
 *   STM32  : return HAL_GetTick();
 *   ESP32  : return (uint32_t)(esp_timer_get_time() / 1000ULL);
 *   POSIX  : struct timespec ts; clock_gettime(...); return ms from ts;
 *
 * @return Milliseconds since some fixed epoch.
 */
typedef uint32_t (*rotary_fn_get_time_ms_t)(void);

/**
 * Critical section enter callback.
 *
 * Called from non-ISR context before reading shared state.
 * Must prevent ISR preemption of the protected region.
 *
 * Typical implementations:
 *   Bare metal  : __disable_irq();
 *   FreeRTOS    : taskENTER_CRITICAL();
 *   POSIX       : pthread_mutex_lock(&enc_mutex);
 */
typedef void (*rotary_fn_enter_critical_t)(void);

/**
 * Critical section exit callback.
 *
 * Paired with fn_enter_critical.
 *
 * Typical implementations:
 *   Bare metal  : __enable_irq();
 *   FreeRTOS    : taskEXIT_CRITICAL();
 *   POSIX       : pthread_mutex_unlock(&enc_mutex);
 */
typedef void (*rotary_fn_exit_critical_t)(void);

/* ===========================================================================
 * Application event callback signatures
 * =========================================================================== */

/**
 * Rotation event callback — fired from ISR context on every valid pulse.
 *
 * Keep this function extremely short.  Do not call blocking APIs.
 * Recommended pattern: set a flag or push to an RTOS queue.
 *
 * @param handle  Source encoder handle
 * @param dir     Detected direction for this pulse
 * @param count   Updated absolute pulse count after this pulse
 */
typedef void (*rotary_on_rotation_t)(rotary_encoder_handle_t handle,
                                     rotary_direction_t       dir,
                                     int32_t                  count);

/**
 * Button event callback.
 *
 * PRESS and RELEASE are fired from ISR context.
 * LONG_PRESS is fired from rotary_encoder_process() (non-ISR).
 *
 * @param handle  Source encoder handle
 * @param event   The button event that occurred
 */
typedef void (*rotary_on_btn_event_t)(rotary_encoder_handle_t handle,
                                      rotary_btn_event_t      event);

/* ===========================================================================
 * Configuration structure
 * =========================================================================== */

/**
 * Complete encoder instance configuration.
 *
 * All pointer fields marked REQUIRED must be non-NULL.
 * Fields marked OPTIONAL may be NULL (feature disabled or polling used).
 *
 * Fill this struct and pass it to rotary_encoder_init().
 * The driver copies the entire struct; the original may be stack-allocated.
 */
typedef struct
{
    /* -------------------------------------------------------------------
     * Platform callbacks — GPIO reads  [REQUIRED]
     * ------------------------------------------------------------------- */

    /**
     * Read channel A pin state.
     * Wire to the GPIO connected to the encoder's A output.
     * Must return true when the pin is HIGH.
     */
    rotary_fn_read_pin_t fn_read_pin_a;

    /**
     * Read channel B pin state.
     * Wire to the GPIO connected to the encoder's B output.
     */
    rotary_fn_read_pin_t fn_read_pin_b;

    /**
     * Read switch/button pin state.
     * Active-low convention: return false (LOW) when button is pressed.
     * Set to NULL and has_switch to false when no switch is wired.
     *
     * [OPTIONAL — NULL allowed when has_switch == false]
     */
    rotary_fn_read_pin_t fn_read_pin_sw;

    /* -------------------------------------------------------------------
     * Platform callbacks — time and concurrency  [REQUIRED]
     * ------------------------------------------------------------------- */

    /** Millisecond timestamp source.  [REQUIRED] */
    rotary_fn_get_time_ms_t fn_get_time_ms;

    /**
     * Enter critical section (disable ISR preemption).
     * Called from non-ISR context only.  [REQUIRED]
     */
    rotary_fn_enter_critical_t fn_enter_critical;

    /**
     * Exit critical section.  [REQUIRED]
     */
    rotary_fn_exit_critical_t fn_exit_critical;

    /* -------------------------------------------------------------------
     * Encoder parameters
     * ------------------------------------------------------------------- */

    /** Quadrature decode resolution. */
    rotary_step_mode_t step_mode;

    /**
     * Pulses per revolution (electrical pulses, not mechanical detents).
     * Used for position and RPM calculations.  Must be > 0.
     */
    uint16_t pulses_per_rev;

    /** Counter lower bound.  Use INT32_MIN for unlimited. */
    int32_t count_min;

    /** Counter upper bound.  Use INT32_MAX for unlimited. */
    int32_t count_max;

    /**
     * Counter delta applied per valid quadrature step.
     * Typically 1.  Set to 0 to use the default of 1.
     */
    int32_t count_step;

    /** true = switch pin is wired and fn_read_pin_sw must be non-NULL. */
    bool has_switch;

    /* -------------------------------------------------------------------
     * Application event callbacks  [OPTIONAL — NULL = polling only]
     * ------------------------------------------------------------------- */

    /** Called from ISR on every valid rotation pulse.  NULL = disabled. */
    rotary_on_rotation_t on_rotation;

    /** Called on button events (ISR for PRESS/RELEASE, task for LONG_PRESS). */
    rotary_on_btn_event_t on_btn_event;

} rotary_encoder_config_t;

/* ===========================================================================
 * Public API
 * =========================================================================== */

/* --- Lifecycle ------------------------------------------------------------ */

/**
 * Initialise a new encoder instance.
 *
 * Finds a free instance slot, validates the configuration, seeds the
 * quadrature state machine from the live pin levels, and writes the
 * handle to *handle_out.
 *
 * GPIO interrupt configuration must be done by the caller AFTER this
 * function returns ROTARY_OK.
 *
 * @param config      Non-NULL pointer to a fully populated config struct.
 * @param handle_out  Non-NULL pointer; receives the new instance handle.
 * @return            ROTARY_OK on success, error code otherwise.
 */
rotary_status_t rotary_encoder_init(const rotary_encoder_config_t *config,
                                    rotary_encoder_handle_t       *handle_out);

/**
 * Release an encoder instance and free the slot for re-use.
 *
 * Disable the GPIO interrupts for this encoder BEFORE calling deinit to
 * prevent ISR entry on a released slot.
 *
 * @param handle  Valid encoder handle.
 * @return        ROTARY_OK on success.
 */
rotary_status_t rotary_encoder_deinit(rotary_encoder_handle_t handle);

/* --- ISR entry points ----------------------------------------------------- */

/**
 * Must be called from the GPIO ISR for channel A (both edges).
 *
 * @param handle  Encoder handle.
 */
void rotary_encoder_isr_pin_a(rotary_encoder_handle_t handle);

/**
 * Must be called from the GPIO ISR for channel B (both edges).
 *
 * @param handle  Encoder handle.
 */
void rotary_encoder_isr_pin_b(rotary_encoder_handle_t handle);

/* --- Periodic task -------------------------------------------------------- */

/**
 * Periodic processing — call from the main loop or a low-priority task.
 *
 * Drives the complete button pipeline without any ISR involvement:
 *   1. Reads fn_read_pin_sw() to sample current pin state.
 *   2. Detects edges by comparing against the previously sampled state.
 *   3. Applies debounce window on detected edges.
 *   4. Runs the button FSM.
 *   5. Detects LONG_PRESS by elapsed hold time.
 *
 * Recommended call interval: ≤ 10 ms (must be shorter than the shortest
 * expected button press to guarantee edge detection).
 *
 * @param handle  Encoder handle.
 */
void rotary_encoder_process(rotary_encoder_handle_t handle);

/* --- Data accessors ------------------------------------------------------- */

rotary_status_t rotary_encoder_get_count(rotary_encoder_handle_t  handle,
                                         int32_t                 *count_out);

rotary_status_t rotary_encoder_set_count(rotary_encoder_handle_t handle,
                                         int32_t                 count);

rotary_status_t rotary_encoder_reset_count(rotary_encoder_handle_t handle);

rotary_status_t rotary_encoder_get_direction(rotary_encoder_handle_t  handle,
                                             rotary_direction_t      *dir_out);

/**
 * Angular position in degrees, in the range [0.0 .. 360.0).
 * Derived from: count modulo pulses_per_rev, normalised for CCW (negative) counts.
 */
rotary_status_t rotary_encoder_get_position_deg(rotary_encoder_handle_t  handle,
                                                float                   *deg_out);

/**
 * Angular position in radians, in the range [0.0 .. 2π).
 */
rotary_status_t rotary_encoder_get_position_rad(rotary_encoder_handle_t  handle,
                                                float                   *rad_out);

/**
 * Shaft speed in RPM, calculated from a sliding window of pulse timestamps.
 * Returns 0.0f when fewer than 2 pulses have been recorded since init or reset.
 */
rotary_status_t rotary_encoder_get_rpm(rotary_encoder_handle_t  handle,
                                       float                   *rpm_out);

/**
 * Read and consume the oldest pending button event (polling alternative to callback).
 *
 * After this call the stored event is reset to ROTARY_BTN_NONE.
 * Note: only the most recent event is stored; rapid events may be overwritten.
 *
 * @param handle     Encoder handle.
 * @param event_out  Receives the current event (ROTARY_BTN_NONE if nothing pending).
 */
rotary_status_t rotary_encoder_get_btn_event(rotary_encoder_handle_t  handle,
                                             rotary_btn_event_t      *event_out);

#ifdef __cplusplus
}
#endif

#endif /* ROTARY_ENCODER_H */
