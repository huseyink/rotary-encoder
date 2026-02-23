# rotary_encoder

Platform-independent C driver for mechanical rotary encoders with integrated push-button support.

---

## Features

- **FULL_STEP and HALF_STEP** quadrature decode via lookup table
- **Angular position** calculation in degrees `[0.0 .. 360.0)` and radians `[0.0 .. 2π)`
- **RPM calculation** via sliding-window pulse timestamp averaging
- **Button FSM** — PRESS / RELEASE / LONG_PRESS with software debounce, fully polled (no ISR required)
- **Callback + polling** dual API for both rotation and button events
- **Multi-instance** support via static pool — no heap allocation
- **Platform abstraction** through function pointers in the config struct — no separate HAL file
- **Unit-testable** — inject mock callbacks without any hardware

---

## File Structure

```
rotary_encoder.h              — Public API and configuration
rotary_encoder.c              — Driver implementation
platform/
  rotary_encoder_stm32.h     — STM32 platform binding declarations
  rotary_encoder_stm32.c     — STM32 platform binding implementations
```

---

## How It Works

### Quadrature Decoding

The encoder outputs two square waves (A and B) that are 90° out of phase. Direction is determined by which channel leads the other.

```
Clockwise (A leads B):
    A: _____|‾‾‾|_____|‾‾‾|_____
    B: ___|‾‾‾|_____|‾‾‾|_______

Counter-Clockwise (B leads A):
    A: ___|‾‾‾|_____|‾‾‾|_______
    B: _____|‾‾‾|_____|‾‾‾|_____
```

A 2-bit state `(A << 1) | B` is formed on each ISR call. A lookup table maps `(prev_state << 2) | curr_state` to `+1` (CW), `-1` (CCW), or `0` (invalid/noise).

**FULL_STEP** counts only at the detent endpoint (state `00`). One count per physical click.  
**HALF_STEP** counts on every valid quadrature transition. Four counts per physical click.

### `pulses_per_rev` Configuration

| Mode        | Formula           | EC11 (20 detent) |
|-------------|-------------------|------------------|
| `FULL_STEP` | `PPR`             | `20`             |
| `HALF_STEP` | `PPR × 4`         | `80`             |

`PPR` is the number of physical detents (clicks) per revolution, found on the encoder datasheet.

### Button Handling

The button is handled entirely by polling inside `rotary_encoder_process()`. No EXTI interrupt is required for the switch pin.

```
IDLE ──[falling edge + debounce]──► PRESSED  → ROTARY_BTN_PRESS
PRESSED ──[rising edge + debounce]──► IDLE   → ROTARY_BTN_RELEASE
PRESSED ──[held ≥ LONGPRESS_MS]──► LONG_PRESS_DONE → ROTARY_BTN_LONG_PRESS
LONG_PRESS_DONE ──[rising edge]──► IDLE      → ROTARY_BTN_RELEASE
```

---

## Platform Porting

No HAL header to implement. Fill six function pointers in `rotary_encoder_config_t`:

| Field | Signature | Description |
|---|---|---|
| `fn_read_pin_a` | `bool fn(void)` | Read channel A GPIO — `true` = HIGH |
| `fn_read_pin_b` | `bool fn(void)` | Read channel B GPIO — `true` = HIGH |
| `fn_read_pin_sw` | `bool fn(void)` | Read switch GPIO — `false` = pressed (active-low) |
| `fn_get_time_ms` | `uint32_t fn(void)` | Monotonic millisecond counter |
| `fn_enter_critical` | `void fn(void)` | Disable interrupts / lock mutex |
| `fn_exit_critical` | `void fn(void)` | Re-enable interrupts / unlock mutex |

Typical implementations:

```c
/* STM32 bare-metal */
bool     read_pin_a(void)      { return HAL_GPIO_ReadPin(ENC_A_GPIO_Port, ENC_A_Pin) == GPIO_PIN_SET; }
uint32_t get_time_ms(void)     { return HAL_GetTick(); }
void     enter_critical(void)  { __disable_irq(); }
void     exit_critical(void)   { __enable_irq(); }

/* FreeRTOS critical section */
void enter_critical(void)  { taskENTER_CRITICAL(); }
void exit_critical(void)   { taskEXIT_CRITICAL(); }

/* ESP32 */
uint32_t get_time_ms(void) { return (uint32_t)(esp_timer_get_time() / 1000ULL); }

```

---

## Quick Start

### 1. Define platform callbacks

```c
#include "rotary_encoder.h"
#include "platform/rotary_encoder_stm32.h"  /* or your own implementations */
```

### 2. Configure and initialise

```c
static rotary_encoder_handle_t g_enc = ROTARY_ENCODER_INVALID_HANDLE;

void app_encoder_init(void)
{
    rotary_encoder_config_t cfg = {0};

    /* Platform callbacks */
    cfg.fn_read_pin_a     = enc_read_pin_a;
    cfg.fn_read_pin_b     = enc_read_pin_b;
    cfg.fn_read_pin_sw    = enc_read_pin_sw;
    cfg.fn_get_time_ms    = enc_get_time_ms;
    cfg.fn_enter_critical = enc_enter_critical;
    cfg.fn_exit_critical  = enc_exit_critical;

    /* Encoder parameters */
    cfg.step_mode      = ROTARY_STEP_FULL;
    cfg.pulses_per_rev = 20U;       /* EC11: 20 detents per revolution */
    cfg.count_min      = INT32_MIN;
    cfg.count_max      = INT32_MAX;
    cfg.count_step     = 1;
    cfg.has_switch     = true;

    /* Event callbacks (NULL = use polling API instead) */
    cfg.on_rotation    = on_encoder_rotation;
    cfg.on_btn_event   = on_encoder_button;

    rotary_encoder_init(&cfg, &g_enc);
}
```

### 3. Wire ISR entry points (A and B channels only)

```c
/* stm32xxx_it.c */
extern rotary_encoder_handle_t g_enc;

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == ENC_A_Pin) { rotary_encoder_isr_pin_a(g_enc); }
    if (GPIO_Pin == ENC_B_Pin) { rotary_encoder_isr_pin_b(g_enc); }
    /* No ISR call needed for the switch pin */
}
```

> **Note:** Configure ENC_A and ENC_B as `GPIO_EXTI` with **both rising and falling edges**.  
> Configure ENC_SW as plain `GPIO_Input` with Pull-Up — no EXTI required.

### 4. Call `process()` from the main loop

```c
void app_main_loop(void)
{
    while (1)
    {
        rotary_encoder_process(g_enc);   /* ≤ 10 ms interval recommended */

        /* ... other tasks ... */
    }
}
```

### 5. Read data (callback or polling)

**Callback style:**
```c
void on_encoder_rotation(rotary_encoder_handle_t h, rotary_direction_t dir, int32_t count)
{
    /* Called from ISR — keep short */
}

void on_encoder_button(rotary_encoder_handle_t h, rotary_btn_event_t event)
{
    /* Called from rotary_encoder_process() — task context, RTOS APIs safe */
    if (event == ROTARY_BTN_LONG_PRESS) { /* ... */ }
}
```

**Polling style:**
```c
int32_t            count = 0;
float              deg   = 0.0f;
float              rpm   = 0.0f;
rotary_btn_event_t evt   = ROTARY_BTN_NONE;

rotary_encoder_get_count(g_enc, &count);
rotary_encoder_get_position_deg(g_enc, &deg);
rotary_encoder_get_rpm(g_enc, &rpm);
rotary_encoder_get_btn_event(g_enc, &evt);   /* clears after read */
```

---

## API Reference

### Lifecycle

| Function | Description |
|---|---|
| `rotary_encoder_init(config, handle_out)` | Initialise instance, seed FSM from live pin state |
| `rotary_encoder_deinit(handle)` | Release instance slot |

### ISR Entry Points

| Function | Description |
|---|---|
| `rotary_encoder_isr_pin_a(handle)` | Call from GPIO ISR — channel A, both edges |
| `rotary_encoder_isr_pin_b(handle)` | Call from GPIO ISR — channel B, both edges |

### Periodic Task

| Function | Description |
|---|---|
| `rotary_encoder_process(handle)` | Poll button, run debounce FSM, detect LONG_PRESS |

### Data Accessors

| Function | Returns |
|---|---|
| `rotary_encoder_get_count(handle, &count)` | Absolute pulse accumulator |
| `rotary_encoder_set_count(handle, count)` | Set counter (clamped to min/max) |
| `rotary_encoder_reset_count(handle)` | Set counter to zero |
| `rotary_encoder_get_direction(handle, &dir)` | Last detected direction |
| `rotary_encoder_get_position_deg(handle, &deg)` | Angular position `[0.0 .. 360.0)` degrees |
| `rotary_encoder_get_position_rad(handle, &rad)` | Angular position `[0.0 .. 2π)` radians |
| `rotary_encoder_get_rpm(handle, &rpm)` | Shaft speed in RPM |
| `rotary_encoder_get_btn_event(handle, &event)` | Pending button event (clears after read) |

### Return Codes

| Code | Value | Meaning |
|---|---|---|
| `ROTARY_OK` | `0` | Success |
| `ROTARY_ERR_NULL_PTR` | `-1` | Required pointer is NULL |
| `ROTARY_ERR_NO_SLOT` | `-2` | Instance pool exhausted |
| `ROTARY_ERR_INVALID` | `-3` | Handle out of range or inactive |
| `ROTARY_ERR_PARAM` | `-4` | Invalid configuration parameter |

---

## Compile-Time Configuration

Override these macros with `-D` flags or in a project config header before including `rotary_encoder.h`:

| Macro | Default | Description |
|---|---|---|
| `ROTARY_ENCODER_MAX_INSTANCES` | `4` | Maximum simultaneous encoder instances |
| `ROTARY_ENCODER_BTN_DEBOUNCE_MS` | `20` | Button debounce window in milliseconds |
| `ROTARY_ENCODER_BTN_LONGPRESS_MS` | `800` | Long-press threshold in milliseconds |
| `ROTARY_ENCODER_RPM_WINDOW_SIZE` | `8` | RPM sliding-window depth (pulse count) |

Example:
```c
#define ROTARY_ENCODER_MAX_INSTANCES   2
#define ROTARY_ENCODER_BTN_LONGPRESS_MS 1000
#include "rotary_encoder.h"
```

---

## Unit Testing

All platform dependencies are injected at runtime. Testing requires no hardware:

```c
/* Simulated pin state */
static bool s_pin_a  = false;
static bool s_pin_b  = false;
static bool s_pin_sw = true;    /* pull-up idle state */
static uint32_t s_time_ms = 0;

static bool     mock_read_pin_a(void)  { return s_pin_a;  }
static bool     mock_read_pin_b(void)  { return s_pin_b;  }
static bool     mock_read_pin_sw(void) { return s_pin_sw; }
static uint32_t mock_get_time(void)    { return s_time_ms; }
static void     mock_enter_crit(void)  { }
static void     mock_exit_crit(void)   { }

/* Simulate a CW quadrature step */
static void sim_cw_step(rotary_encoder_handle_t h)
{
    s_pin_a = true;  s_pin_b = false; rotary_encoder_isr_pin_a(h);
    s_pin_a = true;  s_pin_b = true;  rotary_encoder_isr_pin_b(h);
    s_pin_a = false; s_pin_b = true;  rotary_encoder_isr_pin_a(h);
    s_pin_a = false; s_pin_b = false; rotary_encoder_isr_pin_b(h);
}
```

See `rotary_encoder_example.c` for a complete test suite with assertions.

---

## Design Notes

**No heap allocation** — the instance pool is a static array. `malloc`/`free` are never called.

**No HAL header to port** — platform bindings live entirely in `rotary_encoder_config_t` function pointers. Adding a new platform = writing 4–6 small functions, no header changes.

**Button requires no ISR** — `rotary_encoder_isr_pin_sw()` does not exist. The switch pin is sampled by `rotary_encoder_process()` on every call. Configure the switch GPIO as a plain input with pull-up.

**ISR safety** — shared state between ISR (quadrature counter, RPM buffer) and task context (data accessors) is protected by `fn_enter_critical` / `fn_exit_critical`.

**UINT32 timestamp wrap** — elapsed time is computed via unsigned subtraction, which wraps correctly at `UINT32_MAX` (~49.7 days of `HAL_GetTick()`).

**MISRA C** — no dynamic allocation, explicit casts throughout, no unreachable code, all switch statements have a `default` case.

---

## License

MIT
