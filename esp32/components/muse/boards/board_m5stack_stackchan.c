/*
 * Copyright (c) Meta Platforms, Inc. and affiliates.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

/*
 * M5Stack Stack-Chan (CoreS3 + Stack-Chan motorized base).
 * Core unit: 320x240 ILI9342C LCD, FT6336U touch, AW88298 speaker, ES7210 dual mic,
 * AXP2101 PMU and AW9523B IO expander (via espressif/m5stack_core_s3 BSP).
 * Stack-Chan base (M5Stack's firmware: https://github.com/m5stack/StackChan, firmware/main/hal/):
 * - Servo power (VM_EN) on pin 0 of the base's PY32L020 IO expander (py32_init()).
 * - 2x Feetech SCS0009 serial bus servos (Yaw ID 1, Pitch ID 2) over UART1 (1 Mbps,
 *   GPIO 6 TX, GPIO 7 RX), with safe pitch limits and runtime stall protection.
 * - 12x WS2812C RGB LEDs (two rows of 6) driven by the base PY32L020 MCU at I2C address 0x6F, powered from the
 *   CoreS3's 5 V bus (body_power_on()).
 * - Three-zone Si12T touch panel on top of the head at I2C address 0x68
 *   (M5Stack's firmware/main/hal/hal_head_touch.cpp and drivers/Si12T):
 *   polled locally by the motion task, a short tap clears an explicit
 *   notification colour and a double tap starts or ends a live call
 *   (calls builds). No touch data leaves the device.
 * The pitch stall protection (pitch_check_stall()) is adapted from M5Stack's
 * firmware/main/hal/hal_servo.cpp at 28b9f0c8; its MIT notice is retained in
 * devices/licenses/StackChan.txt.
 */

#include "bsp/esp-bsp.h"
#include "bsp/touch.h"   /* bsp_touch_new(): esp-bsp.h doesn't include it */
#include "esp_check.h"
#include "esp_lcd_panel_ops.h"
#include "esp_log.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_random.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <math.h>
#include <stdatomic.h>
#include <stdlib.h>
#include <string.h>

#include "muse_board.h"
#include "muse_input.h"   /* muse_input_call_toggle(): a top-panel double tap */
#include "muse_lcd_touch_read.h"
#include "muse_audio.h"
#include "muse_battery_policy.h"   /* MUSE_BATTERY_SHUTDOWN_HYSTERESIS_PCT: the low-battery cut's own check */
#include "muse_mem.h"
#include "muse_mic_ring.h"   /* muse_mic_ring_on(): the mic capturing for a talk press, from the press */
#include "muse_scdiag.h"     /* SCDIAG diagnostic lines (logging only) */
#include "muse_pmu.h"
#include "muse_settings.h"
#include "muse_state.h"
#include "muse_voice.h"   /* muse_voice_stream_audible(): a streamed reply outlives SPEAKING */
#include "muse_wakeword_glue.h"
#include "stackchan_animations/presentation.h"
#include "stackchan_animations/registry.h"
#include "stackchan_animations/wake.h"
#include "stackchan_commands.h"
#include "stackchan_moves.h"

#define TAG "stackchan"

#define PMU_KEY_EVERY 5         /* Stack-Chan shares I2C with LEDs/touch/codecs: poll PMU every 50 ms */
/* A press is reported within this long of its start (muse_board_t.poll_buttons), 250 ms as pairing's settle
 * time was (pairing now orders a press by where the key was last seen up, muse_pmu_poll_key): one latched longer
 * ago, the input task held up meanwhile, is no press made now. A press is reported only while, with its read, its
 * clear and the hold-off update all done, no longer than this has passed since the last complete read began; an
 * edge read later may be older, and counts for no press. */
#define KEY_FRESH_MS 250

/* Servo UART settings (matches M5Stack StackChan hal_servo.cpp: UART1, 1 Mbps, TX=G6, RX=G7) */
#define SCS_UART_NUM           UART_NUM_1
#define SCS_BAUD_RATE          1000000
#define SCS_TX_PIN             GPIO_NUM_6
#define SCS_RX_PIN             GPIO_NUM_7

#define SERVO_ID_YAW           1
#define SERVO_ID_PITCH         2

/*
 * Servo raw position limits (0..1000, ~0.3125 deg/step).
 * M5Stack hal_servo.cpp & docs.m5stack.com/en/StackChan:
 * - Yaw:   defaultZeroPos=460, raw [0, 1000]
 * - Pitch: defaultZeroPos=620, angleLimit=[30, 870] (0.1 deg -> raw [629, 898]);
 *          recommended safe vertical range is 5..85 deg -> raw [636, 892].
 * Keep pitch strictly within [636, 880] so the head never hits the base.
 */
#define YAW_CENTER             460
#define YAW_MIN                200
#define YAW_MAX                720
#define PITCH_CENTER           690
#define PITCH_MIN              636
#define PITCH_MAX              880

/* Idle settles in the center for this many motion loops (40 ms each, ~1.4 s) before it lets go of torque */
#define IDLE_SETTLE_LOOPS      35
#define QUIET_LED_MAX          8    /* quiet-hours LED cap: the dimmest visible step */

/* Feetech SCSCL registers & instructions */
#define SCS_INST_READ          0x02
#define SCS_INST_WRITE         0x03
#define SCSCL_TORQUE_ENABLE    40
#define SCSCL_GOAL_POSITION_L  42
#define SCSCL_PRESENT_POS_L    56
#define SCSCL_FEEDBACK_LEN     15  /* regs 56..70: pos, speed, load, volt, temp, ..., current */

/* Pitch stall protection thresholds (matching M5Stack hal_servo.cpp) */
#define STALL_MIN_TARGET_DELTA_RAW  8
#define STALL_MAX_POS_DELTA_RAW     1
#define STALL_CURRENT_RISE_THRESH   80
#define STALL_LOAD_RISE_THRESH      150
#define STALL_CURRENT_ABS_THRESH    350
#define STALL_LOAD_ABS_THRESH       650
#define STALL_CONFIRM_SAMPLES       2

/* PY32L020 Base IO Expander I2C Address and Registers */
#define PY32_I2C_ADDR          0x6F
#define PY32_REG_VERSION       0x02
#define PY32_REG_GPIO_M_L      0x03
#define PY32_REG_GPIO_M_H      0x04
#define PY32_REG_GPIO_O_L      0x05
#define PY32_REG_GPIO_O_H      0x06
#define PY32_REG_GPIO_PU_L     0x09
#define PY32_REG_GPIO_PU_H     0x0A
#define PY32_REG_GPIO_DRV_L    0x13
#define PY32_REG_GPIO_DRV_H    0x14
#define PY32_REG_LED_CFG       0x24
#define PY32_REG_LED_RAM_START 0x30
#define PY32_LED_COUNT         12
_Static_assert(PY32_LED_COUNT == SC_ANIMATION_LED_COUNT,
               "animation frames must cover every Stack-Chan LED");
#define PY32_BOOT_TIMEOUT_MS   1200
#define PY32_BOOT_RETRY_MS     150

/* Si12T three-zone head touch (M5Stack's Si12T driver): OUTPUT1 holds a
 * two-bit strength per zone. Sensitivity low level 3 is M5Stack's choice. */
#define SI12T_I2C_ADDR         0x68
#define SI12T_REG_SENS_FIRST   0x02   /* five sensitivity registers, 0x02..0x06 */
#define SI12T_SENS_LOW_3       0x33
#define SI12T_REG_CTRL1        0x08
#define SI12T_REG_CTRL2        0x09
#define SI12T_REG_ENABLE_FIRST 0x0A   /* ref/hold/cal registers, 0x0A..0x0F, zero enables */
#define SI12T_REG_OUTPUT1      0x10

#define MOTION_STOP_WAIT_MS    500   /* power_off's wait for the motion task: its start-up centring and a loop */
/* Low-battery shutdown by the AXP2101's gauge: strictly below this, on
 * battery, for MUSE_BATTERY_SHUTDOWN_READINGS good readings in a row. */
#define BATTERY_OFF_BELOW_PCT  5

typedef struct {
    int runtime_min;
    int runtime_max;
    int last_pos;
    int last_current_abs;
    int last_load_abs;
    int last_dir;
    int confirm_count;
    bool valid;
} pitch_stall_t;

static esp_codec_dev_handle_t s_spk, s_mic;
static bool s_pmu = false;
static bool s_servos_ready = false;
static i2c_master_dev_handle_t s_py32_dev = NULL;
static i2c_master_dev_handle_t s_si12t_dev = NULL;   /* head touch; motion task polls it */
static TaskHandle_t s_motion_task = NULL;
/* A power-off asks the motion task to stop with one word, s_motion_req: 0
 * for none, else that request's own generation (s_motion_gen, never 0). The
 * task acknowledges the exact word it loaded as it parks (s_motion_ack) and
 * stays parked while the word isn't 0: the servo bus and the base's LEDs then
 * have one writer, the power-off. The acknowledgement is the task's, between
 * its writes; it says nothing of where the servos physically are. */
static atomic_uint s_motion_req, s_motion_ack;
/* The request word whose power-off released torque and turned the LEDs off:
 * the motion task takes those as off only for the word it parked on, the LEDs
 * only if their black went (s_motion_release_lit: it didn't). */
static atomic_uint s_motion_released;
static atomic_bool s_motion_release_lit;
static unsigned s_motion_gen;   /* the power-offs' (input task) */
/* The power key's reads (input task). s_keys_stale: the PMU's key latch
 * holds edges of unknown age until stale_keys_drain() empties it
 * (muse_board_t.keys_stale, a failed read or one too long after the last).
 * s_key_read_us: when the last complete read (read, and cleared) began;
 * 0: none yet. s_press_due_us: a press that read latched and held back for
 * the next (muse_pmu_key_press_due): when the read before it began, where
 * that press's age runs from; 0: none. s_stale_release_sent: a release
 * reported since it went stale. */
static bool s_keys_stale, s_stale_release_sent;
static int64_t s_key_read_us, s_press_due_us;
/* The PMU's hold-to-off follows the power key (key_hold_sync()):
 * s_hold_wanted, off while PWR is down (a talk can outlast it) and on while
 * it's up; s_hold_applied, what the PMU last took: 1 on, 0 off, -1 not known
 * (a write that failed, or none yet). */
static bool s_hold_wanted = true;
static int s_hold_applied = -1;
static pitch_stall_t s_pitch_stall = {
    .runtime_min = PITCH_MIN,
    .runtime_max = PITCH_MAX,
};
/* Muse's head moves and light (stackchan_commands.h): planned under
 * s_muse_lock by the calls, followed by the motion task, which stays the
 * servos' and LEDs' only writer. Under the lock too: s_muse_low, the task's
 * last low-battery verdict, which refuses the calls, and s_muse_shown_logged,
 * this colour's "shown" went to the log. The task's own: s_muse_lit, the LEDs
 * may show Muse's colour; s_leds_black_unsent, a black they should show didn't
 * go; s_muse_pose_tries and s_muse_fresh, a move waiting for the servos to say
 * where the head is. */
static portMUX_TYPE s_muse_lock = portMUX_INITIALIZER_UNLOCKED;
static sc_head_plan_t s_muse_head = {
    .win = { .yaw = { YAW_MIN, YAW_CENTER, YAW_MAX }, .pitch = { PITCH_MIN, PITCH_CENTER, PITCH_MAX } },
};
static sc_light_t s_muse_light;
/* One LED held in its own colour over whatever else the strips show:
 * the job-approval light (red on LED 0 only, never both strips). It
 * overlays the explicit yellow/green colour and state animations on
 * that one LED, waits under the celebration rainbow, dims in quiet
 * hours, and clears on a top tap, on hold expiry, or when Muse clears
 * it. Under s_muse_lock; dirty asks the motion loop to redraw the base
 * frame when nothing else is writing. */
static struct {
    bool dirty;
    struct { bool on; uint8_t r, g, b; int64_t until_us; } led[PY32_LED_COUNT];
} s_led_overlay;
static bool led_overlay_any_locked(void) { for (int i=0;i<PY32_LED_COUNT;i++) if (s_led_overlay.led[i].on) return true; return false; }
/* The registered animation running (Developer > Animations, greet
 * at boot, or any caller by ID): its LED timeline and head steps.
 * Under s_muse_lock; s_animation_ended tells the motion task to restore
 * an explicit colour or go dark once, whoever ended it. */
static struct {
    bool on;
    const sc_animation_descriptor_t *descriptor;
    int64_t start_us;
} s_animation;
static atomic_bool s_animation_ended;
static bool s_muse_low, s_muse_shown_logged;
static bool s_muse_lit, s_leds_black_unsent;
static unsigned s_led_write_failures;   /* diagnostics: PY32 LED writes that timed out/failed */
static bool s_led_dedupe;   /* motion task: dedupe identical frames during wake/call bus load */
static int s_muse_pose_tries;
static bool s_muse_fresh;
static atomic_uint s_muse_gen;   /* under s_muse_lock: one more every cancel, so a frame from before one is dropped */
static bool s_body_5v;      /* the body's 5 V came on at boot (body_power_on()): the LEDs can light */
static bool s_body_fault;   /* the body's power couldn't be confirmed at boot: servos and LEDs off this boot */
#define MUSE_POSE_TRIES        5   /* then a move starts from the last goals */
#define MUSE_LOW_BATTERY       "the battery is low: the servos and the LEDs stay off to save it"
#define MUSE_LISTENING         "Stack-Chan is listening: the head stays still until the talk ends"
/* Muse's colours at most this bright (of 255), as M5Stack's own firmware keeps the LEDs (two strips of 6 on the
 * head, driven by the base's PY32). */
#define MUSE_LIGHT_MAX         168
static void muse_cancel(void);
static bool muse_cancel_locked(bool light);

/* Lightweight timing aggregates, always on for this board: LVGL lock
 * wait and hold, frame render, flush submit and flush completion wait,
 * motion-loop scheduling and work, top-touch polling, LED refresh and
 * power polling. One summary line every 10 s while a wake, call or
 * streamed reply is active, else every 30 s if frames drew. Separate
 * mutation, flushing and scheduling before optimising any of them;
 * the display SPI stays at its safe 40 MHz. */
typedef struct {
    uint32_t count;
    uint64_t total_us;
    uint32_t max_us;
} sc_timing_t;

static portMUX_TYPE s_timing_lock __attribute__((unused)) = portMUX_INITIALIZER_UNLOCKED;
/* Exactly one ack in each block of four eligible wakes (wake.h). Motion
 * task only; file scope so host tests can reset it between scenarios. */
static sc_wake_bag_t s_wake_bag __attribute__((unused));
typedef struct {
    sc_timing_t lock_wait, lock_hold;
    sc_timing_t frame, render, flush_submit, flush_wait;
    sc_timing_t motion_period, motion_work, top_touch, led;
    sc_timing_t power_key, power_read;
    uint32_t frames, flushes, pixels, led_deduped, lock_timeouts;
    int64_t window_since_us;
} sc_timing_window_t;
static sc_timing_window_t s_timing __attribute__((unused));
/* The frame being drawn, LVGL task only. */
static struct {
    int64_t start_us, flush_from_us, wait_from_us;
    uint64_t flush_us, wait_us;
    uint32_t pixels, flushes;
} s_timing_frame __attribute__((unused));
/* Display lock ownership, for hold time across nested locks. */
static TaskHandle_t s_display_lock_owner __attribute__((unused));
static unsigned s_display_lock_depth __attribute__((unused));
static int64_t s_display_lock_since_us __attribute__((unused));

static void timing_add(sc_timing_t *timing, int64_t us)
{
    if (us < 0) us = 0;
    taskENTER_CRITICAL(&s_timing_lock);
    timing->count++;
    timing->total_us += (uint64_t)us;
    if ((uint64_t)us > timing->max_us) timing->max_us = (uint32_t)us;
    taskEXIT_CRITICAL(&s_timing_lock);
}

static unsigned timing_avg_tenths_ms(const sc_timing_t *timing)
{
    if (!timing->count) return 0;
    return (unsigned)(timing->total_us / timing->count / 100);
}

static void timing_log_if_due(int64_t now, bool active)
{
    taskENTER_CRITICAL(&s_timing_lock);
    if (!s_timing.window_since_us) s_timing.window_since_us = now;
    int64_t window_us = now - s_timing.window_since_us;
    bool due = (active && window_us >= 10000000) ||
               (s_timing.frames && window_us >= 30000000);
    sc_timing_window_t snapshot = { 0 };
    if (due) {
        snapshot = s_timing;
        memset(&s_timing, 0, sizeof(s_timing));
        s_timing.window_since_us = now;
    }
    taskEXIT_CRITICAL(&s_timing_lock);
    if (!due) return;
    unsigned frame_avg = timing_avg_tenths_ms(&snapshot.frame);
    unsigned render_avg = timing_avg_tenths_ms(&snapshot.render);
    unsigned submit_avg = timing_avg_tenths_ms(&snapshot.flush_submit);
    unsigned wait_avg = timing_avg_tenths_ms(&snapshot.flush_wait);
    unsigned lock_wait_avg = timing_avg_tenths_ms(&snapshot.lock_wait);
    unsigned lock_hold_avg = timing_avg_tenths_ms(&snapshot.lock_hold);
    unsigned period_avg = timing_avg_tenths_ms(&snapshot.motion_period);
    unsigned work_avg = timing_avg_tenths_ms(&snapshot.motion_work);
    unsigned top_avg = timing_avg_tenths_ms(&snapshot.top_touch);
    unsigned led_avg = timing_avg_tenths_ms(&snapshot.led);
    unsigned key_avg = timing_avg_tenths_ms(&snapshot.power_key);
    unsigned read_avg = timing_avg_tenths_ms(&snapshot.power_read);
    ESP_LOGI(TAG, "timing %lld s: frames %u flushes %u px/frame %u, frame %u.%u/%u ms render %u.%u flush submit %u.%u/%u wait %u.%u/%u; "
                  "lock wait %u.%u/%u ms n%u hold %u.%u/%u timeouts %u; motion period %u.%u/%u work %u.%u/%u top %u.%u/%u; "
                  "led %u.%u/%u deduped %u; power key %u.%u/%u read %u.%u/%u",
             (long long)(window_us / 1000000), (unsigned)snapshot.frames, (unsigned)snapshot.flushes,
             (unsigned)(snapshot.frames ? snapshot.pixels / snapshot.frames : 0),
             frame_avg / 10, frame_avg % 10, (unsigned)(snapshot.frame.max_us / 1000),
             render_avg / 10, render_avg % 10,
             submit_avg / 10, submit_avg % 10, (unsigned)(snapshot.flush_submit.max_us / 1000),
             wait_avg / 10, wait_avg % 10, (unsigned)(snapshot.flush_wait.max_us / 1000),
             lock_wait_avg / 10, lock_wait_avg % 10, (unsigned)(snapshot.lock_wait.max_us / 1000),
             (unsigned)snapshot.lock_wait.count,
             lock_hold_avg / 10, lock_hold_avg % 10, (unsigned)(snapshot.lock_hold.max_us / 1000),
             (unsigned)snapshot.lock_timeouts,
             period_avg / 10, period_avg % 10, (unsigned)(snapshot.motion_period.max_us / 1000),
             work_avg / 10, work_avg % 10, (unsigned)(snapshot.motion_work.max_us / 1000),
             top_avg / 10, top_avg % 10, (unsigned)(snapshot.top_touch.max_us / 1000),
             led_avg / 10, led_avg % 10, (unsigned)(snapshot.led.max_us / 1000),
             (unsigned)snapshot.led_deduped,
             key_avg / 10, key_avg % 10, (unsigned)(snapshot.power_key.max_us / 1000),
             read_avg / 10, read_avg % 10, (unsigned)(snapshot.power_read.max_us / 1000));
}

static void display_timing_event(lv_event_t *event)
{
    int64_t now = esp_timer_get_time();
    switch (lv_event_get_code(event)) {
    case LV_EVENT_REFR_START:
        memset(&s_timing_frame, 0, sizeof(s_timing_frame));
        s_timing_frame.start_us = now;
        break;
    case LV_EVENT_FLUSH_START: {
        const lv_area_t *area = lv_event_get_param(event);
        s_timing_frame.flush_from_us = now;
        s_timing_frame.flushes++;
        if (area) s_timing_frame.pixels += (uint32_t)lv_area_get_size(area);
        break;
    }
    case LV_EVENT_FLUSH_FINISH:
        if (s_timing_frame.flush_from_us) {
            s_timing_frame.flush_us += (uint64_t)(now - s_timing_frame.flush_from_us);
            s_timing_frame.flush_from_us = 0;
        }
        break;
    case LV_EVENT_FLUSH_WAIT_START:
        s_timing_frame.wait_from_us = now;
        break;
    case LV_EVENT_FLUSH_WAIT_FINISH:
        if (s_timing_frame.wait_from_us) {
            s_timing_frame.wait_us += (uint64_t)(now - s_timing_frame.wait_from_us);
            s_timing_frame.wait_from_us = 0;
        }
        break;
    case LV_EVENT_REFR_READY:
        if (s_timing_frame.start_us && s_timing_frame.flushes) {
            int64_t frame_us = now - s_timing_frame.start_us;
            int64_t render_us = frame_us - (int64_t)s_timing_frame.flush_us -
                                (int64_t)s_timing_frame.wait_us;
            timing_add(&s_timing.frame, frame_us);
            timing_add(&s_timing.render, render_us > 0 ? render_us : 0);
            timing_add(&s_timing.flush_submit, (int64_t)s_timing_frame.flush_us);
            timing_add(&s_timing.flush_wait, (int64_t)s_timing_frame.wait_us);
            taskENTER_CRITICAL(&s_timing_lock);
            s_timing.frames++;
            s_timing.flushes += s_timing_frame.flushes;
            s_timing.pixels += s_timing_frame.pixels;
            taskEXIT_CRITICAL(&s_timing_lock);
        }
        memset(&s_timing_frame, 0, sizeof(s_timing_frame));
        break;
    default:
        break;
    }
}

/* -------------------------------------------------------------------------
 * Feetech SCS0009 Serial Bus Servo Driver (with Pitch Stall Protection)
 * ------------------------------------------------------------------------- */

static int clamp_int(int val, int min_val, int max_val)
{
    return val < min_val ? min_val : (val > max_val ? max_val : val);
}

static void scs_uart_init(void)
{
    const uart_config_t uart_cfg = {
        .baud_rate = SCS_BAUD_RATE,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    esp_err_t err = uart_driver_install(SCS_UART_NUM, 256, 256, 0, NULL, 0);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGW(TAG, "UART driver install failed: %s", esp_err_to_name(err));
        return;
    }

    err = uart_param_config(SCS_UART_NUM, &uart_cfg);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "UART param config failed: %s", esp_err_to_name(err));
        uart_driver_delete(SCS_UART_NUM);
        return;
    }

    err = uart_set_pin(SCS_UART_NUM, SCS_TX_PIN, SCS_RX_PIN, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "UART set pin failed: %s", esp_err_to_name(err));
        uart_driver_delete(SCS_UART_NUM);
        return;
    }

    s_servos_ready = true;
    ESP_LOGI(TAG, "Servos UART1 initialized on TX=%d, RX=%d @ %d baud", SCS_TX_PIN, SCS_RX_PIN, SCS_BAUD_RATE);
}

/* Every goal position goes out here, and each servo's stays inside its fixed
 * window whoever asked for it: the head never reaches the base. */
static void scs_write_pos(uint8_t id, uint16_t pos, uint16_t time, uint16_t speed)
{
    if (!s_servos_ready) {
        return;
    }
    if (id == SERVO_ID_PITCH) {
        pos = (uint16_t)clamp_int(pos, PITCH_MIN, PITCH_MAX);
    } else if (id == SERVO_ID_YAW) {
        pos = (uint16_t)clamp_int(pos, YAW_MIN, YAW_MAX);
    }

    uint8_t buf[13];
    buf[0] = 0xFF;
    buf[1] = 0xFF;
    buf[2] = id;
    buf[3] = 9;   /* Length: 6 data bytes + 1 MemAddr + 1 Fun + 1 Checksum */
    buf[4] = SCS_INST_WRITE;
    buf[5] = SCSCL_GOAL_POSITION_L;
    buf[6] = (uint8_t)((pos >> 8) & 0xFF);
    buf[7] = (uint8_t)(pos & 0xFF);
    buf[8] = (uint8_t)((time >> 8) & 0xFF);
    buf[9] = (uint8_t)(time & 0xFF);
    buf[10] = (uint8_t)((speed >> 8) & 0xFF);
    buf[11] = (uint8_t)(speed & 0xFF);

    uint8_t sum = 0;
    for (int i = 2; i <= 11; i++) {
        sum += buf[i];
    }
    buf[12] = (uint8_t)(~sum);

    uart_write_bytes(SCS_UART_NUM, (const char *)buf, sizeof(buf));
}

static void scs_set_torque(uint8_t id, bool enable)
{
    if (!s_servos_ready) {
        return;
    }

    uint8_t buf[8];
    buf[0] = 0xFF;
    buf[1] = 0xFF;
    buf[2] = id;
    buf[3] = 4;   /* Length */
    buf[4] = SCS_INST_WRITE;
    buf[5] = SCSCL_TORQUE_ENABLE;
    buf[6] = enable ? 1 : 0;
    buf[7] = (uint8_t)(~(id + 4 + SCS_INST_WRITE + SCSCL_TORQUE_ENABLE + (enable ? 1 : 0)));

    uart_write_bytes(SCS_UART_NUM, (const char *)buf, sizeof(buf));
}

/* Read SCSCL feedback registers 56..70 (position, load, current). Returns true on valid reply. */
static bool scs_read_feedback(uint8_t id, int *pos_out, int *load_abs_out, int *current_abs_out)
{
    if (!s_servos_ready || !s_py32_dev) {
        return false;
    }

    uint8_t req[8];
    req[0] = 0xFF;
    req[1] = 0xFF;
    req[2] = id;
    req[3] = 4;
    req[4] = SCS_INST_READ;
    req[5] = SCSCL_PRESENT_POS_L;
    req[6] = SCSCL_FEEDBACK_LEN;
    req[7] = (uint8_t)(~(id + 4 + SCS_INST_READ + SCSCL_PRESENT_POS_L + SCSCL_FEEDBACK_LEN));

    uart_flush_input(SCS_UART_NUM);
    uart_write_bytes(SCS_UART_NUM, (const char *)req, sizeof(req));
    uart_wait_tx_done(SCS_UART_NUM, pdMS_TO_TICKS(5));

    /* Read up to 48 bytes (covers optional 8-byte half-duplex TX echo + 21-byte reply). */
    uint8_t rx[48];
    int total = 0;
    int64_t deadline = esp_timer_get_time() + 6000; /* 6 ms: reply is sub-ms at 1 Mbps */
    while (total < (int)sizeof(rx) && esp_timer_get_time() < deadline) {
        int n = uart_read_bytes(SCS_UART_NUM, rx + total, sizeof(rx) - total, pdMS_TO_TICKS(2));
        if (n > 0) {
            total += n;
            /* Stop early once a complete status frame is in the buffer. */
            if (total >= 6 + SCSCL_FEEDBACK_LEN) {
                for (int i = 0; i <= total - (6 + SCSCL_FEEDBACK_LEN); i++) {
                    if (rx[i] == 0xFF && rx[i + 1] == 0xFF && rx[i + 2] == id &&
                        rx[i + 3] == SCSCL_FEEDBACK_LEN + 2) {
                        uint8_t sum = 0;
                        for (int k = 2; k < 5 + SCSCL_FEEDBACK_LEN; k++) {
                            sum += rx[i + k];
                        }
                        if ((uint8_t)(~sum) == rx[i + 5 + SCSCL_FEEDBACK_LEN]) {
                            const uint8_t *m = &rx[i + 5];
                            int pos = ((int)m[0] << 8) | m[1];
                            int load = ((int)m[4] << 8) | m[5];
                            int cur = ((int)m[13] << 8) | m[14];
                            if (pos < 0 || pos > 1000) {
                                return false;
                            }
                            *pos_out = pos;
                            *load_abs_out = load & 0x3FF;     /* bit 10 is direction sign */
                            *current_abs_out = cur & 0x7FFF;  /* bit 15 is direction sign */
                            return true;
                        }
                    }
                }
            }
        }
    }
    return false;
}

static void pitch_stall_reset(void)
{
    s_pitch_stall.valid = false;
    s_pitch_stall.last_dir = 0;
    s_pitch_stall.confirm_count = 0;
}

/* Check pitch servo feedback for mechanical stall toward goal; true if stalled, with *hold then where (for the
 * caller to hold it). */
static bool pitch_stall_found(int goal, int *hold)
{
    int current_pos = 0, load_abs = 0, current_abs = 0;
    /* Only a position inside the fixed window can become a limit, as in the
     * vendor's firmware: the head moved outside it by hand (torque off) is
     * driven back in, not held there. */
    if (!scs_read_feedback(SERVO_ID_PITCH, &current_pos, &load_abs, &current_abs) ||
        current_pos < PITCH_MIN || current_pos > PITCH_MAX) {
        pitch_stall_reset();
        return false;
    }

    int target_delta = goal - current_pos;
    if (abs(target_delta) < STALL_MIN_TARGET_DELTA_RAW) {
        pitch_stall_reset();
        return false;
    }

    int dir = target_delta > 0 ? 1 : -1;
    if (s_pitch_stall.valid && dir == s_pitch_stall.last_dir) {
        int pos_delta = abs(current_pos - s_pitch_stall.last_pos);
        bool stuck = pos_delta <= STALL_MAX_POS_DELTA_RAW;
        bool cur_spike = current_abs >= STALL_CURRENT_ABS_THRESH ||
                         (current_abs - s_pitch_stall.last_current_abs) >= STALL_CURRENT_RISE_THRESH;
        bool load_spike = load_abs >= STALL_LOAD_ABS_THRESH ||
                          (load_abs - s_pitch_stall.last_load_abs) >= STALL_LOAD_RISE_THRESH;
        if (stuck && (cur_spike || load_spike)) {
            s_pitch_stall.confirm_count++;
        } else if (pos_delta > STALL_MAX_POS_DELTA_RAW) {
            s_pitch_stall.confirm_count = 0;
        }
    } else {
        s_pitch_stall.confirm_count = 0;
    }

    s_pitch_stall.last_pos = current_pos;
    s_pitch_stall.last_current_abs = current_abs;
    s_pitch_stall.last_load_abs = load_abs;
    s_pitch_stall.last_dir = dir;
    s_pitch_stall.valid = true;

    if (s_pitch_stall.confirm_count < STALL_CONFIRM_SAMPLES) {
        return false;
    }

    /* The newest stall wins: the limit on its side moves to where it holds, and a limit on the other side
     * that this contradicts goes back to the fixed window's. The two never cross, so they can't clamp a held
     * goal back and forth. */
    if (dir > 0 && current_pos < s_pitch_stall.runtime_max) {
        s_pitch_stall.runtime_max = current_pos;
        if (s_pitch_stall.runtime_min > current_pos) {
            s_pitch_stall.runtime_min = PITCH_MIN;
        }
    } else if (dir < 0 && current_pos > s_pitch_stall.runtime_min) {
        s_pitch_stall.runtime_min = current_pos;
        if (s_pitch_stall.runtime_max < current_pos) {
            s_pitch_stall.runtime_max = PITCH_MAX;
        }
    }
    pitch_stall_reset();
    *hold = current_pos;
    ESP_LOGW(TAG, "Pitch stall detected at raw=%d (dir=%d, cur=%d, load=%d); clamped to [%d, %d]",
             current_pos, dir, current_abs, load_abs,
             s_pitch_stall.runtime_min, s_pitch_stall.runtime_max);
    return true;
}

/* Check pitch servo feedback for mechanical stall; returns true if stalled and held in place, with *goal then
 * the position it holds. */
static bool pitch_check_stall(int *goal)
{
    int hold;
    if (!pitch_stall_found(*goal, &hold)) {
        return false;
    }
    scs_write_pos(SERVO_ID_PITCH, (uint16_t)hold, 20, 0);
    *goal = hold;
    return true;
}

/* -------------------------------------------------------------------------
 * PY32L020 Base IO Expander & WS2812C LED Driver
 * ------------------------------------------------------------------------- */

static esp_err_t py32_write_reg(uint8_t reg, const uint8_t *data, size_t len)
{
    if (!s_py32_dev) {
        return ESP_ERR_INVALID_STATE;
    }
    uint8_t buf[68];
    if (len + 1 > sizeof(buf)) {
        return ESP_ERR_NO_MEM;
    }
    buf[0] = reg;
    memcpy(buf + 1, data, len);
    return i2c_master_transmit(s_py32_dev, buf, len + 1, 10);
}

static esp_err_t py32_write_reg8(uint8_t reg, uint8_t val)
{
    return py32_write_reg(reg, &val, 1);
}

static bool py32_read_reg8(uint8_t reg, uint8_t *val_out)
{
    if (!s_py32_dev) {
        return false;
    }
    return i2c_master_transmit_receive(s_py32_dev, &reg, 1, val_out, 1, 10) == ESP_OK;
}

static void py32_set_bit(uint8_t reg, uint8_t mask, bool high)
{
    uint8_t val = 0;
    if (!py32_read_reg8(reg, &val)) {
        val = 0;
    }
    if (high) {
        val |= mask;
    } else {
        val &= (uint8_t)(~mask);
    }
    py32_write_reg8(reg, val);
}

static esp_err_t stackchan_set_leds_rgb(uint8_t r, uint8_t g, uint8_t b);

/* -------------------------------------------------------------------------
 * The body's 5 V
 * ------------------------------------------------------------------------- */

/* The body's LEDs run on the CoreS3's 5 V bus: its SY7088 boost (BUS_5V, enabled by the AW9523's P1_7) switched
 * onto the M-Bus 5 V (P0_1). M5Stack's StackChan docs: "the BUS side also requires BOOST_EN and BUS_OUT_EN to provide
 * 5 V" for the light bar, and M5Stack's own firmwares turn both on. The BSP's AW9523 driver resets the expander on
 * its first use, every output low, and only raises the pins of the features asked of it, so both stay off unless
 * turned on here. The sequence is M5Stack's (esphome-yaml examples/kit/stackchan-bsp.factory.yaml, bus_power_on):
 * the boost first, then eight short pulses of the switch that precharge the body's capacitance, then the switch on
 * for good. The bus is a capacitive load, and a converter's under-voltage meanwhile would latch the AXP2101 off until
 * the power key: its DCDC under-voltage power-off (REG 23H bits 4:0) is held off for the switch-on. M5Stack's script
 * leaves it off; here it is put back on after (bits 4:0 to their power-on value, whatever an interrupted earlier
 * switch-on or another firmware left, which goes back first). The hold-off, the restore, the boost and the switch's
 * close and open are read back from the chips; the pulses go by their writes' status. M5Stack's pulses are I2C writes
 * at 100 kHz, each on about 0.3 ms plus its delay; these are at 400 kHz, so BODY_PULSE_BASE_US adds about the
 * difference. */
#define BODY_BOOST_EN          IO_EXPANDER_PIN_NUM_15   /* AW9523 P1_7: the SY7088 boost (BUS_5V) */
#define BODY_BUS_OUT_EN        IO_EXPANDER_PIN_NUM_1    /* AW9523 P0_1: BUS_5V onto the M-Bus 5 V, the body's */
#define BODY_PULSE_BASE_US     160
#define BODY_PULSE_TIMEOUT_MS  10     /* a pulse's write: a stuck one ends the precharge, not after the driver's 1 s */
#define BODY_RECOVER_US        1000000   /* a failed roll-back or restore, asked again this long (plus timeouts) */
#define BODY_RECOVER_MS        50        /* ... this far apart: a short I2C outage passes */
#define AW9523_I2C_ADDR        0x58
#define AW9523_REG_OUTPUT_P0   0x02   /* P1's at 0x03 */
#define AXP2101_I2C_ADDR       0x34
#define AXP2101_REG_DC_OVP_UVP 0x23
#define AXP2101_DC_UVP_OFF     0x1F   /* bits 4:0: power off on a DCDC1-5 under-voltage (all set at power-on) */

static i2c_master_dev_handle_t body_dev(uint8_t addr)
{
    const i2c_device_config_t cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = addr,
        .scl_speed_hz = 400000,
    };
    i2c_master_dev_handle_t dev = NULL;
    return i2c_master_bus_add_device(bsp_i2c_get_handle(), &cfg, &dev) == ESP_OK ? dev : NULL;
}

static esp_err_t body_reg_read(i2c_master_dev_handle_t dev, uint8_t reg, uint8_t *val)
{
    return i2c_master_transmit_receive(dev, &reg, 1, val, 1, 50);
}

/* REG 23H, three reads at most: whether one came back. */
static bool axp2101_uvp_read(i2c_master_dev_handle_t pmu, uint8_t *val)
{
    for (int i = 0; i < 3; i++) {
        if (body_reg_read(pmu, AXP2101_REG_DC_OVP_UVP, val) == ESP_OK) {
            return true;
        }
    }
    return false;
}

/* Sets REG 23H to val, up to three tries, each read back: whether it holds val (a write that reports a failure may
 * still have landed, so the read decides). */
static bool axp2101_uvp_set(i2c_master_dev_handle_t pmu, uint8_t val)
{
    for (int i = 0; i < 3; i++) {
        uint8_t buf[2] = { AXP2101_REG_DC_OVP_UVP, val }, now;
        (void)i2c_master_transmit(pmu, buf, sizeof(buf), 50);
        if (body_reg_read(pmu, AXP2101_REG_DC_OVP_UVP, &now) == ESP_OK && now == val) {
            return true;
        }
    }
    return false;
}

/* Writes pin's level to the chip through the BSP driver's own register writer, from its copy of the outputs: it
 * always writes (esp_io_expander_set_level() skips a write its copy says is done, and a write that landed but
 * reported a failure leaves that copy wrong), and the driver updates its copy when the write succeeds. Every write
 * but the switch's own closing one opens the switch, whatever the copy says, so a stale copy can't close it. */
static esp_err_t body_pin_write(esp_io_expander_handle_t io, uint32_t pin, bool level)
{
    uint32_t out;
    esp_err_t err = io->read_output_reg(io, &out);
    if (err == ESP_OK) {
        out = level ? (out | pin) : (out & ~pin);
        if (pin != BODY_BUS_OUT_EN || !level) {
            out &= ~(uint32_t)BODY_BUS_OUT_EN;
        }
        err = io->write_output_reg(io, out);
    }
    return err;
}

/* Whether the chip's own output latch holds level for pin (a failed read is asked again, three reads at most). */
static bool body_pin_is(i2c_master_dev_handle_t aw, uint32_t pin, bool level)
{
    uint8_t reg = pin < 0x100 ? AW9523_REG_OUTPUT_P0 : AW9523_REG_OUTPUT_P0 + 1;
    uint8_t bit = (uint8_t)(pin < 0x100 ? pin : pin >> 8), latch;
    for (int i = 0; i < 3; i++) {
        if (body_reg_read(aw, reg, &latch) == ESP_OK) {
            return !!(latch & bit) == level;
        }
    }
    return false;
}

/* Sets pin to level and confirms it, up to three tries: done when the write succeeded (the driver's copy holds
 * level) and the chip's latch shows it. It never writes the other level. */
static bool body_pin_set(esp_io_expander_handle_t io, i2c_master_dev_handle_t aw, uint32_t pin, bool level)
{
    for (int i = 0; i < 3; i++) {
        if (body_pin_write(io, pin, level) == ESP_OK && body_pin_is(aw, pin, level)) {
            return true;
        }
    }
    return false;
}

/* The body's 5 V off, the bus switch and then the boost: whether that's confirmed. Confirmed once the boost's
 * write succeeded and its latch reads off (that write opened the switch too, in the driver's copy and on the chip)
 * and the switch's latch reads open. */
static bool body_off(esp_io_expander_handle_t io, i2c_master_dev_handle_t aw)
{
    (void)body_pin_set(io, aw, BODY_BUS_OUT_EN, false);
    return body_pin_set(io, aw, BODY_BOOST_EN, false) && body_pin_is(aw, BODY_BUS_OUT_EN, false);
}

/* One precharge pulse of the switch, written straight to P0 on this board's own handle with a short timeout: the
 * BSP driver's copy never holds the switch closed from a pulse, and a stuck write ends the precharge at once.
 * p0 is P0 as the driver's copy has it, the switch open. Whether both edges went out. */
static bool body_pulse(i2c_master_dev_handle_t aw, uint8_t p0, uint32_t on_us)
{
    uint8_t buf[2] = { AW9523_REG_OUTPUT_P0, (uint8_t)(p0 | BODY_BUS_OUT_EN) };
    bool ok = i2c_master_transmit(aw, buf, sizeof(buf), BODY_PULSE_TIMEOUT_MS) == ESP_OK;
    if (ok) {
        esp_rom_delay_us(on_us);   /* a failed edge opens again at once (it may have landed) */
    }
    buf[1] = p0;
    bool open = i2c_master_transmit(aw, buf, sizeof(buf), BODY_PULSE_TIMEOUT_MS) == ESP_OK;
    return ok && open;
}

typedef enum {
    BODY_POWER_OFF,       /* off: never switched on, or confirmed off again, with the protection on */
    BODY_POWER_ON,        /* on, with the AXP2101's protection confirmed back */
    BODY_POWER_UNKNOWN,   /* not confirmed off, or the protection not confirmed back */
} body_power_t;

/* A roll-back or restore that failed, asked again until it's confirmed or BODY_RECOVER_US is up: the protection
 * first, then the switch-off (io NULL: only the protection). Whether both are confirmed. */
static bool body_recover(esp_io_expander_handle_t io, i2c_master_dev_handle_t aw, i2c_master_dev_handle_t pmu,
                         uint8_t want, bool *off, bool *restored)
{
    int64_t until = esp_timer_get_time() + BODY_RECOVER_US;
    while ((!*off || !*restored) && esp_timer_get_time() < until) {
        vTaskDelay(pdMS_TO_TICKS(BODY_RECOVER_MS));
        *restored = *restored || axp2101_uvp_set(pmu, want);
        *off = *off || (io && body_off(io, aw));
    }
    return *off && *restored;
}

static body_power_t body_power_on_with(i2c_master_dev_handle_t pmu, i2c_master_dev_handle_t aw)
{
    uint8_t uvp = 0;
    if (!pmu || !axp2101_uvp_read(pmu, &uvp)) {
        /* Not known to be on (an interrupted earlier switch-on leaves it off): the bus isn't switched on, and
         * nothing drives the body. */
        ESP_LOGE(TAG, "the AXP2101 can't be read: its DCDC under-voltage power-off isn't known to be on");
        return BODY_POWER_UNKNOWN;
    }
    uint8_t want = (uint8_t)(uvp | AXP2101_DC_UVP_OFF);   /* what goes back: the protection on */
    bool off = true, restored = true;
    if (uvp != want) {
        /* Left off (an interrupted earlier switch-on, or another firmware): back on first, whatever comes next. */
        ESP_LOGW(TAG, "the AXP2101's DCDC under-voltage power-off was off (REG 23H 0x%02x): it goes back on", uvp);
        restored = axp2101_uvp_set(pmu, want);
        if (!restored && !body_recover(NULL, aw, pmu, want, &off, &restored)) {
            ESP_LOGE(TAG, "the AXP2101's DCDC under-voltage power-off not confirmed back (REG 23H 0x%02x)", want);
            return BODY_POWER_UNKNOWN;
        }
    }
    /* The BSP's expander, reset on its first use, only now: the protection is known on. (A failed reset doesn't
     * come back here: the BSP's error check, on in this profile, stops the firmware, as it would at the display's
     * start.) */
    esp_io_expander_handle_t io = bsp_io_expander_init();
    if (!io || !aw) {
        ESP_LOGW(TAG, "IO expander unavailable: the body's 5 V, and its LEDs, stay off");
        return BODY_POWER_OFF;
    }
    bool held = axp2101_uvp_set(pmu, (uint8_t)(want & ~AXP2101_DC_UVP_OFF)), on = false;
    uint32_t out = 0;
    if (!held) {
        /* Without the hold-off a dip as the bus switches on could power the robot off: the bus is left off. */
        ESP_LOGW(TAG, "the AXP2101's under-voltage power-off not held off: the body's 5 V, and its LEDs, stay off");
    } else if (esp_io_expander_set_dir(io, BODY_BOOST_EN | BODY_BUS_OUT_EN, IO_EXPANDER_OUTPUT) == ESP_OK &&
               body_pin_set(io, aw, BODY_BUS_OUT_EN, false) && body_pin_set(io, aw, BODY_BOOST_EN, true) &&
               io->read_output_reg(io, &out) == ESP_OK) {
        /* The switch open and the boost on, both read back: it settles, the pulses precharge the body, and the
         * switch closes only while the boost still reads on (never written low here, so never restarted). */
        vTaskDelay(pdMS_TO_TICKS(50));
        on = true;
        for (int pulse = 0; pulse < 8 && on; pulse++) {
            on = body_pulse(aw, (uint8_t)(out & 0xFF), BODY_PULSE_BASE_US + (uint32_t)pulse * 16);
            if (on) {
                esp_rom_delay_us(1000);
            }
        }
        on = on && body_pin_is(aw, BODY_BOOST_EN, true) && body_pin_set(io, aw, BODY_BUS_OUT_EN, true);
    }
    if (held && !on) {
        off = body_off(io, aw);
    }
    vTaskDelay(pdMS_TO_TICKS(100));   /* the bus settles before the protection comes back */
    restored = axp2101_uvp_set(pmu, want);
    if (on && !restored) {
        /* The body counts as on only with the protection confirmed back: off again. */
        off = body_off(io, aw);
        on = false;
    }
    (void)body_recover(io, aw, pmu, want, &off, &restored);
    if (!off) {
        ESP_LOGE(TAG, "the body's 5 V switch-off not confirmed");
    }
    if (!restored) {
        ESP_LOGE(TAG, "the AXP2101's DCDC under-voltage power-off not confirmed back (REG 23H 0x%02x)", want);
    }
    if (on) {
        ESP_LOGI(TAG, "the body's 5 V on (boost and bus switch read back on; REG 23H back to 0x%02x)", want);
        return BODY_POWER_ON;
    }
    if (held && off) {
        ESP_LOGW(TAG, "the body's 5 V not switched on: the LEDs stay off");
    }
    return off && restored ? BODY_POWER_OFF : BODY_POWER_UNKNOWN;
}

static body_power_t body_power_on(void)
{
    i2c_master_dev_handle_t pmu = body_dev(AXP2101_I2C_ADDR), aw = body_dev(AW9523_I2C_ADDR);
    body_power_t state = body_power_on_with(pmu, aw);
    if (pmu) {
        i2c_master_bus_rm_device(pmu);
    }
    if (aw) {
        i2c_master_bus_rm_device(aw);
    }
    return state;
}

/* The body's 5 V off again, the protection already back (no body answered): whether that's confirmed, asked again
 * for BODY_RECOVER_US. Without a handle for the latches, the driver is still told both pins off, unconfirmed. */
static bool body_power_off(void)
{
    esp_io_expander_handle_t io = bsp_io_expander_init();
    i2c_master_dev_handle_t aw = body_dev(AW9523_I2C_ADDR);
    bool off = false;
    if (!aw) {
        (void)body_pin_write(io, BODY_BUS_OUT_EN, false);
        (void)body_pin_write(io, BODY_BOOST_EN, false);
    } else {
        int64_t until = esp_timer_get_time() + BODY_RECOVER_US;
        while (!(off = body_off(io, aw)) && esp_timer_get_time() < until) {
            vTaskDelay(pdMS_TO_TICKS(BODY_RECOVER_MS));
        }
        i2c_master_bus_rm_device(aw);
    }
    return off;
}

static void py32_init(i2c_master_bus_handle_t bus)
{
    const i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = PY32_I2C_ADDR,
        .scl_speed_hz = 100000,
    };

    if (i2c_master_bus_add_device(bus, &dev_cfg, &s_py32_dev) != ESP_OK) {
        ESP_LOGW(TAG, "PY32 base IO expander add device failed");
        s_py32_dev = NULL;
        return;
    }

    /* PY32 MCU on the robot base may boot slowly; retry version read for ~1.2 s (as M5Stack does). */
    uint8_t version = 0;
    bool found = false;
    int64_t deadline = esp_timer_get_time() + (int64_t)PY32_BOOT_TIMEOUT_MS * 1000;
    while (true) {
        if (py32_read_reg8(PY32_REG_VERSION, &version) && version != 0x00 && version != 0xFF) {
            found = true;
            break;
        }
        if (esp_timer_get_time() >= deadline) {
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(PY32_BOOT_RETRY_MS));
    }

    if (!found) {
        ESP_LOGI(TAG, "PY32 base not responding at 0x%02X after %d ms (standalone CoreS3)",
                 PY32_I2C_ADDR, PY32_BOOT_TIMEOUT_MS);
        i2c_master_bus_rm_device(s_py32_dev);
        s_py32_dev = NULL;
        return;
    }

    /* Configure Pin 0 (VM_EN - Servo motor power) as output, pull-up, High */
    py32_set_bit(PY32_REG_GPIO_M_L, 0x01, true);   /* Pin 0 output */
    py32_set_bit(PY32_REG_GPIO_PU_L, 0x01, true);  /* Pull-up */
    py32_set_bit(PY32_REG_GPIO_O_L, 0x01, true);   /* High -> enable servo power */
    vTaskDelay(pdMS_TO_TICKS(200));

    /* Configure Pin 13 (RGB LED) as output, pull-up, push-pull */
    py32_set_bit(PY32_REG_GPIO_M_H, 0x20, true);   /* Pin 13 (bit 5 of high reg) */
    py32_set_bit(PY32_REG_GPIO_PU_H, 0x20, true);
    py32_set_bit(PY32_REG_GPIO_DRV_H, 0x20, false);/* Push-pull */

    /* Set LED count to 12 and clear */
    py32_write_reg8(PY32_REG_LED_CFG, PY32_LED_COUNT & 0x3F);
    vTaskDelay(pdMS_TO_TICKS(50));
    (void)stackchan_set_leds_rgb(0, 0, 0);

    ESP_LOGI(TAG, "PY32 base IO expander initialized (ver=0x%02X, servo power on, 12 LEDs ready)", version);
}

static esp_err_t si12t_write_reg8(uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = { reg, val };
    return i2c_master_transmit(s_si12t_dev, buf, sizeof(buf), 50);
}

/* The head touch panel, set up as M5Stack's firmware does (enable every
 * channel, reset, auto mode, low sensitivity level 3). Only with the base
 * answering (s_py32_dev): 0x68 on a bare CoreS3 could be something else on
 * a Grove port, and this must never reprogram a stranger. Any failure
 * leaves the panel off and the rest of the robot untouched. */
static void si12t_init(i2c_master_bus_handle_t bus)
{
    if (!s_py32_dev) {
        return;
    }
    const i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = SI12T_I2C_ADDR,
        .scl_speed_hz = 100000,
    };
    if (i2c_master_bus_add_device(bus, &dev_cfg, &s_si12t_dev) != ESP_OK) {
        ESP_LOGW(TAG, "Si12T head touch add device failed");
        s_si12t_dev = NULL;
        return;
    }
    esp_err_t err = ESP_OK;
    for (uint8_t reg = SI12T_REG_ENABLE_FIRST; reg < SI12T_REG_ENABLE_FIRST + 6 && err == ESP_OK; reg++) {
        err = si12t_write_reg8(reg, 0x00);
    }
    if (err == ESP_OK) err = si12t_write_reg8(SI12T_REG_CTRL2, 0x0F);   /* software reset */
    if (err == ESP_OK) err = si12t_write_reg8(SI12T_REG_CTRL2, 0x07);   /* sleep mode on, as M5Stack leaves it */
    if (err == ESP_OK) err = si12t_write_reg8(SI12T_REG_CTRL1, 0x22);   /* auto mode */
    for (uint8_t reg = SI12T_REG_SENS_FIRST; reg < SI12T_REG_SENS_FIRST + 5 && err == ESP_OK; reg++) {
        err = si12t_write_reg8(reg, SI12T_SENS_LOW_3);
    }
    uint8_t output = 0, reg = SI12T_REG_OUTPUT1;
    if (err == ESP_OK) {
        err = i2c_master_transmit_receive(s_si12t_dev, &reg, 1, &output, 1, 50);
    }
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Si12T head touch setup failed (%s): top taps are off this boot", esp_err_to_name(err));
        i2c_master_bus_rm_device(s_si12t_dev);
        s_si12t_dev = NULL;
        return;
    }
    ESP_LOGI(TAG, "Si12T head touch ready (three zones, tap clears the notification colour, double tap toggles a call)");
}

/* A single top tap: clears Muse's explicit colour, the yellow
 * notification or the green build-ready light, and stops a named
 * animation or celebration. Clearing a notification plays the
 * surprised jump, except in quiet hours where the animation run is
 * refused and only the light clears. */
static void top_tap_single(void)
{
    taskENTER_CRITICAL(&s_muse_lock);
    bool was_on = s_muse_light.on;
    if (was_on) {
        sc_light_cancel(&s_muse_light);
    }
    bool overlay_was_on = led_overlay_any_locked();
    if (overlay_was_on) {
        for (int i=0;i<PY32_LED_COUNT;i++) s_led_overlay.led[i].on=false; /* tap acknowledges all per-LED notifications */
        s_led_overlay.dirty = true;
    }
    /* A tap stops the animation itself, head move included, not only
     * its light: a named animation, or a celebration dance however it
     * was started. */
    bool celebration = s_muse_head.running && s_muse_head.cur.kind == SC_MOVE_CELEBRATE;
    for (int i = 0; i < s_muse_head.n; i++) {
        celebration |= s_muse_head.queue[(s_muse_head.first + i) % SC_MOVES_MAX].kind ==
                       SC_MOVE_CELEBRATE;
    }
    bool animation_was_on = s_animation.on || celebration;
    bool sleep_was_on = s_animation.on && s_animation.descriptor &&
                        !strcmp(s_animation.descriptor->id, "sleep");
    if (animation_was_on && !sleep_was_on) {
        (void)muse_cancel_locked(false);
    }
    taskEXIT_CRITICAL(&s_muse_lock);
    ESP_LOGI(TAG, "top touch tap: %s%s%s", was_on ? "notification colour cleared" : "no notification colour was on",
             overlay_was_on ? ", LED overlay cleared" : "",
             animation_was_on && !sleep_was_on ? ", animation stopped" : "");
    if ((was_on || overlay_was_on) && !animation_was_on) {
        const char *why = NULL;
        if (stackchan_animation_run_id("surprised", &why) != ESP_OK) {
            ESP_LOGI(TAG, "surprised jump skipped: %s", why ? why : "not now");
        }
    }
}

/* One poll of the head touch panel, at the top of the motion loop so
 * a tap is seen before that loop's servo and LED work, not after it.
 * In a calls build a double tap starts or ends conversation mode, so
 * a single tap waits out the double-tap gap before clearing; without
 * live calls a tap clears at once, as before. A failed read is no
 * sample, never a release, so a bus hiccup cannot invent a tap. The
 * panel is not polled dark: a tap there neither clears nor toggles,
 * and any half-finished double tap is dropped, not completed on wake. */
static void top_touch_poll(int64_t now)
{
    static sc_top_touch_t touch;
    static sc_top_tap_classifier_t classifier;
    static unsigned failed_reads;
    static int64_t retry_after_us;
    if (!s_si12t_dev) {
        return;
    }
    if (muse_state_asleep() || muse_state_mode(NULL) == MUSE_MODE_OFF) {
        memset(&touch, 0, sizeof(touch));
        classifier.pending = false;
        failed_reads = 0;
        retry_after_us = 0;
        return;
    }
    if (now < retry_after_us) {
        return;   /* backing off: no sample, and no extra I2C contention */
    }
    uint8_t output = 0, reg = SI12T_REG_OUTPUT1;
    esp_err_t err = i2c_master_transmit_receive(s_si12t_dev, &reg, 1, &output, 1, 5);
    if (err != ESP_OK) {
        /* No sample, never a release: touch and classifier state stand.
         * Back off 40 ms, doubling to a 320 ms cap, so a transient bus
         * error (one ESP_ERR_INVALID_RESPONSE was seen) cannot turn into
         * a 25 Hz retry storm on the shared I2C bus. Log the first, then
         * every sixteenth, and the recovery. */
        failed_reads++;
        unsigned shift = failed_reads - 1 < 3 ? failed_reads - 1 : 3;
        int64_t backoff_us = (int64_t)40000 << shift;
        retry_after_us = now + backoff_us;
        if (failed_reads == 1 || failed_reads % 16 == 0) {
            ESP_LOGW(TAG, "Si12T head touch read failed (%s, %u in a row, retry in %lld ms)",
                     esp_err_to_name(err), failed_reads, (long long)(backoff_us / 1000));
        }
        return;
    }
    if (failed_reads > 1) {
        ESP_LOGI(TAG, "Si12T head touch recovered after %u failed reads", failed_reads);
    }
    failed_reads = 0;
    retry_after_us = 0;
    if (classifier.pending && now - classifier.pending_since_us > 2000000) {
        /* Polls were missed for longer than a double tap can span:
         * that tap is stale, not a clear or a toggle now. */
        classifier.pending = false;
    }
    /* A live call's head is moving under the finger (Listening and
     * Speaking poses), so its taps may drift across all three zones. */
    bool in_call = muse_voice_in_call();
    bool was_down = touch.down;
    int samples = touch.samples, peak = touch.peak;
    int span = was_down ? touch.max_zone - touch.min_zone : 0;
    int64_t down_since = touch.down_since_us;
    bool tap = sc_top_touch_tap(&touch, output, now, in_call);
    if (was_down && !touch.down && peak >= 2) {
        /* Every firm contact's verdict, so a double tap that does
         * not toggle says why in the log instead of failing silent. */
        ESP_LOGI(TAG, "top touch contact: %s (samples %d, peak %d, zones %d, %lld ms%s)",
                 tap ? "tap" : "not a tap", samples, peak, span + 1,
                 (long long)((now - down_since) / 1000), in_call ? ", in call" : "");
    }
#if CONFIG_MUSE_REALTIME_VOICE
    sc_top_tap_action_t action = sc_top_tap_classify(&classifier, tap, touch.down_since_us,
                                                     touch.down, touch.down_since_us, now);
    if (action == SC_TOP_TAP_DOUBLE) {
        bool asked = muse_input_call_toggle();
        ESP_LOGI(TAG, "top touch double tap: %s", asked ? "call toggled" : "call not toggled");
    } else if (action == SC_TOP_TAP_SINGLE) {
        top_tap_single();
    }
#else
    (void)classifier;
    if (tap) {
        top_tap_single();
    }
#endif
}

/* One colour per LED: the PY32's LED RAM holds an RGB565 word per LED, so
 * the celebration rainbow addresses all 12 individually in one write. */
static esp_err_t stackchan_set_leds_frame(const uint8_t rgb[PY32_LED_COUNT][3])
{
    if (!s_py32_dev) {
        return ESP_ERR_INVALID_STATE;
    }
    /* The per-LED overlay (job approval: red on LED 0) rides on every
     * frame, so state animations and the explicit yellow/green colour
     * keep the other eleven LEDs. It waits under the celebration
     * rainbow, which owns all twelve, and never lights a dark or
     * powering-off head. Quiet hours dim it to the same cap. */
    uint8_t frame[PY32_LED_COUNT][3];
    memcpy(frame, rgb, sizeof(frame));
    typeof(s_led_overlay.led) overlays;
    taskENTER_CRITICAL(&s_muse_lock);
    bool overlay = led_overlay_any_locked() && !s_muse_low &&
                   !(s_muse_head.running && s_muse_head.cur.kind == SC_MOVE_CELEBRATE) &&
                   atomic_load(&s_motion_req) == 0;
    memcpy(overlays, s_led_overlay.led, sizeof(overlays));
    taskEXIT_CRITICAL(&s_muse_lock);
    if (overlay && !muse_state_asleep() && muse_state_mode(NULL) != MUSE_MODE_OFF) {
        bool quiet = muse_settings_quiet_hours_active();
        for (int i=0;i<PY32_LED_COUNT;i++) if (overlays[i].on) {
            int r=overlays[i].r,g=overlays[i].g,b=overlays[i].b;
            if (quiet) { int max=r>g?(r>b?r:b):(g>b?g:b); if(max>QUIET_LED_MAX){r=r*QUIET_LED_MAX/max;g=g*QUIET_LED_MAX/max;b=b*QUIET_LED_MAX/max;} }
            frame[i][0]=(uint8_t)r; frame[i][1]=(uint8_t)g; frame[i][2]=(uint8_t)b;
        }
    }
    uint8_t ram[PY32_LED_COUNT * 2];
    for (int i = 0; i < PY32_LED_COUNT; i++) {
        uint16_t c565 = ((frame[i][0] & 0xF8) << 8) | ((frame[i][1] & 0xFC) << 3) | (frame[i][2] >> 3);
        ram[i * 2] = (uint8_t)(c565 & 0xFF);
        ram[i * 2 + 1] = (uint8_t)((c565 >> 8) & 0xFF);
    }
    /* The PY32 shares I2C with the PMU, touch panel and codecs. The
     * motion loop renders at 25 Hz, but an identical RGB565 frame does
     * not need another bus transaction and WS2812 refresh every loop:
     * refresh it four times a second instead. Changed frames go at
     * once, so state colours and animation edges stay responsive. */
    static uint8_t last_ram[PY32_LED_COUNT * 2];
    static int64_t last_write_us;
    static bool have_last;
    int64_t now = esp_timer_get_time();
    if (s_led_dedupe && have_last && !memcmp(ram, last_ram, sizeof(ram)) &&
        now - last_write_us < 250000) {
        taskENTER_CRITICAL(&s_timing_lock);
        s_timing.led_deduped++;
        taskEXIT_CRITICAL(&s_timing_lock);
        return ESP_OK;
    }
    esp_err_t err = py32_write_reg(PY32_REG_LED_RAM_START, ram, sizeof(ram));
    /* Trigger refresh: bit 6 of REG_LED_CFG */
    if (err == ESP_OK) {
        err = py32_write_reg8(PY32_REG_LED_CFG, (PY32_LED_COUNT & 0x3F) | (1 << 6));
    }
    if (err == ESP_OK) {
        memcpy(last_ram, ram, sizeof(ram));
        last_write_us = now;
        have_last = true;
    } else {
        s_led_write_failures++;
        have_last = false;   /* retry the same frame next loop */
    }
    timing_add(&s_timing.led, esp_timer_get_time() - now);
    return err;
}

static esp_err_t stackchan_set_leds_rgb(uint8_t r, uint8_t g, uint8_t b)
{
    uint8_t rgb[PY32_LED_COUNT][3];
    for (int i = 0; i < PY32_LED_COUNT; i++) {
        rgb[i][0] = r;
        rgb[i][1] = g;
        rgb[i][2] = b;
    }
    return stackchan_set_leds_frame(rgb);
}

/* Between the motion task's writes: parked while a power-off holds the servo
 * bus and the LEDs (s_motion_req). It acknowledges each request word it loads
 * and goes on only once the word is 0. Returns the last word it parked on;
 * 0: it didn't park. */
static unsigned motion_park(void)
{
    unsigned req = atomic_load(&s_motion_req), parked = 0;
    while (req) {
        parked = req;
        muse_cancel();   /* Muse's moves and light end with a power-off, before it may write */
        atomic_store(&s_motion_ack, req);   /* this word, the one it parks on */
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);   /* the power-off writes now; it wakes us if it fails */
        req = atomic_load(&s_motion_req);
    }
    return parked;
}

/* -------------------------------------------------------------------------
 * Muse's head moves and light (stackchan_commands.h)
 * ------------------------------------------------------------------------- */

/* Under s_muse_lock: ends the plans (the light too, if light), true if one was on. */
static bool muse_cancel_locked(bool light)
{
    atomic_fetch_add(&s_muse_gen, 1);
    bool on = sc_head_busy(&s_muse_head) || (light && s_muse_light.on);
    if (s_animation.on) {
        s_animation.on = false;
        atomic_store(&s_animation_ended, true);
    }
    sc_head_cancel(&s_muse_head);
    if (light) {
        /* The per-LED overlay is not cancelled here: screen sleep, a low
         * battery and stale plans suppress it in the frame writer, and
         * it returns on wake. Only a top tap, hold expiry, an explicit
         * clear or the power-off path ends it. */
        sc_light_cancel(&s_muse_light);
    }
    return on;
}

static void muse_log_cancel(bool on, bool light, const char *why)
{
    if (on) {
        SCDIAG("anim_stop", "why=\"%s\" light=%d mode=%d call_view=%d mic_ring=%d",
               why, (int)light, (int)muse_state_mode(NULL),
               (int)muse_voice_call_view(), (int)muse_mic_ring_on());
    }
}

/* Ends Muse's moves and light at once (a power-off). The light's end comes
 * out of the next muse_light(). */
static void muse_cancel(void)
{
    taskENTER_CRITICAL(&s_muse_lock);
    bool on = muse_cancel_locked(true);
    for (int i=0;i<PY32_LED_COUNT;i++) s_led_overlay.led[i].on=false;
    s_led_overlay.dirty = true;
    taskEXIT_CRITICAL(&s_muse_lock);
    s_muse_pose_tries = 0;   /* the next move asks the servos from its first try */
    muse_log_cancel(on, true, "a power-off");
}

static bool muse_head_still(muse_mode_t mode);

/* Ends Muse's head moves if it listens (muse_head_still), decided under the plans' lock with the state as it is
 * now, as the commands are taken: a talk that ended meanwhile leaves a move taken after it. True if it listens. */
static bool muse_cancel_if_still(void)
{
    taskENTER_CRITICAL(&s_muse_lock);
    bool still = muse_head_still(muse_state_mode(NULL));
    bool on = still && muse_cancel_locked(false);
    taskEXIT_CRITICAL(&s_muse_lock);
    muse_log_cancel(on, false, "listening");
    return still;
}

/* Muse's pose for now, while a plan has the head (sc_head_step): from the
 * last goals while torque holds them, else (torque off when the move came,
 * even if the mode has taken torque since) from where both servos say they
 * are (the head may have been moved by hand meanwhile), asked again next
 * loop while one doesn't answer, MUSE_POSE_TRIES loops at most. A move queued
 * after that question waits for the next loop's. */
static bool muse_head(int64_t now, bool torque, int last_yaw, int last_pitch, int auto_yaw, int auto_pitch,
                      int *yaw, int *pitch, unsigned *gen)
{
    static unsigned tries_gen;   /* the plans the pose tries are for: a cancel since starts them again */
    taskENTER_CRITICAL(&s_muse_lock);
    bool needs = sc_head_needs_pose(&s_muse_head);
    unsigned g = atomic_load(&s_muse_gen);
    taskEXIT_CRITICAL(&s_muse_lock);
    if (g != tries_gen) {
        tries_gen = g;
        s_muse_pose_tries = 0;
        s_muse_fresh = false;
    }
    if (!needs) {
        s_muse_pose_tries = 0;
        s_muse_fresh = false;
    } else if (!torque) {
        s_muse_fresh = true;   /* until it starts, even if the mode takes torque meanwhile */
    }
    int head_yaw = last_yaw, head_pitch = last_pitch;
    bool yaw_read = false, pitch_read = false;   /* which came from the servos' feedback */
    if (needs && s_muse_fresh) {
        int pos, load, current;
        if (scs_read_feedback(SERVO_ID_YAW, &pos, &load, &current)) {
            head_yaw = pos;
            yaw_read = true;
        }
        if (scs_read_feedback(SERVO_ID_PITCH, &pos, &load, &current)) {
            head_pitch = pos;
            pitch_read = true;
        }
        bool answered = yaw_read && pitch_read;
        if (!answered && ++s_muse_pose_tries < MUSE_POSE_TRIES) {
            return false;
        }
        if (!answered) {
            ESP_LOGW(TAG, "Muse's move: the %s servo didn't say where it is; its last goal instead",
                     !yaw_read && !pitch_read ? "yaw and pitch" : !yaw_read ? "yaw" : "pitch");
        }
    }
    s_muse_pose_tries = 0;
    taskENTER_CRITICAL(&s_muse_lock);
    if (atomic_load(&s_muse_gen) != g) {
        /* Cancelled during the servos' reads (a wake, say): the reads were for the old plans; the new ones start
         * next loop, from their own reads. */
        taskEXIT_CRITICAL(&s_muse_lock);
        return false;
    }
    bool on = false;
    unsigned starts = s_muse_head.starts;
    /* The plan's pitch window is the stall limits': its moves set out from, play inside and end where the head can
     * go, not where a stall stopped it short of. */
    s_muse_head.win.pitch.min = s_pitch_stall.runtime_min;
    s_muse_head.win.pitch.max = s_pitch_stall.runtime_max;
    if (needs || torque || !sc_head_needs_pose(&s_muse_head)) {
        on = sc_head_step(&s_muse_head, now, head_yaw, head_pitch, auto_yaw, auto_pitch, yaw, pitch);
    }
    *gen = atomic_load(&s_muse_gen);   /* this frame's plans: a cancel after it drops the frame */
    bool started = s_muse_head.starts != starts;
    int kind = (int)s_muse_head.cur.kind, from_yaw = s_muse_head.from_yaw, from_pitch = s_muse_head.from_pitch;
    int queue_n = s_muse_head.n;
    bool running = s_muse_head.running, blending = s_muse_head.blending;
    taskEXIT_CRITICAL(&s_muse_lock);
    if (started) {
        SCDIAG("servo_move_start", "kind=%d from_yaw=%d from_pitch=%d yaw_read=%d pitch_read=%d queue=%d running=%d blending=%d call_view=%d mic_ring=%d",
               kind, from_yaw, from_pitch, (int)yaw_read, (int)pitch_read,
               queue_n, (int)running, (int)blending,
               (int)muse_voice_call_view(), (int)muse_mic_ring_on());
    }
    static bool had;
    if (had && !on) {
        SCDIAG("servo_moves_done", "last_yaw=%d last_pitch=%d queue=%d call_view=%d mic_ring=%d",
               last_yaw, last_pitch, queue_n, (int)muse_voice_call_view(),
               (int)muse_mic_ring_on());
    }
    had = on;
    return on;
}

/* Something else turned the LEDs off: Muse's colour, if it's on, goes back up at the next muse_light(). */
static void muse_light_redraw(void)
{
    taskENTER_CRITICAL(&s_muse_lock);
    sc_light_redraw(&s_muse_light);
    taskEXIT_CRITICAL(&s_muse_lock);
}

/* The LEDs dark: true once the write went; until then s_leds_black_unsent. A Muse colour still on shows again
 * at its next muse_light(). */
static bool leds_black(void)
{
    bool ok = stackchan_set_leds_rgb(0, 0, 0) == ESP_OK;
    s_leds_black_unsent = !ok;
    if (ok && s_muse_lit) {
        s_muse_lit = false;
        muse_light_redraw();
    }
    return ok;
}

/* Quiet hours: every LED colour is capped dim, with its hue kept.
 * The scale rounds rather than truncates: at a cap of 8, truncation
 * turned Purrito orange's green channel from 3.8 to 3 and thinking
 * purple's from 1.7 to 1, which read as a different colour. */
static void quiet_dim_rgb(uint8_t *r, uint8_t *g, uint8_t *b)
{
    if (!muse_settings_quiet_hours_active()) return;
    int max = *r > *g ? (*r > *b ? *r : *b) : (*g > *b ? *g : *b);
    if (max <= QUIET_LED_MAX) return;
    *r = (uint8_t)((*r * QUIET_LED_MAX + max / 2) / max);
    *g = (uint8_t)((*g * QUIET_LED_MAX + max / 2) / max);
    *b = (uint8_t)((*b * QUIET_LED_MAX + max / 2) / max);
}

/* A pattern's colour (or its black): once it goes, the LEDs show neither Muse's colour nor a pending black. */
static void leds_pattern(uint8_t r, uint8_t g, uint8_t b)
{
    quiet_dim_rgb(&r, &g, &b);
    if (stackchan_set_leds_rgb(r, g, b) == ESP_OK) {
        s_muse_lit = false;
        s_leds_black_unsent = false;
    }
}

/* A per-LED pattern frame, quiet-dimmed by one scale for the whole
 * frame. Dimming each LED to the cap on its own would flatten a
 * travelling chase to one brightness; the shared scale keeps its
 * shape and hue at the dimmest visible step. */
static void leds_frame_pattern(uint8_t rgb[PY32_LED_COUNT][3])
{
    if (muse_settings_quiet_hours_active()) {
        int max = 0;
        for (int i = 0; i < PY32_LED_COUNT; i++) {
            for (int c = 0; c < 3; c++) {
                if (rgb[i][c] > max) max = rgb[i][c];
            }
        }
        if (max > QUIET_LED_MAX) {
            for (int i = 0; i < PY32_LED_COUNT; i++) {
                for (int c = 0; c < 3; c++) {
                    rgb[i][c] = (uint8_t)((rgb[i][c] * QUIET_LED_MAX + max / 2) / max);
                }
            }
        }
    }
    if (stackchan_set_leds_frame(rgb) == ESP_OK) {
        s_muse_lit = false;
        s_leds_black_unsent = false;
    }
}

/* Muse's colour for this loop, written once each time it's set (or redrawn), again next loop while the write
 * fails. Once it's off (ended or cancelled), LEDs still showing it go dark, written again each loop until the
 * write goes, unless the patterns draw their own this loop (others_draw). SC_LIGHT_SHOW and SC_LIGHT_HOLD: the
 * patterns leave the LEDs alone. */
static sc_light_step_t muse_light(int64_t now, bool others_draw, bool suppress_show)
{
    static bool quiet_was;
    bool quiet = muse_settings_quiet_hours_active();
    if (quiet != quiet_was) {
        quiet_was = quiet;
        muse_light_redraw();   /* a held colour re-writes dim, or bright again after quiet */
    }
    uint8_t rgb[3];
    taskENTER_CRITICAL(&s_muse_lock);
    sc_light_step_t step = sc_light_step(&s_muse_light, now, rgb);
    taskEXIT_CRITICAL(&s_muse_lock);
    static bool failed_logged;
    if ((step == SC_LIGHT_SHOW || step == SC_LIGHT_HOLD) && suppress_show) {
        /* A named or state animation owns the LEDs. Hold the explicit
         * colour underneath it and show it when that owner ends. */
        muse_light_redraw();
        return SC_LIGHT_HOLD;
    }
    if (step == SC_LIGHT_SHOW) {
        s_muse_lit = true;   /* some of it may show, whatever the write says */
        quiet_dim_rgb(&rgb[0], &rgb[1], &rgb[2]);
        esp_err_t err = stackchan_set_leds_rgb(rgb[0], rgb[1], rgb[2]);
        if (err != ESP_OK) {
            muse_light_redraw();   /* again next loop */
            if (!failed_logged) {
                ESP_LOGW(TAG, "Muse's colour: the LED write failed (%s); trying again", esp_err_to_name(err));
                failed_logged = true;
            }
        } else {
            s_leds_black_unsent = false;
            failed_logged = false;
            taskENTER_CRITICAL(&s_muse_lock);
            bool first = !s_muse_shown_logged;
            s_muse_shown_logged = true;
            taskEXIT_CRITICAL(&s_muse_lock);
            if (first) {
                ESP_LOGI(TAG, "Muse's colour shown: %u,%u,%u", rgb[0], rgb[1], rgb[2]);
            }
        }
    } else if (step != SC_LIGHT_HOLD && s_muse_lit && !others_draw) {
        (void)leds_black();   /* the patterns' own write clears it when they draw */
    }
    if (step == SC_LIGHT_END) {
        ESP_LOGI(TAG, "Muse's colour ended");
    }
    return step;
}

/* The screen dark: Muse's colour never shows, and LEDs that may still show a colour (Muse's, or a black that
 * didn't go) go dark, written again each loop until the write goes. A colour that's still on shows again once
 * the screen is back. */
static void muse_light_dark(void)
{
    if (s_muse_lit || s_leds_black_unsent) {
        (void)leds_black();
    }
}

/* The head stays still while Stack-Chan listens: from a talk press (the mic ring is on while the mic captures for
 * it, from the press, before the mode turns to listening) to its end, and while the mode is listening. */
static bool muse_head_still(muse_mode_t mode)
{
    return mode == MUSE_MODE_LISTENING || muse_mic_ring_on();
}

/* The screen dark, off, a power-off asked or listening since this loop looked, or the frame's plans cancelled
 * since (gen): the frame doesn't go. A stop it sees ends the frame's plans there and then (the head's for a talk,
 * both for the rest), under the lock and only if they're still the frame's, so a stop that is over by the next loop
 * doesn't leave them to resume. */
static bool muse_stale(unsigned gen)
{
    taskENTER_CRITICAL(&s_muse_lock);
    muse_mode_t mode = muse_state_mode(NULL);
    bool dark = muse_state_asleep() || mode == MUSE_MODE_OFF || atomic_load(&s_motion_req);
    bool still = muse_head_still(mode), moved = atomic_load(&s_muse_gen) != gen, ended = false;
    if (!moved && (dark || still)) {
        ended = muse_cancel_locked(dark);
    }
    taskEXIT_CRITICAL(&s_muse_lock);
    muse_log_cancel(ended, dark, dark ? "the screen went dark" : "listening");
    return dark || still || moved;
}

/* Why Muse can't move the head (head) or light the LEDs now; NULL: it can.
 * The battery's verdict and a power-off are checked again with the plan's
 * lock as it's queued. */
static const char *muse_refusal(bool head)
{
    if (s_body_fault) {
        return "the body's power couldn't be confirmed at start-up: head and light commands are off until the next boot";
    }
    if (!s_py32_dev) {
        return "no Stack-Chan base answered at start-up: the CoreS3 runs on its own";
    }
    if (!s_motion_task) {
        return "Stack-Chan's motion task didn't start: head and light commands are off this boot";
    }
    if (head && !s_servos_ready) {
        return "the servos are off this boot";
    }
    if (!head && !s_body_5v) {
        return "the LEDs have no power: the body's 5 V didn't come on at start-up";
    }
    muse_mode_t mode = muse_state_mode(NULL);
    if (atomic_load(&s_motion_req) || mode == MUSE_MODE_OFF) {
        return "Stack-Chan is powering off";
    }
    taskENTER_CRITICAL(&s_muse_lock);
    bool low = s_muse_low;
    taskEXIT_CRITICAL(&s_muse_lock);
    if (low) {
        return MUSE_LOW_BATTERY;
    }
    if (head && muse_settings_quiet_hours_active()) {
        return "quiet hours: head moves are paused (dim, minimal output; Hey Muse still listens)";
    }
    if (head && muse_head_still(mode)) {
        return MUSE_LISTENING;
    }
    return NULL;
}

/* A dark screen wakes for Muse's command, as for a touch. What was planned before it went dark ends first (the motion
 * task may not have seen it dark yet), so no frame of it plays once the screen is awake. */
static void muse_wake(void)
{
    if (!muse_state_asleep()) {
        return;
    }
    taskENTER_CRITICAL(&s_muse_lock);
    bool ended = muse_cancel_locked(true);
    taskEXIT_CRITICAL(&s_muse_lock);
    muse_log_cancel(ended, true, "the screen was dark");
    muse_state_set_asleep(false);
}

static esp_err_t stackchan_move_gen(stackchan_move_kind_t kind, int yaw_deg, int pitch_deg, int move_ms,
                                    int hold_ms, int count, stackchan_move_result_t *out, const char **why,
                                    unsigned gen, bool check_gen, bool replace_animation)
{
    static const sc_move_kind_t kinds[] = {
        [STACKCHAN_LOOK] = SC_MOVE_LOOK, [STACKCHAN_NOD] = SC_MOVE_NOD,
        [STACKCHAN_SHAKE] = SC_MOVE_SHAKE, [STACKCHAN_LOOK_AROUND] = SC_MOVE_LOOK_AROUND,
        [STACKCHAN_CELEBRATE] = SC_MOVE_CELEBRATE,
    };
    *why = NULL;
    if ((unsigned)kind >= sizeof(kinds) / sizeof(kinds[0])) {
        *why = "no such move";
        return ESP_ERR_INVALID_ARG;
    }
    const char *no = muse_refusal(true);
    if (no) {
        *why = no;
        return ESP_ERR_INVALID_STATE;
    }
    if (kind == STACKCHAN_CELEBRATE && !s_body_5v) {
        *why = "the LEDs have no power: the body's 5 V didn't come on at start-up";
        return ESP_ERR_INVALID_STATE;
    }
    /* The advertised range (inside the servos' window), in whole degrees. */
    int yaw = clamp_int(yaw_deg, -STACKCHAN_YAW_LIMIT_DEG, STACKCHAN_YAW_LIMIT_DEG);
    int pitch = clamp_int(pitch_deg, -STACKCHAN_PITCH_DOWN_DEG, STACKCHAN_PITCH_UP_DEG);
    sc_move_t m = {
        .kind = kinds[kind],
        .yaw = clamp_int(YAW_CENTER + sc_deg_to_steps(yaw), YAW_MIN, YAW_MAX),
        .pitch = clamp_int(PITCH_CENTER + sc_deg_to_steps(pitch), PITCH_MIN, PITCH_MAX),
        .move_ms = clamp_int(move_ms, 1, 10000),
        .hold_ms = clamp_int(hold_ms, 0, 600000),
        .count = clamp_int(count, 1, 5),
    };
    taskENTER_CRITICAL(&s_muse_lock);
    bool full = !(replace_animation && s_animation.on) && !sc_head_has_room(&s_muse_head);
    taskEXIT_CRITICAL(&s_muse_lock);
    if (full) {
        *why = "busy: four moves are waiting already";
        return ESP_ERR_NO_MEM;
    }
    /* Outside the spinlock below: first use may read NVS, always the clock.
     * Refused before muse_wake(): quiet output stays dim/minimal, and a
     * quiet start racing the queue is caught by the motion task's cancel. */
    bool quiet = muse_settings_quiet_hours_active();
    if (quiet) {
        *why = "quiet hours: head moves are paused (dim, minimal output; Hey Muse still listens)";
        return ESP_ERR_INVALID_STATE;
    }
    muse_wake();   /* Muse asked: the screen wakes, as for a touch */
    int starts = 0;
    taskENTER_CRITICAL(&s_muse_lock);
    muse_mode_t mode = muse_state_mode(NULL);   /* as it queues: listening or the goodbye may have begun */
    bool low = s_muse_low, off = atomic_load(&s_motion_req) != 0 || mode == MUSE_MODE_OFF;
    bool listening = muse_head_still(mode);
    /* An animation's moves queue only if nothing cancelled or replaced
     * it since it was armed (a top tap, say): the generation is checked
     * here, inside the lock at push time, so the cancel cannot land
     * between the check and the push. */
    bool cancelled = check_gen && atomic_load(&s_muse_gen) != gen;
    bool can_queue = !low && !off && !listening && !quiet && !cancelled;
    if (can_queue && replace_animation && s_animation.on) {
        /* An explicit move is the next animation: it replaces a
         * Developer preview instead of queueing behind it while the
         * preview's LED timeline keeps drawing. */
        (void)muse_cancel_locked(false);
    }
    bool queued = can_queue &&
                  sc_head_push(&s_muse_head, m, esp_timer_get_time(), &starts);
    int queue_n = s_muse_head.n;
    bool running = s_muse_head.running;
    taskEXIT_CRITICAL(&s_muse_lock);
    if (cancelled) {
        *why = "the animation was stopped";
        return ESP_ERR_INVALID_STATE;
    }
    if (low || off || listening || quiet) {
        *why = low ? MUSE_LOW_BATTERY : off ? "Stack-Chan is powering off" : quiet
                   ? "quiet hours: head moves are paused (dim, minimal output; Hey Muse still listens)"
                   : MUSE_LISTENING;
        return ESP_ERR_INVALID_STATE;
    }
    if (!queued) {
        *why = "busy: four moves are waiting already";
        return ESP_ERR_NO_MEM;
    }
    if (out) {
        out->yaw_deg = yaw;
        out->pitch_deg = pitch;
        out->clamped = kind == STACKCHAN_LOOK && (yaw != yaw_deg || pitch != pitch_deg);
        out->starts_in_ms = starts;
        out->duration_ms = sc_move_duration_ms(&m);
    }
    SCDIAG("servo_move_queued", "kind=%d yaw=%d pitch=%d count=%d starts_in_ms=%d queue=%d running=%d mode=%d call_view=%d mic_ring=%d",
           (int)kind, m.yaw, m.pitch, m.count, starts, queue_n, (int)running,
           (int)muse_state_mode(NULL), (int)muse_voice_call_view(),
           (int)muse_mic_ring_on());
    return ESP_OK;
}

esp_err_t stackchan_move(stackchan_move_kind_t kind, int yaw_deg, int pitch_deg, int move_ms, int hold_ms, int count,
                         stackchan_move_result_t *out, const char **why)
{
    return stackchan_move_gen(kind, yaw_deg, pitch_deg, move_ms, hold_ms, count, out, why, 0, false, true);
}

/* A colour level scaled to MUSE_LIGHT_MAX, and a dim one no dimmer than the LEDs' RGB565 step (least). */
static int muse_light_level(int v, int least)
{
    v = clamp_int(v, 0, 255);
    int scaled = v * MUSE_LIGHT_MAX / 255;
    return v > 0 && scaled < least ? least : scaled;
}

esp_err_t stackchan_lights(int r, int g, int b, int hold_ms, const char **why)
{
    *why = NULL;
    const char *no = muse_refusal(false);
    if (no) {
        *why = no;
        return ESP_ERR_INVALID_STATE;
    }
    bool quiet = muse_settings_quiet_hours_active();
    if (hold_ms > 0 && !quiet) {
        muse_wake();   /* in quiet the colour shows dim without lighting the screen */
    }
    /* Red and blue keep 5 bits in RGB565, green 6. */
    r = muse_light_level(r, 8);
    g = muse_light_level(g, 4);
    b = muse_light_level(b, 8);
    taskENTER_CRITICAL(&s_muse_lock);
    muse_mode_t mode = muse_state_mode(NULL);   /* as it's set: the goodbye may have begun */
    bool low = s_muse_low, off = atomic_load(&s_motion_req) != 0 || mode == MUSE_MODE_OFF;
    if (!low && !off) {
        sc_light_set(&s_muse_light, (uint8_t)r, (uint8_t)g, (uint8_t)b, hold_ms, esp_timer_get_time());
        s_muse_shown_logged = false;
    }
    taskEXIT_CRITICAL(&s_muse_lock);
    if (low || off) {
        *why = low ? MUSE_LOW_BATTERY : "Stack-Chan is powering off";
        return ESP_ERR_INVALID_STATE;
    }
    ESP_LOGI(TAG, "Muse's colour %d,%d,%d asked for %d ms%s", r, g, b, hold_ms,
             quiet ? " (quiet hours: shown dim)" : "");
    return ESP_OK;
}

/* One LED in its own colour over the rest: the job-approval light is
 * red on LED 0 only, separate from the yellow Feed colour and the green
 * GitHub colour, which keep the other eleven LEDs. hold_ms 0 clears it
 * now; a negative hold keeps it until cleared. The celebration rainbow
 * still owns all twelve while it dances, and the overlay returns after. */
esp_err_t stackchan_lights_led(int led, int r, int g, int b, int hold_ms, const char **why)
{
    *why = NULL;
    if (led < 0 || led >= PY32_LED_COUNT) {
        *why = "led is 0 to 11";
        return ESP_ERR_INVALID_ARG;
    }
    const char *no = muse_refusal(false);
    if (no) {
        *why = no;
        return ESP_ERR_INVALID_STATE;
    }
    bool quiet = muse_settings_quiet_hours_active();
    if (hold_ms != 0 && !quiet) {
        muse_wake();
    }
    r = muse_light_level(r, 8);
    g = muse_light_level(g, 4);
    b = muse_light_level(b, 8);
    taskENTER_CRITICAL(&s_muse_lock);
    muse_mode_t mode = muse_state_mode(NULL);
    bool low = s_muse_low, off = atomic_load(&s_motion_req) != 0 || mode == MUSE_MODE_OFF;
    if (!low && !off) {
        s_led_overlay.dirty = true;
        s_led_overlay.led[led].on = hold_ms != 0;
        s_led_overlay.led[led].r = (uint8_t)r;
        s_led_overlay.led[led].g = (uint8_t)g;
        s_led_overlay.led[led].b = (uint8_t)b;
        s_led_overlay.led[led].until_us = hold_ms > 0 ? esp_timer_get_time() + (int64_t)hold_ms * 1000 : 0;
    }
    taskEXIT_CRITICAL(&s_muse_lock);
    if (low || off) {
        *why = low ? MUSE_LOW_BATTERY : "Stack-Chan is powering off";
        return ESP_ERR_INVALID_STATE;
    }
    ESP_LOGI(TAG, "LED %d overlay %d,%d,%d asked for %d ms%s", led, r, g, b, hold_ms,
             quiet ? " (quiet hours: shown dim)" : "");
    return ESP_OK;
}

/* One registered animation: cancel what the head was doing and start
 * its timeline. Queued animations then queue the descriptor's head
 * steps. Pose-driven animations queue nothing: the motion task
 * renders the descriptor's canonical pose timeline, the same one
 * the live state uses, and blends back to centre at the end. There
 * is no per-animation switch here: registry.c declares it all. */
esp_err_t stackchan_animation_run(const sc_animation_descriptor_t *animation,
                                  const char **why)
{
    *why = NULL;
    /* Only registry descriptors run: the motion task dereferences the
     * descriptor later, so a caller's stack descriptor must never be
     * stored. Add the animation to registry.c and run it by ID. */
    bool registered = false;
    for (int i = 0; animation && i < sc_animation_registry_count(); i++) {
        registered |= sc_animation_registry_at(i) == animation;
    }
    bool pose_driven = animation && animation->live_pose;
    if (!registered || !animation->id || animation->duration_ms <= 0 ||
        (pose_driven
             ? animation->step_count != 0 || animation->return_to_default ||
                   animation->entry_ms <= 0 ||
                   animation->pose_hold_ms < animation->entry_ms ||
                   animation->pose_hold_ms >= animation->duration_ms
             : !animation->steps || animation->step_count < 1 ||
                   animation->step_count > SC_MOVES_MAX ||
                   (animation->return_to_default &&
                    animation->step_count >= SC_MOVES_MAX))) {
        *why = "no such animation";
        return ESP_ERR_INVALID_ARG;
    }
    for (int i = 0; i < animation->step_count; i++) {
        if ((unsigned)animation->steps[i].kind > SC_ANIMATION_STEP_CELEBRATE) {
            *why = "no such animation step";
            return ESP_ERR_INVALID_ARG;
        }
    }
    const char *no = muse_refusal(true);
    if (!no && !s_body_5v) {
        no = "the LEDs have no power: the body's 5 V didn't come on at start-up";
    }
    if (no) {
        *why = no;
        return ESP_ERR_INVALID_STATE;
    }
    muse_wake();   /* before arming: waking cancels old plans, not this one */
    taskENTER_CRITICAL(&s_muse_lock);
    const char *prev_anim_id = s_animation.on && s_animation.descriptor
                                   ? s_animation.descriptor->id : "-";
    bool ended = muse_cancel_locked(false);
    s_animation.on = true;
    s_animation.descriptor = animation;
    s_animation.start_us = esp_timer_get_time();
    atomic_store(&s_animation_ended, false);
    unsigned gen = atomic_load(&s_muse_gen);
    taskEXIT_CRITICAL(&s_muse_lock);
    muse_log_cancel(ended, false, "an animation replaces it");

    static const stackchan_move_kind_t kinds[] = {
        [SC_ANIMATION_STEP_LOOK] = STACKCHAN_LOOK,
        [SC_ANIMATION_STEP_NOD] = STACKCHAN_NOD,
        [SC_ANIMATION_STEP_SHAKE] = STACKCHAN_SHAKE,
        [SC_ANIMATION_STEP_CELEBRATE] = STACKCHAN_CELEBRATE,
    };
    esp_err_t err = ESP_OK;
    for (int i = 0; err == ESP_OK && i < animation->step_count; i++) {
        const sc_animation_step_t *step = &animation->steps[i];
        err = stackchan_move_gen(kinds[step->kind], step->yaw_deg, step->pitch_deg,
                                 step->move_ms, step->hold_ms, step->count,
                                 NULL, why, gen, true, false);
    }
    if (err == ESP_OK && animation->return_to_default) {
        err = stackchan_move_gen(STACKCHAN_LOOK, 0, 0, 600, 0, 1,
                                 NULL, why, gen, true, false);
    }
    if (err != ESP_OK) {
        taskENTER_CRITICAL(&s_muse_lock);
        /* A successor may have replaced this animation while it was
         * queueing; never cancel the successor for this failure. */
        bool cancelled = atomic_load(&s_muse_gen) == gen && s_animation.on &&
                         s_animation.descriptor == animation &&
                         muse_cancel_locked(false);
        taskEXIT_CRITICAL(&s_muse_lock);
        muse_log_cancel(cancelled, false, "the animation could not queue");
        return err;
    }
    SCDIAG("anim_start", "id=%s prev_id=%s pose_driven=%d steps=%d duration_ms=%d gen=%u mode=%d call_view=%d mic_ring=%d",
           animation->id, prev_anim_id, (int)pose_driven,
           animation->step_count, animation->duration_ms, gen,
           (int)muse_state_mode(NULL), (int)muse_voice_call_view(),
           (int)muse_mic_ring_on());
    return ESP_OK;
}

esp_err_t stackchan_animation_run_id(const char *id, const char **why)
{
    const sc_animation_descriptor_t *animation = sc_animation_registry_find(id);
    if (!animation) {
        *why = "no such animation";
        return ESP_ERR_INVALID_ARG;
    }
    return stackchan_animation_run(animation, why);
}

/* The queued look's cosine ease, shared by every pose blend so a
 * Developer preview and the live state travel the same way. */
static float animation_ease(int64_t elapsed_ms, int duration_ms)
{
    if (elapsed_ms <= 0) return 0.0f;
    if (elapsed_ms >= duration_ms) return 1.0f;
    float x = (float)elapsed_ms / (float)duration_ms;
    return (1.0f - cosf(3.14159265f * x)) * 0.5f;
}

static int animation_lerp(int from, int to, float ease)
{
    float v = (float)from + ((float)to - (float)from) * ease;
    return (int)lroundf(v);
}

/* A pose-driven animation's head target elapsed_ms in, blending from
 * the pose it started in over entry_ms. With preview_return, the
 * last part of duration_ms blends back to the default pose; a live
 * state passes false and holds or repeats its timeline instead. */
static void animation_pose_target(const sc_animation_descriptor_t *animation,
                                  int64_t elapsed_ms, int start_yaw, int start_pitch,
                                  bool preview_return, int *target_yaw, int *target_pitch)
{
    float yaw_deg = 0.0f, pitch_deg = 0.0f;
    int64_t pose_ms = elapsed_ms;
    if (preview_return && elapsed_ms >= animation->pose_hold_ms) {
        pose_ms = animation->pose_hold_ms;
    }
    animation->live_pose(pose_ms, &yaw_deg, &pitch_deg);
    int pose_yaw = YAW_CENTER +
                   (int)lroundf(yaw_deg * (float)SC_STEPS_PER_5_DEG / 5.0f);
    int pose_pitch = PITCH_CENTER +
                     (int)lroundf(pitch_deg * (float)SC_STEPS_PER_5_DEG / 5.0f);
    if (preview_return && elapsed_ms >= animation->pose_hold_ms) {
        float ease = animation_ease(elapsed_ms - animation->pose_hold_ms,
                                    animation->duration_ms - animation->pose_hold_ms);
        *target_yaw = animation_lerp(pose_yaw, YAW_CENTER, ease);
        *target_pitch = animation_lerp(pose_pitch, PITCH_CENTER, ease);
        return;
    }
    float ease = animation_ease(elapsed_ms, animation->entry_ms);
    *target_yaw = animation_lerp(start_yaw, pose_yaw, ease);
    *target_pitch = animation_lerp(start_pitch, pose_pitch, ease);
}

/* Hold the pose the head is actually in, once, so it does not carry
 * on to a goal sent before quiet hours or a push-to-talk press.
 * Each servo is held independently if its feedback read succeeds. */
static void hold_present_pose(int *sent_yaw, int *sent_pitch)
{
    int pos = 0, load = 0, current = 0;
    if (scs_read_feedback(SERVO_ID_YAW, &pos, &load, &current)) {
        *sent_yaw = clamp_int(pos, YAW_MIN, YAW_MAX);
        scs_write_pos(SERVO_ID_YAW, (uint16_t)*sent_yaw, 40, 0);
    }
    if (scs_read_feedback(SERVO_ID_PITCH, &pos, &load, &current)) {
        *sent_pitch = clamp_int(pos, PITCH_MIN, PITCH_MAX);
        scs_write_pos(SERVO_ID_PITCH, (uint16_t)*sent_pitch, 40, 0);
    }
}

/* The running animation's LEDs for this loop, over the mode patterns
 * and an explicit colour (which returns afterwards if still on, as
 * after the celebration rainbow). Quiet and a low battery end it. An
 * unread gauge only masks it, as it masks the rainbow: the timeline
 * runs on underneath and shows again if a reading returns in time, so
 * a gauge that goes unread on battery does not kill the animation. */
static void animation_light(int64_t now, bool lit, muse_mode_t mode, bool quiet_hours,
                            bool low_battery, bool unread)
{
    taskENTER_CRITICAL(&s_muse_lock);
    bool on = s_animation.on;
    const sc_animation_descriptor_t *animation = s_animation.descriptor;
    int64_t elapsed_ms = on ? (now - s_animation.start_us) / 1000 : 0;
    bool diag_ended = false;
    if (on && (quiet_hours || low_battery || !animation ||
               elapsed_ms >= animation->duration_ms)) {
        s_animation.on = false;
        on = false;
        diag_ended = true;
        atomic_store(&s_animation_ended, true);
    }
    taskEXIT_CRITICAL(&s_muse_lock);
    if (diag_ended) {
        SCDIAG("anim_end", "id=%s elapsed_ms=%lld duration_ms=%d quiet=%d low_battery=%d mode=%d call_view=%d mic_ring=%d",
               animation && animation->id ? animation->id : "-",
               (long long)elapsed_ms,
               animation ? animation->duration_ms : -1, (int)quiet_hours,
               (int)low_battery, (int)mode, (int)muse_voice_call_view(),
               (int)muse_mic_ring_on());
    }
    if (on && unread) {
        /* Masked dark, not frozen on its last frame. An explicit
         * colour underneath is redrawn when the animation ends. */
        leds_pattern(0, 0, 0);
        return;
    }
    if (on) {
        atomic_store(&s_animation_ended, false);
        uint8_t frame[PY32_LED_COUNT][3];
        uint8_t rgb[3];
        if (sc_animation_descriptor_frame(animation, elapsed_ms, frame)) {
            leds_frame_pattern(frame);
        } else if (sc_animation_descriptor_rgb(animation, elapsed_ms, rgb)) {
            leds_pattern(rgb[0], rgb[1], rgb[2]);
        }
        return;
    }
    if (!atomic_exchange(&s_animation_ended, false)) {
        return;
    }
    if (lit) {
        muse_light_redraw();   /* the colour it overrode, back next loop */
    } else if (mode == MUSE_MODE_IDLE) {
        (void)leds_black();
    }
}

/* -------------------------------------------------------------------------
 * Background Motion & Expressive State Animation Task
 * ------------------------------------------------------------------------- */

static const char *presentation_owner_name(sc_presentation_owner_t owner)
{
    switch (owner) {
    case SC_PRESENTATION_SAFETY: return "safety";
    case SC_PRESENTATION_CELEBRATION: return "celebration";
    case SC_PRESENTATION_DEVELOPER: return "developer";
    case SC_PRESENTATION_SPEAKING: return "speaking";
    case SC_PRESENTATION_THINKING: return "thinking";
    case SC_PRESENTATION_WAKE: return "wake";
    case SC_PRESENTATION_LISTENING: return "listening";
    case SC_PRESENTATION_EXPLICIT: return "explicit colour";
    case SC_PRESENTATION_LEGACY: return "legacy";
    }
    return "?";
}

static const char *board_mode_name(muse_mode_t mode)
{
    switch (mode) {
    case MUSE_MODE_BOOT: return "boot";
    case MUSE_MODE_IDLE: return "idle";
    case MUSE_MODE_LISTENING: return "listening";
    case MUSE_MODE_THINKING: return "thinking";
    case MUSE_MODE_SPEAKING: return "speaking";
    case MUSE_MODE_ERROR: return "error";
    case MUSE_MODE_OFF: return "off";
    default: return "?";
    }
}

static const char *board_call_view_name(muse_voice_view_t view)
{
    switch (view) {
    case MUSE_VOICE_VIEW_NONE: return "none";
    case MUSE_VOICE_VIEW_CONNECTING: return "connecting";
    case MUSE_VOICE_VIEW_READY: return "ready";
    case MUSE_VOICE_VIEW_LISTENING: return "listening";
    case MUSE_VOICE_VIEW_THINKING: return "thinking";
    case MUSE_VOICE_VIEW_WORKING: return "working";
    case MUSE_VOICE_VIEW_SPEAKING: return "speaking";
    case MUSE_VOICE_VIEW_ENDING: return "ending";
    }
    return "?";
}

/* SCDIAG: a state timeline (thinking/speaking/listening) starting
 * again. restart=1: the arc begins at its start (gap over the
 * preserve window, or first ever); restart=0: a brief flap, the
 * timeline is preserved. Motion task only. */
static void diag_servo_timeline(const char *state, bool restart, int64_t gap_ms,
                                int start_yaw, int start_pitch, muse_mode_t mode,
                                bool mic_ring)
{
    SCDIAG("servo_timeline", "state=%s action=%s gap_ms=%lld start_yaw=%d start_pitch=%d mode=%s call_view=%s mic_ring=%d in_call=%d",
           state, restart ? "restart" : "preserve", (long long)gap_ms,
           start_yaw, start_pitch, board_mode_name(mode),
           board_call_view_name(muse_voice_call_view()), (int)mic_ring,
           (int)muse_voice_in_call());
}

/* SCDIAG: a goal far from the last goal sent, in one motion loop.
 * Normal timelines and queued moves interpolate, so a step over
 * 48 steps (about 15 degrees) between loops is the
 * visible jump. Coalesced to one line per 250 ms with a suppressed
 * count, so a flapping owner cannot flood the log it is measured
 * by. Motion task only; call just before the goals are written. */
static void diag_servo_goal(sc_presentation_owner_t owner, muse_mode_t mode,
                            int target_yaw, int target_pitch,
                            int sent_yaw, int sent_pitch, bool muse_plan,
                            bool mic_ring)
{
    const int jump_steps = 48;   /* about 15 degrees in one loop */
    int dyaw = target_yaw - sent_yaw, dpitch = target_pitch - sent_pitch;
    if ((dyaw < 0 ? -dyaw : dyaw) <= jump_steps &&
        (dpitch < 0 ? -dpitch : dpitch) <= jump_steps) {
        return;
    }
    static int64_t last_us;
    static unsigned suppressed;
    int64_t now = esp_timer_get_time();
    if (last_us && now - last_us < 250000) {
        suppressed++;
        return;
    }
    last_us = now;
    SCDIAG("servo_jump", "owner=%s mode=%s call_view=%s dyaw=%d dpitch=%d from_yaw=%d from_pitch=%d to_yaw=%d to_pitch=%d muse_plan=%d mic_ring=%d in_call=%d suppressed=%u",
           presentation_owner_name(owner), board_mode_name(mode),
           board_call_view_name(muse_voice_call_view()), dyaw, dpitch,
           sent_yaw, sent_pitch, target_yaw, target_pitch, (int)muse_plan,
           (int)mic_ring, (int)muse_voice_in_call(), suppressed);
    suppressed = 0;
}

static void stackchan_motion_task(void *arg)
{
    (void)arg;
    ESP_LOGI(TAG, "Stack-Chan motion & LED task started (power-save enabled)");

    /* The boot greet is pending only for a task that starts in BOOT.
     * It is not run here: at this point the first power reading has
     * usually not landed yet (USB false, percentage and voltage
     * unknown), so a one-shot check here skipped the greet on every
     * boot. The loop below runs it once a reading says the battery
     * is not low, in BOOT or the first IDLE after it. */
    bool boot_greet_pending = muse_state_mode(NULL) == MUSE_MODE_BOOT;
    int64_t boot_greet_since_us = esp_timer_get_time();

    /* Center servos at startup, unless quiet hours: minimal servos means no
     * centring move and no torque until quiet ends or a mode truly needs it
     * after quiet. The nominal sent pose stays centre. */
    vTaskDelay(pdMS_TO_TICKS(300));
    bool quiet_start = muse_settings_quiet_hours_active();
    if (!quiet_start) {
        scs_set_torque(SERVO_ID_YAW, true);
        scs_set_torque(SERVO_ID_PITCH, true);
        scs_write_pos(SERVO_ID_YAW, YAW_CENTER, 60, 0);
        scs_write_pos(SERVO_ID_PITCH, PITCH_CENTER, 60, 0);
    }

    uint32_t tick = 0;
    muse_mode_t prev_mode = MUSE_MODE_BOOT;
    bool torque_active = !quiet_start;
    uint32_t idle_settle_ticks = 0;
    uint32_t idle_led_ticks = 0;   /* idle's own LED dark: on time, whatever Muse's moves do to the head's settle */
    bool quiet = false;   /* asleep or off: torque and LEDs off, and nothing written */
    bool quiet_hours_was = quiet_start;   /* programmable quiet hours, output only */
    bool low_battery_was = false;   /* overlay redraw on low-battery edges */
    bool low_pct = false;   /* the last percentage's verdict (20 % or less), kept across a reading without one */
    bool pct_healthy = false;   /* the last percentage read was over 20 %, kept across a reading without one */
    int low_mv_loops = 0;   /* consecutive loops at or under the voltage guard on battery */
    int sent_yaw = YAW_CENTER, sent_pitch = PITCH_CENTER;   /* the goals last sent (the centring above) */
    /* Wake acknowledgement variant, chosen once when a wake arms:
     * exactly one ack in each block of four eligible wakes, the other
     * three curious (wake.h's shuffled bag). Quiet hours show the same
     * variant's colours dimmed, with no servo movement. The ack's
     * LED afterglow outlives the armed wait into listening (speech
     * capture disarms the wake), then fades as the head eases back:
     * wake_ack_lit latches it, wake_ack_fading runs the fade. */
    bool wake_armed_was = false;
    bool wake_suppressed = false;   /* armed low/unread/asleep: no variant this wake */
    bool wake_armed_in_quiet = false; /* armed in quiet: lights only while it waits */
    bool wake_eligible_was = false;
    sc_wake_variant_t wake_variant = SC_WAKE_CURIOUS;
    int64_t wake_armed_since_us = 0;
    int wake_start_yaw = YAW_CENTER, wake_start_pitch = PITCH_CENTER;
    bool wake_ack_lit = false;      /* ack pulse/afterglow timeline running */
    bool wake_curious_lit = false;  /* curious wave latched through Listening */
    bool wake_ack_fading = false;   /* wake ended: fading to dark */
    bool wake_turn_seen = false;    /* this capture was a wake turn: a drop while listening is a takeover */
    unsigned wake_ack_count = 0, wake_curious_count = 0;   /* for the log */
    int64_t wake_ack_since_us = 0;
    int64_t wake_ack_fade_since_us = 0;
    int wake_ack_fade_from = 0;     /* level percent the fade starts from */
    /* Presentation transitions: a live state that begins after a
     * Developer preview replaces it. A preview tapped while that
     * state is already running owns the presentation until it ends,
     * then the state resumes. */
    muse_mode_t prev_presentation_mode = MUSE_MODE_BOOT;
    bool prev_wake_armed = false, prev_wake_turn = false;
    bool prev_stream_speaking = false;
    bool prev_mic_ring = false;
    bool thinking_was = false;
    int64_t thinking_since_us = 0, thinking_last_us = 0;
    int thinking_start_yaw = YAW_CENTER, thinking_start_pitch = PITCH_CENTER;
    bool speaking_was = false;
    int64_t speaking_since_us = 0, speaking_last_us = 0;
    int speaking_start_yaw = YAW_CENTER, speaking_start_pitch = PITCH_CENTER;
    bool listening_was = false;
    bool in_call_was = false;
    bool call_ending_was = false;
    int64_t listening_since_us = 0, listening_last_us = 0;
    int listening_start_yaw = YAW_CENTER, listening_start_pitch = PITCH_CENTER;
    /* A push-to-talk turn is lights-only from the press until its
     * reply ends: Listening blue, Thinking purple and Speaking
     * orange show, but no state writes a servo goal or changes
     * torque. Latched from the gadget's own talk press (own turn,
     * no wake variant), never from a wake or a client's capture. */
    bool ptt_lights_only = false;
    bool ptt_reply_seen = false;
    int64_t ptt_idle_since_us = 0;
    bool quiet_was_prev = quiet_start;
    /* The Developer preview the motion task last rendered, and the
     * pose it set out from, latched on its first loop. */
    const sc_animation_descriptor_t *preview_seen = NULL;
    int64_t preview_seen_since_us = 0;
    int preview_start_yaw = YAW_CENTER, preview_start_pitch = PITCH_CENTER;
    sc_presentation_owner_t prev_owner = SC_PRESENTATION_LEGACY;
    int64_t owner_since_us = 0;
    int64_t resume_since_us = 0;
    int resume_start_yaw = YAW_CENTER, resume_start_pitch = PITCH_CENTER;
    /* Live-state descriptors, declared in the registry. The board
     * supplies elapsed time; it does not restate their colours or
     * poses. */
    const sc_animation_descriptor_t *curious_animation =
        sc_animation_registry_find("curious");
    const sc_animation_descriptor_t *ack_animation =
        sc_animation_registry_find("ack");
    const sc_animation_descriptor_t *thinking_animation =
        sc_animation_registry_find("thinking");
    const sc_animation_descriptor_t *speaking_animation =
        sc_animation_registry_find("speaking");
    const sc_animation_descriptor_t *listening_animation =
        sc_animation_registry_find("listening");

    int64_t loop_start_us = 0;   /* previous loop's start, for period compensation */
    int64_t prev_top_touch_ms = 0;
    unsigned prev_led_failures = 0;
    while (1) {
        /* 25 Hz loop, period-compensated: the delay is what is left of
         * 40 ms after the last loop's work, not a fixed 40 ms on top of
         * it. A fixed delay made the real period 40 ms plus I2C, servo
         * feedback and LED time, and under live-capture load (wake
         * capture, chat stream, display at full brightness) that
         * stretched far enough to read as curious halting for about
         * half a second before finishing its travel. The animation
         * timelines are wall-clock, so catching up keeps the pose on
         * its timeline instead of lagging behind it. */
        int64_t wait_from = esp_timer_get_time();
        int wait_ms = 40;
        if (loop_start_us) {
            timing_add(&s_timing.motion_work, wait_from - loop_start_us);
            int64_t spent_ms = (wait_from - loop_start_us) / 1000;
            wait_ms = spent_ms >= 39 ? 1 : (int)(40 - spent_ms);
            static int64_t gap_logged_us;   /* rate-limit the diagnostic itself */
            if (spent_ms > 80 && wait_from - gap_logged_us > 1000000) {
                gap_logged_us = wait_from;
                ESP_LOGW(TAG, "motion loop work %lld ms (wake armed %d, mode %d, owner %d, call view %d, top %lld ms, led failures +%u)",
                         (long long)spent_ms, (int)muse_wakeword_armed(),
                         (int)muse_state_mode(NULL), (int)prev_owner,
                         (int)muse_voice_call_view(), (long long)prev_top_touch_ms,
                         s_led_write_failures - prev_led_failures);
            }
        }
        vTaskDelay(pdMS_TO_TICKS(wait_ms));
        int64_t previous_loop_start_us = loop_start_us;
        loop_start_us = esp_timer_get_time();
        if (previous_loop_start_us) {
            timing_add(&s_timing.motion_period, loop_start_us - previous_loop_start_us);
        }
        unsigned parked = motion_park();
        if (parked && atomic_load(&s_motion_released) == parked) {
            quiet = true;   /* the power-off released torque and turned the LEDs off, as far as its black went */
            torque_active = false;
            if (atomic_load(&s_motion_release_lit)) {
                s_leds_black_unsent = true;   /* written again by what keeps the LEDs dark */
            } else {
                s_muse_lit = false;
            }
        }   /* else nothing was written for it: the task's own state stands */
        tick++;
        int64_t now = esp_timer_get_time();

        float secs_in_mode = 0.0f;
        muse_mode_t mode = muse_state_mode(&secs_in_mode);

        /* The top panel first, before this loop's servo and LED work:
         * a double tap ending a call is seen at once, and a single
         * tap clears the notification colour before this loop draws. */
        int64_t top_touch_since_us = esp_timer_get_time();
        top_touch_poll(now);
        int64_t top_touch_us = esp_timer_get_time() - top_touch_since_us;
        timing_add(&s_timing.top_touch, top_touch_us);
        prev_top_touch_ms = top_touch_us / 1000;
        prev_led_failures = s_led_write_failures;

        /* Check battery power on every loop, asleep or not, so a low percentage read while the screen is
         * dark still keeps torque off when it wakes. */
        muse_power_t power = muse_state_power();
        bool on_battery = !power.usb;
        if (power.battery_pct >= 0) {
            low_pct = on_battery && power.battery_pct <= 20;
            pct_healthy = power.battery_pct > 20;
        } else if (!on_battery) {
            low_pct = false;
        }   /* else no percentage (the gauge off, or its control unread): the last one's verdict stands */
        /* A percentage at or under 20% is low at once. Voltage alone
         * must stay at or under its guard for three seconds of loops:
         * the power reading is a cached sample refreshed every two
         * seconds, so the window must outlast one sample, or a
         * single sagging sample (the servos and LEDs starting
         * together on battery) would be re-counted and cancel an
         * animation outright. A genuinely flat cell stays under
         * the line across samples and still trips the guard.
         * The guard is 3.5 V while no healthy percentage is known.
         * Once the gauge has read over 20% (94%, say), loaded voltage
         * sagging through 3.5 V is not a low battery by itself: this
         * cell sits near 3.64 V at over 90%, so a celebration's own
         * servos and LEDs could otherwise trip the guard and then be
         * refused as low. Only a critical 3.3 V, sustained the same
         * way, overrides a healthy percentage. The healthy verdict
         * is kept while the gauge is unread, so a percentage that
         * drops out mid-sag does not restore the 3.5 V guard. */
        int low_mv_guard = pct_healthy ? 3300 : 3500;
        if (on_battery && power.battery_mv > 0 && power.battery_mv <= low_mv_guard) {
            if (low_mv_loops < 75) {
                low_mv_loops++;
            }
        } else {
            low_mv_loops = 0;
        }
        bool low_battery = on_battery && (low_pct || low_mv_loops >= 75);
        bool unread = on_battery && power.battery_pct < 0 && power.battery_mv <= 0;   /* no reading yet */
        /* Muse moves nothing and lights nothing on a low battery: its plans end, and none queue, together. */
        taskENTER_CRITICAL(&s_muse_lock);
        s_muse_low = low_battery;
        bool low_ended = low_battery && muse_cancel_locked(true);
        if (low_battery != low_battery_was && led_overlay_any_locked()) {
            s_led_overlay.dirty = true;   /* suppressed on low, restored after */
        }
        taskEXIT_CRITICAL(&s_muse_lock);
        low_battery_was = low_battery;
        if (low_battery) {
            s_muse_pose_tries = 0;
        }
        muse_log_cancel(low_ended, true, "a low battery");

        bool quiet_hours = muse_settings_quiet_hours_active();
        if (quiet_hours) {
            /* Every loop, not only the edge: a command that read quiet as
             * off just before it started can queue after the edge's cancel,
             * and its plan must not survive to run when quiet ends. Only
             * when a plan is actually there, so the generation (and the
             * pose tries keyed to it) isn't churned all quiet long. */
            taskENTER_CRITICAL(&s_muse_lock);
            bool quiet_ended = sc_head_busy(&s_muse_head) && muse_cancel_locked(false);
            taskEXIT_CRITICAL(&s_muse_lock);
            muse_log_cancel(quiet_ended, false, "quiet hours");   /* head plans only; Muse's colour goes dim */
            if (!quiet_hours_was) {
                idle_settle_ticks = 0;
            }
        }
        if (!quiet_hours && quiet_hours_was) {
            prev_mode = (muse_mode_t)-1;   /* restore torque/patterns now, not at the next mode change */
        }
        if (quiet_hours != quiet_hours_was) {
            /* The overlay dims or brightens with quiet hours even when
             * no explicit colour is lit underneath it. */
            taskENTER_CRITICAL(&s_muse_lock);
            if (led_overlay_any_locked()) s_led_overlay.dirty = true;
            taskEXIT_CRITICAL(&s_muse_lock);
        }
        quiet_hours_was = quiet_hours;
        bool wake_armed = muse_wakeword_armed();   /* one read a loop: every branch below agrees */
        bool call_ending = muse_voice_call_view() == MUSE_VOICE_VIEW_ENDING;
        if (call_ending) {
            mode = MUSE_MODE_IDLE;   /* hang-up presents as idle at once */
        }
        /* A streamed spoken reply can still be audible after the native
         * turn has left SPEAKING (it pre-empts the native wait): the
         * speaking pattern follows the audio, not only the mode, or the
         * reply plays with no speaking light at all. */
        bool stream_speaking = muse_voice_stream_audible() &&
                               !muse_voice_in_call() &&
                               (mode == MUSE_MODE_IDLE || mode == MUSE_MODE_THINKING);
        bool call_listening = muse_voice_call_view() == MUSE_VOICE_VIEW_LISTENING;
        bool speaking_now = !call_ending && !call_listening &&
                            (mode == MUSE_MODE_SPEAKING || stream_speaking);
        bool thinking_now = !call_ending && !call_listening &&
                            mode == MUSE_MODE_THINKING && !stream_speaking;
        bool mic_ring = muse_mic_ring_on();
        bool wake_turn = muse_state_wake_turn();
        bool wake_began = wake_armed && !prev_wake_armed;
        bool wake_turn_began = wake_turn && !prev_wake_turn;
        bool mic_ring_began = mic_ring && !prev_mic_ring;
        bool state_began = wake_began || wake_turn_began ||
                           mic_ring_began ||
                           (stream_speaking && !prev_stream_speaking) ||
                           (mode != prev_presentation_mode &&
                            (mode == MUSE_MODE_LISTENING || mode == MUSE_MODE_THINKING ||
                             mode == MUSE_MODE_SPEAKING));
        if (state_began) {
            taskENTER_CRITICAL(&s_muse_lock);
            /* A wake takes the head at once: an older look, nod or
             * preview left running would otherwise overwrite
             * curious/ack in muse_head below and read as a delayed,
             * fighting animation. A running celebration is the one
             * exception: its rainbow keeps priority over wake
             * lights. Other states only replace a Developer
             * preview. */
            bool celebration_running = s_muse_head.running &&
                                       s_muse_head.cur.kind == SC_MOVE_CELEBRATE;
            bool preview_ended = !celebration_running &&
                                 (s_animation.on ||
                                  ((wake_began || wake_turn_began) &&
                                   sc_head_busy(&s_muse_head))) &&
                                 muse_cancel_locked(false);
            taskEXIT_CRITICAL(&s_muse_lock);
            muse_log_cancel(preview_ended, false, "the next animation takes over");
        }
        prev_presentation_mode = mode;
        prev_wake_armed = wake_armed;
        prev_wake_turn = wake_turn;
        prev_stream_speaking = stream_speaking;
        prev_mic_ring = mic_ring;
        /* Preserve the Thinking arc and Speaking entry across a brief
         * state flap (a caption hold or working gap during a tool fetch
         * reset the arc to its start and read as erratic). A genuine new
         * state after a longer gap starts fresh. */
        if (thinking_now && !thinking_was) {
            bool restart = !thinking_last_us || now - thinking_last_us > 1500000;
            if (restart) {
                thinking_since_us = now;
            }
            thinking_start_yaw = sent_yaw;
            thinking_start_pitch = sent_pitch;
            diag_servo_timeline("thinking", restart,
                                thinking_last_us ? (now - thinking_last_us) / 1000 : -1,
                                sent_yaw, sent_pitch, mode, mic_ring);
        }
        if (thinking_now) thinking_last_us = now;
        thinking_was = thinking_now;
        if (speaking_now && !speaking_was) {
            bool restart = !speaking_last_us || now - speaking_last_us > 700000;
            if (restart) {
                speaking_since_us = now;
            }
            speaking_start_yaw = sent_yaw;
            speaking_start_pitch = sent_pitch;
            diag_servo_timeline("speaking", restart,
                                speaking_last_us ? (now - speaking_last_us) / 1000 : -1,
                                sent_yaw, sent_pitch, mode, mic_ring);
        }
        if (speaking_now) speaking_last_us = now;
        speaking_was = speaking_now;

        /* The boot greet, once the first power reading is in: green,
         * centre and nod, in BOOT or the first IDLE after it. Quiet
         * hours, another mode taking over, or a minute without a
         * usable reading all drop it rather than greet late. */
        if (boot_greet_pending) {
            taskENTER_CRITICAL(&s_muse_lock);
            bool greet_busy = sc_head_busy(&s_muse_head) || s_animation.on;
            taskEXIT_CRITICAL(&s_muse_lock);
            if (quiet_hours || wake_armed || greet_busy ||
                (mode != MUSE_MODE_BOOT && mode != MUSE_MODE_IDLE) ||
                now - boot_greet_since_us > 60 * 1000 * 1000) {
                boot_greet_pending = false;   /* something else has the head: no greet over it */
            } else if (!low_battery && !unread && !muse_state_asleep() &&
                       (power.usb || power.battery_mv > 3500 ||
                        (pct_healthy && (power.battery_mv <= 0 || power.battery_mv > 3300)))) {
                const char *greet_why = NULL;
                boot_greet_pending = false;
                if (stackchan_animation_run_id("greet", &greet_why) == ESP_OK) {
                    ESP_LOGI(TAG, "boot greet: green, centre and nod");
                } else {
                    ESP_LOGW(TAG, "boot greet skipped: %s", greet_why ? greet_why : "not now");
                }
            }
        }

        if (!wake_armed) {
            wake_armed_was = false;   /* next wake draws its variant afresh */
            wake_suppressed = false;
            wake_armed_in_quiet = false;
            wake_eligible_was = false;
        }
        /* Curious wave lifecycle, mirroring the ack afterglow: it
         * latches through Listening so the variant stays readable
         * once speech starts (the generic listening pulse is nearly
         * the ack's 30% hold, which made curious wakes read as
         * acks). Thinking/speaking/boot/error/off end it, as does
         * returning to unarmed idle (cancel or timeout); quiet,
         * low and unread only mask it in the branches below. */
        /* A finger takeover (wake_turn drops while still listening)
         * or a live call taking the Listening state ends the wake
         * blue at once: push-to-talk is lights only with no servo
         * goals, and a call's Listening pose is centred, so the
         * up-left wake variant must not keep owning either. */
        if (wake_turn) {
            wake_turn_seen = true;
        }
        bool wake_blue_takeover = wake_turn_seen && !wake_turn &&
                                  mode == MUSE_MODE_LISTENING;
        if (wake_blue_takeover || mode == MUSE_MODE_IDLE ||
            mode == MUSE_MODE_THINKING || mode == MUSE_MODE_SPEAKING) {
            wake_turn_seen = false;
        }
        if (wake_curious_lit &&
            (wake_blue_takeover || muse_voice_in_call() ||
             stream_speaking || mode == MUSE_MODE_THINKING || mode == MUSE_MODE_SPEAKING ||
             mode == MUSE_MODE_BOOT || mode == MUSE_MODE_ERROR ||
             mode == MUSE_MODE_OFF ||
             (mode == MUSE_MODE_IDLE && !wake_armed && !wake_turn))) {
            wake_curious_lit = false;
        }
        if (!(wake_armed && mode == MUSE_MODE_IDLE && !quiet_hours &&
              !low_battery && !unread && !wake_suppressed &&
              !wake_armed_in_quiet)) {
            wake_eligible_was = false;
        }
        /* Choose and latch the wake variant in the first loop that
         * sees the wake armed, whatever the mode already is, or in
         * the first loop of the seeded wake turn if the wake armed
         * and disarmed entirely between motion loops. Speech can
         * start capture inside one 40 ms motion loop; latching only
         * from an observed armed idle then missed the variant
         * entirely and a generic pattern filled the gap, which read
         * as curious/ack arriving late and fighting. Quiet hours
         * still latch the variant, for its dimmed colours; only a
         * low or unread battery, or a dark screen, suppresses it
         * for that wake. */
        if (!muse_voice_in_call() &&
            ((wake_armed && !wake_armed_was) ||
            (wake_turn_began && !wake_ack_lit && !wake_curious_lit &&
             !wake_ack_fading &&
             (mode == MUSE_MODE_IDLE || mode == MUSE_MODE_LISTENING)))) {
            wake_armed_was = true;
            if (low_battery || unread || muse_state_asleep()) {
                wake_suppressed = true;
                wake_ack_lit = false;
                wake_curious_lit = false;
                wake_ack_fading = false;
            } else {
                uint32_t draw = esp_random();
                wake_variant = sc_wake_bag_choose(&s_wake_bag, draw);
                wake_armed_since_us = now;
                wake_start_yaw = sent_yaw;
                wake_start_pitch = sent_pitch;
                wake_ack_lit = wake_variant == SC_WAKE_ACK;
                wake_curious_lit = wake_variant == SC_WAKE_CURIOUS;
                wake_ack_fading = false;
                wake_ack_since_us = now;
                wake_armed_in_quiet = quiet_hours;
                if (wake_variant == SC_WAKE_ACK) {
                    wake_ack_count++;
                } else {
                    wake_curious_count++;
                }
                ESP_LOGI(TAG, "wake acknowledgement: %s (bag slot %u/4, ack slot %u, %u left in block, ack %u curious %u)",
                         wake_variant == SC_WAKE_ACK ? "ack (1 in 4)" : "curious (3 in 4)",
                         (unsigned)s_wake_bag.position, (unsigned)s_wake_bag.ack_slot + 1,
                         (unsigned)s_wake_bag.remaining,
                         wake_ack_count, wake_curious_count);
            }
        }
        /* An unread gauge masks idle (armed or not) and listening the
         * way a low battery masks listening: the pose held and no
         * servo goals (the write below), black LEDs where those
         * branches draw them, until USB or a reading returns. Other
         * modes keep their unread behaviour. */
        bool unread_masked = unread &&
                             (mode == MUSE_MODE_IDLE || mode == MUSE_MODE_LISTENING ||
                              mode == MUSE_MODE_THINKING || mode == MUSE_MODE_SPEAKING);

        /* Ack afterglow lifecycle. It holds at 30% while armed or
         * listening, masked (not ended) by quiet/low/unread while the
         * wake or capture is still live, so it resumes at the level
         * its timeline reached, never re-pulsing. Thinking, speaking,
         * boot and error have their own patterns and end it (off too,
         * though the dark branch below ends it anyway), so an error
         * never re-lights idle with a fade. Returning to
         * idle with no wake armed (cancel, timeout, capture dropped)
         * starts the fade as the head eases back. Quiet hours keep
         * the same blue fade, dimmed and with no head movement; a
         * low battery or an unread gauge ends it at once. A fade
         * interrupted by a new wake, another mode or low/unread
         * ends there. Where unread ends
         * it in unarmed idle (either way), idle's fallthrough blacks
         * that same loop, unless Muse's colour is lit, rather than
         * freezing the glow until idle's LED settle; the other
         * interruptions draw their own LEDs. Dark (asleep/off) ends
         * it below. */
        bool wake_ack_ended_dark = false;   /* unread ended it in unarmed idle this loop */
        if (wake_ack_lit && !wake_ack_fading) {
            if (wake_blue_takeover || muse_voice_in_call() ||
                stream_speaking || mode == MUSE_MODE_THINKING || mode == MUSE_MODE_SPEAKING ||
                mode == MUSE_MODE_BOOT || mode == MUSE_MODE_ERROR || mode == MUSE_MODE_OFF) {
                wake_ack_lit = false;
            } else if (mode == MUSE_MODE_IDLE && !wake_armed && !wake_turn) {
                if (low_battery || unread) {
                    wake_ack_lit = false;
                    wake_ack_ended_dark = unread;
                } else {
                    wake_ack_fading = true;
                    wake_ack_fade_since_us = now;
                    wake_ack_fade_from =
                        sc_wake_ack_level_percent((now - wake_ack_since_us) / 1000);
                }
            }
        } else if (wake_ack_fading &&
                   (wake_armed || mode != MUSE_MODE_IDLE || low_battery || unread)) {
            wake_ack_ended_dark = mode == MUSE_MODE_IDLE && !wake_armed && unread;
            wake_ack_lit = false;
            wake_ack_fading = false;
        }

        /* Asleep (the screen dark) or powered off: torque and LEDs off once,
         * then no servo or LED writes until it wakes (but a black that didn't go). */
        if (mode == MUSE_MODE_OFF || muse_state_asleep()) {
            /* Dark ends Muse's moves and light, unless a command has woken the screen since this loop looked (it
             * wakes it before it queues). */
            taskENTER_CRITICAL(&s_muse_lock);
            bool still = muse_state_mode(NULL) == MUSE_MODE_OFF || muse_state_asleep();
            bool dark_ended = still && muse_cancel_locked(true);
            taskEXIT_CRITICAL(&s_muse_lock);
            if (still) {
                s_muse_pose_tries = 0;
            }
            muse_log_cancel(dark_ended, true, mode == MUSE_MODE_OFF ? "powering off" : "the screen is dark");
            if (!quiet) {
                scs_set_torque(SERVO_ID_YAW, false);
                scs_set_torque(SERVO_ID_PITCH, false);
                (void)leds_black();
                pitch_stall_reset();
                torque_active = false;
                quiet = true;
            }
            muse_light_dark();
            wake_ack_lit = false;   /* dark ends the afterglow: no fade on wake */
            wake_curious_lit = false;
            wake_ack_fading = false;
            continue;
        }
        bool woke = quiet;   /* as on a mode change: the mode takes torque back */
        quiet = false;
        if (woke && thinking_now) {
            /* Thinking began while dark: its entry starts when it
             * becomes visible, not while asleep. */
            thinking_since_us = now;
            thinking_start_yaw = sent_yaw;
            thinking_start_pitch = sent_pitch;
        }
        if (woke && speaking_now) {
            speaking_since_us = now;
            speaking_start_yaw = sent_yaw;
            speaking_start_pitch = sent_pitch;
        }
        if (woke) {
            listening_was = false;   /* its pulse restarts visibly below */
            taskENTER_CRITICAL(&s_muse_lock);
            if (led_overlay_any_locked()) s_led_overlay.dirty = true;   /* suppressed while dark, back on wake */
            taskEXIT_CRITICAL(&s_muse_lock);
        }
        bool torque_was_on = torque_active;   /* a Muse move this loop starts from where the servos say, if not */
        float t = (float)(esp_timer_get_time() % 31415926) / 1000000.0f;

        /* Low battery safety guard: release servo torque and turn off LEDs to protect battery cell */
        if (low_battery && torque_active) {
            ESP_LOGW(TAG, "Battery LOW (%d%%, %d mV): releasing servo torque",
                     power.battery_pct, power.battery_mv);
            scs_set_torque(SERVO_ID_YAW, false);
            scs_set_torque(SERVO_ID_PITCH, false);
            (void)leds_black();
            pitch_stall_reset();
            torque_active = false;
        }

        if (quiet_hours && !quiet_was_prev && torque_active && !low_battery) {
            /* Quiet starting mid-travel: hold the present pose once.
             * After this, quiet writes no servo goals and changes no
             * torque state. An unread gauge does not stop travel
             * already commanded, so it does not block the hold. */
            hold_present_pose(&sent_yaw, &sent_pitch);
        }
        quiet_was_prev = quiet_hours;

        /* Push-to-talk listening: the Listening light pulse only,
         * from the press (mic ring) through capture, with no generic
         * listening motion. A wake's curious or ack owns instead.
         * The latch below extends lights-only through the whole
         * push-to-talk turn, Thinking and Speaking included: their
         * colours show, their servo poses do not run. It is worked
         * out before the mode-change torque restore so that restore
         * cannot move the servos in the press's first loop. */
        /* A live call's turns animate: the user's turn is Listening
         * (centred, blue pulse), Muse's is Speaking (raised, Purrito
         * orange), Thinking between them. A call is never a
         * lights-only push-to-talk turn, however it was started. */
        bool in_call = muse_voice_in_call();
        s_led_dedupe = in_call || wake_armed || wake_turn;
        if ((call_ending && !call_ending_was) || (!in_call && in_call_was)) {
            /* One clean owner after hang-up: cancel any head plan or
             * Developer preview and clear every state latch, so
             * thinking purple, speaking orange and wake blue cannot
             * take turns driving the servos while idle settles. An
             * explicit notification colour underneath may return. */
            taskENTER_CRITICAL(&s_muse_lock);
            bool hangup_ended = (s_animation.on || sc_head_busy(&s_muse_head)) &&
                                muse_cancel_locked(false);
            bool explicit_colour = s_muse_light.on;
            taskEXIT_CRITICAL(&s_muse_lock);
            if (!explicit_colour) {
                (void)leds_black();   /* no stale state colour into idle */
            }
            muse_log_cancel(hangup_ended, false, "hang-up returns to idle");
            wake_ack_lit = false;
            wake_curious_lit = false;
            wake_ack_fading = false;
            wake_turn_seen = false;
            ptt_lights_only = false;
            ptt_reply_seen = false;
            ptt_idle_since_us = 0;
            listening_was = false;
            thinking_was = false;
            speaking_was = false;
            listening_last_us = 0;
            thinking_last_us = 0;
            speaking_last_us = 0;
        }
        call_ending_was = call_ending;
        if (in_call) {
            ptt_lights_only = false;
            ptt_reply_seen = false;
            ptt_idle_since_us = 0;
            if (!in_call_was) {
                /* The call's turns own the head and lights: a dance or
                 * Developer preview running as it starts ends here. */
                taskENTER_CRITICAL(&s_muse_lock);
                bool call_ended = (s_animation.on || sc_head_busy(&s_muse_head)) &&
                                  muse_cancel_locked(false);
                taskEXIT_CRITICAL(&s_muse_lock);
                muse_log_cancel(call_ended, false, "the call takes over");
            }
        }
        in_call_was = in_call;
        bool listening_now = !call_ending &&
                             (call_listening || mic_ring || mode == MUSE_MODE_LISTENING) &&
                             (in_call || (!wake_armed && !wake_turn &&
                                          !wake_ack_lit && !wake_curious_lit)) &&
                             !thinking_now && !speaking_now;
        if (wake_began || wake_turn_began) {
            ptt_lights_only = false;   /* a wake turn supersedes it */
            ptt_reply_seen = false;
            ptt_idle_since_us = 0;
        }
        bool ptt_capture = mic_ring && !in_call && !wake_armed && !wake_turn &&
                           !wake_ack_lit && !wake_curious_lit &&
                           muse_state_own_turn();
        if (ptt_capture && mic_ring_began && ptt_lights_only) {
            /* A fresh press while the previous turn's latch is still
             * held starts a new reply cycle. */
            ptt_reply_seen = false;
            ptt_idle_since_us = 0;
        }
        if (ptt_capture && !ptt_lights_only) {
            ptt_lights_only = true;
            ptt_reply_seen = false;
            ptt_idle_since_us = 0;
            taskENTER_CRITICAL(&s_muse_lock);
            bool ptt_ended = (s_animation.on || sc_head_busy(&s_muse_head)) &&
                             muse_cancel_locked(false);
            taskEXIT_CRITICAL(&s_muse_lock);
            muse_log_cancel(ptt_ended, false, "push-to-talk is lights only");
            if (!listening_now && !quiet_hours && torque_active && !low_battery) {
                /* A press barging into Thinking or Speaking: stop
                 * travel already under way, once, as the listening
                 * hold below does for an ordinary press. */
                hold_present_pose(&sent_yaw, &sent_pitch);
            }
        }
        if (ptt_lights_only) {
            if (thinking_now || speaking_now) {
                ptt_reply_seen = true;
                ptt_idle_since_us = 0;
            } else if (mode == MUSE_MODE_IDLE && !mic_ring && !stream_speaking) {
                if (ptt_reply_seen) {
                    /* The reply has ended. Keep the latch through
                     * idle's settle and torque release, so idle does
                     * not recentre the head after a lights-only
                     * turn; the next wake or state moves normally. */
                    if (!torque_active &&
                        idle_settle_ticks > IDLE_SETTLE_LOOPS) {
                        ptt_lights_only = false;
                        ptt_reply_seen = false;
                        ptt_idle_since_us = 0;
                    }
                } else if (!ptt_idle_since_us) {
                    ptt_idle_since_us = now;
                } else if (now - ptt_idle_since_us > 3 * 1000 * 1000) {
                    /* No Thinking or Speaking followed the capture:
                     * the turn went nowhere, so let go. The grace
                     * covers an idle gap before Thinking starts. */
                    ptt_lights_only = false;
                    ptt_idle_since_us = 0;
                }
            } else if (mode == MUSE_MODE_BOOT || mode == MUSE_MODE_ERROR ||
                       mode == MUSE_MODE_OFF) {
                ptt_lights_only = false;
                ptt_reply_seen = false;
                ptt_idle_since_us = 0;
            } else {
                ptt_idle_since_us = 0;   /* still capturing */
            }
        }
        if (listening_now && !listening_was) {
            /* Preserve the Listening timeline across a brief call-state
             * flap, as Thinking and Speaking already do. Restarting it
             * on every flap made the servos jump in conversation mode. */
            bool restart = !listening_last_us || now - listening_last_us > 1500000;
            if (restart) {
                listening_since_us = now;
            }
            listening_start_yaw = sent_yaw;
            listening_start_pitch = sent_pitch;
            diag_servo_timeline("listening", restart,
                                listening_last_us ? (now - listening_last_us) / 1000 : -1,
                                sent_yaw, sent_pitch, mode, mic_ring);
            if (!in_call && !quiet_hours && torque_active && !low_battery) {
                /* Stop travel already under way under the finger.
                 * After this one hold, push-to-talk writes no goals. */
                hold_present_pose(&sent_yaw, &sent_pitch);
            }
        }
        if (listening_now) listening_last_us = now;
        listening_was = listening_now;

        if (mode != prev_mode || woke) {
            SCDIAG("board_mode", "old=%s new=%s woke=%d call_view=%s mic_ring=%d in_call=%d quiet=%d",
                   board_mode_name(prev_mode), board_mode_name(mode), (int)woke,
                   board_call_view_name(muse_voice_call_view()), (int)mic_ring,
                   (int)in_call, (int)quiet_hours);

            /* Re-enable torque when leaving idle into an active
             * state, except in quiet hours or a lights-only
             * push-to-talk turn, where no servo state changes. */
            if (!quiet_hours && !ptt_lights_only &&
                !(wake_armed && wake_armed_in_quiet &&
                  mode == MUSE_MODE_IDLE) &&
                (mode != MUSE_MODE_IDLE || wake_armed) &&
                mode != MUSE_MODE_OFF && !low_battery) {
                if (!torque_active) {
                    scs_set_torque(SERVO_ID_YAW, true);
                    scs_set_torque(SERVO_ID_PITCH, true);
                    pitch_stall_reset();
                    torque_active = true;
                }
            }
            idle_settle_ticks = 0;
            idle_led_ticks = 0;
            prev_mode = mode;
        }

        /* One owner for this loop's head and LEDs
         * (stackchan_animations/presentation.h). Only that owner renders below;
         * legacy patterns and an explicit colour wait underneath a
         * named or state animation instead of overwriting it. */
        taskENTER_CRITICAL(&s_muse_lock);
        const sc_animation_descriptor_t *preview =
            s_animation.on ? s_animation.descriptor : NULL;
        int64_t preview_since_us = s_animation.start_us;
        sc_presentation_inputs_t presentation_in = {
            .safety = low_battery,
            .celebration = s_muse_head.running &&
                           s_muse_head.cur.kind == SC_MOVE_CELEBRATE,
            .developer_animation = preview && (preview->led_rgb || preview->led_frame),
            .speaking = speaking_now,
            .thinking = thinking_now,
            .wake_animation = !in_call && !call_ending &&
                              ((wake_armed && !wake_suppressed &&
                               !(wake_armed_in_quiet && !quiet_hours) &&
                               mode == MUSE_MODE_IDLE) ||
                              (wake_ack_fading && mode == MUSE_MODE_IDLE) ||
                              /* No wake_turn requirement here: the glue
                               * shows Listening before the recorder sets
                               * wake_turn. A takeover or call clears the
                               * latch above, so blue cannot own those. */
                              ((wake_ack_lit || wake_curious_lit) &&
                               mode == MUSE_MODE_LISTENING)),
            .listening = listening_now,
            .explicit_colour = s_muse_light.on,
        };
        taskEXIT_CRITICAL(&s_muse_lock);
        if (preview && (preview != preview_seen ||
                        preview_since_us != preview_seen_since_us)) {
            preview_seen = preview;
            preview_seen_since_us = preview_since_us;
            preview_start_yaw = sent_yaw;
            preview_start_pitch = sent_pitch;
        }
        sc_presentation_owner_t owner = sc_presentation_owner(&presentation_in);
        bool animation_owner = sc_presentation_is_animation(owner);
        if (prev_owner == SC_PRESENTATION_DEVELOPER &&
            (owner == SC_PRESENTATION_SPEAKING || owner == SC_PRESENTATION_THINKING)) {
            /* A preview during a state ended: blend back to the
             * state's current pose instead of jumping to it. */
            resume_since_us = now;
            resume_start_yaw = sent_yaw;
            resume_start_pitch = sent_pitch;
        }

        /* Muse's explicit colour shows only when it owns the loop.
         * Under an animation it is held and redrawn afterwards. */
        sc_light_step_t light = muse_light(now, mode != MUSE_MODE_IDLE || animation_owner,
                                           animation_owner);
        bool lit = light == SC_LIGHT_SHOW || light == SC_LIGHT_HOLD;
        if (lit && owner == SC_PRESENTATION_LEGACY) {
            /* The colour landed after the owner was sampled: it owns
             * this loop, so no legacy pattern draws over it. */
            owner = SC_PRESENTATION_EXPLICIT;
        }
        if (owner != prev_owner) {
            /* The winner, with the inputs that chose it. Logged for call
             * and conversation states, where a wrong light needs tracing;
             * idle legacy/explicit churn stays quiet. */
            bool trace = in_call || call_ending || wake_armed || wake_turn ||
                         stream_speaking || sc_presentation_is_animation(owner) ||
                         sc_presentation_is_animation(prev_owner);
            if (trace) {
                SCDIAG("servo_owner", "old=%s new=%s mode=%s call_view=%s prev_duration_ms=%lld quiet=%d ptt_lights_only=%d stream_speaking=%d mic_ring=%d in_call=%d sent_yaw=%d sent_pitch=%d",
                       presentation_owner_name(prev_owner),
                       presentation_owner_name(owner), board_mode_name(mode),
                       board_call_view_name(muse_voice_call_view()),
                       (long long)(owner_since_us ? (now - owner_since_us) / 1000 : 0),
                       (int)quiet_hours, (int)ptt_lights_only,
                       (int)stream_speaking, (int)mic_ring, (int)in_call,
                       sent_yaw, sent_pitch);
            }
            owner_since_us = now;
            prev_owner = owner;
        }
        timing_log_if_due(now, in_call || wake_armed || wake_turn || stream_speaking);

        /* The per-LED overlay (job approval on LED 0): expire it on
         * time even when nothing else writes, and redraw the base frame
         * once when it changes under a legacy or explicit owner. An
         * animation owner applies it on its next frame by itself. */
        taskENTER_CRITICAL(&s_muse_lock);
        for (int i=0;i<PY32_LED_COUNT;i++) if (s_led_overlay.led[i].on && s_led_overlay.led[i].until_us && now >= s_led_overlay.led[i].until_us) { s_led_overlay.led[i].on=false; s_led_overlay.dirty=true; }
        bool overlay_dirty = s_led_overlay.dirty;
        if (overlay_dirty && (owner == SC_PRESENTATION_LEGACY ||
                              owner == SC_PRESENTATION_EXPLICIT ||
                              owner == SC_PRESENTATION_SAFETY)) {
            s_led_overlay.dirty = false;
        } else {
            overlay_dirty = false;
        }
        taskEXIT_CRITICAL(&s_muse_lock);
        if (overlay_dirty) {
            if (owner == SC_PRESENTATION_SAFETY) {
                (void)leds_black();   /* low battery: every LED off; retried until it lands */
            } else if (lit) {
                muse_light_redraw();   /* explicit colour redraws with the overlay */
            } else if (owner == SC_PRESENTATION_LEGACY && mode == MUSE_MODE_IDLE &&
                       !low_battery && !unread) {
                if (stackchan_set_leds_rgb(0, 0, 0) != ESP_OK) {
                    taskENTER_CRITICAL(&s_muse_lock);
                    s_led_overlay.dirty = true;   /* write failed: redraw next loop */
                    taskEXIT_CRITICAL(&s_muse_lock);
                } else {
                    s_muse_lit = false;
                    s_leds_black_unsent = false;
                }
            }
        }

        int target_yaw = YAW_CENTER;
        int target_pitch = PITCH_CENTER;

        switch (mode) {
        case MUSE_MODE_BOOT: {
            target_yaw = quiet_hours ? sent_yaw : YAW_CENTER;
            target_pitch = quiet_hours ? sent_pitch : PITCH_CENTER;
            float pulse = 0.5f + 0.5f * sinf(t * 4.0f);
            if (low_battery || unread) {
                pulse = 0.0f;   /* dark, as in the other modes */
            }
            if (owner == SC_PRESENTATION_LEGACY || owner == SC_PRESENTATION_SAFETY) {
                leds_pattern((uint8_t)(40 * pulse), (uint8_t)(30 * pulse), (uint8_t)(5 * pulse));
            }
            break;
        }

        case MUSE_MODE_IDLE: {
            if (animation_owner && owner != SC_PRESENTATION_WAKE) {
                /* A Developer, celebration or streamed-speaking owner
                 * renders below. Push-to-talk holds the pose it found:
                 * lights only. Idle's settle must not release torque
                 * or black the LEDs underneath any of them. */
                target_yaw = owner == SC_PRESENTATION_LISTENING || ptt_lights_only
                                 ? sent_yaw : YAW_CENTER;
                target_pitch = owner == SC_PRESENTATION_LISTENING || ptt_lights_only
                                   ? sent_pitch : PITCH_CENTER;
                idle_settle_ticks = 0;
                idle_led_ticks = 0;
                break;
            }
            if (wake_armed && quiet_hours && !low_battery && !unread) {
                /* Quiet wake: the latched curious wave or ack pulse
                 * in its own listening blue, dimmed by leds_pattern,
                 * with no tilt, nod or torque change. The colour is
                 * the animation's colour; only the brightness and
                 * the servo movement are removed. */
                target_yaw = sent_yaw;
                target_pitch = sent_pitch;
                idle_settle_ticks = 0;
                idle_led_ticks = 0;
                if (owner == SC_PRESENTATION_WAKE) {
                    const sc_animation_descriptor_t *wake_animation =
                        wake_variant == SC_WAKE_ACK ? ack_animation : curious_animation;
                    uint8_t rgb[3] = { 0, 0, 0 };
                    if (wake_animation && wake_animation->live_rgb) {
                        int64_t led_ms = wake_variant == SC_WAKE_ACK
                                             ? (now - wake_ack_since_us) / 1000
                                             : (now - wake_armed_since_us) / 1000;
                        wake_animation->live_rgb(led_ms, 0, rgb);
                    }
                    leds_pattern(rgb[0], rgb[1], rgb[2]);
                }
                break;
            }
            if (owner == SC_PRESENTATION_WAKE && wake_armed && !quiet_hours &&
                !low_battery && !unread && !wake_suppressed &&
                !wake_armed_in_quiet) {
                /* "Hey Muse" heard, waiting for speech. One wake in
                 * four: the fast ack snap up-left, its bright blue
                 * pulse decaying to a 30% afterglow hold. The rest:
                 * the slower curious tilt, same direction, with a
                 * peaceful blue wave. Chosen once when the wake arms,
                 * before capture opens. The screen already says
                 * HEY MUSE HEARD - SPEAK NOW. Quiet hours never reach
                 * here: the branch above holds the head. */
                if (!wake_eligible_was) {
                    /* Quiet/low interrupted the variant mid-travel:
                     * resume from here, never snap to the final pose.
                     * The ack's LED timeline runs on underneath, so
                     * resuming never re-pulses. */
                    wake_armed_since_us = now;
                    wake_start_yaw = sent_yaw;
                    wake_start_pitch = sent_pitch;
                }
                wake_eligible_was = true;
                /* Exactly the Developer curious or ack: same entry
                 * travel, pose and LED timeline, then held while the
                 * wake waits instead of returning to centre. */
                const sc_animation_descriptor_t *wake_animation =
                    wake_variant == SC_WAKE_ACK ? ack_animation : curious_animation;
                int64_t wake_elapsed_ms = (now - wake_armed_since_us) / 1000;
                if (wake_animation && wake_animation->live_pose) {
                    animation_pose_target(wake_animation, wake_elapsed_ms,
                                          wake_start_yaw, wake_start_pitch, false,
                                          &target_yaw, &target_pitch);
                }
                if (!torque_active) {
                    scs_set_torque(SERVO_ID_YAW, true);
                    scs_set_torque(SERVO_ID_PITCH, true);
                    pitch_stall_reset();
                    torque_active = true;
                }
                idle_settle_ticks = 0;
                idle_led_ticks = 0;
                {
                    uint8_t rgb[3] = { 0, 0, 0 };
                    if (wake_animation && wake_animation->live_rgb) {
                        /* The ack timeline runs from the original
                         * arm, so masking resumes its hold and never
                         * re-pulses. Curious re-enters from here. */
                        int64_t led_ms = wake_variant == SC_WAKE_ACK
                                             ? (now - wake_ack_since_us) / 1000
                                             : wake_elapsed_ms;
                        wake_animation->live_rgb(led_ms, 0, rgb);
                    }
                    leds_pattern(rgb[0], rgb[1], rgb[2]);
                }
                break;
            }
            if (wake_armed && unread && owner != SC_PRESENTATION_EXPLICIT) {
                /* USB went mid-wake and the gauge is unread (or the
                 * wake armed suppressed under an unread gauge): mask
                 * the ack/curious variant and any afterglow with an
                 * explicit black, hold the pose and write no goals,
                 * rather than freezing the last LED and recentring.
                 * The timeline runs on underneath, so USB or a
                 * not-low reading resumes the hold, never re-pulses.
                 * A suppressed wake stays suppressed on that return. */
                target_yaw = sent_yaw;
                target_pitch = sent_pitch;
                idle_settle_ticks = 0;
                idle_led_ticks = 0;
                leds_pattern(0, 0, 0);
                break;
            }
            /* A suppressed wake holds its pose even if quiet ends
             * while it waits: no late ack, no recentring move. An
             * unread gauge holds it too, with no goals at all
             * (unread_masked below), until USB or a reading returns. */
            bool hold_pose = quiet_hours || unread ||
                             (wake_armed && (wake_suppressed || wake_armed_in_quiet));
            target_pitch = hold_pose ? sent_pitch : PITCH_CENTER;
            target_yaw = hold_pose ? sent_yaw : YAW_CENTER;
            if (idle_settle_ticks <= IDLE_SETTLE_LOOPS) {
                idle_settle_ticks++;   /* it stops one past the settle: no wrap */
            }

            /* Settled in center after IDLE_SETTLE_LOOPS (~1.4s): release servo torque if it's on (saves ~500mA!).
             * The head then stays still until the mode leaves idle. The LEDs go dark once on their own count, which
             * Muse's moves don't hold up. */
            if (!quiet_hours && (!ptt_lights_only || ptt_reply_seen) &&
                idle_settle_ticks > IDLE_SETTLE_LOOPS && torque_active) {
                /* Quiet hours change no servo state at all: releasing
                 * torque could let the head droop and move. */
                scs_set_torque(SERVO_ID_YAW, false);
                scs_set_torque(SERVO_ID_PITCH, false);
                pitch_stall_reset();
                torque_active = false;
            }
            if (wake_ack_ended_dark) {
                /* Quiet/unread ended the afterglow this loop: idle's
                 * LED settle is due now, so the black below goes this
                 * loop (and again while it didn't go), not ~1.4 s on.
                 * Muse's colour, if lit, still owns the LEDs and its
                 * own end goes dark. */
                idle_led_ticks = IDLE_SETTLE_LOOPS;
            }
            bool led_settle = false;   /* this loop ends idle's LED settle */
            if (idle_led_ticks <= IDLE_SETTLE_LOOPS) {
                led_settle = ++idle_led_ticks > IDLE_SETTLE_LOOPS;
            }
            if (wake_ack_fading) {
                /* The afterglow fades to dark as the head eases back
                 * to centre (the target above), ending on an explicit
                 * black well inside the LED settle. Muse's colour, if
                 * lit, owns the LEDs meanwhile and the timeline runs
                 * on underneath it. */
                int64_t fade_ms = (now - wake_ack_fade_since_us) / 1000;
                {
                    uint8_t r, g, b;
                    sc_wake_ack_rgb(sc_wake_ack_fade_percent(wake_ack_fade_from, fade_ms),
                                    &r, &g, &b);
                    leds_pattern(r, g, b);
                }
                if (fade_ms >= SC_WAKE_ACK_FADE_MS) {
                    wake_ack_lit = false;
                    wake_ack_fading = false;
                }
            } else if ((owner == SC_PRESENTATION_LEGACY || owner == SC_PRESENTATION_SAFETY) &&
                       (led_settle || (s_leds_black_unsent && idle_led_ticks > IDLE_SETTLE_LOOPS))) {
                (void)leds_black(); /* LEDs off in idle saves ~80mA; again while that didn't go */
            }
            break;
        }

        case MUSE_MODE_LISTENING: {
            if (low_battery || unread) {
                /* Low, or USB gone with the gauge unread: black and
                 * the pose held, no goals (unread_masked below; a low
                 * battery blocks them itself). The afterglow timeline
                 * runs on underneath an unread mask, so the hold
                 * resumes when USB or a not-low reading returns. */
                target_yaw = sent_yaw;
                target_pitch = sent_pitch;
                if (owner != SC_PRESENTATION_EXPLICIT) {
                    leds_pattern(0, 0, 0);
                }
                break;
            }
            /* Push-to-talk writes no servo goals. PWR and the screen
             * are on the head, so this helps a held press stay under
             * the finger. A wake variant below is the exception. */
            target_yaw = sent_yaw;
            target_pitch = sent_pitch;

            if (owner == SC_PRESENTATION_WAKE &&
                ((wake_ack_lit && !wake_ack_fading) || wake_curious_lit)) {
                /* Speech after a wake: the exact Developer curious
                 * or ack finishes its travel and holds through
                 * capture, with its wave or afterglow. Quiet keeps
                 * that same blue timeline, dimmed, and removes only
                 * the servo movement; travel resumes if quiet ends
                 * mid-capture. */
                {
                    const sc_animation_descriptor_t *wake_animation =
                        wake_ack_lit ? ack_animation : curious_animation;
                    int64_t wake_elapsed_ms = (now - wake_armed_since_us) / 1000;
                    if (!quiet_hours && wake_animation && wake_animation->live_pose) {
                        animation_pose_target(wake_animation, wake_elapsed_ms,
                                              wake_start_yaw, wake_start_pitch, false,
                                              &target_yaw, &target_pitch);
                    }
                    uint8_t rgb[3] = { 0, 0, 0 };
                    if (wake_animation && wake_animation->live_rgb) {
                        int64_t led_ms = wake_ack_lit
                                             ? (now - wake_ack_since_us) / 1000
                                             : wake_elapsed_ms;
                        wake_animation->live_rgb(led_ms, 0, rgb);
                    }
                    leds_pattern(rgb[0], rgb[1], rgb[2]);
                }
            } else if (owner == SC_PRESENTATION_LISTENING) {
                /* The user's turn in a call: the Listening animation,
                 * easing to centre under its blue pulse. Push-to-talk
                 * outside a call pulses the lights only and the head
                 * stays exactly where it was. Quiet hours cap the
                 * pulse dim and hold the pose either way, and an
                 * explicit colour waits underneath and returns. */
                if (in_call && !quiet_hours && listening_animation &&
                    listening_animation->live_pose) {
                    animation_pose_target(listening_animation,
                                          (now - listening_since_us) / 1000,
                                          listening_start_yaw, listening_start_pitch,
                                          false, &target_yaw, &target_pitch);
                }
                uint8_t rgb[3] = { 0, 0, 0 };
                if (listening_animation && listening_animation->live_rgb) {
                    listening_animation->live_rgb((now - listening_since_us) / 1000,
                                                  0, rgb);
                }
                leds_pattern(rgb[0], rgb[1], rgb[2]);
            } else if (owner == SC_PRESENTATION_LEGACY) {
                leds_pattern(0, 0, 0);
            }
            break;
        }

        case MUSE_MODE_THINKING: {
            if (low_battery || unread) {
                target_yaw = sent_yaw;
                target_pitch = sent_pitch;
                leds_pattern(0, 0, 0);
                break;
            }
            if (owner != SC_PRESENTATION_THINKING) {
                /* A Developer preview or streamed speaking owns this
                 * loop; thinking resumes when it ends. */
                target_yaw = YAW_CENTER;
                target_pitch = PITCH_CENTER;
                break;
            }
            /* The Developer thinking timeline, live: entry up-left,
             * then arc up-right and back, searching the sky, until
             * the next state. Quiet hours and a push-to-talk turn
             * hold the current pose and write no servo goals; the
             * purple chase still shows, capped dim in quiet hours. */
            if (quiet_hours || ptt_lights_only) {
                target_yaw = sent_yaw;
                target_pitch = sent_pitch;
            } else if (thinking_animation && thinking_animation->live_pose) {
                animation_pose_target(thinking_animation,
                                      (now - thinking_since_us) / 1000,
                                      thinking_start_yaw, thinking_start_pitch, false,
                                      &target_yaw, &target_pitch);
                            float resume_ease = animation_ease((now - resume_since_us) / 1000, 600);
                target_yaw = animation_lerp(resume_start_yaw, target_yaw, resume_ease);
                target_pitch = animation_lerp(resume_start_pitch, target_pitch, resume_ease);
            }
            uint8_t frame[PY32_LED_COUNT][3] = { { 0 } };
            if (thinking_animation && thinking_animation->live_frame) {
                thinking_animation->live_frame((now - thinking_since_us) / 1000,
                                               frame);
            }
            leds_frame_pattern(frame);
            break;
        }

        case MUSE_MODE_SPEAKING: {
            if (low_battery || unread) {
                target_yaw = sent_yaw;
                target_pitch = sent_pitch;
                leds_pattern(0, 0, 0);
                break;
            }
            if (owner != SC_PRESENTATION_SPEAKING) {
                target_yaw = YAW_CENTER;
                target_pitch = PITCH_CENTER;
                break;
            }
            /* The Developer speaking timeline, live: entry to the
             * centred, slightly raised pose and the Purrito orange
             * pulse. Quiet hours and a push-to-talk turn hold the
             * pose and write no servo goals; quiet caps it dim. */
            if (quiet_hours || ptt_lights_only) {
                target_yaw = sent_yaw;
                target_pitch = sent_pitch;
            } else if (speaking_animation && speaking_animation->live_pose) {
                animation_pose_target(speaking_animation,
                                      (now - speaking_since_us) / 1000,
                                      speaking_start_yaw, speaking_start_pitch, false,
                                      &target_yaw, &target_pitch);
                            float resume_ease = animation_ease((now - resume_since_us) / 1000, 600);
                target_yaw = animation_lerp(resume_start_yaw, target_yaw, resume_ease);
                target_pitch = animation_lerp(resume_start_pitch, target_pitch, resume_ease);
            }
            uint8_t rgb[3] = { 0, 0, 0 };
            if (speaking_animation && speaking_animation->live_rgb) {
                speaking_animation->live_rgb((now - speaking_since_us) / 1000,
                                             0, rgb);
            }
            leds_pattern(rgb[0], rgb[1], rgb[2]);
            break;
        }

        default:
            target_yaw = quiet_hours ? sent_yaw : YAW_CENTER;
            target_pitch = quiet_hours ? sent_pitch : PITCH_CENTER;
            if (owner == SC_PRESENTATION_LEGACY || owner == SC_PRESENTATION_SAFETY) {
                leds_pattern(0, 0, 0);
            }
            break;
        }

        if (stream_speaking && owner == SC_PRESENTATION_SPEAKING && !low_battery) {
            /* The streamed reply is audible while the mode has moved on:
             * the same Developer speaking pose and orange pulse follow
             * the audio, over an explicit colour, which returns after.
             * Quiet hours, a push-to-talk turn and an unread gauge
             * hold the pose. */
            if (quiet_hours || ptt_lights_only || unread) {
                target_yaw = sent_yaw;
                target_pitch = sent_pitch;
            } else if (speaking_animation && speaking_animation->live_pose) {
                animation_pose_target(speaking_animation,
                                      (now - speaking_since_us) / 1000,
                                      speaking_start_yaw, speaking_start_pitch, false,
                                      &target_yaw, &target_pitch);
                            float resume_ease = animation_ease((now - resume_since_us) / 1000, 600);
                target_yaw = animation_lerp(resume_start_yaw, target_yaw, resume_ease);
                target_pitch = animation_lerp(resume_start_pitch, target_pitch, resume_ease);
            }
            idle_settle_ticks = 0;
            idle_led_ticks = 0;
            if (!quiet_hours && !ptt_lights_only && !unread && !torque_active) {
                scs_set_torque(SERVO_ID_YAW, true);
                scs_set_torque(SERVO_ID_PITCH, true);
                pitch_stall_reset();
                torque_active = true;
            }
            if (unread) {
                leds_pattern(0, 0, 0);   /* masked, as other animations are */
            } else {
                uint8_t rgb[3] = { 0, 0, 0 };
                if (speaking_animation && speaking_animation->live_rgb) {
                    speaking_animation->live_rgb((now - speaking_since_us) / 1000,
                                                 0, rgb);
                }
                leds_pattern(rgb[0], rgb[1], rgb[2]);
            }
        }

        if (owner == SC_PRESENTATION_LISTENING && mode != MUSE_MODE_LISTENING) {
            /* The press itself before the mode turns to listening, or
             * a call whose view says Listening while the mode is stale:
             * the same blue pulse, dim in quiet hours, black on a low
             * or unread battery. A call also eases to centre. */
            if (in_call && !quiet_hours && !low_battery && !unread &&
                listening_animation && listening_animation->live_pose) {
                animation_pose_target(listening_animation,
                                      (now - listening_since_us) / 1000,
                                      listening_start_yaw, listening_start_pitch,
                                      false, &target_yaw, &target_pitch);
            }
            if (low_battery || unread) {
                leds_pattern(0, 0, 0);
            } else {
                uint8_t rgb[3] = { 0, 0, 0 };
                if (listening_animation && listening_animation->live_rgb) {
                    listening_animation->live_rgb((now - listening_since_us) / 1000,
                                                  0, rgb);
                }
                leds_pattern(rgb[0], rgb[1], rgb[2]);
            }
        }

        if (owner == SC_PRESENTATION_DEVELOPER && preview && preview->live_pose) {
            /* A pose-driven Developer preview renders the canonical
             * timeline and returns to the default pose at its end.
             * Quiet hours, a low battery and an unread gauge hold
             * the current pose and write no servo goals. */
            if (quiet_hours || ptt_lights_only || low_battery || unread) {
                target_yaw = sent_yaw;
                target_pitch = sent_pitch;
            } else {
                animation_pose_target(preview, (now - preview_since_us) / 1000,
                                      preview_start_yaw, preview_start_pitch, true,
                                      &target_yaw, &target_pitch);
                if (!torque_active) {
                    scs_set_torque(SERVO_ID_YAW, true);
                    scs_set_torque(SERVO_ID_PITCH, true);
                    pitch_stall_reset();
                    torque_active = true;
                }
                idle_settle_ticks = 0;
                idle_led_ticks = 0;
            }
        }

        animation_light(now, lit, mode, quiet_hours, low_battery, unread);

        /* The celebration rainbow, while its dance runs: it takes
         * priority over every other light setting, overriding the mode
         * patterns above, an explicit Muse colour (the yellow
         * notification or a manual colour), a wake's
         * ack/curious/afterglow and the error/listening patterns
         * (sc_celebration_shows). Only quiet hours, which refuse the
         * celebration, and a low or unread battery suppress it. An
         * explicit colour it overrode is redrawn once the rainbow stops
         * showing, if it is still on, so a pending notification comes
         * back. When it stops showing in idle with no colour to restore,
         * the LEDs go black once rather than freezing the last frame. */
        {
            static bool rainbow_shown;
            static bool rainbow_restore_light;   /* an explicit colour to redraw after */
            static bool rainbow_restore_issued;  /* redraw asked, re-show not confirmed */
            static bool rainbow_blacked;         /* the last frame already blacked once */
            int64_t celeb_elapsed_ms = -1, celeb_total_ms = 0;
            taskENTER_CRITICAL(&s_muse_lock);
            if (s_muse_head.running && s_muse_head.cur.kind == SC_MOVE_CELEBRATE) {
                celeb_elapsed_ms = (now - s_muse_head.cur_start_us) / 1000;
                celeb_total_ms = sc_move_duration_ms(&s_muse_head.cur);
            }
            taskEXIT_CRITICAL(&s_muse_lock);
            bool shows = celeb_elapsed_ms >= 0 &&
                         sc_celebration_shows(quiet_hours, low_battery, unread);
            if (shows) {
                uint8_t frame[PY32_LED_COUNT][3];
                for (int i = 0; i < PY32_LED_COUNT; i++) {
                    sc_rainbow_rgb(celeb_elapsed_ms, celeb_total_ms, i, MUSE_LIGHT_MAX, frame[i]);
                }
                if (stackchan_set_leds_frame(frame) == ESP_OK) {
                    if (lit) {
                        rainbow_restore_light = true;
                    }
                    s_muse_lit = false;
                    s_leds_black_unsent = false;
                    rainbow_shown = true;
                    rainbow_blacked = false;
                    rainbow_restore_issued = false;   /* a new dance confirms afresh */
                }
            } else if (rainbow_shown || rainbow_restore_light) {
                bool was_shown = rainbow_shown;
                rainbow_shown = false;
                if (low_battery) {
                    /* A low battery cancels the explicit colour too, so
                     * there is nothing left to restore. */
                    rainbow_restore_light = false;
                    rainbow_restore_issued = false;
                }
                if (rainbow_restore_light && !unread) {
                    if (!lit) {
                        /* The colour already ended: expired or cancelled
                         * during the dance, or in the one-loop gap before
                         * it could re-show. Nothing to restore; black
                         * the frame in idle rather than freezing it. */
                        if (mode == MUSE_MODE_IDLE &&
                            (!rainbow_blacked || s_leds_black_unsent)) {
                            rainbow_blacked = leds_black();
                        }
                        rainbow_restore_light = false;
                        rainbow_restore_issued = false;
                    } else if (rainbow_restore_issued) {
                        rainbow_restore_light = false;   /* restored */
                        rainbow_restore_issued = false;
                    } else {
                        /* The colour the rainbow overrode (a pending
                         * yellow notification, say) shows again next
                         * loop if it is still on. */
                        muse_light_redraw();
                        rainbow_restore_issued = true;
                    }
                }
                if ((low_battery || unread) &&
                    (was_shown || rainbow_restore_issued || s_leds_black_unsent) &&
                    (!rainbow_blacked || s_leds_black_unsent)) {
                    /* The battery guard masks the rainbow and defers the
                     * restore: black the frame once, whatever the mode
                     * or a pending colour, and keep the restore for
                     * when the gauge reads again. Clearing s_muse_lit
                     * first stops leds_black() redrawing the colour
                     * straight back on during the unread period. */
                    s_muse_lit = false;
                    rainbow_blacked = leds_black();
                    if (rainbow_blacked) {
                        rainbow_restore_issued = false;   /* re-issue on return */
                    }
                } else if (!lit && mode == MUSE_MODE_IDLE &&
                           (was_shown || s_leds_black_unsent) &&
                           (low_battery ||
                            (!wake_ack_lit && !wake_curious_lit &&
                             !(quiet_hours && wake_armed)))) {
                    /* Idle's own colours are dark, so black now rather
                     * than a frozen frame until its settle. A wake
                     * variant, or quiet's dim wake variant,
                     * already drew this loop and stands. */
                    (void)leds_black();
                }
            }
        }

        /* Muse's moves take the head over the patterns' goal, which they blend back to when done. While it listens,
         * from the talk press on (looked at now, not with this loop's mode), they end and the head holds where it
         * is, the patterns' goals too. */
        int muse_yaw = 0, muse_pitch = 0;
        unsigned gen = 0;
        bool still = muse_cancel_if_still();
        if (ptt_lights_only && !still) {
            /* No servo plan runs inside a push-to-talk turn, even
             * one queued during its Thinking or Speaking. */
            taskENTER_CRITICAL(&s_muse_lock);
            bool ptt_ended = (s_animation.on || sc_head_busy(&s_muse_head)) &&
                             muse_cancel_locked(false);
            taskEXIT_CRITICAL(&s_muse_lock);
            muse_log_cancel(ptt_ended, false, "push-to-talk is lights only");
            still = true;
        }
        /* A wake's curious or ack finishes the exact Developer travel
         * through capture, and a call's Listening animation eases to
         * centre on the user's turn. Push-to-talk and every other
         * listen hold the pose. */
        bool wake_motion = owner == SC_PRESENTATION_WAKE && !quiet_hours &&
                           !ptt_lights_only && !low_battery && !unread;
        bool call_motion = in_call && owner == SC_PRESENTATION_LISTENING &&
                           !quiet_hours && !low_battery && !unread;
        if (still && !wake_motion && !call_motion) {
            target_yaw = sent_yaw;
            target_pitch = sent_pitch;
        }
        /* A Developer or celebration plan blends back to the default
         * pose, never to a legacy state target underneath it. An
         * explicit move during thinking or speaking blends back to
         * that state's canonical pose. */
        int auto_yaw = owner == SC_PRESENTATION_DEVELOPER ||
                               owner == SC_PRESENTATION_CELEBRATION
                           ? YAW_CENTER : target_yaw;
        int auto_pitch = owner == SC_PRESENTATION_DEVELOPER ||
                                 owner == SC_PRESENTATION_CELEBRATION
                             ? PITCH_CENTER : target_pitch;
        bool muse = !low_battery && !still && !quiet_hours &&
                    muse_head(now, torque_was_on, sent_yaw, sent_pitch, auto_yaw, auto_pitch, &muse_yaw,
                              &muse_pitch, &gen);
        if (muse && muse_stale(gen)) {
            continue;   /* it came while the servos were asked where they are */
        }
        if (muse) {
            target_yaw = muse_yaw;
            target_pitch = muse_pitch;
            idle_settle_ticks = 0;   /* an idle after Muse's moves settles again, from where they left the head */
        }

        /* Apply safety clamps (including runtime pitch stall limits) */
        target_yaw = clamp_int(target_yaw, YAW_MIN, YAW_MAX);
        target_pitch = clamp_int(target_pitch, s_pitch_stall.runtime_min, s_pitch_stall.runtime_max);

        if (muse) {
            /* Muse's, every loop (its gestures are quicker): the stall check's read first (with torque on), then
             * torque if it's off and the goals, unless something came during that read. */
            int hold = 0;
            bool stalled = torque_active && pitch_stall_found(target_pitch, &hold);
            if (muse_stale(gen)) {
                continue;
            }
            if (!torque_active) {
                scs_set_torque(SERVO_ID_YAW, true);
                scs_set_torque(SERVO_ID_PITCH, true);
                pitch_stall_reset();
                torque_active = true;
            }
            diag_servo_goal(owner, mode, target_yaw, target_pitch,
                            sent_yaw, sent_pitch, true, mic_ring);
            scs_write_pos(SERVO_ID_YAW, (uint16_t)target_yaw, 40, 0);
            if (stalled) {
                target_pitch = hold;   /* held where it stalled */
                scs_write_pos(SERVO_ID_PITCH, (uint16_t)hold, 20, 0);
            } else {
                scs_write_pos(SERVO_ID_PITCH, (uint16_t)target_pitch, 40, 0);
            }
            sent_yaw = target_yaw;
            sent_pitch = target_pitch;
        } else if (!quiet_hours && !ptt_lights_only &&
                   (owner != SC_PRESENTATION_LISTENING || call_motion) &&
                   !(wake_armed && (wake_suppressed || wake_armed_in_quiet)) &&
                   !unread_masked &&
                   torque_active && !low_battery &&
                   (owner == SC_PRESENTATION_WAKE ||
                    owner == SC_PRESENTATION_THINKING ||
                    owner == SC_PRESENTATION_SPEAKING ||
                    owner == SC_PRESENTATION_DEVELOPER || call_motion ||
                    tick % 2 == 0)) {
            /* Quiet hours write no servo goals at all: torque state is left
             * as it was (holding if already on, released if already off),
             * and the head does not recenter, nod, tilt or celebrate.
             * Push-to-talk likewise writes no goals: lights only.
             * Named animations write every loop at the queued-move
             * speed, so live and Developer previews travel alike. */
            if (!still && !wake_motion && !call_motion && muse_cancel_if_still()) {
                target_yaw = sent_yaw;   /* a talk began during Muse's servo reads this loop: the head holds */
                target_pitch = sent_pitch;
            }
            int speed = owner == SC_PRESENTATION_WAKE ||
                                owner == SC_PRESENTATION_THINKING ||
                                owner == SC_PRESENTATION_SPEAKING ||
                                owner == SC_PRESENTATION_DEVELOPER || call_motion
                            ? 40 : 35;
            diag_servo_goal(owner, mode, target_yaw, target_pitch,
                            sent_yaw, sent_pitch, false, mic_ring);
            scs_write_pos(SERVO_ID_YAW, (uint16_t)target_yaw, speed, 0);
            /* Feedback is a UART wait in the motion loop. State poses
             * move slowly, so checking pitch stall every second loop
             * (about 80 ms) keeps protection without making every
             * call/wake loop wait for feedback. Muse's own quicker
             * moves above still check every loop. */
            if (tick % 2 != 0 || !pitch_check_stall(&target_pitch)) {
                scs_write_pos(SERVO_ID_PITCH, (uint16_t)target_pitch, speed, 0);
            }
            sent_yaw = target_yaw;
            sent_pitch = target_pitch;   /* what went out: the goal, or a stall's hold */
        }
    }
}

/* -------------------------------------------------------------------------
 * Muse Board Interface Implementation
 * ------------------------------------------------------------------------- */

static void key_hold_sync(void);

static esp_err_t init(void)
{
    ESP_RETURN_ON_ERROR(bsp_i2c_init(), TAG, "i2c init");

    /* Initialize AXP2101 PMU first for power sensing and power key */
    esp_err_t err = muse_pmu_init(bsp_i2c_get_handle(), true);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "PMU unavailable (%s): no talk button or battery status", esp_err_to_name(err));
    } else {
        s_pmu = true;
        key_hold_sync();   /* the hold-to-off on (PWR up); a write that fails is tried again from the first read */
    }

    /* The body's 5 V, which its LEDs run on, then the PY32L020 IO expander that drives them (with boot retry): with no
     * body answering the bus goes off again. With the body's power not confirmed (its 5 V not confirmed off, or the
     * AXP2101's protection not confirmed on), nothing this boot drives the body: the CoreS3's screen and voice carry
     * on. */
    body_power_t body = body_power_on();
    if (body != BODY_POWER_UNKNOWN) {
        py32_init(bsp_i2c_get_handle());
        si12t_init(bsp_i2c_get_handle());   /* no-op without the base */
        if (body == BODY_POWER_ON && !s_py32_dev && !body_power_off()) {
            ESP_LOGE(TAG, "no body answered, and the 5 V bus's switch-off wasn't confirmed");
            body = BODY_POWER_UNKNOWN;
        }
    }
    s_body_5v = body == BODY_POWER_ON;
    if (body == BODY_POWER_UNKNOWN) {
        s_body_fault = true;
        /* The servos are still told to let go (their UART puts no load on the bus): the PY32 keeps the servo power
         * an earlier boot left across a CoreS3 restart, and nothing else this boot would release their torque. */
        scs_uart_init();
        scs_set_torque(SERVO_ID_YAW, false);
        scs_set_torque(SERVO_ID_PITCH, false);
        ESP_LOGE(TAG, "the body's power couldn't be confirmed: the servos are told to let go and nothing else drives "
                      "the body this boot (the LEDs stay as they were)");
        return ESP_OK;
    }

    /* Initialize Servos UART (1 Mbps, GPIO 6 TX / GPIO 7 RX) */
    scs_uart_init();

    /* Spawn background motion & LED task on core 0 at priority 5.
     * Voice (6), wake (5) and UI (5) share the audio core; leaving
     * motion unpinned let it land there and starve for 632-1951 ms
     * during calls, halting curious and delaying the blue Listening
     * light. Core 0 carries chat/network work, and motion mostly
     * waits on I2C/UART, so priority 5 there keeps its 40 ms cadence
     * without pre-empting audio. */
    BaseType_t res = xTaskCreatePinnedToCoreWithCaps(stackchan_motion_task, "stk_act", 4096, NULL, 5,
                                                     &s_motion_task, 0, MUSE_BIG_CAPS);
    if (res != pdPASS) {
        res = xTaskCreatePinnedToCore(stackchan_motion_task, "stk_act", 4096, NULL, 5, &s_motion_task, 0);
        if (res != pdPASS) {
            ESP_LOGW(TAG, "Failed to create Stack-Chan motion task");
        }
    }

    return ESP_OK;
}

/* LVGL's read of the BSP's touch panel (muse_lcd_indev_read: a failed read is no lift and no release). */
static esp_lcd_touch_handle_t s_touch;

static void touch_read(lv_indev_t *indev, lv_indev_data_t *data)
{
    (void)indev;
    muse_lcd_indev_read(s_touch, data);
}

/* The steps of the BSP's bsp_display_start_with_config(), through its public
 * calls, so the board holds the touch panel's handle for touch_read. Two
 * 6.4 KB internal DMA buffers, not the BSP's default full-height one; its
 * LVGL port supplies byte swapping and the panel/touch orientation. */
static lv_display_t *display_start(lv_indev_t **touch)
{
    lvgl_port_cfg_t port_cfg = ESP_LVGL_PORT_INIT_CONFIG();
    port_cfg.task_affinity = MUSE_UI_CORE;
    port_cfg.task_priority = MUSE_UI_PRIORITY;
    port_cfg.task_stack = 10240;
    if (lvgl_port_init(&port_cfg) != ESP_OK) {
        return NULL;
    }
    esp_lcd_panel_handle_t panel;
    esp_lcd_panel_io_handle_t io;
    const bsp_display_config_t panel_cfg = {
        .max_transfer_sz = BSP_LCD_H_RES * CONFIG_BSP_LCD_DRAW_BUF_HEIGHT * sizeof(uint16_t),
    };
    if (bsp_display_new(&panel_cfg, &panel, &io) != ESP_OK) {
        return NULL;
    }
    esp_lcd_panel_disp_on_off(panel, true);
    const lvgl_port_display_cfg_t disp_cfg = {
        .io_handle = io,
        .panel_handle = panel,
        .buffer_size = BSP_LCD_H_RES * CONFIG_BSP_LCD_DRAW_BUF_HEIGHT,
        .double_buffer = true,
        .hres = BSP_LCD_H_RES,
        .vres = BSP_LCD_V_RES,
        .flags = { .buff_dma = true, .buff_spiram = false, .swap_bytes = BSP_LCD_BIGENDIAN ? true : false },
    };
    lv_display_t *disp = lvgl_port_add_disp(&disp_cfg);
    if (!disp || bsp_touch_new(NULL, &s_touch) != ESP_OK) {
        return NULL;
    }
    const lvgl_port_touch_cfg_t touch_cfg = { .disp = disp, .handle = s_touch };
    *touch = lvgl_port_add_touch(&touch_cfg);
    if (!*touch) {
        return NULL;
    }
    lvgl_port_lock(0);
    lv_indev_set_read_cb(*touch, touch_read);
    lv_display_add_event_cb(disp, display_timing_event, LV_EVENT_ALL, NULL);
    lvgl_port_unlock();
    return disp;
}

static bool display_lock(int timeout_ms)
{
    int64_t since_us = esp_timer_get_time();
    bool locked = bsp_display_lock(timeout_ms < 0 ? 0 : (uint32_t)timeout_ms);
    int64_t now = esp_timer_get_time();
    timing_add(&s_timing.lock_wait, now - since_us);
    if (!locked) {
        taskENTER_CRITICAL(&s_timing_lock);
        s_timing.lock_timeouts++;
        taskEXIT_CRITICAL(&s_timing_lock);
        return false;
    }
    taskENTER_CRITICAL(&s_timing_lock);
    if (s_display_lock_owner == xTaskGetCurrentTaskHandle()) {
        s_display_lock_depth++;
    } else {
        s_display_lock_owner = xTaskGetCurrentTaskHandle();
        s_display_lock_depth = 1;
        s_display_lock_since_us = now;
    }
    taskEXIT_CRITICAL(&s_timing_lock);
    return true;
}

static void display_unlock(void)
{
    int64_t hold_us = -1;
    taskENTER_CRITICAL(&s_timing_lock);
    if (s_display_lock_owner == xTaskGetCurrentTaskHandle() && s_display_lock_depth) {
        if (--s_display_lock_depth == 0) {
            hold_us = esp_timer_get_time() - s_display_lock_since_us;
            s_display_lock_owner = NULL;
        }
    }
    taskEXIT_CRITICAL(&s_timing_lock);
    if (hold_us >= 0) timing_add(&s_timing.lock_hold, hold_us);
    bsp_display_unlock();
}

static void set_brightness(int pct)
{
    /* One write. With CONFIG_BSP_ERROR_CHECK (the default) a level the PMU refuses aborts in the BSP; an error
     * returned here is its LDO-enable step's, after the level was written. */
    esp_err_t err = bsp_display_brightness_set(pct);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "backlight %d%%: %s", pct, esp_err_to_name(err));
    }
}

static esp_err_t audio_init(esp_codec_dev_handle_t *spk, esp_codec_dev_handle_t *mic)
{
    const i2s_std_config_t cfg = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(MUSE_AUDIO_RATE),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO),
        .gpio_cfg = {
            .mclk = BSP_I2S_MCLK,
            .bclk = BSP_I2S_SCLK,
            .ws = BSP_I2S_LCLK,
            .dout = BSP_I2S_DOUT,
            .din = BSP_I2S_DSIN,
        },
    };
    ESP_RETURN_ON_ERROR(bsp_audio_init(&cfg), TAG, "duplex audio init");
    *spk = s_spk = bsp_audio_codec_speaker_init();
    *mic = s_mic = bsp_audio_codec_microphone_init();
    return *spk && *mic ? ESP_OK : ESP_FAIL;
}

static void set_mic_gain(esp_codec_dev_handle_t mic, int db)
{
    db = (db / 3) * 3;
    esp_codec_dev_set_in_gain(mic, db == 33 ? 34.5f : (float)db);
}

static void keys_stale(void)
{
    s_keys_stale = true;
    s_stale_release_sent = false;
    s_press_due_us = 0;   /* a press held back is drained too */
}

/* The hold-off follows the key, as for any edge a read saw: off at a lone
 * press, on at a release. Both edges in one read leave the key up: a tap, a
 * click after the release of a press held (the latch's short press;
 * muse_pmu_poll_key_witnessed reports a release and a new press still down
 * at two reads), or in the drain a press already seen (its clear failed) and
 * its release after it. The hold-to-off, the hardware's own way off, comes
 * back on, as poll_buttons() counts PWR as up. */
static void key_hold_follows(unsigned key)
{
    bool press = key & MUSE_PMU_KEY_PRESS, release = key & MUSE_PMU_KEY_RELEASE;
    if (press || release) {
        s_hold_wanted = release;
    }
}

/* The PMU takes the wanted hold-off unless it already has it (I2C: it may
 * take a while, or time out). A write that fails leaves it not known, and
 * each read after tries again, an empty latch's too, until one succeeds; no
 * key edge comes of it. */
static void key_hold_sync(void)
{
    static int64_t retry_after_us;
    if (s_hold_applied == s_hold_wanted) {
        retry_after_us = 0;
        return;
    }
    int64_t now = esp_timer_get_time();
    if (now < retry_after_us) {
        return;   /* a timing-out PMU must not monopolise shared I2C */
    }
    s_hold_applied = muse_pmu_set_key_shutdown(s_hold_wanted) == ESP_OK ? s_hold_wanted : -1;
    retry_after_us = s_hold_applied == s_hold_wanted ? 0 : now + 500000;
}

/* What one read saw while the latch is stale (its hold-off already
 * followed): a press is no press now (the key goes up and down again for the
 * next one); a release ends what it ends, reported once, even when the clear
 * after its read failed. */
static unsigned stale_edges(unsigned key)
{
    bool release = key & MUSE_PMU_KEY_RELEASE;
    if (!release || s_stale_release_sent) {
        return 0;
    }
    s_stale_release_sent = true;
    return MUSE_BTN_TALK_RELEASE;
}

/* Empties the PMU's key latch of edges of unknown age: a complete read (read
 * and cleared), then a complete read that finds it empty, which starts the
 * next fresh read's window. Until both succeed it stays stale. */
static unsigned stale_keys_drain(void)
{
    static bool logged;
    static int64_t retry_after_us;
    if (esp_timer_get_time() < retry_after_us) {
        return 0;   /* back off: repeated stale drains starved motion/LEDs */
    }
    unsigned key = 0, again = 0;
    int64_t at = 0;
    esp_err_t err = muse_pmu_poll_key_witnessed(&key);
    if (err == ESP_OK) {
        at = esp_timer_get_time();
        err = muse_pmu_poll_key_witnessed(&again);
        if (err == ESP_OK && again) {
            err = ESP_ERR_INVALID_STATE;   /* latched since the first read: not empty yet */
        }
    }
    key_hold_follows(key);
    key_hold_follows(again);
    key_hold_sync();
    unsigned ev = stale_edges(key);
    ev |= stale_edges(again);
    if (err == ESP_OK) {
        s_keys_stale = logged = false;
        s_key_read_us = at;
        retry_after_us = 0;
    } else {
        retry_after_us = esp_timer_get_time() + 250000;
        if (!logged) {
            logged = true;
            ESP_LOGW(TAG, "power key's latch not emptied yet (%s): no press counts", esp_err_to_name(err));
        }
    }
    return ev;
}

static unsigned poll_buttons_inner(void)
{
    static unsigned tick;
    static bool held, click_down;   /* PWR down at the last read; a click's release, due at this poll */
    unsigned ev = click_down ? MUSE_BTN_TALK_RELEASE : 0;
    click_down = false;
    if (!s_pmu || !muse_pmu_key_due(&tick, PMU_KEY_EVERY)) {
        return ev;
    }
    if (s_keys_stale) {
        unsigned drained = stale_keys_drain();   /* a release at most: no press counts */
        held = held && !(drained & MUSE_BTN_TALK_RELEASE);
        return ev | drained;
    }
    int64_t at = esp_timer_get_time();
    unsigned key = 0;
    esp_err_t err = muse_pmu_poll_key_witnessed(&key);
    key_hold_follows(key);
    key_hold_sync();
    /* The last step before a press goes out, after everything here that may block: a failed read or clear, or
     * edges that may be older than a press may be by now, are drained first, so none of them counts as a
     * press. A press the last read held back was latched by it: its age runs from the read before that one. */
    int64_t since = s_press_due_us ? s_press_due_us : s_key_read_us;
    if (err != ESP_OK || !s_key_read_us || esp_timer_get_time() - since > (int64_t)KEY_FRESH_MS * 1000) {
        keys_stale();
        unsigned seen = stale_edges(key);
        held = held && !(seen & MUSE_BTN_TALK_RELEASE);
        return ev | seen;
    }
    s_press_due_us = muse_pmu_key_press_due() ? s_key_read_us : 0;
    s_key_read_us = at;
    bool press = key & MUSE_PMU_KEY_PRESS, release = key & MUSE_PMU_KEY_RELEASE;
    if (press && release) {
        /* Both edges in one read: a click from up (a press and its release, a tap); held at the last read, its
         * release, a new press and that one's release too (a new press still down comes at the next read:
         * muse_pmu_poll_key). Either way PWR counts as up after it: held, the new press takes the turn
         * (talk_button's order) and lets it go at the next poll, so a turn never stays open with PWR up (one still
         * held talks again at its next press). The hold-to-off is back on (key_hold_follows). */
        ev |= MUSE_BTN_TALK_PRESS | MUSE_BTN_TALK_RELEASE;
        click_down = held;
        held = false;
    } else if (press || release) {
        held = press;
        ev |= press ? MUSE_BTN_TALK_PRESS : MUSE_BTN_TALK_RELEASE;
    }
    return ev;
}

static unsigned poll_buttons(void)
{
    int64_t since_us = esp_timer_get_time();
    unsigned ev = poll_buttons_inner();
    timing_add(&s_timing.power_key, esp_timer_get_time() - since_us);
    return ev;
}

static esp_err_t read_power(muse_power_t *out)
{
    int64_t since_us = esp_timer_get_time();
    /* The percentage only while the gauge reads back on: it decides the low-battery shutdown. */
    esp_err_t err = s_pmu ? muse_pmu_read_power_gauged(out) : ESP_ERR_INVALID_STATE;
    timing_add(&s_timing.power_read, esp_timer_get_time() - since_us);
    return err;
}

/* A power-off's last writes before the PMU's: torque off, the LEDs off, for
 * the request it holds the motion task with (s_motion_released). */
static void motion_release(void)
{
    scs_set_torque(SERVO_ID_YAW, false);
    scs_set_torque(SERVO_ID_PITCH, false);
    atomic_store(&s_motion_release_lit, stackchan_set_leds_rgb(0, 0, 0) != ESP_OK);
    atomic_store(&s_motion_released, atomic_load(&s_motion_req));
}

static esp_err_t power_off_now(void)
{
    ESP_RETURN_ON_ERROR(bsp_display_backlight_off(), TAG, "backlight off");
    display_lock(0);
    esp_err_t err = lvgl_port_stop();
    display_unlock();
    ESP_RETURN_ON_ERROR(err, TAG, "display stop");
    if (s_spk) {
        esp_codec_dev_close(s_spk);
    }
    if (s_mic) {
        esp_codec_dev_close(s_mic);
    }
    motion_release();
    return muse_pmu_power_off();
}

/* A new stop request, published: its word (never 0). */
static unsigned motion_request(void)
{
    if (!++s_motion_gen) {
        ++s_motion_gen;
    }
    atomic_store(&s_motion_req, s_motion_gen);
    return s_motion_gen;
}

/* The motion task stops between writes first, so a power-off's own servo
 * and LED writes are the last ones. True once it has acknowledged this
 * request's word within MOTION_STOP_WAIT_MS of asking (esp_timer, read before
 * the request goes out); an older word's acknowledgement, or one seen only
 * after the deadline, is no stop. */
static bool motion_pause(void)
{
    if (!s_motion_task) {
        return true;
    }
    int64_t deadline = esp_timer_get_time() + (int64_t)MOTION_STOP_WAIT_MS * 1000;
    unsigned req = motion_request();
    for (;;) {
        bool acked = atomic_load(&s_motion_ack) == req;
        if (esp_timer_get_time() > deadline) {
            return false;
        }
        if (acked) {
            return true;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

/* Not powered off after all: the motion task carries on. */
static void motion_resume(void)
{
    atomic_store(&s_motion_req, 0);
    if (s_motion_task) {
        xTaskNotifyGive(s_motion_task);
    }
}

static void power_off_animation(void)
{
    if (muse_settings_quiet_hours_active()) return;   /* quiet: no servo/LED sleep */
    /* Clear notification colours first so no overlay rides over the
     * fade and nothing flashes back as sleep ends. */
    taskENTER_CRITICAL(&s_muse_lock);
    sc_light_cancel(&s_muse_light);
    for (int i=0;i<PY32_LED_COUNT;i++) s_led_overlay.led[i].on=false;
    s_led_overlay.dirty = true;
    taskEXIT_CRITICAL(&s_muse_lock);
    const char *why = NULL;
    if (stackchan_animation_run_id("sleep", &why) != ESP_OK) {
        ESP_LOGI(TAG, "power-down sleep skipped: %s", why ? why : "not now");
        return;
    }
    ESP_LOGI(TAG, "power-down sleep: sleepy droop, Purrito orange fading to black");
    int64_t deadline = esp_timer_get_time() + 3800000;   /* bounded: shutdown proceeds regardless */
    while (esp_timer_get_time() < deadline) {
        taskENTER_CRITICAL(&s_muse_lock);
        bool on = s_animation.on;
        taskEXIT_CRITICAL(&s_muse_lock);
        if (!on) break;
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

static esp_err_t power_off(void)
{
    ESP_RETURN_ON_FALSE(s_pmu, ESP_ERR_INVALID_STATE, TAG, "no PMU");
    (void)motion_pause();   /* a person asked: it goes ahead after the wait either way */
    esp_err_t err = power_off_now();
    motion_resume();   /* only reached if it didn't power off */
    return err;
}

/* muse_board_t.power_off_low_battery: the display, codecs and Muse stay as
 * they are until the AXP2101 cuts, and it cuts only while it still reads no
 * VBUS and a battery the rechecks keep the shutdown for (below
 * BATTERY_OFF_BELOW_PCT + MUSE_BATTERY_SHUTDOWN_HYSTERESIS_PCT), so a cut it
 * calls off needs nothing put back. A motion task that hasn't stopped calls
 * it off too, with nothing written. */
static esp_err_t power_off_low_battery(void)
{
    ESP_RETURN_ON_FALSE(s_pmu, ESP_ERR_INVALID_STATE, TAG, "no PMU");
    esp_err_t err = ESP_ERR_TIMEOUT;
    if (motion_pause()) {
        motion_release();
        err = muse_pmu_power_off_if_battery_below(BATTERY_OFF_BELOW_PCT + MUSE_BATTERY_SHUTDOWN_HYSTERESIS_PCT);
    }
    motion_resume();   /* only reached if it didn't power off */
    return err;
}

/* Clears bit in one of the AW9523's output latches, keeping its other outputs, up to three tries: whether the latch
 * reads it clear. */
static bool safe_latch_clear(i2c_master_dev_handle_t aw, uint8_t reg, uint8_t bit)
{
    for (int i = 0; i < 3; i++) {
        uint8_t v;
        if (body_reg_read(aw, reg, &v) != ESP_OK) {
            continue;
        }
        if (!(v & bit)) {
            return true;
        }
        uint8_t buf[2] = { reg, (uint8_t)(v & ~bit) };
        (void)i2c_master_transmit(aw, buf, sizeof(buf), 50);
    }
    uint8_t v;
    return body_reg_read(aw, reg, &v) == ESP_OK && !(v & bit);
}

/* SAFE mode (muse_board_t.safe_display_off), nothing else of the board up. First the body: an earlier boot may have
 * left its servos holding (the PY32 keeps their power across a CoreS3 restart), its 5 V on (the LEDs lit in their
 * last colour), or the AXP2101's DCDC under-voltage power-off off (a crash inside the switch-on). The servos are
 * told to let go; the bus switch opens, then the boost goes off once the switch reads open (never the boost off
 * under a closed switch), straight to the AW9523's latches; the protection goes back on. Then the backlight. */
static void safe_display_off(void)
{
    scs_uart_init();   /* the servos first: their UART needs no I2C */
    scs_set_torque(SERVO_ID_YAW, false);
    scs_set_torque(SERVO_ID_PITCH, false);
    if (bsp_i2c_init() != ESP_OK) {
        ESP_LOGE(TAG, "SAFE mode: no I2C: the body's 5 V and the AXP2101's protection not checked");
        return;
    }
    i2c_master_dev_handle_t aw = body_dev(AW9523_I2C_ADDR);
    if (!aw || !safe_latch_clear(aw, AW9523_REG_OUTPUT_P0, (uint8_t)BODY_BUS_OUT_EN) ||
        !safe_latch_clear(aw, AW9523_REG_OUTPUT_P0 + 1, (uint8_t)(BODY_BOOST_EN >> 8))) {
        ESP_LOGE(TAG, "SAFE mode: the body's 5 V switch-off not confirmed");
    }
    if (aw) {
        i2c_master_bus_rm_device(aw);
    }
    i2c_master_dev_handle_t pmu = body_dev(AXP2101_I2C_ADDR);
    uint8_t uvp;
    if (!pmu || !axp2101_uvp_read(pmu, &uvp)) {
        ESP_LOGE(TAG, "SAFE mode: the AXP2101's DCDC under-voltage power-off can't be read");
    } else if ((uvp & AXP2101_DC_UVP_OFF) != AXP2101_DC_UVP_OFF &&
               !axp2101_uvp_set(pmu, (uint8_t)(uvp | AXP2101_DC_UVP_OFF))) {
        ESP_LOGE(TAG, "SAFE mode: the AXP2101's DCDC under-voltage power-off not confirmed back");
    }
    if (pmu) {
        i2c_master_bus_rm_device(pmu);
    }
    bsp_display_backlight_off();   /* the AXP2101's backlight LDO off (the BSP opens the PMU itself) */
}

static const muse_board_t s_board = {
    .name = "M5Stack Stack-Chan",
    .width = BSP_LCD_H_RES,
    .height = BSP_LCD_V_RES,
    .round = false,
    .touch = true,
    .diagonal_in = 2.0f,
    .talk_button = "power",
    .talk_hint = { LV_ALIGN_TOP_RIGHT, -8, 8 },   /* call button, right corner */
    .talk_hint_call_button = true,
    .speaker_volume_max_percent = 120,   /* display 0-100 maps linearly to internal 0-120 */
    .touch_talk = true,
    .frame_ms = 40,
    .init = init,
    .display_start = display_start,
    .display_lock = display_lock,
    .display_unlock = display_unlock,
    .set_brightness = set_brightness,
    .safe_display_off = safe_display_off,
    .audio_init = audio_init,
    .mic_slot = -1,
    .set_mic_gain = set_mic_gain,
    .poll_buttons = poll_buttons,
    .read_power = read_power,
    .charged = MUSE_CHARGED_DONE,   /* the AXP2101's charge-done state */
    .screen_on_external_power = true,
    .power_off = power_off,
    .power_off_animation = power_off_animation,
    .power_off_low_battery = power_off_low_battery,
    .battery_shutdown_below_pct = BATTERY_OFF_BELOW_PCT,
    .keys_stale = keys_stale,
};

const muse_board_t *muse_board_get(void)
{
    return &s_board;
}
