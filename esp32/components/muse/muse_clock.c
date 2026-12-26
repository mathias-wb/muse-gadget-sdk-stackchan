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
#include "muse_clock.h"
#include "muse_owner_keys.h"

#include <string.h>
#include <sys/time.h>

#include "esp_attr.h"
#include "esp_log.h"
#include "esp_netif_sntp.h"
#include "esp_sntp.h"
#include "freertos/FreeRTOS.h"
#include "nvs.h"

static const char *TAG = "muse_clock";

#define NVS_NS MUSE_CLOCK_NS   /* muse_owner_keys.h */
#define SYNCED_MAGIC 0x434C4B53u   /* "CLKS" */

/* Survives a software restart, as the system time does. */
static RTC_NOINIT_ATTR uint32_t s_synced;
static int16_t s_offset;
static uint8_t s_flags;
static int16_t s_saved_offset;   /* what NVS holds */
static uint8_t s_saved_flags;
static bool s_loaded;
static bool s_has_offset;
static bool s_sntp_started;
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;

static void load(void)
{
    if (s_loaded) {
        return;
    }
    s_loaded = true;
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) == ESP_OK) {
        int16_t off;
        uint8_t fl;
        if (nvs_get_i16(h, MUSE_CLOCK_KEY_OFFSET, &off) == ESP_OK) {
            s_offset = s_saved_offset = off;
            s_has_offset = true;
        }
        if (nvs_get_u8(h, "flags", &fl) == ESP_OK) {
            s_flags = s_saved_flags = fl;
        }
        nvs_close(h);
    }
}

void muse_clock_set(int64_t unix_ms, bool has_offset, int16_t offset_min, bool has_flags, uint8_t flags, bool store)
{
    load();
    struct timeval tv = { .tv_sec = (time_t)(unix_ms / 1000), .tv_usec = (suseconds_t)((unix_ms % 1000) * 1000) };
    if (tv.tv_usec < 0) {
        tv.tv_sec -= 1;
        tv.tv_usec += 1000000;
    }
    settimeofday(&tv, NULL);
    portENTER_CRITICAL(&s_mux);
    if (has_offset) {
        s_offset = offset_min;
        s_has_offset = true;
    }
    if (has_flags) {
        s_flags = flags;
    }
    bool first = s_synced != SYNCED_MAGIC;
    s_synced = SYNCED_MAGIC;
    int16_t off = s_offset;
    uint8_t fl = s_flags;
    portEXIT_CRITICAL(&s_mux);
    if (store && (off != s_saved_offset || fl != s_saved_flags)) {
        /* Only when they change: no flash write on every connection. */
        nvs_handle_t h;
        if (nvs_open(NVS_NS, NVS_READWRITE, &h) == ESP_OK) {
            nvs_set_i16(h, MUSE_CLOCK_KEY_OFFSET, off);
            nvs_set_u8(h, "flags", fl);
            if (nvs_commit(h) == ESP_OK) {
                s_saved_offset = off;
                s_saved_flags = fl;
            }
            nvs_close(h);
        }
    }
    ESP_LOGI(TAG, "set from the phone%s: UTC offset %+d min, %s clock%s", first ? " (first since power-on)" : "",
             off, fl & 1 ? "24-hour" : "12-hour", store ? "" : " (not stored: no token proof)");
}

void muse_clock_forget_owner(void)
{
    load();
    portENTER_CRITICAL(&s_mux);
    s_offset = 0;
    s_has_offset = false;
    s_flags = 0;
    s_saved_offset = 0;   /* what NVS holds once its records are erased: the next owner's are stored, any value */
    s_saved_flags = 0;
    portEXIT_CRITICAL(&s_mux);
}

void muse_clock_get(int64_t *unix_ms, int16_t *offset_min, uint8_t *flags)
{
    load();
    struct timeval tv;
    gettimeofday(&tv, NULL);
    int64_t now_ms = (int64_t)tv.tv_sec * 1000 + tv.tv_usec / 1000;
    /* SNTP (started for quiet hours) sets system time without phone magic. */
    *unix_ms = (s_synced == SYNCED_MAGIC || now_ms > 1704067200000LL) ? now_ms : INT64_MIN;
    *offset_min = s_offset;
    *flags = s_flags;
}

static int64_t days_from_civil(int y, unsigned m, unsigned d)
{
    y -= m <= 2;
    int era = (y >= 0 ? y : y - 399) / 400;
    unsigned yoe = (unsigned)(y - era * 400);
    unsigned doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
    unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    return (int64_t)era * 146097 + (int64_t)doe - 719468;
}
static int16_t london_offset_min(time_t utc)
{
    struct tm tm; gmtime_r(&utc, &tm);
    int year = tm.tm_year + 1900;
    int64_t mar31 = days_from_civil(year, 3, 31), oct31 = days_from_civil(year, 10, 31);
    /* 1970-01-01 Thursday: weekday = (days + 4) % 7, Sunday 0. */
    int64_t bst_start = (mar31 - (mar31 + 4) % 7) * 86400 + 3600;
    int64_t bst_end = (oct31 - (oct31 + 4) % 7) * 86400 + 3600;
    return (utc >= bst_start && utc < bst_end) ? 60 : 0;
}

void muse_clock_ensure_sntp(void)
{
    if (s_sntp_started || esp_sntp_enabled()) { s_sntp_started = true; return; }
    esp_sntp_config_t cfg = ESP_NETIF_SNTP_DEFAULT_CONFIG("pool.ntp.org");
    esp_err_t err = esp_netif_sntp_init(&cfg);
    if (err == ESP_OK) {
        s_sntp_started = true;
        ESP_LOGI(TAG, "SNTP started for quiet hours");
    } else {
        static bool warned;
        if (!warned) { warned = true; ESP_LOGW(TAG, "SNTP start failed: %s", esp_err_to_name(err)); }
    }
}

bool muse_clock_local(struct tm *out)
{
    int64_t ms;
    int16_t off;
    uint8_t fl;
    muse_clock_get(&ms, &off, &fl);
    if (ms == INT64_MIN) {
        return false;
    }
    if (!s_has_offset) off = london_offset_min((time_t)(ms / 1000));
    time_t t = (time_t)(ms / 1000) + (time_t)off * 60;
    gmtime_r(&t, out);
    return true;
}

bool muse_clock_24h(void)
{
    load();
    return s_flags & 1;
}
