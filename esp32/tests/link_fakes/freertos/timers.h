/* Copyright (c) Meta Platforms, Inc. and affiliates. SPDX-License-Identifier: Apache-2.0 */
#pragma once
#include "freertos/FreeRTOS.h"
#include <stdint.h>
#ifdef LINK_FAKE_CUSTOM_TASKS
BaseType_t xTimerPendFunctionCall(void (*fn)(void *, uint32_t), void *arg, uint32_t value, TickType_t wait);
void vTaskDeleteWithCaps(void *task);
void vTaskSuspend(void *task);
#else
static inline BaseType_t xTimerPendFunctionCall(void (*fn)(void *, uint32_t), void *arg, uint32_t value, TickType_t wait) {
    (void)wait; fn(arg, value); return pdPASS;
}
static inline void vTaskDeleteWithCaps(void *task) { (void)task; }
static inline void vTaskSuspend(void *task) { (void)task; }
#endif
