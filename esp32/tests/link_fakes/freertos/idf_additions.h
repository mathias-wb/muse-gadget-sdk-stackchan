/* Copyright (c) Meta Platforms, Inc. and affiliates. SPDX-License-Identifier: Apache-2.0 */
#pragma once
#include "freertos/task.h"
#ifdef LINK_FAKE_CUSTOM_TASKS
BaseType_t xTaskCreateWithCaps(TaskFunction_t task, const char *name, unsigned stack_depth,
                               void *params, unsigned priority, TaskHandle_t *out_handle, int caps);
#else
static inline BaseType_t xTaskCreateWithCaps(TaskFunction_t task, const char *name, unsigned stack_depth,
                                             void *params, unsigned priority, TaskHandle_t *out_handle, int caps) {
    (void)caps;
    return xTaskCreate(task, name, stack_depth, params, priority, out_handle);
}
#endif
