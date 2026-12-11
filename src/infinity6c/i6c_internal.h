/*
 * i6c_internal.h -- what every Infinity6C backend file shares: the public HAL
 * types, the log macros and the platform name.
 *
 * The backend is self-contained, as hal_novatek.c is: it does not include
 * hal_internal.h, whose type shims and SDK includes are Ingenic IMP's.
 *
 * Copyright (C) 2026 Thingino Project
 * SPDX-License-Identifier: MIT
 */

#ifndef I6C_INTERNAL_H
#define I6C_INTERNAL_H

#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "raptor_hal.h"
#include "hal_log.h"

#define HAL_PLATFORM_NAME "INFINITY6C"

/* The capability table, src/infinity6c/hal_caps.c. */
extern const rss_hal_caps_t i6c_hal_caps;

/*
 * The context rss_hal_create hands out. The backend's own state lives in
 * infinity6c_state_t (infinity6c_state.h); the context carries what the
 * daemons read through the ops.
 */
struct rss_hal_ctx {
    const rss_hal_ops_t *ops;
    rss_hal_caps_t caps;

    /* Flip state per sensor, read back by the flip getters */
    int hflip_state[RSS_MAX_SENSORS];
    int vflip_state[RSS_MAX_SENSORS];

    /* The backend's state (infinity6c_state_t), set at create */
    void *platform;
};

#endif /* I6C_INTERNAL_H */
