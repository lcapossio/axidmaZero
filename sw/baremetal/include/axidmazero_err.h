/*
 * axidmaZero - bare-metal driver return codes
 * Author: Leonardo Capossio - bard0 design - hello@bard0.com
 * Copyright (c) 2026 Leonardo Capossio
 * SPDX-License-Identifier: GPL-2.0-only OR Apache-2.0
 *
 * Shared by the full (axidmazero.h) and lite (axidmazero_lite.h) drivers.
 */
#ifndef AXIDMAZERO_ERR_H
#define AXIDMAZERO_ERR_H

/* Return codes */
#define AXDZ_OK          0
#define AXDZ_E_ID       -1   /* ID register is not "AXDZ" */
#define AXDZ_E_ABI      -2   /* unsupported ABI major/minor */
#define AXDZ_E_INVAL    -3   /* bad argument or configuration */
#define AXDZ_E_STATE    -4   /* queue not in a state that allows the call */
#define AXDZ_E_FULL     -5   /* no SQ space */
#define AXDZ_E_EMPTY    -6   /* nothing to poll */
#define AXDZ_E_TIMEOUT  -7   /* bounded wait expired */
#define AXDZ_E_FAULT    -8   /* queue is in FAULT */
#define AXDZ_E_UNSUPPORTED -9 /* needs a capability the core lacks */
#define AXDZ_E_PENDING  -10  /* completions to consume first */

#endif /* AXIDMAZERO_ERR_H */
