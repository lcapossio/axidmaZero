// axidmaZero - elaboration-time build parameter check
// Author: Leonardo Capossio - bard0 design - hello@bard0.com
// Copyright (c) 2026 Leonardo Capossio
// SPDX-License-Identifier: Apache-2.0
//
// `AXDZ_CHECK(label, bad, msg) inside a generate region refuses a build:
// $error stops synthesis and Verilator at elaboration; Icarus ignores
// elaboration tasks, so the initial $fatal stops its simulation instead.

`ifndef AXIDMAZ_CHECK_VH
`define AXIDMAZ_CHECK_VH

`define AXDZ_CHECK(label, bad, msg) \
    if (bad) begin : label \
        $error(msg); \
        initial $fatal(1, msg); \
    end

`endif
