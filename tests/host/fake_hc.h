// SPDX-License-Identifier: BSD-2-Clause
//
// Copyright (C) 2026 Mintsuki and contributors.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
// 1. Redistributions of source code must retain the above copyright notice,
//    this list of conditions and the following disclaimer.
//
// 2. Redistributions in binary form must reproduce the above copyright notice,
//    this list of conditions and the following disclaimer in the documentation
//    and/or other materials provided with the distribution.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

// A fake host controller in place of the xHCI driver, whose root ports lead to
// models of devices, and the loop that runs it on the fake clock.

#ifndef HOST__FAKE_HC_H
#define HOST__FAKE_HC_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <tendril/tendril.h>

struct model_device;

#define FAKE_HC_PORTS 8

// Adds the fake controller, of `num_ports` root ports; one at a time.
struct tendril_hc *fake_hc_add(size_t num_ports);
void fake_hc_remove(struct tendril_hc *hc);

// Plugs `model` into root port `port`, from 1, or unplugs it with NULL.
void fake_hc_plug(struct tendril_hc *hc, uint8_t port, struct model_device *model);

// Makes the controller fail, as on a host system error.
void fake_hc_fail(struct tendril_hc *hc);

// The device on root port `port` signals a remote wakeup; false where it is
// not suspended or was not allowed to.
bool fake_hc_wake(struct tendril_hc *hc, uint8_t port);

// Transfers to a device no longer there go unanswered until cancelled, rather
// than failing with TENDRIL_ERR_IO at once; until the controller is removed.
void fake_hc_absent_silent(bool silent);

// The controller fails once a root port is suspended; until it is removed.
void fake_hc_fail_on_suspend(bool fail);

// Runs the controller for `ms` of fake time.
void fake_hc_run(struct tendril_hc *hc, uint64_t ms);
// Runs it until `done(ctx)` holds, for at most `ms`; whether it held.
bool fake_hc_run_until(
    struct tendril_hc *hc,
    bool (*done)(void *ctx),
    void *ctx,
    uint64_t ms
);
// Runs it until tendril_hc_ready(), for at most `ms`.
bool fake_hc_settle(struct tendril_hc *hc, uint64_t ms);

// Transfers the controller holds, waiting on their models.
size_t fake_hc_pending(void);

#endif
