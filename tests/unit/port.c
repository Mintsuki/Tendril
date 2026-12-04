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

// Root ports: connections that bounce, resets that fail, over-currents and the
// power given back after them, port errors, enumeration failing as the port
// changes, and suspends and resumes that go wrong.

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <tendril/spec.h>
#include <tendril/tendril.h>
#include <host/check.h>
#include <host/fake_hc.h>
#include <host/glue.h>
#include <host/model.h>
#include <host/model_loop.h>

#include "../../src/core.h"

#define NEVER (-1)

struct op {
    bool done;
    int status;
};

static struct model_loop loop;
static struct model_loop other;

static void op_done(void *ctx, int status) {
    struct op *op = ctx;
    op->done = true;
    op->status = status;
}

static bool op_finished(void *ctx) {
    const struct op *op = ctx;
    return op->done;
}

static int finish(struct tendril_hc *hc, struct op *op, int st) {
    if (st != TENDRIL_OK) {
        return st;
    }
    if (!fake_hc_run_until(hc, op_finished, op, 10000)) {
        return NEVER;
    }
    return op->status;
}

static struct tendril_hc *add(size_t ports) {
    model_loop_init(&loop, TENDRIL_SPEED_HIGH);
    struct tendril_hc *hc = fake_hc_add(ports);
    CHECK(hc != NULL);
    return hc;
}

// Plugged into port 1 and enumerated.
static struct tendril_hc *start(void) {
    struct tendril_hc *hc = add(1);
    if (hc != NULL) {
        fake_hc_plug(hc, 1, &loop.device);
        CHECK(fake_hc_settle(hc, 5000));
        CHECK(tendril_hc_port_device(hc, 1) != NULL);
    }
    return hc;
}

static bool attached(struct tendril_hc *hc) {
    return fake_hc_settle(hc, 10000) && tendril_hc_port_device(hc, 1) != NULL;
}

static bool resetting(void *ctx) {
    (void)ctx;
    return fake_hc_port(1)->resetting;
}

static void replug(struct tendril_hc *hc) {
    fake_hc_plug(hc, 1, NULL);
    fake_hc_run(hc, 100);
    fake_hc_plug(hc, 1, &loop.device);
}

// A connection that keeps bouncing is given up on, and one that goes during
// its debounce is forgotten.
static void bouncing(void) {
    struct tendril_hc *hc = add(1);
    if (hc == NULL) {
        return;
    }
    fake_hc_plug(hc, 1, &loop.device);
    for (size_t i = 0; i < 40; i++) {
        fake_hc_run(hc, 50);
        fake_hc_port(1)->change |= TENDRIL_PORT_STAT_C_CONNECTION;
        fake_hc_changed(hc, 1);
    }
    CHECK(glue_logged("connection never settled") && tendril_hc_port_device(hc, 1) == NULL);
    replug(hc);
    fake_hc_run(hc, 100);
    fake_hc_plug(hc, 1, NULL);
    fake_hc_run(hc, 1000);
    CHECK(tendril_hc_port_device(hc, 1) == NULL && tendril_hc_ready(hc));
    fake_hc_plug(hc, 1, &loop.device);
    CHECK(attached(hc));
    fake_hc_remove(hc);
}

// Resets that never end, that leave the port disabled, that end without saying
// so, that the port refuses, and that the device leaves.
static void reset_failures(void) {
    struct tendril_hc *hc = add(1);
    if (hc == NULL) {
        return;
    }
    struct fake_hc_port *p = fake_hc_port(1);
    p->reset_hangs = true;
    fake_hc_plug(hc, 1, &loop.device);
    fake_hc_run(hc, 6000);
    CHECK(glue_logged("reset failed: timed out") && tendril_hc_port_device(hc, 1) == NULL);
    CHECK(glue_logged("giving up on the device"));
    p->reset_hangs = false;
    p->reset_disables = true;
    replug(hc);
    fake_hc_run(hc, 3000);
    CHECK(glue_logged("port not enabled") && tendril_hc_port_device(hc, 1) == NULL);
    p->reset_disables = false;
    p->reset_quiet = true;
    replug(hc);
    CHECK(attached(hc));
    p->reset_quiet = false;
    fake_hc_fail_op(FAKE_HC_OP_PORT_SET, 1, 1, TENDRIL_ERR_IO, false);
    replug(hc);
    CHECK(attached(hc) && glue_logged("reset failed: transaction error"));
    fake_hc_plug(hc, 1, NULL);
    fake_hc_run(hc, 100);
    fake_hc_plug(hc, 1, &loop.device);
    CHECK(fake_hc_run_until(hc, resetting, NULL, 2000));
    fake_hc_plug(hc, 1, NULL);
    fake_hc_run(hc, 500);
    CHECK(tendril_hc_port_device(hc, 1) == NULL && tendril_hc_ready(hc));
    fake_hc_remove(hc);
}

// Setting the device up fails: where the device was taken away, the port looks
// again at once; where the port was busy with a change, once that is over.
static bool init_called(void *ctx) {
    return fake_hc_op_calls(FAKE_HC_OP_DEVICE_INIT) >= *(const size_t *)ctx;
}

static void enumeration_failures(void) {
    struct tendril_hc *hc = add(1);
    if (hc == NULL) {
        return;
    }
    fake_hc_fail_op(FAKE_HC_OP_DEVICE_INIT, 1, 1, TENDRIL_ERR_NO_DEVICE, false);
    fake_hc_plug(hc, 1, &loop.device);
    CHECK(attached(hc));
    fake_hc_plug(hc, 1, NULL);
    fake_hc_run(hc, 100);
    size_t calls = fake_hc_op_calls(FAKE_HC_OP_DEVICE_INIT) + 1;
    fake_hc_fail_op(FAKE_HC_OP_DEVICE_INIT, 1, 1, TENDRIL_ERR_IO, true);
    fake_hc_plug(hc, 1, &loop.device);
    CHECK(fake_hc_run_until(hc, init_called, &calls, 2000));
    fake_hc_changed(hc, 1);
    CHECK(attached(hc) && glue_logged("device setup failed"));
    fake_hc_remove(hc);
}

// Over-currents: the device goes, the port is looked at while it lasts, and
// gets its power back once it is over, at once the first few times, then after
// a wait, the count starting again once the port kept its power long enough.
static void over_current_once(struct tendril_hc *hc) {
    struct fake_hc_port *p = fake_hc_port(1);
    p->over_current = true;
    p->off = true;
    p->enabled = false;
    p->change |= TENDRIL_PORT_STAT_C_OVER_CURRENT;
    fake_hc_changed(hc, 1);
    fake_hc_run(hc, 200);
    CHECK(tendril_hc_port_device(hc, 1) == NULL && tendril_hc_ready(hc));
    p->over_current = false;
    p->change |= TENDRIL_PORT_STAT_C_OVER_CURRENT;
    fake_hc_changed(hc, 1);
    // A port is looked at once a second while it has an over-current.
    fake_hc_run(hc, 1500);
}

static void over_current(void) {
    struct tendril_hc *hc = start();
    if (hc == NULL) {
        return;
    }
    for (size_t i = 0; i < 3; i++) {
        over_current_once(hc);
        CHECK(attached(hc));
    }
    CHECK(glue_logged("over-current") && glue_logged("powering the port again"));
    over_current_once(hc);
    fake_hc_run(hc, 30000);
    CHECK(tendril_hc_port_device(hc, 1) == NULL);
    fake_hc_run(hc, 40000);
    CHECK(attached(hc));
    fake_hc_run(hc, 11 * 60000);
    over_current_once(hc);
    fake_hc_run(hc, 1000);
    CHECK(attached(hc));
    // Power lost without an over-current is given back too.
    fake_hc_port(1)->off = true;
    fake_hc_port(1)->enabled = false;
    fake_hc_changed(hc, 1);
    fake_hc_run(hc, 100);
    CHECK(attached(hc));
    fake_hc_remove(hc);
}

// The port disables itself, as after a babble: the device is attached again a
// few times, then given up on.
static void port_errors(void) {
    struct tendril_hc *hc = start();
    if (hc == NULL) {
        return;
    }
    for (size_t i = 0; i < 6; i++) {
        struct fake_hc_port *p = fake_hc_port(1);
        p->enabled = false;
        p->change |= TENDRIL_PORT_STAT_C_ENABLE;
        fake_hc_changed(hc, 1);
        fake_hc_run(hc, 10);
        CHECK(fake_hc_settle(hc, 5000));
    }
    CHECK(glue_logged("port error, giving up") && tendril_hc_port_device(hc, 1) == NULL);
    replug(hc);
    CHECK(attached(hc));
    fake_hc_remove(hc);
}

// Status checks that pile up while the port is busy, and one that finds the
// port of a suspended device disabled, the device lost.
static void kicks(void) {
    struct tendril_hc *hc = start();
    struct tendril_device *dev = tendril_hc_port_device(hc, 1);
    if (dev == NULL) {
        return;
    }
    fake_hc_changed(hc, 1);
    fake_hc_changed(hc, 1);
    fake_hc_run(hc, 10);
    struct op op = { false, 0 };
    CHECK(finish(hc, &op, tendril_device_suspend(dev, false, op_done, &op)) == TENDRIL_OK);
    struct fake_hc_port *p = fake_hc_port(1);
    p->enabled = false;
    p->suspended = false;
    tendril_device_ref(dev);
    fake_hc_changed(hc, 1);
    fake_hc_run(hc, 10);
    CHECK(glue_logged("suspended device lost") && attached(hc));
    CHECK(tendril_device_gone(dev));
    tendril_device_unref(dev);
    fake_hc_remove(hc);
}

// A resume asked for as the device signals a wakeup: the wakeup gets there
// first, and both end well.
static void wake_and_resume(void) {
    struct tendril_hc *hc = start();
    struct tendril_device *dev = tendril_hc_port_device(hc, 1);
    if (dev == NULL) {
        return;
    }
    struct op op = { false, 0 };
    CHECK(finish(hc, &op, tendril_device_suspend(dev, true, op_done, &op)) == TENDRIL_OK);
    CHECK(fake_hc_wake(hc, 1));
    op.done = false;
    CHECK(finish(hc, &op, tendril_device_resume(dev, op_done, &op)) == TENDRIL_OK);
    CHECK(!tendril_device_suspended(dev));
    fake_hc_remove(hc);
}

// The status of a port the test changes as it reads.
static uint16_t set_bits;
static uint16_t clear_bits;

static void status_hook(uint8_t port, struct tendril_port_status *st, void *ctx) {
    (void)port;
    (void)ctx;
    st->status = (uint16_t)((st->status | set_bits) & ~clear_bits);
}

static void suspend_failures(void) {
    struct tendril_hc *hc = start();
    struct tendril_device *dev = tendril_hc_port_device(hc, 1);
    if (dev == NULL) {
        return;
    }
    fake_hc_status_hook(status_hook, NULL);
    // The port refuses.
    struct op op = { false, 0 };
    fake_hc_fail_op(FAKE_HC_OP_PORT_SET, 1, 1, TENDRIL_ERR_IO, false);
    CHECK(finish(hc, &op, tendril_device_suspend(dev, false, op_done, &op)) == TENDRIL_ERR_IO);
    CHECK(!tendril_device_suspended(dev));
    // The port never shows suspended.
    clear_bits = TENDRIL_PORT_STAT_SUSPEND;
    op.done = false;
    int st = finish(hc, &op, tendril_device_suspend(dev, false, op_done, &op));
    CHECK(st == TENDRIL_ERR_TIMEOUT && glue_logged("did not suspend"));
    clear_bits = 0;
    // The device leaves as it suspends.
    size_t calls = fake_hc_op_calls(FAKE_HC_OP_PORT_SET);
    op.done = false;
    CHECK(tendril_device_suspend(dev, false, op_done, &op) == TENDRIL_OK);
    while (fake_hc_op_calls(FAKE_HC_OP_PORT_SET) == calls && !op.done) {
        (void)tendril_hc_poll(hc);
    }
    tendril_device_ref(dev);
    fake_hc_plug(hc, 1, NULL);
    CHECK(finish(hc, &op, TENDRIL_OK) == TENDRIL_ERR_NO_DEVICE);
    tendril_device_unref(dev);
    fake_hc_status_hook(NULL, NULL);
    fake_hc_remove(hc);
}

static void resume_failures(void) {
    struct tendril_hc *hc = start();
    fake_hc_status_hook(status_hook, NULL);
    struct op op = { false, 0 };
    // The port refuses.
    struct tendril_device *dev = tendril_hc_port_device(hc, 1);
    if (dev != NULL) {
        CHECK(finish(hc, &op, tendril_device_suspend(dev, false, op_done, &op)) == TENDRIL_OK);
        fake_hc_fail_op(FAKE_HC_OP_PORT_CLEAR, 1, 1, TENDRIL_ERR_IO, false);
        op.done = false;
        CHECK(finish(hc, &op, tendril_device_resume(dev, op_done, &op)) == TENDRIL_ERR_IO);
        CHECK(tendril_device_suspended(dev));
        // The port stays suspended: the device is taken away, and enumerated
        // again.
        set_bits = TENDRIL_PORT_STAT_SUSPEND;
        op.done = false;
        CHECK(finish(hc, &op, tendril_device_resume(dev, op_done, &op)) == TENDRIL_ERR_NO_DEVICE);
        set_bits = 0;
        CHECK(glue_logged("resume failed") && attached(hc));
    }
    // The port shows the device lost.
    dev = tendril_hc_port_device(hc, 1);
    if (dev != NULL) {
        op.done = false;
        CHECK(finish(hc, &op, tendril_device_suspend(dev, false, op_done, &op)) == TENDRIL_OK);
        clear_bits = TENDRIL_PORT_STAT_ENABLE | TENDRIL_PORT_STAT_SUSPEND;
        op.done = false;
        CHECK(finish(hc, &op, tendril_device_resume(dev, op_done, &op)) == TENDRIL_ERR_NO_DEVICE);
        clear_bits = 0;
        CHECK(attached(hc));
    }
    // The device leaves as it resumes.
    dev = tendril_hc_port_device(hc, 1);
    if (dev != NULL) {
        op.done = false;
        CHECK(finish(hc, &op, tendril_device_suspend(dev, false, op_done, &op)) == TENDRIL_OK);
        size_t calls = fake_hc_op_calls(FAKE_HC_OP_PORT_CLEAR);
        op.done = false;
        CHECK(tendril_device_resume(dev, op_done, &op) == TENDRIL_OK);
        while (fake_hc_op_calls(FAKE_HC_OP_PORT_CLEAR) == calls && !op.done) {
            (void)tendril_hc_poll(hc);
        }
        tendril_device_ref(dev);
        fake_hc_plug(hc, 1, NULL);
        CHECK(finish(hc, &op, TENDRIL_OK) == TENDRIL_ERR_NO_DEVICE);
        tendril_device_unref(dev);
    }
    fake_hc_status_hook(NULL, NULL);
    fake_hc_remove(hc);
}

// A device reset that finds the device back at another speed, refused by the
// port, or with the device gone.
static void device_resets(void) {
    struct tendril_hc *hc = start();
    struct tendril_device *dev = tendril_hc_port_device(hc, 1);
    struct op op = { false, 0 };
    if (dev != NULL) {
        loop.device.speed = TENDRIL_SPEED_FULL;
        CHECK(finish(hc, &op, tendril_device_reset(dev, op_done, &op)) == TENDRIL_ERR_NO_DEVICE);
        CHECK(glue_logged("back at another speed") && attached(hc));
    }
    dev = tendril_hc_port_device(hc, 1);
    if (dev != NULL) {
        fake_hc_fail_op(FAKE_HC_OP_PORT_SET, 1, 1, TENDRIL_ERR_IO, false);
        op.done = false;
        CHECK(finish(hc, &op, tendril_device_reset(dev, op_done, &op)) == TENDRIL_ERR_NO_DEVICE);
        CHECK(attached(hc));
    }
    dev = tendril_hc_port_device(hc, 1);
    if (dev != NULL) {
        op.done = false;
        CHECK(tendril_device_reset(dev, op_done, &op) == TENDRIL_OK);
        CHECK(fake_hc_run_until(hc, resetting, NULL, 2000));
        fake_hc_plug(hc, 1, NULL);
        CHECK(finish(hc, &op, TENDRIL_OK) == TENDRIL_ERR_NO_DEVICE);
    }
    fake_hc_remove(hc);
}

// Two devices plugged in at once take turns at the default address, and the
// controller goes while one waits for its turn and the other resets.
static void enumeration_turns(void) {
    struct tendril_hc *hc = add(2);
    if (hc == NULL) {
        return;
    }
    model_loop_init(&other, TENDRIL_SPEED_FULL);
    fake_hc_plug(hc, 1, &loop.device);
    fake_hc_plug(hc, 2, &other.device);
    CHECK(fake_hc_run_until(hc, resetting, NULL, 2000));
    fake_hc_remove(hc);
}

static const struct check_case cases[] = {
    { "bouncing", bouncing },
    { "reset_failures", reset_failures },
    { "enumeration_failures", enumeration_failures },
    { "over_current", over_current },
    { "port_errors", port_errors },
    { "kicks", kicks },
    { "wake_and_resume", wake_and_resume },
    { "suspend_failures", suspend_failures },
    { "resume_failures", resume_failures },
    { "device_resets", device_resets },
    { "enumeration_turns", enumeration_turns }
};

int main(int argc, char **argv) {
    return check_main(argc, argv, cases, sizeof(cases) / sizeof(struct check_case));
}
