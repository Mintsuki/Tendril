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
    // Ended without saying so, and the port left disabled: it never ends.
    p->reset_quiet = true;
    replug(hc);
    fake_hc_run(hc, 3000);
    CHECK(tendril_hc_port_device(hc, 1) == NULL);
    p->reset_disables = false;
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

// Powered again after an over-current ten times in a row, the port waits up to
// an hour before each time past the third.
static bool repowered(void *ctx) {
    (void)ctx;
    return !fake_hc_port(1)->off;
}

static void over_current_backoff(void) {
    struct tendril_hc *hc = start();
    if (hc == NULL) {
        return;
    }
    struct fake_hc_port *p = fake_hc_port(1);
    for (size_t i = 0; i < 10; i++) {
        p->over_current = true;
        p->off = true;
        p->enabled = false;
        p->change |= TENDRIL_PORT_STAT_C_OVER_CURRENT;
        fake_hc_changed(hc, 1);
        fake_hc_run(hc, 200);
        p->over_current = false;
        p->change |= TENDRIL_PORT_STAT_C_OVER_CURRENT;
        fake_hc_changed(hc, 1);
        CHECK(fake_hc_run_until(hc, repowered, NULL, 2 * 3600000));
        fake_hc_run(hc, 100);
    }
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

// Changes that come where they are not looked for, the status seen through a
// hook: a link configuration error on a USB 2.0 port, a port disabled as its
// connection settles, a suspended port that reads disabled, an over-current
// that leaves the power on, and the power lost again as it comes back.
static struct tendril_hc *edge_hc;
static uint16_t edge_change;
static uint16_t edge_drop;
static uint16_t edge_set;
static uint16_t edge_clear;
static size_t edge_reads;
static bool edge_powering_cut;

// Adds `edge_change` to the next read's changes and drops `edge_drop`, and for
// `edge_reads` reads sets `edge_set` and clears `edge_clear` in the status;
// with `edge_powering_cut`, the next read while the port is powered again
// shows no power.
static void edge_hook(uint8_t port, struct tendril_port_status *st, void *ctx) {
    (void)port;
    (void)ctx;
    st->change = (uint16_t)((st->change | edge_change) & ~edge_drop);
    edge_change = 0;
    edge_drop = 0;
    if (edge_reads != 0) {
        edge_reads--;
        st->status = (uint16_t)((st->status | edge_set) & ~edge_clear);
    }
    if (edge_powering_cut && edge_hc->root.ports[0].state == PORT_POWERING) {
        edge_powering_cut = false;
        st->status &= (uint16_t)~TENDRIL_PORT_STAT_POWER;
    }
}

static void edge_reset(void) {
    edge_change = 0;
    edge_drop = 0;
    edge_set = 0;
    edge_clear = 0;
    edge_reads = 0;
    edge_powering_cut = false;
}

static bool debouncing(void *ctx) {
    (void)ctx;
    return edge_hc->root.ports[0].state == PORT_DEBOUNCE;
}

static void status_edges(void) {
    edge_reset();
    struct tendril_hc *hc = start();
    struct tendril_device *dev = tendril_hc_port_device(hc, 1);
    if (dev == NULL) {
        return;
    }
    edge_hc = hc;
    fake_hc_status_hook(edge_hook, NULL);
    edge_change = TENDRIL_PORT_STAT_C_CONFIG_ERROR;
    fake_hc_changed(hc, 1);
    fake_hc_run(hc, 10);
    CHECK(tendril_hc_port_device(hc, 1) == dev && !glue_logged("link configuration error"));
    // Disabled while the connection settles.
    fake_hc_plug(hc, 1, NULL);
    fake_hc_run(hc, 100);
    fake_hc_plug(hc, 1, &loop.device);
    CHECK(fake_hc_run_until(hc, debouncing, NULL, 1000));
    edge_change = TENDRIL_PORT_STAT_C_ENABLE;
    fake_hc_changed(hc, 1);
    CHECK(attached(hc));
    // Suspended, the port reads disabled but still suspended: kept.
    dev = tendril_hc_port_device(hc, 1);
    if (dev != NULL) {
        struct op op = { false, 0 };
        CHECK(finish(hc, &op, tendril_device_suspend(dev, false, op_done, &op)) == TENDRIL_OK);
        edge_clear = TENDRIL_PORT_STAT_ENABLE;
        edge_reads = 1;
        fake_hc_changed(hc, 1);
        fake_hc_run(hc, 10);
        CHECK(!tendril_device_gone(dev) && tendril_device_suspended(dev));
        op.done = false;
        CHECK(finish(hc, &op, tendril_device_resume(dev, op_done, &op)) == TENDRIL_OK);
    }
    // An over-current that leaves the power on, then ends.
    struct fake_hc_port *p = fake_hc_port(1);
    p->over_current = true;
    p->change |= TENDRIL_PORT_STAT_C_OVER_CURRENT;
    fake_hc_changed(hc, 1);
    fake_hc_run(hc, 200);
    CHECK(tendril_hc_port_device(hc, 1) == NULL);
    p->over_current = false;
    p->change |= TENDRIL_PORT_STAT_C_OVER_CURRENT;
    fake_hc_changed(hc, 1);
    fake_hc_run(hc, 1500);
    CHECK(attached(hc));
    // The power lost, and lost again just as it comes back.
    edge_powering_cut = true;
    p->off = true;
    p->enabled = false;
    fake_hc_changed(hc, 1);
    fake_hc_run(hc, 500);
    CHECK(!edge_powering_cut && attached(hc));
    fake_hc_status_hook(NULL, NULL);
    fake_hc_remove(hc);
}

// Suspends and resumes whose port shows a new connection, a resume that shows
// no change, or two, and one that reads the port disabled but still suspended
// before it comes back.
static void pm_edges(void) {
    edge_reset();
    struct tendril_hc *hc = start();
    if (hc == NULL) {
        return;
    }
    edge_hc = hc;
    fake_hc_status_hook(edge_hook, NULL);
    struct op op = { false, 0 };
    struct tendril_device *dev = tendril_hc_port_device(hc, 1);
    if (dev != NULL) {
        edge_change = TENDRIL_PORT_STAT_C_CONNECTION;
        int st = finish(hc, &op, tendril_device_suspend(dev, false, op_done, &op));
        CHECK(st == TENDRIL_ERR_NO_DEVICE && attached(hc));
    }
    dev = tendril_hc_port_device(hc, 1);
    if (dev != NULL) {
        op.done = false;
        CHECK(finish(hc, &op, tendril_device_suspend(dev, false, op_done, &op)) == TENDRIL_OK);
        edge_change = TENDRIL_PORT_STAT_C_CONNECTION;
        op.done = false;
        CHECK(finish(hc, &op, tendril_device_resume(dev, op_done, &op)) == TENDRIL_ERR_NO_DEVICE);
        CHECK(attached(hc));
    }
    dev = tendril_hc_port_device(hc, 1);
    for (size_t i = 0; dev != NULL && i < 3; i++) {
        op.done = false;
        CHECK(finish(hc, &op, tendril_device_suspend(dev, false, op_done, &op)) == TENDRIL_OK);
        switch (i) {
            case 0: {
                edge_drop = TENDRIL_PORT_STAT_C_SUSPEND;
                break;
            }
            case 1: {
                edge_change = TENDRIL_PORT_STAT_C_ENABLE;
                break;
            }
            default: {
                edge_set = TENDRIL_PORT_STAT_SUSPEND;
                edge_clear = TENDRIL_PORT_STAT_ENABLE;
                edge_reads = 1;
                break;
            }
        }
        op.done = false;
        CHECK(finish(hc, &op, tendril_device_resume(dev, op_done, &op)) == TENDRIL_OK);
        CHECK(!tendril_device_suspended(dev) && edge_reads == 0);
    }
    fake_hc_status_hook(NULL, NULL);
    fake_hc_remove(hc);
}

// A suspend and a reset that reach the port as it finds its device gone.
static bool configure_called(void *ctx) {
    return fake_hc_op_calls(FAKE_HC_OP_CONFIGURE) >= *(const size_t *)ctx;
}

static void pm_as_unplugged(void) {
    struct tendril_hc *hc = start();
    struct tendril_device *dev = tendril_hc_port_device(hc, 1);
    struct op op = { false, 0 };
    if (dev != NULL) {
        fake_hc_plug(hc, 1, NULL);
        tendril_device_ref(dev);
        int st = finish(hc, &op, tendril_device_suspend(dev, false, op_done, &op));
        CHECK(st == TENDRIL_ERR_NO_DEVICE);
        tendril_device_unref(dev);
        fake_hc_plug(hc, 1, &loop.device);
        CHECK(attached(hc));
    }
    // The reset's endpoints dropped, the port reset asked for as the port
    // looks at the device's departure.
    dev = tendril_hc_port_device(hc, 1);
    if (dev != NULL) {
        size_t calls = fake_hc_op_calls(FAKE_HC_OP_CONFIGURE) + 1;
        op.done = false;
        CHECK(tendril_device_reset(dev, op_done, &op) == TENDRIL_OK);
        CHECK(fake_hc_run_until(hc, configure_called, &calls, 1000));
        tendril_device_ref(dev);
        fake_hc_plug(hc, 1, NULL);
        CHECK(finish(hc, &op, TENDRIL_OK) == TENDRIL_ERR_NO_DEVICE);
        tendril_device_unref(dev);
    }
    fake_hc_remove(hc);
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
// controller goes while one waits for its turn and the other resets; then the
// same with three.
static struct model_loop third;

static bool middle_queued(void *ctx) {
    (void)ctx;
    struct tendril_port *middle = &edge_hc->root.ports[1];
    struct tendril_port *last = &edge_hc->root.ports[2];
    return edge_hc->enum_port == &edge_hc->root.ports[0] && list_linked(&middle->enum_node)
        && last->enum_node.next == &middle->enum_node;
}

static bool second_queued(void *ctx) {
    (void)ctx;
    struct tendril_port *port = &edge_hc->root.ports[1];
    return port->state == PORT_WAIT_ENUM && list_linked(&port->enum_node)
        && edge_hc->enum_port == &edge_hc->root.ports[0];
}

static void enumeration_turns(void) {
    struct tendril_hc *hc = add(2);
    if (hc == NULL) {
        return;
    }
    model_loop_init(&other, TENDRIL_SPEED_FULL);
    fake_hc_plug(hc, 1, &loop.device);
    fake_hc_plug(hc, 2, &other.device);
    CHECK(fake_hc_run_until(hc, resetting, NULL, 2000));
    edge_hc = hc;
    CHECK(fake_hc_run_until(hc, second_queued, NULL, 2000));
    fake_hc_remove(hc);
    // Three, the middle one plugged in last: as the controller goes, the slot
    // passes to the third, the middle one still waiting behind it.
    hc = add(3);
    if (hc == NULL) {
        return;
    }
    model_loop_init(&other, TENDRIL_SPEED_FULL);
    model_loop_init(&third, TENDRIL_SPEED_FULL);
    fake_hc_plug(hc, 1, &loop.device);
    fake_hc_plug(hc, 3, &other.device);
    fake_hc_run(hc, 50);
    fake_hc_plug(hc, 2, &third.device);
    edge_hc = hc;
    CHECK(fake_hc_run_until(hc, middle_queued, NULL, 2000));
    fake_hc_remove(hc);
}

// A device that stalls its first request, before it has its address, as the
// device on the other root port waits its turn: no port is reset while the
// other's device is enabled at the default address: no two devices at once
// answer there.
static size_t collisions;

static void default_address_hook(uint8_t port, struct tendril_port_status *st, void *ctx) {
    (void)port;
    (void)st;
    (void)ctx;
    if (fake_hc_port(1)->enabled && loop.device.address == 0 && fake_hc_port(2)->enabled
     && other.device.address == 0) {
        collisions++;
    }
}

static void default_address(void) {
    model_loop_init(&loop, TENDRIL_SPEED_FULL);
    model_loop_init(&other, TENDRIL_SPEED_FULL);
    // Held until the other has connected, then stalled.
    for (size_t i = 0; i < 2; i++) {
        struct model_rule *r = &model_rules[i];
        r->model = &loop.device;
        r->type = TENDRIL_DIR_IN;
        r->request = TENDRIL_REQ_GET_DESCRIPTOR;
        r->value = TENDRIL_DT_DEVICE << 8;
        r->index = -1;
        r->count = i == 0 ? 500 : 1;
        r->status = i == 0 ? MODEL_PENDING : TENDRIL_ERR_STALL;
    }
    loop.device.intercept = model_rules_intercept;
    struct tendril_hc *hc = fake_hc_add(2);
    if (hc == NULL) {
        return;
    }
    collisions = 0;
    fake_hc_status_hook(default_address_hook, NULL);
    fake_hc_plug(hc, 1, &loop.device);
    fake_hc_run(hc, 50);
    fake_hc_plug(hc, 2, &other.device);
    CHECK(fake_hc_settle(hc, 10000));
    fake_hc_status_hook(NULL, NULL);
    CHECK(collisions == 0 && model_rules[1].seen == 1);
    CHECK(tendril_hc_port_device(hc, 1) != NULL && tendril_hc_port_device(hc, 2) != NULL);
    loop.device.intercept = NULL;
    fake_hc_remove(hc);
}

// A reset whose device the controller cannot address again: the device, taken
// away, answers at the default address, so its port is disabled before the
// reset reports, and the device is then enumerated anew.
static bool disabled_as_reported;

static void reset_reported(void *ctx, int status) {
    struct op *op = ctx;
    op->done = true;
    op->status = status;
    disabled_as_reported = !fake_hc_port(1)->enabled;
}

static void reset_unaddressed(void) {
    model_loop_init(&loop, TENDRIL_SPEED_HIGH);
    struct tendril_hc *hc = fake_hc_add(1);
    if (hc == NULL) {
        return;
    }
    fake_hc_plug(hc, 1, &loop.device);
    CHECK(fake_hc_settle(hc, 5000));
    struct tendril_device *dev = tendril_hc_port_device(hc, 1);
    if (CHECK(dev != NULL)) {
        struct op op = { false, 0 };
        disabled_as_reported = false;
        fake_hc_fail_op(FAKE_HC_OP_EP0_UPDATE, 1, 1, TENDRIL_ERR_IO, false);
        CHECK(tendril_device_reset(dev, reset_reported, &op) == TENDRIL_OK);
        CHECK(fake_hc_run_until(hc, op_finished, &op, 5000));
        CHECK(op.status == TENDRIL_ERR_NO_DEVICE && disabled_as_reported);
        CHECK(fake_hc_settle(hc, 5000) && tendril_hc_port_device(hc, 1) != NULL);
    }
    fake_hc_remove(hc);
}

// An enumeration that fails as its port loses its power, its failure left
// until the port is idle: by then the port has its power back and enumerates
// the device anew, slowly enough that a retry of the failed enumeration, were
// it still owed, would come in the middle.
static struct tendril_hc *stale_hc;
static size_t stale_failures;
static uint64_t stale_hold;

static int fail_unpowered(
    struct model_device *model,
    const struct model_setup *setup,
    uint8_t *data,
    size_t length,
    size_t *actual
) {
    (void)model;
    (void)data;
    (void)actual;
    if (setup->request != TENDRIL_REQ_GET_DESCRIPTOR || length != 18) {
        return MODEL_PASS;
    }
    if (stale_failures == 0) {
        if (stale_hold == 0) {
            stale_hold = glue_time() + (uint64_t)500 * 1000000;
        }
        return glue_time() < stale_hold ? MODEL_PENDING : MODEL_PASS;
    }
    stale_failures--;
    fake_hc_port(1)->off = true;
    fake_hc_port(1)->enabled = false;
    // From within the controller's poll, which holds the lock.
    tendril_roothub_changed(stale_hc, 1);
    return TENDRIL_ERR_IO;
}

static void stale_failure(void) {
    model_loop_init(&loop, TENDRIL_SPEED_HIGH);
    struct tendril_hc *hc = fake_hc_add(1);
    if (hc == NULL) {
        return;
    }
    stale_hc = hc;
    stale_failures = 1;
    stale_hold = 0;
    loop.device.intercept = fail_unpowered;
    fake_hc_plug(hc, 1, &loop.device);
    CHECK(fake_hc_settle(hc, 10000) && stale_failures == 0);
    fake_hc_run(hc, 1000);
    loop.device.intercept = NULL;
    size_t devices = 0;
    struct tendril_list *it;
    LIST_FOR_EACH(it, &hc->devices) {
        devices++;
    }
    // A device left behind would hold the removal up for ever.
    if (CHECK(devices == 1 && tendril_hc_port_device(hc, 1) != NULL)) {
        fake_hc_remove(hc);
    }
}

static const struct check_case cases[] = {
    { "default_address", default_address },
    { "stale_failure", stale_failure },
    { "reset_unaddressed", reset_unaddressed },
    { "bouncing", bouncing },
    { "reset_failures", reset_failures },
    { "enumeration_failures", enumeration_failures },
    { "over_current", over_current },
    { "over_current_backoff", over_current_backoff },
    { "port_errors", port_errors },
    { "kicks", kicks },
    { "wake_and_resume", wake_and_resume },
    { "status_edges", status_edges },
    { "pm_edges", pm_edges },
    { "pm_as_unplugged", pm_as_unplugged },
    { "suspend_failures", suspend_failures },
    { "resume_failures", resume_failures },
    { "device_resets", device_resets },
    { "enumeration_turns", enumeration_turns }
};

int main(int argc, char **argv) {
    return check_main(argc, argv, cases, sizeof(cases) / sizeof(struct check_case));
}
