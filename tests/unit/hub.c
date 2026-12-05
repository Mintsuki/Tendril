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

// Hubs: remote wakeup through them, suspending them, changes of the hub as a
// whole, translators, indicators, and hubs that go wrong.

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

struct op {
    bool done;
    int status;
};

static struct model_hub hub;
static struct model_loop loop;
static struct model_loop slow;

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
        return -1;
    }
    return op->status;
}

// The hub on root port 1 with the loopback device on its port 2.
static struct tendril_hc *start(void) {
    model_hub_init(&hub, 4, TENDRIL_SPEED_HIGH);
    model_loop_init(&loop, TENDRIL_SPEED_HIGH);
    model_hub_plug(&hub, 2, &loop.device);
    struct tendril_hc *hc = fake_hc_add(1);
    fake_hc_plug(hc, 1, &hub.device);
    CHECK(fake_hc_settle(hc, 10000));
    return hc;
}

static struct tendril_device *child(struct tendril_hc *hc) {
    struct tendril_device *h = tendril_hc_port_device(hc, 1);
    return h != NULL ? tendril_device_child(h, 2) : NULL;
}

static void wake_through_hub(void) {
    struct tendril_hc *hc = start();
    struct tendril_device *dev = child(hc);
    CHECK(dev != NULL);
    if (dev != NULL) {
        struct op op = { false, 0 };
        CHECK(finish(hc, &op, tendril_device_suspend(dev, true, op_done, &op)) == TENDRIL_OK);
        CHECK(tendril_device_suspended(dev) && model_hub_suspended(&hub, 2));
        CHECK(model_hub_wake(&hub, 2));
        fake_hc_run(hc, 1000);
        CHECK(!tendril_device_suspended(dev));
    }
    fake_hc_remove(hc);
}

static void suspend_hub(void) {
    struct tendril_hc *hc = start();
    struct tendril_device *h = tendril_hc_port_device(hc, 1);
    struct tendril_device *dev = child(hc);
    if (h != NULL && dev != NULL) {
        struct op op = { false, 0 };
        // Not before its children are.
        CHECK(finish(hc, &op, tendril_device_suspend(h, false, op_done, &op)) != TENDRIL_OK);
        op.done = false;
        CHECK(finish(hc, &op, tendril_device_suspend(dev, false, op_done, &op)) == TENDRIL_OK);
        op.done = false;
        CHECK(finish(hc, &op, tendril_device_suspend(h, false, op_done, &op)) == TENDRIL_OK);
        CHECK(tendril_device_suspended(h));
        op.done = false;
        CHECK(finish(hc, &op, tendril_device_resume(dev, op_done, &op)) == TENDRIL_OK);
        CHECK(!tendril_device_suspended(h) && !tendril_device_suspended(dev));
        // Nor while a port is busy, its device's connection settling.
        op.done = false;
        CHECK(finish(hc, &op, tendril_device_suspend(dev, false, op_done, &op)) == TENDRIL_OK);
        model_loop_init(&slow, TENDRIL_SPEED_HIGH);
        model_hub_plug(&hub, 3, &slow.device);
        for (size_t i = 0; i < 1000 && h->hub->ports[2].state != PORT_DEBOUNCE; i++) {
            fake_hc_run(hc, 1);
        }
        CHECK(h->hub->ports[2].state == PORT_DEBOUNCE);
        CHECK(tendril_device_suspend(h, false, op_done, &op) == TENDRIL_ERR_BUSY);
    }
    fake_hc_remove(hc);
}

// A hub claiming more ports than a bus has addresses is refused.
static void too_many_ports(void) {
    model_hub_init(&hub, 4, TENDRIL_SPEED_HIGH);
    hub.hub_desc[2] = 200;
    struct tendril_hc *hc = fake_hc_add(1);
    fake_hc_plug(hc, 1, &hub.device);
    fake_hc_run(hc, 5000);
    struct tendril_device *h = tendril_hc_port_device(hc, 1);
    CHECK(h == NULL || tendril_device_num_ports(h) == 0);
    fake_hc_remove(hc);
}

// The hub goes while it waits for the status of its ports.
static void unplug_mid_status(void) {
    model_hub_init(&hub, 4, TENDRIL_SPEED_HIGH);
    model_loop_init(&loop, TENDRIL_SPEED_HIGH);
    model_hub_plug(&hub, 1, &loop.device);
    hub.hold_status = true;
    struct tendril_hc *hc = fake_hc_add(1);
    fake_hc_plug(hc, 1, &hub.device);
    fake_hc_run(hc, 500);
    fake_hc_plug(hc, 1, NULL);
    fake_hc_run(hc, 3000);
    CHECK(tendril_hc_port_device(hc, 1) == NULL);
    fake_hc_remove(hc);
}

// The hub goes while it powers a port again after an over-current, the request
// finishing only once the hub has stopped.
static void unplug_mid_repower(void) {
    struct tendril_hc *hc = start();
    fake_hc_absent_silent(true);
    hub.hold_power = true;
    model_hub_over_current(&hub, 2, true);
    fake_hc_run(hc, 500);
    model_hub_over_current(&hub, 2, false);
    fake_hc_run(hc, 3000);
    fake_hc_plug(hc, 1, NULL);
    fake_hc_run(hc, 3000);
    CHECK(tendril_hc_port_device(hc, 1) == NULL);
    fake_hc_remove(hc);
}

// A hub of fifteen ports, the most a route string numbers, with a device on
// its last.
static void fifteen_ports(void) {
    model_hub_init(&hub, 15, TENDRIL_SPEED_HIGH);
    model_loop_init(&loop, TENDRIL_SPEED_HIGH);
    model_hub_plug(&hub, 15, &loop.device);
    struct tendril_hc *hc = fake_hc_add(1);
    if (hc == NULL) {
        CHECK(false);
        return;
    }
    fake_hc_plug(hc, 1, &hub.device);
    CHECK(fake_hc_settle(hc, 10000));
    struct tendril_device *h = tendril_hc_port_device(hc, 1);
    struct tendril_device *dev = h != NULL ? tendril_device_child(h, 15) : NULL;
    CHECK(dev != NULL && dev->route == 15);
    fake_hc_remove(hc);
}

// Requests answered by rule (see model_rule); the rule for a hub's class
// requests of the hub as a whole, and of a port.
static struct model_rule *rule(
    struct model_device *model,
    uint8_t type,
    uint8_t request,
    int index,
    size_t count,
    int status
) {
    for (size_t i = 0; i < MODEL_RULES; i++) {
        struct model_rule *r = &model_rules[i];
        if (r->count == 0) {
            memset(r, 0, sizeof(struct model_rule));
            r->model = model;
            r->type = type;
            r->request = request;
            r->value = -1;
            r->index = index;
            r->count = count;
            r->status = status;
            model->intercept = model_rules_intercept;
            return r;
        }
    }
    CHECK(false);
    return &model_rules[0];
}

#define HUB_IN (TENDRIL_DIR_IN | TENDRIL_TYPE_CLASS | TENDRIL_RECIP_DEVICE)
#define HUB_OUT (TENDRIL_DIR_OUT | TENDRIL_TYPE_CLASS | TENDRIL_RECIP_DEVICE)
#define PORT_IN (TENDRIL_DIR_IN | TENDRIL_TYPE_CLASS | TENDRIL_RECIP_OTHER)
#define PORT_OUT (TENDRIL_DIR_OUT | TENDRIL_TYPE_CLASS | TENDRIL_RECIP_OTHER)
#define STD_IN (TENDRIL_DIR_IN | TENDRIL_TYPE_STANDARD | TENDRIL_RECIP_DEVICE)
#define STD_OUT (TENDRIL_DIR_OUT | TENDRIL_TYPE_STANDARD | TENDRIL_RECIP_DEVICE)
#define STD_OUT_INTERFACE (TENDRIL_DIR_OUT | TENDRIL_TYPE_STANDARD | TENDRIL_RECIP_INTERFACE)

#define EP_OUT (TENDRIL_DIR_OUT | TENDRIL_TYPE_STANDARD | TENDRIL_RECIP_ENDPOINT)
#define VENDOR_IN (TENDRIL_DIR_IN | TENDRIL_TYPE_VENDOR | TENDRIL_RECIP_DEVICE)

static void unplug(struct tendril_hc *hc) {
    fake_hc_plug(hc, 1, NULL);
    fake_hc_run(hc, 100);
    model_rules_clear();
}

static bool rule_seen(void *ctx) {
    const struct model_rule *r = ctx;
    return r->seen != 0;
}

// Changes of the hub as a whole: its local power, and an over-current that
// takes every port's power until it is over; status reads the hub refuses,
// cuts short, or that show no change, and changes that come while one is read.
static void hub_changes(void) {
    struct tendril_hc *hc = start();
    if (hc == NULL || child(hc) == NULL) {
        CHECK(false);
        return;
    }
    model_hub_status_change(&hub, 0, 1);
    fake_hc_run(hc, 100);
    CHECK(hub.hub_change == 0);
    for (size_t i = 0; i < hub.num_ports; i++) {
        hub.ports[i].powered = false;
        hub.ports[i].enabled = false;
    }
    model_hub_status_change(&hub, 2, 3);
    fake_hc_run(hc, 500);
    CHECK(hub.hub_change == 0 && child(hc) == NULL && glue_logged("over-current"));
    model_hub_status_change(&hub, 0, 2);
    fake_hc_run(hc, 3000);
    CHECK(fake_hc_settle(hc, 10000) && child(hc) != NULL);
    rule(&hub.device, HUB_IN, TENDRIL_HUB_REQ_GET_STATUS, -1, 1, TENDRIL_ERR_STALL);
    static const uint8_t two[] = { 0, 0 };
    struct model_rule *r = rule(&hub.device, HUB_IN, TENDRIL_HUB_REQ_GET_STATUS, -1, 1, 0);
    r->reply = two;
    r->reply_size = sizeof(two);
    static const uint8_t none[] = { 0, 0, 0, 0 };
    r = rule(&hub.device, HUB_IN, TENDRIL_HUB_REQ_GET_STATUS, -1, 1, 0);
    r->reply = none;
    r->reply_size = sizeof(none);
    // The status endpoint is polled every 256 ms.
    model_hub_status_change(&hub, 0, 1);
    fake_hc_run(hc, 2000);
    CHECK(hub.hub_change == 0);
    r = rule(&hub.device, HUB_IN, TENDRIL_HUB_REQ_GET_STATUS, -1, SIZE_MAX, MODEL_PENDING);
    model_hub_status_change(&hub, 0, 1);
    fake_hc_run(hc, 1000);
    r->count = 0;
    fake_hc_run(hc, 1000);
    CHECK(hub.hub_change == 0);
    fake_hc_remove(hc);
}

// Requests of the hub as a whole that the controller refuses: the status read
// that a change asks for, then the clear after it, each tried again at the
// next report; and the hub going while it clears one change of two.
static void hub_requests_refused(void) {
    struct tendril_hc *hc = start();
    if (hc == NULL || child(hc) == NULL) {
        CHECK(false);
        return;
    }
    fake_hc_fail_op(FAKE_HC_OP_SUBMIT, 1, 1, TENDRIL_ERR_IO, false);
    model_hub_status_change(&hub, 0, 1);
    fake_hc_run(hc, 1000);
    CHECK(hub.hub_change == 0);
    struct model_rule *r = rule(
        &hub.device, HUB_IN, TENDRIL_HUB_REQ_GET_STATUS, -1, SIZE_MAX, MODEL_PENDING
    );
    model_hub_status_change(&hub, 0, 1);
    CHECK(fake_hc_run_until(hc, rule_seen, r, 1000));
    fake_hc_fail_op(FAKE_HC_OP_SUBMIT, 1, 1, TENDRIL_ERR_IO, false);
    r->count = 0;
    fake_hc_run(hc, 1000);
    CHECK(hub.hub_change == 0);
    // A port's status read refused by the controller, the submission after the
    // status endpoint's own: read again at the next report.
    fake_hc_fail_op(FAKE_HC_OP_SUBMIT, 2, 1, TENDRIL_ERR_IO, false);
    model_loop_init(&slow, TENDRIL_SPEED_HIGH);
    model_hub_plug(&hub, 3, &slow.device);
    fake_hc_run(hc, 1000);
    CHECK(glue_logged("status read failed"));
    CHECK(fake_hc_settle(hc, 10000));
    struct tendril_device *h = tendril_hc_port_device(hc, 1);
    CHECK(h != NULL && tendril_device_child(h, 3) != NULL);
    // The hub goes while it clears the first of two changes of a port, and of
    // two of its own.
    fake_hc_absent_silent(true);
    struct model_rule *port_clear = rule(
        &hub.device, PORT_OUT, TENDRIL_HUB_REQ_CLEAR_FEATURE, 3, SIZE_MAX, MODEL_PENDING
    );
    hub.ports[2].change |= TENDRIL_PORT_STAT_C_ENABLE | TENDRIL_PORT_STAT_C_SUSPEND;
    CHECK(fake_hc_run_until(hc, rule_seen, port_clear, 1000));
    r = rule(&hub.device, HUB_OUT, TENDRIL_HUB_REQ_CLEAR_FEATURE, -1, SIZE_MAX, MODEL_PENDING);
    model_hub_status_change(&hub, 0, 3);
    CHECK(fake_hc_run_until(hc, rule_seen, r, 1000));
    fake_hc_plug(hc, 1, NULL);
    fake_hc_run(hc, 100);
    CHECK(tendril_hc_port_device(hc, 1) == NULL);
    fake_hc_remove(hc);
}

// A hub's status read answered just as the hub above it finds its port empty,
// the answer seen only once the hub has stopped.
static struct model_hub inner;

static void stopped_mid_status(void) {
    model_hub_init(&hub, 4, TENDRIL_SPEED_HIGH);
    model_hub_init(&inner, 4, TENDRIL_SPEED_HIGH);
    model_hub_plug(&hub, 1, &inner.device);
    struct tendril_hc *hc = fake_hc_add(1);
    if (hc == NULL) {
        CHECK(false);
        return;
    }
    fake_hc_plug(hc, 1, &hub.device);
    CHECK(fake_hc_settle(hc, 10000));
    // The upper hub's read of port 1 waits, then the inner hub's of itself,
    // both then answered at once, the first one's first.
    struct model_rule *upper_read = rule(
        &hub.device, PORT_IN, TENDRIL_HUB_REQ_GET_STATUS, 1, SIZE_MAX, MODEL_PENDING
    );
    hub.ports[0].change |= TENDRIL_PORT_STAT_C_ENABLE;
    CHECK(fake_hc_run_until(hc, rule_seen, upper_read, 1000));
    struct model_rule *inner_read = rule(
        &inner.device, HUB_IN, TENDRIL_HUB_REQ_GET_STATUS, -1, SIZE_MAX, MODEL_PENDING
    );
    model_hub_status_change(&inner, 0, 1);
    CHECK(fake_hc_run_until(hc, rule_seen, inner_read, 1000));
    // Powered, with nothing connected.
    static const uint8_t empty[] = { 0x00, 0x01, 0x00, 0x00 };
    struct model_rule *r = rule(
        &hub.device, PORT_IN, TENDRIL_HUB_REQ_GET_STATUS, 1, 1, TENDRIL_OK
    );
    r->reply = empty;
    r->reply_size = sizeof(empty);
    upper_read->count = 0;
    inner_read->count = 0;
    fake_hc_run(hc, 100);
    CHECK(r->seen == 1);
    // The port's change, still to be read, has it looked at again.
    fake_hc_run(hc, 600);
    CHECK(fake_hc_settle(hc, 10000));
    struct tendril_device *h = tendril_hc_port_device(hc, 1);
    CHECK(h != NULL && tendril_device_child(h, 1) != NULL);
    fake_hc_remove(hc);
}

// The hub goes as the reset of a port ends, the clear of its change still
// under way: the port waits out its recovery and the wait's end finds the hub
// stopped, a reference keeping it. Then the hub goes as one of its devices is
// suspended, the request reaching the port once the hub has stopped.
static void stopped_ports(void) {
    model_hub_init(&hub, 4, TENDRIL_SPEED_HIGH);
    model_loop_init(&loop, TENDRIL_SPEED_HIGH);
    struct model_rule *r = rule(
        &hub.device, PORT_OUT, TENDRIL_HUB_REQ_CLEAR_FEATURE, 2, SIZE_MAX, MODEL_PENDING
    );
    r->value = TENDRIL_PORT_FEAT_C_RESET;
    struct tendril_hc *hc = fake_hc_add(1);
    if (hc == NULL) {
        CHECK(false);
        return;
    }
    fake_hc_absent_silent(true);
    fake_hc_plug(hc, 1, &hub.device);
    CHECK(fake_hc_settle(hc, 10000));
    struct tendril_device *h = tendril_hc_port_device(hc, 1);
    if (h == NULL) {
        CHECK(false);
        fake_hc_remove(hc);
        return;
    }
    model_hub_plug(&hub, 2, &loop.device);
    CHECK(fake_hc_run_until(hc, rule_seen, r, 2000));
    tendril_device_ref(h);
    fake_hc_plug(hc, 1, NULL);
    fake_hc_run(hc, 200);
    CHECK(tendril_device_gone(h) && h->hub->ports[1].state == PORT_RECOVERY);
    tendril_device_unref(h);
    model_rules_clear();
    fake_hc_remove(hc);
    struct op op = { false, 0 };
    hc = start();
    struct tendril_device *dev = child(hc);
    if (dev != NULL) {
        // Gone without a change to clear first, so that the port finds it at
        // its next status read.
        struct fake_hc_port *p = fake_hc_port(1);
        p->model = NULL;
        p->enabled = false;
        fake_hc_changed(hc, 1);
        tendril_device_ref(dev);
        int st = finish(hc, &op, tendril_device_suspend(dev, false, op_done, &op));
        CHECK(st == TENDRIL_ERR_NO_DEVICE);
        tendril_device_unref(dev);
    }
    fake_hc_remove(hc);
}

// A status endpoint that keeps failing: its halt cleared each time, which may
// fail too, and a warning after a while; then the controller failing under it.
static size_t status_failures;
static struct model_ops failing_ops;

static int failing_status(
    struct model_device *model,
    uint8_t address,
    uint16_t stream,
    uint8_t *data,
    size_t length,
    size_t *actual
) {
    if (status_failures != 0) {
        status_failures--;
        return TENDRIL_ERR_IO;
    }
    return model_hub_ops.transfer(model, address, stream, data, length, actual);
}

static void status_errors(void) {
    struct tendril_hc *hc = start();
    if (hc == NULL) {
        return;
    }
    failing_ops = model_hub_ops;
    failing_ops.transfer = failing_status;
    hub.device.ops = &failing_ops;
    status_failures = 12;
    model_hub_plug(&hub, 3, &loop.device);
    fake_hc_run(hc, 5000);
    CHECK(glue_logged("status endpoint keeps failing") && status_failures == 0);
    status_failures = 1;
    glue_fail_alloc(1);
    fake_hc_run(hc, 1000);
    CHECK(status_failures == 0);
    fake_hc_fail(hc);
    fake_hc_run(hc, 100);
    CHECK(fake_hc_settle(hc, 10000));
    fake_hc_remove(hc);
}

// Status reports that come empty, the controller failing under a status read
// that waits, a halt cleared as the hub is suspended, and a resubmission for
// which the controller finds no device, which goes unwarned.
static size_t empty_reports;
static struct model_ops emptying_ops;

static int emptying_status(
    struct model_device *model,
    uint8_t address,
    uint16_t stream,
    uint8_t *data,
    size_t length,
    size_t *actual
) {
    int st = model_hub_ops.transfer(model, address, stream, data, length, actual);
    if (st == TENDRIL_OK && empty_reports != 0) {
        empty_reports--;
        *actual = 0;
    }
    return st;
}

static void status_reports(void) {
    struct tendril_hc *hc = start();
    struct tendril_device *dev = child(hc);
    if (hc == NULL || dev == NULL) {
        CHECK(false);
        return;
    }
    // A report of nothing, then the device on port 3 is found at the next.
    emptying_ops = model_hub_ops;
    emptying_ops.transfer = emptying_status;
    hub.device.ops = &emptying_ops;
    empty_reports = 1;
    model_loop_init(&slow, TENDRIL_SPEED_HIGH);
    model_hub_plug(&hub, 3, &slow.device);
    fake_hc_run(hc, 300);
    CHECK(empty_reports == 0);
    CHECK(fake_hc_settle(hc, 10000));
    struct tendril_device *h = tendril_hc_port_device(hc, 1);
    CHECK(h != NULL && tendril_device_child(h, 3) != NULL);
    // The controller fails with the status endpoint's transfer under way.
    fake_hc_fail(hc);
    fake_hc_run(hc, 100);
    CHECK(fake_hc_settle(hc, 10000));
    h = tendril_hc_port_device(hc, 1);
    dev = child(hc);
    if (h == NULL || dev == NULL) {
        CHECK(false);
        fake_hc_remove(hc);
        return;
    }
    // The status endpoint fails, and the clear of its halt waits until the
    // hub, its devices suspended, is being suspended.
    model_hub_plug(&hub, 3, NULL);
    fake_hc_run(hc, 300);
    CHECK(fake_hc_settle(hc, 10000));
    struct op op = { false, 0 };
    CHECK(finish(hc, &op, tendril_device_suspend(dev, false, op_done, &op)) == TENDRIL_OK);
    struct model_rule *r = rule(
        &hub.device, EP_OUT, TENDRIL_REQ_CLEAR_FEATURE, -1, SIZE_MAX, MODEL_PENDING
    );
    failing_ops = model_hub_ops;
    failing_ops.transfer = failing_status;
    hub.device.ops = &failing_ops;
    status_failures = 1;
    CHECK(fake_hc_run_until(hc, rule_seen, r, 1000));
    op.done = false;
    CHECK(tendril_device_suspend(h, false, op_done, &op) == TENDRIL_OK);
    r->count = 0;
    CHECK(finish(hc, &op, TENDRIL_OK) == TENDRIL_OK && tendril_device_suspended(h));
    op.done = false;
    CHECK(finish(hc, &op, tendril_device_resume(dev, op_done, &op)) == TENDRIL_OK);
    // The resubmission after the next report finds no device.
    fake_hc_fail_op(FAKE_HC_OP_SUBMIT, 1, 1, TENDRIL_ERR_NO_DEVICE, false);
    model_hub_plug(&hub, 3, &slow.device);
    fake_hc_run(hc, 1000);
    CHECK(!glue_logged("cannot poll the status endpoint"));
    fake_hc_remove(hc);
}

// A hub whose interface has no status endpoint is used without it, and one
// whose status endpoint the controller refuses is warned of.
static void status_endpoint(void) {
    model_hub_init(&hub, 2, TENDRIL_SPEED_HIGH);
    hub.config[2] = 18;
    hub.config[13] = 0;
    struct tendril_hc *hc = fake_hc_add(1);
    if (hc == NULL) {
        return;
    }
    fake_hc_plug(hc, 1, &hub.device);
    CHECK(fake_hc_settle(hc, 10000) && tendril_hc_port_device(hc, 1) != NULL);
    unplug(hc);
    model_hub_init(&hub, 2, TENDRIL_SPEED_HIGH);
    // The submission after the last port's power is the status endpoint's.
    struct model_rule *r = rule(&hub.device, PORT_OUT, TENDRIL_HUB_REQ_SET_FEATURE, 2, 1, 0);
    fake_hc_plug(hc, 1, &hub.device);
    while (r->seen == 0) {
        (void)tendril_hc_poll(hc);
    }
    fake_hc_fail_op(FAKE_HC_OP_SUBMIT, 1, 1, TENDRIL_ERR_IO, false);
    fake_hc_run(hc, 1000);
    CHECK(glue_logged("cannot poll the status endpoint"));
    // A status endpoint whose packets are larger than any report.
    unplug(hc);
    model_hub_init(&hub, 2, TENDRIL_SPEED_HIGH);
    hub.config[22] = 64;
    fake_hc_plug(hc, 1, &hub.device);
    CHECK(fake_hc_settle(hc, 10000) && tendril_hc_port_device(hc, 1) != NULL);
    fake_hc_remove(hc);
}

// Hub descriptors refused: too short, of the wrong kind, of no ports, or not
// read at all.
static void descriptors(void) {
    struct tendril_hc *hc = fake_hc_add(1);
    if (hc == NULL) {
        return;
    }
    static const uint8_t bad_length[] = { 5, TENDRIL_DT_HUB, 2, 0, 0, 50, 100, 0, 0xff };
    for (size_t i = 0; i < 6; i++) {
        model_hub_init(&hub, 2, TENDRIL_SPEED_HIGH);
        switch (i) {
            case 0: {
                hub.hub_desc[0] = 6;
                break;
            }
            case 1: {
                struct model_rule *r = rule(
                    &hub.device, HUB_IN, TENDRIL_HUB_REQ_GET_DESCRIPTOR, -1, SIZE_MAX, 0
                );
                r->reply = bad_length;
                r->reply_size = sizeof(bad_length);
                break;
            }
            case 2: {
                hub.hub_desc[1] = TENDRIL_DT_SS_HUB;
                break;
            }
            case 3: {
                hub.hub_desc[2] = 0;
                break;
            }
            case 4: {
                rule(
                    &hub.device, HUB_IN, TENDRIL_HUB_REQ_GET_DESCRIPTOR, -1, SIZE_MAX,
                    TENDRIL_ERR_SHORT
                );
                break;
            }
            default: {
                rule(
                    &hub.device, HUB_IN, TENDRIL_HUB_REQ_GET_DESCRIPTOR, -1, SIZE_MAX,
                    TENDRIL_ERR_STALL
                );
                break;
            }
        }
        fake_hc_plug(hc, 1, &hub.device);
        fake_hc_run(hc, 2000);
        CHECK(glue_logged("reading the hub descriptor failed"));
        unplug(hc);
    }
    fake_hc_remove(hc);
}

// A full-speed hub, its children behind no translator, and behind it, under a
// high-speed hub, a full-speed device served by the high-speed hub's.
static struct model_hub upper;

static void full_speed_hub(void) {
    model_hub_init(&upper, 2, TENDRIL_SPEED_HIGH);
    model_hub_init(&hub, 2, TENDRIL_SPEED_FULL);
    model_loop_init(&loop, TENDRIL_SPEED_FULL);
    model_hub_plug(&upper, 1, &hub.device);
    model_hub_plug(&hub, 2, &loop.device);
    // The device's first descriptor read fails, so that the translator above
    // has its buffer cleared before the device is enumerated again.
    rule(&loop.device, STD_IN, TENDRIL_REQ_GET_DESCRIPTOR, -1, 1, TENDRIL_ERR_STALL);
    struct tendril_hc *hc = fake_hc_add(1);
    if (hc == NULL) {
        return;
    }
    fake_hc_plug(hc, 1, &upper.device);
    CHECK(fake_hc_settle(hc, 20000));
    struct tendril_device *u = tendril_hc_port_device(hc, 1);
    struct tendril_device *h = u != NULL ? tendril_device_child(u, 1) : NULL;
    struct tendril_device *dev = h != NULL ? tendril_device_child(h, 2) : NULL;
    CHECK(dev != NULL && dev->tt_hub == u && h->tt_hub == u && h->hub->think_time == 0);
    CHECK(upper.tt_request == TENDRIL_HUB_REQ_CLEAR_TT_BUFFER);
    fake_hc_remove(hc);
}

// A hub with a TT for each port, the alternate setting that enables them
// refused or not there; TT requests then name the port.
static const uint8_t mtt_config[] = {
    9, TENDRIL_DT_CONFIGURATION, 41, 0, 1, 1, 0, 0xe0, 0,
    9, TENDRIL_DT_INTERFACE, 0, 0, 1, TENDRIL_CLASS_HUB, 0, 1, 0,
    7, TENDRIL_DT_ENDPOINT, 0x81, TENDRIL_ENDPOINT_XFER_INT, 2, 0, 12,
    9, TENDRIL_DT_INTERFACE, 0, 1, 1, TENDRIL_CLASS_HUB, 0, 2, 0,
    7, TENDRIL_DT_ENDPOINT, 0x81, TENDRIL_ENDPOINT_XFER_INT, 2, 0, 12
};

static void mtt_hub(int variant) {
    model_hub_init(&hub, 2, TENDRIL_SPEED_HIGH);
    hub.device_desc[6] = 2;
    hub.configs[0] = mtt_config;
    model_loop_init(&loop, TENDRIL_SPEED_FULL);
    model_hub_plug(&hub, 2, &loop.device);
    rule(&loop.device, STD_IN, TENDRIL_REQ_GET_DESCRIPTOR, -1, 1, TENDRIL_ERR_STALL);
    if (variant == 1) {
        rule(
            &hub.device, STD_OUT_INTERFACE, TENDRIL_REQ_SET_INTERFACE, -1, SIZE_MAX,
            TENDRIL_ERR_STALL
        );
    }
    if (variant == 2) {
        hub.configs[0] = hub.config;
    }
    struct tendril_hc *hc = fake_hc_add(1);
    if (hc == NULL) {
        return;
    }
    fake_hc_plug(hc, 1, &hub.device);
    CHECK(fake_hc_settle(hc, 20000));
    struct tendril_device *h = tendril_hc_port_device(hc, 1);
    CHECK(h != NULL && h->hub->multi_tt == (variant == 0));
    CHECK(hub.tt_requests != 0 && hub.tt_index == (variant == 0 ? 2 : 1));
    if (variant == 1) {
        CHECK(glue_logged("cannot enable multiple TTs"));
    }
    fake_hc_remove(hc);
}

static void multi_tt(void) {
    mtt_hub(0);
    model_rules_clear();
    mtt_hub(1);
    model_rules_clear();
    mtt_hub(2);
}

// The controller's part of a hub's setup: left out, refused, or failing later.
static void controller_setup(void) {
    for (size_t i = 0; i < 3; i++) {
        struct fake_hc_options options = { 0 };
        if (i == 0) {
            options.omit = (uint32_t)1 << FAKE_HC_OP_HUB_UPDATE;
        }
        model_hub_init(&hub, 2, TENDRIL_SPEED_HIGH);
        struct tendril_hc *hc = fake_hc_add_with(1, &options);
        if (hc == NULL) {
            return;
        }
        if (i != 0) {
            fake_hc_fail_op(FAKE_HC_OP_HUB_UPDATE, 1, 1, TENDRIL_ERR_NO_MEMORY, i == 2);
        }
        fake_hc_plug(hc, 1, &hub.device);
        CHECK(fake_hc_settle(hc, 10000));
        CHECK(i == 0 || glue_logged("controller hub setup failed"));
        fake_hc_remove(hc);
    }
}

// A hub's setup cut short: its first request refused, its multiple TTs not
// switched on for want of memory, and the controller failing as the hub
// descriptor comes back.
static struct tendril_hc *setup_hc;
static int setup_variant;

static int setup_trouble(
    struct model_device *model,
    const struct model_setup *setup,
    uint8_t *data,
    size_t length,
    size_t *actual
) {
    (void)data;
    (void)length;
    (void)actual;
    if (setup_variant == 0 && setup->request_type == STD_OUT
     && setup->request == TENDRIL_REQ_SET_CONFIGURATION) {
        model->intercept = NULL;
        fake_hc_fail_op(FAKE_HC_OP_SUBMIT, 1, 1, TENDRIL_ERR_IO, false);
    }
    if (setup_variant != 0 && setup->request_type == HUB_IN
     && setup->request == TENDRIL_HUB_REQ_GET_DESCRIPTOR) {
        model->intercept = NULL;
        if (setup_variant == 1) {
            // The ports, then the alternate setting's operation.
            glue_fail_alloc(2);
        } else {
            fake_hc_fail(setup_hc);
        }
    }
    return MODEL_PASS;
}

static void setup_failures(void) {
    for (size_t i = 0; i < 3; i++) {
        model_hub_init(&hub, 2, TENDRIL_SPEED_HIGH);
        if (i == 1) {
            hub.device_desc[6] = 2;
            hub.configs[0] = mtt_config;
        }
        setup_variant = (int)i;
        hub.device.intercept = setup_trouble;
        setup_hc = fake_hc_add(1);
        if (setup_hc == NULL) {
            CHECK(false);
            return;
        }
        fake_hc_plug(setup_hc, 1, &hub.device);
        CHECK(fake_hc_settle(setup_hc, 20000));
        struct tendril_device *h = tendril_hc_port_device(setup_hc, 1);
        CHECK(h != NULL && h->hub != NULL && hub.device.intercept == NULL);
        if (i == 1 && h != NULL && h->hub != NULL) {
            CHECK(!h->hub->multi_tt);
        }
        fake_hc_remove(setup_hc);
    }
}

// Ports the hub refuses to power, and status reads it refuses or cuts short,
// as a port changes, resets, suspends, and resumes; a low-speed device.
static bool fail_resetting;
static bool fail_suspended;
static bool fail_resumed;

static int port_trouble(
    struct model_device *model,
    const struct model_setup *setup,
    uint8_t *data,
    size_t length,
    size_t *actual
) {
    struct model_hub_port *p = &hub.ports[1];
    (void)model;
    (void)data;
    (void)length;
    (void)actual;
    if (setup->request_type != PORT_IN || setup->request != TENDRIL_HUB_REQ_GET_STATUS
     || setup->index != 2) {
        return MODEL_PASS;
    }
    if (fail_resetting && (p->resetting || (p->change & TENDRIL_PORT_STAT_C_RESET) != 0)) {
        fail_resetting = false;
        return TENDRIL_ERR_STALL;
    }
    if (fail_suspended && p->suspended) {
        fail_suspended = false;
        return TENDRIL_ERR_STALL;
    }
    if (fail_resumed && (p->change & TENDRIL_PORT_STAT_C_SUSPEND) != 0) {
        fail_resumed = false;
        return TENDRIL_ERR_STALL;
    }
    return MODEL_PASS;
}

static void port_trouble_case(void) {
    model_hub_init(&hub, 4, TENDRIL_SPEED_HIGH);
    model_loop_init(&loop, TENDRIL_SPEED_LOW);
    rule(&hub.device, PORT_OUT, TENDRIL_HUB_REQ_SET_FEATURE, 1, 1, TENDRIL_ERR_STALL);
    struct tendril_hc *hc = fake_hc_add(1);
    if (hc == NULL) {
        return;
    }
    fake_hc_plug(hc, 1, &hub.device);
    CHECK(fake_hc_settle(hc, 10000) && glue_logged("powering port 1 failed"));
    model_rules_clear();
    static const uint8_t two[] = { 0, 0 };
    rule(&hub.device, PORT_IN, TENDRIL_HUB_REQ_GET_STATUS, 2, 1, TENDRIL_ERR_STALL);
    struct model_rule *r = rule(&hub.device, PORT_IN, TENDRIL_HUB_REQ_GET_STATUS, 2, 1, 0);
    r->reply = two;
    r->reply_size = sizeof(two);
    hub.device.intercept = model_rules_intercept;
    model_hub_plug(&hub, 2, &loop.device);
    fake_hc_run(hc, 1000);
    CHECK(glue_logged("status read failed: stalled"));
    CHECK(glue_logged("status read failed: protocol error"));
    model_rules_clear();
    hub.device.intercept = port_trouble;
    model_hub_plug(&hub, 2, NULL);
    fake_hc_run(hc, 600);
    fail_resetting = true;
    model_hub_plug(&hub, 2, &loop.device);
    fake_hc_run(hc, 600);
    CHECK(fake_hc_settle(hc, 10000));
    struct tendril_device *h = tendril_hc_port_device(hc, 1);
    struct tendril_device *dev = h != NULL ? tendril_device_child(h, 2) : NULL;
    CHECK(dev != NULL && tendril_device_speed(dev) == TENDRIL_SPEED_LOW && !fail_resetting);
    if (dev != NULL) {
        struct op op = { false, 0 };
        fail_suspended = true;
        CHECK(finish(hc, &op, tendril_device_suspend(dev, false, op_done, &op)) != TENDRIL_OK);
        op.done = false;
        CHECK(finish(hc, &op, tendril_device_suspend(dev, false, op_done, &op)) == TENDRIL_OK);
        fail_resumed = true;
        op.done = false;
        CHECK(finish(hc, &op, tendril_device_resume(dev, op_done, &op)) != TENDRIL_OK);
    }
    fake_hc_remove(hc);
}

// A hub with port indicators shows amber on a port whose device was given up
// on, and its own colour again once the device goes.
static void indicators(void) {
    model_hub_init(&hub, 2, TENDRIL_SPEED_HIGH);
    hub.hub_desc[3] |= 0x80;
    model_loop_init(&loop, TENDRIL_SPEED_HIGH);
    rule(&loop.device, STD_IN, TENDRIL_REQ_GET_DESCRIPTOR, -1, SIZE_MAX, TENDRIL_ERR_STALL);
    model_hub_plug(&hub, 1, &loop.device);
    struct tendril_hc *hc = fake_hc_add(1);
    if (hc == NULL) {
        return;
    }
    fake_hc_plug(hc, 1, &hub.device);
    fake_hc_run(hc, 5000);
    CHECK(hub.ports[0].indicator == 1);
    model_hub_plug(&hub, 1, NULL);
    fake_hc_run(hc, 500);
    CHECK(hub.ports[0].indicator == 0);
    // A device the port keeps disabling is given up on the same way.
    model_rules_clear();
    loop.device.intercept = NULL;
    model_hub_plug(&hub, 1, &loop.device);
    CHECK(fake_hc_settle(hc, 10000));
    for (size_t i = 0; i < 10 && !glue_logged("port error, giving up"); i++) {
        hub.ports[0].enabled = false;
        hub.ports[0].change |= TENDRIL_PORT_STAT_C_ENABLE;
        fake_hc_run(hc, 600);
        CHECK(fake_hc_settle(hc, 10000));
    }
    CHECK(glue_logged("port error, giving up") && hub.ports[0].indicator == 1);
    fake_hc_remove(hc);
}

// Translators: the whole TT reset only for its only slow device, the device's
// buffer cleared otherwise; a TT request the hub refuses, and one still under
// way as the hub goes.
static struct model_loop fast;

// Stalls the device's first descriptor read, and has the controller refuse the
// submission after it, the TT request that its failure makes.
static int stall_then_refuse(
    struct model_device *model,
    const struct model_setup *setup,
    uint8_t *data,
    size_t length,
    size_t *actual
) {
    (void)data;
    (void)length;
    (void)actual;
    if (setup->request_type == STD_IN && setup->request == TENDRIL_REQ_GET_DESCRIPTOR) {
        model->intercept = NULL;
        fake_hc_fail_op(FAKE_HC_OP_SUBMIT, 1, 1, TENDRIL_ERR_IO, false);
        return TENDRIL_ERR_STALL;
    }
    return MODEL_PASS;
}

static void translators(void) {
    model_hub_init(&hub, 4, TENDRIL_SPEED_HIGH);
    model_loop_init(&loop, TENDRIL_SPEED_FULL);
    model_loop_init(&slow, TENDRIL_SPEED_FULL);
    model_loop_init(&fast, TENDRIL_SPEED_HIGH);
    model_hub_plug(&hub, 1, &loop.device);
    model_hub_plug(&hub, 2, &fast.device);
    struct tendril_hc *hc = fake_hc_add(1);
    if (hc == NULL) {
        return;
    }
    fake_hc_plug(hc, 1, &hub.device);
    CHECK(fake_hc_settle(hc, 10000));
    struct model_rule *r = rule(
        &hub.device, PORT_OUT, TENDRIL_HUB_REQ_CLEAR_TT_BUFFER, -1, 1, TENDRIL_ERR_STALL
    );
    rule(&slow.device, STD_IN, TENDRIL_REQ_GET_DESCRIPTOR, -1, 1, TENDRIL_ERR_STALL);
    // The hub reports a change at its status endpoint's next poll.
    model_hub_plug(&hub, 3, &slow.device);
    fake_hc_run(hc, 600);
    CHECK(fake_hc_settle(hc, 10000));
    CHECK(r->seen == 1);
    // The request refused by the controller.
    size_t before = hub.tt_requests;
    model_hub_plug(&hub, 3, NULL);
    fake_hc_run(hc, 600);
    slow.device.intercept = stall_then_refuse;
    model_hub_plug(&hub, 3, &slow.device);
    fake_hc_run(hc, 600);
    CHECK(fake_hc_settle(hc, 10000));
    CHECK(slow.device.intercept == NULL && hub.tt_requests == before);
    // Held as the hub goes.
    fake_hc_absent_silent(true);
    model_rules_clear();
    rule(&hub.device, PORT_OUT, TENDRIL_HUB_REQ_RESET_TT, -1, SIZE_MAX, MODEL_PENDING);
    rule(&hub.device, PORT_OUT, TENDRIL_HUB_REQ_CLEAR_TT_BUFFER, -1, SIZE_MAX, MODEL_PENDING);
    rule(&slow.device, STD_IN, TENDRIL_REQ_GET_DESCRIPTOR, -1, 1, TENDRIL_ERR_STALL);
    model_hub_plug(&hub, 3, NULL);
    fake_hc_run(hc, 200);
    model_hub_plug(&hub, 3, &slow.device);
    fake_hc_run(hc, 1000);
    fake_hc_plug(hc, 1, NULL);
    fake_hc_run(hc, 500);
    CHECK(tendril_hc_port_device(hc, 1) == NULL);
    fake_hc_remove(hc);
}

// A full-speed device behind the hub's translator, on its port 2.
static struct tendril_hc *behind_tt(void) {
    model_hub_init(&hub, 4, TENDRIL_SPEED_HIGH);
    model_loop_init(&loop, TENDRIL_SPEED_FULL);
    model_hub_plug(&hub, 2, &loop.device);
    struct tendril_hc *hc = fake_hc_add(1);
    if (hc != NULL) {
        fake_hc_plug(hc, 1, &hub.device);
        CHECK(fake_hc_settle(hc, 10000));
    }
    return hc;
}

// A control transfer that fails has the translator's buffer cleared for the
// direction of its data stage.
static void tt_direction(void) {
    struct tendril_hc *hc = behind_tt();
    if (hc == NULL) {
        return;
    }
    struct tendril_device *dev = child(hc);
    if (CHECK(dev != NULL)) {
        uint8_t buf[4];
        size_t actual;
        int st = tendril_control(dev, VENDOR_IN, MODEL_LOOP_NEVER, 0, 0, buf, 4, &actual, 20);
        CHECK(st == TENDRIL_ERR_TIMEOUT);
        fake_hc_run(hc, 100);
        CHECK(hub.tt_request == TENDRIL_HUB_REQ_CLEAR_TT_BUFFER);
        CHECK((hub.tt_value & 0x8000) != 0);
    }
    fake_hc_remove(hc);
}

// The device's transfers after one that failed wait for the translator's
// buffer to be cleared.
static bool xfer_finished(void *ctx) {
    return tendril_transfer_done(ctx);
}

static void tt_hold(void) {
    struct tendril_hc *hc = behind_tt();
    if (hc == NULL) {
        return;
    }
    struct tendril_device *dev = child(hc);
    struct tendril_interface *intf = dev != NULL ? tendril_device_find_interface(dev, 0) : NULL;
    if (CHECK(intf != NULL)) {
        uint8_t buf[4];
        size_t actual;
        struct op op = { false, 0 };
        CHECK(finish(hc, &op, tendril_interface_set_alt(intf, 1, op_done, &op)) == TENDRIL_OK);
        rule(&hub.device, PORT_OUT, TENDRIL_HUB_REQ_CLEAR_TT_BUFFER, -1, SIZE_MAX, MODEL_PENDING);
        int st = tendril_control(dev, VENDOR_IN, MODEL_LOOP_NEVER, 0, 0, buf, 4, &actual, 20);
        CHECK(st == TENDRIL_ERR_TIMEOUT);
        struct model_rule *seen = rule(
            &loop.device, VENDOR_IN, MODEL_LOOP_STORE, -1, 1, MODEL_PASS
        );
        struct tendril_transfer xfer;
        tendril_transfer_init(&xfer, tendril_device_ep0(dev));
        xfer.setup.request_type = VENDOR_IN;
        xfer.setup.request = MODEL_LOOP_STORE;
        xfer.setup.length = tendril_le16(4);
        xfer.buffer = buf;
        xfer.length = 4;
        CHECK(tendril_transfer_submit(&xfer) == TENDRIL_OK);
        fake_hc_run(hc, 100);
        CHECK(seen->seen == 0 && !tendril_transfer_done(&xfer));
        // One waiting on the interface holds a change of its setting off.
        uint8_t bulk_buf[64];
        struct tendril_transfer bulk;
        int type = TENDRIL_ENDPOINT_XFER_BULK;
        tendril_transfer_init(&bulk, tendril_interface_find_endpoint(intf, type, TENDRIL_DIR_IN));
        bulk.buffer = bulk_buf;
        bulk.length = sizeof(bulk_buf);
        CHECK(tendril_transfer_submit(&bulk) == TENDRIL_OK);
        op.done = false;
        CHECK(tendril_interface_set_alt(intf, 0, op_done, &op) == TENDRIL_ERR_BUSY);
        tendril_transfer_cancel(&bulk);
        model_rules_clear();
        hub.device.intercept = NULL;
        loop.device.intercept = NULL;
        CHECK(fake_hc_run_until(hc, xfer_finished, &xfer, 6000));
        CHECK(xfer.status == TENDRIL_OK);
        CHECK(fake_hc_run_until(hc, xfer_finished, &bulk, 1000));
    }
    fake_hc_remove(hc);
}

// A transfer submitted as the configuration changes is refused, though the
// translator's buffer is being cleared: one left waiting for that would
// outlive its driver, whose transfers have all finished by its disconnect.
static bool parked_on;
static bool parked_outstanding;
static struct tendril_transfer parked_xfer;

static bool parked_probe(struct tendril_interface *intf) {
    return parked_on
        && tendril_interface_descriptor(intf)->interface_class == TENDRIL_CLASS_VENDOR;
}

static void parked_disconnect(struct tendril_interface *intf) {
    (void)intf;
    parked_outstanding |= !tendril_transfer_done(&parked_xfer);
}

static struct tendril_driver parked = {
    .name = "parked",
    .probe = parked_probe,
    .disconnect = parked_disconnect
};

static void tt_reconfigure(void) {
    static bool registered;
    if (!registered) {
        tendril_driver_register(&parked);
        registered = true;
    }
    parked_on = true;
    parked_outstanding = false;
    struct tendril_hc *hc = behind_tt();
    parked_on = false;
    if (hc == NULL) {
        return;
    }
    struct tendril_device *dev = child(hc);
    if (CHECK(dev != NULL)) {
        uint8_t buf[4];
        size_t actual;
        rule(&hub.device, PORT_OUT, TENDRIL_HUB_REQ_CLEAR_TT_BUFFER, -1, SIZE_MAX, MODEL_PENDING);
        int st = tendril_control(dev, VENDOR_IN, MODEL_LOOP_NEVER, 0, 0, buf, 4, &actual, 20);
        CHECK(st == TENDRIL_ERR_TIMEOUT);
        struct op op = { false, 0 };
        CHECK(tendril_device_set_configuration(dev, 1, op_done, &op) == TENDRIL_OK);
        tendril_transfer_init(&parked_xfer, tendril_device_ep0(dev));
        parked_xfer.setup.request_type = VENDOR_IN;
        parked_xfer.setup.request = MODEL_LOOP_STORE;
        parked_xfer.setup.length = tendril_le16(4);
        parked_xfer.buffer = buf;
        parked_xfer.length = 4;
        CHECK(tendril_transfer_submit(&parked_xfer) == TENDRIL_ERR_BUSY);
        model_rules_clear();
        hub.device.intercept = NULL;
        CHECK(fake_hc_run_until(hc, op_finished, &op, 6000) && op.status == TENDRIL_OK);
        CHECK(!parked_outstanding);
    }
    fake_hc_remove(hc);
}

// A transfer that waits for the TT buffer to be cleared as the configuration
// changes is cancelled, rather than started during the change once the buffer
// is cleared.
static void tt_parked_reconfigure(void) {
    struct tendril_hc *hc = behind_tt();
    if (hc == NULL) {
        return;
    }
    struct tendril_device *dev = child(hc);
    if (CHECK(dev != NULL)) {
        uint8_t buf[4];
        size_t actual;
        rule(&hub.device, PORT_OUT, TENDRIL_HUB_REQ_CLEAR_TT_BUFFER, -1, SIZE_MAX, MODEL_PENDING);
        int st = tendril_control(dev, VENDOR_IN, MODEL_LOOP_NEVER, 0, 0, buf, 4, &actual, 20);
        CHECK(st == TENDRIL_ERR_TIMEOUT);
        tendril_transfer_init(&parked_xfer, tendril_device_ep0(dev));
        parked_xfer.setup.request_type = VENDOR_IN;
        parked_xfer.setup.request = MODEL_LOOP_STORE;
        parked_xfer.setup.length = tendril_le16(4);
        parked_xfer.buffer = buf;
        parked_xfer.length = 4;
        CHECK(tendril_transfer_submit(&parked_xfer) == TENDRIL_OK);
        struct op op = { false, 0 };
        CHECK(tendril_device_set_configuration(dev, 1, op_done, &op) == TENDRIL_OK);
        model_rules_clear();
        hub.device.intercept = NULL;
        CHECK(fake_hc_run_until(hc, op_finished, &op, 6000) && op.status == TENDRIL_OK);
        CHECK(tendril_transfer_done(&parked_xfer) && parked_xfer.status == TENDRIL_ERR_CANCELLED);
    }
    fake_hc_remove(hc);
}

// The hub goes while its descriptor is read.
static void gone_in_setup(void) {
    model_hub_init(&hub, 2, TENDRIL_SPEED_HIGH);
    rule(&hub.device, HUB_IN, TENDRIL_HUB_REQ_GET_DESCRIPTOR, -1, SIZE_MAX, MODEL_PENDING);
    struct tendril_hc *hc = fake_hc_add(1);
    if (hc == NULL) {
        return;
    }
    fake_hc_absent_silent(true);
    fake_hc_plug(hc, 1, &hub.device);
    fake_hc_run(hc, 1000);
    fake_hc_plug(hc, 1, NULL);
    fake_hc_run(hc, 1000);
    CHECK(tendril_hc_port_device(hc, 1) == NULL);
    fake_hc_remove(hc);
}

// A hub whose suspend the driver of its other interface refuses: its status
// transfer, still outstanding, is left as it is.
static const uint8_t hub_function_config[] = {
    9, TENDRIL_DT_CONFIGURATION, 34, 0, 2, 1, 0, 0xe0, 0,
    9, TENDRIL_DT_INTERFACE, 0, 0, 1, TENDRIL_CLASS_HUB, 0, 0, 0,
    7, TENDRIL_DT_ENDPOINT, 0x81, TENDRIL_ENDPOINT_XFER_INT, 2, 0, 12,
    9, TENDRIL_DT_INTERFACE, 1, 0, 0, TENDRIL_CLASS_VENDOR, 0, 0, 0
};

static bool refusing_probe(struct tendril_interface *intf) {
    return tendril_interface_descriptor(intf)->interface_class == TENDRIL_CLASS_VENDOR
        && tendril_interface_device(intf)->hub != NULL;
}

static void refusing_disconnect(struct tendril_interface *intf) {
    (void)intf;
}

// Set to have the refusing driver take the hub away, and poll, before it
// refuses.
static bool refusing_unplugs;

static bool refusing_suspend(struct tendril_interface *intf) {
    if (refusing_unplugs) {
        refusing_unplugs = false;
        struct tendril_hc *hc = tendril_device_hc(tendril_interface_device(intf));
        fake_hc_plug(hc, 1, NULL);
        (void)tendril_hc_poll(hc);
    }
    return false;
}

static struct tendril_driver refusing = {
    .name = "refusing",
    .probe = refusing_probe,
    .disconnect = refusing_disconnect,
    .suspend = refusing_suspend
};

static void suspend_refused(void) {
    tendril_driver_register(&refusing);
    model_hub_init(&hub, 2, TENDRIL_SPEED_HIGH);
    hub.configs[0] = hub_function_config;
    struct tendril_hc *hc = fake_hc_add(1);
    if (hc == NULL) {
        return;
    }
    fake_hc_plug(hc, 1, &hub.device);
    fake_hc_run(hc, 2000);
    CHECK(fake_hc_settle(hc, 10000));
    struct tendril_device *h = tendril_hc_port_device(hc, 1);
    if (CHECK(h != NULL)) {
        struct op op = { false, 0 };
        size_t pending = fake_hc_pending();
        size_t mine = h->pending;
        CHECK(tendril_device_suspend(h, false, op_done, &op) == TENDRIL_ERR_BUSY);
        CHECK(fake_hc_pending() == pending && h->pending == mine);
        model_loop_init(&loop, TENDRIL_SPEED_HIGH);
        model_hub_plug(&hub, 2, &loop.device);
        fake_hc_run(hc, 1000);
        CHECK(fake_hc_settle(hc, 10000) && tendril_device_child(h, 2) != NULL);
    }
    fake_hc_remove(hc);
}

// The same hub taken away as the driver is asked: it is left stopped, not
// taken up again.
static void refused_gone(void) {
    tendril_driver_register(&refusing);
    model_hub_init(&hub, 2, TENDRIL_SPEED_HIGH);
    hub.configs[0] = hub_function_config;
    struct tendril_hc *hc = fake_hc_add(1);
    if (hc == NULL) {
        return;
    }
    fake_hc_plug(hc, 1, &hub.device);
    CHECK(fake_hc_settle(hc, 10000));
    struct tendril_device *h = tendril_hc_port_device(hc, 1);
    if (CHECK(h != NULL)) {
        struct op op = { false, 0 };
        tendril_device_ref(h);
        refusing_unplugs = true;
        CHECK(tendril_device_suspend(h, false, op_done, &op) == TENDRIL_ERR_BUSY);
        CHECK(!refusing_unplugs && tendril_device_gone(h) && !h->hub->suspended);
        tendril_device_unref(h);
    }
    fake_hc_remove(hc);
}

// A device behind the translator whose transfer fails as its hub is being
// taken away, seen from within the driver of the device before it on the hub:
// there is no translator left to clear, and the device's transfers wait for
// nothing.
static bool nested_polls;

static bool nested_probe(struct tendril_interface *intf) {
    struct tendril_device *dev = tendril_interface_device(intf);
    return tendril_interface_descriptor(intf)->interface_class == TENDRIL_CLASS_VENDOR
        && tendril_device_speed(dev) == TENDRIL_SPEED_FULL
        && tendril_device_parent(dev) != NULL;
}

static void nested_disconnect(struct tendril_interface *intf) {
    if (nested_polls) {
        nested_polls = false;
        fake_hc_absent_silent(false);
        (void)tendril_hc_poll(tendril_device_hc(tendril_interface_device(intf)));
    }
}

static struct tendril_driver nested = {
    .name = "nested",
    .probe = nested_probe,
    .disconnect = nested_disconnect
};

static uint8_t nested_buf[64];
static struct tendril_transfer nested_xfer;
static int nested_status;

static void nested_done(struct tendril_transfer *xfer) {
    nested_status = xfer->status;
}

static void tt_hub_going(void) {
    tendril_driver_register(&nested);
    model_hub_init(&hub, 4, TENDRIL_SPEED_HIGH);
    model_loop_init(&loop, TENDRIL_SPEED_FULL);
    model_loop_init(&slow, TENDRIL_SPEED_FULL);
    model_hub_plug(&hub, 1, &loop.device);
    model_hub_plug(&hub, 2, &slow.device);
    struct tendril_hc *hc = fake_hc_add(1);
    if (hc == NULL) {
        return;
    }
    fake_hc_plug(hc, 1, &hub.device);
    CHECK(fake_hc_settle(hc, 10000));
    struct tendril_device *dev = child(hc);
    struct op op = { false, 0 };
    if (CHECK(dev != NULL)) {
        // Configuration 2: bulk IN 0x81 alone.
        CHECK(finish(hc, &op, tendril_device_set_configuration(dev, 2, op_done, &op)) == 0);
        struct tendril_interface *intf = tendril_device_find_interface(dev, 0);
        struct tendril_endpoint *ep = intf != NULL ? tendril_interface_endpoint(intf, 0) : NULL;
        if (CHECK(ep != NULL)) {
            tendril_transfer_init(&nested_xfer, ep);
            nested_xfer.buffer = nested_buf;
            nested_xfer.length = sizeof(nested_buf);
            nested_xfer.callback = nested_done;
            nested_status = -1;
            CHECK(tendril_transfer_submit(&nested_xfer) == TENDRIL_OK);
            fake_hc_run(hc, 10);
            fake_hc_absent_silent(true);
            nested_polls = true;
            fake_hc_plug(hc, 1, NULL);
            fake_hc_run(hc, 500);
            CHECK(!nested_polls && nested_status == TENDRIL_ERR_IO);
        }
    }
    fake_hc_remove(hc);
}

// A reset asked for as the port reads a change that turns out to be the
// device's going: the port answers that it has no device.
static void reset_gone(void) {
    struct tendril_hc *hc = start();
    struct tendril_device *dev = child(hc);
    if (CHECK(dev != NULL)) {
        struct op op = { false, 0 };
        hub.hold_status = true;
        model_hub_plug(&hub, 2, NULL);
        fake_hc_run(hc, 300);
        CHECK(tendril_device_reset(dev, op_done, &op) == TENDRIL_OK);
        fake_hc_run(hc, 100);
        hub.hold_status = false;
        CHECK(finish(hc, &op, TENDRIL_OK) == TENDRIL_ERR_NO_DEVICE);
    }
    fake_hc_remove(hc);
}

// A hub let go of after its removal while one of its ports still has work
// queued, as from a callback that runs before it: the work goes with the hub.
static void freed_with_work(void) {
    struct tendril_hc *hc = start();
    struct tendril_device *h = tendril_hc_port_device(hc, 1);
    if (CHECK(h != NULL)) {
        tendril_device_ref(h);
        fake_hc_plug(hc, 1, NULL);
        fake_hc_run(hc, 500);
        struct tendril_port *port = &h->hub->ports[0];
        hc_lock(hc);
        tendril_port_kick(port);
        bool queued = list_linked(&port->async.work.node);
        hc_unlock(hc);
        CHECK(tendril_device_gone(h) && queued);
        tendril_device_unref(h);
        fake_hc_run(hc, 100);
    }
    fake_hc_remove(hc);
}

static const struct check_case cases[] = {
    { "wake_through_hub", wake_through_hub },
    { "suspend_hub", suspend_hub },
    { "too_many_ports", too_many_ports },
    { "fifteen_ports", fifteen_ports },
    { "unplug_mid_status", unplug_mid_status },
    { "unplug_mid_repower", unplug_mid_repower },
    { "hub_changes", hub_changes },
    { "hub_requests_refused", hub_requests_refused },
    { "stopped_mid_status", stopped_mid_status },
    { "stopped_ports", stopped_ports },
    { "status_reports", status_reports },
    { "status_errors", status_errors },
    { "status_endpoint", status_endpoint },
    { "descriptors", descriptors },
    { "full_speed_hub", full_speed_hub },
    { "multi_tt", multi_tt },
    { "controller_setup", controller_setup },
    { "setup_failures", setup_failures },
    { "port_trouble", port_trouble_case },
    { "indicators", indicators },
    { "translators", translators },
    { "tt_direction", tt_direction },
    { "tt_hold", tt_hold },
    { "tt_reconfigure", tt_reconfigure },
    { "tt_parked_reconfigure", tt_parked_reconfigure },
    { "gone_in_setup", gone_in_setup },
    { "suspend_refused", suspend_refused },
    { "refused_gone", refused_gone },
    { "tt_hub_going", tt_hub_going },
    { "reset_gone", reset_gone },
    { "freed_with_work", freed_with_work }
};

int main(int argc, char **argv) {
    return check_main(argc, argv, cases, sizeof(cases) / sizeof(struct check_case));
}
