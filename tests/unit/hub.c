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

// Hubs: remote wakeup through them, suspending them, and hubs that go wrong.

#include <stdbool.h>
#include <stddef.h>
#include <tendril/tendril.h>
#include <host/check.h>
#include <host/fake_hc.h>
#include <host/model.h>
#include <host/model_loop.h>

struct op {
    bool done;
    int status;
};

static struct model_hub hub;
static struct model_loop loop;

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

static const struct check_case cases[] = {
    { "wake_through_hub", wake_through_hub },
    { "suspend_hub", suspend_hub },
    { "too_many_ports", too_many_ports },
    { "unplug_mid_status", unplug_mid_status },
    { "unplug_mid_repower", unplug_mid_repower }
};

int main(int argc, char **argv) {
    return check_main(argc, argv, cases, sizeof(cases) / sizeof(struct check_case));
}
