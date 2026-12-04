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

// Controllers: system sleep, refused, waited for, undone, and lost; restarts
// after failures, their limits, and controllers taken away; removal with work
// still to do; and when a controller counts as ready.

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
static struct model_hub hub;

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
    op->done = false;
    if (st != TENDRIL_OK) {
        return st;
    }
    if (!fake_hc_run_until(hc, op_finished, op, 20000)) {
        return NEVER;
    }
    return op->status;
}

// A driver for the loopback device when the test lets it have it: it may
// refuse to suspend, be busy setting up, or poke the root hub as it goes.
static bool claim;
static bool refuse_suspend;
static bool busy;
static struct tendril_hc *poke_hc;

static bool drv_probe(struct tendril_interface *intf) {
    return claim
        && tendril_interface_descriptor(intf)->interface_class == TENDRIL_CLASS_VENDOR;
}

static bool drv_busy(struct tendril_interface *intf) {
    (void)intf;
    return busy;
}

static void drv_disconnect(struct tendril_interface *intf) {
    (void)intf;
    if (poke_hc != NULL) {
        fake_hc_changed(poke_hc, 1);
    }
}

static bool drv_suspend(struct tendril_interface *intf) {
    (void)intf;
    return !refuse_suspend;
}

static void drv_resume(struct tendril_interface *intf) {
    (void)intf;
}

static struct tendril_driver driver = {
    .name = "hc",
    .probe = drv_probe,
    .busy = drv_busy,
    .disconnect = drv_disconnect,
    .suspend = drv_suspend,
    .resume = drv_resume
};

static struct tendril_hc *start_with(const struct fake_hc_options *options) {
    tendril_driver_register(&driver);
    model_loop_init(&loop, TENDRIL_SPEED_HIGH);
    struct tendril_hc *hc = fake_hc_add_with(1, options);
    if (hc != NULL) {
        fake_hc_plug(hc, 1, &loop.device);
        CHECK(fake_hc_settle(hc, 5000));
    }
    CHECK(hc != NULL && tendril_hc_port_device(hc, 1) != NULL);
    return hc;
}

static struct tendril_hc *start(void) {
    return start_with(NULL);
}

// A controller gone for good: it fails, and starting it again finds its
// registers all ones.
static void gone_for_good(void) {
    struct tendril_hc *hc = start();
    if (hc == NULL) {
        return;
    }
    fake_hc_fail_op(FAKE_HC_OP_START, 1, SIZE_MAX, TENDRIL_ERR_NO_DEVICE, false);
    fake_hc_fail(hc);
    fake_hc_run(hc, 100);
    CHECK(hc->dead && hc->gone && tendril_hc_ready(hc) && tendril_hc_settled(hc));
    CHECK(tendril_hc_port_device(hc, 1) == NULL);
    CHECK(tendril_hc_suspend(hc, false) == TENDRIL_ERR_NO_DEVICE);
    CHECK(tendril_hc_resume(hc) == TENDRIL_ERR_INVALID);
    fake_hc_remove(hc);
}

// Devices referenced past their controller's removal, on its root port and
// behind a hub: unreferenced, they go, and the controller with the last.
static void refs_outlive(void) {
    struct tendril_hc *hc = start();
    struct tendril_device *dev = hc != NULL ? tendril_hc_port_device(hc, 1) : NULL;
    if (dev == NULL) {
        return;
    }
    tendril_device_ref(dev);
    fake_hc_remove(hc);
    CHECK(tendril_device_gone(dev));
    tendril_device_unref(dev);

    model_hub_init(&hub, 2, TENDRIL_SPEED_HIGH);
    model_loop_init(&loop, TENDRIL_SPEED_HIGH);
    model_hub_plug(&hub, 1, &loop.device);
    hc = fake_hc_add(1);
    if (hc == NULL) {
        return;
    }
    fake_hc_plug(hc, 1, &hub.device);
    fake_hc_run(hc, 2000);
    CHECK(fake_hc_settle(hc, 10000));
    struct tendril_device *h = tendril_hc_port_device(hc, 1);
    dev = h != NULL ? tendril_device_child(h, 1) : NULL;
    if (!CHECK(dev != NULL)) {
        fake_hc_remove(hc);
        return;
    }
    tendril_device_ref(dev);
    fake_hc_remove(hc);
    CHECK(tendril_device_gone(dev));
    tendril_device_unref(dev);
}

// Restarts: three in a row, then the controller stays dead; a failure ten
// minutes after the last start counts as the first of a new row.
static void restart_limits(void) {
    struct tendril_hc *hc = start();
    if (hc == NULL) {
        return;
    }
    fake_hc_fail(hc);
    fake_hc_run(hc, 100);
    fake_hc_run(hc, 11 * 60000);
    for (size_t i = 0; i < 3; i++) {
        fake_hc_fail(hc);
        fake_hc_run(hc, 100);
        CHECK(!hc->dead && hc->restarts == i + 1);
    }
    fake_hc_fail(hc);
    fake_hc_run(hc, 100);
    CHECK(hc->dead && tendril_hc_ready(hc));
    // However long it is then left.
    fake_hc_run(hc, 11 * 60000);
    CHECK(hc->dead);
    fake_hc_remove(hc);

    // Three in a row, then a failure ten minutes after the last start.
    hc = start();
    if (hc == NULL) {
        return;
    }
    for (size_t i = 0; i < 3; i++) {
        fake_hc_fail(hc);
        fake_hc_run(hc, 100);
    }
    fake_hc_run(hc, 11 * 60000);
    fake_hc_fail(hc);
    fake_hc_run(hc, 100);
    CHECK(!hc->dead && hc->restarts == 1);
    fake_hc_remove(hc);
}

// A failure seen from a poll nested in a callback is left to the outer poll.
static struct tendril_hc *nested_hc;

static void nested_poll(struct tendril_transfer *xfer) {
    *(bool *)xfer->context = true;
    (void)tendril_hc_poll(nested_hc);
}

static bool flag_set(void *ctx) {
    return *(const bool *)ctx;
}

static void nested_failure(void) {
    struct tendril_hc *hc = start();
    struct tendril_device *dev = tendril_hc_port_device(hc, 1);
    if (dev == NULL) {
        return;
    }
    nested_hc = hc;
    static uint8_t buf[4];
    bool done = false;
    struct tendril_transfer xfer;
    tendril_transfer_init(&xfer, tendril_device_ep0(dev));
    xfer.setup.request_type = TENDRIL_DIR_IN | TENDRIL_TYPE_VENDOR | TENDRIL_RECIP_DEVICE;
    xfer.setup.request = MODEL_LOOP_NEVER;
    xfer.setup.length = tendril_le16(4);
    xfer.buffer = buf;
    xfer.length = 4;
    xfer.callback = nested_poll;
    xfer.context = &done;
    CHECK(tendril_transfer_submit(&xfer) == TENDRIL_OK);
    fake_hc_run(hc, 10);
    fake_hc_fail(hc);
    CHECK(fake_hc_run_until(hc, flag_set, &done, 1000) && xfer.status == TENDRIL_ERR_NO_DEVICE);
    CHECK(fake_hc_settle(hc, 5000) && tendril_hc_port_device(hc, 1) != NULL);
    fake_hc_remove(hc);
}

// System sleep: waiting for the ports to settle first, or giving up; a device
// whose driver refuses, at once or as it goes; the controller's own suspend
// left out or failing; and the controller dying with the devices suspended.
static void sleep_refusals(void) {
    claim = true;
    struct tendril_hc *hc = start();
    if (hc == NULL) {
        claim = false;
        return;
    }
    refuse_suspend = true;
    CHECK(tendril_hc_suspend(hc, false) == TENDRIL_ERR_BUSY);
    CHECK(glue_logged("cannot be suspended"));
    refuse_suspend = false;
    CHECK(tendril_hc_suspend(hc, true) == TENDRIL_OK);
    CHECK(tendril_hc_suspend(hc, true) == TENDRIL_ERR_INVALID);
    CHECK(tendril_hc_resume(hc) == TENDRIL_OK);
    fake_hc_fail_op(FAKE_HC_OP_SUSPEND, 1, 1, TENDRIL_ERR_IO, false);
    CHECK(tendril_hc_suspend(hc, false) == TENDRIL_ERR_IO);
    CHECK(!tendril_device_suspended(tendril_hc_port_device(hc, 1)));
    // A device plugged in just before: the suspend waits for it.
    fake_hc_plug(hc, 1, NULL);
    fake_hc_run(hc, 100);
    fake_hc_plug(hc, 1, &loop.device);
    CHECK(tendril_hc_suspend(hc, false) == TENDRIL_OK);
    CHECK(tendril_hc_resume(hc) == TENDRIL_OK);
    claim = false;
    fake_hc_remove(hc);
    // Without the controller's own suspend and resume.
    struct fake_hc_options options = { 0 };
    options.omit = (uint32_t)1 << FAKE_HC_OP_SUSPEND | (uint32_t)1 << FAKE_HC_OP_RESUME;
    hc = start_with(&options);
    if (hc != NULL) {
        CHECK(tendril_hc_suspend(hc, false) == TENDRIL_OK);
        CHECK(tendril_hc_resume(hc) == TENDRIL_OK);
        fake_hc_remove(hc);
    }
    // A port that never settles.
    hc = start();
    if (hc != NULL) {
        fake_hc_plug(hc, 1, NULL);
        fake_hc_run(hc, 100);
        fake_hc_port(1)->reset_hangs = true;
        fake_hc_plug(hc, 1, &loop.device);
        CHECK(tendril_hc_suspend(hc, false) == TENDRIL_ERR_BUSY);
        fake_hc_port(1)->reset_hangs = false;
        fake_hc_remove(hc);
    }
    // The controller dies as the device suspends, and cannot be started again.
    hc = start();
    if (hc != NULL) {
        fake_hc_fail_on_suspend(true);
        fake_hc_fail_op(FAKE_HC_OP_START, 1, SIZE_MAX, TENDRIL_ERR_IO, false);
        CHECK(tendril_hc_suspend(hc, false) == TENDRIL_ERR_NO_DEVICE);
        fake_hc_remove(hc);
    }
}

// Resuming: the controller dead while asleep, its state lost, its resume
// failing, and a device that does not come back.
static struct tendril_driver latecomer = {
    .name = "latecomer"
};

static void resume_paths(void) {
    struct fake_hc_options options = { 0 };
    options.pci = true;
    struct tendril_hc *hc = start_with(&options);
    if (hc == NULL) {
        return;
    }
    CHECK(tendril_hc_suspend(hc, false) == TENDRIL_OK);
    // A driver registered while the controller sleeps, then while it is dead,
    // is offered nothing yet.
    tendril_driver_register(&latecomer);
    (void)tendril_hc_poll(hc);
    CHECK(hc->drivers_offered != tendril_driver_count());
    fake_hc_fail(hc);
    (void)tendril_hc_poll(hc);
    (void)tendril_hc_poll(hc);
    CHECK(hc->dead);
    CHECK(tendril_hc_resume(hc) == TENDRIL_ERR_NO_DEVICE);
    // Started again at its next poll.
    fake_hc_run(hc, 10);
    CHECK(!hc->dead && fake_hc_settle(hc, 5000) && tendril_hc_port_device(hc, 1) != NULL);
    CHECK(tendril_hc_suspend(hc, false) == TENDRIL_OK);
    fake_hc_fail_op(FAKE_HC_OP_RESUME, 1, 1, TENDRIL_ERR_IO, false);
    CHECK(tendril_hc_resume(hc) == TENDRIL_OK && glue_logged("lost its state"));
    CHECK(fake_hc_settle(hc, 5000) && tendril_hc_port_device(hc, 1) != NULL);
    CHECK(tendril_hc_suspend(hc, false) == TENDRIL_OK);
    fake_hc_fail_op(FAKE_HC_OP_RESUME, 1, 1, TENDRIL_ERR_CONTROLLER, false);
    CHECK(tendril_hc_resume(hc) == TENDRIL_ERR_CONTROLLER);
    fake_hc_remove(hc);
    hc = start();
    if (hc != NULL) {
        CHECK(tendril_hc_suspend(hc, false) == TENDRIL_OK);
        fake_hc_fail_op(FAKE_HC_OP_PORT_CLEAR, 1, 1, TENDRIL_ERR_IO, false);
        CHECK(tendril_hc_resume(hc) == TENDRIL_OK && glue_logged("did not resume"));
        fake_hc_remove(hc);
    }
}

// A device that signals a wakeup each time it is suspended, which would hold
// the controller's suspend up for ever: given up on after 256 tries, the
// device resumed. With remote wakeup armed, the device still resuming once its
// suspend is over is passed over, and the controller suspended.
static struct tendril_hc *wakeful_hc;
static bool wakeful;

static void wake_at_once(uint8_t port, struct tendril_port_status *st, void *ctx) {
    (void)ctx;
    struct tendril_device *dev = tendril_hc_port_device(wakeful_hc, port);
    if (!wakeful || dev == NULL || !dev->pm_busy
     || (st->status & TENDRIL_PORT_STAT_SUSPEND) == 0) {
        return;
    }
    // Seen at the port once it has settled, and told of to the device layer as
    // its suspend finishes.
    struct fake_hc_port *p = fake_hc_port(port);
    p->suspended = false;
    p->change |= TENDRIL_PORT_STAT_C_SUSPEND;
    tendril_roothub_changed(wakeful_hc, port);
    tendril_device_woke(dev);
}

static void wakeful_device(void) {
    struct tendril_hc *hc = start();
    if (hc == NULL) {
        return;
    }
    wakeful_hc = hc;
    wakeful = true;
    fake_hc_status_hook(wake_at_once, NULL);
    CHECK(tendril_hc_suspend(hc, false) == TENDRIL_ERR_BUSY);
    CHECK(!hc->suspended && fake_hc_settle(hc, 5000));
    struct tendril_device *dev = tendril_hc_port_device(hc, 1);
    CHECK(dev != NULL && !tendril_device_suspended(dev));
    CHECK(tendril_hc_suspend(hc, true) == TENDRIL_OK);
    wakeful = false;
    fake_hc_status_hook(NULL, NULL);
    CHECK(tendril_hc_resume(hc) == TENDRIL_OK);
    CHECK(fake_hc_settle(hc, 5000));
    fake_hc_remove(hc);
}

// The idle policy starts to suspend one device as the controller's suspend
// puts another to sleep: the controller's passes over it.
static struct model_loop second;

static void idle_in_sleep(void) {
    model_loop_init(&loop, TENDRIL_SPEED_HIGH);
    model_loop_init(&second, TENDRIL_SPEED_HIGH);
    struct tendril_hc *hc = fake_hc_add(2);
    if (hc == NULL) {
        CHECK(false);
        return;
    }
    fake_hc_plug(hc, 1, &loop.device);
    fake_hc_plug(hc, 2, &second.device);
    CHECK(fake_hc_settle(hc, 10000));
    tendril_set_idle_suspend(30);
    fake_hc_run(hc, 1);
    fake_hc_run(hc, 24);
    CHECK(tendril_hc_suspend(hc, false) == TENDRIL_OK);
    tendril_set_idle_suspend(0);
    fake_hc_run(hc, 100);
    CHECK(tendril_hc_resume(hc) == TENDRIL_OK);
    fake_hc_remove(hc);
}

// A hub and its child put to sleep, deepest first, and woken, shallowest
// first.
static void sleep_order(void) {
    model_hub_init(&hub, 2, TENDRIL_SPEED_HIGH);
    model_loop_init(&loop, TENDRIL_SPEED_HIGH);
    model_hub_plug(&hub, 1, &loop.device);
    struct tendril_hc *hc = fake_hc_add(1);
    if (hc == NULL) {
        return;
    }
    fake_hc_plug(hc, 1, &hub.device);
    fake_hc_run(hc, 2000);
    CHECK(fake_hc_settle(hc, 10000));
    CHECK(tendril_hc_suspend(hc, true) == TENDRIL_OK);
    struct tendril_device *h = tendril_hc_port_device(hc, 1);
    CHECK(h != NULL && tendril_device_suspended(h));
    CHECK(tendril_hc_resume(hc) == TENDRIL_OK);
    CHECK(h != NULL && !tendril_device_suspended(h));
    // Removed as a resume waits for the hub above: the controller polls until
    // the device's operation has seen it go.
    struct tendril_device *dev = h != NULL ? tendril_device_child(h, 1) : NULL;
    struct op op = { false, 0 };
    if (dev != NULL) {
        CHECK(finish(hc, &op, tendril_device_suspend(dev, false, op_done, &op)) == 0);
        CHECK(finish(hc, &op, tendril_device_suspend(h, false, op_done, &op)) == 0);
        CHECK(tendril_device_resume(dev, op_done, &op) == TENDRIL_OK);
        (void)tendril_hc_poll(hc);
    }
    fake_hc_remove(hc);
    CHECK(op.done && op.status == TENDRIL_ERR_NO_DEVICE);
}

// When the controller is ready: not while a device changes configuration,
// suspends, has its driver busy, or awaits a driver registered after it; and a
// driver poking the root hub as the controller goes.
static struct tendril_driver late = {
    .name = "late",
    .probe = drv_probe,
    .disconnect = drv_disconnect
};

static void readiness(void) {
    claim = true;
    struct tendril_hc *hc = start();
    struct tendril_device *dev = tendril_hc_port_device(hc, 1);
    struct op op = { false, 0 };
    if (dev == NULL) {
        claim = false;
        return;
    }
    CHECK(tendril_device_set_configuration(dev, 1, op_done, &op) == TENDRIL_OK);
    CHECK(!tendril_hc_ready(hc));
    CHECK(finish(hc, &op, TENDRIL_OK) == TENDRIL_OK);
    CHECK(tendril_device_suspend(dev, false, op_done, &op) == TENDRIL_OK);
    CHECK(!tendril_hc_ready(hc) && !tendril_hc_settled(hc));
    CHECK(finish(hc, &op, TENDRIL_OK) == TENDRIL_OK);
    CHECK(finish(hc, &op, tendril_device_resume(dev, op_done, &op)) == TENDRIL_OK);
    busy = true;
    CHECK(!tendril_hc_ready(hc));
    busy = false;
    claim = false;
    CHECK(finish(hc, &op, tendril_device_set_configuration(dev, 0, op_done, &op)) == 0);
    tendril_driver_register(&late);
    CHECK(!tendril_hc_ready(hc));
    CHECK(fake_hc_settle(hc, 1000));
    CHECK(finish(hc, &op, tendril_device_set_configuration(dev, 1, op_done, &op)) == 0);
    claim = true;
    CHECK(finish(hc, &op, tendril_device_set_configuration(dev, 1, op_done, &op)) == 0);
    poke_hc = hc;
    fake_hc_remove(hc);
    poke_hc = NULL;
    claim = false;
}

static const struct check_case cases[] = {
    { "gone_for_good", gone_for_good },
    { "refs_outlive", refs_outlive },
    { "restart_limits", restart_limits },
    { "nested_failure", nested_failure },
    { "sleep_refusals", sleep_refusals },
    { "resume_paths", resume_paths },
    { "wakeful_device", wakeful_device },
    { "idle_in_sleep", idle_in_sleep },
    { "sleep_order", sleep_order },
    { "readiness", readiness }
};

int main(int argc, char **argv) {
    return check_main(argc, argv, cases, sizeof(cases) / sizeof(struct check_case));
}
