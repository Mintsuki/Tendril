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

// Power management: suspends refused, abandoned, or undone; remote wakeup
// armed and disarmed, through hubs too; resumes that wait for the hub above;
// and the idle policy, with the transfers and calls that wait for a device it
// suspended.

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
#define STD_IN (TENDRIL_DIR_IN | TENDRIL_TYPE_STANDARD | TENDRIL_RECIP_DEVICE)
#define STD_OUT (TENDRIL_DIR_OUT | TENDRIL_TYPE_STANDARD | TENDRIL_RECIP_DEVICE)
#define VENDOR_IN (TENDRIL_DIR_IN | TENDRIL_TYPE_VENDOR | TENDRIL_RECIP_DEVICE)

struct op {
    bool done;
    int status;
};

static struct model_loop loop;
static struct model_hub hub;
static uint8_t buf[64];

static struct model_rule *rule(
    struct model_device *model,
    uint8_t type,
    uint8_t request,
    int value,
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
            r->value = value;
            r->index = -1;
            r->count = count;
            r->status = status;
            model->intercept = model_rules_intercept;
            return r;
        }
    }
    CHECK(false);
    return &model_rules[0];
}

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

static void transfer_done(struct tendril_transfer *xfer) {
    *(bool *)xfer->context = true;
}

static bool flag_set(void *ctx) {
    return *(const bool *)ctx;
}

// A driver for interfaces of vendor class that the test lets it have, which
// may lack a suspend hook, refuse to suspend, or be busy.
static bool claim_vendor;
static bool refuse_suspend;

static bool drv_probe(struct tendril_interface *intf) {
    return claim_vendor
        && tendril_interface_descriptor(intf)->interface_class == TENDRIL_CLASS_VENDOR;
}

static void drv_disconnect(struct tendril_interface *intf) {
    (void)intf;
}

static bool drv_suspend(struct tendril_interface *intf) {
    (void)intf;
    return !refuse_suspend;
}

static void drv_resume(struct tendril_interface *intf) {
    (void)intf;
}

static struct tendril_driver driver = {
    .name = "pm",
    .probe = drv_probe,
    .disconnect = drv_disconnect,
    .suspend = drv_suspend,
    .resume = drv_resume
};

static struct tendril_hc *start(void) {
    tendril_driver_register(&driver);
    model_loop_init(&loop, TENDRIL_SPEED_HIGH);
    struct tendril_hc *hc = fake_hc_add(1);
    if (hc != NULL) {
        fake_hc_plug(hc, 1, &loop.device);
        CHECK(fake_hc_settle(hc, 5000));
    }
    CHECK(hc != NULL && tendril_hc_port_device(hc, 1) != NULL);
    return hc;
}

// The hub on root port 1 with the loopback device on its port 2.
static struct tendril_hc *start_hub(void) {
    tendril_driver_register(&driver);
    model_hub_init(&hub, 4, TENDRIL_SPEED_HIGH);
    model_loop_init(&loop, TENDRIL_SPEED_HIGH);
    model_hub_plug(&hub, 2, &loop.device);
    struct tendril_hc *hc = fake_hc_add(1);
    if (hc != NULL) {
        fake_hc_plug(hc, 1, &hub.device);
        fake_hc_run(hc, 2000);
        CHECK(fake_hc_settle(hc, 10000));
    }
    return hc;
}

static struct tendril_device *child(struct tendril_hc *hc) {
    struct tendril_device *h = tendril_hc_port_device(hc, 1);
    struct tendril_device *dev = h != NULL ? tendril_device_child(h, 2) : NULL;
    CHECK(dev != NULL);
    return dev;
}

static void suspend_refusals(void) {
    claim_vendor = false;
    struct tendril_hc *hc = start();
    struct tendril_device *dev = tendril_hc_port_device(hc, 1);
    struct op op = { false, 0 };
    if (dev == NULL) {
        return;
    }
    glue_fail_alloc(1);
    CHECK(tendril_device_suspend(dev, false, op_done, &op) == TENDRIL_ERR_NO_MEMORY);
    CHECK(tendril_device_suspend(dev, false, op_done, &op) == TENDRIL_OK);
    struct op second = { false, 0 };
    CHECK(tendril_device_suspend(dev, false, op_done, &second) == TENDRIL_ERR_BUSY);
    CHECK(tendril_device_resume(dev, op_done, &second) == TENDRIL_ERR_BUSY);
    CHECK(finish(hc, &op, TENDRIL_OK) == TENDRIL_OK);
    CHECK(tendril_device_suspend(dev, false, op_done, &op) == TENDRIL_ERR_INVALID);
    glue_fail_alloc(1);
    CHECK(tendril_device_resume(dev, op_done, &op) == TENDRIL_ERR_NO_MEMORY);
    CHECK(finish(hc, &op, tendril_device_resume(dev, op_done, &op)) == TENDRIL_OK);
    CHECK(tendril_device_resume(dev, op_done, &op) == TENDRIL_ERR_INVALID);
    CHECK(tendril_device_set_configuration(dev, 1, op_done, &op) == TENDRIL_OK);
    CHECK(tendril_device_suspend(dev, false, op_done, &second) == TENDRIL_ERR_BUSY);
    CHECK(finish(hc, &op, TENDRIL_OK) == TENDRIL_OK);
    tendril_device_ref(dev);
    fake_hc_plug(hc, 1, NULL);
    fake_hc_run(hc, 100);
    CHECK(tendril_device_suspend(dev, false, op_done, &op) == TENDRIL_ERR_NO_DEVICE);
    CHECK(tendril_device_resume(dev, op_done, &op) == TENDRIL_ERR_NO_DEVICE);
    tendril_device_unref(dev);
    fake_hc_remove(hc);
}

// A driver without a suspend hook.
static struct tendril_driver hookless = {
    .name = "hookless",
    .probe = drv_probe,
    .disconnect = drv_disconnect
};

static void driver_refusals(void) {
    struct tendril_hc *hc = start();
    struct tendril_device *dev = tendril_hc_port_device(hc, 1);
    struct op op = { false, 0 };
    if (dev != NULL) {
        claim_vendor = true;
        struct tendril_interface *intf = tendril_device_find_interface(dev, 0);
        CHECK(intf != NULL && tendril_interface_claim(intf, &hookless));
        CHECK(tendril_device_suspend(dev, false, op_done, &op) == TENDRIL_ERR_UNSUPPORTED);
        claim_vendor = false;
    }
    fake_hc_remove(hc);
}

// A suspend that waits for a control request left outstanding, and gives up;
// remote wakeup that cannot be armed, or disarmed; and a request to arm it
// refused for want of the device.
static void suspend_steps(void) {
    claim_vendor = false;
    struct tendril_hc *hc = start();
    struct tendril_device *dev = tendril_hc_port_device(hc, 1);
    struct op op = { false, 0 };
    if (dev == NULL) {
        return;
    }
    struct tendril_transfer xfer;
    bool done = false;
    tendril_transfer_init(&xfer, tendril_device_ep0(dev));
    xfer.setup.request_type = VENDOR_IN;
    xfer.setup.request = MODEL_LOOP_NEVER;
    xfer.setup.length = tendril_le16(4);
    xfer.buffer = buf;
    xfer.length = 4;
    xfer.callback = transfer_done;
    xfer.context = &done;
    CHECK(tendril_transfer_submit(&xfer) == TENDRIL_OK);
    CHECK(finish(hc, &op, tendril_device_suspend(dev, false, op_done, &op)) == TENDRIL_ERR_BUSY);
    CHECK(glue_logged("suspend abandoned: transfers did not finish"));
    tendril_transfer_cancel(&xfer);
    CHECK(fake_hc_run_until(hc, flag_set, &done, 1000));
    rule(&loop.device, STD_OUT, TENDRIL_REQ_SET_FEATURE, 1, 1, TENDRIL_ERR_STALL);
    CHECK(finish(hc, &op, tendril_device_suspend(dev, true, op_done, &op)) == TENDRIL_OK);
    CHECK(!dev->pm_wake);
    CHECK(finish(hc, &op, tendril_device_resume(dev, op_done, &op)) == TENDRIL_OK);
    rule(&loop.device, STD_OUT, TENDRIL_REQ_CLEAR_FEATURE, 1, 1, TENDRIL_ERR_STALL);
    CHECK(finish(hc, &op, tendril_device_suspend(dev, true, op_done, &op)) == TENDRIL_OK);
    CHECK(dev->pm_wake);
    CHECK(finish(hc, &op, tendril_device_resume(dev, op_done, &op)) == TENDRIL_OK);
    fake_hc_fail_op(FAKE_HC_OP_SUBMIT, 1, 1, TENDRIL_ERR_IO, false);
    CHECK(finish(hc, &op, tendril_device_suspend(dev, true, op_done, &op)) == TENDRIL_OK);
    CHECK(finish(hc, &op, tendril_device_resume(dev, op_done, &op)) == TENDRIL_OK);
    rule(&loop.device, STD_OUT, TENDRIL_REQ_SET_FEATURE, 1, 1, TENDRIL_ERR_NO_DEVICE);
    int st = finish(hc, &op, tendril_device_suspend(dev, true, op_done, &op));
    CHECK(st == TENDRIL_ERR_NO_DEVICE && !tendril_device_suspended(dev));
    // The port refuses the suspend: the drivers are told to go on.
    fake_hc_fail_op(FAKE_HC_OP_PORT_SET, 1, 1, TENDRIL_ERR_IO, false);
    CHECK(finish(hc, &op, tendril_device_suspend(dev, true, op_done, &op)) == TENDRIL_ERR_IO);
    fake_hc_remove(hc);
}

// A hub suspended after its child armed remote wakeup arms its own, to pass
// the child's on; the child's resume brings the hub back first, unless the
// hub's resume fails or cannot start.
static void hub_wakeup(void) {
    claim_vendor = false;
    struct tendril_hc *hc = start_hub();
    struct tendril_device *h = tendril_hc_port_device(hc, 1);
    struct tendril_device *dev = child(hc);
    struct op op = { false, 0 };
    if (h == NULL || dev == NULL) {
        return;
    }
    CHECK(finish(hc, &op, tendril_device_suspend(dev, true, op_done, &op)) == TENDRIL_OK);
    CHECK(finish(hc, &op, tendril_device_suspend(h, false, op_done, &op)) == TENDRIL_OK);
    CHECK(h->pm_wake && hub.device.remote_wakeup);
    CHECK(finish(hc, &op, tendril_device_resume(dev, op_done, &op)) == TENDRIL_OK);
    CHECK(!tendril_device_suspended(h) && !tendril_device_suspended(dev));
    // The hub's resume refused by its port: the child's fails.
    CHECK(finish(hc, &op, tendril_device_suspend(dev, false, op_done, &op)) == TENDRIL_OK);
    CHECK(finish(hc, &op, tendril_device_suspend(h, false, op_done, &op)) == TENDRIL_OK);
    fake_hc_fail_op(FAKE_HC_OP_PORT_CLEAR, 1, 1, TENDRIL_ERR_IO, false);
    CHECK(finish(hc, &op, tendril_device_resume(dev, op_done, &op)) == TENDRIL_ERR_IO);
    // No memory for the hub's resume.
    CHECK(tendril_device_resume(dev, op_done, &op) == TENDRIL_OK);
    glue_fail_alloc(1);
    CHECK(finish(hc, &op, TENDRIL_OK) == TENDRIL_ERR_NO_MEMORY);
    CHECK(finish(hc, &op, tendril_device_resume(dev, op_done, &op)) == TENDRIL_OK);
    fake_hc_remove(hc);
}

// The idle policy

static void idle_on(uint32_t ms) {
    tendril_set_idle_suspend(ms);
}

// Hubs and claimed devices are not candidates; a policy set with devices
// present, one of them still being enumerated, takes them up.
static void idle_candidates(void) {
    claim_vendor = false;
    struct tendril_hc *hc = start_hub();
    if (hc == NULL) {
        return;
    }
    struct tendril_device *h = tendril_hc_port_device(hc, 1);
    model_loop_init(&loop, TENDRIL_SPEED_HIGH);
    rule(&loop.device, STD_IN, TENDRIL_REQ_GET_DESCRIPTOR, 0x0100, SIZE_MAX, MODEL_PENDING);
    model_hub_plug(&hub, 3, &loop.device);
    fake_hc_run(hc, 1000);
    idle_on(50);
    fake_hc_run(hc, 500);
    CHECK(h != NULL && !tendril_device_suspended(h));
    model_rules_clear();
    loop.device.intercept = NULL;
    fake_hc_run(hc, 3000);
    struct tendril_device *dev = h != NULL ? tendril_device_child(h, 3) : NULL;
    CHECK(dev != NULL && tendril_device_suspended(dev));
    idle_on(0);
    fake_hc_remove(hc);
    claim_vendor = true;
    idle_on(50);
    hc = start();
    fake_hc_run(hc, 500);
    dev = tendril_hc_port_device(hc, 1);
    CHECK(dev != NULL && !tendril_device_suspended(dev));
    claim_vendor = false;
    idle_on(0);
    fake_hc_remove(hc);
}

// A timer of the test's own, run just after the device's idle timer, in the
// same poll.
static struct tendril_timer after_idle;
static struct tendril_transfer parked_xfer;
static bool parked_done;

static void submit_parked(struct tendril_work *work) {
    (void)work;
    CHECK(tendril_transfer_submit(&parked_xfer) == TENDRIL_OK);
}

static void control_transfer(
    struct tendril_transfer *xfer,
    struct tendril_device *dev,
    bool *done
) {
    tendril_transfer_init(xfer, tendril_device_ep0(dev));
    xfer->setup.request_type = VENDOR_IN;
    xfer->setup.request = MODEL_LOOP_STORE;
    xfer->setup.length = tendril_le16(4);
    xfer->buffer = buf;
    xfer->length = 4;
    xfer->callback = transfer_done;
    xfer->context = done;
    *done = false;
}

// The policy's suspend: called off by a transfer submitted as it starts; a
// transfer submitted as it finishes, which resumes the device once it is over;
// and the device suspended by its user meanwhile.
static void idle_races(void) {
    claim_vendor = false;
    idle_on(100);
    struct tendril_hc *hc = start();
    struct tendril_device *dev = tendril_hc_port_device(hc, 1);
    if (dev == NULL) {
        idle_on(0);
        return;
    }
    control_transfer(&parked_xfer, dev, &parked_done);
    tendril_timer_init(&after_idle, submit_parked);
    hc_lock(hc);
    tendril_timer_arm(hc, &after_idle, dev->idle_timer.deadline - tendril_now());
    hc_unlock(hc);
    CHECK(fake_hc_run_until(hc, flag_set, &parked_done, 2000));
    CHECK(parked_xfer.status == TENDRIL_OK && !tendril_device_suspended(dev));
    // Submitted as the suspend finishes, the port settling.
    fake_hc_run(hc, 300);
    CHECK(tendril_device_suspended(dev) || dev->pm_busy);
    control_transfer(&parked_xfer, dev, &parked_done);
    idle_on(0);
    fake_hc_run(hc, 10);
    idle_on(100);
    fake_hc_run(hc, 150);
    CHECK(tendril_transfer_submit(&parked_xfer) == TENDRIL_OK);
    struct tendril_transfer again;
    bool again_done;
    control_transfer(&again, dev, &again_done);
    CHECK(tendril_transfer_submit(&again) == TENDRIL_OK);
    CHECK(fake_hc_run_until(hc, flag_set, &parked_done, 2000));
    CHECK(fake_hc_run_until(hc, flag_set, &again_done, 2000));
    // Suspended by its user with the idle timer still armed.
    struct op op = { false, 0 };
    CHECK(finish(hc, &op, tendril_device_suspend(dev, false, op_done, &op)) == TENDRIL_OK);
    fake_hc_run(hc, 500);
    CHECK(finish(hc, &op, tendril_device_resume(dev, op_done, &op)) == TENDRIL_OK);
    idle_on(0);
    fake_hc_remove(hc);
}

// Suspends the policy cannot make: refused at once, for want of memory, or by
// the port; it waits longer after each.
static void idle_failures(void) {
    claim_vendor = false;
    idle_on(50);
    struct tendril_hc *hc = start();
    struct tendril_device *dev = tendril_hc_port_device(hc, 1);
    if (dev == NULL) {
        idle_on(0);
        return;
    }
    fake_hc_fail_op(FAKE_HC_OP_PORT_SET, 1, 3, TENDRIL_ERR_IO, false);
    fake_hc_run(hc, 400);
    CHECK(dev->idle_failures >= 2 && !tendril_device_suspended(dev));
    fake_hc_run(hc, 2000);
    CHECK(tendril_device_suspended(dev) && dev->idle_failures == 0);
    // Resumed by a transfer, then the next suspend fails for want of memory.
    bool done;
    struct tendril_transfer xfer;
    control_transfer(&xfer, dev, &done);
    CHECK(tendril_transfer_submit(&xfer) == TENDRIL_OK);
    CHECK(fake_hc_run_until(hc, flag_set, &done, 2000));
    hc_lock(hc);
    uint64_t due = dev->idle_timer.deadline;
    hc_unlock(hc);
    fake_hc_run(hc, (due - glue_time()) / 1000000 - 1);
    glue_fail_alloc(1);
    fake_hc_run(hc, 20);
    CHECK(dev->idle_failures == 1 && !tendril_device_suspended(dev));
    idle_on(0);
    fake_hc_remove(hc);
}

// The resume the policy starts for a transfer: refused at once for want of
// memory, or by the port, which fails the transfers waiting; and the device
// going meanwhile.
static void idle_resumes(void) {
    claim_vendor = false;
    idle_on(50);
    struct tendril_hc *hc = start();
    struct tendril_device *dev = tendril_hc_port_device(hc, 1);
    if (dev == NULL) {
        idle_on(0);
        return;
    }
    fake_hc_run(hc, 300);
    CHECK(tendril_device_suspended(dev));
    struct tendril_transfer xfer;
    bool done;
    control_transfer(&xfer, dev, &done);
    glue_fail_alloc(1);
    CHECK(tendril_transfer_submit(&xfer) == TENDRIL_OK);
    CHECK(fake_hc_run_until(hc, flag_set, &done, 2000) && xfer.status == TENDRIL_ERR_NO_MEMORY);
    fake_hc_fail_op(FAKE_HC_OP_PORT_CLEAR, 1, 1, TENDRIL_ERR_IO, false);
    done = false;
    CHECK(tendril_transfer_submit(&xfer) == TENDRIL_OK);
    CHECK(fake_hc_run_until(hc, flag_set, &done, 2000) && xfer.status == TENDRIL_ERR_IO);
    rule(&loop.device, VENDOR_IN, MODEL_LOOP_STORE, -1, 1, MODEL_PASS);
    done = false;
    CHECK(tendril_transfer_submit(&xfer) == TENDRIL_OK);
    tendril_device_ref(dev);
    fake_hc_plug(hc, 1, NULL);
    CHECK(fake_hc_run_until(hc, flag_set, &done, 2000) && xfer.status == TENDRIL_ERR_NO_DEVICE);
    tendril_device_unref(dev);
    idle_on(0);
    fake_hc_remove(hc);
}

// Calls made of a device the policy suspended wait for it to be awake: a
// configuration change, an alternate setting, and a reset; refused for want of
// memory, failing once made, or as the device goes.
static void idle_calls(void) {
    claim_vendor = false;
    idle_on(50);
    struct tendril_hc *hc = start();
    struct tendril_device *dev = tendril_hc_port_device(hc, 1);
    struct op op = { false, 0 };
    if (dev == NULL) {
        idle_on(0);
        return;
    }
    fake_hc_run(hc, 300);
    CHECK(tendril_device_suspended(dev));
    CHECK(finish(hc, &op, tendril_device_set_configuration(dev, 1, op_done, &op)) == 0);
    fake_hc_run(hc, 300);
    struct tendril_interface *intf = tendril_device_find_interface(dev, 0);
    CHECK(intf != NULL && tendril_device_suspended(dev));
    CHECK(finish(hc, &op, tendril_interface_set_alt(intf, 1, op_done, &op)) == TENDRIL_OK);
    fake_hc_run(hc, 300);
    CHECK(tendril_device_suspended(dev));
    CHECK(finish(hc, &op, tendril_device_reset(dev, op_done, &op)) == TENDRIL_OK);
    fake_hc_run(hc, 300);
    glue_fail_alloc(1);
    CHECK(tendril_device_reset(dev, op_done, &op) == TENDRIL_ERR_NO_MEMORY);
    // Made, then failing: the reset's own allocation fails.
    CHECK(tendril_device_reset(dev, op_done, &op) == TENDRIL_OK);
    glue_fail_alloc(1);
    CHECK(finish(hc, &op, TENDRIL_OK) == TENDRIL_ERR_NO_MEMORY);
    fake_hc_run(hc, 300);
    // The resume refused: the call fails with it.
    fake_hc_fail_op(FAKE_HC_OP_PORT_CLEAR, 1, 1, TENDRIL_ERR_IO, false);
    CHECK(finish(hc, &op, tendril_device_set_configuration(dev, 1, op_done, &op)) != 0);
    fake_hc_run(hc, 300);
    // The device goes as its call waits.
    fake_hc_fail_op(FAKE_HC_OP_PORT_CLEAR, 1, 1, TENDRIL_ERR_IO, false);
    CHECK(tendril_device_reset(dev, op_done, &op) == TENDRIL_OK);
    tendril_device_ref(dev);
    fake_hc_plug(hc, 1, NULL);
    CHECK(finish(hc, &op, TENDRIL_OK) == TENDRIL_ERR_NO_DEVICE);
    tendril_device_unref(dev);
    idle_on(0);
    fake_hc_remove(hc);
}

// An over-current takes the device away as its suspend is about to reach its
// port, busy reading the change: the port's request is answered as the device
// goes, though the port waits out the over-current.
static struct tendril_hc *oc_hc;

static int over_current_on_arming(
    struct model_device *model,
    const struct model_setup *setup,
    uint8_t *data,
    size_t length,
    size_t *actual
) {
    (void)model;
    (void)data;
    (void)length;
    (void)actual;
    if (setup->request == TENDRIL_REQ_SET_FEATURE
     && setup->value == TENDRIL_FEATURE_DEVICE_REMOTE_WAKEUP) {
        struct fake_hc_port *p = fake_hc_port(1);
        p->over_current = true;
        p->off = true;
        p->enabled = false;
        p->change |= TENDRIL_PORT_STAT_C_OVER_CURRENT;
        // From within the controller's poll, which holds the lock.
        tendril_roothub_changed(oc_hc, 1);
    }
    return MODEL_PASS;
}

static void suspend_over_current(void) {
    struct tendril_hc *hc = start();
    struct tendril_device *dev = tendril_hc_port_device(hc, 1);
    if (dev != NULL) {
        struct op op = { false, 0 };
        oc_hc = hc;
        loop.device.intercept = over_current_on_arming;
        int st = tendril_device_suspend(dev, true, op_done, &op);
        CHECK(finish(hc, &op, st) == TENDRIL_ERR_NO_DEVICE);
        loop.device.intercept = NULL;
        fake_hc_port(1)->over_current = false;
        fake_hc_port(1)->change |= TENDRIL_PORT_STAT_C_OVER_CURRENT;
        fake_hc_changed(hc, 1);
        fake_hc_run(hc, 2000);
        CHECK(fake_hc_settle(hc, 5000) && tendril_hc_port_device(hc, 1) != NULL);
    }
    fake_hc_remove(hc);
}

static const struct check_case cases[] = {
    { "suspend_refusals", suspend_refusals },
    { "driver_refusals", driver_refusals },
    { "suspend_steps", suspend_steps },
    { "hub_wakeup", hub_wakeup },
    { "suspend_over_current", suspend_over_current },
    { "idle_candidates", idle_candidates },
    { "idle_races", idle_races },
    { "idle_failures", idle_failures },
    { "idle_resumes", idle_resumes },
    { "idle_calls", idle_calls }
};

int main(int argc, char **argv) {
    return check_main(argc, argv, cases, sizeof(cases) / sizeof(struct check_case));
}
