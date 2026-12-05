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

// What drivers ask of a device: alternate settings, with what is undone where
// the device or the controller refuses one; halts cleared; configurations
// changed; resets, in each of their steps; and strings.

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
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
#define INTF_OUT (TENDRIL_DIR_OUT | TENDRIL_TYPE_STANDARD | TENDRIL_RECIP_INTERFACE)
#define EP_OUT (TENDRIL_DIR_OUT | TENDRIL_TYPE_STANDARD | TENDRIL_RECIP_ENDPOINT)

struct op {
    bool done;
    int status;
};

static struct model_loop loop;
static uint8_t buf[512];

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

static bool rule_used(void *ctx) {
    const struct model_rule *r = ctx;
    return r->count == 0;
}

static struct tendril_hc *start(void) {
    model_loop_init(&loop, TENDRIL_SPEED_HIGH);
    struct tendril_hc *hc = fake_hc_add(1);
    if (hc != NULL) {
        fake_hc_plug(hc, 1, &loop.device);
        CHECK(fake_hc_settle(hc, 5000));
    }
    CHECK(hc != NULL && tendril_hc_port_device(hc, 1) != NULL);
    return hc;
}

static struct tendril_device *device(struct tendril_hc *hc) {
    CHECK(fake_hc_settle(hc, 10000));
    struct tendril_device *dev = tendril_hc_port_device(hc, 1);
    CHECK(dev != NULL);
    return dev;
}

static struct tendril_interface *interface0(struct tendril_hc *hc) {
    struct tendril_device *dev = device(hc);
    return dev != NULL ? tendril_device_find_interface(dev, 0) : NULL;
}

static struct tendril_endpoint *endpoint(struct tendril_interface *intf, uint8_t address) {
    for (size_t i = 0; intf != NULL && i < tendril_interface_num_endpoints(intf); i++) {
        struct tendril_endpoint *ep = tendril_interface_endpoint(intf, i);
        if (tendril_endpoint_address(ep) == address) {
            return ep;
        }
    }
    CHECK(false);
    return NULL;
}

static void transfer_done(struct tendril_transfer *xfer) {
    *(bool *)xfer->context = true;
}

static bool flag_set(void *ctx) {
    return *(const bool *)ctx;
}

// A transfer left outstanding on `ep`.
static void submit(struct tendril_transfer *xfer, struct tendril_endpoint *ep, bool *done) {
    tendril_transfer_init(xfer, ep);
    xfer->buffer = buf;
    xfer->length = 64;
    xfer->callback = transfer_done;
    xfer->context = done;
    *done = false;
    CHECK(tendril_transfer_submit(xfer) == TENDRIL_OK);
}

// Alternate settings

static void alt_refusals(void) {
    struct tendril_hc *hc = start();
    struct tendril_interface *intf = interface0(hc);
    struct tendril_device *dev = device(hc);
    struct op op = { false, 0 };
    if (intf == NULL || dev == NULL) {
        return;
    }
    CHECK(tendril_interface_set_alt(intf, 7, op_done, &op) == TENDRIL_ERR_INVALID);
    glue_fail_alloc(1);
    CHECK(tendril_interface_set_alt(intf, 1, op_done, &op) == TENDRIL_ERR_NO_MEMORY);
    glue_fail_alloc(2);
    CHECK(tendril_interface_set_alt(intf, 1, op_done, &op) == TENDRIL_ERR_NO_MEMORY);
    fake_hc_fail_op(FAKE_HC_OP_CONFIGURE, 1, 1, TENDRIL_ERR_BANDWIDTH, false);
    CHECK(tendril_interface_set_alt(intf, 1, op_done, &op) == TENDRIL_ERR_BANDWIDTH);
    fake_hc_fail_op(FAKE_HC_OP_CONFIGURE, 1, 1, TENDRIL_ERR_BANDWIDTH, true);
    int st = finish(hc, &op, tendril_interface_set_alt(intf, 1, op_done, &op));
    CHECK(st == TENDRIL_ERR_BANDWIDTH);
    CHECK(tendril_interface_descriptor(intf)->alternate_setting == 0);
    hc->dead = true;
    CHECK(tendril_interface_set_alt(intf, 1, op_done, &op) == TENDRIL_ERR_NO_DEVICE);
    hc->dead = false;
    CHECK(finish(hc, &op, tendril_interface_set_alt(intf, 1, op_done, &op)) == TENDRIL_OK);
    // Busy with a transfer, or a clear of a halt, on the interface.
    struct tendril_endpoint *in = endpoint(intf, 0x81);
    struct tendril_transfer xfer;
    bool done;
    submit(&xfer, in, &done);
    CHECK(tendril_interface_set_alt(intf, 0, op_done, &op) == TENDRIL_ERR_BUSY);
    tendril_transfer_cancel(&xfer);
    CHECK(fake_hc_run_until(hc, flag_set, &done, 1000));
    CHECK(tendril_endpoint_clear_halt(in, op_done, &op) == TENDRIL_OK);
    CHECK(tendril_interface_set_alt(intf, 0, op_done, &op) == TENDRIL_ERR_BUSY);
    CHECK(finish(hc, &op, TENDRIL_OK) == TENDRIL_OK);
    // While the configuration changes, suspended, or gone.
    CHECK(tendril_device_set_configuration(dev, 1, op_done, &op) == TENDRIL_OK);
    CHECK(tendril_interface_set_alt(intf, 0, op_done, &op) == TENDRIL_ERR_BUSY);
    CHECK(finish(hc, &op, TENDRIL_OK) == TENDRIL_OK);
    intf = interface0(hc);
    CHECK(finish(hc, &op, tendril_device_suspend(dev, false, op_done, &op)) == TENDRIL_OK);
    st = intf != NULL ? tendril_interface_set_alt(intf, 1, op_done, &op) : NEVER;
    CHECK(st == TENDRIL_ERR_SUSPENDED);
    CHECK(finish(hc, &op, tendril_device_resume(dev, op_done, &op)) == TENDRIL_OK);
    tendril_device_ref(dev);
    fake_hc_plug(hc, 1, NULL);
    fake_hc_run(hc, 100);
    st = intf != NULL ? tendril_interface_set_alt(intf, 1, op_done, &op) : NEVER;
    CHECK(st == TENDRIL_ERR_NO_DEVICE);
    tendril_device_unref(dev);
    fake_hc_remove(hc);
}

// While a setting is being changed, the interface's endpoints, new or old,
// take no transfers, and it no other change, nor its endpoints a clear or
// streams; a transfer waiting for the device holds a change off. SET_INTERFACE
// is held, then refused, which takes the old setting back.
static bool rule_seen(void *ctx) {
    const struct model_rule *r = ctx;
    return r->seen != 0;
}

static void alt_changing(void) {
    struct tendril_hc *hc = start();
    struct tendril_interface *intf = interface0(hc);
    struct op op = { false, 0 };
    if (intf == NULL) {
        return;
    }
    struct model_rule *r = rule(&loop.device, INTF_OUT, TENDRIL_REQ_SET_INTERFACE, 1, SIZE_MAX, 0);
    r->status = MODEL_PENDING;
    CHECK(tendril_interface_set_alt(intf, 1, op_done, &op) == TENDRIL_OK);
    CHECK(fake_hc_run_until(hc, rule_seen, r, 1000));
    struct op other = { false, 0 };
    struct tendril_endpoint *in = tendril_interface_find_endpoint(
        intf, TENDRIL_ENDPOINT_XFER_BULK, TENDRIL_DIR_IN
    );
    struct tendril_transfer xfer;
    if (CHECK(in != NULL)) {
        tendril_transfer_init(&xfer, in);
        xfer.buffer = buf;
        xfer.length = 64;
        CHECK(tendril_transfer_submit(&xfer) == TENDRIL_ERR_BUSY);
        CHECK(tendril_endpoint_clear_halt(in, op_done, &other) == TENDRIL_ERR_BUSY);
        size_t streams = 4;
        int st = tendril_endpoint_alloc_streams(&in, 1, &streams, op_done, &other);
        CHECK(st == TENDRIL_ERR_UNSUPPORTED);
    }
    CHECK(tendril_interface_set_alt(intf, 0, op_done, &other) == TENDRIL_ERR_BUSY);
    r->status = TENDRIL_ERR_STALL;
    CHECK(finish(hc, &op, TENDRIL_OK) == TENDRIL_ERR_STALL);
    CHECK(tendril_interface_descriptor(intf)->alternate_setting == 0);
    // A transfer parked as the device is reset: no change until it goes.
    model_rules_clear();
    CHECK(finish(hc, &op, tendril_interface_set_alt(intf, 1, op_done, &op)) == TENDRIL_OK);
    in = endpoint(intf, 0x81);
    struct tendril_device *dev = device(hc);
    bool done;
    if (in != NULL && dev != NULL) {
        CHECK(tendril_device_reset(dev, op_done, &other) == TENDRIL_OK);
        submit(&xfer, in, &done);
        CHECK(tendril_interface_set_alt(intf, 0, op_done, &op) == TENDRIL_ERR_BUSY);
        CHECK(finish(hc, &other, TENDRIL_OK) == TENDRIL_OK);
        tendril_transfer_cancel(&xfer);
        CHECK(fake_hc_run_until(hc, flag_set, &done, 1000));
    }
    fake_hc_remove(hc);
}

// The device goes as the controller sets the new setting's endpoints up, or as
// it goes back to the old one's after SET_INTERFACE failed: either way, the
// interface lists the endpoints the controller has open, for the teardown to
// close.
static void alt_gone(void) {
    for (size_t back = 0; back < 2; back++) {
        struct tendril_hc *hc = start();
        struct tendril_interface *intf = interface0(hc);
        struct tendril_device *dev = device(hc);
        struct op op = { false, 0 };
        if (intf == NULL || dev == NULL) {
            return;
        }
        CHECK(finish(hc, &op, tendril_interface_set_alt(intf, 1, op_done, &op)) == 0);
        tendril_device_ref(dev);
        struct model_rule *r = rule(&loop.device, INTF_OUT, TENDRIL_REQ_SET_INTERFACE, 0, 1, 0);
        r->status = TENDRIL_ERR_STALL;
        CHECK(tendril_interface_set_alt(intf, back != 0 ? 0 : 1, op_done, &op) == TENDRIL_OK);
        if (back != 0) {
            CHECK(fake_hc_run_until(hc, rule_seen, r, 1000));
        }
        tendril_device_disconnect(dev);
        CHECK(finish(hc, &op, TENDRIL_OK) == TENDRIL_ERR_NO_DEVICE);
        size_t n = tendril_interface_num_endpoints(intf);
        CHECK(n == 3);
        for (size_t i = 0; i < n; i++) {
            CHECK(tendril_interface_endpoint(intf, i)->open);
        }
        fake_hc_plug(hc, 1, NULL);
        fake_hc_run(hc, 100);
        tendril_device_unref(dev);
        model_rules_clear();
        loop.device.intercept = NULL;
        fake_hc_remove(hc);
    }
}

// The controller is removed as it sets the new setting's endpoints up, or the
// old one's again after SET_INTERFACE failed: its stop() fails the change it
// had already made, and it still holds those endpoints as it frees the device.
static void alt_stopped(void) {
    for (size_t back = 0; back < 2; back++) {
        struct tendril_hc *hc = start();
        struct tendril_interface *intf = interface0(hc);
        struct op op = { false, 0 };
        if (intf == NULL) {
            return;
        }
        struct model_rule *r = rule(&loop.device, INTF_OUT, TENDRIL_REQ_SET_INTERFACE, 1, 1, 0);
        r->status = TENDRIL_ERR_STALL;
        CHECK(tendril_interface_set_alt(intf, 1, op_done, &op) == TENDRIL_OK);
        if (back != 0) {
            CHECK(fake_hc_run_until(hc, rule_seen, r, 1000));
        }
        fake_hc_remove(hc);
        CHECK(op.done && op.status == TENDRIL_ERR_NO_DEVICE);
        model_rules_clear();
        loop.device.intercept = NULL;
    }
}

// A transfer submitted as the setting changes is refused, though the device's
// reset, asked for meanwhile, would have it wait: the change frees the
// endpoint it was given.
static void alt_parked(void) {
    struct tendril_hc *hc = start();
    struct tendril_interface *intf = interface0(hc);
    struct tendril_device *dev = device(hc);
    struct op op = { false, 0 };
    struct op reset = { false, 0 };
    if (intf == NULL || dev == NULL) {
        return;
    }
    CHECK(finish(hc, &op, tendril_interface_set_alt(intf, 1, op_done, &op)) == TENDRIL_OK);
    struct tendril_endpoint *in = endpoint(intf, 0x81);
    CHECK(tendril_interface_set_alt(intf, 0, op_done, &op) == TENDRIL_OK);
    CHECK(tendril_device_reset(dev, op_done, &reset) == TENDRIL_OK);
    if (in != NULL) {
        struct tendril_transfer xfer;
        tendril_transfer_init(&xfer, in);
        xfer.buffer = buf;
        xfer.length = 64;
        CHECK(tendril_transfer_submit(&xfer) == TENDRIL_ERR_BUSY);
    }
    CHECK(finish(hc, &op, TENDRIL_OK) == TENDRIL_OK);
    CHECK(fake_hc_run_until(hc, op_finished, &reset, 20000));
    fake_hc_remove(hc);
}

// A clear of the halt of an interface's control endpoint, which may overlap
// others, holds on to the endpoint as any clear does: a change of the
// interface's setting, which would free it, is refused meanwhile.
static uint8_t control_config[34];

static void alt_clearing(void) {
    static const uint8_t config[] = {
        9, TENDRIL_DT_CONFIGURATION, 34, 0, 1, 1, 0, 0x80, 50,
        9, TENDRIL_DT_INTERFACE, 0, 0, 1, TENDRIL_CLASS_VENDOR, 0, 0, 0,
        7, TENDRIL_DT_ENDPOINT, 0x01, TENDRIL_ENDPOINT_XFER_CONTROL, 64, 0, 0,
        9, TENDRIL_DT_INTERFACE, 0, 1, 0, TENDRIL_CLASS_VENDOR, 0, 0, 0
    };
    model_loop_init(&loop, TENDRIL_SPEED_HIGH);
    memcpy(control_config, config, sizeof(config));
    loop.configs[0] = control_config;
    loop.device.num_configs = 1;
    loop.device_desc[17] = 1;
    struct tendril_hc *hc = fake_hc_add(1);
    if (hc == NULL) {
        return;
    }
    fake_hc_plug(hc, 1, &loop.device);
    struct tendril_interface *intf = interface0(hc);
    struct tendril_endpoint *ep = endpoint(intf, 0x01);
    struct op clear = { false, 0 };
    struct op op = { false, 0 };
    if (ep != NULL) {
        struct model_rule *r = rule(
            &loop.device, EP_OUT, TENDRIL_REQ_CLEAR_FEATURE, -1, SIZE_MAX, MODEL_PENDING
        );
        CHECK(tendril_endpoint_clear_halt(ep, op_done, &clear) == TENDRIL_OK);
        CHECK(fake_hc_run_until(hc, rule_seen, r, 1000));
        CHECK(tendril_interface_set_alt(intf, 1, op_done, &op) == TENDRIL_ERR_BUSY);
        r->status = TENDRIL_OK;
        CHECK(finish(hc, &clear, TENDRIL_OK) == TENDRIL_OK);
        model_rules_clear();
        loop.device.intercept = NULL;
        CHECK(finish(hc, &op, tendril_interface_set_alt(intf, 1, op_done, &op)) == TENDRIL_OK);
    }
    fake_hc_remove(hc);
}

// The controller fails to drop the endpoints of a configuration that goes, at
// once or later, as the configuration changes or as one that failed to be set
// is undone: it still holds them as it frees the device, so they stay.
static void drop_refused(void) {
    static const struct {
        size_t call;
        bool async;
        bool set_fails;
    } variants[] = {
        { 1, false, false }, { 1, true, false }, { 3, false, true }, { 3, true, true }
    };
    for (size_t v = 0; v < sizeof(variants) / sizeof(variants[0]); v++) {
        struct tendril_hc *hc = start();
        struct tendril_device *dev = device(hc);
        if (dev == NULL) {
            return;
        }
        // Configuration 2 has an endpoint in its first setting.
        struct op op = { false, 0 };
        uint8_t value = 2;
        if (variants[v].set_fails) {
            uint8_t type = TENDRIL_DIR_OUT | TENDRIL_TYPE_STANDARD | TENDRIL_RECIP_DEVICE;
            rule(&loop.device, type, TENDRIL_REQ_SET_CONFIGURATION, 2, 1, TENDRIL_ERR_STALL);
        } else {
            int set = tendril_device_set_configuration(dev, 2, op_done, &op);
            CHECK(finish(hc, &op, set) == TENDRIL_OK);
            value = 1;
        }
        fake_hc_fail_op(
            FAKE_HC_OP_CONFIGURE, variants[v].call, 1, TENDRIL_ERR_NO_MEMORY, variants[v].async
        );
        op.done = false;
        int st = finish(hc, &op, tendril_device_set_configuration(dev, value, op_done, &op));
        CHECK(st != TENDRIL_OK);
        fake_hc_fail_op(FAKE_HC_OP_CONFIGURE, 0, 0, TENDRIL_OK, false);
        model_rules_clear();
        fake_hc_plug(hc, 1, NULL);
        fake_hc_run(hc, 100);
        fake_hc_remove(hc);
    }
}

// SET_INTERFACE refused: by a device of one setting, which may; by one of
// more, which keeps its old setting, the controller going back to it and the
// device's toggles reset, each clear going on past one that fails; or as the
// controller refuses to go back, the new setting's endpoints closed.
static uint8_t alt_config[71];

static void alt_device(void) {
    static const uint8_t config[] = {
        9, TENDRIL_DT_CONFIGURATION, 71, 0, 2, 1, 0, 0x80, 50,
        9, TENDRIL_DT_INTERFACE, 1, 0, 1, TENDRIL_CLASS_VENDOR, 0, 0, 0,
        7, TENDRIL_DT_ENDPOINT, 0x85, TENDRIL_ENDPOINT_XFER_BULK, 0x00, 0x02, 0,
        9, TENDRIL_DT_INTERFACE, 0, 0, 4, TENDRIL_CLASS_VENDOR, 0, 0, 0,
        7, TENDRIL_DT_ENDPOINT, 0x81, TENDRIL_ENDPOINT_XFER_BULK, 0x00, 0x02, 0,
        7, TENDRIL_DT_ENDPOINT, 0x83, TENDRIL_ENDPOINT_XFER_INT, 8, 0, 4,
        7, TENDRIL_DT_ENDPOINT, 0x84, TENDRIL_ENDPOINT_XFER_ISOC, 64, 0, 1,
        7, TENDRIL_DT_ENDPOINT, 0x85, TENDRIL_ENDPOINT_XFER_BULK, 0x00, 0x02, 0,
        9, TENDRIL_DT_INTERFACE, 0, 1, 0, TENDRIL_CLASS_VENDOR, 0, 0, 0
    };
    memcpy(alt_config, config, sizeof(config));
}

static void alt_restores(void) {
    model_loop_init(&loop, TENDRIL_SPEED_HIGH);
    alt_device();
    loop.configs[0] = alt_config;
    loop.device.num_configs = 1;
    loop.device_desc[17] = 1;
    struct tendril_hc *hc = fake_hc_add(1);
    if (hc == NULL) {
        return;
    }
    fake_hc_plug(hc, 1, &loop.device);
    struct op op = { false, 0 };
    struct tendril_interface *intf = interface0(hc);
    struct tendril_interface *other = NULL;
    struct tendril_device *dev = device(hc);
    if (intf == NULL || dev == NULL) {
        fake_hc_remove(hc);
        return;
    }
    other = tendril_device_find_interface(dev, 1);
    // One setting: a stall is no refusal.
    rule(&loop.device, INTF_OUT, TENDRIL_REQ_SET_INTERFACE, 0, 1, TENDRIL_ERR_STALL);
    CHECK(finish(hc, &op, tendril_interface_set_alt(other, 0, op_done, &op)) == TENDRIL_OK);
    // Refused: the old setting back, its bulk and interrupt endpoints cleared,
    // 0x85 not, being another interface's.
    struct model_rule *r = rule(&loop.device, INTF_OUT, TENDRIL_REQ_SET_INTERFACE, 1, 1, 0);
    r->status = TENDRIL_ERR_STALL;
    struct model_rule *clears = rule(
        &loop.device, EP_OUT, TENDRIL_REQ_CLEAR_FEATURE, -1, SIZE_MAX, MODEL_PASS
    );
    int st = finish(hc, &op, tendril_interface_set_alt(intf, 1, op_done, &op));
    CHECK(st == TENDRIL_ERR_STALL && tendril_interface_num_endpoints(intf) == 4);
    CHECK(tendril_interface_descriptor(intf)->alternate_setting == 0 && clears->seen == 2);
    // The first clear refused by the controller.
    r = rule(&loop.device, INTF_OUT, TENDRIL_REQ_SET_INTERFACE, 1, 1, TENDRIL_ERR_STALL);
    CHECK(tendril_interface_set_alt(intf, 1, op_done, &op) == TENDRIL_OK);
    CHECK(fake_hc_run_until(hc, rule_used, r, 1000));
    fake_hc_fail_op(FAKE_HC_OP_SUBMIT, 1, 1, TENDRIL_ERR_IO, false);
    clears->seen = 0;
    CHECK(finish(hc, &op, TENDRIL_OK) == TENDRIL_ERR_STALL && clears->seen == 1);
    // The request refused by the controller.
    CHECK(tendril_interface_set_alt(intf, 1, op_done, &op) == TENDRIL_OK);
    fake_hc_fail_op(FAKE_HC_OP_SUBMIT, 1, 1, TENDRIL_ERR_IO, false);
    CHECK(finish(hc, &op, TENDRIL_OK) == TENDRIL_ERR_IO);
    // Going back refused, at once and later, from a setting with endpoints and
    // from one without: the new setting's endpoints are dropped, which the
    // controller may refuse too, leaving the interface in the new setting, its
    // endpoints open, as the controller has them.
    for (size_t i = 0; i < 4; i++) {
        rule(&loop.device, INTF_OUT, TENDRIL_REQ_SET_INTERFACE, -1, 1, TENDRIL_ERR_STALL);
        fake_hc_fail_op(FAKE_HC_OP_CONFIGURE, 2, i == 3 ? 2 : 1, TENDRIL_ERR_IO, i == 1);
        uint8_t target = i == 2 ? 1 : 0;
        st = finish(hc, &op, tendril_interface_set_alt(intf, target, op_done, &op));
        CHECK(st == TENDRIL_ERR_STALL);
        if (i == 3) {
            struct tendril_endpoint *kept = endpoint(intf, 0x81);
            CHECK(kept != NULL && kept->open);
        }
        model_rules_clear();
        loop.device.intercept = NULL;
        CHECK(finish(hc, &op, tendril_interface_set_alt(intf, 0, op_done, &op)) == TENDRIL_OK);
    }
    fake_hc_remove(hc);
}

// Halts

static void halts(void) {
    struct tendril_hc *hc = start();
    struct tendril_interface *intf = interface0(hc);
    struct tendril_device *dev = device(hc);
    struct op op = { false, 0 };
    if (intf == NULL || dev == NULL) {
        return;
    }
    CHECK(finish(hc, &op, tendril_interface_set_alt(intf, 1, op_done, &op)) == TENDRIL_OK);
    struct tendril_endpoint *in = endpoint(intf, 0x81);
    // A transfer queued on an endpoint not halted, or a clear under way.
    struct tendril_transfer xfer;
    bool done;
    submit(&xfer, in, &done);
    CHECK(tendril_endpoint_clear_halt(in, op_done, &op) == TENDRIL_ERR_BUSY);
    tendril_transfer_cancel(&xfer);
    CHECK(fake_hc_run_until(hc, flag_set, &done, 1000));
    CHECK(tendril_endpoint_clear_halt(in, op_done, &op) == TENDRIL_OK);
    struct op second = { false, 0 };
    CHECK(tendril_endpoint_clear_halt(in, op_done, &second) == TENDRIL_ERR_BUSY);
    // A transfer while the clear is under way, which resets the toggle under
    // it.
    tendril_transfer_init(&xfer, in);
    xfer.buffer = buf;
    xfer.length = 64;
    CHECK(tendril_transfer_submit(&xfer) == TENDRIL_ERR_HALTED);
    CHECK(finish(hc, &op, TENDRIL_OK) == TENDRIL_OK);
    // Endpoint 0, whose own request goes, as do the transfers meanwhile.
    struct tendril_endpoint *ep0 = tendril_device_ep0(dev);
    op.done = false;
    CHECK(tendril_endpoint_clear_halt(ep0, op_done, &op) == TENDRIL_OK);
    size_t actual;
    int st = tendril_control(dev, STD_IN, TENDRIL_REQ_GET_STATUS, 0, 0, buf, 2, &actual, 1000);
    CHECK(st == TENDRIL_OK && actual == 2);
    CHECK(fake_hc_run_until(hc, op_finished, &op, 1000) && op.status == TENDRIL_OK);
    // Refused by the device, the controller's reset of the endpoint failing at
    // once or later, the request refused, no memory, while the configuration
    // changes, and on a dead controller.
    rule(&loop.device, EP_OUT, TENDRIL_REQ_CLEAR_FEATURE, -1, 1, TENDRIL_ERR_STALL);
    CHECK(finish(hc, &op, tendril_endpoint_clear_halt(in, op_done, &op)) == TENDRIL_ERR_STALL);
    fake_hc_fail_op(FAKE_HC_OP_ENDPOINT_RESET, 1, 1, TENDRIL_ERR_IO, false);
    CHECK(finish(hc, &op, tendril_endpoint_clear_halt(in, op_done, &op)) == TENDRIL_ERR_IO);
    fake_hc_fail_op(FAKE_HC_OP_ENDPOINT_RESET, 1, 1, TENDRIL_ERR_IO, true);
    CHECK(finish(hc, &op, tendril_endpoint_clear_halt(in, op_done, &op)) == TENDRIL_ERR_IO);
    fake_hc_fail_op(FAKE_HC_OP_SUBMIT, 1, 1, TENDRIL_ERR_IO, false);
    CHECK(tendril_endpoint_clear_halt(in, op_done, &op) == TENDRIL_ERR_IO);
    glue_fail_alloc(1);
    CHECK(tendril_endpoint_clear_halt(in, op_done, &op) == TENDRIL_ERR_NO_MEMORY);
    CHECK(tendril_device_set_configuration(dev, 1, op_done, &op) == TENDRIL_OK);
    CHECK(tendril_endpoint_clear_halt(in, op_done, &second) == TENDRIL_ERR_BUSY);
    CHECK(finish(hc, &op, TENDRIL_OK) == TENDRIL_OK);
    // The controller dies as the request completes, before the endpoint is
    // reset; it is started again, and the device comes back.
    intf = interface0(hc);
    CHECK(finish(hc, &op, tendril_interface_set_alt(intf, 1, op_done, &op)) == TENDRIL_OK);
    in = endpoint(intf, 0x81);
    CHECK(tendril_endpoint_clear_halt(in, op_done, &op) == TENDRIL_OK);
    fake_hc_fail(hc);
    CHECK(finish(hc, &op, TENDRIL_OK) == TENDRIL_ERR_NO_DEVICE);
    CHECK(device(hc) != NULL);
    fake_hc_remove(hc);
}

// A halt cleared with transfers queued behind it: the clear waits for them to
// be retired.
static void halt_waits(void) {
    struct tendril_hc *hc = start();
    struct tendril_interface *intf = interface0(hc);
    struct op op = { false, 0 };
    if (intf == NULL) {
        return;
    }
    CHECK(finish(hc, &op, tendril_interface_set_alt(intf, 1, op_done, &op)) == TENDRIL_OK);
    struct tendril_endpoint *in = endpoint(intf, 0x81);
    fake_hc_retire_later(true);
    loop.device.halted |= model_halt_bit(0x81);
    struct tendril_transfer first;
    struct tendril_transfer second;
    bool first_done;
    bool second_done;
    submit(&first, in, &first_done);
    submit(&second, in, &second_done);
    CHECK(fake_hc_run_until(hc, flag_set, &first_done, 1000));
    CHECK(first.status == TENDRIL_ERR_STALL && !second_done);
    CHECK(tendril_endpoint_clear_halt(in, op_done, &op) == TENDRIL_OK);
    CHECK(finish(hc, &op, TENDRIL_OK) == TENDRIL_OK && second.status == TENDRIL_ERR_HALTED);
    // The same, the clear's request then refused.
    loop.device.halted |= model_halt_bit(0x81);
    submit(&first, in, &first_done);
    submit(&second, in, &second_done);
    CHECK(fake_hc_run_until(hc, flag_set, &first_done, 1000));
    CHECK(tendril_endpoint_clear_halt(in, op_done, &op) == TENDRIL_OK);
    fake_hc_fail_op(FAKE_HC_OP_SUBMIT, 1, 1, TENDRIL_ERR_IO, false);
    CHECK(finish(hc, &op, TENDRIL_OK) == TENDRIL_ERR_IO);
    // Two behind the halt, retired together: the clear waits for the last.
    CHECK(finish(hc, &op, tendril_endpoint_clear_halt(in, op_done, &op)) == TENDRIL_OK);
    loop.device.halted |= model_halt_bit(0x81);
    struct tendril_transfer third;
    bool third_done;
    submit(&first, in, &first_done);
    submit(&second, in, &second_done);
    submit(&third, in, &third_done);
    CHECK(fake_hc_run_until(hc, flag_set, &first_done, 1000));
    CHECK(tendril_endpoint_clear_halt(in, op_done, &op) == TENDRIL_OK);
    CHECK(finish(hc, &op, TENDRIL_OK) == TENDRIL_OK);
    CHECK(second.status == TENDRIL_ERR_HALTED && third.status == TENDRIL_ERR_HALTED);
    // A reset asked for while the clear waits, which takes the halt away: the
    // clear ends without its request.
    loop.device.halted |= model_halt_bit(0x81);
    submit(&first, in, &first_done);
    submit(&second, in, &second_done);
    CHECK(fake_hc_run_until(hc, flag_set, &first_done, 1000));
    struct op reset = { false, 0 };
    op.done = false;
    CHECK(tendril_endpoint_clear_halt(in, op_done, &op) == TENDRIL_OK);
    CHECK(tendril_device_reset(device(hc), op_done, &reset) == TENDRIL_OK);
    CHECK(fake_hc_run_until(hc, op_finished, &reset, 1000) && reset.status == TENDRIL_OK);
    CHECK(op.done && op.status == TENDRIL_ERR_RESET);
    fake_hc_remove(hc);
}
// Configuration changes

// Refused before they start: during enumeration, of a hub, of more power than
// the port has, no memory, suspended; then each step failing, the device left
// unconfigured.
static void configuration_changes(void) {
    model_loop_init(&loop, TENDRIL_SPEED_HIGH);
    // Configuration 2 draws 502 mA.
    loop.config2[8] = 251;
    rule(&loop.device, STD_IN, TENDRIL_REQ_GET_DESCRIPTOR, 0x0100, SIZE_MAX, MODEL_PENDING);
    struct tendril_hc *hc = fake_hc_add(1);
    if (hc == NULL) {
        return;
    }
    fake_hc_plug(hc, 1, &loop.device);
    fake_hc_run(hc, 1000);
    struct op op = { false, 0 };
    struct tendril_device *dev = tendril_hc_port_device(hc, 1);
    int st = dev != NULL ? tendril_device_set_configuration(dev, 1, op_done, &op) : NEVER;
    CHECK(st == TENDRIL_ERR_BUSY);
    model_rules_clear();
    loop.device.intercept = NULL;
    dev = device(hc);
    if (dev == NULL) {
        fake_hc_remove(hc);
        return;
    }
    CHECK(tendril_device_set_configuration(dev, 2, op_done, &op) == TENDRIL_ERR_NO_POWER);
    glue_fail_alloc(1);
    CHECK(tendril_device_set_configuration(dev, 1, op_done, &op) == TENDRIL_ERR_NO_MEMORY);
    CHECK(finish(hc, &op, tendril_device_suspend(dev, false, op_done, &op)) == TENDRIL_OK);
    CHECK(tendril_device_set_configuration(dev, 1, op_done, &op) == TENDRIL_ERR_SUSPENDED);
    CHECK(finish(hc, &op, tendril_device_resume(dev, op_done, &op)) == TENDRIL_OK);
    CHECK(tendril_device_set_configuration(dev, 1, op_done, &op) == TENDRIL_OK);
    struct op second = { false, 0 };
    CHECK(tendril_device_set_configuration(dev, 1, op_done, &second) == TENDRIL_ERR_BUSY);
    CHECK(finish(hc, &op, TENDRIL_OK) == TENDRIL_OK);
    // A transfer outstanding, cancelled, that the change waits for.
    struct tendril_interface *intf = interface0(hc);
    CHECK(finish(hc, &op, tendril_interface_set_alt(intf, 1, op_done, &op)) == TENDRIL_OK);
    struct tendril_transfer xfer;
    bool done;
    submit(&xfer, endpoint(intf, 0x81), &done);
    CHECK(finish(hc, &op, tendril_device_set_configuration(dev, 1, op_done, &op)) == 0);
    CHECK(done && xfer.status == TENDRIL_ERR_CANCELLED);
    // The steps failing: SET_CONFIGURATION(0) refused by the controller; the
    // old endpoints' drop, and the new ones' setup, refused at once and later;
    // no memory for the new interfaces; SET_CONFIGURATION refused, the new
    // endpoints then dropped, or the controller refusing that too.
    static const struct {
        int op;
        size_t n;
        size_t count;
        bool async;
    } steps[] = {
        { FAKE_HC_OP_SUBMIT, 1, 1, false },
        { FAKE_HC_OP_CONFIGURE, 1, 1, false },
        { FAKE_HC_OP_CONFIGURE, 1, 1, true },
        { FAKE_HC_OP_CONFIGURE, 2, 1, false },
        { FAKE_HC_OP_CONFIGURE, 2, 1, true }
    };
    for (size_t i = 0; i < sizeof(steps) / sizeof(steps[0]); i++) {
        fake_hc_fail_op(steps[i].op, steps[i].n, steps[i].count, TENDRIL_ERR_IO, steps[i].async);
        CHECK(finish(hc, &op, tendril_device_set_configuration(dev, 1, op_done, &op)) != 0);
        CHECK(finish(hc, &op, tendril_device_set_configuration(dev, 1, op_done, &op)) == 0);
    }
    for (size_t i = 0; i < 3; i++) {
        rule(&loop.device, STD_OUT, TENDRIL_REQ_SET_CONFIGURATION, 1, 1, TENDRIL_ERR_STALL);
        if (i != 0) {
            fake_hc_fail_op(FAKE_HC_OP_CONFIGURE, 3, 1, TENDRIL_ERR_IO, i == 2);
        }
        st = finish(hc, &op, tendril_device_set_configuration(dev, 1, op_done, &op));
        CHECK(st == TENDRIL_ERR_STALL && tendril_device_active_config(dev) == NULL);
        CHECK(finish(hc, &op, tendril_device_set_configuration(dev, 1, op_done, &op)) == 0);
    }
    // The controller dead: it is started again, the device enumerated anew.
    hc->dead = true;
    CHECK(tendril_device_set_configuration(dev, 1, op_done, &op) == TENDRIL_OK);
    CHECK(finish(hc, &op, TENDRIL_OK) == TENDRIL_ERR_NO_DEVICE);
    dev = device(hc);
    if (dev == NULL) {
        fake_hc_remove(hc);
        return;
    }
    tendril_device_ref(dev);
    fake_hc_plug(hc, 1, NULL);
    fake_hc_run(hc, 100);
    CHECK(tendril_device_set_configuration(dev, 1, op_done, &op) == TENDRIL_ERR_NO_DEVICE);
    tendril_device_unref(dev);
    fake_hc_remove(hc);
}

// Resets

// Refused at once: a hub, a device still being enumerated, suspended, busy,
// gone, no memory.
static struct model_hub hub;

static void reset_refusals(void) {
    struct tendril_hc *hc = start();
    struct tendril_device *dev = device(hc);
    struct op op = { false, 0 };
    if (dev == NULL) {
        return;
    }
    glue_fail_alloc(1);
    CHECK(tendril_device_reset(dev, op_done, &op) == TENDRIL_ERR_NO_MEMORY);
    CHECK(finish(hc, &op, tendril_device_suspend(dev, false, op_done, &op)) == TENDRIL_OK);
    CHECK(tendril_device_reset(dev, op_done, &op) == TENDRIL_ERR_SUSPENDED);
    CHECK(finish(hc, &op, tendril_device_resume(dev, op_done, &op)) == TENDRIL_OK);
    CHECK(tendril_device_set_configuration(dev, 1, op_done, &op) == TENDRIL_OK);
    CHECK(tendril_device_reset(dev, op_done, &op) == TENDRIL_ERR_BUSY);
    CHECK(finish(hc, &op, TENDRIL_OK) == TENDRIL_OK);
    tendril_device_ref(dev);
    fake_hc_plug(hc, 1, NULL);
    fake_hc_run(hc, 100);
    CHECK(tendril_device_reset(dev, op_done, &op) == TENDRIL_ERR_NO_DEVICE);
    tendril_device_unref(dev);
    // A hub, and a device whose enumeration is under way.
    model_hub_init(&hub, 2, TENDRIL_SPEED_HIGH);
    rule(&loop.device, STD_IN, TENDRIL_REQ_GET_DESCRIPTOR, 0x0100, SIZE_MAX, MODEL_PENDING);
    model_hub_plug(&hub, 1, &loop.device);
    fake_hc_plug(hc, 1, &hub.device);
    fake_hc_run(hc, 3000);
    struct tendril_device *h = tendril_hc_port_device(hc, 1);
    CHECK(h != NULL && tendril_device_reset(h, op_done, &op) == TENDRIL_ERR_UNSUPPORTED);
    CHECK(h != NULL && tendril_device_set_configuration(h, 1, op_done, &op) == TENDRIL_ERR_BUSY);
    dev = h != NULL ? tendril_device_child(h, 1) : NULL;
    CHECK(dev != NULL && tendril_device_reset(dev, op_done, &op) == TENDRIL_ERR_BUSY);
    fake_hc_remove(hc);
}

// Each step of a reset failing: the device is then taken away and enumerated
// anew.
static uint8_t other_serial_device[18];

static void reset_steps(void) {
    struct tendril_hc *hc = start();
    struct op op = { false, 0 };
    static const uint8_t short_desc[] = { 18, TENDRIL_DT_DEVICE, 0, 2 };
    static const uint8_t bad_serial[] = { 4, TENDRIL_DT_DEVICE, 0x41, 0 };
    static const uint8_t other_serial[] = { 4, TENDRIL_DT_STRING, 0x34, 0 };
    for (size_t i = 0; i < 13; i++) {
        struct tendril_device *dev = device(hc);
        if (dev == NULL) {
            break;
        }
        struct model_rule *r = NULL;
        switch (i) {
            case 0: {
                fake_hc_fail_op(FAKE_HC_OP_CONFIGURE, 1, 1, TENDRIL_ERR_IO, true);
                break;
            }
            case 1: {
                fake_hc_fail_op(FAKE_HC_OP_EP0_UPDATE, 1, 1, TENDRIL_ERR_IO, true);
                break;
            }
            case 2: {
                rule(&loop.device, STD_OUT, TENDRIL_REQ_SET_ADDRESS, -1, 1, TENDRIL_ERR_NO_DEVICE);
                break;
            }
            case 3: {
                fake_hc_fail_op(FAKE_HC_OP_EP0_UPDATE, 2, 1, TENDRIL_ERR_IO, true);
                break;
            }
            case 4: {
                rule(
                    &loop.device, STD_IN, TENDRIL_REQ_GET_DESCRIPTOR, 0x0100, 1, TENDRIL_ERR_STALL
                );
                break;
            }
            case 5: {
                r = rule(&loop.device, STD_IN, TENDRIL_REQ_GET_DESCRIPTOR, 0x0100, 1, 0);
                r->reply = short_desc;
                r->reply_size = sizeof(short_desc);
                break;
            }
            case 6: {
                memcpy(other_serial_device, loop.device_desc, 18);
                other_serial_device[12] = 0x02;
                r = rule(&loop.device, STD_IN, TENDRIL_REQ_GET_DESCRIPTOR, 0x0100, 1, 0);
                r->reply = other_serial_device;
                r->reply_size = 18;
                break;
            }
            case 7: {
                rule(
                    &loop.device, STD_IN, TENDRIL_REQ_GET_DESCRIPTOR, 0x0303, 1, TENDRIL_ERR_STALL
                );
                break;
            }
            case 8: {
                r = rule(&loop.device, STD_IN, TENDRIL_REQ_GET_DESCRIPTOR, 0x0303, 1, 0);
                r->reply = bad_serial;
                r->reply_size = sizeof(bad_serial);
                break;
            }
            case 9: {
                r = rule(&loop.device, STD_IN, TENDRIL_REQ_GET_DESCRIPTOR, 0x0303, 1, 0);
                r->reply = other_serial;
                r->reply_size = sizeof(other_serial);
                break;
            }
            case 10: {
                fake_hc_fail_op(FAKE_HC_OP_CONFIGURE, 2, 1, TENDRIL_ERR_IO, true);
                break;
            }
            case 11: {
                rule(
                    &loop.device, STD_OUT, TENDRIL_REQ_SET_CONFIGURATION, -1, 1, TENDRIL_ERR_STALL
                );
                break;
            }
            default: {
                // An alternate setting refused again, the interface having
                // two.
                struct tendril_interface *intf = interface0(hc);
                CHECK(finish(hc, &op, tendril_interface_set_alt(intf, 1, op_done, &op)) == 0);
                rule(&loop.device, INTF_OUT, TENDRIL_REQ_SET_INTERFACE, 1, 1, TENDRIL_ERR_STALL);
                break;
            }
        }
        // The endpoints' drop refused leaves the device as it was; every later
        // step's failure takes it away.
        int st = finish(hc, &op, tendril_device_reset(dev, op_done, &op));
        CHECK(st == (i == 0 ? TENDRIL_ERR_IO : TENDRIL_ERR_NO_DEVICE));
        if (st != (i == 0 ? TENDRIL_ERR_IO : TENDRIL_ERR_NO_DEVICE)) {
            printf("reset step %zu: %d\n", i, st);
        }
        model_rules_clear();
        loop.device.intercept = NULL;
    }
    // The controller's endpoint drop refused at once.
    struct tendril_device *dev = device(hc);
    if (dev != NULL) {
        fake_hc_fail_op(FAKE_HC_OP_CONFIGURE, 1, 1, TENDRIL_ERR_IO, false);
        CHECK(finish(hc, &op, tendril_device_reset(dev, op_done, &op)) == TENDRIL_ERR_IO);
        // The reset's descriptor read, after SET_ADDRESS, refused by the
        // controller.
        fake_hc_fail_op(FAKE_HC_OP_SUBMIT, 2, 1, TENDRIL_ERR_IO, false);
        CHECK(finish(hc, &op, tendril_device_reset(dev, op_done, &op)) == TENDRIL_ERR_NO_DEVICE);
    }
    fake_hc_remove(hc);
}

// A device without a serial number, and one left unconfigured, reset; one of a
// single setting that stalls SET_INTERFACE, which it may.
static void reset_variants(void) {
    model_loop_init(&loop, TENDRIL_SPEED_HIGH);
    loop.device_desc[16] = 0;
    struct tendril_hc *hc = fake_hc_add(1);
    if (hc == NULL) {
        return;
    }
    fake_hc_plug(hc, 1, &loop.device);
    struct tendril_device *dev = device(hc);
    struct op op = { false, 0 };
    if (dev != NULL) {
        CHECK(tendril_device_serial(dev) == NULL);
        CHECK(finish(hc, &op, tendril_device_reset(dev, op_done, &op)) == TENDRIL_OK);
        CHECK(finish(hc, &op, tendril_device_set_configuration(dev, 0, op_done, &op)) == 0);
        CHECK(finish(hc, &op, tendril_device_reset(dev, op_done, &op)) == TENDRIL_OK);
        CHECK(tendril_device_active_config(dev) == NULL);
        CHECK(finish(hc, &op, tendril_device_set_configuration(dev, 1, op_done, &op)) == 0);
    }
    fake_hc_remove(hc);
}

// Strings

static void string_reads(void) {
    struct tendril_hc *hc = start();
    struct tendril_device *dev = device(hc);
    struct op op = { false, 0 };
    char text[16];
    if (dev == NULL) {
        return;
    }
    // Into no room, refused by the controller, no memory, not a string, while
    // the configuration changes, and with no language read.
    CHECK(finish(hc, &op, tendril_device_read_string(dev, 1, text, 0, op_done, &op)) == 0);
    fake_hc_fail_op(FAKE_HC_OP_SUBMIT, 1, 1, TENDRIL_ERR_IO, false);
    CHECK(tendril_device_read_string(dev, 1, text, sizeof(text), op_done, &op) == TENDRIL_ERR_IO);
    glue_fail_alloc(1);
    int st = tendril_device_read_string(dev, 1, text, sizeof(text), op_done, &op);
    CHECK(st == TENDRIL_ERR_NO_MEMORY);
    static const uint8_t wrong[] = { 4, TENDRIL_DT_DEVICE, 0x41, 0 };
    struct model_rule *r = rule(&loop.device, STD_IN, TENDRIL_REQ_GET_DESCRIPTOR, 0x0301, 1, 0);
    r->reply = wrong;
    r->reply_size = sizeof(wrong);
    st = finish(hc, &op, tendril_device_read_string(dev, 1, text, sizeof(text), op_done, &op));
    CHECK(st == TENDRIL_ERR_PROTOCOL);
    CHECK(tendril_device_set_configuration(dev, 1, op_done, &op) == TENDRIL_OK);
    st = tendril_device_read_string(dev, 1, text, sizeof(text), op_done, NULL);
    CHECK(st == TENDRIL_ERR_BUSY);
    CHECK(finish(hc, &op, TENDRIL_OK) == TENDRIL_OK);
    dev->langid = 0;
    st = finish(hc, &op, tendril_device_read_string(dev, 1, text, sizeof(text), op_done, &op));
    CHECK(st == TENDRIL_OK && strcmp(text, "Tendril") == 0);
    // The device goes as its string is read.
    fake_hc_absent_silent(true);
    rule(&loop.device, STD_IN, TENDRIL_REQ_GET_DESCRIPTOR, 0x0301, SIZE_MAX, MODEL_PENDING);
    CHECK(tendril_device_read_string(dev, 1, text, sizeof(text), op_done, &op) == TENDRIL_OK);
    fake_hc_plug(hc, 1, NULL);
    CHECK(finish(hc, &op, TENDRIL_OK) == TENDRIL_ERR_NO_DEVICE);
    fake_hc_remove(hc);
}

static const struct check_case cases[] = {
    { "alt_refusals", alt_refusals },
    { "alt_changing", alt_changing },
    { "alt_gone", alt_gone },
    { "alt_stopped", alt_stopped },
    { "alt_parked", alt_parked },
    { "alt_clearing", alt_clearing },
    { "drop_refused", drop_refused },
    { "alt_restores", alt_restores },
    { "halts", halts },
    { "halt_waits", halt_waits },
    { "configuration_changes", configuration_changes },
    { "reset_refusals", reset_refusals },
    { "reset_steps", reset_steps },
    { "reset_variants", reset_variants },
    { "string_reads", string_reads }
};

int main(int argc, char **argv) {
    return check_main(argc, argv, cases, sizeof(cases) / sizeof(struct check_case));
}
