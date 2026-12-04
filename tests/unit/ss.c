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

// SuperSpeed: root ports whose links train by themselves, fail, or are left
// disabled, devices with endpoint companions, streams, functions to suspend,
// and a BOS, and SuperSpeed hubs.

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

// Interface 0: bulk IN 0x81 and OUT 0x02 with streams, interrupt IN 0x83,
// isochronous IN 0x84 of three bursts, and 0x85 with a SuperSpeedPlus
// companion; interfaces 1 and 2, a function of their own, interrupt IN 0x86
// without a companion; interface 3, bulk IN 0x81 again.
struct ss_gadget {
    struct model_device device;
    uint8_t device_desc[18];
    uint8_t config[146];
    const uint8_t *configs[1];
    uint8_t bos[15];
    uint8_t fill;
    int answer;
    bool hold;
    // FUNCTION_SUSPEND requests seen, failed with `function_answer`, or left
    // unanswered.
    size_t functions;
    int function_answer;
    bool function_hold;
};

static const char *const ss_strings[] = { "Tendril", "SuperSpeed", "SS1" };

static struct ss_gadget g;
static struct model_loop loop;
static struct model_hub hub;

static int ss_transfer(
    struct model_device *model,
    uint8_t address,
    uint16_t stream,
    uint8_t *data,
    size_t length,
    size_t *actual
) {
    struct ss_gadget *d = model->ctx;
    (void)stream;
    if (d->hold) {
        return MODEL_PENDING;
    }
    if (d->answer != TENDRIL_OK) {
        return d->answer;
    }
    if ((address & 0x80) != 0) {
        size_t n = length < 32 ? length : 32;
        memset(data, d->fill, n);
        *actual = n;
        return TENDRIL_OK;
    }
    *actual = length;
    return TENDRIL_OK;
}

static int ss_control(
    struct model_device *model,
    const struct model_setup *setup,
    uint8_t *data,
    size_t length,
    size_t *actual
) {
    struct ss_gadget *d = model->ctx;
    (void)data;
    (void)length;
    (void)actual;
    if (setup->request_type == (TENDRIL_TYPE_STANDARD | TENDRIL_RECIP_INTERFACE)
     && setup->request == TENDRIL_REQ_SET_FEATURE
     && setup->value == TENDRIL_FEATURE_FUNCTION_SUSPEND) {
        d->functions++;
        if (d->function_hold) {
            return MODEL_PENDING;
        }
        return d->function_answer != TENDRIL_OK ? d->function_answer : TENDRIL_ERR_STALL;
    }
    return TENDRIL_ERR_STALL;
}

static const struct model_ops ss_ops = { ss_control, ss_transfer, NULL };

static void ss_gadget_init(struct ss_gadget *d) {
    memset(d, 0, sizeof(struct ss_gadget));
    static const uint8_t device[] = {
        18, TENDRIL_DT_DEVICE, 0x10, 0x03, 0, 0, 0, 9,
        0x34, 0x12, 0x00, 0x03, 0x00, 0x01, 1, 2, 3, 1
    };
    static const uint8_t config[] = {
        9, TENDRIL_DT_CONFIGURATION, 146, 0, 4, 1, 0, 0xa0, 50,
        9, TENDRIL_DT_INTERFACE, 0, 0, 5, TENDRIL_CLASS_VENDOR, 0, 0, 0,
        7, TENDRIL_DT_ENDPOINT, 0x81, TENDRIL_ENDPOINT_XFER_BULK, 0x00, 0x04, 0,
        6, TENDRIL_DT_SS_ENDPOINT_COMPANION, 3, 4, 0, 0,
        7, TENDRIL_DT_ENDPOINT, 0x02, TENDRIL_ENDPOINT_XFER_BULK, 0x00, 0x04, 0,
        6, TENDRIL_DT_SS_ENDPOINT_COMPANION, 20, 0x1f, 0, 0,
        7, TENDRIL_DT_ENDPOINT, 0x83, TENDRIL_ENDPOINT_XFER_INT, 8, 0, 4,
        6, TENDRIL_DT_SS_ENDPOINT_COMPANION, 0, 0, 8, 0,
        7, TENDRIL_DT_ENDPOINT, 0x84, TENDRIL_ENDPOINT_XFER_ISOC, 0x00, 0x04, 1,
        6, TENDRIL_DT_SS_ENDPOINT_COMPANION, 1, 2, 0x00, 0x18,
        7, TENDRIL_DT_ENDPOINT, 0x85, TENDRIL_ENDPOINT_XFER_ISOC, 0x00, 0x04, 1,
        6, TENDRIL_DT_SS_ENDPOINT_COMPANION, 0, 0x80, 0, 0,
        8, TENDRIL_DT_SSP_ISO_ENDPOINT_COMPANION, 0, 0, 0x00, 0x40, 0x00, 0x00,
        8, TENDRIL_DT_INTERFACE_ASSOCIATION, 1, 2, TENDRIL_CLASS_VENDOR, 0, 0, 0,
        9, TENDRIL_DT_INTERFACE, 1, 0, 1, TENDRIL_CLASS_VENDOR, 0, 0, 0,
        7, TENDRIL_DT_ENDPOINT, 0x86, TENDRIL_ENDPOINT_XFER_INT, 8, 0, 4,
        9, TENDRIL_DT_INTERFACE, 2, 0, 0, TENDRIL_CLASS_VENDOR, 0, 0, 0,
        9, TENDRIL_DT_INTERFACE, 3, 0, 1, TENDRIL_CLASS_VENDOR, 0, 0, 0,
        7, TENDRIL_DT_ENDPOINT, 0x81, TENDRIL_ENDPOINT_XFER_BULK, 0x00, 0x04, 0,
        6, TENDRIL_DT_SS_ENDPOINT_COMPANION, 0, 4, 0, 0
    };
    // A BOS of the SuperSpeed USB device capability (USB 3.2 revision 1.1,
    // Table 9-15).
    static const uint8_t bos[] = {
        5, TENDRIL_DT_BOS, 15, 0, 1,
        10, TENDRIL_DT_DEVICE_CAPABILITY, 3, 0, 0x0e, 0, 1, 10, 0xff, 0x07
    };
    memcpy(d->device_desc, device, sizeof(device));
    memcpy(d->config, config, sizeof(config));
    memcpy(d->bos, bos, sizeof(bos));
    d->configs[0] = d->config;
    d->fill = 0x5a;
    d->device.ops = &ss_ops;
    d->device.ctx = d;
    d->device.speed = TENDRIL_SPEED_SUPER;
    d->device.device = d->device_desc;
    d->device.configs = d->configs;
    d->device.num_configs = 1;
    d->device.strings = ss_strings;
    d->device.num_strings = 3;
    d->device.bos = d->bos;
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
    if (!fake_hc_run_until(hc, op_finished, op, 10000)) {
        return NEVER;
    }
    return op->status;
}

// Root port 1 SuperSpeed, port 2 USB 2.0.
static struct tendril_hc *add(struct fake_hc_options *options) {
    ss_gadget_init(&g);
    struct fake_hc_options defaults = { 0 };
    if (options == NULL) {
        options = &defaults;
    }
    options->superspeed = 1;
    struct tendril_hc *hc = fake_hc_add_with(2, options);
    CHECK(hc != NULL);
    return hc;
}

static bool attached(struct tendril_hc *hc) {
    return fake_hc_settle(hc, 10000) && tendril_hc_port_device(hc, 1) != NULL;
}

static struct tendril_hc *start(struct fake_hc_options *options) {
    struct tendril_hc *hc = add(options);
    if (hc != NULL) {
        fake_hc_plug(hc, 1, &g.device);
        CHECK(attached(hc));
    }
    return hc;
}

static struct tendril_endpoint *endpoint(struct tendril_device *dev, uint8_t intf, size_t i) {
    struct tendril_interface *it = tendril_device_find_interface(dev, intf);
    struct tendril_endpoint *ep = it != NULL ? tendril_interface_endpoint(it, i) : NULL;
    CHECK(ep != NULL);
    return ep;
}

static void enumeration(void) {
    struct tendril_hc *hc = start(NULL);
    struct tendril_device *dev = tendril_hc_port_device(hc, 1);
    if (dev != NULL) {
        CHECK(tendril_device_speed(dev) == TENDRIL_SPEED_SUPER);
        CHECK(tendril_endpoint_max_packet(tendril_device_ep0(dev)) == 512);
        const struct tendril_bos_descriptor *bos = tendril_device_bos(dev);
        CHECK(bos != NULL && tendril_le16(bos->total_length) == 15);
        struct tendril_endpoint *in = endpoint(dev, 0, 0);
        struct tendril_endpoint *out = endpoint(dev, 0, 1);
        struct tendril_endpoint *irq = endpoint(dev, 0, 2);
        struct tendril_endpoint *iso = endpoint(dev, 0, 3);
        struct tendril_endpoint *ssp = endpoint(dev, 0, 4);
        struct tendril_endpoint *bare = endpoint(dev, 1, 0);
        struct tendril_endpoint *twin = endpoint(dev, 3, 0);
        if (in != NULL && out != NULL && irq != NULL && iso != NULL && ssp != NULL && bare != NULL
         && twin != NULL) {
            CHECK(tendril_endpoint_companion(in) != NULL && in->max_burst == 3);
            CHECK(tendril_endpoint_max_streams(in) == 16);
            CHECK(tendril_endpoint_max_packet(in) == 1024);
            CHECK(out->max_burst == 15 && tendril_endpoint_max_streams(out) == 65536);
            CHECK(irq->max_esit_payload == 8 && irq->interval == 8);
            CHECK(iso->mult == 3 && iso->max_esit_payload == 6144);
            CHECK(ssp->ssp_companion != NULL && ssp->max_esit_payload == 16384);
            CHECK(bare->companion == NULL && bare->max_esit_payload == 8);
            // An endpoint of an address another interface has stays closed.
            CHECK(in->open && !twin->open);
        }
        struct tendril_interface *first = tendril_device_find_interface(dev, 1);
        struct tendril_interface *second = tendril_device_find_interface(dev, 2);
        CHECK(first != NULL && tendril_interface_association(first) != NULL);
        CHECK(second != NULL && tendril_interface_association(second) != NULL);
        CHECK(tendril_interface_association(tendril_device_find_interface(dev, 0)) == NULL);
    }
    fake_hc_remove(hc);
}

static void streams(void) {
    struct tendril_hc *hc = start(NULL);
    struct tendril_device *dev = tendril_hc_port_device(hc, 1);
    struct op op = { false, 0 };
    if (dev != NULL) {
        struct tendril_endpoint *eps[2] = { endpoint(dev, 0, 0), endpoint(dev, 0, 1) };
        size_t n = 8;
        CHECK(finish(hc, &op, tendril_endpoint_alloc_streams(eps, 2, &n, op_done, &op)) == 0);
        CHECK(n == 8 && eps[0]->streams == 8);
        // A transfer on a stream; one past the streams given.
        static uint8_t buf[64];
        struct tendril_transfer xfer;
        tendril_transfer_init(&xfer, eps[0]);
        xfer.buffer = buf;
        xfer.length = sizeof(buf);
        xfer.stream = 3;
        CHECK(tendril_transfer_run(&xfer) == TENDRIL_OK && buf[0] == 0x5a);
        xfer.stream = 9;
        CHECK(tendril_transfer_submit(&xfer) == TENDRIL_ERR_INVALID);
        // A stall on one stream halts none, and a clear goes ahead of the
        // other streams' transfers.
        g.answer = TENDRIL_ERR_STALL;
        xfer.stream = 1;
        CHECK(tendril_transfer_run(&xfer) == TENDRIL_ERR_STALL && !eps[0]->halted);
        g.answer = TENDRIL_OK;
        g.hold = true;
        struct tendril_transfer other;
        tendril_transfer_init(&other, eps[0]);
        other.buffer = buf;
        other.length = sizeof(buf);
        other.stream = 2;
        CHECK(tendril_transfer_submit(&other) == TENDRIL_OK);
        CHECK(finish(hc, &op, tendril_endpoint_clear_halt(eps[0], op_done, &op)) == 0);
        tendril_transfer_cancel(&other);
        fake_hc_run(hc, 10);
        g.hold = false;
        // Fewer granted than asked for.
        fake_hc_live_options()->max_streams = 4;
        n = 8;
        CHECK(finish(hc, &op, tendril_endpoint_alloc_streams(eps, 2, &n, op_done, &op)) == 0);
        CHECK(n == 4);
        // Refused: none asked for, no endpoints, an endpoint of no streams,
        // not bulk, closed, or another device's.
        n = 0;
        CHECK(tendril_endpoint_alloc_streams(eps, 2, &n, op_done, &op) == TENDRIL_ERR_INVALID);
        n = 4;
        CHECK(tendril_endpoint_alloc_streams(eps, 0, &n, op_done, &op) == TENDRIL_ERR_INVALID);
        struct tendril_endpoint *irq = endpoint(dev, 0, 2);
        struct tendril_endpoint *twin = endpoint(dev, 3, 0);
        int st = tendril_endpoint_alloc_streams(&irq, 1, &n, op_done, &op);
        CHECK(st == TENDRIL_ERR_UNSUPPORTED);
        CHECK(tendril_endpoint_alloc_streams(&twin, 1, &n, op_done, &op) == TENDRIL_ERR_INVALID);
        // The controller refuses at once, or later.
        fake_hc_fail_op(FAKE_HC_OP_ALLOC_STREAMS, 1, 1, TENDRIL_ERR_NO_MEMORY, false);
        n = 4;
        CHECK(tendril_endpoint_alloc_streams(eps, 2, &n, op_done, &op) == TENDRIL_ERR_NO_MEMORY);
        fake_hc_fail_op(FAKE_HC_OP_ALLOC_STREAMS, 1, 1, TENDRIL_ERR_NO_MEMORY, true);
        st = finish(hc, &op, tendril_endpoint_alloc_streams(eps, 2, &n, op_done, &op));
        CHECK(st == TENDRIL_ERR_NO_MEMORY);
        glue_fail_alloc(1);
        CHECK(tendril_endpoint_alloc_streams(eps, 2, &n, op_done, &op) == TENDRIL_ERR_NO_MEMORY);
        // Suspended, or changing configuration.
        CHECK(finish(hc, &op, tendril_device_suspend(dev, false, op_done, &op)) == 0);
        CHECK(tendril_endpoint_alloc_streams(eps, 2, &n, op_done, &op) == TENDRIL_ERR_SUSPENDED);
        CHECK(finish(hc, &op, tendril_device_resume(dev, op_done, &op)) == 0);
        CHECK(tendril_device_suspend(dev, false, op_done, &op) == TENDRIL_OK);
        CHECK(tendril_endpoint_alloc_streams(eps, 2, &n, op_done, &op) == TENDRIL_ERR_BUSY);
        CHECK(finish(hc, &op, TENDRIL_OK) == TENDRIL_OK);
        CHECK(finish(hc, &op, tendril_device_resume(dev, op_done, &op)) == 0);
        // A reset gives the endpoints their streams again, unless the
        // controller refuses or grants fewer.
        CHECK(finish(hc, &op, tendril_device_reset(dev, op_done, &op)) == TENDRIL_OK);
        CHECK(eps[0]->streams == 4);
        fake_hc_fail_op(FAKE_HC_OP_ALLOC_STREAMS, 1, 1, TENDRIL_ERR_NO_MEMORY, true);
        CHECK(finish(hc, &op, tendril_device_reset(dev, op_done, &op)) == TENDRIL_ERR_NO_DEVICE);
        CHECK(glue_logged("allocating its streams failed") && attached(hc));
    }
    dev = tendril_hc_port_device(hc, 1);
    if (dev != NULL) {
        struct tendril_endpoint *eps[2] = { endpoint(dev, 0, 0), endpoint(dev, 0, 1) };
        size_t n = 4;
        CHECK(finish(hc, &op, tendril_endpoint_alloc_streams(eps, 2, &n, op_done, &op)) == 0);
        fake_hc_live_options()->max_streams = 2;
        CHECK(finish(hc, &op, tendril_device_reset(dev, op_done, &op)) == TENDRIL_ERR_NO_DEVICE);
        CHECK(glue_logged("it got fewer streams") && attached(hc));
    }
    dev = tendril_hc_port_device(hc, 1);
    if (dev != NULL) {
        struct tendril_endpoint *ep = endpoint(dev, 0, 0);
        size_t n = 4;
        tendril_device_ref(dev);
        fake_hc_plug(hc, 1, NULL);
        fake_hc_run(hc, 100);
        CHECK(tendril_endpoint_alloc_streams(&ep, 1, &n, op_done, &op) == TENDRIL_ERR_NO_DEVICE);
        tendril_device_unref(dev);
    }
    fake_hc_remove(hc);
}

// Streams the controller cannot give, by its quirks or for want of the
// operation, and an endpoint that has none.
static void no_streams(void) {
    struct fake_hc_options options = { 0 };
    options.quirks = TENDRIL_HC_QUIRK_NO_STREAMS;
    struct tendril_hc *hc = start(&options);
    struct tendril_device *dev = tendril_hc_port_device(hc, 1);
    struct op op = { false, 0 };
    if (dev != NULL) {
        struct tendril_endpoint *ep = endpoint(dev, 0, 0);
        size_t n = 4;
        CHECK(tendril_endpoint_alloc_streams(&ep, 1, &n, op_done, &op) == TENDRIL_ERR_UNSUPPORTED);
    }
    fake_hc_remove(hc);
    memset(&options, 0, sizeof(struct fake_hc_options));
    options.omit = (uint32_t)1 << FAKE_HC_OP_ALLOC_STREAMS;
    hc = start(&options);
    dev = tendril_hc_port_device(hc, 1);
    if (dev != NULL) {
        struct tendril_endpoint *ep = endpoint(dev, 0, 0);
        size_t n = 4;
        CHECK(tendril_endpoint_alloc_streams(&ep, 1, &n, op_done, &op) == TENDRIL_ERR_UNSUPPORTED);
    }
    fake_hc_remove(hc);
    model_loop_init(&loop, TENDRIL_SPEED_HIGH);
    hc = fake_hc_add(1);
    if (hc != NULL) {
        fake_hc_plug(hc, 1, &loop.device);
        CHECK(fake_hc_settle(hc, 5000));
        dev = tendril_hc_port_device(hc, 1);
        struct tendril_interface *intf = NULL;
        if (dev != NULL) {
            intf = tendril_device_find_interface(dev, 0);
        }
        CHECK(intf != NULL);
        if (intf != NULL) {
            CHECK(finish(hc, &op, tendril_interface_set_alt(intf, 1, op_done, &op)) == 0);
            struct tendril_endpoint *ep = tendril_interface_endpoint(intf, 0);
            size_t n = 4;
            int st = tendril_endpoint_alloc_streams(&ep, 1, &n, op_done, &op);
            CHECK(st == TENDRIL_ERR_UNSUPPORTED);
        }
        fake_hc_remove(hc);
    }
}

// A suspend with remote wakeup arms it in each function, interfaces 0, 1, and
// 3, and a resume, asked for or signalled by the device, disarms it.
static void functions(void) {
    struct tendril_hc *hc = start(NULL);
    struct tendril_device *dev = tendril_hc_port_device(hc, 1);
    struct op op = { false, 0 };
    if (dev != NULL) {
        CHECK(finish(hc, &op, tendril_device_suspend(dev, true, op_done, &op)) == TENDRIL_OK);
        CHECK(g.functions == 3 && fake_hc_port(1)->link == TENDRIL_SS_LINK_U3);
        CHECK(finish(hc, &op, tendril_device_resume(dev, op_done, &op)) == TENDRIL_OK);
        CHECK(g.functions == 6 && fake_hc_port(1)->link == TENDRIL_SS_LINK_U0);
        CHECK(finish(hc, &op, tendril_device_suspend(dev, true, op_done, &op)) == TENDRIL_OK);
        g.device.remote_wakeup = true;
        CHECK(fake_hc_wake(hc, 1));
        fake_hc_run(hc, 200);
        CHECK(!tendril_device_suspended(dev) && g.functions == 12);
        // Arming fails: the suspend goes on without it, and the resume has
        // nothing to disarm.
        g.function_answer = TENDRIL_ERR_IO;
        CHECK(finish(hc, &op, tendril_device_suspend(dev, true, op_done, &op)) == TENDRIL_OK);
        g.function_answer = TENDRIL_OK;
        size_t seen = g.functions;
        CHECK(finish(hc, &op, tendril_device_resume(dev, op_done, &op)) == TENDRIL_OK);
        CHECK(g.functions == seen);
        // The controller fails while arming.
        g.function_hold = true;
        CHECK(tendril_device_suspend(dev, true, op_done, &op) == TENDRIL_OK);
        fake_hc_run(hc, 20);
        fake_hc_fail(hc);
        CHECK(finish(hc, &op, TENDRIL_OK) == TENDRIL_ERR_NO_DEVICE);
        g.function_hold = false;
        CHECK(attached(hc));
    }
    fake_hc_remove(hc);
}

// A link that keeps failing while a device is attached: recovered a few times,
// then the device is given up on, its link disabled, until a USB 2.0 device
// goes, which may be this one, come up there.
static void link_failures(void) {
    struct tendril_hc *hc = start(NULL);
    if (hc == NULL) {
        return;
    }
    model_loop_init(&loop, TENDRIL_SPEED_HIGH);
    fake_hc_plug(hc, 2, &loop.device);
    CHECK(fake_hc_settle(hc, 5000));
    struct fake_hc_port *p = fake_hc_port(1);
    for (size_t i = 0; i < 6; i++) {
        p->link = i % 2 == 0 ? TENDRIL_SS_LINK_INACTIVE : TENDRIL_SS_LINK_COMPLIANCE;
        p->enabled = false;
        p->change |= TENDRIL_PORT_STAT_C_LINK_STATE;
        fake_hc_changed(hc, 1);
        fake_hc_run(hc, 10);
        CHECK(fake_hc_settle(hc, 5000));
    }
    CHECK(glue_logged("link failed") && tendril_hc_port_device(hc, 1) == NULL);
    CHECK(p->link == TENDRIL_SS_LINK_DISABLED);
    fake_hc_plug(hc, 2, NULL);
    fake_hc_run(hc, 100);
    CHECK(attached(hc));
    fake_hc_remove(hc);
}

// Warm resets: for a link found inactive once the connection settled, for one
// that never trains, and after a hot reset that left the port disabled.
static void warm_resets(void) {
    struct tendril_hc *hc = add(NULL);
    if (hc == NULL) {
        return;
    }
    struct fake_hc_port *p = fake_hc_port(1);
    fake_hc_plug(hc, 1, &g.device);
    p->enabled = false;
    p->link = TENDRIL_SS_LINK_INACTIVE;
    CHECK(attached(hc) && p->warm);
    fake_hc_plug(hc, 1, NULL);
    fake_hc_run(hc, 100);
    fake_hc_plug(hc, 1, &g.device);
    p->enabled = false;
    p->link = TENDRIL_SS_LINK_POLLING;
    CHECK(attached(hc) && !p->warm);
    struct tendril_device *dev = tendril_hc_port_device(hc, 1);
    if (dev != NULL) {
        struct op op = { false, 0 };
        p->reset_disables = true;
        CHECK(finish(hc, &op, tendril_device_reset(dev, op_done, &op)) == TENDRIL_ERR_NO_DEVICE);
        CHECK(p->warm);
        p->reset_disables = false;
        CHECK(attached(hc));
    }
    fake_hc_remove(hc);
}

// A link training with nothing reported connected yet holds the port up for as
// long as Polling may last; a link configuration error is only reported.
static void polling(void) {
    struct tendril_hc *hc = add(NULL);
    if (hc == NULL) {
        return;
    }
    CHECK(fake_hc_settle(hc, 1000));
    struct fake_hc_port *p = fake_hc_port(1);
    p->link = TENDRIL_SS_LINK_POLLING;
    p->change |= TENDRIL_PORT_STAT_C_LINK_STATE | TENDRIL_PORT_STAT_C_CONFIG_ERROR;
    fake_hc_changed(hc, 1);
    fake_hc_run(hc, 100);
    CHECK(!tendril_hc_settled(hc) && glue_logged("link configuration error"));
    fake_hc_run(hc, 1000);
    CHECK(tendril_hc_settled(hc));
    fake_hc_remove(hc);
}

// A device given up on: its link is disabled, unless the port refuses.
static void given_up(void) {
    struct tendril_hc *hc = add(NULL);
    if (hc == NULL) {
        return;
    }
    fake_hc_fail_op(FAKE_HC_OP_DEVICE_INIT, 1, 3, TENDRIL_ERR_IO, false);
    fake_hc_fail_op(FAKE_HC_OP_PORT_SET, 1, 1, TENDRIL_ERR_IO, false);
    fake_hc_plug(hc, 1, &g.device);
    fake_hc_run(hc, 3000);
    CHECK(glue_logged("giving up on the device") && tendril_hc_port_device(hc, 1) == NULL);
    CHECK(fake_hc_port(1)->link == TENDRIL_SS_LINK_U0);
    fake_hc_remove(hc);
}

// A SuperSpeed hub: its depth set, its ports SuperSpeed ones, a child
// suspended and woken through it.
static void ss_hub(void) {
    struct tendril_hc *hc = add(NULL);
    if (hc == NULL) {
        return;
    }
    model_hub_init(&hub, 4, TENDRIL_SPEED_SUPER);
    model_hub_plug(&hub, 2, &g.device);
    fake_hc_plug(hc, 1, &hub.device);
    CHECK(fake_hc_settle(hc, 10000));
    struct tendril_device *h = tendril_hc_port_device(hc, 1);
    struct tendril_device *dev = h != NULL ? tendril_device_child(h, 2) : NULL;
    CHECK(hub.depth == 0 && dev != NULL);
    if (dev != NULL) {
        struct op op = { false, 0 };
        CHECK(tendril_device_speed(dev) == TENDRIL_SPEED_SUPER);
        CHECK(finish(hc, &op, tendril_device_suspend(dev, true, op_done, &op)) == TENDRIL_OK);
        CHECK(hub.ports[1].link == TENDRIL_SS_LINK_U3);
        g.device.remote_wakeup = true;
        CHECK(model_hub_wake(&hub, 2));
        fake_hc_run(hc, 500);
        CHECK(!tendril_device_suspended(dev));
        CHECK(finish(hc, &op, tendril_device_suspend(dev, false, op_done, &op)) == TENDRIL_OK);
        CHECK(finish(hc, &op, tendril_device_resume(dev, op_done, &op)) == TENDRIL_OK);
        CHECK(hub.ports[1].link == TENDRIL_SS_LINK_U0);
    }
    fake_hc_remove(hc);
}

// A SuperSpeed hub claiming more ports than its kind can have is held to 15,
// and one refusing its depth is not used.
static int refuse_depth(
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
    return setup->request == 12 ? TENDRIL_ERR_STALL : MODEL_PASS;
}

static void ss_hub_limits(void) {
    struct tendril_hc *hc = add(NULL);
    if (hc == NULL) {
        return;
    }
    model_hub_init(&hub, 15, TENDRIL_SPEED_SUPER);
    hub.hub_desc[2] = 20;
    fake_hc_plug(hc, 1, &hub.device);
    CHECK(fake_hc_settle(hc, 10000));
    struct tendril_device *h = tendril_hc_port_device(hc, 1);
    CHECK(h != NULL && tendril_device_num_ports(h) == 15);
    fake_hc_plug(hc, 1, NULL);
    fake_hc_run(hc, 100);
    model_hub_init(&hub, 4, TENDRIL_SPEED_SUPER);
    hub.device.intercept = refuse_depth;
    fake_hc_plug(hc, 1, &hub.device);
    fake_hc_run(hc, 3000);
    CHECK(glue_logged("SET_HUB_DEPTH failed"));
    fake_hc_remove(hc);
}

// What a SuperSpeed port can power: a device drawing too much stays
// unconfigured.
static void power(void) {
    ss_gadget_init(&g);
    g.config[8] = 0x80;
    struct fake_hc_options options = { 0 };
    options.superspeed = 1;
    struct tendril_hc *hc = fake_hc_add_with(1, &options);
    if (hc == NULL) {
        return;
    }
    fake_hc_plug(hc, 1, &g.device);
    CHECK(fake_hc_settle(hc, 5000));
    struct tendril_device *dev = tendril_hc_port_device(hc, 1);
    CHECK(dev != NULL && tendril_device_active_config(dev) == NULL);
    CHECK(dev != NULL && tendril_device_config_status(dev) == TENDRIL_ERR_NO_POWER);
    fake_hc_remove(hc);
}

static const struct check_case cases[] = {
    { "enumeration", enumeration },
    { "streams", streams },
    { "no_streams", no_streams },
    { "functions", functions },
    { "link_failures", link_failures },
    { "warm_resets", warm_resets },
    { "polling", polling },
    { "given_up", given_up },
    { "ss_hub", ss_hub },
    { "ss_hub_limits", ss_hub_limits },
    { "power", power }
};

int main(int argc, char **argv) {
    return check_main(argc, argv, cases, sizeof(cases) / sizeof(struct check_case));
}
