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

// Transfers: isochronous ones, buffers mapped in pieces, bounced, or given by
// bus address, submissions the controller refuses, transfers that wait for a
// reset or a resume, and the checks on what is submitted.

#include <stdalign.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <tendril/glue.h>
#include <tendril/spec.h>
#include <tendril/tendril.h>
#include <host/check.h>
#include <host/fake_hc.h>
#include <host/glue.h>
#include <host/model.h>

#include "../../src/core.h"

#define NEVER (-1)
#define VENDOR_HOLD 0x42

struct op {
    bool done;
    int status;
};

// A vendor device: interface 0 holds bulk IN 0x81, bulk OUT 0x02, interrupt IN
// 0x83, isochronous IN 0x84, and isochronous OUT 0x05; interface 1 an
// isochronous IN endpoint of no bandwidth, 0x86.
struct gadget {
    struct model_device device;
    uint8_t device_desc[18];
    uint8_t config[69];
    const uint8_t *configs[1];
    // IN transfers give up to `in_size` bytes of `fill`, OUT ones take up to
    // `out_take`, keeping the first in `sink`; or each answers `answer`, or
    // nothing while `hold` is set.
    uint8_t fill;
    size_t in_size;
    size_t out_take;
    uint8_t sink[256];
    int answer;
    bool hold;
    size_t transfers;
};

static struct gadget g;
static struct model_hub hub;

static int gadget_transfer(
    struct model_device *model,
    uint8_t address,
    uint16_t stream,
    uint8_t *data,
    size_t length,
    size_t *actual
) {
    struct gadget *d = model->ctx;
    (void)stream;
    d->transfers++;
    if (d->hold) {
        return MODEL_PENDING;
    }
    if (d->answer != TENDRIL_OK) {
        return d->answer;
    }
    if ((address & 0x80) != 0) {
        size_t n = length < d->in_size ? length : d->in_size;
        memset(data, d->fill, n);
        *actual = n;
        return TENDRIL_OK;
    }
    size_t n = length < d->out_take ? length : d->out_take;
    memcpy(d->sink, data, n < sizeof(d->sink) ? n : sizeof(d->sink));
    *actual = n;
    return TENDRIL_OK;
}

// Vendor request VENDOR_HOLD is never answered.
static int gadget_control(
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
    if ((setup->request_type & TENDRIL_TYPE_MASK) == TENDRIL_TYPE_VENDOR
     && setup->request == VENDOR_HOLD) {
        return MODEL_PENDING;
    }
    return TENDRIL_ERR_STALL;
}

static const struct model_ops gadget_ops = { gadget_control, gadget_transfer, NULL };

static void gadget_init(struct gadget *d, int speed) {
    memset(d, 0, sizeof(struct gadget));
    bool high = speed == TENDRIL_SPEED_HIGH;
    uint8_t ep0 = speed == TENDRIL_SPEED_LOW ? 8 : 64;
    const uint8_t device[] = {
        18, TENDRIL_DT_DEVICE, 0x00, 0x02, 0, 0, 0, ep0,
        0x34, 0x12, 0x00, 0x02, 0x00, 0x01, 0, 0, 0, 1
    };
    // At high speed: 512-byte bulk packets, two 1024-byte isochronous packets
    // a microframe on 0x84, and three of 64 on 0x05, its multiplier of four
    // clamped.
    const uint8_t config[] = {
        9, TENDRIL_DT_CONFIGURATION, 69, 0, 2, 1, 0, 0x80, 50,
        9, TENDRIL_DT_INTERFACE, 0, 0, 5, TENDRIL_CLASS_VENDOR, 0, 0, 0,
        7, TENDRIL_DT_ENDPOINT, 0x81, TENDRIL_ENDPOINT_XFER_BULK, high ? 0x00 : 64,
        high ? 0x02 : 0, 0,
        7, TENDRIL_DT_ENDPOINT, 0x02, TENDRIL_ENDPOINT_XFER_BULK, high ? 0x00 : 64,
        high ? 0x02 : 0, 4,
        7, TENDRIL_DT_ENDPOINT, 0x83, TENDRIL_ENDPOINT_XFER_INT, 8, 0, high ? 4 : 10,
        7, TENDRIL_DT_ENDPOINT, 0x84, TENDRIL_ENDPOINT_XFER_ISOC, high ? 0x00 : 0xff,
        high ? 0x0c : 0x03, 1,
        7, TENDRIL_DT_ENDPOINT, 0x05, TENDRIL_ENDPOINT_XFER_ISOC, 0x40, high ? 0x18 : 0, 0,
        9, TENDRIL_DT_INTERFACE, 1, 0, 1, TENDRIL_CLASS_VENDOR, 0, 0, 0,
        7, TENDRIL_DT_ENDPOINT, 0x86, TENDRIL_ENDPOINT_XFER_ISOC, 0, 0, 1
    };
    memcpy(d->device_desc, device, sizeof(device));
    memcpy(d->config, config, sizeof(config));
    d->configs[0] = d->config;
    d->in_size = 16;
    d->out_take = SIZE_MAX;
    d->fill = 0xa7;
    d->device.ops = &gadget_ops;
    d->device.ctx = d;
    d->device.speed = speed;
    d->device.device = d->device_desc;
    d->device.configs = d->configs;
    d->device.num_configs = 1;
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
    if (st != TENDRIL_OK) {
        return st;
    }
    if (!fake_hc_run_until(hc, op_finished, op, 10000)) {
        return NEVER;
    }
    return op->status;
}

static struct tendril_hc *start_with(int speed, const struct fake_hc_options *options) {
    gadget_init(&g, speed);
    struct tendril_hc *hc = fake_hc_add_with(1, options);
    if (hc == NULL) {
        CHECK(false);
        return NULL;
    }
    fake_hc_plug(hc, 1, &g.device);
    CHECK(fake_hc_settle(hc, 5000));
    CHECK(tendril_hc_port_device(hc, 1) != NULL);
    return hc;
}

static struct tendril_hc *start(int speed) {
    return start_with(speed, NULL);
}

static struct tendril_endpoint *endpoint(struct tendril_hc *hc, uint8_t number, uint8_t address) {
    struct tendril_device *dev = tendril_hc_port_device(hc, 1);
    struct tendril_interface *intf = NULL;
    if (dev != NULL) {
        intf = tendril_device_find_interface(dev, number);
    }
    for (size_t i = 0; intf != NULL && i < tendril_interface_num_endpoints(intf); i++) {
        struct tendril_endpoint *ep = tendril_interface_endpoint(intf, i);
        if (tendril_endpoint_address(ep) == address) {
            return ep;
        }
    }
    CHECK(false);
    return NULL;
}

static int run(struct tendril_endpoint *ep, void *buf, size_t length, uint32_t flags) {
    struct tendril_transfer xfer;
    tendril_transfer_init(&xfer, ep);
    xfer.buffer = buf;
    xfer.length = length;
    xfer.flags = flags;
    xfer.timeout_ms = 1000;
    return tendril_transfer_run(&xfer);
}

static void transfer_done(struct tendril_transfer *xfer) {
    *(bool *)xfer->context = true;
}

static bool flag_set(void *ctx) {
    return *(const bool *)ctx;
}

// Isochronous transfers

static void isochronous(void) {
    struct tendril_hc *hc = start(TENDRIL_SPEED_HIGH);
    struct tendril_endpoint *in = endpoint(hc, 0, 0x84);
    struct tendril_endpoint *out = endpoint(hc, 0, 0x05);
    if (in != NULL && out != NULL) {
        CHECK(tendril_endpoint_max_packet(in) == 1024 && in->mult == 2);
        CHECK(in->max_esit_payload == 2048 && out->mult == 3 && out->interval == 1);
        static uint8_t buf[3 * 2048];
        struct tendril_iso_packet packets[3];
        struct tendril_transfer xfer;
        // OUT: every packet carried whole.
        tendril_transfer_init(&xfer, out);
        memset(buf, 0x3c, 192);
        for (size_t i = 0; i < 3; i++) {
            packets[i].length = 64;
        }
        xfer.buffer = buf;
        xfer.length = 192;
        xfer.num_iso_packets = 3;
        xfer.iso_packets = packets;
        xfer.flags = TENDRIL_XFER_ISO_ASAP | TENDRIL_XFER_SHORT_NOT_OK;
        CHECK(tendril_transfer_run(&xfer) == TENDRIL_OK && xfer.actual == 192);
        CHECK(packets[2].actual == 64 && g.sink[0] == 0x3c);
        // IN: each packet as long as the device makes it, short ones allowed.
        tendril_transfer_init(&xfer, in);
        for (size_t i = 0; i < 3; i++) {
            packets[i].length = 2048;
        }
        g.in_size = 100;
        xfer.buffer = buf;
        xfer.length = sizeof(buf);
        xfer.num_iso_packets = 3;
        xfer.iso_packets = packets;
        xfer.flags = TENDRIL_XFER_SHORT_NOT_OK;
        CHECK(tendril_transfer_run(&xfer) == TENDRIL_OK && xfer.actual == 300);
        CHECK(packets[1].actual == 100 && buf[2048] == 0xa7 && buf[2048 + 100] == 0);
        // A packet that failed fails alone.
        g.answer = TENDRIL_ERR_IO;
        CHECK(tendril_transfer_run(&xfer) == TENDRIL_OK && packets[0].status == TENDRIL_ERR_IO);
        g.answer = TENDRIL_OK;
        // No packets, no packet array, more than the buffer, and a packet
        // larger than a service interval carries.
        xfer.num_iso_packets = 0;
        CHECK(tendril_transfer_submit(&xfer) == TENDRIL_ERR_INVALID);
        xfer.num_iso_packets = 3;
        xfer.iso_packets = NULL;
        CHECK(tendril_transfer_submit(&xfer) == TENDRIL_ERR_INVALID);
        xfer.iso_packets = packets;
        xfer.length = 100;
        CHECK(tendril_transfer_submit(&xfer) == TENDRIL_ERR_INVALID);
        xfer.length = sizeof(buf);
        packets[0].length = 2049;
        packets[1].length = 10;
        packets[2].length = 10;
        CHECK(tendril_transfer_submit(&xfer) == TENDRIL_ERR_INVALID);
    }
    // An endpoint of no bandwidth takes no transfers, not even empty ones.
    struct tendril_endpoint *none = endpoint(hc, 1, 0x86);
    if (none != NULL) {
        struct tendril_iso_packet packet = { 0, 0, 0 };
        struct tendril_transfer xfer;
        tendril_transfer_init(&xfer, none);
        xfer.num_iso_packets = 1;
        xfer.iso_packets = &packet;
        CHECK(tendril_endpoint_max_packet(none) == 0 && !none->open);
        CHECK(tendril_transfer_submit(&xfer) == TENDRIL_ERR_INVALID);
    }
    fake_hc_remove(hc);
}

// At full and low speed, the packet sizes as each speed allows.
static void slow_endpoints(void) {
    struct tendril_hc *hc = start(TENDRIL_SPEED_FULL);
    struct tendril_endpoint *iso = endpoint(hc, 0, 0x84);
    struct tendril_endpoint *irq = endpoint(hc, 0, 0x83);
    if (iso != NULL && irq != NULL) {
        CHECK(tendril_endpoint_max_packet(iso) == 1023 && iso->interval_log2 == 3);
        CHECK(irq->interval == 64 && tendril_endpoint_max_packet(endpoint(hc, 0, 0x81)) == 64);
    }
    fake_hc_remove(hc);
    hc = start(TENDRIL_SPEED_LOW);
    iso = endpoint(hc, 0, 0x84);
    if (iso != NULL) {
        CHECK(tendril_endpoint_max_packet(iso) == 0 && !iso->open);
        CHECK(tendril_endpoint_max_packet(endpoint(hc, 0, 0x81)) == 8);
    }
    fake_hc_remove(hc);
}

// Buffers

static alignas(4096) uint8_t big[0x11000];

static void mapped_in_pieces(void) {
    struct tendril_hc *hc = start(TENDRIL_SPEED_HIGH);
    struct tendril_endpoint *out = endpoint(hc, 0, 0x02);
    struct tendril_endpoint *in = endpoint(hc, 0, 0x81);
    if (out != NULL && in != NULL) {
        // A run for each page, the segment array growing as it goes.
        glue_map_split(4096);
        memset(big, 0x11, sizeof(big));
        CHECK(run(out, big, sizeof(big), 0) == TENDRIL_OK && g.sink[0] == 0x11);
        CHECK(run(out, big + 100, 3 * 4096, 0) == TENDRIL_OK);
        // The segment array cannot grow: bounced instead.
        big[0] = 0x22;
        glue_fail_alloc(1);
        CHECK(run(out, big, 3 * 4096, 0) == TENDRIL_OK && g.sink[0] == 0x22);
        // A mapping claiming more than asked for is held to what was.
        glue_map_split(0);
        glue_map_overrun(true);
        g.in_size = 40;
        CHECK(run(in, big, 64, 0) == TENDRIL_OK && big[39] == 0xa7);
        glue_map_overrun(false);
    }
    fake_hc_remove(hc);
}

static void bounced(void) {
    struct tendril_hc *hc = start(TENDRIL_SPEED_HIGH);
    struct tendril_endpoint *out = endpoint(hc, 0, 0x02);
    struct tendril_endpoint *in = endpoint(hc, 0, 0x81);
    if (out != NULL && in != NULL) {
        // Runs that do not end on a page, a mapping that fails at once, and
        // one that fails part of the way.
        glue_map_split(100);
        big[0] = 0x33;
        CHECK(run(out, big, 300, 0) == TENDRIL_OK && g.sink[0] == 0x33);
        glue_map_split(0);
        glue_map_fail(1);
        g.fill = 0x44;
        g.in_size = 20;
        memset(big, 0, 64);
        CHECK(run(in, big, 64, 0) == TENDRIL_OK && big[19] == 0x44 && big[20] == 0);
        glue_map_split(4096);
        glue_map_fail(2);
        big[0] = 0x55;
        CHECK(run(out, big, 2 * 4096, 0) == TENDRIL_OK && g.sink[0] == 0x55);
        // A piece after the first that does not start a page, its mapping
        // moved, as an IOMMU may move it.
        glue_map_shift(2);
        big[0] = 0x5a;
        CHECK(run(out, big, 2 * 4096, 0) == TENDRIL_OK && g.sink[0] == 0x5a);
        glue_map_split(0);
    }
    fake_hc_remove(hc);
}

// A controller that reaches only the first 4 GiB has buffers above bounced,
// and refuses buffers given there by bus address.
static void below_4gib(void) {
    struct fake_hc_options options = { 0 };
    options.data32 = true;
    struct tendril_hc *hc = start_with(TENDRIL_SPEED_HIGH, &options);
    struct tendril_endpoint *out = endpoint(hc, 0, 0x02);
    struct tendril_endpoint *in = endpoint(hc, 0, 0x81);
    struct tendril_endpoint *iso = endpoint(hc, 0, 0x84);
    if (out != NULL && in != NULL && iso != NULL) {
        big[0] = 0x66;
        CHECK(run(out, big, 512, 0) == TENDRIL_OK && g.sink[0] == 0x66);
        g.fill = 0x77;
        g.in_size = 10;
        memset(big, 0, 64);
        CHECK(run(in, big, 64, 0) == TENDRIL_OK && big[9] == 0x77 && big[10] == 0);
        // Each isochronous packet copied back to its place.
        struct tendril_iso_packet packets[] = { { 100, 0, 0 }, { 100, 0, 0 } };
        struct tendril_transfer xfer;
        tendril_transfer_init(&xfer, iso);
        memset(big, 0, 200);
        xfer.buffer = big;
        xfer.length = 200;
        xfer.num_iso_packets = 2;
        xfer.iso_packets = packets;
        CHECK(tendril_transfer_run(&xfer) == TENDRIL_OK && big[109] == 0x77 && big[110] == 0);
        // No memory for the bounce buffer.
        glue_fail_alloc(1);
        CHECK(run(out, big, 512, 0) == TENDRIL_ERR_NO_MEMORY);
        // By bus address: refused above 4 GiB, taken below.
        tendril_transfer_init(&xfer, out);
        xfer.flags = TENDRIL_XFER_DMA;
        xfer.dma = (uint64_t)0x100000000 - 16;
        xfer.length = 64;
        CHECK(tendril_transfer_submit(&xfer) == TENDRIL_ERR_INVALID);
        uint64_t dma;
        uint8_t *low = tendril_glue_dma_alloc(NULL, 64, 64, true, &dma);
        if (low != NULL) {
            memset(low, 0x88, 64);
            xfer.dma = dma;
            CHECK(tendril_transfer_run(&xfer) == TENDRIL_OK && g.sink[0] == 0x88);
            tendril_glue_dma_free(NULL, low, 64);
        }
    }
    fake_hc_remove(hc);
}

// Submissions the controller refuses, or asks to have bounced.
static void refused(void) {
    struct tendril_hc *hc = start(TENDRIL_SPEED_HIGH);
    struct tendril_endpoint *out = endpoint(hc, 0, 0x02);
    if (out != NULL) {
        fake_hc_fail_op(FAKE_HC_OP_SUBMIT, 1, 1, TENDRIL_ERR_IO, false);
        CHECK(run(out, big, 64, 0) == TENDRIL_ERR_IO);
        CHECK(run(out, big, 64, 0) == TENDRIL_OK);
        big[0] = 0x99;
        fake_hc_fail_op(FAKE_HC_OP_SUBMIT, 1, 1, TENDRIL_ERR_BOUNCE, false);
        CHECK(run(out, big, 64, 0) == TENDRIL_OK && g.sink[0] == 0x99);
        fake_hc_fail_op(FAKE_HC_OP_SUBMIT, 1, 2, TENDRIL_ERR_BOUNCE, false);
        CHECK(run(out, big, 64, 0) == TENDRIL_ERR_NO_MEMORY);
        fake_hc_fail_op(FAKE_HC_OP_SUBMIT, 1, 1, TENDRIL_ERR_BOUNCE, false);
        glue_fail_alloc(1);
        CHECK(run(out, big, 64, 0) == TENDRIL_ERR_NO_MEMORY);
        CHECK(run(out, big, 64, 0) == TENDRIL_OK);
        // A bounce asked for of a buffer bounced already.
        glue_map_fail(1);
        fake_hc_fail_op(FAKE_HC_OP_SUBMIT, 1, 1, TENDRIL_ERR_BOUNCE, false);
        CHECK(run(out, big, 64, 0) == TENDRIL_ERR_NO_MEMORY);
    }
    fake_hc_remove(hc);
}

// What submission checks.
static void invalid(void) {
    struct tendril_hc *hc = start(TENDRIL_SPEED_HIGH);
    struct tendril_device *dev = tendril_hc_port_device(hc, 1);
    struct tendril_endpoint *out = endpoint(hc, 0, 0x02);
    struct tendril_endpoint *irq = endpoint(hc, 0, 0x83);
    if (dev != NULL && out != NULL && irq != NULL) {
        struct tendril_transfer xfer;
        tendril_transfer_init(&xfer, NULL);
        CHECK(tendril_transfer_submit(&xfer) == TENDRIL_ERR_INVALID);
        CHECK(tendril_transfer_done(&xfer));
        // Never submitted: nothing to cancel.
        tendril_transfer_cancel(&xfer);
        tendril_transfer_init(&xfer, tendril_device_ep0(dev));
        xfer.setup.length = tendril_le16(8);
        xfer.buffer = big;
        xfer.length = 4;
        CHECK(tendril_transfer_submit(&xfer) == TENDRIL_ERR_INVALID);
        tendril_transfer_init(&xfer, out);
        xfer.buffer = big;
        xfer.length = 4;
        xfer.stream = 1;
        CHECK(tendril_transfer_submit(&xfer) == TENDRIL_ERR_INVALID);
        tendril_transfer_init(&xfer, irq);
        xfer.buffer = big;
        xfer.length = 4;
        xfer.stream = 1;
        CHECK(tendril_transfer_submit(&xfer) == TENDRIL_ERR_INVALID);
        tendril_transfer_init(&xfer, out);
        xfer.length = 4;
        CHECK(tendril_transfer_submit(&xfer) == TENDRIL_ERR_INVALID);
        size_t actual;
        static uint8_t huge[70000];
        int st = tendril_control(dev, 0x40, 1, 0, 0, huge, sizeof(huge), &actual, 100);
        CHECK(st == TENDRIL_ERR_INVALID);
        CHECK(tendril_control(dev, 0xc0, 1, 0, 0, big, 4, NULL, 100) == TENDRIL_ERR_STALL);
        // Submitted twice.
        g.hold = true;
        bool done = false;
        tendril_transfer_init(&xfer, out);
        xfer.buffer = big;
        xfer.length = 4;
        xfer.callback = transfer_done;
        xfer.context = &done;
        CHECK(tendril_transfer_submit(&xfer) == TENDRIL_OK);
        CHECK(tendril_transfer_submit(&xfer) == TENDRIL_ERR_BUSY);
        CHECK(!tendril_transfer_done(&xfer));
        tendril_transfer_cancel(&xfer);
        CHECK(fake_hc_run_until(hc, flag_set, &done, 1000));
        CHECK(xfer.status == TENDRIL_ERR_CANCELLED && tendril_transfer_done(&xfer));
        // Cancelled once done, or completed again by the controller: nothing.
        tendril_transfer_cancel(&xfer);
        hc_lock(hc);
        tendril_transfer_complete(hc, &xfer, TENDRIL_ERR_IO, 0);
        hc_unlock(hc);
        CHECK(xfer.status == TENDRIL_ERR_CANCELLED);
        g.hold = false;
        // On a dead controller.
        hc->dead = true;
        CHECK(run(out, big, 4, 0) == TENDRIL_ERR_NO_DEVICE);
        hc->dead = false;
        // While the configuration changes, but for the change's own.
        struct op op = { false, 0 };
        CHECK(tendril_device_set_configuration(dev, 1, op_done, &op) == TENDRIL_OK);
        CHECK(tendril_control(dev, 0xc0, 1, 0, 0, big, 4, NULL, 100) == TENDRIL_ERR_BUSY);
        CHECK(finish(hc, &op, TENDRIL_OK) == TENDRIL_OK);
    }
    fake_hc_remove(hc);
}

// A controller that reports more than a transfer's buffer holds: the transfer,
// and each of its isochronous packets, is given no more than its length.
static void overreported(void) {
    struct tendril_hc *hc = start(TENDRIL_SPEED_HIGH);
    struct tendril_endpoint *bulk = endpoint(hc, 0, 0x81);
    struct tendril_endpoint *iso = endpoint(hc, 0, 0x84);
    if (bulk != NULL && iso != NULL) {
        fake_hc_overreport(100);
        struct tendril_transfer xfer;
        tendril_transfer_init(&xfer, bulk);
        xfer.buffer = big;
        xfer.length = 64;
        CHECK(tendril_transfer_run(&xfer) == TENDRIL_OK && xfer.actual <= 64);
        struct tendril_iso_packet packets[2];
        tendril_transfer_init(&xfer, iso);
        for (size_t i = 0; i < 2; i++) {
            packets[i].length = 64;
        }
        g.in_size = 64;
        xfer.buffer = big;
        xfer.length = 128;
        xfer.num_iso_packets = 2;
        xfer.iso_packets = packets;
        CHECK(tendril_transfer_run(&xfer) == TENDRIL_OK && xfer.actual == 128);
        CHECK(packets[0].actual == 64 && packets[1].actual == 64);
    }
    fake_hc_remove(hc);
}

// An OUT transfer the device takes only part of.
static void short_out(void) {
    struct tendril_hc *hc = start(TENDRIL_SPEED_HIGH);
    struct tendril_endpoint *out = endpoint(hc, 0, 0x02);
    if (out != NULL) {
        g.out_take = 10;
        struct tendril_transfer xfer;
        tendril_transfer_init(&xfer, out);
        xfer.buffer = big;
        xfer.length = 64;
        CHECK(tendril_transfer_run(&xfer) == TENDRIL_OK && xfer.actual == 10);
        xfer.flags = TENDRIL_XFER_SHORT_NOT_OK;
        CHECK(tendril_transfer_run(&xfer) == TENDRIL_ERR_SHORT);
        g.out_take = SIZE_MAX;
        CHECK(tendril_transfer_run(&xfer) == TENDRIL_OK && xfer.actual == 64);
    }
    fake_hc_remove(hc);
}

// A transfer by bus address on a controller that reaches all memory, and
// transfers submitted again while they are cancelled, or done with their
// completions yet to run.
static struct tendril_transfer pair[2];
static int resubmitted;

static void resubmit_other(struct tendril_transfer *xfer) {
    *(bool *)xfer->context = true;
    resubmitted = tendril_transfer_submit(&pair[1]);
}

static void resubmissions(void) {
    struct tendril_hc *hc = start(TENDRIL_SPEED_HIGH);
    struct tendril_endpoint *out = endpoint(hc, 0, 0x02);
    struct tendril_endpoint *in = endpoint(hc, 0, 0x81);
    if (out != NULL && in != NULL) {
        uint64_t dma;
        uint8_t *mem = tendril_glue_dma_alloc(NULL, 64, 64, false, &dma);
        if (mem != NULL) {
            memset(mem, 0x4d, 64);
            struct tendril_transfer xfer;
            tendril_transfer_init(&xfer, out);
            xfer.flags = TENDRIL_XFER_DMA;
            xfer.dma = dma;
            xfer.length = 64;
            CHECK(tendril_transfer_run(&xfer) == TENDRIL_OK && g.sink[0] == 0x4d);
            tendril_glue_dma_free(NULL, mem, 64);
        }
        g.hold = true;
        bool done[] = { false, false };
        for (size_t i = 0; i < 2; i++) {
            tendril_transfer_init(&pair[i], in);
            pair[i].buffer = big + i * 64;
            pair[i].length = 64;
            pair[i].callback = transfer_done;
            pair[i].context = &done[i];
        }
        CHECK(tendril_transfer_submit(&pair[0]) == TENDRIL_OK);
        tendril_transfer_cancel(&pair[0]);
        CHECK(tendril_transfer_submit(&pair[0]) == TENDRIL_ERR_BUSY);
        CHECK(fake_hc_run_until(hc, flag_set, &done[0], 1000));
        CHECK(pair[0].status == TENDRIL_ERR_CANCELLED);
        // Both complete at once: the first one's callback finds the second
        // done, its callback not yet run.
        done[0] = false;
        pair[0].callback = resubmit_other;
        resubmitted = TENDRIL_OK;
        CHECK(tendril_transfer_submit(&pair[0]) == TENDRIL_OK);
        CHECK(tendril_transfer_submit(&pair[1]) == TENDRIL_OK);
        fake_hc_run(hc, 5);
        g.hold = false;
        CHECK(fake_hc_run_until(hc, flag_set, &done[1], 1000) && done[0]);
        CHECK(resubmitted == TENDRIL_ERR_BUSY);
        CHECK(pair[0].status == TENDRIL_OK && pair[1].status == TENDRIL_OK);
    }
    fake_hc_remove(hc);
}

// Transfers submitted while the device resets wait for it, and fail with it.
static void parked(void) {
    struct tendril_hc *hc = start(TENDRIL_SPEED_HIGH);
    struct tendril_device *dev = tendril_hc_port_device(hc, 1);
    struct tendril_endpoint *in = endpoint(hc, 0, 0x81);
    if (dev != NULL && in != NULL) {
        struct tendril_transfer a;
        struct tendril_transfer b;
        bool a_done = false;
        bool b_done = false;
        tendril_transfer_init(&a, in);
        a.buffer = big;
        a.length = 64;
        a.callback = transfer_done;
        a.context = &a_done;
        b = a;
        b.context = &b_done;
        struct op op = { false, 0 };
        CHECK(tendril_device_reset(dev, op_done, &op) == TENDRIL_OK);
        CHECK(tendril_transfer_submit(&a) == TENDRIL_OK);
        CHECK(tendril_transfer_submit(&b) == TENDRIL_OK);
        CHECK(tendril_transfer_submit(&b) == TENDRIL_ERR_BUSY);
        // One cancelled while it waits, the other going after the reset.
        tendril_transfer_cancel(&b);
        CHECK(finish(hc, &op, TENDRIL_OK) == TENDRIL_OK);
        CHECK(fake_hc_run_until(hc, flag_set, &a_done, 1000) && a.status == TENDRIL_OK);
        CHECK(b_done && b.status == TENDRIL_ERR_CANCELLED);
        // The device goes during the reset: those waiting fail.
        a_done = false;
        op.done = false;
        CHECK(tendril_device_reset(dev, op_done, &op) == TENDRIL_OK);
        CHECK(tendril_transfer_submit(&a) == TENDRIL_OK);
        tendril_device_ref(dev);
        fake_hc_plug(hc, 1, NULL);
        CHECK(finish(hc, &op, TENDRIL_OK) == TENDRIL_ERR_NO_DEVICE);
        CHECK(fake_hc_run_until(hc, flag_set, &a_done, 1000));
        CHECK(a.status == TENDRIL_ERR_NO_DEVICE);
        tendril_device_unref(dev);
    }
    fake_hc_remove(hc);
}

// The controller fails as a reset starts: the reset ends, and the transfer
// waiting for it fails.
static void parked_dead(void) {
    struct tendril_hc *hc = start(TENDRIL_SPEED_HIGH);
    struct tendril_device *dev = tendril_hc_port_device(hc, 1);
    struct tendril_endpoint *in = endpoint(hc, 0, 0x81);
    if (dev != NULL && in != NULL) {
        bool done = false;
        struct tendril_transfer xfer;
        tendril_transfer_init(&xfer, in);
        xfer.buffer = big;
        xfer.length = 64;
        xfer.callback = transfer_done;
        xfer.context = &done;
        struct op op = { false, 0 };
        CHECK(tendril_device_reset(dev, op_done, &op) == TENDRIL_OK);
        CHECK(tendril_transfer_submit(&xfer) == TENDRIL_OK);
        fake_hc_fail(hc);
        CHECK(finish(hc, &op, TENDRIL_OK) == TENDRIL_ERR_NO_DEVICE);
        CHECK(fake_hc_run_until(hc, flag_set, &done, 1000));
        CHECK(xfer.status == TENDRIL_ERR_NO_DEVICE);
        CHECK(fake_hc_settle(hc, 5000) && tendril_hc_port_device(hc, 1) != NULL);
    }
    fake_hc_remove(hc);
}

// A transfer waiting for a device the idle policy suspended, which the
// controller then refuses.
static void parked_refused(void) {
    tendril_set_idle_suspend(50);
    struct tendril_hc *hc = start(TENDRIL_SPEED_HIGH);
    struct tendril_device *dev = tendril_hc_port_device(hc, 1);
    struct tendril_endpoint *in = endpoint(hc, 0, 0x81);
    if (dev != NULL && in != NULL) {
        fake_hc_run(hc, 500);
        CHECK(tendril_device_suspended(dev));
        bool done = false;
        struct tendril_transfer xfer;
        tendril_transfer_init(&xfer, in);
        xfer.buffer = big;
        xfer.length = 64;
        xfer.callback = transfer_done;
        xfer.context = &done;
        CHECK(tendril_transfer_submit(&xfer) == TENDRIL_OK);
        fake_hc_fail_op(FAKE_HC_OP_SUBMIT, 1, 1, TENDRIL_ERR_IO, false);
        CHECK(fake_hc_run_until(hc, flag_set, &done, 1000) && xfer.status == TENDRIL_ERR_IO);
    }
    tendril_set_idle_suspend(0);
    fake_hc_remove(hc);
}

// What a controller driver fails at once, for an endpoint it lost. The fake
// controller still holds the transfers, which it completes again, in vain, as
// it is removed.
static void endpoint_failed(void) {
    struct tendril_hc *hc = start(TENDRIL_SPEED_HIGH);
    struct tendril_endpoint *in = endpoint(hc, 0, 0x81);
    struct tendril_transfer a;
    struct tendril_transfer b;
    if (in != NULL) {
        g.hold = true;
        bool a_done = false;
        bool b_done = false;
        tendril_transfer_init(&a, in);
        a.buffer = big;
        a.length = 64;
        a.callback = transfer_done;
        a.context = &a_done;
        b = a;
        b.context = &b_done;
        CHECK(tendril_transfer_submit(&a) == TENDRIL_OK);
        CHECK(tendril_transfer_submit(&b) == TENDRIL_OK);
        fake_hc_run(hc, 5);
        hc_lock(hc);
        tendril_transfer_fail_endpoint(hc, in, TENDRIL_ERR_CONTROLLER);
        hc_unlock(hc);
        CHECK(fake_hc_run_until(hc, flag_set, &b_done, 1000) && a_done);
        CHECK(a.status == TENDRIL_ERR_CONTROLLER && b.status == TENDRIL_ERR_CONTROLLER);
        g.hold = false;
    }
    fake_hc_remove(hc);
}

// The controller fails with a cancel under way, by the caller or by the
// transfer's timeout, which the cancel's status still ends.
static void cancel_dead(void) {
    for (size_t timed = 0; timed < 2; timed++) {
        struct tendril_hc *hc = start(TENDRIL_SPEED_HIGH);
        struct tendril_endpoint *in = endpoint(hc, 0, 0x81);
        if (in != NULL) {
            g.hold = true;
            fake_hc_cancel_hangs(true);
            bool done = false;
            struct tendril_transfer xfer;
            tendril_transfer_init(&xfer, in);
            xfer.buffer = big;
            xfer.length = 64;
            xfer.timeout_ms = timed != 0 ? 10 : 0;
            xfer.callback = transfer_done;
            xfer.context = &done;
            CHECK(tendril_transfer_submit(&xfer) == TENDRIL_OK);
            if (timed == 0) {
                tendril_transfer_cancel(&xfer);
            }
            fake_hc_run(hc, 20);
            CHECK(!done);
            fake_hc_fail(hc);
            CHECK(fake_hc_run_until(hc, flag_set, &done, 1000));
            int want = timed != 0 ? TENDRIL_ERR_TIMEOUT : TENDRIL_ERR_CANCELLED;
            CHECK(xfer.status == want);
            g.hold = false;
        }
        fake_hc_remove(hc);
    }
}

// A full-speed device behind a high-speed hub: transfers that fail in a way
// that may leave its transaction translator's buffer busy have the buffer
// cleared, and the whole translator reset where requests pile up.
static int hold_tt(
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
    if ((setup->request_type & TENDRIL_TYPE_MASK) == TENDRIL_TYPE_CLASS
     && setup->request == TENDRIL_HUB_REQ_CLEAR_TT_BUFFER) {
        return MODEL_PENDING;
    }
    return MODEL_PASS;
}

static void translator(void) {
    model_hub_init(&hub, 2, TENDRIL_SPEED_HIGH);
    gadget_init(&g, TENDRIL_SPEED_FULL);
    model_hub_plug(&hub, 1, &g.device);
    struct tendril_hc *hc = fake_hc_add(1);
    if (hc == NULL) {
        CHECK(false);
        return;
    }
    fake_hc_plug(hc, 1, &hub.device);
    CHECK(fake_hc_settle(hc, 10000));
    struct tendril_device *h = tendril_hc_port_device(hc, 1);
    struct tendril_device *dev = h != NULL ? tendril_device_child(h, 1) : NULL;
    struct tendril_interface *intf = dev != NULL ? tendril_device_find_interface(dev, 0) : NULL;
    if (intf != NULL) {
        struct tendril_endpoint *in = tendril_interface_endpoint(intf, 0);
        size_t before = hub.tt_requests;
        g.answer = TENDRIL_ERR_IO;
        CHECK(run(in, big, 64, 0) == TENDRIL_ERR_IO);
        fake_hc_run(hc, 50);
        uint16_t value = (uint16_t)(1 | dev->address << 4 | TENDRIL_ENDPOINT_XFER_BULK << 11
                                  | 1 << 15);
        CHECK(hub.tt_requests == before + 1 && hub.tt_value == value && hub.tt_index == 1);
        g.answer = TENDRIL_OK;
        // Three control requests time out while the hub holds each clear: each
        // waits for the one before, then has its own, for its data stage.
        hub.device.intercept = hold_tt;
        size_t actual;
        for (size_t i = 0; i < 3; i++) {
            int st = tendril_control(dev, 0xc0, VENDOR_HOLD, 0, 0, big, 4, &actual, 20);
            CHECK(st == TENDRIL_ERR_TIMEOUT);
        }
        hub.device.intercept = NULL;
        fake_hc_run(hc, 6000);
        value = (uint16_t)(dev->address << 4 | 1 << 15);
        CHECK(hub.tt_requests == before + 2 && hub.tt_request == TENDRIL_HUB_REQ_CLEAR_TT_BUFFER);
        CHECK(hub.tt_value == value);
    }
    fake_hc_remove(hc);
}

static const struct check_case cases[] = {
    { "isochronous", isochronous },
    { "slow_endpoints", slow_endpoints },
    { "mapped_in_pieces", mapped_in_pieces },
    { "bounced", bounced },
    { "below_4gib", below_4gib },
    { "refused", refused },
    { "invalid", invalid },
    { "short_out", short_out },
    { "overreported", overreported },
    { "resubmissions", resubmissions },
    { "parked", parked },
    { "parked_dead", parked_dead },
    { "parked_refused", parked_refused },
    { "endpoint_failed", endpoint_failed },
    { "cancel_dead", cancel_dead },
    { "translator", translator }
};

int main(int argc, char **argv) {
    return check_main(argc, argv, cases, sizeof(cases) / sizeof(struct check_case));
}
