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

// The EHCI driver's transfers over an emulated controller, with a high-speed
// device on a root port: control, bulk, and interrupt transfers, short
// packets, errors, halts, toggles, cancellation, and endpoints coming and
// going.

#include <stdalign.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <tendril/spec.h>
#include <tendril/tendril.h>
#include <host/check.h>
#include <host/emu_ehci.h>
#include <host/glue.h>

#include "../../src/core.h"

// The bus addresses the glue gives each case (see glue_iommu()).
#define IOMMU GLUE_IOMMU_MIXED

#define NEVER (-1)
#define VENDOR (TENDRIL_TYPE_VENDOR | TENDRIL_RECIP_DEVICE)
#define VENDOR_IN (TENDRIL_DIR_IN | VENDOR)

static struct emu_ehci emu;
static struct emu_ehci_dev dev;
static alignas(4096) uint8_t big[4][65536];

struct box {
    struct tendril_transfer xfer;
    bool done;
};

static void box_done(struct tendril_transfer *xfer) {
    struct box *b = xfer->context;
    b->done = true;
}

static bool box_finished(void *ctx) {
    const struct box *b = ctx;
    return b->done;
}

static int submit(
    struct box *b,
    struct tendril_endpoint *ep,
    void *buf,
    size_t length,
    uint32_t flags
) {
    tendril_transfer_init(&b->xfer, ep);
    b->xfer.buffer = buf;
    b->xfer.length = length;
    b->xfer.flags = flags;
    b->xfer.callback = box_done;
    b->xfer.context = b;
    b->done = false;
    return tendril_transfer_submit(&b->xfer);
}

// The transfer's status, or NEVER where it did not end, after cancelling it.
static int wait_box(struct tendril_hc *hc, struct box *b, uint64_t ms) {
    if (emu_ehci_run_until(&emu, hc, box_finished, b, ms)) {
        return b->xfer.status;
    }
    tendril_transfer_cancel(&b->xfer);
    if (!emu_ehci_run_until(&emu, hc, box_finished, b, 1000)) {
        fprintf(stderr, "a transfer never ended\n");
        abort();
    }
    return NEVER;
}

// A transfer run to its end, with its actual length in *actual.
static int run(
    struct tendril_hc *hc,
    struct tendril_endpoint *ep,
    void *buf,
    size_t length,
    uint32_t flags,
    size_t *actual
) {
    struct box b;
    int st = submit(&b, ep, buf, length, flags);
    if (st != TENDRIL_OK) {
        return st;
    }
    st = wait_box(hc, &b, 2000);
    if (actual != NULL) {
        *actual = b.xfer.actual;
    }
    return st;
}

struct op {
    bool done;
    int status;
};

static void op_done(void *ctx, int status) {
    struct op *op = ctx;
    op->done = true;
    op->status = status;
}

static bool op_finished(void *ctx) {
    return ((const struct op *)ctx)->done;
}

static int finish_op(struct tendril_hc *hc, struct op *op, int st) {
    if (st != TENDRIL_OK) {
        return st;
    }
    if (!emu_ehci_run_until(&emu, hc, op_finished, op, 5000)) {
        return NEVER;
    }
    return op->status;
}

// What the last vendor() request moved.
static size_t moved;

// A vendor request of the test device, of `n` bytes in or out.
static int vendor(
    struct tendril_device *d,
    bool in,
    uint8_t request,
    void *buf,
    size_t n,
    uint32_t ms
) {
    moved = 0;
    return tendril_control(d, in ? VENDOR_IN : VENDOR, request, 0, 0, buf, n, &moved, ms);
}

static bool pattern_ok(const uint8_t *buf, size_t n, uint8_t seq) {
    for (size_t i = 0; i < n; i++) {
        if (buf[i] != emu_ehci_pattern(seq, i)) {
            return false;
        }
    }
    return true;
}

static void fill(uint8_t *buf, size_t n) {
    for (size_t i = 0; i < n; i++) {
        buf[i] = emu_ehci_pattern(0, i);
    }
}

// The device's endpoint of `address` in its current alternate setting.
static struct tendril_endpoint *endpoint(struct tendril_hc *hc, uint8_t address) {
    struct tendril_device *d = tendril_hc_port_device(hc, 1);
    for (size_t i = 0; d != NULL && i < tendril_device_num_interfaces(d); i++) {
        struct tendril_interface *intf = tendril_device_interface(d, i);
        for (size_t e = 0; e < tendril_interface_num_endpoints(intf); e++) {
            struct tendril_endpoint *ep = tendril_interface_endpoint(intf, e);
            if (tendril_endpoint_address(ep) == address) {
                return ep;
            }
        }
    }
    return NULL;
}

static struct emu_ehci_endpoint *model_ep(uint8_t address) {
    for (size_t i = 0; i < dev.num_endpoints; i++) {
        if (dev.endpoints[i].address == address) {
            return &dev.endpoints[i];
        }
    }
    return NULL;
}

// The test device on root port 1 of a controller, configured, with bulk IN
// 0x81 and OUT 0x02 and interrupt IN 0x83 and OUT 0x04, unless the test added
// endpoints of its own.
static struct tendril_hc *start_with(bool ac64, bool own) {
    emu_ehci_init(&emu, 2);
    emu.ac64 = ac64;
    if (!own) {
        emu_ehci_dev_init(&dev, TENDRIL_SPEED_HIGH);
        emu_ehci_dev_add(&dev, 0, 0, 0x81, TENDRIL_ENDPOINT_XFER_BULK, 512, 0);
        emu_ehci_dev_add(&dev, 0, 0, 0x02, TENDRIL_ENDPOINT_XFER_BULK, 512, 0);
        emu_ehci_dev_add(&dev, 0, 0, 0x83, TENDRIL_ENDPOINT_XFER_INT, 64, 1);
        emu_ehci_dev_add(&dev, 0, 0, 0x04, TENDRIL_ENDPOINT_XFER_INT, 64, 4);
    }
    emu_ehci_plug(&emu, 1, &dev.device);
    struct tendril_hc *hc = emu_ehci_add(&emu, false, false, 0, NULL);
    CHECK(hc != NULL);
    if (hc != NULL) {
        CHECK(emu_ehci_settle(&emu, hc, 5000));
        CHECK(tendril_hc_port_device(hc, 1) != NULL);
    }
    return hc;
}

static struct tendril_hc *start(void) {
    return start_with(false, false);
}

// The controller saw nothing wrong; then the device goes, and the controller.
static void finish(struct tendril_hc *hc) {
    if (hc == NULL) {
        return;
    }
    CHECK(emu.violations == 0);
    CHECK(emu.toggle_errors == 0);
    CHECK(emu.misroutes == 0);
    emu_ehci_remove(&emu, hc);
}

// Control transfers

static void control_transfers(void) {
    struct tendril_hc *hc = start();
    struct tendril_device *d = hc != NULL ? tendril_hc_port_device(hc, 1) : NULL;
    if (d != NULL) {
        static const size_t sizes[] = { 0, 1, 64, 65, 4000, 30000 };
        for (size_t i = 0; i < sizeof(sizes) / sizeof(size_t); i++) {
            size_t n = sizes[i];
            memset(big[0], 0, n);
            dev.ctrl_size = n;
            int st = vendor(d, true, EMU_EHCI_DEV_GIVE, big[0], n, 1000);
            CHECK(st == TENDRIL_OK && moved == n && pattern_ok(big[0], n, 0));
            fill(big[1], n);
            CHECK(vendor(d, false, EMU_EHCI_DEV_TAKE, big[1], n, 1000) == TENDRIL_OK);
            size_t kept = n < 256 ? n : 256;
            CHECK(dev.taken_size == kept && pattern_ok(dev.taken, kept, 0));
        }
        // Short in the first of two data qTDs, and in the second.
        static const size_t shorts[] = { 10, 100, 25000 };
        for (size_t i = 0; i < sizeof(shorts) / sizeof(size_t); i++) {
            dev.ctrl_size = shorts[i];
            int st = vendor(d, true, EMU_EHCI_DEV_GIVE, big[0], 30000, 1000);
            CHECK(st == TENDRIL_OK && moved == shorts[i] && pattern_ok(big[0], moved, 0));
        }
        // A stall in the data stage, and in the status stage.
        CHECK(vendor(d, true, 0x77, big[0], 8, 1000) == TENDRIL_ERR_STALL);
        CHECK(vendor(d, false, 0x77, NULL, 0, 1000) == TENDRIL_ERR_STALL);
        // The pipe works on after them.
        dev.ctrl_size = 8;
        CHECK(vendor(d, true, EMU_EHCI_DEV_GIVE, big[0], 8, 1000) == TENDRIL_OK);
        // A request never answered times out.
        CHECK(vendor(d, true, EMU_EHCI_DEV_NEVER, big[0], 8, 100) == TENDRIL_ERR_TIMEOUT);
        CHECK(vendor(d, false, EMU_EHCI_DEV_NEVER, NULL, 0, 100) == TENDRIL_ERR_TIMEOUT);
        CHECK(vendor(d, true, EMU_EHCI_DEV_GIVE, big[0], 8, 1000) == TENDRIL_OK);
    }
    finish(hc);
}

// An OUT control transfer of whole packets ending in a zero-length one.
static void control_zero_packet(void) {
    struct tendril_hc *hc = start();
    struct tendril_device *d = hc != NULL ? tendril_hc_port_device(hc, 1) : NULL;
    if (d != NULL) {
        struct box b;
        tendril_transfer_init(&b.xfer, tendril_device_ep0(d));
        b.xfer.setup.request_type = VENDOR;
        b.xfer.setup.request = EMU_EHCI_DEV_TAKE;
        b.xfer.setup.length = tendril_le16(128);
        fill(big[0], 128);
        b.xfer.buffer = big[0];
        b.xfer.length = 128;
        b.xfer.flags = TENDRIL_XFER_ZERO_PACKET;
        b.xfer.callback = box_done;
        b.xfer.context = &b;
        b.done = false;
        CHECK(tendril_transfer_submit(&b.xfer) == TENDRIL_OK);
        CHECK(wait_box(hc, &b, 1000) == TENDRIL_OK && dev.taken_size == 128);
    }
    finish(hc);
}

static bool short_data;

// Holds the controller up for 200 ms once a control transfer's data stage came
// back short, before its status stage.
static void hold_after_data(struct emu_ehci *e, int kind, uint32_t *desc, size_t index) {
    (void)index;
    uint32_t token = desc[6];
    if (kind == EMU_EHCI_WROTE_QH && ((token >> 8) & 3) == 1 && (token >> 16) != 0) {
        short_data = true;
        e->stall = 8 * 200;
        e->write_hook = NULL;
    }
}

static bool data_short(void *ctx) {
    (void)ctx;
    return short_data;
}

static void control_submit(
    struct box *b,
    struct tendril_device *d,
    uint8_t request,
    void *buf,
    size_t n
) {
    tendril_transfer_init(&b->xfer, tendril_device_ep0(d));
    b->xfer.setup.request_type = VENDOR_IN;
    b->xfer.setup.request = request;
    b->xfer.setup.length = tendril_le16((uint16_t)n);
    b->xfer.buffer = buf;
    b->xfer.length = n;
    b->xfer.callback = box_done;
    b->xfer.context = b;
    b->done = false;
    CHECK(tendril_transfer_submit(&b->xfer) == TENDRIL_OK);
}

// A transfer queued behind a control transfer is cancelled between the
// latter's short data stage and its status stage, which it still gets.
static void control_cancel_behind(void) {
    struct tendril_hc *hc = start();
    struct tendril_device *d = hc != NULL ? tendril_hc_port_device(hc, 1) : NULL;
    if (d != NULL) {
        static struct box a;
        static struct box b;
        dev.ctrl_size = 8;
        short_data = false;
        emu.write_hook = hold_after_data;
        control_submit(&a, d, EMU_EHCI_DEV_GIVE, big[0], 64);
        control_submit(&b, d, EMU_EHCI_DEV_NEVER, big[1], 8);
        CHECK(emu_ehci_run_until(&emu, hc, data_short, NULL, 1000));
        tendril_transfer_cancel(&b.xfer);
        CHECK(wait_box(hc, &b, 1000) == TENDRIL_ERR_CANCELLED);
        CHECK(wait_box(hc, &a, 1000) == TENDRIL_OK && a.xfer.actual == 8);
    }
    finish(hc);
}

static void control_errors(void) {
    struct tendril_hc *hc = start();
    struct tendril_device *d = hc != NULL ? tendril_hc_port_device(hc, 1) : NULL;
    if (d != NULL) {
        dev.ctrl_size = 16;
        // Retried past one error, and failed after three.
        emu_ehci_fault(&emu, &dev.device, 0, EMU_EHCI_FAULT_XACT, 1);
        CHECK(vendor(d, true, EMU_EHCI_DEV_GIVE, big[0], 16, 1000) == TENDRIL_OK);
        emu_ehci_fault(&emu, &dev.device, 0, EMU_EHCI_FAULT_XACT, 3);
        CHECK(vendor(d, true, EMU_EHCI_DEV_GIVE, big[0], 16, 1000) == TENDRIL_ERR_IO);
        emu_ehci_fault(&emu, &dev.device, 0, EMU_EHCI_FAULT_DBE, 3);
        CHECK(vendor(d, true, EMU_EHCI_DEV_GIVE, big[0], 16, 1000) == TENDRIL_ERR_OVERRUN);
        emu_ehci_fault(&emu, &dev.device, 0, EMU_EHCI_FAULT_BABBLE, 1);
        CHECK(vendor(d, true, EMU_EHCI_DEV_GIVE, big[0], 16, 1000) == TENDRIL_ERR_BABBLE);
        CHECK(vendor(d, true, EMU_EHCI_DEV_GIVE, big[0], 16, 1000) == TENDRIL_OK);
    }
    finish(hc);
}

// Bulk transfers

static void bulk_sizes(bool ac64) {
    struct tendril_hc *hc = start_with(ac64, false);
    struct tendril_endpoint *in = hc != NULL ? endpoint(hc, 0x81) : NULL;
    struct tendril_endpoint *out = hc != NULL ? endpoint(hc, 0x02) : NULL;
    if (in != NULL && out != NULL) {
        static const size_t sizes[] = { 0, 1, 512, 513, 20480, 40000, 65536 };
        struct emu_ehci_endpoint *min = model_ep(0x81);
        struct emu_ehci_endpoint *mout = model_ep(0x02);
        for (size_t i = 0; i < sizeof(sizes) / sizeof(size_t); i++) {
            size_t n = sizes[i];
            size_t actual = 0;
            fill(big[1], n);
            size_t before = mout->bytes;
            CHECK(run(hc, out, big[1], n, 0, &actual) == TENDRIL_OK && actual == n);
            CHECK(mout->bytes == before + n);
            min->give = n;
            uint8_t seq = min->seq;
            memset(big[0], 0, sizeof(big[0]));
            CHECK(run(hc, in, big[0], n, 0, &actual) == TENDRIL_OK);
            CHECK(actual == n && pattern_ok(big[0], n, seq));
        }
        // Short reads, in the first qTD and in a later one.
        static const size_t shorts[] = { 0, 100, 512, 30000 };
        for (size_t i = 0; i < sizeof(shorts) / sizeof(size_t); i++) {
            size_t actual = 0;
            min->give = shorts[i];
            uint8_t seq = min->seq;
            CHECK(run(hc, in, big[0], 40000, 0, &actual) == TENDRIL_OK);
            CHECK(actual == shorts[i] && pattern_ok(big[0], actual, seq));
            min->give = shorts[i];
            int st = run(hc, in, big[0], 40000, TENDRIL_XFER_SHORT_NOT_OK, &actual);
            CHECK(st == TENDRIL_ERR_SHORT);
        }
        // Zero-length packets after whole ones, and none after a partial one.
        size_t actual = 0;
        CHECK(run(hc, out, big[1], 1024, TENDRIL_XFER_ZERO_PACKET, &actual) == TENDRIL_OK);
        CHECK(run(hc, out, big[1], 1000, TENDRIL_XFER_ZERO_PACKET, &actual) == TENDRIL_OK);
        CHECK(run(hc, out, big[1], 0, TENDRIL_XFER_ZERO_PACKET, &actual) == TENDRIL_OK);
        // Buffers starting inside a page, so that five pages hold less than a
        // qTD's most, and mapped a page at a time.
        glue_map_split(4096);
        for (size_t off = 100; off < 300; off += 100) {
            fill(big[1] + off, 50000);
            CHECK(run(hc, out, big[1] + off, 50000, 0, &actual) == TENDRIL_OK);
            min->give = 50000;
            uint8_t seq = min->seq;
            CHECK(run(hc, in, big[0] + off, 50000, 0, &actual) == TENDRIL_OK);
            CHECK(actual == 50000 && pattern_ok(big[0] + off, actual, seq));
        }
        glue_map_split(0);
    }
    finish(hc);
}

static void bulk_transfers(void) {
    bulk_sizes(false);
}

static void bulk_transfers_64bit(void) {
    bulk_sizes(true);
}

// Transfers queued one behind another, a short one skipping on to the next.
static void bulk_queue(void) {
    struct tendril_hc *hc = start();
    struct tendril_endpoint *in = hc != NULL ? endpoint(hc, 0x81) : NULL;
    if (in != NULL) {
        struct emu_ehci_endpoint *min = model_ep(0x81);
        static struct box b[4];
        min->ready = 0;
        min->give = 700;
        for (size_t i = 0; i < 4; i++) {
            CHECK(submit(&b[i], in, big[i], 30000, 0) == TENDRIL_OK);
        }
        emu_ehci_run(&emu, hc, 5);
        CHECK(!b[0].done);
        min->ready = SIZE_MAX;
        for (size_t i = 0; i < 4; i++) {
            CHECK(wait_box(hc, &b[i], 1000) == TENDRIL_OK && b[i].xfer.actual == 700);
            CHECK(pattern_ok(big[i], 700, (uint8_t)i));
        }
    }
    finish(hc);
}

// Halts, the transfers queued behind them, and clearing them.
static void bulk_halt(void) {
    struct tendril_hc *hc = start();
    struct tendril_endpoint *in = hc != NULL ? endpoint(hc, 0x81) : NULL;
    if (in != NULL) {
        struct emu_ehci_endpoint *min = model_ep(0x81);
        static struct box b[3];
        min->ready = 0;
        for (size_t i = 0; i < 3; i++) {
            CHECK(submit(&b[i], in, big[i], 512, 0) == TENDRIL_OK);
        }
        emu_ehci_run(&emu, hc, 5);
        min->fail = TENDRIL_ERR_STALL;
        min->fail_count = 1;
        CHECK(wait_box(hc, &b[0], 1000) == TENDRIL_ERR_STALL);
        CHECK(wait_box(hc, &b[1], 1000) == TENDRIL_ERR_HALTED);
        CHECK(wait_box(hc, &b[2], 1000) == TENDRIL_ERR_HALTED);
        size_t actual;
        CHECK(run(hc, in, big[0], 512, 0, &actual) == TENDRIL_ERR_HALTED);
        struct op op = { false, 0 };
        CHECK(finish_op(hc, &op, tendril_endpoint_clear_halt(in, op_done, &op)) == TENDRIL_OK);
        min->ready = SIZE_MAX;
        min->give = 512;
        for (size_t i = 0; i < 3; i++) {
            CHECK(run(hc, in, big[0], 512, 0, &actual) == TENDRIL_OK && actual == 512);
        }
    }
    finish(hc);
}

static void bulk_errors(void) {
    struct tendril_hc *hc = start();
    struct tendril_endpoint *in = hc != NULL ? endpoint(hc, 0x81) : NULL;
    struct tendril_endpoint *out = hc != NULL ? endpoint(hc, 0x02) : NULL;
    if (in != NULL && out != NULL) {
        static const struct {
            int kind;
            size_t count;
            int status;
        } faults[] = {
            { EMU_EHCI_FAULT_XACT, 1, TENDRIL_OK },
            { EMU_EHCI_FAULT_XACT, 2, TENDRIL_OK },
            { EMU_EHCI_FAULT_XACT, 3, TENDRIL_ERR_IO },
            { EMU_EHCI_FAULT_DBE, 3, TENDRIL_ERR_OVERRUN },
            { EMU_EHCI_FAULT_BABBLE, 1, TENDRIL_ERR_BABBLE }
        };
        for (size_t i = 0; i < sizeof(faults) / sizeof(faults[0]); i++) {
            for (size_t dir = 0; dir < 2; dir++) {
                struct tendril_endpoint *ep = dir == 0 ? in : out;
                uint8_t address = dir == 0 ? 0x81 : 0x02;
                size_t actual;
                emu_ehci_fault(&emu, &dev.device, address, faults[i].kind, faults[i].count);
                int st = run(hc, ep, big[0], 512, 0, &actual);
                CHECK(st == faults[i].status);
                if (st != TENDRIL_OK) {
                    struct op op = { false, 0 };
                    st = tendril_endpoint_clear_halt(ep, op_done, &op);
                    CHECK(finish_op(hc, &op, st) == TENDRIL_OK);
                }
                CHECK(run(hc, ep, big[0], 512, 0, &actual) == TENDRIL_OK);
            }
        }
        // The model's own errors.
        struct emu_ehci_endpoint *min = model_ep(0x81);
        static const int errors[] = {
            TENDRIL_ERR_BABBLE, TENDRIL_ERR_OVERRUN, TENDRIL_ERR_IO
        };
        static const int seen[] = {
            TENDRIL_ERR_BABBLE, TENDRIL_ERR_OVERRUN, TENDRIL_ERR_IO
        };
        for (size_t i = 0; i < sizeof(errors) / sizeof(int); i++) {
            size_t actual;
            min->fail = errors[i];
            min->fail_count = 3;
            CHECK(run(hc, in, big[0], 512, 0, &actual) == seen[i]);
            struct op op = { false, 0 };
            int st = tendril_endpoint_clear_halt(in, op_done, &op);
            CHECK(finish_op(hc, &op, st) == TENDRIL_OK);
        }
    }
    finish(hc);
}

// Cancellation

static void cancel_head(void) {
    struct tendril_hc *hc = start();
    struct tendril_endpoint *in = hc != NULL ? endpoint(hc, 0x81) : NULL;
    if (in != NULL) {
        struct emu_ehci_endpoint *min = model_ep(0x81);
        static struct box b[3];
        min->ready = 0;
        for (size_t i = 0; i < 3; i++) {
            CHECK(submit(&b[i], in, big[i], 1024, 0) == TENDRIL_OK);
        }
        emu_ehci_run(&emu, hc, 5);
        // The one in the overlay, then one queued behind another.
        tendril_transfer_cancel(&b[0].xfer);
        CHECK(wait_box(hc, &b[0], 1000) == TENDRIL_ERR_CANCELLED);
        emu_ehci_run(&emu, hc, 2);
        tendril_transfer_cancel(&b[2].xfer);
        CHECK(wait_box(hc, &b[2], 1000) == TENDRIL_ERR_CANCELLED);
        CHECK(!b[1].done);
        min->ready = SIZE_MAX;
        min->give = 100;
        CHECK(wait_box(hc, &b[1], 1000) == TENDRIL_OK && b[1].xfer.actual == 100);
        size_t actual;
        CHECK(run(hc, in, big[0], 1024, 0, &actual) == TENDRIL_OK);
        // Timed out.
        min->ready = 0;
        struct tendril_transfer t;
        tendril_transfer_init(&t, in);
        t.buffer = big[0];
        t.length = 64;
        t.timeout_ms = 50;
        CHECK(tendril_transfer_run(&t) == TENDRIL_ERR_TIMEOUT);
    }
    finish(hc);
}

static bool first_done;

// Holds the controller up for 200 ms once it has finished a transfer of the
// bulk IN endpoint, with the overlay on the transfer's last qTD.
static void hold_after_bulk(struct emu_ehci *e, int kind, uint32_t *desc, size_t index) {
    (void)index;
    if (kind == EMU_EHCI_WROTE_QH && ((desc[1] >> 8) & 0xf) == 1 && (desc[6] & 0x80) == 0) {
        first_done = true;
        e->stall = 8 * 200;
        e->write_hook = NULL;
    }
}

static bool bulk_held(void *ctx) {
    (void)ctx;
    return first_done;
}

// A transfer cancelled behind one that finished, with the overlay still on the
// latter's last qTD: the one queued behind them runs.
static void cancel_after_done(void) {
    struct tendril_hc *hc = start();
    struct tendril_endpoint *in = hc != NULL ? endpoint(hc, 0x81) : NULL;
    if (in != NULL) {
        static struct box b[3];
        first_done = false;
        emu.write_hook = hold_after_bulk;
        for (size_t i = 0; i < 3; i++) {
            CHECK(submit(&b[i], in, big[i], 512, 0) == TENDRIL_OK);
        }
        CHECK(emu_ehci_run_until(&emu, hc, bulk_held, NULL, 1000));
        CHECK(wait_box(hc, &b[0], 100) == TENDRIL_OK);
        tendril_transfer_cancel(&b[1].xfer);
        CHECK(wait_box(hc, &b[1], 1000) == TENDRIL_ERR_CANCELLED);
        CHECK(wait_box(hc, &b[2], 1000) == TENDRIL_OK && b[2].xfer.actual == 512);
    }
    finish(hc);
}

// Transfers cancelled on two queue heads before the doorbell is answered, and
// on one that finished before its cancellation was seen.
static void cancel_many(void) {
    struct tendril_hc *hc = start();
    struct tendril_endpoint *in = hc != NULL ? endpoint(hc, 0x81) : NULL;
    struct tendril_endpoint *out = hc != NULL ? endpoint(hc, 0x02) : NULL;
    if (in != NULL && out != NULL) {
        struct emu_ehci_endpoint *min = model_ep(0x81);
        struct emu_ehci_endpoint *mout = model_ep(0x02);
        static struct box b[4];
        min->ready = 0;
        mout->ready = 0;
        CHECK(submit(&b[0], in, big[0], 512, 0) == TENDRIL_OK);
        CHECK(submit(&b[1], in, big[1], 512, 0) == TENDRIL_OK);
        CHECK(submit(&b[2], out, big[2], 512, 0) == TENDRIL_OK);
        emu_ehci_run(&emu, hc, 5);
        tendril_transfer_cancel(&b[0].xfer);
        tendril_transfer_cancel(&b[1].xfer);
        tendril_transfer_cancel(&b[2].xfer);
        CHECK(wait_box(hc, &b[0], 1000) == TENDRIL_ERR_CANCELLED);
        CHECK(wait_box(hc, &b[1], 1000) == TENDRIL_ERR_CANCELLED);
        CHECK(wait_box(hc, &b[2], 1000) == TENDRIL_ERR_CANCELLED);
        // Done on the bus, cancelled before the driver looked.
        mout->ready = SIZE_MAX;
        CHECK(submit(&b[3], out, big[3], 300, 0) == TENDRIL_OK);
        glue_set_now(glue_time() + 250000);
        emu_ehci_update(&emu);
        tendril_transfer_cancel(&b[3].xfer);
        CHECK(wait_box(hc, &b[3], 1000) == TENDRIL_ERR_CANCELLED);
        CHECK(b[3].xfer.actual == 300);
        // The same, of an IN transfer that got nothing.
        min->ready = SIZE_MAX;
        min->give = 0;
        CHECK(submit(&b[3], in, big[3], 512, 0) == TENDRIL_OK);
        glue_set_now(glue_time() + 250000);
        emu_ehci_update(&emu);
        tendril_transfer_cancel(&b[3].xfer);
        CHECK(wait_box(hc, &b[3], 1000) == TENDRIL_ERR_CANCELLED);
        CHECK(b[3].xfer.actual == 0);
        min->give = 512;
        size_t actual;
        CHECK(run(hc, in, big[0], 512, 0, &actual) == TENDRIL_OK);
        CHECK(run(hc, out, big[0], 512, 0, &actual) == TENDRIL_OK);
    }
    finish(hc);
}

// The doorbell never answered: the unlink goes on after a while.
static void cancel_no_doorbell(void) {
    struct tendril_hc *hc = start();
    struct tendril_endpoint *in = hc != NULL ? endpoint(hc, 0x81) : NULL;
    if (in != NULL) {
        struct emu_ehci_endpoint *min = model_ep(0x81);
        struct box b;
        min->ready = 0;
        CHECK(submit(&b, in, big[0], 512, 0) == TENDRIL_OK);
        emu_ehci_run(&emu, hc, 5);
        emu.no_iaa = true;
        tendril_transfer_cancel(&b.xfer);
        CHECK(wait_box(hc, &b, 1000) == TENDRIL_ERR_CANCELLED);
        emu.no_iaa = false;
        min->ready = SIZE_MAX;
        size_t actual;
        CHECK(run(hc, in, big[0], 512, 0, &actual) == TENDRIL_OK);
    }
    finish(hc);
}

// A halt seen together with the cancellation of what was queued behind it.
static void cancel_behind_halt(void) {
    struct tendril_hc *hc = start();
    struct tendril_endpoint *in = hc != NULL ? endpoint(hc, 0x81) : NULL;
    if (in != NULL) {
        struct emu_ehci_endpoint *min = model_ep(0x81);
        static struct box b[2];
        min->ready = 0;
        CHECK(submit(&b[0], in, big[0], 512, 0) == TENDRIL_OK);
        CHECK(submit(&b[1], in, big[1], 512, 0) == TENDRIL_OK);
        emu_ehci_run(&emu, hc, 5);
        min->fail = TENDRIL_ERR_STALL;
        min->fail_count = 1;
        glue_set_now(glue_time() + 250000);
        emu_ehci_update(&emu);
        tendril_transfer_cancel(&b[1].xfer);
        CHECK(wait_box(hc, &b[0], 1000) == TENDRIL_ERR_STALL);
        CHECK(wait_box(hc, &b[1], 1000) == TENDRIL_ERR_CANCELLED);
        struct op op = { false, 0 };
        CHECK(finish_op(hc, &op, tendril_endpoint_clear_halt(in, op_done, &op)) == TENDRIL_OK);
        min->ready = SIZE_MAX;
        size_t actual;
        CHECK(run(hc, in, big[0], 512, 0, &actual) == TENDRIL_OK);
    }
    finish(hc);
}

// Interrupt transfers

static void interrupt_transfers(void) {
    emu_ehci_dev_init(&dev, TENDRIL_SPEED_HIGH);
    // Every interval from a microframe to past the tree's 256 frames, and two
    // endpoints at the same level.
    static const uint8_t intervals[] = { 1, 2, 3, 4, 5, 9, 12, 16, 4 };
    for (size_t i = 0; i < sizeof(intervals); i++) {
        emu_ehci_dev_add(
            &dev, 0, 0, (uint8_t)(0x81 + i), TENDRIL_ENDPOINT_XFER_INT, 64, intervals[i]
        );
    }
    emu_ehci_dev_add(&dev, 0, 0, 0x0a, TENDRIL_ENDPOINT_XFER_INT, 0x1400, 1);
    emu_ehci_dev_add(&dev, 0, 0, 0x8a, TENDRIL_ENDPOINT_XFER_INT, 0x0c00, 2);
    struct tendril_hc *hc = start_with(false, true);
    if (hc != NULL && tendril_hc_port_device(hc, 1) != NULL) {
        for (size_t i = 0; i < sizeof(intervals); i++) {
            struct tendril_endpoint *ep = endpoint(hc, (uint8_t)(0x81 + i));
            size_t actual = 0;
            CHECK(ep != NULL && run(hc, ep, big[0], 64, 0, &actual) == TENDRIL_OK);
            CHECK(actual == 64);
            model_ep((uint8_t)(0x81 + i))->give = 10;
            CHECK(ep != NULL && run(hc, ep, big[0], 64, 0, &actual) == TENDRIL_OK);
            CHECK(actual == 10);
        }
        struct tendril_endpoint *hb = endpoint(hc, 0x0a);
        size_t actual = 0;
        fill(big[1], 3072);
        CHECK(hb != NULL && run(hc, hb, big[1], 3072, 0, &actual) == TENDRIL_OK);
        struct tendril_endpoint *hb_in = endpoint(hc, 0x8a);
        model_ep(0x8a)->give = 2048;
        CHECK(hb_in != NULL && run(hc, hb_in, big[0], 2048, 0, &actual) == TENDRIL_OK);
        CHECK(actual == 2048);
        // A cancelled interrupt transfer waits out the frames the controller
        // may still be in.
        struct emu_ehci_endpoint *m = model_ep(0x81);
        m->ready = 0;
        struct box b;
        CHECK(submit(&b, endpoint(hc, 0x81), big[0], 64, 0) == TENDRIL_OK);
        emu_ehci_run(&emu, hc, 3);
        tendril_transfer_cancel(&b.xfer);
        CHECK(wait_box(hc, &b, 1000) == TENDRIL_ERR_CANCELLED);
        m->ready = SIZE_MAX;
        CHECK(run(hc, endpoint(hc, 0x81), big[0], 64, 0, &actual) == TENDRIL_OK);
        // A stall halts the endpoint as on bulk ones.
        m->fail = TENDRIL_ERR_STALL;
        m->fail_count = 1;
        CHECK(run(hc, endpoint(hc, 0x81), big[0], 64, 0, &actual) == TENDRIL_ERR_STALL);
    }
    finish(hc);
}

// The controller stops without a word, its registers reading as they did,
// while a cancelled interrupt transfer waits for frames to pass: the frame
// number standing still gives it away, and it is started again.
static void silent_stop(void) {
    struct tendril_hc *hc = start();
    struct tendril_endpoint *ep = hc != NULL ? endpoint(hc, 0x83) : NULL;
    if (ep != NULL) {
        struct emu_ehci_endpoint *m = model_ep(0x83);
        m->ready = 0;
        struct box b;
        CHECK(submit(&b, ep, big[0], 64, 0) == TENDRIL_OK);
        emu_ehci_run(&emu, hc, 3);
        emu_ehci_freeze(&emu);
        tendril_transfer_cancel(&b.xfer);
        int st = wait_box(hc, &b, 1000);
        CHECK(st != TENDRIL_OK && st != NEVER);
        CHECK(glue_logged("frame number stopped"));
        m->ready = SIZE_MAX;
        CHECK(emu_ehci_settle(&emu, hc, 5000));
        size_t actual = 0;
        ep = endpoint(hc, 0x83);
        CHECK(ep != NULL && run(hc, ep, big[0], 64, 0, &actual) == TENDRIL_OK);
    }
    finish(hc);
}

// Alternate settings and configurations open and close endpoints.
static void alternate_settings(void) {
    emu_ehci_dev_init(&dev, TENDRIL_SPEED_HIGH);
    emu_ehci_dev_add(&dev, 0, 1, 0x81, TENDRIL_ENDPOINT_XFER_BULK, 512, 0);
    emu_ehci_dev_add(&dev, 0, 1, 0x82, TENDRIL_ENDPOINT_XFER_INT, 64, 4);
    emu_ehci_dev_add(&dev, 0, 1, 0x83, TENDRIL_ENDPOINT_XFER_INT, 64, 4);
    emu_ehci_dev_add(&dev, 0, 1, 0x84, TENDRIL_ENDPOINT_XFER_INT, 64, 4);
    emu_ehci_dev_add(&dev, 0, 2, 0x81, TENDRIL_ENDPOINT_XFER_BULK, 64, 0);
    struct tendril_hc *hc = start_with(false, true);
    struct tendril_device *d = hc != NULL ? tendril_hc_port_device(hc, 1) : NULL;
    if (d != NULL) {
        struct tendril_interface *intf = tendril_device_find_interface(d, 0);
        static const uint8_t alts[] = { 1, 2, 1, 0, 1 };
        for (size_t i = 0; i < sizeof(alts); i++) {
            struct op op = { false, 0 };
            int st = tendril_interface_set_alt(intf, alts[i], op_done, &op);
            CHECK(finish_op(hc, &op, st) == TENDRIL_OK);
            struct tendril_endpoint *ep = endpoint(hc, 0x81);
            size_t actual = 0;
            CHECK(alts[i] == 0 || (ep != NULL && run(hc, ep, big[0], 64, 0, &actual) == 0));
        }
        // Queue heads of one level taken out first, last, and in the middle.
        static const uint8_t order[] = { 2, 0 };
        for (size_t i = 0; i < sizeof(order); i++) {
            struct op op = { false, 0 };
            int st = tendril_interface_set_alt(intf, order[i], op_done, &op);
            CHECK(finish_op(hc, &op, st) == TENDRIL_OK);
        }
        struct op op = { false, 0 };
        int st = tendril_device_set_configuration(d, 0, op_done, &op);
        CHECK(finish_op(hc, &op, st) == TENDRIL_OK);
        op.done = false;
        st = tendril_device_set_configuration(d, 1, op_done, &op);
        CHECK(finish_op(hc, &op, st) == TENDRIL_OK);
    }
    finish(hc);
}

// A device unplugged with transfers outstanding.
static void unplug_pending(void) {
    struct tendril_hc *hc = start();
    struct tendril_endpoint *in = hc != NULL ? endpoint(hc, 0x81) : NULL;
    struct tendril_endpoint *iin = hc != NULL ? endpoint(hc, 0x83) : NULL;
    if (in != NULL && iin != NULL) {
        model_ep(0x81)->ready = 0;
        model_ep(0x83)->ready = 0;
        static struct box b[3];
        CHECK(submit(&b[0], in, big[0], 512, 0) == TENDRIL_OK);
        CHECK(submit(&b[1], in, big[1], 512, 0) == TENDRIL_OK);
        CHECK(submit(&b[2], iin, big[2], 64, 0) == TENDRIL_OK);
        emu_ehci_run(&emu, hc, 5);
        emu_ehci_plug(&emu, 1, NULL);
        for (size_t i = 0; i < 3; i++) {
            int st = wait_box(hc, &b[i], 1000);
            CHECK(st != TENDRIL_OK && st != NEVER);
        }
    }
    finish(hc);
}

// Allocations failing in turn while transfers are submitted and endpoints
// opened.
static void allocation_failures(void) {
    for (size_t n = 1; n < 40; n++) {
        struct tendril_hc *hc = start();
        struct tendril_device *d = hc != NULL ? tendril_hc_port_device(hc, 1) : NULL;
        struct tendril_endpoint *out = hc != NULL ? endpoint(hc, 0x02) : NULL;
        if (d == NULL || out == NULL) {
            finish(hc);
            continue;
        }
        glue_fail_alloc(n);
        size_t actual = 0;
        dev.ctrl_size = 40000;
        (void)vendor(d, true, EMU_EHCI_DEV_GIVE, big[0], 40000, 1000);
        (void)run(hc, out, big[1], 65536, 0, &actual);
        struct tendril_interface *intf = tendril_device_find_interface(d, 0);
        struct op op = { false, 0 };
        (void)finish_op(hc, &op, tendril_interface_set_alt(intf, 0, op_done, &op));
        glue_fail_alloc(0);
        finish(hc);
    }
}

// Zero-length OUT transfers queued on an endpoint that NAKs, each taking a
// qTD, until the qTD pool has `left` free; the number queued in *queued.
static struct box zeros[256];

static bool pool_edge(struct tendril_endpoint *out, size_t left, size_t *queued) {
    size_t grown[2] = { 0 };
    size_t growths = 0;
    size_t n = *queued;
    while (growths < 2 && n < 256) {
        size_t before = glue_allocations();
        if (submit(&zeros[n], out, NULL, 0, 0) != TENDRIL_OK) {
            return false;
        }
        if (glue_allocations() != before) {
            grown[growths++] = n;
        }
        n++;
    }
    // The pool grew at grown[1], and holds a chunk's less one since.
    size_t chunk = grown[1] - grown[0];
    size_t target = grown[1] + chunk - left;
    while (n < target && n < 256) {
        if (submit(&zeros[n], out, NULL, 0, 0) != TENDRIL_OK) {
            return false;
        }
        n++;
    }
    *queued = n;
    return n == target;
}

// qTDs that cannot be had for a transfer's dummy, its data stage, its status
// stage, and the second qTD of a long bulk transfer.
static void qtd_pool_exhausted(void) {
    static const size_t lefts[] = { 0, 1, 2, 1 };
    for (size_t i = 0; i < sizeof(lefts) / sizeof(size_t); i++) {
        struct tendril_hc *hc = start_with(true, false);
        struct tendril_device *d = hc != NULL ? tendril_hc_port_device(hc, 1) : NULL;
        struct tendril_endpoint *out = hc != NULL ? endpoint(hc, 0x02) : NULL;
        struct tendril_endpoint *in = hc != NULL ? endpoint(hc, 0x81) : NULL;
        if (d == NULL || out == NULL || in == NULL) {
            finish(hc);
            continue;
        }
        model_ep(0x02)->ready = 0;
        size_t queued = 0;
        CHECK(pool_edge(out, lefts[i], &queued));
        glue_fail_alloc(1);
        int st;
        struct box b;
        if (i == 0) {
            st = submit(&b, in, big[0], 64, 0);
        } else if (i == 3) {
            st = submit(&b, in, big[0], 30000, 0);
        } else {
            dev.ctrl_size = 8;
            st = vendor(d, true, EMU_EHCI_DEV_GIVE, big[0], 8, 100);
        }
        glue_fail_alloc(0);
        CHECK(st == TENDRIL_ERR_NO_MEMORY);
        for (size_t q = 0; q < queued; q++) {
            tendril_transfer_cancel(&zeros[q].xfer);
        }
        for (size_t q = 0; q < queued; q++) {
            CHECK(wait_box(hc, &zeros[q], 1000) == TENDRIL_ERR_CANCELLED);
        }
        model_ep(0x02)->ready = SIZE_MAX;
        size_t actual;
        CHECK(run(hc, out, big[1], 64, 0, &actual) == TENDRIL_OK);
        finish(hc);
    }
}

// Cancellations that leave transfers of every kind behind, with the overlay
// holding one of them, or a control transfer between its stages.
static void cancel_leaving(void) {
    struct tendril_hc *hc = start();
    struct tendril_device *d = hc != NULL ? tendril_hc_port_device(hc, 1) : NULL;
    struct tendril_endpoint *in = hc != NULL ? endpoint(hc, 0x81) : NULL;
    struct tendril_endpoint *out = hc != NULL ? endpoint(hc, 0x02) : NULL;
    if (d != NULL && in != NULL && out != NULL) {
        static struct box b[4];
        model_ep(0x81)->ready = 0;
        model_ep(0x02)->ready = 0;
        for (size_t i = 0; i < 2; i++) {
            CHECK(submit(&b[2 * i], in, big[2 * i], 512, 0) == TENDRIL_OK);
            CHECK(submit(&b[2 * i + 1], out, big[2 * i + 1], 512, 0) == TENDRIL_OK);
        }
        emu_ehci_run(&emu, hc, 3);
        // The overlay holds the first of each; the second goes.
        tendril_transfer_cancel(&b[2].xfer);
        tendril_transfer_cancel(&b[3].xfer);
        CHECK(wait_box(hc, &b[2], 1000) == TENDRIL_ERR_CANCELLED);
        CHECK(wait_box(hc, &b[3], 1000) == TENDRIL_ERR_CANCELLED);
        model_ep(0x81)->ready = SIZE_MAX;
        model_ep(0x02)->ready = SIZE_MAX;
        CHECK(wait_box(hc, &b[0], 1000) == TENDRIL_OK);
        CHECK(wait_box(hc, &b[1], 1000) == TENDRIL_OK);
        // Two control transfers, the second cancelled behind the first.
        static struct box c[2];
        for (size_t i = 0; i < 2; i++) {
            tendril_transfer_init(&c[i].xfer, tendril_device_ep0(d));
            c[i].xfer.setup.request_type = VENDOR_IN;
            c[i].xfer.setup.request = i == 0 ? EMU_EHCI_DEV_NEVER : EMU_EHCI_DEV_GIVE;
            c[i].xfer.setup.length = tendril_le16(8);
            c[i].xfer.buffer = big[i];
            c[i].xfer.length = 8;
            c[i].xfer.callback = box_done;
            c[i].xfer.context = &c[i];
            c[i].done = false;
            CHECK(tendril_transfer_submit(&c[i].xfer) == TENDRIL_OK);
        }
        emu_ehci_run(&emu, hc, 3);
        tendril_transfer_cancel(&c[1].xfer);
        CHECK(wait_box(hc, &c[1], 1000) == TENDRIL_ERR_CANCELLED);
        tendril_transfer_cancel(&c[0].xfer);
        CHECK(wait_box(hc, &c[0], 1000) == TENDRIL_ERR_CANCELLED);
        // One cancelled between its data and status stages.
        dev.ctrl_size = 8;
        tendril_transfer_init(&c[0].xfer, tendril_device_ep0(d));
        c[0].xfer.setup.request_type = VENDOR_IN;
        c[0].xfer.setup.request = EMU_EHCI_DEV_GIVE;
        c[0].xfer.setup.length = tendril_le16(8);
        c[0].xfer.buffer = big[0];
        c[0].xfer.length = 8;
        c[0].xfer.callback = box_done;
        c[0].xfer.context = &c[0];
        c[0].done = false;
        CHECK(tendril_transfer_submit(&c[0].xfer) == TENDRIL_OK);
        glue_set_now(emu.next_uframe);
        emu_ehci_update(&emu);
        tendril_transfer_cancel(&c[0].xfer);
        CHECK(wait_box(hc, &c[0], 1000) == TENDRIL_ERR_CANCELLED);
        CHECK(c[0].xfer.actual == 8);
        size_t actual;
        CHECK(vendor(d, true, EMU_EHCI_DEV_GIVE, big[0], 8, 1000) == TENDRIL_OK);
        // Queue heads unlinked while the doorbell goes unanswered for a while.
        model_ep(0x81)->ready = 0;
        model_ep(0x02)->ready = 0;
        CHECK(submit(&b[0], in, big[0], 512, 0) == TENDRIL_OK);
        CHECK(submit(&b[1], out, big[1], 512, 0) == TENDRIL_OK);
        emu_ehci_run(&emu, hc, 3);
        emu.no_iaa = true;
        tendril_transfer_cancel(&b[0].xfer);
        tendril_transfer_cancel(&b[1].xfer);
        emu_ehci_run(&emu, hc, 5);
        emu.no_iaa = false;
        CHECK(wait_box(hc, &b[0], 1000) == TENDRIL_ERR_CANCELLED);
        CHECK(wait_box(hc, &b[1], 1000) == TENDRIL_ERR_CANCELLED);
        model_ep(0x81)->ready = SIZE_MAX;
        model_ep(0x02)->ready = SIZE_MAX;
        CHECK(run(hc, in, big[0], 512, 0, &actual) == TENDRIL_OK);
    }
    finish(hc);
}

// A control transfer whose first data qTD holds an odd number of packets, its
// buffer starting inside a page.
static void control_unaligned(void) {
    struct tendril_hc *hc = start_with(true, false);
    struct tendril_device *d = hc != NULL ? tendril_hc_port_device(hc, 1) : NULL;
    if (d != NULL) {
        dev.ctrl_size = 30000;
        int st = vendor(d, true, EMU_EHCI_DEV_GIVE, big[0] + 64, 30000, 1000);
        CHECK(st == TENDRIL_OK && moved == 30000 && pattern_ok(big[0] + 64, 30000, 0));
        fill(big[1] + 64, 30000);
        st = vendor(d, false, EMU_EHCI_DEV_TAKE, big[1] + 64, 30000, 1000);
        CHECK(st == TENDRIL_OK && pattern_ok(dev.taken, 256, 0));
    }
    finish(hc);
}

// Endpoints of an alternate setting failing to open, after others did, as
// allocations fail in turn.
static void open_failures(void) {
    emu_ehci_dev_init(&dev, TENDRIL_SPEED_HIGH);
    emu_ehci_dev_add(&dev, 0, 1, 0x81, TENDRIL_ENDPOINT_XFER_BULK, 512, 0);
    emu_ehci_dev_add(&dev, 0, 1, 0x82, TENDRIL_ENDPOINT_XFER_ISOC, 512, 1);
    emu_ehci_dev_add(&dev, 0, 1, 0x83, TENDRIL_ENDPOINT_XFER_INT, 64, 1);
    for (size_t e = 4; e < 16; e++) {
        emu_ehci_dev_add(&dev, 0, 1, (uint8_t)e, TENDRIL_ENDPOINT_XFER_BULK, 512, 0);
    }
    struct tendril_hc *hc = start_with(false, true);
    struct tendril_device *d = hc != NULL ? tendril_hc_port_device(hc, 1) : NULL;
    if (d != NULL) {
        struct tendril_interface *intf = tendril_device_find_interface(d, 0);
        bool reached = false;
        for (size_t n = 1; !reached && n < 40; n++) {
            size_t before = glue_allocations();
            glue_fail_alloc(n);
            struct op op = { false, 0 };
            int st = finish_op(hc, &op, tendril_interface_set_alt(intf, 1, op_done, &op));
            reached = glue_allocations() - before < n;
            glue_fail_alloc(0);
            CHECK(st == TENDRIL_OK || st == TENDRIL_ERR_NO_MEMORY);
            op.done = false;
            st = finish_op(hc, &op, tendril_interface_set_alt(intf, 0, op_done, &op));
            CHECK(st == TENDRIL_OK);
        }
    }
    finish(hc);
}

static bool async_seen;

static void async_fn(struct tendril_work *work) {
    (void)work;
    async_seen = true;
}

static bool async_finished(void *ctx) {
    (void)ctx;
    return async_seen;
}

// What the core never asks of the driver, asked directly: a transfer on an
// endpoint not open, a reset of one, or of one with transfers queued, and
// endpoints dropped with transfers outstanding, one of them cancelled after.
static void driver_requests(void) {
    emu_ehci_dev_init(&dev, TENDRIL_SPEED_HIGH);
    emu_ehci_dev_add(&dev, 0, 0, 0x81, TENDRIL_ENDPOINT_XFER_BULK, 512, 0);
    emu_ehci_dev_add(&dev, 0, 0, 0x82, TENDRIL_ENDPOINT_XFER_ISOC, 512, 1);
    emu_ehci_dev_add(&dev, 0, 1, 0x83, TENDRIL_ENDPOINT_XFER_BULK, 512, 0);
    struct tendril_hc *hc = start_with(false, true);
    struct tendril_device *d = hc != NULL ? tendril_hc_port_device(hc, 1) : NULL;
    struct tendril_endpoint *bulk = hc != NULL ? endpoint(hc, 0x81) : NULL;
    struct tendril_endpoint *iso = hc != NULL ? endpoint(hc, 0x82) : NULL;
    struct tendril_interface *intf = d != NULL ? tendril_device_find_interface(d, 0) : NULL;
    if (bulk != NULL && iso != NULL && intf != NULL) {
        // Endpoint 0x83 of alternate setting 1, never opened.
        struct tendril_endpoint closed;
        memset(&closed, 0, sizeof(struct tendril_endpoint));
        closed.dev = d;
        closed.address = 0x83;
        closed.type = TENDRIL_ENDPOINT_XFER_BULK;
        closed.max_packet = 512;
        list_init(&closed.transfers);
        struct tendril_transfer x;
        tendril_transfer_init(&x, &closed);
        struct tendril_async async;
        tendril_async_init(&async, async_fn);
        hc_lock(hc);
        CHECK(hc->ops->submit(hc, &x) == TENDRIL_ERR_INVALID);
        async_seen = false;
        CHECK(hc->ops->endpoint_reset(hc, &closed, &async) == TENDRIL_OK);
        hc_unlock(hc);
        CHECK(emu_ehci_run_until(&emu, hc, async_finished, NULL, 100));
        // A reset of an endpoint with a transfer queued leaves its toggle.
        model_ep(0x81)->ready = 0;
        static struct box b[3];
        CHECK(submit(&b[0], bulk, big[0], 512, 0) == TENDRIL_OK);
        CHECK(submit(&b[1], bulk, big[1], 512, 0) == TENDRIL_OK);
        emu_ehci_run(&emu, hc, 2);
        hc_lock(hc);
        async_seen = false;
        CHECK(hc->ops->endpoint_reset(hc, bulk, &async) == TENDRIL_OK);
        hc_unlock(hc);
        CHECK(emu_ehci_run_until(&emu, hc, async_finished, NULL, 100));
        // Both endpoints dropped with their transfers outstanding.
        static struct tendril_iso_packet packets[16];
        tendril_transfer_init(&b[2].xfer, iso);
        b[2].xfer.buffer = big[2];
        b[2].xfer.length = 16 * 64;
        b[2].xfer.num_iso_packets = 16;
        b[2].xfer.iso_packets = packets;
        b[2].xfer.flags = TENDRIL_XFER_ISO_ASAP;
        b[2].xfer.callback = box_done;
        b[2].xfer.context = &b[2];
        b[2].done = false;
        for (size_t i = 0; i < 16; i++) {
            packets[i].length = 64;
        }
        CHECK(tendril_transfer_submit(&b[2].xfer) == TENDRIL_OK);
        struct tendril_endpoint *drop[] = { bulk, iso };
        // The one cancelled ends with its queue head, once the doorbell is
        // answered.
        emu.no_iaa = true;
        hc_lock(hc);
        async_seen = false;
        CHECK(hc->ops->configure(hc, d, drop, 2, NULL, 0, &async) == TENDRIL_OK);
        hc_unlock(hc);
        tendril_transfer_cancel(&b[0].xfer);
        emu_ehci_run(&emu, hc, 20);
        CHECK(!b[0].done && !b[1].done);
        emu.no_iaa = false;
        CHECK(wait_box(hc, &b[0], 1000) == TENDRIL_ERR_CANCELLED);
        CHECK(wait_box(hc, &b[1], 1000) == TENDRIL_ERR_NO_DEVICE);
        CHECK(wait_box(hc, &b[2], 1000) == TENDRIL_OK);
        CHECK(emu_ehci_run_until(&emu, hc, async_finished, NULL, 100));
    }
    finish(hc);
}

static const struct check_case cases[] = {
    { "control_transfers", control_transfers },
    { "control_zero_packet", control_zero_packet },
    { "control_errors", control_errors },
    { "control_cancel_behind", control_cancel_behind },
    { "bulk_transfers", bulk_transfers },
    { "bulk_transfers_64bit", bulk_transfers_64bit },
    { "bulk_queue", bulk_queue },
    { "bulk_halt", bulk_halt },
    { "bulk_errors", bulk_errors },
    { "cancel_head", cancel_head },
    { "cancel_after_done", cancel_after_done },
    { "cancel_many", cancel_many },
    { "cancel_no_doorbell", cancel_no_doorbell },
    { "cancel_behind_halt", cancel_behind_halt },
    { "interrupt_transfers", interrupt_transfers },
    { "silent_stop", silent_stop },
    { "alternate_settings", alternate_settings },
    { "unplug_pending", unplug_pending },
    { "allocation_failures", allocation_failures },
    { "qtd_pool_exhausted", qtd_pool_exhausted },
    { "cancel_leaving", cancel_leaving },
    { "control_unaligned", control_unaligned },
    { "open_failures", open_failures },
    { "driver_requests", driver_requests }
};

int main(int argc, char **argv) {
    size_t count = sizeof(cases) / sizeof(struct check_case);
    return check_main_iommu(argc, argv, cases, count, IOMMU);
}
