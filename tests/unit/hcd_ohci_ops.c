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

// The OHCI driver's operations called as the core never calls them: port
// features it does not use, endpoints not open, a descriptor closed while a
// cancel waits on it, a poll of a dead controller, buffers laid out as the
// core never lays them out, and endpoint resets amid other work. The driver is
// to take these as well.

// For mmap()'s MAP_ANONYMOUS and MAP_32BIT.
#define _GNU_SOURCE

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <sys/mman.h>
#include <tendril/spec.h>
#include <tendril/tendril.h>
#include <host/check.h>
#include <host/emu_ohci.h>
#include <host/glue.h>
#include <host/model.h>
#include <host/model_loop.h>
#include <host/model_stream.h>

#include "../../src/core.h"

// The bus addresses the glue gives each case (see glue_iommu()).
#define IOMMU GLUE_IOMMU_LOW

#define NEVER (-1)

struct op {
    bool done;
    int status;
};

static struct emu_ohci emu;
static struct model_loop loop;
static struct model_stream stream;
static bool async_done;

static void op_done(void *ctx, int status) {
    struct op *op = ctx;
    op->done = true;
    op->status = status;
}

static bool op_finished(void *ctx) {
    const struct op *op = ctx;
    return op->done;
}

static void async_work(struct tendril_work *work) {
    (void)work;
    async_done = true;
}

static bool async_finished(void *ctx) {
    (void)ctx;
    return async_done;
}

// An asynchronous operation of the driver's, and whether it completed.
struct waiter {
    struct tendril_async async;
    bool done;
};

static void waiter_work(struct tendril_work *work) {
    struct waiter *w = CONTAINER_OF(work, struct waiter, async.work);
    w->done = true;
}

static void waiter_init(struct waiter *w) {
    tendril_async_init(&w->async, waiter_work);
    w->done = false;
}

static bool waiter_finished(void *ctx) {
    const struct waiter *w = ctx;
    return w->done;
}

// Memory below 4 GiB, where the tests lay segments out.
#define LOW_SIZE ((size_t)0x10000)

static uint8_t *low;

static uint8_t *low_memory(void) {
    if (low == NULL) {
        void *p = mmap(
            NULL, LOW_SIZE, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_32BIT, -1, 0
        );
        low = p == MAP_FAILED ? NULL : p;
    }
    return low;
}

static bool xfer_finished(void *ctx) {
    return tendril_transfer_done(ctx);
}

// The loopback device on root port 1 of a root hub as `rh_a` and `rh_b` have
// it, its interface in alternate setting 1.
static struct tendril_device *start(uint32_t rh_a, uint32_t rh_b) {
    emu_ohci_init(&emu, 2);
    emu.rh_a = rh_a;
    emu.rh_b = rh_b;
    model_loop_init(&loop, TENDRIL_SPEED_FULL);
    emu_ohci_plug(&emu, 1, &loop.device);
    struct tendril_hc_config config = { 0 };
    if (!CHECK(emu_ohci_add(&emu, &config) == TENDRIL_OK)) {
        return NULL;
    }
    CHECK(emu_ohci_settle(&emu, 10000));
    struct tendril_device *dev = tendril_hc_port_device(emu.hc, 1);
    struct tendril_interface *intf = NULL;
    if (dev != NULL) {
        intf = tendril_device_find_interface(dev, 0);
    }
    if (!CHECK(intf != NULL)) {
        return NULL;
    }
    static struct op op;
    op.done = false;
    CHECK(tendril_interface_set_alt(intf, 1, op_done, &op) == TENDRIL_OK);
    CHECK(emu_ohci_run_until(&emu, op_finished, &op, 10000) && op.status == TENDRIL_OK);
    return dev;
}

static void stop(void) {
    emu_ohci_remove(&emu);
    CHECK(emu.faults == 0);
    CHECK(emu.toggle_errors == 0);
}

// A device with an isochronous IN endpoint of 192 bytes, from the stream.
static struct model_device *iso_model(void) {
    static const uint8_t device[] = {
        18, TENDRIL_DT_DEVICE, 0x10, 0x01, 0, 0, 0, 64, 0x34, 0x12, 0x00, 0x03, 0x00, 0x01, 0, 0,
        0, 1
    };
    static const uint8_t config[] = {
        9, TENDRIL_DT_CONFIGURATION, 25, 0, 1, 1, 0, 0xc0, 0,
        9, TENDRIL_DT_INTERFACE, 0, 0, 1, TENDRIL_CLASS_VENDOR, 0, 0, 0,
        7, TENDRIL_DT_ENDPOINT, 0x81, TENDRIL_ENDPOINT_XFER_ISOC, 192, 0, 1
    };
    static uint8_t input[64];
    size_t size = model_stream_head(input, sizeof(input), TENDRIL_SPEED_FULL, device, config);
    model_stream_init(&stream, input, size);
    return &stream.device;
}

static struct tendril_endpoint *endpoint(struct tendril_device *dev, int type, int dir) {
    struct tendril_interface *intf = tendril_device_find_interface(dev, 0);
    struct tendril_endpoint *ep = tendril_interface_find_endpoint(intf, type, dir);
    CHECK(ep != NULL);
    return ep;
}

// Enabling a port, cutting a port's power, and features a root port lacks.
static void port_features(void) {
    uint32_t per_port = 2 | EMU_OHCI_PSM | EMU_OHCI_OCPM;
    if (start(per_port, (uint32_t)1 << 17) != NULL) {
        struct tendril_hc *hc = emu.hc;
        hc_lock(hc);
        CHECK(tendril_ohci_ops.port_set_feature(hc, 1, TENDRIL_PORT_FEAT_ENABLE) == TENDRIL_OK);
        int st = tendril_ohci_ops.port_set_feature(hc, 1, TENDRIL_PORT_FEAT_INDICATOR);
        CHECK(st == TENDRIL_ERR_UNSUPPORTED);
        st = tendril_ohci_ops.port_clear_feature(hc, 1, TENDRIL_PORT_FEAT_INDICATOR);
        CHECK(st == TENDRIL_ERR_UNSUPPORTED);
        // Port 2 answers only the global switch, which stays on.
        CHECK(tendril_ohci_ops.port_clear_feature(hc, 2, TENDRIL_PORT_FEAT_POWER) == TENDRIL_OK);
        CHECK(emu.ports[1].powered);
        CHECK(tendril_ohci_ops.port_clear_feature(hc, 1, TENDRIL_PORT_FEAT_POWER) == TENDRIL_OK);
        CHECK(!emu.ports[0].powered);
        hc_unlock(hc);
        emu_ohci_run(&emu, 2000);
        CHECK(emu_ohci_settle(&emu, 10000));
        CHECK(tendril_hc_port_device(hc, 1) != NULL);
    }
    stop();
    if (start(2, 0) != NULL) {
        hc_lock(emu.hc);
        int st = tendril_ohci_ops.port_clear_feature(emu.hc, 1, TENDRIL_PORT_FEAT_POWER);
        hc_unlock(emu.hc);
        CHECK(st == TENDRIL_OK && emu.ports[0].powered);
    }
    stop();
}

// An endpoint the driver never opened: transfers are refused, a cancel and a
// reset find nothing to do. A reset with transfers queued leaves the toggle.
static void endpoints_not_open(void) {
    struct tendril_device *dev = start(2 | EMU_OHCI_PSM | EMU_OHCI_OCPM, (uint32_t)3 << 17);
    if (dev != NULL) {
        struct tendril_hc *hc = emu.hc;
        static struct tendril_endpoint ep;
        ep.dev = dev;
        ep.address = 0x84;
        ep.type = TENDRIL_ENDPOINT_XFER_BULK;
        ep.max_packet = 64;
        list_init(&ep.transfers);
        struct tendril_transfer xfer;
        tendril_transfer_init(&xfer, &ep);
        static struct tendril_async async;
        tendril_async_init(&async, async_work);
        hc_lock(hc);
        CHECK(tendril_ohci_ops.submit(hc, &xfer) == TENDRIL_ERR_INVALID);
        tendril_ohci_ops.cancel(hc, &xfer);
        async_done = false;
        CHECK(tendril_ohci_ops.endpoint_reset(hc, &ep, &async) == TENDRIL_OK);
        hc_unlock(hc);
        CHECK(emu_ohci_run_until(&emu, async_finished, NULL, 1000));

        static uint8_t buf[64];
        struct tendril_endpoint *in = endpoint(dev, TENDRIL_ENDPOINT_XFER_BULK, TENDRIL_DIR_IN);
        tendril_transfer_init(&xfer, in);
        xfer.buffer = buf;
        xfer.length = sizeof(buf);
        CHECK(tendril_transfer_submit(&xfer) == TENDRIL_OK);
        emu_ohci_run(&emu, 10);
        hc_lock(hc);
        async_done = false;
        CHECK(tendril_ohci_ops.endpoint_reset(hc, in, &async) == TENDRIL_OK);
        hc_unlock(hc);
        CHECK(emu_ohci_run_until(&emu, async_finished, NULL, 1000));
        tendril_transfer_cancel(&xfer);
        CHECK(emu_ohci_run_until(&emu, xfer_finished, &xfer, 1000));
    }
    stop();
}

// Endpoints dropped while a cancel on them waits for frames to pass, on a live
// controller and on one taken for dead, where the cancel's status stands.
static void close_while_cancelling(void) {
    struct tendril_device *dev = start(2 | EMU_OHCI_PSM | EMU_OHCI_OCPM, (uint32_t)3 << 17);
    if (dev != NULL) {
        struct tendril_hc *hc = emu.hc;
        static uint8_t bufs[2][64];
        struct tendril_transfer xfers[2];
        struct tendril_endpoint *eps[2] = {
            endpoint(dev, TENDRIL_ENDPOINT_XFER_BULK, TENDRIL_DIR_IN),
            endpoint(dev, TENDRIL_ENDPOINT_XFER_INT, TENDRIL_DIR_IN)
        };
        for (size_t i = 0; i < 2; i++) {
            tendril_transfer_init(&xfers[i], eps[i]);
            xfers[i].buffer = bufs[i];
            xfers[i].length = sizeof(bufs[i]);
            CHECK(tendril_transfer_submit(&xfers[i]) == TENDRIL_OK);
        }
        emu_ohci_run(&emu, 10);
        static struct tendril_async async;
        tendril_async_init(&async, async_work);
        tendril_transfer_cancel(&xfers[0]);
        hc_lock(hc);
        async_done = false;
        CHECK(tendril_ohci_ops.configure(hc, dev, &eps[0], 1, NULL, 0, &async) == TENDRIL_OK);
        hc_unlock(hc);
        CHECK(emu_ohci_run_until(&emu, async_finished, NULL, 1000));
        CHECK(emu_ohci_run_until(&emu, xfer_finished, &xfers[0], 1000));
        CHECK(xfers[0].status == TENDRIL_ERR_NO_DEVICE);

        tendril_transfer_cancel(&xfers[1]);
        hc_lock(hc);
        hc->dead = true;
        async_done = false;
        CHECK(tendril_ohci_ops.configure(hc, dev, &eps[1], 1, NULL, 0, &async) == TENDRIL_OK);
        hc->dead = false;
        hc_unlock(hc);
        CHECK(emu_ohci_run_until(&emu, async_finished, NULL, 1000));
        CHECK(emu_ohci_run_until(&emu, xfer_finished, &xfers[1], 1000));
        CHECK(xfers[1].status == TENDRIL_ERR_CANCELLED);
    }
    stop();
}

// A poll of a controller already dead finds it gone again, and stays put.
static void poll_dead(void) {
    if (start(2 | EMU_OHCI_PSM | EMU_OHCI_OCPM, (uint32_t)3 << 17) != NULL) {
        emu.gone = true;
        emu_ohci_run(&emu, 100);
        CHECK(glue_logged("controller removed"));
        size_t warnings = glue_warnings();
        hc_lock(emu.hc);
        tendril_ohci_ops.poll(emu.hc);
        hc_unlock(emu.hc);
        CHECK(glue_warnings() == warnings);
    }
    stop();
}

// A cancel that finds the controller dead with the descriptor still there, of
// a bulk and of an isochronous transfer: the transfers end at once. The
// controller is stopped first, as dead ones are.
static void cancel_dead(void) {
    struct tendril_device *dev = start(2 | EMU_OHCI_PSM | EMU_OHCI_OCPM, (uint32_t)3 << 17);
    emu_ohci_plug(&emu, 2, iso_model());
    CHECK(emu_ohci_settle(&emu, 10000));
    struct tendril_device *iso_dev = tendril_hc_port_device(emu.hc, 2);
    if (dev != NULL && iso_dev != NULL) {
        struct tendril_hc *hc = emu.hc;
        static uint8_t bufs[2][192];
        static struct tendril_iso_packet packet = { 192, 0, 0 };
        struct tendril_transfer xfers[2];
        int bulk = TENDRIL_ENDPOINT_XFER_BULK;
        int isoc = TENDRIL_ENDPOINT_XFER_ISOC;
        struct tendril_endpoint *in = endpoint(dev, bulk, TENDRIL_DIR_IN);
        struct tendril_endpoint *iso = endpoint(iso_dev, isoc, TENDRIL_DIR_IN);
        tendril_transfer_init(&xfers[0], in);
        xfers[0].buffer = bufs[0];
        xfers[0].length = sizeof(bufs[0]);
        tendril_transfer_init(&xfers[1], iso);
        xfers[1].buffer = bufs[1];
        xfers[1].length = sizeof(bufs[1]);
        xfers[1].num_iso_packets = 1;
        xfers[1].iso_packets = &packet;
        xfers[1].start_frame = tendril_hc_frame_number(hc) + 500;
        for (size_t i = 0; i < 2; i++) {
            CHECK(tendril_transfer_submit(&xfers[i]) == TENDRIL_OK);
        }
        emu_ohci_run(&emu, 10);
        emu_ohci_fail(&emu);
        hc_lock(hc);
        hc->dead = true;
        for (size_t i = 0; i < 2; i++) {
            tendril_transfer_cancel_locked(hc, &xfers[i], TENDRIL_ERR_CANCELLED);
        }
        hc->dead = false;
        hc_unlock(hc);
        for (size_t i = 0; i < 2; i++) {
            CHECK(emu_ohci_run_until(&emu, xfer_finished, &xfers[i], 1000));
            CHECK(xfers[i].status == TENDRIL_ERR_CANCELLED);
        }
        CHECK(emu_ohci_settle(&emu, 10000));
    }
    stop();
}

// Polled while taken for dead, with descriptors waiting to be freed and to be
// swept: all are finished at once.
static void poll_while_dead(void) {
    struct tendril_device *dev = start(2 | EMU_OHCI_PSM | EMU_OHCI_OCPM, (uint32_t)3 << 17);
    if (dev != NULL) {
        struct tendril_hc *hc = emu.hc;
        static uint8_t buf[64];
        struct tendril_transfer xfer;
        tendril_transfer_init(&xfer, endpoint(dev, TENDRIL_ENDPOINT_XFER_BULK, TENDRIL_DIR_IN));
        xfer.buffer = buf;
        xfer.length = sizeof(buf);
        CHECK(tendril_transfer_submit(&xfer) == TENDRIL_OK);
        emu_ohci_run(&emu, 10);
        struct tendril_endpoint *drop[2] = {
            endpoint(dev, TENDRIL_ENDPOINT_XFER_BULK, TENDRIL_DIR_OUT),
            endpoint(dev, TENDRIL_ENDPOINT_XFER_INT, TENDRIL_DIR_IN)
        };
        static struct tendril_async async;
        tendril_async_init(&async, async_work);
        async_done = false;
        tendril_transfer_cancel(&xfer);
        hc_lock(hc);
        CHECK(tendril_ohci_ops.configure(hc, dev, drop, 2, NULL, 0, &async) == TENDRIL_OK);
        hc->dead = true;
        tendril_ohci_ops.poll(hc);
        hc->dead = false;
        hc_unlock(hc);
        CHECK(emu_ohci_run_until(&emu, async_finished, NULL, 1000));
        CHECK(emu_ohci_run_until(&emu, xfer_finished, &xfer, 1000));
        CHECK(xfer.status == TENDRIL_ERR_CANCELLED);
    }
    stop();
}

// An isochronous endpoint on a low-speed device, which the core never asks
// for, is refused, and what was opened with it is closed again.
static void low_speed_iso(void) {
    emu_ohci_init(&emu, 2);
    model_loop_init(&loop, TENDRIL_SPEED_LOW);
    emu_ohci_plug(&emu, 1, &loop.device);
    struct tendril_hc_config config = { 0 };
    if (CHECK(emu_ohci_add(&emu, &config) == TENDRIL_OK)) {
        CHECK(emu_ohci_settle(&emu, 10000));
        struct tendril_device *dev = tendril_hc_port_device(emu.hc, 1);
        if (dev != NULL) {
            static struct tendril_endpoint eps[2];
            for (size_t i = 0; i < 2; i++) {
                eps[i].dev = dev;
                eps[i].address = (uint8_t)(0x84 + i);
                eps[i].type = i == 0 ? TENDRIL_ENDPOINT_XFER_INT : TENDRIL_ENDPOINT_XFER_ISOC;
                eps[i].max_packet = 8;
                eps[i].interval = 8;
                eps[i].interval_log2 = 3;
                list_init(&eps[i].transfers);
            }
            struct tendril_endpoint *add[2] = { &eps[0], &eps[1] };
            static struct tendril_async async;
            tendril_async_init(&async, async_work);
            async_done = false;
            hc_lock(emu.hc);
            CHECK(tendril_ohci_ops.configure(emu.hc, dev, NULL, 0, add, 2, &async) == TENDRIL_OK);
            hc_unlock(emu.hc);
            CHECK(emu_ohci_run_until(&emu, async_finished, NULL, 1000));
            CHECK(async.status == TENDRIL_ERR_UNSUPPORTED);
            CHECK(!eps[0].open && !eps[1].open);
        }
    }
    stop();
}

// A second reset of a bulk endpoint's toggle while the first waits for its
// frames, which the core never asks for, is refused, and the first finishes.
static void reset_twice(void) {
    struct tendril_device *dev = start(2 | EMU_OHCI_PSM | EMU_OHCI_OCPM, (uint32_t)3 << 17);
    if (dev != NULL) {
        struct tendril_endpoint *in = endpoint(dev, TENDRIL_ENDPOINT_XFER_BULK, TENDRIL_DIR_IN);
        static struct waiter first;
        static struct waiter second;
        waiter_init(&first);
        waiter_init(&second);
        hc_lock(emu.hc);
        CHECK(tendril_ohci_ops.endpoint_reset(emu.hc, in, &first.async) == TENDRIL_OK);
        CHECK(tendril_ohci_ops.endpoint_reset(emu.hc, in, &second.async) == TENDRIL_ERR_BUSY);
        hc_unlock(emu.hc);
        CHECK(emu_ohci_run_until(&emu, waiter_finished, &first, 1000));
        CHECK(first.async.status == TENDRIL_OK && !second.done);
    }
    stop();
}

// Submits `xfer` on its own, its buffer in the segments given: what the driver
// answers.
static int submit_segments(
    struct tendril_transfer *xfer,
    struct tendril_dma_segment *segs,
    size_t count
) {
    xfer->internal.segments = segs;
    xfer->internal.num_segments = count;
    hc_lock(emu.hc);
    int st = tendril_ohci_ops.submit(emu.hc, xfer);
    hc_unlock(emu.hc);
    return st;
}

// Segments that the core, whose segments after the first start a page and
// those before the last end one, never gives: an empty one, too few bytes, one
// ending inside a page with more to come, one not starting a page after one
// that ends one, and a second page that ends short. A TD cannot describe them,
// so the driver asks for a bounce, of a bulk, a control, and an isochronous
// transfer alike.
static void segments_never_given(void) {
    uint8_t *mem = low_memory();
    struct tendril_device *dev = start(2 | EMU_OHCI_PSM | EMU_OHCI_OCPM, (uint32_t)3 << 17);
    emu_ohci_plug(&emu, 2, iso_model());
    CHECK(emu_ohci_settle(&emu, 10000));
    struct tendril_device *iso_dev = tendril_hc_port_device(emu.hc, 2);
    if (mem != NULL && dev != NULL && iso_dev != NULL) {
        uint64_t base = (uint64_t)(uintptr_t)mem;
        struct tendril_dma_segment none[] = {
            { base, 0 }
        };
        struct tendril_dma_segment short_first[] = {
            { base, 0 }, { base + 0x100, 16 }, { base + 0x2000, 48 }
        };
        struct tendril_dma_segment unaligned[] = {
            { base + 0xff0, 16 }, { base + 0x2100, 48 }
        };
        struct tendril_dma_segment short_second[] = {
            { base + 0xff0, 16 }, { base + 0x3000, 16 }
        };

        struct tendril_dma_segment *layouts[] = { none, short_first, unaligned, short_second };
        size_t counts[] = { 1, 3, 2, 2 };
        struct tendril_endpoint *in = endpoint(dev, TENDRIL_ENDPOINT_XFER_BULK, TENDRIL_DIR_IN);
        size_t before = glue_outstanding();
        struct tendril_transfer xfer;
        for (size_t i = 0; i < sizeof(counts) / sizeof(size_t); i++) {
            tendril_transfer_init(&xfer, in);
            xfer.length = 64;
            CHECK(submit_segments(&xfer, layouts[i], counts[i]) == TENDRIL_ERR_BOUNCE);
            tendril_transfer_init(&xfer, tendril_device_ep0(dev));
            xfer.setup.request_type = TENDRIL_DIR_IN | TENDRIL_TYPE_VENDOR;
            xfer.setup.length = tendril_le16(64);
            xfer.length = 64;
            CHECK(submit_segments(&xfer, layouts[i], counts[i]) == TENDRIL_ERR_BOUNCE);
        }
        static struct tendril_iso_packet packet = { 64, 0, 0 };
        int isoc = TENDRIL_ENDPOINT_XFER_ISOC;
        tendril_transfer_init(&xfer, endpoint(iso_dev, isoc, TENDRIL_DIR_IN));
        xfer.length = 64;
        xfer.num_iso_packets = 1;
        xfer.iso_packets = &packet;
        xfer.flags = TENDRIL_XFER_ISO_ASAP;
        CHECK(submit_segments(&xfer, short_first + 1, 2) == TENDRIL_ERR_BOUNCE);
        CHECK(submit_segments(&xfer, unaligned, 2) == TENDRIL_ERR_BOUNCE);
        CHECK(glue_outstanding() == before);
        // The endpoint still works.
        static uint8_t data[64];
        tendril_transfer_init(&xfer, endpoint(dev, TENDRIL_ENDPOINT_XFER_BULK, TENDRIL_DIR_OUT));
        xfer.buffer = data;
        xfer.length = sizeof(data);
        CHECK(tendril_transfer_submit(&xfer) == TENDRIL_OK);
        CHECK(emu_ohci_run_until(&emu, xfer_finished, &xfer, 1000));
        CHECK(xfer.status == TENDRIL_OK);
    }
    stop();
}

// Resets of a toggle amid other work, which the core never makes: a transfer
// queued while one waits for its frames runs with the toggle it had, one on a
// descriptor already waiting for a cancel waits with it, one of a controller
// taken for dead needs no frames, and one closed before its frames passed
// finishes with the close.
static void resets_amid_work(void) {
    struct tendril_device *dev = start(2 | EMU_OHCI_PSM | EMU_OHCI_OCPM, (uint32_t)3 << 17);
    if (dev != NULL) {
        struct tendril_hc *hc = emu.hc;
        struct tendril_endpoint *in = endpoint(dev, TENDRIL_ENDPOINT_XFER_BULK, TENDRIL_DIR_IN);
        struct tendril_endpoint *out = endpoint(dev, TENDRIL_ENDPOINT_XFER_BULK, TENDRIL_DIR_OUT);
        struct tendril_endpoint *intr = endpoint(dev, TENDRIL_ENDPOINT_XFER_INT, TENDRIL_DIR_IN);
        static struct waiter reset;
        static struct waiter closed;
        static uint8_t bufs[2][64];
        struct tendril_transfer xfers[2];

        // Data goes out first, for the IN transfer queued meanwhile.
        tendril_transfer_init(&xfers[0], out);
        xfers[0].buffer = bufs[0];
        xfers[0].length = sizeof(bufs[0]);
        CHECK(tendril_transfer_submit(&xfers[0]) == TENDRIL_OK);
        CHECK(emu_ohci_run_until(&emu, xfer_finished, &xfers[0], 1000));
        waiter_init(&reset);
        hc_lock(hc);
        CHECK(tendril_ohci_ops.endpoint_reset(hc, in, &reset.async) == TENDRIL_OK);
        hc_unlock(hc);
        tendril_transfer_init(&xfers[1], in);
        xfers[1].buffer = bufs[1];
        xfers[1].length = sizeof(bufs[1]);
        CHECK(tendril_transfer_submit(&xfers[1]) == TENDRIL_OK);
        CHECK(emu_ohci_run_until(&emu, waiter_finished, &reset, 1000));
        CHECK(emu_ohci_run_until(&emu, xfer_finished, &xfers[1], 1000));
        CHECK(xfers[1].status == TENDRIL_OK && xfers[1].actual == sizeof(bufs[1]));

        // A halt retires the transfer a cancel waits on, which leaves the
        // descriptor waiting with nothing queued.
        uint8_t address = tendril_device_address(dev);
        emu_ohci_inject(&emu, address, 1, EMU_OHCI_CC_STALL, 0, 1);
        for (size_t i = 0; i < 2; i++) {
            tendril_transfer_init(&xfers[i], in);
            xfers[i].buffer = bufs[i];
            xfers[i].length = sizeof(bufs[i]);
            CHECK(tendril_transfer_submit(&xfers[i]) == TENDRIL_OK);
        }
        emu_ohci_advance(&emu, 2);
        tendril_transfer_cancel(&xfers[1]);
        (void)tendril_hc_poll(hc);
        CHECK(xfers[0].status == TENDRIL_ERR_STALL && xfers[1].status == TENDRIL_ERR_CANCELLED);
        waiter_init(&reset);
        hc_lock(hc);
        CHECK(tendril_ohci_ops.endpoint_reset(hc, in, &reset.async) == TENDRIL_OK);
        hc_unlock(hc);
        CHECK(emu_ohci_run_until(&emu, waiter_finished, &reset, 1000));
        struct op op = { false, 0 };
        CHECK(tendril_endpoint_clear_halt(in, op_done, &op) == TENDRIL_OK);
        CHECK(emu_ohci_run_until(&emu, op_finished, &op, 1000) && op.status == TENDRIL_OK);

        waiter_init(&reset);
        hc_lock(hc);
        hc->dead = true;
        CHECK(tendril_ohci_ops.endpoint_reset(hc, out, &reset.async) == TENDRIL_OK);
        hc->dead = false;
        hc_unlock(hc);
        CHECK(emu_ohci_run_until(&emu, waiter_finished, &reset, 1000));

        waiter_init(&reset);
        waiter_init(&closed);
        hc_lock(hc);
        CHECK(tendril_ohci_ops.endpoint_reset(hc, intr, &reset.async) == TENDRIL_OK);
        CHECK(tendril_ohci_ops.configure(hc, dev, &intr, 1, NULL, 0, &closed.async) == TENDRIL_OK);
        hc_unlock(hc);
        CHECK(emu_ohci_run_until(&emu, waiter_finished, &closed, 1000));
        CHECK(reset.done && reset.async.status == TENDRIL_OK);
    }
    stop();
}

static const struct check_case cases[] = {
    { "port_features", port_features },
    { "endpoints_not_open", endpoints_not_open },
    { "close_while_cancelling", close_while_cancelling },
    { "poll_dead", poll_dead },
    { "cancel_dead", cancel_dead },
    { "poll_while_dead", poll_while_dead },
    { "low_speed_iso", low_speed_iso },
    { "reset_twice", reset_twice },
    { "segments_never_given", segments_never_given },
    { "resets_amid_work", resets_amid_work }
};

int main(int argc, char **argv) {
    size_t count = sizeof(cases) / sizeof(struct check_case);
    return check_main_iommu(argc, argv, cases, count, IOMMU);
}
