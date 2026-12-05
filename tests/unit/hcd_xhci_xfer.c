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

// The xHCI driver's transfers over an emulated controller: control, bulk,
// interrupt, and isochronous transfers, streams, halts and their recovery,
// cancellation, and the devices behind hubs.

#include <stdalign.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <tendril/spec.h>
#include <tendril/tendril.h>
#include <host/check.h>
#include <host/emu_xhci.h>
#include <host/glue.h>
#include <host/model.h>
#include <host/model_loop.h>

// The bus addresses the glue gives each case (see glue_iommu()).
#define IOMMU GLUE_IOMMU_MIXED

// An operation that never finished.
#define NEVER (-1)

struct op {
    bool done;
    int status;
};

static struct emu_xhci emu;
static struct tendril_hc *hc;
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

// The outcome of an operation whose start returned `st`.
static int finish(struct op *op, int st) {
    if (st != TENDRIL_OK) {
        return st;
    }
    if (!emu_xhci_run_until(&emu, op_finished, op, 10000)) {
        return NEVER;
    }
    return op->status;
}

static bool xfer_done(void *ctx) {
    return tendril_transfer_done(ctx);
}

// Submits a transfer and runs until it is done; its status.
static int run_xfer(struct tendril_transfer *xfer) {
    int st = tendril_transfer_submit(xfer);
    if (st != TENDRIL_OK) {
        return st;
    }
    if (!emu_xhci_run_until(&emu, xfer_done, xfer, 10000)) {
        return NEVER;
    }
    return xfer->status;
}

static void prepare(
    struct tendril_transfer *xfer,
    struct tendril_endpoint *ep,
    void *buf,
    size_t len
) {
    tendril_transfer_init(xfer, ep);
    xfer->buffer = buf;
    xfer->length = len;
    xfer->timeout_ms = 2000;
}

static int bulk(
    struct tendril_endpoint *ep,
    void *buf,
    size_t len,
    uint32_t flags,
    size_t *actual
) {
    struct tendril_transfer xfer;
    prepare(&xfer, ep, buf, len);
    xfer.flags = flags;
    int st = run_xfer(&xfer);
    if (actual != NULL) {
        *actual = xfer.actual;
    }
    return st;
}

static bool add(void) {
    int st = emu_xhci_add(&emu, &hc);
    CHECK(st == TENDRIL_OK);
    return st == TENDRIL_OK;
}

// Removes the controller, which the emulator found `errors` faults with.
static void done(size_t errors) {
    if (hc != NULL) {
        tendril_hc_remove(hc);
        hc = NULL;
    }
    CHECK(emu.errors == errors);
    emu_xhci_fini(&emu);
}

// The device the model on `port` became, once everything settled.
static struct tendril_device *plug(uint8_t port, struct model_device *model) {
    emu_xhci_plug(&emu, port, model);
    // A USB 3 link takes a while to train.
    emu_xhci_run(&emu, 20);
    CHECK(emu_xhci_settle(&emu, 5000));
    struct tendril_device *dev = tendril_hc_port_device(hc, port);
    CHECK(dev != NULL && tendril_device_active_config(dev) != NULL);
    return dev;
}

// A controller with the loopback device of `speed` on port 1, a USB 2 port, or
// on port 3, a USB 3 one, and its interface 0 in alternate setting 1.
static struct tendril_interface *loop_setup(int speed) {
    emu_xhci_init(&emu, 2, 2);
    if (!add()) {
        return NULL;
    }
    model_loop_init(&loop, speed);
    uint8_t port = speed >= TENDRIL_SPEED_SUPER ? 3 : 1;
    struct tendril_device *dev = plug(port, &loop.device);
    struct tendril_interface *intf = NULL;
    if (dev != NULL) {
        intf = tendril_device_find_interface(dev, 0);
    }
    if (intf == NULL) {
        return NULL;
    }
    struct op op = { false, 0 };
    int st = finish(&op, tendril_interface_set_alt(intf, 1, op_done, &op));
    CHECK(st == TENDRIL_OK);
    return st == TENDRIL_OK ? intf : NULL;
}

static struct tendril_endpoint *find_ep(struct tendril_interface *intf, int type, int dir) {
    struct tendril_endpoint *ep = tendril_interface_find_endpoint(intf, type, dir);
    CHECK(ep != NULL);
    return ep;
}

static void fill(uint8_t *buf, size_t len, uint8_t seed) {
    for (size_t i = 0; i < len; i++) {
        buf[i] = (uint8_t)(i * 7 + seed);
    }
}

// Bulk

static void loopback(int speed) {
    struct tendril_interface *intf = loop_setup(speed);
    if (intf != NULL) {
        struct tendril_endpoint *out = find_ep(intf, TENDRIL_ENDPOINT_XFER_BULK, TENDRIL_DIR_OUT);
        struct tendril_endpoint *in = find_ep(intf, TENDRIL_ENDPOINT_XFER_BULK, TENDRIL_DIR_IN);
        static uint8_t sent[1500];
        static uint8_t got[2048];
        fill(sent, sizeof(sent), 1);
        size_t actual;
        CHECK(bulk(out, sent, sizeof(sent), 0, &actual) == TENDRIL_OK && actual == sizeof(sent));
        CHECK(bulk(in, got, sizeof(got), 0, &actual) == TENDRIL_OK && actual == sizeof(sent));
        CHECK(memcmp(got, sent, sizeof(sent)) == 0);
        // Short where that is not allowed.
        CHECK(bulk(out, sent, 10, 0, NULL) == TENDRIL_OK);
        CHECK(bulk(in, got, sizeof(got), TENDRIL_XFER_SHORT_NOT_OK, NULL) == TENDRIL_ERR_SHORT);
        // A transfer of whole packets ends with a zero-length one.
        size_t mps = tendril_endpoint_max_packet(out);
        CHECK(bulk(out, sent, mps, TENDRIL_XFER_ZERO_PACKET, &actual) == TENDRIL_OK);
        CHECK(actual == mps && loop.fifo_size == mps);
        CHECK(bulk(in, got, mps, 0, &actual) == TENDRIL_OK && actual == mps);
        CHECK(bulk(out, NULL, 0, 0, &actual) == TENDRIL_OK && actual == 0);
        // The flag asks for nothing more of a transfer of nothing, or of one
        // that ends short.
        CHECK(bulk(out, NULL, 0, TENDRIL_XFER_ZERO_PACKET, &actual) == TENDRIL_OK);
        CHECK(bulk(out, sent, 10, TENDRIL_XFER_ZERO_PACKET, &actual) == TENDRIL_OK);
        CHECK(bulk(in, got, sizeof(got), 0, &actual) == TENDRIL_OK && actual == 10);
    }
    done(0);
}

static void bulk_high(void) {
    loopback(TENDRIL_SPEED_HIGH);
}

static void bulk_full(void) {
    loopback(TENDRIL_SPEED_FULL);
}

static void bulk_super(void) {
    loopback(TENDRIL_SPEED_SUPER);
}

// Buffers that take several TRBs: split mappings, and a 64 KiB boundary.
static void bulk_segments(void) {
    // The TDs' TRBs fall where the buffer's host address puts its 64 KiB
    // boundaries.
    glue_iommu(GLUE_IOMMU_OFF);
    struct tendril_interface *intf = loop_setup(TENDRIL_SPEED_HIGH);
    if (intf != NULL) {
        struct tendril_endpoint *out = find_ep(intf, TENDRIL_ENDPOINT_XFER_BULK, TENDRIL_DIR_OUT);
        struct tendril_endpoint *in = find_ep(intf, TENDRIL_ENDPOINT_XFER_BULK, TENDRIL_DIR_IN);
        static uint8_t big[3 * 65536];
        static uint8_t got[4096];
        uintptr_t base = ((uintptr_t)big + 65535) & ~(uintptr_t)65535;
        uint8_t *across = (uint8_t *)(base + 65536 - 1000);
        fill(across, 3000, 3);
        size_t actual;
        CHECK(bulk(out, across, 3000, 0, &actual) == TENDRIL_OK && actual == 3000);
        CHECK(bulk(in, got, sizeof(got), 0, &actual) == TENDRIL_OK && actual == 3000);
        CHECK(memcmp(got, across, 3000) == 0);
        // Mappings cut at each page.
        glue_map_split(4096);
        uint8_t *odd = (uint8_t *)(base + 4096 + 2048);
        fill(odd, 4096, 9);
        CHECK(bulk(out, odd, 4096, 0, &actual) == TENDRIL_OK && actual == 4096);
        CHECK(bulk(in, got, sizeof(got), 0, &actual) == TENDRIL_OK && actual == 4096);
        CHECK(memcmp(got, odd, 4096) == 0);
        glue_map_split(0);
    }
    done(0);
}

// TDs that would meet the Link TRB part way through a packet, which a
// controller may refuse (xHCI 1.2, 4.11.7.1): one whose TRB before the Link
// TRB is too short to end at a packet boundary goes after the Link TRB, and
// one whose TRB is long enough is cut there.
static void bulk_link(void) {
    // The TDs' TRBs fall where the buffer's host address puts its 64 KiB
    // boundaries.
    glue_iommu(GLUE_IOMMU_OFF);
    struct tendril_interface *intf = loop_setup(TENDRIL_SPEED_HIGH);
    if (intf != NULL) {
        struct tendril_endpoint *out = find_ep(intf, TENDRIL_ENDPOINT_XFER_BULK, TENDRIL_DIR_OUT);
        struct tendril_endpoint *in = find_ep(intf, TENDRIL_ENDPOINT_XFER_BULK, TENDRIL_DIR_IN);
        emu.strict_link = true;
        static uint8_t big[3 * 65536];
        static uint8_t got[1024];
        uintptr_t base = ((uintptr_t)big + 65535) & ~(uintptr_t)65535;
        // Two TRBs each, the first of 100 and of 600 bytes, of 512-byte
        // packets; 600 of each go round the ring of 1024 TRBs.
        static const size_t before[] = { 100, 600 };
        static const size_t lengths[] = { 600, 1000 };
        bool ok = true;
        for (size_t k = 0; k < 2; k++) {
            uint8_t *across = (uint8_t *)(base + 65536 - before[k]);
            for (size_t i = 0; ok && i < 600; i++) {
                fill(across, lengths[k], (uint8_t)i);
                size_t sent = 0;
                size_t actual = 0;
                ok = bulk(out, across, lengths[k], 0, &sent) == TENDRIL_OK
                  && bulk(in, got, sizeof(got), 0, &actual) == TENDRIL_OK
                  && sent == lengths[k]
                  && actual == lengths[k]
                  && memcmp(got, across, lengths[k]) == 0;
            }
        }
        CHECK(ok);
    }
    done(0);
}

// Interrupt

static void interrupt(int speed) {
    struct tendril_interface *intf = loop_setup(speed);
    if (intf != NULL) {
        struct tendril_endpoint *ep = find_ep(intf, TENDRIL_ENDPOINT_XFER_INT, TENDRIL_DIR_IN);
        uint8_t buf[8];
        loop.interrupts_left = 3;
        for (size_t i = 0; i < 3; i++) {
            size_t actual;
            CHECK(bulk(ep, buf, sizeof(buf), 0, &actual) == TENDRIL_OK && actual == 8);
            CHECK(buf[0] == (uint8_t)(i + 1));
        }
    }
    done(0);
}

static void interrupt_low(void) {
    interrupt(TENDRIL_SPEED_LOW);
}

static void interrupt_high(void) {
    interrupt(TENDRIL_SPEED_HIGH);
}

// Control

static void control(void) {
    struct tendril_interface *intf = loop_setup(TENDRIL_SPEED_HIGH);
    if (intf != NULL) {
        struct tendril_device *dev = tendril_interface_device(intf);
        uint8_t out[40];
        uint8_t in[64];
        fill(out, sizeof(out), 5);
        uint8_t type = TENDRIL_TYPE_VENDOR | TENDRIL_RECIP_DEVICE;
        int st = tendril_control(
            dev, type | TENDRIL_DIR_OUT, MODEL_LOOP_STORE, 0, 0, out, sizeof(out), NULL, 1000
        );
        CHECK(st == TENDRIL_OK);
        size_t actual = 0;
        st = tendril_control(
            dev, type | TENDRIL_DIR_IN, MODEL_LOOP_STORE, 0, 0, in, sizeof(in), &actual, 1000
        );
        CHECK(st == TENDRIL_OK && actual == sizeof(out) && memcmp(in, out, sizeof(out)) == 0);
        // A request the device stalls, and the pipe recovers for the next.
        st = tendril_control(dev, type | TENDRIL_DIR_IN, 0x77, 0, 0, in, 8, NULL, 1000);
        CHECK(st == TENDRIL_ERR_STALL);
        st = tendril_control(dev, type | TENDRIL_DIR_OUT, 0x77, 0, 0, NULL, 0, NULL, 1000);
        CHECK(st == TENDRIL_ERR_STALL);
        st = tendril_control(
            dev, type | TENDRIL_DIR_IN, MODEL_LOOP_STORE, 0, 0, in, sizeof(in), &actual, 1000
        );
        CHECK(st == TENDRIL_OK && actual == sizeof(out));
    }
    done(0);
}

// Halts

static int clear_halt(struct tendril_endpoint *ep) {
    struct op op = { false, 0 };
    return finish(&op, tendril_endpoint_clear_halt(ep, op_done, &op));
}

// A device's stall, with transfers queued behind it, and the halt cleared.
static void stall(void) {
    struct tendril_interface *intf = loop_setup(TENDRIL_SPEED_HIGH);
    if (intf != NULL) {
        struct tendril_endpoint *out = find_ep(intf, TENDRIL_ENDPOINT_XFER_BULK, TENDRIL_DIR_OUT);
        struct tendril_endpoint *in = find_ep(intf, TENDRIL_ENDPOINT_XFER_BULK, TENDRIL_DIR_IN);
        static uint8_t buf[3][512];
        struct tendril_transfer xfers[3];
        loop.device.halted |= model_halt_bit(0x81);
        for (size_t i = 0; i < 3; i++) {
            prepare(&xfers[i], in, buf[i], sizeof(buf[i]));
            CHECK(tendril_transfer_submit(&xfers[i]) == TENDRIL_OK);
        }
        for (size_t i = 0; i < 3; i++) {
            CHECK(emu_xhci_run_until(&emu, xfer_done, &xfers[i], 5000));
        }
        CHECK(xfers[0].status == TENDRIL_ERR_STALL);
        CHECK(xfers[1].status == TENDRIL_ERR_HALTED && xfers[2].status == TENDRIL_ERR_HALTED);
        CHECK(bulk(in, buf[0], 512, 0, NULL) == TENDRIL_ERR_HALTED);
        CHECK(clear_halt(in) == TENDRIL_OK && loop.device.halted == 0);
        fill(buf[1], 100, 2);
        CHECK(bulk(out, buf[1], 100, 0, NULL) == TENDRIL_OK);
        size_t actual;
        CHECK(bulk(in, buf[2], 512, 0, &actual) == TENDRIL_OK && actual == 100);
        // A clear of an endpoint that did not halt resets its sequence too.
        CHECK(clear_halt(out) == TENDRIL_OK);
        CHECK(bulk(out, buf[1], 100, 0, NULL) == TENDRIL_OK);
    }
    done(0);
}

// Errors the controller reports: those that halt the endpoint, and those that
// only end the TD.
static void xfer_errors(void) {
    static const struct {
        uint8_t code;
        bool halt;
        int status;
    } errors[] = {
        { EMU_XHCI_CC_TRANSACTION, true, TENDRIL_ERR_IO },
        { EMU_XHCI_CC_BABBLE, true, TENDRIL_ERR_BABBLE },
        { EMU_XHCI_CC_SPLIT, true, TENDRIL_ERR_IO },
        { EMU_XHCI_CC_TRB, true, TENDRIL_ERR_CONTROLLER },
        { EMU_XHCI_CC_DATA_BUFFER, false, TENDRIL_ERR_OVERRUN },
        { EMU_XHCI_CC_BANDWIDTH_OVERRUN, false, TENDRIL_ERR_OVERRUN },
        { EMU_XHCI_CC_RESOURCE, false, TENDRIL_ERR_BANDWIDTH },
        { EMU_XHCI_CC_NO_SLOTS, false, TENDRIL_ERR_NO_MEMORY },
        { EMU_XHCI_CC_ABORTED, false, TENDRIL_ERR_TIMEOUT },
        { EMU_XHCI_CC_PARAMETER, false, TENDRIL_ERR_CONTROLLER },
        { EMU_XHCI_CC_CONTEXT_STATE, false, TENDRIL_ERR_CONTROLLER },
        { 30, false, TENDRIL_ERR_IO }
    };
    struct tendril_interface *intf = loop_setup(TENDRIL_SPEED_HIGH);
    if (intf != NULL) {
        struct tendril_endpoint *out = find_ep(intf, TENDRIL_ENDPOINT_XFER_BULK, TENDRIL_DIR_OUT);
        uint8_t buf[64];
        fill(buf, sizeof(buf), 4);
        for (size_t i = 0; i < sizeof(errors) / sizeof(errors[0]); i++) {
            // A transaction error is retried three times before it fails the
            // transfer.
            size_t times = errors[i].code == EMU_XHCI_CC_TRANSACTION ? 4 : 1;
            for (size_t n = 0; n < times; n++) {
                emu_xhci_xfer_fail(&emu, &loop.device, 0x02, 0, errors[i].code, errors[i].halt);
            }
            CHECK(bulk(out, buf, sizeof(buf), 0, NULL) == errors[i].status);
            if (errors[i].status == TENDRIL_ERR_IO || errors[i].status == TENDRIL_ERR_BABBLE) {
                CHECK(clear_halt(out) == TENDRIL_OK);
            }
            CHECK(bulk(out, buf, sizeof(buf), 0, NULL) == TENDRIL_OK);
        }
        // On endpoint 0 too.
        struct tendril_device *dev = tendril_interface_device(intf);
        emu_xhci_xfer_fail(&emu, &loop.device, 0, 0, EMU_XHCI_CC_TRANSACTION, true);
        uint8_t type = TENDRIL_DIR_IN | TENDRIL_TYPE_VENDOR | TENDRIL_RECIP_DEVICE;
        int st = tendril_control(dev, type, MODEL_LOOP_STORE, 0, 0, buf, 8, NULL, 1000);
        CHECK(st == TENDRIL_ERR_IO);
        emu_xhci_xfer_fail(&emu, &loop.device, 0, 0, EMU_XHCI_CC_DATA_BUFFER, false);
        st = tendril_control(dev, type, MODEL_LOOP_STORE, 0, 0, buf, 8, NULL, 1000);
        CHECK(st == TENDRIL_ERR_OVERRUN);
        emu_xhci_xfer_fail(&emu, &loop.device, 0, 0, EMU_XHCI_CC_STALL, true);
        st = tendril_control(dev, type & ~TENDRIL_DIR_IN, 0x55, 0, 0, NULL, 0, NULL, 1000);
        CHECK(st == TENDRIL_ERR_STALL);
        st = tendril_control(dev, type, MODEL_LOOP_STORE, 0, 0, buf, 8, NULL, 1000);
        CHECK(st == TENDRIL_OK);
    }
    done(0);
}

// Cancellation

static void cancel(void) {
    struct tendril_interface *intf = loop_setup(TENDRIL_SPEED_HIGH);
    if (intf != NULL) {
        struct tendril_endpoint *out = find_ep(intf, TENDRIL_ENDPOINT_XFER_BULK, TENDRIL_DIR_OUT);
        struct tendril_endpoint *in = find_ep(intf, TENDRIL_ENDPOINT_XFER_BULK, TENDRIL_DIR_IN);
        static uint8_t buf[4][512];
        struct tendril_transfer xfers[4];
        // One pending transfer, nothing for it to read.
        prepare(&xfers[0], in, buf[0], 512);
        CHECK(tendril_transfer_submit(&xfers[0]) == TENDRIL_OK);
        emu_xhci_run(&emu, 5);
        tendril_transfer_cancel(&xfers[0]);
        CHECK(emu_xhci_run_until(&emu, xfer_done, &xfers[0], 1000));
        CHECK(xfers[0].status == TENDRIL_ERR_CANCELLED);
        // The second of three, which turns into no-ops.
        for (size_t i = 0; i < 3; i++) {
            prepare(&xfers[i], in, buf[i], 512);
            CHECK(tendril_transfer_submit(&xfers[i]) == TENDRIL_OK);
        }
        emu_xhci_run(&emu, 5);
        tendril_transfer_cancel(&xfers[1]);
        CHECK(emu_xhci_run_until(&emu, xfer_done, &xfers[1], 1000));
        CHECK(xfers[1].status == TENDRIL_ERR_CANCELLED);
        fill(buf[3], 300, 6);
        CHECK(bulk(out, buf[3], 300, 0, NULL) == TENDRIL_OK);
        CHECK(emu_xhci_run_until(&emu, xfer_done, &xfers[0], 1000));
        CHECK(xfers[0].status == TENDRIL_OK && xfers[0].actual == 300);
        CHECK(bulk(out, buf[3], 200, 0, NULL) == TENDRIL_OK);
        CHECK(emu_xhci_run_until(&emu, xfer_done, &xfers[2], 1000));
        CHECK(xfers[2].status == TENDRIL_OK && xfers[2].actual == 200);
        // Two cancelled at once, then a transfer timing out.
        for (size_t i = 0; i < 2; i++) {
            prepare(&xfers[i], in, buf[i], 512);
            CHECK(tendril_transfer_submit(&xfers[i]) == TENDRIL_OK);
        }
        tendril_transfer_cancel(&xfers[1]);
        tendril_transfer_cancel(&xfers[0]);
        CHECK(emu_xhci_run_until(&emu, xfer_done, &xfers[1], 1000));
        CHECK(xfers[0].status == TENDRIL_ERR_CANCELLED);
        prepare(&xfers[0], in, buf[0], 512);
        xfers[0].timeout_ms = 50;
        CHECK(run_xfer(&xfers[0]) == TENDRIL_ERR_TIMEOUT);
        // A control transfer the device never answers.
        struct tendril_device *dev = tendril_interface_device(intf);
        uint8_t type = TENDRIL_DIR_IN | TENDRIL_TYPE_VENDOR | TENDRIL_RECIP_DEVICE;
        int st = tendril_control(dev, type, MODEL_LOOP_NEVER, 0, 0, buf[0], 8, NULL, 100);
        CHECK(st == TENDRIL_ERR_TIMEOUT);
        st = tendril_control(dev, type, MODEL_LOOP_STORE, 0, 0, buf[0], 8, NULL, 1000);
        CHECK(st == TENDRIL_OK);
    }
    done(0);
}

// The codes a stopped TD is reported with.
static void stop_codes(void) {
    static const uint8_t codes[] = {
        EMU_XHCI_CC_STOPPED, EMU_XHCI_CC_STOPPED_LENGTH_INVALID, EMU_XHCI_CC_STOPPED_SHORT
    };
    struct tendril_interface *intf = loop_setup(TENDRIL_SPEED_HIGH);
    if (intf != NULL) {
        struct tendril_endpoint *in = find_ep(intf, TENDRIL_ENDPOINT_XFER_BULK, TENDRIL_DIR_IN);
        struct tendril_device *dev = tendril_interface_device(intf);
        uint8_t buf[512];
        for (size_t i = 0; i < sizeof(codes); i++) {
            emu.stop_code = codes[i];
            struct tendril_transfer xfer;
            prepare(&xfer, in, buf, sizeof(buf));
            xfer.timeout_ms = 20;
            CHECK(run_xfer(&xfer) == TENDRIL_ERR_TIMEOUT);
            uint8_t type = TENDRIL_DIR_IN | TENDRIL_TYPE_VENDOR | TENDRIL_RECIP_DEVICE;
            int st = tendril_control(dev, type, MODEL_LOOP_NEVER, 0, 0, buf, 8, NULL, 20);
            CHECK(st == TENDRIL_ERR_TIMEOUT);
        }
    }
    done(0);
}

// USB transaction errors retried in place (xHCI 1.2, 4.6.8.1): the endpoint is
// reset with its transfer state kept and the TD runs again, three times, after
// which the transfer fails.
static void soft_retry(void) {
    struct tendril_interface *intf = loop_setup(TENDRIL_SPEED_HIGH);
    if (intf != NULL) {
        struct tendril_endpoint *out = find_ep(intf, TENDRIL_ENDPOINT_XFER_BULK, TENDRIL_DIR_OUT);
        struct tendril_endpoint *in = find_ep(intf, TENDRIL_ENDPOINT_XFER_BULK, TENDRIL_DIR_IN);
        uint8_t buf[64];
        uint8_t got[64];
        fill(buf, sizeof(buf), 5);
        emu_xhci_xfer_fail(&emu, &loop.device, 0x02, 0, EMU_XHCI_CC_TRANSACTION, true);
        size_t actual = 0;
        CHECK(bulk(out, buf, sizeof(buf), 0, &actual) == TENDRIL_OK && actual == sizeof(buf));
        CHECK(emu.tsp_resets == 1);
        CHECK(bulk(in, got, sizeof(got), 0, &actual) == TENDRIL_OK && actual == sizeof(got));
        CHECK(memcmp(got, buf, sizeof(buf)) == 0);
        for (size_t i = 0; i < 4; i++) {
            emu_xhci_xfer_fail(&emu, &loop.device, 0x02, 0, EMU_XHCI_CC_TRANSACTION, true);
        }
        CHECK(bulk(out, buf, sizeof(buf), 0, NULL) == TENDRIL_ERR_IO && emu.tsp_resets == 4);
        CHECK(clear_halt(out) == TENDRIL_OK);
        CHECK(bulk(out, buf, sizeof(buf), 0, NULL) == TENDRIL_OK);
    }
    done(0);
}

// A clear of the halt that waits for the recovery under way.
static void reset_waits(void) {
    struct tendril_interface *intf = loop_setup(TENDRIL_SPEED_HIGH);
    if (intf != NULL) {
        struct tendril_endpoint *in = find_ep(intf, TENDRIL_ENDPOINT_XFER_BULK, TENDRIL_DIR_IN);
        uint8_t buf[512];
        loop.device.halted |= model_halt_bit(0x81);
        struct emu_xhci_cmd_fault *f = emu_xhci_cmd_fail(
            &emu, EMU_XHCI_SET_TR_DEQUEUE, 0, EMU_XHCI_RUN
        );
        f->delay = 50 * 1000000;
        struct tendril_transfer xfer;
        prepare(&xfer, in, buf, sizeof(buf));
        CHECK(run_xfer(&xfer) == TENDRIL_ERR_STALL);
        CHECK(clear_halt(in) == TENDRIL_OK);
        CHECK(loop.device.halted == 0);
    }
    done(0);
}

// Isochronous

static struct emu_xhci_dev dev_model;

#define ISO_PACKETS 600

static struct tendril_iso_packet packets[ISO_PACKETS];
static uint8_t iso_raw[ISO_PACKETS * 1024 + 65536];
// Aligned to 64 KiB, so that where the packets cross a boundary, and so take
// two TRBs, does not depend on where the buffer lies.
static uint8_t *iso_buf;

static void iso_align(void) {
    iso_buf = (uint8_t *)(((uintptr_t)iso_raw + 65535) & ~(uintptr_t)65535);
}

// A controller with dev_model, of `speed`, made of `eps`, on a port of its
// kind.
static struct tendril_device *dev_setup(
    int speed,
    const struct emu_xhci_dev_ep *eps,
    size_t count
) {
    emu_xhci_init(&emu, 2, 2);
    if (!add()) {
        return NULL;
    }
    emu_xhci_dev_init(&dev_model, speed, eps, count);
    iso_align();
    return plug(speed >= TENDRIL_SPEED_SUPER ? 3 : 1, &dev_model.device);
}

static struct tendril_endpoint *dev_ep(struct tendril_device *dev, uint8_t address) {
    struct tendril_interface *intf = tendril_device_find_interface(dev, 0);
    for (size_t i = 0; intf != NULL && i < tendril_interface_num_endpoints(intf); i++) {
        struct tendril_endpoint *ep = tendril_interface_endpoint(intf, i);
        if (tendril_endpoint_address(ep) == address) {
            return ep;
        }
    }
    CHECK(false);
    return NULL;
}

static void iso_prepare(
    struct tendril_transfer *xfer,
    struct tendril_endpoint *ep,
    uint8_t *buf,
    struct tendril_iso_packet *pkts,
    size_t count,
    size_t length
) {
    tendril_transfer_init(xfer, ep);
    xfer->buffer = buf;
    xfer->length = count * length;
    xfer->num_iso_packets = count;
    xfer->iso_packets = pkts;
    xfer->timeout_ms = 5000;
    xfer->flags = TENDRIL_XFER_ISO_ASAP;
    for (size_t i = 0; i < count; i++) {
        pkts[i].length = length;
    }
}

static int iso(
    struct tendril_endpoint *ep,
    size_t count,
    size_t length,
    uint32_t flags,
    uint32_t start
) {
    struct tendril_transfer xfer;
    iso_prepare(&xfer, ep, iso_buf, packets, count, length);
    xfer.flags = flags;
    xfer.start_frame = start;
    return run_xfer(&xfer);
}

static bool packets_are(size_t count, int status, size_t actual) {
    for (size_t i = 0; i < count; i++) {
        if (packets[i].status != status || packets[i].actual != actual) {
            return false;
        }
    }
    return true;
}

static void iso_full(void) {
    const struct emu_xhci_dev_ep eps[] = {
        { 0x81, TENDRIL_ENDPOINT_XFER_ISOC, 192, 1, 0, 0, 0, 0, 100, 0, 0 },
        { 0x02, TENDRIL_ENDPOINT_XFER_ISOC, 192, 1, 0, 0, 0, 0, 0, 0, 0 }
    };
    struct tendril_device *dev = dev_setup(TENDRIL_SPEED_FULL, eps, 2);
    if (dev != NULL) {
        struct tendril_endpoint *in = dev_ep(dev, 0x81);
        struct tendril_endpoint *out = dev_ep(dev, 0x02);
        CHECK(iso(in, 8, 192, TENDRIL_XFER_ISO_ASAP, 0) == TENDRIL_OK);
        CHECK(packets_are(8, TENDRIL_OK, 100));
        CHECK(iso(out, 8, 192, TENDRIL_XFER_ISO_ASAP, 0) == TENDRIL_OK);
        CHECK(packets_are(8, TENDRIL_OK, 192) && dev_model.eps[1].taken == 8 * 192);
        // At frames to come, and at frames gone by.
        uint32_t frame = tendril_hc_frame_number(hc);
        CHECK(iso(in, 4, 192, 0, frame + 3) == TENDRIL_OK);
        CHECK(packets_are(4, TENDRIL_OK, 100));
        frame = tendril_hc_frame_number(hc);
        CHECK(iso(out, 4, 192, 0, frame - 20) == TENDRIL_OK);
        CHECK(packets_are(4, TENDRIL_ERR_MISSED, 0));
        // Packets of nothing, alone and among others.
        CHECK(iso(out, 2, 0, TENDRIL_XFER_ISO_ASAP, 0) == TENDRIL_OK);
        struct tendril_transfer xfer;
        iso_prepare(&xfer, out, iso_buf, packets, 3, 192);
        packets[1].length = 0;
        xfer.length = 2 * 192;
        CHECK(run_xfer(&xfer) == TENDRIL_OK);
        // Errors the controller reports for a packet.
        uint8_t overrun = EMU_XHCI_CC_ISOCH_BUFFER_OVERRUN;
        emu_xhci_xfer_fail(&emu, &dev_model.device, 0x81, 1, overrun, false);
        CHECK(iso(in, 4, 192, TENDRIL_XFER_ISO_ASAP, 0) == TENDRIL_OK);
        CHECK(packets[1].status == TENDRIL_ERR_OVERRUN && packets[2].status == TENDRIL_OK);
        emu_xhci_xfer_fail(&emu, &dev_model.device, 0x81, 3, EMU_XHCI_CC_MISSED_SERVICE, false);
        CHECK(iso(in, 4, 192, TENDRIL_XFER_ISO_ASAP, 0) == TENDRIL_OK);
        CHECK(packets[3].status == TENDRIL_ERR_MISSED);
    }
    done(0);
}

// TDs missed (xHCI 1.2, 4.10.3.2): with a Missed Service Error that names no
// TRB, and with none, before a TD that runs and as the last on the ring, which
// then runs dry. Their packets are missed, and their transfers end.
static void iso_missed(void) {
    const struct emu_xhci_dev_ep eps[] = {
        { 0x02, TENDRIL_ENDPOINT_XFER_ISOC, 192, 1, 0, 0, 0, 0, 0, 0, 0 }
    };
    struct tendril_device *dev = dev_setup(TENDRIL_SPEED_FULL, eps, 1);
    if (dev != NULL) {
        struct tendril_endpoint *out = dev_ep(dev, 0x02);
        emu.missed_null = true;
        uint32_t frame = tendril_hc_frame_number(hc);
        CHECK(iso(out, 4, 192, 0, frame - 20) == TENDRIL_OK);
        CHECK(packets_are(4, TENDRIL_ERR_MISSED, 0));
        emu.missed_silent = true;
        frame = tendril_hc_frame_number(hc);
        CHECK(iso(out, 4, 192, 0, frame - 2) == TENDRIL_OK);
        CHECK(packets_are(2, TENDRIL_ERR_MISSED, 0));
        CHECK(packets[2].status == TENDRIL_OK && packets[3].status == TENDRIL_OK);
        frame = tendril_hc_frame_number(hc);
        CHECK(iso(out, 4, 192, 0, frame - 20) == TENDRIL_OK);
        CHECK(packets_are(4, TENDRIL_ERR_MISSED, 0));
        // A transfer passed whole, before one that runs.
        struct tendril_transfer gone;
        struct tendril_transfer next;
        iso_prepare(&gone, out, iso_buf, packets, 2, 192);
        gone.flags = 0;
        gone.start_frame = tendril_hc_frame_number(hc) - 20;
        iso_prepare(&next, out, iso_buf + 2 * 192, packets + 2, 2, 192);
        CHECK(tendril_transfer_submit(&gone) == TENDRIL_OK);
        CHECK(run_xfer(&next) == TENDRIL_OK && tendril_transfer_done(&gone));
        CHECK(gone.status == TENDRIL_OK && packets_are(2, TENDRIL_ERR_MISSED, 0));
        CHECK(packets[2].status == TENDRIL_OK && packets[3].status == TENDRIL_OK);
    }
    done(0);
}

// An isochronous transfer cancelled behind one that waits for its frame, which
// the stop leaves to run then.
static void iso_cancel(void) {
    const struct emu_xhci_dev_ep eps[] = {
        { 0x02, TENDRIL_ENDPOINT_XFER_ISOC, 192, 1, 0, 0, 0, 0, 0, 0, 0 }
    };
    struct tendril_device *dev = dev_setup(TENDRIL_SPEED_FULL, eps, 1);
    if (dev != NULL) {
        struct tendril_endpoint *out = dev_ep(dev, 0x02);
        struct tendril_transfer first;
        struct tendril_transfer second;
        iso_prepare(&first, out, iso_buf, packets, 2, 192);
        first.flags = 0;
        first.start_frame = tendril_hc_frame_number(hc) + 50;
        iso_prepare(&second, out, iso_buf + 2 * 192, packets + 2, 2, 192);
        CHECK(tendril_transfer_submit(&first) == TENDRIL_OK);
        CHECK(tendril_transfer_submit(&second) == TENDRIL_OK);
        emu_xhci_run(&emu, 5);
        tendril_transfer_cancel(&second);
        CHECK(emu_xhci_run_until(&emu, xfer_done, &second, 1000));
        CHECK(second.status == TENDRIL_ERR_CANCELLED && !tendril_transfer_done(&first));
        CHECK(emu_xhci_run_until(&emu, xfer_done, &first, 1000));
        CHECK(first.status == TENDRIL_OK && packets_are(2, TENDRIL_OK, 192));
    }
    done(0);
}

// An isochronous ring that runs dry, with TDs on it, while it stops or is
// reset: that stop or reset is left to go on alone.
static void iso_dry_busy(void) {
    const struct emu_xhci_dev_ep eps[] = {
        { 0x02, TENDRIL_ENDPOINT_XFER_ISOC, 192, 1, 0, 0, 0, 0, 0, 0, 0 }
    };
    struct tendril_device *dev = dev_setup(TENDRIL_SPEED_FULL, eps, 1);
    if (dev != NULL) {
        struct tendril_endpoint *out = dev_ep(dev, 0x02);
        uint8_t slot = emu_xhci_slot(&emu, &dev_model.device);
        uint32_t ev = (uint32_t)EMU_XHCI_TRANSFER_EVENT << 10 | (uint32_t)4 << 16
                    | (uint32_t)slot << 24;
        uint32_t underrun = (uint32_t)EMU_XHCI_CC_RING_UNDERRUN << 24;
        struct tendril_transfer first;
        struct tendril_transfer second;
        iso_prepare(&first, out, iso_buf, packets, 2, 192);
        first.flags = 0;
        first.start_frame = tendril_hc_frame_number(hc) + 300;
        iso_prepare(&second, out, iso_buf + 2 * 192, packets + 2, 2, 192);
        CHECK(tendril_transfer_submit(&first) == TENDRIL_OK);
        CHECK(tendril_transfer_submit(&second) == TENDRIL_OK);
        emu_xhci_run(&emu, 5);
        size_t stops = emu.commands[EMU_XHCI_STOP_ENDPOINT];
        emu_xhci_cmd_fail(&emu, EMU_XHCI_STOP_ENDPOINT, 0, EMU_XHCI_RUN)->delay = 20 * 1000000;
        tendril_transfer_cancel(&second);
        emu_xhci_run(&emu, 5);
        emu_xhci_post(&emu, 0, underrun, ev);
        CHECK(emu_xhci_run_until(&emu, xfer_done, &second, 1000));
        CHECK(emu.commands[EMU_XHCI_STOP_ENDPOINT] == stops + 1);
        size_t resets = emu.commands[EMU_XHCI_RESET_ENDPOINT];
        emu_xhci_cmd_fail(&emu, EMU_XHCI_RESET_ENDPOINT, 0, EMU_XHCI_RUN)->delay = 20 * 1000000;
        emu_xhci_post(&emu, 0, (uint32_t)EMU_XHCI_CC_STALL << 24, ev);
        emu_xhci_run(&emu, 5);
        emu_xhci_post(&emu, 0, underrun, ev);
        emu_xhci_run(&emu, 50);
        CHECK(emu.commands[EMU_XHCI_RESET_ENDPOINT] == resets + 1);
        CHECK(emu.commands[EMU_XHCI_STOP_ENDPOINT] == stops + 1);
        CHECK(!tendril_transfer_done(&first));
        CHECK(emu_xhci_run_until(&emu, xfer_done, &first, 1000));
    }
    done(0);
}

// Missed Service Errors, and the end of a later TD, that come while the
// transfer before is cancelled, and a Missed Service Error that names a TRB
// not on the ring.
static void iso_missed_cancelled(void) {
    const struct emu_xhci_dev_ep eps[] = {
        { 0x02, TENDRIL_ENDPOINT_XFER_ISOC, 192, 1, 0, 0, 0, 0, 0, 0, 0 }
    };
    struct tendril_device *dev = dev_setup(TENDRIL_SPEED_FULL, eps, 1);
    if (dev != NULL) {
        struct tendril_endpoint *out = dev_ep(dev, 0x02);
        uint8_t slot = emu_xhci_slot(&emu, &dev_model.device);
        uint32_t ev = (uint32_t)EMU_XHCI_TRANSFER_EVENT << 10 | (uint32_t)4 << 16
                    | (uint32_t)slot << 24;
        uint32_t missed = (uint32_t)EMU_XHCI_CC_MISSED_SERVICE << 24;
        struct tendril_transfer xfers[3];
        for (size_t i = 0; i < 3; i++) {
            iso_prepare(&xfers[i], out, iso_buf + i * 192, packets + i, 1, 192);
        }
        xfers[0].flags = 0;
        xfers[0].start_frame = tendril_hc_frame_number(hc) + 300;
        for (size_t i = 0; i < 3; i++) {
            CHECK(tendril_transfer_submit(&xfers[i]) == TENDRIL_OK);
        }
        emu_xhci_run(&emu, 5);
        uint64_t trb = emu.slots[slot].eps[4].ring.deq;
        emu_xhci_cmd_fail(&emu, EMU_XHCI_STOP_ENDPOINT, 0, EMU_XHCI_RUN)->delay = 50 * 1000000;
        tendril_transfer_cancel(&xfers[0]);
        emu_xhci_run(&emu, 2);
        emu_xhci_post(&emu, 0, missed, ev);
        emu_xhci_post(&emu, 0, missed, ev);
        emu_xhci_post(&emu, 0x40, missed, ev);
        emu_xhci_post(&emu, trb + 32, (uint32_t)EMU_XHCI_CC_SUCCESS << 24, ev);
        CHECK(emu_xhci_run_until(&emu, xfer_done, &xfers[2], 10));
        CHECK(xfers[1].status == TENDRIL_OK && packets[1].status == TENDRIL_ERR_MISSED);
        CHECK(xfers[2].status == TENDRIL_OK && packets[2].status == TENDRIL_OK);
        CHECK(!tendril_transfer_done(&xfers[0]));
        CHECK(emu_xhci_run_until(&emu, xfer_done, &xfers[0], 1000));
        CHECK(xfers[0].status == TENDRIL_ERR_CANCELLED);
    }
    done(0);
}

// An isochronous transfer that goes after the Link TRB, a No Op TRB in the
// slot before it, cancelled before the controller came to the No Op: the
// endpoint stops there, before the transfer, of which nothing was passed.
static void iso_cancel_noop(void) {
    const struct emu_xhci_dev_ep eps[] = {
        { 0x02, TENDRIL_ENDPOINT_XFER_ISOC, 1023, 1, 0, 0, 0, 0, 0, 0, 0 }
    };
    struct tendril_device *dev = dev_setup(TENDRIL_SPEED_FULL, eps, 1);
    if (dev != NULL) {
        struct tendril_endpoint *out = dev_ep(dev, 0x02);
        // Two transfers of a TRB a packet take the ring to its last slot.
        for (size_t i = 0; i < 2; i++) {
            CHECK(iso(out, 511, 64, TENDRIL_XFER_ISO_ASAP, 0) == TENDRIL_OK);
        }
        // A packet across a 64 KiB boundary takes two TRBs, which cannot meet
        // the Link TRB.
        emu.xfer_hold = true;
        struct tendril_transfer late;
        iso_prepare(&late, out, iso_buf + 65536 - 512, packets, 2, 1000);
        CHECK(tendril_transfer_submit(&late) == TENDRIL_OK);
        tendril_transfer_cancel(&late);
        CHECK(emu_xhci_run_until(&emu, xfer_done, &late, 1000));
        CHECK(late.status == TENDRIL_ERR_CANCELLED);
        emu.xfer_hold = false;
        CHECK(iso(out, 2, 64, TENDRIL_XFER_ISO_ASAP, 0) == TENDRIL_OK);
    }
    done(0);
}

static void iso_high(void) {
    const struct emu_xhci_dev_ep eps[] = {
        { 0x81, TENDRIL_ENDPOINT_XFER_ISOC, 1024 | 2 << 11, 1, 0, 0, 0, 0, 3000, 0, 0 },
        { 0x02, TENDRIL_ENDPOINT_XFER_ISOC, 512 | 1 << 11, 4, 0, 0, 0, 0, 0, 0, 0 }
    };
    struct tendril_device *dev = dev_setup(TENDRIL_SPEED_HIGH, eps, 2);
    if (dev != NULL) {
        struct tendril_endpoint *in = dev_ep(dev, 0x81);
        struct tendril_endpoint *out = dev_ep(dev, 0x02);
        CHECK(iso(in, 16, 3072, TENDRIL_XFER_ISO_ASAP, 0) == TENDRIL_OK);
        CHECK(packets_are(16, TENDRIL_OK, 3000));
        // One packet of the three an interval may carry.
        CHECK(iso(in, 4, 1000, TENDRIL_XFER_ISO_ASAP, 0) == TENDRIL_OK);
        CHECK(packets_are(4, TENDRIL_OK, 1000));
        CHECK(iso(out, 16, 700, TENDRIL_XFER_ISO_ASAP, 0) == TENDRIL_OK);
        uint32_t frame = tendril_hc_frame_number(hc);
        CHECK(iso(out, 16, 1024, 0, frame + 2) == TENDRIL_OK);
        CHECK(packets_are(16, TENDRIL_OK, 1024));
    }
    done(0);
}

static void iso_super(void) {
    const struct emu_xhci_dev_ep eps[] = {
        { 0x81, TENDRIL_ENDPOINT_XFER_ISOC, 1024, 1, 3, 1, 8192, 0, 5000, 0, 0 },
        { 0x02, TENDRIL_ENDPOINT_XFER_ISOC, 1024, 1, 1, 0, 2048, 0, 0, 0, 0 }
    };
    struct tendril_device *dev = dev_setup(TENDRIL_SPEED_SUPER, eps, 2);
    if (dev != NULL) {
        struct tendril_endpoint *in = dev_ep(dev, 0x81);
        struct tendril_endpoint *out = dev_ep(dev, 0x02);
        CHECK(iso(in, 8, 8192, TENDRIL_XFER_ISO_ASAP, 0) == TENDRIL_OK);
        CHECK(packets_are(8, TENDRIL_OK, 5000));
        CHECK(iso(out, 8, 1500, TENDRIL_XFER_ISO_ASAP, 0) == TENDRIL_OK);
        CHECK(iso(out, 8, 2048, TENDRIL_XFER_ISO_ASAP, 0) == TENDRIL_OK);
    }
    done(0);
}

// Packets over several TRBs, rings that run full, and transfers too large for
// a ring.
static void iso_ring(void) {
    const struct emu_xhci_dev_ep eps[] = {
        { 0x81, TENDRIL_ENDPOINT_XFER_ISOC, 1023, 1, 0, 0, 0, 0, 600, 0, 0 },
        { 0x02, TENDRIL_ENDPOINT_XFER_ISOC, 64, 1, 0, 0, 0, 0, 0, 0, 0 }
    };
    struct tendril_device *dev = dev_setup(TENDRIL_SPEED_FULL, eps, 2);
    if (dev != NULL) {
        struct tendril_endpoint *in = dev_ep(dev, 0x81);
        struct tendril_endpoint *out = dev_ep(dev, 0x02);
        // Each packet's buffer split in two.
        glue_map_split(512);
        CHECK(iso(in, 6, 1000, TENDRIL_XFER_ISO_ASAP, 0) == TENDRIL_OK);
        CHECK(packets_are(6, TENDRIL_OK, 600));
        glue_map_split(0);
        static struct tendril_iso_packet more[2][ISO_PACKETS];
        static uint8_t bufs[2][ISO_PACKETS * 64];
        struct tendril_transfer xfers[3];
        emu.xfer_hold = true;
        iso_prepare(&xfers[0], out, bufs[0], more[0], 500, 64);
        iso_prepare(&xfers[1], out, bufs[1], more[1], 500, 64);
        iso_prepare(&xfers[2], out, iso_buf, packets, 100, 64);
        CHECK(tendril_transfer_submit(&xfers[0]) == TENDRIL_OK);
        CHECK(tendril_transfer_submit(&xfers[1]) == TENDRIL_OK);
        CHECK(tendril_transfer_submit(&xfers[2]) == TENDRIL_ERR_BUSY);
        emu.xfer_hold = false;
        CHECK(emu_xhci_run_until(&emu, xfer_done, &xfers[1], 5000));
        CHECK(xfers[0].status == TENDRIL_OK && xfers[1].status == TENDRIL_OK);
        CHECK(emu.ring_full == 0);
        // More packets than the ring holds, with data or without, which no
        // bounce buffer makes fit.
        static struct tendril_iso_packet many[1100];
        static uint8_t big[1100];
        iso_prepare(&xfers[0], out, big, many, 1100, 1);
        CHECK(tendril_transfer_submit(&xfers[0]) == TENDRIL_ERR_INVALID);
        iso_prepare(&xfers[0], out, NULL, many, 1100, 0);
        CHECK(tendril_transfer_submit(&xfers[0]) == TENDRIL_ERR_INVALID);
        // Packets over 64 KiB boundaries in more TRBs than the ring holds,
        // bounced or not.
        static alignas(4096) uint8_t pages[1020 * 1023];
        iso_prepare(&xfers[0], in, pages, many, 1020, 1023);
        CHECK(tendril_transfer_submit(&xfers[0]) == TENDRIL_ERR_INVALID);
        // Packets that a mapping cut at every page puts in more TRBs than the
        // ring holds, and a bounce buffer in fewer.
        glue_map_split(4096);
        iso_prepare(&xfers[0], in, pages, many, 1000, 1023);
        CHECK(run_xfer(&xfers[0]) == TENDRIL_OK);
        glue_map_split(0);
    }
    done(0);
}

// xHCI 0.96's TD Size, in KiB left rather than in packets, over a TD of two
// TRBs.
static void bulk_096(void) {
    // The TDs' TRBs fall where the buffer's host address puts its 64 KiB
    // boundaries.
    glue_iommu(GLUE_IOMMU_OFF);
    const struct emu_xhci_dev_ep eps[] = {
        { 0x01, TENDRIL_ENDPOINT_XFER_BULK, 64, 0, 0, 0, 0, 0, 0, 0, 0 }
    };
    emu_xhci_init(&emu, 2, 2);
    emu.version = 0x0096;
    if (add()) {
        emu_xhci_dev_init(&dev_model, TENDRIL_SPEED_FULL, eps, 1);
        struct tendril_device *dev = plug(1, &dev_model.device);
        struct tendril_endpoint *ep = dev == NULL ? NULL : dev_ep(dev, 0x01);
        if (ep != NULL) {
            static uint8_t big[3 * 65536];
            uintptr_t base = ((uintptr_t)big + 65535) & ~(uintptr_t)65535;
            uint8_t *across = (uint8_t *)(base + 65536 - 4096);
            size_t actual = 0;
            CHECK(bulk(ep, across, 8192, 0, &actual) == TENDRIL_OK && actual == 8192);
        }
    }
    CHECK(emu.td_size_errors == 0);
    done(0);
}

// Streams

static void streams(void) {
    const struct emu_xhci_dev_ep eps[] = {
        { 0x81, TENDRIL_ENDPOINT_XFER_BULK, 1024, 0, 0, 4, 0, 0, 100, 0, 0 },
        { 0x02, TENDRIL_ENDPOINT_XFER_BULK, 1024, 0, 0, 4, 0, 0, 0, 0, 0 },
        { 0x83, TENDRIL_ENDPOINT_XFER_BULK, 1024, 0, 0, 0, 0, SIZE_MAX, 10, 0, 0 }
    };
    struct tendril_device *dev = dev_setup(TENDRIL_SPEED_SUPER, eps, 3);
    if (dev != NULL) {
        struct tendril_endpoint *pair[2] = { dev_ep(dev, 0x81), dev_ep(dev, 0x02) };
        struct op op = { false, 0 };
        size_t n = 8;
        int st = tendril_endpoint_alloc_streams(pair, 2, &n, op_done, &op);
        CHECK(finish(&op, st) == TENDRIL_OK && n == 8);
        uint8_t buf[512];
        for (size_t s = 1; s <= 3; s++) {
            struct tendril_transfer xfer;
            prepare(&xfer, pair[1], buf, sizeof(buf));
            xfer.stream = s;
            CHECK(run_xfer(&xfer) == TENDRIL_OK && dev_model.last_stream == s);
            dev_model.eps[0].ready = 1;
            prepare(&xfer, pair[0], buf, sizeof(buf));
            xfer.stream = (uint16_t)(s + 4);
            CHECK(run_xfer(&xfer) == TENDRIL_OK && xfer.actual == 100);
        }
        // Transfers on two streams cancelled together, and a third going on.
        struct tendril_transfer xfers[3];
        static uint8_t bufs[3][512];
        for (size_t i = 0; i < 3; i++) {
            prepare(&xfers[i], pair[0], bufs[i], 512);
            xfers[i].stream = (uint16_t)(i + 1);
            CHECK(tendril_transfer_submit(&xfers[i]) == TENDRIL_OK);
        }
        emu_xhci_run(&emu, 5);
        tendril_transfer_cancel(&xfers[0]);
        tendril_transfer_cancel(&xfers[1]);
        CHECK(emu_xhci_run_until(&emu, xfer_done, &xfers[1], 1000));
        CHECK(xfers[0].status == TENDRIL_ERR_CANCELLED);
        dev_model.eps[0].ready = 1;
        CHECK(emu_xhci_run_until(&emu, xfer_done, &xfers[2], 1000));
        CHECK(xfers[2].status == TENDRIL_OK);
        // A stall on a stream halts no other.
        emu_xhci_xfer_fail(&emu, &dev_model.device, 0x02, 0, EMU_XHCI_CC_STALL, true);
        prepare(&xfers[0], pair[1], bufs[0], 512);
        xfers[0].stream = 2;
        CHECK(run_xfer(&xfers[0]) == TENDRIL_ERR_STALL);
        CHECK(run_xfer(&xfers[0]) == TENDRIL_OK);
        // Streams again on endpoints that have them.
        n = 4;
        op.done = false;
        st = tendril_endpoint_alloc_streams(pair, 2, &n, op_done, &op);
        CHECK(finish(&op, st) == TENDRIL_ERR_BUSY);
        // A stream the endpoint does not have, and none.
        prepare(&xfers[0], pair[1], bufs[0], 512);
        xfers[0].stream = 12;
        CHECK(tendril_transfer_submit(&xfers[0]) == TENDRIL_ERR_INVALID);
        prepare(&xfers[0], pair[1], bufs[0], 512);
        CHECK(tendril_transfer_submit(&xfers[0]) == TENDRIL_ERR_INVALID);
    }
    done(0);
}

// As many streams as the controller's primary arrays hold, and none.
static void streams_limits(void) {
    const struct emu_xhci_dev_ep eps[] = {
        { 0x81, TENDRIL_ENDPOINT_XFER_BULK, 1024, 0, 0, 10, 0, 0, 100, 0, 0 }
    };
    emu_xhci_init(&emu, 0, 1);
    emu.max_psa = 2;
    if (add()) {
        emu_xhci_dev_init(&dev_model, TENDRIL_SPEED_SUPER, eps, 1);
        struct tendril_device *dev = plug(1, &dev_model.device);
        if (dev != NULL) {
            struct tendril_endpoint *ep = dev_ep(dev, 0x81);
            struct op op = { false, 0 };
            size_t n = 100;
            int st = tendril_endpoint_alloc_streams(&ep, 1, &n, op_done, &op);
            CHECK(finish(&op, st) == TENDRIL_OK && n == 7);
            struct tendril_transfer xfer;
            uint8_t buf[512];
            prepare(&xfer, ep, buf, sizeof(buf));
            xfer.stream = 7;
            dev_model.eps[0].ready = 1;
            CHECK(run_xfer(&xfer) == TENDRIL_OK);
        }
    }
    done(0);
    emu_xhci_init(&emu, 0, 1);
    emu.max_psa = 0;
    if (add()) {
        emu_xhci_dev_init(&dev_model, TENDRIL_SPEED_SUPER, eps, 1);
        struct tendril_device *dev = plug(1, &dev_model.device);
        if (dev != NULL) {
            struct tendril_endpoint *ep = dev_ep(dev, 0x81);
            struct op op = { false, 0 };
            size_t n = 4;
            int st = tendril_endpoint_alloc_streams(&ep, 1, &n, op_done, &op);
            CHECK(st == TENDRIL_ERR_UNSUPPORTED);
        }
    }
    done(0);
}

// A request for streams that names an endpoint twice, which is refused, the
// endpoint left as it was.
static void streams_twice(void) {
    const struct emu_xhci_dev_ep eps[] = {
        { 0x81, TENDRIL_ENDPOINT_XFER_BULK, 1024, 0, 0, 4, 0, 0, 100, 0, 0 }
    };
    struct tendril_device *dev = dev_setup(TENDRIL_SPEED_SUPER, eps, 1);
    if (dev != NULL) {
        struct tendril_endpoint *ep = dev_ep(dev, 0x81);
        struct tendril_endpoint *twice[2] = { ep, ep };
        struct op op = { false, 0 };
        size_t n = 2;
        int st = tendril_endpoint_alloc_streams(twice, 2, &n, op_done, &op);
        CHECK(finish(&op, st) == TENDRIL_ERR_INVALID);
        st = tendril_endpoint_alloc_streams(&ep, 1, &n, op_done, &op);
        CHECK(finish(&op, st) == TENDRIL_OK && n == 2);
    }
    done(0);
}

// Controllers whose streams do not work, which a request for streams finds
// refused: ASMedia's, Etron's, Fresco Logic's, and VIA's.
static void streams_quirk(void) {
    static const uint16_t ids[][2] = {
        { 0x1b21, 0x1042 },
        { 0x1b6f, 0x7023 },
        { 0x1b6f, 0x7052 },
        { 0x1b73, 0x1000 },
        { 0x1b73, 0x1009 },
        { 0x1106, 0x3432 }
    };
    for (size_t i = 0; i < sizeof(ids) / sizeof(ids[0]); i++) {
        uint32_t quirks = tendril_pci_hc_quirks(TENDRIL_HC_XHCI, ids[i][0], ids[i][1]);
        CHECK((quirks & TENDRIL_HC_QUIRK_NO_STREAMS) != 0);
    }
    const struct emu_xhci_dev_ep eps[] = {
        { 0x81, TENDRIL_ENDPOINT_XFER_BULK, 1024, 0, 0, 4, 0, 0, 100, 0, 0 }
    };
    emu_xhci_init(&emu, 2, 2);
    emu.pci_mode = true;
    emu.pci[0] = 0x21;
    emu.pci[1] = 0x1b;
    emu.pci[2] = 0x42;
    emu.pci[3] = 0x10;
    if (add()) {
        emu_xhci_dev_init(&dev_model, TENDRIL_SPEED_SUPER, eps, 1);
        struct tendril_device *dev = plug(3, &dev_model.device);
        struct tendril_endpoint *ep = dev == NULL ? NULL : dev_ep(dev, 0x81);
        if (ep != NULL) {
            size_t n = 4;
            int st = tendril_endpoint_alloc_streams(&ep, 1, &n, NULL, NULL);
            CHECK(st == TENDRIL_ERR_UNSUPPORTED);
        }
    }
    done(0);
}

// A transfer on a stream while the controller is being given the streams, and
// streams the controller refuses, after which the endpoint runs without them.
static void streams_pending(void) {
    const struct emu_xhci_dev_ep eps[] = {
        { 0x81, TENDRIL_ENDPOINT_XFER_BULK, 1024, 0, 0, 4, 0, SIZE_MAX, 100, 0, 0 }
    };
    struct tendril_device *dev = dev_setup(TENDRIL_SPEED_SUPER, eps, 1);
    if (dev != NULL) {
        struct tendril_endpoint *in = dev_ep(dev, 0x81);
        uint8_t buf[512];
        struct tendril_transfer xfer;
        struct emu_xhci_cmd_fault *f = emu_xhci_cmd_fail(
            &emu, EMU_XHCI_CONFIGURE_ENDPOINT, 0, EMU_XHCI_RUN
        );
        f->delay = 20 * 1000000;
        struct op op = { false, 0 };
        size_t n = 4;
        int st = tendril_endpoint_alloc_streams(&in, 1, &n, op_done, &op);
        prepare(&xfer, in, buf, sizeof(buf));
        xfer.stream = 1;
        CHECK(tendril_transfer_submit(&xfer) == TENDRIL_ERR_BUSY);
        CHECK(finish(&op, st) == TENDRIL_OK && run_xfer(&xfer) == TENDRIL_OK);
        // Refused, on the endpoint of another configuration.
        op.done = false;
        st = tendril_device_set_configuration(dev, 1, op_done, &op);
        CHECK(finish(&op, st) == TENDRIL_OK);
        in = dev_ep(dev, 0x81);
        emu_xhci_cmd_fail(&emu, EMU_XHCI_CONFIGURE_ENDPOINT, 0, EMU_XHCI_CC_RESOURCE);
        op.done = false;
        n = 4;
        st = tendril_endpoint_alloc_streams(&in, 1, &n, op_done, &op);
        CHECK(finish(&op, st) == TENDRIL_ERR_BANDWIDTH);
        prepare(&xfer, in, buf, sizeof(buf));
        CHECK(run_xfer(&xfer) == TENDRIL_OK && xfer.actual == 100);
    }
    done(0);
}

// Streams on an endpoint with a transfer queued, and while another change to
// the device's contexts is under way.
static void streams_busy(void) {
    const struct emu_xhci_dev_ep eps[] = {
        { 0x81, TENDRIL_ENDPOINT_XFER_BULK, 1024, 0, 0, 4, 0, 0, 100, 0, 0 },
        { 0x02, TENDRIL_ENDPOINT_XFER_BULK, 1024, 0, 0, 4, 0, 0, 0, 0, 0 }
    };
    struct tendril_device *dev = dev_setup(TENDRIL_SPEED_SUPER, eps, 2);
    if (dev != NULL) {
        struct tendril_endpoint *in = dev_ep(dev, 0x81);
        struct tendril_endpoint *out = dev_ep(dev, 0x02);
        uint8_t buf[512];
        struct tendril_transfer xfer;
        prepare(&xfer, in, buf, sizeof(buf));
        CHECK(tendril_transfer_submit(&xfer) == TENDRIL_OK);
        struct op op = { false, 0 };
        size_t n = 4;
        int st = tendril_endpoint_alloc_streams(&in, 1, &n, op_done, &op);
        CHECK(finish(&op, st) == TENDRIL_ERR_BUSY);
        tendril_transfer_cancel(&xfer);
        CHECK(emu_xhci_run_until(&emu, xfer_done, &xfer, 1000));
        // A clear of OUT's halt holds the contexts while streams wait.
        struct emu_xhci_cmd_fault *f = emu_xhci_cmd_fail(
            &emu, EMU_XHCI_CONFIGURE_ENDPOINT, 0, EMU_XHCI_RUN
        );
        f->delay = 20 * 1000000;
        struct op clear = { false, 0 };
        CHECK(tendril_endpoint_clear_halt(out, op_done, &clear) == TENDRIL_OK);
        emu_xhci_run(&emu, 5);
        op.done = false;
        n = 4;
        st = tendril_endpoint_alloc_streams(&in, 1, &n, op_done, &op);
        CHECK(finish(&op, st) == TENDRIL_OK && finish(&clear, TENDRIL_OK) == TENDRIL_OK);
        // Waiting, the second time, for an endpoint that has streams already.
        f = emu_xhci_cmd_fail(&emu, EMU_XHCI_CONFIGURE_ENDPOINT, 0, EMU_XHCI_RUN);
        f->delay = 20 * 1000000;
        clear.done = false;
        CHECK(tendril_endpoint_clear_halt(out, op_done, &clear) == TENDRIL_OK);
        emu_xhci_run(&emu, 5);
        struct tendril_endpoint *both[2] = { in, out };
        op.done = false;
        n = 4;
        st = tendril_endpoint_alloc_streams(both, 2, &n, op_done, &op);
        CHECK(finish(&op, st) == TENDRIL_ERR_BUSY && finish(&clear, TENDRIL_OK) == TENDRIL_OK);
        CHECK(tendril_endpoint_max_streams(out) != 0);
        // More endpoints than a change of contexts holds, which a caller can
        // give by naming one again and again.
        static struct tendril_endpoint *many[63];
        for (size_t i = 0; i < 63; i++) {
            many[i] = in;
        }
        f = emu_xhci_cmd_fail(&emu, EMU_XHCI_CONFIGURE_ENDPOINT, 0, EMU_XHCI_RUN);
        f->delay = 20 * 1000000;
        clear.done = false;
        CHECK(tendril_endpoint_clear_halt(out, op_done, &clear) == TENDRIL_OK);
        emu_xhci_run(&emu, 5);
        n = 4;
        CHECK(tendril_endpoint_alloc_streams(many, 63, &n, op_done, &op) == TENDRIL_ERR_INVALID);
        CHECK(finish(&clear, TENDRIL_OK) == TENDRIL_OK);
    }
    done(0);
}

// Hubs

static struct model_hub hub;
static struct model_loop leaf[3];

static void hub_high(void) {
    emu_xhci_init(&emu, 2, 2);
    if (add()) {
        model_hub_init(&hub, 4, TENDRIL_SPEED_HIGH);
        static const int speeds[] = {
            TENDRIL_SPEED_FULL, TENDRIL_SPEED_LOW, TENDRIL_SPEED_HIGH
        };
        for (size_t i = 0; i < 3; i++) {
            model_loop_init(&leaf[i], speeds[i]);
            model_hub_plug(&hub, i + 1, &leaf[i].device);
        }
        struct tendril_device *h = plug(1, &hub.device);
        if (h != NULL) {
            for (size_t i = 0; i < 3; i++) {
                struct tendril_device *d = tendril_device_child(h, (uint8_t)(i + 1));
                CHECK(d != NULL && tendril_device_active_config(d) != NULL);
                if (d != NULL) {
                    uint8_t buf[8];
                    uint8_t type = TENDRIL_DIR_IN | TENDRIL_TYPE_VENDOR | TENDRIL_RECIP_DEVICE;
                    int st = tendril_control(d, type, MODEL_LOOP_STORE, 0, 0, buf, 8, NULL, 1000);
                    CHECK(st == TENDRIL_OK);
                }
            }
            model_hub_plug(&hub, 2, NULL);
            emu_xhci_run(&emu, 600);
            CHECK(emu_xhci_settle(&emu, 5000));
            CHECK(tendril_device_child(h, 2) == NULL);
        }
    }
    done(0);
}

static struct emu_xhci_ss_hub ss_hub;

static void hub_super(void) {
    emu_xhci_init(&emu, 2, 2);
    if (add()) {
        emu_xhci_ss_hub_init(&ss_hub, 4);
        const struct emu_xhci_dev_ep eps[] = {
            { 0x81, TENDRIL_ENDPOINT_XFER_BULK, 1024, 0, 0, 0, 0, SIZE_MAX, 64, 0, 0 }
        };
        emu_xhci_dev_init(&dev_model, TENDRIL_SPEED_SUPER, eps, 1);
        model_hub_plug(&ss_hub.hub, 2, &dev_model.device);
        struct tendril_device *h = plug(3, &ss_hub.hub.device);
        if (h != NULL) {
            struct tendril_device *d = tendril_device_child(h, 2);
            CHECK(d != NULL && tendril_device_active_config(d) != NULL);
            CHECK(ss_hub.depth == 0);
            if (d != NULL) {
                uint8_t buf[512];
                size_t actual;
                CHECK(bulk(dev_ep(d, 0x81), buf, sizeof(buf), 0, &actual) == TENDRIL_OK);
                CHECK(actual == 64);
            }
        }
    }
    done(0);
}

// More of control transfers: their status stage held back until their data
// stage is over, as a quirk asks, and an endpoint 0 whose packet size stays.
static void control_step(void) {
    emu_xhci_init(&emu, 2, 2);
    emu.quirks = TENDRIL_HC_QUIRK_XHCI_CTRL_STEP;
    if (add()) {
        model_loop_init(&loop, TENDRIL_SPEED_FULL);
        loop.device_desc[7] = 8;
        struct tendril_device *dev = plug(1, &loop.device);
        if (dev != NULL) {
            uint8_t out[40];
            uint8_t in[64];
            fill(out, sizeof(out), 8);
            uint8_t type = TENDRIL_TYPE_VENDOR | TENDRIL_RECIP_DEVICE;
            int st = tendril_control(
                dev, type | TENDRIL_DIR_OUT, MODEL_LOOP_STORE, 0, 0, out, sizeof(out), NULL, 1000
            );
            CHECK(st == TENDRIL_OK);
            size_t actual = 0;
            st = tendril_control(
                dev, type | TENDRIL_DIR_IN, MODEL_LOOP_STORE, 0, 0, in, sizeof(in), &actual, 1000
            );
            CHECK(st == TENDRIL_OK && actual == sizeof(out));
            // The status stage fails, after the data stage moved its bytes.
            struct emu_xhci_xfer_fault *f = emu_xhci_xfer_fail(
                &emu, &loop.device, 0, 0, EMU_XHCI_CC_STALL, true
            );
            f->status = true;
            st = tendril_control(
                dev, type | TENDRIL_DIR_IN, MODEL_LOOP_STORE, 0, 0, in, sizeof(in), &actual, 1000
            );
            CHECK(st == TENDRIL_ERR_STALL && actual == sizeof(out));
            st = tendril_control(
                dev, type | TENDRIL_DIR_IN, MODEL_LOOP_STORE, 0, 0, in, sizeof(in), &actual, 1000
            );
            CHECK(st == TENDRIL_OK);
        }
    }
    done(0);
}

// Isochronous packets that cross a 64 KiB boundary, each TD of two TRBs.
static void iso_split(void) {
    // The TDs' TRBs fall where the buffer's host address puts its 64 KiB
    // boundaries.
    glue_iommu(GLUE_IOMMU_OFF);
    const struct emu_xhci_dev_ep eps[] = {
        { 0x81, TENDRIL_ENDPOINT_XFER_ISOC, 1024 | 2 << 11, 1, 0, 0, 0, 0, 1000, 0, 0 },
        { 0x02, TENDRIL_ENDPOINT_XFER_ISOC, 1024 | 2 << 11, 1, 0, 0, 0, 0, 0, 0, 0 }
    };
    // The packet across the boundary is short in its first TRB.
    struct tendril_device *dev = dev_setup(TENDRIL_SPEED_HIGH, eps, 2);
    if (dev != NULL) {
        static uint8_t buf[4 * 65536];
        uintptr_t base = ((uintptr_t)buf + 65535) & ~(uintptr_t)65535;
        for (size_t e = 0; e < 2; e++) {
            struct tendril_transfer xfer;
            struct tendril_endpoint *ep = dev_ep(dev, eps[e].address);
            iso_prepare(&xfer, ep, (uint8_t *)(base + 65536 - 4500), packets, 3, 3000);
            CHECK(run_xfer(&xfer) == TENDRIL_OK);
            size_t want = e == 0 ? 1000 : 3000;
            CHECK(packets_are(3, TENDRIL_OK, want));
        }
    }
    done(0);
}

// The first of two pending transfers cancelled, which moves the dequeue
// pointer to the second.
static void cancel_first(void) {
    struct tendril_interface *intf = loop_setup(TENDRIL_SPEED_HIGH);
    if (intf != NULL) {
        struct tendril_endpoint *out = find_ep(intf, TENDRIL_ENDPOINT_XFER_BULK, TENDRIL_DIR_OUT);
        struct tendril_endpoint *in = find_ep(intf, TENDRIL_ENDPOINT_XFER_BULK, TENDRIL_DIR_IN);
        static uint8_t buf[3][512];
        struct tendril_transfer xfers[2];
        for (size_t i = 0; i < 2; i++) {
            prepare(&xfers[i], in, buf[i], 512);
            CHECK(tendril_transfer_submit(&xfers[i]) == TENDRIL_OK);
        }
        emu_xhci_run(&emu, 5);
        tendril_transfer_cancel(&xfers[0]);
        CHECK(emu_xhci_run_until(&emu, xfer_done, &xfers[0], 1000));
        CHECK(xfers[0].status == TENDRIL_ERR_CANCELLED);
        fill(buf[2], 33, 1);
        CHECK(bulk(out, buf[2], 33, 0, NULL) == TENDRIL_OK);
        CHECK(emu_xhci_run_until(&emu, xfer_done, &xfers[1], 1000));
        CHECK(xfers[1].status == TENDRIL_OK && xfers[1].actual == 33);
    }
    done(0);
}

// A transfer cancelled while the endpoint recovers from another's
// cancellation, which takes another stop once the recovery is over.
static void cancel_in_recovery(void) {
    struct tendril_interface *intf = loop_setup(TENDRIL_SPEED_HIGH);
    if (intf != NULL) {
        struct tendril_endpoint *out = find_ep(intf, TENDRIL_ENDPOINT_XFER_BULK, TENDRIL_DIR_OUT);
        struct tendril_endpoint *in = find_ep(intf, TENDRIL_ENDPOINT_XFER_BULK, TENDRIL_DIR_IN);
        static uint8_t buf[3][512];
        struct tendril_transfer xfers[3];
        prepare(&xfers[0], in, buf[0], 512);
        CHECK(tendril_transfer_submit(&xfers[0]) == TENDRIL_OK);
        emu_xhci_run(&emu, 5);
        emu_xhci_cmd_fail(&emu, EMU_XHCI_SET_TR_DEQUEUE, 0, EMU_XHCI_RUN)->delay = 30 * 1000000;
        tendril_transfer_cancel(&xfers[0]);
        emu_xhci_run(&emu, 5);
        for (size_t i = 1; i < 3; i++) {
            prepare(&xfers[i], in, buf[i], 512);
            CHECK(tendril_transfer_submit(&xfers[i]) == TENDRIL_OK);
        }
        tendril_transfer_cancel(&xfers[1]);
        CHECK(emu_xhci_run_until(&emu, xfer_done, &xfers[1], 1000));
        CHECK(xfers[0].status == TENDRIL_ERR_CANCELLED);
        CHECK(xfers[1].status == TENDRIL_ERR_CANCELLED);
        fill(buf[0], 20, 1);
        CHECK(bulk(out, buf[0], 20, 0, NULL) == TENDRIL_OK);
        CHECK(emu_xhci_run_until(&emu, xfer_done, &xfers[2], 1000));
        CHECK(xfers[2].status == TENDRIL_OK && xfers[2].actual == 20);
    }
    done(0);
}

// A halt while a cancellation's Stop Endpoint waits, and one the controller
// never reported.
static void halt_while_stopping(void) {
    struct tendril_interface *intf = loop_setup(TENDRIL_SPEED_HIGH);
    if (intf != NULL) {
        struct tendril_endpoint *in = find_ep(intf, TENDRIL_ENDPOINT_XFER_BULK, TENDRIL_DIR_IN);
        uint8_t buf[512];
        struct tendril_transfer xfer;
        prepare(&xfer, in, buf, sizeof(buf));
        CHECK(tendril_transfer_submit(&xfer) == TENDRIL_OK);
        emu_xhci_run(&emu, 5);
        emu_xhci_cmd_fail(&emu, EMU_XHCI_STOP_ENDPOINT, 0, EMU_XHCI_RUN)->delay = 20 * 1000000;
        tendril_transfer_cancel(&xfer);
        loop.device.halted |= model_halt_bit(0x81);
        CHECK(emu_xhci_run_until(&emu, xfer_done, &xfer, 1000));
        CHECK(xfer.status == TENDRIL_ERR_STALL || xfer.status == TENDRIL_ERR_CANCELLED);
        CHECK(clear_halt(in) == TENDRIL_OK);
        // Halted without a word: the stop finds it so.
        emu_xhci_xfer_fail(&emu, &loop.device, 0x81, 0, EMU_XHCI_CC_STALL, true)->silent = true;
        prepare(&xfer, in, buf, sizeof(buf));
        xfer.timeout_ms = 50;
        CHECK(run_xfer(&xfer) == TENDRIL_ERR_TIMEOUT);
        uint8_t data[] = { 1, 2, 3, 4, 5, 6, 7, 8 };
        struct tendril_endpoint *out = find_ep(intf, TENDRIL_ENDPOINT_XFER_BULK, TENDRIL_DIR_OUT);
        CHECK(bulk(out, data, 8, 0, NULL) == TENDRIL_OK);
        size_t actual;
        CHECK(bulk(in, buf, sizeof(buf), 0, &actual) == TENDRIL_OK && actual == 8);
    }
    done(0);
}

#define RING_FILL 1100

static struct tendril_transfer fills[RING_FILL];
static uint8_t fill_buf[RING_FILL];

// Rings with no room left: bulk and control transfers are refused.
static void rings_full(void) {
    struct tendril_interface *intf = loop_setup(TENDRIL_SPEED_HIGH);
    if (intf != NULL) {
        struct tendril_endpoint *in = find_ep(intf, TENDRIL_ENDPOINT_XFER_BULK, TENDRIL_DIR_IN);
        struct tendril_device *dev = tendril_interface_device(intf);
        emu.xfer_hold = true;
        size_t queued = 0;
        int st = TENDRIL_OK;
        while (queued < RING_FILL && st == TENDRIL_OK) {
            prepare(&fills[queued], in, &fill_buf[queued], 1);
            st = tendril_transfer_submit(&fills[queued]);
            queued += st == TENDRIL_OK ? 1 : 0;
        }
        CHECK(st == TENDRIL_ERR_BUSY && queued == 1022);
        size_t controls = 0;
        st = TENDRIL_OK;
        static struct tendril_transfer ctl[100];
        while (controls < 100 && st == TENDRIL_OK) {
            tendril_transfer_init(&ctl[controls], tendril_device_ep0(dev));
            ctl[controls].setup.request_type = TENDRIL_DIR_IN | TENDRIL_TYPE_VENDOR;
            ctl[controls].setup.request = MODEL_LOOP_STORE;
            ctl[controls].setup.length = tendril_le16(1);
            ctl[controls].buffer = &fill_buf[controls];
            ctl[controls].length = 1;
            st = tendril_transfer_submit(&ctl[controls]);
            controls += st == TENDRIL_OK ? 1 : 0;
        }
        CHECK(st == TENDRIL_ERR_BUSY && controls == 84);
        emu.xfer_hold = false;
        for (size_t i = 0; i < queued; i++) {
            tendril_transfer_cancel(&fills[i]);
        }
        for (size_t i = 0; i < queued; i++) {
            CHECK(emu_xhci_run_until(&emu, xfer_done, &fills[i], 2000));
        }
        for (size_t i = 0; i < controls; i++) {
            CHECK(emu_xhci_run_until(&emu, xfer_done, &ctl[i], 2000));
            CHECK(ctl[i].status == TENDRIL_OK);
        }
    }
    done(0);
}

// Transfers of more TRBs than a ring holds: bounced into one buffer, or too
// large even so.
static void too_large(void) {
    struct tendril_interface *intf = loop_setup(TENDRIL_SPEED_HIGH);
    if (intf != NULL) {
        struct tendril_endpoint *out = find_ep(intf, TENDRIL_ENDPOINT_XFER_BULK, TENDRIL_DIR_OUT);
        struct tendril_endpoint *in = find_ep(intf, TENDRIL_ENDPOINT_XFER_BULK, TENDRIL_DIR_IN);
        static uint8_t huge[1024 * 65536 + 4096];
        uint8_t *page = (uint8_t *)(((uintptr_t)huge + 4095) & ~(uintptr_t)4095);
        glue_map_split(4);
        fill(page, 4096, 2);
        size_t actual;
        CHECK(bulk(out, page, 4096, 0, &actual) == TENDRIL_OK && actual == 4096);
        glue_map_split(0);
        static uint8_t got[4096];
        CHECK(bulk(in, got, sizeof(got), 0, &actual) == TENDRIL_OK && actual == 4096);
        CHECK(memcmp(got, page, 4096) == 0);
        CHECK(bulk(out, page, 1023 * 65536, 0, NULL) == TENDRIL_ERR_INVALID);
    }
    done(0);
}

// A cancelled TD that a Link TRB splits, turned into no-ops while the one
// before it waits.
static void cancel_across_link(void) {
    // The TDs' TRBs fall where the buffer's host address puts its 64 KiB
    // boundaries.
    glue_iommu(GLUE_IOMMU_OFF);
    const struct emu_xhci_dev_ep eps[] = {
        { 0x81, TENDRIL_ENDPOINT_XFER_BULK, 512, 0, 0, 0, 0, SIZE_MAX, 1, 0, 0 }
    };
    struct tendril_device *dev = dev_setup(TENDRIL_SPEED_HIGH, eps, 1);
    if (dev != NULL) {
        struct tendril_endpoint *in = dev_ep(dev, 0x81);
        emu.xfer_hold = true;
        for (size_t i = 0; i < 1020; i++) {
            prepare(&fills[i], in, &fill_buf[i], 1);
            CHECK(tendril_transfer_submit(&fills[i]) == TENDRIL_OK);
        }
        emu.xfer_hold = false;
        for (size_t i = 0; i < 1020; i++) {
            CHECK(emu_xhci_run_until(&emu, xfer_done, &fills[i], 2000));
        }
        dev_model.eps[0].ready = 0;
        static uint8_t far[3 * 65536];
        uintptr_t base = ((uintptr_t)far + 65535) & ~(uintptr_t)65535;
        struct tendril_transfer xfers[3];
        prepare(&xfers[0], in, fill_buf, 512);
        prepare(&xfers[1], in, (uint8_t *)(base + 65536 - 512), 70000);
        prepare(&xfers[2], in, fill_buf, 512);
        for (size_t i = 0; i < 3; i++) {
            CHECK(tendril_transfer_submit(&xfers[i]) == TENDRIL_OK);
        }
        emu_xhci_run(&emu, 5);
        tendril_transfer_cancel(&xfers[1]);
        CHECK(emu_xhci_run_until(&emu, xfer_done, &xfers[1], 1000));
        CHECK(xfers[1].status == TENDRIL_ERR_CANCELLED);
        dev_model.eps[0].ready = 2;
        CHECK(emu_xhci_run_until(&emu, xfer_done, &xfers[2], 1000));
        CHECK(xfers[0].status == TENDRIL_OK && xfers[2].status == TENDRIL_OK);
    }
    done(0);
}

// A device reset with endpoints open, and a halt cleared on an endpoint with
// streams.
static void reset_open(void) {
    const struct emu_xhci_dev_ep eps[] = {
        { 0x81, TENDRIL_ENDPOINT_XFER_BULK, 1024, 0, 0, 4, 0, SIZE_MAX, 10, 0, 0 },
        { 0x02, TENDRIL_ENDPOINT_XFER_BULK, 1024, 0, 0, 4, 0, 0, 0, 0, 0 }
    };
    struct tendril_device *dev = dev_setup(TENDRIL_SPEED_SUPER, eps, 2);
    if (dev != NULL) {
        struct tendril_endpoint *in = dev_ep(dev, 0x81);
        struct op op = { false, 0 };
        size_t n = 2;
        int st = tendril_endpoint_alloc_streams(&in, 1, &n, op_done, &op);
        CHECK(finish(&op, st) == TENDRIL_OK);
        CHECK(clear_halt(in) == TENDRIL_OK);
        // The streams go with the reset, and are given back after it.
        op.done = false;
        CHECK(finish(&op, tendril_device_reset(dev, op_done, &op)) == TENDRIL_OK);
        uint8_t buf[64];
        struct tendril_transfer xfer;
        prepare(&xfer, in, buf, sizeof(buf));
        xfer.stream = 2;
        CHECK(run_xfer(&xfer) == TENDRIL_OK && xfer.actual == 10);
    }
    done(0);
}

// A stream transfer while the streams are still being set up.
static void streams_window(void) {
    const struct emu_xhci_dev_ep eps[] = {
        { 0x81, TENDRIL_ENDPOINT_XFER_BULK, 1024, 0, 0, 4, 0, SIZE_MAX, 10, 0, 0 },
        { 0x02, TENDRIL_ENDPOINT_XFER_BULK, 1024, 0, 0, 0, 0, 0, 0, 0, 0 }
    };
    struct tendril_device *dev = dev_setup(TENDRIL_SPEED_SUPER, eps, 2);
    if (dev != NULL) {
        struct tendril_endpoint *in = dev_ep(dev, 0x81);
        struct tendril_endpoint *out = dev_ep(dev, 0x02);
        struct emu_xhci_cmd_fault *f = emu_xhci_cmd_fail(
            &emu, EMU_XHCI_CONFIGURE_ENDPOINT, 0, EMU_XHCI_RUN
        );
        f->delay = 20 * 1000000;
        struct op clear = { false, 0 };
        CHECK(tendril_endpoint_clear_halt(out, op_done, &clear) == TENDRIL_OK);
        emu_xhci_run(&emu, 5);
        struct op op = { false, 0 };
        size_t n = 4;
        CHECK(tendril_endpoint_alloc_streams(&in, 1, &n, op_done, &op) == TENDRIL_OK);
        uint8_t buf[64];
        struct tendril_transfer xfer;
        prepare(&xfer, in, buf, sizeof(buf));
        xfer.stream = 3;
        CHECK(tendril_transfer_submit(&xfer) == TENDRIL_ERR_INVALID);
        CHECK(finish(&op, TENDRIL_OK) == TENDRIL_OK && finish(&clear, TENDRIL_OK) == TENDRIL_OK);
        CHECK(run_xfer(&xfer) == TENDRIL_OK);
    }
    done(0);
}

// A hub with a transaction translator a port, and its devices.
static uint8_t mtt_config[41];
static const uint8_t *mtt_configs[1];

static void hub_multi_tt(void) {
    emu_xhci_init(&emu, 2, 2);
    if (add()) {
        model_hub_init(&hub, 4, TENDRIL_SPEED_HIGH);
        hub.device_desc[6] = 2;
        static const uint8_t config[] = {
            9, TENDRIL_DT_CONFIGURATION, 41, 0, 1, 1, 0, 0xe0, 0,
            9, TENDRIL_DT_INTERFACE, 0, 0, 1, TENDRIL_CLASS_HUB, 0, 1, 0,
            7, TENDRIL_DT_ENDPOINT, 0x81, TENDRIL_ENDPOINT_XFER_INT, 2, 0, 12,
            9, TENDRIL_DT_INTERFACE, 0, 1, 1, TENDRIL_CLASS_HUB, 0, 2, 0,
            7, TENDRIL_DT_ENDPOINT, 0x81, TENDRIL_ENDPOINT_XFER_INT, 2, 0, 12
        };
        memcpy(mtt_config, config, sizeof(config));
        mtt_configs[0] = mtt_config;
        hub.device.configs = mtt_configs;
        model_loop_init(&leaf[0], TENDRIL_SPEED_FULL);
        model_hub_plug(&hub, 1, &leaf[0].device);
        struct tendril_device *h = plug(1, &hub.device);
        struct tendril_device *d = h == NULL ? NULL : tendril_device_child(h, 1);
        CHECK(d != NULL && tendril_device_active_config(d) != NULL);
        CHECK(hub.device.alts[0] == 1);
    }
    done(0);
}

// An interrupt OUT endpoint.
static void interrupt_out(void) {
    const struct emu_xhci_dev_ep eps[] = {
        { 0x04, TENDRIL_ENDPOINT_XFER_INT, 64, 4, 0, 0, 0, 0, 0, 0, 0 }
    };
    struct tendril_device *dev = dev_setup(TENDRIL_SPEED_HIGH, eps, 1);
    if (dev != NULL) {
        uint8_t buf[64];
        fill(buf, sizeof(buf), 3);
        CHECK(bulk(dev_ep(dev, 0x04), buf, sizeof(buf), 0, NULL) == TENDRIL_OK);
        CHECK(dev_model.eps[0].taken == sizeof(buf));
    }
    done(0);
}

// A TD stopped after its first TRB, the transfer behind it cancelled: the TD
// goes on from where it stopped.
static void stop_mid_td(void) {
    // The TDs' TRBs fall where the buffer's host address puts its 64 KiB
    // boundaries.
    glue_iommu(GLUE_IOMMU_OFF);
    struct tendril_interface *intf = loop_setup(TENDRIL_SPEED_HIGH);
    if (intf != NULL) {
        struct tendril_endpoint *out = find_ep(intf, TENDRIL_ENDPOINT_XFER_BULK, TENDRIL_DIR_OUT);
        struct tendril_endpoint *in = find_ep(intf, TENDRIL_ENDPOINT_XFER_BULK, TENDRIL_DIR_IN);
        static uint8_t far[3 * 65536];
        uintptr_t base = ((uintptr_t)far + 65535) & ~(uintptr_t)65535;
        static uint8_t buf[512];
        struct tendril_transfer xfers[2];
        prepare(&xfers[0], in, (uint8_t *)(base + 65536 - 512), 1024);
        prepare(&xfers[1], in, buf, sizeof(buf));
        for (size_t i = 0; i < 2; i++) {
            CHECK(tendril_transfer_submit(&xfers[i]) == TENDRIL_OK);
        }
        emu_xhci_run(&emu, 5);
        emu.stop_mid_td = true;
        tendril_transfer_cancel(&xfers[1]);
        CHECK(emu_xhci_run_until(&emu, xfer_done, &xfers[1], 1000));
        emu.stop_mid_td = false;
        uint8_t data[300];
        fill(data, sizeof(data), 5);
        CHECK(bulk(out, data, sizeof(data), 0, NULL) == TENDRIL_OK);
        CHECK(emu_xhci_run_until(&emu, xfer_done, &xfers[0], 1000));
        CHECK(xfers[0].status == TENDRIL_OK);
    }
    done(0);
}

// A stop that leaves no dequeue pointer for the driver to read.
static void stop_bad_deq(void) {
    struct tendril_interface *intf = loop_setup(TENDRIL_SPEED_HIGH);
    if (intf != NULL) {
        struct tendril_endpoint *in = find_ep(intf, TENDRIL_ENDPOINT_XFER_BULK, TENDRIL_DIR_IN);
        uint8_t buf[512];
        struct tendril_transfer xfer;
        prepare(&xfer, in, buf, sizeof(buf));
        xfer.timeout_ms = 20;
        emu.stop_bad_deq = true;
        CHECK(run_xfer(&xfer) == TENDRIL_ERR_TIMEOUT);
        emu.stop_bad_deq = false;
    }
    done(0);
}

// A transaction error that comes while the endpoint is reset for a halt is not
// retried.
static void no_retry_in_recovery(void) {
    struct tendril_interface *intf = loop_setup(TENDRIL_SPEED_HIGH);
    if (intf != NULL) {
        struct tendril_endpoint *in = find_ep(intf, TENDRIL_ENDPOINT_XFER_BULK, TENDRIL_DIR_IN);
        uint8_t slot = emu_xhci_slot(&emu, &loop.device);
        uint32_t ev = (uint32_t)EMU_XHCI_TRANSFER_EVENT << 10 | (uint32_t)3 << 16
                    | (uint32_t)slot << 24;
        static alignas(512) uint8_t buf[512];
        struct tendril_transfer xfer;
        prepare(&xfer, in, buf, sizeof(buf));
        CHECK(tendril_transfer_submit(&xfer) == TENDRIL_OK);
        emu_xhci_run(&emu, 5);
        uint64_t trb = emu.slots[slot].eps[3].ring.deq;
        emu_xhci_cmd_fail(&emu, EMU_XHCI_RESET_ENDPOINT, 0, EMU_XHCI_RUN)->delay = 20 * 1000000;
        emu_xhci_post(&emu, 0, (uint32_t)EMU_XHCI_CC_STALL << 24, ev);
        emu_xhci_post(&emu, trb, (uint32_t)EMU_XHCI_CC_TRANSACTION << 24, ev);
        CHECK(emu_xhci_run_until(&emu, xfer_done, &xfer, 1000));
        CHECK(xfer.status == TENDRIL_ERR_IO && emu.tsp_resets == 0);
    }
    done(0);
}

// A clear of the halt that waits for the Stop Endpoint of a cancellation, the
// transfer cancelled having ended meanwhile.
static void reset_waits_stop(void) {
    struct tendril_interface *intf = loop_setup(TENDRIL_SPEED_HIGH);
    if (intf != NULL) {
        struct tendril_endpoint *in = find_ep(intf, TENDRIL_ENDPOINT_XFER_BULK, TENDRIL_DIR_IN);
        uint8_t slot = emu_xhci_slot(&emu, &loop.device);
        uint32_t ev = (uint32_t)EMU_XHCI_TRANSFER_EVENT << 10 | (uint32_t)3 << 16
                    | (uint32_t)slot << 24;
        static alignas(512) uint8_t buf[512];
        struct tendril_transfer xfer;
        prepare(&xfer, in, buf, sizeof(buf));
        CHECK(tendril_transfer_submit(&xfer) == TENDRIL_OK);
        emu_xhci_run(&emu, 5);
        uint64_t trb = emu.slots[slot].eps[3].ring.deq;
        emu_xhci_cmd_fail(&emu, EMU_XHCI_STOP_ENDPOINT, 0, EMU_XHCI_RUN)->delay = 50 * 1000000;
        tendril_transfer_cancel(&xfer);
        emu_xhci_post(&emu, trb, (uint32_t)EMU_XHCI_CC_SUCCESS << 24, ev);
        CHECK(emu_xhci_run_until(&emu, xfer_done, &xfer, 10) && xfer.status == TENDRIL_OK);
        size_t configures = emu.commands[EMU_XHCI_CONFIGURE_ENDPOINT];
        CHECK(clear_halt(in) == TENDRIL_OK);
        CHECK(emu.commands[EMU_XHCI_CONFIGURE_ENDPOINT] == configures + 1);
    }
    done(0);
}

// Transfer events for a transfer queued while the endpoint stops or recovers,
// which the recovery takes care of once it is over.
static void events_in_recovery(void) {
    struct tendril_interface *intf = loop_setup(TENDRIL_SPEED_HIGH);
    if (intf != NULL) {
        struct tendril_endpoint *in = find_ep(intf, TENDRIL_ENDPOINT_XFER_BULK, TENDRIL_DIR_IN);
        uint8_t slot = emu_xhci_slot(&emu, &loop.device);
        uint32_t ev = (uint32_t)EMU_XHCI_TRANSFER_EVENT << 10 | (uint32_t)3 << 16
                    | (uint32_t)slot << 24;
        uint32_t stalled = (uint32_t)EMU_XHCI_CC_STALL << 24;
        uint32_t overrun = (uint32_t)EMU_XHCI_CC_DATA_BUFFER << 24;
        // Each in one TRB, as none crosses a 64 KiB boundary.
        static alignas(512) uint8_t buf[3][512];
        static struct tendril_transfer xfers[3];
        // Stopping.
        prepare(&xfers[0], in, buf[0], 512);
        CHECK(tendril_transfer_submit(&xfers[0]) == TENDRIL_OK);
        emu_xhci_run(&emu, 5);
        uint64_t trb = emu.slots[slot].eps[3].ring.deq;
        emu_xhci_cmd_fail(&emu, EMU_XHCI_STOP_ENDPOINT, 0, EMU_XHCI_RUN)->delay = 20 * 1000000;
        emu_xhci_cmd_fail(&emu, EMU_XHCI_SET_TR_DEQUEUE, 0, EMU_XHCI_RUN)->delay = 40 * 1000000;
        tendril_transfer_cancel(&xfers[0]);
        emu_xhci_run(&emu, 5);
        emu_xhci_post(&emu, trb, overrun, ev);
        // Recovering: a transfer queued behind, and events for it.
        emu_xhci_run(&emu, 30);
        prepare(&xfers[1], in, buf[1], 512);
        CHECK(tendril_transfer_submit(&xfers[1]) == TENDRIL_OK);
        emu_xhci_post(&emu, 0, stalled, ev);
        emu_xhci_post(&emu, trb + 16, overrun, ev);
        emu_xhci_post(&emu, trb + 16, stalled, ev);
        CHECK(emu_xhci_run_until(&emu, xfer_done, &xfers[1], 1000));
        CHECK(xfers[0].status == TENDRIL_ERR_OVERRUN);
        CHECK(xfers[1].status == TENDRIL_ERR_STALL);
        CHECK(clear_halt(in) == TENDRIL_OK);
        // A transfer submitted while the endpoint stops waits for it.
        prepare(&xfers[0], in, buf[0], 512);
        CHECK(tendril_transfer_submit(&xfers[0]) == TENDRIL_OK);
        emu_xhci_run(&emu, 5);
        emu_xhci_cmd_fail(&emu, EMU_XHCI_STOP_ENDPOINT, 0, EMU_XHCI_RUN)->delay = 20 * 1000000;
        tendril_transfer_cancel(&xfers[0]);
        prepare(&xfers[2], in, buf[2], 512);
        CHECK(tendril_transfer_submit(&xfers[2]) == TENDRIL_OK);
        CHECK(emu_xhci_run_until(&emu, xfer_done, &xfers[0], 1000));
        uint8_t data[] = { 8, 7, 6, 5, 4, 3, 2, 1 };
        struct tendril_endpoint *out = find_ep(intf, TENDRIL_ENDPOINT_XFER_BULK, TENDRIL_DIR_OUT);
        CHECK(bulk(out, data, 8, 0, NULL) == TENDRIL_OK);
        CHECK(emu_xhci_run_until(&emu, xfer_done, &xfers[2], 1000));
        CHECK(xfers[0].status == TENDRIL_ERR_CANCELLED && xfers[2].status == TENDRIL_OK);
    }
    done(0);
}

// A cancelled TD of one TRB in the last slot before the Link TRB.
static void cancel_last_slot(void) {
    const struct emu_xhci_dev_ep eps[] = {
        { 0x81, TENDRIL_ENDPOINT_XFER_BULK, 512, 0, 0, 0, 0, SIZE_MAX, 1, 0, 0 }
    };
    struct tendril_device *dev = dev_setup(TENDRIL_SPEED_HIGH, eps, 1);
    if (dev != NULL) {
        struct tendril_endpoint *in = dev_ep(dev, 0x81);
        emu.xfer_hold = true;
        for (size_t i = 0; i < 1021; i++) {
            prepare(&fills[i], in, &fill_buf[i], 1);
            CHECK(tendril_transfer_submit(&fills[i]) == TENDRIL_OK);
        }
        emu.xfer_hold = false;
        for (size_t i = 0; i < 1021; i++) {
            CHECK(emu_xhci_run_until(&emu, xfer_done, &fills[i], 2000));
        }
        dev_model.eps[0].ready = 0;
        struct tendril_transfer xfers[3];
        for (size_t i = 0; i < 3; i++) {
            prepare(&xfers[i], in, &fill_buf[i], 1);
            CHECK(tendril_transfer_submit(&xfers[i]) == TENDRIL_OK);
        }
        emu_xhci_run(&emu, 5);
        tendril_transfer_cancel(&xfers[1]);
        CHECK(emu_xhci_run_until(&emu, xfer_done, &xfers[1], 1000));
        dev_model.eps[0].ready = 2;
        CHECK(emu_xhci_run_until(&emu, xfer_done, &xfers[2], 1000));
        CHECK(xfers[0].status == TENDRIL_OK && xfers[2].status == TENDRIL_OK);
    }
    done(0);
}

static const struct check_case cases[] = {
    { "bulk_high", bulk_high },
    { "bulk_full", bulk_full },
    { "bulk_super", bulk_super },
    { "bulk_segments", bulk_segments },
    { "bulk_link", bulk_link },
    { "bulk_096", bulk_096 },
    { "interrupt_low", interrupt_low },
    { "interrupt_high", interrupt_high },
    { "control", control },
    { "stall", stall },
    { "xfer_errors", xfer_errors },
    { "soft_retry", soft_retry },
    { "cancel", cancel },
    { "stop_codes", stop_codes },
    { "reset_waits", reset_waits },
    { "iso_full", iso_full },
    { "iso_missed", iso_missed },
    { "iso_cancel", iso_cancel },
    { "iso_dry_busy", iso_dry_busy },
    { "iso_missed_cancelled", iso_missed_cancelled },
    { "iso_cancel_noop", iso_cancel_noop },
    { "iso_high", iso_high },
    { "iso_super", iso_super },
    { "iso_ring", iso_ring },
    { "streams", streams },
    { "streams_limits", streams_limits },
    { "streams_twice", streams_twice },
    { "streams_quirk", streams_quirk },
    { "streams_pending", streams_pending },
    { "streams_busy", streams_busy },
    { "hub_high", hub_high },
    { "hub_super", hub_super },
    { "control_step", control_step },
    { "iso_split", iso_split },
    { "cancel_first", cancel_first },
    { "cancel_in_recovery", cancel_in_recovery },
    { "halt_while_stopping", halt_while_stopping },
    { "rings_full", rings_full },
    { "too_large", too_large },
    { "cancel_across_link", cancel_across_link },
    { "reset_open", reset_open },
    { "streams_window", streams_window },
    { "hub_multi_tt", hub_multi_tt },
    { "interrupt_out", interrupt_out },
    { "stop_mid_td", stop_mid_td },
    { "stop_bad_deq", stop_bad_deq },
    { "events_in_recovery", events_in_recovery },
    { "no_retry_in_recovery", no_retry_in_recovery },
    { "reset_waits_stop", reset_waits_stop },
    { "cancel_last_slot", cancel_last_slot }
};

int main(int argc, char **argv) {
    size_t count = sizeof(cases) / sizeof(struct check_case);
    return check_main_iommu(argc, argv, cases, count, IOMMU);
}
