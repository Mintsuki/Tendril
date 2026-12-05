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

// The UHCI driver's transfers over an emulated controller: control, bulk,
// interrupt, and isochronous, their errors, short packets, data toggles,
// halts, cancellations, bounce buffers, and allocations failing.

// For mmap()'s MAP_ANONYMOUS and MAP_32BIT.
#define _GNU_SOURCE

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <tendril/glue.h>
#include <tendril/spec.h>
#include <tendril/tendril.h>
#include <host/check.h>
#include <host/emu_uhci.h>
#include <host/glue.h>
#include <host/model.h>
#include <host/model_loop.h>

#include "../../src/core.h"

// The bus addresses the glue gives each case (see glue_iommu()).
#define IOMMU GLUE_IOMMU_LOW

// An operation that never finished.
#define NEVER (-1)

#define PACKETS 64
#define LOW_SIZE 0x20000

struct op {
    bool done;
    int status;
};

// A device whose descriptors a test builds, with endpoints that give and take
// whatever they are asked to.
#define GADGET_CONFIG 512

struct gadget {
    struct model_device device;
    uint8_t device_desc[18];
    uint8_t config[GADGET_CONFIG];
    const uint8_t *configs[1];
    size_t size;
    size_t interface_at;
    // IN endpoints, by number: the bytes each packet gives, and the packets
    // left to give, SIZE_MAX for no end. OUT endpoints: what they took.
    size_t in_size[16];
    size_t in_left[16];
    size_t out_bytes[16];
    size_t out_packets[16];
};

struct iso {
    struct tendril_transfer xfer;
    struct tendril_iso_packet packets[PACKETS];
};

static struct emu_uhci emu;
static struct model_loop loop;
static struct gadget gadget;
// Memory below 4 GiB, which transfers reach without a bounce buffer.
static uint8_t *low;

static int gadget_control(
    struct model_device *model,
    const struct model_setup *setup,
    uint8_t *data,
    size_t length,
    size_t *actual
) {
    (void)model;
    (void)setup;
    (void)data;
    (void)length;
    (void)actual;
    return TENDRIL_ERR_STALL;
}

static int gadget_transfer(
    struct model_device *model,
    uint8_t address,
    uint16_t stream,
    uint8_t *data,
    size_t length,
    size_t *actual
) {
    struct gadget *g = model->ctx;
    size_t n = address & 0x0f;
    (void)stream;
    if ((address & 0x80) == 0) {
        g->out_bytes[n] += length;
        g->out_packets[n]++;
        *actual = length;
        return TENDRIL_OK;
    }
    if (g->in_left[n] == 0) {
        return MODEL_PENDING;
    }
    if (g->in_left[n] != SIZE_MAX) {
        g->in_left[n]--;
    }
    size_t give = g->in_size[n] < length ? g->in_size[n] : length;
    for (size_t i = 0; i < give; i++) {
        data[i] = (uint8_t)(n + i);
    }
    *actual = give;
    return TENDRIL_OK;
}

static const struct model_ops gadget_ops = { gadget_control, gadget_transfer, NULL };

static void gadget_init(struct gadget *g, int speed) {
    memset(g, 0, sizeof(struct gadget));
    const uint8_t device[] = {
        18, TENDRIL_DT_DEVICE, 0x10, 0x01, 0, 0, 0, speed == TENDRIL_SPEED_LOW ? 8 : 64,
        0x34, 0x12, 0x00, 0x02, 0x00, 0x01, 0, 0, 0, 1
    };
    const uint8_t config[] = {
        9, TENDRIL_DT_CONFIGURATION, 9, 0, 0, 1, 0, 0x80, 50
    };
    memcpy(g->device_desc, device, sizeof(device));
    memcpy(g->config, config, sizeof(config));
    g->size = sizeof(config);
    g->configs[0] = g->config;
    g->device.ops = &gadget_ops;
    g->device.ctx = g;
    g->device.speed = speed;
    g->device.device = g->device_desc;
    g->device.configs = g->configs;
    g->device.num_configs = 1;
}

static void gadget_put(struct gadget *g, const uint8_t *desc, size_t size) {
    memcpy(g->config + g->size, desc, size);
    g->size += size;
    g->config[2] = (uint8_t)g->size;
    g->config[3] = (uint8_t)(g->size >> 8);
}

static void gadget_interface(struct gadget *g, uint8_t number, uint8_t alt) {
    const uint8_t desc[] = {
        9, TENDRIL_DT_INTERFACE, number, alt, 0, TENDRIL_CLASS_VENDOR, 0, 0, 0
    };
    g->interface_at = g->size;
    if (alt == 0) {
        g->config[4]++;
    }
    gadget_put(g, desc, sizeof(desc));
}

static void gadget_endpoint(
    struct gadget *g,
    uint8_t address,
    uint8_t type,
    uint16_t size,
    uint8_t interval
) {
    const uint8_t desc[] = {
        7, TENDRIL_DT_ENDPOINT, address, type, (uint8_t)size, (uint8_t)(size >> 8), interval
    };
    g->config[g->interface_at + 4]++;
    gadget_put(g, desc, sizeof(desc));
}

// Helpers

static void op_done(void *ctx, int status) {
    struct op *op = ctx;
    op->done = true;
    op->status = status;
}

static bool op_finished(void *ctx) {
    const struct op *op = ctx;
    return op->done;
}

static int finish(struct op *op, int st) {
    if (st != TENDRIL_OK) {
        return st;
    }
    if (!emu_uhci_run_until(&emu, op_finished, op, 10000)) {
        return NEVER;
    }
    return op->status;
}

static void setup(void) {
    emu_uhci_init(&emu, 2);
    model_loop_init(&loop, TENDRIL_SPEED_FULL);
    if (low == NULL) {
        int flags = MAP_PRIVATE | MAP_ANONYMOUS | MAP_32BIT;
        void *p = mmap(NULL, LOW_SIZE, PROT_READ | PROT_WRITE, flags, -1, 0);
        if (p == MAP_FAILED) {
            fprintf(stderr, "no memory below 4 GiB\n");
            abort();
        }
        low = p;
    }
    glue_map_split(0);
}

static bool settle(void) {
    emu_uhci_run(&emu, 150);
    return emu_uhci_settle(&emu, 5000);
}

static bool plug(uint8_t port, struct model_device *model) {
    emu_uhci_plug(&emu, port, model);
    return settle();
}

static bool start(struct model_device *model) {
    return CHECK(emu_uhci_add(&emu) == TENDRIL_OK) && CHECK(plug(1, model));
}

static void stop(void) {
    CHECK(emu.toggle_errors == 0);
    CHECK(emu.protocol_errors == 0);
    CHECK(emu.bad_accesses == 0);
    emu_uhci_remove(&emu);
    glue_map_split(0);
}

static struct tendril_device *device(uint8_t port) {
    return tendril_hc_port_device(emu.hc, port);
}

static struct tendril_interface *interface(uint8_t port, uint8_t number, uint8_t alt) {
    struct tendril_device *dev = device(port);
    struct tendril_interface *intf = NULL;
    if (dev != NULL) {
        intf = tendril_device_find_interface(dev, number);
    }
    if (!CHECK(intf != NULL)) {
        return NULL;
    }
    if (alt != 0) {
        struct op op = { false, 0 };
        if (!CHECK(finish(&op, tendril_interface_set_alt(intf, alt, op_done, &op)) == 0)) {
            return NULL;
        }
    }
    return intf;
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

static bool xfer_finished(void *ctx) {
    return tendril_transfer_done(ctx);
}

static int submit(
    struct tendril_transfer *xfer,
    struct tendril_endpoint *ep,
    void *buf,
    size_t length,
    uint32_t flags
) {
    tendril_transfer_init(xfer, ep);
    xfer->buffer = buf;
    xfer->length = length;
    xfer->flags = flags;
    return tendril_transfer_submit(xfer);
}

static int wait_xfer(struct tendril_transfer *xfer) {
    if (!emu_uhci_run_until(&emu, xfer_finished, xfer, 5000)) {
        return NEVER;
    }
    return xfer->status;
}

static int run(struct tendril_endpoint *ep, void *buf, size_t length, uint32_t flags) {
    struct tendril_transfer xfer;
    int st = submit(&xfer, ep, buf, length, flags);
    return st != TENDRIL_OK ? st : wait_xfer(&xfer);
}

static int control(
    struct tendril_transfer *xfer,
    uint8_t port,
    uint8_t request_type,
    uint8_t request,
    uint16_t value,
    void *buf,
    uint16_t length
) {
    tendril_transfer_init(xfer, tendril_device_ep0(device(port)));
    xfer->setup.request_type = request_type;
    xfer->setup.request = request;
    xfer->setup.value = tendril_le16(value);
    xfer->setup.length = tendril_le16(length);
    xfer->buffer = buf;
    xfer->length = length;
    xfer->timeout_ms = 1000;
    int st = tendril_transfer_submit(xfer);
    return st != TENDRIL_OK ? st : wait_xfer(xfer);
}

static void fault(int kind, int number, uint8_t pid, size_t skip, size_t count) {
    struct emu_uhci_fault f = { kind, EMU_UHCI_ANY, number, pid, skip, count, 0 };
    emu_uhci_fault(&emu, &f);
}

// Moves the clock into the next frame and runs it, without polling.
static void next_frame(void) {
    emu_uhci_sync(&emu);
    glue_set_now(emu.frame_start + 10000);
    emu_uhci_sync(&emu);
}

static void fill(uint8_t *buf, size_t size, uint8_t seed) {
    for (size_t i = 0; i < size; i++) {
        buf[i] = (uint8_t)(seed + i * 7);
    }
}

static bool filled(const uint8_t *buf, size_t size, uint8_t seed) {
    for (size_t i = 0; i < size; i++) {
        if (buf[i] != (uint8_t)(seed + i * 7)) {
            return false;
        }
    }
    return true;
}

static uint8_t sent[2048];
static uint8_t got[4096];

// The loop device's bulk IN, bulk OUT, and interrupt IN endpoints.
static struct tendril_endpoint *bulk_in;
static struct tendril_endpoint *bulk_out;
static struct tendril_endpoint *intr_in;

static bool start_loop(void) {
    setup();
    fill(sent, sizeof(sent), 1);
    if (!start(&loop.device)) {
        return false;
    }
    struct tendril_interface *intf = interface(1, 0, 1);
    bulk_in = endpoint(intf, 0x81);
    bulk_out = endpoint(intf, 0x02);
    intr_in = endpoint(intf, 0x83);
    return intf != NULL;
}

static int clear_halt(struct tendril_endpoint *ep) {
    struct op op = { false, 0 };
    return finish(&op, tendril_endpoint_clear_halt(ep, op_done, &op));
}

// Control transfers

static void control_transfers(void) {
    static struct model_loop slow;
    setup();
    model_loop_init(&slow, TENDRIL_SPEED_LOW);
    if (start(&loop.device) && CHECK(plug(2, &slow.device))) {
        struct tendril_transfer xfer;
        uint8_t buf[256];
        uint8_t standard = TENDRIL_DIR_IN | TENDRIL_TYPE_STANDARD | TENDRIL_RECIP_DEVICE;
        uint8_t vendor_out = TENDRIL_DIR_OUT | TENDRIL_TYPE_VENDOR | TENDRIL_RECIP_DEVICE;
        uint8_t vendor_in = TENDRIL_DIR_IN | TENDRIL_TYPE_VENDOR | TENDRIL_RECIP_DEVICE;
        uint16_t config = TENDRIL_DT_CONFIGURATION << 8;
        // Answered short, in one packet, and whole in six low-speed ones.
        int st = control(&xfer, 1, standard, TENDRIL_REQ_GET_DESCRIPTOR, config, buf, 255);
        CHECK(st == TENDRIL_OK && xfer.actual == 48 && memcmp(buf, loop.config1, 48) == 0);
        st = control(&xfer, 2, standard, TENDRIL_REQ_GET_DESCRIPTOR, config, buf, 48);
        CHECK(st == TENDRIL_OK && xfer.actual == 48 && memcmp(buf, slow.config1, 48) == 0);
        // Written, then read back: a whole packet, and several of low speed.
        fill(buf, 64, 3);
        st = control(&xfer, 1, vendor_out, MODEL_LOOP_STORE, 0, buf, 64);
        CHECK(st == TENDRIL_OK && xfer.actual == 64);
        memset(buf, 0, 64);
        st = control(&xfer, 1, vendor_in, MODEL_LOOP_STORE, 0, buf, 64);
        CHECK(st == TENDRIL_OK && xfer.actual == 64 && filled(buf, 64, 3));
        fill(buf, 40, 9);
        CHECK(control(&xfer, 2, vendor_out, MODEL_LOOP_STORE, 0, buf, 40) == TENDRIL_OK);
        memset(buf, 0, 40);
        st = control(&xfer, 2, vendor_in, MODEL_LOOP_STORE, 0, buf, 40);
        CHECK(st == TENDRIL_OK && xfer.actual == 40 && filled(buf, 40, 9));
        // Refused, with no data stage and with one.
        CHECK(control(&xfer, 1, vendor_out, 0x55, 0, NULL, 0) == TENDRIL_ERR_STALL);
        CHECK(control(&xfer, 1, vendor_in, 0x55, 0, buf, 8) == TENDRIL_ERR_STALL);
        CHECK(control(&xfer, 2, vendor_in, 0x55, 0, buf, 8) == TENDRIL_ERR_STALL);
        // Never answered.
        tendril_transfer_init(&xfer, tendril_device_ep0(device(1)));
        xfer.setup.request_type = vendor_in;
        xfer.setup.request = MODEL_LOOP_NEVER;
        xfer.setup.length = tendril_le16(8);
        xfer.buffer = buf;
        xfer.length = 8;
        xfer.timeout_ms = 100;
        CHECK(tendril_transfer_submit(&xfer) == TENDRIL_OK);
        CHECK(wait_xfer(&xfer) == TENDRIL_ERR_TIMEOUT);
        xfer.setup.request_type = vendor_out;
        xfer.setup.length = 0;
        xfer.length = 0;
        CHECK(tendril_transfer_submit(&xfer) == TENDRIL_OK);
        CHECK(wait_xfer(&xfer) == TENDRIL_ERR_TIMEOUT);
        st = control(&xfer, 1, standard, TENDRIL_REQ_GET_DESCRIPTOR, 0x0100, buf, 18);
        CHECK(st == TENDRIL_OK && xfer.actual == 18);
    }
    stop();
}

// Bulk and interrupt transfers

static void bulk_transfers(void) {
    if (start_loop()) {
        struct tendril_transfer xfer;
        CHECK(run(bulk_out, sent, 1500, 0) == TENDRIL_OK);
        CHECK(submit(&xfer, bulk_in, got, 2048, 0) == TENDRIL_OK);
        CHECK(wait_xfer(&xfer) == TENDRIL_OK && xfer.actual == 1500);
        CHECK(memcmp(got, sent, 1500) == 0);
        // A multiple of the packet size ended by a packet of no data, then
        // read back whole.
        size_t tokens = emu.out_tokens[2];
        CHECK(run(bulk_out, sent, 128, TENDRIL_XFER_ZERO_PACKET) == TENDRIL_OK);
        CHECK(emu.out_tokens[2] == tokens + 3);
        CHECK(submit(&xfer, bulk_in, got, 128, 0) == TENDRIL_OK);
        CHECK(wait_xfer(&xfer) == TENDRIL_OK && xfer.actual == 128);
        // Not a multiple: no packet of no data.
        tokens = emu.out_tokens[2];
        CHECK(run(bulk_out, sent, 10, TENDRIL_XFER_ZERO_PACKET) == TENDRIL_OK);
        CHECK(emu.out_tokens[2] == tokens + 1);
        CHECK(run(bulk_in, got, 64, 0) == TENDRIL_OK && memcmp(got, sent, 10) == 0);
        // Nothing at all, in one packet.
        tokens = emu.out_tokens[2];
        CHECK(run(bulk_out, NULL, 0, TENDRIL_XFER_ZERO_PACKET) == TENDRIL_OK);
        CHECK(emu.out_tokens[2] == tokens + 1 && loop.fifo_size == 0);
        // Short where that is not allowed.
        CHECK(run(bulk_out, sent, 10, 0) == TENDRIL_OK);
        CHECK(run(bulk_in, got, 64, TENDRIL_XFER_SHORT_NOT_OK) == TENDRIL_ERR_SHORT);
        // Queued back to back.
        struct tendril_transfer reads[3];
        for (size_t i = 0; i < 3; i++) {
            CHECK(submit(&reads[i], bulk_in, got + 64 * i, 64, 0) == TENDRIL_OK);
        }
        emu_uhci_run(&emu, 20);
        CHECK(!tendril_transfer_done(&reads[0]) && emu.naks != 0);
        CHECK(run(bulk_out, sent, 192, 0) == TENDRIL_OK);
        for (size_t i = 0; i < 3; i++) {
            CHECK(wait_xfer(&reads[i]) == TENDRIL_OK && reads[i].actual == 64);
        }
        CHECK(memcmp(got, sent, 192) == 0);
        // A packet bigger than the transfer asks for is babble, which halts
        // the endpoint until the halt is cleared.
        CHECK(run(bulk_out, sent, 64, 0) == TENDRIL_OK);
        CHECK(run(bulk_in, got, 10, 0) == TENDRIL_ERR_BABBLE);
        CHECK(run(bulk_in, got, 64, 0) == TENDRIL_ERR_HALTED);
        CHECK(clear_halt(bulk_in) == TENDRIL_OK);
        CHECK(run(bulk_out, sent + 7, 64, 0) == TENDRIL_OK);
        CHECK(run(bulk_in, got, 64, 0) == TENDRIL_OK && memcmp(got, sent + 7, 64) == 0);
        // The interrupt endpoint, polled every frame.
        loop.interrupts_left = 3;
        for (size_t i = 0; i < 3; i++) {
            CHECK(submit(&xfer, intr_in, got, 8, 0) == TENDRIL_OK);
            CHECK(wait_xfer(&xfer) == TENDRIL_OK && xfer.actual == 8 && got[0] == i + 1);
        }
    }
    stop();
}

static void short_reads(void) {
    if (start_loop()) {
        // A short packet ends a transfer of several, and the one queued behind
        // it goes on, with the toggle the short one left.
        struct tendril_transfer a;
        struct tendril_transfer b;
        for (size_t n = 20; n <= 100; n += 80) {
            CHECK(submit(&a, bulk_in, got, 256, 0) == TENDRIL_OK);
            CHECK(submit(&b, bulk_in, got + 256, 64, 0) == TENDRIL_OK);
            CHECK(run(bulk_out, sent, n, 0) == TENDRIL_OK);
            CHECK(wait_xfer(&a) == TENDRIL_OK && a.actual == n && memcmp(got, sent, n) == 0);
            emu_uhci_run(&emu, 10);
            CHECK(!tendril_transfer_done(&b));
            CHECK(run(bulk_out, sent + n, 64, 0) == TENDRIL_OK);
            CHECK(wait_xfer(&b) == TENDRIL_OK && b.actual == 64);
            CHECK(memcmp(got + 256, sent + n, 64) == 0);
        }
    }
    stop();
}

static void transaction_errors(void) {
    if (start_loop()) {
        struct tendril_transfer a;
        struct tendril_transfer b;
        // One timeout is tried again.
        fault(EMU_UHCI_FAULT_TIMEOUT, 2, EMU_UHCI_PID_OUT, 0, 1);
        CHECK(run(bulk_out, sent, 64, 0) == TENDRIL_OK);
        CHECK(run(bulk_in, got, 64, 0) == TENDRIL_OK && memcmp(got, sent, 64) == 0);
        // Three are not: the endpoint halts, and what is queued behind is
        // retired without having run.
        CHECK(run(bulk_out, sent + 1, 64, 0) == TENDRIL_OK);
        fault(EMU_UHCI_FAULT_TIMEOUT, 1, EMU_UHCI_PID_IN, 0, 3);
        CHECK(submit(&a, bulk_in, got, 64, 0) == TENDRIL_OK);
        CHECK(submit(&b, bulk_in, got + 64, 64, 0) == TENDRIL_OK);
        CHECK(wait_xfer(&a) == TENDRIL_ERR_IO && wait_xfer(&b) == TENDRIL_ERR_HALTED);
        CHECK(clear_halt(bulk_in) == TENDRIL_OK);
        CHECK(run(bulk_in, got, 64, 0) == TENDRIL_OK && memcmp(got, sent + 1, 64) == 0);
        // Bit stuffing errors, the same.
        fault(EMU_UHCI_FAULT_BITSTUFF, 2, EMU_UHCI_PID_OUT, 0, 3);
        CHECK(run(bulk_out, sent, 64, 0) == TENDRIL_ERR_IO);
        CHECK(clear_halt(bulk_out) == TENDRIL_OK);
        // A data buffer error does not halt the endpoint: the transfer behind
        // goes on, from the failed packet's toggle.
        fault(EMU_UHCI_FAULT_BUFFER, 2, EMU_UHCI_PID_OUT, 0, 3);
        CHECK(submit(&a, bulk_out, sent, 64, 0) == TENDRIL_OK);
        CHECK(submit(&b, bulk_out, sent + 64, 64, 0) == TENDRIL_OK);
        CHECK(wait_xfer(&a) == TENDRIL_ERR_OVERRUN && wait_xfer(&b) == TENDRIL_OK);
        CHECK(run(bulk_in, got, 64, 0) == TENDRIL_OK && memcmp(got, sent + 64, 64) == 0);
        // Babble and a STALL.
        CHECK(run(bulk_out, sent, 64, 0) == TENDRIL_OK);
        fault(EMU_UHCI_FAULT_BABBLE, 1, EMU_UHCI_PID_IN, 0, 1);
        CHECK(run(bulk_in, got, 64, 0) == TENDRIL_ERR_BABBLE);
        CHECK(clear_halt(bulk_in) == TENDRIL_OK);
        fault(EMU_UHCI_FAULT_STALL, 2, EMU_UHCI_PID_OUT, 0, 1);
        CHECK(run(bulk_out, sent, 64, 0) == TENDRIL_ERR_STALL);
        CHECK(clear_halt(bulk_out) == TENDRIL_OK);
        CHECK(run(bulk_in, got, 64, 0) == TENDRIL_OK && memcmp(got, sent, 64) == 0);
        // NAKed for a while.
        size_t naks = emu.naks;
        fault(EMU_UHCI_FAULT_NAK, 1, EMU_UHCI_PID_IN, 0, 5);
        CHECK(run(bulk_out, sent, 64, 0) == TENDRIL_OK);
        CHECK(run(bulk_in, got, 64, 0) == TENDRIL_OK && emu.naks >= naks + 5);
        // Control transfers fail alone, never halting.
        uint8_t buf[18];
        uint8_t standard = TENDRIL_DIR_IN | TENDRIL_TYPE_STANDARD | TENDRIL_RECIP_DEVICE;
        fault(EMU_UHCI_FAULT_TIMEOUT, 0, EMU_UHCI_PID_IN, 0, 3);
        int st = control(&a, 1, standard, TENDRIL_REQ_GET_DESCRIPTOR, 0x0100, buf, 18);
        CHECK(st == TENDRIL_ERR_IO);
        fault(EMU_UHCI_FAULT_STALL, 0, EMU_UHCI_PID_SETUP, 0, 1);
        st = control(&a, 1, standard, TENDRIL_REQ_GET_DESCRIPTOR, 0x0100, buf, 18);
        CHECK(st == TENDRIL_ERR_STALL);
        st = control(&a, 1, standard, TENDRIL_REQ_GET_DESCRIPTOR, 0x0100, buf, 18);
        CHECK(st == TENDRIL_OK && a.actual == 18);
        // The interrupt endpoint halts too.
        loop.interrupts_left = 1;
        fault(EMU_UHCI_FAULT_STALL, 3, EMU_UHCI_PID_IN, 0, 1);
        CHECK(run(intr_in, got, 8, 0) == TENDRIL_ERR_STALL);
        CHECK(clear_halt(intr_in) == TENDRIL_OK);
        CHECK(run(intr_in, got, 8, 0) == TENDRIL_OK);
    }
    stop();
}

// A controller writing an ActLen past the TD's length: the transfer is not to
// be taken as having moved more than it asked for.
static void actual_length(void) {
    if (start_loop()) {
        struct emu_uhci_fault f = {
            EMU_UHCI_FAULT_ACTLEN, EMU_UHCI_ANY, 1, EMU_UHCI_PID_IN, 0, 1, 0x3ff
        };
        emu_uhci_fault(&emu, &f);
        CHECK(run(bulk_out, sent, 64, 0) == TENDRIL_OK);
        struct tendril_transfer xfer;
        CHECK(submit(&xfer, bulk_in, low, 64, 0) == TENDRIL_OK);
        CHECK(wait_xfer(&xfer) == TENDRIL_OK);
        CHECK(xfer.actual <= 64);
    }
    stop();
}

// Cancellations

static void cancels(void) {
    if (start_loop()) {
        struct tendril_transfer a;
        struct tendril_transfer b;
        struct tendril_transfer c;
        // Waiting for data.
        CHECK(submit(&a, bulk_in, got, 64, 0) == TENDRIL_OK);
        emu_uhci_run(&emu, 10);
        tendril_transfer_cancel(&a);
        CHECK(wait_xfer(&a) == TENDRIL_ERR_CANCELLED && a.actual == 0);
        CHECK(run(bulk_out, sent, 64, 0) == TENDRIL_OK);
        CHECK(run(bulk_in, got, 64, 0) == TENDRIL_OK && memcmp(got, sent, 64) == 0);
        // Queued behind another: the one after it moves up.
        CHECK(submit(&a, bulk_in, got, 64, 0) == TENDRIL_OK);
        CHECK(submit(&b, bulk_in, got + 64, 64, 0) == TENDRIL_OK);
        CHECK(submit(&c, bulk_in, got + 128, 64, 0) == TENDRIL_OK);
        emu_uhci_run(&emu, 10);
        tendril_transfer_cancel(&b);
        CHECK(wait_xfer(&b) == TENDRIL_ERR_CANCELLED);
        CHECK(run(bulk_out, sent + 3, 128, 0) == TENDRIL_OK);
        CHECK(wait_xfer(&a) == TENDRIL_OK && wait_xfer(&c) == TENDRIL_OK);
        CHECK(memcmp(got, sent + 3, 64) == 0 && memcmp(got + 128, sent + 67, 64) == 0);
        // Part way through.
        CHECK(submit(&a, bulk_in, got, 256, 0) == TENDRIL_OK);
        CHECK(submit(&b, bulk_in, got + 256, 64, 0) == TENDRIL_OK);
        CHECK(run(bulk_out, sent, 128, 0) == TENDRIL_OK);
        emu_uhci_run(&emu, 10);
        tendril_transfer_cancel(&a);
        CHECK(wait_xfer(&a) == TENDRIL_ERR_CANCELLED && a.actual == 128);
        CHECK(run(bulk_out, sent + 5, 64, 0) == TENDRIL_OK);
        CHECK(wait_xfer(&b) == TENDRIL_OK && memcmp(got + 256, sent + 5, 64) == 0);
        // Two, the second while the queue is off the schedule for the first.
        CHECK(submit(&a, bulk_in, got, 64, 0) == TENDRIL_OK);
        CHECK(submit(&b, bulk_in, got + 64, 64, 0) == TENDRIL_OK);
        tendril_transfer_cancel(&a);
        tendril_transfer_cancel(&b);
        CHECK(wait_xfer(&a) == TENDRIL_ERR_CANCELLED && wait_xfer(&b) == TENDRIL_ERR_CANCELLED);
        // Done by the controller, but not yet seen done.
        CHECK(run(bulk_out, sent, 64, 0) == TENDRIL_OK);
        CHECK(submit(&a, bulk_in, got, 64, 0) == TENDRIL_OK);
        next_frame();
        next_frame();
        tendril_transfer_cancel(&a);
        CHECK(wait_xfer(&a) == TENDRIL_ERR_CANCELLED && a.actual == 64);
        CHECK(run(bulk_out, sent + 9, 64, 0) == TENDRIL_OK);
        CHECK(run(bulk_in, got, 64, 0) == TENDRIL_OK && memcmp(got, sent + 9, 64) == 0);
        // Failed by the controller, but not yet seen failed: the one behind
        // starts from the failed packet's toggle.
        fault(EMU_UHCI_FAULT_STALL, 1, EMU_UHCI_PID_IN, 0, 1);
        CHECK(submit(&a, bulk_in, got, 64, 0) == TENDRIL_OK);
        CHECK(submit(&b, bulk_in, got + 64, 64, 0) == TENDRIL_OK);
        next_frame();
        next_frame();
        tendril_transfer_cancel(&a);
        CHECK(wait_xfer(&a) == TENDRIL_ERR_CANCELLED);
        CHECK(run(bulk_out, sent + 11, 64, 0) == TENDRIL_OK);
        CHECK(wait_xfer(&b) == TENDRIL_OK && memcmp(got + 64, sent + 11, 64) == 0);
        // A control transfer the controller finished, cancelled before it was
        // seen done.
        uint8_t status[2];
        tendril_transfer_init(&a, tendril_device_ep0(device(1)));
        a.setup.request_type = TENDRIL_DIR_IN;
        a.setup.request = TENDRIL_REQ_GET_STATUS;
        a.setup.length = tendril_le16(2);
        a.buffer = status;
        a.length = 2;
        CHECK(tendril_transfer_submit(&a) == TENDRIL_OK);
        next_frame();
        next_frame();
        tendril_transfer_cancel(&a);
        CHECK(wait_xfer(&a) == TENDRIL_ERR_CANCELLED && a.actual == 2);
        // A control transfer cancelled once its data stage came back short,
        // its status stage still to run.
        uint8_t standard = TENDRIL_DIR_IN | TENDRIL_TYPE_STANDARD | TENDRIL_RECIP_DEVICE;
        tendril_transfer_init(&a, tendril_device_ep0(device(1)));
        a.setup.request_type = standard;
        a.setup.request = TENDRIL_REQ_GET_DESCRIPTOR;
        a.setup.value = tendril_le16(TENDRIL_DT_CONFIGURATION << 8);
        a.setup.length = tendril_le16(255);
        a.buffer = got;
        a.length = 255;
        CHECK(tendril_transfer_submit(&a) == TENDRIL_OK);
        next_frame();
        next_frame();
        tendril_hc_poll(emu.hc);
        CHECK(!tendril_transfer_done(&a));
        tendril_transfer_cancel(&a);
        CHECK(wait_xfer(&a) == TENDRIL_ERR_CANCELLED && a.actual == 48);
        CHECK(control(&a, 1, standard, TENDRIL_REQ_GET_DESCRIPTOR, 0x0100, got, 18) == 0);
    }
    stop();
}

// The pipe halts with transfers queued behind, one of them being cancelled.
static void halt_retires(void) {
    if (start_loop()) {
        struct tendril_transfer a;
        struct tendril_transfer b;
        struct tendril_transfer c;
        fault(EMU_UHCI_FAULT_STALL, 1, EMU_UHCI_PID_IN, 0, 1);
        CHECK(submit(&a, bulk_in, got, 64, 0) == TENDRIL_OK);
        CHECK(submit(&b, bulk_in, got + 64, 64, 0) == TENDRIL_OK);
        CHECK(submit(&c, bulk_in, got + 128, 64, 0) == TENDRIL_OK);
        next_frame();
        next_frame();
        tendril_transfer_cancel(&b);
        CHECK(wait_xfer(&a) == TENDRIL_ERR_STALL);
        CHECK(wait_xfer(&b) == TENDRIL_ERR_CANCELLED);
        CHECK(wait_xfer(&c) == TENDRIL_ERR_HALTED);
        CHECK(clear_halt(bulk_in) == TENDRIL_OK);
        CHECK(run(bulk_out, sent, 64, 0) == TENDRIL_OK);
        CHECK(run(bulk_in, got, 64, 0) == TENDRIL_OK && memcmp(got, sent, 64) == 0);
    }
    stop();
}

// Interrupt endpoints, polled once an interval at full and low speed.
static void intervals(void) {
    static struct gadget slow;
    setup();
    gadget_init(&gadget, TENDRIL_SPEED_FULL);
    gadget_interface(&gadget, 0, 0);
    for (size_t n = 1; n <= 8; n++) {
        gadget_endpoint(
            &gadget, (uint8_t)(0x80 | n), TENDRIL_ENDPOINT_XFER_INT, 8, (uint8_t)(1 << (n - 1))
        );
    }
    gadget_init(&slow, TENDRIL_SPEED_LOW);
    gadget_interface(&slow, 0, 0);
    gadget_endpoint(&slow, 0x89, TENDRIL_ENDPOINT_XFER_INT, 8, 10);
    if (start(&gadget.device) && CHECK(plug(2, &slow.device))) {
        struct tendril_interface *intf = interface(1, 0, 0);
        struct tendril_transfer xfers[9];
        for (size_t n = 1; n <= 8; n++) {
            struct tendril_endpoint *ep = endpoint(intf, (uint8_t)(0x80 | n));
            CHECK(submit(&xfers[n - 1], ep, got + 8 * n, 8, 0) == TENDRIL_OK);
        }
        struct tendril_endpoint *ep = endpoint(interface(2, 0, 0), 0x89);
        CHECK(submit(&xfers[8], ep, got, 8, 0) == TENDRIL_OK);
        memset(emu.in_tokens, 0, sizeof(emu.in_tokens));
        emu_uhci_run(&emu, 1024);
        for (size_t n = 1; n <= 8; n++) {
            size_t expected = (size_t)1024 >> (n - 1);
            CHECK(emu.in_tokens[n] >= expected - 1 && emu.in_tokens[n] <= expected + 1);
        }
        CHECK(emu.in_tokens[9] >= 127 && emu.in_tokens[9] <= 129);
        for (size_t n = 1; n <= 8; n++) {
            gadget.in_size[n] = 8;
            gadget.in_left[n] = 1;
        }
        slow.in_size[9] = 4;
        slow.in_left[9] = 1;
        for (size_t i = 0; i < 9; i++) {
            CHECK(wait_xfer(&xfers[i]) == TENDRIL_OK);
        }
        CHECK(xfers[8].actual == 4 && xfers[0].actual == 8);
    }
    stop();
}

// Buffers reached without bouncing, cut into runs the packets follow or not.
static void buffers(void) {
    if (start_loop()) {
        glue_map_split(4096);
        uint8_t *aligned = low + 4096 - 64;
        memcpy(aligned, sent, 192);
        CHECK(run(bulk_out, aligned, 192, 0) == TENDRIL_OK);
        memset(low, 0, 3 * 4096);
        uint8_t *straddling = low + 2 * 4096 - 10;
        CHECK(run(bulk_in, straddling, 192, 0) == TENDRIL_OK);
        CHECK(memcmp(straddling, sent, 192) == 0);
        glue_map_split(0);
        // A buffer the caller mapped.
        struct tendril_transfer xfer;
        tendril_transfer_init(&xfer, bulk_out);
        memcpy(low, sent + 1, 64);
        xfer.buffer = low;
        CHECK(tendril_glue_dma_map(NULL, low, 64, TENDRIL_DMA_TO_DEVICE, &xfer.dma) == 64);
        xfer.length = 64;
        xfer.flags = TENDRIL_XFER_DMA;
        CHECK(tendril_transfer_submit(&xfer) == TENDRIL_OK && wait_xfer(&xfer) == TENDRIL_OK);
        tendril_glue_dma_unmap(NULL, low, 64, TENDRIL_DMA_TO_DEVICE, xfer.dma);
        CHECK(run(bulk_in, got, 64, 0) == TENDRIL_OK && memcmp(got, sent + 1, 64) == 0);
    }
    stop();
}

// Allocations failing as transfers are queued: nothing is left behind, and the
// queue goes on working.
static void submit_allocations(void) {
    setup();
    gadget_init(&gadget, TENDRIL_SPEED_FULL);
    gadget_interface(&gadget, 0, 0);
    gadget_endpoint(&gadget, 0x81, TENDRIL_ENDPOINT_XFER_BULK, 64, 0);
    gadget_endpoint(&gadget, 0x02, TENDRIL_ENDPOINT_XFER_BULK, 64, 0);
    if (start(&gadget.device)) {
        struct tendril_interface *intf = interface(1, 0, 0);
        struct tendril_endpoint *in = endpoint(intf, 0x81);
        struct tendril_endpoint *out = endpoint(intf, 0x02);
        bool failed = false;
        for (size_t n = 1; n < 32; n++) {
            glue_fail_alloc(n);
            int st = run(out, low, 64 * 300, 0);
            glue_fail_alloc(0);
            if (st == TENDRIL_OK) {
                break;
            }
            CHECK(st == TENDRIL_ERR_NO_MEMORY);
            failed = true;
        }
        CHECK(failed && gadget.out_bytes[2] == 64 * 300);
        // Single packets queued until the pool must grow for the next dummy.
        static struct tendril_transfer queued[400];
        size_t count = 0;
        int st = TENDRIL_OK;
        glue_fail_alloc(1);
        while (count < 400 && st == TENDRIL_OK) {
            st = submit(&queued[count], in, low + 64 * count, 64, 0);
            count += st == TENDRIL_OK ? 1 : 0;
        }
        glue_fail_alloc(0);
        CHECK(st == TENDRIL_ERR_NO_MEMORY);
        gadget.in_size[1] = 64;
        gadget.in_left[1] = SIZE_MAX;
        for (size_t i = 0; i < count; i++) {
            CHECK(wait_xfer(&queued[i]) == TENDRIL_OK);
        }
    }
    stop();
}

// Operations asked of the driver directly

static struct tendril_async async;
static size_t asyncs;

static void async_done(struct tendril_work *work) {
    (void)work;
    asyncs++;
}

static bool asyncs_done(void *ctx) {
    (void)ctx;
    return asyncs != 0;
}

static bool port_empty(void *ctx) {
    (void)ctx;
    return device(1) == NULL;
}

// Isochronous transfers

// A device with isochronous endpoints: IN 0x81 and OUT 0x02 every frame, IN
// 0x83 every other frame, and IN 0x86 and OUT 0x07 of the most a packet can
// carry, besides a bulk IN 0x84 that NAKs.
static void iso_gadget(int speed) {
    gadget_init(&gadget, speed);
    gadget_interface(&gadget, 0, 0);
    gadget_endpoint(&gadget, 0x81, TENDRIL_ENDPOINT_XFER_ISOC, 192, 1);
    gadget_endpoint(&gadget, 0x02, TENDRIL_ENDPOINT_XFER_ISOC, 192, 1);
    gadget_endpoint(&gadget, 0x83, TENDRIL_ENDPOINT_XFER_ISOC, 64, 2);
    gadget_endpoint(&gadget, 0x84, TENDRIL_ENDPOINT_XFER_BULK, 64, 0);
    gadget_endpoint(&gadget, 0x86, TENDRIL_ENDPOINT_XFER_ISOC, 1023, 1);
    gadget_endpoint(&gadget, 0x07, TENDRIL_ENDPOINT_XFER_ISOC, 1023, 1);
    for (size_t n = 0; n < 16; n++) {
        gadget.in_size[n] = 100;
        gadget.in_left[n] = SIZE_MAX;
    }
    gadget.in_left[4] = 0;
}

static int iso_submit(
    struct iso *t,
    struct tendril_endpoint *ep,
    uint8_t *buf,
    size_t count,
    size_t size,
    uint32_t frame
) {
    tendril_transfer_init(&t->xfer, ep);
    for (size_t i = 0; i < count; i++) {
        t->packets[i].length = size;
    }
    t->xfer.buffer = buf;
    t->xfer.length = count * size;
    t->xfer.num_iso_packets = count;
    t->xfer.iso_packets = t->packets;
    t->xfer.start_frame = frame;
    t->xfer.flags = frame == 0 ? TENDRIL_XFER_ISO_ASAP : 0;
    return tendril_transfer_submit(&t->xfer);
}

static uint32_t frame_now(void) {
    return tendril_hc_frame_number(emu.hc);
}

static bool packets_are(const struct iso *t, int status, size_t actual) {
    for (size_t i = 0; i < t->xfer.num_iso_packets; i++) {
        if (t->packets[i].status != status || t->packets[i].actual != actual) {
            return false;
        }
    }
    return true;
}

static uint32_t frame_target;

static bool frame_reached(void *ctx) {
    (void)ctx;
    return (int32_t)(frame_now() - frame_target) >= 0;
}

static void isochronous(void) {
    static struct iso a;
    static struct iso b;
    static struct iso c;
    setup();
    iso_gadget(TENDRIL_SPEED_FULL);
    if (start(&gadget.device)) {
        struct tendril_interface *intf = interface(1, 0, 0);
        struct tendril_endpoint *in = endpoint(intf, 0x81);
        struct tendril_endpoint *out = endpoint(intf, 0x02);
        struct tendril_endpoint *slow = endpoint(intf, 0x83);
        // As soon as possible, the second right after the first.
        CHECK(iso_submit(&a, in, got, 8, 192, 0) == TENDRIL_OK);
        CHECK(iso_submit(&b, in, got + 8 * 192, 4, 192, 0) == TENDRIL_OK);
        CHECK(b.xfer.start_frame == a.xfer.start_frame + 8);
        CHECK(wait_xfer(&a.xfer) == TENDRIL_OK && wait_xfer(&b.xfer) == TENDRIL_OK);
        CHECK(packets_are(&a, TENDRIL_OK, 100) && a.xfer.actual == 800);
        CHECK(packets_are(&b, TENDRIL_OK, 100) && got[192] == 1 && got[193] == 2);
        // At a frame given, and one already begun; then one every other frame.
        uint32_t now = frame_now();
        CHECK(iso_submit(&a, out, sent, 6, 50, now + 20) == TENDRIL_OK);
        CHECK(a.xfer.start_frame == now + 20);
        CHECK(iso_submit(&b, out, sent, 2, 50, frame_now()) == TENDRIL_ERR_MISSED);
        CHECK(wait_xfer(&a.xfer) == TENDRIL_OK && packets_are(&a, TENDRIL_OK, 50));
        CHECK(gadget.out_bytes[2] == 300 && gadget.out_packets[2] == 6);
        now = frame_now();
        CHECK(iso_submit(&a, slow, got, 5, 64, now + 5) == TENDRIL_OK);
        CHECK(wait_xfer(&a.xfer) == TENDRIL_OK && frame_now() - now >= 14);
        // Past the frame list.
        CHECK(iso_submit(&a, in, got, 30, 192, frame_now() + 1000) == TENDRIL_ERR_MISSED);
        // Two endpoints sharing frames, the first done coming off the frame
        // list from behind the second.
        now = frame_now();
        CHECK(iso_submit(&a, in, got, 4, 192, now + 10) == TENDRIL_OK);
        CHECK(iso_submit(&b, out, sent, 4, 192, now + 10) == TENDRIL_OK);
        CHECK(iso_submit(&c, slow, got + 1024, 4, 64, now + 10) == TENDRIL_OK);
        CHECK(wait_xfer(&a.xfer) == TENDRIL_OK && wait_xfer(&b.xfer) == TENDRIL_OK);
        CHECK(wait_xfer(&c.xfer) == TENDRIL_OK);
        CHECK(packets_are(&a, TENDRIL_OK, 100) && packets_are(&b, TENDRIL_OK, 192));
        CHECK(packets_are(&c, TENDRIL_OK, 64));
        // As soon as possible behind a transfer whose frames are over, but
        // which is not yet seen done.
        CHECK(iso_submit(&a, in, got, 2, 64, 0) == TENDRIL_OK);
        frame_target = a.xfer.start_frame + 2;
        CHECK(emu_uhci_run_until(&emu, frame_reached, NULL, 100));
        CHECK(iso_submit(&b, in, got + 128, 2, 64, 0) == TENDRIL_OK);
        CHECK(b.xfer.start_frame >= frame_target + 3);
        CHECK(wait_xfer(&a.xfer) == TENDRIL_OK && wait_xfer(&b.xfer) == TENDRIL_OK);
        // Its toggle is never reset, as it has none.
        CHECK(clear_halt(in) == TENDRIL_OK);
        // A transfer given a start frame ends before what is queued as soon as
        // possible, which the next follows.
        CHECK(iso_submit(&a, in, got, 40, 64, 0) == TENDRIL_OK);
        uint32_t end = a.xfer.start_frame + 40;
        CHECK(iso_submit(&b, in, got + 40 * 64, 2, 64, a.xfer.start_frame + 2) == TENDRIL_OK);
        CHECK(wait_xfer(&b.xfer) == TENDRIL_OK && wait_xfer(&a.xfer) == TENDRIL_OK);
        CHECK(iso_submit(&a, in, got, 1, 64, 0) == TENDRIL_OK);
        CHECK(a.xfer.start_frame == end || a.xfer.start_frame > end);
        CHECK(wait_xfer(&a.xfer) == TENDRIL_OK);
    }
    stop();
}

static void iso_errors(void) {
    static struct iso a;
    static struct iso b;
    setup();
    iso_gadget(TENDRIL_SPEED_FULL);
    if (start(&gadget.device)) {
        struct tendril_interface *intf = interface(1, 0, 0);
        struct tendril_endpoint *in = endpoint(intf, 0x81);
        struct tendril_endpoint *big_in = endpoint(intf, 0x86);
        struct tendril_endpoint *big_out = endpoint(intf, 0x07);
        // No answer, a data buffer error, a NAK, which an isochronous endpoint
        // never sends, and more data than the packet asked for: those packets
        // fail, the transfer does not.
        fault(EMU_UHCI_FAULT_TIMEOUT, 1, EMU_UHCI_PID_IN, 1, 1);
        fault(EMU_UHCI_FAULT_BUFFER, 1, EMU_UHCI_PID_IN, 2, 1);
        fault(EMU_UHCI_FAULT_NAK, 1, EMU_UHCI_PID_IN, 2, 1);
        tendril_transfer_init(&a.xfer, in);
        for (size_t i = 0; i < 6; i++) {
            a.packets[i].length = i == 5 ? 50 : 150;
        }
        a.xfer.buffer = got;
        a.xfer.length = 800;
        a.xfer.num_iso_packets = 6;
        a.xfer.iso_packets = a.packets;
        a.xfer.flags = TENDRIL_XFER_ISO_ASAP;
        CHECK(tendril_transfer_submit(&a.xfer) == TENDRIL_OK);
        CHECK(wait_xfer(&a.xfer) == TENDRIL_OK);
        CHECK(a.packets[0].status == TENDRIL_OK && a.packets[1].status == TENDRIL_ERR_IO);
        CHECK(a.packets[2].status == TENDRIL_OK && a.packets[3].status == TENDRIL_ERR_OVERRUN);
        CHECK(a.packets[4].status == TENDRIL_ERR_IO && a.packets[5].status == TENDRIL_ERR_BABBLE);
        CHECK(a.xfer.actual == 200);
        // Packets that do not fit in their frame together miss it.
        uint32_t now = frame_now();
        CHECK(iso_submit(&a, big_in, got, 2, 1023, now + 5) == TENDRIL_OK);
        CHECK(iso_submit(&b, big_out, sent, 2, 1023, now + 5) == TENDRIL_OK);
        CHECK(wait_xfer(&a.xfer) == TENDRIL_OK && wait_xfer(&b.xfer) == TENDRIL_OK);
        CHECK(packets_are(&a, TENDRIL_ERR_MISSED, 0) && packets_are(&b, TENDRIL_OK, 1023));
    }
    stop();
}

// Cancelled before any of its frames, and part way through: the packets that
// never went are missed, and move nothing. The controller takes interrupts, so
// its timer runs the frames out.
static void iso_cancels(void) {
    static struct iso a;
    setup();
    emu.irq = true;
    iso_gadget(TENDRIL_SPEED_FULL);
    if (start(&gadget.device)) {
        struct tendril_interface *intf = interface(1, 0, 0);
        struct tendril_endpoint *in = endpoint(intf, 0x81);
        struct tendril_endpoint *out = endpoint(intf, 0x02);
        CHECK(iso_submit(&a, in, got, 4, 192, frame_now() + 50) == TENDRIL_OK);
        tendril_transfer_cancel(&a.xfer);
        CHECK(wait_xfer(&a.xfer) == TENDRIL_ERR_CANCELLED);
        CHECK(packets_are(&a, TENDRIL_ERR_MISSED, 0) && a.xfer.actual == 0);
        CHECK(iso_submit(&a, out, sent, 4, 192, frame_now() + 50) == TENDRIL_OK);
        tendril_transfer_cancel(&a.xfer);
        CHECK(wait_xfer(&a.xfer) == TENDRIL_ERR_CANCELLED);
        CHECK(packets_are(&a, TENDRIL_ERR_MISSED, 0) && gadget.out_packets[2] == 0);
        CHECK(iso_submit(&a, in, got, 20, 192, frame_now() + 2) == TENDRIL_OK);
        emu_uhci_run(&emu, 8);
        tendril_transfer_cancel(&a.xfer);
        CHECK(wait_xfer(&a.xfer) == TENDRIL_ERR_CANCELLED);
        CHECK(a.packets[0].status == TENDRIL_OK && a.packets[0].actual == 100);
        CHECK(a.packets[19].status == TENDRIL_ERR_MISSED && a.packets[19].actual == 0);
        // The device had nothing for the packets that went, and one failed.
        gadget.in_left[1] = 0;
        fault(EMU_UHCI_FAULT_TIMEOUT, 1, EMU_UHCI_PID_IN, 1, 1);
        CHECK(iso_submit(&a, in, got, 20, 192, frame_now() + 2) == TENDRIL_OK);
        emu_uhci_run(&emu, 8);
        tendril_transfer_cancel(&a.xfer);
        CHECK(wait_xfer(&a.xfer) == TENDRIL_ERR_CANCELLED);
        CHECK(a.packets[0].status == TENDRIL_ERR_MISSED && a.packets[1].status == TENDRIL_ERR_IO);
        CHECK(a.xfer.actual == 0);
        // A bulk transfer cancelled, its queue off the schedule until the
        // timer sees the frames go by.
        struct tendril_transfer x;
        CHECK(submit(&x, endpoint(intf, 0x84), got, 64, 0) == TENDRIL_OK);
        emu_uhci_run(&emu, 5);
        tendril_transfer_cancel(&x);
        CHECK(wait_xfer(&x) == TENDRIL_ERR_CANCELLED);
    }
    stop();
}

static void iso_limits(void) {
    static struct iso a;
    static struct tendril_iso_packet many[1025];
    setup();
    iso_gadget(TENDRIL_SPEED_FULL);
    if (start(&gadget.device)) {
        struct tendril_interface *intf = interface(1, 0, 0);
        struct tendril_endpoint *in = endpoint(intf, 0x81);
        // More packets than frames.
        tendril_transfer_init(&a.xfer, in);
        a.xfer.num_iso_packets = 1025;
        a.xfer.iso_packets = many;
        a.xfer.flags = TENDRIL_XFER_ISO_ASAP;
        CHECK(tendril_transfer_submit(&a.xfer) == TENDRIL_ERR_MISSED);
        // Packets across runs of the buffer are bounced.
        glue_map_split(4096);
        CHECK(iso_submit(&a, in, low + 4096 - 50, 2, 100, 0) == TENDRIL_OK);
        CHECK(wait_xfer(&a.xfer) == TENDRIL_OK && packets_are(&a, TENDRIL_OK, 100));
        CHECK(low[4096 - 50] == 1 && low[4096 + 50] == 1);
        glue_map_split(0);
        // Allocations failing: the transfer's own state, then its TDs.
        bool failed = false;
        for (size_t n = 1; n < 16; n++) {
            glue_fail_alloc(n);
            tendril_transfer_init(&a.xfer, in);
            a.xfer.num_iso_packets = 500;
            a.xfer.iso_packets = many;
            a.xfer.flags = TENDRIL_XFER_ISO_ASAP;
            int st = tendril_transfer_submit(&a.xfer);
            glue_fail_alloc(0);
            if (st == TENDRIL_OK) {
                break;
            }
            CHECK(st == TENDRIL_ERR_NO_MEMORY);
            failed = true;
        }
        CHECK(failed && wait_xfer(&a.xfer) == TENDRIL_OK);
    }
    stop();
    // A low-speed device can have no isochronous endpoint: the core leaves
    // them out, and the driver turns them down.
    setup();
    iso_gadget(TENDRIL_SPEED_LOW);
    if (start(&gadget.device)) {
        struct tendril_hc *hc = emu.hc;
        struct tendril_endpoint *iso_in = endpoint(interface(1, 0, 0), 0x81);
        CHECK(iso_in != NULL && tendril_endpoint_max_packet(iso_in) == 0);
        struct tendril_endpoint *add[] = { iso_in };
        tendril_async_init(&async, async_done);
        asyncs = 0;
        hc_lock(hc);
        CHECK(hc->ops->configure(hc, device(1), NULL, 0, add, 1, &async) == TENDRIL_OK);
        hc_unlock(hc);
        CHECK(emu_uhci_run_until(&emu, asyncs_done, NULL, 1000));
        CHECK(async.status == TENDRIL_ERR_UNSUPPORTED);
        // An endpoint the controller never opened has no toggle to reset.
        CHECK(clear_halt(iso_in) == TENDRIL_OK);
    }
    stop();
}

// A device with a bulk IN 0x81 that NAKs in interface 0, and an interface 1
// whose alternate setting 1 has 29 endpoints more, one isochronous.
static void wide_gadget(void) {
    gadget_init(&gadget, TENDRIL_SPEED_FULL);
    gadget_interface(&gadget, 0, 0);
    gadget_endpoint(&gadget, 0x81, TENDRIL_ENDPOINT_XFER_BULK, 64, 0);
    gadget_interface(&gadget, 1, 0);
    gadget_interface(&gadget, 1, 1);
    for (size_t n = 2; n <= 14; n++) {
        gadget_endpoint(&gadget, (uint8_t)(0x80 | n), TENDRIL_ENDPOINT_XFER_INT, 8, 4);
    }
    gadget_endpoint(&gadget, 0x8f, TENDRIL_ENDPOINT_XFER_ISOC, 64, 1);
    for (size_t n = 1; n <= 15; n++) {
        gadget_endpoint(&gadget, (uint8_t)n, TENDRIL_ENDPOINT_XFER_BULK, 64, 0);
    }
}

// Each allocation of an alternate setting's change failing in turn, with the
// controller's pool of queue heads to grow.
static void configure_allocations(void) {
    setup();
    wide_gadget();
    if (start(&gadget.device)) {
        struct tendril_interface *intf = interface(1, 1, 0);
        bool failed = false;
        for (size_t n = 1; n < 64 && intf != NULL; n++) {
            glue_fail_alloc(n);
            struct op op = { false, 0 };
            int st = finish(&op, tendril_interface_set_alt(intf, 1, op_done, &op));
            glue_fail_alloc(0);
            if (st == TENDRIL_OK) {
                break;
            }
            CHECK(st == TENDRIL_ERR_NO_MEMORY && tendril_interface_num_endpoints(intf) == 0);
            failed = true;
        }
        CHECK(failed && intf != NULL && tendril_interface_num_endpoints(intf) == 29);
    }
    stop();
}

// The TD pool full as a device is plugged in: setting it up fails, until it is
// tried again.
static void setup_allocations(void) {
    static struct tendril_transfer queued[400];
    setup();
    wide_gadget();
    if (start(&gadget.device)) {
        struct tendril_endpoint *in = endpoint(interface(1, 0, 0), 0x81);
        size_t count = 0;
        size_t grown = 0;
        size_t chunk = 0;
        // Single packets queued, each taking a TD, until the pool grew twice,
        // then until it is full again.
        while (count < 400 && grown < 2) {
            size_t before = glue_allocations();
            CHECK(submit(&queued[count], in, low + 64 * count, 64, 0) == TENDRIL_OK);
            count++;
            chunk++;
            if (glue_allocations() != before) {
                grown++;
                chunk = grown == 2 ? chunk : 0;
            }
        }
        for (size_t i = 1; i < chunk && count < 400; i++) {
            CHECK(submit(&queued[count], in, low + 64 * count, 64, 0) == TENDRIL_OK);
            count++;
        }
        // One TD left: a control transfer of no data takes it as its new
        // dummy, and finds none for its status stage.
        count--;
        tendril_transfer_cancel(&queued[count]);
        CHECK(wait_xfer(&queued[count]) == TENDRIL_ERR_CANCELLED);
        struct tendril_transfer xfer;
        tendril_transfer_init(&xfer, tendril_device_ep0(device(1)));
        xfer.setup.request_type = TENDRIL_DIR_OUT | TENDRIL_TYPE_VENDOR;
        glue_fail_alloc(1);
        CHECK(tendril_transfer_submit(&xfer) == TENDRIL_ERR_NO_MEMORY);
        glue_fail_alloc(0);
        CHECK(submit(&queued[count], in, low + 64 * count, 64, 0) == TENDRIL_OK);
        count++;
        glue_fail_alloc(2);
        CHECK(plug(2, &loop.device));
        glue_fail_alloc(0);
        CHECK(glue_logged("device setup failed") && device(2) != NULL);
        gadget.in_size[1] = 64;
        gadget.in_left[1] = SIZE_MAX;
        for (size_t i = 0; i < count; i++) {
            CHECK(wait_xfer(&queued[i]) == TENDRIL_OK);
        }
    }
    stop();
}

// The TD pool full as an endpoint is opened, directly, and the pool cannot
// grow for the TD that ends its queue: the queue head is given back.
static void endpoint_allocations(void) {
    static struct tendril_transfer queued[400];
    setup();
    wide_gadget();
    if (start(&gadget.device)) {
        struct tendril_hc *hc = emu.hc;
        struct tendril_endpoint *in = endpoint(interface(1, 0, 0), 0x81);
        size_t count = 0;
        size_t grown = 0;
        size_t chunk = 0;
        // As in setup_allocations(), until the pool is full.
        while (count < 400 && grown < 2) {
            size_t before = glue_allocations();
            CHECK(submit(&queued[count], in, low + 64 * count, 64, 0) == TENDRIL_OK);
            count++;
            chunk++;
            if (glue_allocations() != before) {
                grown++;
                chunk = grown == 2 ? chunk : 0;
            }
        }
        for (size_t i = 1; i < chunk && count < 400; i++) {
            CHECK(submit(&queued[count], in, low + 64 * count, 64, 0) == TENDRIL_OK);
            count++;
        }
        struct tendril_endpoint extra;
        memset(&extra, 0, sizeof(struct tendril_endpoint));
        extra.dev = device(1);
        extra.type = TENDRIL_ENDPOINT_XFER_BULK;
        extra.address = 0x05;
        extra.max_packet = 64;
        list_init(&extra.transfers);
        struct tendril_endpoint *add[] = { &extra };
        size_t outstanding = glue_outstanding();
        tendril_async_init(&async, async_done);
        asyncs = 0;
        // The first allocation is the operation's own, the second the pool's.
        glue_fail_alloc(2);
        hc_lock(hc);
        CHECK(hc->ops->configure(hc, device(1), NULL, 0, add, 1, &async) == TENDRIL_OK);
        hc_unlock(hc);
        glue_fail_alloc(0);
        CHECK(emu_uhci_run_until(&emu, asyncs_done, NULL, 1000));
        CHECK(async.status == TENDRIL_ERR_NO_MEMORY && extra.hcd == NULL);
        CHECK(glue_outstanding() == outstanding);
        gadget.in_size[1] = 64;
        gadget.in_left[1] = SIZE_MAX;
        for (size_t i = 0; i < count; i++) {
            CHECK(wait_xfer(&queued[i]) == TENDRIL_OK);
        }
    }
    stop();
}

// A device unplugged as allocations fail in turn, its endpoints' queue heads
// still waiting on frames to be freed: the device outlasts them.
static void free_allocations(void) {
    setup();
    if (emu_uhci_add(&emu) != TENDRIL_OK || !CHECK(plug(1, &loop.device))) {
        return;
    }
    for (size_t n = 1; n <= 3; n++) {
        glue_fail_alloc(n);
        emu_uhci_plug(&emu, 1, NULL);
        emu_uhci_run(&emu, 500);
        glue_fail_alloc(0);
        CHECK(device(1) == NULL);
        CHECK(plug(1, &loop.device) && device(1) != NULL);
    }
    emu_uhci_remove(&emu);
    CHECK(glue_outstanding() == 0);
}

// A controller that fails with transfers of every kind under way, one being
// cancelled, and endpoints being closed.
static void controller_dies(void) {
    static struct iso a;
    setup();
    iso_gadget(TENDRIL_SPEED_FULL);
    if (start_loop() && CHECK(plug(2, &gadget.device))) {
        struct tendril_transfer x;
        struct tendril_transfer y;
        struct tendril_transfer z;
        struct tendril_endpoint *iso_in = endpoint(interface(2, 0, 0), 0x81);
        CHECK(submit(&x, bulk_in, got, 64, 0) == TENDRIL_OK);
        CHECK(submit(&y, intr_in, got + 64, 8, 0) == TENDRIL_OK);
        CHECK(submit(&z, bulk_in, got + 128, 64, 0) == TENDRIL_OK);
        CHECK(iso_submit(&a, iso_in, got + 256, 4, 192, frame_now() + 100) == TENDRIL_OK);
        tendril_transfer_cancel(&z);
        emu_uhci_fail(&emu, EMU_UHCI_STS_HSE);
        CHECK(wait_xfer(&x) == TENDRIL_ERR_NO_DEVICE && wait_xfer(&y) == TENDRIL_ERR_NO_DEVICE);
        CHECK(wait_xfer(&z) == TENDRIL_ERR_CANCELLED);
        CHECK(wait_xfer(&a.xfer) == TENDRIL_ERR_NO_DEVICE);
        CHECK(settle() && device(1) != NULL && device(2) != NULL);
        // The device's endpoints are still being closed.
        emu_uhci_plug(&emu, 1, NULL);
        CHECK(emu_uhci_run_until(&emu, port_empty, NULL, 1000));
        emu_uhci_fail(&emu, EMU_UHCI_STS_HSE);
        emu_uhci_run(&emu, 50);
        CHECK(settle() && device(2) != NULL);
    }
    stop();
}

// The controller stops without a word, its registers reading as they did, with
// an isochronous transfer under way, then again with a cancel waiting for
// frames to pass: the frame number standing still gives it away each time, and
// it is started again.
static void silent_stop(void) {
    static struct iso a;
    setup();
    iso_gadget(TENDRIL_SPEED_FULL);
    if (start_loop() && CHECK(plug(2, &gadget.device))) {
        struct tendril_endpoint *iso_in = endpoint(interface(2, 0, 0), 0x81);
        CHECK(iso_submit(&a, iso_in, got, 4, 192, frame_now() + 20) == TENDRIL_OK);
        emu_uhci_run(&emu, 5);
        emu_uhci_freeze(&emu);
        CHECK(wait_xfer(&a.xfer) == TENDRIL_ERR_NO_DEVICE);
        CHECK(glue_logged("frame number stopped") && emu.global_resets == 2);
        CHECK(settle() && device(1) != NULL && device(2) != NULL);
        struct tendril_interface *intf = interface(1, 0, 1);
        struct tendril_transfer x;
        CHECK(submit(&x, endpoint(intf, 0x81), got, 64, 0) == TENDRIL_OK);
        emu_uhci_run(&emu, 5);
        emu_uhci_freeze(&emu);
        tendril_transfer_cancel(&x);
        CHECK(wait_xfer(&x) == TENDRIL_ERR_CANCELLED && emu.global_resets == 3);
        CHECK(settle() && device(1) != NULL && device(2) != NULL);
    }
    stop();
}

// Opens or closes `ep` on device 1, directly.
static bool configure(struct tendril_endpoint *ep, bool open) {
    struct tendril_hc *hc = emu.hc;
    struct tendril_endpoint *eps[] = { ep };
    asyncs = 0;
    hc_lock(hc);
    int st = open
           ? hc->ops->configure(hc, device(1), NULL, 0, eps, 1, &async)
           : hc->ops->configure(hc, device(1), eps, 1, NULL, 0, &async);
    hc_unlock(hc);
    return st == TENDRIL_OK && emu_uhci_run_until(&emu, asyncs_done, NULL, 1000)
        && async.status == TENDRIL_OK;
}

// What the core never does, asked of the driver directly: an endpoint closed
// while a cancellation waits on frames, and a transfer on it cancelled once it
// is closed, which the closing queue gives back with its TDs.
static void closing_endpoints(void) {
    iso_gadget(TENDRIL_SPEED_FULL);
    if (start_loop()) {
        struct tendril_hc *hc = emu.hc;
        struct tendril_transfer a;
        struct tendril_transfer b;
        CHECK(submit(&a, bulk_in, got, 64, 0) == TENDRIL_OK);
        CHECK(submit(&b, bulk_in, got + 64, 64, 0) == TENDRIL_OK);
        tendril_transfer_cancel(&a);
        tendril_async_init(&async, async_done);
        asyncs = 0;
        struct tendril_endpoint *drop[] = { bulk_in };
        hc_lock(hc);
        CHECK(hc->ops->configure(hc, device(1), drop, 1, NULL, 0, &async) == TENDRIL_OK);
        hc_unlock(hc);
        tendril_transfer_cancel(&b);
        CHECK(wait_xfer(&b) == TENDRIL_ERR_CANCELLED);
        CHECK(wait_xfer(&a) == TENDRIL_ERR_CANCELLED);
        CHECK(emu_uhci_run_until(&emu, asyncs_done, NULL, 1000));
        CHECK(run(bulk_out, sent, 64, 0) == TENDRIL_OK);
        // Over and over, past what a chunk of the TD pool holds.
        size_t outstanding = glue_outstanding();
        for (size_t i = 0; i < 100; i++) {
            CHECK(configure(bulk_in, true));
            CHECK(submit(&b, bulk_in, got, 64, 0) == TENDRIL_OK);
            hc_lock(hc);
            CHECK(hc->ops->configure(hc, device(1), drop, 1, NULL, 0, &async) == TENDRIL_OK);
            hc_unlock(hc);
            tendril_transfer_cancel(&b);
            CHECK(wait_xfer(&b) == TENDRIL_ERR_CANCELLED && asyncs == 2);
        }
        CHECK(glue_outstanding() == outstanding);
        CHECK(run(bulk_out, sent, 64, 0) == TENDRIL_OK);
        // An isochronous endpoint closed under a transfer, which still runs.
        static struct iso t;
        CHECK(plug(2, &gadget.device));
        struct tendril_endpoint *iso_in = endpoint(interface(2, 0, 0), 0x81);
        CHECK(iso_submit(&t, iso_in, got, 4, 192, frame_now() + 10) == TENDRIL_OK);
        struct tendril_endpoint *iso_drop[] = { iso_in };
        asyncs = 0;
        hc_lock(hc);
        CHECK(hc->ops->configure(hc, device(2), iso_drop, 1, NULL, 0, &async) == TENDRIL_OK);
        hc_unlock(hc);
        CHECK(wait_xfer(&t.xfer) == TENDRIL_OK && asyncs == 1);
    }
    stop();
}

static const struct check_case cases[] = {
    { "control_transfers", control_transfers },
    { "bulk_transfers", bulk_transfers },
    { "short_reads", short_reads },
    { "transaction_errors", transaction_errors },
    { "actual_length", actual_length },
    { "cancels", cancels },
    { "halt_retires", halt_retires },
    { "intervals", intervals },
    { "buffers", buffers },
    { "submit_allocations", submit_allocations },
    { "isochronous", isochronous },
    { "iso_errors", iso_errors },
    { "iso_cancels", iso_cancels },
    { "iso_limits", iso_limits },
    { "configure_allocations", configure_allocations },
    { "setup_allocations", setup_allocations },
    { "endpoint_allocations", endpoint_allocations },
    { "free_allocations", free_allocations },
    { "controller_dies", controller_dies },
    { "silent_stop", silent_stop },
    { "closing_endpoints", closing_endpoints }
};

int main(int argc, char **argv) {
    size_t count = sizeof(cases) / sizeof(struct check_case);
    return check_main_iommu(argc, argv, cases, count, IOMMU);
}
