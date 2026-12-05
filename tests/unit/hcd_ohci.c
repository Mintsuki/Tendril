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

// The OHCI driver over an emulated controller: enumeration, control, bulk,
// interrupt, and isochronous transfers, faults, cancellations, and hubs.

// For mmap()'s MAP_ANONYMOUS and MAP_32BIT.
#define _GNU_SOURCE

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <sys/mman.h>
#include <tendril/glue.h>
#include <tendril/spec.h>
#include <tendril/tendril.h>
#include <host/check.h>
#include <host/emu_ohci.h>
#include <host/glue.h>
#include <host/model.h>
#include <host/model_loop.h>

// The bus addresses the glue gives each case (see glue_iommu()).
#define IOMMU GLUE_IOMMU_LOW

// An operation or transfer that never finished.
#define NEVER (-1)

struct op {
    bool done;
    int status;
};

#define GADGET_ENDPOINTS 30

// A vendor device whose interface 0 holds the endpoints the test gives: IN
// endpoints answer with up to `in_size` bytes of a pattern, or NAK where that
// is SIZE_MAX, and OUT ones take everything.
struct gadget {
    struct model_device device;
    uint8_t device_desc[18];
    uint8_t config[18 + 7 * GADGET_ENDPOINTS];
    const uint8_t *configs[1];
    size_t in_size;
    size_t in_calls;
    size_t out_bytes;
};

static struct emu_ohci emu;
static struct model_loop loop;
static struct model_loop loop2;
static struct model_hub hub;
static struct gadget gadget;

// Memory below 4 GiB, which transfers use without a bounce, laid out by the
// tests.
#define LOW_SIZE ((size_t)0x80000)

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
    (void)stream;
    if ((address & TENDRIL_DIR_IN) == 0) {
        g->out_bytes += length;
        *actual = length;
        return TENDRIL_OK;
    }
    if (g->in_size == SIZE_MAX) {
        return MODEL_PENDING;
    }
    g->in_calls++;
    size_t n = length < g->in_size ? length : g->in_size;
    for (size_t i = 0; i < n; i++) {
        data[i] = (uint8_t)(address + i);
    }
    *actual = n;
    return TENDRIL_OK;
}

static const struct model_ops gadget_ops = { gadget_control, gadget_transfer, NULL };

// Each endpoint as its address, attributes, wMaxPacketSize, and bInterval.
static void gadget_init(struct gadget *g, int speed, const uint16_t (*eps)[4], size_t count) {
    memset(g, 0, sizeof(struct gadget));
    const uint8_t device[] = {
        18, TENDRIL_DT_DEVICE, 0x10, 0x01, 0, 0, 0, speed == TENDRIL_SPEED_LOW ? 8 : 64,
        0x34, 0x12, 0x00, 0x02, 0x00, 0x01, 0, 0, 0, 1
    };
    memcpy(g->device_desc, device, sizeof(device));
    size_t total = 18 + 7 * count;
    const uint8_t head[] = {
        9, TENDRIL_DT_CONFIGURATION, (uint8_t)total, (uint8_t)(total >> 8), 1, 1, 0, 0xc0, 0,
        9, TENDRIL_DT_INTERFACE, 0, 0, (uint8_t)count, TENDRIL_CLASS_VENDOR, 0, 0, 0
    };
    memcpy(g->config, head, sizeof(head));
    for (size_t i = 0; i < count; i++) {
        uint8_t *e = g->config + 18 + 7 * i;
        e[0] = 7;
        e[1] = TENDRIL_DT_ENDPOINT;
        e[2] = (uint8_t)eps[i][0];
        e[3] = (uint8_t)eps[i][1];
        e[4] = (uint8_t)eps[i][2];
        e[5] = (uint8_t)(eps[i][2] >> 8);
        e[6] = (uint8_t)eps[i][3];
    }
    g->configs[0] = g->config;
    g->in_size = 64;
    g->device.ops = &gadget_ops;
    g->device.ctx = g;
    g->device.speed = speed;
    g->device.device = g->device_desc;
    g->device.configs = g->configs;
    g->device.num_configs = 1;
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

static int finish(struct op *op, int st) {
    if (st != TENDRIL_OK) {
        return st;
    }
    if (!emu_ohci_run_until(&emu, op_finished, op, 10000)) {
        return NEVER;
    }
    return op->status;
}

static bool xfer_finished(void *ctx) {
    return tendril_transfer_done(ctx);
}

static int wait_xfer(struct tendril_transfer *xfer) {
    if (!emu_ohci_run_until(&emu, xfer_finished, xfer, 10000)) {
        return NEVER;
    }
    return xfer->status;
}

static int run(struct tendril_transfer *xfer) {
    int st = tendril_transfer_submit(xfer);
    if (st != TENDRIL_OK) {
        return st;
    }
    return wait_xfer(xfer);
}

static void prepare(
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
    xfer->timeout_ms = 5000;
}

static int run_buffer(struct tendril_endpoint *ep, void *buf, size_t length, uint32_t flags) {
    struct tendril_transfer xfer;
    prepare(&xfer, ep, buf, length, flags);
    return run(&xfer);
}

static int control(
    struct tendril_device *dev,
    uint8_t type,
    uint8_t request,
    uint16_t value,
    uint16_t windex,
    void *data,
    size_t length,
    size_t *actual
) {
    struct tendril_transfer xfer;
    prepare(&xfer, tendril_device_ep0(dev), data, length, 0);
    xfer.setup.request_type = type;
    xfer.setup.request = request;
    xfer.setup.value = tendril_le16(value);
    xfer.setup.index = tendril_le16(windex);
    xfer.setup.length = tendril_le16((uint16_t)length);
    xfer.timeout_ms = 1000;
    int st = run(&xfer);
    if (actual != NULL) {
        *actual = xfer.actual;
    }
    return st;
}

static int get_descriptor(
    struct tendril_device *dev,
    uint8_t type,
    void *data,
    size_t length,
    size_t *actual
) {
    uint16_t value = (uint16_t)(type << 8);
    return control(
        dev, TENDRIL_DIR_IN, TENDRIL_REQ_GET_DESCRIPTOR, value, 0, data, length, actual
    );
}

static struct tendril_hc *add(void) {
    struct tendril_hc_config config = { 0 };
    if (!CHECK(emu_ohci_add(&emu, &config) == TENDRIL_OK)) {
        return NULL;
    }
    CHECK(emu_ohci_settle(&emu, 10000));
    return emu.hc;
}

// The controller with `model` on root port 1.
static struct tendril_device *start_with(struct model_device *model) {
    emu_ohci_init(&emu, 2);
    emu_ohci_plug(&emu, 1, model);
    if (add() == NULL) {
        return NULL;
    }
    struct tendril_device *dev = tendril_hc_port_device(emu.hc, 1);
    CHECK(dev != NULL);
    return dev;
}

static struct tendril_device *start(int speed) {
    model_loop_init(&loop, speed);
    return start_with(&loop.device);
}

static void stop(void) {
    emu_ohci_remove(&emu);
    CHECK(emu.faults == 0);
    CHECK(emu.toggle_errors == 0);
}

// Interface 0 of the loopback device, in alternate setting 1.
static struct tendril_interface *data_interface(struct tendril_device *dev) {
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

static struct tendril_endpoint *endpoint(struct tendril_device *dev, uint8_t address) {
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

static int clear_halt(struct tendril_endpoint *ep) {
    struct op op = { false, 0 };
    return finish(&op, tendril_endpoint_clear_halt(ep, op_done, &op));
}

static void fill(uint8_t *p, size_t n, uint8_t seed) {
    for (size_t i = 0; i < n; i++) {
        p[i] = (uint8_t)(seed + i * 7);
    }
}

// A full-speed device: bulk both ways, an interrupt report, strings, and the
// frame counter.
static void enumerate(void) {
    struct tendril_device *dev = start(TENDRIL_SPEED_FULL);
    struct tendril_interface *intf = data_interface(dev);
    if (intf != NULL) {
        CHECK(tendril_device_speed(dev) == TENDRIL_SPEED_FULL);
        const char *product = tendril_device_product(dev);
        CHECK(product != NULL && strcmp(product, "Loopback") == 0);
        static uint8_t sent[1500];
        static uint8_t got[2048];
        fill(sent, sizeof(sent), 1);
        CHECK(run_buffer(endpoint(dev, 0x02), sent, sizeof(sent), 0) == TENDRIL_OK);
        CHECK(run_buffer(endpoint(dev, 0x81), got, sizeof(got), 0) == TENDRIL_OK);
        CHECK(memcmp(got, sent, sizeof(sent)) == 0);
        loop.interrupts_left = 2;
        uint8_t report[8];
        CHECK(run_buffer(endpoint(dev, 0x83), report, sizeof(report), 0) == TENDRIL_OK);
        CHECK(report[0] == 1);
        CHECK(run_buffer(endpoint(dev, 0x83), report, sizeof(report), 0) == TENDRIL_OK);
        CHECK(report[0] == 2);
        uint32_t frame = tendril_hc_frame_number(emu.hc);
        emu_ohci_run(&emu, 100);
        uint32_t later = tendril_hc_frame_number(emu.hc);
        CHECK(later - frame >= 99 && later - frame <= 101);
    }
    stop();
}

// A low-speed device on a root port, packets of 8 bytes on endpoint 0.
static void low_speed(void) {
    struct tendril_device *dev = start(TENDRIL_SPEED_LOW);
    struct tendril_interface *intf = data_interface(dev);
    if (intf != NULL) {
        CHECK(tendril_device_speed(dev) == TENDRIL_SPEED_LOW);
        char name[32];
        struct op op = { false, 0 };
        int st = tendril_device_read_string(dev, 2, name, sizeof(name), op_done, &op);
        CHECK(finish(&op, st) == TENDRIL_OK && strcmp(name, "Loopback") == 0);
        loop.interrupts_left = 1;
        uint8_t report[8];
        CHECK(run_buffer(endpoint(dev, 0x83), report, sizeof(report), 0) == TENDRIL_OK);
    }
    stop();
}

// A full-speed hub with a low-speed and a full-speed device behind it, and a
// high-speed one that the controller cannot drive.
static void hub_tree(void) {
    model_hub_init(&hub, 4, TENDRIL_SPEED_FULL);
    model_loop_init(&loop, TENDRIL_SPEED_LOW);
    model_loop_init(&loop2, TENDRIL_SPEED_FULL);
    model_hub_plug(&hub, 1, &loop.device);
    model_hub_plug(&hub, 2, &loop2.device);
    struct tendril_device *h = start_with(&hub.device);
    if (h != NULL) {
        struct tendril_device *slow = tendril_device_child(h, 1);
        struct tendril_device *fast = tendril_device_child(h, 2);
        CHECK(slow != NULL && fast != NULL);
        size_t actual = 0;
        uint8_t desc[18];
        if (slow != NULL) {
            CHECK(tendril_device_speed(slow) == TENDRIL_SPEED_LOW);
            int st = get_descriptor(slow, TENDRIL_DT_DEVICE, desc, sizeof(desc), &actual);
            CHECK(st == TENDRIL_OK && actual == sizeof(desc) && desc[7] == 8);
        }
        if (fast != NULL) {
            struct tendril_interface *intf = data_interface(fast);
            uint8_t data[100];
            fill(data, sizeof(data), 3);
            CHECK(intf != NULL);
            CHECK(run_buffer(endpoint(fast, 0x02), data, sizeof(data), 0) == TENDRIL_OK);
        }
        // A high-speed device behind a full-speed hub is refused.
        model_loop_init(&loop2, TENDRIL_SPEED_HIGH);
        model_hub_plug(&hub, 3, &loop2.device);
        emu_ohci_run(&emu, 3000);
        CHECK(tendril_device_child(h, 3) == NULL);
        model_hub_plug(&hub, 1, NULL);
        emu_ohci_run(&emu, 2000);
        CHECK(tendril_device_child(h, 1) == NULL);
    }
    stop();
}

// Bulk transfers of more than a TD, short ones, ones of no data, and a closing
// zero-length packet.
static void bulk_shapes(void) {
    struct tendril_device *dev = start(TENDRIL_SPEED_FULL);
    if (data_interface(dev) != NULL) {
        struct tendril_endpoint *out = endpoint(dev, 0x02);
        struct tendril_endpoint *in = endpoint(dev, 0x81);
        static uint8_t sent[6000];
        static uint8_t got[8192];
        fill(sent, sizeof(sent), 5);
        // Two TDs out, the second waiting for room in the device, and two in,
        // the second short.
        struct tendril_transfer xfer;
        prepare(&xfer, out, sent, sizeof(sent), 0);
        CHECK(tendril_transfer_submit(&xfer) == TENDRIL_OK);
        struct tendril_transfer back;
        prepare(&back, in, got, sizeof(got), 0);
        CHECK(run(&back) == TENDRIL_OK);
        CHECK(wait_xfer(&xfer) == TENDRIL_OK && xfer.actual == sizeof(sent));
        size_t first = back.actual;
        if (first < sizeof(sent)) {
            CHECK(run_buffer(in, got + first, sizeof(got) - first, 0) == TENDRIL_OK);
        }
        CHECK(memcmp(got, sent, sizeof(sent)) == 0);
        // Short in the first of two TDs: the second never runs.
        CHECK(run_buffer(out, sent, 3000, 0) == TENDRIL_OK);
        prepare(&back, in, got, sizeof(got), 0);
        CHECK(run(&back) == TENDRIL_OK && back.actual == 3000);
        // A multiple of the packet size closed by a zero-length packet, and a
        // transfer of no data.
        CHECK(run_buffer(out, sent, 128, TENDRIL_XFER_ZERO_PACKET) == TENDRIL_OK);
        CHECK(run_buffer(out, NULL, 0, 0) == TENDRIL_OK);
        CHECK(run_buffer(out, NULL, 0, TENDRIL_XFER_ZERO_PACKET) == TENDRIL_OK);
        prepare(&back, in, got, 64, 0);
        CHECK(run(&back) == TENDRIL_OK && back.actual == 64);
        CHECK(run_buffer(out, sent, 100, TENDRIL_XFER_ZERO_PACKET) == TENDRIL_OK);
        prepare(&back, in, got, 128, 0);
        CHECK(run(&back) == TENDRIL_OK && back.actual == 128);
        prepare(&back, in, got, 128, TENDRIL_XFER_SHORT_NOT_OK);
        CHECK(run(&back) == TENDRIL_ERR_SHORT && back.actual == 36);
    }
    stop();
}

// Buffers the controller reaches where they are: across pages, in pieces
// mapped one page at a time, and given by bus address.
static void buffer_layouts(void) {
    uint8_t *mem = low_memory();
    struct tendril_device *dev = start(TENDRIL_SPEED_FULL);
    if (mem != NULL && data_interface(dev) != NULL) {
        struct tendril_endpoint *out = endpoint(dev, 0x02);
        struct tendril_endpoint *in = endpoint(dev, 0x81);
        uint8_t *a = mem + 0x1000 - 0x40;
        uint8_t *b = mem + 0x3000 - 0x80;
        fill(a, 200, 9);
        CHECK(run_buffer(out, a, 200, 0) == TENDRIL_OK);
        CHECK(run_buffer(in, b, 512, 0) == TENDRIL_OK && memcmp(a, b, 200) == 0);
        glue_map_split(4096);
        a = mem + 0x5f00;
        b = mem + 0x8f80;
        fill(a, 3000, 11);
        CHECK(run_buffer(out, a, 3000, 0) == TENDRIL_OK);
        CHECK(run_buffer(in, b, 3000, 0) == TENDRIL_OK && memcmp(a, b, 3000) == 0);
        // Over two pages and a TD, a page at a time.
        a = mem + 0xa010;
        fill(a, 4000, 13);
        CHECK(run_buffer(out, a, 4000, 0) == TENDRIL_OK);
        b = mem + 0xd020;
        CHECK(run_buffer(in, b, 6000, 0) == TENDRIL_OK && memcmp(a, b, 4000) == 0);
        glue_map_split(0);
        struct tendril_transfer xfer;
        a = mem + 0x10ff0;
        fill(a, 100, 17);
        prepare(&xfer, out, a, 100, TENDRIL_XFER_DMA);
        CHECK(tendril_glue_dma_map(NULL, a, 100, TENDRIL_DMA_TO_DEVICE, &xfer.dma) == 100);
        CHECK(run(&xfer) == TENDRIL_OK);
        tendril_glue_dma_unmap(NULL, a, 100, TENDRIL_DMA_TO_DEVICE, xfer.dma);
        b = mem + 0x12fc0;
        prepare(&xfer, in, b, 100, TENDRIL_XFER_DMA);
        CHECK(tendril_glue_dma_map(NULL, b, 100, TENDRIL_DMA_FROM_DEVICE, &xfer.dma) == 100);
        CHECK(run(&xfer) == TENDRIL_OK && memcmp(a, b, 100) == 0);
        tendril_glue_dma_unmap(NULL, b, 100, TENDRIL_DMA_FROM_DEVICE, xfer.dma);
    }
    stop();
}

// Control transfers of every shape: long reads answered short, data out, reads
// of no data, stalls, and requests the device never answers.
static void control_shapes(void) {
    struct tendril_device *dev = start(TENDRIL_SPEED_FULL);
    if (dev != NULL) {
        static uint8_t big[5000];
        size_t actual = 0;
        int st = get_descriptor(dev, TENDRIL_DT_CONFIGURATION, big, sizeof(big), &actual);
        CHECK(st == TENDRIL_OK && actual == sizeof(loop.config1));
        CHECK(memcmp(big, loop.config1, sizeof(loop.config1)) == 0);
        uint8_t data[40];
        uint8_t back[64];
        fill(data, sizeof(data), 21);
        uint8_t vendor_out = TENDRIL_DIR_OUT | TENDRIL_TYPE_VENDOR;
        uint8_t vendor_in = TENDRIL_DIR_IN | TENDRIL_TYPE_VENDOR;
        st = control(dev, vendor_out, MODEL_LOOP_STORE, 0, 0, data, sizeof(data), NULL);
        CHECK(st == TENDRIL_OK);
        st = control(dev, vendor_in, MODEL_LOOP_STORE, 0, 0, back, sizeof(back), &actual);
        CHECK(st == TENDRIL_OK && actual == sizeof(data) && memcmp(back, data, actual) == 0);
        CHECK(control(dev, vendor_in, MODEL_LOOP_STORE, 0, 0, NULL, 0, NULL) == TENDRIL_OK);
        CHECK(control(dev, vendor_out, 0x77, 0, 0, NULL, 0, NULL) == TENDRIL_ERR_STALL);
        st = control(dev, vendor_in, MODEL_LOOP_NEVER, 0, 0, back, 8, NULL);
        CHECK(st == TENDRIL_ERR_TIMEOUT);
        st = control(dev, vendor_out, MODEL_LOOP_NEVER, 0, 0, NULL, 0, NULL);
        CHECK(st == TENDRIL_ERR_TIMEOUT);
        st = control(dev, vendor_in, MODEL_LOOP_STORE, 0, 0, back, sizeof(back), &actual);
        CHECK(st == TENDRIL_OK && actual == sizeof(data));
    }
    stop();
}

struct fault_case {
    uint8_t endpoint;
    uint32_t cc;
    size_t count;
    int status;
};

// Every condition code a transfer can end with, on both directions, those of
// transmission errors retried until the third.
static void condition_codes(void) {
    static const struct fault_case faults[] = {
        { 0x81, EMU_OHCI_CC_STALL, 1, TENDRIL_ERR_STALL },
        { 0x81, EMU_OHCI_CC_DATA_OVERRUN, 1, TENDRIL_ERR_BABBLE },
        { 0x81, EMU_OHCI_CC_BUFFER_OVERRUN, 1, TENDRIL_ERR_OVERRUN },
        { 0x81, EMU_OHCI_CC_CRC, 3, TENDRIL_ERR_IO },
        { 0x81, EMU_OHCI_CC_CRC, 2, TENDRIL_OK },
        { 0x81, EMU_OHCI_CC_BITSTUFFING, 3, TENDRIL_ERR_IO },
        { 0x81, EMU_OHCI_CC_TOGGLE_MISMATCH, 3, TENDRIL_ERR_IO },
        { 0x81, EMU_OHCI_CC_NOT_RESPONDING, 3, TENDRIL_ERR_IO },
        { 0x81, EMU_OHCI_CC_PID_CHECK, 3, TENDRIL_ERR_IO },
        { 0x81, EMU_OHCI_CC_UNEXPECTED_PID, 3, TENDRIL_ERR_IO },
        { 0x02, EMU_OHCI_CC_BUFFER_UNDERRUN, 1, TENDRIL_ERR_OVERRUN },
        { 0x02, EMU_OHCI_CC_DATA_UNDERRUN, 1, TENDRIL_ERR_IO },
        { 0x02, EMU_OHCI_CC_STALL, 1, TENDRIL_ERR_STALL },
        { 0x83, EMU_OHCI_CC_STALL, 1, TENDRIL_ERR_STALL }
    };
    struct tendril_device *dev = start(TENDRIL_SPEED_FULL);
    if (data_interface(dev) != NULL) {
        uint8_t address = tendril_device_address(dev);
        uint8_t data[64];
        uint8_t got[64];
        fill(data, sizeof(data), 31);
        for (size_t i = 0; i < sizeof(faults) / sizeof(struct fault_case); i++) {
            const struct fault_case *f = &faults[i];
            struct tendril_endpoint *ep = endpoint(dev, f->endpoint);
            bool in = (f->endpoint & TENDRIL_DIR_IN) != 0;
            if (f->endpoint == 0x81) {
                CHECK(run_buffer(endpoint(dev, 0x02), data, sizeof(data), 0) == TENDRIL_OK);
            }
            loop.interrupts_left = f->endpoint == 0x83 ? 1 : 0;
            emu_ohci_inject(&emu, address, f->endpoint & 0x0f, f->cc, 0, f->count);
            int st = run_buffer(ep, in ? got : data, sizeof(data), 0);
            CHECK(st == f->status);
            if (st == TENDRIL_ERR_STALL || st == TENDRIL_ERR_IO || st == TENDRIL_ERR_BABBLE) {
                CHECK(clear_halt(ep) == TENDRIL_OK);
            }
            if (f->status != TENDRIL_OK) {
                CHECK(run_buffer(ep, in ? got : data, sizeof(data), 0) == TENDRIL_OK);
            }
        }
        // On endpoint 0, at the SETUP and at the status stage.
        emu_ohci_inject(&emu, address, 0, EMU_OHCI_CC_STALL, 0, 1);
        uint8_t desc[18];
        int st = get_descriptor(dev, TENDRIL_DT_DEVICE, desc, sizeof(desc), NULL);
        CHECK(st == TENDRIL_ERR_STALL);
        emu_ohci_inject(&emu, address, 0, EMU_OHCI_CC_DATA_UNDERRUN, 0, 1);
        st = get_descriptor(dev, TENDRIL_DT_DEVICE, desc, sizeof(desc), NULL);
        CHECK(st == TENDRIL_ERR_IO);
        emu_ohci_inject(&emu, address, 0, EMU_OHCI_CC_CRC, 2, 3);
        st = get_descriptor(dev, TENDRIL_DT_DEVICE, desc, sizeof(desc), NULL);
        CHECK(st == TENDRIL_ERR_IO);
        st = get_descriptor(dev, TENDRIL_DT_DEVICE, desc, sizeof(desc), NULL);
        CHECK(st == TENDRIL_OK);
    }
    stop();
}

// A halt the device raises retires what was queued behind it, and clearing it
// brings both toggles back to DATA0.
static void halt_queue(void) {
    struct tendril_device *dev = start(TENDRIL_SPEED_FULL);
    if (data_interface(dev) != NULL) {
        struct tendril_endpoint *in = endpoint(dev, 0x81);
        struct tendril_endpoint *out = endpoint(dev, 0x02);
        static uint8_t bufs[3][64];
        struct tendril_transfer xfers[3];
        for (size_t i = 0; i < 3; i++) {
            prepare(&xfers[i], in, bufs[i], sizeof(bufs[i]), 0);
            CHECK(tendril_transfer_submit(&xfers[i]) == TENDRIL_OK);
        }
        emu_ohci_run(&emu, 20);
        uint8_t type = TENDRIL_DIR_OUT | TENDRIL_TYPE_VENDOR;
        CHECK(control(dev, type, MODEL_LOOP_HALT, 0, 0x81, NULL, 0, NULL) == TENDRIL_OK);
        CHECK(wait_xfer(&xfers[0]) == TENDRIL_ERR_STALL);
        CHECK(wait_xfer(&xfers[1]) == TENDRIL_ERR_HALTED);
        CHECK(wait_xfer(&xfers[2]) == TENDRIL_ERR_HALTED);
        CHECK(clear_halt(in) == TENDRIL_OK);
        uint8_t data[64];
        fill(data, sizeof(data), 41);
        CHECK(run_buffer(out, data, sizeof(data), 0) == TENDRIL_OK);
        CHECK(run_buffer(in, bufs[0], sizeof(bufs[0]), 0) == TENDRIL_OK);
        CHECK(memcmp(bufs[0], data, sizeof(data)) == 0);
    }
    stop();
}

// A clear of a halt brings the toggle carry back to DATA0 without changing
// HeadP of a descriptor on its list and not skipped (OHCI 1.0a, 5.2.7.1.3).
static void toggle_reset_in_use(void) {
    struct tendril_device *dev = start(TENDRIL_SPEED_FULL);
    if (data_interface(dev) != NULL) {
        struct tendril_endpoint *out = endpoint(dev, 0x02);
        uint8_t data[64];
        fill(data, sizeof(data), 43);
        CHECK(run_buffer(out, data, sizeof(data), 0) == TENDRIL_OK);
        uint8_t type = TENDRIL_DIR_OUT | TENDRIL_TYPE_VENDOR;
        CHECK(control(dev, type, MODEL_LOOP_HALT, 0, 0x02, NULL, 0, NULL) == TENDRIL_OK);
        CHECK(run_buffer(out, data, sizeof(data), 0) == TENDRIL_ERR_STALL);
        CHECK(clear_halt(out) == TENDRIL_OK);
        CHECK(run_buffer(out, data, sizeof(data), 0) == TENDRIL_OK);
        CHECK(emu.head_writes == 0);
    }
    stop();
}

// Two clears of endpoint 0's halt in a row, whose requests end in the same
// frame, so that the second toggle reset comes while the first would wait:
// both finish.
static void ep0_clears(void) {
    struct tendril_device *dev = start(TENDRIL_SPEED_FULL);
    if (dev != NULL) {
        struct tendril_endpoint *ep0 = tendril_device_ep0(dev);
        struct op ops[] = { { false, 0 }, { false, 0 } };
        for (size_t i = 0; i < sizeof(ops) / sizeof(struct op); i++) {
            CHECK(tendril_endpoint_clear_halt(ep0, op_done, &ops[i]) == TENDRIL_OK);
        }
        for (size_t i = 0; i < sizeof(ops) / sizeof(struct op); i++) {
            CHECK(finish(&ops[i], TENDRIL_OK) == TENDRIL_OK);
        }
        uint8_t desc[18];
        CHECK(get_descriptor(dev, TENDRIL_DT_DEVICE, desc, sizeof(desc), NULL) == TENDRIL_OK);
    }
    stop();
}

// HeadP that a controller gone wrong writes back as each TD retires, or 0.
static uint32_t stray_head;

static void stray_writeback(struct emu_ohci *e, uint32_t ed, uint32_t td, int kind) {
    (void)e;
    (void)td;
    if (kind == EMU_OHCI_WB_TD && stray_head != 0) {
        uint8_t *p = glue_dma_reach("hcd_ohci", ed + 8, 4);
        for (size_t i = 0; i < 4; i++) {
            p[i] = (uint8_t)(stray_head >> (8 * i));
        }
    }
}

// The controller leaves an idle descriptor halted, HeadP pointing at no TD:
// the clear of the halt points it back at the dummy TD, rather than let the
// controller follow what it wrote.
static void stray_head_reset(void) {
    uint8_t *mem = low_memory();
    struct tendril_device *dev = start(TENDRIL_SPEED_FULL);
    if (mem != NULL && data_interface(dev) != NULL) {
        struct tendril_endpoint *out = endpoint(dev, 0x02);
        uint8_t data[64];
        fill(data, sizeof(data), 47);
        // Zeroes, which the controller would take for a TD.
        memset(mem + 0x20000, 0, 64);
        stray_head = (uint32_t)(uintptr_t)(mem + 0x20000) | 1;
        emu.writeback = stray_writeback;
        CHECK(run_buffer(out, data, sizeof(data), 0) == TENDRIL_OK);
        emu.writeback = NULL;
        CHECK(clear_halt(out) == TENDRIL_OK);
        CHECK(run_buffer(out, data, sizeof(data), 0) == TENDRIL_OK);
    }
    stop();
}

static const uint16_t bulk_eps[][4] = {
    { 0x81, TENDRIL_ENDPOINT_XFER_BULK, 64, 0 },
    { 0x02, TENDRIL_ENDPOINT_XFER_BULK, 64, 0 },
    { 0x83, TENDRIL_ENDPOINT_XFER_INT, 10, 1 },
    { 0x04, TENDRIL_ENDPOINT_XFER_INT, 10, 1 }
};

static bool in_calls_reached(void *ctx) {
    return gadget.in_calls >= *(const size_t *)ctx;
}

// Cancellations: of what waits, of one in the middle of a queue, of two at
// once, of a transfer part way through a TD, and of ones the controller has
// already finished or failed before the library looks.
static void cancels(void) {
    gadget_init(&gadget, TENDRIL_SPEED_FULL, bulk_eps, 4);
    struct tendril_device *dev = start_with(&gadget.device);
    if (dev != NULL) {
        struct tendril_endpoint *in = endpoint(dev, 0x81);
        static uint8_t bufs[3][8192];
        struct tendril_transfer xfers[3];
        gadget.in_size = SIZE_MAX;
        prepare(&xfers[0], in, bufs[0], 64, 0);
        CHECK(tendril_transfer_submit(&xfers[0]) == TENDRIL_OK);
        emu_ohci_run(&emu, 10);
        tendril_transfer_cancel(&xfers[0]);
        CHECK(wait_xfer(&xfers[0]) == TENDRIL_ERR_CANCELLED && xfers[0].actual == 0);

        for (size_t i = 0; i < 3; i++) {
            prepare(&xfers[i], in, bufs[i], 64, 0);
            CHECK(tendril_transfer_submit(&xfers[i]) == TENDRIL_OK);
        }
        emu_ohci_run(&emu, 10);
        tendril_transfer_cancel(&xfers[1]);
        CHECK(wait_xfer(&xfers[1]) == TENDRIL_ERR_CANCELLED);
        gadget.in_size = 64;
        CHECK(wait_xfer(&xfers[0]) == TENDRIL_OK && xfers[0].actual == 64);
        CHECK(wait_xfer(&xfers[2]) == TENDRIL_OK && xfers[2].actual == 64);

        gadget.in_size = SIZE_MAX;
        for (size_t i = 0; i < 3; i++) {
            prepare(&xfers[i], in, bufs[i], 64, 0);
            CHECK(tendril_transfer_submit(&xfers[i]) == TENDRIL_OK);
        }
        emu_ohci_run(&emu, 10);
        tendril_transfer_cancel(&xfers[0]);
        tendril_transfer_cancel(&xfers[2]);
        CHECK(wait_xfer(&xfers[0]) == TENDRIL_ERR_CANCELLED);
        CHECK(wait_xfer(&xfers[2]) == TENDRIL_ERR_CANCELLED);
        gadget.in_size = 64;
        CHECK(wait_xfer(&xfers[1]) == TENDRIL_OK);

        // A packet a visit: the first TD done, the second part way, at each
        // toggle; what comes next keeps in step with the device.
        for (size_t extra = 1; extra <= 2; extra++) {
            gadget.in_size = SIZE_MAX - 1;
            emu.td_packets = 1;
            emu.td_budget = 1;
            gadget.in_calls = 0;
            prepare(&xfers[0], in, bufs[0], 8192, 0);
            CHECK(tendril_transfer_submit(&xfers[0]) == TENDRIL_OK);
            size_t calls = 4096 / 64 + extra;
            CHECK(emu_ohci_run_until(&emu, in_calls_reached, &calls, 1000));
            tendril_transfer_cancel(&xfers[0]);
            CHECK(wait_xfer(&xfers[0]) == TENDRIL_ERR_CANCELLED && xfers[0].actual >= 4096);
            emu.td_packets = 0;
            emu.td_budget = 0;
            gadget.in_size = 64;
            CHECK(run_buffer(in, bufs[0], 64, 0) == TENDRIL_OK);
        }

        // A control read cut short in its first TD, cancelled before the
        // library saw it: the TD skipped after it counts for nothing.
        struct tendril_transfer ctl;
        prepare(&ctl, tendril_device_ep0(dev), bufs[1], 8192, 0);
        ctl.setup.request_type = TENDRIL_DIR_IN;
        ctl.setup.request = TENDRIL_REQ_GET_DESCRIPTOR;
        ctl.setup.value = tendril_le16(TENDRIL_DT_CONFIGURATION << 8);
        ctl.setup.length = tendril_le16(8192);
        CHECK(tendril_transfer_submit(&ctl) == TENDRIL_OK);
        emu_ohci_advance(&emu, 5);
        tendril_transfer_cancel(&ctl);
        CHECK(wait_xfer(&ctl) == TENDRIL_ERR_CANCELLED);
        CHECK(ctl.actual == model_config_length(gadget.config));

        // Done before the cancel was seen: it completes as it ended.
        prepare(&xfers[0], in, bufs[0], 64, 0);
        CHECK(tendril_transfer_submit(&xfers[0]) == TENDRIL_OK);
        emu_ohci_advance(&emu, 3);
        tendril_transfer_cancel(&xfers[0]);
        CHECK(wait_xfer(&xfers[0]) == TENDRIL_OK && xfers[0].actual == 64);

        // Stalled before a cancel behind it was seen.
        gadget.in_size = SIZE_MAX;
        for (size_t i = 0; i < 2; i++) {
            prepare(&xfers[i], in, bufs[i], 64, 0);
            CHECK(tendril_transfer_submit(&xfers[i]) == TENDRIL_OK);
        }
        emu_ohci_run(&emu, 5);
        emu_ohci_inject(&emu, tendril_device_address(dev), 1, EMU_OHCI_CC_STALL, 0, 1);
        emu_ohci_advance(&emu, 3);
        tendril_transfer_cancel(&xfers[1]);
        CHECK(wait_xfer(&xfers[0]) == TENDRIL_ERR_STALL);
        CHECK(wait_xfer(&xfers[1]) == TENDRIL_ERR_CANCELLED);
        CHECK(clear_halt(in) == TENDRIL_OK);
        gadget.in_size = 64;
        CHECK(run_buffer(in, bufs[0], 64, 0) == TENDRIL_OK);
    }
    stop();
}

// A transfer cancelled part way through a TD reports what that TD moved too,
// which the core copies back from a bounce buffer.
static void cancel_part_way_actual(void) {
    gadget_init(&gadget, TENDRIL_SPEED_FULL, bulk_eps, 4);
    struct tendril_device *dev = start_with(&gadget.device);
    if (dev != NULL) {
        static uint8_t buf[8192];
        struct tendril_transfer xfer;
        gadget.in_size = SIZE_MAX - 1;
        emu.td_packets = 1;
        emu.td_budget = 1;
        prepare(&xfer, endpoint(dev, 0x81), buf, sizeof(buf), 0);
        CHECK(tendril_transfer_submit(&xfer) == TENDRIL_OK);
        size_t calls = 4096 / 64 + 3;
        CHECK(emu_ohci_run_until(&emu, in_calls_reached, &calls, 1000));
        tendril_transfer_cancel(&xfer);
        CHECK(wait_xfer(&xfer) == TENDRIL_ERR_CANCELLED);
        CHECK(xfer.actual == gadget.in_calls * 64);
        CHECK(buf[4096] == (uint8_t)0x81 && buf[4097] == (uint8_t)0x82);
    }
    stop();
}

static const uint16_t interrupt_eps[][4] = {
    { 0x81, TENDRIL_ENDPOINT_XFER_INT, 8, 1 },
    { 0x82, TENDRIL_ENDPOINT_XFER_INT, 8, 2 },
    { 0x83, TENDRIL_ENDPOINT_XFER_INT, 8, 4 },
    { 0x84, TENDRIL_ENDPOINT_XFER_INT, 8, 8 },
    { 0x85, TENDRIL_ENDPOINT_XFER_INT, 8, 16 },
    { 0x86, TENDRIL_ENDPOINT_XFER_INT, 8, 32 },
    { 0x87, TENDRIL_ENDPOINT_XFER_INT, 8, 64 },
    { 0x88, TENDRIL_ENDPOINT_XFER_INT, 8, 255 },
    { 0x09, TENDRIL_ENDPOINT_XFER_INT, 10, 1 }
};

// Interrupt endpoints of every interval, served at their levels of the tree,
// and one whose packets do not divide a TD.
static void interrupt_levels(void) {
    gadget_init(&gadget, TENDRIL_SPEED_FULL, interrupt_eps, 9);
    struct tendril_device *dev = start_with(&gadget.device);
    if (dev != NULL) {
        gadget.in_size = 8;
        for (size_t i = 0; i < 8; i++) {
            uint8_t report[8];
            uint64_t before = glue_time();
            CHECK(run_buffer(endpoint(dev, interrupt_eps[i][0]), report, 8, 0) == TENDRIL_OK);
            // Served within its interval, rounded down to a power of two.
            size_t ms = interrupt_eps[i][3] < 32 ? interrupt_eps[i][3] : 32;
            CHECK(glue_time() - before <= (uint64_t)(ms + 2) * 1000000);
        }
        static uint8_t data[8192];
        fill(data, sizeof(data), 51);
        gadget.out_bytes = 0;
        CHECK(run_buffer(endpoint(dev, 0x09), data, sizeof(data), 0) == TENDRIL_OK);
        CHECK(gadget.out_bytes == sizeof(data));
    }
    stop();
}

// Unplugged with transfers outstanding on every kind of endpoint.
static void unplug_busy(void) {
    struct tendril_device *dev = start(TENDRIL_SPEED_FULL);
    if (data_interface(dev) != NULL) {
        static uint8_t bufs[3][64];
        struct tendril_transfer xfers[3];
        static const uint8_t eps[] = { 0x81, 0x83, 0x81 };
        for (size_t i = 0; i < 3; i++) {
            prepare(&xfers[i], endpoint(dev, eps[i]), bufs[i], 64, 0);
            CHECK(tendril_transfer_submit(&xfers[i]) == TENDRIL_OK);
        }
        emu_ohci_run(&emu, 20);
        emu_ohci_plug(&emu, 1, NULL);
        for (size_t i = 0; i < 3; i++) {
            CHECK(wait_xfer(&xfers[i]) != TENDRIL_OK);
        }
        emu_ohci_run(&emu, 2000);
        CHECK(tendril_hc_port_device(emu.hc, 1) == NULL);
        // And back.
        emu_ohci_plug(&emu, 1, &loop.device);
        CHECK(emu_ohci_settle(&emu, 10000));
        CHECK(tendril_hc_port_device(emu.hc, 1) != NULL);
    }
    stop();
}

// Configurations and alternate settings come and go, taking descriptors off
// the control and bulk lists while those run.
static void reconfigure(void) {
    struct tendril_device *dev = start(TENDRIL_SPEED_FULL);
    if (data_interface(dev) != NULL) {
        uint8_t data[64];
        fill(data, sizeof(data), 61);
        CHECK(run_buffer(endpoint(dev, 0x02), data, sizeof(data), 0) == TENDRIL_OK);
        struct op op = { false, 0 };
        int st = tendril_device_set_configuration(dev, 2, op_done, &op);
        CHECK(finish(&op, st) == TENDRIL_OK && loop.device.configuration == 2);
        op.done = false;
        st = tendril_device_set_configuration(dev, 0, op_done, &op);
        CHECK(finish(&op, st) == TENDRIL_OK);
        op.done = false;
        st = tendril_device_set_configuration(dev, 1, op_done, &op);
        CHECK(finish(&op, st) == TENDRIL_OK);
        CHECK(data_interface(dev) != NULL);
        CHECK(run_buffer(endpoint(dev, 0x02), data, sizeof(data), 0) == TENDRIL_OK);
        uint8_t got[64];
        CHECK(run_buffer(endpoint(dev, 0x81), got, sizeof(got), 0) == TENDRIL_OK);
        CHECK(memcmp(got, data, sizeof(data)) == 0);
    }
    stop();
}

static const uint16_t iso_eps[][4] = {
    { 0x81, TENDRIL_ENDPOINT_XFER_ISOC, 1023, 1 },
    { 0x02, TENDRIL_ENDPOINT_XFER_ISOC, 1023, 1 },
    { 0x83, TENDRIL_ENDPOINT_XFER_ISOC, 64, 3 }
};

#define ISO_PACKETS 64

struct iso {
    struct tendril_transfer xfer;
    struct tendril_iso_packet packets[ISO_PACKETS];
};

// An isochronous transfer as soon as possible of the packets of `lengths`,
// back to back in `buf`, or of `count` packets of `length` where `lengths` is
// NULL.
static void prepare_iso(
    struct iso *iso,
    struct tendril_endpoint *ep,
    uint8_t *buf,
    const size_t *lengths,
    size_t count,
    size_t length
) {
    size_t total = 0;
    tendril_transfer_init(&iso->xfer, ep);
    for (size_t i = 0; i < count; i++) {
        iso->packets[i].length = lengths != NULL ? lengths[i] : length;
        total += iso->packets[i].length;
    }
    iso->xfer.buffer = buf;
    iso->xfer.length = total;
    iso->xfer.num_iso_packets = count;
    iso->xfer.iso_packets = iso->packets;
    iso->xfer.flags = TENDRIL_XFER_ISO_ASAP;
    iso->xfer.timeout_ms = 5000;
}

static size_t packets_with(const struct iso *iso, int status) {
    size_t n = 0;
    for (size_t i = 0; i < iso->xfer.num_iso_packets; i++) {
        n += iso->packets[i].status == status ? 1 : 0;
    }
    return n;
}

// Whether each IN packet holds the gadget's pattern, `size` bytes of it.
static bool iso_pattern(const struct iso *iso, size_t size) {
    const uint8_t *p = iso->xfer.buffer;
    for (size_t i = 0; i < iso->xfer.num_iso_packets; i++) {
        size_t n = iso->packets[i].length < size ? iso->packets[i].length : size;
        if (iso->packets[i].actual != n) {
            return false;
        }
        for (size_t b = 0; b < n; b++) {
            if (p[b] != (uint8_t)(0x81 + b)) {
                return false;
            }
        }
        p += iso->packets[i].length;
    }
    return true;
}

// Isochronous transfers both ways, short packets, transfers back to back and
// at a frame of their own, frames refused, and an endpoint served every fourth
// frame.
static void iso_transfers(void) {
    gadget_init(&gadget, TENDRIL_SPEED_FULL, iso_eps, 3);
    struct tendril_device *dev = start_with(&gadget.device);
    if (dev != NULL) {
        static uint8_t buf[4][16384];
        static struct iso isos[4];
        struct tendril_endpoint *in = endpoint(dev, 0x81);
        struct tendril_endpoint *out = endpoint(dev, 0x02);
        gadget.in_size = 1023;
        prepare_iso(&isos[0], in, buf[0], NULL, 10, 192);
        CHECK(run(&isos[0].xfer) == TENDRIL_OK && isos[0].xfer.actual == 1920);
        CHECK(packets_with(&isos[0], TENDRIL_OK) == 10 && iso_pattern(&isos[0], 192));
        gadget.in_size = 100;
        prepare_iso(&isos[0], in, buf[0], NULL, 4, 192);
        CHECK(run(&isos[0].xfer) == TENDRIL_OK && iso_pattern(&isos[0], 100));
        gadget.out_bytes = 0;
        prepare_iso(&isos[0], out, buf[0], NULL, 10, 192);
        CHECK(run(&isos[0].xfer) == TENDRIL_OK && isos[0].xfer.actual == 1920);
        CHECK(gadget.out_bytes == 1920 && packets_with(&isos[0], TENDRIL_OK) == 10);

        // Back to back, each starting where the last ends.
        for (size_t i = 0; i < 3; i++) {
            prepare_iso(&isos[i], in, buf[i], NULL, 10, 64);
            CHECK(tendril_transfer_submit(&isos[i].xfer) == TENDRIL_OK);
        }
        for (size_t i = 0; i < 3; i++) {
            CHECK(wait_xfer(&isos[i].xfer) == TENDRIL_OK);
        }
        CHECK(isos[1].xfer.start_frame == isos[0].xfer.start_frame + 10);
        CHECK(isos[2].xfer.start_frame == isos[1].xfer.start_frame + 10);

        // Queued work done but not yet seen: the next starts afresh. One
        // placed earlier than the end of what is queued leaves that end.
        prepare_iso(&isos[0], in, buf[0], NULL, 2, 64);
        CHECK(tendril_transfer_submit(&isos[0].xfer) == TENDRIL_OK);
        emu_ohci_advance(&emu, 20);
        prepare_iso(&isos[1], in, buf[1], NULL, 10, 64);
        CHECK(tendril_transfer_submit(&isos[1].xfer) == TENDRIL_OK);
        prepare_iso(&isos[2], in, buf[2], NULL, 2, 64);
        isos[2].xfer.flags = 0;
        isos[2].xfer.start_frame = isos[1].xfer.start_frame + 2;
        CHECK(tendril_transfer_submit(&isos[2].xfer) == TENDRIL_OK);
        for (size_t i = 0; i < 3; i++) {
            CHECK(wait_xfer(&isos[i].xfer) == TENDRIL_OK);
        }
        CHECK(isos[1].xfer.start_frame - isos[0].xfer.start_frame >= 20);
        CHECK(clear_halt(in) == TENDRIL_OK);

        // At a frame of their own, or refused.
        uint32_t frame = tendril_hc_frame_number(emu.hc);
        prepare_iso(&isos[0], in, buf[0], NULL, 5, 64);
        isos[0].xfer.flags = 0;
        isos[0].xfer.start_frame = frame + 20;
        CHECK(run(&isos[0].xfer) == TENDRIL_OK && isos[0].xfer.start_frame == frame + 20);
        frame = tendril_hc_frame_number(emu.hc);
        isos[0].xfer.start_frame = frame - 1;
        CHECK(tendril_transfer_submit(&isos[0].xfer) == TENDRIL_ERR_MISSED);
        isos[0].xfer.start_frame = frame + 0x9000;
        CHECK(tendril_transfer_submit(&isos[0].xfer) == TENDRIL_ERR_MISSED);

        // A packet every fourth frame.
        frame = tendril_hc_frame_number(emu.hc);
        gadget.in_size = 64;
        prepare_iso(&isos[0], endpoint(dev, 0x83), buf[0], NULL, 5, 64);
        CHECK(run(&isos[0].xfer) == TENDRIL_OK && packets_with(&isos[0], TENDRIL_OK) == 5);
        CHECK(tendril_hc_frame_number(emu.hc) - frame >= 16);
    }
    stop();
}

// Packets laid across a page boundary, too many to fit one ITD's two pages,
// and packets of no data after data ending a page, and alone.
static void iso_layouts(void) {
    static const size_t ends_page[] = { 64, 64, 0, 0 };
    static const size_t fills_page[] = { 64, 64 };
    static const size_t zeros[] = { 0, 0, 0, 0 };
    static const size_t two_pages[] = { 1000, 24, 1000, 1000, 1000, 1000, 96, 0 };
    // Mapped a page at a time, the buffers keep their offsets in their pages
    // on the bus, which the layouts below are about.
    glue_map_split(4096);
    uint8_t *mem = low_memory();
    gadget_init(&gadget, TENDRIL_SPEED_FULL, iso_eps, 3);
    struct tendril_device *dev = start_with(&gadget.device);
    if (mem != NULL && dev != NULL) {
        static struct iso iso;
        struct tendril_endpoint *in = endpoint(dev, 0x81);
        gadget.in_size = 1023;
        prepare_iso(&iso, in, mem + 0x0f00, NULL, 8, 64);
        CHECK(run(&iso.xfer) == TENDRIL_OK && iso_pattern(&iso, 64));
        prepare_iso(&iso, in, mem + 0x2f80, ends_page, 4, 0);
        CHECK(run(&iso.xfer) == TENDRIL_OK && iso_pattern(&iso, 1023));
        prepare_iso(&iso, in, mem + 0x2f80, fills_page, 2, 0);
        CHECK(run(&iso.xfer) == TENDRIL_OK && iso_pattern(&iso, 1023));
        prepare_iso(&iso, in, mem + 0x5000, zeros, 4, 0);
        CHECK(run(&iso.xfer) == TENDRIL_OK && iso_pattern(&iso, 1023));
        prepare_iso(&iso, in, mem + 0x6c00, two_pages, 8, 0);
        CHECK(run(&iso.xfer) == TENDRIL_OK && iso_pattern(&iso, 1023));
        prepare_iso(&iso, in, mem + 0x9010, NULL, 8, 1023);
        CHECK(run(&iso.xfer) == TENDRIL_OK && iso_pattern(&iso, 1023));
        gadget.out_bytes = 0;
        prepare_iso(&iso, endpoint(dev, 0x02), mem + 0x0f00, NULL, 8, 64);
        CHECK(run(&iso.xfer) == TENDRIL_OK && gadget.out_bytes == 512);
    }
    stop();
}

// Isochronous transfers cancelled, finished before a cancel was seen, served
// too late, and with packets that fail.
static void iso_faults(void) {
    uint8_t *mem = low_memory();
    gadget_init(&gadget, TENDRIL_SPEED_FULL, iso_eps, 3);
    struct tendril_device *dev = start_with(&gadget.device);
    if (mem != NULL && dev != NULL) {
        static uint8_t buf[3][4096];
        static struct iso isos[3];
        struct tendril_endpoint *in = endpoint(dev, 0x81);
        gadget.in_size = 64;
        uint32_t frame = tendril_hc_frame_number(emu.hc);
        for (size_t i = 0; i < 3; i++) {
            prepare_iso(&isos[i], in, buf[i], NULL, 4, 64);
            isos[i].xfer.flags = 0;
            isos[i].xfer.start_frame = frame + 50 + 10 * (uint32_t)i;
            CHECK(tendril_transfer_submit(&isos[i].xfer) == TENDRIL_OK);
        }
        emu_ohci_run(&emu, 5);
        tendril_transfer_cancel(&isos[1].xfer);
        CHECK(wait_xfer(&isos[1].xfer) == TENDRIL_ERR_CANCELLED);
        tendril_transfer_cancel(&isos[0].xfer);
        CHECK(wait_xfer(&isos[0].xfer) == TENDRIL_ERR_CANCELLED);
        CHECK(wait_xfer(&isos[2].xfer) == TENDRIL_OK && packets_with(&isos[2], TENDRIL_OK) == 4);

        prepare_iso(&isos[0], in, buf[0], NULL, 2, 64);
        CHECK(tendril_transfer_submit(&isos[0].xfer) == TENDRIL_OK);
        emu_ohci_advance(&emu, 10);
        tendril_transfer_cancel(&isos[0].xfer);
        CHECK(wait_xfer(&isos[0].xfer) == TENDRIL_OK && packets_with(&isos[0], TENDRIL_OK) == 2);

        // Too late: the frames went by with the periodic list unserved.
        emu.skip_periodic = 40;
        prepare_iso(&isos[0], in, mem + 0x0f80, NULL, 8, 64);
        CHECK(run(&isos[0].xfer) == TENDRIL_OK);
        CHECK(packets_with(&isos[0], TENDRIL_ERR_MISSED) == 8);

        uint8_t address = tendril_device_address(dev);
        emu_ohci_inject(&emu, address, 1, EMU_OHCI_CC_CRC, 1, 1);
        emu_ohci_inject(&emu, address, 1, EMU_OHCI_CC_BUFFER_OVERRUN, 2, 1);
        emu_ohci_inject(&emu, address, 1, EMU_OHCI_CC_STALL, 3, 1);
        prepare_iso(&isos[0], in, buf[0], NULL, 8, 64);
        CHECK(run(&isos[0].xfer) == TENDRIL_OK);
        CHECK(isos[0].packets[1].status == TENDRIL_ERR_IO);
        CHECK(isos[0].packets[2].status == TENDRIL_ERR_OVERRUN);
        CHECK(isos[0].packets[3].status == TENDRIL_ERR_STALL);
        CHECK(packets_with(&isos[0], TENDRIL_OK) == 5);

        // The controller fails with a transfer queued.
        prepare_iso(&isos[0], in, buf[0], NULL, 4, 64);
        isos[0].xfer.flags = 0;
        isos[0].xfer.start_frame = tendril_hc_frame_number(emu.hc) + 100;
        CHECK(tendril_transfer_submit(&isos[0].xfer) == TENDRIL_OK);
        emu_ohci_fail(&emu);
        CHECK(wait_xfer(&isos[0].xfer) == TENDRIL_ERR_NO_DEVICE);
        CHECK(emu_ohci_settle(&emu, 10000));
    }
    stop();
}

// Packets of no data inside a page: one in the middle of the data, and one
// ending it where the data ends part way into a page. That one must start at
// BufferEnd + 1 (OHCI 1.0a, 4.3.2.3.1), and the packet before it end there.
static void iso_empty_inside(void) {
    static const size_t inside[] = { 64, 0, 64, 0 };
    uint8_t *mem = low_memory();
    gadget_init(&gadget, TENDRIL_SPEED_FULL, iso_eps, 3);
    struct tendril_device *dev = start_with(&gadget.device);
    if (mem != NULL && dev != NULL) {
        static struct iso iso;
        gadget.in_size = 1023;
        prepare_iso(&iso, endpoint(dev, 0x81), mem + 0x4100, inside, 4, 0);
        CHECK(run(&iso.xfer) == TENDRIL_OK && iso_pattern(&iso, 1023));
    }
    stop();
}

// Twenty endpoints: more descriptors than the first block of the pool holds.
static const uint16_t many_eps[][4] = {
    { 0x81, TENDRIL_ENDPOINT_XFER_BULK, 64, 0 },
    { 0x02, TENDRIL_ENDPOINT_XFER_BULK, 64, 0 },
    { 0x83, TENDRIL_ENDPOINT_XFER_ISOC, 192, 1 },
    { 0x04, TENDRIL_ENDPOINT_XFER_ISOC, 192, 1 },
    { 0x85, TENDRIL_ENDPOINT_XFER_BULK, 64, 0 },
    { 0x86, TENDRIL_ENDPOINT_XFER_BULK, 64, 0 },
    { 0x87, TENDRIL_ENDPOINT_XFER_BULK, 64, 0 },
    { 0x88, TENDRIL_ENDPOINT_XFER_BULK, 64, 0 },
    { 0x89, TENDRIL_ENDPOINT_XFER_BULK, 64, 0 },
    { 0x8a, TENDRIL_ENDPOINT_XFER_BULK, 64, 0 },
    { 0x8b, TENDRIL_ENDPOINT_XFER_BULK, 64, 0 },
    { 0x8c, TENDRIL_ENDPOINT_XFER_BULK, 64, 0 },
    { 0x8d, TENDRIL_ENDPOINT_XFER_BULK, 64, 0 },
    { 0x8e, TENDRIL_ENDPOINT_XFER_BULK, 64, 0 },
    { 0x8f, TENDRIL_ENDPOINT_XFER_BULK, 64, 0 },
    { 0x05, TENDRIL_ENDPOINT_XFER_BULK, 64, 0 },
    { 0x06, TENDRIL_ENDPOINT_XFER_BULK, 64, 0 },
    { 0x07, TENDRIL_ENDPOINT_XFER_INT, 64, 1 },
    { 0x08, TENDRIL_ENDPOINT_XFER_INT, 64, 1 },
    { 0x09, TENDRIL_ENDPOINT_XFER_INT, 64, 1 }
};

#define HELD 80

// Each allocation from the controller's start to its removal failing in turn,
// with a device enumerated meanwhile. The device is not unplugged first, which
// device_free_no_memory() covers.
static void allocations(void) {
    for (size_t k = 1; k < 2000; k++) {
        gadget_init(&gadget, TENDRIL_SPEED_FULL, many_eps, 20);
        emu_ohci_init(&emu, 2);
        emu_ohci_plug(&emu, 1, &gadget.device);
        size_t base = glue_allocations();
        glue_fail_alloc(k);
        struct tendril_hc_config config = { 0 };
        if (emu_ohci_add(&emu, &config) == TENDRIL_OK) {
            emu_ohci_run(&emu, 1500);
            emu_ohci_remove(&emu);
        }
        bool hit = glue_allocations() - base >= k;
        glue_fail_alloc(0);
        CHECK(glue_outstanding() == 0);
        CHECK(emu.faults == 0);
        if (!hit) {
            break;
        }
    }
}

// With `held` transfers holding descriptors, the next allocation fails.
static int submit_failing(struct tendril_transfer *xfer) {
    glue_fail_alloc(1);
    int st = tendril_transfer_submit(xfer);
    glue_fail_alloc(0);
    if (st == TENDRIL_OK) {
        st = wait_xfer(xfer);
    }
    return st;
}

static void cancel_held(struct tendril_transfer *held, size_t count) {
    for (size_t i = 0; i < count; i++) {
        tendril_transfer_cancel(&held[i]);
    }
    for (size_t i = 0; i < count; i++) {
        CHECK(wait_xfer(&held[i]) == TENDRIL_ERR_CANCELLED);
    }
}

// The pools of descriptors run out at each point of a submission: as every
// count of them is held by transfers waiting, one more transfer finds the pool
// empty at its dummy, at a TD of its data, or at its status stage.
static void pool_exhaustion(void) {
    uint8_t *mem = low_memory();
    gadget_init(&gadget, TENDRIL_SPEED_FULL, many_eps, 20);
    struct tendril_device *dev = start_with(&gadget.device);
    if (mem != NULL && dev != NULL) {
        static struct tendril_transfer held[HELD];
        static struct iso isos[HELD + 1];
        struct tendril_endpoint *in = endpoint(dev, 0x81);
        struct tendril_endpoint *iso_in = endpoint(dev, 0x83);
        struct tendril_transfer xfer;
        for (size_t m = 0; m < HELD; m++) {
            gadget.in_size = SIZE_MAX;
            for (size_t i = 0; i < m; i++) {
                prepare(&held[i], in, mem + 64 * i, 64, 0);
                CHECK(tendril_transfer_submit(&held[i]) == TENDRIL_OK);
            }
            prepare(&xfer, tendril_device_ep0(dev), mem + 0x10000, 8192, 0);
            xfer.setup.request_type = TENDRIL_DIR_IN;
            xfer.setup.request = TENDRIL_REQ_GET_DESCRIPTOR;
            xfer.setup.value = tendril_le16(TENDRIL_DT_CONFIGURATION << 8);
            xfer.setup.length = tendril_le16(8192);
            int st = submit_failing(&xfer);
            CHECK(st == TENDRIL_OK || st == TENDRIL_ERR_NO_MEMORY);
            prepare(&xfer, endpoint(dev, 0x02), mem + 0x20000, 12288, 0);
            st = submit_failing(&xfer);
            CHECK(st == TENDRIL_OK || st == TENDRIL_ERR_NO_MEMORY);
            cancel_held(held, m);

            uint32_t frame = tendril_hc_frame_number(emu.hc) + 500;
            for (size_t i = 0; i < m; i++) {
                prepare_iso(&isos[i], iso_in, mem + 0x40000 + 192 * i, NULL, 1, 192);
                isos[i].xfer.flags = 0;
                isos[i].xfer.start_frame = frame + (uint32_t)i;
                CHECK(tendril_transfer_submit(&isos[i].xfer) == TENDRIL_OK);
            }
            prepare_iso(&isos[m], iso_in, mem + 0x50000, NULL, 16, 192);
            isos[m].xfer.flags = 0;
            isos[m].xfer.start_frame = frame + HELD;
            glue_fail_alloc(1);
            st = tendril_transfer_submit(&isos[m].xfer);
            glue_fail_alloc(0);
            CHECK(st == TENDRIL_OK || st == TENDRIL_ERR_NO_MEMORY);
            size_t count = st == TENDRIL_OK ? m + 1 : m;
            for (size_t i = 0; i < count; i++) {
                tendril_transfer_cancel(&isos[i].xfer);
            }
            for (size_t i = 0; i < count; i++) {
                CHECK(wait_xfer(&isos[i].xfer) == TENDRIL_ERR_CANCELLED);
            }
        }
    }
    stop();
}

// A device unplugged as an allocation fails: its endpoint descriptors are
// freed only once the controller is done with them, before the device.
static void device_free_no_memory(void) {
    struct tendril_device *dev = start(TENDRIL_SPEED_FULL);
    if (data_interface(dev) != NULL) {
        glue_fail_alloc(1);
        emu_ohci_plug(&emu, 1, NULL);
        emu_ohci_run(&emu, 300);
        glue_fail_alloc(0);
        CHECK(tendril_hc_port_device(emu.hc, 1) == NULL);
    }
    stop();
}

static const struct check_case cases[] = {
    { "enumerate", enumerate },
    { "low_speed", low_speed },
    { "hub_tree", hub_tree },
    { "bulk_shapes", bulk_shapes },
    { "buffer_layouts", buffer_layouts },
    { "control_shapes", control_shapes },
    { "condition_codes", condition_codes },
    { "halt_queue", halt_queue },
    { "toggle_reset_in_use", toggle_reset_in_use },
    { "ep0_clears", ep0_clears },
    { "stray_head_reset", stray_head_reset },
    { "cancels", cancels },
    { "cancel_part_way_actual", cancel_part_way_actual },
    { "interrupt_levels", interrupt_levels },
    { "unplug_busy", unplug_busy },
    { "reconfigure", reconfigure },
    { "iso_transfers", iso_transfers },
    { "iso_layouts", iso_layouts },
    { "iso_faults", iso_faults },
    { "iso_empty_inside", iso_empty_inside },
    { "allocations", allocations },
    { "pool_exhaustion", pool_exhaustion },
    { "device_free_no_memory", device_free_no_memory }
};

int main(int argc, char **argv) {
    size_t count = sizeof(cases) / sizeof(struct check_case);
    return check_main_iommu(argc, argv, cases, count, IOMMU);
}
