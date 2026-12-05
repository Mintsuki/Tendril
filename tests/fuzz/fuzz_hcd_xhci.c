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

// The xHCI driver over its emulated controller, which gives the driver what
// the fuzzer chooses: the controller's PCI identity, capability registers, and
// extended capabilities, then, as a sequence of operations, devices and hubs
// (of one TT or one for each port, and slow to answer) plugged in and out with
// transfers and streams in flight, more transfers at once than their rings
// hold and larger ones than fit in them, operations repeated until the rings
// go round, commands and transfers that end with any code, events of any kind,
// port changes, registers that read as anything, output contexts too, and
// controllers that halt, fail, go, or stop without a word. Everything is
// unplugged at the end and the controller removed, which must complete every
// transfer and operation and give everything back; and where the controller
// kept to the specification throughout, the emulator must have seen the driver
// break none of its rules.

#include <stdalign.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <tendril/glue.h>
#include <tendril/spec.h>
#include <tendril/tendril.h>
#include <host/emu_xhci.h>
#include <host/glue.h>
#include <host/model.h>
#include <host/model_loop.h>

// Models: vendor devices and a loopback device, then a USB 2.0 hub and a
// SuperSpeed one, with ports for the others.
#define DEVS 3
#define LEAVES (DEVS + 1)
#define HUB_HS LEAVES
#define HUB_SS (LEAVES + 1)
#define MODELS (LEAVES + 2)
#define HUB_PORTS 4
#define DEV_EPS 6

#define STEPS 96
// The transfers submit() and cancel() pick, then those of a flood, then a big
// one, longer than any ring holds or of more packets than one has room for.
#define XFERS 8
#define FLOOD 64
#define BIG (XFERS + FLOOD)
#define SLOTS (BIG + 1)
#define XFER_BYTES 65536
#define BIG_BYTES ((size_t)16 << 20)
#define ISO_PACKETS 32
#define BIG_PACKETS 1100
// What the operations that repeat others, flood, and make big transfers may
// add to an input's work: a step repeated takes 1, and a transfer 1 for each
// 64 KiB it moves and 1 more.
#define WORK 4096
// The operations of more(), hub_op(), and events naming TRBs by the byte take
// operation bytes of their own, ones that inputs of the corpus all but never
// held, so that they keep their meaning.
#define OP_MORE 0xa5
#define OP_HUB 0xb4
#define OP_EVENT 0x88
#define PENDING 16
#define HOOKS 4
// The fake time an input may run for, in ms.
#define RUN_MS 5000

// Where a model is plugged: nowhere, a root port, or a hub's port.
#define NOWHERE 0
#define IN_HUB 0x100

struct xfer_slot {
    struct tendril_transfer xfer;
    struct tendril_iso_packet *packets;
    bool busy;
    // The transfer's buffer, mapped by the fuzzer for TENDRIL_XFER_DMA.
    uint8_t *data;
    size_t size;
    bool mapped;
    int dir;
    uint8_t *buf;
    size_t room;
};

struct pending {
    bool busy;
    // A change of configuration or alternate setting.
    bool change;
    char text[64];
};

// A register whose reads come back with bits flipped, `reads` more times.
struct hook {
    uint32_t offset;
    uint32_t flip;
    size_t reads;
};

struct world {
    struct emu_xhci emu;
    struct tendril_hc *hc;
    struct emu_xhci_dev devs[DEVS];
    struct model_loop loop;
    struct model_hub hub;
    struct emu_xhci_ss_hub ss_hub;
    struct model_device *models[MODELS];
    uint16_t where[MODELS];
    struct xfer_slot xfers[SLOTS];
    struct pending pending[PENDING];
    struct hook hooks[HOOKS];
    // A change of configuration or alternate setting is under way, which no
    // other operation or transfer may overlap: the core lets two changes run
    // on one interface at once, the second dropping endpoints that the first
    // frees as it ends, and takes transfers and operations on the endpoints
    // that a change frees.
    bool changing;
    size_t streams;
    size_t start_fails;
    uint64_t ran_ms;
    size_t work;
    bool repeating;
    bool hub_holds;
    // Nothing the controller did went outside the specification.
    bool pristine;
};

static struct world w;
// The transfers' buffers and packets, kept out of what each run clears. Each
// buffer starts half way into 64 KiB of memory aligned to its size, so that
// the input decides where a transfer meets a page or a 64 KiB boundary, and so
// how many TRBs it takes.
static alignas(65536) uint8_t bufs[BIG + 1][XFER_BYTES];
static struct tendril_iso_packet packets[BIG][ISO_PACKETS];
static alignas(65536) uint8_t big_buf[BIG_BYTES];
static struct tendril_iso_packet big_packets[BIG_PACKETS];

struct input {
    const uint8_t *data;
    size_t size;
    size_t pos;
};

static struct input in;

static uint8_t next8(void) {
    return in.pos < in.size ? in.data[in.pos++] : 0;
}

static uint16_t next16(void) {
    uint16_t lo = next8();
    return (uint16_t)(lo | (uint16_t)next8() << 8);
}

static uint32_t next32(void) {
    uint32_t lo = next16();
    return lo | (uint32_t)next16() << 16;
}

static void fail(const char *what) {
    fprintf(stderr, "fuzz_hcd_xhci: %s\n", what);
    abort();
}

// Operations

static void pending_done(void *ctx, int status) {
    struct pending *p = ctx;
    if (!p->busy) {
        fail("an operation completed that was not under way");
    }
    if (status < TENDRIL_OK || status > TENDRIL_ERR_RESET) {
        fail("an operation completed with an unknown status");
    }
    p->busy = false;
    if (p->change) {
        w.changing = false;
    }
}

static struct pending *pending_take(void) {
    for (size_t i = 0; i < PENDING; i++) {
        if (!w.pending[i].busy) {
            w.pending[i].busy = true;
            return &w.pending[i];
        }
    }
    return NULL;
}

// An operation started, or not, with `st`: one that did not start is never
// completed.
static void pending_started(struct pending *p, int st) {
    if (st != TENDRIL_OK) {
        p->busy = false;
        if (p->change) {
            w.changing = false;
        }
    }
}

// Devices

static uint8_t root_ports(void) {
    size_t n = w.hc == NULL ? 0 : tendril_hc_num_ports(w.hc);
    return (uint8_t)(n < EMU_XHCI_PORTS ? n : EMU_XHCI_PORTS);
}

// The devices present, those behind each hub after it.
static size_t present(struct tendril_device **devs) {
    size_t n = 0;
    for (size_t p = 1; p <= root_ports(); p++) {
        struct tendril_device *dev = tendril_hc_port_device(w.hc, (uint8_t)p);
        if (dev == NULL) {
            continue;
        }
        devs[n++] = dev;
        for (size_t q = 1; q <= tendril_device_num_ports(dev) && q <= HUB_PORTS; q++) {
            struct tendril_device *child = tendril_device_child(dev, (uint8_t)q);
            if (child != NULL) {
                devs[n++] = child;
            }
        }
    }
    return n;
}

static struct tendril_device *pick_device(uint8_t pick) {
    struct tendril_device *devs[EMU_XHCI_PORTS * (1 + HUB_PORTS)];
    size_t n = present(devs);
    return n == 0 ? NULL : devs[pick % n];
}

// Endpoint 0, or an endpoint of interface 0 as it is now.
static struct tendril_endpoint *pick_endpoint(struct tendril_device *dev, uint8_t pick) {
    struct tendril_interface *intf = tendril_device_find_interface(dev, 0);
    size_t n = intf == NULL ? 0 : tendril_interface_num_endpoints(intf);
    if (n == 0 || pick % (n + 1) == n) {
        return NULL;
    }
    return tendril_interface_endpoint(intf, pick % (n + 1));
}

static bool superspeed(size_t m) {
    return w.models[m]->speed >= TENDRIL_SPEED_SUPER;
}

static uint8_t pick_port(uint8_t pick) {
    return w.emu.num_ports == 0 ? 0 : (uint8_t)(1 + pick % w.emu.num_ports);
}

static void plug_root(uint8_t arg, uint8_t pick) {
    size_t m = (size_t)arg % MODELS;
    uint8_t port = pick_port(pick);
    if (port == 0 || w.emu.ports[port - 1].model != NULL || w.where[m] != NOWHERE) {
        return;
    }
    // A device on a port of another kind is outside the specification.
    if (superspeed(m) != w.emu.ports[port - 1].usb3) {
        if ((arg & 0x80) == 0) {
            return;
        }
        w.pristine = false;
    }
    w.where[m] = port;
    emu_xhci_plug(&w.emu, port, w.models[m]);
}

static void unplug_root(uint8_t pick) {
    uint8_t port = pick_port(pick);
    if (port == 0) {
        return;
    }
    for (size_t m = 0; m < MODELS; m++) {
        if (w.where[m] == port) {
            w.where[m] = NOWHERE;
        }
    }
    emu_xhci_plug(&w.emu, port, NULL);
}

static struct model_hub *hub_of(size_t h) {
    return h == 0 ? &w.hub : &w.ss_hub.hub;
}

static void plug_hub(uint8_t arg, uint8_t port) {
    size_t m = (size_t)arg % LEAVES;
    size_t h = (arg >> 4) & 1;
    size_t q = 1 + (size_t)port % HUB_PORTS;
    if (w.where[m] != NOWHERE || hub_of(h)->ports[q - 1].child != NULL
     || superspeed(m) != (h == 1)) {
        return;
    }
    w.where[m] = (uint16_t)(IN_HUB | h << 4 | q);
    model_hub_plug(hub_of(h), q, w.models[m]);
}

static void unplug_hub(uint8_t arg) {
    size_t h = (arg >> 4) & 1;
    size_t q = 1 + (size_t)arg % HUB_PORTS;
    for (size_t m = 0; m < LEAVES; m++) {
        if (w.where[m] == (uint16_t)(IN_HUB | h << 4 | q)) {
            w.where[m] = NOWHERE;
        }
    }
    model_hub_plug(hub_of(h), q, NULL);
}

// A configuration of a USB 2.0 hub whose TTs, one to a port, its alternate
// setting 1 switches on (USB 2.0 11.23.1).
static const uint8_t mtt_config[] = {
    9, TENDRIL_DT_CONFIGURATION, 41, 0, 1, 1, 0, 0xe0, 0,
    9, TENDRIL_DT_INTERFACE, 0, 0, 1, TENDRIL_CLASS_HUB, 0, 1, 0,
    7, TENDRIL_DT_ENDPOINT, 0x81, TENDRIL_ENDPOINT_XFER_INT, 2, 0, 12,
    9, TENDRIL_DT_INTERFACE, 0, 1, 1, TENDRIL_CLASS_HUB, 0, 2, 0,
    7, TENDRIL_DT_ENDPOINT, 0x81, TENDRIL_ENDPOINT_XFER_INT, 2, 0, 12
};

// The USB 2.0 hub leaves its class requests unanswered, or answers them again;
// and while unplugged, it takes a TT for each port, or one for all.
static void hub_op(uint8_t arg) {
    w.hub_holds = (arg & 0x40) != 0;
    if (w.where[HUB_HS] != NOWHERE) {
        return;
    }
    bool multi = (arg & 0x80) != 0;
    w.hub.device_desc[6] = multi ? 2 : 1;
    w.hub.configs[0] = multi ? mtt_config : w.hub.config;
}

static int hub_intercept(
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
    if (w.hub_holds && (setup->request_type & TENDRIL_TYPE_MASK) == TENDRIL_TYPE_CLASS) {
        return MODEL_PENDING;
    }
    return MODEL_PASS;
}

// Transfers

static void xfer_done(struct tendril_transfer *xfer) {
    struct xfer_slot *s = xfer->context;
    if (!s->busy) {
        fail("a transfer completed that was not under way");
    }
    s->busy = false;
    if (xfer->status < TENDRIL_OK || xfer->status > TENDRIL_ERR_RESET) {
        fail("a transfer completed with an unknown status");
    }
    if (xfer->actual > xfer->length) {
        fail("a transfer moved more than its buffer holds");
    }
    for (size_t i = 0; i < xfer->num_iso_packets; i++) {
        if (xfer->iso_packets[i].actual > xfer->iso_packets[i].length) {
            fail("an isochronous packet moved more than it holds");
        }
    }
    if (s->mapped) {
        tendril_glue_dma_unmap(NULL, s->data, s->size, s->dir, xfer->dma);
        s->mapped = false;
    }
}

static struct xfer_slot *free_slot(uint8_t pick) {
    for (size_t i = 0; i < XFERS; i++) {
        struct xfer_slot *s = &w.xfers[(pick + i) % XFERS];
        if (!s->busy) {
            return s;
        }
    }
    return NULL;
}

// A control request the core leaves to its callers: descriptors, status, and
// requests of the device's own.
static void control_setup(struct tendril_transfer *xfer, size_t *len) {
    static const uint8_t requests[][2] = {
        { TENDRIL_DIR_IN | TENDRIL_TYPE_STANDARD, TENDRIL_REQ_GET_DESCRIPTOR },
        { TENDRIL_DIR_IN | TENDRIL_TYPE_STANDARD, TENDRIL_REQ_GET_STATUS },
        { TENDRIL_DIR_OUT | TENDRIL_TYPE_VENDOR, MODEL_LOOP_STORE },
        { TENDRIL_DIR_IN | TENDRIL_TYPE_VENDOR, MODEL_LOOP_STORE },
        { TENDRIL_DIR_OUT | TENDRIL_TYPE_VENDOR, MODEL_LOOP_NEVER },
        { TENDRIL_DIR_IN | TENDRIL_TYPE_VENDOR, MODEL_LOOP_HALT },
        { TENDRIL_DIR_IN | TENDRIL_TYPE_VENDOR, 0x42 },
        { TENDRIL_DIR_OUT | TENDRIL_TYPE_CLASS | TENDRIL_RECIP_INTERFACE, 0x0a }
    };
    uint8_t pick = next8();
    const uint8_t *r = requests[pick % (sizeof(requests) / sizeof(requests[0]))];
    uint16_t value = next16();
    if (r[1] == TENDRIL_REQ_GET_DESCRIPTOR && (pick & 0x80) == 0) {
        static const uint8_t types[] = {
            TENDRIL_DT_DEVICE, TENDRIL_DT_CONFIGURATION, TENDRIL_DT_BOS
        };
        value = (uint16_t)(types[value % 3] << 8);
    }
    *len = *len < 4096 ? *len : 4096;
    xfer->setup.request_type = r[0];
    xfer->setup.request = r[1];
    xfer->setup.value = tendril_le16(value);
    xfer->setup.index = tendril_le16(next16());
    xfer->setup.length = tendril_le16((uint16_t)*len);
}

// The packets of an isochronous transfer, those of a big one all as long as
// the first.
static void iso_packets(
    struct xfer_slot *s,
    struct tendril_endpoint *ep,
    size_t *len,
    bool big
) {
    struct tendril_transfer *xfer = &s->xfer;
    size_t count;
    if (big) {
        count = 1 + (size_t)next16() % BIG_PACKETS;
    } else {
        count = 1 + (size_t)next8() % ISO_PACKETS;
    }
    size_t room = *len;
    size_t total = 0;
    // What a service interval carries, or more, which the core refuses.
    const struct tendril_ss_ep_companion_descriptor *c = tendril_endpoint_companion(ep);
    size_t most = 3 * tendril_endpoint_max_packet(ep);
    if (c != NULL) {
        most = tendril_le16(c->bytes_per_interval);
    }
    size_t n = 0;
    for (size_t i = 0; i < count; i++) {
        if (!big || i == 0) {
            n = next16();
            n = most == 0 ? 0 : n % (most + 1);
        }
        size_t take = n < room - total ? n : room - total;
        s->packets[i].length = take;
        total += take;
    }
    xfer->num_iso_packets = count;
    xfer->iso_packets = s->packets;
    uint8_t when = next8();
    if ((when & 0x80) != 0) {
        xfer->flags |= TENDRIL_XFER_ISO_ASAP;
    } else {
        // Frames to come, and some past.
        xfer->start_frame = tendril_hc_frame_number(w.hc) + when - 16;
    }
    *len = total;
}

// Reads a transfer on `dev` into `s`: its endpoint, flags, buffer, and what
// its type takes, a big one's length and packets scaled up. Returns whether
// the fuzzer maps its buffer itself.
static bool describe(struct xfer_slot *s, struct tendril_device *dev, bool big) {
    struct tendril_endpoint *ep = pick_endpoint(dev, next8());
    struct tendril_transfer *xfer = &s->xfer;
    if (ep == NULL) {
        // Endpoint 0, through the device's own transfer.
        tendril_transfer_init(xfer, tendril_device_ep0(dev));
    } else {
        tendril_transfer_init(xfer, ep);
    }
    uint8_t flags = next8();
    size_t offset = next16() % 4096;
    size_t len = next16() | (size_t)(flags & 3) << 16;
    if (big) {
        len = len << 8 | next8();
    }
    len = len < s->room - offset ? len : s->room - offset;
    xfer->callback = xfer_done;
    xfer->context = s;
    xfer->timeout_ms = (flags & 4) != 0 ? 0 : 1 + (uint32_t)next8() * 8;
    if ((flags & 8) != 0) {
        xfer->flags |= TENDRIL_XFER_SHORT_NOT_OK;
    }
    if ((flags & 0x10) != 0) {
        xfer->flags |= TENDRIL_XFER_ZERO_PACKET;
    }
    int type = tendril_endpoint_type(xfer->endpoint);
    if (type == TENDRIL_ENDPOINT_XFER_CONTROL) {
        control_setup(xfer, &len);
    } else if (type == TENDRIL_ENDPOINT_XFER_ISOC) {
        iso_packets(s, xfer->endpoint, &len, big);
    } else if ((flags & 0x20) != 0) {
        xfer->stream = (uint16_t)(1 + next8() % 64);
    }
    xfer->buffer = s->buf + offset;
    xfer->length = len;
    s->data = s->buf + offset;
    s->size = len;
    s->dir = TENDRIL_DMA_BIDIRECTIONAL;
    return (flags & 0x40) != 0 && len != 0;
}

// Submits the transfer of `s`, its buffer mapped by the fuzzer where `map`
// asks, as a caller may map it.
static void start(struct xfer_slot *s, bool map) {
    struct tendril_transfer *xfer = &s->xfer;
    if (map) {
        uint64_t dma;
        size_t got = tendril_glue_dma_map(NULL, s->data, s->size, s->dir, &dma);
        if (got < s->size) {
            if (got != 0) {
                tendril_glue_dma_unmap(NULL, s->data, got, s->dir, dma);
            }
            return;
        }
        xfer->dma = dma;
        xfer->flags |= TENDRIL_XFER_DMA;
        s->mapped = true;
    }
    s->busy = true;
    if (tendril_transfer_submit(xfer) != TENDRIL_OK) {
        s->busy = false;
        if (s->mapped) {
            tendril_glue_dma_unmap(NULL, s->data, s->size, s->dir, xfer->dma);
            s->mapped = false;
        }
    }
}

static void submit(uint8_t arg) {
    struct tendril_device *dev = pick_device(arg);
    struct xfer_slot *s = free_slot(arg >> 4);
    if (dev == NULL || s == NULL || w.changing) {
        return;
    }
    bool map = describe(s, dev, false);
    start(s, map);
}

static void cancel(uint8_t arg) {
    struct xfer_slot *s = &w.xfers[arg % XFERS];
    if (s->busy) {
        tendril_transfer_cancel(&s->xfer);
    }
}

// Whether the work left allows a transfer of `s`, which it then takes.
static bool afford(const struct xfer_slot *s) {
    size_t cost = 1 + (s->size >> 16);
    if (w.work < cost) {
        return false;
    }
    w.work -= cost;
    return true;
}

// Makes the transfer of `s` a copy of that of `from`, unsubmitted, on its own
// buffer.
static void copy_xfer(struct xfer_slot *s, const struct xfer_slot *from) {
    const struct tendril_transfer *x = &from->xfer;
    struct tendril_transfer *xfer = &s->xfer;
    size_t offset = (size_t)(from->data - from->buf);
    tendril_transfer_init(xfer, x->endpoint);
    xfer->setup = x->setup;
    xfer->buffer = s->buf + offset;
    xfer->length = x->length;
    xfer->flags = x->flags;
    xfer->timeout_ms = x->timeout_ms;
    xfer->stream = x->stream;
    xfer->start_frame = x->start_frame;
    xfer->callback = x->callback;
    xfer->context = s;
    if (x->num_iso_packets != 0) {
        size_t bytes = x->num_iso_packets * sizeof(struct tendril_iso_packet);
        memcpy(s->packets, x->iso_packets, bytes);
        xfer->num_iso_packets = x->num_iso_packets;
        xfer->iso_packets = s->packets;
    }
    s->data = s->buf + offset;
    s->size = from->size;
    s->dir = from->dir;
}

// Copies of one transfer, on as many free slots of the flood as the input asks
// for, submitted one after another: more than the rings have room for.
static void flood(void) {
    struct tendril_device *dev = pick_device(next8());
    size_t count = 1 + (size_t)next8() % FLOOD;
    struct xfer_slot *chosen[FLOOD];
    size_t n = 0;
    for (size_t i = XFERS; i < BIG && n < count; i++) {
        if (!w.xfers[i].busy) {
            chosen[n++] = &w.xfers[i];
        }
    }
    if (dev == NULL || n == 0 || w.changing) {
        return;
    }
    bool map = describe(chosen[0], dev, false);
    for (size_t i = 1; i < n; i++) {
        copy_xfer(chosen[i], chosen[0]);
    }
    for (size_t i = 0; i < n && afford(chosen[i]); i++) {
        start(chosen[i], map);
    }
}

static void cancel_flood(void) {
    uint8_t mask = next8();
    for (size_t i = XFERS; i < BIG; i++) {
        if (w.xfers[i].busy && ((mask >> i % 8) & 1) != 0) {
            tendril_transfer_cancel(&w.xfers[i].xfer);
        }
    }
}

// A transfer of up to 16 MiB, or of up to BIG_PACKETS packets: more than a
// ring takes.
static void big(void) {
    struct tendril_device *dev = pick_device(next8());
    struct xfer_slot *s = &w.xfers[BIG];
    if (dev == NULL || s->busy || w.changing) {
        return;
    }
    bool map = describe(s, dev, true);
    if (afford(s)) {
        start(s, map);
    }
}

// Device operations

static void device_op(uint8_t op, uint8_t arg) {
    struct tendril_device *dev = pick_device(arg);
    bool change = op % 8 <= 1;
    struct pending *p = dev == NULL || w.changing ? NULL : pending_take();
    if (p == NULL) {
        return;
    }
    p->change = change;
    w.changing |= change;
    int st;
    switch (op % 8) {
        case 0: {
            st = tendril_device_set_configuration(dev, (uint8_t)(arg >> 6), pending_done, p);
            break;
        }
        case 1: {
            struct tendril_interface *intf = tendril_device_find_interface(dev, 0);
            st = TENDRIL_ERR_INVALID;
            if (intf != NULL) {
                st = tendril_interface_set_alt(intf, (uint8_t)(arg >> 7), pending_done, p);
            }
            break;
        }
        case 2: {
            st = tendril_device_reset(dev, pending_done, p);
            break;
        }
        case 3: {
            st = tendril_device_suspend(dev, (arg & 0x80) != 0, pending_done, p);
            break;
        }
        case 4: {
            st = tendril_device_resume(dev, pending_done, p);
            break;
        }
        case 5: {
            st = TENDRIL_ERR_INVALID;
            struct tendril_endpoint *ep = pick_endpoint(dev, next8());
            if (ep != NULL) {
                st = tendril_endpoint_clear_halt(ep, pending_done, p);
            }
            break;
        }
        case 6: {
            // Streams on the device's bulk endpoints that have them.
            struct tendril_interface *intf = tendril_device_find_interface(dev, 0);
            struct tendril_endpoint *eps[DEV_EPS];
            size_t n = 0;
            uint8_t which = next8();
            for (size_t i = 0; intf != NULL && i < tendril_interface_num_endpoints(intf); i++) {
                struct tendril_endpoint *ep = tendril_interface_endpoint(intf, i);
                if (n < DEV_EPS && (which & (1 << i)) != 0
                 && tendril_endpoint_max_streams(ep) != 0) {
                    eps[n++] = ep;
                }
            }
            w.streams = 1 + (size_t)next8();
            st = TENDRIL_ERR_INVALID;
            if (n != 0) {
                st = tendril_endpoint_alloc_streams(eps, n, &w.streams, pending_done, p);
            }
            break;
        }
        default: {
            st = tendril_device_read_string(
                dev, (uint8_t)(arg >> 5), p->text, sizeof(p->text), pending_done, p
            );
            break;
        }
    }
    pending_started(p, st);
}

// The controller

static uint32_t read_hook(struct emu_xhci *emu, uint32_t offset, uint32_t value) {
    (void)emu;
    for (size_t i = 0; i < HOOKS; i++) {
        struct hook *h = &w.hooks[i];
        if (h->reads != 0 && h->offset == offset) {
            value ^= h->flip;
            if (h->reads != SIZE_MAX) {
                h->reads--;
            }
        }
    }
    return value;
}

// Registers whose reads may lie: the operational registers but PAGESIZE, the
// ports', the runtime registers, and the extended capabilities.
static void hook(uint8_t arg) {
    static const uint32_t regs[] = {
        EMU_XHCI_OP + 0x00, EMU_XHCI_OP + 0x04, EMU_XHCI_OP + 0x18, EMU_XHCI_OP + 0x30,
        EMU_XHCI_OP + 0x34, EMU_XHCI_OP + 0x38, EMU_XHCI_RT + 0x00, EMU_XHCI_RT + 0x20,
        EMU_XHCI_RT + 0x38, EMU_XHCI_EXT, EMU_XHCI_EXT + 4, EMU_XHCI_EXT + 8
    };
    struct hook *h = &w.hooks[arg % HOOKS];
    uint8_t which = next8();
    size_t count = sizeof(regs) / sizeof(uint32_t);
    if (which % (count + EMU_XHCI_PORTS) < count) {
        h->offset = regs[which % (count + EMU_XHCI_PORTS)];
    } else {
        h->offset = EMU_XHCI_OP + 0x400 + 0x10 * (which % (count + EMU_XHCI_PORTS) - count);
    }
    h->flip = next32();
    uint8_t reads = next8();
    h->reads = reads == 0xff ? SIZE_MAX : reads;
    w.pristine = false;
}

// A completion code: for `pick` below 0x80, one of those the controller gives
// (or EMU_XHCI_HANG or EMU_XHCI_RUN), and any other otherwise.
static uint8_t pick_code(uint8_t pick) {
    static const uint8_t codes[] = {
        EMU_XHCI_CC_SUCCESS, EMU_XHCI_CC_DATA_BUFFER,
        EMU_XHCI_CC_BABBLE, EMU_XHCI_CC_TRANSACTION,
        EMU_XHCI_CC_TRB, EMU_XHCI_CC_STALL,
        EMU_XHCI_CC_RESOURCE, EMU_XHCI_CC_BANDWIDTH,
        EMU_XHCI_CC_NO_SLOTS, EMU_XHCI_CC_SLOT_NOT_ENABLED,
        EMU_XHCI_CC_SHORT_PACKET, EMU_XHCI_CC_RING_UNDERRUN,
        EMU_XHCI_CC_RING_OVERRUN, EMU_XHCI_CC_PARAMETER,
        EMU_XHCI_CC_BANDWIDTH_OVERRUN, EMU_XHCI_CC_CONTEXT_STATE,
        EMU_XHCI_CC_EVENT_RING_FULL, EMU_XHCI_CC_MISSED_SERVICE,
        EMU_XHCI_CC_RING_STOPPED, EMU_XHCI_CC_ABORTED,
        EMU_XHCI_CC_STOPPED, EMU_XHCI_CC_STOPPED_LENGTH_INVALID,
        EMU_XHCI_CC_STOPPED_SHORT, EMU_XHCI_CC_ISOCH_BUFFER_OVERRUN,
        EMU_XHCI_CC_SPLIT, EMU_XHCI_HANG,
        EMU_XHCI_RUN
    };
    return pick < 0x80 ? codes[pick % sizeof(codes)] : pick;
}

// A slot the controller enabled, or for `pick` with its top bit set, any.
static uint8_t pick_slot(uint8_t pick) {
    uint8_t slots[EMU_XHCI_SLOTS];
    size_t n = 0;
    for (size_t s = 1; s <= EMU_XHCI_SLOTS; s++) {
        if (w.emu.slots[s].enabled) {
            slots[n++] = (uint8_t)s;
        }
    }
    return n == 0 || (pick & 0x80) != 0 ? pick : slots[pick % n];
}

// An endpoint of model `m`, or for `pick` with its top bit set, any address.
static uint8_t pick_address(size_t m, uint8_t pick) {
    if ((pick & 0x80) != 0) {
        return (uint8_t)(pick << 1);
    }
    if (m < DEVS && w.devs[m].num_eps != 0 && pick % 4 != 0) {
        return w.devs[m].eps[pick % w.devs[m].num_eps].address;
    }
    static const uint8_t loop[] = { 0x00, 0x81, 0x02, 0x83 };
    return m < DEVS ? 0 : loop[pick % 4];
}

// A TRB the event may name: in the command ring, or in an endpoint's ring, as
// the emulator's dequeue pointers place them, `unit` bytes a step from them,
// or anywhere.
static uint64_t pick_trb(uint8_t how, size_t slot, size_t dci, int64_t unit) {
    int64_t step = (int8_t)next8() * unit;
    const struct emu_xhci_ep *ep = &w.emu.slots[slot % (EMU_XHCI_SLOTS + 1)].eps[dci % 32];
    switch (how % 5) {
        case 0: {
            return w.emu.cmd.deq + (uint64_t)step;
        }
        case 1: {
            return ep->ring.deq + (uint64_t)step;
        }
        case 2: {
            if (ep->lsa && ep->num_streams > 1) {
                return ep->streams[1 + (size_t)next8() % (ep->num_streams - 1)].deq
                     + (uint64_t)step;
            }
            return 0;
        }
        case 3: {
            return (uint64_t)next32() | (uint64_t)next32() << 32;
        }
        default: {
            return 0;
        }
    }
}

// An event of the controller's own making, naming TRBs a whole TRB apart, or
// any byte.
static void inject(uint8_t arg, int64_t unit) {
    static const uint8_t types[] = {
        EMU_XHCI_TRANSFER_EVENT, EMU_XHCI_COMMAND_COMPLETION, EMU_XHCI_PORT_STATUS_CHANGE,
        EMU_XHCI_HOST_CONTROLLER_EVENT, 35, 36, 38, 39, 1, 0
    };
    uint8_t type = types[arg % sizeof(types)];
    uint8_t slot = pick_slot(next8());
    uint8_t dci = next8();
    uint8_t code = pick_code(next8());
    uint32_t residual = next32() & 0xffffff;
    uint64_t trb = pick_trb(arg >> 4, slot, dci, unit);
    if (type == EMU_XHCI_PORT_STATUS_CHANGE) {
        trb = (uint64_t)slot << 24;
    }
    uint32_t control = (uint32_t)type << 10 | (uint32_t)(dci & 0x1f) << 16 | (uint32_t)slot << 24
                     | (uint32_t)next8() << 1;
    uint32_t d[] = {
        (uint32_t)trb, (uint32_t)(trb >> 32), (uint32_t)code << 24 | residual, control
    };
    if ((arg & 0x80) != 0) {
        emu_xhci_poke_event(&w.emu, next8(), d, (next8() & 1) != 0);
    } else if ((w.emu.usbsts & 1) == 0 && !w.emu.gone) {
        emu_xhci_post(&w.emu, trb, d[2], d[3]);
    }
    w.pristine = false;
}

static void cmd_fault(uint8_t arg) {
    // Command TRB types, and a few that are none.
    uint8_t type = (uint8_t)(9 + arg % 11);
    struct emu_xhci_cmd_fault *f = NULL;
    for (size_t i = 0; i < EMU_XHCI_FAULTS && f == NULL; i++) {
        if (w.emu.cmd_faults[i].type == 0) {
            uint8_t skip = next8();
            f = emu_xhci_cmd_fail(&w.emu, type, skip % 4, pick_code(next8()));
        }
    }
    if (f != NULL) {
        f->slot = next8();
        f->delay = (uint64_t)next16() * 100000;
        w.pristine = false;
    }
}

static void xfer_fault(uint8_t arg) {
    size_t m = (size_t)arg % LEAVES;
    struct emu_xhci_xfer_fault *f = NULL;
    for (size_t i = 0; i < EMU_XHCI_FAULTS && f == NULL; i++) {
        if (w.emu.xfer_faults[i].model == NULL) {
            uint8_t address = pick_address(m, next8());
            uint8_t skip = next8();
            uint8_t code = pick_code(next8());
            bool halt = (arg & 0x10) != 0;
            f = emu_xhci_xfer_fail(&w.emu, w.models[m], address, skip % 4, code, halt);
        }
    }
    if (f != NULL) {
        uint8_t how = next8();
        f->status = (how & 1) != 0;
        f->silent = (how & 2) != 0;
        f->trb = (size_t)(how >> 4);
        f->fixed_residual = (how & 4) != 0;
        f->residual = next32() & 0xffffff;
        w.pristine = false;
    }
}

static void poke(uint8_t arg) {
    size_t slot = pick_slot(next8() & 0x7f);
    size_t index = (size_t)next8() % 32;
    size_t dword = (size_t)next8() % 16;
    uint32_t value = next32();
    // States, dequeue pointers moved a few TRBs, or anything.
    if ((arg & 0x30) == 0) {
        value &= 0xff;
    }
    if ((arg & 0x40) != 0) {
        size_t stream = 1 + (size_t)next8() % 16;
        (void)emu_xhci_poke_stream(&w.emu, slot, index, stream, dword % 4, value);
    } else {
        (void)emu_xhci_poke_ctx(&w.emu, slot, index, dword, value);
    }
    w.pristine = false;
}

static void port_event(uint8_t arg) {
    uint8_t port = pick_port(arg >> 3);
    if (port == 0) {
        return;
    }
    struct emu_xhci_port *p = &w.emu.ports[port - 1];
    uint8_t v = next8();
    switch (arg % 8) {
        case 0: {
            // A USB 3 link may fail to SS.Inactive or Compliance; anything
            // else is outside the specification.
            uint32_t pls = v & 0xf;
            emu_xhci_link(&w.emu, port, pls);
            if (!p->usb3 || (pls != EMU_XHCI_PLS_INACTIVE && pls != EMU_XHCI_PLS_COMPLIANCE)) {
                w.pristine = false;
            }
            break;
        }
        case 1: {
            emu_xhci_port_error(&w.emu, port);
            break;
        }
        case 2: {
            emu_xhci_config_error(&w.emu, port);
            w.pristine &= p->usb3;
            break;
        }
        case 3: {
            emu_xhci_over_current(&w.emu, port, (v & 1) != 0);
            break;
        }
        case 4: {
            (void)emu_xhci_wake(&w.emu, port);
            break;
        }
        case 5: {
            p->speed_id = v & 0xf;
            w.pristine = false;
            break;
        }
        case 6: {
            p->reset_fails = (v & 1) != 0;
            p->reset_hangs = (v & 2) != 0;
            p->no_train = (v & 4) != 0;
            p->no_suspend = (v & 8) != 0;
            p->no_resume = (v & 0x10) != 0;
            p->cas = (v & 0x20) != 0;
            if ((v & 0x3f) != 0) {
                w.pristine = false;
            }
            break;
        }
        default: {
            p->routed_away = (v & 1) != 0;
            w.pristine = false;
            break;
        }
    }
}

static void controller(uint8_t arg) {
    switch (arg % 6) {
        case 0: {
            emu_xhci_fail(&w.emu, EMU_XHCI_HSE);
            break;
        }
        case 1: {
            emu_xhci_fail(&w.emu, EMU_XHCI_HCE);
            break;
        }
        case 2: {
            // Halting by itself, or stopping without a word.
            if (arg == 0xfe) {
                emu_xhci_freeze(&w.emu);
            } else {
                emu_xhci_fail(&w.emu, 0);
            }
            w.pristine = false;
            break;
        }
        case 3: {
            w.emu.gone = true;
            break;
        }
        case 4: {
            w.emu.mfindex = next16() & 0x3fff;
            w.pristine = false;
            break;
        }
        default: {
            // System sleep, the controller losing power or not. The core waits
            // for the controller to settle, and for each device's suspend and
            // resume, by polling, which the fake clock, moving on a
            // microsecond a read, takes millions of polls to wait out where a
            // command takes seconds: so only once the controller has settled,
            // and with the clock moving on a millisecond a poll.
            bool wake = (arg & 0x10) != 0;
            uint64_t read_ns = w.emu.read_ns;
            w.emu.read_ns = 1000000;
            if (tendril_hc_settled(w.hc) && tendril_hc_suspend(w.hc, wake) == TENDRIL_OK) {
                if ((arg & 0x20) != 0) {
                    emu_xhci_power_loss(&w.emu);
                } else if (arg == 0xc5) {
                    emu_xhci_freeze(&w.emu);
                    w.pristine = false;
                }
                (void)tendril_hc_resume(w.hc);
            }
            w.emu.read_ns = read_ns;
            break;
        }
    }
}

static void knobs(uint8_t arg) {
    uint8_t v = next8();
    switch (arg % 4) {
        case 0: {
            w.emu.cmd_hold = (v & 1) != 0;
            w.emu.xfer_hold = (v & 2) != 0;
            w.emu.stop_mid_td = (v & 4) != 0;
            w.emu.u3_plc = (v & 8) != 0;
            w.emu.missed_null = (v & 0x10) != 0;
            w.emu.missed_silent = (v & 0x20) != 0;
            w.emu.strict_link = (v & 0x40) != 0;
            break;
        }
        case 1: {
            w.emu.stop_code = next8();
            w.emu.stop_bad_deq = (v & 1) != 0;
            w.emu.crr_lies = (v & 2) != 0;
            w.emu.abort_mode = (v >> 2) & 3;
            w.emu.halt_hangs = (v & 0x10) != 0;
            w.emu.start_hangs += (v >> 5) & 1;
            w.emu.save_fails = (v & 0x40) != 0;
            w.emu.restore_fails = (v & 0x80) != 0;
            w.pristine = false;
            break;
        }
        case 2: {
            glue_fail_alloc(v);
            break;
        }
        default: {
            glue_map_split((v & 0x0f) == 0 ? 0 : (size_t)1 << (v & 0x0f));
            glue_map_fail((v >> 4) & 3);
            glue_map_overrun((v & 0x40) != 0);
            if ((v & 0x80) != 0) {
                glue_dma_high(true);
                w.pristine = false;
            }
            break;
        }
    }
}

// The devices' own doings.
static void model_op(uint8_t arg) {
    uint8_t v = next8();
    if (arg % 4 == 0) {
        w.loop.interrupts_left = v;
        return;
    }
    if (arg % 4 == 1) {
        (void)model_hub_wake(&w.hub, 1 + (size_t)v % HUB_PORTS);
        return;
    }
    if (arg % 4 == 2) {
        model_hub_over_current(&w.hub, 1 + (size_t)v % HUB_PORTS, (v & 0x80) != 0);
        return;
    }
    struct emu_xhci_dev *dev = &w.devs[(arg >> 2) % DEVS];
    if (dev->num_eps != 0) {
        struct emu_xhci_dev_ep *ep = &dev->eps[v % dev->num_eps];
        uint8_t ready = next8();
        ep->ready = ready == 0xff ? SIZE_MAX : ready;
        ep->give = next16();
    }
}

static void run(uint64_t ms) {
    if (w.hc == NULL || w.ran_ms >= RUN_MS) {
        return;
    }
    ms = ms < RUN_MS - w.ran_ms ? ms : RUN_MS - w.ran_ms;
    w.ran_ms += ms;
    emu_xhci_run(&w.emu, ms);
}

static void step(void);

// The 1 to 4 operations that follow, then as many times again as the next byte
// says and the work left allows, each time on the bytes the first took; inside
// another, nothing.
static void repeat(uint8_t arg) {
    size_t steps = 1 + (size_t)(arg >> 3) % 4;
    size_t times = next8();
    if (w.repeating) {
        return;
    }
    w.repeating = true;
    size_t first = in.pos;
    for (size_t i = 0; i < steps && in.pos < in.size; i++) {
        step();
    }
    size_t size = in.size;
    size_t end = in.pos;
    in.size = end;
    for (size_t t = 0; t < times && w.work >= steps; t++) {
        w.work -= steps;
        in.pos = first;
        for (size_t i = 0; i < steps && in.pos < in.size; i++) {
            step();
        }
    }
    in.size = size;
    in.pos = end;
    w.repeating = false;
}

// The operations on many transfers, or on many operations.
static void more(uint8_t arg) {
    switch (arg % 4) {
        case 0: {
            repeat(arg);
            break;
        }
        case 1: {
            flood();
            break;
        }
        case 2: {
            cancel_flood();
            break;
        }
        default: {
            big();
            break;
        }
    }
}

static void step(void) {
    uint8_t op = next8();
    uint8_t arg = next8();
    if (op == OP_MORE) {
        more(arg);
        return;
    }
    if (op == OP_HUB) {
        hub_op(arg);
        return;
    }
    if (op == OP_EVENT) {
        inject(arg, 1);
        return;
    }
    switch (op % 20) {
        case 0: {
            plug_root(arg, next8());
            break;
        }
        case 1: {
            unplug_root(arg);
            break;
        }
        case 2: {
            plug_hub(arg, next8());
            break;
        }
        case 3: {
            unplug_hub(arg);
            break;
        }
        case 4:
        case 5: {
            run(1 + (uint64_t)arg * 2);
            break;
        }
        case 6:
        case 7: {
            submit(arg);
            break;
        }
        case 8: {
            cancel(arg);
            break;
        }
        case 9: {
            device_op(next8(), arg);
            break;
        }
        case 10: {
            port_event(arg);
            break;
        }
        case 11: {
            inject(arg, 16);
            break;
        }
        case 12: {
            cmd_fault(arg);
            break;
        }
        case 13: {
            xfer_fault(arg);
            break;
        }
        case 14: {
            poke(arg);
            break;
        }
        case 15: {
            controller(arg);
            break;
        }
        case 16: {
            knobs(arg);
            break;
        }
        case 17: {
            hook(arg);
            break;
        }
        case 18: {
            model_op(arg);
            break;
        }
        default: {
            // The clock jumps ahead.
            glue_set_now(glue_time() + (uint64_t)arg * 50000000);
            break;
        }
    }
}

// Set-up

// The largest packet of an endpoint (USB 2.0 5.5 to 5.8, USB 3.2 revision 1.1
// 9.6.6).
static uint16_t max_packet(uint8_t type, int speed) {
    if (speed >= TENDRIL_SPEED_SUPER) {
        return 1024;
    }
    if (speed == TENDRIL_SPEED_HIGH) {
        return type == TENDRIL_ENDPOINT_XFER_BULK ? 512 : 1024;
    }
    if (speed == TENDRIL_SPEED_LOW) {
        return 8;
    }
    return type == TENDRIL_ENDPOINT_XFER_ISOC ? 1023 : 64;
}

static void shape_endpoint(struct emu_xhci_dev_ep *ep, size_t index, int speed) {
    // Isochronous, bulk, or interrupt, by the low bits; IN by bit 2.
    uint8_t t = next8();
    uint8_t type = (uint8_t)(1 + (t & 3) % 3);
    if (speed == TENDRIL_SPEED_LOW) {
        type = TENDRIL_ENDPOINT_XFER_INT;
    }
    bool ss = speed >= TENDRIL_SPEED_SUPER;
    bool periodic = type != TENDRIL_ENDPOINT_XFER_BULK;
    uint16_t most = max_packet(type, speed);
    uint16_t mps = next16();
    uint8_t extra = next8();
    uint8_t interval = next8();
    memset(ep, 0, sizeof(struct emu_xhci_dev_ep));
    ep->address = (uint8_t)((index + 1) | ((t & 4) != 0 ? 0x80 : 0));
    ep->type = type;
    ep->mps = type == TENDRIL_ENDPOINT_XFER_BULK && speed >= TENDRIL_SPEED_HIGH
            ? most
            : (uint16_t)(1 + mps % most);
    if (speed == TENDRIL_SPEED_HIGH && periodic && ep->mps > 512) {
        // Transactions a microframe, as wMaxPacketSize's bits 12:11 give.
        ep->mps |= (uint16_t)((extra % 3) << 11);
    }
    if (periodic && (speed >= TENDRIL_SPEED_HIGH || type == TENDRIL_ENDPOINT_XFER_ISOC)) {
        ep->interval = (uint8_t)(1 + interval % 16);
    } else if (periodic) {
        ep->interval = (uint8_t)(1 + interval % 255);
    }
    if (ss) {
        ep->burst = (uint8_t)(extra & 0xf);
        size_t mult = 1;
        if (type == TENDRIL_ENDPOINT_XFER_BULK) {
            ep->attributes = (uint8_t)((extra >> 4) % 17);
        } else if (type == TENDRIL_ENDPOINT_XFER_ISOC) {
            ep->attributes = (uint8_t)((extra >> 4) % 3);
            mult = (size_t)ep->attributes + 1;
        }
        size_t bytes = (size_t)ep->mps * (ep->burst + 1) * mult;
        if (periodic) {
            ep->bytes_per_interval = (uint16_t)(bytes < 0xffff ? bytes : 0xffff);
        }
    }
    uint8_t ready = next8();
    ep->ready = ready == 0xff ? SIZE_MAX : ready;
    ep->give = next16();
}

static const int speeds[] = {
    TENDRIL_SPEED_HIGH, TENDRIL_SPEED_FULL, TENDRIL_SPEED_SUPER, TENDRIL_SPEED_LOW,
    TENDRIL_SPEED_SUPER_PLUS, TENDRIL_SPEED_HIGH, TENDRIL_SPEED_SUPER, TENDRIL_SPEED_FULL
};

static void shape_devices(void) {
    for (size_t d = 0; d < DEVS; d++) {
        uint8_t b = next8();
        int speed = speeds[b & 7];
        size_t count = (size_t)(b >> 3) % (DEV_EPS + 1);
        struct emu_xhci_dev_ep eps[DEV_EPS];
        if (b == 0) {
            // Bulk IN and OUT and interrupt IN, for an input that says
            // nothing.
            static const struct emu_xhci_dev_ep plain[] = {
                { 0x81, TENDRIL_ENDPOINT_XFER_BULK, 512, 0, 0, 0, 0, SIZE_MAX, 100, 0, 0 },
                { 0x02, TENDRIL_ENDPOINT_XFER_BULK, 512, 0, 0, 0, 0, 0, 0, 0, 0 },
                { 0x83, TENDRIL_ENDPOINT_XFER_INT, 64, 4, 0, 0, 0, SIZE_MAX, 8, 0, 0 }
            };
            count = sizeof(plain) / sizeof(struct emu_xhci_dev_ep);
            memcpy(eps, plain, sizeof(plain));
        } else {
            for (size_t i = 0; i < count; i++) {
                shape_endpoint(&eps[i], i, speed);
            }
        }
        emu_xhci_dev_init(&w.devs[d], speed, eps, count);
        w.models[d] = &w.devs[d].device;
    }
    model_loop_init(&w.loop, speeds[next8() & 7]);
    model_hub_init(&w.hub, HUB_PORTS, TENDRIL_SPEED_HIGH);
    w.hub.device.intercept = hub_intercept;
    emu_xhci_ss_hub_init(&w.ss_hub, HUB_PORTS);
    w.models[DEVS] = &w.loop.device;
    w.models[HUB_HS] = &w.hub.device;
    w.models[HUB_SS] = &w.ss_hub.hub.device;
}

// PCI identities with quirks of their own (core/quirks.c), and others.
static const uint16_t pci_ids[][2] = {
    { 0x1af4, 0x1000 }, { 0x8086, 0x9c31 }, { 0x8086, 0x1e31 }, { 0x1033, 0x0194 },
    { 0x1b21, 0x1042 }, { 0x1b21, 0x1142 }, { 0x1b73, 0x1000 }, { 0x1106, 0x3432 },
    { 0x1912, 0x0014 }, { 0x1b6f, 0x7023 }, { 0xffff, 0xffff }, { 0x0000, 0x0000 }
};

static void put16(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
}

// Makes the extended capabilities that emu_xhci_build_ext() made go on past
// their last one, which takes 4 words, to the end of the registers, with a
// vendor-defined capability (xHCI 1.2, Table 7-1) a word.
static void endless_ext(struct emu_xhci *emu) {
    size_t at = 0;
    size_t next = (emu->ext[0] >> 8) & 0xff;
    while (next != 0 && at + next < EMU_XHCI_EXT_WORDS) {
        at += next;
        next = (emu->ext[at] >> 8) & 0xff;
    }
    emu->ext[at] |= (uint32_t)4 << 8;
    for (size_t i = at + 4; i < EMU_XHCI_EXT_WORDS; i++) {
        emu->ext[i] = 0xc0 | (uint32_t)1 << 8;
    }
}

// Extended capabilities of a USB 2 protocol, then a USB 3 one, over the ports
// as the emulator has them, each naming as many speeds as `psi` gives, by IDs
// from 1 up with anything else in their PSI dwords (xHCI 1.2, 7.2.2.1.1).
static void put_protocols(struct emu_xhci *emu, uint8_t psi) {
    memset(emu->ext, 0, sizeof(emu->ext));
    size_t at = 0;
    for (size_t k = 0; k < 2; k++) {
        size_t first = 0;
        size_t count = 0;
        for (size_t i = 0; i < emu->num_ports; i++) {
            if (emu->ports[i].usb3 == (k == 1)) {
                first = count == 0 ? i + 1 : first;
                count++;
            }
        }
        size_t psic = (psi >> (4 * k)) & 7;
        uint32_t next = k == 0 ? (uint32_t)(4 + psic) << 8 : 0;
        emu->ext[at] = 2 | next | (uint32_t)(k == 0 ? 0x0200 : 0x0310) << 16;
        emu->ext[at + 1] = 0x20425355;
        emu->ext[at + 2] = (uint32_t)first | (uint32_t)count << 8 | (uint32_t)psic << 28;
        for (size_t i = 0; i < psic; i++) {
            emu->ext[at + 4 + i] = (next32() & ~(uint32_t)0xf) | (uint32_t)(i + 1);
        }
        at += 4 + psic;
    }
}

// The capability registers that the input gives, past the defaults.
static void shape_caps(struct emu_xhci *emu) {
    uint8_t shape = next8();
    if ((shape & 1) != 0) {
        emu->version = next16();
        w.pristine &= emu->version >= 0x0090 && emu->version <= 0x0120;
    }
    if ((shape & 2) != 0) {
        emu->max_slots = next8();
        w.pristine &= emu->max_slots != 0 && emu->max_slots <= EMU_XHCI_SLOTS;
    }
    if ((shape & 4) != 0) {
        emu->shown_ports = next8();
        w.pristine = false;
    }
    if ((shape & 8) != 0) {
        emu->num_scratch = next16() & 0x3ff;
        emu->pagesize = next16();
        // As many scratchpad buffers as fit in 4 MiB, to keep each run quick.
        size_t page = 4096;
        for (size_t bits = emu->pagesize; bits != 0 && (bits & 1) == 0; bits >>= 1) {
            page <<= 1;
        }
        size_t most = ((size_t)4 << 20) / page;
        emu->num_scratch = emu->num_scratch < most ? emu->num_scratch : most;
        w.pristine &= emu->pagesize != 0;
    }
    if ((shape & 0x10) != 0) {
        emu->max_psa = next8() & 0xf;
    }
    if ((shape & 0x20) != 0) {
        emu->hcs1_rest = next32();
        emu->hcs2_rest = next32();
        emu->hcc1_rest = next32();
        emu->hcs3 = next32();
        emu->hcc2 = next32();
        // Registers anywhere, over each other or past the window.
        emu->caplength = next8();
        emu->rtsoff = next16();
        emu->dboff = next16();
        w.pristine = false;
    }
    if ((shape & 0x40) != 0) {
        // The extended capabilities, words of them changed, and where they
        // start.
        uint8_t psi = next8();
        if ((psi & 0x80) != 0) {
            put_protocols(emu, psi);
        }
        emu->xecp = next16();
        size_t words = next8() % 32;
        for (size_t i = 0; i < words; i++) {
            size_t at = next8();
            emu->ext[at % EMU_XHCI_EXT_WORDS] = next32();
        }
        w.pristine = false;
    }
    if ((shape & 0x80) != 0) {
        emu->regs_size = next16();
        w.pristine = false;
    }
}

static void shape_controller(void) {
    struct emu_xhci *emu = &w.emu;
    uint8_t ports = next8();
    size_t usb2 = 2;
    size_t usb3 = 2;
    if (ports != 0) {
        usb2 = ports & 0xf;
        usb3 = (size_t)(ports >> 4);
        usb3 = usb3 < EMU_XHCI_PORTS - usb2 ? usb3 : EMU_XHCI_PORTS - usb2;
    }
    emu_xhci_init(emu, usb2, usb3);
    emu->quiet = true;
    emu->read_hook = read_hook;
    uint8_t flags = next8();
    emu->pci_mode = (flags & 1) != 0;
    emu->irq = (flags & 2) != 0;
    emu->legacy = (flags & 4) != 0;
    emu->bios_owned = (flags & 8) != 0;
    emu->bios_keeps = (flags & 0x10) != 0;
    emu->csz = (flags & 0x20) != 0;
    emu->ac64 = (flags & 0x40) == 0;
    emu->ppc = (flags & 0x80) == 0;
    emu_xhci_build_ext(emu);
    uint8_t id = next8();
    uint16_t vendor = pci_ids[0][0];
    uint16_t device = pci_ids[0][1];
    if (id < sizeof(pci_ids) / sizeof(pci_ids[0])) {
        vendor = pci_ids[id][0];
        device = pci_ids[id][1];
    } else if (id == 0xff) {
        vendor = next16();
        device = next16();
    } else if (id == 0xfe) {
        // Gone before it starts: every register reads as all ones.
        emu->gone = true;
    } else if (id == 0xfb) {
        endless_ext(emu);
    }
    put16(&emu->pci[0], vendor);
    put16(&emu->pci[2], device);
    emu->pci[8] = next8();
    emu->quirks = next8();
    // Intel's routing: the ports firmware routed here, and those it may.
    uint8_t routing = next8();
    emu->intel_routing = (routing & 1) != 0;
    emu->pci[0xd0] = (uint8_t)(routing >> 1);
    emu->pci[0xd8] = (uint8_t)(routing >> 4);
    emu->pci[0xd4] = (routing & 0x80) != 0 ? 0x0f : 0xff;
    shape_caps(emu);
    uint8_t knobs1 = next8();
    emu->hcrst_hangs = (knobs1 & 1) != 0;
    emu->cnr_hangs = (knobs1 & 2) != 0;
    emu->start_hangs = (knobs1 >> 2) & 3;
    if ((knobs1 & 0x0f) != 0) {
        w.pristine = false;
    }
    if ((knobs1 & 0x10) != 0) {
        // Found running, as firmware may leave it, perhaps slow to halt.
        emu->usbcmd = 1;
        emu->usbsts = 0;
        emu->halt_ns = (knobs1 & 0x20) != 0 ? 30 * (uint64_t)1000000 : emu->halt_ns;
        w.pristine &= (knobs1 & 0x20) == 0;
    }
    emu->crcr_64 = (knobs1 & 0x40) != 0;
    emu->ports_powered = (knobs1 & 0x80) != 0;
    uint8_t knobs2 = next8();
    emu->save_fails = (knobs2 & 1) != 0;
    emu->save_hangs = (knobs2 & 2) != 0;
    emu->restore_fails = (knobs2 & 4) != 0;
    emu->restore_hangs = (knobs2 & 8) != 0;
    if ((knobs2 & 0x0a) != 0) {
        w.pristine = false;
    }
    // Slow controllers, whose links train and ports reset as late as they may.
    if ((knobs2 & 0x10) != 0) {
        emu->train_ns = 100 * (uint64_t)1000000;
        emu->port_reset_ns = 20 * (uint64_t)1000000;
    }
    // A controller that never gets there is waited for by reading the clock in
    // a loop, which a clock moving on with each read of USBSTS ends sooner.
    if ((knobs2 & 0x20) != 0 || (knobs1 & 0x0f) != 0 || (knobs2 & 0x0a) != 0) {
        emu->read_ns = 100000;
    }
    // An allocation of the controller's start failing.
    if ((knobs2 & 0x40) != 0) {
        w.start_fails = 1 + (size_t)next8();
    }
    // The bus addresses the glue gives (see glue_iommu()).
    glue_iommu((knobs2 & 0x80) != 0 ? GLUE_IOMMU_HIGH : GLUE_IOMMU_MIXED);
}

int LLVMFuzzerTestOneInput(const uint8_t *data, size_t size);

int LLVMFuzzerTestOneInput(const uint8_t *data, size_t size) {
    glue_reset();
    memset(&w, 0, sizeof(struct world));
    w.pristine = true;
    w.work = WORK;
    for (size_t i = 0; i < BIG; i++) {
        w.xfers[i].buf = bufs[i] + XFER_BYTES / 2;
        w.xfers[i].room = XFER_BYTES;
        w.xfers[i].packets = packets[i];
    }
    w.xfers[BIG].buf = big_buf;
    w.xfers[BIG].room = BIG_BYTES;
    w.xfers[BIG].packets = big_packets;
    in = (struct input){ data, size, 0 };
    shape_controller();
    w.emu.pristine = &w.pristine;
    shape_devices();
    glue_fail_alloc(w.start_fails);
    int added = emu_xhci_add(&w.emu, &w.hc);
    glue_fail_alloc(0);
    if (added == TENDRIL_OK) {
        for (size_t i = 0; i < STEPS && in.pos < in.size; i++) {
            step();
        }
        glue_fail_alloc(0);
        glue_map_fail(0);
        for (size_t p = 1; p <= w.emu.num_ports; p++) {
            emu_xhci_plug(&w.emu, (uint8_t)p, NULL);
        }
        emu_xhci_run(&w.emu, 1000);
        tendril_hc_remove(w.hc);
        w.hc = NULL;
    }
    for (size_t i = 0; i < SLOTS; i++) {
        if (w.xfers[i].busy) {
            fail("a transfer never completed");
        }
    }
    for (size_t i = 0; i < PENDING; i++) {
        if (w.pending[i].busy) {
            fail("an operation never completed");
        }
    }
    if (glue_outstanding() != 0) {
        fprintf(stderr, "fuzz_hcd_xhci: %zu allocations left\n", glue_outstanding());
        abort();
    }
    if (w.pristine && w.emu.errors != 0) {
        size_t shown = w.emu.errors < EMU_XHCI_ERRORS ? w.emu.errors : EMU_XHCI_ERRORS;
        for (size_t i = 0; i < shown; i++) {
            fprintf(stderr, "fuzz_hcd_xhci: emulator: %s\n", w.emu.error[i]);
        }
        fail("the driver broke the emulator's rules");
    }
    emu_xhci_fini(&w.emu);
    return 0;
}
