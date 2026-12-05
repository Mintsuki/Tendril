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

// The OHCI driver over the emulated controller, which the input builds and
// then leads astray. Its head gives the controller as firmware left it: its
// PCI identity, HcRevision, the root hub's descriptor registers, HcControl and
// HcFmInterval, and what SMM does. The rest is a run of events: devices
// plugged in and out of the root ports and of a hub, transfers of every kind
// submitted and cancelled, halts, resets, suspends, changes of setting, and
// system sleep, faults on the bus, the host's allocations and mappings
// failing, and the controller going wrong, within the specification and
// outside it: interrupts raised for nothing or never, port status bits that
// lie, a frame number that jumps, and condition codes, buffer pointers, and
// HeadP written back wrongly.
//
// At the end everything is unplugged and the controller removed, which must
// give back every allocation and complete every transfer exactly once. Where
// the controller kept to the specification, the driver must have too: the
// emulator saw nothing against it, and no data toggle out of step.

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
#include <host/emu_ohci.h>
#include <host/glue.h>
#include <host/model.h>
#include <host/model_loop.h>

#define NS_PER_MS ((uint64_t)1000000)

// Fake time the events may take, past the controller's start.
#define TIME_LIMIT_MS 6000
#define MAX_EVENTS 96

// The models: two gadgets, one at full speed and one at low, the loopback
// device, and a hub, which goes on a root port only. A root port or a hub port
// holds a model's index, or NONE.
#define GADGETS 2
#define LOOP GADGETS
#define HUB (GADGETS + 1)
#define MODELS (GADGETS + 2)
#define NONE SIZE_MAX
#define ROOT_PORTS 4
#define HUB_PORTS 4

#define GADGET_VENDOR 0x1234
#define GADGET_PRODUCT 0x0200
#define GADGET_EPS 6

// Transfers the fuzzer has under way, each with a buffer of its own in memory
// below 4 GiB, or above, which the core bounces.
#define SLOTS 24
#define ISO_PACKETS 24
#define SLOT_ROOM ((size_t)0x3000)
#define ARENA_SIZE (SLOTS * SLOT_ROOM + (size_t)0x1000)

// Changes to make to the descriptors the controller writes back next.
#define PLANS 16

// A vendor device: interface 0 holds, in alternate setting 0, bulk, interrupt,
// and isochronous endpoints both ways, and in setting 1 two of them, with
// other sizes. IN endpoints give `in_size` bytes of a pattern; either way they
// NAK where told to.
struct gadget {
    struct model_device device;
    uint8_t device_desc[18];
    uint8_t config[9 + 2 * 9 + 7 * (GADGET_EPS + 2)];
    const uint8_t *configs[1];
    size_t in_size;
    bool nak_in;
    bool nak_out;
};

struct slot {
    struct tendril_transfer xfer;
    struct tendril_iso_packet packets[ISO_PACKETS];
    // Bytes of the buffer the caller mapped itself.
    size_t mapped;
    bool busy;
};

// A change to a descriptor written back: `what` picks the fields, and `value`
// and `pointer` give what goes there.
struct plan {
    uint8_t what;
    uint8_t value;
    uint32_t pointer;
};

#define PLAN_CC 0x01
#define PLAN_CBP 0x02
#define PLAN_TOGGLE 0x04
#define PLAN_HALT 0x08
#define PLAN_CARRY 0x10
#define PLAN_SKIP_AHEAD 0x20
#define PLAN_STRAY 0x40
#define PLAN_PSW 0x80

struct world {
    struct emu_ohci emu;
    struct gadget gadgets[GADGETS];
    struct model_loop loop;
    struct model_hub hub;
    size_t root[ROOT_PORTS];
    size_t hub_ports[HUB_PORTS];
    size_t root_ports;
    struct slot slots[SLOTS];
    struct plan plans[PLANS];
    size_t plan_head;
    size_t plan_count;
    // Whether the controller kept to the specification so far.
    bool lawful;
    // An HCCA that a sleep left wrong, until the driver gives another.
    uint32_t wrong_hcca;
    uint64_t deadline;
};

static struct world w;
static uint8_t *arena;
static uint8_t high[SLOTS][SLOT_ROOM];

struct input {
    const uint8_t *data;
    size_t size;
    size_t pos;
};

static uint8_t next(struct input *in) {
    return in->pos < in->size ? in->data[in->pos++] : 0;
}

static uint16_t next16(struct input *in) {
    uint16_t low = next(in);
    return (uint16_t)(low | next(in) << 8);
}

static uint32_t next32(struct input *in) {
    uint32_t low = next16(in);
    return low | (uint32_t)next16(in) << 16;
}

// Set from FUZZ_HCD_OHCI_TRACE: each event and transfer is printed.
static bool tracing;

static void fail(const char *why) {
    fprintf(stderr, "fuzz_hcd_ohci: %s\n", why);
    abort();
}

static void ignore(void *ctx, int status) {
    (void)ctx;
    (void)status;
}

// Memory, by bus address, as the controller reaches it

static uint32_t load32(uint32_t address) {
    const uint8_t *p = glue_dma_reach("fuzz_hcd_ohci", address, 4);
    return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

static void store32(uint32_t address, uint32_t value) {
    uint8_t *p = glue_dma_reach("fuzz_hcd_ohci", address, 4);
    for (size_t i = 0; i < 4; i++) {
        p[i] = (uint8_t)(value >> (8 * i));
    }
}

static void store16(uint32_t address, uint16_t value) {
    uint8_t *p = glue_dma_reach("fuzz_hcd_ohci", address, 2);
    p[0] = (uint8_t)value;
    p[1] = (uint8_t)(value >> 8);
}

// The gadgets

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
        if (g->nak_out) {
            return MODEL_PENDING;
        }
        *actual = length;
        return TENDRIL_OK;
    }
    if (g->nak_in) {
        return MODEL_PENDING;
    }
    size_t n = length < g->in_size ? length : g->in_size;
    for (size_t i = 0; i < n; i++) {
        data[i] = (uint8_t)(address + i);
    }
    *actual = n;
    return TENDRIL_OK;
}

static const struct model_ops gadget_ops = { gadget_control, gadget_transfer, NULL };

static uint8_t *put_endpoint(
    uint8_t *p,
    uint8_t address,
    uint8_t type,
    uint16_t mps,
    uint8_t ival
) {
    const uint8_t e[] = {
        7, TENDRIL_DT_ENDPOINT, address, type, (uint8_t)mps, (uint8_t)(mps >> 8), ival
    };
    memcpy(p, e, sizeof(e));
    return p + sizeof(e);
}

static uint8_t *put_interface(uint8_t *p, uint8_t alt, uint8_t endpoints) {
    const uint8_t i[] = {
        9, TENDRIL_DT_INTERFACE, 0, alt, endpoints, TENDRIL_CLASS_VENDOR, 0, 0, 0
    };
    memcpy(p, i, sizeof(i));
    return p + sizeof(i);
}

// A gadget at `speed`, its packet sizes and intervals from the input.
static void gadget_init(struct gadget *g, int speed, struct input *in) {
    memset(g, 0, sizeof(struct gadget));
    uint8_t sizes = next(in);
    uint8_t intr_mps = next(in);
    uint8_t intr_ival = next(in);
    uint16_t iso = next16(in);
    uint8_t wake = next(in);
    const uint8_t device[] = {
        18, TENDRIL_DT_DEVICE, 0x10, 0x01, 0, 0, 0, (uint8_t)(8 << (sizes & 3)),
        (uint8_t)GADGET_VENDOR, GADGET_VENDOR >> 8, (uint8_t)GADGET_PRODUCT, GADGET_PRODUCT >> 8,
        0x00, 0x01, 0, 0, 0, 1
    };
    memcpy(g->device_desc, device, sizeof(device));
    uint16_t bulk_mps = (uint16_t)(8 << ((sizes >> 2) & 3));
    uint16_t iso_mps = iso & 0x3ff;
    uint8_t iso_ival = (uint8_t)(1 + ((iso >> 10) & 3));
    uint8_t *p = g->config + 9;
    p = put_interface(p, 0, GADGET_EPS);
    p = put_endpoint(p, 0x81, TENDRIL_ENDPOINT_XFER_BULK, bulk_mps, 0);
    p = put_endpoint(p, 0x02, TENDRIL_ENDPOINT_XFER_BULK, bulk_mps, 0);
    p = put_endpoint(p, 0x83, TENDRIL_ENDPOINT_XFER_INT, intr_mps & 0x7f, intr_ival);
    p = put_endpoint(p, 0x04, TENDRIL_ENDPOINT_XFER_INT, (intr_mps >> 1) & 0x7f, intr_ival);
    p = put_endpoint(p, 0x85, TENDRIL_ENDPOINT_XFER_ISOC, iso_mps, iso_ival);
    p = put_endpoint(p, 0x06, TENDRIL_ENDPOINT_XFER_ISOC, iso_mps, 1);
    p = put_interface(p, 1, 2);
    p = put_endpoint(p, 0x81, TENDRIL_ENDPOINT_XFER_BULK, 8, 0);
    p = put_endpoint(p, 0x06, TENDRIL_ENDPOINT_XFER_ISOC, (uint16_t)(iso_mps >> 1), iso_ival);
    size_t total = (size_t)(p - g->config);
    const uint8_t head[] = {
        9, TENDRIL_DT_CONFIGURATION, (uint8_t)total, (uint8_t)(total >> 8), 1, 1, 0,
        (uint8_t)(0xc0 | (wake & 0x20)), 0
    };
    memcpy(g->config, head, sizeof(head));
    g->configs[0] = g->config;
    g->in_size = 64;
    g->device.ops = &gadget_ops;
    g->device.ctx = g;
    g->device.speed = speed;
    g->device.device = g->device_desc;
    g->device.configs = g->configs;
    g->device.num_configs = 1;
}

static struct model_device *model_of(size_t which) {
    if (which < GADGETS) {
        return &w.gadgets[which].device;
    }
    return which == LOOP ? &w.loop.device : &w.hub.device;
}

static bool plugged(size_t which) {
    for (size_t i = 0; i < ROOT_PORTS; i++) {
        if (w.root[i] == which) {
            return true;
        }
    }
    for (size_t i = 0; i < HUB_PORTS; i++) {
        if (w.hub_ports[i] == which) {
            return true;
        }
    }
    return false;
}

// The devices present, the hub's children after the root ports' devices.
static struct tendril_device *device(uint8_t pick) {
    struct tendril_device *devs[ROOT_PORTS + HUB_PORTS];
    size_t n = 0;
    for (size_t p = 1; p <= w.root_ports; p++) {
        struct tendril_device *dev = tendril_hc_port_device(w.emu.hc, (uint8_t)p);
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
    return n != 0 ? devs[pick % n] : NULL;
}

static bool is_hub(struct tendril_device *dev) {
    return tendril_device_descriptor(dev)->device_class == TENDRIL_CLASS_HUB;
}

static bool is_loop(struct tendril_device *dev) {
    const struct tendril_device_descriptor *d = tendril_device_descriptor(dev);
    return tendril_le16(d->vendor_id) == MODEL_LOOP_VENDOR
        && tendril_le16(d->product_id) == MODEL_LOOP_PRODUCT;
}

// Endpoint 0, or one of interface 0's, but never a hub's, whose driver has it.
static struct tendril_endpoint *endpoint(struct tendril_device *dev, uint8_t pick) {
    struct tendril_interface *intf = NULL;
    if (!is_hub(dev)) {
        intf = tendril_device_find_interface(dev, 0);
    }
    size_t count = intf != NULL ? tendril_interface_num_endpoints(intf) : 0;
    size_t i = pick % (count + 1);
    return i == count ? tendril_device_ep0(dev) : tendril_interface_endpoint(intf, i);
}

// Transfers

static void unmap_own(struct slot *s) {
    if (s->mapped != 0) {
        tendril_glue_dma_unmap(
            NULL, s->xfer.buffer, s->mapped, TENDRIL_DMA_BIDIRECTIONAL, s->xfer.dma
        );
        s->mapped = 0;
    }
}

// A buffer the caller mapped itself, where the glue maps it whole.
static void map_own(struct slot *s) {
    struct tendril_transfer *x = &s->xfer;
    size_t length = x->length;
    if (tendril_endpoint_type(x->endpoint) == TENDRIL_ENDPOINT_XFER_CONTROL) {
        length = tendril_le16(x->setup.length);
    }
    x->dma = (uint64_t)(uintptr_t)x->buffer;
    size_t got = 0;
    if (length != 0) {
        got = tendril_glue_dma_map(NULL, x->buffer, length, TENDRIL_DMA_BIDIRECTIONAL, &x->dma);
        s->mapped = got < length ? got : length;
    }
    if (got >= length) {
        x->flags |= TENDRIL_XFER_DMA;
    } else {
        unmap_own(s);
    }
}

static void slot_done(struct tendril_transfer *xfer) {
    struct slot *s = xfer->context;
    if (!s->busy) {
        fail("a transfer completed twice");
    }
    s->busy = false;
    unmap_own(s);
    if (tracing) {
        fprintf(
            stderr, "slot %zu: %s, %zu bytes\n",
            (size_t)(s - w.slots), tendril_status_str(xfer->status), xfer->actual
        );
    }
    size_t length = xfer->length;
    if (tendril_endpoint_type(xfer->endpoint) == TENDRIL_ENDPOINT_XFER_CONTROL) {
        length = tendril_le16(xfer->setup.length);
    }
    if (xfer->actual > length) {
        fail("a transfer moved more than its buffer");
    }
    if (xfer->status < TENDRIL_OK || xfer->status > TENDRIL_ERR_RESET) {
        fail("a transfer completed with a status of no meaning");
    }
    if (tendril_endpoint_type(xfer->endpoint) == TENDRIL_ENDPOINT_XFER_ISOC) {
        for (size_t i = 0; i < xfer->num_iso_packets; i++) {
            if (s->packets[i].actual > s->packets[i].length) {
                fail("an isochronous packet moved more than its length");
            }
        }
    }
}

// A length for a transfer on an endpoint of packets of `mps`.
static size_t pick_length(uint8_t pick, size_t mps, size_t room) {
    size_t n;
    switch (pick & 7) {
        case 0: {
            n = 0;
            break;
        }
        case 1: {
            n = mps - 1;
            break;
        }
        case 2: {
            n = mps;
            break;
        }
        case 3: {
            n = mps + 1;
            break;
        }
        case 4: {
            n = 4096;
            break;
        }
        case 5: {
            n = 4096 + mps;
            break;
        }
        default: {
            n = (size_t)(pick >> 3) * 97;
            break;
        }
    }
    return n < room ? n : room;
}

static void setup_request(
    struct tendril_transfer *xfer,
    struct tendril_device *dev,
    uint8_t pick
) {
    uint8_t vendor_in = TENDRIL_DIR_IN | TENDRIL_TYPE_VENDOR;
    uint8_t vendor_out = TENDRIL_DIR_OUT | TENDRIL_TYPE_VENDOR;
    struct tendril_setup *s = &xfer->setup;
    size_t length = xfer->length;
    s->request_type = TENDRIL_DIR_IN;
    s->request = TENDRIL_REQ_GET_DESCRIPTOR;
    s->value = 0;
    s->index = 0;
    switch (pick & 7) {
        case 0: {
            s->value = tendril_le16(TENDRIL_DT_DEVICE << 8);
            break;
        }
        case 1: {
            s->value = tendril_le16(TENDRIL_DT_CONFIGURATION << 8);
            break;
        }
        case 2: {
            s->value = tendril_le16((uint16_t)(TENDRIL_DT_STRING << 8 | ((pick >> 3) & 3)));
            break;
        }
        case 3: {
            s->request = TENDRIL_REQ_GET_STATUS;
            length = length < 2 ? length : 2;
            break;
        }
        case 4: {
            s->request_type = (pick & 0x80) != 0 ? vendor_in : vendor_out;
            s->request = MODEL_LOOP_STORE;
            break;
        }
        case 5: {
            s->request_type = vendor_in;
            s->request = MODEL_LOOP_NEVER;
            break;
        }
        case 6: {
            // Halts an endpoint of the loopback device.
            s->request_type = vendor_out;
            s->request = is_loop(dev) ? MODEL_LOOP_HALT : 0x77;
            s->index = tendril_le16((pick & 0x80) != 0 ? 0x81 : 0x02);
            length = 0;
            break;
        }
        default: {
            s->request_type = (pick & 0x80) != 0 ? vendor_in : vendor_out;
            s->request = 0x77;
            break;
        }
    }
    s->length = tendril_le16((uint16_t)length);
}

static void submit(struct input *in) {
    uint8_t which = next(in);
    uint8_t ep_pick = next(in);
    uint8_t len_pick = next(in);
    uint8_t flags = next(in);
    uint8_t offset = next(in);
    uint8_t extra = next(in);
    uint8_t extra2 = next(in);
    struct slot *s = &w.slots[which % SLOTS];
    struct tendril_device *dev = device(next(in));
    if (s->busy || dev == NULL) {
        return;
    }
    struct tendril_endpoint *ep = endpoint(dev, ep_pick);
    int type = tendril_endpoint_type(ep);
    size_t mps = tendril_endpoint_max_packet(ep);
    size_t at = (size_t)(s - w.slots);
    size_t start = (size_t)offset * 16;
    uint8_t *buf = (flags & 0x08) != 0 ? high[at] : arena + at * SLOT_ROOM;
    size_t room = SLOT_ROOM - start;
    tendril_transfer_init(&s->xfer, ep);
    s->xfer.buffer = buf + start;
    s->xfer.flags = flags & (TENDRIL_XFER_SHORT_NOT_OK | TENDRIL_XFER_ZERO_PACKET);
    static const uint32_t timeouts[] = { 0, 20, 100, 1000 };
    s->xfer.timeout_ms = timeouts[(flags >> 5) & 3];
    s->xfer.callback = slot_done;
    s->xfer.context = s;
    if (type == TENDRIL_ENDPOINT_XFER_ISOC) {
        size_t count = 1 + (size_t)extra % ISO_PACKETS;
        size_t total = 0;
        for (size_t i = 0; i < count; i++) {
            size_t n = (size_t)(len_pick + i * extra2) % (mps + 1);
            if ((len_pick & 0x80) != 0) {
                n = (i & 1) != 0 ? 0 : mps;
            }
            if (total + n > room) {
                n = 0;
            }
            s->packets[i].length = n;
            total += n;
        }
        s->xfer.length = total;
        s->xfer.num_iso_packets = count;
        s->xfer.iso_packets = s->packets;
        if ((flags & 0x10) != 0) {
            s->xfer.flags |= TENDRIL_XFER_ISO_ASAP;
        } else {
            uint32_t frame = tendril_hc_frame_number(w.emu.hc);
            s->xfer.start_frame = frame + (uint32_t)(int8_t)extra2 * 3;
        }
    } else {
        s->xfer.length = pick_length(len_pick, mps, room);
        if (type == TENDRIL_ENDPOINT_XFER_CONTROL) {
            setup_request(&s->xfer, dev, extra);
        }
    }
    if ((flags & 0x80) != 0) {
        // The buffer the controller writes shows what it wrote where.
        memset(buf + start, 0x5a, s->xfer.length < room ? s->xfer.length : room);
    }
    if ((flags & 0x04) != 0 && (flags & 0x08) == 0) {
        map_own(s);
    }
    s->busy = true;
    int st = tendril_transfer_submit(&s->xfer);
    if (st != TENDRIL_OK) {
        s->busy = false;
        unmap_own(s);
    }
    if (tracing) {
        fprintf(
            stderr, "slot %zu: endpoint %02x, %zu bytes: %s\n",
            at, tendril_endpoint_address(ep), s->xfer.length, tendril_status_str(st)
        );
    }
}

static void cancel(uint8_t pick) {
    struct slot *s = &w.slots[pick % SLOTS];
    if (s->busy) {
        tendril_transfer_cancel(&s->xfer);
    }
}

// What the controller writes back, as the plans change it

static void writeback(struct emu_ohci *emu, uint32_t ed, uint32_t td, int kind) {
    (void)emu;
    if (w.plan_count == 0) {
        return;
    }
    struct plan *p = &w.plans[w.plan_head];
    w.plan_head = (w.plan_head + 1) % PLANS;
    w.plan_count--;
    bool iso = kind == EMU_OHCI_WB_ITD || kind == EMU_OHCI_WB_PACKET;
    // The controller goes on working on a TD served part way, from where its
    // CurrentBufferPointer says: only a retired one's may change.
    bool retired = kind == EMU_OHCI_WB_TD || kind == EMU_OHCI_WB_ITD;
    uint32_t flags = load32(td);
    if ((p->what & PLAN_CC) != 0) {
        flags = (flags & 0x0fffffff) | (uint32_t)(p->value & 15) << 28;
    }
    if ((p->what & PLAN_TOGGLE) != 0 && !iso) {
        flags = (flags & ~((uint32_t)3 << 24)) | (uint32_t)(p->value >> 4 & 3) << 24;
    }
    store32(td, flags);
    if ((p->what & PLAN_CBP) != 0 && retired && !iso) {
        store32(td + 4, p->pointer);
    }
    if ((p->what & PLAN_PSW) != 0 && iso) {
        store16(td + 16 + 2 * (uint32_t)(p->value & 7), (uint16_t)p->pointer);
    }
    uint32_t head = load32(ed + 8);
    if ((p->what & PLAN_HALT) != 0) {
        head ^= 1;
    }
    if ((p->what & PLAN_CARRY) != 0) {
        head ^= 2;
    }
    if ((p->what & PLAN_SKIP_AHEAD) != 0) {
        head = (load32(ed + 4) & ~(uint32_t)15) | (head & 3);
    }
    // A HeadP that points at no TD only halted, which the controller then
    // leaves alone, so that it never follows the pointer itself.
    if ((p->what & PLAN_STRAY) != 0) {
        head = (p->pointer & ~(uint32_t)15) | 1;
    }
    store32(ed + 8, head);
}

static void add_plans(struct input *in) {
    size_t count = 1 + next(in) % 4;
    for (size_t i = 0; i < count && w.plan_count < PLANS; i++) {
        struct plan *p = &w.plans[(w.plan_head + w.plan_count) % PLANS];
        p->what = next(in);
        p->value = next(in);
        p->pointer = next32(in);
        w.plan_count++;
    }
}

// Events

static void plug_root(uint8_t arg) {
    size_t which = (size_t)arg % MODELS;
    size_t port = (size_t)(arg >> 2) % w.root_ports;
    if (w.root[port] == NONE && !plugged(which)) {
        w.root[port] = which;
        emu_ohci_plug(&w.emu, (uint8_t)(port + 1), model_of(which));
    }
}

static void unplug_root(uint8_t arg) {
    size_t port = (size_t)arg % w.root_ports;
    if (w.root[port] != NONE) {
        w.root[port] = NONE;
        emu_ohci_plug(&w.emu, (uint8_t)(port + 1), NULL);
    }
}

static void plug_hub(uint8_t arg) {
    size_t which = (size_t)arg % (GADGETS + 1);
    size_t port = (size_t)(arg >> 2) % HUB_PORTS;
    if (w.hub_ports[port] == NONE && !plugged(which)) {
        w.hub_ports[port] = which;
        model_hub_plug(&w.hub, port + 1, model_of(which));
    }
}

static void unplug_hub(uint8_t arg) {
    size_t port = (size_t)arg % HUB_PORTS;
    if (w.hub_ports[port] != NONE) {
        w.hub_ports[port] = NONE;
        model_hub_plug(&w.hub, port + 1, NULL);
    }
}

static void run(uint8_t arg) {
    uint64_t ms = arg < 128 ? arg : (uint64_t)(arg - 128) * 16;
    uint64_t now = glue_time();
    if (now >= w.deadline) {
        return;
    }
    if (now + ms * NS_PER_MS > w.deadline) {
        ms = (w.deadline - now) / NS_PER_MS + 1;
    }
    emu_ohci_run(&w.emu, ms);
}

static void device_op(struct input *in) {
    uint8_t op = next(in);
    uint8_t arg = next(in);
    struct tendril_device *dev = device(next(in));
    if (dev == NULL) {
        return;
    }
    switch (op % 8) {
        case 0: {
            struct tendril_interface *intf = NULL;
            if (!is_hub(dev)) {
                intf = tendril_device_find_interface(dev, 0);
            }
            if (intf != NULL) {
                (void)tendril_interface_set_alt(intf, arg % 3, ignore, NULL);
            }
            break;
        }
        case 1: {
            (void)tendril_device_set_configuration(dev, arg % 3, ignore, NULL);
            break;
        }
        case 2: {
            (void)tendril_device_reset(dev, ignore, NULL);
            break;
        }
        case 3: {
            (void)tendril_device_suspend(dev, (arg & 1) != 0, ignore, NULL);
            break;
        }
        case 4: {
            (void)tendril_device_resume(dev, ignore, NULL);
            break;
        }
        case 5: {
            (void)tendril_endpoint_clear_halt(endpoint(dev, arg), ignore, NULL);
            break;
        }
        case 6: {
            static char name[64];
            (void)tendril_device_read_string(dev, arg % 4, name, sizeof(name), ignore, NULL);
            break;
        }
        default: {
            // The device stalls an endpoint until its halt is cleared.
            struct tendril_endpoint *ep = endpoint(dev, arg);
            if (ep != tendril_device_ep0(dev)) {
                for (size_t i = 0; i < MODELS; i++) {
                    struct model_device *m = model_of(i);
                    if (m->address == tendril_device_address(dev) && plugged(i)) {
                        m->halted |= model_halt_bit(tendril_endpoint_address(ep));
                    }
                }
            }
            break;
        }
    }
}

static void gadget_op(uint8_t arg, uint8_t size) {
    struct gadget *g = &w.gadgets[arg % GADGETS];
    g->nak_in = (arg & 2) != 0;
    g->nak_out = (arg & 4) != 0;
    g->in_size = (size_t)size * ((arg & 8) != 0 ? 16 : 1);
    if ((arg & 0x10) != 0) {
        w.loop.interrupts_left += size % 4;
    }
}

static void inject(struct input *in) {
    uint8_t pick = next(in);
    uint8_t cc = next(in) & 15;
    uint8_t after = next(in);
    uint8_t count = next(in);
    struct tendril_device *dev = device(pick);
    bool room = false;
    for (size_t i = 0; i < EMU_OHCI_INJECTIONS; i++) {
        room |= w.emu.injections[i].count == 0;
    }
    if (dev == NULL || !room) {
        return;
    }
    // Codes a TD retires with only outside the specification: no error with
    // nothing moved, those not used, and those left for software.
    if (cc == 0 || cc == 10 || cc == 11 || cc >= 14) {
        w.lawful = false;
    }
    emu_ohci_inject(
        &w.emu, tendril_device_address(dev), (pick >> 4) & 15, cc, after % 8, 1 + count % 4
    );
}

static void port_op(uint8_t op, uint8_t arg) {
    uint8_t port = (uint8_t)(1 + (size_t)(arg >> 2) % w.root_ports);
    switch (op % 6) {
        case 0: {
            emu_ohci_over_current(&w.emu, port, (arg & 1) != 0);
            break;
        }
        case 1: {
            emu_ohci_port_error(&w.emu, port);
            break;
        }
        case 2: {
            (void)emu_ohci_wake(&w.emu, port);
            break;
        }
        case 3: {
            model_hub_over_current(&w.hub, (size_t)(arg >> 2) % HUB_PORTS + 1, (arg & 1) != 0);
            break;
        }
        case 4: {
            (void)model_hub_wake(&w.hub, (size_t)(arg >> 2) % HUB_PORTS + 1);
            break;
        }
        default: {
            // A spurious interrupt, or the host's handler called anyway.
            (void)tendril_hc_irq(w.emu.hc);
            break;
        }
    }
}

static void controller_op(uint8_t op, uint8_t arg) {
    emu_ohci_sync(&w.emu);
    switch (op % 8) {
        case 0: {
            emu_ohci_fail(&w.emu);
            break;
        }
        case 1: {
            if (arg == 0x5a) {
                w.emu.gone = true;
            }
            break;
        }
        case 2: {
            w.emu.gone_after = (size_t)arg * 8 + 1;
            break;
        }
        case 3: {
            w.emu.skip_periodic = arg % 32;
            break;
        }
        case 4: {
            w.emu.td_packets = arg % 4;
            break;
        }
        case 5: {
            w.emu.td_budget = arg % 8;
            break;
        }
        case 6: {
            w.emu.hcr_stuck = (arg & 1) != 0;
            break;
        }
        default: {
            // It loses power with no system sleep to explain it.
            w.lawful = false;
            emu_ohci_power_loss(&w.emu);
            break;
        }
    }
}

// Whether the controller, still there, runs on the HCCA the driver gave it.
static bool controller_runs(void) {
    uint32_t state = w.emu.control & EMU_OHCI_HCFS_MASK;
    return w.emu.hcca != 0 && w.emu.hcca != w.wrong_hcca && !w.emu.gone && w.emu.started
        && !w.emu.halted && !w.emu.resetting && state == EMU_OHCI_HCFS_OPERATIONAL;
}

static void sleep_op(uint8_t arg) {
    // Only a controller running on the HCCA the driver gave it may be left in
    // another state, which runs it, or with another HCCA.
    bool sane = controller_runs();
    if (tendril_hc_suspend(w.emu.hc, (arg & 1) != 0) != TENDRIL_OK) {
        return;
    }
    emu_ohci_sync(&w.emu);
    switch ((arg >> 1) % 6) {
        case 0: {
            emu_ohci_power_loss(&w.emu);
            break;
        }
        case 1: {
            (void)emu_ohci_wake(&w.emu, (uint8_t)(1 + (size_t)(arg >> 4) % w.root_ports));
            break;
        }
        case 2: {
            // Left in another state, its HCCA as it was.
            if (sane) {
                w.lawful = false;
                w.emu.control = (w.emu.control & ~EMU_OHCI_HCFS_MASK)
                              | (uint32_t)(arg >> 4 & 3) << 6;
            }
            break;
        }
        case 3: {
            uint32_t flip = (uint32_t)(arg & 0xf0) << 4;
            if (sane && flip != 0) {
                w.lawful = false;
                w.emu.hcca ^= flip;
                w.wrong_hcca = w.emu.hcca;
            }
            break;
        }
        case 4: {
            // Polled while asleep.
            emu_ohci_run(&w.emu, (uint64_t)(arg >> 4) * 4);
            break;
        }
        default: {
            // Taken away while asleep.
            if ((arg & 0x80) != 0) {
                w.emu.gone = true;
            }
            break;
        }
    }
    (void)tendril_hc_resume(w.emu.hc);
}

static void host_op(uint8_t op, uint8_t arg) {
    switch (op % 4) {
        case 0: {
            glue_fail_alloc((size_t)arg % 32);
            break;
        }
        case 1: {
            glue_map_fail((size_t)arg % 8);
            break;
        }
        case 2: {
            static const size_t splits[] = { 0, 4096, 8192, 64 };
            glue_map_split(splits[arg & 3]);
            break;
        }
        default: {
            glue_map_overrun((arg & 1) != 0);
            break;
        }
    }
}

// The controller outside the specification.
static void lawless_op(struct input *in) {
    uint8_t op = next(in);
    uint8_t a = next(in);
    uint8_t b = next(in);
    w.lawful = false;
    emu_ohci_sync(&w.emu);
    switch (op % 8) {
        case 0: {
            w.emu.status |= (uint32_t)(a & 0x7f) | (uint32_t)(b & 1) << 30;
            break;
        }
        case 1: {
            w.emu.status_drop = (uint32_t)(a & 0x7f) | (uint32_t)(b & 1) << 30;
            break;
        }
        case 2: {
            size_t port = (size_t)b % EMU_OHCI_PORTS;
            w.emu.port_flip[port] = (uint32_t)(a & 0x1f) | (uint32_t)(a >> 5 & 3) << 8
                                  | (uint32_t)(b >> 4 & 0x1f) << 16;
            break;
        }
        case 3: {
            size_t port = (size_t)b % EMU_OHCI_PORTS;
            w.emu.ports[port].change |= (uint32_t)(a & 0x1f) << 16;
            w.emu.status |= EMU_OHCI_RHSC;
            break;
        }
        case 4: {
            w.emu.rh_status_flip = (uint32_t)(a & 3) | (uint32_t)(b & 3) << 16;
            break;
        }
        case 5: {
            w.emu.fm_number = (uint32_t)(a | b << 8);
            break;
        }
        case 6: {
            add_plans(in);
            break;
        }
        default: {
            // The HCCA's frame number and done head, which the driver never
            // reads, while the controller runs on the HCCA the driver gave it,
            // rather than one a sleep left wrong.
            if (controller_runs()) {
                store32(w.emu.hcca + 0x80, next32(in));
                store32(w.emu.hcca + 0x84, next32(in));
            }
            break;
        }
    }
}

static void event(struct input *in) {
    if (tracing) {
        size_t n = in->size - in->pos < 8 ? in->size - in->pos : 8;
        fprintf(stderr, "[%llu ms] event", (unsigned long long)(glue_time() / NS_PER_MS));
        for (size_t i = 0; i < n; i++) {
            fprintf(stderr, " %02x", in->data[in->pos + i]);
        }
        fprintf(stderr, "\n");
    }
    uint8_t op = next(in);
    switch (op % 16) {
        case 0: {
            plug_root(next(in));
            break;
        }
        case 1: {
            unplug_root(next(in));
            break;
        }
        case 2: {
            plug_hub(next(in));
            break;
        }
        case 3: {
            unplug_hub(next(in));
            break;
        }
        case 4:
        case 5: {
            run(next(in));
            break;
        }
        case 6:
        case 7: {
            submit(in);
            break;
        }
        case 8: {
            cancel(next(in));
            break;
        }
        case 9: {
            device_op(in);
            break;
        }
        case 10: {
            uint8_t arg = next(in);
            gadget_op(arg, next(in));
            break;
        }
        case 11: {
            inject(in);
            break;
        }
        case 12: {
            uint8_t sub = next(in);
            port_op(sub, next(in));
            break;
        }
        case 13: {
            uint8_t sub = next(in);
            uint8_t arg = next(in);
            if ((sub & 0x80) != 0) {
                host_op(sub, arg);
            } else {
                controller_op(sub, arg);
            }
            break;
        }
        case 14: {
            sleep_op(next(in));
            break;
        }
        default: {
            lawless_op(in);
            break;
        }
    }
}

// The controller as its firmware left it, from the head of the input.
static void hardware(struct input *in, struct tendril_hc_config *config) {
    uint8_t flags = next(in);
    uint8_t control = next(in);
    uint8_t rha = next(in);
    uint8_t potpgt = next(in);
    uint8_t rhb = next(in);
    uint8_t revision = next(in);
    uint16_t fi = next16(in);
    uint8_t smm_delay = next(in);
    uint8_t quirks = next(in);
    uint16_t vendor = next16(in);
    uint16_t product = next16(in);
    uint8_t pci_revision = next(in);

    struct emu_ohci *emu = &w.emu;
    size_t ndp = rha & 15;
    emu_ohci_init(emu, ndp);
    emu->quiet = true;
    emu->writeback = writeback;
    emu->poll_ns = 500000;
    // NDP, then PSM, NPS, OCPM, and NOCP.
    emu->rh_a = (uint32_t)ndp | (uint32_t)(rha & 0x30) << 4 | (uint32_t)(rha & 0xc0) << 5
              | (uint32_t)potpgt << 24;
    if ((quirks & 0x80) != 0) {
        // More ports than a root hub has.
        w.lawful = false;
        emu->rh_a |= 0x10;
    }
    // PortPowerControlMask, and DeviceRemovable, which the driver ignores.
    emu->rh_b = (uint32_t)rhb << 17 | (uint32_t)(revision & 0xc0) >> 5;
    emu->revision = (revision & 1) != 0 ? 0x110 : 0x10;
    if ((revision & 0x3e) != 0) {
        w.lawful = false;
        emu->revision ^= (uint32_t)(revision & 0x3e) << 1;
    }
    // HostControllerFunctionalState, InterruptRouting, RemoteWakeupConnected,
    // and the ratio and list enables.
    emu->boot_control = (uint32_t)(control & 3) << 6 | (uint32_t)(control & 0x0c) << 6
                      | (uint32_t)(control >> 4);
    // FrameInterval: 0, which firmware may leave, or 11999 give or take a few
    // bit times, else anything.
    uint32_t interval = 0x2edf;
    if ((fi & 0x8000) != 0) {
        w.lawful = false;
        interval = fi & 0x3fff;
    } else if ((fi & 0x4000) != 0) {
        interval = 0;
    } else {
        interval += (uint32_t)(fi & 15) - 8;
    }
    emu->boot_fm_interval = interval | (uint32_t)(fi & 0x2000) << 18;
    // The bus addresses the glue gives (see glue_iommu()).
    static const int iommus[] = {
        GLUE_IOMMU_LOW, GLUE_IOMMU_MIXED, GLUE_IOMMU_HIGH, GLUE_IOMMU_OFF
    };
    glue_iommu(iommus[(fi >> 10) & 3]);
    emu->boot_powered = (flags & 0x10) != 0;
    emu->nps_reads_off = (flags & 0x20) != 0;
    emu->hcr_stuck = (flags & 0x40) != 0 && (flags & 0x08) != 0;
    emu->smm = EMU_OHCI_SMM_RELEASE;
    if ((flags & 0x80) != 0 && (smm_delay & 1) != 0) {
        emu->smm = EMU_OHCI_SMM_KEEP;
    }
    emu->smm_delay_ms = smm_delay >> 1;
    emu->ndp_zero_reads = quirks & 15;
    if ((quirks & 0x30) != 0) {
        w.lawful = false;
        emu->port_reset_ms = (uint64_t)(quirks >> 4 & 3) * 7;
    }
    emu->pci[0] = (uint8_t)vendor;
    emu->pci[1] = (uint8_t)(vendor >> 8);
    emu->pci[2] = (uint8_t)product;
    emu->pci[3] = (uint8_t)(product >> 8);
    emu->pci[8] = pci_revision;
    config->irq = (flags & 1) != 0;
    config->pci = (flags & 2) != 0;
    config->quirks = (uint32_t)(flags & 4) >> 1 | (uint32_t)(quirks & 0x40) >> 2;
    w.root_ports = ndp < ROOT_PORTS ? ndp : ROOT_PORTS;
    if (w.root_ports == 0) {
        w.root_ports = 1;
    }
}

// The interval the driver set: 0, the default, or one that leaves room for a
// packet.
static void check_interval(void) {
    uint32_t fm = w.emu.fm_interval;
    uint32_t fi = fm & 0x3fff;
    uint32_t fsmps = fm >> 16 & 0x7fff;
    if (w.emu.started && (fi == 0 || fsmps == 0 || fsmps >= fi)) {
        fail("the frame interval leaves no room for a packet");
    }
}

int LLVMFuzzerTestOneInput(const uint8_t *data, size_t size);

int LLVMFuzzerTestOneInput(const uint8_t *data, size_t size) {
    if (arena == NULL) {
        void *p = mmap(
            NULL, ARENA_SIZE, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_32BIT, -1,
            0
        );
        if (p == MAP_FAILED) {
            fail("no memory below 4 GiB");
        }
        arena = p;
    }
    glue_reset();
    tracing = getenv("FUZZ_HCD_OHCI_TRACE") != NULL;
    struct input in = { data, size, 0 };
    memset(w.slots, 0, sizeof(w.slots));
    w.plan_head = 0;
    w.plan_count = 0;
    w.lawful = true;
    emu_ohci_lawful(&w.lawful);
    w.wrong_hcca = 0;
    struct tendril_hc_config config = { 0 };
    hardware(&in, &config);
    gadget_init(&w.gadgets[0], TENDRIL_SPEED_FULL, &in);
    gadget_init(&w.gadgets[1], TENDRIL_SPEED_LOW, &in);
    model_loop_init(&w.loop, TENDRIL_SPEED_FULL);
    model_hub_init(&w.hub, HUB_PORTS, TENDRIL_SPEED_FULL);
    for (size_t i = 0; i < ROOT_PORTS; i++) {
        w.root[i] = NONE;
    }
    for (size_t i = 0; i < HUB_PORTS; i++) {
        w.hub_ports[i] = NONE;
    }
    // Devices there from the start, and allocations failing in it.
    plug_root(next(&in));
    plug_hub(next(&in));
    glue_fail_alloc(next(&in) % 64);

    if (emu_ohci_add(&w.emu, &config) == TENDRIL_OK) {
        check_interval();
        w.deadline = glue_time() + TIME_LIMIT_MS * NS_PER_MS;
        for (size_t i = 0; i < MAX_EVENTS && in.pos < in.size; i++) {
            event(&in);
        }
        glue_fail_alloc(0);
        glue_map_fail(0);
        glue_map_split(0);
        glue_map_overrun(false);
        for (size_t i = 0; i < ROOT_PORTS; i++) {
            unplug_root((uint8_t)i);
        }
        emu_ohci_run(&w.emu, 500);
        emu_ohci_remove(&w.emu);
    }
    glue_fail_alloc(0);
    for (size_t i = 0; i < SLOTS; i++) {
        if (w.slots[i].busy) {
            fail("a transfer never completed");
        }
    }
    if (glue_outstanding() != 0) {
        fprintf(stderr, "fuzz_hcd_ohci: %zu allocations left\n", glue_outstanding());
        abort();
    }
    if (w.lawful && (w.emu.faults != 0 || w.emu.toggle_errors != 0 || w.emu.head_writes != 0)) {
        fprintf(
            stderr,
            "fuzz_hcd_ohci: against the specification: %zu faults (%s), %zu toggles, "
            "%zu HeadP writes\n",
            w.emu.faults, w.emu.fault, w.emu.toggle_errors, w.emu.head_writes
        );
        abort();
    }
    return 0;
}
