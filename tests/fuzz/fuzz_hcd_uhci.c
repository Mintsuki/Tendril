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

// The UHCI driver over its emulator, with the hardware as the input has it.
// The input's head gives the controller's PCI identity, its legacy support,
// the state firmware left it in, and its ports; a sequence of operations then
// plugs devices in and out, behind a hub too, queues and cancels transfers on
// them, has the controller misbehave (status raised of its own accord, TDs
// written back wrong, passed over, or done without a transaction, frames
// skipped, ports reading wrong, interrupts lost), fails allocations, and puts
// the controller through sleep, power loss, failures, and removal. The rest of
// the input is a device of its own (see model_stream.h). Every transfer must
// complete once, as the API has it, the controller must have been driven as
// its registers ask, and everything must be given back.

// For mmap()'s MAP_ANONYMOUS and MAP_32BIT.
#define _GNU_SOURCE

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <tendril/spec.h>
#include <tendril/tendril.h>
#include <host/emu_uhci.h>
#include <host/glue.h>
#include <host/model.h>
#include <host/model_loop.h>
#include <host/model_stream.h>

// Each operation's bytes, after the head (see setup()).
#define OP_SIZE 6
#define MAX_OPS 64
#define SLOTS 8
// Each slot's buffer starts at a place of the input's choosing in an area of
// two pages, across the page boundary or not.
#define AREA 8192
#define PACKETS 16
#define HUB_PORTS 4
#define MAX_DEVICES 16
// Fake time the operations may run the controller for, in milliseconds.
#define TIME_BUDGET 6000

// The models, and where each is plugged: nowhere, a root port, or a port of
// the hub, HUB_PLACE past its number.
#define M_LOOP 0
#define M_SLOW 1
#define M_GADGET 2
#define M_STREAM 3
#define M_HUB 4
#define MODELS 5
#define NOWHERE 0
#define HUB_PLACE 0x10

// A full-speed device whose interface 0 holds isochronous IN 0x81 and OUT
// 0x02, interrupt IN 0x83, and bulk IN 0x84, with an alternate setting 1 whose
// isochronous IN 0x81 carries the most a packet can, and a setting 2 whose
// isochronous IN 0x81 carries nothing (USB 2.0 5.6.3).
struct gadget {
    struct model_device device;
    uint8_t device_desc[18];
    uint8_t config[78];
    const uint8_t *configs[1];
    size_t given;
};

struct slot {
    struct tendril_transfer xfer;
    struct tendril_iso_packet packets[PACKETS];
    // Submitted and not yet completed, given back to be submitted again, and
    // how many more times that may happen.
    bool busy;
    bool again;
    size_t resubmits;
};

struct input {
    const uint8_t *data;
    size_t size;
    size_t pos;
};

static struct emu_uhci emu;
static struct model_loop loop;
static struct model_loop slow;
static struct gadget gadget;
static struct model_stream stream;
static struct model_hub hub;
static struct model_device *models[MODELS];
static size_t place[MODELS];
static struct slot slots[SLOTS];
static uint8_t high[SLOTS][AREA];
// Memory below 4 GiB, which transfers reach without a bounce buffer.
static uint8_t *low;
static uint64_t time_left;
// The hardware broke its rules, or a device the input made took part: the
// driver may then lose track of data toggles, and break rules itself.
static bool lies;

static void die(const char *why) {
    fprintf(stderr, "fuzz_hcd_uhci: %s\n", why);
    abort();
}

static uint8_t next(struct input *in) {
    return in->pos < in->size ? in->data[in->pos++] : 0;
}

static size_t min_size(size_t a, size_t b) {
    return a < b ? a : b;
}

static size_t root_port(uint8_t pick) {
    return (size_t)(pick % (emu.num_ports != 0 ? emu.num_ports : 1)) + 1;
}

// The gadget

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

// IN endpoints give packets of lengths that vary, NAKing every so often but on
// isochronous ones; OUT endpoints take everything.
static int gadget_transfer(
    struct model_device *model,
    uint8_t address,
    uint16_t stream_id,
    uint8_t *data,
    size_t length,
    size_t *actual
) {
    struct gadget *g = model->ctx;
    (void)stream_id;
    if ((address & 0x80) == 0) {
        *actual = length;
        return TENDRIL_OK;
    }
    g->given++;
    if (address != 0x81 && g->given % 5 == 0) {
        return MODEL_PENDING;
    }
    size_t n = (g->given * 37) % (length + 1);
    memset(data, (int)g->given, n);
    *actual = n;
    return TENDRIL_OK;
}

static const struct model_ops gadget_ops = { gadget_control, gadget_transfer, NULL };

static void gadget_init(struct gadget *g) {
    static const uint8_t device[] = {
        18, TENDRIL_DT_DEVICE, 0x10, 0x01, 0, 0, 0, 64, 0x34, 0x12, 0x00, 0x03, 0x00, 0x01, 0,
        0, 0, 1
    };
    static const uint8_t config[] = {
        9, TENDRIL_DT_CONFIGURATION, 78, 0, 1, 1, 0, 0xa0, 50,
        9, TENDRIL_DT_INTERFACE, 0, 0, 4, TENDRIL_CLASS_VENDOR, 0, 0, 0,
        7, TENDRIL_DT_ENDPOINT, 0x81, TENDRIL_ENDPOINT_XFER_ISOC, 192, 0, 1,
        7, TENDRIL_DT_ENDPOINT, 0x02, TENDRIL_ENDPOINT_XFER_ISOC, 192, 0, 1,
        7, TENDRIL_DT_ENDPOINT, 0x83, TENDRIL_ENDPOINT_XFER_INT, 8, 0, 4,
        7, TENDRIL_DT_ENDPOINT, 0x84, TENDRIL_ENDPOINT_XFER_BULK, 64, 0, 0,
        9, TENDRIL_DT_INTERFACE, 0, 1, 1, TENDRIL_CLASS_VENDOR, 0, 0, 0,
        7, TENDRIL_DT_ENDPOINT, 0x81, TENDRIL_ENDPOINT_XFER_ISOC, 0xff, 0x03, 1,
        9, TENDRIL_DT_INTERFACE, 0, 2, 1, TENDRIL_CLASS_VENDOR, 0, 0, 0,
        7, TENDRIL_DT_ENDPOINT, 0x81, TENDRIL_ENDPOINT_XFER_ISOC, 0, 0, 1
    };
    memset(g, 0, sizeof(struct gadget));
    memcpy(g->device_desc, device, sizeof(device));
    memcpy(g->config, config, sizeof(config));
    g->configs[0] = g->config;
    g->device.ops = &gadget_ops;
    g->device.ctx = g;
    g->device.speed = TENDRIL_SPEED_FULL;
    g->device.device = g->device_desc;
    g->device.configs = g->configs;
    g->device.num_configs = 1;
}

// What is plugged where

static size_t model_at(size_t where) {
    for (size_t m = 0; m < MODELS; m++) {
        if (place[m] == where) {
            return m;
        }
    }
    return MODELS;
}

// A root port, or with bit 7 a port of the hub.
static size_t place_of(uint8_t pick) {
    if ((pick & 0x80) != 0) {
        return HUB_PLACE + (size_t)(pick % HUB_PORTS) + 1;
    }
    return root_port(pick);
}

static void plug(size_t where, size_t m) {
    struct model_device *model = m < MODELS ? models[m] : NULL;
    if (where >= HUB_PLACE) {
        model_hub_plug(&hub, where - HUB_PLACE, model);
    } else {
        emu_uhci_plug(&emu, where, model);
    }
    size_t old = model_at(where);
    if (old < MODELS) {
        place[old] = NOWHERE;
    }
    if (m < MODELS) {
        place[m] = where;
    }
}

// The devices the core has, those behind a hub after it.
static size_t list_devices(struct tendril_device **devs) {
    size_t n = 0;
    for (size_t p = 1; p <= tendril_hc_num_ports(emu.hc); p++) {
        struct tendril_device *dev = tendril_hc_port_device(emu.hc, (uint8_t)p);
        if (dev == NULL) {
            continue;
        }
        devs[n++] = dev;
        for (size_t q = 1; q <= tendril_device_num_ports(dev) && q <= HUB_PORTS; q++) {
            struct tendril_device *child = tendril_device_child(dev, (uint8_t)q);
            if (child != NULL && n < MAX_DEVICES) {
                devs[n++] = child;
            }
        }
    }
    return n;
}

static struct tendril_device *pick_device(uint8_t pick) {
    struct tendril_device *devs[MAX_DEVICES];
    size_t n = list_devices(devs);
    return n != 0 ? devs[pick % n] : NULL;
}

// Endpoint 0, or one of an interface's; only endpoint 0 of a hub, whose
// interface the core's hub driver has.
static struct tendril_endpoint *pick_endpoint(struct tendril_device *dev, uint8_t pick) {
    size_t total = 1;
    bool hub_device = tendril_device_num_ports(dev) != 0;
    for (size_t i = 0; !hub_device && i < tendril_device_num_interfaces(dev); i++) {
        total += tendril_interface_num_endpoints(tendril_device_interface(dev, i));
    }
    size_t k = pick % total;
    if (k == 0) {
        return tendril_device_ep0(dev);
    }
    k--;
    for (size_t i = 0; i < tendril_device_num_interfaces(dev); i++) {
        struct tendril_interface *intf = tendril_device_interface(dev, i);
        size_t n = tendril_interface_num_endpoints(intf);
        if (k < n) {
            return tendril_interface_endpoint(intf, k);
        }
        k -= n;
    }
    return tendril_device_ep0(dev);
}

// Transfers

static bool known_status(int status) {
    return status >= TENDRIL_OK && status <= TENDRIL_ERR_RESET;
}

static void slot_done(struct tendril_transfer *xfer) {
    struct slot *s = xfer->context;
    if (!s->busy) {
        die("a transfer completed that was not pending");
    }
    s->busy = false;
    if (!known_status(xfer->status)) {
        die("a transfer completed with no known status");
    }
    size_t length = xfer->length;
    if (tendril_endpoint_type(xfer->endpoint) == TENDRIL_ENDPOINT_XFER_CONTROL) {
        length = tendril_le16(xfer->setup.length);
    }
    if (xfer->actual > length) {
        die("a transfer moved more than it asked for");
    }
    size_t sum = 0;
    for (size_t i = 0; i < xfer->num_iso_packets; i++) {
        const struct tendril_iso_packet *p = &xfer->iso_packets[i];
        if (p->actual > p->length || !known_status(p->status)) {
            die("an isochronous packet completed wrong");
        }
        sum += p->actual;
    }
    if (xfer->num_iso_packets != 0 && sum != xfer->actual) {
        die("isochronous packets add up to other than their transfer");
    }
    if (s->again && s->resubmits != 0) {
        s->resubmits--;
        s->busy = true;
        s->busy = tendril_transfer_submit(xfer) == TENDRIL_OK;
    }
}

// A control request to endpoint 0, by `kind`: the standard ones the core
// answers itself, the loopback device's own, and any vendor request.
static void control_setup(
    struct tendril_transfer *xfer,
    uint8_t kind,
    uint8_t extra,
    size_t length
) {
    struct tendril_setup *setup = &xfer->setup;
    uint8_t standard_in = TENDRIL_DIR_IN | TENDRIL_TYPE_STANDARD | TENDRIL_RECIP_DEVICE;
    uint8_t vendor_in = TENDRIL_DIR_IN | TENDRIL_TYPE_VENDOR | TENDRIL_RECIP_DEVICE;
    uint8_t vendor_out = TENDRIL_DIR_OUT | TENDRIL_TYPE_VENDOR | TENDRIL_RECIP_DEVICE;
    switch (kind % 7) {
        case 0: {
            setup->request_type = standard_in;
            setup->request = TENDRIL_REQ_GET_STATUS;
            length = 2;
            break;
        }
        case 1: {
            setup->request_type = standard_in;
            setup->request = TENDRIL_REQ_GET_DESCRIPTOR;
            setup->value = tendril_le16(TENDRIL_DT_DEVICE << 8);
            break;
        }
        case 2: {
            setup->request_type = standard_in;
            setup->request = TENDRIL_REQ_GET_DESCRIPTOR;
            setup->value = tendril_le16(TENDRIL_DT_CONFIGURATION << 8);
            break;
        }
        case 3: {
            setup->request_type = vendor_out;
            setup->request = MODEL_LOOP_STORE;
            break;
        }
        case 4: {
            setup->request_type = vendor_in;
            setup->request = MODEL_LOOP_STORE;
            break;
        }
        case 5: {
            setup->request_type = vendor_in;
            setup->request = MODEL_LOOP_NEVER;
            break;
        }
        default: {
            setup->request_type = (extra & 0x80) != 0 ? vendor_in : vendor_out;
            setup->request = (uint8_t)(extra & 0x7f);
            break;
        }
    }
    setup->length = tendril_le16((uint16_t)length);
}

// A transfer on a slot that is free: the device and endpoint picked, its
// length, its buffer, below 4 GiB or not and where in its area, its flags, and
// for a control or isochronous transfer, what `dev_pick` and `ep_pick` give
// besides.
static void submit(uint8_t slot, uint8_t dev_pick, uint8_t ep_pick, uint8_t a, uint8_t b) {
    struct slot *s = &slots[slot % SLOTS];
    size_t n = (size_t)(s - slots);
    struct tendril_device *dev = pick_device(dev_pick);
    if (s->busy || dev == NULL) {
        return;
    }
    struct tendril_endpoint *ep = pick_endpoint(dev, ep_pick);
    struct tendril_transfer *xfer = &s->xfer;
    size_t length = (size_t)a | (size_t)(b & 7) << 8;
    uint8_t *area = (b & 0x08) != 0 ? low + n * AREA : high[n];
    tendril_transfer_init(xfer, ep);
    xfer->buffer = area + (size_t)(slot >> 3) * 120;
    xfer->length = length;
    xfer->callback = slot_done;
    xfer->context = s;
    xfer->timeout_ms = (b & 0x10) != 0 ? 50 + (uint32_t)a : 0;
    xfer->flags = (b & 0x20) != 0 ? TENDRIL_XFER_SHORT_NOT_OK : 0;
    xfer->flags |= (b & 0x40) != 0 ? TENDRIL_XFER_ZERO_PACKET : 0;
    s->again = (b & 0x80) != 0;
    s->resubmits = 8;
    switch (tendril_endpoint_type(ep)) {
        case TENDRIL_ENDPOINT_XFER_CONTROL: {
            control_setup(xfer, dev_pick >> 4, ep_pick, length);
            xfer->length = tendril_le16(xfer->setup.length);
            break;
        }
        case TENDRIL_ENDPOINT_XFER_ISOC: {
            size_t count = (size_t)(ep_pick >> 4) + 1;
            size_t each = min_size(length / count, tendril_endpoint_max_packet(ep));
            for (size_t i = 0; i < count; i++) {
                s->packets[i].length = (i + a) % 3 == 0 ? each / 2 : each;
            }
            xfer->num_iso_packets = count;
            xfer->iso_packets = s->packets;
            if ((dev_pick & 0x80) != 0) {
                xfer->flags |= TENDRIL_XFER_ISO_ASAP;
            } else {
                xfer->start_frame = tendril_hc_frame_number(emu.hc) + (dev_pick & 0x0f) - 2;
            }
            break;
        }
        default: {
            break;
        }
    }
    s->busy = true;
    if (tendril_transfer_submit(xfer) != TENDRIL_OK) {
        s->busy = false;
    }
}

// Operations

static void run(uint64_t ms) {
    emu_uhci_run(&emu, ms < time_left ? ms : time_left);
}

static void ignore(void *ctx, int status) {
    (void)ctx;
    (void)status;
}

static void note_done(void *ctx, int status) {
    (void)status;
    *(bool *)ctx = true;
}

static bool noted(void *ctx) {
    return *(bool *)ctx;
}

// Transaction faults, in-spec ones (USB 2.0 8.5) and the controller's own.
static void fault(uint8_t a, uint8_t b, uint8_t c, uint8_t d, uint8_t e) {
    static const uint8_t pids[] = {
        0, EMU_UHCI_PID_IN, EMU_UHCI_PID_OUT, EMU_UHCI_PID_SETUP
    };
    struct emu_uhci_fault f;
    f.kind = a % EMU_UHCI_FAULT_STAY + 1;
    f.address = (b & 0x80) != 0 ? EMU_UHCI_ANY : b & 0x7f;
    f.endpoint = (c & 0x10) != 0 ? EMU_UHCI_ANY : c & 0x0f;
    f.pid = pids[(c >> 5) & 3];
    f.skip = d & 7;
    f.count = d >> 3;
    f.value = (uint16_t)(e | (a & 0xf0) << 4);
    if (f.kind >= EMU_UHCI_FAULT_ACTLEN) {
        lies = true;
    }
    if (emu.num_faults == EMU_UHCI_FAULTS) {
        emu_uhci_clear_faults(&emu);
    }
    emu_uhci_fault(&emu, &f);
}

// The controller as a whole, misbehaving.
static void controller(uint8_t a, uint8_t b, uint8_t c) {
    switch (a % 8) {
        case 0: {
            emu_uhci_raise(&emu, (uint16_t)(b & 0x27));
            break;
        }
        case 1: {
            emu_uhci_fail(&emu, (b & 1) != 0 ? EMU_UHCI_STS_HSE : EMU_UHCI_STS_HCPE);
            break;
        }
        case 2: {
            emu_uhci_sync(&emu);
            emu.frnum = (uint16_t)((emu.frnum + (b | c << 8)) & 0x7ff);
            lies = true;
            break;
        }
        case 3: {
            // Firmware's SMM code writes LEGSUP behind the driver's back.
            emu.legsup = (uint16_t)(b | c << 8);
            break;
        }
        case 4: {
            emu.never_halt = (b & 0x01) != 0;
            emu.never_run = (b & 0x02) != 0;
            emu.never_reset = (b & 0x04) != 0;
            emu.rd_stuck = (b & 0x08) != 0;
            emu.irq_lost = (b & 0x10) != 0;
            emu.irq = (b & 0x20) != 0;
            lies |= (b & 0x1f) != 0;
            break;
        }
        case 5: {
            // An interrupt that is not this controller's, then a poll.
            (void)tendril_hc_irq(emu.hc);
            (void)tendril_hc_poll(emu.hc);
            break;
        }
        case 6: {
            if (b == 0x5a) {
                emu_uhci_vanish(&emu);
                lies = true;
            }
            break;
        }
        default: {
            if (b == 0xa5) {
                emu_uhci_power_loss(&emu);
            }
            break;
        }
    }
}

static void port(uint8_t a, uint8_t b, uint8_t c, uint8_t d) {
    size_t p = root_port(a);
    struct emu_uhci_port *ps = &emu.ports[p - 1];
    switch (b % 8) {
        case 0: {
            emu_uhci_port_error(&emu, p);
            break;
        }
        case 1: {
            (void)emu_uhci_wake(&emu, p);
            break;
        }
        case 2: {
            ps->enable_ignores = c;
            break;
        }
        case 3: {
            ps->reset_changes = (c & 1) != 0;
            break;
        }
        case 4: {
            ps->pr_stuck = (c & 1) != 0;
            lies |= ps->pr_stuck;
            break;
        }
        case 5: {
            ps->read_set = (uint16_t)(c | d << 8);
            lies |= ps->read_set != 0;
            break;
        }
        case 6: {
            ps->read_clear = (uint16_t)(c | d << 8);
            lies |= ps->read_clear != 0;
            break;
        }
        default: {
            ps->read_set = 0;
            ps->read_clear = 0;
            break;
        }
    }
}

static void device_op(uint8_t a, uint8_t b, uint8_t c) {
    struct tendril_device *dev = pick_device(a);
    if (dev == NULL) {
        return;
    }
    switch (b % 6) {
        case 0: {
            (void)tendril_device_suspend(dev, (c & 1) != 0, ignore, NULL);
            break;
        }
        case 1: {
            (void)tendril_device_resume(dev, ignore, NULL);
            break;
        }
        case 2: {
            (void)tendril_device_reset(dev, ignore, NULL);
            break;
        }
        case 3: {
            (void)tendril_device_set_configuration(dev, (uint8_t)(c % 3), ignore, NULL);
            break;
        }
        case 4: {
            struct tendril_interface *intf = NULL;
            if (tendril_device_num_ports(dev) == 0) {
                intf = tendril_device_find_interface(dev, 0);
            }
            // Waited on: the core frees the new setting's endpoints, which the
            // controller still has open, where the device goes meanwhile.
            static bool alt_done;
            alt_done = false;
            int st = TENDRIL_ERR_INVALID;
            if (intf != NULL) {
                st = tendril_interface_set_alt(intf, (uint8_t)(c % 3), note_done, &alt_done);
            }
            if (st == TENDRIL_OK) {
                (void)emu_uhci_run_until(&emu, noted, &alt_done, time_left);
            }
            break;
        }
        default: {
            struct tendril_endpoint *ep = pick_endpoint(dev, c);
            if (ep != tendril_device_ep0(dev)) {
                (void)tendril_endpoint_clear_halt(ep, ignore, NULL);
            }
            break;
        }
    }
}

// System sleep, with what may happen meanwhile.
static void sleep_op(uint8_t a, uint8_t b, uint8_t c) {
    if (tendril_hc_suspend(emu.hc, (a & 1) != 0) != TENDRIL_OK) {
        return;
    }
    switch (b % 6) {
        case 0: {
            break;
        }
        case 1: {
            emu_uhci_power_loss(&emu);
            break;
        }
        case 2: {
            (void)emu_uhci_wake(&emu, root_port(c));
            break;
        }
        case 3: {
            emu_uhci_vanish(&emu);
            break;
        }
        case 4: {
            emu.never_run = true;
            lies = true;
            break;
        }
        default: {
            glue_set_now(glue_time() + (uint64_t)c * 1000000);
            break;
        }
    }
    (void)tendril_hc_resume(emu.hc);
}

static void step(struct input *in) {
    uint8_t op = next(in);
    uint8_t a = next(in);
    uint8_t b = next(in);
    uint8_t c = next(in);
    uint8_t d = next(in);
    uint8_t e = next(in);
    switch (op % 16) {
        case 0: {
            run(1 + a + (uint64_t)(b & 3) * 256);
            break;
        }
        case 1: {
            size_t where = place_of(b);
            size_t m = a % MODELS;
            if (place[m] == NOWHERE && model_at(where) == MODELS
             && (m != M_HUB || where < HUB_PLACE)) {
                lies |= m == M_STREAM;
                plug(where, m);
            }
            break;
        }
        case 2: {
            plug(place_of(b), MODELS);
            break;
        }
        case 3: {
            submit(a, b, c, d, e);
            break;
        }
        case 4: {
            tendril_transfer_cancel(&slots[a % SLOTS].xfer);
            break;
        }
        case 5: {
            fault(a, b, c, d, e);
            break;
        }
        case 6: {
            controller(a, b, c);
            break;
        }
        case 7: {
            port(a, b, c, d);
            break;
        }
        case 8: {
            device_op(a, b, c);
            break;
        }
        case 9: {
            sleep_op(a, b, c);
            break;
        }
        case 10: {
            glue_fail_alloc((size_t)a % 64);
            size_t split = (b & 0x40) != 0 ? 4096 : (size_t)(b & 0x3f) * 64 + 64;
            glue_map_split((b & 0x80) != 0 ? split : 0);
            glue_map_fail((size_t)c % 8);
            glue_map_overrun((c & 0x40) != 0);
            glue_dma_high((c & 0x80) != 0);
            break;
        }
        case 11: {
            if ((a & 0x80) != 0) {
                model_hub_over_current(&hub, (size_t)(a % HUB_PORTS) + 1, (b & 1) != 0);
            } else {
                (void)model_hub_wake(&hub, (size_t)(a % HUB_PORTS) + 1);
            }
            break;
        }
        case 12: {
            // A poll at a moment of the input's choosing.
            glue_set_now(glue_time() + (uint64_t)a * 10000);
            (void)tendril_hc_poll(emu.hc);
            break;
        }
        default: {
            run(1 + (a & 0x3f));
            break;
        }
    }
}

// The head: flags, ports, LEGSUP, SOFMOD, what reads past the ports give, the
// IDs, and how the controller fails to start, if at all. Then the number of
// operations that follow.
static void setup(struct input *in) {
    uint8_t flags = next(in);
    uint8_t ports = next(in);
    emu_uhci_init(&emu, (size_t)(ports & 7) + 1);
    emu.pci = (flags & 0x01) != 0;
    emu.irq = (flags & 0x02) != 0;
    emu.bios_running = (flags & 0x04) != 0;
    emu.quirks = (flags & 0x08) != 0 ? TENDRIL_HC_QUIRK_NO_HANDOFF : 0;
    emu.quirks |= (flags & 0x10) != 0 ? TENDRIL_HC_QUIRK_NO_PORT_DISABLE : 0;
    emu.never_halt = (flags & 0x20) != 0;
    // Fewer ports than the bit that always reads one counts.
    if ((ports & 0x08) != 0) {
        emu.num_ports = (size_t)(ports >> 4) % (EMU_UHCI_PORTS + 1);
    }
    emu.legsup = (uint16_t)(next(in) | next(in) << 8);
    emu.sofmod = (uint8_t)(next(in) & 0x7f);
    emu.past_ports = (uint16_t)(next(in) | next(in) << 8);
    emu.vendor = (uint16_t)(next(in) | next(in) << 8);
    emu.device = (uint16_t)(next(in) | next(in) << 8);
    emu.revision = next(in);
    uint8_t broken = next(in);
    uint8_t failing = next(in);
    emu.never_reset = broken == 0xff;
    emu.never_run = broken == 0xfe;
    emu.gone = broken == 0xfd;
    glue_fail_alloc(broken == 0xfc ? (size_t)failing % 64 + 1 : 0);
    lies = (flags & 0x20) != 0;
    model_loop_init(&loop, TENDRIL_SPEED_FULL);
    model_loop_init(&slow, TENDRIL_SPEED_LOW);
    gadget_init(&gadget);
    model_hub_init(&hub, HUB_PORTS, TENDRIL_SPEED_FULL);
    models[M_LOOP] = &loop.device;
    models[M_SLOW] = &slow.device;
    models[M_GADGET] = &gadget.device;
    models[M_STREAM] = &stream.device;
    models[M_HUB] = &hub.device;
    for (size_t m = 0; m < MODELS; m++) {
        place[m] = NOWHERE;
    }
    // Transfers of the last input, on a controller gone since.
    for (size_t i = 0; i < SLOTS; i++) {
        tendril_transfer_init(&slots[i].xfer, NULL);
        slots[i].busy = false;
    }
    time_left = TIME_BUDGET;
}

int LLVMFuzzerTestOneInput(const uint8_t *data, size_t size);

int LLVMFuzzerTestOneInput(const uint8_t *data, size_t size) {
    if (low == NULL) {
        int flags = MAP_PRIVATE | MAP_ANONYMOUS | MAP_32BIT;
        void *p = mmap(NULL, SLOTS * AREA, PROT_READ | PROT_WRITE, flags, -1, 0);
        if (p == MAP_FAILED) {
            die("no memory below 4 GiB");
        }
        low = p;
    }
    glue_reset();
    struct input in = { data, size, 0 };
    setup(&in);
    size_t ops = min_size(next(&in), MAX_OPS);
    size_t tail = min_size(size, in.pos + ops * OP_SIZE);
    model_stream_init(&stream, data + tail, size - tail);
    in.size = tail;

    int st = emu_uhci_add(&emu);
    glue_fail_alloc(0);
    if (st == TENDRIL_OK) {
        // Each operation takes from the time left, which runs the operations
        // out.
        while (in.pos < in.size && time_left != 0) {
            uint64_t start = glue_time();
            step(&in);
            uint64_t spent = (glue_time() - start) / 1000000;
            time_left -= spent < time_left ? spent : time_left;
        }
        glue_fail_alloc(0);
        glue_map_split(0);
        glue_map_fail(0);
        glue_map_overrun(false);
        glue_dma_high(false);
        emu_uhci_clear_faults(&emu);
        for (size_t p = 1; p <= emu.num_ports; p++) {
            emu.ports[p - 1].read_set = 0;
            emu.ports[p - 1].read_clear = 0;
            plug(p, MODELS);
        }
        emu_uhci_run(&emu, 500);
        emu_uhci_remove(&emu);
    }
    for (size_t i = 0; i < SLOTS; i++) {
        if (slots[i].busy) {
            die("a transfer never completed");
        }
    }
    if (glue_outstanding() != 0) {
        fprintf(stderr, "fuzz_hcd_uhci: %zu allocations left\n", glue_outstanding());
        abort();
    }
    if (emu.bad_accesses != 0) {
        die("registers accessed at the wrong size or offset");
    }
    if (!lies && (emu.toggle_errors != 0 || emu.protocol_errors != 0)) {
        fprintf(
            stderr, "fuzz_hcd_uhci: %zu toggle errors, %zu protocol errors\n",
            emu.toggle_errors, emu.protocol_errors
        );
        abort();
    }
    return 0;
}
