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

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <tendril/glue.h>
#include <tendril/spec.h>
#include <tendril/tendril.h>
#include <host/tree.h>
#include <host/exercise.h>
#include <host/fake_hc.h>
#include <host/glue.h>
#include <host/model.h>
#include <host/model_hid.h>
#include <host/model_loop.h>
#include <host/model_msc.h>
#include <host/model_stream.h>

#include "../../src/core.h"

#define TREE_DEVICES 8
#define TREE_OPS 128
// The fake time the operations may run the controller for, in ms.
#define TREE_RUN_MS 5000
#define TREE_XFERS 8
#define TREE_XFER_MAX 4096
#define TREE_LOOK_DEVICES 16
#define TREE_HELD 4

// Operations, a byte each, then their arguments.
#define OP_END 0
#define OP_PLUG 1
#define OP_UNPLUG 2
#define OP_RUN 3
#define OP_SUSPEND 4
#define OP_RESUME 5
#define OP_RESET 6
#define OP_CONFIGURE 7
#define OP_SET_ALT 8
#define OP_STRING 9
#define OP_CLEAR_HALT 10
#define OP_STREAMS 11
#define OP_SUBMIT 12
#define OP_CANCEL 13
#define OP_FAIL_ALLOC 14
#define OP_FAIL_HC 15
#define OP_SLEEP 16
#define OP_FAIL_OP 17
#define OP_WAKE 18
#define OP_OVER_CURRENT 19
#define OP_HUB_CHANGE 20
#define OP_GLUE 21
#define OP_FAKE 22
#define OP_IDLE 23
#define OP_LOOK 24
#define OP_CLOCK 25
#define OP_REGISTER 26
#define OP_HOLD 27
#define OP_SYNC 28
#define OPS 29

// What a plugged device takes the speed of, by the byte that gives it.
static const int speeds[] = {
    TENDRIL_SPEED_LOW, TENDRIL_SPEED_FULL, TENDRIL_SPEED_HIGH, TENDRIL_SPEED_SUPER,
    TENDRIL_SPEED_SUPER_PLUS
};

// The statuses an operation of the controller fails with.
static const int failures[] = {
    TENDRIL_ERR_IO, TENDRIL_ERR_NO_MEMORY, TENDRIL_ERR_NO_DEVICE, TENDRIL_ERR_TIMEOUT,
    TENDRIL_ERR_BANDWIDTH, TENDRIL_ERR_CONTROLLER, TENDRIL_ERR_BUSY, TENDRIL_ERR_INVALID
};

struct tree {
    // Replaying: the tape, and the streams it plugs in.
    struct model_stream_input input;
    struct model_stream streams[TREE_DEVICES];
    // Recording: the operations, and the models they plug in, in turn.
    bool recording;
    const uint8_t *script;
    size_t script_size;
    size_t script_pos;
    struct model_device *const *models;
    size_t num_models;
    // Where what is taken from the tape is recorded, or NULL.
    struct model_tape *tape;
    struct tendril_hc *hc;
    // The devices plugged in, in turn: each one's model, its parent's index,
    // SIZE_MAX for a root port, and its port.
    struct model_device *devices[TREE_DEVICES];
    size_t parents[TREE_DEVICES];
    uint8_t ports[TREE_DEVICES];
    bool plugged[TREE_DEVICES];
    size_t num_devices;
    uint64_t ran_ms;
    bool slept;
    bool shifted;
    bool cancels_hang;
    // References kept to devices, released once the controller is removed.
    struct tendril_device *held[TREE_HELD];
    size_t num_held;
    // What the watching driver was told.
    size_t added;
    size_t removed;
};

static struct tree t;

static void broken(const char *what) {
    fprintf(stderr, "tree: %s\n", what);
    abort();
}

static void check_status(int status, const char *what) {
    if (status < TENDRIL_OK || status > TENDRIL_ERR_RESET) {
        fprintf(stderr, "tree: %s gave %d\n", what, status);
        abort();
    }
}

// The tape's next byte, which the recording takes from its script.
static uint8_t take(void) {
    uint8_t b;
    if (t.recording) {
        b = t.script_pos < t.script_size ? t.script[t.script_pos++] : OP_END;
    } else {
        b = model_stream_next(&t.input);
    }
    if (t.tape != NULL) {
        model_tape_byte(t.tape, b);
    }
    return b;
}

// The same, but `value` where recording.
static uint8_t take_as(uint8_t value) {
    uint8_t b = t.recording ? value : model_stream_next(&t.input);
    if (t.tape != NULL) {
        model_tape_byte(t.tape, b);
    }
    return b;
}

// Calls of the core that report to `done`, each just once

#define CALL_MAGIC ((uint32_t)0x63616c6c)

struct call {
    uint32_t magic;
    struct tendril_endpoint *eps[4];
    char text[256];
    size_t text_size;
};

static size_t calls_out;

static struct call *call_new(void) {
    struct call *c = calloc(1, sizeof(struct call));
    if (c == NULL) {
        abort();
    }
    c->magic = CALL_MAGIC;
    calls_out++;
    return c;
}

static void call_end(struct call *c) {
    c->magic = 0;
    free(c);
    calls_out--;
}

static void call_done(void *ctx, int status) {
    struct call *c = ctx;
    if (c->magic != CALL_MAGIC) {
        broken("a call reported twice");
    }
    check_status(status, "a call's report");
    if (status == TENDRIL_OK && c->text_size != 0
     && memchr(c->text, '\0', c->text_size) == NULL) {
        broken("a string read is not terminated");
    }
    call_end(c);
}

// A call refused must not report.
static void call_started(struct call *c, int status, const char *what) {
    check_status(status, what);
    if (status != TENDRIL_OK) {
        call_end(c);
    }
}

// Transfers of the embedder's own

#define XFER_MAGIC ((uint32_t)0x78666572)

struct xfer {
    uint32_t magic;
    size_t slot;
    struct tendril_transfer xfer;
    struct tendril_iso_packet packets[8];
    uint8_t data[];
};

static struct xfer *xfers[TREE_XFERS];
static size_t xfers_out;

static size_t data_length(const struct tendril_transfer *x) {
    if (tendril_endpoint_type(x->endpoint) == TENDRIL_ENDPOINT_XFER_CONTROL) {
        return tendril_le16(x->setup.length);
    }
    if (tendril_endpoint_type(x->endpoint) != TENDRIL_ENDPOINT_XFER_ISOC) {
        return x->length;
    }
    size_t total = 0;
    for (size_t i = 0; i < x->num_iso_packets; i++) {
        if (x->iso_packets[i].actual > x->iso_packets[i].length) {
            broken("an isochronous packet moved more than its length");
        }
        total += x->iso_packets[i].length;
    }
    return total;
}

static void xfer_done(struct tendril_transfer *x) {
    struct xfer *h = x->context;
    if (h->magic != XFER_MAGIC) {
        broken("a transfer completed twice");
    }
    check_status(x->status, "a transfer");
    if (x->actual > data_length(x)) {
        broken("a transfer moved more than it asked for");
    }
    xfers[h->slot] = NULL;
    xfers_out--;
    h->magic = 0;
    free(h);
}

// The devices present, the root ports' first, each before those behind it.
static size_t collect(struct tendril_device *dev, struct tendril_device **out, size_t n) {
    if (dev == NULL || n == TREE_LOOK_DEVICES) {
        return n;
    }
    out[n++] = dev;
    size_t ports = tendril_device_num_ports(dev);
    for (size_t p = 1; p <= ports && p <= MODEL_HUB_PORTS; p++) {
        n = collect(tendril_device_child(dev, (uint8_t)p), out, n);
    }
    return n;
}

static struct tendril_device *pick(uint8_t b) {
    struct tendril_device *devs[TREE_LOOK_DEVICES];
    size_t n = collect(tendril_hc_port_device(t.hc, 1), devs, 0);
    n = collect(tendril_hc_port_device(t.hc, 2), devs, n);
    return n != 0 ? devs[b % n] : NULL;
}

// An interface of `dev` no driver has, or NULL for one past them: what the
// calls change under a driver, such as the endpoints it holds on to, is the
// driver's alone.
static struct tendril_interface *pick_interface(struct tendril_device *dev, uint8_t b) {
    size_t n = tendril_device_num_interfaces(dev);
    struct tendril_interface *intf = tendril_device_interface(dev, b % (n + 1));
    return intf != NULL && intf->driver == NULL ? intf : NULL;
}

// An endpoint of an interface of `dev`, or endpoint 0.
static struct tendril_endpoint *pick_endpoint(struct tendril_device *dev, uint8_t b) {
    struct tendril_interface *intf = pick_interface(dev, b);
    size_t n = intf != NULL ? tendril_interface_num_endpoints(intf) : 0;
    if (n == 0) {
        return tendril_device_ep0(dev);
    }
    return tendril_interface_endpoint(intf, (size_t)(b >> 4) % n);
}

// Plugging in and out

static uint8_t speed_code(int speed) {
    for (size_t i = 0; i < sizeof(speeds) / sizeof(int); i++) {
        if (speeds[i] == speed) {
            return (uint8_t)i;
        }
    }
    return 0;
}

static void attach(size_t slot, struct model_device *model) {
    size_t parent = t.parents[slot];
    uint8_t port = t.ports[slot];
    if (parent == SIZE_MAX) {
        fake_hc_plug(t.hc, port, model);
        return;
    }
    struct model_device *hub = t.devices[parent];
    if (!t.recording) {
        hub->children[port] = model;
    } else if (hub->hub != NULL && port <= hub->hub->num_ports) {
        model_hub_plug(hub->hub, port, model);
    }
    model_route_forget(hub);
}

// A device plugged into a root port, by its speed, or into the port of a
// device plugged in before, which works if that is a hub.
static void plug(void) {
    uint8_t where = take();
    size_t slot = t.num_devices;
    struct model_device *model = NULL;
    if (t.recording) {
        if (slot >= t.num_models) {
            broken("the script plugs in more devices than it has");
        }
        model = t.models[slot];
    }
    int speed = speeds[take_as(model != NULL ? speed_code(model->speed) : 0) % 5];
    if (slot == TREE_DEVICES) {
        return;
    }
    size_t parent = SIZE_MAX;
    uint8_t port = speed >= TENDRIL_SPEED_SUPER ? 2 : 1;
    if ((where & 0x80) != 0) {
        parent = where & 0x07;
        port = (uint8_t)(((where >> 3) & 0x0f) % MODEL_HUB_PORTS + 1);
        if (parent >= t.num_devices || !t.plugged[parent]) {
            return;
        }
        for (size_t i = 0; i < t.num_devices; i++) {
            if (t.plugged[i] && t.parents[i] == parent && t.ports[i] == port) {
                return;
            }
        }
    } else if (fake_hc_port(port)->model != NULL) {
        return;
    }
    if (!t.recording) {
        model_stream_init_all(&t.streams[slot], &t.input, speed);
        model = &t.streams[slot].device;
    }
    model->tape = t.tape;
    model->tape_all = t.tape != NULL;
    t.devices[slot] = model;
    t.parents[slot] = parent;
    t.ports[slot] = port;
    t.plugged[slot] = true;
    t.num_devices++;
    attach(slot, model);
}

static void unplug(void) {
    uint8_t which = take();
    if (t.num_devices == 0) {
        return;
    }
    size_t slot = which % t.num_devices;
    if (!t.plugged[slot]) {
        return;
    }
    t.plugged[slot] = false;
    attach(slot, NULL);
}

// The hub port of a device plugged in, as a recording changes it and a replay
// takes it: the hub's model, NULL for a root port.
static struct model_device *hub_of(uint8_t which, size_t *slot) {
    if (t.num_devices == 0) {
        return NULL;
    }
    *slot = which % t.num_devices;
    if (!t.plugged[*slot] || t.parents[*slot] == SIZE_MAX) {
        return NULL;
    }
    return t.devices[t.parents[*slot]];
}

static struct model_hub *hub_model(struct model_device *hub, uint8_t port) {
    if (!t.recording || hub->hub == NULL || port > hub->hub->num_ports) {
        return NULL;
    }
    return hub->hub;
}

static void wake(void) {
    uint8_t which = take();
    size_t slot = 0;
    struct model_device *hub = hub_of(which, &slot);
    if (hub == NULL) {
        if (t.num_devices != 0 && t.plugged[slot]) {
            (void)fake_hc_wake(t.hc, t.ports[slot]);
        }
        return;
    }
    struct model_hub *m = hub_model(hub, t.ports[slot]);
    if (m != NULL) {
        (void)model_hub_wake(m, t.ports[slot]);
    }
    model_route_forget(hub);
}

static void over_current(void) {
    uint8_t which = take();
    size_t slot = 0;
    struct model_device *hub = hub_of(which, &slot);
    if (hub == NULL) {
        if (t.num_devices == 0 || !t.plugged[slot]) {
            return;
        }
        struct fake_hc_port *p = fake_hc_port(t.ports[slot]);
        p->over_current = !p->over_current;
        if (p->over_current) {
            p->off = true;
            p->enabled = false;
        }
        p->change |= TENDRIL_PORT_STAT_C_OVER_CURRENT;
        fake_hc_changed(t.hc, t.ports[slot]);
        return;
    }
    struct model_hub *m = hub_model(hub, t.ports[slot]);
    if (m != NULL) {
        model_hub_over_current(m, t.ports[slot], !m->ports[t.ports[slot] - 1].over_current);
    }
    model_route_forget(hub);
}

// A hub-wide change, of local power or over-current (USB 2.0 11.24.2.6).
static void hub_change(void) {
    uint8_t which = take();
    uint8_t bits = take();
    if (t.num_devices == 0) {
        return;
    }
    struct model_device *hub = t.devices[which % t.num_devices];
    if (t.recording && hub->hub != NULL) {
        model_hub_status_change(hub->hub, bits & 3, (bits >> 2) & 3);
    }
}

// The core's calls

static void suspend(void) {
    struct tendril_device *dev = pick(take());
    bool remote = (take() & 1) != 0;
    if (dev != NULL) {
        struct call *c = call_new();
        call_started(c, tendril_device_suspend(dev, remote, call_done, c), "suspending");
    }
}

static void resume(void) {
    struct tendril_device *dev = pick(take());
    if (dev != NULL) {
        struct call *c = call_new();
        call_started(c, tendril_device_resume(dev, call_done, c), "resuming");
    }
}

static void reset(void) {
    struct tendril_device *dev = pick(take());
    if (dev != NULL) {
        struct call *c = call_new();
        call_started(c, tendril_device_reset(dev, call_done, c), "a reset");
    }
}

static void configure(void) {
    struct tendril_device *dev = pick(take());
    uint8_t value = take();
    if (dev != NULL) {
        struct call *c = call_new();
        int st = tendril_device_set_configuration(dev, value, call_done, c);
        call_started(c, st, "a configuration");
    }
}

static void set_alt(void) {
    struct tendril_device *dev = pick(take());
    uint8_t which = take();
    uint8_t alt = take();
    struct tendril_interface *intf = dev != NULL ? pick_interface(dev, which) : NULL;
    if (intf != NULL) {
        struct call *c = call_new();
        call_started(c, tendril_interface_set_alt(intf, alt, call_done, c), "a setting");
    }
}

static void read_string(void) {
    struct tendril_device *dev = pick(take());
    uint8_t index = take();
    uint8_t size = take();
    if (dev != NULL) {
        struct call *c = call_new();
        c->text_size = size;
        int st = tendril_device_read_string(dev, index, c->text, size, call_done, c);
        call_started(c, st, "a string read");
    }
}

static void clear_halt(void) {
    struct tendril_device *dev = pick(take());
    uint8_t which = take();
    if (dev != NULL) {
        struct call *c = call_new();
        int st = tendril_endpoint_clear_halt(pick_endpoint(dev, which), call_done, c);
        call_started(c, st, "a halt cleared");
    }
}

static void alloc_streams(void) {
    struct tendril_device *dev = pick(take());
    uint8_t which = take();
    uint8_t count = take();
    size_t streams = take();
    streams |= (size_t)take() << 8;
    if (dev == NULL) {
        return;
    }
    struct call *c = call_new();
    size_t n = count % 5;
    for (size_t i = 0; i < n; i++) {
        c->eps[i] = pick_endpoint(dev, (uint8_t)(which + i * 0x10));
    }
    size_t asked = streams;
    int st = tendril_endpoint_alloc_streams(c->eps, n, &streams, call_done, c);
    if (st == TENDRIL_OK && (streams == 0 || streams > asked)) {
        broken("streams given beyond those asked for");
    }
    call_started(c, st, "streams");
}

// A transfer on an endpoint the tape picks: its flags, length, timeout, and
// eight bytes of setup packet, stream, or isochronous packet lengths.
static void submit(void) {
    struct tendril_device *dev = pick(take());
    uint8_t which = take();
    uint8_t flags = take();
    size_t length = take();
    length |= (size_t)take() << 8;
    uint8_t timeout = take();
    uint8_t extra = take();
    uint8_t setup[8];
    for (size_t i = 0; i < sizeof(setup); i++) {
        setup[i] = take();
    }
    size_t slot = 0;
    while (slot < TREE_XFERS && xfers[slot] != NULL) {
        slot++;
    }
    if (dev == NULL || slot == TREE_XFERS) {
        return;
    }
    length %= TREE_XFER_MAX + 1;
    struct xfer *h = calloc(1, sizeof(struct xfer) + length);
    if (h == NULL) {
        abort();
    }
    h->magic = XFER_MAGIC;
    h->slot = slot;
    struct tendril_transfer *x = &h->xfer;
    struct tendril_endpoint *ep = pick_endpoint(dev, which);
    tendril_transfer_init(x, ep);
    x->buffer = (flags & 0x10) != 0 ? NULL : h->data;
    x->length = length;
    x->flags = flags & 0x0f;
    x->dma = (uintptr_t)h->data;
    x->timeout_ms = (uint32_t)timeout * 8;
    x->callback = xfer_done;
    x->context = h;
    if ((flags & 0x20) != 0) {
        x->stream = extra;
    }
    if (tendril_endpoint_type(ep) == TENDRIL_ENDPOINT_XFER_CONTROL) {
        x->setup.request_type = setup[0];
        x->setup.request = setup[1];
        x->setup.value = tendril_le16((uint16_t)(setup[2] | setup[3] << 8));
        x->setup.index = tendril_le16((uint16_t)(setup[4] | setup[5] << 8));
        x->setup.length = tendril_le16((uint16_t)((setup[6] | setup[7] << 8) & 0x1fff));
    } else if (tendril_endpoint_type(ep) == TENDRIL_ENDPOINT_XFER_ISOC) {
        x->num_iso_packets = extra % 9;
        x->iso_packets = h->packets;
        for (size_t i = 0; i < x->num_iso_packets; i++) {
            h->packets[i].length = (size_t)setup[i] * 4;
        }
    }
    xfers[slot] = h;
    xfers_out++;
    int st = tendril_transfer_submit(x);
    check_status(st, "a transfer submitted");
    if (st != TENDRIL_OK) {
        xfers[slot] = NULL;
        xfers_out--;
        h->magic = 0;
        free(h);
    }
}

// A transfer cancelled, or submitted again while still under way, which is
// refused, as is one without an endpoint.
static void cancel(void) {
    uint8_t which = take();
    struct xfer *h = xfers[which % TREE_XFERS];
    if ((which & 0x80) != 0) {
        struct tendril_transfer none;
        tendril_transfer_init(&none, NULL);
        if (tendril_transfer_submit(&none) != TENDRIL_ERR_INVALID) {
            broken("a transfer without an endpoint was taken");
        }
        if (h != NULL && tendril_transfer_submit(&h->xfer) != TENDRIL_ERR_BUSY) {
            broken("a transfer under way was taken again");
        }
        return;
    }
    if (h != NULL) {
        tendril_transfer_cancel(&h->xfer);
    }
}

// A control transfer of the synchronous kind, which polls the controller until
// it ends, its timeout ending it at the latest: not where cancels are lost,
// which it would wait on for ever.
static void sync_control(void) {
    struct tendril_device *dev = pick(take());
    uint8_t setup[5];
    for (size_t i = 0; i < sizeof(setup); i++) {
        setup[i] = take();
    }
    uint8_t length = take();
    uint32_t timeout_ms = ((uint32_t)take() % 64 + 1) * 8;
    if (dev == NULL || t.cancels_hang) {
        return;
    }
    uint8_t data[UINT8_MAX];
    size_t actual = 0;
    uint16_t value = (uint16_t)(setup[2] | setup[3] << 8);
    fake_hc_poll_step(1);
    int st = tendril_control(
        dev, setup[0], setup[1], value, setup[4], data, length, &actual, timeout_ms
    );
    fake_hc_poll_step(0);
    check_status(st, "a synchronous control transfer");
    if (actual > length) {
        broken("a synchronous transfer moved more than it asked for");
    }
}

// Drivers the tape registers

#define TREE_DRIVERS 3

static bool tape_says(void) {
    return (take_as(1) & 1) != 0;
}

static bool driver_probe(struct tendril_interface *intf) {
    (void)intf;
    return tape_says();
}

static void driver_disconnect(struct tendril_interface *intf) {
    (void)intf;
}

static bool driver_suspend(struct tendril_interface *intf) {
    (void)intf;
    return tape_says();
}

static void driver_resume(struct tendril_interface *intf) {
    (void)intf;
}

static bool driver_reset(struct tendril_interface *intf) {
    (void)intf;
    return tape_says();
}

static void watch_added(struct tendril_device *dev) {
    (void)dev;
    t.added++;
}

static void watch_removed(struct tendril_device *dev) {
    (void)dev;
    t.removed++;
}

static void watch_woke(struct tendril_device *dev) {
    (void)dev;
    if (t.added == t.removed) {
        broken("a device woke that the watching driver was not told of");
    }
}

static void watch_port_failed(
    struct tendril_hc *hc,
    struct tendril_device *hub,
    uint8_t port,
    int status
) {
    (void)hub;
    (void)port;
    if (hc != t.hc) {
        broken("a port failed on another controller");
    }
    check_status(status, "a port's failure");
}

// Registered as an embedder may with devices present: one with every hook,
// which answers as the tape says; one with a probe alone, whose devices can be
// neither suspended nor reset; and one that only watches devices come and go.
// Each is taken off the list of drivers once the controller is removed, so
// that every tape starts with the same drivers.
static struct tendril_driver drivers[TREE_DRIVERS] = {
    {
        .name = "tree", .probe = driver_probe, .disconnect = driver_disconnect,
        .suspend = driver_suspend, .resume = driver_resume, .reset = driver_reset
    },
    {
        .name = "tree-bare", .probe = driver_probe, .disconnect = driver_disconnect
    },
    {
        .name = "tree-watcher", .device_added = watch_added, .device_removed = watch_removed,
        .device_woke = watch_woke, .port_failed = watch_port_failed
    }
};

static void register_driver(void) {
    tendril_driver_register(&drivers[take() % TREE_DRIVERS]);
}

// With no device left that a driver could be bound to.
static void unregister_drivers(void) {
    struct tendril_driver **p = &tendril_drivers;
    while (*p != NULL) {
        bool ours = false;
        for (size_t i = 0; i < TREE_DRIVERS; i++) {
            ours = ours || *p == &drivers[i];
        }
        if (ours) {
            *p = (*p)->next;
        } else {
            p = &(*p)->next;
        }
    }
}

// Devices kept past their going, as an embedder may keep them

static void call_on(struct tendril_device *dev, uint8_t what) {
    struct call *c = call_new();
    int st;
    switch (what % 6) {
        case 0: {
            st = tendril_device_suspend(dev, (what & 0x80) != 0, call_done, c);
            break;
        }
        case 1: {
            st = tendril_device_resume(dev, call_done, c);
            break;
        }
        case 2: {
            st = tendril_device_reset(dev, call_done, c);
            break;
        }
        case 3: {
            st = tendril_device_set_configuration(dev, (uint8_t)(what >> 6), call_done, c);
            break;
        }
        case 4: {
            struct tendril_interface *intf = pick_interface(dev, (uint8_t)(what >> 4));
            if (intf == NULL) {
                call_end(c);
                return;
            }
            st = tendril_interface_set_alt(intf, (uint8_t)(what >> 7), call_done, c);
            break;
        }
        default: {
            c->text_size = sizeof(c->text);
            uint8_t index = what >> 4;
            st = tendril_device_read_string(dev, index, c->text, c->text_size, call_done, c);
            break;
        }
    }
    call_started(c, st, "a call on a device kept");
}

static void hold(void) {
    uint8_t which = take();
    uint8_t what = take();
    if ((which & 0x80) == 0) {
        struct tendril_device *dev = pick(which);
        if (dev != NULL && t.num_held < TREE_HELD) {
            tendril_device_ref(dev);
            t.held[t.num_held++] = dev;
        }
    } else if (t.num_held != 0) {
        call_on(t.held[which % t.num_held], what);
    }
}

// What the library gives back, read whole, and asked for past its ends

// Kept, so that the reads are not left out.
static volatile uint32_t looked;

static uint32_t sum(const void *data, size_t size) {
    const uint8_t *p = data;
    uint32_t s = 0;
    for (size_t i = 0; i < size; i++) {
        s += p[i];
    }
    return s;
}

static uint32_t look_interface(
    struct tendril_device *dev,
    struct tendril_interface *intf,
    uint8_t j,
    uint8_t k
) {
    uint32_t s = 0;
    size_t size;
    const uint8_t *descs = tendril_interface_descriptors(intf, &size);
    const struct tendril_interface_descriptor *id = tendril_interface_descriptor(intf);
    if (tendril_interface_device(intf) != dev || (const void *)descs != (const void *)id
     || size < sizeof(struct tendril_interface_descriptor)) {
        broken("an interface's descriptors are not its own");
    }
    s += sum(descs, size);
    size_t alts = tendril_interface_num_alts(intf);
    if (alts == 0 || (tendril_interface_alt_descriptor(intf, j) == NULL) != (j >= alts)) {
        broken("an interface's alternate settings are miscounted");
    }
    const struct tendril_interface_assoc_descriptor *iad = tendril_interface_association(intf);
    if (iad != NULL) {
        s += sum(iad, sizeof(struct tendril_interface_assoc_descriptor));
    }
    size_t n = tendril_interface_num_endpoints(intf);
    if ((tendril_interface_endpoint(intf, k) == NULL) != (k >= n)) {
        broken("an interface's endpoints are miscounted");
    }
    for (size_t e = 0; e < n; e++) {
        struct tendril_endpoint *ep = tendril_interface_endpoint(intf, e);
        if (tendril_endpoint_device(ep) != dev || tendril_endpoint_type(ep) > 3
         || (tendril_endpoint_address(ep) & 0x0f) == 0) {
            broken("an endpoint is not as its descriptor says");
        }
        s += sum(tendril_endpoint_descriptor(ep), sizeof(struct tendril_endpoint_descriptor));
        const struct tendril_ss_ep_companion_descriptor *comp = tendril_endpoint_companion(ep);
        if (comp != NULL) {
            s += sum(comp, sizeof(struct tendril_ss_ep_companion_descriptor));
        }
        s += (uint32_t)tendril_endpoint_max_packet(ep);
        s += (uint32_t)tendril_endpoint_max_streams(ep);
    }
    int type = k & 3;
    int dir = j & TENDRIL_ENDPOINT_DIR_MASK;
    struct tendril_endpoint *found = tendril_interface_find_endpoint(intf, type, dir);
    if (found != NULL && (tendril_endpoint_type(found) != type
                       || (tendril_endpoint_address(found) & TENDRIL_ENDPOINT_DIR_MASK) != dir)) {
        broken("an endpoint found is of another kind");
    }
    return s;
}

static uint32_t look_device(struct tendril_device *dev, uint8_t i, uint8_t j, uint8_t k) {
    uint32_t s = 0;
    if (tendril_device_hc(dev) != t.hc
     || tendril_device_speed(dev) > TENDRIL_SPEED_SUPER_PLUS_X2
     || (tendril_device_parent(dev) == NULL) != (tendril_device_depth(dev) == 0)
     || tendril_endpoint_device(tendril_device_ep0(dev)) != dev) {
        broken("a device is not where it says");
    }
    check_status(tendril_device_config_status(dev), "a configuration's status");
    size_t ports = tendril_device_num_ports(dev);
    if (tendril_device_child(dev, j) != NULL && (j == 0 || j > ports)) {
        broken("a hub has a device past its ports");
    }
    const struct tendril_config_descriptor *cd = tendril_device_config_descriptor(dev, k % 16);
    if (cd != NULL) {
        s += sum(cd, tendril_le16(cd->total_length));
    }
    cd = tendril_device_active_config(dev);
    if (cd != NULL) {
        s += sum(cd, tendril_le16(cd->total_length));
    }
    const struct tendril_bos_descriptor *bos = tendril_device_bos(dev);
    if (bos != NULL) {
        s += sum(bos, tendril_le16(bos->total_length));
    }
    const char *strings[] = {
        tendril_device_manufacturer(dev), tendril_device_product(dev), tendril_device_serial(dev)
    };
    for (size_t n = 0; n < 3; n++) {
        s += strings[n] != NULL ? (uint32_t)strlen(strings[n]) : 0;
    }
    s += sum(tendril_device_descriptor(dev), sizeof(struct tendril_device_descriptor));
    s += tendril_device_quirks(dev) + tendril_device_address(dev) + tendril_device_port(dev);
    s += (uint32_t)tendril_device_suspended(dev) + (uint32_t)tendril_device_can_wake(dev);
    s += (uint32_t)tendril_device_gone(dev);
    size_t n = tendril_device_num_interfaces(dev);
    if ((tendril_device_interface(dev, i) == NULL) != (i >= n)) {
        broken("a device's interfaces are miscounted");
    }
    struct tendril_interface *found = tendril_device_find_interface(dev, j);
    if (found != NULL && tendril_interface_descriptor(found)->interface_number != j) {
        broken("an interface found is another");
    }
    for (size_t f = 0; f < n; f++) {
        s += look_interface(dev, tendril_device_interface(dev, f), j, k);
    }
    return s;
}

static void look(void) {
    uint8_t b = take();
    uint8_t i = take();
    uint8_t j = take();
    uint8_t k = take();
    int code = (int)i - 128;
    if (tendril_status_str(code) == NULL || tendril_speed_str(code) == NULL
     || tendril_hc_type_str(code) == NULL) {
        broken("a name is missing");
    }
    int type = -1;
    if (tendril_pci_hc_type((uint32_t)j << 16 | (uint32_t)k << 8 | b, &type)
     && (type < TENDRIL_HC_UHCI || type > TENDRIL_HC_XHCI)) {
        broken("a PCI controller of no type");
    }
    (void)tendril_pci_hc_quirks(code, (uint16_t)(j << 8 | k), (uint16_t)(k << 8 | b));
    // A controller that failed to restart is left without its ports.
    size_t ports = tendril_hc_num_ports(t.hc);
    if ((tendril_hc_port_device(t.hc, i) != NULL && (i == 0 || i > ports))
     || (ports != 2 && (ports != 0 || !t.hc->dead))
     || tendril_hc_type(t.hc) != TENDRIL_HC_XHCI) {
        broken("the controller is not as added");
    }
    (void)tendril_hc_frame_number(t.hc);
    (void)tendril_hc_quirks(t.hc);
    struct tendril_device *dev = pick(b);
    if (dev != NULL) {
        looked += look_device(dev, i, j, k);
    }
}

// The controller, the glue, and the operations of the controller

static void fail_op(void) {
    uint8_t op = take();
    uint8_t n = take();
    uint8_t how = take();
    int status = failures[(how >> 2) % (sizeof(failures) / sizeof(int))];
    size_t count = (size_t)(how & 3) + 1;
    fake_hc_fail_op((op & 0x7f) % FAKE_HC_OPS, n, count, status, (op & 0x80) != 0);
}

static void sleep_wake(void) {
    bool remote = (take() & 1) != 0;
    // A system sleep waits for what it cancels, which a controller that loses
    // its cancelled transfers never completes.
    if (t.slept || t.cancels_hang) {
        return;
    }
    t.slept = true;
    // These poll until done, as the fake clock moves on a microsecond at a
    // time, which a device that keeps the core waiting makes too long.
    fake_hc_poll_step(1);
    // A resume of a controller not suspended, and a second suspend, are
    // refused.
    if (tendril_hc_resume(t.hc) != TENDRIL_ERR_INVALID) {
        broken("a controller not suspended was resumed");
    }
    int st = tendril_hc_suspend(t.hc, remote);
    check_status(st, "a system suspend");
    if (st == TENDRIL_OK) {
        if (tendril_hc_suspend(t.hc, remote) != TENDRIL_ERR_INVALID) {
            broken("a suspended controller was suspended again");
        }
        check_status(tendril_hc_resume(t.hc), "a system resume");
    }
    fake_hc_poll_step(0);
}

static void glue(void) {
    uint8_t kind = take();
    uint8_t value = take();
    switch (kind % 5) {
        case 0: {
            glue_map_split(value == 0 ? 0 : (size_t)1 << (value % 13));
            break;
        }
        case 1: {
            glue_map_fail(value);
            break;
        }
        case 2: {
            // The glue keeps one shifted mapping apart from the others.
            if (!t.shifted) {
                t.shifted = true;
                glue_map_shift(value);
            }
            break;
        }
        case 3: {
            glue_map_overrun((value & 1) != 0);
            break;
        }
        default: {
            glue_dma_high((value & 1) != 0);
            break;
        }
    }
}

static void fake(void) {
    uint8_t kind = take();
    uint8_t value = take();
    switch (kind % 6) {
        case 0: {
            fake_hc_absent_silent((value & 1) != 0);
            break;
        }
        case 1: {
            fake_hc_fail_on_suspend((value & 1) != 0);
            break;
        }
        case 2: {
            fake_hc_retire_later((value & 1) != 0);
            break;
        }
        case 3: {
            t.cancels_hang = (value & 1) != 0;
            fake_hc_cancel_hangs(t.cancels_hang);
            break;
        }
        case 4: {
            fake_hc_overreport(value % 4);
            break;
        }
        default: {
            // The SuperSpeed root port's link goes to the state the hardware
            // says, as a link that fails does.
            struct fake_hc_port *p = fake_hc_port(2);
            p->link = value & 0x0f;
            p->change |= TENDRIL_PORT_STAT_C_LINK_STATE;
            fake_hc_changed(t.hc, 2);
            break;
        }
    }
}

static void run(void) {
    uint64_t ms = (uint64_t)take() * 4;
    if (t.ran_ms + ms > TREE_RUN_MS) {
        ms = TREE_RUN_MS - t.ran_ms;
    }
    t.ran_ms += ms;
    if (ms != 0) {
        fake_hc_run(t.hc, ms);
    }
}

static void step(uint8_t op) {
    switch (op) {
        case OP_PLUG: {
            plug();
            break;
        }
        case OP_UNPLUG: {
            unplug();
            break;
        }
        case OP_RUN: {
            run();
            break;
        }
        case OP_SUSPEND: {
            suspend();
            break;
        }
        case OP_RESUME: {
            resume();
            break;
        }
        case OP_RESET: {
            reset();
            break;
        }
        case OP_CONFIGURE: {
            configure();
            break;
        }
        case OP_SET_ALT: {
            set_alt();
            break;
        }
        case OP_STRING: {
            read_string();
            break;
        }
        case OP_CLEAR_HALT: {
            clear_halt();
            break;
        }
        case OP_STREAMS: {
            alloc_streams();
            break;
        }
        case OP_SUBMIT: {
            submit();
            break;
        }
        case OP_CANCEL: {
            cancel();
            break;
        }
        case OP_FAIL_ALLOC: {
            glue_fail_alloc(take());
            break;
        }
        case OP_FAIL_HC: {
            fake_hc_fail(t.hc);
            break;
        }
        case OP_SLEEP: {
            sleep_wake();
            break;
        }
        case OP_FAIL_OP: {
            fail_op();
            break;
        }
        case OP_WAKE: {
            wake();
            break;
        }
        case OP_OVER_CURRENT: {
            over_current();
            break;
        }
        case OP_HUB_CHANGE: {
            hub_change();
            break;
        }
        case OP_GLUE: {
            glue();
            break;
        }
        case OP_FAKE: {
            fake();
            break;
        }
        case OP_IDLE: {
            tendril_set_idle_suspend((uint32_t)take() * 8);
            break;
        }
        case OP_REGISTER: {
            register_driver();
            break;
        }
        case OP_HOLD: {
            hold();
            break;
        }
        case OP_SYNC: {
            sync_control();
            break;
        }
        case OP_CLOCK: {
            // The clock jumps ahead, by up to about 108 minutes, as across the
            // host's own sleep.
            uint64_t steps = (uint64_t)take();
            glue_set_now(glue_time() + steps * steps * 100 * 1000000);
            break;
        }
        default: {
            look();
            break;
        }
    }
}

// The controller's options, then the operations until the tape ends; then
// everything is unplugged and the controller removed, which must give
// everything back.
static bool run_tree(void) {
    glue_reset();
    tendril_set_log_level(TENDRIL_LOG_TRACE);
    tendril_set_idle_suspend(0);
    exercise_register();
    calls_out = 0;
    xfers_out = 0;
    memset(xfers, 0, sizeof(xfers));
    struct fake_hc_options options = { 0 };
    uint8_t setup = take();
    uint8_t ids[5];
    for (size_t i = 0; i < sizeof(ids); i++) {
        ids[i] = take();
    }
    uint8_t ops = take();
    uint8_t quirks = take();
    uint8_t quirks_high = take();
    uint8_t max_streams = take();
    options.superspeed = 2;
    options.pci = (setup & 1) != 0;
    options.data32 = (setup & 2) != 0;
    options.irq = (setup & 4) != 0;
    options.vendor = (uint16_t)(ids[0] | ids[1] << 8);
    options.device = (uint16_t)(ids[2] | ids[3] << 8);
    options.revision = ids[4];
    options.offer = (uint32_t)((ops & 1) != 0) << FAKE_HC_OP_DEVICE_ADDRESS
                  | (uint32_t)((ops & 2) != 0) << FAKE_HC_OP_DEVICE_RESET
                  | (uint32_t)((ops & 4) != 0) << FAKE_HC_OP_DEVICE_SUSPEND;
    options.omit = (uint32_t)((ops & 8) != 0) << FAKE_HC_OP_HUB_UPDATE
                 | (uint32_t)((ops & 16) != 0) << FAKE_HC_OP_ALLOC_STREAMS
                 | (uint32_t)((ops & 32) != 0) << FAKE_HC_OP_SUSPEND
                 | (uint32_t)((ops & 64) != 0) << FAKE_HC_OP_RESUME;
    options.quirks = quirks | (uint32_t)(quirks_high & 1) << 8;
    options.max_streams = max_streams;
    t.hc = fake_hc_add_with(2, &options);
    if (t.hc == NULL) {
        fprintf(stderr, "tree: the controller was not added\n");
        return false;
    }
    for (size_t i = 0; i < TREE_OPS; i++) {
        uint8_t op = take() % OPS;
        if (op == OP_END) {
            break;
        }
        step(op);
    }
    glue_fail_alloc(0);
    tendril_set_idle_suspend(0);
    fake_hc_plug(t.hc, 1, NULL);
    fake_hc_plug(t.hc, 2, NULL);
    fake_hc_run(t.hc, 1000);
    fake_hc_remove(t.hc);
    t.hc = NULL;
    // The last device kept takes the controller with it.
    for (size_t i = 0; i < t.num_held; i++) {
        tendril_device_unref(t.held[i]);
    }
    unregister_drivers();
    bool ok = true;
    if (t.added != t.removed) {
        fprintf(stderr, "tree: %zu devices added, %zu removed\n", t.added, t.removed);
        ok = false;
    }
    if (glue_outstanding() != 0) {
        fprintf(stderr, "tree: %zu allocations left\n", glue_outstanding());
        ok = false;
    }
    if (exercise_attached() != 0) {
        fprintf(stderr, "tree: %zu functions never detached\n", exercise_attached());
        ok = false;
    }
    if (calls_out != 0 || xfers_out != 0) {
        fprintf(stderr, "tree: %zu calls, %zu transfers unreported\n", calls_out, xfers_out);
        ok = false;
    }
    return ok;
}

bool tree_replay(const uint8_t *data, size_t size, struct model_tape *tape) {
    memset(&t, 0, sizeof(struct tree));
    t.input.data = data;
    t.input.size = size;
    t.tape = tape;
    return run_tree();
}

bool tree_record(
    const uint8_t *script,
    size_t size,
    struct model_device *const *models,
    size_t count,
    struct model_tape *tape
) {
    memset(&t, 0, sizeof(struct tree));
    t.recording = true;
    t.script = script;
    t.script_size = size;
    t.models = models;
    t.num_models = count;
    t.tape = tape;
    return run_tree();
}

// Seeds

static uint8_t recorded[1 << 18];
static uint8_t replayed[1 << 18];

static bool seed(
    bool (*write)(void *ctx, const char *name, const uint8_t *data, size_t size),
    void *ctx,
    const char *name,
    const uint8_t *script,
    size_t size,
    struct model_device *const *models,
    size_t count
) {
    struct model_tape tape = { .data = recorded, .room = sizeof(recorded) };
    if (!tree_record(script, size, models, count, &tape) || tape.full) {
        fprintf(stderr, "tree: %s does not record cleanly\n", name);
        return false;
    }
    struct model_tape again = { .data = replayed, .room = sizeof(replayed) };
    if (!tree_replay(tape.data, tape.size, &again)) {
        fprintf(stderr, "tree: %s does not replay cleanly\n", name);
        return false;
    }
    size_t same = 0;
    while (same < tape.size && same < again.size && tape.data[same] == again.data[same]) {
        same++;
    }
    if (same != tape.size || again.size != tape.size) {
        fprintf(stderr, "tree: %s replays alike for %zu of %zu bytes\n", name, same, tape.size);
    }
    return write(ctx, name, tape.data, tape.size);
}

static void set_ids(uint8_t *desc, uint16_t vendor, uint16_t product, uint16_t bcd) {
    desc[8] = (uint8_t)vendor;
    desc[9] = (uint8_t)(vendor >> 8);
    desc[10] = (uint8_t)product;
    desc[11] = (uint8_t)(product >> 8);
    desc[12] = (uint8_t)bcd;
    desc[13] = (uint8_t)(bcd >> 8);
}

// A BOS of a USB 2.0 extension, a SuperSpeed capability, and a container ID.
static const uint8_t seed_bos[] = {
    5, TENDRIL_DT_BOS, 42, 0, 3,
    7, TENDRIL_DT_DEVICE_CAPABILITY, TENDRIL_CAP_USB20_EXTENSION, 0x02, 0, 0, 0,
    10, TENDRIL_DT_DEVICE_CAPABILITY, TENDRIL_CAP_SUPERSPEED, 0, 0x0e, 0, 1, 10, 0xff, 0x07,
    20, TENDRIL_DT_DEVICE_CAPABILITY, TENDRIL_CAP_CONTAINER_ID, 0,
    1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16
};

// The controller's options: none.
#define PLAIN 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
// The SuperSpeed root port's link going inactive, and the time it is given.
#define LINK_FAILS TENDRIL_SS_LINK_INACTIVE, OP_RUN, 125
#define TREE_HUBS 6
// Into a root port, or port `port` of the device plugged in `slot`th.
#define ROOT 0x00
#define BEHIND(slot, port) (0x80 | ((port) - 1) << 3 | (slot))

static struct model_hub seed_hub;
static struct model_hub seed_hubs[TREE_HUBS];
static struct model_hub seed_ss_hub;
static struct model_hid seed_keyboard;
static struct model_loop seed_loops[4];
static struct model_msc seed_disk;

// A SuperSpeed configuration whose bulk endpoints have 16 streams each.
static const uint8_t stream_config[] = {
    9, TENDRIL_DT_CONFIGURATION, 44, 0, 1, 1, 0, 0x80, 50,
    9, TENDRIL_DT_INTERFACE, 0, 0, 2, TENDRIL_CLASS_VENDOR, 0, 0, 0,
    7, TENDRIL_DT_ENDPOINT, 0x81, TENDRIL_ENDPOINT_XFER_BULK, 0x00, 0x04, 0,
    6, TENDRIL_DT_SS_ENDPOINT_COMPANION, 0, 4, 0, 0,
    7, TENDRIL_DT_ENDPOINT, 0x02, TENDRIL_ENDPOINT_XFER_BULK, 0x00, 0x04, 0,
    6, TENDRIL_DT_SS_ENDPOINT_COMPANION, 0, 4, 0, 0
};

static const uint8_t *const stream_configs[] = { stream_config };

// A SuperSpeedPlus configuration with an isochronous endpoint whose bytes per
// interval are in its SuperSpeedPlus companion, and a bulk endpoint that asks
// for more streams than there may be.
static const uint8_t ssp_config[] = {
    9, TENDRIL_DT_CONFIGURATION, 52, 0, 1, 1, 0, 0x80, 50,
    9, TENDRIL_DT_INTERFACE, 0, 0, 2, TENDRIL_CLASS_VENDOR, 0, 0, 0,
    7, TENDRIL_DT_ENDPOINT, 0x81, TENDRIL_ENDPOINT_XFER_ISOC, 0x00, 0x04, 1,
    6, TENDRIL_DT_SS_ENDPOINT_COMPANION, 15, 0x80, 0, 0,
    8, TENDRIL_DT_SSP_ISO_ENDPOINT_COMPANION, 0, 0, 0x00, 0x00, 0x01, 0x00,
    7, TENDRIL_DT_ENDPOINT, 0x02, TENDRIL_ENDPOINT_XFER_BULK, 0x00, 0x04, 0,
    6, TENDRIL_DT_SS_ENDPOINT_COMPANION, 15, 0x1f, 0, 0
};

static const uint8_t *const ssp_configs[] = { ssp_config };

// The label printer that a request on its HID interface switches to its other
// mode, which takes any output.
static const uint8_t dymo_device[] = {
    18, TENDRIL_DT_DEVICE, 0x00, 0x02, 0, 0, 0, 64, 0x22, 0x09, 0x01, 0x10, 0x00, 0x01, 0, 0,
    0, 1
};
static const uint8_t dymo_config[] = {
    9, TENDRIL_DT_CONFIGURATION, 25, 0, 1, 1, 0, 0x80, 50,
    9, TENDRIL_DT_INTERFACE, 0, 0, 1, TENDRIL_CLASS_HID, 0, 0, 0,
    7, TENDRIL_DT_ENDPOINT, 0x01, TENDRIL_ENDPOINT_XFER_INT, 8, 0, 4
};

static const uint8_t *const dymo_configs[] = { dymo_config };
static struct model_device seed_dymo;

static int dymo_transfer(
    struct model_device *model,
    uint8_t address,
    uint16_t stream,
    uint8_t *data,
    size_t length,
    size_t *actual
) {
    (void)model;
    (void)address;
    (void)stream;
    (void)data;
    *actual = length;
    return TENDRIL_OK;
}

static const struct model_ops dymo_ops = { NULL, dymo_transfer, NULL };

bool tree_seeds(
    bool (*write)(void *ctx, const char *name, const uint8_t *data, size_t size),
    void *ctx
) {
    bool ok = true;

    // A keyboard behind a hub, suspended, waking itself, suspended again,
    // resumed, and unplugged.
    static const uint8_t hub_script[] = {
        PLAIN,
        OP_PLUG, ROOT, OP_RUN, 250, OP_PLUG, BEHIND(0, 2), OP_RUN, 250,
        OP_LOOK, 1, 0, 2, 0, OP_SUSPEND, 1, 1, OP_RUN, 50, OP_WAKE, 1, OP_RUN, 100,
        OP_SUSPEND, 1, 0, OP_RUN, 50, OP_RESUME, 1, OP_RUN, 100, OP_HUB_CHANGE, 0, 0x06,
        OP_RUN, 50, OP_OVER_CURRENT, 1, OP_RUN, 50, OP_OVER_CURRENT, 1, OP_RUN, 250,
        OP_UNPLUG, 1, OP_RUN, 100, OP_END
    };
    model_hub_init(&seed_hub, 4, TENDRIL_SPEED_HIGH);
    model_hid_init(
        &seed_keyboard, model_hid_keyboard_desc, model_hid_keyboard_desc_size, 1,
        TENDRIL_SPEED_FULL
    );
    struct model_device *hub_models[] = { &seed_hub.device, &seed_keyboard.device };
    ok &= seed(write, ctx, "hub-keyboard", hub_script, sizeof(hub_script), hub_models, 2);

    // A loopback device put through the core's calls: its other configuration
    // and back, an alternate setting, transfers out and back in, strings, a
    // halt cleared, streams, and a reset.
    static const uint8_t loop_script[] = {
        PLAIN,
        OP_PLUG, ROOT, OP_RUN, 250, OP_CONFIGURE, 0, 2, OP_RUN, 50, OP_CONFIGURE, 0, 1,
        OP_RUN, 50, OP_SET_ALT, 0, 0, 1, OP_RUN, 50,
        OP_SUBMIT, 0, 0x10, 0, 64, 0, 100, 0, 0, 0, 0, 0, 0, 0, 0, 0,
        OP_SUBMIT, 0, 0x00, 1, 64, 0, 100, 0, 0, 0, 0, 0, 0, 0, 0, 0,
        OP_SUBMIT, 0, 0x01, 0, 4, 0, 100, 0, 0xc0, 0x01, 0, 0, 0, 0, 4, 0, OP_RUN, 50,
        OP_STRING, 0, 2, 64, OP_STRING, 0, 9, 4, OP_RUN, 50, OP_CLEAR_HALT, 0, 0x10,
        OP_STREAMS, 0, 0x00, 1, 16, 0, OP_RUN, 50, OP_LOOK, 0, 0, 0, 1, OP_RESET, 0,
        OP_RUN, 250, OP_LOOK, 0, 1, 1, 2, OP_END
    };
    model_loop_init(&seed_loops[0], TENDRIL_SPEED_HIGH);
    struct model_device *loop_models[] = { &seed_loops[0].device };
    ok &= seed(write, ctx, "loop", loop_script, sizeof(loop_script), loop_models, 1);

    // A SuperSpeed device with a BOS behind a SuperSpeed hub, and a USB 2.1
    // one with a BOS on the other root port, the controller giving few
    // streams.
    static const uint8_t ss_script[] = {
        0, 0, 0, 0, 0, 0, 0, 0, 0, 4,
        OP_PLUG, ROOT, OP_RUN, 250, OP_PLUG, BEHIND(0, 1), OP_RUN, 250, OP_PLUG, ROOT,
        OP_RUN, 250, OP_LOOK, 2, 0, 1, 0, OP_CONFIGURE, 2, 2, OP_RUN, 50,
        OP_SUSPEND, 2, 1, OP_RUN, 50, OP_RESUME, 2, OP_RUN, 100,
        OP_STREAMS, 2, 0x00, 2, 8, 0, OP_RUN, 50,
        OP_SUBMIT, 2, 0x10, 0x20, 0, 2, 100, 3, 0, 0, 0, 0, 0, 0, 0, 0, OP_RUN, 50,
        OP_RESET, 2, OP_RUN, 250, OP_UNPLUG, 0, OP_RUN, 100, OP_END
    };
    model_hub_init(&seed_ss_hub, 4, TENDRIL_SPEED_SUPER);
    model_loop_init(&seed_loops[1], TENDRIL_SPEED_SUPER);
    seed_loops[1].device_desc[3] = 0x03;
    seed_loops[1].device_desc[7] = 9;
    seed_loops[1].device_desc[17] = 1;
    seed_loops[1].device.configs = stream_configs;
    seed_loops[1].device.num_configs = 1;
    seed_loops[1].device.bos = seed_bos;
    model_loop_init(&seed_loops[2], TENDRIL_SPEED_HIGH);
    seed_loops[2].device_desc[2] = 0x10;
    seed_loops[2].device.bos = seed_bos;
    struct model_device *ss_models[] = {
        &seed_ss_hub.device, &seed_loops[1].device, &seed_loops[2].device
    };
    ok &= seed(write, ctx, "superspeed", ss_script, sizeof(ss_script), ss_models, 3);

    // Devices of the quirk tables behind a hub that a quirk has bus-powered,
    // on a controller that a quirk keeps from streams: one whose second
    // configuration is chosen, one whose strings are byte-swapped, one whose
    // strings are not read, and a keyboard, then in its place a label printer
    // switched to its other mode.
    static const uint8_t quirk_script[] = {
        // A PCI controller, 1b21:1042.
        1, 0x21, 0x1b, 0x42, 0x10, 1, 0, 0, 0, 0,
        OP_PLUG, ROOT, OP_RUN, 250, OP_PLUG, BEHIND(0, 1), OP_PLUG, BEHIND(0, 2),
        OP_PLUG, BEHIND(0, 3), OP_PLUG, BEHIND(0, 4), OP_RUN, 250, OP_RUN, 250,
        OP_STRING, 2, 1, 128, OP_STREAMS, 1, 0, 1, 4, 0, OP_RUN, 50, OP_UNPLUG, 4,
        OP_RUN, 100, OP_PLUG, BEHIND(0, 4), OP_RUN, 250, OP_END
    };
    model_hub_init(&seed_hub, 4, TENDRIL_SPEED_HIGH);
    set_ids(seed_hub.device_desc, 0x0711, 0x0100, 0x0102);
    model_loop_init(&seed_loops[0], TENDRIL_SPEED_HIGH);
    set_ids(seed_loops[0].device_desc, 0x0bda, 0x8196, 0x0100);
    model_loop_init(&seed_loops[1], TENDRIL_SPEED_FULL);
    set_ids(seed_loops[1].device_desc, 0x1608, 0x0001, 0x0094);
    model_loop_init(&seed_loops[2], TENDRIL_SPEED_FULL);
    set_ids(seed_loops[2].device_desc, 0x046d, 0xc032, 0x0100);
    model_hid_init(
        &seed_keyboard, model_hid_keyboard_desc, model_hid_keyboard_desc_size, 1,
        TENDRIL_SPEED_FULL
    );
    memset(&seed_dymo, 0, sizeof(struct model_device));
    seed_dymo.ops = &dymo_ops;
    seed_dymo.speed = TENDRIL_SPEED_FULL;
    seed_dymo.device = dymo_device;
    seed_dymo.configs = dymo_configs;
    seed_dymo.num_configs = 1;
    struct model_device *quirk_models[] = {
        &seed_hub.device, &seed_loops[0].device, &seed_loops[1].device, &seed_loops[2].device,
        &seed_keyboard.device, &seed_dymo
    };
    ok &= seed(write, ctx, "quirks", quirk_script, sizeof(quirk_script), quirk_models, 6);

    // A disk behind a hub, through a system sleep, the idle policy, and a
    // controller that fails and is started again.
    static const uint8_t disk_script[] = {
        PLAIN,
        OP_PLUG, ROOT, OP_RUN, 250, OP_PLUG, BEHIND(0, 3), OP_RUN, 250, OP_RUN, 250,
        OP_SLEEP, 1, OP_RUN, 100, OP_IDLE, 25, OP_RUN, 250, OP_IDLE, 0, OP_FAIL_HC,
        OP_RUN, 250, OP_RUN, 250, OP_END
    };
    model_hub_init(&seed_hub, 4, TENDRIL_SPEED_HIGH);
    model_msc_init(&seed_disk, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    struct model_device *disk_models[] = { &seed_hub.device, &seed_disk.device };
    ok &= seed(write, ctx, "disk", disk_script, sizeof(disk_script), disk_models, 2);
    model_msc_free(&seed_disk);

    // A loopback device through failures: of allocations, of the controller's
    // operations, of DMA mappings, and of a controller that says it moved more
    // than it did.
    static const uint8_t fault_script[] = {
        2, 0, 0, 0, 0, 0, 0x7f, 0, 0, 0,
        OP_GLUE, 0, 6, OP_FAKE, 4, 2, OP_PLUG, ROOT, OP_RUN, 250,
        OP_CONFIGURE, 0, 1, OP_RUN, 50, OP_SET_ALT, 0, 0, 1, OP_RUN, 50,
        OP_SUBMIT, 0, 0x10, 0, 0, 2, 100, 0, 0, 0, 0, 0, 0, 0, 0, 0,
        OP_SUBMIT, 0, 0x00, 1, 0, 2, 100, 0, 0, 0, 0, 0, 0, 0, 0, 0, OP_RUN, 50,
        OP_FAIL_OP, 6, 1, 0, OP_SET_ALT, 0, 0, 0, OP_RUN, 50, OP_FAIL_ALLOC, 3,
        OP_RESET, 0, OP_RUN, 250, OP_FAIL_OP, 0x8c, 2, 4, OP_UNPLUG, 0, OP_RUN, 100,
        OP_END
    };
    model_loop_init(&seed_loops[3], TENDRIL_SPEED_HIGH);
    struct model_device *fault_models[] = { &seed_loops[3].device };
    ok &= seed(write, ctx, "faults", fault_script, sizeof(fault_script), fault_models, 1);

    // Drivers registered with a device present: one that takes it, suspended,
    // reset, and woken, and one that watches; then, on a controller of their
    // own, one that can neither suspend nor reset what it takes.
    static const uint8_t late_script[] = {
        PLAIN,
        OP_PLUG, ROOT, OP_RUN, 250, OP_REGISTER, 0, OP_RUN, 50, OP_REGISTER, 2, OP_RUN, 50,
        OP_SUSPEND, 0, 1, OP_RUN, 50, OP_WAKE, 0, OP_RUN, 100, OP_RESET, 0, OP_RUN, 250,
        OP_UNPLUG, 0, OP_RUN, 100, OP_END
    };
    model_loop_init(&seed_loops[0], TENDRIL_SPEED_HIGH);
    struct model_device *late_models[] = { &seed_loops[0].device };
    ok &= seed(write, ctx, "late-drivers", late_script, sizeof(late_script), late_models, 1);
    static const uint8_t bare_script[] = {
        PLAIN,
        OP_PLUG, ROOT, OP_RUN, 250, OP_REGISTER, 1, OP_RUN, 50, OP_SUSPEND, 0, 0, OP_RUN, 50,
        OP_RESET, 0, OP_RUN, 250, OP_END
    };
    model_loop_init(&seed_loops[0], TENDRIL_SPEED_HIGH);
    ok &= seed(write, ctx, "bare-driver", bare_script, sizeof(bare_script), late_models, 1);

    // A hub and the device behind it kept past their unplugging, and called
    // on; a controller resumed though not suspended, and suspended twice;
    // transfers submitted twice, and without an endpoint; and a synchronous
    // request.
    static const uint8_t kept_script[] = {
        PLAIN,
        OP_PLUG, ROOT, OP_RUN, 250, OP_PLUG, BEHIND(0, 1), OP_RUN, 250, OP_HOLD, 0, 0,
        OP_HOLD, 1, 0, OP_SUBMIT, 1, 0x10, 0, 64, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
        OP_CANCEL, 0x80, OP_SYNC, 1, 0x80, TENDRIL_REQ_GET_DESCRIPTOR, 0, 1, 0, 18, 10,
        OP_SLEEP, 0, OP_UNPLUG, 0, OP_RUN, 100,
        OP_HOLD, 0x80, 0, OP_HOLD, 0x81, 1, OP_HOLD, 0x81, 2, OP_HOLD, 0x81, 3,
        OP_HOLD, 0x81, 4, OP_HOLD, 0x81, 5, OP_RUN, 50, OP_END
    };
    model_hub_init(&seed_hub, 4, TENDRIL_SPEED_HIGH);
    model_loop_init(&seed_loops[0], TENDRIL_SPEED_HIGH);
    struct model_device *kept_models[] = { &seed_hub.device, &seed_loops[0].device };
    ok &= seed(write, ctx, "kept", kept_script, sizeof(kept_script), kept_models, 2);

    // The controller failing to set a device's endpoints up as it is
    // enumerated, at once and later.
    static const uint8_t setup_script[] = {
        PLAIN,
        OP_FAIL_OP, FAKE_HC_OP_CONFIGURE, 1, 0, OP_PLUG, ROOT, OP_RUN, 125, OP_UNPLUG, 0,
        OP_RUN, 50, OP_FAIL_OP, 0x80 | FAKE_HC_OP_CONFIGURE, 1, 0, OP_PLUG, ROOT, OP_RUN, 125,
        OP_END
    };
    model_loop_init(&seed_loops[0], TENDRIL_SPEED_HIGH);
    model_loop_init(&seed_loops[1], TENDRIL_SPEED_HIGH);
    struct model_device *setup_models[] = { &seed_loops[0].device, &seed_loops[1].device };
    ok &= seed(write, ctx, "setup-failures", setup_script, sizeof(setup_script), setup_models, 2);

    // A SuperSpeed link that fails, then keeps failing, long after, until its
    // device is given up on, which a driver watches.
    static const uint8_t link_script[] = {
        PLAIN,
        OP_REGISTER, 2, OP_PLUG, ROOT, OP_RUN, 200, OP_FAKE, 5, LINK_FAILS, OP_CLOCK, 80,
        OP_FAKE, 5, LINK_FAILS, OP_FAKE, 5, LINK_FAILS, OP_FAKE, 5, LINK_FAILS,
        OP_FAKE, 5, LINK_FAILS, OP_FAKE, 5, LINK_FAILS, OP_FAKE, 5, LINK_FAILS, OP_END
    };
    model_loop_init(&seed_loops[2], TENDRIL_SPEED_SUPER);
    struct model_device *link_models[] = { &seed_loops[2].device };
    ok &= seed(write, ctx, "link-failures", link_script, sizeof(link_script), link_models, 1);

    // Hubs six deep, the last of which is too deep to be used.
    static const uint8_t deep_script[] = {
        PLAIN,
        OP_PLUG, ROOT, OP_RUN, 125, OP_PLUG, BEHIND(0, 1), OP_RUN, 125,
        OP_PLUG, BEHIND(1, 1), OP_RUN, 125, OP_PLUG, BEHIND(2, 1), OP_RUN, 125,
        OP_PLUG, BEHIND(3, 1), OP_RUN, 125, OP_PLUG, BEHIND(4, 1), OP_RUN, 250, OP_END
    };
    struct model_device *deep_models[TREE_HUBS];
    for (size_t i = 0; i < TREE_HUBS; i++) {
        model_hub_init(&seed_hubs[i], 4, TENDRIL_SPEED_HIGH);
        deep_models[i] = &seed_hubs[i].device;
    }
    ok &= seed(write, ctx, "deep", deep_script, sizeof(deep_script), deep_models, TREE_HUBS);

    // A SuperSpeedPlus device whose isochronous endpoint gives its bytes per
    // interval in its own companion.
    model_loop_init(&seed_loops[0], TENDRIL_SPEED_SUPER_PLUS);
    seed_loops[0].device_desc[3] = 0x03;
    seed_loops[0].device_desc[7] = 9;
    seed_loops[0].device_desc[17] = 1;
    seed_loops[0].device.configs = ssp_configs;
    seed_loops[0].device.num_configs = 1;
    static const uint8_t ssp_script[] = { PLAIN, OP_PLUG, ROOT, OP_RUN, 250, OP_END };
    ok &= seed(write, ctx, "ssp-isochronous", ssp_script, sizeof(ssp_script), late_models, 1);
    return ok;
}
