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
#include <host/fake_hc.h>
#include <host/glue.h>
#include <host/model.h>

#include "../../src/core.h"

struct fake_xfer {
    struct tendril_transfer *xfer;
    struct fake_xfer *next;
    bool cancelled;
    // Retired behind a halt in this poll, and to complete at the next.
    bool retiring;
    // Its model is not asked before then, as an interrupt endpoint is served
    // once an interval.
    uint64_t due;
    // Cancelled while cancels hang: never completed but by the controller's
    // stop.
    bool lost;
};

static bool tracing;

// As many as a tree's calls may have under way at once, clears of endpoint 0's
// halt, which may overlap, among them.
#define MAX_ASYNCS 512
#define MAX_HELD 256

// Failures asked of an operation: calls from `from` on, `count` of them.
struct fake_op {
    size_t calls;
    size_t from;
    size_t count;
    int status;
    bool async;
};

struct fake {
    struct tendril_hc *hc;
    size_t num_ports;
    struct fake_hc_port ports[FAKE_HC_PORTS];
    struct fake_xfer *xfers;
    size_t num_xfers;
    struct tendril_async *asyncs[MAX_ASYNCS];
    int async_status[MAX_ASYNCS];
    size_t num_asyncs;
    bool failing;
    bool absent_silent;
    bool fail_on_suspend;
    bool retire_later;
    bool cancel_hangs;
    size_t overreport;
    uint64_t poll_step_ns;
    struct fake_hc_options options;
    struct fake_op ops[FAKE_HC_OPS];
    void (*status_hook)(uint8_t port, struct tendril_port_status *st, void *ctx);
    void *status_ctx;
    uint8_t next_address;
    uint16_t pci_command;
    // The endpoints the controller has open, which it reads as it stops and as
    // it frees their device, as a controller driver does.
    struct tendril_endpoint *held[MAX_HELD];
    size_t num_held;
};

static struct fake fake;
// The operations the core calls, those of tendril_xhci_ops as the options
// leave them.
static struct tendril_hcd_ops fake_ops;

// The controller's context: it has no registers, and PCI configuration space
// only where the options ask for it.
static uint32_t fake_pci_read(struct glue_device *dev, uint16_t offset, size_t size) {
    (void)dev;
    (void)size;
    switch (offset) {
        case 0x00: {
            return fake.options.vendor;
        }
        case 0x02: {
            return fake.options.device;
        }
        case 0x04: {
            return fake.pci_command;
        }
        case 0x08: {
            return fake.options.revision;
        }
        default: {
            return 0;
        }
    }
}

static void fake_pci_write(
    struct glue_device *dev,
    uint16_t offset,
    uint32_t value,
    size_t size
) {
    (void)dev;
    (void)size;
    if (offset == 0x04) {
        fake.pci_command = (uint16_t)value;
    }
}

static struct glue_device fake_device = {
    .pci_read = fake_pci_read,
    .pci_write = fake_pci_write
};

// Whether this call of operation `op` fails, with what, and whether it
// completes with the failure rather than returning it.
static bool op_fails(int op, int *status, bool *async) {
    struct fake_op *o = &fake.ops[op];
    o->calls++;
    if (o->from == 0 || o->calls < o->from || o->calls - o->from >= o->count) {
        return false;
    }
    *status = o->status;
    *async = o->async;
    if (tracing) {
        fprintf(stderr, "fake_hc: operation %d fails with %d\n", op, o->status);
    }
    return true;
}

// Operations complete at the next poll, as hardware's would, but at once on a
// dead controller, which polls no more.
static void later(struct tendril_async *async, int status) {
    if (fake.hc != NULL && fake.hc->dead) {
        tendril_async_complete(fake.hc, async, status);
        return;
    }
    if (tracing) {
        fprintf(stderr, "fake_hc: operation %p queued\n", (void *)async);
    }
    if (fake.num_asyncs == MAX_ASYNCS) {
        fprintf(stderr, "fake_hc: too many operations at once\n");
        abort();
    }
    fake.asyncs[fake.num_asyncs] = async;
    fake.async_status[fake.num_asyncs] = status;
    fake.num_asyncs++;
}

// An operation that completes later, unless it fails at once.
static int async_op(int op, struct tendril_async *async) {
    int st;
    bool deferred;
    if (op_fails(op, &st, &deferred)) {
        if (!deferred) {
            return st;
        }
        later(async, st);
        return TENDRIL_OK;
    }
    later(async, TENDRIL_OK);
    return TENDRIL_OK;
}

static struct model_device *model_of(struct tendril_device *dev) {
    if (dev == NULL || dev->port == NULL) {
        return NULL;
    }
    if (dev->parent == NULL) {
        uint8_t n = dev->port->number;
        if (n == 0 || n > fake.num_ports || !fake.ports[n - 1].enabled) {
            return NULL;
        }
        return fake.ports[n - 1].model;
    }
    struct model_device *hub = model_of(dev->parent);
    if (hub == NULL) {
        return NULL;
    }
    return model_route(hub, dev->port->number);
}

// Whether the port of `dev`, or of a hub on its way, is suspended.
static bool asleep(struct tendril_device *dev) {
    for (; dev != NULL && dev->port != NULL; dev = dev->parent) {
        if (dev->parent == NULL) {
            uint8_t n = dev->port->number;
            return n != 0 && n <= fake.num_ports && fake.ports[n - 1].suspended;
        }
        struct model_device *hub = model_of(dev->parent);
        if (hub != NULL && model_route_asleep(hub, dev->port->number)) {
            return true;
        }
    }
    return false;
}

static void build_ops(void) {
    static const int optional[] = {
        FAKE_HC_OP_DEVICE_ADDRESS, FAKE_HC_OP_DEVICE_RESET, FAKE_HC_OP_DEVICE_SUSPEND,
        FAKE_HC_OP_HUB_UPDATE, FAKE_HC_OP_ALLOC_STREAMS, FAKE_HC_OP_SUSPEND, FAKE_HC_OP_RESUME
    };
    fake_ops = tendril_xhci_ops;
    for (size_t i = 0; i < sizeof(optional) / sizeof(int); i++) {
        uint32_t bit = (uint32_t)1 << optional[i];
        bool on = (fake.options.offer & bit) != 0;
        bool off = (fake.options.omit & bit) != 0;
        switch (optional[i]) {
            case FAKE_HC_OP_DEVICE_ADDRESS: {
                fake_ops.device_address = on ? fake_ops.device_address : NULL;
                break;
            }
            case FAKE_HC_OP_DEVICE_RESET: {
                fake_ops.device_reset = on ? fake_ops.device_reset : NULL;
                break;
            }
            case FAKE_HC_OP_DEVICE_SUSPEND: {
                fake_ops.device_suspend = on ? fake_ops.device_suspend : NULL;
                break;
            }
            case FAKE_HC_OP_HUB_UPDATE: {
                fake_ops.hub_update = off ? NULL : fake_ops.hub_update;
                break;
            }
            case FAKE_HC_OP_ALLOC_STREAMS: {
                fake_ops.alloc_streams = off ? NULL : fake_ops.alloc_streams;
                break;
            }
            case FAKE_HC_OP_SUSPEND: {
                fake_ops.suspend = off ? NULL : fake_ops.suspend;
                break;
            }
            default: {
                fake_ops.resume = off ? NULL : fake_ops.resume;
                break;
            }
        }
    }
}

static int fake_start(struct tendril_hc *hc) {
    int st;
    bool deferred;
    fake.hc = hc;
    if (op_fails(FAKE_HC_OP_START, &st, &deferred)) {
        return st;
    }
    hc->hcd = &fake;
    hc->data32 = fake.options.data32;
    build_ops();
    hc->ops = &fake_ops;
    st = tendril_roothub_init(hc, fake.num_ports);
    for (size_t i = 0; st == TENDRIL_OK && i < fake.num_ports; i++) {
        hc->root.ports[i].superspeed = fake.ports[i].superspeed;
    }
    return st;
}

static void fail_all(struct tendril_hc *hc, int status) {
    while (fake.xfers != NULL) {
        struct fake_xfer *f = fake.xfers;
        fake.xfers = f->next;
        fake.num_xfers--;
        tendril_transfer_complete(hc, f->xfer, status, 0);
        free(f);
    }
}

static bool known_device(struct tendril_hc *hc, const struct tendril_device *dev) {
    struct tendril_list *it;
    LIST_FOR_EACH(it, &hc->devices) {
        if (CONTAINER_OF(it, struct tendril_device, node) == dev) {
            return true;
        }
    }
    return false;
}

// Stopping, the controller reads the endpoints it holds, as a driver does,
// each of a device not yet freed, and fails what it had under way, changes of
// configuration it had already made among them: it keeps their endpoints until
// it frees their devices.
static void fake_stop(struct tendril_hc *hc) {
    for (size_t i = 0; i < fake.num_held; i++) {
        if (!known_device(hc, fake.held[i]->dev)) {
            fprintf(stderr, "fake_hc: an endpoint held of a device freed\n");
            abort();
        }
    }
    fail_all(hc, TENDRIL_ERR_NO_DEVICE);
    for (size_t i = 0; i < fake.num_asyncs; i++) {
        tendril_async_complete(hc, fake.asyncs[i], TENDRIL_ERR_NO_DEVICE);
    }
    fake.num_asyncs = 0;
}

static void fake_destroy(struct tendril_hc *hc) {
    if (fake.num_held != 0) {
        fprintf(stderr, "fake_hc: endpoints held past their devices\n");
        abort();
    }
    hc->hcd = NULL;
}

static bool fake_irq(struct tendril_hc *hc) {
    (void)hc;
    return false;
}

static void finish_reset(struct tendril_hc *hc, size_t i) {
    struct fake_hc_port *p = &fake.ports[i];
    if (!p->resetting || p->reset_hangs || glue_now() < p->reset_end) {
        return;
    }
    p->resetting = false;
    if (!p->reset_quiet) {
        p->change |= TENDRIL_PORT_STAT_C_RESET;
    }
    if (p->warm) {
        p->change |= TENDRIL_PORT_STAT_C_BH_RESET;
    }
    if (p->model != NULL && !p->reset_disables) {
        p->enabled = true;
        model_reset(p->model);
    }
    if (p->superspeed) {
        p->link = p->enabled ? TENDRIL_SS_LINK_U0 : TENDRIL_SS_LINK_RX_DETECT;
    }
    tendril_roothub_changed(hc, (uint8_t)(i + 1));
}

static bool control_in(const struct tendril_transfer *xfer) {
    return (xfer->setup.request_type & TENDRIL_DIR_IN) != 0;
}

// Where the controller reads and writes a transfer's data: its bounce buffer,
// its own, or what its bus address reaches. That is what the glue maps there,
// or where the glue never gave the address, the caller's memory at that host
// address, as outside the glue's IOMMU modes.
static uint8_t *xfer_data(struct tendril_transfer *xfer) {
    static uint8_t none[1];
    if (xfer->internal.bounce != NULL) {
        return xfer->internal.bounce;
    }
    if (xfer->buffer == NULL && (xfer->flags & TENDRIL_XFER_DMA) != 0) {
        uint8_t *p = xfer->length == 0 ? none : glue_dma_host(xfer->dma, xfer->length);
        return p != NULL ? p : (uint8_t *)(uintptr_t)xfer->dma;
    }
    return xfer->buffer;
}

// Each isochronous packet goes to the model's own transfer operation, where it
// has one; one it answers with nothing carries all of an OUT packet and none
// of an IN one.
static void run_isoc(
    struct tendril_hc *hc,
    struct tendril_transfer *xfer,
    struct model_device *model
) {
    struct tendril_endpoint *ep = xfer->endpoint;
    uint8_t *data = xfer_data(xfer);
    bool in = (ep->address & 0x80) != 0;
    size_t actual = 0;
    size_t off = 0;
    for (size_t i = 0; i < xfer->num_iso_packets; i++) {
        struct tendril_iso_packet *pkt = &xfer->iso_packets[i];
        pkt->status = TENDRIL_OK;
        pkt->actual = in ? 0 : pkt->length;
        size_t got = 0;
        int st = model_iso(model, ep->address, data + off, pkt->length, &got);
        if (st == TENDRIL_OK) {
            pkt->actual = got + fake.overreport;
        } else if (st != MODEL_PENDING) {
            pkt->status = st;
            pkt->actual = 0;
        }
        actual += pkt->actual;
        off += pkt->length;
    }
    tendril_transfer_complete(hc, xfer, TENDRIL_OK, actual);
}

// Asks the model for the transfer's outcome; false while it waits.
static bool run_xfer(struct tendril_hc *hc, struct tendril_transfer *xfer) {
    struct tendril_endpoint *ep = xfer->endpoint;
    struct model_device *model = model_of(ep->dev);
    uint8_t *data = xfer_data(xfer);
    size_t actual = 0;
    int st;
    bool in;
    if (model == NULL) {
        if (fake.absent_silent) {
            return false;
        }
        tendril_transfer_complete(hc, xfer, TENDRIL_ERR_IO, 0);
        return true;
    }
    // A suspended device answers nothing.
    if (asleep(ep->dev)) {
        return false;
    }
    if (ep->type == TENDRIL_ENDPOINT_XFER_CONTROL) {
        struct model_setup setup = {
            xfer->setup.request_type, xfer->setup.request, tendril_le16(xfer->setup.value),
            tendril_le16(xfer->setup.index), tendril_le16(xfer->setup.length)
        };
        size_t length = xfer->length < setup.length ? xfer->length : setup.length;
        st = model_control(model, &setup, data, length, &actual);
        in = control_in(xfer);
    } else if (ep->type == TENDRIL_ENDPOINT_XFER_ISOC) {
        run_isoc(hc, xfer, model);
        return true;
    } else {
        st = model_transfer(model, ep->address, xfer->stream, data, xfer->length, &actual);
        in = (ep->address & 0x80) != 0;
    }
    if (st == MODEL_PENDING) {
        return false;
    }
    if (tracing) {
        fprintf(
            stderr,
            "fake_hc: dev %u ep %02x type %d setup %02x %02x %04x %04x %04x len %zu -> %d %zu",
            ep->dev->address, ep->address, ep->type,
            xfer->setup.request_type, xfer->setup.request, tendril_le16(xfer->setup.value),
            tendril_le16(xfer->setup.index), tendril_le16(xfer->setup.length), xfer->length,
            st, actual
        );
        for (size_t i = 0; in && i < actual && i < 16; i++) {
            fprintf(stderr, " %02x", data[i]);
        }
        fputc('\n', stderr);
    }
    if (actual > xfer->length) {
        fprintf(stderr, "fake_hc: a model gave more than the buffer holds\n");
        abort();
    }
    if (st == TENDRIL_OK && in && actual < xfer->length
     && (xfer->flags & TENDRIL_XFER_SHORT_NOT_OK) != 0) {
        st = TENDRIL_ERR_SHORT;
    }
    if (st == TENDRIL_OK) {
        actual += fake.overreport;
    }
    tendril_transfer_complete(hc, xfer, st, actual);
    // As the controller drivers do, those queued behind a transfer that halted
    // its pipe are retired without having run.
    if (tendril_endpoint_halts(ep, st)) {
        for (struct fake_xfer *f = fake.xfers; f != NULL; f = f->next) {
            if (f->xfer != xfer && f->xfer->endpoint == ep && !f->cancelled) {
                f->cancelled = true;
                f->retiring = fake.retire_later;
                f->xfer->internal.cancel_status = TENDRIL_ERR_HALTED;
            }
        }
    }
    return true;
}

static uint64_t next_service(const struct tendril_transfer *xfer) {
    if (xfer->endpoint->type != TENDRIL_ENDPOINT_XFER_INT) {
        return 0;
    }
    return glue_time() + (uint64_t)xfer->endpoint->interval * 125000;
}

static void fake_poll(struct tendril_hc *hc) {
    if (fake.poll_step_ns != 0) {
        glue_set_now(glue_time() + fake.poll_step_ns);
    }
    size_t n = fake.num_asyncs;
    struct tendril_async *asyncs[MAX_ASYNCS];
    int status[MAX_ASYNCS];
    memcpy(asyncs, fake.asyncs, n * sizeof(struct tendril_async *));
    memcpy(status, fake.async_status, n * sizeof(int));
    fake.num_asyncs = 0;
    for (size_t i = 0; i < n; i++) {
        if (tracing) {
            fprintf(stderr, "fake_hc: operation %p done\n", (void *)asyncs[i]);
        }
        tendril_async_complete(hc, asyncs[i], status[i]);
    }
    for (size_t i = 0; i < fake.num_ports; i++) {
        finish_reset(hc, i);
    }
    struct fake_xfer **link = &fake.xfers;
    while (*link != NULL) {
        struct fake_xfer *f = *link;
        bool done;
        if (f->lost) {
            done = false;
        } else if (f->retiring) {
            f->retiring = false;
            done = false;
        } else if (f->cancelled) {
            tendril_transfer_complete(hc, f->xfer, f->xfer->internal.cancel_status, 0);
            done = true;
        } else if (glue_time() < f->due) {
            done = false;
        } else {
            done = run_xfer(hc, f->xfer);
            if (!done) {
                f->due = next_service(f->xfer);
            }
        }
        if (done) {
            *link = f->next;
            fake.num_xfers--;
            free(f);
        } else {
            link = &f->next;
        }
    }
    if (fake.failing) {
        fake.failing = false;
        hc->dead = true;
        fail_all(hc, TENDRIL_ERR_NO_DEVICE);
    }
}

static uint32_t fake_frame_number(struct tendril_hc *hc) {
    (void)hc;
    return (uint32_t)(glue_now() / 1000000);
}

static void fake_port_status(struct tendril_hc *hc, uint8_t port, struct tendril_port_status *st) {
    finish_reset(hc, (size_t)port - 1);
    struct fake_hc_port *p = &fake.ports[port - 1];
    st->status = 0;
    if (!p->off) {
        st->status = p->superspeed ? TENDRIL_SS_PORT_STAT_POWER : TENDRIL_PORT_STAT_POWER;
    }
    st->speed = TENDRIL_SPEED_FULL;
    // A SuperSpeed port has no speed bits, and loses its device to the USB 2.0
    // port beside it while its link is disabled.
    bool linked = !p->superspeed || p->link != TENDRIL_SS_LINK_DISABLED;
    if (p->model != NULL && !p->off && linked) {
        st->status |= TENDRIL_PORT_STAT_CONNECTION;
        st->speed = p->model->speed;
        if (!p->superspeed && p->model->speed == TENDRIL_SPEED_LOW) {
            st->status |= TENDRIL_PORT_STAT_LOW_SPEED;
        } else if (!p->superspeed && p->model->speed == TENDRIL_SPEED_HIGH) {
            st->status |= TENDRIL_PORT_STAT_HIGH_SPEED;
        }
    }
    if (p->enabled) {
        st->status |= TENDRIL_PORT_STAT_ENABLE;
    }
    if (p->suspended && !p->superspeed) {
        st->status |= TENDRIL_PORT_STAT_SUSPEND;
    }
    if (p->resetting) {
        st->status |= TENDRIL_PORT_STAT_RESET;
    }
    if (p->over_current) {
        st->status |= TENDRIL_PORT_STAT_OVER_CURRENT;
    }
    if (p->superspeed) {
        st->status |= (uint16_t)(p->link << TENDRIL_SS_PORT_STAT_LINK_STATE_SHIFT);
    }
    st->change = p->change;
    if (fake.status_hook != NULL) {
        fake.status_hook(port, st, fake.status_ctx);
    }
    if (tracing) {
        fprintf(
            stderr, "fake_hc: port %u status %04x change %04x at %llu\n",
            port, st->status, st->change, (unsigned long long)glue_time()
        );
    }
}

// SET_FEATURE(PORT_LINK_STATE) on a SuperSpeed root port.
static void set_link(struct tendril_hc *hc, uint8_t port, uint8_t link) {
    struct fake_hc_port *p = &fake.ports[port - 1];
    switch (link) {
        case TENDRIL_SS_LINK_U3: {
            if (p->enabled) {
                p->link = TENDRIL_SS_LINK_U3;
                p->suspended = true;
                fake.failing |= fake.fail_on_suspend;
            }
            break;
        }
        case TENDRIL_SS_LINK_U0: {
            if (p->link == TENDRIL_SS_LINK_U3) {
                p->link = TENDRIL_SS_LINK_U0;
                p->suspended = false;
                p->change |= TENDRIL_PORT_STAT_C_LINK_STATE;
                tendril_roothub_changed(hc, port);
            }
            break;
        }
        case TENDRIL_SS_LINK_DISABLED: {
            p->link = TENDRIL_SS_LINK_DISABLED;
            p->enabled = false;
            p->suspended = false;
            break;
        }
        default: {
            p->link = link;
            if (link == TENDRIL_SS_LINK_RX_DETECT && p->model != NULL && !p->off) {
                p->link = TENDRIL_SS_LINK_U0;
                p->enabled = true;
                p->change |= TENDRIL_PORT_STAT_C_CONNECTION;
                tendril_roothub_changed(hc, port);
            }
            break;
        }
    }
}

static int fake_port_set_feature(struct tendril_hc *hc, uint8_t port, int feature) {
    struct fake_hc_port *p = &fake.ports[port - 1];
    int st;
    bool deferred;
    if (tracing) {
        fprintf(stderr, "fake_hc: port %u set %d\n", port, feature);
    }
    if (op_fails(FAKE_HC_OP_PORT_SET, &st, &deferred)) {
        return st;
    }
    switch (PORT_FEATURE_SELECTOR(feature)) {
        case TENDRIL_PORT_FEAT_RESET:
        case TENDRIL_PORT_FEAT_BH_RESET: {
            // A reset ends a suspend too.
            p->resetting = true;
            p->warm = PORT_FEATURE_SELECTOR(feature) == TENDRIL_PORT_FEAT_BH_RESET;
            p->enabled = false;
            p->suspended = false;
            p->reset_end = glue_now() + (uint64_t)10 * 1000000;
            return TENDRIL_OK;
        }
        case TENDRIL_PORT_FEAT_SUSPEND: {
            p->suspended = p->enabled;
            fake.failing |= fake.fail_on_suspend;
            return TENDRIL_OK;
        }
        case TENDRIL_PORT_FEAT_LINK_STATE: {
            set_link(hc, port, (uint8_t)PORT_FEATURE_PARAM(feature));
            return TENDRIL_OK;
        }
        case TENDRIL_PORT_FEAT_POWER: {
            if (p->off && p->model != NULL) {
                p->change |= TENDRIL_PORT_STAT_C_CONNECTION;
            }
            p->off = false;
            if (p->superspeed) {
                p->enabled = p->model != NULL;
                p->link = p->enabled ? TENDRIL_SS_LINK_U0 : TENDRIL_SS_LINK_RX_DETECT;
            }
            return TENDRIL_OK;
        }
        default: {
            return TENDRIL_OK;
        }
    }
}

static int fake_port_clear_feature(struct tendril_hc *hc, uint8_t port, int feature) {
    struct fake_hc_port *p = &fake.ports[port - 1];
    int st;
    bool deferred;
    if (tracing) {
        fprintf(stderr, "fake_hc: port %u clear %d\n", port, feature);
    }
    if (op_fails(FAKE_HC_OP_PORT_CLEAR, &st, &deferred)) {
        return st;
    }
    switch (feature) {
        case TENDRIL_PORT_FEAT_ENABLE: {
            p->enabled = false;
            break;
        }
        case TENDRIL_PORT_FEAT_SUSPEND: {
            if (p->suspended) {
                p->suspended = false;
                p->change |= TENDRIL_PORT_STAT_C_SUSPEND;
                tendril_roothub_changed(hc, port);
            }
            break;
        }
        case TENDRIL_PORT_FEAT_POWER: {
            p->off = true;
            p->enabled = false;
            break;
        }
        case TENDRIL_PORT_FEAT_C_CONNECTION:
        case TENDRIL_PORT_FEAT_C_ENABLE:
        case TENDRIL_PORT_FEAT_C_SUSPEND:
        case TENDRIL_PORT_FEAT_C_OVER_CURRENT:
        case TENDRIL_PORT_FEAT_C_RESET: {
            p->change &= (uint16_t)~(1 << (feature - TENDRIL_PORT_FEAT_C_CONNECTION));
            break;
        }
        case TENDRIL_PORT_FEAT_C_BH_RESET: {
            p->change &= (uint16_t)~TENDRIL_PORT_STAT_C_BH_RESET;
            break;
        }
        case TENDRIL_PORT_FEAT_C_LINK_STATE: {
            p->change &= (uint16_t)~TENDRIL_PORT_STAT_C_LINK_STATE;
            break;
        }
        case TENDRIL_PORT_FEAT_C_CONFIG_ERROR: {
            p->change &= (uint16_t)~TENDRIL_PORT_STAT_C_CONFIG_ERROR;
            break;
        }
        default: {
            break;
        }
    }
    return TENDRIL_OK;
}

static int fake_device_init(
    struct tendril_hc *hc,
    struct tendril_device *dev,
    struct tendril_async *async
) {
    (void)hc;
    (void)dev;
    return async_op(FAKE_HC_OP_DEVICE_INIT, async);
}

// As an xHCI controller's Address Device command, which sends SET_ADDRESS
// itself.
static int fake_device_address(
    struct tendril_hc *hc,
    struct tendril_device *dev,
    struct tendril_async *async
) {
    (void)hc;
    int st = async_op(FAKE_HC_OP_DEVICE_ADDRESS, async);
    if (st == TENDRIL_OK) {
        fake.next_address = (uint8_t)(fake.next_address % 127 + 1);
        dev->address = fake.next_address;
    }
    return st;
}

// As an xHCI controller's Reset Device command, which disables every endpoint
// but endpoint 0.
static int fake_device_reset(
    struct tendril_hc *hc,
    struct tendril_device *dev,
    struct tendril_async *async
) {
    (void)hc;
    int st = async_op(FAKE_HC_OP_DEVICE_RESET, async);
    for (size_t i = 0; st == TENDRIL_OK && i < dev->num_interfaces; i++) {
        struct tendril_interface *intf = &dev->interfaces[i];
        for (size_t e = 0; e < intf->num_endpoints; e++) {
            intf->endpoints[e].open = false;
            intf->endpoints[e].hcd = NULL;
        }
    }
    return st;
}

static int fake_ep0_update(
    struct tendril_hc *hc,
    struct tendril_device *dev,
    struct tendril_async *async
) {
    (void)hc;
    (void)dev;
    return async_op(FAKE_HC_OP_EP0_UPDATE, async);
}

static int fake_hub_update(
    struct tendril_hc *hc,
    struct tendril_device *dev,
    struct tendril_async *async
) {
    (void)hc;
    (void)dev;
    return async_op(FAKE_HC_OP_HUB_UPDATE, async);
}

static int fake_device_suspend(
    struct tendril_hc *hc,
    struct tendril_device *dev,
    struct tendril_async *async
) {
    (void)hc;
    (void)dev;
    return async_op(FAKE_HC_OP_DEVICE_SUSPEND, async);
}

// A configuration that fails leaves the endpoints as they were.
static int fake_configure(
    struct tendril_hc *hc,
    struct tendril_device *dev,
    struct tendril_endpoint **drop,
    size_t num_drop,
    struct tendril_endpoint **add,
    size_t num_add,
    struct tendril_async *async
) {
    int st;
    bool deferred;
    (void)hc;
    (void)dev;
    if (op_fails(FAKE_HC_OP_CONFIGURE, &st, &deferred)) {
        if (!deferred) {
            return st;
        }
        later(async, st);
        return TENDRIL_OK;
    }
    for (size_t i = 0; i < num_drop; i++) {
        if (!list_empty(&drop[i]->transfers)) {
            fprintf(stderr, "fake_hc: an endpoint dropped with transfers queued\n");
            abort();
        }
        drop[i]->open = false;
        drop[i]->hcd = NULL;
        for (size_t j = 0; j < fake.num_held; j++) {
            if (fake.held[j] == drop[i]) {
                fake.held[j] = fake.held[--fake.num_held];
                break;
            }
        }
    }
    for (size_t i = 0; i < num_add; i++) {
        add[i]->open = true;
        add[i]->hcd = &fake_device;
        if (fake.num_held == MAX_HELD) {
            fprintf(stderr, "fake_hc: too many endpoints open\n");
            abort();
        }
        fake.held[fake.num_held++] = add[i];
    }
    later(async, TENDRIL_OK);
    return TENDRIL_OK;
}

static int fake_endpoint_reset(
    struct tendril_hc *hc,
    struct tendril_endpoint *ep,
    struct tendril_async *async
) {
    (void)hc;
    (void)ep;
    return async_op(FAKE_HC_OP_ENDPOINT_RESET, async);
}

static int fake_alloc_streams(
    struct tendril_hc *hc,
    struct tendril_endpoint **eps,
    size_t count,
    size_t streams,
    struct tendril_async *async
) {
    int st;
    bool deferred;
    (void)hc;
    if (op_fails(FAKE_HC_OP_ALLOC_STREAMS, &st, &deferred)) {
        if (!deferred) {
            return st;
        }
        later(async, st);
        return TENDRIL_OK;
    }
    size_t most = fake.options.max_streams;
    for (size_t i = 0; i < count; i++) {
        eps[i]->streams = most != 0 && most < streams ? most : streams;
    }
    later(async, TENDRIL_OK);
    return TENDRIL_OK;
}

static void fake_device_free(
    struct tendril_hc *hc,
    struct tendril_device *dev,
    struct tendril_async *async
) {
    (void)hc;
    for (size_t i = 0; i < fake.num_held; ) {
        if (fake.held[i]->dev == dev) {
            fake.held[i] = fake.held[--fake.num_held];
        } else {
            i++;
        }
    }
    later(async, TENDRIL_OK);
}

void fake_hc_absent_silent(bool silent) {
    fake.absent_silent = silent;
}

void fake_hc_fail_on_suspend(bool fail) {
    fake.fail_on_suspend = fail;
}

void fake_hc_retire_later(bool deferred) {
    fake.retire_later = deferred;
}

void fake_hc_cancel_hangs(bool hangs) {
    fake.cancel_hangs = hangs;
}

void fake_hc_overreport(size_t extra) {
    fake.overreport = extra;
}

void fake_hc_poll_step(uint64_t ms) {
    fake.poll_step_ns = ms * 1000000;
}

bool fake_hc_wake(struct tendril_hc *hc, uint8_t port) {
    struct fake_hc_port *p = &fake.ports[port - 1];
    if (!p->suspended || p->model == NULL || !p->model->remote_wakeup) {
        return false;
    }
    p->suspended = false;
    if (p->superspeed) {
        p->link = TENDRIL_SS_LINK_U0;
        p->change |= TENDRIL_PORT_STAT_C_LINK_STATE;
    } else {
        p->change |= TENDRIL_PORT_STAT_C_SUSPEND;
    }
    tendril_roothub_changed(hc, port);
    return true;
}

static int fake_hc_suspend(struct tendril_hc *hc) {
    int st;
    bool deferred;
    (void)hc;
    return op_fails(FAKE_HC_OP_SUSPEND, &st, &deferred) ? st : TENDRIL_OK;
}

static int fake_hc_resume(struct tendril_hc *hc) {
    int st;
    bool deferred;
    (void)hc;
    return op_fails(FAKE_HC_OP_RESUME, &st, &deferred) ? st : TENDRIL_OK;
}

static int fake_submit(struct tendril_hc *hc, struct tendril_transfer *xfer) {
    int st;
    bool deferred;
    (void)hc;
    if (!xfer->endpoint->open && xfer->endpoint->type != TENDRIL_ENDPOINT_XFER_CONTROL) {
        fprintf(stderr, "fake_hc: a transfer on an endpoint not open\n");
        abort();
    }
    if (op_fails(FAKE_HC_OP_SUBMIT, &st, &deferred)) {
        return st;
    }
    struct fake_xfer *f = calloc(1, sizeof(struct fake_xfer));
    if (f == NULL) {
        abort();
    }
    f->xfer = xfer;
    f->due = next_service(xfer);
    struct fake_xfer **link = &fake.xfers;
    while (*link != NULL) {
        link = &(*link)->next;
    }
    *link = f;
    fake.num_xfers++;
    return TENDRIL_OK;
}

static void fake_cancel(struct tendril_hc *hc, struct tendril_transfer *xfer) {
    (void)hc;
    for (struct fake_xfer *f = fake.xfers; f != NULL; f = f->next) {
        if (f->xfer == xfer) {
            f->cancelled = true;
            f->lost = fake.cancel_hangs;
        }
    }
}

const struct tendril_hcd_ops tendril_xhci_ops = {
    .name = "fake",
    .start = fake_start,
    .stop = fake_stop,
    .destroy = fake_destroy,
    .irq = fake_irq,
    .poll = fake_poll,
    .frame_number = fake_frame_number,
    .port_status = fake_port_status,
    .port_set_feature = fake_port_set_feature,
    .port_clear_feature = fake_port_clear_feature,
    .device_init = fake_device_init,
    .device_address = fake_device_address,
    .device_reset = fake_device_reset,
    .ep0_update = fake_ep0_update,
    .hub_update = fake_hub_update,
    .configure = fake_configure,
    .endpoint_reset = fake_endpoint_reset,
    .alloc_streams = fake_alloc_streams,
    .device_free = fake_device_free,
    .device_suspend = fake_device_suspend,
    .suspend = fake_hc_suspend,
    .resume = fake_hc_resume,
    .submit = fake_submit,
    .cancel = fake_cancel
};

struct tendril_hc *fake_hc_add_with(size_t num_ports, const struct fake_hc_options *options) {
    memset(&fake, 0, sizeof(struct fake));
    tracing = getenv("TENDRIL_TEST_TRACE") != NULL;
    fake.num_ports = num_ports < FAKE_HC_PORTS ? num_ports : FAKE_HC_PORTS;
    if (options != NULL) {
        fake.options = *options;
    }
    for (size_t i = 0; i < fake.num_ports; i++) {
        fake.ports[i].superspeed = (fake.options.superspeed & ((uint32_t)1 << i)) != 0;
        fake.ports[i].link = TENDRIL_SS_LINK_RX_DETECT;
    }
    struct tendril_hc_config config = { 0 };
    config.type = TENDRIL_HC_XHCI;
    config.ctx = &fake_device;
    config.pci = fake.options.pci;
    config.irq = fake.options.irq;
    config.quirks = fake.options.quirks;
    struct tendril_hc *hc = NULL;
    if (tendril_hc_add(&config, &hc) != TENDRIL_OK) {
        return NULL;
    }
    return hc;
}

struct tendril_hc *fake_hc_add(size_t num_ports) {
    return fake_hc_add_with(num_ports, NULL);
}

void fake_hc_remove(struct tendril_hc *hc) {
    tendril_hc_remove(hc);
    while (fake.xfers != NULL) {
        struct fake_xfer *f = fake.xfers;
        fake.xfers = f->next;
        free(f);
    }
    fake.num_xfers = 0;
    fake.hc = NULL;
}

void fake_hc_fail_op(int op, size_t n, size_t count, int status, bool async) {
    struct fake_op *o = &fake.ops[op];
    o->from = n != 0 ? o->calls + n : 0;
    o->count = count;
    o->status = status;
    o->async = async;
}

size_t fake_hc_op_calls(int op) {
    return fake.ops[op].calls;
}

struct fake_hc_options *fake_hc_live_options(void) {
    return &fake.options;
}

struct fake_hc_port *fake_hc_port(uint8_t port) {
    return &fake.ports[port - 1];
}

void fake_hc_changed(struct tendril_hc *hc, uint8_t port) {
    tendril_glue_lock(hc->ctx);
    tendril_roothub_changed(hc, port);
    tendril_glue_unlock(hc->ctx);
}

void fake_hc_status_hook(
    void (*hook)(uint8_t port, struct tendril_port_status *st, void *ctx),
    void *ctx
) {
    fake.status_hook = hook;
    fake.status_ctx = ctx;
}

uint16_t fake_hc_pci_command(void) {
    return fake.pci_command;
}

void fake_hc_plug(struct tendril_hc *hc, uint8_t port, struct model_device *model) {
    struct fake_hc_port *p = &fake.ports[port - 1];
    tendril_glue_lock(hc->ctx);
    p->model = model;
    p->change |= TENDRIL_PORT_STAT_C_CONNECTION;
    if (model == NULL) {
        p->enabled = false;
        p->suspended = false;
        p->resetting = false;
    }
    // A SuperSpeed link trains by itself, and its port enables itself.
    if (p->superspeed && !p->off) {
        p->enabled = model != NULL;
        p->link = model != NULL ? TENDRIL_SS_LINK_U0 : TENDRIL_SS_LINK_RX_DETECT;
    }
    tendril_roothub_changed(hc, port);
    tendril_glue_unlock(hc->ctx);
}

void fake_hc_fail(struct tendril_hc *hc) {
    (void)hc;
    fake.failing = true;
}

size_t fake_hc_pending(void) {
    return fake.num_xfers;
}

// Polls, then moves the clock to the next thing due: a timer, a transfer, or a
// port reset ending. A transfer waits at least a frame, so that a device
// answering at once cannot hold the clock still.
static void step(struct tendril_hc *hc, uint64_t end) {
    uint64_t deadline = tendril_hc_poll(hc);
    if (fake.num_asyncs != 0) {
        return;
    }
    uint64_t now = glue_now();
    uint64_t next = end;
    if (deadline < next) {
        next = deadline;
    }
    for (struct fake_xfer *f = fake.xfers; f != NULL; f = f->next) {
        uint64_t retry = f->due > now ? f->due : now + 1000000;
        if (retry < next) {
            next = retry;
        }
    }
    for (size_t i = 0; i < fake.num_ports; i++) {
        if (fake.ports[i].resetting && fake.ports[i].reset_end < next) {
            next = fake.ports[i].reset_end;
        }
    }
    if (next > now) {
        glue_set_now(next);
    }
}

void fake_hc_run(struct tendril_hc *hc, uint64_t ms) {
    uint64_t end = glue_now() + ms * 1000000;
    while (glue_now() < end) {
        step(hc, end);
    }
}

bool fake_hc_run_until(
    struct tendril_hc *hc,
    bool (*done)(void *ctx),
    void *ctx,
    uint64_t ms
) {
    uint64_t end = glue_now() + ms * 1000000;
    while (!done(ctx)) {
        if (glue_now() >= end) {
            return false;
        }
        step(hc, end);
    }
    return true;
}

static bool hc_ready(void *ctx) {
    return tendril_hc_ready(ctx);
}

bool fake_hc_settle(struct tendril_hc *hc, uint64_t ms) {
    return fake_hc_run_until(hc, hc_ready, hc, ms);
}
