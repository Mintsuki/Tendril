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

struct fake_port {
    struct model_device *model;
    bool enabled;
    bool suspended;
    bool resetting;
    uint64_t reset_end;
    uint16_t change;
};

struct fake_xfer {
    struct tendril_transfer *xfer;
    struct fake_xfer *next;
    bool cancelled;
    // Its model is not asked before then, as an interrupt endpoint is served
    // once an interval.
    uint64_t due;
};

static bool tracing;

#define MAX_ASYNCS 64

struct fake {
    struct tendril_hc *hc;
    size_t num_ports;
    struct fake_port ports[FAKE_HC_PORTS];
    struct fake_xfer *xfers;
    size_t num_xfers;
    struct tendril_async *asyncs[MAX_ASYNCS];
    int async_status[MAX_ASYNCS];
    size_t num_asyncs;
    bool failing;
    bool absent_silent;
    bool fail_on_suspend;
};

static struct fake fake;
// The controller's context: it has no registers, nor PCI configuration space.
static struct glue_device fake_device;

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
    if (hub == NULL || hub->hub == NULL) {
        return NULL;
    }
    return model_hub_child(hub->hub, dev->port->number);
}

// Whether the port of `dev`, or of a hub on its way, is suspended.
static bool asleep(struct tendril_device *dev) {
    for (; dev != NULL && dev->port != NULL; dev = dev->parent) {
        if (dev->parent == NULL) {
            uint8_t n = dev->port->number;
            return n != 0 && n <= fake.num_ports && fake.ports[n - 1].suspended;
        }
        struct model_device *hub = model_of(dev->parent);
        if (hub != NULL && hub->hub != NULL && model_hub_suspended(hub->hub, dev->port->number)) {
            return true;
        }
    }
    return false;
}

static int fake_start(struct tendril_hc *hc) {
    fake.hc = hc;
    hc->hcd = &fake;
    return tendril_roothub_init(hc, fake.num_ports);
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

static void fake_stop(struct tendril_hc *hc) {
    fail_all(hc, TENDRIL_ERR_NO_DEVICE);
    for (size_t i = 0; i < fake.num_asyncs; i++) {
        tendril_async_complete(hc, fake.asyncs[i], TENDRIL_ERR_NO_DEVICE);
    }
    fake.num_asyncs = 0;
}

static void fake_destroy(struct tendril_hc *hc) {
    hc->hcd = NULL;
}

static bool fake_irq(struct tendril_hc *hc) {
    (void)hc;
    return false;
}

static void finish_reset(struct tendril_hc *hc, size_t i) {
    struct fake_port *p = &fake.ports[i];
    if (!p->resetting || glue_now() < p->reset_end) {
        return;
    }
    p->resetting = false;
    p->change |= TENDRIL_PORT_STAT_C_RESET;
    if (p->model != NULL) {
        p->enabled = true;
        model_reset(p->model);
    }
    tendril_roothub_changed(hc, (uint8_t)(i + 1));
}

static bool control_in(const struct tendril_transfer *xfer) {
    return (xfer->setup.request_type & TENDRIL_DIR_IN) != 0;
}

// Asks the model for the transfer's outcome; false while it waits.
static bool run_xfer(struct tendril_hc *hc, struct tendril_transfer *xfer) {
    struct tendril_endpoint *ep = xfer->endpoint;
    struct model_device *model = model_of(ep->dev);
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
        st = model_control(model, &setup, xfer->buffer, length, &actual);
        in = control_in(xfer);
    } else if (ep->type == TENDRIL_ENDPOINT_XFER_ISOC) {
        for (size_t i = 0; i < xfer->num_iso_packets; i++) {
            xfer->iso_packets[i].status = TENDRIL_OK;
            xfer->iso_packets[i].actual = 0;
            if ((ep->address & 0x80) == 0) {
                xfer->iso_packets[i].actual = xfer->iso_packets[i].length;
            }
            actual += xfer->iso_packets[i].actual;
        }
        tendril_transfer_complete(hc, xfer, TENDRIL_OK, actual);
        return true;
    } else {
        st = model_transfer(model, ep->address, xfer->stream, xfer->buffer, xfer->length, &actual);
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
            fprintf(stderr, " %02x", ((const uint8_t *)xfer->buffer)[i]);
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
    tendril_transfer_complete(hc, xfer, st, actual);
    // As the controller drivers do, those queued behind a transfer that halted
    // its pipe are retired without having run.
    if (tendril_endpoint_halts(ep, st)) {
        for (struct fake_xfer *f = fake.xfers; f != NULL; f = f->next) {
            if (f->xfer != xfer && f->xfer->endpoint == ep && !f->cancelled) {
                f->cancelled = true;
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
        if (f->cancelled) {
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
    struct fake_port *p = &fake.ports[port - 1];
    st->status = TENDRIL_PORT_STAT_POWER;
    st->speed = TENDRIL_SPEED_FULL;
    if (p->model != NULL) {
        st->status |= TENDRIL_PORT_STAT_CONNECTION;
        st->speed = p->model->speed;
        if (p->model->speed == TENDRIL_SPEED_LOW) {
            st->status |= TENDRIL_PORT_STAT_LOW_SPEED;
        } else if (p->model->speed == TENDRIL_SPEED_HIGH) {
            st->status |= TENDRIL_PORT_STAT_HIGH_SPEED;
        }
    }
    if (p->enabled) {
        st->status |= TENDRIL_PORT_STAT_ENABLE;
    }
    if (p->suspended) {
        st->status |= TENDRIL_PORT_STAT_SUSPEND;
    }
    if (p->resetting) {
        st->status |= TENDRIL_PORT_STAT_RESET;
    }
    st->change = p->change;
    if (tracing) {
        fprintf(
            stderr, "fake_hc: port %u status %04x change %04x\n",
            port, st->status, st->change
        );
    }
}

static int fake_port_set_feature(struct tendril_hc *hc, uint8_t port, int feature) {
    struct fake_port *p = &fake.ports[port - 1];
    (void)hc;
    if (tracing) {
        fprintf(stderr, "fake_hc: port %u set %d\n", port, feature);
    }
    switch (PORT_FEATURE_SELECTOR(feature)) {
        case TENDRIL_PORT_FEAT_RESET: {
            p->resetting = true;
            p->enabled = false;
            p->reset_end = glue_now() + (uint64_t)10 * 1000000;
            return TENDRIL_OK;
        }
        case TENDRIL_PORT_FEAT_SUSPEND: {
            p->suspended = p->enabled;
            fake.failing |= fake.fail_on_suspend;
            return TENDRIL_OK;
        }
        default: {
            return TENDRIL_OK;
        }
    }
}

static int fake_port_clear_feature(struct tendril_hc *hc, uint8_t port, int feature) {
    struct fake_port *p = &fake.ports[port - 1];
    if (tracing) {
        fprintf(stderr, "fake_hc: port %u clear %d\n", port, feature);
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
        case TENDRIL_PORT_FEAT_C_CONNECTION:
        case TENDRIL_PORT_FEAT_C_ENABLE:
        case TENDRIL_PORT_FEAT_C_SUSPEND:
        case TENDRIL_PORT_FEAT_C_OVER_CURRENT:
        case TENDRIL_PORT_FEAT_C_RESET: {
            p->change &= (uint16_t)~(1 << (feature - TENDRIL_PORT_FEAT_C_CONNECTION));
            break;
        }
        default: {
            break;
        }
    }
    return TENDRIL_OK;
}

static int fake_device_op(
    struct tendril_hc *hc,
    struct tendril_device *dev,
    struct tendril_async *async
) {
    (void)hc;
    (void)dev;
    later(async, TENDRIL_OK);
    return TENDRIL_OK;
}

static int fake_configure(
    struct tendril_hc *hc,
    struct tendril_device *dev,
    struct tendril_endpoint **drop,
    size_t num_drop,
    struct tendril_endpoint **add,
    size_t num_add,
    struct tendril_async *async
) {
    (void)hc;
    (void)dev;
    for (size_t i = 0; i < num_drop; i++) {
        if (!list_empty(&drop[i]->transfers)) {
            fprintf(stderr, "fake_hc: an endpoint dropped with transfers queued\n");
            abort();
        }
        drop[i]->open = false;
        drop[i]->hcd = NULL;
    }
    for (size_t i = 0; i < num_add; i++) {
        add[i]->open = true;
        add[i]->hcd = &fake_device;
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
    later(async, TENDRIL_OK);
    return TENDRIL_OK;
}

static int fake_alloc_streams(
    struct tendril_hc *hc,
    struct tendril_endpoint **eps,
    size_t count,
    size_t streams,
    struct tendril_async *async
) {
    (void)hc;
    for (size_t i = 0; i < count; i++) {
        eps[i]->streams = streams;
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
    (void)dev;
    later(async, TENDRIL_OK);
}

void fake_hc_absent_silent(bool silent) {
    fake.absent_silent = silent;
}

void fake_hc_fail_on_suspend(bool fail) {
    fake.fail_on_suspend = fail;
}

bool fake_hc_wake(struct tendril_hc *hc, uint8_t port) {
    struct fake_port *p = &fake.ports[port - 1];
    if (!p->suspended || p->model == NULL || !p->model->remote_wakeup) {
        return false;
    }
    p->suspended = false;
    p->change |= TENDRIL_PORT_STAT_C_SUSPEND;
    tendril_roothub_changed(hc, port);
    return true;
}

static int fake_hc_suspend(struct tendril_hc *hc) {
    (void)hc;
    return TENDRIL_OK;
}

static int fake_hc_resume(struct tendril_hc *hc) {
    (void)hc;
    return TENDRIL_OK;
}

static int fake_submit(struct tendril_hc *hc, struct tendril_transfer *xfer) {
    (void)hc;
    if (!xfer->endpoint->open && xfer->endpoint->type != TENDRIL_ENDPOINT_XFER_CONTROL) {
        fprintf(stderr, "fake_hc: a transfer on an endpoint not open\n");
        abort();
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
    .device_init = fake_device_op,
    .ep0_update = fake_device_op,
    .hub_update = fake_device_op,
    .configure = fake_configure,
    .endpoint_reset = fake_endpoint_reset,
    .alloc_streams = fake_alloc_streams,
    .device_free = fake_device_free,
    .suspend = fake_hc_suspend,
    .resume = fake_hc_resume,
    .submit = fake_submit,
    .cancel = fake_cancel
};

struct tendril_hc *fake_hc_add(size_t num_ports) {
    memset(&fake, 0, sizeof(struct fake));
    tracing = getenv("TENDRIL_TEST_TRACE") != NULL;
    fake.num_ports = num_ports < FAKE_HC_PORTS ? num_ports : FAKE_HC_PORTS;
    struct tendril_hc_config config = { 0 };
    config.type = TENDRIL_HC_XHCI;
    config.ctx = &fake_device;
    struct tendril_hc *hc = NULL;
    if (tendril_hc_add(&config, &hc) != TENDRIL_OK) {
        return NULL;
    }
    return hc;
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

void fake_hc_plug(struct tendril_hc *hc, uint8_t port, struct model_device *model) {
    struct fake_port *p = &fake.ports[port - 1];
    tendril_glue_lock(hc->ctx);
    p->model = model;
    p->change |= TENDRIL_PORT_STAT_C_CONNECTION;
    if (model == NULL) {
        p->enabled = false;
        p->suspended = false;
        p->resetting = false;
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
