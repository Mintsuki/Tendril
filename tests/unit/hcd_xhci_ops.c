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

// The xHCI driver's operations called directly, for what the core never asks
// of them: root port features it has no use for, changes to a device's
// contexts it never makes while another is under way, and endpoints the driver
// does not know.

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <tendril/spec.h>
#include <tendril/tendril.h>
#include <host/check.h>
#include <host/emu_xhci.h>
#include <host/glue.h>
#include <host/model.h>
#include <host/model_loop.h>

#include "../../src/core.h"

// The bus addresses the glue gives each case (see glue_iommu()).
#define IOMMU GLUE_IOMMU_MIXED

#define MS ((uint64_t)1000000)

// An operation of the driver's, which completes through its async.
struct waiter {
    struct tendril_async async;
    bool done;
};

static struct emu_xhci emu;
static struct tendril_hc *hc;
static struct model_loop loop;

static void waiter_work(struct tendril_work *work) {
    struct waiter *w = CONTAINER_OF(work, struct waiter, async.work);
    w->done = true;
}

static void waiter_init(struct waiter *w) {
    tendril_async_init(&w->async, waiter_work);
    w->done = false;
}

static bool xfer_done(void *ctx) {
    return tendril_transfer_done(ctx);
}

static bool waited(void *ctx) {
    const struct waiter *w = ctx;
    return w->done;
}

// The status of an operation started with `st`.
static int wait_for(struct waiter *w, int st) {
    if (st != TENDRIL_OK) {
        return st;
    }
    if (!emu_xhci_run_until(&emu, waited, w, 5000)) {
        return -1;
    }
    return w->async.status;
}

static struct tendril_device *start(void) {
    emu_xhci_init(&emu, 2, 2);
    if (emu_xhci_add(&emu, &hc) != TENDRIL_OK) {
        CHECK(false);
        return NULL;
    }
    model_loop_init(&loop, TENDRIL_SPEED_HIGH);
    emu_xhci_plug(&emu, 1, &loop.device);
    CHECK(emu_xhci_settle(&emu, 5000));
    struct tendril_device *dev = tendril_hc_port_device(hc, 1);
    CHECK(dev != NULL);
    return dev;
}

static void done(void) {
    if (hc != NULL) {
        tendril_hc_remove(hc);
        hc = NULL;
    }
    CHECK(emu.errors == 0);
    emu_xhci_fini(&emu);
}

static struct tendril_interface *alt1(struct tendril_device *dev) {
    struct tendril_interface *intf = tendril_device_find_interface(dev, 0);
    struct waiter w;
    waiter_init(&w);
    bool set = false;
    if (intf != NULL) {
        int st = tendril_interface_set_alt(intf, 1, NULL, NULL);
        set = st == TENDRIL_OK;
        emu_xhci_run(&emu, 50);
    }
    CHECK(set);
    return set ? intf : NULL;
}

// Root port features the core never sets or clears: link states other than U0,
// U3, Rx.Detect, and SS.Disabled, the indicator, and the power, which the core
// sees go and gives back.
static void port_features(void) {
    struct tendril_device *dev = start();
    if (dev != NULL) {
        hc_lock(hc);
        int recovery = PORT_FEATURE(TENDRIL_PORT_FEAT_LINK_STATE, TENDRIL_SS_LINK_RECOVERY);
        CHECK(hc->ops->port_set_feature(hc, 3, recovery) == TENDRIL_ERR_UNSUPPORTED);
        int indicator = TENDRIL_PORT_FEAT_INDICATOR;
        CHECK(hc->ops->port_set_feature(hc, 1, indicator) == TENDRIL_ERR_UNSUPPORTED);
        CHECK(hc->ops->port_clear_feature(hc, 1, indicator) == TENDRIL_ERR_UNSUPPORTED);
        CHECK(hc->ops->port_clear_feature(hc, 1, TENDRIL_PORT_FEAT_POWER) == TENDRIL_OK);
        hc_unlock(hc);
        emu_xhci_run(&emu, 100);
        CHECK(emu_xhci_settle(&emu, 5000) && tendril_hc_port_device(hc, 1) != NULL);
    }
    done();
}

// Addressing, endpoint 0, and hub changes asked for while a change to the
// contexts is under way wait for it.
static void contexts_wait(void) {
    struct tendril_device *dev = start();
    struct tendril_interface *intf = dev == NULL ? NULL : alt1(dev);
    if (intf != NULL) {
        struct tendril_endpoint *out = tendril_interface_find_endpoint(
            intf, TENDRIL_ENDPOINT_XFER_BULK, TENDRIL_DIR_OUT
        );
        emu_xhci_cmd_fail(&emu, EMU_XHCI_CONFIGURE_ENDPOINT, 0, EMU_XHCI_RUN)->delay = 20 * MS;
        CHECK(tendril_endpoint_clear_halt(out, NULL, NULL) == TENDRIL_OK);
        emu_xhci_run(&emu, 5);
        struct waiter address;
        struct waiter ep0;
        struct waiter hub;
        waiter_init(&address);
        waiter_init(&ep0);
        waiter_init(&hub);
        hc_lock(hc);
        // Each waiting needs memory, which may not be there.
        for (size_t i = 0; i < 3; i++) {
            glue_fail_alloc(1);
            struct tendril_async *async = &address.async;
            int st;
            if (i == 0) {
                st = hc->ops->device_address(hc, dev, async);
            } else if (i == 1) {
                st = hc->ops->ep0_update(hc, dev, async);
            } else {
                st = hc->ops->hub_update(hc, dev, async);
            }
            CHECK(st == TENDRIL_ERR_NO_MEMORY);
        }
        int sa = hc->ops->device_address(hc, dev, &address.async);
        int se = hc->ops->ep0_update(hc, dev, &ep0.async);
        int sh = hc->ops->hub_update(hc, dev, &hub.async);
        hc_unlock(hc);
        // An addressed slot takes no Address Device.
        CHECK(wait_for(&address, sa) == TENDRIL_ERR_CONTROLLER);
        CHECK(wait_for(&ep0, se) == TENDRIL_OK && wait_for(&hub, sh) == TENDRIL_OK);
    }
    done();
}

// A second reset of an endpoint's sequence while the first waits for the halt
// recovery.
static void reset_twice(void) {
    struct tendril_device *dev = start();
    struct tendril_interface *intf = dev == NULL ? NULL : alt1(dev);
    if (intf != NULL) {
        struct tendril_endpoint *in = tendril_interface_find_endpoint(
            intf, TENDRIL_ENDPOINT_XFER_BULK, TENDRIL_DIR_IN
        );
        loop.device.halted |= model_halt_bit(0x81);
        emu_xhci_cmd_fail(&emu, EMU_XHCI_SET_TR_DEQUEUE, 0, EMU_XHCI_RUN)->delay = 50 * MS;
        uint8_t buf[64];
        struct tendril_transfer xfer;
        tendril_transfer_init(&xfer, in);
        xfer.buffer = buf;
        xfer.length = sizeof(buf);
        CHECK(tendril_transfer_submit(&xfer) == TENDRIL_OK);
        emu_xhci_run(&emu, 10);
        struct waiter first;
        struct waiter second;
        waiter_init(&first);
        waiter_init(&second);
        hc_lock(hc);
        int s1 = hc->ops->endpoint_reset(hc, in, &first.async);
        int s2 = hc->ops->endpoint_reset(hc, in, &second.async);
        hc_unlock(hc);
        CHECK(s2 == TENDRIL_ERR_BUSY && wait_for(&first, s1) == TENDRIL_OK);
        CHECK(tendril_transfer_done(&xfer));
    }
    done();
}

// Endpoints the driver has no state for: a transfer, a cancellation, and a
// drop.
static void unknown_endpoints(void) {
    struct tendril_device *dev = start();
    struct tendril_interface *intf = dev == NULL ? NULL : alt1(dev);
    if (intf != NULL) {
        struct tendril_endpoint unknown = *tendril_interface_endpoint(intf, 0);
        unknown.hcd = NULL;
        struct tendril_transfer xfer;
        tendril_transfer_init(&xfer, &unknown);
        struct tendril_endpoint *drop[1] = { &unknown };
        struct waiter w;
        waiter_init(&w);
        hc_lock(hc);
        CHECK(hc->ops->submit(hc, &xfer) == TENDRIL_ERR_INVALID);
        hc->ops->cancel(hc, &xfer);
        int st = hc->ops->configure(hc, dev, drop, 1, NULL, 0, &w.async);
        hc_unlock(hc);
        CHECK(wait_for(&w, st) == TENDRIL_OK);
    }
    done();
}

// The controller's Reset Device with endpoints still configured, which the
// core drops first: the driver lets them go.
static void reset_configured(void) {
    struct tendril_device *dev = start();
    struct tendril_interface *intf = dev == NULL ? NULL : alt1(dev);
    if (intf != NULL) {
        struct waiter w;
        waiter_init(&w);
        hc_lock(hc);
        int st = hc->ops->device_reset(hc, dev, &w.async);
        hc_unlock(hc);
        CHECK(wait_for(&w, st) == TENDRIL_OK);
        CHECK(!tendril_interface_endpoint(intf, 0)->open);
    }
    done();
}

// Resets of the sequence of endpoints the driver leaves alone: endpoint 0, and
// one with a transfer queued.
static void resets_left_alone(void) {
    struct tendril_device *dev = start();
    struct tendril_interface *intf = dev == NULL ? NULL : alt1(dev);
    if (intf != NULL) {
        struct tendril_endpoint *in = tendril_interface_find_endpoint(
            intf, TENDRIL_ENDPOINT_XFER_BULK, TENDRIL_DIR_IN
        );
        uint8_t buf[64];
        static struct tendril_transfer xfer;
        tendril_transfer_init(&xfer, in);
        xfer.buffer = buf;
        xfer.length = sizeof(buf);
        CHECK(tendril_transfer_submit(&xfer) == TENDRIL_OK);
        emu_xhci_run(&emu, 5);
        struct waiter w[2];
        waiter_init(&w[0]);
        waiter_init(&w[1]);
        hc_lock(hc);
        int s0 = hc->ops->endpoint_reset(hc, &dev->ep0, &w[0].async);
        int s1 = hc->ops->endpoint_reset(hc, in, &w[1].async);
        hc_unlock(hc);
        CHECK(wait_for(&w[0], s0) == TENDRIL_OK && wait_for(&w[1], s1) == TENDRIL_OK);
        tendril_transfer_cancel(&xfer);
        CHECK(emu_xhci_run_until(&emu, xfer_done, &xfer, 1000));
    }
    done();
}

// Streams for an endpoint the driver does not know, at once and after waiting
// for another change.
static void streams_unknown(void) {
    const struct emu_xhci_dev_ep eps[] = {
        { 0x81, TENDRIL_ENDPOINT_XFER_BULK, 1024, 0, 0, 4, 0, 0, 0, 0, 0 },
        { 0x02, TENDRIL_ENDPOINT_XFER_BULK, 1024, 0, 0, 4, 0, 0, 0, 0, 0 }
    };
    static struct emu_xhci_dev model;
    emu_xhci_init(&emu, 2, 2);
    if (emu_xhci_add(&emu, &hc) == TENDRIL_OK) {
        emu_xhci_dev_init(&model, TENDRIL_SPEED_SUPER, eps, 2);
        emu_xhci_plug(&emu, 3, &model.device);
        emu_xhci_run(&emu, 20);
        CHECK(emu_xhci_settle(&emu, 5000));
        struct tendril_device *dev = tendril_hc_port_device(hc, 3);
        struct tendril_interface *intf = dev == NULL
                                       ? NULL
                                       : tendril_device_find_interface(dev, 0);
        if (intf != NULL) {
            struct tendril_endpoint unknown = *tendril_interface_endpoint(intf, 0);
            unknown.hcd = NULL;
            struct tendril_endpoint *eps_unknown[1] = { &unknown };
            struct waiter w[2];
            waiter_init(&w[0]);
            waiter_init(&w[1]);
            hc_lock(hc);
            CHECK(hc->ops->alloc_streams(hc, eps_unknown, 1, 4, &w[0].async) == TENDRIL_ERR_BUSY);
            hc_unlock(hc);
            emu_xhci_cmd_fail(&emu, EMU_XHCI_CONFIGURE_ENDPOINT, 0, EMU_XHCI_RUN)->delay = 20 * MS;
            struct tendril_endpoint *other = tendril_interface_endpoint(intf, 1);
            CHECK(tendril_endpoint_clear_halt(other, NULL, NULL) == TENDRIL_OK);
            emu_xhci_run(&emu, 5);
            // More endpoints than a device has, which no waiting change holds.
            struct tendril_endpoint *many[63];
            for (size_t i = 0; i < 63; i++) {
                many[i] = &unknown;
            }
            hc_lock(hc);
            CHECK(hc->ops->alloc_streams(hc, many, 63, 4, &w[1].async) == TENDRIL_ERR_INVALID);
            int st = hc->ops->alloc_streams(hc, eps_unknown, 1, 4, &w[1].async);
            hc_unlock(hc);
            CHECK(wait_for(&w[1], st) == TENDRIL_ERR_BUSY && unknown.streams == 0);
        }
    } else {
        CHECK(false);
    }
    done();
}

// A resume asked for again while the first one's signalling runs.
static void resume_twice(void) {
    struct tendril_device *dev = start();
    if (dev != NULL) {
        CHECK(tendril_device_suspend(dev, false, NULL, NULL) == TENDRIL_OK);
        emu_xhci_run(&emu, 100);
        CHECK(tendril_device_suspended(dev));
        // The port stays in U3 while the first resume's signalling runs.
        emu.ports[0].no_resume = true;
        hc_lock(hc);
        int suspend = TENDRIL_PORT_FEAT_SUSPEND;
        CHECK(hc->ops->port_clear_feature(hc, 1, suspend) == TENDRIL_OK);
        CHECK(hc->ops->port_clear_feature(hc, 1, suspend) == TENDRIL_OK);
        hc_unlock(hc);
        emu_xhci_run(&emu, 50);
        emu.ports[0].no_resume = false;
        // The core's resume finds the port's own still ending, and gives up on
        // the device, which comes back enumerated anew.
        CHECK(tendril_device_resume(dev, NULL, NULL) == TENDRIL_OK);
        emu_xhci_run(&emu, 1000);
        CHECK(emu_xhci_settle(&emu, 5000) && tendril_hc_port_device(hc, 1) != NULL);
    }
    done();
}

// Endpoints prepared for a suspend while one stops for a cancellation, one
// recovers from a halt, and one is stopped, and a device the driver has no
// state for. The suspend's own Stop Endpoint goes between the halt's Reset
// Endpoint, made to take a while, and its Set TR Dequeue Pointer.
static void suspend_busy_endpoints(void) {
    struct tendril_device *dev = start();
    struct tendril_interface *intf = dev == NULL ? NULL : alt1(dev);
    if (intf != NULL) {
        struct tendril_endpoint *in = tendril_interface_find_endpoint(
            intf, TENDRIL_ENDPOINT_XFER_BULK, TENDRIL_DIR_IN
        );
        struct tendril_endpoint *out = tendril_interface_find_endpoint(
            intf, TENDRIL_ENDPOINT_XFER_BULK, TENDRIL_DIR_OUT
        );
        struct tendril_endpoint *irq_in = tendril_interface_find_endpoint(
            intf, TENDRIL_ENDPOINT_XFER_INT, TENDRIL_DIR_IN
        );
        static uint8_t buf[64];
        static struct tendril_transfer xfers[3];
        struct tendril_endpoint *eps[3] = { out, in, irq_in };
        for (size_t i = 0; i < 3; i++) {
            tendril_transfer_init(&xfers[i], eps[i]);
            xfers[i].buffer = buf;
            xfers[i].length = 8;
        }
        // OUT left stopped by a cancellation.
        emu_xhci_xfer_fail(&emu, &loop.device, 0x02, 0, EMU_XHCI_HANG, false);
        CHECK(tendril_transfer_submit(&xfers[0]) == TENDRIL_OK);
        emu_xhci_run(&emu, 5);
        tendril_transfer_cancel(&xfers[0]);
        CHECK(emu_xhci_run_until(&emu, xfer_done, &xfers[0], 1000));
        // IN halted, its recovery under way, and the interrupt endpoint's
        // transfer waiting.
        loop.device.halted |= model_halt_bit(0x81);
        emu_xhci_cmd_fail(&emu, EMU_XHCI_RESET_ENDPOINT, 0, EMU_XHCI_RUN)->delay = 20 * MS;
        CHECK(tendril_transfer_submit(&xfers[1]) == TENDRIL_OK);
        CHECK(tendril_transfer_submit(&xfers[2]) == TENDRIL_OK);
        emu_xhci_run(&emu, 5);
        struct waiter w[2];
        waiter_init(&w[0]);
        waiter_init(&w[1]);
        struct tendril_device unknown = *dev;
        unknown.hcd = NULL;
        hc_lock(hc);
        int st = hc->ops->device_suspend(hc, dev, &w[0].async);
        int su = hc->ops->device_suspend(hc, &unknown, &w[1].async);
        hc_unlock(hc);
        tendril_transfer_cancel(&xfers[2]);
        CHECK(wait_for(&w[0], st) == TENDRIL_OK && wait_for(&w[1], su) == TENDRIL_OK);
        CHECK(emu_xhci_run_until(&emu, xfer_done, &xfers[1], 1000));
        CHECK(emu_xhci_run_until(&emu, xfer_done, &xfers[2], 1000));
    }
    done();
}

// An operation asked of a controller taken for dead queues no command.
static void dead_operation(void) {
    struct tendril_device *dev = start();
    if (dev != NULL) {
        struct waiter w;
        waiter_init(&w);
        hc_lock(hc);
        hc->dead = true;
        CHECK(hc->ops->device_reset(hc, dev, &w.async) == TENDRIL_ERR_NO_DEVICE);
        hc->dead = false;
        hc_unlock(hc);
        emu_xhci_run(&emu, 10);
        CHECK(!w.done && emu.commands[EMU_XHCI_RESET_DEVICE] == 0);
    }
    done();
}

// A transfer whose buffer's segments hold less than its data, as the core
// never maps one: control, bulk, and isochronous.
static void short_segments(void) {
    const struct emu_xhci_dev_ep eps[] = {
        { 0x02, TENDRIL_ENDPOINT_XFER_BULK, 512, 0, 0, 0, 0, 0, 0, 0, 0 },
        { 0x04, TENDRIL_ENDPOINT_XFER_ISOC, 512, 1, 0, 0, 0, 0, 0, 0, 0 }
    };
    static struct emu_xhci_dev model;
    emu_xhci_init(&emu, 2, 2);
    if (emu_xhci_add(&emu, &hc) == TENDRIL_OK) {
        emu_xhci_dev_init(&model, TENDRIL_SPEED_HIGH, eps, 2);
        emu_xhci_plug(&emu, 1, &model.device);
        CHECK(emu_xhci_settle(&emu, 5000));
        struct tendril_device *dev = tendril_hc_port_device(hc, 1);
        struct tendril_interface *intf = dev == NULL
                                       ? NULL
                                       : tendril_device_find_interface(dev, 0);
        if (intf != NULL) {
            static uint8_t buf[64];
            struct tendril_iso_packet packet = { 64, 0, 0 };
            struct tendril_endpoint *ends[] = {
                &dev->ep0, tendril_interface_endpoint(intf, 0),
                tendril_interface_endpoint(intf, 1)
            };
            for (size_t i = 0; i < 3; i++) {
                struct tendril_transfer xfer;
                tendril_transfer_init(&xfer, ends[i]);
                xfer.buffer = buf;
                xfer.length = sizeof(buf);
                xfer.setup.request_type = TENDRIL_DIR_OUT | TENDRIL_TYPE_VENDOR;
                xfer.setup.length = tendril_le16(sizeof(buf));
                xfer.num_iso_packets = 1;
                xfer.iso_packets = &packet;
                xfer.internal.segments = &xfer.internal.segment;
                xfer.internal.segment.addr = (uintptr_t)buf;
                xfer.internal.segment.len = sizeof(buf) / 2;
                xfer.internal.num_segments = 1;
                hc_lock(hc);
                CHECK(hc->ops->submit(hc, &xfer) == TENDRIL_ERR_INVALID);
                hc_unlock(hc);
            }
        }
    } else {
        CHECK(false);
    }
    done();
}

static const struct check_case cases[] = {
    { "port_features", port_features },
    { "contexts_wait", contexts_wait },
    { "reset_twice", reset_twice },
    { "unknown_endpoints", unknown_endpoints },
    { "reset_configured", reset_configured },
    { "resets_left_alone", resets_left_alone },
    { "streams_unknown", streams_unknown },
    { "resume_twice", resume_twice },
    { "suspend_busy_endpoints", suspend_busy_endpoints },
    { "dead_operation", dead_operation },
    { "short_segments", short_segments }
};

int main(int argc, char **argv) {
    size_t count = sizeof(cases) / sizeof(struct check_case);
    return check_main_iommu(argc, argv, cases, count, IOMMU);
}
