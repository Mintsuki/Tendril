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

// The EHCI driver given what neither the core nor the hardware should give it:
// DMA segments that do not follow on page by page, isochronous packets past
// what an iTD holds, an endpoint of a full-speed device with no TT, and port
// power read as off on ports whose power is not switched.

#include <stdalign.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <tendril/spec.h>
#include <tendril/tendril.h>
#include <host/check.h>
#include <host/emu_ehci.h>
#include <host/glue.h>
#include <host/model.h>

#include "../../src/core.h"

// The bus addresses the glue gives each case (see glue_iommu()).
#define IOMMU GLUE_IOMMU_MIXED

static struct emu_ehci emu;
static struct model_hub hub;
static struct emu_ehci_dev dev;
static alignas(4096) uint8_t pages[9][4096];

static bool async_seen;

static void async_fn(struct tendril_work *work) {
    (void)work;
    async_seen = true;
}

static bool async_finished(void *ctx) {
    (void)ctx;
    return async_seen;
}

// The test device on root port 1, or behind a high-speed hub there, with a
// bulk IN endpoint and an isochronous IN one.
static struct tendril_hc *start(int speed) {
    emu_ehci_init(&emu, 2);
    emu.ac64 = true;
    uint16_t bulk = speed == TENDRIL_SPEED_HIGH ? 512 : 64;
    uint16_t iso = speed == TENDRIL_SPEED_HIGH ? 0x1400 : 1023;
    emu_ehci_dev_init(&dev, speed);
    emu_ehci_dev_add(&dev, 0, 0, 0x81, TENDRIL_ENDPOINT_XFER_BULK, bulk, 0);
    emu_ehci_dev_add(&dev, 0, 0, 0x82, TENDRIL_ENDPOINT_XFER_ISOC, iso, 1);
    if (speed == TENDRIL_SPEED_HIGH) {
        emu_ehci_plug(&emu, 1, &dev.device);
    } else {
        model_hub_init(&hub, 4, TENDRIL_SPEED_HIGH);
        model_hub_plug(&hub, 1, &dev.device);
        emu_ehci_plug(&emu, 1, &hub.device);
    }
    struct tendril_hc *hc = emu_ehci_add(&emu, false, false, 0, NULL);
    CHECK(hc != NULL);
    if (hc != NULL) {
        CHECK(emu_ehci_settle(&emu, hc, 5000));
    }
    return hc;
}

static struct tendril_device *test_device(struct tendril_hc *hc) {
    struct tendril_device *d = tendril_hc_port_device(hc, 1);
    if (d != NULL && tendril_device_num_ports(d) != 0) {
        d = tendril_device_child(d, 1);
    }
    return d;
}

static struct tendril_endpoint *endpoint(struct tendril_hc *hc, uint8_t address) {
    struct tendril_device *d = test_device(hc);
    struct tendril_interface *intf = d != NULL ? tendril_device_find_interface(d, 0) : NULL;
    for (size_t e = 0; intf != NULL && e < tendril_interface_num_endpoints(intf); e++) {
        struct tendril_endpoint *ep = tendril_interface_endpoint(intf, e);
        if (tendril_endpoint_address(ep) == address) {
            return ep;
        }
    }
    return NULL;
}

static void finish(struct tendril_hc *hc) {
    if (hc == NULL) {
        return;
    }
    CHECK(emu.violations == 0);
    emu_ehci_remove(&emu, hc);
}

static uint64_t bus(const void *p) {
    return (uint64_t)(uintptr_t)p;
}

// Hands the driver a transfer over `segments`, as no core maps one.
static int submit_over(
    struct tendril_hc *hc,
    struct tendril_transfer *x,
    struct tendril_dma_segment *segments,
    size_t count
) {
    x->internal.segments = segments;
    x->internal.num_segments = count;
    hc_lock(hc);
    int st = hc->ops->submit(hc, x);
    hc_unlock(hc);
    return st;
}

// Segments that a qTD's pages cannot take: one empty, then one starting within
// its page, which holds less than the transfer's rest. The driver asks for a
// bounce buffer, and the endpoint works on.
static void odd_segments(void) {
    struct tendril_hc *hc = start(TENDRIL_SPEED_HIGH);
    struct tendril_endpoint *ep = hc != NULL ? endpoint(hc, 0x81) : NULL;
    if (ep != NULL) {
        struct tendril_dma_segment segments[] = {
            { bus(pages[0]), 512 }, { bus(pages[1]), 0 }, { bus(pages[2] + 8), 100 }
        };
        struct tendril_transfer x;
        tendril_transfer_init(&x, ep);
        x.buffer = pages[0];
        x.length = 1024;
        CHECK(submit_over(hc, &x, segments, 3) == TENDRIL_ERR_BOUNCE);
        tendril_transfer_init(&x, ep);
        x.buffer = pages[3];
        x.length = 512;
        CHECK(tendril_transfer_run(&x) == TENDRIL_OK && x.actual == 512);
    }
    finish(hc);
}

static struct tendril_iso_packet packets[8];

static int iso_over(
    struct tendril_hc *hc,
    struct tendril_endpoint *ep,
    size_t count,
    size_t length,
    struct tendril_dma_segment *segments,
    size_t num_segments
) {
    struct tendril_transfer x;
    tendril_transfer_init(&x, ep);
    x.buffer = pages[0];
    x.length = count * length;
    x.num_iso_packets = count;
    x.iso_packets = packets;
    x.flags = TENDRIL_XFER_ISO_ASAP;
    for (size_t i = 0; i < count; i++) {
        packets[i].length = length;
    }
    return submit_over(hc, &x, segments, num_segments);
}

// An iTD's packets past its seven pages, as packets of more than three times
// 1024 bytes take, and a packet past its segments, or going on into one that
// starts within its page.
static void odd_itds(void) {
    struct tendril_hc *hc = start(TENDRIL_SPEED_HIGH);
    struct tendril_endpoint *ep = hc != NULL ? endpoint(hc, 0x82) : NULL;
    if (ep != NULL) {
        struct tendril_dma_segment whole = { bus(pages[0]), 8 * 4096 };
        CHECK(iso_over(hc, ep, 8, 4096, &whole, 1) == TENDRIL_ERR_BOUNCE);
        struct tendril_dma_segment cut[] = { { bus(pages[0]), 50 }, { bus(pages[1] + 8), 50 } };
        CHECK(iso_over(hc, ep, 1, 100, cut, 1) == TENDRIL_ERR_BOUNCE);
        CHECK(iso_over(hc, ep, 1, 100, cut, 2) == TENDRIL_ERR_BOUNCE);
    }
    finish(hc);
}

// An siTD's packet going on into a segment that starts within its page, or
// into one too short to hold its rest.
static void odd_sitds(void) {
    struct tendril_hc *hc = start(TENDRIL_SPEED_FULL);
    struct tendril_endpoint *ep = hc != NULL ? endpoint(hc, 0x82) : NULL;
    if (ep != NULL) {
        struct tendril_dma_segment within[] = {
            { bus(pages[0] + 4046), 50 }, { bus(pages[1] + 8), 50 }
        };
        CHECK(iso_over(hc, ep, 1, 100, within, 2) == TENDRIL_ERR_BOUNCE);
        struct tendril_dma_segment short_rest[] = {
            { bus(pages[0] + 4046), 50 }, { bus(pages[1]), 20 }
        };
        CHECK(iso_over(hc, ep, 1, 100, short_rest, 2) == TENDRIL_ERR_BOUNCE);
    }
    finish(hc);
}

// Endpoints that the core does not make, handed to the driver directly.
static struct tendril_endpoint fakes[4];

static void fake(size_t i, struct tendril_device *d, uint8_t address, int type, uint16_t mps) {
    struct tendril_endpoint *ep = &fakes[i];
    memset(ep, 0, sizeof(struct tendril_endpoint));
    ep->dev = d;
    ep->address = address;
    ep->type = type;
    ep->max_packet = mps;
    ep->max_esit_payload = mps;
    ep->interval = 8;
    list_init(&ep->transfers);
}

// The driver's configure() of what `add` lists, or drops; the status it
// completes with.
static int configure(
    struct tendril_hc *hc,
    struct tendril_device *d,
    struct tendril_endpoint **list,
    size_t count,
    bool drop
) {
    struct tendril_async async;
    tendril_async_init(&async, async_fn);
    async_seen = false;
    hc_lock(hc);
    int st = drop
           ? hc->ops->configure(hc, d, list, count, NULL, 0, &async)
           : hc->ops->configure(hc, d, NULL, 0, list, count, &async);
    hc_unlock(hc);
    if (st != TENDRIL_OK || !emu_ehci_run_until(&emu, hc, async_finished, NULL, 100)) {
        return -1;
    }
    return async.status;
}

// Full-speed endpoints with no TT to reach them by, or a TT whose hub is not
// set up: the interrupt ones are scheduled by the bus alone, and the
// isochronous one is refused, the others closing again.
static void without_tt(void) {
    struct tendril_hc *hc = start(TENDRIL_SPEED_HIGH);
    struct tendril_device *d = hc != NULL ? test_device(hc) : NULL;
    if (d != NULL) {
        static struct tendril_device hubless;
        static struct tendril_device lone[2];
        memset(&hubless, 0, sizeof(struct tendril_device));
        memset(lone, 0, sizeof(lone));
        hubless.speed = TENDRIL_SPEED_HIGH;
        lone[0].speed = TENDRIL_SPEED_FULL;
        lone[1].speed = TENDRIL_SPEED_FULL;
        lone[1].tt_hub = &hubless;
        fake(0, d, 0x83, TENDRIL_ENDPOINT_XFER_BULK, 512);
        fake(1, &lone[0], 0x84, TENDRIL_ENDPOINT_XFER_INT, 8);
        fake(2, &lone[1], 0x85, TENDRIL_ENDPOINT_XFER_INT, 8);
        fake(3, &lone[0], 0x86, TENDRIL_ENDPOINT_XFER_ISOC, 1023);
        struct tendril_endpoint *add[] = { &fakes[0], &fakes[1], &fakes[2], &fakes[3] };
        CHECK(configure(hc, d, add, 4, false) == TENDRIL_ERR_UNSUPPORTED);
        for (size_t i = 0; i < 4; i++) {
            CHECK(fakes[i].hcd == NULL);
        }
    }
    finish(hc);
}

// An isochronous endpoint whose multiplier is 0, as the core never leaves one:
// its iTDs take 1.
static void itd_no_mult(void) {
    struct tendril_hc *hc = start(TENDRIL_SPEED_HIGH);
    struct tendril_device *d = hc != NULL ? test_device(hc) : NULL;
    if (d != NULL) {
        fake(0, d, 0x8e, TENDRIL_ENDPOINT_XFER_ISOC, 64);
        fakes[0].interval = 1;
        struct tendril_endpoint *list[] = { &fakes[0] };
        CHECK(configure(hc, d, list, 1, false) == TENDRIL_OK);
        struct tendril_transfer x;
        tendril_transfer_init(&x, &fakes[0]);
        x.buffer = pages[0];
        x.length = 64;
        x.num_iso_packets = 1;
        x.iso_packets = packets;
        x.flags = TENDRIL_XFER_ISO_ASAP;
        packets[0].length = 64;
        struct tendril_dma_segment segment = { bus(pages[0]), 64 };
        CHECK(submit_over(hc, &x, &segment, 1) == TENDRIL_OK);
        hc_lock(hc);
        hc->ops->cancel(hc, &x);
        hc_unlock(hc);
        emu_ehci_run(&emu, hc, 20);
        CHECK(configure(hc, d, list, 1, true) == TENDRIL_OK);
    }
    finish(hc);
}

// An isochronous submission to a full-speed device whose descriptor array
// cannot be allocated fails, leaving nothing behind.
static void sitds_no_memory(void) {
    struct tendril_hc *hc = start(TENDRIL_SPEED_FULL);
    struct tendril_endpoint *ep = hc != NULL ? endpoint(hc, 0x82) : NULL;
    if (ep != NULL) {
        struct tendril_transfer x;
        tendril_transfer_init(&x, ep);
        x.buffer = pages[0];
        x.length = 4 * 100;
        x.num_iso_packets = 4;
        x.iso_packets = packets;
        x.flags = TENDRIL_XFER_ISO_ASAP;
        for (size_t i = 0; i < 4; i++) {
            packets[i].length = 100;
        }
        // The transfer's state, then its descriptor array.
        glue_fail_alloc(2);
        CHECK(tendril_transfer_submit(&x) == TENDRIL_ERR_NO_MEMORY);
        glue_fail_alloc(0);
    }
    finish(hc);
}

// Ports whose power is not switched, whose PP reads as 0 against EHCI 1.0,
// 2.3.9: they are powered all the same.
static uint32_t power_off(
    struct emu_ehci *e,
    bool pci,
    uint32_t offset,
    size_t size,
    uint32_t value
) {
    (void)size;
    if (!pci && offset >= e->cap_length + (uint32_t)0x44) {
        return value & ~EMU_EHCI_PP;
    }
    return value;
}

static void fixed_power_off(void) {
    emu_ehci_init(&emu, 2);
    emu.ppc = false;
    emu.read_hook = power_off;
    emu_ehci_dev_init(&dev, TENDRIL_SPEED_HIGH);
    emu_ehci_plug(&emu, 1, &dev.device);
    struct tendril_hc *hc = emu_ehci_add(&emu, false, false, 0, NULL);
    CHECK(hc != NULL);
    if (hc != NULL) {
        CHECK(emu_ehci_settle(&emu, hc, 5000));
        CHECK(tendril_hc_port_device(hc, 1) != NULL);
        finish(hc);
    }
}

static const struct check_case cases[] = {
    { "odd_segments", odd_segments },
    { "odd_itds", odd_itds },
    { "odd_sitds", odd_sitds },
    { "without_tt", without_tt },
    { "itd_no_mult", itd_no_mult },
    { "sitds_no_memory", sitds_no_memory },
    { "fixed_power_off", fixed_power_off }
};

int main(int argc, char **argv) {
    size_t count = sizeof(cases) / sizeof(struct check_case);
    return check_main_iommu(argc, argv, cases, count, IOMMU);
}
