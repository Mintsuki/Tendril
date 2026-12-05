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

// The EHCI driver's split transactions over an emulated controller: full- and
// low-speed devices behind a high-speed hub's transaction translators, single
// and multiple, and behind a full-speed hub.

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <tendril/spec.h>
#include <tendril/tendril.h>
#include <host/check.h>
#include <host/emu_ehci.h>
#include <host/glue.h>
#include <host/model.h>

// The bus addresses the glue gives each case (see glue_iommu()).
#define IOMMU GLUE_IOMMU_MIXED

#define VENDOR (TENDRIL_TYPE_VENDOR | TENDRIL_RECIP_DEVICE)
#define VENDOR_IN (TENDRIL_DIR_IN | VENDOR)

static struct emu_ehci emu;
static struct model_hub hub;
static struct model_hub hub2;
static struct emu_ehci_dev devs[4];
static uint8_t buf[8192];

struct op {
    bool done;
    int status;
};

static void op_done(void *ctx, int status) {
    struct op *op = ctx;
    op->done = true;
    op->status = status;
}

static bool op_finished(void *ctx) {
    return ((const struct op *)ctx)->done;
}

static int finish_op(struct tendril_hc *hc, struct op *op, int st) {
    if (st != TENDRIL_OK) {
        return st;
    }
    if (!emu_ehci_run_until(&emu, hc, op_finished, op, 5000)) {
        return -1;
    }
    return op->status;
}

static bool xfer_finished(void *ctx) {
    return tendril_transfer_done(ctx);
}

static int run(
    struct tendril_hc *hc,
    struct tendril_endpoint *ep,
    size_t length,
    size_t *actual
) {
    struct tendril_transfer xfer;
    tendril_transfer_init(&xfer, ep);
    xfer.buffer = buf;
    xfer.length = length;
    xfer.timeout_ms = 2000;
    int st = tendril_transfer_submit(&xfer);
    if (st != TENDRIL_OK) {
        return st;
    }
    CHECK(emu_ehci_run_until(&emu, hc, xfer_finished, &xfer, 3000));
    *actual = xfer.actual;
    return xfer.status;
}

// The device behind hub port `port` of the hub on root port 1, or behind port
// `port2` of the hub behind that where `port2` is not 0.
static struct tendril_device *child(struct tendril_hc *hc, uint8_t port, uint8_t port2) {
    struct tendril_device *h = tendril_hc_port_device(hc, 1);
    struct tendril_device *d = h != NULL ? tendril_device_child(h, port) : NULL;
    if (d != NULL && port2 != 0) {
        d = tendril_device_child(d, port2);
    }
    return d;
}

static struct tendril_endpoint *endpoint(struct tendril_device *d, uint8_t address) {
    for (size_t i = 0; d != NULL && i < tendril_device_num_interfaces(d); i++) {
        struct tendril_interface *intf = tendril_device_interface(d, i);
        for (size_t e = 0; e < tendril_interface_num_endpoints(intf); e++) {
            struct tendril_endpoint *ep = tendril_interface_endpoint(intf, e);
            if (tendril_endpoint_address(ep) == address) {
                return ep;
            }
        }
    }
    return NULL;
}

// A full-speed device with bulk IN and OUT and interrupt IN and OUT, or a
// low-speed one with interrupt IN alone.
static void device(struct emu_ehci_dev *d, int speed) {
    emu_ehci_dev_init(d, speed);
    if (speed == TENDRIL_SPEED_LOW) {
        emu_ehci_dev_add(d, 0, 0, 0x81, TENDRIL_ENDPOINT_XFER_INT, 8, 10);
        return;
    }
    emu_ehci_dev_add(d, 0, 0, 0x81, TENDRIL_ENDPOINT_XFER_BULK, 64, 0);
    emu_ehci_dev_add(d, 0, 0, 0x02, TENDRIL_ENDPOINT_XFER_BULK, 64, 0);
    emu_ehci_dev_add(d, 0, 0, 0x83, TENDRIL_ENDPOINT_XFER_INT, 64, 1);
    emu_ehci_dev_add(d, 0, 0, 0x04, TENDRIL_ENDPOINT_XFER_INT, 32, 2);
}

static struct tendril_hc *start(void) {
    // Self-powered alone, so that a hub may sit behind it.
    hub.config[7] = 0xc0;
    emu_ehci_plug(&emu, 1, &hub.device);
    struct tendril_hc *hc = emu_ehci_add(&emu, false, false, 0, NULL);
    CHECK(hc != NULL);
    if (hc != NULL) {
        CHECK(emu_ehci_settle(&emu, hc, 10000));
    }
    return hc;
}

static void finish(struct tendril_hc *hc) {
    if (hc == NULL) {
        return;
    }
    CHECK(emu.violations == 0);
    CHECK(emu.toggle_errors == 0);
    CHECK(emu.misroutes == 0);
    emu_ehci_remove(&emu, hc);
}

// Control, bulk, and interrupt transfers to the device, and errors on them.
static void exercise(struct tendril_hc *hc, struct tendril_device *d, struct emu_ehci_dev *m) {
    CHECK(d != NULL);
    if (d == NULL) {
        return;
    }
    size_t actual = 0;
    m->ctrl_size = 200;
    int st = tendril_control(d, VENDOR_IN, EMU_EHCI_DEV_GIVE, 0, 0, buf, 300, &actual, 1000);
    CHECK(st == TENDRIL_OK && actual == 200);
    st = tendril_control(d, VENDOR, EMU_EHCI_DEV_TAKE, 0, 0, buf, 20, &actual, 1000);
    CHECK(st == TENDRIL_OK && m->taken_size == 20);
    for (size_t i = 0; i < m->num_endpoints; i++) {
        struct emu_ehci_endpoint *me = &m->endpoints[i];
        struct tendril_endpoint *ep = endpoint(d, me->address);
        CHECK(ep != NULL);
        if (ep == NULL) {
            continue;
        }
        size_t n = (me->address & 0x80) != 0 ? 4000 : 300;
        if (me->type == TENDRIL_ENDPOINT_XFER_INT) {
            n = me->max_packet;
        }
        me->give = n / 2;
        CHECK(run(hc, ep, n, &actual) == TENDRIL_OK);
        CHECK(actual == ((me->address & 0x80) != 0 ? n / 2 : n));
        emu_ehci_fault(&emu, &m->device, me->address, EMU_EHCI_FAULT_XACT, 3);
        CHECK(run(hc, ep, n, &actual) == TENDRIL_ERR_IO);
        struct op op = { false, 0 };
        CHECK(finish_op(hc, &op, tendril_endpoint_clear_halt(ep, op_done, &op)) == TENDRIL_OK);
        CHECK(run(hc, ep, n, &actual) == TENDRIL_OK);
    }
    emu_ehci_fault(&emu, &m->device, 0, EMU_EHCI_FAULT_XACT, 3);
    st = tendril_control(d, VENDOR_IN, EMU_EHCI_DEV_GIVE, 0, 0, buf, 8, &actual, 1000);
    CHECK(st == TENDRIL_ERR_IO);
    st = tendril_control(d, VENDOR_IN, EMU_EHCI_DEV_GIVE, 0, 0, buf, 8, &actual, 1000);
    CHECK(st == TENDRIL_OK);
}

static void full_and_low_speed(void) {
    emu_ehci_init(&emu, 1);
    model_hub_init(&hub, 4, TENDRIL_SPEED_HIGH);
    device(&devs[0], TENDRIL_SPEED_FULL);
    device(&devs[1], TENDRIL_SPEED_LOW);
    device(&devs[2], TENDRIL_SPEED_FULL);
    model_hub_plug(&hub, 1, &devs[0].device);
    model_hub_plug(&hub, 2, &devs[1].device);
    model_hub_plug(&hub, 3, &devs[2].device);
    struct tendril_hc *hc = start();
    if (hc != NULL) {
        exercise(hc, child(hc, 1, 0), &devs[0]);
        exercise(hc, child(hc, 2, 0), &devs[1]);
        exercise(hc, child(hc, 3, 0), &devs[2]);
        // A device unplugged from the hub.
        model_hub_plug(&hub, 3, NULL);
        emu_ehci_run(&emu, hc, 1000);
        CHECK(child(hc, 3, 0) == NULL);
    }
    finish(hc);
}

// A hub whose TTs, one to a port, are switched on with its alternate setting
// 1.
static const uint8_t mtt_config[] = {
    9, TENDRIL_DT_CONFIGURATION, 41, 0, 1, 1, 0, 0xc0, 0,
    9, TENDRIL_DT_INTERFACE, 0, 0, 1, TENDRIL_CLASS_HUB, 0, 1, 0,
    7, TENDRIL_DT_ENDPOINT, 0x81, TENDRIL_ENDPOINT_XFER_INT, 2, 0, 12,
    9, TENDRIL_DT_INTERFACE, 0, 1, 1, TENDRIL_CLASS_HUB, 0, 2, 0,
    7, TENDRIL_DT_ENDPOINT, 0x81, TENDRIL_ENDPOINT_XFER_INT, 2, 0, 12
};

static void multiple_tts(void) {
    emu_ehci_init(&emu, 1);
    model_hub_init(&hub, 4, TENDRIL_SPEED_HIGH);
    hub.device_desc[6] = 2;
    hub.configs[0] = mtt_config;
    device(&devs[0], TENDRIL_SPEED_FULL);
    device(&devs[1], TENDRIL_SPEED_LOW);
    model_hub_plug(&hub, 1, &devs[0].device);
    model_hub_plug(&hub, 4, &devs[1].device);
    struct tendril_hc *hc = start();
    if (hc != NULL) {
        CHECK(hub.device.alts[0] == 1);
        exercise(hc, child(hc, 1, 0), &devs[0]);
        exercise(hc, child(hc, 4, 0), &devs[1]);
    }
    finish(hc);
}

// A full-speed hub behind the high-speed one: its devices' splits go through
// the TT of the port it is on.
static void full_speed_hub(void) {
    emu_ehci_init(&emu, 1);
    model_hub_init(&hub, 4, TENDRIL_SPEED_HIGH);
    model_hub_init(&hub2, 2, TENDRIL_SPEED_FULL);
    device(&devs[0], TENDRIL_SPEED_LOW);
    device(&devs[1], TENDRIL_SPEED_FULL);
    model_hub_plug(&hub, 2, &hub2.device);
    model_hub_plug(&hub2, 1, &devs[0].device);
    model_hub_plug(&hub2, 2, &devs[1].device);
    struct tendril_hc *hc = start();
    if (hc != NULL) {
        exercise(hc, child(hc, 2, 1), &devs[0]);
        exercise(hc, child(hc, 2, 2), &devs[1]);
    }
    finish(hc);
}

static const struct check_case cases[] = {
    { "full_and_low_speed", full_and_low_speed },
    { "multiple_tts", multiple_tts },
    { "full_speed_hub", full_speed_hub }
};

int main(int argc, char **argv) {
    size_t count = sizeof(cases) / sizeof(struct check_case);
    return check_main_iommu(argc, argv, cases, count, IOMMU);
}
