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

// The EHCI driver at its edges: controllers removed or restarted with devices
// attached, devices of many endpoints, allocations failing at a device's
// teardown and at isochronous submissions, resumes, the queue after a stalled
// control transfer, split transactions on a busy TT, and isochronous transfers
// of an embedder that polls on interrupts alone.

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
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

#define VENDOR_IN (TENDRIL_DIR_IN | TENDRIL_TYPE_VENDOR | TENDRIL_RECIP_DEVICE)

static struct emu_ehci emu;
static struct emu_ehci_dev devs[3];
static uint8_t buf[4096];

static struct tendril_hc *start_device(struct emu_ehci_dev *d) {
    emu_ehci_init(&emu, 2);
    emu_ehci_plug(&emu, 1, &d->device);
    struct tendril_hc *hc = emu_ehci_add(&emu, false, false, 0, NULL);
    CHECK(hc != NULL);
    if (hc != NULL) {
        CHECK(emu_ehci_settle(&emu, hc, 5000));
        CHECK(tendril_hc_port_device(hc, 1) != NULL);
    }
    return hc;
}

static void simple_device(struct emu_ehci_dev *d, int speed) {
    emu_ehci_dev_init(d, speed);
    emu_ehci_dev_add(d, 0, 0, 0x81, TENDRIL_ENDPOINT_XFER_BULK, 512, 0);
}

// A controller removed with a device attached: the device's endpoints close at
// once, each counted by what waits for them all.
static void remove_with_device(void) {
    simple_device(&devs[0], TENDRIL_SPEED_HIGH);
    struct tendril_hc *hc = start_device(&devs[0]);
    if (hc != NULL) {
        tendril_hc_remove(hc);
    }
}

// The same, as a controller that failed is restarted.
static void restart_with_device(void) {
    simple_device(&devs[0], TENDRIL_SPEED_HIGH);
    struct tendril_hc *hc = start_device(&devs[0]);
    if (hc != NULL) {
        emu_ehci_fail(&emu);
        emu_ehci_run(&emu, hc, 200);
        CHECK(emu_ehci_settle(&emu, hc, 5000));
        size_t actual = 0;
        struct tendril_device *d = tendril_hc_port_device(hc, 1);
        CHECK(d != NULL);
        if (d != NULL) {
            int st = tendril_control(d, VENDOR_IN, EMU_EHCI_DEV_GIVE, 0, 0, buf, 8, &actual, 1000);
            CHECK(st == TENDRIL_OK);
        }
        emu_ehci_remove(&emu, hc);
    }
}

// A device unplugged as an allocation fails: its queue heads are freed before
// the device.
static void device_free_no_memory(void) {
    simple_device(&devs[0], TENDRIL_SPEED_HIGH);
    struct tendril_hc *hc = start_device(&devs[0]);
    if (hc != NULL) {
        glue_fail_alloc(1);
        emu_ehci_plug(&emu, 1, NULL);
        emu_ehci_run(&emu, hc, 500);
        glue_fail_alloc(0);
        CHECK(tendril_hc_port_device(hc, 1) == NULL);
        emu_ehci_remove(&emu, hc);
    }
}

// A control transfer that stalls: the one queued behind it runs.
static struct tendril_transfer controls[2];

static void control_after_stall(void) {
    simple_device(&devs[0], TENDRIL_SPEED_HIGH);
    struct tendril_hc *hc = start_device(&devs[0]);
    struct tendril_device *d = hc != NULL ? tendril_hc_port_device(hc, 1) : NULL;
    if (d == NULL) {
        return;
    }
    devs[0].ctrl_size = 8;
    for (size_t i = 0; i < 2; i++) {
        tendril_transfer_init(&controls[i], tendril_device_ep0(d));
        controls[i].setup.request_type = VENDOR_IN;
        controls[i].setup.request = i == 0 ? 0x77 : EMU_EHCI_DEV_GIVE;
        controls[i].setup.length = tendril_le16(8);
        controls[i].buffer = buf + 64 * i;
        controls[i].length = 8;
        controls[i].timeout_ms = 1000;
        CHECK(tendril_transfer_submit(&controls[i]) == TENDRIL_OK);
    }
    emu_ehci_run(&emu, hc, 100);
    CHECK(tendril_transfer_done(&controls[0]) && controls[0].status == TENDRIL_ERR_STALL);
    CHECK(tendril_transfer_done(&controls[1]) && controls[1].status == TENDRIL_OK);
    emu_ehci_remove(&emu, hc);
}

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

// An isochronous submission whose descriptor array cannot be allocated fails,
// leaving nothing behind.
static struct tendril_transfer iso_nomem;
static struct tendril_iso_packet iso_nomem_packets[8];

static void iso_descs_no_memory(void) {
    emu_ehci_dev_init(&devs[0], TENDRIL_SPEED_HIGH);
    emu_ehci_dev_add(&devs[0], 0, 1, 0x81, TENDRIL_ENDPOINT_XFER_ISOC, 1024, 1);
    emu_ehci_init(&emu, 2);
    emu.ac64 = true;
    emu_ehci_plug(&emu, 1, &devs[0].device);
    struct tendril_hc *hc = emu_ehci_add(&emu, false, false, 0, NULL);
    CHECK(hc != NULL);
    if (hc == NULL) {
        return;
    }
    CHECK(emu_ehci_settle(&emu, hc, 5000));
    struct tendril_device *d = tendril_hc_port_device(hc, 1);
    struct tendril_interface *intf = d != NULL ? tendril_device_find_interface(d, 0) : NULL;
    CHECK(intf != NULL);
    if (intf == NULL) {
        return;
    }
    struct op op = { false, -1 };
    CHECK(tendril_interface_set_alt(intf, 1, op_done, &op) == TENDRIL_OK);
    CHECK(emu_ehci_run_until(&emu, hc, op_finished, &op, 1000) && op.status == TENDRIL_OK);
    tendril_transfer_init(&iso_nomem, tendril_interface_endpoint(intf, 0));
    iso_nomem.buffer = buf;
    iso_nomem.length = 8 * 64;
    iso_nomem.num_iso_packets = 8;
    iso_nomem.iso_packets = iso_nomem_packets;
    iso_nomem.flags = TENDRIL_XFER_ISO_ASAP;
    for (size_t i = 0; i < 8; i++) {
        iso_nomem_packets[i].length = 64;
    }
    // The transfer's state, then its descriptor array.
    glue_fail_alloc(2);
    CHECK(tendril_transfer_submit(&iso_nomem) == TENDRIL_ERR_NO_MEMORY);
    glue_fail_alloc(0);
    emu_ehci_remove(&emu, hc);
}

// A device whose interfaces repeat endpoint addresses: the core opens the
// first of each, and interface 1's 0x06 to 0x0a past them.
static void many_endpoints(struct emu_ehci_dev *d) {
    emu_ehci_dev_init(d, TENDRIL_SPEED_HIGH);
    for (size_t intf = 0; intf < 2; intf++) {
        for (size_t e = 1; e < 16; e++) {
            uint8_t address = (uint8_t)(0x80 | e);
            emu_ehci_dev_add(d, (uint8_t)intf, 0, address, TENDRIL_ENDPOINT_XFER_BULK, 512, 0);
        }
        for (size_t e = 1; e <= 5; e++) {
            uint8_t address = (uint8_t)(intf * 5 + e);
            emu_ehci_dev_add(d, (uint8_t)intf, 0, address, TENDRIL_ENDPOINT_XFER_BULK, 512, 0);
        }
    }
    for (size_t i = 0; i < d->num_endpoints; i++) {
        d->endpoints[i].ready = 0;
    }
}

static struct tendril_endpoint *open_endpoint(struct tendril_hc *hc, uint8_t address) {
    struct tendril_device *d = tendril_hc_port_device(hc, 1);
    for (size_t i = 0; d != NULL && i < tendril_device_num_interfaces(d); i++) {
        struct tendril_interface *intf = tendril_device_interface(d, i);
        for (size_t e = 0; e < tendril_interface_num_endpoints(intf); e++) {
            struct tendril_endpoint *ep = tendril_interface_endpoint(intf, e);
            if (tendril_endpoint_address(ep) == address && ep->open) {
                return ep;
            }
        }
    }
    return NULL;
}

static struct tendril_transfer early;
static struct tendril_transfer late;

// A controller gone with transfers on endpoints of both interfaces of a device
// of many endpoints.
static struct tendril_hc *die_with_endpoints(void) {
    many_endpoints(&devs[0]);
    struct tendril_hc *hc = start_device(&devs[0]);
    struct tendril_endpoint *a = hc != NULL ? open_endpoint(hc, 0x01) : NULL;
    struct tendril_endpoint *b = hc != NULL ? open_endpoint(hc, 0x06) : NULL;
    CHECK(a != NULL && b != NULL);
    if (a == NULL || b == NULL) {
        return NULL;
    }
    tendril_transfer_init(&early, a);
    early.buffer = buf;
    early.length = 512;
    tendril_transfer_init(&late, b);
    late.buffer = buf + 512;
    late.length = 512;
    CHECK(tendril_transfer_submit(&early) == TENDRIL_OK);
    CHECK(tendril_transfer_submit(&late) == TENDRIL_OK);
    emu_ehci_run(&emu, hc, 10);
    emu.gone = true;
    emu_ehci_run(&emu, hc, 100);
    CHECK(tendril_transfer_done(&early) && early.status == TENDRIL_ERR_NO_DEVICE);
    return hc;
}

// Every transfer of a controller gone ends.
static void endpoints_past_32(void) {
    struct tendril_hc *hc = die_with_endpoints();
    if (hc != NULL) {
        CHECK(tendril_transfer_done(&late) && late.status == TENDRIL_ERR_NO_DEVICE);
        tendril_hc_remove(hc);
    }
}

// The controller removed once gone: its transfers, cancelled, end at once.
static void cancel_on_dead(void) {
    struct tendril_hc *hc = die_with_endpoints();
    if (hc != NULL) {
        tendril_hc_remove(hc);
    }
}

// The end of a port's resume writes PORTSC with Suspend at zero, as a one
// would ask for a suspend (EHCI 1.0, 2.3.9).
static void resume_suspend_bit(void) {
    simple_device(&devs[0], TENDRIL_SPEED_HIGH);
    struct tendril_hc *hc = start_device(&devs[0]);
    struct tendril_device *d = hc != NULL ? tendril_hc_port_device(hc, 1) : NULL;
    if (d == NULL) {
        return;
    }
    emu.strict_suspend = true;
    struct op op = { false, -1 };
    CHECK(tendril_device_suspend(d, false, op_done, &op) == TENDRIL_OK);
    CHECK(emu_ehci_run_until(&emu, hc, op_finished, &op, 1000) && op.status == TENDRIL_OK);
    op.done = false;
    CHECK(tendril_device_resume(d, op_done, &op) == TENDRIL_OK);
    CHECK(emu_ehci_run_until(&emu, hc, op_finished, &op, 1000) && op.status == TENDRIL_OK);
    CHECK(emu.suspend_rewrites == 0);
    CHECK((emu_ehci_portsc(&emu, 1) & EMU_EHCI_SUSPEND) == 0);
    emu_ehci_remove(&emu, hc);
}

// A controller that stopped part way round the asynchronous ring resumes with
// its state, ASYNCLISTADDR naming the next queue head (EHCI 1.0, 2.3.7).
static void resume_position(void) {
    simple_device(&devs[0], TENDRIL_SPEED_HIGH);
    simple_device(&devs[1], TENDRIL_SPEED_HIGH);
    emu_ehci_init(&emu, 2);
    emu.async_budget = 1;
    emu_ehci_plug(&emu, 1, &devs[0].device);
    emu_ehci_plug(&emu, 2, &devs[1].device);
    struct tendril_hc *hc = emu_ehci_add(&emu, false, false, 0, NULL);
    CHECK(hc != NULL);
    if (hc == NULL) {
        return;
    }
    CHECK(emu_ehci_settle(&emu, hc, 5000));
    bool moved = false;
    for (size_t i = 0; i < 8 && !moved; i++) {
        CHECK(tendril_hc_suspend(hc, false) == TENDRIL_OK);
        hc_lock(hc);
        int st = hc->ops->resume(hc);
        hc_unlock(hc);
        moved = st != TENDRIL_OK;
        CHECK(st == TENDRIL_OK);
        hc->suspended = false;
        emu_ehci_run(&emu, hc, 1);
    }
    emu_ehci_remove(&emu, hc);
}

// Isochronous transfers end for an embedder that polls only on interrupts and
// on the deadlines tendril_hc_poll() gives.
static struct tendril_transfer iso;
static struct tendril_iso_packet iso_packets[8];

static void iso_interrupts(void) {
    emu_ehci_dev_init(&devs[0], TENDRIL_SPEED_HIGH);
    emu_ehci_dev_add(&devs[0], 0, 1, 0x81, TENDRIL_ENDPOINT_XFER_ISOC, 1024, 1);
    emu_ehci_init(&emu, 2);
    emu_ehci_plug(&emu, 1, &devs[0].device);
    struct tendril_hc *hc = emu_ehci_add(&emu, false, true, 0, NULL);
    CHECK(hc != NULL);
    if (hc == NULL) {
        return;
    }
    CHECK(emu_ehci_settle(&emu, hc, 5000));
    struct tendril_device *d = tendril_hc_port_device(hc, 1);
    struct tendril_interface *intf = d != NULL ? tendril_device_find_interface(d, 0) : NULL;
    CHECK(intf != NULL);
    if (intf == NULL) {
        return;
    }
    struct op op = { false, -1 };
    CHECK(tendril_interface_set_alt(intf, 1, op_done, &op) == TENDRIL_OK);
    CHECK(emu_ehci_run_until(&emu, hc, op_finished, &op, 1000) && op.status == TENDRIL_OK);
    struct tendril_endpoint *ep = tendril_interface_endpoint(intf, 0);
    tendril_transfer_init(&iso, ep);
    iso.buffer = buf;
    iso.length = 4096;
    iso.num_iso_packets = 4;
    iso.iso_packets = iso_packets;
    iso.flags = TENDRIL_XFER_ISO_ASAP;
    for (size_t i = 0; i < 4; i++) {
        iso_packets[i].length = 1024;
    }
    CHECK(tendril_transfer_submit(&iso) == TENDRIL_OK);
    emu_ehci_run(&emu, hc, 1000);
    CHECK(tendril_transfer_done(&iso) && iso.status == TENDRIL_OK);
    emu_ehci_remove(&emu, hc);
}

// Full-speed isochronous OUT packets that a busy TT pushes late in the frame:
// one whose start-splits would not fit is skipped, never given an S-mask short
// of its T-count (EHCI 1.0, 3.4.5).
static struct model_hub hub;
static struct tendril_transfer iso_out[2];
static struct tendril_iso_packet iso_out_packets[2][4];

static void sitd_out_splits(void) {
    emu_ehci_init(&emu, 1);
    model_hub_init(&hub, 4, TENDRIL_SPEED_HIGH);
    for (size_t i = 0; i < 2; i++) {
        emu_ehci_dev_init(&devs[i], TENDRIL_SPEED_FULL);
        emu_ehci_dev_add(&devs[i], 0, 1, 0x01, TENDRIL_ENDPOINT_XFER_ISOC, 1023, 1);
        model_hub_plug(&hub, i + 1, &devs[i].device);
    }
    emu_ehci_plug(&emu, 1, &hub.device);
    struct tendril_hc *hc = emu_ehci_add(&emu, false, false, 0, NULL);
    CHECK(hc != NULL);
    if (hc == NULL) {
        return;
    }
    CHECK(emu_ehci_settle(&emu, hc, 10000));
    struct tendril_device *h = tendril_hc_port_device(hc, 1);
    uint32_t start = tendril_hc_frame_number(hc) + 20;
    static const size_t lengths[] = { 400, 1023 };
    for (size_t i = 0; i < 2; i++) {
        struct tendril_device *d = h != NULL ? tendril_device_child(h, (uint8_t)(i + 1)) : NULL;
        struct tendril_interface *intf = d != NULL ? tendril_device_find_interface(d, 0) : NULL;
        CHECK(intf != NULL);
        if (intf == NULL) {
            return;
        }
        struct op op = { false, -1 };
        CHECK(tendril_interface_set_alt(intf, 1, op_done, &op) == TENDRIL_OK);
        CHECK(emu_ehci_run_until(&emu, hc, op_finished, &op, 1000) && op.status == TENDRIL_OK);
        tendril_transfer_init(&iso_out[i], tendril_interface_endpoint(intf, 0));
        iso_out[i].buffer = buf;
        iso_out[i].length = 4 * lengths[i];
        iso_out[i].num_iso_packets = 4;
        iso_out[i].iso_packets = iso_out_packets[i];
        iso_out[i].start_frame = start;
        for (size_t p = 0; p < 4; p++) {
            iso_out_packets[i][p].length = lengths[i];
        }
        CHECK(tendril_transfer_submit(&iso_out[i]) == TENDRIL_OK);
    }
    emu_ehci_run(&emu, hc, 100);
    CHECK(emu.violations == 0);
    emu_ehci_remove(&emu, hc);
}

// Interrupt splits of three low-speed devices on one TT spread over the
// microframes, each with complete-splits enough for its data.
static size_t reports[3];
static bool report_failed;

static void report_done(struct tendril_transfer *xfer) {
    size_t i = (size_t)(uintptr_t)xfer->context;
    if (xfer->status != TENDRIL_OK) {
        report_failed = true;
        return;
    }
    if (++reports[i] < 30) {
        report_failed |= tendril_transfer_submit(xfer) != TENDRIL_OK;
    }
}

static void split_masks(void) {
    memset(reports, 0, sizeof(reports));
    report_failed = false;
    emu_ehci_init(&emu, 1);
    model_hub_init(&hub, 4, TENDRIL_SPEED_HIGH);
    for (size_t i = 0; i < 3; i++) {
        emu_ehci_dev_init(&devs[i], TENDRIL_SPEED_LOW);
        emu_ehci_dev_add(&devs[i], 0, 0, 0x81, TENDRIL_ENDPOINT_XFER_INT, 8, 1);
        model_hub_plug(&hub, i + 1, &devs[i].device);
    }
    emu_ehci_plug(&emu, 1, &hub.device);
    struct tendril_hc *hc = emu_ehci_add(&emu, false, false, 0, NULL);
    CHECK(hc != NULL);
    if (hc == NULL) {
        return;
    }
    CHECK(emu_ehci_settle(&emu, hc, 10000));
    struct tendril_device *h = tendril_hc_port_device(hc, 1);
    static struct tendril_transfer x[3];
    for (size_t i = 0; i < 3; i++) {
        struct tendril_device *d = h != NULL ? tendril_device_child(h, (uint8_t)(i + 1)) : NULL;
        struct tendril_interface *intf = d != NULL ? tendril_device_find_interface(d, 0) : NULL;
        struct tendril_endpoint *ep = NULL;
        if (intf != NULL) {
            ep = tendril_interface_find_endpoint(intf, TENDRIL_ENDPOINT_XFER_INT, TENDRIL_DIR_IN);
        }
        CHECK(ep != NULL);
        if (ep == NULL) {
            return;
        }
        tendril_transfer_init(&x[i], ep);
        x[i].buffer = buf + 64 * i;
        x[i].length = 8;
        x[i].callback = report_done;
        x[i].context = (void *)(uintptr_t)i;
        CHECK(tendril_transfer_submit(&x[i]) == TENDRIL_OK);
    }
    emu_ehci_run(&emu, hc, 100);
    CHECK(!report_failed);
    for (size_t i = 0; i < 3; i++) {
        CHECK(reports[i] == 30);
    }
    CHECK(emu.missed_splits == 0);
    emu_ehci_remove(&emu, hc);
}

static const struct check_case cases[] = {
    { "remove_with_device", remove_with_device },
    { "restart_with_device", restart_with_device },
    { "device_free_no_memory", device_free_no_memory },
    { "control_after_stall", control_after_stall },
    { "iso_descs_no_memory", iso_descs_no_memory },
    { "endpoints_past_32", endpoints_past_32 },
    { "cancel_on_dead", cancel_on_dead },
    { "resume_suspend_bit", resume_suspend_bit },
    { "resume_position", resume_position },
    { "iso_interrupts", iso_interrupts },
    { "sitd_out_splits", sitd_out_splits },
    { "split_masks", split_masks }
};

int main(int argc, char **argv) {
    size_t count = sizeof(cases) / sizeof(struct check_case);
    return check_main_iommu(argc, argv, cases, count, IOMMU);
}
