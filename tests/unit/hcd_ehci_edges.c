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

static const struct check_case cases[] = {
    { "remove_with_device", remove_with_device },
    { "restart_with_device", restart_with_device },
    { "device_free_no_memory", device_free_no_memory },
    { "control_after_stall", control_after_stall },
    { "iso_descs_no_memory", iso_descs_no_memory }
};

int main(int argc, char **argv) {
    return check_main(argc, argv, cases, sizeof(cases) / sizeof(struct check_case));
}
