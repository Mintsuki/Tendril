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

// The EHCI driver over an emulated controller: taking it over from firmware,
// chipset fixes and quirks, starting and stopping, root ports and their
// companions, interrupts, failures, and system sleep.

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

#include "../../src/core.h"

// The bus addresses the glue gives each case (see glue_iommu()).
#define IOMMU GLUE_IOMMU_MIXED

#define VENDOR_IN (TENDRIL_DIR_IN | TENDRIL_TYPE_VENDOR | TENDRIL_RECIP_DEVICE)
#define LEGSUP 0x68

static struct emu_ehci emu;
static struct emu_ehci_dev dev;
static struct emu_ehci_dev dev2;
static uint8_t buf[512];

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

// A high-speed device with a bulk IN endpoint.
static void device(struct emu_ehci_dev *d, int speed) {
    uint16_t mps = speed == TENDRIL_SPEED_HIGH ? 512 : 64;
    emu_ehci_dev_init(d, speed);
    emu_ehci_dev_add(d, 0, 0, 0x81, TENDRIL_ENDPOINT_XFER_BULK, mps, 0);
}

static bool works(struct tendril_hc *hc, uint8_t port) {
    struct tendril_device *d = tendril_hc_port_device(hc, port);
    if (d == NULL) {
        return false;
    }
    size_t actual = 0;
    int st = tendril_control(d, VENDOR_IN, EMU_EHCI_DEV_GIVE, 0, 0, buf, 16, &actual, 1000);
    return st == TENDRIL_OK && actual == 16;
}

static struct tendril_hc *add(bool pci, bool irq, uint32_t quirks) {
    int st = TENDRIL_OK;
    struct tendril_hc *hc = emu_ehci_add(&emu, pci, irq, quirks, &st);
    CHECK(hc != NULL && st == TENDRIL_OK);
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

// Starting and stopping

static void start_stop(void) {
    emu_ehci_init(&emu, 4);
    struct tendril_hc *hc = add(false, false, 0);
    if (hc != NULL) {
        CHECK((emu.cmd & EMU_EHCI_RS) != 0 && !emu.halted && emu.configflag == 1);
        CHECK(emu.periodic_base != 0 && emu.async_addr != 0 && emu.intr == 0);
        CHECK(emu.hc_resets == 1 && tendril_hc_num_ports(hc) == 4);
        CHECK(emu_ehci_settle(&emu, hc, 5000));
        uint32_t frame = tendril_hc_frame_number(hc);
        emu_ehci_run(&emu, hc, 100);
        CHECK(tendril_hc_frame_number(hc) - frame >= 99);
        // The frame count goes on past the controller's own counter's wrap,
        // read at least once a wrap.
        for (size_t i = 0; i < 6; i++) {
            emu_ehci_run(&emu, hc, 350);
            (void)tendril_hc_frame_number(hc);
        }
        CHECK(tendril_hc_frame_number(hc) - frame >= 2199);
        for (size_t p = 1; p <= 4; p++) {
            CHECK((emu_ehci_portsc(&emu, p) & EMU_EHCI_PP) != 0);
        }
        finish(hc);
        CHECK(emu.hc_resets == 2 && emu.configflag == 0 && emu.halted);
    }
    // The most ports a controller has.
    emu_ehci_init(&emu, 15);
    hc = add(false, false, 0);
    if (hc != NULL) {
        CHECK(tendril_hc_num_ports(hc) == 15);
        finish(hc);
    }
}

// Ports whose power is not switched, and a 64-bit controller.
static void fixed_power(void) {
    emu_ehci_init(&emu, 2);
    emu.ppc = false;
    emu.ac64 = true;
    device(&dev, TENDRIL_SPEED_HIGH);
    emu_ehci_plug(&emu, 2, &dev.device);
    struct tendril_hc *hc = add(false, false, 0);
    if (hc != NULL) {
        CHECK(emu_ehci_settle(&emu, hc, 5000));
        CHECK(works(hc, 2));
        finish(hc);
    }
    // The same, with 64-bit addressing turned off by a quirk.
    emu_ehci_init(&emu, 2);
    emu.ac64 = true;
    device(&dev, TENDRIL_SPEED_HIGH);
    emu_ehci_plug(&emu, 1, &dev.device);
    hc = add(false, false, TENDRIL_HC_QUIRK_NO_64BIT);
    if (hc != NULL) {
        CHECK(emu_ehci_settle(&emu, hc, 5000));
        CHECK(works(hc, 1));
        finish(hc);
    }
}

// The firmware hands the controller over, slowly, or never; a capability list
// leading there, ending, or going round in a loop; and the quirk that leaves
// it alone.
static void firmware_handoff(void) {
    emu_ehci_init(&emu, 2);
    emu.bios_owned = true;
    emu.bios_release_ns = 3000000;
    struct tendril_hc *hc = add(true, false, 0);
    if (hc != NULL) {
        CHECK(emu.pci[LEGSUP + 3] == 1 && (emu.pci[LEGSUP + 2] & 1) == 0);
        CHECK(emu.legctl_writes == 1 && !glue_logged("did not release"));
        CHECK((emu.pci[0x04] & 0x06) == 0x06);
        finish(hc);
    }
    emu_ehci_init(&emu, 2);
    emu.bios_owned = true;
    emu.bios_release_ns = UINT64_MAX;
    hc = add(true, false, 0);
    if (hc != NULL) {
        CHECK(glue_logged("did not release") && (emu.pci[LEGSUP + 2] & 1) == 0);
        finish(hc);
    }
    emu_ehci_init(&emu, 2);
    emu.bios_owned = true;
    emu.bios_release_ns = UINT64_MAX;
    hc = add(true, false, TENDRIL_HC_QUIRK_NO_HANDOFF);
    if (hc != NULL) {
        CHECK(emu.pci[LEGSUP + 3] == 0 && emu.legctl_writes == 0);
        finish(hc);
    }
    // A debug port capability first, then the legacy one.
    emu_ehci_init(&emu, 2);
    emu.eecp = 0x50;
    emu.pci[0x50] = 0x0a;
    emu.pci[0x51] = LEGSUP;
    emu.bios_owned = true;
    hc = add(true, false, 0);
    if (hc != NULL) {
        CHECK(emu.pci[LEGSUP + 3] == 1 && emu.legctl_writes == 1);
        finish(hc);
    }
    // A list pointing below the configuration header, and one in a loop.
    static const uint8_t next[] = { 0x20, 0x50 };
    for (size_t i = 0; i < sizeof(next); i++) {
        emu_ehci_init(&emu, 2);
        emu.eecp = 0x50;
        emu.pci[0x50] = 0x0a;
        emu.pci[0x51] = next[i];
        hc = add(true, false, 0);
        if (hc != NULL) {
            CHECK(emu.pci[LEGSUP + 3] == 0);
            finish(hc);
        }
    }
    // No extended capabilities.
    emu_ehci_init(&emu, 2);
    emu.eecp = 0;
    hc = add(true, false, 0);
    finish(hc);
}

struct chipset {
    uint16_t vendor;
    uint16_t device;
    uint8_t revision;
    // The other function's revision, or -1 where there is none.
    int smbus;
    uint8_t reg;
    uint8_t bit;
    bool set;
    bool fixed;
};

static void chipset_fixes(void) {
    static const struct chipset chipsets[] = {
        { 0x1002, 0x4386, 0, -1, 0x53, 0x08, false, true },
        { 0x1002, 0x4386, 0, -1, 0x53, 0x08, true, false },
        { 0x1002, 0x4396, 0, 0x3a, 0x53, 0x08, false, true },
        { 0x1002, 0x4396, 0, 0x3b, 0x53, 0x08, false, true },
        { 0x1002, 0x4396, 0, 0x3c, 0x53, 0x08, false, false },
        { 0x1002, 0x4396, 0, -1, 0x53, 0x08, false, false },
        { 0x1002, 0x4373, 0, -1, 0x53, 0x08, false, false },
        { 0x1106, 0x3104, 0x63, -1, 0x4b, 0x20, false, true },
        { 0x1106, 0x3104, 0x63, -1, 0x4b, 0x20, true, false },
        { 0x1106, 0x3104, 0x50, -1, 0x4b, 0x20, false, false },
        { 0x1106, 0x3038, 0x63, -1, 0x4b, 0x20, false, false }
    };
    for (size_t i = 0; i < sizeof(chipsets) / sizeof(struct chipset); i++) {
        const struct chipset *c = &chipsets[i];
        glue_reset();
        glue_iommu(IOMMU);
        emu_ehci_init(&emu, 2);
        emu_ehci_pci_ids(&emu, c->vendor, c->device, c->revision);
        if (c->set) {
            emu.pci[c->reg] = c->bit;
        }
        if (c->smbus >= 0) {
            emu.other = true;
            emu.other_vendor = 0x1002;
            emu.other_device = 0x4385;
            emu.other_pci[0x08] = (uint8_t)c->smbus;
        }
        struct tendril_hc *hc = add(true, false, 0);
        if (hc == NULL) {
            continue;
        }
        CHECK((emu.pci[c->reg] & c->bit) != 0 || (!c->set && !c->fixed));
        CHECK(glue_logged("applied the") == c->fixed);
        // Both vendors' controllers lose interrupts.
        CHECK((tendril_hc_quirks(hc) & TENDRIL_HC_QUIRK_EHCI_LOST_INTR) != 0);
        finish(hc);
    }
}

static void start_failures(void) {
    // Taken away.
    emu_ehci_init(&emu, 2);
    emu.gone = true;
    int st = TENDRIL_OK;
    CHECK(emu_ehci_add(&emu, true, false, 0, &st) == NULL && st == TENDRIL_ERR_NO_DEVICE);
    // A reset that never ends.
    emu_ehci_init(&emu, 2);
    emu.stuck_reset = true;
    CHECK(emu_ehci_add(&emu, false, false, 0, &st) == NULL && st == TENDRIL_ERR_TIMEOUT);
    CHECK(glue_logged("reset failed"));
    // A controller that does not start.
    emu_ehci_init(&emu, 2);
    emu.no_run = true;
    CHECK(emu_ehci_add(&emu, false, false, 0, &st) == NULL && st == TENDRIL_ERR_TIMEOUT);
    CHECK(glue_logged("did not start"));
    // One left running by the firmware halts; one that does not halt is reset
    // all the same.
    for (size_t i = 0; i < 2; i++) {
        emu_ehci_init(&emu, 2);
        emu.cmd |= EMU_EHCI_RS;
        emu.halted = false;
        emu.next_uframe = glue_time() + 125000;
        emu.no_halt = i == 1;
        struct tendril_hc *hc = emu_ehci_add(&emu, false, false, 0, &st);
        CHECK(hc != NULL && glue_logged("did not halt") == (i == 1));
        emu.no_halt = false;
        emu.violations = 0;
        finish(hc);
    }
}

// Allocations failing in turn as the controller starts, and as a device with
// many endpoints is enumerated.
static void allocation_failures(void) {
    bool reached = false;
    for (size_t n = 1; !reached; n++) {
        emu_ehci_init(&emu, 2);
        size_t before = glue_allocations();
        glue_fail_alloc(n);
        int st = TENDRIL_OK;
        struct tendril_hc *hc = emu_ehci_add(&emu, true, false, 0, &st);
        reached = glue_allocations() - before < n;
        glue_fail_alloc(0);
        CHECK((hc != NULL) == (st == TENDRIL_OK));
        if (hc != NULL) {
            finish(hc);
        }
        CHECK(glue_outstanding() == 0);
    }
    reached = false;
    for (size_t n = 1; !reached && n < 400; n++) {
        emu_ehci_init(&emu, 2);
        emu_ehci_dev_init(&dev, TENDRIL_SPEED_HIGH);
        for (size_t e = 1; e < 8; e++) {
            uint8_t address = (uint8_t)e;
            emu_ehci_dev_add(&dev, 0, 0, 0x80 | address, TENDRIL_ENDPOINT_XFER_BULK, 512, 0);
            emu_ehci_dev_add(&dev, 0, 0, address, TENDRIL_ENDPOINT_XFER_INT, 64, address + 1);
        }
        struct tendril_hc *hc = add(false, false, 0);
        if (hc == NULL) {
            break;
        }
        size_t before = glue_allocations();
        emu_ehci_plug(&emu, 1, &dev.device);
        glue_fail_alloc(n);
        emu_ehci_settle(&emu, hc, 5000);
        reached = glue_allocations() - before < n;
        glue_fail_alloc(0);
        finish(hc);
    }
}

// Root ports

// Full- and low-speed devices go to the companion, and the port comes back
// once they are unplugged.
static void companion_handoff(void) {
    emu_ehci_init(&emu, 3);
    device(&dev, TENDRIL_SPEED_FULL);
    device(&dev2, TENDRIL_SPEED_LOW);
    emu_ehci_plug(&emu, 1, &dev.device);
    emu_ehci_plug(&emu, 2, &dev2.device);
    struct tendril_hc *hc = add(false, false, 0);
    if (hc != NULL) {
        CHECK(emu_ehci_settle(&emu, hc, 5000));
        CHECK((emu_ehci_portsc(&emu, 1) & EMU_EHCI_PO) != 0);
        CHECK((emu_ehci_portsc(&emu, 2) & EMU_EHCI_PO) != 0);
        CHECK(emu.port_resets[0] == 1 && emu.port_resets[1] == 0);
        CHECK(tendril_hc_port_device(hc, 1) == NULL && tendril_hc_port_device(hc, 2) == NULL);
        // A change on another port has every port looked at again.
        device(&dev2, TENDRIL_SPEED_HIGH);
        emu_ehci_plug(&emu, 3, &dev2.device);
        CHECK(emu_ehci_settle(&emu, hc, 5000) && works(hc, 3));
        CHECK((emu_ehci_portsc(&emu, 1) & EMU_EHCI_PO) != 0);
        emu_ehci_plug(&emu, 1, NULL);
        emu_ehci_plug(&emu, 2, NULL);
        CHECK((emu_ehci_portsc(&emu, 1) & EMU_EHCI_PO) == 0);
        device(&dev, TENDRIL_SPEED_HIGH);
        emu_ehci_plug(&emu, 1, &dev.device);
        CHECK(emu_ehci_settle(&emu, hc, 5000));
        CHECK(works(hc, 1));
        finish(hc);
    }
}

// Without companions, a full-speed device's port is never enabled, and a
// low-speed one is reset as any other.
static void no_companion(void) {
    emu_ehci_init(&emu, 2);
    emu.num_cc = 0;
    device(&dev, TENDRIL_SPEED_FULL);
    device(&dev2, TENDRIL_SPEED_LOW);
    emu_ehci_plug(&emu, 1, &dev.device);
    emu_ehci_plug(&emu, 2, &dev2.device);
    struct tendril_hc *hc = add(false, false, 0);
    if (hc != NULL) {
        emu_ehci_run(&emu, hc, 3000);
        CHECK(emu.port_resets[0] >= 2 && emu.port_resets[1] >= 2);
        CHECK(tendril_hc_port_device(hc, 1) == NULL && tendril_hc_port_device(hc, 2) == NULL);
        CHECK((emu_ehci_portsc(&emu, 1) & EMU_EHCI_PO) == 0);
        finish(hc);
    }
}

static void port_suspend(void) {
    emu_ehci_init(&emu, 2);
    device(&dev, TENDRIL_SPEED_HIGH);
    device(&dev2, TENDRIL_SPEED_HIGH);
    emu_ehci_plug(&emu, 1, &dev.device);
    emu_ehci_plug(&emu, 2, &dev2.device);
    struct tendril_hc *hc = add(false, false, 0);
    if (hc != NULL) {
        CHECK(emu_ehci_settle(&emu, hc, 5000));
        struct tendril_device *d = tendril_hc_port_device(hc, 1);
        struct tendril_device *d2 = tendril_hc_port_device(hc, 2);
        if (d != NULL && d2 != NULL) {
            struct op op = { false, 0 };
            CHECK(finish_op(hc, &op, tendril_device_suspend(d, false, op_done, &op)) == 0);
            CHECK((emu_ehci_portsc(&emu, 1) & EMU_EHCI_SUSPEND) != 0);
            op.done = false;
            CHECK(finish_op(hc, &op, tendril_device_resume(d, op_done, &op)) == 0);
            CHECK((emu_ehci_portsc(&emu, 1) & EMU_EHCI_SUSPEND) == 0 && works(hc, 1));
            // Remote wakeups, the second while the first's resume goes on.
            op.done = false;
            CHECK(finish_op(hc, &op, tendril_device_suspend(d, true, op_done, &op)) == 0);
            op.done = false;
            CHECK(finish_op(hc, &op, tendril_device_suspend(d2, true, op_done, &op)) == 0);
            CHECK(emu_ehci_wake(&emu, 1));
            emu_ehci_run(&emu, hc, 5);
            // A resume asked for while the device's own goes on, and of a port
            // not suspended.
            hc_lock(hc);
            CHECK(hc->ops->port_clear_feature(hc, 1, TENDRIL_PORT_FEAT_SUSPEND) == TENDRIL_OK);
            hc_unlock(hc);
            CHECK(emu_ehci_wake(&emu, 2));
            emu_ehci_run(&emu, hc, 500);
            CHECK(!tendril_device_suspended(d) && !tendril_device_suspended(d2));
            CHECK(works(hc, 1) && works(hc, 2));
            hc_lock(hc);
            CHECK(hc->ops->port_clear_feature(hc, 1, TENDRIL_PORT_FEAT_SUSPEND) == TENDRIL_OK);
            hc_unlock(hc);
        }
        finish(hc);
    }
}

static void over_current(void) {
    emu_ehci_init(&emu, 2);
    device(&dev, TENDRIL_SPEED_HIGH);
    emu_ehci_plug(&emu, 1, &dev.device);
    struct tendril_hc *hc = add(false, false, 0);
    if (hc != NULL) {
        CHECK(emu_ehci_settle(&emu, hc, 5000) && works(hc, 1));
        emu_ehci_over_current(&emu, 1, true);
        emu_ehci_run(&emu, hc, 200);
        CHECK(tendril_hc_port_device(hc, 1) == NULL);
        emu_ehci_over_current(&emu, 1, false);
        emu_ehci_run(&emu, hc, 2000);
        CHECK(emu_ehci_settle(&emu, hc, 5000) && works(hc, 1));
        // A port error disables the port; the device is attached again.
        size_t resets = emu.port_resets[0];
        emu_ehci_port_error(&emu, 1);
        emu_ehci_run(&emu, hc, 1000);
        CHECK(emu_ehci_settle(&emu, hc, 5000) && works(hc, 1));
        CHECK(emu.port_resets[0] == resets + 1);
        finish(hc);
    }
}

// A port whose reset does not end.
static void stuck_port_reset(void) {
    emu_ehci_init(&emu, 2);
    emu.stuck_port_reset = true;
    device(&dev, TENDRIL_SPEED_HIGH);
    emu_ehci_plug(&emu, 1, &dev.device);
    struct tendril_hc *hc = add(false, false, 0);
    if (hc != NULL) {
        emu_ehci_run(&emu, hc, 3000);
        CHECK(tendril_hc_port_device(hc, 1) == NULL);
        emu.stuck_port_reset = false;
        finish(hc);
    }
}

// Interrupts

static void interrupts(void) {
    emu_ehci_init(&emu, 2);
    device(&dev, TENDRIL_SPEED_HIGH);
    emu_ehci_plug(&emu, 1, &dev.device);
    struct tendril_hc *hc = add(false, true, 0);
    if (hc != NULL) {
        CHECK(emu.intr == 0x37);
        CHECK(emu_ehci_settle(&emu, hc, 5000) && works(hc, 1));
        CHECK(emu.irqs > 0);
        emu_ehci_run(&emu, hc, 10);
        CHECK(!tendril_hc_irq(hc));
        emu.gone = true;
        CHECK(!tendril_hc_irq(hc));
        emu.gone = false;
        finish(hc);
    }
    // Interrupts that get lost, found by looking again shortly after one.
    emu_ehci_init(&emu, 2);
    device(&dev, TENDRIL_SPEED_HIGH);
    emu_ehci_plug(&emu, 1, &dev.device);
    hc = add(false, true, TENDRIL_HC_QUIRK_EHCI_LOST_INTR);
    if (hc != NULL) {
        CHECK(emu_ehci_settle(&emu, hc, 5000));
        emu.lose_irqs = 1000;
        struct tendril_device *d = tendril_hc_port_device(hc, 1);
        struct tendril_endpoint *ep = NULL;
        struct tendril_interface *intf = d != NULL ? tendril_device_find_interface(d, 0) : NULL;
        if (intf != NULL) {
            ep = tendril_interface_find_endpoint(intf, TENDRIL_ENDPOINT_XFER_BULK, TENDRIL_DIR_IN);
        }
        CHECK(ep != NULL);
        if (ep != NULL) {
            struct tendril_transfer x;
            tendril_transfer_init(&x, ep);
            x.buffer = buf;
            x.length = 512;
            CHECK(tendril_transfer_submit(&x) == TENDRIL_OK);
            emu_ehci_run(&emu, hc, 50);
            CHECK(tendril_transfer_done(&x) && x.status == TENDRIL_OK);
        }
        emu.lose_irqs = 0;
        emu_ehci_plug(&emu, 1, NULL);
        emu_ehci_run(&emu, hc, 500);
        // Gone with a look for lost interrupts due.
        emu_ehci_plug(&emu, 2, &dev.device);
        emu_ehci_run(&emu, hc, 1);
        emu.gone = true;
        emu_ehci_run(&emu, hc, 100);
        tendril_hc_remove(hc);
    }
}

// Failures

static void host_system_error(void) {
    emu_ehci_init(&emu, 2);
    struct tendril_hc *hc = add(false, false, 0);
    if (hc != NULL) {
        CHECK(emu_ehci_settle(&emu, hc, 5000));
        emu_ehci_fail(&emu);
        emu_ehci_run(&emu, hc, 100);
        CHECK(glue_logged("host system error") && emu.hc_resets >= 3);
        CHECK(!emu.halted && emu.configflag == 1);
        // Plugged in after the restart, a device works.
        device(&dev, TENDRIL_SPEED_HIGH);
        emu_ehci_plug(&emu, 1, &dev.device);
        CHECK(emu_ehci_settle(&emu, hc, 5000) && works(hc, 1));
        finish(hc);
    }
}

static void controller_gone(void) {
    emu_ehci_init(&emu, 2);
    struct tendril_hc *hc = add(false, false, 0);
    if (hc != NULL) {
        CHECK(emu_ehci_settle(&emu, hc, 5000));
        emu.gone = true;
        emu_ehci_run(&emu, hc, 100);
        CHECK(glue_logged("controller removed"));
        CHECK(tendril_hc_suspend(hc, false) == TENDRIL_ERR_NO_DEVICE);
        tendril_hc_remove(hc);
    }
}

// System sleep

static void system_sleep(void) {
    emu_ehci_init(&emu, 2);
    device(&dev, TENDRIL_SPEED_HIGH);
    emu_ehci_plug(&emu, 1, &dev.device);
    struct tendril_hc *hc = add(true, true, 0);
    if (hc != NULL) {
        CHECK(emu_ehci_settle(&emu, hc, 5000));
        struct tendril_device *d = tendril_hc_port_device(hc, 1);
        CHECK(tendril_hc_suspend(hc, true) == TENDRIL_OK && emu.halted);
        CHECK(tendril_hc_resume(hc) == TENDRIL_OK && !emu.halted);
        emu_ehci_run(&emu, hc, 100);
        CHECK(tendril_hc_port_device(hc, 1) == d && works(hc, 1));
        // A controller that does not halt cannot sleep.
        emu.no_halt = true;
        CHECK(tendril_hc_suspend(hc, false) == TENDRIL_ERR_TIMEOUT);
        emu.no_halt = false;
        emu_ehci_run(&emu, hc, 100);
        CHECK(works(hc, 1));
        finish(hc);
    }
}

// Waking up without its state, without power, or not at all.
static void sleep_failures(void) {
    for (size_t i = 0; i < 5; i++) {
        emu_ehci_init(&emu, 2);
        struct tendril_hc *hc = add(false, false, 0);
        if (hc == NULL) {
            continue;
        }
        CHECK(emu_ehci_settle(&emu, hc, 5000));
        CHECK(tendril_hc_suspend(hc, false) == TENDRIL_OK);
        int st;
        switch (i) {
            case 4: {
                // The asynchronous schedule's address lost alone.
                emu.async_addr = 0;
                st = tendril_hc_resume(hc);
                CHECK(st == TENDRIL_OK && glue_logged("lost its state"));
                break;
            }
            case 0: {
                emu_ehci_power_loss(&emu);
                st = tendril_hc_resume(hc);
                CHECK(st == TENDRIL_OK && glue_logged("lost its state"));
                break;
            }
            case 1: {
                emu.configflag = 0;
                st = tendril_hc_resume(hc);
                CHECK(st == TENDRIL_OK && glue_logged("lost its state"));
                break;
            }
            case 2: {
                emu.no_run = true;
                st = tendril_hc_resume(hc);
                CHECK(st != TENDRIL_OK);
                break;
            }
            default: {
                emu.gone = true;
                st = tendril_hc_resume(hc);
                CHECK(st == TENDRIL_ERR_NO_DEVICE);
                break;
            }
        }
        tendril_hc_remove(hc);
    }
}

// Requests the core does not make of root ports, made of the driver directly.
static void port_requests(void) {
    emu_ehci_init(&emu, 2);
    struct tendril_hc *hc = add(false, false, TENDRIL_HC_QUIRK_NO_PORT_DISABLE);
    if (hc != NULL) {
        CHECK(emu_ehci_settle(&emu, hc, 5000));
        hc_lock(hc);
        CHECK(hc->ops->port_set_feature(hc, 1, TENDRIL_PORT_FEAT_INDICATOR) != TENDRIL_OK);
        CHECK(hc->ops->port_clear_feature(hc, 1, TENDRIL_PORT_FEAT_INDICATOR) != TENDRIL_OK);
        CHECK(hc->ops->port_clear_feature(hc, 1, TENDRIL_PORT_FEAT_ENABLE) == TENDRIL_OK);
        CHECK(hc->ops->port_clear_feature(hc, 2, TENDRIL_PORT_FEAT_POWER) == TENDRIL_OK);
        hc_unlock(hc);
        CHECK((emu_ehci_portsc(&emu, 2) & EMU_EHCI_PP) == 0);
        finish(hc);
    }
}

// A device unplugged in the middle of its reset, and one whose reset an
// over-current cuts short.
static void unplug_cases(void) {
    emu_ehci_init(&emu, 3);
    struct tendril_hc *hc = add(false, false, 0);
    if (hc != NULL) {
        CHECK(emu_ehci_settle(&emu, hc, 5000));
        device(&dev, TENDRIL_SPEED_HIGH);
        emu_ehci_plug(&emu, 1, &dev.device);
        while (emu.port_resets[0] == 0) {
            emu_ehci_run(&emu, hc, 1);
        }
        emu_ehci_plug(&emu, 1, NULL);
        emu_ehci_run(&emu, hc, 500);
        CHECK(tendril_hc_port_device(hc, 1) == NULL);
        // An over-current cuts a reset short.
        emu_ehci_plug(&emu, 1, &dev.device);
        size_t resets = emu.port_resets[0];
        while (emu.port_resets[0] == resets) {
            emu_ehci_run(&emu, hc, 1);
        }
        emu_ehci_over_current(&emu, 1, true);
        emu_ehci_run(&emu, hc, 300);
        emu_ehci_over_current(&emu, 1, false);
        emu_ehci_run(&emu, hc, 2000);
        CHECK(emu_ehci_settle(&emu, hc, 5000) && works(hc, 1));
        finish(hc);
    }
}

// The controller goes with a device on it and work outstanding: transfers on
// each kind of endpoint, a queue head being unlinked, a resume under way, and
// the timers that come due after. The device is taken away with the allocation
// for closing its endpoints failing, which steers clear of the fault
// hcd_ehci_bugs shows.
static void death_with_device(void) {
    for (size_t how = 0; how < 2; how++) {
        emu_ehci_init(&emu, 2);
        emu_ehci_dev_init(&dev, TENDRIL_SPEED_HIGH);
        emu_ehci_dev_add(&dev, 0, 0, 0x81, TENDRIL_ENDPOINT_XFER_BULK, 512, 0);
        emu_ehci_dev_add(&dev, 0, 0, 0x02, TENDRIL_ENDPOINT_XFER_BULK, 512, 0);
        emu_ehci_dev_add(&dev, 0, 0, 0x83, TENDRIL_ENDPOINT_XFER_INT, 64, 1);
        emu_ehci_dev_add(&dev, 0, 0, 0x84, TENDRIL_ENDPOINT_XFER_ISOC, 256, 1);
        for (size_t i = 0; i < dev.num_endpoints; i++) {
            dev.endpoints[i].ready = 0;
        }
        emu_ehci_plug(&emu, 1, &dev.device);
        uint32_t quirks = how == 1 ? TENDRIL_HC_QUIRK_EHCI_LOST_INTR : 0;
        struct tendril_hc *hc = add(false, how == 1, quirks);
        if (hc == NULL) {
            continue;
        }
        CHECK(emu_ehci_settle(&emu, hc, 5000));
        struct tendril_device *d = tendril_hc_port_device(hc, 1);
        struct tendril_interface *intf = d != NULL ? tendril_device_find_interface(d, 0) : NULL;
        if (intf == NULL || tendril_interface_num_endpoints(intf) != 4) {
            CHECK(false);
            tendril_hc_remove(hc);
            continue;
        }
        static struct tendril_transfer x[4];
        static struct tendril_iso_packet packets[8];
        for (size_t i = 0; i < 4; i++) {
            tendril_transfer_init(&x[i], tendril_interface_endpoint(intf, i));
            x[i].buffer = buf;
            x[i].length = 64;
        }
        x[3].num_iso_packets = 8;
        x[3].iso_packets = packets;
        x[3].flags = TENDRIL_XFER_ISO_ASAP;
        for (size_t i = 0; i < 8; i++) {
            packets[i].length = 8;
        }
        for (size_t i = 0; i < 4; i++) {
            CHECK(tendril_transfer_submit(&x[i]) == TENDRIL_OK);
        }
        emu_ehci_run(&emu, hc, 2);
        // One queue head being unlinked as the controller goes.
        emu.no_iaa = true;
        tendril_transfer_cancel(&x[1]);
        emu_ehci_run(&emu, hc, 1);
        if (how == 0) {
            emu.gone = true;
        } else {
            emu_ehci_fail(&emu);
            glue_fail_alloc(1);
        }
        emu_ehci_run(&emu, hc, 100);
        CHECK(tendril_transfer_done(&x[0]) && x[0].status == TENDRIL_ERR_NO_DEVICE);
        CHECK(tendril_transfer_done(&x[1]) && x[1].status != TENDRIL_OK);
        CHECK(tendril_transfer_done(&x[2]) && x[2].status == TENDRIL_ERR_NO_DEVICE);
        CHECK(tendril_transfer_done(&x[3]) && x[3].status == TENDRIL_ERR_NO_DEVICE);
        glue_fail_alloc(0);
        emu.no_iaa = false;
        if (how == 0) {
            CHECK(glue_logged("controller removed"));
            glue_fail_alloc(1);
            tendril_hc_remove(hc);
            glue_fail_alloc(0);
            continue;
        }
        // Restarted, the device is back.
        CHECK(emu_ehci_settle(&emu, hc, 5000) && tendril_hc_port_device(hc, 1) != NULL);
        emu.violations = 0;
        finish(hc);
    }
}

// A device whose interfaces repeat endpoint addresses: interface 1's own, 0x06
// to 0x0a, come after more endpoints than an array of 32 holds.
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
}

// The controller goes with a device on it whose interfaces repeat endpoint
// addresses, more endpoints than fail_everything() takes: a transfer on one it
// takes fails.
static void death_with_many_endpoints(void) {
    emu_ehci_init(&emu, 2);
    emu_ehci_dev_init(&dev, TENDRIL_SPEED_HIGH);
    many_endpoints(&dev);
    dev.endpoints[0].ready = 0;
    emu_ehci_plug(&emu, 1, &dev.device);
    struct tendril_hc *hc = add(false, false, 0);
    if (hc == NULL) {
        return;
    }
    CHECK(emu_ehci_settle(&emu, hc, 5000));
    struct tendril_device *d = tendril_hc_port_device(hc, 1);
    struct tendril_interface *intf = d != NULL ? tendril_device_find_interface(d, 0) : NULL;
    if (intf != NULL) {
        struct tendril_transfer x;
        tendril_transfer_init(&x, tendril_interface_endpoint(intf, 0));
        x.buffer = buf;
        x.length = 512;
        CHECK(tendril_transfer_submit(&x) == TENDRIL_OK);
        emu_ehci_run(&emu, hc, 2);
        emu.gone = true;
        emu_ehci_run(&emu, hc, 100);
        CHECK(tendril_transfer_done(&x) && x.status == TENDRIL_ERR_NO_DEVICE);
    }
    glue_fail_alloc(1);
    tendril_hc_remove(hc);
    glue_fail_alloc(0);
}

// A resume under way as the controller goes.
static void death_while_resuming(void) {
    emu_ehci_init(&emu, 2);
    device(&dev, TENDRIL_SPEED_HIGH);
    emu_ehci_plug(&emu, 1, &dev.device);
    struct tendril_hc *hc = add(false, false, 0);
    if (hc == NULL) {
        return;
    }
    CHECK(emu_ehci_settle(&emu, hc, 5000));
    struct tendril_device *d = tendril_hc_port_device(hc, 1);
    struct op op = { false, 0 };
    CHECK(d != NULL && finish_op(hc, &op, tendril_device_suspend(d, true, op_done, &op)) == 0);
    CHECK(emu_ehci_wake(&emu, 1));
    emu_ehci_run(&emu, hc, 2);
    emu.gone = true;
    emu_ehci_run(&emu, hc, 100);
    glue_fail_alloc(1);
    tendril_hc_remove(hc);
    glue_fail_alloc(0);
}

static const struct check_case cases[] = {
    { "start_stop", start_stop },
    { "fixed_power", fixed_power },
    { "firmware_handoff", firmware_handoff },
    { "chipset_fixes", chipset_fixes },
    { "start_failures", start_failures },
    { "allocation_failures", allocation_failures },
    { "companion_handoff", companion_handoff },
    { "no_companion", no_companion },
    { "port_suspend", port_suspend },
    { "over_current", over_current },
    { "stuck_port_reset", stuck_port_reset },
    { "interrupts", interrupts },
    { "host_system_error", host_system_error },
    { "controller_gone", controller_gone },
    { "system_sleep", system_sleep },
    { "sleep_failures", sleep_failures },
    { "port_requests", port_requests },
    { "unplug_cases", unplug_cases },
    { "death_with_device", death_with_device },
    { "death_with_many_endpoints", death_with_many_endpoints },
    { "death_while_resuming", death_while_resuming }
};

int main(int argc, char **argv) {
    size_t count = sizeof(cases) / sizeof(struct check_case);
    return check_main_iommu(argc, argv, cases, count, IOMMU);
}
