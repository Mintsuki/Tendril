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

// The UHCI driver over an emulated controller: bringing it up from firmware,
// its resets and failures, PCI and its quirks, interrupts and polling, system
// sleep, and the root ports, with devices on them and behind a hub.

// For fork() and waitpid().
#define _POSIX_C_SOURCE 200809L

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <tendril/spec.h>
#include <tendril/tendril.h>
#include <host/check.h>
#include <host/emu_uhci.h>
#include <host/glue.h>
#include <host/model.h>
#include <host/model_loop.h>

#include "../../src/core.h"

// The bus addresses the glue gives each case (see glue_iommu()).
#define IOMMU GLUE_IOMMU_LOW

// An operation that never finished.
#define NEVER (-1)

struct op {
    bool done;
    int status;
};

static struct emu_uhci emu;
static struct model_loop loop;
static struct model_loop loop2;
static struct model_hub hub;

// What the driver below saw: devices waking, and ports given up on.
static size_t woken;
static size_t ports_failed;

static void on_woke(struct tendril_device *dev) {
    (void)dev;
    woken++;
}

static void on_port_failed(
    struct tendril_hc *hc,
    struct tendril_device *parent,
    uint8_t port,
    int status
) {
    (void)hc;
    (void)parent;
    (void)port;
    (void)status;
    ports_failed++;
}

static bool probe_nothing(struct tendril_interface *intf) {
    (void)intf;
    return false;
}

static struct tendril_driver watcher = {
    .name = "watcher",
    .probe = probe_nothing,
    .device_woke = on_woke,
    .port_failed = on_port_failed
};

static void op_done(void *ctx, int status) {
    struct op *op = ctx;
    op->done = true;
    op->status = status;
}

static bool op_finished(void *ctx) {
    const struct op *op = ctx;
    return op->done;
}

// The outcome of an operation whose start returned `st`.
static int finish(struct op *op, int st) {
    if (st != TENDRIL_OK) {
        return st;
    }
    if (!emu_uhci_run_until(&emu, op_finished, op, 10000)) {
        return NEVER;
    }
    return op->status;
}

static void setup(size_t ports) {
    tendril_driver_register(&watcher);
    woken = 0;
    ports_failed = 0;
    emu_uhci_init(&emu, ports);
    model_loop_init(&loop, TENDRIL_SPEED_FULL);
    model_loop_init(&loop2, TENDRIL_SPEED_LOW);
}

// Runs the controller until its devices are up, once its root ports, which it
// polls, have been looked at.
static bool settle(void) {
    emu_uhci_run(&emu, 150);
    return emu_uhci_settle(&emu, 5000);
}

// Plugs `model` into `port` and runs the controller until it is up.
static bool plug(uint8_t port, struct model_device *model) {
    emu_uhci_plug(&emu, port, model);
    return settle();
}

// Adds the controller as set up, with `model`, if any, enumerated on port 1.
static bool start(struct model_device *model) {
    if (!CHECK(emu_uhci_add(&emu) == TENDRIL_OK)) {
        return false;
    }
    if (model == NULL) {
        return CHECK(settle());
    }
    return CHECK(plug(1, model));
}

// The emulator saw the driver keep to the rules; the controller goes.
static void stop(void) {
    CHECK(emu.toggle_errors == 0);
    CHECK(emu.protocol_errors == 0);
    CHECK(emu.bad_accesses == 0);
    emu_uhci_remove(&emu);
}

static struct tendril_device *device(uint8_t port) {
    return emu.hc != NULL ? tendril_hc_port_device(emu.hc, port) : NULL;
}

static bool xfer_finished(void *ctx) {
    return tendril_transfer_done(ctx);
}

// A GET_STATUS answered by the device.
static bool responds(struct tendril_device *dev) {
    if (dev == NULL) {
        return false;
    }
    struct tendril_transfer xfer;
    uint8_t status[2];
    tendril_transfer_init(&xfer, tendril_device_ep0(dev));
    xfer.setup.request_type = TENDRIL_DIR_IN | TENDRIL_TYPE_STANDARD | TENDRIL_RECIP_DEVICE;
    xfer.setup.request = TENDRIL_REQ_GET_STATUS;
    xfer.setup.length = tendril_le16(2);
    xfer.buffer = status;
    xfer.length = sizeof(status);
    xfer.timeout_ms = 1000;
    if (tendril_transfer_submit(&xfer) != TENDRIL_OK) {
        return false;
    }
    emu_uhci_run_until(&emu, xfer_finished, &xfer, 2000);
    return tendril_transfer_done(&xfer) && xfer.status == TENDRIL_OK && xfer.actual == 2;
}

// Controller bring-up

// Firmware left the controller running, its legacy support trapping and taking
// interrupts as SMIs, and its SOF timing calibrated.
static void firmware_handoff(void) {
    setup(2);
    emu.pci = true;
    emu.bios_running = true;
    emu.legsup = (uint16_t)(EMU_UHCI_LEGSUP_TRAPS | 0x003f);
    emu.sofmod = 0x4c;
    if (start(&loop.device)) {
        CHECK(emu.reset_seen && emu.legsup_at_reset == 0);
        CHECK(emu.legsup == EMU_UHCI_LEGSUP_PIRQ);
        CHECK((emu.pci_command & 0x0005) == 0x0005);
        uint16_t run = EMU_UHCI_CMD_RS | EMU_UHCI_CMD_CF | EMU_UHCI_CMD_MAXP;
        CHECK(emu.cmd == run && (emu.sts & EMU_UHCI_STS_HALTED) == 0);
        CHECK(emu.intr == 0 && emu.sofmod == 0x4c);
        CHECK(emu.global_resets == 1 && emu.hc_resets == 1);
        // Frame 0 runs every level of the interrupt tree, odd frames only the
        // fastest, then control with the device's endpoint 0, bulk, and the
        // queue that ends the schedule.
        CHECK(emu_uhci_queue_heads(&emu, 0) == 12);
        CHECK(emu_uhci_queue_heads(&emu, 1) == 5);
        CHECK(emu_uhci_queue_heads(&emu, 2) == 6);
        CHECK(emu_uhci_queue_heads(&emu, 8) == 8);
        CHECK(tendril_hc_num_ports(emu.hc) == 2 && tendril_hc_quirks(emu.hc) == 0);
        CHECK(glue_logged("UHCI: 2 ports"));
        CHECK(responds(device(1)));
        CHECK(emu.smis == 0);
        CHECK(emu.ports[0].short_resets == 0 && emu.ports[0].resets != 0);
    }
    stop();
    // Removal halts the controller without resetting it.
    CHECK(emu.cmd == 0 && (emu.sts & EMU_UHCI_STS_HALTED) != 0);
    CHECK(emu.global_resets == 1 && emu.hc_resets == 1);
}

// No UHCI controller takes quirks by its IDs; those added with it apply.
static void quirks(void) {
    CHECK(tendril_pci_hc_quirks(TENDRIL_HC_UHCI, 0x8086, 0x7112) == 0);
    CHECK(tendril_pci_hc_quirks(TENDRIL_HC_UHCI, 0x1106, 0x3038) == 0);
    // Without the handoff, firmware keeps taking interrupts as SMIs, but the
    // driver, scanning its schedule when polled, still sees transfers done.
    setup(2);
    emu.pci = true;
    emu.irq = true;
    emu.vendor = 0x1106;
    emu.device = 0x3038;
    emu.quirks = TENDRIL_HC_QUIRK_NO_HANDOFF;
    uint16_t firmware = (uint16_t)(EMU_UHCI_LEGSUP_PIRQ | EMU_UHCI_LEGSUP_SMI | 0x000f);
    emu.legsup = firmware;
    if (start(&loop.device)) {
        CHECK(tendril_hc_quirks(emu.hc) == TENDRIL_HC_QUIRK_NO_HANDOFF);
        CHECK(emu.legsup == firmware && emu.smis != 0);
        CHECK(responds(device(1)));
    }
    stop();
    CHECK(emu.legsup == firmware);
    // Off PCI, configuration space is left alone.
    setup(2);
    if (start(&loop.device)) {
        CHECK(responds(device(1)));
    }
    stop();
    CHECK(emu.pci_accesses == 0);
}

static size_t ports_found(size_t ports, uint16_t past) {
    setup(ports);
    emu.past_ports = past;
    size_t found = 0;
    if (CHECK(emu_uhci_add(&emu) == TENDRIL_OK)) {
        found = tendril_hc_num_ports(emu.hc);
    }
    stop();
    return found;
}

// Ports are counted by the bit that reads as one, up to eight.
static void port_count(void) {
    CHECK(ports_found(1, 0) == 1);
    CHECK(ports_found(3, 0xffff) == 3);
    CHECK(ports_found(7, 0) == 7);
    CHECK(ports_found(8, 0) == 8);
}

// A controller none of whose ports reads the bit that is always one (UHCI 1.1,
// 2.1.7 gives no port count) is turned down.
static void no_ports(void) {
    setup(0);
    CHECK(emu_uhci_add(&emu) == TENDRIL_ERR_UNSUPPORTED);
    CHECK(glue_outstanding() == 0);
}

static int add_status(void) {
    int st = emu_uhci_add(&emu);
    if (st == TENDRIL_OK) {
        emu_uhci_remove(&emu);
    }
    CHECK(glue_outstanding() == 0);
    return st;
}

static void start_failures(void) {
    // HCRESET never completes.
    setup(2);
    emu.never_reset = true;
    CHECK(add_status() == TENDRIL_ERR_TIMEOUT && glue_logged("UHCI: reset failed"));
    // The controller does not run.
    setup(2);
    emu.never_run = true;
    CHECK(add_status() == TENDRIL_ERR_TIMEOUT && glue_logged("did not start"));
    CHECK(emu.cmd == (EMU_UHCI_CMD_RS | EMU_UHCI_CMD_CF | EMU_UHCI_CMD_MAXP));
    // It does not halt for firmware, nor when removed: the resets stop it.
    setup(2);
    emu.bios_running = true;
    emu.never_halt = true;
    if (start(&loop.device)) {
        CHECK(glue_logged("did not halt"));
        CHECK(responds(device(1)));
    }
    stop();
    CHECK(glue_warnings() >= 2 && !emu.running && emu.hc_resets == 2);
    // It is gone.
    setup(2);
    emu.gone = true;
    CHECK(add_status() == TENDRIL_ERR_NO_DEVICE);
    setup(2);
    emu.pci = true;
    emu.gone = true;
    CHECK(add_status() == TENDRIL_ERR_NO_DEVICE);
}

// Each allocation of the start fails in turn, leaving nothing behind and the
// controller stopped.
static void start_allocations(void) {
    for (size_t n = 1; n < 64; n++) {
        setup(2);
        glue_reset();
        glue_iommu(IOMMU);
        glue_fail_alloc(n);
        int st = emu_uhci_add(&emu);
        glue_fail_alloc(0);
        if (st == TENDRIL_OK) {
            CHECK(n > 3);
            emu_uhci_remove(&emu);
            CHECK(glue_outstanding() == 0);
            return;
        }
        CHECK(st == TENDRIL_ERR_NO_MEMORY);
        CHECK(glue_outstanding() == 0 && !emu.running);
    }
    CHECK(false);
}

// Interrupts

static void interrupts(void) {
    setup(2);
    emu.irq = true;
    emu.pci = true;
    if (start(&loop.device)) {
        uint16_t enabled = EMU_UHCI_INTR_TIMEOUT_CRC | EMU_UHCI_INTR_IOC
                         | EMU_UHCI_INTR_SHORT;
        CHECK(emu.intr == enabled && emu.irqs != 0);
        CHECK(responds(device(1)));
        // Nothing raised: not this controller's interrupt.
        emu_uhci_run(&emu, 5);
        CHECK(!emu_uhci_irq_line(&emu) && !tendril_hc_irq(emu.hc));
        // Taken, the interrupt is masked until the controller is polled.
        struct tendril_transfer xfer;
        uint8_t status[2];
        tendril_transfer_init(&xfer, tendril_device_ep0(device(1)));
        xfer.setup.request_type = TENDRIL_DIR_IN;
        xfer.setup.request = TENDRIL_REQ_GET_STATUS;
        xfer.setup.length = tendril_le16(2);
        xfer.buffer = status;
        xfer.length = sizeof(status);
        CHECK(tendril_transfer_submit(&xfer) == TENDRIL_OK);
        for (size_t i = 0; i < 10 && !emu_uhci_irq_line(&emu); i++) {
            glue_set_now(glue_time() + 1000000);
        }
        CHECK(emu_uhci_irq_line(&emu) && tendril_hc_irq(emu.hc));
        CHECK(emu.intr == 0 && !emu_uhci_irq_line(&emu));
        tendril_hc_poll(emu.hc);
        CHECK(emu.intr == enabled && tendril_transfer_done(&xfer));
        CHECK(xfer.status == TENDRIL_OK);
    }
    stop();
}

// Failures

// A host system error, then a process error: the controller is started again
// each time, and the device enumerated anew, with the SOF timing kept.
static void system_errors(void) {
    setup(2);
    emu.sofmod = 0x3a;
    emu.pci = true;
    if (start(&loop.device)) {
        emu_uhci_fail(&emu, EMU_UHCI_STS_HSE);
        emu_uhci_run(&emu, 50);
        CHECK(glue_logged("host system error") && emu.global_resets == 2);
        CHECK(settle() && responds(device(1)));
        CHECK(emu.sofmod == 0x3a);
        emu_uhci_fail(&emu, EMU_UHCI_STS_HCPE);
        emu_uhci_run(&emu, 50);
        CHECK(glue_logged("host controller process error") && emu.global_resets == 3);
        CHECK(settle() && responds(device(1)));
        CHECK(emu.sofmod == 0x3a);
    }
    stop();
}

// The controller is taken away: it is not started again.
static void vanished(void) {
    setup(2);
    emu.irq = true;
    if (start(&loop.device)) {
        emu_uhci_vanish(&emu);
        CHECK(!tendril_hc_irq(emu.hc));
        tendril_hc_poll(emu.hc);
        CHECK(glue_logged("controller removed"));
        emu_uhci_run(&emu, 500);
        CHECK(emu.global_resets == 1 && tendril_hc_frame_number(emu.hc) == 0);
        CHECK(!tendril_hc_irq(emu.hc));
    }
    stop();
    // Taken away while a port resumes.
    setup(1);
    if (start(&loop.device)) {
        struct tendril_device *dev = device(1);
        struct op op = { false, 0 };
        CHECK(finish(&op, tendril_device_suspend(dev, false, op_done, &op)) == TENDRIL_OK);
        op.done = false;
        CHECK(tendril_device_resume(dev, op_done, &op) == TENDRIL_OK);
        emu_uhci_run(&emu, 25);
        CHECK((emu.ports[0].sc & EMU_UHCI_PORT_RD) != 0);
        emu_uhci_vanish(&emu);
        emu_uhci_run(&emu, 100);
        CHECK(glue_logged("controller removed"));
    }
    stop();
}

// The controller loses power while running, halting with no error: it is
// started again, and the device enumerated anew.
static void power_lost(void) {
    setup(2);
    if (start(&loop.device)) {
        emu_uhci_power_loss(&emu);
        emu_uhci_run(&emu, 50);
        CHECK(glue_logged("controller halted") && emu.global_resets == 2);
        CHECK(settle() && responds(device(1)));
    }
    stop();
}

// A failed controller that cannot be started again stays dead.
static void restart_fails(void) {
    setup(2);
    if (start(&loop.device)) {
        emu.never_reset = true;
        emu_uhci_fail(&emu, EMU_UHCI_STS_HSE);
        emu_uhci_run(&emu, 100);
        CHECK(glue_logged("failed to restart") && device(1) == NULL);
        emu_uhci_run(&emu, 100);
        CHECK(emu.hc_resets == 4);
    }
    stop();
}

// System sleep

static void sleep_and_wake(void) {
    for (size_t i = 0; i < 2; i++) {
        setup(2);
        emu.pci = true;
        emu.irq = i == 0;
        if (start(&loop.device)) {
            CHECK(tendril_hc_suspend(emu.hc, true) == TENDRIL_OK);
            CHECK((emu.ports[0].sc & EMU_UHCI_PORT_SUSP) != 0 && loop.device.remote_wakeup);
            CHECK((emu.cmd & EMU_UHCI_CMD_RS) == 0 && (emu.sts & EMU_UHCI_STS_HALTED) != 0);
            glue_set_now(glue_time() + 1000000000);
            CHECK(tendril_hc_resume(emu.hc) == TENDRIL_OK);
            CHECK((emu.cmd & EMU_UHCI_CMD_RS) != 0 && (emu.intr != 0) == emu.irq);
            CHECK((emu.ports[0].sc & EMU_UHCI_PORT_SUSP) == 0);
            CHECK(responds(device(1)));
        }
        stop();
    }
}

static void sleep_failures(void) {
    setup(2);
    if (start(&loop.device)) {
        // The controller does not halt: it is left running.
        emu.never_halt = true;
        CHECK(tendril_hc_suspend(emu.hc, false) == TENDRIL_ERR_TIMEOUT);
        emu.never_halt = false;
        CHECK((emu.cmd & EMU_UHCI_CMD_RS) != 0 && responds(device(1)));
        // Power lost while asleep: the controller is started again.
        CHECK(tendril_hc_suspend(emu.hc, false) == TENDRIL_OK);
        emu_uhci_power_loss(&emu);
        CHECK(tendril_hc_resume(emu.hc) == TENDRIL_OK);
        CHECK(glue_logged("lost its state") && emu.global_resets == 2);
        CHECK(settle() && responds(device(1)));
        // The configure flag lost.
        CHECK(tendril_hc_suspend(emu.hc, false) == TENDRIL_OK);
        emu.cmd &= (uint16_t)~EMU_UHCI_CMD_CF;
        CHECK(tendril_hc_resume(emu.hc) == TENDRIL_OK && emu.global_resets == 3);
        CHECK(settle() && responds(device(1)));
        // It does not run again, nor once reset.
        CHECK(tendril_hc_suspend(emu.hc, false) == TENDRIL_OK);
        emu.never_run = true;
        CHECK(tendril_hc_resume(emu.hc) == TENDRIL_ERR_TIMEOUT);
        CHECK(tendril_hc_resume(emu.hc) == TENDRIL_ERR_INVALID);
    }
    stop();
    // Taken away while asleep.
    setup(2);
    emu.pci = true;
    if (start(&loop.device)) {
        CHECK(tendril_hc_suspend(emu.hc, false) == TENDRIL_OK);
        emu_uhci_vanish(&emu);
        CHECK(tendril_hc_resume(emu.hc) == TENDRIL_ERR_NO_DEVICE);
    }
    stop();
}

// The frame number counts on past the 11-bit counter.
static void frame_number(void) {
    setup(1);
    if (start(NULL)) {
        uint32_t first = tendril_hc_frame_number(emu.hc);
        emu_uhci_run(&emu, 5000);
        uint32_t later = tendril_hc_frame_number(emu.hc);
        CHECK(later - first >= 4990 && later - first <= 5010);
        CHECK((later & 0x7ff) == emu.frnum);
    }
    stop();
}

// Root ports

static void speeds(void) {
    setup(2);
    if (start(&loop.device)) {
        CHECK(plug(2, &loop2.device));
        CHECK(tendril_device_speed(device(1)) == TENDRIL_SPEED_FULL);
        CHECK(tendril_device_speed(device(2)) == TENDRIL_SPEED_LOW);
        CHECK(responds(device(1)) && responds(device(2)));
        // Unplugged and plugged back.
        emu_uhci_plug(&emu, 2, NULL);
        emu_uhci_run(&emu, 500);
        CHECK(device(2) == NULL);
        CHECK(plug(2, &loop2.device) && responds(device(2)));
    }
    stop();
}

// Ports slow to enable, and resets that raise change bits.
static void slow_enable(void) {
    setup(2);
    emu.ports[0].enable_ignores = 1;
    emu.ports[1].enable_ignores = 3;
    emu.ports[1].reset_changes = true;
    if (start(&loop.device)) {
        CHECK(plug(2, &loop2.device));
        CHECK(responds(device(1)) && responds(device(2)));
        CHECK(emu.ports[0].enable_ignores == 0 && emu.ports[1].enable_ignores == 0);
    }
    stop();
}

// A port that never enables, and one whose reset never ends: the device is
// given up on.
static void never_enabled(void) {
    setup(2);
    emu.ports[0].enable_ignores = 1000;
    emu.ports[1].pr_stuck = true;
    if (start(&loop.device)) {
        emu_uhci_plug(&emu, 2, &loop2.device);
        emu_uhci_run(&emu, 15000);
        CHECK(device(1) == NULL && device(2) == NULL);
        CHECK(ports_failed == 2 && glue_logged("port not enabled"));
    }
    stop();
}

// A device that answers nothing at the default address is given up on, its
// port disabled unless the quirk says not to.
static void given_up(void) {
    struct emu_uhci_fault fault = {
        EMU_UHCI_FAULT_STALL, 0, 0, EMU_UHCI_PID_SETUP, 0, 0, 0
    };
    for (size_t i = 0; i < 2; i++) {
        setup(2);
        emu.quirks = i == 0 ? 0 : TENDRIL_HC_QUIRK_NO_PORT_DISABLE;
        emu_uhci_fault(&emu, &fault);
        if (start(NULL)) {
            emu_uhci_plug(&emu, 1, &loop.device);
            emu_uhci_run(&emu, 10000);
            CHECK(device(1) == NULL && ports_failed == 1);
            bool enabled = (emu.ports[0].sc & EMU_UHCI_PORT_PE) != 0;
            CHECK(enabled == (i == 1));
        }
        stop();
    }
}

static bool port_resetting(void *ctx) {
    const struct emu_uhci_port *p = ctx;
    return p->resets != 0;
}

// The device leaves while its port resets.
static void unplugged_in_reset(void) {
    setup(1);
    if (start(NULL)) {
        emu_uhci_plug(&emu, 1, &loop.device);
        CHECK(emu_uhci_run_until(&emu, port_resetting, &emu.ports[0], 2000));
        emu_uhci_run(&emu, 100);
        emu_uhci_plug(&emu, 1, NULL);
        emu_uhci_run(&emu, 2000);
        CHECK(device(1) == NULL && ports_failed == 0);
        CHECK(plug(1, &loop.device) && responds(device(1)));
    }
    stop();
}

// The port is disabled under the device, which is attached again.
static void port_error(void) {
    setup(1);
    if (start(&loop.device)) {
        size_t resets = emu.ports[0].resets;
        emu_uhci_port_error(&emu, 1);
        emu_uhci_run(&emu, 300);
        CHECK(glue_logged("port error"));
        CHECK(settle() && device(1) != NULL && emu.ports[0].resets > resets);
        CHECK(responds(device(1)));
    }
    stop();
}

static void selective_suspend(void) {
    setup(2);
    if (start(&loop.device)) {
        struct tendril_device *dev = device(1);
        struct op op = { false, 0 };
        CHECK(finish(&op, tendril_device_suspend(dev, false, op_done, &op)) == TENDRIL_OK);
        CHECK((emu.ports[0].sc & EMU_UHCI_PORT_SUSP) != 0 && tendril_device_suspended(dev));
        // Not allowed to wake the host.
        CHECK(!emu_uhci_wake(&emu, 1) && !emu_uhci_wake(&emu, 2));
        op.done = false;
        CHECK(finish(&op, tendril_device_resume(dev, op_done, &op)) == TENDRIL_OK);
        CHECK((emu.ports[0].sc & (EMU_UHCI_PORT_SUSP | EMU_UHCI_PORT_RD)) == 0);
        CHECK(!tendril_device_suspended(dev) && responds(dev));
        // Resume Detect that never clears after the EOP.
        emu.rd_stuck = true;
        op.done = false;
        CHECK(finish(&op, tendril_device_suspend(dev, false, op_done, &op)) == TENDRIL_OK);
        op.done = false;
        CHECK(finish(&op, tendril_device_resume(dev, op_done, &op)) == TENDRIL_OK);
        CHECK(responds(dev));
    }
    stop();
}

static void remote_wakeup(void) {
    setup(2);
    if (start(&loop.device)) {
        CHECK(plug(2, &loop2.device));
        struct tendril_device *dev = device(1);
        struct tendril_device *other = device(2);
        struct op op = { false, 0 };
        CHECK(finish(&op, tendril_device_suspend(dev, true, op_done, &op)) == TENDRIL_OK);
        op.done = false;
        CHECK(finish(&op, tendril_device_suspend(other, true, op_done, &op)) == TENDRIL_OK);
        CHECK(loop.device.remote_wakeup && emu_uhci_wake(&emu, 1));
        emu_uhci_run(&emu, 300);
        CHECK(!tendril_device_suspended(dev) && woken == 1 && responds(dev));
        CHECK(tendril_device_suspended(other));
        // Both at once.
        op.done = false;
        CHECK(finish(&op, tendril_device_suspend(dev, true, op_done, &op)) == TENDRIL_OK);
        CHECK(emu_uhci_wake(&emu, 1) && emu_uhci_wake(&emu, 2));
        emu_uhci_run(&emu, 300);
        CHECK(!tendril_device_suspended(dev) && !tendril_device_suspended(other));
        CHECK(woken == 3 && responds(dev) && responds(other));
    }
    stop();
}

// The devices sleep with the system, and one wakes it.
static void wake_from_sleep(void) {
    setup(1);
    if (start(&loop.device)) {
        CHECK(tendril_hc_suspend(emu.hc, true) == TENDRIL_OK);
        CHECK(emu_uhci_wake(&emu, 1));
        CHECK(tendril_hc_resume(emu.hc) == TENDRIL_OK);
        emu_uhci_run(&emu, 300);
        CHECK(!tendril_device_suspended(device(1)) && responds(device(1)));
    }
    stop();
}

// Runs the controller a millisecond at a time until port `port`'s register is
// read `count` times or more in one; whether it was within `ms`.
static bool run_until_reads(uint8_t port, size_t count, size_t ms) {
    for (size_t i = 0; i < ms; i++) {
        size_t before = emu.ports[port - 1].reads;
        emu_uhci_run(&emu, 1);
        if (emu.ports[port - 1].reads - before >= count) {
            return true;
        }
    }
    return false;
}

static void wake_races(void) {
    setup(1);
    if (start(&loop.device)) {
        struct tendril_device *dev = device(1);
        struct op op = { false, 0 };
        // The system sleeps just after the driver began a resume the device
        // signalled: the resume goes on once the controller is back.
        CHECK(finish(&op, tendril_device_suspend(dev, true, op_done, &op)) == TENDRIL_OK);
        CHECK(emu_uhci_wake(&emu, 1));
        CHECK(run_until_reads(1, 3, 200));
        CHECK(tendril_hc_suspend(emu.hc, true) == TENDRIL_OK);
        emu_uhci_run(&emu, 150);
        CHECK((emu.ports[0].sc & EMU_UHCI_PORT_SUSP) != 0);
        CHECK(tendril_hc_resume(emu.hc) == TENDRIL_OK);
        emu_uhci_run(&emu, 200);
        CHECK(!tendril_device_suspended(dev) && woken == 1 && responds(dev));
        // A wakeup seen as the controller comes back, which ends while the
        // port is busy with a resume asked for meanwhile: the change waits for
        // the ports to be looked at.
        op.done = false;
        CHECK(finish(&op, tendril_device_suspend(dev, true, op_done, &op)) == TENDRIL_OK);
        CHECK(tendril_hc_suspend(emu.hc, true) == TENDRIL_OK);
        CHECK(run_until_reads(1, 1, 200));
        emu_uhci_run(&emu, 78);
        CHECK(emu_uhci_wake(&emu, 1));
        CHECK(tendril_hc_resume(emu.hc) == TENDRIL_OK);
        op.done = false;
        CHECK(finish(&op, tendril_device_resume(dev, op_done, &op)) == TENDRIL_OK);
        CHECK(!tendril_device_suspended(dev) && responds(dev));
    }
    stop();
}

// The system sleeps for less than the resume signalling a device's wakeup
// began, which goes on being timed once the controller is back.
static void short_sleep(void) {
    setup(1);
    if (start(&loop.device)) {
        struct tendril_device *dev = device(1);
        struct op op = { false, 0 };
        CHECK(finish(&op, tendril_device_suspend(dev, true, op_done, &op)) == TENDRIL_OK);
        CHECK(emu_uhci_wake(&emu, 1));
        CHECK(run_until_reads(1, 3, 200));
        CHECK(tendril_hc_suspend(emu.hc, false) == TENDRIL_OK);
        CHECK(tendril_hc_resume(emu.hc) == TENDRIL_OK);
        emu_uhci_run(&emu, 300);
        CHECK((emu.ports[0].sc & (EMU_UHCI_PORT_SUSP | EMU_UHCI_PORT_RD)) == 0);
        CHECK(!tendril_device_suspended(dev) && woken == 1 && responds(dev));
    }
    stop();
}

// A hub with a full-speed and a low-speed device behind it, and a high-speed
// one that a UHCI controller cannot drive.
static void behind_hub(void) {
    static struct model_loop fast;
    setup(1);
    model_hub_init(&hub, 4, TENDRIL_SPEED_FULL);
    model_loop_init(&fast, TENDRIL_SPEED_HIGH);
    model_hub_plug(&hub, 1, &loop.device);
    model_hub_plug(&hub, 2, &loop2.device);
    if (start(&hub.device)) {
        struct tendril_device *dev = device(1);
        CHECK(dev != NULL && tendril_device_num_ports(dev) == 4);
        struct tendril_device *full = tendril_device_child(dev, 1);
        struct tendril_device *low = tendril_device_child(dev, 2);
        CHECK(responds(full) && responds(low));
        CHECK(tendril_device_speed(low) == TENDRIL_SPEED_LOW);
        model_hub_plug(&hub, 3, &fast.device);
        emu_uhci_run(&emu, 10000);
        CHECK(tendril_device_child(dev, 3) == NULL && ports_failed == 1);
        CHECK(responds(full));
    }
    stop();
}

// Operations

static struct tendril_async async;
static size_t asyncs;

static void async_done(struct tendril_work *work) {
    (void)work;
    asyncs++;
}

// What the core never asks of a root port, and states it never puts one in,
// asked of the driver directly.
static void port_operations(void) {
    setup(2);
    if (start(&loop.device)) {
        struct tendril_hc *hc = emu.hc;
        const struct tendril_hcd_ops *ops = hc->ops;
        hc_lock(hc);
        CHECK(ops->port_set_feature(hc, 2, TENDRIL_PORT_FEAT_POWER) == TENDRIL_OK);
        CHECK(ops->port_set_feature(hc, 2, TENDRIL_PORT_FEAT_INDICATOR) != TENDRIL_OK);
        CHECK(ops->port_clear_feature(hc, 2, TENDRIL_PORT_FEAT_POWER) == TENDRIL_OK);
        CHECK(ops->port_clear_feature(hc, 2, TENDRIL_PORT_FEAT_C_OVER_CURRENT) == TENDRIL_OK);
        CHECK(ops->port_clear_feature(hc, 2, TENDRIL_PORT_FEAT_INDICATOR) != TENDRIL_OK);
        // Resuming a port that is not suspended does nothing.
        CHECK(ops->port_clear_feature(hc, 1, TENDRIL_PORT_FEAT_SUSPEND) == TENDRIL_OK);
        CHECK((emu.ports[0].sc & EMU_UHCI_PORT_RD) == 0);
        // Disabled, and enabled again.
        CHECK(ops->port_clear_feature(hc, 1, TENDRIL_PORT_FEAT_ENABLE) == TENDRIL_OK);
        CHECK((emu.ports[0].sc & EMU_UHCI_PORT_PE) == 0);
        CHECK(ops->port_set_feature(hc, 1, TENDRIL_PORT_FEAT_ENABLE) == TENDRIL_OK);
        CHECK((emu.ports[0].sc & EMU_UHCI_PORT_PE) != 0);
        hc_unlock(hc);
        CHECK(responds(device(1)));

        // The device signals a wakeup just as the host resumes it: the resume
        // under way goes on.
        struct op op = { false, 0 };
        struct tendril_device *dev = device(1);
        CHECK(finish(&op, tendril_device_suspend(dev, true, op_done, &op)) == TENDRIL_OK);
        CHECK(emu_uhci_wake(&emu, 1));
        struct tendril_port_status st;
        hc_lock(hc);
        ops->port_status(hc, 1, &st);
        CHECK(ops->port_clear_feature(hc, 1, TENDRIL_PORT_FEAT_SUSPEND) == TENDRIL_OK);
        hc_unlock(hc);
        emu_uhci_run(&emu, 300);
        CHECK(!tendril_device_suspended(dev) && responds(dev));

        // The port looked at again early in its enable phase.
        emu.ports[1].enable_ignores = 1000;
        emu_uhci_plug(&emu, 2, &loop2.device);
        CHECK(emu_uhci_run_until(&emu, port_resetting, &emu.ports[1], 2000));
        for (size_t i = 0; i < 300; i++) {
            hc_lock(hc);
            ops->port_status(hc, 2, &st);
            hc_unlock(hc);
            glue_set_now(glue_time() + 1000000);
        }
        CHECK((st.status & TENDRIL_PORT_STAT_RESET) != 0);
        emu.ports[1].enable_ignores = 0;
        emu_uhci_plug(&emu, 2, NULL);
        emu_uhci_run(&emu, 3000);

        // Endpoint 0's toggle is not reset under a transfer queued on it.
        struct tendril_transfer xfer;
        tendril_transfer_init(&xfer, tendril_device_ep0(dev));
        xfer.setup.request_type = TENDRIL_DIR_IN | TENDRIL_TYPE_VENDOR;
        xfer.setup.request = MODEL_LOOP_NEVER;
        xfer.timeout_ms = 50;
        CHECK(tendril_transfer_submit(&xfer) == TENDRIL_OK);
        tendril_async_init(&async, async_done);
        asyncs = 0;
        hc_lock(hc);
        CHECK(ops->endpoint_reset(hc, tendril_device_ep0(dev), &async) == TENDRIL_OK);
        hc_unlock(hc);
        CHECK(emu_uhci_run_until(&emu, xfer_finished, &xfer, 1000));
        CHECK(xfer.status == TENDRIL_ERR_TIMEOUT && asyncs == 1);

        // An endpoint the controller never opened takes no transfer.
        struct tendril_endpoint closed;
        memset(&closed, 0, sizeof(struct tendril_endpoint));
        closed.dev = dev;
        closed.type = TENDRIL_ENDPOINT_XFER_BULK;
        list_init(&closed.transfers);
        tendril_transfer_init(&xfer, &closed);
        hc_lock(hc);
        CHECK(ops->submit(hc, &xfer) == TENDRIL_ERR_INVALID);
        hc_unlock(hc);
    }
    stop();
}

static const struct check_case cases[] = {
    { "firmware_handoff", firmware_handoff },
    { "quirks", quirks },
    { "port_count", port_count },
    { "no_ports", no_ports },
    { "start_failures", start_failures },
    { "start_allocations", start_allocations },
    { "interrupts", interrupts },
    { "system_errors", system_errors },
    { "vanished", vanished },
    { "power_lost", power_lost },
    { "restart_fails", restart_fails },
    { "sleep_and_wake", sleep_and_wake },
    { "sleep_failures", sleep_failures },
    { "frame_number", frame_number },
    { "speeds", speeds },
    { "slow_enable", slow_enable },
    { "never_enabled", never_enabled },
    { "given_up", given_up },
    { "unplugged_in_reset", unplugged_in_reset },
    { "port_error", port_error },
    { "selective_suspend", selective_suspend },
    { "remote_wakeup", remote_wakeup },
    { "wake_from_sleep", wake_from_sleep },
    { "wake_races", wake_races },
    { "short_sleep", short_sleep },
    { "behind_hub", behind_hub },
    { "port_operations", port_operations }
};

int main(int argc, char **argv) {
    size_t count = sizeof(cases) / sizeof(struct check_case);
    return check_main_iommu(argc, argv, cases, count, IOMMU);
}
