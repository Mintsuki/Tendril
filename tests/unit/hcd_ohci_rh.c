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

// The OHCI driver's root hub: power switching of every kind, over-currents per
// port and for the whole hub, port errors, suspend, resume, and remote wakeup,
// and ports given up on.

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <tendril/tendril.h>
#include <host/check.h>
#include <host/emu_ohci.h>
#include <host/glue.h>
#include <host/model.h>
#include <host/model_loop.h>

// The bus addresses the glue gives each case (see glue_iommu()).
#define IOMMU GLUE_IOMMU_LOW

#define NEVER (-1)

struct op {
    bool done;
    int status;
};

static struct emu_ohci emu;
static struct model_loop loop;

static void op_done(void *ctx, int status) {
    struct op *op = ctx;
    op->done = true;
    op->status = status;
}

static bool op_finished(void *ctx) {
    const struct op *op = ctx;
    return op->done;
}

static int finish(struct op *op, int st) {
    if (st != TENDRIL_OK) {
        return st;
    }
    if (!emu_ohci_run_until(&emu, op_finished, op, 10000)) {
        return NEVER;
    }
    return op->status;
}

// The emulator of two ports whose root hub is `rh_a` and `rh_b`, with the
// loopback device on `port`.
static void setup(uint32_t rh_a, uint32_t rh_b, uint8_t port) {
    emu_ohci_init(&emu, 2);
    emu.rh_a = rh_a;
    emu.rh_b = rh_b;
    model_loop_init(&loop, TENDRIL_SPEED_FULL);
    emu_ohci_plug(&emu, port, &loop.device);
}

static bool add_with(struct tendril_hc_config *config) {
    if (!CHECK(emu_ohci_add(&emu, config) == TENDRIL_OK)) {
        return false;
    }
    CHECK(emu_ohci_settle(&emu, 10000));
    return true;
}

static bool add(void) {
    struct tendril_hc_config config = { 0 };
    return add_with(&config);
}

static void stop(void) {
    emu_ohci_remove(&emu);
    CHECK(emu.faults == 0);
    CHECK(emu.toggle_errors == 0);
}

#define PORT_1 ((uint32_t)1 << 17)
#define PORT_2 ((uint32_t)1 << 18)

// Ports switched together, one by one, some each way, not at all, and left on
// by firmware.
static void power_switching(void) {
    struct {
        uint32_t rh_a;
        uint32_t rh_b;
        uint8_t port;
        bool powered;
    } layouts[] = {
        { 2 | EMU_OHCI_OCPM | EMU_OHCI_POTPGT(50), 0, 1, false },
        { 2 | EMU_OHCI_PSM | EMU_OHCI_OCPM, PORT_1 | PORT_2, 2, false },
        { 2 | EMU_OHCI_PSM | EMU_OHCI_OCPM, PORT_1, 2, false },
        { 2 | EMU_OHCI_PSM | EMU_OHCI_OCPM, PORT_1, 1, true },
        { 2 | EMU_OHCI_NPS, 0, 1, false },
        { 2 | EMU_OHCI_NPS, 0, 2, true }
    };
    for (size_t i = 0; i < sizeof(layouts) / sizeof(layouts[0]); i++) {
        setup(layouts[i].rh_a, layouts[i].rh_b, layouts[i].port);
        emu.boot_powered = layouts[i].powered;
        // Without power switching, ports that read unpowered are on all the
        // same.
        emu.nps_reads_off = (layouts[i].rh_a & EMU_OHCI_NPS) != 0 && layouts[i].port == 2;
        if (add()) {
            CHECK(tendril_hc_port_device(emu.hc, layouts[i].port) != NULL);
            CHECK(tendril_hc_num_ports(emu.hc) == 2);
        }
        stop();
    }
}

// An over-current on a port, reported there: the device goes, and comes back
// once the port has power again.
static void over_current_port(void) {
    setup(2 | EMU_OHCI_PSM | EMU_OHCI_OCPM, PORT_1 | PORT_2, 1);
    if (add()) {
        emu_ohci_over_current(&emu, 1, true);
        emu_ohci_run(&emu, 2500);
        CHECK(tendril_hc_port_device(emu.hc, 1) == NULL);
        CHECK(glue_logged("over-current"));
        emu_ohci_over_current(&emu, 1, false);
        emu_ohci_run(&emu, 2000);
        CHECK(emu_ohci_settle(&emu, 10000));
        CHECK(emu.ports[0].powered && tendril_hc_port_device(emu.hc, 1) != NULL);
    }
    stop();
}

// One for the whole root hub, in HcRhStatus, ports switched together.
static void over_current_global(void) {
    setup(2, 0, 1);
    if (add()) {
        emu_ohci_over_current(&emu, 1, true);
        emu_ohci_run(&emu, 2500);
        CHECK(tendril_hc_port_device(emu.hc, 1) == NULL);
        emu_ohci_over_current(&emu, 1, false);
        emu_ohci_run(&emu, 2000);
        CHECK(emu_ohci_settle(&emu, 10000));
        CHECK(tendril_hc_port_device(emu.hc, 1) != NULL);
    }
    stop();
    // A root hub without over-current protection reports none.
    setup(2 | EMU_OHCI_NOCP, 0, 1);
    if (add()) {
        emu_ohci_over_current(&emu, 1, true);
        emu_ohci_run(&emu, 1000);
        CHECK(tendril_hc_port_device(emu.hc, 1) != NULL);
    }
    stop();
}

// The port disables itself: the device is attached again.
static void port_error(void) {
    setup(2 | EMU_OHCI_PSM | EMU_OHCI_OCPM, PORT_1 | PORT_2, 1);
    if (add()) {
        emu_ohci_port_error(&emu, 1);
        emu_ohci_run(&emu, 100);
        CHECK(glue_logged("port error"));
        CHECK(emu_ohci_settle(&emu, 10000));
        CHECK(tendril_hc_port_device(emu.hc, 1) != NULL);
    }
    stop();
}

// Suspend and resume of the device on a port, and its remote wakeup.
static void suspend_resume(void) {
    setup(2 | EMU_OHCI_PSM | EMU_OHCI_OCPM, PORT_1 | PORT_2, 1);
    if (add()) {
        struct tendril_device *dev = tendril_hc_port_device(emu.hc, 1);
        if (dev != NULL) {
            struct op op = { false, 0 };
            CHECK(finish(&op, tendril_device_suspend(dev, false, op_done, &op)) == TENDRIL_OK);
            CHECK(emu.ports[0].suspended && tendril_device_suspended(dev));
            CHECK(!emu_ohci_wake(&emu, 1));
            op.done = false;
            CHECK(finish(&op, tendril_device_resume(dev, op_done, &op)) == TENDRIL_OK);
            CHECK(!emu.ports[0].suspended && !tendril_device_suspended(dev));
            op.done = false;
            CHECK(finish(&op, tendril_device_suspend(dev, true, op_done, &op)) == TENDRIL_OK);
            CHECK(loop.device.remote_wakeup);
            CHECK(emu_ohci_wake(&emu, 1));
            emu_ohci_run(&emu, 500);
            CHECK(!tendril_device_suspended(dev));
        }
    }
    stop();
}

// A device that never answers is given up on, its port disabled, but for a
// controller whose ports must not be.
static void give_up(void) {
    for (size_t quirk = 0; quirk < 2; quirk++) {
        setup(2 | EMU_OHCI_PSM | EMU_OHCI_OCPM, PORT_1 | PORT_2, 1);
        emu_ohci_inject(&emu, 0, 0, EMU_OHCI_CC_STALL, 0, 100000);
        struct tendril_hc_config config = { 0 };
        config.quirks = quirk != 0 ? TENDRIL_HC_QUIRK_NO_PORT_DISABLE : 0;
        if (add_with(&config)) {
            emu_ohci_run(&emu, 5000);
            CHECK(glue_logged("giving up"));
            CHECK(tendril_hc_port_device(emu.hc, 1) == NULL);
            CHECK(emu.ports[0].enabled == (quirk != 0));
        }
        stop();
    }
}

// A port switched by the global switch in per-port mode is powered again
// through it after an over-current; a port reset that outlasts the driver's
// wait still reads as one.
static void mixed_power(void) {
    setup(2 | EMU_OHCI_PSM | EMU_OHCI_OCPM, PORT_1, 2);
    emu.port_reset_ms = 250;
    if (add()) {
        CHECK(tendril_hc_port_device(emu.hc, 2) != NULL);
        emu_ohci_over_current(&emu, 2, true);
        emu_ohci_run(&emu, 2500);
        emu_ohci_over_current(&emu, 2, false);
        emu_ohci_run(&emu, 2000);
        CHECK(emu_ohci_settle(&emu, 10000));
        CHECK(emu.ports[1].powered && tendril_hc_port_device(emu.hc, 2) != NULL);
    }
    stop();
}

// A root hub whose HcRhDescriptorA keeps reading no ports: the controller is
// turned down.
static void no_ports(void) {
    setup(2 | EMU_OHCI_PSM | EMU_OHCI_OCPM, PORT_1 | PORT_2, 1);
    emu.ndp_zero_reads = 100;
    struct tendril_hc_config config = { 0 };
    CHECK(emu_ohci_add(&emu, &config) == TENDRIL_ERR_UNSUPPORTED);
    stop();
}

// A root port resets for the 50 ms of USB 2.0 7.1.7.5 (TDRSTR), in resets of
// the controller's 10 ms.
static void root_reset_length(void) {
    setup(2 | EMU_OHCI_PSM | EMU_OHCI_OCPM, PORT_1 | PORT_2, 1);
    if (add()) {
        CHECK(emu.ports[0].resets * 10 >= 50);
    }
    stop();
}

static const struct check_case cases[] = {
    { "power_switching", power_switching },
    { "over_current_port", over_current_port },
    { "over_current_global", over_current_global },
    { "port_error", port_error },
    { "suspend_resume", suspend_resume },
    { "give_up", give_up },
    { "mixed_power", mixed_power },
    { "root_reset_length", root_reset_length },
    { "no_ports", no_ports }
};

int main(int argc, char **argv) {
    size_t count = sizeof(cases) / sizeof(struct check_case);
    return check_main_iommu(argc, argv, cases, count, IOMMU);
}
