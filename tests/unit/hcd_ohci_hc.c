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

// The OHCI driver's hold on the controller: taking it from firmware, starts
// that fail, interrupts, failures with restarts, a controller that goes away,
// system sleep, and its PCI side.

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <tendril/spec.h>
#include <tendril/tendril.h>
#include <host/check.h>
#include <host/emu_ohci.h>
#include <host/glue.h>
#include <host/model_loop.h>

// The bus addresses the glue gives each case (see glue_iommu()).
#define IOMMU GLUE_IOMMU_LOW

#define NEVER (-1)

static struct emu_ohci emu;
static struct model_loop loop;

static bool xfer_finished(void *ctx) {
    return tendril_transfer_done(ctx);
}

static int wait_xfer(struct tendril_transfer *xfer) {
    if (!emu_ohci_run_until(&emu, xfer_finished, xfer, 10000)) {
        return NEVER;
    }
    return xfer->status;
}

// The emulator with the loopback device on root port 1, as `boot_control` has
// firmware leave it.
static void setup(uint32_t boot_control) {
    emu_ohci_init(&emu, 2);
    emu.boot_control = boot_control;
    model_loop_init(&loop, TENDRIL_SPEED_FULL);
    emu_ohci_plug(&emu, 1, &loop.device);
}

static struct tendril_device *add_with(struct tendril_hc_config *config) {
    if (!CHECK(emu_ohci_add(&emu, config) == TENDRIL_OK)) {
        return NULL;
    }
    CHECK(emu_ohci_settle(&emu, 10000));
    struct tendril_device *dev = tendril_hc_port_device(emu.hc, 1);
    CHECK(dev != NULL);
    return dev;
}

static struct tendril_device *add(void) {
    struct tendril_hc_config config = { 0 };
    return add_with(&config);
}

static void stop(void) {
    emu_ohci_remove(&emu);
    CHECK(emu.faults == 0);
    CHECK(emu.toggle_errors == 0);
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
    const struct op *op = ctx;
    return op->done;
}

// The loopback device's bulk endpoint of direction `dir`, once its interface
// is in alternate setting 1.
static struct tendril_endpoint *bulk(struct tendril_device *dev, int dir) {
    struct tendril_interface *intf = tendril_device_find_interface(dev, 0);
    if (intf == NULL) {
        return NULL;
    }
    if (tendril_interface_num_endpoints(intf) == 0) {
        // Static, as it may complete after a wait that gave up.
        static struct op op;
        op.done = false;
        if (tendril_interface_set_alt(intf, 1, op_done, &op) != TENDRIL_OK) {
            return NULL;
        }
        if (!emu_ohci_run_until(&emu, op_finished, &op, 10000) || op.status != TENDRIL_OK) {
            return NULL;
        }
    }
    return tendril_interface_find_endpoint(intf, TENDRIL_ENDPOINT_XFER_BULK, dir);
}

// A bulk IN transfer of 64 bytes, submitted.
static bool bulk_in(struct tendril_device *dev, struct tendril_transfer *xfer, uint8_t *buf) {
    struct tendril_endpoint *ep = bulk(dev, TENDRIL_DIR_IN);
    if (ep == NULL) {
        return false;
    }
    tendril_transfer_init(xfer, ep);
    xfer->buffer = buf;
    xfer->length = 64;
    return tendril_transfer_submit(xfer) == TENDRIL_OK;
}

// SMM gives the controller up once asked.
static void smm_handoff(void) {
    setup(EMU_OHCI_IR | EMU_OHCI_HCFS_OPERATIONAL);
    emu.revision |= 0x100;
    if (add() != NULL) {
        CHECK((emu.control & EMU_OHCI_IR) == 0);
        CHECK(!glue_logged("SMM did not release"));
    }
    stop();
}

// SMM keeps it: the driver waits, then takes it anyway.
static void smm_keeps(void) {
    setup(EMU_OHCI_IR | EMU_OHCI_HCFS_OPERATIONAL);
    emu.smm = EMU_OHCI_SMM_KEEP;
    if (add() != NULL) {
        CHECK(glue_logged("SMM did not release"));
    }
    stop();
}

// Told not to ask SMM, the driver takes it at once.
static void smm_skipped(void) {
    setup(EMU_OHCI_IR | EMU_OHCI_HCFS_OPERATIONAL);
    emu.smm = EMU_OHCI_SMM_KEEP;
    struct tendril_hc_config config = { 0 };
    config.quirks = TENDRIL_HC_QUIRK_NO_HANDOFF;
    if (add_with(&config) != NULL) {
        CHECK(!glue_logged("SMM did not release"));
        CHECK(tendril_hc_quirks(emu.hc) == TENDRIL_HC_QUIRK_NO_HANDOFF);
    }
    stop();
}

// A firmware driver left it running, suspended, or resuming.
static void firmware_states(void) {
    static const uint32_t states[] = {
        EMU_OHCI_HCFS_OPERATIONAL, EMU_OHCI_HCFS_SUSPEND, EMU_OHCI_HCFS_RESUME
    };
    for (size_t i = 0; i < sizeof(states) / sizeof(uint32_t); i++) {
        setup(states[i] | EMU_OHCI_RWC);
        if (add() != NULL) {
            CHECK((emu.control & EMU_OHCI_RWC) != 0);
            CHECK((emu.control & EMU_OHCI_HCFS_MASK) == EMU_OHCI_HCFS_OPERATIONAL);
        }
        stop();
    }
}

// Starts that go wrong: a reset that never ends, a controller not there, one
// that goes at every point of its start, and registers left odd.
static void start_failures(void) {
    struct tendril_hc_config config = { 0 };
    setup(EMU_OHCI_HCFS_RESET);
    emu.hcr_stuck = true;
    CHECK(emu_ohci_add(&emu, &config) == TENDRIL_ERR_TIMEOUT && emu.hc == NULL);
    setup(EMU_OHCI_HCFS_RESET);
    emu.gone = true;
    CHECK(emu_ohci_add(&emu, &config) == TENDRIL_ERR_NO_DEVICE && emu.hc == NULL);
    for (size_t n = 1; n < 400; n++) {
        setup(EMU_OHCI_HCFS_RESET);
        emu.gone_after = n;
        if (emu_ohci_add(&emu, &config) == TENDRIL_OK) {
            emu_ohci_run(&emu, 100);
            emu_ohci_remove(&emu);
        }
        CHECK(glue_outstanding() == 0);
        if (!emu.gone) {
            break;
        }
    }
    // An interval of 0 is taken as the default; ports that show only later.
    setup(EMU_OHCI_HCFS_RESET);
    emu.boot_fm_interval = 0;
    emu.ndp_zero_reads = 3;
    if (add() != NULL) {
        CHECK((emu.fm_interval & 0x3fff) == 11999);
        CHECK(tendril_hc_num_ports(emu.hc) == 2);
    }
    stop();
    // So is one too short for a frame to hold a packet of 1023 bytes, which
    // would leave FSLargestDataPacket negative, 0, or short of it; a longer
    // one is kept.
    static const uint32_t intervals[][2] = {
        { 100, 11999 }, { 210, 11999 }, { 211, 11999 }, { 9757, 11999 }, { 9758, 9758 },
        { 12002, 12002 }
    };
    for (size_t i = 0; i < sizeof(intervals) / sizeof(intervals[0]); i++) {
        setup(EMU_OHCI_HCFS_RESET);
        emu.boot_fm_interval = intervals[i][0];
        if (add() != NULL) {
            uint32_t fi = intervals[i][1];
            CHECK((emu.fm_interval & 0x3fff) == fi);
            CHECK((emu.fm_interval >> 16 & 0x7fff) == (fi - 210) * 6 / 7);
            CHECK((emu.fm_interval & 0x80000000) != 0);
        }
        stop();
    }
}

// Interrupts route completions and port changes, and the driver claims only
// its own.
static void irq_mode(void) {
    setup(EMU_OHCI_HCFS_RESET);
    struct tendril_hc_config config = { 0 };
    config.irq = true;
    struct tendril_device *dev = add_with(&config);
    if (dev != NULL) {
        CHECK(emu.irqs != 0);
        static uint8_t buf[64];
        struct tendril_transfer xfer;
        CHECK(bulk_in(dev, &xfer, buf));
        uint8_t data[64] = { 1, 2, 3 };
        struct tendril_transfer out;
        tendril_transfer_init(&out, bulk(dev, TENDRIL_DIR_OUT));
        out.buffer = data;
        out.length = sizeof(data);
        CHECK(tendril_transfer_submit(&out) == TENDRIL_OK);
        CHECK(wait_xfer(&out) == TENDRIL_OK);
        CHECK(wait_xfer(&xfer) == TENDRIL_OK && buf[2] == 3);
        emu_ohci_run(&emu, 10);
        emu.status = 0;
        CHECK(!tendril_hc_irq(emu.hc));
        emu_ohci_plug(&emu, 1, NULL);
        emu_ohci_run(&emu, 1000);
        CHECK(tendril_hc_port_device(emu.hc, 1) == NULL);
        emu_ohci_plug(&emu, 1, &loop.device);
        CHECK(emu_ohci_settle(&emu, 10000));
        CHECK(tendril_hc_port_device(emu.hc, 1) != NULL);
        emu.gone = true;
        CHECK(!tendril_hc_irq(emu.hc));
        emu_ohci_run(&emu, 100);
        CHECK(glue_logged("controller removed"));
    }
    stop();
}

// A host system error: the controller is started again, three times in a row
// at most.
static void unrecoverable(void) {
    setup(EMU_OHCI_HCFS_RESET);
    if (add() != NULL) {
        for (size_t i = 0; i < 3; i++) {
            emu_ohci_fail(&emu);
            emu_ohci_run(&emu, 100);
            CHECK(glue_logged("unrecoverable error"));
            CHECK(emu_ohci_settle(&emu, 10000));
            CHECK(tendril_hc_port_device(emu.hc, 1) != NULL);
        }
        emu_ohci_fail(&emu);
        emu_ohci_run(&emu, 1000);
        CHECK(tendril_hc_frame_number(emu.hc) == 0);
    }
    stop();
    // A restart that fails leaves it dead.
    setup(EMU_OHCI_HCFS_RESET);
    if (add() != NULL) {
        emu.hcr_stuck = true;
        emu_ohci_fail(&emu);
        emu_ohci_run(&emu, 1000);
        CHECK(glue_logged("failed to restart"));
        CHECK(tendril_hc_frame_number(emu.hc) == 0);
    }
    stop();
}

// The controller goes while a transfer waits, and is not started again.
static void vanish(void) {
    setup(EMU_OHCI_HCFS_RESET);
    struct tendril_device *dev = add();
    if (dev != NULL) {
        static uint8_t buf[64];
        struct tendril_transfer xfer;
        CHECK(bulk_in(dev, &xfer, buf));
        emu_ohci_run(&emu, 10);
        emu.gone = true;
        CHECK(wait_xfer(&xfer) == TENDRIL_ERR_NO_DEVICE);
        emu_ohci_run(&emu, 1000);
        CHECK(tendril_hc_frame_number(emu.hc) == 0);
        CHECK(glue_logged("controller removed"));
    }
    stop();
}

// The controller loses power while running, with no system sleep to explain
// it: the driver finds it out of USBOPERATIONAL, fails what was queued, and it
// is started again.
static void reset_under(void) {
    setup(EMU_OHCI_HCFS_RESET);
    struct tendril_device *dev = add();
    if (dev != NULL) {
        static uint8_t buf[64];
        struct tendril_transfer xfer;
        CHECK(bulk_in(dev, &xfer, buf));
        emu_ohci_run(&emu, 10);
        emu_ohci_power_loss(&emu);
        CHECK(wait_xfer(&xfer) == TENDRIL_ERR_NO_DEVICE);
        CHECK(glue_logged("controller reset"));
        CHECK(emu_ohci_settle(&emu, 10000));
        CHECK(tendril_hc_port_device(emu.hc, 1) != NULL);
    }
    stop();
}

// The controller fails while a cancel waits for frames to pass: the timer that
// was to finish it finds the controller dead.
static void fail_while_cancelling(void) {
    setup(EMU_OHCI_HCFS_RESET);
    struct tendril_device *dev = add();
    if (dev != NULL) {
        static uint8_t buf[64];
        struct tendril_transfer xfer;
        CHECK(bulk_in(dev, &xfer, buf));
        emu_ohci_run(&emu, 10);
        tendril_transfer_cancel(&xfer);
        emu_ohci_fail(&emu);
        emu_ohci_advance(&emu, 5);
        CHECK(wait_xfer(&xfer) == TENDRIL_ERR_CANCELLED || xfer.status == TENDRIL_ERR_NO_DEVICE);
        CHECK(emu_ohci_settle(&emu, 10000));
    }
    stop();
}

// The controller stops, as on an unrecoverable error that it never raises,
// while a cancel waits for frames to pass: the frame number standing still
// gives it away, and it is started again.
static void silent_stop(void) {
    setup(EMU_OHCI_HCFS_RESET);
    struct tendril_device *dev = add();
    if (dev != NULL) {
        static uint8_t buf[64];
        struct tendril_transfer xfer;
        CHECK(bulk_in(dev, &xfer, buf));
        emu_ohci_run(&emu, 10);
        emu.status_drop = EMU_OHCI_UE;
        emu_ohci_fail(&emu);
        tendril_transfer_cancel(&xfer);
        CHECK(wait_xfer(&xfer) == TENDRIL_ERR_CANCELLED);
        CHECK(glue_logged("frame number stopped"));
        CHECK(emu_ohci_settle(&emu, 10000));
        CHECK(tendril_hc_port_device(emu.hc, 1) != NULL);
    }
    stop();
}

// Removed with transfers queued and one being cancelled.
static void remove_busy(void) {
    setup(EMU_OHCI_HCFS_RESET);
    struct tendril_device *dev = add();
    if (dev != NULL) {
        static uint8_t bufs[2][64];
        struct tendril_transfer xfers[2];
        CHECK(bulk_in(dev, &xfers[0], bufs[0]));
        tendril_transfer_init(&xfers[1], bulk(dev, TENDRIL_DIR_IN));
        xfers[1].buffer = bufs[1];
        xfers[1].length = 64;
        CHECK(tendril_transfer_submit(&xfers[1]) == TENDRIL_OK);
        emu_ohci_run(&emu, 10);
        tendril_transfer_cancel(&xfers[1]);
        emu_ohci_remove(&emu);
        CHECK(xfers[0].status == TENDRIL_ERR_NO_DEVICE);
        int st = xfers[1].status;
        CHECK(st == TENDRIL_ERR_CANCELLED || st == TENDRIL_ERR_NO_DEVICE);
    }
    stop();
}

// System sleep, after which the controller kept its state, lost power, was
// left suspended, or went away.
static void system_sleep(void) {
    setup(EMU_OHCI_HCFS_RESET);
    struct tendril_device *dev = add();
    if (dev != NULL) {
        CHECK(tendril_hc_suspend(emu.hc, true) == TENDRIL_OK);
        CHECK(tendril_device_suspended(dev) && emu.ports[0].suspended);
        CHECK(tendril_hc_resume(emu.hc) == TENDRIL_OK);
        CHECK(!tendril_device_suspended(dev) && !emu.ports[0].suspended);

        CHECK(tendril_hc_suspend(emu.hc, false) == TENDRIL_OK);
        emu_ohci_power_loss(&emu);
        CHECK(tendril_hc_resume(emu.hc) == TENDRIL_OK);
        CHECK(emu_ohci_settle(&emu, 10000));
        dev = tendril_hc_port_device(emu.hc, 1);
        CHECK(dev != NULL);

        // Left suspended, or resuming, as a remote wakeup leaves it, it kept
        // its state; running or in reset, though its HCCA reads back, it lost
        // it.
        static const uint32_t states[] = {
            EMU_OHCI_HCFS_SUSPEND, EMU_OHCI_HCFS_RESUME, EMU_OHCI_HCFS_OPERATIONAL,
            EMU_OHCI_HCFS_RESET
        };
        for (size_t i = 0; i < sizeof(states) / sizeof(uint32_t); i++) {
            CHECK(tendril_hc_suspend(emu.hc, false) == TENDRIL_OK);
            emu.control = (emu.control & ~EMU_OHCI_HCFS_MASK) | states[i];
            CHECK(tendril_hc_resume(emu.hc) == TENDRIL_OK);
            CHECK(emu_ohci_settle(&emu, 10000));
            CHECK(tendril_hc_port_device(emu.hc, 1) != NULL);
        }

        CHECK(tendril_hc_suspend(emu.hc, false) == TENDRIL_OK);
        emu.gone = true;
        CHECK(tendril_hc_resume(emu.hc) == TENDRIL_ERR_NO_DEVICE);
    }
    stop();
}

// System sleep stops the controller in USBSUSPEND, and its resume, which ends
// every port's suspend, leaves a device suspended before as it was.
static void sleep_stops_controller(void) {
    setup(EMU_OHCI_HCFS_RESET);
    struct tendril_device *dev = add();
    if (dev != NULL) {
        struct op op = { false, -1 };
        CHECK(tendril_device_suspend(dev, false, op_done, &op) == TENDRIL_OK);
        CHECK(emu_ohci_run_until(&emu, op_finished, &op, 1000) && op.status == TENDRIL_OK);
        CHECK(tendril_hc_suspend(emu.hc, false) == TENDRIL_OK);
        size_t frames = emu.frames;
        emu_ohci_advance(&emu, 100);
        // A poll meanwhile takes USBSUSPEND for sleep, not for a reset.
        (void)tendril_hc_poll(emu.hc);
        CHECK(!glue_logged("controller reset"));
        CHECK((emu.control & EMU_OHCI_HCFS_MASK) == EMU_OHCI_HCFS_SUSPEND);
        CHECK(emu.frames == frames);
        CHECK(tendril_hc_resume(emu.hc) == TENDRIL_OK);
        CHECK((emu.control & EMU_OHCI_HCFS_MASK) == EMU_OHCI_HCFS_OPERATIONAL);
        CHECK(tendril_device_suspended(dev) && emu.ports[0].suspended);
        // Unplugged while asleep: the empty port is not suspended again.
        CHECK(tendril_hc_suspend(emu.hc, false) == TENDRIL_OK);
        emu_ohci_plug(&emu, 1, NULL);
        CHECK(tendril_hc_resume(emu.hc) == TENDRIL_OK);
        CHECK(!emu.ports[0].suspended);
        emu_ohci_run(&emu, 1000);
        CHECK(tendril_hc_port_device(emu.hc, 1) == NULL);
    }
    stop();
}

// Added through PCI: decoding and bus mastering on, and quirks by IDs, of
// which OHCI controllers have none built in.
static void pci_side(void) {
    setup(EMU_OHCI_HCFS_RESET);
    emu.pci[0] = 0x22;
    emu.pci[1] = 0x10;
    emu.pci[2] = 0x64;
    emu.pci[3] = 0x74;
    struct tendril_hc_config config = { 0 };
    config.pci = true;
    config.quirks = TENDRIL_HC_QUIRK_NO_MSI;
    if (add_with(&config) != NULL) {
        CHECK((emu.pci[4] & 0x07) == 0x06);
        CHECK(tendril_hc_quirks(emu.hc) == TENDRIL_HC_QUIRK_NO_MSI);
        CHECK(tendril_pci_hc_quirks(TENDRIL_HC_OHCI, 0x1022, 0x7464) == 0);
        int type = -1;
        CHECK(tendril_pci_hc_type(0x0c0310, &type) && type == TENDRIL_HC_OHCI);
    }
    stop();
}

// Each allocation of a start failing in turn.
static void start_allocations(void) {
    for (size_t k = 1; k < 200; k++) {
        setup(EMU_OHCI_HCFS_RESET);
        size_t base = glue_allocations();
        glue_fail_alloc(k);
        struct tendril_hc_config config = { 0 };
        if (emu_ohci_add(&emu, &config) == TENDRIL_OK) {
            emu_ohci_run(&emu, 1000);
            emu_ohci_remove(&emu);
        }
        bool hit = glue_allocations() - base >= k;
        glue_fail_alloc(0);
        CHECK(glue_outstanding() == 0);
        CHECK(emu.faults == 0);
        if (!hit) {
            break;
        }
    }
}

static const struct check_case cases[] = {
    { "smm_handoff", smm_handoff },
    { "smm_keeps", smm_keeps },
    { "smm_skipped", smm_skipped },
    { "firmware_states", firmware_states },
    { "start_failures", start_failures },
    { "irq_mode", irq_mode },
    { "unrecoverable", unrecoverable },
    { "vanish", vanish },
    { "reset_under", reset_under },
    { "fail_while_cancelling", fail_while_cancelling },
    { "silent_stop", silent_stop },
    { "remove_busy", remove_busy },
    { "system_sleep", system_sleep },
    { "sleep_stops_controller", sleep_stops_controller },
    { "pci_side", pci_side },
    { "start_allocations", start_allocations }
};

int main(int argc, char **argv) {
    size_t count = sizeof(cases) / sizeof(struct check_case);
    return check_main_iommu(argc, argv, cases, count, IOMMU);
}
