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

// The xHCI driver over an emulated controller: its start, the capabilities it
// reads, the firmware handoff, the PCI quirks, the root ports and their link
// states, controller failures, system sleep, and allocations failing.

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <tendril/spec.h>
#include <tendril/tendril.h>
#include <host/check.h>
#include <host/emu_xhci.h>
#include <host/glue.h>
#include <host/model.h>
#include <host/model_loop.h>

// The bus addresses the glue gives each case (see glue_iommu()).
#define IOMMU GLUE_IOMMU_MIXED

#define NEVER (-1)
#define MS ((uint64_t)1000000)

struct op {
    bool done;
    int status;
};

static struct emu_xhci emu;
static struct tendril_hc *hc;
static struct model_loop loop;
static struct model_loop loop2;
static struct model_loop loop3;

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
    if (!emu_xhci_run_until(&emu, op_finished, op, 10000)) {
        return NEVER;
    }
    return op->status;
}

static bool add(void) {
    int st = emu_xhci_add(&emu, &hc);
    CHECK(st == TENDRIL_OK);
    return st == TENDRIL_OK;
}

// Removes the controller, which the emulator found `errors` faults with.
static void done(size_t errors) {
    if (hc != NULL) {
        tendril_hc_remove(hc);
        hc = NULL;
    }
    CHECK(emu.errors == errors);
    emu_xhci_fini(&emu);
}

static struct tendril_device *settled(uint8_t port) {
    CHECK(emu_xhci_settle(&emu, 5000));
    struct tendril_device *dev = tendril_hc_port_device(hc, port);
    CHECK(dev != NULL && tendril_device_active_config(dev) != NULL);
    return dev;
}

static struct tendril_device *plug(uint8_t port, struct model_device *model) {
    emu_xhci_plug(&emu, port, model);
    // A USB 3 link takes a while to train.
    emu_xhci_run(&emu, 20);
    return settled(port);
}

// A vendor request to the loopback device, which stores what it is sent.
static bool store(struct tendril_device *dev) {
    if (dev == NULL) {
        return false;
    }
    uint8_t out[] = { 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16 };
    uint8_t in[16];
    uint8_t type = TENDRIL_TYPE_VENDOR | TENDRIL_RECIP_DEVICE;
    int st = tendril_control(
        dev, type | TENDRIL_DIR_OUT, MODEL_LOOP_STORE, 0, 0, out, sizeof(out), NULL, 1000
    );
    size_t actual = 0;
    if (st == TENDRIL_OK) {
        st = tendril_control(
            dev, type | TENDRIL_DIR_IN, MODEL_LOOP_STORE, 0, 0, in, sizeof(in), &actual, 1000
        );
    }
    return st == TENDRIL_OK && actual == sizeof(in) && memcmp(in, out, sizeof(in)) == 0;
}

// A loopback device on port 1, and one of `speed` on port 3, enumerated and
// answering.
static void smoke(int speed) {
    if (!add()) {
        return;
    }
    model_loop_init(&loop, TENDRIL_SPEED_HIGH);
    CHECK(store(plug(1, &loop.device)));
    model_loop_init(&loop2, speed);
    CHECK(store(plug(3, &loop2.device)));
}

// Start

static void speeds(void) {
    static const int all[] = {
        TENDRIL_SPEED_LOW, TENDRIL_SPEED_FULL, TENDRIL_SPEED_HIGH, TENDRIL_SPEED_SUPER,
        TENDRIL_SPEED_SUPER_PLUS, TENDRIL_SPEED_SUPER_PLUS_X2
    };
    for (size_t i = 0; i < sizeof(all) / sizeof(int); i++) {
        emu_xhci_init(&emu, 2, 2);
        if (add()) {
            model_loop_init(&loop, all[i]);
            uint8_t port = all[i] >= TENDRIL_SPEED_SUPER ? 3 : 1;
            struct tendril_device *dev = plug(port, &loop.device);
            CHECK(store(dev));
            CHECK(dev == NULL || tendril_device_speed(dev) == all[i]);
        }
        done(0);
    }
}

// Controllers of other shapes: 64-byte contexts, 32-bit addressing, no
// scratchpad, many scratchpad buffers, 8 KiB pages, and no port power control.
static void shapes(void) {
    emu_xhci_init(&emu, 2, 2);
    emu.csz = true;
    smoke(TENDRIL_SPEED_SUPER);
    done(0);
    emu_xhci_init(&emu, 2, 2);
    emu.ac64 = false;
    smoke(TENDRIL_SPEED_SUPER);
    done(0);
    emu_xhci_init(&emu, 2, 2);
    emu.num_scratch = 0;
    smoke(TENDRIL_SPEED_SUPER);
    done(0);
    emu_xhci_init(&emu, 2, 2);
    emu.num_scratch = 40;
    emu.pagesize = 6;
    smoke(TENDRIL_SPEED_SUPER);
    done(0);
    emu_xhci_init(&emu, 2, 2);
    emu.ports_powered = true;
    smoke(TENDRIL_SPEED_SUPER);
    done(0);
    emu_xhci_init(&emu, 2, 2);
    emu.ppc = false;
    model_loop_init(&loop, TENDRIL_SPEED_HIGH);
    emu_xhci_plug(&emu, 1, &loop.device);
    if (add()) {
        CHECK(store(settled(1)));
    }
    done(0);
}

static void no_page_size(void) {
    emu_xhci_init(&emu, 2, 2);
    emu.pagesize = 0;
    CHECK(emu_xhci_add(&emu, &hc) == TENDRIL_ERR_UNSUPPORTED && hc == NULL);
    done(0);
}

// A controller that claims no ports is not taken on.
static void no_ports(void) {
    emu_xhci_init(&emu, 2, 2);
    emu.shown_ports = 0;
    CHECK(emu_xhci_add(&emu, &hc) == TENDRIL_ERR_UNSUPPORTED && hc == NULL);
    done(0);
}

// A controller whose reset, readiness, or start never come, or that runs when
// it is found.
static void reset_hangs(void) {
    emu_xhci_init(&emu, 2, 2);
    emu.hcrst_hangs = true;
    emu.read_ns = 100000;
    CHECK(emu_xhci_add(&emu, &hc) == TENDRIL_ERR_TIMEOUT);
    done(0);
    emu_xhci_init(&emu, 2, 2);
    emu.cnr_hangs = true;
    emu.read_ns = 100000;
    CHECK(emu_xhci_add(&emu, &hc) == TENDRIL_ERR_TIMEOUT);
    done(0);
    emu_xhci_init(&emu, 2, 2);
    emu.usbsts |= (uint32_t)1 << 11;
    emu.cnr_end = 0;
    emu.read_ns = 100000;
    CHECK(emu_xhci_add(&emu, &hc) == TENDRIL_ERR_TIMEOUT);
    done(0);
    emu_xhci_init(&emu, 2, 2);
    emu.start_hangs = 1;
    CHECK(emu_xhci_add(&emu, &hc) == TENDRIL_ERR_TIMEOUT);
    done(0);
    emu_xhci_init(&emu, 2, 2);
    emu.usbcmd = 1;
    emu.usbsts = 0;
    smoke(TENDRIL_SPEED_SUPER);
    done(0);
}

// A controller found running that takes longer to halt than xHCI 1.2, 5.4.1.1
// allows, and one that does not halt when it is removed: neither is reset
// while it runs (xHCI 1.2, 5.4.1).
static void halt_slow(void) {
    emu_xhci_init(&emu, 2, 2);
    emu.usbcmd = 1;
    emu.usbsts = 0;
    emu.halt_ns = 30 * MS;
    CHECK(emu_xhci_add(&emu, &hc) == TENDRIL_ERR_TIMEOUT && hc == NULL);
    CHECK(!emu.hcrst_while_running);
    done(0);
    emu_xhci_init(&emu, 2, 2);
    smoke(TENDRIL_SPEED_SUPER);
    emu.halt_hangs = true;
    done(0);
}

// Register windows too small for the registers that the capability registers
// place: the ports', the runtime registers, and the doorbells. The controller
// is not taken on.
static void small_windows(void) {
    static const size_t sizes[] = {
        EMU_XHCI_OP + 0x400 + 0x10 * 3, EMU_XHCI_RT + 0x20, EMU_XHCI_DB + 4 * 16
    };
    for (size_t i = 0; i < sizeof(sizes) / sizeof(size_t); i++) {
        emu_xhci_init(&emu, 2, 2);
        emu.regs_size = sizes[i];
        CHECK(emu_xhci_add(&emu, &hc) == TENDRIL_ERR_UNSUPPORTED && hc == NULL);
        done(0);
    }
}

// The USB Legacy Support capability.
static void handoff(void) {
    emu_xhci_init(&emu, 2, 2);
    emu.legacy = true;
    emu.bios_owned = true;
    emu.pci_mode = true;
    emu_xhci_build_ext(&emu);
    smoke(TENDRIL_SPEED_SUPER);
    CHECK((emu.ext[0] & ((uint32_t)1 << 16)) == 0 && (emu.ext[0] & ((uint32_t)1 << 24)) != 0);
    CHECK((emu.legacy_ctl & 0xe011) == 0 && (emu.legacy_ctl & 0xe0000000) == 0xe0000000);
    done(0);
    // Firmware that never lets go is forced out.
    emu_xhci_init(&emu, 2, 2);
    emu.legacy = true;
    emu.bios_owned = true;
    emu.bios_keeps = true;
    emu.pci_mode = true;
    emu_xhci_build_ext(&emu);
    smoke(TENDRIL_SPEED_SUPER);
    CHECK((emu.ext[0] & ((uint32_t)1 << 16)) == 0 && glue_logged("forcing"));
    done(0);
    // Firmware not owning it, and a quirk that leaves it alone.
    emu_xhci_init(&emu, 2, 2);
    emu.legacy = true;
    emu.pci_mode = true;
    emu_xhci_build_ext(&emu);
    smoke(TENDRIL_SPEED_SUPER);
    CHECK((emu.legacy_ctl & 0xe011) == 0);
    done(0);
    emu_xhci_init(&emu, 2, 2);
    emu.legacy = true;
    emu.bios_owned = true;
    emu.pci_mode = true;
    emu.quirks = TENDRIL_HC_QUIRK_NO_HANDOFF;
    emu_xhci_build_ext(&emu);
    smoke(TENDRIL_SPEED_SUPER);
    CHECK((emu.ext[0] & ((uint32_t)1 << 16)) != 0);
    done(0);
}

// Extended capabilities

static void set_protocol(uint32_t *w, uint8_t major, size_t first, size_t count, size_t psic) {
    w[0] = 2 | (uint32_t)major << 24;
    w[1] = 0x20425355;
    w[2] = (uint32_t)first | (uint32_t)count << 8 | (uint32_t)psic << 28;
    w[3] = 0;
}

static void link_caps(size_t at, size_t next) {
    emu.ext[at] |= (uint32_t)(next - at) << 8;
}

static uint32_t psi(uint32_t id, uint32_t exponent, uint32_t mantissa) {
    return id | exponent << 4 | mantissa << 16;
}

// Protocols that name their speeds, and speed IDs they do and do not name.
static void psi_speeds(void) {
    static const struct {
        uint8_t port;
        uint8_t id;
        int speed;
        int expect;
    } table[] = {
        { 1, 3, TENDRIL_SPEED_HIGH, TENDRIL_SPEED_HIGH },
        { 1, 2, TENDRIL_SPEED_LOW, TENDRIL_SPEED_LOW },
        { 1, 1, TENDRIL_SPEED_FULL, TENDRIL_SPEED_FULL },
        { 1, 9, TENDRIL_SPEED_FULL, TENDRIL_SPEED_FULL },
        { 3, 4, TENDRIL_SPEED_SUPER, TENDRIL_SPEED_SUPER },
        { 3, 5, TENDRIL_SPEED_SUPER_PLUS, TENDRIL_SPEED_SUPER_PLUS },
        { 3, 6, TENDRIL_SPEED_SUPER_PLUS_X2, TENDRIL_SPEED_SUPER_PLUS_X2 },
        { 3, 9, TENDRIL_SPEED_SUPER, TENDRIL_SPEED_SUPER }
    };
    for (size_t i = 0; i < sizeof(table) / sizeof(table[0]); i++) {
        emu_xhci_init(&emu, 2, 2);
        memset(emu.ext, 0, sizeof(emu.ext));
        set_protocol(&emu.ext[0], 2, 1, 2, 3);
        emu.ext[4] = psi(1, 2, 12);
        emu.ext[5] = psi(2, 1, 1500);
        emu.ext[6] = psi(3, 2, 480);
        link_caps(0, 8);
        set_protocol(&emu.ext[8], 3, 3, 2, 3);
        emu.ext[12] = psi(4, 3, 5);
        emu.ext[13] = psi(5, 3, 10);
        emu.ext[14] = psi(6, 3, 20);
        emu.ports[table[i].port - 1].speed_id = table[i].id;
        if (add()) {
            model_loop_init(&loop, table[i].speed);
            struct tendril_device *dev = plug(table[i].port, &loop.device);
            CHECK(dev != NULL && tendril_device_speed(dev) == table[i].expect);
        }
        done(0);
    }
}

// Capability lists that end early, never end, read as all ones, run out of the
// register window, or hold more speeds than are kept.
static void odd_caps(void) {
    // None at all: every port is taken for a USB 2 one.
    emu_xhci_init(&emu, 4, 0);
    emu.xecp = 0;
    smoke(TENDRIL_SPEED_FULL);
    done(0);
    emu_xhci_init(&emu, 2, 2);
    emu.ext[0] = 0xffffffff;
    emu.ports[2].usb3 = false;
    emu.ports[3].usb3 = false;
    smoke(TENDRIL_SPEED_HIGH);
    done(0);
    // Vendor capabilities, more than a walk reads.
    emu_xhci_init(&emu, 2, 2);
    for (size_t i = 0; i < 80; i++) {
        emu.ext[i] = 0xc0 | (uint32_t)1 << 8;
    }
    emu.ports[2].usb3 = false;
    emu.ports[3].usb3 = false;
    smoke(TENDRIL_SPEED_HIGH);
    done(0);
    // A window that ends inside the legacy support, and one inside a
    // protocol's speeds.
    emu_xhci_init(&emu, 2, 2);
    emu.legacy = true;
    emu.bios_owned = true;
    emu.pci_mode = true;
    emu_xhci_build_ext(&emu);
    emu.regs_size = EMU_XHCI_EXT + 4;
    emu.ports[2].usb3 = false;
    emu.ports[3].usb3 = false;
    smoke(TENDRIL_SPEED_HIGH);
    done(0);
    emu_xhci_init(&emu, 2, 2);
    memset(emu.ext, 0, sizeof(emu.ext));
    set_protocol(&emu.ext[0], 2, 1, 2, 0);
    link_caps(0, 4);
    set_protocol(&emu.ext[4], 3, 3, 2, 15);
    emu.regs_size = EMU_XHCI_EXT + 4 * 20;
    smoke(TENDRIL_SPEED_SUPER);
    done(0);
    // No window given, then a window that ends before the capabilities, and
    // one inside a protocol's first 16 bytes.
    emu_xhci_init(&emu, 2, 2);
    emu.regs_size = 0;
    smoke(TENDRIL_SPEED_SUPER);
    done(0);
    emu_xhci_init(&emu, 2, 2);
    emu.regs_size = EMU_XHCI_EXT - 4;
    emu.ports[2].usb3 = false;
    emu.ports[3].usb3 = false;
    smoke(TENDRIL_SPEED_HIGH);
    done(0);
    emu_xhci_init(&emu, 2, 2);
    emu.regs_size = EMU_XHCI_EXT + 8;
    emu.ports[2].usb3 = false;
    emu.ports[3].usb3 = false;
    smoke(TENDRIL_SPEED_HIGH);
    done(0);
    // Protocols at port 0, past the last port, and speeds past what is kept.
    emu_xhci_init(&emu, 2, 2);
    memset(emu.ext, 0, sizeof(emu.ext));
    size_t at = 0;
    for (size_t i = 0; i < 5; i++) {
        set_protocol(&emu.ext[at], 3, 3, 2, 15);
        for (size_t p = 0; p < 15; p++) {
            emu.ext[at + 4 + p] = psi((uint32_t)p + 1, 3, 5);
        }
        link_caps(at, at + 19);
        at += 19;
    }
    set_protocol(&emu.ext[at], 2, 0, 9, 0);
    smoke(TENDRIL_SPEED_SUPER);
    done(0);
}

// PCI quirks

// Intel's port routing, low-power interrupt moderation, and step-by-step
// control transfers, with the routing lost across system sleep.
static void intel(void) {
    emu_xhci_init(&emu, 2, 2);
    emu.pci_mode = true;
    emu.intel_routing = true;
    emu.pci[0] = 0x86;
    emu.pci[1] = 0x80;
    emu.pci[2] = 0x31;
    emu.pci[3] = 0x9c;
    smoke(TENDRIL_SPEED_SUPER);
    CHECK((emu.imod & 0xffff) == 1016);
    CHECK(tendril_hc_suspend(hc, false) == TENDRIL_OK);
    emu_xhci_power_loss(&emu);
    CHECK(tendril_hc_resume(hc) == TENDRIL_OK);
    CHECK(emu.pci[0xd0] == 0xff && emu.pci[0xd8] == 0xff);
    CHECK(store(tendril_hc_port_device(hc, 1)));
    done(0);
    // The quirk given to a controller that is not PCI does nothing.
    emu_xhci_init(&emu, 2, 2);
    emu.quirks = TENDRIL_HC_QUIRK_INTEL_PORT_ROUTING;
    smoke(TENDRIL_SPEED_SUPER);
    done(0);
}

// Controllers that cannot address memory above 4 GiB, whatever they say: NEC's
// uPD720200, and the ASMedia 1042A.
static void no_64bit(void) {
    static const uint8_t ids[][4] = {
        { 0x33, 0x10, 0x94, 0x01 },
        { 0x21, 0x1b, 0x42, 0x11 }
    };
    for (size_t i = 0; i < sizeof(ids) / sizeof(ids[0]); i++) {
        emu_xhci_init(&emu, 2, 2);
        emu.pci_mode = true;
        memcpy(emu.pci, ids[i], sizeof(ids[i]));
        if (add()) {
            CHECK((tendril_hc_quirks(hc) & TENDRIL_HC_QUIRK_NO_64BIT) != 0);
            emu.ac64 = false;
            model_loop_init(&loop, TENDRIL_SPEED_HIGH);
            CHECK(store(plug(1, &loop.device)));
        }
        done(0);
    }
}

// Interrupts

static void irq(void) {
    emu_xhci_init(&emu, 2, 2);
    emu.irq = true;
    smoke(TENDRIL_SPEED_SUPER);
    CHECK(emu.interrupts != 0);
    if (hc != NULL) {
        // Nothing pending, then an interrupt whose EINT a poll took.
        uint32_t change = (uint32_t)EMU_XHCI_PORT_STATUS_CHANGE << 10;
        (void)tendril_hc_irq(hc);
        CHECK(!tendril_hc_irq(hc));
        // Past the interrupt moderation interval.
        glue_set_now(glue_time() + MS);
        emu_xhci_post(&emu, 0, (uint32_t)1 << 24, change);
        tendril_hc_poll(hc);
        CHECK(tendril_hc_irq(hc));
        CHECK(!tendril_hc_irq(hc));
        emu_xhci_fail(&emu, EMU_XHCI_HSE);
        CHECK(tendril_hc_irq(hc));
        emu.gone = true;
        CHECK(!tendril_hc_irq(hc));
        emu.gone = false;
        emu_xhci_run(&emu, 100);
        CHECK(emu_xhci_settle(&emu, 5000));
        CHECK(store(tendril_hc_port_device(hc, 1)));
    }
    done(0);
}

// Controller failures

// Host system and host controller errors, each followed by a restart, until
// there have been too many.
static void host_errors(void) {
    emu_xhci_init(&emu, 2, 2);
    smoke(TENDRIL_SPEED_SUPER);
    if (hc != NULL) {
        static const uint32_t errors[] = { EMU_XHCI_HSE, EMU_XHCI_HCE, EMU_XHCI_HSE };
        for (size_t i = 0; i < 3; i++) {
            size_t resets = emu.resets;
            emu_xhci_fail(&emu, errors[i]);
            emu_xhci_run(&emu, 50);
            CHECK(emu.resets > resets);
            CHECK(store(settled(1)) && store(settled(3)));
        }
        emu_xhci_fail(&emu, EMU_XHCI_HCE);
        emu_xhci_run(&emu, 100);
        CHECK(tendril_hc_settled(hc) && !store(tendril_hc_port_device(hc, 1)));
    }
    done(0);
}

// A controller that fails, and then fails to start again.
static void restart_fails(void) {
    emu_xhci_init(&emu, 2, 2);
    smoke(TENDRIL_SPEED_SUPER);
    if (hc != NULL) {
        emu.cnr_hangs = true;
        emu.read_ns = 100000;
        emu_xhci_fail(&emu, EMU_XHCI_HSE);
        emu_xhci_run(&emu, 100);
        CHECK(tendril_hc_port_device(hc, 1) == NULL);
        CHECK(glue_logged("failed to restart"));
    }
    done(0);
}

// A controller whose registers read as all ones, as one taken away.
static void vanish(void) {
    emu_xhci_init(&emu, 2, 2);
    smoke(TENDRIL_SPEED_SUPER);
    if (hc != NULL) {
        emu.gone = true;
        emu_xhci_run(&emu, 100);
        CHECK(!store(tendril_hc_port_device(hc, 1)));
        CHECK(tendril_hc_frame_number(hc) == 0);
        CHECK(tendril_hc_resume(hc) == TENDRIL_ERR_INVALID);
    }
    done(0);
}

// System sleep

static bool loops_answer(void) {
    return store(tendril_hc_port_device(hc, 1)) && store(tendril_hc_port_device(hc, 3));
}

static void sleep_kept(void) {
    emu_xhci_init(&emu, 2, 2);
    emu.irq = true;
    smoke(TENDRIL_SPEED_SUPER);
    if (hc != NULL) {
        CHECK(tendril_hc_suspend(hc, true) == TENDRIL_OK);
        CHECK(((emu.ports[0].sc >> 5) & 0xf) == EMU_XHCI_PLS_U3);
        CHECK(((emu.ports[2].sc >> 5) & 0xf) == EMU_XHCI_PLS_U3);
        CHECK(tendril_hc_resume(hc) == TENDRIL_OK);
        CHECK(loops_answer());
        // The state lost, and restored.
        CHECK(tendril_hc_suspend(hc, false) == TENDRIL_OK);
        emu_xhci_power_loss(&emu);
        CHECK(tendril_hc_resume(hc) == TENDRIL_OK);
        CHECK(loops_answer());
    }
    done(0);
}

// Saving or restoring the state failing, or never ending, which has the
// controller start over.
static void sleep_lost(void) {
    for (size_t i = 0; i < 4; i++) {
        emu_xhci_init(&emu, 2, 2);
        smoke(TENDRIL_SPEED_SUPER);
        if (hc == NULL) {
            done(0);
            continue;
        }
        emu.read_ns = 10000;
        emu.save_fails = i == 0;
        emu.save_hangs = i == 1;
        emu.restore_fails = i == 2;
        emu.restore_hangs = i == 3;
        size_t resets = emu.resets;
        CHECK(tendril_hc_suspend(hc, false) == TENDRIL_OK);
        emu.save_hangs = false;
        emu_xhci_power_loss(&emu);
        CHECK(tendril_hc_resume(hc) == TENDRIL_OK);
        emu.read_ns = 0;
        CHECK(emu.resets > resets);
        CHECK(emu_xhci_settle(&emu, 5000) && loops_answer());
        done(0);
    }
}

// A controller that does not halt, comes back not ready, gone, or does not
// start again.
static void sleep_fails(void) {
    emu_xhci_init(&emu, 2, 2);
    smoke(TENDRIL_SPEED_SUPER);
    if (hc != NULL) {
        emu.halt_hangs = true;
        CHECK(tendril_hc_suspend(hc, false) == TENDRIL_ERR_TIMEOUT);
        emu.halt_hangs = false;
        CHECK(loops_answer());
        // Not ready until a reset has had time to begin.
        CHECK(tendril_hc_suspend(hc, false) == TENDRIL_OK);
        emu.usbsts |= (uint32_t)1 << 11;
        emu.read_ns = 100000;
        emu.cnr_end = glue_time() + 2500 * MS;
        CHECK(tendril_hc_resume(hc) == TENDRIL_OK);
        emu.read_ns = 0;
        CHECK(emu_xhci_settle(&emu, 5000) && loops_answer());
        CHECK(tendril_hc_suspend(hc, false) == TENDRIL_OK);
        emu.start_hangs = 1;
        CHECK(tendril_hc_resume(hc) == TENDRIL_OK);
        CHECK(emu_xhci_settle(&emu, 5000) && loops_answer());
        CHECK(tendril_hc_suspend(hc, false) == TENDRIL_OK);
        emu.gone = true;
        CHECK(tendril_hc_resume(hc) == TENDRIL_ERR_NO_DEVICE);
    }
    done(0);
}

// Commands outstanding keep the controller from sleeping.
static void sleep_busy(void) {
    emu_xhci_init(&emu, 2, 2);
    smoke(TENDRIL_SPEED_SUPER);
    if (hc != NULL) {
        emu.cmd_hold = true;
        emu_xhci_plug(&emu, 3, NULL);
        CHECK(emu_xhci_settle(&emu, 1000));
        CHECK(tendril_hc_suspend(hc, false) == TENDRIL_ERR_BUSY);
        emu.cmd_hold = false;
        emu_xhci_run(&emu, 10);
        CHECK(tendril_hc_suspend(hc, false) == TENDRIL_OK);
        CHECK(tendril_hc_resume(hc) == TENDRIL_OK);
        CHECK(store(tendril_hc_port_device(hc, 1)));
    }
    done(0);
}

// Ports

static int suspend_dev(struct tendril_device *dev, bool wake) {
    struct op op = { false, 0 };
    return finish(&op, tendril_device_suspend(dev, wake, op_done, &op));
}

static int resume_dev(struct tendril_device *dev) {
    struct op op = { false, 0 };
    return finish(&op, tendril_device_resume(dev, op_done, &op));
}

static bool device_awake(void *ctx) {
    return !tendril_device_suspended(ctx);
}

// Selective suspend, resume, and remote wakeup, on a USB 2 and a USB 3 port.
static void suspend_resume(void) {
    emu_xhci_init(&emu, 2, 2);
    smoke(TENDRIL_SPEED_SUPER);
    if (hc != NULL) {
        for (size_t port = 1; port <= 3; port += 2) {
            struct tendril_device *dev = tendril_hc_port_device(hc, port);
            CHECK(suspend_dev(dev, false) == TENDRIL_OK && tendril_device_suspended(dev));
            CHECK(resume_dev(dev) == TENDRIL_OK && store(dev));
            CHECK(suspend_dev(dev, true) == TENDRIL_OK);
            CHECK(emu_xhci_wake(&emu, port));
            CHECK(emu_xhci_run_until(&emu, device_awake, dev, 1000) && store(dev));
        }
    }
    done(0);
}

static void over_current(void) {
    emu_xhci_init(&emu, 2, 2);
    smoke(TENDRIL_SPEED_SUPER);
    if (hc != NULL) {
        for (size_t port = 1; port <= 3; port += 2) {
            emu_xhci_over_current(&emu, port, true);
            emu_xhci_run(&emu, 1500);
            CHECK(tendril_hc_port_device(hc, port) == NULL);
            emu_xhci_over_current(&emu, port, false);
            emu_xhci_run(&emu, 1500);
            CHECK(store(settled(port)));
        }
    }
    done(0);
}

// A USB 2 port the controller disables, and USB 3 links that fail or err.
static void port_errors(void) {
    emu_xhci_init(&emu, 2, 2);
    smoke(TENDRIL_SPEED_SUPER);
    if (hc != NULL) {
        emu_xhci_port_error(&emu, 1);
        emu_xhci_run(&emu, 100);
        CHECK(store(settled(1)));
        emu_xhci_link(&emu, 3, EMU_XHCI_PLS_INACTIVE);
        emu_xhci_run(&emu, 100);
        CHECK(store(settled(3)));
        emu_xhci_link(&emu, 3, EMU_XHCI_PLS_COMPLIANCE);
        emu_xhci_run(&emu, 100);
        CHECK(store(settled(3)));
        emu_xhci_config_error(&emu, 3);
        emu_xhci_run(&emu, 100);
        CHECK(store(settled(3)) && glue_logged("link configuration error"));
    }
    done(0);
}

// USB 3 links stuck where only a warm reset brings their devices back (xHCI
// 1.2, 4.19.1.2 and 4.19.8): one fallen to SS.Inactive with CCS clear, and one
// that a cold attach left in Compliance with CAS set, found on resume.
static void ss_stuck(void) {
    emu_xhci_init(&emu, 2, 2);
    smoke(TENDRIL_SPEED_SUPER);
    if (hc != NULL) {
        emu.ports[2].sc &= ~(uint32_t)1;
        emu_xhci_link(&emu, 3, EMU_XHCI_PLS_INACTIVE);
        emu_xhci_run(&emu, 100);
        CHECK(store(settled(3)) && (emu.ports[2].sc & 1) != 0);
        CHECK(tendril_hc_suspend(hc, false) == TENDRIL_OK);
        emu.ports[3].cas = true;
        model_loop_init(&loop3, TENDRIL_SPEED_SUPER);
        emu_xhci_plug(&emu, 4, &loop3.device);
        CHECK(tendril_hc_resume(hc) == TENDRIL_OK);
        emu_xhci_run(&emu, 100);
        CHECK(store(settled(4)));
    }
    done(0);
}

// Devices given up on: a USB 3 port's link goes off until a USB 2 port loses
// its device, and a USB 2 port is disabled, unless a quirk keeps either.
static void give_up(void) {
    for (size_t quirk = 0; quirk < 2; quirk++) {
        emu_xhci_init(&emu, 2, 2);
        emu.quirks = quirk != 0 ? TENDRIL_HC_QUIRK_NO_PORT_DISABLE : 0;
        smoke(TENDRIL_SPEED_SUPER);
        if (hc != NULL) {
            for (size_t i = 0; i < 3; i++) {
                emu_xhci_cmd_fail(&emu, EMU_XHCI_ADDRESS_DEVICE, 0, EMU_XHCI_CC_TRANSACTION);
            }
            model_loop_init(&loop3, TENDRIL_SPEED_SUPER);
            emu_xhci_plug(&emu, 4, &loop3.device);
            emu_xhci_run(&emu, 3000);
            CHECK(tendril_hc_port_device(hc, 4) == NULL);
            emu_xhci_plug(&emu, 1, NULL);
            emu_xhci_run(&emu, 500);
            if (quirk == 0) {
                CHECK(store(settled(4)));
            } else {
                CHECK(tendril_hc_port_device(hc, 4) == NULL);
            }
            for (size_t i = 0; i < 3; i++) {
                emu_xhci_cmd_fail(&emu, EMU_XHCI_ADDRESS_DEVICE, 0, EMU_XHCI_CC_TRANSACTION);
            }
            emu_xhci_plug(&emu, 2, &loop.device);
            emu_xhci_run(&emu, 3000);
            CHECK(tendril_hc_port_device(hc, 2) == NULL);
        }
        done(0);
    }
}

// Resets that leave the port disabled, or never end.
static void reset_failures(void) {
    emu_xhci_init(&emu, 2, 2);
    if (add()) {
        model_loop_init(&loop, TENDRIL_SPEED_HIGH);
        emu.ports[0].reset_fails = true;
        emu_xhci_plug(&emu, 1, &loop.device);
        emu_xhci_run(&emu, 3000);
        CHECK(tendril_hc_port_device(hc, 1) == NULL);
        model_loop_init(&loop2, TENDRIL_SPEED_HIGH);
        emu.ports[1].reset_hangs = true;
        emu_xhci_plug(&emu, 2, &loop2.device);
        emu_xhci_run(&emu, 6000);
        CHECK(tendril_hc_port_device(hc, 2) == NULL);
    }
    done(0);
}

// A device reset while it is used, on each kind of port, and one whose reset
// the controller refuses.
static void device_reset(void) {
    emu_xhci_init(&emu, 2, 2);
    smoke(TENDRIL_SPEED_SUPER);
    if (hc != NULL) {
        for (size_t port = 1; port <= 3; port += 2) {
            struct tendril_device *dev = tendril_hc_port_device(hc, port);
            struct op op = { false, 0 };
            CHECK(finish(&op, tendril_device_reset(dev, op_done, &op)) == TENDRIL_OK);
            CHECK(store(dev));
        }
        emu_xhci_cmd_fail(&emu, EMU_XHCI_RESET_DEVICE, 0, EMU_XHCI_CC_CONTEXT_STATE);
        struct tendril_device *dev = tendril_hc_port_device(hc, 1);
        struct op op = { false, 0 };
        CHECK(finish(&op, tendril_device_reset(dev, op_done, &op)) == TENDRIL_ERR_NO_DEVICE);
        CHECK(store(settled(1)));
        // A USB 3 port whose reset fails is given a warm one.
        emu.ports[2].reset_fails = true;
        dev = tendril_hc_port_device(hc, 3);
        op.done = false;
        CHECK(finish(&op, tendril_device_reset(dev, op_done, &op)) == TENDRIL_ERR_NO_DEVICE);
        emu.ports[2].reset_fails = false;
        emu_xhci_run(&emu, 500);
        CHECK(store(settled(3)));
    }
    done(0);
}

// System sleep with the state lost in part: CONFIG kept but not the DCBAA's
// address, or only its lower half; and a PCI controller without Intel's
// routing.
static void sleep_partial(void) {
    for (size_t i = 0; i < 3; i++) {
        emu_xhci_init(&emu, 2, 2);
        emu.pci_mode = i == 2;
        smoke(TENDRIL_SPEED_SUPER);
        if (hc != NULL) {
            uint32_t config = emu.config;
            uint64_t dcbaap = emu.dcbaap;
            CHECK(tendril_hc_suspend(hc, false) == TENDRIL_OK);
            emu_xhci_power_loss(&emu);
            if (i == 0) {
                emu.config = config;
            } else if (i == 1) {
                emu.config = config;
                emu.dcbaap = dcbaap & 0xffffffff;
            }
            CHECK(tendril_hc_resume(hc) == TENDRIL_OK);
            CHECK(emu_xhci_settle(&emu, 5000) && loops_answer());
        }
        done(0);
    }
}

// Suspending a device whose endpoints are stopping, recovering, stopped, and
// running, and whose Stop Endpoint finds one stopped already.
static void suspend_endpoints(void) {
    emu_xhci_init(&emu, 2, 2);
    smoke(TENDRIL_SPEED_SUPER);
    struct tendril_device *dev = hc == NULL ? NULL : tendril_hc_port_device(hc, 1);
    struct tendril_interface *intf = dev == NULL ? NULL : tendril_device_find_interface(dev, 0);
    if (intf != NULL) {
        struct op op = { false, 0 };
        CHECK(finish(&op, tendril_interface_set_alt(intf, 1, op_done, &op)) == TENDRIL_OK);
        struct tendril_endpoint *in = tendril_interface_find_endpoint(
            intf, TENDRIL_ENDPOINT_XFER_BULK, TENDRIL_DIR_IN
        );
        struct tendril_endpoint *irq_in = tendril_interface_find_endpoint(
            intf, TENDRIL_ENDPOINT_XFER_INT, TENDRIL_DIR_IN
        );
        uint8_t buf[512];
        static struct tendril_transfer xfer;
        static struct tendril_transfer other;
        // A cancellation still stopping the endpoint.
        tendril_transfer_init(&xfer, in);
        xfer.buffer = buf;
        xfer.length = sizeof(buf);
        CHECK(tendril_transfer_submit(&xfer) == TENDRIL_OK);
        tendril_transfer_init(&other, irq_in);
        other.buffer = buf;
        other.length = 8;
        CHECK(tendril_transfer_submit(&other) == TENDRIL_OK);
        emu_xhci_run(&emu, 5);
        emu_xhci_cmd_fail(&emu, EMU_XHCI_STOP_ENDPOINT, 0, EMU_XHCI_RUN)->delay = 30 * MS;
        tendril_transfer_cancel(&other);
        emu_xhci_run(&emu, 5);
        emu_xhci_cmd_fail(&emu, EMU_XHCI_STOP_ENDPOINT, 1, EMU_XHCI_CC_CONTEXT_STATE);
        op.done = false;
        CHECK(finish(&op, tendril_device_suspend(dev, false, op_done, &op)) == TENDRIL_OK);
        op.done = false;
        CHECK(finish(&op, tendril_device_resume(dev, op_done, &op)) == TENDRIL_OK);
        CHECK(store(dev));
        // Recovering from a stall.
        loop.device.halted |= model_halt_bit(0x81);
        emu_xhci_cmd_fail(&emu, EMU_XHCI_SET_TR_DEQUEUE, 0, EMU_XHCI_RUN)->delay = 50 * MS;
        tendril_transfer_init(&xfer, in);
        xfer.buffer = buf;
        xfer.length = sizeof(buf);
        CHECK(tendril_transfer_submit(&xfer) == TENDRIL_OK);
        emu_xhci_run(&emu, 10);
        op.done = false;
        CHECK(finish(&op, tendril_device_suspend(dev, false, op_done, &op)) == TENDRIL_OK);
        op.done = false;
        CHECK(finish(&op, tendril_device_resume(dev, op_done, &op)) == TENDRIL_OK);
        CHECK(xfer.status == TENDRIL_ERR_STALL);
    }
    done(0);
}

// A remote wakeup and a resume asked for at once, a USB 2 port that will not
// resume, and one in Resume while disabled.
static void resume_races(void) {
    emu_xhci_init(&emu, 2, 2);
    smoke(TENDRIL_SPEED_SUPER);
    struct tendril_device *dev = hc == NULL ? NULL : tendril_hc_port_device(hc, 1);
    if (dev != NULL) {
        CHECK(suspend_dev(dev, true) == TENDRIL_OK);
        CHECK(emu_xhci_wake(&emu, 1));
        struct op op = { false, 0 };
        int st = tendril_device_resume(dev, op_done, &op);
        CHECK(finish(&op, st) == TENDRIL_OK && store(dev));
        CHECK(suspend_dev(dev, false) == TENDRIL_OK);
        emu.ports[0].no_resume = true;
        CHECK(resume_dev(dev) != TENDRIL_OK);
        emu.ports[0].no_resume = false;
        emu_xhci_run(&emu, 500);
        CHECK(store(settled(1)));
        emu_xhci_link(&emu, 1, EMU_XHCI_PLS_RESUME);
        emu_xhci_port_error(&emu, 1);
        emu_xhci_run(&emu, 500);
        CHECK(store(settled(1)));
    }
    done(0);
}

static const struct check_case cases[] = {
    { "speeds", speeds },
    { "shapes", shapes },
    { "no_page_size", no_page_size },
    { "no_ports", no_ports },
    { "reset_hangs", reset_hangs },
    { "halt_slow", halt_slow },
    { "small_windows", small_windows },
    { "handoff", handoff },
    { "psi_speeds", psi_speeds },
    { "odd_caps", odd_caps },
    { "intel", intel },
    { "no_64bit", no_64bit },
    { "irq", irq },
    { "host_errors", host_errors },
    { "restart_fails", restart_fails },
    { "vanish", vanish },
    { "sleep_kept", sleep_kept },
    { "sleep_lost", sleep_lost },
    { "sleep_fails", sleep_fails },
    { "sleep_busy", sleep_busy },
    { "suspend_resume", suspend_resume },
    { "over_current", over_current },
    { "port_errors", port_errors },
    { "ss_stuck", ss_stuck },
    { "give_up", give_up },
    { "reset_failures", reset_failures },
    { "device_reset", device_reset },
    { "sleep_partial", sleep_partial },
    { "suspend_endpoints", suspend_endpoints },
    { "resume_races", resume_races }
};

int main(int argc, char **argv) {
    size_t count = sizeof(cases) / sizeof(struct check_case);
    return check_main_iommu(argc, argv, cases, count, IOMMU);
}
