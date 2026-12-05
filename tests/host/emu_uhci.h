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

// An emulated UHCI controller, after the UHCI 1.1 design guide: its I/O
// registers, its PCI configuration space with the legacy support register, the
// frame list it walks once a frame, its queue heads and transfer descriptors,
// and root ports leading to models of devices, with the faults a test asks
// for. It keeps to the glue's fake clock, catching up with it whenever a
// register is touched, and runs the controller added over it.

#ifndef HOST__EMU_UHCI_H
#define HOST__EMU_UHCI_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <tendril/tendril.h>
#include <host/glue.h>
#include <host/model.h>

#define EMU_UHCI_PORTS 8
#define EMU_UHCI_DEVICES 16
#define EMU_UHCI_FAULTS 16
#define EMU_UHCI_DATA 4096

// USBCMD
#define EMU_UHCI_CMD_RS ((uint16_t)0x0001)
#define EMU_UHCI_CMD_HCRESET ((uint16_t)0x0002)
#define EMU_UHCI_CMD_GRESET ((uint16_t)0x0004)
#define EMU_UHCI_CMD_EGSM ((uint16_t)0x0008)
#define EMU_UHCI_CMD_FGR ((uint16_t)0x0010)
#define EMU_UHCI_CMD_SWDBG ((uint16_t)0x0020)
#define EMU_UHCI_CMD_CF ((uint16_t)0x0040)
#define EMU_UHCI_CMD_MAXP ((uint16_t)0x0080)

// USBSTS
#define EMU_UHCI_STS_USBINT ((uint16_t)0x0001)
#define EMU_UHCI_STS_ERROR ((uint16_t)0x0002)
#define EMU_UHCI_STS_RESUME ((uint16_t)0x0004)
#define EMU_UHCI_STS_HSE ((uint16_t)0x0008)
#define EMU_UHCI_STS_HCPE ((uint16_t)0x0010)
#define EMU_UHCI_STS_HALTED ((uint16_t)0x0020)

// USBINTR
#define EMU_UHCI_INTR_TIMEOUT_CRC ((uint16_t)0x0001)
#define EMU_UHCI_INTR_RESUME ((uint16_t)0x0002)
#define EMU_UHCI_INTR_IOC ((uint16_t)0x0004)
#define EMU_UHCI_INTR_SHORT ((uint16_t)0x0008)

// PORTSC
#define EMU_UHCI_PORT_CCS ((uint16_t)0x0001)
#define EMU_UHCI_PORT_CSC ((uint16_t)0x0002)
#define EMU_UHCI_PORT_PE ((uint16_t)0x0004)
#define EMU_UHCI_PORT_PEC ((uint16_t)0x0008)
#define EMU_UHCI_PORT_RD ((uint16_t)0x0040)
#define EMU_UHCI_PORT_ALWAYS_ONE ((uint16_t)0x0080)
#define EMU_UHCI_PORT_LSDA ((uint16_t)0x0100)
#define EMU_UHCI_PORT_PR ((uint16_t)0x0200)
#define EMU_UHCI_PORT_SUSP ((uint16_t)0x1000)

// LEGSUP, at 0xc0 in PCI configuration space: the trap and SMI enables in the
// low byte, USBSMIEN among them, the trap statuses, and PIRQ routing.
#define EMU_UHCI_LEGSUP_SMI ((uint16_t)0x0010)
#define EMU_UHCI_LEGSUP_TRAPS ((uint16_t)0x8f00)
#define EMU_UHCI_LEGSUP_PIRQ ((uint16_t)0x2000)

// What SOFMOD holds after a reset.
#define EMU_UHCI_SOFMOD_DEFAULT 0x40

#define EMU_UHCI_PID_IN 0x69
#define EMU_UHCI_PID_OUT 0xe1
#define EMU_UHCI_PID_SETUP 0x2d

// What a fault does to the transactions it matches, which never reach the
// device: a STALL, a NAK, no answer, a bit stuffing error, babble, or a data
// buffer error. EMU_UHCI_FAULT_ACTLEN lets the transaction go as it would, but
// writes `value` as its ActLen. The rest are a controller's own: STATUS lets
// the transaction go, then flips the bits `value` gives of the status word's
// upper half as it writes it back; SKIP passes the TD over, leaving it as it
// is; SPURIOUS writes it back done, with `value` as its ActLen, and moves on
// without the transaction; and STAY lets the transaction go, but leaves the
// queue's element pointer on the TD.
#define EMU_UHCI_FAULT_STALL 1
#define EMU_UHCI_FAULT_NAK 2
#define EMU_UHCI_FAULT_TIMEOUT 3
#define EMU_UHCI_FAULT_BITSTUFF 4
#define EMU_UHCI_FAULT_BABBLE 5
#define EMU_UHCI_FAULT_BUFFER 6
#define EMU_UHCI_FAULT_ACTLEN 7
#define EMU_UHCI_FAULT_STATUS 8
#define EMU_UHCI_FAULT_SKIP 9
#define EMU_UHCI_FAULT_SPURIOUS 10
#define EMU_UHCI_FAULT_STAY 11

#define EMU_UHCI_ANY (-1)

struct emu_uhci_fault {
    int kind;
    // The transactions it matches: a device address and an endpoint number, or
    // EMU_UHCI_ANY, and a PID, or 0 for any.
    int address;
    int endpoint;
    uint8_t pid;
    // Matching transactions let through first, then how many it takes, 0 for
    // all that follow.
    size_t skip;
    size_t count;
    uint16_t value;
};

struct emu_uhci_port {
    struct model_device *model;
    // The bits of PORTSC the port holds: CSC, PE, PEC, RD, PR, and SUSP.
    uint16_t sc;
    // A controller reset disconnects the port until then.
    bool reconnecting;
    uint64_t reconnect;
    // Resume Detect reads as one until the EOP is out, after software cleared
    // it.
    bool rd_ending;
    uint64_t rd_end;
    uint64_t reset_start;
    // Misbehaviour: writes of PE ignored before one takes, the end of a reset
    // raising CSC and PEC, a reset that never ends, and bits that reads show
    // set, or clear, whatever the port holds.
    size_t enable_ignores;
    bool reset_changes;
    bool pr_stuck;
    uint16_t read_set;
    uint16_t read_clear;
    // Resets, those shorter than USB 2.0 7.1.7.5 allows a root port, writes of
    // PE that set it, and reads of PORTSC.
    size_t resets;
    size_t short_resets;
    size_t enables;
    size_t reads;
};

// What a device on the bus keeps beyond its model.
struct emu_uhci_device {
    struct model_device *model;
    // Data toggles, numbered as model_halt_bit() numbers endpoints.
    uint32_t toggles;
    // The control transfer under way on endpoint 0: its request, the model's
    // answer once it gave one, the bytes collected or answered, and those
    // sent.
    bool setup;
    struct model_setup request;
    bool answered;
    int answer;
    size_t length;
    size_t offset;
    uint8_t data[EMU_UHCI_DATA];
};

struct emu_uhci {
    // What the controller's ctx points to.
    struct glue_device glue;
    struct tendril_hc *hc;

    // The controller as emu_uhci_init() sets it up, to change before
    // emu_uhci_add(): its ports, whether it sits on PCI and its interrupt
    // reaches tendril_hc_irq(), the quirks it is added with, its IDs, what
    // PORTSC registers past the last port read as, and whether firmware left
    // it running.
    size_t num_ports;
    bool pci;
    bool irq;
    uint32_t quirks;
    uint16_t vendor;
    uint16_t device;
    uint8_t revision;
    uint16_t past_ports;
    bool bios_running;

    // Misbehaviour: the controller does not halt, does not run, or never ends
    // a reset; Resume Detect never clears; it is gone, its registers reading
    // as all ones; its interrupt never reaches the line; it stopped without a
    // word (see emu_uhci_freeze()).
    bool never_halt;
    bool never_run;
    bool never_reset;
    bool rd_stuck;
    bool gone;
    bool irq_lost;
    bool frozen;

    // Registers and PCI configuration space.
    uint16_t cmd;
    uint16_t sts;
    uint16_t intr;
    uint16_t frnum;
    uint32_t flbase;
    uint8_t sofmod;
    uint16_t pci_command;
    uint16_t legsup;
    struct emu_uhci_port ports[EMU_UHCI_PORTS];

    // The emulator's own: the frames being run, the one under way since
    // `frame_start` and the status it raises at its end with the causes of
    // USBINT, a reset under way, the faults asked for, the devices, and when
    // the run loop polls next.
    bool running;
    bool fresh;
    uint64_t frame_start;
    bool in_frame;
    uint16_t frame_sts;
    bool frame_ioc;
    bool frame_short;
    bool cause_ioc;
    bool cause_short;
    bool resetting;
    uint64_t reset_end;
    uint64_t greset_start;
    struct emu_uhci_fault faults[EMU_UHCI_FAULTS];
    size_t num_faults;
    struct emu_uhci_device devices[EMU_UHCI_DEVICES];
    size_t num_devices;
    uint64_t deadline;
    bool kick;

    // What the tests look at: frames run, interrupts taken and those
    // tendril_hc_irq() turned down, interrupts firmware took as SMIs, data
    // toggles that did not match, rules of the design guide or of USB that the
    // driver broke, accesses of the wrong size or outside the registers, PCI
    // configuration accesses, tokens by endpoint number, NAKs, and the resets,
    // with LEGSUP as the first found it.
    size_t frames;
    size_t irqs;
    size_t irqs_refused;
    size_t smis;
    size_t toggle_errors;
    size_t protocol_errors;
    size_t bad_accesses;
    size_t pci_accesses;
    size_t in_tokens[16];
    size_t out_tokens[16];
    size_t setups;
    size_t naks;
    size_t global_resets;
    size_t hc_resets;
    bool reset_seen;
    uint16_t legsup_at_reset;
};

// A controller of `num_ports` root ports, off PCI, polled, with nothing
// plugged in.
void emu_uhci_init(struct emu_uhci *emu, size_t num_ports);

// Adds the controller as set up; its status, with emu->hc set on success.
int emu_uhci_add(struct emu_uhci *emu);
void emu_uhci_remove(struct emu_uhci *emu);

// Plugs `model` into root port `port`, from 1, or unplugs what is there with
// NULL.
void emu_uhci_plug(struct emu_uhci *emu, size_t port, struct model_device *model);
// The device on a suspended port signals a remote wakeup; false where it is
// not suspended or was not allowed to.
bool emu_uhci_wake(struct emu_uhci *emu, size_t port);
// The port is disabled by a fault, as babble at the end of a frame does.
void emu_uhci_port_error(struct emu_uhci *emu, size_t port);

void emu_uhci_fault(struct emu_uhci *emu, const struct emu_uhci_fault *fault);
void emu_uhci_clear_faults(struct emu_uhci *emu);
// The controller stops on a host system error or a process error, the USBSTS
// bit given.
void emu_uhci_fail(struct emu_uhci *emu, uint16_t status);
// It raises the USBSTS bits given of its own accord, as one that misbehaves
// might: interrupt, error, and resume events with nothing behind them, or a
// halt with no error.
void emu_uhci_raise(struct emu_uhci *emu, uint16_t status);
// It is taken away: everything reads as all ones from then on.
void emu_uhci_vanish(struct emu_uhci *emu);
// It stops without a word, as on an error it never reports: it runs no more
// frames, walks no schedule, raises no status, and heeds no Run/Stop, while
// its registers read as they did, HCHalted included. A reset ends it.
void emu_uhci_freeze(struct emu_uhci *emu);
// It loses power, as in system sleep: registers and PCI configuration go back
// to their defaults, and devices lose their state.
void emu_uhci_power_loss(struct emu_uhci *emu);

// Brings the controller up to the fake clock.
void emu_uhci_sync(struct emu_uhci *emu);
// Whether its interrupt is asserted where it is routed to.
bool emu_uhci_irq_line(struct emu_uhci *emu);
// Queue heads that frame `frame`'s list entry leads to.
size_t emu_uhci_queue_heads(struct emu_uhci *emu, size_t frame);

// Runs the controller for `ms` of fake time, polling it, or in irq mode taking
// its interrupts and polling it when due.
void emu_uhci_run(struct emu_uhci *emu, uint64_t ms);
// Runs it until `done(ctx)` holds, for at most `ms`; whether it held.
bool emu_uhci_run_until(
    struct emu_uhci *emu,
    bool (*done)(void *ctx),
    void *ctx,
    uint64_t ms
);
// Runs it until tendril_hc_ready(), for at most `ms`.
bool emu_uhci_settle(struct emu_uhci *emu, uint64_t ms);

#endif
