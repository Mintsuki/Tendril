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

// An OHCI 1.0a controller emulated at its registers, for the OHCI driver: it
// walks the driver's HCCA, endpoint descriptors, and transfer descriptors in
// memory, a frame each millisecond of the fake clock, and hands what they
// carry to models of devices behind its root ports and their hubs. It keeps
// count of what the driver does that the specification forbids.

#ifndef HOST__EMU_OHCI_H
#define HOST__EMU_OHCI_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <tendril/tendril.h>
#include <host/glue.h>

struct model_device;

#define EMU_OHCI_PORTS 15

// HcControl (OHCI 1.0a, 7.1.2)
#define EMU_OHCI_CLE ((uint32_t)1 << 4)
#define EMU_OHCI_BLE ((uint32_t)1 << 5)
#define EMU_OHCI_HCFS_MASK ((uint32_t)3 << 6)
#define EMU_OHCI_HCFS_RESET ((uint32_t)0 << 6)
#define EMU_OHCI_HCFS_RESUME ((uint32_t)1 << 6)
#define EMU_OHCI_HCFS_OPERATIONAL ((uint32_t)2 << 6)
#define EMU_OHCI_HCFS_SUSPEND ((uint32_t)3 << 6)
#define EMU_OHCI_IR ((uint32_t)1 << 8)
#define EMU_OHCI_RWC ((uint32_t)1 << 9)

// HcInterruptStatus and HcInterruptEnable (OHCI 1.0a, 7.1.4 and 7.1.5)
#define EMU_OHCI_SO ((uint32_t)1 << 0)
#define EMU_OHCI_WDH ((uint32_t)1 << 1)
#define EMU_OHCI_SF ((uint32_t)1 << 2)
#define EMU_OHCI_RD ((uint32_t)1 << 3)
#define EMU_OHCI_UE ((uint32_t)1 << 4)
#define EMU_OHCI_FNO ((uint32_t)1 << 5)
#define EMU_OHCI_RHSC ((uint32_t)1 << 6)
#define EMU_OHCI_OC ((uint32_t)1 << 30)
#define EMU_OHCI_MIE ((uint32_t)1 << 31)

// HcRhDescriptorA (OHCI 1.0a, 7.4.1)
#define EMU_OHCI_PSM ((uint32_t)1 << 8)
#define EMU_OHCI_NPS ((uint32_t)1 << 9)
#define EMU_OHCI_OCPM ((uint32_t)1 << 11)
#define EMU_OHCI_NOCP ((uint32_t)1 << 12)
#define EMU_OHCI_POTPGT(ms2) ((uint32_t)(ms2) << 24)

// Condition codes (OHCI 1.0a, Table 4-7)
#define EMU_OHCI_CC_NOERROR 0
#define EMU_OHCI_CC_CRC 1
#define EMU_OHCI_CC_BITSTUFFING 2
#define EMU_OHCI_CC_TOGGLE_MISMATCH 3
#define EMU_OHCI_CC_STALL 4
#define EMU_OHCI_CC_NOT_RESPONDING 5
#define EMU_OHCI_CC_PID_CHECK 6
#define EMU_OHCI_CC_UNEXPECTED_PID 7
#define EMU_OHCI_CC_DATA_OVERRUN 8
#define EMU_OHCI_CC_DATA_UNDERRUN 9
#define EMU_OHCI_CC_BUFFER_OVERRUN 12
#define EMU_OHCI_CC_BUFFER_UNDERRUN 13

// What firmware in System Management Mode does once asked to give the
// controller up (OHCI 1.0a, 5.1.1.3.3).
#define EMU_OHCI_SMM_RELEASE 0
#define EMU_OHCI_SMM_KEEP 1

// What the controller just wrote back, for a writeback hook: a general TD
// retired, one served part way or failed short of retiring, an isochronous TD
// retired, and one of its packets served short of that.
#define EMU_OHCI_WB_TD 0
#define EMU_OHCI_WB_PARTIAL 1
#define EMU_OHCI_WB_ITD 2
#define EMU_OHCI_WB_PACKET 3

struct emu_ohci_port {
    struct model_device *model;
    bool powered;
    bool enabled;
    bool suspended;
    bool resetting;
    bool resuming;
    bool over_current;
    uint64_t reset_end;
    uint64_t resume_end;
    // The change bits of HcRhPortStatus, CSC to PRSC, where it has them.
    uint32_t change;
    // Resets the port took, each of the controller's 10 ms.
    size_t resets;
};

// A fault to give transactions to function `address`, endpoint `endpoint` (its
// number), once `after` of them went through: the next `count` end with
// condition code `cc`, those of transmission errors retried as the controller
// does, three times in all.
struct emu_ohci_injection {
    uint8_t address;
    uint8_t endpoint;
    uint32_t cc;
    size_t after;
    size_t count;
};

#define EMU_OHCI_INJECTIONS 8
#define EMU_OHCI_CONTROLS 8
#define EMU_OHCI_CONTROL_DATA 8192
#define EMU_OHCI_DEVICES 32
#define EMU_OHCI_RECORDS 128

// A control transfer under way on an endpoint descriptor, from its SETUP.
struct emu_ohci_control {
    uint32_t ed;
    bool active;
    bool answered;
    uint8_t setup[8];
    uint8_t data[EMU_OHCI_CONTROL_DATA];
    size_t size;
    size_t pos;
    uint64_t used;
};

// A device's data toggles, as model_halt_bit() places its endpoints.
struct emu_ohci_toggles {
    struct model_device *model;
    uint32_t bits;
};

// An endpoint descriptor as the last frame left it.
struct emu_ohci_record {
    uint32_t ed;
    uint32_t head;
    uint32_t flags;
    uint32_t frame;
};

struct emu_ohci {
    struct glue_device device;
    struct tendril_hc *hc;
    bool irq;

    // The hardware, set after emu_ohci_init() and before the controller is
    // added: HcRevision, HcRhDescriptorA (whose NDP gives the ports) and B,
    // HcControl and HcFmInterval as firmware left them, the ports it left
    // powered, and the PCI configuration space.
    uint32_t revision;
    uint32_t rh_a;
    uint32_t rh_b;
    uint32_t boot_control;
    uint32_t boot_fm_interval;
    bool boot_powered;
    uint8_t pci[256];
    // SMM owns the controller while HcControl.IR is set, and does `smm` once
    // asked, after `smm_delay_ms`.
    int smm;
    uint64_t smm_delay_ms;
    // HcRhDescriptorA reads no ports this many times.
    size_t ndp_zero_reads;
    // HcCommandStatus.HCR never clears; a port reset lasts this many ms, 0 for
    // the 10 of OHCI 1.0a, 7.4.4.
    bool hcr_stuck;
    uint64_t port_reset_ms;
    // Ports read unpowered where NoPowerSwitching has them always powered.
    bool nps_reads_off;
    // The controller is gone, its registers reading all ones, or will be once
    // this many more registers were accessed.
    bool gone;
    size_t gone_after;
    // Transactions a transfer descriptor gets each time it is served, TDs the
    // control and bulk lists retire in a frame, and frames to come whose
    // periodic list goes unserved, as on a scheduling overrun.
    size_t td_packets;
    size_t td_budget;
    size_t skip_periodic;
    // Out of the specification, for the fuzzer: `writeback` is called with
    // each descriptor the controller writes back (EMU_OHCI_WB_*), and whatever
    // it changes in the TD and in HeadP stands; interrupt status bits in
    // `status_drop` are never raised, and bits in `rh_status_flip` and
    // `port_flip` read inverted in HcRhStatus and each HcRhPortStatus. Quiet,
    // nothing it sees against the specification is printed.
    void (*writeback)(struct emu_ohci *emu, uint32_t ed, uint32_t td, int kind);
    void *ctx;
    uint32_t status_drop;
    uint32_t rh_status_flip;
    uint32_t port_flip[EMU_OHCI_PORTS];
    bool quiet;
    // Fake time each read of HcInterruptStatus takes, as for a host slow to
    // poll, so that the library's busy waits for what never comes end soon.
    uint64_t poll_ns;

    // Registers.
    uint32_t control;
    uint32_t command;
    uint32_t status;
    uint32_t enable;
    uint32_t hcca;
    uint32_t period_current;
    uint32_t control_head;
    uint32_t control_current;
    uint32_t bulk_head;
    uint32_t bulk_current;
    uint32_t fm_interval;
    uint32_t fm_number;
    uint32_t periodic_start;
    uint32_t ls_threshold;
    uint32_t rh_status;
    struct emu_ohci_port ports[EMU_OHCI_PORTS];

    // The emulator's own state.
    uint64_t frame_next;
    uint64_t hcr_end;
    uint64_t smm_at;
    bool resetting;
    bool releasing;
    bool halted;
    // Made operational by its driver, since the last hardware reset.
    bool started;
    uint32_t done_head;
    uint32_t done_counter;
    uint64_t deadline;
    size_t accesses;
    size_t frames;
    uint64_t stamp;
    struct emu_ohci_injection injections[EMU_OHCI_INJECTIONS];
    struct emu_ohci_control controls[EMU_OHCI_CONTROLS];
    struct emu_ohci_toggles toggles[EMU_OHCI_DEVICES];
    struct emu_ohci_record records[EMU_OHCI_RECORDS];
    size_t num_records;

    // What was seen: interrupts raised, and against the specification, faults
    // (the first described in `fault`), data toggles out of step with the
    // device's, and HeadP changed under an endpoint descriptor neither halted
    // nor skipped since the frame before (OHCI 1.0a, 5.2.7.1.3).
    size_t irqs;
    size_t faults;
    char fault[160];
    size_t toggle_errors;
    size_t head_writes;
    // Transactions to an address two devices answered at, which collide.
    size_t collisions;
    // Bytes isochronous OUT packets carried, and IN ones gave.
    size_t iso_out;
    size_t iso_in;
};

// Sets the emulator up as a controller of `count` root ports, per-port power
// switched and over-current protected, left in reset by firmware.
void emu_ohci_init(struct emu_ohci *emu, size_t count);

// Adds the controller with `config`, whose type and ctx this sets; what
// tendril_hc_add() returns, the controller in emu->hc.
int emu_ohci_add(struct emu_ohci *emu, struct tendril_hc_config *config);
void emu_ohci_remove(struct emu_ohci *emu);

// Plugs `model` into root port `port`, from 1, or unplugs it with NULL.
void emu_ohci_plug(struct emu_ohci *emu, uint8_t port, struct model_device *model);
// Raises or ends an over-current on `port`, which the root hub reports per
// port or for itself, as HcRhDescriptorA has it.
void emu_ohci_over_current(struct emu_ohci *emu, uint8_t port, bool on);
// The port disables itself, as on babble from its device.
void emu_ohci_port_error(struct emu_ohci *emu, uint8_t port);
// The device on `port` signals a remote wakeup; false where it is not
// suspended or was not allowed to.
bool emu_ohci_wake(struct emu_ohci *emu, uint8_t port);
// A host system error: HcInterruptStatus.UE, and the controller stops.
void emu_ohci_fail(struct emu_ohci *emu);
// The controller loses power and comes back as a hardware reset leaves it.
void emu_ohci_power_loss(struct emu_ohci *emu);
// While `*lawful` is false, the controller was led to break the specification,
// which may take it past the driver's memory: an access there reads zeros and
// writes nothing, rather than stop the run. NULL for always lawful.
void emu_ohci_lawful(const bool *lawful);
// Adds a fault for transactions to come (see struct emu_ohci_injection).
void emu_ohci_inject(
    struct emu_ohci *emu,
    uint8_t address,
    uint8_t endpoint,
    uint32_t cc,
    size_t after,
    size_t count
);

// Whether the controller's interrupt line is raised.
bool emu_ohci_interrupting(struct emu_ohci *emu);

// Moves the clock on by `ms`, the controller running and the library not
// looking, as when it is slow to poll.
void emu_ohci_advance(struct emu_ohci *emu, uint64_t ms);
// Runs whatever fell due by now, before a test changes the state directly.
void emu_ohci_sync(struct emu_ohci *emu);

// Runs the controller for `ms` of fake time: in irq mode, polling only on an
// interrupt that tendril_hc_irq() takes, or when the last poll asked to be
// called again.
void emu_ohci_run(struct emu_ohci *emu, uint64_t ms);
// Runs it until `done(ctx)` holds, for at most `ms`; whether it held.
bool emu_ohci_run_until(struct emu_ohci *emu, bool (*done)(void *ctx), void *ctx, uint64_t ms);
// Polls, then runs it until tendril_hc_ready(), for at most `ms`.
bool emu_ohci_settle(struct emu_ohci *emu, uint64_t ms);

#endif
