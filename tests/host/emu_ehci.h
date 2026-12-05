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

// An EHCI controller emulated at its registers, after EHCI 1.0: capability and
// operational registers, the legacy support capability in PCI configuration
// space, root ports with models behind them, and the asynchronous and periodic
// schedules run from the driver's DMA memory a microframe at a time on the
// fake clock, with split transactions through the transaction translators of
// high-speed hub models.

#ifndef HOST__EMU_EHCI_H
#define HOST__EMU_EHCI_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <host/glue.h>
#include <host/model.h>

struct tendril_hc;

#define EMU_EHCI_PORTS 15

// PORTSC (EHCI 1.0, 2.3.9)
#define EMU_EHCI_CCS ((uint32_t)1 << 0)
#define EMU_EHCI_CSC ((uint32_t)1 << 1)
#define EMU_EHCI_PE ((uint32_t)1 << 2)
#define EMU_EHCI_PEC ((uint32_t)1 << 3)
#define EMU_EHCI_OCA ((uint32_t)1 << 4)
#define EMU_EHCI_OCC ((uint32_t)1 << 5)
#define EMU_EHCI_FPR ((uint32_t)1 << 6)
#define EMU_EHCI_SUSPEND ((uint32_t)1 << 7)
#define EMU_EHCI_PR ((uint32_t)1 << 8)
#define EMU_EHCI_PP ((uint32_t)1 << 12)
#define EMU_EHCI_PO ((uint32_t)1 << 13)

// USBCMD and USBSTS (EHCI 1.0, 2.3.1 and 2.3.2)
#define EMU_EHCI_RS ((uint32_t)1 << 0)
#define EMU_EHCI_HCRESET ((uint32_t)1 << 1)
#define EMU_EHCI_IAAD ((uint32_t)1 << 6)
#define EMU_EHCI_USBINT ((uint32_t)1 << 0)
#define EMU_EHCI_ERRINT ((uint32_t)1 << 1)
#define EMU_EHCI_PCD ((uint32_t)1 << 2)
#define EMU_EHCI_FLR ((uint32_t)1 << 3)
#define EMU_EHCI_HSE ((uint32_t)1 << 4)
#define EMU_EHCI_IAA ((uint32_t)1 << 5)
#define EMU_EHCI_HALTED ((uint32_t)1 << 12)

// Faults armed on an endpoint's transactions: a transaction error, which the
// controller retries while the error counter lasts; babble, which halts; a
// data buffer error, counted as a transaction error; the TT's ERR handshake on
// a split isochronous transaction; and a complete-split missed.
#define EMU_EHCI_FAULT_XACT 1
#define EMU_EHCI_FAULT_BABBLE 2
#define EMU_EHCI_FAULT_DBE 3
#define EMU_EHCI_FAULT_ERR 4
#define EMU_EHCI_FAULT_MMF 5

#define EMU_EHCI_FAULTS 16
#define EMU_EHCI_TOGGLES 256
#define EMU_EHCI_SPLITS 64
#define EMU_EHCI_TTS 16

// Any endpoint, for a fault.
#define EMU_EHCI_ANY_ENDPOINT 0xff

// What the controller wrote back, as its write hook is told: a qTD's token, a
// queue head's overlay, an iTD's transaction, or an siTD's state.
#define EMU_EHCI_WROTE_QTD 0
#define EMU_EHCI_WROTE_QH 1
#define EMU_EHCI_WROTE_ITD 2
#define EMU_EHCI_WROTE_SITD 3

struct emu_ehci_fault {
    struct model_device *model;
    uint8_t endpoint;
    int kind;
    size_t count;
};

struct emu_ehci_port {
    struct model_device *model;
    // The bits the port holds; CCS and the line status come from the model.
    uint32_t sc;
    uint64_t reset_start;
};

// The data toggle a device keeps for one of its endpoints.
struct emu_ehci_toggle {
    struct model_device *model;
    uint8_t endpoint;
    bool data1;
};

// A split transaction a TT carries, from its start-split to its
// complete-split: the QH or siTD, the qTD, and the outcome, ready once the
// TT's full-speed bus reaches `end` (in full-speed byte times from the start
// of the frame).
struct emu_ehci_split {
    bool used;
    uint32_t desc;
    uint32_t qtd;
    uint64_t frame;
    uint32_t start;
    size_t end;
    int status;
    uint32_t bits;
    size_t actual;
    size_t packets;
};

// How far a TT's full-speed bus is taken in the frame.
struct emu_ehci_tt {
    struct model_device *hub;
    size_t port;
    uint64_t frame;
    size_t busy;
};

struct emu_ehci {
    struct glue_device dev;

    // What emu_ehci_init() sets up, for a test to change before the controller
    // is added.
    size_t num_ports;
    bool ppc;
    size_t num_cc;
    bool ac64;
    uint8_t cap_length;
    uint16_t version;
    // HCCPARAMS' EECP, the first extended capability, and where the legacy
    // support capability is, which EECP leads to.
    uint8_t eecp;
    uint8_t legsup;
    uint8_t pci[256];
    // The firmware owns the controller, and lets go of it this long after the
    // OS asks, or never with UINT64_MAX.
    bool bios_owned;
    uint64_t bios_release_ns;
    // Another PCI function that pci_find() finds.
    bool other;
    uint16_t other_vendor;
    uint16_t other_device;
    uint8_t other_pci[256];
    // The run loop hands interrupts to tendril_hc_irq(), and polls only on one
    // or when a deadline is due.
    bool irq;

    // Faults of the controller: its registers read as all ones; it does not
    // halt when Run/Stop is cleared, nor run when it is set; HCRESET never
    // ends; the doorbell is never answered; a port's reset never ends; it
    // stopped without a word (see emu_ehci_freeze()).
    bool gone;
    bool no_halt;
    bool no_run;
    bool stuck_reset;
    bool no_iaa;
    bool stuck_port_reset;
    bool frozen;
    // A write that ends a resume with Suspend set suspends the port again.
    bool strict_suspend;
    // Queue heads of the asynchronous schedule run in a microframe, the
    // register keeping the next one (EHCI 1.0, 2.3.7); 0 for the whole ring.
    size_t async_budget;
    // The next status changes raise no interrupt.
    size_t lose_irqs;
    // The next microframes run no schedule, as on a controller starved of
    // memory bandwidth.
    size_t stall;
    // Hooks, NULL for none: `read_hook` gives the value the driver sees of
    // each register read, or PCI configuration space read where `pci` holds;
    // `write_hook` sees each descriptor the controller writes back, with an
    // iTD's transaction `index`, and may change it as hardware might.
    uint32_t (*read_hook)(
        struct emu_ehci *emu,
        bool pci,
        uint32_t offset,
        size_t size,
        uint32_t value
    );
    void (*write_hook)(struct emu_ehci *emu, int kind, uint32_t *desc, size_t index);

    // What the controller saw: accesses that EHCI 1.0 leaves undefined or a
    // schedule it cannot follow, data toggles that disagreed with the
    // device's, transactions that reached no device, and resumes ended with
    // Suspend written as one.
    size_t violations;
    size_t toggle_errors;
    size_t misroutes;
    size_t suspend_rewrites;
    size_t hc_resets;
    size_t doorbells;
    size_t irqs;
    size_t missed_splits;
    size_t port_resets[EMU_EHCI_PORTS];
    size_t legctl_writes;

    // Registers and state.
    uint32_t cmd;
    uint32_t sts;
    uint32_t intr;
    uint32_t frindex;
    uint32_t ctrldsseg;
    uint32_t periodic_base;
    uint32_t async_addr;
    uint32_t configflag;
    bool halted;
    uint64_t next_uframe;
    uint64_t frames;
    uint64_t bios_release_at;
    uint32_t hidden;
    bool active;
    bool doorbell_head;
    uint64_t deadline;
    struct emu_ehci_port ports[EMU_EHCI_PORTS];
    struct emu_ehci_fault faults[EMU_EHCI_FAULTS];
    struct emu_ehci_toggle toggles[EMU_EHCI_TOGGLES];
    struct emu_ehci_split splits[EMU_EHCI_SPLITS];
    struct emu_ehci_tt tts[EMU_EHCI_TTS];
};

// A controller of `num_ports` ports with switched power and a companion, its
// legacy support capability at 0x68 owned by no firmware, and PCI IDs of no
// known chipset.
void emu_ehci_init(struct emu_ehci *emu, size_t num_ports);
void emu_ehci_pci_ids(struct emu_ehci *emu, uint16_t vendor, uint16_t device, uint8_t revision);

// Adds the controller, on PCI or not, interrupting or polled; NULL where that
// fails, with the status in *status if it is not NULL.
struct tendril_hc *emu_ehci_add(
    struct emu_ehci *emu,
    bool pci,
    bool irq,
    uint32_t quirks,
    int *status
);

// Runs the controller up to the fake clock's time.
void emu_ehci_update(struct emu_ehci *emu);

// Plugs `model` into root port `port`, from 1, or unplugs it with NULL.
void emu_ehci_plug(struct emu_ehci *emu, size_t port, struct model_device *model);
// The device on a suspended root port signals a remote wakeup; false where it
// may not.
bool emu_ehci_wake(struct emu_ehci *emu, size_t port);
void emu_ehci_over_current(struct emu_ehci *emu, size_t port, bool on);
// The port is disabled by a port error, as babble past EOF2 does.
void emu_ehci_port_error(struct emu_ehci *emu, size_t port);
// A host system error halts the controller.
void emu_ehci_fail(struct emu_ehci *emu);
// It stops without a word, as on an error it never reports: it runs no more
// microframes, walks no schedule, answers no doorbell, raises no status, and
// heeds no Run/Stop, while its registers read as they did, HCHalted included.
// A reset ends it.
void emu_ehci_freeze(struct emu_ehci *emu);
// Sets USBSTS bits as the controller does, with a cause or without.
void emu_ehci_raise(struct emu_ehci *emu, uint32_t bits);
// The controller loses power, its registers back to their reset values.
void emu_ehci_power_loss(struct emu_ehci *emu);
// The next `count` transactions of `model`'s `endpoint` (with its direction
// bit, 0 for control) meet `kind`.
void emu_ehci_fault(
    struct emu_ehci *emu,
    struct model_device *model,
    uint8_t endpoint,
    int kind,
    size_t count
);
uint32_t emu_ehci_portsc(struct emu_ehci *emu, size_t port);
// Whether the controller interrupts.
bool emu_ehci_irq_line(struct emu_ehci *emu);

// Unplugs every root port and runs until every device is gone; whether they
// went within `ms`. Then removes the controller, for emu_ehci_remove().
bool emu_ehci_unplug_all(struct emu_ehci *emu, struct tendril_hc *hc, uint64_t ms);
void emu_ehci_remove(struct emu_ehci *emu, struct tendril_hc *hc);

// A vendor device for the controller's tests: one configuration whose
// interfaces and alternate settings hold the endpoints a test adds, each
// answering as the test sets it.
#define EMU_EHCI_DEV_ENDPOINTS 48
#define EMU_EHCI_DEV_CONFIG 1024
#define EMU_EHCI_DEV_INTERFACES 4
#define EMU_EHCI_DEV_ALTS 4

// Vendor requests: GIVE answers with `ctrl_size` bytes of the pattern, TAKE
// keeps its data, NEVER is not answered, and any other stalls.
#define EMU_EHCI_DEV_GIVE 0x10
#define EMU_EHCI_DEV_TAKE 0x11
#define EMU_EHCI_DEV_NEVER 0x12

struct emu_ehci_endpoint {
    uint8_t interface;
    uint8_t alt;
    uint8_t address;
    uint8_t type;
    uint16_t max_packet;
    uint8_t interval;
    // An IN transfer gets `give` bytes of the pattern, and an OUT one is
    // taken, while `ready` lasts (SIZE_MAX for ever); a NAK when it is 0.
    size_t give;
    size_t ready;
    // The next `fail_count` transfers answer `fail` instead.
    int fail;
    size_t fail_count;
    size_t transfers;
    size_t bytes;
    uint8_t seq;
};

struct emu_ehci_dev {
    struct model_device device;
    uint8_t device_desc[18];
    uint8_t config[EMU_EHCI_DEV_CONFIG];
    const uint8_t *configs[1];
    size_t num_endpoints;
    struct emu_ehci_endpoint endpoints[EMU_EHCI_DEV_ENDPOINTS];
    size_t ctrl_size;
    uint8_t taken[256];
    size_t taken_size;
    size_t resets;
};

void emu_ehci_dev_init(struct emu_ehci_dev *dev, int speed);
struct emu_ehci_endpoint *emu_ehci_dev_add(
    struct emu_ehci_dev *dev,
    uint8_t interface,
    uint8_t alt,
    uint8_t address,
    uint8_t type,
    uint16_t max_packet,
    uint8_t interval
);
// Writes the configuration descriptor, once the endpoints are added.
void emu_ehci_dev_build(struct emu_ehci_dev *dev);
// Byte `index` of the data the device gives in its `seq`th answer.
uint8_t emu_ehci_pattern(uint8_t seq, size_t index);

// Runs the controller and the library for `ms` of fake time.
void emu_ehci_run(struct emu_ehci *emu, struct tendril_hc *hc, uint64_t ms);
// Runs them until `done(ctx)` holds, for at most `ms`; whether it held.
bool emu_ehci_run_until(
    struct emu_ehci *emu,
    struct tendril_hc *hc,
    bool (*done)(void *ctx),
    void *ctx,
    uint64_t ms
);
// Runs them until tendril_hc_ready(), for at most `ms`.
bool emu_ehci_settle(struct emu_ehci *emu, struct tendril_hc *hc, uint64_t ms);

#endif
