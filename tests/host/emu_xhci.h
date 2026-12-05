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

// An xHCI controller emulated at its registers (xHCI 1.2), for the xHCI
// driver's tests: its capability, operational, runtime, and doorbell
// registers, its extended capabilities, and its PCI configuration space. It
// runs the command ring, the event ring, the device contexts, and the transfer
// rings in the driver's DMA memory, which it reaches at their bus addresses,
// and its root ports lead to model devices. It runs whenever USBSTS is read,
// as tendril_hc_poll() does, and moves on with the fake clock.

#ifndef HOST__EMU_XHCI_H
#define HOST__EMU_XHCI_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <host/glue.h>
#include <host/model.h>

struct tendril_hc;

#define EMU_XHCI_PORTS 16
#define EMU_XHCI_SLOTS 32
#define EMU_XHCI_EXT_WORDS 256
#define EMU_XHCI_FAULTS 8
#define EMU_XHCI_ERRORS 8

// The register map by default: capability registers at 0, then the others.
#define EMU_XHCI_OP 0x80
#define EMU_XHCI_RT 0x1000
#define EMU_XHCI_DB 0x2000
#define EMU_XHCI_EXT 0x3000
#define EMU_XHCI_REGS_SIZE 0x4000

// Completion codes (xHCI 1.2, Table 6-90).
#define EMU_XHCI_CC_SUCCESS 1
#define EMU_XHCI_CC_DATA_BUFFER 2
#define EMU_XHCI_CC_BABBLE 3
#define EMU_XHCI_CC_TRANSACTION 4
#define EMU_XHCI_CC_TRB 5
#define EMU_XHCI_CC_STALL 6
#define EMU_XHCI_CC_RESOURCE 7
#define EMU_XHCI_CC_BANDWIDTH 8
#define EMU_XHCI_CC_NO_SLOTS 9
#define EMU_XHCI_CC_SLOT_NOT_ENABLED 11
#define EMU_XHCI_CC_SHORT_PACKET 13
#define EMU_XHCI_CC_RING_UNDERRUN 14
#define EMU_XHCI_CC_RING_OVERRUN 15
#define EMU_XHCI_CC_PARAMETER 17
#define EMU_XHCI_CC_BANDWIDTH_OVERRUN 18
#define EMU_XHCI_CC_CONTEXT_STATE 19
#define EMU_XHCI_CC_EVENT_RING_FULL 21
#define EMU_XHCI_CC_MISSED_SERVICE 23
#define EMU_XHCI_CC_RING_STOPPED 24
#define EMU_XHCI_CC_ABORTED 25
#define EMU_XHCI_CC_STOPPED 26
#define EMU_XHCI_CC_STOPPED_LENGTH_INVALID 27
#define EMU_XHCI_CC_STOPPED_SHORT 28
#define EMU_XHCI_CC_ISOCH_BUFFER_OVERRUN 31
#define EMU_XHCI_CC_SPLIT 36
// A command given this is never completed; a transfer, never answered.
#define EMU_XHCI_HANG 0
// A command given this runs as usual.
#define EMU_XHCI_RUN 0xff

// Command TRB types (xHCI 1.2, Table 6-91).
#define EMU_XHCI_ENABLE_SLOT 9
#define EMU_XHCI_DISABLE_SLOT 10
#define EMU_XHCI_ADDRESS_DEVICE 11
#define EMU_XHCI_CONFIGURE_ENDPOINT 12
#define EMU_XHCI_EVALUATE_CONTEXT 13
#define EMU_XHCI_RESET_ENDPOINT 14
#define EMU_XHCI_STOP_ENDPOINT 15
#define EMU_XHCI_SET_TR_DEQUEUE 16
#define EMU_XHCI_RESET_DEVICE 17

// Event TRB types.
#define EMU_XHCI_TRANSFER_EVENT 32
#define EMU_XHCI_COMMAND_COMPLETION 33
#define EMU_XHCI_PORT_STATUS_CHANGE 34
#define EMU_XHCI_HOST_CONTROLLER_EVENT 37

// USBSTS errors the controller can raise.
#define EMU_XHCI_HSE ((uint32_t)1 << 2)
#define EMU_XHCI_HCE ((uint32_t)1 << 12)

// Port link states (xHCI 1.2, Table 5-27).
#define EMU_XHCI_PLS_U0 0
#define EMU_XHCI_PLS_U3 3
#define EMU_XHCI_PLS_DISABLED 4
#define EMU_XHCI_PLS_RX_DETECT 5
#define EMU_XHCI_PLS_INACTIVE 6
#define EMU_XHCI_PLS_POLLING 7
#define EMU_XHCI_PLS_COMPLIANCE 10
#define EMU_XHCI_PLS_RESUME 15

// How a command abort goes: as xHCI 1.2, 4.6.1.2 has it, ignored, stopping the
// ring without completing the command, or completing the command without the
// Command Ring Stopped event.
#define EMU_XHCI_ABORT_NORMAL 0
#define EMU_XHCI_ABORT_IGNORED 1
#define EMU_XHCI_ABORT_NO_COMPLETION 2
#define EMU_XHCI_ABORT_NO_STOP_EVENT 3

struct emu_xhci_port {
    struct model_device *model;
    // A USB 3 port, as the generated protocol capabilities say.
    bool usb3;
    // PORTSC, but for the bits worked out when read.
    uint32_t sc;
    // The speed ID shown for the device; 0 for the default of its speed.
    uint8_t speed_id;
    // Something under way ends at `due`: a reset, a warm one, the link
    // training, or a change of the link state to `link_next`.
    uint64_t due;
    int action;
    uint32_t link_next;
    // Resets leave the port disabled, or never end.
    bool reset_fails;
    bool reset_hangs;
    // The USB 3 link never trains, staying in Polling.
    bool no_train;
    // The link does not go to U3 when asked, or does not come back from it.
    bool no_suspend;
    bool no_resume;
    // Cold Attach Status: a USB 3 link stuck in Compliance or Polling.
    bool cas;
    // Firmware's routing has the port elsewhere, for Intel port routing.
    bool routed_away;
};

// A transfer fault: the TD after `skip` others on the endpoint of `address` of
// `model` ends with `code` at its first TRB, halting the endpoint where
// `halt`, or goes unanswered where `code` is EMU_XHCI_HANG. A control
// transfer's fault may be its status stage's instead, and a halt may go
// unreported. The event may name the TD's TRB `trb` instead, its last where it
// has fewer, with `residual` bytes left where `fixed_residual`, rather than
// all of the TRB's.
struct emu_xhci_xfer_fault {
    struct model_device *model;
    uint8_t address;
    size_t skip;
    uint8_t code;
    bool halt;
    bool status;
    bool silent;
    size_t trb;
    bool fixed_residual;
    uint32_t residual;
};

// A command fault: the command of TRB type `type` after `skip` others ends
// with `code`, or is never completed where `code` is EMU_XHCI_HANG, `delay` ns
// after the controller came to it. An Enable Slot command given
// EMU_XHCI_CC_SUCCESS names `slot` as the slot it enabled. A command given 0
// runs as usual, once its delay is over.
struct emu_xhci_cmd_fault {
    uint8_t type;
    size_t skip;
    uint8_t code;
    uint8_t slot;
    uint64_t delay;
};

// An event the event ring has no room for yet.
struct emu_xhci_event {
    uint32_t d[4];
};

struct emu_xhci_ring {
    uint64_t deq;
    bool ccs;
};

struct emu_xhci_ep {
    int state;
    int type;
    uint16_t mps;
    uint8_t interval;
    struct emu_xhci_ring ring;
    // A stream endpoint's primary array, and the rings of its entries.
    bool lsa;
    uint64_t array;
    size_t num_streams;
    struct emu_xhci_ring *streams;
    // Not to be looked at again before then: an interrupt endpoint once an
    // interval, and a NAKed transfer a frame later.
    uint64_t next;
    // A control transfer whose setup and data stages ran waits for its status
    // stage, which ends with `status_code`.
    bool status_wait;
    int status_code;
    bool status_halt;
    // An isochronous ring ran dry, which is reported once.
    bool dry;
    // TDs seen, and the fault the one at `td_at` takes, or -1.
    size_t tds;
    uint64_t td_at;
    int td_fault;
    // A TD waits on the device or on its time.
    bool waiting;
};

struct emu_xhci_slot {
    bool enabled;
    int state;
    uint8_t address;
    uint8_t root_port;
    uint32_t route;
    struct emu_xhci_ep eps[32];
};

struct emu_xhci {
    struct glue_device dev;
    struct tendril_hc *hc;

    // Set before the controller is added. emu_xhci_init() gives defaults.
    uint16_t version;
    size_t num_ports;
    size_t max_slots;
    size_t num_scratch;
    bool csz;
    bool ac64;
    bool ppc;
    uint8_t max_psa;
    uint32_t pagesize;
    // The ports HCSPARAMS1 claims, SIZE_MAX for num_ports: those past
    // num_ports have no registers.
    size_t shown_ports;
    // Where the operational and runtime registers and the doorbells are, as
    // CAPLENGTH, RTSOFF, and DBOFF give them: EMU_XHCI_OP, EMU_XHCI_RT, and
    // EMU_XHCI_DB by default. The extended capabilities stay at EMU_XHCI_EXT.
    uint8_t caplength;
    uint32_t rtsoff;
    uint32_t dboff;
    // The capability registers' bits no field gives: HCSPARAMS1's MaxIntrs and
    // reserved bits, HCSPARAMS2's IST, ERST Max, reserved bits, and SPR,
    // HCCPARAMS1's flags but AC64, CSZ, and PPC, and the whole of HCSPARAMS3
    // and HCCPARAMS2.
    uint32_t hcs1_rest;
    uint32_t hcs2_rest;
    uint32_t hcc1_rest;
    uint32_t hcs3;
    uint32_t hcc2;
    // The USB Legacy Support capability, firmware owning the controller, and
    // firmware never letting go.
    bool legacy;
    bool bios_owned;
    bool bios_keeps;
    // The extended capabilities, as emu_xhci_init() generates them or as the
    // test writes them, and where they start, in dwords from 0.
    uint32_t ext[EMU_XHCI_EXT_WORDS];
    uint32_t xecp;
    // PCI configuration space, and whether the ports follow Intel's routing
    // registers there.
    uint8_t pci[256];
    bool intel_routing;
    // For tendril_hc_add().
    bool pci_mode;
    bool irq;
    uint32_t quirks;
    size_t regs_size;

    // Timings, in ns.
    uint64_t reset_ns;
    uint64_t cnr_ns;
    uint64_t halt_ns;
    uint64_t start_ns;
    uint64_t port_reset_ns;
    uint64_t train_ns;
    uint64_t save_ns;

    // Failures: the controller never leaving HCRST, never ready, never halting
    // or starting; saving or restoring its state failing or never ending.
    bool hcrst_hangs;
    bool cnr_hangs;
    bool halt_hangs;
    // Starts that never end, each counting it down.
    size_t start_hangs;
    bool save_fails;
    bool save_hangs;
    bool restore_fails;
    bool restore_hangs;
    // CRCR takes a write only once its upper half is written, rather than each
    // half as it is written.
    bool crcr_64;
    int abort_mode;
    // CRR reads 0 while the ring runs.
    bool crr_lies;
    // The clock moves on this much each time USBSTS is read, as it does while
    // a slow controller is waited for.
    uint64_t read_ns;
    // The command ring is not looked at.
    bool cmd_hold;
    // Neither are the transfer rings.
    bool xfer_hold;
    // It stopped without a word (see emu_xhci_freeze()).
    bool frozen;
    // Stop Endpoint reports the TD under way with this code, part way through
    // it where it has several TRBs, and leaves no dequeue pointer in the
    // endpoint's context.
    uint8_t stop_code;
    bool stop_mid_td;
    bool stop_bad_deq;
    // Ports keep their power across a reset, port power control or not.
    bool ports_powered;
    // Software's U3 sets PLC once the port is in U3.
    bool u3_plc;
    // A Missed Service Error names no TRB.
    bool missed_null;
    // A TD missed goes without a Missed Service Error.
    bool missed_silent;
    // A TD that a Link TRB splits mid-packet fails with a TRB Error, as xHCI
    // 1.2, 4.11.7.1 allows.
    bool strict_link;
    // Every register reads as all ones, as those of a controller taken away.
    bool gone;
    // Violations are counted without a word.
    bool quiet;
    // Where set, whether the controller has kept to the specification so far,
    // as the test has it. Once it has not, its DMA past the driver's memory is
    // a violation, which the IOMMU blocks; otherwise it is the driver's fault,
    // and stops the run at once.
    const bool *pristine;
    // What a read of a register gives the driver, from the value the emulator
    // holds. Not asked of the capability registers and PAGESIZE, on which the
    // emulator's own use of the driver's memory rests.
    uint32_t (*read_hook)(struct emu_xhci *emu, uint32_t offset, uint32_t value);

    struct emu_xhci_port ports[EMU_XHCI_PORTS];
    struct emu_xhci_cmd_fault cmd_faults[EMU_XHCI_FAULTS];
    struct emu_xhci_xfer_fault xfer_faults[EMU_XHCI_FAULTS];

    // What happened, for the tests to check.
    size_t errors;
    char error[EMU_XHCI_ERRORS][120];
    size_t commands[32];
    size_t resets;
    size_t aborts;
    size_t events;
    size_t ring_full;
    size_t interrupts;
    size_t tsp_resets;
    size_t td_size_errors;
    bool hcrst_while_running;
    uint32_t legacy_ctl;

    // Registers.
    uint32_t usbcmd;
    uint32_t usbsts;
    uint32_t dnctrl;
    uint64_t crcr;
    uint32_t crcr_lo;
    uint64_t dcbaap;
    uint32_t config;
    uint32_t iman;
    uint32_t imod;
    uint32_t erstsz;
    uint64_t erstba;
    uint64_t erdp;
    uint32_t erstba_lo;
    uint32_t erdp_lo;

    // State.
    uint64_t hcrst_end;
    uint64_t cnr_end;
    uint64_t halt_end;
    uint64_t start_end;
    uint64_t save_end;
    uint64_t restore_end;
    bool saved;
    bool lost;
    uint64_t mfindex_time;
    uint32_t mfindex;
    bool crr;
    struct emu_xhci_ring cmd;
    // The command at `cmd_at` was seen, and takes fault `cmd_fault`, or -1; a
    // command waits on its device.
    uint64_t cmd_at;
    uint64_t cmd_seen;
    int cmd_fault;
    bool cmd_waiting;
    // A doorbell was rung since the controller last ran.
    bool kicked;
    // Event ring: the segment, the index in it, and the producer cycle.
    size_t seg;
    size_t evt;
    bool pcs;
    bool full;
    struct emu_xhci_event *overflow;
    size_t num_overflow;
    size_t room_overflow;
    bool ir_pending;
    uint64_t imod_end;
    // Saved by Save State, back with Restore State.
    size_t saved_seg;
    size_t saved_evt;
    bool saved_pcs;
    struct emu_xhci_slot slots[EMU_XHCI_SLOTS + 1];
};

#define EMU_XHCI_DEV_EPS 30

// An endpoint of an emu_xhci_dev: its descriptor's fields, its SuperSpeed
// companion's, and what it does. An IN endpoint gives `give` bytes to each
// transfer while `ready` is not 0, which each counts down unless it is
// SIZE_MAX; an isochronous one gives them always. An OUT endpoint takes all.
struct emu_xhci_dev_ep {
    uint8_t address;
    uint8_t type;
    uint16_t mps;
    uint8_t interval;
    uint8_t burst;
    uint8_t attributes;
    uint16_t bytes_per_interval;
    size_t ready;
    size_t give;
    size_t taken;
    size_t transfers;
};

// A vendor device of one configuration whose interface 0 holds the endpoints
// given, with SuperSpeed companions and a BOS at SuperSpeed.
struct emu_xhci_dev {
    struct model_device device;
    uint8_t device_desc[18];
    uint8_t config[9 + 9 + EMU_XHCI_DEV_EPS * 13];
    const uint8_t *configs[1];
    uint8_t bos[22];
    struct emu_xhci_dev_ep eps[EMU_XHCI_DEV_EPS];
    size_t num_eps;
    uint16_t last_stream;
    // Function remote wakeup, which FUNCTION_SUSPEND arms at SuperSpeed.
    bool function_wake;
};

void emu_xhci_dev_init(
    struct emu_xhci_dev *dev,
    int speed,
    const struct emu_xhci_dev_ep *eps,
    size_t count
);

// A SuperSpeed hub: a model_hub whose requests and port status are those of
// USB 3.2 revision 1.1 chapter 10, its links training by themselves.
struct emu_xhci_ss_hub {
    struct model_hub hub;
    uint8_t device_desc[18];
    uint8_t config[31];
    uint8_t bos[22];
    uint8_t hub_desc[12];
    const uint8_t *configs[1];
    uint8_t depth;
    // A port's reset is a warm one; its link is in SS.Disabled.
    bool warm[MODEL_HUB_PORTS];
    bool off[MODEL_HUB_PORTS];
};

void emu_xhci_ss_hub_init(struct emu_xhci_ss_hub *hub, size_t num_ports);

// A controller of `usb2` USB 2 ports then `usb3` USB 3 ports, 64-bit, with
// port power control, 16 slots, 2 scratchpad buffers, streams, and its
// extended capabilities generated.
void emu_xhci_init(struct emu_xhci *emu, size_t usb2, size_t usb3);
// Generates the extended capabilities again, after the ports or the legacy
// support changed.
void emu_xhci_build_ext(struct emu_xhci *emu);
// Frees what the controller holds; after the controller is removed.
void emu_xhci_fini(struct emu_xhci *emu);

// Adds the controller to the library, with what the fields ask for.
int emu_xhci_add(struct emu_xhci *emu, struct tendril_hc **hc);

// Plugs `model` into root port `port`, from 1, or unplugs it with NULL.
void emu_xhci_plug(struct emu_xhci *emu, uint8_t port, struct model_device *model);
// The device on `port` signals a remote wakeup; false where it may not.
bool emu_xhci_wake(struct emu_xhci *emu, uint8_t port);
// Raises or ends an over-current on `port`.
void emu_xhci_over_current(struct emu_xhci *emu, uint8_t port, bool on);
// The link of `port` goes to `pls`, as a link that fails does.
void emu_xhci_link(struct emu_xhci *emu, uint8_t port, uint32_t pls);
// The port disables itself, as after a babble, setting PEC.
void emu_xhci_port_error(struct emu_xhci *emu, uint8_t port);
// A USB 3 link configuration error on `port`.
void emu_xhci_config_error(struct emu_xhci *emu, uint8_t port);
// Raises EMU_XHCI_HSE or EMU_XHCI_HCE.
void emu_xhci_fail(struct emu_xhci *emu, uint32_t error);
// It stops without a word, as on an error it never reports: it runs no more
// commands or transfers, posts no event, moves no port or MFINDEX on, heeds no
// doorbell, abort, Run/Stop, or state save, and raises no interrupt, while its
// registers read as they did, HCHalted included. A reset or a loss of power
// ends it.
void emu_xhci_freeze(struct emu_xhci *emu);
// The controller loses power, and the state its registers held.
void emu_xhci_power_loss(struct emu_xhci *emu);

struct emu_xhci_cmd_fault *emu_xhci_cmd_fail(
    struct emu_xhci *emu,
    uint8_t type,
    size_t skip,
    uint8_t code
);
struct emu_xhci_xfer_fault *emu_xhci_xfer_fail(
    struct emu_xhci *emu,
    struct model_device *model,
    uint8_t address,
    size_t skip,
    uint8_t code,
    bool halt
);
// Puts an event on the event ring as the controller would.
void emu_xhci_post(struct emu_xhci *emu, uint64_t param, uint32_t status, uint32_t control);
// Writes an event TRB `ahead` places past the event ring's enqueue pointer,
// within its segment, and leaves the pointer: with the producer's cycle bit,
// or the other where `stale`.
void emu_xhci_poke_event(struct emu_xhci *emu, size_t ahead, const uint32_t *d, bool stale);
// Writes dword `dword` of the output context of slot `slot`, entry `index`: 0
// for the slot's, a DCI for an endpoint's. False where the slot has none.
bool emu_xhci_poke_ctx(
    struct emu_xhci *emu,
    size_t slot,
    size_t index,
    size_t dword,
    uint32_t value
);
// Writes dword `dword` of the context of stream `stream` of endpoint `dci` of
// slot `slot`. False where the endpoint has no such stream.
bool emu_xhci_poke_stream(
    struct emu_xhci *emu,
    size_t slot,
    size_t dci,
    size_t stream,
    size_t dword,
    uint32_t value
);

// The slot of the device `model`, or 0.
uint8_t emu_xhci_slot(struct emu_xhci *emu, const struct model_device *model);
// Runs the controller: its time-driven changes, its command ring, and its
// transfer rings.
void emu_xhci_service(struct emu_xhci *emu);
// Whether the interrupter asserts its interrupt.
bool emu_xhci_irq_line(struct emu_xhci *emu);

// Runs the library and the controller for `ms` of fake time, calling
// tendril_hc_irq() whenever the interrupt is asserted in irq mode.
void emu_xhci_run(struct emu_xhci *emu, uint64_t ms);
// Runs them until `done(ctx)` holds, for at most `ms`; whether it held.
bool emu_xhci_run_until(
    struct emu_xhci *emu,
    bool (*done)(void *ctx),
    void *ctx,
    uint64_t ms
);
// Runs them until tendril_hc_ready(), for at most `ms`.
bool emu_xhci_settle(struct emu_xhci *emu, uint64_t ms);

#endif
