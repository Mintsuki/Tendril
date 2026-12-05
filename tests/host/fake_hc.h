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

// A fake host controller in place of the xHCI driver, whose root ports lead to
// models of devices, and the loop that runs it on the fake clock.

#ifndef HOST__FAKE_HC_H
#define HOST__FAKE_HC_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <tendril/tendril.h>

struct model_device;
struct tendril_port_status;

#define FAKE_HC_PORTS 8

// The controller's operations, which a test may have fail, and offer or leave
// out where a controller driver may (see fake_hc_options).
#define FAKE_HC_OP_START 0
#define FAKE_HC_OP_DEVICE_INIT 1
#define FAKE_HC_OP_DEVICE_ADDRESS 2
#define FAKE_HC_OP_DEVICE_RESET 3
#define FAKE_HC_OP_EP0_UPDATE 4
#define FAKE_HC_OP_HUB_UPDATE 5
#define FAKE_HC_OP_CONFIGURE 6
#define FAKE_HC_OP_ENDPOINT_RESET 7
#define FAKE_HC_OP_ALLOC_STREAMS 8
#define FAKE_HC_OP_DEVICE_SUSPEND 9
#define FAKE_HC_OP_SUSPEND 10
#define FAKE_HC_OP_RESUME 11
#define FAKE_HC_OP_SUBMIT 12
#define FAKE_HC_OP_PORT_SET 13
#define FAKE_HC_OP_PORT_CLEAR 14
#define FAKE_HC_OPS 15

struct fake_hc_options {
    // Root ports that are SuperSpeed ones, bit n for port n + 1.
    uint32_t superspeed;
    // Operations offered that the fake leaves out by default (device_address,
    // device_reset, and device_suspend), and those left out that it offers
    // (hub_update, alloc_streams, suspend, and resume), bit n for FAKE_HC_OP
    // n.
    uint32_t offer;
    uint32_t omit;
    // Data buffers must lie below 4 GiB.
    bool data32;
    // The most streams an endpoint is given, or 0 for as many as asked.
    size_t max_streams;
    // A PCI controller of these IDs, its configuration space read through the
    // glue.
    bool pci;
    uint16_t vendor;
    uint16_t device;
    uint8_t revision;
    // The rest of tendril_hc_config.
    bool irq;
    uint32_t quirks;
};

// A root port, which a test may change, telling the core with
// fake_hc_changed().
struct fake_hc_port {
    struct model_device *model;
    bool enabled;
    bool suspended;
    bool resetting;
    uint64_t reset_end;
    uint16_t change;
    // A SuperSpeed port, whose link state, TENDRIL_SS_LINK_*, stands in for
    // the suspend bit, and whether its reset under way is a warm one.
    bool superspeed;
    uint8_t link;
    bool warm;
    // The power switched off, and an over-current reported.
    bool off;
    bool over_current;
    // Resets end with the port disabled, never end, or end without
    // C_PORT_RESET.
    bool reset_disables;
    bool reset_hangs;
    bool reset_quiet;
};

// Adds the fake controller, of `num_ports` root ports; one at a time.
struct tendril_hc *fake_hc_add(size_t num_ports);
// The same, as `options` asks, or with the defaults for NULL.
struct tendril_hc *fake_hc_add_with(size_t num_ports, const struct fake_hc_options *options);
void fake_hc_remove(struct tendril_hc *hc);

// From the `n`th call of operation `op` from here, counting from 1, `count`
// calls fail with `status`: returned, or, `async` being set, completed with,
// where the operation completes later. 0 for `n` fails none.
void fake_hc_fail_op(int op, size_t n, size_t count, int status, bool async);
// The calls of operation `op` since the controller was added.
size_t fake_hc_op_calls(int op);
// The options of the controller added, which a test may change as it runs.
struct fake_hc_options *fake_hc_live_options(void);

struct fake_hc_port *fake_hc_port(uint8_t port);
// Tells the core that root port `port` changed.
void fake_hc_changed(struct tendril_hc *hc, uint8_t port);
// Has `hook` see, and change, every root port status the core reads.
void fake_hc_status_hook(
    void (*hook)(uint8_t port, struct tendril_port_status *st, void *ctx),
    void *ctx
);
// The PCI command register as the core left it.
uint16_t fake_hc_pci_command(void);

// Plugs `model` into root port `port`, from 1, or unplugs it with NULL.
void fake_hc_plug(struct tendril_hc *hc, uint8_t port, struct model_device *model);

// Makes the controller fail, as on a host system error.
void fake_hc_fail(struct tendril_hc *hc);

// The device on root port `port` signals a remote wakeup; false where it is
// not suspended or was not allowed to.
bool fake_hc_wake(struct tendril_hc *hc, uint8_t port);

// Transfers to a device no longer there go unanswered until cancelled, rather
// than failing with TENDRIL_ERR_IO at once; until the controller is removed.
void fake_hc_absent_silent(bool silent);

// The controller fails once a root port is suspended; until it is removed.
void fake_hc_fail_on_suspend(bool fail);

// Transfers queued behind one that halted its pipe are retired at the next
// poll, rather than at once; until the controller is removed.
void fake_hc_retire_later(bool deferred);

// Transfers cancelled from here are never completed, as by a controller that
// lost them, but as the controller stops; until the controller is removed.
void fake_hc_cancel_hangs(bool hangs);

// Transfers that went well, and isochronous packets, are reported as having
// moved `extra` bytes more than they did, as by a broken controller; until the
// controller is removed.
void fake_hc_overreport(size_t extra);

// Each poll moves the clock on by `ms` first, as for calls of the core that
// poll until done; 0 for none, until the controller is removed.
void fake_hc_poll_step(uint64_t ms);

// Runs the controller for `ms` of fake time.
void fake_hc_run(struct tendril_hc *hc, uint64_t ms);
// Runs it until `done(ctx)` holds, for at most `ms`; whether it held.
bool fake_hc_run_until(
    struct tendril_hc *hc,
    bool (*done)(void *ctx),
    void *ctx,
    uint64_t ms
);
// Runs it until tendril_hc_ready(), for at most `ms`.
bool fake_hc_settle(struct tendril_hc *hc, uint64_t ms);

// Transfers the controller holds, waiting on their models.
size_t fake_hc_pending(void);

#endif
