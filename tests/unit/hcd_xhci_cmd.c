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

// The xHCI driver's commands and events over an emulated controller: commands
// that fail, time out, or are aborted; the command and event rings running
// full; events the driver does not expect; and allocations failing.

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
static struct model_hub hub;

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
    if (!emu_xhci_run_until(&emu, op_finished, op, 20000)) {
        return NEVER;
    }
    return op->status;
}

static bool xfer_done(void *ctx) {
    return tendril_transfer_done(ctx);
}

static int run_xfer(struct tendril_transfer *xfer) {
    int st = tendril_transfer_submit(xfer);
    if (st != TENDRIL_OK) {
        return st;
    }
    if (!emu_xhci_run_until(&emu, xfer_done, xfer, 10000)) {
        return NEVER;
    }
    return xfer->status;
}

static void prepare(
    struct tendril_transfer *xfer,
    struct tendril_endpoint *ep,
    void *buf,
    size_t len
) {
    tendril_transfer_init(xfer, ep);
    xfer->buffer = buf;
    xfer->length = len;
    xfer->timeout_ms = 2000;
}

static bool add(void) {
    int st = emu_xhci_add(&emu, &hc);
    CHECK(st == TENDRIL_OK);
    return st == TENDRIL_OK;
}

static void done(size_t errors) {
    if (hc != NULL) {
        tendril_hc_remove(hc);
        hc = NULL;
    }
    CHECK(emu.errors == errors);
    emu_xhci_fini(&emu);
}

static struct tendril_device *settled(uint8_t port) {
    CHECK(emu_xhci_settle(&emu, 20000));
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

static struct tendril_interface *data_interface(struct tendril_device *dev) {
    struct tendril_interface *intf = dev == NULL ? NULL : tendril_device_find_interface(dev, 0);
    if (intf == NULL) {
        CHECK(false);
        return NULL;
    }
    struct op op = { false, 0 };
    CHECK(finish(&op, tendril_interface_set_alt(intf, 1, op_done, &op)) == TENDRIL_OK);
    return intf;
}

static struct tendril_endpoint *find_ep(struct tendril_interface *intf, int type, int dir) {
    struct tendril_endpoint *ep = intf == NULL
                                ? NULL
                                : tendril_interface_find_endpoint(intf, type, dir);
    CHECK(ep != NULL);
    return ep;
}

static struct tendril_device *start_loop(int speed) {
    emu_xhci_init(&emu, 2, 2);
    if (!add()) {
        return NULL;
    }
    model_loop_init(&loop, speed);
    return plug(speed >= TENDRIL_SPEED_SUPER ? 3 : 1, &loop.device);
}

// Failures

// Commands of enumeration failing, after which the port tries again and the
// device comes up.
static void enum_failures(void) {
    static const struct {
        uint8_t type;
        uint8_t code;
        uint8_t slot;
        int speed;
    } table[] = {
        { EMU_XHCI_ENABLE_SLOT, EMU_XHCI_CC_NO_SLOTS, 0, TENDRIL_SPEED_HIGH },
        { EMU_XHCI_ENABLE_SLOT, EMU_XHCI_CC_SUCCESS, 0, TENDRIL_SPEED_HIGH },
        { EMU_XHCI_ENABLE_SLOT, EMU_XHCI_CC_SUCCESS, 17, TENDRIL_SPEED_HIGH },
        { EMU_XHCI_ENABLE_SLOT, EMU_XHCI_CC_SUCCESS, 1, TENDRIL_SPEED_HIGH },
        { EMU_XHCI_ADDRESS_DEVICE, EMU_XHCI_CC_TRANSACTION, 0, TENDRIL_SPEED_HIGH },
        { EMU_XHCI_EVALUATE_CONTEXT, EMU_XHCI_CC_PARAMETER, 0, TENDRIL_SPEED_FULL }
    };
    for (size_t i = 0; i < sizeof(table) / sizeof(table[0]); i++) {
        emu_xhci_init(&emu, 2, 2);
        if (add()) {
            model_loop_init(&loop2, TENDRIL_SPEED_HIGH);
            CHECK(store(plug(2, &loop2.device)));
            struct emu_xhci_cmd_fault *f = emu_xhci_cmd_fail(
                &emu, table[i].type, 0, table[i].code
            );
            f->slot = table[i].slot;
            model_loop_init(&loop, table[i].speed);
            emu_xhci_plug(&emu, 1, &loop.device);
            emu_xhci_run(&emu, 1000);
            CHECK(store(settled(1)));
        }
        done(0);
    }
}

static struct emu_xhci_dev dev_model;

// A configuration the controller refuses, alternate settings it refuses and
// takes, and a change of configuration.
static void configure_fails(void) {
    const struct emu_xhci_dev_ep eps[] = {
        { 0x81, TENDRIL_ENDPOINT_XFER_BULK, 512, 0, 0, 0, 0, 0, 0, 0, 0 }
    };
    emu_xhci_init(&emu, 2, 2);
    if (add()) {
        emu_xhci_cmd_fail(&emu, EMU_XHCI_CONFIGURE_ENDPOINT, 0, EMU_XHCI_CC_BANDWIDTH);
        emu_xhci_dev_init(&dev_model, TENDRIL_SPEED_HIGH, eps, 1);
        emu_xhci_plug(&emu, 2, &dev_model.device);
        CHECK(emu_xhci_settle(&emu, 5000));
        // The port enumerates the device again, which takes its endpoints.
        CHECK(glue_logged("endpoint setup") && settled(2) != NULL);
        struct op op = { false, 0 };
        model_loop_init(&loop, TENDRIL_SPEED_HIGH);
        struct tendril_device *dev = plug(1, &loop.device);
        struct tendril_interface *intf = tendril_device_find_interface(dev, 0);
        emu_xhci_cmd_fail(&emu, EMU_XHCI_CONFIGURE_ENDPOINT, 0, EMU_XHCI_CC_RESOURCE);
        int st = tendril_interface_set_alt(intf, 1, op_done, &op);
        CHECK(finish(&op, st) == TENDRIL_ERR_BANDWIDTH);
        CHECK(data_interface(dev) != NULL && store(dev));
        // Dropping the endpoints refused, which keeps them.
        emu_xhci_cmd_fail(&emu, EMU_XHCI_CONFIGURE_ENDPOINT, 0, EMU_XHCI_CC_RESOURCE);
        op.done = false;
        st = tendril_interface_set_alt(intf, 0, op_done, &op);
        CHECK(finish(&op, st) == TENDRIL_ERR_BANDWIDTH && store(dev));
        op.done = false;
        st = tendril_interface_set_alt(intf, 0, op_done, &op);
        CHECK(finish(&op, st) == TENDRIL_OK);
        CHECK(data_interface(dev) != NULL);
        op.done = false;
        st = tendril_device_set_configuration(dev, 2, op_done, &op);
        CHECK(finish(&op, st) == TENDRIL_OK && loop.device.configuration == 2);
        CHECK(store(dev));
    }
    done(0);
}

// An unconfiguration the controller refuses, which leaves it the endpoints,
// then the configuration set again: its endpoints take their places.
static void configure_kept(void) {
    const struct emu_xhci_dev_ep eps[] = {
        { 0x81, TENDRIL_ENDPOINT_XFER_BULK, 512, 0, 0, 0, 0, SIZE_MAX, 64, 0, 0 }
    };
    emu_xhci_init(&emu, 2, 2);
    if (add()) {
        emu_xhci_dev_init(&dev_model, TENDRIL_SPEED_HIGH, eps, 1);
        struct tendril_device *dev = plug(1, &dev_model.device);
        emu_xhci_cmd_fail(&emu, EMU_XHCI_CONFIGURE_ENDPOINT, 0, EMU_XHCI_CC_RESOURCE);
        struct op op = { false, 0 };
        int st = tendril_device_set_configuration(dev, 0, op_done, &op);
        CHECK(finish(&op, st) == TENDRIL_ERR_BANDWIDTH);
        op.done = false;
        st = tendril_device_set_configuration(dev, 1, op_done, &op);
        CHECK(finish(&op, st) == TENDRIL_OK);
        struct tendril_interface *intf = tendril_device_find_interface(dev, 0);
        struct tendril_endpoint *in = find_ep(intf, TENDRIL_ENDPOINT_XFER_BULK, TENDRIL_DIR_IN);
        uint8_t buf[512];
        struct tendril_transfer xfer;
        prepare(&xfer, in, buf, sizeof(buf));
        CHECK(run_xfer(&xfer) == TENDRIL_OK && xfer.actual == 64);
    }
    done(0);
}

// A Configure Endpoint completing with a code that commands never complete
// with, Short Packet: it failed, and the endpoints it was to drop stay.
static void configure_odd_code(void) {
    struct tendril_device *dev = start_loop(TENDRIL_SPEED_HIGH);
    struct tendril_interface *intf = data_interface(dev);
    if (intf != NULL) {
        emu_xhci_cmd_fail(&emu, EMU_XHCI_CONFIGURE_ENDPOINT, 0, EMU_XHCI_CC_SHORT_PACKET);
        struct op op = { false, 0 };
        int st = tendril_interface_set_alt(intf, 0, op_done, &op);
        CHECK(finish(&op, st) == TENDRIL_ERR_CONTROLLER);
        CHECK(tendril_interface_num_endpoints(intf) == 3 && store(dev));
    }
    done(0);
}

// The controller refusing the hub's fields.
static void hub_fails(void) {
    emu_xhci_init(&emu, 2, 2);
    if (add()) {
        model_hub_init(&hub, 2, TENDRIL_SPEED_HIGH);
        model_loop_init(&loop, TENDRIL_SPEED_FULL);
        model_hub_plug(&hub, 1, &loop.device);
        emu_xhci_cmd_fail(&emu, EMU_XHCI_CONFIGURE_ENDPOINT, 1, EMU_XHCI_CC_PARAMETER);
        emu_xhci_plug(&emu, 1, &hub.device);
        CHECK(emu_xhci_settle(&emu, 5000));
        CHECK(glue_logged("controller hub setup failed"));
    }
    done(0);
}

// A device unplugged whose slot the controller will not disable, whose memory
// is kept until the controller goes.
static void disable_fails(void) {
    emu_xhci_init(&emu, 2, 2);
    if (add()) {
        model_loop_init(&loop, TENDRIL_SPEED_HIGH);
        CHECK(store(plug(1, &loop.device)));
        emu_xhci_cmd_fail(&emu, EMU_XHCI_DISABLE_SLOT, 0, EMU_XHCI_CC_PARAMETER);
        emu_xhci_plug(&emu, 1, NULL);
        emu_xhci_run(&emu, 100);
        CHECK(glue_logged("left enabled"));
        model_loop_init(&loop2, TENDRIL_SPEED_SUPER);
        CHECK(store(plug(3, &loop2.device)));
    }
    done(0);
}

// A halt reported on endpoint 0 of a device unplugged, its Disable Slot
// queued: no Reset Endpoint follows that command, after which the slot's
// structures are gone, whether it disabled the slot or not.
static void halt_while_disabling(void) {
    for (size_t i = 0; i < 2; i++) {
        emu_xhci_init(&emu, 2, 2);
        if (add()) {
            model_loop_init(&loop, TENDRIL_SPEED_HIGH);
            CHECK(store(plug(1, &loop.device)));
            uint8_t slot = emu_xhci_slot(&emu, &loop.device);
            uint32_t ev = (uint32_t)EMU_XHCI_TRANSFER_EVENT << 10 | (uint32_t)1 << 16
                        | (uint32_t)slot << 24;
            if (i == 1) {
                emu_xhci_cmd_fail(&emu, EMU_XHCI_DISABLE_SLOT, 0, EMU_XHCI_CC_PARAMETER);
            }
            size_t resets = emu.commands[EMU_XHCI_RESET_ENDPOINT];
            emu.cmd_hold = true;
            emu_xhci_plug(&emu, 1, NULL);
            emu_xhci_run(&emu, 100);
            emu_xhci_post(&emu, 0, (uint32_t)EMU_XHCI_CC_STALL << 24, ev);
            emu_xhci_run(&emu, 5);
            emu.cmd_hold = false;
            emu_xhci_run(&emu, 100);
            CHECK(emu.commands[EMU_XHCI_RESET_ENDPOINT] == resets);
            CHECK(glue_logged("left enabled") == (i == 1));
        }
        done(0);
    }
}

// A device unplugged whose slot the controller lost, and finds not enabled
// (xHCI 1.2, 4.6.4): its memory goes with it.
static void disable_not_enabled(void) {
    emu_xhci_init(&emu, 2, 2);
    if (add()) {
        size_t before = glue_outstanding();
        model_loop_init(&loop, TENDRIL_SPEED_HIGH);
        CHECK(store(plug(1, &loop.device)));
        emu.slots[emu_xhci_slot(&emu, &loop.device)].enabled = false;
        emu_xhci_plug(&emu, 1, NULL);
        emu_xhci_run(&emu, 100);
        CHECK(!glue_logged("left enabled") && glue_outstanding() == before);
    }
    done(0);
}

// A device unplugged while its controller dies with its Disable Slot command
// outstanding: the slot's memory stays until the controller is reset, and the
// restart that follows knows nothing of the device.
static void disable_slot_dies(void) {
    emu_xhci_init(&emu, 2, 2);
    if (add()) {
        model_loop_init(&loop, TENDRIL_SPEED_HIGH);
        CHECK(store(plug(1, &loop.device)));
        emu.cmd_hold = true;
        emu_xhci_plug(&emu, 1, NULL);
        emu_xhci_run(&emu, 100);
        size_t resets = emu.resets;
        emu_xhci_fail(&emu, EMU_XHCI_HSE);
        emu.cmd_hold = false;
        emu_xhci_run(&emu, 100);
        CHECK(emu.resets > resets && !glue_logged("left enabled"));
        model_loop_init(&loop2, TENDRIL_SPEED_HIGH);
        CHECK(store(plug(2, &loop2.device)));
    }
    done(0);
}

// The commands of halt recovery and cancellation failing.
static void recovery_fails(void) {
    struct tendril_device *dev = start_loop(TENDRIL_SPEED_HIGH);
    struct tendril_interface *intf = data_interface(dev);
    if (intf != NULL) {
        struct tendril_endpoint *in = find_ep(intf, TENDRIL_ENDPOINT_XFER_BULK, TENDRIL_DIR_IN);
        struct tendril_endpoint *out = find_ep(intf, TENDRIL_ENDPOINT_XFER_BULK, TENDRIL_DIR_OUT);
        uint8_t buf[512];
        struct tendril_transfer xfer;
        emu_xhci_cmd_fail(&emu, EMU_XHCI_STOP_ENDPOINT, 0, EMU_XHCI_CC_PARAMETER);
        prepare(&xfer, in, buf, sizeof(buf));
        xfer.timeout_ms = 20;
        CHECK(run_xfer(&xfer) == TENDRIL_ERR_TIMEOUT);
        CHECK(glue_logged("Stop Endpoint failed"));
        emu_xhci_cmd_fail(&emu, EMU_XHCI_SET_TR_DEQUEUE, 0, EMU_XHCI_CC_PARAMETER);
        CHECK(run_xfer(&xfer) == TENDRIL_ERR_TIMEOUT);
        CHECK(glue_logged("Set TR Dequeue Pointer failed"));
        emu_xhci_cmd_fail(&emu, EMU_XHCI_RESET_ENDPOINT, 0, EMU_XHCI_CC_PARAMETER);
        emu_xhci_xfer_fail(&emu, &loop.device, 0x02, 0, EMU_XHCI_CC_TRANSACTION, true);
        prepare(&xfer, out, buf, 10);
        CHECK(run_xfer(&xfer) == TENDRIL_ERR_IO);
        CHECK(glue_logged("Reset Endpoint failed"));
    }
    done(0);
}

// Timeouts

// A command that never completes is aborted, the ring stopping and starting
// again for the command queued behind it.
static void cmd_abort(void) {
    struct tendril_device *dev = start_loop(TENDRIL_SPEED_HIGH);
    struct tendril_interface *intf = data_interface(dev);
    if (intf != NULL) {
        struct tendril_endpoint *in = find_ep(intf, TENDRIL_ENDPOINT_XFER_BULK, TENDRIL_DIR_IN);
        uint8_t buf[512];
        struct tendril_transfer xfer;
        prepare(&xfer, in, buf, sizeof(buf));
        xfer.timeout_ms = 0;
        CHECK(tendril_transfer_submit(&xfer) == TENDRIL_OK);
        emu_xhci_cmd_fail(&emu, EMU_XHCI_ADDRESS_DEVICE, 0, EMU_XHCI_HANG);
        model_loop_init(&loop2, TENDRIL_SPEED_HIGH);
        emu_xhci_plug(&emu, 2, &loop2.device);
        emu_xhci_run(&emu, 1000);
        tendril_transfer_cancel(&xfer);
        CHECK(emu_xhci_run_until(&emu, xfer_done, &xfer, 10000));
        CHECK(xfer.status == TENDRIL_ERR_CANCELLED && emu.aborts == 1);
        CHECK(store(settled(2)) && store(dev));
    }
    done(0);
}

// An abort on a controller that takes CRCR only once its upper half is written
// (xHCI 1.2, 5.4.5), which stops the ring all the same.
static void abort_64bit(void) {
    emu_xhci_init(&emu, 2, 2);
    emu.crcr_64 = true;
    if (add()) {
        emu_xhci_cmd_fail(&emu, EMU_XHCI_ADDRESS_DEVICE, 0, EMU_XHCI_HANG);
        model_loop_init(&loop, TENDRIL_SPEED_HIGH);
        size_t resets = emu.resets;
        CHECK(store(plug(1, &loop.device)));
        CHECK(emu.aborts == 1 && emu.resets == resets);
    }
    done(0);
}

// A Stop Endpoint that the controller passes without a completion, the
// commands after it completing: it is taken as aborted before the Disable Slot
// frees the device's memory, its own included.
static void cmd_skipped(void) {
    struct tendril_device *dev = start_loop(TENDRIL_SPEED_HIGH);
    struct tendril_interface *intf = dev == NULL ? NULL : data_interface(dev);
    if (intf != NULL) {
        struct tendril_endpoint *in = find_ep(intf, TENDRIL_ENDPOINT_XFER_BULK, TENDRIL_DIR_IN);
        uint8_t slot = emu_xhci_slot(&emu, &loop.device);
        uint8_t buf[512];
        struct tendril_transfer xfer;
        prepare(&xfer, in, buf, sizeof(buf));
        CHECK(tendril_transfer_submit(&xfer) == TENDRIL_OK);
        emu_xhci_run(&emu, 5);
        uint64_t trb = emu.slots[slot].eps[3].ring.deq;
        emu_xhci_cmd_fail(&emu, EMU_XHCI_STOP_ENDPOINT, 0, EMU_XHCI_HANG);
        tendril_transfer_cancel(&xfer);
        uint32_t ok = (uint32_t)EMU_XHCI_CC_SUCCESS << 24;
        uint32_t ev = (uint32_t)EMU_XHCI_TRANSFER_EVENT << 10 | (uint32_t)3 << 16
                    | (uint32_t)slot << 24;
        emu_xhci_post(&emu, trb, ok, ev);
        CHECK(emu_xhci_run_until(&emu, xfer_done, &xfer, 10));
        uint64_t stop = emu.cmd.deq;
        emu_xhci_plug(&emu, 1, NULL);
        emu_xhci_run(&emu, 200);
        CHECK(emu.commands[EMU_XHCI_DISABLE_SLOT] == 0);
        uint32_t cmd_ev = (uint32_t)EMU_XHCI_COMMAND_COMPLETION << 10 | (uint32_t)slot << 24;
        // The Reset Endpoint and the Disable Slot queued after it. The
        // controller, which never disabled the slot, goes on reading its ring,
        // no longer the driver's memory.
        static const bool pristine = false;
        emu.quiet = true;
        emu.pristine = &pristine;
        emu_xhci_post(&emu, stop + 16, ok, cmd_ev);
        emu_xhci_post(&emu, stop + 32, ok, cmd_ev);
        emu_xhci_run(&emu, 100);
        CHECK(tendril_hc_port_device(hc, 1) == NULL);
        tendril_hc_remove(hc);
        hc = NULL;
        emu.errors = 0;
    }
    done(0);
}

// Aborts that go wrong: ignored, ending no command, or never reporting the
// ring stopped; a ring that is not running; and a command of halt recovery or
// cancellation, which cannot be aborted. The controller is taken for dead, and
// started again.
static void cmd_dead(void) {
    for (size_t i = 0; i < 5; i++) {
        struct tendril_device *dev = start_loop(TENDRIL_SPEED_HIGH);
        struct tendril_interface *intf = data_interface(dev);
        if (intf == NULL) {
            done(0);
            continue;
        }
        size_t resets = emu.resets;
        if (i < 2) {
            emu.abort_mode = (int)i + EMU_XHCI_ABORT_IGNORED;
            emu_xhci_cmd_fail(&emu, EMU_XHCI_ADDRESS_DEVICE, 0, EMU_XHCI_HANG);
            model_loop_init(&loop2, TENDRIL_SPEED_HIGH);
            emu_xhci_plug(&emu, 2, &loop2.device);
            emu_xhci_run(&emu, 12000);
            emu.abort_mode = EMU_XHCI_ABORT_NORMAL;
        } else if (i == 2) {
            // The abort's timer runs out with nothing on the ring, and the
            // next command waits for a ring never started again.
            emu.abort_mode = EMU_XHCI_ABORT_NO_STOP_EVENT;
            emu_xhci_cmd_fail(&emu, EMU_XHCI_DISABLE_SLOT, 0, EMU_XHCI_HANG);
            emu_xhci_plug(&emu, 1, NULL);
            emu_xhci_run(&emu, 12000);
            // An abort that never ended keeps the controller from sleeping.
            CHECK(tendril_hc_suspend(hc, false) == TENDRIL_ERR_BUSY);
            model_loop_init(&loop2, TENDRIL_SPEED_HIGH);
            emu_xhci_plug(&emu, 2, &loop2.device);
            emu_xhci_run(&emu, 6000);
            emu.abort_mode = EMU_XHCI_ABORT_NORMAL;
        } else {
            struct tendril_endpoint *in = find_ep(
                intf, TENDRIL_ENDPOINT_XFER_BULK, TENDRIL_DIR_IN
            );
            uint8_t buf[512];
            struct tendril_transfer xfer;
            prepare(&xfer, in, buf, sizeof(buf));
            xfer.timeout_ms = 10;
            if (i == 3) {
                // The ring seen not running when its command times out.
                emu.crr_lies = true;
                emu_xhci_cmd_fail(&emu, EMU_XHCI_ADDRESS_DEVICE, 0, EMU_XHCI_HANG);
                model_loop_init(&loop2, TENDRIL_SPEED_HIGH);
                emu_xhci_plug(&emu, 2, &loop2.device);
                emu_xhci_run(&emu, 6000);
            } else {
                emu_xhci_cmd_fail(&emu, EMU_XHCI_STOP_ENDPOINT, 0, EMU_XHCI_HANG);
                CHECK(run_xfer(&xfer) == TENDRIL_ERR_TIMEOUT);
            }
            emu.crr_lies = false;
            emu_xhci_run(&emu, 100);
            emu_xhci_plug(&emu, 1, NULL);
            model_loop_init(&loop2, TENDRIL_SPEED_HIGH);
            emu_xhci_plug(&emu, 2, &loop2.device);
        }
        CHECK(emu.resets > resets);
        CHECK(store(settled(2)));
        done(0);
    }
}

// A controller taken for dead as it runs halts before the transfers it had
// complete, which then no longer reach their buffers.
static bool halted_seen;

// The controller stops without a word, its registers reading as they did, as a
// transfer times out: the Stop Endpoint of its cancel never completes, so the
// controller is taken for dead. Still reading as running, it is never reset
// (xHCI 1.2, 5.4.1), and it is given up on once its restarts fail.
static void silent_stop(void) {
    struct tendril_device *dev = start_loop(TENDRIL_SPEED_HIGH);
    struct tendril_interface *intf = data_interface(dev);
    if (intf != NULL) {
        struct tendril_endpoint *in = find_ep(intf, TENDRIL_ENDPOINT_XFER_BULK, TENDRIL_DIR_IN);
        uint8_t buf[512];
        struct tendril_transfer xfer;
        prepare(&xfer, in, buf, sizeof(buf));
        xfer.timeout_ms = 10;
        emu_xhci_freeze(&emu);
        CHECK(run_xfer(&xfer) == TENDRIL_ERR_TIMEOUT);
        CHECK(glue_logged("command timed out"));
        emu_xhci_run(&emu, 1000);
        CHECK(glue_logged("did not halt") && tendril_hc_port_device(hc, 1) == NULL);
    }
    done(0);
}

static void note_halted(struct tendril_transfer *xfer) {
    (void)xfer;
    halted_seen = (emu.usbsts & 1) != 0;
}

static void dead_halts_first(void) {
    struct tendril_device *dev = start_loop(TENDRIL_SPEED_HIGH);
    struct tendril_interface *intf = data_interface(dev);
    if (intf != NULL) {
        struct tendril_endpoint *in = find_ep(intf, TENDRIL_ENDPOINT_XFER_BULK, TENDRIL_DIR_IN);
        uint8_t buf[512];
        struct tendril_transfer xfer;
        prepare(&xfer, in, buf, sizeof(buf));
        xfer.timeout_ms = 10;
        xfer.callback = note_halted;
        halted_seen = false;
        emu_xhci_cmd_fail(&emu, EMU_XHCI_STOP_ENDPOINT, 0, EMU_XHCI_HANG);
        CHECK(run_xfer(&xfer) == TENDRIL_ERR_TIMEOUT && halted_seen);
    }
    done(0);
}

// A controller taken for dead with a cancellation's Stop Endpoint outstanding
// on an endpoint that halted without a word: the halt's recovery is not queued
// on the dead controller.
static void dead_stop_halted(void) {
    struct tendril_device *dev = start_loop(TENDRIL_SPEED_HIGH);
    struct tendril_interface *intf = data_interface(dev);
    if (intf != NULL) {
        struct tendril_endpoint *out = find_ep(intf, TENDRIL_ENDPOINT_XFER_BULK, TENDRIL_DIR_OUT);
        uint8_t buf[16] = { 0 };
        struct tendril_transfer xfer;
        prepare(&xfer, out, buf, sizeof(buf));
        xfer.timeout_ms = 10;
        emu_xhci_xfer_fail(&emu, &loop.device, 0x02, 0, EMU_XHCI_CC_STALL, true)->silent = true;
        emu_xhci_cmd_fail(&emu, EMU_XHCI_STOP_ENDPOINT, 0, EMU_XHCI_HANG);
        CHECK(run_xfer(&xfer) == TENDRIL_ERR_TIMEOUT);
        CHECK(emu.commands[EMU_XHCI_RESET_ENDPOINT] == 0);
    }
    done(0);
}

static bool slot_asked(void *ctx) {
    (void)ctx;
    return emu.commands[EMU_XHCI_ENABLE_SLOT] != 0;
}

// A transfer on endpoint 0 of a device whose Enable Slot has yet to complete,
// which has no slot to run it on.
static void transfer_before_slot(void) {
    emu_xhci_init(&emu, 2, 2);
    if (add()) {
        emu_xhci_cmd_fail(&emu, EMU_XHCI_ENABLE_SLOT, 0, EMU_XHCI_HANG);
        model_loop_init(&loop, TENDRIL_SPEED_HIGH);
        emu_xhci_plug(&emu, 1, &loop.device);
        CHECK(emu_xhci_run_until(&emu, slot_asked, NULL, 2000));
        struct tendril_device *dev = tendril_hc_port_device(hc, 1);
        CHECK(dev != NULL);
        if (dev != NULL) {
            uint8_t buf[18];
            struct tendril_transfer xfer;
            prepare(&xfer, tendril_device_ep0(dev), buf, sizeof(buf));
            xfer.setup.request_type = TENDRIL_DIR_IN;
            xfer.setup.request = TENDRIL_REQ_GET_DESCRIPTOR;
            xfer.setup.value = tendril_le16(TENDRIL_DT_DEVICE << 8);
            xfer.setup.length = tendril_le16(sizeof(buf));
            CHECK(tendril_transfer_submit(&xfer) == TENDRIL_ERR_INVALID);
        }
    }
    done(0);
}

// A controller that dies with the Configure Endpoint of an unconfiguration
// outstanding, whose endpoints the core then frees: the restart that follows
// knows nothing of them.
static void dead_unconfiguring(void) {
    struct tendril_device *dev = start_loop(TENDRIL_SPEED_HIGH);
    if (data_interface(dev) != NULL) {
        emu_xhci_cmd_fail(&emu, EMU_XHCI_CONFIGURE_ENDPOINT, 0, EMU_XHCI_HANG);
        struct op op = { false, 0 };
        CHECK(tendril_device_set_configuration(dev, 0, op_done, &op) == TENDRIL_OK);
        emu_xhci_run(&emu, 100);
        CHECK(!op.done && emu.commands[EMU_XHCI_CONFIGURE_ENDPOINT] != 0);
        size_t resets = emu.resets;
        emu_xhci_fail(&emu, EMU_XHCI_HSE);
        CHECK(finish(&op, TENDRIL_OK) != TENDRIL_OK);
        emu_xhci_run(&emu, 100);
        CHECK(emu.resets > resets && store(settled(1)));
    }
    done(0);
}

// A controller that dies with the Stop Endpoint of a device's suspend
// outstanding: the suspend fails.
static void dead_suspending(void) {
    struct tendril_device *dev = start_loop(TENDRIL_SPEED_HIGH);
    if (dev != NULL) {
        emu_xhci_cmd_fail(&emu, EMU_XHCI_STOP_ENDPOINT, 0, EMU_XHCI_HANG);
        struct op op = { false, 0 };
        CHECK(tendril_device_suspend(dev, false, op_done, &op) == TENDRIL_OK);
        emu_xhci_run(&emu, 100);
        CHECK(!op.done && emu.commands[EMU_XHCI_STOP_ENDPOINT] == 1);
        emu_xhci_fail(&emu, EMU_XHCI_HSE);
        CHECK(finish(&op, TENDRIL_OK) != TENDRIL_OK);
    }
    done(0);
}

// Rings full

#define BIG_DEVICES 9

static struct emu_xhci_dev big[BIG_DEVICES];
static struct tendril_transfer big_xfers[BIG_DEVICES][30];
static uint8_t big_buf[64];

// More commands than the ring holds: every endpoint of nine devices stopped at
// once.
static void cmd_ring_full(void) {
    struct emu_xhci_dev_ep eps[30];
    memset(eps, 0, sizeof(eps));
    for (size_t i = 0; i < 15; i++) {
        eps[i].address = (uint8_t)(0x81 + i);
        eps[i].type = TENDRIL_ENDPOINT_XFER_BULK;
        eps[i].mps = 512;
        eps[15 + i].address = (uint8_t)(0x01 + i);
        eps[15 + i].type = TENDRIL_ENDPOINT_XFER_BULK;
        eps[15 + i].mps = 512;
    }
    emu_xhci_init(&emu, BIG_DEVICES, 0);
    if (add()) {
        for (size_t d = 0; d < BIG_DEVICES; d++) {
            emu_xhci_dev_init(&big[d], TENDRIL_SPEED_HIGH, eps, 30);
            emu_xhci_plug(&emu, (uint8_t)(d + 1), &big[d].device);
        }
        CHECK(emu_xhci_settle(&emu, 30000));
        emu.xfer_hold = true;
        for (size_t d = 0; d < BIG_DEVICES; d++) {
            struct tendril_device *dev = tendril_hc_port_device(hc, (uint8_t)(d + 1));
            struct tendril_interface *intf = dev == NULL
                                           ? NULL
                                           : tendril_device_find_interface(dev, 0);
            for (size_t e = 0; intf != NULL && e < 30; e++) {
                prepare(&big_xfers[d][e], tendril_interface_endpoint(intf, e), big_buf, 64);
                CHECK(tendril_transfer_submit(&big_xfers[d][e]) == TENDRIL_OK);
            }
        }
        emu_xhci_run(&emu, 5);
        emu.cmd_hold = true;
        for (size_t d = 0; d < BIG_DEVICES; d++) {
            for (size_t e = 0; e < 30; e++) {
                tendril_transfer_cancel(&big_xfers[d][e]);
            }
        }
        emu_xhci_run(&emu, 5);
        emu.cmd_hold = false;
        emu.xfer_hold = false;
        for (size_t d = 0; d < BIG_DEVICES; d++) {
            for (size_t e = 0; e < 30; e++) {
                CHECK(emu_xhci_run_until(&emu, xfer_done, &big_xfers[d][e], 5000));
            }
        }
        CHECK(emu.commands[EMU_XHCI_STOP_ENDPOINT] >= BIG_DEVICES * 30);
    }
    done(0);
}

#define FLOOD 1000

static struct tendril_transfer flood[2][FLOOD];

// More events at once than the event ring holds.
static void event_ring_full(void) {
    const struct emu_xhci_dev_ep eps[] = {
        { 0x01, TENDRIL_ENDPOINT_XFER_BULK, 512, 0, 0, 0, 0, 0, 0, 0, 0 },
        { 0x02, TENDRIL_ENDPOINT_XFER_BULK, 512, 0, 0, 0, 0, 0, 0, 0, 0 }
    };
    emu_xhci_init(&emu, 2, 2);
    if (add()) {
        emu_xhci_dev_init(&big[0], TENDRIL_SPEED_HIGH, eps, 2);
        struct tendril_device *dev = plug(1, &big[0].device);
        struct tendril_interface *intf = dev == NULL
                                       ? NULL
                                       : tendril_device_find_interface(dev, 0);
        if (intf != NULL) {
            emu.xfer_hold = true;
            for (size_t e = 0; e < 2; e++) {
                for (size_t i = 0; i < FLOOD; i++) {
                    prepare(&flood[e][i], tendril_interface_endpoint(intf, e), big_buf, 1);
                    CHECK(tendril_transfer_submit(&flood[e][i]) == TENDRIL_OK);
                }
            }
            emu.xfer_hold = false;
            for (size_t e = 0; e < 2; e++) {
                for (size_t i = 0; i < FLOOD; i++) {
                    CHECK(emu_xhci_run_until(&emu, xfer_done, &flood[e][i], 5000));
                    CHECK(flood[e][i].status == TENDRIL_OK);
                }
            }
            CHECK(emu.ring_full != 0 && glue_logged("event ring full"));
        }
    }
    done(0);
}

// Events the driver does not expect

static void stray_events(void) {
    struct tendril_device *dev = start_loop(TENDRIL_SPEED_HIGH);
    struct tendril_interface *intf = data_interface(dev);
    if (intf != NULL) {
        struct tendril_endpoint *in = find_ep(intf, TENDRIL_ENDPOINT_XFER_BULK, TENDRIL_DIR_IN);
        uint8_t slot = emu_xhci_slot(&emu, &loop.device);
        uint32_t xfer_ev = (uint32_t)EMU_XHCI_TRANSFER_EVENT << 10;
        uint32_t cmd_ev = (uint32_t)EMU_XHCI_COMMAND_COMPLETION << 10;
        uint32_t ok = (uint32_t)EMU_XHCI_CC_SUCCESS << 24;
        // The command ring stopped with nothing on it.
        emu_xhci_post(&emu, 0, (uint32_t)EMU_XHCI_CC_RING_STOPPED << 24, cmd_ev);
        emu_xhci_run(&emu, 5);
        uint64_t link = emu.slots[slot].eps[3].ring.deq + 16 * 1023;
        // Transfer events for no slot, slots never enabled, an endpoint not
        // configured, a ring that ran dry, and a TRB no transfer has.
        emu_xhci_post(&emu, 0, ok, xfer_ev | (uint32_t)3 << 16);
        emu_xhci_post(&emu, 0, ok, xfer_ev | (uint32_t)3 << 16 | (uint32_t)200 << 24);
        emu_xhci_post(&emu, 0, ok, xfer_ev | (uint32_t)3 << 16 | (uint32_t)9 << 24);
        emu_xhci_post(&emu, 0, ok, xfer_ev | (uint32_t)31 << 16 | (uint32_t)slot << 24);
        uint32_t underrun = (uint32_t)EMU_XHCI_CC_RING_UNDERRUN << 24;
        emu_xhci_post(&emu, 0, underrun, xfer_ev | (uint32_t)3 << 16 | (uint32_t)slot << 24);
        emu_xhci_post(&emu, 16, ok, xfer_ev | (uint32_t)3 << 16 | (uint32_t)slot << 24);
        uint32_t stall = (uint32_t)EMU_XHCI_CC_STALL << 24;
        emu_xhci_post(&emu, 16, stall, xfer_ev | (uint32_t)3 << 16 | (uint32_t)slot << 24);
        // Completions of no command, and of a TRB of the ring no command is
        // at; the ring stopped with nothing on it.
        emu_xhci_post(&emu, 16, ok, cmd_ev);
        uint64_t ring = emu.crcr & ~(uint64_t)0x3f;
        emu_xhci_post(&emu, ring + 16 * 200, ok, cmd_ev);
        // Host controller events, and events of other types.
        uint32_t hce = (uint32_t)EMU_XHCI_HOST_CONTROLLER_EVENT << 10;
        emu_xhci_post(&emu, 0, (uint32_t)EMU_XHCI_CC_TRB << 24, hce);
        emu_xhci_post(&emu, 0, (uint32_t)EMU_XHCI_CC_EVENT_RING_FULL << 24, hce);
        emu_xhci_post(&emu, 0, ok, (uint32_t)39 << 10);
        emu_xhci_post(&emu, (uint64_t)99 << 24, ok, (uint32_t)EMU_XHCI_PORT_STATUS_CHANGE << 10);
        emu_xhci_run(&emu, 100);
        CHECK(glue_logged("unknown command") && glue_logged("host controller event 5"));
        // A success for the first TRB of a TD of several, which only its last
        // reports: its buffer is mapped in two runs, which the TD takes a TRB
        // each for.
        static uint8_t far[3 * 65536];
        uintptr_t base = ((uintptr_t)far + 65535) & ~(uintptr_t)65535;
        struct tendril_transfer xfer;
        prepare(&xfer, in, (uint8_t *)(base + 65536 - 100), 600);
        xfer.timeout_ms = 0;
        glue_map_split(65536);
        CHECK(tendril_transfer_submit(&xfer) == TENDRIL_OK);
        glue_map_split(0);
        emu_xhci_run(&emu, 5);
        uint64_t first = emu.slots[slot].eps[3].ring.deq;
        emu_xhci_post(&emu, first, ok, xfer_ev | (uint32_t)3 << 16 | (uint32_t)slot << 24);
        // An event for the ring's Link TRB, which no transfer holds, and one
        // for no TRB's start.
        emu_xhci_post(&emu, link, ok, xfer_ev | (uint32_t)3 << 16 | (uint32_t)slot << 24);
        emu_xhci_post(&emu, first + 8, ok, xfer_ev | (uint32_t)3 << 16 | (uint32_t)slot << 24);
        emu_xhci_run(&emu, 5);
        CHECK(!tendril_transfer_done(&xfer));
        tendril_transfer_cancel(&xfer);
        CHECK(emu_xhci_run_until(&emu, xfer_done, &xfer, 1000));
        CHECK(store(dev));
    }
    done(0);
}

// Changes to a device's contexts waiting for the one under way

// Interface 0 has bulk IN 0x81 alone, or with bulk OUT 0x02 in its alternate
// setting 1; interface 1 has bulk OUT 0x03, or nothing in its alternate
// setting 1.
static const uint8_t two_device[] = {
    18, TENDRIL_DT_DEVICE, 0x00, 0x02, 0, 0, 0, 64, 0x34, 0x12, 0x00, 0x03, 0x00, 0x01, 0, 0, 0, 1
};
static const uint8_t two_config[] = {
    9, TENDRIL_DT_CONFIGURATION, 73, 0, 2, 1, 0, 0xc0, 0,
    9, TENDRIL_DT_INTERFACE, 0, 0, 1, TENDRIL_CLASS_VENDOR, 0, 0, 0,
    7, TENDRIL_DT_ENDPOINT, 0x81, TENDRIL_ENDPOINT_XFER_BULK, 0x00, 0x02, 0,
    9, TENDRIL_DT_INTERFACE, 0, 1, 2, TENDRIL_CLASS_VENDOR, 0, 0, 0,
    7, TENDRIL_DT_ENDPOINT, 0x81, TENDRIL_ENDPOINT_XFER_BULK, 0x00, 0x02, 0,
    7, TENDRIL_DT_ENDPOINT, 0x02, TENDRIL_ENDPOINT_XFER_BULK, 0x00, 0x02, 0,
    9, TENDRIL_DT_INTERFACE, 1, 0, 1, TENDRIL_CLASS_VENDOR, 0, 0, 0,
    7, TENDRIL_DT_ENDPOINT, 0x03, TENDRIL_ENDPOINT_XFER_BULK, 0x00, 0x02, 0,
    9, TENDRIL_DT_INTERFACE, 1, 1, 0, TENDRIL_CLASS_VENDOR, 0, 0, 0
};
static const uint8_t *const two_configs[] = {
    two_config
};
static struct model_device two;

static struct tendril_device *two_setup(void) {
    emu_xhci_init(&emu, 2, 2);
    if (!add()) {
        return NULL;
    }
    memset(&two, 0, sizeof(struct model_device));
    two.speed = TENDRIL_SPEED_HIGH;
    two.device = two_device;
    two.configs = two_configs;
    two.num_configs = 1;
    return plug(1, &two);
}

static void delay_configure(uint64_t ms) {
    emu_xhci_cmd_fail(&emu, EMU_XHCI_CONFIGURE_ENDPOINT, 0, EMU_XHCI_RUN)->delay = ms * MS;
}

static void deferrals(void) {
    struct tendril_device *dev = two_setup();
    if (dev != NULL) {
        struct tendril_interface *i0 = tendril_device_find_interface(dev, 0);
        struct tendril_interface *i1 = tendril_device_find_interface(dev, 1);
        struct op a = { false, 0 };
        struct op b = { false, 0 };
        // Interface 1 losing its endpoint while interface 0's change runs,
        // then getting it back.
        for (size_t alt = 1; alt < 3; alt++) {
            delay_configure(30);
            a.done = false;
            b.done = false;
            CHECK(tendril_interface_set_alt(i0, alt % 2, op_done, &a) == TENDRIL_OK);
            emu_xhci_run(&emu, 2);
            CHECK(tendril_interface_set_alt(i1, alt % 2, op_done, &b) == TENDRIL_OK);
            CHECK(finish(&a, TENDRIL_OK) == TENDRIL_OK && finish(&b, TENDRIL_OK) == TENDRIL_OK);
        }
        // Two halts cleared at once.
        struct tendril_endpoint *e0 = tendril_interface_endpoint(i0, 0);
        struct tendril_endpoint *e1 = tendril_interface_endpoint(i1, 0);
        delay_configure(30);
        a.done = false;
        b.done = false;
        CHECK(tendril_endpoint_clear_halt(e0, op_done, &a) == TENDRIL_OK);
        CHECK(tendril_endpoint_clear_halt(e1, op_done, &b) == TENDRIL_OK);
        CHECK(finish(&a, TENDRIL_OK) == TENDRIL_OK && finish(&b, TENDRIL_OK) == TENDRIL_OK);
        // The device going while a change waits.
        delay_configure(100);
        a.done = false;
        b.done = false;
        CHECK(tendril_endpoint_clear_halt(e0, op_done, &a) == TENDRIL_OK);
        emu_xhci_run(&emu, 5);
        CHECK(tendril_interface_set_alt(i1, 1, op_done, &b) == TENDRIL_OK);
        emu_xhci_plug(&emu, 1, NULL);
        CHECK(finish(&b, TENDRIL_OK) == TENDRIL_ERR_NO_DEVICE);
        CHECK(finish(&a, TENDRIL_OK) != NEVER);
        // The slot is disabled once the change is over.
        emu_xhci_run(&emu, 200);
    }
    done(0);
}

// The controller failing while a change waits, and while a reset of an
// endpoint's sequence waits for its halt recovery.
static void deferred_death(void) {
    struct tendril_device *dev = two_setup();
    if (dev != NULL) {
        struct tendril_interface *i0 = tendril_device_find_interface(dev, 0);
        struct tendril_interface *i1 = tendril_device_find_interface(dev, 1);
        struct op a = { false, 0 };
        struct op b = { false, 0 };
        delay_configure(100);
        struct tendril_endpoint *e0 = tendril_interface_endpoint(i0, 0);
        CHECK(tendril_endpoint_clear_halt(e0, op_done, &a) == TENDRIL_OK);
        emu_xhci_run(&emu, 5);
        CHECK(tendril_interface_set_alt(i1, 1, op_done, &b) == TENDRIL_OK);
        emu_xhci_fail(&emu, EMU_XHCI_HSE);
        CHECK(finish(&a, TENDRIL_OK) == TENDRIL_ERR_CONTROLLER);
        CHECK(finish(&b, TENDRIL_OK) != NEVER);
        emu_xhci_run(&emu, 100);
    }
    done(0);
    dev = start_loop(TENDRIL_SPEED_HIGH);
    struct tendril_interface *intf = data_interface(dev);
    if (intf != NULL) {
        struct tendril_endpoint *in = find_ep(intf, TENDRIL_ENDPOINT_XFER_BULK, TENDRIL_DIR_IN);
        loop.device.halted |= model_halt_bit(0x81);
        emu_xhci_cmd_fail(&emu, EMU_XHCI_SET_TR_DEQUEUE, 0, EMU_XHCI_RUN)->delay = 100 * MS;
        uint8_t buf[512];
        struct tendril_transfer xfer;
        prepare(&xfer, in, buf, sizeof(buf));
        CHECK(run_xfer(&xfer) == TENDRIL_ERR_STALL);
        struct op op = { false, 0 };
        CHECK(tendril_endpoint_clear_halt(in, op_done, &op) == TENDRIL_OK);
        emu_xhci_run(&emu, 20);
        emu_xhci_fail(&emu, EMU_XHCI_HSE);
        CHECK(finish(&op, TENDRIL_OK) == TENDRIL_ERR_CONTROLLER);
    }
    done(0);
    // The reset that waited fails for memory once the recovery is over.
    dev = start_loop(TENDRIL_SPEED_HIGH);
    intf = data_interface(dev);
    if (intf != NULL) {
        struct tendril_endpoint *in = find_ep(intf, TENDRIL_ENDPOINT_XFER_BULK, TENDRIL_DIR_IN);
        loop.device.halted |= model_halt_bit(0x81);
        emu_xhci_cmd_fail(&emu, EMU_XHCI_SET_TR_DEQUEUE, 0, EMU_XHCI_RUN)->delay = 100 * MS;
        uint8_t buf[512];
        struct tendril_transfer xfer;
        prepare(&xfer, in, buf, sizeof(buf));
        CHECK(run_xfer(&xfer) == TENDRIL_ERR_STALL);
        struct op op = { false, 0 };
        CHECK(tendril_endpoint_clear_halt(in, op_done, &op) == TENDRIL_OK);
        emu_xhci_run(&emu, 20);
        glue_fail_alloc(1);
        CHECK(finish(&op, TENDRIL_OK) == TENDRIL_ERR_NO_MEMORY);
        glue_fail_alloc(0);
        CHECK(store(dev));
    }
    done(0);
}

// The controller removed while a configuration change's Configure Endpoint
// waits: the change fails, undone, and the endpoints it was to add are given
// back with those it was to drop.
static void removed_configuring(void) {
    struct tendril_device *dev = start_loop(TENDRIL_SPEED_HIGH);
    struct tendril_interface *intf = data_interface(dev);
    if (intf != NULL) {
        struct op op = { false, 0 };
        emu_xhci_cmd_fail(&emu, EMU_XHCI_CONFIGURE_ENDPOINT, 0, EMU_XHCI_HANG);
        CHECK(tendril_interface_set_alt(intf, 0, op_done, &op) == TENDRIL_OK);
        emu_xhci_run(&emu, 5);
        tendril_hc_remove(hc);
        hc = NULL;
        CHECK(op.done && op.status != TENDRIL_OK);
    }
    done(0);
}

// A controller found taken away before it starts.
static void gone_at_start(void) {
    emu_xhci_init(&emu, 2, 2);
    emu.gone = true;
    CHECK(emu_xhci_add(&emu, &hc) == TENDRIL_ERR_NO_DEVICE && hc == NULL);
    done(0);
}

// Allocations failing

// Runs `scenario` with each allocation it makes failing in turn, from the
// first, until it reaches none set to fail. Everything is given back each
// time, and the controller sees nothing wrong.
static void each_failure(bool (*scenario)(size_t n)) {
    for (size_t n = 1; n < 10000; n++) {
        glue_reset();
        glue_iommu(IOMMU);
        bool reached = scenario(n);
        glue_fail_alloc(0);
        if (hc != NULL) {
            tendril_hc_remove(hc);
            hc = NULL;
        }
        emu_xhci_fini(&emu);
        if (!CHECK(glue_outstanding() == 0 && emu.errors == 0) || !reached) {
            break;
        }
    }
}

// Whether the `n`th allocation from `before` was reached.
static bool reached(size_t before, size_t n) {
    return glue_allocations() - before >= n;
}

static bool fail_start(size_t n) {
    emu_xhci_init(&emu, 2, 2);
    emu.num_scratch = 3;
    glue_fail_alloc(n);
    if (emu_xhci_add(&emu, &hc) == TENDRIL_OK) {
        model_loop_init(&loop, TENDRIL_SPEED_HIGH);
        emu_xhci_plug(&emu, 1, &loop.device);
        emu_xhci_settle(&emu, 3000);
    }
    return reached(0, n);
}

static void alloc_start(void) {
    each_failure(fail_start);
}

static bool fail_device(size_t n) {
    emu_xhci_init(&emu, 2, 2);
    if (emu_xhci_add(&emu, &hc) != TENDRIL_OK) {
        return false;
    }
    size_t before = glue_allocations();
    glue_fail_alloc(n);
    model_loop_init(&loop, TENDRIL_SPEED_HIGH);
    emu_xhci_plug(&emu, 1, &loop.device);
    emu_xhci_settle(&emu, 3000);
    struct tendril_device *dev = tendril_hc_port_device(hc, 1);
    struct tendril_interface *intf = dev == NULL ? NULL : tendril_device_find_interface(dev, 0);
    struct op op = { false, 0 };
    if (intf != NULL && finish(&op, tendril_interface_set_alt(intf, 1, op_done, &op)) == 0) {
        struct tendril_endpoint *in = tendril_interface_find_endpoint(
            intf, TENDRIL_ENDPOINT_XFER_BULK, TENDRIL_DIR_IN
        );
        struct tendril_endpoint *out = tendril_interface_find_endpoint(
            intf, TENDRIL_ENDPOINT_XFER_BULK, TENDRIL_DIR_OUT
        );
        static uint8_t buf[64];
        static struct tendril_transfer xfer;
        prepare(&xfer, out, buf, sizeof(buf));
        (void)run_xfer(&xfer);
        prepare(&xfer, in, buf, sizeof(buf));
        (void)run_xfer(&xfer);
        op.done = false;
        (void)finish(&op, tendril_endpoint_clear_halt(in, op_done, &op));
        op.done = false;
        (void)finish(&op, tendril_device_suspend(dev, false, op_done, &op));
        op.done = false;
        (void)finish(&op, tendril_device_resume(dev, op_done, &op));
        op.done = false;
        (void)finish(&op, tendril_device_reset(dev, op_done, &op));
        op.done = false;
        (void)finish(&op, tendril_interface_set_alt(intf, 0, op_done, &op));
    }
    emu_xhci_plug(&emu, 1, NULL);
    emu_xhci_run(&emu, 100);
    return reached(before, n);
}

static void alloc_device(void) {
    each_failure(fail_device);
}

static struct emu_xhci_dev streamer;

// The allocations of a request for streams, after the core's own: the stream
// context array, the array of rings, each ring, and the command.
static void alloc_streams_request(void) {
    const struct emu_xhci_dev_ep eps[] = {
        { 0x81, TENDRIL_ENDPOINT_XFER_BULK, 1024, 0, 0, 4, 0, SIZE_MAX, 10, 0, 0 }
    };
    for (size_t n = 1; n <= 6; n++) {
        emu_xhci_init(&emu, 2, 2);
        if (add()) {
            emu_xhci_dev_init(&streamer, TENDRIL_SPEED_SUPER, eps, 1);
            struct tendril_device *dev = plug(3, &streamer.device);
            struct tendril_interface *intf = dev == NULL
                                           ? NULL
                                           : tendril_device_find_interface(dev, 0);
            struct tendril_endpoint *ep = intf == NULL
                                        ? NULL
                                        : tendril_interface_endpoint(intf, 0);
            if (ep != NULL) {
                struct op op = { false, 0 };
                size_t streams = 2;
                glue_fail_alloc(n);
                int st = tendril_endpoint_alloc_streams(&ep, 1, &streams, op_done, &op);
                CHECK(finish(&op, st) == TENDRIL_ERR_NO_MEMORY);
                glue_fail_alloc(0);
                op.done = false;
                streams = 2;
                st = tendril_endpoint_alloc_streams(&ep, 1, &streams, op_done, &op);
                CHECK(finish(&op, st) == TENDRIL_OK);
            }
        }
        done(0);
    }
}

static bool fail_streams(size_t n) {
    const struct emu_xhci_dev_ep eps[] = {
        { 0x81, TENDRIL_ENDPOINT_XFER_BULK, 1024, 0, 0, 4, 0, SIZE_MAX, 10, 0, 0 },
        { 0x02, TENDRIL_ENDPOINT_XFER_BULK, 1024, 0, 0, 4, 0, 0, 0, 0, 0 }
    };
    emu_xhci_init(&emu, 2, 2);
    if (emu_xhci_add(&emu, &hc) != TENDRIL_OK) {
        return false;
    }
    emu_xhci_dev_init(&streamer, TENDRIL_SPEED_SUPER, eps, 2);
    emu_xhci_plug(&emu, 3, &streamer.device);
    emu_xhci_run(&emu, 20);
    emu_xhci_settle(&emu, 3000);
    struct tendril_device *dev = tendril_hc_port_device(hc, 3);
    struct tendril_interface *intf = dev == NULL ? NULL : tendril_device_find_interface(dev, 0);
    if (intf == NULL) {
        CHECK(false);
        return false;
    }
    struct tendril_endpoint *pair[2] = {
        tendril_interface_endpoint(intf, 0), tendril_interface_endpoint(intf, 1)
    };
    size_t before = glue_allocations();
    glue_fail_alloc(n);
    // Streams waiting for a clear of a halt, and refused once their turn
    // comes, as a transfer is queued by then.
    delay_configure(20);
    struct op clear = { false, 0 };
    int st = tendril_endpoint_clear_halt(pair[1], op_done, &clear);
    emu_xhci_run(&emu, 5);
    struct op op = { false, 0 };
    size_t streams = 4;
    int sa = tendril_endpoint_alloc_streams(pair, 2, &streams, op_done, &op);
    emu.xfer_hold = true;
    // It may outlive the scenario, until the controller goes.
    static uint8_t buf[64];
    static struct tendril_transfer xfer;
    prepare(&xfer, pair[0], buf, sizeof(buf));
    int sx = tendril_transfer_submit(&xfer);
    (void)finish(&op, sa);
    (void)finish(&clear, st);
    emu.xfer_hold = false;
    if (sx == TENDRIL_OK) {
        (void)emu_xhci_run_until(&emu, xfer_done, &xfer, 1000);
    }
    return reached(before, n);
}

// Streams deferred: the requests whose allocations fail never reach the
// driver's own, and those that do find the endpoints busy.
static void alloc_streams_deferred(void) {
    each_failure(fail_streams);
}

static bool fail_hub(size_t n) {
    emu_xhci_init(&emu, 2, 2);
    if (emu_xhci_add(&emu, &hc) != TENDRIL_OK) {
        return false;
    }
    size_t before = glue_allocations();
    glue_fail_alloc(n);
    model_hub_init(&hub, 2, TENDRIL_SPEED_HIGH);
    model_loop_init(&loop, TENDRIL_SPEED_FULL);
    model_hub_plug(&hub, 1, &loop.device);
    emu_xhci_plug(&emu, 1, &hub.device);
    emu_xhci_settle(&emu, 3000);
    return reached(before, n);
}

static void alloc_hub(void) {
    each_failure(fail_hub);
}

static bool fail_deferred(size_t n) {
    struct tendril_device *dev = two_setup();
    if (dev == NULL) {
        return false;
    }
    struct tendril_interface *i0 = tendril_device_find_interface(dev, 0);
    struct tendril_interface *i1 = tendril_device_find_interface(dev, 1);
    size_t before = glue_allocations();
    glue_fail_alloc(n);
    struct op a = { false, 0 };
    struct op b = { false, 0 };
    struct op c = { false, 0 };
    delay_configure(30);
    int sa = tendril_interface_set_alt(i0, 1, op_done, &a);
    emu_xhci_run(&emu, 2);
    int sb = tendril_interface_set_alt(i1, 1, op_done, &b);
    int sc = tendril_endpoint_clear_halt(tendril_interface_endpoint(i0, 0), op_done, &c);
    (void)finish(&a, sa);
    (void)finish(&b, sb);
    (void)finish(&c, sc);
    return reached(before, n);
}

static void alloc_deferred(void) {
    each_failure(fail_deferred);
}

static const struct check_case cases[] = {
    { "enum_failures", enum_failures },
    { "configure_fails", configure_fails },
    { "configure_kept", configure_kept },
    { "configure_odd_code", configure_odd_code },
    { "hub_fails", hub_fails },
    { "disable_fails", disable_fails },
    { "halt_while_disabling", halt_while_disabling },
    { "disable_not_enabled", disable_not_enabled },
    { "disable_slot_dies", disable_slot_dies },
    { "recovery_fails", recovery_fails },
    { "cmd_abort", cmd_abort },
    { "abort_64bit", abort_64bit },
    { "dead_halts_first", dead_halts_first },
    { "dead_stop_halted", dead_stop_halted },
    { "dead_unconfiguring", dead_unconfiguring },
    { "transfer_before_slot", transfer_before_slot },
    { "dead_suspending", dead_suspending },
    { "cmd_skipped", cmd_skipped },
    { "cmd_dead", cmd_dead },
    { "silent_stop", silent_stop },
    { "cmd_ring_full", cmd_ring_full },
    { "event_ring_full", event_ring_full },
    { "stray_events", stray_events },
    { "deferrals", deferrals },
    { "deferred_death", deferred_death },
    { "removed_configuring", removed_configuring },
    { "gone_at_start", gone_at_start },
    { "alloc_start", alloc_start },
    { "alloc_device", alloc_device },
    { "alloc_streams_request", alloc_streams_request },
    { "alloc_streams_deferred", alloc_streams_deferred },
    { "alloc_hub", alloc_hub },
    { "alloc_deferred", alloc_deferred }
};

int main(int argc, char **argv) {
    size_t count = sizeof(cases) / sizeof(struct check_case);
    return check_main_iommu(argc, argv, cases, count, IOMMU);
}
