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

// The core's own interface: strings, configurations, alternate settings,
// transfers, halts, resets, suspend, drivers, quirks, references, controller
// failure, and allocations failing one at a time.

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <tendril/spec.h>
#include <tendril/tendril.h>
#include <host/check.h>
#include <host/fake_hc.h>
#include <host/glue.h>
#include <host/model.h>
#include <host/model_loop.h>
#include <host/model_stream.h>

// An operation that never finished.
#define NEVER (-1)

struct op {
    bool done;
    int status;
};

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

// The outcome of an operation whose start returned `st`.
static int finish(struct tendril_hc *hc, struct op *op, int st) {
    if (st != TENDRIL_OK) {
        return st;
    }
    if (!fake_hc_run_until(hc, op_finished, op, 10000)) {
        return NEVER;
    }
    return op->status;
}

static struct tendril_hc *start(int speed) {
    model_loop_init(&loop, speed);
    struct tendril_hc *hc = fake_hc_add(1);
    fake_hc_plug(hc, 1, &loop.device);
    CHECK(fake_hc_settle(hc, 5000));
    CHECK(tendril_hc_port_device(hc, 1) != NULL);
    return hc;
}

// Interface 0, put in alternate setting 1.
static struct tendril_interface *data_interface(struct tendril_hc *hc) {
    struct tendril_device *dev = tendril_hc_port_device(hc, 1);
    if (dev == NULL) {
        return NULL;
    }
    struct tendril_interface *intf = tendril_device_find_interface(dev, 0);
    if (intf == NULL) {
        return NULL;
    }
    struct op op = { false, 0 };
    int st = finish(hc, &op, tendril_interface_set_alt(intf, 1, op_done, &op));
    CHECK(st == TENDRIL_OK);
    return st == TENDRIL_OK ? intf : NULL;
}

static struct tendril_endpoint *endpoint(struct tendril_interface *intf, int type, int dir) {
    struct tendril_endpoint *ep = tendril_interface_find_endpoint(intf, type, dir);
    CHECK(ep != NULL);
    return ep;
}

static int run(struct tendril_endpoint *ep, void *buf, size_t length, uint32_t timeout_ms) {
    struct tendril_transfer xfer;
    tendril_transfer_init(&xfer, ep);
    xfer.buffer = buf;
    xfer.length = length;
    xfer.timeout_ms = timeout_ms;
    return tendril_transfer_run(&xfer);
}

static bool same_string(const char *s, const char *expected) {
    return s != NULL && strcmp(s, expected) == 0;
}

static void strings(void) {
    struct tendril_hc *hc = start(TENDRIL_SPEED_HIGH);
    struct tendril_device *dev = tendril_hc_port_device(hc, 1);
    if (dev != NULL) {
        CHECK(same_string(tendril_device_manufacturer(dev), "Tendril"));
        CHECK(same_string(tendril_device_product(dev), "Loopback"));
        CHECK(same_string(tendril_device_serial(dev), "42"));
        char buf[32];
        struct op op = { false, 0 };
        int st = tendril_device_read_string(dev, 2, buf, sizeof(buf), op_done, &op);
        CHECK(finish(hc, &op, st) == TENDRIL_OK && strcmp(buf, "Loopback") == 0);
        // What does not fit is cut off.
        op.done = false;
        st = tendril_device_read_string(dev, 2, buf, 4, op_done, &op);
        bool cut = finish(hc, &op, st) == TENDRIL_OK && strlen(buf) < 4
                && strncmp(buf, "Loopback", strlen(buf)) == 0;
        CHECK(cut);
        op.done = false;
        st = tendril_device_read_string(dev, 9, buf, sizeof(buf), op_done, &op);
        CHECK(finish(hc, &op, st) == TENDRIL_ERR_STALL);
        st = tendril_device_read_string(dev, 0, buf, sizeof(buf), op_done, &op);
        CHECK(st == TENDRIL_ERR_INVALID);
    }
    fake_hc_remove(hc);
}

static void configurations(void) {
    struct tendril_hc *hc = start(TENDRIL_SPEED_HIGH);
    struct tendril_device *dev = tendril_hc_port_device(hc, 1);
    if (dev != NULL) {
        struct op op = { false, 0 };
        int st = tendril_device_set_configuration(dev, 2, op_done, &op);
        CHECK(finish(hc, &op, st) == TENDRIL_OK);
        CHECK(loop.device.configuration == 2);
        const struct tendril_config_descriptor *c = tendril_device_active_config(dev);
        CHECK(c != NULL && c->configuration_value == 2);
        op.done = false;
        st = tendril_device_set_configuration(dev, 0, op_done, &op);
        CHECK(finish(hc, &op, st) == TENDRIL_OK);
        CHECK(loop.device.configuration == 0 && tendril_device_active_config(dev) == NULL);
        CHECK(tendril_device_set_configuration(dev, 7, op_done, &op) == TENDRIL_ERR_INVALID);
        op.done = false;
        st = tendril_device_set_configuration(dev, 1, op_done, &op);
        CHECK(finish(hc, &op, st) == TENDRIL_OK && loop.device.configuration == 1);
        CHECK(tendril_device_config_descriptor(dev, 1) != NULL);
        CHECK(tendril_device_config_descriptor(dev, 2) == NULL);
    }
    fake_hc_remove(hc);
}

static void bulk_loopback(void) {
    struct tendril_hc *hc = start(TENDRIL_SPEED_HIGH);
    struct tendril_interface *intf = data_interface(hc);
    if (intf != NULL) {
        CHECK(tendril_interface_num_endpoints(intf) == 3 && loop.device.alts[0] == 1);
        struct tendril_endpoint *out = endpoint(intf, TENDRIL_ENDPOINT_XFER_BULK, TENDRIL_DIR_OUT);
        struct tendril_endpoint *in = endpoint(intf, TENDRIL_ENDPOINT_XFER_BULK, TENDRIL_DIR_IN);
        static uint8_t sent[1500];
        static uint8_t got[2048];
        for (size_t i = 0; i < sizeof(sent); i++) {
            sent[i] = (uint8_t)(i * 7);
        }
        CHECK(run(out, sent, sizeof(sent), 1000) == TENDRIL_OK);
        struct tendril_transfer xfer;
        tendril_transfer_init(&xfer, in);
        xfer.buffer = got;
        xfer.length = sizeof(got);
        xfer.timeout_ms = 1000;
        CHECK(tendril_transfer_run(&xfer) == TENDRIL_OK);
        CHECK(xfer.actual == sizeof(sent) && memcmp(got, sent, sizeof(sent)) == 0);
        // Short where that is not allowed.
        CHECK(run(out, sent, 10, 1000) == TENDRIL_OK);
        xfer.flags = TENDRIL_XFER_SHORT_NOT_OK;
        CHECK(tendril_transfer_run(&xfer) == TENDRIL_ERR_SHORT);
    }
    fake_hc_remove(hc);
}

static void interrupt(void) {
    struct tendril_hc *hc = start(TENDRIL_SPEED_FULL);
    struct tendril_interface *intf = data_interface(hc);
    if (intf != NULL) {
        struct tendril_endpoint *ep = endpoint(intf, TENDRIL_ENDPOINT_XFER_INT, TENDRIL_DIR_IN);
        uint8_t buf[8];
        loop.interrupts_left = 3;
        for (size_t i = 1; i <= 3; i++) {
            CHECK(run(ep, buf, sizeof(buf), 100) == TENDRIL_OK && buf[0] == i);
        }
        CHECK(run(ep, buf, sizeof(buf), 50) == TENDRIL_ERR_TIMEOUT);
    }
    fake_hc_remove(hc);
}

static void transfer_done(struct tendril_transfer *xfer) {
    *(bool *)xfer->context = true;
}

static bool flag_set(void *ctx) {
    return *(const bool *)ctx;
}

static void cancel(void) {
    struct tendril_hc *hc = start(TENDRIL_SPEED_HIGH);
    struct tendril_interface *intf = data_interface(hc);
    if (intf != NULL) {
        struct tendril_endpoint *in = endpoint(intf, TENDRIL_ENDPOINT_XFER_BULK, TENDRIL_DIR_IN);
        static uint8_t buf[512];
        bool done = false;
        struct tendril_transfer xfer;
        tendril_transfer_init(&xfer, in);
        xfer.buffer = buf;
        xfer.length = sizeof(buf);
        xfer.callback = transfer_done;
        xfer.context = &done;
        CHECK(tendril_transfer_submit(&xfer) == TENDRIL_OK);
        fake_hc_run(hc, 20);
        CHECK(!done && !tendril_transfer_done(&xfer));
        tendril_transfer_cancel(&xfer);
        CHECK(fake_hc_run_until(hc, flag_set, &done, 1000));
        CHECK(xfer.status == TENDRIL_ERR_CANCELLED);
    }
    fake_hc_remove(hc);
}

static void control(void) {
    struct tendril_hc *hc = start(TENDRIL_SPEED_HIGH);
    struct tendril_device *dev = tendril_hc_port_device(hc, 1);
    if (dev != NULL) {
        uint8_t out[] = { 1, 2, 3, 4, 5, 6, 7, 8, 9, 10 };
        uint8_t in[16];
        size_t actual = 0;
        uint8_t vendor = TENDRIL_TYPE_VENDOR | TENDRIL_RECIP_DEVICE;
        uint8_t vendor_in = TENDRIL_DIR_IN | vendor;
        int st = tendril_control(dev, vendor, MODEL_LOOP_STORE, 0, 0, out, 10, &actual, 1000);
        CHECK(st == TENDRIL_OK);
        st = tendril_control(dev, vendor_in, MODEL_LOOP_STORE, 0, 0, in, 16, &actual, 1000);
        CHECK(st == TENDRIL_OK && actual == 10 && memcmp(in, out, 10) == 0);
        st = tendril_control(dev, vendor_in, MODEL_LOOP_NEVER, 0, 0, in, 16, &actual, 100);
        CHECK(st == TENDRIL_ERR_TIMEOUT);
        st = tendril_control(dev, vendor_in, 0x77, 0, 0, in, 16, &actual, 1000);
        CHECK(st == TENDRIL_ERR_STALL);
        // The control pipe works on after a stall.
        st = tendril_control(dev, vendor_in, MODEL_LOOP_STORE, 0, 0, in, 16, &actual, 1000);
        CHECK(st == TENDRIL_OK && actual == 10);
    }
    fake_hc_remove(hc);
}

static void halt(void) {
    struct tendril_hc *hc = start(TENDRIL_SPEED_HIGH);
    struct tendril_interface *intf = data_interface(hc);
    struct tendril_device *dev = tendril_hc_port_device(hc, 1);
    if (intf != NULL && dev != NULL) {
        struct tendril_endpoint *out = endpoint(intf, TENDRIL_ENDPOINT_XFER_BULK, TENDRIL_DIR_OUT);
        struct tendril_endpoint *in = endpoint(intf, TENDRIL_ENDPOINT_XFER_BULK, TENDRIL_DIR_IN);
        uint8_t buf[64] = { 0 };
        size_t actual;
        CHECK(run(out, buf, sizeof(buf), 1000) == TENDRIL_OK);
        uint8_t vendor = TENDRIL_TYPE_VENDOR | TENDRIL_RECIP_DEVICE;
        int st = tendril_control(dev, vendor, MODEL_LOOP_HALT, 0, 0x81, NULL, 0, &actual, 1000);
        CHECK(st == TENDRIL_OK);
        CHECK(run(in, buf, sizeof(buf), 1000) == TENDRIL_ERR_STALL);
        CHECK(run(in, buf, sizeof(buf), 1000) != TENDRIL_OK);
        struct op op = { false, 0 };
        CHECK(finish(hc, &op, tendril_endpoint_clear_halt(in, op_done, &op)) == TENDRIL_OK);
        CHECK((loop.device.halted & model_halt_bit(0x81)) == 0);
        CHECK(run(in, buf, sizeof(buf), 1000) == TENDRIL_OK);
    }
    fake_hc_remove(hc);
}

static void reset(void) {
    struct tendril_hc *hc = start(TENDRIL_SPEED_HIGH);
    struct tendril_interface *intf = data_interface(hc);
    struct tendril_device *dev = tendril_hc_port_device(hc, 1);
    if (intf != NULL && dev != NULL) {
        size_t resets = loop.resets;
        struct op op = { false, 0 };
        CHECK(finish(hc, &op, tendril_device_reset(dev, op_done, &op)) == TENDRIL_OK);
        CHECK(loop.resets == resets + 1);
        CHECK(tendril_hc_port_device(hc, 1) == dev);
        CHECK(loop.device.configuration == 1 && loop.device.alts[0] == 1);
    }
    fake_hc_remove(hc);
}

static void suspend(void) {
    struct tendril_hc *hc = start(TENDRIL_SPEED_HIGH);
    struct tendril_interface *intf = data_interface(hc);
    struct tendril_device *dev = tendril_hc_port_device(hc, 1);
    if (intf != NULL && dev != NULL) {
        struct tendril_endpoint *in = endpoint(intf, TENDRIL_ENDPOINT_XFER_BULK, TENDRIL_DIR_IN);
        CHECK(tendril_device_can_wake(dev));
        struct op op = { false, 0 };
        CHECK(finish(hc, &op, tendril_device_suspend(dev, false, op_done, &op)) == TENDRIL_OK);
        CHECK(tendril_device_suspended(dev) && !loop.device.remote_wakeup);
        uint8_t buf[64];
        CHECK(run(in, buf, sizeof(buf), 100) == TENDRIL_ERR_SUSPENDED);
        op.done = false;
        CHECK(finish(hc, &op, tendril_device_resume(dev, op_done, &op)) == TENDRIL_OK);
        CHECK(!tendril_device_suspended(dev));
        loop.fifo_size = 1;
        CHECK(run(in, buf, sizeof(buf), 100) == TENDRIL_OK);
    }
    fake_hc_remove(hc);
}

static void idle_suspend(void) {
    tendril_set_idle_suspend(100);
    struct tendril_hc *hc = start(TENDRIL_SPEED_HIGH);
    struct tendril_device *dev = tendril_hc_port_device(hc, 1);
    if (dev != NULL) {
        fake_hc_run(hc, 1000);
        CHECK(tendril_device_suspended(dev));
        // A transfer resumes the device rather than failing.
        uint8_t buf[] = { 1, 2, 3, 4 };
        size_t actual;
        uint8_t vendor = TENDRIL_TYPE_VENDOR | TENDRIL_RECIP_DEVICE;
        int st = tendril_control(dev, vendor, MODEL_LOOP_STORE, 0, 0, buf, 4, &actual, 1000);
        CHECK(st == TENDRIL_OK && loop.stored_size == 4);
    }
    tendril_set_idle_suspend(0);
    fake_hc_remove(hc);
}

static void controller_suspend(void) {
    struct tendril_hc *hc = start(TENDRIL_SPEED_HIGH);
    CHECK(tendril_hc_suspend(hc, false) == TENDRIL_OK);
    CHECK(tendril_hc_resume(hc) == TENDRIL_OK);
    fake_hc_run(hc, 100);
    struct tendril_device *dev = tendril_hc_port_device(hc, 1);
    if (dev != NULL) {
        uint8_t buf[4];
        size_t actual;
        uint8_t vendor_in = TENDRIL_DIR_IN | TENDRIL_TYPE_VENDOR | TENDRIL_RECIP_DEVICE;
        int st = tendril_control(dev, vendor_in, MODEL_LOOP_STORE, 0, 0, buf, 4, &actual, 1000);
        CHECK(st == TENDRIL_OK);
    }
    fake_hc_remove(hc);
}

// Drivers

// What the core asks of a driver for the loopback device.
struct driver_log {
    bool on;
    bool refuse_suspend;
    bool keep_on_reset;
    size_t probes;
    size_t disconnects;
    size_t added;
    size_t removed;
    size_t suspends;
    size_t resumes;
    size_t wakes;
    size_t resets;
    size_t port_failures;
};

static struct driver_log seen;

static bool drv_probe(struct tendril_interface *intf) {
    struct tendril_device *dev = tendril_interface_device(intf);
    uint16_t vendor = tendril_le16(tendril_device_descriptor(dev)->vendor_id);
    if (!seen.on || vendor != MODEL_LOOP_VENDOR) {
        return false;
    }
    seen.probes++;
    return true;
}

static void drv_disconnect(struct tendril_interface *intf) {
    (void)intf;
    seen.disconnects++;
}

static void drv_added(struct tendril_device *dev) {
    (void)dev;
    seen.added++;
}

static void drv_removed(struct tendril_device *dev) {
    (void)dev;
    seen.removed++;
}

static bool drv_suspend(struct tendril_interface *intf) {
    (void)intf;
    seen.suspends++;
    return !seen.refuse_suspend;
}

static void drv_resume(struct tendril_interface *intf) {
    (void)intf;
    seen.resumes++;
}

static void drv_woke(struct tendril_device *dev) {
    (void)dev;
    seen.wakes++;
}

static void drv_port_failed(
    struct tendril_hc *hc,
    struct tendril_device *hub,
    uint8_t port,
    int st
) {
    (void)hc;
    (void)hub;
    (void)port;
    (void)st;
    seen.port_failures++;
}

static bool drv_reset(struct tendril_interface *intf) {
    (void)intf;
    seen.resets++;
    return seen.keep_on_reset;
}

static struct tendril_driver test_driver = {
    .name = "test",
    .probe = drv_probe,
    .disconnect = drv_disconnect,
    .device_added = drv_added,
    .device_removed = drv_removed,
    .suspend = drv_suspend,
    .resume = drv_resume,
    .device_woke = drv_woke,
    .port_failed = drv_port_failed,
    .reset = drv_reset
};

static void driver(void) {
    memset(&seen, 0, sizeof(struct driver_log));
    seen.on = true;
    // Registered with the device already there.
    struct tendril_hc *hc = start(TENDRIL_SPEED_HIGH);
    tendril_driver_register(&test_driver);
    fake_hc_run(hc, 10);
    CHECK(fake_hc_settle(hc, 1000));
    CHECK(seen.probes == 1 && seen.added == 1);
    struct tendril_device *dev = tendril_hc_port_device(hc, 1);
    if (dev != NULL) {
        struct op op = { false, 0 };
        seen.refuse_suspend = true;
        int st = tendril_device_suspend(dev, true, op_done, &op);
        CHECK(finish(hc, &op, st) == TENDRIL_ERR_BUSY);
        // The interface that refused is not told to resume.
        CHECK(!tendril_device_suspended(dev) && seen.resumes == 0);
        seen.refuse_suspend = false;
        op.done = false;
        CHECK(finish(hc, &op, tendril_device_suspend(dev, true, op_done, &op)) == TENDRIL_OK);
        CHECK(tendril_device_suspended(dev) && loop.device.remote_wakeup);
        CHECK(fake_hc_wake(hc, 1));
        fake_hc_run(hc, 100);
        CHECK(!tendril_device_suspended(dev) && seen.wakes == 1);
        // A reset the driver goes on through.
        seen.keep_on_reset = true;
        op.done = false;
        CHECK(finish(hc, &op, tendril_device_reset(dev, op_done, &op)) == TENDRIL_OK);
        CHECK(seen.resets == 1 && tendril_hc_port_device(hc, 1) == dev);
        // And one it refuses, which takes the device away.
        seen.keep_on_reset = false;
        op.done = false;
        CHECK(finish(hc, &op, tendril_device_reset(dev, op_done, &op)) == TENDRIL_ERR_NO_DEVICE);
        CHECK(fake_hc_settle(hc, 5000));
        CHECK(seen.disconnects == 1 && seen.removed == 1 && seen.probes == 2);
    }
    fake_hc_plug(hc, 1, NULL);
    CHECK(fake_hc_settle(hc, 5000));
    CHECK(seen.disconnects == 2 && seen.removed == 2);
    seen.on = false;
    fake_hc_remove(hc);
}

static void port_failed(void) {
    memset(&seen, 0, sizeof(struct driver_log));
    tendril_driver_register(&test_driver);
    static struct model_stream broken;
    model_stream_init(&broken, NULL, 0);
    struct tendril_hc *hc = fake_hc_add(1);
    fake_hc_plug(hc, 1, &broken.device);
    fake_hc_run(hc, 30000);
    CHECK(seen.port_failures == 1);
    CHECK(tendril_hc_port_device(hc, 1) == NULL);
    fake_hc_remove(hc);
}

static void quirks(void) {
    static const struct tendril_quirk rows[] = {
        {
            MODEL_LOOP_VENDOR, MODEL_LOOP_PRODUCT + 1, 0x0000, 0xffff,
            TENDRIL_DEV_QUIRK_NO_STRINGS | TENDRIL_DEV_QUIRK_CONFIG_INDEX_1
        }
    };
    static struct tendril_quirk_list list = { rows, 1, NULL };
    CHECK(tendril_quirks_add(TENDRIL_QUIRKS_DEVICE, &list) == TENDRIL_OK);
    CHECK(tendril_quirks_add(TENDRIL_QUIRKS_DEVICE, &list) == TENDRIL_OK);
    CHECK(tendril_quirks_add(TENDRIL_QUIRKS_HID, &list) == TENDRIL_ERR_INVALID);
    CHECK(tendril_quirks_add(99, &list) == TENDRIL_ERR_INVALID);
    model_loop_init(&loop, TENDRIL_SPEED_HIGH);
    loop.device_desc[10] = (uint8_t)(MODEL_LOOP_PRODUCT + 1);
    struct tendril_hc *hc = fake_hc_add(1);
    fake_hc_plug(hc, 1, &loop.device);
    CHECK(fake_hc_settle(hc, 5000));
    struct tendril_device *dev = tendril_hc_port_device(hc, 1);
    CHECK(dev != NULL);
    if (dev != NULL) {
        CHECK((tendril_device_quirks(dev) & TENDRIL_DEV_QUIRK_NO_STRINGS) != 0);
        CHECK(tendril_device_product(dev) == NULL);
        char buf[16];
        struct op op = { false, 0 };
        int st = tendril_device_read_string(dev, 2, buf, sizeof(buf), op_done, &op);
        CHECK(st == TENDRIL_ERR_UNSUPPORTED);
        CHECK(loop.device.configuration == 2);
    }
    fake_hc_remove(hc);
}

static void references(void) {
    struct tendril_hc *hc = start(TENDRIL_SPEED_HIGH);
    struct tendril_device *dev = tendril_hc_port_device(hc, 1);
    if (dev != NULL) {
        tendril_device_ref(dev);
        fake_hc_plug(hc, 1, NULL);
        CHECK(fake_hc_settle(hc, 5000));
        CHECK(tendril_device_gone(dev));
        CHECK(tendril_device_hc(dev) == hc && tendril_device_port(dev) == 1);
        tendril_device_unref(dev);
    }
    fake_hc_remove(hc);
}

static void controller_failure(void) {
    struct tendril_hc *hc = start(TENDRIL_SPEED_HIGH);
    struct tendril_interface *intf = data_interface(hc);
    if (intf != NULL) {
        struct tendril_endpoint *in = endpoint(intf, TENDRIL_ENDPOINT_XFER_BULK, TENDRIL_DIR_IN);
        static uint8_t buf[512];
        bool done = false;
        struct tendril_transfer xfer;
        tendril_transfer_init(&xfer, in);
        xfer.buffer = buf;
        xfer.length = sizeof(buf);
        xfer.callback = transfer_done;
        xfer.context = &done;
        CHECK(tendril_transfer_submit(&xfer) == TENDRIL_OK);
        fake_hc_fail(hc);
        CHECK(fake_hc_run_until(hc, flag_set, &done, 1000));
        CHECK(xfer.status == TENDRIL_ERR_NO_DEVICE);
        // The controller is started again, and its devices come back.
        fake_hc_run(hc, 100);
        CHECK(fake_hc_settle(hc, 5000));
        CHECK(tendril_hc_port_device(hc, 1) != NULL);
    }
    fake_hc_remove(hc);
}

// The controller fails, and starting it again fails for want of memory, so it
// is started again once more.
static void restart_out_of_memory(void) {
    struct tendril_hc *hc = start(TENDRIL_SPEED_HIGH);
    fake_hc_fail(hc);
    glue_fail_alloc(1);
    fake_hc_run(hc, 100);
    CHECK(glue_logged("failed to restart"));
    CHECK(fake_hc_settle(hc, 5000));
    CHECK(tendril_hc_port_device(hc, 1) != NULL);
    fake_hc_remove(hc);
}

// The controller fails while a device is suspended for system sleep, which
// takes the device away; the sleep may then go on without it, and the device
// comes back once plugged in again.
static void failure_in_suspend(void) {
    struct tendril_hc *hc = start(TENDRIL_SPEED_HIGH);
    fake_hc_fail_on_suspend(true);
    int st = tendril_hc_suspend(hc, false);
    fake_hc_fail_on_suspend(false);
    if (st == TENDRIL_OK) {
        CHECK(tendril_hc_resume(hc) == TENDRIL_OK);
    }
    fake_hc_plug(hc, 1, NULL);
    fake_hc_run(hc, 100);
    fake_hc_plug(hc, 1, &loop.device);
    fake_hc_run(hc, 100);
    CHECK(fake_hc_settle(hc, 5000));
    CHECK(tendril_hc_port_device(hc, 1) != NULL);
    fake_hc_remove(hc);
}

static void names(void) {
    // Each in range, and one past it.
    for (size_t st = TENDRIL_OK; st <= TENDRIL_ERR_RESET + 1; st++) {
        CHECK(tendril_status_str((int)st) != NULL);
    }
    CHECK(tendril_status_str(-5) != NULL);
    for (size_t speed = TENDRIL_SPEED_LOW; speed <= TENDRIL_SPEED_SUPER_PLUS_X2 + 1; speed++) {
        CHECK(tendril_speed_str((int)speed) != NULL);
    }
    for (size_t type = TENDRIL_HC_UHCI; type <= TENDRIL_HC_XHCI + 1; type++) {
        CHECK(tendril_hc_type_str((int)type) != NULL);
    }
}

// A hub with the loopback device behind it, plugged in, then out, with the
// `n`th allocation failing.
static void hub_story(size_t n) {
    static struct model_hub hub;
    model_hub_init(&hub, 2, TENDRIL_SPEED_HIGH);
    model_loop_init(&loop, TENDRIL_SPEED_HIGH);
    model_hub_plug(&hub, 2, &loop.device);
    glue_fail_alloc(n);
    struct tendril_hc *hc = fake_hc_add(1);
    if (hc == NULL) {
        return;
    }
    fake_hc_plug(hc, 1, &hub.device);
    fake_hc_settle(hc, 3000);
    fake_hc_plug(hc, 1, NULL);
    fake_hc_run(hc, 100);
    fake_hc_settle(hc, 1000);
    fake_hc_remove(hc);
}

static void allocation_failures(void) {
    hub_story(0);
    size_t total = glue_allocations();
    CHECK(glue_outstanding() == 0 && total > 10);
    for (size_t n = 1; n <= total; n++) {
        glue_reset();
        hub_story(n);
        if (!CHECK(glue_outstanding() == 0)) {
            printf("allocation %zu of %zu failing leaks\n", n, total);
        }
    }
}

static const struct check_case cases[] = {
    { "strings", strings },
    { "configurations", configurations },
    { "bulk_loopback", bulk_loopback },
    { "interrupt", interrupt },
    { "cancel", cancel },
    { "control", control },
    { "halt", halt },
    { "reset", reset },
    { "suspend", suspend },
    { "idle_suspend", idle_suspend },
    { "controller_suspend", controller_suspend },
    { "driver", driver },
    { "port_failed", port_failed },
    { "quirks", quirks },
    { "references", references },
    { "controller_failure", controller_failure },
    { "restart_out_of_memory", restart_out_of_memory },
    { "failure_in_suspend", failure_in_suspend },
    { "names", names },
    { "allocation_failures", allocation_failures }
};

int main(int argc, char **argv) {
    return check_main(argc, argv, cases, sizeof(cases) / sizeof(struct check_case));
}
