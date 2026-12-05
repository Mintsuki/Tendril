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

// The serial class driver when a callback of the embedder polls the
// controller, nested, and sees the device go, unplugged or unconfigured: the
// driver goes on from the callback without touching what the disconnect freed,
// ends every call before the detach, and calls nothing after it.

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <tendril/serial.h>
#include <tendril/spec.h>
#include <tendril/tendril.h>
#include <host/check.h>
#include <host/fake_hc.h>
#include <host/glue.h>
#include <host/model.h>
#include <host/model_serial.h>

// The callback that takes the device away, once.
#define AT_NONE 0
#define AT_ATTACH 1
#define AT_DONE 2
#define AT_RECEIVE 3
#define AT_STATUS 4

static struct tendril_hc *hc;
static struct model_serial sm;
static struct tendril_serial *port;
static int gone_at;
// Unconfigures the device rather than unplugging it.
static bool unconfigure;
static size_t attaches;
static size_t detaches;
static size_t dones;
// Callbacks that came after the detach.
static size_t late;

// Takes the device away from inside a callback, and runs the controller until
// it is gone.
static void go(int at, struct tendril_device *dev) {
    if (gone_at != at) {
        return;
    }
    gone_at = AT_NONE;
    if (unconfigure) {
        CHECK(tendril_device_set_configuration(dev, 0, NULL, NULL) == TENDRIL_OK);
    } else {
        fake_hc_plug(hc, 1, NULL);
    }
    fake_hc_run(hc, 200);
}

static void on_attach(struct tendril_serial *p) {
    port = p;
    attaches++;
    go(AT_ATTACH, tendril_serial_device(p));
}

static void on_detach(struct tendril_serial *p) {
    (void)p;
    detaches++;
    port = NULL;
}

static void on_receive(struct tendril_serial *p, const uint8_t *data, size_t len) {
    (void)data;
    (void)len;
    late += detaches;
    go(AT_RECEIVE, tendril_serial_device(p));
}

static void on_status(struct tendril_serial *p, uint32_t status) {
    (void)status;
    late += detaches;
    go(AT_STATUS, tendril_serial_device(p));
}

static const struct tendril_serial_callbacks callbacks = {
    .attach = on_attach,
    .detach = on_detach,
    .receive = on_receive,
    .status = on_status
};

static void on_done(void *ctx, int status) {
    (void)status;
    late += detaches;
    dones++;
    go(AT_DONE, ctx);
}

static void start(int at, bool unconfig) {
    attaches = 0;
    detaches = 0;
    dones = 0;
    late = 0;
    port = NULL;
    gone_at = at;
    unconfigure = unconfig;
    tendril_serial_register(&callbacks);
    hc = fake_hc_add(1);
    fake_hc_plug(hc, 1, &sm.device);
    fake_hc_run(hc, 2000);
}

static void finish(size_t calls) {
    fake_hc_run(hc, 500);
    CHECK(attaches == 1 && detaches == 1 && port == NULL);
    CHECK(dones == calls && late == 0);
    fake_hc_remove(hc);
    CHECK(glue_outstanding() == 0);
}

static void attach(void) {
    model_serial_init(&sm, MODEL_SERIAL_ACM, 0, TENDRIL_SPEED_FULL);
    start(AT_ATTACH, false);
    finish(0);
    model_serial_init(&sm, MODEL_SERIAL_CP2102, 0, TENDRIL_SPEED_FULL);
    start(AT_ATTACH, true);
    finish(0);
}

static void write_done(void) {
    model_serial_init(&sm, MODEL_SERIAL_ACM, 0, TENDRIL_SPEED_FULL);
    start(AT_DONE, false);
    struct tendril_device *dev = tendril_serial_device(port);
    CHECK(tendril_serial_write(port, "abc", 3, on_done, dev) == TENDRIL_OK);
    CHECK(tendril_serial_write(port, "def", 3, on_done, dev) == TENDRIL_OK);
    finish(2);
}

static void op_done(void) {
    static const struct tendril_serial_config line = {
        9600, 8, TENDRIL_SERIAL_PARITY_NONE, TENDRIL_SERIAL_STOP_1, false
    };
    for (size_t i = 0; i < 2; i++) {
        model_serial_init(&sm, MODEL_SERIAL_FT232R, 0, TENDRIL_SPEED_FULL);
        start(AT_DONE, i != 0);
        struct tendril_device *dev = tendril_serial_device(port);
        CHECK(tendril_serial_configure(port, &line, on_done, dev) == TENDRIL_OK);
        CHECK(tendril_serial_set_lines(port, true, false, on_done, dev) == TENDRIL_OK);
        CHECK(tendril_serial_set_break(port, true, on_done, dev) == TENDRIL_OK);
        finish(3);
    }
}

// A write refused at once, as its pipe stays halted, finishes from the work
// that reports what finished during a call.
static void deferred_done(void) {
    model_serial_init(&sm, MODEL_SERIAL_ACM, 0, TENDRIL_SPEED_FULL);
    start(AT_DONE, true);
    model_rules_clear();
    model_rules[0] = (struct model_rule){
        &sm.device, 0x02, TENDRIL_REQ_CLEAR_FEATURE, 0, 0x02, 0, SIZE_MAX, TENDRIL_ERR_STALL,
        NULL, 0, 0
    };
    sm.device.intercept = model_rules_intercept;
    model_serial_fault_endpoint(&sm, 0x02, TENDRIL_ERR_STALL)->count = 1;
    struct tendril_device *dev = tendril_serial_device(port);
    CHECK(tendril_serial_write(port, "a", 1, NULL, NULL) == TENDRIL_OK);
    fake_hc_run(hc, 100);
    CHECK(tendril_serial_write(port, "b", 1, on_done, dev) == TENDRIL_OK);
    CHECK(tendril_serial_write(port, "c", 1, on_done, dev) == TENDRIL_OK);
    finish(2);
    sm.device.intercept = NULL;
    model_rules_clear();
}

static void receive(void) {
    model_serial_init(&sm, MODEL_SERIAL_ACM, 0, TENDRIL_SPEED_FULL);
    model_serial_receive(&sm, 0, "hello", 5);
    model_serial_receive(&sm, 0, "again", 5);
    start(AT_RECEIVE, false);
    finish(0);
    model_serial_init(&sm, MODEL_SERIAL_FT232R, 0, TENDRIL_SPEED_FULL);
    model_serial_receive(&sm, 0, "hello", 5);
    start(AT_RECEIVE, true);
    finish(0);
}

static void status(void) {
    static const int chips[] = {
        MODEL_SERIAL_ACM, MODEL_SERIAL_FT232R, MODEL_SERIAL_PL2303_HX, MODEL_SERIAL_CH340,
        MODEL_SERIAL_CP2102
    };
    for (size_t i = 0; i < sizeof(chips) / sizeof(int); i++) {
        model_serial_init(&sm, chips[i], 0, TENDRIL_SPEED_FULL);
        model_serial_status(&sm, 0, TENDRIL_SERIAL_DCD | TENDRIL_SERIAL_DSR);
        model_serial_status(&sm, 0, TENDRIL_SERIAL_CTS);
        start(AT_STATUS, (i & 1) != 0);
        finish(0);
    }
}

static const struct check_case cases[] = {
    { "attach", attach },
    { "write_done", write_done },
    { "op_done", op_done },
    { "deferred_done", deferred_done },
    { "receive", receive },
    { "status", status }
};

int main(int argc, char **argv) {
    return check_main(argc, argv, cases, sizeof(cases) / sizeof(struct check_case));
}
