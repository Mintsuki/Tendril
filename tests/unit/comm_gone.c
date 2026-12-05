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

// The serial and network class drivers when a callback of the embedder polls
// the controller, nested, and sees the device go, unplugged or unconfigured:
// the driver goes on from the callback without touching what the disconnect
// freed, ends every call before the detach, and calls nothing after it.

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <tendril/net.h>
#include <tendril/serial.h>
#include <tendril/spec.h>
#include <tendril/tendril.h>
#include <host/check.h>
#include <host/fake_hc.h>
#include <host/glue.h>
#include <host/model.h>
#include <host/model_net.h>
#include <host/model_serial.h>

// The callback that takes the device away, once.
#define AT_NONE 0
#define AT_ATTACH 1
#define AT_DONE 2
#define AT_RECEIVE 3
#define AT_STATUS 4
#define AT_LINK 5

static struct tendril_hc *hc;
static struct model_serial sm;
static struct model_net nm;
static struct tendril_serial *port;
static struct tendril_net *net;
static int gone_at;
// Unconfigures the device rather than unplugging it.
static bool unconfigure;
// The dones to come before the one that takes the device away.
static size_t dones_first;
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

static void serial_attach(struct tendril_serial *p) {
    port = p;
    attaches++;
    go(AT_ATTACH, tendril_serial_device(p));
}

static void serial_detach(struct tendril_serial *p) {
    (void)p;
    detaches++;
    port = NULL;
}

static void serial_receive(struct tendril_serial *p, const uint8_t *data, size_t len) {
    (void)data;
    (void)len;
    late += detaches;
    go(AT_RECEIVE, tendril_serial_device(p));
}

static void serial_status(struct tendril_serial *p, uint32_t status) {
    (void)status;
    late += detaches;
    go(AT_STATUS, tendril_serial_device(p));
}

static const struct tendril_serial_callbacks serial_callbacks = {
    .attach = serial_attach,
    .detach = serial_detach,
    .receive = serial_receive,
    .status = serial_status
};

static void net_attach(struct tendril_net *n) {
    net = n;
    attaches++;
    go(AT_ATTACH, tendril_net_device(n));
}

static void net_detach(struct tendril_net *n) {
    (void)n;
    detaches++;
    net = NULL;
}

static void net_link(struct tendril_net *n, bool up, uint32_t rx_bps, uint32_t tx_bps) {
    (void)up;
    (void)rx_bps;
    (void)tx_bps;
    late += detaches;
    go(AT_LINK, tendril_net_device(n));
}

static void net_receive(struct tendril_net *n, const uint8_t *data, size_t len) {
    (void)data;
    (void)len;
    late += detaches;
    go(AT_RECEIVE, tendril_net_device(n));
}

static const struct tendril_net_callbacks net_callbacks = {
    .attach = net_attach,
    .detach = net_detach,
    .link = net_link,
    .receive = net_receive
};

static void on_done(void *ctx, int status) {
    (void)status;
    late += detaches;
    if (dones++ >= dones_first) {
        go(AT_DONE, ctx);
    }
}

static void start(struct model_device *model, int at, bool unconfig) {
    attaches = 0;
    detaches = 0;
    dones = 0;
    dones_first = 0;
    late = 0;
    port = NULL;
    net = NULL;
    gone_at = at;
    unconfigure = unconfig;
    tendril_serial_register(&serial_callbacks);
    tendril_net_register(&net_callbacks);
    hc = fake_hc_add(1);
    fake_hc_plug(hc, 1, model);
    fake_hc_run(hc, 2000);
}

static void finish(size_t calls) {
    fake_hc_run(hc, 500);
    CHECK(attaches == 1 && detaches == 1 && port == NULL && net == NULL);
    CHECK(dones == calls && late == 0);
    fake_hc_remove(hc);
    CHECK(glue_outstanding() == 0);
}

// Serial ports

static void serial_attach_gone(void) {
    model_serial_init(&sm, MODEL_SERIAL_ACM, 0, TENDRIL_SPEED_FULL);
    start(&sm.device, AT_ATTACH, false);
    finish(0);
    model_serial_init(&sm, MODEL_SERIAL_CP2102, 0, TENDRIL_SPEED_FULL);
    start(&sm.device, AT_ATTACH, true);
    finish(0);
}

static void serial_write_done(void) {
    model_serial_init(&sm, MODEL_SERIAL_ACM, 0, TENDRIL_SPEED_FULL);
    start(&sm.device, AT_DONE, false);
    struct tendril_device *dev = tendril_serial_device(port);
    CHECK(tendril_serial_write(port, "abc", 3, on_done, dev) == TENDRIL_OK);
    CHECK(tendril_serial_write(port, "def", 3, on_done, dev) == TENDRIL_OK);
    finish(2);
}

static void serial_op_done(void) {
    static const struct tendril_serial_config line = {
        9600, 8, TENDRIL_SERIAL_PARITY_NONE, TENDRIL_SERIAL_STOP_1, false
    };
    for (size_t i = 0; i < 2; i++) {
        model_serial_init(&sm, MODEL_SERIAL_FT232R, 0, TENDRIL_SPEED_FULL);
        start(&sm.device, AT_DONE, i != 0);
        struct tendril_device *dev = tendril_serial_device(port);
        CHECK(tendril_serial_configure(port, &line, on_done, dev) == TENDRIL_OK);
        CHECK(tendril_serial_set_lines(port, true, false, on_done, dev) == TENDRIL_OK);
        CHECK(tendril_serial_set_break(port, true, on_done, dev) == TENDRIL_OK);
        finish(3);
    }
}

// A write refused at once, as its pipe stays halted, finishes from the work
// that reports what finished during a call.
static void serial_deferred_done(void) {
    model_serial_init(&sm, MODEL_SERIAL_ACM, 0, TENDRIL_SPEED_FULL);
    start(&sm.device, AT_DONE, true);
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

static void serial_receive_gone(void) {
    model_serial_init(&sm, MODEL_SERIAL_ACM, 0, TENDRIL_SPEED_FULL);
    model_serial_receive(&sm, 0, "hello", 5);
    model_serial_receive(&sm, 0, "again", 5);
    start(&sm.device, AT_RECEIVE, false);
    finish(0);
    model_serial_init(&sm, MODEL_SERIAL_FT232R, 0, TENDRIL_SPEED_FULL);
    model_serial_receive(&sm, 0, "hello", 5);
    start(&sm.device, AT_RECEIVE, true);
    finish(0);
}

static void serial_status_gone(void) {
    static const int chips[] = {
        MODEL_SERIAL_ACM, MODEL_SERIAL_FT232R, MODEL_SERIAL_PL2303_HX, MODEL_SERIAL_CH340,
        MODEL_SERIAL_CP2102
    };
    for (size_t i = 0; i < sizeof(chips) / sizeof(int); i++) {
        model_serial_init(&sm, chips[i], 0, TENDRIL_SPEED_FULL);
        model_serial_status(&sm, 0, TENDRIL_SERIAL_DCD | TENDRIL_SERIAL_DSR);
        model_serial_status(&sm, 0, TENDRIL_SERIAL_CTS);
        start(&sm.device, AT_STATUS, (i & 1) != 0);
        finish(0);
    }
}

// Network adapters

static uint8_t frame[60] = {
    0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x02, 0, 0, 0, 0, 0x02, 0x08, 0x06
};

// Adapters whose link is reported at once: one without a notification
// endpoint, and an RNDIS one.
static void net_attach_gone(void) {
    model_net_init(&nm, MODEL_NET_ECM, MODEL_NET_NO_INTERRUPT, TENDRIL_SPEED_HIGH);
    start(&nm.device, AT_ATTACH, false);
    finish(0);
    model_net_init(&nm, MODEL_NET_RNDIS, 0, TENDRIL_SPEED_HIGH);
    start(&nm.device, AT_ATTACH, true);
    finish(0);
}

// Two frames go out alone, then two in one NTB, whose first done takes the
// device away.
static void net_send_done(void) {
    model_net_init(&nm, MODEL_NET_NCM, 0, TENDRIL_SPEED_HIGH);
    start(&nm.device, AT_DONE, false);
    struct tendril_device *dev = tendril_net_device(net);
    dones_first = 2;
    for (size_t i = 0; i < 4; i++) {
        CHECK(tendril_net_send(net, frame, sizeof(frame), on_done, dev) == TENDRIL_OK);
    }
    finish(4);
}

static void net_op_done(void) {
    static const uint8_t addrs[] = { 0x01, 0, 0x5e, 0, 0, 1, 0x01, 0, 0x5e, 0, 0, 2 };
    static const int kinds[] = { MODEL_NET_ECM, MODEL_NET_RNDIS };
    for (size_t i = 0; i < sizeof(kinds) / sizeof(int); i++) {
        model_net_init(&nm, kinds[i], 0, TENDRIL_SPEED_HIGH);
        start(&nm.device, AT_DONE, i != 0);
        struct tendril_device *dev = tendril_net_device(net);
        uint16_t filter = TENDRIL_NET_FILTER_DIRECTED | TENDRIL_NET_FILTER_MULTICAST;
        CHECK(tendril_net_set_filter(net, filter, on_done, dev) == TENDRIL_OK);
        CHECK(tendril_net_set_multicast(net, addrs, 2, on_done, dev) == TENDRIL_OK);
        finish(2);
    }
}

// Requests failed one by one once the first finds the device gone, before its
// disconnect, which the second's done then brings: the third still ends first.
static void net_ops_failed(void) {
    model_net_init(&nm, MODEL_NET_ECM, 0, TENDRIL_SPEED_HIGH);
    start(&nm.device, AT_DONE, false);
    struct tendril_device *dev = tendril_net_device(net);
    dones_first = 1;
    struct model_net_fault gone = {
        MODEL_NET_ON_REQUEST, MODEL_NET_SET_PACKET_FILTER, 0, MODEL_NET_FAULT_ERROR,
        (uint32_t)TENDRIL_ERR_NO_DEVICE, 0, 1
    };
    model_net_fault(&nm, &gone);
    CHECK(tendril_net_set_filter(net, TENDRIL_NET_FILTER_DIRECTED, on_done, dev) == TENDRIL_OK);
    CHECK(tendril_net_set_filter(net, TENDRIL_NET_FILTER_BROADCAST, on_done, dev) == TENDRIL_OK);
    CHECK(tendril_net_set_filter(net, TENDRIL_NET_FILTER_DIRECTED, on_done, dev) == TENDRIL_OK);
    finish(3);
}

// Requests refused at once, as the device changes configuration, finish from
// the work that reports what finished during a call.
static void net_deferred_done(void) {
    model_net_init(&nm, MODEL_NET_ECM, 0, TENDRIL_SPEED_HIGH);
    start(&nm.device, AT_DONE, false);
    struct tendril_device *dev = tendril_net_device(net);
    CHECK(tendril_device_set_configuration(dev, 1, NULL, NULL) == TENDRIL_OK);
    CHECK(tendril_net_set_filter(net, TENDRIL_NET_FILTER_BROADCAST, on_done, dev) == TENDRIL_OK);
    CHECK(tendril_net_set_filter(net, TENDRIL_NET_FILTER_DIRECTED, on_done, dev) == TENDRIL_OK);
    finish(2);
}

// Three frames to a transfer where the framing allows.
static void net_receive_gone(void) {
    static const int kinds[] = { MODEL_NET_ECM, MODEL_NET_NCM, MODEL_NET_RNDIS };
    for (size_t i = 0; i < sizeof(kinds) / sizeof(int); i++) {
        model_net_init(&nm, kinds[i], 0, TENDRIL_SPEED_HIGH);
        nm.rx_batch = 3;
        for (size_t k = 0; k < 3; k++) {
            model_net_receive(&nm, frame, sizeof(frame), 0);
        }
        start(&nm.device, AT_RECEIVE, i == 1);
        finish(0);
    }
}

// Notifications, two to a transfer, and an RNDIS indication.
static void net_link_gone(void) {
    static const uint8_t two[] = {
        0xa1, 0x00, 1, 0, 0, 0, 0, 0, 0xa1, 0x00, 0, 0, 0, 0, 0, 0
    };
    model_net_init(&nm, MODEL_NET_ECM, 0, TENDRIL_SPEED_HIGH);
    model_net_notify(&nm, two, sizeof(two), 0);
    start(&nm.device, AT_LINK, false);
    finish(0);
    model_net_init(&nm, MODEL_NET_RNDIS, 0, TENDRIL_SPEED_HIGH);
    model_net_rndis_status(&nm, MODEL_NET_RNDIS_MEDIA_DISCONNECT, 3000);
    start(&nm.device, AT_NONE, true);
    gone_at = AT_LINK;
    fake_hc_run(hc, 2000);
    CHECK(gone_at == AT_NONE);
    finish(0);
}

static const struct check_case cases[] = {
    { "serial_attach", serial_attach_gone },
    { "serial_write_done", serial_write_done },
    { "serial_op_done", serial_op_done },
    { "serial_deferred_done", serial_deferred_done },
    { "serial_receive", serial_receive_gone },
    { "serial_status", serial_status_gone },
    { "net_attach", net_attach_gone },
    { "net_send_done", net_send_done },
    { "net_op_done", net_op_done },
    { "net_ops_failed", net_ops_failed },
    { "net_deferred_done", net_deferred_done },
    { "net_receive", net_receive_gone },
    { "net_link", net_link_gone }
};

int main(int argc, char **argv) {
    return check_main(argc, argv, cases, sizeof(cases) / sizeof(struct check_case));
}
