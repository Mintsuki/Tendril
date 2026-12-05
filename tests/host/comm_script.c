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

// A script is a run of operations, each a byte that picks it and the bytes of
// its arguments, which read as 0 past the end. Those that call a class
// driver's API pick one of the functions attached, or, from inside a callback
// of one, that one; from inside a callback, the operations are those the
// script has left once an inline operation armed callbacks to take them.

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <tendril/net.h>
#include <tendril/serial.h>
#include <tendril/tendril.h>
#include <host/comm_script.h>
#include <host/exercise.h>
#include <host/fake_hc.h>
#include <host/glue.h>
#include <host/model.h>
#include <host/model_net.h>
#include <host/model_serial.h>
#include <host/model_stream.h>

#define NS_PER_MS ((uint64_t)1000000)
// The least the device runs for, and the most the script runs it for, long
// enough for the drivers' timeouts and keepalives.
#define RUN_MS 3000
#define SCRIPT_MS 20000
#define MAX_BURST 80
#define MAX_STEPS 400
#define MAX_DEPTH 2
#define MAX_FUNCTIONS 8
#define MAX_CALLS 1024
#define MAC_LEN 6
#define ETH_HEADER_LEN 14
#define VLAN_TAG_LEN 4
#define RNDIS_MAX_FRAME 2046
#define MAX_FRAME_LIMIT 16384
#define MAX_MC_BYTES 65535

#define OP_RUN 0
#define OP_NET_SEND 1
#define OP_NET_FILTER 2
#define OP_NET_MULTICAST 3
#define OP_NET_SYNC 4
#define OP_SERIAL_CONFIGURE 5
#define OP_SERIAL_LINES 6
#define OP_SERIAL_BREAK 7
#define OP_SERIAL_RECEIVE 8
#define OP_SERIAL_WRITE 9
#define OP_SERIAL_SYNC 10
#define OP_SUSPEND 11
#define OP_RESUME 12
#define OP_RESET 13
#define OP_CONFIGURE 14
#define OP_FAIL_ALLOC 15
#define OP_PLUG 16
#define OP_INLINE 17
#define OP_SLEEP 18
#define OP_HC_FAIL 19
#define OP_CHECK 20
#define OP_NET_BURST 21
#define OP_HC_ERROR 22
#define OPS 23

#define LINE_STATES \
    (TENDRIL_SERIAL_DCD | TENDRIL_SERIAL_DSR | TENDRIL_SERIAL_RI | TENDRIL_SERIAL_CTS)
#define STATUS_BITS ((uint32_t)0xff)

// An asynchronous call that went out, which its `done` must end once.
struct call {
    struct tendril_net *net;
    struct tendril_serial *port;
    bool started;
    size_t dones;
};

static struct {
    struct tendril_hc *hc;
    struct model_device *model;
    bool plugged;
    bool removing;
    const uint8_t *script;
    size_t size;
    size_t pos;
    size_t steps;
    uint64_t end;
    struct tendril_net *nets[MAX_FUNCTIONS];
    size_t num_nets;
    struct tendril_serial *ports[MAX_FUNCTIONS];
    size_t num_ports;
    struct call calls[MAX_CALLS];
    size_t num_calls;
    // Callbacks left to take an operation each, how deep such operations nest,
    // and the function of the callback under way.
    size_t inline_left;
    size_t depth;
    struct tendril_net *self_net;
    struct tendril_serial *self_port;
    // The functions whose detach callbacks are under way.
    struct tendril_net *detaching_net;
    struct tendril_serial *detaching_port;
    // Calls under way that must not run a callback before they return.
    size_t quiet;
    // The first promise broken.
    const char *broken;
} s;

static uint8_t frame_pool[MAX_FRAME_LIMIT + 64];
static uint8_t write_pool[65536 + 64];
static uint8_t mc_pool[MAX_MC_BYTES + 64];
static volatile uint8_t sink;

static void broken(const char *what) {
    if (s.broken == NULL) {
        s.broken = what;
    }
}

static uint8_t take(void) {
    return s.pos < s.size ? s.script[s.pos++] : 0;
}

static struct call *new_call(struct tendril_net *net, struct tendril_serial *port) {
    if (s.num_calls == MAX_CALLS) {
        return NULL;
    }
    struct call *c = &s.calls[s.num_calls++];
    c->net = net;
    c->port = port;
    return c;
}

// Records what a call returned: one that did not start must never end.
static void started(struct call *c, int status) {
    if (c != NULL) {
        c->started = status == TENDRIL_OK;
    }
}

// Every callback runs from within tendril_hc_poll(), or while the controller
// goes away, never from within a call that does neither.
static void entered(void) {
    if (s.quiet != 0) {
        broken("a callback ran from within a call that does not poll");
    }
}

static void touch(const uint8_t *data, size_t len) {
    uint8_t sum = 0;
    for (size_t i = 0; i < len; i++) {
        sum = (uint8_t)(sum + data[i]);
    }
    sink = sum;
}

static bool has_net(struct tendril_net *net) {
    for (size_t i = 0; i < s.num_nets; i++) {
        if (s.nets[i] == net) {
            return true;
        }
    }
    return false;
}

static bool has_port(struct tendril_serial *port) {
    for (size_t i = 0; i < s.num_ports; i++) {
        if (s.ports[i] == port) {
            return true;
        }
    }
    return false;
}

// What the accessors give is within what the API says.
static void check_net(struct tendril_net *net) {
    const uint8_t *mac = tendril_net_mac(net);
    size_t max = tendril_net_max_frame(net);
    uint8_t any = 0;

    s.quiet++;
    for (size_t i = 0; i < MAC_LEN; i++) {
        any = (uint8_t)(any | mac[i]);
    }
    if (any == 0 || (mac[0] & 1) != 0) {
        broken("a network adapter's station address is not a unicast one");
    }
    if (max < ETH_HEADER_LEN || max > MAX_FRAME_LIMIT) {
        broken("a network adapter's largest frame is out of range");
    }
    if (tendril_net_kind(net) == TENDRIL_NET_RNDIS && max > RNDIS_MAX_FRAME) {
        broken("an RNDIS adapter takes frames longer than 2046 bytes");
    }
    if (tendril_net_kind(net) < TENDRIL_NET_ECM || tendril_net_kind(net) > TENDRIL_NET_RNDIS) {
        broken("a network adapter is of no kind");
    }
    if (tendril_net_device(net) == NULL || tendril_net_multicast_filters(net) > 0x7fff) {
        broken("a network adapter's accessors give nonsense");
    }
    (void)tendril_net_interface(net);
    (void)tendril_net_link_up(net);
    tendril_net_set_user(net, &s);
    if (tendril_net_user(net) != &s) {
        broken("a network adapter's user pointer is lost");
    }
    s.quiet--;
}

static void check_port(struct tendril_serial *port) {
    s.quiet++;
    if (tendril_serial_kind(port) < TENDRIL_SERIAL_ACM
     || tendril_serial_kind(port) > TENDRIL_SERIAL_CP210X) {
        broken("a serial port is of no kind");
    }
    if (tendril_serial_device(port) == NULL
     || (tendril_serial_status(port) & ~LINE_STATES) != 0) {
        broken("a serial port's accessors give nonsense");
    }
    (void)tendril_serial_interface(port);
    tendril_serial_set_user(port, &s);
    if (tendril_serial_user(port) != &s) {
        broken("a serial port's user pointer is lost");
    }
    s.quiet--;
}

static void step(void);

// Runs the script's next operation from inside a callback of `net` or `port`,
// where an inline operation armed callbacks to.
static void hook(struct tendril_net *net, struct tendril_serial *port) {
    if (s.inline_left == 0 || s.depth >= MAX_DEPTH || s.pos >= s.size
     || s.steps >= MAX_STEPS) {
        return;
    }
    struct tendril_net *outer_net = s.self_net;
    struct tendril_serial *outer_port = s.self_port;
    s.inline_left--;
    s.depth++;
    s.self_net = net;
    s.self_port = port;
    step();
    s.self_net = outer_net;
    s.self_port = outer_port;
    s.depth--;
}

static void on_done(void *ctx, int status) {
    struct call *c = ctx;
    entered();
    if (!c->started) {
        broken("done ran for a call that did not start");
    }
    if (c->dones++ != 0) {
        broken("done ran twice");
    }
    if (status < TENDRIL_OK || status > TENDRIL_ERR_RESET) {
        broken("done got no status");
    }
    hook(c->net, c->port);
}

typedef void (*completion)(void *ctx, int status);

// No `done` where there was no room to keep the call.
static completion done_for(const struct call *c) {
    return c != NULL ? on_done : NULL;
}

// Every call of a function that is going away has ended by its detach.
static void check_calls_ended(struct tendril_net *net, struct tendril_serial *port) {
    for (size_t i = 0; i < s.num_calls; i++) {
        const struct call *c = &s.calls[i];
        bool mine = (net != NULL && c->net == net) || (port != NULL && c->port == port);
        if (c->started && c->dones == 0 && mine) {
            broken("a function was detached with a call of it outstanding");
        }
    }
}

// Network adapters

static void net_attach(struct tendril_net *net) {
    entered();
    if (has_net(net) || s.num_nets == MAX_FUNCTIONS) {
        broken("a network adapter attached twice");
        return;
    }
    s.nets[s.num_nets++] = net;
    check_net(net);
    hook(net, NULL);
}

static void net_detach(struct tendril_net *net) {
    entered();
    if (!has_net(net)) {
        broken("a network adapter was detached without being attached");
        return;
    }
    check_calls_ended(net, NULL);
    struct tendril_net *outer = s.detaching_net;
    s.detaching_net = net;
    hook(net, NULL);
    s.detaching_net = outer;
    for (size_t i = 0; i < s.num_nets; i++) {
        if (s.nets[i] == net) {
            s.nets[i] = s.nets[--s.num_nets];
            break;
        }
    }
}

static void net_link(struct tendril_net *net, bool up, uint32_t rx_bps, uint32_t tx_bps) {
    (void)rx_bps;
    (void)tx_bps;
    entered();
    if (!has_net(net)) {
        broken("a link was reported for a network adapter not attached");
        return;
    }
    s.quiet++;
    bool link_up = tendril_net_link_up(net);
    s.quiet--;
    if (up != link_up) {
        broken("a link was reported other than tendril_net_link_up() says");
    }
    hook(net, NULL);
}

static void net_receive(struct tendril_net *net, const uint8_t *frame, size_t len) {
    entered();
    if (!has_net(net)) {
        broken("a frame was received for a network adapter not attached");
        return;
    }
    s.quiet++;
    size_t max;
    switch (tendril_net_kind(net)) {
        case TENDRIL_NET_ECM: {
            max = tendril_net_max_frame(net) + VLAN_TAG_LEN;
            break;
        }
        case TENDRIL_NET_NCM: {
            max = MAX_FRAME_LIMIT + VLAN_TAG_LEN;
            break;
        }
        default: {
            max = RNDIS_MAX_FRAME;
            break;
        }
    }
    s.quiet--;
    if (frame == NULL || len < ETH_HEADER_LEN || len > max) {
        broken("a received frame is of a length the API does not allow");
        return;
    }
    touch(frame, len);
    hook(net, NULL);
}

static const struct tendril_net_callbacks net_callbacks = {
    .attach = net_attach,
    .detach = net_detach,
    .link = net_link,
    .receive = net_receive
};

// Serial ports

static void serial_attach(struct tendril_serial *port) {
    entered();
    if (has_port(port) || s.num_ports == MAX_FUNCTIONS) {
        broken("a serial port attached twice");
        return;
    }
    s.ports[s.num_ports++] = port;
    check_port(port);
    hook(NULL, port);
}

static void serial_detach(struct tendril_serial *port) {
    entered();
    if (!has_port(port)) {
        broken("a serial port was detached without being attached");
        return;
    }
    check_calls_ended(NULL, port);
    struct tendril_serial *outer = s.detaching_port;
    s.detaching_port = port;
    hook(NULL, port);
    s.detaching_port = outer;
    for (size_t i = 0; i < s.num_ports; i++) {
        if (s.ports[i] == port) {
            s.ports[i] = s.ports[--s.num_ports];
            break;
        }
    }
}

static void serial_receive(struct tendril_serial *port, const uint8_t *data, size_t len) {
    entered();
    if (!has_port(port)) {
        broken("data was received for a serial port not attached");
        return;
    }
    if (data == NULL || len == 0) {
        broken("a serial port received nothing");
        return;
    }
    touch(data, len);
    hook(NULL, port);
}

static void serial_status(struct tendril_serial *port, uint32_t bits) {
    entered();
    if (!has_port(port)) {
        broken("a status was reported for a serial port not attached");
        return;
    }
    s.quiet++;
    uint32_t kept = tendril_serial_status(port);
    s.quiet--;
    if ((bits & ~STATUS_BITS) != 0 || kept != (bits & LINE_STATES)) {
        broken("a serial port's status is not the one reported");
    }
    hook(NULL, port);
}

static const struct tendril_serial_callbacks serial_callbacks = {
    .attach = serial_attach,
    .detach = serial_detach,
    .receive = serial_receive,
    .status = serial_status
};

// Operations

static struct tendril_net *pick_net(uint8_t pick) {
    if (s.self_net != NULL) {
        return s.self_net;
    }
    return s.num_nets != 0 ? s.nets[pick % s.num_nets] : NULL;
}

static struct tendril_serial *pick_port(uint8_t pick) {
    if (s.self_port != NULL) {
        return s.self_port;
    }
    return s.num_ports != 0 ? s.ports[pick % s.num_ports] : NULL;
}

static struct tendril_device *pick_device(void) {
    s.quiet++;
    struct tendril_device *dev = tendril_hc_port_device(s.hc, 1);
    s.quiet--;
    return dev;
}

// A frame length: one of those at the edges of what the adapter takes, or one
// from 14 bytes to a few past its largest.
static size_t frame_length(size_t max, uint8_t pick) {
    if ((pick & 0x80) != 0) {
        return ETH_HEADER_LEN + (size_t)(pick & 0x7f) * 131 % (max - ETH_HEADER_LEN + 4);
    }
    size_t lengths[] = { 0, 13, 14, 60, 1514, max, max + 1, SIZE_MAX };
    return lengths[pick % 8];
}

static void net_send(uint8_t target, uint8_t pick) {
    struct tendril_net *net = pick_net(target);
    if (net == NULL) {
        return;
    }
    s.quiet++;
    size_t max = tendril_net_max_frame(net);
    size_t len = frame_length(max, pick);
    const uint8_t *frame = (target & 0x40) != 0 ? NULL : frame_pool + (target & 0x0f);
    struct call *c = (target & 0x20) != 0 ? NULL : new_call(net, NULL);
    int status = tendril_net_send(net, frame, len, done_for(c), c);
    s.quiet--;
    started(c, status);
    if (status == TENDRIL_OK && (frame == NULL || len < ETH_HEADER_LEN || len > max)) {
        broken("tendril_net_send() took a frame it must refuse");
    }
}

// Frames enough to fill the queue, past which they are refused.
static void net_burst(uint8_t target, uint8_t count) {
    struct tendril_net *net = pick_net(target);
    if (net == NULL) {
        return;
    }
    for (size_t i = 0; i < (size_t)count % MAX_BURST; i++) {
        struct call *c = new_call(net, NULL);
        s.quiet++;
        int status = tendril_net_send(net, frame_pool, 60, done_for(c), c);
        s.quiet--;
        started(c, status);
    }
}

static void net_filter(uint8_t target, uint16_t filter) {
    struct tendril_net *net = pick_net(target);
    if (net == NULL) {
        return;
    }
    struct call *c = (target & 0x20) != 0 ? NULL : new_call(net, NULL);
    s.quiet++;
    int status = tendril_net_set_filter(net, filter, done_for(c), c);
    s.quiet--;
    started(c, status);
}

// A count of addresses: up to 71, or one at the edges of what the adapter
// takes.
static size_t multicast_count(size_t filters, uint8_t pick) {
    if (pick < 0xf8) {
        return pick % 72;
    }
    size_t counts[] = {
        filters, filters + 1, MAX_MC_BYTES / MAC_LEN, MAX_MC_BYTES / MAC_LEN + 1,
        SIZE_MAX / MAC_LEN + 1, SIZE_MAX, 0, 1
    };
    return counts[pick % 8];
}

static void net_multicast(uint8_t target, uint8_t pick) {
    struct tendril_net *net = pick_net(target);
    if (net == NULL) {
        return;
    }
    s.quiet++;
    size_t filters = tendril_net_multicast_filters(net);
    size_t count = multicast_count(filters, pick);
    const uint8_t *addrs = (target & 0x40) != 0 ? NULL : mc_pool;
    struct call *c = (target & 0x20) != 0 ? NULL : new_call(net, NULL);
    int status = tendril_net_set_multicast(net, addrs, count, done_for(c), c);
    s.quiet--;
    started(c, status);
    bool refuse = count > filters || count > MAX_MC_BYTES / MAC_LEN
               || (addrs == NULL && count != 0);
    if (status == TENDRIL_OK && refuse) {
        broken("tendril_net_set_multicast() took addresses it must refuse");
    }
}

// tendril_net_send_sync(), only where it returns at once: on an adapter going
// away, or with a frame it refuses.
static void net_sync(uint8_t target, uint8_t pick) {
    struct tendril_net *net = pick_net(target);
    if (net == NULL) {
        return;
    }
    s.quiet++;
    size_t max = tendril_net_max_frame(net);
    size_t len = frame_length(max, pick);
    if (net != s.detaching_net) {
        size_t refused[] = { 0, 13, max + 1, SIZE_MAX };
        len = refused[pick % 4];
    }
    int status = tendril_net_send_sync(net, frame_pool, len);
    s.quiet--;
    if (status == TENDRIL_OK) {
        broken("tendril_net_send_sync() took a frame it must refuse");
    }
}

// A rate at the edges of what some adapter takes, or any of 24 bits.
static uint32_t pick_baud(uint8_t pick) {
    static const uint32_t bauds[] = {
        0, 1, 45, 46, 75, 300, 367, 368, 1200, 2941, 2942, 9600, 23529, 23530, 115200,
        230400, 256000, 921600, 1000000, 1228800, 2000000, 2000001, 3000000, 6000000, 6000001,
        12000000, 12000001, UINT32_MAX
    };
    if (pick < 0xe0) {
        return bauds[pick % (sizeof(bauds) / sizeof(uint32_t))];
    }
    uint32_t baud = take();
    baud |= (uint32_t)take() << 8;
    baud |= (uint32_t)take() << 16;
    return baud;
}

// A field from 0 to `count` - 1, or now and then any value.
static uint8_t pick_field(uint8_t pick, uint8_t first, uint8_t count) {
    return pick < 0xf0 ? (uint8_t)(first + pick % count) : pick;
}

static bool config_valid(const struct tendril_serial_config *config) {
    return config->baud != 0 && config->data_bits >= 5
        && config->data_bits <= 8 && config->parity <= TENDRIL_SERIAL_PARITY_SPACE
        && config->stop_bits <= TENDRIL_SERIAL_STOP_2;
}

static void pick_config(uint8_t target, struct tendril_serial_config *config) {
    config->baud = pick_baud(take());
    config->data_bits = pick_field(take(), 5, 4);
    config->parity = pick_field(take(), 0, 5);
    config->stop_bits = pick_field(take(), 0, 3);
    config->rtscts = (target & 0x40) != 0;
}

static void serial_configure(uint8_t target) {
    struct tendril_serial_config config;
    pick_config(target, &config);
    struct tendril_serial *port = pick_port(target);
    if (port == NULL) {
        return;
    }
    struct call *c = (target & 0x20) != 0 ? NULL : new_call(NULL, port);
    s.quiet++;
    int status = tendril_serial_configure(port, &config, done_for(c), c);
    s.quiet--;
    started(c, status);
    if (status == TENDRIL_OK && !config_valid(&config)) {
        broken("tendril_serial_configure() took a line it must refuse");
    }
}

static void serial_lines(uint8_t target) {
    struct tendril_serial *port = pick_port(target);
    if (port == NULL) {
        return;
    }
    bool dtr = (target & 0x40) != 0;
    bool rts = (target & 0x10) != 0;
    struct call *c = (target & 0x20) != 0 ? NULL : new_call(NULL, port);
    s.quiet++;
    int status = tendril_serial_set_lines(port, dtr, rts, done_for(c), c);
    s.quiet--;
    started(c, status);
}

static void serial_break(uint8_t target) {
    struct tendril_serial *port = pick_port(target);
    if (port == NULL) {
        return;
    }
    struct call *c = (target & 0x20) != 0 ? NULL : new_call(NULL, port);
    s.quiet++;
    int status = tendril_serial_set_break(port, (target & 0x40) != 0, done_for(c), c);
    s.quiet--;
    started(c, status);
}

static void serial_receive_on(uint8_t target) {
    struct tendril_serial *port = pick_port(target);
    if (port == NULL) {
        return;
    }
    s.quiet++;
    tendril_serial_set_receive(port, (target & 0x40) != 0);
    s.quiet--;
}

// A write length at the edges of a packet or a buffer, or any up to 12 KiB.
static size_t write_length(uint8_t pick) {
    static const size_t lengths[] = { 0, 1, 2, 63, 64, 65, 255, 256, 512, 4096, 65536 };
    if ((pick & 0x80) != 0) {
        return 1 + (size_t)(pick & 0x7f) * 97;
    }
    return lengths[pick % (sizeof(lengths) / sizeof(size_t))];
}

static void serial_write(uint8_t target, uint8_t pick) {
    struct tendril_serial *port = pick_port(target);
    if (port == NULL) {
        return;
    }
    size_t len = write_length(pick);
    const uint8_t *data = (target & 0x40) != 0 ? NULL : write_pool + (target & 0x0f);
    struct call *c = (target & 0x20) != 0 ? NULL : new_call(NULL, port);
    s.quiet++;
    int status = tendril_serial_write(port, data, len, done_for(c), c);
    s.quiet--;
    started(c, status);
    if (status == TENDRIL_OK && (data == NULL || len == 0)) {
        broken("tendril_serial_write() took a write it must refuse");
    }
}

// The synchronous calls, only where they return at once: on a port going away,
// or with a line or a write they refuse.
static void serial_sync(uint8_t target, uint8_t pick) {
    struct tendril_serial_config config;
    pick_config(target, &config);
    struct tendril_serial *port = pick_port(target);
    if (port == NULL) {
        return;
    }
    bool going = port == s.detaching_port;
    int status;
    s.quiet++;
    if ((pick & 1) != 0) {
        if (!going) {
            config.baud = 0;
        }
        status = tendril_serial_configure_sync(port, &config);
    } else {
        size_t len = going ? write_length(pick) : 0;
        status = tendril_serial_write_sync(port, write_pool, len);
    }
    s.quiet--;
    if (status == TENDRIL_OK) {
        broken("a synchronous serial call took what it must refuse");
    }
}

static void device_call(int op, uint8_t arg) {
    struct tendril_device *dev = pick_device();
    if (dev == NULL) {
        return;
    }
    if (op == OP_RESUME && (arg & 0x80) != 0) {
        s.quiet++;
        (void)fake_hc_wake(s.hc, 1);
        s.quiet--;
        return;
    }
    struct call *c = new_call(NULL, NULL);
    int status;
    s.quiet++;
    switch (op) {
        case OP_SUSPEND: {
            status = tendril_device_suspend(dev, (arg & 1) != 0, done_for(c), c);
            break;
        }
        case OP_RESUME: {
            status = tendril_device_resume(dev, done_for(c), c);
            break;
        }
        case OP_RESET: {
            status = tendril_device_reset(dev, done_for(c), c);
            break;
        }
        default: {
            status = tendril_device_set_configuration(dev, (uint8_t)(arg % 3), done_for(c), c);
            break;
        }
    }
    s.quiet--;
    started(c, status);
}

// The controller fails transfers as they are submitted, refusing them or
// ending them with any status.
static void hc_error(uint8_t arg) {
    size_t count = (size_t)take() % 4 + 1;
    int status = TENDRIL_ERR_NO_MEMORY + take() % TENDRIL_ERR_RESET;
    fake_hc_fail_op(FAKE_HC_OP_SUBMIT, (size_t)arg % 16 + 1, count, status, (arg & 0x80) != 0);
}

static void run(uint8_t arg) {
    if (s.removing) {
        return;
    }
    uint64_t ms = (uint64_t)arg * 4 + 1;
    if (s.depth != 0) {
        ms = (uint64_t)(arg % 32) + 1;
    } else if (arg >= 0xc0) {
        // Long enough for the timeouts.
        ms = (uint64_t)(arg - 0xbf) * 256;
    }
    uint64_t now = glue_time();
    if (s.depth == 0 && now + ms * NS_PER_MS > s.end) {
        ms = now < s.end ? (s.end - now) / NS_PER_MS + 1 : 1;
    }
    fake_hc_run(s.hc, ms);
}

static void plug(void) {
    if (s.removing) {
        return;
    }
    s.plugged = !s.plugged;
    s.quiet++;
    fake_hc_plug(s.hc, 1, s.plugged ? s.model : NULL);
    s.quiet--;
}

// System sleep, which must not be entered from a callback.
static void sleep_hc(uint8_t arg) {
    if (s.depth != 0 || s.removing) {
        return;
    }
    if (tendril_hc_suspend(s.hc, (arg & 1) != 0) == TENDRIL_OK) {
        (void)tendril_hc_resume(s.hc);
    }
}

// The accessors, and the busy hooks through tendril_hc_ready().
static void check_all(void) {
    for (size_t i = 0; i < s.num_nets; i++) {
        check_net(s.nets[i]);
    }
    for (size_t i = 0; i < s.num_ports; i++) {
        check_port(s.ports[i]);
    }
    s.quiet++;
    (void)tendril_hc_ready(s.hc);
    s.quiet--;
}

static void step(void) {
    uint8_t op = take();
    uint8_t arg = take();

    s.steps++;
    switch (op % OPS) {
        case OP_RUN: {
            run(arg);
            break;
        }
        case OP_NET_SEND: {
            net_send(arg, take());
            break;
        }
        case OP_NET_FILTER: {
            uint16_t filter = take();
            filter = (uint16_t)(filter | take() << 8);
            net_filter(arg, filter);
            break;
        }
        case OP_NET_MULTICAST: {
            net_multicast(arg, take());
            break;
        }
        case OP_NET_SYNC: {
            net_sync(arg, take());
            break;
        }
        case OP_SERIAL_CONFIGURE: {
            serial_configure(arg);
            break;
        }
        case OP_SERIAL_LINES: {
            serial_lines(arg);
            break;
        }
        case OP_SERIAL_BREAK: {
            serial_break(arg);
            break;
        }
        case OP_SERIAL_RECEIVE: {
            serial_receive_on(arg);
            break;
        }
        case OP_SERIAL_WRITE: {
            serial_write(arg, take());
            break;
        }
        case OP_SERIAL_SYNC: {
            serial_sync(arg, take());
            break;
        }
        case OP_SUSPEND:
        case OP_RESUME:
        case OP_RESET:
        case OP_CONFIGURE: {
            device_call(op % OPS, arg);
            break;
        }
        case OP_FAIL_ALLOC: {
            glue_fail_alloc((size_t)arg % 64);
            break;
        }
        case OP_PLUG: {
            plug();
            break;
        }
        case OP_INLINE: {
            s.inline_left = (size_t)arg % 8;
            break;
        }
        case OP_SLEEP: {
            sleep_hc(arg);
            break;
        }
        case OP_NET_BURST: {
            net_burst(arg, take());
            break;
        }
        case OP_HC_ERROR: {
            hc_error(arg);
            break;
        }
        case OP_HC_FAIL: {
            if (arg == 0x5a && !s.removing) {
                fake_hc_fail(s.hc);
            }
            break;
        }
        default: {
            check_all();
            break;
        }
    }
}

bool comm_script_run(struct model_device *model, const uint8_t *script, size_t size) {
    glue_reset();
    exercise_register();
    tendril_net_register(&net_callbacks);
    tendril_serial_register(&serial_callbacks);
    memset(&s, 0, sizeof(s));
    for (size_t i = 0; i < sizeof(frame_pool); i++) {
        frame_pool[i] = (uint8_t)(i * 7 + 1);
    }
    s.script = script;
    s.size = size;
    s.model = model;
    s.hc = fake_hc_add(1);
    if (s.hc != NULL) {
        uint64_t start = glue_time();
        s.end = start + SCRIPT_MS * NS_PER_MS;
        plug();
        while (s.pos < s.size && s.steps < MAX_STEPS && glue_time() < s.end) {
            step();
        }
        glue_fail_alloc(0);
        fake_hc_fail_op(FAKE_HC_OP_SUBMIT, 0, 0, TENDRIL_OK, false);
        uint64_t now = glue_time();
        uint64_t least = start + RUN_MS * NS_PER_MS;
        if (now < least) {
            fake_hc_run(s.hc, (least - now) / NS_PER_MS + 1);
        }
        if (s.plugged) {
            plug();
        }
        fake_hc_run(s.hc, 500);
        s.removing = true;
        fake_hc_remove(s.hc);
        s.removing = false;
    }
    for (size_t i = 0; i < s.num_calls; i++) {
        if (s.calls[i].started && s.calls[i].dones != 1) {
            broken("a call that started never ended");
        }
    }
    if (s.num_nets != 0 || s.num_ports != 0) {
        broken("a function was never detached");
    }
    if (glue_outstanding() != 0) {
        fprintf(stderr, "comm_script: %zu allocations left\n", glue_outstanding());
        return false;
    }
    if (s.broken != NULL) {
        fprintf(stderr, "comm_script: %s\n", s.broken);
        return false;
    }
    return true;
}

bool comm_script_input(const uint8_t *data, size_t size) {
    static struct model_stream stream;
    size_t script = 0;
    if (size != 0) {
        script = data[0] < size - 1 ? data[0] : size - 1;
        data++;
        size--;
    }
    model_stream_init(&stream, data + script, size - script);
    return comm_script_run(&stream.device, data, script);
}

// Seeds

#define SEED_ROOM 65536

static uint8_t tape_data[SEED_ROOM];
static uint8_t seed[SEED_ROOM];

static bool write_seed(const char *dir, const char *name, size_t size) {
    char path[1024];
    snprintf(path, sizeof(path), "%s/%s", dir, name);
    FILE *f = fopen(path, "wb");
    if (f == NULL) {
        fprintf(stderr, "comm_script: cannot open %s\n", path);
        return false;
    }
    bool ok = fwrite(seed, 1, size, f) == size;
    ok &= fclose(f) == 0;
    if (!ok) {
        fprintf(stderr, "comm_script: cannot write %s\n", path);
    }
    return ok;
}

// Runs `model` under `script` with its answers recorded, and writes the seed
// that replays them.
static bool record(
    const char *dir,
    const char *name,
    struct model_device *model,
    const uint8_t *script,
    size_t size
) {
    struct model_tape tape = { tape_data, sizeof(tape_data), 0, false, false, 0 };
    model->tape = &tape;
    bool ok = comm_script_run(model, script, size);
    model->tape = NULL;
    if (!ok) {
        fprintf(stderr, "comm_script: %s does not run cleanly\n", name);
        return false;
    }
    seed[0] = (uint8_t)size;
    memcpy(seed + 1, script, size);
    size_t head = model_stream_head(
        seed + 1 + size, SEED_ROOM - 1 - size, model->speed, model->device, model->configs[0]
    );
    size_t total = 1 + size + head + tape.size;
    if (tape.full || head == 0 || total > SEED_ROOM) {
        fprintf(stderr, "comm_script: %s does not fit\n", name);
        return false;
    }
    memcpy(seed + 1 + size + head, tape.data, tape.size);
    if (!write_seed(dir, name, total)) {
        return false;
    }
    if (!comm_script_input(seed, total)) {
        fprintf(stderr, "comm_script: %s does not replay cleanly\n", name);
        return false;
    }
    return true;
}

// Frames sent, a queue's worth among them, and the filters set, inline from
// the callbacks too, through a suspend and a resume, a transfer the controller
// fails, and long enough for keepalives, and calls the adapter must refuse.
static const uint8_t net_script[] = {
    OP_RUN, 250, OP_CHECK, 0, OP_NET_SEND, 0, 3, OP_NET_SEND, 0, 0x85, OP_NET_SEND, 0, 5,
    OP_NET_FILTER, 0, 0x1f, 0, OP_NET_MULTICAST, 0, 3, OP_INLINE, 3, OP_RUN, 20,
    OP_NET_SEND, 0, 6, OP_NET_SEND, 0x40, 3, OP_NET_SYNC, 0, 1, OP_NET_MULTICAST, 0, 0xf9,
    OP_NET_BURST, 0, 70, OP_RUN, 50, OP_SUSPEND, 0, OP_RUN, 50, OP_NET_SEND, 0, 3,
    OP_RESUME, 0, OP_RUN, 100, OP_HC_ERROR, 1, 0, 19, OP_NET_SEND, 0, 3, OP_RUN, 50,
    OP_NET_FILTER, 0x20, 0x04, 0, OP_INLINE, 2, OP_RUN, 100, OP_NET_SEND, 0, 3, OP_NET_SEND,
    0x20, 4, OP_RUN, 0xd8
};

// Lines set, with rates at the edges of each chip's, breaks, writes, and
// receiving paused, inline from the callbacks too, through a suspend and a
// resume, and calls the port must refuse.
static const uint8_t serial_script[] = {
    OP_RUN, 250, OP_CHECK, 0, OP_SERIAL_CONFIGURE, 0, 11, 2, 1, 0,
    OP_SERIAL_CONFIGURE, 0, 17, 3, 2, 2, OP_SERIAL_CONFIGURE, 0x40, 14, 3, 0, 0,
    OP_SERIAL_CONFIGURE, 0, 0, 3, 0, 0, OP_SERIAL_LINES, 0x50, OP_SERIAL_BREAK, 0x40,
    OP_SERIAL_BREAK, 0, OP_SERIAL_WRITE, 0, 3, OP_SERIAL_WRITE, 0, 0, OP_SERIAL_RECEIVE, 0,
    OP_INLINE, 3, OP_RUN, 50, OP_SERIAL_RECEIVE, 0x40, OP_SERIAL_SYNC, 0, 0, 3, 0, 0, 1,
    OP_RUN, 50, OP_SUSPEND, 0, OP_RUN, 50, OP_SERIAL_WRITE, 0, 0x85, OP_RESUME, 0,
    OP_RUN, 100, OP_SERIAL_CONFIGURE, 0x20, 24, 3, 4, 1, OP_SERIAL_CONFIGURE, 0, 8, 2, 0, 0,
    OP_SERIAL_CONFIGURE, 0, 1, 3, 0, 0, OP_SERIAL_CONFIGURE, 0, 26, 3, 0, 0,
    OP_INLINE, 2, OP_RUN, 200
};

static bool net_seeds(const char *dir) {
    static struct model_net net;
    // The IDs of the RNDIS function that the driver leaves alone, or 0 for the
    // model's.
    static const struct {
        const char *name;
        int kind;
        uint32_t layout;
        uint16_t vendor;
        uint16_t product;
    } adapters[] = {
        { "net-ecm", MODEL_NET_ECM, 0, 0, 0 },
        { "net-ecm-crc32", MODEL_NET_ECM, MODEL_NET_CRC32, 0, 0 },
        { "net-ecm-single", MODEL_NET_ECM, MODEL_NET_SINGLE | MODEL_NET_CRC32, 0, 0 },
        { "net-ecm-mdlm", MODEL_NET_ECM, MODEL_NET_MDLM | MODEL_NET_NO_INTERRUPT, 0, 0 },
        { "net-ncm", MODEL_NET_NCM, 0, 0, 0 },
        { "net-ncm-huawei", MODEL_NET_NCM, MODEL_NET_HUAWEI | MODEL_NET_IAD, 0, 0 },
        { "net-rndis", MODEL_NET_RNDIS, 0, 0, 0 },
        { "net-rndis-alt1", MODEL_NET_RNDIS, MODEL_NET_DATA_ALT1 | MODEL_NET_CALL_MGMT, 0, 0 },
        { "net-rndis-left", MODEL_NET_RNDIS, 0, 0x0430, 0xa4a2 }
    };
    static const uint8_t frame[60] = {
        0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x02, 0, 0, 0, 0, 0x02, 0x08, 0x06
    };
    bool ok = true;
    for (size_t i = 0; i < sizeof(adapters) / sizeof(adapters[0]); i++) {
        model_net_init(&net, adapters[i].kind, adapters[i].layout, TENDRIL_SPEED_HIGH);
        if (adapters[i].vendor != 0) {
            net.vendor = adapters[i].vendor;
            net.product = adapters[i].product;
            model_net_build(&net);
        }
        model_net_link(&net, true, 0);
        model_net_speed(&net, 100000000, 100000000, 10);
        model_net_link(&net, false, 1500);
        net.rx_batch = 2;
        model_net_receive(&net, frame, sizeof(frame), 0);
        model_net_receive(&net, frame, sizeof(frame), 0);
        model_net_receive(&net, frame, sizeof(frame), 300);
        ok &= record(dir, adapters[i].name, &net.device, net_script, sizeof(net_script));
    }
    // Each malformed framing the models make, a frame to a transfer.
    static const struct {
        const char *name;
        int kind;
        uint32_t layout;
        int first;
        int last;
    } bad[] = {
        {
            "net-ncm-bad", MODEL_NET_NCM, 0, MODEL_NET_BAD_NTH_SIGNATURE,
            MODEL_NET_BAD_DATAGRAM_OVERLAP
        },
        {
            "net-ncm-bad-more", MODEL_NET_NCM, 0, MODEL_NET_BAD_NDP_INDEX_PAST,
            MODEL_NET_BAD_DATAGRAM_PAST
        },
        {
            "net-rndis-bad", MODEL_NET_RNDIS, 0, MODEL_NET_BAD_TYPE,
            MODEL_NET_BAD_DATA_LENGTH
        },
        {
            "net-ecm-bad-crc", MODEL_NET_ECM, MODEL_NET_CRC32, MODEL_NET_BAD_CRC,
            MODEL_NET_BAD_CRC
        }
    };
    for (size_t i = 0; i < sizeof(bad) / sizeof(bad[0]); i++) {
        model_net_init(&net, bad[i].kind, bad[i].layout, TENDRIL_SPEED_HIGH);
        model_net_link(&net, true, 0);
        for (size_t b = (size_t)bad[i].first; b <= (size_t)bad[i].last; b++) {
            net.rx_bad = (int)b;
            model_net_receive(&net, frame, sizeof(frame), 20);
        }
        ok &= record(dir, bad[i].name, &net.device, net_script, sizeof(net_script));
    }
    // An RNDIS device that loses its filters, which a keepalive finds, and the
    // reset after it sets again.
    model_net_init(&net, MODEL_NET_RNDIS, 0, TENDRIL_SPEED_HIGH);
    model_net_lose_state(&net, 1000);
    ok &= record(dir, "net-rndis-lost", &net.device, net_script, sizeof(net_script));
    return ok;
}

static bool serial_seeds(const char *dir) {
    static struct model_serial serial;
    static const struct {
        const char *name;
        int chip;
        int speed;
    } chips[] = {
        { "serial-acm", MODEL_SERIAL_ACM, TENDRIL_SPEED_FULL },
        { "serial-ft232a", MODEL_SERIAL_FT232A, TENDRIL_SPEED_FULL },
        { "serial-ft232b", MODEL_SERIAL_FT232B, TENDRIL_SPEED_FULL },
        { "serial-ft2232d", MODEL_SERIAL_FT2232D, TENDRIL_SPEED_FULL },
        { "serial-ft232r", MODEL_SERIAL_FT232R, TENDRIL_SPEED_FULL },
        { "serial-ft2232h", MODEL_SERIAL_FT2232H, TENDRIL_SPEED_HIGH },
        { "serial-ft4232h", MODEL_SERIAL_FT4232H, TENDRIL_SPEED_HIGH },
        { "serial-ft232h", MODEL_SERIAL_FT232H, TENDRIL_SPEED_HIGH },
        { "serial-ft230x", MODEL_SERIAL_FT230X, TENDRIL_SPEED_FULL },
        { "serial-ft4232ha", MODEL_SERIAL_FT4232HA, TENDRIL_SPEED_HIGH },
        { "serial-ft2233hp", MODEL_SERIAL_FT2233HP, TENDRIL_SPEED_HIGH },
        { "serial-ft4233hp", MODEL_SERIAL_FT4233HP, TENDRIL_SPEED_HIGH },
        { "serial-ft2232hp", MODEL_SERIAL_FT2232HP, TENDRIL_SPEED_HIGH },
        { "serial-ft4232hp", MODEL_SERIAL_FT4232HP, TENDRIL_SPEED_HIGH },
        { "serial-ft233hp", MODEL_SERIAL_FT233HP, TENDRIL_SPEED_HIGH },
        { "serial-ft232hp", MODEL_SERIAL_FT232HP, TENDRIL_SPEED_HIGH },
        { "serial-pl2303", MODEL_SERIAL_PL2303, TENDRIL_SPEED_FULL },
        { "serial-pl2303hx", MODEL_SERIAL_PL2303_HX, TENDRIL_SPEED_FULL },
        { "serial-pl2303hxd", MODEL_SERIAL_PL2303_HXD, TENDRIL_SPEED_FULL },
        { "serial-pl2303ta", MODEL_SERIAL_PL2303_TA, TENDRIL_SPEED_FULL },
        { "serial-pl2303tb", MODEL_SERIAL_PL2303_TB, TENDRIL_SPEED_FULL },
        { "serial-pl2303hxn", MODEL_SERIAL_PL2303_HXN, TENDRIL_SPEED_FULL },
        { "serial-ch340", MODEL_SERIAL_CH340, TENDRIL_SPEED_FULL },
        { "serial-ch341", MODEL_SERIAL_CH341, TENDRIL_SPEED_FULL },
        { "serial-ch343", MODEL_SERIAL_CH343, TENDRIL_SPEED_FULL },
        { "serial-cp2102", MODEL_SERIAL_CP2102, TENDRIL_SPEED_FULL },
        { "serial-cp2105", MODEL_SERIAL_CP2105, TENDRIL_SPEED_FULL },
        { "serial-cp2108", MODEL_SERIAL_CP2108, TENDRIL_SPEED_FULL }
    };
    bool ok = true;
    for (size_t i = 0; i < sizeof(chips) / sizeof(chips[0]); i++) {
        model_serial_init(&serial, chips[i].chip, 0, chips[i].speed);
        model_serial_receive(&serial, 0, "hello, world", 12);
        model_serial_status(&serial, 0, TENDRIL_SERIAL_DCD | TENDRIL_SERIAL_DSR);
        model_serial_receive(&serial, 0, "and again", 9);
        model_serial_status(&serial, 0, TENDRIL_SERIAL_CTS | TENDRIL_SERIAL_RI);
        ok &= record(dir, chips[i].name, &serial.device, serial_script, sizeof(serial_script));
    }
    // A JTAG board whose first port the driver leaves alone: TI's XDS100v2.
    model_serial_init(&serial, MODEL_SERIAL_FT2232H, 0, TENDRIL_SPEED_HIGH);
    model_serial_set_ids(&serial, 0x0403, 0xa6d0, 0x0700);
    ok &= record(dir, "serial-xds100v2", &serial.device, serial_script, sizeof(serial_script));
    return ok;
}

bool comm_script_seeds(const char *dir) {
    bool ok = net_seeds(dir);
    ok &= serial_seeds(dir);
    return ok;
}
