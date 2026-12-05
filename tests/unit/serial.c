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

// The serial class driver over the serial model: CDC ACM, FTDI, PL2303, CH34x,
// and CP210x adapters, the requests each chip is sent, receiving and writing,
// faults, unplugging, controller failure, and suspending.

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <tendril/serial.h>
#include <tendril/spec.h>
#include <tendril/tendril.h>
#include <host/check.h>
#include <host/exercise.h>
#include <host/fake_hc.h>
#include <host/glue.h>
#include <host/model.h>
#include <host/model_serial.h>
#include <host/model_stream.h>

#define ANY MODEL_SERIAL_ANY
#define NOT_SENT ((uint32_t)0xffffffff)
#define NEVER (-1)
#define PORTS 4
#define RX_ROOM 8192
#define OPS 64

#define P_NONE TENDRIL_SERIAL_PARITY_NONE
#define P_ODD TENDRIL_SERIAL_PARITY_ODD
#define P_EVEN TENDRIL_SERIAL_PARITY_EVEN
#define P_MARK TENDRIL_SERIAL_PARITY_MARK
#define P_SPACE TENDRIL_SERIAL_PARITY_SPACE
#define S_1 TENDRIL_SERIAL_STOP_1
#define S_15 TENDRIL_SERIAL_STOP_1_5
#define S_2 TENDRIL_SERIAL_STOP_2

#define FS TENDRIL_SPEED_FULL
#define HS TENDRIL_SPEED_HIGH

#define DCD TENDRIL_SERIAL_DCD
#define DSR TENDRIL_SERIAL_DSR
#define BRK TENDRIL_SERIAL_BREAK
#define RI TENDRIL_SERIAL_RI
#define FRAMING TENDRIL_SERIAL_FRAMING_ERROR
#define PARITY TENDRIL_SERIAL_PARITY_ERROR
#define OVERRUN TENDRIL_SERIAL_OVERRUN
#define CTS TENDRIL_SERIAL_CTS

#define F_ONE MODEL_SERIAL_ONE_INTERFACE
#define F_NO_CM MODEL_SERIAL_NO_CM
#define F_SHORT_CM MODEL_SERIAL_SHORT_CM
#define F_BAD_CM MODEL_SERIAL_BAD_CM
#define F_NO_UNION MODEL_SERIAL_NO_UNION
#define F_NO_LINE MODEL_SERIAL_NO_LINE
#define F_NO_BREAK MODEL_SERIAL_NO_BREAK
#define F_COMM MODEL_SERIAL_COMM_FEATURE
#define F_CM_DATA MODEL_SERIAL_CM_OVER_DATA
#define F_ALT MODEL_SERIAL_DATA_ALT
#define F_DATA_FIRST MODEL_SERIAL_DATA_FIRST
#define F_BEFORE MODEL_SERIAL_EXTRA_BEFORE
#define F_AFTER MODEL_SERIAL_EXTRA_AFTER
#define F_NOTIFY_8 MODEL_SERIAL_NOTIFY_8
#define F_NO_NOTIFY MODEL_SERIAL_NO_NOTIFY
#define F_NO_OUT MODEL_SERIAL_NO_OUT
#define F_SPLIT MODEL_SERIAL_SPLIT
#define F_RUNT MODEL_SERIAL_RUNT
#define F_NO_ACM_DESC MODEL_SERIAL_NO_ACM_DESC
#define F_SHARED MODEL_SERIAL_SHARED_DATA
#define F_ALT_NO_OUT MODEL_SERIAL_ALT_NO_OUT
#define F_HIGH MODEL_SERIAL_HIGH_NUMBERS

struct port_seen {
    struct tendril_serial *port;
    bool detached;
    uint8_t rx[RX_ROOM];
    size_t rx_len;
    size_t receives;
    // Receiving pauses once this much has come, 0 for never.
    size_t pause_at;
    size_t statuses;
    uint32_t status;
    uint32_t events;
    // Operations and writes not yet done, and those left at detach.
    size_t outstanding;
    size_t outstanding_at_detach;
};

struct seen {
    struct port_seen ports[PORTS];
    size_t attaches;
    size_t detaches;
};

static struct seen seen;
static struct model_serial sm;
// Set during calls into the driver, which report nothing until polled.
static bool in_call;
static size_t inside;
static size_t done_count;

// What the receive and status callbacks do besides recording, as an embedder's
// may: set the lines, receive again, or suspend the device, once.
#define POKE_NONE 0
#define POKE_LINES 1
#define POKE_RECEIVE 2
#define POKE_SUSPEND 3

static int poke;

static void poke_port(struct tendril_serial *port) {
    switch (poke) {
        case POKE_LINES: {
            (void)tendril_serial_set_lines(port, true, false, NULL, NULL);
            break;
        }
        case POKE_RECEIVE: {
            tendril_serial_set_receive(port, true);
            break;
        }
        case POKE_SUSPEND: {
            poke = POKE_NONE;
            (void)tendril_device_suspend(tendril_serial_device(port), false, NULL, NULL);
            break;
        }
        default: {
            break;
        }
    }
}

static void on_attach(struct tendril_serial *port) {
    if (seen.attaches < PORTS) {
        struct port_seen *ps = &seen.ports[seen.attaches];
        ps->port = port;
        tendril_serial_set_user(port, ps);
    }
    seen.attaches++;
}

static void on_detach(struct tendril_serial *port) {
    struct port_seen *ps = tendril_serial_user(port);
    if (ps != NULL) {
        ps->detached = true;
        ps->outstanding_at_detach = ps->outstanding;
        ps->port = NULL;
    }
    seen.detaches++;
}

static void on_receive(struct tendril_serial *port, const uint8_t *data, size_t len) {
    struct port_seen *ps = tendril_serial_user(port);
    if (ps == NULL) {
        return;
    }
    size_t n = len < RX_ROOM - ps->rx_len ? len : RX_ROOM - ps->rx_len;
    memcpy(ps->rx + ps->rx_len, data, n);
    ps->rx_len += n;
    ps->receives++;
    if (ps->pause_at != 0 && ps->rx_len >= ps->pause_at) {
        ps->pause_at = 0;
        tendril_serial_set_receive(port, false);
    }
    poke_port(port);
}

static void on_status(struct tendril_serial *port, uint32_t status) {
    struct port_seen *ps = tendril_serial_user(port);
    if (ps == NULL) {
        return;
    }
    ps->status = status;
    ps->events |= status;
    ps->statuses++;
    poke_port(port);
}

static const struct tendril_serial_callbacks callbacks = {
    .attach = on_attach,
    .detach = on_detach,
    .receive = on_receive,
    .status = on_status
};

// Operations

struct op {
    struct port_seen *ps;
    bool done;
    int status;
    size_t calls;
    size_t order;
};

// Operations outlive the calls that start them, as one may finish after a test
// gave up waiting for it.
static struct op ops[OPS];
static size_t next_op;

static void op_done(void *ctx, int status) {
    struct op *op = ctx;
    op->done = true;
    op->status = status;
    op->calls++;
    op->order = ++done_count;
    if (in_call) {
        inside++;
    }
    if (op->ps != NULL && op->ps->outstanding != 0) {
        op->ps->outstanding--;
    }
}

// A fresh operation for `ps`, starting a call into the driver.
static struct op *op_begin(struct port_seen *ps) {
    struct op *op = &ops[next_op++ % OPS];
    memset(op, 0, sizeof(struct op));
    op->ps = ps;
    in_call = true;
    return op;
}

// Ends the call, counting the operation where the driver took it.
static int issued(struct port_seen *ps, int st) {
    in_call = false;
    if (st == TENDRIL_OK && ps != NULL) {
        ps->outstanding++;
    }
    return st;
}

static int async_configure(
    struct port_seen *ps,
    struct op **out,
    uint32_t baud,
    uint8_t data_bits,
    uint8_t parity,
    uint8_t stop_bits,
    bool rtscts
) {
    struct tendril_serial_config c = { baud, data_bits, parity, stop_bits, rtscts };
    struct op *op = op_begin(ps);
    *out = op;
    return issued(ps, tendril_serial_configure(ps->port, &c, op_done, op));
}

static int async_lines(struct port_seen *ps, struct op **out, bool dtr, bool rts) {
    struct op *op = op_begin(ps);
    *out = op;
    return issued(ps, tendril_serial_set_lines(ps->port, dtr, rts, op_done, op));
}

static int async_break(struct port_seen *ps, struct op **out, bool on) {
    struct op *op = op_begin(ps);
    *out = op;
    return issued(ps, tendril_serial_set_break(ps->port, on, op_done, op));
}

static int async_write(struct port_seen *ps, struct op **out, const void *data, size_t len) {
    struct op *op = op_begin(ps);
    *out = op;
    return issued(ps, tendril_serial_write(ps->port, data, len, op_done, op));
}

static bool op_finished(void *ctx) {
    const struct op *op = ctx;
    return op->done;
}

// What the driver answers calls made from an operation's callback once the
// port has gone, before it is detached.
static int after_gone[4];

static void op_done_then_call(void *ctx, int status) {
    struct op *op = ctx;
    op_done(ctx, status);
    struct tendril_serial *port = op->ps != NULL ? op->ps->port : NULL;
    if (status != TENDRIL_ERR_NO_DEVICE || port == NULL) {
        return;
    }
    struct tendril_serial_config c = { 9600, 8, P_NONE, S_1, false };
    after_gone[0] = tendril_serial_configure(port, &c, NULL, NULL);
    after_gone[1] = tendril_serial_set_lines(port, true, true, NULL, NULL);
    after_gone[2] = tendril_serial_set_break(port, true, NULL, NULL);
    after_gone[3] = tendril_serial_write(port, "x", 1, NULL, NULL);
    tendril_serial_set_receive(port, true);
}

// The operation's status once it is done, or NEVER.
static int finish(struct tendril_hc *hc, struct op *op) {
    if (!fake_hc_run_until(hc, op_finished, op, 20000)) {
        return NEVER;
    }
    return op->status;
}

static int configure(
    struct tendril_hc *hc,
    struct port_seen *ps,
    uint32_t baud,
    uint8_t data_bits,
    uint8_t parity,
    uint8_t stop_bits,
    bool rtscts
) {
    struct op *op;
    int st = async_configure(ps, &op, baud, data_bits, parity, stop_bits, rtscts);
    if (st != TENDRIL_OK) {
        return st;
    }
    return finish(hc, op);
}

static int set_lines(struct tendril_hc *hc, struct port_seen *ps, bool dtr, bool rts) {
    struct op *op;
    int st = async_lines(ps, &op, dtr, rts);
    if (st != TENDRIL_OK) {
        return st;
    }
    return finish(hc, op);
}

static int set_break(struct tendril_hc *hc, struct port_seen *ps, bool on) {
    struct op *op;
    int st = async_break(ps, &op, on);
    if (st != TENDRIL_OK) {
        return st;
    }
    return finish(hc, op);
}

static int write_data(struct tendril_hc *hc, struct port_seen *ps, const void *data, size_t len) {
    struct op *op;
    int st = async_write(ps, &op, data, len);
    if (st != TENDRIL_OK) {
        return st;
    }
    return finish(hc, op);
}

// Starting and stopping

static struct tendril_hc *start_with(const struct tendril_serial_callbacks *cb) {
    memset(&seen, 0, sizeof(struct seen));
    in_call = false;
    inside = 0;
    poke = POKE_NONE;
    tendril_serial_register(cb);
    struct tendril_hc *hc = fake_hc_add(1);
    fake_hc_plug(hc, 1, &sm.device);
    CHECK(fake_hc_settle(hc, 20000));
    return hc;
}

static struct tendril_hc *start(void) {
    return start_with(&callbacks);
}

static void stop(struct tendril_hc *hc) {
    fake_hc_remove(hc);
    CHECK(seen.detaches == seen.attaches);
    CHECK(inside == 0);
    for (size_t i = 0; i < PORTS; i++) {
        CHECK(seen.ports[i].outstanding_at_detach == 0);
    }
}

static void unplug(struct tendril_hc *hc) {
    fake_hc_plug(hc, 1, NULL);
    fake_hc_run(hc, 500);
}

static bool model_holding(void *ctx) {
    const struct model_serial *serial = ctx;
    return serial->held;
}

// A fault has been hit `hits_wanted` times.
static size_t hits_wanted;

static bool hits_reached(void *ctx) {
    const struct model_serial_fault *f = ctx;
    return f->hits >= hits_wanted;
}

// The port carrying interface `interface`'s data.
static struct port_seen *port_on(uint8_t interface) {
    for (size_t i = 0; i < PORTS; i++) {
        struct port_seen *ps = &seen.ports[i];
        if (ps->port != NULL && tendril_serial_interface(ps->port) == interface) {
            return ps;
        }
    }
    return NULL;
}

// Checks of what the model saw

#define CHECK_MODEL() check_model(__LINE__)

static void check_model(int line) {
    char what[200];
    const char *first = sm.error != NULL ? sm.error : "none";
    snprintf(
        what, sizeof(what), "the model took every request (%zu errors, the first: %s)",
        sm.errors, first
    );
    check_true(sm.errors == 0, what, __FILE__, line);
}

struct want {
    uint8_t type;
    uint8_t request;
    uint16_t value;
    uint16_t index;
};

// The requests logged from `from` on, those whose wIndex's low byte is `low`
// alone where it is not ANY, start with `wants`.
static bool expect_log(
    size_t from,
    uint32_t low,
    const struct want *wants,
    size_t count,
    int line
) {
    char what[200];
    size_t at = from;
    for (size_t i = 0; i < count; i++) {
        const struct want *w = &wants[i];
        while (at < sm.log_count && low != ANY && (sm.log[at].setup.index & 0xff) != low) {
            at++;
        }
        if (at >= sm.log_count) {
            snprintf(
                what, sizeof(what), "request %zu, %02x %02x %04x %04x, was sent",
                i, w->type, w->request, w->value, w->index
            );
            return check_true(false, what, __FILE__, line);
        }
        const struct model_setup *s = &sm.log[at].setup;
        snprintf(
            what, sizeof(what), "request %zu is %02x %02x %04x %04x, not %02x %02x %04x %04x",
            i, w->type, w->request, w->value, w->index, s->request_type, s->request, s->value,
            s->index
        );
        bool ok = s->request_type == w->type && s->request == w->request && s->value == w->value
               && s->index == w->index;
        if (!check_true(ok, what, __FILE__, line)) {
            return false;
        }
        at++;
    }
    return true;
}

#define EXPECT_LOG(from, low, wants) \
    expect_log(from, low, wants, sizeof(wants) / sizeof((wants)[0]), __LINE__)

static const struct model_serial_request *last_request(uint8_t request) {
    const struct model_serial_request *found = NULL;
    for (size_t i = 0; i < sm.log_count; i++) {
        if (sm.log[i].setup.request == request) {
            found = &sm.log[i];
        }
    }
    return found;
}

static void expect_request(uint8_t request, uint16_t value, uint16_t index, int line) {
    char what[160];
    const struct model_serial_request *r = last_request(request);
    if (r == NULL) {
        snprintf(what, sizeof(what), "request %02x was sent", request);
        check_true(false, what, __FILE__, line);
        return;
    }
    snprintf(
        what, sizeof(what), "request %02x is %04x %04x, not %04x %04x",
        request, value, index, r->setup.value, r->setup.index
    );
    check_true(r->setup.value == value && r->setup.index == index, what, __FILE__, line);
}

#define EXPECT_REQUEST(request, value, index) expect_request(request, value, index, __LINE__)

static void expect_data(uint8_t request, const char *bytes, size_t n, int line) {
    char what[160];
    const struct model_serial_request *r = last_request(request);
    snprintf(what, sizeof(what), "request %02x carried the data expected", request);
    check_true(r != NULL && r->size == n && memcmp(r->data, bytes, n) == 0, what, __FILE__, line);
}

#define EXPECT_DATA(request, bytes) expect_data(request, bytes, sizeof(bytes) - 1, __LINE__)

// Drops the CP210x modem status polls from the log.
static void drop_polls(void) {
    size_t n = 0;
    for (size_t i = 0; i < sm.log_count; i++) {
        if (sm.log[i].setup.request != 0x08) {
            sm.log[n++] = sm.log[i];
        }
    }
    sm.log_count = n;
}

static uint32_t get32(const uint8_t *p) {
    return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

// The rate the last line change sent, in its chip's form.
static uint32_t sent_rate(void) {
    const struct model_serial_request *r = NULL;
    switch (sm.kind) {
        case TENDRIL_SERIAL_FTDI: {
            r = last_request(0x03);
            if (r == NULL) {
                return NOT_SENT;
            }
            return (uint32_t)r->setup.index << 16 | r->setup.value;
        }
        case TENDRIL_SERIAL_CH34X: {
            if (sm.chip == MODEL_SERIAL_CH343) {
                r = last_request(0xa1);
                return r != NULL ? r->setup.index : NOT_SENT;
            }
            for (size_t i = 0; i < sm.log_count; i++) {
                if (sm.log[i].setup.request == 0x9a && sm.log[i].setup.value == 0x1312) {
                    r = &sm.log[i];
                }
            }
            return r != NULL ? r->setup.index : NOT_SENT;
        }
        case TENDRIL_SERIAL_CP210X: {
            r = last_request(0x1e);
            break;
        }
        default: {
            r = last_request(0x20);
            break;
        }
    }
    if (r == NULL || r->size < 4) {
        return NOT_SENT;
    }
    return get32(r->data);
}

struct rate {
    uint32_t baud;
    int status;
    uint32_t sent;
    uint32_t actual;
};

// Sets each rate, 8N1, checking what the chip was sent and the rate it runs
// at, or that it was refused before anything was sent.
static void check_rates(
    struct tendril_hc *hc,
    struct port_seen *ps,
    size_t port,
    const struct rate *rates,
    size_t count,
    int line
) {
    char what[200];
    for (size_t i = 0; i < count; i++) {
        const struct rate *r = &rates[i];
        model_serial_clear_log(&sm);
        int st = configure(hc, ps, r->baud, 8, P_NONE, S_1, false);
        if (sm.kind == TENDRIL_SERIAL_CP210X) {
            drop_polls();
        }
        uint32_t sent = sent_rate();
        uint32_t actual = sm.ports[port].line.baud;
        bool ok = st == r->status;
        if (st == TENDRIL_OK) {
            ok = ok && sent == r->sent && actual == r->actual;
        } else {
            ok = ok && sm.log_count == 0;
        }
        snprintf(
            what, sizeof(what), "%u baud: %d, %08x sent, %u run, not %d, %08x, %u",
            (unsigned int)r->baud, st, (unsigned int)sent, (unsigned int)actual, r->status,
            (unsigned int)r->sent, (unsigned int)r->actual
        );
        check_true(ok, what, __FILE__, line);
    }
}

#define CHECK_RATES(hc, ps, port, rates) \
    check_rates(hc, ps, port, rates, sizeof(rates) / sizeof((rates)[0]), __LINE__)

static void fill_pattern(uint8_t *buf, size_t len, size_t seed) {
    for (size_t i = 0; i < len; i++) {
        buf[i] = (uint8_t)((i * 7 + seed) ^ (i >> 8));
    }
}

static bool line_is(
    size_t port,
    uint32_t baud,
    uint8_t data_bits,
    uint8_t parity,
    uint8_t stop_bits,
    bool rtscts
) {
    const struct model_serial_line *l = &sm.ports[port].line;
    return l->baud == baud && l->data_bits == data_bits && l->parity == parity
        && l->stop_bits == stop_bits && l->rtscts == rtscts;
}

// CDC ACM

static void acm_attach(void) {
    model_serial_init(&sm, MODEL_SERIAL_ACM, 0, FS);
    struct tendril_hc *hc = start();
    struct port_seen *ps = &seen.ports[0];
    CHECK(seen.attaches == 1);
    if (!CHECK(ps->port != NULL)) {
        goto out;
    }
    CHECK(tendril_serial_kind(ps->port) == TENDRIL_SERIAL_ACM);
    CHECK(tendril_serial_interface(ps->port) == 1);
    CHECK(tendril_serial_status(ps->port) == 0);
    CHECK(tendril_serial_device(ps->port) == tendril_hc_port_device(hc, 1));
    CHECK(tendril_serial_user(ps->port) == ps);
    static const struct want setup[] = {
        { 0x21, 0x20, 0x0000, 0x0000 },
        { 0x21, 0x22, 0x0003, 0x0000 }
    };
    EXPECT_LOG(0, ANY, setup);
    CHECK(sm.log_count == 2);
    EXPECT_DATA(0x20, "\x00\xc2\x01\x00\x00\x00\x08");
    CHECK(line_is(0, 115200, 8, P_NONE, S_1, false));
    CHECK(sm.ports[0].dtr && sm.ports[0].rts && !sm.ports[0].brk);
    CHECK_MODEL();
out:
    stop(hc);
}

struct layout {
    uint32_t flags;
    bool attached;
    uint8_t data;
    bool comm_feature;
};

static void acm_layouts(void) {
    static const struct layout layouts[] = {
        { 0, true, 1, false },
        { F_ONE, true, 0, false },
        { F_NO_CM, true, 1, false },
        { F_NO_CM | F_COMM, true, 1, true },
        { F_SHORT_CM | F_COMM, true, 1, true },
        { F_CM_DATA | F_COMM, true, 1, true },
        { F_COMM, true, 1, false },
        { F_CM_DATA, true, 1, false },
        { F_NO_CM | F_NO_UNION, true, 1, false },
        { F_DATA_FIRST, true, 0, false },
        { F_DATA_FIRST | F_NO_CM | F_NO_UNION, true, 0, false },
        { F_BEFORE | F_NO_CM | F_NO_UNION, true, 2, false },
        { F_DATA_FIRST | F_AFTER | F_NO_CM | F_NO_UNION, true, 0, false },
        { F_AFTER, true, 1, false },
        { F_BEFORE, true, 2, false },
        { F_ONE | F_NO_CM | F_NO_UNION, false, 0, false },
        { F_BAD_CM, false, 0, false },
        { F_ALT, true, 1, false },
        { F_NO_NOTIFY, true, 1, false },
        { F_NOTIFY_8, true, 1, false },
        { F_NO_OUT, false, 0, false },
        { F_ALT | F_NO_OUT, false, 0, false },
        { F_ALT | F_ALT_NO_OUT, false, 0, false },
        { F_RUNT, true, 1, false },
        { F_NO_ACM_DESC, true, 1, false },
        { F_SHARED, true, 1, false }
    };
    char what[120];
    for (size_t i = 0; i < sizeof(layouts) / sizeof(struct layout); i++) {
        const struct layout *l = &layouts[i];
        model_serial_init(&sm, MODEL_SERIAL_ACM, l->flags, FS);
        struct tendril_hc *hc = start();
        struct port_seen *ps = &seen.ports[0];
        snprintf(what, sizeof(what), "layout %zu (%#x) attached as expected", i, l->flags);
        check_true(seen.attaches == (l->attached ? 1 : 0), what, __FILE__, __LINE__);
        if (ps->port != NULL) {
            snprintf(what, sizeof(what), "layout %zu has its data on interface %u", i, l->data);
            check_true(tendril_serial_interface(ps->port) == l->data, what, __FILE__, __LINE__);
            static const uint8_t text[] = "data";
            CHECK(write_data(hc, ps, text, 4) == TENDRIL_OK);
            CHECK(sm.ports[0].tx_count == 4 && memcmp(sm.ports[0].tx, text, 4) == 0);
            model_serial_receive(&sm, 0, "back", 4);
            fake_hc_run(hc, 50);
            CHECK(ps->rx_len == 4 && memcmp(ps->rx, "back", 4) == 0);
        }
        size_t comm = l->comm_feature ? 1 : 0;
        snprintf(what, sizeof(what), "layout %zu sent SET_COMM_FEATURE %zu times", i, comm);
        check_true(model_serial_count(&sm, 0x02) == comm, what, __FILE__, __LINE__);
        if (l->comm_feature) {
            CHECK(sm.comm_feature == 0x0002);
        }
        if ((l->flags & F_ALT) != 0 && l->attached) {
            CHECK(sm.device.alts[1] == 1);
        }
        if ((l->flags & (F_NO_OUT | F_ALT_NO_OUT)) != 0) {
            CHECK(glue_logged("no data endpoints"));
        }
        CHECK_MODEL();
        stop(hc);
    }
}

struct match {
    uint16_t vendor;
    uint16_t product;
    uint8_t class_code;
    uint8_t subclass;
    uint8_t protocol;
    bool attached;
};

static void acm_matching(void) {
    static const struct match matches[] = {
        { 0x1209, 0x000a, TENDRIL_CLASS_CDC, 2, 0, true },
        { 0x1209, 0x000a, TENDRIL_CLASS_CDC, 2, 1, true },
        { 0x1209, 0x000a, TENDRIL_CLASS_CDC, 2, 2, true },
        { 0x1209, 0x000a, TENDRIL_CLASS_CDC, 2, 6, true },
        { 0x1209, 0x000a, TENDRIL_CLASS_CDC, 2, 7, false },
        { 0x1209, 0x000a, TENDRIL_CLASS_CDC, 2, 0xff, false },
        { 0x1209, 0x000a, TENDRIL_CLASS_CDC, 3, 1, false },
        { 0x1209, 0x000a, TENDRIL_CLASS_VENDOR, 2, 1, false },
        { 0x12d1, 0x1001, TENDRIL_CLASS_VENDOR, 2, 1, true },
        { 0x12d1, 0x1001, TENDRIL_CLASS_VENDOR, 2, 0x12, true },
        { 0x12d1, 0x1001, TENDRIL_CLASS_VENDOR, 0x0f, 0xff, true },
        { 0x12d1, 0x1001, TENDRIL_CLASS_VENDOR, 2, 3, false },
        { 0x0482, 0x0203, TENDRIL_CLASS_VENDOR, 0, 0, true },
        { 0x0482, 0x0204, TENDRIL_CLASS_VENDOR, 0, 0, false },
        { 0x1199, 0x0218, TENDRIL_CLASS_VENDOR, 0, 0, true }
    };
    char what[120];
    for (size_t i = 0; i < sizeof(matches) / sizeof(struct match); i++) {
        const struct match *m = &matches[i];
        model_serial_init(&sm, MODEL_SERIAL_ACM, 0, FS);
        model_serial_set_ids(&sm, m->vendor, m->product, 0x0100);
        model_serial_set_class(&sm, m->class_code, m->subclass, m->protocol);
        struct tendril_hc *hc = start();
        snprintf(
            what, sizeof(what), "%04x:%04x %02x/%02x/%02x %s",
            m->vendor, m->product, m->class_code, m->subclass, m->protocol,
            m->attached ? "taken" : "left"
        );
        check_true(seen.attaches == (m->attached ? 1 : 0), what, __FILE__, __LINE__);
        CHECK_MODEL();
        stop(hc);
    }
}

struct quirk_case {
    uint16_t vendor;
    uint16_t product;
    uint16_t bcd;
    uint32_t flags;
    bool attached;
    size_t comm_feature;
};

static const struct tendril_quirk added_rows[] = {
    {
        0x1235, 0x0000, 0x0000, 0xffff,
        TENDRIL_SERIAL_QUIRK_ASSUME_CM_OVER_DATA | TENDRIL_QUIRK_EVERY_PRODUCT
    },
    {
        0x1236, 0x0001, 0x0000, 0xffff, TENDRIL_SERIAL_QUIRK_IGNORE_CDC_CM
    }
};

static struct tendril_quirk_list added_list = { added_rows, 2, NULL };

static void acm_quirks(void) {
    static const struct quirk_case devices[] = {
        // SANYO SCP4900, bcdDevice 0 alone
        { 0x0474, 0x0701, 0x0000, F_CM_DATA | F_COMM, true, 0 },
        { 0x0474, 0x0701, 0x0001, F_CM_DATA | F_COMM, true, 1 },
        // METRICOM RICOCHET_GS
        { 0x0870, 0x0001, 0x0100, F_CM_DATA | F_COMM, true, 0 },
        // BALTECH SMARTCARDREADER, whose Call Management descriptor is ignored
        { 0x13ad, 0xf019, 0x0000, F_BAD_CM, true, 0 },
        { 0x13ad, 0xf018, 0x0000, F_BAD_CM, false, 0 },
        // The rows added
        { 0x1235, 0x4321, 0x0100, F_CM_DATA | F_COMM, true, 0 },
        { 0x1236, 0x0001, 0x0100, F_BAD_CM, true, 0 },
        { 0x1236, 0x0002, 0x0100, F_BAD_CM, false, 0 }
    };
    char what[120];
    CHECK(tendril_quirks_add(TENDRIL_QUIRKS_SERIAL, &added_list) == TENDRIL_OK);
    CHECK(tendril_quirks_add(TENDRIL_QUIRKS_SERIAL, &added_list) == TENDRIL_OK);
    CHECK(tendril_quirks_add(TENDRIL_QUIRKS_HID, &added_list) == TENDRIL_ERR_INVALID);
    for (size_t i = 0; i < sizeof(devices) / sizeof(struct quirk_case); i++) {
        const struct quirk_case *q = &devices[i];
        model_serial_init(&sm, MODEL_SERIAL_ACM, q->flags, FS);
        model_serial_set_ids(&sm, q->vendor, q->product, q->bcd);
        struct tendril_hc *hc = start();
        snprintf(
            what, sizeof(what), "%04x:%04x %04x attached as expected, with %zu SET_COMM_FEATURE",
            q->vendor, q->product, q->bcd, q->comm_feature
        );
        bool ok = seen.attaches == (q->attached ? 1 : 0)
               && model_serial_count(&sm, 0x02) == q->comm_feature;
        check_true(ok, what, __FILE__, __LINE__);
        CHECK_MODEL();
        stop(hc);
    }
}

static void acm_line(void) {
    model_serial_init(&sm, MODEL_SERIAL_ACM, 0, FS);
    struct tendril_hc *hc = start();
    struct port_seen *ps = &seen.ports[0];
    if (!CHECK(ps->port != NULL)) {
        goto out;
    }
    CHECK(configure(hc, ps, 9600, 7, P_EVEN, S_1, false) == TENDRIL_OK);
    EXPECT_DATA(0x20, "\x80\x25\x00\x00\x00\x02\x07");
    CHECK(configure(hc, ps, 31250, 5, P_MARK, S_15, false) == TENDRIL_OK);
    EXPECT_DATA(0x20, "\x12\x7a\x00\x00\x01\x03\x05");
    CHECK(configure(hc, ps, 4000000000, 6, P_SPACE, S_2, false) == TENDRIL_OK);
    EXPECT_DATA(0x20, "\x00\x28\x6b\xee\x02\x04\x06");
    CHECK(configure(hc, ps, 1, 8, P_ODD, S_1, false) == TENDRIL_OK);
    EXPECT_DATA(0x20, "\x01\x00\x00\x00\x00\x01\x08");
    CHECK(line_is(0, 1, 8, P_ODD, S_1, false));

    // Refused before anything is sent, leaving the line as it was.
    model_serial_clear_log(&sm);
    CHECK(configure(hc, ps, 9600, 8, P_NONE, S_1, true) == TENDRIL_ERR_UNSUPPORTED);
    CHECK(configure(hc, ps, 0, 8, P_NONE, S_1, false) == TENDRIL_ERR_INVALID);
    CHECK(configure(hc, ps, 9600, 4, P_NONE, S_1, false) == TENDRIL_ERR_INVALID);
    CHECK(configure(hc, ps, 9600, 9, P_NONE, S_1, false) == TENDRIL_ERR_INVALID);
    CHECK(configure(hc, ps, 9600, 8, 5, S_1, false) == TENDRIL_ERR_INVALID);
    CHECK(configure(hc, ps, 9600, 8, P_NONE, 3, false) == TENDRIL_ERR_INVALID);
    CHECK(sm.log_count == 0);
    CHECK(line_is(0, 1, 8, P_ODD, S_1, false));

    CHECK(set_lines(hc, ps, false, true) == TENDRIL_OK);
    EXPECT_REQUEST(0x22, 0x0002, 0);
    CHECK(!sm.ports[0].dtr && sm.ports[0].rts);
    CHECK(set_lines(hc, ps, true, false) == TENDRIL_OK);
    EXPECT_REQUEST(0x22, 0x0001, 0);
    CHECK(set_break(hc, ps, true) == TENDRIL_OK);
    EXPECT_REQUEST(0x23, 0xffff, 0);
    CHECK(sm.ports[0].brk);
    CHECK(set_break(hc, ps, false) == TENDRIL_OK);
    EXPECT_REQUEST(0x23, 0x0000, 0);
    CHECK(!sm.ports[0].brk);
    CHECK_MODEL();
out:
    stop(hc);
}

static void acm_no_line(void) {
    // A function without the line requests stalls them, which counts as
    // success; another error does not.
    model_serial_init(&sm, MODEL_SERIAL_ACM, F_NO_LINE | F_NO_BREAK, FS);
    struct tendril_hc *hc = start();
    struct port_seen *ps = &seen.ports[0];
    if (!CHECK(ps->port != NULL)) {
        goto out;
    }
    CHECK(sm.log_count == 2 && sm.log[0].status == TENDRIL_ERR_STALL);
    CHECK(sm.log[1].status == TENDRIL_ERR_STALL);
    CHECK(configure(hc, ps, 9600, 8, P_NONE, S_1, false) == TENDRIL_OK);
    CHECK(set_lines(hc, ps, false, false) == TENDRIL_OK);
    model_serial_clear_log(&sm);
    CHECK(set_break(hc, ps, true) == TENDRIL_ERR_UNSUPPORTED);
    CHECK(sm.log_count == 0);
    model_serial_fault_request(&sm, 0x20, TENDRIL_ERR_IO)->count = 1;
    CHECK(configure(hc, ps, 19200, 8, P_NONE, S_1, false) == TENDRIL_ERR_IO);
    CHECK(configure(hc, ps, 19200, 8, P_NONE, S_1, false) == TENDRIL_OK);
    CHECK_MODEL();
out:
    stop(hc);
}

static uint8_t *serial_state(uint8_t n[static 10], uint8_t bits) {
    static const uint8_t head[] = { 0xa1, 0x20, 0, 0, 0, 0, 2, 0 };
    memcpy(n, head, sizeof(head));
    n[8] = bits;
    n[9] = 0;
    return n;
}

static void acm_notifications(void) {
    model_serial_init(&sm, MODEL_SERIAL_ACM, 0, FS);
    struct tendril_hc *hc = start();
    struct port_seen *ps = &seen.ports[0];
    uint8_t a[10];
    uint8_t b[10];
    uint8_t p[16];
    if (!CHECK(ps->port != NULL)) {
        goto out;
    }
    model_serial_status(&sm, 0, DCD | DSR);
    fake_hc_run(hc, 50);
    CHECK(ps->statuses == 1 && ps->status == (DCD | DSR));
    CHECK(tendril_serial_status(ps->port) == (DCD | DSR));
    // Events are reported, but not kept.
    model_serial_status(&sm, 0, DCD | DSR | BRK | FRAMING);
    fake_hc_run(hc, 50);
    CHECK(ps->statuses == 2 && ps->status == (DCD | DSR | BRK | FRAMING));
    CHECK(tendril_serial_status(ps->port) == (DCD | DSR));
    // Nothing new, nothing reported.
    model_serial_status(&sm, 0, DCD | DSR);
    fake_hc_run(hc, 50);
    CHECK(ps->statuses == 2);
    model_serial_status(&sm, 0, PARITY | OVERRUN);
    fake_hc_run(hc, 50);
    CHECK(ps->statuses == 3 && ps->status == (PARITY | OVERRUN));
    CHECK(tendril_serial_status(ps->port) == 0);
    model_serial_status(&sm, 0, RI);
    fake_hc_run(hc, 50);
    CHECK(ps->statuses == 4 && ps->status == RI);

    // Two notifications, the second split over two packets.
    serial_state(a, 0x01);
    serial_state(b, 0x02);
    memcpy(p, a, 10);
    memcpy(p + 10, b, 6);
    model_serial_packet(&sm, 0, p, 16);
    model_serial_packet(&sm, 0, b + 6, 4);
    fake_hc_run(hc, 50);
    CHECK(ps->statuses == 6 && ps->status == DSR);

    // A notification of another kind, skipped.
    static const uint8_t network[] = { 0xa1, 0x00, 1, 0, 0, 0, 0, 0 };
    serial_state(a, 0x01);
    memcpy(p, network, 8);
    memcpy(p + 8, a, 8);
    model_serial_packet(&sm, 0, p, 16);
    model_serial_packet(&sm, 0, a + 8, 2);
    fake_hc_run(hc, 50);
    CHECK(ps->statuses == 7 && ps->status == DCD);

    // One too long to keep, over full packets, then over a short one.
    static const uint8_t long_head[] = { 0xa1, 0x2a, 0, 0, 0, 0, 40, 0 };
    memset(p, 0x5a, sizeof(p));
    memcpy(p, long_head, 8);
    model_serial_packet(&sm, 0, p, 16);
    memset(p, 0x20, sizeof(p));
    model_serial_packet(&sm, 0, p, 16);
    model_serial_packet(&sm, 0, p, 16);
    model_serial_packet(&sm, 0, serial_state(a, 0x08), 10);
    fake_hc_run(hc, 50);
    CHECK(ps->statuses == 8 && ps->status == RI);
    memcpy(p, long_head, 8);
    p[6] = 30;
    model_serial_packet(&sm, 0, p, 16);
    memset(p, 0x20, sizeof(p));
    model_serial_packet(&sm, 0, p, 16);
    model_serial_packet(&sm, 0, p, 6);
    model_serial_packet(&sm, 0, serial_state(a, 0x01), 10);
    fake_hc_run(hc, 50);
    CHECK(ps->statuses == 9 && ps->status == DCD);

    // SerialState without its two bytes is ignored.
    serial_state(a, 0x02);
    a[6] = 1;
    model_serial_packet(&sm, 0, a, 9);
    fake_hc_run(hc, 50);
    CHECK(ps->statuses == 9);
    model_serial_packet(&sm, 0, serial_state(a, 0x02), 10);
    fake_hc_run(hc, 50);
    CHECK(ps->statuses == 10 && ps->status == DSR);

    // A short packet ends a notification left partial.
    model_serial_packet(&sm, 0, serial_state(a, 0x01), 6);
    model_serial_packet(&sm, 0, serial_state(b, 0x03), 10);
    fake_hc_run(hc, 50);
    CHECK(ps->statuses == 11 && ps->status == (DCD | DSR));

    // An error on the interrupt endpoint is retried.
    model_serial_fault_endpoint(&sm, 0x83, TENDRIL_ERR_IO)->count = 1;
    model_serial_status(&sm, 0, RI);
    fake_hc_run(hc, 200);
    CHECK(ps->statuses == 12 && ps->status == RI);
    CHECK_MODEL();
out:
    stop(hc);
}

static void acm_small_notifications(void) {
    // SerialState over 8-byte packets.
    model_serial_init(&sm, MODEL_SERIAL_ACM, F_NOTIFY_8, FS);
    struct tendril_hc *hc = start();
    struct port_seen *ps = &seen.ports[0];
    if (!CHECK(ps->port != NULL)) {
        goto out;
    }
    model_serial_status(&sm, 0, DCD);
    fake_hc_run(hc, 50);
    CHECK(ps->statuses == 1 && ps->status == DCD);
    model_serial_status(&sm, 0, DSR | BRK);
    model_serial_status(&sm, 0, DSR);
    fake_hc_run(hc, 50);
    CHECK(ps->statuses == 2 && (ps->events & BRK) != 0);
    CHECK(tendril_serial_status(ps->port) == DSR);
    CHECK_MODEL();
out:
    stop(hc);
}

static void acm_alt_failure(void) {
    model_serial_init(&sm, MODEL_SERIAL_ACM, F_ALT, FS);
    struct model_serial_fault *f = model_serial_fault_request(
        &sm, TENDRIL_REQ_SET_INTERFACE, TENDRIL_ERR_IO
    );
    f->type = TENDRIL_RECIP_INTERFACE;
    struct tendril_hc *hc = start();
    CHECK(seen.attaches == 0 && glue_logged("no data endpoints"));
    stop(hc);
    model_serial_init(&sm, MODEL_SERIAL_ACM, F_ALT, FS);
    f = model_serial_fault_request(&sm, TENDRIL_REQ_SET_INTERFACE, MODEL_PENDING);
    f->type = TENDRIL_RECIP_INTERFACE;
    memset(&seen, 0, sizeof(struct seen));
    hc = fake_hc_add(1);
    fake_hc_plug(hc, 1, &sm.device);
    fake_hc_run(hc, 1000);
    unplug(hc);
    CHECK(seen.attaches == 0 && seen.detaches == 0);
    fake_hc_remove(hc);
}

static void acm_data_alt_high_speed(void) {
    // The data endpoints are in alternate setting 1, of 512-byte packets:
    // reads must take whole packets.
    model_serial_init(&sm, MODEL_SERIAL_ACM, F_ALT, HS);
    struct tendril_hc *hc = start();
    struct port_seen *ps = &seen.ports[0];
    static uint8_t data[1500];
    if (!CHECK(ps->port != NULL)) {
        goto out;
    }
    fill_pattern(data, sizeof(data), 3);
    model_serial_receive(&sm, 0, data, sizeof(data));
    fake_hc_run(hc, 500);
    CHECK(ps->rx_len == sizeof(data) && memcmp(ps->rx, data, sizeof(data)) == 0);
    CHECK_MODEL();
out:
    stop(hc);
}

static void acm_one_interface_alt(void) {
    // One interface for control and data, the bulk endpoints in its alternate
    // setting 1 beside the interrupt endpoint.
    model_serial_init(&sm, MODEL_SERIAL_ACM, F_ONE | F_ALT, FS);
    struct tendril_hc *hc = start();
    struct port_seen *ps = &seen.ports[0];
    if (CHECK(ps->port != NULL)) {
        model_serial_receive(&sm, 0, "one", 3);
        model_serial_status(&sm, 0, DCD);
        fake_hc_run(hc, 100);
        CHECK(ps->rx_len == 3 && ps->status == DCD);
        CHECK(write_data(hc, ps, "out", 3) == TENDRIL_OK);
    }
    CHECK_MODEL();
    stop(hc);
}

// FTDI

struct ftdi_chip {
    int chip;
    int speed;
    uint16_t value;
    uint8_t high;
    uint32_t actual;
};

static void ftdi_attach(void) {
    static const struct ftdi_chip chips[] = {
        { MODEL_SERIAL_FT232A, FS, 0x001a, 0, 115385 },
        { MODEL_SERIAL_FT232B, FS, 0x001a, 0, 115385 },
        { MODEL_SERIAL_FT2232D, FS, 0x001a, 0, 115385 },
        { MODEL_SERIAL_FT232R, FS, 0x001a, 0, 115385 },
        { MODEL_SERIAL_FT2232H, HS, 0xc068, 2, 115246 },
        { MODEL_SERIAL_FT4232H, HS, 0xc068, 2, 115246 },
        { MODEL_SERIAL_FT232H, HS, 0xc068, 2, 115246 },
        { MODEL_SERIAL_FT230X, FS, 0x001a, 0, 115385 },
        { MODEL_SERIAL_FT2233HP, HS, 0xc068, 2, 115246 },
        { MODEL_SERIAL_FT4233HP, HS, 0xc068, 2, 115246 },
        { MODEL_SERIAL_FT2232HP, HS, 0xc068, 2, 115246 },
        { MODEL_SERIAL_FT4232HP, HS, 0xc068, 2, 115246 },
        { MODEL_SERIAL_FT233HP, HS, 0xc068, 2, 115246 },
        { MODEL_SERIAL_FT232HP, HS, 0xc068, 2, 115246 },
        { MODEL_SERIAL_FT4232HA, HS, 0xc068, 2, 115246 }
    };
    for (size_t c = 0; c < sizeof(chips) / sizeof(struct ftdi_chip); c++) {
        const struct ftdi_chip *chip = &chips[c];
        model_serial_init(&sm, chip->chip, 0, chip->speed);
        struct tendril_hc *hc = start();
        CHECK(seen.attaches == sm.num_ports);
        for (size_t i = 0; i < sm.num_ports; i++) {
            uint16_t idx = sm.indexed ? (uint16_t)(i + 1) : 0;
            struct port_seen *ps = port_on((uint8_t)i);
            if (!CHECK(ps != NULL)) {
                continue;
            }
            CHECK(tendril_serial_kind(ps->port) == TENDRIL_SERIAL_FTDI);
            struct want setup[] = {
                { 0x40, 0x00, 0x0000, idx },
                { 0x40, 0x09, 0x0002, idx },
                { 0x40, 0x03, chip->value, (uint16_t)(chip->high << (sm.indexed ? 8 : 0) | idx) },
                { 0x40, 0x04, 0x0008, idx },
                { 0x40, 0x02, 0x0000, idx },
                { 0x40, 0x01, 0x0303, idx }
            };
            EXPECT_LOG(0, sm.indexed ? idx : ANY, setup);
            CHECK(line_is(i, chip->actual, 8, P_NONE, S_1, false));
            CHECK(sm.ports[i].latency == 2 && sm.ports[i].dtr && sm.ports[i].rts);
        }
        CHECK(sm.log_count == 6 * sm.num_ports);
        CHECK_MODEL();
        stop(hc);
    }
}

static void ftdi_chips(void) {
    // SIO parts are left alone.
    model_serial_init(&sm, MODEL_SERIAL_FT_SIO, 0, FS);
    struct tendril_hc *hc = start();
    CHECK(seen.attaches == 0 && sm.log_count == 0);
    CHECK(glue_logged("FTDI SIO parts are not supported"));
    stop(hc);

    // A release not known is taken for an FT232R.
    model_serial_init(&sm, MODEL_SERIAL_FT232R, 0, FS);
    model_serial_set_ids(&sm, 0x0403, 0x6001, 0x2000);
    hc = start();
    CHECK(seen.attaches == 1);
    EXPECT_REQUEST(0x03, 0x001a, 0x0000);
    CHECK_MODEL();
    stop(hc);

    // Release 2.00 is an FT232A with a serial number, and an FT232B without:
    // 29888 baud takes 3/8, which only the FT232B has.
    model_serial_init(&sm, MODEL_SERIAL_FT232A, 0, FS);
    hc = start();
    if (CHECK(seen.ports[0].port != NULL)) {
        CHECK(configure(hc, &seen.ports[0], 29888, 8, P_NONE, S_1, false) == TENDRIL_OK);
        EXPECT_REQUEST(0x03, 0x8064, 0x0000);
        CHECK(sm.ports[0].line.baud == 29925);
    }
    CHECK_MODEL();
    stop(hc);
    model_serial_init(&sm, MODEL_SERIAL_FT232B, 0, FS);
    model_serial_set_ids(&sm, 0x0403, 0x6001, 0x0200);
    sm.device_desc[16] = 0;
    hc = start();
    if (CHECK(seen.ports[0].port != NULL)) {
        CHECK(configure(hc, &seen.ports[0], 29888, 8, P_NONE, S_1, false) == TENDRIL_OK);
        EXPECT_REQUEST(0x03, 0x0064, 0x0001);
        CHECK(sm.ports[0].line.baud == 29888);
    }
    CHECK_MODEL();
    stop(hc);
}

static void ftdi_multi_port(void) {
    model_serial_init(&sm, MODEL_SERIAL_FT4232H, 0, HS);
    struct tendril_hc *hc = start();
    struct port_seen *ports[4];
    CHECK(seen.attaches == 4);
    for (size_t i = 0; i < 4; i++) {
        ports[i] = port_on((uint8_t)i);
        if (!CHECK(ports[i] != NULL)) {
            goto out;
        }
    }
    static const char *const texts[4] = { "port A", "port B", "port C", "port D" };
    for (size_t i = 0; i < 4; i++) {
        CHECK(write_data(hc, ports[i], texts[i], 6) == TENDRIL_OK);
    }
    for (size_t i = 0; i < 4; i++) {
        CHECK(sm.ports[i].tx_count == 6 && memcmp(sm.ports[i].tx, texts[i], 6) == 0);
    }
    model_serial_receive(&sm, 3, "three", 5);
    model_serial_status(&sm, 0, DCD);
    fake_hc_run(hc, 50);
    CHECK(ports[3]->rx_len == 5 && memcmp(ports[3]->rx, "three", 5) == 0);
    CHECK(ports[0]->rx_len == 0 && ports[1]->rx_len == 0 && ports[2]->rx_len == 0);
    CHECK(ports[0]->status == DCD && ports[1]->statuses == 0 && ports[3]->statuses == 0);

    model_serial_clear_log(&sm);
    CHECK(configure(hc, ports[1], 9600, 8, P_NONE, S_1, true) == TENDRIL_OK);
    static const struct want b_line[] = {
        { 0x40, 0x03, 0x04e2, 0x0202 },
        { 0x40, 0x04, 0x0008, 0x0002 },
        { 0x40, 0x02, 0x0000, 0x0102 }
    };
    EXPECT_LOG(0, ANY, b_line);
    CHECK(line_is(1, 9600, 8, P_NONE, S_1, true));
    CHECK(line_is(0, 115246, 8, P_NONE, S_1, false));
    CHECK(set_break(hc, ports[2], true) == TENDRIL_OK);
    EXPECT_REQUEST(0x04, 0x4008, 0x0003);
    CHECK(sm.ports[2].brk && !sm.ports[1].brk);
    CHECK(set_lines(hc, ports[3], false, false) == TENDRIL_OK);
    EXPECT_REQUEST(0x01, 0x0300, 0x0004);
    CHECK(!sm.ports[3].dtr && sm.ports[2].dtr);
    CHECK_MODEL();
out:
    stop(hc);
}

static void ftdi_jtag(void) {
    // An FT2232 named XDS100V keeps its first interface for JTAG.
    model_serial_init(&sm, MODEL_SERIAL_FT2232H, 0, HS);
    sm.strings[1] = "XDS100V2";
    struct tendril_hc *hc = start();
    CHECK(seen.attaches == 1 && port_on(1) != NULL && port_on(0) == NULL);
    stop(hc);
    model_serial_init(&sm, MODEL_SERIAL_FT2232H, 0, HS);
    sm.strings[1] = "XDS";
    hc = start();
    CHECK(seen.attaches == 2);
    stop(hc);
    model_serial_init(&sm, MODEL_SERIAL_FT2232H, 0, HS);
    sm.device_desc[15] = 0;
    hc = start();
    CHECK(seen.attaches == 2);
    stop(hc);
    // XDS100V2 by its ID.
    model_serial_init(&sm, MODEL_SERIAL_FT2232H, 0, HS);
    model_serial_set_ids(&sm, 0x0403, 0xa6d0, 0x0700);
    hc = start();
    CHECK(seen.attaches == 1 && port_on(1) != NULL);
    CHECK_MODEL();
    stop(hc);
}

static void ftdi_rates(void) {
    // FTDI AN_120: 3 MHz over a divisor in eighths, with the fraction coded in
    // bits 14 to 16, 0 and 1 standing for 1 and 1.5.
    static const struct rate r232[] = {
        { 300, TENDRIL_OK, 0x00002710, 300 },
        { 9600, TENDRIL_OK, 0x00004138, 9600 },
        { 19200, TENDRIL_OK, 0x0000809c, 19200 },
        { 38400, TENDRIL_OK, 0x0000c04e, 38400 },
        { 57600, TENDRIL_OK, 0x0000c034, 57554 },
        { 115200, TENDRIL_OK, 0x0000001a, 115385 },
        { 230400, TENDRIL_OK, 0x0000000d, 230769 },
        { 460800, TENDRIL_OK, 0x00004006, 461538 },
        { 921600, TENDRIL_OK, 0x00008003, 923077 },
        { 1000000, TENDRIL_OK, 0x00000003, 1000000 },
        { 1500000, TENDRIL_OK, 0x00000002, 1500000 },
        { 2000000, TENDRIL_OK, 0x00000001, 2000000 },
        { 3000000, TENDRIL_OK, 0x00000000, 3000000 },
        { 3000001, TENDRIL_OK, 0x00000000, 3000000 },
        { 250000, TENDRIL_OK, 0x0000000c, 250000 },
        { 31250, TENDRIL_OK, 0x00000060, 31250 },
        { 29888, TENDRIL_OK, 0x00010064, 29888 },
        { 1234567, TENDRIL_OK, 0x00010002, 1263158 },
        { 183, TENDRIL_OK, 0x0001ffff, 183 },
        { 100, TENDRIL_ERR_INVALID, 0, 0 },
        { 2500000, TENDRIL_ERR_INVALID, 0, 0 },
        { 3100000, TENDRIL_ERR_INVALID, 0, 0 }
    };
    // The FT232A has only 1/8, 1/4, and 1/2.
    static const struct rate r232a[] = {
        { 9600, TENDRIL_OK, 0x00004138, 9600 },
        { 29888, TENDRIL_OK, 0x00008064, 29925 },
        { 1234567, TENDRIL_OK, 0x00004002, 1200000 },
        { 115200, TENDRIL_OK, 0x0000001a, 115385 }
    };
    // The H chips: 12 MHz, marked by bit 17, from 1200 baud on, and port A in
    // wIndex.
    static const struct rate r2232h[] = {
        { 300, TENDRIL_OK, 0x00012710, 300 },
        { 1199, TENDRIL_OK, 0x0001c9c6, 1199 },
        { 1200, TENDRIL_OK, 0x02012710, 1200 },
        { 9600, TENDRIL_OK, 0x020104e2, 9600 },
        { 115200, TENDRIL_OK, 0x0201c068, 115246 },
        { 921600, TENDRIL_OK, 0x0201000d, 923077 },
        { 3000000, TENDRIL_OK, 0x02010004, 3000000 },
        { 6000000, TENDRIL_OK, 0x02010002, 6000000 },
        { 8000000, TENDRIL_OK, 0x02010001, 8000000 },
        { 12000000, TENDRIL_OK, 0x02010000, 12000000 },
        { 183, TENDRIL_OK, 0x0101ffff, 183 },
        { 13000000, TENDRIL_ERR_INVALID, 0, 0 },
        { 100, TENDRIL_ERR_INVALID, 0, 0 }
    };
    model_serial_init(&sm, MODEL_SERIAL_FT232R, 0, FS);
    struct tendril_hc *hc = start();
    if (CHECK(seen.ports[0].port != NULL)) {
        CHECK_RATES(hc, &seen.ports[0], 0, r232);
    }
    CHECK_MODEL();
    stop(hc);
    model_serial_init(&sm, MODEL_SERIAL_FT232A, 0, FS);
    hc = start();
    if (CHECK(seen.ports[0].port != NULL)) {
        CHECK_RATES(hc, &seen.ports[0], 0, r232a);
    }
    CHECK_MODEL();
    stop(hc);
    model_serial_init(&sm, MODEL_SERIAL_FT2232H, 0, HS);
    hc = start();
    if (CHECK(port_on(0) != NULL)) {
        CHECK_RATES(hc, port_on(0), 0, r2232h);
    }
    CHECK_MODEL();
    stop(hc);
}

static void ftdi_line(void) {
    model_serial_init(&sm, MODEL_SERIAL_FT232R, 0, FS);
    struct tendril_hc *hc = start();
    struct port_seen *ps = &seen.ports[0];
    if (!CHECK(ps->port != NULL)) {
        goto out;
    }
    model_serial_clear_log(&sm);
    CHECK(configure(hc, ps, 9600, 7, P_EVEN, S_1, false) == TENDRIL_OK);
    static const struct want even[] = {
        { 0x40, 0x03, 0x4138, 0x0000 },
        { 0x40, 0x04, 0x0207, 0x0000 },
        { 0x40, 0x02, 0x0000, 0x0000 }
    };
    EXPECT_LOG(0, ANY, even);
    CHECK(sm.log_count == 3);
    CHECK(line_is(0, 9600, 7, P_EVEN, S_1, false));
    CHECK(configure(hc, ps, 9600, 7, P_ODD, S_2, true) == TENDRIL_OK);
    EXPECT_REQUEST(0x04, 0x1107, 0);
    EXPECT_REQUEST(0x02, 0x0000, 0x0100);
    CHECK(line_is(0, 9600, 7, P_ODD, S_2, true));
    CHECK(configure(hc, ps, 9600, 8, P_MARK, S_1, false) == TENDRIL_OK);
    EXPECT_REQUEST(0x04, 0x0308, 0);
    EXPECT_REQUEST(0x02, 0x0000, 0x0000);
    CHECK(configure(hc, ps, 9600, 8, P_SPACE, S_2, false) == TENDRIL_OK);
    EXPECT_REQUEST(0x04, 0x1408, 0);

    // Refused before anything is sent: fewer than 7 data bits, 1.5 stop bits.
    model_serial_clear_log(&sm);
    CHECK(configure(hc, ps, 9600, 6, P_NONE, S_1, false) == TENDRIL_ERR_UNSUPPORTED);
    CHECK(configure(hc, ps, 9600, 5, P_NONE, S_1, false) == TENDRIL_ERR_UNSUPPORTED);
    CHECK(configure(hc, ps, 9600, 8, P_NONE, S_15, false) == TENDRIL_ERR_UNSUPPORTED);
    CHECK(configure(hc, ps, 100, 8, P_NONE, S_1, false) == TENDRIL_ERR_INVALID);
    CHECK(sm.log_count == 0);

    // The break goes with the line settings.
    CHECK(set_break(hc, ps, true) == TENDRIL_OK);
    EXPECT_REQUEST(0x04, 0x5408, 0);
    CHECK(sm.ports[0].brk && line_is(0, 9600, 8, P_SPACE, S_2, false));
    CHECK(set_break(hc, ps, false) == TENDRIL_OK);
    EXPECT_REQUEST(0x04, 0x1408, 0);
    CHECK(!sm.ports[0].brk);

    CHECK(set_lines(hc, ps, false, true) == TENDRIL_OK);
    EXPECT_REQUEST(0x01, 0x0302, 0);
    CHECK(!sm.ports[0].dtr && sm.ports[0].rts);
    CHECK(set_lines(hc, ps, true, false) == TENDRIL_OK);
    EXPECT_REQUEST(0x01, 0x0301, 0);
    CHECK(set_lines(hc, ps, false, false) == TENDRIL_OK);
    EXPECT_REQUEST(0x01, 0x0300, 0);
    CHECK_MODEL();
out:
    stop(hc);
}

static void ftdi_receive(void) {
    model_serial_init(&sm, MODEL_SERIAL_FT232R, 0, FS);
    struct tendril_hc *hc = start();
    struct port_seen *ps = &seen.ports[0];
    static uint8_t data[1000];
    if (!CHECK(ps->port != NULL)) {
        goto out;
    }
    model_serial_receive(&sm, 0, "hello", 5);
    fake_hc_run(hc, 50);
    CHECK(ps->rx_len == 5 && memcmp(ps->rx, "hello", 5) == 0);
    CHECK(ps->statuses == 0);

    // A change goes in the status bytes of the packet it comes before.
    model_serial_status(&sm, 0, DCD | CTS);
    model_serial_receive(&sm, 0, "ab", 2);
    fake_hc_run(hc, 50);
    CHECK(ps->statuses == 1 && ps->status == (DCD | CTS));
    CHECK(tendril_serial_status(ps->port) == (DCD | CTS));
    model_serial_receive(&sm, 0, "cd", 2);
    model_serial_status(&sm, 0, DCD | CTS | PARITY);
    model_serial_receive(&sm, 0, "ef", 2);
    fake_hc_run(hc, 50);
    CHECK(ps->statuses == 2 && ps->status == (DCD | CTS | PARITY));
    CHECK(ps->rx_len == 11 && memcmp(ps->rx, "helloabcdef", 11) == 0);
    model_serial_status(&sm, 0, BRK | OVERRUN | FRAMING);
    fake_hc_run(hc, 50);
    CHECK(ps->statuses == 3 && ps->status == (BRK | OVERRUN | FRAMING));
    CHECK(tendril_serial_status(ps->port) == 0);
    model_serial_status(&sm, 0, DSR | RI);
    fake_hc_run(hc, 50);
    CHECK(ps->status == (DSR | RI));

    // Data over many packets.
    fill_pattern(data, sizeof(data), 1);
    model_serial_receive(&sm, 0, data, sizeof(data));
    fake_hc_run(hc, 100);
    CHECK(ps->rx_len == 1011 && memcmp(ps->rx + 11, data, sizeof(data)) == 0);

    // Packets as the chip may garble them: one byte, then status alone.
    sm.ports[0].rx_raw = true;
    size_t statuses = ps->statuses;
    model_serial_receive(&sm, 0, "\x01", 1);
    fake_hc_run(hc, 50);
    CHECK(ps->rx_len == 1011 && ps->statuses == statuses);
    model_serial_receive(&sm, 0, "\x61\x60", 2);
    fake_hc_run(hc, 50);
    CHECK(ps->rx_len == 1011 && ps->statuses == statuses);
    model_serial_receive(&sm, 0, "\x31\x60XY", 4);
    fake_hc_run(hc, 50);
    CHECK(ps->rx_len == 1013 && memcmp(ps->rx + 1011, "XY", 2) == 0);
    CHECK(ps->status == (CTS | DSR));
    CHECK_MODEL();
out:
    stop(hc);
}

static void ftdi_receive_high_speed(void) {
    model_serial_init(&sm, MODEL_SERIAL_FT2232H, 0, HS);
    sm.ports[1].lines = DCD;
    static uint8_t data[3000];
    fill_pattern(data, sizeof(data), 5);
    model_serial_receive(&sm, 1, data, sizeof(data));
    struct tendril_hc *hc = start();
    struct port_seen *ps = port_on(1);
    if (!CHECK(ps != NULL)) {
        goto out;
    }
    fake_hc_run(hc, 100);
    CHECK(ps->rx_len == sizeof(data) && memcmp(ps->rx, data, sizeof(data)) == 0);
    CHECK(ps->status == DCD && port_on(0)->statuses == 0);
    CHECK_MODEL();
out:
    stop(hc);
}

// Prolific PL2303

static const struct want pl_init[] = {
    { 0xc0, 0x01, 0x8484, 0x0000 },
    { 0x40, 0x01, 0x0404, 0x0000 },
    { 0xc0, 0x01, 0x8484, 0x0000 },
    { 0xc0, 0x01, 0x8383, 0x0000 },
    { 0xc0, 0x01, 0x8484, 0x0000 },
    { 0x40, 0x01, 0x0404, 0x0001 },
    { 0xc0, 0x01, 0x8484, 0x0000 },
    { 0xc0, 0x01, 0x8383, 0x0000 },
    { 0x40, 0x01, 0x0000, 0x0001 },
    { 0x40, 0x01, 0x0001, 0x0000 }
};

static const struct want pl_hx_tail[] = {
    { 0x40, 0x01, 0x0002, 0x0044 },
    { 0x40, 0x01, 0x0008, 0x0000 },
    { 0x40, 0x01, 0x0009, 0x0000 },
    { 0x21, 0x20, 0x0000, 0x0000 },
    { 0x40, 0x01, 0x0000, 0x0000 },
    { 0x21, 0x22, 0x0003, 0x0000 }
};

static const struct want pl_original_tail[] = {
    { 0x40, 0x01, 0x0002, 0x0024 },
    { 0x21, 0x20, 0x0000, 0x0000 },
    { 0x40, 0x01, 0x0000, 0x0000 },
    { 0x21, 0x22, 0x0003, 0x0000 }
};

static const struct want pl_hxn[] = {
    { 0x40, 0x80, 0x0007, 0x0003 },
    { 0x21, 0x20, 0x0000, 0x0000 },
    { 0x40, 0x80, 0x000a, 0x00ff },
    { 0x21, 0x22, 0x0003, 0x0000 }
};

static const struct want pl_probe[] = {
    { 0xc0, 0x01, 0x8080, 0x0000 }
};

// Plugs in the PL2303 set up in the model, checking its bring-up: the probe of
// its request code where `probe`, then the original's, the later chips', or
// the G series' sequence.
static void pl2303_bring_up(bool probe, int sequence, int line) {
    struct tendril_hc *hc = start();
    size_t at = 0;
    char what[80];
    snprintf(what, sizeof(what), "chip %d attached", sm.chip);
    check_true(seen.attaches == 1, what, __FILE__, line);
    if (probe) {
        expect_log(at, ANY, pl_probe, 1, line);
        at++;
    }
    switch (sequence) {
        case MODEL_SERIAL_PL2303: {
            expect_log(at, ANY, pl_init, 10, line);
            expect_log(at + 10, ANY, pl_original_tail, 4, line);
            at += 14;
            break;
        }
        case MODEL_SERIAL_PL2303_HXN: {
            expect_log(at, ANY, pl_hxn, 4, line);
            at += 4;
            break;
        }
        default: {
            expect_log(at, ANY, pl_init, 10, line);
            expect_log(at + 10, ANY, pl_hx_tail, 6, line);
            at += 16;
            break;
        }
    }
    check_true(sm.log_count == at, "no more requests", __FILE__, line);
    check_true(line_is(0, 115200, 8, P_NONE, S_1, false), "the line set", __FILE__, line);
    check_model(line);
    stop(hc);
}

static void pl2303_attach(void) {
    model_serial_init(&sm, MODEL_SERIAL_PL2303, 0, FS);
    pl2303_bring_up(false, MODEL_SERIAL_PL2303, __LINE__);
    model_serial_init(&sm, MODEL_SERIAL_PL2303_HX, 0, FS);
    pl2303_bring_up(false, MODEL_SERIAL_PL2303_HX, __LINE__);
    model_serial_init(&sm, MODEL_SERIAL_PL2303_HXD, 0, FS);
    pl2303_bring_up(false, MODEL_SERIAL_PL2303_HX, __LINE__);
    model_serial_init(&sm, MODEL_SERIAL_PL2303_TA, 0, FS);
    pl2303_bring_up(true, MODEL_SERIAL_PL2303_HX, __LINE__);
    model_serial_init(&sm, MODEL_SERIAL_PL2303_TB, 0, FS);
    pl2303_bring_up(true, MODEL_SERIAL_PL2303_HX, __LINE__);
    static const uint16_t g_releases[] = {
        0x0100, 0x0105, 0x0305, 0x0400, 0x0405, 0x0505, 0x0600, 0x0605, 0x0700, 0x0705, 0x0905,
        0x1005
    };
    for (size_t i = 0; i < sizeof(g_releases) / sizeof(uint16_t); i++) {
        model_serial_init(&sm, MODEL_SERIAL_PL2303_HXN, 0, FS);
        model_serial_set_ids(&sm, 0x067b, 0x23a3, g_releases[i]);
        pl2303_bring_up(false, MODEL_SERIAL_PL2303_HXN, __LINE__);
    }
    // An original chip by its class.
    model_serial_init(&sm, MODEL_SERIAL_PL2303, 0, FS);
    sm.device_desc[7] = 64;
    sm.device_desc[4] = TENDRIL_CLASS_CDC;
    pl2303_bring_up(false, MODEL_SERIAL_PL2303, __LINE__);
    // A G-series chip of a release not listed rejects the older request code.
    model_serial_init(&sm, MODEL_SERIAL_PL2303_HXN, 0, FS);
    model_serial_set_ids(&sm, 0x067b, 0x23a3, 0x0202);
    pl2303_bring_up(true, MODEL_SERIAL_PL2303_HXN, __LINE__);
    // An HX on USB 2.0 of a release not listed takes it.
    model_serial_init(&sm, MODEL_SERIAL_PL2303_HX, 0, FS);
    sm.device_desc[2] = 0x00;
    sm.device_desc[3] = 0x02;
    model_serial_set_ids(&sm, 0x067b, 0x2303, 0x0202);
    pl2303_bring_up(true, MODEL_SERIAL_PL2303_HX, __LINE__);
}

static void pl2303_probe_failure(void) {
    // The probe failing for another reason makes a G series of a TA, whose
    // bring-up then stalls, which setting up tolerates.
    model_serial_init(&sm, MODEL_SERIAL_PL2303_TA, 0, FS);
    struct model_serial_fault *f = model_serial_fault_request(&sm, 0x01, TENDRIL_ERR_IO);
    f->value = 0x8080;
    f->count = 1;
    struct tendril_hc *hc = start();
    CHECK(seen.attaches == 1);
    CHECK(model_serial_count(&sm, 0x80) == 2);
    CHECK(model_serial_count(&sm, 0x20) == 1);
    CHECK_MODEL();
    stop(hc);
    model_serial_init(&sm, MODEL_SERIAL_PL2303_TB, 0, FS);
    model_serial_fault_request(&sm, 0x01, MODEL_PENDING)->value = 0x8080;
    memset(&seen, 0, sizeof(struct seen));
    hc = fake_hc_add(1);
    fake_hc_plug(hc, 1, &sm.device);
    fake_hc_run(hc, 1000);
    unplug(hc);
    CHECK(seen.attaches == 0 && sm.log_count == 1);
    fake_hc_remove(hc);
}

static void pl2303_rates(void) {
    static const struct rate original[] = {
        { 75, TENDRIL_OK, 75, 75 },
        { 1228800, TENDRIL_OK, 1228800, 1228800 },
        { 2457600, TENDRIL_ERR_INVALID, 0, 0 },
        { 250000, TENDRIL_ERR_INVALID, 0, 0 },
        { 110, TENDRIL_ERR_INVALID, 0, 0 }
    };
    // 384 MHz over m * 4^e, 9-bit m and 3-bit e.
    static const struct rate hx[] = {
        { 9600, TENDRIL_OK, 9600, 9600 },
        { 6000000, TENDRIL_OK, 6000000, 6000000 },
        { 250000, TENDRIL_OK, 0x80000380, 250000 },
        { 31250, TENDRIL_OK, 0x800006c0, 31250 },
        { 110, TENDRIL_OK, 0x80000ed5, 110 },
        { 46, TENDRIL_OK, 0x80000ffe, 46 },
        { 45, TENDRIL_ERR_INVALID, 0, 0 },
        { 7000000, TENDRIL_ERR_INVALID, 0, 0 },
        { 12000000, TENDRIL_ERR_INVALID, 0, 0 }
    };
    static const struct rate hxd[] = {
        { 12000000, TENDRIL_OK, 12000000, 12000000 },
        { 500000, TENDRIL_OK, 0x800002c0, 500000 },
        { 7000000, TENDRIL_OK, 0x80000037, 6981818 },
        { 12000001, TENDRIL_ERR_INVALID, 0, 0 }
    };
    // 384 MHz over m * 2^e, 11-bit m and 4-bit e.
    static const struct rate ta[] = {
        { 9600, TENDRIL_OK, 9600, 9600 },
        { 250000, TENDRIL_OK, 0x80000600, 250000 },
        { 110, TENDRIL_OK, 0x8001a6a9, 110 },
        { 6000000, TENDRIL_OK, 6000000, 6000000 },
        { 7000000, TENDRIL_ERR_INVALID, 0, 0 },
        { 12000000, TENDRIL_ERR_INVALID, 0, 0 },
        { 5, TENDRIL_ERR_INVALID, 0, 0 }
    };
    static const struct rate tb[] = {
        { 31250, TENDRIL_OK, 0x80012600, 31250 },
        { 110, TENDRIL_OK, 0x8001a6a9, 110 },
        { 7000000, TENDRIL_OK, 0x80000037, 6981818 },
        { 12000000, TENDRIL_OK, 12000000, 12000000 },
        { 6, TENDRIL_OK, 0x8001e7a1, 6 },
        { 5, TENDRIL_ERR_INVALID, 0, 0 },
        { 12000001, TENDRIL_ERR_INVALID, 0, 0 }
    };
    static const struct rate hxn[] = {
        { 1, TENDRIL_OK, 1, 1 },
        { 110, TENDRIL_OK, 110, 110 },
        { 250000, TENDRIL_OK, 250000, 250000 },
        { 12000000, TENDRIL_OK, 12000000, 12000000 },
        { 12000001, TENDRIL_ERR_INVALID, 0, 0 }
    };
    static const struct {
        int chip;
        const struct rate *rates;
        size_t count;
    } chips[] = {
        { MODEL_SERIAL_PL2303, original, sizeof(original) / sizeof(struct rate) },
        { MODEL_SERIAL_PL2303_HX, hx, sizeof(hx) / sizeof(struct rate) },
        { MODEL_SERIAL_PL2303_HXD, hxd, sizeof(hxd) / sizeof(struct rate) },
        { MODEL_SERIAL_PL2303_TA, ta, sizeof(ta) / sizeof(struct rate) },
        { MODEL_SERIAL_PL2303_TB, tb, sizeof(tb) / sizeof(struct rate) },
        { MODEL_SERIAL_PL2303_HXN, hxn, sizeof(hxn) / sizeof(struct rate) }
    };
    for (size_t c = 0; c < sizeof(chips) / sizeof(chips[0]); c++) {
        model_serial_init(&sm, chips[c].chip, 0, FS);
        struct tendril_hc *hc = start();
        if (CHECK(seen.ports[0].port != NULL)) {
            check_rates(hc, &seen.ports[0], 0, chips[c].rates, chips[c].count, __LINE__);
        }
        CHECK_MODEL();
        stop(hc);
    }
}

static void pl2303_line(void) {
    static const int chips[] = {
        MODEL_SERIAL_PL2303, MODEL_SERIAL_PL2303_HX, MODEL_SERIAL_PL2303_HXN
    };
    for (size_t c = 0; c < sizeof(chips) / sizeof(int); c++) {
        model_serial_init(&sm, chips[c], 0, FS);
        struct tendril_hc *hc = start();
        struct port_seen *ps = &seen.ports[0];
        bool hxn = chips[c] == MODEL_SERIAL_PL2303_HXN;
        if (!CHECK(ps->port != NULL)) {
            stop(hc);
            continue;
        }
        model_serial_clear_log(&sm);
        CHECK(configure(hc, ps, 9600, 7, P_EVEN, S_1, false) == TENDRIL_OK);
        EXPECT_DATA(0x20, "\x80\x25\x00\x00\x00\x02\x07");
        CHECK(sm.log_count == 2);
        CHECK(line_is(0, 9600, 7, P_EVEN, S_1, false));
        CHECK(configure(hc, ps, 9600, 5, P_SPACE, S_15, true) == TENDRIL_OK);
        EXPECT_DATA(0x20, "\x80\x25\x00\x00\x01\x04\x05");
        if (hxn) {
            EXPECT_REQUEST(0x80, 0x000a, 0x00fa);
        } else if (chips[c] == MODEL_SERIAL_PL2303) {
            EXPECT_REQUEST(0x01, 0x0000, 0x0041);
        } else {
            EXPECT_REQUEST(0x01, 0x0000, 0x0061);
        }
        CHECK(line_is(0, 9600, 5, P_SPACE, S_15, true));
        CHECK(configure(hc, ps, 9600, 6, P_MARK, S_2, false) == TENDRIL_OK);
        EXPECT_DATA(0x20, "\x80\x25\x00\x00\x02\x03\x06");
        CHECK(line_is(0, 9600, 6, P_MARK, S_2, false));
        CHECK(configure(hc, ps, 9600, 4, P_NONE, S_1, false) == TENDRIL_ERR_INVALID);
        CHECK(set_lines(hc, ps, false, true) == TENDRIL_OK);
        EXPECT_REQUEST(0x22, 0x0002, 0);
        CHECK(!sm.ports[0].dtr && sm.ports[0].rts);
        CHECK(set_lines(hc, ps, true, false) == TENDRIL_OK);
        EXPECT_REQUEST(0x22, 0x0001, 0);
        CHECK(sm.ports[0].dtr && !sm.ports[0].rts);
        CHECK(set_break(hc, ps, true) == TENDRIL_OK);
        EXPECT_REQUEST(0x23, 0xffff, 0);
        CHECK(sm.ports[0].brk);
        CHECK(set_break(hc, ps, false) == TENDRIL_OK);
        EXPECT_REQUEST(0x23, 0x0000, 0);
        CHECK_MODEL();
        stop(hc);
    }
}

static void pl2303_status(void) {
    model_serial_init(&sm, MODEL_SERIAL_PL2303_HX, 0, FS);
    struct tendril_hc *hc = start();
    struct port_seen *ps = &seen.ports[0];
    if (!CHECK(ps->port != NULL)) {
        goto out;
    }
    model_serial_status(&sm, 0, DCD | DSR | CTS);
    fake_hc_run(hc, 50);
    CHECK(ps->statuses == 1 && ps->status == (DCD | DSR | CTS));
    model_serial_status(&sm, 0, BRK | OVERRUN | RI);
    fake_hc_run(hc, 50);
    CHECK(ps->statuses == 2 && ps->status == (BRK | OVERRUN | RI));
    CHECK(tendril_serial_status(ps->port) == RI);
    // Too short to hold the status.
    static const uint8_t brief[] = { 0xa1, 0x20, 0, 0, 0, 0, 2, 0 };
    model_serial_packet(&sm, 0, brief, sizeof(brief));
    fake_hc_run(hc, 50);
    CHECK(ps->statuses == 2);
    static const uint8_t bare[] = { 0, 0, 0, 0, 0, 0, 0, 0, 0x80 };
    model_serial_packet(&sm, 0, bare, sizeof(bare));
    fake_hc_run(hc, 50);
    CHECK(ps->statuses == 3 && ps->status == CTS);
    CHECK_MODEL();
out:
    stop(hc);
}

static void pl2303_split(void) {
    // The data on a second interface, the status on the first.
    model_serial_init(&sm, MODEL_SERIAL_PL2303_HX, F_SPLIT, FS);
    struct tendril_hc *hc = start();
    struct port_seen *ps = &seen.ports[0];
    if (!CHECK(ps->port != NULL)) {
        goto out;
    }
    CHECK(tendril_serial_interface(ps->port) == 1);
    EXPECT_REQUEST(0x20, 0x0000, 0x0001);
    CHECK(write_data(hc, ps, "split", 5) == TENDRIL_OK);
    CHECK(sm.ports[0].tx_count == 5);
    model_serial_receive(&sm, 0, "both", 4);
    model_serial_status(&sm, 0, DCD);
    fake_hc_run(hc, 50);
    CHECK(ps->rx_len == 4 && ps->status == DCD);
    CHECK_MODEL();
out:
    stop(hc);
}

// WCH CH34x

static const struct want ch340_setup[] = {
    { 0xc0, 0x5f, 0x0000, 0x0000 },
    { 0x40, 0xa1, 0x0000, 0x0000 },
    { 0x40, 0x9a, 0x1312, 0xd982 },
    { 0x40, 0x9a, 0x0f2c, 0x0007 },
    { 0x40, 0x9a, 0x1312, 0xcc03 },
    { 0x40, 0xa4, 0x009f, 0x0000 }
};

static const struct want ch341_setup[] = {
    { 0xc0, 0x5f, 0x0000, 0x0000 },
    { 0x40, 0xa1, 0x0000, 0x0000 },
    { 0x40, 0x9a, 0x1312, 0xd982 },
    { 0x40, 0x9a, 0x0f2c, 0x0007 },
    { 0x40, 0x9a, 0x1312, 0xcc83 },
    { 0x40, 0x9a, 0x2518, 0x00c3 },
    { 0x40, 0xa4, 0x009f, 0x0000 }
};

// Version 10h: the lines go in a register.
static const struct want ch341_old_setup[] = {
    { 0xc0, 0x5f, 0x0000, 0x0000 },
    { 0x40, 0xa1, 0x0000, 0x0000 },
    { 0x40, 0x9a, 0x1312, 0xd982 },
    { 0x40, 0x9a, 0x0f2c, 0x0007 },
    { 0x40, 0x9a, 0x1312, 0xcc03 },
    { 0x40, 0x9a, 0x0606, 0x9f9f }
};

static const struct want ch343_setup[] = {
    { 0xc0, 0x5f, 0x0000, 0x0000 },
    { 0x40, 0xa1, 0xc38c, 0xcc03 },
    { 0x40, 0xa4, 0xff9f, 0x0000 }
};

static void ch34x_attach(void) {
    model_serial_init(&sm, MODEL_SERIAL_CH340, 0, FS);
    struct tendril_hc *hc = start();
    CHECK(seen.attaches == 1);
    EXPECT_LOG(0, ANY, ch340_setup);
    CHECK(sm.log_count == 6);
    CHECK(sm.ports[0].line.baud == 115385 && sm.ports[0].dtr && sm.ports[0].rts);
    CHECK_MODEL();
    stop(hc);

    model_serial_init(&sm, MODEL_SERIAL_CH341, 0, FS);
    hc = start();
    CHECK(seen.attaches == 1);
    EXPECT_LOG(0, ANY, ch341_setup);
    CHECK(sm.log_count == 7);
    CHECK(line_is(0, 115385, 8, P_NONE, S_1, false));
    CHECK_MODEL();
    stop(hc);

    model_serial_init(&sm, MODEL_SERIAL_CH341, 0, FS);
    sm.ch_version = 0x10;
    hc = start();
    CHECK(seen.attaches == 1);
    EXPECT_LOG(0, ANY, ch341_old_setup);
    CHECK(sm.log_count == 6);
    CHECK(sm.ports[0].dtr && sm.ports[0].rts);
    CHECK_MODEL();
    stop(hc);

    model_serial_init(&sm, MODEL_SERIAL_CH343, 0, FS);
    hc = start();
    CHECK(seen.attaches == 1);
    if (CHECK(seen.ports[0].port != NULL)) {
        CHECK(tendril_serial_interface(seen.ports[0].port) == 1);
        CHECK(tendril_serial_kind(seen.ports[0].port) == TENDRIL_SERIAL_CH34X);
    }
    EXPECT_LOG(0, ANY, ch343_setup);
    CHECK(sm.log_count == 3);
    CHECK(line_is(0, 115385, 8, P_NONE, S_1, false));
    CHECK_MODEL();
    stop(hc);

    // A chip whose version read fails, or comes back empty, is taken for one
    // of the newest.
    model_serial_init(&sm, MODEL_SERIAL_CH341, 0, FS);
    model_serial_fault_request(&sm, 0x5f, TENDRIL_ERR_STALL);
    hc = start();
    CHECK(seen.attaches == 1);
    EXPECT_LOG(0, ANY, ch341_setup);
    stop(hc);
    model_serial_init(&sm, MODEL_SERIAL_CH341, 0, FS);
    model_serial_fault_request(&sm, 0x5f, TENDRIL_OK)->length = 0;
    hc = start();
    CHECK(seen.attaches == 1);
    EXPECT_LOG(0, ANY, ch341_setup);
    stop(hc);
}

static void ch34x_rates(void) {
    // 12 MHz over 1024, 128, 16, or 2, then over 256 less the factor; the
    // prescaler in the low byte, with bit 7 set from version 28h on.
    static const struct rate ch341[] = {
        { 115200, TENDRIL_OK, 0xcc83, 115385 },
        { 9600, TENDRIL_OK, 0xb282, 9615 },
        { 2400, TENDRIL_OK, 0xd981, 2404 },
        { 300, TENDRIL_OK, 0xd980, 300 },
        { 46, TENDRIL_OK, 0x0180, 46 },
        { 921600, TENDRIL_OK, 0xf387, 923077 },
        { 2000000, TENDRIL_OK, 0xfd83, 2000000 },
        { 23529, TENDRIL_OK, 0xe082, 23438 },
        { 23530, TENDRIL_OK, 0x0183, 23529 },
        { 2941, TENDRIL_OK, 0xe081, 2930 },
        { 2942, TENDRIL_OK, 0x0182, 2941 },
        { 367, TENDRIL_OK, 0xe080, 366 },
        { 368, TENDRIL_OK, 0x0181, 368 },
        { 45, TENDRIL_ERR_INVALID, 0, 0 },
        { 2000001, TENDRIL_ERR_INVALID, 0, 0 },
        { 0, TENDRIL_ERR_INVALID, 0, 0 }
    };
    static const struct rate ch340[] = {
        { 9600, TENDRIL_OK, 0xb202, 9615 },
        { 921600, TENDRIL_OK, 0xf307, 923077 }
    };
    // From 256000 baud on, the CH343 takes the 12 MHz reference itself.
    static const struct rate ch343[] = {
        { 115200, TENDRIL_OK, 0xcc03, 115385 },
        { 255999, TENDRIL_OK, 0xe903, 260870 },
        { 256000, TENDRIL_OK, 0xd107, 255319 },
        { 921600, TENDRIL_OK, 0xf307, 923077 },
        { 3000000, TENDRIL_OK, 0xfc07, 3000000 },
        { 6000000, TENDRIL_OK, 0xfe07, 6000000 },
        { 6000001, TENDRIL_ERR_INVALID, 0, 0 }
    };
    model_serial_init(&sm, MODEL_SERIAL_CH341, 0, FS);
    struct tendril_hc *hc = start();
    if (CHECK(seen.ports[0].port != NULL)) {
        CHECK_RATES(hc, &seen.ports[0], 0, ch341);
    }
    CHECK_MODEL();
    stop(hc);
    model_serial_init(&sm, MODEL_SERIAL_CH340, 0, FS);
    hc = start();
    if (CHECK(seen.ports[0].port != NULL)) {
        CHECK_RATES(hc, &seen.ports[0], 0, ch340);
    }
    CHECK_MODEL();
    stop(hc);
    model_serial_init(&sm, MODEL_SERIAL_CH343, 0, FS);
    hc = start();
    if (CHECK(seen.ports[0].port != NULL)) {
        CHECK_RATES(hc, &seen.ports[0], 0, ch343);
    }
    CHECK_MODEL();
    stop(hc);
}

struct ch_line {
    uint8_t data_bits;
    uint8_t parity;
    uint8_t stop_bits;
    uint8_t lcr;
};

static void ch34x_line(void) {
    static const struct ch_line lines[] = {
        { 7, P_EVEN, S_1, 0xda },
        { 5, P_NONE, S_2, 0xc4 },
        { 8, P_ODD, S_1, 0xcb },
        { 6, P_MARK, S_2, 0xed },
        { 8, P_SPACE, S_1, 0xfb },
        { 8, P_NONE, S_1, 0xc3 }
    };
    model_serial_init(&sm, MODEL_SERIAL_CH341, 0, FS);
    struct tendril_hc *hc = start();
    struct port_seen *ps = &seen.ports[0];
    if (!CHECK(ps->port != NULL)) {
        goto out;
    }
    for (size_t i = 0; i < sizeof(lines) / sizeof(struct ch_line); i++) {
        const struct ch_line *l = &lines[i];
        model_serial_clear_log(&sm);
        CHECK(configure(hc, ps, 9600, l->data_bits, l->parity, l->stop_bits, false) == TENDRIL_OK);
        struct want sent[] = {
            { 0x40, 0x9a, 0x1312, 0xb282 },
            { 0x40, 0x9a, 0x2518, l->lcr }
        };
        EXPECT_LOG(0, ANY, sent);
        CHECK(line_is(0, 9615, l->data_bits, l->parity, l->stop_bits, false));
    }
    model_serial_clear_log(&sm);
    CHECK(configure(hc, ps, 9600, 8, P_NONE, S_15, false) == TENDRIL_ERR_UNSUPPORTED);
    CHECK(configure(hc, ps, 9600, 8, P_NONE, S_1, true) == TENDRIL_ERR_UNSUPPORTED);
    CHECK(sm.log_count == 0);
    CHECK(set_lines(hc, ps, false, true) == TENDRIL_OK);
    EXPECT_REQUEST(0xa4, 0x00bf, 0);
    CHECK(!sm.ports[0].dtr && sm.ports[0].rts);
    CHECK(set_lines(hc, ps, true, false) == TENDRIL_OK);
    EXPECT_REQUEST(0xa4, 0x00df, 0);
    CHECK(set_lines(hc, ps, false, false) == TENDRIL_OK);
    EXPECT_REQUEST(0xa4, 0x00ff, 0);
    CHECK_MODEL();
    stop(hc);

    // An older chip keeps its line control: 8N1 alone.
    model_serial_init(&sm, MODEL_SERIAL_CH340, 0, FS);
    hc = start();
    ps = &seen.ports[0];
    if (!CHECK(ps->port != NULL)) {
        goto out;
    }
    model_serial_clear_log(&sm);
    CHECK(configure(hc, ps, 9600, 7, P_EVEN, S_1, false) == TENDRIL_ERR_UNSUPPORTED);
    CHECK(configure(hc, ps, 9600, 8, P_NONE, S_2, false) == TENDRIL_ERR_UNSUPPORTED);
    CHECK(configure(hc, ps, 9600, 8, P_ODD, S_1, false) == TENDRIL_ERR_UNSUPPORTED);
    CHECK(sm.log_count == 0);
    CHECK(configure(hc, ps, 9600, 8, P_NONE, S_1, false) == TENDRIL_OK);
    CHECK(sm.log_count == 1);
    CHECK_MODEL();
    stop(hc);

    // Version 10h takes its lines in a register.
    model_serial_init(&sm, MODEL_SERIAL_CH341, 0, FS);
    sm.ch_version = 0x10;
    hc = start();
    ps = &seen.ports[0];
    if (!CHECK(ps->port != NULL)) {
        goto out;
    }
    CHECK(set_lines(hc, ps, false, true) == TENDRIL_OK);
    EXPECT_REQUEST(0x9a, 0x0606, 0xbfbf);
    CHECK(!sm.ports[0].dtr && sm.ports[0].rts);
    CHECK_MODEL();
    stop(hc);

    // The CH343 takes the line in one request, and RTS/CTS.
    model_serial_init(&sm, MODEL_SERIAL_CH343, 0, FS);
    hc = start();
    ps = &seen.ports[0];
    if (!CHECK(ps->port != NULL)) {
        goto out;
    }
    model_serial_clear_log(&sm);
    CHECK(configure(hc, ps, 9600, 7, P_EVEN, S_1, false) == TENDRIL_OK);
    static const struct want even[] = {
        { 0x40, 0xa1, 0xda8c, 0xb202 },
        { 0x40, 0xa4, 0xff9f, 0x0000 }
    };
    EXPECT_LOG(0, ANY, even);
    CHECK(line_is(0, 9615, 7, P_EVEN, S_1, false));
    CHECK(configure(hc, ps, 115200, 8, P_NONE, S_1, true) == TENDRIL_OK);
    EXPECT_REQUEST(0xa1, 0xc38c, 0xcc03);
    EXPECT_REQUEST(0xa4, 0xff1f, 0);
    CHECK(line_is(0, 115385, 8, P_NONE, S_1, true));
    CHECK(set_lines(hc, ps, false, false) == TENDRIL_OK);
    EXPECT_REQUEST(0xa4, 0xff3f, 0);
    CHECK(configure(hc, ps, 115200, 8, P_NONE, S_15, false) == TENDRIL_ERR_UNSUPPORTED);
    CHECK_MODEL();
out:
    stop(hc);
}

static void ch34x_break(void) {
    model_serial_init(&sm, MODEL_SERIAL_CH341, 0, FS);
    struct tendril_hc *hc = start();
    struct port_seen *ps = &seen.ports[0];
    if (!CHECK(ps->port != NULL)) {
        goto out;
    }
    // Read the break and line control registers, then clear their bits.
    model_serial_clear_log(&sm);
    CHECK(set_break(hc, ps, true) == TENDRIL_OK);
    static const struct want on[] = {
        { 0xc0, 0x95, 0x1805, 0x0000 },
        { 0x40, 0x9a, 0x1805, 0x8300 }
    };
    EXPECT_LOG(0, ANY, on);
    CHECK(sm.ports[0].brk);
    model_serial_clear_log(&sm);
    CHECK(set_break(hc, ps, false) == TENDRIL_OK);
    static const struct want off[] = {
        { 0xc0, 0x95, 0x1805, 0x0000 },
        { 0x40, 0x9a, 0x1805, 0xc301 }
    };
    EXPECT_LOG(0, ANY, off);
    CHECK(!sm.ports[0].brk);
    // A break queued behind another sets its own, once the first has set
    // theirs.
    model_serial_clear_log(&sm);
    struct op *first;
    struct op *second;
    CHECK(async_break(ps, &first, true) == TENDRIL_OK);
    CHECK(async_break(ps, &second, false) == TENDRIL_OK);
    CHECK(finish(hc, second) == TENDRIL_OK && first->status == TENDRIL_OK);
    static const struct want both[] = {
        { 0xc0, 0x95, 0x1805, 0x0000 },
        { 0x40, 0x9a, 0x1805, 0x8300 },
        { 0xc0, 0x95, 0x1805, 0x0000 },
        { 0x40, 0x9a, 0x1805, 0xc301 }
    };
    EXPECT_LOG(0, ANY, both);
    CHECK(!sm.ports[0].brk);
    // Without both registers, nothing is changed.
    model_serial_clear_log(&sm);
    struct model_serial_fault *f = model_serial_fault_request(&sm, 0x95, TENDRIL_OK);
    f->length = 1;
    f->count = 1;
    CHECK(set_break(hc, ps, true) == TENDRIL_ERR_PROTOCOL);
    CHECK(sm.log_count == 1 && !sm.ports[0].brk);
    model_serial_fault_request(&sm, 0x95, TENDRIL_ERR_STALL)->count = 1;
    CHECK(set_break(hc, ps, true) == TENDRIL_ERR_STALL);
    CHECK(sm.log_count == 2 && !sm.ports[0].brk);
    CHECK_MODEL();
    stop(hc);

    model_serial_init(&sm, MODEL_SERIAL_CH343, 0, FS);
    hc = start();
    ps = &seen.ports[0];
    if (!CHECK(ps->port != NULL)) {
        goto out;
    }
    CHECK(set_break(hc, ps, true) == TENDRIL_OK);
    EXPECT_REQUEST(0xa8, 0x0080, 0);
    CHECK(sm.ports[0].brk);
    CHECK(set_break(hc, ps, false) == TENDRIL_OK);
    EXPECT_REQUEST(0xa8, 0x0090, 0);
    CHECK(!sm.ports[0].brk);
    CHECK_MODEL();
out:
    stop(hc);
}

static void ch34x_status(void) {
    model_serial_init(&sm, MODEL_SERIAL_CH341, 0, FS);
    struct tendril_hc *hc = start();
    struct port_seen *ps = &seen.ports[0];
    if (!CHECK(ps->port != NULL)) {
        goto out;
    }
    model_serial_status(&sm, 0, CTS | DCD);
    fake_hc_run(hc, 50);
    CHECK(ps->statuses == 1 && ps->status == (CTS | DCD));
    model_serial_status(&sm, 0, DSR | RI);
    fake_hc_run(hc, 50);
    CHECK(ps->statuses == 2 && ps->status == (DSR | RI));
    static const uint8_t brief[] = { 0, 0, 0 };
    model_serial_packet(&sm, 0, brief, sizeof(brief));
    fake_hc_run(hc, 50);
    CHECK(ps->statuses == 2);
    CHECK_MODEL();
    stop(hc);

    model_serial_init(&sm, MODEL_SERIAL_CH343, 0, FS);
    hc = start();
    ps = &seen.ports[0];
    if (!CHECK(ps->port != NULL)) {
        goto out;
    }
    model_serial_status(&sm, 0, CTS);
    fake_hc_run(hc, 50);
    CHECK(ps->statuses == 1 && ps->status == CTS);
    CHECK_MODEL();
out:
    stop(hc);
}

// Silicon Labs CP210x

static void cp210x_attach(void) {
    static const int chips[] = { MODEL_SERIAL_CP2102, MODEL_SERIAL_CP2105, MODEL_SERIAL_CP2108 };
    for (size_t c = 0; c < sizeof(chips) / sizeof(int); c++) {
        model_serial_init(&sm, chips[c], 0, FS);
        struct tendril_hc *hc = start();
        CHECK(seen.attaches == sm.num_ports);
        drop_polls();
        for (size_t i = 0; i < sm.num_ports; i++) {
            uint16_t n = (uint16_t)i;
            struct want setup[] = {
                { 0x41, 0x00, 0x0001, n },
                { 0x41, 0x1e, 0x0000, n },
                { 0x41, 0x03, 0x0800, n },
                { 0x41, 0x13, 0x0000, n },
                { 0x41, 0x07, 0x0303, n }
            };
            EXPECT_LOG(0, i, setup);
            CHECK(line_is(i, 115200, 8, P_NONE, S_1, false));
            CHECK(sm.ports[i].enabled && sm.ports[i].dtr && sm.ports[i].rts);
            struct port_seen *ps = port_on((uint8_t)i);
            if (!CHECK(ps != NULL)) {
                continue;
            }
            CHECK(tendril_serial_kind(ps->port) == TENDRIL_SERIAL_CP210X);
            char text[] = { (char)('0' + i), 0 };
            CHECK(write_data(hc, ps, text, 1) == TENDRIL_OK);
            CHECK(sm.ports[i].tx_count == 1 && sm.ports[i].tx[0] == (uint8_t)text[0]);
        }
        drop_polls();
        CHECK(sm.log_count == 5 * sm.num_ports);
        EXPECT_DATA(0x1e, "\x00\xc2\x01\x00");
        EXPECT_DATA(0x13, "\x01\x00\x00\x00\x40\x00\x00\x00\x40\x00\x00\x00\x00\x00\x00\x00");
        model_serial_receive(&sm, sm.num_ports - 1, "last", 4);
        model_serial_status(&sm, sm.num_ports - 1, DCD | CTS);
        fake_hc_run(hc, 600);
        struct port_seen *last = port_on((uint8_t)(sm.num_ports - 1));
        if (CHECK(last != NULL)) {
            CHECK(last->rx_len == 4 && last->status == (DCD | CTS));
        }
        CHECK(model_serial_count(&sm, 0x08) >= 2 * sm.num_ports);
        CHECK_MODEL();
        stop(hc);
    }
}

static void cp210x_line(void) {
    model_serial_init(&sm, MODEL_SERIAL_CP2102, 0, FS);
    struct tendril_hc *hc = start();
    struct port_seen *ps = &seen.ports[0];
    if (!CHECK(ps->port != NULL)) {
        goto out;
    }
    model_serial_clear_log(&sm);
    CHECK(configure(hc, ps, 9600, 7, P_EVEN, S_1, false) == TENDRIL_OK);
    drop_polls();
    static const struct want even[] = {
        { 0x41, 0x1e, 0x0000, 0x0000 },
        { 0x41, 0x03, 0x0720, 0x0000 },
        { 0x41, 0x13, 0x0000, 0x0000 },
        { 0x41, 0x07, 0x0303, 0x0000 }
    };
    EXPECT_LOG(0, ANY, even);
    CHECK(sm.log_count == 4);
    EXPECT_DATA(0x1e, "\x80\x25\x00\x00");
    CHECK(line_is(0, 9600, 7, P_EVEN, S_1, false));

    // RTS/CTS: the handshakes, and RTS left to them.
    model_serial_clear_log(&sm);
    CHECK(configure(hc, ps, 9600, 8, P_NONE, S_1, true) == TENDRIL_OK);
    drop_polls();
    CHECK(sm.log_count == 3 && model_serial_count(&sm, 0x07) == 0);
    EXPECT_DATA(0x13, "\x09\x00\x00\x00\x80\x00\x00\x00\x80\x00\x00\x00\x00\x00\x00\x00");
    CHECK(line_is(0, 9600, 8, P_NONE, S_1, true));
    CHECK(set_lines(hc, ps, false, true) == TENDRIL_OK);
    EXPECT_REQUEST(0x07, 0x0100, 0);
    CHECK(!sm.ports[0].dtr);
    CHECK(configure(hc, ps, 115200, 8, P_NONE, S_1, false) == TENDRIL_OK);
    EXPECT_DATA(0x13, "\x00\x00\x00\x00\x40\x00\x00\x00\x40\x00\x00\x00\x00\x00\x00\x00");
    EXPECT_REQUEST(0x07, 0x0302, 0);
    CHECK(!sm.ports[0].dtr && sm.ports[0].rts && !sm.ports[0].line.rtscts);
    CHECK(set_lines(hc, ps, true, false) == TENDRIL_OK);
    EXPECT_REQUEST(0x07, 0x0301, 0);
    CHECK(configure(hc, ps, 115200, 8, P_NONE, S_1, false) == TENDRIL_OK);
    EXPECT_DATA(0x13, "\x01\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00");
    CHECK(sm.ports[0].dtr && !sm.ports[0].rts);

    CHECK(configure(hc, ps, 1200, 5, P_ODD, S_15, false) == TENDRIL_OK);
    EXPECT_REQUEST(0x03, 0x0511, 0);
    CHECK(configure(hc, ps, 1200, 8, P_MARK, S_2, false) == TENDRIL_OK);
    EXPECT_REQUEST(0x03, 0x0832, 0);
    CHECK(configure(hc, ps, 1200, 6, P_SPACE, S_1, false) == TENDRIL_OK);
    EXPECT_REQUEST(0x03, 0x0640, 0);
    CHECK(line_is(0, 1200, 6, P_SPACE, S_1, false));
    CHECK(set_break(hc, ps, true) == TENDRIL_OK);
    EXPECT_REQUEST(0x05, 0x0001, 0);
    CHECK(sm.ports[0].brk);
    CHECK(set_break(hc, ps, false) == TENDRIL_OK);
    EXPECT_REQUEST(0x05, 0x0000, 0);
    CHECK(!sm.ports[0].brk);
    CHECK_MODEL();
out:
    stop(hc);
}

// An A01 CP2102N, which takes the RTS setting from the XON threshold, gets the
// RTS handshake and RTS as asked.
static void cp2102n_a01(void) {
    model_serial_init(&sm, MODEL_SERIAL_CP2102, MODEL_SERIAL_CP2102N_A01, FS);
    struct tendril_hc *hc = start();
    struct port_seen *ps = &seen.ports[0];
    if (!CHECK(ps->port != NULL)) {
        goto out;
    }
    CHECK(sm.ports[0].rts);
    CHECK(configure(hc, ps, 9600, 8, P_NONE, S_1, true) == TENDRIL_OK);
    CHECK(sm.ports[0].line.rtscts);
    CHECK(configure(hc, ps, 9600, 8, P_NONE, S_1, false) == TENDRIL_OK);
    CHECK(!sm.ports[0].line.rtscts && sm.ports[0].rts);
    CHECK_MODEL();
out:
    stop(hc);
}

static void cp210x_status(void) {
    model_serial_init(&sm, MODEL_SERIAL_CP2102, 0, FS);
    model_serial_status(&sm, 0, DCD | CTS);
    struct tendril_hc *hc = start();
    struct port_seen *ps = &seen.ports[0];
    if (!CHECK(ps->port != NULL)) {
        goto out;
    }
    fake_hc_run(hc, 300);
    CHECK(ps->statuses == 1 && ps->status == (DCD | CTS));
    model_serial_status(&sm, 0, DSR | RI);
    fake_hc_run(hc, 300);
    CHECK(ps->statuses == 2 && ps->status == (DSR | RI));
    // An empty answer, or a stall, changes nothing.
    model_serial_fault_request(&sm, 0x08, TENDRIL_OK)->count = 1;
    model_serial_fault_request(&sm, 0x08, TENDRIL_ERR_STALL)->count = 2;
    model_serial_status(&sm, 0, DCD);
    fake_hc_run(hc, 300);
    CHECK(ps->statuses == 2);
    fake_hc_run(hc, 1000);
    CHECK(ps->statuses == 3 && ps->status == DCD);
    size_t polls = model_serial_count(&sm, 0x08);
    model_serial_fault_request(&sm, 0x08, MODEL_PENDING)->hold_ms = 600;
    model_serial_status(&sm, 0, CTS);
    fake_hc_run(hc, 500);
    CHECK(model_serial_count(&sm, 0x08) == polls + 1 && ps->statuses == 3);
    fake_hc_run(hc, 500);
    CHECK(ps->statuses == 4 && ps->status == CTS);
    CHECK_MODEL();
out:
    stop(hc);
}

// Writing

static void writes(void) {
    model_serial_init(&sm, MODEL_SERIAL_ACM, 0, FS);
    struct tendril_hc *hc = start();
    struct port_seen *ps = &seen.ports[0];
    static uint8_t big[3000];
    struct op *w[3];
    if (!CHECK(ps->port != NULL)) {
        goto out;
    }
    CHECK(async_write(ps, &w[0], "hello", 5) == TENDRIL_OK);
    // Reported from the poll, never during the call.
    CHECK(!w[0]->done);
    CHECK(finish(hc, w[0]) == TENDRIL_OK && w[0]->calls == 1);
    CHECK(sm.ports[0].tx_count == 5 && memcmp(sm.ports[0].tx, "hello", 5) == 0);

    // In order.
    CHECK(async_write(ps, &w[0], "abc", 3) == TENDRIL_OK);
    CHECK(async_write(ps, &w[1], "def", 3) == TENDRIL_OK);
    CHECK(async_write(ps, &w[2], "ghi", 3) == TENDRIL_OK);
    CHECK(finish(hc, w[2]) == TENDRIL_OK);
    CHECK(w[0]->done && w[1]->done && w[0]->order < w[1]->order && w[1]->order < w[2]->order);
    CHECK(sm.ports[0].tx_count == 14 && memcmp(sm.ports[0].tx + 5, "abcdefghi", 9) == 0);
    CHECK(sm.ports[0].writes == 4);

    fill_pattern(big, sizeof(big), 9);
    CHECK(write_data(hc, ps, big, sizeof(big)) == TENDRIL_OK);
    CHECK(sm.ports[0].tx_total == 14 + sizeof(big));
    CHECK(memcmp(sm.ports[0].tx + 14, big, sizeof(big)) == 0);

    // Without data, refused.
    CHECK(tendril_serial_write(ps->port, NULL, 4, op_done, &ops[0]) == TENDRIL_ERR_INVALID);
    CHECK(tendril_serial_write(ps->port, "x", 0, op_done, &ops[0]) == TENDRIL_ERR_INVALID);

    // No callback at all.
    CHECK(tendril_serial_write(ps->port, "quiet", 5, NULL, NULL) == TENDRIL_OK);
    fake_hc_run(hc, 50);
    CHECK(sm.ports[0].tx_total == 19 + sizeof(big));

    // The synchronous forms.
    CHECK(tendril_serial_write_sync(ps->port, "sync", 4) == TENDRIL_OK);
    CHECK(sm.ports[0].tx_total == 23 + sizeof(big));
    struct tendril_serial_config c = { 9600, 8, P_NONE, S_1, false };
    CHECK(tendril_serial_configure_sync(ps->port, &c) == TENDRIL_OK);
    CHECK(sm.ports[0].line.baud == 9600);
    c.rtscts = true;
    CHECK(tendril_serial_configure_sync(ps->port, &c) == TENDRIL_ERR_UNSUPPORTED);
    CHECK(tendril_serial_write_sync(ps->port, "", 0) == TENDRIL_ERR_INVALID);
    CHECK_MODEL();
out:
    stop(hc);
}

static void write_faults(void) {
    model_serial_init(&sm, MODEL_SERIAL_ACM, 0, FS);
    struct tendril_hc *hc = start();
    struct port_seen *ps = &seen.ports[0];
    struct op *w;
    if (!CHECK(ps->port != NULL)) {
        goto out;
    }
    // A stall halts the pipe, which is cleared for the next write.
    model_serial_fault_endpoint(&sm, 0x02, TENDRIL_ERR_STALL)->count = 1;
    CHECK(write_data(hc, ps, "bad", 3) == TENDRIL_ERR_STALL);
    CHECK(write_data(hc, ps, "good", 4) == TENDRIL_OK);
    CHECK(sm.ports[0].tx_count == 4 && memcmp(sm.ports[0].tx, "good", 4) == 0);
    CHECK(sm.device.halted == 0);
    model_serial_fault_endpoint(&sm, 0x02, TENDRIL_ERR_IO)->count = 1;
    CHECK(write_data(hc, ps, "lost", 4) == TENDRIL_ERR_IO);
    CHECK(write_data(hc, ps, "more", 4) == TENDRIL_OK);
    CHECK(sm.ports[0].tx_count == 8);

    // The clear failing for want of memory leaves the pipe halted: the next
    // write fails, and has it cleared again.
    model_serial_fault_endpoint(&sm, 0x02, TENDRIL_ERR_STALL)->count = 1;
    CHECK(async_write(ps, &w, "x1", 2) == TENDRIL_OK);
    glue_fail_alloc(1);
    CHECK(finish(hc, w) == TENDRIL_ERR_STALL);
    glue_fail_alloc(0);
    CHECK(async_write(ps, &w, "x2", 2) == TENDRIL_OK);
    CHECK(!w->done);
    CHECK(finish(hc, w) == TENDRIL_ERR_HALTED);
    CHECK(write_data(hc, ps, "x3", 2) == TENDRIL_OK);
    CHECK(sm.ports[0].tx_count == 10 && memcmp(sm.ports[0].tx + 8, "x3", 2) == 0);
    CHECK_MODEL();
out:
    stop(hc);
}

// Clears of a halt that keep failing are given up on, and the writes after
// them fail without one.
static void clear_give_up(void) {
    model_serial_init(&sm, MODEL_SERIAL_ACM, 0, FS);
    struct tendril_hc *hc = start();
    struct port_seen *ps = &seen.ports[0];
    struct op *w;
    if (!CHECK(ps->port != NULL)) {
        goto out;
    }
    model_rules_clear();
    model_rules[0] = (struct model_rule){
        &sm.device, 0x02, TENDRIL_REQ_CLEAR_FEATURE, 0, 0x02, 0, SIZE_MAX, TENDRIL_ERR_STALL,
        NULL, 0, 0
    };
    sm.device.intercept = model_rules_intercept;
    model_serial_fault_endpoint(&sm, 0x02, TENDRIL_ERR_STALL)->count = 1;
    for (size_t i = 0; i < 59; i++) {
        CHECK(tendril_serial_write(ps->port, "y", 1, NULL, NULL) == TENDRIL_OK);
    }
    CHECK(async_write(ps, &w, "z", 1) == TENDRIL_OK);
    CHECK(finish(hc, w) == TENDRIL_ERR_HALTED);
    CHECK(model_rules[0].seen == 51 && glue_logged("clearing a halt keeps failing"));
    CHECK(sm.ports[0].tx_count == 0);
    CHECK_MODEL();
out:
    sm.device.intercept = NULL;
    model_rules_clear();
    stop(hc);
}

// Receiving

static void receive_pause(void) {
    model_serial_init(&sm, MODEL_SERIAL_ACM, 0, FS);
    struct tendril_hc *hc = start();
    struct port_seen *ps = &seen.ports[0];
    static uint8_t data[3000];
    if (!CHECK(ps->port != NULL)) {
        goto out;
    }
    fill_pattern(data, sizeof(data), 7);
    fake_hc_run(hc, 50);
    // The two reads under way still bring theirs.
    tendril_serial_set_receive(ps->port, false);
    model_serial_receive(&sm, 0, data, 2000);
    fake_hc_run(hc, 200);
    CHECK(ps->rx_len == 512);
    fake_hc_run(hc, 200);
    CHECK(ps->rx_len == 512);
    tendril_serial_set_receive(ps->port, false);
    tendril_serial_set_receive(ps->port, true);
    fake_hc_run(hc, 200);
    CHECK(ps->rx_len == 2000);
    tendril_serial_set_receive(ps->port, true);

    // Paused from the callback.
    ps->pause_at = 2100;
    model_serial_receive(&sm, 0, data + 2000, 1000);
    fake_hc_run(hc, 200);
    CHECK(ps->rx_len == 2512);
    tendril_serial_set_receive(ps->port, true);
    fake_hc_run(hc, 200);
    CHECK(ps->rx_len == 3000 && memcmp(ps->rx, data, sizeof(data)) == 0);

    // A read retried while receiving is paused stays idle.
    model_serial_fault_endpoint(&sm, 0x81, TENDRIL_ERR_IO)->count = 1;
    model_serial_receive(&sm, 0, "r", 1);
    fake_hc_run(hc, 5);
    tendril_serial_set_receive(ps->port, false);
    fake_hc_run(hc, 100);
    CHECK(ps->rx_len == 3000);
    tendril_serial_set_receive(ps->port, true);
    fake_hc_run(hc, 100);
    CHECK(ps->rx_len == 3001 && ps->rx[3000] == 'r');
    CHECK_MODEL();
out:
    stop(hc);
}

static void receive_faults(void) {
    model_serial_init(&sm, MODEL_SERIAL_ACM, 0, FS);
    struct tendril_hc *hc = start();
    struct port_seen *ps = &seen.ports[0];
    if (!CHECK(ps->port != NULL)) {
        goto out;
    }
    // An error halts the pipe, which is cleared, and reading goes on.
    model_serial_fault_endpoint(&sm, 0x81, TENDRIL_ERR_IO)->count = 1;
    model_serial_receive(&sm, 0, "abc", 3);
    fake_hc_run(hc, 200);
    CHECK(ps->rx_len == 3 && memcmp(ps->rx, "abc", 3) == 0);
    model_serial_fault_endpoint(&sm, 0x81, TENDRIL_ERR_STALL)->count = 1;
    model_serial_receive(&sm, 0, "def", 3);
    fake_hc_run(hc, 200);
    CHECK(ps->rx_len == 6 && memcmp(ps->rx, "abcdef", 6) == 0);
    CHECK(sm.device.halted == 0);

    // An error that leaves the pipe as it is, and a transfer ending short.
    model_serial_fault_endpoint(&sm, 0x81, TENDRIL_ERR_PROTOCOL)->count = 1;
    model_serial_fault_endpoint(&sm, 0x81, TENDRIL_ERR_SHORT)->count = 1;
    model_serial_receive(&sm, 0, "!", 1);
    fake_hc_run(hc, 200);
    CHECK(ps->rx_len == 7 && ps->rx[6] == '!');

    // Empty packets, then data, in pieces.
    model_serial_fault_endpoint(&sm, 0x81, TENDRIL_OK)->count = 3;
    sm.ports[0].rx_chunk = 7;
    model_serial_receive(&sm, 0, "0123456789abcdefghij", 20);
    fake_hc_run(hc, 200);
    CHECK(ps->rx_len == 27 && memcmp(ps->rx + 7, "0123456789abcdefghij", 20) == 0);
    sm.ports[0].rx_chunk = 0;

    // The halt's clear failing for want of memory is tried again.
    model_serial_fault_endpoint(&sm, 0x81, TENDRIL_ERR_IO)->count = 1;
    model_serial_receive(&sm, 0, "ghi", 3);
    glue_fail_alloc(1);
    fake_hc_run(hc, 300);
    glue_fail_alloc(0);
    CHECK(ps->rx_len == 30 && memcmp(ps->rx + 27, "ghi", 3) == 0);

    // Errors that never end are given up on.
    model_serial_fault_endpoint(&sm, 0x81, TENDRIL_ERR_IO);
    fake_hc_run(hc, 5000);
    CHECK(glue_logged("receiving keeps failing"));
    CHECK_MODEL();
out:
    stop(hc);
}

static void interrupt_faults(void) {
    model_serial_init(&sm, MODEL_SERIAL_ACM, 0, FS);
    struct tendril_hc *hc = start();
    struct port_seen *ps = &seen.ports[0];
    if (!CHECK(ps->port != NULL)) {
        goto out;
    }
    model_serial_fault_endpoint(&sm, 0x83, TENDRIL_ERR_STALL)->count = 2;
    model_serial_status(&sm, 0, DCD);
    fake_hc_run(hc, 300);
    CHECK(ps->status == DCD);
    model_serial_fault_endpoint(&sm, 0x83, TENDRIL_ERR_PROTOCOL)->count = 1;
    model_serial_fault_endpoint(&sm, 0x83, TENDRIL_ERR_SHORT)->count = 1;
    model_serial_status(&sm, 0, RI);
    fake_hc_run(hc, 300);
    CHECK(ps->status == RI);
    // The halt's clear failing is tried again.
    model_serial_fault_endpoint(&sm, 0x83, TENDRIL_ERR_IO)->count = 1;
    model_serial_status(&sm, 0, DSR);
    glue_fail_alloc(1);
    fake_hc_run(hc, 300);
    glue_fail_alloc(0);
    CHECK(ps->status == DSR);
    // Errors that never end are given up on after 50 more.
    struct model_serial_fault *f = model_serial_fault_endpoint(&sm, 0x83, TENDRIL_ERR_IO);
    fake_hc_run(hc, 5000);
    CHECK(f->hits == 51);
    CHECK_MODEL();
out:
    stop(hc);
}

// Operations, failing and in order

static void line_restore(void) {
    model_serial_init(&sm, MODEL_SERIAL_FT232R, 0, FS);
    struct tendril_hc *hc = start();
    struct port_seen *ps = &seen.ports[0];
    struct op *a;
    struct op *b;
    if (!CHECK(ps->port != NULL)) {
        goto out;
    }
    // A request never answered times out, and the line goes back.
    model_serial_fault_request(&sm, 0x04, MODEL_PENDING)->count = 1;
    CHECK(configure(hc, ps, 9600, 7, P_EVEN, S_1, false) == TENDRIL_ERR_TIMEOUT);
    model_serial_clear_log(&sm);
    CHECK(set_break(hc, ps, true) == TENDRIL_OK);
    EXPECT_REQUEST(0x04, 0x4008, 0);
    CHECK(sm.log_count == 1);
    CHECK(set_break(hc, ps, false) == TENDRIL_OK);

    // A stall, the same.
    model_serial_fault_request(&sm, 0x04, TENDRIL_ERR_STALL)->count = 1;
    CHECK(configure(hc, ps, 9600, 7, P_EVEN, S_1, false) == TENDRIL_ERR_STALL);
    CHECK(set_break(hc, ps, true) == TENDRIL_OK);
    EXPECT_REQUEST(0x04, 0x4008, 0);
    CHECK(set_break(hc, ps, false) == TENDRIL_OK);

    // A change failing after another was asked for leaves the later one.
    model_serial_fault_request(&sm, 0x03, TENDRIL_ERR_STALL)->count = 1;
    CHECK(async_configure(ps, &a, 9600, 7, P_EVEN, S_1, false) == TENDRIL_OK);
    CHECK(async_configure(ps, &b, 19200, 8, P_ODD, S_1, false) == TENDRIL_OK);
    CHECK(finish(hc, b) == TENDRIL_OK && a->status == TENDRIL_ERR_STALL);
    CHECK(a->order < b->order);
    CHECK(set_break(hc, ps, true) == TENDRIL_OK);
    EXPECT_REQUEST(0x04, 0x4108, 0);
    CHECK(set_break(hc, ps, false) == TENDRIL_OK);

    // The later failing goes back to the earlier.
    struct model_serial_fault *f = model_serial_fault_request(&sm, 0x04, TENDRIL_ERR_STALL);
    f->skip = 1;
    f->count = 1;
    CHECK(async_configure(ps, &a, 9600, 7, P_EVEN, S_1, false) == TENDRIL_OK);
    CHECK(async_configure(ps, &b, 9600, 8, P_ODD, S_2, false) == TENDRIL_OK);
    CHECK(finish(hc, b) == TENDRIL_ERR_STALL && a->status == TENDRIL_OK);
    CHECK(set_break(hc, ps, true) == TENDRIL_OK);
    EXPECT_REQUEST(0x04, 0x4207, 0);

    // Both failing go back to the line the device took last.
    CHECK(set_break(hc, ps, false) == TENDRIL_OK);
    model_serial_fault_request(&sm, 0x04, TENDRIL_ERR_STALL)->count = 2;
    CHECK(async_configure(ps, &a, 9600, 8, P_ODD, S_2, false) == TENDRIL_OK);
    CHECK(async_configure(ps, &b, 9600, 8, P_MARK, S_1, false) == TENDRIL_OK);
    CHECK(finish(hc, b) == TENDRIL_ERR_STALL && a->status == TENDRIL_ERR_STALL);
    CHECK(set_break(hc, ps, true) == TENDRIL_OK);
    EXPECT_REQUEST(0x04, 0x4207, 0);
    CHECK(inside == 0);
    CHECK_MODEL();
out:
    stop(hc);
}

static void ops_order(void) {
    model_serial_init(&sm, MODEL_SERIAL_FT232R, 0, FS);
    struct tendril_hc *hc = start();
    struct port_seen *ps = &seen.ports[0];
    struct op *c;
    struct op *l;
    struct op *b;
    struct op *w;
    if (!CHECK(ps->port != NULL)) {
        goto out;
    }
    model_serial_clear_log(&sm);
    CHECK(async_configure(ps, &c, 9600, 8, P_NONE, S_2, false) == TENDRIL_OK);
    CHECK(async_lines(ps, &l, false, true) == TENDRIL_OK);
    CHECK(async_break(ps, &b, true) == TENDRIL_OK);
    CHECK(async_write(ps, &w, "w", 1) == TENDRIL_OK);
    CHECK(!c->done && !l->done && !b->done && !w->done);
    CHECK(finish(hc, b) == TENDRIL_OK);
    CHECK(c->status == TENDRIL_OK && l->status == TENDRIL_OK && w->done);
    CHECK(c->order < l->order && l->order < b->order);
    static const struct want sent[] = {
        { 0x40, 0x03, 0x4138, 0x0000 },
        { 0x40, 0x04, 0x1008, 0x0000 },
        { 0x40, 0x02, 0x0000, 0x0000 },
        { 0x40, 0x01, 0x0302, 0x0000 },
        { 0x40, 0x04, 0x5008, 0x0000 }
    };
    EXPECT_LOG(0, ANY, sent);
    // A null callback is allowed.
    CHECK(tendril_serial_set_lines(ps->port, true, true, NULL, NULL) == TENDRIL_OK);
    CHECK(tendril_serial_set_break(ps->port, false, NULL, NULL) == TENDRIL_OK);
    fake_hc_run(hc, 50);
    CHECK(sm.ports[0].dtr && !sm.ports[0].brk);
    CHECK_MODEL();
out:
    stop(hc);
}

static void no_memory(void) {
    model_serial_init(&sm, MODEL_SERIAL_FT232R, 0, FS);
    struct tendril_hc *hc = start();
    struct port_seen *ps = &seen.ports[0];
    if (!CHECK(ps->port != NULL)) {
        goto out;
    }
    model_serial_clear_log(&sm);
    glue_fail_alloc(1);
    CHECK(configure(hc, ps, 9600, 7, P_EVEN, S_1, false) == TENDRIL_ERR_NO_MEMORY);
    glue_fail_alloc(1);
    CHECK(set_lines(hc, ps, false, false) == TENDRIL_ERR_NO_MEMORY);
    glue_fail_alloc(1);
    CHECK(set_break(hc, ps, true) == TENDRIL_ERR_NO_MEMORY);
    glue_fail_alloc(1);
    CHECK(write_data(hc, ps, "x", 1) == TENDRIL_ERR_NO_MEMORY);
    glue_fail_alloc(0);
    CHECK(sm.log_count == 0);
    // The line stayed as it was.
    CHECK(set_break(hc, ps, true) == TENDRIL_OK);
    EXPECT_REQUEST(0x04, 0x4008, 0);
    CHECK_MODEL();
out:
    stop(hc);
}

struct sweep {
    int chip;
    int speed;
    uint32_t flags;
};

// Each allocation of a plug, a few seconds, and an unplug failing in turn,
// which must leave nothing behind.
static void sweep_allocations(const struct sweep *chips, size_t count) {
    char what[80];
    for (size_t c = 0; c < count; c++) {
        for (size_t n = 1; n <= 120; n++) {
            model_serial_init(&sm, chips[c].chip, chips[c].flags, chips[c].speed);
            model_serial_receive(&sm, 0, "sweep", 5);
            memset(&seen, 0, sizeof(struct seen));
            tendril_serial_register(&callbacks);
            struct tendril_hc *hc = fake_hc_add(1);
            if (!CHECK(hc != NULL)) {
                return;
            }
            glue_fail_alloc(n);
            fake_hc_plug(hc, 1, &sm.device);
            (void)fake_hc_settle(hc, 20000);
            if (seen.ports[0].port != NULL) {
                (void)tendril_serial_write(seen.ports[0].port, "w", 1, NULL, NULL);
            }
            fake_hc_run(hc, 600);
            fake_hc_plug(hc, 1, NULL);
            fake_hc_run(hc, 200);
            glue_fail_alloc(0);
            fake_hc_remove(hc);
            snprintf(what, sizeof(what), "chip %d, allocation %zu failing", chips[c].chip, n);
            check_true(seen.attaches == seen.detaches, what, __FILE__, __LINE__);
            check_true(glue_outstanding() == 0, what, __FILE__, __LINE__);
        }
    }
}

static void alloc_sweep(void) {
    static const struct sweep chips[] = {
        { MODEL_SERIAL_FT232R, FS, 0 },
        { MODEL_SERIAL_PL2303_TA, FS, 0 },
        { MODEL_SERIAL_CH341, FS, 0 },
        { MODEL_SERIAL_CP2102, FS, 0 }
    };
    sweep_allocations(chips, sizeof(chips) / sizeof(struct sweep));
}

// Devices of several interfaces, and data endpoints in an alternate setting.
static void alloc_sweep_multi(void) {
    static const struct sweep chips[] = {
        { MODEL_SERIAL_ACM, FS, 0 },
        { MODEL_SERIAL_ACM, FS, F_ALT },
        { MODEL_SERIAL_FT2232H, HS, 0 },
        { MODEL_SERIAL_CH343, FS, 0 },
        { MODEL_SERIAL_CP2105, FS, 0 }
    };
    sweep_allocations(chips, sizeof(chips) / sizeof(struct sweep));
}

// Setting up

static void setup_faults(void) {
    // Setting up carries on past a request that fails.
    model_serial_init(&sm, MODEL_SERIAL_FT232R, 0, FS);
    model_serial_fault_request(&sm, 0x09, TENDRIL_ERR_STALL)->count = 1;
    struct tendril_hc *hc = start();
    CHECK(seen.attaches == 1);
    CHECK(model_serial_count(&sm, 0x01) == 1 && sm.ports[0].latency == 16);
    CHECK(glue_warnings() == 0);
    CHECK_MODEL();
    stop(hc);

    // A request never answered holds the port up until it times out.
    model_serial_init(&sm, MODEL_SERIAL_CH341, 0, FS);
    model_serial_fault_request(&sm, 0x5f, MODEL_PENDING)->hold_ms = 6000;
    memset(&seen, 0, sizeof(struct seen));
    tendril_serial_register(&callbacks);
    hc = fake_hc_add(1);
    fake_hc_plug(hc, 1, &sm.device);
    CHECK(!fake_hc_settle(hc, 2000));
    CHECK(seen.attaches == 0);
    CHECK(fake_hc_settle(hc, 10000));
    CHECK(seen.attaches == 1);
    EXPECT_LOG(0, ANY, ch341_setup);
    stop(hc);

    // Unplugged while being set up: neither attached nor detached.
    model_serial_init(&sm, MODEL_SERIAL_CP2102, 0, FS);
    model_serial_fault_request(&sm, 0x00, MODEL_PENDING);
    memset(&seen, 0, sizeof(struct seen));
    hc = fake_hc_add(1);
    fake_hc_plug(hc, 1, &sm.device);
    fake_hc_run(hc, 1000);
    CHECK(seen.attaches == 0);
    unplug(hc);
    CHECK(seen.attaches == 0 && seen.detaches == 0);
    fake_hc_remove(hc);

    // No data endpoints: claimed, but never attached, and no bar to
    // suspending.
    model_serial_init(&sm, MODEL_SERIAL_CP2102, F_NO_OUT, FS);
    hc = start();
    CHECK(seen.attaches == 0 && glue_logged("no data endpoints"));
    struct tendril_device *dev = tendril_hc_port_device(hc, 1);
    struct op s = { 0 };
    struct op r = { 0 };
    if (CHECK(dev != NULL)) {
        CHECK(tendril_device_suspend(dev, false, op_done, &s) == TENDRIL_OK);
        CHECK(finish(hc, &s) == TENDRIL_OK);
        CHECK(tendril_device_resume(dev, op_done, &r) == TENDRIL_OK);
        CHECK(finish(hc, &r) == TENDRIL_OK);
    }
    stop(hc);
}

// Unplugging and failing

static void unplug_queued(void) {
    model_serial_init(&sm, MODEL_SERIAL_FT232R, 0, FS);
    struct tendril_hc *hc = start();
    struct port_seen *ps = &seen.ports[0];
    struct op *c;
    struct op *l;
    struct op *b;
    struct op *w1;
    struct op *w2;
    if (!CHECK(ps->port != NULL)) {
        goto out;
    }
    model_serial_fault_request(&sm, 0x03, MODEL_PENDING)->count = 1;
    model_serial_fault_endpoint(&sm, 0x02, MODEL_PENDING);
    CHECK(async_configure(ps, &c, 9600, 8, P_NONE, S_1, false) == TENDRIL_OK);
    l = op_begin(ps);
    int st = tendril_serial_set_lines(ps->port, false, false, op_done_then_call, l);
    CHECK(issued(ps, st) == TENDRIL_OK);
    CHECK(async_break(ps, &b, true) == TENDRIL_OK);
    CHECK(async_write(ps, &w1, "first", 5) == TENDRIL_OK);
    CHECK(async_write(ps, &w2, "second", 6) == TENDRIL_OK);
    fake_hc_run(hc, 100);
    CHECK(!c->done && !l->done && !b->done && !w1->done && !w2->done);
    memset(after_gone, 0, sizeof(after_gone));
    unplug(hc);
    for (size_t i = 0; i < 4; i++) {
        CHECK(after_gone[i] == TENDRIL_ERR_NO_DEVICE);
    }
    CHECK(seen.detaches == 1 && ps->detached);
    CHECK(c->done && l->done && b->done && w1->done && w2->done);
    // Those under way may fail on the bus first.
    CHECK(c->status == TENDRIL_ERR_IO || c->status == TENDRIL_ERR_NO_DEVICE);
    CHECK(w1->status == TENDRIL_ERR_IO || w1->status == TENDRIL_ERR_NO_DEVICE);
    CHECK(l->status == TENDRIL_ERR_NO_DEVICE && b->status == TENDRIL_ERR_NO_DEVICE);
    CHECK(w2->status == TENDRIL_ERR_NO_DEVICE);
    CHECK(c->calls == 1 && l->calls == 1 && w2->calls == 1);
out:
    stop(hc);
}

static void hc_failure(void) {
    model_serial_init(&sm, MODEL_SERIAL_ACM, 0, FS);
    struct tendril_hc *hc = start();
    struct port_seen *ps = &seen.ports[0];
    struct op *c;
    struct op *l;
    struct op *w1;
    struct op *w2;
    if (!CHECK(ps->port != NULL)) {
        goto out;
    }
    model_serial_fault_request(&sm, 0x20, MODEL_PENDING)->count = 1;
    model_serial_fault_endpoint(&sm, 0x02, MODEL_PENDING)->hold_ms = 2000;
    CHECK(async_configure(ps, &c, 9600, 8, P_NONE, S_1, false) == TENDRIL_OK);
    CHECK(async_lines(ps, &l, false, false) == TENDRIL_OK);
    CHECK(async_write(ps, &w1, "first", 5) == TENDRIL_OK);
    CHECK(async_write(ps, &w2, "second", 6) == TENDRIL_OK);
    fake_hc_run(hc, 100);
    fake_hc_fail(hc);
    fake_hc_run(hc, 100);
    CHECK(seen.detaches == 1 && ps->detached);
    CHECK(c->status == TENDRIL_ERR_NO_DEVICE && l->status == TENDRIL_ERR_NO_DEVICE);
    CHECK(w1->status == TENDRIL_ERR_NO_DEVICE && w2->status == TENDRIL_ERR_NO_DEVICE);
    // The controller is started again, and the adapter with it.
    CHECK(fake_hc_settle(hc, 20000));
    CHECK(seen.attaches == 2);
    if (seen.ports[1].port != NULL) {
        CHECK(write_data(hc, &seen.ports[1], "again", 5) == TENDRIL_OK);
    }
out:
    stop(hc);
}

static void hc_failure_busy(void) {
    // The controller fails in the poll that completes the transfers under way,
    // whose callbacks then find it gone, as does the retry timer that an error
    // on one endpoint or the other armed.
    static const uint8_t failing[] = { 0x83, 0x81 };
    for (size_t i = 0; i < 2; i++) {
        model_serial_init(&sm, MODEL_SERIAL_ACM, 0, FS);
        struct tendril_hc *hc = start();
        struct port_seen *ps = &seen.ports[0];
        struct op *c1;
        struct op *c2;
        struct op *w1;
        struct op *w2;
        if (!CHECK(ps->port != NULL)) {
            stop(hc);
            continue;
        }
        model_serial_fault_endpoint(&sm, failing[i], TENDRIL_ERR_IO)->count = 1;
        model_serial_status(&sm, 0, DCD);
        model_serial_receive(&sm, 0, "e", 1);
        fake_hc_run(hc, 5);
        model_serial_receive(&sm, 0, "x", 1);
        model_serial_status(&sm, 0, DSR);
        CHECK(async_configure(ps, &c1, 9600, 8, P_NONE, S_1, false) == TENDRIL_OK);
        CHECK(async_configure(ps, &c2, 19200, 8, P_NONE, S_1, false) == TENDRIL_OK);
        CHECK(async_write(ps, &w1, "first", 5) == TENDRIL_OK);
        CHECK(async_write(ps, &w2, "second", 6) == TENDRIL_OK);
        fake_hc_fail(hc);
        glue_set_now(glue_time() + (uint64_t)50 * 1000000);
        fake_hc_run(hc, 200);
        CHECK(seen.detaches == 1);
        CHECK(c1->done && c2->done && w1->done && w2->done);
        CHECK(c2->status == TENDRIL_ERR_NO_DEVICE && w2->status == TENDRIL_ERR_NO_DEVICE);
        CHECK(fake_hc_settle(hc, 20000));
        stop(hc);
    }
}

static void config_change(void) {
    // Operations asked for while the device changes configuration fail, and
    // are reported from the poll.
    model_serial_init(&sm, MODEL_SERIAL_ACM, 0, FS);
    struct tendril_hc *hc = start();
    struct port_seen *ps = &seen.ports[0];
    struct op *c;
    struct op *w;
    struct op cfg = { 0 };
    if (!CHECK(ps->port != NULL)) {
        goto out;
    }
    struct tendril_device *dev = tendril_serial_device(ps->port);
    CHECK(tendril_device_set_configuration(dev, 1, op_done, &cfg) == TENDRIL_OK);
    CHECK(async_configure(ps, &c, 9600, 8, P_NONE, S_1, false) == TENDRIL_OK);
    CHECK(async_write(ps, &w, "w", 1) == TENDRIL_OK);
    CHECK(!c->done && !w->done);
    CHECK(fake_hc_settle(hc, 20000));
    CHECK(cfg.done && cfg.status == TENDRIL_OK);
    CHECK(c->done && c->status == TENDRIL_ERR_BUSY);
    CHECK(w->done && w->status == TENDRIL_ERR_BUSY);
    CHECK(seen.attaches == 2 && seen.detaches == 1);
    CHECK(inside == 0);
out:
    stop(hc);
}

// Suspending

static void suspend_resume(void) {
    model_serial_init(&sm, MODEL_SERIAL_FT232R, 0, FS);
    struct tendril_hc *hc = start();
    struct port_seen *ps = &seen.ports[0];
    struct op s = { 0 };
    struct op r = { 0 };
    struct op *c;
    struct op *w;
    if (!CHECK(ps->port != NULL)) {
        goto out;
    }
    struct tendril_device *dev = tendril_serial_device(ps->port);
    CHECK(tendril_device_suspend(dev, false, op_done, &s) == TENDRIL_OK);
    CHECK(finish(hc, &s) == TENDRIL_OK);
    CHECK(tendril_device_suspended(dev));
    // Nothing is read, sent, or written until the device is back.
    model_serial_clear_log(&sm);
    model_serial_receive(&sm, 0, "zz", 2);
    CHECK(async_configure(ps, &c, 9600, 7, P_EVEN, S_1, false) == TENDRIL_OK);
    CHECK(async_write(ps, &w, "late", 4) == TENDRIL_OK);
    tendril_serial_set_receive(ps->port, false);
    tendril_serial_set_receive(ps->port, true);
    tendril_serial_set_receive(ps->port, false);
    fake_hc_run(hc, 300);
    CHECK(!c->done && !w->done && ps->rx_len == 0 && sm.log_count == 0);
    CHECK(tendril_device_resume(dev, op_done, &r) == TENDRIL_OK);
    CHECK(finish(hc, &r) == TENDRIL_OK);
    CHECK(finish(hc, c) == TENDRIL_OK && finish(hc, w) == TENDRIL_OK);
    // Still paused after the resume.
    fake_hc_run(hc, 100);
    CHECK(ps->rx_len == 0 && sm.ports[0].tx_count == 4);
    tendril_serial_set_receive(ps->port, true);
    fake_hc_run(hc, 100);
    CHECK(ps->rx_len == 2);
    CHECK(line_is(0, 9600, 7, P_EVEN, S_1, false));

    // Refused while writing, or while changing settings.
    model_serial_fault_endpoint(&sm, 0x02, MODEL_PENDING);
    CHECK(async_write(ps, &w, "held", 4) == TENDRIL_OK);
    fake_hc_run(hc, 50);
    CHECK(tendril_device_suspend(dev, false, NULL, NULL) == TENDRIL_ERR_BUSY);
    model_serial_clear_faults(&sm);
    CHECK(finish(hc, w) == TENDRIL_OK);
    model_serial_fault_request(&sm, 0x03, MODEL_PENDING);
    CHECK(async_configure(ps, &c, 19200, 8, P_NONE, S_1, false) == TENDRIL_OK);
    fake_hc_run(hc, 50);
    CHECK(tendril_device_suspend(dev, false, NULL, NULL) == TENDRIL_ERR_BUSY);
    model_serial_clear_faults(&sm);
    CHECK(finish(hc, c) == TENDRIL_OK);

    // Unplugged while suspended, with work waiting.
    memset(&s, 0, sizeof(struct op));
    CHECK(tendril_device_suspend(dev, false, op_done, &s) == TENDRIL_OK);
    CHECK(finish(hc, &s) == TENDRIL_OK);
    CHECK(async_configure(ps, &c, 9600, 8, P_NONE, S_1, false) == TENDRIL_OK);
    CHECK(async_write(ps, &w, "gone", 4) == TENDRIL_OK);
    unplug(hc);
    CHECK(c->status == TENDRIL_ERR_NO_DEVICE && w->status == TENDRIL_ERR_NO_DEVICE);
    CHECK(seen.detaches == 1);
    CHECK_MODEL();
out:
    stop(hc);
}

static void suspend_cp210x(void) {
    model_serial_init(&sm, MODEL_SERIAL_CP2102, 0, FS);
    struct tendril_hc *hc = start();
    struct port_seen *ps = &seen.ports[0];
    struct op s = { 0 };
    struct op r = { 0 };
    if (!CHECK(ps->port != NULL)) {
        goto out;
    }
    struct tendril_device *dev = tendril_serial_device(ps->port);
    fake_hc_run(hc, 600);
    CHECK(tendril_device_suspend(dev, false, op_done, &s) == TENDRIL_OK);
    CHECK(finish(hc, &s) == TENDRIL_OK);
    // No modem status polls while suspended.
    size_t polls = model_serial_count(&sm, 0x08);
    model_serial_status(&sm, 0, DCD);
    fake_hc_run(hc, 1000);
    CHECK(model_serial_count(&sm, 0x08) == polls && ps->statuses == 0);
    CHECK(tendril_device_resume(dev, op_done, &r) == TENDRIL_OK);
    CHECK(finish(hc, &r) == TENDRIL_OK);
    fake_hc_run(hc, 600);
    CHECK(ps->statuses == 1 && ps->status == DCD);
    CHECK(model_serial_count(&sm, 0x08) > polls);
    CHECK_MODEL();
out:
    stop(hc);
}

static void suspend_system(void) {
    model_serial_init(&sm, MODEL_SERIAL_CH341, 0, FS);
    struct tendril_hc *hc = start();
    struct port_seen *ps = &seen.ports[0];
    if (!CHECK(ps->port != NULL)) {
        goto out;
    }
    CHECK(tendril_hc_suspend(hc, false) == TENDRIL_OK);
    model_serial_receive(&sm, 0, "wake", 4);
    model_serial_status(&sm, 0, CTS);
    CHECK(tendril_hc_resume(hc) == TENDRIL_OK);
    CHECK(fake_hc_settle(hc, 20000));
    fake_hc_run(hc, 100);
    if (seen.ports[0].port != NULL) {
        CHECK(ps->rx_len == 4 && ps->status == CTS);
        CHECK(write_data(hc, ps, "up", 2) == TENDRIL_OK);
    }
    CHECK_MODEL();
out:
    stop(hc);
}

// Embedders

// A driver that never lets the interface beside the function be suspended.
static bool refusing;

static bool refuser_probe(struct tendril_interface *intf) {
    return refusing
        && tendril_interface_descriptor(intf)->interface_class == TENDRIL_CLASS_VENDOR;
}

static bool refuser_suspend(struct tendril_interface *intf) {
    (void)intf;
    return false;
}

static struct tendril_driver refuser = {
    .name = "refuser",
    .probe = refuser_probe,
    .suspend = refuser_suspend
};

// The port, asked first, is resumed with its reads still in flight.
static void suspend_refused(void) {
    model_serial_init(&sm, MODEL_SERIAL_ACM, MODEL_SERIAL_EXTRA_AFTER, FS);
    refusing = true;
    tendril_driver_register(&refuser);
    struct tendril_hc *hc = start();
    struct port_seen *ps = &seen.ports[0];
    struct op s = { 0 };
    if (CHECK(ps->port != NULL)) {
        struct tendril_device *dev = tendril_serial_device(ps->port);
        CHECK(tendril_device_suspend(dev, false, op_done, &s) == TENDRIL_ERR_BUSY);
        model_serial_receive(&sm, 0, "hello", 5);
        fake_hc_run(hc, 100);
        CHECK(ps->rx_len == 5);
    }
    stop(hc);
    refusing = false;
}

static void bare_callbacks(void) {
    // An embedder taking neither data nor status.
    static const struct tendril_serial_callbacks bare = {
        .attach = on_attach,
        .detach = on_detach
    };
    model_serial_init(&sm, MODEL_SERIAL_PL2303_HX, 0, FS);
    model_serial_receive(&sm, 0, "ignored", 7);
    model_serial_status(&sm, 0, DCD | BRK);
    struct tendril_hc *hc = start_with(&bare);
    struct port_seen *ps = &seen.ports[0];
    if (!CHECK(ps->port != NULL)) {
        goto out;
    }
    fake_hc_run(hc, 100);
    CHECK(sm.ports[0].rx_count == 0 && ps->rx_len == 0);
    CHECK(tendril_serial_status(ps->port) == DCD);
    tendril_serial_set_user(ps->port, NULL);
    CHECK(tendril_serial_user(ps->port) == NULL);
    tendril_serial_set_user(ps->port, ps);
    CHECK_MODEL();
out:
    stop(hc);
}

// Layouts and statuses

static void acm_neighbours(void) {
    // Without Call Management and Union descriptors, a neighbour of the CDC
    // data class but of another subclass is no data interface, and of two data
    // interfaces, the one after is taken.
    model_serial_init(&sm, MODEL_SERIAL_ACM, F_BEFORE | F_NO_CM | F_NO_UNION, FS);
    model_serial_set_extra(&sm, TENDRIL_CLASS_CDC_DATA, 1);
    struct tendril_hc *hc = start();
    CHECK(seen.attaches == 1 && port_on(2) != NULL);
    CHECK_MODEL();
    stop(hc);
    model_serial_init(&sm, MODEL_SERIAL_ACM, F_DATA_FIRST | F_AFTER | F_NO_CM | F_NO_UNION, FS);
    model_serial_set_extra(&sm, TENDRIL_CLASS_CDC_DATA, 0);
    hc = start();
    CHECK(seen.attaches == 0 && glue_logged("no data endpoints"));
    stop(hc);
}

static void odd_statuses(void) {
    // Statuses a controller may give: a control request and transfers ending
    // short, then a request failing as if the device were gone, which stops
    // the port while the device is still there.
    model_serial_init(&sm, MODEL_SERIAL_ACM, 0, FS);
    struct tendril_hc *hc = start();
    struct port_seen *ps = &seen.ports[0];
    struct op s = { 0 };
    struct op r = { 0 };
    if (!CHECK(ps->port != NULL)) {
        goto out;
    }
    model_serial_fault_request(&sm, 0x20, TENDRIL_ERR_SHORT)->count = 1;
    CHECK(configure(hc, ps, 9600, 8, P_NONE, S_1, false) == TENDRIL_OK);
    model_serial_fault_request(&sm, 0x22, TENDRIL_ERR_NO_DEVICE)->count = 1;
    CHECK(set_lines(hc, ps, false, false) == TENDRIL_ERR_NO_DEVICE);
    // What completes from then on is dropped, and calls fail.
    model_serial_receive(&sm, 0, "late", 4);
    model_serial_status(&sm, 0, DSR);
    fake_hc_run(hc, 100);
    CHECK(ps->rx_len == 0 && ps->statuses == 0);
    CHECK(tendril_serial_set_break(ps->port, true, NULL, NULL) == TENDRIL_ERR_NO_DEVICE);
    tendril_serial_set_receive(ps->port, true);
    struct tendril_device *dev = tendril_serial_device(ps->port);
    CHECK(tendril_device_suspend(dev, false, op_done, &s) == TENDRIL_OK);
    CHECK(finish(hc, &s) == TENDRIL_OK);
    CHECK(tendril_device_resume(dev, op_done, &r) == TENDRIL_OK);
    CHECK(finish(hc, &r) == TENDRIL_OK);
    CHECK_MODEL();
out:
    stop(hc);
}

static void pl2303_layouts(void) {
    // Without data endpoints, and with a second interface of its own.
    model_serial_init(&sm, MODEL_SERIAL_PL2303_HX, F_NO_OUT, FS);
    struct tendril_hc *hc = start();
    CHECK(seen.attaches == 0 && glue_logged("no data endpoints"));
    stop(hc);
    model_serial_init(&sm, MODEL_SERIAL_PL2303_HX, F_AFTER, FS);
    hc = start();
    CHECK(seen.attaches == 1 && port_on(0) != NULL);
    CHECK(glue_logged("no data endpoints"));
    CHECK_MODEL();
    stop(hc);
    // The probe left unanswered until the controller fails.
    model_serial_init(&sm, MODEL_SERIAL_PL2303_TB, 0, FS);
    model_serial_fault_request(&sm, 0x01, MODEL_PENDING)->value = 0x8080;
    memset(&seen, 0, sizeof(struct seen));
    tendril_serial_register(&callbacks);
    hc = fake_hc_add(1);
    fake_hc_plug(hc, 1, &sm.device);
    CHECK(fake_hc_run_until(hc, model_holding, &sm, 5000));
    fake_hc_fail(hc);
    fake_hc_run(hc, 100);
    CHECK(seen.attaches == 0);
    stop(hc);
}

static void ftdi_high_numbers(void) {
    // Interfaces numbered from 8, past the JTAG table's reach.
    model_serial_init(&sm, MODEL_SERIAL_FT232R, F_HIGH, FS);
    struct tendril_hc *hc = start();
    CHECK(seen.attaches == 1 && port_on(8) != NULL);
    if (port_on(8) != NULL) {
        CHECK(write_data(hc, port_on(8), "8", 1) == TENDRIL_OK);
    }
    CHECK_MODEL();
    stop(hc);
}

static void dma_failures(void) {
    // Buffers the controller cannot take as they lie, where no bounce buffer
    // can be had: reads, the interrupt, and the modem status poll's timer go
    // again, and a write fails.
    model_serial_init(&sm, MODEL_SERIAL_ACM, 0, FS);
    struct tendril_hc *hc = start();
    struct port_seen *ps = &seen.ports[0];
    struct op *w;
    if (CHECK(ps->port != NULL)) {
        glue_map_split(8);
        glue_fail_alloc(1);
        model_serial_receive(&sm, 0, "first", 5);
        fake_hc_run(hc, 10);
        glue_fail_alloc(1);
        model_serial_status(&sm, 0, DCD);
        fake_hc_run(hc, 10);
        // The write's own allocation, then its bounce buffer's.
        glue_fail_alloc(2);
        CHECK(async_write(ps, &w, "a write that crosses", 20) == TENDRIL_OK);
        CHECK(!w->done);
        CHECK(finish(hc, w) == TENDRIL_ERR_NO_MEMORY);
        glue_fail_alloc(0);
        model_serial_receive(&sm, 0, "second", 6);
        model_serial_status(&sm, 0, DSR);
        fake_hc_run(hc, 100);
        CHECK(ps->rx_len == 11 && memcmp(ps->rx, "firstsecond", 11) == 0);
        CHECK(ps->status == DSR);
        CHECK(write_data(hc, ps, "a write that crosses", 20) == TENDRIL_OK);
        glue_map_split(0);
    }
    CHECK_MODEL();
    stop(hc);

    model_serial_init(&sm, MODEL_SERIAL_CP2102, 0, FS);
    hc = start();
    ps = &seen.ports[0];
    if (CHECK(ps->port != NULL)) {
        glue_map_split(8);
        model_serial_fault_endpoint(&sm, 0x81, TENDRIL_ERR_IO)->count = 1;
        fake_hc_run(hc, 5);
        glue_fail_alloc(1);
        fake_hc_run(hc, 30);
        glue_fail_alloc(0);
        model_serial_receive(&sm, 0, "late", 4);
        fake_hc_run(hc, 100);
        CHECK(ps->rx_len == 4);
        glue_map_split(0);
    }
    CHECK_MODEL();
    stop(hc);
}

static void suspend_busy(void) {
    // Refused while being set up, with operations queued, and with a write
    // waiting for a halt's clear.
    model_serial_init(&sm, MODEL_SERIAL_ACM, 0, FS);
    model_serial_fault_request(&sm, 0x20, MODEL_PENDING);
    memset(&seen, 0, sizeof(struct seen));
    tendril_serial_register(&callbacks);
    struct tendril_hc *hc = fake_hc_add(1);
    struct port_seen *ps = &seen.ports[0];
    struct tendril_device *dev;
    struct op *a;
    struct op *b;
    struct op s = { 0 };
    struct op r = { 0 };
    fake_hc_plug(hc, 1, &sm.device);
    CHECK(fake_hc_run_until(hc, model_holding, &sm, 5000));
    dev = tendril_hc_port_device(hc, 1);
    if (CHECK(dev != NULL)) {
        CHECK(tendril_device_suspend(dev, false, NULL, NULL) == TENDRIL_ERR_BUSY);
    }
    model_serial_clear_faults(&sm);
    CHECK(fake_hc_settle(hc, 20000));
    if (!CHECK(ps->port != NULL)) {
        goto out;
    }
    model_serial_fault_request(&sm, 0x20, MODEL_PENDING);
    CHECK(async_configure(ps, &a, 9600, 8, P_NONE, S_1, false) == TENDRIL_OK);
    CHECK(async_configure(ps, &b, 19200, 8, P_NONE, S_1, false) == TENDRIL_OK);
    fake_hc_run(hc, 20);
    CHECK(tendril_device_suspend(dev, false, NULL, NULL) == TENDRIL_ERR_BUSY);
    model_serial_clear_faults(&sm);
    CHECK(finish(hc, b) == TENDRIL_OK && a->status == TENDRIL_OK);
    model_serial_fault_endpoint(&sm, 0x02, TENDRIL_ERR_STALL)->count = 1;
    CHECK(async_write(ps, &a, "a", 1) == TENDRIL_OK);
    CHECK(finish(hc, a) == TENDRIL_ERR_STALL);
    CHECK(async_write(ps, &b, "b", 1) == TENDRIL_OK);
    CHECK(tendril_device_suspend(dev, false, NULL, NULL) == TENDRIL_ERR_BUSY);
    CHECK(finish(hc, b) == TENDRIL_OK);
    CHECK_MODEL();
    stop(hc);

    // A CP210x's modem status poll may be under way, and fails as if the
    // device were gone: the port is resumed stopped.
    model_serial_init(&sm, MODEL_SERIAL_CP2102, 0, FS);
    hc = start();
    ps = &seen.ports[0];
    if (!CHECK(ps->port != NULL)) {
        goto out;
    }
    struct model_serial_fault *f = model_serial_fault_request(&sm, 0x08, MODEL_PENDING);
    f->hold_ms = 100;
    f->then = TENDRIL_ERR_NO_DEVICE;
    CHECK(fake_hc_run_until(hc, model_holding, &sm, 5000));
    dev = tendril_serial_device(ps->port);
    CHECK(tendril_device_suspend(dev, false, op_done, &s) == TENDRIL_OK);
    CHECK(finish(hc, &s) == TENDRIL_OK);
    CHECK(tendril_device_resume(dev, op_done, &r) == TENDRIL_OK);
    CHECK(finish(hc, &r) == TENDRIL_OK);
    CHECK(tendril_serial_write(ps->port, "x", 1, NULL, NULL) == TENDRIL_ERR_NO_DEVICE);
out:
    stop(hc);
}

static size_t quiet_bytes;

static void quiet_receive(struct tendril_serial *port, const uint8_t *data, size_t len) {
    (void)port;
    (void)data;
    quiet_bytes += len;
}

static void silent_callbacks(void) {
    // An embedder told of neither attach nor detach.
    static const struct tendril_serial_callbacks quiet = {
        .receive = quiet_receive
    };
    model_serial_init(&sm, MODEL_SERIAL_CH341, 0, FS);
    model_serial_receive(&sm, 0, "quiet", 5);
    quiet_bytes = 0;
    struct tendril_hc *hc = start_with(&quiet);
    fake_hc_run(hc, 100);
    CHECK(quiet_bytes == 5 && seen.attaches == 0);
    unplug(hc);
    CHECK_MODEL();
    stop(hc);
}

// The controller failing at chosen moments

struct held_case {
    int chip;
    uint8_t request;
};

static void dead_setup(void) {
    // The controller fails in the poll that answers the setup's last request:
    // the port attaches, and its first transfers find the controller gone.
    static const struct held_case chips[] = {
        { MODEL_SERIAL_ACM, 0x22 },
        { MODEL_SERIAL_CP2102, 0x07 }
    };
    for (size_t c = 0; c < sizeof(chips) / sizeof(struct held_case); c++) {
        model_serial_init(&sm, chips[c].chip, 0, FS);
        model_serial_fault_request(&sm, chips[c].request, MODEL_PENDING)->hold_ms = 50;
        memset(&seen, 0, sizeof(struct seen));
        tendril_serial_register(&callbacks);
        struct tendril_hc *hc = fake_hc_add(1);
        fake_hc_plug(hc, 1, &sm.device);
        CHECK(fake_hc_run_until(hc, model_holding, &sm, 5000));
        glue_set_now(sm.held_since + (uint64_t)50 * 1000000);
        fake_hc_fail(hc);
        fake_hc_run(hc, 100);
        CHECK(seen.attaches >= 1 && seen.detaches >= 1);
        CHECK(fake_hc_settle(hc, 20000));
        stop(hc);
    }
}

static void dead_callbacks(void) {
    // The controller fails in the poll that completes transfers whose
    // callbacks then call into the driver, which finds it gone.
    uint8_t a[10];
    uint8_t b[10];
    uint8_t c[10];
    uint8_t p[16];

    // Data, with the lines set from its callback.
    model_serial_init(&sm, MODEL_SERIAL_ACM, 0, FS);
    struct tendril_hc *hc = start();
    poke = POKE_LINES;
    model_serial_receive(&sm, 0, "x", 1);
    fake_hc_fail(hc);
    fake_hc_run(hc, 100);
    CHECK(seen.detaches == 1 && seen.ports[0].rx_len == 1);
    poke = POKE_NONE;
    CHECK(fake_hc_settle(hc, 20000));
    stop(hc);

    // Notifications: a transfer holding the end of one and the start of the
    // next, the lines set from the first's callback.
    model_serial_init(&sm, MODEL_SERIAL_ACM, 0, FS);
    hc = start();
    serial_state(a, 0x01);
    serial_state(b, 0x02);
    serial_state(c, 0x08);
    memcpy(p, a, 10);
    memcpy(p + 10, b, 6);
    model_serial_packet(&sm, 0, p, 16);
    fake_hc_run(hc, 50);
    CHECK(seen.ports[0].status == DCD);
    poke = POKE_LINES;
    memcpy(p, b + 6, 4);
    memcpy(p + 4, c, 10);
    memcpy(p + 14, a, 2);
    model_serial_packet(&sm, 0, p, 16);
    // The interrupt endpoint's next service falls in the failing poll.
    glue_set_now(glue_time() + 2000000);
    fake_hc_fail(hc);
    fake_hc_run(hc, 100);
    CHECK(seen.ports[0].status == DSR && seen.detaches == 1);
    poke = POKE_NONE;
    CHECK(fake_hc_settle(hc, 20000));
    stop(hc);

    // FTDI packets, the first changing the lines.
    model_serial_init(&sm, MODEL_SERIAL_FT232R, 0, FS);
    hc = start();
    static uint8_t data[100];
    fill_pattern(data, sizeof(data), 2);
    model_serial_status(&sm, 0, DCD);
    model_serial_receive(&sm, 0, data, sizeof(data));
    poke = POKE_LINES;
    fake_hc_fail(hc);
    fake_hc_run(hc, 100);
    CHECK(seen.ports[0].status == DCD && seen.ports[0].rx_len == 0);
    poke = POKE_NONE;
    CHECK(fake_hc_settle(hc, 20000));
    stop(hc);

    // Receiving resumed from a read's callback, the other read idle.
    model_serial_init(&sm, MODEL_SERIAL_ACM, 0, FS);
    hc = start();
    fake_hc_run(hc, 20);
    tendril_serial_set_receive(seen.ports[0].port, false);
    model_serial_receive(&sm, 0, "a", 1);
    fake_hc_run(hc, 20);
    poke = POKE_RECEIVE;
    model_serial_receive(&sm, 0, "b", 1);
    fake_hc_fail(hc);
    fake_hc_run(hc, 100);
    CHECK(seen.ports[0].rx_len == 2);
    poke = POKE_NONE;
    CHECK(fake_hc_settle(hc, 20000));
    stop(hc);

    // A CP210x's retry finding the controller gone.
    model_serial_init(&sm, MODEL_SERIAL_CP2102, 0, FS);
    hc = start();
    model_serial_fault_endpoint(&sm, 0x81, TENDRIL_ERR_IO)->count = 1;
    fake_hc_run(hc, 5);
    fake_hc_fail(hc);
    glue_set_now(glue_time() + (uint64_t)50 * 1000000);
    fake_hc_run(hc, 100);
    CHECK(seen.detaches == 1);
    CHECK(fake_hc_settle(hc, 20000));
    stop(hc);
}

static void dead_resume(void) {
    // The controller failing in the poll of each deadline of a resume, the
    // timer that ends it among them.
    static const int chips[] = { MODEL_SERIAL_ACM, MODEL_SERIAL_CP2102 };
    char what[80];
    for (size_t c = 0; c < sizeof(chips) / sizeof(int); c++) {
        for (size_t k = 0; k < 8; k++) {
            model_serial_init(&sm, chips[c], 0, FS);
            struct tendril_hc *hc = start();
            struct op s = { 0 };
            struct op r = { 0 };
            if (seen.ports[0].port == NULL) {
                stop(hc);
                continue;
            }
            struct tendril_device *dev = tendril_serial_device(seen.ports[0].port);
            CHECK(tendril_device_suspend(dev, false, op_done, &s) == TENDRIL_OK);
            CHECK(finish(hc, &s) == TENDRIL_OK);
            CHECK(tendril_device_resume(dev, op_done, &r) == TENDRIL_OK);
            uint64_t next = tendril_hc_poll(hc);
            for (size_t i = 0; i < k && !r.done; i++) {
                glue_set_now(next);
                next = tendril_hc_poll(hc);
            }
            if (next > glue_time() && next != UINT64_MAX) {
                glue_set_now(next);
            }
            fake_hc_fail(hc);
            fake_hc_run(hc, 200);
            snprintf(what, sizeof(what), "chip %d, failing at deadline %zu", chips[c], k);
            check_true(r.done && fake_hc_settle(hc, 20000), what, __FILE__, __LINE__);
            stop(hc);
        }
    }
}

static void suspend_from_callbacks(void) {
    // The device suspended from a read's callback, with the other read's error
    // still to come, whose retry falls while suspended.
    model_serial_init(&sm, MODEL_SERIAL_ACM, 0, FS);
    struct tendril_hc *hc = start();
    struct port_seen *ps = &seen.ports[0];
    struct op r = { 0 };
    if (!CHECK(ps->port != NULL)) {
        goto out;
    }
    struct tendril_device *dev = tendril_serial_device(ps->port);
    struct model_serial_fault *f = model_serial_fault_endpoint(&sm, 0x81, TENDRIL_ERR_IO);
    f->skip = 1;
    f->count = 1;
    poke = POKE_SUSPEND;
    model_serial_receive(&sm, 0, "abc", 3);
    fake_hc_run(hc, 100);
    CHECK(ps->rx_len == 3 && tendril_device_suspended(dev));
    CHECK(tendril_device_resume(dev, op_done, &r) == TENDRIL_OK);
    CHECK(finish(hc, &r) == TENDRIL_OK);
    model_serial_receive(&sm, 0, "def", 3);
    fake_hc_run(hc, 100);
    CHECK(ps->rx_len == 6);

    // The same from a status callback.
    poke = POKE_SUSPEND;
    model_serial_status(&sm, 0, DCD);
    fake_hc_run(hc, 100);
    CHECK(ps->status == DCD && tendril_device_suspended(dev));
    memset(&r, 0, sizeof(struct op));
    CHECK(tendril_device_resume(dev, op_done, &r) == TENDRIL_OK);
    CHECK(finish(hc, &r) == TENDRIL_OK);
    model_serial_status(&sm, 0, DSR);
    fake_hc_run(hc, 100);
    CHECK(ps->status == DSR);
    CHECK_MODEL();
out:
    stop(hc);
}

// The write a write's callback queues after suspending the device.
static struct op *later_write;

static void suspend_and_write(void *ctx, int status) {
    struct op *op = ctx;
    op_done(ctx, status);
    struct tendril_serial *port = op->ps->port;
    (void)tendril_device_suspend(tendril_serial_device(port), false, NULL, NULL);
    later_write = op_begin(op->ps);
    (void)issued(op->ps, tendril_serial_write(port, "w2", 2, op_done, later_write));
}

static void suspend_with_clear(void) {
    // A write's halt is being cleared as the device suspends, from the write's
    // callback, which queues another; a CP210x modem status poll under way
    // then fails as if the device were gone, and once the clear is done, the
    // queued write fails too.
    model_serial_init(&sm, MODEL_SERIAL_CP2102, 0, FS);
    struct tendril_hc *hc = start();
    struct port_seen *ps = &seen.ports[0];
    if (!CHECK(ps->port != NULL)) {
        goto out;
    }
    struct model_serial_fault *f = model_serial_fault_request(&sm, 0x08, MODEL_PENDING);
    f->hold_ms = 1000;
    f->then = TENDRIL_ERR_NO_DEVICE;
    CHECK(fake_hc_run_until(hc, model_holding, &sm, 5000));
    model_serial_fault_endpoint(&sm, 0x01, TENDRIL_ERR_STALL)->count = 1;
    later_write = NULL;
    struct op *w = op_begin(ps);
    CHECK(issued(ps, tendril_serial_write(ps->port, "w1", 2, suspend_and_write, w)) == TENDRIL_OK);
    CHECK(finish(hc, w) == TENDRIL_ERR_STALL);
    glue_set_now(sm.held_since + (uint64_t)1000 * 1000000);
    fake_hc_run(hc, 100);
    CHECK(later_write != NULL && later_write->done);
    CHECK(later_write != NULL && later_write->status == TENDRIL_ERR_NO_DEVICE);
out:
    stop(hc);
}

static void halt_give_up(void) {
    // Errors past 50 given up on where the last halt's clear fails and the
    // retry finds the pipe still halted.
    model_serial_init(&sm, MODEL_SERIAL_ACM, 0, FS);
    struct tendril_hc *hc = start();
    struct port_seen *ps = &seen.ports[0];
    if (!CHECK(ps->port != NULL)) {
        goto out;
    }
    struct model_serial_fault *f = model_serial_fault_endpoint(&sm, 0x81, TENDRIL_ERR_IO);
    f->count = 50;
    hits_wanted = 49;
    CHECK(fake_hc_run_until(hc, hits_reached, f, 20000));
    glue_fail_alloc(1);
    hits_wanted = 50;
    CHECK(fake_hc_run_until(hc, hits_reached, f, 20000));
    glue_fail_alloc(0);
    fake_hc_run(hc, 200);
    CHECK(glue_logged("receiving keeps failing"));

    // The interrupt endpoint: a retry whose clear fails too, then the same.
    f = model_serial_fault_endpoint(&sm, 0x83, TENDRIL_ERR_IO);
    f->count = 1;
    glue_fail_alloc(1);
    model_serial_status(&sm, 0, DCD);
    fake_hc_run(hc, 5);
    glue_fail_alloc(1);
    fake_hc_run(hc, 30);
    glue_fail_alloc(0);
    fake_hc_run(hc, 100);
    CHECK(ps->status == DCD);
    f = model_serial_fault_endpoint(&sm, 0x83, TENDRIL_ERR_IO);
    f->count = 50;
    hits_wanted = 49;
    CHECK(fake_hc_run_until(hc, hits_reached, f, 20000));
    glue_fail_alloc(1);
    hits_wanted = 50;
    CHECK(fake_hc_run_until(hc, hits_reached, f, 20000));
    glue_fail_alloc(0);
    fake_hc_run(hc, 200);
    size_t statuses = ps->statuses;
    model_serial_status(&sm, 0, DSR);
    fake_hc_run(hc, 200);
    CHECK(ps->statuses == statuses);
out:
    stop(hc);
}

// The model recorded on a tape and replayed from it, as the seeds program
// records the fuzzers' seeds.
static uint8_t tape_buf[(size_t)1 << 20];
static uint8_t stream_input[((size_t)1 << 20) + 2048];
static struct model_stream stream;

static void exercise_tape(void) {
    static const struct sweep chips[] = {
        { MODEL_SERIAL_ACM, FS, 0 },
        { MODEL_SERIAL_FT232R, FS, 0 },
        { MODEL_SERIAL_FT4232H, HS, 0 },
        { MODEL_SERIAL_PL2303_HX, FS, 0 },
        { MODEL_SERIAL_PL2303_HXN, FS, 0 },
        { MODEL_SERIAL_CH340, FS, 0 },
        { MODEL_SERIAL_CH343, FS, 0 },
        { MODEL_SERIAL_CP2105, FS, 0 }
    };
    char what[80];
    exercise_register();
    for (size_t c = 0; c < sizeof(chips) / sizeof(struct sweep); c++) {
        model_serial_init(&sm, chips[c].chip, 0, chips[c].speed);
        model_serial_receive(&sm, 0, "Tendril serial seed", 19);
        model_serial_status(&sm, 0, DCD | DSR | CTS | BRK);
        struct model_tape tape = { tape_buf, sizeof(tape_buf), 0, false, false, 0 };
        sm.device.tape = &tape;
        CHECK(exercise_device(&sm.device));
        snprintf(what, sizeof(what), "chip %d recorded", chips[c].chip);
        check_true(!tape.full && tape.size != 0, what, __FILE__, __LINE__);
        CHECK_MODEL();
        size_t head = model_stream_head(
            stream_input, sizeof(stream_input), chips[c].speed, sm.device_desc, sm.config
        );
        if (!CHECK(head != 0 && head + tape.size <= sizeof(stream_input))) {
            continue;
        }
        memcpy(stream_input + head, tape_buf, tape.size);
        model_stream_init(&stream, stream_input, head + tape.size);
        CHECK(exercise_device(&stream.device));
        snprintf(what, sizeof(what), "chip %d replayed its whole tape", chips[c].chip);
        check_true(stream.pos == stream.size && stream.pending == 0, what, __FILE__, __LINE__);
    }
}

static const struct check_case cases[] = {
    { "acm_attach", acm_attach },
    { "acm_layouts", acm_layouts },
    { "acm_matching", acm_matching },
    { "acm_quirks", acm_quirks },
    { "acm_line", acm_line },
    { "acm_no_line", acm_no_line },
    { "acm_notifications", acm_notifications },
    { "acm_small_notifications", acm_small_notifications },
    { "acm_alt_failure", acm_alt_failure },
    { "acm_data_alt_high_speed", acm_data_alt_high_speed },
    { "acm_one_interface_alt", acm_one_interface_alt },
    { "ftdi_attach", ftdi_attach },
    { "ftdi_chips", ftdi_chips },
    { "ftdi_multi_port", ftdi_multi_port },
    { "ftdi_jtag", ftdi_jtag },
    { "ftdi_rates", ftdi_rates },
    { "ftdi_line", ftdi_line },
    { "ftdi_receive", ftdi_receive },
    { "ftdi_receive_high_speed", ftdi_receive_high_speed },
    { "pl2303_attach", pl2303_attach },
    { "pl2303_probe_failure", pl2303_probe_failure },
    { "pl2303_rates", pl2303_rates },
    { "pl2303_line", pl2303_line },
    { "pl2303_status", pl2303_status },
    { "pl2303_split", pl2303_split },
    { "ch34x_attach", ch34x_attach },
    { "ch34x_rates", ch34x_rates },
    { "ch34x_line", ch34x_line },
    { "ch34x_break", ch34x_break },
    { "ch34x_status", ch34x_status },
    { "cp210x_attach", cp210x_attach },
    { "cp210x_line", cp210x_line },
    { "cp2102n_a01", cp2102n_a01 },
    { "cp210x_status", cp210x_status },
    { "writes", writes },
    { "write_faults", write_faults },
    { "clear_give_up", clear_give_up },
    { "receive_pause", receive_pause },
    { "receive_faults", receive_faults },
    { "interrupt_faults", interrupt_faults },
    { "line_restore", line_restore },
    { "ops_order", ops_order },
    { "no_memory", no_memory },
    { "alloc_sweep", alloc_sweep },
    { "setup_faults", setup_faults },
    { "unplug_queued", unplug_queued },
    { "hc_failure", hc_failure },
    { "hc_failure_busy", hc_failure_busy },
    { "config_change", config_change },
    { "suspend_resume", suspend_resume },
    { "suspend_cp210x", suspend_cp210x },
    { "suspend_system", suspend_system },
    { "suspend_refused", suspend_refused },
    { "bare_callbacks", bare_callbacks },
    { "acm_neighbours", acm_neighbours },
    { "odd_statuses", odd_statuses },
    { "pl2303_layouts", pl2303_layouts },
    { "ftdi_high_numbers", ftdi_high_numbers },
    { "dma_failures", dma_failures },
    { "suspend_busy", suspend_busy },
    { "silent_callbacks", silent_callbacks },
    { "dead_setup", dead_setup },
    { "dead_callbacks", dead_callbacks },
    { "dead_resume", dead_resume },
    { "suspend_from_callbacks", suspend_from_callbacks },
    { "halt_give_up", halt_give_up },
    { "suspend_with_clear", suspend_with_clear },
    // Late, as it registers the other class drivers too.
    { "exercise_tape", exercise_tape },
    { "alloc_sweep_multi", alloc_sweep_multi }
};

int main(int argc, char **argv) {
    return check_main(argc, argv, cases, sizeof(cases) / sizeof(struct check_case));
}
