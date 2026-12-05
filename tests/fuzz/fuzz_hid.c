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

// One HID interface made by the fuzzer, its descriptors, report descriptor,
// quirks, and answers taken from the input, behind the class driver registered
// with the callbacks the input picks. A script of input reports, failures,
// calls of the driver's interface, from its callbacks too, and changes of the
// device's power and configuration then runs, and the callbacks are checked
// against what the interface promises. host/hid_inputs.h describes the input.

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <tendril/hid.h>
#include <tendril/spec.h>
#include <tendril/tendril.h>
#include <host/fake_hc.h>
#include <host/glue.h>
#include <host/hid_inputs.h>
#include <host/model.h>
#include <host/model_hid.h>

int LLVMFuzzerTestOneInput(const uint8_t *data, size_t size);

#define MAX_DESC 4096
#define MAX_OPS 128
// Fake time past which no more operations run.
#define TIME_BUDGET_NS ((uint64_t)30000 * 1000000)
#define MAX_LIVE 8
#define MAX_HELD_APPS 4
#define DIRECTIVES 32
#define MAX_STATUS TENDRIL_ERR_RESET

// The device's IDs: the model's own, whose quirks come from the input, and
// rows of the built-in table.
#define FUZZ_VENDOR 0xf0d0
#define FUZZ_PRODUCT 0x4844

static const uint16_t builtin_ids[][2] = {
    // ASUS LCM: ignored.
    { 0x0b05, 0x1726 },
    // Logitech G510S: the boot protocol.
    { 0x046d, 0xc22d },
    // Kensington SlimBlade: vendor buttons.
    { 0x047d, 0x2041 },
    // Apple Fountain ISO: two keys swapped.
    { 0x05ac, 0x020f }
};

static struct tendril_quirk quirk_row = { FUZZ_VENDOR, FUZZ_PRODUCT, 0x0000, 0xffff, 0 };
static struct tendril_quirk_list quirk_list = { &quirk_row, 1, NULL };

struct input {
    const uint8_t *data;
    size_t size;
    size_t pos;
};

static struct input input;

static uint8_t next(void) {
    return input.pos < input.size ? input.data[input.pos++] : 0;
}

static uint16_t next16(void) {
    uint16_t low = next();
    return (uint16_t)(low | next() << 8);
}

static void expect(bool ok, const char *what) {
    if (!ok) {
        fprintf(stderr, "fuzz_hid: %s\n", what);
        abort();
    }
}

static void expect_status(int status) {
    expect(status >= TENDRIL_OK && status <= MAX_STATUS, "a status out of range");
}

// Answers the model gives in place of its own, first come first served

struct directive {
    uint8_t kind;
    // How many more asks a pending answer holds out, or a status.
    uint8_t count;
    size_t length;
    uint8_t data[HID_INPUTS_ANSWER_DATA_MAX];
};

struct directives {
    struct directive items[DIRECTIVES];
    size_t head;
    size_t count;
};

static struct directives control_answers;
static struct directives transfer_answers;

static void directive_read(struct directives *q) {
    struct directive d = { 0 };
    uint8_t pick = next();
    d.kind = (uint8_t)(pick % HID_INPUTS_ANSWERS);
    d.count = next();
    if (d.kind == HID_INPUTS_ANSWER_DATA) {
        d.length = next() % (HID_INPUTS_ANSWER_DATA_MAX + 1);
        for (size_t i = 0; i < d.length; i++) {
            d.data[i] = next();
        }
    }
    if (q->count == DIRECTIVES) {
        return;
    }
    q->items[(q->head + q->count) % DIRECTIVES] = d;
    q->count++;
}

static void directive_pop(struct directives *q) {
    q->head = (q->head + 1) % DIRECTIVES;
    q->count--;
}

static int directive_answer(
    struct directives *q,
    bool in,
    uint8_t *data,
    size_t length,
    size_t *actual
) {
    if (q->count == 0) {
        return MODEL_HID_PASS;
    }
    struct directive *d = &q->items[q->head];
    switch (d->kind) {
        case HID_INPUTS_ANSWER_STALL:
        case HID_INPUTS_ANSWER_IO: {
            int status = d->kind == HID_INPUTS_ANSWER_STALL ? TENDRIL_ERR_STALL : TENDRIL_ERR_IO;
            if (d->count == 0) {
                directive_pop(q);
            } else {
                d->count--;
            }
            return status;
        }
        case HID_INPUTS_ANSWER_STATUS: {
            int status = 1 + d->count % MAX_STATUS;
            directive_pop(q);
            return status;
        }
        case HID_INPUTS_ANSWER_PENDING: {
            if (d->count == 0) {
                directive_pop(q);
                return MODEL_HID_PASS;
            }
            d->count--;
            return MODEL_PENDING;
        }
        case HID_INPUTS_ANSWER_DATA: {
            if (in) {
                *actual = d->length < length ? d->length : length;
                memcpy(data, d->data, *actual);
            } else {
                *actual = length;
            }
            directive_pop(q);
            return TENDRIL_OK;
        }
        default: {
            directive_pop(q);
            return MODEL_HID_PASS;
        }
    }
}

static int control_hook(
    struct model_hid *hid,
    const struct model_setup *setup,
    uint8_t *data,
    size_t length,
    size_t *actual
) {
    (void)hid;
    bool in = (setup->request_type & TENDRIL_DIR_IN) != 0;
    return directive_answer(&control_answers, in, data, length, actual);
}

// Clears of a halt the device leaves unanswered for that many more asks.
static size_t clear_holds;

static int intercept(
    struct model_device *device,
    const struct model_setup *setup,
    uint8_t *data,
    size_t length,
    size_t *actual
) {
    (void)device;
    (void)data;
    (void)length;
    (void)actual;
    bool clear = setup->request_type == (TENDRIL_DIR_OUT | TENDRIL_RECIP_ENDPOINT)
              && setup->request == TENDRIL_REQ_CLEAR_FEATURE;
    if (!clear || clear_holds == 0) {
        return MODEL_PASS;
    }
    clear_holds--;
    return MODEL_PENDING;
}

static int transfer_hook(
    struct model_hid *hid,
    uint8_t address,
    uint8_t *data,
    size_t length,
    size_t *actual
) {
    int st = directive_answer(&transfer_answers, (address & 0x80) != 0, data, length, actual);
    if (st != MODEL_HID_PASS || address != 0x83) {
        return st;
    }
    // The second interface's input comes from the same queue as the first's.
    if (hid->queue_count == 0) {
        return MODEL_PENDING;
    }
    size_t i = hid->queue_head;
    *actual = hid->queue_sizes[i] < length ? hid->queue_sizes[i] : length;
    memcpy(data, hid->queue[i], *actual);
    hid->queue_head = (i + 1) % MODEL_HID_QUEUE;
    hid->queue_count--;
    return TENDRIL_OK;
}

// What the callbacks have seen of each interface attached and not detached

struct live {
    struct tendril_hid *hid;
    uint8_t keys[32];
    uint32_t controls[32];
    size_t num_controls;
    uint32_t buttons;
    uint32_t held_apps[MAX_HELD_APPS];
    size_t num_held_apps;
    bool held_untracked;
    int user;
};

static struct live lives[MAX_LIVE];
static size_t num_lives;
static bool tracking;

static struct tendril_hc *hc;
static struct model_hid model;
static bool plugged;
// Set around the calls the fuzzer makes, during which no completion may come.
static bool in_call;
// Completions still to come.
static size_t outstanding;
// What the callbacks read of the data they are given, for the sanitisers.
static volatile uint32_t sink;

static struct live *live_find(struct tendril_hid *hid) {
    for (size_t i = 0; i < num_lives; i++) {
        if (lives[i].hid == hid) {
            return &lives[i];
        }
    }
    return NULL;
}

// The interface a callback is about, which must be attached.
static struct live *live_of(struct tendril_hid *hid) {
    struct live *l = live_find(hid);
    expect(!tracking || l != NULL, "a callback for an interface not attached");
    return l;
}

static struct tendril_hid *any_live(void) {
    return num_lives != 0 ? lives[num_lives - 1].hid : NULL;
}

static struct tendril_device *port_device(void) {
    return tendril_hc_port_device(hc, 1);
}

// Calls of the driver's interface, with buffers that last until `done`

struct call {
    bool get;
    bool done;
    size_t size;
    uint8_t *buf;
};

static void call_free(struct call *c) {
    free(c->buf);
    free(c);
}

static void call_end(struct call *c, int status) {
    expect(!in_call, "a completion during the call that started it");
    expect(!c->done, "a completion called twice");
    expect_status(status);
    c->done = true;
    outstanding--;
    call_free(c);
}

static void act(struct tendril_hid *hid);

static void get_done(void *ctx, int status, size_t actual) {
    struct call *c = ctx;
    expect(c->get, "a GET_REPORT completion for a SET_REPORT");
    expect(actual <= c->size, "GET_REPORT gave more than asked for");
    for (size_t i = 0; i < actual; i++) {
        c->buf[i] ^= 0x5a;
    }
    call_end(c, status);
    act(NULL);
}

static void set_done(void *ctx, int status) {
    struct call *c = ctx;
    expect(!c->get, "a SET_REPORT completion for a GET_REPORT");
    call_end(c, status);
    act(NULL);
}

static void get_report(
    struct tendril_hid *hid,
    int type,
    uint8_t id,
    size_t size,
    bool detaching
) {
    struct call *c = calloc(1, sizeof(struct call));
    if (c == NULL) {
        abort();
    }
    c->get = true;
    c->size = size;
    c->buf = calloc(1, size + 1);
    if (c->buf == NULL) {
        abort();
    }
    in_call = true;
    int st = tendril_hid_get_report(hid, type, id, c->buf, size, get_done, c);
    in_call = false;
    expect_status(st);
    expect(!detaching || st != TENDRIL_OK, "GET_REPORT started on an interface going away");
    if (st == TENDRIL_OK) {
        outstanding++;
    } else {
        call_free(c);
    }
}

static void set_report(
    struct tendril_hid *hid,
    int type,
    uint8_t id,
    size_t size,
    const uint8_t *fill,
    bool detaching
) {
    struct call *c = calloc(1, sizeof(struct call));
    if (c == NULL) {
        abort();
    }
    c->size = size;
    c->buf = calloc(1, size + 1);
    if (c->buf == NULL) {
        abort();
    }
    memcpy(c->buf, fill, size < 4 ? size : 4);
    in_call = true;
    int st = tendril_hid_set_report(hid, type, id, c->buf, size, set_done, c);
    in_call = false;
    expect_status(st);
    expect(!detaching || st != TENDRIL_OK, "SET_REPORT started on an interface going away");
    if (st == TENDRIL_OK) {
        outstanding++;
    } else {
        call_free(c);
    }
}

static void set_leds(struct tendril_hid *hid, uint8_t leds, bool detaching) {
    in_call = true;
    int st = tendril_hid_set_leds(hid, leds);
    in_call = false;
    expect_status(st);
    expect(!detaching || st != TENDRIL_OK, "LEDs set on an interface going away");
}

// Device operations, which complete with nothing for the fuzzer to check.
static void device_op(int op, uint8_t arg) {
    struct tendril_device *dev = port_device();
    if (dev == NULL) {
        return;
    }
    int st;
    in_call = true;
    switch (op) {
        case 0: {
            st = tendril_device_suspend(dev, (arg & 1) != 0, NULL, NULL);
            break;
        }
        case 1: {
            st = tendril_device_resume(dev, NULL, NULL);
            break;
        }
        case 2: {
            st = tendril_device_reset(dev, NULL, NULL);
            break;
        }
        default: {
            st = tendril_device_set_configuration(dev, (uint8_t)(arg % 3), NULL, NULL);
            break;
        }
    }
    in_call = false;
    expect_status(st);
}

// Actions the next callback takes, from within it

#define MAX_ACTIONS 4

struct action {
    int kind;
    uint8_t args[4];
};

static struct action actions[MAX_ACTIONS];
static size_t num_actions;

static void action_read(void) {
    struct action a;
    a.kind = next() % HID_INPUTS_ACTS;
    for (size_t i = 0; i < sizeof(a.args); i++) {
        a.args[i] = next();
    }
    if (num_actions < MAX_ACTIONS) {
        actions[num_actions++] = a;
    }
}

// Takes one action, on `hid`, or for NULL on the interface attached last.
static void act_one(const struct action *a, struct tendril_hid *hid, bool detaching) {
    const uint8_t *args = a->args;
    size_t size = (size_t)args[2] | (size_t)(args[3] & 0x7f) << 8;
    if (hid == NULL) {
        hid = any_live();
    }
    switch (a->kind) {
        case HID_INPUTS_ACT_LEDS: {
            if (hid != NULL) {
                set_leds(hid, args[0], detaching);
            }
            break;
        }
        case HID_INPUTS_ACT_GET_REPORT: {
            if (hid != NULL) {
                get_report(hid, args[0] % 4, args[1], size, detaching);
            }
            break;
        }
        case HID_INPUTS_ACT_SET_REPORT: {
            if (hid != NULL) {
                set_report(hid, args[0] % 4, args[1], size, args, detaching);
            }
            break;
        }
        case HID_INPUTS_ACT_SUSPEND:
        case HID_INPUTS_ACT_RESUME:
        case HID_INPUTS_ACT_RESET:
        case HID_INPUTS_ACT_CONFIGURE: {
            device_op(a->kind - HID_INPUTS_ACT_SUSPEND, args[0]);
            break;
        }
        case HID_INPUTS_ACT_UNPLUG: {
            fake_hc_plug(hc, 1, NULL);
            plugged = false;
            for (size_t i = 0; i < 4; i++) {
                (void)tendril_hc_poll(hc);
            }
            break;
        }
        case HID_INPUTS_ACT_POLL: {
            // The clock moves on a millisecond each time, as a suspend or a
            // resume takes some.
            for (size_t i = 0; i < (size_t)args[0] % 64; i++) {
                glue_set_now(glue_time() + 1000000);
                (void)tendril_hc_poll(hc);
            }
            break;
        }
        default: {
            glue_fail_alloc(1 + args[0] % 16);
            break;
        }
    }
}

// Takes the actions waiting, in order: on `hid` where a callback of its gives
// it, which keeps it until the callback returns, and else on the interface
// attached last as each comes.
static void act_detaching(struct tendril_hid *hid, bool detaching) {
    struct action taken[MAX_ACTIONS];
    size_t count = num_actions;
    memcpy(taken, actions, count * sizeof(struct action));
    num_actions = 0;
    for (size_t i = 0; i < count; i++) {
        act_one(&taken[i], hid, detaching);
    }
}

static void act(struct tendril_hid *hid) {
    act_detaching(hid, false);
}

// The class driver's callbacks

static void on_attach(struct tendril_hid *hid) {
    expect(live_find(hid) == NULL, "an interface attached twice");
    expect(num_lives < MAX_LIVE, "too many interfaces attached");
    struct live *l = &lives[num_lives++];
    memset(l, 0, sizeof(struct live));
    l->hid = hid;
    const struct tendril_hid_report_desc *rd = tendril_hid_descriptor(hid);
    expect(rd != NULL, "an interface attached without a report descriptor");
    expect(tendril_hid_interface(hid) != NULL, "an interface attached without its interface");
    uint32_t kinds = tendril_hid_kinds(hid);
    expect((kinds & ~(uint32_t)0x7f) == 0, "kinds out of range");
    (void)tendril_hid_boot_protocol(hid);
    tendril_hid_set_user(hid, &l->user);
    expect(tendril_hid_user(hid) == &l->user, "the user pointer lost");
    act(hid);
}

static void on_detach(struct tendril_hid *hid) {
    struct live *l = live_find(hid);
    expect(l != NULL, "an interface detached that was not attached");
    for (size_t k = 0; k < sizeof(l->keys); k++) {
        expect(l->keys[k] == 0, "a key still down at detach");
    }
    expect(l->num_controls == 0, "a control still down at detach");
    expect(l->buttons == 0, "a pointer button still down at detach");
    expect(l->held_untracked || l->num_held_apps == 0, "a digitiser still held at detach");
    act_detaching(hid, true);
    *l = lives[--num_lives];
}

static void on_report(struct tendril_hid *hid, uint8_t id, const uint8_t *data, size_t size) {
    (void)live_of(hid);
    const struct tendril_hid_report_desc *rd = tendril_hid_descriptor(hid);
    if (rd->numbered && !tendril_hid_boot_protocol(hid)) {
        bool defined = false;
        for (size_t i = 0; i < rd->num_reports; i++) {
            const struct tendril_hid_report_info *r = &rd->reports[i];
            defined = defined || (r->type == TENDRIL_HID_INPUT && r->id == id);
        }
        expect(id != 0 && defined, "an input report of an ID not defined");
    } else {
        expect(id == 0, "a report ID where reports have none");
    }
    for (size_t i = 0; i < size; i++) {
        sink += data[i];
    }
    act(hid);
}

static void on_key(struct tendril_hid *hid, uint16_t key, bool pressed, uint8_t modifiers) {
    (void)modifiers;
    struct live *l = live_of(hid);
    expect(key <= 0xff, "a key out of range");
    if (l != NULL) {
        bool down = (l->keys[key / 8] >> (key % 8) & 1) != 0;
        expect(down != pressed, "a key pressed or released twice");
        l->keys[key / 8] ^= (uint8_t)(1 << (key % 8));
    }
    act(hid);
}

static void on_pointer(struct tendril_hid *hid, const struct tendril_hid_pointer_event *ev) {
    struct live *l = live_of(hid);
    if (l != NULL) {
        l->buttons = ev->buttons;
    }
    act(hid);
}

static void on_control(struct tendril_hid *hid, uint32_t usage, bool pressed) {
    struct live *l = live_of(hid);
    uint32_t page = usage >> 16;
    bool known = page == TENDRIL_HID_PAGE_CONSUMER || page == TENDRIL_HID_PAGE_GENERIC_DESKTOP;
    expect(known, "a control of another page");
    if (l != NULL) {
        size_t i = 0;
        while (i < l->num_controls && l->controls[i] != usage) {
            i++;
        }
        if (pressed) {
            expect(i == l->num_controls, "a control pressed twice");
            expect(l->num_controls < 32, "too many controls down");
            l->controls[l->num_controls++] = usage;
        } else {
            expect(i < l->num_controls, "a control released that was not down");
            l->controls[i] = l->controls[--l->num_controls];
        }
    }
    act(hid);
}

static void on_digitiser(struct tendril_hid *hid, const struct tendril_hid_digitiser_event *ev) {
    struct live *l = live_of(hid);
    uint32_t known = 0x7f | TENDRIL_HID_CONTACT_POSITION | TENDRIL_HID_CONTACT_PRESSURE
                   | TENDRIL_HID_CONTACT_SIZE;
    uint32_t down = TENDRIL_HID_CONTACT_TIP | TENDRIL_HID_CONTACT_IN_RANGE;
    bool page = ev->application >> 16 == TENDRIL_HID_PAGE_DIGITIZER;
    expect(page, "a digitiser event of another page");
    expect(ev->num_contacts <= TENDRIL_HID_MAX_CONTACTS, "too many contacts");
    expect(ev->num_contacts == 0 || ev->contacts != NULL, "contacts missing");
    bool held = ev->buttons != 0;
    for (size_t i = 0; i < ev->num_contacts; i++) {
        const struct tendril_hid_contact *c = &ev->contacts[i];
        expect((c->flags & ~known) == 0, "a contact flag out of range");
        held = held || (c->flags & down) != 0;
        sink += (uint32_t)(c->x + c->y + c->pressure + c->width + c->height) + c->id;
    }
    if (l != NULL && !l->held_untracked) {
        size_t h = 0;
        while (h < l->num_held_apps && l->held_apps[h] != ev->application) {
            h++;
        }
        if (held && h == l->num_held_apps) {
            if (h == MAX_HELD_APPS) {
                l->held_untracked = true;
            } else {
                l->held_apps[l->num_held_apps++] = ev->application;
            }
        } else if (!held && h < l->num_held_apps) {
            l->held_apps[h] = l->held_apps[--l->num_held_apps];
        }
    }
    act(hid);
}

static struct tendril_hid_callbacks callbacks;

// The operations of the script

static void plug(void) {
    if (plugged) {
        return;
    }
    plugged = true;
    fake_hc_plug(hc, 1, &model.device);
    (void)fake_hc_settle(hc, 2000);
}

static void run_op(void) {
    uint8_t op = next() % HID_INPUTS_OPS;
    struct tendril_hid *hid = any_live();
    switch (op) {
        case HID_INPUTS_OP_REPORT: {
            uint8_t report[MODEL_HID_REPORT];
            size_t n = next();
            for (size_t i = 0; i < n; i++) {
                report[i] = next();
            }
            model_hid_report(&model, report, n);
            break;
        }
        case HID_INPUTS_OP_RUN: {
            fake_hc_run(hc, 1 + (uint64_t)next());
            break;
        }
        case HID_INPUTS_OP_CONTROL_ANSWER: {
            directive_read(&control_answers);
            break;
        }
        case HID_INPUTS_OP_TRANSFER_ANSWER: {
            directive_read(&transfer_answers);
            break;
        }
        case HID_INPUTS_OP_LEDS: {
            uint8_t leds = next();
            if (hid != NULL) {
                set_leds(hid, leds, false);
            }
            break;
        }
        case HID_INPUTS_OP_GET_REPORT:
        case HID_INPUTS_OP_SET_REPORT: {
            int type = next();
            uint8_t id = next();
            size_t size = next16();
            uint8_t fill[] = { next(), next(), next(), next() };
            // Sizes past what a control transfer takes are refused.
            if ((type & 0x80) == 0) {
                size &= 0x3ff;
            }
            type = (type & 0x40) != 0 ? type & 0x3f : type % 4;
            if (hid != NULL && op == HID_INPUTS_OP_GET_REPORT) {
                get_report(hid, type, id, size, false);
            } else if (hid != NULL) {
                set_report(hid, type, id, size, fill, false);
            }
            break;
        }
        case HID_INPUTS_OP_SUSPEND:
        case HID_INPUTS_OP_RESUME:
        case HID_INPUTS_OP_RESET:
        case HID_INPUTS_OP_CONFIGURE: {
            device_op(op - HID_INPUTS_OP_SUSPEND, next());
            break;
        }
        case HID_INPUTS_OP_UNPLUG: {
            fake_hc_plug(hc, 1, NULL);
            plugged = false;
            fake_hc_run(hc, 20);
            break;
        }
        case HID_INPUTS_OP_PLUG: {
            plug();
            break;
        }
        case HID_INPUTS_OP_FAIL_ALLOC: {
            glue_fail_alloc(1 + next() % 32);
            break;
        }
        case HID_INPUTS_OP_FAIL_SUBMIT: {
            static const int statuses[] = {
                TENDRIL_ERR_NO_MEMORY, TENDRIL_ERR_IO, TENDRIL_ERR_BANDWIDTH,
                TENDRIL_ERR_CONTROLLER
            };
            uint8_t n = next();
            uint8_t count = next();
            uint8_t how = next();
            fake_hc_fail_op(
                FAKE_HC_OP_SUBMIT, 1 + n % 8, 1 + count % 4, statuses[how % 4], (how & 0x80) != 0
            );
            break;
        }
        case HID_INPUTS_OP_ACTION: {
            action_read();
            break;
        }
        case HID_INPUTS_OP_WAKE: {
            (void)fake_hc_wake(hc, 1);
            break;
        }
        case HID_INPUTS_OP_SLEEP: {
            bool wake = (next() & 1) != 0;
            if (tendril_hc_suspend(hc, wake) == TENDRIL_OK) {
                (void)tendril_hc_resume(hc);
            }
            break;
        }
        case HID_INPUTS_OP_HC_FAIL: {
            fake_hc_fail(hc);
            fake_hc_run(hc, 50);
            break;
        }
        case HID_INPUTS_OP_HOLD_CLEAR: {
            clear_holds = next();
            break;
        }
        default: {
            model.stall_get_report = (next() & 1) != 0;
            model.feature_size = next();
            for (size_t i = 0; i < model.feature_size; i++) {
                model.feature[i] = next();
            }
            break;
        }
    }
}

// The device: its configuration, built from the header

static uint8_t desc[MAX_DESC];
static uint8_t config[128];

static size_t put_hid_descriptor(uint8_t *out, uint8_t variant, uint8_t count, uint16_t length) {
    size_t n = 0;
    out[n++] = 9;
    out[n++] = TENDRIL_DT_HID;
    out[n++] = 0x11;
    out[n++] = 0x01;
    out[n++] = 0;
    out[n++] = 1;
    if ((variant & HID_INPUTS_PHYSICAL) != 0) {
        out[n++] = 0x23;
        out[n++] = 0;
        out[n++] = 0;
        out[5] = 2;
    }
    out[n++] = TENDRIL_DT_HID_REPORT;
    out[n++] = (uint8_t)length;
    out[n++] = (uint8_t)(length >> 8);
    out[0] = (uint8_t)n;
    if ((variant & HID_INPUTS_RAW_COUNT) != 0) {
        out[5] = count;
    }
    if ((variant & HID_INPUTS_SHORT) != 0) {
        out[0] = 6;
        n = 6;
    }
    return n;
}

static size_t put_endpoint(uint8_t *out, uint8_t address, uint16_t max_packet, uint8_t interval) {
    out[0] = 7;
    out[1] = TENDRIL_DT_ENDPOINT;
    out[2] = address;
    out[3] = TENDRIL_ENDPOINT_XFER_INT;
    out[4] = (uint8_t)max_packet;
    out[5] = (uint8_t)(max_packet >> 8);
    out[6] = interval;
    return 7;
}

static void setup(void) {
    uint8_t cb = next();
    uint8_t intf = next();
    uint8_t ids = next();
    uint8_t ep = next();
    uint8_t raw_packet = next();
    uint8_t variant = next();
    uint8_t count = next();
    int8_t delta = (int8_t)next();

    memset(&callbacks, 0, sizeof(struct tendril_hid_callbacks));
    tracking = (cb & HID_INPUTS_CB_TRACK) != 0;
    if (tracking) {
        callbacks.attach = on_attach;
        callbacks.detach = on_detach;
    }
    if ((cb & HID_INPUTS_CB_REPORT) != 0) {
        callbacks.report = on_report;
    }
    if ((cb & HID_INPUTS_CB_KEY) != 0) {
        callbacks.key = on_key;
    }
    if ((cb & HID_INPUTS_CB_POINTER) != 0) {
        callbacks.pointer = on_pointer;
    }
    if ((cb & HID_INPUTS_CB_CONTROL) != 0) {
        callbacks.control = on_control;
    }
    if ((cb & HID_INPUTS_CB_DIGITISER) != 0) {
        callbacks.digitiser = on_digitiser;
    }
    uint32_t flags = (cb & HID_INPUTS_CB_BOOT_PROTOCOL) != 0 ? TENDRIL_HID_BOOT_PROTOCOL : 0;
    tendril_hid_register(&callbacks, flags);

    size_t desc_len = next16() % (MAX_DESC + 1);
    for (size_t i = 0; i < desc_len; i++) {
        desc[i] = next();
    }
    static const int speeds[] = {
        TENDRIL_SPEED_LOW, TENDRIL_SPEED_FULL, TENDRIL_SPEED_HIGH, TENDRIL_SPEED_HIGH
    };
    int speed = speeds[ep & 3];
    uint8_t protocol = intf & 3;
    model_hid_init(&model, desc, desc_len, protocol, speed);
    model.control_hook = control_hook;
    model.transfer_hook = transfer_hook;
    model.device.intercept = intercept;
    model.feature_size = next();
    for (size_t i = 0; i < model.feature_size; i++) {
        model.feature[i] = next();
    }
    model.stall_get_report = (intf & HID_INPUTS_STALL_GET_REPORT) != 0;

    uint16_t vendor = FUZZ_VENDOR;
    uint16_t product = FUZZ_PRODUCT;
    quirk_row.quirks = ids & HID_INPUTS_QUIRKS;
    if ((ids & HID_INPUTS_BUILTIN) != 0) {
        vendor = builtin_ids[ids % 4][0];
        product = builtin_ids[ids % 4][1];
    }
    model.device_desc[8] = (uint8_t)vendor;
    model.device_desc[9] = (uint8_t)(vendor >> 8);
    model.device_desc[10] = (uint8_t)product;
    model.device_desc[11] = (uint8_t)(product >> 8);

    uint16_t max_packet;
    switch ((ep >> HID_INPUTS_PACKET_SHIFT) & 3) {
        case 0: {
            max_packet = speed == TENDRIL_SPEED_LOW ? 8 : 64;
            break;
        }
        case 1: {
            max_packet = 8;
            break;
        }
        case 2: {
            max_packet = 64;
            break;
        }
        default: {
            max_packet = raw_packet;
            break;
        }
    }
    static const uint8_t intervals[] = { 1, 4, 10, 255 };
    uint8_t interval = intervals[(ep >> HID_INPUTS_INTERVAL_SHIFT) & 3];
    long declared = (long)desc_len;
    if ((variant & HID_INPUTS_LENGTH_DELTA) != 0) {
        declared += delta;
    }
    declared = declared < 0 ? 0 : declared;

    uint8_t hid_desc[16];
    size_t hid_len = put_hid_descriptor(hid_desc, variant, count, (uint16_t)declared);
    static const uint8_t subclasses[] = { 0, 1, 2, 1 };
    size_t num_interfaces = (variant & HID_INPUTS_TWO) != 0 ? 2 : 1;
    size_t n = 9;
    for (size_t k = 0; k < num_interfaces; k++) {
        config[n++] = 9;
        config[n++] = TENDRIL_DT_INTERFACE;
        config[n++] = (uint8_t)k;
        config[n++] = 0;
        size_t num_eps_at = n++;
        config[n++] = (intf & HID_INPUTS_NOT_HID) != 0 ? 0xff : TENDRIL_CLASS_HID;
        config[n++] = subclasses[(intf >> HID_INPUTS_SUBCLASS_SHIFT) & 3];
        config[n++] = protocol;
        config[n++] = 0;
        size_t placement = variant & 3;
        if (placement == HID_INPUTS_BARE_FIRST) {
            static const uint8_t bare[] = { 9, TENDRIL_DT_HID, 0x11, 0x01, 0, 1, 0x23, 0, 0 };
            memcpy(config + n, bare, sizeof(bare));
            n += sizeof(bare);
        }
        if (placement == 0 || placement == HID_INPUTS_BARE_FIRST) {
            memcpy(config + n, hid_desc, hid_len);
            n += hid_len;
        }
        size_t num_eps = 0;
        if ((intf & HID_INPUTS_NO_IN) == 0) {
            n += put_endpoint(config + n, (uint8_t)(0x81 + 2 * k), max_packet, interval);
            num_eps++;
        }
        if ((intf & HID_INPUTS_OUT) != 0) {
            n += put_endpoint(config + n, (uint8_t)(0x02 + 2 * k), max_packet, interval);
            num_eps++;
        }
        if (placement == HID_INPUTS_AFTER_ENDPOINTS) {
            memcpy(config + n, hid_desc, hid_len);
            n += hid_len;
        }
        config[num_eps_at] = (uint8_t)num_eps;
    }
    static const uint8_t head[] = { 9, TENDRIL_DT_CONFIGURATION, 0, 0, 1, 1, 0, 0xa0, 50 };
    memcpy(config, head, sizeof(head));
    config[2] = (uint8_t)n;
    config[3] = (uint8_t)(n >> 8);
    config[4] = (uint8_t)num_interfaces;
    model.configs[0] = config;
}

int LLVMFuzzerTestOneInput(const uint8_t *data, size_t size) {
    static bool quirks_added;
    if (!quirks_added) {
        quirks_added = true;
        if (tendril_quirks_add(TENDRIL_QUIRKS_HID, &quirk_list) != TENDRIL_OK) {
            abort();
        }
    }
    glue_reset();
    input.data = data;
    input.size = size;
    input.pos = 0;
    memset(&control_answers, 0, sizeof(struct directives));
    memset(&transfer_answers, 0, sizeof(struct directives));
    num_lives = 0;
    outstanding = 0;
    num_actions = 0;
    clear_holds = 0;
    plugged = false;
    in_call = false;
    setup();

    hc = fake_hc_add(1);
    if (hc == NULL) {
        abort();
    }
    // Operations before the device comes, to shape its setting up.
    size_t early = next() % 16;
    for (size_t i = 0; i < early; i++) {
        run_op();
    }
    plug();
    for (size_t i = 0; i < MAX_OPS && input.pos < input.size; i++) {
        if (glue_time() >= TIME_BUDGET_NS) {
            break;
        }
        run_op();
    }
    num_actions = 0;
    fake_hc_plug(hc, 1, NULL);
    fake_hc_run(hc, 500);
    glue_fail_alloc(0);
    fake_hc_remove(hc);
    expect(num_lives == 0 || !tracking, "an interface never detached");
    expect(outstanding == 0, "a completion never came");
    if (glue_outstanding() != 0) {
        fprintf(stderr, "fuzz_hid: %zu allocations left\n", glue_outstanding());
        abort();
    }
    return 0;
}
