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

// A mass storage device that the input describes, its transport, command set,
// quirks, units, and faults, run through what an embedder may ask of the
// driver, its arguments the input's too, while the device's answers are
// changed as the input says: stalled, failed, held, cut short, or replaced.
//
// The input is the device's description, then a 16-bit length and that many
// bytes of operations, then the tape of changes to the answers (see
// perturb()). Missing bytes read as 0, and an answer past the tape's end is
// the model's.

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <tendril/msc.h>
#include <tendril/tendril.h>
#include <host/fake_hc.h>
#include <host/glue.h>
#include <host/model.h>
#include <host/model_msc.h>

int LLVMFuzzerTestOneInput(const uint8_t *data, size_t size);

struct input {
    const uint8_t *data;
    size_t size;
    size_t pos;
};

static uint8_t next(struct input *in) {
    return in->pos < in->size ? in->data[in->pos++] : 0;
}

static uint16_t next16(struct input *in) {
    uint16_t low = next(in);
    return (uint16_t)(low | next(in) << 8);
}

// The fake time the operations may run the controller for.
#define BUDGET_MS 60000
// The units, and the requests' and commands' buffers, kept track of.
#define UNITS 16
#define MAX_BUFFER ((size_t)2 * 1024 * 1024)
// Operations run from within callbacks, one inside another.
#define MAX_DEPTH 2

// What the units do from within the driver's callbacks: run as many of the
// next operations as the next byte says, up to 3.
#define REACT_ATTACH 0x01
#define REACT_REQUEST 0x02
#define REACT_COMMAND 0x04
#define REACT_CHECK 0x08
#define REACT_CHANGED 0x10

struct unit {
    struct tendril_msc_lun *lun;
    // Requests, commands, and medium checks of the unit not done yet.
    size_t open;
    bool checking;
    // Requests complete in the order they were submitted.
    uint64_t submitted;
    uint64_t completed;
};

struct request {
    struct tendril_msc_request req;
    size_t unit;
    uint64_t seq;
    uint8_t *buf;
    size_t size;
    // Its data, where it reads well, must be what the model holds.
    bool verify;
    size_t model_lun;
    size_t block_size;
};

struct command {
    size_t unit;
    uint8_t *data;
    size_t len;
    uint8_t *sense;
};

// Buffers of commands that have no `done`, kept until the device is gone.
#define ORPHANS 64

static struct model_msc model;
static struct input script;
static struct input tape;
static struct tendril_hc *controller;
static struct unit units[UNITS];
static size_t open_total;
static size_t in_call;
static size_t depth;
static uint8_t reactions;
// Whether every answer was the model's own, and no command or write could have
// changed what the model holds, so that a read gives model_msc_pattern().
static bool pristine;
static void *orphans[ORPHANS];
static size_t num_orphans;
static struct tendril_quirk quirk_row;
static struct tendril_quirk_list quirk_list = { &quirk_row, 1, NULL };

static void fail(const char *why) {
    fprintf(stderr, "fuzz_msc: %s\n", why);
    abort();
}

// The driver's callbacks never run during a call into it (see docs/API.md,
// Conventions).
static void callback_entered(void) {
    if (in_call != 0) {
        fail("a callback ran during a call into the driver");
    }
}

static size_t unit_of(struct tendril_msc_lun *lun) {
    for (size_t i = 0; i < UNITS; i++) {
        if (units[i].lun == lun) {
            return i;
        }
    }
    fail("a callback came for a unit not attached");
    return 0;
}

static void react(uint8_t when);

// Callbacks

static void on_attach(struct tendril_msc_lun *lun) {
    callback_entered();
    for (size_t i = 0; i < UNITS; i++) {
        if (units[i].lun == lun) {
            fail("a unit attached twice");
        }
    }
    for (size_t i = 0; i < UNITS; i++) {
        if (units[i].lun == NULL) {
            memset(&units[i], 0, sizeof(struct unit));
            units[i].lun = lun;
            react(REACT_ATTACH);
            return;
        }
    }
    fail("more units attached than a device has");
}

static void on_detach(struct tendril_msc_lun *lun) {
    callback_entered();
    struct unit *u = &units[unit_of(lun)];
    if (u->open != 0) {
        fail("a unit detached before its requests completed");
    }
    u->lun = NULL;
}

static void on_changed(struct tendril_msc_lun *lun) {
    callback_entered();
    (void)unit_of(lun);
    react(REACT_CHANGED);
}

static const struct tendril_msc_callbacks callbacks = {
    .attach = on_attach,
    .detach = on_detach,
    .medium_changed = on_changed
};

static void request_done(struct tendril_msc_request *req) {
    callback_entered();
    struct request *r = req->context;
    struct unit *u = &units[r->unit];
    if (u->lun != req->internal.lun || u->open == 0) {
        fail("a request completed for a unit gone");
    }
    if (r->seq != u->completed + 1) {
        fail("requests completed out of order");
    }
    u->completed = r->seq;
    if (req->status < TENDRIL_OK || req->status > TENDRIL_ERR_RESET) {
        fail("a request completed with no status");
    }
    // A medium swapped meanwhile may have moved other blocks.
    if (r->verify && pristine && req->status == TENDRIL_OK) {
        for (size_t i = 0; i < r->size; i++) {
            uint64_t lba = req->lba + i / r->block_size;
            size_t offset = i % r->block_size;
            uint8_t want = model_msc_pattern(r->model_lun, lba, offset);
            if (r->buf[i] != want) {
                fprintf(
                    stderr, "fuzz_msc: unit %zu, block %llu, byte %zu: %02x, not %02x\n",
                    r->model_lun, (unsigned long long)lba, offset, r->buf[i], want
                );
                fail("a read gave other data than the device holds");
            }
        }
    }
    u->open--;
    open_total--;
    free(r->buf);
    free(r);
    react(REACT_REQUEST);
}

static void command_done(void *ctx, int status, int scsi_status, size_t actual) {
    callback_entered();
    struct command *c = ctx;
    struct unit *u = &units[c->unit];
    if (u->open == 0) {
        fail("a command completed for a unit gone");
    }
    if (status < TENDRIL_OK || status > TENDRIL_ERR_RESET || scsi_status < 0 || scsi_status > 0xff
     || actual > c->len) {
        fail("a command completed with an impossible outcome");
    }
    u->open--;
    open_total--;
    free(c->data);
    free(c->sense);
    free(c);
    react(REACT_COMMAND);
}

static void check_done(void *ctx, int status) {
    callback_entered();
    struct unit *u = ctx;
    if (!u->checking || u->open == 0) {
        fail("a medium check completed twice");
    }
    if (status < TENDRIL_OK || status > TENDRIL_ERR_RESET) {
        fail("a medium check completed with no status");
    }
    u->checking = false;
    u->open--;
    open_total--;
    react(REACT_CHECK);
}

// The model's answers, changed as the tape says: each answer takes a byte,
// whose low 3 bits pick what becomes of it.
static int perturb(
    struct model_msc *msc,
    uint8_t address,
    bool in,
    uint8_t *data,
    size_t length,
    size_t *actual,
    int status
) {
    static const int errors[] = {
        TENDRIL_ERR_STALL, TENDRIL_ERR_IO, TENDRIL_ERR_BABBLE, TENDRIL_ERR_STALL
    };
    (void)msc;
    (void)address;
    if (tape.pos >= tape.size) {
        return status;
    }
    uint8_t pick = next(&tape);
    switch (pick & 7) {
        case 4:
        case 5: {
            pristine = false;
            return errors[(pick >> 3) & 3];
        }
        case 6: {
            pristine = false;
            return MODEL_PENDING;
        }
        case 7: {
            // As long as the next byte, or two with bit 3, says, and for IN
            // the bytes that follow.
            pristine = false;
            size_t n = (pick & 8) != 0 ? next16(&tape) : next(&tape);
            n = n < length ? n : length;
            for (size_t i = 0; in && i < n; i++) {
                data[i] = next(&tape);
            }
            *actual = n;
            return TENDRIL_OK;
        }
        default: {
            return status;
        }
    }
}

// Operations

#define OP_RUN 0
#define OP_READ 1
#define OP_WRITE 2
#define OP_FLUSH 3
#define OP_BAD_REQUEST 4
#define OP_COMMAND 5
#define OP_CHECK 6
#define OP_SYNC 7
#define OP_MEDIUM 8
#define OP_ATTENTION 9
#define OP_PAUSE 10
#define OP_FAULT 11
#define OP_SUSPEND 12
#define OP_RESUME 13
#define OP_RESET 14
#define OP_CONFIGURE 15
#define OP_REPLUG 16
#define OP_ALLOC_FAIL 17
#define OP_HC_OP_FAIL 18
#define OP_ACCESSORS 19
#define OP_HC_FAIL 20
#define OP_READY 21
#define OPS 22

// The next attached unit from the one the script names, or NULL.
static struct unit *pick_unit(void) {
    size_t from = next(&script);
    for (size_t i = 0; i < UNITS; i++) {
        struct unit *u = &units[(from + i) % UNITS];
        if (u->lun != NULL) {
            return u;
        }
    }
    return NULL;
}

static uint64_t pick_lba(uint64_t blocks) {
    uint8_t b = next(&script);
    uint64_t small = b >> 3;
    switch (b & 7) {
        case 0: {
            return 0;
        }
        case 1: {
            return blocks - 1 - small;
        }
        case 2: {
            return blocks + small;
        }
        case 3: {
            return UINT64_MAX - small;
        }
        case 4: {
            return blocks / 2;
        }
        case 5: {
            return (uint64_t)0xffffffff - small;
        }
        default: {
            return small;
        }
    }
}

static size_t pick_count(uint64_t lba, uint64_t blocks) {
    uint8_t b = next(&script);
    uint64_t rest = lba < blocks ? blocks - lba : 0;
    switch (b & 7) {
        case 0: {
            return 0;
        }
        case 1: {
            return (size_t)rest;
        }
        case 2: {
            return (size_t)rest + 1;
        }
        case 3: {
            return SIZE_MAX - (b >> 3);
        }
        case 4: {
            return 64 + (size_t)(b >> 3) * 64;
        }
        default: {
            return 1 + (b >> 3);
        }
    }
}

static int call_submit(struct tendril_msc_lun *lun, struct tendril_msc_request *req) {
    in_call++;
    int st = tendril_msc_submit(lun, req);
    in_call--;
    return st;
}

static void op_request(int op) {
    struct unit *u = pick_unit();
    if (u == NULL) {
        return;
    }
    struct tendril_msc_lun *lun = u->lun;
    uint64_t blocks = tendril_msc_blocks(lun);
    size_t block_size = tendril_msc_block_size(lun);
    bool present = tendril_msc_present(lun);
    bool protected = tendril_msc_write_protected(lun);
    struct request *r = calloc(1, sizeof(struct request));
    if (r == NULL) {
        abort();
    }
    r->req.op = op;
    r->req.done = request_done;
    r->req.context = r;
    r->unit = (size_t)(u - units);
    bool valid = true;
    if (op != TENDRIL_MSC_FLUSH) {
        r->req.lba = pick_lba(blocks);
        r->req.count = pick_count(r->req.lba, blocks);
        // A request the driver takes needs all its blocks' room, which is kept
        // within reason.
        bool fits = r->req.lba < blocks && r->req.count <= blocks - r->req.lba;
        if (fits && block_size != 0 && r->req.count > MAX_BUFFER / block_size) {
            r->req.count = MAX_BUFFER / block_size;
        }
        valid = present && r->req.count != 0 && r->req.lba < blocks
             && r->req.count <= blocks - r->req.lba && (op != TENDRIL_MSC_WRITE || !protected);
        r->size = valid ? r->req.count * block_size : 1;
        r->buf = malloc(r->size);
        if (r->buf == NULL) {
            abort();
        }
        memset(r->buf, 0x5a, r->size);
        r->req.buffer = r->buf;
        r->block_size = block_size;
        r->model_lun = tendril_msc_lun_number(lun);
        bool same_blocks = r->model_lun < model.num_luns
                        && model.luns[r->model_lun].block_size == block_size;
        r->verify = op == TENDRIL_MSC_READ && pristine && same_blocks
                 && (model.layout & MODEL_MSC_AUTO_CDROM) == 0;
    }
    if (op == TENDRIL_MSC_WRITE) {
        pristine = false;
    }
    r->seq = u->submitted + 1;
    int st = call_submit(lun, &r->req);
    if (st == TENDRIL_OK) {
        if (!valid) {
            fail("the driver took a request it should have refused");
        }
        u->submitted = r->seq;
        u->open++;
        open_total++;
        return;
    }
    if (st == TENDRIL_ERR_INVALID && valid) {
        fail("the driver refused a request it should have taken");
    }
    free(r->buf);
    free(r);
}

// Requests that the driver must refuse: an unknown operation, no `done`, or no
// buffer.
static void op_bad_request(void) {
    struct unit *u = pick_unit();
    if (u == NULL) {
        return;
    }
    uint8_t b = next(&script);
    uint8_t one[1];
    struct tendril_msc_request req;
    memset(&req, 0, sizeof(struct tendril_msc_request));
    req.op = TENDRIL_MSC_FLUSH + 1 + (b & 3);
    req.count = 1;
    req.buffer = one;
    req.done = request_done;
    if ((b & 4) != 0) {
        req.op = TENDRIL_MSC_READ;
        req.done = NULL;
    } else if ((b & 8) != 0) {
        req.op = TENDRIL_MSC_READ;
        req.buffer = NULL;
    }
    if (call_submit(u->lun, &req) == TENDRIL_OK) {
        fail("the driver took a request it should have refused");
    }
}

static void op_command(void) {
    struct unit *u = pick_unit();
    if (u == NULL) {
        return;
    }
    uint8_t cdb[18];
    size_t cdb_len = next(&script) % sizeof(cdb);
    for (size_t i = 0; i < cdb_len; i++) {
        cdb[i] = next(&script);
    }
    uint8_t flags = next(&script);
    size_t len = (flags & 0x80) != 0 ? next16(&script) : next(&script);
    bool in = (flags & 1) != 0;
    bool with_sense = (flags & 2) != 0;
    bool with_done = (flags & 4) == 0 || num_orphans + 3 > ORPHANS;
    bool no_buffer = (flags & 8) != 0;
    struct command *c = calloc(1, sizeof(struct command));
    if (c == NULL) {
        abort();
    }
    c->unit = (size_t)(u - units);
    c->len = len;
    size_t room = len != 0 ? len : 1;
    c->data = no_buffer ? NULL : malloc(room);
    c->sense = with_sense ? malloc(32) : NULL;
    if ((!no_buffer && c->data == NULL) || (with_sense && c->sense == NULL)) {
        abort();
    }
    if (c->data != NULL) {
        memset(c->data, 0xa5, room);
    }
    pristine = false;
    in_call++;
    int st = tendril_msc_command(
        u->lun, cdb, cdb_len, c->data, len, in, c->sense, with_done ? command_done : NULL, c
    );
    in_call--;
    bool valid = cdb_len != 0 && cdb_len <= 16 && (len == 0 || !no_buffer);
    if (st == TENDRIL_OK && !valid) {
        fail("the driver took a command it should have refused");
    }
    if (st == TENDRIL_ERR_INVALID && valid) {
        fail("the driver refused a command it should have taken");
    }
    if (st != TENDRIL_OK) {
        free(c->data);
        free(c->sense);
        free(c);
        return;
    }
    if (with_done) {
        u->open++;
        open_total++;
        return;
    }
    orphans[num_orphans++] = c->data;
    orphans[num_orphans++] = c->sense;
    orphans[num_orphans++] = c;
}

static void op_check(void) {
    struct unit *u = pick_unit();
    if (u == NULL) {
        return;
    }
    bool with_done = (next(&script) & 1) == 0;
    in_call++;
    int st = tendril_msc_check_medium(u->lun, with_done ? check_done : NULL, u);
    in_call--;
    if (st == TENDRIL_ERR_BUSY && !u->checking) {
        fail("a medium check was refused as busy with none under way");
    }
    if (st == TENDRIL_OK && with_done) {
        if (u->checking) {
            fail("a medium check started while another was under way");
        }
        u->checking = true;
        u->open++;
        open_total++;
    }
}

// The synchronous helpers, with arguments that end them before they wait.
static void op_sync(void) {
    struct unit *u = pick_unit();
    if (u == NULL) {
        return;
    }
    uint8_t b = next(&script);
    uint8_t one[1];
    uint64_t blocks = tendril_msc_blocks(u->lun);
    in_call++;
    int st = (b & 1) != 0
           ? tendril_msc_read(u->lun, blocks + (b >> 1), 1, one)
           : tendril_msc_write(u->lun, b >> 1, 0, one);
    in_call--;
    if (st == TENDRIL_OK) {
        fail("a synchronous request past the end went well");
    }
}

static void op_medium(void) {
    size_t lun = next(&script) % MODEL_MSC_LUNS;
    uint8_t b = next(&script);
    if (lun >= model.num_luns) {
        return;
    }
    if ((b & 2) != 0) {
        // Another medium, of other blocks.
        static const size_t sizes[] = { 512, 2048, 4096, 1024 };
        static const uint64_t counts[] = { 64, 8, 2048, 1 };
        uint8_t type = model.luns[lun].type;
        bool removable = model.luns[lun].removable;
        model_msc_lun(&model, lun, type, sizes[(b >> 2) & 3], counts[(b >> 4) & 3]);
        model.luns[lun].removable = removable;
        pristine = false;
    }
    model_msc_change(&model, lun, (b & 1) != 0);
}

static void op_attention(void) {
    size_t lun = next(&script) % MODEL_MSC_LUNS;
    uint8_t asc = next(&script);
    uint8_t ascq = next(&script);
    if (lun < model.num_luns) {
        model_msc_unit_attention(&model, lun, asc, ascq);
    }
}

static void add_fault(struct input *in) {
    static const int opcodes[] = {
        MODEL_MSC_ANY, 0x00, 0x03, 0x12, 0x1a, 0x1b, 0x25, 0x28, 0x2a, 0x35, 0x5a, 0x88, 0x8a,
        0x9e, 0xa0, 0x1e
    };
    uint8_t kind = next(in) % 37;
    struct model_msc_fault f;
    f.kind = kind < 25 ? kind + 1 : kind - 25 + 32;
    f.opcode = opcodes[next(in) % (sizeof(opcodes) / sizeof(int))];
    f.skip = next(in) % 8;
    f.count = next(in) % 4;
    if (f.count == 0) {
        f.count = SIZE_MAX;
    }
    f.value = (uint32_t)next(in) << 16;
    f.value |= next16(in);
    f.bytes = (size_t)next(in) * 32;
    if (model.num_faults < MODEL_MSC_FAULTS) {
        *model_msc_fault(&model, f.kind, f.opcode) = f;
    }
    pristine = false;
}

static void dev_done(void *ctx, int status) {
    (void)ctx;
    if (status < TENDRIL_OK || status > TENDRIL_ERR_RESET) {
        fail("a device operation completed with no status");
    }
}

static void op_device(int op) {
    struct tendril_device *dev = tendril_hc_port_device(controller, 1);
    uint8_t b = next(&script);
    if (dev == NULL) {
        return;
    }
    void (*done)(void *, int) = (b & 0x80) != 0 ? NULL : dev_done;
    switch (op) {
        case OP_SUSPEND: {
            (void)tendril_device_suspend(dev, (b & 1) != 0, done, NULL);
            break;
        }
        case OP_RESUME: {
            (void)tendril_device_resume(dev, done, NULL);
            break;
        }
        case OP_RESET: {
            (void)tendril_device_reset(dev, done, NULL);
            break;
        }
        default: {
            (void)tendril_device_set_configuration(dev, (uint8_t)(b % 3), done, NULL);
            break;
        }
    }
}

static void op_hc_op_fail(void) {
    static const int statuses[] = {
        TENDRIL_ERR_NO_MEMORY, TENDRIL_ERR_IO, TENDRIL_ERR_BUSY, TENDRIL_ERR_UNSUPPORTED,
        TENDRIL_ERR_CONTROLLER, TENDRIL_ERR_NO_DEVICE, TENDRIL_ERR_TIMEOUT, TENDRIL_ERR_STALL
    };
    uint8_t a = next(&script);
    uint8_t b = next(&script);
    fake_hc_fail_op(
        a % FAKE_HC_OPS, 1 + (b & 3), 1 + ((b >> 2) & 3), statuses[(b >> 4) & 7], (a & 0x80) != 0
    );
}

// What the accessors give must hold together.
static void op_accessors(void) {
    for (size_t i = 0; i < UNITS; i++) {
        struct tendril_msc_lun *lun = units[i].lun;
        if (lun == NULL) {
            continue;
        }
        if (tendril_msc_device(lun) == NULL) {
            fail("a unit has no device");
        }
        tendril_msc_set_user(lun, &units[i]);
        if (tendril_msc_user(lun) != &units[i]) {
            fail("a unit lost its user pointer");
        }
        (void)tendril_msc_type(lun);
        (void)tendril_msc_removable(lun);
        bool present = tendril_msc_present(lun);
        uint64_t blocks = tendril_msc_blocks(lun);
        size_t block_size = tendril_msc_block_size(lun);
        if (present && (blocks == 0 || block_size == 0 || block_size > 0x10000)) {
            fail("a medium present has no blocks");
        }
        if (!present && (blocks != 0 || block_size != 0)) {
            fail("a unit without a medium has blocks");
        }
        if (strlen(tendril_msc_vendor(lun)) > 8 || strlen(tendril_msc_product(lun)) > 16
         || strlen(tendril_msc_revision(lun)) > 4) {
            fail("a unit's identification is too long");
        }
    }
}

static void run_op(void) {
    uint8_t op = next(&script) % OPS;
    switch (op) {
        case OP_RUN: {
            uint8_t b = next(&script);
            // Not from within a callback, as the fake controller does not
            // nest.
            if (depth == 0) {
                fake_hc_run(controller, 1 + (uint64_t)b * 8);
            }
            break;
        }
        case OP_READ: {
            op_request(TENDRIL_MSC_READ);
            break;
        }
        case OP_WRITE: {
            op_request(TENDRIL_MSC_WRITE);
            break;
        }
        case OP_FLUSH: {
            op_request(TENDRIL_MSC_FLUSH);
            break;
        }
        case OP_BAD_REQUEST: {
            op_bad_request();
            break;
        }
        case OP_COMMAND: {
            op_command();
            break;
        }
        case OP_CHECK: {
            op_check();
            break;
        }
        case OP_SYNC: {
            op_sync();
            break;
        }
        case OP_MEDIUM: {
            op_medium();
            break;
        }
        case OP_ATTENTION: {
            op_attention();
            break;
        }
        case OP_PAUSE: {
            model.pause = !model.pause;
            break;
        }
        case OP_FAULT: {
            add_fault(&script);
            break;
        }
        case OP_SUSPEND:
        case OP_RESUME:
        case OP_RESET:
        case OP_CONFIGURE: {
            op_device(op);
            break;
        }
        case OP_REPLUG: {
            if (depth == 0) {
                fake_hc_plug(controller, 1, NULL);
                fake_hc_run(controller, 1 + next(&script));
                fake_hc_plug(controller, 1, &model.device);
            }
            break;
        }
        case OP_ALLOC_FAIL: {
            glue_fail_alloc(1 + next(&script) % 64);
            break;
        }
        case OP_HC_OP_FAIL: {
            op_hc_op_fail();
            break;
        }
        case OP_ACCESSORS: {
            op_accessors();
            break;
        }
        case OP_READY: {
            // The drivers' busy hooks.
            (void)tendril_hc_ready(controller);
            break;
        }
        default: {
            // The controller dying is rare, as it ends the run.
            if (next(&script) == 0xa5) {
                fake_hc_fail(controller);
            }
            break;
        }
    }
}

static void react(uint8_t when) {
    if ((reactions & when) == 0 || depth >= MAX_DEPTH || script.pos >= script.size) {
        return;
    }
    depth++;
    for (size_t n = next(&script) % 4; n != 0; n--) {
        run_op();
    }
    depth--;
}

// The device

static void build_model(struct input *in) {
    static const int speeds[] = {
        TENDRIL_SPEED_FULL, TENDRIL_SPEED_HIGH, TENDRIL_SPEED_SUPER, TENDRIL_SPEED_LOW
    };
    static const uint8_t subclasses[] = { 0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0xff };
    static const uint8_t protocols[] = { 0x00, 0x01, 0x02, 0x50, 0x62, 0xff, 0x50, 0x06 };
    static const uint8_t types[] = { 0x00, 0x00, 0x05, 0x07, 0x0e, 0x1f, 0x01, 0x60 };
    static const size_t sizes[] = { 512, 512, 2048, 4096, 520, 0, 1, 0x20000 };
    static const uint64_t counts[] = {
        64, 1, 8, 2048, 0, (uint64_t)0x100000000, (uint64_t)0x100000040, 0xffffffff
    };
    static const size_t raw_sizes[] = { 2352, 2340, 0, 512 };

    uint8_t b = next(in);
    int wire = b & 3;
    int speed = speeds[(b >> 2) & 3];
    model_msc_init(&model, wire, speed);
    // The device's IDs, of a built-in quirk row or of the row added here,
    // which takes the input's quirks.
    if ((b & 0x10) != 0) {
        uint16_t vendor = next16(in);
        uint16_t product = next16(in);
        model_msc_set_ids(&model, vendor, product, next16(in));
    }
    quirk_row.vendor = 0x1234;
    quirk_row.product = 0x0301;
    quirk_row.bcd_min = 0x0000;
    quirk_row.bcd_max = 0xffff;
    quirk_row.quirks = (uint32_t)next(in) | (uint32_t)next(in) << 8;
    quirk_row.quirks |= (uint32_t)(next(in) & 0x1f) << 16;
    b = next(in);
    if ((b & 0x80) != 0) {
        model_msc_set_interface(&model, subclasses[b & 7], protocols[(b >> 3) & 7]);
    }
    uint32_t layout = next16(in) & 0x7ff;
    model.alt0_protocol = next(in);
    b = next(in);
    model.descriptor_sense = (b & 0x01) != 0;
    model.deferred_sense = (b & 0x02) != 0;
    model.no_mode_sense6 = (b & 0x04) != 0;
    model.no_mode_sense10 = (b & 0x08) != 0;
    model.no_read_capacity16 = (b & 0x10) != 0;
    model.no_sync_cache = (b & 0x20) != 0;
    model.capacity_off_by_one = (b & 0x40) != 0;
    model.stall_short = (b & 0x80) != 0;
    b = next(in);
    model.take_unwanted = (b & 0x01) != 0;
    model.adsc_stall = (b & 0x02) != 0;
    model.inquiry_ua = (b & 0x04) != 0;
    model.sense_keeps_ua = (b & 0x08) != 0;
    model.ua_on_reset = (b & 0x10) != 0;
    model.flat_luns = (b & 0x20) != 0;
    model.odd_luns = (b & 0x40) != 0;
    model.ready_with_streams = (b & 0x80) != 0;
    b = next(in);
    model.stream_exp = (uint8_t)(b & 7) < 6 ? (uint8_t)(b & 7) : 5;
    model.first_config_disk = (b & 0x08) != 0;
    model.first_config_unknown = (b & 0x10) != 0;
    model.msc_interface = (b >> 5) & 1;
    model.report_extra = (b >> 6) & 3;
    b = next(in);
    model.max_lun = (b & 0x80) != 0 ? -1 : b & 0x1f;
    model.inquiry_length = next(in) % 64;
    model.sense_length = next(in) % 32;
    b = next(in);
    model.uas_flip = b & 7;
    if ((b & 0x80) != 0) {
        model.hold_settings = next(in);
    }
    size_t num_luns = 1 + next(in) % 4;
    for (size_t i = 0; i < num_luns; i++) {
        uint8_t type = types[next(in) % 8];
        uint8_t geometry = next(in);
        model_msc_lun(&model, i, type, sizes[geometry & 7], counts[(geometry >> 3) & 7]);
        struct model_msc_lun *u = &model.luns[i];
        if ((geometry & 0x40) != 0) {
            u->reported_block_size = raw_sizes[(geometry >> 7) | ((next(in) & 1) << 1)];
        }
        b = next(in);
        u->removable = (b & 0x01) != 0;
        u->present = (b & 0x02) == 0;
        u->write_protected = (b & 0x04) != 0;
        u->start_required = (b & 0x08) != 0;
        u->change_removes = (b & 0x10) != 0;
        if ((b & 0x20) != 0) {
            model_msc_unit_attention(&model, i, next(in), next(in));
        }
        if ((b & 0x40) != 0) {
            u->not_ready = next(in) % 8;
        }
        if ((b & 0x80) != 0) {
            u->change_after = next(in) % 16;
        }
    }
    model_msc_layout(&model, layout);
    size_t num_faults = next(in) % 9;
    for (size_t i = 0; i < num_faults; i++) {
        add_fault(in);
    }
    model.hook = perturb;
}

int LLVMFuzzerTestOneInput(const uint8_t *data, size_t size) {
    static bool registered;
    glue_reset();
    if (!registered) {
        tendril_msc_register(&callbacks);
        if (tendril_quirks_add(TENDRIL_QUIRKS_MSC, &quirk_list) != TENDRIL_OK) {
            abort();
        }
        registered = true;
    }
    memset(units, 0, sizeof(units));
    open_total = 0;
    in_call = 0;
    depth = 0;
    num_orphans = 0;
    pristine = true;

    struct input head = { data, size, 0 };
    build_model(&head);
    struct fake_hc_options options;
    memset(&options, 0, sizeof(struct fake_hc_options));
    uint8_t b = next(&head);
    options.superspeed = model.device.speed == TENDRIL_SPEED_SUPER ? 1 : 0;
    options.max_streams = b & 0x3f;
    if ((b & 0x40) != 0) {
        options.omit = (uint32_t)1 << FAKE_HC_OP_ALLOC_STREAMS;
    }
    reactions = next(&head);
    size_t length = next16(&head);
    size_t rest = size - (head.pos < size ? head.pos : size);
    length = length < rest ? length : rest;
    script.data = data + (size - rest);
    script.size = length;
    script.pos = 0;
    tape.data = script.data + length;
    tape.size = rest - length;
    tape.pos = 0;
    pristine = model.num_faults == 0 && tape.size == 0;

    controller = fake_hc_add_with(1, &options);
    if (controller != NULL) {
        fake_hc_plug(controller, 1, &model.device);
        uint64_t start = glue_time();
        while (script.pos < script.size && glue_time() - start < (uint64_t)BUDGET_MS * 1000000) {
            run_op();
        }
        fake_hc_run(controller, 3000);
        fake_hc_plug(controller, 1, NULL);
        fake_hc_run(controller, 500);
        fake_hc_remove(controller);
        controller = NULL;
    }
    model.hook = NULL;
    model_msc_free(&model);
    for (size_t i = 0; i < num_orphans; i++) {
        free(orphans[i]);
    }
    if (open_total != 0) {
        fail("requests, commands, or medium checks never completed");
    }
    for (size_t i = 0; i < UNITS; i++) {
        if (units[i].lun != NULL) {
            fail("a unit never detached");
        }
    }
    if (glue_outstanding() != 0) {
        fprintf(stderr, "fuzz_msc: %zu allocations left\n", glue_outstanding());
        abort();
    }
    return 0;
}
