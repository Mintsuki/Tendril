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

// The mass storage class driver over Bulk-Only, CBI, CB, and UAS without
// streams: probing, requests, faults with their recovery, quirks, unplugging,
// and suspending.

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <tendril/msc.h>
#include <tendril/tendril.h>
#include <host/check.h>
#include <host/exercise.h>
#include <host/fake_hc.h>
#include <host/glue.h>
#include <host/model.h>
#include <host/model_hid.h>
#include <host/model_msc.h>
#include <host/model_stream.h>

#define OP_TEST_UNIT_READY 0x00
#define OP_REQUEST_SENSE 0x03
#define OP_INQUIRY 0x12
#define OP_MODE_SENSE6 0x1a
#define OP_START_STOP_UNIT 0x1b
#define OP_READ_CAPACITY10 0x25
#define OP_READ10 0x28
#define OP_WRITE10 0x2a
#define OP_SYNC_CACHE10 0x35
#define OP_MODE_SENSE10 0x5a
#define OP_READ16 0x88
#define OP_WRITE16 0x8a
#define OP_SERVICE_ACTION_IN16 0x9e
#define OP_REPORT_LUNS 0xa0

#define KEY_NOT_READY 0x2
#define KEY_MEDIUM_ERROR 0x3
#define KEY_ILLEGAL_REQUEST 0x5
#define KEY_UNIT_ATTENTION 0x6
#define KEY_DATA_PROTECT 0x7
#define KEY_ABORTED 0xb

#define SCSI_GOOD 0x00
#define SCSI_CHECK 0x02
#define SCSI_BUSY 0x08
#define SCSI_TASK_SET_FULL 0x28

#define LUNS 16
// Long enough for every probe, its waits for units becoming ready included.
#define SETTLE_MS 120000

struct seen {
    struct tendril_msc_lun *luns[LUNS];
    size_t attaches;
    size_t detaches;
    size_t changes;
    size_t open_at_detach;
};

static struct seen seen;
static size_t open_requests;

static void on_attach(struct tendril_msc_lun *lun) {
    unsigned int n = tendril_msc_lun_number(lun);
    if (n < LUNS) {
        seen.luns[n] = lun;
    }
    seen.attaches++;
}

static void on_detach(struct tendril_msc_lun *lun) {
    unsigned int n = tendril_msc_lun_number(lun);
    if (n < LUNS) {
        seen.luns[n] = NULL;
    }
    seen.open_at_detach += open_requests;
    seen.detaches++;
}

static void on_changed(struct tendril_msc_lun *lun) {
    (void)lun;
    seen.changes++;
}

static const struct tendril_msc_callbacks callbacks = {
    .attach = on_attach,
    .detach = on_detach,
    .medium_changed = on_changed
};

static struct tendril_hc *plug(struct model_msc *m) {
    memset(&seen, 0, sizeof(struct seen));
    open_requests = 0;
    tendril_msc_register(&callbacks);
    struct tendril_hc *hc = fake_hc_add(1);
    fake_hc_plug(hc, 1, &m->device);
    return hc;
}

static struct tendril_hc *start(struct model_msc *m) {
    struct tendril_hc *hc = plug(m);
    CHECK(fake_hc_settle(hc, SETTLE_MS));
    return hc;
}

static void finish(struct tendril_hc *hc, struct model_msc *m) {
    fake_hc_remove(hc);
    CHECK(seen.attaches == seen.detaches);
    CHECK(seen.open_at_detach == 0);
    model_msc_free(m);
}

// Plugs a device in until it settles, then takes it away: how many units
// attached, and whether unit 0 had a medium.
static size_t plug_once(struct model_msc *m, bool *present) {
    struct tendril_hc *hc = start(m);
    *present = seen.luns[0] != NULL && tendril_msc_present(seen.luns[0]);
    size_t attaches = seen.attaches;
    finish(hc, m);
    return attaches;
}

// Running requests

struct io {
    struct tendril_msc_request req;
    bool done;
    size_t order;
};

static size_t completions;

static void io_done(struct tendril_msc_request *req) {
    struct io *io = req->context;
    io->done = true;
    io->order = ++completions;
    open_requests--;
}

static int submit(
    struct tendril_msc_lun *lun,
    struct io *io,
    int op,
    uint64_t lba,
    size_t count,
    void *buffer
) {
    memset(io, 0, sizeof(struct io));
    io->req.op = op;
    io->req.lba = lba;
    io->req.count = count;
    io->req.buffer = buffer;
    io->req.done = io_done;
    io->req.context = io;
    if (lun == NULL) {
        return TENDRIL_ERR_NO_DEVICE;
    }
    int st = tendril_msc_submit(lun, &io->req);
    if (st == TENDRIL_OK) {
        open_requests++;
    }
    return st;
}

static bool io_finished(void *ctx) {
    return ((struct io *)ctx)->done;
}

// Runs a request to its end; its status, or -1 where it did not end.
static int run_io(
    struct tendril_hc *hc,
    struct tendril_msc_lun *lun,
    int op,
    uint64_t lba,
    size_t count,
    void *buffer
) {
    // Static, as a request may outlive the call.
    static struct io io;
    int st = submit(lun, &io, op, lba, count, buffer);
    if (st != TENDRIL_OK) {
        return st;
    }
    if (!fake_hc_run_until(hc, io_finished, &io, 600000)) {
        return -1;
    }
    return io.req.status;
}

static uint8_t buf[256 * 1024];
static uint8_t data[256 * 1024];

// Whether `count` blocks from `lba` in `in` are what the device holds.
static bool same(struct model_msc *m, size_t n, uint64_t lba, size_t count, const uint8_t *in) {
    size_t bs = m->luns[n].block_size;
    for (size_t b = 0; b < count; b++) {
        for (size_t i = 0; i < bs; i++) {
            if (in[b * bs + i] != model_msc_byte(m, n, lba + b, i)) {
                return false;
            }
        }
    }
    return true;
}

static void fill(uint8_t *out, size_t size, uint8_t seed) {
    for (size_t i = 0; i < size; i++) {
        out[i] = (uint8_t)(seed + i * 13 + (i >> 9));
    }
}

// Reads blocks of unit `n` and checks them against the device's.
static bool read_back(
    struct tendril_hc *hc,
    struct model_msc *m,
    size_t n,
    uint64_t lba,
    size_t count
) {
    memset(buf, 0xee, count * m->luns[n].block_size);
    int st = run_io(hc, seen.luns[n], TENDRIL_MSC_READ, lba, count, buf);
    return st == TENDRIL_OK && same(m, n, lba, count, buf);
}

// Writes blocks of unit `n` and checks that the device took them.
static bool write_through(
    struct tendril_hc *hc,
    struct model_msc *m,
    size_t n,
    uint64_t lba,
    size_t count,
    uint8_t seed
) {
    fill(data, count * m->luns[n].block_size, seed);
    int st = run_io(hc, seen.luns[n], TENDRIL_MSC_WRITE, lba, count, data);
    return st == TENDRIL_OK && same(m, n, lba, count, data);
}

// Commands from the embedder

struct result {
    bool done;
    int status;
    int scsi_status;
    size_t actual;
};

static void command_done(void *ctx, int status, int scsi_status, size_t actual) {
    struct result *r = ctx;
    r->done = true;
    r->status = status;
    r->scsi_status = scsi_status;
    r->actual = actual;
}

static bool result_done(void *ctx) {
    return ((struct result *)ctx)->done;
}

static int command(
    struct tendril_hc *hc,
    struct tendril_msc_lun *lun,
    const uint8_t *cdb,
    size_t cdb_len,
    void *out,
    size_t len,
    bool in,
    uint8_t *sense,
    struct result *r
) {
    memset(r, 0, sizeof(struct result));
    int st = tendril_msc_command(lun, cdb, cdb_len, out, len, in, sense, command_done, r);
    if (st != TENDRIL_OK) {
        return st;
    }
    if (!fake_hc_run_until(hc, result_done, r, 600000)) {
        return -1;
    }
    return TENDRIL_OK;
}

struct check {
    bool done;
    int status;
};

static void check_done(void *ctx, int status) {
    struct check *c = ctx;
    c->done = true;
    c->status = status;
}

static bool check_finished(void *ctx) {
    return ((struct check *)ctx)->done;
}

// Probes the medium again; the status, or -1 where it did not end.
static int check_medium(struct tendril_hc *hc, struct tendril_msc_lun *lun) {
    static struct check c;
    c.done = false;
    int st = tendril_msc_check_medium(lun, check_done, &c);
    if (st != TENDRIL_OK) {
        return st;
    }
    if (!fake_hc_run_until(hc, check_finished, &c, 600000)) {
        return -1;
    }
    return c.status;
}

static void fault(struct model_msc *m, int kind, int opcode, size_t count) {
    model_msc_fault(m, kind, opcode)->count = count;
}

static void sense_fault(struct model_msc *m, int opcode, uint32_t sense, size_t count) {
    struct model_msc_fault *f = model_msc_fault(m, MODEL_MSC_FAULT_SENSE, opcode);
    f->value = sense;
    f->count = count;
}

// Bulk-Only disks

static void bbb_disk(void) {
    struct model_msc m;
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    struct tendril_hc *hc = start(&m);
    struct tendril_msc_lun *lun = seen.luns[0];
    CHECK(seen.attaches == 1 && lun != NULL);
    if (lun == NULL) {
        finish(hc, &m);
        return;
    }
    CHECK(tendril_msc_present(lun));
    CHECK(!tendril_msc_write_protected(lun));
    CHECK(!tendril_msc_removable(lun));
    CHECK(tendril_msc_type(lun) == 0);
    CHECK(tendril_msc_blocks(lun) == 2048);
    CHECK(tendril_msc_block_size(lun) == 512);
    CHECK(strcmp(tendril_msc_vendor(lun), "Tendril") == 0);
    CHECK(strcmp(tendril_msc_product(lun), "RAM disk") == 0);
    CHECK(strcmp(tendril_msc_revision(lun), "1.00") == 0);
    CHECK(tendril_msc_device(lun) == tendril_hc_port_device(hc, 1));
    tendril_msc_set_user(lun, &m);
    CHECK(tendril_msc_user(lun) == &m);
    CHECK(m.max_lun_requests == 1);
    CHECK(read_back(hc, &m, 0, 10, 8));
    CHECK(write_through(hc, &m, 0, 100, 4, 0x5a));
    CHECK(run_io(hc, lun, TENDRIL_MSC_FLUSH, 0, 0, NULL) == TENDRIL_OK);
    CHECK(m.luns[0].flushes == 1);
    // The synchronous helpers.
    memset(buf, 0, 4 * 512);
    CHECK(tendril_msc_read(lun, 100, 4, buf) == TENDRIL_OK);
    CHECK(memcmp(buf, data, 4 * 512) == 0);
    fill(data, 2 * 512, 0x33);
    CHECK(tendril_msc_write(lun, 2046, 2, data) == TENDRIL_OK);
    CHECK(same(&m, 0, 2046, 2, data));
    CHECK(tendril_msc_flush(lun) == TENDRIL_OK);
    CHECK(m.luns[0].flushes == 2);
    // Requests the driver refuses.
    CHECK(tendril_msc_read(lun, 2048, 1, buf) == TENDRIL_ERR_INVALID);
    CHECK(tendril_msc_read(lun, 2047, 2, buf) == TENDRIL_ERR_INVALID);
    CHECK(tendril_msc_read(lun, 0, 0, buf) == TENDRIL_ERR_INVALID);
    CHECK(tendril_msc_read(lun, 0, 1, NULL) == TENDRIL_ERR_INVALID);
    struct io io;
    CHECK(submit(lun, &io, 7, 0, 1, buf) == TENDRIL_ERR_INVALID);
    io.req.op = TENDRIL_MSC_READ;
    io.req.done = NULL;
    CHECK(tendril_msc_submit(lun, &io.req) == TENDRIL_ERR_INVALID);
    fake_hc_plug(hc, 1, NULL);
    fake_hc_run(hc, 100);
    CHECK(seen.detaches == 1);
    finish(hc, &m);
}

// Units of several kinds, one GET MAX LUN gives but the device lacks, and one
// of no device type.
static void bbb_luns(void) {
    struct model_msc m;
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    model_msc_lun(&m, 1, 0x00, 4096, 512);
    model_msc_lun(&m, 2, 0x05, 2048, 1000);
    m.luns[2].removable = true;
    m.luns[2].reported_block_size = 2352;
    model_msc_lun(&m, 3, 0x01, 512, 100);
    model_msc_lun(&m, 4, 0x1f, 512, 100);
    m.max_lun = 5;
    struct tendril_hc *hc = start(&m);
    CHECK(seen.attaches == 4);
    CHECK(seen.luns[4] == NULL && seen.luns[5] == NULL);
    struct tendril_msc_lun *disk = seen.luns[1];
    struct tendril_msc_lun *cd = seen.luns[2];
    struct tendril_msc_lun *tape = seen.luns[3];
    CHECK(disk != NULL && tendril_msc_block_size(disk) == 4096);
    CHECK(cd != NULL && tendril_msc_type(cd) == 0x05 && tendril_msc_removable(cd));
    CHECK(cd != NULL && tendril_msc_block_size(cd) == 2048 && tendril_msc_write_protected(cd));
    CHECK(tape != NULL && tendril_msc_type(tape) == 0x01 && !tendril_msc_present(tape));
    if (disk == NULL || cd == NULL || tape == NULL) {
        finish(hc, &m);
        return;
    }
    // Across the end of the blocks the model keeps.
    CHECK(read_back(hc, &m, 1, 250, 10));
    CHECK(write_through(hc, &m, 1, 3, 2, 0x11));
    CHECK(read_back(hc, &m, 2, 996, 4));
    CHECK(run_io(hc, cd, TENDRIL_MSC_WRITE, 0, 1, data) == TENDRIL_ERR_WRITE_PROTECTED);
    CHECK(run_io(hc, tape, TENDRIL_MSC_READ, 0, 1, buf) == TENDRIL_ERR_NO_MEDIUM);
    CHECK(run_io(hc, tape, TENDRIL_MSC_FLUSH, 0, 0, NULL) == TENDRIL_ERR_NO_MEDIUM);
    // Requests of several units at once.
    static uint8_t a[4 * 512];
    static uint8_t b[4 * 4096];
    static uint8_t c[4 * 2048];
    struct io ios[3];
    CHECK(submit(seen.luns[0], &ios[0], TENDRIL_MSC_READ, 0, 4, a) == TENDRIL_OK);
    CHECK(submit(disk, &ios[1], TENDRIL_MSC_READ, 4, 4, b) == TENDRIL_OK);
    CHECK(submit(cd, &ios[2], TENDRIL_MSC_READ, 8, 4, c) == TENDRIL_OK);
    fake_hc_run(hc, 200);
    CHECK(ios[0].done && ios[0].req.status == TENDRIL_OK && same(&m, 0, 0, 4, a));
    CHECK(ios[1].done && ios[1].req.status == TENDRIL_OK && same(&m, 1, 4, 4, b));
    CHECK(ios[2].done && ios[2].req.status == TENDRIL_OK && same(&m, 2, 8, 4, c));
    finish(hc, &m);
}

// Blocks of 520 and 4096 bytes, and requests split at 64 KiB.
static void odd_block_sizes(void) {
    struct model_msc m;
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_FULL);
    model_msc_lun(&m, 0, 0x00, 520, 1000);
    model_msc_lun(&m, 1, 0x00, 4096, 256);
    struct tendril_hc *hc = start(&m);
    CHECK(seen.attaches == 2);
    CHECK(seen.luns[0] != NULL && tendril_msc_block_size(seen.luns[0]) == 520);
    CHECK(read_back(hc, &m, 0, 100, 300));
    CHECK(m.counts[OP_READ10] == 3);
    CHECK(write_through(hc, &m, 0, 600, 300, 0x77));
    CHECK(m.counts[OP_WRITE10] == 3);
    CHECK(read_back(hc, &m, 0, 600, 300));
    CHECK(read_back(hc, &m, 1, 200, 40));
    CHECK(m.counts[OP_READ10] == 9);
    CHECK(write_through(hc, &m, 1, 0, 33, 0x42));
    finish(hc, &m);
}

// More than 2^32 blocks: READ CAPACITY (16), READ (16), and WRITE (16).
static void big_disk(void) {
    struct model_msc m;
    uint64_t blocks = (uint64_t)0x100000000 + 100;
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    model_msc_lun(&m, 0, 0x00, 512, blocks);
    struct tendril_hc *hc = start(&m);
    struct tendril_msc_lun *lun = seen.luns[0];
    CHECK(lun != NULL && tendril_msc_blocks(lun) == blocks);
    CHECK(m.counts[OP_SERVICE_ACTION_IN16] == 1);
    CHECK(read_back(hc, &m, 0, (uint64_t)0x100000000 + 10, 4));
    CHECK(m.counts[OP_READ16] == 1);
    CHECK(read_back(hc, &m, 0, (uint64_t)0xfffffffe, 4));
    CHECK(m.counts[OP_READ16] == 2);
    CHECK(read_back(hc, &m, 0, 0, 4));
    CHECK(m.counts[OP_READ10] == 1);
    CHECK(run_io(hc, lun, TENDRIL_MSC_WRITE, blocks - 2, 2, data) == TENDRIL_OK);
    CHECK(m.counts[OP_WRITE16] == 1);
    finish(hc, &m);
    // Without READ CAPACITY (16), the first 2^32 blocks.
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    model_msc_lun(&m, 0, 0x00, 512, blocks);
    m.no_read_capacity16 = true;
    hc = start(&m);
    lun = seen.luns[0];
    CHECK(lun != NULL && tendril_msc_blocks(lun) == (uint64_t)0x100000000);
    CHECK(read_back(hc, &m, 0, (uint64_t)0xffffffff, 1));
    CHECK(m.counts[OP_READ10] == 1 && m.counts[OP_READ16] == 0);
    finish(hc, &m);
}

// GET MAX LUN stalled, empty, unanswered, or past the 16 units there can be:
// one unit.
static void max_lun(void) {
    static const int kinds[] = {
        MODEL_MSC_FAULT_MAX_LUN_STALL, MODEL_MSC_FAULT_MAX_LUN_EMPTY,
        MODEL_MSC_FAULT_MAX_LUN_PENDING, 0
    };
    for (size_t i = 0; i < sizeof(kinds) / sizeof(int); i++) {
        struct model_msc m;
        bool present;
        model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
        model_msc_lun(&m, 1, 0x00, 512, 64);
        if (kinds[i] != 0) {
            model_msc_fault(&m, kinds[i], MODEL_MSC_ANY);
        } else {
            m.max_lun = 16;
        }
        CHECK(plug_once(&m, &present) == 1 && present);
        CHECK(m.max_lun_requests == 1);
    }
}

// Probing

// A unit becoming ready, one that never does, and one waiting for START STOP
// UNIT.
static void probe_not_ready(void) {
    struct model_msc m;
    bool present;
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    m.luns[0].not_ready = 5;
    CHECK(plug_once(&m, &present) == 1 && present);
    CHECK(m.counts[OP_TEST_UNIT_READY] == 6);
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    m.luns[0].not_ready = SIZE_MAX;
    struct tendril_hc *hc = start(&m);
    struct tendril_msc_lun *lun = seen.luns[0];
    CHECK(lun != NULL && !tendril_msc_present(lun));
    m.luns[0].not_ready = 0;
    CHECK(check_medium(hc, lun) == TENDRIL_OK);
    CHECK(lun != NULL && tendril_msc_present(lun) && seen.changes == 1);
    finish(hc, &m);
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    m.luns[0].start_required = true;
    CHECK(plug_once(&m, &present) == 1 && present);
    CHECK(m.luns[0].starts == 1);
    // START STOP UNIT refused: sent once, then waited through.
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    m.luns[0].start_required = true;
    sense_fault(&m, OP_START_STOP_UNIT, MODEL_MSC_SENSE(KEY_ILLEGAL_REQUEST, 0x24, 0), SIZE_MAX);
    CHECK(plug_once(&m, &present) == 1 && !present);
    CHECK(m.counts[OP_START_STOP_UNIT] == 1);
    // Century EX35QUAT: no START STOP UNIT, so it never becomes ready.
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    model_msc_set_ids(&m, 0x07f7, 0x011e, 0x0100);
    m.luns[0].start_required = true;
    CHECK(plug_once(&m, &present) == 1 && !present);
    CHECK(m.luns[0].starts == 0);
}

// A removable unit without a medium, which is then inserted.
static void no_medium(void) {
    struct model_msc m;
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    m.luns[0].removable = true;
    m.luns[0].present = false;
    struct tendril_hc *hc = start(&m);
    struct tendril_msc_lun *lun = seen.luns[0];
    CHECK(lun != NULL && !tendril_msc_present(lun) && tendril_msc_removable(lun));
    CHECK(tendril_msc_blocks(lun) == 0 && tendril_msc_block_size(lun) == 0);
    CHECK(run_io(hc, lun, TENDRIL_MSC_READ, 0, 1, buf) == TENDRIL_ERR_NO_MEDIUM);
    CHECK(run_io(hc, lun, TENDRIL_MSC_FLUSH, 0, 0, NULL) == TENDRIL_ERR_NO_MEDIUM);
    CHECK(check_medium(hc, lun) == TENDRIL_OK);
    CHECK(seen.changes == 0);
    model_msc_change(&m, 0, true);
    CHECK(check_medium(hc, lun) == TENDRIL_OK);
    CHECK(seen.changes == 1 && tendril_msc_present(lun));
    CHECK(read_back(hc, &m, 0, 0, 1));
    // Swapped for another of another size.
    m.luns[0].blocks = 1024;
    model_msc_change(&m, 0, true);
    CHECK(check_medium(hc, lun) == TENDRIL_OK);
    CHECK(seen.changes == 2 && tendril_msc_blocks(lun) == 1024);
    // Removed.
    model_msc_change(&m, 0, false);
    CHECK(check_medium(hc, lun) == TENDRIL_OK);
    CHECK(seen.changes == 3 && !tendril_msc_present(lun));
    finish(hc, &m);
}

// Unit attentions at probing: retried, and given up on.
static void probe_unit_attention(void) {
    struct model_msc m;
    bool present;
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    model_msc_unit_attention(&m, 0, 0x28, 0x00);
    struct tendril_hc *hc = start(&m);
    CHECK(seen.luns[0] != NULL && tendril_msc_present(seen.luns[0]));
    CHECK(seen.changes == 0);
    CHECK(m.counts[OP_TEST_UNIT_READY] == 2);
    finish(hc, &m);
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    model_msc_unit_attention(&m, 0, 0x29, 0x00);
    CHECK(plug_once(&m, &present) == 1 && present);
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    sense_fault(&m, OP_TEST_UNIT_READY, MODEL_MSC_SENSE(KEY_UNIT_ATTENTION, 0x29, 0), SIZE_MAX);
    CHECK(plug_once(&m, &present) == 1 && !present);
    CHECK(m.counts[OP_TEST_UNIT_READY] == 8);
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    sense_fault(&m, OP_TEST_UNIT_READY, MODEL_MSC_SENSE(KEY_UNIT_ATTENTION, 0x28, 0), SIZE_MAX);
    CHECK(plug_once(&m, &present) == 1 && !present);
    CHECK(m.counts[OP_TEST_UNIT_READY] == 8);
}

// INQUIRY failing in several ways.
static void probe_inquiry(void) {
    struct model_msc m;
    bool present;
    // Retried after medium errors.
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    sense_fault(&m, OP_INQUIRY, MODEL_MSC_SENSE(KEY_MEDIUM_ERROR, 0x11, 0), 2);
    CHECK(plug_once(&m, &present) == 1 && present);
    CHECK(m.counts[OP_INQUIRY] == 3);
    // Refused: no unit.
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    sense_fault(&m, OP_INQUIRY, MODEL_MSC_SENSE(KEY_ILLEGAL_REQUEST, 0x24, 0), SIZE_MAX);
    CHECK(plug_once(&m, &present) == 0);
    CHECK(m.counts[OP_INQUIRY] == 1);
    // Always failing.
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    sense_fault(&m, OP_INQUIRY, MODEL_MSC_SENSE(KEY_MEDIUM_ERROR, 0x11, 0), SIZE_MAX);
    CHECK(plug_once(&m, &present) == 0);
    CHECK(m.counts[OP_INQUIRY] == 8);
    // Too short to tell the device type.
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    m.inquiry_length = 4;
    CHECK(plug_once(&m, &present) == 0);
    // Without the strings.
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    m.inquiry_length = 20;
    struct tendril_hc *hc = start(&m);
    CHECK(seen.luns[0] != NULL && strcmp(tendril_msc_vendor(seen.luns[0]), "") == 0);
    finish(hc, &m);
    // Becoming ready, and never.
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    sense_fault(&m, OP_INQUIRY, MODEL_MSC_SENSE(KEY_NOT_READY, 0x04, 0x01), 3);
    CHECK(plug_once(&m, &present) == 1 && present);
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    sense_fault(&m, OP_INQUIRY, MODEL_MSC_SENSE(KEY_NOT_READY, 0x04, 0x02), SIZE_MAX);
    CHECK(plug_once(&m, &present) == 0);
}

// TEST UNIT READY refused, and READ CAPACITY failing or giving nothing of use.
static void probe_capacity(void) {
    struct model_msc m;
    bool present;
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    sense_fault(&m, OP_TEST_UNIT_READY, MODEL_MSC_SENSE(KEY_ILLEGAL_REQUEST, 0x20, 0), SIZE_MAX);
    CHECK(plug_once(&m, &present) == 1 && present);
    // Other failures of TEST UNIT READY, and RECOVERED ERROR, a success.
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    sense_fault(&m, OP_TEST_UNIT_READY, MODEL_MSC_SENSE(KEY_DATA_PROTECT, 0x27, 0), 1);
    CHECK(plug_once(&m, &present) == 1 && !present);
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    sense_fault(&m, OP_TEST_UNIT_READY, MODEL_MSC_SENSE(0x1, 0x17, 0), 1);
    CHECK(plug_once(&m, &present) == 1 && present);
    CHECK(m.counts[OP_TEST_UNIT_READY] == 1);
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    sense_fault(&m, OP_READ_CAPACITY10, MODEL_MSC_SENSE(KEY_UNIT_ATTENTION, 0x28, 0), 1);
    CHECK(plug_once(&m, &present) == 1 && present);
    CHECK(m.counts[OP_TEST_UNIT_READY] == 2);
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    sense_fault(&m, OP_READ_CAPACITY10, MODEL_MSC_SENSE(KEY_NOT_READY, 0x04, 0x01), 2);
    CHECK(plug_once(&m, &present) == 1 && present);
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    sense_fault(&m, OP_READ_CAPACITY10, MODEL_MSC_SENSE(KEY_ILLEGAL_REQUEST, 0x20, 0), 1);
    CHECK(plug_once(&m, &present) == 1 && !present);
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    model_msc_fault(&m, MODEL_MSC_FAULT_DATA_SHORT, OP_READ_CAPACITY10)->bytes = 4;
    CHECK(plug_once(&m, &present) == 1 && !present);
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    model_msc_lun(&m, 0, 0x00, 0, 100);
    CHECK(plug_once(&m, &present) == 1 && !present);
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    model_msc_lun(&m, 0, 0x00, 0x20000, 100);
    CHECK(plug_once(&m, &present) == 1 && !present);
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    model_msc_lun(&m, 0, 0x00, 512, 0);
    CHECK(plug_once(&m, &present) == 1 && !present);
    // READ CAPACITY (16) of a unit too big for READ CAPACITY (10), failing.
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    model_msc_lun(&m, 0, 0x00, 512, (uint64_t)0x200000000);
    sense_fault(&m, OP_SERVICE_ACTION_IN16, MODEL_MSC_SENSE(KEY_UNIT_ATTENTION, 0x28, 0), 1);
    CHECK(plug_once(&m, &present) == 1 && present);
    CHECK(m.counts[OP_SERVICE_ACTION_IN16] == 2);
    // CD drives giving a raw sector's length, and none.
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    model_msc_lun(&m, 0, 0x05, 2048, 100);
    m.luns[0].reported_block_size = 2340;
    struct tendril_hc *hc = start(&m);
    CHECK(seen.luns[0] != NULL && tendril_msc_block_size(seen.luns[0]) == 2048);
    finish(hc, &m);
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    model_msc_lun(&m, 0, 0x05, 0, 100);
    hc = start(&m);
    CHECK(seen.luns[0] != NULL && tendril_msc_block_size(seen.luns[0]) == 2048);
    finish(hc, &m);
    // READ CAPACITY (16) failing otherwise than refused, and READ CAPACITY
    // (10) never ready.
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    model_msc_lun(&m, 0, 0x00, 512, (uint64_t)0x200000000);
    sense_fault(&m, OP_SERVICE_ACTION_IN16, MODEL_MSC_SENSE(KEY_DATA_PROTECT, 0x27, 0), 1);
    CHECK(plug_once(&m, &present) == 1 && !present);
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    sense_fault(&m, OP_READ_CAPACITY10, MODEL_MSC_SENSE(KEY_NOT_READY, 0x04, 0x01), SIZE_MAX);
    CHECK(plug_once(&m, &present) == 1 && !present);
    // ATAPI has no READ CAPACITY (16): the first 2^32 blocks.
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    model_msc_set_interface(&m, 0x05, 0x50);
    model_msc_lun(&m, 0, 0x00, 512, (uint64_t)0x200000000);
    hc = start(&m);
    CHECK(seen.luns[0] != NULL && tendril_msc_blocks(seen.luns[0]) == (uint64_t)0x100000000);
    CHECK(m.counts[OP_SERVICE_ACTION_IN16] == 0);
    finish(hc, &m);
}

// MODE SENSE refused, failing, or timing out, and write protection.
static void probe_mode_sense(void) {
    struct model_msc m;
    bool present;
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    m.no_mode_sense6 = true;
    m.luns[0].write_protected = true;
    struct tendril_hc *hc = start(&m);
    struct tendril_msc_lun *lun = seen.luns[0];
    CHECK(lun != NULL && tendril_msc_write_protected(lun));
    CHECK(m.counts[OP_MODE_SENSE6] == 1 && m.counts[OP_MODE_SENSE10] == 1);
    CHECK(run_io(hc, lun, TENDRIL_MSC_WRITE, 0, 1, data) == TENDRIL_ERR_WRITE_PROTECTED);
    // A flush of a write protected medium needs no command.
    CHECK(run_io(hc, lun, TENDRIL_MSC_FLUSH, 0, 0, NULL) == TENDRIL_OK);
    CHECK(m.counts[OP_SYNC_CACHE10] == 0);
    finish(hc, &m);
    // Both refused: writable until a write says otherwise.
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    m.no_mode_sense6 = true;
    m.no_mode_sense10 = true;
    m.luns[0].write_protected = true;
    hc = start(&m);
    lun = seen.luns[0];
    CHECK(lun != NULL && !tendril_msc_write_protected(lun));
    CHECK(run_io(hc, lun, TENDRIL_MSC_WRITE, 0, 1, data) == TENDRIL_ERR_WRITE_PROTECTED);
    CHECK(lun != NULL && tendril_msc_write_protected(lun));
    CHECK(run_io(hc, lun, TENDRIL_MSC_WRITE, 0, 1, data) == TENDRIL_ERR_WRITE_PROTECTED);
    CHECK(m.counts[OP_WRITE10] == 1);
    // Not asked again.
    CHECK(check_medium(hc, lun) == TENDRIL_OK);
    CHECK(m.counts[OP_MODE_SENSE6] == 1 && m.counts[OP_MODE_SENSE10] == 1);
    finish(hc, &m);
    // Timing out.
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    fault(&m, MODEL_MSC_FAULT_DATA_PENDING, OP_MODE_SENSE6, 1);
    CHECK(plug_once(&m, &present) == 1 && present);
    CHECK(m.counts[OP_MODE_SENSE6] == 1 && m.counts[OP_MODE_SENSE10] == 1);
    CHECK(m.resets == 1);
    // Failing once, then twice.
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    sense_fault(&m, OP_MODE_SENSE6, MODEL_MSC_SENSE(KEY_ABORTED, 0, 0), 1);
    CHECK(plug_once(&m, &present) == 1 && present);
    CHECK(m.counts[OP_MODE_SENSE6] == 2 && m.counts[OP_MODE_SENSE10] == 0);
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    sense_fault(&m, OP_MODE_SENSE6, MODEL_MSC_SENSE(KEY_ABORTED, 0, 0), 2);
    CHECK(plug_once(&m, &present) == 1 && present);
    CHECK(m.counts[OP_MODE_SENSE6] == 2 && m.counts[OP_MODE_SENSE10] == 1);
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    sense_fault(&m, OP_MODE_SENSE6, MODEL_MSC_SENSE(KEY_UNIT_ATTENTION, 0x28, 0), 1);
    CHECK(plug_once(&m, &present) == 1 && present);
    CHECK(m.counts[OP_MODE_SENSE6] == 2);
    // Too short to hold the header's write protect bit.
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    m.luns[0].write_protected = true;
    model_msc_fault(&m, MODEL_MSC_FAULT_DATA_SHORT, OP_MODE_SENSE6)->bytes = 2;
    hc = start(&m);
    CHECK(seen.luns[0] != NULL && !tendril_msc_write_protected(seen.luns[0]));
    finish(hc, &m);
    // RBC asks MODE SENSE (10) first.
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    model_msc_set_interface(&m, 0x01, 0x50);
    m.no_mode_sense10 = true;
    CHECK(plug_once(&m, &present) == 1 && present);
    CHECK(m.counts[OP_MODE_SENSE10] == 1 && m.counts[OP_MODE_SENSE6] == 1);
}

// A unit without MODE SENSE whose write failed with DATA PROTECT: probed
// again, with nothing changed, its medium stays write protected, and no change
// is reported.
static void write_protect_kept(void) {
    struct model_msc m;
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    m.no_mode_sense6 = true;
    m.no_mode_sense10 = true;
    m.luns[0].write_protected = true;
    struct tendril_hc *hc = start(&m);
    struct tendril_msc_lun *lun = seen.luns[0];
    CHECK(run_io(hc, lun, TENDRIL_MSC_WRITE, 0, 1, data) == TENDRIL_ERR_WRITE_PROTECTED);
    CHECK(tendril_msc_write_protected(lun));
    CHECK(check_medium(hc, lun) == TENDRIL_OK);
    CHECK(seen.changes == 0);
    CHECK(tendril_msc_write_protected(lun));
    finish(hc, &m);
}

// Optical memory and RBC units, which give write protection, and INQUIRY
// strings with bytes that are not printable.
static void unit_types(void) {
    struct model_msc m;
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    model_msc_lun(&m, 0, 0x07, 2048, 100);
    model_msc_lun(&m, 1, 0x0e, 512, 100);
    m.luns[0].write_protected = true;
    m.luns[1].write_protected = true;
    m.luns[0].vendor[3] = 0x01;
    m.luns[0].product[0] = (char)0x80;
    struct tendril_hc *hc = start(&m);
    CHECK(seen.attaches == 2);
    CHECK(seen.luns[0] != NULL && tendril_msc_write_protected(seen.luns[0]));
    CHECK(seen.luns[1] != NULL && tendril_msc_write_protected(seen.luns[1]));
    CHECK(seen.luns[0] != NULL && strcmp(tendril_msc_vendor(seen.luns[0]), "Ten ril") == 0);
    CHECK(seen.luns[0] != NULL && strcmp(tendril_msc_product(seen.luns[0]), " AM disk") == 0);
    CHECK(m.counts[OP_MODE_SENSE6] == 2);
    finish(hc, &m);
}

static const struct tendril_msc_callbacks no_callbacks = { NULL, NULL, NULL };
static const struct tendril_msc_callbacks attach_only = { .attach = on_attach };

// An embedder that takes few callbacks, or none: units come and go, and their
// media change, unannounced.
static void few_callbacks(void) {
    struct model_msc m;
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    m.luns[0].removable = true;
    tendril_msc_register(&no_callbacks);
    struct tendril_hc *hc = fake_hc_add(1);
    fake_hc_plug(hc, 1, &m.device);
    CHECK(fake_hc_settle(hc, SETTLE_MS));
    fake_hc_remove(hc);
    memset(&seen, 0, sizeof(struct seen));
    tendril_msc_register(&attach_only);
    hc = fake_hc_add(1);
    fake_hc_plug(hc, 1, &m.device);
    CHECK(fake_hc_settle(hc, SETTLE_MS));
    CHECK(seen.attaches == 1 && seen.luns[0] != NULL);
    model_msc_change(&m, 0, false);
    CHECK(check_medium(hc, seen.luns[0]) == TENDRIL_OK);
    CHECK(!tendril_msc_present(seen.luns[0]));
    fake_hc_remove(hc);
    tendril_msc_register(&callbacks);
    model_msc_free(&m);
}

// Sense data in descriptor format, cut short, or missing.
static void sense_formats(void) {
    struct model_msc m;
    bool present;
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    m.descriptor_sense = true;
    m.luns[0].removable = true;
    m.luns[0].present = false;
    struct tendril_hc *hc = start(&m);
    CHECK(seen.luns[0] != NULL && !tendril_msc_present(seen.luns[0]));
    CHECK(m.counts[OP_TEST_UNIT_READY] == 1);
    m.luns[0].present = true;
    CHECK(check_medium(hc, seen.luns[0]) == TENDRIL_OK);
    sense_fault(&m, OP_READ10, MODEL_MSC_SENSE(KEY_DATA_PROTECT, 0x27, 0), 1);
    CHECK(run_io(hc, seen.luns[0], TENDRIL_MSC_READ, 0, 1, buf) == TENDRIL_ERR_WRITE_PROTECTED);
    finish(hc, &m);
    // Only the sense key: NOT READY without a reason is waited through.
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    m.sense_length = 8;
    m.luns[0].present = false;
    CHECK(plug_once(&m, &present) == 1 && !present);
    CHECK(m.counts[OP_TEST_UNIT_READY] > 100);
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    m.sense_length = 2;
    m.luns[0].present = false;
    CHECK(plug_once(&m, &present) == 1 && !present);
    CHECK(m.counts[OP_TEST_UNIT_READY] == 8);
    // No sense data at all.
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    m.sense_length = 0;
    m.luns[0].present = false;
    CHECK(plug_once(&m, &present) == 1 && !present);
    CHECK(m.counts[OP_TEST_UNIT_READY] == 8);
    // Deferred errors, in both formats, the descriptor one with the key alone.
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    m.deferred_sense = true;
    model_msc_unit_attention(&m, 0, 0x29, 0x00);
    CHECK(plug_once(&m, &present) == 1 && present);
    CHECK(m.counts[OP_TEST_UNIT_READY] == 2);
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    m.deferred_sense = true;
    m.descriptor_sense = true;
    m.sense_length = 3;
    model_msc_unit_attention(&m, 0, 0x29, 0x00);
    CHECK(plug_once(&m, &present) == 1 && present);
    CHECK(m.counts[OP_TEST_UNIT_READY] == 2);
    // REQUEST SENSE failing, on the device and in the transport.
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    sense_fault(&m, OP_READ10, MODEL_MSC_SENSE(KEY_MEDIUM_ERROR, 0x11, 0), 2);
    sense_fault(&m, OP_REQUEST_SENSE, MODEL_MSC_SENSE(KEY_ABORTED, 0, 0), 1);
    model_msc_fault(&m, MODEL_MSC_FAULT_CSW_STATUS, OP_REQUEST_SENSE)->value = 2;
    hc = start(&m);
    CHECK(read_back(hc, &m, 0, 0, 1));
    CHECK(m.counts[OP_READ10] == 3 && m.resets == 1);
    finish(hc, &m);
}

// READ CAPACITY failing every time, though TEST UNIT READY passes: the probe
// gives up after PROBE_TRIES, as for TEST UNIT READY.
static void capacity_retries(void) {
    struct model_msc m;
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    sense_fault(&m, OP_READ_CAPACITY10, MODEL_MSC_SENSE(KEY_ABORTED, 0, 0), SIZE_MAX);
    struct tendril_hc *hc = plug(&m);
    CHECK(fake_hc_settle(hc, 5000));
    CHECK(seen.attaches == 1);
    CHECK(m.counts[OP_READ_CAPACITY10] <= 8);
    finish(hc, &m);
}

// Requests

static struct io chain_ios[3];
static uint8_t chain_bufs[3][512];
static size_t chained;

// Submits the next request of the chain from the last one's completion.
static void chain_done(struct tendril_msc_request *req) {
    struct io *io = req->context;
    io->done = true;
    open_requests--;
    if (chained < 3 && req->status == TENDRIL_OK) {
        struct io *next = &chain_ios[chained];
        size_t i = chained++;
        if (submit(req->internal.lun, next, TENDRIL_MSC_READ, i, 1, chain_bufs[i]) == TENDRIL_OK) {
            next->req.done = chain_done;
        }
    }
}

// Requests complete in order, a flush between them, and requests submitted
// from completions.
static void request_order(void) {
    static uint8_t w1[8 * 512];
    static uint8_t w2[8 * 512];
    static uint8_t r1[8 * 512];
    static uint8_t r2[16 * 512];
    struct model_msc m;
    struct io ios[6];
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    struct tendril_hc *hc = start(&m);
    struct tendril_msc_lun *lun = seen.luns[0];
    fill(w1, sizeof(w1), 1);
    fill(w2, sizeof(w2), 2);
    completions = 0;
    CHECK(submit(lun, &ios[0], TENDRIL_MSC_WRITE, 0, 8, w1) == TENDRIL_OK);
    CHECK(submit(lun, &ios[1], TENDRIL_MSC_READ, 0, 8, r1) == TENDRIL_OK);
    CHECK(submit(lun, &ios[2], TENDRIL_MSC_FLUSH, 0, 0, NULL) == TENDRIL_OK);
    CHECK(submit(lun, &ios[3], TENDRIL_MSC_WRITE, 4, 8, w2) == TENDRIL_OK);
    CHECK(submit(lun, &ios[4], TENDRIL_MSC_READ, 0, 16, r2) == TENDRIL_OK);
    CHECK(submit(lun, &ios[5], TENDRIL_MSC_FLUSH, 0, 0, NULL) == TENDRIL_OK);
    fake_hc_run(hc, 500);
    for (size_t i = 0; i < 6; i++) {
        CHECK(ios[i].done && ios[i].req.status == TENDRIL_OK && ios[i].order == i + 1);
    }
    CHECK(memcmp(r1, w1, sizeof(r1)) == 0);
    CHECK(memcmp(r2, w1, 4 * 512) == 0 && memcmp(r2 + 4 * 512, w2, sizeof(w2)) == 0);
    CHECK(m.luns[0].flushes == 2);
    chained = 0;
    struct io first;
    CHECK(submit(lun, &first, TENDRIL_MSC_READ, 9, 1, buf) == TENDRIL_OK);
    first.req.done = chain_done;
    fake_hc_run(hc, 500);
    CHECK(chained == 3);
    for (size_t i = 0; i < 3; i++) {
        CHECK(chain_ios[i].done && same(&m, 0, i, 1, chain_bufs[i]));
    }
    finish(hc, &m);
}

// Failed commands of requests: retried, and given up on.
static void request_retries(void) {
    struct model_msc m;
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    struct tendril_hc *hc = start(&m);
    struct tendril_msc_lun *lun = seen.luns[0];
    sense_fault(&m, OP_READ10, MODEL_MSC_SENSE(KEY_MEDIUM_ERROR, 0x11, 0), 2);
    CHECK(read_back(hc, &m, 0, 0, 4));
    CHECK(m.counts[OP_READ10] == 3);
    sense_fault(&m, OP_READ10, MODEL_MSC_SENSE(KEY_MEDIUM_ERROR, 0x11, 0), 5);
    CHECK(run_io(hc, lun, TENDRIL_MSC_READ, 0, 4, buf) == TENDRIL_ERR_IO);
    CHECK(m.counts[OP_READ10] == 8);
    sense_fault(&m, OP_WRITE10, MODEL_MSC_SENSE(KEY_ILLEGAL_REQUEST, 0x24, 0), 1);
    CHECK(run_io(hc, lun, TENDRIL_MSC_WRITE, 0, 4, data) == TENDRIL_ERR_INVALID);
    CHECK(m.counts[OP_WRITE10] == 1);
    // Short data, whose residue the CSW gives.
    model_msc_fault(&m, MODEL_MSC_FAULT_DATA_SHORT, OP_READ10)->bytes = 512;
    CHECK(read_back(hc, &m, 0, 8, 4));
    CHECK(m.counts[OP_READ10] == 10);
    // A unit without SYNCHRONIZE CACHE is not asked again.
    m.no_sync_cache = true;
    CHECK(run_io(hc, lun, TENDRIL_MSC_FLUSH, 0, 0, NULL) == TENDRIL_OK);
    CHECK(run_io(hc, lun, TENDRIL_MSC_FLUSH, 0, 0, NULL) == TENDRIL_OK);
    CHECK(m.counts[OP_SYNC_CACHE10] == 1);
    // A failure ends a request of several commands.
    sense_fault(&m, OP_READ10, MODEL_MSC_SENSE(KEY_ILLEGAL_REQUEST, 0x24, 0), 1);
    CHECK(run_io(hc, lun, TENDRIL_MSC_READ, 0, 300, buf) == TENDRIL_ERR_INVALID);
    finish(hc, &m);
}

// A unit that is not ready while requests run: waited for, started, and given
// up on.
static void request_not_ready(void) {
    struct model_msc m;
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    struct tendril_hc *hc = start(&m);
    struct tendril_msc_lun *lun = seen.luns[0];
    sense_fault(&m, OP_READ10, MODEL_MSC_SENSE(KEY_NOT_READY, 0x04, 0x01), 2);
    CHECK(read_back(hc, &m, 0, 0, 4));
    CHECK(m.counts[OP_READ10] == 3);
    sense_fault(&m, OP_READ10, MODEL_MSC_SENSE(KEY_NOT_READY, 0x04, 0x02), 1);
    CHECK(read_back(hc, &m, 0, 0, 4));
    CHECK(m.luns[0].starts == 1);
    // START STOP UNIT failing too.
    sense_fault(&m, OP_READ10, MODEL_MSC_SENSE(KEY_NOT_READY, 0x04, 0x02), 1);
    sense_fault(&m, OP_START_STOP_UNIT, MODEL_MSC_SENSE(KEY_ILLEGAL_REQUEST, 0x24, 0), 1);
    CHECK(read_back(hc, &m, 0, 0, 4));
    // Two requests waiting together.
    struct io a;
    struct io b;
    sense_fault(&m, OP_READ10, MODEL_MSC_SENSE(KEY_NOT_READY, 0x04, 0x01), 3);
    CHECK(submit(lun, &a, TENDRIL_MSC_READ, 0, 4, buf) == TENDRIL_OK);
    CHECK(submit(lun, &b, TENDRIL_MSC_READ, 8, 4, data) == TENDRIL_OK);
    fake_hc_run(hc, 2000);
    CHECK(a.done && a.req.status == TENDRIL_OK && b.done && b.req.status == TENDRIL_OK);
    CHECK(same(&m, 0, 0, 4, buf) && same(&m, 0, 8, 4, data));
    sense_fault(&m, OP_READ10, MODEL_MSC_SENSE(KEY_NOT_READY, 0x04, 0x01), SIZE_MAX);
    CHECK(run_io(hc, lun, TENDRIL_MSC_READ, 0, 4, buf) == TENDRIL_ERR_TIMEOUT);
    finish(hc, &m);
    // Century EX35QUAT has no START STOP UNIT: it is waited for.
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    model_msc_set_ids(&m, 0x07f7, 0x011e, 0x0100);
    hc = start(&m);
    sense_fault(&m, OP_READ10, MODEL_MSC_SENSE(KEY_NOT_READY, 0x04, 0x02), 2);
    CHECK(read_back(hc, &m, 0, 0, 4));
    CHECK(m.luns[0].starts == 0);
    finish(hc, &m);
}

// A medium changed or removed under requests: they fail, and the unit is
// probed again.
static void medium_changes(void) {
    struct model_msc m;
    struct io ios[3];
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    m.luns[0].removable = true;
    struct tendril_hc *hc = start(&m);
    struct tendril_msc_lun *lun = seen.luns[0];
    model_msc_change(&m, 0, true);
    CHECK(submit(lun, &ios[0], TENDRIL_MSC_READ, 0, 4, buf) == TENDRIL_OK);
    CHECK(submit(lun, &ios[1], TENDRIL_MSC_WRITE, 4, 4, data) == TENDRIL_OK);
    CHECK(submit(lun, &ios[2], TENDRIL_MSC_FLUSH, 0, 0, NULL) == TENDRIL_OK);
    fake_hc_run(hc, 500);
    for (size_t i = 0; i < 3; i++) {
        CHECK(ios[i].done && ios[i].req.status == TENDRIL_ERR_MEDIUM_CHANGED);
    }
    CHECK(seen.changes == 1 && tendril_msc_present(lun));
    CHECK(read_back(hc, &m, 0, 0, 4));
    // Removed after two more requests.
    m.luns[0].change_after = 2;
    m.luns[0].change_removes = true;
    CHECK(read_back(hc, &m, 0, 0, 4));
    CHECK(read_back(hc, &m, 0, 0, 4));
    CHECK(run_io(hc, lun, TENDRIL_MSC_READ, 0, 4, buf) == TENDRIL_ERR_MEDIUM_CHANGED);
    fake_hc_run(hc, 500);
    CHECK(seen.changes == 2 && !tendril_msc_present(lun));
    CHECK(run_io(hc, lun, TENDRIL_MSC_READ, 0, 4, buf) == TENDRIL_ERR_NO_MEDIUM);
    // A unit reporting its medium gone.
    model_msc_change(&m, 0, true);
    CHECK(check_medium(hc, lun) == TENDRIL_OK);
    CHECK(seen.changes == 3 && tendril_msc_present(lun));
    sense_fault(&m, OP_READ10, MODEL_MSC_SENSE(KEY_NOT_READY, 0x3a, 0), 1);
    CHECK(run_io(hc, lun, TENDRIL_MSC_READ, 0, 4, buf) == TENDRIL_ERR_NO_MEDIUM);
    fake_hc_run(hc, 500);
    CHECK(seen.changes == 4 && tendril_msc_present(lun));
    finish(hc, &m);
}

static struct check deferred;

// Medium checks: refused while one runs, and on a unit that is no block
// device, ending during the call.
static void medium_checks(void) {
    struct model_msc m;
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    model_msc_lun(&m, 1, 0x01, 512, 100);
    struct tendril_hc *hc = start(&m);
    struct tendril_msc_lun *lun = seen.luns[0];
    struct tendril_msc_lun *tape = seen.luns[1];
    memset(&deferred, 0, sizeof(struct check));
    CHECK(tendril_msc_check_medium(lun, check_done, &deferred) == TENDRIL_OK);
    CHECK(tendril_msc_check_medium(lun, check_done, &deferred) == TENDRIL_ERR_BUSY);
    CHECK(fake_hc_run_until(hc, check_finished, &deferred, 10000));
    CHECK(deferred.status == TENDRIL_OK && seen.changes == 0);
    memset(&deferred, 0, sizeof(struct check));
    CHECK(tendril_msc_check_medium(tape, check_done, &deferred) == TENDRIL_OK);
    CHECK(!deferred.done);
    fake_hc_run(hc, 10);
    CHECK(deferred.done && deferred.status == TENDRIL_OK);
    // A check behind requests waits for them, and requests behind a check for
    // it.
    struct io a;
    struct io b;
    CHECK(submit(lun, &a, TENDRIL_MSC_READ, 0, 64, buf) == TENDRIL_OK);
    CHECK(check_medium(hc, lun) == TENDRIL_OK);
    CHECK(a.done && a.req.status == TENDRIL_OK);
    memset(&deferred, 0, sizeof(struct check));
    CHECK(tendril_msc_check_medium(lun, check_done, &deferred) == TENDRIL_OK);
    CHECK(submit(lun, &b, TENDRIL_MSC_READ, 0, 64, buf) == TENDRIL_OK);
    CHECK(fake_hc_run_until(hc, io_finished, &b, 10000) && b.req.status == TENDRIL_OK);
    CHECK(deferred.done && deferred.status == TENDRIL_OK);
    finish(hc, &m);
}

// Commands from the embedder, of the thirteen Bulk-Only cases among others.
static void passthrough(void) {
    static const uint8_t inquiry[] = { OP_INQUIRY, 0, 0, 0, 36, 0 };
    static const uint8_t unknown[6] = { 0xc7 };
    static const uint8_t tur[6] = { OP_TEST_UNIT_READY };
    static const uint8_t read1[] = { OP_READ10, 0, 0, 0, 0, 5, 0, 0, 1, 0 };
    static const uint8_t read2[] = { OP_READ10, 0, 0, 0, 0, 5, 0, 0, 2, 0 };
    static const uint8_t write1[] = { OP_WRITE10, 0, 0, 0, 0, 7, 0, 0, 1, 0 };
    static const uint8_t write2[] = { OP_WRITE10, 0, 0, 0, 0, 7, 0, 0, 2, 0 };
    uint8_t sense[32];
    struct result r;
    struct model_msc m;
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    struct tendril_hc *hc = start(&m);
    struct tendril_msc_lun *lun = seen.luns[0];
    CHECK(command(hc, lun, inquiry, 6, buf, 36, true, sense, &r) == TENDRIL_OK);
    CHECK(r.status == TENDRIL_OK && r.scsi_status == SCSI_GOOD && r.actual == 36);
    CHECK(memcmp(buf + 8, "Tendril ", 8) == 0);
    memset(sense, 0xff, sizeof(sense));
    CHECK(command(hc, lun, unknown, 6, NULL, 0, false, sense, &r) == TENDRIL_OK);
    CHECK(r.status == TENDRIL_OK && r.scsi_status == SCSI_CHECK);
    CHECK(sense[0] == 0x70 && sense[2] == KEY_ILLEGAL_REQUEST && sense[12] == 0x20);
    CHECK(sense[18] == 0 && sense[31] == 0);
    CHECK(command(hc, lun, tur, 6, NULL, 0, false, NULL, &r) == TENDRIL_OK);
    CHECK(r.status == TENDRIL_OK && r.scsi_status == SCSI_GOOD);
    int st = tendril_msc_command(lun, tur, 0, NULL, 0, false, NULL, NULL, NULL);
    CHECK(st == TENDRIL_ERR_INVALID);
    st = tendril_msc_command(lun, tur, 17, NULL, 0, false, NULL, NULL, NULL);
    CHECK(st == TENDRIL_ERR_INVALID);
    st = tendril_msc_command(lun, tur, 6, NULL, 1, true, NULL, NULL, NULL);
    CHECK(st == TENDRIL_ERR_INVALID);
    glue_fail_alloc(1);
    st = tendril_msc_command(lun, tur, 6, NULL, 0, false, NULL, NULL, NULL);
    CHECK(st == TENDRIL_ERR_NO_MEMORY);
    glue_fail_alloc(0);
    // No callback.
    CHECK(tendril_msc_command(lun, tur, 6, NULL, 0, false, NULL, NULL, NULL) == TENDRIL_OK);
    fake_hc_run(hc, 50);
    // Hi > Di and Ho > Do: the residue tells what moved.
    CHECK(command(hc, lun, read1, 10, buf, 1024, true, NULL, &r) == TENDRIL_OK);
    CHECK(r.status == TENDRIL_OK && r.scsi_status == SCSI_GOOD && r.actual == 512);
    CHECK(same(&m, 0, 5, 1, buf));
    fill(data, 1024, 9);
    CHECK(command(hc, lun, write1, 10, data, 1024, false, NULL, &r) == TENDRIL_OK);
    CHECK(r.status == TENDRIL_OK && r.scsi_status == SCSI_GOOD && r.actual == 512);
    CHECK(same(&m, 0, 7, 1, data));
    // Hi > Dn and Ho > Dn.
    CHECK(command(hc, lun, tur, 6, buf, 512, true, NULL, &r) == TENDRIL_OK);
    CHECK(r.status == TENDRIL_OK && r.scsi_status == SCSI_GOOD && r.actual == 0);
    CHECK(command(hc, lun, tur, 6, data, 512, false, NULL, &r) == TENDRIL_OK);
    CHECK(r.status == TENDRIL_OK && r.scsi_status == SCSI_GOOD && r.actual == 0);
    // Phase errors: Hn < Di, Hi < Di, Hi <> Do, Ho <> Di, and Ho < Do.
    size_t resets = m.resets;
    CHECK(command(hc, lun, read1, 10, NULL, 0, true, NULL, &r) == TENDRIL_OK);
    CHECK(r.status == TENDRIL_ERR_PROTOCOL);
    CHECK(command(hc, lun, read2, 10, buf, 512, true, NULL, &r) == TENDRIL_OK);
    CHECK(r.status == TENDRIL_ERR_PROTOCOL);
    CHECK(command(hc, lun, write1, 10, buf, 512, true, NULL, &r) == TENDRIL_OK);
    CHECK(r.status == TENDRIL_ERR_PROTOCOL);
    CHECK(command(hc, lun, read1, 10, data, 512, false, NULL, &r) == TENDRIL_OK);
    CHECK(r.status == TENDRIL_ERR_PROTOCOL);
    CHECK(command(hc, lun, write2, 10, data, 512, false, NULL, &r) == TENDRIL_OK);
    CHECK(r.status == TENDRIL_ERR_PROTOCOL);
    CHECK(m.resets == resets + 5);
    // A command whose sense data is asked of the device for it.
    static const uint8_t sense_cdb[] = { OP_REQUEST_SENSE, 0, 0, 0, 18, 0 };
    CHECK(command(hc, lun, sense_cdb, 6, buf, 18, true, NULL, &r) == TENDRIL_OK);
    CHECK(r.status == TENDRIL_OK && r.actual == 18 && buf[2] == 0);
    finish(hc, &m);
}

// Bulk-Only transport faults

// Invalid CSWs and phase errors: reset recovery, then the command again.
static void bbb_csw(void) {
    struct model_msc m;
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    struct tendril_hc *hc = start(&m);
    model_msc_fault(&m, MODEL_MSC_FAULT_CSW_SIGNATURE, OP_READ10)->value = 0x12345678;
    CHECK(read_back(hc, &m, 0, 0, 4));
    CHECK(m.resets == 1);
    model_msc_fault(&m, MODEL_MSC_FAULT_CSW_SIGNATURE, OP_READ10)->value = 0x55425355;
    CHECK(read_back(hc, &m, 0, 0, 4));
    CHECK(m.resets == 2);
    model_msc_fault(&m, MODEL_MSC_FAULT_CSW_TAG, OP_READ10);
    CHECK(read_back(hc, &m, 0, 0, 4));
    CHECK(m.resets == 3);
    model_msc_fault(&m, MODEL_MSC_FAULT_STATUS_SHORT, OP_READ10)->bytes = 12;
    CHECK(read_back(hc, &m, 0, 0, 4));
    CHECK(m.resets == 4);
    model_msc_fault(&m, MODEL_MSC_FAULT_CSW_STATUS, OP_READ10)->value = 3;
    CHECK(read_back(hc, &m, 0, 0, 4));
    CHECK(m.resets == 5);
    model_msc_fault(&m, MODEL_MSC_FAULT_CSW_STATUS, OP_WRITE10)->value = 2;
    CHECK(write_through(hc, &m, 0, 0, 4, 3));
    CHECK(m.resets == 6);
    // A residue past the data asked for.
    model_msc_fault(&m, MODEL_MSC_FAULT_CSW_RESIDUE, OP_READ10)->value = 0xffffff;
    CHECK(read_back(hc, &m, 0, 0, 4));
    CHECK(m.counts[OP_READ10] == 12);
    finish(hc, &m);
    // Genesys GL641USB_2 takes the signatures of other devices.
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    model_msc_set_ids(&m, 0x05e3, 0x0760, 0x0100);
    hc = start(&m);
    model_msc_fault(&m, MODEL_MSC_FAULT_CSW_SIGNATURE, OP_READ10)->value = 0x55425355;
    CHECK(read_back(hc, &m, 0, 0, 4));
    model_msc_fault(&m, MODEL_MSC_FAULT_CSW_SIGNATURE, OP_READ10)->value = 0x43425355;
    CHECK(read_back(hc, &m, 0, 0, 4));
    CHECK(m.resets == 0);
    model_msc_fault(&m, MODEL_MSC_FAULT_CSW_SIGNATURE, OP_READ10)->value = 0x12345678;
    CHECK(read_back(hc, &m, 0, 0, 4));
    CHECK(m.resets == 1);
    finish(hc, &m);
}

// A stalled CSW is read once more; a second stall calls for reset recovery.
static void bbb_csw_stall(void) {
    struct model_msc m;
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    struct tendril_hc *hc = start(&m);
    model_msc_fault(&m, MODEL_MSC_FAULT_STATUS_STALL, OP_READ10)->value = 1;
    CHECK(read_back(hc, &m, 0, 0, 4));
    CHECK(m.resets == 0 && m.counts[OP_READ10] == 1);
    model_msc_fault(&m, MODEL_MSC_FAULT_STATUS_STALL, OP_READ10)->value = 2;
    CHECK(read_back(hc, &m, 0, 0, 4));
    CHECK(m.resets == 1 && m.counts[OP_READ10] == 3);
    // Stalling until reset recovery.
    model_msc_fault(&m, MODEL_MSC_FAULT_STATUS_STALL, OP_READ10);
    CHECK(read_back(hc, &m, 0, 0, 4));
    CHECK(m.resets == 2);
    model_msc_fault(&m, MODEL_MSC_FAULT_STATUS_IO, OP_READ10);
    CHECK(read_back(hc, &m, 0, 0, 4));
    CHECK(m.resets == 3);
    finish(hc, &m);
}

// The data stage stalled, cut short by a bus error, or never answered.
static void bbb_data(void) {
    struct model_msc m;
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    struct tendril_hc *hc = start(&m);
    model_msc_fault(&m, MODEL_MSC_FAULT_DATA_STALL, OP_READ10)->bytes = 1024;
    CHECK(read_back(hc, &m, 0, 0, 4));
    CHECK(m.resets == 0 && m.counts[OP_READ10] == 2);
    model_msc_fault(&m, MODEL_MSC_FAULT_DATA_STALL, OP_WRITE10)->bytes = 512;
    CHECK(write_through(hc, &m, 0, 0, 4, 4));
    CHECK(m.resets == 0 && m.counts[OP_WRITE10] == 2);
    model_msc_fault(&m, MODEL_MSC_FAULT_DATA_IO, OP_READ10);
    CHECK(read_back(hc, &m, 0, 0, 4));
    CHECK(m.resets == 1);
    model_msc_fault(&m, MODEL_MSC_FAULT_DATA_IO, OP_WRITE10)->bytes = 1024;
    CHECK(write_through(hc, &m, 0, 0, 4, 5));
    CHECK(m.resets == 2);
    model_msc_fault(&m, MODEL_MSC_FAULT_DATA_PENDING, OP_READ10);
    CHECK(read_back(hc, &m, 0, 0, 4));
    CHECK(m.resets == 3);
    model_msc_fault(&m, MODEL_MSC_FAULT_STATUS_PENDING, OP_WRITE10);
    CHECK(write_through(hc, &m, 0, 0, 4, 6));
    CHECK(m.resets == 4);
    // Short IN data ending with a STALL, and OUT data taken though unwanted.
    m.stall_short = true;
    CHECK(check_medium(hc, seen.luns[0]) == TENDRIL_OK);
    m.take_unwanted = true;
    m.luns[0].write_protected = true;
    m.no_mode_sense6 = true;
    m.no_mode_sense10 = true;
    CHECK(run_io(hc, seen.luns[0], TENDRIL_MSC_WRITE, 0, 1, data) == TENDRIL_ERR_WRITE_PROTECTED);
    finish(hc, &m);
}

// CBWs stalled, lost, invalid, or never answered.
static void bbb_cbw(void) {
    struct model_msc m;
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    struct tendril_hc *hc = start(&m);
    model_msc_fault(&m, MODEL_MSC_FAULT_COMMAND_STALL, OP_READ10);
    CHECK(read_back(hc, &m, 0, 0, 4));
    CHECK(m.resets == 1);
    model_msc_fault(&m, MODEL_MSC_FAULT_COMMAND_IO, OP_READ10);
    CHECK(read_back(hc, &m, 0, 0, 4));
    CHECK(m.resets == 2);
    model_msc_fault(&m, MODEL_MSC_FAULT_INVALID, OP_READ10);
    CHECK(read_back(hc, &m, 0, 0, 4));
    CHECK(m.resets == 3 && m.invalid_cbws == 1);
    model_msc_fault(&m, MODEL_MSC_FAULT_INVALID, OP_TEST_UNIT_READY);
    CHECK(check_medium(hc, seen.luns[0]) == TENDRIL_OK);
    CHECK(m.resets == 4 && m.invalid_cbws == 2);
    model_msc_fault(&m, MODEL_MSC_FAULT_COMMAND_PENDING, OP_WRITE10);
    CHECK(write_through(hc, &m, 0, 0, 4, 7));
    CHECK(m.resets == 5);
    finish(hc, &m);
}

// Reset recovery whose requests fail, which a reset of the device ends.
static void bbb_recovery_fails(void) {
    struct model_msc m;
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    struct tendril_hc *hc = start(&m);
    size_t port_resets = m.port_resets;
    model_msc_fault(&m, MODEL_MSC_FAULT_CSW_STATUS, OP_READ10)->value = 2;
    model_msc_fault(&m, MODEL_MSC_FAULT_RESET_STALL, MODEL_MSC_ANY);
    CHECK(read_back(hc, &m, 0, 0, 4));
    CHECK(m.port_resets == port_resets + 1 && glue_logged("reset recovery failed"));
    model_msc_fault(&m, MODEL_MSC_FAULT_CSW_STATUS, OP_READ10)->value = 2;
    model_msc_fault(&m, MODEL_MSC_FAULT_RESET_PENDING, MODEL_MSC_ANY);
    CHECK(read_back(hc, &m, 0, 0, 4));
    CHECK(m.port_resets == port_resets + 2);
    CHECK(seen.attaches == 1 && seen.detaches == 0);
    finish(hc, &m);
}

// The device reset that ends failed reset recovery finds another device
// (another serial number): it goes, and comes back.
static void bbb_device_lost(void) {
    static const char *const other[] = { "Tendril", "Mass storage", "MSC0002" };
    struct model_msc m;
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    struct tendril_hc *hc = start(&m);
    m.device.strings = other;
    model_msc_fault(&m, MODEL_MSC_FAULT_CSW_STATUS, OP_READ10)->value = 2;
    model_msc_fault(&m, MODEL_MSC_FAULT_RESET_STALL, MODEL_MSC_ANY);
    CHECK(run_io(hc, seen.luns[0], TENDRIL_MSC_READ, 0, 4, buf) == TENDRIL_ERR_NO_DEVICE);
    CHECK(fake_hc_settle(hc, SETTLE_MS));
    CHECK(seen.detaches == 1 && seen.attaches == 2 && seen.luns[0] != NULL);
    CHECK(read_back(hc, &m, 0, 0, 4));
    finish(hc, &m);
}

// The device reset itself failing: the device is given up on, and its requests
// and commands fail.
static bool reset_held(void *ctx) {
    return ((struct model_msc *)ctx)->held_request == 0xff;
}

static void bbb_broken(void) {
    static const uint8_t tur[6] = { OP_TEST_UNIT_READY };
    struct model_msc m;
    struct io io;
    struct io other;
    struct result r;
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    model_msc_lun(&m, 1, 0x00, 512, 64);
    struct tendril_hc *hc = start(&m);
    struct tendril_msc_lun *lun = seen.luns[0];
    model_msc_fault(&m, MODEL_MSC_FAULT_CSW_STATUS, OP_READ10)->value = 2;
    model_msc_fault(&m, MODEL_MSC_FAULT_RESET_PENDING, MODEL_MSC_ANY);
    CHECK(submit(lun, &io, TENDRIL_MSC_READ, 0, 4, buf) == TENDRIL_OK);
    CHECK(submit(seen.luns[1], &other, TENDRIL_MSC_READ, 0, 4, data) == TENDRIL_OK);
    CHECK(fake_hc_run_until(hc, reset_held, &m, 1000));
    // The clears of both halts allocate, then the device reset.
    glue_fail_alloc(3);
    CHECK(fake_hc_run_until(hc, io_finished, &io, 60000));
    glue_fail_alloc(0);
    CHECK(io.req.status == TENDRIL_ERR_IO);
    CHECK(fake_hc_run_until(hc, io_finished, &other, 1000));
    CHECK(other.req.status == TENDRIL_ERR_IO);
    CHECK(glue_logged("giving up on the device"));
    CHECK(run_io(hc, lun, TENDRIL_MSC_READ, 0, 4, buf) == TENDRIL_ERR_IO);
    CHECK(command(hc, lun, tur, 6, NULL, 0, false, NULL, &r) == TENDRIL_OK);
    CHECK(r.status == TENDRIL_ERR_IO);
    CHECK(check_medium(hc, lun) == TENDRIL_OK);
    // Nothing of a device given up on holds a suspend back.
    struct check c = { false, 0 };
    struct tendril_device *dev = tendril_hc_port_device(hc, 1);
    CHECK(tendril_device_suspend(dev, false, check_done, &c) == TENDRIL_OK);
    CHECK(fake_hc_run_until(hc, check_finished, &c, 10000) && c.status == TENDRIL_OK);
    finish(hc, &m);
}

// The embedder resets the device under a command, which goes again after.
static void embedder_reset(void) {
    struct model_msc m;
    struct io io;
    struct check c = { false, 0 };
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    struct tendril_hc *hc = start(&m);
    size_t port_resets = m.port_resets;
    model_msc_fault(&m, MODEL_MSC_FAULT_DATA_PENDING, OP_READ10);
    CHECK(submit(seen.luns[0], &io, TENDRIL_MSC_READ, 0, 4, buf) == TENDRIL_OK);
    fake_hc_run(hc, 100);
    CHECK(!io.done);
    CHECK(tendril_device_reset(tendril_hc_port_device(hc, 1), check_done, &c) == TENDRIL_OK);
    CHECK(fake_hc_run_until(hc, io_finished, &io, 10000));
    CHECK(io.req.status == TENDRIL_OK && same(&m, 0, 0, 4, buf));
    CHECK(fake_hc_run_until(hc, check_finished, &c, 10000) && c.status == TENDRIL_OK);
    CHECK(m.port_resets == port_resets + 1 && m.resets == 0);
    CHECK(seen.attaches == 1 && seen.detaches == 0);
    finish(hc, &m);
}

// Unplugging

static void unplug_mid_command(void) {
    struct model_msc m;
    struct io ios[3];
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    struct tendril_hc *hc = start(&m);
    struct tendril_msc_lun *lun = seen.luns[0];
    model_msc_fault(&m, MODEL_MSC_FAULT_DATA_PENDING, OP_READ10);
    CHECK(submit(lun, &ios[0], TENDRIL_MSC_READ, 0, 4, buf) == TENDRIL_OK);
    CHECK(submit(lun, &ios[1], TENDRIL_MSC_WRITE, 8, 4, data) == TENDRIL_OK);
    CHECK(submit(lun, &ios[2], TENDRIL_MSC_FLUSH, 0, 0, NULL) == TENDRIL_OK);
    fake_hc_run(hc, 100);
    fake_hc_plug(hc, 1, NULL);
    fake_hc_run(hc, 1000);
    for (size_t i = 0; i < 3; i++) {
        CHECK(ios[i].done && ios[i].req.status != TENDRIL_OK);
    }
    CHECK(seen.detaches == 1);
    finish(hc, &m);
}

// Unplugged at every point of its setup and probing, with the check for an
// auto-install CD-ROM, and over UAS.
static void unplug_while_probing(void) {
    for (size_t ms = 0; ms < 3 * 400; ms += 3) {
        struct model_msc m;
        model_msc_init(&m, ms % 2 == 0 ? MODEL_MSC_BBB : MODEL_MSC_UAS, TENDRIL_SPEED_HIGH);
        if (ms % 2 == 0) {
            model_msc_layout(&m, MODEL_MSC_AUTO_CDROM);
        }
        model_msc_lun(&m, 1, 0x00, 512, 64);
        m.luns[0].not_ready = 2;
        struct tendril_hc *hc = plug(&m);
        fake_hc_run(hc, ms / 3);
        fake_hc_plug(hc, 1, NULL);
        fake_hc_run(hc, 500);
        CHECK(fake_hc_settle(hc, 5000));
        finish(hc, &m);
    }
}

// The controller dies under a command: the request fails, and the device comes
// back once the controller is started again.
static void controller_failure(void) {
    struct model_msc m;
    struct io io;
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    struct tendril_hc *hc = start(&m);
    model_msc_fault(&m, MODEL_MSC_FAULT_DATA_PENDING, OP_READ10);
    CHECK(submit(seen.luns[0], &io, TENDRIL_MSC_READ, 0, 4, buf) == TENDRIL_OK);
    fake_hc_run(hc, 100);
    fake_hc_fail(hc);
    CHECK(fake_hc_run_until(hc, io_finished, &io, 1000));
    CHECK(io.req.status == TENDRIL_ERR_NO_DEVICE);
    fake_hc_run(hc, 3000);
    CHECK(fake_hc_settle(hc, SETTLE_MS));
    CHECK(seen.detaches == 1 && seen.attaches == 2);
    CHECK(read_back(hc, &m, 0, 0, 4));
    finish(hc, &m);
}

static int stopped_submit;
static int stopped_command;
static int stopped_check;

// Calls into the driver of a device found gone, before its disconnection.
static void stopped_done(struct tendril_msc_request *req) {
    static const uint8_t tur[6] = { OP_TEST_UNIT_READY };
    struct io *io = req->context;
    struct tendril_msc_lun *lun = req->internal.lun;
    io->done = true;
    open_requests--;
    stopped_submit = tendril_msc_submit(lun, req);
    stopped_command = tendril_msc_command(lun, tur, 6, NULL, 0, false, NULL, NULL, NULL);
    stopped_check = tendril_msc_check_medium(lun, check_done, NULL);
}

static void calls_when_gone(void) {
    struct model_msc m;
    struct io io;
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    struct tendril_hc *hc = start(&m);
    model_msc_fault(&m, MODEL_MSC_FAULT_DATA_PENDING, OP_READ10);
    CHECK(submit(seen.luns[0], &io, TENDRIL_MSC_READ, 0, 4, buf) == TENDRIL_OK);
    io.req.done = stopped_done;
    fake_hc_run(hc, 100);
    fake_hc_fail(hc);
    CHECK(fake_hc_run_until(hc, io_finished, &io, 1000));
    CHECK(stopped_submit == TENDRIL_ERR_NO_DEVICE);
    CHECK(stopped_command == TENDRIL_ERR_NO_DEVICE);
    CHECK(stopped_check == TENDRIL_ERR_NO_DEVICE);
    finish(hc, &m);
}

// Suspending

static void suspend_resume(void) {
    static const uint8_t tur[6] = { OP_TEST_UNIT_READY };
    struct model_msc m;
    struct check c = { false, 0 };
    struct io io;
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    struct tendril_hc *hc = start(&m);
    struct tendril_msc_lun *lun = seen.luns[0];
    struct tendril_device *dev = tendril_hc_port_device(hc, 1);
    CHECK(tendril_device_suspend(dev, false, check_done, &c) == TENDRIL_OK);
    CHECK(fake_hc_run_until(hc, check_finished, &c, 10000) && c.status == TENDRIL_OK);
    CHECK(tendril_device_suspended(dev));
    CHECK(submit(lun, &io, TENDRIL_MSC_READ, 0, 1, buf) == TENDRIL_ERR_SUSPENDED);
    int st = tendril_msc_command(lun, tur, 6, NULL, 0, false, NULL, NULL, NULL);
    CHECK(st == TENDRIL_ERR_SUSPENDED);
    CHECK(tendril_msc_check_medium(lun, check_done, NULL) == TENDRIL_ERR_SUSPENDED);
    c.done = false;
    CHECK(tendril_device_resume(dev, check_done, &c) == TENDRIL_OK);
    CHECK(fake_hc_run_until(hc, check_finished, &c, 10000) && c.status == TENDRIL_OK);
    CHECK(read_back(hc, &m, 0, 0, 4));
    // Refused while a request runs.
    model_msc_fault(&m, MODEL_MSC_FAULT_DATA_PENDING, OP_READ10);
    CHECK(submit(lun, &io, TENDRIL_MSC_READ, 0, 4, buf) == TENDRIL_OK);
    fake_hc_run(hc, 100);
    CHECK(tendril_device_suspend(dev, false, check_done, &c) == TENDRIL_ERR_BUSY);
    CHECK(fake_hc_run_until(hc, io_finished, &io, 60000) && io.req.status == TENDRIL_OK);
    // System sleep.
    CHECK(tendril_hc_suspend(hc, false) == TENDRIL_OK);
    CHECK(tendril_hc_resume(hc) == TENDRIL_OK);
    CHECK(fake_hc_settle(hc, SETTLE_MS));
    CHECK(read_back(hc, &m, 0, 0, 4));
    finish(hc, &m);
}

// Quirks

// ALCOR UMCR_9361: no GET MAX LUN, so one unit.
static void quirk_no_get_max_lun(void) {
    struct model_msc m;
    bool present;
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    model_msc_set_ids(&m, 0x058f, 0x9361, 0x0100);
    model_msc_lun(&m, 1, 0x00, 512, 64);
    CHECK(plug_once(&m, &present) == 1 && present);
    CHECK(m.max_lun_requests == 0);
}

// IOMEGA ZIP100: START STOP UNIT in place of TEST UNIT READY. OLYMPUS E_330:
// neither, nor SYNCHRONIZE CACHE or GET MAX LUN.
static void quirk_no_test_unit_ready(void) {
    struct model_msc m;
    bool present;
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    model_msc_set_ids(&m, 0x059b, 0x0001, 0x0100);
    CHECK(plug_once(&m, &present) == 1 && present);
    CHECK(m.counts[OP_TEST_UNIT_READY] == 0 && m.luns[0].starts == 1);
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    model_msc_set_ids(&m, 0x07b4, 0x0118, 0x0100);
    struct tendril_hc *hc = start(&m);
    CHECK(seen.luns[0] != NULL && tendril_msc_present(seen.luns[0]));
    CHECK(m.counts[OP_TEST_UNIT_READY] == 0 && m.luns[0].starts == 0);
    CHECK(m.max_lun_requests == 0);
    CHECK(run_io(hc, seen.luns[0], TENDRIL_MSC_FLUSH, 0, 0, NULL) == TENDRIL_OK);
    CHECK(m.counts[OP_SYNC_CACHE10] == 0);
    finish(hc, &m);
}

// KINGSTON HYPERX3_0: no INQUIRY, so a removable direct access unit.
static void quirk_no_inquiry(void) {
    struct model_msc m;
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    model_msc_set_ids(&m, 0x0951, 0x162b, 0x0100);
    struct tendril_hc *hc = start(&m);
    struct tendril_msc_lun *lun = seen.luns[0];
    CHECK(lun != NULL && tendril_msc_removable(lun) && tendril_msc_type(lun) == 0);
    CHECK(m.counts[OP_INQUIRY] == 0);
    CHECK(read_back(hc, &m, 0, 0, 4));
    finish(hc, &m);
}

// CREATIVE NOMAD: READ CAPACITY gives the block count.
static void quirk_capacity_off_by_one(void) {
    struct model_msc m;
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_FULL);
    model_msc_set_ids(&m, 0x041e, 0x4106, 0x0100);
    m.capacity_off_by_one = true;
    struct tendril_hc *hc = start(&m);
    CHECK(seen.luns[0] != NULL && tendril_msc_blocks(seen.luns[0]) == 2048);
    CHECK(read_back(hc, &m, 0, 2047, 1));
    finish(hc, &m);
}

// RALINK RT_STOR: left alone.
static void quirk_ignore(void) {
    struct model_msc m;
    bool present;
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    model_msc_set_ids(&m, 0x148f, 0x2878, 0x0001);
    CHECK(plug_once(&m, &present) == 0);
    CHECK(m.commands == 0);
}

// ASAHIOPTICAL: REQUEST SENSE leaves a unit attention, which INQUIRY keeps
// reporting; without the quirk, the unit is never seen.
static void quirk_no_rs_clear_ua(void) {
    struct model_msc m;
    bool present;
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    model_msc_set_ids(&m, 0x0a17, 0x9999, 0x0100);
    m.inquiry_ua = true;
    m.sense_keeps_ua = true;
    model_msc_unit_attention(&m, 0, 0x29, 0x00);
    CHECK(plug_once(&m, &present) == 1 && present);
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    m.inquiry_ua = true;
    m.sense_keeps_ua = true;
    model_msc_unit_attention(&m, 0, 0x29, 0x00);
    CHECK(plug_once(&m, &present) == 0);
    CHECK(m.counts[OP_INQUIRY] == 8);
}

// SIGMATEL I_BEAD100: the Shuttle request first, and set up anew after a reset
// rather than kept.
static void quirk_shuttle_init(void) {
    struct model_msc m;
    struct check c = { false, 0 };
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    model_msc_set_ids(&m, 0x066f, 0x8008, 0x0100);
    model_msc_fault(&m, MODEL_MSC_FAULT_SHUTTLE_STALL, MODEL_MSC_ANY);
    struct tendril_hc *hc = start(&m);
    CHECK(seen.attaches == 1 && m.shuttle_requests == 1);
    struct tendril_device *dev = tendril_hc_port_device(hc, 1);
    CHECK(tendril_device_reset(dev, check_done, &c) == TENDRIL_OK);
    CHECK(fake_hc_run_until(hc, check_finished, &c, 10000));
    CHECK(c.status == TENDRIL_ERR_NO_DEVICE);
    CHECK(fake_hc_settle(hc, SETTLE_MS));
    CHECK(seen.detaches == 1 && seen.attaches == 2 && m.shuttle_requests == 2);
    CHECK(read_back(hc, &m, 0, 0, 4));
    finish(hc, &m);
}

// REALTEK RTW8821CU_CD: ejected, for the device to come back as what it is.
static void quirk_scsi_eject(void) {
    struct model_msc m;
    bool present;
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    model_msc_set_ids(&m, 0x0bda, 0x1a2b, 0x0100);
    m.luns[0].removable = true;
    CHECK(plug_once(&m, &present) == 0);
    CHECK(m.counts[OP_TEST_UNIT_READY] == 1 && m.luns[0].ejects == 1);
    CHECK(m.device.configuration == 0);
}

// An auto-install CD-ROM configuration, left for the next one.
static void auto_cdrom(void) {
    struct model_msc m;
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    model_msc_layout(&m, MODEL_MSC_AUTO_CDROM);
    struct tendril_hc *hc = start(&m);
    CHECK(m.device.configuration == 2);
    CHECK(seen.attaches == 1 && seen.luns[0] != NULL && tendril_msc_type(seen.luns[0]) == 0);
    CHECK(read_back(hc, &m, 0, 0, 4));
    finish(hc, &m);
    // Its INQUIRY failing once is tried again a second later.
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    model_msc_layout(&m, MODEL_MSC_AUTO_CDROM);
    sense_fault(&m, OP_INQUIRY, MODEL_MSC_SENSE(KEY_NOT_READY, 0x04, 0x01), 1);
    hc = start(&m);
    CHECK(m.device.configuration == 2 && seen.attaches == 1);
    finish(hc, &m);
    // Failing three times, the CD-ROM is taken as it is.
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    model_msc_layout(&m, MODEL_MSC_AUTO_CDROM);
    sense_fault(&m, OP_INQUIRY, MODEL_MSC_SENSE(KEY_NOT_READY, 0x04, 0x01), 3);
    hc = start(&m);
    CHECK(m.device.configuration == 1 && seen.attaches == 1);
    CHECK(seen.luns[0] != NULL && tendril_msc_type(seen.luns[0]) == 0x05);
    CHECK(seen.luns[0] != NULL && !tendril_msc_present(seen.luns[0]));
    finish(hc, &m);
    // A transport failure is not tried again.
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    model_msc_layout(&m, MODEL_MSC_AUTO_CDROM);
    model_msc_fault(&m, MODEL_MSC_FAULT_CSW_STATUS, OP_INQUIRY)->value = 2;
    hc = start(&m);
    CHECK(m.device.configuration == 1 && seen.attaches == 1);
    finish(hc, &m);
}

static const struct tendril_quirk embedder_rows[] = {
    {
        0x1234, 0x0360, 0x0000, 0xffff,
        TENDRIL_MSC_QUIRK_NO_SYNC_CACHE | TENDRIL_MSC_QUIRK_IGNORE_RESIDUE
    },
    {
        0x1234, 0x0361, 0x0000, 0xffff,
        TENDRIL_MSC_QUIRK_WIRE_BBB | TENDRIL_MSC_QUIRK_CMD_SCSI
    },
    {
        0x1234, 0x0362, 0x0000, 0xffff,
        TENDRIL_MSC_QUIRK_WIRE_BBB
    }
};

static struct tendril_quirk_list embedder_list = { embedder_rows, 3, NULL };

// Rows the embedder adds: quirks of its own, and a wire protocol and command
// set that the interface does not give.
static void embedder_quirks(void) {
    struct model_msc m;
    bool present;
    CHECK(tendril_quirks_add(TENDRIL_QUIRKS_MSC, &embedder_list) == TENDRIL_OK);
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    model_msc_set_ids(&m, 0x1234, 0x0360, 0x0100);
    struct tendril_hc *hc = start(&m);
    CHECK(run_io(hc, seen.luns[0], TENDRIL_MSC_FLUSH, 0, 0, NULL) == TENDRIL_OK);
    CHECK(m.counts[OP_SYNC_CACHE10] == 0);
    finish(hc, &m);
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    model_msc_set_ids(&m, 0x1234, 0x0361, 0x0100);
    model_msc_set_interface(&m, 0x07, 0x10);
    CHECK(plug_once(&m, &present) == 1 && present);
    // UAS is left out with a wire protocol forced.
    model_msc_init(&m, MODEL_MSC_UAS, TENDRIL_SPEED_HIGH);
    model_msc_set_ids(&m, 0x1234, 0x0362, 0x0100);
    CHECK(plug_once(&m, &present) == 1 && present);
    CHECK(m.counts[OP_REPORT_LUNS] == 0 && m.max_lun_requests == 1);
}

// Alternate settings: the one of MQ_ALT_IFACE_1, one found past an unusable
// setting 0, and interfaces of no use.
static void alt_settings(void) {
    struct model_msc m;
    bool present;
    // INSYSTEM USBCABLE: CB and ATAPI on alternate setting 1.
    model_msc_init(&m, MODEL_MSC_CB, TENDRIL_SPEED_FULL);
    model_msc_set_ids(&m, 0x05ab, 0x081a, 0x0100);
    model_msc_layout(&m, MODEL_MSC_ALT_FIRST);
    struct tendril_hc *hc = start(&m);
    CHECK(m.device.alts[0] == 1 && seen.luns[0] != NULL);
    CHECK(m.counts[OP_TEST_UNIT_READY] == 0 && m.counts[OP_MODE_SENSE10] == 1);
    CHECK(read_back(hc, &m, 0, 0, 4));
    finish(hc, &m);
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    model_msc_layout(&m, MODEL_MSC_ALT_FIRST);
    CHECK(plug_once(&m, &present) == 1 && present);
    CHECK(m.device.alts[0] == 1);
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    model_msc_set_interface(&m, 0x07, 0x50);
    CHECK(plug_once(&m, &present) == 0 && m.commands == 0);
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    model_msc_set_interface(&m, 0x06, 0x10);
    CHECK(plug_once(&m, &present) == 0 && m.commands == 0);
}

// CBI, CB, and UFI

// CBI with SCSI commands: its interrupts, and their faults.
static void cbi_disk(void) {
    struct model_msc m;
    model_msc_init(&m, MODEL_MSC_CBI, TENDRIL_SPEED_FULL);
    struct tendril_hc *hc = start(&m);
    struct tendril_msc_lun *lun = seen.luns[0];
    CHECK(lun != NULL && tendril_msc_present(lun) && m.max_lun_requests == 0);
    CHECK(read_back(hc, &m, 0, 0, 8));
    CHECK(write_through(hc, &m, 0, 8, 8, 8));
    CHECK(run_io(hc, lun, TENDRIL_MSC_FLUSH, 0, 0, NULL) == TENDRIL_OK);
    CHECK(m.luns[0].flushes == 1);
    size_t reads = m.counts[OP_READ10];
    sense_fault(&m, OP_READ10, MODEL_MSC_SENSE(KEY_MEDIUM_ERROR, 0x11, 0), 1);
    CHECK(read_back(hc, &m, 0, 0, 4));
    CHECK(m.counts[OP_READ10] == reads + 2);
    // Phase error: the command block reset.
    model_msc_fault(&m, MODEL_MSC_FAULT_CSW_STATUS, OP_READ10)->value = 2;
    CHECK(read_back(hc, &m, 0, 0, 4));
    CHECK(m.resets == 1);
    // Not a command completion: the status comes from REQUEST SENSE.
    reads = m.counts[OP_READ10];
    model_msc_fault(&m, MODEL_MSC_FAULT_INTR_TYPE, OP_READ10)->value = 1;
    CHECK(read_back(hc, &m, 0, 0, 4));
    CHECK(m.counts[OP_READ10] == reads + 1);
    model_msc_fault(&m, MODEL_MSC_FAULT_INTR_TYPE, OP_REQUEST_SENSE)->value = 1;
    sense_fault(&m, OP_READ10, MODEL_MSC_SENSE(KEY_MEDIUM_ERROR, 0x11, 0), 1);
    CHECK(read_back(hc, &m, 0, 0, 4));
    model_msc_fault(&m, MODEL_MSC_FAULT_STATUS_SHORT, OP_WRITE10)->bytes = 1;
    CHECK(write_through(hc, &m, 0, 0, 4, 9));
    CHECK(m.resets == 2);
    model_msc_fault(&m, MODEL_MSC_FAULT_STATUS_STALL, OP_READ10)->value = 1;
    CHECK(read_back(hc, &m, 0, 0, 4));
    // A bus error halts the interrupt pipe, which recovery clears too.
    model_msc_fault(&m, MODEL_MSC_FAULT_STATUS_IO, OP_READ10);
    CHECK(read_back(hc, &m, 0, 0, 4));
    CHECK(m.resets == 3);
    // The ADSC stalled, lost, or never answered.
    m.adsc_stall = true;
    sense_fault(&m, OP_READ10, MODEL_MSC_SENSE(KEY_MEDIUM_ERROR, 0x11, 0), 1);
    CHECK(read_back(hc, &m, 0, 0, 4));
    m.adsc_stall = false;
    model_msc_fault(&m, MODEL_MSC_FAULT_COMMAND_STALL, OP_READ10);
    CHECK(read_back(hc, &m, 0, 0, 4));
    model_msc_fault(&m, MODEL_MSC_FAULT_COMMAND_IO, OP_READ10);
    CHECK(read_back(hc, &m, 0, 0, 4));
    CHECK(m.resets == 4);
    model_msc_fault(&m, MODEL_MSC_FAULT_COMMAND_PENDING, OP_WRITE10);
    CHECK(write_through(hc, &m, 0, 0, 4, 10));
    CHECK(m.resets == 5);
    // The data stage.
    model_msc_fault(&m, MODEL_MSC_FAULT_DATA_STALL, OP_READ10)->bytes = 512;
    CHECK(read_back(hc, &m, 0, 0, 4));
    model_msc_fault(&m, MODEL_MSC_FAULT_DATA_IO, OP_WRITE10);
    CHECK(write_through(hc, &m, 0, 0, 4, 11));
    CHECK(m.resets == 6);
    // A failed command block reset, which a device reset ends.
    size_t port_resets = m.port_resets;
    model_msc_fault(&m, MODEL_MSC_FAULT_CSW_STATUS, OP_READ10)->value = 2;
    model_msc_fault(&m, MODEL_MSC_FAULT_RESET_STALL, MODEL_MSC_ANY);
    CHECK(read_back(hc, &m, 0, 0, 4));
    CHECK(m.port_resets == port_resets + 1);
    // A write failing: its data pipe stalled, then cleared.
    sense_fault(&m, OP_WRITE10, MODEL_MSC_SENSE(KEY_DATA_PROTECT, 0x27, 0), 1);
    CHECK(run_io(hc, lun, TENDRIL_MSC_WRITE, 0, 4, data) == TENDRIL_ERR_WRITE_PROTECTED);
    // Without a medium.
    model_msc_change(&m, 0, false);
    CHECK(check_medium(hc, lun) == TENDRIL_OK);
    CHECK(!tendril_msc_present(lun));
    finish(hc, &m);
}

// A UFI floppy drive over CBI: 12-byte commands, ASC and ASCQ in the
// interrupt, and no SYNCHRONIZE CACHE.
static void cbi_ufi(void) {
    struct model_msc m;
    model_msc_init(&m, MODEL_MSC_CBI, TENDRIL_SPEED_FULL);
    model_msc_set_interface(&m, 0x04, 0x00);
    model_msc_lun(&m, 0, 0x00, 512, 2880);
    m.luns[0].removable = true;
    struct tendril_hc *hc = start(&m);
    struct tendril_msc_lun *lun = seen.luns[0];
    CHECK(lun != NULL && tendril_msc_present(lun) && tendril_msc_blocks(lun) == 2880);
    CHECK(m.counts[OP_MODE_SENSE10] == 1 && m.counts[OP_MODE_SENSE6] == 0);
    CHECK(read_back(hc, &m, 0, 2870, 10));
    CHECK(write_through(hc, &m, 0, 0, 18, 12));
    CHECK(run_io(hc, lun, TENDRIL_MSC_FLUSH, 0, 0, NULL) == TENDRIL_OK);
    CHECK(m.counts[OP_SYNC_CACHE10] == 0);
    sense_fault(&m, OP_READ10, MODEL_MSC_SENSE(KEY_MEDIUM_ERROR, 0x11, 0), 1);
    CHECK(read_back(hc, &m, 0, 0, 4));
    model_msc_change(&m, 0, false);
    CHECK(check_medium(hc, lun) == TENDRIL_OK);
    CHECK(!tendril_msc_present(lun) && seen.changes == 1);
    finish(hc, &m);
    // Commands from the embedder carry the unit's number.
    static const uint8_t inquiry[12] = { OP_INQUIRY, 0, 0, 0, 36 };
    struct result r;
    model_msc_init(&m, MODEL_MSC_CBI, TENDRIL_SPEED_FULL);
    model_msc_set_interface(&m, 0x04, 0x00);
    hc = start(&m);
    CHECK(command(hc, seen.luns[0], inquiry, 12, buf, 36, true, NULL, &r) == TENDRIL_OK);
    CHECK(r.status == TENDRIL_OK && r.actual == 36);
    finish(hc, &m);
    // MODE SENSE refused is not swapped for MODE SENSE (6); a failed INQUIRY's
    // interrupt goes unheeded.
    model_msc_init(&m, MODEL_MSC_CBI, TENDRIL_SPEED_FULL);
    model_msc_set_interface(&m, 0x04, 0x00);
    m.no_mode_sense10 = true;
    model_msc_fault(&m, MODEL_MSC_FAULT_CSW_STATUS, OP_INQUIRY)->value = 0x24;
    hc = start(&m);
    CHECK(seen.luns[0] != NULL && tendril_msc_present(seen.luns[0]));
    CHECK(m.counts[OP_MODE_SENSE10] == 1 && m.counts[OP_MODE_SENSE6] == 0);
    finish(hc, &m);
}

// CB: status only from REQUEST SENSE, after every command.
static void cb_disk(void) {
    struct model_msc m;
    model_msc_init(&m, MODEL_MSC_CB, TENDRIL_SPEED_FULL);
    struct tendril_hc *hc = start(&m);
    struct tendril_msc_lun *lun = seen.luns[0];
    CHECK(lun != NULL && tendril_msc_present(lun));
    CHECK(m.counts[OP_REQUEST_SENSE] * 2 == m.commands);
    CHECK(read_back(hc, &m, 0, 0, 8));
    CHECK(write_through(hc, &m, 0, 8, 8, 13));
    sense_fault(&m, OP_READ10, MODEL_MSC_SENSE(KEY_MEDIUM_ERROR, 0x11, 0), 1);
    CHECK(read_back(hc, &m, 0, 0, 4));
    model_msc_fault(&m, MODEL_MSC_FAULT_COMMAND_IO, OP_READ10);
    CHECK(read_back(hc, &m, 0, 0, 4));
    CHECK(m.resets == 1);
    model_msc_fault(&m, MODEL_MSC_FAULT_DATA_STALL, OP_READ10)->bytes = 512;
    CHECK(read_back(hc, &m, 0, 0, 4));
    finish(hc, &m);
}

// Devices of the quirk table over CBI and CB, with their command sets.
static void cbi_quirk_devices(void) {
    static const struct {
        uint16_t vendor;
        uint16_t product;
        uint16_t bcd;
        int wire;
        uint8_t subclass;
        uint8_t protocol;
        uint8_t type;
    } devices[] = {
        // HP CDW8200
        { 0x03f0, 0x0207, 0x0100, MODEL_MSC_CBI, 0x02, 0x00, 0x05 },
        // FUJIPHOTO MASS0100
        { 0x04cb, 0x0100, 0x0100, MODEL_MSC_CBI, 0x06, 0x00, 0x00 },
        // YEDATA FLASHBUSTERU
        { 0x057b, 0x0000, 0x0080, MODEL_MSC_CBI, 0x04, 0x00, 0x00 },
        // SONY DSC
        { 0x054c, 0x0010, 0x0500, MODEL_MSC_CB, 0x06, 0x01, 0x00 },
        // INSYSTEM ATAPI
        { 0x05ab, 0x0031, 0x0100, MODEL_MSC_CB, 0x06, 0x01, 0x0e },
        // TEAC FD05PUB
        { 0x0644, 0x0000, 0x0100, MODEL_MSC_CB, 0x04, 0x01, 0x00 },
        // PANASONIC LS120CAM
        { 0x04da, 0x0901, 0x0100, MODEL_MSC_CBI, 0x04, 0x00, 0x00 },
        // CASIO QV_DIGICAM
        { 0x07cf, 0x1001, 0x0100, MODEL_MSC_CB, 0x06, 0x01, 0x00 }
    };
    for (size_t i = 0; i < sizeof(devices) / sizeof(devices[0]); i++) {
        struct model_msc m;
        model_msc_init(&m, devices[i].wire, TENDRIL_SPEED_FULL);
        model_msc_set_ids(&m, devices[i].vendor, devices[i].product, devices[i].bcd);
        model_msc_set_interface(&m, devices[i].subclass, devices[i].protocol);
        model_msc_lun(&m, 0, devices[i].type, devices[i].type == 0x05 ? 2048 : 512, 1440);
        struct tendril_hc *hc = start(&m);
        CHECK(seen.attaches == 1 && seen.luns[0] != NULL);
        CHECK(seen.luns[0] != NULL && tendril_msc_present(seen.luns[0]));
        CHECK(read_back(hc, &m, 0, 1000, 20));
        if (devices[i].type != 0x05) {
            CHECK(write_through(hc, &m, 0, 10, 20, (uint8_t)i));
        }
        CHECK(run_io(hc, seen.luns[0], TENDRIL_MSC_FLUSH, 0, 0, NULL) == TENDRIL_OK);
        finish(hc, &m);
    }
}

// SHUTTLE EUSB: CBI with the Shuttle request, set up anew after the device
// reset that failed recovery ends in.
static void cbi_shuttle(void) {
    struct model_msc m;
    struct io io;
    model_msc_init(&m, MODEL_MSC_CBI, TENDRIL_SPEED_FULL);
    model_msc_set_ids(&m, 0x04e6, 0x0001, 0x0100);
    struct tendril_hc *hc = start(&m);
    CHECK(seen.attaches == 1 && m.shuttle_requests == 1);
    CHECK(m.counts[OP_TEST_UNIT_READY] == 0 && m.luns[0].starts == 0);
    model_msc_fault(&m, MODEL_MSC_FAULT_CSW_STATUS, OP_READ10)->value = 2;
    model_msc_fault(&m, MODEL_MSC_FAULT_RESET_STALL, MODEL_MSC_ANY);
    CHECK(submit(seen.luns[0], &io, TENDRIL_MSC_READ, 0, 4, buf) == TENDRIL_OK);
    CHECK(fake_hc_run_until(hc, io_finished, &io, 60000));
    CHECK(io.req.status == TENDRIL_ERR_NO_DEVICE);
    CHECK(fake_hc_settle(hc, SETTLE_MS));
    CHECK(seen.detaches == 1 && seen.attaches == 2 && m.shuttle_requests == 2);
    finish(hc, &m);
}

// UAS without streams, at high speed

// Task management failing `count` times with TASK MANAGEMENT FUNCTION FAILED.
static struct model_msc_fault *tm_fail(struct model_msc *m, size_t count) {
    struct model_msc_fault *f = model_msc_fault(m, MODEL_MSC_FAULT_TM_FAIL, MODEL_MSC_ANY);
    f->value = 0x05;
    f->count = count;
    return f;
}

static void uas_disk(void) {
    static const uint8_t inquiry[] = { OP_INQUIRY, 0, 0, 0, 36, 0 };
    struct model_msc m;
    struct result r;
    model_msc_init(&m, MODEL_MSC_UAS, TENDRIL_SPEED_HIGH);
    model_msc_lun(&m, 1, 0x00, 4096, 256);
    struct tendril_hc *hc = start(&m);
    CHECK(m.device.alts[0] == 1 && m.counts[OP_REPORT_LUNS] == 1);
    CHECK(seen.attaches == 2 && m.max_lun_requests == 0);
    CHECK(read_back(hc, &m, 0, 0, 200));
    CHECK(write_through(hc, &m, 0, 300, 200, 14));
    CHECK(read_back(hc, &m, 1, 10, 20));
    CHECK(write_through(hc, &m, 1, 30, 20, 15));
    CHECK(run_io(hc, seen.luns[1], TENDRIL_MSC_FLUSH, 0, 0, NULL) == TENDRIL_OK);
    CHECK(m.luns[1].flushes == 1);
    CHECK(command(hc, seen.luns[1], inquiry, 6, buf, 36, true, NULL, &r) == TENDRIL_OK);
    CHECK(r.status == TENDRIL_OK && r.scsi_status == SCSI_GOOD && r.actual == 36);
    finish(hc, &m);
}

// REPORT LUNS: flat space addresses, entries of no use, and failures.
static void uas_report_luns(void) {
    struct model_msc m;
    bool present;
    model_msc_init(&m, MODEL_MSC_UAS, TENDRIL_SPEED_HIGH);
    model_msc_lun(&m, 1, 0x00, 512, 64);
    m.flat_luns = true;
    struct tendril_hc *hc = start(&m);
    CHECK(seen.attaches == 2 && seen.luns[1] != NULL);
    CHECK(read_back(hc, &m, 1, 0, 4));
    finish(hc, &m);
    model_msc_init(&m, MODEL_MSC_UAS, TENDRIL_SPEED_HIGH);
    model_msc_lun(&m, 1, 0x00, 512, 64);
    m.odd_luns = true;
    hc = start(&m);
    CHECK(seen.attaches == 2);
    finish(hc, &m);
    model_msc_init(&m, MODEL_MSC_UAS, TENDRIL_SPEED_HIGH);
    model_msc_lun(&m, 1, 0x00, 512, 64);
    sense_fault(&m, OP_REPORT_LUNS, MODEL_MSC_SENSE(KEY_ILLEGAL_REQUEST, 0x20, 0), 1);
    CHECK(plug_once(&m, &present) == 1 && present);
    model_msc_init(&m, MODEL_MSC_UAS, TENDRIL_SPEED_HIGH);
    model_msc_lun(&m, 1, 0x00, 512, 64);
    sense_fault(&m, OP_REPORT_LUNS, MODEL_MSC_SENSE(KEY_UNIT_ATTENTION, 0x29, 0), 2);
    CHECK(plug_once(&m, &present) == 2 && present);
    CHECK(m.counts[OP_REPORT_LUNS] == 3);
}

// Faults of UAS commands, and the task management that recovers from them.
static void uas_faults(void) {
    struct model_msc m;
    model_msc_init(&m, MODEL_MSC_UAS, TENDRIL_SPEED_HIGH);
    struct tendril_hc *hc = start(&m);
    sense_fault(&m, OP_READ10, MODEL_MSC_SENSE(KEY_MEDIUM_ERROR, 0x11, 0), 1);
    CHECK(read_back(hc, &m, 0, 0, 4));
    model_msc_fault(&m, MODEL_MSC_FAULT_STATUS, OP_READ10)->value = SCSI_BUSY;
    CHECK(read_back(hc, &m, 0, 0, 4));
    model_msc_fault(&m, MODEL_MSC_FAULT_STATUS, OP_WRITE10)->value = SCSI_TASK_SET_FULL;
    CHECK(write_through(hc, &m, 0, 0, 4, 16));
    model_msc_fault(&m, MODEL_MSC_FAULT_STATUS, OP_READ10)->value = 0x18;
    CHECK(read_back(hc, &m, 0, 0, 4));
    CHECK(m.tm_requests == 0);
    model_msc_fault(&m, MODEL_MSC_FAULT_STRAY, OP_READ10);
    CHECK(read_back(hc, &m, 0, 0, 4));
    CHECK(m.tm_requests == 0);
    // Each of these fails the command, which an ABORT TASK ends.
    static const int kinds[] = {
        MODEL_MSC_FAULT_RESPONSE, MODEL_MSC_FAULT_READY_WRONG, MODEL_MSC_FAULT_DATA_IO,
        MODEL_MSC_FAULT_STATUS_STALL, MODEL_MSC_FAULT_STATUS_SHORT,
        MODEL_MSC_FAULT_STATUS_IO, MODEL_MSC_FAULT_COMMAND_STALL,
        MODEL_MSC_FAULT_COMMAND_IO, MODEL_MSC_FAULT_STATUS_PENDING,
        MODEL_MSC_FAULT_DATA_PENDING, MODEL_MSC_FAULT_COMMAND_PENDING
    };
    for (size_t i = 0; i < sizeof(kinds) / sizeof(int); i++) {
        size_t tm = m.tm_requests;
        struct model_msc_fault *f = model_msc_fault(&m, kinds[i], OP_READ10);
        if (kinds[i] == MODEL_MSC_FAULT_RESPONSE) {
            f->value = 0x02;
        }
        f->bytes = 8;
        CHECK(read_back(hc, &m, 0, 0, 4));
        CHECK(m.tm_requests == tm + 1 && m.tm_function == 0x01);
    }
    model_msc_fault(&m, MODEL_MSC_FAULT_DATA_STALL, OP_WRITE10)->bytes = 512;
    CHECK(write_through(hc, &m, 0, 0, 4, 17));
    model_msc_fault(&m, MODEL_MSC_FAULT_READY_WRONG, OP_WRITE10);
    CHECK(write_through(hc, &m, 0, 0, 4, 18));
    // The ABORT TASK failing: the unit is reset; that failing too, the device.
    size_t tm = m.tm_requests;
    model_msc_fault(&m, MODEL_MSC_FAULT_RESPONSE, OP_READ10)->value = 0x02;
    tm_fail(&m, 1);
    CHECK(read_back(hc, &m, 0, 0, 4));
    CHECK(m.tm_requests == tm + 2 && m.tm_function == 0x08);
    size_t port_resets = m.port_resets;
    model_msc_fault(&m, MODEL_MSC_FAULT_RESPONSE, OP_READ10)->value = 0x02;
    tm_fail(&m, 2);
    CHECK(read_back(hc, &m, 0, 0, 4));
    CHECK(m.port_resets == port_resets + 1);
    tm = m.tm_requests;
    model_msc_fault(&m, MODEL_MSC_FAULT_RESPONSE, OP_READ10)->value = 0x02;
    model_msc_fault(&m, MODEL_MSC_FAULT_TM_PENDING, MODEL_MSC_ANY);
    CHECK(read_back(hc, &m, 0, 0, 4));
    CHECK(m.tm_requests == tm + 2);
    // IUs of the aborted command coming before the response.
    model_msc_fault(&m, MODEL_MSC_FAULT_DATA_IO, OP_READ10);
    model_msc_fault(&m, MODEL_MSC_FAULT_TM_STRAY, MODEL_MSC_ANY);
    CHECK(read_back(hc, &m, 0, 0, 4));
    CHECK(seen.attaches == 1 && seen.detaches == 0);
    finish(hc, &m);
}

// UAS that cannot be set up falls back to Bulk-Only, and UAS needs high speed.
static void uas_fallback(void) {
    struct model_msc m;
    bool present;
    model_msc_init(&m, MODEL_MSC_UAS, TENDRIL_SPEED_HIGH);
    model_msc_layout(&m, MODEL_MSC_UAS_BROKEN);
    struct tendril_hc *hc = start(&m);
    CHECK(seen.attaches == 1 && m.device.alts[0] == 0 && m.max_lun_requests == 1);
    CHECK(read_back(hc, &m, 0, 0, 4));
    finish(hc, &m);
    model_msc_init(&m, MODEL_MSC_UAS, TENDRIL_SPEED_FULL);
    CHECK(plug_once(&m, &present) == 1 && present);
    CHECK(m.counts[OP_REPORT_LUNS] == 0);
    model_msc_init(&m, MODEL_MSC_UAS, TENDRIL_SPEED_HIGH);
    model_msc_layout(&m, MODEL_MSC_UAS_ONLY);
    CHECK(plug_once(&m, &present) == 1 && present);
    CHECK(m.counts[OP_REPORT_LUNS] == 1);
    model_msc_init(&m, MODEL_MSC_UAS, TENDRIL_SPEED_HIGH);
    model_msc_layout(&m, MODEL_MSC_UAS_ONLY | MODEL_MSC_UAS_BROKEN);
    CHECK(plug_once(&m, &present) == 0 && m.commands == 0);
    model_msc_init(&m, MODEL_MSC_UAS, TENDRIL_SPEED_FULL);
    model_msc_layout(&m, MODEL_MSC_UAS_ONLY);
    CHECK(plug_once(&m, &present) == 0 && m.commands == 0);
}

static uint8_t tape_a[1024 * 1024];
static uint8_t tape_b[1024 * 1024];
static uint8_t replay_input[1024 * 1024];

// What the seeds program does: a tape recorded from the model, through
// exercise_device(), replays through a stream as the model ran, each answer
// the same, so that the stream's own tape matches it.
static void stream_replay(void) {
    static const int wires[] = { MODEL_MSC_BBB, MODEL_MSC_CBI, MODEL_MSC_UAS };
    exercise_register();
    for (size_t i = 0; i < sizeof(wires) / sizeof(int); i++) {
        struct model_msc m;
        struct model_stream stream;
        struct model_tape a = { .data = tape_a, .room = sizeof(tape_a) };
        struct model_tape b = { .data = tape_b, .room = sizeof(tape_b) };
        model_msc_init(&m, wires[i], TENDRIL_SPEED_HIGH);
        model_msc_fault(&m, MODEL_MSC_FAULT_DATA_STALL, OP_READ10)->bytes = 512;
        m.device.tape = &a;
        exercise_device(&m.device);
        CHECK(!a.full && a.size != 0);
        size_t head = model_stream_head(
            replay_input, sizeof(replay_input), TENDRIL_SPEED_HIGH, m.device_desc, m.config
        );
        CHECK(head != 0 && head + a.size <= sizeof(replay_input));
        if (head == 0 || head + a.size > sizeof(replay_input)) {
            model_msc_free(&m);
            continue;
        }
        memcpy(replay_input + head, tape_a, a.size);
        model_stream_init(&stream, replay_input, head + a.size);
        stream.device.tape = &b;
        exercise_device(&stream.device);
        CHECK(b.size == a.size && memcmp(tape_a, tape_b, a.size) == 0);
        model_msc_free(&m);
    }
}

// Allocations failing, one at a time, through a device's whole life, its
// recoveries from faults included.
static void alloc_failures(void) {
    static const uint8_t tur[6] = { OP_TEST_UNIT_READY };
    static const int wires[] = { MODEL_MSC_BBB, MODEL_MSC_CBI, MODEL_MSC_UAS };
    for (size_t i = 0; i < 3 * 250; i++) {
        size_t n = i % 250 + 1;
        struct model_msc m;
        struct result r;
        model_msc_init(&m, wires[i / 250], TENDRIL_SPEED_HIGH);
        model_msc_lun(&m, 1, 0x05, 2048, 64);
        model_msc_fault(&m, MODEL_MSC_FAULT_DATA_STALL, OP_READ10)->bytes = 512;
        model_msc_fault(&m, MODEL_MSC_FAULT_STATUS_STALL, OP_READ10)->skip = 1;
        model_msc_fault(&m, MODEL_MSC_FAULT_CSW_STATUS, OP_TEST_UNIT_READY)->value = 2;
        struct tendril_hc *hc = plug(&m);
        glue_fail_alloc(n);
        (void)fake_hc_settle(hc, 20000);
        if (seen.luns[0] != NULL) {
            (void)run_io(hc, seen.luns[0], TENDRIL_MSC_READ, 0, 4, buf);
            (void)run_io(hc, seen.luns[0], TENDRIL_MSC_READ, 0, 4, buf);
            (void)command(hc, seen.luns[0], tur, 6, NULL, 0, false, NULL, &r);
            (void)check_medium(hc, seen.luns[0]);
        }
        glue_fail_alloc(0);
        fake_hc_plug(hc, 1, NULL);
        fake_hc_run(hc, 500);
        finish(hc, &m);
        CHECK(glue_outstanding() == 0);
    }
}

// UAS commands cut short: by unplugging, by the controller dying, and by a
// reset of the device, which they go again after.
static void uas_interrupted(void) {
    struct model_msc m;
    struct io io;
    struct check c = { false, 0 };
    model_msc_init(&m, MODEL_MSC_UAS, TENDRIL_SPEED_HIGH);
    struct tendril_hc *hc = start(&m);
    model_msc_fault(&m, MODEL_MSC_FAULT_DATA_PENDING, OP_READ10);
    CHECK(submit(seen.luns[0], &io, TENDRIL_MSC_READ, 0, 4, buf) == TENDRIL_OK);
    fake_hc_run(hc, 100);
    CHECK(tendril_device_reset(tendril_hc_port_device(hc, 1), check_done, &c) == TENDRIL_OK);
    CHECK(fake_hc_run_until(hc, io_finished, &io, 10000));
    CHECK(io.req.status == TENDRIL_OK && same(&m, 0, 0, 4, buf));
    // A reset under task management.
    c.done = false;
    model_msc_fault(&m, MODEL_MSC_FAULT_RESPONSE, OP_READ10)->value = 0x02;
    model_msc_fault(&m, MODEL_MSC_FAULT_TM_PENDING, MODEL_MSC_ANY);
    CHECK(submit(seen.luns[0], &io, TENDRIL_MSC_READ, 0, 4, buf) == TENDRIL_OK);
    fake_hc_run(hc, 100);
    CHECK(!io.done && m.tm_requests == 1);
    CHECK(tendril_device_reset(tendril_hc_port_device(hc, 1), check_done, &c) == TENDRIL_OK);
    CHECK(fake_hc_run_until(hc, io_finished, &io, 10000));
    CHECK(io.req.status == TENDRIL_OK && m.tm_requests == 1);
    // The controller dying under a command.
    model_msc_fault(&m, MODEL_MSC_FAULT_DATA_PENDING, OP_READ10);
    CHECK(submit(seen.luns[0], &io, TENDRIL_MSC_READ, 0, 4, buf) == TENDRIL_OK);
    fake_hc_run(hc, 100);
    fake_hc_fail(hc);
    CHECK(fake_hc_run_until(hc, io_finished, &io, 1000));
    CHECK(io.req.status == TENDRIL_ERR_NO_DEVICE);
    CHECK(fake_hc_settle(hc, SETTLE_MS));
    CHECK(seen.attaches == 2);
    // Unplugged under task management.
    model_msc_fault(&m, MODEL_MSC_FAULT_RESPONSE, OP_READ10)->value = 0x02;
    model_msc_fault(&m, MODEL_MSC_FAULT_TM_PENDING, MODEL_MSC_ANY);
    CHECK(submit(seen.luns[0], &io, TENDRIL_MSC_READ, 0, 4, buf) == TENDRIL_OK);
    fake_hc_run(hc, 100);
    fake_hc_plug(hc, 1, NULL);
    CHECK(fake_hc_run_until(hc, io_finished, &io, 10000));
    CHECK(io.req.status != TENDRIL_OK);
    fake_hc_run(hc, 500);
    finish(hc, &m);
}

// More UAS: commands of two units, many stray IUs, the data stage given up on,
// NO SENSE, task management stalled or succeeding, and odd IUs.
static void uas_more(void) {
    struct model_msc m;
    struct io a;
    struct io b;
    model_msc_init(&m, MODEL_MSC_UAS, TENDRIL_SPEED_HIGH);
    model_msc_lun(&m, 1, 0x00, 512, 64);
    struct tendril_hc *hc = start(&m);
    CHECK(submit(seen.luns[0], &a, TENDRIL_MSC_READ, 0, 64, buf) == TENDRIL_OK);
    CHECK(submit(seen.luns[1], &b, TENDRIL_MSC_READ, 0, 64, data) == TENDRIL_OK);
    fake_hc_run(hc, 500);
    CHECK(a.done && a.req.status == TENDRIL_OK && same(&m, 0, 0, 64, buf));
    CHECK(b.done && b.req.status == TENDRIL_OK && same(&m, 1, 0, 64, data));
    model_msc_fault(&m, MODEL_MSC_FAULT_STRAY, OP_READ10)->value = 40;
    CHECK(read_back(hc, &m, 0, 0, 4));
    CHECK(m.tm_requests == 1);
    model_msc_fault(&m, MODEL_MSC_FAULT_DATA_ABORT, OP_READ10);
    CHECK(read_back(hc, &m, 0, 0, 4));
    // CHECK CONDITION with NO SENSE.
    size_t tests = m.counts[OP_TEST_UNIT_READY];
    sense_fault(&m, OP_TEST_UNIT_READY, MODEL_MSC_SENSE(0x0, 0, 0), 1);
    CHECK(check_medium(hc, seen.luns[0]) == TENDRIL_OK);
    CHECK(m.counts[OP_TEST_UNIT_READY] == tests + 1 && tendril_msc_present(seen.luns[0]));
    // A stalled TASK MANAGEMENT IU.
    size_t tm = m.tm_requests;
    model_msc_fault(&m, MODEL_MSC_FAULT_RESPONSE, OP_READ10)->value = 0x02;
    model_msc_fault(&m, MODEL_MSC_FAULT_TM_STALL, MODEL_MSC_ANY);
    CHECK(read_back(hc, &m, 0, 0, 4));
    CHECK(m.tm_requests > tm);
    // The aborted command's sense IU before the response.
    model_msc_fault(&m, MODEL_MSC_FAULT_STATUS_PENDING, OP_READ10);
    model_msc_fault(&m, MODEL_MSC_FAULT_TM_STRAY, MODEL_MSC_ANY);
    CHECK(read_back(hc, &m, 0, 0, 4));
    // A status IU too short to have a tag, and a ready IU twice.
    model_msc_fault(&m, MODEL_MSC_FAULT_STATUS_SHORT, OP_READ10)->bytes = 2;
    CHECK(read_back(hc, &m, 0, 0, 4));
    model_msc_fault(&m, MODEL_MSC_FAULT_READY_WRONG, OP_READ10)->value = 1;
    CHECK(read_back(hc, &m, 0, 0, 4));
    // FUNCTION SUCCEEDED for the ABORT TASK.
    tm = m.tm_requests;
    model_msc_fault(&m, MODEL_MSC_FAULT_RESPONSE, OP_READ10)->value = 0x02;
    tm_fail(&m, 1)->value = 0x08;
    CHECK(read_back(hc, &m, 0, 0, 4));
    CHECK(m.tm_requests == tm + 1);
    // The controller dying under task management.
    struct io io;
    model_msc_fault(&m, MODEL_MSC_FAULT_RESPONSE, OP_READ10)->value = 0x02;
    model_msc_fault(&m, MODEL_MSC_FAULT_TM_PENDING, MODEL_MSC_ANY);
    CHECK(submit(seen.luns[0], &io, TENDRIL_MSC_READ, 0, 4, buf) == TENDRIL_OK);
    fake_hc_run(hc, 100);
    fake_hc_fail(hc);
    CHECK(fake_hc_run_until(hc, io_finished, &io, 1000));
    CHECK(io.req.status == TENDRIL_ERR_NO_DEVICE);
    CHECK(fake_hc_settle(hc, SETTLE_MS));
    finish(hc, &m);
}

// UAS device resets ending in another device, and failing.
static void uas_device_reset(void) {
    static const char *const other[] = { "Tendril", "Mass storage", "MSC0002" };
    struct model_msc m;
    struct io io;
    model_msc_init(&m, MODEL_MSC_UAS, TENDRIL_SPEED_HIGH);
    struct tendril_hc *hc = start(&m);
    m.device.strings = other;
    model_msc_fault(&m, MODEL_MSC_FAULT_RESPONSE, OP_READ10)->value = 0x02;
    tm_fail(&m, 2);
    CHECK(submit(seen.luns[0], &io, TENDRIL_MSC_READ, 0, 4, buf) == TENDRIL_OK);
    CHECK(fake_hc_run_until(hc, io_finished, &io, 60000));
    CHECK(io.req.status == TENDRIL_ERR_NO_DEVICE);
    CHECK(fake_hc_settle(hc, SETTLE_MS));
    CHECK(seen.attaches == 2 && seen.detaches == 1);
    // The reset's own allocation failing: the device is given up on.
    model_msc_fault(&m, MODEL_MSC_FAULT_RESPONSE, OP_READ10)->value = 0x02;
    tm_fail(&m, 2);
    CHECK(submit(seen.luns[0], &io, TENDRIL_MSC_READ, 0, 4, buf) == TENDRIL_OK);
    glue_fail_alloc(1);
    CHECK(fake_hc_run_until(hc, io_finished, &io, 60000));
    glue_fail_alloc(0);
    CHECK(io.req.status == TENDRIL_ERR_IO && glue_logged("giving up on the device"));
    CHECK(run_io(hc, seen.luns[0], TENDRIL_MSC_READ, 0, 4, buf) == TENDRIL_ERR_IO);
    finish(hc, &m);
}

// Interfaces: every subclass of a command set, CBI without its interrupt
// endpoint, a setting without bulk OUT, and UAS endpoints past its pipes.
static void interface_kinds(void) {
    static const uint8_t subclasses[] = { 0x00, 0x02, 0x03, 0x05 };
    struct model_msc m;
    bool present;
    for (size_t i = 0; i < sizeof(subclasses); i++) {
        model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
        model_msc_set_interface(&m, subclasses[i], 0x50);
        CHECK(plug_once(&m, &present) == 1 && present);
    }
    model_msc_init(&m, MODEL_MSC_CB, TENDRIL_SPEED_FULL);
    model_msc_set_interface(&m, 0x06, 0x00);
    struct tendril_hc *hc = start(&m);
    CHECK(seen.attaches == 1);
    CHECK(read_back(hc, &m, 0, 0, 4));
    finish(hc, &m);
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    model_msc_layout(&m, MODEL_MSC_NO_BULK_OUT);
    CHECK(plug_once(&m, &present) == 0 && m.commands == 0);
    model_msc_init(&m, MODEL_MSC_UAS, TENDRIL_SPEED_HIGH);
    model_msc_layout(&m, MODEL_MSC_UAS_EXTRA);
    hc = start(&m);
    CHECK(seen.attaches == 1 && m.counts[OP_REPORT_LUNS] == 1);
    CHECK(read_back(hc, &m, 0, 0, 4));
    finish(hc, &m);
    // UAS failing to set up, then the fallback lacking an endpoint.
    model_msc_init(&m, MODEL_MSC_UAS, TENDRIL_SPEED_HIGH);
    model_msc_layout(&m, MODEL_MSC_UAS_BROKEN | MODEL_MSC_NO_BULK_OUT);
    CHECK(plug_once(&m, &present) == 0 && m.commands == 0);
}

// A device of another class is no concern of the driver.
static void other_class(void) {
    struct model_hid kbd;
    memset(&seen, 0, sizeof(struct seen));
    tendril_msc_register(&callbacks);
    model_hid_init(
        &kbd, model_hid_keyboard_desc, model_hid_keyboard_desc_size, 1, TENDRIL_SPEED_FULL
    );
    struct tendril_hc *hc = fake_hc_add(1);
    fake_hc_plug(hc, 1, &kbd.device);
    CHECK(fake_hc_settle(hc, SETTLE_MS));
    CHECK(seen.attaches == 0);
    fake_hc_remove(hc);
}

static struct io late_ios[2];

// Submits two more requests from a flush that ends without a command.
static void flush_done(struct tendril_msc_request *req) {
    struct io *io = req->context;
    io->done = true;
    open_requests--;
    (void)submit(req->internal.lun, &late_ios[0], TENDRIL_MSC_READ, 0, 4, buf);
    (void)submit(req->internal.lun, &late_ios[1], TENDRIL_MSC_READ, 4, 4, data);
}

// Requests held for the unit when it goes, or when a suspend comes, and ones
// submitted from completions that end at once.
static void request_edges(void) {
    struct model_msc m;
    struct io io;
    struct io flush;
    struct check c = { false, 0 };
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    m.no_sync_cache = true;
    struct tendril_hc *hc = start(&m);
    struct tendril_msc_lun *lun = seen.luns[0];
    CHECK(run_io(hc, lun, TENDRIL_MSC_FLUSH, 0, 0, NULL) == TENDRIL_OK);
    CHECK(submit(lun, &io, TENDRIL_MSC_READ, 8, 4, buf) == TENDRIL_OK);
    CHECK(submit(lun, &flush, TENDRIL_MSC_FLUSH, 0, 0, NULL) == TENDRIL_OK);
    flush.req.done = flush_done;
    fake_hc_run(hc, 500);
    CHECK(io.done && flush.done && late_ios[0].done && late_ios[1].done);
    CHECK(late_ios[0].req.status == TENDRIL_OK && late_ios[1].req.status == TENDRIL_OK);
    CHECK(same(&m, 0, 0, 4, buf) && same(&m, 0, 4, 4, data));
    // Held: no suspend, and unplugging fails the request.
    struct tendril_device *dev = tendril_hc_port_device(hc, 1);
    sense_fault(&m, OP_READ10, MODEL_MSC_SENSE(KEY_NOT_READY, 0x04, 0x01), SIZE_MAX);
    CHECK(submit(lun, &io, TENDRIL_MSC_READ, 0, 4, buf) == TENDRIL_OK);
    fake_hc_run(hc, 50);
    CHECK(!io.done);
    CHECK(tendril_device_suspend(dev, false, check_done, &c) == TENDRIL_ERR_BUSY);
    fake_hc_plug(hc, 1, NULL);
    fake_hc_run(hc, 500);
    CHECK(io.done && io.req.status == TENDRIL_ERR_NO_DEVICE);
    finish(hc, &m);
    // A unit waiting to become ready when the device is found gone.
    static const char *const other[] = { "Tendril", "Mass storage", "MSC0002" };
    struct io held;
    model_msc_init(&m, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    model_msc_lun(&m, 1, 0x00, 512, 64);
    hc = start(&m);
    m.device.strings = other;
    model_msc_fault(&m, MODEL_MSC_FAULT_DATA_PENDING, OP_READ10);
    model_msc_fault(&m, MODEL_MSC_FAULT_RESET_STALL, MODEL_MSC_ANY);
    sense_fault(&m, OP_WRITE10, MODEL_MSC_SENSE(KEY_NOT_READY, 0x04, 0x01), SIZE_MAX);
    CHECK(submit(seen.luns[1], &held, TENDRIL_MSC_WRITE, 0, 4, data) == TENDRIL_OK);
    CHECK(submit(seen.luns[0], &io, TENDRIL_MSC_READ, 0, 4, buf) == TENDRIL_OK);
    CHECK(fake_hc_run_until(hc, io_finished, &io, 60000));
    CHECK(io.req.status == TENDRIL_ERR_NO_DEVICE);
    CHECK(fake_hc_run_until(hc, io_finished, &held, 60000));
    CHECK(held.req.status == TENDRIL_ERR_NO_DEVICE);
    CHECK(fake_hc_settle(hc, SETTLE_MS));
    finish(hc, &m);
}

static const struct check_case cases[] = {
    { "bbb_disk", bbb_disk },
    { "bbb_luns", bbb_luns },
    { "odd_block_sizes", odd_block_sizes },
    { "big_disk", big_disk },
    { "max_lun", max_lun },
    { "probe_not_ready", probe_not_ready },
    { "no_medium", no_medium },
    { "probe_unit_attention", probe_unit_attention },
    { "probe_inquiry", probe_inquiry },
    { "probe_capacity", probe_capacity },
    { "probe_mode_sense", probe_mode_sense },
    { "write_protect_kept", write_protect_kept },
    { "sense_formats", sense_formats },
    { "unit_types", unit_types },
    { "few_callbacks", few_callbacks },
    { "capacity_retries", capacity_retries },
    { "request_order", request_order },
    { "request_retries", request_retries },
    { "request_not_ready", request_not_ready },
    { "medium_changes", medium_changes },
    { "medium_checks", medium_checks },
    { "passthrough", passthrough },
    { "bbb_csw", bbb_csw },
    { "bbb_csw_stall", bbb_csw_stall },
    { "bbb_data", bbb_data },
    { "bbb_cbw", bbb_cbw },
    { "bbb_recovery_fails", bbb_recovery_fails },
    { "bbb_device_lost", bbb_device_lost },
    { "bbb_broken", bbb_broken },
    { "embedder_reset", embedder_reset },
    { "unplug_mid_command", unplug_mid_command },
    { "unplug_while_probing", unplug_while_probing },
    { "controller_failure", controller_failure },
    { "calls_when_gone", calls_when_gone },
    { "suspend_resume", suspend_resume },
    { "quirk_no_get_max_lun", quirk_no_get_max_lun },
    { "quirk_no_test_unit_ready", quirk_no_test_unit_ready },
    { "quirk_no_inquiry", quirk_no_inquiry },
    { "quirk_capacity_off_by_one", quirk_capacity_off_by_one },
    { "quirk_ignore", quirk_ignore },
    { "quirk_no_rs_clear_ua", quirk_no_rs_clear_ua },
    { "quirk_shuttle_init", quirk_shuttle_init },
    { "quirk_scsi_eject", quirk_scsi_eject },
    { "auto_cdrom", auto_cdrom },
    { "embedder_quirks", embedder_quirks },
    { "alt_settings", alt_settings },
    { "cbi_disk", cbi_disk },
    { "cbi_ufi", cbi_ufi },
    { "cb_disk", cb_disk },
    { "cbi_quirk_devices", cbi_quirk_devices },
    { "cbi_shuttle", cbi_shuttle },
    { "uas_disk", uas_disk },
    { "uas_report_luns", uas_report_luns },
    { "uas_faults", uas_faults },
    { "uas_fallback", uas_fallback },
    { "uas_interrupted", uas_interrupted },
    { "uas_more", uas_more },
    { "uas_device_reset", uas_device_reset },
    { "interface_kinds", interface_kinds },
    { "other_class", other_class },
    { "request_edges", request_edges },
    { "stream_replay", stream_replay },
    { "alloc_failures", alloc_failures }
};

int main(int argc, char **argv) {
    return check_main(argc, argv, cases, sizeof(cases) / sizeof(struct check_case));
}
