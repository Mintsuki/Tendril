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

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <tendril/spec.h>
#include <tendril/tendril.h>
#include <host/model_msc.h>
#include <host/model.h>

#define REQ_ADSC 0x00
#define REQ_SHUTTLE 0x01
#define REQ_GET_MAX_LUN 0xfe
#define REQ_RESET 0xff

#define CBW_SIGNATURE 0x43425355
#define CSW_SIGNATURE 0x53425355
#define CBW_SIZE 31
#define CSW_SIZE 13

#define EP_BULK_IN 0x81
#define EP_BULK_OUT 0x02
#define EP_INTR_IN 0x83
#define EP_UAS_COMMAND 0x04
#define EP_UAS_COMMAND_BROKEN 0x84
#define EP_UAS_STATUS 0x85
#define EP_UAS_DATA_IN 0x86
#define EP_UAS_DATA_OUT 0x07
#define EP_UAS_EXTRA_IN 0x88
#define EP_UAS_EXTRA_OUT 0x09
#define EP_UAS_EXTRA_INTR 0x8a

#define SUBCLASS_UFI 0x04
#define SUBCLASS_SCSI 0x06
#define PROTO_CBI 0x00
#define PROTO_CB 0x01
#define PROTO_BBB 0x50
#define PROTO_UAS 0x62
#define DT_PIPE_USAGE 0x24

#define OP_TEST_UNIT_READY 0x00
#define OP_REQUEST_SENSE 0x03
#define OP_INQUIRY 0x12
#define OP_MODE_SENSE6 0x1a
#define OP_START_STOP_UNIT 0x1b
#define OP_PREVENT_ALLOW 0x1e
#define OP_READ_FORMAT_CAPACITIES 0x23
#define OP_READ_CAPACITY10 0x25
#define OP_READ10 0x28
#define OP_WRITE10 0x2a
#define OP_VERIFY10 0x2f
#define OP_SYNC_CACHE10 0x35
#define OP_MODE_SENSE10 0x5a
#define OP_READ16 0x88
#define OP_WRITE16 0x8a
#define OP_SYNC_CACHE16 0x91
#define OP_SERVICE_ACTION_IN16 0x9e
#define OP_REPORT_LUNS 0xa0
#define OP_READ12 0xa8
#define OP_WRITE12 0xaa
#define SA_READ_CAPACITY16 0x10

#define KEY_NO_SENSE 0x0
#define KEY_NOT_READY 0x2
#define KEY_ILLEGAL_REQUEST 0x5
#define KEY_UNIT_ATTENTION 0x6
#define KEY_DATA_PROTECT 0x7
#define KEY_ABORTED 0xb

#define STATUS_GOOD 0x00
#define STATUS_CHECK 0x02

#define IU_COMMAND 0x01
#define IU_SENSE 0x03
#define IU_RESPONSE 0x04
#define IU_TASK_MGMT 0x05
#define IU_READ_READY 0x06
#define IU_WRITE_READY 0x07
#define TM_ABORT_TASK 0x01
#define RC_COMPLETE 0x00
#define RC_INVALID_IU 0x02

#define PHASE_IDLE 0
#define PHASE_DATA 1
#define PHASE_STATUS 2

#define DIR_NONE 0
#define DIR_IN 1
#define DIR_OUT 2

static const char *const strings[] = { "Tendril", "Mass storage", "MSC0001" };

static uint16_t get_be16(const uint8_t *p) {
    return (uint16_t)(p[0] << 8 | p[1]);
}

static uint32_t get_be32(const uint8_t *p) {
    return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3];
}

static uint64_t get_be64(const uint8_t *p) {
    return (uint64_t)get_be32(p) << 32 | get_be32(p + 4);
}

static uint32_t get_le32(const uint8_t *p) {
    return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

static void put_be16(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)(v >> 8);
    p[1] = (uint8_t)v;
}

static void put_be32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v >> 24);
    p[1] = (uint8_t)(v >> 16);
    p[2] = (uint8_t)(v >> 8);
    p[3] = (uint8_t)v;
}

static void put_be64(uint8_t *p, uint64_t v) {
    put_be32(p, (uint32_t)(v >> 32));
    put_be32(p + 4, (uint32_t)v);
}

static void put_le32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
    p[2] = (uint8_t)(v >> 16);
    p[3] = (uint8_t)(v >> 24);
}

static size_t smaller(size_t a, size_t b) {
    return a < b ? a : b;
}

static size_t give(uint8_t *data, size_t length, const void *from, size_t size) {
    size_t n = smaller(size, length);
    memcpy(data, from, n);
    return n;
}

// Faults

static bool takes(struct model_msc_fault *f) {
    if (f->count == 0) {
        return false;
    }
    if (f->skip != 0) {
        f->skip--;
        return false;
    }
    if (f->count != SIZE_MAX) {
        f->count--;
    }
    return true;
}

// Arms the faults of a command arriving.
static void begin(struct model_msc *m, uint8_t opcode) {
    m->active = 0;
    m->status_stalls = 0;
    for (size_t i = 0; i < m->num_faults; i++) {
        struct model_msc_fault *f = &m->faults[i];
        if (f->kind < MODEL_MSC_FAULT_MAX_LUN_STALL
         && (f->opcode == MODEL_MSC_ANY || f->opcode == opcode)
         && takes(f)) {
            m->active |= (uint32_t)1 << i;
        }
    }
}

static struct model_msc_fault *active(struct model_msc *m, int kind) {
    for (size_t i = 0; i < m->num_faults; i++) {
        if ((m->active & (uint32_t)1 << i) != 0 && m->faults[i].kind == kind) {
            return &m->faults[i];
        }
    }
    return NULL;
}

static struct model_msc_fault *request_fault(struct model_msc *m, int kind) {
    for (size_t i = 0; i < m->num_faults; i++) {
        struct model_msc_fault *f = &m->faults[i];
        if (f->kind == kind && takes(f)) {
            return f;
        }
    }
    return NULL;
}

// The status stage stalls this time.
static bool status_stalls(struct model_msc *m) {
    struct model_msc_fault *f = active(m, MODEL_MSC_FAULT_STATUS_STALL);
    if (f == NULL || (f->value != 0 && m->status_stalls >= f->value)) {
        return false;
    }
    m->status_stalls++;
    return true;
}

// SCSI

static bool cdrom_mode(const struct model_msc *m) {
    return (m->layout & MODEL_MSC_AUTO_CDROM) != 0 && m->device.configuration == 1;
}

static bool unit_exists(const struct model_msc *m) {
    return m->lun < m->num_luns && (m->lun == 0 || !cdrom_mode(m));
}

static size_t sense_data(
    const struct model_msc *m,
    uint8_t key,
    uint8_t asc,
    uint8_t ascq,
    uint8_t *out
) {
    if (m->descriptor_sense) {
        memset(out, 0, 8);
        out[0] = m->deferred_sense ? 0x73 : 0x72;
        out[1] = key;
        out[2] = asc;
        out[3] = ascq;
        return 8;
    }
    memset(out, 0, 18);
    out[0] = m->deferred_sense ? 0x71 : 0x70;
    out[2] = key;
    out[7] = 10;
    out[12] = asc;
    out[13] = ascq;
    return 18;
}

static void set_sense(struct model_msc *m, uint8_t key, uint8_t asc, uint8_t ascq) {
    m->good = false;
    m->scsi_status = STATUS_CHECK;
    m->status = 1;
    m->key = key;
    m->asc = asc;
    m->ascq = ascq;
    if (unit_exists(m)) {
        struct model_msc_lun *u = &m->luns[m->lun];
        u->sense_key = key;
        u->sense_asc = asc;
        u->sense_ascq = ascq;
    }
}

static void fail(struct model_msc *m, uint8_t key, uint8_t asc, uint8_t ascq) {
    set_sense(m, key, asc, ascq);
    m->dir = DIR_NONE;
    m->dev_len = 0;
    m->disk = false;
}

// A failure in the data stage, after the command was taken.
static void late_fail(struct model_msc *m) {
    set_sense(m, KEY_ABORTED, 0, 0);
}

static void reply(struct model_msc *m, const uint8_t *data, size_t size, size_t alloc) {
    size_t n = smaller(smaller(size, alloc), sizeof(m->buf));
    memcpy(m->buf, data, n);
    m->dir = DIR_IN;
    m->dev_len = n;
    m->disk = false;
}

static void put_string(uint8_t *out, const char *s, size_t n) {
    memset(out, ' ', n);
    memcpy(out, s, smaller(strlen(s), n));
}

static void inquiry(struct model_msc *m, struct model_msc_lun *u) {
    uint8_t d[36] = { 0 };
    if ((m->cdb[1] & 0x01) != 0) {
        fail(m, KEY_ILLEGAL_REQUEST, 0x24, 0x00);
        return;
    }
    if (u == NULL) {
        d[0] = 0x7f;
    } else if (cdrom_mode(m)) {
        d[0] = 0x05;
        d[1] = 0x80;
    } else {
        d[0] = u->type;
        d[1] = u->removable ? 0x80 : 0x00;
    }
    d[2] = m->subclass == SUBCLASS_UFI ? 0x00 : 0x05;
    d[3] = 0x02;
    d[4] = 31;
    if (u != NULL) {
        put_string(d + 8, u->vendor, 8);
        put_string(d + 16, u->product, 16);
        put_string(d + 32, u->revision, 4);
    }
    reply(m, d, smaller(sizeof(d), m->inquiry_length), get_be16(m->cdb + 3));
    if (u != NULL && m->inquiry_ua && u->ua) {
        set_sense(m, KEY_UNIT_ATTENTION, u->ua_asc, u->ua_ascq);
    }
}

static void request_sense(struct model_msc *m, struct model_msc_lun *u) {
    uint8_t d[18];
    uint8_t key = KEY_ILLEGAL_REQUEST;
    uint8_t asc = 0x25;
    uint8_t ascq = 0x00;
    if (u != NULL && u->ua) {
        key = KEY_UNIT_ATTENTION;
        asc = u->ua_asc;
        ascq = u->ua_ascq;
        u->ua = m->sense_keeps_ua;
    } else if (u != NULL) {
        key = u->sense_key;
        asc = u->sense_asc;
        ascq = u->sense_ascq;
    }
    if (u != NULL) {
        u->sense_key = KEY_NO_SENSE;
        u->sense_asc = 0;
        u->sense_ascq = 0;
    }
    size_t n = sense_data(m, key, asc, ascq, d);
    reply(m, d, smaller(n, m->sense_length), m->cdb[4]);
}

static void report_luns(struct model_msc *m) {
    uint8_t d[8 + 8 * (MODEL_MSC_LUNS + 2)] = { 0 };
    size_t n = 0;
    for (size_t i = 0; i < m->num_luns; i++) {
        uint8_t *e = d + 8 + 8 * n++;
        e[0] = m->flat_luns ? (uint8_t)(0x40 | i >> 8) : 0x00;
        e[1] = (uint8_t)i;
    }
    if (m->odd_luns) {
        // A unit behind another, then unit 0 again.
        d[8 + 8 * n + 1] = 0x01;
        d[8 + 8 * n + 2] = 0x01;
        n += 2;
    }
    put_be32(d, (uint32_t)(8 * n));
    reply(m, d, 8 + 8 * n, get_be32(m->cdb + 6));
}

static void mode_sense(struct model_msc *m, struct model_msc_lun *u) {
    uint8_t d[28] = { 0 };
    bool ten = m->cdb[0] == OP_MODE_SENSE10;
    if ((ten && m->no_mode_sense10) || (!ten && m->no_mode_sense6)) {
        fail(m, KEY_ILLEGAL_REQUEST, 0x20, 0x00);
        return;
    }
    size_t head = ten ? 8 : 4;
    size_t n = head + 20;
    uint8_t wp = u->write_protected ? 0x80 : 0x00;
    // The caching page, with the write cache on.
    d[head] = 0x08;
    d[head + 1] = 0x12;
    d[head + 2] = 0x04;
    if (ten) {
        put_be16(d, (uint16_t)(n - 2));
        d[3] = wp;
        reply(m, d, n, get_be16(m->cdb + 7));
    } else {
        d[0] = (uint8_t)(n - 1);
        d[2] = wp;
        reply(m, d, n, m->cdb[4]);
    }
}

static void start_stop(struct model_msc *m, struct model_msc_lun *u) {
    bool start = (m->cdb[4] & 0x01) != 0;
    bool load_eject = (m->cdb[4] & 0x02) != 0;
    u->starts++;
    if (start) {
        u->start_required = false;
    }
    if (load_eject && !start) {
        u->ejects++;
        if (u->removable) {
            u->present = false;
        }
    }
}

static void format_capacities(struct model_msc *m, struct model_msc_lun *u) {
    uint8_t d[12] = { 0 };
    uint64_t blocks = u->blocks > 0xffffffff ? 0xffffffff : u->blocks;
    d[3] = 8;
    put_be32(d + 4, (uint32_t)blocks);
    // Formatted media, or none.
    d[8] = u->present ? 0x02 : 0x03;
    d[9] = (uint8_t)(u->block_size >> 16);
    d[10] = (uint8_t)(u->block_size >> 8);
    d[11] = (uint8_t)u->block_size;
    reply(m, d, sizeof(d), get_be16(m->cdb + 7));
}

static uint32_t reported_block_size(const struct model_msc_lun *u) {
    if (u->reported_block_size != 0) {
        return (uint32_t)u->reported_block_size;
    }
    return (uint32_t)u->block_size;
}

static void capacity10(struct model_msc *m, struct model_msc_lun *u) {
    uint8_t d[8];
    uint64_t last = u->blocks - 1;
    if (m->capacity_off_by_one) {
        last = u->blocks;
    }
    put_be32(d, last > 0xffffffff ? 0xffffffff : (uint32_t)last);
    put_be32(d + 4, reported_block_size(u));
    reply(m, d, sizeof(d), sizeof(d));
}

static void capacity16(struct model_msc *m, struct model_msc_lun *u) {
    uint8_t d[32] = { 0 };
    put_be64(d, u->blocks - 1);
    put_be32(d + 8, reported_block_size(u));
    reply(m, d, sizeof(d), get_be32(m->cdb + 10));
}

static void read_write(struct model_msc *m, struct model_msc_lun *u) {
    const uint8_t *cdb = m->cdb;
    bool write = cdb[0] == OP_WRITE10 || cdb[0] == OP_WRITE12 || cdb[0] == OP_WRITE16;
    uint64_t lba;
    uint64_t count;
    switch (cdb[0]) {
        case OP_READ10:
        case OP_WRITE10: {
            lba = get_be32(cdb + 2);
            count = get_be16(cdb + 7);
            break;
        }
        case OP_READ12:
        case OP_WRITE12: {
            lba = get_be32(cdb + 2);
            count = get_be32(cdb + 6);
            break;
        }
        default: {
            lba = get_be64(cdb + 2);
            count = get_be32(cdb + 10);
            break;
        }
    }
    if (lba > u->blocks || count > u->blocks - lba) {
        fail(m, KEY_ILLEGAL_REQUEST, 0x21, 0x00);
        return;
    }
    if (write && u->write_protected) {
        fail(m, KEY_DATA_PROTECT, 0x27, 0x00);
        return;
    }
    if (write) {
        u->writes++;
    } else {
        u->reads++;
    }
    m->disk = true;
    m->lba = lba;
    m->dir = write ? DIR_OUT : DIR_IN;
    m->dev_len = (size_t)count * u->block_size;
    if (u->change_after != 0 && --u->change_after == 0) {
        model_msc_change(m, m->lun, !u->change_removes);
    }
}

static bool needs_medium(uint8_t op) {
    switch (op) {
        case OP_TEST_UNIT_READY:
        case OP_READ_CAPACITY10:
        case OP_SERVICE_ACTION_IN16:
        case OP_READ10:
        case OP_READ12:
        case OP_READ16:
        case OP_WRITE10:
        case OP_WRITE12:
        case OP_WRITE16:
        case OP_VERIFY10:
        case OP_SYNC_CACHE10:
        case OP_SYNC_CACHE16: {
            return true;
        }
        default: {
            return false;
        }
    }
}

static bool ready(struct model_msc *m, struct model_msc_lun *u) {
    if (!u->present || cdrom_mode(m)) {
        fail(m, KEY_NOT_READY, 0x3a, 0x00);
        return false;
    }
    if (u->not_ready != 0) {
        u->not_ready--;
        fail(m, KEY_NOT_READY, 0x04, 0x01);
        return false;
    }
    if (u->start_required) {
        fail(m, KEY_NOT_READY, 0x04, 0x02);
        return false;
    }
    return true;
}

// Runs the command block in m->cdb on unit m->lun: its outcome, and the data
// it would move.
static void execute(struct model_msc *m) {
    const uint8_t *cdb = m->cdb;
    uint8_t op = cdb[0];
    struct model_msc_fault *f;

    m->good = true;
    m->scsi_status = STATUS_GOOD;
    m->status = 0;
    m->dir = DIR_NONE;
    m->dev_len = 0;
    m->disk = false;
    m->key = KEY_NO_SENSE;
    m->asc = 0;
    m->ascq = 0;
    m->commands++;
    m->counts[op]++;
    f = active(m, MODEL_MSC_FAULT_STATUS);
    if (f != NULL) {
        m->good = false;
        m->status = 1;
        m->scsi_status = (uint8_t)f->value;
        return;
    }
    f = active(m, MODEL_MSC_FAULT_SENSE);
    if (f != NULL) {
        fail(m, (uint8_t)(f->value >> 16), (uint8_t)(f->value >> 8), (uint8_t)f->value);
        return;
    }
    struct model_msc_lun *u = unit_exists(m) ? &m->luns[m->lun] : NULL;
    switch (op) {
        case OP_INQUIRY: {
            inquiry(m, u);
            return;
        }
        case OP_REQUEST_SENSE: {
            request_sense(m, u);
            return;
        }
        case OP_REPORT_LUNS: {
            report_luns(m);
            return;
        }
        default: {
            break;
        }
    }
    if (u == NULL) {
        fail(m, KEY_ILLEGAL_REQUEST, 0x25, 0x00);
        return;
    }
    u->sense_key = KEY_NO_SENSE;
    u->sense_asc = 0;
    u->sense_ascq = 0;
    if (u->ua) {
        u->ua = false;
        fail(m, KEY_UNIT_ATTENTION, u->ua_asc, u->ua_ascq);
        return;
    }
    if (needs_medium(op) && !ready(m, u)) {
        return;
    }
    switch (op) {
        case OP_TEST_UNIT_READY:
        case OP_VERIFY10: {
            return;
        }
        case OP_MODE_SENSE6:
        case OP_MODE_SENSE10: {
            mode_sense(m, u);
            return;
        }
        case OP_START_STOP_UNIT: {
            start_stop(m, u);
            return;
        }
        case OP_PREVENT_ALLOW: {
            u->prevent = (cdb[4] & 0x01) != 0;
            return;
        }
        case OP_READ_FORMAT_CAPACITIES: {
            format_capacities(m, u);
            return;
        }
        case OP_READ_CAPACITY10: {
            capacity10(m, u);
            return;
        }
        case OP_SERVICE_ACTION_IN16: {
            if ((cdb[1] & 0x1f) == SA_READ_CAPACITY16 && !m->no_read_capacity16) {
                capacity16(m, u);
                return;
            }
            break;
        }
        case OP_SYNC_CACHE10:
        case OP_SYNC_CACHE16: {
            if (!m->no_sync_cache) {
                u->flushes++;
                return;
            }
            break;
        }
        case OP_READ10:
        case OP_READ12:
        case OP_READ16:
        case OP_WRITE10:
        case OP_WRITE12:
        case OP_WRITE16: {
            read_write(m, u);
            return;
        }
        default: {
            break;
        }
    }
    fail(m, KEY_ILLEGAL_REQUEST, 0x20, 0x00);
}

// Data stages

// Takes the command just executed into its data stage.
static void prepare(struct model_msc *m) {
    struct model_msc_fault *f = active(m, MODEL_MSC_FAULT_DATA_SHORT);
    if (f != NULL && m->dev_len > f->bytes) {
        m->dev_len = f->bytes;
    }
    m->dev_pos = 0;
    m->moved = 0;
    m->host_pos = 0;
    m->mismatch = false;
}

static void disk_read(struct model_msc *m, uint8_t *out, size_t n) {
    if (n == 0) {
        return;
    }
    struct model_msc_lun *u = &m->luns[m->lun];
    size_t bs = u->block_size;
    uint64_t lba = m->lba + m->dev_pos / bs;
    size_t off = m->dev_pos % bs;
    while (n != 0) {
        size_t k = smaller(n, bs - off);
        if (lba < u->store_blocks) {
            memcpy(out, u->store + (size_t)lba * bs + off, k);
        } else {
            for (size_t i = 0; i < k; i++) {
                out[i] = model_msc_pattern(m->lun, lba, off + i);
            }
        }
        out += k;
        n -= k;
        lba++;
        off = 0;
    }
}

static void disk_write(struct model_msc *m, const uint8_t *in, size_t n) {
    if (n == 0) {
        return;
    }
    struct model_msc_lun *u = &m->luns[m->lun];
    size_t bs = u->block_size;
    uint64_t lba = m->lba + m->dev_pos / bs;
    size_t off = m->dev_pos % bs;
    while (n != 0) {
        size_t k = smaller(n, bs - off);
        if (lba < u->store_blocks) {
            memcpy(u->store + (size_t)lba * bs + off, in, k);
        }
        in += k;
        n -= k;
        lba++;
        off = 0;
    }
}

// How much a data stage fault lets through of `n` bytes, and the status it
// ends with.
static size_t data_fault(struct model_msc *m, size_t n, int *st) {
    struct model_msc_fault *stall = active(m, MODEL_MSC_FAULT_DATA_STALL);
    struct model_msc_fault *f = stall != NULL ? stall : active(m, MODEL_MSC_FAULT_DATA_IO);
    *st = TENDRIL_OK;
    if (f == NULL) {
        return n;
    }
    *st = stall != NULL ? TENDRIL_ERR_STALL : TENDRIL_ERR_IO;
    return smaller(n, f->bytes > m->dev_pos ? f->bytes - m->dev_pos : 0);
}

// An IN transfer of the data stage. Bulk-Only's ends once the host has had all
// it asked for in its CBW; the others' with the transfer.
static int data_in(struct model_msc *m, uint8_t *data, size_t length, size_t *actual, bool bbb) {
    int st;
    if (active(m, MODEL_MSC_FAULT_DATA_PENDING) != NULL) {
        m->hung = true;
        return MODEL_PENDING;
    }
    size_t left = m->dir == DIR_IN && !m->mismatch ? m->dev_len - m->dev_pos : 0;
    size_t n = data_fault(m, smaller(length, left), &st);
    if (m->disk) {
        disk_read(m, data, n);
    } else {
        memcpy(data, m->buf + m->dev_pos, n);
    }
    m->dev_pos += n;
    m->moved += n;
    m->host_pos += n;
    *actual = n;
    if (st != TENDRIL_OK) {
        late_fail(m);
        m->phase = PHASE_STATUS;
        return st;
    }
    if (n < length) {
        // Bulk-Only 1.0, 6.7.2 and 6.7.3: a short packet, or a STALL.
        m->phase = PHASE_STATUS;
        return n == 0 || m->stall_short ? TENDRIL_ERR_STALL : TENDRIL_OK;
    }
    if (!bbb || m->host_pos >= m->host_len) {
        m->phase = PHASE_STATUS;
    }
    return TENDRIL_OK;
}

static int data_out(
    struct model_msc *m,
    const uint8_t *data,
    size_t length,
    size_t *actual,
    bool bbb
) {
    int st;
    if (active(m, MODEL_MSC_FAULT_DATA_PENDING) != NULL) {
        m->hung = true;
        return MODEL_PENDING;
    }
    bool wanted = m->dir == DIR_OUT && !m->mismatch && m->dev_len != 0;
    if (m->mismatch || (!wanted && !m->take_unwanted)) {
        // Bulk-Only 1.0, 6.7.9 and 6.7.10.
        m->phase = PHASE_STATUS;
        return TENDRIL_ERR_STALL;
    }
    size_t n = wanted ? smaller(length, m->dev_len - m->dev_pos) : 0;
    size_t kept = data_fault(m, n, &st);
    size_t taken = st == TENDRIL_OK ? length : kept;
    if (m->disk) {
        disk_write(m, data, kept);
    }
    m->dev_pos += kept;
    m->moved += kept;
    m->host_pos += taken;
    *actual = taken;
    if (st != TENDRIL_OK) {
        late_fail(m);
        m->phase = PHASE_STATUS;
        return st;
    }
    if (!bbb || m->host_pos >= m->host_len) {
        m->phase = PHASE_STATUS;
    }
    return TENDRIL_OK;
}

static void transport_reset(struct model_msc *m) {
    m->phase = PHASE_IDLE;
    m->hung = false;
    m->needs_reset = false;
    m->iu_count = 0;
    m->strays = 0;
    m->uas_command_hold = false;
}

// The Bulk-Only Mass Storage Reset, or CBI's command block reset.
static int reset_request(struct model_msc *m) {
    if (m->held_request == REQ_RESET) {
        return MODEL_PENDING;
    }
    if (request_fault(m, MODEL_MSC_FAULT_RESET_PENDING) != NULL) {
        m->held_request = REQ_RESET;
        return MODEL_PENDING;
    }
    if (request_fault(m, MODEL_MSC_FAULT_RESET_STALL) != NULL) {
        return TENDRIL_ERR_STALL;
    }
    m->resets++;
    transport_reset(m);
    return TENDRIL_OK;
}

// Bulk-Only

static int bbb_command(struct model_msc *m, const uint8_t *data, size_t length) {
    bool valid = length == CBW_SIZE && get_le32(data) == CBW_SIGNATURE && data[14] >= 1
              && data[14] <= 16;
    if (valid) {
        begin(m, data[15]);
        valid = active(m, MODEL_MSC_FAULT_INVALID) == NULL;
    }
    // Bulk-Only 1.0, 6.6.1: both pipes stall until reset recovery.
    if (!valid) {
        m->invalid_cbws++;
        m->needs_reset = true;
        return TENDRIL_OK;
    }
    if (active(m, MODEL_MSC_FAULT_COMMAND_STALL) != NULL) {
        m->needs_reset = true;
        return TENDRIL_ERR_STALL;
    }
    if (active(m, MODEL_MSC_FAULT_COMMAND_PENDING) != NULL) {
        m->hung = true;
        return MODEL_PENDING;
    }
    if (active(m, MODEL_MSC_FAULT_COMMAND_IO) != NULL) {
        return TENDRIL_ERR_IO;
    }
    m->tag = get_le32(data + 4);
    m->host_len = get_le32(data + 8);
    m->host_in = (data[12] & 0x80) != 0;
    m->lun = data[13] & 0x0f;
    memset(m->cdb, 0, sizeof(m->cdb));
    memcpy(m->cdb, data + 15, data[14]);
    execute(m);
    prepare(m);
    // Bulk-Only 1.0, 6.7: the thirteen cases.
    if (m->host_len == 0) {
        if (m->dev_len != 0) {
            m->status = 2;
        }
        m->phase = PHASE_STATUS;
        return TENDRIL_OK;
    }
    if (m->dev_len != 0 && (m->dir == DIR_IN) != m->host_in) {
        m->status = 2;
        m->mismatch = true;
    } else if (m->dev_len > m->host_len) {
        m->status = 2;
        m->dev_len = m->host_len;
    }
    m->phase = PHASE_DATA;
    return TENDRIL_OK;
}

static int bbb_status(struct model_msc *m, uint8_t *data, size_t length, size_t *actual) {
    uint8_t csw[CSW_SIZE];
    struct model_msc_fault *f;
    if (active(m, MODEL_MSC_FAULT_STATUS_PENDING) != NULL) {
        m->hung = true;
        return MODEL_PENDING;
    }
    if (status_stalls(m)) {
        return TENDRIL_ERR_STALL;
    }
    if (active(m, MODEL_MSC_FAULT_STATUS_IO) != NULL) {
        m->phase = PHASE_IDLE;
        return TENDRIL_ERR_IO;
    }
    f = active(m, MODEL_MSC_FAULT_CSW_SIGNATURE);
    put_le32(csw, f != NULL ? f->value : CSW_SIGNATURE);
    f = active(m, MODEL_MSC_FAULT_CSW_TAG);
    put_le32(csw + 4, f != NULL ? ~m->tag : m->tag);
    f = active(m, MODEL_MSC_FAULT_CSW_RESIDUE);
    put_le32(csw + 8, f != NULL ? f->value : (uint32_t)(m->host_len - m->moved));
    f = active(m, MODEL_MSC_FAULT_CSW_STATUS);
    csw[12] = f != NULL ? (uint8_t)f->value : m->status;
    f = active(m, MODEL_MSC_FAULT_STATUS_SHORT);
    *actual = give(data, length, csw, f != NULL ? smaller(f->bytes, sizeof(csw)) : sizeof(csw));
    m->phase = PHASE_IDLE;
    return TENDRIL_OK;
}

static int bbb_transfer(
    struct model_msc *m,
    uint8_t address,
    uint8_t *data,
    size_t length,
    size_t *actual
) {
    if (m->needs_reset) {
        return TENDRIL_ERR_STALL;
    }
    if (m->hung) {
        return MODEL_PENDING;
    }
    if (address == EP_BULK_OUT) {
        if (m->phase == PHASE_IDLE) {
            int st = bbb_command(m, data, length);
            if (st == TENDRIL_OK) {
                *actual = length;
            }
            return st;
        }
        if (m->phase == PHASE_DATA && !m->host_in) {
            return data_out(m, data, length, actual, true);
        }
        return TENDRIL_ERR_STALL;
    }
    if (m->phase == PHASE_DATA && m->host_in) {
        return data_in(m, data, length, actual, true);
    }
    if (m->phase == PHASE_STATUS) {
        return bbb_status(m, data, length, actual);
    }
    return MODEL_PENDING;
}

// CBI and CB

static int cbi_command(struct model_msc *m, const uint8_t *data, size_t length, size_t *actual) {
    if (length >= 2 && data[0] == 0x1d && data[1] == 0x04) {
        int st = reset_request(m);
        if (st == TENDRIL_OK) {
            *actual = length;
        }
        return st;
    }
    if (m->hung) {
        return MODEL_PENDING;
    }
    if (length == 0) {
        return TENDRIL_ERR_STALL;
    }
    begin(m, data[0]);
    if (active(m, MODEL_MSC_FAULT_COMMAND_STALL) != NULL) {
        m->phase = PHASE_IDLE;
        return TENDRIL_ERR_STALL;
    }
    if (active(m, MODEL_MSC_FAULT_COMMAND_PENDING) != NULL) {
        m->hung = true;
        return MODEL_PENDING;
    }
    if (active(m, MODEL_MSC_FAULT_COMMAND_IO) != NULL) {
        return TENDRIL_ERR_IO;
    }
    memset(m->cdb, 0, sizeof(m->cdb));
    memcpy(m->cdb, data, smaller(length, sizeof(m->cdb)));
    m->lun = m->subclass == SUBCLASS_UFI ? (size_t)(m->cdb[1] >> 5) : 0;
    execute(m);
    prepare(m);
    *actual = length;
    // CBI 1.1, 2.3.2.1.
    if (!m->good && m->adsc_stall) {
        m->phase = PHASE_IDLE;
        return TENDRIL_ERR_STALL;
    }
    m->phase = PHASE_DATA;
    return TENDRIL_OK;
}

static int cbi_interrupt(struct model_msc *m, uint8_t *data, size_t length, size_t *actual) {
    uint8_t b[2];
    struct model_msc_fault *f;
    if (active(m, MODEL_MSC_FAULT_STATUS_PENDING) != NULL) {
        m->hung = true;
        return MODEL_PENDING;
    }
    if (status_stalls(m)) {
        return TENDRIL_ERR_STALL;
    }
    if (active(m, MODEL_MSC_FAULT_STATUS_IO) != NULL) {
        m->phase = PHASE_IDLE;
        return TENDRIL_ERR_IO;
    }
    // CBI 1.1, 3.4.3.1: UFI reports ASC and ASCQ, the others a status.
    if (m->subclass == SUBCLASS_UFI) {
        b[0] = m->good ? 0x00 : m->asc;
        b[1] = m->good ? 0x00 : m->ascq;
    } else {
        b[0] = 0x00;
        b[1] = m->status;
    }
    f = active(m, MODEL_MSC_FAULT_CSW_STATUS);
    if (f != NULL) {
        b[1] = (uint8_t)f->value;
    }
    f = active(m, MODEL_MSC_FAULT_INTR_TYPE);
    if (f != NULL) {
        b[0] = (uint8_t)f->value;
    }
    f = active(m, MODEL_MSC_FAULT_STATUS_SHORT);
    *actual = give(data, length, b, f != NULL ? smaller(f->bytes, sizeof(b)) : sizeof(b));
    m->phase = PHASE_IDLE;
    return TENDRIL_OK;
}

static int cbi_transfer(
    struct model_msc *m,
    uint8_t address,
    uint8_t *data,
    size_t length,
    size_t *actual
) {
    if (m->hung) {
        return MODEL_PENDING;
    }
    if (address == EP_INTR_IN) {
        if (m->wire != MODEL_MSC_CBI || m->phase == PHASE_IDLE) {
            return MODEL_PENDING;
        }
        return cbi_interrupt(m, data, length, actual);
    }
    if (m->phase != PHASE_DATA) {
        return TENDRIL_ERR_STALL;
    }
    if (address == EP_BULK_IN) {
        return data_in(m, data, length, actual, false);
    }
    return data_out(m, data, length, actual, false);
}

// UAS

static void queue_iu(struct model_msc *m, const uint8_t *iu, size_t size, bool final) {
    if (m->iu_count == MODEL_MSC_IUS) {
        return;
    }
    size_t i = (m->iu_head + m->iu_count) % MODEL_MSC_IUS;
    memcpy(m->ius[i], iu, size);
    m->iu_sizes[i] = size;
    m->iu_final[i] = final;
    m->iu_count++;
}

static void uas_response(struct model_msc *m, uint16_t tag, uint8_t code, bool final) {
    uint8_t iu[8] = { IU_RESPONSE };
    put_be16(iu + 2, tag);
    iu[7] = code;
    queue_iu(m, iu, sizeof(iu), final);
}

// The sense IU ending the command.
static void uas_finish(struct model_msc *m) {
    uint8_t iu[16 + 18] = { IU_SENSE };
    size_t n = 16;
    put_be16(iu + 2, (uint16_t)m->tag);
    iu[6] = m->scsi_status;
    if (m->scsi_status == STATUS_CHECK) {
        size_t len = sense_data(m, m->key, m->asc, m->ascq, iu + 16);
        put_be16(iu + 14, (uint16_t)len);
        n += len;
        if (unit_exists(m)) {
            m->luns[m->lun].sense_key = KEY_NO_SENSE;
        }
    }
    queue_iu(m, iu, n, true);
    m->phase = PHASE_STATUS;
}

// Drops the IUs of tag `tag`, or every one for 0.
static void drop_ius(struct model_msc *m, uint16_t tag) {
    size_t kept = 0;
    for (size_t k = 0; k < m->iu_count; k++) {
        size_t i = (m->iu_head + k) % MODEL_MSC_IUS;
        if (tag != 0 && get_be16(m->ius[i] + 2) != tag) {
            size_t j = (m->iu_head + kept++) % MODEL_MSC_IUS;
            memmove(m->ius[j], m->ius[i], MODEL_MSC_IU);
            m->iu_sizes[j] = m->iu_sizes[i];
            m->iu_final[j] = m->iu_final[i];
        }
    }
    m->iu_count = kept;
}

static int uas_task(struct model_msc *m, const uint8_t *iu, size_t length, size_t *actual) {
    uint16_t tag = get_be16(iu + 2);
    uint16_t target = get_be16(iu + 6);
    bool aborting = iu[4] == TM_ABORT_TASK;
    *actual = length;
    m->tm_requests++;
    m->tm_function = iu[4];
    if (request_fault(m, MODEL_MSC_FAULT_TM_STALL) != NULL) {
        return TENDRIL_ERR_STALL;
    }
    // Whatever the function, the command's faults are over.
    m->active = 0;
    m->hung = false;
    m->strays = 0;
    m->uas_command_hold = false;
    if (request_fault(m, MODEL_MSC_FAULT_TM_STRAY) == NULL) {
        drop_ius(m, aborting ? target : 0);
    }
    if (!aborting || target == m->tag) {
        m->phase = PHASE_IDLE;
    }
    if (!aborting && m->ua_on_reset) {
        size_t lun = iu[8] == 0 ? iu[9] : MODEL_MSC_LUNS;
        if (lun < m->num_luns) {
            model_msc_unit_attention(m, lun, 0x29, 0x03);
        }
    }
    if (request_fault(m, MODEL_MSC_FAULT_TM_PENDING) != NULL) {
        m->hung = true;
        return TENDRIL_OK;
    }
    struct model_msc_fault *f = request_fault(m, MODEL_MSC_FAULT_TM_FAIL);
    uas_response(m, tag, f != NULL ? (uint8_t)f->value : RC_COMPLETE, false);
    return TENDRIL_OK;
}

static int uas_command(struct model_msc *m, const uint8_t *iu, size_t length, size_t *actual) {
    if (length < 16) {
        return TENDRIL_ERR_STALL;
    }
    uint16_t tag = get_be16(iu + 2);
    if (iu[0] == IU_TASK_MGMT) {
        return uas_task(m, iu, length, actual);
    }
    if (m->uas_command_hold && iu[0] == IU_COMMAND && tag == m->uas_hold_tag) {
        return MODEL_PENDING;
    }
    m->uas_command_hold = false;
    m->hung = false;
    if (iu[0] != IU_COMMAND || length < 32) {
        *actual = length;
        uas_response(m, tag, RC_INVALID_IU, false);
        return TENDRIL_OK;
    }
    begin(m, iu[16]);
    if (active(m, MODEL_MSC_FAULT_COMMAND_STALL) != NULL) {
        return TENDRIL_ERR_STALL;
    }
    if (active(m, MODEL_MSC_FAULT_COMMAND_IO) != NULL) {
        return TENDRIL_ERR_IO;
    }
    if (active(m, MODEL_MSC_FAULT_COMMAND_PENDING) != NULL) {
        m->uas_command_hold = true;
        m->uas_hold_tag = tag;
        return MODEL_PENDING;
    }
    *actual = length;
    m->tag = tag;
    // Single level LUNs, by the peripheral device or flat space method.
    if (iu[8] == 0) {
        m->lun = iu[9];
    } else if (iu[8] >> 6 == 1) {
        m->lun = (size_t)(iu[8] & 0x3f) << 8 | iu[9];
    } else {
        m->lun = MODEL_MSC_LUNS;
    }
    memcpy(m->cdb, iu + 16, sizeof(m->cdb));
    struct model_msc_fault *f = active(m, MODEL_MSC_FAULT_RESPONSE);
    if (f != NULL) {
        m->phase = PHASE_IDLE;
        uas_response(m, tag, (uint8_t)f->value, true);
        return TENDRIL_OK;
    }
    f = active(m, MODEL_MSC_FAULT_STRAY);
    if (f != NULL) {
        m->strays = f->value != 0 ? f->value : 1;
    }
    execute(m);
    prepare(m);
    m->host_len = SIZE_MAX;
    if (m->good && m->dev_len != 0) {
        bool in = m->dir == DIR_IN;
        f = active(m, MODEL_MSC_FAULT_READY_WRONG);
        if (f != NULL && f->value == 0) {
            in = !in;
        }
        uint8_t ready_iu[4] = { in ? IU_READ_READY : IU_WRITE_READY };
        put_be16(ready_iu + 2, tag);
        queue_iu(m, ready_iu, sizeof(ready_iu), false);
        if (f != NULL && f->value == 1) {
            queue_iu(m, ready_iu, sizeof(ready_iu), false);
        }
        m->phase = PHASE_DATA;
        if (active(m, MODEL_MSC_FAULT_DATA_ABORT) != NULL) {
            late_fail(m);
            uas_finish(m);
        }
        return TENDRIL_OK;
    }
    uas_finish(m);
    return TENDRIL_OK;
}

static int uas_status(struct model_msc *m, uint8_t *data, size_t length, size_t *actual) {
    if (m->hung) {
        return MODEL_PENDING;
    }
    if (m->strays != 0) {
        uint8_t stray[16] = { IU_SENSE };
        put_be16(stray + 2, (uint16_t)(m->tag ^ 0x8000));
        m->strays--;
        *actual = give(data, length, stray, sizeof(stray));
        return TENDRIL_OK;
    }
    if (m->iu_count == 0) {
        return MODEL_PENDING;
    }
    size_t i = m->iu_head;
    size_t n = m->iu_sizes[i];
    if (m->iu_final[i]) {
        if (active(m, MODEL_MSC_FAULT_STATUS_PENDING) != NULL) {
            m->hung = true;
            return MODEL_PENDING;
        }
        if (status_stalls(m)) {
            return TENDRIL_ERR_STALL;
        }
        if (active(m, MODEL_MSC_FAULT_STATUS_IO) != NULL) {
            return TENDRIL_ERR_IO;
        }
        struct model_msc_fault *f = active(m, MODEL_MSC_FAULT_STATUS_SHORT);
        if (f != NULL) {
            n = smaller(n, f->bytes);
        }
    }
    *actual = give(data, length, m->ius[i], n);
    m->iu_head = (i + 1) % MODEL_MSC_IUS;
    m->iu_count--;
    return TENDRIL_OK;
}

static int uas_transfer(
    struct model_msc *m,
    uint8_t address,
    uint8_t *data,
    size_t length,
    size_t *actual
) {
    int st;
    switch (address) {
        case EP_UAS_COMMAND: {
            return uas_command(m, data, length, actual);
        }
        case EP_UAS_STATUS: {
            return uas_status(m, data, length, actual);
        }
        case EP_UAS_DATA_IN: {
            if (m->hung || m->phase != PHASE_DATA) {
                return MODEL_PENDING;
            }
            st = data_in(m, data, length, actual, false);
            break;
        }
        default: {
            if (m->hung || m->phase != PHASE_DATA) {
                return MODEL_PENDING;
            }
            st = data_out(m, data, length, actual, false);
            break;
        }
    }
    if (st != MODEL_PENDING && m->phase != PHASE_DATA) {
        uas_finish(m);
    }
    return st;
}

// Operations

static int get_max_lun(struct model_msc *m, uint8_t *data, size_t length, size_t *actual) {
    if (m->held_request == REQ_GET_MAX_LUN) {
        return MODEL_PENDING;
    }
    m->max_lun_requests++;
    if (request_fault(m, MODEL_MSC_FAULT_MAX_LUN_PENDING) != NULL) {
        m->held_request = REQ_GET_MAX_LUN;
        return MODEL_PENDING;
    }
    if (request_fault(m, MODEL_MSC_FAULT_MAX_LUN_STALL) != NULL) {
        return TENDRIL_ERR_STALL;
    }
    if (request_fault(m, MODEL_MSC_FAULT_MAX_LUN_EMPTY) != NULL) {
        return TENDRIL_OK;
    }
    uint8_t max = (uint8_t)(m->num_luns - 1);
    if (m->max_lun >= 0) {
        max = (uint8_t)m->max_lun;
    }
    if (cdrom_mode(m)) {
        max = 0;
    }
    *actual = give(data, length, &max, 1);
    return TENDRIL_OK;
}

static int msc_control(
    struct model_device *model,
    const struct model_setup *setup,
    uint8_t *data,
    size_t length,
    size_t *actual
) {
    struct model_msc *m = model->ctx;
    uint8_t type = setup->request_type;
    bool in = (type & TENDRIL_DIR_IN) != 0;
    if (type == (TENDRIL_DIR_IN | TENDRIL_TYPE_VENDOR | TENDRIL_RECIP_DEVICE)
     && setup->request == REQ_SHUTTLE) {
        static const uint8_t answer[] = { 0x01, 0x00 };
        m->shuttle_requests++;
        if (request_fault(m, MODEL_MSC_FAULT_SHUTTLE_STALL) != NULL) {
            return TENDRIL_ERR_STALL;
        }
        *actual = give(data, length, answer, sizeof(answer));
        return TENDRIL_OK;
    }
    if ((type & TENDRIL_TYPE_MASK) != TENDRIL_TYPE_CLASS
     || (type & TENDRIL_RECIP_MASK) != TENDRIL_RECIP_INTERFACE
     || setup->index != 0) {
        return TENDRIL_ERR_STALL;
    }
    bool bbb = m->wire == MODEL_MSC_BBB || m->wire == MODEL_MSC_UAS;
    switch (setup->request) {
        case REQ_GET_MAX_LUN: {
            if (in && bbb) {
                return get_max_lun(m, data, length, actual);
            }
            break;
        }
        case REQ_RESET: {
            if (!in && bbb) {
                return reset_request(m);
            }
            break;
        }
        case REQ_ADSC: {
            if (!in && !bbb) {
                return cbi_command(m, data, length, actual);
            }
            break;
        }
        default: {
            break;
        }
    }
    return TENDRIL_ERR_STALL;
}

static int msc_transfer(
    struct model_device *model,
    uint8_t address,
    uint16_t stream,
    uint8_t *data,
    size_t length,
    size_t *actual
) {
    struct model_msc *m = model->ctx;
    (void)stream;
    switch (address) {
        case EP_UAS_COMMAND:
        case EP_UAS_STATUS:
        case EP_UAS_DATA_IN:
        case EP_UAS_DATA_OUT: {
            return uas_transfer(m, address, data, length, actual);
        }
        default: {
            break;
        }
    }
    if (m->wire == MODEL_MSC_BBB || m->wire == MODEL_MSC_UAS) {
        return bbb_transfer(m, address, data, length, actual);
    }
    return cbi_transfer(m, address, data, length, actual);
}

static void msc_reset(struct model_device *model) {
    struct model_msc *m = model->ctx;
    transport_reset(m);
    m->held_request = 0;
    m->port_resets++;
    if (m->ua_on_reset) {
        for (size_t i = 0; i < m->num_luns; i++) {
            model_msc_unit_attention(m, i, 0x29, 0x00);
        }
    }
}

static const struct model_ops msc_ops = { msc_control, msc_transfer, msc_reset };

// Descriptors

static size_t put_interface(
    uint8_t *p,
    uint8_t alt,
    uint8_t num_endpoints,
    uint8_t subclass,
    uint8_t protocol
) {
    const uint8_t d[] = {
        9, TENDRIL_DT_INTERFACE, 0, alt, num_endpoints, TENDRIL_CLASS_MASS_STORAGE, subclass,
        protocol, 0
    };
    memcpy(p, d, sizeof(d));
    return sizeof(d);
}

static size_t put_endpoint(
    uint8_t *p,
    uint8_t address,
    uint8_t type,
    size_t max_packet,
    uint8_t interval
) {
    const uint8_t d[] = {
        7, TENDRIL_DT_ENDPOINT, address, type, (uint8_t)max_packet, (uint8_t)(max_packet >> 8),
        interval
    };
    memcpy(p, d, sizeof(d));
    return sizeof(d);
}

static size_t put_pipe(uint8_t *p, uint8_t id) {
    const uint8_t d[] = { 4, DT_PIPE_USAGE, id, 0 };
    memcpy(p, d, sizeof(d));
    return sizeof(d);
}

static void build_config(struct model_msc *m, uint8_t *c, uint8_t value) {
    bool high = m->device.speed == TENDRIL_SPEED_HIGH;
    size_t mps = high ? 512 : 64;
    size_t n = 9;
    uint8_t alt = 0;
    memset(c, 0, MODEL_MSC_CONFIG);
    if ((m->layout & MODEL_MSC_ALT_FIRST) != 0) {
        n += put_interface(c + n, alt++, 0, m->subclass, m->alt0_protocol);
    }
    if (m->wire != MODEL_MSC_UAS || (m->layout & MODEL_MSC_UAS_ONLY) == 0) {
        bool intr = m->wire == MODEL_MSC_CBI;
        bool out = (m->layout & MODEL_MSC_NO_BULK_OUT) == 0;
        uint8_t num_endpoints = (uint8_t)(1 + (out ? 1 : 0) + (intr ? 1 : 0));
        n += put_interface(c + n, alt++, num_endpoints, m->subclass, m->protocol);
        n += put_endpoint(c + n, EP_BULK_IN, TENDRIL_ENDPOINT_XFER_BULK, mps, 0);
        if (out) {
            n += put_endpoint(c + n, EP_BULK_OUT, TENDRIL_ENDPOINT_XFER_BULK, mps, 0);
        }
        if (intr) {
            n += put_endpoint(c + n, EP_INTR_IN, TENDRIL_ENDPOINT_XFER_INT, 2, high ? 4 : 1);
        }
    }
    if (m->wire == MODEL_MSC_UAS) {
        bool broken = (m->layout & MODEL_MSC_UAS_BROKEN) != 0;
        bool extra = (m->layout & MODEL_MSC_UAS_EXTRA) != 0;
        uint8_t command = broken ? EP_UAS_COMMAND_BROKEN : EP_UAS_COMMAND;
        n += put_interface(c + n, alt++, extra ? 7 : 4, SUBCLASS_SCSI, PROTO_UAS);
        if (extra) {
            n += put_endpoint(c + n, EP_UAS_EXTRA_INTR, TENDRIL_ENDPOINT_XFER_INT, 8, 4);
        }
        n += put_endpoint(c + n, command, TENDRIL_ENDPOINT_XFER_BULK, mps, 0);
        n += put_pipe(c + n, 1);
        if (extra) {
            n += put_endpoint(c + n, EP_UAS_EXTRA_IN, TENDRIL_ENDPOINT_XFER_BULK, mps, 0);
        }
        n += put_endpoint(c + n, EP_UAS_STATUS, TENDRIL_ENDPOINT_XFER_BULK, mps, 0);
        n += put_pipe(c + n, 2);
        n += put_endpoint(c + n, EP_UAS_DATA_IN, TENDRIL_ENDPOINT_XFER_BULK, mps, 0);
        n += put_pipe(c + n, 3);
        n += put_endpoint(c + n, EP_UAS_DATA_OUT, TENDRIL_ENDPOINT_XFER_BULK, mps, 0);
        n += put_pipe(c + n, 4);
        if (extra) {
            n += put_endpoint(c + n, EP_UAS_EXTRA_OUT, TENDRIL_ENDPOINT_XFER_BULK, mps, 0);
        }
    }
    c[0] = 9;
    c[1] = TENDRIL_DT_CONFIGURATION;
    c[2] = (uint8_t)n;
    c[3] = (uint8_t)(n >> 8);
    c[4] = 1;
    c[5] = value;
    c[7] = 0x80;
    c[8] = 50;
}

static void build(struct model_msc *m) {
    build_config(m, m->config, 1);
    m->configs[0] = m->config;
    m->device.num_configs = 1;
    if ((m->layout & MODEL_MSC_AUTO_CDROM) != 0) {
        build_config(m, m->config2, 2);
        m->configs[1] = m->config2;
        m->device.num_configs = 2;
    }
    m->device_desc[17] = (uint8_t)m->device.num_configs;
}

void model_msc_init(struct model_msc *msc, int wire, int speed) {
    static const uint8_t device_desc[] = {
        18, TENDRIL_DT_DEVICE, 0x00, 0x02, 0, 0, 0, 64,
        0x34, 0x12, 0x01, 0x03, 0x00, 0x01, 1, 2, 3, 1
    };
    memset(msc, 0, sizeof(struct model_msc));
    memcpy(msc->device_desc, device_desc, sizeof(device_desc));
    msc->wire = wire;
    msc->subclass = SUBCLASS_SCSI;
    switch (wire) {
        case MODEL_MSC_CBI: {
            msc->protocol = PROTO_CBI;
            break;
        }
        case MODEL_MSC_CB: {
            msc->protocol = PROTO_CB;
            break;
        }
        default: {
            msc->protocol = PROTO_BBB;
            break;
        }
    }
    msc->alt0_protocol = 0xff;
    msc->max_lun = -1;
    msc->inquiry_length = 36;
    msc->sense_length = 18;
    msc->device.ops = &msc_ops;
    msc->device.ctx = msc;
    msc->device.speed = speed;
    msc->device.device = msc->device_desc;
    msc->device.configs = msc->configs;
    msc->device.strings = strings;
    msc->device.num_strings = sizeof(strings) / sizeof(char *);
    build(msc);
    model_msc_lun(msc, 0, 0x00, 512, 2048);
}

void model_msc_free(struct model_msc *msc) {
    for (size_t i = 0; i < MODEL_MSC_LUNS; i++) {
        free(msc->luns[i].store);
        msc->luns[i].store = NULL;
        msc->luns[i].store_blocks = 0;
    }
}

void model_msc_set_ids(struct model_msc *msc, uint16_t vendor, uint16_t product, uint16_t bcd) {
    msc->device_desc[8] = (uint8_t)vendor;
    msc->device_desc[9] = (uint8_t)(vendor >> 8);
    msc->device_desc[10] = (uint8_t)product;
    msc->device_desc[11] = (uint8_t)(product >> 8);
    msc->device_desc[12] = (uint8_t)bcd;
    msc->device_desc[13] = (uint8_t)(bcd >> 8);
}

void model_msc_set_interface(struct model_msc *msc, uint8_t subclass, uint8_t protocol) {
    msc->subclass = subclass;
    msc->protocol = protocol;
    build(msc);
}

void model_msc_layout(struct model_msc *msc, uint32_t layout) {
    msc->layout = layout;
    build(msc);
}

void model_msc_lun(
    struct model_msc *msc,
    size_t lun,
    uint8_t type,
    size_t block_size,
    uint64_t blocks
) {
    struct model_msc_lun *u = &msc->luns[lun];
    free(u->store);
    memset(u, 0, sizeof(struct model_msc_lun));
    u->type = type;
    u->present = true;
    u->block_size = block_size;
    u->blocks = blocks;
    memcpy(u->vendor, "Tendril", 8);
    memcpy(u->product, "RAM disk", 9);
    memcpy(u->revision, "1.00", 5);
    if (block_size != 0) {
        uint64_t room = MODEL_MSC_STORE / block_size;
        u->store_blocks = (size_t)(blocks < room ? blocks : room);
    }
    if (u->store_blocks != 0) {
        u->store = malloc(u->store_blocks * block_size);
        if (u->store == NULL) {
            fprintf(stderr, "model_msc: out of host memory\n");
            abort();
        }
        for (size_t b = 0; b < u->store_blocks; b++) {
            for (size_t i = 0; i < block_size; i++) {
                u->store[b * block_size + i] = model_msc_pattern(lun, b, i);
            }
        }
    }
    if (lun >= msc->num_luns) {
        msc->num_luns = lun + 1;
    }
}

struct model_msc_fault *model_msc_fault(struct model_msc *msc, int kind, int opcode) {
    if (msc->num_faults == MODEL_MSC_FAULTS) {
        fprintf(stderr, "model_msc: too many faults\n");
        abort();
    }
    struct model_msc_fault *f = &msc->faults[msc->num_faults++];
    memset(f, 0, sizeof(struct model_msc_fault));
    f->kind = kind;
    f->opcode = opcode;
    f->count = 1;
    return f;
}

void model_msc_unit_attention(struct model_msc *msc, size_t lun, uint8_t asc, uint8_t ascq) {
    struct model_msc_lun *u = &msc->luns[lun];
    u->ua = true;
    u->ua_asc = asc;
    u->ua_ascq = ascq;
}

void model_msc_change(struct model_msc *msc, size_t lun, bool present) {
    msc->luns[lun].present = present;
    model_msc_unit_attention(msc, lun, 0x28, 0x00);
}

uint8_t model_msc_pattern(size_t lun, uint64_t lba, size_t offset) {
    uint64_t mix = lba ^ (lba >> 8) ^ (lba >> 16) ^ (lba >> 32);
    return (uint8_t)(mix * 31 + offset * 7 + (offset >> 8) * 3 + lun * 101);
}

uint8_t model_msc_byte(struct model_msc *msc, size_t lun, uint64_t lba, size_t offset) {
    struct model_msc_lun *u = &msc->luns[lun];
    if (lba < u->store_blocks) {
        return u->store[(size_t)lba * u->block_size + offset];
    }
    return model_msc_pattern(lun, lba, offset);
}
