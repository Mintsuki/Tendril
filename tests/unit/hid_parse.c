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

// The HID report descriptor parser, and the functions that read and write
// fields through what it gives.

#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <tendril/hid.h>
#include <tendril/tendril.h>
#include <host/check.h>
#include <host/glue.h>

// Report descriptor items (HID 1.11 6.2.2), of 1 byte of data where their
// names give no other size: a 2-byte item takes its data as its low and high
// bytes, and a 4-byte usage an ID and a page of a byte each.
#define USAGE_PAGE(page) 0x05, (page)
#define USAGE(id) 0x09, (id)
#define USAGE32(page, id) 0x0b, (id), 0, (page), 0
#define USAGE_MIN(id) 0x19, (id)
#define USAGE_MIN16(low, high) 0x1a, (low), (high)
#define USAGE_MIN32(page, id) 0x1b, (id), 0, (page), 0
#define USAGE_MAX(id) 0x29, (id)
#define USAGE_MAX16(low, high) 0x2a, (low), (high)
#define LOGICAL_MIN(n) 0x15, (n)
#define LOGICAL_MAX(n) 0x25, (n)
#define PHYSICAL_MIN(n) 0x35, (n)
#define PHYSICAL_MAX(n) 0x45, (n)
#define UNIT_EXPONENT(n) 0x55, (n)
#define UNIT(n) 0x65, (n)
#define REPORT_SIZE(n) 0x75, (n)
#define REPORT_ID(n) 0x85, (n)
#define REPORT_COUNT(n) 0x95, (n)
#define REPORT_COUNT16(low, high) 0x96, (low), (high)
#define PUSH 0xa4
#define POP 0xb4
#define DELIMITER(open) 0xa9, (open)
#define COLLECTION(type) 0xa1, (type)
#define END_COLLECTION 0xc0
#define INPUT(flags) 0x81, (flags)
#define OUTPUT(flags) 0x91, (flags)
#define FEATURE(flags) 0xb1, (flags)

#define ARRAY 0x00
#define CONSTANT 0x01
#define VARIABLE 0x02
#define RELATIVE 0x06

#define USAGE_OF(page, id) TENDRIL_HID_USAGE(page, id)

static struct tendril_hid_report_desc *parse(const uint8_t *desc, size_t size) {
    struct tendril_hid_report_desc *rd = NULL;
    int st = tendril_hid_parse(desc, size, &rd);
    CHECK(st == TENDRIL_OK);
    return st == TENDRIL_OK ? rd : NULL;
}

static int parse_status(const uint8_t *desc, size_t size) {
    struct tendril_hid_report_desc *rd = NULL;
    int st = tendril_hid_parse(desc, size, &rd);
    if (st == TENDRIL_OK) {
        tendril_hid_free(rd);
    }
    return st;
}

// A descriptor that describes no report with bits in it describes nothing.
static void nothing(void) {
    static const uint8_t zeros[] = { 0, 0, 0, 0 };

    static const uint8_t collection_only[] = {
        USAGE_PAGE(1), USAGE(2), COLLECTION(1), END_COLLECTION
    };
    static const uint8_t empty_field[] = {
        REPORT_SIZE(8), REPORT_COUNT(0), INPUT(VARIABLE)
    };
    CHECK(parse_status(zeros, 0) == TENDRIL_ERR_PROTOCOL);
    CHECK(parse_status(zeros, sizeof(zeros)) == TENDRIL_ERR_PROTOCOL);
    CHECK(parse_status(collection_only, sizeof(collection_only)) == TENDRIL_ERR_PROTOCOL);
    CHECK(parse_status(empty_field, sizeof(empty_field)) == TENDRIL_ERR_PROTOCOL);
    tendril_hid_free(NULL);
}

// Items cut short end the descriptor, and long items are skipped.
static void truncated(void) {
    static const uint8_t short_item[] = {
        REPORT_SIZE(8), REPORT_COUNT(1), INPUT(VARIABLE), 0x26, 0xff
    };
    static const uint8_t long_item[] = {
        0xfe, 2, 0x10, 0xaa, 0xbb, REPORT_SIZE(8), REPORT_COUNT(2), INPUT(VARIABLE)
    };
    static const uint8_t long_cut[] = {
        REPORT_SIZE(8), REPORT_COUNT(1), INPUT(VARIABLE), 0xfe, 5
    };
    static const uint8_t long_past[] = {
        REPORT_SIZE(8), REPORT_COUNT(1), INPUT(VARIABLE), 0xfe, 200, 0
    };
    struct tendril_hid_report_desc *rd = parse(short_item, sizeof(short_item));
    if (rd != NULL) {
        CHECK(rd->num_fields == 1 && rd->fields[0].logical_max == 0);
        tendril_hid_free(rd);
    }
    rd = parse(long_item, sizeof(long_item));
    if (rd != NULL) {
        CHECK(rd->num_fields == 1 && rd->fields[0].count == 2);
        tendril_hid_free(rd);
    }
    CHECK(parse_status(long_cut, sizeof(long_cut)) == TENDRIL_OK);
    CHECK(parse_status(long_past, sizeof(long_past)) == TENDRIL_OK);
}

// Every global item, in each size of data.
static void globals(void) {
    static const uint8_t desc[] = {
        USAGE_PAGE(1), USAGE(0x30),
        0x16, 0x00, 0x80, 0x27, 0xff, 0xff, 0x00, 0x00,
        0x36, 0x18, 0xfc, 0x46, 0xe8, 0x03,
        UNIT_EXPONENT(0x0e), UNIT(0x11), REPORT_SIZE(16), REPORT_COUNT(1), INPUT(VARIABLE),
        // Unit exponents of 4 bits, positive, of 2 bytes, and of none.
        UNIT_EXPONENT(3), INPUT(VARIABLE),
        0x56, 0xfe, 0xff, INPUT(VARIABLE),
        0x54, INPUT(VARIABLE),
        // A maximum below a minimum of 0, meant as unsigned, logical and
        // physical.
        LOGICAL_MIN(0), LOGICAL_MAX(0xff), PHYSICAL_MIN(0), PHYSICAL_MAX(0xc8), INPUT(VARIABLE),
        // Physical extents backwards, both 0, and from 0.
        PHYSICAL_MIN(0x81), PHYSICAL_MAX(0x80), INPUT(VARIABLE),
        PHYSICAL_MIN(0), PHYSICAL_MAX(0), INPUT(VARIABLE),
        PHYSICAL_MAX(5), INPUT(VARIABLE),
        // A signed range backwards is left as it is.
        LOGICAL_MIN(0xff), LOGICAL_MAX(0x80), INPUT(VARIABLE),
        // Reserved global items.
        0xc4, 0xf5, 0x01
    };
    struct tendril_hid_report_desc *rd = parse(desc, sizeof(desc));
    if (rd == NULL) {
        return;
    }
    CHECK(rd->num_fields == 9 && !rd->numbered);
    if (rd->num_fields == 9) {
        const struct tendril_hid_field *f = rd->fields;
        CHECK(f[0].logical_min == -32768 && f[0].logical_max == 65535);
        CHECK(f[0].physical_min == -1000 && f[0].physical_max == 1000);
        CHECK(f[0].unit_exponent == -2 && f[0].unit == 0x11);
        CHECK(f[0].bit_size == 16 && f[0].bit_offset == 0);
        CHECK(f[0].usage_min == USAGE_OF(1, 0x30) && f[0].num_usages == 0);
        CHECK(f[1].unit_exponent == 3 && f[1].bit_offset == 16);
        CHECK(f[2].unit_exponent == -2);
        CHECK(f[3].unit_exponent == 0);
        CHECK(f[4].logical_min == 0 && f[4].logical_max == 255);
        CHECK(f[4].physical_min == 0 && f[4].physical_max == 200);
        CHECK(f[5].physical_min == 0 && f[5].physical_max == 255);
        CHECK(f[6].physical_min == 0 && f[6].physical_max == 255);
        CHECK(f[7].physical_min == 0 && f[7].physical_max == 5);
        CHECK(f[8].logical_min == -1 && f[8].logical_max == -128);
        CHECK(f[0].application == 0 && f[0].collection == SIZE_MAX);
    }
    CHECK(tendril_hid_report_size(rd, TENDRIL_HID_INPUT, 0) == 18);
    CHECK(tendril_hid_report_size(rd, TENDRIL_HID_OUTPUT, 0) == 0);
    tendril_hid_free(rd);
}

// Report IDs, 0 and those past a byte refused, and the global item stack.
static void report_ids(void) {
    static const uint8_t zero[] = {
        REPORT_ID(0), REPORT_SIZE(8), REPORT_COUNT(1), INPUT(VARIABLE)
    };
    static const uint8_t wide[] = {
        0x86, 0x00, 0x01, REPORT_SIZE(8), REPORT_COUNT(1), INPUT(VARIABLE)
    };
    static const uint8_t stack[] = {
        REPORT_ID(1), REPORT_SIZE(8), REPORT_COUNT(1), PUSH,
        REPORT_ID(2), REPORT_SIZE(4), PUSH, PUSH, PUSH, PUSH, PUSH, PUSH, PUSH, PUSH,
        POP, POP, POP, POP, POP, POP, POP, OUTPUT(VARIABLE),
        POP, INPUT(VARIABLE), POP, FEATURE(VARIABLE),
        REPORT_ID(3), INPUT(VARIABLE), INPUT(VARIABLE)
    };
    CHECK(parse_status(zero, sizeof(zero)) == TENDRIL_ERR_PROTOCOL);
    CHECK(parse_status(wide, sizeof(wide)) == TENDRIL_ERR_PROTOCOL);
    struct tendril_hid_report_desc *rd = parse(stack, sizeof(stack));
    if (rd == NULL) {
        return;
    }
    CHECK(rd->numbered && rd->num_fields == 5 && rd->num_reports == 4);
    if (rd->num_fields == 5) {
        CHECK(rd->fields[0].report_id == 2 && rd->fields[0].bit_size == 4);
        CHECK(rd->fields[1].report_id == 1 && rd->fields[1].bit_size == 8);
        CHECK(rd->fields[2].report_id == 1 && rd->fields[2].type == TENDRIL_HID_FEATURE);
        CHECK(rd->fields[4].bit_offset == 8);
    }
    CHECK(tendril_hid_report_size(rd, TENDRIL_HID_INPUT, 3) == 2);
    tendril_hid_free(rd);
}

// Local items: usages of each size, ranges either way round, delimiters, and
// the usage pages that 16-bit usages take.
static void locals(void) {
    static const uint8_t desc[] = {
        USAGE_PAGE(7), REPORT_SIZE(1), REPORT_COUNT(1),
        // 0: one usage of 4 bytes, another page's.
        USAGE32(9, 3), INPUT(VARIABLE),
        // 1: a range given backwards, and a maximum with no minimum.
        USAGE_MIN(5), USAGE_MAX(2), USAGE_MAX(9), INPUT(VARIABLE),
        // 2: a range across pages backwards is dropped, then one usage.
        USAGE_MIN32(9, 5), USAGE_MAX(3), USAGE(4), INPUT(VARIABLE),
        // 3: the first usage of a delimiter set counts, and reserved local
        // items, and items of the reserved type, are passed over.
        DELIMITER(1), USAGE(1), USAGE(2), DELIMITER(0), USAGE(3), 0x39, 1, 0x79, 1, 0x0d, 1,
        INPUT(VARIABLE),
        // 4: a usage declared after a Usage Page keeps its page, and so do
        // those before it.
        USAGE(1), USAGE_PAGE(8), USAGE(2), USAGE_PAGE(9), INPUT(VARIABLE),
        // 5: usages declared before any Usage Page take the last.
        USAGE(1), USAGE(2), USAGE_PAGE(0x0c), INPUT(VARIABLE),
        // 6: the page a Pop restores counts as declared.
        PUSH, USAGE_PAGE(1), POP, USAGE(6), USAGE_PAGE(2), INPUT(VARIABLE),
        // 7: a range across pages that the main item's page turns backwards is
        // turned round, then one usage.
        USAGE_MIN32(1, 5), USAGE_MAX(3), USAGE(7), INPUT(VARIABLE)
    };
    struct tendril_hid_report_desc *rd = parse(desc, sizeof(desc));
    if (rd == NULL) {
        return;
    }
    CHECK(rd->num_fields == 8);
    if (rd->num_fields == 8) {
        const struct tendril_hid_field *f = rd->fields;
        CHECK(f[0].usage_min == USAGE_OF(9, 3) && f[0].usage_max == USAGE_OF(9, 3));
        CHECK(f[1].usage_min == USAGE_OF(7, 2) && f[1].usage_max == USAGE_OF(7, 5));
        CHECK(f[2].num_usages == 0 && f[2].usage_min == USAGE_OF(7, 4));
        CHECK(f[3].num_usages == 2);
        if (f[3].num_usages == 2) {
            CHECK(f[3].usages[0] == USAGE_OF(7, 1) && f[3].usages[1] == USAGE_OF(7, 3));
        }
        CHECK(f[4].num_usages == 2);
        if (f[4].num_usages == 2) {
            CHECK(f[4].usages[0] == USAGE_OF(7, 1) && f[4].usages[1] == USAGE_OF(8, 2));
        }
        CHECK(f[5].num_usages == 2);
        if (f[5].num_usages == 2) {
            CHECK(f[5].usages[0] == USAGE_OF(0x0c, 1) && f[5].usages[1] == USAGE_OF(0x0c, 2));
        }
        CHECK(f[6].usage_min == USAGE_OF(0x0c, 6));
        CHECK(f[7].num_usages == 4);
        if (f[7].num_usages == 4) {
            CHECK(f[7].usages[0] == USAGE_OF(2, 3) && f[7].usages[3] == USAGE_OF(2, 7));
        }
    }
    tendril_hid_free(rd);
}

// More usages than a main item keeps, and ranges longer than a field expands.
static void usage_limits(void) {
    static uint8_t desc[1024];
    size_t n = 0;
    static const uint8_t head[] = { USAGE_PAGE(9), REPORT_SIZE(1) };
    memcpy(desc, head, sizeof(head));
    n += sizeof(head);
    for (size_t i = 0; i < 300; i++) {
        desc[n++] = 0x09;
        desc[n++] = (uint8_t)(i + 1);
    }
    static const uint8_t tail[] = {
        REPORT_COUNT16(0x2c, 0x01), INPUT(VARIABLE),
        USAGE_MIN16(0x00, 0x00), USAGE_MAX16(0xff, 0xff),
        USAGE_MIN16(0x00, 0x00), USAGE_MAX16(0xff, 0xff),
        0x97, 0x00, 0x00, 0x01, 0x00, INPUT(VARIABLE)
    };
    memcpy(desc + n, tail, sizeof(tail));
    n += sizeof(tail);
    struct tendril_hid_report_desc *rd = parse(desc, n);
    if (rd == NULL) {
        return;
    }
    CHECK(rd->num_fields == 2);
    if (rd->num_fields == 2) {
        CHECK(rd->fields[0].num_usages == 256);
        CHECK(rd->fields[0].usage_max == USAGE_OF(9, 256 & 0xff));
        CHECK(rd->fields[1].num_usages == 2048 && rd->fields[1].count == 0xffff);
        CHECK(rd->fields[1].usage_max == USAGE_OF(9, 2047));
    }
    tendril_hid_free(rd);
}

// Collections nested past what the parser keeps track of, and a field outside
// any.
static void collections(void) {
    static const uint8_t outer[] = {
        END_COLLECTION, USAGE_PAGE(1), USAGE(2), COLLECTION(1), USAGE(1), COLLECTION(0)
    };
    static const uint8_t inner[] = {
        USAGE(0x30), REPORT_SIZE(8), REPORT_COUNT(1), INPUT(VARIABLE)
    };
    static uint8_t desc[256];
    size_t n = 0;
    memcpy(desc, outer, sizeof(outer));
    n += sizeof(outer);
    for (size_t i = 0; i < 18; i++) {
        desc[n++] = 0xa1;
        desc[n++] = 2;
    }
    memcpy(desc + n, inner, sizeof(inner));
    n += sizeof(inner);
    for (size_t i = 0; i < 20; i++) {
        desc[n++] = 0xc0;
    }
    memcpy(desc + n, inner, sizeof(inner));
    n += sizeof(inner);
    struct tendril_hid_report_desc *rd = parse(desc, n);
    if (rd == NULL) {
        return;
    }
    CHECK(rd->num_collections == 20 && rd->num_fields == 2);
    if (rd->num_collections == 20 && rd->num_fields == 2) {
        CHECK(rd->collections[0].type == 1 && rd->collections[0].parent == SIZE_MAX);
        CHECK(rd->collections[0].usage == USAGE_OF(1, 2));
        CHECK(rd->collections[1].usage == USAGE_OF(1, 1) && rd->collections[1].parent == 0);
        CHECK(rd->collections[2].usage == 0);
        CHECK(rd->collections[19].parent == 15);
        CHECK(rd->fields[0].collection == 15);
        CHECK(rd->fields[0].application == USAGE_OF(1, 2));
        CHECK(rd->fields[1].collection == SIZE_MAX && rd->fields[1].application == 0);
    }
    tendril_hid_free(rd);
}

// Fields too large for elements, and the limits on fields, collections, and
// report size.
static void limits(void) {
    static const uint8_t wide[] = {
        REPORT_SIZE(64), REPORT_COUNT(2), INPUT(VARIABLE), REPORT_SIZE(8), REPORT_COUNT(1),
        INPUT(VARIABLE)
    };
    static const uint8_t huge[] = {
        REPORT_SIZE(32), REPORT_COUNT16(0xff, 0xff), INPUT(VARIABLE)
    };
    struct tendril_hid_report_desc *rd = parse(wide, sizeof(wide));
    if (rd != NULL) {
        CHECK(rd->num_fields == 1 && rd->fields[0].bit_offset == 128);
        CHECK(tendril_hid_report_size(rd, TENDRIL_HID_INPUT, 0) == 17);
        tendril_hid_free(rd);
    }
    CHECK(parse_status(huge, sizeof(huge)) == TENDRIL_ERR_PROTOCOL);

    static uint8_t desc[4096];
    size_t n = 0;
    desc[n++] = 0x75;
    desc[n++] = 1;
    desc[n++] = 0x95;
    desc[n++] = 1;
    for (size_t i = 0; i < 1025; i++) {
        desc[n++] = 0x81;
        desc[n++] = VARIABLE;
    }
    CHECK(parse_status(desc, n) == TENDRIL_ERR_NO_MEMORY);
    n = 0;
    for (size_t i = 0; i < 1025; i++) {
        desc[n++] = 0xa1;
        desc[n++] = 0;
        desc[n++] = 0xc0;
    }
    CHECK(parse_status(desc, n) == TENDRIL_ERR_NO_MEMORY);
}

// The arrays grow past their first room: fields, reports, and collections.
static const uint8_t many[] = {
    USAGE_PAGE(1), USAGE(2), COLLECTION(1), REPORT_SIZE(8), REPORT_COUNT(1),
    REPORT_ID(1), COLLECTION(0), USAGE(0x30), USAGE(0x31), INPUT(VARIABLE), END_COLLECTION,
    REPORT_ID(2), COLLECTION(0), INPUT(VARIABLE), END_COLLECTION,
    REPORT_ID(3), COLLECTION(0), INPUT(VARIABLE), END_COLLECTION,
    REPORT_ID(4), COLLECTION(0), INPUT(VARIABLE), END_COLLECTION,
    REPORT_ID(5), COLLECTION(0), INPUT(VARIABLE), END_COLLECTION,
    REPORT_ID(6), COLLECTION(0), INPUT(VARIABLE), END_COLLECTION,
    REPORT_ID(7), COLLECTION(0), INPUT(VARIABLE), END_COLLECTION,
    REPORT_ID(8), COLLECTION(0), INPUT(VARIABLE), END_COLLECTION,
    REPORT_ID(9), COLLECTION(0), INPUT(VARIABLE), END_COLLECTION,
    REPORT_ID(10), COLLECTION(0), INPUT(VARIABLE), OUTPUT(VARIABLE), END_COLLECTION,
    END_COLLECTION
};

static void growth(void) {
    struct tendril_hid_report_desc *rd = parse(many, sizeof(many));
    if (rd == NULL) {
        return;
    }
    CHECK(rd->num_fields == 11 && rd->num_reports == 11 && rd->num_collections == 11);
    if (rd->num_fields == 11) {
        CHECK(rd->fields[0].num_usages == 2 && rd->fields[10].type == TENDRIL_HID_OUTPUT);
        CHECK(rd->fields[10].report_id == 10 && rd->fields[10].collection == 10);
    }
    tendril_hid_free(rd);
}

// Each allocation of a parse failing in turn: nothing is left behind.
static void out_of_memory(void) {
    size_t before = glue_allocations();
    CHECK(parse_status(many, sizeof(many)) == TENDRIL_OK);
    size_t total = glue_allocations() - before;
    CHECK(total > 10);
    for (size_t i = 1; i <= total; i++) {
        glue_fail_alloc(i);
        CHECK(parse_status(many, sizeof(many)) == TENDRIL_ERR_NO_MEMORY);
        glue_fail_alloc(0);
        CHECK(glue_outstanding() == 0);
    }
}

// Exactly as many fields as the first room holds.
static void exact_room(void) {
    static const uint8_t desc[] = {
        REPORT_SIZE(1), REPORT_COUNT(1), INPUT(VARIABLE), INPUT(VARIABLE), INPUT(VARIABLE),
        INPUT(VARIABLE), INPUT(VARIABLE), INPUT(VARIABLE), INPUT(VARIABLE), INPUT(VARIABLE)
    };
    struct tendril_hid_report_desc *rd = parse(desc, sizeof(desc));
    if (rd != NULL) {
        CHECK(rd->num_fields == 8 && rd->num_collections == 0);
        tendril_hid_free(rd);
    }
}

static void extract_insert(void) {
    uint8_t data[] = { 0xa5, 0x0f, 0xf0, 0x81 };
    CHECK(tendril_hid_extract(data, sizeof(data), 0, 8) == 0xa5);
    CHECK(tendril_hid_extract(data, sizeof(data), 4, 8) == 0xfa);
    CHECK(tendril_hid_extract(data, sizeof(data), 0, 40) == 0x81f00fa5);
    CHECK(tendril_hid_extract(data, sizeof(data), 24, 16) == 0x81);
    CHECK(tendril_hid_extract(data, sizeof(data), 40, 8) == 0);
    tendril_hid_insert(data, sizeof(data), 4, 8, 0x3c);
    CHECK(data[0] == 0xc5 && data[1] == 0x03);
    tendril_hid_insert(data, sizeof(data), 0, 40, 0x01020304);
    CHECK(data[0] == 0x04 && data[1] == 0x03 && data[2] == 0x02 && data[3] == 0x01);
    tendril_hid_insert(data, 2, 8, 16, 0xffff);
    CHECK(data[1] == 0xff && data[2] == 0x02);
}

static void field_values(void) {
    struct tendril_hid_field f;
    memset(&f, 0, sizeof(struct tendril_hid_field));
    f.bit_offset = 4;
    f.bit_size = 4;
    f.count = 3;
    f.logical_min = -8;
    f.logical_max = 7;
    uint8_t data[4] = { 0 };
    tendril_hid_field_set(&f, data, sizeof(data), 1, -3);
    tendril_hid_field_set(&f, data, sizeof(data), 2, 5);
    CHECK(data[1] == 0x5d);
    CHECK(tendril_hid_field_get(&f, data, sizeof(data), 1) == -3);
    CHECK(tendril_hid_field_get(&f, data, sizeof(data), 2) == 5);
    f.logical_min = 0;
    f.logical_max = 15;
    CHECK(tendril_hid_field_get(&f, data, sizeof(data), 1) == 13);
    // A 32-bit element needs no sign extension.
    f.bit_offset = 0;
    f.bit_size = 32;
    f.logical_min = INT32_MIN;
    f.logical_max = INT32_MAX;
    tendril_hid_field_set(&f, data, sizeof(data), 0, -2);
    CHECK(tendril_hid_field_get(&f, data, sizeof(data), 0) == -2);
}

static void usages(void) {
    static uint32_t list[] = {
        USAGE_OF(9, 1), USAGE_OF(9, 4), USAGE_OF(7, 0x10)
    };
    struct tendril_hid_field f;
    memset(&f, 0, sizeof(struct tendril_hid_field));
    f.usages = list;
    f.num_usages = 3;
    f.logical_min = 1;
    f.logical_max = 6;
    CHECK(tendril_hid_field_usage(&f, 1) == USAGE_OF(9, 4));
    CHECK(tendril_hid_field_usage(&f, 7) == USAGE_OF(7, 0x10));
    CHECK(tendril_hid_array_usage(&f, 0) == 0);
    CHECK(tendril_hid_array_usage(&f, 7) == 0);
    CHECK(tendril_hid_array_usage(&f, 2) == USAGE_OF(9, 4));
    CHECK(tendril_hid_array_usage(&f, 5) == 0);
    f.usages = NULL;
    f.num_usages = 0;
    f.usage_min = USAGE_OF(7, 4);
    f.usage_max = USAGE_OF(7, 6);
    CHECK(tendril_hid_field_usage(&f, 1) == USAGE_OF(7, 5));
    CHECK(tendril_hid_field_usage(&f, 5) == USAGE_OF(7, 6));
    CHECK(tendril_hid_array_usage(&f, 3) == USAGE_OF(7, 6));
    CHECK(tendril_hid_array_usage(&f, 4) == 0);
    // A range backwards stands for its minimum alone.
    f.usage_max = USAGE_OF(7, 1);
    CHECK(tendril_hid_field_usage(&f, 2) == USAGE_OF(7, 4));
    CHECK(tendril_hid_array_usage(&f, 1) == 0);
}

static void find(void) {
    static const uint8_t desc[] = {
        USAGE_PAGE(1), REPORT_SIZE(8), REPORT_COUNT(2),
        USAGE(0x30), USAGE(0x31), OUTPUT(VARIABLE),
        USAGE(0x30), USAGE(0x31), INPUT(ARRAY),
        USAGE(0x30), USAGE(0x31), INPUT(CONSTANT | VARIABLE),
        USAGE(0x30), USAGE(0x31), INPUT(RELATIVE)
    };
    struct tendril_hid_report_desc *rd = parse(desc, sizeof(desc));
    if (rd == NULL) {
        return;
    }
    size_t index = 9;
    const struct tendril_hid_field *f = tendril_hid_find(
        rd, TENDRIL_HID_INPUT, USAGE_OF(1, 0x31), &index
    );
    CHECK(f == &rd->fields[3] && index == 1);
    f = tendril_hid_find(rd, TENDRIL_HID_OUTPUT, USAGE_OF(1, 0x30), NULL);
    CHECK(f == &rd->fields[0]);
    CHECK(tendril_hid_find(rd, TENDRIL_HID_INPUT, USAGE_OF(1, 0x32), &index) == NULL);
    tendril_hid_free(rd);
}

static const struct check_case cases[] = {
    { "nothing", nothing },
    { "truncated", truncated },
    { "globals", globals },
    { "report_ids", report_ids },
    { "locals", locals },
    { "usage_limits", usage_limits },
    { "collections", collections },
    { "limits", limits },
    { "growth", growth },
    { "out_of_memory", out_of_memory },
    { "exact_room", exact_room },
    { "extract_insert", extract_insert },
    { "field_values", field_values },
    { "usages", usages },
    { "find", find }
};

int main(int argc, char **argv) {
    return check_main(argc, argv, cases, sizeof(cases) / sizeof(struct check_case));
}
