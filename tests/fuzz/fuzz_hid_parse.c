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

// The HID report descriptor parser, then its fields read from and written to a
// report made of the same input, at their elements and past them, in reports
// cut short, and the same parse with one of its allocations failing.

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <tendril/hid.h>
#include <tendril/tendril.h>
#include <host/glue.h>

int LLVMFuzzerTestOneInput(const uint8_t *data, size_t size);

static void check_freed(void) {
    if (glue_outstanding() != 0) {
        fprintf(stderr, "fuzz_hid_parse: %zu allocations left\n", glue_outstanding());
        abort();
    }
}

// The calls on each field, in a report of `n` bytes, and with the arguments
// that `odd` picks, past the field's elements and its report's end.
static void use_fields(
    const struct tendril_hid_report_desc *rd,
    uint8_t *report,
    size_t n,
    uint8_t odd
) {
    for (size_t i = 0; i < rd->num_fields; i++) {
        const struct tendril_hid_field *f = &rd->fields[i];
        size_t bytes = tendril_hid_report_size(rd, f->type, f->report_id);
        if (bytes > n) {
            continue;
        }
        for (size_t e = 0; e < f->count && e < 64; e++) {
            int32_t v = tendril_hid_field_get(f, report, bytes, e);
            (void)tendril_hid_field_usage(f, e);
            tendril_hid_field_set(f, report, bytes, e, v);
        }
        size_t past = f->count + odd;
        size_t cut = bytes * odd / 256;
        int32_t v = tendril_hid_field_get(f, report, cut, past);
        tendril_hid_field_set(f, report, cut, SIZE_MAX - odd, v);
        (void)tendril_hid_field_usage(f, past);
        (void)tendril_hid_array_usage(f, (int32_t)((uint32_t)odd * 0x01010101));
        size_t index = 0;
        uint32_t usage = tendril_hid_field_usage(f, 0);
        (void)tendril_hid_find(rd, f->type, usage, &index);
        (void)tendril_hid_find(rd, (int)(odd % 4), usage + odd, NULL);
        (void)tendril_hid_array_usage(f, (int32_t)usage);
        (void)tendril_hid_report_size(rd, (int)(odd % 4), (uint8_t)(f->report_id + odd));
        // The field as an embedder may make one, its usages a range, which may
        // run the wrong way.
        struct tendril_hid_field g = *f;
        g.usages = NULL;
        g.num_usages = 0;
        g.usage_min = f->usage_max + odd;
        g.usage_max = f->usage_min;
        (void)tendril_hid_field_usage(&g, past);
        (void)tendril_hid_array_usage(&g, (int32_t)((uint32_t)odd * 0x01010101));
    }
}

int LLVMFuzzerTestOneInput(const uint8_t *data, size_t size) {
    static uint8_t report[4096];
    glue_reset();
    struct tendril_hid_report_desc *rd = NULL;
    if (tendril_hid_parse(data, size, &rd) != TENDRIL_OK) {
        check_freed();
        return 0;
    }
    size_t allocations = glue_allocations();
    size_t n = size < sizeof(report) ? size : sizeof(report);
    memcpy(report, data, n);
    uint8_t odd = size != 0 ? data[size - 1] : 0;
    use_fields(rd, report, n, odd);
    tendril_hid_free(rd);
    check_freed();

    // The same parse fails for want of memory, and gives everything back.
    glue_fail_alloc(1 + odd % allocations);
    rd = NULL;
    int st = tendril_hid_parse(data, size, &rd);
    glue_fail_alloc(0);
    if (st != TENDRIL_ERR_NO_MEMORY) {
        fprintf(stderr, "fuzz_hid_parse: an allocation failed, and the parse gave %d\n", st);
        abort();
    }
    check_freed();
    return 0;
}
