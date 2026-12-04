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
// report made of the same input.

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <tendril/hid.h>
#include <tendril/tendril.h>
#include <host/glue.h>

int LLVMFuzzerTestOneInput(const uint8_t *data, size_t size);

int LLVMFuzzerTestOneInput(const uint8_t *data, size_t size) {
    static uint8_t report[4096];
    glue_reset();
    struct tendril_hid_report_desc *rd = NULL;
    if (tendril_hid_parse(data, size, &rd) != TENDRIL_OK) {
        if (glue_outstanding() != 0) {
            abort();
        }
        return 0;
    }
    size_t n = size < sizeof(report) ? size : sizeof(report);
    memcpy(report, data, n);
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
        size_t index = 0;
        uint32_t usage = tendril_hid_field_usage(f, 0);
        (void)tendril_hid_find(rd, f->type, usage, &index);
        (void)tendril_hid_array_usage(f, (int32_t)usage);
    }
    tendril_hid_free(rd);
    if (glue_outstanding() != 0) {
        fprintf(stderr, "fuzz_hid_parse: %zu allocations left\n", glue_outstanding());
        abort();
    }
    return 0;
}
