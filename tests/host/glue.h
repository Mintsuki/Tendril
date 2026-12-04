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

// Tendril's glue on the host: tracked allocations, a fake clock, a lock that
// refuses to nest, and a log the tests can read.

#ifndef HOST__GLUE_H
#define HOST__GLUE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// Forgets every allocation and message, and sets the clock back to 0.
void glue_reset(void);

// The fake clock, in nanoseconds. Each read moves it on by a microsecond, so
// that loops waiting for time to pass end.
uint64_t glue_now(void);
void glue_set_now(uint64_t ns);
// The clock without moving it, for the models: a recorded model and the stream
// replaying it must see the same times.
uint64_t glue_time(void);

// Allocations through the glue not yet freed.
size_t glue_outstanding(void);

// The `n`th allocation from here, of either kind, fails; 0 for none.
void glue_fail_alloc(size_t n);
// Allocations tried since the reset, failed ones included.
size_t glue_allocations(void);

// DMA mappings cut at every `bytes` boundary of the buffer; 0 for whole.
void glue_map_split(size_t bytes);

// Warnings and errors logged since the reset, and whether a message containing
// `text` was.
size_t glue_warnings(void);
bool glue_logged(const char *text);

#endif
