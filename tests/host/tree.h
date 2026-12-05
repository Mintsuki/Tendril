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

// A tree of devices on a fake controller, run from one tape: its operations
// set the controller and the glue up, plug devices into root ports and hub
// ports and out again, and put them through the core's calls, with what the
// devices answer to every request on the same tape, in the order taken.

#ifndef HOST__TREE_H
#define HOST__TREE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

struct model_device;
struct model_tape;

// Runs the tape `data`, every device a stream, recording on `tape`, unless
// NULL, what it takes from it. False, having said why, where something was
// left behind; a call that broke its word aborts.
bool tree_replay(const uint8_t *data, size_t size, struct model_tape *tape);

// Runs `script` in place of the tape's operations, plugging `models` in, in
// turn, and records on `tape` the tape that replays it; false likewise.
bool tree_record(
    const uint8_t *script,
    size_t size,
    struct model_device *const *models,
    size_t count,
    struct model_tape *tape
);

// Records the seeds of fuzz_tree, each replayed to check that the streams take
// it as the models did, and hands each to `write`; false where one failed.
bool tree_seeds(
    bool (*write)(void *ctx, const char *name, const uint8_t *data, size_t size),
    void *ctx
);

#endif
