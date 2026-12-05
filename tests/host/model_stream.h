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

// A device made from fuzzer input: its speed, device descriptor, and one
// configuration come first, and the rest answers, a piece at a time, every
// request the standard handling leaves and every other transfer.

#ifndef HOST__MODEL_STREAM_H
#define HOST__MODEL_STREAM_H

#include <stddef.h>
#include <stdint.h>
#include <host/model.h>

#define MODEL_STREAM_CONFIG 1024

// Input that several streams read in turn, and whatever else reads it.
struct model_stream_input {
    const uint8_t *data;
    size_t size;
    size_t pos;
};

struct model_stream {
    struct model_device device;
    uint8_t device_desc[18];
    uint8_t config[MODEL_STREAM_CONFIG];
    const uint8_t *configs[1];
    const uint8_t *data;
    size_t size;
    size_t pos;
    size_t pending;
    // Set where the stream reads from that input rather than from `data`.
    struct model_stream_input *input;
};

// Input: a speed byte, the 18-byte device descriptor, a little-endian 16-bit
// length and that many bytes of configuration, then a tape of answers (see
// model.h). Missing bytes read as 0.
void model_stream_init(struct model_stream *stream, const uint8_t *data, size_t size);

// A stream of speed `speed` that reads from `input` the answer to every
// request, the standard ones included, as a tape that models record with
// tape_all set gives them. It stands in for a hub over the devices put in its
// device.children, reading from `input` the routes to them (see
// model_route()), and resets the device behind a port it says it resets.
void model_stream_init_all(
    struct model_stream *stream,
    struct model_stream_input *input,
    int speed
);

// The next byte of `input`, or 0 once there are none left.
uint8_t model_stream_next(struct model_stream_input *input);

// Builds such an input's head into `out`, of room `room`; the bytes written.
size_t model_stream_head(
    uint8_t *out,
    size_t room,
    int speed,
    const uint8_t *device,
    const uint8_t *config
);

#endif
