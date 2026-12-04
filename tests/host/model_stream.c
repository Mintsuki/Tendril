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
#include <string.h>
#include <tendril/spec.h>
#include <tendril/tendril.h>
#include <host/model_stream.h>
#include <host/model.h>

static uint8_t next(struct model_stream *s) {
    return s->pos < s->size ? s->data[s->pos++] : 0;
}

static size_t take(struct model_stream *s, uint8_t *out, size_t n) {
    size_t left = s->size - s->pos;
    size_t k = n < left ? n : left;
    if (k == 0) {
        return 0;
    }
    memcpy(out, s->data + s->pos, k);
    s->pos += k;
    return k;
}

// The next answer on the tape. Once it runs out, the device answers nothing
// more.
static int answer(struct model_stream *s, uint8_t *data, size_t length, bool in, size_t *actual) {
    if (s->pending != 0) {
        s->pending--;
        return MODEL_PENDING;
    }
    if (s->pos >= s->size) {
        return MODEL_PENDING;
    }
    uint8_t pick = next(s);
    switch (pick & 7) {
        case MODEL_TAPE_STALL: {
            return TENDRIL_ERR_STALL;
        }
        case MODEL_TAPE_IO: {
            return TENDRIL_ERR_IO;
        }
        case MODEL_TAPE_PENDING: {
            if ((pick & MODEL_TAPE_LONG) != 0) {
                s->pending = next(s);
            }
            return MODEL_PENDING;
        }
        default: {
            break;
        }
    }
    if (!in) {
        *actual = length;
        return TENDRIL_OK;
    }
    size_t n = next(s);
    if ((pick & MODEL_TAPE_LONG) != 0) {
        n |= (size_t)next(s) << 8;
    }
    n = n < length ? n : length;
    *actual = take(s, data, n);
    return TENDRIL_OK;
}

static int stream_control(
    struct model_device *model,
    const struct model_setup *setup,
    uint8_t *data,
    size_t length,
    size_t *actual
) {
    bool in = (setup->request_type & TENDRIL_DIR_IN) != 0;
    return answer(model->ctx, data, length, in, actual);
}

static int stream_transfer(
    struct model_device *model,
    uint8_t address,
    uint16_t stream,
    uint8_t *data,
    size_t length,
    size_t *actual
) {
    (void)stream;
    return answer(model->ctx, data, length, (address & 0x80) != 0, actual);
}

static const struct model_ops stream_ops = { stream_control, stream_transfer, NULL };

void model_stream_init(struct model_stream *stream, const uint8_t *data, size_t size) {
    memset(stream, 0, sizeof(struct model_stream));
    stream->data = data;
    stream->size = size;
    static const int speeds[] = {
        TENDRIL_SPEED_LOW, TENDRIL_SPEED_FULL, TENDRIL_SPEED_HIGH, TENDRIL_SPEED_HIGH
    };
    stream->device.speed = speeds[next(stream) & 3];
    take(stream, stream->device_desc, sizeof(stream->device_desc));
    size_t length = next(stream);
    length |= (size_t)next(stream) << 8;
    length = length < MODEL_STREAM_CONFIG ? length : MODEL_STREAM_CONFIG;
    take(stream, stream->config, length);
    // The configuration's own wTotalLength says how much GET_DESCRIPTOR gives,
    // up to what the input held.
    size_t total = (size_t)(stream->config[2] | stream->config[3] << 8);
    if (total > length) {
        stream->config[2] = (uint8_t)length;
        stream->config[3] = (uint8_t)(length >> 8);
    }
    stream->configs[0] = stream->config;
    stream->device.ops = &stream_ops;
    stream->device.ctx = stream;
    stream->device.device = stream->device_desc;
    stream->device.configs = stream->configs;
    stream->device.num_configs = 1;
}

size_t model_stream_head(
    uint8_t *out,
    size_t room,
    int speed,
    const uint8_t *device,
    const uint8_t *config
) {
    size_t length = model_config_length(config);
    size_t n = 1 + 18 + 2 + length;
    if (n > room) {
        return 0;
    }
    switch (speed) {
        case TENDRIL_SPEED_LOW: {
            out[0] = 0;
            break;
        }
        case TENDRIL_SPEED_FULL: {
            out[0] = 1;
            break;
        }
        default: {
            out[0] = 2;
            break;
        }
    }
    memcpy(out + 1, device, 18);
    out[19] = (uint8_t)length;
    out[20] = (uint8_t)(length >> 8);
    memcpy(out + 21, config, length);
    return n;
}
