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
#include <host/model_loop.h>
#include <host/model.h>

static const char *const loop_strings[] = { "Tendril", "Loopback", "42" };

static int loop_control(
    struct model_device *model,
    const struct model_setup *setup,
    uint8_t *data,
    size_t length,
    size_t *actual
) {
    struct model_loop *loop = model->ctx;
    if ((setup->request_type & TENDRIL_TYPE_MASK) != TENDRIL_TYPE_VENDOR) {
        return TENDRIL_ERR_STALL;
    }
    bool in = (setup->request_type & TENDRIL_DIR_IN) != 0;
    switch (setup->request) {
        case MODEL_LOOP_STORE: {
            if (in) {
                *actual = loop->stored_size < length ? loop->stored_size : length;
                memcpy(data, loop->stored, *actual);
                return TENDRIL_OK;
            }
            loop->stored_size = length < sizeof(loop->stored) ? length : sizeof(loop->stored);
            memcpy(loop->stored, data, loop->stored_size);
            return TENDRIL_OK;
        }
        case MODEL_LOOP_NEVER: {
            return MODEL_PENDING;
        }
        case MODEL_LOOP_HALT: {
            model->halted |= model_halt_bit((uint8_t)setup->index);
            return TENDRIL_OK;
        }
        default: {
            return TENDRIL_ERR_STALL;
        }
    }
}

static int loop_transfer(
    struct model_device *model,
    uint8_t address,
    uint16_t stream,
    uint8_t *data,
    size_t length,
    size_t *actual
) {
    struct model_loop *loop = model->ctx;
    (void)stream;
    switch (address) {
        case 0x02: {
            if (loop->fifo_size + length > MODEL_LOOP_FIFO) {
                return MODEL_PENDING;
            }
            memcpy(loop->fifo + loop->fifo_size, data, length);
            loop->fifo_size += length;
            *actual = length;
            return TENDRIL_OK;
        }
        case 0x81: {
            if (loop->fifo_size == 0) {
                return MODEL_PENDING;
            }
            size_t n = loop->fifo_size < length ? loop->fifo_size : length;
            memcpy(data, loop->fifo, n);
            memmove(loop->fifo, loop->fifo + n, loop->fifo_size - n);
            loop->fifo_size -= n;
            *actual = n;
            return TENDRIL_OK;
        }
        case 0x83: {
            if (loop->interrupts_left == 0) {
                return MODEL_PENDING;
            }
            loop->interrupts_left--;
            loop->interrupts++;
            size_t n = length < 8 ? length : 8;
            memset(data, (int)loop->interrupts, n);
            *actual = n;
            return TENDRIL_OK;
        }
        default: {
            return TENDRIL_ERR_STALL;
        }
    }
}

static void loop_reset(struct model_device *model) {
    struct model_loop *loop = model->ctx;
    loop->fifo_size = 0;
    loop->resets++;
}

static const struct model_ops loop_ops = { loop_control, loop_transfer, loop_reset };

void model_loop_init(struct model_loop *loop, int speed) {
    memset(loop, 0, sizeof(struct model_loop));
    uint8_t ep0 = speed == TENDRIL_SPEED_LOW ? 8 : 64;
    uint8_t bulk_low = speed == TENDRIL_SPEED_HIGH ? 0x00 : 64;
    uint8_t bulk_high = speed == TENDRIL_SPEED_HIGH ? 0x02 : 0;
    uint8_t interval = speed == TENDRIL_SPEED_HIGH ? 4 : 1;
    const uint8_t device[] = {
        18, TENDRIL_DT_DEVICE, 0x00, 0x02, 0, 0, 0, ep0,
        (uint8_t)MODEL_LOOP_VENDOR, MODEL_LOOP_VENDOR >> 8,
        (uint8_t)MODEL_LOOP_PRODUCT, MODEL_LOOP_PRODUCT >> 8,
        0x00, 0x01, 1, 2, 3, 2
    };
    const uint8_t config1[] = {
        9, TENDRIL_DT_CONFIGURATION, 48, 0, 1, 1, 0, 0xa0, 50,
        9, TENDRIL_DT_INTERFACE, 0, 0, 0, TENDRIL_CLASS_VENDOR, 0, 0, 0,
        9, TENDRIL_DT_INTERFACE, 0, 1, 3, TENDRIL_CLASS_VENDOR, 0, 0, 0,
        7, TENDRIL_DT_ENDPOINT, 0x81, TENDRIL_ENDPOINT_XFER_BULK, bulk_low, bulk_high, 0,
        7, TENDRIL_DT_ENDPOINT, 0x02, TENDRIL_ENDPOINT_XFER_BULK, bulk_low, bulk_high, 0,
        7, TENDRIL_DT_ENDPOINT, 0x83, TENDRIL_ENDPOINT_XFER_INT, 8, 0, interval
    };
    const uint8_t config2[] = {
        9, TENDRIL_DT_CONFIGURATION, 25, 0, 1, 2, 0, 0x80, 50,
        9, TENDRIL_DT_INTERFACE, 0, 0, 1, TENDRIL_CLASS_VENDOR, 0, 0, 0,
        7, TENDRIL_DT_ENDPOINT, 0x81, TENDRIL_ENDPOINT_XFER_BULK, bulk_low, bulk_high, 0
    };
    memcpy(loop->device_desc, device, sizeof(device));
    memcpy(loop->config1, config1, sizeof(config1));
    memcpy(loop->config2, config2, sizeof(config2));
    loop->configs[0] = loop->config1;
    loop->configs[1] = loop->config2;
    loop->device.ops = &loop_ops;
    loop->device.ctx = loop;
    loop->device.speed = speed;
    loop->device.device = loop->device_desc;
    loop->device.configs = loop->configs;
    loop->device.num_configs = 2;
    loop->device.strings = loop_strings;
    loop->device.num_strings = 3;
}
