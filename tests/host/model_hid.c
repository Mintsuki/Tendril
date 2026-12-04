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

#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <tendril/spec.h>
#include <tendril/tendril.h>
#include <host/model_hid.h>
#include <host/model.h>

#define HID_GET_REPORT 0x01
#define HID_GET_IDLE 0x02
#define HID_GET_PROTOCOL 0x03
#define HID_SET_REPORT 0x09
#define HID_SET_IDLE 0x0a
#define HID_SET_PROTOCOL 0x0b
#define DT_HID 0x21
#define DT_REPORT 0x22

// HID 1.11 Appendix B.1 and B.2.
const uint8_t model_hid_keyboard_desc[] = {
    0x05, 0x01, 0x09, 0x06, 0xa1, 0x01, 0x05, 0x07, 0x19, 0xe0, 0x29, 0xe7, 0x15, 0x00,
    0x25, 0x01, 0x75, 0x01, 0x95, 0x08, 0x81, 0x02, 0x95, 0x01, 0x75, 0x08, 0x81, 0x01,
    0x95, 0x05, 0x75, 0x01, 0x05, 0x08, 0x19, 0x01, 0x29, 0x05, 0x91, 0x02, 0x95, 0x01,
    0x75, 0x03, 0x91, 0x01, 0x95, 0x06, 0x75, 0x08, 0x15, 0x00, 0x25, 0x65, 0x05, 0x07,
    0x19, 0x00, 0x29, 0x65, 0x81, 0x00, 0xc0
};
const size_t model_hid_keyboard_desc_size = sizeof(model_hid_keyboard_desc);

const uint8_t model_hid_mouse_desc[] = {
    0x05, 0x01, 0x09, 0x02, 0xa1, 0x01, 0x09, 0x01, 0xa1, 0x00, 0x05, 0x09, 0x19, 0x01,
    0x29, 0x03, 0x15, 0x00, 0x25, 0x01, 0x95, 0x03, 0x75, 0x01, 0x81, 0x02, 0x95, 0x01,
    0x75, 0x05, 0x81, 0x01, 0x05, 0x01, 0x09, 0x30, 0x09, 0x31, 0x09, 0x38, 0x15, 0x81,
    0x25, 0x7f, 0x75, 0x08, 0x95, 0x03, 0x81, 0x06, 0xc0, 0xc0
};
const size_t model_hid_mouse_desc_size = sizeof(model_hid_mouse_desc);

size_t model_hid_touch_desc(uint8_t *out, size_t room, size_t fingers, uint8_t max_count) {
    static const uint8_t head[] = {
        0x05, 0x0d, 0x09, 0x04, 0xa1, 0x01, 0x85, 0x01
    };
    static const uint8_t finger[] = {
        0x05, 0x0d, 0x09, 0x22, 0xa1, 0x02,
        0x09, 0x42, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x01, 0x81, 0x02,
        0x75, 0x07, 0x95, 0x01, 0x81, 0x03,
        0x09, 0x51, 0x26, 0xff, 0x00, 0x75, 0x08, 0x95, 0x01, 0x81, 0x02,
        0x05, 0x01, 0x09, 0x30, 0x09, 0x31, 0x26, 0xff, 0x0f, 0x75, 0x10, 0x95, 0x02, 0x81, 0x02,
        0xc0
    };
    uint8_t count[] = {
        0x05, 0x0d, 0x09, 0x54, 0x15, 0x00, 0x25, max_count, 0x75, 0x08, 0x95, 0x01, 0x81, 0x02
    };
    size_t size = sizeof(head) + fingers * sizeof(finger) + 1;
    if (max_count != 0) {
        size += sizeof(count);
    }
    if (size > room) {
        return 0;
    }
    size_t n = 0;
    memcpy(out, head, sizeof(head));
    n += sizeof(head);
    for (size_t i = 0; i < fingers; i++) {
        memcpy(out + n, finger, sizeof(finger));
        n += sizeof(finger);
    }
    if (max_count != 0) {
        memcpy(out + n, count, sizeof(count));
        n += sizeof(count);
    }
    out[n++] = 0xc0;
    return n;
}

static size_t give(uint8_t *data, size_t length, const void *from, size_t size) {
    size_t n = size < length ? size : length;
    memcpy(data, from, n);
    return n;
}

static int hid_control(
    struct model_device *model,
    const struct model_setup *setup,
    uint8_t *data,
    size_t length,
    size_t *actual
) {
    struct model_hid *hid = model->ctx;
    if (hid->control_hook != NULL) {
        int st = hid->control_hook(hid, setup, data, length, actual);
        if (st != MODEL_HID_PASS) {
            return st;
        }
    }
    if (setup->request_type == (TENDRIL_DIR_IN | TENDRIL_RECIP_INTERFACE)
     && setup->request == TENDRIL_REQ_GET_DESCRIPTOR) {
        if ((setup->value >> 8) == DT_REPORT) {
            *actual = give(data, length, hid->report_desc, hid->report_desc_size);
            return TENDRIL_OK;
        }
        if ((setup->value >> 8) == DT_HID) {
            *actual = give(data, length, hid->config + 18, 9);
            return TENDRIL_OK;
        }
        return TENDRIL_ERR_STALL;
    }
    if ((setup->request_type & TENDRIL_TYPE_MASK) != TENDRIL_TYPE_CLASS) {
        return TENDRIL_ERR_STALL;
    }
    switch (setup->request) {
        case HID_SET_IDLE: {
            hid->idle = (uint8_t)(setup->value >> 8);
            return TENDRIL_OK;
        }
        case HID_GET_IDLE: {
            *actual = give(data, length, &hid->idle, 1);
            return TENDRIL_OK;
        }
        case HID_SET_PROTOCOL: {
            hid->protocol = (uint8_t)setup->value;
            return TENDRIL_OK;
        }
        case HID_GET_PROTOCOL: {
            *actual = give(data, length, &hid->protocol, 1);
            return TENDRIL_OK;
        }
        case HID_SET_REPORT: {
            hid->set_report_size = give(hid->set_report, sizeof(hid->set_report), data, length);
            hid->set_report_value = setup->value;
            hid->set_reports++;
            return TENDRIL_OK;
        }
        case HID_GET_REPORT: {
            if (hid->stall_get_report) {
                return TENDRIL_ERR_STALL;
            }
            *actual = give(data, length, hid->feature, hid->feature_size);
            return TENDRIL_OK;
        }
        default: {
            return TENDRIL_ERR_STALL;
        }
    }
}

static int hid_transfer(
    struct model_device *model,
    uint8_t address,
    uint16_t stream,
    uint8_t *data,
    size_t length,
    size_t *actual
) {
    struct model_hid *hid = model->ctx;
    (void)stream;
    if (hid->transfer_hook != NULL) {
        int st = hid->transfer_hook(hid, address, data, length, actual);
        if (st != MODEL_HID_PASS) {
            return st;
        }
    }
    if (address != 0x81) {
        // Output reports on an interrupt OUT endpoint, if the device had one.
        if ((address & 0x80) == 0) {
            hid->out_report_size = give(hid->out_report, sizeof(hid->out_report), data, length);
            hid->out_reports++;
        }
        *actual = length;
        return TENDRIL_OK;
    }
    if (hid->queue_count == 0) {
        return MODEL_PENDING;
    }
    size_t i = hid->queue_head;
    *actual = give(data, length, hid->queue[i], hid->queue_sizes[i]);
    hid->queue_head = (i + 1) % MODEL_HID_QUEUE;
    hid->queue_count--;
    return TENDRIL_OK;
}

static void hid_reset(struct model_device *model) {
    struct model_hid *hid = model->ctx;
    hid->protocol = 1;
}

static const struct model_ops hid_ops = { hid_control, hid_transfer, hid_reset };

void model_hid_init(
    struct model_hid *hid,
    const uint8_t *desc,
    size_t size,
    uint8_t protocol,
    int speed
) {
    memset(hid, 0, sizeof(struct model_hid));
    static const uint8_t device_desc[] = {
        18, TENDRIL_DT_DEVICE, 0x00, 0x02, 0, 0, 0, 8,
        0x34, 0x12, 0x01, 0x02, 0x00, 0x01, 0, 0, 0, 1
    };
    memcpy(hid->device_desc, device_desc, sizeof(device_desc));
    size_t max_packet;
    switch (speed) {
        case TENDRIL_SPEED_LOW: {
            max_packet = 8;
            break;
        }
        case TENDRIL_SPEED_FULL: {
            max_packet = 64;
            break;
        }
        default: {
            max_packet = 512;
            break;
        }
    }
    uint8_t config[] = {
        9, TENDRIL_DT_CONFIGURATION, 34, 0, 1, 1, 0, 0xa0, 50,
        9, TENDRIL_DT_INTERFACE, 0, 0, 1, TENDRIL_CLASS_HID, protocol != 0 ? 1 : 0, protocol, 0,
        9, DT_HID, 0x11, 0x01, 0, 1, DT_REPORT, (uint8_t)size, (uint8_t)(size >> 8),
        7, TENDRIL_DT_ENDPOINT, 0x81, TENDRIL_ENDPOINT_XFER_INT,
        (uint8_t)max_packet, (uint8_t)(max_packet >> 8), 4
    };
    memcpy(hid->config, config, sizeof(config));
    hid->configs[0] = hid->config;
    hid->report_desc = desc;
    hid->report_desc_size = size;
    hid->protocol = 1;
    hid->device.ops = &hid_ops;
    hid->device.ctx = hid;
    hid->device.speed = speed;
    hid->device.device = hid->device_desc;
    hid->device.configs = hid->configs;
    hid->device.num_configs = 1;
}

void model_hid_report(struct model_hid *hid, const uint8_t *report, size_t size) {
    if (hid->queue_count == MODEL_HID_QUEUE) {
        return;
    }
    size_t i = (hid->queue_head + hid->queue_count) % MODEL_HID_QUEUE;
    hid->queue_sizes[i] = give(hid->queue[i], MODEL_HID_REPORT, report, size);
    hid->queue_count++;
}
