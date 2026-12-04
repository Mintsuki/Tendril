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

// A HID device: one interface with an interrupt IN endpoint, its report
// descriptor given, and input reports queued by the tests.

#ifndef HOST__MODEL_HID_H
#define HOST__MODEL_HID_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <host/model.h>

#define MODEL_HID_QUEUE 32
#define MODEL_HID_REPORT 256

// What a hook gives to leave the request or transfer to the model.
#define MODEL_HID_PASS (-10001)

struct model_hid {
    struct model_device device;
    uint8_t device_desc[18];
    uint8_t config[34];
    const uint8_t *configs[1];
    const uint8_t *report_desc;
    size_t report_desc_size;
    uint8_t queue[MODEL_HID_QUEUE][MODEL_HID_REPORT];
    size_t queue_sizes[MODEL_HID_QUEUE];
    size_t queue_head;
    size_t queue_count;
    // What the host set: the idle rate, the protocol, and the last output or
    // feature report, with its type and ID, and a feature report to answer
    // GET_REPORT with.
    uint8_t idle;
    uint8_t protocol;
    uint8_t set_report[MODEL_HID_REPORT];
    size_t set_report_size;
    uint16_t set_report_value;
    size_t set_reports;
    uint8_t feature[MODEL_HID_REPORT];
    size_t feature_size;
    bool stall_get_report;
    // Asked first about each request the standard handling leaves, and each
    // transfer on another endpoint, as model_ops are: a status, MODEL_PENDING,
    // or MODEL_HID_PASS.
    int (*control_hook)(
        struct model_hid *hid,
        const struct model_setup *setup,
        uint8_t *data,
        size_t length,
        size_t *actual
    );
    int (*transfer_hook)(
        struct model_hid *hid,
        uint8_t address,
        uint8_t *data,
        size_t length,
        size_t *actual
    );
    // Output reports an interrupt OUT endpoint took, and the last of them.
    size_t out_reports;
    uint8_t out_report[MODEL_HID_REPORT];
    size_t out_report_size;
};

// A device of the boot subclass and `protocol` (1 for a keyboard, 2 for a
// mouse, 0 for neither), whose report descriptor is `desc`.
void model_hid_init(
    struct model_hid *hid,
    const uint8_t *desc,
    size_t size,
    uint8_t protocol,
    int speed
);
void model_hid_report(struct model_hid *hid, const uint8_t *report, size_t size);

// Boot keyboard and mouse report descriptors.
extern const uint8_t model_hid_keyboard_desc[];
extern const size_t model_hid_keyboard_desc_size;
extern const uint8_t model_hid_mouse_desc[];
extern const size_t model_hid_mouse_desc_size;

// A touch screen's report descriptor, into `out` of room `room`: report 1
// holds `fingers` contacts of 6 bytes, each a tip switch in bit 0, a contact
// identifier, and 16-bit X and Y, then a Contact Count byte of logical maximum
// `max_count`, or none where that is 0. The bytes written, or 0 where they do
// not fit.
size_t model_hid_touch_desc(uint8_t *out, size_t room, size_t fingers, uint8_t max_count);

#endif
