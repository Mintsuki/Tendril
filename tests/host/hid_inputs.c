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
#include <tendril/hid.h>
#include <host/hid_inputs.h>
#include <host/model_hid.h>

// Short names for the seeds' operations.
#define REPORT HID_INPUTS_OP_REPORT
#define RUN HID_INPUTS_OP_RUN
#define CONTROL_ANSWER HID_INPUTS_OP_CONTROL_ANSWER
#define TRANSFER_ANSWER HID_INPUTS_OP_TRANSFER_ANSWER
#define LEDS HID_INPUTS_OP_LEDS
#define GET_REPORT HID_INPUTS_OP_GET_REPORT
#define SET_REPORT HID_INPUTS_OP_SET_REPORT
#define SUSPEND HID_INPUTS_OP_SUSPEND
#define RESUME HID_INPUTS_OP_RESUME
#define RESET HID_INPUTS_OP_RESET
#define CONFIGURE HID_INPUTS_OP_CONFIGURE
#define UNPLUG HID_INPUTS_OP_UNPLUG
#define PLUG HID_INPUTS_OP_PLUG
#define FAIL_ALLOC HID_INPUTS_OP_FAIL_ALLOC
#define FAIL_SUBMIT HID_INPUTS_OP_FAIL_SUBMIT
#define ACTION HID_INPUTS_OP_ACTION
#define WAKE HID_INPUTS_OP_WAKE
#define SLEEP HID_INPUTS_OP_SLEEP
#define HC_FAIL HID_INPUTS_OP_HC_FAIL

// Every callback, and the interface's own quirks.
#define ALL_CALLBACKS 0x3f

// A finger of the touch screen: tip, in range, and confident, its identifier,
// its 16-bit X and Y, by their bytes, and its pressure, width, and height.
#define FINGER(id, x_low, x_high, y_low, y_high) \
    7, (id), (x_low), (x_high), (y_low), (y_high), 0x40, 3, 3
#define NO_FINGER 0, 0, 0, 0, 0, 0, 0, 0, 0

// A mouse of five buttons, X, Y, a wheel, AC Pan, and two buttons on the first
// vendor-defined page.
static const uint8_t mouse_desc[] = {
    0x05, 0x01, 0x09, 0x02, 0xa1, 0x01, 0x09, 0x01, 0xa1, 0x00, 0x05, 0x09, 0x19, 0x01,
    0x29, 0x05, 0x15, 0x00, 0x25, 0x01, 0x95, 0x05, 0x75, 0x01, 0x81, 0x02, 0x95, 0x03,
    0x81, 0x01, 0x05, 0x01, 0x09, 0x30, 0x09, 0x31, 0x09, 0x38, 0x15, 0x81, 0x25, 0x7f,
    0x75, 0x08, 0x95, 0x03, 0x81, 0x06, 0x05, 0x0c, 0x0a, 0x38, 0x02, 0x95, 0x01, 0x81,
    0x06, 0x06, 0x00, 0xff, 0x09, 0x01, 0x09, 0x02, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01,
    0x95, 0x02, 0x81, 0x02, 0x95, 0x06, 0x81, 0x01, 0xc0, 0xc0
};

// Consumer controls, as an array in report 1 and as variables in report 3, and
// system controls in report 2.
static const uint8_t controls_desc[] = {
    0x05, 0x0c, 0x09, 0x01, 0xa1, 0x01, 0x85, 0x01, 0x15, 0x00, 0x26, 0xff, 0x03, 0x19,
    0x00, 0x2a, 0xff, 0x03, 0x75, 0x10, 0x95, 0x02, 0x81, 0x00, 0x85, 0x03, 0x09, 0xe9,
    0x09, 0xea, 0x09, 0xe2, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x03, 0x81, 0x02,
    0x95, 0x05, 0x81, 0x01, 0xc0, 0x05, 0x01, 0x09, 0x80, 0xa1, 0x01, 0x85, 0x02, 0x19,
    0x81, 0x29, 0x83, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x03, 0x81, 0x02, 0x95,
    0x05, 0x81, 0x01, 0xc0
};

// A touch screen of two fingers with Contact Count, and its Device Mode and
// Device Identifier in feature report 2.
static const uint8_t touch_desc[] = {
    0x05, 0x0d, 0x09, 0x04, 0xa1, 0x01, 0x85, 0x01,
    0x09, 0x22, 0xa1, 0x02, 0x09, 0x42, 0x09, 0x32, 0x09, 0x47, 0x15, 0x00, 0x25, 0x01,
    0x75, 0x01, 0x95, 0x03, 0x81, 0x02, 0x95, 0x05, 0x81, 0x03, 0x09, 0x51, 0x25, 0x0f,
    0x75, 0x08, 0x95, 0x01, 0x81, 0x02, 0x05, 0x01, 0x09, 0x30, 0x09, 0x31, 0x26, 0xff,
    0x0f, 0x75, 0x10, 0x95, 0x02, 0x81, 0x02, 0x05, 0x0d, 0x09, 0x30, 0x09, 0x48, 0x09,
    0x49, 0x26, 0xff, 0x00, 0x75, 0x08, 0x95, 0x03, 0x81, 0x02, 0xc0,
    0x09, 0x22, 0xa1, 0x02, 0x09, 0x42, 0x09, 0x32, 0x09, 0x47, 0x15, 0x00, 0x25, 0x01,
    0x75, 0x01, 0x95, 0x03, 0x81, 0x02, 0x95, 0x05, 0x81, 0x03, 0x09, 0x51, 0x25, 0x0f,
    0x75, 0x08, 0x95, 0x01, 0x81, 0x02, 0x05, 0x01, 0x09, 0x30, 0x09, 0x31, 0x26, 0xff,
    0x0f, 0x75, 0x10, 0x95, 0x02, 0x81, 0x02, 0x05, 0x0d, 0x09, 0x30, 0x09, 0x48, 0x09,
    0x49, 0x26, 0xff, 0x00, 0x75, 0x08, 0x95, 0x03, 0x81, 0x02, 0xc0,
    0x05, 0x0d, 0x09, 0x54, 0x25, 0x0a, 0x75, 0x08, 0x95, 0x01, 0x81, 0x02, 0x09, 0x55,
    0xb1, 0x02, 0xc0,
    0x05, 0x0d, 0x09, 0x0e, 0xa1, 0x01, 0x85, 0x02, 0x09, 0x23, 0xa1, 0x02, 0x09, 0x52,
    0x09, 0x53, 0x15, 0x00, 0x25, 0x0a, 0x75, 0x08, 0x95, 0x02, 0xb1, 0x02, 0xc0, 0xc0
};

// A touch pad of one finger with Contact Count and a button, its Device Mode
// in feature report 3, its Surface Switch and Button Switch in feature report
// 4, and its mouse in report 5.
static const uint8_t touch_pad_desc[] = {
    0x05, 0x0d, 0x09, 0x05, 0xa1, 0x01, 0x85, 0x01,
    0x09, 0x22, 0xa1, 0x02, 0x09, 0x47, 0x09, 0x42, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01,
    0x95, 0x02, 0x81, 0x02, 0x95, 0x06, 0x81, 0x03, 0x09, 0x51, 0x25, 0x0f, 0x75, 0x08,
    0x95, 0x01, 0x81, 0x02, 0x05, 0x01, 0x09, 0x30, 0x09, 0x31, 0x26, 0xff, 0x0f, 0x75,
    0x10, 0x95, 0x02, 0x81, 0x02, 0xc0,
    0x05, 0x0d, 0x09, 0x54, 0x25, 0x05, 0x75, 0x08, 0x95, 0x01, 0x81, 0x02, 0x05, 0x09,
    0x09, 0x01, 0x25, 0x01, 0x75, 0x01, 0x95, 0x01, 0x81, 0x02, 0x95, 0x07, 0x81, 0x03,
    0xc0,
    0x05, 0x0d, 0x09, 0x0e, 0xa1, 0x01, 0x85, 0x03, 0x09, 0x22, 0xa1, 0x02, 0x09, 0x52,
    0x15, 0x00, 0x25, 0x0a, 0x75, 0x08, 0x95, 0x01, 0xb1, 0x02, 0xc0, 0x09, 0x22, 0xa1,
    0x00, 0x85, 0x04, 0x09, 0x57, 0x09, 0x58, 0x25, 0x01, 0x75, 0x01, 0x95, 0x02, 0xb1,
    0x02, 0x95, 0x06, 0xb1, 0x03, 0xc0, 0xc0,
    0x05, 0x01, 0x09, 0x02, 0xa1, 0x01, 0x85, 0x05, 0x09, 0x01, 0xa1, 0x00, 0x05, 0x09,
    0x19, 0x01, 0x29, 0x02, 0x25, 0x01, 0x75, 0x01, 0x95, 0x02, 0x81, 0x02, 0x95, 0x06,
    0x81, 0x03, 0x05, 0x01, 0x09, 0x30, 0x09, 0x31, 0x15, 0x81, 0x25, 0x7f, 0x75, 0x08,
    0x95, 0x02, 0x81, 0x06, 0xc0, 0xc0
};

// A pen: tip, barrel, eraser, invert, in range, and secondary barrel, then X,
// Y, and pressure.
static const uint8_t pen_desc[] = {
    0x05, 0x0d, 0x09, 0x02, 0xa1, 0x01, 0x85, 0x01, 0x09, 0x20, 0xa1, 0x00, 0x09, 0x42,
    0x09, 0x44, 0x09, 0x45, 0x09, 0x3c, 0x09, 0x32, 0x09, 0x5a, 0x15, 0x00, 0x25, 0x01,
    0x75, 0x01, 0x95, 0x06, 0x81, 0x02, 0x95, 0x02, 0x81, 0x03, 0x05, 0x01, 0x09, 0x30,
    0x09, 0x31, 0x26, 0xff, 0x7f, 0x75, 0x10, 0x95, 0x02, 0x81, 0x02, 0x05, 0x0d, 0x09,
    0x30, 0x26, 0xff, 0x03, 0x75, 0x10, 0x95, 0x01, 0x81, 0x02, 0xc0, 0xc0
};

// A gamepad of eight buttons and two axes.
static const uint8_t gamepad_desc[] = {
    0x05, 0x01, 0x09, 0x05, 0xa1, 0x01, 0x05, 0x09, 0x19, 0x01, 0x29, 0x08, 0x15, 0x00,
    0x25, 0x01, 0x75, 0x01, 0x95, 0x08, 0x81, 0x02, 0x05, 0x01, 0x09, 0x30, 0x09, 0x31,
    0x15, 0x81, 0x25, 0x7f, 0x75, 0x08, 0x95, 0x02, 0x81, 0x02, 0xc0
};

// An absolute pointer of three buttons.
static const uint8_t absolute_desc[] = {
    0x05, 0x01, 0x09, 0x01, 0xa1, 0x01, 0x05, 0x09, 0x19, 0x01, 0x29, 0x03, 0x15, 0x00,
    0x25, 0x01, 0x75, 0x01, 0x95, 0x03, 0x81, 0x02, 0x95, 0x05, 0x81, 0x03, 0x05, 0x01,
    0x09, 0x30, 0x09, 0x31, 0x15, 0x00, 0x26, 0xff, 0x7f, 0x75, 0x10, 0x95, 0x02, 0x81,
    0x02, 0xc0
};

static const uint8_t keyboard_ops[] = {
    REPORT, 8, 0, 0, 0x04, 0x05, 0, 0, 0, 0, RUN, 20,
    REPORT, 8, 0x02, 0, 0x04, 0, 0, 0, 0, 0, RUN, 20,
    REPORT, 8, 0, 0, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, RUN, 20,
    REPORT, 8, 0, 0, 0, 0, 0, 0, 0, 0, RUN, 20,
    LEDS, 0x07, RUN, 20,
    ACTION, HID_INPUTS_ACT_LEDS, 0x02, 0, 0, 0,
    REPORT, 8, 0, 0, 0x06, 0, 0, 0, 0, 0, RUN, 20,
    GET_REPORT, 3, 0, 8, 0, 0, 0, 0, 0, RUN, 20,
    SET_REPORT, 2, 0, 1, 0, 0x07, 0, 0, 0, RUN, 20,
    SET_REPORT, 0x83, 0, 0xff, 0xff, 0, 0, 0, 0,
    SUSPEND, 1, RUN, 20, LEDS, 0x01, WAKE, RUN, 50, RESUME, 0, RUN, 50,
    REPORT, 8, 0, 0, 0x04, 0, 0, 0, 0, 0, RUN, 20,
    ACTION, HID_INPUTS_ACT_UNPLUG, 0, 0, 0, 0,
    REPORT, 8, 0, 0, 0x05, 0, 0, 0, 0, 0, RUN, 50,
    PLUG, RUN, 50
};

// The boot protocol, with a quirk that swaps two keys.
static const uint8_t boot_keyboard_ops[] = {
    REPORT, 8, 0, 0, 0x35, 0x64, 0, 0, 0, 0, RUN, 20,
    REPORT, 8, 0, 0, 0, 0, 0, 0, 0, 0, RUN, 20,
    LEDS, 0x1f, RUN, 20, SLEEP, 1, RUN, 20
};

static const uint8_t mouse_ops[] = {
    REPORT, 6, 0x01, 5, 0xfb, 1, 2, 0x01, RUN, 20,
    REPORT, 6, 0x00, 0x80, 0x7f, 0xff, 0xfe, 0x02, RUN, 20,
    ACTION, HID_INPUTS_ACT_SUSPEND, 0, 0, 0, 0,
    REPORT, 6, 0x03, 0, 0, 0, 0, 0, RUN, 50,
    RESUME, 0, RUN, 50, RESET, 0, RUN, 250
};

static const uint8_t controls_ops[] = {
    REPORT, 5, 1, 0xe9, 0x00, 0xcd, 0x00, RUN, 20,
    REPORT, 5, 1, 0, 0, 0, 0, RUN, 20,
    REPORT, 2, 3, 0x05, RUN, 20, REPORT, 2, 3, 0, RUN, 20,
    REPORT, 2, 2, 0x01, RUN, 20,
    REPORT, 2, 9, 0x01, RUN, 20, REPORT, 1, 0, RUN, 20, REPORT, 0, RUN, 20,
    REPORT, 2, 3, 0x02, RUN, 20
};

static const uint8_t touch_ops[] = {
    REPORT, 20, 1, FINGER(1, 100, 0, 200, 0), FINGER(2, 0x2c, 1, 0x90, 1), 2, RUN, 20,
    REPORT, 20, 1, FINGER(1, 110, 0, 210, 0), FINGER(2, 0x36, 1, 0x9a, 1), 3, RUN, 20,
    REPORT, 20, 1, FINGER(3, 0xf4, 1, 0x58, 2), NO_FINGER, 0, RUN, 20,
    REPORT, 20, 1, NO_FINGER, NO_FINGER, 0, RUN, 20,
    REPORT, 20, 1, FINGER(1, 120, 0, 220, 0), NO_FINGER, 1, RUN, 20,
    CONFIGURE, 0, RUN, 50, CONFIGURE, 1, RUN, 250
};

static const uint8_t touch_pad_ops[] = {
    REPORT, 9, 1, 0x03, 1, 0x10, 0, 0x20, 0, 1, 1, RUN, 20,
    REPORT, 9, 1, 0x03, 2, 0x10, 0, 0x20, 0, 1, 0, RUN, 20,
    REPORT, 4, 5, 0x01, 3, 0xfd, RUN, 20,
    REPORT, 9, 1, 0, 2, 0, 0, 0, 0, 1, 0, RUN, 20
};

static const uint8_t pen_ops[] = {
    REPORT, 8, 1, 0x10, 0x00, 0x10, 0x00, 0x20, 0x00, 0x00, RUN, 20,
    REPORT, 8, 1, 0x13, 0x10, 0x10, 0x10, 0x20, 0x00, 0x01, RUN, 20,
    REPORT, 8, 1, 0x30, 0x20, 0x10, 0x20, 0x20, 0x00, 0x00, RUN, 20,
    REPORT, 8, 1, 0x00, 0x20, 0x10, 0x20, 0x20, 0x00, 0x00, RUN, 255,
    REPORT, 8, 1, 0x11, 0x20, 0x10, 0x20, 0x20, 0x80, 0x00, RUN, 20
};

static const uint8_t gamepad_ops[] = {
    REPORT, 3, 0xff, 0x10, 0xf0, RUN, 20, REPORT, 3, 0, 0, 0, RUN, 20
};

static const uint8_t absolute_ops[] = {
    REPORT, 5, 0x01, 0x34, 0x12, 0x78, 0x56, RUN, 20,
    REPORT, 5, 0x00, 0xff, 0x7f, 0x00, 0x00, RUN, 20
};

// Answers that shape the setting up: a request held, a short report
// descriptor, and input that fails before it comes.
static const uint8_t failures_early[] = {
    CONTROL_ANSWER, HID_INPUTS_ANSWER_PENDING, 3,
    CONTROL_ANSWER, HID_INPUTS_ANSWER_DATA, 0, 12,
    0x05, 0x01, 0x09, 0x06, 0xa1, 0x01, 0x05, 0x07, 0x19, 0xe0, 0x29, 0xe7,
    TRANSFER_ANSWER, HID_INPUTS_ANSWER_STALL, 0,
    TRANSFER_ANSWER, HID_INPUTS_ANSWER_IO, 0,
    TRANSFER_ANSWER, HID_INPUTS_ANSWER_DATA, 0, 3, 1, 2, 3
};

static const uint8_t failures_ops[] = {
    FAIL_ALLOC, 3, RUN, 50, FAIL_SUBMIT, 0, 1, 0x81, RUN, 50,
    TRANSFER_ANSWER, HID_INPUTS_ANSWER_STATUS, 4, RUN, 50,
    HC_FAIL, RUN, 250, SLEEP, 0, RUN, 50, UNPLUG, PLUG, CONFIGURE, 2, RUN, 100
};

struct seed {
    const char *name;
    uint8_t header[8];
    // NULL for model_hid_keyboard_desc.
    const uint8_t *desc;
    size_t desc_size;
    const uint8_t *feature;
    size_t feature_size;
    // The operations before plugging in, and how many there are.
    const uint8_t *early;
    size_t early_size;
    size_t early_count;
    const uint8_t *ops;
    size_t ops_size;
};

static const uint8_t touch_feature[] = { 2, 0, 0 };
static const uint8_t touch_pad_feature[] = { 3, 0 };

// The device suspended and resumed from within an input report's callback.
static const uint8_t callback_resume_ops[] = {
    ACTION, HID_INPUTS_ACT_SUSPEND, 0, 0, 0, 0, ACTION, HID_INPUTS_ACT_POLL, 40, 0, 0, 0,
    ACTION, HID_INPUTS_ACT_RESUME, 0, 0, 0, 0, ACTION, HID_INPUTS_ACT_POLL, 60, 0, 0, 0,
    REPORT, 8, 0, 0, 0x04, 0, 0, 0, 0, 0, RUN, 50,
    REPORT, 8, 0, 0, 0, 0, 0, 0, 0, 0, RUN, 50,
    REPORT, 8, 0, 0, 0x05, 0, 0, 0, 0, 0, RUN, 50
};

// Two keyboards of one device, the LEDs of one set as the other detaches.
static const uint8_t two_keyboards_ops[] = {
    REPORT, 8, 0, 0, 0x04, 0, 0, 0, 0, 0, REPORT, 8, 0, 0, 0x05, 0, 0, 0, 0, 0, RUN, 50,
    LEDS, 0x03, RUN, 20, ACTION, HID_INPUTS_ACT_LEDS, 0x01, 0, 0, 0, UNPLUG, RUN, 20
};

static const struct seed seeds[] = {
    {
        "keyboard", { ALL_CALLBACKS, 0x45, 0, 0x01, 0, 0, 0, 0 }, NULL, 0, NULL, 0, NULL, 0, 0,
        keyboard_ops, sizeof(keyboard_ops)
    },
    {
        "boot-keyboard",
        {
            ALL_CALLBACKS | HID_INPUTS_CB_BOOT_PROTOCOL, 0x05,
            TENDRIL_HID_QUIRK_APPLE_SWAP | TENDRIL_HID_QUIRK_NO_SET_IDLE, 0x01, 0, 0, 0, 0
        },
        NULL, 0, NULL, 0, NULL, 0, 0, boot_keyboard_ops, sizeof(boot_keyboard_ops)
    },
    {
        "mouse", { ALL_CALLBACKS, 0x06, HID_INPUTS_BUILTIN | 2, 0x00, 0, 0, 0, 0 },
        mouse_desc, sizeof(mouse_desc), NULL, 0, NULL, 0, 0, mouse_ops, sizeof(mouse_ops)
    },
    {
        "controls", { ALL_CALLBACKS, 0x00, 0, 0x11, 0, HID_INPUTS_PHYSICAL, 0, 0 },
        controls_desc, sizeof(controls_desc), NULL, 0, NULL, 0, 0, controls_ops,
        sizeof(controls_ops)
    },
    {
        "touch", { ALL_CALLBACKS, 0x40, 0, 0x02, 0, HID_INPUTS_AFTER_ENDPOINTS, 0, 0 },
        touch_desc, sizeof(touch_desc), touch_feature, sizeof(touch_feature), NULL, 0, 0,
        touch_ops, sizeof(touch_ops)
    },
    {
        "touch-pad", { ALL_CALLBACKS, 0x00, 0, 0x02, 0, 0, 0, 0 }, touch_pad_desc,
        sizeof(touch_pad_desc), touch_pad_feature, sizeof(touch_pad_feature), NULL, 0, 0,
        touch_pad_ops, sizeof(touch_pad_ops)
    },
    {
        "pen", { 0x1f, 0x00, 0, 0x01, 0, 0, 0, 0 }, pen_desc, sizeof(pen_desc), NULL, 0, NULL,
        0, 0, pen_ops, sizeof(pen_ops)
    },
    {
        "gamepad", { ALL_CALLBACKS, 0x00, 0, 0x01, 0, 0, 0, 0 }, gamepad_desc,
        sizeof(gamepad_desc), NULL, 0, NULL, 0, 0, gamepad_ops, sizeof(gamepad_ops)
    },
    {
        "absolute", { 0x0b, 0x00, 0, 0x01, 0, 0, 0, 0 }, absolute_desc, sizeof(absolute_desc),
        NULL, 0, NULL, 0, 0, absolute_ops, sizeof(absolute_ops)
    },
    {
        "failures", { ALL_CALLBACKS, 0x45, 0, 0x01, 0, 0, 0, 0 }, NULL, 0, NULL, 0,
        failures_early, sizeof(failures_early), 5, failures_ops, sizeof(failures_ops)
    },
    {
        "callback-resume", { ALL_CALLBACKS, 0x05, 0, 0x01, 0, 0, 0, 0 }, NULL, 0, NULL, 0,
        NULL, 0, 0, callback_resume_ops, sizeof(callback_resume_ops)
    },
    {
        "two-keyboards", { ALL_CALLBACKS, 0x45, 0, 0x01, 0, HID_INPUTS_TWO, 0, 0 }, NULL, 0,
        NULL, 0, NULL, 0, 0, two_keyboards_ops, sizeof(two_keyboards_ops)
    }
};

struct writer {
    uint8_t *out;
    size_t room;
    size_t size;
    bool full;
};

static void put(struct writer *w, uint8_t byte) {
    if (w->size == w->room) {
        w->full = true;
        return;
    }
    w->out[w->size++] = byte;
}

static void put_bytes(struct writer *w, const uint8_t *data, size_t size) {
    for (size_t i = 0; i < size; i++) {
        put(w, data[i]);
    }
}

size_t hid_inputs_seed(size_t index, uint8_t *out, size_t room, const char **name) {
    if (index >= sizeof(seeds) / sizeof(struct seed)) {
        return 0;
    }
    const struct seed *s = &seeds[index];
    const uint8_t *desc = s->desc;
    size_t desc_size = s->desc_size;
    if (desc == NULL) {
        desc = model_hid_keyboard_desc;
        desc_size = model_hid_keyboard_desc_size;
    }
    struct writer w = { out, room, 0, false };
    put_bytes(&w, s->header, sizeof(s->header));
    put(&w, (uint8_t)desc_size);
    put(&w, (uint8_t)(desc_size >> 8));
    put_bytes(&w, desc, desc_size);
    put(&w, (uint8_t)s->feature_size);
    put_bytes(&w, s->feature, s->feature_size);
    put(&w, (uint8_t)s->early_count);
    put_bytes(&w, s->early, s->early_size);
    put_bytes(&w, s->ops, s->ops_size);
    *name = s->name;
    return w.full ? 0 : w.size;
}
