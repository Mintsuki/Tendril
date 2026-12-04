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

// Each model through the device fuzzer's story, once whole and then with each
// of its allocations failing in turn: whatever fails, everything is given
// back.

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <tendril/spec.h>
#include <tendril/tendril.h>
#include <host/check.h>
#include <host/exercise.h>
#include <host/glue.h>
#include <host/model.h>
#include <host/model_hid.h>
#include <host/model_loop.h>

static struct model_hid hid;
static struct model_hub hub;
static struct model_loop loop;
static uint8_t touch_desc[512];

// Runs the story of the model `make` builds anew for each run.
static void sweep(const char *name, struct model_device *(*make)(void)) {
    exercise_register();
    CHECK(exercise_device(make()));
    size_t total = glue_allocations();
    for (size_t n = 1; n <= total; n++) {
        glue_reset();
        glue_fail_alloc(n);
        if (!CHECK(exercise_device(make()))) {
            printf("%s: allocation %zu of %zu failing\n", name, n, total);
        }
    }
}

static struct model_device *make_keyboard(void) {
    model_hid_init(
        &hid, model_hid_keyboard_desc, model_hid_keyboard_desc_size, 1, TENDRIL_SPEED_FULL
    );
    static const uint8_t keys[] = { 0, 0, 4, 5, 0, 0, 0, 0 };
    model_hid_report(&hid, keys, sizeof(keys));
    return &hid.device;
}

static struct model_device *make_mouse(void) {
    model_hid_init(&hid, model_hid_mouse_desc, model_hid_mouse_desc_size, 2, TENDRIL_SPEED_LOW);
    static const uint8_t move[] = { 1, 5, 0xfb, 1 };
    model_hid_report(&hid, move, sizeof(move));
    return &hid.device;
}

static struct model_device *make_touch(void) {
    size_t size = model_hid_touch_desc(touch_desc, sizeof(touch_desc), 5, 10);
    model_hid_init(&hid, touch_desc, size, 0, TENDRIL_SPEED_FULL);
    uint8_t report[32] = { 1, 1, 10 };
    report[31] = 1;
    model_hid_report(&hid, report, sizeof(report));
    return &hid.device;
}

// A keyboard beside a vendor interface, which no driver takes.
static struct model_device *make_composite(void) {
    static const uint8_t composite[] = {
        9, TENDRIL_DT_CONFIGURATION, 43, 0, 2, 1, 0, 0xa0, 50,
        9, TENDRIL_DT_INTERFACE, 0, 0, 1, TENDRIL_CLASS_HID, 1, 1, 0,
        9, 0x21, 0x11, 0x01, 0, 1, 0x22, 63, 0,
        7, TENDRIL_DT_ENDPOINT, 0x81, TENDRIL_ENDPOINT_XFER_INT, 8, 0, 4,
        9, TENDRIL_DT_INTERFACE, 1, 0, 0, TENDRIL_CLASS_VENDOR, 0, 0, 0
    };
    make_keyboard();
    hid.configs[0] = composite;
    return &hid.device;
}

static struct model_device *make_hub(void) {
    model_hub_init(&hub, 2, TENDRIL_SPEED_HIGH);
    model_hid_init(
        &hid, model_hid_keyboard_desc, model_hid_keyboard_desc_size, 1, TENDRIL_SPEED_FULL
    );
    model_hub_plug(&hub, 1, &hid.device);
    return &hub.device;
}

static struct model_device *make_loop(void) {
    model_loop_init(&loop, TENDRIL_SPEED_HIGH);
    return &loop.device;
}

static void keyboard(void) {
    sweep("keyboard", make_keyboard);
}

static void mouse(void) {
    sweep("mouse", make_mouse);
}

static void touch(void) {
    sweep("touch", make_touch);
}

static void composite(void) {
    sweep("composite", make_composite);
}

static void hub_with_keyboard(void) {
    sweep("hub", make_hub);
}

static void loopback(void) {
    sweep("loopback", make_loop);
}

static const struct check_case cases[] = {
    { "keyboard", keyboard },
    { "mouse", mouse },
    { "touch", touch },
    { "composite", composite },
    { "hub_with_keyboard", hub_with_keyboard },
    { "loopback", loopback }
};

int main(int argc, char **argv) {
    return check_main(argc, argv, cases, sizeof(cases) / sizeof(struct check_case));
}
