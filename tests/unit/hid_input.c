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

// The HID class driver's input: keys, pointers relative and absolute, consumer
// and system controls, game controllers, and digitisers with their contacts,
// modes, and pointer emulation.

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <tendril/hid.h>
#include <tendril/spec.h>
#include <tendril/tendril.h>
#include <host/check.h>
#include <host/fake_hc.h>
#include <host/glue.h>
#include <host/model.h>
#include <host/model_hid.h>

// Report descriptor items (HID 1.11 6.2.2), of 1 byte of data where their
// names give no other size: a larger item takes its data as its low and high
// bytes, and a 4-byte usage its page after them.
#define USAGE_PAGE(page) 0x05, (page)
#define USAGE_PAGE16(low, high) 0x06, (low), (high)
#define USAGE(id) 0x09, (id)
#define USAGE16(low, high) 0x0a, (low), (high)
#define USAGE32(page, low, high) 0x0b, (low), (high), (page), 0
#define USAGE_MIN(id) 0x19, (id)
#define USAGE_MIN16(low, high) 0x1a, (low), (high)
#define USAGE_MAX(id) 0x29, (id)
#define USAGE_MAX16(low, high) 0x2a, (low), (high)
#define LOGICAL_MIN(n) 0x15, (n)
#define LOGICAL_MAX(n) 0x25, (n)
#define LOGICAL_MAX16(low, high) 0x26, (low), (high)
#define REPORT_SIZE(n) 0x75, (n)
#define REPORT_ID(n) 0x85, (n)
#define REPORT_COUNT(n) 0x95, (n)
#define REPORT_COUNT16(low, high) 0x96, (low), (high)
#define COLLECTION(type) 0xa1, (type)
#define END_COLLECTION 0xc0
#define INPUT(flags) 0x81, (flags)
#define OUTPUT(flags) 0x91, (flags)
#define FEATURE(flags) 0xb1, (flags)

#define ARRAY 0x00
#define CONSTANT 0x01
#define VARIABLE 0x02
#define RELATIVE 0x06
#define NULL_STATE 0x40

#define PHYSICAL 0
#define APPLICATION 1
#define LOGICAL 2

#define DIG(id) TENDRIL_HID_USAGE(TENDRIL_HID_PAGE_DIGITIZER, id)
#define GD(id) TENDRIL_HID_USAGE(TENDRIL_HID_PAGE_GENERIC_DESKTOP, id)
#define CONSUMER(id) TENDRIL_HID_USAGE(TENDRIL_HID_PAGE_CONSUMER, id)

#define MAX_HELD 64

struct seen {
    struct tendril_hid *hid;
    size_t attaches;
    size_t detaches;
    size_t reports;
    bool down[256];
    size_t presses;
    size_t releases;
    uint16_t last_key;
    uint8_t modifiers;
    size_t pointers;
    struct tendril_hid_pointer_event pointer;
    int32_t dx;
    int32_t dy;
    int32_t wheel;
    int32_t pan;
    // The controls held, as the callbacks gave them.
    uint32_t controls[MAX_HELD];
    size_t num_controls;
    size_t control_presses;
    size_t control_releases;
    size_t digitiser_events;
    uint32_t application;
    struct tendril_hid_contact contacts[TENDRIL_HID_MAX_CONTACTS];
    size_t num_contacts;
    uint32_t dig_buttons;
};

static struct seen seen;

static void on_attach(struct tendril_hid *hid) {
    seen.hid = hid;
    seen.attaches++;
}

static void on_detach(struct tendril_hid *hid) {
    (void)hid;
    seen.hid = NULL;
    seen.detaches++;
}

static void on_report(struct tendril_hid *hid, uint8_t id, const uint8_t *data, size_t size) {
    (void)hid;
    (void)id;
    (void)data;
    (void)size;
    seen.reports++;
}

static void on_key(struct tendril_hid *hid, uint16_t key, bool pressed, uint8_t modifiers) {
    (void)hid;
    seen.last_key = key;
    seen.down[key & 0xff] = pressed;
    seen.modifiers = modifiers;
    if (pressed) {
        seen.presses++;
    } else {
        seen.releases++;
    }
}

static void on_pointer(struct tendril_hid *hid, const struct tendril_hid_pointer_event *ev) {
    (void)hid;
    seen.pointers++;
    seen.pointer = *ev;
    seen.dx += ev->dx;
    seen.dy += ev->dy;
    seen.wheel += ev->wheel;
    seen.pan += ev->pan;
}

static bool held(uint32_t usage) {
    for (size_t i = 0; i < seen.num_controls; i++) {
        if (seen.controls[i] == usage) {
            return true;
        }
    }
    return false;
}

static void on_control(struct tendril_hid *hid, uint32_t usage, bool pressed) {
    (void)hid;
    if (pressed) {
        seen.control_presses++;
        CHECK(!held(usage) && seen.num_controls < MAX_HELD);
        if (seen.num_controls < MAX_HELD) {
            seen.controls[seen.num_controls++] = usage;
        }
        return;
    }
    seen.control_releases++;
    CHECK(held(usage));
    for (size_t i = 0; i < seen.num_controls; i++) {
        if (seen.controls[i] == usage) {
            seen.controls[i] = seen.controls[--seen.num_controls];
            break;
        }
    }
}

static void on_digitiser(struct tendril_hid *hid, const struct tendril_hid_digitiser_event *ev) {
    (void)hid;
    seen.digitiser_events++;
    seen.application = ev->application;
    seen.num_contacts = ev->num_contacts;
    if (ev->num_contacts != 0) {
        memcpy(seen.contacts, ev->contacts, ev->num_contacts * sizeof(struct tendril_hid_contact));
    }
    seen.dig_buttons = ev->buttons;
}

static const struct tendril_hid_callbacks all = {
    .attach = on_attach,
    .detach = on_detach,
    .report = on_report,
    .key = on_key,
    .pointer = on_pointer,
    .control = on_control,
    .digitiser = on_digitiser
};

// Without a digitiser callback, digitisers point.
static const struct tendril_hid_callbacks pointing = {
    .attach = on_attach,
    .detach = on_detach,
    .key = on_key,
    .pointer = on_pointer
};

static const struct tendril_hid_callbacks quiet = {
    .attach = on_attach,
    .detach = on_detach
};

static struct tendril_hc *start(struct model_hid *m, const struct tendril_hid_callbacks *cb) {
    memset(&seen, 0, sizeof(struct seen));
    tendril_hid_register(cb, 0);
    struct tendril_hc *hc = fake_hc_add(1);
    fake_hc_plug(hc, 1, &m->device);
    CHECK(fake_hc_settle(hc, 5000));
    CHECK(seen.attaches == 1);
    return hc;
}

// A device of report descriptor `desc`, of no boot subclass.
static struct tendril_hc *start_desc(
    struct model_hid *m,
    const uint8_t *desc,
    size_t size,
    const struct tendril_hid_callbacks *cb
) {
    model_hid_init(m, desc, size, 0, TENDRIL_SPEED_FULL);
    return start(m, cb);
}

static void send(struct tendril_hc *hc, struct model_hid *m, const uint8_t *report, size_t size) {
    model_hid_report(m, report, size);
    fake_hc_run(hc, 20);
}

static uint32_t kinds(void) {
    return seen.hid != NULL ? tendril_hid_kinds(seen.hid) : 0;
}

static void set_ids(struct model_hid *m, uint16_t vendor, uint16_t product) {
    m->device_desc[8] = (uint8_t)vendor;
    m->device_desc[9] = (uint8_t)(vendor >> 8);
    m->device_desc[10] = (uint8_t)product;
    m->device_desc[11] = (uint8_t)(product >> 8);
}

static void unplug(struct tendril_hc *hc) {
    fake_hc_plug(hc, 1, NULL);
    fake_hc_run(hc, 100);
    CHECK(seen.detaches == 1);
    fake_hc_remove(hc);
}

// Keyboards

static struct tendril_hc *keyboard(struct model_hid *kbd, const struct tendril_hid_callbacks *cb) {
    model_hid_init(
        kbd, model_hid_keyboard_desc, model_hid_keyboard_desc_size, 1, TENDRIL_SPEED_FULL
    );
    return start(kbd, cb);
}

// HID 1.11 Appendix C: through a phantom state, the arrays' keys stay as they
// were, while the modifiers still change.
static void phantom_state(void) {
    struct model_hid kbd;
    struct tendril_hc *hc = keyboard(&kbd, &all);
    static const uint8_t a[8] = { 0, 0, 0x04 };
    static const uint8_t phantom[] = { TENDRIL_HID_MOD_LSHIFT, 0, 1, 1, 1, 1, 1, 1 };
    static const uint8_t none[8] = { 0 };
    send(hc, &kbd, a, sizeof(a));
    CHECK(seen.presses == 1 && seen.down[0x04]);
    send(hc, &kbd, phantom, sizeof(phantom));
    CHECK(seen.presses == 2 && seen.releases == 0 && seen.down[0x04] && seen.down[0xe1]);
    CHECK(seen.modifiers == TENDRIL_HID_MOD_LSHIFT);
    send(hc, &kbd, none, sizeof(none));
    CHECK(seen.releases == 2 && seen.modifiers == 0);
    unplug(hc);
}

// Keys in variable fields: usages past a byte or of another page are no keys,
// and an element in its null state leaves its key as it was.
static void variable_keys(void) {
    static const uint8_t desc[] = {
        USAGE_PAGE(1), USAGE(6), COLLECTION(APPLICATION),
        USAGE_PAGE(7), USAGE_MIN(0), USAGE_MAX(0x3f), LOGICAL_MIN(0), LOGICAL_MAX(1),
        REPORT_SIZE(1), REPORT_COUNT(64), INPUT(VARIABLE),
        USAGE32(7, 0x00, 0x01), USAGE32(0x0c, 0xe9, 0), REPORT_COUNT(2), INPUT(VARIABLE),
        USAGE(0x50), REPORT_SIZE(2), REPORT_COUNT(1), INPUT(VARIABLE | NULL_STATE),
        REPORT_SIZE(4), INPUT(CONSTANT),
        END_COLLECTION
    };
    struct model_hid kbd;
    struct tendril_hc *hc = start_desc(&kbd, desc, sizeof(desc), &all);
    CHECK(kinds() == TENDRIL_HID_KEYBOARD);
    uint8_t r[] = { 0x10, 0, 0, 0, 0, 0, 0, 0, 0x0f };
    send(hc, &kbd, r, sizeof(r));
    CHECK(seen.presses == 1 && seen.down[0x04] && !seen.down[0x50]);
    CHECK(seen.num_controls == 1 && held(CONSUMER(0xe9)));
    r[8] = 1 << 2;
    send(hc, &kbd, r, sizeof(r));
    CHECK(seen.presses == 2 && seen.down[0x50]);
    CHECK(seen.num_controls == 0);
    r[8] = 3 << 2;
    send(hc, &kbd, r, sizeof(r));
    CHECK(seen.releases == 0 && seen.down[0x50]);
    memset(r, 0, sizeof(r));
    send(hc, &kbd, r, sizeof(r));
    CHECK(seen.releases == 2);
    unplug(hc);
}

// Keys over numbered reports: a report that could not report the modifiers
// leaves them as they were, keys past a byte or of another page are no keys,
// and a report releases the keys it could report.
static void keyboard_reports(void) {
    static const uint8_t desc[] = {
        USAGE_PAGE(1), USAGE(6), COLLECTION(APPLICATION),
        REPORT_ID(1),
        USAGE_PAGE(7), USAGE_MIN(0xe0), USAGE_MAX(0xe7), LOGICAL_MIN(0), LOGICAL_MAX(1),
        REPORT_SIZE(1), REPORT_COUNT(8), INPUT(VARIABLE),
        USAGE_MIN(0), USAGE_MAX(0x65), LOGICAL_MAX(0x65), REPORT_SIZE(8), REPORT_COUNT(2),
        INPUT(ARRAY),
        REPORT_COUNT(1), INPUT(CONSTANT),
        USAGE_PAGE(8), USAGE_MIN(1), USAGE_MAX(3), LOGICAL_MAX(1), REPORT_SIZE(1),
        REPORT_COUNT(3), OUTPUT(VARIABLE), REPORT_COUNT(5), OUTPUT(CONSTANT),
        REPORT_ID(2),
        USAGE_PAGE(7), USAGE_MIN16(0x00, 0x01), USAGE_MAX16(0xff, 0x01), LOGICAL_MIN(0),
        LOGICAL_MAX16(0xff, 0x00), REPORT_SIZE(8), REPORT_COUNT(1), INPUT(ARRAY),
        USAGE32(7, 0x1e, 0), USAGE32(0x0c, 0x30, 0), LOGICAL_MIN(1), LOGICAL_MAX(2), INPUT(ARRAY),
        USAGE_PAGE(0x0c), USAGE_MIN(0), USAGE_MAX(0xff), LOGICAL_MIN(0), LOGICAL_MAX16(0xff, 0x00),
        INPUT(ARRAY),
        END_COLLECTION
    };
    struct model_hid kbd;
    struct tendril_hc *hc = start_desc(&kbd, desc, sizeof(desc), &all);
    static const uint8_t shift_a[] = { 1, TENDRIL_HID_MOD_LSHIFT, 0x04, 0, 0 };
    static const uint8_t wide_one[] = { 2, 0x50, 1, 0 };
    static const uint8_t control[] = { 2, 0, 2, 0 };
    send(hc, &kbd, shift_a, sizeof(shift_a));
    CHECK(seen.presses == 2 && seen.down[0x04] && seen.down[0xe1]);
    send(hc, &kbd, wide_one, sizeof(wide_one));
    CHECK(seen.presses == 3 && seen.down[0x1e] && seen.down[0x04] && seen.down[0xe1]);
    CHECK(seen.modifiers == TENDRIL_HID_MOD_LSHIFT);
    send(hc, &kbd, control, sizeof(control));
    CHECK(!seen.down[0x1e] && held(CONSUMER(0x30)));
    unplug(hc);
    CHECK(seen.num_controls == 0 && !seen.down[0xe1] && !seen.down[0x04]);
}

// Apple ISO keyboards swap two keys, which are swapped back.
static void apple_iso(void) {
    struct model_hid kbd;
    model_hid_init(
        &kbd, model_hid_keyboard_desc, model_hid_keyboard_desc_size, 1, TENDRIL_SPEED_FULL
    );
    // Apple Fountain ISO
    set_ids(&kbd, 0x05ac, 0x020f);
    struct tendril_hc *hc = start(&kbd, &all);
    static const uint8_t grave[8] = { 0, 0, 0x35 };
    static const uint8_t backslash[8] = { 0, 0, 0x64 };
    static const uint8_t a[8] = { TENDRIL_HID_MOD_RALT, 0, 0x04 };
    send(hc, &kbd, grave, sizeof(grave));
    CHECK(seen.down[0x64] && !seen.down[0x35]);
    send(hc, &kbd, backslash, sizeof(backslash));
    CHECK(seen.down[0x35] && !seen.down[0x64]);
    send(hc, &kbd, a, sizeof(a));
    CHECK(seen.down[0x04] && seen.down[0xe6] && !seen.down[0x35]);
    unplug(hc);
}

// Without callbacks for them, keys, buttons, and contacts are kept track of
// all the same, and let go of when the device goes.
static void without_callbacks(void) {
    struct model_hid kbd;
    struct tendril_hc *hc = keyboard(&kbd, &quiet);
    static const uint8_t a[8] = { 0, 0, 0x04 };
    static const uint8_t b[8] = { 0, 0, 0x05 };
    send(hc, &kbd, a, sizeof(a));
    send(hc, &kbd, b, sizeof(b));
    unplug(hc);

    struct model_hid m;
    model_hid_init(&m, model_hid_mouse_desc, model_hid_mouse_desc_size, 2, TENDRIL_SPEED_LOW);
    hc = start(&m, &quiet);
    static const uint8_t click[] = { 0x01, 1, 1, 0 };
    send(hc, &m, click, sizeof(click));
    unplug(hc);

    static const uint8_t bare_pen_desc[] = {
        USAGE_PAGE(0x0d), USAGE(2), COLLECTION(APPLICATION),
        USAGE(0x42), USAGE(0x32), LOGICAL_MIN(0), LOGICAL_MAX(1), REPORT_SIZE(1),
        REPORT_COUNT(2), INPUT(VARIABLE), REPORT_COUNT(6), INPUT(CONSTANT),
        USAGE_PAGE(1), USAGE(0x30), USAGE(0x31), LOGICAL_MAX(100), REPORT_SIZE(8),
        REPORT_COUNT(2), INPUT(VARIABLE),
        END_COLLECTION
    };

    static const uint8_t touch[] = { 0x03, 10, 20 };
    hc = start_desc(&m, bare_pen_desc, sizeof(bare_pen_desc), &quiet);
    send(hc, &m, touch, sizeof(touch));
    unplug(hc);
}

// Game controllers, whose sticks and buttons are no pointer's, and whose
// keyboard usages and controls are no keys or controls, beside a mouse and a
// keyboard.
static void game_controllers(void) {
    static const uint8_t desc[] = {
        // Joystick
        USAGE_PAGE(1), USAGE(4), COLLECTION(APPLICATION), REPORT_ID(1),
        USAGE(0x30), USAGE(0x31), LOGICAL_MIN(0x81), LOGICAL_MAX(0x7f), REPORT_SIZE(8),
        REPORT_COUNT(2), INPUT(VARIABLE),
        END_COLLECTION,
        // Gamepad
        USAGE(5), COLLECTION(APPLICATION), REPORT_ID(2),
        USAGE_PAGE(9), USAGE_MIN(1), USAGE_MAX(8), LOGICAL_MIN(0), LOGICAL_MAX(1),
        REPORT_SIZE(1), REPORT_COUNT(8), INPUT(VARIABLE),
        USAGE_PAGE(7), USAGE(4), USAGE(5), REPORT_COUNT(2), INPUT(VARIABLE),
        REPORT_COUNT(6), INPUT(CONSTANT),
        USAGE_PAGE(0x0c), USAGE(0xe9), REPORT_COUNT(1), INPUT(VARIABLE),
        REPORT_COUNT(7), INPUT(CONSTANT),
        END_COLLECTION,
        // Multi-axis Controller
        USAGE_PAGE(1), USAGE(8), COLLECTION(APPLICATION), REPORT_ID(3),
        USAGE(0x30), LOGICAL_MIN(0x81), LOGICAL_MAX(0x7f), REPORT_SIZE(8), REPORT_COUNT(1),
        INPUT(RELATIVE),
        END_COLLECTION,
        // Flight Simulation Device
        USAGE_PAGE(2), USAGE(1), COLLECTION(APPLICATION), REPORT_ID(4),
        USAGE(0xbb), LOGICAL_MIN(0), LOGICAL_MAX(0x7f), INPUT(VARIABLE),
        END_COLLECTION,
        // 3D Game Controller
        USAGE_PAGE(5), USAGE(1), COLLECTION(APPLICATION), REPORT_ID(5),
        USAGE(0x20), INPUT(VARIABLE),
        END_COLLECTION,
        // Mouse
        USAGE_PAGE(1), USAGE(2), COLLECTION(APPLICATION), REPORT_ID(6),
        USAGE_PAGE(9), USAGE(1), LOGICAL_MIN(0), LOGICAL_MAX(1), REPORT_SIZE(8),
        REPORT_COUNT(1), INPUT(VARIABLE),
        USAGE_PAGE(1), USAGE(0x30), LOGICAL_MIN(0x81), LOGICAL_MAX(0x7f), INPUT(RELATIVE),
        END_COLLECTION,
        // Keyboard
        USAGE(6), COLLECTION(APPLICATION), REPORT_ID(7),
        USAGE_PAGE(7), USAGE_MIN(0xe0), USAGE_MAX(0xe7), LOGICAL_MIN(0), LOGICAL_MAX(1),
        REPORT_SIZE(1), REPORT_COUNT(8), INPUT(VARIABLE),
        END_COLLECTION
    };
    struct model_hid m;
    struct tendril_hc *hc = start_desc(&m, desc, sizeof(desc), &all);
    CHECK(kinds() == (TENDRIL_HID_GAMEPAD | TENDRIL_HID_MOUSE | TENDRIL_HID_KEYBOARD));
    static const uint8_t joystick[] = { 1, 10, 10 };
    static const uint8_t gamepad[] = { 2, 0xff, 0x03, 0x01 };
    static const uint8_t axes[] = { 3, 5 };
    static const uint8_t simulation[] = { 4, 9 };
    static const uint8_t game[] = { 5, 9 };
    send(hc, &m, joystick, sizeof(joystick));
    send(hc, &m, gamepad, sizeof(gamepad));
    send(hc, &m, axes, sizeof(axes));
    send(hc, &m, simulation, sizeof(simulation));
    send(hc, &m, game, sizeof(game));
    CHECK(seen.reports == 5 && seen.presses == 0 && seen.pointers == 0);
    CHECK(seen.control_presses == 0);
    static const uint8_t mouse[] = { 6, 1, 3 };
    static const uint8_t keys[] = { 7, TENDRIL_HID_MOD_LCTRL };
    send(hc, &m, mouse, sizeof(mouse));
    send(hc, &m, keys, sizeof(keys));
    CHECK(seen.pointers == 1 && seen.dx == 3 && seen.pointer.buttons == 1);
    CHECK(seen.presses == 1 && seen.down[0xe0]);
    unplug(hc);
}

// A mouse: buttons, those past 32 left out, axes and wheels relative, and
// wheels absolute, which scroll nothing.
static void relative_pointer(void) {
    static const uint8_t desc[] = {
        USAGE_PAGE(1), USAGE(2), COLLECTION(APPLICATION), REPORT_ID(1),
        USAGE(1), COLLECTION(PHYSICAL),
        USAGE_PAGE(9), USAGE_MIN(1), USAGE_MAX(5), LOGICAL_MIN(0), LOGICAL_MAX(1),
        REPORT_SIZE(1), REPORT_COUNT(5), INPUT(VARIABLE),
        USAGE(33), REPORT_COUNT(1), INPUT(VARIABLE), REPORT_COUNT(2), INPUT(CONSTANT),
        USAGE_PAGE(1), USAGE(0x30), USAGE(0x31), USAGE(0x38), LOGICAL_MIN(0x81),
        LOGICAL_MAX(0x7f), REPORT_SIZE(8), REPORT_COUNT(3), INPUT(RELATIVE),
        USAGE_PAGE(0x0c), USAGE16(0x38, 0x02), REPORT_COUNT(1), INPUT(RELATIVE),
        USAGE_PAGE(1), USAGE(0x38), INPUT(VARIABLE), USAGE_PAGE(0x0c), USAGE16(0x38, 0x02),
        INPUT(VARIABLE),
        USAGE_PAGE(1), USAGE(0x32), INPUT(RELATIVE),
        END_COLLECTION,
        // A report of no pointer's.
        REPORT_ID(2), USAGE_PAGE(0x0c), USAGE_MIN(0), USAGE_MAX(0xff), LOGICAL_MIN(0),
        LOGICAL_MAX16(0xff, 0x00), REPORT_SIZE(8), REPORT_COUNT(1), INPUT(ARRAY),
        END_COLLECTION
    };
    struct model_hid m;
    struct tendril_hc *hc = start_desc(&m, desc, sizeof(desc), &all);
    CHECK(kinds() == TENDRIL_HID_MOUSE);
    static const uint8_t move[] = { 1, 0x21, 5, 0xfd, 1, 0xff, 7, 7, 3 };
    static const uint8_t button2[] = { 1, 0x02, 0, 0, 0, 0, 0, 0, 0 };
    static const uint8_t control[] = { 2, 0xe9 };
    send(hc, &m, move, sizeof(move));
    CHECK(seen.pointers == 1 && seen.dx == 5 && seen.dy == -3 && seen.wheel == 1);
    CHECK(seen.pan == -1 && seen.pointer.buttons == 1 && !seen.pointer.absolute);
    send(hc, &m, button2, sizeof(button2));
    CHECK(seen.pointers == 2 && seen.pointer.buttons == 2);
    send(hc, &m, control, sizeof(control));
    CHECK(seen.pointers == 2);
    unplug(hc);
    CHECK(seen.pointers == 3 && seen.pointer.buttons == 0);
}

// Relative elements of a report that sum past the range of an event's axis
// give its limit.
static void relative_sums(void) {
    static const uint8_t desc[] = {
        USAGE_PAGE(1), USAGE(2), COLLECTION(APPLICATION),
        // Logical Minimum and Maximum of 4 bytes: INT32_MIN and INT32_MAX.
        USAGE(0x30), USAGE(0x30), 0x17, 0x00, 0x00, 0x00, 0x80, 0x27, 0xff, 0xff, 0xff, 0x7f,
        REPORT_SIZE(32), REPORT_COUNT(2), INPUT(RELATIVE),
        END_COLLECTION
    };
    struct model_hid m;
    struct tendril_hc *hc = start_desc(&m, desc, sizeof(desc), &all);
    static const uint8_t right[] = { 0xff, 0xff, 0xff, 0x7f, 0xff, 0xff, 0xff, 0x7f };
    static const uint8_t left[] = { 0x00, 0x00, 0x00, 0x80, 0x00, 0x00, 0x00, 0x80 };
    send(hc, &m, right, sizeof(right));
    CHECK(seen.pointers == 1 && seen.pointer.dx == INT32_MAX);
    send(hc, &m, left, sizeof(left));
    CHECK(seen.pointers == 2 && seen.pointer.dx == INT32_MIN);
    unplug(hc);
}

// An absolute pointer: its buttons in an array, beside an array of other
// usages, and an axis in its null state left as it was.
static void absolute_pointer(void) {
    static const uint8_t desc[] = {
        USAGE_PAGE(1), USAGE(1), COLLECTION(APPLICATION),
        USAGE_PAGE(9), USAGE_MIN(1), USAGE_MAX(3), LOGICAL_MIN(1), LOGICAL_MAX(3),
        REPORT_SIZE(2), REPORT_COUNT(2), INPUT(ARRAY),
        USAGE_PAGE(1), USAGE(0x3d), USAGE(0x3e), LOGICAL_MIN(1), LOGICAL_MAX(2), INPUT(ARRAY),
        USAGE(0x30), USAGE(0x31), LOGICAL_MIN(1), LOGICAL_MAX16(0xff, 0x0f), REPORT_SIZE(16),
        INPUT(VARIABLE | NULL_STATE),
        END_COLLECTION
    };
    struct model_hid m;
    struct tendril_hc *hc = start_desc(&m, desc, sizeof(desc), &all);
    CHECK(kinds() == TENDRIL_HID_ABSOLUTE);
    static const uint8_t at[] = { 0x01, 100, 0, 200, 0 };
    static const uint8_t null_x[] = { 0x00, 0xff, 0xff, 0x2c, 0x01 };
    static const uint8_t null_both[] = { 0x01, 0, 0, 0, 0 };
    send(hc, &m, at, sizeof(at));
    CHECK(seen.pointers == 1 && seen.pointer.absolute && seen.pointer.buttons == 1);
    CHECK(seen.pointer.x == 100 && seen.pointer.y == 200);
    CHECK(seen.pointer.x_min == 1 && seen.pointer.x_max == 4095 && seen.pointer.y_max == 4095);
    send(hc, &m, null_x, sizeof(null_x));
    CHECK(seen.pointer.x == 100 && seen.pointer.y == 300 && seen.pointer.buttons == 0);
    send(hc, &m, null_both, sizeof(null_both));
    CHECK(seen.pointer.x == 100 && seen.pointer.y == 300 && seen.pointer.buttons == 1);
    unplug(hc);
}

static const uint8_t vendor_mouse_desc[] = {
    USAGE_PAGE(1), USAGE(2), COLLECTION(APPLICATION),
    USAGE_PAGE16(0x00, 0xff), USAGE(1), USAGE(2), USAGE(3), LOGICAL_MIN(0), LOGICAL_MAX(1),
    REPORT_SIZE(1), REPORT_COUNT(3), INPUT(VARIABLE), REPORT_COUNT(5), INPUT(CONSTANT),
    USAGE_MIN(0), USAGE_MAX(3), LOGICAL_MIN(0), LOGICAL_MAX(3), REPORT_SIZE(8),
    REPORT_COUNT(1), INPUT(ARRAY),
    USAGE(5), USAGE(1), USAGE(2), LOGICAL_MIN(1), LOGICAL_MAX(3), INPUT(ARRAY),
    USAGE_PAGE(1), USAGE(0x30), USAGE(0x31), LOGICAL_MIN(0x81), LOGICAL_MAX(0x7f),
    REPORT_COUNT(2), INPUT(RELATIVE),
    END_COLLECTION
};

// A mouse whose buttons are on the first vendor-defined page: Vendor 1 and 2
// are buttons 2 and 3 where the device has the quirk, and nothing otherwise.
static void vendor_buttons(void) {
    struct model_hid m;
    model_hid_init(&m, vendor_mouse_desc, sizeof(vendor_mouse_desc), 0, TENDRIL_SPEED_FULL);
    // Kensington Slimblade
    set_ids(&m, 0x047d, 0x2041);
    struct tendril_hc *hc = start(&m, &all);
    static const uint8_t vendor1[] = { 0x01, 0, 0, 0, 0 };
    static const uint8_t vendor2[] = { 0x02, 0, 0, 0, 0 };
    static const uint8_t arrays[] = { 0x04, 2, 1, 0, 0 };
    static const uint8_t list[] = { 0x00, 0, 2, 0, 0 };
    send(hc, &m, vendor1, sizeof(vendor1));
    CHECK(seen.pointer.buttons == 0x02);
    send(hc, &m, vendor2, sizeof(vendor2));
    CHECK(seen.pointer.buttons == 0x04);
    send(hc, &m, arrays, sizeof(arrays));
    CHECK(seen.pointer.buttons == 0x04);
    send(hc, &m, list, sizeof(list));
    CHECK(seen.pointer.buttons == 0x02 && seen.pointers == 4);
    unplug(hc);

    hc = start_desc(&m, vendor_mouse_desc, sizeof(vendor_mouse_desc), &all);
    send(hc, &m, arrays, sizeof(arrays));
    CHECK(seen.pointers == 1 && seen.pointer.buttons == 0);
    unplug(hc);
}

// Buttons in arrays over ranges wider and narrower than the buttons an event
// holds.
static void button_arrays(void) {
    static const uint8_t desc[] = {
        USAGE_PAGE(1), USAGE(2), COLLECTION(APPLICATION),
        USAGE_PAGE(9), USAGE_MIN(0), USAGE_MAX(40), LOGICAL_MIN(0), LOGICAL_MAX(40),
        REPORT_SIZE(8), REPORT_COUNT(1), INPUT(ARRAY),
        USAGE_MIN(2), USAGE_MAX(3), LOGICAL_MIN(2), LOGICAL_MAX(3), INPUT(ARRAY),
        USAGE_PAGE(1), USAGE(0x30), USAGE(0x31), LOGICAL_MIN(0x81), LOGICAL_MAX(0x7f),
        REPORT_COUNT(2), INPUT(RELATIVE),
        END_COLLECTION
    };
    struct model_hid m;
    struct tendril_hc *hc = start_desc(&m, desc, sizeof(desc), &all);
    static const uint8_t first[] = { 33, 2, 0, 0 };
    static const uint8_t second[] = { 32, 3, 0, 0 };
    static const uint8_t third[] = { 5, 0, 0, 0 };
    send(hc, &m, first, sizeof(first));
    CHECK(seen.pointer.buttons == 0x02);
    send(hc, &m, second, sizeof(second));
    CHECK(seen.pointer.buttons == (0x80000000 | 0x04));
    send(hc, &m, third, sizeof(third));
    CHECK(seen.pointer.buttons == 0x10);
    unplug(hc);
}

// Consumer and system controls

static const uint8_t controls_desc[] = {
    USAGE_PAGE(0x0c), USAGE(1), COLLECTION(APPLICATION), REPORT_ID(1),
    USAGE_MIN(0xe0), USAGE_MAX(0xef), LOGICAL_MIN(1), LOGICAL_MAX(16), REPORT_SIZE(8),
    REPORT_COUNT(2), INPUT(ARRAY),
    USAGE(0xcd), USAGE16(0x83, 0x01), LOGICAL_MIN(0), LOGICAL_MAX(1), REPORT_SIZE(1),
    REPORT_COUNT(2), INPUT(VARIABLE),
    USAGE(0xb6), REPORT_SIZE(2), REPORT_COUNT(1), INPUT(VARIABLE | NULL_STATE),
    // A linear control, padding, and an output report.
    USAGE(0xe0), LOGICAL_MAX(15), REPORT_SIZE(4), INPUT(VARIABLE),
    REPORT_SIZE(8), INPUT(CONSTANT), USAGE(0xe2), LOGICAL_MAX(1), OUTPUT(VARIABLE),
    REPORT_ID(3),
    // More on-off controls than are kept track of.
    USAGE_MIN(0x30), USAGE_MAX(0x43), LOGICAL_MAX(1), REPORT_SIZE(1), REPORT_COUNT(20),
    INPUT(VARIABLE), REPORT_COUNT(4), INPUT(CONSTANT),
    END_COLLECTION,
    USAGE_PAGE(1), USAGE(0x80), COLLECTION(APPLICATION), REPORT_ID(2),
    USAGE(0x82), USAGE(0x9b), USAGE(0xb5), USAGE(0xc7), USAGE(0xe1), USAGE(0x90),
    LOGICAL_MIN(1), LOGICAL_MAX(7), REPORT_SIZE(8), REPORT_COUNT(2), INPUT(ARRAY),
    END_COLLECTION,
    // A gamepad's button in report 1.
    USAGE(5), COLLECTION(APPLICATION), REPORT_ID(1),
    USAGE_PAGE(0x0c), USAGE(0xe9), LOGICAL_MIN(0), LOGICAL_MAX(1), REPORT_SIZE(8),
    REPORT_COUNT(1), INPUT(VARIABLE),
    END_COLLECTION
};

// Consumer controls from arrays and on-off fields, linear ones left out, and
// System controls; a report releases only the controls it could report.
static void controls(void) {
    struct model_hid m;
    struct tendril_hc *hc = start_desc(&m, controls_desc, sizeof(controls_desc), &all);
    CHECK(kinds() == (TENDRIL_HID_CONSUMER | TENDRIL_HID_SYSTEM | TENDRIL_HID_GAMEPAD));
    static const uint8_t first[] = { 1, 10, 3, 0x03 | 1 << 2 | 5 << 4, 0, 1 };
    static const uint8_t second[] = { 1, 3, 3, 3 << 2, 0, 1 };
    static const uint8_t sleep[] = { 2, 1, 6 };
    static const uint8_t none[] = { 1, 0, 0, 0, 0, 0 };
    static const uint8_t others[] = { 2, 2, 3 };
    static const uint8_t more[] = { 2, 4, 5 };
    static const uint8_t past[] = { 2, 7, 0 };
    send(hc, &m, first, sizeof(first));
    CHECK(seen.control_presses == 5 && held(CONSUMER(0xe9)) && held(CONSUMER(0xe2)));
    CHECK(held(CONSUMER(0xcd)) && held(CONSUMER(0x183)) && held(CONSUMER(0xb6)));
    CHECK(!held(CONSUMER(0xe0)));
    send(hc, &m, second, sizeof(second));
    CHECK(seen.control_releases == 3 && seen.num_controls == 2);
    CHECK(held(CONSUMER(0xe2)) && held(CONSUMER(0xb6)));
    send(hc, &m, sleep, sizeof(sleep));
    CHECK(seen.control_presses == 6 && held(GD(0x82)) && !held(GD(0x90)));
    send(hc, &m, none, sizeof(none));
    CHECK(seen.num_controls == 1 && held(GD(0x82)));
    send(hc, &m, others, sizeof(others));
    CHECK(seen.num_controls == 2 && held(GD(0x9b)) && held(GD(0xb5)));
    send(hc, &m, more, sizeof(more));
    CHECK(seen.num_controls == 2 && held(GD(0xc7)) && held(GD(0xe1)));
    send(hc, &m, past, sizeof(past));
    CHECK(seen.num_controls == 0);
    unplug(hc);
}

// No more controls are held than are kept track of, and those held are let go
// of when the device goes.
static void many_controls(void) {
    struct model_hid m;
    struct tendril_hc *hc = start_desc(&m, controls_desc, sizeof(controls_desc), &all);
    static const uint8_t sleep[] = { 2, 1, 0 };
    static const uint8_t all_on[] = { 3, 0xff, 0xff, 0x0f };
    static const uint8_t all_off[] = { 3, 0, 0, 0 };
    send(hc, &m, sleep, sizeof(sleep));
    send(hc, &m, all_on, sizeof(all_on));
    CHECK(seen.num_controls == 16 && held(GD(0x82)));
    send(hc, &m, all_off, sizeof(all_off));
    CHECK(seen.num_controls == 1 && seen.control_releases == 15);
    send(hc, &m, all_on, sizeof(all_on));
    unplug(hc);
    CHECK(seen.num_controls == 0 && seen.control_releases == 31);
}

// The controller that the callbacks below unplug the device from, polling it,
// nested, at the first key or control going down, or up, as `unplug_on_press`
// says.
static struct tendril_hc *unplug_hc;
static bool unplug_on_press;

static void unplug_now(bool pressed) {
    struct tendril_hc *hc = unplug_hc;
    if (hc == NULL || pressed != unplug_on_press) {
        return;
    }
    unplug_hc = NULL;
    fake_hc_plug(hc, 1, NULL);
    for (size_t i = 0; i < 4; i++) {
        (void)tendril_hc_poll(hc);
    }
}

static void on_key_unplug(struct tendril_hid *hid, uint16_t key, bool pressed, uint8_t modifiers) {
    on_key(hid, key, pressed, modifiers);
    unplug_now(pressed);
}

static void on_control_unplug(struct tendril_hid *hid, uint32_t usage, bool pressed) {
    on_control(hid, usage, pressed);
    unplug_now(pressed);
}

static const struct tendril_hid_callbacks unplugging = {
    .attach = on_attach,
    .detach = on_detach,
    .key = on_key_unplug,
    .control = on_control_unplug
};

// A device unplugged from within the callback of a key or a control going down
// or up reports nothing more of the report, and those still held go up as it
// detaches.
static void unplug_in_input_callbacks(void) {
    static const uint8_t two_keys[] = { 0, 0, 0x04, 0x05, 0, 0, 0, 0 };
    static const uint8_t no_keys[8] = { 0 };
    static const uint8_t first[] = { 1, 10, 3, 0x03 | 1 << 2 | 5 << 4, 0, 1 };
    static const uint8_t second[] = { 1, 3, 3, 3 << 2, 0, 1 };
    for (size_t way = 0; way < 4; way++) {
        struct model_hid m;
        struct tendril_hc *hc;
        unplug_hc = NULL;
        unplug_on_press = way % 2 == 0;
        if (way < 2) {
            hc = keyboard(&m, &unplugging);
            unplug_hc = way == 0 ? hc : NULL;
            send(hc, &m, two_keys, sizeof(two_keys));
            unplug_hc = hc;
            send(hc, &m, no_keys, sizeof(no_keys));
            CHECK(seen.presses == way + 1 && seen.releases == way + 1);
        } else {
            hc = start_desc(&m, controls_desc, sizeof(controls_desc), &unplugging);
            unplug_hc = way == 2 ? hc : NULL;
            send(hc, &m, first, sizeof(first));
            unplug_hc = hc;
            send(hc, &m, second, sizeof(second));
            CHECK(seen.control_presses == (way == 2 ? 1 : 5));
            CHECK(seen.control_releases == seen.control_presses);
        }
        CHECK(seen.detaches == 1);
        fake_hc_remove(hc);
    }
}

// What a HID interface is, from its applications.
static void classification(void) {
    static const uint8_t desc[] = {
        // Keypad
        USAGE_PAGE(1), USAGE(7), COLLECTION(APPLICATION), REPORT_ID(1),
        USAGE_PAGE(7), USAGE_MIN(0), USAGE_MAX(0x65), LOGICAL_MIN(0), LOGICAL_MAX(0x65),
        REPORT_SIZE(8), REPORT_COUNT(1), INPUT(ARRAY),
        END_COLLECTION,
        // A pointer of buttons alone, in an array.
        USAGE_PAGE(1), USAGE(1), COLLECTION(APPLICATION), REPORT_ID(2),
        USAGE_PAGE(9), USAGE_MIN(1), USAGE_MAX(3), LOGICAL_MIN(1), LOGICAL_MAX(3),
        INPUT(ARRAY),
        END_COLLECTION,
        // A mouse without axes.
        USAGE_PAGE(1), USAGE(2), COLLECTION(APPLICATION), REPORT_ID(3),
        USAGE(0x38), LOGICAL_MIN(0x81), LOGICAL_MAX(0x7f), INPUT(RELATIVE),
        END_COLLECTION,
        // Device Configuration, and a vendor's application.
        USAGE_PAGE(0x0d), USAGE(0x0e), COLLECTION(APPLICATION), REPORT_ID(4),
        USAGE(0x52), LOGICAL_MIN(0), LOGICAL_MAX(10), INPUT(VARIABLE),
        END_COLLECTION,
        USAGE_PAGE16(0x00, 0xff), USAGE(1), COLLECTION(APPLICATION), REPORT_ID(5),
        USAGE(1), INPUT(VARIABLE), OUTPUT(VARIABLE),
        END_COLLECTION
    };
    struct model_hid m;
    struct tendril_hc *hc = start_desc(&m, desc, sizeof(desc), &all);
    CHECK(kinds() == TENDRIL_HID_KEYBOARD);
    static const uint8_t key[] = { 1, 0x04 };
    static const uint8_t vendor[] = { 5, 0x04 };
    send(hc, &m, key, sizeof(key));
    send(hc, &m, vendor, sizeof(vendor));
    CHECK(seen.presses == 1 && seen.reports == 2);
    unplug(hc);
}

// Digitisers

#define C_TIP TENDRIL_HID_CONTACT_TIP
#define C_IN_RANGE TENDRIL_HID_CONTACT_IN_RANGE
#define C_CONFIDENT TENDRIL_HID_CONTACT_CONFIDENT
#define C_POSITION TENDRIL_HID_CONTACT_POSITION
#define C_PRESSURE TENDRIL_HID_CONTACT_PRESSURE

// A finger of a touch pad or a touch screen: Touch Valid and Tip Switch, then
// Contact Identifier, X, and Y, in 6 bytes.
#define FINGER \
    USAGE_PAGE(0x0d), USAGE(0x22), COLLECTION(LOGICAL), \
    USAGE(0x47), USAGE(0x42), LOGICAL_MIN(0), LOGICAL_MAX(1), REPORT_SIZE(1), REPORT_COUNT(2), \
    INPUT(VARIABLE), REPORT_COUNT(6), INPUT(CONSTANT), \
    USAGE(0x51), LOGICAL_MAX(15), REPORT_SIZE(8), REPORT_COUNT(1), INPUT(VARIABLE), \
    USAGE_PAGE(1), USAGE(0x30), USAGE(0x31), LOGICAL_MAX16(0xe8, 0x03), REPORT_SIZE(16), \
    REPORT_COUNT(2), INPUT(VARIABLE), \
    END_COLLECTION

// A pen: Tip Switch, Barrel Switch, Secondary Barrel Switch, Eraser, Invert,
// and In Range, then 16-bit X, Y, and Tip Pressure, in 7 bytes.
#define PEN \
    USAGE_PAGE(0x0d), USAGE(0x20), COLLECTION(PHYSICAL), \
    USAGE(0x42), USAGE(0x44), USAGE(0x5a), USAGE(0x45), USAGE(0x3c), USAGE(0x32), \
    LOGICAL_MIN(0), LOGICAL_MAX(1), REPORT_SIZE(1), REPORT_COUNT(6), INPUT(VARIABLE), \
    REPORT_COUNT(2), INPUT(CONSTANT), \
    USAGE_PAGE(1), USAGE(0x30), USAGE(0x31), LOGICAL_MAX16(0xff, 0x7f), REPORT_SIZE(16), \
    REPORT_COUNT(2), INPUT(VARIABLE), \
    USAGE_PAGE(0x0d), USAGE(0x30), LOGICAL_MAX16(0xff, 0x03), REPORT_COUNT(1), INPUT(VARIABLE), \
    END_COLLECTION

static const uint8_t pen_desc[] = {
    USAGE_PAGE(0x0d), USAGE(2), COLLECTION(APPLICATION), REPORT_ID(1), PEN, END_COLLECTION
};

// A pen's contact, with every switch and its position and pressure.
static void pen(void) {
    struct model_hid m;
    struct tendril_hc *hc = start_desc(&m, pen_desc, sizeof(pen_desc), &all);
    CHECK(kinds() == (TENDRIL_HID_DIGITISER | TENDRIL_HID_ABSOLUTE));
    static const uint8_t away[] = { 1, 0x00, 0, 0, 0, 0, 0, 0 };
    static const uint8_t everything[] = { 1, 0x3f, 100, 0, 200, 0, 50, 0 };
    static const uint8_t tip_only[] = { 1, 0x01, 100, 0, 200, 0, 50, 0 };
    send(hc, &m, away, sizeof(away));
    CHECK(seen.digitiser_events == 1 && seen.num_contacts == 1);
    send(hc, &m, everything, sizeof(everything));
    CHECK(seen.digitiser_events == 2 && seen.application == DIG(2) && seen.num_contacts == 1);
    const struct tendril_hid_contact *c = &seen.contacts[0];
    uint32_t switches = TENDRIL_HID_CONTACT_BARREL | TENDRIL_HID_CONTACT_SECONDARY_BARREL
                      | TENDRIL_HID_CONTACT_ERASER | TENDRIL_HID_CONTACT_INVERT;
    uint32_t flags = C_TIP | C_IN_RANGE | C_CONFIDENT | C_POSITION | C_PRESSURE | switches;
    CHECK(c->flags == flags && c->id == 0);
    CHECK(c->x == 100 && c->y == 200 && c->x_max == 0x7fff && c->y_max == 0x7fff);
    CHECK(c->pressure == 50 && c->pressure_max == 1023);
    send(hc, &m, tip_only, sizeof(tip_only));
    flags = C_TIP | C_CONFIDENT | C_POSITION | C_PRESSURE;
    CHECK(seen.num_contacts == 1 && c->flags == flags);
    unplug(hc);
    CHECK(seen.digitiser_events == 4 && seen.num_contacts == 0);
}

// Without a digitiser callback, a pen points: its tip and barrel switches are
// buttons 1 to 3 while it is in range.
static void pen_pointer(void) {
    struct model_hid m;
    struct tendril_hc *hc = start_desc(&m, pen_desc, sizeof(pen_desc), &pointing);
    static const uint8_t down[] = { 1, 0x27, 100, 0, 200, 0, 50, 0 };
    static const uint8_t hover[] = { 1, 0x20, 150, 0, 250, 0, 0, 0 };
    static const uint8_t away[] = { 1, 0x00, 150, 0, 250, 0, 0, 0 };
    send(hc, &m, down, sizeof(down));
    CHECK(seen.pointers == 1 && seen.pointer.absolute && seen.pointer.buttons == 7);
    CHECK(seen.pointer.x == 100 && seen.pointer.y == 200 && seen.pointer.x_max == 0x7fff);
    send(hc, &m, hover, sizeof(hover));
    CHECK(seen.pointers == 2 && seen.pointer.x == 150 && seen.pointer.buttons == 0);
    send(hc, &m, away, sizeof(away));
    CHECK(seen.pointers == 3 && !seen.pointer.absolute && seen.pointer.buttons == 0);
    unplug(hc);
}

static const uint8_t touch_pad_desc[] = {
    USAGE_PAGE(0x0d), USAGE(5), COLLECTION(APPLICATION), REPORT_ID(1),
    FINGER, FINGER,
    USAGE_PAGE(0x0d), USAGE(0x54), LOGICAL_MAX(5), REPORT_SIZE(8), REPORT_COUNT(1),
    INPUT(VARIABLE),
    USAGE_PAGE(9), USAGE(1), LOGICAL_MAX(1), REPORT_SIZE(1), INPUT(VARIABLE), REPORT_COUNT(7),
    INPUT(CONSTANT),
    END_COLLECTION,
    USAGE_PAGE(0x0d), USAGE(0x0e), COLLECTION(APPLICATION),
    REPORT_ID(3), USAGE(0x22), COLLECTION(LOGICAL),
    USAGE(0x52), USAGE(0x53), LOGICAL_MAX(10), REPORT_SIZE(8), REPORT_COUNT(2), FEATURE(VARIABLE),
    END_COLLECTION,
    REPORT_ID(4), USAGE(0x22), COLLECTION(PHYSICAL),
    USAGE(0x58), USAGE(0x57), LOGICAL_MAX(1), REPORT_SIZE(1), REPORT_COUNT(2), FEATURE(VARIABLE),
    REPORT_COUNT(6), FEATURE(CONSTANT),
    END_COLLECTION,
    END_COLLECTION
};

// The feature reports SET_REPORT gave the model, in order.
#define MAX_SETS 8
#define SET_ROOM 8

static uint8_t sets[MAX_SETS][SET_ROOM];
static size_t set_sizes[MAX_SETS];
static size_t num_sets;
// The model's answers to GET_REPORT, with get_data where it gives data, and to
// SET_REPORT; MODEL_HID_PASS for the model's own.
static int get_status;
static uint8_t get_data[SET_ROOM];
static size_t get_size;
static int set_status;

static int mode_hook(
    struct model_hid *hid,
    const struct model_setup *setup,
    uint8_t *data,
    size_t length,
    size_t *actual
) {
    (void)hid;
    if ((setup->request_type & TENDRIL_TYPE_MASK) != TENDRIL_TYPE_CLASS) {
        return MODEL_HID_PASS;
    }
    if (setup->request == TENDRIL_HID_REQ_SET_REPORT) {
        if (num_sets < MAX_SETS && set_status != MODEL_PENDING) {
            memcpy(sets[num_sets], data, length < SET_ROOM ? length : SET_ROOM);
            set_sizes[num_sets] = length;
            num_sets++;
        }
        return set_status;
    }
    if (setup->request != TENDRIL_HID_REQ_GET_REPORT || get_status == MODEL_HID_PASS) {
        return MODEL_HID_PASS;
    }
    if (get_status == TENDRIL_OK || get_status == TENDRIL_ERR_SHORT) {
        *actual = get_size < length ? get_size : length;
        memcpy(data, get_data, *actual);
    }
    return get_status;
}

static void hook_modes(struct model_hid *m) {
    num_sets = 0;
    get_status = MODEL_HID_PASS;
    set_status = MODEL_HID_PASS;
    m->control_hook = mode_hook;
}

static bool set_was(size_t i, const uint8_t *report, size_t size) {
    return i < num_sets && set_sizes[i] == size && memcmp(sets[i], report, size) == 0;
}

// A touch pad is put in its touch pad mode, its surface and button switches
// on, and reports its contacts, palms among them, and its button.
static void touch_pad(void) {
    struct model_hid m;
    model_hid_init(&m, touch_pad_desc, sizeof(touch_pad_desc), 0, TENDRIL_SPEED_FULL);
    hook_modes(&m);
    struct tendril_hc *hc = start(&m, &all);
    CHECK(kinds() == TENDRIL_HID_DIGITISER);
    static const uint8_t mode[] = { 3, 3, 0 };
    static const uint8_t switches[] = { 4, 0x03 };
    CHECK(num_sets == 2 && set_was(0, mode, sizeof(mode)));
    CHECK(set_was(1, switches, sizeof(switches)));
    static const uint8_t two[] = {
        1, 0x03, 4, 100, 0, 200, 0, 0x02, 5, 0x2c, 0x01, 0x90, 0x01, 2, 0x01
    };

    static const uint8_t none[15] = { 1 };
    send(hc, &m, two, sizeof(two));
    CHECK(seen.digitiser_events == 1 && seen.application == DIG(5) && seen.num_contacts == 2);
    CHECK(seen.dig_buttons == 1);
    CHECK(seen.contacts[0].id == 4 && seen.contacts[0].x == 100 && seen.contacts[0].y == 200);
    CHECK(seen.contacts[0].flags == (C_TIP | C_IN_RANGE | C_CONFIDENT | C_POSITION));
    CHECK(seen.contacts[1].id == 5 && seen.contacts[1].x == 300 && seen.contacts[1].y == 400);
    CHECK(seen.contacts[1].flags == (C_TIP | C_IN_RANGE | C_POSITION));
    send(hc, &m, none, sizeof(none));
    CHECK(seen.digitiser_events == 2 && seen.num_contacts == 0 && seen.dig_buttons == 0);
    unplug(hc);

    // Without a digitiser callback, a touch pad is left in its mode and points
    // through its mouse application only.
    model_hid_init(&m, touch_pad_desc, sizeof(touch_pad_desc), 0, TENDRIL_SPEED_FULL);
    hook_modes(&m);
    hc = start(&m, &pointing);
    CHECK(num_sets == 0);
    send(hc, &m, two, sizeof(two));
    CHECK(seen.pointers == 0);
    unplug(hc);
    CHECK(seen.pointers == 0);
}

// A touch screen report `fingers` contacts wide: `n` of them touching, with
// identifiers from `first`, and a Contact Count of `count`.
static size_t touch_report(uint8_t *r, size_t fingers, size_t n, size_t first, size_t count) {
    size_t len = 1 + fingers * 6 + 1;
    memset(r, 0, len);
    r[0] = 1;
    for (size_t i = 0; i < n; i++) {
        uint8_t *c = r + 1 + i * 6;
        c[0] = 1;
        c[1] = (uint8_t)(first + i);
    }
    r[len - 1] = (uint8_t)count;
    return len;
}

// A frame of more contacts than Contact Count goes up to keeps those it has
// room for, and a count of 0 with no frame going on is a frame of none.
static void touch_frames(void) {
    static uint8_t desc[512];
    size_t size = model_hid_touch_desc(desc, sizeof(desc), 2, 3);
    struct model_hid m;
    struct tendril_hc *hc = start_desc(&m, desc, size, &all);
    uint8_t r[16];
    send(hc, &m, r, touch_report(r, 2, 2, 100, 5));
    send(hc, &m, r, touch_report(r, 2, 2, 102, 0));
    CHECK(seen.digitiser_events == 0);
    send(hc, &m, r, touch_report(r, 2, 1, 104, 0));
    CHECK(seen.digitiser_events == 1 && seen.num_contacts == 3);
    CHECK(seen.contacts[0].id == 100 && seen.contacts[2].id == 102);
    send(hc, &m, r, touch_report(r, 2, 1, 105, 0));
    CHECK(seen.digitiser_events == 2 && seen.num_contacts == 0);
    unplug(hc);

    // One finger to a report, counted: no contacts are kept from one report to
    // the next.
    size = model_hid_touch_desc(desc, sizeof(desc), 1, 3);
    hc = start_desc(&m, desc, size, &all);
    send(hc, &m, r, touch_report(r, 1, 1, 7, 1));
    CHECK(seen.digitiser_events == 1 && seen.num_contacts == 1 && seen.contacts[0].id == 7);
    unplug(hc);
}

// A contact to a report, with Contact Identifier and no Contact Count: Tip
// Switch, Contact Identifier, X, and Y, in 6 bytes.
#define SERIAL_CONTACT(transducer, max_id) \
    USAGE_PAGE(0x0d), USAGE(transducer), COLLECTION(PHYSICAL), \
    USAGE(0x42), LOGICAL_MIN(0), LOGICAL_MAX(1), REPORT_SIZE(1), REPORT_COUNT(1), \
    INPUT(VARIABLE), REPORT_COUNT(7), INPUT(CONSTANT), \
    USAGE(0x51), LOGICAL_MAX(max_id), REPORT_SIZE(8), REPORT_COUNT(1), INPUT(VARIABLE), \
    USAGE_PAGE(1), USAGE(0x30), USAGE(0x31), LOGICAL_MAX16(0xe8, 0x03), REPORT_SIZE(16), \
    REPORT_COUNT(2), INPUT(VARIABLE), \
    END_COLLECTION

static void serial(
    struct tendril_hc *hc,
    struct model_hid *m,
    uint8_t id,
    bool tip,
    uint8_t contact
) {
    uint8_t r[] = { id, tip ? 1 : 0, contact, 10, 0, 20, 0 };
    send(hc, m, r, sizeof(r));
}

static bool event_of(uint32_t application, size_t count, uint32_t first_id) {
    return seen.application == application && seen.num_contacts == count
        && (count == 0 || seen.contacts[0].id == first_id);
}

static const uint8_t serial_desc[] = {
    USAGE_PAGE(0x0d), USAGE(4), COLLECTION(APPLICATION), REPORT_ID(1),
    SERIAL_CONTACT(0x22, 1), END_COLLECTION,
    USAGE_PAGE(0x0d), USAGE(2), COLLECTION(APPLICATION), REPORT_ID(2),
    SERIAL_CONTACT(0x20, 1), END_COLLECTION
};

// Two applications that give a contact to a report, kept track of together,
// with room for as many as Contact Identifier goes up to.
static void serial_tracking(void) {
    struct model_hid m;
    struct tendril_hc *hc = start_desc(&m, serial_desc, sizeof(serial_desc), &all);
    serial(hc, &m, 1, true, 0);
    CHECK(event_of(DIG(4), 1, 0));
    serial(hc, &m, 2, true, 0);
    CHECK(event_of(DIG(2), 1, 0));
    // No room for a third contact.
    serial(hc, &m, 1, true, 1);
    CHECK(event_of(DIG(4), 1, 0));
    serial(hc, &m, 1, false, 0);
    CHECK(event_of(DIG(4), 1, 0) && (seen.contacts[0].flags & C_TIP) == 0);
    serial(hc, &m, 1, true, 1);
    CHECK(event_of(DIG(4), 1, 1));
    serial(hc, &m, 2, false, 0);
    CHECK(event_of(DIG(2), 1, 0));
    serial(hc, &m, 1, false, 1);
    CHECK(event_of(DIG(4), 1, 1));
    serial(hc, &m, 2, true, 1);
    CHECK(event_of(DIG(2), 1, 1));
    unplug(hc);

    // Room for no more contacts than an event gives, however far Contact
    // Identifier goes, to which one of a negative range adds nothing.
    static const uint8_t wide[] = {
        USAGE_PAGE(0x0d), USAGE(4), COLLECTION(APPLICATION), REPORT_ID(1),
        USAGE(0x22), COLLECTION(LOGICAL),
        USAGE(0x42), LOGICAL_MIN(0), LOGICAL_MAX(1), REPORT_SIZE(8), REPORT_COUNT(1),
        INPUT(VARIABLE), USAGE(0x51), LOGICAL_MAX16(0xe8, 0x03), REPORT_SIZE(16), INPUT(VARIABLE),
        END_COLLECTION, END_COLLECTION,
        USAGE_PAGE(0x0d), USAGE(2), COLLECTION(APPLICATION), REPORT_ID(2),
        USAGE(0x20), COLLECTION(PHYSICAL),
        USAGE(0x42), LOGICAL_MIN(0), LOGICAL_MAX(1), REPORT_SIZE(8), REPORT_COUNT(1),
        INPUT(VARIABLE), USAGE(0x51), LOGICAL_MIN(0x80), LOGICAL_MAX(0xff), INPUT(VARIABLE),
        END_COLLECTION, END_COLLECTION,
        // Contacts outside any transducer, without identifiers.
        USAGE(3), COLLECTION(APPLICATION), REPORT_ID(3),
        USAGE(0x42), LOGICAL_MIN(0), LOGICAL_MAX(1), INPUT(VARIABLE),
        REPORT_ID(4), USAGE(0x42), INPUT(VARIABLE),
        END_COLLECTION
    };
    hc = start_desc(&m, wide, sizeof(wide), &all);
    static const uint8_t finger[] = { 1, 1, 0xe8, 0x03 };
    static const uint8_t stylus[] = { 2, 1, 0xff };
    send(hc, &m, finger, sizeof(finger));
    CHECK(event_of(DIG(4), 1, 1000));
    send(hc, &m, stylus, sizeof(stylus));
    CHECK(event_of(DIG(2), 1, 0xffffffff));
    static const uint8_t light_pen[] = { 4, 1 };
    send(hc, &m, light_pen, sizeof(light_pen));
    CHECK(event_of(DIG(3), 1, 0) && seen.contacts[0].flags == (C_TIP | C_IN_RANGE | C_CONFIDENT));
    unplug(hc);
}

// A contact left out of an application's reports while it gives others, its
// last report lost, is given as gone once it was missed for long enough.
static void silent_contacts(void) {
    struct model_hid m;
    struct tendril_hc *hc = start_desc(&m, serial_desc, sizeof(serial_desc), &all);
    serial(hc, &m, 1, true, 0);
    serial(hc, &m, 1, true, 1);
    CHECK(event_of(DIG(4), 2, 0) && (seen.contacts[0].flags & C_TIP) != 0);
    bool gone = false;
    for (size_t i = 0; i < 15; i++) {
        serial(hc, &m, 1, true, 1);
        gone = gone || (seen.num_contacts == 2 && (seen.contacts[0].flags & C_TIP) == 0);
    }
    CHECK(gone && event_of(DIG(4), 1, 1));
    unplug(hc);
}

// More transducers in a report than an event gives contacts for.
static void many_transducers(void) {
    static uint8_t desc[4096];
    static const uint8_t head[] = {
        USAGE_PAGE(0x0d), USAGE(4), COLLECTION(APPLICATION), LOGICAL_MIN(0), LOGICAL_MAX(1),
        REPORT_SIZE(1), REPORT_COUNT(1)
    };
    static const uint8_t transducer[] = {
        USAGE(0x22), COLLECTION(LOGICAL), USAGE(0x42), INPUT(VARIABLE), END_COLLECTION
    };
    static const uint8_t tail[] = {
        REPORT_COUNT(7), INPUT(CONSTANT), USAGE(0x54), LOGICAL_MAX16(0xe8, 0x03), REPORT_SIZE(16),
        REPORT_COUNT(1), INPUT(VARIABLE), END_COLLECTION
    };
    size_t n = 0;
    memcpy(desc, head, sizeof(head));
    n += sizeof(head);
    for (size_t i = 0; i < TENDRIL_HID_MAX_CONTACTS + 1; i++) {
        memcpy(desc + n, transducer, sizeof(transducer));
        n += sizeof(transducer);
    }
    memcpy(desc + n, tail, sizeof(tail));
    n += sizeof(tail);
    struct model_hid m;
    struct tendril_hc *hc = start_desc(&m, desc, n, &all);
    uint8_t r[35];
    memset(r, 0xff, 32);
    r[32] = 0x01;
    r[33] = 0x00;
    r[34] = 0x01;
    send(hc, &m, r, sizeof(r));
    CHECK(seen.digitiser_events == 1 && seen.num_contacts == TENDRIL_HID_MAX_CONTACTS);
    CHECK(seen.contacts[255].id == 255);
    CHECK(seen.contacts[255].flags == (C_TIP | C_IN_RANGE | C_CONFIDENT));
    unplug(hc);
}

// A digitiser application of one transducer, `kind`, with Tip Switch and In
// Range, in report `id`.
#define ONE_TRANSDUCER(application, kind, id) \
    USAGE_PAGE(0x0d), USAGE(application), COLLECTION(APPLICATION), REPORT_ID(id), \
    USAGE(kind), COLLECTION(PHYSICAL), USAGE(0x42), USAGE(0x32), LOGICAL_MIN(0), \
    LOGICAL_MAX(1), REPORT_SIZE(1), REPORT_COUNT(2), INPUT(VARIABLE), REPORT_COUNT(6), \
    INPUT(CONSTANT), END_COLLECTION, END_COLLECTION

// More digitiser applications in use at once than are kept track of, each let
// go of when the device goes.
static void many_digitisers(void) {
    static const uint8_t desc[] = {
        ONE_TRANSDUCER(1, 0x20, 1), ONE_TRANSDUCER(2, 0x21, 2), ONE_TRANSDUCER(3, 0x20, 3),
        ONE_TRANSDUCER(4, 0x22, 4), ONE_TRANSDUCER(6, 0x20, 5)
    };
    for (size_t pointer = 0; pointer < 2; pointer++) {
        struct model_hid m;
        const struct tendril_hid_callbacks *cb = pointer != 0 ? &pointing : &all;
        struct tendril_hc *hc = start_desc(&m, desc, sizeof(desc), cb);
        for (size_t id = 1; id <= 5; id++) {
            uint8_t r[] = { (uint8_t)id, 0x03 };
            send(hc, &m, r, sizeof(r));
        }
        CHECK(seen.digitiser_events + seen.pointers == 5);
        unplug(hc);
        CHECK(seen.digitiser_events + seen.pointers == 9);
    }
}

// Without a digitiser callback, a touch screen points with a contact that is
// in range and no palm, the same one for as long as it stays.
static void pointer_following(void) {
    static const uint8_t desc[] = {
        USAGE_PAGE(0x0d), USAGE(4), COLLECTION(APPLICATION), REPORT_ID(1),
        FINGER, FINGER,
        // A finger without a position.
        USAGE_PAGE(0x0d), USAGE(0x22), COLLECTION(LOGICAL),
        USAGE(0x47), USAGE(0x42), LOGICAL_MIN(0), LOGICAL_MAX(1), REPORT_SIZE(1),
        REPORT_COUNT(2), INPUT(VARIABLE), REPORT_COUNT(6), INPUT(CONSTANT),
        USAGE(0x51), LOGICAL_MAX(15), REPORT_SIZE(8), REPORT_COUNT(1), INPUT(VARIABLE),
        END_COLLECTION,
        USAGE(0x54), LOGICAL_MAX(5), INPUT(VARIABLE),
        END_COLLECTION
    };
    struct model_hid m;
    struct tendril_hc *hc = start_desc(&m, desc, sizeof(desc), &pointing);
    static const uint8_t first[] = {
        1, 0x03, 5, 100, 0, 100, 0, 0x03, 6, 200, 0, 200, 0, 0x03, 7, 3
    };
    static const uint8_t swapped[] = {
        1, 0x03, 6, 210, 0, 210, 0, 0x03, 5, 110, 0, 110, 0, 0x03, 7, 3
    };
    static const uint8_t palm[] = {
        1, 0x02, 5, 120, 0, 120, 0, 0x03, 6, 220, 0, 220, 0, 0x00, 0, 2
    };

    static const uint8_t lifted[16] = { 1 };
    send(hc, &m, first, sizeof(first));
    CHECK(seen.pointer.absolute && seen.pointer.x == 100 && seen.pointer.buttons == 1);
    send(hc, &m, swapped, sizeof(swapped));
    CHECK(seen.pointer.absolute && seen.pointer.x == 110);
    send(hc, &m, palm, sizeof(palm));
    CHECK(seen.pointer.absolute && seen.pointer.x == 220);
    send(hc, &m, lifted, sizeof(lifted));
    CHECK(!seen.pointer.absolute && seen.pointer.buttons == 0 && seen.pointers == 4);
    unplug(hc);
}

// Without a digitiser callback, a pen and a touch screen both point, the
// contact that has the pointer keeping it for as long as it stays.
static void two_digitisers(void) {
    static const uint8_t desc[] = {
        USAGE_PAGE(0x0d), USAGE(2), COLLECTION(APPLICATION), REPORT_ID(1), PEN, END_COLLECTION,
        USAGE_PAGE(0x0d), USAGE(4), COLLECTION(APPLICATION), REPORT_ID(2), FINGER,
        USAGE_PAGE(0x0d), USAGE(0x54), LOGICAL_MAX(5), REPORT_SIZE(8), REPORT_COUNT(1),
        INPUT(VARIABLE),
        END_COLLECTION
    };
    struct model_hid m;
    struct tendril_hc *hc = start_desc(&m, desc, sizeof(desc), &pointing);
    static const uint8_t pen_down[] = { 1, 0x21, 100, 0, 100, 0, 0, 0 };
    static const uint8_t finger[] = { 2, 0x03, 3, 0xf4, 0x01, 0xf4, 0x01, 1 };
    send(hc, &m, pen_down, sizeof(pen_down));
    CHECK(seen.pointers == 1 && seen.pointer.absolute && seen.pointer.x == 100);
    send(hc, &m, finger, sizeof(finger));
    CHECK(seen.pointers == 2 && !seen.pointer.absolute && seen.pointer.x == 100);
    // The pen, no longer reported, is taken as gone in time.
    fake_hc_run(hc, 300);
    send(hc, &m, finger, sizeof(finger));
    CHECK(seen.pointers == 3 && seen.pointer.absolute && seen.pointer.x == 500);
    send(hc, &m, pen_down, sizeof(pen_down));
    CHECK(seen.pointers == 4 && !seen.pointer.absolute && seen.pointer.x == 500);
    unplug(hc);
}

// The pointer's buttons are those of its mouse and of the digitisers that
// point.
static void mouse_and_digitiser(void) {
    static const uint8_t desc[] = {
        USAGE_PAGE(1), USAGE(2), COLLECTION(APPLICATION), REPORT_ID(1),
        USAGE_PAGE(9), USAGE_MIN(1), USAGE_MAX(3), LOGICAL_MIN(0), LOGICAL_MAX(1),
        REPORT_SIZE(1), REPORT_COUNT(3), INPUT(VARIABLE), REPORT_COUNT(5), INPUT(CONSTANT),
        USAGE_PAGE(1), USAGE(0x30), USAGE(0x31), LOGICAL_MIN(0x81), LOGICAL_MAX(0x7f),
        REPORT_SIZE(8), REPORT_COUNT(2), INPUT(RELATIVE),
        END_COLLECTION,
        USAGE_PAGE(0x0d), USAGE(2), COLLECTION(APPLICATION), REPORT_ID(2), PEN, END_COLLECTION
    };
    struct model_hid m;
    struct tendril_hc *hc = start_desc(&m, desc, sizeof(desc), &pointing);
    uint32_t want = TENDRIL_HID_MOUSE | TENDRIL_HID_ABSOLUTE | TENDRIL_HID_DIGITISER;
    CHECK(kinds() == want);
    static const uint8_t right[] = { 1, 0x04, 0, 0 };
    static const uint8_t pen_down[] = { 2, 0x21, 100, 0, 100, 0, 0, 0 };
    static const uint8_t moved[] = { 1, 0x00, 1, 1 };
    static const uint8_t pen_away[] = { 2, 0x00, 100, 0, 100, 0, 0, 0 };
    send(hc, &m, right, sizeof(right));
    CHECK(seen.pointer.buttons == 0x04);
    send(hc, &m, pen_down, sizeof(pen_down));
    CHECK(seen.pointer.buttons == 0x05 && seen.pointer.absolute);
    send(hc, &m, moved, sizeof(moved));
    CHECK(seen.pointer.buttons == 0x01 && seen.dx == 1);
    send(hc, &m, pen_away, sizeof(pen_away));
    CHECK(seen.pointer.buttons == 0);
    unplug(hc);
}

// Touch as a tip, a contact's size, a position in a collection within its
// finger's and in its null state, a contact outside any transducer, usages of
// no contact, and buttons, in an array and not.
static void digitiser_details(void) {
    static const uint8_t desc[] = {
        USAGE_PAGE(0x0d), USAGE(4), COLLECTION(APPLICATION),
        USAGE(0x22), COLLECTION(LOGICAL),
        USAGE(0x33), USAGE(0x32), LOGICAL_MIN(0), LOGICAL_MAX(1), REPORT_SIZE(1),
        REPORT_COUNT(2), INPUT(VARIABLE), REPORT_COUNT(6), INPUT(CONSTANT),
        COLLECTION(PHYSICAL),
        USAGE_PAGE(1), USAGE(0x30), USAGE(0x31), LOGICAL_MAX16(0xe8, 0x03), REPORT_SIZE(16),
        REPORT_COUNT(2), INPUT(VARIABLE | NULL_STATE),
        END_COLLECTION,
        USAGE_PAGE(0x0d), USAGE(0x48), USAGE(0x49), LOGICAL_MAX(100), REPORT_SIZE(8),
        INPUT(VARIABLE),
        END_COLLECTION,
        USAGE(0x56), LOGICAL_MAX16(0xff, 0x7f), REPORT_SIZE(16), REPORT_COUNT(1), INPUT(VARIABLE),
        USAGE_PAGE(9), USAGE_MIN(1), USAGE_MAX(3), LOGICAL_MIN(1), LOGICAL_MAX(3),
        REPORT_SIZE(8), INPUT(ARRAY),
        USAGE_PAGE(0x0d), USAGE(0x42), USAGE(0x44), LOGICAL_MIN(1), LOGICAL_MAX(2),
        INPUT(ARRAY),
        USAGE_PAGE(9), USAGE(4), USAGE(5), LOGICAL_MIN(0), LOGICAL_MAX(1), REPORT_SIZE(1),
        REPORT_COUNT(2), INPUT(VARIABLE), REPORT_COUNT(6), INPUT(CONSTANT),
        USAGE_PAGE(0x0d), USAGE(0x42), REPORT_SIZE(8), REPORT_COUNT(1), INPUT(VARIABLE),
        END_COLLECTION,
        // Another digitiser application's contact in the same report.
        USAGE(2), COLLECTION(APPLICATION), USAGE(0x20), COLLECTION(PHYSICAL),
        USAGE(0x42), INPUT(VARIABLE),
        END_COLLECTION, END_COLLECTION
    };
    struct model_hid m;
    struct tendril_hc *hc = start_desc(&m, desc, sizeof(desc), &all);
    static const uint8_t r[] = {
        0x03, 0xff, 0xff, 0xf4, 0x01, 10, 20, 0x34, 0x12, 2, 1, 0x01, 1, 1
    };
    send(hc, &m, r, sizeof(r));
    CHECK(seen.digitiser_events == 1 && seen.num_contacts == 2 && seen.dig_buttons == 0x0a);
    const struct tendril_hid_contact *c = seen.contacts;
    uint32_t flags = C_TIP | C_IN_RANGE | C_CONFIDENT | C_POSITION | TENDRIL_HID_CONTACT_SIZE;
    CHECK(c[0].flags == flags && c[0].id == 0 && c[0].x == 0 && c[0].y == 500);
    CHECK(c[0].width == 10 && c[0].height == 20);
    CHECK(c[1].flags == (C_TIP | C_IN_RANGE | C_CONFIDENT) && c[1].id == 1);
    unplug(hc);
}

// Device Modes: an unnumbered report read back refused, and a numbered one
// read back with another ID, short, or as the model has it, with a mode the
// field cannot take beside one it can, set failing, and a report too large to
// set.
static const uint8_t pen_mode_desc[] = {
    USAGE_PAGE(0x0d), USAGE(2), COLLECTION(APPLICATION),
    USAGE(0x20), COLLECTION(PHYSICAL),
    USAGE(0x42), USAGE(0x32), LOGICAL_MIN(0), LOGICAL_MAX(1), REPORT_SIZE(1), REPORT_COUNT(2),
    INPUT(VARIABLE), REPORT_COUNT(6), INPUT(CONSTANT),
    END_COLLECTION,
    USAGE(0x52), LOGICAL_MAX(2), REPORT_SIZE(8), REPORT_COUNT(1), FEATURE(VARIABLE),
    END_COLLECTION
};

static const uint8_t modes_desc[] = {
    USAGE_PAGE(0x0d), USAGE(4), COLLECTION(APPLICATION), REPORT_ID(1), FINGER, END_COLLECTION,
    USAGE_PAGE(0x0d), USAGE(0x0e), COLLECTION(APPLICATION),
    REPORT_ID(2),
    USAGE(0x52), USAGE(0x57), LOGICAL_MIN(5), LOGICAL_MAX(9), REPORT_SIZE(8), REPORT_COUNT(2),
    FEATURE(VARIABLE),
    USAGE(0x52), REPORT_COUNT(1), FEATURE(CONSTANT | VARIABLE),
    USAGE(0x52), LOGICAL_MIN(0), LOGICAL_MAX(10), FEATURE(VARIABLE),
    FEATURE(CONSTANT),
    USAGE(0x52), USAGE(0x53), LOGICAL_MIN(1), LOGICAL_MAX(2), FEATURE(ARRAY),
    USAGE(0x52), INPUT(VARIABLE),
    REPORT_ID(3),
    USAGE(0x52), LOGICAL_MIN(5), LOGICAL_MAX(9), FEATURE(VARIABLE),
    REPORT_ID(4),
    USAGE(0x52), LOGICAL_MIN(0), LOGICAL_MAX(10), FEATURE(VARIABLE),
    REPORT_SIZE(64), REPORT_COUNT16(0xff, 0x1f), FEATURE(CONSTANT),
    REPORT_SIZE(48), REPORT_COUNT(1), FEATURE(CONSTANT),
    END_COLLECTION
};

static const uint8_t pad_mode_desc[] = {
    USAGE_PAGE(0x0d), USAGE(5), COLLECTION(APPLICATION), REPORT_ID(1), FINGER, END_COLLECTION,
    USAGE_PAGE(0x0d), USAGE(0x0e), COLLECTION(APPLICATION), REPORT_ID(2),
    USAGE(0x52), LOGICAL_MIN(0), LOGICAL_MAX(2), REPORT_SIZE(8), REPORT_COUNT(1),
    FEATURE(VARIABLE),
    END_COLLECTION
};

static struct tendril_hc *start_modes(struct model_hid *m, const uint8_t *desc, size_t size) {
    model_hid_init(m, desc, size, 0, TENDRIL_SPEED_FULL);
    hook_modes(m);
    return start(m, &all);
}

static void modes(void) {
    struct model_hid m;
    struct tendril_hc *hc = start_modes(&m, pen_mode_desc, sizeof(pen_mode_desc));
    fake_hc_remove(hc);
    static const uint8_t single[] = { 1 };
    CHECK(num_sets == 1 && set_was(0, single, sizeof(single)));

    model_hid_init(&m, pen_mode_desc, sizeof(pen_mode_desc), 0, TENDRIL_SPEED_FULL);
    hook_modes(&m);
    get_status = TENDRIL_ERR_STALL;
    hc = start(&m, &all);
    fake_hc_remove(hc);
    CHECK(num_sets == 1 && set_was(0, single, sizeof(single)));

    static const uint8_t other_id[] = { 7, 0xaa, 0xbb };
    static const uint8_t fresh[] = { 2, 0, 1, 0, 2, 0, 0 };
    model_hid_init(&m, modes_desc, sizeof(modes_desc), 0, TENDRIL_SPEED_FULL);
    hook_modes(&m);
    get_status = TENDRIL_OK;
    memcpy(get_data, other_id, sizeof(other_id));
    get_size = sizeof(other_id);
    hc = start(&m, &all);
    static const uint8_t input[] = { 2, 4 };
    send(hc, &m, input, sizeof(input));
    CHECK(seen.reports == 1 && seen.digitiser_events == 0);
    fake_hc_remove(hc);
    CHECK(num_sets == 1 && set_was(0, fresh, sizeof(fresh)));

    static const uint8_t short_reply[] = { 2, 9, 9 };
    static const uint8_t kept[] = { 2, 9, 1, 0, 2, 0, 0 };
    model_hid_init(&m, modes_desc, sizeof(modes_desc), 0, TENDRIL_SPEED_FULL);
    hook_modes(&m);
    get_status = TENDRIL_ERR_SHORT;
    memcpy(get_data, short_reply, sizeof(short_reply));
    get_size = sizeof(short_reply);
    set_status = TENDRIL_ERR_STALL;
    hc = start(&m, &all);
    fake_hc_remove(hc);
    CHECK(num_sets == 1 && set_was(0, kept, sizeof(kept)));
    CHECK(glue_logged("keeps its device mode"));

    hc = start_modes(&m, modes_desc, sizeof(modes_desc));
    fake_hc_remove(hc);
    CHECK(num_sets == 1 && set_was(0, fresh, sizeof(fresh)));

    static const uint8_t multi[] = { 2, 2 };
    hc = start_modes(&m, pad_mode_desc, sizeof(pad_mode_desc));
    fake_hc_remove(hc);
    CHECK(num_sets == 1 && set_was(0, multi, sizeof(multi)));
}

// Unplugged while its Device Mode is read or set, with the request failing at
// once or going unanswered until cancelled.
static void modes_unplugged(void) {
    for (size_t set = 0; set < 2; set++) {
        for (size_t silent = 0; silent < 2; silent++) {
            struct model_hid m;
            model_hid_init(&m, touch_pad_desc, sizeof(touch_pad_desc), 0, TENDRIL_SPEED_FULL);
            hook_modes(&m);
            if (set != 0) {
                set_status = MODEL_PENDING;
            } else {
                get_status = MODEL_PENDING;
            }
            memset(&seen, 0, sizeof(struct seen));
            tendril_hid_register(&all, 0);
            struct tendril_hc *hc = fake_hc_add(1);
            fake_hc_plug(hc, 1, &m.device);
            fake_hc_run(hc, 500);
            CHECK(seen.attaches == 0 && !tendril_hc_ready(hc));
            fake_hc_absent_silent(silent != 0);
            fake_hc_plug(hc, 1, NULL);
            fake_hc_run(hc, 200);
            CHECK(seen.attaches == seen.detaches);
            fake_hc_remove(hc);
        }
    }
}

// A digitiser of report descriptor `desc` plugged in, set up, given `report`,
// and unplugged, the `fail`th allocation from its plugging in failing and DMA
// mappings cut at `split`; the allocations it made.
static size_t story(
    const uint8_t *desc,
    size_t size,
    const uint8_t *report,
    size_t length,
    size_t fail,
    size_t split
) {
    struct model_hid m;
    model_hid_init(&m, desc, size, 0, TENDRIL_SPEED_FULL);
    memset(&seen, 0, sizeof(struct seen));
    tendril_hid_register(&all, 0);
    struct tendril_hc *hc = fake_hc_add(1);
    glue_map_split(split);
    size_t before = glue_allocations();
    glue_fail_alloc(fail);
    fake_hc_plug(hc, 1, &m.device);
    (void)fake_hc_settle(hc, 5000);
    send(hc, &m, report, length);
    fake_hc_plug(hc, 1, NULL);
    fake_hc_run(hc, 100);
    size_t used = glue_allocations() - before;
    glue_fail_alloc(0);
    fake_hc_remove(hc);
    CHECK(glue_outstanding() == 0);
    CHECK(seen.attaches == seen.detaches);
    return used;
}

// Every allocation of a touch pad's life, and of a touch screen's that keeps
// track of its contacts, failing in turn, with DMA mappings whole and in
// pieces that need bounce buffers.
static void out_of_memory(void) {
    static const uint8_t two[] = {
        1, 0x03, 4, 100, 0, 200, 0, 0x03, 5, 0x2c, 0x01, 0x90, 0x01, 2, 0x01
    };

    static const uint8_t one[] = { 1, 1, 1, 10, 0, 20, 0 };
    for (size_t run = 0; run < 3; run++) {
        size_t split = run == 1 ? 3 : 0;
        const uint8_t *desc = run == 2 ? serial_desc : touch_pad_desc;
        size_t size = run == 2 ? sizeof(serial_desc) : sizeof(touch_pad_desc);
        const uint8_t *report = run == 2 ? one : two;
        size_t length = run == 2 ? sizeof(one) : sizeof(two);
        size_t total = story(desc, size, report, length, 0, split);
        CHECK(total > 20);
        for (size_t i = 1; i <= total; i++) {
            (void)story(desc, size, report, length, i, split);
        }
    }
}

static const struct check_case cases[] = {
    { "phantom_state", phantom_state },
    { "variable_keys", variable_keys },
    { "keyboard_reports", keyboard_reports },
    { "apple_iso", apple_iso },
    { "without_callbacks", without_callbacks },
    { "game_controllers", game_controllers },
    { "relative_pointer", relative_pointer },
    { "relative_sums", relative_sums },
    { "absolute_pointer", absolute_pointer },
    { "vendor_buttons", vendor_buttons },
    { "button_arrays", button_arrays },
    { "controls", controls },
    { "many_controls", many_controls },
    { "unplug_in_input_callbacks", unplug_in_input_callbacks },
    { "classification", classification },
    { "pen", pen },
    { "pen_pointer", pen_pointer },
    { "touch_pad", touch_pad },
    { "touch_frames", touch_frames },
    { "serial_tracking", serial_tracking },
    { "silent_contacts", silent_contacts },
    { "many_transducers", many_transducers },
    { "many_digitisers", many_digitisers },
    { "pointer_following", pointer_following },
    { "two_digitisers", two_digitisers },
    { "mouse_and_digitiser", mouse_and_digitiser },
    { "digitiser_details", digitiser_details },
    { "modes", modes },
    { "modes_unplugged", modes_unplugged },
    { "out_of_memory", out_of_memory }
};

int main(int argc, char **argv) {
    return check_main(argc, argv, cases, sizeof(cases) / sizeof(struct check_case));
}
