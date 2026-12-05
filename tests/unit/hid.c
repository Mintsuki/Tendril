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

// The HID class driver: setting interfaces up, keyboards, mice, LEDs, touch
// screens, the calls of its interface, errors, power management, and
// unplugging.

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

// Report descriptor items (HID 1.11 6.2.2), of 1 byte of data.
#define USAGE_PAGE(page) 0x05, (page)
#define USAGE(id) 0x09, (id)
#define USAGE_MIN(id) 0x19, (id)
#define USAGE_MAX(id) 0x29, (id)
#define LOGICAL_MIN(n) 0x15, (n)
#define LOGICAL_MAX(n) 0x25, (n)
#define REPORT_SIZE(n) 0x75, (n)
#define REPORT_ID(n) 0x85, (n)
#define REPORT_COUNT(n) 0x95, (n)
#define COLLECTION(type) 0xa1, (type)
#define END_COLLECTION 0xc0
#define INPUT(flags) 0x81, (flags)
#define OUTPUT(flags) 0x91, (flags)
#define FEATURE(flags) 0xb1, (flags)

#define ARRAY 0x00
#define CONSTANT 0x01
#define VARIABLE 0x02

// A HID descriptor (HID 1.11 6.2.1) of one report descriptor, whose length is
// `low` and `high` bytes.
#define HID_DESCRIPTOR(low, high) \
    9, TENDRIL_DT_HID, 0x11, 0x01, 0, 1, TENDRIL_DT_HID_REPORT, (low), (high)
#define IN_ENDPOINT 7, TENDRIL_DT_ENDPOINT, 0x81, TENDRIL_ENDPOINT_XFER_INT, 8, 0, 4
#define OUT_ENDPOINT 7, TENDRIL_DT_ENDPOINT, 0x02, TENDRIL_ENDPOINT_XFER_INT, 8, 0, 4

struct seen {
    struct tendril_hid *hid;
    size_t attaches;
    size_t detaches;
    size_t keys_down;
    size_t keys_up;
    uint16_t last_key;
    bool down[256];
    size_t pointers;
    int32_t dx;
    int32_t dy;
    uint32_t buttons;
    bool held_at_detach;
    size_t digitiser_events;
    size_t contacts;
    uint32_t ids[TENDRIL_HID_MAX_CONTACTS];
    size_t reports;
    uint8_t report_id;
    size_t report_size;
    // What the calls made at detach returned.
    int at_detach[3];
    // Completions of tendril_hid_get_report() and tendril_hid_set_report().
    size_t gets;
    int get_status;
    size_t get_actual;
    size_t sets;
    int set_status;
};

static struct seen seen;

// Called with each input report, after it is recorded.
static void (*report_action)(struct tendril_hid *hid);

static void on_attach(struct tendril_hid *hid) {
    seen.hid = hid;
    seen.attaches++;
}

static void on_detach(struct tendril_hid *hid) {
    (void)hid;
    seen.held_at_detach = seen.keys_down != seen.keys_up;
    seen.hid = NULL;
    seen.detaches++;
}

static void on_report(struct tendril_hid *hid, uint8_t id, const uint8_t *data, size_t size) {
    (void)data;
    seen.reports++;
    seen.report_id = id;
    seen.report_size = size;
    if (report_action != NULL) {
        report_action(hid);
    }
}

static void on_key(struct tendril_hid *hid, uint16_t key, bool pressed, uint8_t modifiers) {
    (void)hid;
    (void)modifiers;
    seen.last_key = key;
    seen.down[key & 0xff] = pressed;
    if (pressed) {
        seen.keys_down++;
    } else {
        seen.keys_up++;
    }
}

static void on_pointer(struct tendril_hid *hid, const struct tendril_hid_pointer_event *ev) {
    (void)hid;
    seen.pointers++;
    seen.dx += ev->dx;
    seen.dy += ev->dy;
    seen.buttons = ev->buttons;
}

static void on_digitiser(struct tendril_hid *hid, const struct tendril_hid_digitiser_event *ev) {
    (void)hid;
    seen.digitiser_events++;
    seen.contacts = ev->num_contacts;
    for (size_t i = 0; i < ev->num_contacts; i++) {
        seen.ids[i] = ev->contacts[i].id;
    }
}

static void get_done(void *ctx, int status, size_t actual) {
    (void)ctx;
    seen.gets++;
    seen.get_status = status;
    seen.get_actual = actual;
}

static void set_done(void *ctx, int status) {
    (void)ctx;
    seen.sets++;
    seen.set_status = status;
}

// Each call on an interface going away fails.
static void on_detach_calls(struct tendril_hid *hid) {
    uint8_t buf[4] = { 0 };
    seen.at_detach[0] = tendril_hid_get_report(
        hid, TENDRIL_HID_FEATURE, 0, buf, sizeof(buf), get_done, NULL
    );
    seen.at_detach[1] = tendril_hid_set_report(
        hid, TENDRIL_HID_FEATURE, 0, buf, sizeof(buf), set_done, NULL
    );
    seen.at_detach[2] = tendril_hid_set_leds(hid, TENDRIL_HID_LED_NUM_LOCK);
    on_detach(hid);
}

static const struct tendril_hid_callbacks callbacks = {
    .attach = on_attach,
    .detach = on_detach,
    .report = on_report,
    .key = on_key,
    .pointer = on_pointer,
    .digitiser = on_digitiser
};

static const struct tendril_hid_callbacks no_callbacks = { 0 };

static const struct tendril_hid_callbacks detach_calls = {
    .attach = on_attach,
    .detach = on_detach_calls,
    .report = on_report,
    .key = on_key
};

static struct tendril_hc *start_with(
    struct model_device *model,
    const struct tendril_hid_callbacks *cb,
    uint32_t flags
) {
    memset(&seen, 0, sizeof(struct seen));
    report_action = NULL;
    tendril_hid_register(cb, flags);
    struct tendril_hc *hc = fake_hc_add(1);
    fake_hc_plug(hc, 1, model);
    CHECK(fake_hc_settle(hc, 5000));
    return hc;
}

static struct tendril_hc *start(struct model_device *model) {
    return start_with(model, &callbacks, 0);
}

static void keyboard_model(struct model_hid *kbd) {
    model_hid_init(
        kbd, model_hid_keyboard_desc, model_hid_keyboard_desc_size, 1, TENDRIL_SPEED_FULL
    );
}

static void set_ids(struct model_hid *m, uint16_t vendor, uint16_t product) {
    m->device_desc[8] = (uint8_t)vendor;
    m->device_desc[9] = (uint8_t)(vendor >> 8);
    m->device_desc[10] = (uint8_t)product;
    m->device_desc[11] = (uint8_t)(product >> 8);
}

static uint8_t custom[128];

// Gives the model's interface `class`, `subclass`, and `protocol`, followed by
// the descriptors `rest` in place of its HID and endpoint descriptors.
static void set_interface(
    struct model_hid *m,
    uint8_t class,
    uint8_t subclass,
    uint8_t protocol,
    const uint8_t *rest,
    size_t size
) {
    memcpy(custom, m->config, 18);
    memcpy(custom + 18, rest, size);
    size_t total = 18 + size;
    size_t endpoints = 0;
    for (size_t i = 0; i + 1 < size; i += rest[i]) {
        endpoints += rest[i + 1] == TENDRIL_DT_ENDPOINT ? 1 : 0;
    }
    custom[2] = (uint8_t)total;
    custom[3] = (uint8_t)(total >> 8);
    custom[13] = (uint8_t)endpoints;
    custom[14] = class;
    custom[15] = subclass;
    custom[16] = protocol;
    m->configs[0] = custom;
}

// Class requests the model answers otherwise, by bRequest, or GET_DESCRIPTOR
// of the report descriptor as REPORT_DESC: with hook_answer.
#define REPORT_DESC 0x100

static int hook_request;
static int hook_answer;

static int control_hook(
    struct model_hid *hid,
    const struct model_setup *setup,
    uint8_t *data,
    size_t length,
    size_t *actual
) {
    (void)hid;
    (void)data;
    (void)length;
    (void)actual;
    int request = -1;
    if ((setup->request_type & TENDRIL_TYPE_MASK) == TENDRIL_TYPE_CLASS) {
        request = setup->request;
    } else if (setup->request == TENDRIL_REQ_GET_DESCRIPTOR
            && setup->value >> 8 == TENDRIL_DT_HID_REPORT) {
        request = REPORT_DESC;
    }
    return request == hook_request ? hook_answer : MODEL_HID_PASS;
}

static void hook(struct model_hid *m, int request, int answer) {
    hook_request = request;
    hook_answer = answer;
    m->control_hook = control_hook;
}

// The IN transfers on 0x81 that fail with in_status before the model answers
// them again, SIZE_MAX for all, and whether each failure makes the allocation
// after it fail too.
static size_t in_failures;
static int in_status;
static bool in_fail_alloc;

static int transfer_hook(
    struct model_hid *hid,
    uint8_t address,
    uint8_t *data,
    size_t length,
    size_t *actual
) {
    (void)hid;
    (void)data;
    (void)length;
    (void)actual;
    if (address != 0x81 || in_failures == 0) {
        return MODEL_HID_PASS;
    }
    if (in_failures != SIZE_MAX) {
        in_failures--;
    }
    if (in_fail_alloc) {
        glue_fail_alloc(1);
    }
    return in_status;
}

static void fail_input(struct model_hid *m, int status, size_t count, bool fail_alloc) {
    in_status = status;
    in_failures = count;
    in_fail_alloc = fail_alloc;
    m->transfer_hook = transfer_hook;
}

static const uint8_t key_a[8] = { 0, 0, 0x04 };
static const uint8_t no_keys[8] = { 0 };

// Types `key_a` and lets it go; whether both came through.
static bool types(struct tendril_hc *hc, struct model_hid *kbd) {
    size_t down = seen.keys_down;
    size_t up = seen.keys_up;
    model_hid_report(kbd, key_a, sizeof(key_a));
    model_hid_report(kbd, no_keys, sizeof(no_keys));
    fake_hc_run(hc, 100);
    return seen.keys_down == down + 1 && seen.keys_up == up + 1;
}

static void ignore(void *ctx, int status) {
    (void)ctx;
    (void)status;
}

static void keyboard(void) {
    struct model_hid kbd;
    keyboard_model(&kbd);
    struct tendril_hc *hc = start(&kbd.device);
    CHECK(seen.attaches == 1);
    CHECK(kbd.idle == 0);
    static const uint8_t down[8] = { 0, 0, 0x04 };
    static const uint8_t up[8] = { 0 };
    model_hid_report(&kbd, down, sizeof(down));
    fake_hc_run(hc, 50);
    CHECK(seen.keys_down == 1 && seen.last_key == 0x04);
    model_hid_report(&kbd, up, sizeof(up));
    fake_hc_run(hc, 50);
    CHECK(seen.keys_up == 1);
    if (seen.hid != NULL) {
        CHECK(tendril_hid_set_leds(seen.hid, TENDRIL_HID_LED_CAPS_LOCK) == TENDRIL_OK);
    }
    fake_hc_run(hc, 50);
    bool caps = kbd.set_reports != 0 && kbd.set_report_size >= 1
             && (kbd.set_report[kbd.set_report_size - 1] & 0x02) != 0;
    CHECK(caps);
    // A key held when the keyboard goes is released before detach.
    model_hid_report(&kbd, down, sizeof(down));
    fake_hc_run(hc, 50);
    fake_hc_plug(hc, 1, NULL);
    fake_hc_run(hc, 100);
    CHECK(seen.detaches == 1);
    CHECK(!seen.held_at_detach);
    fake_hc_remove(hc);
}

static void mouse(void) {
    struct model_hid m;
    model_hid_init(&m, model_hid_mouse_desc, model_hid_mouse_desc_size, 2, TENDRIL_SPEED_LOW);
    struct tendril_hc *hc = start(&m.device);
    CHECK(seen.attaches == 1);
    static const uint8_t move[] = { 0x01, 5, (uint8_t)-3, 0 };
    model_hid_report(&m, move, sizeof(move));
    model_hid_report(&m, move, sizeof(move));
    fake_hc_run(hc, 100);
    CHECK(seen.pointers == 2);
    CHECK(seen.dx == 10 && seen.dy == -6);
    CHECK(seen.buttons == 1);
    fake_hc_remove(hc);
    CHECK(seen.detaches == 1);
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
        c[2] = (uint8_t)(10 * i);
        c[4] = (uint8_t)(20 * i);
    }
    r[len - 1] = (uint8_t)count;
    return len;
}

// `total` contacts given in reports of `fingers`, the first one counting them,
// which must make one event of all of them.
static void touch_frame(size_t fingers, uint8_t max_count, size_t total) {
    static uint8_t desc[4096];
    static struct model_hid hid;
    size_t size = model_hid_touch_desc(desc, sizeof(desc), fingers, max_count);
    model_hid_init(&hid, desc, size, 0, TENDRIL_SPEED_HIGH);
    struct tendril_hc *hc = start(&hid.device);
    CHECK(seen.attaches == 1);
    uint8_t r[MODEL_HID_REPORT];
    for (size_t sent = 0; sent < total; ) {
        size_t n = total - sent < fingers ? total - sent : fingers;
        size_t count = sent == 0 ? total : 0;
        model_hid_report(&hid, r, touch_report(r, fingers, n, 100 + sent, count));
        sent += n;
    }
    fake_hc_run(hc, 200);
    CHECK(seen.digitiser_events == 1 && seen.contacts == total);
    bool ids = true;
    for (size_t i = 0; i < seen.contacts; i++) {
        ids &= seen.ids[i] == 100 + i;
    }
    CHECK(ids);
    fake_hc_remove(hc);
}

static void touch_parallel(void) {
    touch_frame(20, 40, 20);
}

static void touch_hybrid(void) {
    touch_frame(5, 40, 12);
    touch_frame(5, 40, 37);
}

static void touch_small(void) {
    touch_frame(2, 3, 2);
}

static bool has_contact(uint32_t id) {
    for (size_t i = 0; i < seen.contacts; i++) {
        if (seen.ids[i] == id) {
            return true;
        }
    }
    return false;
}

// One finger's report on a touch screen of one contact to a report.
static void finger(struct tendril_hc *hc, struct model_hid *hid, bool tip, uint8_t id) {
    uint8_t r[] = { 1, tip ? 1 : 0, id, 0x20, 0, 0x10, 0 };
    model_hid_report(hid, r, sizeof(r));
    fake_hc_run(hc, 20);
}

static void touch_serial(void) {
    static uint8_t desc[256];
    static struct model_hid hid;
    size_t size = model_hid_touch_desc(desc, sizeof(desc), 1, 0);
    model_hid_init(&hid, desc, size, 0, TENDRIL_SPEED_FULL);
    struct tendril_hc *hc = start(&hid.device);
    CHECK(seen.attaches == 1);
    finger(hc, &hid, true, 5);
    CHECK(seen.contacts == 1 && has_contact(5));
    finger(hc, &hid, true, 7);
    CHECK(seen.contacts == 2 && has_contact(5) && has_contact(7));
    finger(hc, &hid, true, 5);
    CHECK(seen.contacts == 2 && has_contact(5) && has_contact(7));
    // A finger lifted is given once more, with its tip off.
    finger(hc, &hid, false, 5);
    CHECK(seen.contacts == 2 && has_contact(5) && has_contact(7));
    finger(hc, &hid, true, 7);
    CHECK(seen.contacts == 1 && has_contact(7));
    finger(hc, &hid, false, 7);
    finger(hc, &hid, true, 9);
    CHECK(seen.contacts == 1 && has_contact(9));
    fake_hc_remove(hc);
}

// A suspend that runs out of memory leaves the keyboard as it was.
static void suspend_out_of_memory(void) {
    struct model_hid kbd;
    keyboard_model(&kbd);
    struct tendril_hc *hc = start(&kbd.device);
    struct tendril_device *dev = tendril_hc_port_device(hc, 1);
    CHECK(dev != NULL && seen.attaches == 1);
    if (dev != NULL) {
        glue_fail_alloc(1);
        CHECK(tendril_device_suspend(dev, false, ignore, NULL) == TENDRIL_ERR_NO_MEMORY);
        static const uint8_t down[8] = { 0, 0, 0x04 };
        model_hid_report(&kbd, down, sizeof(down));
        fake_hc_run(hc, 50);
        CHECK(seen.keys_down == 1);
    }
    fake_hc_remove(hc);
    CHECK(seen.detaches == 1);
}

// A driver that never lets its interface be suspended.
static bool refuser_probe(struct tendril_interface *intf) {
    struct tendril_device *dev = tendril_interface_device(intf);
    const struct tendril_device_descriptor *d = tendril_device_descriptor(dev);
    return tendril_le16(d->product_id) == 0x0203
        && tendril_interface_descriptor(intf)->interface_class == TENDRIL_CLASS_VENDOR;
}

static bool refuser_suspend(struct tendril_interface *intf) {
    (void)intf;
    return false;
}

static struct tendril_driver refuser = {
    .name = "refuser",
    .probe = refuser_probe,
    .suspend = refuser_suspend
};

// A keyboard beside an interface whose driver refuses to be suspended.
static void refused_keyboard(struct model_hid *kbd) {
    static const uint8_t composite[] = {
        9, TENDRIL_DT_CONFIGURATION, 43, 0, 2, 1, 0, 0xa0, 50,
        9, TENDRIL_DT_INTERFACE, 0, 0, 1, TENDRIL_CLASS_HID, 1, 1, 0,
        9, 0x21, 0x11, 0x01, 0, 1, 0x22, 63, 0,
        7, TENDRIL_DT_ENDPOINT, 0x81, TENDRIL_ENDPOINT_XFER_INT, 8, 0, 4,
        9, TENDRIL_DT_INTERFACE, 1, 0, 0, TENDRIL_CLASS_VENDOR, 0, 0, 0
    };
    keyboard_model(kbd);
    kbd->device_desc[10] = 0x03;
    kbd->device_desc[11] = 0x02;
    kbd->configs[0] = composite;
    tendril_driver_register(&refuser);
}

// The keyboard, asked first, is resumed with its input still in flight.
static void suspend_refused(void) {
    struct model_hid kbd;
    refused_keyboard(&kbd);
    struct tendril_hc *hc = start(&kbd.device);
    struct tendril_device *dev = tendril_hc_port_device(hc, 1);
    CHECK(dev != NULL && seen.attaches == 1);
    if (dev != NULL) {
        CHECK(tendril_device_suspend(dev, false, ignore, NULL) == TENDRIL_ERR_BUSY);
        static const uint8_t down[8] = { 0, 0, 0x04 };
        model_hid_report(&kbd, down, sizeof(down));
        fake_hc_run(hc, 50);
        CHECK(seen.keys_down == 1);
    }
    fake_hc_remove(hc);
    CHECK(seen.detaches == 1);
}

static void no_set_idle(void) {
    // A quirk row for the model's IDs keeps SET_IDLE from being sent.
    static const struct tendril_quirk rows[] = {
        { 0x1234, 0x0202, 0x0000, 0xffff, TENDRIL_HID_QUIRK_NO_SET_IDLE }
    };
    static struct tendril_quirk_list list = { rows, 1, NULL };
    CHECK(tendril_quirks_add(TENDRIL_QUIRKS_HID, &list) == TENDRIL_OK);
    struct model_hid kbd;
    keyboard_model(&kbd);
    kbd.device_desc[10] = 0x02;
    kbd.device_desc[11] = 0x02;
    kbd.idle = 0x55;
    struct tendril_hc *hc = start(&kbd.device);
    CHECK(seen.attaches == 1);
    CHECK(kbd.idle == 0x55);
    fake_hc_remove(hc);
}

// An interface used without a single callback.
static void without_callbacks(void) {
    struct model_hid kbd;
    keyboard_model(&kbd);
    struct tendril_hc *hc = start_with(&kbd.device, &no_callbacks, 0);
    model_hid_report(&kbd, key_a, sizeof(key_a));
    fake_hc_run(hc, 50);
    fake_hc_plug(hc, 1, NULL);
    fake_hc_run(hc, 100);
    CHECK(seen.attaches == 0 && seen.keys_down == 0);
    fake_hc_remove(hc);
}

// Plugs `model` in and runs the controller for `ms`.
static struct tendril_hc *plug(
    struct model_device *model,
    const struct tendril_hid_callbacks *cb,
    uint64_t ms
) {
    memset(&seen, 0, sizeof(struct seen));
    report_action = NULL;
    tendril_hid_register(cb, 0);
    struct tendril_hc *hc = fake_hc_add(1);
    fake_hc_plug(hc, 1, model);
    fake_hc_run(hc, ms);
    return hc;
}

static bool boot_attached(void) {
    return seen.attaches == 1 && seen.hid != NULL && tendril_hid_boot_protocol(seen.hid);
}

// A keyboard and a mouse driven in their boot protocols, as asked.
static void boot_protocol(void) {
    struct model_hid kbd;
    keyboard_model(&kbd);
    struct tendril_hc *hc = start_with(&kbd.device, &callbacks, TENDRIL_HID_BOOT_PROTOCOL);
    CHECK(boot_attached() && kbd.protocol == 0);
    if (seen.hid != NULL) {
        CHECK(tendril_hid_kinds(seen.hid) == TENDRIL_HID_KEYBOARD);
    }
    static const uint8_t shift_b[8] = { TENDRIL_HID_MOD_LSHIFT, 0, 0x05 };
    model_hid_report(&kbd, shift_b, sizeof(shift_b));
    fake_hc_run(hc, 50);
    CHECK(seen.keys_down == 2 && seen.down[0x05] && seen.down[0xe1]);
    fake_hc_remove(hc);

    struct model_hid m;
    model_hid_init(&m, model_hid_mouse_desc, model_hid_mouse_desc_size, 2, TENDRIL_SPEED_LOW);
    hc = start_with(&m.device, &callbacks, TENDRIL_HID_BOOT_PROTOCOL);
    CHECK(boot_attached() && m.protocol == 0);
    static const uint8_t move[] = { 0x02, 3, 4 };
    model_hid_report(&m, move, sizeof(move));
    fake_hc_run(hc, 50);
    CHECK(seen.pointers == 1 && seen.dx == 3 && seen.dy == 4 && seen.buttons == 2);
    fake_hc_remove(hc);
}

static const struct tendril_quirk quirk_rows[] = {
    { 0x1234, 0x0204, 0x0000, 0xffff, TENDRIL_HID_QUIRK_NO_SET_IDLE }
};

static struct tendril_quirk_list quirk_list = { quirk_rows, 1, NULL };

// Built-in quirks for a keyboard driven in its boot protocol and for an
// interface left alone, and a boot keyboard that takes no SET_IDLE.
static void quirks(void) {
    struct model_hid kbd;
    keyboard_model(&kbd);
    // Logitech G510s
    set_ids(&kbd, 0x046d, 0xc22d);
    struct tendril_hc *hc = start(&kbd.device);
    CHECK(boot_attached());
    fake_hc_remove(hc);
    // ASUS LCM
    keyboard_model(&kbd);
    set_ids(&kbd, 0x0b05, 0x1726);
    hc = start(&kbd.device);
    CHECK(seen.attaches == 0);
    fake_hc_remove(hc);
    CHECK(tendril_quirks_add(TENDRIL_QUIRKS_HID, &quirk_list) == TENDRIL_OK);
    keyboard_model(&kbd);
    set_ids(&kbd, 0x1234, 0x0204);
    kbd.idle = 0x55;
    hc = start_with(&kbd.device, &callbacks, TENDRIL_HID_BOOT_PROTOCOL);
    CHECK(boot_attached() && kbd.idle == 0x55);
    fake_hc_remove(hc);
}

// Plugs the model in with its interface as set_interface() gives it; whether
// the driver attached.
static bool attaches(
    struct model_hid *m,
    uint8_t subclass,
    uint8_t protocol,
    const uint8_t *rest,
    size_t size
) {
    set_interface(m, TENDRIL_CLASS_HID, subclass, protocol, rest, size);
    struct tendril_hc *hc = start(&m->device);
    bool attached = seen.attaches == 1;
    fake_hc_remove(hc);
    return attached;
}

// Interfaces the driver leaves alone: of another class, without an interrupt
// IN endpoint, or without a report descriptor and no boot keyboard or mouse.
static void refused(void) {
    struct model_hid m;
    model_hid_init(&m, model_hid_mouse_desc, model_hid_mouse_desc_size, 0, TENDRIL_SPEED_FULL);
    uint8_t lo = (uint8_t)model_hid_mouse_desc_size;
    uint8_t hi = (uint8_t)(model_hid_mouse_desc_size >> 8);
    const uint8_t with_in[] = { HID_DESCRIPTOR(lo, hi), IN_ENDPOINT };
    const uint8_t out_only[] = { HID_DESCRIPTOR(lo, hi), OUT_ENDPOINT };
    static const uint8_t bare[] = { IN_ENDPOINT };
    set_interface(&m, TENDRIL_CLASS_VENDOR, 0, 0, with_in, sizeof(with_in));
    struct tendril_hc *hc = start(&m.device);
    CHECK(seen.attaches == 0);
    fake_hc_remove(hc);
    CHECK(attaches(&m, 0, 0, with_in, sizeof(with_in)));
    CHECK(!attaches(&m, 0, 0, out_only, sizeof(out_only)));
    CHECK(!attaches(&m, 0, 0, bare, sizeof(bare)));
    CHECK(!attaches(&m, 1, 0, bare, sizeof(bare)));
    CHECK(!attaches(&m, 0, 1, bare, sizeof(bare)));
    CHECK(glue_logged("has no report descriptor"));
}

// The HID descriptor is found where it is, past descriptors that are not it.
static void descriptor_search(void) {
    struct model_hid m;
    model_hid_init(&m, model_hid_mouse_desc, model_hid_mouse_desc_size, 0, TENDRIL_SPEED_FULL);
    uint8_t lo = (uint8_t)model_hid_mouse_desc_size;
    uint8_t hi = (uint8_t)(model_hid_mouse_desc_size >> 8);
    // After the endpoint, past a HID descriptor too short for an entry.
    const uint8_t after[] = {
        IN_ENDPOINT, 6, TENDRIL_DT_HID, 0x11, 0x01, 0, 1, HID_DESCRIPTOR(lo, hi)
    };
    // The report descriptor's entry after a physical descriptor's.
    const uint8_t second[] = {
        12, TENDRIL_DT_HID, 0x11, 0x01, 0, 2, 0x23, 4, 0, TENDRIL_DT_HID_REPORT, lo, hi,
        IN_ENDPOINT
    };
    // Entries past the descriptor's length are not read, and one entry of
    // another descriptor gives no report descriptor.
    static const uint8_t cut[] = {
        9, TENDRIL_DT_HID, 0x11, 0x01, 0, 2, 0x23, 4, 0, IN_ENDPOINT
    };
    static const uint8_t physical[] = {
        9, TENDRIL_DT_HID, 0x11, 0x01, 0, 1, 0x23, 4, 0, IN_ENDPOINT
    };
    CHECK(attaches(&m, 0, 0, after, sizeof(after)));
    CHECK(attaches(&m, 0, 0, second, sizeof(second)));
    CHECK(!attaches(&m, 0, 0, cut, sizeof(cut)));
    CHECK(!attaches(&m, 0, 0, physical, sizeof(physical)));
}

static const uint8_t garbage[16] = { 0 };

// Boot keyboards and mice whose report descriptors cannot be had or parsed use
// their boot protocols.
static void boot_fallback(void) {
    struct model_hid kbd;
    keyboard_model(&kbd);
    static const uint8_t bare[] = { IN_ENDPOINT };
    set_interface(&kbd, TENDRIL_CLASS_HID, 1, 1, bare, sizeof(bare));
    struct tendril_hc *hc = start(&kbd.device);
    CHECK(boot_attached() && types(hc, &kbd));
    fake_hc_remove(hc);

    keyboard_model(&kbd);
    hook(&kbd, REPORT_DESC, TENDRIL_ERR_STALL);
    hc = start(&kbd.device);
    CHECK(boot_attached() && glue_logged("using the boot protocol"));
    fake_hc_remove(hc);

    // A report descriptor cut short is parsed as far as it goes.
    keyboard_model(&kbd);
    hook(&kbd, REPORT_DESC, TENDRIL_ERR_SHORT);
    hc = start(&kbd.device);
    CHECK(boot_attached() && glue_logged("report descriptor parsing failed"));
    fake_hc_remove(hc);

    struct model_hid m;
    model_hid_init(&m, garbage, sizeof(garbage), 2, TENDRIL_SPEED_LOW);
    hc = start(&m.device);
    CHECK(boot_attached());
    if (seen.hid != NULL) {
        CHECK(tendril_hid_kinds(seen.hid) == TENDRIL_HID_MOUSE);
    }
    fake_hc_remove(hc);
}

// An interface whose report descriptor cannot be had or parsed, and that is no
// boot one, is given up on, and its device still suspends and resumes.
static void setup_failures(void) {
    struct model_hid m;
    model_hid_init(&m, model_hid_mouse_desc, model_hid_mouse_desc_size, 0, TENDRIL_SPEED_FULL);
    hook(&m, REPORT_DESC, TENDRIL_ERR_STALL);
    struct tendril_hc *hc = start(&m.device);
    CHECK(seen.attaches == 0 && glue_logged("reading the report descriptor failed"));
    struct tendril_device *dev = tendril_hc_port_device(hc, 1);
    CHECK(dev != NULL);
    if (dev != NULL) {
        CHECK(tendril_device_suspend(dev, false, ignore, NULL) == TENDRIL_OK);
        fake_hc_run(hc, 50);
        CHECK(tendril_device_suspended(dev));
        CHECK(tendril_device_resume(dev, ignore, NULL) == TENDRIL_OK);
        fake_hc_run(hc, 100);
        CHECK(!tendril_device_suspended(dev));
    }
    fake_hc_remove(hc);

    model_hid_init(&m, garbage, sizeof(garbage), 0, TENDRIL_SPEED_FULL);
    hc = start(&m.device);
    CHECK(seen.attaches == 0 && glue_logged("report descriptor parsing failed"));
    fake_hc_remove(hc);
}

// Devices that refuse SET_PROTOCOL or SET_IDLE are used all the same, in
// either protocol.
static void refused_requests(void) {
    static const int requests[] = { TENDRIL_HID_REQ_SET_PROTOCOL, TENDRIL_HID_REQ_SET_IDLE };
    for (size_t i = 0; i < 2; i++) {
        for (size_t boot = 0; boot < 2; boot++) {
            struct model_hid kbd;
            keyboard_model(&kbd);
            hook(&kbd, requests[i], TENDRIL_ERR_STALL);
            uint32_t flags = boot != 0 ? TENDRIL_HID_BOOT_PROTOCOL : 0;
            struct tendril_hc *hc = start_with(&kbd.device, &callbacks, flags);
            CHECK(seen.attaches == 1 && types(hc, &kbd));
            fake_hc_remove(hc);
        }
    }
}

// A boot keyboard whose report descriptor has no keys is read through it.
static void keyboard_without_keys(void) {
    static const uint8_t desc[] = {
        USAGE_PAGE(1), USAGE(2), COLLECTION(1),
        USAGE_PAGE(9), USAGE_MIN(1), USAGE_MAX(3), LOGICAL_MIN(0), LOGICAL_MAX(1),
        REPORT_SIZE(1), REPORT_COUNT(3), INPUT(VARIABLE), REPORT_COUNT(5), INPUT(CONSTANT),
        USAGE_PAGE(1), USAGE(0x30), USAGE(0x31), LOGICAL_MIN(0x81), LOGICAL_MAX(0x7f),
        REPORT_SIZE(8), REPORT_COUNT(2), INPUT(0x06),
        USAGE_PAGE(8), USAGE(1), LOGICAL_MIN(0), LOGICAL_MAX(1), REPORT_COUNT(1),
        OUTPUT(VARIABLE),
        END_COLLECTION
    };
    struct model_hid m;
    model_hid_init(&m, desc, sizeof(desc), 1, TENDRIL_SPEED_FULL);
    struct tendril_hc *hc = start(&m.device);
    CHECK(seen.attaches == 1 && glue_logged("has no keys"));
    if (seen.hid != NULL) {
        CHECK(tendril_hid_kinds(seen.hid) == TENDRIL_HID_MOUSE);
        CHECK(!tendril_hid_boot_protocol(seen.hid));
    }
    fake_hc_remove(hc);
}

// Unplugged at each step of its setup, with the requests in flight failing at
// once or going unanswered until cancelled.
static void unplug_during_setup(void) {
    static const int requests[] = {
        REPORT_DESC, TENDRIL_HID_REQ_SET_PROTOCOL, TENDRIL_HID_REQ_SET_IDLE
    };
    for (size_t i = 0; i < 3; i++) {
        for (size_t silent = 0; silent < 2; silent++) {
            struct model_hid kbd;
            keyboard_model(&kbd);
            hook(&kbd, requests[i], MODEL_PENDING);
            struct tendril_hc *hc = plug(&kbd.device, &callbacks, 500);
            CHECK(seen.attaches == 0 && !tendril_hc_ready(hc));
            fake_hc_absent_silent(silent != 0);
            fake_hc_plug(hc, 1, NULL);
            fake_hc_run(hc, 200);
            CHECK(seen.attaches == seen.detaches);
            fake_hc_remove(hc);
        }
    }
}

// The controller failing with SET_IDLE in flight, the interface is set up
// again once it is back.
static void controller_fails_during_setup(void) {
    struct model_hid kbd;
    keyboard_model(&kbd);
    hook(&kbd, TENDRIL_HID_REQ_SET_IDLE, MODEL_PENDING);
    struct tendril_hc *hc = plug(&kbd.device, &callbacks, 500);
    CHECK(seen.attaches == 0);
    fake_hc_fail(hc);
    fake_hc_run(hc, 10);
    kbd.control_hook = NULL;
    CHECK(fake_hc_settle(hc, 5000));
    CHECK(seen.attaches == 1);
    fake_hc_remove(hc);
}

static struct tendril_hc *dying_hc;

// Gives the report queued, the controller failing as it does.
static int die_with_report(
    struct model_hid *hid,
    uint8_t address,
    uint8_t *data,
    size_t length,
    size_t *actual
) {
    (void)data;
    (void)length;
    (void)actual;
    if (address == 0x81 && hid->queue_count != 0) {
        hid->transfer_hook = NULL;
        fake_hc_fail(dying_hc);
    }
    return MODEL_HID_PASS;
}

// The controller failing as it gives an input report: the report comes
// through, and the interface is set up again once the controller is back.
static void controller_fails_with_report(void) {
    struct model_hid kbd;
    keyboard_model(&kbd);
    struct tendril_hc *hc = start(&kbd.device);
    dying_hc = hc;
    kbd.transfer_hook = die_with_report;
    model_hid_report(&kbd, key_a, sizeof(key_a));
    fake_hc_run(hc, 50);
    CHECK(seen.keys_down == 1);
    CHECK(fake_hc_settle(hc, 5000));
    CHECK(seen.attaches == 2 && seen.detaches == 1 && types(hc, &kbd));
    fake_hc_remove(hc);
}

// A device is not suspended while its interface is being set up.
static void suspend_during_setup(void) {
    struct model_hid kbd;
    keyboard_model(&kbd);
    hook(&kbd, TENDRIL_HID_REQ_SET_IDLE, MODEL_PENDING);
    struct tendril_hc *hc = plug(&kbd.device, &callbacks, 500);
    struct tendril_device *dev = tendril_hc_port_device(hc, 1);
    CHECK(dev != NULL);
    if (dev != NULL) {
        CHECK(tendril_device_suspend(dev, false, ignore, NULL) == TENDRIL_ERR_BUSY);
    }
    kbd.control_hook = NULL;
    CHECK(fake_hc_settle(hc, 5000));
    CHECK(seen.attaches == 1 && types(hc, &kbd));
    fake_hc_remove(hc);
}

// Input that fails, halting the endpoint or not, is asked for again.
static void input_errors(void) {
    static const int statuses[] = {
        TENDRIL_ERR_STALL, TENDRIL_ERR_BABBLE, TENDRIL_ERR_IO, TENDRIL_ERR_TIMEOUT
    };
    struct model_hid kbd;
    keyboard_model(&kbd);
    struct tendril_hc *hc = start(&kbd.device);
    for (size_t i = 0; i < 4; i++) {
        fail_input(&kbd, statuses[i], 1, false);
        fake_hc_run(hc, 50);
        CHECK(in_failures == 0);
        CHECK(types(hc, &kbd));
    }
    fake_hc_remove(hc);
}

// Input that keeps failing is given up on, until the device resumes.
static void input_gives_up(void) {
    struct model_hid kbd;
    keyboard_model(&kbd);
    struct tendril_hc *hc = start(&kbd.device);
    struct tendril_device *dev = tendril_hc_port_device(hc, 1);
    fail_input(&kbd, TENDRIL_ERR_STALL, SIZE_MAX, false);
    fake_hc_run(hc, 3000);
    CHECK(glue_logged("input keeps failing"));
    in_failures = 0;
    model_hid_report(&kbd, key_a, sizeof(key_a));
    fake_hc_run(hc, 100);
    CHECK(seen.keys_down == 0);
    if (dev != NULL) {
        CHECK(tendril_device_suspend(dev, false, ignore, NULL) == TENDRIL_OK);
        fake_hc_run(hc, 50);
        CHECK(tendril_device_resume(dev, ignore, NULL) == TENDRIL_OK);
        fake_hc_run(hc, 100);
    }
    CHECK(seen.keys_down == 1);
    fake_hc_remove(hc);
}

// A halt whose clear fails is cleared again before input is asked for.
static void clear_halt_fails(void) {
    struct model_hid kbd;
    keyboard_model(&kbd);
    struct tendril_hc *hc = start(&kbd.device);
    fail_input(&kbd, TENDRIL_ERR_STALL, 1, true);
    fake_hc_run(hc, 200);
    CHECK(in_failures == 0 && types(hc, &kbd));
    fake_hc_remove(hc);
}

// A halt whose clear takes longer than the retries that input is allowed:
// input waits for it, and goes on after it.
static void slow_clear(void) {
    struct model_hid kbd;
    keyboard_model(&kbd);
    struct tendril_hc *hc = start(&kbd.device);
    model_rules_clear();
    model_rules[0] = (struct model_rule){
        &kbd.device, 0x02, TENDRIL_REQ_CLEAR_FEATURE, 0, -1, 0, SIZE_MAX, MODEL_PENDING, NULL,
        0, 0
    };
    kbd.device.intercept = model_rules_intercept;
    fail_input(&kbd, TENDRIL_ERR_STALL, 1, false);
    fake_hc_run(hc, 2000);
    CHECK(model_rules[0].seen != 0);
    model_rules[0].count = 0;
    CHECK(in_failures == 0 && types(hc, &kbd));
    CHECK(!glue_logged("input keeps failing"));
    kbd.device.intercept = NULL;
    model_rules_clear();
    fake_hc_remove(hc);
}

static void refuse_resubmit(struct tendril_hid *hid) {
    (void)hid;
    report_action = NULL;
    glue_map_split(3);
    glue_fail_alloc(1);
}

// Input that cannot be asked for again, for want of memory, is retried.
static void submit_fails(void) {
    struct model_hid kbd;
    keyboard_model(&kbd);
    struct tendril_hc *hc = start(&kbd.device);
    report_action = refuse_resubmit;
    CHECK(types(hc, &kbd));
    glue_map_split(0);
    CHECK(types(hc, &kbd));
    fake_hc_remove(hc);
}

// A keyboard of numbered reports, with LEDs over two of them, an output report
// of another page, and a feature report.
static const uint8_t numbered_desc[] = {
    USAGE_PAGE(1), USAGE(6), COLLECTION(1),
    REPORT_ID(1),
    USAGE_PAGE(7), USAGE_MIN(0xe0), USAGE_MAX(0xe7), LOGICAL_MIN(0), LOGICAL_MAX(1),
    REPORT_SIZE(1), REPORT_COUNT(8), INPUT(VARIABLE),
    REPORT_SIZE(8), REPORT_COUNT(6), LOGICAL_MAX(0x65), USAGE_MIN(0), USAGE_MAX(0x65),
    INPUT(ARRAY),
    // LEDs 1 to 3, beside LED usages that are no keyboard LEDs.
    USAGE_PAGE(8), USAGE_MIN(1), USAGE_MAX(3), LOGICAL_MAX(1), REPORT_SIZE(1), REPORT_COUNT(3),
    OUTPUT(VARIABLE),
    USAGE(0), USAGE(6), REPORT_COUNT(2), OUTPUT(VARIABLE), REPORT_COUNT(3), OUTPUT(CONSTANT),
    // LEDs 4 and 5.
    REPORT_ID(2), USAGE_MIN(4), USAGE_MAX(5), REPORT_COUNT(2), OUTPUT(VARIABLE),
    REPORT_COUNT(6), OUTPUT(CONSTANT),
    // LEDs in an array, and another page's usages, are no keyboard LEDs.
    REPORT_ID(3), USAGE_MIN(1), USAGE_MAX(5), LOGICAL_MAX(5), REPORT_SIZE(8), REPORT_COUNT(1),
    OUTPUT(ARRAY),
    REPORT_ID(4), USAGE_PAGE(0x0c), USAGE(1), LOGICAL_MAX(1), OUTPUT(VARIABLE),
    REPORT_ID(5), USAGE(2), REPORT_COUNT(3), FEATURE(VARIABLE),
    END_COLLECTION
};

// Input reports without an ID that an input report has are dropped.
static void numbered_reports(void) {
    struct model_hid kbd;
    model_hid_init(&kbd, numbered_desc, sizeof(numbered_desc), 0, TENDRIL_SPEED_FULL);
    struct tendril_hc *hc = start(&kbd.device);
    CHECK(seen.attaches == 1);
    static const uint8_t key[] = { 1, 0, 0x04, 0, 0, 0, 0, 0 };
    static const uint8_t zero_id[] = { 0, 0, 0x05, 0, 0, 0, 0, 0 };
    static const uint8_t output_id[] = { 2, 0, 0x05, 0, 0, 0, 0, 0 };
    model_hid_report(&kbd, zero_id, sizeof(zero_id));
    model_hid_report(&kbd, output_id, sizeof(output_id));
    model_hid_report(&kbd, key, 0);
    model_hid_report(&kbd, key, sizeof(key));
    fake_hc_run(hc, 100);
    CHECK(seen.reports == 1 && seen.report_id == 1 && seen.report_size == 7);
    CHECK(seen.keys_down == 1 && seen.last_key == 0x04);
    fake_hc_remove(hc);
}

static void set_feature(struct model_hid *m, const uint8_t *data, size_t size) {
    memcpy(m->feature, data, size);
    m->feature_size = size;
}

// Gets a report into `buf`; whether it completed with `status` and `actual`.
static bool got(
    struct tendril_hc *hc,
    int type,
    uint8_t id,
    uint8_t *buf,
    size_t size,
    int status,
    size_t actual
) {
    size_t gets = seen.gets;
    int st = tendril_hid_get_report(seen.hid, type, id, buf, size, get_done, NULL);
    fake_hc_run(hc, 20);
    return st == TENDRIL_OK && seen.gets == gets + 1 && seen.get_status == status
        && seen.get_actual == actual;
}

// The interface's calls: what it is, reports read and written over the control
// pipe, and their argument checks.
static void calls(void) {
    struct model_hid kbd;
    model_hid_init(&kbd, numbered_desc, sizeof(numbered_desc), 0, TENDRIL_SPEED_FULL);
    struct tendril_hc *hc = start(&kbd.device);
    struct tendril_hid *hid = seen.hid;
    struct tendril_device *dev = tendril_hc_port_device(hc, 1);
    CHECK(hid != NULL && dev != NULL);
    if (hid == NULL || dev == NULL) {
        fake_hc_remove(hc);
        return;
    }
    CHECK(tendril_hid_interface(hid) == tendril_device_interface(dev, 0));
    CHECK(tendril_hid_kinds(hid) == TENDRIL_HID_KEYBOARD && !tendril_hid_boot_protocol(hid));
    const struct tendril_hid_report_desc *rd = tendril_hid_descriptor(hid);
    CHECK(rd != NULL && rd->numbered);
    int cookie = 0;
    tendril_hid_set_user(hid, &cookie);
    CHECK(tendril_hid_user(hid) == &cookie);

    // Numbered reports come without their ID byte, those of another ID are
    // refused, and replies short or empty are what they are.
    uint8_t buf[8] = { 0 };
    static const uint8_t feature[] = { 5, 0x11, 0x22, 0x33 };
    set_feature(&kbd, feature, sizeof(feature));
    CHECK(got(hc, TENDRIL_HID_FEATURE, 5, buf, 3, TENDRIL_OK, 3));
    CHECK(buf[0] == 0x11 && buf[2] == 0x33);
    kbd.feature[0] = 6;
    CHECK(got(hc, TENDRIL_HID_FEATURE, 5, buf, 3, TENDRIL_ERR_PROTOCOL, 0));
    kbd.feature[0] = 5;
    kbd.feature_size = 2;
    CHECK(got(hc, TENDRIL_HID_FEATURE, 5, buf, 8, TENDRIL_OK, 1));
    kbd.feature_size = 0;
    CHECK(got(hc, TENDRIL_HID_FEATURE, 5, buf, 3, TENDRIL_OK, 0));
    kbd.stall_get_report = true;
    CHECK(got(hc, TENDRIL_HID_FEATURE, 5, buf, 3, TENDRIL_ERR_STALL, 0));
    kbd.stall_get_report = false;
    // A report of no ID has no ID byte.
    set_feature(&kbd, feature, sizeof(feature));
    CHECK(got(hc, TENDRIL_HID_INPUT, 0, buf, 2, TENDRIL_OK, 2));
    CHECK(buf[0] == 5 && buf[1] == 0x11);
    // Without a completion callback.
    int st = tendril_hid_get_report(hid, TENDRIL_HID_FEATURE, 5, buf, 3, NULL, NULL);
    CHECK(st == TENDRIL_OK);
    fake_hc_run(hc, 20);
    st = tendril_hid_get_report(hid, TENDRIL_HID_FEATURE, 5, buf, 0xffff, get_done, NULL);
    CHECK(st == TENDRIL_ERR_INVALID);

    static const uint8_t out[] = { 0xaa, 0xbb, 0xcc };
    st = tendril_hid_set_report(hid, TENDRIL_HID_FEATURE, 5, out, 3, set_done, NULL);
    CHECK(st == TENDRIL_OK);
    fake_hc_run(hc, 20);
    CHECK(seen.sets == 1 && seen.set_status == TENDRIL_OK);
    CHECK(kbd.set_report_size == 4 && kbd.set_report[0] == 5 && kbd.set_report[3] == 0xcc);
    CHECK(kbd.set_report_value == (TENDRIL_HID_FEATURE << 8 | 5));
    // Output reports go over the control pipe without an interrupt OUT
    // endpoint.
    st = tendril_hid_set_report(hid, TENDRIL_HID_OUTPUT, 0, out, 1, NULL, NULL);
    CHECK(st == TENDRIL_OK);
    fake_hc_run(hc, 20);
    CHECK(kbd.set_report_size == 1 && kbd.set_report[0] == 0xaa);
    CHECK(kbd.set_report_value == TENDRIL_HID_OUTPUT << 8);
    st = tendril_hid_set_report(hid, TENDRIL_HID_OUTPUT, 0, out, 0xffff, set_done, NULL);
    CHECK(st == TENDRIL_ERR_INVALID);
    fake_hc_remove(hc);
}

// A report read in flight when the device goes completes all the same.
static void get_report_unplugged(void) {
    struct model_hid kbd;
    keyboard_model(&kbd);
    struct tendril_hc *hc = start(&kbd.device);
    hook(&kbd, TENDRIL_HID_REQ_GET_REPORT, MODEL_PENDING);
    uint8_t buf[4];
    CHECK(seen.hid != NULL);
    if (seen.hid != NULL) {
        int st = tendril_hid_get_report(
            seen.hid, TENDRIL_HID_FEATURE, 0, buf, sizeof(buf), get_done, NULL
        );
        CHECK(st == TENDRIL_OK);
    }
    fake_hc_run(hc, 20);
    fake_hc_plug(hc, 1, NULL);
    fake_hc_run(hc, 100);
    CHECK(seen.gets == 1 && seen.get_status != TENDRIL_OK && seen.detaches == 1);
    fake_hc_remove(hc);
}

// Each call on an interface going away fails.
static void calls_at_detach(void) {
    struct model_hid kbd;
    keyboard_model(&kbd);
    struct tendril_hc *hc = start_with(&kbd.device, &detach_calls, 0);
    CHECK(seen.attaches == 1);
    fake_hc_plug(hc, 1, NULL);
    fake_hc_run(hc, 100);
    CHECK(seen.detaches == 1);
    CHECK(seen.at_detach[0] == TENDRIL_ERR_NO_DEVICE);
    CHECK(seen.at_detach[1] == TENDRIL_ERR_NO_DEVICE);
    CHECK(seen.at_detach[2] == TENDRIL_ERR_NO_DEVICE);
    fake_hc_remove(hc);
}

// While the device is suspended, reports fail, and LEDs wait for it to resume.
static void calls_while_suspended(void) {
    struct model_hid kbd;
    keyboard_model(&kbd);
    struct tendril_hc *hc = start(&kbd.device);
    struct tendril_device *dev = tendril_hc_port_device(hc, 1);
    struct tendril_hid *hid = seen.hid;
    CHECK(dev != NULL && hid != NULL);
    if (dev == NULL || hid == NULL) {
        fake_hc_remove(hc);
        return;
    }
    CHECK(tendril_device_suspend(dev, false, ignore, NULL) == TENDRIL_OK);
    fake_hc_run(hc, 50);
    uint8_t buf[4];
    int st = tendril_hid_get_report(hid, TENDRIL_HID_FEATURE, 0, buf, sizeof(buf), get_done, NULL);
    CHECK(st == TENDRIL_ERR_SUSPENDED);
    CHECK(tendril_hid_set_leds(hid, TENDRIL_HID_LED_CAPS_LOCK) == TENDRIL_OK);
    fake_hc_run(hc, 50);
    CHECK(kbd.set_reports == 0);
    CHECK(tendril_device_resume(dev, ignore, NULL) == TENDRIL_OK);
    fake_hc_run(hc, 100);
    CHECK(kbd.set_reports == 1 && kbd.set_report[0] == TENDRIL_HID_LED_CAPS_LOCK);
    CHECK(types(hc, &kbd));
    fake_hc_remove(hc);
}

// LEDs over two output reports, an update asked for while one is under way
// sent whole after it.
static void leds_split(void) {
    struct model_hid kbd;
    model_hid_init(&kbd, numbered_desc, sizeof(numbered_desc), 0, TENDRIL_SPEED_FULL);
    struct tendril_hc *hc = start(&kbd.device);
    CHECK(seen.hid != NULL);
    if (seen.hid != NULL) {
        uint8_t leds = TENDRIL_HID_LED_NUM_LOCK | TENDRIL_HID_LED_CAPS_LOCK | TENDRIL_HID_LED_KANA;
        CHECK(tendril_hid_set_leds(seen.hid, leds) == TENDRIL_OK);
        fake_hc_run(hc, 100);
        CHECK(kbd.set_reports == 2 && kbd.set_report_size == 2);
        CHECK(kbd.set_report[0] == 2 && kbd.set_report[1] == 0x02);
        leds = TENDRIL_HID_LED_SCROLL_LOCK | TENDRIL_HID_LED_COMPOSE;
        CHECK(tendril_hid_set_leds(seen.hid, TENDRIL_HID_LED_NUM_LOCK) == TENDRIL_OK);
        CHECK(tendril_hid_set_leds(seen.hid, leds) == TENDRIL_OK);
        fake_hc_run(hc, 100);
        CHECK(kbd.set_reports == 5 && kbd.set_report[0] == 2 && kbd.set_report[1] == 0x01);
    }
    fake_hc_remove(hc);
}

// The OUT transfers on 0x02 go unanswered while hold_out is set.
static bool hold_out;

static int out_hook(
    struct model_hid *hid,
    uint8_t address,
    uint8_t *data,
    size_t length,
    size_t *actual
) {
    (void)hid;
    (void)data;
    (void)length;
    (void)actual;
    return address == 0x02 && hold_out ? MODEL_PENDING : MODEL_HID_PASS;
}

static void out_endpoint_model(struct model_hid *kbd) {
    keyboard_model(kbd);
    uint8_t lo = (uint8_t)model_hid_keyboard_desc_size;
    uint8_t hi = (uint8_t)(model_hid_keyboard_desc_size >> 8);
    const uint8_t rest[] = { HID_DESCRIPTOR(lo, hi), IN_ENDPOINT, OUT_ENDPOINT };
    set_interface(kbd, TENDRIL_CLASS_HID, 1, 1, rest, sizeof(rest));
    hold_out = false;
    kbd->transfer_hook = out_hook;
}

// Output reports, LEDs among them, go to an interrupt OUT endpoint, and
// feature reports over the control pipe.
static void out_endpoint(void) {
    struct model_hid kbd;
    out_endpoint_model(&kbd);
    struct tendril_hc *hc = start(&kbd.device);
    struct tendril_hid *hid = seen.hid;
    CHECK(hid != NULL);
    if (hid != NULL) {
        CHECK(tendril_hid_set_leds(hid, TENDRIL_HID_LED_CAPS_LOCK) == TENDRIL_OK);
        fake_hc_run(hc, 20);
        CHECK(kbd.out_reports == 1 && kbd.out_report[0] == TENDRIL_HID_LED_CAPS_LOCK);
        static const uint8_t out[] = { 0x05 };
        int st = tendril_hid_set_report(hid, TENDRIL_HID_OUTPUT, 0, out, 1, set_done, NULL);
        CHECK(st == TENDRIL_OK);
        fake_hc_run(hc, 20);
        CHECK(kbd.out_reports == 2 && seen.sets == 1 && seen.set_status == TENDRIL_OK);
        st = tendril_hid_set_report(hid, TENDRIL_HID_FEATURE, 0, out, 1, set_done, NULL);
        CHECK(st == TENDRIL_OK);
        fake_hc_run(hc, 20);
        CHECK(kbd.out_reports == 2 && kbd.set_reports == 1 && seen.sets == 2);
    }
    fake_hc_remove(hc);
}

// A mouse has no LEDs to set.
static void no_leds(void) {
    struct model_hid m;
    model_hid_init(&m, model_hid_mouse_desc, model_hid_mouse_desc_size, 2, TENDRIL_SPEED_LOW);
    struct tendril_hc *hc = start(&m.device);
    CHECK(seen.hid != NULL);
    if (seen.hid != NULL) {
        CHECK(tendril_hid_set_leds(seen.hid, TENDRIL_HID_LED_NUM_LOCK) == TENDRIL_ERR_UNSUPPORTED);
    }
    fake_hc_remove(hc);
}

// A suspend refused with an LED update in flight and another asked for: the
// keyboard, resumed at once, sends the second once the first is done.
static void leds_refused_suspend(void) {
    struct model_hid kbd;
    refused_keyboard(&kbd);
    hook(&kbd, TENDRIL_HID_REQ_SET_REPORT, MODEL_PENDING);
    struct tendril_hc *hc = start(&kbd.device);
    struct tendril_device *dev = tendril_hc_port_device(hc, 1);
    CHECK(dev != NULL && seen.hid != NULL);
    if (dev != NULL && seen.hid != NULL) {
        CHECK(tendril_hid_set_leds(seen.hid, TENDRIL_HID_LED_CAPS_LOCK) == TENDRIL_OK);
        CHECK(tendril_hid_set_leds(seen.hid, TENDRIL_HID_LED_NUM_LOCK) == TENDRIL_OK);
        fake_hc_run(hc, 20);
        CHECK(tendril_device_suspend(dev, false, ignore, NULL) == TENDRIL_ERR_BUSY);
        kbd.control_hook = NULL;
        fake_hc_run(hc, 100);
        CHECK(kbd.set_reports == 2 && kbd.set_report[0] == TENDRIL_HID_LED_NUM_LOCK);
        CHECK(types(hc, &kbd));
    }
    fake_hc_remove(hc);
}

// An LED update in flight when its device suspends, cancelled or finishing
// meanwhile, is sent again once it resumes.
static void leds_across_suspend(void) {
    for (size_t control = 0; control < 2; control++) {
        struct model_hid kbd;
        if (control != 0) {
            keyboard_model(&kbd);
            hook(&kbd, TENDRIL_HID_REQ_SET_REPORT, MODEL_PENDING);
        } else {
            out_endpoint_model(&kbd);
            hold_out = true;
        }
        struct tendril_hc *hc = start(&kbd.device);
        struct tendril_device *dev = tendril_hc_port_device(hc, 1);
        CHECK(dev != NULL && seen.hid != NULL);
        if (dev == NULL || seen.hid == NULL) {
            fake_hc_remove(hc);
            continue;
        }
        CHECK(tendril_hid_set_leds(seen.hid, TENDRIL_HID_LED_CAPS_LOCK) == TENDRIL_OK);
        fake_hc_run(hc, 20);
        CHECK(tendril_device_suspend(dev, false, ignore, NULL) == TENDRIL_OK);
        fake_hc_run(hc, 50);
        // The control request finishes while the suspend waits for it.
        kbd.control_hook = NULL;
        hold_out = false;
        fake_hc_run(hc, 50);
        CHECK(tendril_device_suspended(dev));
        size_t before = kbd.set_reports + kbd.out_reports;
        CHECK(tendril_device_resume(dev, ignore, NULL) == TENDRIL_OK);
        fake_hc_run(hc, 100);
        CHECK(kbd.set_reports + kbd.out_reports == before + 1);
        fake_hc_remove(hc);
    }
}

// An LED update in flight when the device goes, or its controller.
static void leds_unplugged(void) {
    // 0: the controller is removed; 1 and 2: the device is unplugged, its
    // requests failing at once or going unanswered until cancelled.
    for (size_t way = 0; way < 3; way++) {
        struct model_hid kbd;
        model_hid_init(&kbd, numbered_desc, sizeof(numbered_desc), 0, TENDRIL_SPEED_FULL);
        hook(&kbd, TENDRIL_HID_REQ_SET_REPORT, MODEL_PENDING);
        struct tendril_hc *hc = start(&kbd.device);
        CHECK(seen.hid != NULL);
        if (seen.hid != NULL) {
            CHECK(tendril_hid_set_leds(seen.hid, TENDRIL_HID_LED_KANA) == TENDRIL_OK);
        }
        fake_hc_run(hc, 20);
        if (way != 0) {
            fake_hc_absent_silent(way == 2);
            fake_hc_plug(hc, 1, NULL);
            fake_hc_run(hc, 100);
        }
        fake_hc_remove(hc);
        CHECK(seen.detaches == 1);
    }
}

// The second of two keyboards of a device, kept in its first's attach, and
// what tendril_hid_set_leds() gave on it twice while the first detached.
static struct tendril_hid *second_keyboard;
static int leds_at_detach[2];

static void on_attach_two(struct tendril_hid *hid) {
    if (seen.attaches == 1) {
        second_keyboard = hid;
    }
    on_attach(hid);
}

static void on_detach_two(struct tendril_hid *hid) {
    if (hid != second_keyboard && second_keyboard != NULL) {
        leds_at_detach[0] = tendril_hid_set_leds(second_keyboard, TENDRIL_HID_LED_NUM_LOCK);
        leds_at_detach[1] = tendril_hid_set_leds(second_keyboard, TENDRIL_HID_LED_CAPS_LOCK);
    }
    on_detach(hid);
}

static const struct tendril_hid_callbacks two_keyboards = {
    .attach = on_attach_two,
    .detach = on_detach_two,
    .key = on_key
};

static int second_pending(
    struct model_hid *hid,
    uint8_t address,
    uint8_t *data,
    size_t length,
    size_t *actual
) {
    (void)hid;
    (void)data;
    (void)length;
    (void)actual;
    return address == 0x82 ? MODEL_PENDING : MODEL_HID_PASS;
}

// LEDs set on a keyboard of a device gone but not yet detached fail each time,
// none of them left to be sent.
static void leds_gone(void) {
    uint8_t lo = (uint8_t)model_hid_keyboard_desc_size;
    uint8_t hi = (uint8_t)(model_hid_keyboard_desc_size >> 8);
    const uint8_t config[] = {
        9, TENDRIL_DT_CONFIGURATION, 59, 0, 2, 1, 0, 0xa0, 50,
        9, TENDRIL_DT_INTERFACE, 0, 0, 1, TENDRIL_CLASS_HID, 1, 1, 0,
        9, TENDRIL_DT_HID, 0x11, 0x01, 0, 1, TENDRIL_DT_HID_REPORT, lo, hi,
        7, TENDRIL_DT_ENDPOINT, 0x81, TENDRIL_ENDPOINT_XFER_INT, 8, 0, 4,
        9, TENDRIL_DT_INTERFACE, 1, 0, 1, TENDRIL_CLASS_HID, 1, 1, 0,
        9, TENDRIL_DT_HID, 0x11, 0x01, 0, 1, TENDRIL_DT_HID_REPORT, lo, hi,
        7, TENDRIL_DT_ENDPOINT, 0x82, TENDRIL_ENDPOINT_XFER_INT, 8, 0, 4
    };
    struct model_hid kbd;
    keyboard_model(&kbd);
    kbd.configs[0] = config;
    kbd.transfer_hook = second_pending;
    second_keyboard = NULL;
    struct tendril_hc *hc = start_with(&kbd.device, &two_keyboards, 0);
    CHECK(seen.attaches == 2);
    fake_hc_plug(hc, 1, NULL);
    fake_hc_run(hc, 100);
    CHECK(seen.detaches == 2);
    CHECK(leds_at_detach[0] == TENDRIL_ERR_NO_DEVICE);
    CHECK(leds_at_detach[1] == TENDRIL_ERR_NO_DEVICE);
    fake_hc_remove(hc);
}

static void suspend_now(struct tendril_hid *hid) {
    report_action = NULL;
    struct tendril_device *dev = tendril_interface_device(tendril_hid_interface(hid));
    CHECK(tendril_device_suspend(dev, false, ignore, NULL) == TENDRIL_OK);
}

// A device suspended from an input report's callback is asked for no more
// input until it resumes.
static void suspend_in_callback(void) {
    struct model_hid kbd;
    keyboard_model(&kbd);
    struct tendril_hc *hc = start(&kbd.device);
    struct tendril_device *dev = tendril_hc_port_device(hc, 1);
    report_action = suspend_now;
    model_hid_report(&kbd, key_a, sizeof(key_a));
    model_hid_report(&kbd, no_keys, sizeof(no_keys));
    fake_hc_run(hc, 100);
    CHECK(seen.keys_down == 1 && seen.keys_up == 0);
    CHECK(dev != NULL && tendril_device_suspended(dev));
    if (dev != NULL) {
        CHECK(tendril_device_resume(dev, ignore, NULL) == TENDRIL_OK);
    }
    fake_hc_run(hc, 100);
    CHECK(seen.keys_up == 1);
    fake_hc_remove(hc);
}

static struct tendril_hc *callback_hc;

static void unplug_now(struct tendril_hid *hid) {
    report_action = NULL;
    struct tendril_device *dev = tendril_interface_device(tendril_hid_interface(hid));
    fake_hc_plug(callback_hc, 1, NULL);
    for (size_t i = 0; i < 4; i++) {
        (void)tendril_hc_poll(callback_hc);
    }
    CHECK(tendril_device_gone(dev));
}

// A device unplugged while an input report's callback polls the controller,
// nested, detaches there, and no callback follows.
static void unplug_in_callback(void) {
    struct model_hid kbd;
    keyboard_model(&kbd);
    struct tendril_hc *hc = start(&kbd.device);
    callback_hc = hc;
    report_action = unplug_now;
    model_hid_report(&kbd, key_a, sizeof(key_a));
    fake_hc_run(hc, 100);
    CHECK(seen.detaches == 1 && seen.keys_down == 0);
    fake_hc_remove(hc);
}

// Polls the controller, nested, the fake clock moving a millisecond each time,
// until the device is suspended or not, as `suspended` asks.
static void poll_until(struct tendril_device *dev, bool suspended) {
    for (size_t i = 0; i < 1000 && tendril_device_suspended(dev) != suspended; i++) {
        glue_set_now(glue_time() + 1000000);
        (void)tendril_hc_poll(callback_hc);
    }
    CHECK(tendril_device_suspended(dev) == suspended);
}

static void suspend_nested(struct tendril_hid *hid) {
    report_action = NULL;
    struct tendril_device *dev = tendril_interface_device(tendril_hid_interface(hid));
    CHECK(tendril_device_suspend(dev, false, ignore, NULL) == TENDRIL_OK);
    poll_until(dev, true);
}

static void suspend_resume_nested(struct tendril_hid *hid) {
    suspend_nested(hid);
    struct tendril_device *dev = tendril_interface_device(tendril_hid_interface(hid));
    CHECK(tendril_device_resume(dev, ignore, NULL) == TENDRIL_OK);
    poll_until(dev, false);
}

static void unplug_nested(struct tendril_hid *hid) {
    (void)hid;
    fake_hc_plug(callback_hc, 1, NULL);
    for (size_t i = 0; i < 4; i++) {
        (void)tendril_hc_poll(callback_hc);
    }
}

// What the attach callback does after it is recorded.
static void (*attach_action)(struct tendril_hid *hid);

static void on_attach_act(struct tendril_hid *hid) {
    on_attach(hid);
    if (attach_action != NULL) {
        attach_action(hid);
    }
}

static const struct tendril_hid_callbacks attach_acts = {
    .attach = on_attach_act,
    .detach = on_detach,
    .report = on_report,
    .key = on_key
};

static struct tendril_hc *start_acting(
    struct model_hid *kbd,
    void (*act)(struct tendril_hid *hid)
) {
    memset(&seen, 0, sizeof(struct seen));
    report_action = NULL;
    attach_action = act;
    tendril_hid_register(&attach_acts, 0);
    struct tendril_hc *hc = fake_hc_add(1);
    callback_hc = hc;
    fake_hc_plug(hc, 1, &kbd->device);
    CHECK(fake_hc_settle(hc, 5000));
    return hc;
}

// A device suspended and resumed while the attach callback, or an input
// report's, polls the controller, nested, goes on giving input once the
// callback returns, and one only suspended there gives it once resumed.
static void suspend_resume_in_callback(void) {
    for (size_t way = 0; way < 3; way++) {
        static void (*const acts[])(struct tendril_hid *hid) = {
            NULL, suspend_resume_nested, suspend_nested
        };
        struct model_hid kbd;
        keyboard_model(&kbd);
        struct tendril_hc *hc = start_acting(&kbd, acts[way]);
        struct tendril_device *dev = tendril_hc_port_device(hc, 1);
        if (way == 0) {
            report_action = suspend_resume_nested;
            model_hid_report(&kbd, key_a, sizeof(key_a));
            model_hid_report(&kbd, no_keys, sizeof(no_keys));
            fake_hc_run(hc, 100);
            CHECK(seen.keys_down == 1 && seen.keys_up == 1);
        }
        if (way == 2) {
            CHECK(dev != NULL && tendril_device_resume(dev, ignore, NULL) == TENDRIL_OK);
            fake_hc_run(hc, 100);
        }
        CHECK(types(hc, &kbd));
        fake_hc_remove(hc);
        CHECK(seen.detaches == 1);
    }
}

// A device unplugged while the attach callback polls the controller, nested,
// detaches there, and is asked for no input.
static void unplug_in_attach(void) {
    struct model_hid kbd;
    keyboard_model(&kbd);
    struct tendril_hc *hc = start_acting(&kbd, unplug_nested);
    CHECK(seen.attaches == 1 && seen.detaches == 1);
    model_hid_report(&kbd, key_a, sizeof(key_a));
    fake_hc_run(hc, 100);
    CHECK(seen.keys_down == 0 && kbd.queue_count == 1);
    fake_hc_remove(hc);
}

// System sleep and wake, with a retry of failed input pending.
static void system_sleep(void) {
    struct model_hid kbd;
    keyboard_model(&kbd);
    struct tendril_hc *hc = start(&kbd.device);
    fail_input(&kbd, TENDRIL_ERR_TIMEOUT, 1, false);
    fake_hc_run(hc, 5);
    CHECK(in_failures == 0);
    CHECK(tendril_hc_suspend(hc, false) == TENDRIL_OK);
    CHECK(tendril_hc_resume(hc) == TENDRIL_OK);
    CHECK(types(hc, &kbd));
    fake_hc_remove(hc);
}

// A HID device plugged in, typed on, with its LEDs set and reports read and
// written, then unplugged, the `fail`th allocation from its plugging in
// failing and DMA mappings cut at `split`, and the driver registered with
// `flags`; the allocations it made.
static size_t story(size_t fail, size_t split, uint32_t flags) {
    struct model_hid kbd;
    model_hid_init(&kbd, numbered_desc, sizeof(numbered_desc), 1, TENDRIL_SPEED_FULL);
    uint8_t lo = (uint8_t)sizeof(numbered_desc);
    uint8_t hi = (uint8_t)(sizeof(numbered_desc) >> 8);
    const uint8_t rest[] = { HID_DESCRIPTOR(lo, hi), IN_ENDPOINT, OUT_ENDPOINT };
    set_interface(&kbd, TENDRIL_CLASS_HID, 1, 1, rest, sizeof(rest));
    memset(&seen, 0, sizeof(struct seen));
    report_action = NULL;
    tendril_hid_register(&callbacks, flags);
    struct tendril_hc *hc = fake_hc_add(1);
    glue_map_split(split);
    size_t before = glue_allocations();
    glue_fail_alloc(fail);
    fake_hc_plug(hc, 1, &kbd.device);
    (void)fake_hc_settle(hc, 5000);
    static const uint8_t key[] = { 1, 0, 0x04, 0, 0, 0, 0, 0 };
    model_hid_report(&kbd, key, sizeof(key));
    fake_hc_run(hc, 50);
    if (seen.hid != NULL) {
        uint8_t buf[] = { 1, 2, 3, 4 };
        uint8_t leds = TENDRIL_HID_LED_CAPS_LOCK | TENDRIL_HID_LED_KANA;
        (void)tendril_hid_set_leds(seen.hid, leds);
        (void)tendril_hid_get_report(seen.hid, TENDRIL_HID_FEATURE, 5, buf, 3, get_done, NULL);
        (void)tendril_hid_set_report(seen.hid, TENDRIL_HID_OUTPUT, 4, buf, 1, set_done, NULL);
        (void)tendril_hid_set_report(seen.hid, TENDRIL_HID_FEATURE, 5, buf, 3, set_done, NULL);
        fake_hc_run(hc, 100);
    }
    fake_hc_plug(hc, 1, NULL);
    fake_hc_run(hc, 100);
    size_t used = glue_allocations() - before;
    glue_fail_alloc(0);
    fake_hc_remove(hc);
    CHECK(glue_outstanding() == 0);
    CHECK(seen.attaches == seen.detaches);
    return used;
}

// Every allocation from a device's plugging in to its unplugging failing in
// turn, with DMA mappings whole and in pieces that need bounce buffers, and in
// the boot protocol.
static void out_of_memory(void) {
    for (size_t run = 0; run < 3; run++) {
        size_t split = run == 1 ? 3 : 0;
        uint32_t flags = run == 2 ? TENDRIL_HID_BOOT_PROTOCOL : 0;
        size_t total = story(0, split, flags);
        CHECK(total > 20);
        for (size_t i = 1; i <= total; i++) {
            (void)story(i, split, flags);
        }
    }
}

static const struct check_case cases[] = {
    { "keyboard", keyboard },
    { "mouse", mouse },
    { "touch_parallel", touch_parallel },
    { "touch_hybrid", touch_hybrid },
    { "touch_small", touch_small },
    { "touch_serial", touch_serial },
    { "suspend_out_of_memory", suspend_out_of_memory },
    { "suspend_refused", suspend_refused },
    { "no_set_idle", no_set_idle },
    { "without_callbacks", without_callbacks },
    { "boot_protocol", boot_protocol },
    { "quirks", quirks },
    { "refused", refused },
    { "descriptor_search", descriptor_search },
    { "boot_fallback", boot_fallback },
    { "setup_failures", setup_failures },
    { "refused_requests", refused_requests },
    { "keyboard_without_keys", keyboard_without_keys },
    { "unplug_during_setup", unplug_during_setup },
    { "controller_fails_during_setup", controller_fails_during_setup },
    { "controller_fails_with_report", controller_fails_with_report },
    { "suspend_during_setup", suspend_during_setup },
    { "input_errors", input_errors },
    { "input_gives_up", input_gives_up },
    { "clear_halt_fails", clear_halt_fails },
    { "slow_clear", slow_clear },
    { "submit_fails", submit_fails },
    { "numbered_reports", numbered_reports },
    { "calls", calls },
    { "get_report_unplugged", get_report_unplugged },
    { "calls_at_detach", calls_at_detach },
    { "calls_while_suspended", calls_while_suspended },
    { "leds_split", leds_split },
    { "out_endpoint", out_endpoint },
    { "no_leds", no_leds },
    { "leds_refused_suspend", leds_refused_suspend },
    { "leds_across_suspend", leds_across_suspend },
    { "leds_unplugged", leds_unplugged },
    { "leds_gone", leds_gone },
    { "suspend_in_callback", suspend_in_callback },
    { "unplug_in_callback", unplug_in_callback },
    { "suspend_resume_in_callback", suspend_resume_in_callback },
    { "unplug_in_attach", unplug_in_attach },
    { "system_sleep", system_sleep },
    { "out_of_memory", out_of_memory }
};

int main(int argc, char **argv) {
    return check_main(argc, argv, cases, sizeof(cases) / sizeof(struct check_case));
}
