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

// The HID class driver: keyboards, mice, LEDs, touch screens, and unplugging.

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

struct seen {
    struct tendril_hid *hid;
    size_t attaches;
    size_t detaches;
    size_t keys_down;
    size_t keys_up;
    uint16_t last_key;
    size_t pointers;
    int32_t dx;
    int32_t dy;
    uint32_t buttons;
    bool held_at_detach;
    size_t digitiser_events;
    size_t contacts;
    uint32_t ids[TENDRIL_HID_MAX_CONTACTS];
};

static struct seen seen;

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

static void on_key(struct tendril_hid *hid, uint16_t key, bool pressed, uint8_t modifiers) {
    (void)hid;
    (void)modifiers;
    seen.last_key = key;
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

static const struct tendril_hid_callbacks callbacks = {
    .attach = on_attach,
    .detach = on_detach,
    .key = on_key,
    .pointer = on_pointer,
    .digitiser = on_digitiser
};

static struct tendril_hc *start(struct model_device *model) {
    memset(&seen, 0, sizeof(struct seen));
    tendril_hid_register(&callbacks, 0);
    struct tendril_hc *hc = fake_hc_add(1);
    fake_hc_plug(hc, 1, model);
    CHECK(fake_hc_settle(hc, 5000));
    return hc;
}

static void keyboard(void) {
    struct model_hid kbd;
    model_hid_init(
        &kbd, model_hid_keyboard_desc, model_hid_keyboard_desc_size, 1, TENDRIL_SPEED_FULL
    );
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

static void ignore(void *ctx, int status) {
    (void)ctx;
    (void)status;
}

// A suspend that runs out of memory leaves the keyboard as it was.
static void suspend_out_of_memory(void) {
    struct model_hid kbd;
    model_hid_init(
        &kbd, model_hid_keyboard_desc, model_hid_keyboard_desc_size, 1, TENDRIL_SPEED_FULL
    );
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

// A keyboard beside an interface whose driver refuses to be suspended: the
// keyboard, asked first, is resumed with its input still in flight.
static void suspend_refused(void) {
    static const uint8_t composite[] = {
        9, TENDRIL_DT_CONFIGURATION, 43, 0, 2, 1, 0, 0xa0, 50,
        9, TENDRIL_DT_INTERFACE, 0, 0, 1, TENDRIL_CLASS_HID, 1, 1, 0,
        9, 0x21, 0x11, 0x01, 0, 1, 0x22, 63, 0,
        7, TENDRIL_DT_ENDPOINT, 0x81, TENDRIL_ENDPOINT_XFER_INT, 8, 0, 4,
        9, TENDRIL_DT_INTERFACE, 1, 0, 0, TENDRIL_CLASS_VENDOR, 0, 0, 0
    };
    struct model_hid kbd;
    model_hid_init(
        &kbd, model_hid_keyboard_desc, model_hid_keyboard_desc_size, 1, TENDRIL_SPEED_FULL
    );
    kbd.device_desc[10] = 0x03;
    kbd.device_desc[11] = 0x02;
    kbd.configs[0] = composite;
    tendril_driver_register(&refuser);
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
    model_hid_init(
        &kbd, model_hid_keyboard_desc, model_hid_keyboard_desc_size, 1, TENDRIL_SPEED_FULL
    );
    kbd.device_desc[10] = 0x02;
    kbd.device_desc[11] = 0x02;
    kbd.idle = 0x55;
    struct tendril_hc *hc = start(&kbd.device);
    CHECK(seen.attaches == 1);
    CHECK(kbd.idle == 0x55);
    fake_hc_remove(hc);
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
    { "no_set_idle", no_set_idle }
};

int main(int argc, char **argv) {
    return check_main(argc, argv, cases, sizeof(cases) / sizeof(struct check_case));
}
