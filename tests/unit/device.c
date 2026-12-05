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

// Enumeration: descriptors the device refuses, cuts short, or gets wrong, BOS,
// languages, and strings, which configuration is chosen and whether the port
// can power it, interfaces and endpoints as descriptors give them, hubs left
// unused, the controller's operations failing, controllers that address
// devices themselves, and the label printer that switches modes.

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <tendril/spec.h>
#include <tendril/tendril.h>
#include <host/check.h>
#include <host/fake_hc.h>
#include <host/glue.h>
#include <host/model.h>

#include "../../src/core.h"

#define NEVER (-1)
#define STD_IN (TENDRIL_DIR_IN | TENDRIL_TYPE_STANDARD | TENDRIL_RECIP_DEVICE)
#define STD_OUT (TENDRIL_DIR_OUT | TENDRIL_TYPE_STANDARD | TENDRIL_RECIP_DEVICE)

struct op {
    bool done;
    int status;
};

// A device of up to eight configurations, its descriptors changed as each case
// needs.
static uint8_t device_desc[18];
static const uint8_t *configs[8];
static uint8_t bos[32];
static struct model_device plain;
static const char *const plain_strings[] = { "Tendril", "Plain", "P1" };

static const uint8_t vendor_config[] = {
    9, TENDRIL_DT_CONFIGURATION, 25, 0, 1, 1, 0, 0x80, 50,
    9, TENDRIL_DT_INTERFACE, 0, 0, 1, TENDRIL_CLASS_VENDOR, 0, 0, 0,
    7, TENDRIL_DT_ENDPOINT, 0x81, TENDRIL_ENDPOINT_XFER_BULK, 0x00, 0x02, 0
};

static void plain_init(int speed) {
    static const uint8_t device[] = {
        18, TENDRIL_DT_DEVICE, 0x00, 0x02, 0, 0, 0, 64,
        0x34, 0x12, 0x00, 0x04, 0x00, 0x01, 1, 2, 3, 1
    };
    memcpy(device_desc, device, sizeof(device));
    if (speed == TENDRIL_SPEED_LOW) {
        device_desc[7] = 8;
    }
    memset(&plain, 0, sizeof(struct model_device));
    configs[0] = vendor_config;
    plain.speed = speed;
    plain.device = device_desc;
    plain.configs = configs;
    plain.num_configs = 1;
    plain.strings = plain_strings;
    plain.num_strings = 3;
}

static struct model_rule *rule(
    struct model_device *model,
    uint8_t type,
    uint8_t request,
    int value,
    size_t count,
    int status
) {
    for (size_t i = 0; i < MODEL_RULES; i++) {
        struct model_rule *r = &model_rules[i];
        if (r->count == 0) {
            memset(r, 0, sizeof(struct model_rule));
            r->model = model;
            r->type = type;
            r->request = request;
            r->value = value;
            r->index = -1;
            r->count = count;
            r->status = status;
            model->intercept = model_rules_intercept;
            return r;
        }
    }
    CHECK(false);
    return &model_rules[0];
}

static struct model_rule *reply(
    struct model_device *model,
    int value,
    size_t count,
    const uint8_t *data,
    size_t size
) {
    struct model_rule *r = rule(model, STD_IN, TENDRIL_REQ_GET_DESCRIPTOR, value, count, 0);
    r->reply = data;
    r->reply_size = size;
    return r;
}

static void op_done(void *ctx, int status) {
    struct op *op = ctx;
    op->done = true;
    op->status = status;
}

static bool op_finished(void *ctx) {
    const struct op *op = ctx;
    return op->done;
}

static int finish(struct tendril_hc *hc, struct op *op, int st) {
    op->done = false;
    if (st != TENDRIL_OK) {
        return st;
    }
    if (!fake_hc_run_until(hc, op_finished, op, 10000)) {
        return NEVER;
    }
    return op->status;
}

static bool rule_seen(void *ctx) {
    const struct model_rule *r = ctx;
    return r->count == 0;
}

static struct tendril_hc *add(void) {
    struct tendril_hc *hc = fake_hc_add(1);
    CHECK(hc != NULL);
    return hc;
}

// The device plugged in, given time to be enumerated as far as it goes.
static struct tendril_device *plug(struct tendril_hc *hc) {
    fake_hc_plug(hc, 1, &plain);
    fake_hc_run(hc, 3000);
    CHECK(fake_hc_settle(hc, 10000));
    return tendril_hc_port_device(hc, 1);
}

static void unplug(struct tendril_hc *hc) {
    fake_hc_plug(hc, 1, NULL);
    fake_hc_run(hc, 100);
    model_rules_clear();
    plain.intercept = NULL;
}

// The device descriptor refused, of the wrong type, or cut short, at the first
// read and at the second; each fails one enumeration, the next going through.
static void device_descriptors(void) {
    struct tendril_hc *hc = add();
    if (hc == NULL) {
        return;
    }
    static const uint8_t wrong[18] = { 18, TENDRIL_DT_CONFIGURATION, 0, 2, 0, 0, 0, 64 };
    static const uint8_t no_configs[18] = { 18, TENDRIL_DT_DEVICE, 0, 2, 0, 0, 0, 64 };
    for (size_t i = 0; i < 7; i++) {
        plain_init(TENDRIL_SPEED_HIGH);
        struct model_rule *r;
        switch (i) {
            case 0: {
                r = rule(&plain, STD_IN, TENDRIL_REQ_GET_DESCRIPTOR, 0x0100, 1, TENDRIL_ERR_STALL);
                break;
            }
            case 1: {
                r = reply(&plain, 0x0100, 1, wrong, 8);
                break;
            }
            case 2: {
                r = reply(&plain, 0x0100, 1, device_desc, 4);
                break;
            }
            case 3: {
                r = rule(&plain, STD_IN, TENDRIL_REQ_GET_DESCRIPTOR, 0x0100, 1, TENDRIL_ERR_STALL);
                r->skip = 1;
                break;
            }
            case 4: {
                r = reply(&plain, 0x0100, 1, device_desc, 10);
                r->skip = 1;
                break;
            }
            case 5: {
                r = reply(&plain, 0x0100, 1, wrong, 18);
                r->skip = 1;
                break;
            }
            default: {
                r = reply(&plain, 0x0100, 1, no_configs, 18);
                r->skip = 1;
                break;
            }
        }
        CHECK(plug(hc) != NULL && r->seen == 1);
        unplug(hc);
    }
    CHECK(glue_logged("parsing the device descriptor failed"));
    fake_hc_remove(hc);
}

// Packet sizes of endpoint 0 at full speed, as the device descriptor gives
// them, rounded down to one full speed allows.
static void ep0_sizes(void) {
    struct tendril_hc *hc = add();
    if (hc == NULL) {
        return;
    }
    static const uint8_t given[] = { 8, 9, 16, 32, 64, 0 };
    static const size_t got[] = { 8, 8, 16, 32, 64, 64 };
    for (size_t i = 0; i < sizeof(given); i++) {
        plain_init(TENDRIL_SPEED_FULL);
        device_desc[7] = given[i];
        struct tendril_device *dev = plug(hc);
        CHECK(dev != NULL && tendril_endpoint_max_packet(tendril_device_ep0(dev)) == got[i]);
        unplug(hc);
    }
    fake_hc_remove(hc);
}

// A device claiming more configurations than are read, and configuration
// descriptors refused, cut short, of the wrong type, too short by their own
// length, or malformed.
static uint8_t numbered[8][25];

static void configurations(void) {
    struct tendril_hc *hc = add();
    if (hc == NULL) {
        return;
    }
    plain_init(TENDRIL_SPEED_HIGH);
    for (size_t i = 0; i < 8; i++) {
        memcpy(numbered[i], vendor_config, sizeof(vendor_config));
        numbered[i][5] = (uint8_t)(i + 1);
        configs[i] = numbered[i];
    }
    plain.num_configs = 8;
    device_desc[17] = 9;
    struct tendril_device *dev = plug(hc);
    CHECK(dev != NULL && tendril_device_config_descriptor(dev, 7) != NULL);
    CHECK(dev != NULL && tendril_device_config_descriptor(dev, 8) == NULL);
    unplug(hc);
    static const uint8_t wrong[] = { 9, TENDRIL_DT_DEVICE, 25, 0, 1, 1, 0, 0x80, 50 };
    static const uint8_t tiny[] = { 9, TENDRIL_DT_CONFIGURATION, 4, 0, 0, 1, 0, 0x80, 50 };
    for (size_t i = 0; i < 4; i++) {
        plain_init(TENDRIL_SPEED_HIGH);
        struct model_rule *r;
        switch (i) {
            case 0: {
                r = rule(&plain, STD_IN, TENDRIL_REQ_GET_DESCRIPTOR, 0x0200, 1, TENDRIL_ERR_STALL);
                break;
            }
            case 1: {
                r = reply(&plain, 0x0200, 1, vendor_config, 4);
                break;
            }
            case 2: {
                r = reply(&plain, 0x0200, 1, wrong, 9);
                break;
            }
            default: {
                r = rule(&plain, STD_IN, TENDRIL_REQ_GET_DESCRIPTOR, 0x0200, 1, TENDRIL_ERR_STALL);
                r->skip = 1;
                break;
            }
        }
        CHECK(plug(hc) != NULL && r->seen == 1);
        unplug(hc);
    }
    CHECK(glue_logged("reading a configuration descriptor failed"));
    // wTotalLength too short to hold even itself: the configuration is read as
    // its first 9 bytes, without interfaces.
    plain_init(TENDRIL_SPEED_HIGH);
    reply(&plain, 0x0200, 1, tiny, 9);
    dev = plug(hc);
    CHECK(dev != NULL && tendril_device_num_interfaces(dev) == 0);
    CHECK(dev != NULL && tendril_device_active_config(dev) != NULL);
    unplug(hc);
    // Malformed, read whole shorter than its head: passed over, leaving none
    // to use.
    plain_init(TENDRIL_SPEED_HIGH);
    reply(&plain, 0x0200, 1, vendor_config, 5)->skip = 1;
    dev = plug(hc);
    CHECK(glue_logged("configuration 0 is malformed") && dev != NULL);
    CHECK(dev != NULL && tendril_device_config_status(dev) == TENDRIL_ERR_UNSUPPORTED);
    unplug(hc);
    fake_hc_remove(hc);
}

// A BOS read where bcdUSB is 2.01 or later: refused, cut short, of the wrong
// type, too short by its own length, refused whole, or cut short whole, then
// kept as read; with strings left out by a quirk.
static void bos_reads(void) {
    struct tendril_hc *hc = add();
    if (hc == NULL) {
        return;
    }
    static const uint8_t bos_desc[] = {
        5, TENDRIL_DT_BOS, 12, 0, 1, 7, TENDRIL_DT_DEVICE_CAPABILITY, 2, 0x02, 0, 0, 0
    };
    static const uint8_t wrong[] = {
        5, TENDRIL_DT_DEVICE, 12, 0, 1
    };
    static const uint8_t tiny[] = {
        5, TENDRIL_DT_BOS, 3, 0, 1
    };
    for (size_t i = 0; i < 8; i++) {
        plain_init(TENDRIL_SPEED_HIGH);
        device_desc[2] = 0x01;
        memcpy(bos, bos_desc, sizeof(bos_desc));
        plain.bos = bos;
        switch (i) {
            case 1: {
                rule(&plain, STD_IN, TENDRIL_REQ_GET_DESCRIPTOR, 0x0f00, 1, TENDRIL_ERR_STALL);
                break;
            }
            case 2: {
                reply(&plain, 0x0f00, 1, bos_desc, 3);
                break;
            }
            case 3: {
                reply(&plain, 0x0f00, 1, wrong, sizeof(wrong));
                break;
            }
            case 4: {
                reply(&plain, 0x0f00, 1, tiny, sizeof(tiny));
                break;
            }
            case 5: {
                struct model_rule *r = rule(
                    &plain, STD_IN, TENDRIL_REQ_GET_DESCRIPTOR, 0x0f00, 1, TENDRIL_ERR_STALL
                );
                r->skip = 1;
                break;
            }
            case 6: {
                reply(&plain, 0x0f00, 1, wrong, sizeof(wrong))->skip = 1;
                break;
            }
            case 7: {
                reply(&plain, 0x0f00, 1, bos_desc, 8)->skip = 1;
                break;
            }
            default: {
                break;
            }
        }
        struct tendril_device *dev = plug(hc);
        const struct tendril_bos_descriptor *bd = dev != NULL ? tendril_device_bos(dev) : NULL;
        CHECK(dev != NULL && (bd != NULL) == (i == 0 || i == 7));
        CHECK(bd == NULL || tendril_le16(bd->total_length) == (i == 0 ? 12 : 8));
        CHECK(dev != NULL && tendril_device_product(dev) != NULL);
        unplug(hc);
    }
    static const struct tendril_quirk rows[] = {
        { 0x1234, 0x0401, 0x0000, 0xffff, TENDRIL_DEV_QUIRK_NO_STRINGS }
    };
    static struct tendril_quirk_list list = { rows, 1, NULL };
    CHECK(tendril_quirks_add(TENDRIL_QUIRKS_DEVICE, &list) == TENDRIL_OK);
    plain_init(TENDRIL_SPEED_HIGH);
    device_desc[2] = 0x01;
    device_desc[10] = 0x01;
    plain.bos = bos;
    struct tendril_device *dev = plug(hc);
    CHECK(dev != NULL && tendril_device_bos(dev) != NULL && tendril_device_product(dev) == NULL);
    unplug(hc);
    fake_hc_remove(hc);
}

// Languages: none listed, a list refused, cut short, or of the wrong type,
// where no strings are read at enumeration, and later reads take US English;
// US English preferred where listed, the first language otherwise.
static void languages(void) {
    struct tendril_hc *hc = add();
    if (hc == NULL) {
        return;
    }
    static const uint8_t empty[] = { 2, TENDRIL_DT_STRING };
    static const uint8_t wrong[] = { 4, TENDRIL_DT_DEVICE, 0x09, 0x04 };
    static const uint8_t two[] = { 6, TENDRIL_DT_STRING, 0x07, 0x04, 0x09, 0x04 };
    static const uint8_t german[] = { 6, TENDRIL_DT_STRING, 0x07, 0x04, 0x10, 0x04 };
    for (size_t i = 0; i < 6; i++) {
        plain_init(TENDRIL_SPEED_HIGH);
        switch (i) {
            case 0: {
                reply(&plain, 0x0300, 1, empty, sizeof(empty));
                break;
            }
            case 1: {
                rule(&plain, STD_IN, TENDRIL_REQ_GET_DESCRIPTOR, 0x0300, 1, TENDRIL_ERR_STALL);
                break;
            }
            case 2: {
                reply(&plain, 0x0300, 1, two, 1);
                break;
            }
            case 3: {
                reply(&plain, 0x0300, 1, wrong, sizeof(wrong));
                break;
            }
            case 4: {
                reply(&plain, 0x0300, 1, two, sizeof(two));
                break;
            }
            default: {
                reply(&plain, 0x0300, 1, german, sizeof(german));
                break;
            }
        }
        struct tendril_device *dev = plug(hc);
        CHECK(dev != NULL);
        if (dev != NULL) {
            CHECK((tendril_device_product(dev) != NULL) == (i >= 4));
            CHECK(i < 4 || dev->langid == (i == 4 ? 0x0409 : 0x0407));
            char buf[8];
            struct op op = { false, 0 };
            int st = tendril_device_read_string(dev, 2, buf, sizeof(buf), op_done, &op);
            CHECK(finish(hc, &op, st) == TENDRIL_OK);
        }
        unplug(hc);
    }
    fake_hc_remove(hc);
}

// Strings as UTF-16LE, read into UTF-8: surrogate pairs, lone surrogates, two
// and three byte characters, control characters, a NUL ending the string
// early, trailing spaces, and strings byte-swapped by a quirk.
struct sample {
    uint8_t desc[24];
    const char *expected;
};

static void decoding(void) {
    struct tendril_hc *hc = add();
    if (hc == NULL) {
        return;
    }
    static const struct sample samples[] = {
        { { 6, 3, 0x3d, 0xd8, 0x00, 0xde }, "\xf0\x9f\x98\x80" },
        { { 4, 3, 0x00, 0xd8 }, "\xef\xbf\xbd" },
        { { 6, 3, 0x00, 0xd8, 0x41, 0x00 }, "\xef\xbf\xbd\x41" },
        { { 6, 3, 0x00, 0xdc, 0x42, 0x00 }, "\xef\xbf\xbd\x42" },
        { { 6, 3, 0xe9, 0x00, 0xac, 0x20 }, "\xc3\xa9\xe2\x82\xac" },
        { { 8, 3, 0x07, 0x00, 0x85, 0x00, 0x43, 0x00 }, "??C" },
        { { 8, 3, 0x41, 0x00, 0x00, 0x00, 0x42, 0x00 }, "A" },
        { { 10, 3, 0x41, 0x00, 0x42, 0x00, 0x20, 0x00, 0x20, 0x00 }, "AB" },
        { { 6, 3, 0x20, 0x00, 0x20, 0x00 }, "" }
    };
    for (size_t i = 0; i < sizeof(samples) / sizeof(struct sample); i++) {
        plain_init(TENDRIL_SPEED_HIGH);
        reply(&plain, 0x0301, 1, samples[i].desc, samples[i].desc[0]);
        struct tendril_device *dev = plug(hc);
        const char *s = dev != NULL ? tendril_device_manufacturer(dev) : NULL;
        CHECK(s != NULL && strcmp(s, samples[i].expected) == 0);
        unplug(hc);
    }
    // Not a string, refused, or the manufacturer's left out: the others are
    // read all the same.
    static const uint8_t not_string[] = { 4, TENDRIL_DT_DEVICE, 0x41, 0x00 };
    for (size_t i = 0; i < 3; i++) {
        plain_init(TENDRIL_SPEED_HIGH);
        if (i == 0) {
            reply(&plain, 0x0301, 1, not_string, sizeof(not_string));
        } else if (i == 1) {
            rule(&plain, STD_IN, TENDRIL_REQ_GET_DESCRIPTOR, 0x0301, 1, TENDRIL_ERR_STALL);
        } else {
            device_desc[14] = 0;
        }
        struct tendril_device *dev = plug(hc);
        CHECK(dev != NULL && tendril_device_manufacturer(dev) == NULL);
        CHECK(dev != NULL && tendril_device_serial(dev) != NULL);
        unplug(hc);
    }
    // INSIDEOUT EDGEPORT4 sends its strings byte-swapped.
    static const uint8_t swapped[] = {
        12, 3, 0x00, 0x53, 0x00, 0x57, 0xd8, 0x3d, 0xde, 0x00, 0xd8, 0x3d
    };
    plain_init(TENDRIL_SPEED_HIGH);
    device_desc[8] = 0x08;
    device_desc[9] = 0x16;
    device_desc[10] = 0x01;
    device_desc[11] = 0x00;
    device_desc[12] = 0x94;
    device_desc[13] = 0x00;
    reply(&plain, 0x0301, 1, swapped, sizeof(swapped));
    struct tendril_device *dev = plug(hc);
    const char *s = dev != NULL ? tendril_device_manufacturer(dev) : NULL;
    CHECK(s != NULL && strcmp(s, "SW\xf0\x9f\x98\x80\xef\xbf\xbd") == 0);
    if (dev != NULL) {
        char buf[16];
        struct op op = { false, 0 };
        reply(&plain, 0x0301, 1, swapped, sizeof(swapped));
        int st = tendril_device_read_string(dev, 1, buf, sizeof(buf), op_done, &op);
        CHECK(finish(hc, &op, st) == TENDRIL_OK);
        CHECK(strcmp(buf, "SW\xf0\x9f\x98\x80\xef\xbf\xbd") == 0);
    }
    unplug(hc);
    fake_hc_remove(hc);
}

// Which configuration: one a quirk names, unless it has none or it is
// malformed; the first one but for a bare one followed by others; and, where
// the port cannot power that one, the first it can, a bare one only where no
// other is.
static uint8_t bare[18];
static uint8_t hungry[25];
static uint8_t frugal[25];

static struct model_hub hub;

static struct tendril_device *behind_hub(struct tendril_hc *hc) {
    model_hub_init(&hub, 2, TENDRIL_SPEED_HIGH);
    // Bus-powered: its ports give one unit load, 100 mA.
    hub.config[7] = 0xa0;
    model_hub_plug(&hub, 1, &plain);
    fake_hc_plug(hc, 1, &hub.device);
    fake_hc_run(hc, 3000);
    CHECK(fake_hc_settle(hc, 10000));
    struct tendril_device *h = tendril_hc_port_device(hc, 1);
    return h != NULL ? tendril_device_child(h, 1) : NULL;
}

static void unplug_hub(struct tendril_hc *hc) {
    fake_hc_plug(hc, 1, NULL);
    fake_hc_run(hc, 200);
    model_rules_clear();
}

static void choices(void) {
    struct tendril_hc *hc = add();
    if (hc == NULL) {
        return;
    }
    static const uint8_t bare_config[] = {
        9, TENDRIL_DT_CONFIGURATION, 18, 0, 1, 1, 0, 0x80, 50,
        9, TENDRIL_DT_INTERFACE, 0, 0, 0, TENDRIL_CLASS_VENDOR, 0, 0, 0
    };
    memcpy(bare, bare_config, sizeof(bare));
    memcpy(hungry, vendor_config, sizeof(hungry));
    hungry[5] = 2;
    hungry[8] = 200;
    memcpy(frugal, vendor_config, sizeof(frugal));
    frugal[5] = 3;
    frugal[8] = 40;
    // A quirk naming a configuration past the last, or a malformed one.
    static const struct tendril_quirk rows[] = {
        { 0x1234, 0x0402, 0x0000, 0xffff, TENDRIL_DEV_QUIRK_CONFIG_INDEX_4 },
        { 0x1234, 0x0403, 0x0000, 0xffff, TENDRIL_DEV_QUIRK_CONFIG_INDEX_1 }
    };
    static struct tendril_quirk_list list = { rows, 2, NULL };
    CHECK(tendril_quirks_add(TENDRIL_QUIRKS_DEVICE, &list) == TENDRIL_OK);
    for (size_t i = 0; i < 2; i++) {
        plain_init(TENDRIL_SPEED_HIGH);
        device_desc[10] = (uint8_t)(0x02 + i);
        device_desc[17] = 2;
        configs[1] = hungry;
        plain.num_configs = 2;
        if (i == 1) {
            reply(&plain, 0x0201, 1, hungry, 5)->skip = 1;
        }
        struct tendril_device *dev = plug(hc);
        const struct tendril_config_descriptor *cd = NULL;
        if (dev != NULL) {
            cd = tendril_device_active_config(dev);
        }
        CHECK(cd != NULL && cd->configuration_value == 1 && dev->cdrom_check);
        unplug(hc);
    }
    // A bare first configuration is passed over.
    plain_init(TENDRIL_SPEED_HIGH);
    configs[0] = bare;
    configs[1] = hungry;
    plain.num_configs = 2;
    device_desc[17] = 2;
    struct tendril_device *dev = plug(hc);
    const struct tendril_config_descriptor *cd = NULL;
    if (dev != NULL) {
        cd = tendril_device_active_config(dev);
    }
    CHECK(cd != NULL && cd->configuration_value == 2);
    unplug(hc);
    // Behind a bus-powered hub: the first configuration the port can power, a
    // bare one only for want of others, and none at all.
    static const struct {
        const uint8_t *first;
        const uint8_t *second;
        const uint8_t *third;
        uint8_t chosen;
    } power[] = {
        { hungry, frugal, NULL, 3 },
        { hungry, bare, frugal, 3 },
        { hungry, bare, NULL, 1 },
        { hungry, NULL, NULL, 0 }
    };
    for (size_t i = 0; i < sizeof(power) / sizeof(power[0]); i++) {
        plain_init(TENDRIL_SPEED_HIGH);
        configs[0] = power[i].first;
        configs[1] = power[i].second;
        configs[2] = power[i].third;
        plain.num_configs = 1;
        if (power[i].third != NULL) {
            plain.num_configs = 3;
        } else if (power[i].second != NULL) {
            plain.num_configs = 2;
        }
        device_desc[17] = (uint8_t)plain.num_configs;
        dev = behind_hub(hc);
        cd = dev != NULL ? tendril_device_active_config(dev) : NULL;
        if (power[i].chosen == 0) {
            CHECK(dev != NULL && cd == NULL);
            CHECK(dev != NULL && tendril_device_config_status(dev) == TENDRIL_ERR_NO_POWER);
        } else {
            CHECK(cd != NULL && cd->configuration_value == power[i].chosen);
        }
        unplug_hub(hc);
    }
    fake_hc_remove(hc);
}

// Interfaces and endpoints as the descriptors give them: descriptors too short
// to count, an interface whose settings start past 0, an association, and
// endpoints of address 0, given twice, or of each kind of interval.
static void layouts(void) {
    struct tendril_hc *hc = add();
    if (hc == NULL) {
        return;
    }
    static const uint8_t odd[] = {
        9, TENDRIL_DT_CONFIGURATION, 100, 0, 3, 1, 0, 0x80, 50,
        8, TENDRIL_DT_INTERFACE, 5, 0, 0, 0, 0, 0,
        8, TENDRIL_DT_INTERFACE_ASSOCIATION, 1, 1, TENDRIL_CLASS_VENDOR, 0, 0, 0,
        9, TENDRIL_DT_INTERFACE, 0, 2, 6, TENDRIL_CLASS_VENDOR, 0, 0, 0,
        6, TENDRIL_DT_ENDPOINT, 0x81, TENDRIL_ENDPOINT_XFER_BULK, 0, 2,
        7, TENDRIL_DT_ENDPOINT, 0x80, TENDRIL_ENDPOINT_XFER_BULK, 0x00, 0x02, 0,
        7, TENDRIL_DT_ENDPOINT, 0x82, TENDRIL_ENDPOINT_XFER_BULK, 0x00, 0x02, 0,
        7, TENDRIL_DT_ENDPOINT, 0x82, TENDRIL_ENDPOINT_XFER_BULK, 0x00, 0x02, 0,
        7, TENDRIL_DT_ENDPOINT, 0x83, TENDRIL_ENDPOINT_XFER_INT, 0x00, 0x00, 32,
        7, TENDRIL_DT_ENDPOINT, 0x04, TENDRIL_ENDPOINT_XFER_BULK, 0x00, 0x02, 8,
        9, TENDRIL_DT_INTERFACE, 1, 0, 1, TENDRIL_CLASS_VENDOR, 0, 0, 0,
        7, TENDRIL_DT_ENDPOINT, 0x85, TENDRIL_ENDPOINT_XFER_ISOC, 0x40, 0x00, 16,
        9, TENDRIL_DT_INTERFACE, 2, 0, 0, TENDRIL_CLASS_VENDOR, 0, 0, 0
    };
    plain_init(TENDRIL_SPEED_HIGH);
    configs[0] = odd;
    struct tendril_device *dev = plug(hc);
    CHECK(dev != NULL && tendril_device_num_interfaces(dev) == 3);
    struct tendril_interface *zero = dev != NULL ? tendril_device_find_interface(dev, 0) : NULL;
    struct tendril_interface *one = dev != NULL ? tendril_device_find_interface(dev, 1) : NULL;
    struct tendril_interface *two = dev != NULL ? tendril_device_find_interface(dev, 2) : NULL;
    if (zero != NULL && one != NULL && two != NULL) {
        CHECK(tendril_interface_descriptor(zero)->alternate_setting == 2);
        CHECK(tendril_interface_num_endpoints(zero) == 3);
        CHECK(tendril_interface_association(one) != NULL);
        CHECK(tendril_interface_association(two) == NULL);
        struct tendril_endpoint *irq = tendril_interface_endpoint(zero, 1);
        struct tendril_endpoint *out = tendril_interface_endpoint(zero, 2);
        struct tendril_endpoint *iso = tendril_interface_endpoint(one, 0);
        CHECK(irq != NULL && tendril_endpoint_max_packet(irq) == 1024 && irq->interval == 256);
        CHECK(out != NULL && out->interval_log2 == 3);
        CHECK(iso != NULL && iso->interval_log2 == 15);
    }
    unplug(hc);
    // At full speed: an interrupt endpoint larger than full speed allows. At
    // full speed: an interrupt endpoint larger than full speed allows, and an
    // isochronous one's interval held to what xHCI takes.
    static const uint8_t full[] = {
        9, TENDRIL_DT_CONFIGURATION, 32, 0, 1, 1, 0, 0x80, 50,
        9, TENDRIL_DT_INTERFACE, 0, 0, 2, TENDRIL_CLASS_VENDOR, 0, 0, 0,
        7, TENDRIL_DT_ENDPOINT, 0x81, TENDRIL_ENDPOINT_XFER_INT, 100, 0, 255,
        7, TENDRIL_DT_ENDPOINT, 0x82, TENDRIL_ENDPOINT_XFER_ISOC, 64, 0, 16
    };
    plain_init(TENDRIL_SPEED_FULL);
    configs[0] = full;
    dev = plug(hc);
    struct tendril_interface *intf = dev != NULL ? tendril_device_find_interface(dev, 0) : NULL;
    struct tendril_endpoint *ep = intf != NULL ? tendril_interface_endpoint(intf, 0) : NULL;
    struct tendril_endpoint *iso = intf != NULL ? tendril_interface_endpoint(intf, 1) : NULL;
    CHECK(ep != NULL && tendril_endpoint_max_packet(ep) == 64 && ep->interval == 1024);
    CHECK(iso != NULL && iso->interval_log2 == 15);
    unplug(hc);
    fake_hc_remove(hc);
}

// Hubs: whether one is self-powered, as GET_STATUS says or fails to; a hub by
// its interface class alone; one bus-powered behind another; and one too deep.
static struct model_hub chain[6];

static void hub_kinds(void) {
    struct tendril_hc *hc = add();
    if (hc == NULL) {
        return;
    }
    static const uint8_t none[] = { 0 };
    static const uint8_t self[] = { 1, 0 };
    for (size_t i = 0; i < 3; i++) {
        model_hub_init(&hub, 2, TENDRIL_SPEED_HIGH);
        hub.device_desc[4] = 0;
        struct model_rule *r = rule(&hub.device, STD_IN, TENDRIL_REQ_GET_STATUS, -1, 1, 0);
        r->status = i == 0 ? TENDRIL_ERR_STALL : TENDRIL_OK;
        r->reply = i == 1 ? none : self;
        r->reply_size = i == 1 ? 0 : sizeof(self);
        fake_hc_plug(hc, 1, &hub.device);
        CHECK(fake_hc_settle(hc, 10000));
        struct tendril_device *h = tendril_hc_port_device(hc, 1);
        CHECK(h != NULL && h->hub != NULL && h->self_powered == (i == 2));
        unplug_hub(hc);
    }
    // Bus-powered behind bus-powered.
    model_hub_init(&chain[0], 2, TENDRIL_SPEED_HIGH);
    model_hub_init(&chain[1], 2, TENDRIL_SPEED_HIGH);
    chain[0].config[7] = 0xa0;
    chain[1].config[7] = 0xa0;
    model_hub_plug(&chain[0], 1, &chain[1].device);
    fake_hc_plug(hc, 1, &chain[0].device);
    fake_hc_run(hc, 3000);
    CHECK(fake_hc_settle(hc, 10000) && glue_logged("bus-powered behind a bus-powered hub"));
    struct tendril_device *d = tendril_hc_port_device(hc, 1);
    CHECK(d != NULL && tendril_device_config_status(d) == TENDRIL_OK);
    d = d != NULL ? tendril_device_child(d, 1) : NULL;
    CHECK(d != NULL && tendril_device_config_status(d) == TENDRIL_ERR_NO_POWER);
    unplug_hub(hc);
    // Six hubs deep: the last is too deep to use.
    for (size_t i = 0; i < 6; i++) {
        model_hub_init(&chain[i], 2, TENDRIL_SPEED_HIGH);
        if (i != 0) {
            model_hub_plug(&chain[i - 1], 1, &chain[i].device);
        }
    }
    fake_hc_plug(hc, 1, &chain[0].device);
    fake_hc_run(hc, 8000);
    CHECK(fake_hc_settle(hc, 20000) && glue_logged("hub ignored: too deep"));
    d = tendril_hc_port_device(hc, 1);
    for (size_t i = 1; i < 6 && d != NULL; i++) {
        d = tendril_device_child(d, 1);
    }
    CHECK(d != NULL && tendril_device_config_status(d) == TENDRIL_ERR_UNSUPPORTED);
    unplug_hub(hc);
    fake_hc_remove(hc);
}

// SET_CONFIGURATION refused: the device is enumerated again, and refusing
// again, left unconfigured, its endpoints dropped, which the controller may
// refuse too; refused as the device goes.
static void set_configuration(void) {
    struct tendril_hc *hc = add();
    if (hc == NULL) {
        return;
    }
    for (size_t i = 0; i < 4; i++) {
        plain_init(TENDRIL_SPEED_HIGH);
        int answer = i == 3 ? TENDRIL_ERR_NO_DEVICE : TENDRIL_ERR_STALL;
        rule(&plain, STD_OUT, TENDRIL_REQ_SET_CONFIGURATION, 1, i == 3 ? 1 : 2, answer);
        fake_hc_plug(hc, 1, &plain);
        if (i == 1 || i == 2) {
            // The configuration set up, then dropped: the drop fails.
            fake_hc_fail_op(FAKE_HC_OP_CONFIGURE, 3, 1, TENDRIL_ERR_IO, i == 2);
        }
        fake_hc_run(hc, 3000);
        CHECK(fake_hc_settle(hc, 10000));
        struct tendril_device *dev = tendril_hc_port_device(hc, 1);
        if (i == 0) {
            CHECK(glue_logged("SET_CONFIGURATION failed again"));
            CHECK(dev != NULL && tendril_device_config_status(dev) == TENDRIL_ERR_STALL);
        }
        unplug(hc);
    }
    fake_hc_remove(hc);
}

// The controller's operations failing at each step of an enumeration, at once
// or later, and submissions it refuses; each failure costs one enumeration.
struct failure {
    int op;
    size_t n;
    bool async;
};

static void controller_failures(void) {
    static const struct failure failures[] = {
        { FAKE_HC_OP_DEVICE_INIT, 1, false },
        { FAKE_HC_OP_DEVICE_INIT, 1, true },
        { FAKE_HC_OP_EP0_UPDATE, 1, false },
        { FAKE_HC_OP_EP0_UPDATE, 1, true },
        { FAKE_HC_OP_EP0_UPDATE, 2, false },
        { FAKE_HC_OP_EP0_UPDATE, 2, true },
        { FAKE_HC_OP_CONFIGURE, 1, false },
        { FAKE_HC_OP_CONFIGURE, 1, true },
        { FAKE_HC_OP_SUBMIT, 1, false },
        { FAKE_HC_OP_SUBMIT, 2, false },
        { FAKE_HC_OP_SUBMIT, 10, false }
    };
    struct tendril_hc *hc = add();
    if (hc == NULL) {
        return;
    }
    for (size_t i = 0; i < sizeof(failures) / sizeof(struct failure); i++) {
        plain_init(TENDRIL_SPEED_HIGH);
        fake_hc_fail_op(failures[i].op, failures[i].n, 1, TENDRIL_ERR_IO, failures[i].async);
        CHECK(plug(hc) != NULL);
        CHECK(glue_logged("failed: transaction error"));
        unplug(hc);
    }
    // SET_ADDRESS refused goes on regardless; refused for want of the device,
    // it does not.
    plain_init(TENDRIL_SPEED_HIGH);
    rule(&plain, STD_OUT, TENDRIL_REQ_SET_ADDRESS, -1, 1, TENDRIL_ERR_STALL);
    CHECK(plug(hc) != NULL);
    unplug(hc);
    plain_init(TENDRIL_SPEED_HIGH);
    rule(&plain, STD_OUT, TENDRIL_REQ_SET_ADDRESS, -1, 1, TENDRIL_ERR_NO_DEVICE);
    CHECK(plug(hc) != NULL);
    unplug(hc);
    // No address left.
    plain_init(TENDRIL_SPEED_HIGH);
    hc_lock(hc);
    memset(hc->addresses, 0xff, sizeof(hc->addresses));
    hc_unlock(hc);
    fake_hc_plug(hc, 1, &plain);
    fake_hc_run(hc, 3000);
    CHECK(glue_logged("address allocation failed") && tendril_hc_port_device(hc, 1) == NULL);
    unplug(hc);
    fake_hc_remove(hc);
}

// A hub's GET_STATUS refused by the controller.
static void hub_status_refused(void) {
    struct tendril_hc *hc = add();
    if (hc == NULL) {
        return;
    }
    model_hub_init(&hub, 2, TENDRIL_SPEED_HIGH);
    struct model_rule *r = rule(&hub.device, STD_IN, TENDRIL_REQ_GET_DESCRIPTOR, 0x0200, 2, 0);
    r->status = MODEL_PASS;
    fake_hc_plug(hc, 1, &hub.device);
    CHECK(fake_hc_run_until(hc, rule_seen, r, 5000));
    // The language list, asked for as the configuration came, refused, then
    // GET_STATUS.
    fake_hc_fail_op(FAKE_HC_OP_SUBMIT, 1, 1, TENDRIL_ERR_IO, false);
    fake_hc_run(hc, 3000);
    CHECK(glue_logged("GET_STATUS failed") && fake_hc_settle(hc, 10000));
    unplug_hub(hc);
    fake_hc_remove(hc);
}

// A controller that addresses devices itself, resets them, and readies their
// endpoints for a suspend.
static void controller_addressing(void) {
    struct fake_hc_options options = { 0 };
    options.offer = (uint32_t)1 << FAKE_HC_OP_DEVICE_ADDRESS
                  | (uint32_t)1 << FAKE_HC_OP_DEVICE_RESET
                  | (uint32_t)1 << FAKE_HC_OP_DEVICE_SUSPEND;
    struct tendril_hc *hc = fake_hc_add_with(1, &options);
    if (hc == NULL) {
        return;
    }
    struct op op = { false, 0 };
    for (size_t i = 0; i < 2; i++) {
        plain_init(i == 0 ? TENDRIL_SPEED_HIGH : TENDRIL_SPEED_FULL);
        struct tendril_device *dev = plug(hc);
        CHECK(dev != NULL && tendril_device_address(dev) != 0);
        if (dev != NULL) {
            CHECK(finish(hc, &op, tendril_device_reset(dev, op_done, &op)) == TENDRIL_OK);
            CHECK(finish(hc, &op, tendril_device_suspend(dev, false, op_done, &op)) == 0);
            CHECK(finish(hc, &op, tendril_device_resume(dev, op_done, &op)) == TENDRIL_OK);
        }
        unplug(hc);
    }
    // Each of them failing.
    plain_init(TENDRIL_SPEED_HIGH);
    fake_hc_fail_op(FAKE_HC_OP_DEVICE_ADDRESS, 1, 1, TENDRIL_ERR_IO, true);
    struct tendril_device *dev = plug(hc);
    CHECK(dev != NULL && glue_logged("address assignment failed"));
    if (dev != NULL) {
        fake_hc_fail_op(FAKE_HC_OP_DEVICE_RESET, 1, 1, TENDRIL_ERR_IO, true);
        CHECK(finish(hc, &op, tendril_device_reset(dev, op_done, &op)) == TENDRIL_ERR_NO_DEVICE);
        CHECK(glue_logged("the controller did not take the reset"));
    }
    CHECK(fake_hc_settle(hc, 10000));
    dev = tendril_hc_port_device(hc, 1);
    if (dev != NULL) {
        fake_hc_fail_op(FAKE_HC_OP_DEVICE_ADDRESS, 1, 1, TENDRIL_ERR_IO, true);
        CHECK(finish(hc, &op, tendril_device_reset(dev, op_done, &op)) == TENDRIL_ERR_NO_DEVICE);
        CHECK(glue_logged("addressing failed"));
    }
    CHECK(fake_hc_settle(hc, 10000));
    dev = tendril_hc_port_device(hc, 1);
    if (dev != NULL) {
        fake_hc_fail_op(FAKE_HC_OP_DEVICE_SUSPEND, 1, 1, TENDRIL_ERR_IO, false);
        CHECK(finish(hc, &op, tendril_device_suspend(dev, false, op_done, &op)) != TENDRIL_OK);
        fake_hc_fail_op(FAKE_HC_OP_DEVICE_SUSPEND, 1, 1, TENDRIL_ERR_IO, true);
        CHECK(finish(hc, &op, tendril_device_suspend(dev, false, op_done, &op)) != TENDRIL_OK);
        CHECK(!tendril_device_suspended(dev));
    }
    unplug(hc);
    fake_hc_remove(hc);
}

// DYMO LabelManager PnP: written to on its HID interface, then left
// unconfigured to come back as a mass storage device; or, where that cannot be
// done, used as it is.
static const uint8_t dymo_config[] = {
    9, TENDRIL_DT_CONFIGURATION, 32, 0, 1, 1, 0, 0x80, 50,
    9, TENDRIL_DT_INTERFACE, 0, 0, 2, TENDRIL_CLASS_HID, 0, 0, 0,
    7, TENDRIL_DT_ENDPOINT, 0x81, TENDRIL_ENDPOINT_XFER_INT, 8, 0, 10,
    7, TENDRIL_DT_ENDPOINT, 0x02, TENDRIL_ENDPOINT_XFER_INT, 8, 0, 10
};
static uint8_t dymo_variant[32];
static uint8_t dymo_written[8];
static size_t dymo_writes;
static int dymo_answer;

static int dymo_transfer(
    struct model_device *model,
    uint8_t address,
    uint16_t stream,
    uint8_t *data,
    size_t length,
    size_t *actual
) {
    (void)model;
    (void)stream;
    if (address != 0x02) {
        return MODEL_PENDING;
    }
    dymo_writes++;
    memcpy(dymo_written, data, length < sizeof(dymo_written) ? length : sizeof(dymo_written));
    *actual = length;
    return dymo_answer;
}

static const struct model_ops dymo_ops = { NULL, dymo_transfer, NULL };

static void dymo(void) {
    struct tendril_hc *hc = add();
    if (hc == NULL) {
        return;
    }
    for (size_t i = 0; i < 10; i++) {
        plain_init(TENDRIL_SPEED_FULL);
        device_desc[8] = 0x22;
        device_desc[9] = 0x09;
        device_desc[10] = 0x01;
        device_desc[11] = 0x10;
        memcpy(dymo_variant, dymo_config, sizeof(dymo_variant));
        switch (i) {
            case 2: {
                dymo_variant[14] = TENDRIL_CLASS_VENDOR;
                break;
            }
            case 3: {
                dymo_variant[15] = 1;
                break;
            }
            case 4: {
                dymo_variant[27] = 0x82;
                break;
            }
            case 5: {
                dymo_variant[2] = 9;
                break;
            }
            // The OUT endpoint first, bulk, isochronous, or isochronous of no
            // bandwidth, which is not set up.
            case 6: {
                dymo_variant[20] = 0x02;
                dymo_variant[27] = 0x81;
                break;
            }
            case 7: {
                dymo_variant[28] = TENDRIL_ENDPOINT_XFER_BULK;
                break;
            }
            case 8: {
                dymo_variant[28] = TENDRIL_ENDPOINT_XFER_ISOC;
                break;
            }
            case 9: {
                dymo_variant[28] = TENDRIL_ENDPOINT_XFER_ISOC;
                dymo_variant[29] = 0;
                break;
            }
            default: {
                break;
            }
        }
        configs[0] = dymo_variant;
        plain.ops = &dymo_ops;
        dymo_writes = 0;
        dymo_answer = i == 1 ? TENDRIL_ERR_STALL : TENDRIL_OK;
        struct tendril_device *dev = plug(hc);
        bool ejects = i < 2 || i == 6 || i == 7;
        CHECK(dev != NULL && dymo_writes == (ejects ? 1 : 0));
        if (ejects && i != 1) {
            CHECK(dymo_written[0] == 0x1b && dymo_written[1] == 0x5a && dymo_written[2] == 0x01);
            CHECK(dev != NULL && tendril_device_active_config(dev) == NULL);
        } else {
            CHECK(dev != NULL && tendril_device_active_config(dev) != NULL);
        }
        unplug(hc);
    }
    // The write refused by the controller: the submission after the
    // descriptors, three strings, and SET_CONFIGURATION.
    plain_init(TENDRIL_SPEED_FULL);
    device_desc[8] = 0x22;
    device_desc[9] = 0x09;
    device_desc[10] = 0x01;
    device_desc[11] = 0x10;
    configs[0] = dymo_config;
    plain.ops = &dymo_ops;
    fake_hc_plug(hc, 1, &plain);
    fake_hc_fail_op(FAKE_HC_OP_SUBMIT, 11, 1, TENDRIL_ERR_IO, false);
    fake_hc_run(hc, 3000);
    struct tendril_device *dev = tendril_hc_port_device(hc, 1);
    CHECK(dev != NULL && tendril_device_active_config(dev) != NULL);
    unplug(hc);
    fake_hc_remove(hc);
}

// The device goes as it waits for its address to settle, as a request is under
// way, and with transfers still outstanding.
static bool addressed_yet(void *ctx) {
    (void)ctx;
    return plain.address != 0;
}

static void gone_midway(void) {
    struct tendril_hc *hc = add();
    if (hc == NULL) {
        return;
    }
    plain_init(TENDRIL_SPEED_HIGH);
    fake_hc_plug(hc, 1, &plain);
    CHECK(fake_hc_run_until(hc, addressed_yet, NULL, 5000));
    unplug(hc);
    CHECK(fake_hc_settle(hc, 5000) && tendril_hc_port_device(hc, 1) == NULL);
    plain_init(TENDRIL_SPEED_HIGH);
    struct model_rule *r = rule(&plain, STD_IN, TENDRIL_REQ_GET_DESCRIPTOR, 0x0200, SIZE_MAX, 0);
    r->status = MODEL_PENDING;
    fake_hc_absent_silent(true);
    fake_hc_plug(hc, 1, &plain);
    fake_hc_run(hc, 1000);
    unplug(hc);
    fake_hc_run(hc, 1000);
    CHECK(fake_hc_settle(hc, 5000) && tendril_hc_port_device(hc, 1) == NULL);
    fake_hc_remove(hc);
}

// A halt cleared, and a setting asked for, while the device is being
// enumerated, which drops its interfaces once setting its endpoints up fails:
// both are refused.
static bool interfaces_built(void *ctx) {
    struct tendril_device *dev = tendril_hc_port_device(ctx, 1);
    return dev != NULL && tendril_device_num_interfaces(dev) != 0;
}

static void calls_enumerating(void) {
    struct tendril_hc *hc = add();
    if (hc == NULL) {
        return;
    }
    plain_init(TENDRIL_SPEED_HIGH);
    fake_hc_fail_op(FAKE_HC_OP_CONFIGURE, 1, 1, TENDRIL_ERR_IO, true);
    fake_hc_plug(hc, 1, &plain);
    CHECK(fake_hc_run_until(hc, interfaces_built, hc, 5000));
    struct tendril_device *dev = tendril_hc_port_device(hc, 1);
    struct tendril_interface *intf = dev != NULL ? tendril_device_interface(dev, 0) : NULL;
    if (CHECK(intf != NULL)) {
        struct op op = { false, 0 };
        struct tendril_endpoint *ep = tendril_interface_endpoint(intf, 0);
        CHECK(tendril_endpoint_clear_halt(ep, op_done, &op) == TENDRIL_ERR_BUSY);
        CHECK(tendril_interface_set_alt(intf, 0, op_done, &op) == TENDRIL_ERR_BUSY);
    }
    CHECK(fake_hc_settle(hc, 10000) && tendril_hc_port_device(hc, 1) != NULL);
    unplug(hc);
    fake_hc_remove(hc);
}

// What the accessors give, of a device, its interfaces, and its endpoints.
static void accessors(void) {
    struct tendril_hc *hc = add();
    if (hc == NULL) {
        return;
    }
    model_hub_init(&hub, 2, TENDRIL_SPEED_HIGH);
    plain_init(TENDRIL_SPEED_HIGH);
    model_hub_plug(&hub, 2, &plain);
    fake_hc_plug(hc, 1, &hub.device);
    fake_hc_run(hc, 3000);
    CHECK(fake_hc_settle(hc, 10000));
    struct tendril_device *h = tendril_hc_port_device(hc, 1);
    struct tendril_device *dev = h != NULL ? tendril_device_child(h, 2) : NULL;
    if (dev != NULL) {
        CHECK(tendril_device_parent(dev) == h && tendril_device_parent(h) == NULL);
        CHECK(tendril_device_depth(dev) == 1 && tendril_device_port(dev) == 2);
        CHECK(tendril_device_address(dev) != 0 && tendril_device_num_ports(dev) == 0);
        CHECK(tendril_device_child(dev, 1) == NULL);
        CHECK(tendril_device_child(h, 0) == NULL && tendril_device_child(h, 3) == NULL);
        CHECK(tendril_device_bos(dev) == NULL && tendril_device_config_status(dev) == 0);
        CHECK(tendril_device_num_interfaces(dev) == 1);
        struct tendril_interface *intf = tendril_device_interface(dev, 0);
        CHECK(intf != NULL && tendril_device_interface(dev, 1) == NULL);
        if (intf != NULL) {
            CHECK(tendril_interface_num_alts(intf) == 1);
            CHECK(tendril_interface_alt_descriptor(intf, 0) == tendril_interface_descriptor(intf));
            CHECK(tendril_interface_alt_descriptor(intf, 1) == NULL);
            size_t size = 0;
            CHECK(tendril_interface_descriptors(intf, &size) != NULL && size == 16);
            CHECK(tendril_interface_endpoint(intf, 1) == NULL);
            struct tendril_endpoint *ep = tendril_interface_endpoint(intf, 0);
            CHECK(ep != NULL && tendril_endpoint_device(ep) == dev);
            CHECK(ep != NULL && tendril_endpoint_descriptor(ep)->endpoint_address == 0x81);
            CHECK(ep != NULL && tendril_endpoint_type(ep) == TENDRIL_ENDPOINT_XFER_BULK);
            CHECK(ep != NULL && tendril_endpoint_companion(ep) == NULL);
            CHECK(tendril_interface_find_endpoint(intf, TENDRIL_ENDPOINT_XFER_INT, 0x80) == NULL);
        }
    }
    fake_hc_remove(hc);
}

// Each allocation of the enumeration of a device of many parts failing in
// turn: a BOS, strings, two configurations, alternate settings, and an
// association.
static const uint8_t rich_config[] = {
    9, TENDRIL_DT_CONFIGURATION, 65, 0, 2, 1, 0, 0x80, 50,
    8, TENDRIL_DT_INTERFACE_ASSOCIATION, 0, 2, TENDRIL_CLASS_VENDOR, 0, 0, 0,
    9, TENDRIL_DT_INTERFACE, 0, 0, 1, TENDRIL_CLASS_VENDOR, 0, 0, 0,
    7, TENDRIL_DT_ENDPOINT, 0x81, TENDRIL_ENDPOINT_XFER_BULK, 0x00, 0x02, 0,
    9, TENDRIL_DT_INTERFACE, 0, 1, 1, TENDRIL_CLASS_VENDOR, 0, 0, 0,
    7, TENDRIL_DT_ENDPOINT, 0x81, TENDRIL_ENDPOINT_XFER_BULK, 0x00, 0x02, 0,
    9, TENDRIL_DT_INTERFACE, 1, 0, 1, TENDRIL_CLASS_VENDOR, 0, 0, 0,
    7, TENDRIL_DT_ENDPOINT, 0x02, TENDRIL_ENDPOINT_XFER_BULK, 0x00, 0x02, 0
};

static void rich_story(size_t n) {
    static const uint8_t bos_desc[] = {
        5, TENDRIL_DT_BOS, 12, 0, 1, 7, TENDRIL_DT_DEVICE_CAPABILITY, 2, 0x02, 0, 0, 0
    };
    plain_init(TENDRIL_SPEED_HIGH);
    device_desc[2] = 0x01;
    device_desc[17] = 2;
    memcpy(bos, bos_desc, sizeof(bos_desc));
    plain.bos = bos;
    configs[0] = rich_config;
    configs[1] = vendor_config;
    plain.num_configs = 2;
    glue_fail_alloc(n);
    struct tendril_hc *hc = fake_hc_add(1);
    if (hc == NULL) {
        return;
    }
    fake_hc_plug(hc, 1, &plain);
    fake_hc_run(hc, 2000);
    fake_hc_plug(hc, 1, NULL);
    fake_hc_run(hc, 200);
    fake_hc_remove(hc);
}

static void allocation_failures(void) {
    rich_story(0);
    size_t total = glue_allocations();
    CHECK(glue_outstanding() == 0 && total > 20);
    for (size_t n = 1; n <= total; n++) {
        glue_reset();
        rich_story(n);
        CHECK(glue_outstanding() == 0);
    }
}

static const struct check_case cases[] = {
    { "device_descriptors", device_descriptors },
    { "ep0_sizes", ep0_sizes },
    { "configurations", configurations },
    { "bos_reads", bos_reads },
    { "languages", languages },
    { "decoding", decoding },
    { "choices", choices },
    { "layouts", layouts },
    { "hub_kinds", hub_kinds },
    { "set_configuration", set_configuration },
    { "controller_failures", controller_failures },
    { "hub_status_refused", hub_status_refused },
    { "controller_addressing", controller_addressing },
    { "dymo", dymo },
    { "gone_midway", gone_midway },
    { "calls_enumerating", calls_enumerating },
    { "accessors", accessors },
    { "allocation_failures", allocation_failures }
};

int main(int argc, char **argv) {
    return check_main(argc, argv, cases, sizeof(cases) / sizeof(struct check_case));
}
