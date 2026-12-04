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

// Enumeration over root ports and hubs, unplugging, and over-currents.

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <tendril/spec.h>
#include <tendril/tendril.h>
#include <host/check.h>
#include <host/fake_hc.h>
#include <host/model.h>

static const uint8_t vendor_device[] = {
    18, TENDRIL_DT_DEVICE, 0x00, 0x02, 0, 0, 0, 64,
    0x34, 0x12, 0x78, 0x56, 0x00, 0x01, 1, 2, 3, 1
};

static const uint8_t vendor_config[] = {
    9, TENDRIL_DT_CONFIGURATION, 25, 0, 1, 1, 0, 0x80, 50,
    9, TENDRIL_DT_INTERFACE, 0, 0, 1, TENDRIL_CLASS_VENDOR, 0, 0, 0,
    7, TENDRIL_DT_ENDPOINT, 0x81, TENDRIL_ENDPOINT_XFER_BULK, 0x00, 0x02, 0
};

static const uint8_t *const vendor_configs[] = { vendor_config };
static const char *const vendor_strings[] = { "Tendril", "Test device", "0001" };

static void vendor_init(struct model_device *model, int speed) {
    memset(model, 0, sizeof(struct model_device));
    model->speed = speed;
    model->device = vendor_device;
    model->configs = vendor_configs;
    model->num_configs = 1;
    model->strings = vendor_strings;
    model->num_strings = 3;
}

static void root_device(void) {
    struct model_device model;
    vendor_init(&model, TENDRIL_SPEED_HIGH);
    struct tendril_hc *hc = fake_hc_add(2);
    CHECK(hc != NULL);
    fake_hc_plug(hc, 1, &model);
    CHECK(fake_hc_settle(hc, 5000));
    struct tendril_device *dev = tendril_hc_port_device(hc, 1);
    CHECK(dev != NULL);
    if (dev != NULL) {
        CHECK(tendril_le16(tendril_device_descriptor(dev)->vendor_id) == 0x1234);
        const char *manufacturer = tendril_device_manufacturer(dev);
        const char *serial = tendril_device_serial(dev);
        CHECK(manufacturer != NULL && strcmp(manufacturer, "Tendril") == 0);
        CHECK(serial != NULL && strcmp(serial, "0001") == 0);
        CHECK(tendril_device_active_config(dev) != NULL);
        CHECK(tendril_device_speed(dev) == TENDRIL_SPEED_HIGH);
    }
    CHECK(model.configuration == 1);
    CHECK(model.address != 0);
    fake_hc_plug(hc, 1, NULL);
    CHECK(fake_hc_settle(hc, 5000));
    CHECK(tendril_hc_port_device(hc, 1) == NULL);
    fake_hc_remove(hc);
}

static void behind_hub(void) {
    struct model_hub hub;
    struct model_device a;
    struct model_device b;
    model_hub_init(&hub, 4, TENDRIL_SPEED_HIGH);
    vendor_init(&a, TENDRIL_SPEED_HIGH);
    vendor_init(&b, TENDRIL_SPEED_FULL);
    model_hub_plug(&hub, 1, &a);
    model_hub_plug(&hub, 3, &b);
    struct tendril_hc *hc = fake_hc_add(1);
    fake_hc_plug(hc, 1, &hub.device);
    CHECK(fake_hc_settle(hc, 10000));
    struct tendril_device *h = tendril_hc_port_device(hc, 1);
    CHECK(h != NULL && tendril_device_num_ports(h) == 4);
    if (h != NULL) {
        CHECK(tendril_device_child(h, 1) != NULL);
        CHECK(tendril_device_child(h, 2) == NULL);
        CHECK(tendril_device_child(h, 3) != NULL);
        struct tendril_device *fs = tendril_device_child(h, 3);
        CHECK(fs != NULL && tendril_device_speed(fs) == TENDRIL_SPEED_FULL);
    }
    CHECK(a.configuration == 1 && b.configuration == 1);
    // A device unplugged from the hub goes, and one plugged in comes.
    model_hub_plug(&hub, 1, NULL);
    model_hub_plug(&hub, 2, &a);
    fake_hc_run(hc, 100);
    CHECK(fake_hc_settle(hc, 10000));
    if (h != NULL) {
        CHECK(tendril_device_child(h, 1) == NULL);
        CHECK(tendril_device_child(h, 2) != NULL);
    }
    // The hub unplugged with its children.
    fake_hc_plug(hc, 1, NULL);
    fake_hc_run(hc, 100);
    CHECK(fake_hc_settle(hc, 10000));
    CHECK(tendril_hc_port_device(hc, 1) == NULL);
    fake_hc_remove(hc);
}

static void hub_over_current(void) {
    struct model_hub hub;
    struct model_device a;
    model_hub_init(&hub, 2, TENDRIL_SPEED_HIGH);
    vendor_init(&a, TENDRIL_SPEED_HIGH);
    model_hub_plug(&hub, 2, &a);
    struct tendril_hc *hc = fake_hc_add(1);
    fake_hc_plug(hc, 1, &hub.device);
    CHECK(fake_hc_settle(hc, 10000));
    struct tendril_device *h = tendril_hc_port_device(hc, 1);
    CHECK(h != NULL && tendril_device_child(h, 2) != NULL);
    model_hub_over_current(&hub, 2, true);
    fake_hc_run(hc, 500);
    CHECK(h != NULL && tendril_device_child(h, 2) == NULL);
    model_hub_over_current(&hub, 2, false);
    fake_hc_run(hc, 3000);
    CHECK(h != NULL && tendril_device_child(h, 2) != NULL);
    fake_hc_remove(hc);
}

static void remove_with_devices(void) {
    struct model_hub hub;
    struct model_device a;
    model_hub_init(&hub, 2, TENDRIL_SPEED_HIGH);
    vendor_init(&a, TENDRIL_SPEED_HIGH);
    model_hub_plug(&hub, 1, &a);
    struct tendril_hc *hc = fake_hc_add(1);
    fake_hc_plug(hc, 1, &hub.device);
    CHECK(fake_hc_settle(hc, 10000));
    fake_hc_remove(hc);
}

static const struct check_case cases[] = {
    { "root_device", root_device },
    { "behind_hub", behind_hub },
    { "hub_over_current", hub_over_current },
    { "remove_with_devices", remove_with_devices }
};

int main(int argc, char **argv) {
    return check_main(argc, argv, cases, sizeof(cases) / sizeof(struct check_case));
}
