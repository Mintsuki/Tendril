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

// The device layer at its edges: strings and descriptors odd but usable,
// configurations chosen past those unreadable or too costly, the controller
// failing at each step of what the core asks of it, requests refused while a
// device is busy, wakeups at odd times, hubs suspended and resumed around
// their devices, and the corners of the idle policy.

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
#include <host/model_loop.h>

#include "../../src/core.h"

#define NEVER (-1)
#define STD_IN (TENDRIL_DIR_IN | TENDRIL_TYPE_STANDARD | TENDRIL_RECIP_DEVICE)
#define STD_OUT (TENDRIL_DIR_OUT | TENDRIL_TYPE_STANDARD | TENDRIL_RECIP_DEVICE)
#define INTF_OUT (TENDRIL_DIR_OUT | TENDRIL_TYPE_STANDARD | TENDRIL_RECIP_INTERFACE)

struct op {
    bool done;
    int status;
};

static struct model_loop loop;
static struct model_loop other;
static struct model_hub hub;
static struct model_hub lower;
static uint8_t buf[256];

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
    if (!fake_hc_run_until(hc, op_finished, op, 20000)) {
        return NEVER;
    }
    return op->status;
}

static void transfer_done(struct tendril_transfer *xfer) {
    *(bool *)xfer->context = true;
}

static bool flag_set(void *ctx) {
    return *(const bool *)ctx;
}

// One request caught on its way to its model: the controller then fails, or
// refuses the next submission, and the request is answered with `status`, or
// left to the rules and the model with MODEL_PASS.
#define TRAP_KILL 0
#define TRAP_REFUSE 1

struct trap {
    bool armed;
    uint8_t type;
    uint8_t request;
    int value;
    int action;
    int status;
};

static struct trap trap;
static struct tendril_hc *trap_hc;

static void set_trap(uint8_t type, uint8_t request, int value, int action, int status) {
    trap.armed = true;
    trap.type = type;
    trap.request = request;
    trap.value = value;
    trap.action = action;
    trap.status = status;
}

static int trap_intercept(
    struct model_device *model,
    const struct model_setup *setup,
    uint8_t *data,
    size_t length,
    size_t *actual
) {
    if (trap.armed && setup->request_type == trap.type && setup->request == trap.request
     && (trap.value < 0 || setup->value == trap.value)) {
        trap.armed = false;
        if (trap.action == TRAP_KILL) {
            fake_hc_fail(trap_hc);
        } else {
            fake_hc_fail_op(FAKE_HC_OP_SUBMIT, 1, 1, TENDRIL_ERR_IO, false);
        }
        if (trap.status != MODEL_PASS) {
            return trap.status;
        }
    }
    return model_rules_intercept(model, setup, data, length, actual);
}

// A rule (see model_rule) for the requests of `model`.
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
            return r;
        }
    }
    CHECK(false);
    return &model_rules[0];
}

// GET_DESCRIPTOR of `value` answered with `data`.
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

static struct tendril_hc *add_with(const struct fake_hc_options *options) {
    trap.armed = false;
    model_rules_clear();
    trap_hc = fake_hc_add_with(1, options);
    CHECK(trap_hc != NULL);
    return trap_hc;
}

// The loopback device on root port 1 of a new controller, as `options` asks.
static struct tendril_hc *start_with(const struct fake_hc_options *options) {
    model_loop_init(&loop, TENDRIL_SPEED_HIGH);
    loop.device.intercept = trap_intercept;
    struct tendril_hc *hc = add_with(options);
    if (hc != NULL) {
        fake_hc_plug(hc, 1, &loop.device);
        CHECK(fake_hc_settle(hc, 10000) && tendril_hc_port_device(hc, 1) != NULL);
    }
    return hc;
}

static struct tendril_hc *start(void) {
    return start_with(NULL);
}

static struct tendril_device *device(struct tendril_hc *hc) {
    CHECK(fake_hc_settle(hc, 10000));
    struct tendril_device *dev = tendril_hc_port_device(hc, 1);
    CHECK(dev != NULL);
    return dev;
}

// Strings

// Languages cut short of their length; strings of one byte, of a length below
// two, given past their length, with a high surrogate followed by no low one,
// or cut short; and a device gone before its string is read.
static void odd_strings(void) {
    static const uint8_t languages[] = { 6, TENDRIL_DT_STRING, 0x09, 0x04 };
    static const uint8_t one[] = { 1 };
    static const uint8_t no_length[] = { 1, TENDRIL_DT_STRING };
    static const uint8_t longer[] = { 4, TENDRIL_DT_STRING, 'A', 0, 'B', 0 };
    static const uint8_t unpaired[] = { 6, TENDRIL_DT_STRING, 0x00, 0xd8, 0x00, 0xe0 };
    model_loop_init(&loop, TENDRIL_SPEED_HIGH);
    loop.device.intercept = trap_intercept;
    struct tendril_hc *hc = add_with(NULL);
    if (hc == NULL) {
        return;
    }
    struct model_rule *r = reply(&loop.device, 0x0300, 1, languages, sizeof(languages));
    fake_hc_plug(hc, 1, &loop.device);
    struct tendril_device *dev = device(hc);
    CHECK(r->seen == 1);
    if (dev == NULL) {
        fake_hc_remove(hc);
        return;
    }
    CHECK(tendril_device_product(dev) != NULL);
    char text[16];
    struct op op = { false, 0 };
    reply(&loop.device, 0x0301, 1, one, sizeof(one));
    int st = finish(hc, &op, tendril_device_read_string(dev, 1, text, sizeof(text), op_done, &op));
    CHECK(st == TENDRIL_ERR_PROTOCOL);
    reply(&loop.device, 0x0301, 1, no_length, sizeof(no_length));
    st = finish(hc, &op, tendril_device_read_string(dev, 1, text, sizeof(text), op_done, &op));
    CHECK(st == TENDRIL_ERR_PROTOCOL);
    reply(&loop.device, 0x0301, 1, longer, sizeof(longer));
    st = finish(hc, &op, tendril_device_read_string(dev, 1, text, sizeof(text), op_done, &op));
    CHECK(st == TENDRIL_OK && strcmp(text, "A") == 0);
    // Both units replaced, the second taken as it is.
    reply(&loop.device, 0x0301, 1, unpaired, sizeof(unpaired));
    st = finish(hc, &op, tendril_device_read_string(dev, 1, text, sizeof(text), op_done, &op));
    CHECK(st == TENDRIL_OK && strcmp(text, "\xef\xbf\xbd\xee\x80\x80") == 0);
    rule(&loop.device, STD_IN, TENDRIL_REQ_GET_DESCRIPTOR, 0x0301, 1, TENDRIL_ERR_SHORT);
    st = finish(hc, &op, tendril_device_read_string(dev, 1, text, sizeof(text), op_done, &op));
    CHECK(st == TENDRIL_ERR_PROTOCOL);
    tendril_device_ref(dev);
    fake_hc_plug(hc, 1, NULL);
    fake_hc_run(hc, 100);
    st = tendril_device_read_string(dev, 1, text, sizeof(text), op_done, &op);
    CHECK(st == TENDRIL_ERR_NO_DEVICE);
    tendril_device_unref(dev);
    fake_hc_remove(hc);
}

// Configurations

// A device of up to five configurations, its descriptors set by each case.
static uint8_t plain_desc[18];
static const uint8_t *plain_configs[5];
static struct model_device plain;

static void plain_init(size_t num_configs) {
    static const uint8_t device_desc[] = {
        18, TENDRIL_DT_DEVICE, 0x00, 0x02, 0, 0, 0, 64,
        0x34, 0x12, 0x00, 0x05, 0x00, 0x01, 0, 0, 0, 1
    };
    memcpy(plain_desc, device_desc, sizeof(device_desc));
    plain_desc[17] = (uint8_t)num_configs;
    memset(&plain, 0, sizeof(struct model_device));
    plain.speed = TENDRIL_SPEED_HIGH;
    plain.device = plain_desc;
    plain.configs = plain_configs;
    plain.num_configs = num_configs;
    plain.intercept = trap_intercept;
}

// One interface of no endpoints, of 100 mA.
static const uint8_t bare_config[] = {
    9, TENDRIL_DT_CONFIGURATION, 18, 0, 1, 1, 0, 0x80, 50,
    9, TENDRIL_DT_INTERFACE, 0, 0, 0, TENDRIL_CLASS_VENDOR, 0, 0, 0
};
static const uint8_t bare_config_3[] = {
    9, TENDRIL_DT_CONFIGURATION, 18, 0, 1, 3, 0, 0x80, 50,
    9, TENDRIL_DT_INTERFACE, 0, 0, 0, TENDRIL_CLASS_VENDOR, 0, 0, 0
};
static const uint8_t bare_config_4[] = {
    9, TENDRIL_DT_CONFIGURATION, 18, 0, 1, 4, 0, 0x80, 50,
    9, TENDRIL_DT_INTERFACE, 0, 0, 0, TENDRIL_CLASS_VENDOR, 0, 0, 0
};
// Two interfaces of no endpoints, of 100 mA.
static const uint8_t pair_config_5[] = {
    9, TENDRIL_DT_CONFIGURATION, 27, 0, 2, 5, 0, 0x80, 50,
    9, TENDRIL_DT_INTERFACE, 0, 0, 0, TENDRIL_CLASS_VENDOR, 0, 0, 0,
    9, TENDRIL_DT_INTERFACE, 1, 0, 0, TENDRIL_CLASS_VENDOR, 0, 0, 0
};
// A bulk endpoint, of 500 mA.
static const uint8_t heavy_config[] = {
    9, TENDRIL_DT_CONFIGURATION, 25, 0, 1, 1, 0, 0x80, 250,
    9, TENDRIL_DT_INTERFACE, 0, 0, 1, TENDRIL_CLASS_VENDOR, 0, 0, 0,
    7, TENDRIL_DT_ENDPOINT, 0x81, TENDRIL_ENDPOINT_XFER_BULK, 0x00, 0x02, 0
};

static uint8_t active_value(struct tendril_hc *hc, size_t port_on_hub) {
    struct tendril_device *dev = tendril_hc_port_device(hc, 1);
    while (dev != NULL && port_on_hub != 0) {
        dev = tendril_device_child(dev, (uint8_t)port_on_hub);
        port_on_hub = 0;
    }
    const struct tendril_config_descriptor *cd = NULL;
    if (dev != NULL) {
        cd = tendril_device_active_config(dev);
    }
    return cd != NULL ? cd->configuration_value : 0;
}

// A configuration whose own descriptor is too short, which the device gives as
// its second.
static const uint8_t malformed[] = {
    8, TENDRIL_DT_CONFIGURATION, 18, 0, 1, 2, 0, 0x80, 50
};

// The first configuration bare and the second malformed: the first is taken,
// and asked for a configuration it does not have, the device passes over the
// one it could not use. Behind a bus-powered hub, itself behind a self-powered
// one, a device whose first configuration draws too much takes the first it
// can power that is not bare.
static void config_fallbacks(void) {
    struct tendril_hc *hc = add_with(NULL);
    if (hc == NULL) {
        return;
    }
    plain_init(2);
    plain_configs[0] = bare_config;
    plain_configs[1] = heavy_config;
    reply(&plain, 0x0201, SIZE_MAX, malformed, sizeof(malformed));
    fake_hc_plug(hc, 1, &plain);
    struct tendril_device *dev = device(hc);
    CHECK(active_value(hc, 0) == 1);
    struct op op = { false, 0 };
    if (dev != NULL) {
        int st = tendril_device_set_configuration(dev, 3, op_done, &op);
        CHECK(st == TENDRIL_ERR_INVALID);
    }
    fake_hc_plug(hc, 1, NULL);
    fake_hc_run(hc, 100);
    model_rules_clear();
    model_hub_init(&hub, 2, TENDRIL_SPEED_HIGH);
    model_hub_init(&lower, 2, TENDRIL_SPEED_HIGH);
    lower.config[7] = 0x80;
    plain_init(5);
    plain_configs[0] = heavy_config;
    plain_configs[1] = heavy_config;
    plain_configs[2] = bare_config_3;
    plain_configs[3] = bare_config_4;
    plain_configs[4] = pair_config_5;
    reply(&plain, 0x0201, SIZE_MAX, malformed, sizeof(malformed));
    model_hub_plug(&lower, 1, &plain);
    model_hub_plug(&hub, 1, &lower.device);
    fake_hc_plug(hc, 1, &hub.device);
    CHECK(fake_hc_settle(hc, 20000));
    struct tendril_device *upper = tendril_hc_port_device(hc, 1);
    struct tendril_device *middle = upper != NULL ? tendril_device_child(upper, 1) : NULL;
    dev = middle != NULL ? tendril_device_child(middle, 1) : NULL;
    const struct tendril_config_descriptor *cd = NULL;
    if (dev != NULL) {
        cd = tendril_device_active_config(dev);
    }
    CHECK(cd != NULL && cd->configuration_value == 5);
    fake_hc_remove(hc);
}

// Descriptors

// An interface association too short to be one, a self-powered configuration
// without the bit that USB 2.0 reserves set, the configuration read cut short
// by the controller, a BOS whose whole read comes back short, a hub class
// device with no interface, and a hub that reports its power source in no
// bytes; then a hub and a device known to report self power wrongly.
static uint8_t odd_config[32];

static void odd_descriptors(void) {
    static const uint8_t config[] = {
        9, TENDRIL_DT_CONFIGURATION, 32, 0, 1, 1, 0, 0x40, 50,
        7, TENDRIL_DT_INTERFACE_ASSOCIATION, 0, 1, TENDRIL_CLASS_VENDOR, 0, 0,
        9, TENDRIL_DT_INTERFACE, 0, 0, 1, TENDRIL_CLASS_VENDOR, 0, 0, 0,
        7, TENDRIL_DT_ENDPOINT, 0x81, TENDRIL_ENDPOINT_XFER_BULK, 0x00, 0x02, 0
    };
    static const uint8_t bos[] = {
        5, TENDRIL_DT_BOS, 12, 0, 1,
        7, TENDRIL_DT_DEVICE_CAPABILITY, 2, 0x02, 0, 0, 0
    };
    static const uint8_t short_bos[] = {
        5, TENDRIL_DT_BOS, 12
    };
    static const uint8_t hub_config[] = {
        9, TENDRIL_DT_CONFIGURATION, 9, 0, 0, 1, 0, 0x80, 50
    };
    struct tendril_hc *hc = add_with(NULL);
    if (hc == NULL) {
        return;
    }
    for (size_t i = 0; i < 3; i++) {
        plain_init(1);
        memcpy(odd_config, config, sizeof(config));
        plain_configs[0] = odd_config;
        switch (i) {
            case 0: {
                plain_desc[2] = 0x10;
                plain.bos = bos;
                struct model_rule *r = reply(&plain, 0x0f00, 1, short_bos, sizeof(short_bos));
                r->skip = 1;
                break;
            }
            case 1: {
                rule(&plain, STD_IN, TENDRIL_REQ_GET_DESCRIPTOR, 0x0200, 1, TENDRIL_ERR_SHORT);
                break;
            }
            default: {
                plain_desc[4] = TENDRIL_CLASS_HUB;
                plain_configs[0] = hub_config;
                break;
            }
        }
        fake_hc_plug(hc, 1, &plain);
        struct tendril_device *dev = device(hc);
        if (i == 0) {
            CHECK(dev != NULL && tendril_device_bos(dev) == NULL);
        }
        if (i == 2) {
            CHECK(dev != NULL && tendril_device_num_ports(dev) == 0);
        }
        fake_hc_plug(hc, 1, NULL);
        fake_hc_run(hc, 100);
        model_rules_clear();
    }
    // A hub whose GET_STATUS gives no bytes, or says it is bus-powered, which
    // its configuration allows.
    static const uint8_t bus_powered[] = { 0, 0 };
    struct tendril_device *h = NULL;
    for (size_t i = 0; i < 2; i++) {
        model_hub_init(&hub, 2, TENDRIL_SPEED_HIGH);
        hub.device.intercept = trap_intercept;
        struct model_rule *r = rule(&hub.device, STD_IN, TENDRIL_REQ_GET_STATUS, -1, 1, 0);
        if (i == 1) {
            r->reply = bus_powered;
            r->reply_size = sizeof(bus_powered);
        }
        fake_hc_plug(hc, 1, &hub.device);
        h = device(hc);
        CHECK(h != NULL && h->hub != NULL && h->hub->port_power == 100);
        fake_hc_plug(hc, 1, NULL);
        fake_hc_run(hc, 100);
        model_rules_clear();
    }
    // The MCT HUB0100 and USB232 are taken as bus-powered whatever they say.
    model_hub_init(&hub, 2, TENDRIL_SPEED_HIGH);
    hub.device_desc[8] = 0x11;
    hub.device_desc[9] = 0x07;
    hub.device_desc[10] = 0x00;
    hub.device_desc[11] = 0x01;
    hub.device_desc[12] = 0x02;
    hub.device_desc[13] = 0x01;
    fake_hc_plug(hc, 1, &hub.device);
    h = device(hc);
    CHECK(h != NULL && h->hub != NULL && h->hub->port_power == 100);
    fake_hc_plug(hc, 1, NULL);
    fake_hc_run(hc, 100);
    plain_init(1);
    plain_desc[8] = 0x11;
    plain_desc[9] = 0x07;
    plain_desc[10] = 0x10;
    plain_desc[11] = 0x02;
    plain_desc[12] = 0x02;
    plain_desc[13] = 0x01;
    memcpy(odd_config, config, sizeof(config));
    odd_config[7] = 0xc0;
    plain_configs[0] = odd_config;
    fake_hc_plug(hc, 1, &plain);
    struct tendril_device *dev = device(hc);
    struct op op = { false, 0 };
    if (dev != NULL) {
        int st = finish(hc, &op, tendril_device_set_configuration(dev, 1, op_done, &op));
        CHECK(st == TENDRIL_OK && !dev->self_powered);
    }
    // Self-powered, as its configuration says, once configured again.
    plain_desc[12] = 0x03;
    fake_hc_plug(hc, 1, NULL);
    fake_hc_run(hc, 100);
    fake_hc_plug(hc, 1, &plain);
    dev = device(hc);
    if (dev != NULL) {
        int st = finish(hc, &op, tendril_device_set_configuration(dev, 1, op_done, &op));
        CHECK(st == TENDRIL_OK && dev->self_powered);
    }
    fake_hc_remove(hc);
}

// The controller

// The controller fails at a step of what the core asks of it, the request
// before that step answered: a device's endpoint 0 set up, its endpoints, its
// configuration undone after SET_CONFIGURATION failed twice, a configuration
// change's request, its endpoints dropped, its request refused, an alternate
// setting refused, a reset, and a suspend arming remote wakeup. Each time the
// controller starts again, and the device comes back.
static bool kill_on_reset;

static void kill_hook(uint8_t port, struct tendril_port_status *st, void *ctx) {
    (void)port;
    (void)ctx;
    if (kill_on_reset && (st->change & TENDRIL_PORT_STAT_C_RESET) != 0) {
        kill_on_reset = false;
        fake_hc_fail(trap_hc);
    }
}

static bool configure_called(void *ctx) {
    return fake_hc_op_calls(FAKE_HC_OP_CONFIGURE) >= *(const size_t *)ctx;
}

static int dying_request(struct tendril_hc *hc, struct tendril_device *dev, size_t variant) {
    struct op op = { false, 0 };
    struct tendril_interface *intf = tendril_device_find_interface(dev, 0);
    switch (variant) {
        case 3: {
            set_trap(STD_OUT, TENDRIL_REQ_SET_CONFIGURATION, 0, TRAP_KILL, MODEL_PASS);
            return finish(hc, &op, tendril_device_set_configuration(dev, 2, op_done, &op));
        }
        case 4: {
            size_t calls = fake_hc_op_calls(FAKE_HC_OP_CONFIGURE) + 1;
            CHECK(tendril_device_set_configuration(dev, 2, op_done, &op) == TENDRIL_OK);
            CHECK(fake_hc_run_until(hc, configure_called, &calls, 1000));
            fake_hc_fail(hc);
            return finish(hc, &op, TENDRIL_OK);
        }
        case 5: {
            set_trap(STD_OUT, TENDRIL_REQ_SET_CONFIGURATION, 2, TRAP_KILL, TENDRIL_ERR_STALL);
            return finish(hc, &op, tendril_device_set_configuration(dev, 2, op_done, &op));
        }
        case 6: {
            set_trap(INTF_OUT, TENDRIL_REQ_SET_INTERFACE, 1, TRAP_KILL, TENDRIL_ERR_IO);
            if (intf == NULL) {
                return NEVER;
            }
            return finish(hc, &op, tendril_interface_set_alt(intf, 1, op_done, &op));
        }
        case 7: {
            kill_on_reset = true;
            fake_hc_status_hook(kill_hook, NULL);
            int st = finish(hc, &op, tendril_device_reset(dev, op_done, &op));
            fake_hc_status_hook(NULL, NULL);
            return st;
        }
        default: {
            set_trap(
                STD_OUT, TENDRIL_REQ_SET_FEATURE, TENDRIL_FEATURE_DEVICE_REMOTE_WAKEUP, TRAP_KILL,
                MODEL_PASS
            );
            return finish(hc, &op, tendril_device_suspend(dev, true, op_done, &op));
        }
    }
}

static void controller_dies(void) {
    for (size_t i = 0; i < 9; i++) {
        // The first device read whole only once the controller addresses it.
        struct fake_hc_options options = { 0 };
        options.offer = (uint32_t)1 << FAKE_HC_OP_DEVICE_RESET
                      | (uint32_t)1 << FAKE_HC_OP_DEVICE_SUSPEND;
        if (i != 0) {
            options.offer |= (uint32_t)1 << FAKE_HC_OP_DEVICE_ADDRESS;
        }
        model_loop_init(&loop, TENDRIL_SPEED_HIGH);
        loop.device.intercept = trap_intercept;
        struct tendril_hc *hc = add_with(&options);
        if (hc == NULL) {
            return;
        }
        if (i == 0) {
            set_trap(STD_IN, TENDRIL_REQ_GET_DESCRIPTOR, 0x0100, TRAP_KILL, MODEL_PASS);
        } else if (i == 1) {
            set_trap(STD_IN, TENDRIL_REQ_GET_DESCRIPTOR, 0x0303, TRAP_KILL, MODEL_PASS);
        } else if (i == 2) {
            rule(&loop.device, STD_OUT, TENDRIL_REQ_SET_CONFIGURATION, 1, 2, TENDRIL_ERR_STALL);
            set_trap(STD_OUT, TENDRIL_REQ_SET_CONFIGURATION, 0, TRAP_KILL, MODEL_PASS);
        }
        fake_hc_plug(hc, 1, &loop.device);
        fake_hc_run(hc, 3000);
        struct tendril_device *dev = device(hc);
        CHECK(!trap.armed);
        if (i >= 3 && dev != NULL) {
            int st = dying_request(hc, dev, i);
            CHECK(st != TENDRIL_OK && st != NEVER && !trap.armed && !kill_on_reset);
            fake_hc_run(hc, 100);
        }
        CHECK(fake_hc_settle(hc, 20000) && tendril_hc_port_device(hc, 1) != NULL);
        fake_hc_remove(hc);
    }
}

// Refusals

// Requests refused while the device is busy: a suspend while it is still being
// enumerated; an alternate setting, a configuration, and a reset while it
// suspends; a control request too long to describe; and on a device gone, a
// halt to clear.
static bool has_device(void *ctx) {
    (void)ctx;
    return tendril_hc_port_device(trap_hc, 1) != NULL;
}

static void busy_refusals(void) {
    model_loop_init(&loop, TENDRIL_SPEED_HIGH);
    struct tendril_hc *hc = add_with(NULL);
    if (hc == NULL) {
        return;
    }
    fake_hc_plug(hc, 1, &loop.device);
    CHECK(fake_hc_run_until(hc, has_device, NULL, 2000));
    struct tendril_device *dev = tendril_hc_port_device(hc, 1);
    struct op op = { false, 0 };
    if (dev != NULL) {
        CHECK(tendril_device_suspend(dev, false, op_done, &op) == TENDRIL_ERR_BUSY);
    }
    dev = device(hc);
    struct tendril_interface *intf = dev != NULL ? tendril_device_find_interface(dev, 0) : NULL;
    if (intf != NULL) {
        CHECK(tendril_device_suspend(dev, false, op_done, &op) == TENDRIL_OK);
        CHECK(tendril_interface_set_alt(intf, 1, op_done, &op) == TENDRIL_ERR_BUSY);
        CHECK(tendril_device_set_configuration(dev, 2, op_done, &op) == TENDRIL_ERR_BUSY);
        CHECK(tendril_device_reset(dev, op_done, &op) == TENDRIL_ERR_BUSY);
        CHECK(finish(hc, &op, TENDRIL_OK) == TENDRIL_OK);
        CHECK(finish(hc, &op, tendril_device_resume(dev, op_done, &op)) == TENDRIL_OK);
        struct tendril_transfer xfer;
        struct tendril_async async;
        size_t too_long = (size_t)UINT16_MAX + 1;
        int st = tendril_control_async(
            dev, &xfer, STD_IN, TENDRIL_REQ_GET_STATUS, 0, 0, buf, too_long, &async
        );
        CHECK(st == TENDRIL_ERR_INVALID);
        struct tendril_endpoint *ep0 = tendril_device_ep0(dev);
        tendril_device_ref(dev);
        fake_hc_plug(hc, 1, NULL);
        fake_hc_run(hc, 100);
        CHECK(tendril_endpoint_clear_halt(ep0, op_done, &op) == TENDRIL_ERR_NO_DEVICE);
        // Taken away again, it is left as it is.
        tendril_device_disconnect(dev);
        tendril_device_unref(dev);
    }
    fake_hc_remove(hc);
}

// Wakeups

// A device that cannot signal a wakeup, unconfigured or as its configuration
// says, suspended asking for one anyway; then a wakeup told of as the device
// is awake, as it suspends, as a suspend or a resume fails, with no memory to
// resume it, as it suspends and goes, and once it is gone.
static void wakeups(void) {
    struct tendril_hc *hc = start();
    struct tendril_device *dev = hc != NULL ? device(hc) : NULL;
    if (dev == NULL) {
        if (hc != NULL) {
            fake_hc_remove(hc);
        }
        return;
    }
    struct op op = { false, 0 };
    CHECK(tendril_device_can_wake(dev));
    CHECK(finish(hc, &op, tendril_device_set_configuration(dev, 0, op_done, &op)) == 0);
    CHECK(!tendril_device_can_wake(dev));
    CHECK(finish(hc, &op, tendril_device_set_configuration(dev, 2, op_done, &op)) == 0);
    CHECK(!tendril_device_can_wake(dev));
    CHECK(finish(hc, &op, tendril_device_suspend(dev, true, op_done, &op)) == TENDRIL_OK);
    CHECK(!dev->pm_wake);
    CHECK(finish(hc, &op, tendril_device_resume(dev, op_done, &op)) == TENDRIL_OK);
    tendril_device_woke(dev);
    CHECK(!dev->pm_woke && !dev->pm_busy);
    // As it suspends: taken as awake once the suspend is over, the port, which
    // the device signalled the wakeup on, then coming back too.
    CHECK(tendril_device_suspend(dev, false, op_done, &op) == TENDRIL_OK);
    tendril_device_woke(dev);
    CHECK(finish(hc, &op, TENDRIL_OK) == TENDRIL_OK);
    fake_hc_run(hc, 100);
    CHECK(!tendril_device_suspended(dev));
    loop.device.remote_wakeup = true;
    CHECK(fake_hc_wake(hc, 1));
    fake_hc_run(hc, 500);
    // As a suspend fails, and as a resume fails: told of once it is awake.
    CHECK(tendril_device_suspend(dev, false, op_done, &op) == TENDRIL_OK);
    tendril_device_woke(dev);
    fake_hc_fail_op(FAKE_HC_OP_PORT_SET, 1, 1, TENDRIL_ERR_IO, false);
    CHECK(finish(hc, &op, TENDRIL_OK) == TENDRIL_ERR_IO && !tendril_device_suspended(dev));
    CHECK(finish(hc, &op, tendril_device_suspend(dev, false, op_done, &op)) == TENDRIL_OK);
    CHECK(tendril_device_resume(dev, op_done, &op) == TENDRIL_OK);
    tendril_device_woke(dev);
    fake_hc_fail_op(FAKE_HC_OP_PORT_CLEAR, 1, 1, TENDRIL_ERR_IO, false);
    CHECK(finish(hc, &op, TENDRIL_OK) == TENDRIL_ERR_IO && tendril_device_suspended(dev));
    CHECK(finish(hc, &op, tendril_device_resume(dev, op_done, &op)) == TENDRIL_OK);
    // No memory to resume it: the wakeup waits for the next resume.
    CHECK(finish(hc, &op, tendril_device_suspend(dev, false, op_done, &op)) == TENDRIL_OK);
    glue_fail_alloc(1);
    tendril_device_woke(dev);
    CHECK(tendril_device_suspended(dev));
    CHECK(finish(hc, &op, tendril_device_resume(dev, op_done, &op)) == TENDRIL_OK);
    // Told of as it suspends and goes, then once it has gone.
    tendril_device_ref(dev);
    CHECK(tendril_device_suspend(dev, false, op_done, &op) == TENDRIL_OK);
    tendril_device_woke(dev);
    fake_hc_plug(hc, 1, NULL);
    CHECK(finish(hc, &op, TENDRIL_OK) == TENDRIL_ERR_NO_DEVICE && tendril_device_gone(dev));
    tendril_device_woke(dev);
    CHECK(!tendril_device_suspended(dev));
    tendril_device_unref(dev);
    fake_hc_remove(hc);
}

// Alternate settings and resets

// An alternate setting whose request the controller refuses, then the
// controller refusing to go back to the old setting, at once or later, and
// failing to close the new one too: the device is left in the old setting.
static void alt_failures(void) {
    struct tendril_hc *hc = start();
    struct tendril_device *dev = hc != NULL ? device(hc) : NULL;
    struct tendril_interface *intf = dev != NULL ? tendril_device_find_interface(dev, 0) : NULL;
    struct op op = { false, 0 };
    if (intf != NULL) {
        fake_hc_fail_op(FAKE_HC_OP_SUBMIT, 1, 1, TENDRIL_ERR_IO, false);
        fake_hc_fail_op(FAKE_HC_OP_CONFIGURE, 2, 1, TENDRIL_ERR_IO, false);
        int st = finish(hc, &op, tendril_interface_set_alt(intf, 1, op_done, &op));
        CHECK(st == TENDRIL_ERR_IO && intf->cur_alt == 0);
        rule(&loop.device, INTF_OUT, TENDRIL_REQ_SET_INTERFACE, 1, 1, TENDRIL_ERR_STALL);
        fake_hc_fail_op(FAKE_HC_OP_CONFIGURE, 2, 2, TENDRIL_ERR_IO, true);
        st = finish(hc, &op, tendril_interface_set_alt(intf, 1, op_done, &op));
        CHECK(st == TENDRIL_ERR_STALL);
    }
    if (hc != NULL) {
        fake_hc_remove(hc);
    }
}

// A reset that puts an interface back in its alternate setting: refused with
// an error, which loses the device, and stalled by an interface whose only
// setting is numbered other than 0, as USB 2.0 9.4.10 allows; and a
// configuration change whose request the controller refuses.
static const uint8_t lone_alt_config[] = {
    9, TENDRIL_DT_CONFIGURATION, 18, 0, 1, 1, 0, 0x80, 50,
    9, TENDRIL_DT_INTERFACE, 0, 5, 0, TENDRIL_CLASS_VENDOR, 0, 0, 0
};

static void reset_alternates(void) {
    struct tendril_hc *hc = start();
    struct tendril_device *dev = hc != NULL ? device(hc) : NULL;
    struct tendril_interface *intf = dev != NULL ? tendril_device_find_interface(dev, 0) : NULL;
    struct op op = { false, 0 };
    if (intf == NULL) {
        if (hc != NULL) {
            fake_hc_remove(hc);
        }
        return;
    }
    set_trap(STD_OUT, TENDRIL_REQ_SET_CONFIGURATION, 0, TRAP_REFUSE, MODEL_PASS);
    int st = finish(hc, &op, tendril_device_set_configuration(dev, 2, op_done, &op));
    CHECK(st == TENDRIL_ERR_IO && !trap.armed);
    CHECK(finish(hc, &op, tendril_device_set_configuration(dev, 1, op_done, &op)) == 0);
    intf = tendril_device_find_interface(dev, 0);
    if (intf != NULL) {
        CHECK(finish(hc, &op, tendril_interface_set_alt(intf, 1, op_done, &op)) == 0);
        rule(&loop.device, INTF_OUT, TENDRIL_REQ_SET_INTERFACE, 1, 1, TENDRIL_ERR_IO);
        st = finish(hc, &op, tendril_device_reset(dev, op_done, &op));
        CHECK(st == TENDRIL_ERR_NO_DEVICE && glue_logged("SET_INTERFACE failed"));
    }
    fake_hc_plug(hc, 1, NULL);
    fake_hc_run(hc, 100);
    model_rules_clear();
    plain_init(1);
    plain_configs[0] = lone_alt_config;
    rule(&plain, INTF_OUT, TENDRIL_REQ_SET_INTERFACE, 5, SIZE_MAX, TENDRIL_ERR_STALL);
    fake_hc_plug(hc, 1, &plain);
    dev = device(hc);
    if (dev != NULL) {
        CHECK(finish(hc, &op, tendril_device_reset(dev, op_done, &op)) == TENDRIL_OK);
    }
    fake_hc_remove(hc);
}

// A controller that loses the transfers it is asked to cancel: a reset waits
// for them, then gives up; and a device gone, still waiting for them, is
// passed over by a driver registered meanwhile.
static struct tendril_driver bystander = {
    .name = "bystander"
};

static void lost_cancels(void) {
    struct tendril_hc *hc = start();
    struct tendril_device *dev = hc != NULL ? device(hc) : NULL;
    struct tendril_interface *intf = dev != NULL ? tendril_device_find_interface(dev, 0) : NULL;
    struct op op = { false, 0 };
    if (intf == NULL) {
        if (hc != NULL) {
            fake_hc_remove(hc);
        }
        return;
    }
    CHECK(finish(hc, &op, tendril_interface_set_alt(intf, 1, op_done, &op)) == TENDRIL_OK);
    struct tendril_endpoint *in = tendril_interface_find_endpoint(
        intf, TENDRIL_ENDPOINT_XFER_BULK, TENDRIL_DIR_IN
    );
    bool done = false;
    struct tendril_transfer xfer;
    tendril_transfer_init(&xfer, in);
    xfer.buffer = buf;
    xfer.length = 64;
    xfer.callback = transfer_done;
    xfer.context = &done;
    CHECK(tendril_transfer_submit(&xfer) == TENDRIL_OK);
    fake_hc_cancel_hangs(true);
    int st = finish(hc, &op, tendril_device_reset(dev, op_done, &op));
    CHECK(st == TENDRIL_ERR_BUSY && glue_logged("reset abandoned") && !done);
    tendril_device_ref(dev);
    fake_hc_plug(hc, 1, NULL);
    fake_hc_run(hc, 100);
    CHECK(tendril_device_gone(dev) && !done);
    tendril_driver_register(&bystander);
    fake_hc_run(hc, 100);
    CHECK(!done);
    tendril_device_unref(dev);
    fake_hc_remove(hc);
    CHECK(done && xfer.status == TENDRIL_ERR_NO_DEVICE);
}

// A driver for the cases below, which claims what `claim` names.
#define CLAIM_NONE 0
#define CLAIM_LOOP 1
#define CLAIM_HUB_VENDOR 2

static int claim;

static bool edge_probe(struct tendril_interface *intf) {
    struct tendril_device *dev = tendril_interface_device(intf);
    const struct tendril_interface_descriptor *id = tendril_interface_descriptor(intf);
    switch (claim) {
        case CLAIM_LOOP: {
            return tendril_device_num_ports(dev) == 0;
        }
        case CLAIM_HUB_VENDOR: {
            return tendril_device_num_ports(dev) != 0
                && id->interface_class == TENDRIL_CLASS_VENDOR;
        }
        default: {
            return false;
        }
    }
}

static void edge_disconnect(struct tendril_interface *intf) {
    (void)intf;
}

static bool edge_suspend(struct tendril_interface *intf) {
    (void)intf;
    return true;
}

static struct tendril_driver edge_driver = {
    .name = "edge",
    .probe = edge_probe,
    .disconnect = edge_disconnect,
    .suspend = edge_suspend
};

// The idle policy

// Suspends that keep failing, tried up to 64 periods apart; the policy's time
// running out as the device resets; a transfer submitted as the policy
// suspends the device, which has it resumed as soon as that is over; and a
// driver bound once the policy's time had started.
static bool idle_suspending(void *ctx) {
    const struct tendril_device *dev = ctx;
    return dev->pm_busy && dev->idle_suspend;
}

static void idle_edges(void) {
    struct tendril_hc *hc = start();
    struct tendril_device *dev = hc != NULL ? device(hc) : NULL;
    if (dev == NULL) {
        if (hc != NULL) {
            fake_hc_remove(hc);
        }
        return;
    }
    fake_hc_fail_op(FAKE_HC_OP_PORT_SET, 1, SIZE_MAX, TENDRIL_ERR_IO, false);
    tendril_set_idle_suspend(10);
    fake_hc_run(hc, 3000);
    CHECK(dev->idle_failures >= 7 && !tendril_device_suspended(dev));
    fake_hc_fail_op(FAKE_HC_OP_PORT_SET, 0, 0, TENDRIL_OK, false);
    tendril_set_idle_suspend(40);
    fake_hc_run(hc, 1);
    struct op op = { false, 0 };
    CHECK(finish(hc, &op, tendril_device_reset(dev, op_done, &op)) == TENDRIL_OK);
    // The transfer.
    CHECK(fake_hc_run_until(hc, idle_suspending, dev, 2000));
    bool done = false;
    struct tendril_transfer xfer;
    tendril_transfer_init(&xfer, tendril_device_ep0(dev));
    xfer.setup.request_type = STD_IN;
    xfer.setup.request = TENDRIL_REQ_GET_STATUS;
    xfer.setup.length = tendril_le16(2);
    xfer.buffer = buf;
    xfer.length = 2;
    xfer.callback = transfer_done;
    xfer.context = &done;
    CHECK(tendril_transfer_submit(&xfer) == TENDRIL_OK);
    CHECK(fake_hc_run_until(hc, flag_set, &done, 2000) && xfer.status == TENDRIL_OK);
    // The driver.
    tendril_set_idle_suspend(0);
    fake_hc_plug(hc, 1, NULL);
    fake_hc_run(hc, 100);
    tendril_set_idle_suspend(50);
    fake_hc_plug(hc, 1, &loop.device);
    dev = device(hc);
    claim = CLAIM_LOOP;
    tendril_driver_register(&edge_driver);
    fake_hc_run(hc, 300);
    CHECK(dev != NULL && !tendril_device_suspended(dev));
    claim = CLAIM_NONE;
    tendril_set_idle_suspend(0);
    fake_hc_remove(hc);
}

// Hubs

// The hub on root port 1 with the loopback device on its port 1; a hub that
// cannot signal wakeups where `wake` is false, and one with a vendor interface
// besides its own where `vendor` is set.
static const uint8_t vendor_hub_config[] = {
    9, TENDRIL_DT_CONFIGURATION, 34, 0, 2, 1, 0, 0xe0, 0,
    9, TENDRIL_DT_INTERFACE, 0, 0, 1, TENDRIL_CLASS_HUB, 0, 0, 0,
    7, TENDRIL_DT_ENDPOINT, 0x81, TENDRIL_ENDPOINT_XFER_INT, 2, 0, 12,
    9, TENDRIL_DT_INTERFACE, 1, 0, 0, TENDRIL_CLASS_VENDOR, 0, 0, 0
};

static struct tendril_hc *hub_start(bool wake, bool vendor) {
    model_hub_init(&hub, 2, TENDRIL_SPEED_HIGH);
    if (!wake) {
        hub.config[7] = 0xc0;
    }
    if (vendor) {
        hub.configs[0] = vendor_hub_config;
    }
    hub.device.intercept = trap_intercept;
    model_loop_init(&loop, TENDRIL_SPEED_HIGH);
    model_hub_plug(&hub, 1, &loop.device);
    struct tendril_hc *hc = add_with(NULL);
    if (hc != NULL) {
        fake_hc_plug(hc, 1, &hub.device);
        CHECK(fake_hc_settle(hc, 10000));
    }
    return hc;
}

static struct tendril_device *hub_child(struct tendril_hc *hc) {
    struct tendril_device *h = tendril_hc_port_device(hc, 1);
    struct tendril_device *dev = h != NULL ? tendril_device_child(h, 1) : NULL;
    CHECK(dev != NULL);
    return dev;
}

// A port busy, or the device awake again, as the hub's suspend starts; a
// device's resume that waits for its hub's suspend to finish, then has the hub
// resumed; and one that gives up waiting for the hub's resume.
static void hub_suspends(void) {
    struct tendril_hc *hc = hub_start(true, false);
    struct tendril_device *dev = hc != NULL ? hub_child(hc) : NULL;
    if (dev == NULL) {
        if (hc != NULL) {
            fake_hc_remove(hc);
        }
        return;
    }
    struct tendril_device *h = tendril_hc_port_device(hc, 1);
    struct op op = { false, 0 };
    struct op child = { false, 0 };
    CHECK(finish(hc, &child, tendril_device_suspend(dev, true, op_done, &child)) == 0);
    // A device plugged into port 2 just before, its connection found to settle
    // as the hub's suspend starts.
    model_loop_init(&other, TENDRIL_SPEED_HIGH);
    model_hub_plug(&hub, 2, &other.device);
    CHECK(tendril_device_suspend(h, false, op_done, &op) == TENDRIL_OK);
    hc_lock(hc);
    tendril_port_kick(&h->hub->ports[1]);
    hc_unlock(hc);
    CHECK(finish(hc, &op, TENDRIL_OK) == TENDRIL_ERR_BUSY && glue_logged("hub busy"));
    model_hub_plug(&hub, 2, NULL);
    fake_hc_run(hc, 1000);
    CHECK(fake_hc_settle(hc, 10000));
    // The device awake again as the hub's suspend starts, having signalled a
    // wakeup that its port shows once the hub is awake.
    CHECK(tendril_device_suspend(h, false, op_done, &op) == TENDRIL_OK);
    tendril_device_woke(dev);
    CHECK(finish(hc, &op, TENDRIL_OK) == TENDRIL_ERR_BUSY);
    CHECK(model_hub_wake(&hub, 1));
    fake_hc_run(hc, 1000);
    CHECK(fake_hc_settle(hc, 10000) && !tendril_device_suspended(dev));
    // The resume waits for the hub's suspend.
    CHECK(finish(hc, &child, tendril_device_suspend(dev, true, op_done, &child)) == 0);
    CHECK(tendril_device_suspend(h, true, op_done, &op) == TENDRIL_OK);
    child.done = false;
    CHECK(tendril_device_resume(dev, op_done, &child) == TENDRIL_OK);
    CHECK(finish(hc, &op, TENDRIL_OK) == TENDRIL_OK);
    CHECK(fake_hc_run_until(hc, op_finished, &child, 5000) && child.status == TENDRIL_OK);
    // The hub's resume held up past the time the device waits for it.
    CHECK(finish(hc, &child, tendril_device_suspend(dev, true, op_done, &child)) == 0);
    CHECK(finish(hc, &op, tendril_device_suspend(h, true, op_done, &op)) == TENDRIL_OK);
    CHECK(h->pm_wake);
    struct model_rule *r = rule(
        &hub.device, STD_OUT, TENDRIL_REQ_CLEAR_FEATURE, TENDRIL_FEATURE_DEVICE_REMOTE_WAKEUP,
        SIZE_MAX, MODEL_PENDING
    );
    int st = finish(hc, &child, tendril_device_resume(dev, op_done, &child));
    CHECK(st == TENDRIL_ERR_TIMEOUT);
    r->count = 0;
    fake_hc_run(hc, 6000);
    CHECK(!tendril_device_suspended(h));
    CHECK(finish(hc, &child, tendril_device_resume(dev, op_done, &child)) == TENDRIL_OK);
    fake_hc_remove(hc);
}

// A hub that cannot signal a wakeup over a device armed for one.
static void hub_without_wakeup(void) {
    struct tendril_hc *hc = hub_start(false, false);
    struct tendril_device *dev = hc != NULL ? hub_child(hc) : NULL;
    struct op op = { false, 0 };
    if (dev != NULL) {
        struct tendril_device *h = tendril_hc_port_device(hc, 1);
        CHECK(finish(hc, &op, tendril_device_suspend(dev, true, op_done, &op)) == 0);
        CHECK(finish(hc, &op, tendril_device_suspend(h, true, op_done, &op)) == 0);
        CHECK(!h->pm_wake && tendril_device_suspended(h));
    }
    if (hc != NULL) {
        fake_hc_remove(hc);
    }
}

// A hub with an interface of another class besides its own, which a driver
// claims, suspended and resumed with it.
static void hub_with_vendor_interface(void) {
    claim = CLAIM_HUB_VENDOR;
    tendril_driver_register(&edge_driver);
    struct tendril_hc *hc = hub_start(true, true);
    struct tendril_device *dev = hc != NULL ? hub_child(hc) : NULL;
    struct op op = { false, 0 };
    if (dev != NULL) {
        struct tendril_device *h = tendril_hc_port_device(hc, 1);
        struct tendril_interface *vendor = tendril_device_find_interface(h, 1);
        CHECK(vendor != NULL && vendor->driver == &edge_driver);
        CHECK(finish(hc, &op, tendril_device_suspend(dev, false, op_done, &op)) == 0);
        CHECK(finish(hc, &op, tendril_device_suspend(h, false, op_done, &op)) == 0);
        CHECK(finish(hc, &op, tendril_device_resume(dev, op_done, &op)) == 0);
        CHECK(!tendril_device_suspended(h));
    }
    claim = CLAIM_NONE;
    if (hc != NULL) {
        fake_hc_remove(hc);
    }
}

static const struct check_case cases[] = {
    { "odd_strings", odd_strings },
    { "config_fallbacks", config_fallbacks },
    { "odd_descriptors", odd_descriptors },
    { "controller_dies", controller_dies },
    { "busy_refusals", busy_refusals },
    { "wakeups", wakeups },
    { "alt_failures", alt_failures },
    { "reset_alternates", reset_alternates },
    { "lost_cancels", lost_cancels },
    { "idle_edges", idle_edges },
    { "hub_suspends", hub_suspends },
    { "hub_without_wakeup", hub_without_wakeup },
    { "hub_with_vendor_interface", hub_with_vendor_interface }
};

int main(int argc, char **argv) {
    return check_main(argc, argv, cases, sizeof(cases) / sizeof(struct check_case));
}
