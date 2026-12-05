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

// A controller with a hub and devices plugged in and out, suspended, woken,
// reset, reconfigured, and failed, in an order the fuzzer chooses, every
// message logged formatted; then everything is unplugged and the controller
// removed, which must give everything back.

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <tendril/glue.h>
#include <tendril/spec.h>
#include <tendril/tendril.h>
#include <host/exercise.h>
#include <host/fake_hc.h>
#include <host/glue.h>
#include <host/model.h>
#include <host/model_hid.h>
#include <host/model_loop.h>

#define HUB_PORTS 4
#define LEAVES 4
// In place of a leaf: nothing, or the hub.
#define NONE SIZE_MAX
#define HUB LEAVES

// What is plugged where: each root port's leaf or hub, and each hub port's
// leaf.
struct world {
    struct tendril_hc *hc;
    struct model_hub hub;
    struct model_hid hids[2];
    struct model_loop loops[2];
    struct model_device *leaves[LEAVES];
    size_t root[2];
    size_t hub_ports[HUB_PORTS];
};

static struct world w;

struct input {
    const uint8_t *data;
    size_t size;
    size_t pos;
};

static uint8_t next(struct input *in) {
    return in->pos < in->size ? in->data[in->pos++] : 0;
}

static void ignore(void *ctx, int status) {
    (void)ctx;
    (void)status;
}

static bool leaf_plugged(size_t leaf) {
    for (size_t i = 0; i < 2; i++) {
        if (w.root[i] == leaf) {
            return true;
        }
    }
    for (size_t i = 0; i < HUB_PORTS; i++) {
        if (w.hub_ports[i] == leaf) {
            return true;
        }
    }
    return false;
}

static struct model_device *model_for(size_t which) {
    return which == HUB ? &w.hub.device : w.leaves[which];
}

// The devices present, the hub's children after the root ports' devices.
static struct tendril_device *device(uint8_t pick) {
    struct tendril_device *devs[2 + HUB_PORTS];
    size_t n = 0;
    for (size_t p = 1; p <= 2; p++) {
        struct tendril_device *dev = tendril_hc_port_device(w.hc, (uint8_t)p);
        if (dev == NULL) {
            continue;
        }
        devs[n++] = dev;
        for (size_t q = 1; q <= tendril_device_num_ports(dev) && q <= HUB_PORTS; q++) {
            struct tendril_device *child = tendril_device_child(dev, (uint8_t)q);
            if (child != NULL) {
                devs[n++] = child;
            }
        }
    }
    return n != 0 ? devs[pick % n] : NULL;
}

static bool is_loop(struct tendril_device *dev) {
    const struct tendril_device_descriptor *d = tendril_device_descriptor(dev);
    return tendril_le16(d->vendor_id) == MODEL_LOOP_VENDOR
        && tendril_le16(d->product_id) == MODEL_LOOP_PRODUCT;
}

static void step(struct input *in) {
    uint8_t op = next(in);
    uint8_t arg = next(in);
    switch (op % 15) {
        case 0: {
            size_t which = (size_t)arg % (LEAVES + 1);
            size_t port = (arg >> 4) & 1;
            if (w.root[port] == NONE && !leaf_plugged(which)) {
                w.root[port] = which;
                fake_hc_plug(w.hc, (uint8_t)(port + 1), model_for(which));
            }
            break;
        }
        case 1: {
            size_t port = arg & 1;
            w.root[port] = NONE;
            fake_hc_plug(w.hc, (uint8_t)(port + 1), NULL);
            break;
        }
        case 2: {
            size_t which = (size_t)arg % LEAVES;
            size_t port = (size_t)(arg >> 4) % HUB_PORTS;
            if (w.hub_ports[port] == NONE && !leaf_plugged(which)) {
                w.hub_ports[port] = which;
                model_hub_plug(&w.hub, port + 1, w.leaves[which]);
            }
            break;
        }
        case 3: {
            size_t port = (size_t)arg % HUB_PORTS;
            w.hub_ports[port] = NONE;
            model_hub_plug(&w.hub, port + 1, NULL);
            break;
        }
        case 4: {
            fake_hc_run(w.hc, (uint64_t)arg * 4);
            break;
        }
        case 5: {
            struct tendril_device *dev = device(arg);
            if (dev != NULL) {
                (void)tendril_device_suspend(dev, (arg & 0x80) != 0, ignore, NULL);
            }
            break;
        }
        case 6: {
            struct tendril_device *dev = device(arg);
            if (dev != NULL) {
                (void)tendril_device_resume(dev, ignore, NULL);
            }
            break;
        }
        case 7: {
            if ((arg & 0x80) != 0) {
                (void)fake_hc_wake(w.hc, (uint8_t)((arg & 1) + 1));
            } else {
                (void)model_hub_wake(&w.hub, (size_t)(arg % HUB_PORTS) + 1);
            }
            break;
        }
        case 8: {
            struct tendril_device *dev = device(arg);
            if (dev != NULL) {
                (void)tendril_device_reset(dev, ignore, NULL);
            }
            break;
        }
        case 9: {
            struct tendril_device *dev = device(arg);
            if (dev != NULL) {
                (void)tendril_device_set_configuration(dev, (uint8_t)(arg >> 6), ignore, NULL);
            }
            break;
        }
        case 10: {
            model_hub_over_current(&w.hub, (size_t)(arg % HUB_PORTS) + 1, (arg & 0x80) != 0);
            break;
        }
        case 11: {
            glue_fail_alloc((size_t)arg % 64);
            break;
        }
        case 12: {
            if (arg == 0x5a) {
                fake_hc_fail(w.hc);
            }
            break;
        }
        case 13: {
            // These poll until done, the clock moving on a millisecond each
            // time rather than a microsecond.
            fake_hc_poll_step(1);
            if (tendril_hc_suspend(w.hc, (arg & 1) != 0) == TENDRIL_OK) {
                (void)tendril_hc_resume(w.hc);
            }
            fake_hc_poll_step(0);
            break;
        }
        default: {
            // Only on a loopback device, as a driver may have transfers on the
            // endpoints of another's interface.
            struct tendril_device *dev = device(arg);
            struct tendril_interface *intf = NULL;
            if (dev != NULL && is_loop(dev)) {
                intf = tendril_device_find_interface(dev, 0);
            }
            if (intf != NULL) {
                (void)tendril_interface_set_alt(intf, (uint8_t)(arg >> 7), ignore, NULL);
            }
            break;
        }
    }
}

int LLVMFuzzerTestOneInput(const uint8_t *data, size_t size);

int LLVMFuzzerTestOneInput(const uint8_t *data, size_t size) {
    glue_reset();
    tendril_set_log_level(TENDRIL_LOG_TRACE);
    exercise_register();
    model_hub_init(&w.hub, HUB_PORTS, TENDRIL_SPEED_HIGH);
    model_hid_init(
        &w.hids[0], model_hid_keyboard_desc, model_hid_keyboard_desc_size, 1, TENDRIL_SPEED_FULL
    );
    model_hid_init(
        &w.hids[1], model_hid_mouse_desc, model_hid_mouse_desc_size, 2, TENDRIL_SPEED_LOW
    );
    model_loop_init(&w.loops[0], TENDRIL_SPEED_HIGH);
    model_loop_init(&w.loops[1], TENDRIL_SPEED_FULL);
    w.leaves[0] = &w.hids[0].device;
    w.leaves[1] = &w.hids[1].device;
    w.leaves[2] = &w.loops[0].device;
    w.leaves[3] = &w.loops[1].device;
    w.root[0] = NONE;
    w.root[1] = NONE;
    for (size_t i = 0; i < HUB_PORTS; i++) {
        w.hub_ports[i] = NONE;
    }
    w.hc = fake_hc_add(2);
    if (w.hc == NULL) {
        abort();
    }
    struct input in = { data, size, 0 };
    for (size_t i = 0; i < 64 && in.pos < in.size; i++) {
        step(&in);
    }
    glue_fail_alloc(0);
    fake_hc_plug(w.hc, 1, NULL);
    fake_hc_plug(w.hc, 2, NULL);
    fake_hc_run(w.hc, 1000);
    fake_hc_remove(w.hc);
    if (glue_outstanding() != 0) {
        fprintf(stderr, "fuzz_ops: %zu allocations left\n", glue_outstanding());
        abort();
    }
    if (exercise_attached() != 0) {
        fprintf(stderr, "fuzz_ops: %zu functions never detached\n", exercise_attached());
        abort();
    }
    return 0;
}
