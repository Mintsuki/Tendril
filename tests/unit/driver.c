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

// Drivers: interfaces claimed besides the one probed, drivers registered after
// devices came, drivers without some hooks, refusing, or busy, and devices
// that go while their drivers' hooks run.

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

struct op {
    bool done;
    int status;
};

static struct model_device composite;
static uint8_t composite_desc[18];
static const uint8_t *composite_configs[1];
static struct model_hub hub;
static struct tendril_hc *the_hc;

// Interfaces 0 and 1, a function and its companion, and interface 2.
static const uint8_t composite_config[] = {
    9, TENDRIL_DT_CONFIGURATION, 34, 0, 3, 1, 0, 0xa0, 50,
    9, TENDRIL_DT_INTERFACE, 0, 0, 1, TENDRIL_CLASS_VENDOR, 1, 0, 0,
    7, TENDRIL_DT_ENDPOINT, 0x81, TENDRIL_ENDPOINT_XFER_BULK, 0x00, 0x02, 0,
    9, TENDRIL_DT_INTERFACE, 1, 0, 0, TENDRIL_CLASS_VENDOR, 2, 0, 0
};

static void composite_init(void) {
    static const uint8_t device[] = {
        18, TENDRIL_DT_DEVICE, 0x00, 0x02, 0, 0, 0, 64,
        0x34, 0x12, 0x00, 0x05, 0x00, 0x01, 0, 0, 0, 1
    };
    memcpy(composite_desc, device, sizeof(device));
    memset(&composite, 0, sizeof(struct model_device));
    composite_configs[0] = composite_config;
    composite.speed = TENDRIL_SPEED_HIGH;
    composite.device = composite_desc;
    composite.configs = composite_configs;
    composite.num_configs = 1;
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
    if (!fake_hc_run_until(hc, op_finished, op, 20000)) {
        return NEVER;
    }
    return op->status;
}

// Where a hook of the function driver unplugs the device and polls.
#define UNPLUG_NONE 0
#define UNPLUG_PROBE 1
#define UNPLUG_ADDED 2
#define UNPLUG_RESUME 3
#define UNPLUG_WOKE 4

static int unplug_in;

static void unplug_if(int hook) {
    if (unplug_in == hook) {
        unplug_in = UNPLUG_NONE;
        fake_hc_plug(the_hc, 1, NULL);
        (void)tendril_hc_poll(the_hc);
    }
}

// The function driver: interfaces of subclass 1, claiming the next interface
// too, and refusing to be suspended where asked. The companion claims are
// checked as it probes.
static bool function_on;
static bool function_refuses;
static bool function_claims;
static bool function_companion;
static size_t function_probes;

static bool function_probe(struct tendril_interface *intf) {
    const struct tendril_interface_descriptor *id = tendril_interface_descriptor(intf);
    if (!function_on || id->interface_subclass != 1) {
        return false;
    }
    function_probes++;
    if (function_companion) {
        struct tendril_device *dev = tendril_interface_device(intf);
        struct tendril_interface *companion = tendril_device_find_interface(dev, 1);
        CHECK(companion != NULL && tendril_interface_claim(companion, intf->driver));
        CHECK(tendril_interface_claim(companion, intf->driver));
    }
    unplug_if(UNPLUG_PROBE);
    return function_claims;
}

static size_t function_resumes;

static void function_resume(struct tendril_interface *intf) {
    (void)intf;
    function_resumes++;
    unplug_if(UNPLUG_RESUME);
}

static void function_added(struct tendril_device *dev) {
    (void)dev;
    unplug_if(UNPLUG_ADDED);
}

static void function_woke(struct tendril_device *dev) {
    (void)dev;
    unplug_if(UNPLUG_WOKE);
}

static void function_disconnect(struct tendril_interface *intf) {
    (void)intf;
}

static bool function_suspend(struct tendril_interface *intf) {
    (void)intf;
    return !function_refuses;
}

static struct tendril_driver function = {
    .name = "function",
    .probe = function_probe,
    .disconnect = function_disconnect,
    .device_added = function_added,
    .suspend = function_suspend,
    .device_woke = function_woke
};

// A driver of no probe, for the other drivers' order.
static struct tendril_driver blind = {
    .name = "blind"
};

// The late driver: interfaces of subclass 2 that are left, its hooks those the
// test sets; it may unplug the device and poll from within them.
static bool late_on;
static bool late_unplugs;
static size_t late_probes;
static size_t late_added;

static void unplug_now(void) {
    if (late_unplugs) {
        late_unplugs = false;
        fake_hc_plug(the_hc, 1, NULL);
        (void)tendril_hc_poll(the_hc);
    }
}

static bool late_probe(struct tendril_interface *intf) {
    if (!late_on || tendril_interface_descriptor(intf)->interface_subclass != 2) {
        return false;
    }
    late_probes++;
    unplug_now();
    return true;
}

static void late_device_added(struct tendril_device *dev) {
    (void)dev;
    late_added++;
    unplug_now();
}

static bool late_refuses;

static bool late_suspend(struct tendril_interface *intf) {
    (void)intf;
    return !late_refuses;
}

static void late_resume(struct tendril_interface *intf) {
    (void)intf;
    unplug_now();
}

static void late_woke(struct tendril_device *dev) {
    (void)dev;
    unplug_now();
}

// The reset hook, which the late driver has only where a test gives it.
static bool late_reset(struct tendril_interface *intf) {
    (void)intf;
    unplug_now();
    return !late_refuses;
}

static bool late_busy_flag;

static bool late_busy(struct tendril_interface *intf) {
    (void)intf;
    return late_busy_flag;
}

static struct tendril_driver late = {
    .name = "late",
    .probe = late_probe,
    .busy = late_busy,
    .device_added = late_device_added,
    .suspend = late_suspend,
    .resume = late_resume,
    .device_woke = late_woke
};

static struct tendril_hc *start(void) {
    composite_init();
    struct tendril_hc *hc = fake_hc_add(1);
    the_hc = hc;
    if (hc != NULL) {
        fake_hc_plug(hc, 1, &composite);
        CHECK(fake_hc_settle(hc, 5000));
    }
    CHECK(hc != NULL && tendril_hc_port_device(hc, 1) != NULL);
    return hc;
}

// A function claiming its companion, which another driver then cannot claim,
// nor the function claim outside its probe; declined, the companion is freed.
static void companions(void) {
    tendril_driver_register(&function);
    tendril_driver_register(&blind);
    function_on = true;
    function_claims = true;
    function_companion = true;
    function_probes = 0;
    struct tendril_hc *hc = start();
    struct tendril_device *dev = tendril_hc_port_device(hc, 1);
    if (dev != NULL) {
        struct tendril_interface *zero = tendril_device_find_interface(dev, 0);
        struct tendril_interface *one = tendril_device_find_interface(dev, 1);
        CHECK(function_probes == 1 && one != NULL && one->driver == &function);
        CHECK(one != NULL && one->primary == zero);
        CHECK(one != NULL && !tendril_interface_claim(one, &blind));
        CHECK(one != NULL && !tendril_interface_claim(one, &function));
        // Declined: nothing stays claimed.
        function_claims = false;
        struct op op = { false, 0 };
        CHECK(finish(hc, &op, tendril_device_set_configuration(dev, 1, op_done, &op)) == 0);
        one = tendril_device_find_interface(dev, 1);
        CHECK(one != NULL && one->driver == NULL);
    }
    function_on = false;
    fake_hc_remove(hc);
}

// A driver registered with a device already there, and while a device is
// changing configuration or being enumerated: each is offered the device once.
static void late_registration(void) {
    tendril_driver_register(&function);
    function_on = false;
    late_on = true;
    late_probes = 0;
    late_added = 0;
    struct tendril_hc *hc = start();
    struct tendril_device *dev = tendril_hc_port_device(hc, 1);
    if (dev != NULL) {
        struct op op = { false, 0 };
        CHECK(tendril_device_set_configuration(dev, 1, op_done, &op) == TENDRIL_OK);
        tendril_driver_register(&late);
        CHECK(!tendril_hc_ready(hc));
        CHECK(finish(hc, &op, TENDRIL_OK) == TENDRIL_OK);
        CHECK(fake_hc_settle(hc, 1000) && late_probes >= 1 && late_added == 1);
    }
    late_on = false;
    fake_hc_remove(hc);
}

// Suspend hooks: the first driver suspended, the second refusing, the first
// told to go on; a driver busy setting up; one without a reset hook.
static void hooks(void) {
    tendril_driver_register(&function);
    tendril_driver_register(&late);
    function_on = true;
    function_claims = true;
    function_companion = false;
    late_on = true;
    late_unplugs = false;
    struct tendril_hc *hc = start();
    struct tendril_device *dev = tendril_hc_port_device(hc, 1);
    struct op op = { false, 0 };
    if (dev != NULL) {
        struct tendril_interface *one = tendril_device_find_interface(dev, 1);
        CHECK(one != NULL && one->driver == &late);
        // The first driver suspended, the second refusing: the first is told
        // to go on, where it has the hook.
        late_refuses = true;
        CHECK(tendril_device_suspend(dev, false, op_done, &op) == TENDRIL_ERR_BUSY);
        function.resume = function_resume;
        function_resumes = 0;
        CHECK(tendril_device_suspend(dev, false, op_done, &op) == TENDRIL_ERR_BUSY);
        CHECK(function_resumes == 1);
        function.resume = NULL;
        late_refuses = false;
        late_busy_flag = true;
        CHECK(!tendril_hc_ready(hc));
        late_busy_flag = false;
        CHECK(tendril_hc_ready(hc));
        CHECK(finish(hc, &op, tendril_device_reset(dev, op_done, &op)) == TENDRIL_ERR_NO_DEVICE);
        CHECK(glue_logged("a driver cannot go on with it"));
    }
    function_on = false;
    late_on = false;
    fake_hc_remove(hc);
}

// The device goes from within its driver's hooks: as it is probed, told the
// device was added, resumed, and told of a remote wakeup.
static void gone_in_hooks(void) {
    tendril_driver_register(&late);
    for (size_t i = 0; i < 4; i++) {
        late_on = true;
        late_unplugs = i == 0;
        composite_init();
        struct tendril_hc *hc = fake_hc_add(1);
        the_hc = hc;
        if (hc == NULL) {
            break;
        }
        fake_hc_plug(hc, 1, &composite);
        CHECK(fake_hc_settle(hc, 5000));
        late_unplugs = i == 1;
        if (i == 1) {
            fake_hc_plug(hc, 1, NULL);
            fake_hc_run(hc, 100);
            fake_hc_plug(hc, 1, &composite);
            CHECK(fake_hc_settle(hc, 5000));
        }
        struct tendril_device *dev = tendril_hc_port_device(hc, 1);
        if (dev != NULL && i >= 2) {
            struct op op = { false, 0 };
            CHECK(finish(hc, &op, tendril_device_suspend(dev, i == 3, op_done, &op)) == 0);
            late_unplugs = true;
            if (i == 2) {
                (void)finish(hc, &op, tendril_device_resume(dev, op_done, &op));
            } else {
                CHECK(fake_hc_wake(hc, 1));
                fake_hc_run(hc, 200);
            }
        }
        late_unplugs = false;
        fake_hc_run(hc, 500);
        CHECK(fake_hc_settle(hc, 5000));
        fake_hc_remove(hc);
    }
    late_on = false;
}

// The device goes from within its driver's reset hook: the reset fails with
// TENDRIL_ERR_NO_DEVICE, whatever the hook answers.
static void gone_in_reset(void) {
    tendril_driver_register(&late);
    late.reset = late_reset;
    for (size_t i = 0; i < 2; i++) {
        late_on = true;
        late_unplugs = false;
        struct tendril_hc *hc = start();
        struct tendril_device *dev = tendril_hc_port_device(hc, 1);
        if (dev != NULL) {
            struct op op = { false, 0 };
            late_unplugs = true;
            late_refuses = i == 0;
            int st = tendril_device_reset(dev, op_done, &op);
            CHECK(finish(hc, &op, st) == TENDRIL_ERR_NO_DEVICE && !late_unplugs);
            late_refuses = false;
        }
        fake_hc_remove(hc);
    }
    late.reset = NULL;
    late_on = false;
}

// A device behind a hub given up on: drivers hear of the hub and its port.
static struct tendril_device *failed_hub;
static uint8_t failed_port;

static void note_port_failed(
    struct tendril_hc *hc,
    struct tendril_device *h,
    uint8_t port,
    int status
) {
    (void)hc;
    (void)status;
    failed_hub = h;
    failed_port = port;
}

static struct tendril_driver watcher = {
    .name = "watcher",
    .port_failed = note_port_failed
};

static void port_failures(void) {
    tendril_driver_register(&watcher);
    model_hub_init(&hub, 2, TENDRIL_SPEED_HIGH);
    composite_init();
    composite_desc[1] = 0;
    model_hub_plug(&hub, 2, &composite);
    struct tendril_hc *hc = fake_hc_add(1);
    if (hc == NULL) {
        return;
    }
    fake_hc_plug(hc, 1, &hub.device);
    fake_hc_run(hc, 5000);
    CHECK(failed_hub == tendril_hc_port_device(hc, 1) && failed_hub != NULL && failed_port == 2);
    fake_hc_remove(hc);
}

// Devices that go as a hook of the first driver runs, with interfaces or
// drivers still to come: as its interface is probed, as the driver hears of
// the device, of its resume, and of its wakeup.
static void gone_mid_loops(void) {
    tendril_driver_register(&function);
    tendril_driver_register(&late);
    function_on = true;
    function_claims = true;
    function_companion = false;
    late_on = true;
    late_unplugs = false;
    function.resume = function_resume;
    static const int unplug_hooks[] = { UNPLUG_PROBE, UNPLUG_ADDED, UNPLUG_RESUME, UNPLUG_WOKE };
    for (size_t i = 0; i < sizeof(unplug_hooks) / sizeof(int); i++) {
        int hook = unplug_hooks[i];
        composite_init();
        struct tendril_hc *hc = fake_hc_add(1);
        the_hc = hc;
        if (hc == NULL) {
            CHECK(false);
            break;
        }
        unplug_in = hook <= UNPLUG_ADDED ? hook : UNPLUG_NONE;
        fake_hc_plug(hc, 1, &composite);
        fake_hc_run(hc, 1000);
        struct tendril_device *dev = tendril_hc_port_device(hc, 1);
        CHECK((dev != NULL) == (hook > UNPLUG_ADDED));
        if (dev != NULL) {
            struct op op = { false, 0 };
            bool wake = hook == UNPLUG_WOKE;
            CHECK(finish(hc, &op, tendril_device_suspend(dev, wake, op_done, &op)) == 0);
            unplug_in = hook;
            if (hook == UNPLUG_RESUME) {
                (void)finish(hc, &op, tendril_device_resume(dev, op_done, &op));
            } else {
                CHECK(fake_hc_wake(hc, 1));
                fake_hc_run(hc, 200);
            }
        }
        CHECK(unplug_in == UNPLUG_NONE);
        fake_hc_run(hc, 500);
        CHECK(fake_hc_settle(hc, 5000) && tendril_hc_port_device(hc, 1) == NULL);
        fake_hc_remove(hc);
    }
    function.resume = NULL;
    function_on = false;
    late_on = false;
}

// A driver registered from within another's probe, as that one is offered a
// device already there: offered the device at the next poll.
static bool opener_on;
static size_t follower_probes;

static bool follower_probe(struct tendril_interface *intf) {
    (void)intf;
    follower_probes++;
    return false;
}

static struct tendril_driver follower = {
    .name = "follower",
    .probe = follower_probe
};

static bool opener_probe(struct tendril_interface *intf) {
    (void)intf;
    if (opener_on) {
        opener_on = false;
        tendril_driver_register(&follower);
    }
    return false;
}

static struct tendril_driver opener = {
    .name = "opener",
    .probe = opener_probe
};

// Registered as a device is being enumerated, the drivers are offered it once
// it is; registered as it sleeps, or as it is being suspended, once it is
// awake, and they are not told of its wakeup or its removal before then.
static struct tendril_driver early = {
    .name = "early"
};
static struct tendril_driver sleeper = {
    .name = "sleeper"
};
static struct tendril_driver dozer = {
    .name = "dozer"
};

static bool has_device(void *ctx) {
    (void)ctx;
    return tendril_hc_port_device(the_hc, 1) != NULL;
}

static void registered_meanwhile(void) {
    struct tendril_hc *hc = start();
    if (hc == NULL) {
        return;
    }
    opener_on = true;
    follower_probes = 0;
    tendril_driver_register(&opener);
    fake_hc_run(hc, 100);
    CHECK(!opener_on && follower_probes != 0);
    fake_hc_plug(hc, 1, NULL);
    fake_hc_run(hc, 100);
    fake_hc_plug(hc, 1, &composite);
    CHECK(fake_hc_run_until(hc, has_device, NULL, 2000));
    tendril_driver_register(&early);
    CHECK(fake_hc_settle(hc, 5000));
    struct tendril_device *dev = tendril_hc_port_device(hc, 1);
    CHECK(dev != NULL && dev->drivers_offered == tendril_driver_count());
    if (dev != NULL) {
        struct op op = { false, 0 };
        CHECK(finish(hc, &op, tendril_device_suspend(dev, true, op_done, &op)) == 0);
        tendril_driver_register(&sleeper);
        fake_hc_run(hc, 100);
        CHECK(dev->drivers_offered != tendril_driver_count() && tendril_hc_ready(hc));
        CHECK(fake_hc_wake(hc, 1));
        fake_hc_run(hc, 200);
        CHECK(dev->drivers_offered == tendril_driver_count());
        CHECK(tendril_device_suspend(dev, false, op_done, &op) == TENDRIL_OK);
        tendril_driver_register(&dozer);
        CHECK(finish(hc, &op, TENDRIL_OK) == TENDRIL_OK);
        CHECK(dev->drivers_offered != tendril_driver_count());
    }
    fake_hc_remove(hc);
}

// A driver registered while a device changes configuration, which declines the
// interfaces, is offered each of them once.
static size_t decliner_probes;

static bool decliner_probe(struct tendril_interface *intf) {
    (void)intf;
    decliner_probes++;
    return false;
}

static struct tendril_driver decliner = {
    .name = "decliner",
    .probe = decliner_probe
};

static void declined_once(void) {
    struct tendril_hc *hc = start();
    struct tendril_device *dev = tendril_hc_port_device(hc, 1);
    if (dev != NULL) {
        struct op op = { false, 0 };
        decliner_probes = 0;
        CHECK(tendril_device_set_configuration(dev, 1, op_done, &op) == TENDRIL_OK);
        tendril_driver_register(&decliner);
        CHECK(finish(hc, &op, TENDRIL_OK) == TENDRIL_OK);
        CHECK(fake_hc_settle(hc, 1000) && decliner_probes == dev->num_interfaces);
    }
    fake_hc_remove(hc);
}

static const struct check_case cases[] = {
    { "companions", companions },
    { "late_registration", late_registration },
    { "hooks", hooks },
    { "gone_in_hooks", gone_in_hooks },
    { "gone_in_reset", gone_in_reset },
    { "gone_mid_loops", gone_mid_loops },
    { "registered_meanwhile", registered_meanwhile },
    { "port_failures", port_failures },
    { "declined_once", declined_once }
};

int main(int argc, char **argv) {
    return check_main(argc, argv, cases, sizeof(cases) / sizeof(struct check_case));
}
