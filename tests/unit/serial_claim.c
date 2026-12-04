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

// The serial class driver registered after another driver took the interfaces
// it claims besides the one it probes: a CDC ACM function's data interface, a
// CH343's, and a PL2303's second interface.

#include <stdbool.h>
#include <stddef.h>
#include <tendril/serial.h>
#include <tendril/spec.h>
#include <tendril/tendril.h>
#include <host/check.h>
#include <host/fake_hc.h>
#include <host/glue.h>
#include <host/model_serial.h>

static size_t attaches;
static size_t detaches;

static void on_attach(struct tendril_serial *port) {
    (void)port;
    attaches++;
}

static void on_detach(struct tendril_serial *port) {
    (void)port;
    detaches++;
}

static const struct tendril_serial_callbacks callbacks = {
    .attach = on_attach,
    .detach = on_detach
};

// Takes every interface 1 and every CDC data interface.
static bool grab_probe(struct tendril_interface *intf) {
    const struct tendril_interface_descriptor *id = tendril_interface_descriptor(intf);
    return id->interface_number == 1 || id->interface_class == TENDRIL_CLASS_CDC_DATA;
}

static struct tendril_driver grabber = {
    .name = "grabber",
    .probe = grab_probe
};

static struct model_serial acm;
static struct model_serial ch343;
static struct model_serial pl2303;

static void taken(void) {
    model_serial_init(&acm, MODEL_SERIAL_ACM, 0, TENDRIL_SPEED_FULL);
    model_serial_init(&ch343, MODEL_SERIAL_CH343, 0, TENDRIL_SPEED_FULL);
    model_serial_init(&pl2303, MODEL_SERIAL_PL2303_HX, MODEL_SERIAL_SPLIT, TENDRIL_SPEED_FULL);
    tendril_driver_register(&grabber);
    struct tendril_hc *hc = fake_hc_add(3);
    fake_hc_plug(hc, 1, &acm.device);
    fake_hc_plug(hc, 2, &ch343.device);
    fake_hc_plug(hc, 3, &pl2303.device);
    CHECK(fake_hc_settle(hc, 20000));
    tendril_serial_register(&callbacks);
    CHECK(fake_hc_settle(hc, 20000));
    // The CDC function is declined; the others are left without data
    // endpoints.
    CHECK(attaches == 0);
    CHECK(glue_logged("no data endpoints"));
    CHECK(acm.log_count == 0 && ch343.log_count == 0 && pl2303.log_count == 0);
    fake_hc_remove(hc);
    CHECK(detaches == 0);
}

static const struct check_case cases[] = {
    { "taken", taken }
};

int main(int argc, char **argv) {
    return check_main(argc, argv, cases, sizeof(cases) / sizeof(struct check_case));
}
