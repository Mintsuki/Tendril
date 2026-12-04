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

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <tendril/hid.h>
#include <tendril/msc.h>
#include <tendril/net.h>
#include <tendril/serial.h>
#include <tendril/tendril.h>
#include <host/exercise.h>
#include <host/fake_hc.h>
#include <host/glue.h>
#include <host/model.h>

static size_t attached;
static uint8_t scratch[512];

static void ignore(void *ctx, int status) {
    (void)ctx;
    (void)status;
}

static void ignore_report(void *ctx, int status, size_t actual) {
    (void)ctx;
    (void)status;
    (void)actual;
}

// HID

static void hid_attach(struct tendril_hid *hid) {
    attached++;
    (void)tendril_hid_set_leds(hid, TENDRIL_HID_LED_NUM_LOCK | TENDRIL_HID_LED_CAPS_LOCK);
    (void)tendril_hid_get_report(hid, 3, 0, scratch, sizeof(scratch), ignore_report, NULL);
}

static void hid_detach(struct tendril_hid *hid) {
    (void)hid;
    attached--;
}

static void hid_key(struct tendril_hid *hid, uint16_t key, bool pressed, uint8_t modifiers) {
    (void)key;
    (void)modifiers;
    if (pressed) {
        (void)tendril_hid_set_leds(hid, TENDRIL_HID_LED_SCROLL_LOCK);
    }
}

static void hid_digitiser(struct tendril_hid *hid, const struct tendril_hid_digitiser_event *ev) {
    (void)hid;
    (void)ev;
}

static const struct tendril_hid_callbacks hid_callbacks = {
    .attach = hid_attach,
    .detach = hid_detach,
    .key = hid_key,
    .digitiser = hid_digitiser
};

// Mass storage

// A read of two blocks, then a write of them, then a flush.
struct disk_io {
    struct tendril_msc_request req;
    struct tendril_msc_lun *lun;
    uint8_t *buf;
    size_t size;
    int step;
};

static void disk_done(struct tendril_msc_request *req) {
    struct disk_io *io = req->context;
    if (req->status == TENDRIL_OK && io->step < 2) {
        io->step++;
        memset(&io->req, 0, sizeof(struct tendril_msc_request));
        io->req.op = io->step == 1 ? TENDRIL_MSC_WRITE : TENDRIL_MSC_FLUSH;
        io->req.count = io->step == 1 ? 2 : 0;
        io->req.buffer = io->buf;
        io->req.done = disk_done;
        io->req.context = io;
        if (tendril_msc_submit(io->lun, &io->req) == TENDRIL_OK) {
            return;
        }
    }
    free(io->buf);
    free(io);
}

static void msc_attach(struct tendril_msc_lun *lun) {
    attached++;
    size_t block = tendril_msc_block_size(lun);
    if (!tendril_msc_present(lun) || block == 0 || block > 4096) {
        return;
    }
    struct disk_io *io = calloc(1, sizeof(struct disk_io));
    if (io == NULL) {
        return;
    }
    io->lun = lun;
    io->size = 2 * block;
    io->buf = calloc(1, io->size);
    io->req.op = TENDRIL_MSC_READ;
    io->req.count = 2;
    io->req.buffer = io->buf;
    io->req.done = disk_done;
    io->req.context = io;
    if (io->buf == NULL || tendril_msc_submit(lun, &io->req) != TENDRIL_OK) {
        free(io->buf);
        free(io);
    }
}

static void msc_detach(struct tendril_msc_lun *lun) {
    (void)lun;
    attached--;
}

static const struct tendril_msc_callbacks msc_callbacks = {
    .attach = msc_attach,
    .detach = msc_detach
};

// Serial ports

static void serial_attach(struct tendril_serial *port) {
    attached++;
    static const struct tendril_serial_config config = {
        57600, 7, TENDRIL_SERIAL_PARITY_EVEN, TENDRIL_SERIAL_STOP_2, true
    };
    static const char text[] = "Tendril";
    (void)tendril_serial_configure(port, &config, ignore, NULL);
    (void)tendril_serial_write(port, text, sizeof(text), ignore, NULL);
    (void)tendril_serial_set_lines(port, false, true, ignore, NULL);
    (void)tendril_serial_set_break(port, true, ignore, NULL);
    (void)tendril_serial_set_break(port, false, ignore, NULL);
    tendril_serial_set_receive(port, false);
    tendril_serial_set_receive(port, true);
}

static void serial_detach(struct tendril_serial *port) {
    (void)port;
    attached--;
}

static void serial_receive(struct tendril_serial *port, const uint8_t *data, size_t len) {
    (void)data;
    if (len > 8) {
        tendril_serial_set_receive(port, false);
        tendril_serial_set_receive(port, true);
    }
}

static const struct tendril_serial_callbacks serial_callbacks = {
    .attach = serial_attach,
    .detach = serial_detach,
    .receive = serial_receive
};

// Network adapters

static void net_attach(struct tendril_net *net) {
    attached++;
    static uint8_t frame[60] = {
        0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 2, 0, 0, 0, 0, 1, 0x08, 0x06
    };
    (void)tendril_net_send(net, frame, sizeof(frame), ignore, NULL);
    (void)tendril_net_send(net, frame, sizeof(frame), ignore, NULL);
}

static void net_detach(struct tendril_net *net) {
    (void)net;
    attached--;
}

static const struct tendril_net_callbacks net_callbacks = {
    .attach = net_attach,
    .detach = net_detach
};

void exercise_register(void) {
    tendril_hid_register(&hid_callbacks, 0);
    tendril_msc_register(&msc_callbacks);
    tendril_serial_register(&serial_callbacks);
    tendril_net_register(&net_callbacks);
}

size_t exercise_attached(void) {
    return attached;
}

bool exercise_device(struct model_device *model) {
    struct tendril_hc *hc = fake_hc_add(1);
    if (hc != NULL) {
        fake_hc_plug(hc, 1, model);
        fake_hc_run(hc, 3000);
        fake_hc_plug(hc, 1, NULL);
        fake_hc_run(hc, 500);
        fake_hc_remove(hc);
    }
    if (glue_outstanding() != 0) {
        fprintf(stderr, "exercise: %zu allocations left\n", glue_outstanding());
        return false;
    }
    if (attached != 0) {
        fprintf(stderr, "exercise: %zu functions never detached\n", attached);
        attached = 0;
        return false;
    }
    return true;
}
