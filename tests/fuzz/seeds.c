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

// Writes seed inputs for the fuzzers. Each device seed is recorded from a
// model run as the device fuzzer runs the stream, so its answers come in the
// order the core asks for them.

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <tendril/serial.h>
#include <tendril/spec.h>
#include <tendril/tendril.h>
#include <host/comm_script.h>
#include <host/exercise.h>
#include <host/glue.h>
#include <host/hid_inputs.h>
#include <host/model.h>
#include <host/model_hid.h>
#include <host/model_loop.h>
#include <host/model_msc.h>
#include <host/model_net.h>
#include <host/model_serial.h>
#include <host/model_stream.h>
#include <host/tree.h>

#define ROOM 65536

static uint8_t tape_data[ROOM];
static uint8_t replay_data[ROOM];
static uint8_t seed[ROOM];
static struct model_stream stream;

static bool write_file(const char *dir, const char *name, const uint8_t *data, size_t size) {
    char path[1024];
    snprintf(path, sizeof(path), "%s/%s", dir, name);
    FILE *f = fopen(path, "wb");
    if (f == NULL) {
        fprintf(stderr, "seeds: cannot open %s\n", path);
        return false;
    }
    bool ok = fwrite(data, 1, size, f) == size;
    ok &= fclose(f) == 0;
    if (!ok) {
        fprintf(stderr, "seeds: cannot write %s\n", path);
    }
    return ok;
}

// Records `model`, writes the seed, and replays it through the stream, which
// must give the same answers.
static bool record(const char *dir, const char *name, struct model_device *model) {
    struct model_tape tape = { tape_data, sizeof(tape_data), 0, false, false, 0 };
    glue_reset();
    exercise_register();
    model->tape = &tape;
    bool ok = exercise_device(model);
    model->tape = NULL;
    if (!ok) {
        fprintf(stderr, "seeds: %s does not run cleanly\n", name);
        return false;
    }
    size_t head = model_stream_head(seed, ROOM, model->speed, model->device, model->configs[0]);
    if (tape.full || head == 0 || head + tape.size > ROOM) {
        fprintf(stderr, "seeds: %s does not fit\n", name);
        return false;
    }
    memcpy(seed + head, tape.data, tape.size);
    if (!write_file(dir, name, seed, head + tape.size)) {
        return false;
    }
    struct model_tape replay = { replay_data, sizeof(replay_data), 0, false, false, 0 };
    glue_reset();
    model_stream_init(&stream, seed, head + tape.size);
    stream.device.tape = &replay;
    if (!exercise_device(&stream.device)) {
        fprintf(stderr, "seeds: %s does not replay cleanly\n", name);
        return false;
    }
    size_t same = 0;
    while (same < tape.size && same < replay.size && tape.data[same] == replay.data[same]) {
        same++;
    }
    if (same != tape.size || replay.size != tape.size) {
        fprintf(
            stderr, "seeds: %s replays the same for %zu of %zu bytes\n",
            name, same, tape.size
        );
    }
    return true;
}

static bool hid_seeds(const char *dir) {
    static struct model_hid hid;
    bool ok = true;
    model_hid_init(
        &hid, model_hid_keyboard_desc, model_hid_keyboard_desc_size, 1, TENDRIL_SPEED_FULL
    );
    static const uint8_t keys[][8] = { { 0, 0, 4, 5 }, { 2, 0, 4 }, { 0 } };
    for (size_t i = 0; i < sizeof(keys) / sizeof(keys[0]); i++) {
        model_hid_report(&hid, keys[i], sizeof(keys[0]));
    }
    ok &= record(dir, "hid-keyboard", &hid.device);
    model_hid_init(&hid, model_hid_mouse_desc, model_hid_mouse_desc_size, 2, TENDRIL_SPEED_LOW);
    static const uint8_t moves[][4] = { { 1, 5, 0xfb, 1 }, { 0, 0x80, 0x7f, 0xff } };
    for (size_t i = 0; i < sizeof(moves) / sizeof(moves[0]); i++) {
        model_hid_report(&hid, moves[i], sizeof(moves[0]));
    }
    ok &= record(dir, "hid-mouse", &hid.device);
    // Five contacts to a report, eight in all, then all lifted.
    static uint8_t desc[1024];
    size_t size = model_hid_touch_desc(desc, sizeof(desc), 5, 10);
    model_hid_init(&hid, desc, size, 0, TENDRIL_SPEED_FULL);
    uint8_t report[32];
    for (size_t frame = 0; frame < 2; frame++) {
        memset(report, 0, sizeof(report));
        report[0] = 1;
        for (size_t i = 0; i < 5; i++) {
            report[1 + 6 * i] = frame == 0 ? 1 : 0;
            report[2 + 6 * i] = (uint8_t)(10 + i);
            report[3 + 6 * i] = (uint8_t)(i * 40);
            report[5 + 6 * i] = (uint8_t)(i * 30);
        }
        report[31] = frame == 0 ? 8 : 5;
        model_hid_report(&hid, report, sizeof(report));
        report[31] = 0;
        model_hid_report(&hid, report, sizeof(report));
    }
    ok &= record(dir, "hid-touch", &hid.device);
    return ok;
}

static int unanswered(
    struct model_device *model,
    const struct model_setup *setup,
    uint8_t *data,
    size_t length,
    size_t *actual
) {
    (void)model;
    (void)setup;
    (void)data;
    (void)length;
    (void)actual;
    return TENDRIL_ERR_IO;
}

// A hub with a device on its port 2, which answers nothing, as no device does
// behind the stream that replays the hub alone.
static bool hub_seed(const char *dir) {
    static struct model_hub hub;
    static struct model_loop absent;
    model_hub_init(&hub, 4, TENDRIL_SPEED_HIGH);
    model_loop_init(&absent, TENDRIL_SPEED_FULL);
    absent.device.intercept = unanswered;
    model_hub_plug(&hub, 2, &absent.device);
    return record(dir, "hub", &hub.device);
}

// A disk on each transport, adapters of each kind of serial chip with data and
// line states to give, and network adapters of each protocol with the link up
// and frames to give.
static bool class_seeds(const char *dir) {
    static struct model_msc msc;
    static struct model_serial serial;
    static struct model_net net;
    bool ok = true;
    static const struct {
        const char *name;
        int wire;
        int speed;
    } disks[] = {
        { "msc-bbb", MODEL_MSC_BBB, TENDRIL_SPEED_HIGH },
        { "msc-cbi", MODEL_MSC_CBI, TENDRIL_SPEED_FULL },
        { "msc-uas", MODEL_MSC_UAS, TENDRIL_SPEED_HIGH }
    };
    for (size_t i = 0; i < sizeof(disks) / sizeof(disks[0]); i++) {
        model_msc_init(&msc, disks[i].wire, disks[i].speed);
        ok &= record(dir, disks[i].name, &msc.device);
        model_msc_free(&msc);
    }
    static const struct {
        const char *name;
        int chip;
        int speed;
    } chips[] = {
        { "serial-acm", MODEL_SERIAL_ACM, TENDRIL_SPEED_FULL },
        { "serial-ft232r", MODEL_SERIAL_FT232R, TENDRIL_SPEED_FULL },
        { "serial-ft2232h", MODEL_SERIAL_FT2232H, TENDRIL_SPEED_HIGH },
        { "serial-pl2303hx", MODEL_SERIAL_PL2303_HX, TENDRIL_SPEED_FULL },
        { "serial-pl2303tb", MODEL_SERIAL_PL2303_TB, TENDRIL_SPEED_FULL },
        { "serial-ch340", MODEL_SERIAL_CH340, TENDRIL_SPEED_FULL },
        { "serial-ch343", MODEL_SERIAL_CH343, TENDRIL_SPEED_FULL },
        { "serial-cp2102", MODEL_SERIAL_CP2102, TENDRIL_SPEED_FULL },
        { "serial-cp2105", MODEL_SERIAL_CP2105, TENDRIL_SPEED_FULL },
        { "serial-ft232a", MODEL_SERIAL_FT232A, TENDRIL_SPEED_FULL },
        { "serial-ft2232d", MODEL_SERIAL_FT2232D, TENDRIL_SPEED_FULL },
        { "serial-ft4232h", MODEL_SERIAL_FT4232H, TENDRIL_SPEED_HIGH },
        { "serial-ft232h", MODEL_SERIAL_FT232H, TENDRIL_SPEED_HIGH },
        { "serial-ft230x", MODEL_SERIAL_FT230X, TENDRIL_SPEED_FULL },
        { "serial-ft2233hp", MODEL_SERIAL_FT2233HP, TENDRIL_SPEED_HIGH },
        { "serial-ft4232ha", MODEL_SERIAL_FT4232HA, TENDRIL_SPEED_HIGH },
        { "serial-pl2303", MODEL_SERIAL_PL2303, TENDRIL_SPEED_FULL },
        { "serial-pl2303hxd", MODEL_SERIAL_PL2303_HXD, TENDRIL_SPEED_FULL },
        { "serial-pl2303ta", MODEL_SERIAL_PL2303_TA, TENDRIL_SPEED_FULL },
        { "serial-pl2303hxn", MODEL_SERIAL_PL2303_HXN, TENDRIL_SPEED_FULL },
        { "serial-ch341", MODEL_SERIAL_CH341, TENDRIL_SPEED_FULL },
        { "serial-cp2108", MODEL_SERIAL_CP2108, TENDRIL_SPEED_FULL }
    };
    for (size_t i = 0; i < sizeof(chips) / sizeof(chips[0]); i++) {
        model_serial_init(&serial, chips[i].chip, 0, chips[i].speed);
        model_serial_receive(&serial, 0, "hello, world", 12);
        model_serial_status(&serial, 0, TENDRIL_SERIAL_DCD | TENDRIL_SERIAL_DSR);
        ok &= record(dir, chips[i].name, &serial.device);
    }
    static const struct {
        const char *name;
        int kind;
        uint32_t layout;
    } adapters[] = {
        { "net-ecm", MODEL_NET_ECM, 0 },
        { "net-ncm", MODEL_NET_NCM, 0 },
        { "net-rndis", MODEL_NET_RNDIS, 0 },
        { "net-ecm-crc32", MODEL_NET_ECM, MODEL_NET_CRC32 },
        { "net-ecm-single", MODEL_NET_ECM, MODEL_NET_SINGLE | MODEL_NET_CRC32 },
        { "net-ecm-mdlm", MODEL_NET_ECM, MODEL_NET_MDLM | MODEL_NET_NO_INTERRUPT },
        { "net-ncm-huawei", MODEL_NET_NCM, MODEL_NET_HUAWEI | MODEL_NET_IAD },
        { "net-rndis-alt1", MODEL_NET_RNDIS, MODEL_NET_DATA_ALT1 | MODEL_NET_CALL_MGMT }
    };
    static const uint8_t frame[60] = {
        0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x02, 0, 0, 0, 0, 0x02, 0x08, 0x06
    };
    for (size_t i = 0; i < sizeof(adapters) / sizeof(adapters[0]); i++) {
        model_net_init(&net, adapters[i].kind, adapters[i].layout, TENDRIL_SPEED_HIGH);
        model_net_link(&net, true, 0);
        net.rx_batch = 2;
        model_net_receive(&net, frame, sizeof(frame), 0);
        model_net_receive(&net, frame, sizeof(frame), 0);
        ok &= record(dir, adapters[i].name, &net.device);
    }
    return ok;
}

// Disks of the quirks' devices and of other kinds, for fuzz_device: the
// Shuttle eUSB, a UFI floppy drive, a CD-ROM drive giving a raw sector's
// length, units of a Genesys bridge that sends other signatures in its CSWs,
// and several units.
static bool msc_device_seeds(const char *dir) {
    static struct model_msc msc;
    bool ok = true;
    model_msc_init(&msc, MODEL_MSC_CBI, TENDRIL_SPEED_FULL);
    model_msc_set_ids(&msc, 0x04e6, 0x0001, 0x0100);
    ok &= record(dir, "msc-shuttle", &msc.device);
    model_msc_free(&msc);
    model_msc_init(&msc, MODEL_MSC_CB, TENDRIL_SPEED_FULL);
    model_msc_set_interface(&msc, 0x04, 0x01);
    model_msc_lun(&msc, 0, 0x00, 512, 2880);
    msc.luns[0].removable = true;
    ok &= record(dir, "msc-ufi", &msc.device);
    model_msc_free(&msc);
    model_msc_init(&msc, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    model_msc_lun(&msc, 0, 0x05, 2048, 1000);
    msc.luns[0].removable = true;
    msc.luns[0].reported_block_size = 2352;
    ok &= record(dir, "msc-cdrom", &msc.device);
    model_msc_free(&msc);
    model_msc_init(&msc, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    model_msc_set_ids(&msc, 0x05e3, 0x0760, 0x0100);
    model_msc_fault(&msc, MODEL_MSC_FAULT_CSW_SIGNATURE, MODEL_MSC_ANY)->value = 0x55425355;
    ok &= record(dir, "msc-signature", &msc.device);
    model_msc_free(&msc);
    model_msc_init(&msc, MODEL_MSC_BBB, TENDRIL_SPEED_HIGH);
    model_msc_lun(&msc, 1, 0x00, 4096, 64);
    model_msc_lun(&msc, 2, 0x05, 2048, 16);
    msc.luns[2].removable = true;
    msc.luns[2].present = false;
    ok &= record(dir, "msc-luns", &msc.device);
    model_msc_free(&msc);
    return ok;
}

// An input for fuzz_msc, whose layout it gives: a disk of 64 blocks of 512
// bytes, its medium present, with `quirks` and `faults`, put through `script`,
// and every fourth answer changed where `changes`.
static bool msc_fuzz_seed(
    const char *dir,
    const char *name,
    uint8_t device,
    uint32_t quirks,
    const uint8_t *faults,
    size_t num_faults,
    const uint8_t *script,
    size_t script_size,
    uint8_t reactions,
    bool changes
) {
    // From the interface override to the unit's flags.
    static const uint8_t middle[] = {
        0, 0, 0, 0, 0, 0, 0x05, 0x80, 36, 18, 0, 0, 0, 0, 0
    };
    uint8_t in[512];
    size_t n = 0;
    in[n++] = device;
    in[n++] = (uint8_t)quirks;
    in[n++] = (uint8_t)(quirks >> 8);
    in[n++] = (uint8_t)(quirks >> 16);
    memcpy(in + n, middle, sizeof(middle));
    n += sizeof(middle);
    in[n++] = (uint8_t)num_faults;
    for (size_t i = 0; i < num_faults * 8; i++) {
        in[n++] = faults[i];
    }
    in[n++] = 0;
    in[n++] = reactions;
    in[n++] = (uint8_t)script_size;
    in[n++] = (uint8_t)(script_size >> 8);
    memcpy(in + n, script, script_size);
    n += script_size;
    // Stalled, failed, held, and cut short in turn.
    for (size_t k = 0; changes && k < 64; k++) {
        in[n++] = (uint8_t)(k % 4 == 3 ? 4 + k / 4 % 4 : 0);
    }
    return write_file(dir, name, in, n);
}

// A disk on each transport and speed, with the operations run from the
// callbacks, with its answers changed, with each quirk, and with reads that
// meet a unit becoming ready, one that wants START STOP UNIT, and, over UAS
// with streams, a full task set.
static bool msc_fuzz_seeds(const char *dir) {
    // Requests, a command, a medium check, and the busy hooks.
    static const uint8_t script[] = {
        0, 255, 1, 0, 0, 5, 2, 0, 0, 5, 3, 0, 5, 0, 6, 0x12, 0, 0, 0, 36, 0, 1, 36, 6, 0, 0, 0,
        255, 19, 0, 21, 200
    };
    // Four reads at once.
    static const uint8_t reads[] = {
        0, 255, 1, 0, 0, 5, 1, 0, 0x0e, 5, 1, 0, 0x16, 5, 1, 0, 0x1e, 5, 0, 255
    };
    // Faults of the first READ (10): NOT READY, becoming ready; NOT READY,
    // START STOP UNIT wanted; and, of the second, TASK SET FULL.
    static const uint8_t faults[][8] = {
        { 0, 7, 0, 1, 0x02, 0x01, 0x04, 0 },
        { 0, 7, 0, 1, 0x02, 0x02, 0x04, 0 },
        { 1, 7, 1, 1, 0x00, 0x28, 0x00, 0 }
    };
    static const struct {
        const char *name;
        uint8_t device;
        uint8_t reactions;
        bool changes;
    } disks[] = {
        { "bbb", 0x04, 0, false },
        { "bbb-super", 0x08, 0, false },
        { "cbi", 0x01, 0, false },
        { "cb", 0x02, 0, false },
        { "uas", 0x07, 0, false },
        { "uas-streams", 0x0b, 0, false },
        { "bbb-reacting", 0x04, 0x1f, false },
        { "bbb-changed", 0x04, 0, true }
    };
    bool ok = true;
    for (size_t i = 0; i < sizeof(disks) / sizeof(disks[0]); i++) {
        ok &= msc_fuzz_seed(
            dir, disks[i].name, disks[i].device, 0, NULL, 0, script, sizeof(script),
            disks[i].reactions, disks[i].changes
        );
    }
    for (size_t q = 0; q < 21; q++) {
        char name[16];
        snprintf(name, sizeof(name), "quirk-%zu", q);
        ok &= msc_fuzz_seed(
            dir, name, 0x04, (uint32_t)1 << q, NULL, 0, script, sizeof(script), 0, false
        );
    }
    // As unit 0 of two attaches: transfers fail at once, then the command sent
    // and, with an allocation failing, the device reset it ends in, so that
    // unit 1's probe ends during the call.
    static const uint8_t breaking[] = {
        0, 255, 3, 18, 12, 0x18, 17, 1, 5, 0, 6, 0, 0, 0, 0, 0, 0, 0, 0, 0, 255
    };
    static const uint8_t two_units[] = {
        0x07, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x05, 0x80, 36, 18, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0x01
    };
    uint8_t in[64];
    memcpy(in, two_units, sizeof(two_units));
    in[sizeof(two_units)] = sizeof(breaking);
    in[sizeof(two_units) + 1] = 0;
    memcpy(in + sizeof(two_units) + 2, breaking, sizeof(breaking));
    ok &= write_file(dir, "attach-in-call", in, sizeof(two_units) + 2 + sizeof(breaking));
    static const struct {
        const char *name;
        uint8_t device;
    } faulty[] = {
        { "becoming-ready", 0x04 },
        { "start-wanted", 0x04 },
        { "task-set-full", 0x0b }
    };
    for (size_t i = 0; i < sizeof(faulty) / sizeof(faulty[0]); i++) {
        ok &= msc_fuzz_seed(
            dir, faulty[i].name, faulty[i].device, 0, faults[i], 1, reads, sizeof(reads), 0, false
        );
    }
    return ok;
}

static bool parse_seeds(const char *dir) {
    bool ok = write_file(dir, "keyboard", model_hid_keyboard_desc, model_hid_keyboard_desc_size);
    ok &= write_file(dir, "mouse", model_hid_mouse_desc, model_hid_mouse_desc_size);
    static const struct {
        const char *name;
        size_t fingers;
        uint8_t max_count;
    } touch[] = {
        { "touch-20", 20, 40 },
        { "touch-hybrid", 5, 40 },
        { "touch-serial", 1, 0 }
    };
    static uint8_t desc[2048];
    for (size_t i = 0; i < sizeof(touch) / sizeof(touch[0]); i++) {
        size_t size = model_hid_touch_desc(
            desc, sizeof(desc), touch[i].fingers, touch[i].max_count
        );
        ok &= write_file(dir, touch[i].name, desc, size);
    }
    return ok;
}

// fuzz_hid's seeds, which host/hid_inputs.c makes.
static bool hid_inputs_seeds(const char *dir) {
    bool ok = true;
    for (size_t i = 0; ; i++) {
        const char *name = NULL;
        size_t size = hid_inputs_seed(i, seed, ROOM, &name);
        if (size == 0) {
            break;
        }
        ok &= write_file(dir, name, seed, size);
    }
    return ok;
}

// Operations for fuzz_ops: pairs of an operation and its argument.
static bool ops_seeds(const char *dir) {
    // The hub on root port 1, a keyboard behind it suspended and woken, then
    // unplugged.
    static const uint8_t hub[] = {
        0, 0x04, 4, 250, 2, 0x00, 4, 250, 5, 0x81, 4, 100, 7, 0x00, 4, 100,
        3, 0x00, 4, 100, 1, 0x00
    };
    // The loopback device reset, reconfigured, put in another alternate
    // setting, through a system sleep, and failed with its controller.
    static const uint8_t loop[] = {
        0, 0x02, 4, 250, 8, 0x00, 4, 100, 9, 0x40, 4, 100, 14, 0x80, 4, 50,
        13, 0x01, 4, 100, 12, 0x5a, 4, 250
    };
    // An over-current on the hub port of a mouse.
    static const uint8_t over_current[] = {
        0, 0x13, 4, 250, 2, 0x11, 4, 250, 10, 0x81, 4, 250, 10, 0x01, 4, 250
    };
    bool ok = write_file(dir, "hub", hub, sizeof(hub));
    ok &= write_file(dir, "loop", loop, sizeof(loop));
    ok &= write_file(dir, "over-current", over_current, sizeof(over_current));
    return ok;
}

// Inputs for fuzz_hcd_ohci: the controller as firmware left it, the gadgets'
// packet sizes, what is plugged in at the start, then events.
static bool ohci_seeds(const char *dir) {
    // A full-speed gadget on root port 1: bulk both ways, interrupt, control,
    // and isochronous transfers, a bulk one ending short in its first TD,
    // isochronous ones back to back, and cancels, one part way through a TD.
    static const uint8_t gadget[] = {
        0x00, 0x00, 0x52, 0x01, 0x0f, 0x00, 0x00, 0x00, 0x04, 0x00, 0x34, 0x12, 0x78, 0x56, 0x01,
        0x0f, 0x08, 0x01, 0xc0, 0x00, 0x20, 0x0f, 0x08, 0x01, 0xc0, 0x00, 0x20, 0x00, 0x00, 0x00,
        0x04, 0xbe, 0x06, 0x00, 0x00, 0x2e, 0x00, 0x00, 0x00, 0x00, 0x00, 0x06, 0x01, 0x01, 0x04,
        0x00, 0xf8, 0x00, 0x00, 0x00, 0x06, 0x02, 0x02, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x06,
        0x03, 0x06, 0x46, 0x00, 0x00, 0x01, 0x00, 0x00, 0x06, 0x04, 0x04, 0x83, 0x10, 0x00, 0x08,
        0x00, 0x00, 0x06, 0x05, 0x05, 0x07, 0x10, 0x00, 0x04, 0x03, 0x00, 0x06, 0x06, 0x03, 0x01,
        0x04, 0x00, 0x00, 0x00, 0x00, 0x06, 0x07, 0x00, 0x1e, 0x08, 0x00, 0x00, 0x00, 0x00, 0x04,
        0x1e, 0x08, 0x00, 0x04, 0x8c, 0x06, 0x08, 0x00, 0x05, 0x00, 0x00, 0x00, 0x00, 0x00, 0x06,
        0x09, 0x04, 0x83, 0x10, 0x00, 0x08, 0x00, 0x00, 0x06, 0x0a, 0x04, 0x83, 0x10, 0x00, 0x08,
        0x00, 0x00, 0x04, 0x03, 0x08, 0x09, 0x0d, 0x04, 0x01, 0x06, 0x0b, 0x01, 0x04, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x04, 0x02, 0x08, 0x0b, 0x04, 0x8c
    };
    // The hub on root port 1 with the low-speed gadget behind it, and the
    // loopback device on root port 2; the gadget goes with a transfer queued.
    static const uint8_t hub[] = {
        0x00, 0x00, 0x52, 0x01, 0x0f, 0x00, 0x00, 0x00, 0x04, 0x00, 0x34, 0x12, 0x78, 0x56, 0x01,
        0x0f, 0x08, 0x01, 0xc0, 0x00, 0x20, 0x0f, 0x08, 0x01, 0xc0, 0x00, 0x20, 0x03, 0x01, 0x00,
        0x04, 0xfd, 0x00, 0x06, 0x04, 0xdd, 0x06, 0x00, 0x06, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01,
        0x06, 0x01, 0x06, 0x0e, 0x00, 0x00, 0x84, 0x00, 0x02, 0x06, 0x02, 0x02, 0x01, 0x00, 0x00,
        0x00, 0x00, 0x01, 0x04, 0x64, 0x03, 0x00, 0x04, 0x9f
    };
    // SMM gives the controller up, interrupts route completions, and the
    // system sleeps twice, losing power once.
    static const uint8_t sleep[] = {
        0x01, 0x06, 0x52, 0x01, 0x0f, 0x00, 0x00, 0x00, 0x04, 0x00, 0x34, 0x12, 0x78, 0x56, 0x01,
        0x0f, 0x08, 0x01, 0xc0, 0x00, 0x20, 0x0f, 0x08, 0x01, 0xc0, 0x00, 0x20, 0x02, 0x00, 0x00,
        0x04, 0xbe, 0x06, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x04, 0x32, 0x0e, 0x01,
        0x04, 0x9f, 0x0e, 0x00, 0x04, 0xdd, 0x09, 0x03, 0x01, 0x00, 0x04, 0x64, 0x09, 0x04, 0x00,
        0x00, 0x04, 0x9f
    };
    // Transactions that fail, halts and their clears, and a reset of the
    // device.
    static const uint8_t faults[] = {
        0x00, 0x00, 0x52, 0x01, 0x0f, 0x00, 0x00, 0x00, 0x04, 0x00, 0x34, 0x12, 0x78, 0x56, 0x01,
        0x0f, 0x08, 0x01, 0xc0, 0x00, 0x20, 0x0f, 0x08, 0x01, 0xc0, 0x00, 0x20, 0x00, 0x00, 0x00,
        0x04, 0xbe, 0x0b, 0x10, 0x04, 0x00, 0x01, 0x06, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x04, 0x32, 0x09, 0x05, 0x00, 0x00, 0x04, 0x32, 0x0b, 0x20, 0x01, 0x00, 0x03, 0x06,
        0x01, 0x01, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x04, 0x32, 0x0b, 0x00, 0x08, 0x01, 0x01,
        0x06, 0x02, 0x06, 0x0e, 0x00, 0x00, 0x01, 0x00, 0x00, 0x04, 0x32, 0x09, 0x07, 0x02, 0x00,
        0x06, 0x03, 0x02, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x04, 0x32, 0x09, 0x02, 0x00, 0x00,
        0x04, 0x9f, 0x06, 0x04, 0x00, 0x04, 0x00, 0x00, 0x00, 0x00, 0x00, 0x04, 0x64
    };
    // Over-currents, a port that disables itself, a host system error, and the
    // controller going away.
    static const uint8_t trouble[] = {
        0x00, 0x00, 0x12, 0x01, 0x0f, 0x00, 0x00, 0x00, 0x04, 0x00, 0x34, 0x12, 0x78, 0x56, 0x01,
        0x0f, 0x08, 0x01, 0xc0, 0x00, 0x20, 0x0f, 0x08, 0x01, 0xc0, 0x00, 0x20, 0x00, 0x00, 0x00,
        0x04, 0xbe, 0x0c, 0x00, 0x01, 0x04, 0x64, 0x0c, 0x00, 0x00, 0x04, 0xdd, 0x0c, 0x01, 0x00,
        0x04, 0xbe, 0x0d, 0x00, 0x00, 0x04, 0xdd, 0x06, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x0d, 0x01, 0x5a, 0x04, 0x64
    };
    // The controller out of the specification: TDs written back wrongly,
    // interrupts raised for nothing and never, a frame number that jumps, and
    // port bits that lie.
    static const uint8_t lawless[] = {
        0x00, 0x00, 0x52, 0x01, 0x0f, 0x00, 0x00, 0x00, 0x04, 0x00, 0x34, 0x12, 0x78, 0x56, 0x01,
        0x0f, 0x08, 0x01, 0xc0, 0x00, 0x20, 0x0f, 0x08, 0x01, 0xc0, 0x00, 0x20, 0x00, 0x00, 0x00,
        0x04, 0xbe, 0x0f, 0x06, 0x00, 0x03, 0x01, 0x40, 0x00, 0x00, 0x00, 0x00, 0x22, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x30, 0x10, 0x00, 0x10, 0x00, 0x00, 0x06, 0x00, 0x00, 0x2e, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x06, 0x01, 0x01, 0x05, 0x00, 0x00, 0x00, 0x00, 0x00, 0x04, 0x64, 0x0f,
        0x00, 0x7f, 0x01, 0x04, 0x32, 0x0f, 0x05, 0xf0, 0xff, 0x04, 0x64, 0x0f, 0x01, 0x02, 0x00,
        0x06, 0x02, 0x02, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x04, 0x64, 0x0f, 0x02, 0x03, 0x00,
        0x04, 0x9f
    };
    // Isochronous packets of up to 1023 bytes, more than an ITD's two pages
    // hold, from a buffer that starts 16 bytes before the end of a page.
    static const uint8_t iso_big[] = {
        0x00, 0x00, 0x52, 0x01, 0x0f, 0x00, 0x00, 0x00, 0x04, 0x00, 0x34, 0x12, 0x78, 0x56, 0x01,
        0x0f, 0x08, 0x01, 0xff, 0x03, 0x20, 0x0f, 0x08, 0x01, 0xc0, 0x00, 0x20, 0x00, 0x00, 0x00,
        0x04, 0xbe, 0x06, 0x00, 0x04, 0x7f, 0x10, 0xff, 0x07, 0x80, 0x00, 0x06, 0x01, 0x05, 0x7f,
        0x10, 0xff, 0x07, 0x80, 0x00, 0x04, 0x64
    };
    // The controller stopping without a word, UnrecoverableError dropped, as
    // transfers on the gadget are cancelled: the frame number standing still
    // gives it away.
    static const uint8_t stop[] = {
        0x00, 0x00, 0x52, 0x01, 0x0f, 0x00, 0x00, 0x00, 0x04, 0x00, 0x34, 0x12, 0x78, 0x56, 0x01,
        0x0f, 0x08, 0x01, 0xc0, 0x00, 0x20, 0x0f, 0x08, 0x01, 0xc0, 0x00, 0x20, 0x00, 0x00, 0x00,
        0x04, 0xbe, 0x06, 0x00, 0x00, 0x2e, 0x00, 0x00, 0x00, 0x00, 0x00, 0x06, 0x01, 0x01, 0x04,
        0x00, 0xf8, 0x00, 0x00, 0x00, 0x06, 0x02, 0x02, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0f,
        0x01, 0x10, 0x00, 0x0d, 0x00, 0x00, 0x08, 0x00, 0x08, 0x01, 0x08, 0x02, 0x04, 0x64, 0x04,
        0xbe
    };
    bool ok = write_file(dir, "gadget", gadget, sizeof(gadget));
    ok &= write_file(dir, "hub", hub, sizeof(hub));
    ok &= write_file(dir, "sleep", sleep, sizeof(sleep));
    ok &= write_file(dir, "faults", faults, sizeof(faults));
    ok &= write_file(dir, "trouble", trouble, sizeof(trouble));
    ok &= write_file(dir, "lawless", lawless, sizeof(lawless));
    ok &= write_file(dir, "iso-big", iso_big, sizeof(iso_big));
    ok &= write_file(dir, "stop", stop, sizeof(stop));
    return ok;
}

// An input for fuzz_hcd_uhci: its head, for a controller of `ports` ports, the
// count of its operations of six bytes each, then a device for the stream, if
// any.
static bool uhci_seed(
    const char *dir,
    const char *name,
    size_t ports,
    const uint8_t *ops,
    size_t size,
    const uint8_t *device,
    size_t device_size
) {
    // On PCI, interrupts taken, LEGSUP routing them, and the default SOFMOD,
    // IDs of an Intel 82371AB PIIX4.
    static const uint8_t head[] = {
        0x03, 0x00, 0x00, 0x20, 0x40, 0x00, 0x00, 0x86, 0x80, 0x12, 0x71, 0x01, 0x00, 0x00
    };
    size_t n = sizeof(head);
    memcpy(seed, head, n);
    seed[1] = (uint8_t)(ports - 1);
    seed[n++] = (uint8_t)(size / 6);
    memcpy(seed + n, ops, size);
    n += size;
    if (device_size != 0) {
        memcpy(seed + n, device, device_size);
        n += device_size;
    }
    return write_file(dir, name, seed, n);
}

// Operations for fuzz_hcd_uhci (see its step()).
static bool uhci_seeds(const char *dir) {
    // The loopback device: bulk and interrupt transfers, control requests to
    // it, one cancelled, then unplugged.
    static const uint8_t loop[] = {
        1, 0, 0, 0, 0, 0, 0, 255, 1, 0, 0, 0, 0, 255, 0, 0, 0, 0, 8, 0, 4, 1, 0, 0,
        0, 100, 0, 0, 0, 0, 3, 0, 0, 2, 64, 0, 3, 1, 0, 1, 128, 8, 0, 50, 0, 0, 0, 0,
        3, 2, 0, 3, 8, 128, 3, 3, 48, 0, 64, 0, 3, 4, 64, 0, 64, 0, 0, 100, 0, 0, 0, 0,
        3, 5, 0, 1, 64, 16, 4, 5, 0, 0, 0, 0, 0, 50, 0, 0, 0, 0, 2, 0, 0, 0, 0, 0,
        0, 200, 0, 0, 0, 0
    };
    // A hub with both loopback devices behind it, one suspended and woken, an
    // over-current, and the low-speed one unplugged.
    static const uint8_t hub[] = {
        1, 4, 0, 0, 0, 0, 0, 255, 2, 0, 0, 0, 1, 1, 128, 0, 0, 0, 1, 0, 129, 0, 0, 0,
        0, 255, 3, 0, 0, 0, 3, 0, 17, 0, 18, 0, 8, 1, 0, 1, 0, 0, 0, 100, 0, 0, 0, 0,
        11, 1, 0, 0, 0, 0, 0, 200, 0, 0, 0, 0, 11, 128, 1, 0, 0, 0, 0, 200, 0, 0, 0, 0,
        11, 128, 0, 0, 0, 0, 0, 255, 1, 0, 0, 0, 2, 0, 128, 0, 0, 0, 0, 200, 0, 0, 0, 0
    };
    // Isochronous transfers in and out, as soon as possible and at a frame
    // given, one cancelled, then in the alternate setting with the largest
    // packets.
    static const uint8_t iso[] = {
        1, 2, 1, 0, 0, 0, 0, 255, 2, 0, 0, 0, 3, 0, 128, 51, 0, 3, 3, 1, 128, 52, 0, 3,
        0, 20, 0, 0, 0, 0, 3, 2, 5, 36, 0, 2, 4, 2, 0, 0, 0, 0, 0, 100, 0, 0, 0, 0,
        8, 0, 4, 1, 0, 0, 0, 100, 0, 0, 0, 0, 3, 3, 128, 17, 255, 7, 0, 100, 0, 0, 0, 0,
        2, 0, 1, 0, 0, 0, 0, 100, 0, 0, 0, 0
    };
    // The controller writing back an ActLen and status bits of its own,
    // passing TDs over, completing them without a transaction, and leaving a
    // queue's element pointer behind, then raising status bits, and failing.
    static const uint8_t faults[] = {
        1, 0, 0, 0, 0, 0, 0, 255, 2, 0, 0, 0, 8, 0, 4, 1, 0, 0, 0, 100, 0, 0, 0, 0,
        5, 6, 128, 33, 8, 32, 3, 0, 0, 2, 64, 0, 3, 1, 0, 1, 64, 0, 0, 50, 0, 0, 0, 0,
        5, 7, 128, 33, 8, 96, 3, 0, 0, 2, 64, 0, 3, 1, 0, 1, 64, 0, 0, 50, 0, 0, 0, 0,
        8, 0, 5, 1, 0, 0, 5, 8, 128, 33, 16, 0, 5, 9, 128, 66, 8, 5, 5, 10, 128, 33, 8, 0,
        3, 0, 0, 2, 128, 0, 3, 1, 0, 1, 128, 0, 0, 200, 0, 0, 0, 0, 6, 0, 7, 0, 0, 0,
        6, 5, 0, 0, 0, 0, 0, 100, 0, 0, 0, 0, 6, 1, 1, 0, 0, 0, 0, 255, 3, 0, 0, 0
    };
    // The loopback device suspended and woken through system sleep, then the
    // controller losing power in it.
    static const uint8_t sleep[] = {
        1, 0, 0, 0, 0, 0, 0, 255, 2, 0, 0, 0, 8, 0, 0, 1, 0, 0, 0, 100, 0, 0, 0, 0,
        9, 1, 2, 0, 0, 0, 0, 255, 0, 0, 0, 0, 9, 0, 1, 0, 0, 0, 0, 255, 3, 0, 0, 0,
        7, 0, 1, 0, 0, 0, 0, 100, 0, 0, 0, 0
    };
    // Buffers mapped a page at a time: bulk and isochronous transfers across a
    // page boundary, their packets across it or not, a setting changed with a
    // transfer still being cancelled, and an isochronous transfer on an
    // endpoint that carries nothing, both of which the core turns down.
    static const uint8_t edges[] = {
        1, 0, 0, 0, 0, 0, 1, 2, 1, 0, 0, 0, 0, 255, 2, 0, 0, 0, 0, 255, 2, 0, 0, 0,
        8, 0, 4, 1, 0, 0, 10, 0, 192, 0, 0, 0, 3, 200, 0, 2, 208, 15, 3, 65, 0, 1, 208, 15,
        0, 49, 0, 0, 0, 0, 3, 202, 129, 116, 0, 14, 0, 49, 0, 0, 0, 0, 3, 3, 0, 1, 64, 8,
        0, 9, 0, 0, 0, 0, 4, 3, 0, 0, 0, 0, 8, 0, 4, 0, 0, 0, 8, 1, 4, 2, 0, 0,
        3, 4, 129, 1, 0, 0, 0, 99, 0, 0, 0, 0, 2, 0, 0, 0, 0, 0, 2, 0, 1, 0, 0, 0,
        0, 99, 0, 0, 0, 0
    };
    // The low-speed loopback device's endpoint 0 asked for data it never
    // gives, its TDs filling the TD pool but for none or one, as a transfer is
    // queued, a request with no data stage is, or setting 1 opened, with the
    // pool's next chunk not to be had.
    static const uint8_t pool[] = {
        1, 1, 0, 0, 0, 0, 0, 255, 2, 0, 0, 0, 8, 0, 4, 1, 0, 0, 0, 99, 0, 0, 0, 0,
        3, 0, 80, 0, 200, 1, 0, 9, 0, 0, 0, 0, 10, 1, 0, 0, 0, 0, 3, 1, 0, 1, 8, 8,
        4, 0, 0, 0, 0, 0, 0, 9, 0, 0, 0, 0, 3, 3, 80, 0, 192, 1, 0, 9, 0, 0, 0, 0,
        10, 1, 0, 0, 0, 0, 3, 2, 48, 0, 0, 0, 4, 3, 0, 0, 0, 0, 0, 9, 0, 0, 0, 0,
        8, 0, 4, 0, 0, 0, 0, 9, 0, 0, 0, 0, 3, 4, 80, 0, 224, 1, 0, 9, 0, 0, 0, 0,
        10, 4, 0, 0, 0, 0, 8, 0, 4, 1, 0, 0, 4, 4, 0, 0, 0, 0, 0, 99, 0, 0, 0, 0
    };
    // Both loopback devices in setting 1, then on a third port a device of the
    // stream's with 15 interrupt endpoints, plugged in as allocations fail:
    // past 32 queue heads, their pool cannot grow as its endpoints open.
    static const uint8_t queues[] = {
        1, 0, 0, 0, 0, 0, 1, 1, 1, 0, 0, 0, 0, 255, 3, 0, 0, 0, 8, 0, 4, 1, 0, 0,
        8, 1, 4, 1, 0, 0, 0, 99, 0, 0, 0, 0, 10, 20, 0, 0, 0, 0, 1, 3, 2, 0, 0, 0,
        0, 255, 3, 0, 0, 0
    };
    // A device of the stream's, made from the loopback device's descriptors,
    // asked for a vendor request and data, with a few answers on its tape.
    static const uint8_t device_ops[] = {
        1, 3, 0, 0, 0, 0, 0, 255, 3, 0, 0, 0, 3, 0, 96, 0, 16, 128, 3, 1, 0, 1, 64, 16,
        0, 255, 0, 0, 0, 0
    };
    // The controller stopping without a word, its frame number standing still:
    // with an isochronous transfer of the gadget's under way, with a cancel of
    // a bulk transfer of the loopback device's waiting for frames, and in
    // system sleep.
    static const uint8_t stop[] = {
        1, 2, 1, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 255, 3, 0, 0, 0, 0, 255, 1, 0, 0, 0,
        3, 0, 129, 51, 0, 3, 0, 3, 0, 0, 0, 0, 6, 6, 106, 0, 0, 0, 0, 255, 3, 0, 0, 0,
        0, 255, 1, 0, 0, 0, 8, 0, 4, 1, 0, 0, 0, 50, 0, 0, 0, 0, 3, 1, 0, 1, 64, 0,
        0, 5, 0, 0, 0, 0, 6, 6, 106, 0, 0, 0, 4, 1, 0, 0, 0, 0, 0, 255, 3, 0, 0, 0,
        0, 255, 1, 0, 0, 0, 9, 0, 0, 106, 0, 0, 0, 255, 3, 0, 0, 0
    };
    static struct model_loop loop_model;
    static uint8_t device[1024];
    model_loop_init(&loop_model, TENDRIL_SPEED_FULL);
    size_t size = model_stream_head(
        device, sizeof(device), TENDRIL_SPEED_FULL, loop_model.device_desc, loop_model.config1
    );
    static const uint8_t tape[] = {
        MODEL_TAPE_DATA, 4, 1, 2, 3, 4, MODEL_TAPE_STALL, MODEL_TAPE_PENDING | MODEL_TAPE_LONG,
        20, MODEL_TAPE_DATA, 8, 1, 2, 3, 4, 5, 6, 7, 8, MODEL_TAPE_IO
    };
    memcpy(device + size, tape, sizeof(tape));
    size += sizeof(tape);
    bool ok = uhci_seed(dir, "loop", 2, loop, sizeof(loop), NULL, 0);
    ok &= uhci_seed(dir, "hub", 2, hub, sizeof(hub), NULL, 0);
    ok &= uhci_seed(dir, "iso", 2, iso, sizeof(iso), NULL, 0);
    ok &= uhci_seed(dir, "faults", 2, faults, sizeof(faults), NULL, 0);
    ok &= uhci_seed(dir, "sleep", 2, sleep, sizeof(sleep), NULL, 0);
    ok &= uhci_seed(dir, "edges", 2, edges, sizeof(edges), NULL, 0);
    ok &= uhci_seed(dir, "pool", 2, pool, sizeof(pool), NULL, 0);
    ok &= uhci_seed(dir, "stop", 2, stop, sizeof(stop), NULL, 0);
    ok &= uhci_seed(dir, "stream", 2, device_ops, sizeof(device_ops), device, size);
    static const uint8_t queues_device[] = {
        18, TENDRIL_DT_DEVICE, 0x00, 0x02, 0, 0, 0, 64, 0x34, 0x12, 0x00, 0x04, 0x00, 0x01, 0,
        0, 0, 1
    };
    static uint8_t queues_config[9 + 9 + 15 * 7] = {
        9, TENDRIL_DT_CONFIGURATION, 9 + 9 + 15 * 7, 0, 1, 1, 0, 0x80, 50,
        9, TENDRIL_DT_INTERFACE, 0, 0, 15, TENDRIL_CLASS_VENDOR, 0, 0, 0
    };
    for (size_t e = 0; e < 15; e++) {
        uint8_t *d = queues_config + 18 + 7 * e;
        d[0] = 7;
        d[1] = TENDRIL_DT_ENDPOINT;
        d[2] = (uint8_t)(0x81 + e);
        d[3] = TENDRIL_ENDPOINT_XFER_INT;
        d[4] = 8;
        d[6] = 10;
    }
    size = model_stream_head(
        device, sizeof(device), TENDRIL_SPEED_FULL, queues_device, queues_config
    );
    // Answers to the requests left to the device, its tape.
    memset(device + size, MODEL_TAPE_DATA, 8);
    size += 8;
    ok &= uhci_seed(dir, "queues", 3, queues, sizeof(queues), device, size);
    return ok;
}

// Inputs for fuzz_hcd_ehci: a head that sets the controller up, then
// operations.
static bool ehci_seeds(const char *dir) {
    // A high-speed device on a root port, its every endpoint used.
    static const uint8_t ehci_hs_transfers[] = {
        0x05, 0x12, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01,
        0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x30, 0xff, 0x30,
        0xff, 0x00, 0x67, 0x04, 0x00, 0x00, 0x01, 0x00, 0x10, 0x00, 0x00, 0x00, 0x13, 0x04,
        0x01, 0x00, 0x00, 0x40, 0x00, 0x00, 0x00, 0x04, 0x02, 0x00, 0x02, 0xe8, 0x03, 0x01,
        0x00, 0x04, 0x03, 0x00, 0x03, 0x40, 0x00, 0x00, 0x00, 0x00, 0x31, 0x07, 0x00, 0x01,
        0x03, 0x00, 0x31, 0x04, 0x04, 0x00, 0x05, 0x08, 0x00, 0x04, 0x00, 0x04, 0x05, 0x00,
        0x06, 0x04, 0x00, 0x04, 0x00, 0x00, 0x63
    };
    // Full- and low-speed devices, and a full-speed hub, behind a high-speed
    // hub.
    static const uint8_t ehci_fs_tree[] = {
        0x05, 0x12, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01,
        0x00, 0x06, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x30, 0xff, 0x30,
        0xff, 0x00, 0x67, 0x03, 0x00, 0x02, 0x03, 0x01, 0x04, 0x03, 0x02, 0x06, 0x03, 0x80,
        0x03, 0x30, 0xff, 0x30, 0xff, 0x00, 0x67, 0x30, 0xff, 0x30, 0xff, 0x00, 0x67, 0x07,
        0x01, 0x01, 0x03, 0x00, 0x63, 0x04, 0x00, 0x01, 0x01, 0x2c, 0x01, 0x00, 0x00, 0x04,
        0x01, 0x01, 0x03, 0x40, 0x00, 0x00, 0x00, 0x04, 0x02, 0x01, 0x05, 0x06, 0x00, 0x04,
        0x00, 0x04, 0x03, 0x01, 0x06, 0x06, 0x00, 0x04, 0x00, 0x04, 0x04, 0x02, 0x01, 0x08,
        0x00, 0x00, 0x00, 0x04, 0x05, 0x04, 0x02, 0xc8, 0x00, 0x00, 0x00, 0x04, 0x06, 0x01,
        0x00, 0x64, 0x00, 0x00, 0x00, 0x00, 0xc7
    };
    // The same behind a hub with a TT for each port.
    static const uint8_t ehci_fs_tree_mtt[] = {
        0x85, 0x12, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01,
        0x00, 0x06, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x30, 0xff, 0x30,
        0xff, 0x00, 0x67, 0x03, 0x00, 0x02, 0x03, 0x01, 0x04, 0x03, 0x02, 0x06, 0x03, 0x80,
        0x03, 0x30, 0xff, 0x30, 0xff, 0x00, 0x67, 0x30, 0xff, 0x30, 0xff, 0x00, 0x67, 0x07,
        0x01, 0x01, 0x03, 0x00, 0x63, 0x04, 0x00, 0x01, 0x01, 0x2c, 0x01, 0x00, 0x00, 0x04,
        0x01, 0x01, 0x03, 0x40, 0x00, 0x00, 0x00, 0x04, 0x02, 0x01, 0x05, 0x06, 0x00, 0x04,
        0x00, 0x04, 0x03, 0x01, 0x06, 0x06, 0x00, 0x04, 0x00, 0x04, 0x04, 0x02, 0x01, 0x08,
        0x00, 0x00, 0x00, 0x04, 0x05, 0x04, 0x02, 0xc8, 0x00, 0x00, 0x00, 0x04, 0x06, 0x01,
        0x00, 0x64, 0x00, 0x00, 0x00, 0x00, 0xc7
    };
    // Firmware that owns the controller and lets go of it late.
    static const uint8_t ehci_handoff_slow[] = {
        0x55, 0x12, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01,
        0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x30, 0xff, 0x30,
        0xff, 0x00, 0x67, 0x04, 0x00, 0x00, 0x01, 0x00, 0x02, 0x00, 0x00, 0x00, 0x09
    };
    // A debug port capability ahead of the legacy support one.
    static const uint8_t ehci_handoff_chain[] = {
        0x35, 0x12, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x50, 0x68, 0x00, 0x01,
        0x00, 0x00, 0x10, 0x0a, 0x11, 0x68, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x63
    };
    // An SB700, whose fix depends on its SMBus function.
    static const uint8_t ehci_chipset_2[] = {
        0x05, 0x12, 0x00, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00, 0x01,
        0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x30, 0xff, 0x30,
        0xff, 0x00, 0x67, 0x04, 0x00, 0x00, 0x01, 0x00, 0x02, 0x00, 0x00, 0x00, 0x09
    };
    // A VIA controller whose fix applies.
    static const uint8_t ehci_chipset_7[] = {
        0x05, 0x12, 0x00, 0x07, 0x00, 0x00, 0x00, 0x00, 0x00, 0x03, 0x00, 0x00, 0x00, 0x01,
        0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x30, 0xff, 0x30,
        0xff, 0x00, 0x67, 0x04, 0x00, 0x00, 0x01, 0x00, 0x02, 0x00, 0x00, 0x00, 0x09
    };
    // A 64-bit controller that interrupts, with large transfers.
    static const uint8_t ehci_ac64_irq[] = {
        0x0f, 0x12, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01,
        0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x30, 0xff, 0x30,
        0xff, 0x00, 0x67, 0x04, 0x00, 0x00, 0x01, 0x30, 0x75, 0x00, 0x00, 0x04, 0x01, 0x00,
        0x02, 0x30, 0x75, 0x09, 0x03, 0x00, 0x31
    };
    // System sleep, with the controller losing power.
    static const uint8_t ehci_sleep[] = {
        0x05, 0x12, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01,
        0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x30, 0xff, 0x30,
        0xff, 0x00, 0x67, 0x0b, 0x01, 0x00, 0x63, 0x0b, 0x03, 0x30, 0xff, 0x30, 0xff, 0x00,
        0x67, 0x04, 0x00, 0x00, 0x01, 0x40, 0x00, 0x00, 0x00, 0x00, 0x13
    };
    // A device suspended, waking the root port, and resumed.
    static const uint8_t ehci_suspend_wake[] = {
        0x05, 0x12, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01,
        0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x30, 0xff, 0x30,
        0xff, 0x00, 0x67, 0x07, 0x00, 0x02, 0x01, 0x00, 0x63, 0x09, 0x00, 0x00, 0x00, 0xc7,
        0x07, 0x00, 0x02, 0x00, 0x00, 0x63, 0x07, 0x00, 0x03, 0x00, 0x00, 0x63
    };
    // A host system error with a transfer in flight.
    static const uint8_t ehci_hse[] = {
        0x05, 0x12, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01,
        0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x30, 0xff, 0x30,
        0xff, 0x00, 0x67, 0x04, 0x00, 0x00, 0x01, 0x00, 0x02, 0x00, 0x00, 0x0a, 0x00, 0x5a,
        0x30, 0xff, 0x30, 0xff, 0x30, 0xff, 0x30, 0xff, 0x00, 0xcf, 0x04, 0x01, 0x00, 0x01,
        0x00, 0x02, 0x00, 0x00, 0x00, 0x13
    };
    // Full- and low-speed devices on root ports, for the companions.
    static const uint8_t ehci_companions[] = {
        0x05, 0x13, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x02, 0x00, 0x02,
        0x02, 0x01, 0x04, 0x30, 0xff, 0x30, 0xff, 0x00, 0x67, 0x02, 0x02, 0x00, 0x30, 0xff,
        0x30, 0xff, 0x00, 0x67, 0x02, 0x00, 0x07, 0x02, 0x00, 0x01, 0x30, 0xff, 0x30, 0xff,
        0x00, 0x67
    };
    // Transfers cancelled while the device NAKs.
    static const uint8_t ehci_cancel[] = {
        0x05, 0x12, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01,
        0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x30, 0xff, 0x30,
        0xff, 0x00, 0x67, 0x08, 0x00, 0x01, 0x00, 0x04, 0x00, 0x00, 0x01, 0x00, 0x02, 0x00,
        0x00, 0x04, 0x01, 0x00, 0x01, 0x00, 0x02, 0x00, 0x00, 0x04, 0x02, 0x00, 0x00, 0x08,
        0x00, 0x02, 0x00, 0x00, 0x04, 0x06, 0x01, 0x06, 0x02, 0x00, 0x13, 0x06, 0x00, 0x00,
        0x13
    };
    // Register reads changed.
    static const uint8_t ehci_glitch_reads[] = {
        0x05, 0x12, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01,
        0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0e, 0x00, 0x09,
        0x03, 0x02, 0x30, 0xff, 0x30, 0xff, 0x00, 0x67, 0x0e, 0x01, 0x03, 0xf3, 0x04, 0x04,
        0x00, 0x00, 0x01, 0x00, 0x02, 0x00, 0x00, 0x00, 0x13, 0x0e, 0x02, 0x04, 0x07, 0x55,
        0x00, 0x13, 0x0e, 0x03, 0x01, 0x13, 0x01, 0x30, 0xff, 0x30, 0xff, 0x00, 0x67
    };
    // Descriptor write-backs changed.
    static const uint8_t ehci_glitch_writes[] = {
        0x05, 0x12, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01,
        0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x30, 0xff, 0x30,
        0xff, 0x00, 0x67, 0x1f, 0x00, 0x08, 0x40, 0x10, 0x04, 0x00, 0x00, 0x01, 0x00, 0x10,
        0x00, 0x00, 0x00, 0x04, 0x1f, 0x01, 0x09, 0x01, 0x22, 0x04, 0x01, 0x00, 0x03, 0x40,
        0x00, 0x00, 0x00, 0x00, 0x09, 0x07, 0x00, 0x01, 0x03, 0x00, 0x31, 0x1f, 0x02, 0x0a,
        0x10, 0x00, 0x04, 0x02, 0x00, 0x05, 0x08, 0x00, 0x04, 0x00, 0x00, 0x31
    };
    // Isochronous transfers over a stalled controller and a frame index that
    // jumps.
    static const uint8_t ehci_stall_frindex[] = {
        0x05, 0x12, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01,
        0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x30, 0xff, 0x30,
        0xff, 0x00, 0x67, 0x07, 0x00, 0x01, 0x03, 0x00, 0x31, 0x04, 0x00, 0x00, 0x05, 0x08,
        0x00, 0x04, 0x00, 0x0a, 0x05, 0x32, 0x00, 0x31, 0x0f, 0x34, 0x12, 0x04, 0x01, 0x00,
        0x06, 0x08, 0x00, 0x00, 0x06, 0x00, 0x63
    };
    // A controller whose reset never ends.
    static const uint8_t ehci_start_1[] = {
        0x05, 0x12, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01,
        0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x02, 0x30, 0xff, 0x00,
        0x33
    };
    // Allocations failing as isochronous transfers are submitted.
    static const uint8_t ehci_iso_nomem[] = {
        0x0d, 0x12, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01,
        0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x30, 0xff, 0x30,
        0xff, 0x00, 0x67, 0x0c, 0x00, 0x01, 0x04, 0x00, 0x00, 0x05, 0x07, 0x00, 0x04, 0x00,
        0x00, 0x13, 0x0c, 0x00, 0x01, 0x04, 0x01, 0x00, 0x06, 0x07, 0x00, 0x04, 0x00, 0x00,
        0x13
    };
    // The same, for a full-speed device.
    static const uint8_t ehci_sitd_nomem[] = {
        0x0d, 0x12, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01,
        0x00, 0x06, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x30, 0xff, 0x30,
        0xff, 0x00, 0x67, 0x03, 0x00, 0x02, 0x30, 0xff, 0x30, 0xff, 0x00, 0x67, 0x0c, 0x00,
        0x01, 0x04, 0x00, 0x01, 0x05, 0x03, 0x00, 0x04, 0x00, 0x00, 0x13, 0x0c, 0x00, 0x00,
        0x04, 0x01, 0x01, 0x06, 0x03, 0x00, 0x04, 0x00, 0x00, 0x13
    };
    // Transfers past the first chunk of qTDs, its growth failing.
    static const uint8_t ehci_qtd_exhaust[] = {
        0x0d, 0x12, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01,
        0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x30, 0xff, 0x30,
        0xff, 0x00, 0x67, 0x08, 0x00, 0x01, 0x00, 0x08, 0x00, 0x09, 0x00, 0x04, 0x00, 0x00,
        0x01, 0xff, 0xff, 0x00, 0x00, 0x04, 0x01, 0x00, 0x02, 0xff, 0xff, 0x00, 0x00, 0x04,
        0x02, 0x00, 0x01, 0xff, 0xff, 0x00, 0x00, 0x04, 0x03, 0x00, 0x02, 0xff, 0xff, 0x00,
        0x00, 0x04, 0x04, 0x00, 0x01, 0xff, 0xff, 0x00, 0x00, 0x04, 0x05, 0x00, 0x02, 0xff,
        0xff, 0x00, 0x00, 0x04, 0x06, 0x00, 0x01, 0xff, 0xff, 0x00, 0x00, 0x04, 0x07, 0x00,
        0x02, 0xff, 0xff, 0x00, 0x00, 0x0c, 0x00, 0x00, 0x04, 0x08, 0x00, 0x01, 0xff, 0xff,
        0x00, 0x00, 0x04, 0x09, 0x00, 0x02, 0xff, 0xff, 0x00, 0x00, 0x04, 0x0a, 0x00, 0x01,
        0xff, 0xff, 0x00, 0x00, 0x04, 0x0b, 0x00, 0x02, 0xff, 0xff, 0x00, 0x00, 0x00, 0x13
    };
    // The controller taken away during system sleep.
    static const uint8_t ehci_gone_in_sleep[] = {
        0x05, 0x12, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01,
        0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x30, 0xff, 0x30,
        0xff, 0x00, 0x67, 0x0b, 0x20, 0x00, 0x31
    };
    // The controller stopping without a word, its frame number standing still:
    // with an isochronous transfer under way, with a cancelled interrupt
    // transfer waiting for frames to pass, and in system sleep.
    static const uint8_t ehci_stop[] = {
        0x05, 0x12, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01,
        0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x30, 0xff, 0x30,
        0xff, 0x00, 0x67, 0x04, 0x00, 0x00, 0x06, 0x0f, 0x00, 0x04, 0x00, 0x00, 0x01, 0x0a,
        0x00, 0x6a, 0x00, 0xff, 0x30, 0xff, 0x04, 0x01, 0x00, 0x03, 0x40, 0x00, 0x00, 0x00,
        0x0a, 0x00, 0x6a, 0x06, 0x01, 0x00, 0xff, 0x30, 0xff, 0x0b, 0xc0, 0x30, 0xff
    };
    bool ok = write_file(dir, "hs-transfers", ehci_hs_transfers, sizeof(ehci_hs_transfers));
    ok &= write_file(dir, "fs-tree", ehci_fs_tree, sizeof(ehci_fs_tree));
    ok &= write_file(dir, "fs-tree-mtt", ehci_fs_tree_mtt, sizeof(ehci_fs_tree_mtt));
    ok &= write_file(dir, "handoff-slow", ehci_handoff_slow, sizeof(ehci_handoff_slow));
    ok &= write_file(dir, "handoff-chain", ehci_handoff_chain, sizeof(ehci_handoff_chain));
    ok &= write_file(dir, "chipset-2", ehci_chipset_2, sizeof(ehci_chipset_2));
    ok &= write_file(dir, "chipset-7", ehci_chipset_7, sizeof(ehci_chipset_7));
    ok &= write_file(dir, "ac64-irq", ehci_ac64_irq, sizeof(ehci_ac64_irq));
    ok &= write_file(dir, "sleep", ehci_sleep, sizeof(ehci_sleep));
    ok &= write_file(dir, "suspend-wake", ehci_suspend_wake, sizeof(ehci_suspend_wake));
    ok &= write_file(dir, "hse", ehci_hse, sizeof(ehci_hse));
    ok &= write_file(dir, "companions", ehci_companions, sizeof(ehci_companions));
    ok &= write_file(dir, "cancel", ehci_cancel, sizeof(ehci_cancel));
    ok &= write_file(dir, "glitch-reads", ehci_glitch_reads, sizeof(ehci_glitch_reads));
    ok &= write_file(dir, "glitch-writes", ehci_glitch_writes, sizeof(ehci_glitch_writes));
    ok &= write_file(dir, "stall-frindex", ehci_stall_frindex, sizeof(ehci_stall_frindex));
    ok &= write_file(dir, "start-1", ehci_start_1, sizeof(ehci_start_1));
    ok &= write_file(dir, "iso-nomem", ehci_iso_nomem, sizeof(ehci_iso_nomem));
    ok &= write_file(dir, "sitd-nomem", ehci_sitd_nomem, sizeof(ehci_sitd_nomem));
    ok &= write_file(dir, "qtd-exhaust", ehci_qtd_exhaust, sizeof(ehci_qtd_exhaust));
    ok &= write_file(dir, "gone-in-sleep", ehci_gone_in_sleep, sizeof(ehci_gone_in_sleep));
    ok &= write_file(dir, "stop", ehci_stop, sizeof(ehci_stop));
    return ok;
}

// Inputs for fuzz_hcd_xhci: the controller's shape, the vendor devices' and
// the loopback device's, then pairs of an operation and its argument with what
// follows them (see fuzz_hcd_xhci.c).
static bool xhci_seeds(const char *dir) {
    // A high-speed device on a USB 2 port: bulk OUT and IN, interrupt IN, a
    // transfer cancelled, a descriptor read, and a suspend and resume.
    static const uint8_t bulk[] = {
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
        0, 0, 0, 4, 255, 4, 255,
        6, 0x00, 1, 0x00, 0, 0, 0x00, 0x02, 50,
        6, 0x10, 0, 0x00, 0, 0, 0x00, 0x10, 50,
        6, 0x20, 2, 0x00, 0, 0, 8, 0, 50,
        4, 50, 8, 0,
        6, 0x30, 3, 0x00, 0, 0, 18, 0, 50, 0, 0, 0, 0, 0,
        4, 100, 9, 0, 3, 4, 50, 9, 0, 4, 4, 50, 1, 0, 4, 100
    };
    // A SuperSpeed device with streams on its bulk endpoints and an
    // isochronous IN endpoint.
    static const uint8_t streams[] = {
        0, 0, 0, 0, 0, 0, 0, 0, 0,
        0x1a,
        5, 0, 0, 0x40, 0, 0xff, 100, 0,
        1, 0, 0, 0x40, 0, 0, 0, 0,
        4, 0xff, 0x03, 0, 0, 0, 0, 2,
        0, 0, 0,
        0, 0, 2, 4, 255, 4, 255,
        9, 0, 6, 0x03, 7, 4, 20,
        6, 0x00, 0, 0x20, 0, 0, 0, 2, 50, 2,
        6, 0x10, 1, 0x20, 0, 0, 0, 2, 50, 4,
        6, 0x20, 2, 0x00, 0, 0, 0, 0x10, 50, 7, 0, 2, 0, 2, 0, 2, 0, 2, 0, 2, 0, 2, 0, 2,
        0, 2, 0x80,
        4, 100, 8, 1, 4, 50, 1, 2, 4, 50
    };
    // A hub of each kind, with devices behind them, one reset, and the hubs
    // unplugged with them.
    static const uint8_t hubs[] = {
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x02, 0, 0,
        0, 4, 0, 0, 5, 2, 2, 0x00, 0, 2, 0x03, 1, 2, 0x11, 0,
        4, 250, 4, 250,
        6, 0x01, 0, 0x00, 0, 0, 0x00, 0x02, 50,
        9, 1, 2, 4, 250, 3, 0x00, 4, 100, 1, 0, 1, 2, 4, 200
    };
    // A transfer stalling, its halt cleared, an event naming no TRB, a
    // transfer cancelled whose Stop Endpoint never ends, and a host system
    // error.
    static const uint8_t faults[] = {
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
        0, 0, 0, 4, 255, 4, 255,
        13, 0x10, 0x01, 0, 6, 0, 0, 0, 0, 0,
        6, 0x00, 1, 0x00, 0, 0, 0x00, 0x02, 50,
        4, 50, 9, 0, 5, 1, 4, 50,
        11, 0, 0, 3, 6, 0, 0, 0, 0, 0, 0,
        12, 6, 0, 0, 0, 0, 0, 18, 3, 0, 0, 0, 0,
        6, 0x10, 0, 0x00, 0, 0, 0x00, 0x02, 10, 4, 100, 8, 1,
        4, 250, 4, 250, 15, 0, 4, 250
    };
    // System sleep, the controller losing power, then not.
    static const uint8_t sleep[] = {
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x02, 0, 0,
        0, 0, 0, 0, 1, 2, 4, 255, 4, 255,
        15, 0x23, 4, 200, 15, 0x05, 4, 200
    };
    // Full-speed isochronous transfers on an Intel controller that routes
    // ports, interrupting.
    static const uint8_t iso[] = {
        0, 0x03, 1, 0, 0, 0x37, 0, 0, 0,
        0x11,
        4, 0x00, 0x01, 0, 0, 0, 0x00, 0x01,
        0, 0x00, 0x01, 0, 0, 0, 0x00, 0x01,
        0, 0, 0,
        0, 0, 0, 4, 255, 4, 255,
        6, 0x00, 0, 0x00, 0, 0, 0, 8, 50, 3, 0, 1, 0, 1, 0, 1, 0, 1, 0x80,
        6, 0x10, 1, 0x00, 0, 0, 0, 8, 50, 3, 0, 1, 0, 1, 0, 1, 0, 1, 20,
        4, 100, 1, 0, 4, 50
    };
    // A SuperSpeed device suspended with remote wakeup, which its link then
    // signals.
    static const uint8_t wake[] = {
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0x02, 0, 0, 0,
        0, 0, 2, 4, 255, 4, 255, 9, 0x80, 3, 4, 100, 10, 0x14, 0, 4, 200, 9, 0, 4, 4, 100
    };
    // Full-speed isochronous OUT packets for frames passed, missed with a
    // Missed Service Error that names no TRB, then with none.
    static const uint8_t missed[] = {
        0, 0, 0, 0, 0, 0, 0, 0, 0,
        0x09, 0, 0x00, 0x01, 0, 0, 0, 0, 0,
        0, 0, 0,
        0, 0, 0, 4, 255, 4, 255,
        16, 0, 0x10, 6, 0x00, 0, 0x00, 0, 0, 0, 4, 50, 3, 0, 1, 0, 1, 0, 1, 0, 1, 0, 4, 50,
        16, 0, 0x20, 6, 0x10, 0, 0x00, 0, 0, 0, 4, 50, 3, 0, 1, 0, 1, 0, 1, 0, 1, 14, 4, 50
    };
    // Protocols that name their speeds (xHCI 1.2, 7.2.2.1.1): full, low, and
    // high speed, then 5, 10, and 20 Gb/s.
    static const uint8_t psi[] = {
        0, 0, 0, 0, 0, 0, 0x40,
        0xb3, 0x21, 0x00, 0x0c, 0x00, 0x12, 0x00, 0xdc, 0x05, 0x23, 0x00, 0xe0, 0x01,
        0x31, 0x00, 0x05, 0x00, 0x32, 0x00, 0x0a, 0x00, 0x33, 0x00, 0x14, 0x00,
        0x00, 0x0c, 0, 0, 0,
        0, 0x02, 0, 0,
        0, 0, 0, 0, 1, 2, 4, 255, 4, 255, 1, 0, 1, 2, 4, 100
    };
    // An interrupt on a shared line that another device raised: USBSTS and
    // IMAN read without EINT and IP.
    static const uint8_t irq_shared[] = {
        0, 2, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 4, 0xff, 4, 0xff, 17, 0, 1, 8, 0, 0, 0,
        0xff, 17, 1, 7, 1, 0, 0, 0, 0xff, 6, 0, 1, 0, 0, 0, 0, 2, 50, 4, 100, 6, 16, 0, 0, 0, 0, 0,
        2, 50, 4, 100
    };
    // USBSTS reading all ones as an interrupt comes, as a controller taken
    // away does.
    static const uint8_t irq_ones[] = {
        0, 2, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 4, 0xff, 4, 0xff, 6, 0, 1, 0, 0, 0, 0, 2,
        50, 17, 0, 1, 0xff, 0xff, 0xff, 0xff, 1, 17, 1, 1, 0xf7, 0xff, 0xff, 0xff, 2, 4, 0, 4, 100
    };
    // System sleep, with CNR never clearing as the controller resumes.
    static const uint8_t resume_cnr[] = {
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 2, 0, 0, 0, 0, 0, 0, 1, 2, 4, 0xff, 4, 0xff, 17, 0, 1, 0, 8,
        0, 0, 0xff, 15, 5, 4, 100
    };
    // Speeds named by PSI tables on the USB 3 ports: 5, 10, and 20 Gb/s, by
    // the IDs their ports give; and a USB 2 protocol whose ports start at 0.
    static const uint8_t psi_ss[] = {
        0, 0, 0, 0, 0, 0, 64, 0xb3, 33, 0, 12, 0, 18, 0, 0xdc, 5, 35, 0, 0xe0, 1, 49, 0, 5, 0, 50,
        0, 10, 0, 51, 0, 20, 0, 0, 12, 1, 2, 0, 3, 0, 48, 0, 0, 0, 2, 2, 0, 10, 21, 1, 10, 29, 2,
        0, 1, 2, 0, 2, 3, 0, 0, 0, 4, 0xff, 4, 0xff, 1, 2, 10, 21, 3, 0, 1, 2, 4, 0xff, 4, 0xff
    };
    // A controller with no streams (MaxPSASize 0), a device asking for them.
    static const uint8_t streams_nopsa[] = {
        0, 0, 0, 0, 0, 0, 16, 0, 0, 0, 26, 5, 0, 0, 64, 0, 0xff, 100, 0, 1, 0, 0, 64, 0, 0, 0, 0,
        4, 0xff, 3, 0, 0, 0, 0, 2, 0, 0, 0, 0, 0, 2, 4, 0xff, 4, 0xff, 9, 0, 6, 3, 7, 4, 20
    };
    // Streams asked for as each of their allocations fails in turn: the stream
    // contexts, the array of rings, a ring, and the command.
    static const uint8_t streams_nomem[] = {
        0, 0, 0, 0, 0, 0, 0, 0, 0, 26, 5, 0, 0, 64, 0, 0xff, 100, 0, 1, 0, 0, 64, 0, 0, 0, 0, 4,
        0xff, 3, 0, 0, 0, 0, 2, 0, 0, 0, 0, 0, 2, 4, 0xff, 4, 0xff, 16, 2, 1, 9, 0, 6, 3, 7, 4, 20,
        16, 2, 2, 9, 0, 6, 3, 7, 4, 20, 16, 2, 3, 9, 0, 6, 3, 7, 4, 20, 16, 2, 4, 9, 0, 6, 3, 7, 4,
        20, 16, 2, 5, 9, 0, 6, 3, 7, 4, 20, 16, 2, 22, 9, 0, 6, 3, 7, 4, 20
    };
    // Full-speed isochronous OUT transfers, the first for frames passed and
    // missed with no event, which the second's completion reports.
    static const uint8_t miss_older[] = {
        0, 0, 0, 0, 0, 0, 0, 0, 0, 9, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 4, 0xff, 4, 0xff,
        16, 0, 32, 6, 0, 0, 0, 0, 0, 0, 4, 50, 3, 0, 1, 0, 1, 0, 1, 0, 1, 0, 6, 16, 0, 0, 0, 0, 0,
        4, 50, 3, 0, 1, 0, 1, 0, 1, 0, 1, 48, 4, 100
    };
    // Three isochronous transfers, the second cancelled and made No Ops; then
    // the third cancelled, with the controller leaving no dequeue pointer.
    static const uint8_t miss_gap[] = {
        0, 0, 0, 0, 0, 0, 0, 0, 0, 9, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 4, 0xff, 4, 0xff,
        6, 0, 0, 0, 0, 0, 0, 4, 50, 3, 0, 1, 0, 1, 0, 1, 0, 1, 18, 6, 16, 0, 0, 0, 0, 0, 4, 50, 3,
        0, 1, 0, 1, 0, 1, 0, 1, 76, 6, 32, 0, 0, 0, 0, 0, 4, 50, 3, 0, 1, 0, 1, 0, 1, 0, 1, 127, 8,
        1, 4, 20, 16, 1, 1, 0, 8, 2, 4, 20
    };
    // A controller gone before it starts.
    static const uint8_t gone[] = {
        0, 0, 0xfe, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
    };
    // A change of alternate setting while the Configure Endpoint giving
    // streams is under way, which waits for it, then fails to allocate.
    static const uint8_t defer_config[] = {
        0, 0, 0, 0, 0, 0, 0, 0, 0, 26, 5, 0, 0, 64, 0, 0xff, 100, 0, 1, 0, 0, 64, 0, 0, 0, 0, 4,
        0xff, 3, 0, 0, 0, 0, 2, 0, 0, 0, 0, 0, 2, 4, 0xff, 4, 0xff, 9, 0, 6, 3, 7, 9, 0, 1, 16, 2,
        1, 4, 50
    };
    // The same change failing to allocate what waits for that command.
    static const uint8_t defer_config_nomem[] = {
        0, 0, 0, 0, 0, 0, 0, 0, 0, 26, 5, 0, 0, 64, 0, 0xff, 100, 0, 1, 0, 0, 64, 0, 0, 0, 0, 4,
        0xff, 3, 0, 0, 0, 0, 2, 0, 0, 0, 0, 0, 2, 4, 0xff, 4, 0xff, 9, 0, 6, 3, 7, 16, 2, 3, 9, 0,
        1, 4, 50
    };
    // A halt cleared while a slow Configure Endpoint gives streams, failing to
    // allocate what waits for it.
    static const uint8_t defer_reset_nomem[] = {
        0, 0, 0, 0, 0, 0, 0, 0, 0, 26, 5, 0, 0, 64, 0, 0xff, 100, 0, 1, 0, 0, 64, 0, 0, 0, 0, 4,
        0xff, 3, 0, 0, 0, 0, 2, 0, 0, 0, 0, 0, 2, 4, 0xff, 4, 0xff, 12, 3, 0, 26, 0, 0, 2, 9, 0, 5,
        0, 9, 0, 6, 3, 7, 16, 2, 1, 4, 50
    };
    // Streams asked for while a slow Configure Endpoint clears a halt, failing
    // to allocate what waits for it.
    static const uint8_t defer_streams_nomem[] = {
        0, 0, 0, 0, 0, 0, 0, 0, 0, 26, 5, 0, 0, 64, 0, 0xff, 100, 0, 1, 0, 0, 64, 0, 0, 0, 0, 4,
        0xff, 3, 0, 0, 0, 0, 2, 0, 0, 0, 0, 0, 2, 4, 0xff, 4, 0xff, 12, 3, 0, 26, 0, 0, 2, 9, 0, 5,
        0, 4, 5, 16, 2, 2, 9, 0, 6, 3, 7, 4, 50
    };
    // The controller stopping without a word, with transfers queued, one
    // cancelled: its Stop Endpoint never ending, it is taken for dead, and
    // never reset while it reads as running.
    static const uint8_t stop[] = {
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
        0, 0, 0, 4, 255, 4, 255,
        15, 0xfe,
        6, 0x00, 1, 0x00, 0, 0, 0x00, 0x02, 50,
        6, 0x10, 0, 0x00, 0, 0, 0x00, 0x10, 50,
        6, 0x20, 2, 0x00, 0, 0, 8, 0, 50,
        4, 50, 8, 0, 19, 120, 4, 10, 4, 255
    };
    // The controller stopping without a word in system sleep, and so not
    // running again: it is reset and started anew.
    static const uint8_t stop_asleep[] = {
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
        0, 0, 0, 4, 255, 4, 255,
        15, 0xc5,
        4, 255, 4, 255
    };
    // An interrupt ring going round under transfers of six TRBs, DMA mappings
    // cut at every page: a TD across the Link TRB, cut at a packet's end
    // there, and cancelled while another waits before it; an event naming the
    // Link TRB; and a TD that would meet it mid-packet, which goes after it.
    static const uint8_t ring_wrap[] = {
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 4, 0xff, 4, 0xff, 16, 3, 12, 0xa5, 8, 40,
        6, 0, 2, 4, 100, 0, 0, 80, 4, 1, 18, 3, 2, 0, 8, 0, 6, 0, 2, 4, 100, 0, 0, 80, 4, 1, 11,
        20, 0, 7, 0, 0, 0, 0, 0, 9, 0, 6, 0, 2, 4, 100, 0, 0, 80, 4, 1, 8, 1, 4, 1, 8, 0, 4, 1, 18,
        3, 2, 0xff, 8, 0, 0xa5, 8, 40, 6, 0, 2, 4, 100, 0, 0, 80, 4, 1, 6, 0, 2, 4, 0, 0, 64, 0, 4,
        1, 6, 0, 2, 4, 0, 0, 64, 0, 4, 1, 6, 0, 2, 4, 0, 0, 64, 0, 4, 1, 6, 0, 2, 4, 0, 0, 64, 0,
        4, 1, 6, 0, 2, 4, 0xfa, 15, 0, 80, 4, 1, 4, 100
    };
    // Transfers the controller holds: 64 control, bulk, and isochronous ones
    // in turn, more than their rings have room for.
    static const uint8_t ring_full[] = {
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 9, 0, 0, 1, 0, 0, 0xff, 0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 4,
        0xff, 4, 0xff, 16, 3, 12, 16, 0, 2, 0xa5, 1, 0, 63, 3, 4, 100, 0, 0, 16, 2, 0, 0, 0, 0, 4,
        10, 0xa5, 2, 0xff, 4, 10, 0xa5, 1, 0, 63, 1, 4, 100, 0, 0x9c, 0xff, 4, 10, 0xa5, 2, 0xff,
        4, 10, 0xa5, 1, 1, 63, 0, 4, 0, 0, 0, 32, 31, 0xc8, 0, 0xc8, 0, 0xc8, 0, 0xc8, 0, 0xc8, 0,
        0xc8, 0, 0xc8, 0, 0xc8, 0, 0xc8, 0, 0xc8, 0, 0xc8, 0, 0xc8, 0, 0xc8, 0, 0xc8, 0, 0xc8, 0,
        0xc8, 0, 0xc8, 0, 0xc8, 0, 0xc8, 0, 0xc8, 0, 0xc8, 0, 0xc8, 0, 0xc8, 0, 0xc8, 0, 0xc8, 0,
        0xc8, 0, 0xc8, 0, 0xc8, 0, 0xc8, 0, 0xc8, 0, 0xc8, 0, 0xc8, 0, 0x80, 4, 10, 0xa5, 2, 0xff,
        4, 10, 4, 100
    };
    // Transfers too large for their rings, DMA mappings cut at every page:
    // isochronous ones of 1100 empty packets, and of 1020 packets, which a
    // bounce buffer takes in fewer TRBs but still too many; and interrupt ones
    // of 2 MiB, which a bounce buffer makes fit, and of 16 MiB, which it does
    // not.
    static const uint8_t too_large[] = {
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 9, 0, 0, 1, 0, 0, 0xff, 0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 4,
        0xff, 4, 0xff, 16, 3, 12, 0xa5, 3, 1, 0, 4, 0, 0, 0, 0, 0, 75, 4, 0, 0, 0x80, 4, 10, 0xa5,
        3, 1, 0, 4, 0, 0, 0, 4, 0, 0xfb, 3, 1, 1, 0x80, 4, 10, 0xa5, 3, 0, 2, 4, 0, 0, 0, 32, 0, 4,
        10, 0xa5, 3, 0, 2, 4, 0, 0, 0xff, 0xff, 0xff, 4, 100
    };
    // A transfer submitted and cancelled 129 times, each time with a Stop
    // Endpoint and a Set TR Dequeue Pointer: the command ring goes round.
    static const uint8_t cmd_wrap[] = {
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 4, 0xff, 4, 0xff, 18, 3, 0, 0, 8, 0, 0xa5,
        16, 0x80, 6, 0, 0, 4, 0, 0, 0, 2, 8, 0, 4, 0, 4, 100
    };
    // A hub with a TT for each port, a full-speed device behind it.
    static const uint8_t hub_mtt[] = {
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0xb4, 0x80, 0, 4, 0, 4, 0xff, 4, 0xff, 2, 3, 0, 4,
        0xff, 4, 0xff
    };
    // A change of a hub's alternate setting as it sets up, its hub descriptor
    // held back: the controller's hub setup waits for the change's slow
    // Configure Endpoint.
    static const uint8_t hub_defer[] = {
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 12, 3, 1, 26, 0, 0xe8, 3, 0xb4, 64, 0, 4, 0, 4,
        0xff, 9, 0, 1, 4, 0, 0xb4, 0, 4, 0xff, 4, 0xff
    };
    // A configuration whose endpoints the controller refuses to drop, then the
    // device reset, which they go with.
    static const uint8_t reset_held[] = {
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 4, 0xff, 4, 0xff, 12, 3, 0, 6, 0, 0, 0, 9,
        0, 0, 4, 10, 9, 0, 2, 4, 0xff, 4, 0xff
    };
    // The same, then the configuration set again, its endpoints in the places
    // of those kept.
    static const uint8_t reconfig_held[] = {
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 4, 0xff, 4, 0xff, 12, 3, 0, 6, 0, 0, 0, 9,
        0, 0, 4, 10, 9, 64, 0, 4, 0xff, 4, 0xff
    };
    // A halt cleared while a slow recovery goes on, the reset that waits for
    // it failing to allocate its command.
    static const uint8_t reset_wait_nomem[] = {
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 4, 0xff, 4, 0xff, 13, 16, 3, 0, 5, 0, 0, 0,
        0, 0, 12, 7, 0, 26, 0, 0xf4, 1, 6, 0, 0, 4, 0, 0, 0, 2, 4, 4, 9, 0, 5, 0, 16, 2, 1, 4, 100
    };
    // Events naming a TRB 8 bytes into a transfer ring, and into the command
    // ring.
    static const uint8_t event_misaligned[] = {
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 4, 0xff, 4, 0xff, 18, 3, 0, 0, 8, 0, 6, 0,
        0, 4, 0, 0, 0, 2, 4, 1, 0x88, 20, 0, 3, 0, 0, 0, 0, 0, 8, 0, 0x88, 1, 0, 0, 0, 0, 0, 0, 0,
        8, 0, 4, 10
    };
    // A list of extended capabilities that does not end.
    static const uint8_t caps_endless[] = {
        0, 0, 0xfb, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 4, 10
    };
    // A bulk transfer failing with a Split Transaction Error.
    static const uint8_t split[] = {
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 4, 0xff, 4, 0xff, 13, 16, 3, 0, 24, 0, 0,
        0, 0, 0, 6, 0, 0, 4, 0, 0, 0, 2, 4, 10, 4, 100
    };
    // Isochronous events: a Missed Service Error naming a TRB of no TD; a Ring
    // Underrun while a Stop Endpoint is slow, then while a Reset Endpoint is;
    // and two Missed Service Errors naming no TRB for a TD cancelled.
    static const uint8_t iso_events[] = {
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 9, 0, 0, 1, 0, 0, 0xff, 0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 4,
        0xff, 4, 0xff, 11, 50, 1, 2, 17, 0, 0, 0, 0, 0, 16, 0, 0, 0, 0, 0, 0, 0, 0, 4, 1, 16, 0, 2,
        12, 6, 0, 26, 0, 0xf4, 1, 6, 1, 0, 4, 0, 0, 0, 1, 0, 0xc8, 0, 0x80, 8, 0, 4, 1, 11, 0, 1,
        2, 11, 0, 0, 0, 0, 0, 0, 4, 100, 12, 5, 0, 26, 0, 0xf4, 1, 6, 1, 0, 4, 0, 0, 0, 1, 0, 0xc8,
        0, 0x80, 4, 1, 11, 70, 1, 2, 5, 0, 0, 0, 0, 0, 0, 11, 0, 1, 2, 11, 0, 0, 0, 0, 0, 0, 4,
        100, 12, 6, 0, 26, 0, 0xf4, 1, 6, 1, 0, 4, 0, 0, 0, 1, 0, 0xc8, 0, 0x80, 8, 0, 4, 1, 11,
        70, 1, 2, 17, 0, 0, 0, 0, 0, 0, 11, 70, 1, 2, 17, 0, 0, 0, 0, 0, 0, 4, 100
    };
    // Two isochronous TDs, the first cancelled, the second's end reported
    // while the Stop Endpoint is slow.
    static const uint8_t iso_older_cancelled[] = {
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 9, 0, 0, 1, 0, 0, 0xff, 0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 4,
        0xff, 4, 0xff, 16, 0, 2, 12, 6, 0, 26, 0, 0xf4, 1, 6, 1, 0, 4, 0, 0, 0, 1, 0, 0xc8, 0,
        0x80, 6, 1, 0, 4, 0, 0, 0, 1, 0, 0xc8, 0, 0x80, 8, 0, 4, 1, 11, 20, 1, 2, 0, 0, 0, 0, 0, 1,
        0, 4, 100
    };
    // A USB Transaction Error, then a Data Buffer Error, for a transfer while
    // its endpoint recovers from a halt that named no TD.
    static const uint8_t events_recovering[] = {
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 4, 0xff, 4, 0xff, 18, 3, 0, 0, 8, 0, 12, 5,
        0, 26, 0, 0xf4, 1, 6, 0, 0, 4, 0, 0, 0, 2, 4, 1, 11, 70, 0, 3, 5, 0, 0, 0, 0, 0, 0, 11, 20,
        0, 3, 3, 0, 0, 0, 0, 0, 0, 11, 20, 0, 3, 1, 0, 0, 0, 0, 0, 0, 4, 100
    };
    // A halt cleared while a cancellation's slow Stop Endpoint goes on, the
    // transfer having ended meanwhile.
    static const uint8_t reset_waits_stop[] = {
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 4, 0xff, 4, 0xff, 18, 3, 0, 0, 8, 0, 6, 0,
        0, 4, 0, 0, 0, 2, 4, 1, 12, 6, 0, 26, 0, 0xf4, 1, 8, 0, 4, 0, 11, 20, 0, 3, 0, 0, 0, 0, 0,
        0, 0, 4, 0, 9, 0, 5, 0, 4, 100
    };
    // Capabilities at the end of the register window: the legacy one, 6 bytes
    // of it in the window; a protocol, 8 bytes; a protocol's PSI table, 4.
    static const uint8_t caps_legacy_edge[] = {
        0, 5, 0, 0, 0, 0, 0x80, 6, 48, 0, 0, 0, 0, 0, 0, 4, 10
    };
    static const uint8_t caps_proto_edge[] = {
        0, 0, 0, 0, 0, 0, 0x80, 8, 48, 0, 0, 0, 0, 0, 0, 4, 10
    };
    static const uint8_t caps_psi_edge[] = {
        0, 0, 0, 0, 0, 0, 0xc0, 0x82, 0, 0, 0, 0, 0, 0, 0, 0, 0, 12, 0, 20, 48, 0, 0, 0, 0, 0, 0,
        4, 10
    };
    // Five protocols of 15 PSI dwords each, more than the driver keeps.
    static const uint8_t caps_psi_many[] = {
        0, 0, 0, 0, 0, 0, 64, 0, 0, 12, 10, 0, 2, 19, 0, 2, 2, 0, 0, 0, 0xf0, 19, 2, 19, 0, 2, 21,
        0, 0, 0, 0xf0, 38, 2, 19, 0, 2, 40, 0, 0, 0, 0xf0, 57, 2, 19, 0, 2, 59, 0, 0, 0, 0xf0, 76,
        2, 19, 0, 2, 78, 0, 0, 0, 0xf0, 0, 0, 0, 0, 0, 0, 4, 10
    };
    // A change of setting whose Configure Endpoint is slow, and meanwhile a
    // transfer, a clear of a halt, a change of configuration, a reset, and
    // another change of setting; then the device unplugged during its changes.
    static const uint8_t change_overlap[] = {
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 4, 0xff, 4, 0xff, 12, 3, 0, 26, 0, 0xf4, 1,
        9, 0, 1, 6, 0, 0, 4, 0, 0, 0, 2, 9, 0, 5, 0, 9, 64, 0, 9, 0, 2, 9, 0, 1, 4, 100, 12, 3, 0,
        26, 0, 0xf4, 1, 9, 0, 1, 9, 64, 0, 4, 0, 1, 0, 4, 100
    };
    // The hub's controller setup waiting, as in hub_defer, but failing to
    // allocate what waits.
    static const uint8_t hub_defer_nomem[] = {
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 12, 3, 1, 26, 0, 0xe8, 3, 0xb4, 64, 0, 4, 0, 4,
        0xff, 9, 0, 1, 4, 0, 16, 2, 2, 0xb4, 0, 4, 0xff, 4, 0xff
    };
    // A loopback device suspended with remote wakeup, which it signals; the
    // device resumed at once, while the driver still ends the resume of the
    // wakeup, and PORTSC reading U0 as U3 from then on.
    static const uint8_t resume_lying[] = {
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 3, 0, 4, 0xff, 4, 0xff, 9, 0x80, 3, 4, 50, 10, 4,
        0, 4, 0, 9, 0, 4, 17, 0, 12, 96, 0, 0, 0, 0xff, 4, 100
    };
    bool ok = write_file(dir, "bulk", bulk, sizeof(bulk));
    ok &= write_file(dir, "stop", stop, sizeof(stop));
    ok &= write_file(dir, "stop-asleep", stop_asleep, sizeof(stop_asleep));
    ok &= write_file(dir, "wake", wake, sizeof(wake));
    ok &= write_file(dir, "missed", missed, sizeof(missed));
    ok &= write_file(dir, "psi", psi, sizeof(psi));
    ok &= write_file(dir, "streams", streams, sizeof(streams));
    ok &= write_file(dir, "hubs", hubs, sizeof(hubs));
    ok &= write_file(dir, "faults", faults, sizeof(faults));
    ok &= write_file(dir, "sleep", sleep, sizeof(sleep));
    ok &= write_file(dir, "iso", iso, sizeof(iso));
    ok &= write_file(dir, "irq-shared", irq_shared, sizeof(irq_shared));
    ok &= write_file(dir, "irq-ones", irq_ones, sizeof(irq_ones));
    ok &= write_file(dir, "resume-cnr", resume_cnr, sizeof(resume_cnr));
    ok &= write_file(dir, "psi-ss", psi_ss, sizeof(psi_ss));
    ok &= write_file(dir, "streams-nopsa", streams_nopsa, sizeof(streams_nopsa));
    ok &= write_file(dir, "streams-nomem", streams_nomem, sizeof(streams_nomem));
    ok &= write_file(dir, "miss-older", miss_older, sizeof(miss_older));
    ok &= write_file(dir, "miss-gap", miss_gap, sizeof(miss_gap));
    ok &= write_file(dir, "gone", gone, sizeof(gone));
    ok &= write_file(dir, "defer-config", defer_config, sizeof(defer_config));
    ok &= write_file(dir, "defer-config-nomem", defer_config_nomem, sizeof(defer_config_nomem));
    ok &= write_file(dir, "defer-reset-nomem", defer_reset_nomem, sizeof(defer_reset_nomem));
    ok &= write_file(dir, "defer-streams-nomem", defer_streams_nomem, sizeof(defer_streams_nomem));
    ok &= write_file(dir, "ring-wrap", ring_wrap, sizeof(ring_wrap));
    ok &= write_file(dir, "ring-full", ring_full, sizeof(ring_full));
    ok &= write_file(dir, "too-large", too_large, sizeof(too_large));
    ok &= write_file(dir, "cmd-wrap", cmd_wrap, sizeof(cmd_wrap));
    ok &= write_file(dir, "hub-mtt", hub_mtt, sizeof(hub_mtt));
    ok &= write_file(dir, "hub-defer", hub_defer, sizeof(hub_defer));
    ok &= write_file(dir, "reset-held", reset_held, sizeof(reset_held));
    ok &= write_file(dir, "reconfig-held", reconfig_held, sizeof(reconfig_held));
    ok &= write_file(dir, "reset-wait-nomem", reset_wait_nomem, sizeof(reset_wait_nomem));
    ok &= write_file(dir, "event-misaligned", event_misaligned, sizeof(event_misaligned));
    ok &= write_file(dir, "caps-endless", caps_endless, sizeof(caps_endless));
    ok &= write_file(dir, "split", split, sizeof(split));
    ok &= write_file(dir, "iso-events", iso_events, sizeof(iso_events));
    ok &= write_file(dir, "iso-older-cancelled", iso_older_cancelled, sizeof(iso_older_cancelled));
    ok &= write_file(dir, "events-recovering", events_recovering, sizeof(events_recovering));
    ok &= write_file(dir, "reset-waits-stop", reset_waits_stop, sizeof(reset_waits_stop));
    ok &= write_file(dir, "caps-legacy-edge", caps_legacy_edge, sizeof(caps_legacy_edge));
    ok &= write_file(dir, "caps-proto-edge", caps_proto_edge, sizeof(caps_proto_edge));
    ok &= write_file(dir, "caps-psi-edge", caps_psi_edge, sizeof(caps_psi_edge));
    ok &= write_file(dir, "caps-psi-many", caps_psi_many, sizeof(caps_psi_many));
    ok &= write_file(dir, "change-overlap", change_overlap, sizeof(change_overlap));
    ok &= write_file(dir, "hub-defer-nomem", hub_defer_nomem, sizeof(hub_defer_nomem));
    ok &= write_file(dir, "resume-lying", resume_lying, sizeof(resume_lying));
    return ok;
}

static bool write_seed(void *ctx, const char *name, const uint8_t *data, size_t size) {
    return write_file(ctx, name, data, size);
}

// Writes each fuzzer's seeds into the directory of its name under the one
// given.
int main(int argc, char **argv) {
    if (argc != 2) {
        fprintf(stderr, "usage: seeds directory\n");
        return EXIT_FAILURE;
    }
    char dir[1024];
    snprintf(dir, sizeof(dir), "%s/fuzz_device", argv[1]);
    bool ok = hid_seeds(dir);
    ok &= hub_seed(dir);
    ok &= class_seeds(dir);
    ok &= msc_device_seeds(dir);
    snprintf(dir, sizeof(dir), "%s/fuzz_hid_parse", argv[1]);
    ok &= parse_seeds(dir);
    snprintf(dir, sizeof(dir), "%s/fuzz_ops", argv[1]);
    ok &= ops_seeds(dir);
    snprintf(dir, sizeof(dir), "%s/fuzz_comm", argv[1]);
    ok &= comm_script_seeds(dir);
    snprintf(dir, sizeof(dir), "%s/fuzz_hid", argv[1]);
    ok &= hid_inputs_seeds(dir);
    snprintf(dir, sizeof(dir), "%s/fuzz_msc", argv[1]);
    ok &= msc_fuzz_seeds(dir);
    snprintf(dir, sizeof(dir), "%s/fuzz_hcd_ohci", argv[1]);
    ok &= ohci_seeds(dir);
    snprintf(dir, sizeof(dir), "%s/fuzz_hcd_uhci", argv[1]);
    ok &= uhci_seeds(dir);
    snprintf(dir, sizeof(dir), "%s/fuzz_hcd_ehci", argv[1]);
    ok &= ehci_seeds(dir);
    snprintf(dir, sizeof(dir), "%s/fuzz_hcd_xhci", argv[1]);
    ok &= xhci_seeds(dir);
    snprintf(dir, sizeof(dir), "%s/fuzz_tree", argv[1]);
    ok &= tree_seeds(write_seed, dir);
    return ok ? EXIT_SUCCESS : EXIT_FAILURE;
}
