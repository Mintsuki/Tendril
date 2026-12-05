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
#include <tendril/tendril.h>
#include <host/comm_script.h>
#include <host/exercise.h>
#include <host/glue.h>
#include <host/model.h>
#include <host/model_hid.h>
#include <host/model_msc.h>
#include <host/model_net.h>
#include <host/model_serial.h>
#include <host/model_stream.h>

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

static bool hub_seed(const char *dir) {
    static struct model_hub hub;
    static struct model_hid kbd;
    model_hub_init(&hub, 4, TENDRIL_SPEED_HIGH);
    model_hid_init(
        &kbd, model_hid_keyboard_desc, model_hid_keyboard_desc_size, 1, TENDRIL_SPEED_FULL
    );
    model_hub_plug(&hub, 2, &kbd.device);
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
    snprintf(dir, sizeof(dir), "%s/fuzz_hid_parse", argv[1]);
    ok &= parse_seeds(dir);
    snprintf(dir, sizeof(dir), "%s/fuzz_ops", argv[1]);
    ok &= ops_seeds(dir);
    snprintf(dir, sizeof(dir), "%s/fuzz_comm", argv[1]);
    ok &= comm_script_seeds(dir);
    return ok ? EXIT_SUCCESS : EXIT_FAILURE;
}
