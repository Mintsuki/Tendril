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

// The network class driver: CDC ECM, CDC NCM, and RNDIS adapters, their setup,
// framings, notifications, and faults, and their going away.

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <tendril/net.h>
#include <tendril/spec.h>
#include <tendril/tendril.h>
#include <host/check.h>
#include <host/exercise.h>
#include <host/fake_hc.h>
#include <host/glue.h>
#include <host/model.h>
#include <host/model_net.h>
#include <host/model_stream.h>

#define HIGH TENDRIL_SPEED_HIGH
#define MAX_SEEN 128
#define STATUSES 32
#define FRAME_ROOM 9100
#define SETTLE_MS 30000

#define FILTER_DEFAULT \
    (TENDRIL_NET_FILTER_DIRECTED | TENDRIL_NET_FILTER_BROADCAST | TENDRIL_NET_FILTER_ALL_MULTICAST)
// NDIS_PACKET_TYPE_DIRECTED, _BROADCAST, and _ALL_MULTICAST
#define NDIS_DEFAULT 0x0d

struct seen {
    struct tendril_net *net;
    size_t attaches;
    size_t detaches;
    size_t links;
    bool up;
    uint32_t rx_bps;
    uint32_t tx_bps;
    size_t frames;
    size_t lens[MAX_SEEN];
    uint8_t seeds[MAX_SEEN];
    size_t corrupt;
    size_t done;
    size_t statuses[STATUSES];
    // What had completed when the adapter was detached.
    size_t done_at_detach;
    bool op_at_detach;
};

static struct seen seen;
// A call into the driver is under way, which no completion may run inside.
static bool in_call;
static int op_status;
// The allocations of the last run of alloc_run().
static size_t alloc_count;
// The models, too large for the stack.
static struct model_net model;
static struct model_stream stream;

static void on_attach(struct tendril_net *net) {
    seen.net = net;
    seen.attaches++;
}

static void on_detach(struct tendril_net *net) {
    CHECK(net == seen.net);
    seen.detaches++;
    seen.done_at_detach = seen.done;
    seen.op_at_detach = op_status != -1;
    seen.net = NULL;
}

static void on_link(struct tendril_net *net, bool up, uint32_t rx_bps, uint32_t tx_bps) {
    (void)net;
    seen.links++;
    seen.up = up;
    seen.rx_bps = rx_bps;
    seen.tx_bps = tx_bps;
}

// A frame to the broadcast address whose payload counts up from its first
// byte, `seed`.
static void make_frame(uint8_t *frame, size_t len, uint8_t seed) {
    static const uint8_t header[] = {
        0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x02, 0, 0, 0, 0, 0x02, 0x08, 0x00
    };
    memcpy(frame, header, len < sizeof(header) ? len : sizeof(header));
    for (size_t i = sizeof(header); i < len; i++) {
        frame[i] = (uint8_t)(seed + (i - sizeof(header)));
    }
}

static bool frame_ok(const uint8_t *frame, size_t len) {
    if (len < 14 || frame[0] != 0xff || frame[12] != 0x08 || frame[13] != 0x00) {
        return false;
    }
    for (size_t i = 14; i < len; i++) {
        if (frame[i] != (uint8_t)(frame[14] + (i - 14))) {
            return false;
        }
    }
    return true;
}

static void on_receive(struct tendril_net *net, const uint8_t *frame, size_t len) {
    (void)net;
    if (seen.frames < MAX_SEEN) {
        seen.lens[seen.frames] = len;
        seen.seeds[seen.frames] = len > 14 ? frame[14] : 0;
    }
    if (!frame_ok(frame, len)) {
        seen.corrupt++;
    }
    seen.frames++;
}

static const struct tendril_net_callbacks callbacks = {
    .attach = on_attach,
    .detach = on_detach,
    .link = on_link,
    .receive = on_receive
};

static void on_sent(void *ctx, int status) {
    (void)ctx;
    CHECK(!in_call);
    seen.done++;
    if (status >= 0 && status < STATUSES) {
        seen.statuses[status]++;
    }
}

static void on_op(void *ctx, int status) {
    int *slot = ctx;
    CHECK(!in_call);
    *slot = status;
}

static int queue_frame(struct tendril_net *net, const uint8_t *frame, size_t len) {
    in_call = true;
    int st = tendril_net_send(net, frame, len, on_sent, NULL);
    in_call = false;
    return st;
}

static int set_filter(struct tendril_net *net, uint16_t filter, int *slot) {
    *slot = -1;
    in_call = true;
    int st = tendril_net_set_filter(net, filter, on_op, slot);
    in_call = false;
    return st;
}

static int set_multicast(struct tendril_net *net, const uint8_t *addrs, size_t count, int *slot) {
    *slot = -1;
    in_call = true;
    int st = tendril_net_set_multicast(net, addrs, count, on_op, slot);
    in_call = false;
    return st;
}

static struct tendril_hc *start(struct model_net *m) {
    memset(&seen, 0, sizeof(struct seen));
    op_status = -1;
    tendril_net_register(&callbacks);
    struct tendril_hc *hc = fake_hc_add(1);
    fake_hc_plug(hc, 1, &m->device);
    CHECK(fake_hc_settle(hc, SETTLE_MS));
    return hc;
}

static void finish(struct tendril_hc *hc) {
    fake_hc_remove(hc);
    CHECK(seen.attaches == seen.detaches);
    CHECK(seen.corrupt == 0);
    CHECK(glue_outstanding() == 0);
}

// Plugs the model in and takes it away again; how many adapters attached.
static size_t plug_count(struct model_net *m) {
    struct tendril_hc *hc = start(m);
    size_t n = seen.attaches;
    finish(hc);
    return n;
}

static void inject(struct model_net *m, int target, uint32_t code, int action, size_t times) {
    struct model_net_fault f = { target, code, 0, action, 0, 0, times };
    model_net_fault(m, &f);
}

static void inject_rndis(
    struct model_net *m,
    uint32_t type,
    uint32_t oid,
    int action,
    uint32_t value,
    size_t times
) {
    struct model_net_fault f = { MODEL_NET_ON_RNDIS, type, oid, action, value, 0, times };
    model_net_fault(m, &f);
}

static size_t standard_requests(struct model_net *m, uint8_t request) {
    size_t count = 0;
    for (size_t i = 0; i < m->log_count && i < MODEL_NET_LOG; i++) {
        if ((m->log[i].request_type & TENDRIL_TYPE_MASK) == TENDRIL_TYPE_STANDARD
         && m->log[i].request == request) {
            count++;
        }
    }
    return count;
}

// Whether the model's sent frame `index` is `len` bytes of seed `seed`.
static bool sent_is(struct model_net *m, size_t index, size_t len, uint8_t seed) {
    static uint8_t want[FRAME_ROOM];
    size_t got_len;
    const uint8_t *got = model_net_sent_frame(m, index, &got_len);
    make_frame(want, len, seed);
    return got != NULL && got_len == len && memcmp(got, want, len) == 0;
}

// CDC ECM

static void ecm_attach(void) {
    static uint8_t frames[3][64];
    static const uint8_t mac[] = { 0x02, 0, 0, 0, 0, 0x01 };
    model_net_init(&model, MODEL_NET_ECM, 0, HIGH);
    model_net_link(&model, true, 0);
    model_net_speed(&model, 100000000, 50000000, 0);
    for (size_t i = 0; i < 3; i++) {
        make_frame(frames[i], 60, (uint8_t)(16 * i));
    }
    model_net_receive(&model, frames[0], 60, 0);
    model_net_receive(&model, frames[1], 60, 0);
    struct tendril_hc *hc = start(&model);
    CHECK(seen.attaches == 1);
    fake_hc_run(hc, 50);
    struct tendril_net *net = seen.net;
    if (!CHECK(net != NULL)) {
        finish(hc);
        return;
    }
    CHECK(tendril_net_kind(net) == TENDRIL_NET_ECM);
    CHECK(tendril_net_interface(net) == 0);
    CHECK(memcmp(tendril_net_mac(net), mac, sizeof(mac)) == 0);
    CHECK(tendril_net_max_frame(net) == 1514);
    CHECK(tendril_net_multicast_filters(net) == 16);
    CHECK(tendril_net_device(net) == tendril_hc_port_device(hc, 1));
    CHECK(tendril_net_user(net) == NULL);
    tendril_net_set_user(net, &model);
    CHECK(tendril_net_user(net) == &model);
    CHECK(tendril_net_link_up(net));
    CHECK(seen.links == 2 && seen.up);
    CHECK(seen.rx_bps == 100000000 && seen.tx_bps == 50000000);
    CHECK(model.filter == FILTER_DEFAULT && model.filter_sets == 1);
    CHECK(model.data_alt == 1);
    CHECK(seen.frames == 2 && seen.seeds[0] == 0 && seen.seeds[1] == 16);
    CHECK(queue_frame(net, frames[2], 60) == TENDRIL_OK);
    CHECK(seen.done == 0);
    fake_hc_run(hc, 20);
    CHECK(seen.done == 1 && seen.statuses[TENDRIL_OK] == 1);
    CHECK(tendril_net_send_sync(net, frames[0], 60) == TENDRIL_OK);
    CHECK(model.sent_count == 2 && sent_is(&model, 0, 60, 32) && sent_is(&model, 1, 60, 0));
    CHECK(model.sent_errors == 0);
    fake_hc_plug(hc, 1, NULL);
    fake_hc_run(hc, 100);
    CHECK(seen.detaches == 1);
    finish(hc);
}

static void ecm_receive(void) {
    static const size_t sizes[] = { 13, 14, 1518, 1519, 1024, 1536, 2000 };
    static uint8_t frame[FRAME_ROOM];
    model_net_init(&model, MODEL_NET_ECM, MODEL_NET_NO_INTERRUPT, HIGH);
    for (size_t i = 0; i < sizeof(sizes) / sizeof(size_t); i++) {
        make_frame(frame, sizes[i], (uint8_t)i);
        model_net_receive(&model, frame, sizes[i], 0);
    }
    model_net_receive_raw(&model, NULL, 0, 0);
    make_frame(frame, 60, 0x70);
    model_net_receive(&model, frame, 60, 0);
    struct tendril_hc *hc = start(&model);
    fake_hc_run(hc, 50);
    // Too short, too long, or longer than the buffer: dropped; the 802.1Q tag
    // is let through.
    CHECK(seen.frames == 4);
    CHECK(seen.lens[0] == 14 && seen.lens[1] == 1518 && seen.lens[2] == 1024);
    CHECK(seen.lens[3] == 60 && seen.seeds[3] == 0x70);
    CHECK(model.rx_count == 0);
    finish(hc);
}

static void ecm_send(void) {
    static uint8_t frames[12][1514];
    model_net_init(&model, MODEL_NET_ECM, 0, HIGH);
    for (size_t i = 0; i < 12; i++) {
        make_frame(frames[i], 1514, (uint8_t)(i + 1));
    }
    struct tendril_hc *hc = start(&model);
    struct tendril_net *net = seen.net;
    if (!CHECK(net != NULL)) {
        finish(hc);
        return;
    }
    CHECK(queue_frame(net, frames[0], 13) == TENDRIL_ERR_INVALID);
    CHECK(queue_frame(net, NULL, 60) == TENDRIL_ERR_INVALID);
    CHECK(queue_frame(net, frames[0], 1515) == TENDRIL_ERR_INVALID);
    CHECK(queue_frame(net, frames[0], 60) == TENDRIL_OK);
    CHECK(queue_frame(net, frames[1], 1514) == TENDRIL_OK);
    CHECK(queue_frame(net, frames[2], 14) == TENDRIL_OK);
    fake_hc_run(hc, 20);
    CHECK(seen.done == 3 && seen.statuses[TENDRIL_OK] == 3);
    CHECK(model.sent_count == 3 && sent_is(&model, 0, 60, 1) && sent_is(&model, 1, 1514, 2));
    CHECK(sent_is(&model, 2, 14, 3));
    // More frames than transfers go out in order.
    for (size_t i = 0; i < 12; i++) {
        CHECK(queue_frame(net, frames[i], 100 + i) == TENDRIL_OK);
    }
    fake_hc_run(hc, 50);
    CHECK(seen.done == 15 && model.sent_count == 15);
    for (size_t i = 0; i < 12; i++) {
        CHECK(sent_is(&model, 3 + i, 100 + i, (uint8_t)(i + 1)));
    }
    CHECK(model.sent_most == 1 && model.sent_errors == 0);
    finish(hc);
}

// Sends beyond the queue's limit, and a function that takes none.
static void send_limits(void) {
    static uint8_t frame[60];
    make_frame(frame, sizeof(frame), 5);
    model_net_init(&model, MODEL_NET_ECM, 0, HIGH);
    inject(&model, MODEL_NET_ON_BULK_OUT, MODEL_NET_ANY, MODEL_NET_FAULT_PENDING, 0);
    struct tendril_hc *hc = start(&model);
    struct tendril_net *net = seen.net;
    if (!CHECK(net != NULL)) {
        finish(hc);
        return;
    }
    // 8 in transfers, and 64 waiting.
    for (size_t i = 0; i < 72; i++) {
        CHECK(queue_frame(net, frame, sizeof(frame)) == TENDRIL_OK);
    }
    CHECK(queue_frame(net, frame, sizeof(frame)) == TENDRIL_ERR_BUSY);
    fake_hc_run(hc, 4900);
    CHECK(seen.done == 0);
    fake_hc_run(hc, 200);
    CHECK(seen.done == 8 && seen.statuses[TENDRIL_ERR_TIMEOUT] == 8);
    fake_hc_remove(hc);
    CHECK(seen.done == 72 && seen.done_at_detach == 72);
    CHECK(seen.statuses[TENDRIL_ERR_NO_DEVICE] == 64);
    CHECK(seen.detaches == 1);
    CHECK(glue_outstanding() == 0);
}

// Plugs an ECM adapter whose MAC address string is `text` at `index`, read
// with `action`, and checks it takes `want`, or makes one up where NULL.
static void mac_case(
    const char *text,
    uint8_t index,
    int action,
    bool languages,
    const uint8_t *want
) {
    model_net_init(&model, MODEL_NET_ECM, 0, HIGH);
    memcpy(model.mac_text, text, strlen(text) + 1);
    model.mac_index = index;
    model.no_languages = !languages;
    model_net_build(&model);
    if (action != 0) {
        inject(&model, MODEL_NET_ON_STRING, index, action, 0);
    }
    struct tendril_hc *hc = start(&model);
    CHECK(seen.attaches == 1);
    if (seen.net != NULL) {
        const uint8_t *mac = tendril_net_mac(seen.net);
        if (want != NULL) {
            CHECK(memcmp(mac, want, 6) == 0);
            CHECK(model.filter == FILTER_DEFAULT);
        } else {
            // Locally administered, and every frame passed on, as the function
            // does not know it.
            CHECK(mac[0] == 0x02);
            CHECK(model.filter == (FILTER_DEFAULT | TENDRIL_NET_FILTER_PROMISCUOUS));
            CHECK(glue_logged("no usable MAC address"));
        }
    }
    finish(hc);
}

static void ecm_mac(void) {
    static const uint8_t lower[] = { 0x0a, 0x1b, 0x2c, 0x3d, 0x4e, 0x5f };
    mac_case("0a1b2c3d4e5f", 1, 0, true, lower);
    mac_case("0A1B2C3D4E5F", 1, 0, true, lower);
    mac_case("020000000001", 1, MODEL_NET_FAULT_STALL, true, NULL);
    mac_case("020000000001", 1, MODEL_NET_FAULT_GARBLE, true, NULL);
    mac_case("020000000001", 1, MODEL_NET_FAULT_PENDING, true, NULL);
    mac_case("020000000001", 0, 0, true, NULL);
    mac_case("020000000001", 1, 0, false, NULL);
    mac_case("0200000000", 1, 0, true, NULL);
    mac_case("02000000000g", 1, 0, true, NULL);
    mac_case("0200000000:1", 1, 0, true, NULL);
    mac_case("000000000000", 1, 0, true, NULL);
    mac_case("010000000001", 1, 0, true, NULL);
    mac_case("0123456789abcdef0123456789abcdef0123", 1, 0, true, NULL);
}

static void ecm_layouts(void) {
    // ECM under MDLM, which only an Ethernet descriptor of its own lets in.
    model_net_init(&model, MODEL_NET_ECM, MODEL_NET_MDLM, HIGH);
    CHECK(plug_count(&model) == 1);
    model_net_init(&model, MODEL_NET_ECM, MODEL_NET_MDLM | MODEL_NET_NO_ETH_DESC, HIGH);
    CHECK(plug_count(&model) == 0);

    // The Ethernet descriptor after the data interface.
    model_net_init(&model, MODEL_NET_ECM, MODEL_NET_ETH_ELSEWHERE, HIGH);
    model.max_segment = 1400;
    model_net_build(&model);
    struct tendril_hc *hc = start(&model);
    CHECK(seen.net != NULL && tendril_net_max_frame(seen.net) == 1400);
    CHECK(seen.net != NULL && tendril_net_mac(seen.net)[5] == 0x01);
    finish(hc);

    // None: the defaults, a made-up address, and no multicast filters.
    model_net_init(&model, MODEL_NET_ECM, MODEL_NET_NO_ETH_DESC, HIGH);
    hc = start(&model);
    if (CHECK(seen.net != NULL)) {
        int slot;
        static const uint8_t addr[] = { 0x01, 0x00, 0x5e, 0, 0, 1 };
        CHECK(tendril_net_max_frame(seen.net) == 1514);
        CHECK(tendril_net_mac(seen.net)[0] == 0x02);
        CHECK(tendril_net_multicast_filters(seen.net) == 0);
        CHECK(set_multicast(seen.net, addr, 1, &slot) == TENDRIL_ERR_UNSUPPORTED);
    }
    finish(hc);

    // Segment sizes out of range.
    model_net_init(&model, MODEL_NET_ECM, 0, HIGH);
    model.max_segment = 10;
    model_net_build(&model);
    hc = start(&model);
    CHECK(seen.net != NULL && tendril_net_max_frame(seen.net) == 1514);
    finish(hc);
    model.max_segment = 20000;
    model_net_build(&model);
    hc = start(&model);
    CHECK(seen.net != NULL && tendril_net_max_frame(seen.net) == 16384);
    finish(hc);

    // The data interface found by an interface association instead of a Union
    // descriptor, or not at all.
    model_net_init(&model, MODEL_NET_ECM, MODEL_NET_NO_UNION_DESC, HIGH);
    CHECK(plug_count(&model) == 0);
    model_net_init(&model, MODEL_NET_ECM, MODEL_NET_NO_UNION_DESC | MODEL_NET_IAD, HIGH);
    CHECK(plug_count(&model) == 1);
    model_net_init(&model, MODEL_NET_ECM, MODEL_NET_IAD, HIGH);
    CHECK(plug_count(&model) == 1);

    // A Union descriptor naming no interface, or the control interface itself,
    // and a data interface without a bulk pair.
    model_net_init(&model, MODEL_NET_ECM, 0, HIGH);
    model.data_number = 5;
    model_net_build(&model);
    CHECK(plug_count(&model) == 0);
    model.data_number = 0;
    model_net_build(&model);
    CHECK(plug_count(&model) == 0);
    model_net_init(&model, MODEL_NET_ECM, MODEL_NET_NO_BULK, HIGH);
    CHECK(plug_count(&model) == 0);

    // Two control interfaces naming one data interface: the second is turned
    // away.
    model_net_init(&model, MODEL_NET_ECM, MODEL_NET_SHARED_DATA, HIGH);
    CHECK(plug_count(&model) == 1);

    // The bulk endpoints already in the data interface's only setting.
    model_net_init(&model, MODEL_NET_ECM, MODEL_NET_DATA_ALT0, HIGH);
    CHECK(plug_count(&model) == 1);
    CHECK(standard_requests(&model, TENDRIL_REQ_SET_INTERFACE) == 0);

    // At full speed.
    model_net_init(&model, MODEL_NET_ECM, 0, TENDRIL_SPEED_FULL);
    CHECK(plug_count(&model) == 1);
}

// Without a notification endpoint, the link counts as up from the start.
static void ecm_silent_link(void) {
    static uint8_t frame[60];
    make_frame(frame, sizeof(frame), 9);
    model_net_init(&model, MODEL_NET_ECM, MODEL_NET_NO_INTERRUPT, HIGH);
    model_net_receive(&model, frame, sizeof(frame), 0);
    struct tendril_hc *hc = start(&model);
    CHECK(seen.attaches == 1 && seen.links == 1 && seen.up);
    CHECK(seen.rx_bps == 0 && seen.tx_bps == 0);
    CHECK(seen.net != NULL && tendril_net_link_up(seen.net));
    fake_hc_run(hc, 20);
    CHECK(seen.frames == 1);
    finish(hc);
}

static void quirk_rows(void) {
    static uint8_t frames[4][60];
    for (size_t i = 0; i < 4; i++) {
        make_frame(frames[i], 60, (uint8_t)(i * 3));
    }

    // One interface carrying control and data.
    model_net_init(&model, MODEL_NET_ECM, MODEL_NET_SINGLE, HIGH);
    model_net_link(&model, true, 0);
    model_net_receive(&model, frames[0], 60, 0);
    struct tendril_hc *hc = start(&model);
    fake_hc_run(hc, 20);
    CHECK(seen.attaches == 1 && seen.frames == 1 && seen.up);
    if (seen.net != NULL) {
        CHECK(tendril_net_interface(seen.net) == 0);
        CHECK(tendril_net_send_sync(seen.net, frames[1], 60) == TENDRIL_OK);
        CHECK(model.sent_count == 1 && sent_is(&model, 0, 60, 3));
    }
    finish(hc);

    // Frames with their CRC: stripped on receipt, unchecked, and added on
    // sending; a frame with no room for one is dropped.
    static const uint32_t layouts[] = { MODEL_NET_CRC32, MODEL_NET_CRC32 | MODEL_NET_SINGLE };
    for (size_t l = 0; l < sizeof(layouts) / sizeof(uint32_t); l++) {
        model_net_init(&model, MODEL_NET_ECM, layouts[l], HIGH);
        model_net_receive(&model, frames[0], 60, 0);
        model_net_receive(&model, frames[1], 13, 0);
        model.rx_bad = MODEL_NET_BAD_CRC;
        model_net_receive(&model, frames[2], 60, 0);
        hc = start(&model);
        fake_hc_run(hc, 20);
        CHECK(seen.frames == 2 && seen.lens[0] == 60 && seen.lens[1] == 60);
        if (seen.net != NULL) {
            CHECK(tendril_net_send_sync(seen.net, frames[3], 60) == TENDRIL_OK);
            CHECK(model.sent_count == 1 && sent_is(&model, 0, 60, 9));
            CHECK(model.sent_errors == 0);
        }
        finish(hc);
    }

    // A row the embedder adds.
    static const struct tendril_quirk rows[] = {
        { 0x1234, 0x05f0, 0x0000, 0xffff, TENDRIL_NET_QUIRK_CRC32 }
    };
    static struct tendril_quirk_list list = { rows, 1, NULL };
    CHECK(tendril_quirks_add(TENDRIL_QUIRKS_NET, &list) == TENDRIL_OK);
    model_net_init(&model, MODEL_NET_ECM, 0, HIGH);
    model.product = 0x05f0;
    model.crc32 = true;
    model_net_build(&model);
    model_net_receive(&model, frames[0], 60, 0);
    hc = start(&model);
    fake_hc_run(hc, 20);
    CHECK(seen.frames == 1 && seen.lens[0] == 60);
    if (seen.net != NULL) {
        CHECK(tendril_net_send_sync(seen.net, frames[3], 60) == TENDRIL_OK);
        CHECK(model.sent_count == 1 && model.sent_errors == 0);
    }
    finish(hc);
}

// Notifications, whole, split, several to a transfer, malformed, and too long
// for the driver.
static void notifications(void) {
    static uint8_t raw[208];
    model_net_init(&model, MODEL_NET_ECM, 0, HIGH);
    model_net_speed(&model, 10000000, 10000000, 0);
    model_net_link(&model, true, 5);
    model_net_speed(&model, 10000000, 10000000, 5);
    model_net_speed(&model, 100000000, 20000000, 5);
    static const uint8_t short_speed[] = { 0xa1, 0x2a, 0, 0, 0, 0, 4, 0, 1, 2, 3, 4 };
    model_net_notify(&model, short_speed, sizeof(short_speed), 5);
    static const uint8_t wrong_type[] = { 0x21, 0x00, 0, 0, 0, 0, 0, 0 };
    model_net_notify(&model, wrong_type, sizeof(wrong_type), 5);
    static const uint8_t unknown[] = { 0xa1, 0x55, 0, 0, 0, 0, 0, 0 };
    model_net_notify(&model, unknown, sizeof(unknown), 5);
    static const uint8_t two[] = {
        0xa1, 0x00, 0, 0, 0, 0, 0, 0, 0xa1, 0x00, 1, 0, 0, 0, 0, 0
    };
    model_net_notify(&model, two, sizeof(two), 5);
    memset(raw, 0, sizeof(raw));
    raw[0] = 0xa1;
    raw[6] = 200;
    model_net_notify(&model, raw, sizeof(raw), 5);
    static const uint8_t partial[] = { 0xa1, 0x00, 0, 0 };
    model_net_notify(&model, partial, sizeof(partial), 5);
    static const uint8_t header_only[] = { 0xa1, 0x2a, 0, 0, 0, 0, 8, 0 };
    model_net_notify(&model, header_only, sizeof(header_only), 5);
    model_net_link(&model, false, 5);
    struct tendril_hc *hc = start(&model);
    CHECK(seen.links == 0);
    fake_hc_run(hc, 400);
    CHECK(model.ev_count == 0);
    CHECK(seen.links == 5 && !seen.up);
    CHECK(seen.rx_bps == 100000000 && seen.tx_bps == 20000000);
    finish(hc);

    // Split over packets of 8 bytes.
    model_net_init(&model, MODEL_NET_ECM, 0, HIGH);
    model.intr_packet = 8;
    model_net_build(&model);
    model_net_link(&model, true, 0);
    model_net_speed(&model, 1000000000, 1000000000, 0);
    hc = start(&model);
    fake_hc_run(hc, 50);
    CHECK(seen.links == 2 && seen.up && seen.rx_bps == 1000000000);
    finish(hc);
}

static void rx_errors(void) {
    static uint8_t frame[60];
    make_frame(frame, sizeof(frame), 1);

    // A stall, cleared, and errors, retried.
    model_net_init(&model, MODEL_NET_ECM, MODEL_NET_NO_INTERRUPT, HIGH);
    inject(&model, MODEL_NET_ON_BULK_IN, MODEL_NET_ANY, MODEL_NET_FAULT_STALL, 1);
    model_net_receive(&model, frame, sizeof(frame), 0);
    struct tendril_hc *hc = start(&model);
    fake_hc_run(hc, 200);
    CHECK(seen.frames == 1);
    finish(hc);
    model_net_init(&model, MODEL_NET_ECM, MODEL_NET_NO_INTERRUPT, HIGH);
    inject(&model, MODEL_NET_ON_BULK_IN, MODEL_NET_ANY, MODEL_NET_FAULT_IO, 3);
    model_net_receive(&model, frame, sizeof(frame), 0);
    hc = start(&model);
    fake_hc_run(hc, 200);
    CHECK(seen.frames == 1);
    finish(hc);

    // A function that keeps failing is given up on.
    model_net_init(&model, MODEL_NET_ECM, MODEL_NET_NO_INTERRUPT, HIGH);
    inject(&model, MODEL_NET_ON_BULK_IN, MODEL_NET_ANY, MODEL_NET_FAULT_STALL, 0);
    model_net_receive(&model, frame, sizeof(frame), 0);
    hc = start(&model);
    fake_hc_run(hc, 3000);
    CHECK(seen.frames == 0);
    CHECK(glue_logged("receiving keeps failing"));
    finish(hc);

    // The same on the notification endpoint.
    model_net_init(&model, MODEL_NET_ECM, 0, HIGH);
    inject(&model, MODEL_NET_ON_INTERRUPT, MODEL_NET_ANY, MODEL_NET_FAULT_STALL, 1);
    model_net_link(&model, true, 0);
    hc = start(&model);
    fake_hc_run(hc, 200);
    CHECK(seen.links == 1 && seen.up);
    finish(hc);
    model_net_init(&model, MODEL_NET_ECM, 0, HIGH);
    inject(&model, MODEL_NET_ON_INTERRUPT, MODEL_NET_ANY, MODEL_NET_FAULT_IO, 0);
    model_net_link(&model, true, 0);
    hc = start(&model);
    fake_hc_run(hc, 3000);
    CHECK(seen.links == 0);
    CHECK(glue_logged("receiving keeps failing"));
    finish(hc);
}

static void tx_errors(void) {
    static uint8_t frames[3][60];
    for (size_t i = 0; i < 3; i++) {
        make_frame(frames[i], 60, (uint8_t)(i + 1));
    }
    static const int actions[] = { MODEL_NET_FAULT_STALL, MODEL_NET_FAULT_IO };
    for (size_t a = 0; a < sizeof(actions) / sizeof(int); a++) {
        model_net_init(&model, MODEL_NET_ECM, 0, HIGH);
        inject(&model, MODEL_NET_ON_BULK_OUT, MODEL_NET_ANY, actions[a], 1);
        struct tendril_hc *hc = start(&model);
        struct tendril_net *net = seen.net;
        if (!CHECK(net != NULL)) {
            finish(hc);
            continue;
        }
        CHECK(queue_frame(net, frames[0], 60) == TENDRIL_OK);
        fake_hc_run(hc, 50);
        CHECK(seen.done == 1 && seen.statuses[TENDRIL_OK] == 0);
        // The halt is cleared, and frames go out again.
        CHECK(queue_frame(net, frames[1], 60) == TENDRIL_OK);
        CHECK(queue_frame(net, frames[2], 60) == TENDRIL_OK);
        fake_hc_run(hc, 50);
        CHECK(seen.done == 3 && seen.statuses[TENDRIL_OK] == 2);
        CHECK(model.sent_count == 2 && sent_is(&model, 0, 60, 2) && sent_is(&model, 1, 60, 3));
        finish(hc);
    }
}

// Unplugged with frames in flight and waiting, an operation outstanding, and
// another queued: all complete before detach.
static void unplug_mid_send(void) {
    static uint8_t frame[60];
    int queued = -1;
    make_frame(frame, sizeof(frame), 1);
    model_net_init(&model, MODEL_NET_ECM, 0, HIGH);
    inject(&model, MODEL_NET_ON_BULK_OUT, MODEL_NET_ANY, MODEL_NET_FAULT_PENDING, 0);
    struct model_net_fault held = {
        MODEL_NET_ON_REQUEST, MODEL_NET_SET_PACKET_FILTER, 0, MODEL_NET_FAULT_PENDING, 0, 1, 0
    };
    model_net_fault(&model, &held);
    struct tendril_hc *hc = start(&model);
    struct tendril_net *net = seen.net;
    if (!CHECK(net != NULL)) {
        finish(hc);
        return;
    }
    for (size_t i = 0; i < 12; i++) {
        CHECK(queue_frame(net, frame, sizeof(frame)) == TENDRIL_OK);
    }
    CHECK(set_filter(net, TENDRIL_NET_FILTER_DIRECTED, &op_status) == TENDRIL_OK);
    CHECK(set_filter(net, TENDRIL_NET_FILTER_BROADCAST, &queued) == TENDRIL_OK);
    fake_hc_run(hc, 50);
    CHECK(seen.done == 0 && op_status == -1 && queued == -1);
    fake_hc_plug(hc, 1, NULL);
    fake_hc_run(hc, 500);
    CHECK(seen.detaches == 1);
    CHECK(seen.done == 12 && seen.done_at_detach == 12 && seen.op_at_detach);
    CHECK(seen.statuses[TENDRIL_OK] == 0 && op_status != TENDRIL_OK);
    CHECK(queued == TENDRIL_ERR_NO_DEVICE);
    CHECK(seen.statuses[TENDRIL_ERR_NO_DEVICE] >= 4);
    finish(hc);
}

// The controller fails with frames and an operation in flight, and another
// operation queued: they fail, the adapter goes, and comes back once the
// controller is restarted.
static void controller_failure(void) {
    static uint8_t frame[60];
    int queued = -1;
    make_frame(frame, sizeof(frame), 1);
    model_net_init(&model, MODEL_NET_ECM, 0, HIGH);
    inject(&model, MODEL_NET_ON_BULK_OUT, MODEL_NET_ANY, MODEL_NET_FAULT_PENDING, 0);
    struct model_net_fault held = {
        MODEL_NET_ON_REQUEST, MODEL_NET_SET_PACKET_FILTER, 0, MODEL_NET_FAULT_PENDING, 0, 1, 0
    };
    model_net_fault(&model, &held);
    struct tendril_hc *hc = start(&model);
    struct tendril_net *net = seen.net;
    if (!CHECK(net != NULL)) {
        finish(hc);
        return;
    }
    for (size_t i = 0; i < 10; i++) {
        CHECK(queue_frame(net, frame, sizeof(frame)) == TENDRIL_OK);
    }
    CHECK(set_filter(net, TENDRIL_NET_FILTER_DIRECTED, &op_status) == TENDRIL_OK);
    CHECK(set_filter(net, TENDRIL_NET_FILTER_BROADCAST, &queued) == TENDRIL_OK);
    fake_hc_run(hc, 10);
    fake_hc_fail(hc);
    fake_hc_run(hc, 10);
    CHECK(seen.done == 10 && seen.statuses[TENDRIL_ERR_NO_DEVICE] == 10);
    CHECK(op_status == TENDRIL_ERR_NO_DEVICE && queued == TENDRIL_ERR_NO_DEVICE);
    CHECK(seen.done_at_detach == 10 && seen.op_at_detach);
    CHECK(fake_hc_settle(hc, SETTLE_MS));
    CHECK(seen.detaches == 1 && seen.attaches == 2);
    finish(hc);
}

// Restarts the controller three times, the most in a row, after plugging the
// model in, which attaches again each time.
static struct tendril_hc *worn_controller(struct model_net *m) {
    struct tendril_hc *hc = start(m);
    for (size_t i = 0; i < 3; i++) {
        fake_hc_fail(hc);
        fake_hc_run(hc, 10);
        CHECK(fake_hc_settle(hc, SETTLE_MS));
    }
    CHECK(seen.attaches == 4 && seen.detaches == 3);
    return hc;
}

// A controller that fails a fourth time stays dead with its devices still
// there: every submission fails at once, and what fails during a call is
// reported from tendril_hc_poll(), or from the detach where none comes first.
static void dead_controller(void) {
    static uint8_t frame[60];
    make_frame(frame, sizeof(frame), 1);
    model_net_init(&model, MODEL_NET_ECM, 0, HIGH);
    struct tendril_hc *hc = worn_controller(&model);
    fake_hc_fail(hc);
    fake_hc_run(hc, 10);
    CHECK(seen.detaches == 3);
    if (seen.net != NULL) {
        CHECK(queue_frame(seen.net, frame, sizeof(frame)) == TENDRIL_OK);
        CHECK(seen.done == 0);
        fake_hc_run(hc, 10);
        CHECK(seen.done == 1 && seen.statuses[TENDRIL_ERR_NO_DEVICE] == 1);
        CHECK(queue_frame(seen.net, frame, sizeof(frame)) == TENDRIL_ERR_NO_DEVICE);
    }
    finish(hc);

    static const int kinds[] = { MODEL_NET_ECM, MODEL_NET_RNDIS };
    for (size_t k = 0; k < sizeof(kinds) / sizeof(int); k++) {
        model_net_init(&model, kinds[k], 0, HIGH);
        hc = worn_controller(&model);
        fake_hc_fail(hc);
        fake_hc_run(hc, 10);
        if (seen.net != NULL) {
            CHECK(set_filter(seen.net, TENDRIL_NET_FILTER_DIRECTED, &op_status) == TENDRIL_OK);
            CHECK(op_status == -1);
        }
        fake_hc_remove(hc);
        CHECK(op_status == TENDRIL_ERR_NO_DEVICE && seen.op_at_detach);
        CHECK(seen.attaches == seen.detaches && glue_outstanding() == 0);
    }

    // RNDIS: an operation waits for its answer, rereading, while frames in
    // flight fail, or alone.
    for (size_t sending = 0; sending < 2; sending++) {
        model_net_init(&model, MODEL_NET_RNDIS, 0, HIGH);
        hc = worn_controller(&model);
        inject(&model, MODEL_NET_ON_BULK_OUT, MODEL_NET_ANY, MODEL_NET_FAULT_PENDING, 0);
        inject_rndis(&model, MODEL_NET_RNDIS_SET, 0, MODEL_NET_FAULT_SILENT, 0, 0);
        if (seen.net != NULL) {
            if (sending != 0) {
                CHECK(queue_frame(seen.net, frame, sizeof(frame)) == TENDRIL_OK);
            }
            CHECK(set_filter(seen.net, TENDRIL_NET_FILTER_DIRECTED, &op_status) == TENDRIL_OK);
        }
        fake_hc_run(hc, 55);
        fake_hc_fail(hc);
        fake_hc_run(hc, 100);
        CHECK(seen.done == sending && seen.statuses[TENDRIL_ERR_NO_DEVICE] == sending);
        CHECK(op_status == TENDRIL_ERR_NO_DEVICE);
        finish(hc);
    }
}

// Removed while setup waits on the function.
static void setup_removed(void) {
    static const struct {
        int kind;
        int target;
        uint32_t code;
    } waits[] = {
        { MODEL_NET_ECM, MODEL_NET_ON_STRING, 1 },
        { MODEL_NET_NCM, MODEL_NET_ON_REQUEST, MODEL_NET_GET_NTB_PARAMETERS },
        { MODEL_NET_RNDIS, MODEL_NET_ON_REQUEST, MODEL_NET_SEND_ENCAPSULATED },
        { MODEL_NET_RNDIS, MODEL_NET_ON_REQUEST, MODEL_NET_GET_ENCAPSULATED }
    };
    for (size_t i = 0; i < sizeof(waits) / sizeof(waits[0]); i++) {
        model_net_init(&model, waits[i].kind, 0, HIGH);
        inject(&model, waits[i].target, waits[i].code, MODEL_NET_FAULT_PENDING, 0);
        memset(&seen, 0, sizeof(struct seen));
        struct tendril_hc *hc = fake_hc_add(1);
        fake_hc_plug(hc, 1, &model.device);
        fake_hc_run(hc, 500);
        CHECK(seen.attaches == 0);
        finish(hc);
    }
}

// A reset by the embedder: the driver has no reset hook, so the adapter goes
// and comes back.
static void device_reset(void) {
    model_net_init(&model, MODEL_NET_ECM, 0, HIGH);
    struct tendril_hc *hc = start(&model);
    struct tendril_net *net = seen.net;
    if (!CHECK(net != NULL)) {
        finish(hc);
        return;
    }
    size_t resets = model.resets;
    int st = -1;
    CHECK(tendril_device_reset(tendril_net_device(net), on_op, &st) == TENDRIL_OK);
    fake_hc_run(hc, 3000);
    CHECK(st == TENDRIL_ERR_NO_DEVICE);
    CHECK(seen.detaches == 1 && seen.attaches == 2);
    CHECK(model.resets > resets);
    finish(hc);
}

static void suspend_resume(void) {
    static uint8_t frame[60];
    make_frame(frame, sizeof(frame), 1);
    model_net_init(&model, MODEL_NET_ECM, 0, HIGH);
    struct tendril_hc *hc = start(&model);
    struct tendril_net *net = seen.net;
    if (!CHECK(net != NULL)) {
        finish(hc);
        return;
    }
    struct tendril_device *dev = tendril_net_device(net);
    int st = -1;
    CHECK(tendril_device_suspend(dev, false, on_op, &st) == TENDRIL_OK);
    fake_hc_run(hc, 100);
    CHECK(st == TENDRIL_OK && tendril_device_suspended(dev));
    // Frames, operations, and notifications wait for the resume.
    model_net_link(&model, true, 0);
    model_net_receive(&model, frame, sizeof(frame), 0);
    CHECK(queue_frame(net, frame, sizeof(frame)) == TENDRIL_OK);
    CHECK(set_filter(net, TENDRIL_NET_FILTER_BROADCAST, &op_status) == TENDRIL_OK);
    fake_hc_run(hc, 100);
    CHECK(seen.done == 0 && op_status == -1 && model.sent_count == 0 && seen.frames == 0);
    st = -1;
    CHECK(tendril_device_resume(dev, on_op, &st) == TENDRIL_OK);
    fake_hc_run(hc, 100);
    CHECK(st == TENDRIL_OK);
    CHECK(seen.done == 1 && model.sent_count == 1 && op_status == TENDRIL_OK);
    CHECK(model.filter == TENDRIL_NET_FILTER_BROADCAST && seen.frames == 1 && seen.up);

    // System sleep.
    CHECK(tendril_hc_suspend(hc, false) == TENDRIL_OK);
    CHECK(tendril_hc_resume(hc) == TENDRIL_OK);
    model_net_receive(&model, frame, sizeof(frame), 0);
    fake_hc_run(hc, 100);
    CHECK(seen.frames == 2 && seen.attaches == 1);

    // Refused while a frame is in flight.
    inject(&model, MODEL_NET_ON_BULK_OUT, MODEL_NET_ANY, MODEL_NET_FAULT_PENDING, 0);
    CHECK(queue_frame(net, frame, sizeof(frame)) == TENDRIL_OK);
    fake_hc_run(hc, 10);
    CHECK(tendril_device_suspend(dev, false, on_op, &st) == TENDRIL_ERR_BUSY);
    finish(hc);

    // And while setup runs.
    model_net_init(&model, MODEL_NET_ECM, 0, HIGH);
    inject(&model, MODEL_NET_ON_STRING, 1, MODEL_NET_FAULT_PENDING, 0);
    memset(&seen, 0, sizeof(struct seen));
    hc = fake_hc_add(1);
    fake_hc_plug(hc, 1, &model.device);
    fake_hc_run(hc, 500);
    dev = tendril_hc_port_device(hc, 1);
    CHECK(dev != NULL && seen.attaches == 0);
    if (dev != NULL) {
        CHECK(tendril_device_suspend(dev, false, on_op, &st) == TENDRIL_ERR_BUSY);
    }
    CHECK(fake_hc_settle(hc, SETTLE_MS) && seen.attaches == 1);
    finish(hc);
}

// The packet filter and multicast list of ECM.
static void ecm_filters(void) {
    static const uint8_t addrs[3 * 6] = {
        0x01, 0x00, 0x5e, 0, 0, 1, 0x01, 0x00, 0x5e, 0, 0, 2, 0x01, 0x00, 0x5e, 0, 0, 3
    };
    model_net_init(&model, MODEL_NET_ECM, 0, HIGH);
    model.mc_filters = 3;
    model_net_build(&model);
    struct tendril_hc *hc = start(&model);
    struct tendril_net *net = seen.net;
    if (!CHECK(net != NULL)) {
        finish(hc);
        return;
    }
    int st;
    CHECK(set_filter(net, TENDRIL_NET_FILTER_PROMISCUOUS, &st) == TENDRIL_OK);
    CHECK(set_multicast(net, addrs, 3, &op_status) == TENDRIL_OK);
    CHECK(st == -1 && op_status == -1);
    fake_hc_run(hc, 20);
    CHECK(st == TENDRIL_OK && op_status == TENDRIL_OK);
    CHECK(model.filter == TENDRIL_NET_FILTER_PROMISCUOUS);
    CHECK(model.mc_count == 3 && memcmp(model.mc, addrs, sizeof(addrs)) == 0);
    CHECK(set_multicast(net, addrs, 4, &st) == TENDRIL_ERR_INVALID);
    CHECK(set_multicast(net, NULL, 1, &st) == TENDRIL_ERR_INVALID);
    CHECK(set_multicast(net, NULL, 0, &st) == TENDRIL_OK);
    fake_hc_run(hc, 20);
    CHECK(st == TENDRIL_OK && model.mc_count == 0 && model.mc_sets == 2);
    // A refusal reaches `done`.
    inject(&model, MODEL_NET_ON_REQUEST, MODEL_NET_SET_PACKET_FILTER, MODEL_NET_FAULT_STALL, 1);
    CHECK(set_filter(net, TENDRIL_NET_FILTER_DIRECTED, &st) == TENDRIL_OK);
    fake_hc_run(hc, 20);
    CHECK(st == TENDRIL_ERR_STALL);
    // Out of memory.
    glue_fail_alloc(1);
    CHECK(set_filter(net, TENDRIL_NET_FILTER_DIRECTED, &st) == TENDRIL_ERR_NO_MEMORY);
    glue_fail_alloc(2);
    CHECK(set_multicast(net, addrs, 1, &st) == TENDRIL_ERR_NO_MEMORY);
    glue_fail_alloc(1);
    CHECK(queue_frame(net, addrs, 14) == TENDRIL_ERR_NO_MEMORY);
    glue_fail_alloc(0);
    finish(hc);
}

// CDC NCM

static void ncm_attach(void) {
    static uint8_t frames[10][100];
    for (size_t i = 0; i < 10; i++) {
        make_frame(frames[i], 100, (uint8_t)(i * 10));
    }
    model_net_init(&model, MODEL_NET_NCM, 0, HIGH);
    model_net_link(&model, true, 0);
    model.rx_batch = 3;
    for (size_t i = 0; i < 4; i++) {
        model_net_receive(&model, frames[i], 60 + i, 0);
    }
    struct tendril_hc *hc = start(&model);
    struct tendril_net *net = seen.net;
    if (!CHECK(net != NULL)) {
        finish(hc);
        return;
    }
    CHECK(tendril_net_kind(net) == TENDRIL_NET_NCM);
    CHECK(tendril_net_max_frame(net) == 1514);
    CHECK(model_net_requests(&model, MODEL_NET_GET_NTB_PARAMETERS) == 1);
    CHECK(model_net_requests(&model, MODEL_NET_SET_NTB_FORMAT) == 0);
    CHECK(model_net_requests(&model, MODEL_NET_SET_NTB_INPUT_SIZE) == 0);
    CHECK(model_net_requests(&model, MODEL_NET_GET_MAX_DATAGRAM) == 1);
    CHECK(model_net_requests(&model, MODEL_NET_SET_NET_ADDRESS) == 0);
    CHECK(model.filter == FILTER_DEFAULT && model.data_alt == 1);
    fake_hc_run(hc, 20);
    CHECK(seen.up && seen.frames == 4);
    for (size_t i = 0; i < 4 && i < seen.frames; i++) {
        CHECK(seen.lens[i] == 60 + i && seen.seeds[i] == i * 10);
    }
    // Two NTBs go out at once, and the frames queued behind them share one.
    for (size_t i = 0; i < 6; i++) {
        CHECK(queue_frame(net, frames[i], 60 + i) == TENDRIL_OK);
    }
    fake_hc_run(hc, 20);
    CHECK(seen.done == 6 && model.sent_count == 6);
    for (size_t i = 0; i < 6; i++) {
        CHECK(sent_is(&model, i, 60 + i, (uint8_t)(i * 10)));
    }
    CHECK(model.sent_most == 4 && model.sent_xfers == 3 && model.sent_errors == 0);
    CHECK(tendril_net_send_sync(net, frames[9], 1515) == TENDRIL_ERR_INVALID);
    CHECK(tendril_net_send_sync(net, frames[9], 100) == TENDRIL_OK);
    CHECK(model.sent_count == 7 && model.sent_errors == 0);
    finish(hc);
}

// Plugs an NCM adapter that receives in one NTB, framed with `flags`, frames
// of `lens` malformed with `bads`, then a good one in an NTB of its own; how
// many of the first it delivered.
static size_t ncm_story(uint32_t flags, const size_t *lens, const int *bads, size_t count) {
    static uint8_t frame[FRAME_ROOM];
    model_net_init(&model, MODEL_NET_NCM, MODEL_NET_NO_INTERRUPT, HIGH);
    model.rx_batch = count;
    model.rx_flags = flags;
    for (size_t i = 0; i < count; i++) {
        model.rx_bad = bads[i];
        make_frame(frame, lens[i], (uint8_t)i);
        model_net_receive(&model, frame, lens[i], 0);
    }
    model.rx_flags = 0;
    model.rx_bad = MODEL_NET_BAD_NONE;
    make_frame(frame, 60, 0xee);
    model_net_receive(&model, frame, 60, 1);
    struct tendril_hc *hc = start(&model);
    fake_hc_run(hc, 30);
    size_t n = seen.frames;
    CHECK(n >= 1 && n <= MAX_SEEN && seen.seeds[n - 1] == 0xee);
    finish(hc);
    return n - 1;
}

static void ncm_receive(void) {
    static const size_t three[] = { 60, 70, 80 };
    static const int good[3] = { 0 };
    CHECK(ncm_story(0, three, good, 3) == 3);
    CHECK(ncm_story(MODEL_NET_RX_NDP_FIRST, three, good, 3) == 3);
    CHECK(ncm_story(MODEL_NET_RX_TWO_NDPS, three, good, 3) == 3);
    CHECK(ncm_story(MODEL_NET_RX_CRC, three, good, 3) == 3);
    CHECK(ncm_story(MODEL_NET_RX_ZERO_BLOCK, three, good, 3) == 3);
    // NTB-32, which the host never selected.
    CHECK(ncm_story(MODEL_NET_RX_NTB32, three, good, 3) == 0);
    // Datagrams too short or too long, and the longest.
    static const size_t odd[] = { 10, 1600, 1518, 60 };
    static const int good4[4] = { 0 };
    CHECK(ncm_story(0, odd, good4, 4) == 2);

    // A malformed NTB is dropped whole.
    static const int ntb_bad[] = {
        MODEL_NET_BAD_NTH_SIGNATURE, MODEL_NET_BAD_NTH_SHORT, MODEL_NET_BAD_BLOCK_LENGTH,
        MODEL_NET_BAD_NDP_INDEX_LOW, MODEL_NET_BAD_NDP_INDEX_HIGH, MODEL_NET_BAD_NDP_SIGNATURE,
        MODEL_NET_BAD_NDP_SHORT, MODEL_NET_BAD_NDP_LONG, MODEL_NET_BAD_NDP_MANY
    };
    for (size_t i = 0; i < sizeof(ntb_bad) / sizeof(int); i++) {
        int bads[] = { ntb_bad[i], 0, 0 };
        CHECK(ncm_story(0, three, bads, 3) == 0);
    }
    // An NDP that links back to itself is read once.
    static const int loop[] = { MODEL_NET_BAD_NDP_LOOP, 0, 0 };
    CHECK(ncm_story(0, three, loop, 3) == 3);
    CHECK(ncm_story(MODEL_NET_RX_TWO_NDPS, three, loop, 3) == 3);
    // A bad datagram is skipped; a null entry ends the list, and entries that
    // add up to more than the block end the NTB.
    static const int index[] = { 0, 0, MODEL_NET_BAD_DATAGRAM_INDEX };
    CHECK(ncm_story(0, three, index, 3) == 2);
    static const int beyond[] = { 0, 0, MODEL_NET_BAD_DATAGRAM_BEYOND };
    CHECK(ncm_story(0, three, beyond, 3) == 2);
    static const int null[] = { 0, MODEL_NET_BAD_DATAGRAM_NULL, 0 };
    CHECK(ncm_story(0, three, null, 3) == 1);
    static const int overlap[] = { 0, MODEL_NET_BAD_DATAGRAM_OVERLAP, 0 };
    CHECK(ncm_story(0, three, overlap, 3) == 1);

    // Raw transfers: empty, and shorter than an NTH.
    model_net_init(&model, MODEL_NET_NCM, MODEL_NET_NO_INTERRUPT, HIGH);
    static const uint8_t bytes[] = { 'N', 'C', 'M', 'H', 12, 0, 0, 0 };
    model_net_receive_raw(&model, bytes, 0, 0);
    model_net_receive_raw(&model, bytes, sizeof(bytes), 0);
    struct tendril_hc *hc = start(&model);
    fake_hc_run(hc, 20);
    CHECK(seen.frames == 0 && model.rx_count == 0);
    finish(hc);
}

static void ncm_setup(void) {
    static uint8_t frame[FRAME_ROOM];
    struct tendril_hc *hc;

    // NTB-32 offered: NTB-16 asked for, harmlessly refused.
    model_net_init(&model, MODEL_NET_NCM, 0, HIGH);
    model.ntb.formats = 3;
    CHECK(plug_count(&model) == 1);
    CHECK(model_net_requests(&model, MODEL_NET_SET_NTB_FORMAT) == 1);
    model_net_init(&model, MODEL_NET_NCM, 0, HIGH);
    model.ntb.formats = 3;
    inject(&model, MODEL_NET_ON_REQUEST, MODEL_NET_SET_NTB_FORMAT, MODEL_NET_FAULT_STALL, 0);
    CHECK(plug_count(&model) == 1);

    // NTBs larger than taken: 16 KiB asked for, or the function's own kept.
    make_frame(frame, 1514, 4);
    model_net_init(&model, MODEL_NET_NCM, 0, HIGH);
    model.ntb.in_max = 32768;
    model_net_receive(&model, frame, 1514, 0);
    hc = start(&model);
    fake_hc_run(hc, 20);
    CHECK(seen.attaches == 1 && model.ntb_input_size == 16384 && seen.frames == 1);
    finish(hc);
    model_net_init(&model, MODEL_NET_NCM, 0, HIGH);
    model.ntb.in_max = 100000;
    model.rx_batch = 30;
    for (size_t i = 0; i < 30; i++) {
        model_net_receive(&model, frame, 1514, 0);
    }
    inject(&model, MODEL_NET_ON_REQUEST, MODEL_NET_SET_NTB_INPUT_SIZE, MODEL_NET_FAULT_STALL, 0);
    hc = start(&model);
    fake_hc_run(hc, 20);
    CHECK(seen.attaches == 1 && model.ntb_input_size == 0 && seen.frames == 30);
    finish(hc);

    // No parameters, short ones, or sizes too small: no adapter.
    model_net_init(&model, MODEL_NET_NCM, 0, HIGH);
    inject(&model, MODEL_NET_ON_REQUEST, MODEL_NET_GET_NTB_PARAMETERS, MODEL_NET_FAULT_STALL, 0);
    CHECK(plug_count(&model) == 0);
    CHECK(glue_logged("GET_NTB_PARAMETERS failed"));
    model_net_init(&model, MODEL_NET_NCM, 0, HIGH);
    struct model_net_fault cut = {
        MODEL_NET_ON_REQUEST, MODEL_NET_GET_NTB_PARAMETERS, 0, MODEL_NET_FAULT_SHORT, 20, 0, 0
    };
    model_net_fault(&model, &cut);
    CHECK(plug_count(&model) == 0);
    model_net_init(&model, MODEL_NET_NCM, 0, HIGH);
    model.ntb.in_max = 32;
    CHECK(plug_count(&model) == 0);
    CHECK(glue_logged("are too small"));
    model_net_init(&model, MODEL_NET_NCM, 0, HIGH);
    model.ntb.out_max = 80;
    CHECK(plug_count(&model) == 0);
    CHECK(glue_logged("leaves no room"));

    // Odd OUT parameters fall back to the least; a datagram limit holds.
    static const struct model_net_ntb_params odd[] = {
        { 1, 16384, 4, 0, 4, 16384, 6, 7, 3, 0 },
        { 1, 16384, 4, 0, 4, 16384, 8, 2, 8, 2 }
    };
    for (size_t p = 0; p < sizeof(odd) / sizeof(struct model_net_ntb_params); p++) {
        model_net_init(&model, MODEL_NET_NCM, 0, HIGH);
        model.ntb = odd[p];
        hc = start(&model);
        for (size_t i = 0; seen.net != NULL && i < 8; i++) {
            make_frame(frame, 60, (uint8_t)i);
            CHECK(queue_frame(seen.net, frame, 60 + i) == TENDRIL_OK);
        }
        fake_hc_run(hc, 20);
        CHECK(seen.done == 8 && model.sent_count == 8 && model.sent_errors == 0);
        CHECK(model.sent_most == (p == 0 ? 6 : 2));
        finish(hc);
    }

    // An NTB of exactly the largest size.
    model_net_init(&model, MODEL_NET_NCM, 0, HIGH);
    model.ntb.out_max = 1024;
    hc = start(&model);
    if (seen.net != NULL) {
        CHECK(tendril_net_max_frame(seen.net) == 990);
        make_frame(frame, 494, 1);
        for (size_t i = 0; i < 5; i++) {
            CHECK(queue_frame(seen.net, frame, 494) == TENDRIL_OK);
        }
    }
    fake_hc_run(hc, 20);
    CHECK(seen.done == 5 && model.sent_count == 5 && model.sent_errors == 0);
    CHECK(model.sent_xfers == 4 && model.sent_most == 2);
    finish(hc);

    // The largest datagram: taken, capped by the NTBs, or ignored.
    static const struct {
        uint16_t answer;
        uint32_t out_max;
        size_t want;
    } datagrams[] = {
        { 9000, 16384, 9000 }, { 9000, 2048, 2014 }, { 10, 16384, 1514 }, { 20000, 16384, 1514 }
    };
    for (size_t i = 0; i < sizeof(datagrams) / sizeof(datagrams[0]); i++) {
        model_net_init(&model, MODEL_NET_NCM, 0, HIGH);
        model.max_datagram = datagrams[i].answer;
        model.ntb.out_max = datagrams[i].out_max;
        hc = start(&model);
        CHECK(seen.net != NULL && tendril_net_max_frame(seen.net) == datagrams[i].want);
        finish(hc);
    }
    make_frame(frame, 9005, 2);
    model_net_init(&model, MODEL_NET_NCM, 0, HIGH);
    model.max_datagram = 9000;
    model_net_receive(&model, frame, 9004, 0);
    model_net_receive(&model, frame, 9005, 0);
    hc = start(&model);
    fake_hc_run(hc, 20);
    CHECK(seen.frames == 1 && seen.lens[0] == 9004);
    finish(hc);
    model_net_init(&model, MODEL_NET_NCM, 0, HIGH);
    struct model_net_fault one = {
        MODEL_NET_ON_REQUEST, MODEL_NET_GET_MAX_DATAGRAM, 0, MODEL_NET_FAULT_SHORT, 1, 0, 0
    };
    model_net_fault(&model, &one);
    model.max_datagram = 9000;
    hc = start(&model);
    CHECK(seen.net != NULL && tendril_net_max_frame(seen.net) == 1514);
    finish(hc);
    model_net_init(&model, MODEL_NET_NCM, 0, HIGH);
    inject(&model, MODEL_NET_ON_REQUEST, MODEL_NET_GET_MAX_DATAGRAM, MODEL_NET_FAULT_STALL, 0);
    CHECK(plug_count(&model) == 1);

    // A made-up address, given to the function, or not.
    model_net_init(&model, MODEL_NET_NCM, 0, HIGH);
    inject(&model, MODEL_NET_ON_STRING, 1, MODEL_NET_FAULT_STALL, 0);
    hc = start(&model);
    CHECK(model.net_address_set && model.filter == FILTER_DEFAULT);
    CHECK(seen.net != NULL && memcmp(model.net_address, tendril_net_mac(seen.net), 6) == 0);
    finish(hc);
    model_net_init(&model, MODEL_NET_NCM, 0, HIGH);
    inject(&model, MODEL_NET_ON_STRING, 1, MODEL_NET_FAULT_STALL, 0);
    inject(&model, MODEL_NET_ON_REQUEST, MODEL_NET_SET_NET_ADDRESS, MODEL_NET_FAULT_STALL, 0);
    hc = start(&model);
    CHECK(seen.attaches == 1);
    CHECK(model.filter == (FILTER_DEFAULT | TENDRIL_NET_FILTER_PROMISCUOUS));
    finish(hc);

    // No packet filter, address, or datagram size requests.
    model_net_init(&model, MODEL_NET_NCM, 0, HIGH);
    model.ncm_caps = 0;
    model_net_build(&model);
    inject(&model, MODEL_NET_ON_STRING, 1, MODEL_NET_FAULT_STALL, 0);
    hc = start(&model);
    if (CHECK(seen.net != NULL)) {
        int st;
        CHECK(set_filter(seen.net, TENDRIL_NET_FILTER_DIRECTED, &st) == TENDRIL_ERR_UNSUPPORTED);
    }
    CHECK(model.filter_sets == 0 && !model.net_address_set);
    CHECK(model_net_requests(&model, MODEL_NET_GET_MAX_DATAGRAM) == 0);
    finish(hc);

    // The data interface's setting refused.
    model_net_init(&model, MODEL_NET_NCM, 0, HIGH);
    inject(&model, MODEL_NET_ON_STANDARD, TENDRIL_REQ_SET_INTERFACE, MODEL_NET_FAULT_IO, 0);
    CHECK(plug_count(&model) == 0);
    CHECK(glue_logged("selecting the data alternate setting"));

    // Grouped by an interface association.
    model_net_init(&model, MODEL_NET_NCM, MODEL_NET_NO_UNION_DESC | MODEL_NET_IAD, HIGH);
    CHECK(plug_count(&model) == 1);
}

// Huawei's NCM under vendor codes, which carries on as ECM without NTB
// parameters.
static void huawei(void) {
    static uint8_t frame[60];
    make_frame(frame, sizeof(frame), 3);
    static const uint8_t codes[][3] = {
        { 0xff, 0x02, 0x16 }, { 0xff, 0x02, 0x46 }, { 0xff, 0x02, 0x76 }, { 0xff, 0x03, 0x16 }
    };
    for (size_t i = 0; i < sizeof(codes) / sizeof(codes[0]); i++) {
        model_net_init(&model, MODEL_NET_NCM, MODEL_NET_HUAWEI, HIGH);
        memcpy(model.codes, codes[i], 3);
        model_net_build(&model);
        struct tendril_hc *hc = start(&model);
        CHECK(seen.net != NULL && tendril_net_kind(seen.net) == TENDRIL_NET_NCM);
        finish(hc);
    }
    model_net_init(&model, MODEL_NET_NCM, MODEL_NET_HUAWEI, HIGH);
    model.codes[2] = 0x01;
    model_net_build(&model);
    CHECK(plug_count(&model) == 0);
    model_net_init(&model, MODEL_NET_NCM, MODEL_NET_HUAWEI, HIGH);
    model.vendor = 0x1234;
    model_net_build(&model);
    CHECK(plug_count(&model) == 0);

    model_net_init(&model, MODEL_NET_NCM, MODEL_NET_HUAWEI, HIGH);
    model.framing = MODEL_NET_ECM;
    inject(&model, MODEL_NET_ON_REQUEST, MODEL_NET_GET_NTB_PARAMETERS, MODEL_NET_FAULT_STALL, 0);
    model_net_receive(&model, frame, sizeof(frame), 0);
    struct tendril_hc *hc = start(&model);
    fake_hc_run(hc, 20);
    if (CHECK(seen.net != NULL)) {
        CHECK(tendril_net_kind(seen.net) == TENDRIL_NET_ECM);
        CHECK(tendril_net_send_sync(seen.net, frame, sizeof(frame)) == TENDRIL_OK);
    }
    CHECK(seen.frames == 1 && model.sent_count == 1 && sent_is(&model, 0, 60, 3));
    finish(hc);
}

// RNDIS

static void rndis_attach(void) {
    static uint8_t frames[12][1514];
    for (size_t i = 0; i < 12; i++) {
        make_frame(frames[i], 1514, (uint8_t)(i * 7));
    }
    model_net_init(&model, MODEL_NET_RNDIS, 0, HIGH);
    model.rx_batch = 3;
    model.rx_flags = MODEL_NET_RX_PAD;
    for (size_t i = 0; i < 3; i++) {
        model_net_receive(&model, frames[i], 60 + i, 0);
    }
    model.rx_flags = 0;
    model_net_link(&model, false, 10);
    model_net_link(&model, true, 10);
    model_net_speed(&model, 1000000000, 1000000000, 10);
    struct tendril_hc *hc = start(&model);
    struct tendril_net *net = seen.net;
    if (!CHECK(net != NULL)) {
        finish(hc);
        return;
    }
    CHECK(tendril_net_kind(net) == TENDRIL_NET_RNDIS);
    CHECK(tendril_net_interface(net) == 0);
    CHECK(memcmp(tendril_net_mac(net), model.mac, 6) == 0);
    CHECK(tendril_net_max_frame(net) == 1514);
    CHECK(tendril_net_multicast_filters(net) == 32);
    CHECK(seen.links == 1 && seen.up && seen.rx_bps == 100000000 && seen.tx_bps == 100000000);
    CHECK(model.initialised && model.filter == NDIS_DEFAULT);
    CHECK(model_net_rndis_requests(&model, MODEL_NET_RNDIS_INIT, 0) == 1);
    CHECK(model_net_rndis_requests(&model, MODEL_NET_RNDIS_QUERY, 0) == 5);
    size_t current = model_net_rndis_requests(
        &model, MODEL_NET_RNDIS_QUERY, MODEL_NET_OID_CURRENT_ADDRESS
    );
    CHECK(current == 0);
    fake_hc_run(hc, 100);
    CHECK(seen.frames == 3 && seen.lens[2] == 62);
    // Down, up, then a speed indication, which leaves the rates alone.
    CHECK(seen.links == 3 && seen.up && seen.rx_bps == 100000000);
    for (size_t i = 0; i < 12; i++) {
        CHECK(queue_frame(net, frames[i], 60 + i) == TENDRIL_OK);
    }
    fake_hc_run(hc, 20);
    CHECK(seen.done == 12 && model.sent_count == 12);
    for (size_t i = 0; i < 12; i++) {
        CHECK(sent_is(&model, i, 60 + i, (uint8_t)(i * 7)));
    }
    CHECK(model.sent_most == 4 && model.sent_errors == 0);
    CHECK(tendril_net_send_sync(net, frames[0], 1514) == TENDRIL_OK);
    CHECK(tendril_net_send_sync(net, frames[0], 1515) == TENDRIL_ERR_INVALID);
    // A keepalive once the device has been silent for 5 seconds.
    fake_hc_run(hc, 6000);
    CHECK(model.keepalives >= 1 && model.rndis_resets == 0);
    finish(hc);
}

static void rndis_classes(void) {
    static const uint8_t taken[][3] = {
        { 0x02, 0x02, 0xff }, { 0xe0, 0x01, 0x03 }, { 0xef, 0x01, 0x01 }, { 0xef, 0x04, 0x01 },
        { 0xef, 0xef, 0x03 }
    };
    for (size_t i = 0; i < sizeof(taken) / sizeof(taken[0]); i++) {
        model_net_init(&model, MODEL_NET_RNDIS, 0, HIGH);
        memcpy(model.codes, taken[i], 3);
        model_net_build(&model);
        CHECK(plug_count(&model) == 1);
    }
    // CDC ACM proper is not RNDIS.
    model_net_init(&model, MODEL_NET_RNDIS, 0, HIGH);
    model.codes[0] = 0x02;
    model.codes[1] = 0x02;
    model.codes[2] = 0x01;
    model_net_build(&model);
    CHECK(plug_count(&model) == 0);
    // FUJITSUCOMP VIRTETH's RNDIS function is left alone.
    model_net_init(&model, MODEL_NET_RNDIS, 0, HIGH);
    model.vendor = 0x0430;
    model.product = 0xa4a2;
    model_net_build(&model);
    CHECK(plug_count(&model) == 0);

    // The data interface by Call Management, by being next, by an association,
    // or not at all.
    model_net_init(&model, MODEL_NET_RNDIS, MODEL_NET_CALL_MGMT, HIGH);
    CHECK(plug_count(&model) == 1);
    model_net_init(&model, MODEL_NET_RNDIS, MODEL_NET_NO_UNION_DESC, HIGH);
    CHECK(plug_count(&model) == 1);
    model_net_init(&model, MODEL_NET_RNDIS, MODEL_NET_IAD, HIGH);
    CHECK(plug_count(&model) == 1);
    model_net_init(&model, MODEL_NET_RNDIS, 0, HIGH);
    model.data_number = 0;
    model_net_build(&model);
    CHECK(plug_count(&model) == 0);
    model.data_number = 7;
    model_net_build(&model);
    CHECK(plug_count(&model) == 0);
    model_net_init(&model, MODEL_NET_RNDIS, MODEL_NET_NO_BULK, HIGH);
    CHECK(plug_count(&model) == 0);
    model_net_init(&model, MODEL_NET_RNDIS, MODEL_NET_NO_INTERRUPT, HIGH);
    CHECK(plug_count(&model) == 1);

    // The bulk endpoints in a setting of their own, selected, or refused.
    model_net_init(&model, MODEL_NET_RNDIS, MODEL_NET_DATA_ALT1, HIGH);
    CHECK(plug_count(&model) == 1);
    CHECK(standard_requests(&model, TENDRIL_REQ_SET_INTERFACE) == 1);
    model_net_init(&model, MODEL_NET_RNDIS, MODEL_NET_DATA_ALT1, HIGH);
    inject(&model, MODEL_NET_ON_STANDARD, TENDRIL_REQ_SET_INTERFACE, MODEL_NET_FAULT_IO, 0);
    CHECK(plug_count(&model) == 0);

    // A bulk endpoint numbered 0, which the core leaves out.
    model_net_init(&model, MODEL_NET_RNDIS, MODEL_NET_EP_ZERO, HIGH);
    CHECK(plug_count(&model) == 0);
    model_net_init(&model, MODEL_NET_ECM, MODEL_NET_EP_ZERO, HIGH);
    CHECK(plug_count(&model) == 0);
    CHECK(glue_logged("finding the bulk endpoints"));
}

// Unplugged while the function keeps setup waiting at each of its steps.
static void rndis_unplug_setup(void) {
    static const uint32_t steps[][2] = {
        { MODEL_NET_RNDIS_INIT, 0 },
        { MODEL_NET_RNDIS_QUERY, MODEL_NET_OID_PERMANENT_ADDRESS },
        { MODEL_NET_RNDIS_QUERY, MODEL_NET_OID_CURRENT_ADDRESS },
        { MODEL_NET_RNDIS_QUERY, MODEL_NET_OID_MAXIMUM_LIST_SIZE },
        { MODEL_NET_RNDIS_QUERY, MODEL_NET_OID_MEDIA_CONNECT_STATUS },
        { MODEL_NET_RNDIS_QUERY, MODEL_NET_OID_LINK_SPEED },
        { MODEL_NET_RNDIS_SET, MODEL_NET_OID_PACKET_FILTER }
    };
    for (size_t i = 0; i < sizeof(steps) / sizeof(steps[0]); i++) {
        model_net_init(&model, MODEL_NET_RNDIS, 0, HIGH);
        if (steps[i][1] == MODEL_NET_OID_CURRENT_ADDRESS) {
            inject_rndis(
                &model, MODEL_NET_RNDIS_QUERY, MODEL_NET_OID_PERMANENT_ADDRESS,
                MODEL_NET_FAULT_STATUS, MODEL_NET_RNDIS_NOT_SUPPORTED, 0
            );
        }
        inject_rndis(&model, steps[i][0], steps[i][1], MODEL_NET_FAULT_SILENT, 0, 0);
        memset(&seen, 0, sizeof(struct seen));
        struct tendril_hc *hc = fake_hc_add(1);
        fake_hc_plug(hc, 1, &model.device);
        fake_hc_run(hc, 1000);
        fake_hc_plug(hc, 1, NULL);
        fake_hc_run(hc, 1000);
        CHECK(seen.attaches == 0 && fake_hc_settle(hc, SETTLE_MS));
        finish(hc);
    }
}

static size_t rndis_plug_with(uint32_t type, uint32_t oid, int action, uint32_t value) {
    model_net_init(&model, MODEL_NET_RNDIS, 0, HIGH);
    inject_rndis(&model, type, oid, action, value, 0);
    return plug_count(&model);
}

static void rndis_init(void) {
    uint32_t init = MODEL_NET_RNDIS_INIT;
    CHECK(rndis_plug_with(init, 0, MODEL_NET_FAULT_STATUS, MODEL_NET_RNDIS_FAILURE) == 0);
    CHECK(glue_logged("REMOTE_NDIS_INITIALIZE_MSG failed"));
    CHECK(rndis_plug_with(init, 0, MODEL_NET_FAULT_STALL, 0) == 0);
    CHECK(rndis_plug_with(init, 0, MODEL_NET_FAULT_IO, 0) == 0);
    CHECK(rndis_plug_with(init, 0, MODEL_NET_FAULT_PENDING, 0) == 0);
    CHECK(rndis_plug_with(init, 0, MODEL_NET_FAULT_SILENT, 0) == 0);
    CHECK(rndis_plug_with(init, 0, MODEL_NET_FAULT_WRONG_ID, 0) == 0);
    CHECK(rndis_plug_with(init, 0, MODEL_NET_FAULT_TRUNCATE, 0) == 0);
    CHECK(rndis_plug_with(init, 0, MODEL_NET_FAULT_OVERLONG, 0) == 0);
    CHECK(rndis_plug_with(init, 0, MODEL_NET_FAULT_WRONG_TYPE, 0) == 0);
    CHECK(rndis_plug_with(init, 0, MODEL_NET_FAULT_LATE, 0) == 1);

    // Reading the answer fails once, or the function answers nothing at all.
    model_net_init(&model, MODEL_NET_RNDIS, 0, HIGH);
    inject(&model, MODEL_NET_ON_REQUEST, MODEL_NET_GET_ENCAPSULATED, MODEL_NET_FAULT_STALL, 1);
    CHECK(plug_count(&model) == 1);
    model_net_init(&model, MODEL_NET_RNDIS, 0, HIGH);
    inject(&model, MODEL_NET_ON_REQUEST, MODEL_NET_GET_ENCAPSULATED, MODEL_NET_FAULT_PENDING, 0);
    CHECK(plug_count(&model) == 0);

    // Media other than 802.3, and transfers too small.
    model_net_init(&model, MODEL_NET_RNDIS, 0, HIGH);
    model.medium = 1;
    CHECK(plug_count(&model) == 0);
    model_net_init(&model, MODEL_NET_RNDIS, 0, HIGH);
    model.max_transfer = 100;
    CHECK(plug_count(&model) == 0);
    CHECK(glue_logged("MaxTransferSize 100 is too small"));

    // One frame per transfer, no alignment, and small transfers.
    static uint8_t frames[12][1000];
    for (size_t i = 0; i < 12; i++) {
        make_frame(frames[i], 1000, (uint8_t)i);
    }
    static const struct {
        uint32_t packets;
        uint32_t align;
        uint32_t transfer;
        size_t len;
        size_t most;
    } shapes[] = {
        { 0, 2, 16384, 100, 1 }, { 8, 9, 16384, 61, 4 }, { 8, 3, 1000, 956, 1 }
    };
    for (size_t s = 0; s < sizeof(shapes) / sizeof(shapes[0]); s++) {
        model_net_init(&model, MODEL_NET_RNDIS, 0, HIGH);
        model.max_packets = shapes[s].packets;
        model.align = shapes[s].align;
        model.max_transfer = shapes[s].transfer;
        struct tendril_hc *hc = start(&model);
        if (seen.net != NULL) {
            if (shapes[s].transfer < 16384) {
                CHECK(tendril_net_max_frame(seen.net) == 956);
            }
            for (size_t i = 0; i < 12; i++) {
                CHECK(queue_frame(seen.net, frames[i], shapes[s].len) == TENDRIL_OK);
            }
        }
        fake_hc_run(hc, 20);
        CHECK(seen.done == 12 && model.sent_count == 12 && model.sent_errors == 0);
        CHECK(model.sent_most == shapes[s].most);
        finish(hc);
    }
}

static void rndis_queries(void) {
    uint32_t query = MODEL_NET_RNDIS_QUERY;
    struct tendril_hc *hc;

    // The station address: permanent, else current, else none.
    static const int perm_faults[] = {
        MODEL_NET_FAULT_STATUS, MODEL_NET_FAULT_SHORT, MODEL_NET_FAULT_BAD_INFO
    };
    static const uint32_t perm_values[] = { MODEL_NET_RNDIS_NOT_SUPPORTED, 5, 0 };
    for (size_t i = 0; i < sizeof(perm_faults) / sizeof(int); i++) {
        model_net_init(&model, MODEL_NET_RNDIS, 0, HIGH);
        inject_rndis(
            &model, query, MODEL_NET_OID_PERMANENT_ADDRESS, perm_faults[i], perm_values[i], 0
        );
        hc = start(&model);
        CHECK(seen.net != NULL && memcmp(tendril_net_mac(seen.net), model.mac, 6) == 0);
        CHECK(model_net_rndis_requests(&model, query, MODEL_NET_OID_CURRENT_ADDRESS) == 1);
        finish(hc);
    }
    model_net_init(&model, MODEL_NET_RNDIS, 0, HIGH);
    inject_rndis(
        &model, query, MODEL_NET_OID_PERMANENT_ADDRESS, MODEL_NET_FAULT_STATUS,
        MODEL_NET_RNDIS_NOT_SUPPORTED, 0
    );
    inject_rndis(
        &model, query, MODEL_NET_OID_CURRENT_ADDRESS, MODEL_NET_FAULT_STATUS,
        MODEL_NET_RNDIS_NOT_SUPPORTED, 0
    );
    CHECK(plug_count(&model) == 0);
    CHECK(glue_logged("reading the station address"));
    model_net_init(&model, MODEL_NET_RNDIS, 0, HIGH);
    model.mac[0] = 0x01;
    CHECK(plug_count(&model) == 0);
    size_t late = rndis_plug_with(
        query, MODEL_NET_OID_PERMANENT_ADDRESS, MODEL_NET_FAULT_PENDING, 0
    );
    CHECK(late == 1);

    // The largest frame.
    static const struct {
        uint32_t frame_size;
        int action;
        size_t want;
    } frames[] = {
        { 3000, 0, 2046 }, { 10, 0, 64 }, { 1500, MODEL_NET_FAULT_STATUS, 1514 }
    };
    for (size_t i = 0; i < sizeof(frames) / sizeof(frames[0]); i++) {
        model_net_init(&model, MODEL_NET_RNDIS, 0, HIGH);
        model.frame_size = frames[i].frame_size;
        if (frames[i].action != 0) {
            inject_rndis(
                &model, query, MODEL_NET_OID_MAXIMUM_FRAME_SIZE, frames[i].action,
                MODEL_NET_RNDIS_FAILURE, 0
            );
        }
        hc = start(&model);
        CHECK(seen.net != NULL && tendril_net_max_frame(seen.net) == frames[i].want);
        finish(hc);
    }

    // The multicast list's size.
    model_net_init(&model, MODEL_NET_RNDIS, 0, HIGH);
    model.list_size = 100;
    hc = start(&model);
    CHECK(seen.net != NULL && tendril_net_multicast_filters(seen.net) == 64);
    finish(hc);
    model_net_init(&model, MODEL_NET_RNDIS, 0, HIGH);
    inject_rndis(
        &model, query, MODEL_NET_OID_MAXIMUM_LIST_SIZE, MODEL_NET_FAULT_STATUS,
        MODEL_NET_RNDIS_NOT_SUPPORTED, 0
    );
    hc = start(&model);
    if (CHECK(seen.net != NULL)) {
        static const uint8_t addr[] = { 0x01, 0x00, 0x5e, 0, 0, 1 };
        int st;
        CHECK(tendril_net_multicast_filters(seen.net) == 0);
        CHECK(set_multicast(seen.net, addr, 1, &st) == TENDRIL_ERR_UNSUPPORTED);
    }
    finish(hc);

    // The link: down, with no speed asked for, then up; unknown, taken as up;
    // and its speed, saturated, or unknown.
    model_net_init(&model, MODEL_NET_RNDIS, 0, HIGH);
    model.media_up = false;
    model_net_link(&model, true, 0);
    hc = start(&model);
    CHECK(seen.links == 1 && !seen.up);
    CHECK(model_net_rndis_requests(&model, query, MODEL_NET_OID_LINK_SPEED) == 0);
    fake_hc_run(hc, 50);
    CHECK(seen.links == 2 && seen.up && seen.rx_bps == 0);
    finish(hc);
    model_net_init(&model, MODEL_NET_RNDIS, 0, HIGH);
    model.link_speed = 0xffffffff;
    inject_rndis(
        &model, query, MODEL_NET_OID_MEDIA_CONNECT_STATUS, MODEL_NET_FAULT_STATUS,
        MODEL_NET_RNDIS_NOT_SUPPORTED, 0
    );
    hc = start(&model);
    CHECK(seen.links == 1 && seen.up && seen.rx_bps == UINT32_MAX && seen.tx_bps == UINT32_MAX);
    finish(hc);
    model_net_init(&model, MODEL_NET_RNDIS, 0, HIGH);
    inject_rndis(
        &model, query, MODEL_NET_OID_LINK_SPEED, MODEL_NET_FAULT_STATUS,
        MODEL_NET_RNDIS_NOT_SUPPORTED, 0
    );
    hc = start(&model);
    CHECK(seen.links == 1 && seen.up && seen.rx_bps == 0);
    finish(hc);

    // The packet filter refused.
    model_net_init(&model, MODEL_NET_RNDIS, 0, HIGH);
    inject_rndis(
        &model, MODEL_NET_RNDIS_SET, MODEL_NET_OID_PACKET_FILTER, MODEL_NET_FAULT_STATUS,
        MODEL_NET_RNDIS_FAILURE, 0
    );
    CHECK(plug_count(&model) == 0);
    CHECK(glue_logged("setting the RNDIS packet filter"));

    // Unplugged while the function keeps setup waiting.
    model_net_init(&model, MODEL_NET_RNDIS, 0, HIGH);
    inject_rndis(&model, query, MODEL_NET_OID_MAXIMUM_FRAME_SIZE, MODEL_NET_FAULT_SILENT, 0, 0);
    memset(&seen, 0, sizeof(struct seen));
    hc = fake_hc_add(1);
    fake_hc_plug(hc, 1, &model.device);
    fake_hc_run(hc, 1000);
    fake_hc_plug(hc, 1, NULL);
    fake_hc_run(hc, 1000);
    CHECK(seen.attaches == 0 && fake_hc_settle(hc, SETTLE_MS));
    finish(hc);
}

// Filters and multicast lists, kept and set again after a reset that lost
// them.
static void rndis_filters(void) {
    static const uint8_t addrs[33 * 6] = { 0x01, 0x00, 0x5e, 0, 0, 1, 0x01, 0x00, 0x5e, 0, 0, 2 };
    model_net_init(&model, MODEL_NET_RNDIS, 0, HIGH);
    struct tendril_hc *hc = start(&model);
    struct tendril_net *net = seen.net;
    if (!CHECK(net != NULL)) {
        finish(hc);
        return;
    }
    int st;
    CHECK(set_filter(net, 0x1f, &st) == TENDRIL_OK);
    CHECK(set_multicast(net, addrs, 0, &op_status) == TENDRIL_OK);
    fake_hc_run(hc, 20);
    CHECK(st == TENDRIL_OK && op_status == TENDRIL_OK);
    CHECK(model.filter == 0x2f && model.mc_count == 0);
    CHECK(set_multicast(net, addrs, 2, &st) == TENDRIL_OK);
    fake_hc_run(hc, 20);
    CHECK(st == TENDRIL_OK && model.mc_count == 2);
    CHECK(set_multicast(net, addrs, 33, &st) == TENDRIL_ERR_INVALID);
    CHECK(set_multicast(net, NULL, 1, &st) == TENDRIL_ERR_INVALID);
    // A refused filter is not kept.
    inject_rndis(
        &model, MODEL_NET_RNDIS_SET, MODEL_NET_OID_PACKET_FILTER, MODEL_NET_FAULT_STATUS,
        MODEL_NET_RNDIS_FAILURE, 1
    );
    CHECK(set_filter(net, TENDRIL_NET_FILTER_DIRECTED, &st) == TENDRIL_OK);
    fake_hc_run(hc, 20);
    CHECK(st == TENDRIL_ERR_IO);
    // Out of memory.
    glue_fail_alloc(1);
    CHECK(set_filter(net, TENDRIL_NET_FILTER_DIRECTED, &st) == TENDRIL_ERR_NO_MEMORY);
    glue_fail_alloc(2);
    CHECK(set_multicast(net, addrs, 1, &st) == TENDRIL_ERR_NO_MEMORY);
    glue_fail_alloc(0);

    // The function loses its state: its next keepalive fails, the reset that
    // follows says the filters went, and they are set again.
    model_net_lose_state(&model, 0);
    fake_hc_run(hc, 100);
    CHECK(model.lost && model.filter == 0);
    fake_hc_run(hc, 6000);
    CHECK(model.rndis_resets == 1 && !model.lost);
    CHECK(model.filter == 0x2f && model.mc_count == 2);
    CHECK(memcmp(model.mc, addrs, 12) == 0);
    finish(hc);
}

// Runs an RNDIS adapter for 15 seconds, its keepalive and reset spoilt by
// `faults`; how many resets it asked for.
static size_t keepalive_story(const struct model_net_fault *faults, size_t count, bool lose) {
    model_net_init(&model, MODEL_NET_RNDIS, 0, HIGH);
    for (size_t i = 0; i < count; i++) {
        model_net_fault(&model, &faults[i]);
    }
    if (lose) {
        model_net_lose_state(&model, 0);
    }
    struct tendril_hc *hc = start(&model);
    CHECK(seen.attaches == 1);
    fake_hc_run(hc, 15000);
    CHECK(model.keepalives >= 1);
    size_t resets = model.rndis_resets;
    finish(hc);
    return resets;
}

static void rndis_keepalive(void) {
    // The device's own keepalives, answered; two in a row get one answer.
    model_net_init(&model, MODEL_NET_RNDIS, 0, HIGH);
    model_net_rndis_keepalive(&model, 0x1234, 10);
    struct tendril_hc *hc = start(&model);
    fake_hc_run(hc, 100);
    CHECK(model.keepalive_replies == 1 && model.keepalive_reply_id == 0x1234);
    model_net_rndis_keepalive(&model, 0x2001, 0);
    model_net_rndis_keepalive(&model, 0x2002, 0);
    fake_hc_run(hc, 100);
    CHECK(model.keepalive_replies == 2 && model.keepalive_reply_id == 0x2002);
    // No memory for the answer: the keepalive goes unanswered.
    model_net_rndis_keepalive(&model, 0x3003, 0);
    glue_fail_alloc(1);
    fake_hc_run(hc, 100);
    glue_fail_alloc(0);
    CHECK(model.keepalive_replies == 2);
    finish(hc);

    // A keepalive unanswered, refused, or failed is followed by a reset.
    uint32_t ka = MODEL_NET_RNDIS_KEEPALIVE;
    struct model_net_fault silent = { MODEL_NET_ON_RNDIS, ka, 0, MODEL_NET_FAULT_SILENT, 0, 0, 1 };
    CHECK(keepalive_story(&silent, 1, false) == 1);
    struct model_net_fault stall = { MODEL_NET_ON_RNDIS, ka, 0, MODEL_NET_FAULT_STALL, 0, 0, 1 };
    CHECK(keepalive_story(&stall, 1, false) >= 1);
    struct model_net_fault failed = {
        MODEL_NET_ON_RNDIS, ka, 0, MODEL_NET_FAULT_STATUS, MODEL_NET_RNDIS_FAILURE, 0, 1
    };
    CHECK(keepalive_story(&failed, 1, false) == 1);
    CHECK(model.filter_sets == 1);

    // The reset itself failing, or going unanswered.
    uint32_t reset = MODEL_NET_RNDIS_RESET;
    struct model_net_fault reset_failed = {
        MODEL_NET_ON_RNDIS, reset, 0, MODEL_NET_FAULT_STATUS, MODEL_NET_RNDIS_FAILURE, 0, 0
    };
    CHECK(keepalive_story(&reset_failed, 1, true) >= 1);
    CHECK(glue_logged("RNDIS reset failed"));
    struct model_net_fault reset_silent = {
        MODEL_NET_ON_RNDIS, reset, 0, MODEL_NET_FAULT_SILENT, 0, 0, 0
    };
    CHECK(keepalive_story(&reset_silent, 1, true) >= 1);

    // The filters refused after the reset.
    struct model_net_fault refill = {
        MODEL_NET_ON_RNDIS, MODEL_NET_RNDIS_SET, MODEL_NET_OID_PACKET_FILTER,
        MODEL_NET_FAULT_STATUS, MODEL_NET_RNDIS_FAILURE, 1,
        1
    };
    CHECK(keepalive_story(&refill, 1, true) == 1);
    CHECK(glue_logged("restoring the RNDIS filters"));

    // Unplugged while the reset goes unanswered.
    model_net_init(&model, MODEL_NET_RNDIS, 0, HIGH);
    model_net_fault(&model, &reset_silent);
    model_net_lose_state(&model, 0);
    hc = start(&model);
    fake_hc_run(hc, 6000);
    CHECK(model.rndis_resets == 1);
    fake_hc_plug(hc, 1, NULL);
    fake_hc_run(hc, 500);
    CHECK(seen.detaches == 1);
    finish(hc);
}

// No memory for the keepalive, the reset after it fails, or the filters set
// again after the reset, each allocation failing in turn: a keepalive op, a
// reset op, then the filter's and the list's, each with its message.
static void rndis_reset_memory(void) {
    static const uint8_t addrs[] = { 0x01, 0x00, 0x5e, 0, 0, 1, 0x01, 0x00, 0x5e, 0, 0, 2 };
    for (size_t n = 1; n <= 8; n++) {
        model_net_init(&model, MODEL_NET_RNDIS, 0, HIGH);
        struct tendril_hc *hc = start(&model);
        if (seen.net != NULL) {
            CHECK(set_multicast(seen.net, addrs, 2, &op_status) == TENDRIL_OK);
        }
        fake_hc_run(hc, 20);
        model_net_lose_state(&model, 0);
        fake_hc_run(hc, 20);
        glue_fail_alloc(n);
        fake_hc_run(hc, 6000);
        glue_fail_alloc(0);
        if (n <= 2) {
            CHECK(model.keepalives == 0);
        } else if (n <= 4) {
            CHECK(model.keepalives == 1 && model.rndis_resets == 0);
        } else {
            CHECK(model.rndis_resets == 1);
            CHECK(n <= 6 || model.filter == NDIS_DEFAULT);
            CHECK(n >= 7 || model.mc_count == 2);
        }
        finish(hc);
    }
    CHECK(glue_logged("RNDIS reset failed") && glue_logged("restoring the RNDIS filters"));
}

// Messages the device sends unasked, good and malformed, and its halt.
static void rndis_messages(void) {
    model_net_init(&model, MODEL_NET_RNDIS, 0, HIGH);
    static const uint8_t tiny[] = { 7, 0, 0, 0, 4, 0, 0, 0 };
    model_net_rndis_message(&model, tiny, sizeof(tiny), 5);
    static const uint8_t overlong[20] = { 7, 0, 0, 0, 200, 0, 0, 0, 0x0c, 0, 0x01, 0x40 };
    model_net_rndis_message(&model, overlong, sizeof(overlong), 0);
    static const uint8_t truncated[] = { 7, 0, 0, 0, 12, 0, 0, 0, 0x0c, 0, 0x01, 0x40 };
    model_net_rndis_message(&model, truncated, sizeof(truncated), 0);
    static const uint8_t unknown[12] = { 0x99, 0, 0, 0, 12, 0, 0, 0 };
    model_net_rndis_message(&model, unknown, sizeof(unknown), 0);
    static const uint8_t stray[24] = { 4, 0, 0, 0x80, 24, 0, 0, 0, 0x55, 0x55 };
    model_net_rndis_message(&model, stray, sizeof(stray), 0);
    static const uint8_t empty[] = { 0 };
    model_net_notify(&model, empty, 0, 0);
    model_net_rndis_status(&model, MODEL_NET_RNDIS_MEDIA_DISCONNECT, 0);
    for (size_t i = 0; i < 10; i++) {
        model_net_link(&model, i % 2 == 0, 5);
    }
    // More messages at once than one notification has read.
    for (size_t i = 0; i < 10; i++) {
        model_net_link(&model, i % 2 == 0, 0);
    }
    // The halt, and messages and a frame after it, which find the adapter
    // stopped.
    model_net_rndis_halt(&model, 50);
    model_net_link(&model, true, 0);
    model_net_link(&model, false, 10);
    static uint8_t frame[60];
    make_frame(frame, sizeof(frame), 1);
    model_net_receive(&model, frame, sizeof(frame), 600);
    struct tendril_hc *hc = start(&model);
    struct tendril_net *net = seen.net;
    if (!CHECK(net != NULL)) {
        finish(hc);
        return;
    }
    fake_hc_run(hc, 100);
    CHECK(seen.links == 22 && !seen.up);
    fake_hc_run(hc, 100);
    CHECK(glue_logged("the RNDIS device halted"));
    fake_hc_run(hc, 6000);
    CHECK(seen.links == 22 && seen.frames == 0 && model.rx_count == 0);
    CHECK(model.keepalives == 0);
    int st;
    CHECK(queue_frame(net, frame, sizeof(frame)) == TENDRIL_ERR_NO_DEVICE);
    CHECK(set_filter(net, TENDRIL_NET_FILTER_DIRECTED, &st) == TENDRIL_ERR_NO_DEVICE);
    CHECK(set_multicast(net, frame, 1, &st) == TENDRIL_ERR_NO_DEVICE);
    fake_hc_plug(hc, 1, NULL);
    fake_hc_run(hc, 100);
    CHECK(seen.detaches == 1);
    finish(hc);
}

// Plugs an RNDIS adapter that receives in one transfer frames of `lens`
// malformed with `bads`, then a good one alone; how many of the first it
// delivered.
static size_t rndis_story(const size_t *lens, const int *bads, size_t count) {
    static uint8_t frame[FRAME_ROOM];
    model_net_init(&model, MODEL_NET_RNDIS, MODEL_NET_NO_INTERRUPT, HIGH);
    model.rx_batch = count;
    for (size_t i = 0; i < count; i++) {
        model.rx_bad = bads[i];
        make_frame(frame, lens[i], (uint8_t)i);
        model_net_receive(&model, frame, lens[i], 0);
    }
    model.rx_bad = MODEL_NET_BAD_NONE;
    make_frame(frame, 60, 0xee);
    model_net_receive(&model, frame, 60, 1);
    struct tendril_hc *hc = start(&model);
    fake_hc_run(hc, 30);
    size_t n = seen.frames;
    CHECK(n >= 1 && n <= MAX_SEEN && seen.seeds[n - 1] == 0xee);
    finish(hc);
    return n - 1;
}

static void rndis_receive(void) {
    static const size_t two[] = { 60, 70 };
    static const int good[2] = { 0 };
    CHECK(rndis_story(two, good, 2) == 2);
    static const size_t odd[] = { 10, 2047, 2046, 14 };
    static const int good4[4] = { 0 };
    CHECK(rndis_story(odd, good4, 1) == 0);
    CHECK(rndis_story(odd + 1, good4, 1) == 0);
    CHECK(rndis_story(odd + 2, good4, 2) == 2);
    static const int bad[] = {
        MODEL_NET_BAD_TYPE, MODEL_NET_BAD_MSG_SHORT, MODEL_NET_BAD_MSG_LONG,
        MODEL_NET_BAD_DATA_ALIGN, MODEL_NET_BAD_DATA_OFFSET, MODEL_NET_BAD_DATA_LENGTH
    };
    for (size_t i = 0; i < sizeof(bad) / sizeof(int); i++) {
        // A malformed message ends the transfer.
        int first[] = { bad[i], 0 };
        int second[] = { 0, bad[i] };
        CHECK(rndis_story(two, first, 2) == 0);
        CHECK(rndis_story(two, second, 2) == 1);
    }
}

// The RNDIS adapter suspended and resumed: keepalives go on after.
static void rndis_suspend(void) {
    model_net_init(&model, MODEL_NET_RNDIS, 0, HIGH);
    struct tendril_hc *hc = start(&model);
    struct tendril_net *net = seen.net;
    if (!CHECK(net != NULL)) {
        finish(hc);
        return;
    }
    struct tendril_device *dev = tendril_net_device(net);
    int st = -1;
    CHECK(tendril_device_suspend(dev, false, on_op, &st) == TENDRIL_OK);
    fake_hc_run(hc, 100);
    CHECK(st == TENDRIL_OK);
    CHECK(set_filter(net, TENDRIL_NET_FILTER_DIRECTED, &op_status) == TENDRIL_OK);
    fake_hc_run(hc, 7000);
    size_t keepalives = model.keepalives;
    CHECK(op_status == -1);
    st = -1;
    CHECK(tendril_device_resume(dev, on_op, &st) == TENDRIL_OK);
    fake_hc_run(hc, 100);
    CHECK(st == TENDRIL_OK && op_status == TENDRIL_OK && model.filter == 0x01);
    fake_hc_run(hc, 6000);
    CHECK(model.keepalives > keepalives);
    finish(hc);
}

// Plugs an adapter of `kind` and `layout` in, with allocation `n` from the
// plug on failing, and uses it: everything is given back.
static void alloc_run(int kind, uint32_t layout, size_t n) {
    static uint8_t frame[60];
    make_frame(frame, sizeof(frame), 7);
    model_net_init(&model, kind, layout, HIGH);
    model_net_link(&model, true, 0);
    model_net_receive(&model, frame, sizeof(frame), 0);
    memset(&seen, 0, sizeof(struct seen));
    tendril_net_register(&callbacks);
    struct tendril_hc *hc = fake_hc_add(1);
    if (!CHECK(hc != NULL)) {
        return;
    }
    glue_fail_alloc(n);
    size_t before = glue_allocations();
    fake_hc_plug(hc, 1, &model.device);
    fake_hc_settle(hc, SETTLE_MS);
    if (seen.net != NULL) {
        (void)queue_frame(seen.net, frame, sizeof(frame));
        (void)set_filter(seen.net, TENDRIL_NET_FILTER_BROADCAST, &op_status);
    }
    fake_hc_run(hc, 100);
    glue_fail_alloc(0);
    alloc_count = glue_allocations() - before;
    fake_hc_remove(hc);
    CHECK(glue_outstanding() == 0);
    CHECK(seen.attaches == seen.detaches);
}

// Each allocation of a run that fails none, failed in turn, from the device's
// enumeration to its removal.
static void alloc_sweep(int kind, uint32_t layout) {
    alloc_run(kind, layout, 0);
    size_t count = alloc_count;
    CHECK(count != 0 && seen.attaches == 1);
    for (size_t n = 1; n <= count; n++) {
        alloc_run(kind, layout, n);
    }
}

static void alloc_ecm(void) {
    alloc_sweep(MODEL_NET_ECM, 0);
}

static void alloc_ncm(void) {
    alloc_sweep(MODEL_NET_NCM, 0);
}

static void alloc_rndis(void) {
    alloc_sweep(MODEL_NET_RNDIS, 0);
}

// With the data interface's setting to select, which may fail at once.
static void alloc_rndis_alt(void) {
    alloc_sweep(MODEL_NET_RNDIS, MODEL_NET_DATA_ALT1);
}

// Each kind run as the seeds program runs it, its answers recorded, then the
// tape replayed by a stream, which must take every answer.
static void exercise(void) {
    static uint8_t tape_data[1 << 16];
    static uint8_t input[(1 << 16) + 512];
    static uint8_t frame[60];
    make_frame(frame, sizeof(frame), 1);
    static const int kinds[] = { MODEL_NET_ECM, MODEL_NET_NCM, MODEL_NET_RNDIS };
    exercise_register();
    for (size_t k = 0; k < sizeof(kinds) / sizeof(int); k++) {
        struct model_tape tape = { tape_data, sizeof(tape_data), 0, false, false, 0 };
        model_net_init(&model, kinds[k], 0, HIGH);
        model_net_link(&model, true, 0);
        model.rx_batch = 2;
        model_net_receive(&model, frame, sizeof(frame), 0);
        model_net_receive(&model, frame, sizeof(frame), 0);
        model.device.tape = &tape;
        exercise_device(&model.device);
        CHECK(!tape.full && tape.size != 0);
        CHECK(model.sent_count == 2 && model.rx_frames == 2);
        size_t size = model_stream_head(
            input, sizeof(input), HIGH, model.device_desc, model.config
        );
        CHECK(size != 0 && size + tape.size <= sizeof(input));
        memcpy(input + size, tape.data, tape.size);
        model_stream_init(&stream, input, size + tape.size);
        exercise_device(&stream.device);
        CHECK(stream.pos == stream.size);
    }
}

static const struct check_case cases[] = {
    { "ecm_attach", ecm_attach },
    { "ecm_receive", ecm_receive },
    { "ecm_send", ecm_send },
    { "send_limits", send_limits },
    { "ecm_mac", ecm_mac },
    { "ecm_layouts", ecm_layouts },
    { "ecm_silent_link", ecm_silent_link },
    { "quirk_rows", quirk_rows },
    { "notifications", notifications },
    { "rx_errors", rx_errors },
    { "tx_errors", tx_errors },
    { "unplug_mid_send", unplug_mid_send },
    { "controller_failure", controller_failure },
    { "dead_controller", dead_controller },
    { "setup_removed", setup_removed },
    { "device_reset", device_reset },
    { "suspend_resume", suspend_resume },
    { "ecm_filters", ecm_filters },
    { "ncm_attach", ncm_attach },
    { "ncm_receive", ncm_receive },
    { "ncm_setup", ncm_setup },
    { "huawei", huawei },
    { "rndis_attach", rndis_attach },
    { "rndis_classes", rndis_classes },
    { "rndis_unplug_setup", rndis_unplug_setup },
    { "rndis_init", rndis_init },
    { "rndis_queries", rndis_queries },
    { "rndis_filters", rndis_filters },
    { "rndis_keepalive", rndis_keepalive },
    { "rndis_reset_memory", rndis_reset_memory },
    { "rndis_messages", rndis_messages },
    { "rndis_receive", rndis_receive },
    { "rndis_suspend", rndis_suspend },
    { "alloc_ecm", alloc_ecm },
    { "alloc_ncm", alloc_ncm },
    { "alloc_rndis", alloc_rndis },
    { "alloc_rndis_alt", alloc_rndis_alt },
    { "exercise", exercise }
};

int main(int argc, char **argv) {
    return check_main(argc, argv, cases, sizeof(cases) / sizeof(struct check_case));
}
