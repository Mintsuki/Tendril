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

// The EHCI driver's isochronous transfers over an emulated controller: iTDs
// for a high-speed device, siTDs for a full-speed one behind a hub's TT.

#include <stdalign.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <tendril/spec.h>
#include <tendril/tendril.h>
#include <host/check.h>
#include <host/emu_ehci.h>
#include <host/glue.h>
#include <host/model.h>

// The bus addresses the glue gives each case (see glue_iommu()).
#define IOMMU GLUE_IOMMU_MIXED

#define NEVER (-1)
#define PACKETS 64

static struct emu_ehci emu;
static struct model_hub hub;
static struct emu_ehci_dev hs;
static struct emu_ehci_dev fs;
static struct emu_ehci_dev fs2;
static alignas(4096) uint8_t big[4][PACKETS * 3072];

struct iso {
    struct tendril_transfer xfer;
    struct tendril_iso_packet packets[PACKETS];
    bool done;
};

static void iso_done(struct tendril_transfer *xfer) {
    struct iso *x = xfer->context;
    x->done = true;
}

static bool iso_finished(void *ctx) {
    return ((const struct iso *)ctx)->done;
}

// `count` packets of `length` bytes, as soon as possible or from `start`.
static int iso_submit_lengths(
    struct iso *x,
    struct tendril_endpoint *ep,
    uint8_t *buf,
    size_t count,
    const size_t *lengths
) {
    tendril_transfer_init(&x->xfer, ep);
    x->xfer.buffer = buf;
    x->xfer.num_iso_packets = count;
    x->xfer.iso_packets = x->packets;
    x->xfer.flags = TENDRIL_XFER_ISO_ASAP;
    x->xfer.callback = iso_done;
    x->xfer.context = x;
    for (size_t i = 0; i < count; i++) {
        x->packets[i].length = lengths[i];
        x->xfer.length += lengths[i];
    }
    x->done = false;
    return tendril_transfer_submit(&x->xfer);
}

static int iso_submit(
    struct iso *x,
    struct tendril_endpoint *ep,
    uint8_t *buf,
    size_t count,
    size_t length,
    bool asap,
    uint32_t start
) {
    tendril_transfer_init(&x->xfer, ep);
    x->xfer.buffer = buf;
    x->xfer.length = count * length;
    x->xfer.num_iso_packets = count;
    x->xfer.iso_packets = x->packets;
    x->xfer.flags = asap ? TENDRIL_XFER_ISO_ASAP : 0;
    x->xfer.start_frame = start;
    x->xfer.callback = iso_done;
    x->xfer.context = x;
    for (size_t i = 0; i < count; i++) {
        x->packets[i].length = length;
    }
    x->done = false;
    return tendril_transfer_submit(&x->xfer);
}

// The transfer's status, or NEVER where it did not end, after cancelling it.
static int iso_wait(struct tendril_hc *hc, struct iso *x) {
    if (emu_ehci_run_until(&emu, hc, iso_finished, x, 3000)) {
        return x->xfer.status;
    }
    tendril_transfer_cancel(&x->xfer);
    if (!emu_ehci_run_until(&emu, hc, iso_finished, x, 1000)) {
        fprintf(stderr, "an isochronous transfer never ended\n");
        abort();
    }
    return NEVER;
}

// Packets all done, with `actual` bytes each.
static bool packets_ok(const struct iso *x, size_t count, size_t actual) {
    for (size_t i = 0; i < count; i++) {
        if (x->packets[i].status != TENDRIL_OK || x->packets[i].actual != actual) {
            return false;
        }
    }
    return true;
}

static size_t packets_with(const struct iso *x, size_t count, int status) {
    size_t n = 0;
    for (size_t i = 0; i < count; i++) {
        n += x->packets[i].status == status ? 1 : 0;
    }
    return n;
}

struct op {
    bool done;
    int status;
};

static void op_done(void *ctx, int status) {
    struct op *op = ctx;
    op->done = true;
    op->status = status;
}

static bool op_finished(void *ctx) {
    return ((const struct op *)ctx)->done;
}

// Puts interface 0 of `d` in alternate setting 1, where its endpoints are.
static bool set_alt(struct tendril_hc *hc, struct tendril_device *d, uint8_t alt) {
    struct tendril_interface *intf = d != NULL ? tendril_device_find_interface(d, 0) : NULL;
    if (intf == NULL) {
        return false;
    }
    struct op op = { false, 0 };
    if (tendril_interface_set_alt(intf, alt, op_done, &op) != TENDRIL_OK) {
        return false;
    }
    return emu_ehci_run_until(&emu, hc, op_finished, &op, 2000) && op.status == TENDRIL_OK;
}

static struct tendril_endpoint *endpoint(struct tendril_device *d, uint8_t address) {
    struct tendril_interface *intf = d != NULL ? tendril_device_find_interface(d, 0) : NULL;
    for (size_t e = 0; intf != NULL && e < tendril_interface_num_endpoints(intf); e++) {
        struct tendril_endpoint *ep = tendril_interface_endpoint(intf, e);
        if (tendril_endpoint_address(ep) == address) {
            return ep;
        }
    }
    return NULL;
}

static struct emu_ehci_endpoint *model_ep(struct emu_ehci_dev *d, uint8_t address) {
    for (size_t i = 0; i < d->num_endpoints; i++) {
        if (d->endpoints[i].address == address) {
            return &d->endpoints[i];
        }
    }
    return NULL;
}

static void finish(struct tendril_hc *hc) {
    if (hc == NULL) {
        return;
    }
    CHECK(emu.violations == 0);
    CHECK(emu.misroutes == 0);
    emu_ehci_remove(&emu, hc);
}

// The high-speed device on root port 2, its isochronous endpoints in alternate
// setting 1: every microframe, three packets of 1024 a microframe, every other
// microframe, every fourth, and every other frame.
static void hs_device(void) {
    emu_ehci_dev_init(&hs, TENDRIL_SPEED_HIGH);
    emu_ehci_dev_add(&hs, 0, 1, 0x81, TENDRIL_ENDPOINT_XFER_ISOC, 1024, 1);
    emu_ehci_dev_add(&hs, 0, 1, 0x02, TENDRIL_ENDPOINT_XFER_ISOC, 0x1400, 1);
    emu_ehci_dev_add(&hs, 0, 1, 0x83, TENDRIL_ENDPOINT_XFER_ISOC, 512, 2);
    emu_ehci_dev_add(&hs, 0, 1, 0x84, TENDRIL_ENDPOINT_XFER_ISOC, 256, 3);
    emu_ehci_dev_add(&hs, 0, 1, 0x05, TENDRIL_ENDPOINT_XFER_ISOC, 256, 5);
}

static struct tendril_hc *start_hs(void) {
    emu_ehci_init(&emu, 2);
    hs_device();
    emu_ehci_plug(&emu, 2, &hs.device);
    struct tendril_hc *hc = emu_ehci_add(&emu, false, false, 0, NULL);
    CHECK(hc != NULL);
    if (hc == NULL) {
        return NULL;
    }
    CHECK(emu_ehci_settle(&emu, hc, 5000));
    CHECK(set_alt(hc, tendril_hc_port_device(hc, 2), 1));
    return hc;
}

static void hs_transfers(void) {
    struct tendril_hc *hc = start_hs();
    struct tendril_device *d = hc != NULL ? tendril_hc_port_device(hc, 2) : NULL;
    if (d != NULL) {
        static const struct {
            uint8_t address;
            size_t length;
        } eps[] = { { 0x81, 1024 }, { 0x02, 3072 }, { 0x83, 512 }, { 0x84, 256 }, { 0x05, 200 } };
        for (size_t i = 0; i < sizeof(eps) / sizeof(eps[0]); i++) {
            struct tendril_endpoint *ep = endpoint(d, eps[i].address);
            static struct iso x;
            CHECK(ep != NULL);
            if (ep == NULL) {
                continue;
            }
            CHECK(iso_submit(&x, ep, big[0], 20, eps[i].length, true, 0) == TENDRIL_OK);
            CHECK(iso_wait(hc, &x) == TENDRIL_OK && packets_ok(&x, 20, eps[i].length));
            CHECK(x.xfer.actual == 20 * eps[i].length);
            // Short packets in.
            struct emu_ehci_endpoint *m = model_ep(&hs, eps[i].address);
            m->give = 100;
            CHECK(iso_submit(&x, ep, big[0], 9, eps[i].length, true, 0) == TENDRIL_OK);
            bool in = (eps[i].address & 0x80) != 0;
            CHECK(iso_wait(hc, &x) == TENDRIL_OK);
            CHECK(packets_ok(&x, 9, in ? 100 : eps[i].length));
            // Nothing to give: empty packets.
            m->ready = 0;
            CHECK(iso_submit(&x, ep, big[0], 3, eps[i].length, true, 0) == TENDRIL_OK);
            CHECK(iso_wait(hc, &x) == TENDRIL_OK && packets_ok(&x, 3, in ? 0 : eps[i].length));
            m->ready = SIZE_MAX;
        }
    }
    finish(hc);
}

// Transfers queued back to back, and at frames of their own.
static void hs_scheduling(void) {
    struct tendril_hc *hc = start_hs();
    struct tendril_device *d = hc != NULL ? tendril_hc_port_device(hc, 2) : NULL;
    struct tendril_endpoint *ep = endpoint(d, 0x84);
    if (ep != NULL) {
        static struct iso x[3];
        for (size_t i = 0; i < 3; i++) {
            CHECK(iso_submit(&x[i], ep, big[i], 16, 256, true, 0) == TENDRIL_OK);
        }
        for (size_t i = 0; i < 3; i++) {
            CHECK(iso_wait(hc, &x[i]) == TENDRIL_OK && packets_ok(&x[i], 16, 256));
        }
        CHECK(x[1].xfer.start_frame == x[0].xfer.start_frame + 8);
        CHECK(x[2].xfer.start_frame == x[1].xfer.start_frame + 8);
        uint32_t now = tendril_hc_frame_number(hc);
        CHECK(iso_submit(&x[0], ep, big[0], 4, 256, false, now + 10) == TENDRIL_OK);
        CHECK(iso_wait(hc, &x[0]) == TENDRIL_OK && x[0].xfer.start_frame == now + 10);
        now = tendril_hc_frame_number(hc);
        CHECK(iso_submit(&x[0], ep, big[0], 4, 256, false, now) == TENDRIL_ERR_MISSED);
        CHECK(iso_submit(&x[0], ep, big[0], 4, 256, false, now + 1023) == TENDRIL_ERR_MISSED);
        CHECK(iso_submit(&x[0], ep, big[0], 4, 256, false, now - 100) == TENDRIL_ERR_MISSED);
        // A later transfer scheduled before one queued as soon as possible.
        CHECK(iso_submit(&x[0], ep, big[0], 4, 256, false, now + 100) == TENDRIL_OK);
        CHECK(iso_submit(&x[1], ep, big[1], 4, 256, false, now + 20) == TENDRIL_OK);
        CHECK(iso_submit(&x[2], ep, big[2], 4, 256, true, 0) == TENDRIL_OK);
        CHECK(iso_wait(hc, &x[1]) == TENDRIL_OK);
        CHECK(iso_wait(hc, &x[0]) == TENDRIL_OK);
        CHECK(iso_wait(hc, &x[2]) == TENDRIL_OK && x[2].xfer.start_frame == now + 102);
    }
    finish(hc);
}

static void hs_errors(void) {
    struct tendril_hc *hc = start_hs();
    struct tendril_device *d = hc != NULL ? tendril_hc_port_device(hc, 2) : NULL;
    struct tendril_endpoint *ep = endpoint(d, 0x81);
    if (ep != NULL) {
        static const struct {
            int kind;
            int status;
        } faults[] = {
            { EMU_EHCI_FAULT_XACT, TENDRIL_ERR_IO },
            { EMU_EHCI_FAULT_BABBLE, TENDRIL_ERR_BABBLE },
            { EMU_EHCI_FAULT_DBE, TENDRIL_ERR_OVERRUN },
            { EMU_EHCI_FAULT_MMF, TENDRIL_ERR_MISSED }
        };
        for (size_t i = 0; i < sizeof(faults) / sizeof(faults[0]); i++) {
            static struct iso x;
            emu_ehci_fault(&emu, &hs.device, 0x81, faults[i].kind, 2);
            CHECK(iso_submit(&x, ep, big[0], 16, 1024, true, 0) == TENDRIL_OK);
            CHECK(iso_wait(hc, &x) == TENDRIL_OK);
            CHECK(packets_with(&x, 16, faults[i].status) == 2);
            CHECK(packets_with(&x, 16, TENDRIL_OK) == 14);
        }
        // The model failing.
        struct emu_ehci_endpoint *m = model_ep(&hs, 0x81);
        m->fail = TENDRIL_ERR_IO;
        m->fail_count = 1;
        static struct iso x;
        CHECK(iso_submit(&x, ep, big[0], 8, 1024, true, 0) == TENDRIL_OK);
        CHECK(iso_wait(hc, &x) == TENDRIL_OK && packets_with(&x, 8, TENDRIL_ERR_IO) == 1);
    }
    finish(hc);
}

static void hs_cancel(void) {
    struct tendril_hc *hc = start_hs();
    struct tendril_device *d = hc != NULL ? tendril_hc_port_device(hc, 2) : NULL;
    struct tendril_endpoint *ep = endpoint(d, 0x83);
    if (ep != NULL) {
        static struct iso x[2];
        CHECK(iso_submit(&x[0], ep, big[0], PACKETS, 512, true, 0) == TENDRIL_OK);
        CHECK(iso_submit(&x[1], ep, big[1], PACKETS, 512, true, 0) == TENDRIL_OK);
        emu_ehci_run(&emu, hc, 8);
        tendril_transfer_cancel(&x[1].xfer);
        tendril_transfer_cancel(&x[0].xfer);
        CHECK(iso_wait(hc, &x[0]) == TENDRIL_ERR_CANCELLED);
        CHECK(iso_wait(hc, &x[1]) == TENDRIL_ERR_CANCELLED);
        size_t done = packets_with(&x[0], PACKETS, TENDRIL_OK);
        CHECK(done > 0 && done < PACKETS);
        CHECK(packets_with(&x[1], PACKETS, TENDRIL_OK) == 0);
        CHECK(iso_submit(&x[0], ep, big[0], 8, 512, true, 0) == TENDRIL_OK);
        CHECK(iso_wait(hc, &x[0]) == TENDRIL_OK);
        // Outstanding as the device goes.
        CHECK(iso_submit(&x[0], ep, big[0], PACKETS, 512, true, 0) == TENDRIL_OK);
        emu_ehci_run(&emu, hc, 3);
        emu_ehci_plug(&emu, 2, NULL);
        int st = iso_wait(hc, &x[0]);
        CHECK(st != TENDRIL_OK && st != NEVER);
    }
    finish(hc);
}

// The controller stops without a word, its registers reading as they did, with
// an isochronous transfer under way: the frame number standing still gives it
// away, and it is started again.
static void hs_silent_stop(void) {
    struct tendril_hc *hc = start_hs();
    struct tendril_device *d = hc != NULL ? tendril_hc_port_device(hc, 2) : NULL;
    struct tendril_endpoint *ep = endpoint(d, 0x83);
    if (ep != NULL) {
        static struct iso x;
        CHECK(iso_submit(&x, ep, big[0], PACKETS, 512, true, 0) == TENDRIL_OK);
        emu_ehci_run(&emu, hc, 3);
        emu_ehci_freeze(&emu);
        CHECK(iso_wait(hc, &x) == TENDRIL_ERR_NO_DEVICE);
        CHECK(glue_logged("frame number stopped"));
        CHECK(emu_ehci_settle(&emu, hc, 5000));
        CHECK(set_alt(hc, tendril_hc_port_device(hc, 2), 1));
        ep = endpoint(tendril_hc_port_device(hc, 2), 0x83);
        if (CHECK(ep != NULL)) {
            CHECK(iso_submit(&x, ep, big[0], 8, 512, true, 0) == TENDRIL_OK);
            CHECK(iso_wait(hc, &x) == TENDRIL_OK);
        }
    }
    finish(hc);
}

// A controller that writes back more than a packet's length.
static void long_itd(struct emu_ehci *e, int kind, uint32_t *desc, size_t index) {
    (void)e;
    if (kind == EMU_EHCI_WROTE_ITD) {
        desc[1 + index] |= (uint32_t)0xfff << 16;
    }
}

static void hs_long_write_back(void) {
    struct tendril_hc *hc = start_hs();
    struct tendril_device *d = hc != NULL ? tendril_hc_port_device(hc, 2) : NULL;
    struct tendril_endpoint *ep = endpoint(d, 0x84);
    if (ep != NULL) {
        static struct iso x;
        emu.write_hook = long_itd;
        CHECK(iso_submit(&x, ep, big[0], 8, 256, true, 0) == TENDRIL_OK);
        CHECK(iso_wait(hc, &x) == TENDRIL_OK && packets_ok(&x, 8, 256));
        CHECK(x.xfer.actual == 8 * 256);
        emu.write_hook = NULL;
    }
    finish(hc);
}

// The full-speed device behind the hub, with isochronous IN and OUT endpoints
// in alternate setting 1.
static void fs_device(struct emu_ehci_dev *d) {
    emu_ehci_dev_init(d, TENDRIL_SPEED_FULL);
    emu_ehci_dev_add(d, 0, 1, 0x81, TENDRIL_ENDPOINT_XFER_ISOC, 1023, 1);
    emu_ehci_dev_add(d, 0, 1, 0x02, TENDRIL_ENDPOINT_XFER_ISOC, 1023, 1);
    emu_ehci_dev_add(d, 0, 1, 0x83, TENDRIL_ENDPOINT_XFER_ISOC, 192, 2);
    emu_ehci_dev_add(d, 0, 1, 0x04, TENDRIL_ENDPOINT_XFER_ISOC, 64, 1);
}

// Whether start_fs() adds a 64-bit controller.
static bool wide;

static struct tendril_hc *start_fs(bool with_hs) {
    emu_ehci_init(&emu, 2);
    emu.ac64 = wide;
    model_hub_init(&hub, 4, TENDRIL_SPEED_HIGH);
    fs_device(&fs);
    fs_device(&fs2);
    model_hub_plug(&hub, 1, &fs.device);
    model_hub_plug(&hub, 2, &fs2.device);
    emu_ehci_plug(&emu, 1, &hub.device);
    if (with_hs) {
        hs_device();
        emu_ehci_plug(&emu, 2, &hs.device);
    }
    struct tendril_hc *hc = emu_ehci_add(&emu, false, false, 0, NULL);
    CHECK(hc != NULL);
    if (hc == NULL) {
        return NULL;
    }
    CHECK(emu_ehci_settle(&emu, hc, 10000));
    struct tendril_device *h = tendril_hc_port_device(hc, 1);
    CHECK(set_alt(hc, h != NULL ? tendril_device_child(h, 1) : NULL, 1));
    CHECK(set_alt(hc, h != NULL ? tendril_device_child(h, 2) : NULL, 1));
    if (with_hs) {
        CHECK(set_alt(hc, tendril_hc_port_device(hc, 2), 1));
    }
    return hc;
}

static struct tendril_device *fs_dev(struct tendril_hc *hc, uint8_t port) {
    struct tendril_device *h = tendril_hc_port_device(hc, 1);
    return h != NULL ? tendril_device_child(h, port) : NULL;
}

static void fs_transfers(void) {
    struct tendril_hc *hc = start_fs(false);
    struct tendril_device *d = hc != NULL ? fs_dev(hc, 1) : NULL;
    if (d != NULL) {
        static const struct {
            uint8_t address;
            size_t length;
            size_t give;
        } eps[] = {
            { 0x81, 1023, 1023 }, { 0x02, 1023, 0 }, { 0x83, 192, 100 }, { 0x04, 64, 0 },
            { 0x02, 100, 0 }
        };
        for (size_t i = 0; i < sizeof(eps) / sizeof(eps[0]); i++) {
            struct tendril_endpoint *ep = endpoint(d, eps[i].address);
            static struct iso x;
            CHECK(ep != NULL);
            if (ep == NULL) {
                continue;
            }
            model_ep(&fs, eps[i].address)->give = eps[i].give;
            CHECK(iso_submit(&x, ep, big[0] + 4000, 12, eps[i].length, true, 0) == TENDRIL_OK);
            bool in = (eps[i].address & 0x80) != 0;
            CHECK(iso_wait(hc, &x) == TENDRIL_OK);
            CHECK(packets_ok(&x, 12, in ? eps[i].give : eps[i].length));
        }
    }
    finish(hc);
}

static void fs_errors(void) {
    struct tendril_hc *hc = start_fs(false);
    struct tendril_device *d = hc != NULL ? fs_dev(hc, 1) : NULL;
    struct tendril_endpoint *in = endpoint(d, 0x83);
    struct tendril_endpoint *out = endpoint(d, 0x04);
    if (in != NULL && out != NULL) {
        static const struct {
            int kind;
            int status;
        } faults[] = {
            { EMU_EHCI_FAULT_XACT, TENDRIL_ERR_IO },
            { EMU_EHCI_FAULT_ERR, TENDRIL_ERR_IO },
            { EMU_EHCI_FAULT_BABBLE, TENDRIL_ERR_BABBLE },
            { EMU_EHCI_FAULT_DBE, TENDRIL_ERR_OVERRUN },
            { EMU_EHCI_FAULT_MMF, TENDRIL_ERR_MISSED }
        };
        for (size_t i = 0; i < sizeof(faults) / sizeof(faults[0]); i++) {
            static struct iso x;
            emu_ehci_fault(&emu, &fs.device, 0x83, faults[i].kind, 1);
            CHECK(iso_submit(&x, in, big[0], 6, 192, true, 0) == TENDRIL_OK);
            CHECK(iso_wait(hc, &x) == TENDRIL_OK);
            CHECK(packets_with(&x, 6, faults[i].status) == 1);
            if (faults[i].kind != EMU_EHCI_FAULT_MMF) {
                emu_ehci_fault(&emu, &fs.device, 0x04, faults[i].kind, 1);
                CHECK(iso_submit(&x, out, big[0], 6, 64, true, 0) == TENDRIL_OK);
                CHECK(iso_wait(hc, &x) == TENDRIL_OK);
                CHECK(packets_with(&x, 6, faults[i].status) == 1);
            }
        }
    }
    finish(hc);
}

// Packets of two devices on one TT in the same frames, with a high-speed
// device's beside them: those that no longer fit in the frame are dropped.
static void fs_shared_tt(void) {
    struct tendril_hc *hc = start_fs(true);
    struct tendril_device *a = hc != NULL ? fs_dev(hc, 1) : NULL;
    struct tendril_device *b = hc != NULL ? fs_dev(hc, 2) : NULL;
    struct tendril_device *h = hc != NULL ? tendril_hc_port_device(hc, 2) : NULL;
    struct tendril_endpoint *hs_ep = endpoint(h, 0x84);
    struct tendril_endpoint *b_in = endpoint(b, 0x81);
    struct tendril_endpoint *a_in = endpoint(a, 0x83);
    struct tendril_endpoint *a_out = endpoint(a, 0x04);
    if (hs_ep != NULL && a_in != NULL && b_in != NULL && a_out != NULL) {
        static struct iso x[4];
        uint32_t now = tendril_hc_frame_number(hc) + 20;
        CHECK(iso_submit(&x[0], hs_ep, big[0], 8, 256, false, now) == TENDRIL_OK);
        CHECK(iso_submit(&x[1], b_in, big[1], 8, 1023, false, now) == TENDRIL_OK);
        CHECK(iso_submit(&x[2], a_in, big[2], 4, 192, false, now) == TENDRIL_OK);
        CHECK(iso_submit(&x[3], a_out, big[3], 8, 64, false, now) == TENDRIL_OK);
        for (size_t i = 0; i < 4; i++) {
            CHECK(iso_wait(hc, &x[i]) == TENDRIL_OK);
        }
        CHECK(packets_with(&x[0], 8, TENDRIL_OK) == 8);
        CHECK(packets_with(&x[1], 8, TENDRIL_OK) == 8);
        CHECK(packets_with(&x[2], 4, TENDRIL_ERR_MISSED) == 4);
        CHECK(packets_with(&x[3], 8, TENDRIL_ERR_MISSED) == 8);
    }
    finish(hc);
}

// On a 64-bit controller: packets with nothing in them past the data, an iTD
// whose packets fill seven pages, and a transfer queued as soon as possible
// once the last one queued has had its frames.
static void hs_layouts(void) {
    emu_ehci_init(&emu, 2);
    emu.ac64 = true;
    hs_device();
    emu_ehci_plug(&emu, 2, &hs.device);
    struct tendril_hc *hc = emu_ehci_add(&emu, false, false, 0, NULL);
    CHECK(hc != NULL);
    if (hc == NULL) {
        return;
    }
    CHECK(emu_ehci_settle(&emu, hc, 5000));
    struct tendril_device *d = tendril_hc_port_device(hc, 2);
    CHECK(set_alt(hc, d, 1));
    struct tendril_endpoint *in = endpoint(d, 0x81);
    struct tendril_endpoint *out = endpoint(d, 0x02);
    struct tendril_endpoint *slow = endpoint(d, 0x84);
    if (in != NULL && out != NULL && slow != NULL) {
        static struct iso x[2];
        static const size_t lengths[] = { 1024, 0, 0, 0 };
        CHECK(iso_submit_lengths(&x[0], in, big[0], 4, lengths) == TENDRIL_OK);
        CHECK(iso_wait(hc, &x[0]) == TENDRIL_OK && x[0].packets[0].actual == 1024);
        CHECK(iso_submit(&x[0], out, big[0] + 100, 8, 3072, true, 0) == TENDRIL_OK);
        CHECK(iso_wait(hc, &x[0]) == TENDRIL_OK && packets_ok(&x[0], 8, 3072));
        uint32_t start = tendril_hc_frame_number(hc) + 5;
        CHECK(iso_submit(&x[0], slow, big[0], 4, 256, false, start) == TENDRIL_OK);
        uint32_t after = start + 2;
        while ((int32_t)(tendril_hc_frame_number(hc) - after) < 0) {
            emu_ehci_run(&emu, hc, 1);
        }
        CHECK(!x[0].done);
        CHECK(iso_submit(&x[1], slow, big[1], 4, 256, true, 0) == TENDRIL_OK);
        CHECK(x[1].xfer.start_frame == tendril_hc_frame_number(hc) + 4);
        CHECK(iso_wait(hc, &x[0]) == TENDRIL_OK && iso_wait(hc, &x[1]) == TENDRIL_OK);
        // Clearing a halt an isochronous endpoint cannot have.
        struct op op = { false, 0 };
        int st = tendril_endpoint_clear_halt(slow, op_done, &op);
        if (st == TENDRIL_OK) {
            CHECK(emu_ehci_run_until(&emu, hc, op_finished, &op, 1000));
        }
    }
    finish(hc);
}

// Allocations failing in turn as transfers of many descriptors are built, on a
// 64-bit controller, whose buffers need no bouncing: the transfer's state
// first, then its descriptor array, which hcd_ehci_bugs shows failing, then
// the descriptors.
static void iso_allocation_failures(void) {
    wide = true;
    struct tendril_hc *hc = start_fs(true);
    wide = false;
    struct tendril_device *h = hc != NULL ? tendril_hc_port_device(hc, 2) : NULL;
    struct tendril_endpoint *hs_ep = endpoint(h, 0x84);
    struct tendril_endpoint *fs_ep = hc != NULL ? endpoint(fs_dev(hc, 1), 0x83) : NULL;
    if (hs_ep != NULL && fs_ep != NULL) {
        for (size_t kind = 0; kind < 2; kind++) {
            bool reached = false;
            for (size_t n = 1; !reached && n < 20; n++) {
                if (n == 2) {
                    continue;
                }
                static struct iso x;
                size_t before = glue_allocations();
                glue_fail_alloc(n);
                int st = kind == 0
                       ? iso_submit(&x, hs_ep, big[0], PACKETS, 256, true, 0)
                       : iso_submit(&x, fs_ep, big[0], 40, 192, true, 0);
                reached = glue_allocations() - before < n;
                glue_fail_alloc(0);
                CHECK(st == TENDRIL_OK || st == TENDRIL_ERR_NO_MEMORY);
                if (st == TENDRIL_OK) {
                    CHECK(iso_wait(hc, &x) == TENDRIL_OK);
                }
            }
        }
    }
    finish(hc);
}

// A hub with a TT to each port, beside a hub with one: neither's packets count
// against the other's TTs, and those cancelled.
static const uint8_t mtt_config[] = {
    9, TENDRIL_DT_CONFIGURATION, 41, 0, 1, 1, 0, 0xc0, 0,
    9, TENDRIL_DT_INTERFACE, 0, 0, 1, TENDRIL_CLASS_HUB, 0, 1, 0,
    7, TENDRIL_DT_ENDPOINT, 0x81, TENDRIL_ENDPOINT_XFER_INT, 2, 0, 12,
    9, TENDRIL_DT_INTERFACE, 0, 1, 1, TENDRIL_CLASS_HUB, 0, 2, 0,
    7, TENDRIL_DT_ENDPOINT, 0x81, TENDRIL_ENDPOINT_XFER_INT, 2, 0, 12
};

static struct model_hub hub2;
static struct emu_ehci_dev fs3;

static void fs_topologies(void) {
    emu_ehci_init(&emu, 2);
    model_hub_init(&hub, 4, TENDRIL_SPEED_HIGH);
    hub.device_desc[6] = 2;
    hub.configs[0] = mtt_config;
    model_hub_init(&hub2, 4, TENDRIL_SPEED_HIGH);
    fs_device(&fs);
    fs_device(&fs2);
    fs_device(&fs3);
    model_hub_plug(&hub, 1, &fs.device);
    model_hub_plug(&hub, 2, &fs2.device);
    model_hub_plug(&hub2, 1, &fs3.device);
    emu_ehci_plug(&emu, 1, &hub.device);
    emu_ehci_plug(&emu, 2, &hub2.device);
    struct tendril_hc *hc = emu_ehci_add(&emu, false, false, 0, NULL);
    CHECK(hc != NULL);
    if (hc == NULL) {
        return;
    }
    CHECK(emu_ehci_settle(&emu, hc, 10000));
    struct tendril_device *a = fs_dev(hc, 1);
    struct tendril_device *b = fs_dev(hc, 2);
    struct tendril_device *h2 = tendril_hc_port_device(hc, 2);
    struct tendril_device *c = h2 != NULL ? tendril_device_child(h2, 1) : NULL;
    CHECK(set_alt(hc, a, 1) && set_alt(hc, b, 1) && set_alt(hc, c, 1));
    struct tendril_endpoint *eps[] = { endpoint(a, 0x81), endpoint(b, 0x81), endpoint(c, 0x81) };
    if (eps[0] != NULL && eps[1] != NULL && eps[2] != NULL) {
        static struct iso x[4];
        uint32_t now = tendril_hc_frame_number(hc) + 20;
        for (size_t i = 0; i < 3; i++) {
            CHECK(iso_submit(&x[i], eps[i], big[i], 8, 1023, false, now) == TENDRIL_OK);
        }
        // Another endpoint of the first device, whose TT the first fills.
        struct tendril_endpoint *small = endpoint(a, 0x04);
        CHECK(small != NULL && iso_submit(&x[3], small, big[3], 8, 64, false, now) == 0);
        for (size_t i = 0; i < 3; i++) {
            CHECK(iso_wait(hc, &x[i]) == TENDRIL_OK && packets_ok(&x[i], 8, 1023));
        }
        CHECK(iso_wait(hc, &x[3]) == TENDRIL_OK);
        CHECK(packets_with(&x[3], 8, TENDRIL_ERR_MISSED) == 8);
        // Cancelled under way.
        CHECK(iso_submit(&x[0], eps[0], big[0], PACKETS, 1023, true, 0) == TENDRIL_OK);
        emu_ehci_run(&emu, hc, 10);
        tendril_transfer_cancel(&x[0].xfer);
        CHECK(iso_wait(hc, &x[0]) == TENDRIL_ERR_CANCELLED);
        size_t done = packets_with(&x[0], PACKETS, TENDRIL_OK);
        CHECK(done > 0 && done < PACKETS);
        // Packets with nothing in them past the data.
        static const size_t lengths[] = { 100, 0, 0 };
        CHECK(iso_submit_lengths(&x[1], eps[1], big[1], 3, lengths) == TENDRIL_OK);
        CHECK(iso_wait(hc, &x[1]) == TENDRIL_OK && x[1].packets[0].actual == 100);
    }
    finish(hc);
}

static const struct check_case cases[] = {
    { "hs_transfers", hs_transfers },
    { "hs_scheduling", hs_scheduling },
    { "hs_errors", hs_errors },
    { "hs_cancel", hs_cancel },
    { "hs_silent_stop", hs_silent_stop },
    { "hs_long_write_back", hs_long_write_back },
    { "fs_transfers", fs_transfers },
    { "fs_errors", fs_errors },
    { "fs_shared_tt", fs_shared_tt },
    { "hs_layouts", hs_layouts },
    { "iso_allocation_failures", iso_allocation_failures },
    { "fs_topologies", fs_topologies }
};

int main(int argc, char **argv) {
    size_t count = sizeof(cases) / sizeof(struct check_case);
    return check_main_iommu(argc, argv, cases, count, IOMMU);
}
