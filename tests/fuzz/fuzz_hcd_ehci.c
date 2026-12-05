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

// The EHCI driver over the emulated controller, the input deciding what the
// hardware gives it: the PCI identity, the capability registers, the legacy
// support capability, and then, operation by operation, devices and hubs
// plugged in and out with transfers in flight, register values and descriptor
// write-backs changed, interrupts raised, lost, or late, faults on the bus,
// and failures of the controller and of the glue. Every transfer must complete
// once, with no more than it asked for, and once the controller is removed,
// everything must have been given back.
//
// Input: a head of HEAD bytes, then operations, each an opcode and the bytes
// it takes; missing bytes read as 0.

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <tendril/spec.h>
#include <tendril/tendril.h>
#include <host/emu_ehci.h>
#include <host/glue.h>
#include <host/model.h>

#define HEAD 25
#define OPS 96
#define BUDGET_MS 8000
#define SLOTS 12
#define PACKETS 24
#define GLITCHES 8

// The devices: two of each high- and full-speed test device, a low-speed one,
// a high-speed hub, and a full-speed hub.
#define HS0 0
#define HS1 1
#define FS0 2
#define FS1 3
#define LS 4
#define HUB 5
#define FS_HUB 6
#define MODELS 7
#define HUB_PORTS 4
#define FS_HUB_PORTS 2

// Where a model is plugged in.
#define NOWHERE 0
#define AT_ROOT 1
#define AT_HUB 2
#define AT_FS_HUB 3

// The registers a read glitch may change; the rest are root ports.
#define REG_HCSPARAMS 0
#define REG_HCCPARAMS 1
#define REG_USBCMD 2
#define REG_USBSTS 3
#define REG_FRINDEX 4
#define REG_CONFIGFLAG 5
#define REG_PERIODICLISTBASE 6
#define REG_ASYNCLISTADDR 7
#define REG_PCI 8
#define REG_PORTSC 9
#define REGS (REG_PORTSC + EMU_EHCI_PORTS)

#define GLITCH_SET 0
#define GLITCH_OR 1
#define GLITCH_CLEAR 2
#define GLITCH_FLIP 3

// What a write-back glitch does besides flipping status bits.
#define WB_STATUS 0
#define WB_LENGTH 1
#define WB_ACTIVE 2
#define WB_OTHER 3
#define WB_POINTER 4
#define WB_KINDS 5

#define USBSTS_HSE ((uint32_t)1 << 4)
#define USBSTS_IAA ((uint32_t)1 << 5)
#define USBCMD_IAAD ((uint32_t)1 << 6)

struct input {
    const uint8_t *data;
    size_t size;
    size_t pos;
};

struct place {
    int kind;
    size_t port;
};

struct slot {
    struct tendril_transfer xfer;
    struct tendril_iso_packet packets[PACKETS];
    uint8_t *memory;
    size_t want;
    bool pending;
};

struct read_glitch {
    bool pci;
    uint32_t offset;
    int mode;
    uint32_t value;
    size_t count;
};

struct write_glitch {
    int kind;
    int what;
    uint32_t flip;
    uint32_t value;
    size_t skip;
    size_t count;
};

static struct emu_ehci emu;
static struct emu_ehci_dev devs[LS + 1];
static struct model_hub hub;
static struct model_hub fs_hub;
static struct place places[MODELS];
static struct slot slots[SLOTS];
static struct read_glitch reads[GLITCHES];
static struct write_glitch writes[GLITCHES];
static struct tendril_hc *hc;
// How the controller is added.
static bool on_pci;
static bool with_irq;
static uint32_t quirks;
static bool alt_busy;
// What is left of the time the operations may run the controller for, in
// milliseconds.
static uint64_t budget;
static bool mtt;

// A hub whose TTs, one to a port, are switched on with its alternate setting
// 1.
static const uint8_t mtt_config[] = {
    9, TENDRIL_DT_CONFIGURATION, 41, 0, 1, 1, 0, 0xc0, 0,
    9, TENDRIL_DT_INTERFACE, 0, 0, 1, TENDRIL_CLASS_HUB, 0, 1, 0,
    7, TENDRIL_DT_ENDPOINT, 0x81, TENDRIL_ENDPOINT_XFER_INT, 2, 0, 12,
    9, TENDRIL_DT_INTERFACE, 0, 1, 1, TENDRIL_CLASS_HUB, 0, 2, 0,
    7, TENDRIL_DT_ENDPOINT, 0x81, TENDRIL_ENDPOINT_XFER_INT, 2, 0, 12
};

// PCI identities, those of the chipset fixes and quirks among them: vendor,
// device, revision, and the revision of the SMBus function the SB700's fix
// looks for, or -1 for none.
static const struct {
    uint16_t vendor;
    uint16_t device;
    uint8_t revision;
    int smbus;
} identities[] = {
    { 0x8086, 0x293a, 0x02, -1 },
    { 0x1002, 0x4386, 0x00, -1 },
    { 0x1002, 0x4396, 0x00, 0x3a },
    { 0x1002, 0x4396, 0x00, 0x3b },
    { 0x1002, 0x4396, 0x00, 0x3c },
    { 0x1002, 0x4396, 0x00, -1 },
    { 0x1002, 0x4373, 0x00, -1 },
    { 0x1106, 0x3104, 0x63, -1 },
    { 0x1106, 0x3104, 0x50, -1 },
    { 0x1106, 0x3038, 0x63, -1 },
    { 0x10de, 0x036d, 0xa3, -1 }
};

#define IDENTITIES (sizeof(identities) / sizeof(identities[0]))

// How long a firmware that owns the controller takes to let go of it.
static const uint64_t releases[] = { 0, 3000000, 4900000000, UINT64_MAX };

static bool tracing(void) {
    static int on = -1;
    if (on < 0) {
        on = getenv("TENDRIL_TEST_TRACE") != NULL;
    }
    return on != 0;
}

static uint8_t next(struct input *in) {
    return in->pos < in->size ? in->data[in->pos++] : 0;
}

static void ignore(void *ctx, int status) {
    (void)ctx;
    (void)status;
}

static void alt_done(void *ctx, int status) {
    (void)ctx;
    (void)status;
    alt_busy = false;
}

static uint32_t ones(size_t size) {
    return size >= 4 ? 0xffffffff : ((uint32_t)1 << (8 * size)) - 1;
}

// Hooks

static uint32_t register_offset(size_t reg) {
    static const uint32_t op[] = { 0x00, 0x04, 0x0c, 0x40, 0x14, 0x18 };
    switch (reg) {
        case REG_HCSPARAMS: {
            return 0x04;
        }
        case REG_HCCPARAMS: {
            return 0x08;
        }
        default: {
            break;
        }
    }
    if (reg >= REG_PORTSC) {
        return emu.cap_length + 0x44 + 4 * (uint32_t)(reg - REG_PORTSC);
    }
    return emu.cap_length + op[reg - REG_USBCMD];
}

static uint32_t apply_glitch(const struct read_glitch *g, uint32_t value, uint32_t shift) {
    uint32_t v = g->value >> shift;
    switch (g->mode) {
        case GLITCH_SET: {
            return v;
        }
        case GLITCH_OR: {
            return value | v;
        }
        case GLITCH_CLEAR: {
            return value & ~v;
        }
        default: {
            return value ^ v;
        }
    }
}

// What the driver reads: the glitches armed for the register change it, within
// what the emulator can stand behind. A PCI read takes a millisecond, so that
// a firmware that never lets go is waited out quickly.
static uint32_t read_hook(
    struct emu_ehci *e,
    bool pci,
    uint32_t offset,
    size_t size,
    uint32_t value
) {
    uint32_t v = value;
    if (pci) {
        glue_set_now(glue_time() + 1000000);
    }
    if (alt_busy) {
        // Nothing takes the device away while it changes setting.
        return value;
    }
    if (!pci && mtt && offset >= register_offset(REG_PORTSC)) {
        // Nothing takes a hub with multiple TTs away while it is set up.
        return value;
    }
    if (!pci && offset == 0) {
        // Where the operational registers are is read once, and the emulator
        // keeps them where it has them.
        return value;
    }
    for (size_t i = 0; i < GLITCHES; i++) {
        struct read_glitch *g = &reads[i];
        if (g->count == 0 || g->pci != pci || g->offset != (offset & ~(uint32_t)3)) {
            continue;
        }
        g->count--;
        v = apply_glitch(g, v, 8 * (offset & 3)) & ones(size);
    }
    if (pci) {
        return v;
    }
    // The schedules' addresses go where the emulator reads them, so the driver
    // must see 64-bit addressing as the emulator does it, whatever register a
    // short CAPLENGTH puts there.
    if (offset == 0x08) {
        v = (v & ~(uint32_t)1) | (e->ac64 ? 1 : 0);
    }
    if (offset != register_offset(REG_USBSTS)) {
        return v;
    }
    // A doorbell answered with none rung would have the emulator still at work
    // on what it covers.
    if ((e->cmd & USBCMD_IAAD) != 0) {
        v = (v & ~USBSTS_IAA) | (value & USBSTS_IAA);
    }
    // So would a failure of a controller that then goes on running.
    if (e->no_halt && (v == 0xffffffff || (v & ~value & USBSTS_HSE) != 0)) {
        v = value;
    }
    return v;
}

static bool write_glitch_due(int kind) {
    for (size_t i = 0; i < GLITCHES; i++) {
        struct write_glitch *g = &writes[i];
        if (g->count == 0 || (g->kind != kind && g->kind != -1)) {
            continue;
        }
        if (g->skip != 0) {
            g->skip--;
            continue;
        }
        return true;
    }
    return false;
}

// A qTD written back: its status, its bytes left, its PID, or active again,
// though never inactive, as the controller may still have it in the overlay.
static void glitch_qtd(struct write_glitch *g, uint32_t *d) {
    uint32_t tok = d[2];
    tok ^= g->flip & 0x7f;
    if ((tok & 0x80) == 0) {
        switch (g->what) {
            case WB_LENGTH: {
                tok = (tok & ~((uint32_t)0x7fff << 16)) | (g->value & 0x7fff) << 16;
                break;
            }
            case WB_ACTIVE: {
                tok |= 0x80;
                break;
            }
            case WB_OTHER: {
                tok = (tok & ~((uint32_t)3 << 8)) | (g->value & 3) << 8;
                break;
            }
            default: {
                break;
            }
        }
    }
    d[2] = tok;
}

// A queue head's overlay: its status, but never active again, which would have
// the emulator run a qTD the driver may have finished with; its bytes left and
// current qTD while it is inactive; and the NAK counter.
static void glitch_qh(struct write_glitch *g, uint32_t *d) {
    uint32_t tok = d[6];
    tok ^= g->flip & 0x7f;
    bool active = (tok & 0x80) != 0;
    switch (g->what) {
        case WB_LENGTH: {
            if (!active) {
                tok = (tok & ~((uint32_t)0x7fff << 16)) | (g->value & 0x7fff) << 16;
            }
            break;
        }
        case WB_ACTIVE: {
            tok &= ~(uint32_t)0x80;
            break;
        }
        case WB_OTHER: {
            d[5] = (d[5] & ~(uint32_t)0x1e) | (g->value & 0x1e);
            break;
        }
        case WB_POINTER: {
            if (!active) {
                d[3] ^= g->value << 5;
            }
            break;
        }
        default: {
            break;
        }
    }
    d[6] = tok;
}

static void glitch_itd(struct write_glitch *g, uint32_t *d, size_t index) {
    uint32_t tr = d[1 + index];
    tr ^= (g->flip & 7) << 28;
    if (g->what == WB_LENGTH) {
        tr = (tr & ~((uint32_t)0xfff << 16)) | (g->value & 0xfff) << 16;
    }
    d[1 + index] = tr;
    if (g->what != WB_OTHER) {
        return;
    }
    // The controller skips the transactions it has not reached.
    for (size_t t = 0; t < 8; t++) {
        d[1 + t] &= ~((uint32_t)1 << 31);
    }
}

static void glitch_sitd(struct write_glitch *g, uint32_t *d) {
    uint32_t state = d[3] ^ (g->flip & 0x7f);
    if (g->what == WB_LENGTH) {
        state = (state & ~((uint32_t)0x3ff << 16)) | (g->value & 0x3ff) << 16;
    }
    d[3] = state;
}

static void write_hook(struct emu_ehci *e, int kind, uint32_t *desc, size_t index) {
    (void)e;
    if (!write_glitch_due(kind)) {
        return;
    }
    for (size_t i = 0; i < GLITCHES; i++) {
        struct write_glitch *g = &writes[i];
        if (g->count == 0 || g->skip != 0 || (g->kind != kind && g->kind != -1)) {
            continue;
        }
        g->count--;
        switch (kind) {
            case EMU_EHCI_WROTE_QTD: {
                glitch_qtd(g, desc);
                break;
            }
            case EMU_EHCI_WROTE_QH: {
                glitch_qh(g, desc);
                break;
            }
            case EMU_EHCI_WROTE_ITD: {
                glitch_itd(g, desc, index);
                break;
            }
            default: {
                glitch_sitd(g, desc);
                break;
            }
        }
        return;
    }
}

// Devices

static void test_device(struct emu_ehci_dev *d, int speed, uint8_t a, uint8_t b) {
    emu_ehci_dev_init(d, speed);
    if (speed == TENDRIL_SPEED_LOW) {
        emu_ehci_dev_add(d, 0, 0, 0x81, TENDRIL_ENDPOINT_XFER_INT, 8, (uint8_t)(1 + a % 255));
        return;
    }
    bool high = speed == TENDRIL_SPEED_HIGH;
    uint16_t bulk = high ? 512 : 64;
    emu_ehci_dev_add(d, 0, 0, 0x81, TENDRIL_ENDPOINT_XFER_BULK, bulk, 0);
    emu_ehci_dev_add(d, 0, 0, 0x02, TENDRIL_ENDPOINT_XFER_BULK, bulk, 0);
    if (high) {
        // bInterval 1 to 16, and up to three transactions a microframe.
        uint16_t mps = (uint16_t)(64 << (a >> 6) | (b & 3) << 11);
        emu_ehci_dev_add(d, 0, 0, 0x83, TENDRIL_ENDPOINT_XFER_INT, mps, (uint8_t)(1 + a % 16));
        emu_ehci_dev_add(d, 0, 0, 0x04, TENDRIL_ENDPOINT_XFER_INT, 64, 4);
        // Isochronous endpoints, and in alternate setting 1 others in their
        // place.
        uint16_t iso = (uint16_t)(1024 | (b >> 2 & 3) << 11);
        emu_ehci_dev_add(
            d, 1, 0, 0x85, TENDRIL_ENDPOINT_XFER_ISOC, iso, (uint8_t)(1 + (b >> 4) % 6)
        );
        emu_ehci_dev_add(d, 1, 0, 0x06, TENDRIL_ENDPOINT_XFER_ISOC, 512, 1);
        emu_ehci_dev_add(d, 1, 1, 0x85, TENDRIL_ENDPOINT_XFER_ISOC, 1024 | 2 << 11, 1);
        emu_ehci_dev_add(d, 1, 1, 0x87, TENDRIL_ENDPOINT_XFER_BULK, 512, 0);
        return;
    }
    emu_ehci_dev_add(d, 0, 0, 0x83, TENDRIL_ENDPOINT_XFER_INT, 64, (uint8_t)(1 + a % 255));
    emu_ehci_dev_add(d, 0, 0, 0x04, TENDRIL_ENDPOINT_XFER_INT, 8, 2);
    static const uint16_t iso[] = { 1023, 192, 600, 8 };
    emu_ehci_dev_add(
        d, 1, 0, 0x85, TENDRIL_ENDPOINT_XFER_ISOC, iso[b & 3], (uint8_t)(1 + (b >> 2) % 4)
    );
    emu_ehci_dev_add(d, 1, 0, 0x06, TENDRIL_ENDPOINT_XFER_ISOC, iso[(b >> 4) & 3], 1);
    emu_ehci_dev_add(d, 1, 1, 0x85, TENDRIL_ENDPOINT_XFER_ISOC, 1023, 1);
    emu_ehci_dev_add(d, 1, 1, 0x87, TENDRIL_ENDPOINT_XFER_INT, 8, 1);
}

static struct model_device *model_of(size_t m) {
    switch (m) {
        case HUB: {
            return &hub.device;
        }
        case FS_HUB: {
            return &fs_hub.device;
        }
        default: {
            return &devs[m].device;
        }
    }
}

// Plugs model `m` where `kind` and `port` say, unplugging what is there, or
// unplugs what is there where `m` is MODELS.
static void plug(int kind, size_t port, size_t m) {
    for (size_t i = 0; i < MODELS; i++) {
        if (places[i].kind == kind && places[i].port == port) {
            places[i].kind = NOWHERE;
        }
    }
    struct model_device *model = NULL;
    if (m < MODELS) {
        if (places[m].kind != NOWHERE) {
            return;
        }
        places[m].kind = kind;
        places[m].port = port;
        model = model_of(m);
    }
    switch (kind) {
        case AT_ROOT: {
            emu_ehci_plug(&emu, port, model);
            break;
        }
        case AT_HUB: {
            model_hub_plug(&hub, port, model);
            break;
        }
        default: {
            model_hub_plug(&fs_hub, port, model);
            break;
        }
    }
}

// The devices present: those on the root ports, and down the hubs.
static size_t gather(struct tendril_device **out, size_t room) {
    size_t n = 0;
    for (size_t p = 1; p <= tendril_hc_num_ports(hc) && n < room; p++) {
        struct tendril_device *d = tendril_hc_port_device(hc, (uint8_t)p);
        if (d != NULL) {
            out[n++] = d;
        }
    }
    for (size_t i = 0; i < n && n < room; i++) {
        for (size_t q = 1; q <= tendril_device_num_ports(out[i]) && n < room; q++) {
            struct tendril_device *child = tendril_device_child(out[i], (uint8_t)q);
            if (child != NULL) {
                out[n++] = child;
            }
        }
    }
    return n;
}

static struct tendril_device *device(uint8_t pick) {
    struct tendril_device *found[16];
    size_t n = gather(found, 16);
    return n != 0 ? found[pick % n] : NULL;
}

static bool is_test_device(struct tendril_device *d) {
    const struct tendril_device_descriptor *desc = tendril_device_descriptor(d);
    return desc != NULL && tendril_le16(desc->vendor_id) == 0x1234;
}

// Endpoint 0, or one of the endpoints of the device's interfaces as they are.
static struct tendril_endpoint *endpoint(struct tendril_device *d, uint8_t pick) {
    struct tendril_endpoint *eps[16];
    size_t n = 0;
    eps[n++] = tendril_device_ep0(d);
    for (size_t i = 0; i < tendril_device_num_interfaces(d); i++) {
        struct tendril_interface *intf = tendril_device_interface(d, i);
        for (size_t e = 0; e < tendril_interface_num_endpoints(intf) && n < 16; e++) {
            eps[n++] = tendril_interface_endpoint(intf, e);
        }
    }
    return eps[pick % n];
}

// Transfers

static void transfer_done(struct tendril_transfer *xfer) {
    struct slot *s = xfer->context;
    if (!s->pending) {
        fprintf(stderr, "fuzz_hcd_ehci: a transfer completed twice\n");
        abort();
    }
    if (xfer->actual > s->want) {
        fprintf(stderr, "fuzz_hcd_ehci: %zu bytes of %zu\n", xfer->actual, s->want);
        abort();
    }
    for (size_t i = 0; i < xfer->num_iso_packets; i++) {
        const struct tendril_iso_packet *p = &xfer->iso_packets[i];
        if (p->actual > p->length) {
            fprintf(
                stderr, "fuzz_hcd_ehci: packet %zu gave %zu bytes of %zu\n",
                i, p->actual, p->length
            );
            abort();
        }
    }
    if (tracing()) {
        fprintf(
            stderr, "fuzz_hcd_ehci: transfer %zu: %s, %zu of %zu bytes\n",
            (size_t)(s - slots), tendril_status_str(xfer->status), xfer->actual, s->want
        );
    }
    // The controller must be done with the memory, which goes at once.
    free(s->memory);
    s->memory = NULL;
    s->pending = false;
}

static size_t esit_payload(struct tendril_endpoint *ep) {
    const struct tendril_endpoint_descriptor *desc = tendril_endpoint_descriptor(ep);
    size_t mps = tendril_le16(desc->max_packet_size);
    return (mps & 0x7ff) * (1 + ((mps >> 11) & 3));
}

static void submit(struct input *in) {
    struct slot *s = &slots[next(in) % SLOTS];
    struct tendril_device *d = device(next(in));
    uint8_t ep_pick = next(in);
    size_t length = next(in) | (size_t)next(in) << 8;
    uint8_t flags = next(in);
    uint8_t extra = next(in);
    if (s->pending || d == NULL || !is_test_device(d)) {
        return;
    }
    struct tendril_endpoint *ep = endpoint(d, ep_pick);
    struct tendril_transfer *xfer = &s->xfer;
    tendril_transfer_init(xfer, ep);
    xfer->callback = transfer_done;
    xfer->context = s;
    xfer->timeout_ms = (flags & 0x80) != 0 ? 1 + extra : 0;
    int type = tendril_endpoint_type(ep);
    if (type == TENDRIL_ENDPOINT_XFER_ISOC) {
        size_t esit = esit_payload(ep);
        size_t count = 1 + length % PACKETS;
        length = 0;
        for (size_t i = 0; i < count; i++) {
            size_t n = esit;
            if ((flags & 3) == 1) {
                n = (extra * (i + 1) * 37) % (esit + 1);
            } else if ((flags & 3) == 2) {
                n = 0;
            } else if ((flags & 3) == 3) {
                n = esit + extra;
            }
            s->packets[i].length = n;
            length += n;
        }
        xfer->num_iso_packets = count;
        xfer->iso_packets = s->packets;
        if ((flags & 4) != 0) {
            xfer->flags |= TENDRIL_XFER_ISO_ASAP;
        } else {
            xfer->start_frame = tendril_hc_frame_number(hc) + (uint32_t)(int8_t)extra;
        }
    } else if (type == TENDRIL_ENDPOINT_XFER_CONTROL) {
        static const uint8_t requests[] = {
            EMU_EHCI_DEV_GIVE, EMU_EHCI_DEV_TAKE, EMU_EHCI_DEV_NEVER, 0x13
        };
        uint8_t request = requests[flags & 3];
        bool to_host = request != EMU_EHCI_DEV_TAKE;
        xfer->setup.request_type = (uint8_t)(TENDRIL_TYPE_VENDOR | TENDRIL_RECIP_DEVICE
                                           | (to_host ? TENDRIL_DIR_IN : 0));
        xfer->setup.request = request;
        xfer->setup.length = tendril_le16((uint16_t)length);
    } else {
        if ((flags & 1) != 0) {
            xfer->flags |= TENDRIL_XFER_ZERO_PACKET;
        }
        if ((flags & 2) != 0) {
            xfer->flags |= TENDRIL_XFER_SHORT_NOT_OK;
        }
    }
    // At any offset into its first page.
    size_t offset = (size_t)extra * 16 % 4096;
    size_t size = (offset + length + 4095) / 4096 * 4096;
    s->memory = aligned_alloc(4096, size != 0 ? size : 4096);
    if (s->memory == NULL) {
        abort();
    }
    memset(s->memory, 0x5a, size != 0 ? size : 4096);
    xfer->buffer = s->memory + offset;
    xfer->length = length;
    if ((flags & 8) != 0 && type != TENDRIL_ENDPOINT_XFER_CONTROL) {
        xfer->flags |= TENDRIL_XFER_DMA;
        xfer->dma = (uint64_t)(uintptr_t)xfer->buffer;
    }
    s->want = length;
    s->pending = true;
    int st = tendril_transfer_submit(xfer);
    if (tracing()) {
        fprintf(
            stderr, "fuzz_hcd_ehci: transfer %zu on %02x, %zu bytes: %s\n",
            (size_t)(s - slots), tendril_endpoint_address(ep), length, tendril_status_str(st)
        );
    }
    if (st != TENDRIL_OK) {
        s->pending = false;
        free(s->memory);
        s->memory = NULL;
    }
}

static void cancel(struct input *in) {
    struct slot *s = &slots[next(in) % SLOTS];
    if (s->pending) {
        tendril_transfer_cancel(&s->xfer);
    }
}

// Operations

static bool alt_settled(void *ctx) {
    (void)ctx;
    return !alt_busy;
}

// The core frees the endpoints of an alternate setting being taken up, which
// the controller has open, where their device goes meanwhile, or another
// change of setting comes: so the change waits for the hubs to have reported
// what changed on their ports, polled every 256 ms at most, and for the
// controller to settle, and runs to its end with nothing else under way.
static void set_alt(struct tendril_device *d, uint8_t arg) {
    if (!is_test_device(d)) {
        return;
    }
    emu_ehci_run(&emu, hc, 300);
    if (!emu_ehci_settle(&emu, hc, 1000)) {
        return;
    }
    // The device may have gone meanwhile.
    struct tendril_device *found[16];
    size_t n = gather(found, 16);
    bool there = false;
    for (size_t i = 0; i < n; i++) {
        there = there || found[i] == d;
    }
    struct tendril_interface *intf = there ? tendril_device_find_interface(d, arg & 1) : NULL;
    if (intf == NULL) {
        return;
    }
    alt_busy = true;
    if (tendril_interface_set_alt(intf, (arg >> 1) & 1, alt_done, NULL) != TENDRIL_OK) {
        alt_busy = false;
        return;
    }
    (void)emu_ehci_run_until(&emu, hc, alt_settled, NULL, 1000);
}

static void device_op(struct input *in) {
    struct tendril_device *d = device(next(in));
    uint8_t what = next(in);
    uint8_t arg = next(in);
    if (d == NULL) {
        return;
    }
    switch (what % 6) {
        case 0: {
            (void)tendril_device_set_configuration(d, arg & 1, ignore, NULL);
            break;
        }
        case 1: {
            set_alt(d, arg);
            break;
        }
        case 2: {
            (void)tendril_device_suspend(d, (arg & 1) != 0, ignore, NULL);
            break;
        }
        case 3: {
            (void)tendril_device_resume(d, ignore, NULL);
            break;
        }
        case 4: {
            (void)tendril_device_reset(d, ignore, NULL);
            break;
        }
        default: {
            (void)tendril_endpoint_clear_halt(endpoint(d, arg), ignore, NULL);
            break;
        }
    }
}

static struct emu_ehci_endpoint *model_endpoint(struct emu_ehci_dev *d, uint8_t pick) {
    if (d->num_endpoints == 0) {
        return NULL;
    }
    return &d->endpoints[pick % d->num_endpoints];
}

// How a test device answers: the bytes it gives, the answers before it NAKs,
// its failures, and the bytes its control requests give.
static void model_op(struct input *in) {
    struct emu_ehci_dev *d = &devs[next(in) % (LS + 1)];
    uint8_t what = next(in);
    uint8_t arg = next(in);
    struct emu_ehci_endpoint *ep = model_endpoint(d, what >> 3);
    static const int fails[] = {
        TENDRIL_ERR_STALL, TENDRIL_ERR_BABBLE, TENDRIL_ERR_OVERRUN, TENDRIL_ERR_IO
    };
    switch (what & 7) {
        case 0: {
            if (ep != NULL) {
                ep->give = (size_t)arg * 16;
            }
            break;
        }
        case 1: {
            if (ep != NULL) {
                ep->ready = arg == 0xff ? SIZE_MAX : arg;
            }
            break;
        }
        case 2: {
            if (ep != NULL) {
                ep->fail = fails[arg & 3];
                ep->fail_count = arg >> 2;
            }
            break;
        }
        case 3: {
            d->ctrl_size = (size_t)arg * 8;
            break;
        }
        default: {
            uint8_t address = ep != NULL && (arg & 0x80) != 0 ? ep->address : 0;
            emu_ehci_fault(&emu, &d->device, address, 1 + arg % 5, 1 + (arg >> 3) % 4);
            break;
        }
    }
}

static void port_op(struct input *in) {
    uint8_t what = next(in);
    uint8_t arg = next(in);
    size_t port = emu.num_ports != 0 ? 1 + arg % emu.num_ports : 0;
    switch (what % 7) {
        case 0: {
            if (port != 0) {
                (void)emu_ehci_wake(&emu, port);
            }
            break;
        }
        case 1:
        case 2: {
            if (port != 0) {
                emu_ehci_over_current(&emu, port, what % 7 == 1);
            }
            break;
        }
        case 3: {
            if (port != 0) {
                emu_ehci_port_error(&emu, port);
            }
            break;
        }
        case 4: {
            (void)model_hub_wake(&hub, 1 + arg % HUB_PORTS);
            break;
        }
        case 5: {
            model_hub_over_current(&hub, 1 + arg % HUB_PORTS, (arg & 0x80) != 0);
            break;
        }
        default: {
            (void)model_hub_wake(&fs_hub, 1 + arg % FS_HUB_PORTS);
            break;
        }
    }
}

static void controller_op(struct input *in) {
    uint8_t what = next(in);
    uint8_t arg = next(in);
    switch (what % 11) {
        case 0: {
            if (arg == 0x5a) {
                emu_ehci_fail(&emu);
            }
            break;
        }
        case 1: {
            if (arg == 0xa5) {
                emu.gone = true;
            }
            break;
        }
        case 2: {
            if (arg == 0x3c) {
                emu_ehci_power_loss(&emu);
            }
            break;
        }
        case 3: {
            emu.no_iaa = (arg & 1) != 0;
            break;
        }
        case 4: {
            emu.lose_irqs = arg % 16;
            break;
        }
        case 5: {
            // Never past the 50 ms the driver gives the doorbell, after which
            // it takes a controller that did not answer for one that has let
            // go of what it unlinked.
            emu.stall = arg;
            break;
        }
        case 6: {
            emu.no_halt = (arg & 1) != 0;
            break;
        }
        case 7: {
            emu.stuck_port_reset = (arg & 1) != 0;
            break;
        }
        case 8: {
            // A shared interrupt line, raised by another device.
            (void)tendril_hc_irq(hc);
            break;
        }
        case 9: {
            (void)tendril_hc_poll(hc);
            break;
        }
        default: {
            uint32_t bits = arg & 0x3f;
            if ((emu.cmd & USBCMD_IAAD) != 0) {
                bits &= ~USBSTS_IAA;
            }
            if (emu.no_halt) {
                bits &= ~USBSTS_HSE;
            }
            emu_ehci_raise(&emu, bits);
            break;
        }
    }
}

static bool none_pending(void *ctx) {
    (void)ctx;
    for (size_t i = 0; i < SLOTS; i++) {
        if (slots[i].pending) {
            return false;
        }
    }
    return true;
}

static void sleep_op(struct input *in) {
    uint8_t arg = next(in);
    // Mostly as an embedder does, with its transfers cancelled first, as the
    // core waits 5 s for each device's to end before giving up its sleep.
    if ((arg & 0x10) == 0) {
        for (size_t i = 0; i < SLOTS; i++) {
            if (slots[i].pending) {
                tendril_transfer_cancel(&slots[i].xfer);
            }
        }
        (void)emu_ehci_run_until(&emu, hc, none_pending, NULL, 1000);
    }
    // The core loses the suspend of a device whose port is busy with another
    // change, such as an over-current, and which then goes, and waits on it
    // for ever: the controller settles first.
    (void)emu_ehci_settle(&emu, hc, 1000);
    if (tendril_hc_suspend(hc, (arg & 1) != 0) != TENDRIL_OK) {
        return;
    }
    if ((arg & 2) != 0) {
        emu_ehci_power_loss(&emu);
    }
    if ((arg & 4) != 0) {
        (void)emu_ehci_wake(&emu, emu.num_ports != 0 ? 1 + (arg >> 4) % emu.num_ports : 1);
    }
    // A controller that does not run again, or that was taken away.
    emu.no_run = (arg & 8) != 0;
    if ((arg & 0x20) != 0) {
        emu.gone = true;
    }
    (void)tendril_hc_resume(hc);
    emu.no_run = false;
}

static void glue_op(struct input *in) {
    uint8_t what = next(in);
    uint8_t arg = next(in);
    switch (what % 6) {
        case 0: {
            glue_fail_alloc(1 + arg % 48);
            break;
        }
        case 1: {
            glue_map_split(arg != 0 ? (size_t)arg * 64 : 0);
            break;
        }
        case 2: {
            glue_map_fail(arg % 8);
            break;
        }
        case 3: {
            // Mappings cut at page boundaries, which the controller takes,
            // where others are bounced. None is moved from where the memory
            // is, as the emulator reaches memory by its bus address.
            glue_map_split(4096 * (1 + (size_t)arg % 4));
            break;
        }
        case 4: {
            glue_map_overrun((arg & 1) != 0);
            break;
        }
        default: {
            glue_dma_high((arg & 1) != 0);
            break;
        }
    }
}

// The clock jumps on, as when the embedder was busy for a while. It never goes
// back, as the glue's clock is monotonic (docs/API.md).
static void clock_op(struct input *in) {
    uint8_t arg = next(in);
    glue_set_now(glue_time() + (uint64_t)(arg + 1) * 4000000);
}

static void read_glitch(struct input *in) {
    struct read_glitch *g = &reads[next(in) % GLITCHES];
    uint8_t reg = next(in);
    uint8_t mode = next(in);
    uint8_t value = next(in);
    size_t r = reg % REGS;
    g->pci = r == REG_PCI;
    g->offset = g->pci ? (uint32_t)(reg & 0xfc) : register_offset(r);
    g->mode = mode & 3;
    g->value = (uint32_t)value << (8 * ((mode >> 2) & 3));
    g->count = 1 + (mode >> 4);
}

static void write_glitch(struct input *in) {
    struct write_glitch *g = &writes[next(in) % GLITCHES];
    uint8_t kind = next(in);
    uint8_t flip = next(in);
    uint8_t value = next(in);
    g->kind = kind % 5 == 4 ? -1 : (int)(kind % 5);
    g->what = (kind >> 3) % WB_KINDS;
    g->flip = flip;
    g->value = value | (uint32_t)flip << 8;
    g->skip = (kind >> 6) * 2;
    g->count = 1;
}

static void step(struct input *in) {
    uint8_t op = next(in);
    // A hub with multiple TTs changes its setting as its driver sets it up,
    // which the core gets wrong where the hub goes meanwhile: the controller
    // settles first before anything that may take a device away.
    static const uint32_t removing = 1 << 2 | 1 << 3 | 1 << 7 | 1 << 9;
    if (mtt && (removing & (uint32_t)1 << (op % 16)) != 0) {
        (void)emu_ehci_settle(&emu, hc, 1000);
    }
    switch (op % 16) {
        case 0:
        case 1: {
            uint64_t ms = 1 + next(in) + (uint64_t)(op & 0x30) * 4;
            ms = ms < budget ? ms : budget;
            budget -= ms;
            emu_ehci_run(&emu, hc, ms);
            break;
        }
        case 2: {
            uint8_t port = next(in);
            uint8_t m = next(in);
            if (emu.num_ports != 0) {
                plug(AT_ROOT, 1 + port % emu.num_ports, m % (MODELS + 1));
            }
            break;
        }
        case 3: {
            uint8_t port = next(in);
            uint8_t m = next(in) % (MODELS + 1);
            // No hub goes below the full-speed one, nor the high-speed one
            // below a hub.
            if ((port & 0x80) != 0 && m != HUB && m != FS_HUB) {
                plug(AT_FS_HUB, 1 + port % FS_HUB_PORTS, m);
            } else if ((port & 0x80) == 0 && m != HUB) {
                plug(AT_HUB, 1 + port % HUB_PORTS, m);
            }
            break;
        }
        case 4:
        case 5: {
            submit(in);
            break;
        }
        case 6: {
            cancel(in);
            break;
        }
        case 7: {
            device_op(in);
            break;
        }
        case 8: {
            model_op(in);
            break;
        }
        case 9: {
            port_op(in);
            break;
        }
        case 10: {
            controller_op(in);
            break;
        }
        case 11: {
            sleep_op(in);
            break;
        }
        case 12: {
            glue_op(in);
            break;
        }
        case 13: {
            clock_op(in);
            break;
        }
        case 14: {
            read_glitch(in);
            break;
        }
        default: {
            if ((op & 0x10) != 0) {
                write_glitch(in);
            } else {
                emu.frindex = (next(in) | (uint32_t)next(in) << 8) & 0x3fff;
            }
            break;
        }
    }
}

// Set up

static void set_up(struct input *in) {
    uint8_t head[HEAD];
    for (size_t i = 0; i < HEAD; i++) {
        head[i] = next(in);
    }
    emu_ehci_init(&emu, head[1] & 0xf);
    emu.num_cc = head[1] >> 4;
    emu.ppc = (head[0] & 4) != 0;
    emu.ac64 = (head[0] & 8) != 0;
    emu.bios_owned = (head[0] & 0x10) != 0;
    emu.bios_release_ns = releases[(head[0] >> 5) & 3];
    emu.strict_suspend = (head[2] & 0x10) != 0;
    emu.async_budget = head[2] >> 5;
    size_t id = head[3];
    if (id < IDENTITIES) {
        emu_ehci_pci_ids(
            &emu, identities[id].vendor, identities[id].device, identities[id].revision
        );
        if (identities[id].smbus >= 0) {
            emu.other = true;
            emu.other_vendor = 0x1002;
            emu.other_device = 0x4385;
            emu.other_pci[0x08] = (uint8_t)identities[id].smbus;
        }
    } else {
        emu_ehci_pci_ids(
            &emu, (uint16_t)(head[4] | head[5] << 8), (uint16_t)(head[6] | head[7] << 8), head[8]
        );
    }
    if ((head[9] & 1) != 0) {
        emu.pci[0x53] |= 0x08;
    }
    if ((head[9] & 2) != 0) {
        emu.pci[0x4b] |= 0x20;
    }
    // The legacy support capability where the head puts it, with the extended
    // capabilities pointer leading there or elsewhere.
    if (head[10] != 0) {
        emu.pci[emu.legsup] = 0;
        emu.eecp = head[10];
        emu.legsup = head[11] <= 0xfc ? head[11] : 0;
        if (emu.legsup >= 0x40 && emu.legsup <= 0xfc) {
            emu.pci[emu.legsup] = 0x01;
        }
    }
    emu.cap_length = head[12] != 0 ? head[12] : 0x20;
    for (size_t i = 0; i < 4; i++) {
        uint8_t at = head[16 + 2 * i];
        if (at != 0) {
            emu.pci[0x40 + at % 0xc0] = head[17 + 2 * i];
        }
    }
    emu.read_hook = read_hook;
    emu.write_hook = write_hook;
    // How the controller starts: taken away, never running, never coming out
    // of its reset, or left running by the firmware, halting or not.
    emu.gone = (head[24] & 1) != 0;
    emu.no_run = (head[24] & 2) != 0;
    emu.stuck_reset = (head[24] & 4) != 0;
    if ((head[24] & 8) != 0) {
        emu.cmd |= EMU_EHCI_RS;
        emu.halted = false;
        emu.next_uframe = glue_time() + 125000;
        emu.no_halt = (head[24] & 0x10) != 0;
    }

    test_device(&devs[HS0], TENDRIL_SPEED_HIGH, head[13], head[14]);
    test_device(&devs[HS1], TENDRIL_SPEED_HIGH, head[14], head[13]);
    test_device(&devs[FS0], TENDRIL_SPEED_FULL, head[13], head[14]);
    test_device(&devs[FS1], TENDRIL_SPEED_FULL, head[14], head[13]);
    test_device(&devs[LS], TENDRIL_SPEED_LOW, head[13], 0);
    model_hub_init(&hub, HUB_PORTS, TENDRIL_SPEED_HIGH);
    // Self-powered alone, so that a hub may sit behind it.
    hub.config[7] = 0xc0;
    mtt = (head[0] & 0x80) != 0;
    if (mtt) {
        hub.device_desc[6] = 2;
        hub.configs[0] = mtt_config;
    }
    model_hub_init(&fs_hub, FS_HUB_PORTS, TENDRIL_SPEED_FULL);
    for (size_t m = 0; m < MODELS; m++) {
        places[m].kind = NOWHERE;
    }
    memset(slots, 0, sizeof(slots));
    memset(reads, 0, sizeof(reads));
    memset(writes, 0, sizeof(writes));
    alt_busy = false;
    budget = BUDGET_MS;
    tendril_set_idle_suspend((uint32_t)(head[15] >> 3) * 20);
    // A device there before the controller starts.
    if (emu.num_ports != 0 && (head[15] & 7) != 0) {
        plug(AT_ROOT, 1, (head[15] & 7) - (size_t)1);
    }
    on_pci = (head[0] & 1) != 0;
    with_irq = (head[0] & 2) != 0;
    static const uint32_t quirk_bits[] = {
        TENDRIL_HC_QUIRK_NO_64BIT, TENDRIL_HC_QUIRK_NO_HANDOFF, TENDRIL_HC_QUIRK_NO_PORT_DISABLE,
        TENDRIL_HC_QUIRK_EHCI_LOST_INTR
    };
    quirks = 0;
    for (size_t i = 0; i < 4; i++) {
        if ((head[2] & (1 << i)) != 0) {
            quirks |= quirk_bits[i];
        }
    }
}

int LLVMFuzzerTestOneInput(const uint8_t *data, size_t size);

int LLVMFuzzerTestOneInput(const uint8_t *data, size_t size) {
    glue_reset();
    struct input in = { data, size, 0 };
    set_up(&in);
    int st = TENDRIL_OK;
    hc = emu_ehci_add(&emu, on_pci, with_irq, quirks, &st);
    if ((hc != NULL) != (st == TENDRIL_OK)) {
        abort();
    }
    if (hc != NULL) {
        for (size_t i = 0; i < OPS && in.pos < in.size; i++) {
            step(&in);
        }
        // Back to a glue that works, and the controller goes with whatever it
        // still has.
        glue_fail_alloc(0);
        glue_map_split(0);
        glue_map_fail(0);
        glue_map_overrun(false);
        glue_dma_high(false);
        if (mtt) {
            (void)emu_ehci_settle(&emu, hc, 1000);
        }
        (void)emu_ehci_unplug_all(&emu, hc, 2000);
        tendril_hc_remove(hc);
        hc = NULL;
    }
    tendril_set_idle_suspend(0);
    for (size_t i = 0; i < SLOTS; i++) {
        if (slots[i].pending) {
            fprintf(stderr, "fuzz_hcd_ehci: a transfer never completed\n");
            abort();
        }
    }
    if (glue_outstanding() != 0) {
        fprintf(stderr, "fuzz_hcd_ehci: %zu allocations left\n", glue_outstanding());
        abort();
    }
    return 0;
}
