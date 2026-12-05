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

#include <stdarg.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <tendril/spec.h>
#include <tendril/tendril.h>
#include <host/emu_xhci.h>
#include <host/glue.h>
#include <host/model.h>

#define NS_PER_MS ((uint64_t)1000000)
#define FRAME_NS ((uint64_t)1000000)
#define MICROFRAME_NS ((uint64_t)125000)
// A NAKed transfer is tried again a frame later.
#define RETRY_NS FRAME_NS
// The run loop looks at the library at least this often, which keeps it
// counting frames across MFINDEX's wraps.
#define MAX_STEP_NS (500 * NS_PER_MS)

#define CAP_CAPLENGTH 0x00
#define CAP_HCSPARAMS1 0x04
#define CAP_HCSPARAMS2 0x08
#define CAP_HCSPARAMS3 0x0c
#define CAP_HCCPARAMS1 0x10
#define CAP_DBOFF 0x14
#define CAP_RTSOFF 0x18
#define CAP_HCCPARAMS2 0x1c

#define OP_USBCMD 0x00
#define OP_USBSTS 0x04
#define OP_PAGESIZE 0x08
#define OP_DNCTRL 0x14
#define OP_CRCR 0x18
#define OP_DCBAAP 0x30
#define OP_CONFIG 0x38
#define OP_PORTS 0x400

#define USBCMD_RS ((uint32_t)1 << 0)
#define USBCMD_HCRST ((uint32_t)1 << 1)
#define USBCMD_INTE ((uint32_t)1 << 2)
#define USBCMD_HSEE ((uint32_t)1 << 3)
#define USBCMD_CSS ((uint32_t)1 << 8)
#define USBCMD_CRS ((uint32_t)1 << 9)
#define USBCMD_RW ((uint32_t)0x3c0d)

#define USBSTS_HCH ((uint32_t)1 << 0)
#define USBSTS_HSE ((uint32_t)1 << 2)
#define USBSTS_EINT ((uint32_t)1 << 3)
#define USBSTS_PCD ((uint32_t)1 << 4)
#define USBSTS_SSS ((uint32_t)1 << 8)
#define USBSTS_RSS ((uint32_t)1 << 9)
#define USBSTS_SRE ((uint32_t)1 << 10)
#define USBSTS_CNR ((uint32_t)1 << 11)
#define USBSTS_HCE ((uint32_t)1 << 12)
#define USBSTS_RW1C (USBSTS_HSE | USBSTS_EINT | USBSTS_PCD | USBSTS_SRE)

#define CRCR_RCS ((uint32_t)1 << 0)
#define CRCR_CS ((uint32_t)1 << 1)
#define CRCR_CA ((uint32_t)1 << 2)
#define CRCR_CRR ((uint32_t)1 << 3)

#define PORTSC_CCS ((uint32_t)1 << 0)
#define PORTSC_PED ((uint32_t)1 << 1)
#define PORTSC_OCA ((uint32_t)1 << 3)
#define PORTSC_PR ((uint32_t)1 << 4)
#define PORTSC_PLS_SHIFT 5
#define PORTSC_PLS_MASK ((uint32_t)0xf << 5)
#define PORTSC_PP ((uint32_t)1 << 9)
#define PORTSC_SPEED_SHIFT 10
#define PORTSC_SPEED_MASK ((uint32_t)0xf << 10)
#define PORTSC_PIC_MASK ((uint32_t)3 << 14)
#define PORTSC_LWS ((uint32_t)1 << 16)
#define PORTSC_CSC ((uint32_t)1 << 17)
#define PORTSC_PEC ((uint32_t)1 << 18)
#define PORTSC_WRC ((uint32_t)1 << 19)
#define PORTSC_OCC ((uint32_t)1 << 20)
#define PORTSC_PRC ((uint32_t)1 << 21)
#define PORTSC_PLC ((uint32_t)1 << 22)
#define PORTSC_CEC ((uint32_t)1 << 23)
#define PORTSC_CAS ((uint32_t)1 << 24)
#define PORTSC_WCE ((uint32_t)1 << 25)
#define PORTSC_WDE ((uint32_t)1 << 26)
#define PORTSC_WOE ((uint32_t)1 << 27)
#define PORTSC_WPR ((uint32_t)1 << 31)
#define PORTSC_CHANGES \
    (PORTSC_CSC | PORTSC_PEC | PORTSC_WRC | PORTSC_OCC | PORTSC_PRC | PORTSC_PLC | PORTSC_CEC)
#define PORTSC_RW (PORTSC_PIC_MASK | PORTSC_WCE | PORTSC_WDE | PORTSC_WOE)

#define IMAN_IP ((uint32_t)1 << 0)
#define IMAN_IE ((uint32_t)1 << 1)
#define ERDP_EHB ((uint64_t)1 << 3)

#define TRB_NORMAL 1
#define TRB_SETUP 2
#define TRB_DATA 3
#define TRB_STATUS 4
#define TRB_ISOCH 5
#define TRB_LINK 6
#define TRB_NOOP 8

#define TRB_CYCLE ((uint32_t)1 << 0)
#define TRB_TC ((uint32_t)1 << 1)
#define TRB_ISP ((uint32_t)1 << 2)
#define TRB_CH ((uint32_t)1 << 4)
#define TRB_IOC ((uint32_t)1 << 5)
#define TRB_IDT ((uint32_t)1 << 6)
#define TRB_BEI ((uint32_t)1 << 9)
#define TRB_BSR ((uint32_t)1 << 9)
#define TRB_TSP ((uint32_t)1 << 9)
#define TRB_DC ((uint32_t)1 << 9)
#define TRB_DIR_IN ((uint32_t)1 << 16)
#define TRB_SP ((uint32_t)1 << 23)
#define TRB_SIA ((uint32_t)1 << 31)
#define TRB_TYPE(d3) (((d3) >> 10) & 0x3f)

#define EP_DISABLED 0
#define EP_RUNNING 1
#define EP_HALTED 2
#define EP_STOPPED 3
#define EP_ERROR 4

#define EP_ISOCH_OUT 1
#define EP_CONTROL 4
#define EP_ISOCH_IN 5
#define EP_INT_OUT 3
#define EP_INT_IN 7

#define SLOT_ENABLED 0
#define SLOT_DEFAULT 1
#define SLOT_ADDRESSED 2
#define SLOT_CONFIGURED 3

#define ACT_NONE 0
#define ACT_RESET 1
#define ACT_TRAIN 2
#define ACT_LINK 3
#define ACT_CONNECT 4

// What a TD's run came to.
#define TD_DONE 0
#define TD_WAIT 1
#define TD_HALT 2
#define TD_EMPTY 3

// A command that waits on its device.
#define CMD_WAIT (-1)

#define MAX_TD_TRBS 1024
#define CONTAINER(ptr, type, member) \
    ((type *)(void *)((char *)(ptr) - offsetof(type, member)))

struct trb {
    uint32_t d[4];
};

struct td {
    size_t count;
    uint64_t addr[MAX_TD_TRBS];
    bool ccs[MAX_TD_TRBS];
    struct trb trb[MAX_TD_TRBS];
    size_t total;
    uint64_t next;
    bool next_ccs;
    // Bytes the TD moved before a Link TRB within it, or SIZE_MAX.
    size_t before_link;
};

static bool tracing;

// The TD a ring runs, and a control transfer's data stage.
static struct td td_main;
static struct td td_data;

static uint64_t min64(uint64_t a, uint64_t b) {
    return a < b ? a : b;
}

static void violation(struct emu_xhci *emu, const char *fmt, ...) {
    char *slot = emu->error[emu->errors % EMU_XHCI_ERRORS];
    va_list args;
    va_start(args, fmt);
    vsnprintf(slot, sizeof(emu->error[0]), fmt, args);
    va_end(args);
    emu->errors++;
    if (!emu->quiet) {
        fprintf(stderr, "emu_xhci: %s\n", slot);
    }
}

// The driver's memory at bus address `addr`, reached as an IOMMU lets the
// controller reach it: only within DMA memory or a mapping the driver has not
// given back. NULL, a violation, where `size` bytes there are not and the
// controller was led astray, as it then models hardware that may reach past
// them.
static uint8_t *reach(struct emu_xhci *emu, uint64_t addr, size_t size) {
    if (emu->pristine == NULL || *emu->pristine) {
        return glue_dma_reach("emu_xhci", addr, size);
    }
    uint8_t *p = glue_dma_host(addr, size);
    if (p == NULL) {
        violation(
            emu, "DMA of %zu bytes at %#llx, outside the driver's memory",
            size, (unsigned long long)addr
        );
    }
    return p;
}

// Memory out of reach reads as 0, and takes no writes.
static void dma_read(struct emu_xhci *emu, uint64_t addr, void *buf, size_t size) {
    const uint8_t *p = size == 0 ? NULL : reach(emu, addr, size);
    if (p != NULL) {
        memcpy(buf, p, size);
    } else {
        memset(buf, 0, size);
    }
}

static void dma_write(struct emu_xhci *emu, uint64_t addr, const void *buf, size_t size) {
    uint8_t *p = size == 0 ? NULL : reach(emu, addr, size);
    if (p != NULL) {
        memcpy(p, buf, size);
    }
}

static uint32_t rd32(struct emu_xhci *emu, uint64_t addr) {
    uint8_t p[4];
    dma_read(emu, addr, p, sizeof(p));
    return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

static void wr32(struct emu_xhci *emu, uint64_t addr, uint32_t v) {
    uint8_t p[] = { (uint8_t)v, (uint8_t)(v >> 8), (uint8_t)(v >> 16), (uint8_t)(v >> 24) };
    dma_write(emu, addr, p, sizeof(p));
}

static uint64_t rd64(struct emu_xhci *emu, uint64_t addr) {
    return (uint64_t)rd32(emu, addr) | (uint64_t)rd32(emu, addr + 4) << 32;
}

static struct trb trb_at(struct emu_xhci *emu, uint64_t addr) {
    struct trb t;
    for (size_t i = 0; i < 4; i++) {
        t.d[i] = rd32(emu, addr + 4 * i);
    }
    return t;
}

static uint64_t trb_param(const struct trb *t) {
    return (uint64_t)t->d[0] | (uint64_t)t->d[1] << 32;
}

static size_t trb_len(const struct trb *t) {
    return t->d[2] & 0x1ffff;
}

// Whether the driver may hand the controller an address: below 4 GiB unless
// the controller does 64-bit addressing.
static void check_address(struct emu_xhci *emu, uint64_t addr, const char *what) {
    if (!emu->ac64 && addr >= (uint64_t)0x100000000) {
        violation(emu, "%s at %#llx, above 4 GiB", what, (unsigned long long)addr);
    }
}

static bool running(const struct emu_xhci *emu) {
    return (emu->usbsts & USBSTS_HCH) == 0;
}

static size_t ctx_size(const struct emu_xhci *emu) {
    return emu->csz ? 64 : 32;
}

static void ctx_copy(struct emu_xhci *emu, uint64_t to, uint64_t from) {
    uint8_t c[64];
    dma_read(emu, from, c, ctx_size(emu));
    dma_write(emu, to, c, ctx_size(emu));
}

// Contexts

static uint64_t out_ctx(struct emu_xhci *emu, size_t slot) {
    if (emu->dcbaap == 0) {
        return 0;
    }
    return rd64(emu, emu->dcbaap + 8 * slot) & ~(uint64_t)0x3f;
}

static uint64_t out_entry(struct emu_xhci *emu, size_t slot, size_t index) {
    uint64_t base = out_ctx(emu, slot);
    return base == 0 ? 0 : base + index * ctx_size(emu);
}

static void sync_slot(struct emu_xhci *emu, size_t slot_id) {
    struct emu_xhci_slot *slot = &emu->slots[slot_id];
    uint64_t s = out_entry(emu, slot_id, 0);
    if (s == 0) {
        return;
    }
    wr32(emu, s + 12, (uint32_t)slot->address | (uint32_t)slot->state << 27);
}

// The output context of an endpoint gets its state and, without streams, its
// dequeue pointer; a stream endpoint's array gets those of its streams.
static void sync_ep(struct emu_xhci *emu, size_t slot_id, size_t dci) {
    struct emu_xhci_ep *ep = &emu->slots[slot_id].eps[dci];
    uint64_t c = out_entry(emu, slot_id, dci);
    if (c == 0) {
        return;
    }
    wr32(emu, c, (rd32(emu, c) & ~(uint32_t)7) | (uint32_t)ep->state);
    if (!ep->lsa) {
        uint64_t deq = ep->ring.deq | (ep->ring.ccs ? 1 : 0);
        wr32(emu, c + 8, (uint32_t)deq);
        wr32(emu, c + 12, (uint32_t)(deq >> 32));
        return;
    }
    for (size_t s = 1; s < ep->num_streams; s++) {
        uint64_t e = ep->array + 16 * s;
        uint32_t sct = rd32(emu, e) & 0xe;
        uint64_t deq = ep->streams[s].deq | sct | (ep->streams[s].ccs ? 1 : 0);
        wr32(emu, e, (uint32_t)deq);
        wr32(emu, e + 4, (uint32_t)(deq >> 32));
    }
}

// The output contexts of a slot that Address Device has taken, while the
// controller runs; 0 for none.
static uint64_t poke_entry(struct emu_xhci *emu, size_t slot, size_t index) {
    if (!running(emu) || emu->gone || slot == 0 || slot > EMU_XHCI_SLOTS || index >= 32
     || !emu->slots[slot].enabled || emu->slots[slot].state == SLOT_ENABLED) {
        return 0;
    }
    return out_entry(emu, slot, index);
}

bool emu_xhci_poke_ctx(
    struct emu_xhci *emu,
    size_t slot,
    size_t index,
    size_t dword,
    uint32_t value
) {
    uint64_t c = poke_entry(emu, slot, index);
    if (c == 0 || dword >= ctx_size(emu) / 4) {
        return false;
    }
    wr32(emu, c + 4 * dword, value);
    return true;
}

bool emu_xhci_poke_stream(
    struct emu_xhci *emu,
    size_t slot,
    size_t dci,
    size_t stream,
    size_t dword,
    uint32_t value
) {
    if (poke_entry(emu, slot, dci) == 0 || dword >= 4) {
        return false;
    }
    const struct emu_xhci_ep *ep = &emu->slots[slot].eps[dci];
    if (!ep->lsa || stream == 0 || stream >= ep->num_streams) {
        return false;
    }
    wr32(emu, ep->array + 16 * stream + 4 * dword, value);
    return true;
}

static void free_streams(struct emu_xhci_ep *ep) {
    free(ep->streams);
    ep->streams = NULL;
    ep->num_streams = 0;
    ep->lsa = false;
}

static void disable_ep(struct emu_xhci *emu, size_t slot_id, size_t dci) {
    struct emu_xhci_ep *ep = &emu->slots[slot_id].eps[dci];
    free_streams(ep);
    memset(ep, 0, sizeof(struct emu_xhci_ep));
    uint64_t c = out_entry(emu, slot_id, dci);
    if (c != 0) {
        wr32(emu, c, rd32(emu, c) & ~(uint32_t)7);
    }
}

static void disable_slot(struct emu_xhci *emu, size_t slot_id) {
    struct emu_xhci_slot *slot = &emu->slots[slot_id];
    for (size_t i = 0; i < 32; i++) {
        free_streams(&slot->eps[i]);
    }
    memset(slot, 0, sizeof(struct emu_xhci_slot));
}

// Device models

static bool port_visible(struct emu_xhci *emu, size_t index);

static uint8_t ep_address(size_t dci) {
    if (dci <= 1) {
        return 0;
    }
    return (uint8_t)((dci / 2) | ((dci & 1) != 0 ? 0x80 : 0));
}

// The device a slot addresses, through the hubs its route string names; NULL
// where it is not there. `asleep` tells whether a suspended link is on the
// way.
static struct model_device *slot_model(
    struct emu_xhci *emu,
    const struct emu_xhci_slot *slot,
    bool *asleep
) {
    *asleep = false;
    if (slot->root_port == 0 || slot->root_port > emu->num_ports) {
        return NULL;
    }
    struct emu_xhci_port *p = &emu->ports[slot->root_port - 1];
    if (p->model == NULL || (p->sc & PORTSC_PED) == 0
     || !port_visible(emu, (size_t)slot->root_port - 1)) {
        return NULL;
    }
    uint32_t pls = (p->sc & PORTSC_PLS_MASK) >> PORTSC_PLS_SHIFT;
    if (pls != EMU_XHCI_PLS_U0) {
        *asleep = true;
    }
    struct model_device *m = p->model;
    for (size_t depth = 0; depth < 5; depth++) {
        size_t port = (slot->route >> (4 * depth)) & 0xf;
        if (port == 0) {
            break;
        }
        if (m->hub == NULL) {
            return NULL;
        }
        if (model_hub_suspended(m->hub, port)) {
            *asleep = true;
        }
        m = model_hub_child(m->hub, port);
        if (m == NULL) {
            return NULL;
        }
    }
    return m;
}

uint8_t emu_xhci_slot(struct emu_xhci *emu, const struct model_device *model) {
    for (size_t s = 1; s <= EMU_XHCI_SLOTS; s++) {
        bool asleep;
        if (emu->slots[s].enabled && emu->slots[s].state >= SLOT_ADDRESSED
         && slot_model(emu, &emu->slots[s], &asleep) == model) {
            return (uint8_t)s;
        }
    }
    return 0;
}

// Interrupts and the event ring

static void update_irq(struct emu_xhci *emu) {
    uint64_t now = glue_time();
    if (!emu->ir_pending || (emu->erdp & ERDP_EHB) != 0 || now < emu->imod_end) {
        return;
    }
    if ((emu->iman & IMAN_IP) == 0) {
        emu->iman |= IMAN_IP;
        emu->usbsts |= USBSTS_EINT;
    }
    emu->erdp |= ERDP_EHB;
    emu->ir_pending = false;
    emu->imod_end = now + (uint64_t)(emu->imod & 0xffff) * 250;
    emu->interrupts++;
}

// A controller taken away asserts nothing.
bool emu_xhci_irq_line(struct emu_xhci *emu) {
    return (emu->iman & (IMAN_IP | IMAN_IE)) == (IMAN_IP | IMAN_IE)
        && (emu->usbcmd & USBCMD_INTE) != 0
        && !emu->gone;
}

static bool segment(struct emu_xhci *emu, size_t seg, uint64_t *base, size_t *size) {
    if (seg >= emu->erstsz || emu->erstba == 0) {
        return false;
    }
    uint64_t e = emu->erstba + 16 * seg;
    *base = rd64(emu, e) & ~(uint64_t)0x3f;
    *size = rd32(emu, e + 8) & 0xffff;
    return *base != 0 && *size != 0;
}

static uint64_t evt_addr(struct emu_xhci *emu, size_t seg, size_t index) {
    uint64_t base;
    size_t size;
    if (!segment(emu, seg, &base, &size)) {
        return 0;
    }
    return base + 16 * index;
}

static void evt_advance(struct emu_xhci *emu, size_t *seg, size_t *index, bool *pcs) {
    uint64_t base;
    size_t size;
    if (!segment(emu, *seg, &base, &size)) {
        return;
    }
    if (++*index < size) {
        return;
    }
    *index = 0;
    if (++*seg >= emu->erstsz) {
        *seg = 0;
        *pcs = !*pcs;
    }
}

static void write_event(struct emu_xhci *emu, const uint32_t *d) {
    uint64_t a = evt_addr(emu, emu->seg, emu->evt);
    wr32(emu, a, d[0]);
    wr32(emu, a + 4, d[1]);
    wr32(emu, a + 8, d[2]);
    wr32(emu, a + 12, (d[3] & ~TRB_CYCLE) | (emu->pcs ? TRB_CYCLE : 0));
    evt_advance(emu, &emu->seg, &emu->evt, &emu->pcs);
    emu->events++;
}

static void hold_event(struct emu_xhci *emu, const uint32_t *d) {
    if (emu->num_overflow == emu->room_overflow) {
        size_t room = emu->room_overflow == 0 ? 64 : emu->room_overflow * 2;
        struct emu_xhci_event *grown = realloc(
            emu->overflow, room * sizeof(struct emu_xhci_event)
        );
        if (grown == NULL) {
            abort();
        }
        emu->overflow = grown;
        emu->room_overflow = room;
    }
    memcpy(emu->overflow[emu->num_overflow++].d, d, sizeof(struct emu_xhci_event));
}

// Posts an event, raising the interrupt unless `quiet`. A ring with one slot
// left takes an Event Ring Full Error there, and the events after it wait for
// software to make room (xHCI 1.2, 4.9.4).
static void post(struct emu_xhci *emu, const uint32_t *d, bool quiet) {
    if (emu->full) {
        hold_event(emu, d);
        return;
    }
    if (evt_addr(emu, emu->seg, emu->evt) == 0) {
        violation(emu, "an event with no event ring");
        return;
    }
    size_t seg = emu->seg;
    size_t index = emu->evt;
    bool pcs = emu->pcs;
    evt_advance(emu, &seg, &index, &pcs);
    if (evt_addr(emu, seg, index) == (emu->erdp & ~(uint64_t)0xf)) {
        uint32_t full[] = {
            0, 0, (uint32_t)EMU_XHCI_CC_EVENT_RING_FULL << 24,
            (uint32_t)EMU_XHCI_HOST_CONTROLLER_EVENT << 10
        };
        write_event(emu, full);
        emu->full = true;
        emu->ring_full++;
        hold_event(emu, d);
        emu->ir_pending = true;
        update_irq(emu);
        return;
    }
    write_event(emu, d);
    if (!quiet) {
        emu->ir_pending = true;
        update_irq(emu);
    }
}

void emu_xhci_post(struct emu_xhci *emu, uint64_t param, uint32_t status, uint32_t control) {
    uint32_t d[] = { (uint32_t)param, (uint32_t)(param >> 32), status, control };
    post(emu, d, false);
}

void emu_xhci_poke_event(struct emu_xhci *emu, size_t ahead, const uint32_t *d, bool stale) {
    uint64_t base;
    size_t size;
    // A halted controller writes nothing, and may have been let go of.
    if (!running(emu) || emu->gone || !segment(emu, emu->seg, &base, &size)) {
        return;
    }
    // Past the segment's end, the TRB is one the producer comes to next time
    // round, with the other cycle bit.
    size_t index = emu->evt + ahead % size;
    bool cycle = emu->pcs != (index >= size);
    uint64_t a = base + 16 * (index % size);
    wr32(emu, a, d[0]);
    wr32(emu, a + 4, d[1]);
    wr32(emu, a + 8, d[2]);
    wr32(emu, a + 12, (d[3] & ~TRB_CYCLE) | (cycle != stale ? TRB_CYCLE : 0));
}

// Software moved the dequeue pointer: held events go out, and those not yet
// handled raise the interrupt again.
static void events_taken(struct emu_xhci *emu) {
    if (emu->full) {
        emu->full = false;
        struct emu_xhci_event *held = emu->overflow;
        size_t n = emu->num_overflow;
        emu->overflow = NULL;
        emu->num_overflow = 0;
        emu->room_overflow = 0;
        for (size_t i = 0; i < n; i++) {
            post(emu, held[i].d, false);
        }
        free(held);
    }
    uint64_t enq = evt_addr(emu, emu->seg, emu->evt);
    if (enq != 0 && enq != (emu->erdp & ~(uint64_t)0xf)) {
        emu->ir_pending = true;
    }
    update_irq(emu);
}

static void transfer_event(
    struct emu_xhci *emu,
    size_t slot,
    size_t dci,
    uint64_t trb,
    int code,
    size_t residual,
    bool quiet
) {
    if (tracing) {
        fprintf(
            stderr, "emu_xhci: slot %zu endpoint %zu TRB %#llx code %d residual %zu\n",
            slot, dci, (unsigned long long)trb, code, residual
        );
    }
    uint32_t status = (uint32_t)code << 24 | (uint32_t)(residual & 0xffffff);
    uint32_t control = (uint32_t)EMU_XHCI_TRANSFER_EVENT << 10 | (uint32_t)dci << 16
                     | (uint32_t)slot << 24;
    uint32_t d[] = { (uint32_t)trb, (uint32_t)(trb >> 32), status, control };
    post(emu, d, quiet);
}

// Ports

static uint32_t pls_of(const struct emu_xhci_port *p) {
    return (p->sc & PORTSC_PLS_MASK) >> PORTSC_PLS_SHIFT;
}

static void set_pls(struct emu_xhci_port *p, uint32_t pls) {
    p->sc = (p->sc & ~PORTSC_PLS_MASK) | pls << PORTSC_PLS_SHIFT;
}

static size_t port_number(struct emu_xhci *emu, const struct emu_xhci_port *p) {
    return (size_t)(p - emu->ports) + 1;
}

// A Port Status Change Event for each change bit that goes from 0 to 1.
static void set_change(struct emu_xhci *emu, struct emu_xhci_port *p, uint32_t bits) {
    uint32_t fresh = bits & ~p->sc;
    p->sc |= bits;
    if (fresh == 0) {
        return;
    }
    emu->usbsts |= USBSTS_PCD;
    if (running(emu)) {
        uint32_t d[] = {
            (uint32_t)port_number(emu, p) << 24, 0, (uint32_t)EMU_XHCI_CC_SUCCESS << 24,
            (uint32_t)EMU_XHCI_PORT_STATUS_CHANGE << 10
        };
        post(emu, d, false);
    }
}

static uint32_t default_speed_id(int speed) {
    switch (speed) {
        case TENDRIL_SPEED_LOW: {
            return 2;
        }
        case TENDRIL_SPEED_HIGH: {
            return 3;
        }
        case TENDRIL_SPEED_SUPER: {
            return 4;
        }
        case TENDRIL_SPEED_SUPER_PLUS: {
            return 5;
        }
        case TENDRIL_SPEED_SUPER_PLUS_X2: {
            return 6;
        }
        default: {
            return 1;
        }
    }
}

// The speed the port shows: a high-speed device looks full-speed until its
// reset's chirp.
static void set_speed(struct emu_xhci_port *p, bool reset) {
    uint32_t id = p->speed_id != 0 ? p->speed_id : default_speed_id(p->model->speed);
    if (!reset && !p->usb3 && p->model->speed == TENDRIL_SPEED_HIGH && p->speed_id == 0) {
        id = 1;
    }
    p->sc = (p->sc & ~PORTSC_SPEED_MASK) | id << PORTSC_SPEED_SHIFT;
}

static bool port_visible(struct emu_xhci *emu, size_t index) {
    struct emu_xhci_port *p = &emu->ports[index];
    if (p->routed_away) {
        return false;
    }
    if (!emu->intel_routing) {
        return true;
    }
    // Bit n of XUSB2PR or USB3_PSSEN is the n-th port of its kind.
    size_t n = 0;
    for (size_t i = 0; i < index; i++) {
        if (emu->ports[i].usb3 == p->usb3) {
            n++;
        }
    }
    uint16_t reg = p->usb3 ? 0xd8 : 0xd0;
    uint32_t v = (uint32_t)emu->pci[reg] | (uint32_t)emu->pci[reg + 1] << 8
               | (uint32_t)emu->pci[reg + 2] << 16 | (uint32_t)emu->pci[reg + 3] << 24;
    return n < 32 && (v & ((uint32_t)1 << n)) != 0;
}

static bool port_live(struct emu_xhci *emu, struct emu_xhci_port *p) {
    return p->model != NULL && (p->sc & PORTSC_PP) != 0
        && port_visible(emu, port_number(emu, p) - 1);
}

static void schedule(struct emu_xhci_port *p, int action, uint64_t ns) {
    p->action = action;
    p->due = glue_time() + ns;
}

// A device is there: USB 2 ports see it at once, and USB 3 ports once the link
// has trained.
static void attach(struct emu_xhci *emu, struct emu_xhci_port *p) {
    if (p->usb3) {
        set_pls(p, EMU_XHCI_PLS_POLLING);
        if (p->cas) {
            set_pls(p, EMU_XHCI_PLS_COMPLIANCE);
            p->sc |= PORTSC_CAS;
            p->action = ACT_NONE;
            return;
        }
        if (p->no_train) {
            p->action = ACT_NONE;
            return;
        }
        schedule(p, ACT_TRAIN, emu->train_ns);
        return;
    }
    p->action = ACT_NONE;
    set_pls(p, EMU_XHCI_PLS_POLLING);
    set_speed(p, false);
    set_change(emu, p, PORTSC_CSC);
    p->sc |= PORTSC_CCS;
}

static void detach(struct emu_xhci *emu, struct emu_xhci_port *p) {
    bool was = (p->sc & PORTSC_CCS) != 0;
    p->sc &= ~(PORTSC_CCS | PORTSC_PED | PORTSC_PR | PORTSC_SPEED_MASK | PORTSC_CAS);
    p->action = ACT_NONE;
    set_pls(p, (p->sc & PORTSC_PP) != 0 ? EMU_XHCI_PLS_RX_DETECT : EMU_XHCI_PLS_DISABLED);
    if (was) {
        set_change(emu, p, PORTSC_CSC);
    }
}

static void power_off(struct emu_xhci *emu, struct emu_xhci_port *p) {
    p->sc &= ~PORTSC_PP;
    detach(emu, p);
}

static void power_on(struct emu_xhci *emu, struct emu_xhci_port *p) {
    p->sc |= PORTSC_PP;
    set_pls(p, EMU_XHCI_PLS_RX_DETECT);
    if (port_live(emu, p)) {
        attach(emu, p);
    }
}

static void port_action(struct emu_xhci *emu, struct emu_xhci_port *p) {
    int action = p->action;
    p->action = ACT_NONE;
    switch (action) {
        case ACT_RESET: {
            bool warm = (p->sc & PORTSC_WPR) != 0;
            p->sc &= ~(PORTSC_PR | PORTSC_WPR);
            uint32_t changes = PORTSC_PRC | (warm ? PORTSC_WRC : 0);
            if (!port_live(emu, p)) {
                set_change(emu, p, changes);
                break;
            }
            if (warm && (p->sc & PORTSC_CCS) == 0) {
                changes |= PORTSC_CSC;
                p->sc |= PORTSC_CCS;
            }
            p->sc &= ~PORTSC_CAS;
            if (p->reset_fails) {
                p->sc &= ~PORTSC_PED;
            } else {
                p->sc |= PORTSC_PED;
                set_pls(p, EMU_XHCI_PLS_U0);
                set_speed(p, true);
                model_reset(p->model);
            }
            set_change(emu, p, changes);
            break;
        }
        case ACT_TRAIN: {
            if (!port_live(emu, p)) {
                break;
            }
            p->sc |= PORTSC_CCS | PORTSC_PED;
            set_pls(p, EMU_XHCI_PLS_U0);
            set_speed(p, true);
            model_reset(p->model);
            set_change(emu, p, PORTSC_CSC);
            break;
        }
        case ACT_LINK: {
            set_pls(p, p->link_next);
            set_change(emu, p, PORTSC_PLC);
            break;
        }
        case ACT_CONNECT: {
            if (port_live(emu, p)) {
                attach(emu, p);
            }
            break;
        }
        default: {
            break;
        }
    }
}

static void port_reset(struct emu_xhci *emu, struct emu_xhci_port *p, bool warm) {
    if ((p->sc & PORTSC_PP) == 0) {
        return;
    }
    p->sc |= PORTSC_PR | (warm ? PORTSC_WPR : 0);
    if (!p->usb3 || warm) {
        p->sc &= ~PORTSC_PED;
    }
    if (p->reset_hangs) {
        p->action = ACT_NONE;
        return;
    }
    schedule(p, ACT_RESET, emu->port_reset_ns);
}

// Software's link state request (xHCI 1.2, 4.15 and 4.19.1.2).
static void link_write(struct emu_xhci *emu, struct emu_xhci_port *p, uint32_t target) {
    uint32_t pls = pls_of(p);
    if (target == EMU_XHCI_PLS_U3) {
        if ((p->sc & PORTSC_PED) == 0 || pls != EMU_XHCI_PLS_U0) {
            violation(emu, "port %zu: U3 from link state %u", port_number(emu, p), pls);
            return;
        }
        if (!p->no_suspend) {
            set_pls(p, EMU_XHCI_PLS_U3);
            if (emu->u3_plc) {
                set_change(emu, p, PORTSC_PLC);
            }
        }
        return;
    }
    if (target == EMU_XHCI_PLS_U0) {
        // A port that would not resume is left where software found it.
        if (pls == EMU_XHCI_PLS_U3 && !p->usb3 && !p->no_resume) {
            violation(emu, "port %zu: U0 from U3 without resume signalling", port_number(emu, p));
        }
        if (pls != EMU_XHCI_PLS_U3 && pls != EMU_XHCI_PLS_RESUME) {
            return;
        }
        if (p->no_resume) {
            return;
        }
        set_pls(p, EMU_XHCI_PLS_RESUME);
        p->link_next = EMU_XHCI_PLS_U0;
        schedule(p, ACT_LINK, NS_PER_MS);
        return;
    }
    if (target == EMU_XHCI_PLS_RESUME && !p->usb3) {
        if (pls != EMU_XHCI_PLS_U3) {
            violation(emu, "port %zu: resume from link state %u", port_number(emu, p), pls);
            return;
        }
        if (!p->no_resume) {
            set_pls(p, EMU_XHCI_PLS_RESUME);
        }
        return;
    }
    if (target == EMU_XHCI_PLS_RX_DETECT && p->usb3) {
        if (pls != EMU_XHCI_PLS_DISABLED) {
            return;
        }
        set_pls(p, EMU_XHCI_PLS_RX_DETECT);
        if (port_live(emu, p)) {
            attach(emu, p);
        }
        return;
    }
    violation(emu, "port %zu: link state %u written", port_number(emu, p), target);
}

static void port_write(struct emu_xhci *emu, size_t index, uint32_t v) {
    struct emu_xhci_port *p = &emu->ports[index];
    p->sc &= ~(v & PORTSC_CHANGES);
    p->sc = (p->sc & ~PORTSC_RW) | (v & PORTSC_RW);
    if (emu->ppc) {
        if ((v & PORTSC_PP) != 0 && (p->sc & PORTSC_PP) == 0) {
            power_on(emu, p);
        } else if ((v & PORTSC_PP) == 0 && (p->sc & PORTSC_PP) != 0) {
            power_off(emu, p);
            return;
        }
    }
    if ((v & PORTSC_PED) != 0 && (p->sc & PORTSC_PED) != 0) {
        p->sc &= ~PORTSC_PED;
        if (p->usb3) {
            // SS.Disabled: the link is off until Rx.Detect.
            p->action = ACT_NONE;
            bool was = (p->sc & PORTSC_CCS) != 0;
            p->sc &= ~PORTSC_CCS;
            set_pls(p, EMU_XHCI_PLS_DISABLED);
            if (was) {
                set_change(emu, p, PORTSC_CSC);
            }
        }
    }
    if ((v & PORTSC_PR) != 0) {
        port_reset(emu, p, false);
    }
    if ((v & PORTSC_WPR) != 0) {
        if (!p->usb3) {
            violation(emu, "port %zu: warm reset of a USB 2 port", index + 1);
        } else {
            port_reset(emu, p, true);
        }
    }
    if ((v & PORTSC_LWS) != 0) {
        link_write(emu, p, (v & PORTSC_PLS_MASK) >> PORTSC_PLS_SHIFT);
    }
}

void emu_xhci_plug(struct emu_xhci *emu, uint8_t port, struct model_device *model) {
    struct emu_xhci_port *p = &emu->ports[port - 1];
    if (p->model != NULL) {
        detach(emu, p);
    }
    p->model = model;
    if (model != NULL && port_live(emu, p)) {
        attach(emu, p);
    }
}

bool emu_xhci_wake(struct emu_xhci *emu, uint8_t port) {
    struct emu_xhci_port *p = &emu->ports[port - 1];
    if (p->model == NULL || pls_of(p) != EMU_XHCI_PLS_U3
     || (!p->usb3 && !p->model->remote_wakeup)) {
        return false;
    }
    set_pls(p, EMU_XHCI_PLS_RESUME);
    set_change(emu, p, PORTSC_PLC);
    return true;
}

void emu_xhci_over_current(struct emu_xhci *emu, uint8_t port, bool on) {
    struct emu_xhci_port *p = &emu->ports[port - 1];
    if (on) {
        p->sc |= PORTSC_OCA;
        if (emu->ppc) {
            power_off(emu, p);
        }
    } else {
        p->sc &= ~PORTSC_OCA;
    }
    set_change(emu, p, PORTSC_OCC);
}

void emu_xhci_link(struct emu_xhci *emu, uint8_t port, uint32_t pls) {
    struct emu_xhci_port *p = &emu->ports[port - 1];
    p->action = ACT_NONE;
    p->sc &= ~PORTSC_PED;
    set_pls(p, pls);
    set_change(emu, p, PORTSC_PLC);
}

void emu_xhci_port_error(struct emu_xhci *emu, uint8_t port) {
    struct emu_xhci_port *p = &emu->ports[port - 1];
    p->sc &= ~PORTSC_PED;
    set_change(emu, p, PORTSC_PEC);
}

void emu_xhci_config_error(struct emu_xhci *emu, uint8_t port) {
    set_change(emu, &emu->ports[port - 1], PORTSC_CEC);
}

// Controller state

static void reset_ports(struct emu_xhci *emu) {
    for (size_t i = 0; i < emu->num_ports; i++) {
        struct emu_xhci_port *p = &emu->ports[i];
        bool powered = !emu->ppc || emu->ports_powered;
        p->sc = powered ? PORTSC_PP : 0;
        p->action = ACT_NONE;
        set_pls(p, powered ? EMU_XHCI_PLS_RX_DETECT : EMU_XHCI_PLS_DISABLED);
        if (port_live(emu, p)) {
            // The reset takes the device off the bus for a while.
            schedule(p, ACT_CONNECT, 2 * NS_PER_MS);
        }
    }
}

static void clear_state(struct emu_xhci *emu) {
    for (size_t s = 0; s <= EMU_XHCI_SLOTS; s++) {
        disable_slot(emu, s);
    }
    free(emu->overflow);
    emu->overflow = NULL;
    emu->num_overflow = 0;
    emu->room_overflow = 0;
    emu->full = false;
    emu->seg = 0;
    emu->evt = 0;
    emu->pcs = true;
    emu->ir_pending = false;
    emu->imod_end = 0;
    emu->crr = false;
    emu->cmd.deq = 0;
    emu->cmd.ccs = false;
    emu->cmd_at = 0;
    emu->cmd_waiting = false;
    emu->saved = false;
    emu->lost = false;
}

static void hc_reset(struct emu_xhci *emu) {
    if (running(emu)) {
        emu->hcrst_while_running = true;
        violation(emu, "HCRST while the controller runs");
    }
    emu->frozen = false;
    emu->resets++;
    clear_state(emu);
    emu->usbcmd = USBCMD_HCRST;
    emu->usbsts = USBSTS_HCH | USBSTS_CNR;
    emu->dnctrl = 0;
    emu->crcr = 0;
    emu->dcbaap = 0;
    emu->config = 0;
    emu->iman = 0;
    emu->imod = 4000;
    emu->erstsz = 0;
    emu->erstba = 0;
    emu->erdp = 0;
    emu->halt_end = 0;
    emu->start_end = 0;
    emu->save_end = 0;
    emu->restore_end = 0;
    emu->cnr_end = 0;
    emu->hcrst_end = emu->hcrst_hangs ? 0 : glue_time() + emu->reset_ns;
    reset_ports(emu);
}

static void stopped(struct emu_xhci *emu) {
    emu->usbsts |= USBSTS_HCH;
    emu->crr = false;
}

static void started(struct emu_xhci *emu) {
    emu->usbsts &= ~USBSTS_HCH;
    emu->mfindex_time = glue_time();
    if (emu->dcbaap == 0 || emu->erstba == 0 || (emu->config & 0xff) == 0) {
        violation(emu, "started without its DCBAA, event ring, or slots");
    }
    if ((emu->config & 0xff) > emu->max_slots) {
        violation(emu, "%u slots enabled of %zu", emu->config & 0xff, emu->max_slots);
    }
    // The scratchpad buffers are the controller's from now on.
    if (emu->num_scratch != 0 && emu->dcbaap != 0 && !emu->lost) {
        uint64_t array = rd64(emu, emu->dcbaap);
        size_t page = 4096;
        for (size_t bits = emu->pagesize; bits != 0 && (bits & 1) == 0; bits >>= 1) {
            page <<= 1;
        }
        if (array == 0 || (array & 0x3f) != 0) {
            violation(emu, "no scratchpad buffer array");
        } else {
            for (size_t i = 0; i < emu->num_scratch; i++) {
                uint64_t buf = rd64(emu, array + 8 * i);
                if (buf == 0 || (buf & (page - 1)) != 0) {
                    violation(emu, "scratchpad buffer %zu at %#llx", i, (unsigned long long)buf);
                    continue;
                }
                check_address(emu, buf, "a scratchpad buffer");
                // The whole page is the controller's.
                uint8_t used = 0x5a;
                if (reach(emu, buf, page) != NULL) {
                    dma_write(emu, buf + page - 1, &used, 1);
                }
            }
        }
    }
    // Changes made while halted are reported now.
    for (size_t i = 0; i < emu->num_ports; i++) {
        struct emu_xhci_port *p = &emu->ports[i];
        uint32_t pending = p->sc & PORTSC_CHANGES;
        if (pending != 0) {
            p->sc &= ~pending;
            set_change(emu, p, pending);
        }
    }
}

static uint32_t mfindex(struct emu_xhci *emu) {
    if (running(emu) && !emu->frozen) {
        uint64_t now = glue_time();
        uint64_t ticks = (now - emu->mfindex_time) / MICROFRAME_NS;
        emu->mfindex = (uint32_t)((emu->mfindex + ticks) & 0x3fff);
        emu->mfindex_time += ticks * MICROFRAME_NS;
    }
    return emu->mfindex;
}

// The changes that time brings, which one that stopped without a word sees
// none of.
static void tick(struct emu_xhci *emu) {
    if (emu->frozen) {
        return;
    }
    uint64_t now = glue_time();
    if (emu->hcrst_end != 0 && now >= emu->hcrst_end) {
        emu->hcrst_end = 0;
        emu->usbcmd &= ~USBCMD_HCRST;
        emu->cnr_end = emu->cnr_hangs ? 0 : now + emu->cnr_ns;
    }
    if ((emu->usbcmd & USBCMD_HCRST) == 0 && emu->cnr_end != 0 && now >= emu->cnr_end) {
        emu->cnr_end = 0;
        emu->usbsts &= ~USBSTS_CNR;
    }
    if (emu->halt_end != 0 && now >= emu->halt_end) {
        emu->halt_end = 0;
        stopped(emu);
    }
    if (emu->start_end != 0 && now >= emu->start_end) {
        emu->start_end = 0;
        started(emu);
    }
    if (emu->save_end != 0 && now >= emu->save_end) {
        emu->save_end = 0;
        emu->usbsts &= ~USBSTS_SSS;
        if (emu->save_fails) {
            emu->usbsts |= USBSTS_SRE;
        } else {
            emu->saved = true;
            emu->saved_seg = emu->seg;
            emu->saved_evt = emu->evt;
            emu->saved_pcs = emu->pcs;
        }
    }
    if (emu->restore_end != 0 && now >= emu->restore_end) {
        emu->restore_end = 0;
        emu->usbsts &= ~USBSTS_RSS;
        if (emu->restore_fails || !emu->saved) {
            emu->usbsts |= USBSTS_SRE;
        } else {
            emu->lost = false;
            emu->seg = emu->saved_seg;
            emu->evt = emu->saved_evt;
            emu->pcs = emu->saved_pcs;
        }
    }
    for (size_t i = 0; i < emu->num_ports; i++) {
        struct emu_xhci_port *p = &emu->ports[i];
        if (p->action != ACT_NONE && now >= p->due) {
            port_action(emu, p);
        }
    }
    (void)mfindex(emu);
    update_irq(emu);
}

// Commands

static void command_done(struct emu_xhci *emu, uint64_t trb, int code, uint8_t slot) {
    if (tracing) {
        fprintf(
            stderr, "emu_xhci: command %u done, code %d, slot %u\n",
            (unsigned int)TRB_TYPE(rd32(emu, trb + 12)), code, slot
        );
    }
    uint32_t d[] = {
        (uint32_t)trb, (uint32_t)(trb >> 32), (uint32_t)code << 24,
        (uint32_t)EMU_XHCI_COMMAND_COMPLETION << 10 | (uint32_t)slot << 24
    };
    post(emu, d, false);
}

static struct emu_xhci_slot *cmd_slot(struct emu_xhci *emu, const struct trb *t, size_t *id) {
    *id = t->d[3] >> 24;
    if (*id == 0 || *id > EMU_XHCI_SLOTS || !emu->slots[*id].enabled) {
        return NULL;
    }
    return &emu->slots[*id];
}

static uint64_t input_entry(struct emu_xhci *emu, uint64_t input, size_t index) {
    return input + index * ctx_size(emu);
}

static void ep_load(struct emu_xhci *emu, struct emu_xhci_ep *ep, uint64_t c) {
    uint32_t dw0 = rd32(emu, c);
    uint32_t dw1 = rd32(emu, c + 4);
    uint64_t deq = rd64(emu, c + 8);
    free_streams(ep);
    memset(ep, 0, sizeof(struct emu_xhci_ep));
    ep->state = EP_RUNNING;
    ep->type = (int)((dw1 >> 3) & 7);
    ep->mps = (uint16_t)(dw1 >> 16);
    ep->interval = (uint8_t)(dw0 >> 16);
    size_t pstreams = (dw0 >> 10) & 0x1f;
    ep->lsa = pstreams != 0;
    if (ep->lsa) {
        ep->array = deq & ~(uint64_t)0xf;
        ep->num_streams = (size_t)1 << (pstreams + 1);
        ep->streams = calloc(ep->num_streams, sizeof(struct emu_xhci_ring));
        if (ep->streams == NULL) {
            abort();
        }
        check_address(emu, ep->array, "a stream context array");
        for (size_t s = 1; s < ep->num_streams; s++) {
            uint64_t e = rd64(emu, ep->array + 16 * s);
            ep->streams[s].deq = e & ~(uint64_t)0xf;
            ep->streams[s].ccs = (e & 1) != 0;
            // Contexts of streams not given out may be left empty.
            if (ep->streams[s].deq != 0 && ((e >> 1) & 7) != 1) {
                violation(emu, "stream %zu of type %u", s, (unsigned int)((e >> 1) & 7));
            }
        }
    } else {
        ep->ring.deq = deq & ~(uint64_t)0xf;
        ep->ring.ccs = (deq & 1) != 0;
        check_address(emu, ep->ring.deq, "a transfer ring");
    }
}

static bool ep_ctx_valid(struct emu_xhci *emu, uint64_t c, size_t dci) {
    uint32_t dw0 = rd32(emu, c);
    uint32_t dw1 = rd32(emu, c + 4);
    uint32_t dw4 = rd32(emu, c + 16);
    int type = (int)((dw1 >> 3) & 7);
    size_t pstreams = (dw0 >> 10) & 0x1f;
    if (type == 0 || (dci == 1) != (type == EP_CONTROL)
     || (dci != 1 && ((dci & 1) != 0) != (type >= EP_CONTROL))) {
        violation(emu, "endpoint %zu of type %d", dci, type);
        return false;
    }
    if ((dw1 >> 16) == 0 && type != EP_ISOCH_OUT && type != EP_ISOCH_IN) {
        violation(emu, "endpoint %zu with no packet size", dci);
        return false;
    }
    if ((dw4 & 0xffff) == 0) {
        violation(emu, "endpoint %zu with no average TRB length", dci);
        return false;
    }
    if (pstreams > emu->max_psa || (pstreams != 0 && (dw0 & ((uint32_t)1 << 15)) == 0)) {
        violation(emu, "endpoint %zu with MaxPStreams %zu", dci, pstreams);
        return false;
    }
    if ((rd64(emu, c + 8) & ~(uint64_t)0xf) == 0) {
        violation(emu, "endpoint %zu with no dequeue pointer", dci);
        return false;
    }
    return true;
}

static int address_device(struct emu_xhci *emu, const struct trb *t) {
    size_t id;
    struct emu_xhci_slot *slot = cmd_slot(emu, t, &id);
    if (slot == NULL) {
        return EMU_XHCI_CC_SLOT_NOT_ENABLED;
    }
    if (slot->state != SLOT_ENABLED && slot->state != SLOT_DEFAULT) {
        return EMU_XHCI_CC_CONTEXT_STATE;
    }
    uint64_t input = trb_param(t) & ~(uint64_t)0xf;
    check_address(emu, input, "an input context");
    uint32_t add = rd32(emu, input + 4);
    if ((add & 3) != 3 || rd32(emu, input) != 0) {
        violation(emu, "Address Device with flags %#x", add);
        return EMU_XHCI_CC_PARAMETER;
    }
    if (out_ctx(emu, id) == 0) {
        violation(emu, "Address Device of slot %zu without a device context", id);
        return EMU_XHCI_CC_CONTEXT_STATE;
    }
    uint64_t in_slot = input_entry(emu, input, 1);
    uint64_t in_ep0 = input_entry(emu, input, 2);
    if (!ep_ctx_valid(emu, in_ep0, 1)) {
        return EMU_XHCI_CC_PARAMETER;
    }
    slot->route = rd32(emu, in_slot) & 0xfffff;
    slot->root_port = (uint8_t)(rd32(emu, in_slot + 4) >> 16);
    if (((rd32(emu, in_slot) >> 27) & 0x1f) == 0) {
        violation(emu, "Address Device with no context entries");
    }
    uint8_t address = (uint8_t)id;
    if ((t->d[3] & TRB_BSR) == 0) {
        bool asleep;
        struct model_device *model = slot_model(emu, slot, &asleep);
        if (model == NULL) {
            return EMU_XHCI_CC_TRANSACTION;
        }
        struct model_setup setup = { 0, TENDRIL_REQ_SET_ADDRESS, address, 0, 0 };
        size_t actual;
        int st = asleep ? MODEL_PENDING : model_control(model, &setup, NULL, 0, &actual);
        if (st == MODEL_PENDING) {
            return CMD_WAIT;
        }
        if (st != TENDRIL_OK) {
            return EMU_XHCI_CC_TRANSACTION;
        }
    }
    uint64_t out = out_ctx(emu, id);
    ctx_copy(emu, out, in_slot);
    ctx_copy(emu, out + ctx_size(emu), in_ep0);
    ep_load(emu, &slot->eps[1], in_ep0);
    if ((t->d[3] & TRB_BSR) != 0) {
        slot->state = SLOT_DEFAULT;
        slot->address = 0;
    } else {
        slot->state = SLOT_ADDRESSED;
        slot->address = address;
    }
    sync_slot(emu, id);
    sync_ep(emu, id, 1);
    return EMU_XHCI_CC_SUCCESS;
}

static size_t enabled_eps(const struct emu_xhci_slot *slot) {
    size_t last = 1;
    for (size_t i = 2; i < 32; i++) {
        if (slot->eps[i].state != EP_DISABLED) {
            last = i;
        }
    }
    return last;
}

static int configure_endpoint(struct emu_xhci *emu, const struct trb *t) {
    size_t id;
    struct emu_xhci_slot *slot = cmd_slot(emu, t, &id);
    if (slot == NULL) {
        return EMU_XHCI_CC_SLOT_NOT_ENABLED;
    }
    if (slot->state != SLOT_ADDRESSED && slot->state != SLOT_CONFIGURED) {
        return EMU_XHCI_CC_CONTEXT_STATE;
    }
    if ((t->d[3] & TRB_DC) != 0) {
        for (size_t i = 2; i < 32; i++) {
            disable_ep(emu, id, i);
        }
        slot->state = SLOT_ADDRESSED;
        sync_slot(emu, id);
        return EMU_XHCI_CC_SUCCESS;
    }
    uint64_t input = trb_param(t) & ~(uint64_t)0xf;
    check_address(emu, input, "an input context");
    uint32_t drop = rd32(emu, input);
    uint32_t add = rd32(emu, input + 4);
    if ((drop & 3) != 0 || (add & 2) != 0) {
        violation(emu, "Configure Endpoint with flags %#x %#x", drop, add);
        return EMU_XHCI_CC_PARAMETER;
    }
    for (size_t i = 2; i < 32; i++) {
        if ((add & ((uint32_t)1 << i)) != 0) {
            if (!ep_ctx_valid(emu, input_entry(emu, input, 1 + i), i)) {
                return EMU_XHCI_CC_PARAMETER;
            }
        }
        if ((drop & ((uint32_t)1 << i)) != 0 && (add & ((uint32_t)1 << i)) == 0
         && slot->eps[i].state == EP_DISABLED) {
            violation(emu, "endpoint %zu dropped while disabled", i);
        }
    }
    uint64_t out = out_ctx(emu, id);
    for (size_t i = 2; i < 32; i++) {
        if ((drop & ((uint32_t)1 << i)) != 0) {
            disable_ep(emu, id, i);
        }
    }
    for (size_t i = 2; i < 32; i++) {
        if ((add & ((uint32_t)1 << i)) != 0) {
            uint64_t c = input_entry(emu, input, 1 + i);
            ctx_copy(emu, out + i * ctx_size(emu), c);
            ep_load(emu, &slot->eps[i], c);
            sync_ep(emu, id, i);
        }
    }
    if ((add & 1) != 0) {
        uint64_t in_slot = input_entry(emu, input, 1);
        for (size_t dw = 0; dw < 3; dw++) {
            wr32(emu, out + 4 * dw, rd32(emu, in_slot + 4 * dw));
        }
    }
    size_t entries = (rd32(emu, out) >> 27) & 0x1f;
    if (entries < enabled_eps(slot)) {
        violation(
            emu, "slot %zu: %zu context entries for endpoint %zu",
            id, entries, enabled_eps(slot)
        );
    }
    slot->state = enabled_eps(slot) > 1 ? SLOT_CONFIGURED : SLOT_ADDRESSED;
    sync_slot(emu, id);
    return EMU_XHCI_CC_SUCCESS;
}

static int evaluate_context(struct emu_xhci *emu, const struct trb *t) {
    size_t id;
    struct emu_xhci_slot *slot = cmd_slot(emu, t, &id);
    if (slot == NULL) {
        return EMU_XHCI_CC_SLOT_NOT_ENABLED;
    }
    if (slot->state == SLOT_ENABLED) {
        return EMU_XHCI_CC_CONTEXT_STATE;
    }
    uint64_t input = trb_param(t) & ~(uint64_t)0xf;
    uint32_t add = rd32(emu, input + 4);
    if ((add & ~(uint32_t)3) != 0 || rd32(emu, input) != 0) {
        violation(emu, "Evaluate Context with flags %#x", add);
        return EMU_XHCI_CC_PARAMETER;
    }
    uint64_t out = out_ctx(emu, id);
    if ((add & 2) != 0) {
        uint32_t mps = rd32(emu, input_entry(emu, input, 2) + 4) >> 16;
        uint64_t c = out + ctx_size(emu);
        wr32(emu, c + 4, (rd32(emu, c + 4) & 0xffff) | mps << 16);
        slot->eps[1].mps = (uint16_t)mps;
    }
    if ((add & 1) != 0) {
        uint64_t in_slot = input_entry(emu, input, 1);
        uint32_t ports = rd32(emu, in_slot + 4) & 0xffff;
        wr32(emu, out + 4, (rd32(emu, out + 4) & ~(uint32_t)0xffff) | ports);
    }
    return EMU_XHCI_CC_SUCCESS;
}

static struct emu_xhci_ep *cmd_ep(
    struct emu_xhci *emu,
    const struct trb *t,
    size_t *id,
    size_t *dci
) {
    struct emu_xhci_slot *slot = cmd_slot(emu, t, id);
    *dci = (t->d[3] >> 16) & 0x1f;
    if (slot == NULL || *dci == 0) {
        return NULL;
    }
    return &slot->eps[*dci];
}

// A TRB out of reach is none.
static bool trb_valid(struct emu_xhci *emu, uint64_t addr, bool ccs) {
    return addr != 0 && reach(emu, addr, sizeof(struct trb)) != NULL
        && ((rd32(emu, addr + 12) & TRB_CYCLE) != 0) == ccs;
}

// Follows Link TRBs from `ring` to the next TRB, which may not be valid.
static void skip_links(struct emu_xhci *emu, struct emu_xhci_ring *ring) {
    for (size_t n = 0; n < 4 && trb_valid(emu, ring->deq, ring->ccs); n++) {
        struct trb t = trb_at(emu, ring->deq);
        if (TRB_TYPE(t.d[3]) != TRB_LINK) {
            return;
        }
        if ((t.d[3] & TRB_TC) != 0) {
            ring->ccs = !ring->ccs;
        }
        ring->deq = trb_param(&t) & ~(uint64_t)0xf;
    }
}

static bool gather_td(struct emu_xhci *emu, struct emu_xhci_ring *ring, struct td *td);

// The TD a stopped ring was in, reported as xHCI 1.2, 4.6.9 has it.
static void report_stop(
    struct emu_xhci *emu,
    size_t id,
    size_t dci,
    struct emu_xhci_ring *ring
) {
    skip_links(emu, ring);
    if (!trb_valid(emu, ring->deq, ring->ccs)) {
        return;
    }
    // Stopped after its first TRB moved its data.
    if (emu->stop_mid_td && dci != 1 && gather_td(emu, ring, &td_main) && td_main.count > 1) {
        ring->deq = td_main.addr[1];
        ring->ccs = td_main.ccs[1];
    }
    struct trb t = trb_at(emu, ring->deq);
    int code = emu->stop_code != 0 ? emu->stop_code : EMU_XHCI_CC_STOPPED;
    size_t residual = code == EMU_XHCI_CC_STOPPED_LENGTH_INVALID ? 0 : trb_len(&t);
    if (TRB_TYPE(t.d[3]) == TRB_STATUS || TRB_TYPE(t.d[3]) == TRB_SETUP) {
        residual = 0;
    }
    transfer_event(emu, id, dci, ring->deq, code, residual, false);
}

static int stop_endpoint(struct emu_xhci *emu, const struct trb *t) {
    size_t id;
    size_t dci;
    struct emu_xhci_ep *ep = cmd_ep(emu, t, &id, &dci);
    if (ep == NULL) {
        return EMU_XHCI_CC_SLOT_NOT_ENABLED;
    }
    if (ep->state != EP_RUNNING) {
        return EMU_XHCI_CC_CONTEXT_STATE;
    }
    if (ep->lsa) {
        for (size_t s = 1; s < ep->num_streams; s++) {
            report_stop(emu, id, dci, &ep->streams[s]);
        }
    } else {
        report_stop(emu, id, dci, &ep->ring);
    }
    // A control transfer stopped between its stages goes on from there.
    ep->state = EP_STOPPED;
    ep->td_at = 0;
    sync_ep(emu, id, dci);
    uint64_t c = out_entry(emu, id, dci);
    if (emu->stop_bad_deq && !ep->lsa && c != 0) {
        wr32(emu, c + 8, 0);
        wr32(emu, c + 12, 0);
    }
    return EMU_XHCI_CC_SUCCESS;
}

static int reset_endpoint(struct emu_xhci *emu, const struct trb *t) {
    size_t id;
    size_t dci;
    struct emu_xhci_ep *ep = cmd_ep(emu, t, &id, &dci);
    if (ep == NULL) {
        return EMU_XHCI_CC_SLOT_NOT_ENABLED;
    }
    if ((t->d[3] & TRB_TSP) != 0) {
        emu->tsp_resets++;
    }
    if (ep->state != EP_HALTED) {
        return EMU_XHCI_CC_CONTEXT_STATE;
    }
    ep->state = EP_STOPPED;
    sync_ep(emu, id, dci);
    return EMU_XHCI_CC_SUCCESS;
}

static int set_tr_dequeue(struct emu_xhci *emu, const struct trb *t) {
    size_t id;
    size_t dci;
    struct emu_xhci_ep *ep = cmd_ep(emu, t, &id, &dci);
    if (ep == NULL) {
        return EMU_XHCI_CC_SLOT_NOT_ENABLED;
    }
    if (ep->state != EP_STOPPED && ep->state != EP_ERROR) {
        return EMU_XHCI_CC_CONTEXT_STATE;
    }
    uint64_t param = trb_param(t);
    size_t stream = t->d[2] >> 16;
    struct emu_xhci_ring *ring = &ep->ring;
    if (ep->lsa) {
        if (stream == 0 || stream >= ep->num_streams || ((param >> 1) & 7) != 1) {
            violation(emu, "Set TR Dequeue Pointer of stream %zu", stream);
            return EMU_XHCI_CC_PARAMETER;
        }
        ring = &ep->streams[stream];
    } else if (stream != 0) {
        violation(emu, "Set TR Dequeue Pointer of stream %zu without streams", stream);
        return EMU_XHCI_CC_PARAMETER;
    }
    if ((param & ~(uint64_t)0xf) == 0) {
        return EMU_XHCI_CC_PARAMETER;
    }
    ring->deq = param & ~(uint64_t)0xf;
    ring->ccs = (param & 1) != 0;
    ep->td_at = 0;
    ep->dry = false;
    ep->status_wait = false;
    sync_ep(emu, id, dci);
    return EMU_XHCI_CC_SUCCESS;
}

static int reset_device(struct emu_xhci *emu, const struct trb *t) {
    size_t id;
    struct emu_xhci_slot *slot = cmd_slot(emu, t, &id);
    if (slot == NULL) {
        return EMU_XHCI_CC_SLOT_NOT_ENABLED;
    }
    if (slot->state != SLOT_ADDRESSED && slot->state != SLOT_CONFIGURED) {
        return EMU_XHCI_CC_CONTEXT_STATE;
    }
    for (size_t i = 2; i < 32; i++) {
        disable_ep(emu, id, i);
    }
    slot->eps[1].state = EP_STOPPED;
    sync_ep(emu, id, 1);
    slot->state = SLOT_DEFAULT;
    slot->address = 0;
    uint64_t out = out_ctx(emu, id);
    wr32(emu, out, (rd32(emu, out) & ~((uint32_t)0x1f << 27)) | (uint32_t)1 << 27);
    sync_slot(emu, id);
    return EMU_XHCI_CC_SUCCESS;
}

static int enable_slot(struct emu_xhci *emu, uint8_t *slot) {
    size_t most = emu->config & 0xff;
    for (size_t s = 1; s <= most && s <= EMU_XHCI_SLOTS; s++) {
        if (!emu->slots[s].enabled) {
            disable_slot(emu, s);
            emu->slots[s].enabled = true;
            emu->slots[s].state = SLOT_ENABLED;
            *slot = (uint8_t)s;
            return EMU_XHCI_CC_SUCCESS;
        }
    }
    return EMU_XHCI_CC_NO_SLOTS;
}

// The fault a command or TD takes, decided once, as it may be run again; -1
// for none.
static int pick_cmd_fault(struct emu_xhci *emu, uint8_t type) {
    for (size_t i = 0; i < EMU_XHCI_FAULTS; i++) {
        struct emu_xhci_cmd_fault *f = &emu->cmd_faults[i];
        if (f->type != type) {
            continue;
        }
        if (f->skip != 0) {
            f->skip--;
            continue;
        }
        f->type = 0;
        return (int)i;
    }
    return -1;
}

static int command(struct emu_xhci *emu, const struct trb *t, uint8_t *slot) {
    uint8_t type = (uint8_t)TRB_TYPE(t->d[3]);
    if (emu->cmd_at != emu->cmd.deq) {
        emu->cmd_at = emu->cmd.deq;
        emu->cmd_seen = glue_time();
        emu->commands[type & 31]++;
        emu->cmd_fault = pick_cmd_fault(emu, type);
    }
    *slot = (uint8_t)(t->d[3] >> 24);
    if (emu->lost) {
        violation(emu, "a command while the controller's state is lost");
    }
    if (emu->cmd_fault >= 0) {
        const struct emu_xhci_cmd_fault *f = &emu->cmd_faults[emu->cmd_fault];
        if (f->code == EMU_XHCI_HANG || glue_time() - emu->cmd_seen < f->delay) {
            return CMD_WAIT;
        }
        if (f->code != EMU_XHCI_RUN) {
            // An Enable Slot command made to succeed names the slot it is
            // given.
            if (type == EMU_XHCI_ENABLE_SLOT) {
                *slot = f->slot;
            }
            return f->code;
        }
    }
    switch (type) {
        case EMU_XHCI_ENABLE_SLOT: {
            *slot = 0;
            return enable_slot(emu, slot);
        }
        case EMU_XHCI_DISABLE_SLOT: {
            size_t id;
            if (cmd_slot(emu, t, &id) == NULL) {
                return EMU_XHCI_CC_SLOT_NOT_ENABLED;
            }
            disable_slot(emu, id);
            return EMU_XHCI_CC_SUCCESS;
        }
        case EMU_XHCI_ADDRESS_DEVICE: {
            return address_device(emu, t);
        }
        case EMU_XHCI_CONFIGURE_ENDPOINT: {
            return configure_endpoint(emu, t);
        }
        case EMU_XHCI_EVALUATE_CONTEXT: {
            return evaluate_context(emu, t);
        }
        case EMU_XHCI_RESET_ENDPOINT: {
            return reset_endpoint(emu, t);
        }
        case EMU_XHCI_STOP_ENDPOINT: {
            return stop_endpoint(emu, t);
        }
        case EMU_XHCI_SET_TR_DEQUEUE: {
            return set_tr_dequeue(emu, t);
        }
        case EMU_XHCI_RESET_DEVICE: {
            return reset_device(emu, t);
        }
        default: {
            violation(emu, "command TRB of type %u", type);
            return EMU_XHCI_CC_TRB;
        }
    }
}

static void run_commands(struct emu_xhci *emu) {
    emu->cmd_waiting = false;
    for (size_t n = 0; n < 1024 && emu->crr && !emu->cmd_hold; n++) {
        if (!trb_valid(emu, emu->cmd.deq, emu->cmd.ccs)) {
            return;
        }
        struct trb t = trb_at(emu, emu->cmd.deq);
        if (TRB_TYPE(t.d[3]) == TRB_LINK) {
            if ((t.d[3] & TRB_TC) != 0) {
                emu->cmd.ccs = !emu->cmd.ccs;
            }
            emu->cmd.deq = trb_param(&t) & ~(uint64_t)0xf;
            continue;
        }
        uint8_t slot;
        int code = command(emu, &t, &slot);
        if (code == CMD_WAIT) {
            emu->cmd_waiting = true;
            return;
        }
        command_done(emu, emu->cmd.deq, code, slot);
        emu->cmd.deq += sizeof(struct trb);
    }
}

// xHCI 1.2, 4.6.1.2: the command under way ends as aborted, and the ring stops
// at the next.
static void abort_commands(struct emu_xhci *emu) {
    emu->aborts++;
    if (emu->abort_mode == EMU_XHCI_ABORT_IGNORED || !emu->crr || emu->frozen) {
        return;
    }
    run_commands(emu);
    skip_links(emu, &emu->cmd);
    bool busy = emu->cmd_waiting || (emu->cmd_hold && trb_valid(emu, emu->cmd.deq, emu->cmd.ccs));
    if (busy && emu->abort_mode != EMU_XHCI_ABORT_NO_COMPLETION) {
        command_done(emu, emu->cmd.deq, EMU_XHCI_CC_ABORTED, 0);
        emu->cmd.deq += sizeof(struct trb);
        emu->cmd_at = 0;
    }
    emu->cmd_waiting = false;
    emu->crr = false;
    if (emu->abort_mode != EMU_XHCI_ABORT_NO_STOP_EVENT) {
        command_done(emu, emu->cmd.deq, EMU_XHCI_CC_RING_STOPPED, 0);
    }
}

// Transfers

static bool gather_td(struct emu_xhci *emu, struct emu_xhci_ring *ring, struct td *td) {
    uint64_t addr = ring->deq;
    bool ccs = ring->ccs;
    size_t bytes = 0;
    td->count = 0;
    td->total = 0;
    td->before_link = SIZE_MAX;
    for (;;) {
        if (!trb_valid(emu, addr, ccs)) {
            return false;
        }
        struct trb t = trb_at(emu, addr);
        if (TRB_TYPE(t.d[3]) == TRB_LINK) {
            if ((t.d[3] & TRB_TC) != 0) {
                ccs = !ccs;
            }
            addr = trb_param(&t) & ~(uint64_t)0xf;
            if (td->count != 0) {
                td->before_link = bytes;
            }
            continue;
        }
        if (td->count == MAX_TD_TRBS) {
            return false;
        }
        td->addr[td->count] = addr;
        td->ccs[td->count] = ccs;
        td->trb[td->count] = t;
        td->count++;
        bytes += trb_len(&t);
        addr += sizeof(struct trb);
        if ((t.d[3] & TRB_CH) == 0) {
            break;
        }
    }
    td->total = bytes;
    td->next = addr;
    td->next_ccs = ccs;
    return true;
}

// The TD Size of each TRB (xHCI 1.2, 4.11.2.4; xHCI 0.96 counted the bytes
// left, in KiB).
static void check_td_size(struct emu_xhci *emu, const struct td *td, size_t first, size_t mps) {
    size_t total = 0;
    for (size_t i = first; i < td->count; i++) {
        total += trb_len(&td->trb[i]);
    }
    size_t tdpc = mps == 0 ? 0 : (total + mps - 1) / mps;
    size_t done = 0;
    for (size_t i = first; i < td->count; i++) {
        const struct trb *t = &td->trb[i];
        size_t len = trb_len(t);
        size_t size = (t->d[2] >> 17) & 0x1f;
        done += len;
        bool last = i + 1 == td->count;
        bool ok;
        if (emu->version < 0x100) {
            size_t after = (total - done) >> 10;
            size_t with = (total - done + len) >> 10;
            ok = size == (after < 31 ? after : 31) || size == (with < 31 ? with : 31);
        } else {
            size_t left = mps == 0 ? 0 : tdpc - done / mps;
            size_t want = last ? 0 : left;
            ok = size == (want < 31 ? want : 31);
        }
        if (!ok) {
            emu->td_size_errors++;
            violation(emu, "TD Size %zu in TRB %zu of %zu, %zu bytes", size, i, td->count, total);
            return;
        }
        if (len == 0 || (t->d[3] & TRB_IDT) != 0) {
            continue;
        }
        // A data buffer spans no 64 KiB boundary (xHCI 1.2, 6.4.1).
        uint64_t at = trb_param(t);
        if ((at & 0xffff) + len > 0x10000) {
            violation(emu, "a data buffer at %#llx across 64 KiB", (unsigned long long)at);
        }
        if (!emu->ac64) {
            check_address(emu, at, "a data buffer");
        }
    }
}

static void td_gather(
    struct emu_xhci *emu,
    const struct td *td,
    size_t first,
    size_t last,
    uint8_t *buf
) {
    size_t off = 0;
    for (size_t i = first; i < last; i++) {
        const struct trb *t = &td->trb[i];
        size_t len = trb_len(t);
        if ((t->d[3] & TRB_IDT) != 0) {
            memcpy(buf + off, t->d, len < 8 ? len : 8);
        } else {
            dma_read(emu, trb_param(t), buf + off, len);
        }
        off += len;
    }
}

// Writes `n` bytes into the TD's buffers from TRB `first`; the TRB the data
// ended in, and what was left of it.
static size_t td_scatter(
    struct emu_xhci *emu,
    const struct td *td,
    size_t first,
    size_t last,
    const uint8_t *buf,
    size_t n,
    size_t *residual
) {
    size_t off = 0;
    for (size_t i = first; i < last; i++) {
        size_t len = trb_len(&td->trb[i]);
        size_t take = n - off < len ? n - off : len;
        dma_write(emu, trb_param(&td->trb[i]), buf + off, take);
        off += take;
        if (take < len) {
            *residual = len - take;
            return i;
        }
    }
    *residual = 0;
    return last;
}

static int pick_xfer_fault(struct emu_xhci *emu, struct model_device *model, uint8_t address) {
    for (size_t i = 0; i < EMU_XHCI_FAULTS; i++) {
        struct emu_xhci_xfer_fault *f = &emu->xfer_faults[i];
        if (f->model == NULL || f->model != model || f->address != address) {
            continue;
        }
        if (f->skip != 0) {
            f->skip--;
            continue;
        }
        f->model = NULL;
        return (int)i;
    }
    return -1;
}

// The fault for the TD at the head of the ring, decided once.
static const struct emu_xhci_xfer_fault *td_fault(
    struct emu_xhci *emu,
    struct emu_xhci_ep *ep,
    const struct emu_xhci_ring *ring,
    struct model_device *model,
    uint8_t address
) {
    if (ep->td_at != ring->deq) {
        ep->td_at = ring->deq;
        ep->tds++;
        ep->td_fault = model == NULL ? -1 : pick_xfer_fault(emu, model, address);
    }
    return ep->td_fault < 0 ? NULL : &emu->xfer_faults[ep->td_fault];
}

static void halt_ep(
    struct emu_xhci *emu,
    size_t id,
    size_t dci,
    struct emu_xhci_ep *ep,
    struct emu_xhci_ring *ring,
    uint64_t trb,
    bool ccs
) {
    ep->state = EP_HALTED;
    ring->deq = trb;
    ring->ccs = ccs;
    ep->td_at = 0;
    sync_ep(emu, id, dci);
}

static int model_code(int st) {
    switch (st) {
        case TENDRIL_ERR_STALL: {
            return EMU_XHCI_CC_STALL;
        }
        case TENDRIL_ERR_BABBLE: {
            return EMU_XHCI_CC_BABBLE;
        }
        default: {
            return EMU_XHCI_CC_TRANSACTION;
        }
    }
}

// A failed TD: the event names its first TRB, and a halting error halts the
// endpoint there.
static int td_failed(
    struct emu_xhci *emu,
    size_t id,
    size_t dci,
    struct emu_xhci_ep *ep,
    struct emu_xhci_ring *ring,
    const struct td *td,
    size_t at,
    int code,
    bool halts
) {
    transfer_event(emu, id, dci, td->addr[at], code, trb_len(&td->trb[at]), false);
    if (halts) {
        halt_ep(emu, id, dci, ep, ring, td->addr[at], td->ccs[at]);
        return TD_HALT;
    }
    ring->deq = td->next;
    ring->ccs = td->next_ccs;
    ep->td_at = 0;
    return TD_DONE;
}

static void td_complete(struct emu_xhci_ep *ep, struct emu_xhci_ring *ring, const struct td *td) {
    ring->deq = td->next;
    ring->ccs = td->next_ccs;
    ep->td_at = 0;
}

// A TD that `fault` ends, its event naming the TRB and the bytes left that the
// fault asks for.
static int fault_failed(
    struct emu_xhci *emu,
    size_t id,
    size_t dci,
    struct emu_xhci_ep *ep,
    struct emu_xhci_ring *ring,
    const struct td *td,
    const struct emu_xhci_xfer_fault *fault
) {
    size_t at = fault->trb < td->count ? fault->trb : td->count - 1;
    size_t residual = fault->fixed_residual ? fault->residual : trb_len(&td->trb[at]);
    transfer_event(emu, id, dci, td->addr[at], fault->code, residual, false);
    if (fault->halt) {
        halt_ep(emu, id, dci, ep, ring, td->addr[at], td->ccs[at]);
        return TD_HALT;
    }
    td_complete(ep, ring, td);
    return TD_DONE;
}

static bool td_link_ok(struct emu_xhci *emu, const struct td *td, size_t mps) {
    if (td->before_link == SIZE_MAX || mps == 0 || td->before_link % mps == 0) {
        return true;
    }
    violation(emu, "a Link TRB %zu bytes into a TD, mid-packet", td->before_link);
    return !emu->strict_link;
}

static int run_bulk(
    struct emu_xhci *emu,
    size_t id,
    size_t dci,
    struct emu_xhci_ep *ep,
    struct emu_xhci_ring *ring,
    uint16_t stream,
    struct td *td
) {
    struct emu_xhci_slot *slot = &emu->slots[id];
    bool in = (dci & 1) != 0;
    uint8_t address = ep_address(dci);
    bool asleep;
    struct model_device *model = slot_model(emu, slot, &asleep);
    const struct emu_xhci_xfer_fault *fault = td_fault(emu, ep, ring, model, address);
    uint64_t now = glue_time();
    bool periodic = ep->type == EP_INT_OUT || ep->type == EP_INT_IN;

    if (now < ep->next) {
        return TD_WAIT;
    }
    check_td_size(emu, td, 0, ep->mps);
    if (!td_link_ok(emu, td, ep->mps)) {
        return td_failed(emu, id, dci, ep, ring, td, 0, EMU_XHCI_CC_TRB, true);
    }
    if (model == NULL) {
        return td_failed(emu, id, dci, ep, ring, td, 0, EMU_XHCI_CC_TRANSACTION, true);
    }
    if (asleep) {
        ep->next = now + RETRY_NS;
        return TD_WAIT;
    }
    if (fault != NULL) {
        if (fault->code == EMU_XHCI_HANG) {
            ep->next = now + RETRY_NS;
            return TD_WAIT;
        }
        if (fault->silent) {
            halt_ep(emu, id, dci, ep, ring, td->addr[0], td->ccs[0]);
            return TD_HALT;
        }
        return fault_failed(emu, id, dci, ep, ring, td, fault);
    }
    uint8_t *buf = malloc(td->total == 0 ? 1 : td->total);
    if (buf == NULL) {
        abort();
    }
    if (!in) {
        td_gather(emu, td, 0, td->count, buf);
    }
    size_t actual = 0;
    int st = model_transfer(model, address, stream, buf, td->total, &actual);
    if (st == MODEL_PENDING) {
        free(buf);
        ep->next = now + (periodic ? (MICROFRAME_NS << ep->interval) : RETRY_NS);
        return TD_WAIT;
    }
    if (periodic) {
        ep->next = now + (MICROFRAME_NS << ep->interval);
    }
    if (st != TENDRIL_OK) {
        free(buf);
        return td_failed(emu, id, dci, ep, ring, td, 0, model_code(st), true);
    }
    if (actual > td->total) {
        violation(emu, "a model gave more than the TD holds");
        actual = td->total;
    }
    size_t residual = 0;
    size_t end = td->count;
    if (in) {
        end = td_scatter(emu, td, 0, td->count, buf, actual, &residual);
    }
    free(buf);
    if (end < td->count) {
        // A short packet ends the TD in TRB `end` (xHCI 1.2, 4.10.1.1).
        if ((td->trb[end].d[3] & (TRB_ISP | TRB_IOC)) != 0) {
            transfer_event(emu, id, dci, td->addr[end], EMU_XHCI_CC_SHORT_PACKET, residual, false);
        }
    } else {
        for (size_t i = 0; i < td->count; i++) {
            if ((td->trb[i].d[3] & TRB_IOC) != 0) {
                bool quiet = (td->trb[i].d[3] & TRB_BEI) != 0;
                transfer_event(emu, id, dci, td->addr[i], EMU_XHCI_CC_SUCCESS, 0, quiet);
            }
        }
    }
    td_complete(ep, ring, td);
    return TD_DONE;
}

static uint64_t frame_time(struct emu_xhci *emu, uint32_t frames_ahead) {
    uint64_t now = glue_time();
    uint32_t into = mfindex(emu) & 7;
    return now + (uint64_t)frames_ahead * FRAME_NS - (uint64_t)into * MICROFRAME_NS;
}

static int run_isoch(
    struct emu_xhci *emu,
    size_t id,
    size_t dci,
    struct emu_xhci_ep *ep,
    struct emu_xhci_ring *ring,
    struct td *td
) {
    struct emu_xhci_slot *slot = &emu->slots[id];
    bool in = (dci & 1) != 0;
    uint8_t address = ep_address(dci);
    bool asleep;
    struct model_device *model = slot_model(emu, slot, &asleep);
    const struct trb *first = &td->trb[0];
    size_t last = td->count - 1;

    if (TRB_TYPE(first->d[3]) != TRB_ISOCH) {
        violation(emu, "an isochronous TD starting with a TRB of type %u", TRB_TYPE(first->d[3]));
        return td_failed(emu, id, dci, ep, ring, td, 0, EMU_XHCI_CC_TRB, true);
    }
    if ((first->d[3] & TRB_SIA) == 0) {
        uint32_t frame = (first->d[3] >> 20) & 0x7ff;
        uint32_t now = (mfindex(emu) >> 3) & 0x7ff;
        uint32_t ahead = (frame - now) & 0x7ff;
        if (ahead != 0 && ahead < 1024) {
            ep->next = frame_time(emu, ahead);
            return TD_WAIT;
        }
        if (ahead != 0) {
            // Nothing of the TD moved.
            uint64_t trb = emu->missed_null ? 0 : td->addr[0];
            size_t residual = trb_len(&td->trb[0]);
            if (!emu->missed_silent) {
                transfer_event(emu, id, dci, trb, EMU_XHCI_CC_MISSED_SERVICE, residual, false);
            }
            ep->dry = false;
            td_complete(ep, ring, td);
            return TD_DONE;
        }
    }
    ep->next = 0;
    const struct emu_xhci_xfer_fault *fault = td_fault(emu, ep, ring, model, address);
    check_td_size(emu, td, 0, ep->mps);
    if (fault != NULL && fault->code != EMU_XHCI_HANG) {
        return fault_failed(emu, id, dci, ep, ring, td, fault);
    }
    uint8_t *buf = malloc(td->total == 0 ? 1 : td->total);
    if (buf == NULL) {
        abort();
    }
    size_t actual = 0;
    if (!in) {
        td_gather(emu, td, 0, td->count, buf);
    }
    if (model != NULL && !asleep) {
        int st = model_transfer(model, address, 0, buf, td->total, &actual);
        if (st != TENDRIL_OK) {
            actual = 0;
        }
    }
    if (!in) {
        actual = td->total;
    }
    size_t residual = 0;
    size_t end = td->count;
    if (in) {
        end = td_scatter(emu, td, 0, td->count, buf, actual, &residual);
    }
    free(buf);
    bool quiet = (td->trb[last].d[3] & TRB_BEI) != 0;
    if (end < td->count && (td->trb[end].d[3] & (TRB_ISP | TRB_IOC)) != 0) {
        transfer_event(emu, id, dci, td->addr[end], EMU_XHCI_CC_SHORT_PACKET, residual, quiet);
    } else if (end == td->count && (td->trb[last].d[3] & TRB_IOC) != 0) {
        transfer_event(emu, id, dci, td->addr[last], EMU_XHCI_CC_SUCCESS, 0, quiet);
    }
    ep->dry = false;
    td_complete(ep, ring, td);
    return TD_DONE;
}

// A control transfer, from its setup stage: the device answers it whole, and
// the stages report as their TRBs ask. A status stage not yet given is waited
// for.
static int run_control(
    struct emu_xhci *emu,
    size_t id,
    struct emu_xhci_ep *ep,
    struct emu_xhci_ring *ring,
    struct td *setup_td
) {
    struct emu_xhci_slot *slot = &emu->slots[id];
    const struct trb *s = &setup_td->trb[0];
    if (TRB_TYPE(s->d[3]) != TRB_SETUP || setup_td->count != 1 || (s->d[3] & TRB_IDT) == 0
     || trb_len(s) != 8) {
        violation(emu, "a control TD starting with a TRB of type %u", TRB_TYPE(s->d[3]));
        return td_failed(emu, id, 1, ep, ring, setup_td, 0, EMU_XHCI_CC_TRB, true);
    }
    uint8_t bytes[8];
    memcpy(bytes, s->d, 8);
    struct model_setup setup = {
        bytes[0], bytes[1], (uint16_t)(bytes[2] | bytes[3] << 8),
        (uint16_t)(bytes[4] | bytes[5] << 8), (uint16_t)(bytes[6] | bytes[7] << 8)
    };
    bool in = (setup.request_type & TENDRIL_DIR_IN) != 0;
    uint32_t trt = (s->d[3] >> 16) & 3;
    uint32_t want_trt = 0;
    if (setup.length != 0) {
        want_trt = in ? 3 : 2;
    }
    if (trt != want_trt) {
        violation(emu, "a setup stage of TRT %u for %u bytes", trt, setup.length);
    }

    // The data stage, then the status stage.
    struct emu_xhci_ring after = { setup_td->next, setup_td->next_ccs };
    struct td *data = &td_data;
    data->count = 0;
    data->total = 0;
    if (setup.length != 0) {
        skip_links(emu, &after);
        if (!gather_td(emu, &after, data) || TRB_TYPE(data->trb[0].d[3]) != TRB_DATA) {
            violation(emu, "a setup stage for %u bytes without its data stage", setup.length);
            return td_failed(emu, id, 1, ep, ring, setup_td, 0, EMU_XHCI_CC_TRB, true);
        }
        bool dir_in = (data->trb[0].d[3] & TRB_DIR_IN) != 0;
        if (dir_in != in || data->total != setup.length) {
            violation(emu, "a data stage of %zu bytes for %u", data->total, setup.length);
        }
        check_td_size(emu, data, 0, ep->mps);
        after.deq = data->next;
        after.ccs = data->next_ccs;
    }
    skip_links(emu, &after);

    bool asleep;
    struct model_device *model = slot_model(emu, slot, &asleep);
    const struct emu_xhci_xfer_fault *fault = td_fault(emu, ep, ring, model, 0);
    uint64_t now = glue_time();
    if (now < ep->next) {
        return TD_WAIT;
    }
    if (model == NULL) {
        return td_failed(emu, id, 1, ep, ring, setup_td, 0, EMU_XHCI_CC_TRANSACTION, true);
    }
    if (asleep || (fault != NULL && fault->code == EMU_XHCI_HANG)) {
        ep->next = now + RETRY_NS;
        return TD_WAIT;
    }
    if (fault != NULL && !fault->status) {
        const struct td *at = data->count != 0 ? data : setup_td;
        int r = fault_failed(emu, id, 1, ep, ring, at, fault);
        if (r == TD_DONE) {
            // A transfer that failed without halting goes no further.
            ring->deq = after.deq + sizeof(struct trb);
            ring->ccs = after.ccs;
        }
        return r;
    }
    uint8_t *buf = malloc(setup.length == 0 ? 1 : setup.length);
    if (buf == NULL) {
        abort();
    }
    size_t length = data->total < setup.length ? data->total : setup.length;
    if (!in) {
        td_gather(emu, data, 0, data->count, buf);
    }
    size_t actual = 0;
    int st = model_control(model, &setup, buf, length, &actual);
    if (tracing) {
        fprintf(
            stderr, "emu_xhci: slot %zu setup %02x %02x %04x %04x %04x -> %d %zu\n",
            id, setup.request_type, setup.request, setup.value, setup.index, setup.length, st,
            actual
        );
    }
    if (st == MODEL_PENDING) {
        free(buf);
        ep->next = now + RETRY_NS;
        return TD_WAIT;
    }
    if (st != TENDRIL_OK) {
        free(buf);
        // The stall comes in the data stage, or in the status stage.
        int code = model_code(st);
        if (data->count != 0) {
            return td_failed(emu, id, 1, ep, ring, data, 0, code, true);
        }
        transfer_event(emu, id, 1, after.deq, code, 0, false);
        halt_ep(emu, id, 1, ep, ring, after.deq, after.ccs);
        return TD_HALT;
    }
    if (in && data->count != 0) {
        size_t residual;
        size_t end = td_scatter(emu, data, 0, data->count, buf, actual, &residual);
        if (end < data->count) {
            if ((data->trb[end].d[3] & (TRB_ISP | TRB_IOC)) != 0) {
                transfer_event(
                    emu, id, 1, data->addr[end], EMU_XHCI_CC_SHORT_PACKET, residual, false
                );
            }
        } else if ((data->trb[data->count - 1].d[3] & TRB_IOC) != 0) {
            transfer_event(emu, id, 1, data->addr[data->count - 1], EMU_XHCI_CC_SUCCESS, 0, false);
        }
    } else if (data->count != 0 && (data->trb[data->count - 1].d[3] & TRB_IOC) != 0) {
        transfer_event(emu, id, 1, data->addr[data->count - 1], EMU_XHCI_CC_SUCCESS, 0, false);
    }
    free(buf);
    ep->status_wait = true;
    ep->status_code = EMU_XHCI_CC_SUCCESS;
    ep->status_halt = false;
    if (fault != NULL) {
        ep->status_code = fault->code;
        ep->status_halt = fault->halt;
    }
    ring->deq = after.deq;
    ring->ccs = after.ccs;
    return TD_DONE;
}

static int run_status(struct emu_xhci *emu, size_t id, struct emu_xhci_ep *ep, struct td *td) {
    const struct trb *t = &td->trb[0];
    if (TRB_TYPE(t->d[3]) != TRB_STATUS) {
        violation(emu, "a control transfer with no status stage");
    }
    ep->status_wait = false;
    if ((t->d[3] & TRB_IOC) != 0 || ep->status_code != EMU_XHCI_CC_SUCCESS) {
        transfer_event(emu, id, 1, td->addr[0], ep->status_code, 0, false);
    }
    if (ep->status_halt) {
        halt_ep(emu, id, 1, ep, &ep->ring, td->addr[0], td->ccs[0]);
        return TD_HALT;
    }
    td_complete(ep, &ep->ring, td);
    return TD_DONE;
}

// Runs a ring as far as it goes; whether it waits on something.
static bool run_ring(
    struct emu_xhci *emu,
    size_t id,
    size_t dci,
    struct emu_xhci_ep *ep,
    struct emu_xhci_ring *ring,
    uint16_t stream
) {
    for (size_t n = 0; n < 4096 && ep->state == EP_RUNNING; n++) {
        skip_links(emu, ring);
        if (!trb_valid(emu, ring->deq, ring->ccs)) {
            bool isoch = ep->type == EP_ISOCH_OUT || ep->type == EP_ISOCH_IN;
            if (isoch && !ep->dry && ep->tds != 0) {
                // xHCI 1.2, 4.10.3.1: the ring ran dry.
                ep->dry = true;
                int code = ep->type == EP_ISOCH_IN
                         ? EMU_XHCI_CC_RING_OVERRUN
                         : EMU_XHCI_CC_RING_UNDERRUN;
                transfer_event(emu, id, dci, 0, code, 0, false);
            }
            return false;
        }
        struct trb head = trb_at(emu, ring->deq);
        if (TRB_TYPE(head.d[3]) == TRB_NOOP) {
            if ((head.d[3] & TRB_IOC) != 0) {
                transfer_event(emu, id, dci, ring->deq, EMU_XHCI_CC_SUCCESS, 0, false);
            }
            ring->deq += sizeof(struct trb);
            continue;
        }
        struct td *own = &td_main;
        bool whole = gather_td(emu, ring, own);
        int r;
        if (!whole) {
            r = TD_WAIT;
        } else if (dci == 1 && ep->status_wait) {
            r = run_status(emu, id, ep, own);
        } else if (dci == 1) {
            r = run_control(emu, id, ep, ring, own);
        } else if (ep->type == EP_ISOCH_OUT || ep->type == EP_ISOCH_IN) {
            r = run_isoch(emu, id, dci, ep, ring, own);
        } else {
            r = run_bulk(emu, id, dci, ep, ring, stream, own);
        }
        if (tracing && r == TD_WAIT) {
            fprintf(stderr, "emu_xhci: slot %zu endpoint %zu waits\n", id, dci);
        }
        if (r != TD_DONE) {
            return r == TD_WAIT;
        }
    }
    return false;
}

static void run_transfers(struct emu_xhci *emu) {
    for (size_t id = 1; id <= EMU_XHCI_SLOTS; id++) {
        struct emu_xhci_slot *slot = &emu->slots[id];
        if (!slot->enabled) {
            continue;
        }
        for (size_t dci = 1; dci < 32; dci++) {
            struct emu_xhci_ep *ep = &slot->eps[dci];
            if (ep->state != EP_RUNNING) {
                continue;
            }
            ep->waiting = false;
            if (!ep->lsa) {
                ep->waiting = run_ring(emu, id, dci, ep, &ep->ring, 0);
            } else {
                for (size_t s = 1; s < ep->num_streams; s++) {
                    ep->waiting |= run_ring(emu, id, dci, ep, &ep->streams[s], (uint16_t)s);
                }
            }
        }
    }
}

void emu_xhci_service(struct emu_xhci *emu) {
    tick(emu);
    emu->kicked = false;
    if (!running(emu) || emu->gone || emu->frozen) {
        return;
    }
    run_commands(emu);
    if (!emu->xfer_hold && !emu->lost) {
        run_transfers(emu);
    }
    update_irq(emu);
}

static void doorbell(struct emu_xhci *emu, size_t index, uint32_t v) {
    // A halted controller ignores its doorbells.
    if (!running(emu) || emu->frozen) {
        return;
    }
    emu->kicked = true;
    if (index == 0) {
        if ((v & 0xff) != 0) {
            violation(emu, "command doorbell with target %u", v & 0xff);
        }
        emu->crr = true;
        return;
    }
    size_t dci = v & 0xff;
    if (index > EMU_XHCI_SLOTS || !emu->slots[index].enabled || dci == 0 || dci > 31) {
        violation(emu, "doorbell %zu with target %zu", index, dci);
        return;
    }
    struct emu_xhci_ep *ep = &emu->slots[index].eps[dci];
    if (ep->state == EP_DISABLED) {
        violation(emu, "doorbell of disabled endpoint %zu of slot %zu", dci, index);
        return;
    }
    size_t stream = v >> 16;
    if (tracing) {
        fprintf(
            stderr, "emu_xhci: doorbell %zu target %zu stream %zu, state %d\n",
            index, dci, stream, ep->state
        );
    }
    if (ep->lsa ? (stream == 0 || stream >= ep->num_streams) : stream != 0) {
        violation(emu, "doorbell of stream %zu of endpoint %zu", stream, dci);
    }
    if (ep->state == EP_STOPPED) {
        ep->state = EP_RUNNING;
        sync_ep(emu, index, dci);
    }
    ep->next = 0;
}

// Registers

static uint32_t cap_read(struct emu_xhci *emu, uint32_t off) {
    switch (off) {
        case CAP_CAPLENGTH: {
            return emu->caplength | (uint32_t)emu->version << 16;
        }
        case CAP_HCSPARAMS1: {
            size_t ports = emu->shown_ports == SIZE_MAX ? emu->num_ports : emu->shown_ports;
            return ((uint32_t)emu->max_slots & 0xff) | (emu->hcs1_rest & 0x00ffff00)
                 | ((uint32_t)ports & 0xff) << 24;
        }
        case CAP_HCSPARAMS2: {
            uint32_t hi = (uint32_t)(emu->num_scratch >> 5) & 0x1f;
            uint32_t lo = (uint32_t)emu->num_scratch & 0x1f;
            return (emu->hcs2_rest & 0x041fffff) | hi << 21 | lo << 27;
        }
        case CAP_HCSPARAMS3: {
            return emu->hcs3;
        }
        case CAP_HCCPARAMS1: {
            uint32_t flags = (emu->ac64 ? 1 : 0) | (emu->csz ? 4 : 0) | (emu->ppc ? 8 : 0);
            return flags | (emu->hcc1_rest & 0xff2) | ((uint32_t)emu->max_psa & 0xf) << 12
                 | emu->xecp << 16;
        }
        case CAP_HCCPARAMS2: {
            return emu->hcc2;
        }
        case CAP_DBOFF: {
            return emu->dboff;
        }
        case CAP_RTSOFF: {
            return emu->rtsoff;
        }
        default: {
            return 0;
        }
    }
}

static uint32_t op_read(struct emu_xhci *emu, uint32_t off) {
    switch (off) {
        case OP_USBCMD: {
            return emu->usbcmd;
        }
        case OP_USBSTS: {
            emu_xhci_service(emu);
            if (emu->read_ns != 0) {
                glue_set_now(glue_time() + emu->read_ns);
            }
            return emu->usbsts;
        }
        case OP_PAGESIZE: {
            return emu->pagesize;
        }
        case OP_DNCTRL: {
            return emu->dnctrl;
        }
        case OP_CRCR: {
            bool crr = emu->crr && !emu->crr_lies;
            return crr ? CRCR_CRR : 0;
        }
        case OP_CRCR + 4: {
            return 0;
        }
        case OP_DCBAAP: {
            return (uint32_t)emu->dcbaap;
        }
        case OP_DCBAAP + 4: {
            return (uint32_t)(emu->dcbaap >> 32);
        }
        case OP_CONFIG: {
            return emu->config;
        }
        default: {
            break;
        }
    }
    if (off >= OP_PORTS && off < OP_PORTS + 0x10 * emu->num_ports && (off & 0xf) == 0) {
        struct emu_xhci_port *p = &emu->ports[(off - OP_PORTS) / 0x10];
        if (!port_visible(emu, (off - OP_PORTS) / 0x10)) {
            return p->sc & PORTSC_PP;
        }
        return p->sc & ~PORTSC_WPR;
    }
    return 0;
}

static void command_write(struct emu_xhci *emu, uint32_t v) {
    uint32_t old = emu->usbcmd;
    uint64_t now = glue_time();
    if ((v & USBCMD_HCRST) != 0) {
        hc_reset(emu);
        return;
    }
    emu->usbcmd = (old & USBCMD_HCRST) | (v & USBCMD_RW);
    if (emu->frozen) {
        return;
    }
    if ((v & USBCMD_RS) != 0 && (old & USBCMD_RS) == 0) {
        if ((emu->usbsts & USBSTS_CNR) != 0) {
            violation(emu, "Run/Stop set before the controller was ready");
        }
        emu->halt_end = 0;
        if (emu->start_hangs != 0) {
            emu->start_hangs--;
        } else {
            emu->start_end = now + emu->start_ns;
            if (emu->start_ns == 0) {
                emu->start_end = 0;
                started(emu);
            }
        }
    } else if ((v & USBCMD_RS) == 0 && (old & USBCMD_RS) != 0) {
        emu->start_end = 0;
        if (!emu->halt_hangs) {
            emu->halt_end = now + emu->halt_ns;
            if (emu->halt_ns == 0) {
                emu->halt_end = 0;
                stopped(emu);
            }
        }
    }
    if ((v & USBCMD_CSS) != 0) {
        if (running(emu)) {
            violation(emu, "Save State while running");
        }
        emu->usbsts |= USBSTS_SSS;
        emu->save_end = emu->save_hangs ? 0 : now + emu->save_ns;
    }
    if ((v & USBCMD_CRS) != 0) {
        if (running(emu)) {
            violation(emu, "Restore State while running");
        }
        emu->usbsts |= USBSTS_RSS;
        emu->restore_end = emu->restore_hangs ? 0 : now + emu->save_ns;
    }
}

static void crcr_write(struct emu_xhci *emu, uint64_t v) {
    if (emu->crr) {
        // Only CA and CS mean anything while the ring runs.
        if ((v & (CRCR_CA | CRCR_CS)) != 0) {
            abort_commands(emu);
        }
        return;
    }
    emu->crcr = v;
    emu->cmd.deq = v & ~(uint64_t)0x3f;
    emu->cmd.ccs = (v & CRCR_RCS) != 0;
    emu->cmd_at = 0;
    check_address(emu, emu->cmd.deq, "the command ring");
}

static void op_write(struct emu_xhci *emu, uint32_t off, uint32_t v) {
    switch (off) {
        case OP_USBCMD: {
            command_write(emu, v);
            return;
        }
        case OP_USBSTS: {
            emu->usbsts &= ~(v & USBSTS_RW1C);
            return;
        }
        case OP_DNCTRL: {
            emu->dnctrl = v;
            return;
        }
        case OP_CRCR: {
            emu->crcr_lo = v;
            if (!emu->crcr_64) {
                crcr_write(emu, (emu->crcr & ~(uint64_t)0xffffffff) | v);
            }
            return;
        }
        case OP_CRCR + 4: {
            if (emu->crcr_64) {
                crcr_write(emu, (uint64_t)v << 32 | emu->crcr_lo);
            } else if (!emu->crr) {
                // The pointer's upper half alone, which a running ring
                // ignores.
                emu->crcr = (emu->crcr & 0xffffffff) | (uint64_t)v << 32;
                emu->cmd.deq = (emu->cmd.deq & 0xffffffff) | (uint64_t)v << 32;
            }
            return;
        }
        case OP_DCBAAP: {
            emu->dcbaap = (emu->dcbaap & ~(uint64_t)0xffffffff) | (v & ~(uint32_t)0x3f);
            return;
        }
        case OP_DCBAAP + 4: {
            emu->dcbaap = (emu->dcbaap & 0xffffffff) | (uint64_t)v << 32;
            check_address(emu, emu->dcbaap, "the DCBAA");
            return;
        }
        case OP_CONFIG: {
            if (running(emu)) {
                violation(emu, "CONFIG written while running");
            }
            emu->config = v;
            return;
        }
        default: {
            break;
        }
    }
    if (off >= OP_PORTS && off < OP_PORTS + 0x10 * emu->num_ports && (off & 0xf) == 0) {
        port_write(emu, (off - OP_PORTS) / 0x10, v);
    }
}

static uint32_t rt_read(struct emu_xhci *emu, uint32_t off) {
    switch (off) {
        case 0x00: {
            return mfindex(emu);
        }
        case 0x20: {
            return emu->iman;
        }
        case 0x24: {
            return emu->imod;
        }
        case 0x28: {
            return emu->erstsz;
        }
        case 0x30: {
            return (uint32_t)emu->erstba;
        }
        case 0x34: {
            return (uint32_t)(emu->erstba >> 32);
        }
        case 0x38: {
            return (uint32_t)emu->erdp;
        }
        case 0x3c: {
            return (uint32_t)(emu->erdp >> 32);
        }
        default: {
            return 0;
        }
    }
}

static void rt_write(struct emu_xhci *emu, uint32_t off, uint32_t v) {
    switch (off) {
        case 0x20: {
            uint32_t ip = emu->iman & IMAN_IP & ~(v & IMAN_IP);
            emu->iman = ip | (v & IMAN_IE);
            return;
        }
        case 0x24: {
            emu->imod = v;
            return;
        }
        case 0x28: {
            emu->erstsz = v & 0xffff;
            if (emu->erstsz > 16) {
                violation(emu, "an ERST of %u entries", emu->erstsz);
            }
            return;
        }
        case 0x30: {
            emu->erstba_lo = v & ~(uint32_t)0x3f;
            return;
        }
        case 0x34: {
            if (running(emu)) {
                violation(emu, "ERSTBA written while running");
            }
            emu->erstba = (uint64_t)v << 32 | emu->erstba_lo;
            check_address(emu, emu->erstba, "the ERST");
            emu->seg = 0;
            emu->evt = 0;
            emu->pcs = true;
            emu->full = false;
            emu->num_overflow = 0;
            return;
        }
        case 0x38: {
            emu->erdp_lo = v;
            if ((v & ERDP_EHB) != 0) {
                emu->erdp &= ~ERDP_EHB;
            }
            return;
        }
        case 0x3c: {
            uint64_t ehb = emu->erdp & ERDP_EHB;
            emu->erdp = ((uint64_t)v << 32 | (emu->erdp_lo & ~(uint32_t)0xf)) | ehb;
            events_taken(emu);
            return;
        }
        default: {
            return;
        }
    }
}

// The USB Legacy Support capability: firmware lets go once the OS asks.
static void ext_write(struct emu_xhci *emu, size_t word, uint32_t v) {
    if ((emu->ext[word] & 0xff) == 1) {
        uint32_t keep = emu->ext[word] & ~((uint32_t)1 << 24);
        emu->ext[word] = keep | (v & ((uint32_t)1 << 24));
        if ((v & ((uint32_t)1 << 24)) != 0 && !emu->bios_keeps) {
            emu->ext[word] &= ~((uint32_t)1 << 16);
        }
        if ((v & ((uint32_t)1 << 16)) == 0 && emu->bios_keeps) {
            // Software forcing firmware out.
            emu->ext[word] &= ~((uint32_t)1 << 16);
        }
        return;
    }
    if (word > 0 && (emu->ext[word - 1] & 0xff) == 1) {
        uint32_t status = (uint32_t)7 << 29;
        emu->legacy_ctl = v;
        emu->ext[word] = (emu->ext[word] & ~v & status) | (v & ~status);
    }
}

#define REGS_CAP 0
#define REGS_OP 1
#define REGS_RT 2
#define REGS_DB 3
#define REGS_EXT 4

// The block of registers that offset `off` falls in, and where it starts:
// each runs up to the next, so that registers the capability registers place
// over others are found in the block placed last.
static int regs_at(const struct emu_xhci *emu, uint32_t off, uint32_t *base) {
    const uint32_t bases[] = {
        0, emu->caplength, emu->rtsoff & ~(uint32_t)0x1f, emu->dboff & ~(uint32_t)3,
        EMU_XHCI_EXT
    };
    int regs = REGS_CAP;
    *base = 0;
    for (size_t r = 1; r < sizeof(bases) / sizeof(uint32_t); r++) {
        if (bases[r] <= off && bases[r] >= *base) {
            regs = (int)r;
            *base = bases[r];
        }
    }
    return regs;
}

static uint32_t read32(struct emu_xhci *emu, uint32_t off) {
    tick(emu);
    uint32_t base;
    switch (regs_at(emu, off, &base)) {
        case REGS_CAP: {
            return cap_read(emu, off);
        }
        case REGS_OP: {
            return op_read(emu, off - base);
        }
        case REGS_RT: {
            return rt_read(emu, off - base);
        }
        case REGS_EXT: {
            size_t word = (off - base) / 4;
            if (word >= EMU_XHCI_EXT_WORDS) {
                return 0;
            }
            if ((emu->ext[word] & 0xff) == 1 && emu->bios_keeps) {
                // Firmware holding on takes time.
                glue_set_now(glue_time() + NS_PER_MS);
            }
            return emu->ext[word];
        }
        default: {
            return 0;
        }
    }
}

static void write32(struct emu_xhci *emu, uint32_t off, uint32_t v) {
    tick(emu);
    uint32_t base;
    switch (regs_at(emu, off, &base)) {
        case REGS_OP: {
            op_write(emu, off - base, v);
            return;
        }
        case REGS_RT: {
            rt_write(emu, off - base, v);
            return;
        }
        case REGS_DB: {
            if (off - base < 4 * 256) {
                doorbell(emu, (off - base) / 4, v);
            }
            return;
        }
        case REGS_EXT: {
            if ((off - base) / 4 < EMU_XHCI_EXT_WORDS) {
                ext_write(emu, (off - base) / 4, v);
            }
            return;
        }
        default: {
            return;
        }
    }
}

static uint32_t ones(size_t size) {
    return size >= 4 ? 0xffffffff : ((uint32_t)1 << (8 * size)) - 1;
}

static uint32_t mmio_read(struct glue_device *dev, uint32_t offset, size_t size) {
    struct emu_xhci *emu = CONTAINER(dev, struct emu_xhci, dev);
    if (emu->gone) {
        return ones(size);
    }
    uint32_t at = offset & ~(uint32_t)3;
    uint32_t v = read32(emu, at);
    uint32_t base;
    int regs = regs_at(emu, at, &base);
    if (emu->read_hook != NULL && regs != REGS_CAP
     && (regs != REGS_OP || at - base != OP_PAGESIZE)) {
        v = emu->read_hook(emu, at, v);
    }
    return (v >> (8 * (offset & 3))) & ones(size);
}

static void mmio_write(struct glue_device *dev, uint32_t offset, uint32_t value, size_t size) {
    struct emu_xhci *emu = CONTAINER(dev, struct emu_xhci, dev);
    if (emu->gone) {
        return;
    }
    if (size != 4 || (offset & 3) != 0) {
        violation(emu, "a %zu-byte write at %#x", size, offset);
        return;
    }
    write32(emu, offset, value);
}

static uint32_t pci_read(struct glue_device *dev, uint16_t offset, size_t size) {
    struct emu_xhci *emu = CONTAINER(dev, struct emu_xhci, dev);
    if (emu->gone) {
        return ones(size);
    }
    uint32_t v = 0;
    for (size_t i = 0; i < size && offset + i < sizeof(emu->pci); i++) {
        v |= (uint32_t)emu->pci[offset + i] << (8 * i);
    }
    return v;
}

static void routing_changed(struct emu_xhci *emu) {
    for (size_t i = 0; i < emu->num_ports; i++) {
        struct emu_xhci_port *p = &emu->ports[i];
        bool live = port_live(emu, p);
        bool seen = (p->sc & PORTSC_CCS) != 0 || p->action == ACT_TRAIN;
        if (live && !seen) {
            attach(emu, p);
        } else if (!live && seen) {
            detach(emu, p);
        }
    }
}

static void pci_write(struct glue_device *dev, uint16_t offset, uint32_t value, size_t size) {
    struct emu_xhci *emu = CONTAINER(dev, struct emu_xhci, dev);
    if (emu->gone) {
        return;
    }
    for (size_t i = 0; i < size && offset + i < sizeof(emu->pci); i++) {
        // The identification and the routing masks are read-only.
        size_t at = offset + i;
        if (at < 4 || at == 8 || (at >= 0xd4 && at < 0xd8) || at >= 0xdc) {
            continue;
        }
        emu->pci[at] = (uint8_t)(value >> (8 * i));
    }
    if (offset >= 0xd0 && offset < 0xdc) {
        // Only the ports the masks allow follow.
        for (size_t r = 0; r < 2; r++) {
            size_t reg = r == 0 ? 0xd0 : 0xd8;
            for (size_t b = 0; b < 4; b++) {
                emu->pci[reg + b] &= emu->pci[reg + 4 + b];
            }
        }
        routing_changed(emu);
    }
}

// Set-up

static void put_ext(
    struct emu_xhci *emu,
    size_t *at,
    size_t *prev,
    const uint32_t *words,
    size_t n
) {
    if (*prev != SIZE_MAX) {
        emu->ext[*prev] |= (uint32_t)(*at - *prev) << 8;
    }
    *prev = *at;
    memcpy(&emu->ext[*at], words, n * sizeof(uint32_t));
    *at += n;
}

void emu_xhci_build_ext(struct emu_xhci *emu) {
    memset(emu->ext, 0, sizeof(emu->ext));
    size_t at = 0;
    size_t prev = SIZE_MAX;
    if (emu->legacy) {
        uint32_t legsup[] = {
            1 | (emu->bios_owned ? (uint32_t)1 << 16 : 0),
            (uint32_t)0xe011
        };
        put_ext(emu, &at, &prev, legsup, 2);
    }
    size_t first[] = { 0, 0 };
    size_t count[] = { 0, 0 };
    for (size_t i = 0; i < emu->num_ports; i++) {
        size_t k = emu->ports[i].usb3 ? 1 : 0;
        if (count[k] == 0) {
            first[k] = i + 1;
        }
        count[k]++;
    }
    for (size_t k = 0; k < 2; k++) {
        if (count[k] == 0) {
            continue;
        }
        uint32_t proto[] = {
            2 | (uint32_t)(k == 0 ? 0x0200 : 0x0310) << 16, 0x20425355,
            (uint32_t)first[k] | (uint32_t)count[k] << 8, 0
        };
        put_ext(emu, &at, &prev, proto, 4);
    }
    emu->xecp = EMU_XHCI_EXT / 4;
}

void emu_xhci_init(struct emu_xhci *emu, size_t usb2, size_t usb3) {
    memset(emu, 0, sizeof(struct emu_xhci));
    tracing = getenv("TENDRIL_TEST_TRACE") != NULL;
    emu->dev.read = mmio_read;
    emu->dev.write = mmio_write;
    emu->dev.pci_read = pci_read;
    emu->dev.pci_write = pci_write;
    emu->version = 0x0120;
    emu->num_ports = usb2 + usb3;
    emu->max_slots = 16;
    emu->num_scratch = 2;
    emu->ac64 = true;
    emu->ppc = true;
    emu->max_psa = 4;
    emu->pagesize = 1;
    emu->shown_ports = SIZE_MAX;
    emu->caplength = EMU_XHCI_OP;
    emu->rtsoff = EMU_XHCI_RT;
    emu->dboff = EMU_XHCI_DB;
    // One interrupter, and an IST of 1 and ERST Max of 4.
    emu->hcs1_rest = (uint32_t)1 << 8;
    emu->hcs2_rest = 0x41;
    emu->hcs3 = 0x00a0000a;
    emu->regs_size = EMU_XHCI_REGS_SIZE;
    emu->reset_ns = NS_PER_MS;
    emu->cnr_ns = NS_PER_MS;
    emu->halt_ns = 100000;
    emu->start_ns = 100000;
    emu->port_reset_ns = 10 * NS_PER_MS;
    emu->train_ns = 5 * NS_PER_MS;
    emu->save_ns = NS_PER_MS;
    for (size_t i = 0; i < emu->num_ports; i++) {
        emu->ports[i].usb3 = i >= usb2;
    }
    emu_xhci_build_ext(emu);
    // An xHCI controller of no vendor in particular.
    static const uint8_t id[] = { 0xf4, 0x1a, 0x00, 0x10 };
    memcpy(emu->pci, id, sizeof(id));
    emu->pci[0x08] = 0x01;
    emu->pci[0x09] = 0x30;
    emu->pci[0x0a] = 0x03;
    emu->pci[0x0b] = 0x0c;
    // Every port may be routed to the controller.
    memset(&emu->pci[0xd4], 0xff, 4);
    memset(&emu->pci[0xdc], 0xff, 4);
    clear_state(emu);
    emu->usbsts = USBSTS_HCH;
    emu->imod = 4000;
    reset_ports(emu);
}

void emu_xhci_fini(struct emu_xhci *emu) {
    clear_state(emu);
}

int emu_xhci_add(struct emu_xhci *emu, struct tendril_hc **hc) {
    struct tendril_hc_config config = { 0 };
    config.type = TENDRIL_HC_XHCI;
    config.ctx = &emu->dev;
    config.pci = emu->pci_mode;
    config.irq = emu->irq;
    config.quirks = emu->quirks;
    config.regs_size = emu->regs_size;
    *hc = NULL;
    int st = tendril_hc_add(&config, hc);
    emu->hc = st == TENDRIL_OK ? *hc : NULL;
    return st;
}

void emu_xhci_fail(struct emu_xhci *emu, uint32_t error) {
    emu->usbsts |= error & (USBSTS_HSE | USBSTS_HCE);
    stopped(emu);
}

void emu_xhci_freeze(struct emu_xhci *emu) {
    emu_xhci_service(emu);
    emu->frozen = true;
}

void emu_xhci_power_loss(struct emu_xhci *emu) {
    emu->frozen = false;
    emu->usbcmd = 0;
    emu->usbsts = USBSTS_HCH;
    emu->crcr = 0;
    emu->dcbaap = 0;
    emu->config = 0;
    emu->iman = 0;
    emu->imod = 4000;
    emu->erstsz = 0;
    emu->erstba = 0;
    emu->erdp = 0;
    emu->crr = false;
    emu->lost = true;
    memset(&emu->pci[0xd0], 0, 4);
    memset(&emu->pci[0xd8], 0, 4);
}

struct emu_xhci_cmd_fault *emu_xhci_cmd_fail(
    struct emu_xhci *emu,
    uint8_t type,
    size_t skip,
    uint8_t code
) {
    for (size_t i = 0; i < EMU_XHCI_FAULTS; i++) {
        struct emu_xhci_cmd_fault *f = &emu->cmd_faults[i];
        if (f->type == 0) {
            f->type = type;
            f->skip = skip;
            f->code = code;
            f->slot = 0;
            f->delay = 0;
            return f;
        }
    }
    abort();
}

struct emu_xhci_xfer_fault *emu_xhci_xfer_fail(
    struct emu_xhci *emu,
    struct model_device *model,
    uint8_t address,
    size_t skip,
    uint8_t code,
    bool halt
) {
    for (size_t i = 0; i < EMU_XHCI_FAULTS; i++) {
        struct emu_xhci_xfer_fault *f = &emu->xfer_faults[i];
        if (f->model == NULL) {
            memset(f, 0, sizeof(struct emu_xhci_xfer_fault));
            f->model = model;
            f->address = address;
            f->skip = skip;
            f->code = code;
            f->halt = halt;
            return f;
        }
    }
    abort();
}

// The run loop

static uint64_t next_due(struct emu_xhci *emu, uint64_t now) {
    uint64_t next = UINT64_MAX;
    if (emu->frozen) {
        return next;
    }
    // A doorbell rung since the controller last ran has it run at once.
    if (emu->kicked) {
        return now;
    }
    const uint64_t ends[] = {
        emu->hcrst_end, emu->cnr_end, emu->halt_end, emu->start_end, emu->save_end,
        emu->restore_end
    };
    for (size_t i = 0; i < sizeof(ends) / sizeof(uint64_t); i++) {
        if (ends[i] != 0) {
            next = min64(next, ends[i]);
        }
    }
    for (size_t i = 0; i < emu->num_ports; i++) {
        if (emu->ports[i].action != ACT_NONE) {
            next = min64(next, emu->ports[i].due);
        }
    }
    if (emu->ir_pending) {
        next = min64(next, emu->imod_end);
    }
    if (emu->cmd_waiting) {
        next = min64(next, now + RETRY_NS);
    }
    for (size_t id = 1; id <= EMU_XHCI_SLOTS; id++) {
        if (!emu->slots[id].enabled) {
            continue;
        }
        for (size_t dci = 1; dci < 32; dci++) {
            const struct emu_xhci_ep *ep = &emu->slots[id].eps[dci];
            if (ep->state == EP_RUNNING && ep->waiting) {
                next = min64(next, ep->next > now ? ep->next : now + RETRY_NS);
            }
        }
    }
    return next;
}

static void step(struct emu_xhci *emu, uint64_t end) {
    if (emu->irq && emu_xhci_irq_line(emu)) {
        if (!tendril_hc_irq(emu->hc)) {
            violation(emu, "an interrupt the driver did not take");
            emu->iman &= ~IMAN_IP;
        }
    }
    uint64_t deadline = tendril_hc_poll(emu->hc);
    uint64_t now = glue_now();
    uint64_t next = min64(end, deadline);
    next = min64(next, next_due(emu, now));
    next = min64(next, now + MAX_STEP_NS);
    if (next > now) {
        glue_set_now(next);
    }
}

void emu_xhci_run(struct emu_xhci *emu, uint64_t ms) {
    uint64_t end = glue_now() + ms * NS_PER_MS;
    while (glue_now() < end) {
        step(emu, end);
    }
}

bool emu_xhci_run_until(
    struct emu_xhci *emu,
    bool (*done)(void *ctx),
    void *ctx,
    uint64_t ms
) {
    uint64_t end = glue_now() + ms * NS_PER_MS;
    while (!done(ctx)) {
        if (glue_now() >= end) {
            return false;
        }
        step(emu, end);
    }
    return true;
}

static bool hc_ready(void *ctx) {
    return tendril_hc_ready(ctx);
}

bool emu_xhci_settle(struct emu_xhci *emu, uint64_t ms) {
    return emu_xhci_run_until(emu, hc_ready, emu->hc, ms);
}

// A vendor device

static int dev_control(
    struct model_device *model,
    const struct model_setup *setup,
    uint8_t *data,
    size_t length,
    size_t *actual
) {
    struct emu_xhci_dev *dev = model->ctx;
    (void)data;
    (void)length;
    (void)actual;
    uint8_t recipient = setup->request_type & TENDRIL_RECIP_MASK;
    // USB 3.2 revision 1.1 9.4.9: FUNCTION_SUSPEND, its options in the index's
    // upper byte.
    bool standard = (setup->request_type & TENDRIL_TYPE_MASK) == TENDRIL_TYPE_STANDARD;
    bool suspend = setup->request == TENDRIL_REQ_SET_FEATURE
                && setup->value == TENDRIL_FEATURE_FUNCTION_SUSPEND;
    if (standard && recipient == TENDRIL_RECIP_INTERFACE && suspend) {
        dev->function_wake = ((setup->index >> 8) & 2) != 0;
        return TENDRIL_OK;
    }
    return TENDRIL_ERR_STALL;
}

static int dev_transfer(
    struct model_device *model,
    uint8_t address,
    uint16_t stream,
    uint8_t *data,
    size_t length,
    size_t *actual
) {
    struct emu_xhci_dev *dev = model->ctx;
    for (size_t i = 0; i < dev->num_eps; i++) {
        struct emu_xhci_dev_ep *ep = &dev->eps[i];
        if (ep->address != address) {
            continue;
        }
        dev->last_stream = stream;
        ep->transfers++;
        if ((address & 0x80) == 0) {
            ep->taken += length;
            *actual = length;
            return TENDRIL_OK;
        }
        if (ep->type != TENDRIL_ENDPOINT_XFER_ISOC) {
            if (ep->ready == 0) {
                return MODEL_PENDING;
            }
            if (ep->ready != SIZE_MAX) {
                ep->ready--;
            }
        }
        size_t n = ep->give < length ? ep->give : length;
        for (size_t b = 0; b < n; b++) {
            data[b] = (uint8_t)(b + ep->transfers);
        }
        *actual = n;
        return TENDRIL_OK;
    }
    return TENDRIL_ERR_STALL;
}

static void dev_reset(struct model_device *model) {
    struct emu_xhci_dev *dev = model->ctx;
    dev->function_wake = false;
}

static const struct model_ops dev_ops = { dev_control, dev_transfer, dev_reset };

static void put16(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
}

// A BOS of a USB 2.0 Extension and a SuperSpeed USB Device Capability.
static void make_bos(uint8_t *bos) {
    static const uint8_t desc[] = {
        5, TENDRIL_DT_BOS, 22, 0, 2,
        7, TENDRIL_DT_DEVICE_CAPABILITY, 2, 0x02, 0, 0, 0,
        10, TENDRIL_DT_DEVICE_CAPABILITY, 3, 0, 0x0e, 0, 1, 10, 0xff, 0x07
    };
    memcpy(bos, desc, sizeof(desc));
}

void emu_xhci_dev_init(
    struct emu_xhci_dev *dev,
    int speed,
    const struct emu_xhci_dev_ep *eps,
    size_t count
) {
    memset(dev, 0, sizeof(struct emu_xhci_dev));
    bool ss = speed >= TENDRIL_SPEED_SUPER;
    uint8_t ep0 = 64;
    if (ss) {
        ep0 = 9;
    } else if (speed == TENDRIL_SPEED_LOW) {
        ep0 = 8;
    }
    const uint8_t device[] = {
        18, TENDRIL_DT_DEVICE, 0x00, ss ? 0x03 : 0x02, 0, 0, 0, ep0,
        0x34, 0x12, 0x00, 0x02, 0x00, 0x01, 0, 0, 0, 1
    };
    memcpy(dev->device_desc, device, sizeof(device));
    dev->num_eps = count < EMU_XHCI_DEV_EPS ? count : EMU_XHCI_DEV_EPS;
    memcpy(dev->eps, eps, dev->num_eps * sizeof(struct emu_xhci_dev_ep));
    uint8_t *p = dev->config;
    const uint8_t head[] = {
        9, TENDRIL_DT_CONFIGURATION, 0, 0, 1, 1, 0, 0xc0, 0,
        9, TENDRIL_DT_INTERFACE, 0, 0, (uint8_t)dev->num_eps, TENDRIL_CLASS_VENDOR, 0, 0, 0
    };
    memcpy(p, head, sizeof(head));
    p += sizeof(head);
    for (size_t i = 0; i < dev->num_eps; i++) {
        const struct emu_xhci_dev_ep *ep = &dev->eps[i];
        p[0] = 7;
        p[1] = TENDRIL_DT_ENDPOINT;
        p[2] = ep->address;
        p[3] = ep->type;
        put16(p + 4, ep->mps);
        p[6] = ep->interval;
        p += 7;
        if (ss) {
            p[0] = 6;
            p[1] = TENDRIL_DT_SS_ENDPOINT_COMPANION;
            p[2] = ep->burst;
            p[3] = ep->attributes;
            put16(p + 4, ep->bytes_per_interval);
            p += 6;
        }
    }
    put16(dev->config + 2, (uint16_t)(p - dev->config));
    dev->configs[0] = dev->config;
    dev->device.ops = &dev_ops;
    dev->device.ctx = dev;
    dev->device.speed = speed;
    dev->device.device = dev->device_desc;
    dev->device.configs = dev->configs;
    dev->device.num_configs = 1;
    if (ss) {
        make_bos(dev->bos);
        dev->device.bos = dev->bos;
    }
}

// A SuperSpeed hub

#define SS_C_CONNECTION 0x0001
#define SS_C_OVER_CURRENT 0x0008
#define SS_C_RESET 0x0010
#define SS_C_BH_RESET 0x0020
#define SS_C_LINK_STATE 0x0040

// A link that is not off trains as soon as it sees a device.
static void ss_port_update(struct emu_xhci_ss_hub *hub, size_t index) {
    struct model_hub_port *p = &hub->hub.ports[index];
    if (p->resetting && glue_time() >= p->reset_end) {
        p->resetting = false;
        p->change |= SS_C_RESET | (hub->warm[index] ? SS_C_BH_RESET : 0);
        hub->warm[index] = false;
        p->enabled = p->child != NULL && p->powered;
        p->suspended = false;
        if (p->enabled) {
            model_reset(p->child);
        }
    }
    if (p->child != NULL && p->powered && !p->enabled && !p->resetting && !hub->off[index]) {
        p->enabled = true;
        model_reset(p->child);
    }
}

static uint16_t ss_port_status(struct emu_xhci_ss_hub *hub, size_t index) {
    const struct model_hub_port *p = &hub->hub.ports[index];
    uint16_t st = 0;
    uint16_t link = TENDRIL_SS_LINK_RX_DETECT;
    if (!p->powered || hub->off[index]) {
        link = TENDRIL_SS_LINK_DISABLED;
    } else if (p->suspended) {
        link = TENDRIL_SS_LINK_U3;
    } else if (p->enabled) {
        link = TENDRIL_SS_LINK_U0;
    }
    if (p->enabled) {
        st |= TENDRIL_PORT_STAT_CONNECTION | TENDRIL_PORT_STAT_ENABLE;
    }
    if (p->over_current) {
        st |= TENDRIL_PORT_STAT_OVER_CURRENT;
    }
    if (p->resetting) {
        st |= TENDRIL_PORT_STAT_RESET;
    }
    if (p->powered) {
        st |= TENDRIL_SS_PORT_STAT_POWER;
    }
    return (uint16_t)(st | link << TENDRIL_SS_PORT_STAT_LINK_STATE_SHIFT);
}

static int ss_port_feature(
    struct emu_xhci_ss_hub *hub,
    size_t index,
    bool set,
    uint16_t feature,
    uint8_t param
) {
    struct model_hub_port *p = &hub->hub.ports[index];
    if (!set) {
        if (feature == TENDRIL_PORT_FEAT_POWER) {
            p->powered = false;
            p->enabled = false;
        } else if (feature >= TENDRIL_PORT_FEAT_C_CONNECTION
                && feature <= TENDRIL_PORT_FEAT_C_RESET) {
            p->change &= (uint16_t)~(1 << (feature - TENDRIL_PORT_FEAT_C_CONNECTION));
        } else if (feature == TENDRIL_PORT_FEAT_C_BH_RESET) {
            p->change &= (uint16_t)~SS_C_BH_RESET;
        } else if (feature == TENDRIL_PORT_FEAT_C_LINK_STATE) {
            p->change &= (uint16_t)~SS_C_LINK_STATE;
        }
        return TENDRIL_OK;
    }
    switch (feature) {
        case TENDRIL_PORT_FEAT_POWER: {
            p->powered = true;
            return TENDRIL_OK;
        }
        case TENDRIL_PORT_FEAT_RESET:
        case TENDRIL_PORT_FEAT_BH_RESET: {
            p->resetting = true;
            p->enabled = false;
            hub->warm[index] = feature == TENDRIL_PORT_FEAT_BH_RESET;
            hub->off[index] = false;
            p->reset_end = glue_time() + 10 * NS_PER_MS;
            return TENDRIL_OK;
        }
        case TENDRIL_PORT_FEAT_LINK_STATE: {
            if (param == TENDRIL_SS_LINK_U3) {
                p->suspended = p->enabled;
            } else if (param == TENDRIL_SS_LINK_U0) {
                p->suspended = false;
            } else if (param == TENDRIL_SS_LINK_DISABLED) {
                hub->off[index] = true;
                p->enabled = false;
            } else if (param == TENDRIL_SS_LINK_RX_DETECT) {
                hub->off[index] = false;
            }
            return TENDRIL_OK;
        }
        default: {
            return TENDRIL_OK;
        }
    }
}

static int ss_hub_control(
    struct model_device *model,
    const struct model_setup *setup,
    uint8_t *data,
    size_t length,
    size_t *actual
) {
    struct emu_xhci_ss_hub *hub = model->ctx;
    uint8_t recipient = setup->request_type & TENDRIL_RECIP_MASK;
    if ((setup->request_type & TENDRIL_TYPE_MASK) != TENDRIL_TYPE_CLASS) {
        return TENDRIL_ERR_STALL;
    }
    if (recipient == TENDRIL_RECIP_DEVICE) {
        switch (setup->request) {
            case TENDRIL_HUB_REQ_GET_DESCRIPTOR: {
                *actual = length < sizeof(hub->hub_desc) ? length : sizeof(hub->hub_desc);
                memcpy(data, hub->hub_desc, *actual);
                return TENDRIL_OK;
            }
            case TENDRIL_HUB_REQ_GET_STATUS: {
                *actual = length < 4 ? length : 4;
                memset(data, 0, *actual);
                return TENDRIL_OK;
            }
            case TENDRIL_HUB_REQ_SET_HUB_DEPTH: {
                hub->depth = (uint8_t)setup->value;
                return TENDRIL_OK;
            }
            default: {
                return TENDRIL_OK;
            }
        }
    }
    size_t port = setup->index & 0xff;
    if (recipient != TENDRIL_RECIP_OTHER || port == 0 || port > hub->hub.num_ports) {
        return TENDRIL_ERR_STALL;
    }
    ss_port_update(hub, port - 1);
    switch (setup->request) {
        case TENDRIL_HUB_REQ_GET_STATUS: {
            uint16_t st = ss_port_status(hub, port - 1);
            uint16_t change = hub->hub.ports[port - 1].change;
            uint8_t reply[] = {
                (uint8_t)st, (uint8_t)(st >> 8), (uint8_t)change, (uint8_t)(change >> 8)
            };
            *actual = length < 4 ? length : 4;
            memcpy(data, reply, *actual);
            return TENDRIL_OK;
        }
        case TENDRIL_HUB_REQ_SET_FEATURE:
        case TENDRIL_HUB_REQ_CLEAR_FEATURE: {
            bool set = setup->request == TENDRIL_HUB_REQ_SET_FEATURE;
            uint8_t param = (uint8_t)(setup->index >> 8);
            return ss_port_feature(hub, port - 1, set, setup->value, param);
        }
        default: {
            return TENDRIL_OK;
        }
    }
}

static int ss_hub_transfer(
    struct model_device *model,
    uint8_t address,
    uint16_t stream,
    uint8_t *data,
    size_t length,
    size_t *actual
) {
    struct emu_xhci_ss_hub *hub = model->ctx;
    (void)stream;
    if (address != 0x81) {
        return TENDRIL_ERR_STALL;
    }
    uint8_t bitmap[] = { 0, 0 };
    bool any = false;
    for (size_t i = 0; i < hub->hub.num_ports; i++) {
        ss_port_update(hub, i);
        if (hub->hub.ports[i].change != 0) {
            bitmap[(i + 1) / 8] |= (uint8_t)(1 << ((i + 1) % 8));
            any = true;
        }
    }
    if (!any) {
        return MODEL_PENDING;
    }
    *actual = length < 2 ? length : 2;
    memcpy(data, bitmap, *actual);
    return TENDRIL_OK;
}

static void ss_hub_reset(struct model_device *model) {
    struct emu_xhci_ss_hub *hub = model->ctx;
    for (size_t i = 0; i < hub->hub.num_ports; i++) {
        struct model_hub_port *p = &hub->hub.ports[i];
        p->powered = false;
        p->enabled = false;
        p->suspended = false;
        p->resetting = false;
        p->change = 0;
        hub->off[i] = false;
        hub->warm[i] = false;
    }
}

static const struct model_ops ss_hub_ops = { ss_hub_control, ss_hub_transfer, ss_hub_reset };

void emu_xhci_ss_hub_init(struct emu_xhci_ss_hub *hub, size_t num_ports) {
    memset(hub, 0, sizeof(struct emu_xhci_ss_hub));
    hub->hub.num_ports = num_ports;
    static const uint8_t device[] = {
        18, TENDRIL_DT_DEVICE, 0x00, 0x03, TENDRIL_CLASS_HUB, 0, 3, 9,
        0x34, 0x12, 0x02, 0x00, 0x00, 0x01, 0, 0, 0, 1
    };
    static const uint8_t config[] = {
        9, TENDRIL_DT_CONFIGURATION, 31, 0, 1, 1, 0, 0xe0, 0,
        9, TENDRIL_DT_INTERFACE, 0, 0, 1, TENDRIL_CLASS_HUB, 0, 0, 0,
        7, TENDRIL_DT_ENDPOINT, 0x81, TENDRIL_ENDPOINT_XFER_INT, 2, 0, 8,
        6, TENDRIL_DT_SS_ENDPOINT_COMPANION, 0, 0, 2, 0
    };
    memcpy(hub->device_desc, device, sizeof(device));
    memcpy(hub->config, config, sizeof(config));
    make_bos(hub->bos);
    const uint8_t desc[] = {
        12, TENDRIL_DT_SS_HUB, (uint8_t)num_ports, 0x09, 0, 10, 0, 0, 0, 0, 0, 0
    };
    memcpy(hub->hub_desc, desc, sizeof(desc));
    hub->configs[0] = hub->config;
    hub->hub.device.ops = &ss_hub_ops;
    hub->hub.device.ctx = hub;
    hub->hub.device.speed = TENDRIL_SPEED_SUPER;
    hub->hub.device.device = hub->device_desc;
    hub->hub.device.configs = hub->configs;
    hub->hub.device.num_configs = 1;
    hub->hub.device.bos = hub->bos;
    hub->hub.device.hub = &hub->hub;
}
