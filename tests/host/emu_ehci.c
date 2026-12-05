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

// The models answer whole transfers, so the controller hands each a qTD chain
// up to the qTD that ends its transfer, and isochronous descriptors one
// transaction at a time. Full-speed bus time on a TT is counted in byte times,
// FS_BYTES_PER_UFRAME to a microframe.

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

#include "../../src/core.h"

#define UFRAME_NS ((uint64_t)125000)
#define MS_NS ((uint64_t)1000000)
#define FS_BYTES_PER_UFRAME 188
// Token, handshake, and gaps around a full-speed transaction's data.
#define FS_OVERHEAD 8

// Operational registers (EHCI 1.0, 2.3)
#define OP_USBCMD 0x00
#define OP_USBSTS 0x04
#define OP_USBINTR 0x08
#define OP_FRINDEX 0x0c
#define OP_CTRLDSSEGMENT 0x10
#define OP_PERIODICLISTBASE 0x14
#define OP_ASYNCLISTADDR 0x18
#define OP_CONFIGFLAG 0x40
#define OP_PORTSC 0x44

#define CMD_PSE ((uint32_t)1 << 4)
#define CMD_ASE ((uint32_t)1 << 5)
#define CMD_DEFAULT ((uint32_t)0x00080000)
#define STS_ACK ((uint32_t)0x3f)
#define STS_PSS ((uint32_t)1 << 14)
#define STS_ASS ((uint32_t)1 << 15)

#define PORT_LS_K ((uint32_t)1 << 10)
#define PORT_LS_J ((uint32_t)2 << 10)
#define PORT_RWC (EMU_EHCI_CSC | EMU_EHCI_PEC | EMU_EHCI_OCC)
// Indicator, test control, and wake enables, which the port only keeps.
#define PORT_KEPT ((uint32_t)0x7fc000)
// USB 2.0 7.1.7.5: TDRST, at least 10 ms.
#define PORT_RESET_MIN_NS (10 * MS_NS)

// Link pointers (EHCI 1.0, 3.1)
#define LINK_T ((uint32_t)1)
#define TYPE_ITD 0
#define TYPE_QH 1
#define TYPE_SITD 2

// Queue heads (EHCI 1.0, 3.6), in dwords
#define QH_LINK 0
#define QH_CHAR 1
#define QH_CAP 2
#define QH_CURRENT 3
#define QH_NEXT 4
#define QH_ALT 5
#define QH_TOKEN 6
#define QH_BUF 7
#define QH_BUF_HI 12

#define CHAR_EPS_FS 0
#define CHAR_EPS_LS 1
#define CHAR_EPS_HS 2
#define CHAR_DTC ((uint32_t)1 << 14)
#define CHAR_H ((uint32_t)1 << 15)
#define CHAR_C ((uint32_t)1 << 27)

// qTDs (EHCI 1.0, 3.5), in dwords
#define QTD_NEXT 0
#define QTD_ALT 1
#define QTD_TOKEN 2
#define QTD_BUF 3
#define QTD_BUF_HI 8

#define TOK_MMF ((uint32_t)1 << 2)
#define TOK_XACT ((uint32_t)1 << 3)
#define TOK_BABBLE ((uint32_t)1 << 4)
#define TOK_DBE ((uint32_t)1 << 5)
#define TOK_HALTED ((uint32_t)1 << 6)
#define TOK_ACTIVE ((uint32_t)1 << 7)
#define TOK_PID_OUT 0
#define TOK_PID_IN 1
#define TOK_PID_SETUP 2
#define TOK_CERR_SHIFT 10
#define TOK_IOC ((uint32_t)1 << 15)
#define TOK_BYTES_SHIFT 16
#define TOK_BYTES_MASK ((uint32_t)0x7fff << 16)
#define TOK_DT ((uint32_t)1 << 31)

// iTDs (EHCI 1.0, 3.3), in dwords
#define ITD_TRANS 1
#define ITD_PAGE 9
#define ITD_PAGE_HI 16
#define ITD_ACTIVE ((uint32_t)1 << 31)
#define ITD_DBE ((uint32_t)1 << 30)
#define ITD_BABBLE ((uint32_t)1 << 29)
#define ITD_XACT ((uint32_t)1 << 28)
#define ITD_IOC ((uint32_t)1 << 15)
#define ITD_LENGTH_MASK ((uint32_t)0xfff << 16)

// siTDs (EHCI 1.0, 3.4), in dwords
#define SITD_ENDPOINT 1
#define SITD_SCHEDULE 2
#define SITD_STATE 3
#define SITD_PAGE 4
#define SITD_PAGE_HI 7
#define SITD_ACTIVE ((uint32_t)1 << 7)
#define SITD_ERR ((uint32_t)1 << 6)
#define SITD_DBE ((uint32_t)1 << 5)
#define SITD_BABBLE ((uint32_t)1 << 4)
#define SITD_XACT ((uint32_t)1 << 3)
#define SITD_MMF ((uint32_t)1 << 2)
#define SITD_IOC ((uint32_t)1 << 31)
#define SITD_BYTES_MASK ((uint32_t)0x3ff << 16)

// Most qTDs taken as one transfer, and most descriptors followed in a schedule
// before it counts as a loop.
#define CHAIN_MAX 64
#define WALK_MAX 4096

// Legacy support capability (EHCI 1.0, 5.1)
#define LEGSUP_BIOS 2
#define LEGSUP_OS 3
#define LEGCTLSTS 4
#define LEGCTL_STATUS ((uint32_t)0xe0000000)

static bool tracing(void) {
    static int on = -1;
    if (on < 0) {
        on = getenv("TENDRIL_TEST_TRACE") != NULL;
    }
    return on != 0;
}

static void violation(struct emu_ehci *emu, const char *what) {
    emu->violations++;
    if (tracing()) {
        fprintf(stderr, "emu_ehci: %s\n", what);
    }
}

static struct emu_ehci *emu_of(struct glue_device *dev) {
    return (struct emu_ehci *)(void *)((char *)dev - offsetof(struct emu_ehci, dev));
}

static size_t min_size(size_t a, size_t b) {
    return a < b ? a : b;
}

static size_t lowest(uint32_t mask) {
    size_t n = 0;
    while (n < 32 && (mask & ((uint32_t)1 << n)) == 0) {
        n++;
    }
    return n;
}

static size_t count_bits(uint32_t mask) {
    size_t n = 0;
    for (; mask != 0; mask &= mask - 1) {
        n++;
    }
    return n;
}

// Memory the controller reaches by DMA, as an IOMMU lets it: only within the
// driver's DMA memory and mappings not yet given back. A descriptor is read
// and written whole, at the size of its 64-bit form (EHCI 1.0, Appendix B).
#define QH_BYTES 68
#define QTD_BYTES 52
#define ITD_BYTES 92
#define SITD_BYTES 36
#define FSTN_BYTES 8
#define LIST_BYTES 4096

static uint32_t *words(struct emu_ehci *emu, uint32_t link, size_t size) {
    uint64_t high = emu->ac64 ? (uint64_t)emu->ctrldsseg << 32 : 0;
    return glue_dma_reach("emu_ehci", high | (link & ~(uint32_t)0x1f), size);
}

// By the type a link gives.
static size_t link_bytes(uint32_t link) {
    static const size_t bytes[] = { ITD_BYTES, QH_BYTES, SITD_BYTES, FSTN_BYTES };
    return bytes[(link >> 1) & 3];
}

// Copies `n` bytes at `start` of a buffer whose page pointers are `lo` and
// `hi`, `pages` of them, to or from `data`; false past the last page.
static bool buffer_copy(
    struct emu_ehci *emu,
    const uint32_t *lo,
    const uint32_t *hi,
    size_t pages,
    size_t start,
    uint8_t *data,
    size_t n,
    bool to_memory
) {
    size_t done = 0;
    while (done < n) {
        size_t pos = start + done;
        size_t page = pos >> 12;
        if (page >= pages) {
            violation(emu, "a buffer runs past its last page");
            return false;
        }
        uint64_t base = lo[page] & ~(uint32_t)0xfff;
        if (emu->ac64) {
            base |= (uint64_t)hi[page] << 32;
        }
        size_t in_page = pos & 0xfff;
        size_t take = min_size(4096 - in_page, n - done);
        uint8_t *p = glue_dma_reach("emu_ehci", base + in_page, take);
        if (to_memory) {
            memcpy(p, data + done, take);
        } else {
            memcpy(data + done, p, take);
        }
        done += take;
    }
    return true;
}

static void raise_status(struct emu_ehci *emu, uint32_t bits) {
    uint32_t fresh = bits & ~emu->sts & STS_ACK;
    emu->sts |= bits;
    if (fresh != 0 && emu->lose_irqs != 0) {
        emu->lose_irqs--;
        emu->hidden |= fresh;
    }
}

static void wrote(struct emu_ehci *emu, int kind, uint32_t *desc, size_t index) {
    if (emu->write_hook != NULL) {
        emu->write_hook(emu, kind, desc, index);
    }
}

// Data toggles

static struct emu_ehci_toggle *toggle_of(
    struct emu_ehci *emu,
    struct model_device *model,
    uint8_t endpoint
) {
    struct emu_ehci_toggle *room = NULL;
    for (size_t i = 0; i < EMU_EHCI_TOGGLES; i++) {
        struct emu_ehci_toggle *t = &emu->toggles[i];
        if (t->model == model && t->endpoint == endpoint) {
            return t;
        }
        if (t->model == NULL && room == NULL) {
            room = t;
        }
    }
    if (room == NULL) {
        violation(emu, "too many data toggles");
        room = &emu->toggles[0];
    }
    room->model = model;
    room->endpoint = endpoint;
    room->data1 = false;
    return room;
}

// The device's toggles back to DATA0: all of them, or one endpoint's.
static void forget_toggles(
    struct emu_ehci *emu,
    struct model_device *model,
    bool all,
    uint8_t endpoint
) {
    for (size_t i = 0; i < EMU_EHCI_TOGGLES; i++) {
        struct emu_ehci_toggle *t = &emu->toggles[i];
        if (t->model == model && (all || t->endpoint == endpoint)) {
            t->model = NULL;
        }
    }
}

// SET_INTERFACE sets the toggles of the interface's endpoints, in any of its
// alternate settings, back to DATA0.
static void forget_interface(struct emu_ehci *emu, struct model_device *model, uint16_t number) {
    for (size_t c = 0; c < model->num_configs; c++) {
        const uint8_t *config = model->configs[c];
        if (config[5] != model->configuration) {
            continue;
        }
        size_t size = model_config_length(config);
        int current = -1;
        for (size_t at = 0; at + 2 <= size && config[at] >= 2; at += config[at]) {
            if (config[at + 1] == TENDRIL_DT_INTERFACE && at + 3 <= size) {
                current = config[at + 2];
            } else if (config[at + 1] == TENDRIL_DT_ENDPOINT && current == (int)number
                    && at + 3 <= size) {
                forget_toggles(emu, model, false, config[at + 2]);
            }
        }
    }
}

// What a standard request that succeeded does to the device's toggles.
static void control_done(
    struct emu_ehci *emu,
    struct model_device *model,
    const struct model_setup *setup
) {
    if ((setup->request_type & TENDRIL_TYPE_MASK) != TENDRIL_TYPE_STANDARD) {
        return;
    }
    switch (setup->request) {
        case TENDRIL_REQ_SET_ADDRESS:
        case TENDRIL_REQ_SET_CONFIGURATION: {
            forget_toggles(emu, model, true, 0);
            break;
        }
        case TENDRIL_REQ_SET_INTERFACE: {
            forget_interface(emu, model, setup->index);
            break;
        }
        case TENDRIL_REQ_CLEAR_FEATURE: {
            if ((setup->request_type & TENDRIL_RECIP_MASK) == TENDRIL_RECIP_ENDPOINT
             && setup->value == 0) {
                forget_toggles(emu, model, false, (uint8_t)setup->index);
            }
            break;
        }
        default: {
            break;
        }
    }
}

// Faults

static int take_fault(struct emu_ehci *emu, struct model_device *model, uint8_t endpoint) {
    for (size_t i = 0; i < EMU_EHCI_FAULTS; i++) {
        struct emu_ehci_fault *f = &emu->faults[i];
        if (f->count == 0 || (f->model != NULL && f->model != model)) {
            continue;
        }
        if (f->endpoint != EMU_EHCI_ANY_ENDPOINT && f->endpoint != endpoint) {
            continue;
        }
        f->count--;
        return f->kind;
    }
    return 0;
}

void emu_ehci_fault(
    struct emu_ehci *emu,
    struct model_device *model,
    uint8_t endpoint,
    int kind,
    size_t count
) {
    for (size_t i = 0; i < EMU_EHCI_FAULTS; i++) {
        struct emu_ehci_fault *f = &emu->faults[i];
        if (f->count == 0) {
            f->model = model;
            f->endpoint = endpoint;
            f->kind = kind;
            f->count = count;
            return;
        }
    }
    violation(emu, "too many faults armed");
}

// Root ports

static bool powered(const struct emu_ehci *emu, const struct emu_ehci_port *p) {
    return !emu->ppc || (p->sc & EMU_EHCI_PP) != 0;
}

// Whether this controller, rather than a companion, sees a device on the port.
static bool connected(const struct emu_ehci *emu, const struct emu_ehci_port *p) {
    return p->model != NULL && powered(emu, p) && (p->sc & EMU_EHCI_PO) == 0;
}

static void port_change(struct emu_ehci *emu, struct emu_ehci_port *p, uint32_t bits) {
    p->sc |= bits;
    if (!emu->frozen) {
        raise_status(emu, EMU_EHCI_PCD);
    }
}

static uint32_t portsc(const struct emu_ehci *emu, const struct emu_ehci_port *p) {
    uint32_t sc = p->sc;
    if (!emu->ppc) {
        sc |= EMU_EHCI_PP;
    }
    if (connected(emu, p)) {
        sc |= EMU_EHCI_CCS;
        // EHCI 1.0, 2.3.9: the line status, while the port is not enabled.
        if ((sc & EMU_EHCI_PE) == 0) {
            sc |= p->model->speed == TENDRIL_SPEED_LOW ? PORT_LS_K : PORT_LS_J;
        }
    }
    return sc;
}

// A device that gets its power, or whose port's reset ends, is in the default
// state.
static void device_reset(struct emu_ehci *emu, struct model_device *model) {
    model_reset(model);
    forget_toggles(emu, model, true, 0);
}

static void port_reset_end(struct emu_ehci *emu, struct emu_ehci_port *p) {
    p->sc &= ~EMU_EHCI_PR;
    if (glue_time() - p->reset_start < PORT_RESET_MIN_NS) {
        violation(emu, "a port reset shorter than TDRST");
    }
    if (connected(emu, p)) {
        device_reset(emu, p->model);
        // Only a high-speed device's chirp enables the port (EHCI 1.0, 4.2.2).
        if (p->model->speed == TENDRIL_SPEED_HIGH) {
            p->sc |= EMU_EHCI_PE;
        }
    }
}

static void power_write(struct emu_ehci *emu, struct emu_ehci_port *p, bool on) {
    bool was = connected(emu, p);
    if (on) {
        p->sc |= EMU_EHCI_PP;
        if (connected(emu, p)) {
            device_reset(emu, p->model);
            port_change(emu, p, EMU_EHCI_CSC);
        }
        return;
    }
    // A port without power is in no state, a reset's included.
    p->sc &= ~(EMU_EHCI_PP | EMU_EHCI_PE | EMU_EHCI_SUSPEND | EMU_EHCI_FPR | EMU_EHCI_PR);
    if (was) {
        port_change(emu, p, EMU_EHCI_CSC);
    }
}

static void portsc_write(struct emu_ehci *emu, size_t i, uint32_t v) {
    struct emu_ehci_port *p = &emu->ports[i];
    uint32_t old = p->sc;
    p->sc &= ~(v & PORT_RWC);
    if (((v ^ old) & EMU_EHCI_PO) != 0) {
        if ((v & EMU_EHCI_PO) != 0) {
            // The device leaves this controller's view (EHCI 1.0, 2.3.9: CSC
            // follows every change of the connect status).
            if (connected(emu, p)) {
                port_change(emu, p, EMU_EHCI_CSC);
            }
            p->sc |= EMU_EHCI_PO;
            p->sc &= ~(EMU_EHCI_PE | EMU_EHCI_SUSPEND | EMU_EHCI_FPR | EMU_EHCI_PR);
        } else {
            p->sc &= ~EMU_EHCI_PO;
            if (connected(emu, p)) {
                port_change(emu, p, EMU_EHCI_CSC);
            }
        }
        return;
    }
    if ((old & EMU_EHCI_PO) != 0) {
        return;
    }
    if (emu->ppc && ((v ^ old) & EMU_EHCI_PP) != 0) {
        power_write(emu, p, (v & EMU_EHCI_PP) != 0);
    }
    p->sc = (p->sc & ~PORT_KEPT) | (v & PORT_KEPT);
    // Software disables a port, but cannot enable one.
    if ((v & EMU_EHCI_PE) == 0) {
        p->sc &= ~EMU_EHCI_PE;
    }
    if ((v & EMU_EHCI_PR) != 0 && (old & EMU_EHCI_PR) == 0) {
        p->sc |= EMU_EHCI_PR;
        p->sc &= ~(EMU_EHCI_PE | EMU_EHCI_SUSPEND | EMU_EHCI_FPR);
        p->reset_start = glue_time();
        emu->port_resets[i]++;
        return;
    }
    if ((v & EMU_EHCI_PR) == 0 && (old & EMU_EHCI_PR) != 0) {
        if (!emu->stuck_port_reset) {
            port_reset_end(emu, p);
        }
        return;
    }
    if ((v & EMU_EHCI_FPR) == 0 && (old & EMU_EHCI_FPR) != 0) {
        // EHCI 1.0, 2.3.9: FPR going to zero ends the resume and clears
        // Suspend, which the same write may also ask for.
        p->sc &= ~(EMU_EHCI_FPR | EMU_EHCI_SUSPEND);
        if ((v & EMU_EHCI_SUSPEND) != 0) {
            emu->suspend_rewrites++;
            if (emu->strict_suspend) {
                p->sc |= EMU_EHCI_SUSPEND;
            }
        }
        return;
    }
    if ((v & EMU_EHCI_FPR) != 0 && (old & EMU_EHCI_FPR) == 0) {
        if ((old & EMU_EHCI_SUSPEND) == 0) {
            violation(emu, "a resume of a port not suspended");
        } else {
            p->sc |= EMU_EHCI_FPR;
        }
    }
    if ((v & EMU_EHCI_SUSPEND) != 0 && (old & EMU_EHCI_SUSPEND) == 0) {
        if ((p->sc & EMU_EHCI_PE) == 0) {
            violation(emu, "a suspend of a port not enabled");
        } else {
            p->sc |= EMU_EHCI_SUSPEND;
        }
    }
}

static void configflag_write(struct emu_ehci *emu, uint32_t v) {
    if (v == emu->configflag) {
        return;
    }
    emu->configflag = v;
    for (size_t i = 0; i < emu->num_ports; i++) {
        struct emu_ehci_port *p = &emu->ports[i];
        if (v != 0) {
            p->sc &= ~EMU_EHCI_PO;
            if (connected(emu, p)) {
                port_change(emu, p, EMU_EHCI_CSC);
            }
        } else {
            p->sc |= EMU_EHCI_PO;
            p->sc &= ~(EMU_EHCI_PE | EMU_EHCI_SUSPEND | EMU_EHCI_FPR | EMU_EHCI_PR);
        }
    }
}

// The operational registers back to their values after a reset (EHCI 1.0,
// 2.3): every port the companions', and powered off where software switches
// the power.
static void reset_registers(struct emu_ehci *emu) {
    emu->frozen = false;
    emu->cmd = CMD_DEFAULT;
    emu->sts = 0;
    emu->intr = 0;
    emu->frindex = 0;
    emu->ctrldsseg = 0;
    emu->periodic_base = 0;
    emu->async_addr = 0;
    emu->configflag = 0;
    emu->halted = true;
    emu->hidden = 0;
    emu->active = false;
    for (size_t i = 0; i < EMU_EHCI_PORTS; i++) {
        struct emu_ehci_port *p = &emu->ports[i];
        p->sc = EMU_EHCI_PO | (emu->ppc ? 0 : EMU_EHCI_PP);
    }
    memset(emu->splits, 0, sizeof(emu->splits));
    memset(emu->tts, 0, sizeof(emu->tts));
}

// Routing

struct target {
    struct model_device *model;
    // The high-speed hub whose TT reaches a full- or low-speed device, and its
    // port that leads there.
    struct model_device *tt;
    size_t tt_port;
};

static bool find(
    struct model_device *m,
    uint8_t address,
    struct model_device *tt,
    size_t tt_port,
    size_t depth,
    struct target *t
) {
    if (m->address == address) {
        t->model = m;
        t->tt = tt;
        t->tt_port = tt_port;
        return true;
    }
    if (m->hub == NULL || depth > 6) {
        return false;
    }
    for (size_t port = 1; port <= m->hub->num_ports; port++) {
        struct model_device *child = model_hub_child(m->hub, port);
        if (child == NULL || model_hub_suspended(m->hub, port)) {
            continue;
        }
        struct model_device *child_tt = tt;
        size_t child_port = tt_port;
        if (m->speed == TENDRIL_SPEED_HIGH && child->speed != TENDRIL_SPEED_HIGH) {
            child_tt = m;
            child_port = port;
        }
        if (find(child, address, child_tt, child_port, depth + 1, t)) {
            return true;
        }
    }
    return false;
}

// The device a transaction reaches, as the speed and TT fields of its
// descriptor have it; false where none answers.
static bool route(
    struct emu_ehci *emu,
    uint8_t address,
    uint32_t eps,
    uint8_t hub,
    uint8_t port,
    struct target *t
) {
    bool found = false;
    for (size_t i = 0; i < emu->num_ports && !found; i++) {
        struct emu_ehci_port *p = &emu->ports[i];
        uint32_t off = EMU_EHCI_SUSPEND | EMU_EHCI_FPR | EMU_EHCI_PR;
        if (!connected(emu, p) || (p->sc & EMU_EHCI_PE) == 0 || (p->sc & off) != 0) {
            continue;
        }
        found = find(p->model, address, NULL, 0, 0, t);
    }
    if (!found) {
        return false;
    }
    bool ok;
    switch (eps) {
        case CHAR_EPS_HS: {
            ok = t->model->speed == TENDRIL_SPEED_HIGH;
            break;
        }
        case CHAR_EPS_FS: {
            ok = t->model->speed == TENDRIL_SPEED_FULL;
            break;
        }
        case CHAR_EPS_LS: {
            ok = t->model->speed == TENDRIL_SPEED_LOW;
            break;
        }
        default: {
            ok = false;
            break;
        }
    }
    if (ok && eps != CHAR_EPS_HS) {
        ok = t->tt != NULL && t->tt->address == hub && t->tt_port == port;
    }
    if (!ok) {
        emu->misroutes++;
        if (tracing()) {
            fprintf(
                stderr, "emu_ehci: transaction to %u at speed %u through %u.%u misrouted\n",
                address, eps, hub, port
            );
        }
    }
    return ok;
}

// The TT carrying a split transaction, with its bus time in this frame: on a
// hub with multiple TTs switched on, its port's own.
static struct emu_ehci_tt *tt_of(struct emu_ehci *emu, const struct target *t) {
    struct model_device *hub = t->tt;
    bool multi = hub->device[6] == 2 && hub->alts[0] != 0;
    size_t port = multi ? t->tt_port : 0;
    struct emu_ehci_tt *room = NULL;
    for (size_t i = 0; i < EMU_EHCI_TTS; i++) {
        struct emu_ehci_tt *tt = &emu->tts[i];
        if (tt->hub == hub && tt->port == port) {
            room = tt;
            break;
        }
        if (room == NULL && (tt->hub == NULL || tt->frame != emu->frames)) {
            room = tt;
        }
    }
    if (room == NULL) {
        room = &emu->tts[0];
    }
    if (room->hub != hub || room->port != port || room->frame != emu->frames) {
        room->hub = hub;
        room->port = port;
        room->frame = emu->frames;
        room->busy = 0;
    }
    return room;
}

// When a split transaction started in microframe `uf` ends on its TT's bus.
static size_t tt_schedule(
    struct emu_ehci *emu,
    const struct target *t,
    uint32_t uf,
    size_t bytes
) {
    struct emu_ehci_tt *tt = tt_of(emu, t);
    size_t cost = bytes + FS_OVERHEAD;
    if (t->model->speed == TENDRIL_SPEED_LOW) {
        cost *= 8;
    }
    size_t start = (uf + 1) * FS_BYTES_PER_UFRAME;
    if (tt->busy > start) {
        start = tt->busy;
    }
    tt->busy = start + cost;
    return tt->busy;
}

static struct emu_ehci_split *split_find(struct emu_ehci *emu, uint32_t desc) {
    for (size_t i = 0; i < EMU_EHCI_SPLITS; i++) {
        if (emu->splits[i].used && emu->splits[i].desc == desc) {
            return &emu->splits[i];
        }
    }
    return NULL;
}

static struct emu_ehci_split *split_new(struct emu_ehci *emu, uint32_t desc, uint32_t uf) {
    for (size_t i = 0; i < EMU_EHCI_SPLITS; i++) {
        struct emu_ehci_split *s = &emu->splits[i];
        if (!s->used) {
            memset(s, 0, sizeof(struct emu_ehci_split));
            s->used = true;
            s->desc = desc;
            s->frame = emu->frames;
            s->start = uf;
            return s;
        }
    }
    violation(emu, "too many split transactions");
    return NULL;
}

// Queue heads and qTDs

// A transaction's outcome, as the controller writes it back.
#define OUT_NAK 0
#define OUT_DONE 1
#define OUT_HALT 2
#define OUT_RETRY 3

struct outcome {
    int kind;
    uint32_t bits;
    size_t actual;
    size_t packets;
};

// The qTDs of a transfer from the one the overlay holds, up to the one with
// IOC, with their tokens as the controller sees them.
struct chain {
    size_t n;
    uint32_t addr[CHAIN_MAX];
    uint32_t *qtd[CHAIN_MAX];
    uint32_t token[CHAIN_MAX];
    size_t length[CHAIN_MAX];
};

static void gather(struct emu_ehci *emu, uint32_t *qh, struct chain *c) {
    uint32_t a = qh[QH_CURRENT];
    c->n = 0;
    for (;;) {
        uint32_t *q = words(emu, a, QTD_BYTES);
        uint32_t tok = c->n == 0 ? qh[QH_TOKEN] : q[QTD_TOKEN];
        c->addr[c->n] = a & ~(uint32_t)0x1f;
        c->qtd[c->n] = q;
        c->token[c->n] = tok;
        c->length[c->n] = (tok & TOK_BYTES_MASK) >> TOK_BYTES_SHIFT;
        c->n++;
        if ((tok & TOK_IOC) != 0 || c->n == CHAIN_MAX || (q[QTD_NEXT] & LINK_T) != 0) {
            return;
        }
        if ((words(emu, q[QTD_NEXT], QTD_BYTES)[QTD_TOKEN] & TOK_ACTIVE) == 0) {
            return;
        }
        a = q[QTD_NEXT];
    }
}

static uint32_t pid_of(uint32_t token) {
    return (token >> 8) & 3;
}

static bool qtd_copy(
    struct emu_ehci *emu,
    const uint32_t *qtd,
    uint8_t *data,
    size_t n,
    bool to_memory
) {
    return buffer_copy(
        emu, qtd + QTD_BUF, qtd + QTD_BUF_HI, 5, qtd[QTD_BUF] & 0xfff, data, n, to_memory
    );
}

// The overlay takes on a qTD's state (EHCI 1.0, 4.10.2).
static void overlay(uint32_t *qh, uint32_t addr, const uint32_t *qtd, uint32_t token) {
    qh[QH_CURRENT] = addr;
    qh[QH_NEXT] = qtd[QTD_NEXT];
    qh[QH_ALT] = qtd[QTD_ALT];
    qh[QH_TOKEN] = token;
    for (size_t i = 0; i < 5; i++) {
        qh[QH_BUF + i] = qtd[QTD_BUF + i];
        qh[QH_BUF_HI + i] = qtd[QTD_BUF_HI + i];
    }
}

// Advance Queue (EHCI 1.0, 4.10.2): the next qTD, or the alternate one after a
// short packet, goes into the overlay if it is active.
static bool advance(struct emu_ehci *emu, uint32_t *qh) {
    uint32_t tok = qh[QH_TOKEN];
    uint32_t alt = qh[QH_ALT];
    uint32_t next = qh[QH_NEXT];
    if ((tok & TOK_BYTES_MASK) != 0 && (alt & LINK_T) == 0) {
        next = alt;
    }
    if ((next & LINK_T) != 0) {
        return false;
    }
    const uint32_t *q = words(emu, next, QTD_BYTES);
    if ((q[QTD_TOKEN] & TOK_ACTIVE) == 0) {
        return false;
    }
    uint32_t dt = (qh[QH_CHAR] & CHAR_DTC) != 0 ? q[QTD_TOKEN] & TOK_DT : tok & TOK_DT;
    overlay(qh, next & ~(uint32_t)0x1f, q, (q[QTD_TOKEN] & ~TOK_DT) | dt);
    return true;
}

// The qTDs of the chain up to `k`, and the overlay, were written back.
static void wrote_chain(struct emu_ehci *emu, uint32_t *qh, const struct chain *c, size_t k) {
    for (size_t i = 0; i <= k; i++) {
        wrote(emu, EMU_EHCI_WROTE_QTD, c->qtd[i], 0);
    }
    wrote(emu, EMU_EHCI_WROTE_QH, qh, 0);
}

static bool qh_target(struct emu_ehci *emu, const uint32_t *qh, struct target *t) {
    uint32_t ch = qh[QH_CHAR];
    uint32_t cap = qh[QH_CAP];
    return route(
        emu, (uint8_t)(ch & 0x7f), (ch >> 12) & 3, (uint8_t)((cap >> 16) & 0x7f),
        (uint8_t)((cap >> 23) & 0x7f), t
    );
}

// A transaction error, or a data buffer error: retried while the error count
// lasts (EHCI 1.0, 4.15.1.1).
static void retry(struct emu_ehci *emu, uint32_t *qh, const struct chain *c, uint32_t bits) {
    uint32_t tok = qh[QH_TOKEN] | bits;
    uint32_t cerr = (tok >> TOK_CERR_SHIFT) & 3;
    if (cerr != 0) {
        cerr--;
        tok = (tok & ~((uint32_t)3 << TOK_CERR_SHIFT)) | cerr << TOK_CERR_SHIFT;
        if (cerr == 0) {
            tok = (tok | TOK_HALTED) & ~TOK_ACTIVE;
            raise_status(emu, EMU_EHCI_ERRINT);
        }
    }
    qh[QH_TOKEN] = tok;
    c->qtd[0][QTD_TOKEN] = tok;
    wrote_chain(emu, qh, c, 0);
}

// The qTD at `k` of the chain halts, those before it done.
static void halt_at(
    struct emu_ehci *emu,
    uint32_t *qh,
    const struct chain *c,
    size_t k,
    uint32_t bits
) {
    for (size_t i = 0; i < k; i++) {
        c->qtd[i][QTD_TOKEN] = c->token[i] & ~(TOK_ACTIVE | TOK_BYTES_MASK);
    }
    uint32_t tok = (c->token[k] | TOK_HALTED | bits) & ~TOK_ACTIVE;
    c->qtd[k][QTD_TOKEN] = tok;
    overlay(qh, c->addr[k], c->qtd[k], tok);
    raise_status(emu, EMU_EHCI_ERRINT);
    wrote_chain(emu, qh, c, k);
}

static size_t packets_of(size_t bytes, size_t mps) {
    if (bytes == 0 || mps == 0) {
        return 1;
    }
    return (bytes + mps - 1) / mps;
}

// Runs a bulk or interrupt transfer's transactions with the device; the
// device's toggle moves on with what it took or gave.
static bool transact(
    struct emu_ehci *emu,
    const uint32_t *qh,
    const struct chain *c,
    struct target *t,
    struct outcome *o
) {
    uint32_t ch = qh[QH_CHAR];
    bool in = pid_of(c->token[0]) == TOK_PID_IN;
    uint8_t endpoint = (uint8_t)(((ch >> 8) & 0xf) | (in ? 0x80 : 0));
    size_t mps = (ch >> 16) & 0x7ff;
    o->kind = OUT_RETRY;
    o->bits = TOK_XACT;
    o->actual = 0;
    o->packets = 0;
    if (!qh_target(emu, qh, t)) {
        return false;
    }
    switch (take_fault(emu, t->model, endpoint)) {
        case EMU_EHCI_FAULT_XACT:
        case EMU_EHCI_FAULT_ERR:
        case EMU_EHCI_FAULT_MMF: {
            return true;
        }
        case EMU_EHCI_FAULT_DBE: {
            o->bits = TOK_DBE;
            return true;
        }
        case EMU_EHCI_FAULT_BABBLE: {
            o->kind = OUT_HALT;
            o->bits = TOK_BABBLE;
            return true;
        }
        default: {
            break;
        }
    }
    size_t total = 0;
    for (size_t i = 0; i < c->n; i++) {
        total += c->length[i];
    }
    uint8_t *buf = calloc(total + 1, 1);
    if (buf == NULL) {
        abort();
    }
    size_t at = 0;
    for (size_t i = 0; !in && i < c->n; i++) {
        qtd_copy(emu, c->qtd[i], buf + at, c->length[i], false);
        at += c->length[i];
    }
    size_t actual = 0;
    int st = model_transfer(t->model, endpoint, 0, buf, total, &actual);
    switch (st) {
        case MODEL_PENDING: {
            o->kind = OUT_NAK;
            break;
        }
        case TENDRIL_OK: {
            if (actual > total) {
                violation(emu, "a model gave more than asked");
                actual = total;
            }
            if (!in) {
                actual = total;
                for (size_t i = 0; i < c->n; i++) {
                    o->packets += packets_of(c->length[i], mps);
                }
            } else if (actual == total) {
                for (size_t i = 0; i < c->n; i++) {
                    o->packets += c->length[i] == 0 ? 1 : packets_of(c->length[i], mps);
                }
            } else {
                o->packets = mps != 0 ? actual / mps + 1 : 1;
            }
            at = 0;
            for (size_t i = 0; in && i < c->n && at < actual; i++) {
                size_t n = min_size(c->length[i], actual - at);
                qtd_copy(emu, c->qtd[i], buf + at, n, true);
                at += n;
            }
            o->kind = OUT_DONE;
            o->actual = actual;
            uint32_t dt = (ch & CHAR_DTC) != 0 ? c->token[0] : qh[QH_TOKEN];
            bool host = (dt & TOK_DT) != 0;
            struct emu_ehci_toggle *tg = toggle_of(emu, t->model, endpoint);
            if (tg->data1 != host) {
                emu->toggle_errors++;
                if (tracing()) {
                    fprintf(stderr, "emu_ehci: toggle mismatch on %02x\n", endpoint);
                }
            }
            tg->data1 = host != ((o->packets & 1) != 0);
            break;
        }
        case TENDRIL_ERR_STALL: {
            o->kind = OUT_HALT;
            o->bits = 0;
            break;
        }
        case TENDRIL_ERR_BABBLE: {
            o->kind = OUT_HALT;
            o->bits = TOK_BABBLE;
            break;
        }
        case TENDRIL_ERR_OVERRUN: {
            o->bits = TOK_DBE;
            break;
        }
        default: {
            break;
        }
    }
    free(buf);
    return true;
}

// Writes a transaction's outcome back to the qTDs and the overlay.
static void apply(
    struct emu_ehci *emu,
    uint32_t *qh,
    const struct chain *c,
    const struct outcome *o
) {
    switch (o->kind) {
        case OUT_NAK: {
            return;
        }
        case OUT_RETRY: {
            retry(emu, qh, c, o->bits);
            return;
        }
        case OUT_HALT: {
            halt_at(emu, qh, c, 0, o->bits);
            return;
        }
        default: {
            break;
        }
    }
    size_t k = c->n - 1;
    size_t left = 0;
    size_t rest = o->actual;
    for (size_t i = 0; i < c->n; i++) {
        if (rest < c->length[i]) {
            k = i;
            left = c->length[i] - rest;
            break;
        }
        rest -= c->length[i];
    }
    for (size_t i = 0; i < k; i++) {
        c->qtd[i][QTD_TOKEN] = c->token[i] & ~(TOK_ACTIVE | TOK_BYTES_MASK);
    }
    uint32_t tok = (c->token[k] & ~(TOK_ACTIVE | TOK_BYTES_MASK))
                 | (uint32_t)left << TOK_BYTES_SHIFT;
    if ((qh[QH_CHAR] & CHAR_DTC) == 0) {
        bool dt = ((qh[QH_TOKEN] & TOK_DT) != 0) != ((o->packets & 1) != 0);
        tok = (tok & ~TOK_DT) | (dt ? TOK_DT : 0);
    }
    c->qtd[k][QTD_TOKEN] = tok;
    overlay(qh, c->addr[k], c->qtd[k], tok);
    // EHCI 1.0, 2.3.2: a short packet interrupts as IOC does.
    if (left != 0 || (c->token[k] & TOK_IOC) != 0) {
        raise_status(emu, EMU_EHCI_USBINT);
    }
    wrote_chain(emu, qh, c, k);
}

// A control transfer: SETUP, the data stage, and the status stage, the last
// with IOC.
static void control(struct emu_ehci *emu, uint32_t *qh, const struct chain *c) {
    uint32_t ch = qh[QH_CHAR];
    size_t mps = (ch >> 16) & 0x7ff;
    size_t last = c->n - 1;
    if (c->n < 2 || (c->token[last] & TOK_IOC) == 0) {
        violation(emu, "a control transfer without a status stage");
        halt_at(emu, qh, c, 0, 0);
        return;
    }
    if (((ch >> 12) & 3) != CHAR_EPS_HS && (ch & CHAR_C) == 0) {
        violation(emu, "a full- or low-speed control endpoint without C");
    }
    if ((ch & CHAR_DTC) == 0) {
        violation(emu, "a control endpoint taking toggles from the overlay");
    }
    uint8_t raw[8] = { 0 };
    if (c->length[0] != 8) {
        violation(emu, "a SETUP of other than 8 bytes");
    }
    qtd_copy(emu, c->qtd[0], raw, 8, false);
    struct model_setup setup = {
        raw[0], raw[1], (uint16_t)(raw[2] | raw[3] << 8), (uint16_t)(raw[4] | raw[5] << 8),
        (uint16_t)(raw[6] | raw[7] << 8)
    };
    bool in = (setup.request_type & TENDRIL_DIR_IN) != 0;
    bool dt = true;
    size_t total = 0;
    for (size_t i = 1; i < last; i++) {
        if (pid_of(c->token[i]) != (in ? TOK_PID_IN : TOK_PID_OUT)) {
            violation(emu, "a data stage in the wrong direction");
        }
        if (((c->token[i] & TOK_DT) != 0) != dt) {
            emu->toggle_errors++;
        }
        dt = dt != ((packets_of(c->length[i], mps) & 1) != 0);
        total += c->length[i];
    }
    uint32_t status_pid = last == 1 || !in ? TOK_PID_IN : TOK_PID_OUT;
    if (pid_of(c->token[last]) != status_pid) {
        violation(emu, "a status stage in the wrong direction");
    }
    if ((c->token[last] & TOK_DT) == 0) {
        emu->toggle_errors++;
    }
    struct target t;
    if (!qh_target(emu, qh, &t)) {
        retry(emu, qh, c, TOK_XACT);
        return;
    }
    switch (take_fault(emu, t.model, 0)) {
        case EMU_EHCI_FAULT_XACT:
        case EMU_EHCI_FAULT_ERR:
        case EMU_EHCI_FAULT_MMF: {
            retry(emu, qh, c, TOK_XACT);
            return;
        }
        case EMU_EHCI_FAULT_DBE: {
            retry(emu, qh, c, TOK_DBE);
            return;
        }
        case EMU_EHCI_FAULT_BABBLE: {
            halt_at(emu, qh, c, 1, TOK_BABBLE);
            return;
        }
        default: {
            break;
        }
    }
    uint8_t *buf = calloc(total + 1, 1);
    if (buf == NULL) {
        abort();
    }
    size_t at = 0;
    for (size_t i = 1; !in && i < last; i++) {
        qtd_copy(emu, c->qtd[i], buf + at, c->length[i], false);
        at += c->length[i];
    }
    size_t actual = 0;
    int st = model_control(t.model, &setup, buf, total, &actual);
    switch (st) {
        case MODEL_PENDING: {
            break;
        }
        case TENDRIL_OK: {
            if (actual > total) {
                violation(emu, "a model gave more than asked");
                actual = total;
            }
            if (!in) {
                actual = total;
            }
            // SETUP and the data stage now, the status stage at the next
            // visit; a short packet skips the rest of the data stage there.
            size_t k = 0;
            uint32_t tok = c->token[0] & ~(TOK_ACTIVE | TOK_BYTES_MASK);
            c->qtd[0][QTD_TOKEN] = tok;
            at = 0;
            for (size_t i = 1; i < last; i++) {
                size_t n = min_size(c->length[i], actual - at);
                if (in) {
                    qtd_copy(emu, c->qtd[i], buf + at, n, true);
                }
                at += n;
                uint32_t left = (uint32_t)(c->length[i] - n);
                tok = (c->token[i] & ~(TOK_ACTIVE | TOK_BYTES_MASK)) | left << TOK_BYTES_SHIFT;
                c->qtd[i][QTD_TOKEN] = tok;
                k = i;
                if (left != 0) {
                    raise_status(emu, EMU_EHCI_USBINT);
                    break;
                }
            }
            overlay(qh, c->addr[k], c->qtd[k], tok);
            control_done(emu, t.model, &setup);
            wrote_chain(emu, qh, c, k);
            break;
        }
        case TENDRIL_ERR_STALL: {
            halt_at(emu, qh, c, 1, 0);
            break;
        }
        case TENDRIL_ERR_BABBLE: {
            halt_at(emu, qh, c, 1, TOK_BABBLE);
            break;
        }
        default: {
            retry(emu, qh, c, TOK_XACT);
            break;
        }
    }
    free(buf);
}

// The status stage of a control transfer whose data stage is done.
static void status_stage(struct emu_ehci *emu, uint32_t *qh, const struct chain *c) {
    struct target t;
    if (!qh_target(emu, qh, &t)) {
        retry(emu, qh, c, TOK_XACT);
        return;
    }
    uint32_t tok = c->token[0] & ~(TOK_ACTIVE | TOK_BYTES_MASK);
    c->qtd[0][QTD_TOKEN] = tok;
    overlay(qh, c->addr[0], c->qtd[0], tok);
    if ((tok & TOK_IOC) != 0) {
        raise_status(emu, EMU_EHCI_USBINT);
    }
    wrote_chain(emu, qh, c, 0);
}

// Runs a queue head of the asynchronous schedule, or a high-speed one of the
// periodic schedule in a microframe of its S-mask.
static void run_qh(struct emu_ehci *emu, uint32_t *qh) {
    if ((qh[QH_TOKEN] & TOK_HALTED) != 0) {
        return;
    }
    if ((qh[QH_TOKEN] & TOK_ACTIVE) == 0 && !advance(emu, qh)) {
        return;
    }
    emu->active = true;
    struct chain c;
    gather(emu, qh, &c);
    if (pid_of(c.token[0]) == TOK_PID_SETUP) {
        control(emu, qh, &c);
        return;
    }
    if ((qh[QH_CHAR] & CHAR_DTC) != 0) {
        status_stage(emu, qh, &c);
        return;
    }
    struct outcome o;
    struct target t;
    transact(emu, qh, &c, &t, &o);
    apply(emu, qh, &c, &o);
}

// A split transaction's complete-split found nothing: the controller notes the
// missed microframe as an error (EHCI 1.0, 4.12.2.3).
static void split_missed(struct emu_ehci *emu, uint32_t *qh, struct emu_ehci_split *s) {
    emu->missed_splits++;
    s->used = false;
    if (qh[QH_CURRENT] != s->qtd || (qh[QH_TOKEN] & TOK_ACTIVE) == 0) {
        return;
    }
    struct chain c;
    gather(emu, qh, &c);
    retry(emu, qh, &c, TOK_MMF);
}

// A full- or low-speed interrupt queue head: the start-split in the microframe
// of its S-mask, and the complete-splits in those of its C-mask, which find
// the outcome once the TT has it.
static void split_qh(struct emu_ehci *emu, uint32_t *qh, uint32_t desc, uint32_t uf) {
    uint32_t smask = qh[QH_CAP] & 0xff;
    uint32_t cmask = (qh[QH_CAP] >> 8) & 0xff;
    struct emu_ehci_split *s = split_find(emu, desc);
    if (s == NULL && (smask & ((uint32_t)1 << uf)) != 0) {
        if ((qh[QH_TOKEN] & TOK_ACTIVE) == 0 && !advance(emu, qh)) {
            return;
        }
        emu->active = true;
        if (cmask == 0) {
            violation(emu, "a split interrupt endpoint without complete-splits");
        }
        struct chain c;
        gather(emu, qh, &c);
        struct outcome o;
        struct target t;
        bool routed = transact(emu, qh, &c, &t, &o);
        s = split_new(emu, desc, uf);
        if (s == NULL) {
            return;
        }
        s->qtd = qh[QH_CURRENT];
        s->status = o.kind;
        s->bits = o.bits;
        s->packets = o.packets;
        s->actual = o.actual;
        if (routed) {
            s->end = tt_schedule(emu, &t, uf, o.kind == OUT_DONE ? o.actual : 0);
        }
        return;
    }
    if (s == NULL || (cmask & ((uint32_t)1 << uf)) == 0 || uf <= s->start) {
        return;
    }
    emu->active = true;
    if (s->end <= (size_t)uf * FS_BYTES_PER_UFRAME) {
        s->used = false;
        if (qh[QH_CURRENT] != s->qtd || (qh[QH_TOKEN] & TOK_ACTIVE) == 0) {
            return;
        }
        struct chain c;
        gather(emu, qh, &c);
        struct outcome o = { s->status, s->bits, s->actual, s->packets };
        apply(emu, qh, &c, &o);
        return;
    }
    if ((cmask >> (uf + 1)) == 0) {
        split_missed(emu, qh, s);
    }
}

static uint32_t run_periodic_qh(
    struct emu_ehci *emu,
    uint32_t *qh,
    uint32_t desc,
    uint32_t uf
) {
    uint32_t smask = qh[QH_CAP] & 0xff;
    if (smask == 0 || (qh[QH_TOKEN] & TOK_HALTED) != 0) {
        return qh[QH_LINK];
    }
    if (((qh[QH_CHAR] >> 12) & 3) != CHAR_EPS_HS) {
        split_qh(emu, qh, desc, uf);
        return qh[QH_LINK];
    }
    if ((smask & ((uint32_t)1 << uf)) != 0) {
        run_qh(emu, qh);
    } else if ((qh[QH_TOKEN] & TOK_ACTIVE) != 0) {
        emu->active = true;
    }
    return qh[QH_LINK];
}

// Isochronous transfer descriptors

static uint32_t run_itd(struct emu_ehci *emu, uint32_t *d, uint32_t uf) {
    for (size_t i = 0; i < 8; i++) {
        if ((d[ITD_TRANS + i] & ITD_ACTIVE) != 0) {
            emu->active = true;
        }
    }
    uint32_t tr = d[ITD_TRANS + uf];
    if ((tr & ITD_ACTIVE) == 0) {
        return d[0];
    }
    uint8_t address = (uint8_t)(d[ITD_PAGE] & 0x7f);
    bool in = (d[ITD_PAGE + 1] & ((uint32_t)1 << 11)) != 0;
    uint8_t endpoint = (uint8_t)(((d[ITD_PAGE] >> 8) & 0xf) | (in ? 0x80 : 0));
    size_t mps = d[ITD_PAGE + 1] & 0x7ff;
    size_t mult = d[ITD_PAGE + 2] & 3;
    size_t len = (tr & ITD_LENGTH_MASK) >> 16;
    size_t start = (size_t)((tr >> 12) & 7) << 12 | (tr & 0xfff);
    if (mult == 0 || len > mult * mps) {
        violation(emu, "an iTD transaction longer than the endpoint takes");
    }
    struct target t;
    uint32_t bits = 0;
    size_t actual = 0;
    if (!route(emu, address, CHAR_EPS_HS, 0, 0, &t)) {
        bits = ITD_XACT;
    } else {
        switch (take_fault(emu, t.model, endpoint)) {
            case EMU_EHCI_FAULT_MMF: {
                // The controller fell behind and never ran the transaction.
                return d[0];
            }
            case EMU_EHCI_FAULT_XACT:
            case EMU_EHCI_FAULT_ERR: {
                bits = ITD_XACT;
                break;
            }
            case EMU_EHCI_FAULT_BABBLE: {
                bits = ITD_BABBLE;
                break;
            }
            case EMU_EHCI_FAULT_DBE: {
                bits = ITD_DBE;
                break;
            }
            default: {
                break;
            }
        }
    }
    if (bits == 0) {
        uint8_t *buf = calloc(len + 1, 1);
        if (buf == NULL) {
            abort();
        }
        if (!in) {
            buffer_copy(emu, d + ITD_PAGE, d + ITD_PAGE_HI, 7, start, buf, len, false);
        }
        int st = model_transfer(t.model, endpoint, 0, buf, len, &actual);
        if (st == TENDRIL_OK && in) {
            actual = min_size(actual, len);
            buffer_copy(emu, d + ITD_PAGE, d + ITD_PAGE_HI, 7, start, buf, actual, true);
        } else if (st != TENDRIL_OK && st != MODEL_PENDING) {
            bits = ITD_XACT;
        }
        if (in && st != TENDRIL_OK) {
            actual = 0;
        }
        free(buf);
    }
    size_t length = in ? actual : len;
    d[ITD_TRANS + uf] = (tr & ~(ITD_ACTIVE | ITD_LENGTH_MASK)) | bits | (uint32_t)length << 16;
    if ((tr & ITD_IOC) != 0) {
        raise_status(emu, EMU_EHCI_USBINT);
    }
    wrote(emu, EMU_EHCI_WROTE_ITD, d, uf);
    return d[0];
}

static void sitd_finish(struct emu_ehci *emu, uint32_t *d, uint32_t bits, size_t left) {
    uint32_t state = d[SITD_STATE];
    d[SITD_STATE] = (state & ~(SITD_ACTIVE | SITD_BYTES_MASK)) | bits | (uint32_t)left << 16;
    if ((state & SITD_IOC) != 0) {
        raise_status(emu, EMU_EHCI_USBINT);
    }
    wrote(emu, EMU_EHCI_WROTE_SITD, d, 0);
}

// A full-speed isochronous transaction's start-split: an OUT one is done once
// its data is out, an IN one leaves the data with the TT for the
// complete-splits.
static void sitd_start(struct emu_ehci *emu, uint32_t *d, uint32_t desc, uint32_t uf) {
    uint32_t ep = d[SITD_ENDPOINT];
    uint32_t smask = d[SITD_SCHEDULE] & 0xff;
    bool in = (ep & ((uint32_t)1 << 31)) != 0;
    uint8_t endpoint = (uint8_t)(((ep >> 8) & 0xf) | (in ? 0x80 : 0));
    size_t len = (d[SITD_STATE] & SITD_BYTES_MASK) >> 16;
    size_t start = d[SITD_PAGE] & 0xfff;
    struct target t;
    uint32_t bits = 0;
    size_t actual = 0;
    bool missed = false;
    bool routed = route(
        emu, (uint8_t)(ep & 0x7f), CHAR_EPS_FS, (uint8_t)((ep >> 16) & 0x7f),
        (uint8_t)((ep >> 24) & 0x7f), &t
    );
    if (!routed) {
        bits = SITD_XACT;
    } else {
        switch (take_fault(emu, t.model, endpoint)) {
            case EMU_EHCI_FAULT_XACT: {
                bits = SITD_XACT;
                break;
            }
            case EMU_EHCI_FAULT_ERR: {
                bits = SITD_ERR;
                break;
            }
            case EMU_EHCI_FAULT_BABBLE: {
                bits = SITD_BABBLE;
                break;
            }
            case EMU_EHCI_FAULT_DBE: {
                bits = SITD_DBE;
                break;
            }
            case EMU_EHCI_FAULT_MMF: {
                missed = true;
                break;
            }
            default: {
                break;
            }
        }
    }
    if (bits == 0) {
        uint8_t *buf = calloc(len + 1, 1);
        if (buf == NULL) {
            abort();
        }
        if (!in) {
            buffer_copy(emu, d + SITD_PAGE, d + SITD_PAGE_HI, 2, start, buf, len, false);
        }
        int st = model_transfer(t.model, endpoint, 0, buf, len, &actual);
        if (st == TENDRIL_OK && in) {
            actual = min_size(actual, len);
            buffer_copy(emu, d + SITD_PAGE, d + SITD_PAGE_HI, 2, start, buf, actual, true);
        } else if (st != TENDRIL_OK && st != MODEL_PENDING) {
            bits = SITD_XACT;
        }
        if (in && st != TENDRIL_OK) {
            actual = 0;
        }
        free(buf);
    }
    size_t end = 0;
    if (routed) {
        end = tt_schedule(emu, &t, uf, in ? actual : len);
    }
    if (!in) {
        // The T-count gives the start-splits the S-mask holds (EHCI 1.0,
        // 3.4.5).
        if ((d[SITD_PAGE + 1] & 7) != count_bits(smask)) {
            violation(emu, "an siTD whose T-count is not its S-mask's");
        }
        sitd_finish(emu, d, bits, bits != 0 ? len : 0);
        return;
    }
    struct emu_ehci_split *s = split_new(emu, desc, uf);
    if (s == NULL) {
        return;
    }
    s->end = missed ? SIZE_MAX : end;
    s->bits = bits;
    s->actual = actual;
}

static uint32_t run_sitd(struct emu_ehci *emu, uint32_t *d, uint32_t desc, uint32_t uf) {
    uint32_t state = d[SITD_STATE];
    if ((state & SITD_ACTIVE) == 0) {
        return d[0];
    }
    emu->active = true;
    uint32_t smask = d[SITD_SCHEDULE] & 0xff;
    uint32_t cmask = (d[SITD_SCHEDULE] >> 8) & 0xff;
    if (smask == 0) {
        violation(emu, "an siTD without start-splits");
        return d[0];
    }
    struct emu_ehci_split *s = split_find(emu, desc);
    if (s == NULL) {
        if (uf == lowest(smask)) {
            sitd_start(emu, d, desc, uf);
        }
        return d[0];
    }
    if ((cmask & ((uint32_t)1 << uf)) == 0 || uf <= s->start) {
        return d[0];
    }
    size_t len = (state & SITD_BYTES_MASK) >> 16;
    if (s->end <= (size_t)uf * FS_BYTES_PER_UFRAME) {
        s->used = false;
        sitd_finish(emu, d, s->bits, len - min_size(s->actual, len));
    } else if ((cmask >> (uf + 1)) == 0) {
        s->used = false;
        emu->missed_splits++;
        sitd_finish(emu, d, SITD_MMF, len);
    }
    return d[0];
}

// Schedules

static void run_periodic(struct emu_ehci *emu, uint32_t uf) {
    if (emu->periodic_base == 0) {
        violation(emu, "a periodic schedule run with no frame list");
        return;
    }
    const uint32_t *list = words(emu, emu->periodic_base, LIST_BYTES);
    uint32_t link = list[(emu->frindex >> 3) & 0x3ff];
    for (size_t n = 0; (link & LINK_T) == 0; n++) {
        if (n == WALK_MAX) {
            violation(emu, "a periodic schedule that loops");
            return;
        }
        uint32_t *d = words(emu, link, link_bytes(link));
        uint32_t desc = link & ~(uint32_t)0x1f;
        switch ((link >> 1) & 3) {
            case TYPE_ITD: {
                link = run_itd(emu, d, uf);
                break;
            }
            case TYPE_QH: {
                link = run_periodic_qh(emu, d, desc, uf);
                break;
            }
            case TYPE_SITD: {
                link = run_sitd(emu, d, desc, uf);
                break;
            }
            default: {
                // FSTN: the normal path link.
                link = d[0];
                break;
            }
        }
    }
}

static void run_async(struct emu_ehci *emu) {
    if (emu->async_addr == 0) {
        violation(emu, "an asynchronous schedule run with no queue head");
        return;
    }
    uint32_t start = emu->async_addr;
    uint32_t at = start;
    bool whole = emu->async_budget == 0;
    size_t budget = whole ? WALK_MAX : emu->async_budget;
    for (size_t n = 0; n < budget; n++) {
        uint32_t *qh = words(emu, at, QH_BYTES);
        if ((qh[QH_CHAR] & CHAR_H) != 0 && (emu->cmd & EMU_EHCI_IAAD) != 0) {
            emu->doorbell_head = true;
        }
        if ((qh[QH_CAP] & 0xff) != 0) {
            violation(emu, "an asynchronous queue head with an S-mask");
        }
        run_qh(emu, qh);
        uint32_t link = qh[QH_LINK];
        if ((link & LINK_T) != 0 || ((link >> 1) & 3) != TYPE_QH) {
            violation(emu, "an asynchronous schedule that is not a ring of queue heads");
            return;
        }
        at = link & ~(uint32_t)0x1f;
        if (whole && at == start) {
            return;
        }
    }
    if (whole) {
        violation(emu, "an asynchronous ring that never comes back");
    } else {
        emu->async_addr = at;
    }
}

// The split transactions left at the end of a frame are dropped by their TTs.
static void end_frame(struct emu_ehci *emu) {
    for (size_t i = 0; i < EMU_EHCI_SPLITS; i++) {
        if (emu->splits[i].used) {
            emu->splits[i].used = false;
            emu->missed_splits++;
        }
    }
}

static void next_index(struct emu_ehci *emu) {
    uint32_t next = (emu->frindex + 1) & 0x3fff;
    // EHCI 1.0, 2.3.2: with 1024 frames, the list rolls over as FRINDEX[13]
    // toggles.
    if (((emu->frindex ^ next) & 0x2000) != 0) {
        raise_status(emu, EMU_EHCI_FLR);
    }
    emu->frindex = next;
    if ((next & 7) == 0) {
        emu->frames++;
    }
}

static void run_uframe(struct emu_ehci *emu) {
    uint32_t uf = emu->frindex & 7;
    if (emu->stall != 0) {
        emu->stall--;
        if (uf == 7) {
            end_frame(emu);
        }
        next_index(emu);
        return;
    }
    emu->active = (emu->cmd & EMU_EHCI_IAAD) != 0;
    if ((emu->cmd & CMD_PSE) != 0) {
        run_periodic(emu, uf);
    }
    if ((emu->cmd & CMD_ASE) != 0) {
        run_async(emu);
    }
    // The doorbell is answered once the walk has come round to the head after
    // it rang (EHCI 1.0, 4.8.2).
    bool round = (emu->cmd & CMD_ASE) == 0 || emu->doorbell_head;
    if ((emu->cmd & EMU_EHCI_IAAD) != 0 && !emu->no_iaa && round) {
        emu->cmd &= ~EMU_EHCI_IAAD;
        emu->doorbells++;
        raise_status(emu, EMU_EHCI_IAA);
    }
    if (uf == 7) {
        end_frame(emu);
    }
    next_index(emu);
}

void emu_ehci_update(struct emu_ehci *emu) {
    if (emu->gone) {
        return;
    }
    uint64_t now = glue_time();
    if (emu->bios_release_at != 0 && now >= emu->bios_release_at) {
        emu->pci[emu->legsup + LEGSUP_BIOS] &= (uint8_t)~1;
        emu->bios_release_at = 0;
    }
    while (!emu->halted && !emu->frozen && emu->next_uframe <= now) {
        if ((emu->cmd & EMU_EHCI_RS) == 0 && !emu->no_halt) {
            emu->halted = true;
            return;
        }
        // An idle controller is let run on without walking its schedules.
        size_t behind = (size_t)((now - emu->next_uframe) / UFRAME_NS);
        if (!emu->active && behind > 16) {
            end_frame(emu);
            for (size_t i = 0; i < behind - 8; i++) {
                next_index(emu);
            }
            emu->next_uframe += (uint64_t)(behind - 8) * UFRAME_NS;
        }
        run_uframe(emu);
        emu->next_uframe += UFRAME_NS;
    }
}

// Registers

static void hc_reset(struct emu_ehci *emu) {
    // One that stopped without a word cannot halt first.
    if (!emu->halted && !emu->frozen) {
        violation(emu, "HCRESET while running");
    }
    emu->hc_resets++;
    reset_registers(emu);
    if (emu->stuck_reset) {
        emu->cmd |= EMU_EHCI_HCRESET;
    }
}

static void cmd_write(struct emu_ehci *emu, uint32_t v) {
    if ((emu->cmd & EMU_EHCI_HCRESET) != 0) {
        return;
    }
    if ((v & EMU_EHCI_HCRESET) != 0) {
        hc_reset(emu);
        return;
    }
    uint32_t old = emu->cmd;
    // Software rings the doorbell, but cannot take a ring back.
    emu->cmd = v | (old & EMU_EHCI_IAAD);
    if ((v & EMU_EHCI_IAAD) != 0 && (old & EMU_EHCI_IAAD) == 0) {
        emu->doorbell_head = false;
    }
    if ((v & EMU_EHCI_RS) != 0 && emu->halted && !emu->no_run && !emu->frozen) {
        if ((emu->sts & EMU_EHCI_HSE) != 0) {
            violation(emu, "Run/Stop set after a host system error");
        }
        emu->halted = false;
        emu->next_uframe = glue_time() + UFRAME_NS;
    }
}

static uint32_t hcsparams(const struct emu_ehci *emu) {
    return (uint32_t)emu->num_ports | (emu->ppc ? (uint32_t)1 << 4 : 0)
         | (uint32_t)emu->num_cc << 12 | (uint32_t)(emu->num_cc != 0 ? emu->num_ports : 0) << 8;
}

static uint32_t hccparams(const struct emu_ehci *emu) {
    return (emu->ac64 ? 1 : 0) | (uint32_t)emu->eecp << 8;
}

static uint32_t reg_read(struct emu_ehci *emu, uint32_t offset) {
    if (offset < emu->cap_length) {
        switch (offset) {
            case 0x00: {
                return emu->cap_length | (uint32_t)emu->version << 16;
            }
            case 0x04: {
                return hcsparams(emu);
            }
            case 0x08: {
                return hccparams(emu);
            }
            default: {
                return 0;
            }
        }
    }
    uint32_t op = offset - emu->cap_length;
    switch (op) {
        case OP_USBCMD: {
            return emu->cmd;
        }
        case OP_USBSTS: {
            uint32_t sts = emu->sts;
            if (emu->halted) {
                sts |= EMU_EHCI_HALTED;
            } else {
                sts |= (emu->cmd & CMD_PSE) != 0 ? STS_PSS : 0;
                sts |= (emu->cmd & CMD_ASE) != 0 ? STS_ASS : 0;
            }
            return sts;
        }
        case OP_USBINTR: {
            return emu->intr;
        }
        case OP_FRINDEX: {
            return emu->frindex;
        }
        case OP_CTRLDSSEGMENT: {
            return emu->ac64 ? emu->ctrldsseg : 0;
        }
        case OP_PERIODICLISTBASE: {
            return emu->periodic_base;
        }
        case OP_ASYNCLISTADDR: {
            return emu->async_addr;
        }
        case OP_CONFIGFLAG: {
            return emu->configflag;
        }
        default: {
            break;
        }
    }
    if (op >= OP_PORTSC && op < OP_PORTSC + 4 * emu->num_ports && (op & 3) == 0) {
        return portsc(emu, &emu->ports[(op - OP_PORTSC) / 4]);
    }
    return 0;
}

static void reg_write(struct emu_ehci *emu, uint32_t offset, uint32_t v) {
    if (offset < emu->cap_length) {
        return;
    }
    uint32_t op = offset - emu->cap_length;
    switch (op) {
        case OP_USBCMD: {
            cmd_write(emu, v);
            return;
        }
        case OP_USBSTS: {
            emu->sts &= ~(v & STS_ACK);
            emu->hidden &= ~(v & STS_ACK);
            return;
        }
        case OP_USBINTR: {
            emu->intr = v & STS_ACK;
            return;
        }
        case OP_FRINDEX: {
            if (!emu->halted) {
                violation(emu, "FRINDEX written while running");
            }
            emu->frindex = v & 0x3fff;
            return;
        }
        case OP_CTRLDSSEGMENT: {
            emu->ctrldsseg = emu->ac64 ? v : 0;
            return;
        }
        case OP_PERIODICLISTBASE: {
            emu->periodic_base = v & ~(uint32_t)0xfff;
            return;
        }
        case OP_ASYNCLISTADDR: {
            if (!emu->halted && (emu->cmd & CMD_ASE) != 0) {
                violation(emu, "ASYNCLISTADDR written with the schedule running");
            }
            emu->async_addr = v & ~(uint32_t)0x1f;
            return;
        }
        case OP_CONFIGFLAG: {
            configflag_write(emu, v & 1);
            return;
        }
        default: {
            break;
        }
    }
    if (op >= OP_PORTSC && op < OP_PORTSC + 4 * emu->num_ports && (op & 3) == 0) {
        portsc_write(emu, (op - OP_PORTSC) / 4, v);
    }
}

static uint32_t ones(size_t size) {
    return size >= 4 ? 0xffffffff : ((uint32_t)1 << (8 * size)) - 1;
}

static uint32_t mmio_read(struct glue_device *dev, uint32_t offset, size_t size) {
    struct emu_ehci *emu = emu_of(dev);
    if (emu->gone) {
        return ones(size);
    }
    emu_ehci_update(emu);
    uint32_t v = reg_read(emu, offset & ~(uint32_t)3) >> (8 * (offset & 3));
    v &= ones(size);
    if (emu->read_hook != NULL) {
        v = emu->read_hook(emu, false, offset, size, v);
    }
    return v;
}

static void mmio_write(struct glue_device *dev, uint32_t offset, uint32_t value, size_t size) {
    struct emu_ehci *emu = emu_of(dev);
    if (emu->gone) {
        return;
    }
    emu_ehci_update(emu);
    if (size != 4 || (offset & 3) != 0) {
        violation(emu, "a register written other than whole");
        return;
    }
    reg_write(emu, offset, value);
}

// PCI configuration space

static uint32_t pci_read(struct glue_device *dev, uint16_t offset, size_t size) {
    struct emu_ehci *emu = emu_of(dev);
    if (emu->gone) {
        return ones(size);
    }
    emu_ehci_update(emu);
    uint32_t v = 0;
    for (size_t i = 0; i < size && offset + i < sizeof(emu->pci); i++) {
        v |= (uint32_t)emu->pci[offset + i] << (8 * i);
    }
    if (emu->read_hook != NULL) {
        v = emu->read_hook(emu, true, offset, size, v);
    }
    return v;
}

static void pci_write_byte(struct emu_ehci *emu, size_t at, uint8_t b) {
    // The IDs, revision, and class code read as they are.
    if (at < 0x04 || (at >= 0x08 && at < 0x0c) || at >= sizeof(emu->pci)) {
        return;
    }
    size_t legsup = emu->legsup;
    if (legsup >= 0x40 && at == legsup + LEGSUP_OS) {
        emu->pci[at] = b & 1;
        bool bios = (emu->pci[legsup + LEGSUP_BIOS] & 1) != 0;
        if ((b & 1) != 0 && bios && emu->bios_release_ns != UINT64_MAX) {
            emu->bios_release_at = glue_time() + emu->bios_release_ns;
            if (emu->bios_release_ns == 0) {
                emu->pci[legsup + LEGSUP_BIOS] &= (uint8_t)~1;
                emu->bios_release_at = 0;
            }
        }
        return;
    }
    if (legsup >= 0x40 && at == legsup + LEGSUP_BIOS) {
        emu->pci[at] = b & 1;
        return;
    }
    if (legsup >= 0x40 && at == legsup + LEGCTLSTS + 3) {
        // The SMI status bits are written as ones to clear them.
        uint8_t status = (uint8_t)(LEGCTL_STATUS >> 24);
        emu->pci[at] = (uint8_t)((emu->pci[at] & status & ~b) | (b & ~status));
        return;
    }
    emu->pci[at] = b;
}

static void pci_write(struct glue_device *dev, uint16_t offset, uint32_t value, size_t size) {
    struct emu_ehci *emu = emu_of(dev);
    if (emu->gone) {
        return;
    }
    emu_ehci_update(emu);
    for (size_t i = 0; i < size; i++) {
        pci_write_byte(emu, offset + i, (uint8_t)(value >> (8 * i)));
    }
    if (emu->legsup >= 0x40 && offset == emu->legsup + LEGCTLSTS && size == 4) {
        emu->legctl_writes++;
    }
}

static bool pci_find(
    struct glue_device *dev,
    uint16_t vendor,
    uint16_t device,
    uint16_t offset,
    uint8_t *value
) {
    struct emu_ehci *emu = emu_of(dev);
    if (!emu->other || vendor != emu->other_vendor || device != emu->other_device
     || offset >= sizeof(emu->other_pci)) {
        return false;
    }
    *value = emu->other_pci[offset];
    return true;
}

// Set up and faults

void emu_ehci_pci_ids(struct emu_ehci *emu, uint16_t vendor, uint16_t device, uint8_t revision) {
    emu->pci[0x00] = (uint8_t)vendor;
    emu->pci[0x01] = (uint8_t)(vendor >> 8);
    emu->pci[0x02] = (uint8_t)device;
    emu->pci[0x03] = (uint8_t)(device >> 8);
    emu->pci[0x08] = revision;
}

void emu_ehci_init(struct emu_ehci *emu, size_t num_ports) {
    memset(emu, 0, sizeof(struct emu_ehci));
    emu->dev.read = mmio_read;
    emu->dev.write = mmio_write;
    emu->dev.pci_read = pci_read;
    emu->dev.pci_write = pci_write;
    emu->dev.pci_find = pci_find;
    emu->num_ports = num_ports < EMU_EHCI_PORTS ? num_ports : EMU_EHCI_PORTS;
    emu->ppc = true;
    emu->num_cc = 1;
    emu->cap_length = 0x20;
    emu->version = 0x0100;
    emu->eecp = 0x68;
    emu->legsup = 0x68;
    emu_ehci_pci_ids(emu, 0x8086, 0x293a, 0x02);
    // Class code: serial bus, USB, EHCI.
    emu->pci[0x09] = 0x20;
    emu->pci[0x0a] = 0x03;
    emu->pci[0x0b] = 0x0c;
    emu->pci[emu->legsup] = 0x01;
    reset_registers(emu);
}

struct tendril_hc *emu_ehci_add(
    struct emu_ehci *emu,
    bool pci,
    bool irq,
    uint32_t quirks,
    int *status
) {
    if (emu->bios_owned && emu->legsup >= 0x40) {
        emu->pci[emu->legsup + LEGSUP_BIOS] |= 1;
    }
    emu->irq = irq;
    struct tendril_hc_config config = { 0 };
    config.type = TENDRIL_HC_EHCI;
    config.ctx = &emu->dev;
    config.pci = pci;
    config.irq = irq;
    config.quirks = quirks;
    struct tendril_hc *hc = NULL;
    int st = tendril_hc_add(&config, &hc);
    if (status != NULL) {
        *status = st;
    }
    return st == TENDRIL_OK ? hc : NULL;
}

void emu_ehci_plug(struct emu_ehci *emu, size_t port, struct model_device *model) {
    emu_ehci_update(emu);
    struct emu_ehci_port *p = &emu->ports[port - 1];
    bool was = connected(emu, p);
    if (model == NULL && (p->sc & EMU_EHCI_PO) != 0) {
        // EHCI 1.0, 4.2.2: a disconnect hands the port back from the
        // companion.
        p->model = NULL;
        if (emu->configflag != 0) {
            p->sc &= ~EMU_EHCI_PO;
        }
        return;
    }
    p->model = model;
    if (model == NULL) {
        p->sc &= ~(EMU_EHCI_PE | EMU_EHCI_SUSPEND | EMU_EHCI_FPR);
    } else {
        forget_toggles(emu, model, true, 0);
    }
    if (was || connected(emu, p)) {
        port_change(emu, p, EMU_EHCI_CSC);
    }
}

bool emu_ehci_wake(struct emu_ehci *emu, size_t port) {
    emu_ehci_update(emu);
    struct emu_ehci_port *p = &emu->ports[port - 1];
    if (!connected(emu, p) || (p->sc & EMU_EHCI_SUSPEND) == 0 || (p->sc & EMU_EHCI_FPR) != 0
     || !p->model->remote_wakeup) {
        return false;
    }
    // EHCI 1.0, 4.3.1: the controller sees the K state and sets FPR.
    port_change(emu, p, EMU_EHCI_FPR);
    return true;
}

void emu_ehci_over_current(struct emu_ehci *emu, size_t port, bool on) {
    emu_ehci_update(emu);
    struct emu_ehci_port *p = &emu->ports[port - 1];
    bool was = (p->sc & EMU_EHCI_OCA) != 0;
    if (on) {
        p->sc |= EMU_EHCI_OCA;
    } else {
        p->sc &= ~EMU_EHCI_OCA;
    }
    if (was != on) {
        port_change(emu, p, EMU_EHCI_OCC);
    }
    if (!on) {
        return;
    }
    if (emu->ppc && (p->sc & EMU_EHCI_PP) != 0) {
        power_write(emu, p, false);
    }
    p->sc &= ~(EMU_EHCI_PE | EMU_EHCI_SUSPEND | EMU_EHCI_FPR);
}

void emu_ehci_port_error(struct emu_ehci *emu, size_t port) {
    emu_ehci_update(emu);
    struct emu_ehci_port *p = &emu->ports[port - 1];
    if ((p->sc & EMU_EHCI_PE) != 0) {
        p->sc &= ~(EMU_EHCI_PE | EMU_EHCI_SUSPEND);
        port_change(emu, p, EMU_EHCI_PEC);
    }
}

void emu_ehci_fail(struct emu_ehci *emu) {
    emu_ehci_update(emu);
    raise_status(emu, EMU_EHCI_HSE);
    emu->cmd &= ~EMU_EHCI_RS;
    emu->halted = true;
}

void emu_ehci_freeze(struct emu_ehci *emu) {
    emu_ehci_update(emu);
    emu->frozen = true;
}

void emu_ehci_raise(struct emu_ehci *emu, uint32_t bits) {
    emu_ehci_update(emu);
    raise_status(emu, bits);
}

void emu_ehci_power_loss(struct emu_ehci *emu) {
    emu_ehci_update(emu);
    reset_registers(emu);
}

uint32_t emu_ehci_portsc(struct emu_ehci *emu, size_t port) {
    emu_ehci_update(emu);
    return portsc(emu, &emu->ports[port - 1]);
}

bool emu_ehci_irq_line(struct emu_ehci *emu) {
    if (emu->gone) {
        return false;
    }
    emu_ehci_update(emu);
    return (emu->sts & emu->intr & ~emu->hidden & STS_ACK) != 0;
}

// The run loop

static bool qh_busy(struct emu_ehci *emu, const uint32_t *qh) {
    uint32_t tok = qh[QH_TOKEN];
    if ((tok & TOK_HALTED) != 0) {
        return false;
    }
    if ((tok & TOK_ACTIVE) != 0) {
        return true;
    }
    uint32_t next = qh[QH_NEXT];
    if ((tok & TOK_BYTES_MASK) != 0 && (qh[QH_ALT] & LINK_T) == 0) {
        next = qh[QH_ALT];
    }
    return (next & LINK_T) == 0 && (words(emu, next, QTD_BYTES)[QTD_TOKEN] & TOK_ACTIVE) != 0;
}

#define BUSY_NONE 0
#define BUSY_PERIODIC 1
#define BUSY_ASYNC 2

// What the controller has to do: asynchronous work, run every microframe;
// periodic work, which a frame at a time serves; or none. The queue heads of
// the periodic schedule are those frame 0 reaches, as in a tree of intervals.
static int busy(struct emu_ehci *emu) {
    if (emu->gone || emu->halted || emu->frozen) {
        return BUSY_NONE;
    }
    if ((emu->cmd & EMU_EHCI_IAAD) != 0) {
        return BUSY_ASYNC;
    }
    if ((emu->cmd & CMD_ASE) != 0 && emu->async_addr != 0) {
        uint32_t at = emu->async_addr;
        for (size_t n = 0; n < WALK_MAX; n++) {
            const uint32_t *qh = words(emu, at, QH_BYTES);
            if (qh_busy(emu, qh)) {
                return BUSY_ASYNC;
            }
            if ((qh[QH_LINK] & LINK_T) != 0) {
                break;
            }
            at = qh[QH_LINK] & ~(uint32_t)0x1f;
            if (at == emu->async_addr) {
                break;
            }
        }
    }
    if ((emu->cmd & CMD_PSE) == 0 || emu->periodic_base == 0) {
        return BUSY_NONE;
    }
    for (size_t i = 0; i < EMU_EHCI_SPLITS; i++) {
        if (emu->splits[i].used) {
            return BUSY_PERIODIC;
        }
    }
    const uint32_t *list = words(emu, emu->periodic_base, LIST_BYTES);
    for (size_t f = 0; f < 1024; f++) {
        uint32_t link = list[f];
        for (size_t n = 0; n < WALK_MAX && (link & LINK_T) == 0; n++) {
            const uint32_t *d = words(emu, link, link_bytes(link));
            uint32_t type = (link >> 1) & 3;
            if (type == TYPE_ITD) {
                for (size_t t = 0; t < 8; t++) {
                    if ((d[ITD_TRANS + t] & ITD_ACTIVE) != 0) {
                        return BUSY_PERIODIC;
                    }
                }
            } else if (type == TYPE_SITD) {
                if ((d[SITD_STATE] & SITD_ACTIVE) != 0) {
                    return BUSY_PERIODIC;
                }
            } else if (type == TYPE_QH) {
                if ((d[QH_CAP] & 0xff) != 0 && qh_busy(emu, d)) {
                    return BUSY_PERIODIC;
                }
                if (f != 0) {
                    break;
                }
            }
            link = d[0];
        }
    }
    return BUSY_NONE;
}

// Interrupts, then a poll where one came or a deadline is due, and the clock
// on to whatever comes next: the next microframe while the asynchronous
// schedule has work, the next frame while the periodic one has, the library's
// deadline, or the end, but no more than a frame on without a poll.
static void step(struct emu_ehci *emu, struct tendril_hc *hc, uint64_t end) {
    emu_ehci_update(emu);
    bool fired = false;
    if (emu->irq && emu_ehci_irq_line(emu)) {
        emu->irqs++;
        fired = tendril_hc_irq(hc);
    }
    if (!emu->irq || fired || glue_time() >= emu->deadline) {
        emu->deadline = tendril_hc_poll(hc);
    }
    uint64_t now = glue_now();
    uint64_t next = end < emu->deadline ? end : emu->deadline;
    uint64_t due = UINT64_MAX;
    switch (busy(emu)) {
        case BUSY_ASYNC: {
            due = emu->next_uframe;
            break;
        }
        case BUSY_PERIODIC: {
            due = emu->next_uframe + (7 - (emu->frindex & 7)) * UFRAME_NS;
            break;
        }
        default: {
            break;
        }
    }
    // A polling embedder polls at least once a frame.
    if (!emu->irq && now + MS_NS < due) {
        due = now + MS_NS;
    }
    if (due < next) {
        next = due;
    }
    if (next > now) {
        glue_set_now(next);
    }
}

void emu_ehci_run(struct emu_ehci *emu, struct tendril_hc *hc, uint64_t ms) {
    uint64_t end = glue_now() + ms * MS_NS;
    emu->deadline = 0;
    while (glue_now() < end) {
        step(emu, hc, end);
    }
}

bool emu_ehci_run_until(
    struct emu_ehci *emu,
    struct tendril_hc *hc,
    bool (*done)(void *ctx),
    void *ctx,
    uint64_t ms
) {
    uint64_t end = glue_now() + ms * MS_NS;
    emu->deadline = 0;
    while (!done(ctx)) {
        if (glue_now() >= end) {
            return false;
        }
        step(emu, hc, end);
    }
    return true;
}

static bool hc_ready(void *ctx) {
    return tendril_hc_ready(ctx);
}

bool emu_ehci_settle(struct emu_ehci *emu, struct tendril_hc *hc, uint64_t ms) {
    // A poll first, for the changes the controller has not reported yet.
    emu->deadline = 0;
    step(emu, hc, glue_now() + ms * MS_NS);
    return emu_ehci_run_until(emu, hc, hc_ready, hc, ms);
}

bool emu_ehci_unplug_all(struct emu_ehci *emu, struct tendril_hc *hc, uint64_t ms) {
    for (size_t port = 1; port <= emu->num_ports; port++) {
        emu_ehci_plug(emu, port, NULL);
    }
    uint64_t end = glue_now() + ms * MS_NS;
    emu->deadline = 0;
    while (!list_empty(&hc->devices) || !tendril_hc_settled(hc)) {
        if (glue_now() >= end) {
            return false;
        }
        step(emu, hc, end);
    }
    return true;
}

void emu_ehci_remove(struct emu_ehci *emu, struct tendril_hc *hc) {
    if (!emu_ehci_unplug_all(emu, hc, 5000)) {
        fprintf(stderr, "emu_ehci: devices left at removal\n");
    }
    tendril_hc_remove(hc);
}

// The test device

uint8_t emu_ehci_pattern(uint8_t seq, size_t index) {
    return (uint8_t)(seq * 31 + index * 7 + 1);
}

static struct emu_ehci_endpoint *dev_endpoint(struct emu_ehci_dev *dev, uint8_t address) {
    for (size_t i = 0; i < dev->num_endpoints; i++) {
        struct emu_ehci_endpoint *ep = &dev->endpoints[i];
        if (ep->address == address && dev->device.alts[ep->interface] == ep->alt) {
            return ep;
        }
    }
    return NULL;
}

static int dev_control(
    struct model_device *model,
    const struct model_setup *setup,
    uint8_t *data,
    size_t length,
    size_t *actual
) {
    struct emu_ehci_dev *dev = model->ctx;
    if ((setup->request_type & TENDRIL_TYPE_MASK) != TENDRIL_TYPE_VENDOR) {
        return TENDRIL_ERR_STALL;
    }
    switch (setup->request) {
        case EMU_EHCI_DEV_GIVE: {
            size_t n = min_size(length, dev->ctrl_size);
            for (size_t i = 0; i < n; i++) {
                data[i] = emu_ehci_pattern(0, i);
            }
            *actual = n;
            return TENDRIL_OK;
        }
        case EMU_EHCI_DEV_TAKE: {
            dev->taken_size = min_size(length, sizeof(dev->taken));
            memcpy(dev->taken, data, dev->taken_size);
            *actual = length;
            return TENDRIL_OK;
        }
        case EMU_EHCI_DEV_NEVER: {
            return MODEL_PENDING;
        }
        default: {
            return TENDRIL_ERR_STALL;
        }
    }
}

static int dev_transfer(
    struct model_device *model,
    uint8_t address,
    uint16_t stream,
    uint8_t *data,
    size_t length,
    size_t *actual
) {
    struct emu_ehci_dev *dev = model->ctx;
    struct emu_ehci_endpoint *ep = dev_endpoint(dev, address);
    (void)stream;
    if (ep == NULL) {
        return TENDRIL_ERR_STALL;
    }
    ep->transfers++;
    if (ep->fail_count != 0) {
        ep->fail_count--;
        return ep->fail;
    }
    if (ep->ready == 0) {
        return MODEL_PENDING;
    }
    if (ep->ready != SIZE_MAX) {
        ep->ready--;
    }
    size_t n = length;
    if ((address & TENDRIL_ENDPOINT_DIR_MASK) != 0) {
        n = min_size(ep->give, length);
        for (size_t i = 0; i < n; i++) {
            data[i] = emu_ehci_pattern(ep->seq, i);
        }
    }
    ep->seq++;
    ep->bytes += n;
    *actual = n;
    return TENDRIL_OK;
}

static void dev_reset(struct model_device *model) {
    struct emu_ehci_dev *dev = model->ctx;
    dev->resets++;
}

static const struct model_ops dev_ops = { dev_control, dev_transfer, dev_reset };

void emu_ehci_dev_init(struct emu_ehci_dev *dev, int speed) {
    memset(dev, 0, sizeof(struct emu_ehci_dev));
    const uint8_t desc[] = {
        18, TENDRIL_DT_DEVICE, 0x00, 0x02, 0, 0, 0, speed == TENDRIL_SPEED_LOW ? 8 : 64,
        0x34, 0x12, 0x00, 0x02, 0x00, 0x01, 0, 0, 0, 1
    };
    memcpy(dev->device_desc, desc, sizeof(desc));
    dev->configs[0] = dev->config;
    dev->device.ops = &dev_ops;
    dev->device.ctx = dev;
    dev->device.speed = speed;
    dev->device.device = dev->device_desc;
    dev->device.configs = dev->configs;
    dev->device.num_configs = 1;
    dev->ctrl_size = 64;
    emu_ehci_dev_build(dev);
}

struct emu_ehci_endpoint *emu_ehci_dev_add(
    struct emu_ehci_dev *dev,
    uint8_t interface,
    uint8_t alt,
    uint8_t address,
    uint8_t type,
    uint16_t max_packet,
    uint8_t interval
) {
    if (dev->num_endpoints == EMU_EHCI_DEV_ENDPOINTS || interface >= EMU_EHCI_DEV_INTERFACES
     || alt >= EMU_EHCI_DEV_ALTS) {
        abort();
    }
    struct emu_ehci_endpoint *ep = &dev->endpoints[dev->num_endpoints++];
    memset(ep, 0, sizeof(struct emu_ehci_endpoint));
    ep->interface = interface;
    ep->alt = alt;
    ep->address = address;
    ep->type = type;
    ep->max_packet = max_packet;
    ep->interval = interval;
    ep->give = max_packet & 0x7ff;
    ep->ready = SIZE_MAX;
    emu_ehci_dev_build(dev);
    return ep;
}

static size_t put_interface(uint8_t *p, uint8_t interface, uint8_t alt, size_t count) {
    const uint8_t desc[] = {
        9, TENDRIL_DT_INTERFACE, interface, alt, (uint8_t)count, TENDRIL_CLASS_VENDOR, 0, 0, 0
    };
    memcpy(p, desc, sizeof(desc));
    return sizeof(desc);
}

void emu_ehci_dev_build(struct emu_ehci_dev *dev) {
    size_t interfaces = 1;
    size_t alts[EMU_EHCI_DEV_INTERFACES] = { 1 };
    for (size_t i = 0; i < dev->num_endpoints; i++) {
        const struct emu_ehci_endpoint *ep = &dev->endpoints[i];
        if ((size_t)ep->interface + 1 > interfaces) {
            interfaces = (size_t)ep->interface + 1;
        }
        if ((size_t)ep->alt + 1 > alts[ep->interface]) {
            alts[ep->interface] = (size_t)ep->alt + 1;
        }
    }
    uint8_t *p = dev->config;
    size_t at = 9;
    for (size_t intf = 0; intf < interfaces; intf++) {
        for (size_t alt = 0; alt < (alts[intf] != 0 ? alts[intf] : 1); alt++) {
            size_t count = 0;
            for (size_t i = 0; i < dev->num_endpoints; i++) {
                const struct emu_ehci_endpoint *ep = &dev->endpoints[i];
                count += ep->interface == intf && ep->alt == alt ? 1 : 0;
            }
            at += put_interface(p + at, (uint8_t)intf, (uint8_t)alt, count);
            for (size_t i = 0; i < dev->num_endpoints; i++) {
                const struct emu_ehci_endpoint *ep = &dev->endpoints[i];
                if (ep->interface != intf || ep->alt != alt) {
                    continue;
                }
                const uint8_t desc[] = {
                    7, TENDRIL_DT_ENDPOINT, ep->address, ep->type, (uint8_t)ep->max_packet,
                    (uint8_t)(ep->max_packet >> 8), ep->interval
                };
                memcpy(p + at, desc, sizeof(desc));
                at += sizeof(desc);
            }
        }
    }
    const uint8_t head[] = {
        9, TENDRIL_DT_CONFIGURATION, (uint8_t)at, (uint8_t)(at >> 8), (uint8_t)interfaces, 1, 0,
        0xa0, 50
    };
    memcpy(p, head, sizeof(head));
}
