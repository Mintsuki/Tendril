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

// The controller works lazily: whenever the driver touches a register, and
// whenever the run loop moves the clock, it catches up with the fake clock,
// running each frame, port reset, and resume that fell due in order. Memory it
// reaches by bus address, which the glue makes the host address.

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <tendril/spec.h>
#include <tendril/tendril.h>
#include <host/emu_ohci.h>
#include <host/glue.h>
#include <host/model.h>

#define NS_PER_MS ((uint64_t)1000000)

// Registers (OHCI 1.0a, 7)
#define REG_REVISION 0x00
#define REG_CONTROL 0x04
#define REG_COMMAND_STATUS 0x08
#define REG_INTR_STATUS 0x0c
#define REG_INTR_ENABLE 0x10
#define REG_INTR_DISABLE 0x14
#define REG_HCCA 0x18
#define REG_PERIOD_CURRENT_ED 0x1c
#define REG_CONTROL_HEAD_ED 0x20
#define REG_CONTROL_CURRENT_ED 0x24
#define REG_BULK_HEAD_ED 0x28
#define REG_BULK_CURRENT_ED 0x2c
#define REG_DONE_HEAD 0x30
#define REG_FM_INTERVAL 0x34
#define REG_FM_REMAINING 0x38
#define REG_FM_NUMBER 0x3c
#define REG_PERIODIC_START 0x40
#define REG_LS_THRESHOLD 0x44
#define REG_RH_DESC_A 0x48
#define REG_RH_DESC_B 0x4c
#define REG_RH_STATUS 0x50
#define REG_RH_PORT 0x54

#define CTL_PLE ((uint32_t)1 << 2)
#define CTL_IE ((uint32_t)1 << 3)
#define CTL_MASK ((uint32_t)0x7ff)

#define CMD_HCR ((uint32_t)1 << 0)
#define CMD_CLF ((uint32_t)1 << 1)
#define CMD_BLF ((uint32_t)1 << 2)
#define CMD_OCR ((uint32_t)1 << 3)
#define CMD_SOC_SHIFT 16
#define CMD_SOC_MASK ((uint32_t)3 << 16)

#define INT_ALL \
    (EMU_OHCI_SO | EMU_OHCI_WDH | EMU_OHCI_SF | EMU_OHCI_RD | EMU_OHCI_UE | EMU_OHCI_FNO \
   | EMU_OHCI_RHSC | EMU_OHCI_OC)

#define FM_DEFAULT ((uint32_t)0x2edf)
#define LST_DEFAULT ((uint32_t)0x628)

#define RHA_NDP_MASK ((uint32_t)0xff)
#define RHA_WRITABLE \
    (EMU_OHCI_PSM | EMU_OHCI_NPS | EMU_OHCI_OCPM | EMU_OHCI_NOCP | (uint32_t)0xff000000)

#define RHS_LPS ((uint32_t)1 << 0)
#define RHS_OCI ((uint32_t)1 << 1)
#define RHS_DRWE ((uint32_t)1 << 15)
#define RHS_LPSC ((uint32_t)1 << 16)
#define RHS_OCIC ((uint32_t)1 << 17)
#define RHS_CRWE ((uint32_t)1 << 31)

// Port status, each read bit doubling as a write-one command (OHCI 1.0a,
// 7.4.4).
#define PS_CCS ((uint32_t)1 << 0)
#define PS_CLEAR_ENABLE ((uint32_t)1 << 0)
#define PS_PES ((uint32_t)1 << 1)
#define PS_SET_ENABLE ((uint32_t)1 << 1)
#define PS_PSS ((uint32_t)1 << 2)
#define PS_SET_SUSPEND ((uint32_t)1 << 2)
#define PS_POCI ((uint32_t)1 << 3)
#define PS_CLEAR_SUSPEND ((uint32_t)1 << 3)
#define PS_PRS ((uint32_t)1 << 4)
#define PS_SET_RESET ((uint32_t)1 << 4)
#define PS_PPS ((uint32_t)1 << 8)
#define PS_SET_POWER ((uint32_t)1 << 8)
#define PS_LSDA ((uint32_t)1 << 9)
#define PS_CLEAR_POWER ((uint32_t)1 << 9)
#define PS_CSC ((uint32_t)1 << 16)
#define PS_PESC ((uint32_t)1 << 17)
#define PS_PSSC ((uint32_t)1 << 18)
#define PS_OCIC ((uint32_t)1 << 19)
#define PS_PRSC ((uint32_t)1 << 20)
#define PS_CHANGES (PS_CSC | PS_PESC | PS_PSSC | PS_OCIC | PS_PRSC)

// Endpoint descriptors (OHCI 1.0a, 4.2)
#define ED_LOW_SPEED ((uint32_t)1 << 13)
#define ED_SKIP ((uint32_t)1 << 14)
#define ED_ISO ((uint32_t)1 << 15)
#define ED_HALTED ((uint32_t)1)
#define ED_CARRY ((uint32_t)2)
#define ED_PTR_MASK ((uint32_t)0xfffffff0)

// Transfer descriptors (OHCI 1.0a, 4.3)
#define TD_ROUNDING ((uint32_t)1 << 18)
#define TD_DP_SHIFT 19
#define TD_DI_SHIFT 21
#define TD_T_SHIFT 24
#define TD_EC_SHIFT 26
#define TD_CC_SHIFT 28
#define TD_STATE_MASK ((uint32_t)0xff000000)
#define CC_FRESH ((uint32_t)15)

#define DP_SETUP 0
#define DP_OUT 1
#define DP_IN 2

#define LIST_CONTROL 0
#define LIST_BULK 1
#define LIST_PERIODIC 2

// OHCI 1.0a, 7.4.4 PRS: the controller drives reset for 10 ms; resume
// signalling lasts 20 ms (USB 2.0 7.1.7.7); a software reset takes 10 us at
// most (OHCI 1.0a, 7.1.3 HCR).
#define PORT_RESET_MS 10
#define RESUME_MS 20
#define HCR_NS ((uint64_t)10000)
#define MAX_WALK 1024
#define DEFAULT_BUDGET 32

#define EMU_OF(dev) \
    ((struct emu_ohci *)(void *)((char *)(dev) - offsetof(struct emu_ohci, device)))

// Memory, by bus address

// See emu_ohci_lawful(); and what stands in for memory past the driver's.
static const bool *lawful_flag;
static uint8_t stray[4];

// As an IOMMU lets the controller reach it: only within the driver's DMA
// memory and mappings not yet given back.
static uint8_t *mem(uint32_t address, size_t size) {
    if (lawful_flag == NULL || *lawful_flag) {
        return glue_dma_reach("emu_ohci", address, size);
    }
    uint8_t *p = glue_dma_host(address, size);
    if (p == NULL) {
        memset(stray, 0, sizeof(stray));
        return stray;
    }
    return p;
}

static uint32_t load32(uint32_t address) {
    const uint8_t *p = mem(address, 4);
    return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

static void store32(uint32_t address, uint32_t value) {
    uint8_t *p = mem(address, 4);
    p[0] = (uint8_t)value;
    p[1] = (uint8_t)(value >> 8);
    p[2] = (uint8_t)(value >> 16);
    p[3] = (uint8_t)(value >> 24);
}

static uint16_t load16(uint32_t address) {
    const uint8_t *p = mem(address, 2);
    return (uint16_t)(p[0] | p[1] << 8);
}

static void store16(uint32_t address, uint16_t value) {
    uint8_t *p = mem(address, 2);
    p[0] = (uint8_t)value;
    p[1] = (uint8_t)(value >> 8);
}

static void fault(struct emu_ohci *emu, const char *what, uint32_t address) {
    if (emu->faults == 0) {
        snprintf(emu->fault, sizeof(emu->fault), "%s (%#x)", what, address);
    }
    emu->faults++;
    if (!emu->quiet) {
        fprintf(stderr, "emu_ohci: %s (%#x)\n", what, address);
    }
}

static uint64_t now(void) {
    return glue_time();
}

static size_t num_ports(struct emu_ohci *emu) {
    size_t n = emu->rh_a & RHA_NDP_MASK;
    return n < EMU_OHCI_PORTS ? n : EMU_OHCI_PORTS;
}

// Devices

static struct emu_ohci_toggles *toggles_of(struct emu_ohci *emu, struct model_device *model) {
    struct emu_ohci_toggles *free_slot = NULL;
    for (size_t i = 0; i < EMU_OHCI_DEVICES; i++) {
        if (emu->toggles[i].model == model) {
            return &emu->toggles[i];
        }
        if (emu->toggles[i].model == NULL && free_slot == NULL) {
            free_slot = &emu->toggles[i];
        }
    }
    if (free_slot == NULL) {
        fault(emu, "too many devices", 0);
        free_slot = &emu->toggles[0];
    }
    free_slot->model = model;
    free_slot->bits = 0;
    return free_slot;
}

// The devices at `address` below `model`, the first of them in *found.
static size_t find_below(
    struct model_device *model,
    uint8_t address,
    size_t depth,
    struct model_device **found
) {
    size_t n = 0;
    if (model->address == address) {
        *found = model;
        n++;
    }
    if (model->hub == NULL || depth > 6) {
        return n;
    }
    // A hub repeats traffic only to its enabled ports (USB 2.0 11.5), so a
    // device on one that lost its power, its address stale, does not answer.
    for (size_t i = 1; i <= model->hub->num_ports; i++) {
        struct model_device *child = model_hub_child(model->hub, i);
        const struct model_hub_port *p = &model->hub->ports[i - 1];
        if (child == NULL || !p->powered || !p->enabled || p->resetting || p->suspended) {
            continue;
        }
        struct model_device *below = NULL;
        size_t m = find_below(child, address, depth + 1, &below);
        if (m != 0 && n == 0) {
            *found = below;
        }
        n += m;
    }
    return n;
}

static bool port_power(struct emu_ohci *emu, const struct emu_ohci_port *p) {
    return (emu->rh_a & EMU_OHCI_NPS) != 0 || p->powered;
}

static bool connected(struct emu_ohci *emu, const struct emu_ohci_port *p) {
    return p->model != NULL && port_power(emu, p);
}

// The device at `address` that traffic reaches: behind an enabled root port,
// through hubs, none of them suspended. Where two answer, their packets
// collide, and neither is heard.
static struct model_device *find(struct emu_ohci *emu, uint8_t address) {
    struct model_device *found = NULL;
    size_t n = 0;
    for (size_t i = 0; i < num_ports(emu); i++) {
        struct emu_ohci_port *p = &emu->ports[i];
        if (!connected(emu, p) || !p->enabled || p->suspended || p->resetting) {
            continue;
        }
        struct model_device *below = NULL;
        size_t m = find_below(p->model, address, 0, &below);
        if (m != 0 && n == 0) {
            found = below;
        }
        n += m;
    }
    if (n > 1) {
        emu->collisions++;
        if (!emu->quiet) {
            fprintf(stderr, "emu_ohci: %zu devices at address %u\n", n, address);
        }
        return NULL;
    }
    return found;
}

// A SET_INTERFACE brings the interface's endpoints back to DATA0 (USB 2.0
// 9.1.1.5).
static void reset_interface_toggles(
    struct emu_ohci *emu,
    struct model_device *model,
    uint8_t interface
) {
    struct emu_ohci_toggles *t = toggles_of(emu, model);
    for (size_t c = 0; c < model->num_configs; c++) {
        const uint8_t *config = model->configs[c];
        if (config[5] != model->configuration) {
            continue;
        }
        size_t total = model_config_length(config);
        int current = -1;
        for (size_t off = 0; off + 2 <= total && config[off] != 0; off += config[off]) {
            if (config[off + 1] == TENDRIL_DT_INTERFACE) {
                current = config[off + 2];
            } else if (config[off + 1] == TENDRIL_DT_ENDPOINT && current == interface) {
                t->bits &= ~model_halt_bit(config[off + 2]);
            }
        }
    }
}

// What a standard request done does to the device's data toggles.
static void track_request(
    struct emu_ohci *emu,
    struct model_device *model,
    const struct model_setup *s
) {
    if ((s->request_type & TENDRIL_TYPE_MASK) != TENDRIL_TYPE_STANDARD) {
        return;
    }
    if (s->request == TENDRIL_REQ_SET_CONFIGURATION) {
        toggles_of(emu, model)->bits = 0;
    } else if (s->request == TENDRIL_REQ_SET_INTERFACE) {
        reset_interface_toggles(emu, model, (uint8_t)s->index);
    } else if (s->request == TENDRIL_REQ_CLEAR_FEATURE
            && (s->request_type & TENDRIL_RECIP_MASK) == TENDRIL_RECIP_ENDPOINT
            && s->value == 0) {
        toggles_of(emu, model)->bits &= ~model_halt_bit((uint8_t)s->index);
    }
}

// Checks the toggle the host sends or expects first against the device's, and
// moves both on by `packets`; the toggle that comes next.
static uint32_t step_toggle(
    struct emu_ohci *emu,
    struct model_device *model,
    uint8_t address,
    uint32_t toggle,
    size_t packets
) {
    struct emu_ohci_toggles *t = toggles_of(emu, model);
    uint32_t bit = model_halt_bit(address);
    uint32_t device = (t->bits & bit) != 0 ? 1 : 0;
    if (device != toggle) {
        emu->toggle_errors++;
        if (!emu->quiet) {
            fprintf(stderr, "emu_ohci: data toggle out of step on endpoint %02x\n", address);
        }
    }
    uint32_t next = toggle ^ (uint32_t)(packets & 1);
    if (next != 0) {
        t->bits |= bit;
    } else {
        t->bits &= ~bit;
    }
    return next;
}

static bool injected(struct emu_ohci *emu, uint8_t address, uint8_t endpoint, uint32_t *cc) {
    bool hit = false;
    for (size_t i = 0; i < EMU_OHCI_INJECTIONS; i++) {
        struct emu_ohci_injection *j = &emu->injections[i];
        if (j->count == 0 || j->address != address || j->endpoint != endpoint) {
            continue;
        }
        if (j->after != 0) {
            j->after--;
        } else if (!hit) {
            j->count--;
            *cc = j->cc;
            hit = true;
        }
    }
    return hit;
}

// Interrupts and the done queue

static void raise(struct emu_ohci *emu, uint32_t bits) {
    emu->status |= bits & ~emu->status_drop;
}

static void written_back(struct emu_ohci *emu, uint32_t ed, uint32_t td, int kind) {
    if (emu->writeback != NULL) {
        emu->writeback(emu, ed, td, kind);
    }
}

static void port_change(struct emu_ohci *emu, struct emu_ohci_port *p, uint32_t bits) {
    if ((p->change & bits) != bits) {
        raise(emu, EMU_OHCI_RHSC);
    }
    p->change |= bits;
}

// Puts a retired descriptor on the done queue (OHCI 1.0a, 6.4.4.3).
static void retire(struct emu_ohci *emu, uint32_t td, uint32_t flags) {
    store32(td + 8, emu->done_head);
    emu->done_head = td;
    uint32_t di = (flags >> TD_DI_SHIFT) & 7;
    if (di < emu->done_counter) {
        emu->done_counter = di;
    }
}

// Ends a general TD with `cc`, its next toggle `toggle`, and moves HeadP on,
// halting the descriptor on an error.
static void retire_td(
    struct emu_ohci *emu,
    uint32_t ed,
    uint32_t td,
    uint32_t cc,
    uint32_t ec,
    uint32_t toggle
) {
    uint32_t flags = load32(td) & ~TD_STATE_MASK;
    flags |= cc << TD_CC_SHIFT | ec << TD_EC_SHIFT | (2 | toggle) << TD_T_SHIFT;
    store32(td, flags);
    uint32_t next = load32(td + 8) & ED_PTR_MASK;
    uint32_t head = next | toggle << 1;
    if (cc != EMU_OHCI_CC_NOERROR) {
        head |= ED_HALTED;
    }
    store32(ed + 8, head);
    retire(emu, td, flags);
    written_back(emu, ed, td, EMU_OHCI_WB_TD);
}

static bool retried(uint32_t cc) {
    switch (cc) {
        case EMU_OHCI_CC_CRC:
        case EMU_OHCI_CC_BITSTUFFING:
        case EMU_OHCI_CC_TOGGLE_MISMATCH:
        case EMU_OHCI_CC_NOT_RESPONDING:
        case EMU_OHCI_CC_PID_CHECK:
        case EMU_OHCI_CC_UNEXPECTED_PID: {
            return true;
        }
        default: {
            return false;
        }
    }
}

// A transaction failed with `cc`: a transmission error is retried until it
// happens three times in a row (OHCI 1.0a, 4.3.1.3.3), anything else ends the
// TD at once.
static void fail_td(struct emu_ohci *emu, uint32_t ed, uint32_t td, uint32_t cc, uint32_t toggle) {
    uint32_t flags = load32(td);
    uint32_t ec = (flags >> TD_EC_SHIFT) & 3;
    if (retried(cc) && ec < 2) {
        flags &= ~((uint32_t)0xf << TD_CC_SHIFT | (uint32_t)3 << TD_EC_SHIFT);
        store32(td, flags | cc << TD_CC_SHIFT | (ec + 1) << TD_EC_SHIFT);
        written_back(emu, ed, td, EMU_OHCI_WB_PARTIAL);
        return;
    }
    retire_td(emu, ed, td, cc, retried(cc) ? 3 : 0, toggle);
}

// TD buffers

// The bytes from CurrentBufferPointer to BufferEnd, which cross at most one
// page boundary, to BufferEnd's page (OHCI 1.0a, 4.3.1.3.1).
static bool buffer_length(uint32_t cbp, uint32_t be, size_t *length) {
    if (cbp == 0) {
        *length = 0;
        return true;
    }
    size_t n;
    if (((cbp ^ be) & ~(uint32_t)0xfff) == 0) {
        if (be < cbp) {
            return false;
        }
        n = be - cbp + 1;
    } else {
        n = (size_t)(0x1000 - (cbp & 0xfff)) + (be & 0xfff) + 1;
    }
    *length = n;
    return n <= 0x2000;
}

static uint32_t buffer_at(uint32_t cbp, uint32_t be, size_t offset) {
    size_t first = 0x1000 - (cbp & 0xfff);
    if (offset < first) {
        return cbp + (uint32_t)offset;
    }
    return (be & ~(uint32_t)0xfff) + (uint32_t)(offset - first);
}

static void buffer_read(uint32_t cbp, uint32_t be, size_t offset, uint8_t *out, size_t n) {
    for (size_t i = 0; i < n; i++) {
        out[i] = *mem(buffer_at(cbp, be, offset + i), 1);
    }
}

static void buffer_write(uint32_t cbp, uint32_t be, size_t offset, const uint8_t *in, size_t n) {
    for (size_t i = 0; i < n; i++) {
        *mem(buffer_at(cbp, be, offset + i), 1) = in[i];
    }
}

// Control transfers

static struct emu_ohci_control *control_of(struct emu_ohci *emu, uint32_t ed, bool create) {
    struct emu_ohci_control *oldest = &emu->controls[0];
    for (size_t i = 0; i < EMU_OHCI_CONTROLS; i++) {
        struct emu_ohci_control *c = &emu->controls[i];
        if (c->ed == ed && c->active) {
            c->used = ++emu->stamp;
            return c;
        }
        if (c->used < oldest->used) {
            oldest = c;
        }
    }
    if (!create) {
        return NULL;
    }
    oldest->ed = ed;
    oldest->used = ++emu->stamp;
    return oldest;
}

static void parse_setup(const uint8_t *raw, struct model_setup *s) {
    s->request_type = raw[0];
    s->request = raw[1];
    s->value = (uint16_t)(raw[2] | raw[3] << 8);
    s->index = (uint16_t)(raw[4] | raw[5] << 8);
    s->length = (uint16_t)(raw[6] | raw[7] << 8);
}

// What one visit to a TD did.
struct visit {
    int status;
    size_t moved;
    bool short_packet;
    size_t packets;
    uint32_t toggle;
};

static size_t packets_of(size_t bytes, size_t mps) {
    return bytes == 0 ? 1 : (bytes + mps - 1) / mps;
}

static void control_stage(
    struct emu_ohci *emu,
    uint32_t ed,
    uint32_t td,
    struct model_device *model,
    int dp,
    size_t mps,
    size_t length,
    size_t want,
    struct visit *v
) {
    uint32_t cbp = load32(td + 4);
    uint32_t be = load32(td + 12);
    if (dp == DP_SETUP) {
        struct emu_ohci_control *c = control_of(emu, ed, true);
        if (length != 8 || v->toggle != 0) {
            fault(emu, "a SETUP other than 8 bytes of DATA0", td);
        }
        // Without its 8 bytes, the SETUP goes unanswered.
        if (length < 8) {
            v->status = TENDRIL_ERR_TIMEOUT;
            return;
        }
        buffer_read(cbp, be, 0, c->setup, 8);
        c->active = true;
        c->answered = false;
        c->size = 0;
        c->pos = 0;
        v->status = TENDRIL_OK;
        v->moved = length;
        v->toggle = 1;
        return;
    }
    struct emu_ohci_control *c = control_of(emu, ed, false);
    if (c == NULL) {
        fault(emu, "a control stage without its SETUP", td);
        v->status = TENDRIL_ERR_STALL;
        return;
    }
    struct model_setup s;
    parse_setup(c->setup, &s);
    bool data_in = (s.request_type & TENDRIL_DIR_IN) != 0;
    if (s.length != 0 && (dp == DP_IN) == data_in) {
        // The data stage starts at DATA1, its packets all full but the last.
        size_t before = data_in ? c->pos : c->size;
        if (v->toggle != ((1 + before / mps) & 1)) {
            fault(emu, "a control data stage out of toggle", td);
        }
        if (data_in && !c->answered) {
            size_t size = s.length < EMU_OHCI_CONTROL_DATA ? s.length : EMU_OHCI_CONTROL_DATA;
            size_t actual = 0;
            int st = model_control(model, &s, c->data, size, &actual);
            if (st != TENDRIL_OK) {
                v->status = st;
                return;
            }
            c->answered = true;
            c->size = actual;
        }
        if (!data_in) {
            if (c->size + want > EMU_OHCI_CONTROL_DATA) {
                fault(emu, "control data past what the emulator holds", td);
                want = EMU_OHCI_CONTROL_DATA - c->size;
            }
            buffer_read(cbp, be, 0, c->data + c->size, want);
            c->size += want;
            v->moved = want;
            v->status = TENDRIL_OK;
            return;
        }
        // The device sends packets of its own size: a smaller one than the
        // descriptor's ends the stage early, and a larger one babbles.
        size_t dmps = model->device[7];
        size_t left = c->size - c->pos;
        size_t n = want < left ? want : left;
        size_t packet = left < dmps ? left : dmps;
        if (dmps > mps && packet > mps) {
            v->status = TENDRIL_ERR_BABBLE;
            return;
        }
        if (dmps < mps && n > dmps) {
            n = dmps;
        }
        buffer_write(cbp, be, 0, c->data + c->pos, n);
        c->pos += n;
        v->moved = n;
        v->short_packet = n < want;
        v->status = TENDRIL_OK;
        return;
    }
    if (s.length == 0 && dp != DP_IN) {
        fault(emu, "a status stage of no data not IN", td);
    }
    if (v->toggle != 1 || length != 0) {
        fault(emu, "a status stage other than an empty DATA1", td);
    }
    if (!c->answered) {
        if (!data_in && c->size != s.length) {
            fault(emu, "control OUT data other than wLength", td);
        }
        size_t actual = 0;
        int st = model_control(model, &s, c->data, data_in ? 0 : c->size, &actual);
        if (st != TENDRIL_OK) {
            v->status = st;
            return;
        }
        c->answered = true;
        track_request(emu, model, &s);
    }
    c->active = false;
    v->status = TENDRIL_OK;
}

// Bulk and interrupt transfers, and the data stages of control ones, at most
// `want` bytes of what is left.
static void data_stage(
    struct model_device *model,
    uint8_t address,
    uint32_t td,
    size_t want,
    struct visit *v
) {
    static uint8_t buf[0x2000];
    uint32_t cbp = load32(td + 4);
    uint32_t be = load32(td + 12);
    size_t actual = 0;
    bool in = (address & TENDRIL_DIR_IN) != 0;
    if (!in) {
        buffer_read(cbp, be, 0, buf, want);
    }
    int st = model_transfer(model, address, 0, buf, want, &actual);
    v->status = st;
    if (st != TENDRIL_OK) {
        return;
    }
    if (!in) {
        v->moved = want;
        return;
    }
    buffer_write(cbp, be, 0, buf, actual);
    v->moved = actual;
    v->short_packet = actual < want;
}

static uint32_t error_code(int status) {
    switch (status) {
        case TENDRIL_ERR_STALL: {
            return EMU_OHCI_CC_STALL;
        }
        case TENDRIL_ERR_BABBLE: {
            return EMU_OHCI_CC_DATA_OVERRUN;
        }
        default: {
            return EMU_OHCI_CC_NOT_RESPONDING;
        }
    }
}

// Serves the TD at the head of `ed`; whether anything moved.
static bool general_ed(struct emu_ohci *emu, uint32_t ed, int list) {
    uint32_t flags = load32(ed);
    uint32_t head = load32(ed + 8);
    uint32_t td = head & ED_PTR_MASK;
    if (td == 0) {
        fault(emu, "a transfer descriptor at 0", ed);
        return false;
    }
    uint32_t tdf = load32(td);
    uint32_t cbp = load32(td + 4);
    uint32_t be = load32(td + 12);
    size_t mps = (flags >> 16) & 0x7ff;
    uint8_t fa = (uint8_t)(flags & 0x7f);
    uint8_t en = (uint8_t)((flags >> 7) & 0xf);
    uint32_t d = (flags >> 11) & 3;
    int dp = (int)(d == DP_OUT || d == DP_IN ? d : (tdf >> TD_DP_SHIFT) & 3);
    uint32_t ec = (tdf >> TD_EC_SHIFT) & 3;
    size_t length;

    if (ec == 0 && (tdf >> TD_CC_SHIFT) != CC_FRESH) {
        fault(emu, "a transfer descriptor not set up", td);
    }
    if (dp == 3 || (dp == DP_SETUP && list != LIST_CONTROL)) {
        fault(emu, "a transfer descriptor of no direction", td);
        return false;
    }
    if (!buffer_length(cbp, be, &length)) {
        fault(emu, "a transfer descriptor buffer past two pages", td);
        return false;
    }
    struct visit v = { 0, 0, false, 0, 0 };
    v.toggle = (tdf >> TD_T_SHIFT & 2) != 0 ? (tdf >> TD_T_SHIFT) & 1 : (head >> 1) & 1;
    uint32_t cc;
    if (injected(emu, fa, en, &cc)) {
        fail_td(emu, ed, td, cc, v.toggle);
        return true;
    }
    struct model_device *model = find(emu, fa);
    bool low = (flags & ED_LOW_SPEED) != 0;
    if (model != NULL && low != (model->speed == TENDRIL_SPEED_LOW)) {
        fault(emu, "an endpoint descriptor of the wrong speed", ed);
        model = NULL;
    }
    if (model == NULL) {
        fail_td(emu, ed, td, EMU_OHCI_CC_NOT_RESPONDING, v.toggle);
        return true;
    }
    size_t want = length;
    if (emu->td_packets != 0 && want > emu->td_packets * mps) {
        want = emu->td_packets * mps;
    }
    uint8_t address = (uint8_t)(en | (dp == DP_IN ? TENDRIL_DIR_IN : 0));
    if (list == LIST_CONTROL) {
        control_stage(emu, ed, td, model, dp, mps, length, want, &v);
    } else {
        data_stage(model, address, td, want, &v);
    }
    if (v.status == MODEL_PENDING) {
        return false;
    }
    if (v.status != TENDRIL_OK) {
        fail_td(emu, ed, td, error_code(v.status), v.toggle);
        return true;
    }
    size_t packets = v.short_packet ? v.moved / mps + 1 : packets_of(v.moved, mps);
    uint32_t next;
    if (list == LIST_CONTROL) {
        next = v.toggle ^ (uint32_t)(packets & 1);
    } else {
        next = step_toggle(emu, model, address, v.toggle, packets);
    }
    if (!v.short_packet && v.moved < length) {
        // Part way through: the TD keeps its toggle, and goes on next time.
        store32(td + 4, buffer_at(cbp, be, v.moved));
        tdf &= ~TD_STATE_MASK;
        store32(td, tdf | CC_FRESH << TD_CC_SHIFT | (2 | next) << TD_T_SHIFT);
        written_back(emu, ed, td, EMU_OHCI_WB_PARTIAL);
        return true;
    }
    uint32_t done = EMU_OHCI_CC_NOERROR;
    if (v.short_packet) {
        store32(td + 4, buffer_at(cbp, be, v.moved));
        if ((tdf & TD_ROUNDING) == 0) {
            done = EMU_OHCI_CC_DATA_UNDERRUN;
        }
    } else {
        store32(td + 4, 0);
    }
    retire_td(emu, ed, td, done, 0, next);
    return true;
}

// Isochronous transfers (OHCI 1.0a, 4.3.2)

static void retire_itd(struct emu_ohci *emu, uint32_t ed, uint32_t td, uint32_t cc) {
    uint32_t flags = load32(td) & ~((uint32_t)0xf << TD_CC_SHIFT);
    flags |= cc << TD_CC_SHIFT;
    store32(td, flags);
    uint32_t head = load32(ed + 8);
    store32(ed + 8, (load32(td + 8) & ED_PTR_MASK) | (head & ED_CARRY));
    retire(emu, td, flags);
    written_back(emu, ed, td, EMU_OHCI_WB_ITD);
}

static void serve_packet(struct emu_ohci *emu, uint32_t ed, uint32_t td, size_t r) {
    static uint8_t buf[1024];
    uint32_t flags = load32(ed);
    uint32_t tdf = load32(td);
    size_t fc = (tdf >> 24) & 7;
    uint32_t bp0 = load32(td + 4) & ~(uint32_t)0xfff;
    uint32_t be = load32(td + 12);
    uint16_t off = load16(td + 16 + 2 * (uint32_t)r);
    if (off >> 13 != 7) {
        fault(emu, "an isochronous packet not left to the controller", td);
    }
    size_t start = off & 0x1fff;
    size_t end;
    if (r < fc) {
        end = load16(td + 16 + 2 * (uint32_t)(r + 1)) & 0x1fff;
    } else {
        end = (((be ^ bp0) & ~(uint32_t)0xfff) != 0 ? 0x1000 : 0) + (be & 0xfff) + 1;
    }
    if (end < start || end - start > sizeof(buf)) {
        fault(emu, "an isochronous packet of a bad size", td);
        end = start;
    }
    if (bp0 == 0 || (be & ~(uint32_t)0xfff) == 0) {
        fault(emu, "an isochronous transfer descriptor of no buffer", td);
        end = start;
    }
    size_t size = end - start;
    uint8_t fa = (uint8_t)(flags & 0x7f);
    uint8_t en = (uint8_t)((flags >> 7) & 0xf);
    bool in = ((flags >> 11) & 3) == DP_IN;
    uint8_t address = (uint8_t)(en | (in ? TENDRIL_DIR_IN : 0));
    uint32_t cc = EMU_OHCI_CC_NOERROR;
    size_t actual = 0;
    if (!injected(emu, fa, en, &cc)) {
        struct model_device *model = find(emu, fa);
        if (model == NULL) {
            cc = EMU_OHCI_CC_NOT_RESPONDING;
        } else {
            for (size_t i = 0; !in && i < size; i++) {
                size_t v = start + i;
                uint32_t page = (v & 0x1000) != 0 ? be & ~(uint32_t)0xfff : bp0;
                buf[i] = *mem(page | (uint32_t)(v & 0xfff), 1);
            }
            int st = model_transfer(model, address, 0, buf, size, &actual);
            if (st == TENDRIL_OK && in) {
                cc = actual < size ? EMU_OHCI_CC_DATA_UNDERRUN : EMU_OHCI_CC_NOERROR;
                emu->iso_in += actual;
            } else if (st == TENDRIL_OK) {
                emu->iso_out += size;
            } else {
                cc = error_code(st);
                actual = 0;
            }
            for (size_t i = 0; in && i < actual; i++) {
                size_t v = start + i;
                uint32_t page = (v & 0x1000) != 0 ? be & ~(uint32_t)0xfff : bp0;
                *mem(page | (uint32_t)(v & 0xfff), 1) = buf[i];
            }
        }
    }
    uint16_t psw = (uint16_t)(cc << 12 | (in ? actual : 0));
    store16(td + 16 + 2 * (uint32_t)r, psw);
    if (r == fc) {
        retire_itd(emu, ed, td, EMU_OHCI_CC_NOERROR);
    } else {
        written_back(emu, ed, td, EMU_OHCI_WB_PACKET);
    }
}

static void iso_ed(struct emu_ohci *emu, uint32_t ed) {
    for (size_t steps = 0; steps < MAX_WALK; steps++) {
        uint32_t head = load32(ed + 8);
        uint32_t td = head & ED_PTR_MASK;
        if (td == (load32(ed + 4) & ED_PTR_MASK) || (head & ED_HALTED) != 0) {
            return;
        }
        if (td == 0 || (td & 0x1f) != 0) {
            fault(emu, "an isochronous transfer descriptor not on 32 bytes", td);
            return;
        }
        uint32_t tdf = load32(td);
        uint16_t r = (uint16_t)(emu->fm_number - (tdf & 0xffff));
        if (r >= 0x8000) {
            return;
        }
        if (r > ((tdf >> 24) & 7)) {
            // Too late for any of its packets left (OHCI 1.0a, 6.4.4.1).
            retire_itd(emu, ed, td, EMU_OHCI_CC_DATA_OVERRUN);
            continue;
        }
        serve_packet(emu, ed, td, r);
        return;
    }
    fault(emu, "an isochronous list that does not end", ed);
}

// Lists

static bool has_work(uint32_t ed) {
    uint32_t flags = load32(ed);
    uint32_t head = load32(ed + 8);
    return (flags & ED_SKIP) == 0 && (head & ED_HALTED) == 0
        && (head & ED_PTR_MASK) != (load32(ed + 4) & ED_PTR_MASK);
}

static bool check_ed(struct emu_ohci *emu, uint32_t ed) {
    if ((ed & 0xf) != 0) {
        fault(emu, "an endpoint descriptor not on 16 bytes", ed);
        return false;
    }
    uint32_t flags = load32(ed);
    // A freed descriptor reads as zeroes.
    if ((flags & ED_SKIP) == 0 && ((flags >> 16) & 0x7ff) == 0) {
        fault(emu, "an endpoint descriptor of no packet size", ed);
        return false;
    }
    return true;
}

static void periodic(struct emu_ohci *emu) {
    uint32_t ed = load32(emu->hcca + 4 * (emu->fm_number & 31));
    for (size_t steps = 0; ed != 0; steps++) {
        if (steps == MAX_WALK) {
            fault(emu, "a periodic list that does not end", ed);
            break;
        }
        if (!check_ed(emu, ed)) {
            break;
        }
        emu->period_current = ed;
        uint32_t flags = load32(ed);
        if ((flags & ED_ISO) != 0 && (emu->control & CTL_IE) == 0) {
            break;
        }
        if (has_work(ed)) {
            if ((flags & ED_ISO) != 0) {
                iso_ed(emu, ed);
            } else {
                (void)general_ed(emu, ed, LIST_PERIODIC);
            }
        }
        ed = load32(ed + 12) & ED_PTR_MASK;
    }
    emu->period_current = 0;
}

// One pass over the control or bulk list, if it is enabled and filled (OHCI
// 1.0a, 6.4.2).
static bool pass(
    struct emu_ohci *emu,
    uint32_t enable,
    uint32_t filled,
    uint32_t head,
    uint32_t *current,
    int list,
    size_t *budget
) {
    if ((emu->control & enable) == 0 || (emu->command & filled) == 0) {
        return false;
    }
    emu->command &= ~filled;
    bool found = false;
    bool moved = false;
    uint32_t ed = head;
    for (size_t steps = 0; ed != 0 && *budget != 0; steps++) {
        if (steps == MAX_WALK) {
            fault(emu, "a control or bulk list that does not end", ed);
            break;
        }
        if (!check_ed(emu, ed)) {
            break;
        }
        *current = ed;
        if (has_work(ed)) {
            found = true;
            if (general_ed(emu, ed, list)) {
                moved = true;
                (*budget)--;
            }
        }
        ed = load32(ed + 12) & ED_PTR_MASK;
    }
    *current = 0;
    if (found) {
        emu->command |= filled;
    }
    return moved;
}

// Watching for HeadP changed by the driver under a descriptor in use

static struct emu_ohci_record *record_of(struct emu_ohci *emu, uint32_t ed) {
    for (size_t i = 0; i < emu->num_records; i++) {
        if (emu->records[i].ed == ed) {
            return &emu->records[i];
        }
    }
    return NULL;
}

// Whether the descriptor was new to this frame's look.
static bool observe_ed(struct emu_ohci *emu, uint32_t ed) {
    uint32_t frame = (uint32_t)emu->frames;
    struct emu_ohci_record *r = record_of(emu, ed);
    uint32_t flags = load32(ed);
    uint32_t head = load32(ed + 8);
    if (r != NULL && r->frame == frame) {
        return false;
    }
    if (r == NULL) {
        if (emu->num_records == EMU_OHCI_RECORDS) {
            return true;
        }
        r = &emu->records[emu->num_records++];
        r->ed = ed;
    } else if (r->frame + 1 == frame && (r->flags & ED_SKIP) == 0 && (r->head & ED_HALTED) == 0
            && r->head != head) {
        emu->head_writes++;
        if (!emu->quiet) {
            fprintf(stderr, "emu_ohci: HeadP changed under an active descriptor (%#x)\n", ed);
        }
    }
    r->frame = frame;
    r->flags = flags;
    r->head = head;
    return true;
}

static void observe_list(struct emu_ohci *emu, uint32_t ed) {
    for (size_t steps = 0; ed != 0 && steps < MAX_WALK && (ed & 0xf) == 0; steps++) {
        if (!observe_ed(emu, ed)) {
            return;
        }
        ed = load32(ed + 12) & ED_PTR_MASK;
    }
}

static void observe(struct emu_ohci *emu) {
    observe_list(emu, emu->control_head);
    observe_list(emu, emu->bulk_head);
    for (size_t i = 0; i < 32; i++) {
        observe_list(emu, load32(emu->hcca + 4 * (uint32_t)i) & ED_PTR_MASK);
    }
    size_t kept = 0;
    for (size_t i = 0; i < emu->num_records; i++) {
        if (emu->records[i].frame == (uint32_t)emu->frames) {
            emu->records[kept++] = emu->records[i];
        }
    }
    emu->num_records = kept;
}

static void snapshot(struct emu_ohci *emu) {
    for (size_t i = 0; i < emu->num_records; i++) {
        emu->records[i].flags = load32(emu->records[i].ed);
        emu->records[i].head = load32(emu->records[i].ed + 8);
    }
}

// Frames

static void run_frame(struct emu_ohci *emu) {
    emu->frames++;
    emu->fm_number = (emu->fm_number + 1) & 0xffff;
    if ((emu->fm_number & 0x7fff) == 0) {
        raise(emu, EMU_OHCI_FNO);
    }
    raise(emu, EMU_OHCI_SF);
    if (emu->hcca == 0) {
        // Firmware's own schedule, which the emulator does not run.
        if (emu->started) {
            fault(emu, "a frame with no HCCA", 0);
        }
        return;
    }
    store16(emu->hcca + 0x80, (uint16_t)emu->fm_number);
    store16(emu->hcca + 0x82, 0);
    observe(emu);
    if (emu->skip_periodic != 0) {
        emu->skip_periodic--;
        raise(emu, EMU_OHCI_SO);
        uint32_t soc = ((emu->command >> CMD_SOC_SHIFT) + 1) & 3;
        emu->command = (emu->command & ~CMD_SOC_MASK) | soc << CMD_SOC_SHIFT;
    } else if ((emu->control & CTL_PLE) != 0) {
        periodic(emu);
    }
    size_t budget = emu->td_budget != 0 ? emu->td_budget : DEFAULT_BUDGET;
    bool moved = true;
    while (moved && budget != 0) {
        bool control = pass(
            emu, EMU_OHCI_CLE, CMD_CLF, emu->control_head, &emu->control_current, LIST_CONTROL,
            &budget
        );
        bool bulk = pass(
            emu, EMU_OHCI_BLE, CMD_BLF, emu->bulk_head, &emu->bulk_current, LIST_BULK, &budget
        );
        moved = control || bulk;
    }
    // The done queue goes out once its interrupt delay has run down and the
    // last one was taken (OHCI 1.0a, 6.5.3).
    if (emu->done_head != 0 && emu->done_counter == 0 && (emu->status & EMU_OHCI_WDH) == 0) {
        uint32_t others = (emu->status & emu->enable & INT_ALL & ~EMU_OHCI_WDH) != 0 ? 1 : 0;
        store32(emu->hcca + 0x84, emu->done_head | others);
        raise(emu, EMU_OHCI_WDH);
        emu->done_head = 0;
        emu->done_counter = 7;
    } else if (emu->done_counter != 7 && emu->done_counter != 0) {
        emu->done_counter--;
    }
    snapshot(emu);
}

// Resets and state changes

static void forget_device(struct emu_ohci *emu, struct model_device *model) {
    for (size_t i = 0; i < EMU_OHCI_DEVICES; i++) {
        if (emu->toggles[i].model == model) {
            emu->toggles[i].bits = 0;
        }
    }
}

static void reset_device(struct emu_ohci *emu, struct model_device *model) {
    model_reset(model);
    forget_device(emu, model);
}

static void forget_schedule(struct emu_ohci *emu) {
    emu->done_head = 0;
    emu->done_counter = 7;
    emu->num_records = 0;
    for (size_t i = 0; i < EMU_OHCI_CONTROLS; i++) {
        emu->controls[i].active = false;
    }
}

// HcCommandStatus.HCR: the operational registers but IR and RWC go back to
// their defaults, and the controller is suspended (OHCI 1.0a, 5.1.1.4).
static void software_reset(struct emu_ohci *emu) {
    emu->resetting = false;
    emu->halted = false;
    emu->control = (emu->control & (EMU_OHCI_IR | EMU_OHCI_RWC)) | EMU_OHCI_HCFS_SUSPEND;
    emu->command = 0;
    emu->status = 0;
    emu->enable = 0;
    emu->hcca = 0;
    emu->period_current = 0;
    emu->control_head = 0;
    emu->control_current = 0;
    emu->bulk_head = 0;
    emu->bulk_current = 0;
    emu->fm_interval = FM_DEFAULT;
    emu->fm_number = 0;
    emu->periodic_start = 0;
    emu->ls_threshold = LST_DEFAULT;
    forget_schedule(emu);
}

// USBRESET drives reset down every port.
static void bus_reset(struct emu_ohci *emu) {
    for (size_t i = 0; i < num_ports(emu); i++) {
        struct emu_ohci_port *p = &emu->ports[i];
        p->enabled = false;
        p->suspended = false;
        p->resetting = false;
        p->resuming = false;
        if (connected(emu, p)) {
            reset_device(emu, p->model);
        }
    }
}

static void control_write(struct emu_ohci *emu, uint32_t value) {
    uint32_t old = emu->control & EMU_OHCI_HCFS_MASK;
    uint32_t state = value & EMU_OHCI_HCFS_MASK;
    emu->control = value & CTL_MASK;
    if (state == old) {
        return;
    }
    switch (state) {
        case EMU_OHCI_HCFS_RESET: {
            bus_reset(emu);
            break;
        }
        case EMU_OHCI_HCFS_RESUME: {
            // Resume signalling on every port ends their suspends (OHCI 1.0a,
            // 7.4.4 PSS).
            for (size_t i = 0; i < num_ports(emu); i++) {
                emu->ports[i].suspended = false;
                emu->ports[i].resuming = false;
            }
            break;
        }
        case EMU_OHCI_HCFS_OPERATIONAL: {
            emu->frame_next = now() + NS_PER_MS;
            emu->started = true;
            break;
        }
        default: {
            break;
        }
    }
}

static void command_write(struct emu_ohci *emu, uint32_t value) {
    if ((value & CMD_HCR) != 0 && !emu->resetting) {
        emu->command |= CMD_HCR;
        emu->resetting = true;
        emu->hcr_end = now() + HCR_NS;
    }
    emu->command |= value & (CMD_CLF | CMD_BLF);
    if ((value & CMD_OCR) != 0) {
        emu->command |= CMD_OCR;
        raise(emu, EMU_OHCI_OC);
        // The OwnershipChange interrupt reaches SMM only unmasked (OHCI 1.0a,
        // 7.1.4 OC).
        uint32_t wanted = EMU_OHCI_OC | EMU_OHCI_MIE;
        if ((emu->control & EMU_OHCI_IR) != 0 && (emu->enable & wanted) == wanted
         && emu->smm == EMU_OHCI_SMM_RELEASE && !emu->releasing) {
            emu->releasing = true;
            emu->smm_at = now() + emu->smm_delay_ms * NS_PER_MS;
        }
    }
}

static void smm_release(struct emu_ohci *emu) {
    emu->releasing = false;
    emu->control &= ~EMU_OHCI_IR;
    emu->command &= ~CMD_OCR;
    emu->status &= ~EMU_OHCI_OC;
    emu->enable &= ~(EMU_OHCI_OC | EMU_OHCI_MIE);
}

static void port_on(struct emu_ohci *emu, struct emu_ohci_port *p) {
    if (p->powered) {
        return;
    }
    bool was = connected(emu, p);
    p->powered = true;
    if (!was && connected(emu, p)) {
        port_change(emu, p, PS_CSC);
    }
}

static void port_off(struct emu_ohci *emu, struct emu_ohci_port *p) {
    if (!p->powered) {
        return;
    }
    bool was = connected(emu, p);
    p->powered = false;
    if (was && !connected(emu, p)) {
        p->enabled = false;
        p->suspended = false;
        p->resetting = false;
        p->resuming = false;
        port_change(emu, p, PS_CSC);
    }
}

// Whether port `n` answers SetPortPower and ClearPortPower rather than the
// global switch (OHCI 1.0a, 7.4.2 PPCM).
static bool per_port_power(struct emu_ohci *emu, size_t n) {
    return (emu->rh_a & EMU_OHCI_NPS) == 0 && (emu->rh_a & EMU_OHCI_PSM) != 0
        && (emu->rh_b & (uint32_t)1 << (16 + n)) != 0;
}

static void global_power(struct emu_ohci *emu, bool on) {
    for (size_t n = 1; n <= num_ports(emu); n++) {
        if (per_port_power(emu, n)) {
            continue;
        }
        if (on) {
            port_on(emu, &emu->ports[n - 1]);
        } else {
            port_off(emu, &emu->ports[n - 1]);
        }
    }
}

static uint32_t port_read(struct emu_ohci *emu, size_t n) {
    struct emu_ohci_port *p = &emu->ports[n - 1];
    uint32_t v = p->change;
    if (connected(emu, p)) {
        v |= PS_CCS;
        if (p->model->speed == TENDRIL_SPEED_LOW) {
            v |= PS_LSDA;
        }
    }
    if (p->enabled) {
        v |= PS_PES;
    }
    if (p->suspended) {
        v |= PS_PSS;
    }
    if (p->over_current) {
        v |= PS_POCI;
    }
    if (p->resetting) {
        v |= PS_PRS;
    }
    if (port_power(emu, p) && !((emu->rh_a & EMU_OHCI_NPS) != 0 && emu->nps_reads_off)) {
        v |= PS_PPS;
    }
    return v;
}

static void start_resume(struct emu_ohci_port *p) {
    p->resuming = true;
    p->resume_end = now() + RESUME_MS * NS_PER_MS;
}

static void port_write(struct emu_ohci *emu, size_t n, uint32_t value) {
    struct emu_ohci_port *p = &emu->ports[n - 1];
    bool attached = connected(emu, p);
    p->change &= ~(value & PS_CHANGES);
    if ((value & PS_CLEAR_ENABLE) != 0) {
        p->enabled = false;
        p->suspended = false;
        p->resuming = false;
    }
    // Asked of a port with nothing on it, these report the disconnection again
    // instead (OHCI 1.0a, 7.4.4 CSC).
    if ((value & (PS_SET_ENABLE | PS_SET_SUSPEND | PS_SET_RESET)) != 0 && !attached) {
        port_change(emu, p, PS_CSC);
    }
    if ((value & PS_SET_ENABLE) != 0 && attached) {
        p->enabled = true;
    }
    if ((value & PS_SET_SUSPEND) != 0 && attached && p->enabled && !p->resetting) {
        p->suspended = true;
        p->resuming = false;
    }
    if ((value & PS_CLEAR_SUSPEND) != 0 && p->suspended && !p->resuming) {
        start_resume(p);
    }
    if ((value & PS_SET_RESET) != 0 && attached && !p->resetting) {
        p->resetting = true;
        p->enabled = false;
        p->suspended = false;
        p->resuming = false;
        uint64_t ms = emu->port_reset_ms != 0 ? emu->port_reset_ms : PORT_RESET_MS;
        p->reset_end = now() + ms * NS_PER_MS;
        p->resets++;
    }
    if ((value & PS_SET_POWER) != 0 && per_port_power(emu, n)) {
        port_on(emu, p);
    }
    if ((value & PS_CLEAR_POWER) != 0 && per_port_power(emu, n)) {
        port_off(emu, p);
    }
}

static void rh_status_write(struct emu_ohci *emu, uint32_t value) {
    if ((value & RHS_LPS) != 0) {
        global_power(emu, false);
    }
    if ((value & RHS_LPSC) != 0) {
        global_power(emu, true);
    }
    if ((value & RHS_DRWE) != 0) {
        emu->rh_status |= RHS_DRWE;
    }
    if ((value & RHS_CRWE) != 0) {
        emu->rh_status &= ~RHS_DRWE;
    }
    if ((value & RHS_OCIC) != 0) {
        emu->rh_status &= ~RHS_OCIC;
    }
}

// The fake clock

static bool running(struct emu_ohci *emu) {
    return (emu->control & EMU_OHCI_HCFS_MASK) == EMU_OHCI_HCFS_OPERATIONAL && !emu->halted
        && !emu->resetting;
}

static uint64_t next_due(struct emu_ohci *emu) {
    uint64_t due = UINT64_MAX;
    if (emu->gone) {
        return due;
    }
    if (emu->resetting && !emu->hcr_stuck && emu->hcr_end < due) {
        due = emu->hcr_end;
    }
    if (emu->releasing && emu->smm_at < due) {
        due = emu->smm_at;
    }
    for (size_t i = 0; i < num_ports(emu); i++) {
        struct emu_ohci_port *p = &emu->ports[i];
        if (p->resetting && p->reset_end < due) {
            due = p->reset_end;
        }
        if (p->resuming && p->resume_end < due) {
            due = p->resume_end;
        }
    }
    if (running(emu) && emu->frame_next < due) {
        due = emu->frame_next;
    }
    return due;
}

static void finish_port(struct emu_ohci *emu, struct emu_ohci_port *p, uint64_t due) {
    if (p->resetting && p->reset_end <= due) {
        p->resetting = false;
        if (connected(emu, p)) {
            p->enabled = true;
            reset_device(emu, p->model);
        }
        port_change(emu, p, PS_PRSC);
    }
    if (p->resuming && p->resume_end <= due) {
        p->resuming = false;
        p->suspended = false;
        port_change(emu, p, PS_PSSC);
    }
}

// Runs whatever fell due up to `t`, in order.
static void sync(struct emu_ohci *emu, uint64_t t) {
    for (;;) {
        uint64_t due = next_due(emu);
        if (due > t) {
            return;
        }
        if (emu->resetting && !emu->hcr_stuck && emu->hcr_end == due) {
            software_reset(emu);
            continue;
        }
        if (emu->releasing && emu->smm_at == due) {
            smm_release(emu);
            continue;
        }
        bool port = false;
        for (size_t i = 0; i < num_ports(emu) && !port; i++) {
            struct emu_ohci_port *p = &emu->ports[i];
            port = (p->resetting && p->reset_end == due) || (p->resuming && p->resume_end == due);
            if (port) {
                finish_port(emu, p, due);
            }
        }
        if (!port) {
            run_frame(emu);
            emu->frame_next += NS_PER_MS;
        }
    }
}

// Registers

static bool vanished(struct emu_ohci *emu) {
    emu->accesses++;
    if (emu->gone_after != 0 && --emu->gone_after == 0) {
        emu->gone = true;
    }
    return emu->gone;
}

static uint32_t ones(size_t size) {
    return size >= 4 ? 0xffffffff : ((uint32_t)1 << (8 * size)) - 1;
}

static uint32_t emu_read(struct glue_device *dev, uint32_t offset, size_t size) {
    struct emu_ohci *emu = EMU_OF(dev);
    sync(emu, now());
    if (vanished(emu)) {
        return ones(size);
    }
    if (size != 4 || (offset & 3) != 0) {
        fault(emu, "a register read of other than 32 bits", offset);
        return 0;
    }
    switch (offset) {
        case REG_REVISION: {
            return emu->revision;
        }
        case REG_CONTROL: {
            return emu->control;
        }
        case REG_COMMAND_STATUS: {
            return emu->command;
        }
        case REG_INTR_STATUS: {
            if (emu->poll_ns != 0) {
                glue_set_now(now() + emu->poll_ns);
            }
            return emu->status;
        }
        case REG_INTR_ENABLE:
        case REG_INTR_DISABLE: {
            return emu->enable;
        }
        case REG_HCCA: {
            return emu->hcca;
        }
        case REG_PERIOD_CURRENT_ED: {
            return emu->period_current;
        }
        case REG_CONTROL_HEAD_ED: {
            return emu->control_head;
        }
        case REG_CONTROL_CURRENT_ED: {
            return emu->control_current;
        }
        case REG_BULK_HEAD_ED: {
            return emu->bulk_head;
        }
        case REG_BULK_CURRENT_ED: {
            return emu->bulk_current;
        }
        case REG_DONE_HEAD: {
            return emu->done_head;
        }
        case REG_FM_INTERVAL: {
            return emu->fm_interval;
        }
        case REG_FM_REMAINING: {
            return 0;
        }
        case REG_FM_NUMBER: {
            return emu->fm_number;
        }
        case REG_PERIODIC_START: {
            return emu->periodic_start;
        }
        case REG_LS_THRESHOLD: {
            return emu->ls_threshold;
        }
        case REG_RH_DESC_A: {
            if (emu->ndp_zero_reads != 0) {
                emu->ndp_zero_reads--;
                return emu->rh_a & ~RHA_NDP_MASK;
            }
            return emu->rh_a;
        }
        case REG_RH_DESC_B: {
            return emu->rh_b;
        }
        case REG_RH_STATUS: {
            return emu->rh_status ^ emu->rh_status_flip;
        }
        default: {
            size_t n = (offset - REG_RH_PORT) / 4 + 1;
            if (offset >= REG_RH_PORT && n <= num_ports(emu)) {
                return port_read(emu, n) ^ emu->port_flip[n - 1];
            }
            return 0;
        }
    }
}

static void emu_write(struct glue_device *dev, uint32_t offset, uint32_t value, size_t size) {
    struct emu_ohci *emu = EMU_OF(dev);
    sync(emu, now());
    if (vanished(emu)) {
        return;
    }
    if (size != 4 || (offset & 3) != 0) {
        fault(emu, "a register write of other than 32 bits", offset);
        return;
    }
    switch (offset) {
        case REG_CONTROL: {
            control_write(emu, value);
            break;
        }
        case REG_COMMAND_STATUS: {
            command_write(emu, value);
            break;
        }
        case REG_INTR_STATUS: {
            emu->status &= ~(value & INT_ALL);
            break;
        }
        case REG_INTR_ENABLE: {
            emu->enable |= value & (INT_ALL | EMU_OHCI_MIE);
            break;
        }
        case REG_INTR_DISABLE: {
            emu->enable &= ~value;
            break;
        }
        case REG_HCCA: {
            emu->hcca = value & ~(uint32_t)0xff;
            break;
        }
        case REG_CONTROL_HEAD_ED: {
            emu->control_head = value & ED_PTR_MASK;
            break;
        }
        case REG_CONTROL_CURRENT_ED: {
            // Only with the list disabled (OHCI 1.0a, 7.2.2).
            if ((emu->control & EMU_OHCI_CLE) != 0) {
                fault(emu, "HcControlCurrentED written with the control list on", value);
            }
            emu->control_current = value & ED_PTR_MASK;
            break;
        }
        case REG_BULK_HEAD_ED: {
            emu->bulk_head = value & ED_PTR_MASK;
            break;
        }
        case REG_BULK_CURRENT_ED: {
            if ((emu->control & EMU_OHCI_BLE) != 0) {
                fault(emu, "HcBulkCurrentED written with the bulk list on", value);
            }
            emu->bulk_current = value & ED_PTR_MASK;
            break;
        }
        case REG_FM_INTERVAL: {
            emu->fm_interval = value;
            break;
        }
        case REG_PERIODIC_START: {
            emu->periodic_start = value & 0x3fff;
            break;
        }
        case REG_LS_THRESHOLD: {
            emu->ls_threshold = value & 0xfff;
            break;
        }
        case REG_RH_DESC_A: {
            emu->rh_a = (emu->rh_a & ~RHA_WRITABLE) | (value & RHA_WRITABLE);
            break;
        }
        case REG_RH_DESC_B: {
            emu->rh_b = value;
            break;
        }
        case REG_RH_STATUS: {
            rh_status_write(emu, value);
            break;
        }
        default: {
            size_t n = (offset - REG_RH_PORT) / 4 + 1;
            if (offset >= REG_RH_PORT && n <= num_ports(emu)) {
                port_write(emu, n, value);
            }
            break;
        }
    }
}

static uint32_t emu_pci_read(struct glue_device *dev, uint16_t offset, size_t size) {
    struct emu_ohci *emu = EMU_OF(dev);
    if (emu->gone) {
        return ones(size);
    }
    uint32_t value = 0;
    for (size_t i = 0; i < size && offset + i < sizeof(emu->pci); i++) {
        value |= (uint32_t)emu->pci[offset + i] << (8 * i);
    }
    return value;
}

static void emu_pci_write(struct glue_device *dev, uint16_t offset, uint32_t value, size_t size) {
    struct emu_ohci *emu = EMU_OF(dev);
    for (size_t i = 0; i < size && offset + i < sizeof(emu->pci); i++) {
        emu->pci[offset + i] = (uint8_t)(value >> (8 * i));
    }
}

// The interface

void emu_ohci_init(struct emu_ohci *emu, size_t count) {
    memset(emu, 0, sizeof(struct emu_ohci));
    emu->device.read = emu_read;
    emu->device.write = emu_write;
    emu->device.pci_read = emu_pci_read;
    emu->device.pci_write = emu_pci_write;
    size_t n = count < EMU_OHCI_PORTS ? count : EMU_OHCI_PORTS;
    emu->revision = 0x10;
    emu->rh_a = (uint32_t)n | EMU_OHCI_PSM | EMU_OHCI_OCPM | EMU_OHCI_POTPGT(1);
    for (size_t i = 1; i <= n; i++) {
        emu->rh_b |= (uint32_t)1 << (16 + i);
    }
    emu->boot_control = EMU_OHCI_HCFS_RESET;
    emu->boot_fm_interval = FM_DEFAULT;
    emu->smm = EMU_OHCI_SMM_RELEASE;
    emu->smm_delay_ms = 2;
    emu->done_counter = 7;
    // A vendor ID no quirk names, and the class code of an OHCI controller.
    static const uint8_t header[] = {
        0x34, 0x12, 0x10, 0x03, 0x00, 0x00, 0x10, 0x02, 0x01, 0x10, 0x03, 0x0c
    };
    memcpy(emu->pci, header, sizeof(header));
}

// The controller as a hardware reset leaves it, or firmware after it.
static void hardware_reset(struct emu_ohci *emu, uint32_t control, bool powered) {
    software_reset(emu);
    emu->started = false;
    emu->control = control & CTL_MASK;
    emu->fm_interval = emu->boot_fm_interval;
    emu->rh_status = 0;
    emu->releasing = false;
    for (size_t i = 0; i < EMU_OHCI_PORTS; i++) {
        struct emu_ohci_port *p = &emu->ports[i];
        p->powered = powered;
        p->enabled = false;
        p->suspended = false;
        p->resetting = false;
        p->resuming = false;
        p->over_current = false;
        p->change = connected(emu, p) ? PS_CSC : 0;
    }
    if ((emu->control & EMU_OHCI_HCFS_MASK) == EMU_OHCI_HCFS_OPERATIONAL) {
        emu->frame_next = now() + NS_PER_MS;
    }
}

int emu_ohci_add(struct emu_ohci *emu, struct tendril_hc_config *config) {
    hardware_reset(emu, emu->boot_control, emu->boot_powered);
    config->type = TENDRIL_HC_OHCI;
    config->ctx = &emu->device;
    emu->irq = config->irq;
    emu->hc = NULL;
    emu->deadline = 0;
    return tendril_hc_add(config, &emu->hc);
}

void emu_ohci_remove(struct emu_ohci *emu) {
    if (emu->hc != NULL) {
        tendril_hc_remove(emu->hc);
    }
    emu->hc = NULL;
}

void emu_ohci_plug(struct emu_ohci *emu, uint8_t port, struct model_device *model) {
    struct emu_ohci_port *p = &emu->ports[port - 1];
    sync(emu, now());
    bool was = connected(emu, p);
    p->model = model;
    if (model == NULL) {
        p->enabled = false;
        p->suspended = false;
        p->resetting = false;
        p->resuming = false;
    } else {
        forget_device(emu, model);
    }
    if (was != connected(emu, p) || (model != NULL && port_power(emu, p))) {
        port_change(emu, p, PS_CSC);
    }
}

void emu_ohci_over_current(struct emu_ohci *emu, uint8_t port, bool on) {
    struct emu_ohci_port *p = &emu->ports[port - 1];
    sync(emu, now());
    if ((emu->rh_a & EMU_OHCI_NOCP) != 0) {
        return;
    }
    if ((emu->rh_a & EMU_OHCI_OCPM) != 0) {
        if (p->over_current != on) {
            port_change(emu, p, PS_OCIC);
        }
        p->over_current = on;
        if (on) {
            port_off(emu, p);
        }
        return;
    }
    bool was = (emu->rh_status & RHS_OCI) != 0;
    if (was != on) {
        emu->rh_status |= RHS_OCIC;
        raise(emu, EMU_OHCI_RHSC);
    }
    if (on) {
        emu->rh_status |= RHS_OCI;
        for (size_t i = 0; i < num_ports(emu); i++) {
            port_off(emu, &emu->ports[i]);
        }
    } else {
        emu->rh_status &= ~RHS_OCI;
    }
}

void emu_ohci_lawful(const bool *lawful) {
    lawful_flag = lawful;
}

void emu_ohci_port_error(struct emu_ohci *emu, uint8_t port) {
    struct emu_ohci_port *p = &emu->ports[port - 1];
    sync(emu, now());
    if (p->enabled) {
        p->enabled = false;
        p->suspended = false;
        port_change(emu, p, PS_PESC);
    }
}

bool emu_ohci_wake(struct emu_ohci *emu, uint8_t port) {
    struct emu_ohci_port *p = &emu->ports[port - 1];
    sync(emu, now());
    if (!p->suspended || p->resuming || p->model == NULL || !p->model->remote_wakeup) {
        return false;
    }
    start_resume(p);
    return true;
}

void emu_ohci_fail(struct emu_ohci *emu) {
    sync(emu, now());
    raise(emu, EMU_OHCI_UE);
    emu->halted = true;
}

void emu_ohci_power_loss(struct emu_ohci *emu) {
    sync(emu, now());
    hardware_reset(emu, EMU_OHCI_HCFS_RESET, false);
    for (size_t i = 0; i < num_ports(emu); i++) {
        if (emu->ports[i].model != NULL) {
            reset_device(emu, emu->ports[i].model);
        }
    }
}

void emu_ohci_inject(
    struct emu_ohci *emu,
    uint8_t address,
    uint8_t endpoint,
    uint32_t cc,
    size_t after,
    size_t count
) {
    for (size_t i = 0; i < EMU_OHCI_INJECTIONS; i++) {
        struct emu_ohci_injection *j = &emu->injections[i];
        if (j->count == 0) {
            j->address = address;
            j->endpoint = endpoint;
            j->cc = cc;
            j->after = after;
            j->count = count;
            return;
        }
    }
    fault(emu, "too many faults to give", 0);
}

bool emu_ohci_interrupting(struct emu_ohci *emu) {
    return !emu->gone && (emu->control & EMU_OHCI_IR) == 0 && (emu->enable & EMU_OHCI_MIE) != 0
        && (emu->status & emu->enable & INT_ALL) != 0;
}

void emu_ohci_advance(struct emu_ohci *emu, uint64_t ms) {
    glue_set_now(now() + ms * NS_PER_MS);
    sync(emu, now());
}

void emu_ohci_sync(struct emu_ohci *emu) {
    sync(emu, now());
}

// The run loop

// Polls, or takes an interrupt in irq mode, then moves the clock to the next
// thing due: a frame, a port, a timer of the library's, or the end.
static void step(struct emu_ohci *emu, uint64_t end) {
    sync(emu, now());
    bool poll = !emu->irq || now() >= emu->deadline;
    if (emu->irq && emu_ohci_interrupting(emu)) {
        emu->irqs++;
        if (tendril_hc_irq(emu->hc)) {
            poll = true;
        }
    }
    if (poll) {
        emu->deadline = tendril_hc_poll(emu->hc);
    }
    uint64_t t = glue_now();
    uint64_t next = end;
    if (emu->deadline < next) {
        next = emu->deadline;
    }
    uint64_t due = next_due(emu);
    if (due < next) {
        next = due;
    }
    if (next > t) {
        glue_set_now(next);
    }
}

void emu_ohci_run(struct emu_ohci *emu, uint64_t ms) {
    uint64_t end = glue_now() + ms * NS_PER_MS;
    // The caller may have asked for something only a poll starts.
    emu->deadline = 0;
    while (glue_now() < end) {
        step(emu, end);
    }
}

bool emu_ohci_run_until(struct emu_ohci *emu, bool (*done)(void *ctx), void *ctx, uint64_t ms) {
    uint64_t end = glue_now() + ms * NS_PER_MS;
    emu->deadline = 0;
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

bool emu_ohci_settle(struct emu_ohci *emu, uint64_t ms) {
    // A change of the ports raises no call of its own: it waits for a poll.
    step(emu, now() + NS_PER_MS);
    return emu_ohci_run_until(emu, hc_ready, emu->hc, ms);
}
