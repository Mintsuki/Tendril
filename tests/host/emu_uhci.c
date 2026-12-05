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

// For mmap()'s MAP_ANONYMOUS and MAP_32BIT.
#define _GNU_SOURCE

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <tendril/spec.h>
#include <tendril/tendril.h>
#include <host/emu_uhci.h>
#include <host/glue.h>
#include <host/model.h>

#define NS_PER_US ((uint64_t)1000)
#define NS_PER_MS ((uint64_t)1000000)

// I/O registers (UHCI 1.1, 2.1), in a window of 32 bytes.
#define REG_USBCMD 0x00
#define REG_USBSTS 0x02
#define REG_USBINTR 0x04
#define REG_FRNUM 0x06
#define REG_FLBASEADD 0x08
#define REG_SOFMOD 0x0c
#define REG_PORTSC 0x10
#define IO_SIZE 0x20

#define CMD_WRITABLE \
    (EMU_UHCI_CMD_RS | EMU_UHCI_CMD_GRESET | EMU_UHCI_CMD_EGSM | EMU_UHCI_CMD_FGR \
   | EMU_UHCI_CMD_SWDBG | EMU_UHCI_CMD_CF | EMU_UHCI_CMD_MAXP)
#define STS_CLEARABLE ((uint16_t)0x001f)
#define STS_EVENTS (EMU_UHCI_STS_USBINT | EMU_UHCI_STS_ERROR | EMU_UHCI_STS_RESUME)
#define INTR_WRITABLE ((uint16_t)0x000f)
#define FRNUM_MASK ((uint16_t)0x07ff)
#define SOFMOD_MASK ((uint8_t)0x7f)
#define PORT_HELD \
    (EMU_UHCI_PORT_CSC | EMU_UHCI_PORT_PE | EMU_UHCI_PORT_PEC | EMU_UHCI_PORT_RD \
   | EMU_UHCI_PORT_PR | EMU_UHCI_PORT_SUSP)
#define PORT_CHANGES (EMU_UHCI_PORT_CSC | EMU_UHCI_PORT_PEC)
// Line status, the J state of an idle port: D+ high at full speed, D- at low.
#define PORT_LINE_DP ((uint16_t)0x0010)
#define PORT_LINE_DM ((uint16_t)0x0020)

// Links of the frame list, queue heads, and TDs (UHCI 1.1, 3.1 to 3.3).
#define LINK_T ((uint32_t)0x1)
#define LINK_QH ((uint32_t)0x2)
#define LINK_VF ((uint32_t)0x4)
#define LINK_ADDRESS (~(uint32_t)0xf)
#define FRAMES 1024

// TD control and status, and token.
#define TD_BITSTUFF ((uint32_t)1 << 17)
#define TD_CRC_TIMEOUT ((uint32_t)1 << 18)
#define TD_NAK ((uint32_t)1 << 19)
#define TD_BABBLE ((uint32_t)1 << 20)
#define TD_DBE ((uint32_t)1 << 21)
#define TD_STALLED ((uint32_t)1 << 22)
#define TD_ACTIVE ((uint32_t)1 << 23)
#define TD_IOC ((uint32_t)1 << 24)
#define TD_IOS ((uint32_t)1 << 25)
#define TD_LS ((uint32_t)1 << 26)
#define TD_CERR_SHIFT 27
#define TD_CERR ((uint32_t)3 << TD_CERR_SHIFT)
#define TD_SPD ((uint32_t)1 << 29)
#define TOKEN_D ((uint32_t)1 << 19)
// Lengths are n - 1, 7FFh meaning none; 500h to 7FEh are not allowed.
#define NO_LENGTH ((uint32_t)0x7ff)
#define MAX_LENGTH ((uint32_t)0x4ff)
// What the controller writes back: the error and NAK bits, and ActLen.
#define TD_RESULT ((uint32_t)0x007e0000 | NO_LENGTH)

#define PCI_COMMAND 0x04
#define PCI_COMMAND_IO ((uint16_t)0x0001)
#define PCI_COMMAND_MASTER ((uint16_t)0x0004)
#define PCI_LEGSUP 0xc0
// LEGSUP's bits that take what is written; the trap statuses are cleared by
// writing ones, and the rest only read.
#define LEGSUP_WRITABLE ((uint16_t)0x20bf)
#define IO_BASE 0xe000

// A frame's time in bytes at full speed, 12 Mb/s for 1 ms less the start of
// frame and the guard before its end, and what a transaction's token,
// handshake, and gaps take besides its data; low speed takes eight times
// longer.
#define FRAME_BYTES 1400
#define TRANSACTION_BYTES 12
#define LOW_SPEED_FACTOR 8
// Links followed in a frame before the schedule is taken for a loop.
#define MAX_LINKS 4096
// How long a controller reset takes, how long after it the ports see their
// devices again, and the EOP that ends resume signalling.
#define HC_RESET_US 10
#define RECONNECT_US 6
#define EOP_US 2
// USB 2.0 7.1.7.5: TDRSTR, a root port reset, and UHCI 1.1, 2.1.1: a global
// reset.
#define PORT_RESET_MS 50
#define GLOBAL_RESET_MS 10

// How a transaction ended: an EMU_UHCI_FAULT_* other than ACTLEN, or this.
#define RESULT_OK 0

// What running a TD led to: on to the next in its queue, the queue held on it
// until a later frame, the queue stopped on it, no time left in the frame, or
// the controller halted.
#define RUN_NEXT 0
#define RUN_HELD 1
#define RUN_STOPPED 2
#define RUN_LATE 3
#define RUN_FATAL 4

struct transaction {
    uint8_t pid;
    uint8_t address;
    uint8_t endpoint;
    bool toggle;
    bool low_speed;
    bool iso;
    size_t length;
    uint32_t buffer;
    int result;
    size_t actual;
};

static size_t min_size(size_t a, size_t b) {
    return a < b ? a : b;
}

static struct emu_uhci *emu_of(struct glue_device *glue) {
    return (struct emu_uhci *)(void *)((char *)glue - offsetof(struct emu_uhci, glue));
}

// Firmware's own frame list, at a bus address that is its host address.
static uint32_t *firmware_list;

// Memory, by bus address, as an IOMMU lets the controller reach it: only
// within the driver's DMA memory and mappings not yet given back, or within
// firmware's frame list, which the IOMMU leaves to firmware.
static uint8_t *bus(uint32_t address, size_t size) {
    uintptr_t list = (uintptr_t)firmware_list;
    if (list != 0 && address >= list && address - list <= FRAMES * 4 - size) {
        return (uint8_t *)(uintptr_t)address;
    }
    return glue_dma_reach("emu_uhci", address, size);
}

static uint32_t read32(uint32_t address) {
    const uint8_t *p = bus(address, 4);
    return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

static void write32(uint32_t address, uint32_t value) {
    uint8_t *p = bus(address, 4);
    p[0] = (uint8_t)value;
    p[1] = (uint8_t)(value >> 8);
    p[2] = (uint8_t)(value >> 16);
    p[3] = (uint8_t)(value >> 24);
}

static uint32_t ones(size_t size) {
    return size >= 4 ? 0xffffffff : ((uint32_t)1 << (8 * size)) - 1;
}

// Devices

static struct emu_uhci_device *device_state(struct emu_uhci *emu, struct model_device *model) {
    for (size_t i = 0; i < emu->num_devices; i++) {
        if (emu->devices[i].model == model) {
            return &emu->devices[i];
        }
    }
    if (emu->num_devices == EMU_UHCI_DEVICES) {
        fprintf(stderr, "emu_uhci: too many devices\n");
        abort();
    }
    struct emu_uhci_device *dev = &emu->devices[emu->num_devices++];
    memset(dev, 0, sizeof(struct emu_uhci_device));
    dev->model = model;
    return dev;
}

// The device is reset, or plugged in: its toggles and control transfer start
// over.
static void forget(struct emu_uhci *emu, struct model_device *model) {
    for (size_t i = 0; i < emu->num_devices; i++) {
        if (emu->devices[i].model == model) {
            emu->devices[i].toggles = 0;
            emu->devices[i].setup = false;
        }
    }
}

static void reset_device(struct emu_uhci *emu, struct model_device *model) {
    model_reset(model);
    forget(emu, model);
}

static struct model_device *find_below(struct model_device *model, uint8_t address, size_t depth) {
    if (model->address == address) {
        return model;
    }
    struct model_hub *hub = model->hub;
    if (hub == NULL || depth == 6) {
        return NULL;
    }
    for (size_t port = 1; port <= hub->num_ports; port++) {
        struct model_device *child = model_hub_child(hub, port);
        if (child == NULL || model_hub_suspended(hub, port)) {
            continue;
        }
        struct model_device *found = find_below(child, address, depth + 1);
        if (found != NULL) {
            return found;
        }
    }
    return NULL;
}

// The device a token reaches: behind an enabled root port that is neither
// suspended nor resetting, through the hubs on the way.
static struct model_device *find_device(struct emu_uhci *emu, uint8_t address) {
    if ((emu->cmd & EMU_UHCI_CMD_EGSM) != 0) {
        return NULL;
    }
    uint16_t state = EMU_UHCI_PORT_PE | EMU_UHCI_PORT_SUSP | EMU_UHCI_PORT_PR;
    for (size_t i = 0; i < emu->num_ports; i++) {
        struct emu_uhci_port *p = &emu->ports[i];
        if (p->model == NULL || (p->sc & state) != EMU_UHCI_PORT_PE) {
            continue;
        }
        struct model_device *found = find_below(p->model, address, 0);
        if (found != NULL) {
            return found;
        }
    }
    return NULL;
}

static const uint8_t *active_config(const struct model_device *model) {
    for (size_t i = 0; model->configuration != 0 && i < model->num_configs; i++) {
        if (model->configs[i][5] == model->configuration) {
            return model->configs[i];
        }
    }
    return NULL;
}

// The wMaxPacketSize of endpoint `address` in the device's configuration and
// alternate settings, or 0 where none has it.
static size_t endpoint_size(const struct model_device *model, uint8_t address) {
    const uint8_t *config = active_config(model);
    if (config == NULL) {
        return 0;
    }
    size_t total = model_config_length(config);
    bool current = false;
    for (size_t off = 0; off + 2 <= total && config[off] >= 2; off += config[off]) {
        const uint8_t *d = config + off;
        if (d[1] == TENDRIL_DT_INTERFACE && d[0] >= 4) {
            current = d[2] < 32 && model->alts[d[2]] == d[3];
        } else if (current && d[1] == TENDRIL_DT_ENDPOINT && d[0] >= 7 && d[2] == address) {
            return (size_t)((d[4] | d[5] << 8) & 0x7ff);
        }
    }
    return 0;
}

// The toggles of interface `number`'s endpoints, in any alternate setting.
static uint32_t interface_toggles(const struct model_device *model, uint16_t number) {
    const uint8_t *config = active_config(model);
    uint32_t bits = 0;
    if (config == NULL) {
        return 0;
    }
    size_t total = model_config_length(config);
    bool inside = false;
    for (size_t off = 0; off + 2 <= total && config[off] >= 2; off += config[off]) {
        const uint8_t *d = config + off;
        if (d[1] == TENDRIL_DT_INTERFACE && d[0] >= 4) {
            inside = d[2] == number;
        } else if (inside && d[1] == TENDRIL_DT_ENDPOINT && d[0] >= 7) {
            bits |= model_halt_bit(d[2]);
        }
    }
    return bits;
}

// USB 2.0 9.4.5, 9.4.10, and 9.1.1.5: requests that put toggles back to DATA0.
static void after_request(struct emu_uhci_device *dev) {
    const struct model_setup *r = &dev->request;
    uint32_t ep0 = model_halt_bit(0x00) | model_halt_bit(0x80);
    if ((r->request_type & TENDRIL_TYPE_MASK) != TENDRIL_TYPE_STANDARD) {
        return;
    }
    switch (r->request) {
        case TENDRIL_REQ_SET_CONFIGURATION: {
            dev->toggles &= ep0;
            break;
        }
        case TENDRIL_REQ_SET_INTERFACE: {
            dev->toggles &= ~interface_toggles(dev->model, r->index) | ep0;
            break;
        }
        case TENDRIL_REQ_CLEAR_FEATURE: {
            if ((r->request_type & TENDRIL_RECIP_MASK) == TENDRIL_RECIP_ENDPOINT
             && r->value == TENDRIL_FEATURE_ENDPOINT_HALT) {
                dev->toggles &= ~model_halt_bit((uint8_t)r->index);
            }
            break;
        }
        default: {
            break;
        }
    }
}

// A packet whose toggle is not the one the endpoint is at is counted: the
// driver lost track of it.
static void take_toggle(
    struct emu_uhci *emu,
    struct emu_uhci_device *dev,
    uint8_t address,
    bool toggle
) {
    uint32_t bit = model_halt_bit(address);
    if (((dev->toggles & bit) != 0) != toggle) {
        emu->toggle_errors++;
    }
    dev->toggles ^= bit;
}

// Control transfers on endpoint 0

static void control_setup(
    struct emu_uhci *emu,
    struct emu_uhci_device *dev,
    struct transaction *t
) {
    if (t->endpoint != 0 || t->length != 8 || t->buffer == 0) {
        emu->protocol_errors++;
        t->result = EMU_UHCI_FAULT_TIMEOUT;
        return;
    }
    if (t->toggle) {
        emu->toggle_errors++;
    }
    const uint8_t *p = bus(t->buffer, 8);
    dev->request.request_type = p[0];
    dev->request.request = p[1];
    dev->request.value = (uint16_t)(p[2] | p[3] << 8);
    dev->request.index = (uint16_t)(p[4] | p[5] << 8);
    dev->request.length = (uint16_t)(p[6] | p[7] << 8);
    dev->setup = true;
    dev->answered = false;
    dev->length = 0;
    dev->offset = 0;
    dev->toggles |= model_halt_bit(0x00) | model_halt_bit(0x80);
    emu->setups++;
    t->actual = 8;
    t->result = RESULT_OK;
}

// A request with an IN data stage.
static bool reading(const struct emu_uhci_device *dev) {
    return (dev->request.request_type & TENDRIL_DIR_IN) != 0 && dev->request.length != 0;
}

// Asks the model for its answer, once; false while it has none.
static bool answer(struct emu_uhci_device *dev) {
    if (dev->answered) {
        return true;
    }
    size_t room = reading(dev) ? min_size(dev->request.length, EMU_UHCI_DATA) : dev->length;
    size_t actual = 0;
    int st = model_control(dev->model, &dev->request, dev->data, room, &actual);
    if (st == MODEL_PENDING) {
        return false;
    }
    dev->answered = true;
    dev->answer = st;
    if (reading(dev)) {
        dev->length = min_size(actual, room);
    }
    if (st == TENDRIL_OK) {
        after_request(dev);
    }
    return true;
}

// Whether the model turned the request down: a STALL, or no answer at all for
// any other error.
static bool refused(struct emu_uhci_device *dev, struct transaction *t) {
    if (dev->answer == TENDRIL_OK) {
        return false;
    }
    if (dev->answer == TENDRIL_ERR_STALL) {
        dev->setup = false;
        t->result = EMU_UHCI_FAULT_STALL;
    } else {
        t->result = EMU_UHCI_FAULT_TIMEOUT;
    }
    return true;
}

static void control_in(
    struct emu_uhci *emu,
    struct emu_uhci_device *dev,
    struct transaction *t
) {
    if (!dev->setup) {
        t->result = EMU_UHCI_FAULT_STALL;
        return;
    }
    if (!answer(dev)) {
        t->result = EMU_UHCI_FAULT_NAK;
        return;
    }
    if (refused(dev, t)) {
        return;
    }
    size_t n = 0;
    if (reading(dev)) {
        size_t packet = dev->model->device[7] != 0 ? dev->model->device[7] : 8;
        n = min_size(dev->length - dev->offset, packet);
        if (n > t->length) {
            t->result = EMU_UHCI_FAULT_BABBLE;
            return;
        }
    } else {
        // The status stage.
        dev->setup = false;
    }
    take_toggle(emu, dev, 0x80, t->toggle);
    if (n != 0) {
        memcpy(bus(t->buffer, n), dev->data + dev->offset, n);
        dev->offset += n;
    }
    t->actual = n;
    t->result = RESULT_OK;
}

static void control_out(
    struct emu_uhci *emu,
    struct emu_uhci_device *dev,
    struct transaction *t
) {
    if (!dev->setup) {
        t->result = EMU_UHCI_FAULT_STALL;
        return;
    }
    if (reading(dev)) {
        // The status stage, a packet of no data.
        if (t->length != 0) {
            emu->protocol_errors++;
        }
        take_toggle(emu, dev, 0x00, t->toggle);
        dev->setup = false;
        t->actual = t->length;
        t->result = RESULT_OK;
        return;
    }
    size_t room = min_size(dev->request.length, EMU_UHCI_DATA) - dev->length;
    if (dev->request.length == 0 || dev->answered || t->length > room) {
        emu->protocol_errors++;
        dev->setup = false;
        t->result = EMU_UHCI_FAULT_STALL;
        return;
    }
    take_toggle(emu, dev, 0x00, t->toggle);
    if (t->length != 0) {
        memcpy(dev->data + dev->length, bus(t->buffer, t->length), t->length);
    }
    dev->length += t->length;
    t->actual = t->length;
    t->result = RESULT_OK;
}

// Other endpoints: the device sends what it has up to its wMaxPacketSize,
// which overruns a TD asking for less, and an isochronous endpoint neither
// NAKs nor stalls, nor toggles.
static void endpoint_data(
    struct emu_uhci *emu,
    struct emu_uhci_device *dev,
    struct transaction *t
) {
    bool in = t->pid == EMU_UHCI_PID_IN;
    uint8_t address = (uint8_t)(t->endpoint | (in ? 0x80 : 0x00));
    uint8_t data[MAX_LENGTH + 1];
    size_t packet = endpoint_size(dev->model, address);
    size_t actual = 0;
    int st;

    if (packet == 0 || packet > sizeof(data)) {
        packet = t->length;
    }
    if (in) {
        st = model_transfer(dev->model, address, 0, data, packet, &actual);
    } else {
        if (t->length > packet) {
            emu->protocol_errors++;
        }
        if (t->length != 0) {
            memcpy(data, bus(t->buffer, t->length), t->length);
        }
        st = model_transfer(dev->model, address, 0, data, t->length, &actual);
    }
    if (st == MODEL_PENDING && t->iso) {
        st = TENDRIL_OK;
        actual = 0;
    }
    if (st == MODEL_PENDING) {
        t->result = EMU_UHCI_FAULT_NAK;
        return;
    }
    if (st == TENDRIL_ERR_STALL && !t->iso) {
        t->result = EMU_UHCI_FAULT_STALL;
        return;
    }
    if (st != TENDRIL_OK) {
        t->result = EMU_UHCI_FAULT_TIMEOUT;
        return;
    }
    if (in && actual > t->length) {
        t->result = EMU_UHCI_FAULT_BABBLE;
        return;
    }
    if (!t->iso) {
        take_toggle(emu, dev, address, t->toggle);
    }
    if (in && actual != 0) {
        memcpy(bus(t->buffer, actual), data, actual);
    }
    t->actual = in ? actual : t->length;
    t->result = RESULT_OK;
}

static void transact(struct emu_uhci *emu, struct transaction *t) {
    struct model_device *model = find_device(emu, t->address);
    // No device answers a token at another speed than its own.
    if (model == NULL || (model->speed == TENDRIL_SPEED_LOW) != t->low_speed) {
        t->result = EMU_UHCI_FAULT_TIMEOUT;
        return;
    }
    struct emu_uhci_device *dev = device_state(emu, model);
    if (t->length != 0 && t->buffer == 0 && t->pid != EMU_UHCI_PID_IN) {
        emu->protocol_errors++;
        t->result = EMU_UHCI_FAULT_BUFFER;
        return;
    }
    if (t->pid == EMU_UHCI_PID_SETUP) {
        control_setup(emu, dev, t);
    } else if (t->endpoint != 0) {
        endpoint_data(emu, dev, t);
    } else if (t->iso) {
        emu->protocol_errors++;
        t->result = EMU_UHCI_FAULT_TIMEOUT;
    } else if (t->pid == EMU_UHCI_PID_IN) {
        control_in(emu, dev, t);
    } else {
        control_out(emu, dev, t);
    }
}

// The fault a transaction meets, used up as it goes: false for none.
static bool meet_fault(
    struct emu_uhci *emu,
    const struct transaction *t,
    struct emu_uhci_fault *met
) {
    for (size_t i = 0; i < emu->num_faults; i++) {
        struct emu_uhci_fault *f = &emu->faults[i];
        if ((f->address != EMU_UHCI_ANY && f->address != t->address)
         || (f->endpoint != EMU_UHCI_ANY && f->endpoint != t->endpoint)
         || (f->pid != 0 && f->pid != t->pid)) {
            continue;
        }
        if (f->skip != 0) {
            f->skip--;
            continue;
        }
        *met = *f;
        if (f->count != 0 && --f->count == 0) {
            emu->num_faults--;
            memmove(f, f + 1, (emu->num_faults - i) * sizeof(struct emu_uhci_fault));
        }
        return true;
    }
    return false;
}

// The schedule

static bool raising(const struct emu_uhci *emu) {
    uint16_t s = emu->sts;
    if ((s & (EMU_UHCI_STS_HSE | EMU_UHCI_STS_HCPE)) != 0) {
        return true;
    }
    bool ioc = emu->cause_ioc && (emu->intr & EMU_UHCI_INTR_IOC) != 0;
    bool short_packet = emu->cause_short && (emu->intr & EMU_UHCI_INTR_SHORT) != 0;
    if ((s & EMU_UHCI_STS_USBINT) != 0 && (ioc || short_packet)) {
        return true;
    }
    if ((s & EMU_UHCI_STS_ERROR) != 0 && (emu->intr & EMU_UHCI_INTR_TIMEOUT_CRC) != 0) {
        return true;
    }
    return (s & EMU_UHCI_STS_RESUME) != 0 && (emu->intr & EMU_UHCI_INTR_RESUME) != 0;
}

static void clear_events(struct emu_uhci *emu, uint16_t events) {
    emu->sts &= (uint16_t)~events;
    if ((events & EMU_UHCI_STS_USBINT) != 0) {
        emu->cause_ioc = false;
        emu->cause_short = false;
    }
}

// The status the frame raised shows at its end. Firmware that kept USBSMIEN
// takes the interrupt as an SMI, and clears what raised it.
static void end_frame(struct emu_uhci *emu) {
    emu->in_frame = false;
    emu->sts |= emu->frame_sts;
    if ((emu->frame_sts & EMU_UHCI_STS_USBINT) != 0) {
        emu->cause_ioc |= emu->frame_ioc;
        emu->cause_short |= emu->frame_short;
    }
    emu->frame_sts = 0;
    emu->frame_ioc = false;
    emu->frame_short = false;
    if (emu->pci && (emu->legsup & EMU_UHCI_LEGSUP_SMI) != 0 && raising(emu)) {
        emu->smis++;
        clear_events(emu, STS_EVENTS);
    }
}

static void halt_now(struct emu_uhci *emu) {
    if (emu->in_frame) {
        end_frame(emu);
    }
    emu->running = false;
    emu->sts |= EMU_UHCI_STS_HALTED;
}

static void process_error(struct emu_uhci *emu) {
    emu->sts |= EMU_UHCI_STS_HCPE;
    emu->cmd &= (uint16_t)~EMU_UHCI_CMD_RS;
    halt_now(emu);
}

static uint32_t error_bit(int result) {
    switch (result) {
        case EMU_UHCI_FAULT_BITSTUFF: {
            return TD_BITSTUFF;
        }
        case EMU_UHCI_FAULT_BUFFER: {
            return TD_DBE;
        }
        default: {
            return TD_CRC_TIMEOUT;
        }
    }
}

// Writes the TD's status back as UHCI 1.1, 3.2.2 has it: counted errors retire
// it once its error counter runs down from one, a STALL or babble at once, and
// an isochronous TD whatever happened.
static int complete_td(
    struct emu_uhci *emu,
    uint32_t td,
    uint32_t status,
    struct transaction *t,
    bool queued
) {
    uint32_t errors = (status & TD_CERR) >> TD_CERR_SHIFT;
    bool done = t->iso;
    bool failed = false;

    if (t->iso && t->result == EMU_UHCI_FAULT_NAK) {
        t->result = EMU_UHCI_FAULT_TIMEOUT;
    }
    status &= ~TD_RESULT;
    switch (t->result) {
        case RESULT_OK: {
            done = true;
            break;
        }
        case EMU_UHCI_FAULT_NAK: {
            status |= TD_NAK;
            emu->naks++;
            break;
        }
        case EMU_UHCI_FAULT_STALL: {
            status |= TD_STALLED;
            done = true;
            failed = true;
            break;
        }
        case EMU_UHCI_FAULT_BABBLE: {
            status |= TD_BABBLE | TD_STALLED;
            done = true;
            failed = true;
            break;
        }
        default: {
            status |= error_bit(t->result);
            if (t->iso) {
                failed = true;
            } else if (errors != 0 && --errors == 0) {
                status |= TD_STALLED;
                done = true;
                failed = true;
            }
            status = (status & ~TD_CERR) | errors << TD_CERR_SHIFT;
            break;
        }
    }
    if (t->result == RESULT_OK && t->actual != 0) {
        status |= (uint32_t)(t->actual - 1);
    } else {
        status |= NO_LENGTH;
    }
    if (done) {
        status &= ~TD_ACTIVE;
    }
    if (done && (status & TD_IOC) != 0) {
        emu->frame_sts |= EMU_UHCI_STS_USBINT;
        emu->frame_ioc = true;
    }
    if (failed) {
        emu->frame_sts |= EMU_UHCI_STS_ERROR;
    }
    write32(td + 4, status);
    if (!done) {
        return RUN_HELD;
    }
    if (failed) {
        return RUN_STOPPED;
    }
    // Short packet detection stops the queue on the TD, and raises USBINT.
    if (queued && !t->iso && t->pid == EMU_UHCI_PID_IN && (status & TD_SPD) != 0
     && t->actual < t->length) {
        emu->frame_sts |= EMU_UHCI_STS_USBINT;
        emu->frame_short = true;
        return RUN_STOPPED;
    }
    return RUN_NEXT;
}

static int run_td(struct emu_uhci *emu, uint32_t td, bool queued, size_t *budget) {
    uint32_t status = read32(td + 4);
    uint32_t token = read32(td + 8);
    uint32_t length = token >> 21;
    struct transaction t = { 0 };

    t.pid = (uint8_t)token;
    t.address = (uint8_t)((token >> 8) & 0x7f);
    t.endpoint = (uint8_t)((token >> 15) & 0xf);
    t.toggle = (token & TOKEN_D) != 0;
    t.low_speed = (status & TD_LS) != 0;
    t.iso = (status & TD_IOS) != 0;
    t.buffer = read32(td + 12);
    bool known = t.pid == EMU_UHCI_PID_IN || t.pid == EMU_UHCI_PID_OUT
              || t.pid == EMU_UHCI_PID_SETUP;
    // A consistency check failure (UHCI 1.1, 2.1.2).
    if (!known || (length > MAX_LENGTH && length != NO_LENGTH)) {
        process_error(emu);
        return RUN_FATAL;
    }
    t.length = (length + 1) & NO_LENGTH;
    size_t cost = (t.length + TRANSACTION_BYTES) * (t.low_speed ? LOW_SPEED_FACTOR : 1);
    if (cost > *budget) {
        return RUN_LATE;
    }
    *budget -= cost;
    if (t.pid == EMU_UHCI_PID_IN) {
        emu->in_tokens[t.endpoint]++;
    } else if (t.pid == EMU_UHCI_PID_OUT) {
        emu->out_tokens[t.endpoint]++;
    }

    struct emu_uhci_fault fault;
    int kind = meet_fault(emu, &t, &fault) ? fault.kind : RESULT_OK;
    switch (kind) {
        case EMU_UHCI_FAULT_SKIP: {
            return RUN_HELD;
        }
        case EMU_UHCI_FAULT_SPURIOUS: {
            write32(td + 4, (status & ~(TD_RESULT | TD_ACTIVE)) | (fault.value & NO_LENGTH));
            if ((status & TD_IOC) != 0) {
                emu->frame_sts |= EMU_UHCI_STS_USBINT;
                emu->frame_ioc = true;
            }
            return RUN_NEXT;
        }
        case RESULT_OK:
        case EMU_UHCI_FAULT_ACTLEN:
        case EMU_UHCI_FAULT_STATUS:
        case EMU_UHCI_FAULT_STAY: {
            transact(emu, &t);
            break;
        }
        default: {
            t.result = kind;
            break;
        }
    }
    int run = complete_td(emu, td, status, &t, queued);
    switch (kind) {
        case EMU_UHCI_FAULT_ACTLEN: {
            write32(td + 4, (read32(td + 4) & ~NO_LENGTH) | (fault.value & NO_LENGTH));
            break;
        }
        case EMU_UHCI_FAULT_STATUS: {
            write32(td + 4, read32(td + 4) ^ (uint32_t)fault.value << 16);
            break;
        }
        case EMU_UHCI_FAULT_STAY: {
            // The element pointer stays where the queue would have gone on.
            if (run == RUN_NEXT) {
                run = RUN_HELD;
            }
            break;
        }
        default: {
            break;
        }
    }
    return run;
}

// A queue runs its TDs in turn while each completes and links on with Vf set,
// and leaves its element pointer at the first that did not complete; an
// inactive TD there stops it.
static int run_qh(struct emu_uhci *emu, uint32_t qh, size_t *budget) {
    uint32_t element = read32(qh + 4);
    for (size_t n = 0; n < MAX_LINKS; n++) {
        if ((element & LINK_T) != 0) {
            return RUN_NEXT;
        }
        if ((element & LINK_QH) != 0) {
            // Queue heads nested in queue heads are not emulated.
            emu->protocol_errors++;
            return RUN_NEXT;
        }
        uint32_t td = element & LINK_ADDRESS;
        if ((read32(td + 4) & TD_ACTIVE) == 0) {
            return RUN_NEXT;
        }
        int run = run_td(emu, td, true, budget);
        if (run == RUN_LATE || run == RUN_FATAL) {
            return run;
        }
        if (run != RUN_NEXT) {
            return RUN_NEXT;
        }
        uint32_t link = read32(td);
        element = link & ~LINK_VF;
        write32(qh + 4, element);
        if ((link & LINK_VF) == 0) {
            return RUN_NEXT;
        }
    }
    emu->protocol_errors++;
    return RUN_NEXT;
}

static void run_frame(struct emu_uhci *emu) {
    emu->frames++;
    if (emu->flbase == 0 || (emu->pci && (emu->pci_command & PCI_COMMAND_MASTER) == 0)) {
        // Nowhere to fetch the frame list from.
        emu->protocol_errors++;
        return;
    }
    size_t budget = FRAME_BYTES;
    uint32_t link = read32(emu->flbase + 4 * (uint32_t)(emu->frnum % FRAMES));
    for (size_t n = 0; (link & LINK_T) == 0; n++) {
        if (n == MAX_LINKS) {
            emu->protocol_errors++;
            return;
        }
        uint32_t address = link & LINK_ADDRESS;
        int run = RUN_NEXT;
        if ((link & LINK_QH) != 0) {
            run = run_qh(emu, address, &budget);
        } else if ((read32(address + 4) & TD_ACTIVE) != 0) {
            run = run_td(emu, address, false, &budget);
        }
        if (run == RUN_LATE || run == RUN_FATAL) {
            return;
        }
        link = read32(address);
    }
}

// Time

void emu_uhci_sync(struct emu_uhci *emu) {
    uint64_t now = glue_time();
    if (emu->resetting && now >= emu->reset_end) {
        emu->resetting = false;
    }
    for (size_t i = 0; i < emu->num_ports; i++) {
        struct emu_uhci_port *p = &emu->ports[i];
        if (p->rd_ending && now >= p->rd_end) {
            p->rd_ending = false;
            p->sc &= (uint16_t)~EMU_UHCI_PORT_RD;
        }
        // The device seen again after a controller reset is a connect.
        if (p->reconnecting && now >= p->reconnect) {
            p->reconnecting = false;
            if (p->model != NULL) {
                p->sc |= EMU_UHCI_PORT_CSC;
            }
        }
    }
    while (emu->running && !emu->frozen && now >= emu->frame_start) {
        if (emu->in_frame) {
            end_frame(emu);
        }
        if (!emu->fresh) {
            emu->frnum = (uint16_t)((emu->frnum + 1) & FRNUM_MASK);
        }
        emu->fresh = false;
        emu->in_frame = true;
        emu->frame_start += NS_PER_MS;
        run_frame(emu);
    }
}

static void start_running(struct emu_uhci *emu) {
    if (emu->never_run || emu->running) {
        return;
    }
    emu->running = true;
    emu->frame_start = glue_time();
    emu->sts &= (uint16_t)~EMU_UHCI_STS_HALTED;
}

static void note_reset(struct emu_uhci *emu) {
    if (!emu->reset_seen) {
        emu->reset_seen = true;
        emu->legsup_at_reset = emu->legsup;
    }
}

static void reset_registers(struct emu_uhci *emu) {
    emu->frozen = false;
    emu->running = false;
    emu->in_frame = false;
    emu->frame_sts = 0;
    emu->frame_ioc = false;
    emu->frame_short = false;
    emu->cause_ioc = false;
    emu->cause_short = false;
    emu->sts = EMU_UHCI_STS_HALTED;
    emu->intr = 0;
    emu->frnum = 0;
    emu->fresh = true;
    emu->flbase = 0;
    emu->sofmod = EMU_UHCI_SOFMOD_DEFAULT;
}

// UHCI 1.1, 2.1.1: a global reset takes the whole controller and its ports
// back to their defaults, and resets the devices once it ends.
static void global_reset_begin(struct emu_uhci *emu) {
    note_reset(emu);
    emu->global_resets++;
    reset_registers(emu);
    emu->greset_start = glue_time();
    for (size_t i = 0; i < emu->num_ports; i++) {
        emu->ports[i].sc = 0;
        emu->ports[i].rd_ending = false;
    }
}

static void global_reset_end(struct emu_uhci *emu) {
    if (glue_time() - emu->greset_start < GLOBAL_RESET_MS * NS_PER_MS) {
        emu->protocol_errors++;
    }
    for (size_t i = 0; i < emu->num_ports; i++) {
        struct emu_uhci_port *p = &emu->ports[i];
        if (p->model != NULL) {
            reset_device(emu, p->model);
            p->sc |= EMU_UHCI_PORT_CSC;
        }
    }
}

// UHCI 1.1, 2.1.1: HCRESET resets the controller's state, and disconnects each
// port's device for a moment, which disables the port and sets its change
// bits.
static void hc_reset(struct emu_uhci *emu) {
    note_reset(emu);
    emu->hc_resets++;
    reset_registers(emu);
    emu->cmd = 0;
    emu->resetting = true;
    emu->reset_end = UINT64_MAX;
    uint64_t reconnect = UINT64_MAX;
    if (!emu->never_reset) {
        emu->reset_end = glue_time() + HC_RESET_US * NS_PER_US;
        reconnect = emu->reset_end + RECONNECT_US * NS_PER_US;
    }
    for (size_t i = 0; i < emu->num_ports; i++) {
        struct emu_uhci_port *p = &emu->ports[i];
        if (p->model != NULL) {
            p->sc &= (uint16_t)~EMU_UHCI_PORT_PE;
            p->sc |= PORT_CHANGES;
            p->reconnecting = true;
            p->reconnect = reconnect;
        }
    }
}

static void write_cmd(struct emu_uhci *emu, uint16_t value) {
    if ((value & EMU_UHCI_CMD_HCRESET) != 0) {
        hc_reset(emu);
        return;
    }
    uint16_t old = emu->cmd;
    emu->cmd = value & CMD_WRITABLE;
    if ((value & EMU_UHCI_CMD_GRESET) != 0) {
        if ((old & EMU_UHCI_CMD_GRESET) == 0) {
            global_reset_begin(emu);
        }
        return;
    }
    if ((old & EMU_UHCI_CMD_GRESET) != 0) {
        global_reset_end(emu);
    }
    bool run = (emu->cmd & EMU_UHCI_CMD_RS) != 0;
    if (emu->frozen) {
        return;
    }
    if (run && !emu->running) {
        start_running(emu);
    } else if (!run && emu->running && !emu->never_halt) {
        halt_now(emu);
    }
}

// Ports

static bool port_connected(const struct emu_uhci_port *p) {
    return p->model != NULL && glue_time() >= p->reconnect;
}

static uint16_t port_read(struct emu_uhci *emu, size_t i) {
    struct emu_uhci_port *p = &emu->ports[i];
    p->reads++;
    uint16_t v = (uint16_t)(EMU_UHCI_PORT_ALWAYS_ONE | (p->sc & PORT_HELD));
    if (port_connected(p)) {
        v |= EMU_UHCI_PORT_CCS;
        if (p->model->speed == TENDRIL_SPEED_LOW) {
            v |= EMU_UHCI_PORT_LSDA | PORT_LINE_DM;
        } else {
            v |= PORT_LINE_DP;
        }
    }
    return (uint16_t)((v | p->read_set) & ~p->read_clear);
}

static void end_port_reset(struct emu_uhci *emu, struct emu_uhci_port *p) {
    p->sc &= (uint16_t)~EMU_UHCI_PORT_PR;
    if (glue_time() - p->reset_start < PORT_RESET_MS * NS_PER_MS) {
        p->short_resets++;
    }
    if (p->model != NULL) {
        reset_device(emu, p->model);
        if (p->reset_changes) {
            p->sc |= PORT_CHANGES;
        }
    }
}

// UHCI 1.1, 2.1.7: the change bits clear when written with ones, PE takes only
// with a device there and out of reset, and clearing Resume Detect sends the
// EOP, which it reads as one until it is out.
static void port_write(struct emu_uhci *emu, size_t i, uint16_t value) {
    struct emu_uhci_port *p = &emu->ports[i];
    p->sc &= (uint16_t)~(value & PORT_CHANGES);
    if ((value & EMU_UHCI_PORT_PR) != 0) {
        if ((p->sc & EMU_UHCI_PORT_PR) == 0) {
            p->sc |= EMU_UHCI_PORT_PR;
            p->sc &= (uint16_t)~(EMU_UHCI_PORT_PE | EMU_UHCI_PORT_SUSP | EMU_UHCI_PORT_RD);
            p->rd_ending = false;
            p->reset_start = glue_time();
            p->resets++;
        }
        return;
    }
    if ((p->sc & EMU_UHCI_PORT_PR) != 0) {
        if (p->pr_stuck) {
            return;
        }
        end_port_reset(emu, p);
    }
    if ((value & EMU_UHCI_PORT_PE) == 0) {
        p->sc &= (uint16_t)~(EMU_UHCI_PORT_PE | EMU_UHCI_PORT_SUSP);
    } else if ((p->sc & EMU_UHCI_PORT_PE) == 0 && port_connected(p)) {
        if (p->enable_ignores != 0) {
            p->enable_ignores--;
        } else {
            p->sc |= EMU_UHCI_PORT_PE;
            p->enables++;
        }
    }
    if ((value & EMU_UHCI_PORT_SUSP) == 0) {
        p->sc &= (uint16_t)~EMU_UHCI_PORT_SUSP;
    } else if ((p->sc & EMU_UHCI_PORT_PE) != 0) {
        p->sc |= EMU_UHCI_PORT_SUSP;
    }
    if ((value & EMU_UHCI_PORT_RD) != 0) {
        if ((p->sc & EMU_UHCI_PORT_SUSP) != 0) {
            p->sc |= EMU_UHCI_PORT_RD;
        }
    } else if ((p->sc & EMU_UHCI_PORT_RD) != 0 && !p->rd_ending && !emu->rd_stuck) {
        p->rd_ending = true;
        p->rd_end = glue_time() + EOP_US * NS_PER_US;
    }
}

// The glue's handlers

static bool decoding(const struct emu_uhci *emu) {
    return !emu->gone && (!emu->pci || (emu->pci_command & PCI_COMMAND_IO) != 0);
}

static uint32_t io_read(struct glue_device *glue, uint32_t offset, size_t size) {
    struct emu_uhci *emu = emu_of(glue);
    if (!decoding(emu)) {
        return ones(size);
    }
    if (offset + size > IO_SIZE) {
        emu->bad_accesses++;
        return ones(size);
    }
    emu_uhci_sync(emu);
    size_t want = 2;
    uint32_t value = 0;
    switch (offset) {
        case REG_USBCMD: {
            value = emu->cmd;
            if (emu->resetting) {
                value |= EMU_UHCI_CMD_HCRESET;
            }
            break;
        }
        case REG_USBSTS: {
            value = emu->sts;
            break;
        }
        case REG_USBINTR: {
            value = emu->intr;
            break;
        }
        case REG_FRNUM: {
            value = emu->frnum;
            break;
        }
        case REG_FLBASEADD: {
            want = 4;
            value = emu->flbase;
            break;
        }
        case REG_SOFMOD: {
            want = 1;
            value = emu->sofmod;
            break;
        }
        default: {
            if (offset < REG_PORTSC || (offset & 1) != 0) {
                emu->bad_accesses++;
                break;
            }
            size_t i = (offset - REG_PORTSC) / 2;
            value = i < emu->num_ports ? port_read(emu, i) : emu->past_ports;
            break;
        }
    }
    if (size != want) {
        emu->bad_accesses++;
    }
    return value & ones(size);
}

static void io_write(struct glue_device *glue, uint32_t offset, uint32_t value, size_t size) {
    struct emu_uhci *emu = emu_of(glue);
    if (!decoding(emu)) {
        return;
    }
    if (offset + size > IO_SIZE) {
        emu->bad_accesses++;
        return;
    }
    emu_uhci_sync(emu);
    size_t want = 2;
    switch (offset) {
        case REG_USBCMD: {
            write_cmd(emu, (uint16_t)value);
            break;
        }
        case REG_USBSTS: {
            clear_events(emu, (uint16_t)(value & STS_CLEARABLE));
            break;
        }
        case REG_USBINTR: {
            emu->intr = (uint16_t)(value & INTR_WRITABLE);
            break;
        }
        case REG_FRNUM: {
            // Written only while the controller is stopped.
            if (emu->running) {
                emu->protocol_errors++;
            }
            emu->frnum = (uint16_t)(value & FRNUM_MASK);
            emu->fresh = true;
            break;
        }
        case REG_FLBASEADD: {
            want = 4;
            if ((value & 0xfff) != 0) {
                emu->protocol_errors++;
            }
            emu->flbase = value & ~(uint32_t)0xfff;
            break;
        }
        case REG_SOFMOD: {
            want = 1;
            emu->sofmod = (uint8_t)(value & SOFMOD_MASK);
            break;
        }
        default: {
            size_t i = (offset - REG_PORTSC) / 2;
            if (offset < REG_PORTSC || (offset & 1) != 0) {
                emu->bad_accesses++;
            } else if (i < emu->num_ports) {
                port_write(emu, i, (uint16_t)value);
            } else if ((emu->past_ports & EMU_UHCI_PORT_ALWAYS_ONE) == 0) {
                // Past the ports, where the driver cannot have counted one.
                emu->bad_accesses++;
            }
            break;
        }
    }
    if (size != want) {
        emu->bad_accesses++;
    }
}

static uint8_t pci_byte(const struct emu_uhci *emu, uint16_t offset) {
    switch (offset) {
        case 0x00: {
            return (uint8_t)emu->vendor;
        }
        case 0x01: {
            return (uint8_t)(emu->vendor >> 8);
        }
        case 0x02: {
            return (uint8_t)emu->device;
        }
        case 0x03: {
            return (uint8_t)(emu->device >> 8);
        }
        case PCI_COMMAND: {
            return (uint8_t)emu->pci_command;
        }
        case PCI_COMMAND + 1: {
            return (uint8_t)(emu->pci_command >> 8);
        }
        // Status: medium DEVSEL timing.
        case 0x07: {
            return 0x02;
        }
        case 0x08: {
            return emu->revision;
        }
        // Class code 0C0300h: a serial bus controller, USB, UHCI.
        case 0x0a: {
            return 0x03;
        }
        case 0x0b: {
            return 0x0c;
        }
        // BAR 4, in I/O space.
        case 0x20: {
            return (uint8_t)(IO_BASE | 0x01);
        }
        case 0x21: {
            return (uint8_t)(IO_BASE >> 8);
        }
        // INTD
        case 0x3d: {
            return 0x04;
        }
        // SBRN: USB 1.0.
        case 0x60: {
            return 0x10;
        }
        case PCI_LEGSUP: {
            return (uint8_t)emu->legsup;
        }
        case PCI_LEGSUP + 1: {
            return (uint8_t)(emu->legsup >> 8);
        }
        default: {
            return 0;
        }
    }
}

static void legsup_write(struct emu_uhci *emu, uint16_t value, uint16_t lanes) {
    uint16_t clear = value & lanes & EMU_UHCI_LEGSUP_TRAPS;
    uint16_t kept = emu->legsup & (uint16_t)~(lanes & LEGSUP_WRITABLE);
    emu->legsup = (uint16_t)((kept | (value & lanes & LEGSUP_WRITABLE)) & ~clear);
}

static void pci_write_byte(struct emu_uhci *emu, uint16_t offset, uint8_t value) {
    switch (offset) {
        case PCI_COMMAND: {
            emu->pci_command = (uint16_t)((emu->pci_command & 0xff00) | value);
            break;
        }
        case PCI_COMMAND + 1: {
            emu->pci_command = (uint16_t)((emu->pci_command & 0x00ff) | (value & 0x07) << 8);
            break;
        }
        case PCI_LEGSUP: {
            legsup_write(emu, value, 0x00ff);
            break;
        }
        case PCI_LEGSUP + 1: {
            legsup_write(emu, (uint16_t)(value << 8), 0xff00);
            break;
        }
        default: {
            emu->bad_accesses++;
            break;
        }
    }
}

static uint32_t pci_read(struct glue_device *glue, uint16_t offset, size_t size) {
    struct emu_uhci *emu = emu_of(glue);
    emu->pci_accesses++;
    if (emu->gone) {
        return ones(size);
    }
    uint32_t value = 0;
    for (size_t i = 0; i < size; i++) {
        value |= (uint32_t)pci_byte(emu, (uint16_t)(offset + i)) << (8 * i);
    }
    return value;
}

static void pci_write(struct glue_device *glue, uint16_t offset, uint32_t value, size_t size) {
    struct emu_uhci *emu = emu_of(glue);
    emu->pci_accesses++;
    if (emu->gone) {
        return;
    }
    emu_uhci_sync(emu);
    for (size_t i = 0; i < size; i++) {
        pci_write_byte(emu, (uint16_t)(offset + i), (uint8_t)(value >> (8 * i)));
    }
}

// The controller

void emu_uhci_init(struct emu_uhci *emu, size_t num_ports) {
    memset(emu, 0, sizeof(struct emu_uhci));
    emu->glue.read = io_read;
    emu->glue.write = io_write;
    emu->glue.pci_read = pci_read;
    emu->glue.pci_write = pci_write;
    emu->num_ports = min_size(num_ports, EMU_UHCI_PORTS);
    // An Intel 82371AB PIIX4's.
    emu->vendor = 0x8086;
    emu->device = 0x7112;
    emu->revision = 0x01;
    emu->legsup = EMU_UHCI_LEGSUP_PIRQ;
    emu->sts = EMU_UHCI_STS_HALTED;
    emu->sofmod = EMU_UHCI_SOFMOD_DEFAULT;
    emu->fresh = true;
    emu->deadline = UINT64_MAX;
}

// Firmware's frame list, which leads nowhere, below 4 GiB as the controller
// needs it.
static uint32_t firmware_schedule(void) {
    if (firmware_list == NULL) {
        void *p = mmap(
            NULL, 4096, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_32BIT, -1, 0
        );
        if (p == MAP_FAILED) {
            fprintf(stderr, "emu_uhci: no memory below 4 GiB\n");
            abort();
        }
        firmware_list = p;
        for (size_t f = 0; f < FRAMES; f++) {
            firmware_list[f] = LINK_T;
        }
    }
    return (uint32_t)(uintptr_t)firmware_list;
}

int emu_uhci_add(struct emu_uhci *emu) {
    if (emu->bios_running) {
        emu->flbase = firmware_schedule();
        emu->cmd = EMU_UHCI_CMD_RS | EMU_UHCI_CMD_CF | EMU_UHCI_CMD_MAXP;
        emu->pci_command |= PCI_COMMAND_IO | PCI_COMMAND_MASTER;
        start_running(emu);
    }
    struct tendril_hc_config config = { 0 };
    config.type = TENDRIL_HC_UHCI;
    config.ctx = &emu->glue;
    config.pci = emu->pci;
    config.irq = emu->irq;
    config.quirks = emu->quirks;
    emu->hc = NULL;
    emu->kick = true;
    int st = tendril_hc_add(&config, &emu->hc);
    if (st != TENDRIL_OK) {
        emu->hc = NULL;
    }
    return st;
}

void emu_uhci_remove(struct emu_uhci *emu) {
    if (emu->hc != NULL) {
        tendril_hc_remove(emu->hc);
        emu->hc = NULL;
    }
}

void emu_uhci_plug(struct emu_uhci *emu, size_t port, struct model_device *model) {
    struct emu_uhci_port *p = &emu->ports[port - 1];
    emu_uhci_sync(emu);
    if (p->model != NULL) {
        forget(emu, p->model);
        if ((p->sc & EMU_UHCI_PORT_PE) != 0) {
            p->sc |= EMU_UHCI_PORT_PEC;
        }
        p->sc &= (uint16_t)~(EMU_UHCI_PORT_PE | EMU_UHCI_PORT_SUSP | EMU_UHCI_PORT_RD);
        p->rd_ending = false;
    }
    p->model = model;
    if (model != NULL) {
        forget(emu, model);
    }
    p->sc |= EMU_UHCI_PORT_CSC;
}

bool emu_uhci_wake(struct emu_uhci *emu, size_t port) {
    struct emu_uhci_port *p = &emu->ports[port - 1];
    emu_uhci_sync(emu);
    if ((p->sc & EMU_UHCI_PORT_SUSP) == 0 || p->model == NULL || !p->model->remote_wakeup) {
        return false;
    }
    p->sc |= EMU_UHCI_PORT_RD;
    if ((emu->cmd & EMU_UHCI_CMD_EGSM) != 0) {
        emu->sts |= EMU_UHCI_STS_RESUME;
    }
    return true;
}

void emu_uhci_port_error(struct emu_uhci *emu, size_t port) {
    struct emu_uhci_port *p = &emu->ports[port - 1];
    emu_uhci_sync(emu);
    if ((p->sc & EMU_UHCI_PORT_PE) != 0) {
        p->sc &= (uint16_t)~(EMU_UHCI_PORT_PE | EMU_UHCI_PORT_SUSP);
        p->sc |= EMU_UHCI_PORT_PEC;
    }
}

void emu_uhci_fault(struct emu_uhci *emu, const struct emu_uhci_fault *fault) {
    if (emu->num_faults == EMU_UHCI_FAULTS) {
        fprintf(stderr, "emu_uhci: too many faults\n");
        abort();
    }
    emu->faults[emu->num_faults++] = *fault;
}

void emu_uhci_clear_faults(struct emu_uhci *emu) {
    emu->num_faults = 0;
}

void emu_uhci_fail(struct emu_uhci *emu, uint16_t status) {
    emu_uhci_sync(emu);
    emu->sts |= status & (EMU_UHCI_STS_HSE | EMU_UHCI_STS_HCPE);
    emu->cmd &= (uint16_t)~EMU_UHCI_CMD_RS;
    halt_now(emu);
}

void emu_uhci_raise(struct emu_uhci *emu, uint16_t status) {
    emu_uhci_sync(emu);
    emu->sts |= status & STS_EVENTS;
    if ((status & EMU_UHCI_STS_USBINT) != 0) {
        emu->cause_ioc = true;
    }
    if ((status & EMU_UHCI_STS_HALTED) != 0 && emu->running) {
        halt_now(emu);
    }
}

void emu_uhci_vanish(struct emu_uhci *emu) {
    emu_uhci_sync(emu);
    emu->gone = true;
    emu->running = false;
}

void emu_uhci_freeze(struct emu_uhci *emu) {
    emu_uhci_sync(emu);
    emu->frozen = true;
}

void emu_uhci_power_loss(struct emu_uhci *emu) {
    emu_uhci_sync(emu);
    reset_registers(emu);
    emu->cmd = 0;
    emu->resetting = false;
    emu->pci_command = 0;
    emu->legsup = EMU_UHCI_LEGSUP_PIRQ;
    for (size_t i = 0; i < emu->num_ports; i++) {
        struct emu_uhci_port *p = &emu->ports[i];
        p->sc = 0;
        p->rd_ending = false;
        if (p->model != NULL) {
            reset_device(emu, p->model);
            p->sc = EMU_UHCI_PORT_CSC;
        }
    }
}

bool emu_uhci_irq_line(struct emu_uhci *emu) {
    emu_uhci_sync(emu);
    if (emu->gone || emu->irq_lost
     || (emu->pci && (emu->legsup & EMU_UHCI_LEGSUP_PIRQ) == 0)) {
        return false;
    }
    return raising(emu);
}

size_t emu_uhci_queue_heads(struct emu_uhci *emu, size_t frame) {
    size_t count = 0;
    if (emu->flbase == 0) {
        return 0;
    }
    uint32_t link = read32(emu->flbase + 4 * (uint32_t)(frame % FRAMES));
    for (size_t n = 0; (link & LINK_T) == 0 && n < MAX_LINKS; n++) {
        if ((link & LINK_QH) != 0) {
            count++;
        }
        link = read32(link & LINK_ADDRESS);
    }
    return count;
}

// The run loop

// Takes the interrupt if it is asserted, or polls the controller where the
// last poll asked for it, then moves the clock on to whatever is due next: a
// frame, a timer, or the end.
static void step(struct emu_uhci *emu, uint64_t end) {
    emu_uhci_sync(emu);
    bool due = !emu->irq || emu->kick || glue_time() >= emu->deadline;
    if (emu->irq && emu_uhci_irq_line(emu)) {
        emu->irqs++;
        if (tendril_hc_irq(emu->hc)) {
            due = true;
        } else {
            emu->irqs_refused++;
        }
    }
    if (due) {
        emu->kick = false;
        emu->deadline = tendril_hc_poll(emu->hc);
    }
    uint64_t now = glue_time();
    uint64_t next = end < emu->deadline ? end : emu->deadline;
    if (emu->running && !emu->frozen && emu->frame_start < next) {
        next = emu->frame_start;
    }
    if (emu->resetting && emu->reset_end > now && emu->reset_end < next) {
        next = emu->reset_end;
    }
    if (next > now) {
        glue_set_now(next);
    }
}

void emu_uhci_run(struct emu_uhci *emu, uint64_t ms) {
    uint64_t end = glue_time() + ms * NS_PER_MS;
    emu->kick = true;
    while (glue_time() < end) {
        step(emu, end);
    }
}

bool emu_uhci_run_until(
    struct emu_uhci *emu,
    bool (*done)(void *ctx),
    void *ctx,
    uint64_t ms
) {
    uint64_t end = glue_time() + ms * NS_PER_MS;
    emu->kick = true;
    while (!done(ctx)) {
        if (glue_time() >= end) {
            return false;
        }
        step(emu, end);
    }
    return true;
}

static bool hc_ready(void *ctx) {
    return tendril_hc_ready(ctx);
}

bool emu_uhci_settle(struct emu_uhci *emu, uint64_t ms) {
    return emu_uhci_run_until(emu, hc_ready, emu->hc, ms);
}
