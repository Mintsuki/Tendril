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
#include <string.h>
#include <tendril/serial.h>
#include <tendril/spec.h>
#include <tendril/tendril.h>
#include <host/model_serial.h>
#include <host/glue.h>
#include <host/model.h>

#define ANY MODEL_SERIAL_ANY
#define NONE SIZE_MAX

#define LINE_STATES \
    (TENDRIL_SERIAL_DCD | TENDRIL_SERIAL_DSR | TENDRIL_SERIAL_RI | TENDRIL_SERIAL_CTS)

#define CLASS_OUT (TENDRIL_DIR_OUT | TENDRIL_TYPE_CLASS | TENDRIL_RECIP_INTERFACE)
#define CLASS_IN (TENDRIL_DIR_IN | TENDRIL_TYPE_CLASS | TENDRIL_RECIP_INTERFACE)
#define VENDOR_OUT (TENDRIL_DIR_OUT | TENDRIL_TYPE_VENDOR | TENDRIL_RECIP_DEVICE)
#define VENDOR_IN (TENDRIL_DIR_IN | TENDRIL_TYPE_VENDOR | TENDRIL_RECIP_DEVICE)
#define VENDOR_IFACE_OUT (TENDRIL_DIR_OUT | TENDRIL_TYPE_VENDOR | TENDRIL_RECIP_INTERFACE)
#define VENDOR_IFACE_IN (TENDRIL_DIR_IN | TENDRIL_TYPE_VENDOR | TENDRIL_RECIP_INTERFACE)

// CDC 1.2 and CDC PSTN 1.2
#define CDC_SUBCLASS_ACM 0x02
#define CDC_PROTOCOL_AT 0x01
#define CDC_HEADER 0x00
#define CDC_CALL_MANAGEMENT 0x01
#define CDC_ACM 0x02
#define CDC_UNION 0x06
#define CDC_SET_COMM_FEATURE 0x02
#define CDC_SET_LINE_CODING 0x20
#define CDC_GET_LINE_CODING 0x21
#define CDC_SET_CONTROL_LINE_STATE 0x22
#define CDC_SEND_BREAK 0x23
#define CDC_SERIAL_STATE 0x20
#define CDC_ABSTRACT_STATE 0x01

// FTDI
#define FTDI_RESET 0x00
#define FTDI_MODEM_CTRL 0x01
#define FTDI_SET_FLOW_CTRL 0x02
#define FTDI_SET_BAUD_RATE 0x03
#define FTDI_SET_DATA 0x04
#define FTDI_GET_MODEM_STATUS 0x05
#define FTDI_SET_LATENCY_TIMER 0x09
#define FTDI_GET_LATENCY_TIMER 0x0a

// PL2303
#define PL_VENDOR 0x01
#define PL_HXN_WRITE 0x80
#define PL_HXN_READ 0x81
#define PL_DIVISOR ((uint32_t)0x80000000)

// CH34x
#define CH_GET_VERSION 0x5f
#define CH_READ_REG 0x95
#define CH_WRITE_REG 0x9a
#define CH_RESET 0xa1
#define CH_SET_DTRRTS 0xa4
#define CH343_WRITE_REG 0xa8
#define CH_REG_BREAK 0x05
#define CH_REG_STAT 0x06
#define CH_REG_PRE 0x12
#define CH_REG_DIV 0x13
#define CH_REG_LCR 0x18

// CP210x (Silicon Labs AN571 revision 0.4)
#define CP_IFC_ENABLE 0x00
#define CP_SET_LINE_CTL 0x03
#define CP_GET_LINE_CTL 0x04
#define CP_SET_BREAK 0x05
#define CP_SET_MHS 0x07
#define CP_GET_MDMSTS 0x08
#define CP_SET_FLOW 0x13
#define CP_GET_BAUDRATE 0x1d
#define CP_SET_BAUDRATE 0x1e

#define SLOT_EXTRA 0
#define SLOT_CONTROL 1
#define SLOT_DATA 2

struct chip {
    int chip;
    uint16_t vendor;
    uint16_t product;
    uint16_t bcd_device;
    size_t num_ports;
    bool indexed;
    bool fast;
};

static const struct chip chips[] = {
    { MODEL_SERIAL_ACM, 0x1209, 0x000a, 0x0100, 1, false, false },
    { MODEL_SERIAL_FT_SIO, 0x0403, 0x8372, 0x0100, 1, false, false },
    { MODEL_SERIAL_FT232A, 0x0403, 0x6001, 0x0200, 1, false, false },
    { MODEL_SERIAL_FT232B, 0x0403, 0x6001, 0x0400, 1, false, false },
    { MODEL_SERIAL_FT2232D, 0x0403, 0x6010, 0x0500, 2, true, false },
    { MODEL_SERIAL_FT232R, 0x0403, 0x6001, 0x0600, 1, false, false },
    { MODEL_SERIAL_FT2232H, 0x0403, 0x6010, 0x0700, 2, true, true },
    { MODEL_SERIAL_FT4232H, 0x0403, 0x6011, 0x0800, 4, true, true },
    { MODEL_SERIAL_FT232H, 0x0403, 0x6014, 0x0900, 1, true, true },
    { MODEL_SERIAL_FT230X, 0x0403, 0x6015, 0x1000, 1, true, false },
    { MODEL_SERIAL_PL2303, 0x067b, 0x2303, 0x0202, 1, false, false },
    { MODEL_SERIAL_PL2303_HX, 0x067b, 0x2303, 0x0300, 1, false, false },
    { MODEL_SERIAL_PL2303_HXD, 0x067b, 0x2303, 0x0400, 1, false, false },
    { MODEL_SERIAL_PL2303_TA, 0x067b, 0x2303, 0x0300, 1, false, false },
    { MODEL_SERIAL_PL2303_TB, 0x067b, 0x2303, 0x0500, 1, false, false },
    { MODEL_SERIAL_PL2303_HXN, 0x067b, 0x23a3, 0x0605, 1, false, false },
    { MODEL_SERIAL_CH340, 0x1a86, 0x7523, 0x0254, 1, false, false },
    { MODEL_SERIAL_CH341, 0x1a86, 0x5523, 0x0304, 1, false, false },
    { MODEL_SERIAL_CH343, 0x1a86, 0x55d3, 0x0442, 1, false, false },
    { MODEL_SERIAL_CP2102, 0x10c4, 0xea60, 0x0100, 1, false, false },
    { MODEL_SERIAL_CP2105, 0x10c4, 0xea70, 0x0100, 2, false, false },
    { MODEL_SERIAL_CP2108, 0x10c4, 0xea71, 0x0100, 4, false, false },
    { MODEL_SERIAL_FT2233HP, 0x0403, 0x6040, 0x2800, 2, true, true },
    { MODEL_SERIAL_FT4233HP, 0x0403, 0x6041, 0x2900, 4, true, true },
    { MODEL_SERIAL_FT2232HP, 0x0403, 0x6042, 0x3000, 2, true, true },
    { MODEL_SERIAL_FT4232HP, 0x0403, 0x6043, 0x3100, 4, true, true },
    { MODEL_SERIAL_FT233HP, 0x0403, 0x6044, 0x3200, 1, true, true },
    { MODEL_SERIAL_FT232HP, 0x0403, 0x6045, 0x3300, 1, true, true },
    { MODEL_SERIAL_FT4232HA, 0x0403, 0x6048, 0x3600, 4, true, true }
};

static uint16_t get16(const uint8_t *p) {
    return (uint16_t)(p[0] | p[1] << 8);
}

static uint32_t get32(const uint8_t *p) {
    return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

static void put32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
    p[2] = (uint8_t)(v >> 16);
    p[3] = (uint8_t)(v >> 24);
}

static size_t give(uint8_t *data, size_t length, const void *from, size_t size) {
    size_t n = size < length ? size : length;
    memcpy(data, from, n);
    return n;
}

static size_t min_size(size_t a, size_t b) {
    return a < b ? a : b;
}

static void fail(struct model_serial *serial, const char *what) {
    serial->errors++;
    if (serial->error == NULL) {
        serial->error = what;
    }
}

static int kind_of(int chip) {
    if (chip == MODEL_SERIAL_ACM) {
        return TENDRIL_SERIAL_ACM;
    }
    if (chip <= MODEL_SERIAL_FT230X) {
        return TENDRIL_SERIAL_FTDI;
    }
    if (chip <= MODEL_SERIAL_PL2303_HXN) {
        return TENDRIL_SERIAL_PL2303;
    }
    if (chip <= MODEL_SERIAL_CH343) {
        return TENDRIL_SERIAL_CH34X;
    }
    if (chip <= MODEL_SERIAL_CP2108) {
        return TENDRIL_SERIAL_CP210X;
    }
    return TENDRIL_SERIAL_FTDI;
}

// Descriptors

struct builder {
    uint8_t *buf;
    size_t size;
    size_t room;
    uint8_t interfaces;
    uint8_t interval;
};

static void put_bytes(struct builder *b, const uint8_t *bytes, size_t n) {
    if (b->size + n > b->room) {
        return;
    }
    memcpy(b->buf + b->size, bytes, n);
    b->size += n;
}

static void put_interface(
    struct builder *b,
    uint8_t number,
    uint8_t alt,
    size_t endpoints,
    uint8_t class_code,
    uint8_t subclass,
    uint8_t protocol
) {
    uint8_t d[] = {
        9, TENDRIL_DT_INTERFACE, number, alt, (uint8_t)endpoints, class_code, subclass, protocol, 0
    };
    put_bytes(b, d, sizeof(d));
    if (alt == 0) {
        b->interfaces++;
    }
}

static void put_endpoint(struct builder *b, uint8_t address, uint8_t type, size_t packet) {
    if (address == 0) {
        return;
    }
    uint8_t interval = type == TENDRIL_ENDPOINT_XFER_INT ? b->interval : 0;
    uint8_t d[] = {
        7, TENDRIL_DT_ENDPOINT, address, type, (uint8_t)packet, (uint8_t)(packet >> 8), interval
    };
    put_bytes(b, d, sizeof(d));
}

static size_t count_endpoints(uint8_t a, uint8_t b, uint8_t c) {
    return (size_t)(a != 0) + (size_t)(b != 0) + (size_t)(c != 0);
}

static void put_extra(struct model_serial *serial, struct builder *b, uint8_t number) {
    if (serial->num_extra < 2) {
        serial->extra_desc[serial->num_extra++] = b->size;
    }
    put_interface(b, number, 0, 0, TENDRIL_CLASS_VENDOR, 0, 0);
}

// The control interface, or with `second` another, without endpoints, that
// names the same data interface.
static void put_control(
    struct model_serial *serial,
    struct builder *b,
    uint8_t number,
    uint8_t data,
    bool second
) {
    struct model_serial_port *p = &serial->ports[0];
    uint32_t f = serial->flags;
    bool one = (f & MODEL_SERIAL_ONE_INTERFACE) != 0;
    bool alt = one && (f & MODEL_SERIAL_DATA_ALT) != 0;
    size_t all = count_endpoints(p->intr_ep, one ? p->in_ep : 0, one ? p->out_ep : 0);
    size_t eps = all;

    if (second) {
        eps = 0;
    } else if (alt) {
        eps = count_endpoints(p->intr_ep, 0, 0);
    }
    if (!second) {
        serial->control_desc = b->size;
    }
    put_interface(b, number, 0, eps, TENDRIL_CLASS_CDC, CDC_SUBCLASS_ACM, CDC_PROTOCOL_AT);
    if ((f & MODEL_SERIAL_RUNT) != 0) {
        static const uint8_t runt[] = { 2, TENDRIL_DT_CS_INTERFACE };
        put_bytes(b, runt, sizeof(runt));
    }
    static const uint8_t header[] = { 5, TENDRIL_DT_CS_INTERFACE, CDC_HEADER, 0x20, 0x01 };
    put_bytes(b, header, sizeof(header));
    if ((f & MODEL_SERIAL_NO_CM) == 0) {
        uint8_t cm[] = { 5, TENDRIL_DT_CS_INTERFACE, CDC_CALL_MANAGEMENT, 0, data };
        if ((f & MODEL_SERIAL_CM_OVER_DATA) != 0) {
            cm[3] = 0x03;
        }
        if ((f & MODEL_SERIAL_BAD_CM) != 0) {
            cm[4] = 9;
        }
        if ((f & MODEL_SERIAL_SHORT_CM) != 0) {
            cm[0] = 4;
        }
        put_bytes(b, cm, cm[0]);
    }
    // CDC PSTN 1.2, 5.3.2, Table 4: D0 the Comm Feature requests, D1 the line
    // requests and SerialState, D2 SendBreak.
    uint8_t acm[] = { 4, TENDRIL_DT_CS_INTERFACE, CDC_ACM, 0x06 };
    if ((f & MODEL_SERIAL_COMM_FEATURE) != 0) {
        acm[3] |= 0x01;
    }
    if ((f & MODEL_SERIAL_NO_LINE) != 0) {
        acm[3] &= (uint8_t)~0x02;
    }
    if ((f & MODEL_SERIAL_NO_BREAK) != 0) {
        acm[3] &= (uint8_t)~0x04;
    }
    if ((f & MODEL_SERIAL_NO_ACM_DESC) == 0) {
        put_bytes(b, acm, sizeof(acm));
    }
    if ((f & MODEL_SERIAL_NO_UNION) == 0) {
        uint8_t un[] = { 5, TENDRIL_DT_CS_INTERFACE, CDC_UNION, number, data };
        put_bytes(b, un, sizeof(un));
    }
    if (second) {
        return;
    }
    size_t intr = serial->intr_packet;
    put_endpoint(b, p->intr_ep, TENDRIL_ENDPOINT_XFER_INT, intr);
    if (alt) {
        put_interface(b, number, 1, all, TENDRIL_CLASS_CDC, CDC_SUBCLASS_ACM, CDC_PROTOCOL_AT);
        put_endpoint(b, p->intr_ep, TENDRIL_ENDPOINT_XFER_INT, intr);
    }
    if (one) {
        put_endpoint(b, p->in_ep, TENDRIL_ENDPOINT_XFER_BULK, serial->bulk_packet);
        put_endpoint(b, p->out_ep, TENDRIL_ENDPOINT_XFER_BULK, serial->bulk_packet);
    }
}

static void put_data(struct model_serial *serial, struct builder *b, uint8_t number) {
    struct model_serial_port *p = &serial->ports[0];
    bool intr = (serial->flags & MODEL_SERIAL_ALT_NO_OUT) != 0;
    size_t eps = count_endpoints(p->in_ep, p->out_ep, intr ? 0x84 : 0);

    if ((serial->flags & MODEL_SERIAL_DATA_ALT) != 0) {
        put_interface(b, number, 0, 0, TENDRIL_CLASS_CDC_DATA, 0, 0);
        put_interface(b, number, 1, eps, TENDRIL_CLASS_CDC_DATA, 0, 0);
    } else {
        put_interface(b, number, 0, eps, TENDRIL_CLASS_CDC_DATA, 0, 0);
    }
    put_endpoint(b, p->in_ep, TENDRIL_ENDPOINT_XFER_BULK, serial->bulk_packet);
    put_endpoint(b, p->out_ep, TENDRIL_ENDPOINT_XFER_BULK, serial->bulk_packet);
    if (intr) {
        put_endpoint(b, 0x84, TENDRIL_ENDPOINT_XFER_INT, serial->intr_packet);
    }
}

static void build_acm(struct model_serial *serial, struct builder *b) {
    struct model_serial_port *p = &serial->ports[0];
    uint32_t f = serial->flags;
    int order[4];
    size_t count = 0;

    if ((f & MODEL_SERIAL_EXTRA_BEFORE) != 0) {
        order[count++] = SLOT_EXTRA;
    }
    if ((f & MODEL_SERIAL_ONE_INTERFACE) != 0) {
        order[count++] = SLOT_CONTROL;
    } else if ((f & MODEL_SERIAL_DATA_FIRST) != 0) {
        order[count++] = SLOT_DATA;
        order[count++] = SLOT_CONTROL;
    } else {
        order[count++] = SLOT_CONTROL;
        order[count++] = SLOT_DATA;
    }
    if ((f & MODEL_SERIAL_EXTRA_AFTER) != 0) {
        order[count++] = SLOT_EXTRA;
    }
    uint8_t control = 0;
    uint8_t data = 0;
    for (size_t i = 0; i < count; i++) {
        if (order[i] == SLOT_CONTROL) {
            control = (uint8_t)i;
        } else if (order[i] == SLOT_DATA) {
            data = (uint8_t)i;
        }
    }
    if ((f & MODEL_SERIAL_ONE_INTERFACE) != 0) {
        data = control;
    }
    serial->control_interface = control;
    p->interface = data;
    p->in_ep = 0x81;
    p->out_ep = 0x02;
    if ((f & (MODEL_SERIAL_NO_OUT | MODEL_SERIAL_ALT_NO_OUT)) != 0) {
        p->out_ep = 0;
    }
    p->intr_ep = (f & MODEL_SERIAL_NO_NOTIFY) != 0 ? 0 : 0x83;
    for (size_t i = 0; i < count; i++) {
        switch (order[i]) {
            case SLOT_EXTRA: {
                put_extra(serial, b, (uint8_t)i);
                break;
            }
            case SLOT_CONTROL: {
                put_control(serial, b, (uint8_t)i, data, false);
                break;
            }
            default: {
                put_data(serial, b, (uint8_t)i);
                break;
            }
        }
    }
    if ((f & MODEL_SERIAL_SHARED_DATA) != 0) {
        put_control(serial, b, (uint8_t)count, data, true);
    }
}

// FTDI and CP210x: one interface for each port.
static void build_ports(struct model_serial *serial, struct builder *b) {
    uint32_t f = serial->flags;
    bool ftdi = serial->kind == TENDRIL_SERIAL_FTDI;
    size_t first = 0;

    if (ftdi && (f & MODEL_SERIAL_HIGH_NUMBERS) != 0) {
        first = 8;
    }
    for (size_t i = 0; i < serial->num_ports; i++) {
        struct model_serial_port *q = &serial->ports[i];
        q->interface = (uint8_t)(first + i);
        q->in_ep = (uint8_t)(ftdi ? 0x81 + 2 * i : 0x81 + i);
        q->out_ep = (uint8_t)(ftdi ? 0x02 + 2 * i : 0x01 + i);
        if ((f & MODEL_SERIAL_NO_OUT) != 0) {
            q->out_ep = 0;
        }
        uint8_t code = ftdi ? 0xff : 0;
        put_interface(
            b, q->interface, 0, count_endpoints(q->in_ep, q->out_ep, 0), TENDRIL_CLASS_VENDOR,
            code, code
        );
        put_endpoint(b, q->in_ep, TENDRIL_ENDPOINT_XFER_BULK, serial->bulk_packet);
        put_endpoint(b, q->out_ep, TENDRIL_ENDPOINT_XFER_BULK, serial->bulk_packet);
    }
}

// PL2303 and CH34x: the status and data on one interface, or on the first and
// the second, as a CH343 always has them.
static void build_chip(struct model_serial *serial, struct builder *b) {
    uint32_t f = serial->flags;
    bool no_out = (f & MODEL_SERIAL_NO_OUT) != 0;
    bool no_notify = (f & MODEL_SERIAL_NO_NOTIFY) != 0;
    struct model_serial_port *p = &serial->ports[0];
    size_t intr = serial->intr_packet;

    p->intr_ep = no_notify ? 0 : 0x81;
    p->out_ep = no_out ? 0 : 0x02;
    p->in_ep = serial->kind == TENDRIL_SERIAL_PL2303 ? 0x83 : 0x82;
    if (serial->chip == MODEL_SERIAL_CH343) {
        p->intr_ep = no_notify ? 0 : 0x83;
        f |= MODEL_SERIAL_SPLIT;
    }
    if ((f & MODEL_SERIAL_SPLIT) != 0) {
        p->interface = 1;
        put_interface(b, 0, 0, count_endpoints(p->intr_ep, 0, 0), TENDRIL_CLASS_VENDOR, 0, 0);
        put_endpoint(b, p->intr_ep, TENDRIL_ENDPOINT_XFER_INT, intr);
        put_interface(
            b, 1, 0, count_endpoints(p->in_ep, p->out_ep, 0), TENDRIL_CLASS_VENDOR, 0, 0
        );
    } else {
        p->interface = 0;
        put_interface(
            b, 0, 0, count_endpoints(p->in_ep, p->out_ep, p->intr_ep), TENDRIL_CLASS_VENDOR, 0, 0
        );
        put_endpoint(b, p->intr_ep, TENDRIL_ENDPOINT_XFER_INT, intr);
    }
    put_endpoint(b, p->out_ep, TENDRIL_ENDPOINT_XFER_BULK, serial->bulk_packet);
    put_endpoint(b, p->in_ep, TENDRIL_ENDPOINT_XFER_BULK, serial->bulk_packet);
}

static void build_vendor(struct model_serial *serial, struct builder *b) {
    if (serial->kind == TENDRIL_SERIAL_FTDI || serial->kind == TENDRIL_SERIAL_CP210X) {
        build_ports(serial, b);
    } else {
        build_chip(serial, b);
    }
    if ((serial->flags & MODEL_SERIAL_EXTRA_AFTER) != 0) {
        uint8_t number = b->interfaces;
        if ((serial->flags & MODEL_SERIAL_HIGH_NUMBERS) != 0) {
            number = (uint8_t)(number + 8);
        }
        put_extra(serial, b, number);
    }
}

static void build_config(struct model_serial *serial, int speed) {
    struct builder b = {
        serial->config, 9, sizeof(serial->config), 0,
        (uint8_t)(speed == TENDRIL_SPEED_HIGH ? 4 : 1)
    };
    serial->control_desc = 9;
    if (serial->kind == TENDRIL_SERIAL_ACM) {
        build_acm(serial, &b);
    } else {
        build_vendor(serial, &b);
    }
    uint8_t head[] = {
        9, TENDRIL_DT_CONFIGURATION, (uint8_t)b.size, (uint8_t)(b.size >> 8), b.interfaces, 1, 0,
        0x80, 50
    };
    memcpy(serial->config, head, sizeof(head));
}

// The line the host set

static void set_framing(
    struct model_serial *serial,
    struct model_serial_port *p,
    uint8_t data_bits,
    uint8_t parity,
    uint8_t stop_bits
) {
    if (data_bits < 5 || data_bits > 8 || parity > TENDRIL_SERIAL_PARITY_SPACE
     || stop_bits > TENDRIL_SERIAL_STOP_2) {
        fail(serial, "a line setting out of range");
    }
    p->line.data_bits = data_bits;
    p->line.parity = parity;
    p->line.stop_bits = stop_bits;
}

static void set_baud(struct model_serial_port *p, uint32_t baud) {
    p->line.baud = baud;
    p->line_sets++;
}

static void reset_state(struct model_serial *serial) {
    for (size_t i = 0; i < MODEL_SERIAL_PORTS; i++) {
        struct model_serial_port *p = &serial->ports[i];
        memset(&p->line, 0, sizeof(struct model_serial_line));
        p->dtr = false;
        p->rts = false;
        p->brk = false;
        p->enabled = false;
        p->latency = 16;
    }
    memset(serial->regs, 0, sizeof(serial->regs));
    serial->regs[CH_REG_BREAK] = 0x01;
    serial->regs[CH_REG_STAT] = 0xff;
    serial->regs[CH_REG_LCR] = 0xc3;
    serial->comm_feature = 0;
    memset(serial->coding, 0, sizeof(serial->coding));
    serial->held = false;
}

// CDC ACM

// CDC PSTN 1.2, 6.5.4, Table 31: bRxCarrier, bTxCarrier, bBreak, bRingSignal,
// bFraming, bParity, and bOverRun.
static uint8_t cdc_state(uint32_t bits) {
    uint8_t s = 0;
    if ((bits & TENDRIL_SERIAL_DCD) != 0) {
        s |= 0x01;
    }
    if ((bits & TENDRIL_SERIAL_DSR) != 0) {
        s |= 0x02;
    }
    if ((bits & TENDRIL_SERIAL_BREAK) != 0) {
        s |= 0x04;
    }
    if ((bits & TENDRIL_SERIAL_RI) != 0) {
        s |= 0x08;
    }
    if ((bits & TENDRIL_SERIAL_FRAMING_ERROR) != 0) {
        s |= 0x10;
    }
    if ((bits & TENDRIL_SERIAL_PARITY_ERROR) != 0) {
        s |= 0x20;
    }
    if ((bits & TENDRIL_SERIAL_OVERRUN) != 0) {
        s |= 0x40;
    }
    return s;
}

static int acm_control(
    struct model_serial *serial,
    const struct model_setup *setup,
    uint8_t *data,
    size_t length,
    size_t *actual
) {
    struct model_serial_port *p = &serial->ports[0];
    uint32_t f = serial->flags;
    bool line = (f & MODEL_SERIAL_NO_LINE) == 0;

    if (setup->index != serial->control_interface) {
        fail(serial, "a CDC request to an interface other than the control one");
    }
    if (setup->request_type == CLASS_IN && setup->request == CDC_GET_LINE_CODING && line) {
        uint8_t coding[7];
        put32(coding, p->line.baud);
        coding[4] = p->line.stop_bits;
        coding[5] = p->line.parity;
        coding[6] = p->line.data_bits;
        *actual = give(data, length, coding, sizeof(coding));
        return TENDRIL_OK;
    }
    if (setup->request_type != CLASS_OUT) {
        return TENDRIL_ERR_STALL;
    }
    switch (setup->request) {
        case CDC_SET_LINE_CODING: {
            if (!line) {
                return TENDRIL_ERR_STALL;
            }
            if (length != 7) {
                fail(serial, "SET_LINE_CODING without its 7 bytes");
                return TENDRIL_ERR_STALL;
            }
            set_framing(serial, p, data[6], data[5], data[4]);
            set_baud(p, get32(data));
            return TENDRIL_OK;
        }
        case CDC_SET_CONTROL_LINE_STATE: {
            if (!line) {
                return TENDRIL_ERR_STALL;
            }
            if ((setup->value & ~3) != 0) {
                fail(serial, "SET_CONTROL_LINE_STATE with reserved bits set");
            }
            p->dtr = (setup->value & 1) != 0;
            p->rts = (setup->value & 2) != 0;
            return TENDRIL_OK;
        }
        case CDC_SEND_BREAK: {
            if ((f & MODEL_SERIAL_NO_BREAK) != 0) {
                fail(serial, "SEND_BREAK to a function without it");
                return TENDRIL_ERR_STALL;
            }
            p->brk = setup->value != 0;
            return TENDRIL_OK;
        }
        case CDC_SET_COMM_FEATURE: {
            if ((f & MODEL_SERIAL_COMM_FEATURE) == 0) {
                fail(serial, "SET_COMM_FEATURE to a function without it");
                return TENDRIL_ERR_STALL;
            }
            if (setup->value != CDC_ABSTRACT_STATE || length != 2) {
                fail(serial, "SET_COMM_FEATURE of another feature");
                return TENDRIL_ERR_STALL;
            }
            serial->comm_feature = get16(data);
            return TENDRIL_OK;
        }
        default: {
            return TENDRIL_ERR_STALL;
        }
    }
}

// FTDI

// The modem and line status bytes that start each packet: CTS, DSR, RI, and
// DCD from bit 4, with bit 0 set; and overrun, parity, framing, and break from
// bit 1, with the transmitter's empty bits 5 and 6 set.
static uint8_t ftdi_modem(uint32_t bits) {
    uint8_t m = 0x01;
    if ((bits & TENDRIL_SERIAL_CTS) != 0) {
        m |= 0x10;
    }
    if ((bits & TENDRIL_SERIAL_DSR) != 0) {
        m |= 0x20;
    }
    if ((bits & TENDRIL_SERIAL_RI) != 0) {
        m |= 0x40;
    }
    if ((bits & TENDRIL_SERIAL_DCD) != 0) {
        m |= 0x80;
    }
    return m;
}

static uint8_t ftdi_line(uint32_t bits) {
    uint8_t l = 0x60;
    if ((bits & TENDRIL_SERIAL_OVERRUN) != 0) {
        l |= 0x02;
    }
    if ((bits & TENDRIL_SERIAL_PARITY_ERROR) != 0) {
        l |= 0x04;
    }
    if ((bits & TENDRIL_SERIAL_FRAMING_ERROR) != 0) {
        l |= 0x08;
    }
    if ((bits & TENDRIL_SERIAL_BREAK) != 0) {
        l |= 0x10;
    }
    return l;
}

// FTDI AN_120 Version 1.2, 3 and 4: a 14-bit whole divisor, an eighths code in
// bits 14 to 16, 0 and 1 standing for divisors of 1 and 1.5, and bit 17 for
// the 12 MHz reference of the H chips.
static void ftdi_baud(
    struct model_serial *serial,
    struct model_serial_port *p,
    const struct model_setup *setup
) {
    static const uint8_t eighths[] = { 0, 4, 2, 1, 3, 5, 6, 7 };
    uint32_t high = setup->index;
    if (serial->indexed) {
        high = (uint32_t)setup->index >> 8;
    }
    uint32_t encoded = setup->value | high << 16;
    uint32_t whole = encoded & 0x3fff;
    uint32_t code = (encoded >> 14) & 7;
    bool fast = (encoded & ((uint32_t)1 << 17)) != 0;
    uint32_t d8;

    if ((encoded >> 18) != 0) {
        fail(serial, "SET_BAUD_RATE with bits no chip has");
    }
    if (fast && !serial->fast) {
        fail(serial, "the 12 MHz reference asked of a chip without it");
    }
    if (serial->chip == MODEL_SERIAL_FT232A && code > 3) {
        fail(serial, "a fraction the FT232A lacks");
    }
    if (whole == 0 && code == 0) {
        d8 = 8;
    } else if (whole == 1 && code == 0) {
        d8 = 12;
    } else {
        d8 = whole * 8 + eighths[code];
        if (d8 < 16) {
            fail(serial, "a divisor under 2 other than 1 and 1.5");
            return;
        }
    }
    uint64_t clock8 = (uint64_t)(fast ? 12000000 : 3000000) * 8;
    set_baud(p, (uint32_t)((clock8 + d8 / 2) / d8));
}

static int ftdi_control(
    struct model_serial *serial,
    const struct model_setup *setup,
    uint8_t *data,
    size_t length,
    size_t *actual
) {
    uint8_t low = (uint8_t)setup->index;
    size_t port = 0;

    if (serial->indexed) {
        if (low == 0 || low > serial->num_ports) {
            fail(serial, "an FTDI request for a port the chip lacks");
            return TENDRIL_ERR_STALL;
        }
        port = (size_t)low - 1;
    } else if (setup->request != FTDI_SET_BAUD_RATE && low != 0) {
        fail(serial, "an FTDI request with a port index to a chip of one port");
    }
    struct model_serial_port *p = &serial->ports[port];
    if (setup->request_type == VENDOR_IN) {
        switch (setup->request) {
            case FTDI_GET_MODEM_STATUS: {
                uint8_t status[] = { ftdi_modem(p->lines), ftdi_line(0) };
                *actual = give(data, length, status, sizeof(status));
                return TENDRIL_OK;
            }
            case FTDI_GET_LATENCY_TIMER: {
                *actual = give(data, length, &p->latency, 1);
                return TENDRIL_OK;
            }
            default: {
                return TENDRIL_ERR_STALL;
            }
        }
    }
    if (setup->request_type != VENDOR_OUT) {
        return TENDRIL_ERR_STALL;
    }
    switch (setup->request) {
        case FTDI_RESET: {
            if (setup->value > 2) {
                fail(serial, "an FTDI reset of no kind");
            }
            return TENDRIL_OK;
        }
        case FTDI_MODEM_CTRL: {
            if ((setup->value & 0x0100) != 0) {
                p->dtr = (setup->value & 0x01) != 0;
            }
            if ((setup->value & 0x0200) != 0) {
                p->rts = (setup->value & 0x02) != 0;
            }
            return TENDRIL_OK;
        }
        case FTDI_SET_FLOW_CTRL: {
            uint8_t mode = (uint8_t)(setup->index >> 8);
            if ((mode & ~1) != 0) {
                fail(serial, "flow control other than RTS/CTS");
            }
            p->line.rtscts = (mode & 1) != 0;
            return TENDRIL_OK;
        }
        case FTDI_SET_BAUD_RATE: {
            ftdi_baud(serial, p, setup);
            return TENDRIL_OK;
        }
        case FTDI_SET_DATA: {
            uint8_t bits = (uint8_t)setup->value;
            uint8_t parity = (uint8_t)((setup->value >> 8) & 7);
            uint8_t stop = (uint8_t)((setup->value >> 11) & 3);
            // The UARTs take 7 or 8 data bits and 1 or 2 stop bits.
            if (bits < 7 || stop == TENDRIL_SERIAL_STOP_1_5) {
                fail(serial, "a line setting the FTDI UARTs lack");
            }
            set_framing(serial, p, bits, parity, stop);
            p->brk = (setup->value & 0x4000) != 0;
            return TENDRIL_OK;
        }
        case FTDI_SET_LATENCY_TIMER: {
            if (setup->value == 0 || setup->value > 255) {
                fail(serial, "a latency timer out of range");
            }
            p->latency = (uint8_t)setup->value;
            return TENDRIL_OK;
        }
        default: {
            return TENDRIL_ERR_STALL;
        }
    }
}

// Prolific PL2303

static bool pl2303_hxn(const struct model_serial *serial) {
    return serial->chip == MODEL_SERIAL_PL2303_HXN;
}

static uint32_t pl2303_max(int chip) {
    switch (chip) {
        case MODEL_SERIAL_PL2303: {
            return 1228800;
        }
        case MODEL_SERIAL_PL2303_HX:
        case MODEL_SERIAL_PL2303_TA: {
            return 6000000;
        }
        default: {
            return 12000000;
        }
    }
}

static uint32_t pl2303_quotient(uint64_t divisor) {
    return (uint32_t)(((uint64_t)384000000 + divisor / 2) / divisor);
}

// A rate given as it is, or with bit 31 set, as 384 MHz over m * 4^e, a 9-bit
// m in bits 0 to 8 and e in bits 9 to 11 on the HX and HXD, and over m * 2^e
// on the TA and TB, an 11-bit m in bits 0 to 10 and e's low bit in bit 16 and
// the rest in bits 13 to 15.
static uint32_t pl2303_rate(struct model_serial *serial, uint32_t value) {
    uint32_t rate = value;
    uint32_t m;
    uint32_t shift;

    if ((value & PL_DIVISOR) != 0) {
        switch (serial->chip) {
            case MODEL_SERIAL_PL2303_HX:
            case MODEL_SERIAL_PL2303_HXD: {
                if ((value & (uint32_t)0x7ffff000) != 0) {
                    fail(serial, "a PL2303 divisor with bits the chip lacks");
                }
                m = (value & 0xff) | ((value >> 8) & 1) << 8;
                shift = 2 * ((value >> 9) & 7);
                break;
            }
            case MODEL_SERIAL_PL2303_TA:
            case MODEL_SERIAL_PL2303_TB: {
                if ((value & (uint32_t)0x7ffe1800) != 0) {
                    fail(serial, "a PL2303 divisor with bits the chip lacks");
                }
                m = value & 0x7ff;
                shift = ((value >> 16) & 1) | ((value >> 13) & 7) << 1;
                break;
            }
            default: {
                fail(serial, "a PL2303 divisor to a chip without them");
                return 0;
            }
        }
        if (m == 0) {
            fail(serial, "a PL2303 divisor of 0");
            return 0;
        }
        rate = pl2303_quotient((uint64_t)m << shift);
    }
    if (rate == 0 || rate > pl2303_max(serial->chip)) {
        fail(serial, "a PL2303 rate out of the chip's reach");
    }
    return rate;
}

static int pl2303_control(
    struct model_serial *serial,
    const struct model_setup *setup,
    uint8_t *data,
    size_t length,
    size_t *actual
) {
    struct model_serial_port *p = &serial->ports[0];
    bool hxn = pl2303_hxn(serial);

    switch (setup->request_type) {
        case CLASS_OUT: {
            switch (setup->request) {
                case CDC_SET_LINE_CODING: {
                    if (length != 7) {
                        fail(serial, "SET_LINE_CODING without its 7 bytes");
                        return TENDRIL_ERR_STALL;
                    }
                    memcpy(serial->coding, data, sizeof(serial->coding));
                    set_framing(serial, p, data[6], data[5], data[4]);
                    set_baud(p, pl2303_rate(serial, get32(data)));
                    return TENDRIL_OK;
                }
                case CDC_SET_CONTROL_LINE_STATE: {
                    p->dtr = (setup->value & 1) != 0;
                    p->rts = (setup->value & 2) != 0;
                    return TENDRIL_OK;
                }
                case CDC_SEND_BREAK: {
                    p->brk = setup->value != 0;
                    return TENDRIL_OK;
                }
                default: {
                    return TENDRIL_ERR_STALL;
                }
            }
        }
        case CLASS_IN: {
            if (setup->request != CDC_GET_LINE_CODING) {
                return TENDRIL_ERR_STALL;
            }
            *actual = give(data, length, serial->coding, sizeof(serial->coding));
            return TENDRIL_OK;
        }
        case VENDOR_OUT: {
            if (setup->request == PL_VENDOR && !hxn) {
                // Register 0 holds the flow control in bit 6, with 0x41 for
                // RTS/CTS on the original chip and 0x61 on the later ones.
                uint16_t rtscts = serial->chip == MODEL_SERIAL_PL2303 ? 0x41 : 0x61;
                if (setup->value == 0) {
                    bool flow = (setup->index & 0x40) != 0;
                    if (flow && setup->index != rtscts) {
                        fail(serial, "PL2303 flow control of another chip");
                    }
                    p->line.rtscts = flow;
                }
                return TENDRIL_OK;
            }
            if (setup->request == PL_HXN_WRITE && hxn) {
                if (setup->value == 0x0a) {
                    if (setup->index != 0xfa && setup->index != 0xff) {
                        fail(serial, "PL2303 G flow control of no kind");
                    }
                    p->line.rtscts = setup->index == 0xfa;
                }
                return TENDRIL_OK;
            }
            return TENDRIL_ERR_STALL;
        }
        case VENDOR_IN: {
            if ((setup->request == PL_VENDOR && !hxn) || (setup->request == PL_HXN_READ && hxn)) {
                uint8_t value = (uint8_t)(setup->value ^ setup->index);
                *actual = give(data, length, &value, 1);
                return TENDRIL_OK;
            }
            return TENDRIL_ERR_STALL;
        }
        default: {
            return TENDRIL_ERR_STALL;
        }
    }
}

// WCH CH34x

// The 12 MHz reference divided by 1024, 128, 16, 2, or 1, then by 256 less the
// factor.
static uint32_t ch_baud(struct model_serial *serial, uint8_t prescaler, uint8_t factor) {
    static const uint32_t dividers[] = { 1024, 128, 16, 2, 0, 0, 0, 1 };
    uint32_t divider = dividers[prescaler & 7];

    if ((prescaler & 0x78) != 0 || divider == 0) {
        fail(serial, "a CH34x prescaler the chip lacks");
        return 0;
    }
    uint64_t d = (uint64_t)divider * (uint32_t)(256 - factor);
    return (uint32_t)(((uint64_t)12000000 + d / 2) / d);
}

// Line control: data bits less 5 in bits 0 and 1, two stop bits in bit 2,
// parity in bit 3, odd, even, mark, or space in bits 4 and 5.
static void ch_framing(struct model_serial *serial, uint8_t lcr) {
    static const uint8_t parities[] = {
        TENDRIL_SERIAL_PARITY_ODD, TENDRIL_SERIAL_PARITY_EVEN, TENDRIL_SERIAL_PARITY_MARK,
        TENDRIL_SERIAL_PARITY_SPACE
    };
    uint8_t parity = TENDRIL_SERIAL_PARITY_NONE;
    if ((lcr & 0x08) != 0) {
        parity = parities[(lcr >> 4) & 3];
    }
    uint8_t stop = TENDRIL_SERIAL_STOP_1;
    if ((lcr & 0x04) != 0) {
        stop = TENDRIL_SERIAL_STOP_2;
    }
    set_framing(serial, &serial->ports[0], (uint8_t)((lcr & 3) + 5), parity, stop);
}

static void ch_write(struct model_serial *serial, uint8_t reg, uint8_t value) {
    struct model_serial_port *p = &serial->ports[0];

    serial->regs[reg] = value;
    switch (reg) {
        case CH_REG_BREAK: {
            p->brk = (value & 0x01) == 0;
            break;
        }
        case CH_REG_STAT: {
            // Older chips take the active-low modem control lines here.
            if (serial->ch_version < 0x20) {
                p->dtr = (value & 0x20) == 0;
                p->rts = (value & 0x40) == 0;
            }
            break;
        }
        case CH_REG_LCR: {
            // Older chips keep the line control they start with.
            if (serial->ch_version >= 0x30) {
                ch_framing(serial, value);
            }
            break;
        }
        default: {
            break;
        }
    }
}

static int ch34x_control(
    struct model_serial *serial,
    const struct model_setup *setup,
    uint8_t *data,
    size_t length,
    size_t *actual
) {
    struct model_serial_port *p = &serial->ports[0];
    bool ch343 = serial->chip == MODEL_SERIAL_CH343;
    uint8_t reg1 = (uint8_t)setup->value;
    uint8_t reg2 = (uint8_t)(setup->value >> 8);
    uint8_t val1 = (uint8_t)setup->index;
    uint8_t val2 = (uint8_t)(setup->index >> 8);

    if (setup->request_type == VENDOR_IN) {
        switch (setup->request) {
            case CH_GET_VERSION: {
                uint8_t version[] = { serial->ch_version, 0 };
                *actual = give(data, length, version, sizeof(version));
                return TENDRIL_OK;
            }
            case CH_READ_REG: {
                if (ch343) {
                    return TENDRIL_ERR_STALL;
                }
                uint8_t regs[] = { serial->regs[reg1], serial->regs[reg2] };
                *actual = give(data, length, regs, sizeof(regs));
                return TENDRIL_OK;
            }
            default: {
                return TENDRIL_ERR_STALL;
            }
        }
    }
    if (setup->request_type != VENDOR_OUT) {
        return TENDRIL_ERR_STALL;
    }
    switch (setup->request) {
        case CH_WRITE_REG: {
            if (ch343) {
                return TENDRIL_ERR_STALL;
            }
            ch_write(serial, reg1, val1);
            ch_write(serial, reg2, val2);
            if (reg1 == CH_REG_PRE || reg2 == CH_REG_PRE || reg1 == CH_REG_DIV
             || reg2 == CH_REG_DIV) {
                set_baud(p, ch_baud(serial, serial->regs[CH_REG_PRE], serial->regs[CH_REG_DIV]));
            }
            return TENDRIL_OK;
        }
        case CH343_WRITE_REG: {
            if (!ch343) {
                return TENDRIL_ERR_STALL;
            }
            // The break, held unless bit 4 asks for none.
            if ((reg1 & 0x80) != 0) {
                p->brk = (reg1 & 0x10) == 0;
            }
            return TENDRIL_OK;
        }
        case CH_RESET: {
            // Without arguments a reset; with them, the line control in the
            // high byte of wValue and the prescaler and factor in wIndex.
            if (setup->value == 0 && setup->index == 0) {
                return TENDRIL_OK;
            }
            ch_framing(serial, reg2);
            set_baud(p, ch_baud(serial, val1, val2));
            return TENDRIL_OK;
        }
        case CH_SET_DTRRTS: {
            uint16_t on = (uint16_t)~setup->value;
            if (!ch343 && serial->ch_version < 0x20) {
                fail(serial, "SET_DTRRTS to a chip older than 20h");
                return TENDRIL_ERR_STALL;
            }
            if (!ch343) {
                on &= 0xff;
            }
            p->dtr = (on & 0x20) != 0;
            p->rts = (on & 0x40) != 0;
            if (ch343) {
                p->line.rtscts = (on & 0x80) != 0;
            }
            return TENDRIL_OK;
        }
        default: {
            return TENDRIL_ERR_STALL;
        }
    }
}

// Silicon Labs CP210x (AN571 revision 0.4)

static uint8_t cp_modem_status(const struct model_serial_port *p) {
    uint8_t m = 0;
    if (p->dtr) {
        m |= 0x01;
    }
    if (p->rts) {
        m |= 0x02;
    }
    if ((p->lines & TENDRIL_SERIAL_CTS) != 0) {
        m |= 0x10;
    }
    if ((p->lines & TENDRIL_SERIAL_DSR) != 0) {
        m |= 0x20;
    }
    if ((p->lines & TENDRIL_SERIAL_RI) != 0) {
        m |= 0x40;
    }
    if ((p->lines & TENDRIL_SERIAL_DCD) != 0) {
        m |= 0x80;
    }
    return m;
}

static int cp210x_in(
    struct model_serial_port *p,
    const struct model_setup *setup,
    uint8_t *data,
    size_t length,
    size_t *actual
) {
    switch (setup->request) {
        case CP_GET_MDMSTS: {
            // Each read takes the next change queued.
            if (p->event_count != 0) {
                p->lines = p->events[p->event_head].bits & LINE_STATES;
                p->event_head = (p->event_head + 1) % MODEL_SERIAL_EVENTS;
                p->event_count--;
            }
            uint8_t m = cp_modem_status(p);
            *actual = give(data, length, &m, 1);
            return TENDRIL_OK;
        }
        case CP_GET_LINE_CTL: {
            uint8_t ctl[] = {
                (uint8_t)(p->line.stop_bits | p->line.parity << 4), p->line.data_bits
            };
            *actual = give(data, length, ctl, sizeof(ctl));
            return TENDRIL_OK;
        }
        case CP_GET_BAUDRATE: {
            uint8_t rate[4];
            put32(rate, p->line.baud);
            *actual = give(data, length, rate, sizeof(rate));
            return TENDRIL_OK;
        }
        default: {
            return TENDRIL_ERR_STALL;
        }
    }
}

static int cp210x_control(
    struct model_serial *serial,
    const struct model_setup *setup,
    uint8_t *data,
    size_t length,
    size_t *actual
) {
    if (setup->request_type != VENDOR_IFACE_OUT && setup->request_type != VENDOR_IFACE_IN) {
        return TENDRIL_ERR_STALL;
    }
    if (setup->index >= serial->num_ports) {
        fail(serial, "a CP210x request to an interface the chip lacks");
        return TENDRIL_ERR_STALL;
    }
    struct model_serial_port *p = &serial->ports[setup->index];
    if (setup->request_type == VENDOR_IFACE_IN) {
        return cp210x_in(p, setup, data, length, actual);
    }
    switch (setup->request) {
        case CP_IFC_ENABLE: {
            p->enabled = (setup->value & 1) != 0;
            return TENDRIL_OK;
        }
        case CP_SET_BAUDRATE: {
            if (length != 4) {
                fail(serial, "SET_BAUDRATE without its 4 bytes");
                return TENDRIL_ERR_STALL;
            }
            set_baud(p, get32(data));
            return TENDRIL_OK;
        }
        case CP_SET_LINE_CTL: {
            set_framing(
                serial, p, (uint8_t)(setup->value >> 8), (uint8_t)((setup->value >> 4) & 0xf),
                (uint8_t)(setup->value & 0xf)
            );
            return TENDRIL_OK;
        }
        case CP_SET_FLOW: {
            if (length != 16) {
                fail(serial, "SET_FLOW without its 16 bytes");
                return TENDRIL_ERR_STALL;
            }
            // AN571 revision 0.4, table 9: ulControlHandshake, with the DTR
            // mask in bits 0 and 1 and the CTS handshake in bit 3, and
            // ulFlowReplace, with the RTS mask in bits 6 and 7.
            uint32_t handshake = get32(data);
            uint32_t replace = get32(data + 4);
            if ((serial->flags & MODEL_SERIAL_CP2102N_A01) != 0) {
                replace = (replace & ~(uint32_t)0xff) | data[8];
            }
            uint32_t rts = (replace >> 6) & 3;
            bool cts = (handshake & 0x08) != 0;
            if (cts != (rts == 2)) {
                fail(serial, "the RTS and CTS handshakes set apart");
            }
            p->dtr = (handshake & 3) == 1;
            p->rts = rts == 1;
            p->line.rtscts = cts && rts == 2;
            return TENDRIL_OK;
        }
        case CP_SET_MHS: {
            if ((setup->value & 0x0100) != 0) {
                p->dtr = (setup->value & 0x01) != 0;
            }
            if ((setup->value & 0x0200) != 0) {
                if (p->line.rtscts) {
                    fail(serial, "RTS set by hand under its handshake");
                }
                p->rts = (setup->value & 0x02) != 0;
            }
            return TENDRIL_OK;
        }
        case CP_SET_BREAK: {
            p->brk = setup->value != 0;
            return TENDRIL_OK;
        }
        default: {
            return TENDRIL_ERR_STALL;
        }
    }
}

// Requests and faults

static bool same_setup(const struct model_setup *a, const struct model_setup *b) {
    return a->request_type == b->request_type && a->request == b->request && a->value == b->value
        && a->index == b->index && a->length == b->length;
}

static bool fault_takes(const struct model_serial_fault *f) {
    return f->hits > f->skip && (f->count == 0 || f->hits <= f->skip + f->count);
}

// The fault that takes a control request, counting it among the hits of each
// that matches it. A standard request matches only a fault of its type.
static struct model_serial_fault *control_fault(
    struct model_serial *serial,
    const struct model_setup *setup
) {
    bool standard = (setup->request_type & TENDRIL_TYPE_MASK) == TENDRIL_TYPE_STANDARD;
    for (size_t i = 0; i < serial->num_faults; i++) {
        struct model_serial_fault *f = &serial->faults[i];
        if (f->endpoint != 0
         || f->request != setup->request
         || (standard && f->type == ANY)
         || (f->type != ANY && f->type != setup->request_type)
         || (f->value != ANY && f->value != setup->value)
         || (f->index != ANY && f->index != setup->index)) {
            continue;
        }
        f->hits++;
        if (fault_takes(f)) {
            return f;
        }
    }
    return NULL;
}

// The fault that takes a transfer on `address`. One that holds transfers does
// so from the first after those it lets through, for its time.
static struct model_serial_fault *endpoint_fault(struct model_serial *serial, uint8_t address) {
    uint64_t now = glue_time();
    for (size_t i = 0; i < serial->num_faults; i++) {
        struct model_serial_fault *f = &serial->faults[i];
        if (f->endpoint != address) {
            continue;
        }
        if (f->status != MODEL_PENDING) {
            f->hits++;
            if (fault_takes(f)) {
                return f;
            }
            continue;
        }
        if (!f->holding) {
            f->hits++;
            if (f->hits <= f->skip) {
                continue;
            }
            f->holding = true;
            f->hold_start = now;
        }
        if (f->hold_ms == 0 || now < f->hold_start + f->hold_ms * 1000000) {
            return f;
        }
    }
    return NULL;
}

static size_t log_request(
    struct model_serial *serial,
    const struct model_setup *setup,
    const uint8_t *data,
    size_t length
) {
    serial->requests++;
    if (serial->log_count == MODEL_SERIAL_LOG) {
        return NONE;
    }
    size_t i = serial->log_count++;
    struct model_serial_request *r = &serial->log[i];
    memset(r, 0, sizeof(struct model_serial_request));
    r->setup = *setup;
    if (data != NULL) {
        give(r->data, sizeof(r->data), data, length);
        r->size = length;
    }
    return i;
}

static int dispatch(
    struct model_serial *serial,
    const struct model_setup *setup,
    uint8_t *data,
    size_t length,
    size_t *actual
) {
    switch (serial->kind) {
        case TENDRIL_SERIAL_ACM: {
            return acm_control(serial, setup, data, length, actual);
        }
        case TENDRIL_SERIAL_FTDI: {
            return ftdi_control(serial, setup, data, length, actual);
        }
        case TENDRIL_SERIAL_PL2303: {
            return pl2303_control(serial, setup, data, length, actual);
        }
        case TENDRIL_SERIAL_CH34X: {
            return ch34x_control(serial, setup, data, length, actual);
        }
        default: {
            return cp210x_control(serial, setup, data, length, actual);
        }
    }
}

static int serial_control(
    struct model_device *model,
    const struct model_setup *setup,
    uint8_t *data,
    size_t length,
    size_t *actual
) {
    struct model_serial *serial = model->ctx;
    bool in = (setup->request_type & TENDRIL_DIR_IN) != 0;
    size_t limit = length;
    size_t entry;

    if ((setup->request_type & TENDRIL_TYPE_MASK) == TENDRIL_TYPE_STANDARD) {
        struct model_serial_fault *f = control_fault(serial, setup);
        return f != NULL ? f->status : TENDRIL_ERR_STALL;
    }
    if (serial->held && same_setup(&serial->held_setup, setup)) {
        // Asked again while held.
        if (serial->held_ms == 0 || glue_time() < serial->held_since + serial->held_ms * 1000000) {
            return MODEL_PENDING;
        }
        serial->held = false;
        entry = serial->held_entry;
        if (serial->held_then != TENDRIL_OK) {
            if (entry != NONE) {
                serial->log[entry].status = serial->held_then;
            }
            return serial->held_then;
        }
    } else {
        serial->held = false;
        entry = log_request(serial, setup, in ? NULL : data, length);
        struct model_serial_fault *f = control_fault(serial, setup);
        if (f != NULL && f->status == MODEL_PENDING) {
            serial->held = true;
            serial->held_setup = *setup;
            serial->held_since = glue_time();
            serial->held_ms = f->hold_ms;
            serial->held_then = f->then;
            serial->held_entry = entry;
        }
        if (f != NULL && f->status != TENDRIL_OK) {
            if (entry != NONE) {
                serial->log[entry].status = f->status;
            }
            return f->status;
        }
        if (f != NULL) {
            limit = min_size(length, f->length);
        }
    }
    int st = dispatch(serial, setup, data, length, actual);
    if (in) {
        *actual = min_size(*actual, limit);
    }
    if (entry != NONE) {
        struct model_serial_request *r = &serial->log[entry];
        r->status = st;
        if (in) {
            give(r->data, sizeof(r->data), data, *actual);
            r->size = *actual;
        }
    }
    return st;
}

// Transfers

static void take(struct model_serial_port *p, uint8_t *out, size_t n) {
    for (size_t i = 0; i < n; i++) {
        out[i] = p->rx[p->rx_head];
        p->rx_head = (p->rx_head + 1) % MODEL_SERIAL_RX;
    }
    p->rx_count -= n;
    p->rx_taken += n;
}

static bool event_due(const struct model_serial_port *p) {
    return p->event_count != 0 && p->events[p->event_head].at <= p->rx_taken;
}

// Packets of the transfer's room or the endpoint's size, each with the two
// status bytes first, the change due if any, until a short one, which a status
// packet of its own makes after full ones.
static int ftdi_in(
    struct model_serial *serial,
    struct model_serial_port *p,
    uint8_t *data,
    size_t length,
    size_t *actual
) {
    size_t mps = serial->bulk_packet;
    size_t pos = 0;

    if (p->rx_count == 0 && !event_due(p) && p->lines == p->lines_sent) {
        return MODEL_PENDING;
    }
    while (length - pos >= 2) {
        uint32_t bits = p->lines;
        if (event_due(p)) {
            bits = p->events[p->event_head].bits;
            p->event_head = (p->event_head + 1) % MODEL_SERIAL_EVENTS;
            p->event_count--;
            p->lines = bits & LINE_STATES;
        }
        p->lines_sent = p->lines;
        // The data up to the next change, which starts a packet of its own.
        size_t avail = p->rx_count;
        if (p->event_count != 0) {
            size_t at = p->events[p->event_head].at;
            avail = at > p->rx_taken ? min_size(avail, at - p->rx_taken) : 0;
        }
        size_t n = min_size(avail, min_size(mps, length - pos) - 2);
        data[pos] = ftdi_modem(bits);
        data[pos + 1] = ftdi_line(bits);
        take(p, data + pos + 2, n);
        pos += 2 + n;
        if (2 + n < mps) {
            break;
        }
    }
    *actual = pos;
    return TENDRIL_OK;
}

// A transfer of `length` bytes cut to `limit`, which takes what a short packet
// ends. One ending inside a packet babbles where more comes.
static int bulk_in(
    struct model_serial *serial,
    struct model_serial_port *p,
    uint8_t *data,
    size_t length,
    size_t limit,
    size_t *actual
) {
    bool cut = limit < length;
    if (length % serial->bulk_packet != 0) {
        fail(serial, "a bulk IN transfer that ends inside a packet");
    }
    if (serial->kind == TENDRIL_SERIAL_FTDI && !p->rx_raw) {
        return ftdi_in(serial, p, data, limit, actual);
    }
    size_t avail = p->rx_count;
    if (p->rx_chunk != 0) {
        avail = min_size(avail, p->rx_chunk);
    }
    if (!cut && length % serial->bulk_packet != 0 && avail > length) {
        return TENDRIL_ERR_BABBLE;
    }
    size_t n = min_size(avail, limit);
    if (n == 0 && !cut) {
        return MODEL_PENDING;
    }
    take(p, data, n);
    *actual = n;
    return TENDRIL_OK;
}

static int bulk_out(
    struct model_serial *serial,
    struct model_serial_port *p,
    const uint8_t *data,
    size_t length,
    size_t *actual
) {
    if (serial->kind == TENDRIL_SERIAL_CP210X && !p->enabled) {
        fail(serial, "data written to a CP210x interface not enabled");
    }
    size_t n = min_size(length, MODEL_SERIAL_TX - p->tx_count);
    memcpy(p->tx + p->tx_count, data, n);
    p->tx_count += n;
    p->tx_total += length;
    p->writes++;
    *actual = length;
    return TENDRIL_OK;
}

static int interrupt_in(
    struct model_serial *serial,
    struct model_serial_port *p,
    uint8_t *data,
    size_t length,
    size_t *actual
) {
    if (p->packet_count == 0) {
        return MODEL_PENDING;
    }
    size_t i = p->packet_head;
    p->packet_head = (i + 1) % MODEL_SERIAL_PACKETS;
    p->packet_count--;
    if (p->packet_sizes[i] > length) {
        fail(serial, "an interrupt packet larger than the transfer");
        return TENDRIL_ERR_BABBLE;
    }
    *actual = give(data, length, p->packets[i], p->packet_sizes[i]);
    return TENDRIL_OK;
}

static int serial_transfer(
    struct model_device *model,
    uint8_t address,
    uint16_t stream,
    uint8_t *data,
    size_t length,
    size_t *actual
) {
    struct model_serial *serial = model->ctx;
    size_t limit = length;

    (void)stream;
    struct model_serial_fault *f = endpoint_fault(serial, address);
    if (f != NULL && f->status != TENDRIL_OK) {
        return f->status;
    }
    if (f != NULL) {
        limit = min_size(length, f->length);
    }
    for (size_t i = 0; i < serial->num_ports; i++) {
        struct model_serial_port *p = &serial->ports[i];
        if (address == p->in_ep) {
            return bulk_in(serial, p, data, length, limit, actual);
        }
        if (address == p->out_ep && address != 0) {
            return bulk_out(serial, p, data, limit, actual);
        }
        if (address == p->intr_ep && address != 0) {
            return interrupt_in(serial, p, data, limit, actual);
        }
    }
    fail(serial, "a transfer on an endpoint the chip lacks");
    return TENDRIL_ERR_STALL;
}

static void serial_reset(struct model_device *model) {
    reset_state(model->ctx);
}

static const struct model_ops serial_ops = { serial_control, serial_transfer, serial_reset };

void model_serial_init(struct model_serial *serial, int chip, uint32_t flags, int speed) {
    const struct chip *c = &chips[0];
    for (size_t i = 0; i < sizeof(chips) / sizeof(struct chip); i++) {
        if (chips[i].chip == chip) {
            c = &chips[i];
        }
    }
    memset(serial, 0, sizeof(struct model_serial));
    serial->chip = c->chip;
    serial->kind = kind_of(c->chip);
    serial->flags = flags;
    serial->num_ports = c->num_ports;
    serial->indexed = c->indexed;
    serial->fast = c->fast;
    serial->held_entry = NONE;
    serial->ch_version = c->chip == MODEL_SERIAL_CH340 ? 0x27 : 0x30;

    serial->bulk_packet = 64;
    if (speed == TENDRIL_SPEED_HIGH) {
        serial->bulk_packet = 512;
    } else if (c->chip == MODEL_SERIAL_CH340 || c->chip == MODEL_SERIAL_CH341) {
        serial->bulk_packet = 32;
    }
    switch (serial->kind) {
        case TENDRIL_SERIAL_ACM: {
            serial->intr_packet = (flags & MODEL_SERIAL_NOTIFY_8) != 0 ? 8 : 16;
            break;
        }
        case TENDRIL_SERIAL_CH34X: {
            serial->intr_packet = c->chip == MODEL_SERIAL_CH343 ? 10 : 8;
            break;
        }
        default: {
            serial->intr_packet = 10;
            break;
        }
    }

    uint16_t bcd_usb = 0x0200;
    if (c->chip == MODEL_SERIAL_PL2303 || c->chip == MODEL_SERIAL_PL2303_HX
     || c->chip == MODEL_SERIAL_PL2303_HXD) {
        bcd_usb = 0x0110;
    }
    uint8_t class_code = serial->kind == TENDRIL_SERIAL_ACM ? TENDRIL_CLASS_CDC : 0;
    uint8_t packet0 = c->chip == MODEL_SERIAL_PL2303 ? 8 : 64;
    uint8_t device[] = {
        18, TENDRIL_DT_DEVICE, 0, 0, class_code, 0, 0, packet0, 0, 0, 0, 0, 0, 0, 1, 2, 3, 1
    };
    device[2] = (uint8_t)bcd_usb;
    device[3] = (uint8_t)(bcd_usb >> 8);
    memcpy(serial->device_desc, device, sizeof(device));
    model_serial_set_ids(serial, c->vendor, c->product, c->bcd_device);
    serial->strings[0] = "Tendril";
    serial->strings[1] = "Serial adapter";
    serial->strings[2] = "0001";
    build_config(serial, speed);
    serial->configs[0] = serial->config;

    serial->device.ops = &serial_ops;
    serial->device.ctx = serial;
    serial->device.speed = speed;
    serial->device.device = serial->device_desc;
    serial->device.configs = serial->configs;
    serial->device.num_configs = 1;
    serial->device.strings = serial->strings;
    serial->device.num_strings = 3;
    reset_state(serial);
}

void model_serial_set_ids(
    struct model_serial *serial,
    uint16_t vendor,
    uint16_t product,
    uint16_t bcd_device
) {
    serial->device_desc[8] = (uint8_t)vendor;
    serial->device_desc[9] = (uint8_t)(vendor >> 8);
    serial->device_desc[10] = (uint8_t)product;
    serial->device_desc[11] = (uint8_t)(product >> 8);
    serial->device_desc[12] = (uint8_t)bcd_device;
    serial->device_desc[13] = (uint8_t)(bcd_device >> 8);
}

void model_serial_set_extra(struct model_serial *serial, uint8_t class_code, uint8_t subclass) {
    for (size_t i = 0; i < serial->num_extra; i++) {
        uint8_t *d = serial->config + serial->extra_desc[i];
        d[5] = class_code;
        d[6] = subclass;
    }
}

void model_serial_set_class(
    struct model_serial *serial,
    uint8_t class_code,
    uint8_t subclass,
    uint8_t protocol
) {
    uint8_t *d = serial->config + serial->control_desc;
    d[5] = class_code;
    d[6] = subclass;
    d[7] = protocol;
}

void model_serial_receive(struct model_serial *serial, size_t port, const void *data, size_t len) {
    if (port >= MODEL_SERIAL_PORTS) {
        return;
    }
    struct model_serial_port *p = &serial->ports[port];
    const uint8_t *bytes = data;
    for (size_t i = 0; i < len && p->rx_count < MODEL_SERIAL_RX; i++) {
        p->rx[(p->rx_head + p->rx_count) % MODEL_SERIAL_RX] = bytes[i];
        p->rx_count++;
        p->rx_queued++;
    }
}

static void push_packet(struct model_serial_port *p, const uint8_t *data, size_t size) {
    if (p->packet_count == MODEL_SERIAL_PACKETS) {
        return;
    }
    size_t i = (p->packet_head + p->packet_count) % MODEL_SERIAL_PACKETS;
    p->packet_sizes[i] = give(p->packets[i], MODEL_SERIAL_PACKET, data, size);
    p->packet_count++;
}

void model_serial_status(struct model_serial *serial, size_t port, uint32_t bits) {
    if (port >= MODEL_SERIAL_PORTS) {
        return;
    }
    struct model_serial_port *p = &serial->ports[port];
    switch (serial->kind) {
        case TENDRIL_SERIAL_ACM: {
            // SerialState, in packets of the endpoint's size.
            uint8_t n[] = {
                CLASS_IN, CDC_SERIAL_STATE, 0, 0, serial->control_interface, 0, 2, 0,
                cdc_state(bits), 0
            };
            for (size_t off = 0; off < sizeof(n); off += serial->intr_packet) {
                push_packet(p, n + off, min_size(serial->intr_packet, sizeof(n) - off));
            }
            break;
        }
        case TENDRIL_SERIAL_PL2303: {
            // SerialState's layout, with CTS in bit 7.
            uint8_t state = cdc_state(bits);
            if ((bits & TENDRIL_SERIAL_CTS) != 0) {
                state |= 0x80;
            }
            uint8_t n[] = { CLASS_IN, CDC_SERIAL_STATE, 0, 0, 0, 0, 2, 0, state, 0 };
            push_packet(p, n, sizeof(n));
            break;
        }
        case TENDRIL_SERIAL_CH34X: {
            // Active-low CTS, DSR, RI, and DCD in the low bits of the third
            // byte, or of the last on the CH343.
            uint8_t s = 0;
            if ((bits & TENDRIL_SERIAL_CTS) != 0) {
                s |= 0x01;
            }
            if ((bits & TENDRIL_SERIAL_DSR) != 0) {
                s |= 0x02;
            }
            if ((bits & TENDRIL_SERIAL_RI) != 0) {
                s |= 0x04;
            }
            if ((bits & TENDRIL_SERIAL_DCD) != 0) {
                s |= 0x08;
            }
            uint8_t n[4] = { 0 };
            n[serial->chip == MODEL_SERIAL_CH343 ? 3 : 2] = (uint8_t)~s;
            push_packet(p, n, sizeof(n));
            break;
        }
        default: {
            if (p->event_count == MODEL_SERIAL_EVENTS) {
                return;
            }
            size_t i = (p->event_head + p->event_count) % MODEL_SERIAL_EVENTS;
            p->events[i].bits = bits;
            p->events[i].at = p->rx_queued;
            p->event_count++;
            break;
        }
    }
}

void model_serial_packet(
    struct model_serial *serial,
    size_t port,
    const uint8_t *data,
    size_t size
) {
    if (port < MODEL_SERIAL_PORTS) {
        push_packet(&serial->ports[port], data, size);
    }
}

static struct model_serial_fault *add_fault(struct model_serial *serial, int status) {
    struct model_serial_fault *f = &serial->spare;
    if (serial->num_faults < MODEL_SERIAL_FAULTS) {
        f = &serial->faults[serial->num_faults++];
    }
    memset(f, 0, sizeof(struct model_serial_fault));
    f->type = ANY;
    f->value = ANY;
    f->index = ANY;
    f->status = status;
    return f;
}

struct model_serial_fault *model_serial_fault_request(
    struct model_serial *serial,
    uint8_t request,
    int status
) {
    struct model_serial_fault *f = add_fault(serial, status);
    f->request = request;
    return f;
}

struct model_serial_fault *model_serial_fault_endpoint(
    struct model_serial *serial,
    uint8_t endpoint,
    int status
) {
    struct model_serial_fault *f = add_fault(serial, status);
    f->endpoint = endpoint;
    return f;
}

void model_serial_clear_faults(struct model_serial *serial) {
    serial->num_faults = 0;
    serial->held = false;
}

void model_serial_clear_log(struct model_serial *serial) {
    serial->log_count = 0;
    serial->requests = 0;
    serial->held_entry = NONE;
}

const struct model_serial_request *model_serial_next(
    const struct model_serial *serial,
    uint8_t request,
    size_t *from
) {
    for (size_t i = *from; i < serial->log_count; i++) {
        if (serial->log[i].setup.request == request) {
            *from = i + 1;
            return &serial->log[i];
        }
    }
    *from = serial->log_count;
    return NULL;
}

size_t model_serial_count(const struct model_serial *serial, uint8_t request) {
    size_t n = 0;
    for (size_t i = 0; i < serial->log_count; i++) {
        if (serial->log[i].setup.request == request) {
            n++;
        }
    }
    return n;
}
