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
#include <tendril/spec.h>
#include <tendril/tendril.h>
#include <host/model_net.h>
#include <host/glue.h>
#include <host/model.h>

#define EP_BULK_IN 0x81
#define EP_BULK_OUT 0x02
#define EP_INTR 0x83
// The second function's.
#define EP2_BULK_IN 0x84
#define EP2_BULK_OUT 0x05
#define EP2_INTR 0x86

#define SERIAL_INDEX 2
#define MAC_INDEX2 3
#define NS_PER_MS ((uint64_t)1000000)

// CDC 1.2, 4.3 and 5.2.3
#define CDC_SUBCLASS_ECM 0x06
#define CDC_SUBCLASS_MDLM 0x0a
#define CDC_SUBCLASS_NCM 0x0d
#define CDC_HEADER 0x00
#define CDC_CALL_MGMT 0x01
#define CDC_ACM 0x02
#define CDC_UNION 0x06
#define CDC_ETHERNET 0x0f
#define CDC_MDLM 0x12
#define CDC_NCM 0x1a

// CDC 1.2, 6.3
#define NOTIFY_TYPE 0xa1
#define NOTIFY_NETWORK_CONNECTION 0x00
#define NOTIFY_RESPONSE_AVAILABLE 0x01
#define NOTIFY_SPEED_CHANGE 0x2a

// CDC NCM 1.1 Errata 1, 3
#define NTH16_SIGNATURE ((uint32_t)0x484d434e)
#define NTH32_SIGNATURE ((uint32_t)0x686d636e)
#define NDP16_SIGNATURE ((uint32_t)0x304d434e)
#define NDP16_SIGNATURE_CRC ((uint32_t)0x314d434e)
#define NDP32_SIGNATURE ((uint32_t)0x306d636e)
#define NDP32_SIGNATURE_CRC ((uint32_t)0x316d636e)
#define NTH16_LEN 12
#define NTH32_LEN 16
#define NDP16_HEADER_LEN 8
#define NDP32_HEADER_LEN 16
#define NDP16_MIN_LEN 16
#define NTB16_MAX_SIZE 65535
#define NTB_MIN_INPUT_SIZE 2048
#define NTB_MAX_GROUP 32
#define NTB_EMPTY_NDPS 8
#define NTB_MAX_NDPS (NTB_EMPTY_NDPS + 2)
#define NTB_MAX_HOPS 8

// [MS-RNDIS] v20130118, 2.2
#define RNDIS_PACKET_HEADER_LEN 44
#define RNDIS_DATA_OFFSET 36
#define RNDIS_INIT_CMPLT_LEN 52
#define RNDIS_QUERY_CMPLT_LEN 24
#define RNDIS_SET_CMPLT_LEN 16
#define RNDIS_INDICATE_LEN 20
#define RNDIS_RX_PAD 20
#define RNDIS_RX_ALIGN 8

#define ETH_HEADER_LEN 14
#define CRC_LEN 4
#define MAC_LEN 6

static uint16_t get_le16(const uint8_t *p) {
    return (uint16_t)(p[0] | p[1] << 8);
}

static uint32_t get_le32(const uint8_t *p) {
    return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

static void put_le16(uint8_t *p, size_t v) {
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
}

static void put_le32(uint8_t *p, size_t v) {
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
    p[2] = (uint8_t)(v >> 16);
    p[3] = (uint8_t)(v >> 24);
}

static size_t min_size(size_t a, size_t b) {
    return a < b ? a : b;
}

static size_t align_to(size_t value, size_t align) {
    return (value + align - 1) / align * align;
}

static size_t give(uint8_t *data, size_t length, const void *from, size_t size) {
    size_t n = min_size(size, length);
    if (n != 0) {
        memcpy(data, from, n);
    }
    return n;
}

// IEEE 802.3: reflected polynomial 0xedb88320, preset to all ones, result
// complemented.
static uint32_t ether_crc(const uint8_t *data, size_t len) {
    uint32_t crc = (uint32_t)0xffffffff;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (size_t bit = 0; bit < 8; bit++) {
            if ((crc & 1) != 0) {
                crc = crc >> 1 ^ (uint32_t)0xedb88320;
            } else {
                crc >>= 1;
            }
        }
    }
    return ~crc;
}

static bool power_of_two(size_t v) {
    return v != 0 && (v & (v - 1)) == 0;
}

static bool single(const struct model_net *net) {
    return net->kind != MODEL_NET_RNDIS && (net->layout & MODEL_NET_SINGLE) != 0;
}

static uint8_t data_interface(const struct model_net *net) {
    return single(net) ? net->comm_number : net->data_iface;
}

static size_t bulk_packet(const struct model_net *net) {
    return net->device.speed == TENDRIL_SPEED_HIGH ? 512 : 64;
}

// Descriptors

struct builder {
    uint8_t *data;
    size_t size;
};

static void put(struct builder *b, const uint8_t *bytes, size_t n) {
    if (b->size + n <= MODEL_NET_CONFIG) {
        memcpy(b->data + b->size, bytes, n);
        b->size += n;
    }
}

static void put_interface(
    struct builder *b,
    uint8_t number,
    uint8_t alt,
    uint8_t endpoints,
    const uint8_t class_codes[static 3]
) {
    uint8_t d[] = {
        9, TENDRIL_DT_INTERFACE, number, alt, endpoints, class_codes[0], class_codes[1],
        class_codes[2], 0
    };
    put(b, d, sizeof(d));
}

static void put_endpoint(struct builder *b, uint8_t address, uint8_t type, size_t packet) {
    uint8_t d[] = {
        7, TENDRIL_DT_ENDPOINT, address, type, (uint8_t)packet, (uint8_t)(packet >> 8), 0
    };
    put(b, d, sizeof(d));
}

// An interrupt endpoint served every millisecond: 2^(4 - 1) microframes at
// high speed, 1 frame at full speed (USB 2.0, 9.6.6).
static void put_interrupt(struct model_net *net, struct builder *b, uint8_t address) {
    uint8_t d[] = {
        7, TENDRIL_DT_ENDPOINT, address, TENDRIL_ENDPOINT_XFER_INT, net->intr_packet, 0, 1
    };
    if (net->device.speed == TENDRIL_SPEED_HIGH) {
        d[6] = 4;
    }
    put(b, d, sizeof(d));
}

static void put_cs(struct builder *b, uint8_t subtype, uint8_t first, uint8_t second) {
    uint8_t d[] = { 5, TENDRIL_DT_CS_INTERFACE, subtype, first, second };
    if (subtype == CDC_ACM) {
        d[0] = 4;
    }
    put(b, d, d[0]);
}

// CDC ECM 1.2, 5.4, Table 3
static void put_ethernet(struct model_net *net, struct builder *b) {
    uint8_t d[13] = { 13, TENDRIL_DT_CS_INTERFACE, CDC_ETHERNET, net->mac_index };
    put_le16(d + 8, net->max_segment);
    put_le16(d + 10, net->mc_filters);
    put(b, d, sizeof(d));
}

static void put_bulk_pair(struct model_net *net, struct builder *b) {
    uint8_t in = (net->layout & MODEL_NET_EP_ZERO) != 0 ? 0x80 : EP_BULK_IN;
    uint8_t out = (net->layout & MODEL_NET_EP_ZERO_OUT) != 0 ? 0x00 : EP_BULK_OUT;
    if ((net->layout & MODEL_NET_ODD_DESCS) != 0) {
        static const uint8_t short_endpoint[] = {
            6, TENDRIL_DT_ENDPOINT, 0x87, TENDRIL_ENDPOINT_XFER_BULK, 0x00, 0x02
        };
        put(b, short_endpoint, sizeof(short_endpoint));
    }
    put_endpoint(b, in, TENDRIL_ENDPOINT_XFER_BULK, bulk_packet(net));
    if ((net->layout & MODEL_NET_NO_BULK) == 0) {
        put_endpoint(b, out, TENDRIL_ENDPOINT_XFER_BULK, bulk_packet(net));
    }
}

// What ODD_DESCS puts among a communications interface's descriptors, before
// the real ones, and to end them.
static void put_odd_head(struct model_net *net, struct builder *b) {
    static const uint8_t short_union[] = { 4, TENDRIL_DT_CS_INTERFACE, CDC_UNION, 0 };
    static const uint8_t short_ethernet[12] = { 12, TENDRIL_DT_CS_INTERFACE, CDC_ETHERNET };
    static const uint8_t short_ncm[] = { 5, TENDRIL_DT_CS_INTERFACE, CDC_NCM, 0x00, 0x01 };
    if ((net->layout & MODEL_NET_ODD_DESCS) == 0) {
        return;
    }
    put(b, short_union, sizeof(short_union));
    put(b, short_ethernet, sizeof(short_ethernet));
    put(b, short_ncm, sizeof(short_ncm));
}

static void put_odd_tail(struct model_net *net, struct builder *b) {
    static const uint8_t tail[] = { 2, TENDRIL_DT_CS_INTERFACE };
    if ((net->layout & MODEL_NET_ODD_DESCS) != 0) {
        put(b, tail, sizeof(tail));
    }
}

static void put_data_interface(struct model_net *net, struct builder *b) {
    uint8_t codes[] = { TENDRIL_CLASS_CDC_DATA, 0, 0 };
    uint8_t endpoints = (net->layout & MODEL_NET_NO_BULK) != 0 ? 1 : 2;
    if (net->kind == MODEL_NET_NCM) {
        // Network Transfer Block
        codes[2] = 0x01;
    }
    bool rndis_alt0 = net->kind == MODEL_NET_RNDIS && (net->layout & MODEL_NET_DATA_ALT1) == 0;
    if (rndis_alt0 || (net->layout & MODEL_NET_DATA_ALT0) != 0) {
        put_interface(b, net->data_iface, 0, endpoints, codes);
    } else {
        put_interface(b, net->data_iface, 0, 0, codes);
        put_interface(b, net->data_iface, 1, endpoints, codes);
    }
    put_bulk_pair(net, b);
}

static void put_cdc_functions(struct model_net *net, struct builder *b, const uint8_t *codes) {
    uint32_t layout = net->layout;
    bool intr = (layout & MODEL_NET_NO_INTERRUPT) == 0;
    uint8_t endpoints = intr ? 1 : 0;
    if (single(net)) {
        endpoints = (uint8_t)(endpoints + 2);
    }
    put_interface(b, net->comm_number, 0, endpoints, codes);
    put_cs(b, CDC_HEADER, 0x10, 0x01);
    put_odd_head(net, b);
    if ((layout & MODEL_NET_MDLM) != 0) {
        static const uint8_t mdlm[] = {
            21, TENDRIL_DT_CS_INTERFACE, CDC_MDLM, 0x00, 0x01, 0x5d, 0x34, 0xcf, 0x66, 0x11, 0x18,
            0x11, 0xd6, 0xa2, 0x1a, 0x00, 0x01, 0x02, 0xca, 0x9a, 0x7f
        };
        put(b, mdlm, sizeof(mdlm));
    }
    if (!single(net) && (layout & MODEL_NET_NO_UNION_DESC) == 0) {
        put_cs(b, CDC_UNION, 0, net->data_number);
    }
    if ((layout & (MODEL_NET_NO_ETH_DESC | MODEL_NET_ETH_ELSEWHERE)) == 0) {
        put_ethernet(net, b);
    }
    if (net->kind == MODEL_NET_NCM) {
        uint8_t ncm[] = { 6, TENDRIL_DT_CS_INTERFACE, CDC_NCM, 0x00, 0x01, net->ncm_caps };
        put(b, ncm, sizeof(ncm));
    }
    if (intr) {
        put_interrupt(net, b, EP_INTR);
    }
    if (single(net)) {
        put_bulk_pair(net, b);
    } else {
        put_odd_tail(net, b);
        put_data_interface(net, b);
    }
    if ((layout & MODEL_NET_ETH_ELSEWHERE) != 0) {
        put_ethernet(net, b);
    }
}

static void put_rndis_functions(struct model_net *net, struct builder *b) {
    uint32_t layout = net->layout;
    bool intr = (layout & MODEL_NET_NO_INTERRUPT) == 0;
    put_interface(b, net->comm_number, 0, intr ? 1 : 0, net->codes);
    put_cs(b, CDC_HEADER, 0x10, 0x01);
    put_odd_head(net, b);
    if ((layout & MODEL_NET_CALL_MGMT) != 0) {
        put_cs(b, CDC_CALL_MGMT, 0, net->data_number);
    }
    put_cs(b, CDC_ACM, 0, 0);
    if ((layout & (MODEL_NET_NO_UNION_DESC | MODEL_NET_CALL_MGMT)) == 0) {
        put_cs(b, CDC_UNION, 0, net->data_number);
    }
    if (intr) {
        put_interrupt(net, b, EP_INTR);
    }
    put_odd_tail(net, b);
    put_data_interface(net, b);
}

// Interfaces 2 and 3, a function of the same kind whose endpoints never
// answer.
static void put_second_function(struct model_net *net, struct builder *b, const uint8_t *codes) {
    uint8_t data_codes[] = { TENDRIL_CLASS_CDC_DATA, 0, 0 };
    uint8_t ethernet[13] = { 13, TENDRIL_DT_CS_INTERFACE, CDC_ETHERNET, MAC_INDEX2 };
    put_le16(ethernet + 8, net->max_segment);
    put_interface(b, 2, 0, 1, codes);
    put_cs(b, CDC_HEADER, 0x10, 0x01);
    put_cs(b, CDC_UNION, 2, 3);
    put(b, ethernet, sizeof(ethernet));
    if (net->kind == MODEL_NET_NCM) {
        uint8_t ncm[] = { 6, TENDRIL_DT_CS_INTERFACE, CDC_NCM, 0x00, 0x01, net->ncm_caps };
        put(b, ncm, sizeof(ncm));
        data_codes[2] = 0x01;
    }
    put_interrupt(net, b, EP2_INTR);
    put_interface(b, 3, 0, 0, data_codes);
    put_interface(b, 3, 1, 2, data_codes);
    put_endpoint(b, EP2_BULK_IN, TENDRIL_ENDPOINT_XFER_BULK, bulk_packet(net));
    put_endpoint(b, EP2_BULK_OUT, TENDRIL_ENDPOINT_XFER_BULK, bulk_packet(net));
}

void model_net_build(struct model_net *net) {
    struct builder b = { net->config, 9 };
    uint8_t codes[] = { TENDRIL_CLASS_CDC, CDC_SUBCLASS_ECM, 0 };
    uint8_t num_interfaces = single(net) ? 1 : 2;
    bool iad = (net->layout & MODEL_NET_IAD) != 0;

    if (net->kind == MODEL_NET_NCM) {
        codes[1] = CDC_SUBCLASS_NCM;
    }
    if ((net->layout & MODEL_NET_MDLM) != 0) {
        codes[1] = CDC_SUBCLASS_MDLM;
    }
    if (net->kind == MODEL_NET_RNDIS || (net->layout & MODEL_NET_HUAWEI) != 0) {
        memcpy(codes, net->codes, sizeof(codes));
    }

    uint8_t device[18] = { 18, TENDRIL_DT_DEVICE, 0x00, 0x02, 0, 0, 0, 64 };
    put_le16(device + 8, net->vendor);
    put_le16(device + 10, net->product);
    put_le16(device + 12, net->bcd_device);
    device[17] = 1;
    if (iad) {
        device[4] = TENDRIL_CLASS_MISC;
        device[5] = 0x02;
        device[6] = 0x01;
    }
    if (net->serial[0] != '\0') {
        device[16] = SERIAL_INDEX;
    }
    memcpy(net->device_desc, device, sizeof(device));

    memset(net->config, 0, sizeof(net->config));
    if (iad) {
        uint8_t assoc[] = {
            8, TENDRIL_DT_INTERFACE_ASSOCIATION, net->iad_first, net->iad_count, codes[0],
            codes[1], codes[2], 0
        };
        put(&b, assoc, sizeof(assoc));
    }
    if (net->kind == MODEL_NET_RNDIS) {
        put_rndis_functions(net, &b);
    } else {
        put_cdc_functions(net, &b, codes);
    }
    if (!single(net) && (net->layout & MODEL_NET_SHARED_DATA) != 0) {
        put_interface(&b, 2, 0, 0, codes);
        put_cs(&b, CDC_HEADER, 0x10, 0x01);
        put_cs(&b, CDC_UNION, 2, net->data_number);
        put_ethernet(net, &b);
        num_interfaces = 3;
    }
    if (net->kind != MODEL_NET_RNDIS && !single(net)
     && (net->layout & MODEL_NET_TWO_FUNCTIONS) != 0) {
        put_second_function(net, &b, codes);
        num_interfaces = 4;
    }
    uint8_t head[] = { 9, TENDRIL_DT_CONFIGURATION, 0, 0, num_interfaces, 1, 0, 0x80, 50 };
    put_le16(head + 2, b.size);
    memcpy(net->config, head, sizeof(head));
}

// Faults

void model_net_fault(struct model_net *net, const struct model_net_fault *fault) {
    if (net->num_faults < MODEL_NET_FAULTS) {
        net->faults[net->num_faults++] = *fault;
    }
}

// The fault that applies to an event, if any, into *out; the event counts
// towards it. The endpoint targets take no code.
static bool fault_take(
    struct model_net *net,
    int target,
    uint32_t code,
    uint32_t oid,
    struct model_net_fault *out
) {
    for (size_t i = 0; i < net->num_faults; i++) {
        struct model_net_fault *f = &net->faults[i];
        bool any = f->code == MODEL_NET_ANY || target >= MODEL_NET_ON_BULK_IN;
        if (f->action == 0 || f->target != target || (!any && f->code != code)
         || (f->oid != 0 && f->oid != oid)) {
            continue;
        }
        if (f->skip != 0) {
            f->skip--;
            continue;
        }
        *out = *f;
        if (f->times != 0 && --f->times == 0) {
            f->action = 0;
        }
        return true;
    }
    return false;
}

// The status a fault answers a transfer with, or TENDRIL_OK where it lets the
// transfer through.
static int fault_status(const struct model_net_fault *f) {
    switch (f->action) {
        case MODEL_NET_FAULT_STALL: {
            return TENDRIL_ERR_STALL;
        }
        case MODEL_NET_FAULT_PENDING: {
            return MODEL_PENDING;
        }
        case MODEL_NET_FAULT_IO: {
            return TENDRIL_ERR_IO;
        }
        case MODEL_NET_FAULT_ERROR: {
            return (int)f->value;
        }
        default: {
            return TENDRIL_OK;
        }
    }
}

// RNDIS messages

static void response_push(struct model_net *net, const uint8_t *msg, size_t len) {
    if (net->resp_count == MODEL_NET_RESPONSES) {
        return;
    }
    size_t i = (net->resp_head + net->resp_count) % MODEL_NET_RESPONSES;
    net->response_lens[i] = give(net->responses[i], MODEL_NET_RESPONSE, msg, len);
    net->resp_count++;
}

static void rndis_reply(
    struct model_net *net,
    uint8_t *msg,
    size_t len,
    const struct model_net_fault *f
) {
    uint32_t type = get_le32(msg);
    size_t status_at = 12;

    // REMOTE_NDIS_RESET_CMPLT has no RequestID (2.2.12).
    if (type == (MODEL_NET_RNDIS_RESET | MODEL_NET_RNDIS_CMPLT)) {
        status_at = 8;
    }
    switch (f != NULL ? f->action : 0) {
        case MODEL_NET_FAULT_SILENT: {
            return;
        }
        case MODEL_NET_FAULT_STATUS: {
            put_le32(msg + status_at, f->value);
            break;
        }
        case MODEL_NET_FAULT_WRONG_ID: {
            put_le32(msg + 8, get_le32(msg + 8) + 1);
            break;
        }
        case MODEL_NET_FAULT_TRUNCATE: {
            put_le32(msg + 4, 12);
            break;
        }
        case MODEL_NET_FAULT_OVERLONG: {
            put_le32(msg + 4, len + 64);
            break;
        }
        case MODEL_NET_FAULT_BAD_INFO: {
            if (type == (MODEL_NET_RNDIS_QUERY | MODEL_NET_RNDIS_CMPLT)) {
                put_le32(msg + 20, len);
            }
            break;
        }
        case MODEL_NET_FAULT_LATE: {
            net->resp_hold = true;
            break;
        }
        case MODEL_NET_FAULT_WRONG_TYPE: {
            uint32_t set = MODEL_NET_RNDIS_SET | MODEL_NET_RNDIS_CMPLT;
            put_le32(msg, type == set ? MODEL_NET_RNDIS_QUERY | MODEL_NET_RNDIS_CMPLT : set);
            break;
        }
        case MODEL_NET_FAULT_INDICATE_FIRST: {
            uint8_t first[RNDIS_INDICATE_LEN] = { 0 };
            put_le32(first, MODEL_NET_RNDIS_INDICATE);
            put_le32(first + 4, sizeof(first));
            put_le32(first + 8, f->value);
            response_push(net, first, sizeof(first));
            break;
        }
        case MODEL_NET_FAULT_HALT_FIRST: {
            uint8_t first[12] = { 0 };
            put_le32(first, MODEL_NET_RNDIS_HALT);
            put_le32(first + 4, sizeof(first));
            response_push(net, first, sizeof(first));
            break;
        }
        case MODEL_NET_FAULT_BAD_INFO_LENGTH: {
            if (type == (MODEL_NET_RNDIS_QUERY | MODEL_NET_RNDIS_CMPLT)) {
                put_le32(msg + 16, len);
            }
            break;
        }
        default: {
            break;
        }
    }
    response_push(net, msg, len);
}

// REMOTE_NDIS_QUERY_CMPLT (2.2.10), its data right after the header.
static void rndis_query(
    struct model_net *net,
    uint32_t id,
    uint32_t oid,
    const struct model_net_fault *f
) {
    uint8_t r[RNDIS_QUERY_CMPLT_LEN + MAC_LEN] = { 0 };
    uint8_t value[MAC_LEN] = { 0 };
    uint32_t status = MODEL_NET_RNDIS_SUCCESS;
    size_t n = 4;

    switch (oid) {
        case MODEL_NET_OID_PERMANENT_ADDRESS:
        case MODEL_NET_OID_CURRENT_ADDRESS: {
            memcpy(value, net->mac, MAC_LEN);
            n = MAC_LEN;
            break;
        }
        case MODEL_NET_OID_MAXIMUM_FRAME_SIZE: {
            put_le32(value, net->frame_size);
            break;
        }
        case MODEL_NET_OID_MAXIMUM_LIST_SIZE: {
            put_le32(value, net->list_size);
            break;
        }
        case MODEL_NET_OID_MEDIA_CONNECT_STATUS: {
            put_le32(value, net->media_up ? 0 : 1);
            break;
        }
        case MODEL_NET_OID_LINK_SPEED: {
            put_le32(value, net->link_speed);
            break;
        }
        case MODEL_NET_OID_PACKET_FILTER: {
            put_le32(value, net->filter);
            break;
        }
        default: {
            status = MODEL_NET_RNDIS_NOT_SUPPORTED;
            n = 0;
            break;
        }
    }
    if (f != NULL && f->action == MODEL_NET_FAULT_SHORT) {
        n = min_size(n, f->value);
    }
    put_le32(r, MODEL_NET_RNDIS_QUERY | MODEL_NET_RNDIS_CMPLT);
    put_le32(r + 4, RNDIS_QUERY_CMPLT_LEN + n);
    put_le32(r + 8, id);
    put_le32(r + 12, status);
    put_le32(r + 16, n);
    put_le32(r + 20, n != 0 ? RNDIS_QUERY_CMPLT_LEN - 8 : 0);
    memcpy(r + RNDIS_QUERY_CMPLT_LEN, value, n);
    rndis_reply(net, r, RNDIS_QUERY_CMPLT_LEN + n, f);
}

// REMOTE_NDIS_SET_MSG (2.2.5), answered by REMOTE_NDIS_SET_CMPLT.
static void rndis_set(
    struct model_net *net,
    const uint8_t *msg,
    size_t len,
    const struct model_net_fault *f
) {
    uint8_t r[RNDIS_SET_CMPLT_LEN] = { 0 };
    uint32_t status = MODEL_NET_RNDIS_SUCCESS;
    size_t info_len = len >= 24 ? get_le32(msg + 16) : 0;
    size_t info_off = len >= 24 ? get_le32(msg + 20) : 0;
    const uint8_t *info = msg + 8 + info_off;

    if (len < 24 || info_off > len - 8 || info_len > len - 8 - info_off) {
        status = MODEL_NET_RNDIS_FAILURE;
    } else if (get_le32(msg + 12) == MODEL_NET_OID_PACKET_FILTER && info_len >= 4) {
        net->filter = get_le32(info);
        net->filter_sets++;
    } else if (get_le32(msg + 12) == MODEL_NET_OID_MULTICAST_LIST) {
        give(net->mc, sizeof(net->mc), info, info_len);
        net->mc_count = info_len / MAC_LEN;
        net->mc_sets++;
    } else {
        status = MODEL_NET_RNDIS_NOT_SUPPORTED;
    }
    put_le32(r, MODEL_NET_RNDIS_SET | MODEL_NET_RNDIS_CMPLT);
    put_le32(r + 4, RNDIS_SET_CMPLT_LEN);
    put_le32(r + 8, get_le32(msg + 8));
    put_le32(r + 12, status);
    rndis_reply(net, r, sizeof(r), f);
}

// A message from the host by SEND_ENCAPSULATED_COMMAND.
static int rndis_command(struct model_net *net, const uint8_t *msg, size_t len) {
    uint8_t r[RNDIS_INIT_CMPLT_LEN] = { 0 };
    struct model_net_fault fault;
    const struct model_net_fault *f = NULL;
    uint32_t type;
    uint32_t id;
    uint32_t oid = 0;

    if (len < 12) {
        return TENDRIL_OK;
    }
    type = get_le32(msg);
    id = get_le32(msg + 8);
    if ((type == MODEL_NET_RNDIS_QUERY || type == MODEL_NET_RNDIS_SET) && len >= 16) {
        oid = get_le32(msg + 12);
    }
    if (fault_take(net, MODEL_NET_ON_RNDIS, type, oid, &fault)) {
        if (fault_status(&fault) != TENDRIL_OK) {
            return fault_status(&fault);
        }
        f = &fault;
    }
    switch (type) {
        case MODEL_NET_RNDIS_INIT: {
            // REMOTE_NDIS_INITIALIZE_CMPLT (2.2.9), for a connectionless
            // device.
            net->initialised = true;
            put_le32(r, MODEL_NET_RNDIS_INIT | MODEL_NET_RNDIS_CMPLT);
            put_le32(r + 4, RNDIS_INIT_CMPLT_LEN);
            put_le32(r + 8, id);
            put_le32(r + 16, 1);
            put_le32(r + 24, 1);
            put_le32(r + 28, net->medium);
            put_le32(r + 32, net->max_packets);
            put_le32(r + 36, net->max_transfer);
            put_le32(r + 40, net->align);
            rndis_reply(net, r, RNDIS_INIT_CMPLT_LEN, f);
            break;
        }
        case MODEL_NET_RNDIS_QUERY: {
            rndis_query(net, id, oid, f);
            break;
        }
        case MODEL_NET_RNDIS_SET: {
            rndis_set(net, msg, len, f);
            break;
        }
        case MODEL_NET_RNDIS_RESET: {
            // REMOTE_NDIS_RESET_CMPLT (2.2.12): AddressingReset where the
            // filters were lost.
            net->rndis_resets++;
            put_le32(r, MODEL_NET_RNDIS_RESET | MODEL_NET_RNDIS_CMPLT);
            put_le32(r + 4, 16);
            put_le32(r + 12, net->lost ? 1 : 0);
            net->lost = false;
            rndis_reply(net, r, 16, f);
            break;
        }
        case MODEL_NET_RNDIS_KEEPALIVE: {
            net->keepalives++;
            put_le32(r, MODEL_NET_RNDIS_KEEPALIVE | MODEL_NET_RNDIS_CMPLT);
            put_le32(r + 4, 16);
            put_le32(r + 8, id);
            put_le32(r + 12, net->lost ? MODEL_NET_RNDIS_FAILURE : MODEL_NET_RNDIS_SUCCESS);
            rndis_reply(net, r, 16, f);
            break;
        }
        case MODEL_NET_RNDIS_KEEPALIVE | MODEL_NET_RNDIS_CMPLT: {
            net->keepalive_replies++;
            net->keepalive_reply_id = id;
            break;
        }
        case MODEL_NET_RNDIS_HALT: {
            net->halted = true;
            net->initialised = false;
            break;
        }
        default: {
            break;
        }
    }
    return TENDRIL_OK;
}

// GET_ENCAPSULATED_RESPONSE: the next message, or a single zero byte where
// there is none, as [MS-RNDIS] v20130118 has a device answer.
static int rndis_response(struct model_net *net, uint8_t *data, size_t length, size_t *actual) {
    static const uint8_t none[] = { 0 };

    if (net->resp_hold || net->resp_count == 0) {
        net->resp_hold = false;
        *actual = give(data, length, none, sizeof(none));
        return TENDRIL_OK;
    }
    size_t i = net->resp_head;
    *actual = give(data, length, net->responses[i], net->response_lens[i]);
    net->resp_head = (i + 1) % MODEL_NET_RESPONSES;
    net->resp_count--;
    if (net->resp_notified != 0) {
        net->resp_notified--;
    }
    return TENDRIL_OK;
}

// Control requests

static void log_request(
    struct model_net *net,
    const struct model_setup *setup,
    const uint8_t *data,
    size_t length
) {
    if (net->log_count < MODEL_NET_LOG) {
        struct model_net_request *r = &net->log[net->log_count];
        bool out = (setup->request_type & TENDRIL_DIR_IN) == 0;
        r->request_type = setup->request_type;
        r->request = setup->request;
        r->value = setup->value;
        r->index = setup->index;
        r->length = setup->length;
        r->rndis_type = 0;
        r->oid = 0;
        if ((setup->request_type & TENDRIL_TYPE_MASK) == TENDRIL_TYPE_CLASS && out
         && setup->request == MODEL_NET_SEND_ENCAPSULATED && length >= 4) {
            r->rndis_type = get_le32(data);
            if (length >= 16
             && (r->rndis_type == MODEL_NET_RNDIS_QUERY || r->rndis_type == MODEL_NET_RNDIS_SET)) {
                r->oid = get_le32(data + 12);
            }
        }
    }
    net->log_count++;
}

static int string_request(
    struct model_net *net,
    uint8_t index,
    uint8_t *data,
    size_t length,
    size_t *actual
) {
    uint8_t d[2 + 2 * MODEL_NET_STRING];
    struct model_net_fault f;
    bool faulty = fault_take(net, MODEL_NET_ON_STRING, index, 0, &f);
    const char *s = NULL;
    size_t size;

    if (faulty && fault_status(&f) != TENDRIL_OK) {
        return fault_status(&f);
    }
    if (index == 0) {
        d[0] = net->no_languages ? 2 : 4;
        d[1] = TENDRIL_DT_STRING;
        d[2] = 0x09;
        d[3] = 0x04;
        size = d[0];
    } else {
        if (index == net->mac_index || index == MAC_INDEX2) {
            s = net->mac_text;
        } else if (index == SERIAL_INDEX && net->serial[0] != '\0') {
            s = net->serial;
        } else {
            return TENDRIL_ERR_STALL;
        }
        size_t n = 0;
        while (n < MODEL_NET_STRING - 1 && s[n] != '\0') {
            d[2 + 2 * n] = (uint8_t)s[n];
            d[3 + 2 * n] = 0;
            n++;
        }
        size = 2 + 2 * n;
        d[0] = (uint8_t)size;
        d[1] = TENDRIL_DT_STRING;
    }
    if (faulty && f.action == MODEL_NET_FAULT_GARBLE) {
        d[1] = TENDRIL_DT_INTERFACE;
    }
    if (faulty && f.action == MODEL_NET_FAULT_SHORT) {
        size = min_size(size, f.value);
    }
    *actual = give(data, length, d, size);
    return TENDRIL_OK;
}

static int set_interface(struct model_net *net, const struct model_setup *setup) {
    struct model_net_fault f;
    if (fault_take(net, MODEL_NET_ON_STANDARD, setup->request, 0, &f)
     && fault_status(&f) != TENDRIL_OK) {
        return fault_status(&f);
    }
    if (setup->index == data_interface(net)) {
        net->data_alt = (uint8_t)setup->value;
        // Alternate setting 0 resets the NTB parameters (CDC NCM 1.1 Errata 1,
        // 9.2).
        if (setup->value == 0) {
            net->ntb_format = 0;
            net->ntb_input_size = 0;
        }
    }
    return TENDRIL_OK;
}

static size_t ntb_params(const struct model_net *net, uint8_t p[static 28]) {
    const struct model_net_ntb_params *ntb = &net->ntb;
    memset(p, 0, 28);
    put_le16(p, 28);
    put_le16(p + 2, ntb->formats);
    put_le32(p + 4, ntb->in_max);
    put_le16(p + 8, ntb->in_divisor);
    put_le16(p + 10, ntb->in_remainder);
    put_le16(p + 12, ntb->in_align);
    put_le32(p + 16, ntb->out_max);
    put_le16(p + 20, ntb->out_divisor);
    put_le16(p + 22, ntb->out_remainder);
    put_le16(p + 24, ntb->out_align);
    put_le16(p + 26, ntb->out_datagrams);
    return 28;
}

static int class_request(
    struct model_net *net,
    const struct model_setup *setup,
    uint8_t *data,
    size_t length,
    size_t *actual
) {
    bool ncm = net->kind == MODEL_NET_NCM;
    bool rndis = net->kind == MODEL_NET_RNDIS;
    uint8_t answer[28];

    switch (setup->request) {
        case MODEL_NET_SEND_ENCAPSULATED: {
            return rndis ? rndis_command(net, data, length) : TENDRIL_ERR_STALL;
        }
        case MODEL_NET_GET_ENCAPSULATED: {
            return rndis ? rndis_response(net, data, length, actual) : TENDRIL_ERR_STALL;
        }
        case MODEL_NET_SET_MULTICAST_FILTERS: {
            if (rndis) {
                return TENDRIL_ERR_STALL;
            }
            give(net->mc, sizeof(net->mc), data, length);
            net->mc_count = setup->value;
            net->mc_sets++;
            return TENDRIL_OK;
        }
        case MODEL_NET_SET_PACKET_FILTER: {
            if (rndis) {
                return TENDRIL_ERR_STALL;
            }
            net->filter = setup->value;
            net->filter_sets++;
            return TENDRIL_OK;
        }
        default: {
            break;
        }
    }
    if (!ncm) {
        return TENDRIL_ERR_STALL;
    }
    switch (setup->request) {
        case MODEL_NET_GET_NTB_PARAMETERS: {
            *actual = give(data, length, answer, ntb_params(net, answer));
            return TENDRIL_OK;
        }
        case MODEL_NET_GET_NET_ADDRESS: {
            const uint8_t *mac = net->net_address_set ? net->net_address : net->mac;
            *actual = give(data, length, mac, MAC_LEN);
            return TENDRIL_OK;
        }
        case MODEL_NET_SET_NET_ADDRESS: {
            if (length < MAC_LEN) {
                return TENDRIL_ERR_STALL;
            }
            memcpy(net->net_address, data, MAC_LEN);
            net->net_address_set = true;
            return TENDRIL_OK;
        }
        case MODEL_NET_GET_NTB_FORMAT: {
            put_le16(answer, net->ntb_format);
            *actual = give(data, length, answer, 2);
            return TENDRIL_OK;
        }
        case MODEL_NET_SET_NTB_FORMAT: {
            if (setup->value > 1 || (setup->value == 1 && (net->ntb.formats & 2) == 0)) {
                return TENDRIL_ERR_STALL;
            }
            net->ntb_format = setup->value;
            return TENDRIL_OK;
        }
        case MODEL_NET_GET_NTB_INPUT_SIZE: {
            put_le32(answer, net->ntb_input_size != 0 ? net->ntb_input_size : net->ntb.in_max);
            *actual = give(data, length, answer, 4);
            return TENDRIL_OK;
        }
        case MODEL_NET_SET_NTB_INPUT_SIZE: {
            // The host picks from 2048 to dwNtbInMaxSize (CDC NCM 1.1 Errata
            // 1, 7.2.7).
            uint32_t size = length >= 4 ? get_le32(data) : 0;
            if (size < NTB_MIN_INPUT_SIZE || size > net->ntb.in_max) {
                return TENDRIL_ERR_STALL;
            }
            net->ntb_input_size = size;
            return TENDRIL_OK;
        }
        case MODEL_NET_GET_MAX_DATAGRAM: {
            put_le16(answer, net->max_datagram);
            *actual = give(data, length, answer, 2);
            return TENDRIL_OK;
        }
        default: {
            return TENDRIL_ERR_STALL;
        }
    }
}

static int net_control(
    struct model_device *model,
    const struct model_setup *setup,
    uint8_t *data,
    size_t length,
    size_t *actual
) {
    struct model_net *net = model->ctx;
    uint8_t type = setup->request_type & TENDRIL_TYPE_MASK;
    struct model_net_fault f;
    int st = TENDRIL_ERR_STALL;

    if (type == TENDRIL_TYPE_STANDARD) {
        if (setup->request == TENDRIL_REQ_GET_DESCRIPTOR
         && (setup->value >> 8) == TENDRIL_DT_STRING) {
            st = string_request(net, (uint8_t)setup->value, data, length, actual);
        } else if (setup->request == TENDRIL_REQ_SET_INTERFACE) {
            st = set_interface(net, setup);
        }
    } else if (type == TENDRIL_TYPE_CLASS) {
        bool faulty = fault_take(net, MODEL_NET_ON_REQUEST, setup->request, 0, &f);
        if (faulty && fault_status(&f) != TENDRIL_OK) {
            st = fault_status(&f);
        } else {
            st = class_request(net, setup, data, length, actual);
            if (faulty && f.action == MODEL_NET_FAULT_SHORT && *actual > f.value) {
                *actual = f.value;
            }
        }
    }
    if (st != MODEL_PENDING) {
        log_request(net, setup, data, length);
    }
    return st;
}

// Sent frames

static void sent_add(struct model_net *net, const uint8_t *frame, size_t len) {
    if (net->sent_kept == net->sent_count && net->sent_kept < MODEL_NET_SENT
     && len <= MODEL_NET_POOL - net->sent_used) {
        struct model_net_sent *s = &net->sent[net->sent_kept++];
        s->off = net->sent_used;
        s->len = len;
        s->xfer = net->sent_xfers;
        memcpy(net->sent_pool + net->sent_used, frame, len);
        net->sent_used += len;
    }
    net->sent_count++;
}

// One frame, with its CRC where the device takes one.
static size_t ecm_sent(struct model_net *net, const uint8_t *data, size_t len) {
    if (net->crc32) {
        if (len < CRC_LEN) {
            net->sent_errors++;
            return 0;
        }
        len -= CRC_LEN;
        if (get_le32(data + len) != ether_crc(data, len)) {
            net->sent_errors++;
        }
    }
    sent_add(net, data, len);
    return 1;
}

// The datagrams of one NDP16 of an NTB-16 of `len` bytes; its wNextNdpIndex,
// or 0 where it is malformed.
static size_t ncm_sent_ndp(
    struct model_net *net,
    const uint8_t *b,
    size_t len,
    size_t ndp,
    size_t *frames
) {
    const struct model_net_ntb_params *ntb = &net->ntb;

    if (ndp < NTH16_LEN || ndp > len || len - ndp < NDP16_MIN_LEN) {
        net->sent_errors++;
        return 0;
    }
    if (power_of_two(ntb->out_align) && ndp % ntb->out_align != 0) {
        net->sent_errors++;
    }
    const uint8_t *p = b + ndp;
    uint32_t signature = get_le32(p);
    size_t ndp_len = get_le16(p + 4);
    size_t crc = signature == NDP16_SIGNATURE_CRC ? CRC_LEN : 0;
    bool known = signature == NDP16_SIGNATURE || signature == NDP16_SIGNATURE_CRC;
    if (!known || ndp_len < NDP16_MIN_LEN || ndp_len > len - ndp || ndp_len % 4 != 0) {
        net->sent_errors++;
        return 0;
    }
    bool ended = false;
    for (size_t off = NDP16_HEADER_LEN; off + 4 <= ndp_len; off += 4) {
        size_t index = get_le16(p + off);
        size_t dlen = get_le16(p + off + 2);
        if (index == 0 || dlen == 0) {
            ended = true;
            break;
        }
        if (index < NTH16_LEN || index > len || dlen > len - index || dlen < crc) {
            net->sent_errors++;
            continue;
        }
        // The payload, past the Ethernet header, sits at the remainder (CDC
        // NCM 1.1 Errata 1, 3.3.4).
        if (power_of_two(ntb->out_divisor) && ntb->out_remainder < ntb->out_divisor
         && (index + ETH_HEADER_LEN) % ntb->out_divisor != ntb->out_remainder) {
            net->sent_errors++;
        }
        sent_add(net, b + index, dlen - crc);
        ++*frames;
    }
    if (!ended) {
        net->sent_errors++;
    }
    return get_le16(p + 6);
}

// One NTB-16 (CDC NCM 1.1 Errata 1, 3).
static size_t ncm_sent(struct model_net *net, const uint8_t *b, size_t len) {
    size_t frames = 0;

    if (len < NTH16_LEN || get_le32(b) != NTH16_SIGNATURE || get_le16(b + 4) != NTH16_LEN) {
        net->sent_errors++;
        return 0;
    }
    uint16_t sequence = get_le16(b + 6);
    if (net->sent_sequenced && sequence != (uint16_t)(net->sent_sequence + 1)) {
        net->sent_errors++;
    }
    net->sent_sequence = sequence;
    net->sent_sequenced = true;
    size_t block = get_le16(b + 8);
    if (block != len || block > net->ntb.out_max) {
        net->sent_errors++;
        if (block > len) {
            return 0;
        }
    }
    size_t ndp = get_le16(b + 10);
    for (size_t hops = 0; ndp != 0 && hops < NTB_MAX_HOPS; hops++) {
        ndp = ncm_sent_ndp(net, b, block, ndp, &frames);
    }
    if (frames == 0 || (net->ntb.out_datagrams != 0 && frames > net->ntb.out_datagrams)) {
        net->sent_errors++;
    }
    return frames;
}

// REMOTE_NDIS_PACKET_MSG messages back to back ([MS-RNDIS] v20130118, 2.2.14),
// each but the first starting at a multiple of the alignment.
static size_t rndis_sent(struct model_net *net, const uint8_t *b, size_t len) {
    size_t unit = (size_t)1 << (net->align <= 7 ? net->align : 0);
    size_t most = net->max_packets != 0 ? net->max_packets : 1;
    size_t frames = 0;
    size_t off = 0;

    if (len > net->max_transfer) {
        net->sent_errors++;
    }
    while (off < len) {
        const uint8_t *msg = b + off;
        if (len - off < RNDIS_PACKET_HEADER_LEN) {
            net->sent_errors++;
            break;
        }
        size_t msg_len = get_le32(msg + 4);
        size_t data_off = get_le32(msg + 8);
        size_t data_len = get_le32(msg + 12);
        bool whole = msg_len >= RNDIS_PACKET_HEADER_LEN && msg_len <= len - off;
        if (get_le32(msg) != MODEL_NET_RNDIS_PACKET || !whole || data_off > msg_len - 8
         || data_len > msg_len - 8 - data_off) {
            net->sent_errors++;
            break;
        }
        if (off % unit != 0) {
            net->sent_errors++;
        }
        sent_add(net, msg + 8 + data_off, data_len);
        frames++;
        off += msg_len;
    }
    if (frames > most) {
        net->sent_errors++;
    }
    return frames;
}

static int bulk_out(struct model_net *net, const uint8_t *data, size_t length, size_t *actual) {
    struct model_net_fault f;
    size_t frames;

    if (fault_take(net, MODEL_NET_ON_BULK_OUT, 0, 0, &f) && fault_status(&f) != TENDRIL_OK) {
        return fault_status(&f);
    }
    switch (net->framing) {
        case MODEL_NET_NCM: {
            frames = ncm_sent(net, data, length);
            break;
        }
        case MODEL_NET_RNDIS: {
            frames = rndis_sent(net, data, length);
            break;
        }
        default: {
            frames = ecm_sent(net, data, length);
            break;
        }
    }
    if (frames > net->sent_most) {
        net->sent_most = frames;
    }
    net->sent_xfers++;
    *actual = length;
    return TENDRIL_OK;
}

// Received frames

static void rx_push(
    struct model_net *net,
    const uint8_t *data,
    size_t len,
    uint32_t delay_ms,
    bool raw
) {
    if (net->rx_count == MODEL_NET_RX || len > MODEL_NET_POOL - net->rx_used) {
        net->rx_dropped++;
        return;
    }
    size_t last = (net->rx_head + net->rx_count + MODEL_NET_RX - 1) % MODEL_NET_RX;
    struct model_net_rx *e = &net->rx[(net->rx_head + net->rx_count) % MODEL_NET_RX];
    e->off = net->rx_used;
    e->len = len;
    e->delay_ms = delay_ms;
    e->flags = net->rx_flags;
    e->bad = net->rx_bad;
    e->raw = raw;
    e->joins = false;
    if (!raw && delay_ms == 0 && net->rx_count != 0 && !net->rx[last].raw) {
        // The frames of the transfer so far, counted back from the last.
        size_t group = 1;
        for (size_t i = last; net->rx[i].joins && group < net->rx_count; group++) {
            i = (i + MODEL_NET_RX - 1) % MODEL_NET_RX;
        }
        e->joins = group < net->rx_batch;
    }
    give(net->rx_pool + net->rx_used, len, data, len);
    net->rx_used += len;
    net->rx_count++;
}

void model_net_receive(
    struct model_net *net,
    const uint8_t *frame,
    size_t len,
    uint32_t delay_ms
) {
    rx_push(net, frame, len, delay_ms, false);
}

void model_net_receive_raw(
    struct model_net *net,
    const uint8_t *data,
    size_t len,
    uint32_t delay_ms
) {
    rx_push(net, data, len, delay_ms, true);
}

static struct model_net_rx *rx_at(struct model_net *net, size_t i) {
    return &net->rx[(net->rx_head + i) % MODEL_NET_RX];
}

static const uint8_t *rx_bytes(struct model_net *net, size_t i) {
    return net->rx_pool + rx_at(net, i)->off;
}

static void rx_pop(struct model_net *net, size_t n) {
    net->rx_head = (net->rx_head + n) % MODEL_NET_RX;
    net->rx_count -= n;
    net->rx_given = 0;
    net->rx_mark = glue_time();
    if (net->rx_count == 0) {
        net->rx_used = 0;
    }
}

// Whether the first queued item is due, the queue's time starting at the first
// ask.
static bool rx_due(struct model_net *net) {
    if (!net->rx_marked) {
        net->rx_mark = glue_time();
        net->rx_marked = true;
    }
    if (net->rx_count == 0) {
        return false;
    }
    if (net->rx_given != 0) {
        return true;
    }
    return glue_time() >= net->rx_mark + (uint64_t)rx_at(net, 0)->delay_ms * NS_PER_MS;
}

// How many frames from the first share its transfer.
static size_t rx_group(struct model_net *net, size_t most) {
    size_t n = 1;
    while (n < net->rx_count && n < most && rx_at(net, n)->joins && !rx_at(net, n)->raw) {
        n++;
    }
    return n;
}

// One frame, followed by its CRC on CRC32 devices, over as many transfers as
// it takes (CDC ECM 1.2, 3.3.1).
static size_t ecm_encode(struct model_net *net, uint8_t *data, size_t length) {
    struct model_net_rx *e = rx_at(net, 0);
    const uint8_t *frame = rx_bytes(net, 0);
    uint8_t crc[CRC_LEN] = { 0 };
    size_t total = e->len;

    if (e->raw) {
        size_t n = give(data, length, frame, e->len);
        rx_pop(net, 1);
        return n;
    }
    if (net->crc32) {
        put_le32(crc, ether_crc(frame, e->len));
        if (e->bad == MODEL_NET_BAD_CRC) {
            crc[0] ^= 0xff;
        }
        total += CRC_LEN;
    }
    size_t n = min_size(total - net->rx_given, length);
    for (size_t i = 0; i < n; i++) {
        size_t at = net->rx_given + i;
        data[i] = at < e->len ? frame[at] : crc[at - e->len];
    }
    net->rx_given += n;
    if (net->rx_given < total) {
        return n;
    }
    // A frame that ends with a full transfer is ended by a zero-length packet.
    net->rx_zlp = n == length && total % bulk_packet(net) == 0;
    net->rx_frames++;
    rx_pop(net, 1);
    return n;
}

struct ntb_plan {
    bool ntb32;
    size_t header;
    size_t crc;
    size_t count;
    size_t pos[NTB_MAX_GROUP];
    size_t num_ndps;
    size_t ndp[NTB_MAX_NDPS];
    size_t ndp_len[NTB_MAX_NDPS];
    size_t ndp_first[NTB_MAX_NDPS];
    size_t ndp_frames[NTB_MAX_NDPS];
    size_t total;
};

static void plan_ndp(struct ntb_plan *p, size_t first, size_t frames) {
    size_t entry = p->ntb32 ? 8 : 4;
    size_t header = p->ntb32 ? NDP32_HEADER_LEN : NDP16_HEADER_LEN;
    p->ndp_first[p->num_ndps] = first;
    p->ndp_frames[p->num_ndps] = frames;
    p->ndp_len[p->num_ndps] = header + entry * (frames + 1);
    p->num_ndps++;
}

// Lays out an NTB of the first `count` queued frames.
static size_t plan_ntb(struct model_net *net, struct ntb_plan *p, size_t count) {
    struct model_net_rx *e = rx_at(net, 0);
    size_t off;

    p->ntb32 = (e->flags & MODEL_NET_RX_NTB32) != 0 || net->ntb_format == 1;
    p->header = p->ntb32 ? NTH32_LEN : NTH16_LEN;
    p->crc = (e->flags & MODEL_NET_RX_CRC) != 0 ? CRC_LEN : 0;
    p->count = count;
    p->num_ndps = 0;
    if (e->bad == MODEL_NET_BAD_NDP_MANY) {
        for (size_t i = 0; i < NTB_EMPTY_NDPS; i++) {
            plan_ndp(p, 0, 0);
        }
    }
    if ((e->flags & MODEL_NET_RX_TWO_NDPS) != 0) {
        size_t half = (count + 1) / 2;
        plan_ndp(p, 0, half);
        plan_ndp(p, half, count - half);
    } else {
        plan_ndp(p, 0, count);
    }
    off = p->header;
    if ((e->flags & MODEL_NET_RX_NDP_FIRST) != 0) {
        for (size_t i = 0; i < p->num_ndps; i++) {
            p->ndp[i] = align_to(off, 4);
            off = p->ndp[i] + p->ndp_len[i];
        }
    }
    for (size_t i = 0; i < count; i++) {
        p->pos[i] = align_to(off, 4);
        off = p->pos[i] + rx_at(net, i)->len + p->crc;
    }
    if ((e->flags & MODEL_NET_RX_NDP_FIRST) == 0) {
        for (size_t i = 0; i < p->num_ndps; i++) {
            p->ndp[i] = align_to(off, 4);
            off = p->ndp[i] + p->ndp_len[i];
        }
    }
    p->total = off;
    return off;
}

static void ntb_write_ndp(struct ntb_plan *p, uint8_t *b, size_t k, uint8_t **entries) {
    uint8_t *n = b + p->ndp[k];
    size_t next = k + 1 < p->num_ndps ? p->ndp[k + 1] : 0;
    bool crc = p->crc != 0;

    if (p->ntb32) {
        put_le32(n, crc ? NDP32_SIGNATURE_CRC : NDP32_SIGNATURE);
        put_le16(n + 4, p->ndp_len[k]);
        put_le32(n + 8, next);
        for (size_t j = 0; j < p->ndp_frames[k]; j++) {
            size_t i = p->ndp_first[k] + j;
            entries[i] = n + NDP32_HEADER_LEN + 8 * j;
        }
        return;
    }
    put_le32(n, crc ? NDP16_SIGNATURE_CRC : NDP16_SIGNATURE);
    put_le16(n + 4, p->ndp_len[k]);
    put_le16(n + 6, next);
    for (size_t j = 0; j < p->ndp_frames[k]; j++) {
        size_t i = p->ndp_first[k] + j;
        entries[i] = n + NDP16_HEADER_LEN + 4 * j;
    }
}

static void ntb_entry(const struct ntb_plan *p, uint8_t *entry, size_t index, size_t len) {
    if (p->ntb32) {
        put_le32(entry, index);
        put_le32(entry + 4, len);
    } else {
        put_le16(entry, index);
        put_le16(entry + 2, len);
    }
}

// What a frame's own malformation does to its entry.
static void ntb_bad_entry(const struct ntb_plan *p, uint8_t *entry, size_t i, int bad) {
    switch (bad) {
        case MODEL_NET_BAD_DATAGRAM_INDEX: {
            ntb_entry(p, entry, 8, get_le16(entry + 2));
            break;
        }
        case MODEL_NET_BAD_DATAGRAM_BEYOND: {
            ntb_entry(p, entry, p->pos[i], p->total - p->pos[i] + 2);
            break;
        }
        case MODEL_NET_BAD_DATAGRAM_NULL: {
            ntb_entry(p, entry, 0, get_le16(entry + 2));
            break;
        }
        case MODEL_NET_BAD_DATAGRAM_OVERLAP: {
            if (i != 0) {
                ntb_entry(p, entry, p->pos[0], p->total - p->pos[0]);
            }
            break;
        }
        case MODEL_NET_BAD_DATAGRAM_EMPTY: {
            ntb_entry(p, entry, p->pos[i], 0);
            break;
        }
        case MODEL_NET_BAD_DATAGRAM_PAST: {
            ntb_entry(p, entry, p->total + 4, get_le16(entry + 2));
            break;
        }
        default: {
            break;
        }
    }
}

// What the first frame's malformation does to the NTB-16's headers; the bytes
// of the transfer.
static size_t ntb_bad(const struct ntb_plan *p, uint8_t *b, int bad) {
    size_t last = p->ndp[p->num_ndps - 1];

    switch (bad) {
        case MODEL_NET_BAD_NTH_SIGNATURE: {
            put_le32(b, 0x584d434e);
            break;
        }
        case MODEL_NET_BAD_NTH_SHORT: {
            return 8;
        }
        case MODEL_NET_BAD_BLOCK_LENGTH: {
            put_le16(b + 8, p->total + 4);
            break;
        }
        case MODEL_NET_BAD_NDP_INDEX_LOW: {
            put_le16(b + 10, 4);
            break;
        }
        case MODEL_NET_BAD_NDP_INDEX_HIGH: {
            put_le16(b + 10, p->total - 4);
            break;
        }
        case MODEL_NET_BAD_NDP_SIGNATURE: {
            put_le32(b + p->ndp[0], 0x58585858);
            break;
        }
        case MODEL_NET_BAD_NDP_SHORT: {
            put_le16(b + p->ndp[0] + 4, 12);
            break;
        }
        case MODEL_NET_BAD_NDP_LONG: {
            put_le16(b + p->ndp[0] + 4, p->total - p->ndp[0] + 4);
            break;
        }
        case MODEL_NET_BAD_NDP_LOOP: {
            put_le16(b + last + 6, last);
            break;
        }
        case MODEL_NET_BAD_NDP_INDEX_PAST: {
            put_le16(b + 10, p->total + 4);
            break;
        }
        case MODEL_NET_BAD_NDP_NO_NULL: {
            put_le16(b + p->ndp[0] + 4, p->ndp_len[0] - 4);
            break;
        }
        default: {
            break;
        }
    }
    return p->total;
}

// Queued frames in one NTB (CDC NCM 1.1 Errata 1, 3), as many as fit within
// the host's input size and buffer; SIZE_MAX where the first fits in none and
// is dropped.
static size_t ncm_encode(struct model_net *net, uint8_t *data, size_t length) {
    struct model_net_rx *e = rx_at(net, 0);
    struct ntb_plan plan;
    uint8_t *entries[NTB_MAX_GROUP];
    size_t limit = net->ntb_input_size != 0 ? net->ntb_input_size : net->ntb.in_max;
    size_t count;

    if (e->raw) {
        size_t n = give(data, length, rx_bytes(net, 0), e->len);
        rx_pop(net, 1);
        return n;
    }
    limit = min_size(limit, length);
    for (count = rx_group(net, NTB_MAX_GROUP); count != 0; count--) {
        size_t total = plan_ntb(net, &plan, count);
        if (total <= limit && (plan.ntb32 || total <= NTB16_MAX_SIZE)) {
            break;
        }
    }
    if (count == 0) {
        net->rx_dropped++;
        rx_pop(net, 1);
        return SIZE_MAX;
    }

    uint8_t *b = data;
    memset(b, 0, plan.total);
    if (plan.ntb32) {
        put_le32(b, NTH32_SIGNATURE);
        put_le16(b + 4, NTH32_LEN);
        put_le16(b + 6, net->rx_sequence);
        put_le32(b + 8, plan.total);
        put_le32(b + 12, plan.ndp[0]);
    } else {
        put_le32(b, NTH16_SIGNATURE);
        put_le16(b + 4, NTH16_LEN);
        put_le16(b + 6, net->rx_sequence);
        put_le16(b + 8, plan.total);
        put_le16(b + 10, plan.ndp[0]);
    }
    net->rx_sequence = (uint16_t)(net->rx_sequence + 1);
    for (size_t k = 0; k < plan.num_ndps; k++) {
        ntb_write_ndp(&plan, b, k, entries);
    }
    for (size_t i = 0; i < count; i++) {
        size_t len = rx_at(net, i)->len;
        memcpy(b + plan.pos[i], rx_bytes(net, i), len);
        if (plan.crc != 0) {
            put_le32(b + plan.pos[i] + len, ether_crc(rx_bytes(net, i), len));
        }
        ntb_entry(&plan, entries[i], plan.pos[i], len + plan.crc);
        if (!plan.ntb32) {
            ntb_bad_entry(&plan, entries[i], i, rx_at(net, i)->bad);
        }
    }
    size_t n = plan.total;
    if (!plan.ntb32) {
        if ((e->flags & MODEL_NET_RX_ZERO_BLOCK) != 0) {
            put_le16(b + 8, 0);
        }
        n = ntb_bad(&plan, b, e->bad);
    }
    net->rx_frames += count;
    rx_pop(net, count);
    return n;
}

static size_t rndis_span(struct model_net *net, size_t i, size_t count) {
    size_t len = RNDIS_PACKET_HEADER_LEN + rx_at(net, i)->len;
    return i + 1 < count ? align_to(len, RNDIS_RX_ALIGN) : len;
}

static size_t rndis_size(struct model_net *net, size_t count) {
    size_t total = 0;
    for (size_t i = 0; i < count; i++) {
        total += rndis_span(net, i, count);
    }
    if ((rx_at(net, 0)->flags & MODEL_NET_RX_PAD) != 0) {
        total += RNDIS_RX_PAD;
    }
    return total;
}

static void rndis_bad(uint8_t *msg, size_t span, size_t rest, int bad) {
    switch (bad) {
        case MODEL_NET_BAD_TYPE: {
            put_le32(msg, MODEL_NET_RNDIS_INIT);
            break;
        }
        case MODEL_NET_BAD_MSG_SHORT: {
            put_le32(msg + 4, RNDIS_PACKET_HEADER_LEN - 4);
            break;
        }
        case MODEL_NET_BAD_MSG_LONG: {
            put_le32(msg + 4, rest + 4);
            break;
        }
        case MODEL_NET_BAD_DATA_ALIGN: {
            put_le32(msg + 8, RNDIS_DATA_OFFSET + 2);
            break;
        }
        case MODEL_NET_BAD_DATA_OFFSET: {
            put_le32(msg + 8, span);
            break;
        }
        case MODEL_NET_BAD_DATA_LENGTH: {
            put_le32(msg + 12, span - RNDIS_PACKET_HEADER_LEN + 4);
            break;
        }
        default: {
            break;
        }
    }
}

// Queued frames in REMOTE_NDIS_PACKET_MSG messages back to back ([MS-RNDIS]
// v20130118, 2.2.14), as many as fit; SIZE_MAX where the first fits in none
// and is dropped.
static size_t rndis_encode(struct model_net *net, uint8_t *data, size_t length) {
    struct model_net_rx *e = rx_at(net, 0);
    size_t count;
    size_t total = 0;
    size_t off = 0;

    if (e->raw) {
        size_t n = give(data, length, rx_bytes(net, 0), e->len);
        rx_pop(net, 1);
        return n;
    }
    for (count = rx_group(net, NTB_MAX_GROUP); count != 0; count--) {
        total = rndis_size(net, count);
        if (total <= length) {
            break;
        }
    }
    if (count == 0) {
        net->rx_dropped++;
        rx_pop(net, 1);
        return SIZE_MAX;
    }
    memset(data, 0, total);
    for (size_t i = 0; i < count; i++) {
        uint8_t *msg = data + off;
        size_t len = rx_at(net, i)->len;
        size_t span = rndis_span(net, i, count);
        put_le32(msg, MODEL_NET_RNDIS_PACKET);
        put_le32(msg + 4, span);
        put_le32(msg + 8, RNDIS_DATA_OFFSET);
        put_le32(msg + 12, len);
        memcpy(msg + RNDIS_PACKET_HEADER_LEN, rx_bytes(net, i), len);
        rndis_bad(msg, span, total - off, rx_at(net, i)->bad);
        off += span;
    }
    net->rx_frames += count;
    rx_pop(net, count);
    return total;
}

static int bulk_in(struct model_net *net, uint8_t *data, size_t length, size_t *actual) {
    struct model_net_fault f;
    bool faulty;
    size_t n;

    if (!net->rx_zlp && !rx_due(net)) {
        return MODEL_PENDING;
    }
    faulty = fault_take(net, MODEL_NET_ON_BULK_IN, 0, 0, &f);
    if (faulty && fault_status(&f) != TENDRIL_OK) {
        return fault_status(&f);
    }
    if (net->rx_zlp) {
        net->rx_zlp = false;
        *actual = 0;
        return TENDRIL_OK;
    }
    switch (net->framing) {
        case MODEL_NET_NCM: {
            n = ncm_encode(net, data, length);
            break;
        }
        case MODEL_NET_RNDIS: {
            n = rndis_encode(net, data, length);
            break;
        }
        default: {
            n = ecm_encode(net, data, length);
            break;
        }
    }
    if (n == SIZE_MAX) {
        return MODEL_PENDING;
    }
    if (faulty && f.action == MODEL_NET_FAULT_SHORT) {
        n = min_size(n, f.value);
    }
    *actual = n;
    return TENDRIL_OK;
}

// Notifications

static void event_push(
    struct model_net *net,
    int type,
    const uint8_t *data,
    size_t len,
    uint32_t delay_ms
) {
    if (net->ev_count == MODEL_NET_EVENTS || len > MODEL_NET_EVENT_SIZE) {
        return;
    }
    struct model_net_event *e = &net->events[(net->ev_head + net->ev_count) % MODEL_NET_EVENTS];
    e->type = type;
    e->delay_ms = delay_ms;
    e->len = len;
    give(e->data, len, data, len);
    net->ev_count++;
}

static bool event_due(struct model_net *net) {
    if (!net->ev_marked) {
        net->ev_mark = glue_time();
        net->ev_marked = true;
    }
    if (net->ev_count == 0) {
        return false;
    }
    if (net->ev_given != 0) {
        return true;
    }
    uint64_t delay = (uint64_t)net->events[net->ev_head].delay_ms * NS_PER_MS;
    return glue_time() >= net->ev_mark + delay;
}

static void event_pop(struct model_net *net) {
    net->ev_head = (net->ev_head + 1) % MODEL_NET_EVENTS;
    net->ev_count--;
    net->ev_given = 0;
    net->ev_mark = glue_time();
}

static int interrupt_in(struct model_net *net, uint8_t *data, size_t length, size_t *actual) {
    static const uint8_t available[8] = { NOTIFY_TYPE, NOTIFY_RESPONSE_AVAILABLE };
    struct model_net_fault f;

    // Messages and the loss of state take effect as they become due.
    while (event_due(net) && net->events[net->ev_head].type != MODEL_NET_EVENT_NOTIFY) {
        struct model_net_event *e = &net->events[net->ev_head];
        if (e->type == MODEL_NET_EVENT_RNDIS) {
            response_push(net, e->data, e->len);
        } else {
            net->lost = true;
            net->filter = 0;
            net->mc_count = 0;
        }
        event_pop(net);
    }
    bool notify = event_due(net);
    bool announce = net->kind == MODEL_NET_RNDIS && net->resp_count > net->resp_notified;
    if (!notify && !announce) {
        return MODEL_PENDING;
    }
    if (fault_take(net, MODEL_NET_ON_INTERRUPT, 0, 0, &f) && fault_status(&f) != TENDRIL_OK) {
        return fault_status(&f);
    }
    if (notify) {
        struct model_net_event *e = &net->events[net->ev_head];
        size_t n = min_size(e->len - net->ev_given, length);
        memcpy(data, e->data + net->ev_given, n);
        net->ev_given += n;
        if (net->ev_given == e->len) {
            event_pop(net);
        }
        *actual = n;
        return TENDRIL_OK;
    }
    // RESPONSE_AVAILABLE (CDC 1.2, 6.3.2)
    *actual = give(data, length, available, sizeof(available));
    net->resp_notified++;
    return TENDRIL_OK;
}

static int net_transfer(
    struct model_device *model,
    uint8_t address,
    uint16_t stream,
    uint8_t *data,
    size_t length,
    size_t *actual
) {
    struct model_net *net = model->ctx;
    (void)stream;
    switch (address) {
        case EP_BULK_OUT: {
            return bulk_out(net, data, length, actual);
        }
        case EP_BULK_IN: {
            return bulk_in(net, data, length, actual);
        }
        case EP_INTR: {
            return interrupt_in(net, data, length, actual);
        }
        case EP2_BULK_OUT: {
            *actual = length;
            return TENDRIL_OK;
        }
        case EP2_BULK_IN:
        case EP2_INTR: {
            return MODEL_PENDING;
        }
        default: {
            return TENDRIL_ERR_STALL;
        }
    }
}

// A port reset takes the device back to its state at power-up; its story
// starts again from the next ask.
static void net_reset(struct model_device *model) {
    struct model_net *net = model->ctx;
    net->resets++;
    net->initialised = false;
    net->lost = false;
    net->halted = false;
    net->resp_head = 0;
    net->resp_count = 0;
    net->resp_notified = 0;
    net->resp_hold = false;
    net->ntb_format = 0;
    net->ntb_input_size = 0;
    net->data_alt = 0;
    net->rx_given = 0;
    net->rx_zlp = false;
    net->rx_marked = false;
    net->ev_given = 0;
    net->ev_marked = false;
    net->rx_sequence = 0;
    net->sent_sequenced = false;
}

static const struct model_ops net_ops = { net_control, net_transfer, net_reset };

void model_net_init(struct model_net *net, int kind, uint32_t layout, int speed) {
    static const struct model_net_ntb_params ntb = { 0x0001, 16384, 4, 0, 4, 16384, 4, 0, 4, 0 };
    static const uint8_t mac[MAC_LEN] = { 0x02, 0, 0, 0, 0, 0x01 };
    static const uint8_t rndis_codes[] = { 0xe0, 0x01, 0x03 };
    static const uint8_t huawei_codes[] = { TENDRIL_CLASS_VENDOR, 0x02, 0x16 };

    memset(net, 0, sizeof(struct model_net));
    net->kind = kind;
    net->framing = kind;
    net->layout = layout;
    net->vendor = 0x1234;
    net->product = (uint16_t)(0x0500 + kind);
    if ((layout & MODEL_NET_SINGLE) != 0 && (layout & MODEL_NET_CRC32) != 0) {
        // MOTOROLA2 USBLAN
        net->vendor = 0x22b8;
        net->product = 0x600c;
    } else if ((layout & MODEL_NET_SINGLE) != 0) {
        // ACERLABS M5632
        net->vendor = 0x0402;
        net->product = 0x5632;
    } else if ((layout & MODEL_NET_CRC32) != 0) {
        // SHARP SL5500
        net->vendor = 0x04dd;
        net->product = 0x8004;
    } else if ((layout & MODEL_NET_HUAWEI) != 0) {
        net->vendor = 0x12d1;
        net->product = 0x1506;
    }
    net->bcd_device = 0x0100;
    if ((layout & MODEL_NET_HUAWEI) != 0) {
        memcpy(net->codes, huawei_codes, sizeof(huawei_codes));
    } else {
        memcpy(net->codes, rndis_codes, sizeof(rndis_codes));
    }
    net->mac_index = 1;
    net->data_iface = 1;
    net->data_number = 1;
    net->iad_count = 2;
    net->max_segment = 1514;
    net->mc_filters = 16;
    // Packet filter, network address, and maximum datagram size requests.
    net->ncm_caps = 0x0b;
    net->intr_packet = kind == MODEL_NET_RNDIS ? 8 : 16;
    memcpy(net->mac_text, "020000000001", sizeof("020000000001"));
    memcpy(net->serial, "NET0001", sizeof("NET0001"));
    net->ntb = ntb;
    net->max_datagram = 1514;
    memcpy(net->mac, mac, MAC_LEN);
    net->media_up = true;
    net->link_speed = 1000000;
    net->frame_size = 1500;
    net->list_size = 32;
    net->max_packets = 8;
    net->max_transfer = 16384;
    net->align = 2;
    net->crc32 = kind != MODEL_NET_RNDIS && (layout & MODEL_NET_CRC32) != 0;
    net->rx_batch = 1;
    net->configs[0] = net->config;
    net->device.ops = &net_ops;
    net->device.ctx = net;
    net->device.speed = speed;
    net->device.device = net->device_desc;
    net->device.configs = net->configs;
    net->device.num_configs = 1;
    model_net_build(net);
}

void model_net_link(struct model_net *net, bool up, uint32_t delay_ms) {
    if (net->kind == MODEL_NET_RNDIS) {
        uint32_t status = up ? MODEL_NET_RNDIS_MEDIA_CONNECT : MODEL_NET_RNDIS_MEDIA_DISCONNECT;
        model_net_rndis_status(net, status, delay_ms);
        return;
    }
    uint8_t n[8] = { NOTIFY_TYPE, NOTIFY_NETWORK_CONNECTION, up ? 1 : 0 };
    event_push(net, MODEL_NET_EVENT_NOTIFY, n, sizeof(n), delay_ms);
}

void model_net_speed(
    struct model_net *net,
    uint32_t down_bps,
    uint32_t up_bps,
    uint32_t delay_ms
) {
    if (net->kind == MODEL_NET_RNDIS) {
        // A status buffer of the two rates, in 100 bit/s.
        uint8_t m[RNDIS_INDICATE_LEN + 8] = { 0 };
        put_le32(m, MODEL_NET_RNDIS_INDICATE);
        put_le32(m + 4, sizeof(m));
        put_le32(m + 8, MODEL_NET_RNDIS_LINK_SPEED_CHANGE);
        put_le32(m + 12, 8);
        put_le32(m + 16, RNDIS_INDICATE_LEN - 8);
        put_le32(m + 20, down_bps / 100);
        put_le32(m + 24, up_bps / 100);
        event_push(net, MODEL_NET_EVENT_RNDIS, m, sizeof(m), delay_ms);
        return;
    }
    // DLBitRate, then ULBitRate (CDC 1.2, 6.3.3, Table 21)
    uint8_t n[16] = { NOTIFY_TYPE, NOTIFY_SPEED_CHANGE, 0, 0, 0, 0, 8, 0 };
    put_le32(n + 8, down_bps);
    put_le32(n + 12, up_bps);
    event_push(net, MODEL_NET_EVENT_NOTIFY, n, sizeof(n), delay_ms);
}

void model_net_notify(struct model_net *net, const uint8_t *data, size_t len, uint32_t delay_ms) {
    event_push(net, MODEL_NET_EVENT_NOTIFY, data, len, delay_ms);
}

void model_net_rndis_message(
    struct model_net *net,
    const uint8_t *msg,
    size_t len,
    uint32_t delay_ms
) {
    event_push(net, MODEL_NET_EVENT_RNDIS, msg, len, delay_ms);
}

void model_net_rndis_status(struct model_net *net, uint32_t status, uint32_t delay_ms) {
    uint8_t m[RNDIS_INDICATE_LEN] = { 0 };
    put_le32(m, MODEL_NET_RNDIS_INDICATE);
    put_le32(m + 4, sizeof(m));
    put_le32(m + 8, status);
    event_push(net, MODEL_NET_EVENT_RNDIS, m, sizeof(m), delay_ms);
}

void model_net_rndis_keepalive(struct model_net *net, uint32_t id, uint32_t delay_ms) {
    uint8_t m[12] = { 0 };
    put_le32(m, MODEL_NET_RNDIS_KEEPALIVE);
    put_le32(m + 4, sizeof(m));
    put_le32(m + 8, id);
    event_push(net, MODEL_NET_EVENT_RNDIS, m, sizeof(m), delay_ms);
}

void model_net_rndis_halt(struct model_net *net, uint32_t delay_ms) {
    uint8_t m[12] = { 0 };
    put_le32(m, MODEL_NET_RNDIS_HALT);
    put_le32(m + 4, sizeof(m));
    event_push(net, MODEL_NET_EVENT_RNDIS, m, sizeof(m), delay_ms);
}

void model_net_lose_state(struct model_net *net, uint32_t delay_ms) {
    event_push(net, MODEL_NET_EVENT_LOSE, NULL, 0, delay_ms);
}

const uint8_t *model_net_sent_frame(struct model_net *net, size_t index, size_t *len) {
    if (index >= net->sent_kept) {
        *len = 0;
        return NULL;
    }
    *len = net->sent[index].len;
    return net->sent_pool + net->sent[index].off;
}

size_t model_net_requests(struct model_net *net, uint8_t request) {
    size_t count = 0;
    for (size_t i = 0; i < net->log_count && i < MODEL_NET_LOG; i++) {
        const struct model_net_request *r = &net->log[i];
        if ((r->request_type & TENDRIL_TYPE_MASK) == TENDRIL_TYPE_CLASS && r->request == request) {
            count++;
        }
    }
    return count;
}

size_t model_net_rndis_requests(struct model_net *net, uint32_t type, uint32_t oid) {
    size_t count = 0;
    for (size_t i = 0; i < net->log_count && i < MODEL_NET_LOG; i++) {
        const struct model_net_request *r = &net->log[i];
        if (r->request == MODEL_NET_SEND_ENCAPSULATED && r->rndis_type == type
         && (oid == 0 || r->oid == oid)) {
            count++;
        }
    }
    return count;
}
