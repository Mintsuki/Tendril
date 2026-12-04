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

// An Ethernet adapter speaking CDC ECM, CDC NCM, or RNDIS: its descriptors,
// its class requests and RNDIS messages, frames queued for it to receive and
// those the host sent, decoded, notifications, and faults to inject. All of a
// story, frames, notifications, and faults, can be set before it is plugged
// in, items becoming due a delay after the one before them on their endpoint,
// or after the host first asks on it.

#ifndef HOST__MODEL_NET_H
#define HOST__MODEL_NET_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <host/model.h>

#define MODEL_NET_ECM 0
#define MODEL_NET_NCM 1
#define MODEL_NET_RNDIS 2

// Layouts, bits of `layout`

// No notification endpoint.
#define MODEL_NET_NO_INTERRUPT ((uint32_t)1 << 0)
// No Union Functional Descriptor, nor for RNDIS a Call Management one.
#define MODEL_NET_NO_UNION_DESC ((uint32_t)1 << 1)
// An interface association groups the two interfaces.
#define MODEL_NET_IAD ((uint32_t)1 << 2)
// RNDIS: a Call Management Functional Descriptor names the data interface.
#define MODEL_NET_CALL_MGMT ((uint32_t)1 << 3)
// No Ethernet Networking Functional Descriptor.
#define MODEL_NET_NO_ETH_DESC ((uint32_t)1 << 4)
// The Ethernet Networking Functional Descriptor follows the data interface.
#define MODEL_NET_ETH_ELSEWHERE ((uint32_t)1 << 5)
// ECM under the MDLM subclass.
#define MODEL_NET_MDLM ((uint32_t)1 << 6)
// ECM on one interface, with the IDs of a NO_UNION quirk row.
#define MODEL_NET_SINGLE ((uint32_t)1 << 7)
// ECM frames end with a CRC-32, with the IDs of a CRC32 quirk row.
#define MODEL_NET_CRC32 ((uint32_t)1 << 8)
// NCM under Huawei's vendor codes.
#define MODEL_NET_HUAWEI ((uint32_t)1 << 9)
// The data interface's only alternate setting has the bulk endpoints.
#define MODEL_NET_DATA_ALT0 ((uint32_t)1 << 10)
// The data interface has no bulk OUT endpoint.
#define MODEL_NET_NO_BULK ((uint32_t)1 << 11)
// A second communications interface names the same data interface.
#define MODEL_NET_SHARED_DATA ((uint32_t)1 << 12)
// RNDIS: the bulk endpoints in alternate setting 1, after an empty setting 0.
#define MODEL_NET_DATA_ALT1 ((uint32_t)1 << 13)
// The bulk IN endpoint is numbered 0, which the core leaves out.
#define MODEL_NET_EP_ZERO ((uint32_t)1 << 14)
// The bulk OUT endpoint is numbered 0.
#define MODEL_NET_EP_ZERO_OUT ((uint32_t)1 << 15)
// Descriptors too short for what they are come before the real ones, and a
// 2-byte one ends the communications interface's.
#define MODEL_NET_ODD_DESCS ((uint32_t)1 << 16)
// A second ECM or NCM function, of interfaces 2 and 3, iMACAddress 3, and
// endpoints that never answer.
#define MODEL_NET_TWO_FUNCTIONS ((uint32_t)1 << 17)

// Class requests (CDC 1.2, 6.2; CDC ECM 1.2, 6.2; CDC NCM 1.1 Errata 1, 7.2)
#define MODEL_NET_SEND_ENCAPSULATED 0x00
#define MODEL_NET_GET_ENCAPSULATED 0x01
#define MODEL_NET_SET_MULTICAST_FILTERS 0x40
#define MODEL_NET_SET_PACKET_FILTER 0x43
#define MODEL_NET_GET_NTB_PARAMETERS 0x80
#define MODEL_NET_GET_NET_ADDRESS 0x81
#define MODEL_NET_SET_NET_ADDRESS 0x82
#define MODEL_NET_GET_NTB_FORMAT 0x83
#define MODEL_NET_SET_NTB_FORMAT 0x84
#define MODEL_NET_GET_NTB_INPUT_SIZE 0x85
#define MODEL_NET_SET_NTB_INPUT_SIZE 0x86
#define MODEL_NET_GET_MAX_DATAGRAM 0x87

// RNDIS messages, OIDs, and status values ([MS-RNDIS] v20130118, 2.2)
#define MODEL_NET_RNDIS_PACKET ((uint32_t)0x00000001)
#define MODEL_NET_RNDIS_INIT ((uint32_t)0x00000002)
#define MODEL_NET_RNDIS_HALT ((uint32_t)0x00000003)
#define MODEL_NET_RNDIS_QUERY ((uint32_t)0x00000004)
#define MODEL_NET_RNDIS_SET ((uint32_t)0x00000005)
#define MODEL_NET_RNDIS_RESET ((uint32_t)0x00000006)
#define MODEL_NET_RNDIS_INDICATE ((uint32_t)0x00000007)
#define MODEL_NET_RNDIS_KEEPALIVE ((uint32_t)0x00000008)
#define MODEL_NET_RNDIS_CMPLT ((uint32_t)0x80000000)
#define MODEL_NET_OID_MAXIMUM_FRAME_SIZE ((uint32_t)0x00010106)
#define MODEL_NET_OID_LINK_SPEED ((uint32_t)0x00010107)
#define MODEL_NET_OID_PACKET_FILTER ((uint32_t)0x0001010e)
#define MODEL_NET_OID_MEDIA_CONNECT_STATUS ((uint32_t)0x00010114)
#define MODEL_NET_OID_PERMANENT_ADDRESS ((uint32_t)0x01010101)
#define MODEL_NET_OID_CURRENT_ADDRESS ((uint32_t)0x01010102)
#define MODEL_NET_OID_MULTICAST_LIST ((uint32_t)0x01010103)
#define MODEL_NET_OID_MAXIMUM_LIST_SIZE ((uint32_t)0x01010104)
#define MODEL_NET_RNDIS_SUCCESS ((uint32_t)0x00000000)
#define MODEL_NET_RNDIS_FAILURE ((uint32_t)0xc0000001)
#define MODEL_NET_RNDIS_NOT_SUPPORTED ((uint32_t)0xc00000bb)
#define MODEL_NET_RNDIS_MEDIA_CONNECT ((uint32_t)0x4001000b)
#define MODEL_NET_RNDIS_MEDIA_DISCONNECT ((uint32_t)0x4001000c)
#define MODEL_NET_RNDIS_LINK_SPEED_CHANGE ((uint32_t)0x40010013)

// Fault targets

// A class request, `code` its bRequest.
#define MODEL_NET_ON_REQUEST 0
// A standard request the model answers itself: SET_INTERFACE.
#define MODEL_NET_ON_STANDARD 1
// GET_DESCRIPTOR of string `code`.
#define MODEL_NET_ON_STRING 2
// An RNDIS message from the host, `code` its type and `oid` the OID of a query
// or set, 0 for any.
#define MODEL_NET_ON_RNDIS 3
// A bulk IN transfer with something due, a bulk OUT transfer, and an interrupt
// transfer with something due.
#define MODEL_NET_ON_BULK_IN 4
#define MODEL_NET_ON_BULK_OUT 5
#define MODEL_NET_ON_INTERRUPT 6

// Any `code`.
#define MODEL_NET_ANY ((uint32_t)0xffffffff)

// Fault actions
#define MODEL_NET_FAULT_STALL 1
// No answer, as a device that NAKs; each ask counts.
#define MODEL_NET_FAULT_PENDING 2
#define MODEL_NET_FAULT_IO 3
// IN data cut to `value` bytes, or an RNDIS query's data to `value` bytes.
#define MODEL_NET_FAULT_SHORT 4
// A string descriptor of the wrong type.
#define MODEL_NET_FAULT_GARBLE 5
// RNDIS: the message is taken, but never answered.
#define MODEL_NET_FAULT_SILENT 6
// RNDIS: answered with status `value`.
#define MODEL_NET_FAULT_STATUS 7
// RNDIS: answered with another RequestID.
#define MODEL_NET_FAULT_WRONG_ID 8
// RNDIS: answered with a MessageLength below its type's least.
#define MODEL_NET_FAULT_TRUNCATE 9
// RNDIS: answered with a MessageLength past the bytes given.
#define MODEL_NET_FAULT_OVERLONG 10
// RNDIS: a query answered with its data outside the message.
#define MODEL_NET_FAULT_BAD_INFO 11
// RNDIS: the answer is not there yet at the first read.
#define MODEL_NET_FAULT_LATE 12
// RNDIS: answered with a completion of another type.
#define MODEL_NET_FAULT_WRONG_TYPE 13
// RNDIS: a REMOTE_NDIS_INDICATE_STATUS_MSG of status `value`, or a
// REMOTE_NDIS_HALT_MSG, comes before the answer.
#define MODEL_NET_FAULT_INDICATE_FIRST 14
#define MODEL_NET_FAULT_HALT_FIRST 15
// RNDIS: a query answered with its data's length past the message.
#define MODEL_NET_FAULT_BAD_INFO_LENGTH 16
// The transfer fails with status `value`.
#define MODEL_NET_FAULT_ERROR 17

struct model_net_fault {
    int target;
    uint32_t code;
    uint32_t oid;
    int action;
    uint32_t value;
    // Matching events let through first, then how many it applies to, 0 for
    // all.
    size_t skip;
    size_t times;
};

// Variants of the framing of received frames, bits of `rx_flags`

// NCM: the NDP comes before the datagrams.
#define MODEL_NET_RX_NDP_FIRST ((uint32_t)1 << 0)
// NCM: the datagrams are split over two NDPs.
#define MODEL_NET_RX_TWO_NDPS ((uint32_t)1 << 1)
// NCM: each datagram ends with its CRC, under the NCM1 signature.
#define MODEL_NET_RX_CRC ((uint32_t)1 << 2)
// NCM: wBlockLength is 0.
#define MODEL_NET_RX_ZERO_BLOCK ((uint32_t)1 << 3)
// NCM: NTB-32, whatever the host selected.
#define MODEL_NET_RX_NTB32 ((uint32_t)1 << 4)
// RNDIS: padding shorter than a header follows the messages.
#define MODEL_NET_RX_PAD ((uint32_t)1 << 5)

// Malformed framings, `rx_bad`. Those of an NTB come from its first frame;
// those of a datagram or message, from its own.
#define MODEL_NET_BAD_NONE 0
#define MODEL_NET_BAD_NTH_SIGNATURE 1
// The transfer stops inside the NTH.
#define MODEL_NET_BAD_NTH_SHORT 2
// wBlockLength past the transfer.
#define MODEL_NET_BAD_BLOCK_LENGTH 3
// wNdpIndex inside the NTH, or too close to the end of the block for an NDP.
#define MODEL_NET_BAD_NDP_INDEX_LOW 4
#define MODEL_NET_BAD_NDP_INDEX_HIGH 5
#define MODEL_NET_BAD_NDP_SIGNATURE 6
// wLength below an NDP16's least, or past the block.
#define MODEL_NET_BAD_NDP_SHORT 7
#define MODEL_NET_BAD_NDP_LONG 8
// wNextNdpIndex back to the NDP itself.
#define MODEL_NET_BAD_NDP_LOOP 9
// Eight empty NDPs come before the one that lists the datagrams.
#define MODEL_NET_BAD_NDP_MANY 10
// wDatagramIndex inside the NTH.
#define MODEL_NET_BAD_DATAGRAM_INDEX 11
// wDatagramLength past the block.
#define MODEL_NET_BAD_DATAGRAM_BEYOND 12
// wDatagramIndex 0, which ends the list.
#define MODEL_NET_BAD_DATAGRAM_NULL 13
// The entry of a datagram after the first spans from the first datagram to the
// end of the block.
#define MODEL_NET_BAD_DATAGRAM_OVERLAP 14
#define MODEL_NET_BAD_TYPE 15
// MessageLength below a header, or past the transfer.
#define MODEL_NET_BAD_MSG_SHORT 16
#define MODEL_NET_BAD_MSG_LONG 17
// DataOffset not a multiple of 4, or past the message.
#define MODEL_NET_BAD_DATA_ALIGN 18
#define MODEL_NET_BAD_DATA_OFFSET 19
// DataLength past the message.
#define MODEL_NET_BAD_DATA_LENGTH 20
// ECM: the CRC is wrong.
#define MODEL_NET_BAD_CRC 21
// wNdpIndex past the block.
#define MODEL_NET_BAD_NDP_INDEX_PAST 22
// The NDP's wLength leaves its null entry out.
#define MODEL_NET_BAD_NDP_NO_NULL 23
// wDatagramLength 0, which ends the list, or wDatagramIndex past the block.
#define MODEL_NET_BAD_DATAGRAM_EMPTY 24
#define MODEL_NET_BAD_DATAGRAM_PAST 25

// GET_NTB_PARAMETERS (CDC NCM 1.1 Errata 1, 7.2.1, Table 7-3)
struct model_net_ntb_params {
    uint16_t formats;
    uint32_t in_max;
    uint16_t in_divisor;
    uint16_t in_remainder;
    uint16_t in_align;
    uint32_t out_max;
    uint16_t out_divisor;
    uint16_t out_remainder;
    uint16_t out_align;
    uint16_t out_datagrams;
};

// A frame, or raw bytes, for a bulk IN transfer.
struct model_net_rx {
    size_t off;
    size_t len;
    uint32_t delay_ms;
    uint32_t flags;
    int bad;
    bool raw;
    // Shares the transfer of the frame before it.
    bool joins;
};

#define MODEL_NET_EVENT_NOTIFY 0
#define MODEL_NET_EVENT_RNDIS 1
#define MODEL_NET_EVENT_LOSE 2

#define MODEL_NET_EVENT_SIZE 256

// Bytes for the interrupt endpoint, an RNDIS message it announces, or the
// device losing its state.
struct model_net_event {
    int type;
    uint32_t delay_ms;
    size_t len;
    uint8_t data[MODEL_NET_EVENT_SIZE];
};

struct model_net_request {
    uint8_t request_type;
    uint8_t request;
    uint16_t value;
    uint16_t index;
    uint16_t length;
    // SEND_ENCAPSULATED_COMMAND: the message's type, and the OID of a query or
    // set.
    uint32_t rndis_type;
    uint32_t oid;
};

// A frame the host sent, in the transfer counted `xfer` from 0.
struct model_net_sent {
    size_t off;
    size_t len;
    size_t xfer;
};

#define MODEL_NET_CONFIG 256
#define MODEL_NET_STRING 40
#define MODEL_NET_FAULTS 16
#define MODEL_NET_RX 64
#define MODEL_NET_POOL 65536
#define MODEL_NET_EVENTS 32
#define MODEL_NET_RESPONSES 16
#define MODEL_NET_RESPONSE 256
#define MODEL_NET_LOG 256
#define MODEL_NET_MC 64
#define MODEL_NET_SENT 256

struct model_net {
    struct model_device device;
    int kind;
    // The framing of the bulk endpoints, the kind's unless changed.
    int framing;
    uint8_t device_desc[18];
    uint8_t config[MODEL_NET_CONFIG];
    const uint8_t *configs[1];

    // What the descriptors say, which model_net_build() takes up.
    uint16_t vendor;
    uint16_t product;
    uint16_t bcd_device;
    uint32_t layout;
    // The communications interface's class codes under RNDIS and Huawei
    // layouts.
    uint8_t codes[3];
    // iMACAddress, 0 for none.
    uint8_t mac_index;
    // The numbers of the communications and data interfaces, the interface the
    // Union or Call Management descriptor names, and the interface
    // association's first interface and count.
    uint8_t comm_number;
    uint8_t data_iface;
    uint8_t data_number;
    uint8_t iad_first;
    uint8_t iad_count;
    uint16_t max_segment;
    uint16_t mc_filters;
    uint8_t ncm_caps;
    uint8_t intr_packet;

    // What the device answers: its strings, its NTB parameters and largest
    // datagram, and for RNDIS, its station address and OIDs and the fields of
    // REMOTE_NDIS_INITIALIZE_CMPLT.
    char mac_text[MODEL_NET_STRING];
    char serial[MODEL_NET_STRING];
    bool no_languages;
    struct model_net_ntb_params ntb;
    uint16_t max_datagram;
    uint8_t mac[6];
    bool media_up;
    uint32_t link_speed;
    uint32_t frame_size;
    uint32_t list_size;
    uint32_t medium;
    uint32_t max_packets;
    uint32_t max_transfer;
    uint32_t align;
    bool crc32;

    struct model_net_fault faults[MODEL_NET_FAULTS];
    size_t num_faults;

    // Received frames: the framing of those queued from then on, and how many
    // queued with no delay may share a transfer where the framing allows.
    uint32_t rx_flags;
    int rx_bad;
    size_t rx_batch;
    struct model_net_rx rx[MODEL_NET_RX];
    size_t rx_head;
    size_t rx_count;
    uint8_t rx_pool[MODEL_NET_POOL];
    size_t rx_used;
    uint64_t rx_mark;
    bool rx_marked;
    // ECM: the bytes of the first frame given so far, and a zero-length packet
    // owed after a frame that filled a transfer.
    size_t rx_given;
    bool rx_zlp;
    uint16_t rx_sequence;
    size_t rx_frames;
    size_t rx_dropped;

    struct model_net_event events[MODEL_NET_EVENTS];
    size_t ev_head;
    size_t ev_count;
    uint64_t ev_mark;
    bool ev_marked;
    size_t ev_given;

    // RNDIS messages for GET_ENCAPSULATED_RESPONSE, and how many of them have
    // been announced.
    uint8_t responses[MODEL_NET_RESPONSES][MODEL_NET_RESPONSE];
    size_t response_lens[MODEL_NET_RESPONSES];
    size_t resp_head;
    size_t resp_count;
    size_t resp_notified;
    bool resp_hold;

    // What the host did: its class requests and RNDIS messages, the packet
    // filter and multicast list, NTB format and input size, network address,
    // and data interface setting it set, and its RNDIS state.
    struct model_net_request log[MODEL_NET_LOG];
    size_t log_count;
    uint32_t filter;
    size_t filter_sets;
    uint8_t mc[MODEL_NET_MC * 6];
    size_t mc_count;
    size_t mc_sets;
    uint16_t ntb_format;
    uint32_t ntb_input_size;
    uint8_t net_address[6];
    bool net_address_set;
    uint8_t data_alt;
    bool initialised;
    bool lost;
    bool halted;
    size_t keepalives;
    size_t keepalive_replies;
    uint32_t keepalive_reply_id;
    size_t rndis_resets;
    size_t resets;

    // Frames the host sent, as their framing decodes, the transfers that
    // carried them, the most frames one carried, and the framing errors.
    struct model_net_sent sent[MODEL_NET_SENT];
    size_t sent_count;
    size_t sent_kept;
    uint8_t sent_pool[MODEL_NET_POOL];
    size_t sent_used;
    size_t sent_xfers;
    size_t sent_most;
    size_t sent_errors;
    uint16_t sent_sequence;
    bool sent_sequenced;
};

// An adapter of `kind` and `layout`, with the IDs of the quirk rows the layout
// needs and its descriptors built with the defaults: station address
// 02:00:00:00:00:01, a 1514-byte segment, 16 multicast filters, NTB parameters
// of 16 KiB, and for RNDIS, link up at 100 Mbit/s.
void model_net_init(struct model_net *net, int kind, uint32_t layout, int speed);
// Builds the descriptors again after a change to what they say.
void model_net_build(struct model_net *net);

void model_net_fault(struct model_net *net, const struct model_net_fault *fault);

// Queues a frame to receive, in the framing of the model's kind.
void model_net_receive(struct model_net *net, const uint8_t *frame, size_t len, uint32_t delay_ms);
// Queues the bytes of a bulk IN transfer as they are.
void model_net_receive_raw(
    struct model_net *net,
    const uint8_t *data,
    size_t len,
    uint32_t delay_ms
);

// NetworkConnection and ConnectionSpeedChange (CDC 1.2, 6.3), or for RNDIS the
// media and link speed indications.
void model_net_link(struct model_net *net, bool up, uint32_t delay_ms);
void model_net_speed(struct model_net *net, uint32_t down_bps, uint32_t up_bps, uint32_t delay_ms);
// Bytes for the interrupt endpoint, split over transfers where they must be.
void model_net_notify(struct model_net *net, const uint8_t *data, size_t len, uint32_t delay_ms);

// RNDIS: a message the device sends unasked, with RESPONSE_AVAILABLE, and
// those of REMOTE_NDIS_INDICATE_STATUS_MSG, REMOTE_NDIS_KEEPALIVE_MSG, and
// REMOTE_NDIS_HALT_MSG.
void model_net_rndis_message(
    struct model_net *net,
    const uint8_t *msg,
    size_t len,
    uint32_t delay_ms
);
void model_net_rndis_status(struct model_net *net, uint32_t status, uint32_t delay_ms);
void model_net_rndis_keepalive(struct model_net *net, uint32_t id, uint32_t delay_ms);
void model_net_rndis_halt(struct model_net *net, uint32_t delay_ms);
// The device forgets its packet filter and multicast list, and fails
// keepalives until it is reset.
void model_net_lose_state(struct model_net *net, uint32_t delay_ms);

// Sent frame `index`, of `*len` bytes, or NULL.
const uint8_t *model_net_sent_frame(struct model_net *net, size_t index, size_t *len);
// How many class requests `request` the log holds, and RNDIS messages of
// `type` and, unless 0, of `oid`.
size_t model_net_requests(struct model_net *net, uint8_t request);
size_t model_net_rndis_requests(struct model_net *net, uint32_t type, uint32_t oid);

#endif
