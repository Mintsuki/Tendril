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

// A serial adapter of a chip chosen at init: a CDC ACM function, or an FTDI,
// Prolific PL2303, WCH CH34x, or Silicon Labs CP210x part. It delivers the
// data and status changes queued for it, records what is written to it and the
// requests it gets, decodes the line each chip is set to, and fails the
// transfers its faults pick. All of it may be set before it is plugged in.

#ifndef HOST__MODEL_SERIAL_H
#define HOST__MODEL_SERIAL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <host/model.h>

// Chips
#define MODEL_SERIAL_ACM 0
#define MODEL_SERIAL_FT_SIO 1
#define MODEL_SERIAL_FT232A 2
#define MODEL_SERIAL_FT232B 3
#define MODEL_SERIAL_FT2232D 4
#define MODEL_SERIAL_FT232R 5
#define MODEL_SERIAL_FT2232H 6
#define MODEL_SERIAL_FT4232H 7
#define MODEL_SERIAL_FT232H 8
#define MODEL_SERIAL_FT230X 9
#define MODEL_SERIAL_PL2303 10
#define MODEL_SERIAL_PL2303_HX 11
#define MODEL_SERIAL_PL2303_HXD 12
#define MODEL_SERIAL_PL2303_TA 13
#define MODEL_SERIAL_PL2303_TB 14
#define MODEL_SERIAL_PL2303_HXN 15
#define MODEL_SERIAL_CH340 16
#define MODEL_SERIAL_CH341 17
#define MODEL_SERIAL_CH343 18
#define MODEL_SERIAL_CP2102 19
#define MODEL_SERIAL_CP2105 20
#define MODEL_SERIAL_CP2108 21
#define MODEL_SERIAL_FT2233HP 22
#define MODEL_SERIAL_FT4233HP 23
#define MODEL_SERIAL_FT2232HP 24
#define MODEL_SERIAL_FT4232HP 25
#define MODEL_SERIAL_FT233HP 26
#define MODEL_SERIAL_FT232HP 27
#define MODEL_SERIAL_FT4232HA 28

// CDC ACM layouts: the control and data interfaces as one; no Call Management
// descriptor, one too short to read, or one naming an interface the function
// lacks; no Union descriptor; Abstract Control Management capabilities without
// the line requests, which the function then stalls, or without SendBreak, or
// with the Comm Feature requests; call management over the data interface; the
// data endpoints in alternate setting 1, with the interrupt endpoint where the
// interfaces are one; the data interface before the control one; an interface
// of no class before or after the function's, or for any chip after its own;
// and notifications in 8-byte packets.
#define MODEL_SERIAL_ONE_INTERFACE ((uint32_t)1 << 0)
#define MODEL_SERIAL_NO_CM ((uint32_t)1 << 1)
#define MODEL_SERIAL_SHORT_CM ((uint32_t)1 << 2)
#define MODEL_SERIAL_BAD_CM ((uint32_t)1 << 3)
#define MODEL_SERIAL_NO_UNION ((uint32_t)1 << 4)
#define MODEL_SERIAL_NO_LINE ((uint32_t)1 << 5)
#define MODEL_SERIAL_NO_BREAK ((uint32_t)1 << 6)
#define MODEL_SERIAL_COMM_FEATURE ((uint32_t)1 << 7)
#define MODEL_SERIAL_CM_OVER_DATA ((uint32_t)1 << 8)
#define MODEL_SERIAL_DATA_ALT ((uint32_t)1 << 9)
#define MODEL_SERIAL_DATA_FIRST ((uint32_t)1 << 10)
#define MODEL_SERIAL_EXTRA_BEFORE ((uint32_t)1 << 11)
#define MODEL_SERIAL_EXTRA_AFTER ((uint32_t)1 << 12)
#define MODEL_SERIAL_NOTIFY_8 ((uint32_t)1 << 13)
// Any chip: no interrupt endpoint, no bulk OUT endpoint, and for a PL2303, the
// bulk endpoints on a second interface.
#define MODEL_SERIAL_NO_NOTIFY ((uint32_t)1 << 14)
#define MODEL_SERIAL_NO_OUT ((uint32_t)1 << 15)
#define MODEL_SERIAL_SPLIT ((uint32_t)1 << 16)
// CDC ACM: a class-specific descriptor too short for a subtype before the
// functional descriptors; no Abstract Control Management descriptor; a second
// control interface naming the same data interface; and alternate setting 1 of
// the data interface holding bulk IN and interrupt IN endpoints.
#define MODEL_SERIAL_RUNT ((uint32_t)1 << 17)
#define MODEL_SERIAL_NO_ACM_DESC ((uint32_t)1 << 18)
#define MODEL_SERIAL_SHARED_DATA ((uint32_t)1 << 19)
#define MODEL_SERIAL_ALT_NO_OUT ((uint32_t)1 << 20)
// FTDI: the interfaces numbered from 8.
#define MODEL_SERIAL_HIGH_NUMBERS ((uint32_t)1 << 21)
// CP210x: an A01 CP2102N, which takes the first byte of ulFlowReplace from
// ulXonLimit (CP2102N Errata revision 0.4, CP2102N_E104).
#define MODEL_SERIAL_CP2102N_A01 ((uint32_t)1 << 22)

#define MODEL_SERIAL_PORTS 4
#define MODEL_SERIAL_RX 4096
#define MODEL_SERIAL_TX 4096
#define MODEL_SERIAL_EVENTS 32
#define MODEL_SERIAL_PACKETS 16
#define MODEL_SERIAL_PACKET 64
#define MODEL_SERIAL_LOG 256
#define MODEL_SERIAL_FAULTS 16
#define MODEL_SERIAL_CONFIG 192

// Matches every value of a fault's field.
#define MODEL_SERIAL_ANY ((uint32_t)0x10000)

// A line as a chip runs it: the rate it was set to, worked out from what it
// was sent, and the TENDRIL_SERIAL_PARITY_* and TENDRIL_SERIAL_STOP_* values.
struct model_serial_line {
    uint32_t baud;
    uint8_t data_bits;
    uint8_t parity;
    uint8_t stop_bits;
    bool rtscts;
};

// TENDRIL_SERIAL_* bits, after `at` bytes of the data received.
struct model_serial_event {
    uint32_t bits;
    size_t at;
};

struct model_serial_port {
    // Endpoint addresses, with their direction bits, 0 where there is none,
    // and the interface carrying the port's data.
    uint8_t in_ep;
    uint8_t out_ep;
    uint8_t intr_ep;
    uint8_t interface;
    // Data to receive, and how much has been queued and taken in all. A bulk
    // IN transfer takes at most `rx_chunk` bytes, 0 for no limit; `rx_raw`
    // gives an FTDI port's bytes as queued, without status bytes.
    uint8_t rx[MODEL_SERIAL_RX];
    size_t rx_head;
    size_t rx_count;
    size_t rx_queued;
    size_t rx_taken;
    size_t rx_chunk;
    bool rx_raw;
    // Status changes that FTDI packets and CP210x modem status reads carry,
    // and the packets waiting on the interrupt endpoint.
    struct model_serial_event events[MODEL_SERIAL_EVENTS];
    size_t event_head;
    size_t event_count;
    uint8_t packets[MODEL_SERIAL_PACKETS][MODEL_SERIAL_PACKET];
    size_t packet_sizes[MODEL_SERIAL_PACKETS];
    size_t packet_head;
    size_t packet_count;
    // The line states, TENDRIL_SERIAL_DCD, DSR, RI, and CTS, that FTDI packets
    // and CP210x reads give, and those an FTDI port last sent.
    uint32_t lines;
    uint32_t lines_sent;
    // Written on bulk OUT, as much as fits, and the bytes and transfers in
    // all.
    uint8_t tx[MODEL_SERIAL_TX];
    size_t tx_count;
    size_t tx_total;
    size_t writes;
    // What the host set: the line, and how often the rate was, the modem
    // control lines, the break, a CP210x interface's enable, and an FTDI
    // port's latency timer.
    struct model_serial_line line;
    size_t line_sets;
    bool dtr;
    bool rts;
    bool brk;
    bool enabled;
    uint8_t latency;
};

// A request the model got, with its OUT data or IN answer, and the answer's
// status.
struct model_serial_request {
    struct model_setup setup;
    uint8_t data[16];
    size_t size;
    int status;
};

// Fails the control requests that match `type`, `request`, `value`, and
// `index`, or with `endpoint` set, the transfers on that endpoint, after
// letting `skip` of them through, `count` times, or every time for 0. The
// answer is TENDRIL_ERR_STALL, TENDRIL_ERR_IO, or another error; at most
// `length` bytes for TENDRIL_OK; or none for MODEL_PENDING, for `hold_ms` from
// the first, or for ever with 0, a control request then getting `then`, or its
// usual answer for TENDRIL_OK.
struct model_serial_fault {
    uint8_t endpoint;
    uint32_t type;
    uint8_t request;
    uint32_t value;
    uint32_t index;
    int status;
    size_t length;
    size_t skip;
    size_t count;
    uint64_t hold_ms;
    int then;
    // Kept by the model.
    size_t hits;
    bool holding;
    uint64_t hold_start;
};

struct model_serial {
    struct model_device device;
    int chip;
    int kind;
    uint32_t flags;
    size_t num_ports;
    struct model_serial_port ports[MODEL_SERIAL_PORTS];
    uint8_t device_desc[18];
    uint8_t config[MODEL_SERIAL_CONFIG];
    const uint8_t *configs[1];
    const char *strings[3];
    size_t bulk_packet;
    size_t intr_packet;
    // FTDI: wIndex numbers the ports from 1, and the 12 MHz reference.
    bool indexed;
    bool fast;
    // CDC ACM: the control interface, where its descriptor is in the
    // configuration, and the Abstract State set.
    uint8_t control_interface;
    size_t control_desc;
    // Where the descriptors of the interfaces of no class are.
    size_t extra_desc[2];
    size_t num_extra;
    uint16_t comm_feature;
    // PL2303: the last line coding.
    uint8_t coding[7];
    // CH34x: the version answered, and the registers.
    uint8_t ch_version;
    uint8_t regs[256];
    // The requests seen, as many as fit, and how many in all.
    struct model_serial_request log[MODEL_SERIAL_LOG];
    size_t log_count;
    size_t requests;
    struct model_serial_fault faults[MODEL_SERIAL_FAULTS];
    size_t num_faults;
    struct model_serial_fault spare;
    // A control request held, which the controller asks again.
    bool held;
    struct model_setup held_setup;
    uint64_t held_since;
    uint64_t held_ms;
    int held_then;
    size_t held_entry;
    // Requests and transfers the chip would not take as they came, and the
    // first of them.
    size_t errors;
    const char *error;
};

// A device of `chip`, at `speed`, laid out as `flags` say.
void model_serial_init(struct model_serial *serial, int chip, uint32_t flags, int speed);
void model_serial_set_ids(
    struct model_serial *serial,
    uint16_t vendor,
    uint16_t product,
    uint16_t bcd_device
);
// The class, subclass, and protocol of the (control) interface.
void model_serial_set_class(
    struct model_serial *serial,
    uint8_t class_code,
    uint8_t subclass,
    uint8_t protocol
);

// The class and subclass of the interfaces of no class.
void model_serial_set_extra(struct model_serial *serial, uint8_t class_code, uint8_t subclass);

// Queues data for port `port`, from 0, to receive.
void model_serial_receive(struct model_serial *serial, size_t port, const void *data, size_t len);
// Queues TENDRIL_SERIAL_* bits for the port to report, after the data queued
// so far, in its chip's form.
void model_serial_status(struct model_serial *serial, size_t port, uint32_t bits);
// Queues a packet for the port's interrupt endpoint as it is.
void model_serial_packet(
    struct model_serial *serial,
    size_t port,
    const uint8_t *data,
    size_t size
);

// A fault, of control requests of bRequest `request` or of the transfers on
// `endpoint`, its other fields to be changed as needed.
struct model_serial_fault *model_serial_fault_request(
    struct model_serial *serial,
    uint8_t request,
    int status
);
struct model_serial_fault *model_serial_fault_endpoint(
    struct model_serial *serial,
    uint8_t endpoint,
    int status
);
void model_serial_clear_faults(struct model_serial *serial);

void model_serial_clear_log(struct model_serial *serial);
// The next request of bRequest `request` logged from *from on, which moves
// past it, or NULL.
const struct model_serial_request *model_serial_next(
    const struct model_serial *serial,
    uint8_t request,
    size_t *from
);
size_t model_serial_count(const struct model_serial *serial, uint8_t request);

#endif
