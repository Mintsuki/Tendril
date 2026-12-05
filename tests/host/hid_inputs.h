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

// The inputs of fuzz_hid, and the seeds that start it off.
//
// An input is 8 bytes of header, a 16-bit little-endian report descriptor
// length and the descriptor, a byte of length and the feature report that
// GET_REPORT gives, a count of operations to run before the device is plugged
// in, then the operations, each a byte that picks it and its arguments.
// Missing bytes read as 0.

#ifndef HOST__HID_INPUTS_H
#define HOST__HID_INPUTS_H

#include <stddef.h>
#include <stdint.h>

// Header byte 0: the callbacks registered and the driver's flags. Without
// HID_INPUTS_CB_TRACK, attach and detach are left out.
#define HID_INPUTS_CB_TRACK 0x01
#define HID_INPUTS_CB_REPORT 0x02
#define HID_INPUTS_CB_KEY 0x04
#define HID_INPUTS_CB_POINTER 0x08
#define HID_INPUTS_CB_CONTROL 0x10
#define HID_INPUTS_CB_DIGITISER 0x20
#define HID_INPUTS_CB_BOOT_PROTOCOL 0x40

// Header byte 1: the interface protocol in bits 0 and 1, the subclass, 0, 1,
// 2, or 1 again, in bits 2 and 3, and these.
#define HID_INPUTS_SUBCLASS_SHIFT 2
#define HID_INPUTS_NOT_HID 0x10
#define HID_INPUTS_NO_IN 0x20
#define HID_INPUTS_OUT 0x40
#define HID_INPUTS_STALL_GET_REPORT 0x80

// Header byte 2: the quirks of the device's own IDs (TENDRIL_HID_QUIRK_*), or,
// with HID_INPUTS_BUILTIN, the IDs of built-in quirk table row n, for n in
// bits 0 and 1.
#define HID_INPUTS_QUIRKS 0x1f
#define HID_INPUTS_BUILTIN 0x80

// Header byte 3: the speed (low, full, high, high) in bits 0 and 1, the
// endpoints' wMaxPacketSize (the speed's, 8, 64, or header byte 4) in bits 2
// and 3, and their bInterval (1, 4, 10, or 255) in bits 4 and 5.
#define HID_INPUTS_PACKET_SHIFT 2
#define HID_INPUTS_INTERVAL_SHIFT 4

// Header byte 5: where the HID descriptor goes, before the endpoints, after
// them, nowhere, or behind one without a report descriptor's entry, in bits 0
// and 1, and these: an entry of a physical descriptor first, bNumDescriptors
// from header byte 6, wDescriptorLength off by header byte 7, signed, a
// bLength too short for an entry, and a second interface like the first, of
// endpoints 0x83 and 0x04, whose input comes from the same reports.
#define HID_INPUTS_AFTER_ENDPOINTS 1
#define HID_INPUTS_NO_HID_DESCRIPTOR 2
#define HID_INPUTS_BARE_FIRST 3
#define HID_INPUTS_PHYSICAL 0x04
#define HID_INPUTS_RAW_COUNT 0x08
#define HID_INPUTS_LENGTH_DELTA 0x10
#define HID_INPUTS_SHORT 0x20
#define HID_INPUTS_TWO 0x40

// Operations, and their arguments:
// - REPORT: a length byte and the input report, which the device gives next.
// - RUN: the controller runs for 1 to 256 ms.
// - CONTROL_ANSWER, TRANSFER_ANSWER: an answer (see below) the device gives in
//   place of its own to the next control request it is left, or to the next
//   transfer on its interrupt endpoints.
// - LEDS: the LEDs set.
// - GET_REPORT, SET_REPORT: the report type, which with bit 6 is bits 0 to 5
//   and else bits 0 and 1, its ID, a 16-bit size, of which bits 0 to 9 count
//   but with bit 7 of the type, and 4 bytes of data.
// - SUSPEND (with remote wakeup in bit 0 of its byte), RESUME, RESET,
//   CONFIGURE (to the configuration of its byte modulo 3): the device's, each
//   taking a byte.
// - UNPLUG, PLUG; FAIL_ALLOC, of the 1st to 32nd allocation from there by its
//   byte; FAIL_SUBMIT: of the 1st to 8th submission by its first byte, 1 to 4
//   of them by its second, with a status its third picks, completing later
//   with bit 7 of it.
// - ACTION: an action (see below) and its 4 bytes, which the next callback
//   takes, after those before it, up to 4 of them.
// - WAKE: the device signals a remote wakeup. SLEEP: system sleep, with remote
//   wakeup in bit 0 of its byte. HC_FAIL: the controller fails.
// - FEATURE: GET_REPORT stalls with bit 0 of its first byte, and else gives
//   the feature report of the length its second byte gives and the bytes
//   after.
// - HOLD_CLEAR: the device leaves the clears of a halt unanswered for as many
//   asks as its byte.
#define HID_INPUTS_OP_REPORT 0
#define HID_INPUTS_OP_RUN 1
#define HID_INPUTS_OP_CONTROL_ANSWER 2
#define HID_INPUTS_OP_TRANSFER_ANSWER 3
#define HID_INPUTS_OP_LEDS 4
#define HID_INPUTS_OP_GET_REPORT 5
#define HID_INPUTS_OP_SET_REPORT 6
#define HID_INPUTS_OP_SUSPEND 7
#define HID_INPUTS_OP_RESUME 8
#define HID_INPUTS_OP_RESET 9
#define HID_INPUTS_OP_CONFIGURE 10
#define HID_INPUTS_OP_UNPLUG 11
#define HID_INPUTS_OP_PLUG 12
#define HID_INPUTS_OP_FAIL_ALLOC 13
#define HID_INPUTS_OP_FAIL_SUBMIT 14
#define HID_INPUTS_OP_ACTION 15
#define HID_INPUTS_OP_WAKE 16
#define HID_INPUTS_OP_SLEEP 17
#define HID_INPUTS_OP_HC_FAIL 18
#define HID_INPUTS_OP_FEATURE 19
#define HID_INPUTS_OP_HOLD_CLEAR 20
#define HID_INPUTS_OPS 21

// Answers: a byte that picks one, a byte of its count or status, and for DATA
// a length byte, of up to HID_INPUTS_ANSWER_DATA_MAX, and the data, which an
// IN request gets and an OUT one takes whole. PENDING leaves the request
// unanswered for as many asks as its count, then to the device, and STALL and
// IO answer as many more after the first.
#define HID_INPUTS_ANSWER_PASS 0
#define HID_INPUTS_ANSWER_STALL 1
#define HID_INPUTS_ANSWER_IO 2
#define HID_INPUTS_ANSWER_STATUS 3
#define HID_INPUTS_ANSWER_PENDING 4
#define HID_INPUTS_ANSWER_DATA 5
#define HID_INPUTS_ANSWERS 6
#define HID_INPUTS_ANSWER_DATA_MAX 64

// Actions a callback takes: LEDS, GET_REPORT, and SET_REPORT as the
// operations, from bytes 0 (the LEDs, or the type, modulo 4), 1 (the ID), and
// 2 and 3 (the size, of 15 bits); the device operations; UNPLUG, which polls
// the controller 4 times after; POLL, up to 63 times, the clock moving a
// millisecond each; and FAIL_ALLOC.
#define HID_INPUTS_ACT_NONE 0
#define HID_INPUTS_ACT_LEDS 1
#define HID_INPUTS_ACT_GET_REPORT 2
#define HID_INPUTS_ACT_SET_REPORT 3
#define HID_INPUTS_ACT_SUSPEND 4
#define HID_INPUTS_ACT_RESUME 5
#define HID_INPUTS_ACT_RESET 6
#define HID_INPUTS_ACT_CONFIGURE 7
#define HID_INPUTS_ACT_UNPLUG 8
#define HID_INPUTS_ACT_POLL 9
#define HID_INPUTS_ACT_FAIL_ALLOC 10
#define HID_INPUTS_ACTS 11

// Seed `index` into `out`, of room `room`, naming it in *name; its size, or 0
// once there are no more, or where it does not fit.
size_t hid_inputs_seed(size_t index, uint8_t *out, size_t room, const char **name);

#endif
