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

// A mass storage device: logical units of RAM disk behind Bulk-Only, CBI, CB,
// or UAS without streams, answering SCSI commands, with faults armed before or
// during a run.

#ifndef HOST__MODEL_MSC_H
#define HOST__MODEL_MSC_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <host/model.h>

// Transports. A UAS device also has a Bulk-Only setting 0, but with
// MODEL_MSC_UAS_ONLY.
#define MODEL_MSC_BBB 0
#define MODEL_MSC_CBI 1
#define MODEL_MSC_CB 2
#define MODEL_MSC_UAS 3

// Layouts of the configuration, for model_msc_layout().
#define MODEL_MSC_PLAIN ((uint32_t)0)
// An alternate setting 0 without endpoints, of interface protocol
// alt0_protocol, comes before the one in use.
#define MODEL_MSC_ALT_FIRST ((uint32_t)1 << 0)
#define MODEL_MSC_UAS_ONLY ((uint32_t)1 << 1)
// The UAS command pipe's endpoint is an IN one, which no host can use.
#define MODEL_MSC_UAS_BROKEN ((uint32_t)1 << 2)
// A second configuration, the first being an auto-install CD-ROM: while it is
// active, the device has one unit, a CD-ROM drive.
#define MODEL_MSC_AUTO_CDROM ((uint32_t)1 << 3)
// The UAS setting has an interrupt endpoint, and bulk ones without pipe usage
// descriptors, besides its pipes.
#define MODEL_MSC_UAS_EXTRA ((uint32_t)1 << 4)
// The Bulk-Only, CBI, or CB setting lacks its bulk OUT endpoint.
#define MODEL_MSC_NO_BULK_OUT ((uint32_t)1 << 5)

#define MODEL_MSC_LUNS 16
#define MODEL_MSC_FAULTS 32
#define MODEL_MSC_CONFIG 128
// The bytes of each unit's blocks that are kept: blocks past them read as
// model_msc_pattern() and drop what is written to them.
#define MODEL_MSC_STORE ((size_t)1024 * 1024)
#define MODEL_MSC_IUS 4
#define MODEL_MSC_IU 48

// Faults of commands: each hits the commands of its operation code, or every
// one with MODEL_MSC_ANY, as the command block arrives.
#define MODEL_MSC_ANY (-1)
// The command fails with sense data `value`, as MODEL_MSC_SENSE() makes it.
#define MODEL_MSC_FAULT_SENSE 1
// UAS: the command ends with SCSI status `value`, and no sense data.
#define MODEL_MSC_FAULT_STATUS 2
// The command block (CBW, ADSC, or command IU) stalls, never gets an answer,
// or meets a bus error. A Bulk-Only device then stalls both bulk pipes, or
// waits on them, until reset recovery.
#define MODEL_MSC_FAULT_COMMAND_STALL 3
#define MODEL_MSC_FAULT_COMMAND_PENDING 4
#define MODEL_MSC_FAULT_COMMAND_IO 5
// Bulk-Only: the CBW is taken for an invalid one.
#define MODEL_MSC_FAULT_INVALID 6
// The data stage stalls, or meets a bus error, after `bytes` bytes, failing
// the command with ABORTED COMMAND; never gets an answer; or moves `bytes`
// bytes at most, the residue telling the rest.
#define MODEL_MSC_FAULT_DATA_STALL 7
#define MODEL_MSC_FAULT_DATA_IO 8
#define MODEL_MSC_FAULT_DATA_PENDING 9
#define MODEL_MSC_FAULT_DATA_SHORT 10
// The status stage (CSW, interrupt, or sense IU) stalls `value` times, 0 for
// every time; never gets an answer; meets a bus error; or gives `bytes` bytes.
#define MODEL_MSC_FAULT_STATUS_STALL 11
#define MODEL_MSC_FAULT_STATUS_PENDING 12
#define MODEL_MSC_FAULT_STATUS_IO 13
#define MODEL_MSC_FAULT_STATUS_SHORT 14
// The CSW's signature is `value`, its tag another than the CBW's, its status
// `value` (2 for a phase error), or its residue `value`. On CBI, the status is
// the interrupt's second byte, or with MODEL_MSC_FAULT_INTR_TYPE its first.
#define MODEL_MSC_FAULT_CSW_SIGNATURE 15
#define MODEL_MSC_FAULT_CSW_TAG 16
#define MODEL_MSC_FAULT_CSW_STATUS 17
#define MODEL_MSC_FAULT_CSW_RESIDUE 18
#define MODEL_MSC_FAULT_INTR_TYPE 19
// UAS: a RESPONSE IU of response code `value` answers the command; `value` IUs
// of another tag, at least one, come before its own; the ready IU is the wrong
// one, or with `value` 1 comes twice; or the device ends the command with
// ABORTED COMMAND after its ready IU, moving no data.
#define MODEL_MSC_FAULT_RESPONSE 20
#define MODEL_MSC_FAULT_STRAY 21
#define MODEL_MSC_FAULT_READY_WRONG 22
#define MODEL_MSC_FAULT_DATA_ABORT 23

// Faults of requests, which hit the requests of their kind: GET MAX LUN
// stalls, never gets an answer, or gives no data; the reset (Bulk-Only Mass
// Storage Reset, or CBI's command block reset) stalls or never gets an answer,
// until a port reset; the Shuttle request stalls; and UAS task management
// fails with response code `value`, never gets an answer, until the next,
// leaves the IUs of the tasks it ended to come first, or stalls.
#define MODEL_MSC_FAULT_MAX_LUN_STALL 32
#define MODEL_MSC_FAULT_MAX_LUN_PENDING 33
#define MODEL_MSC_FAULT_MAX_LUN_EMPTY 34
#define MODEL_MSC_FAULT_RESET_STALL 35
#define MODEL_MSC_FAULT_RESET_PENDING 36
#define MODEL_MSC_FAULT_SHUTTLE_STALL 37
#define MODEL_MSC_FAULT_TM_FAIL 38
#define MODEL_MSC_FAULT_TM_PENDING 39
#define MODEL_MSC_FAULT_TM_STRAY 40
#define MODEL_MSC_FAULT_TM_STALL 41

#define MODEL_MSC_SENSE(key, asc, ascq) \
    ((uint32_t)(key) << 16 | (uint32_t)(asc) << 8 | (uint32_t)(ascq))

struct model_msc_fault {
    int kind;
    int opcode;
    // Matching commands or requests let through first, then how many are hit,
    // SIZE_MAX for all.
    size_t skip;
    size_t count;
    uint32_t value;
    size_t bytes;
};

struct model_msc_lun {
    // Peripheral device type: 0x00 direct access, 0x05 CD-ROM, 0x1f none.
    uint8_t type;
    bool removable;
    bool present;
    bool write_protected;
    size_t block_size;
    uint64_t blocks;
    // The block length READ CAPACITY gives, if not block_size, as CD drives
    // give a raw sector's.
    size_t reported_block_size;
    char vendor[9];
    char product[17];
    char revision[5];
    // Media access commands answered NOT READY, becoming ready, before the
    // unit is ready, and whether it waits for START STOP UNIT.
    size_t not_ready;
    bool start_required;
    // A unit attention to report once.
    bool ua;
    uint8_t ua_asc;
    uint8_t ua_ascq;
    // After this many reads and writes, the medium changes, or goes, raising a
    // unit attention; 0 for never.
    size_t change_after;
    bool change_removes;
    uint8_t sense_key;
    uint8_t sense_asc;
    uint8_t sense_ascq;
    uint8_t *store;
    size_t store_blocks;
    bool prevent;
    size_t reads;
    size_t writes;
    size_t flushes;
    size_t starts;
    size_t ejects;
};

struct model_msc {
    struct model_device device;
    uint8_t device_desc[18];
    uint8_t config[MODEL_MSC_CONFIG];
    uint8_t config2[MODEL_MSC_CONFIG];
    const uint8_t *configs[2];
    int wire;
    uint8_t subclass;
    uint8_t protocol;
    uint8_t alt0_protocol;
    uint32_t layout;
    size_t num_luns;
    struct model_msc_lun luns[MODEL_MSC_LUNS];
    // GET MAX LUN's answer, or -1 for the last unit's number.
    int max_lun;
    // How much of INQUIRY's and REQUEST SENSE's data the device has.
    size_t inquiry_length;
    size_t sense_length;
    // Descriptor format sense data, rather than fixed format, and either given
    // for a deferred error.
    bool descriptor_sense;
    bool deferred_sense;
    // Commands refused as ILLEGAL REQUEST, and READ CAPACITY (10) giving the
    // block count in place of the last block's address.
    bool no_mode_sense6;
    bool no_mode_sense10;
    bool no_read_capacity16;
    bool no_sync_cache;
    bool capacity_off_by_one;
    // An IN data stage that ends short stalls rather than ending with a short
    // packet; OUT data that a failed command did not want is taken rather than
    // stalled.
    bool stall_short;
    bool take_unwanted;
    // CBI: a failed command's ADSC stalls.
    bool adsc_stall;
    // INQUIRY reports a pending unit attention, with its data, and REQUEST
    // SENSE leaves the unit attention pending.
    bool inquiry_ua;
    bool sense_keeps_ua;
    // A port reset raises POWER ON RESET on every unit.
    bool ua_on_reset;
    // UAS: REPORT LUNS gives flat space addresses, and an entry of two levels
    // and a duplicate besides.
    bool flat_luns;
    bool odd_luns;
    struct model_msc_fault faults[MODEL_MSC_FAULTS];
    size_t num_faults;
    // The command under way, private to the model.
    int phase;
    int dir;
    uint8_t cdb[16];
    size_t lun;
    uint32_t tag;
    bool host_in;
    size_t host_len;
    size_t host_pos;
    bool good;
    uint8_t scsi_status;
    uint8_t status;
    uint8_t key;
    uint8_t asc;
    uint8_t ascq;
    size_t dev_len;
    size_t dev_pos;
    size_t moved;
    bool mismatch;
    bool disk;
    uint64_t lba;
    uint8_t buf[512];
    uint32_t active;
    size_t status_stalls;
    bool hung;
    bool needs_reset;
    uint8_t held_request;
    uint8_t ius[MODEL_MSC_IUS][MODEL_MSC_IU];
    size_t iu_sizes[MODEL_MSC_IUS];
    bool iu_final[MODEL_MSC_IUS];
    size_t iu_head;
    size_t iu_count;
    size_t strays;
    bool uas_command_hold;
    uint16_t uas_hold_tag;
    // What the host did.
    size_t commands;
    size_t counts[256];
    size_t resets;
    size_t port_resets;
    size_t max_lun_requests;
    size_t shuttle_requests;
    size_t invalid_cbws;
    size_t tm_requests;
    uint8_t tm_function;
};

// A device of transport `wire` at `speed`, with one unit: a direct access disk
// of 2048 blocks of 512 bytes, its medium present. Free it with
// model_msc_free().
void model_msc_init(struct model_msc *msc, int wire, int speed);
void model_msc_free(struct model_msc *msc);
void model_msc_set_ids(struct model_msc *msc, uint16_t vendor, uint16_t product, uint16_t bcd);
void model_msc_set_interface(struct model_msc *msc, uint8_t subclass, uint8_t protocol);
void model_msc_layout(struct model_msc *msc, uint32_t layout);
// Unit `lun`, from 0, of `blocks` blocks of `block_size` bytes, whose medium
// is present and holds model_msc_pattern(); the device has units up to it.
void model_msc_lun(
    struct model_msc *msc,
    size_t lun,
    uint8_t type,
    size_t block_size,
    uint64_t blocks
);
// A fault hitting the next command or request it matches, once, to adjust.
struct model_msc_fault *model_msc_fault(struct model_msc *msc, int kind, int opcode);
void model_msc_unit_attention(struct model_msc *msc, size_t lun, uint8_t asc, uint8_t ascq);
// The medium is inserted, swapped, or removed, raising MEDIUM CHANGED.
void model_msc_change(struct model_msc *msc, size_t lun, bool present);
// What byte `offset` of block `lba` of unit `lun` holds at first.
uint8_t model_msc_pattern(size_t lun, uint64_t lba, size_t offset);
// Byte `offset` of block `lba` of unit `lun` as the device holds it.
uint8_t model_msc_byte(struct model_msc *msc, size_t lun, uint64_t lba, size_t offset);

#endif
