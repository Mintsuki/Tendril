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

// Devices for the fake controller: descriptors and the standard requests, with
// the rest left to each model's operations, and hubs.

#ifndef HOST__MODEL_H
#define HOST__MODEL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// Answers a transfer with nothing yet, as a device that NAKs does.
#define MODEL_PENDING (-10000)
// From an intercept, leaves the request to the usual handling.
#define MODEL_PASS (-10001)

// A setup packet, in CPU byte order.
struct model_setup {
    uint8_t request_type;
    uint8_t request;
    uint16_t value;
    uint16_t index;
    uint16_t length;
};

struct model_device;

struct model_ops {
    // A control request the standard handling leaves: the OUT data in `data`,
    // or room there for `length` IN bytes, how many given in *actual.
    int (*control)(
        struct model_device *model,
        const struct model_setup *setup,
        uint8_t *data,
        size_t length,
        size_t *actual
    );
    // A transfer on another endpoint, `address` with its direction bit, the
    // same way.
    int (*transfer)(
        struct model_device *model,
        uint8_t address,
        uint16_t stream,
        uint8_t *data,
        size_t length,
        size_t *actual
    );
    // The device's port reset it.
    void (*reset)(struct model_device *model);
};

// A tape of answers, as model_stream reads them: each starts with a byte whose
// low 3 bits pick it. A data answer gives its length, in 2 bytes where bit 3
// is set and in 1 byte otherwise, then its bytes, which only IN transfers
// carry. A pending one with bit 3 set is a run, and its next byte is how many
// more asks it answers.
#define MODEL_TAPE_DATA 0
#define MODEL_TAPE_STALL 5
#define MODEL_TAPE_IO 6
#define MODEL_TAPE_PENDING 7
#define MODEL_TAPE_LONG 8

struct model_tape {
    uint8_t *data;
    size_t room;
    size_t size;
    bool full;
    // Where the count of the pending run that the last answer joined is.
    bool in_run;
    size_t run;
};

struct model_hub;

#define MODEL_HUB_PORTS 15

struct model_device {
    const struct model_ops *ops;
    void *ctx;
    int speed;
    // The device descriptor, the configurations with their subordinate
    // descriptors, string n at strings[n - 1], and an optional BOS.
    const uint8_t *device;
    const uint8_t *const *configs;
    size_t num_configs;
    const char *const *strings;
    size_t num_strings;
    const uint8_t *bos;
    // Kept by the standard requests: the address, the configuration value, the
    // interfaces' alternate settings, and the halted endpoints, bit n for OUT
    // endpoint n and bit n + 16 for IN.
    uint8_t address;
    uint8_t configuration;
    uint8_t alts[32];
    uint32_t halted;
    bool remote_wakeup;
    // Set for hub models.
    struct model_hub *hub;
    size_t requests;
    // Set to record every answer a stream would give in the model's place.
    struct model_tape *tape;
    // Set to see every control request first, standard ones included: a status
    // or MODEL_PENDING answers it, MODEL_PASS leaves it to the rest.
    int (*intercept)(
        struct model_device *model,
        const struct model_setup *setup,
        uint8_t *data,
        size_t length,
        size_t *actual
    );
    // Set to record on `tape` the answers of the standard handling and the
    // routes through hubs too (see model_route()), as a stream that answers
    // everything replays them; the models of a tree share their tape. The
    // pending run that the model's last answer joined is its own.
    bool tape_all;
    bool tape_in_run;
    size_t tape_run;
    // Set for a model that stands in for a hub without a model_hub, as such a
    // stream does: the devices behind its ports, from 1, and what tells
    // model_route() whether a port passes transfers on, or is suspended.
    struct model_device *children[MODEL_HUB_PORTS + 1];
    bool (*route_answer)(struct model_device *model);
    // What model_route() and model_route_asleep() told of each port since the
    // model last answered, bit n for port n, where they keep it.
    uint32_t routes_known;
    uint32_t routes_open;
    uint32_t sleeps_known;
    uint32_t sleeps_on;
};

// The device behind port `port` of `hub` that a transfer reaches, or NULL
// where the port passes none on, being disabled or empty. A model_hub's ports
// pass transfers on while enabled. One that records everything, or that stands
// in for a hub, tells it once until it next answers anything or
// model_route_forget(), and a model_hub that records everything records it.
struct model_device *model_route(struct model_device *hub, size_t port);
// Whether port `port` of `hub` is suspended, told as model_route() tells.
bool model_route_asleep(struct model_device *hub, size_t port);
// Forgets what model_route() told of `hub`, after a test changed its ports.
void model_route_forget(struct model_device *hub);

// The total length of a configuration descriptor.
size_t model_config_length(const uint8_t *config);

// Puts a byte on `tape`, as a test that records more than answers does.
void model_tape_byte(struct model_tape *tape, uint8_t byte);

// A canned answer that model_rules_intercept() gives: to the requests of
// `model`, or of any model where NULL, of bmRequestType `type` and bRequest
// `request`, and of wValue `value` and wIndex `index` unless -1, `skip` of
// them let through first, then `count` of them, or all for SIZE_MAX, answered
// with `status`: TENDRIL_OK gives `reply`, of `reply_size` bytes, and
// MODEL_PENDING holds a request as long as the rule lasts, as the controller
// asks again.
struct model_rule {
    struct model_device *model;
    uint8_t type;
    uint8_t request;
    int value;
    int index;
    size_t skip;
    size_t count;
    int status;
    const uint8_t *reply;
    size_t reply_size;
    // The requests the rule answered.
    size_t seen;
};

#define MODEL_RULES 8

extern struct model_rule model_rules[MODEL_RULES];

void model_rules_clear(void);
// An intercept (see model_device) that follows model_rules.
int model_rules_intercept(
    struct model_device *model,
    const struct model_setup *setup,
    uint8_t *data,
    size_t length,
    size_t *actual
);

// A control transfer to the device; a status, or MODEL_PENDING.
int model_control(
    struct model_device *model,
    const struct model_setup *setup,
    uint8_t *data,
    size_t length,
    size_t *actual
);
// A transfer on another endpoint; a halted one stalls until cleared.
int model_transfer(
    struct model_device *model,
    uint8_t address,
    uint16_t stream,
    uint8_t *data,
    size_t length,
    size_t *actual
);
// An isochronous packet on endpoint `address`, which halts nothing; a status,
// or MODEL_PENDING for one the model leaves empty.
int model_iso(
    struct model_device *model,
    uint8_t address,
    uint8_t *data,
    size_t length,
    size_t *actual
);
void model_reset(struct model_device *model);
// The bit of endpoint `address` in `halted`.
uint32_t model_halt_bit(uint8_t address);

struct model_hub_port {
    struct model_device *child;
    bool powered;
    bool enabled;
    bool suspended;
    bool resetting;
    bool over_current;
    uint64_t reset_end;
    uint16_t change;
    // A SuperSpeed hub's port: its link state, TENDRIL_SS_LINK_*, and whether
    // the reset under way is a warm one.
    uint8_t link;
    bool warm;
    // Resets end with the port disabled, or never end.
    bool reset_disables;
    bool reset_hangs;
    // The indicator selector last set, or 0.
    uint8_t indicator;
};

struct model_hub {
    struct model_device device;
    size_t num_ports;
    struct model_hub_port ports[MODEL_HUB_PORTS];
    uint8_t device_desc[18];
    uint8_t config[25];
    uint8_t hub_desc[12];
    const uint8_t *configs[1];
    // Requests left unanswered: SET_FEATURE(PORT_POWER), and GET_STATUS of a
    // port.
    bool hold_power;
    bool hold_status;
    // A SuperSpeed hub, its configuration having an endpoint companion.
    bool superspeed;
    uint8_t ss_config[31];
    // wHubStatus and wHubChange.
    uint16_t hub_status;
    uint16_t hub_change;
    // SET_HUB_DEPTH's value, or 0xffff before one.
    uint16_t depth;
    // TT requests: how many, and the last one's bRequest, wValue, and wIndex.
    size_t tt_requests;
    uint8_t tt_request;
    uint16_t tt_value;
    uint16_t tt_index;
};

// The hub models' own operations, for models that wrap them.
extern const struct model_ops model_hub_ops;

// A USB 2.0 hub of `num_ports` ports, self-powered, its ports switched one by
// one, or a USB 3 hub's SuperSpeed side at TENDRIL_SPEED_SUPER.
void model_hub_init(struct model_hub *hub, size_t num_ports, int speed);
// Plugs `child` into `port`, from 1, or unplugs what is there with NULL.
void model_hub_plug(struct model_hub *hub, size_t port, struct model_device *child);
struct model_device *model_hub_child(struct model_hub *hub, size_t port);
// Raises or ends an over-current on `port`.
void model_hub_over_current(struct model_hub *hub, size_t port, bool on);
bool model_hub_suspended(struct model_hub *hub, size_t port);
// The device on `port` signals a remote wakeup; false where it is not
// suspended or was not allowed to.
bool model_hub_wake(struct model_hub *hub, size_t port);
// Sets wHubStatus and raises the wHubChange bits `change` (USB 2.0 11.24.2.6).
void model_hub_status_change(struct model_hub *hub, uint16_t status, uint16_t change);

#endif
