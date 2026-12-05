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
#include <host/model.h>
#include <host/glue.h>

#define FEATURE_ENDPOINT_HALT 0
#define FEATURE_REMOTE_WAKEUP 1

static uint16_t get16(const uint8_t *p) {
    return (uint16_t)(p[0] | p[1] << 8);
}

size_t model_config_length(const uint8_t *config) {
    return get16(config + 2);
}

static void tape_put(struct model_tape *tape, uint8_t byte) {
    if (tape->size == tape->room) {
        tape->full = true;
        return;
    }
    tape->data[tape->size++] = byte;
}

void model_tape_byte(struct model_tape *tape, uint8_t byte) {
    if (!tape->full) {
        tape_put(tape, byte);
    }
}

static void record(
    struct model_device *model,
    int status,
    bool in,
    const uint8_t *data,
    size_t actual
) {
    struct model_tape *tape = model->tape;
    if (tape == NULL || tape->full) {
        return;
    }
    // A tape that several models share keeps a run for each of them, as each
    // stream replaying one counts its own.
    bool *in_run = model->tape_all ? &model->tape_in_run : &tape->in_run;
    size_t *run = model->tape_all ? &model->tape_run : &tape->run;
    if (status == MODEL_PENDING) {
        if (*in_run && tape->data[*run] != 0xff) {
            tape->data[*run]++;
            return;
        }
        tape_put(tape, MODEL_TAPE_PENDING | MODEL_TAPE_LONG);
        tape_put(tape, 0);
        *in_run = !tape->full;
        *run = tape->size - 1;
        return;
    }
    *in_run = false;
    if (status == TENDRIL_ERR_STALL) {
        tape_put(tape, MODEL_TAPE_STALL);
    } else if (status != TENDRIL_OK) {
        tape_put(tape, MODEL_TAPE_IO);
    } else if (!in) {
        tape_put(tape, MODEL_TAPE_DATA);
    } else {
        tape_put(tape, MODEL_TAPE_DATA | MODEL_TAPE_LONG);
        tape_put(tape, (uint8_t)actual);
        tape_put(tape, (uint8_t)(actual >> 8));
        for (size_t i = 0; i < actual; i++) {
            tape_put(tape, data[i]);
        }
    }
}

// What the model's own operations answer, which a stream answers in its place.
static int delegate_control(
    struct model_device *model,
    const struct model_setup *setup,
    uint8_t *data,
    size_t length,
    size_t *actual
) {
    int st = TENDRIL_ERR_STALL;
    if (model->ops != NULL && model->ops->control != NULL) {
        st = model->ops->control(model, setup, data, length, actual);
    }
    if (!model->tape_all) {
        record(model, st, (setup->request_type & TENDRIL_DIR_IN) != 0, data, *actual);
    }
    return st;
}

static size_t give(uint8_t *data, size_t length, const void *from, size_t size) {
    size_t n = size < length ? size : length;
    memcpy(data, from, n);
    return n;
}

static int string_descriptor(
    struct model_device *model,
    uint8_t index,
    uint8_t *data,
    size_t length,
    size_t *actual
) {
    uint8_t d[2 + 2 * 126];
    size_t size;
    if (index == 0) {
        static const uint8_t langids[] = { 4, TENDRIL_DT_STRING, 0x09, 0x04 };
        *actual = give(data, length, langids, sizeof(langids));
        return TENDRIL_OK;
    }
    if (index > model->num_strings || model->strings[index - 1] == NULL) {
        return TENDRIL_ERR_STALL;
    }
    const char *s = model->strings[index - 1];
    size_t n = strlen(s);
    n = n > 126 ? 126 : n;
    for (size_t i = 0; i < n; i++) {
        d[2 + 2 * i] = (uint8_t)s[i];
        d[3 + 2 * i] = 0;
    }
    size = 2 + 2 * n;
    d[0] = (uint8_t)size;
    d[1] = TENDRIL_DT_STRING;
    *actual = give(data, length, d, size);
    return TENDRIL_OK;
}

static int get_descriptor(
    struct model_device *model,
    const struct model_setup *setup,
    uint8_t *data,
    size_t length,
    size_t *actual
) {
    uint8_t type = (uint8_t)(setup->value >> 8);
    uint8_t index = (uint8_t)setup->value;
    switch (type) {
        case TENDRIL_DT_DEVICE: {
            *actual = give(data, length, model->device, 18);
            return TENDRIL_OK;
        }
        case TENDRIL_DT_CONFIGURATION: {
            if (index >= model->num_configs) {
                return TENDRIL_ERR_STALL;
            }
            const uint8_t *config = model->configs[index];
            *actual = give(data, length, config, model_config_length(config));
            return TENDRIL_OK;
        }
        case TENDRIL_DT_STRING: {
            if (model->strings == NULL) {
                break;
            }
            int st = string_descriptor(model, index, data, length, actual);
            if (!model->tape_all) {
                record(model, st, true, data, *actual);
            }
            return st;
        }
        case TENDRIL_DT_BOS: {
            if (model->bos == NULL) {
                return TENDRIL_ERR_STALL;
            }
            *actual = give(data, length, model->bos, get16(model->bos + 2));
            return TENDRIL_OK;
        }
        default: {
            break;
        }
    }
    return delegate_control(model, setup, data, length, actual);
}

struct model_rule model_rules[MODEL_RULES];

void model_rules_clear(void) {
    memset(model_rules, 0, sizeof(model_rules));
}

static bool rule_matches(
    const struct model_rule *r,
    const struct model_device *model,
    const struct model_setup *setup
) {
    return r->count != 0
        && (r->model == NULL || r->model == model)
        && r->type == setup->request_type
        && r->request == setup->request
        && (r->value < 0 || r->value == setup->value)
        && (r->index < 0 || r->index == setup->index);
}

int model_rules_intercept(
    struct model_device *model,
    const struct model_setup *setup,
    uint8_t *data,
    size_t length,
    size_t *actual
) {
    for (size_t i = 0; i < MODEL_RULES; i++) {
        struct model_rule *r = &model_rules[i];
        if (!rule_matches(r, model, setup)) {
            continue;
        }
        if (r->skip != 0) {
            r->skip--;
            continue;
        }
        if (r->count != SIZE_MAX) {
            r->count--;
        }
        r->seen++;
        if (r->status == TENDRIL_OK && r->reply != NULL) {
            *actual = give(data, length, r->reply, r->reply_size);
        }
        return r->status;
    }
    return MODEL_PASS;
}

static bool has_configuration(struct model_device *model, uint8_t value) {
    for (size_t i = 0; i < model->num_configs; i++) {
        if (model->configs[i][5] == value) {
            return true;
        }
    }
    return false;
}

uint32_t model_halt_bit(uint8_t address) {
    return (uint32_t)1 << ((address & 0x0f) + ((address & 0x80) != 0 ? 16 : 0));
}

// As its configuration says, or before it has one, its first: a device's power
// source does not wait for a configuration.
static bool self_powered(struct model_device *model) {
    for (size_t i = 0; i < model->num_configs; i++) {
        if (model->configuration == 0 || model->configs[i][5] == model->configuration) {
            return (model->configs[i][7] & 0x40) != 0;
        }
    }
    return false;
}

static int answer_control(
    struct model_device *model,
    const struct model_setup *setup,
    uint8_t *data,
    size_t length,
    size_t *actual
) {
    int st;
    if (model->intercept != NULL) {
        st = model->intercept(model, setup, data, length, actual);
        if (st != MODEL_PASS) {
            return st;
        }
    }
    if ((setup->request_type & TENDRIL_TYPE_MASK) != TENDRIL_TYPE_STANDARD) {
        goto other;
    }
    uint8_t recipient = setup->request_type & TENDRIL_RECIP_MASK;
    switch (setup->request) {
        case TENDRIL_REQ_GET_DESCRIPTOR: {
            if (recipient != TENDRIL_RECIP_DEVICE) {
                goto other;
            }
            return get_descriptor(model, setup, data, length, actual);
        }
        case TENDRIL_REQ_SET_ADDRESS: {
            model->address = (uint8_t)setup->value;
            return TENDRIL_OK;
        }
        case TENDRIL_REQ_SET_CONFIGURATION: {
            uint8_t value = (uint8_t)setup->value;
            if (value != 0 && !has_configuration(model, value)) {
                return TENDRIL_ERR_STALL;
            }
            model->configuration = value;
            memset(model->alts, 0, sizeof(model->alts));
            model->halted = 0;
            return TENDRIL_OK;
        }
        case TENDRIL_REQ_GET_CONFIGURATION: {
            *actual = give(data, length, &model->configuration, 1);
            return TENDRIL_OK;
        }
        case TENDRIL_REQ_SET_INTERFACE: {
            if (setup->index >= 32 || model->configuration == 0) {
                return TENDRIL_ERR_STALL;
            }
            model->alts[setup->index] = (uint8_t)setup->value;
            model->halted = 0;
            break;
        }
        case TENDRIL_REQ_GET_INTERFACE: {
            if (setup->index >= 32) {
                return TENDRIL_ERR_STALL;
            }
            *actual = give(data, length, &model->alts[setup->index], 1);
            return TENDRIL_OK;
        }
        case TENDRIL_REQ_GET_STATUS: {
            uint8_t status[] = { 0, 0 };
            if (recipient == TENDRIL_RECIP_DEVICE) {
                status[0] = (uint8_t)((self_powered(model) ? 1 : 0)
                                    | (model->remote_wakeup ? 2 : 0));
            } else if (recipient == TENDRIL_RECIP_ENDPOINT) {
                status[0] = (model->halted & model_halt_bit((uint8_t)setup->index)) != 0 ? 1 : 0;
            }
            *actual = give(data, length, status, sizeof(status));
            return TENDRIL_OK;
        }
        case TENDRIL_REQ_CLEAR_FEATURE:
        case TENDRIL_REQ_SET_FEATURE: {
            bool set = setup->request == TENDRIL_REQ_SET_FEATURE;
            if (recipient == TENDRIL_RECIP_ENDPOINT && setup->value == FEATURE_ENDPOINT_HALT) {
                if (set) {
                    model->halted |= model_halt_bit((uint8_t)setup->index);
                } else {
                    model->halted &= ~model_halt_bit((uint8_t)setup->index);
                }
                return TENDRIL_OK;
            }
            if (recipient == TENDRIL_RECIP_DEVICE && setup->value == FEATURE_REMOTE_WAKEUP) {
                model->remote_wakeup = set;
                return TENDRIL_OK;
            }
            break;
        }
        case TENDRIL_REQ_SET_SEL:
        case TENDRIL_REQ_SET_ISOCH_DELAY: {
            return TENDRIL_OK;
        }
        default: {
            break;
        }
    }
other:
    st = delegate_control(model, setup, data, length, actual);
    // A standard request the model leaves alone is taken as done.
    if (st == TENDRIL_ERR_STALL
     && (setup->request_type & TENDRIL_TYPE_MASK) == TENDRIL_TYPE_STANDARD
     && (setup->request == TENDRIL_REQ_SET_INTERFACE || setup->request == TENDRIL_REQ_SET_FEATURE
      || setup->request == TENDRIL_REQ_CLEAR_FEATURE)) {
        return TENDRIL_OK;
    }
    return st;
}

// What a hub tells of its ports may change once it answers anything.
static void route_stale(struct model_device *model) {
    model->routes_known = 0;
    model->sleeps_known = 0;
}

int model_control(
    struct model_device *model,
    const struct model_setup *setup,
    uint8_t *data,
    size_t length,
    size_t *actual
) {
    *actual = 0;
    model->requests++;
    route_stale(model);
    int st = answer_control(model, setup, data, length, actual);
    if (model->tape_all) {
        record(model, st, (setup->request_type & TENDRIL_DIR_IN) != 0, data, *actual);
    }
    return st;
}

int model_transfer(
    struct model_device *model,
    uint8_t address,
    uint16_t stream,
    uint8_t *data,
    size_t length,
    size_t *actual
) {
    *actual = 0;
    route_stale(model);
    if ((model->halted & model_halt_bit(address)) != 0) {
        return TENDRIL_ERR_STALL;
    }
    int st = MODEL_PENDING;
    if (model->ops != NULL && model->ops->transfer != NULL) {
        st = model->ops->transfer(model, address, stream, data, length, actual);
    }
    record(model, st, (address & 0x80) != 0, data, *actual);
    if (st == TENDRIL_ERR_STALL) {
        model->halted |= model_halt_bit(address);
    }
    return st;
}

int model_iso(
    struct model_device *model,
    uint8_t address,
    uint8_t *data,
    size_t length,
    size_t *actual
) {
    *actual = 0;
    route_stale(model);
    int st = MODEL_PENDING;
    if (model->ops != NULL && model->ops->transfer != NULL) {
        st = model->ops->transfer(model, address, 0, data, length, actual);
    }
    record(model, st, (address & 0x80) != 0, data, *actual);
    return st;
}

void model_reset(struct model_device *model) {
    model->address = 0;
    model->configuration = 0;
    memset(model->alts, 0, sizeof(model->alts));
    model->halted = 0;
    model->remote_wakeup = false;
    if (model->ops != NULL && model->ops->reset != NULL) {
        model->ops->reset(model);
    }
}

// Hubs

#define HUB_REQ_SET_HUB_DEPTH 12

static bool connected(const struct model_hub_port *p) {
    return p->child != NULL && p->powered;
}

// A SuperSpeed port's link trains with what is connected once it has power,
// and the port enables itself (USB 3.2 revision 1.1, 10.16.2.6).
static void train(struct model_hub *hub, struct model_hub_port *p) {
    if (!hub->superspeed) {
        return;
    }
    p->enabled = connected(p);
    p->link = connected(p) ? TENDRIL_SS_LINK_U0 : TENDRIL_SS_LINK_RX_DETECT;
}

static void finish_reset(struct model_hub *hub, struct model_hub_port *p) {
    if (!p->resetting || p->reset_hangs || glue_time() < p->reset_end) {
        return;
    }
    p->resetting = false;
    p->change |= TENDRIL_PORT_STAT_C_RESET;
    if (p->warm) {
        p->change |= TENDRIL_PORT_STAT_C_BH_RESET;
    }
    if (connected(p) && !p->reset_disables) {
        p->enabled = true;
        model_reset(p->child);
    }
    if (hub->superspeed) {
        p->link = p->enabled ? TENDRIL_SS_LINK_U0 : TENDRIL_SS_LINK_RX_DETECT;
    }
}

static uint16_t port_status(const struct model_hub *hub, const struct model_hub_port *p) {
    uint16_t st = 0;
    if (p->powered) {
        st |= hub->superspeed ? TENDRIL_SS_PORT_STAT_POWER : TENDRIL_PORT_STAT_POWER;
    }
    // A SuperSpeed hub's ports have no speed bits.
    if (connected(p)) {
        st |= TENDRIL_PORT_STAT_CONNECTION;
        if (!hub->superspeed && p->child->speed == TENDRIL_SPEED_LOW) {
            st |= TENDRIL_PORT_STAT_LOW_SPEED;
        } else if (!hub->superspeed && p->child->speed == TENDRIL_SPEED_HIGH) {
            st |= TENDRIL_PORT_STAT_HIGH_SPEED;
        }
    }
    if (p->enabled) {
        st |= TENDRIL_PORT_STAT_ENABLE;
    }
    if (p->suspended && !hub->superspeed) {
        st |= TENDRIL_PORT_STAT_SUSPEND;
    }
    if (p->resetting) {
        st |= TENDRIL_PORT_STAT_RESET;
    }
    if (p->over_current) {
        st |= TENDRIL_PORT_STAT_OVER_CURRENT;
    }
    if (hub->superspeed) {
        st |= (uint16_t)(p->link << TENDRIL_SS_PORT_STAT_LINK_STATE_SHIFT);
    }
    return st;
}

// SET_FEATURE(PORT_LINK_STATE) on a SuperSpeed hub's port.
static void set_link(struct model_hub_port *p, uint8_t link) {
    switch (link) {
        case TENDRIL_SS_LINK_U3: {
            if (p->enabled) {
                p->link = TENDRIL_SS_LINK_U3;
                p->suspended = true;
            }
            break;
        }
        case TENDRIL_SS_LINK_U0: {
            if (p->link == TENDRIL_SS_LINK_U3) {
                p->link = TENDRIL_SS_LINK_U0;
                p->suspended = false;
                p->change |= TENDRIL_PORT_STAT_C_LINK_STATE;
            }
            break;
        }
        case TENDRIL_SS_LINK_DISABLED: {
            p->link = TENDRIL_SS_LINK_DISABLED;
            p->enabled = false;
            p->suspended = false;
            break;
        }
        default: {
            p->link = link;
            if (link == TENDRIL_SS_LINK_RX_DETECT && connected(p)) {
                p->link = TENDRIL_SS_LINK_U0;
                p->enabled = true;
                p->change |= TENDRIL_PORT_STAT_C_CONNECTION;
            }
            break;
        }
    }
}

// The wPortChange bit that ClearPortFeature selector `f` clears, or 0.
static uint16_t change_bit(uint16_t f) {
    switch (f) {
        case TENDRIL_PORT_FEAT_C_CONNECTION:
        case TENDRIL_PORT_FEAT_C_ENABLE:
        case TENDRIL_PORT_FEAT_C_SUSPEND:
        case TENDRIL_PORT_FEAT_C_OVER_CURRENT:
        case TENDRIL_PORT_FEAT_C_RESET: {
            return (uint16_t)(1 << (f - TENDRIL_PORT_FEAT_C_CONNECTION));
        }
        case TENDRIL_PORT_FEAT_C_BH_RESET: {
            return TENDRIL_PORT_STAT_C_BH_RESET;
        }
        case TENDRIL_PORT_FEAT_C_LINK_STATE: {
            return TENDRIL_PORT_STAT_C_LINK_STATE;
        }
        case TENDRIL_PORT_FEAT_C_CONFIG_ERROR: {
            return TENDRIL_PORT_STAT_C_CONFIG_ERROR;
        }
        default: {
            return 0;
        }
    }
}

static int hub_port_feature(
    struct model_hub *hub,
    struct model_hub_port *p,
    bool set,
    uint16_t f,
    uint8_t param
) {
    if (set) {
        switch (f) {
            case TENDRIL_PORT_FEAT_POWER: {
                if (hub->hold_power) {
                    return MODEL_PENDING;
                }
                if (!p->powered && p->child != NULL) {
                    p->change |= TENDRIL_PORT_STAT_C_CONNECTION;
                }
                p->powered = true;
                train(hub, p);
                return TENDRIL_OK;
            }
            case TENDRIL_PORT_FEAT_RESET:
            case TENDRIL_PORT_FEAT_BH_RESET: {
                // A reset ends a suspend too.
                p->resetting = true;
                p->warm = f == TENDRIL_PORT_FEAT_BH_RESET;
                p->enabled = false;
                p->suspended = false;
                p->reset_end = glue_time() + (uint64_t)10 * 1000000;
                return TENDRIL_OK;
            }
            case TENDRIL_PORT_FEAT_SUSPEND: {
                p->suspended = p->enabled;
                return TENDRIL_OK;
            }
            case TENDRIL_PORT_FEAT_LINK_STATE: {
                set_link(p, param);
                return TENDRIL_OK;
            }
            case TENDRIL_PORT_FEAT_INDICATOR: {
                p->indicator = param;
                return TENDRIL_OK;
            }
            default: {
                return TENDRIL_OK;
            }
        }
    }
    switch (f) {
        case TENDRIL_PORT_FEAT_ENABLE: {
            p->enabled = false;
            break;
        }
        case TENDRIL_PORT_FEAT_SUSPEND: {
            if (p->suspended) {
                p->suspended = false;
                p->change |= TENDRIL_PORT_STAT_C_SUSPEND;
            }
            break;
        }
        case TENDRIL_PORT_FEAT_POWER: {
            p->powered = false;
            p->enabled = false;
            break;
        }
        default: {
            p->change &= (uint16_t)~change_bit(f);
            break;
        }
    }
    return TENDRIL_OK;
}

// A request of the hub as a whole (USB 2.0 11.24.2).
static int hub_device_request(
    struct model_hub *hub,
    const struct model_setup *setup,
    uint8_t *data,
    size_t length,
    size_t *actual
) {
    switch (setup->request) {
        case TENDRIL_HUB_REQ_GET_DESCRIPTOR: {
            *actual = give(data, length, hub->hub_desc, hub->hub_desc[0]);
            return TENDRIL_OK;
        }
        case TENDRIL_HUB_REQ_GET_STATUS: {
            uint8_t status[] = {
                (uint8_t)hub->hub_status, (uint8_t)(hub->hub_status >> 8),
                (uint8_t)hub->hub_change, (uint8_t)(hub->hub_change >> 8)
            };
            *actual = give(data, length, status, sizeof(status));
            return TENDRIL_OK;
        }
        case TENDRIL_HUB_REQ_CLEAR_FEATURE: {
            if (setup->value <= TENDRIL_HUB_C_OVER_CURRENT) {
                hub->hub_change &= (uint16_t)~(1 << setup->value);
            }
            return TENDRIL_OK;
        }
        case HUB_REQ_SET_HUB_DEPTH: {
            hub->depth = setup->value;
            return TENDRIL_OK;
        }
        default: {
            return TENDRIL_OK;
        }
    }
}

static int hub_control(
    struct model_device *model,
    const struct model_setup *setup,
    uint8_t *data,
    size_t length,
    size_t *actual
) {
    struct model_hub *hub = model->hub;
    uint8_t recipient = setup->request_type & TENDRIL_RECIP_MASK;
    if ((setup->request_type & TENDRIL_TYPE_MASK) != TENDRIL_TYPE_CLASS) {
        return TENDRIL_ERR_STALL;
    }
    if (recipient == TENDRIL_RECIP_DEVICE) {
        return hub_device_request(hub, setup, data, length, actual);
    }
    // Some port features take a parameter in wIndex bits 15:8.
    size_t port = setup->index & 0xff;
    uint8_t param = (uint8_t)(setup->index >> 8);
    if (recipient != TENDRIL_RECIP_OTHER || port == 0 || port > hub->num_ports) {
        return TENDRIL_ERR_STALL;
    }
    struct model_hub_port *p = &hub->ports[port - 1];
    finish_reset(hub, p);
    switch (setup->request) {
        case TENDRIL_HUB_REQ_GET_STATUS: {
            if (hub->hold_status) {
                return MODEL_PENDING;
            }
            uint16_t st = port_status(hub, p);
            uint8_t reply[] = {
                (uint8_t)st, (uint8_t)(st >> 8), (uint8_t)p->change, (uint8_t)(p->change >> 8)
            };
            *actual = give(data, length, reply, sizeof(reply));
            return TENDRIL_OK;
        }
        case TENDRIL_HUB_REQ_SET_FEATURE: {
            return hub_port_feature(hub, p, true, (uint16_t)(setup->value & 0xff), param);
        }
        case TENDRIL_HUB_REQ_CLEAR_FEATURE: {
            return hub_port_feature(hub, p, false, (uint16_t)(setup->value & 0xff), param);
        }
        case TENDRIL_HUB_REQ_CLEAR_TT_BUFFER:
        case TENDRIL_HUB_REQ_RESET_TT: {
            hub->tt_requests++;
            hub->tt_request = setup->request;
            hub->tt_value = setup->value;
            hub->tt_index = setup->index;
            return TENDRIL_OK;
        }
        default: {
            return TENDRIL_OK;
        }
    }
}

static int hub_transfer(
    struct model_device *model,
    uint8_t address,
    uint16_t stream,
    uint8_t *data,
    size_t length,
    size_t *actual
) {
    struct model_hub *hub = model->hub;
    (void)stream;
    if (address != 0x81) {
        return TENDRIL_ERR_STALL;
    }
    uint8_t bitmap[] = { 0, 0 };
    bool any = hub->hub_change != 0;
    if (any) {
        bitmap[0] = 1;
    }
    for (size_t i = 0; i < hub->num_ports; i++) {
        finish_reset(hub, &hub->ports[i]);
        if (hub->ports[i].change != 0) {
            bitmap[(i + 1) / 8] |= (uint8_t)(1 << ((i + 1) % 8));
            any = true;
        }
    }
    if (!any) {
        return MODEL_PENDING;
    }
    *actual = give(data, length, bitmap, hub->num_ports < 8 ? 1 : 2);
    return TENDRIL_OK;
}

static void hub_reset(struct model_device *model) {
    struct model_hub *hub = model->hub;
    for (size_t i = 0; i < hub->num_ports; i++) {
        struct model_hub_port *p = &hub->ports[i];
        p->powered = false;
        p->enabled = false;
        p->suspended = false;
        p->resetting = false;
        p->change = 0;
        p->link = TENDRIL_SS_LINK_DISABLED;
    }
    hub->hub_change = 0;
}

const struct model_ops model_hub_ops = { hub_control, hub_transfer, hub_reset };

void model_hub_init(struct model_hub *hub, size_t num_ports, int speed) {
    memset(hub, 0, sizeof(struct model_hub));
    hub->num_ports = num_ports;
    hub->depth = 0xffff;
    bool high = speed == TENDRIL_SPEED_HIGH;
    size_t mask_bytes = num_ports < 8 ? 1 : 2;
    static const uint8_t device_desc[] = {
        18, TENDRIL_DT_DEVICE, 0x00, 0x02, TENDRIL_CLASS_HUB, 0, 1, 64,
        0x34, 0x12, 0x01, 0x00, 0x00, 0x01, 0, 0, 0, 1
    };
    memcpy(hub->device_desc, device_desc, sizeof(device_desc));
    if (!high) {
        hub->device_desc[6] = 0;
    }
    static const uint8_t config[] = {
        9, TENDRIL_DT_CONFIGURATION, 25, 0, 1, 1, 0, 0xe0, 0,
        9, TENDRIL_DT_INTERFACE, 0, 0, 1, TENDRIL_CLASS_HUB, 0, 0, 0,
        7, TENDRIL_DT_ENDPOINT, 0x81, TENDRIL_ENDPOINT_XFER_INT, 2, 0, 12
    };
    memcpy(hub->config, config, sizeof(config));
    if (!high) {
        hub->config[24] = 255;
    }
    hub->hub_desc[0] = (uint8_t)(7 + 2 * mask_bytes);
    hub->hub_desc[1] = TENDRIL_DT_HUB;
    hub->hub_desc[2] = (uint8_t)num_ports;
    // Ports switched and protected from over-current one by one.
    hub->hub_desc[3] = 0x09;
    hub->hub_desc[5] = 50;
    hub->hub_desc[6] = 100;
    memset(hub->hub_desc + 7 + mask_bytes, 0xff, mask_bytes);
    hub->configs[0] = hub->config;
    if (speed >= TENDRIL_SPEED_SUPER) {
        // USB 3.2 revision 1.1, 10.15.2: bcdUSB 3.0, bDeviceProtocol 3, and
        // 512-byte control packets.
        hub->superspeed = true;
        hub->device_desc[2] = 0x00;
        hub->device_desc[3] = 0x03;
        hub->device_desc[6] = 3;
        hub->device_desc[7] = 9;
        static const uint8_t ss_config[] = {
            9, TENDRIL_DT_CONFIGURATION, 31, 0, 1, 1, 0, 0xe0, 0,
            9, TENDRIL_DT_INTERFACE, 0, 0, 1, TENDRIL_CLASS_HUB, 0, 0, 0,
            7, TENDRIL_DT_ENDPOINT, 0x81, TENDRIL_ENDPOINT_XFER_INT, 2, 0, 12,
            6, TENDRIL_DT_SS_ENDPOINT_COMPANION, 0, 0, 2, 0
        };
        memcpy(hub->ss_config, ss_config, sizeof(ss_config));
        hub->configs[0] = hub->ss_config;
        // USB 3.2 revision 1.1, Table 10-3: the SuperSpeed hub descriptor.
        memset(hub->hub_desc, 0, sizeof(hub->hub_desc));
        hub->hub_desc[0] = 12;
        hub->hub_desc[1] = TENDRIL_DT_SS_HUB;
        hub->hub_desc[2] = (uint8_t)num_ports;
        hub->hub_desc[3] = 0x09;
        hub->hub_desc[5] = 50;
        hub->hub_desc[6] = 100;
    }
    for (size_t i = 0; i < MODEL_HUB_PORTS; i++) {
        hub->ports[i].link = TENDRIL_SS_LINK_DISABLED;
    }
    hub->device.ops = &model_hub_ops;
    hub->device.speed = speed;
    hub->device.device = hub->device_desc;
    hub->device.configs = hub->configs;
    hub->device.num_configs = 1;
    hub->device.hub = hub;
}

void model_hub_plug(struct model_hub *hub, size_t port, struct model_device *child) {
    struct model_hub_port *p = &hub->ports[port - 1];
    bool was = connected(p);
    p->child = child;
    if (child == NULL) {
        p->enabled = false;
        p->suspended = false;
    }
    if (p->powered) {
        train(hub, p);
    }
    if (was != connected(p) || (child != NULL && p->powered)) {
        p->change |= TENDRIL_PORT_STAT_C_CONNECTION;
    }
}

struct model_device *model_hub_child(struct model_hub *hub, size_t port) {
    if (port == 0 || port > hub->num_ports) {
        return NULL;
    }
    struct model_hub_port *p = &hub->ports[port - 1];
    return p->enabled ? p->child : NULL;
}

bool model_hub_suspended(struct model_hub *hub, size_t port) {
    return port != 0 && port <= hub->num_ports && hub->ports[port - 1].suspended;
}

bool model_hub_wake(struct model_hub *hub, size_t port) {
    struct model_hub_port *p = &hub->ports[port - 1];
    if (!p->suspended || p->child == NULL || !p->child->remote_wakeup) {
        return false;
    }
    p->suspended = false;
    if (hub->superspeed) {
        p->link = TENDRIL_SS_LINK_U0;
        p->change |= TENDRIL_PORT_STAT_C_LINK_STATE;
    } else {
        p->change |= TENDRIL_PORT_STAT_C_SUSPEND;
    }
    return true;
}

void model_hub_status_change(struct model_hub *hub, uint16_t status, uint16_t change) {
    hub->hub_status = status;
    hub->hub_change |= change;
}

void model_hub_over_current(struct model_hub *hub, size_t port, bool on) {
    struct model_hub_port *p = &hub->ports[port - 1];
    if (p->over_current != on) {
        p->change |= TENDRIL_PORT_STAT_C_OVER_CURRENT;
    }
    p->over_current = on;
    if (on) {
        p->powered = false;
        p->enabled = false;
    }
}

// Routes through hubs

// Whether port `port` of `hub` passes transfers on, or is suspended for
// `sleep`: what a model standing in for a hub reads, or what a model_hub says,
// recorded as one byte where it records everything. Either tells it once until
// the model next answers.
static bool port_told(struct model_device *hub, size_t port, bool sleep) {
    uint32_t bit = (uint32_t)1 << port;
    uint32_t *known = sleep ? &hub->sleeps_known : &hub->routes_known;
    uint32_t *on = sleep ? &hub->sleeps_on : &hub->routes_open;
    if ((*known & bit) != 0) {
        return (*on & bit) != 0;
    }
    bool value;
    if (hub->route_answer != NULL) {
        value = hub->route_answer(hub);
    } else {
        const struct model_hub_port *p = &hub->hub->ports[port - 1];
        value = sleep ? p->suspended : p->enabled && p->child != NULL;
    }
    if (hub->tape_all && hub->tape != NULL) {
        model_tape_byte(hub->tape, value ? 1 : 0);
    }
    *known |= bit;
    *on = value ? *on | bit : *on & ~bit;
    return value;
}

struct model_device *model_route(struct model_device *hub, size_t port) {
    if (port == 0 || port > MODEL_HUB_PORTS) {
        return NULL;
    }
    if (hub->route_answer != NULL) {
        return port_told(hub, port, false) ? hub->children[port] : NULL;
    }
    if (hub->hub == NULL || port > hub->hub->num_ports) {
        return NULL;
    }
    if (!hub->tape_all) {
        return model_hub_child(hub->hub, port);
    }
    return port_told(hub, port, false) ? hub->hub->ports[port - 1].child : NULL;
}

bool model_route_asleep(struct model_device *hub, size_t port) {
    if (port == 0 || port > MODEL_HUB_PORTS) {
        return false;
    }
    if (hub->route_answer != NULL) {
        return port_told(hub, port, true);
    }
    if (hub->hub == NULL || port > hub->hub->num_ports) {
        return false;
    }
    if (!hub->tape_all) {
        return model_hub_suspended(hub->hub, port);
    }
    return port_told(hub, port, true);
}

void model_route_forget(struct model_device *hub) {
    route_stale(hub);
}
