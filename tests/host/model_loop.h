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

// A vendor device for the core's own tests. Configuration 1 has interface 0,
// whose alternate setting 0 is bare and 1 holds bulk IN 0x81, bulk OUT 0x02,
// and interrupt IN 0x83; configuration 2 has interface 0 with bulk IN 0x81
// alone. What goes out on 0x02 comes back on 0x81.

#ifndef HOST__MODEL_LOOP_H
#define HOST__MODEL_LOOP_H

#include <stddef.h>
#include <stdint.h>
#include <host/model.h>

#define MODEL_LOOP_VENDOR 0x1234
#define MODEL_LOOP_PRODUCT 0x0100

// Vendor requests to the device: STORE keeps its OUT data and gives it back
// IN, NEVER is not answered, and HALT halts the endpoint in wIndex.
#define MODEL_LOOP_STORE 0x01
#define MODEL_LOOP_NEVER 0x02
#define MODEL_LOOP_HALT 0x03

#define MODEL_LOOP_FIFO 4096

struct model_loop {
    struct model_device device;
    uint8_t device_desc[18];
    uint8_t config1[48];
    uint8_t config2[25];
    const uint8_t *configs[2];
    uint8_t fifo[MODEL_LOOP_FIFO];
    size_t fifo_size;
    uint8_t stored[64];
    size_t stored_size;
    // Interrupt reports to give on 0x83, and those given.
    size_t interrupts_left;
    size_t interrupts;
    size_t resets;
};

void model_loop_init(struct model_loop *loop, int speed);

#endif
