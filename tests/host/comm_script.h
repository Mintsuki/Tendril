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

// Scripts of calls to the communications class drivers, the network and serial
// ones: a device runs as exercise_device() runs it, while a script picks the
// calls of their APIs and of the device's own, with their arguments, between
// runs of the controller and from inside the callbacks, and every promise of
// the APIs that a caller can see is checked.

#ifndef HOST__COMM_SCRIPT_H
#define HOST__COMM_SCRIPT_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

struct model_device;

// Plugs `model` into the only root port of a new controller, runs `script`,
// then the controller until 3 seconds have passed, unplugs the model, and
// removes the controller, which must give everything back; false, having said
// why, where it does not or where the drivers broke a promise of their APIs.
// The four class drivers are registered, the communications ones with this
// file's callbacks.
bool comm_script_run(struct model_device *model, const uint8_t *script, size_t size);

// Splits a fuzzer's input: a byte giving the script's length, the script, and
// then the input of a model_stream; runs it as comm_script_run() does.
bool comm_script_input(const uint8_t *data, size_t size);

// Writes seeds for comm_script_input() into `dir`: adapters of each kind and
// chip the models make, each recorded with a script for its class.
bool comm_script_seeds(const char *dir);

#endif
