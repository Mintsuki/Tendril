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

// The controller drivers given controllers whose registers read as all ones,
// as those taken away do: adding them fails, and leaves nothing behind.

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <tendril/tendril.h>
#include <host/check.h>
#include <host/glue.h>

static uint32_t read_ones(struct glue_device *dev, uint32_t offset, size_t size) {
    (void)dev;
    (void)offset;
    return size == 4 ? 0xffffffff : (uint32_t)((1 << (8 * size)) - 1);
}

static uint32_t pci_ones(struct glue_device *dev, uint16_t offset, size_t size) {
    return read_ones(dev, offset, size);
}

static void add_gone(int type, bool pci) {
    static struct glue_device gone = { .read = read_ones, .pci_read = pci_ones };
    struct tendril_hc_config config = { 0 };
    config.type = type;
    config.ctx = &gone;
    config.pci = pci;
    struct tendril_hc *hc = NULL;
    CHECK(tendril_hc_add(&config, &hc) != TENDRIL_OK && hc == NULL);
}

static void controllers_gone(void) {
    static const int types[] = {
        TENDRIL_HC_UHCI, TENDRIL_HC_OHCI, TENDRIL_HC_EHCI, TENDRIL_HC_XHCI
    };
    for (size_t i = 0; i < sizeof(types) / sizeof(int); i++) {
        add_gone(types[i], false);
        add_gone(types[i], true);
    }
}

static const struct check_case cases[] = {
    { "controllers_gone", controllers_gone }
};

int main(int argc, char **argv) {
    return check_main(argc, argv, cases, sizeof(cases) / sizeof(struct check_case));
}
