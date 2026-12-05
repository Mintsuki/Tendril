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

// The glue's DMA memory and mappings, and the bus addresses it gives them, as
// the emulators reach them.

#include <stdalign.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <tendril/glue.h>
#include <host/check.h>
#include <host/glue.h>

#define FOUR_GIB ((uint64_t)0x100000000)

static bool below_4g(uint64_t bus, size_t size) {
    return bus + size <= FOUR_GIB;
}

// Whether the host's memory at `p` is what the bus reaches at `bus`, and no
// further than `size` bytes.
static bool reaches(const void *p, uint64_t bus, size_t size) {
    return glue_dma_host(bus, size) == p && glue_dma_host(bus + size - 1, 1) != NULL
        && glue_dma_host(bus, size + 1) == NULL && glue_dma_host(bus + size, 1) == NULL;
}

// Bus addresses are the host's, and DMA memory below 4 GiB lies there.
static void identity(void) {
    uint64_t dma;
    uint8_t *p = tendril_glue_dma_alloc(NULL, 100, 64, true, &dma);
    CHECK(p != NULL && dma == (uint64_t)(uintptr_t)p && below_4g(dma, 100));
    CHECK(reaches(p, dma, 100));
    static uint8_t buf[300];
    uint64_t at;
    CHECK(tendril_glue_dma_map(NULL, buf, sizeof(buf), TENDRIL_DMA_TO_DEVICE, &at) == 300);
    CHECK(at == (uint64_t)(uintptr_t)buf && reaches(buf, at, 300));
    CHECK(glue_outstanding() == 2);
    tendril_glue_dma_unmap(NULL, buf, sizeof(buf), TENDRIL_DMA_TO_DEVICE, at);
    tendril_glue_dma_free(NULL, p, 100);
    CHECK(glue_outstanding() == 0 && glue_dma_host(dma, 1) == NULL);
}

// DMA memory of every alignment lies where it was asked to, aligned on the
// bus, apart from the host's address, and no run comes near another.
static void iommu_memory(void) {
    static const int modes[] = { GLUE_IOMMU_LOW, GLUE_IOMMU_HIGH, GLUE_IOMMU_MIXED };
    for (size_t m = 0; m < sizeof(modes) / sizeof(int); m++) {
        glue_iommu(modes[m]);
        uint8_t *p[24];
        uint64_t dma[24];
        size_t size[24];
        size_t low = 0;
        size_t high = 0;
        for (size_t i = 0; i < 24; i++) {
            size_t align = (size_t)1 << (i % 15);
            bool dma32 = i % 3 == 0;
            size[i] = 1 + i * 1000;
            p[i] = tendril_glue_dma_alloc(NULL, size[i], align, dma32, &dma[i]);
            CHECK(p[i] != NULL && ((uintptr_t)p[i] & (align - 1)) == 0);
            CHECK((dma[i] & (align - 1)) == 0 && dma[i] != (uint64_t)(uintptr_t)p[i]);
            CHECK(!dma32 || below_4g(dma[i], size[i]));
            CHECK(reaches(p[i], dma[i], size[i]));
            if (below_4g(dma[i], size[i])) {
                low++;
            } else {
                high++;
            }
            memset(p[i], (int)i, size[i]);
        }
        CHECK(modes[m] != GLUE_IOMMU_LOW || high == 0);
        CHECK(modes[m] != GLUE_IOMMU_HIGH || low == 8);
        CHECK(modes[m] != GLUE_IOMMU_MIXED || (low > 8 && high != 0));
        for (size_t i = 0; i < 24; i++) {
            for (size_t j = 0; j < i; j++) {
                bool apart = dma[i] + size[i] + 0x10000 <= dma[j]
                          || dma[j] + size[j] + 0x10000 <= dma[i];
                CHECK(apart);
            }
            const uint8_t *q = glue_dma_host(dma[i] + size[i] - 1, 1);
            CHECK(q != NULL && *q == (uint8_t)i);
        }
        for (size_t i = 0; i < 24; i++) {
            tendril_glue_dma_free(NULL, p[i], size[i]);
            CHECK(glue_dma_host(dma[i], 1) == NULL);
        }
    }
    CHECK(glue_outstanding() == 0);
}

// Above 4 GiB, a run large enough crosses a 4 GiB boundary, its halves reached
// in turn; one that has to lie below 4 GiB but is given anywhere lies above.
static void iommu_high(void) {
    glue_iommu(GLUE_IOMMU_HIGH);
    uint64_t dma;
    uint8_t *p = tendril_glue_dma_alloc(NULL, 0x3000, 64, false, &dma);
    CHECK(p != NULL && dma < (dma | 0xffffffff) && (dma | 0xffffffff) < dma + 0x3000);
    uint64_t boundary = (dma | 0xffffffff) + 1;
    CHECK(glue_dma_host(boundary - 1, 2) == p + (boundary - 1 - dma));
    tendril_glue_dma_free(NULL, p, 0x3000);
    glue_dma_high(true);
    p = tendril_glue_dma_alloc(NULL, 64, 64, true, &dma);
    CHECK(p != NULL && !below_4g(dma, 64));
    tendril_glue_dma_free(NULL, p, 64);
}

// A whole buffer maps anywhere in a page, a buffer cut at a boundary keeps its
// place in each page where it is cut, and a mapping that claims a byte more
// reaches only as far as the buffer.
static void iommu_maps(void) {
    glue_iommu(GLUE_IOMMU_LOW);
    static alignas(4096) uint8_t buf[3 * 4096];
    uint64_t at[3];
    bool moved = false;
    for (size_t i = 0; i < 3; i++) {
        size_t n = tendril_glue_dma_map(NULL, buf + 16, 100, TENDRIL_DMA_FROM_DEVICE, &at[i]);
        CHECK(n == 100 && below_4g(at[i], 100) && reaches(buf + 16, at[i], 100));
        moved = moved || (at[i] & 0xfff) != 16;
    }
    CHECK(moved && at[0] != at[1] && at[1] != at[2]);
    for (size_t i = 0; i < 3; i++) {
        tendril_glue_dma_unmap(NULL, buf + 16, 100, TENDRIL_DMA_FROM_DEVICE, at[i]);
    }
    glue_map_split(4096);
    uint8_t *cut = buf + 4096 - 32;
    size_t n = tendril_glue_dma_map(NULL, cut, 100, TENDRIL_DMA_TO_DEVICE, &at[0]);
    CHECK(n == 32 && ((at[0] + n) & 0xfff) == 0);
    size_t rest = tendril_glue_dma_map(NULL, cut + n, 100 - n, TENDRIL_DMA_TO_DEVICE, &at[1]);
    CHECK(rest == 68 && (at[1] & 0xfff) == 0 && reaches(cut + n, at[1], 68));
    tendril_glue_dma_unmap(NULL, cut, n, TENDRIL_DMA_TO_DEVICE, at[0]);
    tendril_glue_dma_unmap(NULL, cut + n, rest, TENDRIL_DMA_TO_DEVICE, at[1]);
    glue_map_split(0);
    glue_map_overrun(true);
    CHECK(tendril_glue_dma_map(NULL, buf, 50, TENDRIL_DMA_TO_DEVICE, &at[0]) == 51);
    CHECK(reaches(buf, at[0], 50));
    tendril_glue_dma_unmap(NULL, buf, 50, TENDRIL_DMA_TO_DEVICE, at[0]);
    glue_map_overrun(false);
    glue_iommu(GLUE_IOMMU_HIGH);
    CHECK(tendril_glue_dma_map(NULL, buf, 8192, TENDRIL_DMA_TO_DEVICE, &at[0]) == 8192);
    CHECK(!below_4g(at[0], 8192) && reaches(buf, at[0], 8192));
    CHECK(glue_outstanding() == 1);
    tendril_glue_dma_unmap(NULL, buf, 8192, TENDRIL_DMA_TO_DEVICE, at[0]);
    CHECK(glue_outstanding() == 0);
}

// One buffer mapped more than once at a time, shifted or not, at the same bus
// address or not, unmapped in any order.
static void maps_of_one_buffer(void) {
    static uint8_t buf[512];
    for (size_t round = 0; round < 2; round++) {
        glue_iommu(round == 0 ? GLUE_IOMMU_OFF : GLUE_IOMMU_LOW);
        uint64_t at[3];
        glue_map_shift(2);
        CHECK(tendril_glue_dma_map(NULL, buf, 512, TENDRIL_DMA_TO_DEVICE, &at[0]) == 512);
        CHECK(tendril_glue_dma_map(NULL, buf, 512, TENDRIL_DMA_TO_DEVICE, &at[1]) == 512);
        CHECK(tendril_glue_dma_map(NULL, buf, 60, TENDRIL_DMA_FROM_DEVICE, &at[2]) == 60);
        CHECK(at[0] != at[1] && reaches(buf, at[1], 512));
        tendril_glue_dma_unmap(NULL, buf, 512, TENDRIL_DMA_TO_DEVICE, at[0]);
        tendril_glue_dma_unmap(NULL, buf, 60, TENDRIL_DMA_FROM_DEVICE, at[2]);
        tendril_glue_dma_unmap(NULL, buf, 512, TENDRIL_DMA_TO_DEVICE, at[1]);
        CHECK(glue_outstanding() == 0);
    }
}

// Below 4 GiB, runs go on past those given back until the space runs out, and
// then start again from its beginning, past those still live.
static void low_space_wraps(void) {
    glue_iommu(GLUE_IOMMU_LOW);
    size_t big = (size_t)64 << 20;
    uint64_t kept_at;
    uint8_t *kept = tendril_glue_dma_alloc(NULL, 4096, 4096, true, &kept_at);
    uint64_t first = 0;
    bool wrapped = false;
    for (size_t i = 0; i < 40 && kept != NULL; i++) {
        uint64_t dma;
        uint8_t *p = tendril_glue_dma_alloc(NULL, big, 4096, true, &dma);
        if (!CHECK(p != NULL && below_4g(dma, big))) {
            break;
        }
        CHECK(dma + big + 0x10000 <= kept_at || kept_at + 4096 + 0x10000 <= dma);
        if (i == 0) {
            first = dma;
        } else if (dma <= first) {
            wrapped = true;
        }
        tendril_glue_dma_free(NULL, p, big);
    }
    CHECK(wrapped);
    tendril_glue_dma_free(NULL, kept, 4096);
}

static const struct check_case cases[] = {
    { "identity", identity },
    { "iommu_memory", iommu_memory },
    { "iommu_high", iommu_high },
    { "iommu_maps", iommu_maps },
    { "maps_of_one_buffer", maps_of_one_buffer },
    { "low_space_wraps", low_space_wraps }
};

int main(int argc, char **argv) {
    return check_main(argc, argv, cases, sizeof(cases) / sizeof(struct check_case));
}
