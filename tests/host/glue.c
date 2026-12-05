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

// For mmap()'s MAP_ANONYMOUS and MAP_32BIT.
#define _GNU_SOURCE

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <tendril/glue.h>
#include <tendril/tendril.h>
#include <host/glue.h>

// Allocations, by address: their sizes and kinds, checked when freed, and for
// DMA memory below 4 GiB, the mapping it lies in.
struct entry {
    uintptr_t address;
    size_t size;
    bool dma;
    bool used;
    bool gone;
    void *map;
    size_t map_length;
};

static struct entry *table;
static size_t table_size;
static size_t table_used;
static size_t outstanding;

static uint64_t now;
static size_t fail_in;
static size_t attempts;
static size_t split;
static size_t map_fail_in;
static size_t map_shift_in;
static uintptr_t map_shifted;
static bool map_overrun;
static bool dma_high;
static int lock_depth;

#define LOG_RING 64
#define LOG_LEN 200

// DMA memory and mappings not yet given back, by bus address, and the one
// glue_dma_host() last found.
struct reach {
    uint64_t bus;
    uintptr_t host;
    size_t size;
};

static struct reach *reaches;
static size_t reach_count;
static size_t reach_room;
static size_t reach_last;

static char ring[LOG_RING][LOG_LEN];
static size_t ring_next;
static size_t warnings;
static int log_level;
static bool log_level_read;

static void die(const char *what, uintptr_t address, size_t size) {
    fprintf(stderr, "glue: %s (%#lx, %zu bytes)\n", what, (unsigned long)address, size);
    abort();
}

static size_t slot_of(uintptr_t address) {
    return (size_t)((address >> 4) * (uint64_t)0x9e3779b97f4a7c15 >> 7) & (table_size - 1);
}

static void table_grow(void);

static void table_add(struct entry e) {
    if ((table_used + 1) * 2 > table_size) {
        table_grow();
    }
    size_t i = slot_of(e.address);
    while (table[i].used && !table[i].gone) {
        i = (i + 1) & (table_size - 1);
    }
    if (!table[i].used) {
        table_used++;
    }
    e.used = true;
    e.gone = false;
    table[i] = e;
    outstanding++;
}

static void table_grow(void) {
    struct entry *old = table;
    size_t old_size = table_size;
    table_size = table_size == 0 ? 1024 : table_size * 2;
    table = calloc(table_size, sizeof(struct entry));
    if (table == NULL) {
        die("out of host memory", 0, 0);
    }
    table_used = 0;
    outstanding = 0;
    for (size_t i = 0; i < old_size; i++) {
        if (old[i].used && !old[i].gone) {
            table_add(old[i]);
        }
    }
    free(old);
}

static struct entry table_remove(uintptr_t address, size_t size, bool dma) {
    if (table_size == 0) {
        die("free of memory never allocated", address, size);
    }
    size_t i = slot_of(address);
    while (table[i].used) {
        if (!table[i].gone && table[i].address == address) {
            if (table[i].size != size) {
                fprintf(stderr, "glue: allocated as %zu bytes\n", table[i].size);
                die("free with the wrong size", address, size);
            }
            if (table[i].dma != dma) {
                die("free with the wrong function", address, size);
            }
            table[i].gone = true;
            outstanding--;
            return table[i];
        }
        i = (i + 1) & (table_size - 1);
    }
    die("free of memory never allocated", address, size);
    return (struct entry){ 0 };
}

static void reach_add(uint64_t bus, void *host, size_t size) {
    if (reach_count == reach_room) {
        reach_room = reach_room == 0 ? 64 : reach_room * 2;
        reaches = realloc(reaches, reach_room * sizeof(struct reach));
        if (reaches == NULL) {
            die("out of host memory", 0, 0);
        }
    }
    reaches[reach_count++] = (struct reach){ bus, (uintptr_t)host, size };
}

static void reach_remove(uint64_t bus, void *host) {
    for (size_t i = reach_count; i-- > 0; ) {
        if (reaches[i].bus == bus && reaches[i].host == (uintptr_t)host) {
            reaches[i] = reaches[--reach_count];
            return;
        }
    }
}

static bool reaches_to(const struct reach *r, uint64_t bus, size_t size) {
    return bus >= r->bus && size <= r->size && bus - r->bus <= r->size - size;
}

void *glue_dma_host(uint64_t bus, size_t size) {
    if (reach_last < reach_count && reaches_to(&reaches[reach_last], bus, size)) {
        return (void *)(reaches[reach_last].host + (uintptr_t)(bus - reaches[reach_last].bus));
    }
    for (size_t i = 0; i < reach_count; i++) {
        if (reaches_to(&reaches[i], bus, size)) {
            reach_last = i;
            return (void *)(reaches[i].host + (uintptr_t)(bus - reaches[i].bus));
        }
    }
    return NULL;
}

void glue_reset(void) {
    free(table);
    table = NULL;
    table_size = 0;
    table_used = 0;
    outstanding = 0;
    free(reaches);
    reaches = NULL;
    reach_count = 0;
    reach_room = 0;
    reach_last = 0;
    now = 0;
    fail_in = 0;
    attempts = 0;
    split = 0;
    map_fail_in = 0;
    map_shift_in = 0;
    map_shifted = 0;
    map_overrun = false;
    dma_high = false;
    lock_depth = 0;
    ring_next = 0;
    warnings = 0;
    memset(ring, 0, sizeof(ring));
    if (!log_level_read) {
        const char *env = getenv("TENDRIL_TEST_LOG");
        log_level = env != NULL ? atoi(env) : -1;
        log_level_read = true;
    }
    tendril_set_log_level(log_level > TENDRIL_LOG_INFO ? log_level : TENDRIL_LOG_INFO);
}

uint64_t glue_now(void) {
    now += 1000;
    return now;
}

uint64_t glue_time(void) {
    return now;
}

void glue_set_now(uint64_t ns) {
    now = ns;
}

size_t glue_outstanding(void) {
    return outstanding;
}

void glue_fail_alloc(size_t n) {
    fail_in = n;
}

void glue_map_split(size_t bytes) {
    split = bytes;
}

void glue_map_fail(size_t n) {
    map_fail_in = n;
}

void glue_map_shift(size_t n) {
    map_shift_in = n;
}

void glue_map_overrun(bool overrun) {
    map_overrun = overrun;
}

void glue_dma_high(bool high) {
    dma_high = high;
}

size_t glue_warnings(void) {
    return warnings;
}

bool glue_logged(const char *text) {
    for (size_t i = 0; i < LOG_RING; i++) {
        if (strstr(ring[i], text) != NULL) {
            return true;
        }
    }
    return false;
}

// MemorySanitizer builds leave new memory as it is, to report reads of it
// themselves.
#ifdef GLUE_NO_POISON
#   define POISON false
#else
#   define POISON true
#endif

// Neither kind of memory need be zeroed (docs/API.md), so code that takes it
// for zeroed reads this instead.
static void poison(void *p, size_t size) {
    if (POISON) {
        memset(p, 0xa5, size);
    }
}

static bool failing(void) {
    attempts++;
    if (fail_in == 0) {
        return false;
    }
    return --fail_in == 0;
}

size_t glue_allocations(void) {
    return attempts;
}

void *tendril_glue_alloc(size_t size) {
    if (size == 0) {
        die("allocation of 0 bytes", 0, 0);
    }
    if (failing()) {
        return NULL;
    }
    void *p = malloc(size);
    if (p == NULL) {
        die("out of host memory", 0, size);
    }
    poison(p, size);
    table_add((struct entry){ .address = (uintptr_t)p, .size = size });
    return p;
}

void tendril_glue_free(void *ptr, size_t size) {
    if (ptr == NULL) {
        return;
    }
    (void)table_remove((uintptr_t)ptr, size, false);
    free(ptr);
}

void *tendril_glue_dma_alloc(void *ctx, size_t size, size_t align, bool dma32, uint64_t *dma) {
    (void)ctx;
    if (size == 0 || align == 0 || (align & (align - 1)) != 0) {
        die("DMA allocation of no size or a bad alignment", align, size);
    }
    if (failing()) {
        return NULL;
    }
    struct entry e = { .size = size, .dma = true };
    void *p;
    if (dma32 && !dma_high) {
        // Below 4 GiB, where the kernel puts MAP_32BIT mappings, with room to
        // align the allocation within the mapping.
        size_t a = align < 4096 ? 4096 : align;
        e.map_length = (size + a - 1) / a * a + a;
        e.map = mmap(
            NULL, e.map_length, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_32BIT,
            -1, 0
        );
        if (e.map == MAP_FAILED) {
            die("out of host memory below 4 GiB", 0, size);
        }
        p = (void *)(((uintptr_t)e.map + a - 1) & ~(uintptr_t)(a - 1));
    } else {
        size_t a = align < sizeof(void *) ? sizeof(void *) : align;
        p = aligned_alloc(a, (size + a - 1) / a * a);
        if (p == NULL) {
            die("out of host memory", 0, size);
        }
    }
    poison(p, size);
    e.address = (uintptr_t)p;
    table_add(e);
    *dma = (uint64_t)(uintptr_t)p;
    reach_add(*dma, p, size);
    return p;
}

void tendril_glue_dma_free(void *ctx, void *ptr, size_t size) {
    (void)ctx;
    if (ptr == NULL) {
        return;
    }
    reach_remove((uint64_t)(uintptr_t)ptr, ptr);
    struct entry e = table_remove((uintptr_t)ptr, size, true);
    if (e.map != NULL) {
        munmap(e.map, e.map_length);
    } else {
        free(ptr);
    }
}

size_t tendril_glue_dma_map(void *ctx, void *ptr, size_t size, int dir, uint64_t *dma) {
    (void)ctx;
    (void)dir;
    *dma = (uint64_t)(uintptr_t)ptr;
    if (map_fail_in != 0 && --map_fail_in == 0) {
        return 0;
    }
    if (map_shift_in != 0 && --map_shift_in == 0) {
        map_shifted = (uintptr_t)ptr;
        *dma += 0x100;
    }
    size_t n = size;
    if (split != 0) {
        size_t room = split - (size_t)((uintptr_t)ptr % split);
        n = room < size ? room : size;
    }
    // Beyond what the interface allows, to see the library hold to the size it
    // asked for, which then reaches as far as it was told, within the buffer.
    size_t given = map_overrun ? n + 1 : n;
    if (n != 0) {
        reach_add(*dma, ptr, given < size ? given : size);
    }
    return given;
}

void tendril_glue_dma_unmap(void *ctx, void *ptr, size_t size, int dir, uint64_t dma) {
    (void)ctx;
    (void)dir;
    uint64_t given = (uint64_t)(uintptr_t)ptr;
    if ((uintptr_t)ptr == map_shifted) {
        given += 0x100;
        // The memory's next mapping is not shifted.
        map_shifted = 0;
    }
    if (dma != given) {
        die("unmap of an address the mapping did not give", (uintptr_t)ptr, size);
    }
    reach_remove(dma, ptr);
}

void tendril_glue_dma_barrier(void) {}

static uint32_t mmio_read(void *ctx, uint32_t offset, size_t size) {
    struct glue_device *dev = ctx;
    return dev != NULL && dev->read != NULL ? dev->read(dev, offset, size) : 0;
}

static void mmio_write(void *ctx, uint32_t offset, uint32_t value, size_t size) {
    struct glue_device *dev = ctx;
    if (dev != NULL && dev->write != NULL) {
        dev->write(dev, offset, value, size);
    }
}

static uint32_t pci_read(void *ctx, uint16_t offset, size_t size) {
    struct glue_device *dev = ctx;
    return dev != NULL && dev->pci_read != NULL ? dev->pci_read(dev, offset, size) : 0;
}

static void pci_write(void *ctx, uint16_t offset, uint32_t value, size_t size) {
    struct glue_device *dev = ctx;
    if (dev != NULL && dev->pci_write != NULL) {
        dev->pci_write(dev, offset, value, size);
    }
}

uint8_t tendril_glue_read8(void *ctx, uint32_t offset) {
    return (uint8_t)mmio_read(ctx, offset, 1);
}

uint16_t tendril_glue_read16(void *ctx, uint32_t offset) {
    return (uint16_t)mmio_read(ctx, offset, 2);
}

uint32_t tendril_glue_read32(void *ctx, uint32_t offset) {
    return mmio_read(ctx, offset, 4);
}

void tendril_glue_write8(void *ctx, uint32_t offset, uint8_t value) {
    mmio_write(ctx, offset, value, 1);
}

void tendril_glue_write16(void *ctx, uint32_t offset, uint16_t value) {
    mmio_write(ctx, offset, value, 2);
}

void tendril_glue_write32(void *ctx, uint32_t offset, uint32_t value) {
    mmio_write(ctx, offset, value, 4);
}

uint8_t tendril_glue_pci_read8(void *ctx, uint16_t offset) {
    return (uint8_t)pci_read(ctx, offset, 1);
}

uint16_t tendril_glue_pci_read16(void *ctx, uint16_t offset) {
    return (uint16_t)pci_read(ctx, offset, 2);
}

uint32_t tendril_glue_pci_read32(void *ctx, uint16_t offset) {
    return pci_read(ctx, offset, 4);
}

void tendril_glue_pci_write8(void *ctx, uint16_t offset, uint8_t value) {
    pci_write(ctx, offset, value, 1);
}

void tendril_glue_pci_write16(void *ctx, uint16_t offset, uint16_t value) {
    pci_write(ctx, offset, value, 2);
}

void tendril_glue_pci_write32(void *ctx, uint16_t offset, uint32_t value) {
    pci_write(ctx, offset, value, 4);
}

bool tendril_glue_pci_find_read8(
    void *ctx,
    uint16_t vendor,
    uint16_t device,
    uint16_t offset,
    uint8_t *value
) {
    struct glue_device *dev = ctx;
    if (dev == NULL || dev->pci_find == NULL) {
        return false;
    }
    return dev->pci_find(dev, vendor, device, offset, value);
}

uint64_t tendril_glue_time_ns(void) {
    return glue_now();
}

void tendril_glue_lock(void *ctx) {
    (void)ctx;
    // The embedder's lock may be a spinlock, which taken twice never returns.
    if (lock_depth != 0) {
        die("lock taken while held", 0, 0);
    }
    lock_depth++;
}

void tendril_glue_unlock(void *ctx) {
    (void)ctx;
    if (lock_depth != 1) {
        die("unlock of a lock not held", 0, 0);
    }
    lock_depth--;
}

void tendril_glue_log(int level, const char *message) {
    if (level <= TENDRIL_LOG_WARN) {
        warnings++;
    }
    snprintf(ring[ring_next], LOG_LEN, "%s", message);
    ring_next = (ring_next + 1) % LOG_RING;
    if (level <= log_level) {
        fprintf(
            stderr, "[%llu.%06llu] %d %s\n",
            (unsigned long long)(now / 1000000000), (unsigned long long)(now / 1000 % 1000000),
            level, message
        );
    }
}
