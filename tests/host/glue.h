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

// Tendril's glue on the host: tracked allocations, a fake clock, a lock that
// refuses to nest, and a log the tests can read.

#ifndef HOST__GLUE_H
#define HOST__GLUE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// What a controller's ctx points to: the device whose registers and PCI
// configuration space the glue hands accesses to, in `size` bytes. A missing
// handler reads as 0 and drops writes.
struct glue_device {
    uint32_t (*read)(struct glue_device *dev, uint32_t offset, size_t size);
    void (*write)(struct glue_device *dev, uint32_t offset, uint32_t value, size_t size);
    uint32_t (*pci_read)(struct glue_device *dev, uint16_t offset, size_t size);
    void (*pci_write)(struct glue_device *dev, uint16_t offset, uint32_t value, size_t size);
    // Byte `offset` of another PCI function's configuration space.
    bool (*pci_find)(
        struct glue_device *dev,
        uint16_t vendor,
        uint16_t device,
        uint16_t offset,
        uint8_t *value
    );
};

// Forgets every allocation, mapping, setting, and message, and sets the clock
// back to 0.
void glue_reset(void);

// The fake clock, in nanoseconds. Each read moves it on by a microsecond, so
// that loops waiting for time to pass end.
uint64_t glue_now(void);
void glue_set_now(uint64_t ns);
// The clock without moving it, for the models: a recorded model and the stream
// replaying it must see the same times.
uint64_t glue_time(void);

// Allocations through the glue not yet freed, and DMA mappings not yet
// unmapped.
size_t glue_outstanding(void);

// The `n`th allocation from here, of either kind, fails; 0 for none.
void glue_fail_alloc(size_t n);
// Allocations tried since the reset, failed ones included.
size_t glue_allocations(void);

// DMA mappings cut at every `bytes` boundary of the buffer; 0 for whole.
void glue_map_split(size_t bytes);
// The `n`th DMA mapping from here maps nothing; 0 for none.
void glue_map_fail(size_t n);
// The `n`th DMA mapping from here gives a bus address 0x100 past its memory's,
// as an IOMMU may; 0 for none.
void glue_map_shift(size_t n);
// DMA mappings claim a byte more than asked for.
void glue_map_overrun(bool overrun);
// DMA memory asked for below 4 GiB comes from anywhere, as from a glue that
// does not heed the request.
void glue_dma_high(bool high);

// What bus addresses DMA memory and mappings get: their host addresses, or
// addresses of the glue's own that have nothing to do with them, as behind an
// IOMMU, and that are not used again while they are live. Of the glue's own,
// those of DMA memory asked for below 4 GiB lie there, and those of the rest
// lie below 4 GiB, above it, or each in turn.
#define GLUE_IOMMU_OFF 0
#define GLUE_IOMMU_LOW 1
#define GLUE_IOMMU_HIGH 2
#define GLUE_IOMMU_MIXED 3
void glue_iommu(int mode);

// Where `size` bytes at bus address `bus` are in the host's memory, as an
// IOMMU finds them: within DMA memory or a DMA mapping not yet given back, or
// NULL.
void *glue_dma_host(uint64_t bus, size_t size);
// As glue_dma_host(), but where no such memory holds all `size` bytes, the
// controller that `who` names reached past the driver's memory, and the run
// stops there.
void *glue_dma_reach(const char *who, uint64_t bus, size_t size);

// Warnings and errors logged since the reset, and whether a message containing
// `text` was.
size_t glue_warnings(void);
bool glue_logged(const char *text);

#endif
