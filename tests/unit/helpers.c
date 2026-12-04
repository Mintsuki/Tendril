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

// The core's helpers, called directly: formatting, logging, memory, DMA pools,
// descriptor walking, quirk tables, work, timers, and what the controller
// drivers use.

#include <stdarg.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <tendril/glue.h>
#include <tendril/spec.h>
#include <tendril/tendril.h>
#include <host/check.h>
#include <host/fake_hc.h>
#include <host/glue.h>

#include "../../src/core.h"

// Formatting

// Whether `format` gives `expected`, its length returned too. Through
// tendril_vsnprintf(), which no format attribute checks, so that formats the
// compiler would refuse can be tried.
static bool formats(const char *expected, const char *format, ...) {
    char buf[128];
    va_list args;
    va_start(args, format);
    int n = tendril_vsnprintf(buf, sizeof(buf), format, args);
    va_end(args);
    bool ok = strcmp(buf, expected) == 0 && n == (int)strlen(expected);
    if (!ok) {
        fprintf(stderr, "\"%s\" gave \"%s\" (%d)\n", format, buf, n);
    }
    return ok;
}

static void signed_numbers(void) {
    CHECK(formats("-5 42", "%d %i", -5, 42));
    CHECK(formats("+5| 5", "%+d|% d", 5, 5));
    CHECK(formats("   -3|3    |", "%5d|%-5d|", -3, 3));
    CHECK(formats("-0003", "%05d", -3));
    CHECK(formats("007|     007", "%.3d|%08.3d", 7, 7));
    CHECK(formats("44 4464", "%hhd %hd", 300, 70000));
    CHECK(formats("-1 -9000000000", "%ld %lld", (long)-1, (long long)-9000000000));
    CHECK(formats("5 -9 -2", "%zd %jd %td", (size_t)5, (intmax_t)-9, (ptrdiff_t)-2));
    CHECK(formats("0", "%d", 0));
}

static void unsigned_numbers(void) {
    CHECK(formats("1 1", "%hhu %hu", 257, 65537));
    CHECK(formats("123 456", "%lu %llu", (unsigned long)123, (unsigned long long)456));
    CHECK(formats("7 8 9", "%zu %ju %tu", (size_t)7, (uintmax_t)8, (ptrdiff_t)9));
    CHECK(formats("10 ff FF", "%o %x %X", 8, 255, 255));
    CHECK(formats("0xff 0XFF 0", "%#x %#X %#x", 255, 255, 0));
    // Only hex takes a prefix, and a precision of nothing is 0.
    CHECK(formats("10|5|", "%#o|%.d|%.d", 8, 5, 0));
    CHECK(formats("0x1234", "%p", (void *)(uintptr_t)0x1234));
    CHECK(formats("   7|7   |007", "%*d|%*d|%.*d", 4, 7, -4, 7, 3, 7));
}

static void characters_and_strings(void) {
    CHECK(formats("a|  a|a  |", "%c|%3c|%-3c|", 'a', 'a', 'a'));
    CHECK(formats("(null)|ab|   ab|ab   |", "%s|%.2s|%5s|%-5s|", NULL, "abc", "ab", "ab"));
    CHECK(formats("% %y", "%% %y"));
    CHECK(formats("abc", "abc%"));
    CHECK(formats("abc", "abc%."));
    char buf[4];
    // What does not fit is cut off, the length still counting it, and a buffer
    // of no size is left alone.
    CHECK(tendril_snprintf(buf, sizeof(buf), "%s", "abcdef") == 6 && strcmp(buf, "abc") == 0);
    buf[0] = 'x';
    CHECK(tendril_snprintf(buf, 0, "%s", "abcdef") == 6 && buf[0] == 'x');
}

static void logging(void) {
    tendril_set_log_level(TENDRIL_LOG_ERROR);
    tendril_log(TENDRIL_LOG_INFO, "quiet %d", 1);
    tendril_log(TENDRIL_LOG_ERROR, "loud %d", 2);
    CHECK(!glue_logged("quiet 1") && glue_logged("loud 2"));
    tendril_set_log_level(TENDRIL_LOG_INFO);
}

// Memory

static void allocations(void) {
    glue_fail_alloc(1);
    CHECK(tendril_zalloc(8) == NULL);
    tendril_free(NULL, 8);
    uint8_t *p = tendril_zalloc(8);
    CHECK(p != NULL && p[0] == 0 && p[7] == 0);
    tendril_free(p, 8);
    glue_fail_alloc(1);
    CHECK(tendril_strdup("abc") == NULL);
    char *s = tendril_strdup("abc");
    CHECK(s != NULL && strcmp(s, "abc") == 0 && tendril_strlen(s) == 3);
    tendril_strfree(s);
    tendril_strfree(NULL);
}

static void dma_memory(void) {
    struct tendril_hc hc;
    memset(&hc, 0, sizeof(struct tendril_hc));
    uint64_t dma;
    uint8_t *p = tendril_dma_alloc(&hc, 64, 64, &dma);
    CHECK(p != NULL && p[0] == 0 && dma == (uint64_t)(uintptr_t)p);
    tendril_dma_free(&hc, p, 64);
    tendril_dma_free(&hc, NULL, 64);
    glue_fail_alloc(1);
    CHECK(tendril_dma_alloc(&hc, 64, 64, &dma) == NULL);
    // Below 4 GiB where asked, and refused where the glue does not heed that.
    p = tendril_dma_alloc_limit(&hc, 64, 64, true, &dma);
    CHECK(p != NULL && dma + 64 <= (uint64_t)0x100000000);
    tendril_dma_free(&hc, p, 64);
    glue_dma_high(true);
    CHECK(tendril_dma_alloc_limit(&hc, 64, 64, true, &dma) == NULL);
    CHECK(glue_logged("above 4 GiB"));
}

static void dma_pools(void) {
    struct tendril_hc hc;
    memset(&hc, 0, sizeof(struct tendril_hc));
    struct tendril_dma_pool pool;
    tendril_dma_pool_init(&pool, &hc, 24, 16);
    CHECK(pool.size == 32);
    // Two chunks' worth, each block zeroed and where its bus address says.
    static uint8_t *blocks[200];
    static uint64_t addresses[200];
    bool ok = true;
    for (size_t i = 0; i < 200; i++) {
        blocks[i] = tendril_dma_pool_alloc(&pool, &addresses[i]);
        ok = ok && blocks[i] != NULL && addresses[i] == (uint64_t)(uintptr_t)blocks[i]
          && blocks[i][0] == 0 && blocks[i][31] == 0;
        if (blocks[i] != NULL) {
            memset(blocks[i], 0x5a, 32);
        }
    }
    CHECK(ok);
    // A block freed comes back zeroed.
    tendril_dma_pool_free(&pool, blocks[5], addresses[5]);
    tendril_dma_pool_free(&pool, NULL, 0);
    uint64_t dma;
    uint8_t *again = tendril_dma_pool_alloc(&pool, &dma);
    CHECK(again == blocks[5] && dma == addresses[5] && again[0] == 0);
    tendril_dma_pool_destroy(&pool);
    // Growing fails where a block is larger than a chunk, or an allocation
    // fails.
    tendril_dma_pool_init(&pool, &hc, 8192, 64);
    CHECK(tendril_dma_pool_alloc(&pool, &dma) == NULL);
    // Blocks smaller than the free list's links, or aligned on less than 8
    // bytes, take up those links' room, at 8 bytes at least.
    tendril_dma_pool_init(&pool, &hc, 4, 2);
    CHECK(pool.size >= sizeof(void *) && pool.size % 8 == 0);
    uint8_t *small = tendril_dma_pool_alloc(&pool, &dma);
    CHECK(small != NULL && ((uintptr_t)small & 7) == 0);
    tendril_dma_pool_free(&pool, small, dma);
    tendril_dma_pool_destroy(&pool);
    tendril_dma_pool_init(&pool, &hc, 64, 64);
    glue_fail_alloc(1);
    CHECK(tendril_dma_pool_alloc(&pool, &dma) == NULL);
    glue_fail_alloc(2);
    CHECK(tendril_dma_pool_alloc(&pool, &dma) == NULL);
    tendril_dma_pool_destroy(&pool);
}

// Descriptors

static void descriptor_walk(void) {
    static const uint8_t d[] = { 3, 1, 0, 4, 2, 0, 0, 1 };
    const uint8_t *end = d + sizeof(d);
    CHECK(tendril_desc_next(NULL, end) == NULL);
    CHECK(tendril_desc_next(d + 7, end) == NULL);
    CHECK(tendril_desc_next(d + 6, end) == NULL);
    CHECK(tendril_desc_next(d + 3, d + 5) == NULL);
    CHECK(tendril_desc_next(d, end) == d + 3);
    // The next descriptor's length too short, or past the end.
    static const uint8_t bad[] = { 2, 1, 1, 9, 2, 1, 5, 9 };
    CHECK(tendril_desc_next(bad, bad + 4) == NULL);
    CHECK(tendril_desc_next(bad + 4, bad + 8) == NULL);
    CHECK(tendril_desc_find(d, end, 2) == d + 3);
    CHECK(tendril_desc_find(d, end, 9) == NULL);
    CHECK(tendril_desc_find(d + 7, end, 1) == NULL);
    CHECK(tendril_desc_find(d + 6, end, 0) == NULL);
    CHECK(tendril_desc_find(bad + 6, bad + 8, 5) == NULL);
}

static void configuration_checks(void) {
    static const uint8_t config[] = {
        9, TENDRIL_DT_CONFIGURATION, 18, 0, 1, 1, 0, 0x80, 50,
        9, TENDRIL_DT_INTERFACE, 0, 0, 0, 0, 0, 0, 0
    };
    CHECK(tendril_config_valid(config, sizeof(config)));
    CHECK(!tendril_config_valid(config, 8));
    static const uint8_t wrong_type[] = { 9, TENDRIL_DT_DEVICE, 9, 0, 0, 0, 0, 0, 0 };
    CHECK(!tendril_config_valid(wrong_type, sizeof(wrong_type)));
    static const uint8_t short_head[] = { 8, TENDRIL_DT_CONFIGURATION, 9, 0, 0, 0, 0, 0, 0 };
    CHECK(!tendril_config_valid(short_head, sizeof(short_head)));
}

// Quirk tables

static void controller_quirks(void) {
    CHECK(tendril_pci_hc_quirks(TENDRIL_HC_XHCI, 0x1033, 0x0194) == TENDRIL_HC_QUIRK_NO_64BIT);
    uint32_t lost = TENDRIL_HC_QUIRK_EHCI_LOST_INTR;
    CHECK(tendril_pci_hc_quirks(TENDRIL_HC_EHCI, 0x1002, 0x4396) == lost);
    CHECK(tendril_pci_hc_quirks(TENDRIL_HC_XHCI, 0x1033, 0x0001) == 0);
    CHECK(tendril_pci_hc_quirks(TENDRIL_HC_EHCI, 0x1033, 0x0194) == 0);
    CHECK(tendril_pci_hc_quirks(TENDRIL_HC_OHCI, 0x1002, 0x4396) == 0);
}

static void device_quirk_rows(void) {
    static const struct tendril_quirk first[] = {
        { 0x1111, 0x0001, 0x0100, 0x0200, (uint32_t)1 << 0 },
        { 0x1111, 0x0000, 0x0000, 0xffff, ((uint32_t)1 << 1) | TENDRIL_QUIRK_EVERY_PRODUCT }
    };
    static const struct tendril_quirk second[] = {
        { 0x1111, 0x0001, 0x0000, 0xffff, (uint32_t)1 << 2 }
    };
    static struct tendril_quirk_list a = { first, 2, NULL };
    static struct tendril_quirk_list b = { second, 1, NULL };
    CHECK(tendril_quirks_add(-1, &a) == TENDRIL_ERR_INVALID);
    CHECK(tendril_quirks_add(TENDRIL_QUIRKS_NET, &a) == TENDRIL_OK);
    CHECK(tendril_quirks_add(TENDRIL_QUIRKS_NET, &b) == TENDRIL_OK);
    struct tendril_device_descriptor desc;
    memset(&desc, 0, sizeof(struct tendril_device_descriptor));
    desc.vendor_id = tendril_le16(0x1111);
    desc.product_id = tendril_le16(0x0001);
    desc.bcd_device = tendril_le16(0x0150);
    CHECK(tendril_quirks(TENDRIL_QUIRKS_NET, NULL, 0, &desc) == 7);
    // Out of the bcdDevice range at either end, and another product.
    desc.bcd_device = tendril_le16(0x0050);
    CHECK(tendril_quirks(TENDRIL_QUIRKS_NET, NULL, 0, &desc) == 6);
    desc.bcd_device = tendril_le16(0x0250);
    CHECK(tendril_quirks(TENDRIL_QUIRKS_NET, NULL, 0, &desc) == 6);
    desc.product_id = tendril_le16(0x0002);
    CHECK(tendril_quirks(TENDRIL_QUIRKS_NET, first, 2, &desc) == 2);
    desc.vendor_id = tendril_le16(0x2222);
    CHECK(tendril_quirks(TENDRIL_QUIRKS_NET, NULL, 0, &desc) == 0);
}

// Controllers

static void pci_types(void) {
    static const struct {
        uint32_t class_code;
        int type;
    } known[] = {
        { 0x0c0300, TENDRIL_HC_UHCI },
        { 0x0c0310, TENDRIL_HC_OHCI },
        { 0x0c0320, TENDRIL_HC_EHCI },
        { 0x0c0330, TENDRIL_HC_XHCI }
    };
    for (size_t i = 0; i < sizeof(known) / sizeof(known[0]); i++) {
        int type = -1;
        CHECK(tendril_pci_hc_type(known[i].class_code, &type) && type == known[i].type);
    }
    int type = -1;
    CHECK(!tendril_pci_hc_type(0x0c0340, &type) && !tendril_pci_hc_type(0x0c0400, &type));
}

// Register reads for the waits: the value goes to `target` after `reads`
// reads, or reads as all ones.
struct regs {
    struct glue_device dev;
    size_t reads;
    uint32_t target;
    bool gone;
};

static uint32_t regs_read(struct glue_device *dev, uint32_t offset, size_t size) {
    struct regs *r = (struct regs *)(void *)dev;
    (void)offset;
    (void)size;
    if (r->gone) {
        return 0xffffffff;
    }
    if (r->reads != 0) {
        r->reads--;
        return 0;
    }
    return r->target;
}

static void register_waits(void) {
    static struct regs r;
    memset(&r, 0, sizeof(struct regs));
    r.dev.read = regs_read;
    struct tendril_hc hc;
    memset(&hc, 0, sizeof(struct tendril_hc));
    hc.ctx = &r;
    r.reads = 3;
    r.target = 0x5;
    CHECK(tendril_hc_wait32(&hc, 0, 0x4, 0x4, 1000));
    r.reads = 3;
    CHECK(tendril_hc_wait16(&hc, 0, 0x4, 0x4, 1000));
    // Timing out, the register read a last time.
    r.reads = 100000;
    CHECK(!tendril_hc_wait32(&hc, 0, 0x4, 0x4, 10));
    r.reads = 100000;
    CHECK(!tendril_hc_wait16(&hc, 0, 0x4, 0x4, 10));
    // A controller taken away reads as all ones, which ends the wait at once
    // unless all ones is what it waits for.
    r.gone = true;
    CHECK(!tendril_hc_wait32(&hc, 0, 0x4, 0x0, 1000000));
    CHECK(tendril_hc_wait32(&hc, 0, 0xffffffff, 0xffffffff, 10));
    CHECK(!tendril_hc_wait32(&hc, 0, 0xffffffff, 0, 10));
}

static void time_and_frames(void) {
    uint64_t start = glue_time();
    tendril_delay_us(5);
    CHECK(glue_time() >= start + 5000);
    struct tendril_hc hc;
    memset(&hc, 0, sizeof(struct tendril_hc));
    hc.frame = 2040;
    CHECK(tendril_frame_update(&hc, 5, 0x7ff) == 2053);
    CHECK(tendril_frame_update(&hc, 6, 0x7ff) == 2054);
}

static void addresses(void) {
    struct tendril_hc hc;
    memset(&hc, 0, sizeof(struct tendril_hc));
    CHECK(tendril_address_alloc(&hc) == 1);
    memset(hc.addresses, 0xff, sizeof(hc.addresses));
    CHECK(tendril_address_alloc(&hc) == 0);
    tendril_address_free(&hc, 0);
    tendril_address_free(&hc, 77);
    CHECK(tendril_address_alloc(&hc) == 77);
}

static size_t ran;
static struct tendril_hc *timer_hc;
static struct tendril_timer timers[2];

static void count_work(struct tendril_work *work) {
    (void)work;
    ran++;
}

// The first timer to run cancels the other, which is queued to run already.
static void cancel_other(struct tendril_work *work) {
    struct tendril_timer *other = &timers[1];
    (void)work;
    ran++;
    CHECK(tendril_timer_armed(other));
    tendril_timer_cancel(timer_hc, other);
    CHECK(!tendril_timer_armed(other));
}

static void work_and_timers(void) {
    struct tendril_hc *hc = fake_hc_add(1);
    if (hc == NULL) {
        CHECK(false);
        return;
    }
    fake_hc_run(hc, 10);
    timer_hc = hc;
    ran = 0;
    // A timer never set up, zeroed as its structure was allocated, is idle.
    struct tendril_timer zeroed;
    memset(&zeroed, 0, sizeof(struct tendril_timer));
    CHECK(!tendril_timer_armed(&zeroed));
    struct tendril_work work;
    tendril_work_init(&work, count_work);
    hc_lock(hc);
    tendril_queue_work(hc, &work);
    tendril_queue_work(hc, &work);
    tendril_work_cancel(hc, &work);
    tendril_work_cancel(hc, &work);
    tendril_queue_work(hc, &work);
    tendril_timer_init(&timers[0], cancel_other);
    tendril_timer_init(&timers[1], count_work);
    tendril_timer_arm(hc, &timers[0], 1000);
    tendril_timer_arm(hc, &timers[1], 2000);
    hc_unlock(hc);
    glue_set_now(glue_time() + 10000);
    (void)tendril_hc_poll(hc);
    CHECK(ran == 2);
    fake_hc_remove(hc);
}

static void root_hub_calls(void) {
    struct tendril_hc bare;
    memset(&bare, 0, sizeof(struct tendril_hc));
    tendril_roothub_changed(&bare, 1);
    tendril_roothub_hold(&bare, 1, 10);
    tendril_roothub_powered(&bare, 1, 10);
    tendril_roothub_reconnect(&bare, 1, 10);
    struct tendril_hc *hc = fake_hc_add(2);
    if (hc == NULL) {
        CHECK(false);
        return;
    }
    CHECK(fake_hc_settle(hc, 1000));
    hc_lock(hc);
    tendril_roothub_changed(hc, 3);
    for (size_t port = 0; port <= 3; port++) {
        tendril_roothub_hold(hc, (uint8_t)port, 50);
        tendril_roothub_powered(hc, (uint8_t)port, 50);
        tendril_roothub_reconnect(hc, (uint8_t)port, 50);
    }
    // A port with a wait running or a request to take is not idle.
    struct tendril_port *port = &hc->root.ports[0];
    CHECK(tendril_port_idle(port));
    tendril_timer_arm(hc, &port->timer, 1000);
    CHECK(!tendril_port_idle(port));
    tendril_timer_cancel(hc, &port->timer);
    port->pm_request = PORT_PM_SUSPEND;
    CHECK(!tendril_port_idle(port));
    port->pm_request = PORT_PM_NONE;
    hc_unlock(hc);
    // Held, and waiting for a device, the ports are not ready for a while.
    CHECK(!tendril_hc_ready(hc));
    CHECK(fake_hc_settle(hc, 5000));
    fake_hc_remove(hc);
}

static void controller_accessors(void) {
    struct tendril_hc_config config = { 0 };
    config.type = 99;
    struct tendril_hc *none = NULL;
    CHECK(tendril_hc_add(&config, &none) == TENDRIL_ERR_UNSUPPORTED && none == NULL);
    struct fake_hc_options options = { 0 };
    options.quirks = TENDRIL_HC_QUIRK_NO_STREAMS;
    struct tendril_hc *hc = fake_hc_add_with(3, &options);
    if (hc == NULL) {
        CHECK(false);
        return;
    }
    CHECK(tendril_hc_type(hc) == TENDRIL_HC_XHCI);
    CHECK(tendril_hc_quirks(hc) == TENDRIL_HC_QUIRK_NO_STREAMS);
    CHECK(tendril_hc_num_ports(hc) == 3);
    CHECK(tendril_hc_port_device(hc, 0) == NULL && tendril_hc_port_device(hc, 4) == NULL);
    CHECK(!tendril_hc_irq(hc));
    uint32_t frame = tendril_hc_frame_number(hc);
    fake_hc_run(hc, 5);
    CHECK(tendril_hc_frame_number(hc) >= frame + 5);
    hc->dead = true;
    CHECK(tendril_hc_frame_number(hc) == 0 && !tendril_hc_irq(hc));
    hc->dead = false;
    fake_hc_remove(hc);
}

// A PCI controller has its IDs read, its quirks looked up, and its decoding
// and bus mastering switched on, again after a resume.
static void pci_controller(void) {
    struct fake_hc_options options = { 0 };
    options.pci = true;
    options.vendor = 0x1033;
    options.device = 0x0194;
    options.revision = 3;
    struct tendril_hc *hc = fake_hc_add_with(1, &options);
    if (hc == NULL) {
        CHECK(false);
        return;
    }
    CHECK((tendril_hc_quirks(hc) & TENDRIL_HC_QUIRK_NO_64BIT) != 0);
    CHECK(hc->pci_revision == 3 && fake_hc_pci_command() == 0x0006);
    CHECK(fake_hc_settle(hc, 1000));
    CHECK(tendril_hc_suspend(hc, false) == TENDRIL_OK);
    CHECK(tendril_hc_resume(hc) == TENDRIL_OK);
    fake_hc_remove(hc);
}

static const struct check_case cases[] = {
    { "signed_numbers", signed_numbers },
    { "unsigned_numbers", unsigned_numbers },
    { "characters_and_strings", characters_and_strings },
    { "logging", logging },
    { "allocations", allocations },
    { "dma_memory", dma_memory },
    { "dma_pools", dma_pools },
    { "descriptor_walk", descriptor_walk },
    { "configuration_checks", configuration_checks },
    { "controller_quirks", controller_quirks },
    { "device_quirk_rows", device_quirk_rows },
    { "pci_types", pci_types },
    { "register_waits", register_waits },
    { "time_and_frames", time_and_frames },
    { "addresses", addresses },
    { "work_and_timers", work_and_timers },
    { "root_hub_calls", root_hub_calls },
    { "controller_accessors", controller_accessors },
    { "pci_controller", pci_controller }
};

int main(int argc, char **argv) {
    return check_main(argc, argv, cases, sizeof(cases) / sizeof(struct check_case));
}
