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
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <host/check.h>
#include <host/glue.h>
#include <host/model.h>

static size_t failures;

bool check_true(bool ok, const char *expression, const char *file, int line) {
    if (!ok) {
        failures++;
        fprintf(stderr, "%s:%d: check failed: %s\n", file, line, expression);
    }
    return ok;
}

static bool wanted(int argc, char **argv, const char *name) {
    if (argc <= 1) {
        return true;
    }
    for (size_t i = 1; i < (size_t)argc; i++) {
        if (strcmp(argv[i], name) == 0) {
            return true;
        }
    }
    return false;
}

int check_main(int argc, char **argv, const struct check_case *cases, size_t count) {
    return check_main_iommu(argc, argv, cases, count, GLUE_IOMMU_OFF);
}

int check_main_iommu(
    int argc,
    char **argv,
    const struct check_case *cases,
    size_t count,
    int iommu
) {
    size_t failed = 0;
    size_t ran = 0;
    for (size_t i = 0; i < count; i++) {
        if (!wanted(argc, argv, cases[i].name)) {
            continue;
        }
        failures = 0;
        glue_reset();
        glue_iommu(iommu);
        model_rules_clear();
        cases[i].run();
        // Whatever the case allocated through the glue is given back.
        size_t left = glue_outstanding();
        if (left != 0) {
            fprintf(stderr, "%s: %zu allocations left\n", cases[i].name, left);
            failures++;
        }
        ran++;
        if (failures != 0) {
            failed++;
            printf("FAIL %s (%zu)\n", cases[i].name, failures);
        } else {
            printf("PASS %s\n", cases[i].name);
        }
        fflush(stdout);
    }
    printf("%s: %zu of %zu cases passed\n", argv[0], ran - failed, ran);
    return failed == 0 && ran != 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}
