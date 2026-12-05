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

// Runs a fuzz target over the files given, and the files of the directories
// given, without libFuzzer: for the sanitiser and coverage builds.

// For sigaction().
#define _POSIX_C_SOURCE 200809L

#include <dirent.h>
#include <signal.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/time.h>
#include <unistd.h>

// The CPU time an input may take: the slowest take tens of seconds under the
// sanitisers, so only one that hangs runs out of it.
#define CPU_LIMIT_S 300

int LLVMFuzzerTestOneInput(const uint8_t *data, size_t size);

static size_t runs;
// What to say of the input running, should it run out of time.
static char out_of_time_message[4200];

static void out_of_time(int sig) {
    (void)sig;
    (void)write(2, out_of_time_message, strlen(out_of_time_message));
    abort();
}

static void run_file(const char *path) {
    FILE *f = fopen(path, "rb");
    if (f == NULL) {
        return;
    }
    size_t room = 1 << 16;
    size_t size = 0;
    uint8_t *data = malloc(room);
    size_t n;
    while (data != NULL && (n = fread(data + size, 1, room - size, f)) > 0) {
        size += n;
        if (size == room) {
            room *= 2;
            data = realloc(data, room);
        }
    }
    fclose(f);
    if (data == NULL) {
        abort();
    }
    snprintf(
        out_of_time_message, sizeof(out_of_time_message),
        "replay: %s ran out of its %d s of CPU time\n",
        path, CPU_LIMIT_S
    );
    struct itimerval limit = { { 0, 0 }, { CPU_LIMIT_S, 0 } };
    setitimer(ITIMER_PROF, &limit, NULL);
    LLVMFuzzerTestOneInput(data, size);
    struct itimerval off = { { 0, 0 }, { 0, 0 } };
    setitimer(ITIMER_PROF, &off, NULL);
    free(data);
    runs++;
}

static void run_path(const char *path) {
    struct stat st;
    if (stat(path, &st) != 0) {
        return;
    }
    if (!S_ISDIR(st.st_mode)) {
        run_file(path);
        return;
    }
    DIR *dir = opendir(path);
    if (dir == NULL) {
        return;
    }
    struct dirent *e;
    while ((e = readdir(dir)) != NULL) {
        if (e->d_name[0] == '.') {
            continue;
        }
        char full[4096];
        snprintf(full, sizeof(full), "%s/%s", path, e->d_name);
        run_path(full);
    }
    closedir(dir);
}

int main(int argc, char **argv) {
    struct sigaction sa;
    memset(&sa, 0, sizeof(struct sigaction));
    sa.sa_handler = out_of_time;
    sigaction(SIGPROF, &sa, NULL);
    for (size_t i = 1; i < (size_t)argc; i++) {
        run_path(argv[i]);
    }
    printf("%s: %zu inputs\n", argv[0], runs);
    return 0;
}
