# Host tests: the core and the class drivers built for the host over a fake
# controller, and the controller drivers over emulated controllers (the
# unit/hcd_*.c tests), with sanitisers, fuzzers, and coverage.
#
#   make -jN check    unit tests under ASan and UBSan (Clang and GCC) and MSan,
#                     N at once
#   make -jN fuzz     every fuzzer for FUZZ_SECONDS, in N processes each
#   make -jN replay   the fuzzers' corpora replayed under the sanitisers, in N
#                     processes
#   make -jN coverage line coverage of src/ from the tests and the corpora
#
# VARIANT=<name> with `units`, `run-units`, `fuzzers`, or `replayers` builds
# or runs one variant.

# Nuke built-in rules.
.SUFFIXES:

# Delete the target of a failed recipe.
.DELETE_ON_ERROR:

# GNU make before 3.81 takes this for an undefined variable.
ifeq ($(or yes),)
    $(error GNU make 3.81 or later is required)
endif

# User controllable build variant: asan-ubsan-clang, asan-ubsan-gcc, msan,
# cov, or fuzz.
VARIANT := asan-ubsan-clang

# User controllable time each fuzzer runs for, in seconds.
FUZZ_SECONDS := 60

# User controllable C flags, C preprocessor flags, and linker flags, which come
# after the variant's. None by default.
CFLAGS :=
CPPFLAGS :=
LDFLAGS :=

ifeq ($(filter $(VARIANT),asan-ubsan-clang asan-ubsan-gcc msan cov fuzz),)
    $(error Variant $(VARIANT) not supported)
endif

override ROOT := ..
override BUILD := build
override OUT := $(BUILD)/$(VARIANT)

# Quotes a make variable for the shell, within single quotes.
override SHESCAPE = $(subst ','\'',$(1))

# The job count among make arguments, given as a quoted shell word: options
# end at " -- ", and the first word of MAKEFLAGS may lack its dash.
override JOBS_IN = $(shell printf ' %s\n' $(1) | sed -n -e 's/ -- .*//' -e 's/^ *j/ -j/' -e 's/.* --jobs[= ]\{1,\}\([0-9][0-9]*\).*/\1/p' -e 's/.* -j *\([0-9][0-9]*\).*/\1/p')

# The job count make was given. GNU make 4.2 and later keep it in MAKEFLAGS
# however it was passed; older ones leave it on their command line, or in the
# MAKEFLAGS of the environment they started with, which $(shell) still sees.
override PARALLELISM = $(or $(call JOBS_IN,'$(call SHESCAPE,$(MAKEFLAGS))'),$(call JOBS_IN,"`ps -o args= -p $$PPID`"),$(call JOBS_IN,"$$MAKEFLAGS"),1)

# Runs replayer $(1) over the seeds and the corpus of fuzzer $(2), in the
# environment $(3), the inputs split over as many processes as make has jobs.
override REPLAY = find $(BUILD)/seeds/$(2) $(BUILD)/corpus/$(2) -type f 2>/dev/null \
    | $(3) xargs -P $(PARALLELISM) -n 100 $(1) >/dev/null

# Internal compiler and flags of each variant, and the environment its unit
# tests run in.
override UNIT_ENV :=
override SANITISE := -fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer
ifeq ($(VARIANT),asan-ubsan-clang)
    override CC := clang
    override VARIANT_FLAGS := -O1 -g $(SANITISE)
endif
ifeq ($(VARIANT),asan-ubsan-gcc)
    override CC := gcc
    override VARIANT_FLAGS := -O1 -g $(SANITISE)
endif
ifeq ($(VARIANT),msan)
    override CC := clang
    override VARIANT_FLAGS := \
        -O1 \
        -g \
        -fsanitize=memory \
        -fsanitize-memory-track-origins \
        -fno-omit-frame-pointer
endif
ifeq ($(VARIANT),cov)
    override CC := clang
    override VARIANT_FLAGS := -O0 -g -fprofile-instr-generate -fcoverage-mapping
    override UNIT_ENV = LLVM_PROFILE_FILE=$(BUILD)/cov/prof/unit-$*-%p.profraw
endif
ifeq ($(VARIANT),fuzz)
    override CC := clang
    override VARIANT_FLAGS := \
        -O1 \
        -g \
        -fsanitize=fuzzer-no-link,address,undefined \
        -fno-sanitize-recover=all \
        -fno-omit-frame-pointer
endif

# Internal C flags that should not be changed by the user. The library builds
# as C99, the tests as C11.
override CFLAGS := \
    $(VARIANT_FLAGS) \
    $(CFLAGS) \
    -Wall \
    -Wextra \
    -Werror \
    -pedantic
override LIB_CFLAGS := -std=c99 $(CFLAGS)
override TEST_CFLAGS := -std=c11 $(CFLAGS)

# Internal C preprocessor flags that should not be changed by the user. MSan
# finds memory the glue poisons uninitialised on its own.
override CPPFLAGS := \
    -I $(ROOT)/include \
    -I . \
    $(CPPFLAGS) \
    -MD \
    -MP
ifeq ($(VARIANT),msan)
    override CPPFLAGS += \
        -DGLUE_NO_POISON
endif

# Internal linker flags that should not be changed by the user.
override LDFLAGS := \
    $(VARIANT_FLAGS) \
    $(LDFLAGS)

# Use "find" to list the sources: the library's, but its xHCI driver, whose
# operations the fake controller stands in for, and the tests'.
override LIB_SRC := $(shell find -L $(ROOT)/src -type f -name '*.c' ! -path '$(ROOT)/src/hcd/xhci.c' 2>/dev/null | LC_ALL=C sort)
override HOST_SRC := $(shell find -L host -type f -name '*.c' 2>/dev/null | LC_ALL=C sort)
override UNITS := $(basename $(notdir $(shell find -L unit -type f -name '*.c' 2>/dev/null | LC_ALL=C sort)))
override FUZZERS := $(basename $(notdir $(shell find -L fuzz -type f -name 'fuzz_*.c' 2>/dev/null | LC_ALL=C sort)))

# The objects, and their header dependencies. The emulators take the whole
# library, and the host objects but the fake controller and what uses it.
override LIB_OBJ := $(patsubst $(ROOT)/src/%.c,$(OUT)/lib/%.o,$(LIB_SRC))
override FULL_LIB_OBJ := $(LIB_OBJ) $(OUT)/lib/hcd/xhci.o
override HOST_OBJ := $(patsubst %.c,$(OUT)/%.o,$(HOST_SRC))
override HCD_HOST_OBJ := $(filter-out \
    $(OUT)/host/fake_hc.o $(OUT)/host/exercise.o $(OUT)/host/comm_script.o \
    $(OUT)/host/tree.o,$(HOST_OBJ))
override TEST_OBJ := \
    $(addprefix $(OUT)/unit/,$(addsuffix .o,$(UNITS))) \
    $(addprefix $(OUT)/fuzz/,$(addsuffix .o,$(FUZZERS) replay seeds))
override HEADER_DEPS := $(FULL_LIB_OBJ:.o=.d) $(HOST_OBJ:.o=.d) $(TEST_OBJ:.o=.d)

# Default target. This must come first, before header dependencies.
.PHONY: all
all: check

# Include header dependencies.
-include $(HEADER_DEPS)

# Objects that pattern rules chain through are kept, not rebuilt every time.
.SECONDARY:

# Compilation rules for the library's files.
$(OUT)/lib/%.o: $(ROOT)/src/%.c GNUmakefile
	mkdir -p "$(dir $@)"
	$(CC) $(LIB_CFLAGS) $(CPPFLAGS) -c $< -o $@

# Compilation rules for the tests' files.
$(OUT)/%.o: %.c GNUmakefile
	mkdir -p "$(dir $@)"
	$(CC) $(TEST_CFLAGS) $(CPPFLAGS) -c $< -o $@

# Link rules for the unit tests, the fuzzers, and their replayers, those of the
# controller drivers over the emulators first, as GNU make before 3.82 takes
# the first pattern that matches rather than the most specific, and for the
# seed maker.
$(OUT)/bin/hcd_%: $(OUT)/unit/hcd_%.o $(HCD_HOST_OBJ) $(FULL_LIB_OBJ)
	mkdir -p "$(dir $@)"
	$(CC) $(LDFLAGS) $^ -o $@

$(OUT)/bin/%: $(OUT)/unit/%.o $(HOST_OBJ) $(LIB_OBJ)
	mkdir -p "$(dir $@)"
	$(CC) $(LDFLAGS) $^ -o $@

$(OUT)/fuzz/bin/fuzz_hcd_%: $(OUT)/fuzz/fuzz_hcd_%.o $(HCD_HOST_OBJ) $(FULL_LIB_OBJ)
	mkdir -p "$(dir $@)"
	$(CC) $(LDFLAGS) -fsanitize=fuzzer $^ -o $@

$(OUT)/fuzz/bin/%: $(OUT)/fuzz/%.o $(HOST_OBJ) $(LIB_OBJ)
	mkdir -p "$(dir $@)"
	$(CC) $(LDFLAGS) -fsanitize=fuzzer $^ -o $@

$(OUT)/replay/fuzz_hcd_%: $(OUT)/fuzz/fuzz_hcd_%.o $(OUT)/fuzz/replay.o $(HCD_HOST_OBJ) $(FULL_LIB_OBJ)
	mkdir -p "$(dir $@)"
	$(CC) $(LDFLAGS) $^ -o $@

$(OUT)/replay/%: $(OUT)/fuzz/%.o $(OUT)/fuzz/replay.o $(HOST_OBJ) $(LIB_OBJ)
	mkdir -p "$(dir $@)"
	$(CC) $(LDFLAGS) $^ -o $@

$(OUT)/seeds: $(OUT)/fuzz/seeds.o $(HOST_OBJ) $(LIB_OBJ)
	mkdir -p "$(dir $@)"
	$(CC) $(LDFLAGS) $^ -o $@

.PHONY: units
units: $(addprefix $(OUT)/bin/,$(UNITS))

.PHONY: fuzzers
fuzzers: $(addprefix $(OUT)/fuzz/bin/,$(FUZZERS))

.PHONY: replayers
replayers: $(addprefix $(OUT)/replay/,$(FUZZERS))

# Seed corpora, made from the models.
.PHONY: seeds
seeds:
	$(MAKE) VARIANT=asan-ubsan-clang $(BUILD)/asan-ubsan-clang/seeds
	mkdir -p $(addprefix $(BUILD)/seeds/,$(FUZZERS))
	$(BUILD)/asan-ubsan-clang/seeds $(BUILD)/seeds

# Runs every unit test of a variant, as many at once as make has jobs, and
# fails if any of them did. Each keeps its output in $(OUT)/logs/ and prints
# one line as it ends, so that none interleave: the logs of those that failed
# follow once all have ended.
.PHONY: run-units
run-units: $(addprefix run-unit-,$(UNITS))
	@failed=; \
	for t in $(UNITS); do \
		if [ -e $(OUT)/logs/$$t.failed ]; then \
			echo "== $(OUT)/logs/$$t.log"; \
			cat $(OUT)/logs/$$t.log; \
			failed="$$failed $$t"; \
		fi; \
	done; \
	test -z "$$failed" || { echo "FAIL $(VARIANT):$$failed"; exit 1; }

.PHONY: $(addprefix run-unit-,$(UNITS))
$(addprefix run-unit-,$(UNITS)): run-unit-%: $(OUT)/bin/%
	@mkdir -p $(OUT)/logs; \
	rm -f $(OUT)/logs/$*.failed; \
	if $(UNIT_ENV) $< > $(OUT)/logs/$*.log 2>&1; then \
		echo "PASS $(VARIANT) $*"; \
	else \
		touch $(OUT)/logs/$*.failed; \
		echo "FAIL $(VARIANT) $*"; \
	fi

.PHONY: check
check:
	$(MAKE) VARIANT=asan-ubsan-clang run-units
	$(MAKE) VARIANT=asan-ubsan-gcc run-units
	$(MAKE) VARIANT=msan run-units

# Each fuzzer in turn, in as many processes as make has jobs, which log to
# build/fuzz-logs/ where there are several, as libFuzzer has them write there.
.PHONY: fuzz
fuzz: seeds
	$(MAKE) VARIANT=fuzz fuzzers
	@for f in $(FUZZERS); do \
		mkdir -p $(BUILD)/corpus/$$f $(BUILD)/fuzz-logs/$$f; \
		echo "== fuzzing $$f for $(FUZZ_SECONDS) s in $(PARALLELISM) processes"; \
		if [ $(PARALLELISM) -gt 1 ]; then \
			procs="-jobs=$(PARALLELISM) -workers=$(PARALLELISM)"; \
		else \
			procs=; \
		fi; \
		(cd $(BUILD)/fuzz-logs/$$f && '$(call SHESCAPE,$(CURDIR))/$(BUILD)/fuzz/fuzz/bin/'$$f \
			$$procs -max_total_time=$(FUZZ_SECONDS) -print_final_stats=1 \
			-artifact_prefix='$(call SHESCAPE,$(CURDIR))/$(BUILD)/crash-'$$f- \
			'$(call SHESCAPE,$(CURDIR))/$(BUILD)/corpus/'$$f '$(call SHESCAPE,$(CURDIR))/$(BUILD)/seeds/'$$f) \
			|| { echo "FAIL fuzzing $$f"; exit 1; }; \
	done

# Replays the seeds and the corpora under each sanitiser build.
.PHONY: replay
replay: seeds
	@for v in asan-ubsan-clang msan; do \
		$(MAKE) VARIANT=$$v replayers || exit 1; \
		for f in $(FUZZERS); do \
			echo "== $$v replaying $$f in $(PARALLELISM) processes"; \
			$(call REPLAY,$(BUILD)/$$v/replay/$$f,$$f) \
				|| { echo "FAIL $$v replaying $$f"; exit 1; }; \
		done; \
	done

.PHONY: coverage
coverage: seeds
	rm -rf $(BUILD)/cov/prof
	$(MAKE) VARIANT=cov replayers
	-$(MAKE) VARIANT=cov run-units
	@for f in $(FUZZERS); do \
		$(call REPLAY,$(BUILD)/cov/replay/$$f,$$f,LLVM_PROFILE_FILE=$(BUILD)/cov/prof/fuzz-$$f-%p.profraw) \
			|| echo "FAIL cov $$f"; \
	done
	llvm-profdata merge -sparse -o $(BUILD)/cov/merged.profdata $(BUILD)/cov/prof/*.profraw
	llvm-cov report $(BUILD)/cov/bin/$(firstword $(UNITS)) \
		$(addprefix -object=$(BUILD)/cov/bin/,$(wordlist 2,999,$(UNITS))) \
		$(addprefix -object=$(BUILD)/cov/replay/,$(FUZZERS)) \
		-instr-profile=$(BUILD)/cov/merged.profdata -ignore-filename-regex='tests/' \
		| tee $(BUILD)/cov/report.txt
	llvm-cov show $(BUILD)/cov/bin/$(firstword $(UNITS)) \
		$(addprefix -object=$(BUILD)/cov/bin/,$(wordlist 2,999,$(UNITS))) \
		$(addprefix -object=$(BUILD)/cov/replay/,$(FUZZERS)) \
		-instr-profile=$(BUILD)/cov/merged.profdata -ignore-filename-regex='tests/' \
		-format=html -output-dir=$(BUILD)/cov/html
	@echo "coverage: $(BUILD)/cov/report.txt, $(BUILD)/cov/html/index.html"

# Remove everything built, the corpora and the seeds included.
.PHONY: clean
clean:
	rm -rf $(BUILD)
