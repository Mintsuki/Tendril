# Host tests: the core and the class drivers built for the host over a fake
# controller, and the controller drivers over emulated controllers (the
# unit/hcd_*.c tests), with sanitisers, fuzzers, and coverage.
#
#   make check        unit tests under ASan and UBSan (Clang and GCC) and MSan
#   make fuzz         every fuzzer for FUZZ_SECONDS seconds each
#   make replay       the fuzzers' corpora replayed under the sanitisers
#   make coverage     line coverage of src/ from the tests and the corpora
#
# VARIANT=<name> with `units`, `fuzzers`, or `replayers` builds one variant.
# RUN=<command> runs every test and fuzzer under a command, such as
# `taskset -c 0-7`.

ROOT := ..
BUILD := build
FUZZ_SECONDS ?= 60
JOBS ?= $(shell nproc)
RUN ?=

LIB_SRC := $(wildcard $(ROOT)/src/core/*.c) $(wildcard $(ROOT)/src/class/*.c)
HCD_SRC := $(wildcard $(ROOT)/src/hcd/*.c)
HOST_SRC := $(wildcard host/*.c)
UNITS := $(basename $(notdir $(wildcard unit/*.c)))
FUZZERS := $(basename $(notdir $(wildcard fuzz/fuzz_*.c)))

DEFS := -DTENDRIL_NO_UHCI -DTENDRIL_NO_OHCI -DTENDRIL_NO_EHCI
INC := -I$(ROOT)/include -I.
WARN := -Wall -Wextra -Werror
LIB_STD := -std=c99 -pedantic
TEST_STD := -std=c11 -pedantic

SAN := -fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer

ifeq ($(VARIANT),asan-clang)
CC := clang
FLAGS := -O1 -g $(SAN)
else ifeq ($(VARIANT),asan-gcc)
CC := gcc
FLAGS := -O1 -g $(SAN)
else ifeq ($(VARIANT),msan)
CC := clang
FLAGS := -O1 -g -fsanitize=memory -fsanitize-memory-track-origins -fno-omit-frame-pointer \
	-DGLUE_NO_POISON
else ifeq ($(VARIANT),cov)
CC := clang
FLAGS := -O0 -g -fprofile-instr-generate -fcoverage-mapping
else ifeq ($(VARIANT),fuzz)
CC := clang
FLAGS := -O1 -g -fsanitize=fuzzer-no-link,address,undefined -fno-sanitize-recover=all \
	-fno-omit-frame-pointer
endif

OUT := $(BUILD)/$(VARIANT)
LIB_OBJ := $(patsubst $(ROOT)/src/%.c,$(OUT)/lib/%.o,$(LIB_SRC))
HOST_OBJ := $(patsubst %.c,$(OUT)/%.o,$(HOST_SRC))
# The whole library, controller drivers included, for the emulators, and the
# host objects but the fake controller and what uses it.
FULL_LIB_OBJ := $(patsubst $(ROOT)/src/%.c,$(OUT)/full/%.o,$(LIB_SRC) $(HCD_SRC))
HCD_HOST_OBJ := $(filter-out $(OUT)/host/fake_hc.o $(OUT)/host/exercise.o,$(HOST_OBJ))

.PHONY: all check fuzz replay coverage seeds units fuzzers replayers clean
# Objects that pattern rules chain through are kept, not rebuilt every time.
.SECONDARY:

all: check

$(OUT)/lib/%.o: $(ROOT)/src/%.c
	@mkdir -p $(dir $@)
	$(CC) $(LIB_STD) $(WARN) $(FLAGS) $(DEFS) $(INC) -c -o $@ $<

$(OUT)/full/%.o: $(ROOT)/src/%.c
	@mkdir -p $(dir $@)
	$(CC) $(LIB_STD) $(WARN) $(FLAGS) $(INC) -c -o $@ $<

$(OUT)/%.o: %.c $(wildcard host/*.h)
	@mkdir -p $(dir $@)
	$(CC) $(TEST_STD) $(WARN) $(FLAGS) $(DEFS) $(INC) -c -o $@ $<

$(OUT)/bin/%: $(OUT)/unit/%.o $(HOST_OBJ) $(LIB_OBJ)
	@mkdir -p $(dir $@)
	$(CC) $(FLAGS) -o $@ $^

$(OUT)/bin/hcd_%: $(OUT)/unit/hcd_%.o $(HCD_HOST_OBJ) $(FULL_LIB_OBJ)
	@mkdir -p $(dir $@)
	$(CC) $(FLAGS) -o $@ $^

$(OUT)/fuzz/bin/%: $(OUT)/fuzz/%.o $(HOST_OBJ) $(LIB_OBJ)
	@mkdir -p $(dir $@)
	$(CC) $(FLAGS) -fsanitize=fuzzer -o $@ $^

$(OUT)/replay/%: $(OUT)/fuzz/%.o $(OUT)/fuzz/replay.o $(HOST_OBJ) $(LIB_OBJ)
	@mkdir -p $(dir $@)
	$(CC) $(FLAGS) -o $@ $^

$(OUT)/seeds: $(OUT)/fuzz/seeds.o $(HOST_OBJ) $(LIB_OBJ)
	@mkdir -p $(dir $@)
	$(CC) $(FLAGS) -o $@ $^

# Seed corpora, made from the models.
seeds:
	$(MAKE) -j$(JOBS) VARIANT=asan-clang $(BUILD)/asan-clang/seeds
	mkdir -p $(addprefix $(BUILD)/seeds/,$(FUZZERS))
	$(RUN) $(BUILD)/asan-clang/seeds $(BUILD)/seeds

units: $(addprefix $(OUT)/bin/,$(UNITS))
fuzzers: $(addprefix $(OUT)/fuzz/bin/,$(FUZZERS))
replayers: $(addprefix $(OUT)/replay/,$(FUZZERS))

# Runs every unit test of a variant, and fails if any of them did.
run-units: units
	@failed=; \
	for t in $(UNITS); do \
		echo "== $(VARIANT) $$t"; \
		$(RUN) $(OUT)/bin/$$t || { echo "FAIL $(VARIANT) $$t"; failed="$$failed $$t"; }; \
	done; \
	test -z "$$failed" || { echo "FAIL $(VARIANT):$$failed"; exit 1; }

check:
	$(MAKE) -j$(JOBS) VARIANT=asan-clang units
	$(MAKE) VARIANT=asan-clang run-units
	$(MAKE) -j$(JOBS) VARIANT=asan-gcc units
	$(MAKE) VARIANT=asan-gcc run-units
	$(MAKE) -j$(JOBS) VARIANT=msan units
	$(MAKE) VARIANT=msan run-units

fuzz: seeds
	$(MAKE) -j$(JOBS) VARIANT=fuzz fuzzers
	@for f in $(FUZZERS); do \
		mkdir -p $(BUILD)/corpus/$$f; \
		echo "== fuzzing $$f for $(FUZZ_SECONDS) s"; \
		$(RUN) $(BUILD)/fuzz/fuzz/bin/$$f -max_total_time=$(FUZZ_SECONDS) -print_final_stats=1 \
			-artifact_prefix=$(BUILD)/crash-$$f- $(BUILD)/corpus/$$f $(BUILD)/seeds/$$f \
			|| { echo "FAIL fuzzing $$f"; exit 1; }; \
	done

# Replays the seeds and the corpora under each sanitiser build.
replay: seeds
	@for v in asan-clang msan; do \
		$(MAKE) -j$(JOBS) VARIANT=$$v replayers || exit 1; \
		for f in $(FUZZERS); do \
			echo "== $$v replaying $$f"; \
			$(RUN) $(BUILD)/$$v/replay/$$f $(BUILD)/seeds/$$f $(BUILD)/corpus/$$f \
				|| { echo "FAIL $$v replaying $$f"; exit 1; }; \
		done; \
	done

coverage: seeds
	rm -rf $(BUILD)/cov/prof
	$(MAKE) -j$(JOBS) VARIANT=cov units replayers
	@for t in $(UNITS); do \
		LLVM_PROFILE_FILE=$(BUILD)/cov/prof/unit-$$t-%p.profraw $(RUN) $(BUILD)/cov/bin/$$t >/dev/null \
			|| echo "FAIL cov $$t"; \
	done
	@for f in $(FUZZERS); do \
		LLVM_PROFILE_FILE=$(BUILD)/cov/prof/fuzz-$$f-%p.profraw $(RUN) $(BUILD)/cov/replay/$$f \
			$(BUILD)/seeds/$$f $(BUILD)/corpus/$$f >/dev/null || echo "FAIL cov $$f"; \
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

clean:
	rm -rf $(BUILD)
