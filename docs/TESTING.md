# Testing Tendril

The tests in `tests/` build the library for the host and run it under
AddressSanitizer, UndefinedBehaviorSanitizer, and MemorySanitizer, with GCC
and Clang, as unit tests and as fuzzers. The core and the class drivers run
over a fake controller, which stands in for a controller driver, with models
of devices behind its root ports; the controller drivers run over emulated
controllers, in the `unit/hcd_*.c` tests.

## Running them

The tests need GCC, Clang with its sanitisers and libFuzzer, and, for
coverage, `llvm-profdata` and `llvm-cov`. From `tests/`:

```sh
make -j8 check    # every unit test under each sanitiser build
make -j8 fuzz     # every fuzzer for FUZZ_SECONDS seconds (60 by default)
make -j8 replay   # the fuzzers' corpora and seeds under the sanitisers
make -j8 coverage # line coverage of src/, in build/cov/
make clean
```

The builds, the unit tests, and the replays run as many jobs at once as make
is given, and `make fuzz` runs each fuzzer in as many processes, logging to
`build/fuzz-logs/` where there are several. Each unit test keeps its output in
`build/<variant>/logs/<test>.log`, which `make check` prints for the tests that
fail once all have ended.

`make check` builds three variants of everything, each in a directory of its
own under `build/`: `asan-ubsan-clang` and `asan-ubsan-gcc`, with
AddressSanitizer and UndefinedBehaviorSanitizer, and `msan`, with
MemorySanitizer. Any finding stops the test that made it. `VARIANT=<name>` with
`units`, `run-units`, `fuzzers`, or `replayers` builds or runs one variant,
also `cov` and `fuzz`, the builds `make coverage` and `make fuzz` use.
`taskset -c 0-7 make -j8 check` keeps every build and test on cores 0 to 7, as
each process inherits make's affinity.

A unit test runs its cases one after another, or those named on its command
line, as `build/asan-ubsan-clang/bin/core suspend halt`. Two environment
variables help with one that fails: `TENDRIL_TEST_LOG=<level>` prints the
library's log up to that level (4 for everything), and `TENDRIL_TEST_TRACE=1`
prints every transfer the fake controller completes, with what came back, and
every port operation.

The fuzzers keep what they find in `build/corpus/` and write the inputs that
crash in `build/`, as libFuzzer names them;
`build/asan-ubsan-clang/replay/<fuzzer> <file>` replays one without libFuzzer.
A replay fails at an input that runs for over 300 s of CPU time, taken for a
hang, and names it.

## What runs

- The glue (`host/glue.c`) tracks every allocation and DMA mapping, checks the
  size and kind of each as it is given back, fills new memory with a pattern
  rather than zeroes, and
  checks that the lock is never taken twice. Its clock is fake: it moves on by
  a microsecond each time the library reads it, and the fake controller moves
  it on to whatever is due next when nothing else happens. A test can have the
  `n`th allocation fail.
- The fake controller (`host/fake_hc.c`) gives each transfer to the model
  behind its port, through the models of any hubs on the way, serves
  interrupt endpoints once an interval, and resets, suspends, and powers its
  root ports as the core asks. It can fail as a controller does on a host
  system error.
- The glue hands a controller's register and PCI configuration accesses to
  the `struct glue_device` that its `ctx` points to. The emulators reach the
  driver's memory only through the DMA memory and mappings not yet given back,
  as through an IOMMU, and where one reaches past them, the test stops, unless
  it led the controller astray on purpose. In its IOMMU modes, which the
  `unit/hcd_*.c` tests and the `fuzz_hcd_*` fuzzers turn on, the glue gives
  bus addresses of its own that have nothing to do with the host's, below
  4 GiB, above it, or each in turn, so that a driver that takes one for the
  other fails; otherwise bus addresses are host addresses, and DMA memory that
  must lie below 4 GiB comes from mappings there.
- The models (`host/model*.c`) answer the standard requests from their
  descriptors and leave the rest to each model, such as a hub, a HID device,
  a loopback device for the core's own interface, or the stream that the
  fuzzers fill.
- Each test case starts from a clean glue and fails where it leaves an
  allocation behind. `unit/oom.c` runs each model through the story that
  `fuzz_device` runs (see below) with each of its allocations failing in
  turn, and `unit/core.c` does the same with a hub and a device behind it.

## Fuzzing

`fuzz_hid_parse` hands its input to the HID report descriptor parser and to
the functions that read fields through the result. `fuzz_device` makes a
device of its input, plugs it into a root port with every class driver
registered, runs it for three seconds of fake time, and unplugs it: the input
starts with the device's speed, its device descriptor, and its configuration
descriptor, and the rest answers, one at a time, every request and transfer
that the standard handling leaves to the device. Each driver that attaches to
it is put through its asynchronous calls, and when the controller is removed,
everything must have been given back.

`fuzz_hid_parse` also reads fields past their elements and their reports'
ends, and parses its input again with one of the parse's allocations failing.

`fuzz_ops` puts a controller with a hub, HID devices, and loopback devices
through a sequence of operations that its input picks: plugging devices in
and out of the root ports and the hub, suspending, waking, resetting, and
reconfiguring them, over-currents on the hub's ports, allocations and the
controller failing, and system sleep. Everything is unplugged at the end, and
everything must again have been given back.

`fuzz_comm` makes a device as `fuzz_device` does, of what follows a script
that its input starts with, a byte giving the script's length. The script
calls the network and serial class drivers' functions on what attaches, with
arguments it picks, and the device's own, plugs and unplugs it, fails
allocations, and runs the controller, between runs and from inside the
callbacks, which may run the controller too, nested. Everything the APIs
promise a caller is checked: each `done` once, from within
`tendril_hc_poll()`, every call ended before its function's detach and
nothing called after it, the calls refused that must be, and what the
accessors give and the callbacks receive.

`fuzz_hid` makes a HID device of its input, as `host/hid_inputs.h` describes:
its interfaces, quirks, and report descriptor, the HID driver's callbacks and
flags, and a script of input reports, answers in place of the device's own,
calls of the driver's interface, from its callbacks too, and changes of the
device's power, configuration, and presence. The callbacks are checked against
what the interface promises, and everything must again have been given back.

`fuzz_msc` describes a mass storage device of the mass storage model from its
input: its transport, speed, interface, quirks (through a row of the quirk
table its IDs match), logical units, and faults. It then runs the operations
the input lists, the embedder's calls with the input's arguments among them,
some from within the driver's callbacks, while the rest of the input changes
the model's answers: stalled, failed, held, cut short, or replaced. Requests
must complete once each, in order, before their unit detaches, a read that
nothing disturbed must give the device's data, and everything must again have
been given back.

`fuzz_hcd_ohci` runs the OHCI driver over its emulated controller, which its
input builds as firmware left it, then leads astray: devices plugged in and out
with transfers of every kind in flight, faults on the bus, and the controller
breaking the specification in its registers and in what it writes back into
the descriptors. Every transfer must complete once and everything be given
back, and where the controller kept to the specification, the emulator must
have seen the driver do so too.

`fuzz_hcd_uhci` runs the UHCI driver over its emulator, with the hardware as
its input has it: the controller's PCI identity, legacy support, ports, and the
state firmware left it in, then operations that plug devices in and out, behind
a hub too, queue and cancel transfers of every type on them, and have the
controller misbehave: status raised of its own accord, TDs written back wrong,
passed over, or done without a transaction, frames skipped, ports that read
wrong, lost interrupts, sleep, power loss, and failures, among them a stop
without a word, its frame number standing still, awake or asleep. The rest of
the input is a device of the stream's. Every transfer must complete once, the
registers must be accessed as they ask, the data toggles must hold where the
hardware kept to its rules, and everything must have been given back.

`fuzz_hcd_ehci` runs the EHCI driver over its emulator, the input deciding what
the hardware gives: the PCI identity and the capability registers, the
firmware's hold on the controller, then a sequence of operations that plug test
devices and hubs in and out, submit and cancel transfers, change register reads
and what the controller writes back into its descriptors, raise, lose, or delay
interrupts, fail the glue and the controller, which may stop without a word,
awake or asleep, and move the clock. Every transfer must complete once, with no
more than it asked for, and the controller's removal must give everything back.

`fuzz_hcd_xhci` runs the xHCI driver over its emulator, which gives the driver
what the input chooses: the controller's PCI identity, capability registers,
and extended capabilities, then, as a sequence of operations, devices and hubs
(of one TT or one for each port, and slow to answer) plugged in and out with
transfers and streams in flight, more transfers at once than their rings hold
and larger ones than fit in them, operations repeated until the rings go
round, commands and transfers that end with any code, events of the
controller's own, port changes, registers that read as anything, output
contexts too, and controllers that halt, fail, go, or stop without a word,
completing no command, awake or asleep. Removing the controller at the end
must complete every transfer and operation and give everything back, and where
the controller kept to the specification throughout, the driver must have
broken none of the emulator's rules.

`fuzz_tree` (`host/tree.c`) runs one tape that holds both what the test does
and what every device answers, in the order taken: the controller's options,
its PCI IDs among them, then operations that plug devices into the root ports
and into the ports of devices plugged before, unplug them, and put them
through every call of the core with arguments the tape gives, and that fail
allocations, DMA mappings, the controller's operations, and the controller
itself, move the clock ahead, register drivers with devices present, keep
devices past their unplugging, or wait on a synchronous request. Every device
is a stream that answers every request, the standard ones included, from the
same tape, and a stream that the core takes for a hub answers which of its
ports pass transfers on to the devices plugged into them. What the calls
report, and what the accessors give back, is checked as it comes, and at the
end everything must have been given back and every call must have reported
once.

The seeds come from the models: `make seeds` runs each through the same three
seconds with its answers recorded in the stream's format, so that each seed
takes its device as far as the model does. A seed that a stream replays
differently from its model is reported as it is written. `fuzz_ops`,
`fuzz_hcd_ehci`, and `fuzz_hcd_xhci` start from a few sequences of operations,
`fuzz_comm` from the adapters of each kind and chip the models make, each under
a script for its class, `fuzz_hcd_ohci` from a few controllers and the events
to put them through, and `fuzz_tree` from trees of models run through scripts,
every answer recorded.

## Writing tests

A unit test is a `.c` file in `tests/unit/` with a table of cases and a
`main()` that hands it to `check_main()`; the makefile finds it by itself.
`CHECK(condition)` records a failure and goes on. A case adds the fake
controller, plugs models into its ports, and runs it with `fake_hc_run()`,
`fake_hc_run_until()`, or `fake_hc_settle()`, which moves the fake clock as
far as it needs to and no further. A fuzzer is a `fuzz_*.c` file in
`tests/fuzz/` that defines `LLVMFuzzerTestOneInput()`.
