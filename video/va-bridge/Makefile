SHELL := /bin/sh
export TMPDIR := $(CURDIR)/.tmp
export CLANG_MODULE_CACHE_PATH := $(TMPDIR)/clang-module-cache
CC := xcrun clang
# kernel ABI headers (vcn_service_abi.h): ref/kernel in the review tree, else the kernel source in this repo (AV1: 0.1.91+)
KAMD ?= $(CURDIR)/../../kernel/navi48-bringup/src/amd
ARCH ?= x86_64
BASE := -arch $(ARCH) -std=c11 -Wall -Wextra -Werror -Wno-misleading-indentation -Iinclude -Iref/kernel -I$(KAMD)
CFLAGS := $(BASE) -O2 -g -fvisibility=hidden
SAN := -O1 -g -fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer
CORE := h264_stream vp9_stream hevc_stream av1_stream av1_grain validate nv12 bridge
CORE_OBJS := $(addprefix build/,$(addsuffix .o,$(CORE)))
TEST_OBJS := $(addprefix build/test_,$(addsuffix .o,$(CORE)))
BUNDLE := build/Navi48VADriver.bundle
ORACLE := ref/vcn48-client-935

.PHONY: all test bundle review evidence clean
all: bundle build/libn48bridge.a

build .tmp:
	mkdir -p $@

build/%.o: src/%.c $(wildcard include/*.h) | build .tmp
	$(CC) $(CFLAGS) -c $< -o $@

build/test_%.o: src/%.c $(wildcard include/*.h) tests/fail_alloc.h | build .tmp
	$(CC) $(BASE) $(SAN) -DN48_TEST_ALLOCATOR -include tests/fail_alloc.h -c $< -o $@

build/oracle.o: $(ORACLE)/h264.c $(ORACLE)/h264.h | build .tmp
	$(CC) $(BASE) $(SAN) -c $< -o $@

build/fixture_meta.h: tests/fixture_meta.py ref/fixture/smoke.json $(wildcard ref/fixture/streams/*.json) | build
	python3 -B tests/fixture_meta.py $@

build/test-host: tests/test_host.c tests/fake_io.c tests/fail_alloc.c tests/fake_io.h tests/check.h reviewer/ledger.c reviewer/ledger.h build/fixture_meta.h $(TEST_OBJS) build/oracle.o src/avd_gate.c src/record.c src/creation_probe.c include/record.h include/creation_probe.h
	$(CC) $(BASE) $(SAN) -DN48_RECORD_TEST_PATHS -Itests -Ibuild -Ireviewer -I$(ORACLE) tests/test_host.c tests/fake_io.c tests/fail_alloc.c reviewer/ledger.c src/avd_gate.c src/record.c src/creation_probe.c $(TEST_OBJS) build/oracle.o -o $@

build/test-record: tests/test_record.c tests/check.h src/avd_gate.c src/record.c src/creation_probe.c include/record.h include/avd_recovered.h include/creation_probe.h | build .tmp
	$(CC) $(BASE) $(SAN) -DN48_RECORD_TEST_PATHS -Itests tests/test_record.c src/avd_gate.c src/record.c src/creation_probe.c -o $@

build/test-creation: tests/test_creation.c tests/check.h src/avd_gate.c src/record.c src/creation_probe.c include/record.h include/avd_recovered.h include/creation_probe.h | build .tmp
	$(CC) $(BASE) $(SAN) -DN48_RECORD_TEST_PATHS -Itests tests/test_creation.c src/avd_gate.c src/record.c src/creation_probe.c -o $@

build/libn48bridge.a: $(CORE_OBJS) build/native_iokit.o build/surface_iokit.o
	xcrun ar rcs $@ $^

bundle: $(BUNDLE)/Contents/MacOS/Navi48VADriver

$(BUNDLE)/Contents/MacOS/Navi48VADriver: build/avd_gate.o build/record.o build/creation_probe.o src/Info.plist | build .tmp
	mkdir -p $(BUNDLE)/Contents/MacOS
	cp src/Info.plist $(BUNDLE)/Contents/Info.plist
	$(CC) -arch x86_64 -bundle build/avd_gate.o build/record.o build/creation_probe.o -o $@
	codesign --force --sign - $(BUNDLE)
	codesign --verify --strict $(BUNDLE)

# Host tests that need nothing outside this repo. The full AV1 / VP9 suites compare against Mesa's own
# code and locally encoded streams: `make av1` / `make vp9` (they need MESA=<mesa>/src and an ffmpeg).
# (The older test-host / test-record / test-creation targets below need the review tree's tests/ and ref/.)
test: build/vp9_header_test build/hevc8k_bridge_test build/vcn_contract_bridge_test build/vcn_contract_bridge_test_tsan
	ASAN_OPTIONS=detect_leaks=0:abort_on_error=1 UBSAN_OPTIONS=halt_on_error=1 ./build/vp9_header_test
	ASAN_OPTIONS=detect_leaks=0:abort_on_error=1 UBSAN_OPTIONS=halt_on_error=1 ./build/hevc8k_bridge_test
	ASAN_OPTIONS=detect_leaks=0:abort_on_error=1 UBSAN_OPTIONS=halt_on_error=1 ./build/vcn_contract_bridge_test
	TSAN_OPTIONS=halt_on_error=1 ./build/vcn_contract_bridge_test_tsan

build/vcn_contract_bridge_test: tests/vcn_contract_bridge_test.c src/bridge.c src/validate.c src/nv12.c src/h264_stream.c src/vp9_stream.c src/hevc_stream.c src/av1_stream.c src/av1_grain.c src/n48enc_bits.c $(wildcard include/*.h) | build .tmp
	$(CC) $(BASE) $(SAN) tests/vcn_contract_bridge_test.c src/bridge.c src/validate.c src/nv12.c src/h264_stream.c src/vp9_stream.c src/hevc_stream.c src/av1_stream.c src/av1_grain.c src/n48enc_bits.c -o $@

build/vcn_contract_bridge_test_tsan: tests/vcn_contract_bridge_test.c src/bridge.c src/validate.c src/nv12.c src/h264_stream.c src/vp9_stream.c src/hevc_stream.c src/av1_stream.c src/av1_grain.c src/n48enc_bits.c $(wildcard include/*.h) | build .tmp
	$(CC) $(BASE) -O1 -g -fsanitize=thread -fno-omit-frame-pointer tests/vcn_contract_bridge_test.c src/bridge.c src/validate.c src/nv12.c src/h264_stream.c src/vp9_stream.c src/hevc_stream.c src/av1_stream.c src/av1_grain.c src/n48enc_bits.c -o $@

build/hevc8k_bridge_test: tests/hevc8k_bridge_test.c src/validate.c src/nv12.c include/bridge.h | build .tmp
	$(CC) $(BASE) $(SAN) tests/hevc8k_bridge_test.c src/validate.c src/nv12.c -o $@

build/vp9_header_test: tests/vp9_header_test.c src/vp9_stream.c include/vp9_stream.h | build .tmp
	$(CC) $(BASE) $(SAN) tests/vp9_header_test.c src/vp9_stream.c -o $@

evidence:
	python3 -B tools/extract_evidence.py
	python3 -B tools/extract_vt61_evidence.py
	python3 -B tools/extract_vt63_evidence.py

build/review_h264.o: $(ORACLE)/h264.c $(ORACLE)/h264.h | build .tmp
	$(CC) $(CFLAGS) -c $< -o $@

build/ledger.o: reviewer/ledger.c reviewer/ledger.h | build .tmp
	$(CC) $(CFLAGS) -Ireviewer -c $< -o $@

build/vt58: reviewer/vt58.m reviewer/ledger.h build/ledger.o build/review_h264.o | build .tmp
	$(CC) $(CFLAGS) -fobjc-arc -I$(ORACLE) -Ireviewer reviewer/vt58.m build/ledger.o build/review_h264.o -framework Foundation -framework CoreMedia -framework CoreVideo -framework VideoToolbox -o $@

review: build/vt58

# No install, registry, allow-list, or hardware execution target.
clean:
	rm -rf build

# ---- reviewer-written driver (16 Nov): build/n48/Navi48VADriver.bundle
N48B := build/n48/Navi48VADriver.bundle
N48SRC := src/h264_stream.c src/vp9_stream.c src/hevc_stream.c src/av1_stream.c src/av1_grain.c src/validate.c src/nv12.c src/bridge.c src/native_iokit.c src/surface_iokit.c src/n48enc_bits.c src/n48enc_kernel.c src/n48keep.c
n48: $(N48B)/Contents/MacOS/Navi48VADriver build/n48-fake
$(N48B)/Contents/MacOS/Navi48VADriver: src/n48gate.c src/n48avd.c src/record.c $(N48SRC) $(wildcard include/*.h) src/Info.plist | build .tmp
	mkdir -p $(N48B)/Contents/MacOS
	cp src/Info.plist $(N48B)/Contents/Info.plist
	$(CC) $(CFLAGS) -bundle src/n48gate.c src/n48avd.c src/record.c $(N48SRC) -framework IOSurface -framework CoreFoundation -framework IOKit -lobjc -o $@
	rm -rf $@.dSYM
	codesign --force --sign - $(N48B)
	codesign --verify --strict $(N48B)
build/n48-fake: tests/n48_fake.c src/n48gate.c src/n48avd.c src/record.c $(N48SRC) $(wildcard include/*.h) | build .tmp
	$(CC) $(BASE) $(SAN) -fno-sanitize=function -DN48_RECORD_TEST_PATHS -Itests tests/n48_fake.c src/n48gate.c src/n48avd.c src/record.c $(N48SRC) -framework IOSurface -framework CoreFoundation -framework IOKit -lobjc -o $@

# ---- installed build: hardware decode by default (off switch /private/tmp/n48va-off), quiet
N48R := build/rel/Navi48VADriver.bundle
n48rel: $(N48R)/Contents/MacOS/Navi48VADriver
$(N48R)/Contents/MacOS/Navi48VADriver: src/n48gate.c src/n48avd.c src/record.c $(N48SRC) $(wildcard include/*.h) src/Info.plist | build .tmp
	mkdir -p $(N48R)/Contents/MacOS
	sed -e 's|<string>0.0.1</string>|<string>0.5.15</string>|' -e 's|<key>CFBundleVersion</key><string>1</string>|<key>CFBundleVersion</key><string>515</string>|' src/Info.plist > $(N48R)/Contents/Info.plist
	$(CC) $(CFLAGS) -DN48_DEFAULT_ON -bundle src/n48gate.c src/n48avd.c src/record.c $(N48SRC) -framework IOSurface -framework CoreFoundation -framework IOKit -lobjc -o $@
	rm -rf $@.dSYM
	codesign --force --sign - $(N48R)
	codesign --verify --strict $(N48R)

# ---- AV1 (kernel 0.1.91+): host tests + the VideoToolbox plug-in (../vtav1); no install target
.PHONY: av1 vp9
av1:
	sh ../run-av1-tests.sh
vp9:
	sh ../run-vp9-tests.sh
