# Makefile - walt_tuner (Android arm64, static)
#
#   make android   -> build/walt_tuner (aarch64 statis, default)
#   make host      -> build/walt_tuner_host (uji lokal di Linux)
#   make check     -> cek sintaks cepat (host cc)
#   make musl      -> build/walt_tuner_musl (opsional, musl cross)
#   make package   -> zip modul KernelSU Next
#   make clean
#
# Override: make android NDK_HOME=/path/ke/ndk  API=31  WERROR=1

OUT      ?= build
SRC      := walt_tuner.c
API      ?= 31
HOSTCC   ?= cc
MUSL_CC  ?= aarch64-linux-musl-gcc

CFLAGS   ?= -O2 -std=c11 -Wall -Wextra
CFLAGS   += -ffunction-sections -fdata-sections
LDFLAGS  += -static -Wl,--gc-sections

ifeq ($(WERROR),1)
CFLAGS   += -Werror
endif

# ---- deteksi NDK otomatis (env runner / lokal) ----
NDK_CANDIDATES := $(ANDROID_NDK_LATEST_HOME) $(ANDROID_NDK_HOME) $(ANDROID_NDK_ROOT) $(ANDROID_NDK)
NDK_HOME ?= $(firstword $(foreach d,$(NDK_CANDIDATES),$(if $(wildcard $(d)/toolchains/llvm/prebuilt),$(d),)))

UNAME_S := $(shell uname -s)
ifeq ($(UNAME_S),Darwin)
NDK_HOST ?= darwin-x86_64
else
NDK_HOST ?= linux-x86_64
endif

NDK_BIN    := $(NDK_HOME)/toolchains/llvm/prebuilt/$(NDK_HOST)/bin
CC_ANDROID := $(NDK_BIN)/aarch64-linux-android$(API)-clang
STRIP      := $(NDK_BIN)/llvm-strip

VERSION := $(shell sed -n 's/^version=//p' module/module.prop 2>/dev/null)
ifeq ($(strip $(VERSION)),)
VERSION := v1.0
endif
ZIP := $(OUT)/walt_tuner-$(VERSION)-android-arm64.zip

.PHONY: all android host check musl package clean
all: android

$(OUT):
	mkdir -p $(OUT)

android: $(OUT)/walt_tuner

$(OUT)/walt_tuner: $(SRC) | $(OUT)
	@test -x "$(CC_ANDROID)" || { echo "ERROR: NDK tidak ditemukan. Set NDK_HOME=/path/ke/android-ndk" >&2; exit 1; }
	$(CC_ANDROID) $(CFLAGS) $(LDFLAGS) -o $@ $<
	$(STRIP) --strip-all $@
	@echo "OK: $@"

host: | $(OUT)
	$(HOSTCC) $(CFLAGS) -o $(OUT)/walt_tuner_host $(SRC)

check:
	$(HOSTCC) -fsyntax-only $(CFLAGS) $(SRC)

musl: | $(OUT)
	$(MUSL_CC) $(CFLAGS) -static -Wl,--gc-sections -s -o $(OUT)/walt_tuner_musl $(SRC)

package: android
	@test -f module/module.prop || { echo "ERROR: module/module.prop tidak ada" >&2; exit 1; }
	rm -rf $(OUT)/module $(ZIP)
	mkdir -p $(OUT)/module
	cp -a module/. $(OUT)/module/
	cp $(OUT)/walt_tuner $(OUT)/module/walt_tuner
	chmod 0755 $(OUT)/module/walt_tuner
	@test ! -f $(OUT)/module/service.sh || chmod 0755 $(OUT)/module/service.sh
	cd $(OUT)/module && zip -qr ../$(notdir $(ZIP)) .
	@echo "OK: $(ZIP)"

clean:
	rm -rf $(OUT)
