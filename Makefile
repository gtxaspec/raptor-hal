# Raptor HAL - Hardware Abstraction Layer for Ingenic, Novatek and SigmaStar SoCs
#
# Usage:
#   make PLATFORM=T31 CROSS_COMPILE=mipsel-linux-
#   make PLATFORM=T40 CROSS_COMPILE=mipsel-linux- INGENIC_HEADERS=/path/to/headers
#   make PLATFORM=NA51055 CROSS_COMPILE=arm-linux- HDAL_INCLUDE=/path/to/hdal/include
#   make PLATFORM=INFINITY6C CROSS_COMPILE=arm-linux-
#   make PLATFORM=T31 clean
#
# Required variables:
#   PLATFORM        - Target SoC: T10, T20, T21, T23, T30, T31, T32, T40, T41, NA51055,
#                     INFINITY6C
#   CROSS_COMPILE   - Cross-compiler prefix (e.g. mipsel-linux-)
#
# Optional variables:
#   INGENIC_HEADERS - Path to ingenic-headers repo (default: ../ingenic-headers)
#   HDAL_INCLUDE    - Path to the Novatek HDAL headers (NA51055 only)
#   SIGMASTAR_HEADERS - Path to sigmastar-mi-headers, the MI 3.0 ABI declarations
#                     (INFINITY6C only; default: sigmastar-mi-headers)
#   INGENIC_LIB     - Path to ingenic-lib repo (default: ../ingenic-lib)
#   V4L2_OPENIMP    - Set to 1 for the optional V4L2/OpenIMP AVC bridge
#   JZDL_INCLUDE    - Path to Ingenic jzdl headers: build hal_jzdl_* on libjzdl.m.so
#   OJZDL           - Set to 1 to build hal_jzdl_* on ojzdl, the open runtime in
#                     src/ojzdl (no libjzdl, no libstdc++); exclusive with JZDL_INCLUDE
#   URANUS_INCLUDE  - Path to Magik Uranus nna2 headers (T41): build hal_jzdl_* on the
#                     NNA through Ingenic's Uranus runtime; exclusive with JZDL_INCLUDE
#   ONNA            - Set to 1 (T41) to build hal_jzdl_* on onna, the open NNA runtime in
#                     src/onna (no venus/Magik libraries, no nmem); exclusive with the three above
#   DEBUG           - Set to 1 for debug build
#   V               - Set to 1 for verbose output

ifeq ($(filter clean,$(MAKECMDGOALS)),)
ifndef PLATFORM
$(error PLATFORM not set. Use: make PLATFORM=T31)
endif

# Validate platform
VALID_PLATFORMS := T10 T20 T21 T23 T30 T31 T32 T33 T40 T41 NA51055 INFINITY6C
ifeq ($(filter $(PLATFORM),$(VALID_PLATFORMS)),)
$(error Invalid PLATFORM=$(PLATFORM). Valid: $(VALID_PLATFORMS))
endif
endif # clean guard

# SDK version mapping
HEADER_VER_T10 := 3.12.0
HEADER_VER_T20 := 3.12.0
HEADER_VER_T21 := 1.0.33
HEADER_VER_T23 := 1.3.0
HEADER_VER_T30 := 1.0.5
HEADER_VER_T31 := 1.1.6
HEADER_VER_T32 := 2.2.0
HEADER_VER_T33 := 2.0.2.1
HEADER_VER_T40 := 1.3.1
HEADER_VER_T41 := 1.2.5

# Language preference (en if available, zh otherwise)
HEADER_LANG_T10 := zh
HEADER_LANG_T20 := zh
HEADER_LANG_T21 := zh
HEADER_LANG_T23 := en
HEADER_LANG_T30 := zh
HEADER_LANG_T31 := en
HEADER_LANG_T32 := en
HEADER_LANG_T33 := en
HEADER_LANG_T40 := en
HEADER_LANG_T41 := en

HEADER_VER  := $(HEADER_VER_$(PLATFORM))
HEADER_LANG := $(HEADER_LANG_$(PLATFORM))

# Paths
INGENIC_HEADERS ?= ingenic-headers
INGENIC_LIB     ?= ../ingenic-lib
SDK_INCLUDE     := $(INGENIC_HEADERS)/$(PLATFORM)/$(HEADER_VER)/$(HEADER_LANG)

# Toolchain
CC      := $(CROSS_COMPILE)gcc
CXX     := $(CROSS_COMPILE)g++
AR      := $(CROSS_COMPILE)gcc-ar
RANLIB  := $(CROSS_COMPILE)gcc-ranlib

# JZDL inference (optional — set JZDL_INCLUDE to enable)
JZDL_INCLUDE ?=

# Flags
CFLAGS  := -Wall -Wextra -Werror
CFLAGS  += -std=c11
CFLAGS  += -ffunction-sections -fdata-sections -flto
CFLAGS  += -fno-asynchronous-unwind-tables -fmerge-all-constants -fno-ident
CFLAGS  += -DPLATFORM_$(PLATFORM)
ifeq ($(PLATFORM),NA51055)
NOVATEK := 1
HDAL_INCLUDE ?= hdal-include
# Vendor headers are not -Wextra clean.
CFLAGS  += -isystem $(HDAL_INCLUDE) -D__LINUX
else ifeq ($(PLATFORM),INFINITY6C)
SIGMASTAR := 1
SIGMASTAR_HEADERS ?= sigmastar-mi-headers
# The MI ABI comes from SIGMASTAR_HEADERS; the libraries are reached through
# dlopen at run time, so nothing from the vendor is needed to build.
CFLAGS  += -I$(SIGMASTAR_HEADERS)/infinity6c -Isrc/infinity6c
else
CFLAGS  += -I$(SDK_INCLUDE)
CFLAGS  += -I$(SDK_INCLUDE)/imp
endif
CFLAGS  += -Iinclude
CFLAGS  += -Isrc

ifeq ($(DEBUG),1)
CFLAGS  += -O0 -g -DHAL_DEBUG
else
CFLAGS  += -Os
endif

ifeq ($(PERSONDET),1)
CFLAGS  += -DPERSONDET
endif

# Extra compiler flags from the command line, e.g. EXTRA_CFLAGS=-DHAL_YOLO_MAX_CAND=8192
EXTRA_CFLAGS ?=
CFLAGS  += $(EXTRA_CFLAGS)

# Verbose
ifeq ($(V),1)
Q :=
else
Q := @
endif

# Sources — shared across both archives
CORE_SRCS := src/hal_caps.c src/hal_log.c

VIDEO_SRCS := src/hal_encoder.c \
              src/hal_tune.c \
              src/hal_framesource.c \
              src/hal_isp.c \
              src/hal_direct.c \
              src/hal_mode.c \
              src/hal_gain.c \
              src/hal_rc.c \
              src/hal_osd.c \
              src/hal_gpio.c \
              src/hal_ivs.c \
              src/hal_memory.c

ifeq ($(V4L2_OPENIMP),1)
VIDEO_SRCS += src/hal_v4l2.c
CFLAGS += -DV4L2_OPENIMP
endif

AUDIO_SRCS := src/hal_audio.c \
              src/hal_dmic.c

# ojzdl's C: no fused multiply-add (the head floats must round as libjzdl's);
# -O2: the runtime's loops lose ~12 % at -Os on the T31 (measured)
OJZDL_BASE_FLAGS := -D_POSIX_C_SOURCE=200809L -ffp-contract=off -O2

# Open JZDL inference: same hal_jzdl_* API, results bit-identical to libjzdl.
# T31 only: its MXU2 kernels are what make it usable (persondet ~85 ms on the T31, like
# libjzdl). The plain C path is ~30x slower, so other SoCs are refused.
OJZDL ?=
ifeq ($(OJZDL),1)
ifneq ($(JZDL_INCLUDE),)
$(error OJZDL=1 and JZDL_INCLUDE are mutually exclusive)
endif
ifneq ($(PLATFORM),T31)
$(error OJZDL=1 is for the T31 (MXU2 kernels); on $(PLATFORM) the C path would be ~30x slower than libjzdl)
endif
# hal_jzdl_* is a shim over the NN API (hal_ivs_nn.c); the video archive
# keeps everything it needs, so rvd links as before
OJZDL_SRCS := src/hal_ivs_nn.c src/hal_nn_ojzdl.c src/ojzdl/ojzdl.c src/ojzdl/ojzdl_mxu2.c src/ojzdl/ojzdl_resize.c
VIDEO_SRCS += $(OJZDL_SRCS) src/hal_nn.c src/hal_ivs_yolo.c
OJZDL_FLAGS := $(OJZDL_BASE_FLAGS) -DOJZDL_MXU2
$(OJZDL_SRCS:.c=.o): CFLAGS += $(OJZDL_FLAGS)
src/hal_nn.o: CFLAGS += -DHAL_NN_OJZDL
endif

# onna: hal_jzdl_* on the T41 NNA through the open onna runtime (src/onna): venus
# .bin models of the QSUM kind, no venus/Magik libraries, no nmem. Uses ojzdl's
# resize, so the input matches the T31 path.
ONNA ?=
ifeq ($(ONNA),1)
ifneq ($(PLATFORM),T41)
$(error ONNA=1 is for the T41's NNA)
endif
ifneq ($(JZDL_INCLUDE)$(OJZDL)$(URANUS_INCLUDE),)
$(error ONNA=1, OJZDL=1, URANUS_INCLUDE and JZDL_INCLUDE are mutually exclusive)
endif
# hal_jzdl_* is the same shim over the NN API (hal_ivs_nn.c), here on the onna backend
ONNA_SRCS := src/hal_ivs_nn.c src/hal_nn_onna.c src/onna/onnaq.c src/onna/nnaeng.c \
             src/onna/nnacpu.c src/onna/be_mxu3.c src/ojzdl/ojzdl_resize.c
VIDEO_SRCS += $(ONNA_SRCS) src/hal_nn.c src/hal_ivs_yolo.c
# -Isrc: src/onna/be_mxu3.c pins isp_fw_process through src/hal_ivs_nna_pin.h (shared with #21)
ONNA_FLAGS := -D_POSIX_C_SOURCE=200809L -ffp-contract=off -O2 -DONNA_MXU3 -DOJZDL_MXU3 -Isrc
$(ONNA_SRCS:.c=.o): CFLAGS += $(ONNA_FLAGS)
src/hal_nn.o: CFLAGS += -DHAL_NN_ONNA
endif

CXX_SRCS :=
ifneq ($(JZDL_INCLUDE),)
CXX_SRCS += src/hal_ivs_jzdl.cpp
VIDEO_SRCS += src/hal_ivs_yolo.c
CXXFLAGS := $(filter-out -std=c11,$(CFLAGS)) -std=c++11 -Wno-missing-field-initializers -DJZ_MXU=0 -I$(JZDL_INCLUDE) -fno-exceptions -fno-rtti
endif

# Uranus: hal_jzdl_* on the T41 NNA through Ingenic's Uranus runtime (Magik 3.x);
# linking the runtime is the application's
URANUS_INCLUDE ?=
ifneq ($(URANUS_INCLUDE),)
ifneq ($(PLATFORM),T41)
$(error URANUS_INCLUDE is for the T41's NNA, not PLATFORM=$(PLATFORM))
endif
ifneq ($(JZDL_INCLUDE),)
$(error URANUS_INCLUDE and JZDL_INCLUDE are mutually exclusive)
endif
CXX_SRCS += src/hal_ivs_uranus.cpp
VIDEO_SRCS += src/hal_ivs_yolo.c
CXXFLAGS := $(filter-out -std=c11,$(CFLAGS)) -std=c++14 -Wno-missing-field-initializers -isystem $(URANUS_INCLUDE) -fno-exceptions -fno-rtti
endif

# NN: libraptor_hal_nn.a, the tensor API (include/raptor_hal_nn.h) with its
# pre- and post-processing. No vendor SDK: any process links it. Backends:
# ojzdl (OJZDL=1, T31), onna (ONNA=1, T41). hal_log.c is the log hook, also in the other archives: an
# archive member is pulled only for an undefined symbol, so a process that
# links several archives gets one copy.
NN_SRCS := src/hal_nn.c src/hal_ivs_yolo.c src/ojzdl/ojzdl_resize.c src/hal_log.c
ifeq ($(OJZDL),1)
NN_SRCS += src/hal_nn_ojzdl.c src/ojzdl/ojzdl.c src/ojzdl/ojzdl_mxu2.c
else ifeq ($(ONNA),1)
NN_SRCS += src/hal_nn_onna.c src/onna/onnaq.c src/onna/nnaeng.c src/onna/nnacpu.c src/onna/be_mxu3.c
else
src/ojzdl/ojzdl_resize.o: CFLAGS += $(OJZDL_BASE_FLAGS)
endif

# Novatek: one self-contained backend in both archives, no IMP sources.
ifeq ($(NOVATEK),1)
CORE_SRCS  := src/hal_novatek.c
VIDEO_SRCS :=
AUDIO_SRCS :=
CXX_SRCS   :=
NN_SRCS    :=
endif

# SigmaStar Infinity6C (MI 3.0): the backend in src/infinity6c, no IMP sources.
# hal_gpio.c is plain sysfs and shared.
ifeq ($(SIGMASTAR),1)
CORE_SRCS  := src/infinity6c/hal_caps.c src/infinity6c/i6c_mi.c
VIDEO_SRCS := src/infinity6c/hal_framesource.c \
              src/infinity6c/hal_encoder.c \
              src/infinity6c/hal_isp.c \
              src/infinity6c/hal_osd.c \
              src/hal_gpio.c
AUDIO_SRCS := src/infinity6c/hal_audio.c
CXX_SRCS   :=
NN_SRCS    :=
endif

CORE_OBJS  := $(CORE_SRCS:.c=.o)
VIDEO_OBJS := $(VIDEO_SRCS:.c=.o) $(CXX_SRCS:.cpp=.o)
AUDIO_OBJS := $(AUDIO_SRCS:.c=.o)
NN_OBJS    := $(sort $(NN_SRCS:.c=.o))

ifeq ($(NOVATEK),1)
COMMON_VIDEO_OBJ :=
COMMON_AUDIO_OBJ :=
else ifeq ($(SIGMASTAR),1)
COMMON_VIDEO_OBJ := src/infinity6c/hal_common_video.o
COMMON_AUDIO_OBJ := src/infinity6c/hal_common_audio.o
else
COMMON_VIDEO_OBJ := src/hal_common_video.o
COMMON_AUDIO_OBJ := src/hal_common_audio.o
endif

ALL_OBJS := $(COMMON_VIDEO_OBJ) $(COMMON_AUDIO_OBJ) \
            $(CORE_OBJS) $(VIDEO_OBJS) $(AUDIO_OBJS) $(NN_OBJS)
DEPS := $(ALL_OBJS:.o=.d)

# Output — one archive per module set
LIB_VIDEO := libraptor_hal_video.a
LIB_AUDIO := libraptor_hal_audio.a
LIB_NN    := $(if $(NN_OBJS),libraptor_hal_nn.a)

.PHONY: all clean info

all: $(LIB_VIDEO) $(LIB_AUDIO) $(LIB_NN)

# Compile hal_common.c twice with different module defines
src/hal_common_video.o: src/hal_common.c
	@echo "  CC      $< (video)"
	$(Q)$(CC) $(CFLAGS) -DHAL_MODULE_VIDEO -MMD -MP -c $< -o $@

src/hal_common_audio.o: src/hal_common.c
	@echo "  CC      $< (audio)"
	$(Q)$(CC) $(CFLAGS) -DHAL_MODULE_AUDIO -MMD -MP -c $< -o $@

src/infinity6c/hal_common_video.o: src/infinity6c/hal_common.c
	@echo "  CC      $< (video)"
	$(Q)$(CC) $(CFLAGS) -DHAL_MODULE_VIDEO -MMD -MP -c $< -o $@

src/infinity6c/hal_common_audio.o: src/infinity6c/hal_common.c
	@echo "  CC      $< (audio)"
	$(Q)$(CC) $(CFLAGS) -DHAL_MODULE_AUDIO -MMD -MP -c $< -o $@

# The MI ABI's size and offset assertions, compiled with this build's own
# compiler, so a SIGMASTAR_HEADERS whose layout no longer matches fails here.
ifeq ($(SIGMASTAR),1)
MI3_ABI_STAMP := src/infinity6c/.mi3-abi-checked
$(MI3_ABI_STAMP): $(wildcard $(SIGMASTAR_HEADERS)/infinity6c/*.h $(SIGMASTAR_HEADERS)/tests/abi.c)
	@echo "  ABI     $(SIGMASTAR_HEADERS)"
	$(Q)$(MAKE) -s -C $(SIGMASTAR_HEADERS) abi-check CC="$(CC)"
	$(Q)touch $@
$(COMMON_VIDEO_OBJ) $(COMMON_AUDIO_OBJ) $(CORE_OBJS) $(VIDEO_OBJS) $(AUDIO_OBJS): | $(MI3_ABI_STAMP)
endif

$(LIB_VIDEO): $(COMMON_VIDEO_OBJ) $(CORE_OBJS) $(VIDEO_OBJS)
	@echo "  AR      $@"
	$(Q)rm -f $@
	$(Q)$(AR) rcs $@ $^
	$(Q)$(RANLIB) $@

$(LIB_AUDIO): $(COMMON_AUDIO_OBJ) $(CORE_OBJS) $(AUDIO_OBJS)
	@echo "  AR      $@"
	$(Q)rm -f $@
	$(Q)$(AR) rcs $@ $^
	$(Q)$(RANLIB) $@

libraptor_hal_nn.a: $(NN_OBJS)
	@echo "  AR      $@"
	$(Q)rm -f $@
	$(Q)$(AR) rcs $@ $^
	$(Q)$(RANLIB) $@

%.o: %.c
	@echo "  CC      $<"
	$(Q)$(CC) $(CFLAGS) -MMD -MP -c $< -o $@

%.o: %.cpp
	@echo "  CXX     $<"
	$(Q)$(CXX) $(CXXFLAGS) -MMD -MP -c $< -o $@

clean:
	@echo "  CLEAN"
	$(Q)rm -f $(ALL_OBJS) $(DEPS) src/hal_v4l2.o src/hal_v4l2.d src/hal_novatek.o src/hal_novatek.d \
		$(LIB_VIDEO) $(LIB_AUDIO) libraptor_hal_nn.a
	$(Q)rm -f src/infinity6c/*.o src/infinity6c/*.d src/infinity6c/.mi3-abi-checked

info:
	@echo "Platform:        $(PLATFORM)"
	@echo "SDK version:     $(HEADER_VER)"
	@echo "SDK language:    $(HEADER_LANG)"
	@echo "SDK include:     $(SDK_INCLUDE)"
	@echo "Cross-compile:   $(CROSS_COMPILE)"
	@echo "CFLAGS:          $(CFLAGS)"

-include $(DEPS)
