CC ?= gcc
SAN ?= address,undefined,float-cast-overflow
# hal_ivs_yolo.c includes hal_internal.h, which wants one PLATFORM_* and the
# SDK headers (the ingenic-headers submodule); the decode is the same on all
INGENIC_HEADERS ?= ../ingenic-headers
SDK_INCLUDE = $(INGENIC_HEADERS)/T31/1.1.6/en
CFLAGS = -Wall -Wextra -std=c11 -D_GNU_SOURCE -g -fsanitize=$(SAN) -I../include -I../src -I.
CFLAGS += -fno-sanitize-recover=all
CFLAGS += -DPLATFORM_T31 -I$(SDK_INCLUDE) -I$(SDK_INCLUDE)/imp
LDFLAGS = -fsanitize=$(SAN) -lm

TEST_SRCS = main.c log_capture.c test_tune.c test_yolo.c test_direct.c test_mode.c test_gain.c test_rc.c test_ojzdl.c
LIB_SRCS = ../src/hal_tune.c ../src/hal_ivs_yolo.c ../src/hal_direct.c ../src/hal_mode.c ../src/hal_gain.c ../src/hal_rc.c
# ojzdl (OJZDL=1), plain C path; no fused multiply-add, or the head floats round differently
OJZDL_SRCS = ../src/ojzdl/ojzdl.c ../src/ojzdl/ojzdl_mxu2.c ../src/ojzdl/ojzdl_resize.c
# the NN API with its ojzdl backend (log_capture.c is the log hook, not hal_log.c)
NN_SRCS = ../src/hal_nn.c ../src/hal_nn_ojzdl.c
CFLAGS += -ffp-contract=off -DHAL_NN_OJZDL

tests: $(TEST_SRCS) $(LIB_SRCS) $(OJZDL_SRCS) $(NN_SRCS) ../include/raptor_hal_nn.h ../src/hal_nn_internal.h ../src/hal_tune.h ../src/hal_ivs_yolo.h ../src/hal_direct.h ../src/hal_mode.h ../src/hal_gain.h ../src/hal_rc.h ../src/hal_log.h ../src/ojzdl/ojzdl.h log_capture.h yolo_vectors.h greatest.h
	$(CC) $(CFLAGS) -o $@ $(TEST_SRCS) $(LIB_SRCS) $(OJZDL_SRCS) $(NN_SRCS) $(LDFLAGS)

# hal_rc.c differs per SDK family: also build its tests against the hybrid
# (T32), old with H.265 (T23) and old H.264-only (T20) headers
RC_FAMILIES = T32:2.2.0/en T23:1.3.0/en T20:3.12.0/zh
RC_BINS = $(foreach f,$(RC_FAMILIES),tests_rc_$(firstword $(subst :, ,$(f))))
RC_BASE = -Wall -Wextra -std=c11 -D_GNU_SOURCE -g -fsanitize=$(SAN) -I../include -I../src -I.

tests_rc_%: test_rc.c rc_main.c ../src/hal_rc.c ../src/hal_rc.h ../src/hal_log.h greatest.h
	$(CC) $(RC_BASE) -DPLATFORM_$* \
		-I$(INGENIC_HEADERS)/$*/$(word 2,$(subst :, ,$(filter $*:%,$(RC_FAMILIES)))) \
		-I$(INGENIC_HEADERS)/$*/$(word 2,$(subst :, ,$(filter $*:%,$(RC_FAMILIES))))/imp \
		-o $@ test_rc.c rc_main.c ../src/hal_rc.c $(LDFLAGS)

# The Uranus backend's core-0 pin (C++, no SDK)
CXX ?= g++
test_nna_pin: test_nna_pin.cpp ../src/hal_ivs_nna_pin.h
	$(CXX) -std=c++11 -Wall -Wextra -Werror -g -fsanitize=$(SAN) -I../src $< -o $@

# The Ingenic ISP setters and knob caps, on the host: the real src/hal_isp.c and
# hal_caps.c for every Ingenic platform, with the IMP entry points stubbed
# (imp_stubs.c aborts if one is reached). The caps follow each platform's
# setters, which differ by platform, so each one is built.
ISP_FAMILIES = T10:3.12.0/zh T20:3.12.0/zh T21:1.0.33/zh T23:1.3.0/en T30:1.0.5/zh \
	T31:1.1.6/en T32:2.2.0/en T33:2.0.2.1/en T40:1.3.1/en T41:1.2.5/en
ISP_BINS = $(foreach f,$(ISP_FAMILIES),test_isp_imp_$(firstword $(subst :, ,$(f))))
isp_headers = $(INGENIC_HEADERS)/$(1)/$(word 2,$(subst :, ,$(filter $(1):%,$(ISP_FAMILIES))))

test_isp_imp_%: test_isp_imp.c imp_stubs.c ../src/hal_isp.c ../src/hal_caps.c ../src/hal_mode.c ../src/hal_gain.c ../src/hal_direct.c ../src/hal_internal.h ../include/raptor_hal.h
	$(CC) -Wall -Wextra -std=c11 -D_GNU_SOURCE -g -fsanitize=$(SAN) -DPLATFORM_$*=1 \
		-DTEST_PLATFORM='"$*"' -DHAL_MODULE_VIDEO=1 -I../include -I../src \
		-I$(call isp_headers,$*) -I$(call isp_headers,$*)/imp \
		-o $@ test_isp_imp.c imp_stubs.c ../src/hal_caps.c ../src/hal_mode.c ../src/hal_gain.c \
		../src/hal_direct.c $(LDFLAGS)

# The live bitrate change, on the host: the real src/hal_encoder.c for every
# platform with IMP_Encoder_SetChnBitRate, whose unit differs by platform.
ENC_FAMILIES = $(filter T31:% T32:% T33:% T40:% T41:%,$(ISP_FAMILIES))
ENC_BINS = $(foreach f,$(ENC_FAMILIES),test_enc_imp_$(firstword $(subst :, ,$(f))))

test_enc_imp_%: test_enc_imp.c imp_stubs.c ../src/hal_encoder.c ../src/hal_rc.c ../src/hal_rc.h ../src/hal_internal.h ../include/raptor_hal.h greatest.h
	$(CC) -Wall -Wextra -std=c11 -D_GNU_SOURCE -g -fsanitize=$(SAN) -DPLATFORM_$*=1 \
		-DTEST_PLATFORM='"$*"' -I../include -I../src -I. \
		-I$(call isp_headers,$*) -I$(call isp_headers,$*)/imp \
		-o $@ test_enc_imp.c imp_stubs.c ../src/hal_rc.c $(LDFLAGS)

# The SigmaStar Infinity6C backend, on the host: the real src/infinity6c/*.c with
# MI stubbed through the backend's function pointers.
SIGMASTAR_HEADERS ?= ../sigmastar-mi-headers
I6C_TEST_CFLAGS = -Wall -Wextra -std=c11 -D_GNU_SOURCE -g -fsanitize=$(SAN) -fno-sanitize-recover=all \
	-DPLATFORM_INFINITY6C=1 -I../include -I../src \
	-I../src/infinity6c -I$(SIGMASTAR_HEADERS)/infinity6c
I6C_TESTS = test_isp_i6c test_enc_i6c test_fs_i6c test_osd_i6c
# The test_* suites build the backend, so they link its MI loader too.
$(I6C_TESTS): %: %.c $(wildcard ../src/infinity6c/*.c ../src/infinity6c/*.h ../include/*.h)
	$(CC) $(I6C_TEST_CFLAGS) -o $@ $< \
		$(if $(filter test_%,$@),../src/infinity6c/i6c_mi.c -ldl) $(LDFLAGS)

test: tests $(RC_BINS) test_nna_pin $(ISP_BINS) $(ENC_BINS) $(I6C_TESTS)
	./tests
	for t in $(RC_BINS); do ./$$t || exit 1; done
	./test_nna_pin
	for t in $(ISP_BINS); do ./$$t || exit 1; done
	for t in $(ENC_BINS); do ./$$t || exit 1; done
	for t in $(I6C_TESTS); do ./$$t || exit 1; done

# The Infinity6C tests alone: they need sigmastar-mi-headers, not ingenic-headers.
test-i6c: $(I6C_TESTS)
	for t in $(I6C_TESTS); do ./$$t || exit 1; done

clean:
	rm -f tests tests_rc_* test_nna_pin test_isp_imp_* test_enc_imp_T* $(I6C_TESTS)

.PHONY: test test-i6c clean
