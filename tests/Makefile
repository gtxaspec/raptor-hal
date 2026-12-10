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
OJZDL_SRCS = ../src/ojzdl/ojzdl.c ../src/ojzdl/ojzdl_mxu2.c
CFLAGS += -ffp-contract=off

tests: $(TEST_SRCS) $(LIB_SRCS) $(OJZDL_SRCS) ../src/hal_tune.h ../src/hal_ivs_yolo.h ../src/hal_direct.h ../src/hal_mode.h ../src/hal_gain.h ../src/hal_rc.h ../src/hal_log.h ../src/ojzdl/ojzdl.h log_capture.h yolo_vectors.h greatest.h
	$(CC) $(CFLAGS) -o $@ $(TEST_SRCS) $(LIB_SRCS) $(OJZDL_SRCS) $(LDFLAGS)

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

# The Ingenic ISP setters and knob caps, on the host: the real src/hal_isp.c for
# T31 with the IMP entry points stubbed (imp_stubs.c aborts if one is reached).
IMP_HEADERS = $(INGENIC_HEADERS)/T31/1.1.6/en
test_isp_imp: test_isp_imp.c imp_stubs.c ../src/hal_isp.c ../src/hal_mode.c ../src/hal_internal.h ../include/raptor_hal.h
	$(CC) -Wall -Wextra -std=c11 -D_GNU_SOURCE -g -fsanitize=$(SAN) -DPLATFORM_T31=1 \
		-DHAL_MODULE_VIDEO=1 -I../include -I../src -I$(IMP_HEADERS) -I$(IMP_HEADERS)/imp \
		-o $@ test_isp_imp.c imp_stubs.c ../src/hal_mode.c $(LDFLAGS)

# The same for T41 (Gen3, IMPVI_NUM), where seven knobs have no setter and so no caps.
IMP_HEADERS_T41 = $(INGENIC_HEADERS)/T41/1.2.5/en
test_isp_imp_t41: test_isp_imp.c imp_stubs.c ../src/hal_isp.c ../src/hal_mode.c ../src/hal_gain.c ../src/hal_internal.h ../include/raptor_hal.h
	$(CC) -Wall -Wextra -std=c11 -D_GNU_SOURCE -g -fsanitize=$(SAN) -DPLATFORM_T41=1 \
		-DHAL_MODULE_VIDEO=1 -I../include -I../src -I$(IMP_HEADERS_T41) -I$(IMP_HEADERS_T41)/imp \
		-o $@ test_isp_imp.c imp_stubs.c ../src/hal_mode.c ../src/hal_gain.c $(LDFLAGS)

test: tests $(RC_BINS) test_nna_pin test_isp_imp test_isp_imp_t41
	./tests
	for t in $(RC_BINS); do ./$$t || exit 1; done
	./test_nna_pin
	./test_isp_imp
	./test_isp_imp_t41

clean:
	rm -f tests tests_rc_* test_nna_pin test_isp_imp test_isp_imp_t41

.PHONY: test clean
