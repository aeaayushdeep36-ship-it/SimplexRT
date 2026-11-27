# SimplexRT Dual-Target Makefile
# Targets:
#   make host   -> Compile & run portable C11 core unit tests on Linux/WSL2
#   make qnx    -> Cross-compile all 5 QNX 8.0 x86_64 binaries via qcc
#   make clean  -> Remove build artifacts

CC_HOST     := gcc
QCC         := qcc -Vgcc_ntox86_64

CFLAGS_HOST := -std=c11 -O2 -Wall -Wextra -Werror
CFLAGS_QNX  := -std=gnu11 -O2 -Wall -Wextra -Werror -D_QNX_SOURCE

CORE_SRCS   := core/kinematics.c core/cbf_filter.c core/fallback_ctrl.c \
               core/simplex_fsm.c core/nn_policy.c

CORE_HDRS   := core/kinematics.h core/cbf_filter.h core/fallback_ctrl.h \
               core/simplex_fsm.h core/nn_policy.h core/nn_weights.h
IPC_HDRS    := qnx/common/ipc_proto.h

BUILD_HOST  := build/host
BUILD_QNX   := build/qnx

.PHONY: all host test qnx secpol clean

all: host

$(BUILD_HOST) $(BUILD_QNX):
	mkdir -p $@

host: $(BUILD_HOST)/host_tests

$(BUILD_HOST)/host_tests: $(CORE_SRCS) bench/test_core.c $(CORE_HDRS) | $(BUILD_HOST)
	$(CC_HOST) $(CFLAGS_HOST) $(CORE_SRCS) bench/test_core.c -lm -o $@

test: host
	./$(BUILD_HOST)/host_tests

qnx: $(BUILD_QNX)/simplex-plant \
     $(BUILD_QNX)/simplex-gate \
     $(BUILD_QNX)/simplex-ai \
     $(BUILD_QNX)/simplex-telem \
     $(BUILD_QNX)/simplex-ctl

$(BUILD_QNX)/simplex-plant: qnx/plant/plant_resmgr.c core/kinematics.c core/fallback_ctrl.c core/cbf_filter.c $(CORE_HDRS) $(IPC_HDRS) | $(BUILD_QNX)
	$(QCC) $(CFLAGS_QNX) qnx/plant/plant_resmgr.c core/kinematics.c core/fallback_ctrl.c core/cbf_filter.c -lm -o $@

$(BUILD_QNX)/simplex-gate: qnx/gate/gate_resmgr.c core/kinematics.c core/cbf_filter.c core/fallback_ctrl.c core/simplex_fsm.c $(CORE_HDRS) $(IPC_HDRS) | $(BUILD_QNX)
	$(QCC) $(CFLAGS_QNX) qnx/gate/gate_resmgr.c core/kinematics.c core/cbf_filter.c core/fallback_ctrl.c core/simplex_fsm.c -lm -o $@

$(BUILD_QNX)/simplex-ai: qnx/ai/ai_planner.c core/kinematics.c core/nn_policy.c $(CORE_HDRS) $(IPC_HDRS) | $(BUILD_QNX)
	$(QCC) $(CFLAGS_QNX) qnx/ai/ai_planner.c core/kinematics.c core/nn_policy.c -lm -o $@

$(BUILD_QNX)/simplex-telem: qnx/telem/telem_bridge.c $(IPC_HDRS) | $(BUILD_QNX)
	$(QCC) $(CFLAGS_QNX) qnx/telem/telem_bridge.c -lsocket -o $@

$(BUILD_QNX)/simplex-ctl: qnx/ctl/simplex_ctl.c $(IPC_HDRS) | $(BUILD_QNX)
	$(QCC) $(CFLAGS_QNX) qnx/ctl/simplex_ctl.c -o $@

secpol: | $(BUILD_QNX)
	secpolcompile -o $(BUILD_QNX)/secpol.bin secpol/simplex.pol

clean:
	rm -rf build
