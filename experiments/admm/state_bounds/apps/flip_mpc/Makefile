# Benchmarks always run with the replay driver and motor inhibition.
.DEFAULT_GOAL := all
CRAZYFLIE_BASE ?= $(abspath ../../crazyflie-firmware)
OOT := $(CURDIR)
BUILD_DIR := $(CURDIR)/build-replay
FLIP_FLAGS := -DFLIP_REPLAY_ONLY=1 -DCACHE_BENCH_MOTOR_INHIBIT=1 -DLEARNED_WINDOW=1 -DROLL_RATE_FEEDBACK=0 -DFLIP_RAM_WINDOW=1 -DFLIP_ITERATIONS=5 -DFLIP_MPC_APP=1
FW_ARGS := -C $(CRAZYFLIE_BASE) KBUILD_OUTPUT=$(BUILD_DIR) OOT=$(OOT) EXTRA_CFLAGS="$(FLIP_FLAGS)"
.PHONY: all clean
all:
	@mkdir -p $(BUILD_DIR)
	@if [ ! -f $(BUILD_DIR)/.config ]; then $(MAKE) $(FW_ARGS) KCONFIG_ALLCONFIG=$(CURDIR)/app-config alldefconfig; fi
	@$(CRAZYFLIE_BASE)/scripts/kconfig/merge_config.sh -O $(BUILD_DIR) -m $(BUILD_DIR)/.config $(CURDIR)/app-config
	$(MAKE) $(FW_ARGS) olddefconfig
	$(MAKE) $(FW_ARGS)
clean:
	$(MAKE) $(FW_ARGS) clean
