# Default build cannot drive motors. Flight is an explicit profile.
.DEFAULT_GOAL := all
FLIP_PROFILE ?= replay
FLIP_RAM_WINDOW ?= 1
FLIP_ITERATIONS ?= 5
ROLL_RATE_FEEDBACK ?= 0
ifneq ($(filter $(ROLL_RATE_FEEDBACK),0 1),$(ROLL_RATE_FEEDBACK))
$(error ROLL_RATE_FEEDBACK must be 0 or 1)
endif
ifneq ($(filter $(FLIP_ITERATIONS),5 10 20),$(FLIP_ITERATIONS))
$(error FLIP_ITERATIONS must be 5, 10 or 20)
endif
ifneq ($(filter $(FLIP_RAM_WINDOW),0 1),$(FLIP_RAM_WINDOW))
$(error FLIP_RAM_WINDOW must be 0 or 1)
endif
CRAZYFLIE_BASE := $(abspath ../../crazyflie-firmware)
OOT := $(CURDIR)
BUILD_DIR := $(CURDIR)/build-$(FLIP_PROFILE)
ifeq ($(FLIP_PROFILE),replay)
FLIP_FLAGS := -DFLIP_REPLAY_ONLY=1 -DCACHE_BENCH_MOTOR_INHIBIT=1
else ifeq ($(FLIP_PROFILE),flight)
FLIP_FLAGS := -DFLIP_REPLAY_ONLY=0
else
$(error FLIP_PROFILE must be replay or flight)
endif
FLIP_FLAGS += -DLEARNED_WINDOW=1 -DROLL_RATE_FEEDBACK=$(ROLL_RATE_FEEDBACK) -DFLIP_RAM_WINDOW=$(FLIP_RAM_WINDOW) -DFLIP_ITERATIONS=$(FLIP_ITERATIONS) -DFLIP_MPC_APP=1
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
