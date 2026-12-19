PROJECT := nucleo-f103rb
BUILD_DIR := build
BIN_DIR := bin

ifeq ($(OS),Windows_NT)
MKDIR = if not exist "$(1)" mkdir "$(1)"
RMDIR = if exist "$(1)" rmdir /s /q "$(1)"
else
MKDIR = mkdir -p "$(1)"
RMDIR = rm -rf "$(1)"
endif

CC := arm-none-eabi-gcc
AS := arm-none-eabi-gcc
OBJCOPY := arm-none-eabi-objcopy
SIZE := arm-none-eabi-size
PYTHON ?= python3

CFLAGS := -mcpu=cortex-m3 -mthumb -Os -ffunction-sections -fdata-sections -g3
CFLAGS += -std=c11
CFLAGS += -Wall -Wextra -Werror -pedantic
CFLAGS += -Iinclude
CFLAGS += -MMD -MP
CFLAGS += $(EXTRA_CFLAGS)

ASFLAGS := -mcpu=cortex-m3 -mthumb -x assembler-with-cpp

LDFLAGS := -T linker/stm32f103xb.ld -Wl,--gc-sections -Wl,-Map,$(BUILD_DIR)/$(PROJECT).map
LDLIBS := -lm

SRCS := \
    src/balance_control.c \
    src/drive_guard.c \
    src/main.c \
    src/system_stm32f103xb.c \
	src/motor.c \
	src/sensor.c \
	src/serial.c \
    startup/startup_stm32f103xb.s \

OBJS := $(SRCS:%=$(BUILD_DIR)/%.o)

ELF := $(BIN_DIR)/$(PROJECT).elf
HEX := $(BIN_DIR)/$(PROJECT).hex
BIN := $(BIN_DIR)/$(PROJECT).bin


all: $(ELF) $(HEX) $(BIN)

$(BUILD_DIR):
	$(call MKDIR,$@)

$(BIN_DIR):
	$(call MKDIR,$@)

$(BUILD_DIR)/%.c.o: %.c | $(BUILD_DIR)
	$(call MKDIR,$(dir $@))
	$(CC) $(CFLAGS) -c $< -o $@

$(BUILD_DIR)/%.s.o: %.s | $(BUILD_DIR)
	$(call MKDIR,$(dir $@))
	$(AS) $(ASFLAGS) -c $< -o $@

$(ELF): $(OBJS) | $(BIN_DIR)
	$(CC) $(CFLAGS) $(OBJS) $(LDFLAGS) -o $@ $(LDLIBS)
	$(SIZE) $@

$(HEX): $(ELF)
	$(OBJCOPY) -O ihex $< $@

$(BIN): $(ELF)
	$(OBJCOPY) -O binary $< $@

clean:
	$(call RMDIR,$(BUILD_DIR))
	$(call RMDIR,$(BIN_DIR))

flash: $(ELF)
	openocd -f board/st_nucleo_f103rb.cfg -c "program $< verify reset exit"

profile:
	$(MAKE) PROJECT=nucleo-f103rb-profile BUILD_DIR=build/profile BIN_DIR=bin/profile EXTRA_CFLAGS=-DBALANCE_PROFILE=1 all

periodic:
	$(MAKE) PROJECT=nucleo-f103rb-periodic BUILD_DIR=build/periodic BIN_DIR=bin/periodic EXTRA_CFLAGS=-DBALANCE_PERIODIC=1 all

profile-periodic:
	$(MAKE) PROJECT=nucleo-f103rb-profile-periodic BUILD_DIR=build/profile-periodic BIN_DIR=bin/profile-periodic EXTRA_CFLAGS="-DBALANCE_PROFILE=1 -DBALANCE_PERIODIC=1" all

profile-i2c:
	$(MAKE) PROJECT=nucleo-f103rb-profile-i2c BUILD_DIR=build/profile-i2c BIN_DIR=bin/profile-i2c EXTRA_CFLAGS="-DBALANCE_PROFILE=1 -DBALANCE_PERIODIC=1 -DBALANCE_I2C_FAULT_TEST=1" all

periodic-bounded-i2c:
	$(MAKE) PROJECT=nucleo-f103rb-bounded-i2c BUILD_DIR=build/bounded-i2c BIN_DIR=bin/bounded-i2c EXTRA_CFLAGS="-DBALANCE_PERIODIC=1 -DBALANCE_I2C_BOUNDED=1" all

profile-bounded-i2c:
	$(MAKE) PROJECT=nucleo-f103rb-profile-bounded-i2c BUILD_DIR=build/profile-bounded-i2c BIN_DIR=bin/profile-bounded-i2c EXTRA_CFLAGS="-DBALANCE_PROFILE=1 -DBALANCE_PERIODIC=1 -DBALANCE_I2C_BOUNDED=1" all

profile-i2c-bounded:
	$(MAKE) PROJECT=nucleo-f103rb-profile-i2c-bounded BUILD_DIR=build/profile-i2c-bounded BIN_DIR=bin/profile-i2c-bounded EXTRA_CFLAGS="-DBALANCE_PROFILE=1 -DBALANCE_PERIODIC=1 -DBALANCE_I2C_FAULT_TEST=1 -DBALANCE_I2C_BOUNDED=1" all

GUARD_FLAGS := -DBALANCE_PERIODIC=1 -DBALANCE_I2C_BOUNDED=1 -DBALANCE_DRIVE_GUARD=1

guarded:
	$(MAKE) PROJECT=nucleo-f103rb-guarded BUILD_DIR=build/guarded BIN_DIR=bin/guarded EXTRA_CFLAGS="$(GUARD_FLAGS)" all

profile-guarded:
	$(MAKE) PROJECT=nucleo-f103rb-profile-guarded BUILD_DIR=build/profile-guarded BIN_DIR=bin/profile-guarded EXTRA_CFLAGS="$(GUARD_FLAGS) -DBALANCE_PROFILE=1" all

profile-guard-faults:
	$(MAKE) PROJECT=nucleo-f103rb-profile-guard-faults BUILD_DIR=build/profile-guard-faults BIN_DIR=bin/profile-guard-faults EXTRA_CFLAGS="$(GUARD_FLAGS) -DBALANCE_PROFILE=1 -DBALANCE_GUARD_TEST=1" all

profile-startup:
	$(MAKE) PROJECT=nucleo-f103rb-profile-startup BUILD_DIR=build/profile-startup BIN_DIR=bin/profile-startup EXTRA_CFLAGS="$(GUARD_FLAGS) -DBALANCE_PROFILE=1 -DBALANCE_STARTUP_PROFILE=1" all

test:
	$(PYTHON) tests/run.py

sim:
	$(PYTHON) webots/run.py

sim-check: test
	$(PYTHON) webots/run.py --batch --duration 15 --require-stable --csv webots/logs/hold.csv
	$(PYTHON) webots/run.py --batch --duration 15 --scenario drive --require-stable --csv webots/logs/drive.csv

-include $(OBJS:.o=.d)

.PHONY: all clean flash profile periodic profile-periodic profile-i2c periodic-bounded-i2c profile-bounded-i2c profile-i2c-bounded guarded profile-guarded profile-guard-faults profile-startup test sim sim-check
