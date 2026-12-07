# [OSRR replication] GNU Make / arm-none-eabi-gcc build of the DWM1001 anchor
# autopositioning firmware (anchor_positioning_firmware/src/ss_twr_init).
#
# Upstream only ships a Segger Embedded Studio project (SES/ss_twr_init.emProject).
# This Makefile compiles exactly the same C sources (docker/firmware/sources.txt,
# extracted from the .emProject) with the same include paths and preprocessor
# definitions, but uses the nRF5 SDK 14.2 GCC startup file and linker script
# instead of the SES-specific ones (ses_nrf52_startup.s, thumb_crt0.s,
# flash_placement.xml). The result (ss_twr_init.hex) is a flashable image for
# the DWM1001 (nRF52832); it was NOT flashed/tested on hardware.
#
# Usage: make FW=<path to anchor_positioning_firmware> OUT=<build dir> -j3

FW  ?= /ws/src/uwb-drone-dataset/anchor_positioning_firmware
OUT ?= /opt/firmware_build
HERE := $(dir $(abspath $(lastword $(MAKEFILE_LIST))))
SDK := $(FW)/nRF5_SDK_14.2.0

CROSS := arm-none-eabi-
CC := $(CROSS)gcc
OBJCOPY := $(CROSS)objcopy
SIZE := $(CROSS)size

SRCS := $(addprefix $(FW)/,$(shell cat $(HERE)sources.txt))
INCS := $(addprefix -I$(FW)/,$(shell cat $(HERE)includes.txt)) \
        -I$(SDK)/components/toolchain/cmsis/include \
        -I$(SDK)/components/toolchain/gcc

DEFS := -DBOARD_DW1001_DEV -DBSP_SIMPLE -DCONFIG_GPIO_AS_PINRESET -DFLOAT_ABI_HARD \
        -DNRF52 -DNRF52832_XXAA -DNRF52_PAN_74 -DSWI_DISABLE0

CPU := -mcpu=cortex-m4 -mthumb -mabi=aapcs -mfloat-abi=hard -mfpu=fpv4-sp-d16
CFLAGS := $(CPU) $(DEFS) $(INCS) -O2 -g3 -std=gnu99 -ffunction-sections -fdata-sections \
          -fno-strict-aliasing -fno-builtin -fshort-enums -Wall -Wno-unused -Wno-format \
          -Wno-pointer-sign -Wno-maybe-uninitialized -Wno-array-bounds
ASFLAGS := $(CPU) $(DEFS) $(INCS) -D__HEAP_SIZE=8192 -D__STACK_SIZE=8192
LDFLAGS := $(CPU) -L$(SDK)/components/toolchain/gcc -T$(SDK)/components/toolchain/gcc/nrf52_xxaa.ld \
           -Wl,--gc-sections --specs=nano.specs -Wl,-Map=$(OUT)/ss_twr_init.map

OBJS := $(patsubst $(FW)/%.c,$(OUT)/obj/%.o,$(SRCS)) $(OUT)/obj/gcc_startup_nrf52.o

all: $(OUT)/ss_twr_init.hex

$(OUT)/obj/%.o: $(FW)/%.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c $< -o $@

$(OUT)/obj/gcc_startup_nrf52.o: $(SDK)/components/toolchain/gcc/gcc_startup_nrf52.S
	@mkdir -p $(dir $@)
	$(CC) -x assembler-with-cpp $(ASFLAGS) -c $< -o $@

$(OUT)/ss_twr_init.elf: $(OBJS)
	$(CC) $(LDFLAGS) $(OBJS) -lc -lnosys -lm -o $@
	$(SIZE) $@

$(OUT)/ss_twr_init.hex: $(OUT)/ss_twr_init.elf
	$(OBJCOPY) -O ihex $< $@

.PHONY: all
