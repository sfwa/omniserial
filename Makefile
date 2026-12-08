# omniserial.  make test | make BOARD=tbs-lucid-h7 | make all-boards | make regcheck | make sizes
#
# A board build compiles the library and the STM32 HAL for the board's family into
# build/<board>/libomniserial.a, and the board's example firmware if it has one.  Projects of their
# own compile src/*.c (and ports/stm32/omni_hal_stm32.c, or their own HAL) with their own flags.
BOARD ?= tbs-lucid-h7
CROSS ?= arm-none-eabi-
CC := $(CROSS)gcc
AR := $(CROSS)ar
OBJCOPY := $(CROSS)objcopy
SIZE := $(CROSS)size
PYTHON ?= python3
BUILD ?= build/$(BOARD)

-include boards/$(BOARD)/board.mk
CPU_f0 := cortex-m0
CPU_f3 := cortex-m4
CPU_f4 := cortex-m4
CPU_h7 := cortex-m7
CPU := $(CPU_$(FAMILY))

INCLUDES := -Iboards/$(BOARD) -Isrc -Iports/stm32
CFLAGS := -mcpu=$(CPU) -mthumb -mfloat-abi=soft -Os -g -std=c11 -ffreestanding -fno-common \
	-ffunction-sections -fdata-sections -fno-tree-loop-distribute-patterns -fstack-usage \
	-Wall -Wextra -Wshadow -Wundef -Werror -MMD -MP $(INCLUDES) \
	-DOMNI_CONFIG_HEADER='"board.h"' -DOMNI_HAL_HEADER='"omni_hal_stm32.h"' $(EXTRA_CFLAGS)
LDFLAGS := -mcpu=$(CPU) -mthumb -nostdlib -nostartfiles -Wl,--gc-sections -Wl,--no-warn-rwx-segments \
	-Wl,-Map=$(BUILD)/example.map -T $(BUILD)/example.ld

LIB_SRCS := $(sort $(wildcard src/*.c)) ports/stm32/omni_hal_stm32.c
LIB_OBJS := $(patsubst %.c,$(BUILD)/%.o,$(LIB_SRCS))
EX_SRCS := $(if $(EXAMPLE),$(sort $(wildcard $(EXAMPLE)/*.c)))
EX_OBJS := $(patsubst %.c,$(BUILD)/%.o,$(EX_SRCS))

.PHONY: all clean all-boards test sizes regcheck version-check

all: $(BUILD)/libomniserial.a $(if $(EXAMPLE),$(BUILD)/example.bin)
	@$(SIZE) -t $(BUILD)/libomniserial.a | tail -1
	@$(if $(EXAMPLE),$(SIZE) $(BUILD)/example.elf)

$(BUILD)/%.o: %.c
	@mkdir -p $(@D)
	@echo "CC $<"
	@$(CC) $(CFLAGS) -c $< -o $@

-include $(LIB_OBJS:.o=.d) $(EX_OBJS:.o=.d)

$(BUILD)/libomniserial.a: $(LIB_OBJS)
	@rm -f $@
	@$(AR) rcs $@ $^

$(BUILD)/example.ld: $(EXAMPLE)/link.ld.S boards/$(BOARD)/board.mk
	@mkdir -p $(@D)
	@$(CC) -E -P -x c -DAPP_BASE=$(APP_BASE) $< -o $@

$(BUILD)/example.elf: $(EX_OBJS) $(BUILD)/libomniserial.a $(BUILD)/example.ld
	@echo "LD $@"
	@$(CC) $(LDFLAGS) $(EX_OBJS) $(BUILD)/libomniserial.a -lgcc -o $@

$(BUILD)/example.bin: $(BUILD)/example.elf
	@$(OBJCOPY) -O binary $< $@

BOARDS := $(patsubst boards/%/board.mk,%,$(wildcard boards/*/board.mk))
all-boards:
	@for b in $(BOARDS); do echo "== $$b"; $(MAKE) --no-print-directory BOARD=$$b || exit 1; done

# Host tests (Python 3 and a C compiler).
test:
	cd tests && $(PYTHON) -m unittest discover -v

version-check:
	$(PYTHON) tools/check_version.py

# ST's and ARM's CMSIS headers in CMSIS=<dir> (tests/regcheck/run.py says which); HAL_DMA=<ST's
# stm32h7xx_hal_dma.h> adds the H7 DMA request numbers.
regcheck:
	$(PYTHON) tests/regcheck/run.py --cc $(CC) --cmsis $(CMSIS) $(if $(HAL_DMA),--hal-dma $(HAL_DMA))

sizes:
	@for b in $(BOARDS); do $(MAKE) --no-print-directory BOARD=$$b > /dev/null || exit 1; \
		printf '%-16s ' $$b; $(SIZE) -t build/$$b/libomniserial.a | tail -1; done

clean:
	rm -rf build
