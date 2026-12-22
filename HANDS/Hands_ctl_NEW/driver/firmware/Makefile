# GNU Arm Embedded (arm-none-eabi-gcc) build for claws_control_1.
#
# Mirrors the Keil MDK project MDK-ARM/claws_control_1.uvprojx so the same
# source tree can be built on Linux. Target: STM32F103C8 (64 KiB flash, 20 KiB RAM).
#
#   make            build build/claws_control_1.{elf,hex,bin}
#   make size       memory usage report
#   make clean      remove build/
#   make flash I_KNOW_THIS_TOUCHES_HARDWARE=1
#                   program via ../burn.sh (blocked without the explicit flag)

TARGET      := claws_control_1
BUILD_DIR   := build

PREFIX      := arm-none-eabi-
CC          := $(PREFIX)gcc
AS          := $(PREFIX)gcc -x assembler-with-cpp
OBJCOPY     := $(PREFIX)objcopy
SIZE        := $(PREFIX)size

DEBUG       ?= 0
OPT         ?= -Os

DEFS        := -DUSE_HAL_DRIVER -DSTM32F103xB
INCLUDES    := \
  -ICore/Inc \
  -IDrivers/STM32F1xx_HAL_Driver/Inc \
  -IDrivers/STM32F1xx_HAL_Driver/Inc/Legacy \
  -IDrivers/CMSIS/Device/ST/STM32F1xx/Include \
  -IDrivers/CMSIS/Include \
  -IApp/Inc

MCU_FLAGS   := -mcpu=cortex-m3 -mthumb -mfloat-abi=soft

CFLAGS      := $(MCU_FLAGS) $(DEFS) $(INCLUDES) $(OPT) -std=gnu11 \
               -Wall -Wextra -Wno-unused-parameter \
               -ffunction-sections -fdata-sections \
               -fno-common -fstack-usage \
               -MMD -MP
ifeq ($(DEBUG),1)
CFLAGS      += -g3 -gdwarf-2 -DDEBUG
endif

ASFLAGS     := $(MCU_FLAGS) $(OPT) -Wall -fdata-sections -ffunction-sections

LDSCRIPT    := STM32F103C8Tx_FLASH.ld
LDFLAGS     := $(MCU_FLAGS) -T$(LDSCRIPT) \
               --specs=nano.specs \
               -Wl,-Map=$(BUILD_DIR)/$(TARGET).map \
               -Wl,--gc-sections \
               -Wl,--print-memory-usage \
               -Wl,--no-warn-rwx-segments

# Application sources (App/ + Core/), matching the Keil file list plus syscalls.c
# which the Keil (ARMCC) build did not need but newlib does.
C_SOURCES   := \
  App/Src/claw_can_config.c \
  App/Src/claw_control.c \
  App/Src/claw_protocol.c \
  Core/Src/board.c \
  Core/Src/can.c \
  Core/Src/gpio.c \
  Core/Src/iwdg.c \
  Core/Src/main.c \
  Core/Src/stm32f1xx_hal_msp.c \
  Core/Src/stm32f1xx_it.c \
  Core/Src/syscalls.c \
  Core/Src/system_stm32f1xx.c \
  Core/Src/tim.c

# HAL modules actually enabled in Core/Inc/stm32f1xx_hal_conf.h.
HAL_SOURCES := \
  Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal.c \
  Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_can.c \
  Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_cortex.c \
  Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_dma.c \
  Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_exti.c \
  Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_flash.c \
  Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_flash_ex.c \
  Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_gpio.c \
  Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_gpio_ex.c \
  Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_iwdg.c \
  Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_pwr.c \
  Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_rcc.c \
  Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_rcc_ex.c \
  Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_tim.c \
  Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_tim_ex.c

ASM_SOURCES := Core/Startup/startup_stm32f103xb.s

OBJECTS     := $(addprefix $(BUILD_DIR)/,$(C_SOURCES:.c=.o)) \
               $(addprefix $(BUILD_DIR)/,$(HAL_SOURCES:.c=.o)) \
               $(addprefix $(BUILD_DIR)/,$(ASM_SOURCES:.s=.o))

.PHONY: all clean size flash help

all: $(BUILD_DIR)/$(TARGET).elf $(BUILD_DIR)/$(TARGET).hex $(BUILD_DIR)/$(TARGET).bin

$(BUILD_DIR)/%.o: %.c Makefile
	@mkdir -p $(dir $@)
	$(CC) -c $(CFLAGS) $< -o $@

$(BUILD_DIR)/%.o: %.s Makefile
	@mkdir -p $(dir $@)
	$(AS) -c $(ASFLAGS) $< -o $@

$(BUILD_DIR)/$(TARGET).elf: $(OBJECTS) $(LDSCRIPT) Makefile
	$(CC) $(OBJECTS) $(LDFLAGS) -o $@
	$(SIZE) $@

$(BUILD_DIR)/$(TARGET).hex: $(BUILD_DIR)/$(TARGET).elf
	$(OBJCOPY) -O ihex $< $@

$(BUILD_DIR)/$(TARGET).bin: $(BUILD_DIR)/$(TARGET).elf
	$(OBJCOPY) -O binary -S $< $@

size: $(BUILD_DIR)/$(TARGET).elf
	$(SIZE) -A -x $<

flash: $(BUILD_DIR)/$(TARGET).bin
	@echo "=============================================================="
	@echo "  即将通过 ST-Link 擦除并写入片内 Flash（会真实改动硬件）"
	@echo "  镜像: $(BUILD_DIR)/$(TARGET).bin"
	@echo "  执行前请确认电机已断电或不会动作，且已做整片备份："
	@echo "      ../burn.sh backup"
	@echo "=============================================================="
	@test "$${I_KNOW_THIS_TOUCHES_HARDWARE}" = "1" || { \
	  echo "已阻止执行。确认无误后请显式指定："; \
	  echo "    make flash I_KNOW_THIS_TOUCHES_HARDWARE=1"; \
	  echo "  也可以直接用 ../burn.sh flash <file> 逐条确认。"; \
	  exit 1; }
	../burn.sh flash $(BUILD_DIR)/$(TARGET).bin

clean:
	rm -rf $(BUILD_DIR)

help:
	@echo "targets: all (default), size, flash, clean"

-include $(OBJECTS:.o=.d)