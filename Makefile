.DEFAULT_GOAL := all

TARGET := c3_app
BUILD := build
CMSIS := Driver/CMSIS
DEVICE := $(CMSIS)/device
LINK_SCRIPT := c3_app.ld
CROSS_COMPILE ?= arm-none-eabi-
CC := "$(CROSS_COMPILE)gcc"
OBJCOPY := "$(CROSS_COMPILE)objcopy"
SIZE := "$(CROSS_COMPILE)size"

ARCH := -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard
CPPFLAGS := -DN32H473 -DHSE_VALUE=8000000U -DSYSCLK_FREQ=200000000U -DSYSCLK_SRC=SYSCLK_USE_HSE_PLL
CPPFLAGS += -I$(CMSIS)/core -I$(DEVICE)
CFLAGS := $(ARCH) -std=gnu11 -O2 -g3 -gdwarf-4 -Wall -Wextra -ffunction-sections -fdata-sections
LDFLAGS := $(ARCH) -T$(LINK_SCRIPT) -nostartfiles --specs=nosys.specs -Wl,--gc-sections,-Map=$(BUILD)/$(TARGET).map

OBJECTS := $(BUILD)/main.o $(BUILD)/system_n32h47x_48x.o $(BUILD)/startup.o
ELF := $(BUILD)/$(TARGET).elf
vpath %.c app $(DEVICE)

.PHONY: all clean size
all: $(ELF) $(BUILD)/$(TARGET).bin $(BUILD)/$(TARGET).hex

$(BUILD):
	mkdir "$@"

$(BUILD)/%.o: %.c Makefile | $(BUILD)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c "$<" -o "$@"

$(BUILD)/startup.o: $(DEVICE)/startup/startup_n32h47x_48x_gcc.s Makefile | $(BUILD)
	$(CC) $(ARCH) -g -c "$<" -o "$@"

# The device supplies Reset_Handler. Keep newlib's init/fini hooks for constructors.
$(ELF): $(OBJECTS) $(LINK_SCRIPT) Makefile
	$(CC) $(LDFLAGS) -l:crti.o $(OBJECTS) -l:crtn.o -o "$@"
	$(SIZE) "$@"

$(BUILD)/%.bin: $(BUILD)/%.elf
	$(OBJCOPY) -O binary "$<" "$@"

$(BUILD)/%.hex: $(BUILD)/%.elf
	$(OBJCOPY) -O ihex "$<" "$@"

size: $(ELF)
	$(SIZE) "$<"

DEPS := $(BUILD)/main.d $(BUILD)/system_n32h47x_48x.d
PRODUCTS := $(OBJECTS) $(DEPS) $(ELF) $(BUILD)/$(TARGET).bin $(BUILD)/$(TARGET).hex $(BUILD)/$(TARGET).map
ifeq ($(OS),Windows_NT)
clean:
	@cmd.exe /D /C "if exist $(BUILD) del /Q $(subst /,\,$(PRODUCTS))"
else
clean:
	$(RM) $(PRODUCTS)
endif

-include $(DEPS)
