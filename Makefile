.DEFAULT_GOAL := all

TARGET := c3_app
BUILD := build
CMSIS := Driver/CMSIS
DEVICE := $(CMSIS)/device
PERIPH := Driver/n32h47x_48x_std_periph_driver
LINK_SCRIPT := c3_app.ld
CROSS_COMPILE ?= arm-none-eabi-
PYTHON ?= python
PACKAGER := ../../3.Software/package_bin.py
CC := "$(CROSS_COMPILE)gcc"
OBJCOPY := "$(CROSS_COMPILE)objcopy"
SIZE := "$(CROSS_COMPILE)size"

ARCH := -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard
CPPFLAGS := -DN32H473 -DHSE_VALUE=8000000U -DSYSCLK_FREQ=200000000U -DSYSCLK_SRC=SYSCLK_USE_HSE_PLL
CPPFLAGS += -Iplatform -I$(CMSIS)/core -I$(DEVICE) -I$(PERIPH)/inc
CPPFLAGS += -DVECT_TAB_OFFSET=0x16000U
CFLAGS := $(ARCH) -std=gnu11 -O2 -g3 -gdwarf-4 -Wall -Wextra -ffunction-sections -fdata-sections
LDFLAGS := $(ARCH) -T$(LINK_SCRIPT) -nostartfiles --specs=nosys.specs -Wl,--gc-sections,-Map=$(BUILD)/$(TARGET).map

DRIVERS := adc comp dac dma gpio pga rcc tim
OBJECTS := $(BUILD)/main.o $(BUILD)/n32h47x_48x_cfg.o $(BUILD)/n32h47x_48x_it.o $(BUILD)/system_n32h47x_48x.o $(BUILD)/startup.o
OBJECTS += $(addprefix $(BUILD)/n32h47x_48x_,$(addsuffix .o,$(DRIVERS)))
OBJECTS += $(BUILD)/flashdb_port.o $(BUILD)/n32h47x_48x_flash.o
include third_party/flashdb/flashdb.mk
ELF := $(BUILD)/$(TARGET).elf
vpath %.c app platform $(DEVICE) $(PERIPH)/src

.PHONY: all clean size FORCE
all: $(ELF) $(BUILD)/$(TARGET).bin $(BUILD)/$(TARGET).hex

$(BUILD):
	mkdir "$@"

$(BUILD)/%.o: %.c Makefile third_party/flashdb/flashdb.mk | $(BUILD)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c "$<" -o "$@"

$(BUILD)/startup.o: $(DEVICE)/startup/startup_n32h47x_48x_gcc.s Makefile | $(BUILD)
	$(CC) $(ARCH) -g -c "$<" -o "$@"

# The device supplies Reset_Handler. Keep newlib's init/fini hooks for constructors.
$(ELF): $(OBJECTS) $(LINK_SCRIPT) Makefile
	$(CC) $(LDFLAGS) -l:crti.o $(OBJECTS) -l:crtn.o -o "$@"
	$(SIZE) "$@"

$(BUILD)/$(TARGET).bin: $(ELF) $(PACKAGER) FORCE
	"$(PYTHON)" "$(PACKAGER)" "$<" "$@" --repo . --objcopy $(OBJCOPY)

FORCE:

$(BUILD)/%.hex: $(BUILD)/%.elf
	$(OBJCOPY) -O ihex "$<" "$@"

size: $(ELF)
	$(SIZE) "$<"

DEPS := $(patsubst %.o,%.d,$(filter-out $(BUILD)/startup.o,$(OBJECTS)))
PRODUCTS := $(OBJECTS) $(DEPS) $(ELF) $(BUILD)/$(TARGET).bin $(BUILD)/$(TARGET).hex $(BUILD)/$(TARGET).map
ifeq ($(OS),Windows_NT)
clean:
	@cmd.exe /D /C "if exist $(BUILD) del /Q $(subst /,\,$(PRODUCTS))"
else
clean:
	$(RM) $(PRODUCTS)
endif

-include $(DEPS)
