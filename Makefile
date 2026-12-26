# Builds the firmware with the Arm GNU toolchain (arm-none-eabi-gcc).
#   make                  build/raiderforge.elf and .bin
#   make DISPLAY=1        same, with the display task turned on
#   make test             run the logic tests on this computer (needs gcc)
#   make flash            program the board with STM32_Programmer_CLI
TARGET  := raiderforge
BUILD   := build
PREFIX  ?= arm-none-eabi-

SRCS := $(filter-out %_template.c,$(shell find Core/Src Drivers FATFS Middlewares -name '*.c'))
SRCS := $(foreach f,$(SRCS),$(if $(findstring /portable/,$(f)),$(if $(or $(findstring ARM_CM0/,$(f)),$(findstring heap_4.c,$(f))),$(f)),$(f)))
ASMS := $(wildcard Core/Startup/*.s)
OBJS := $(SRCS:%.c=$(BUILD)/%.o) $(ASMS:%.s=$(BUILD)/%.o)
INCS := $(addprefix -I,$(sort $(dir $(shell find Core/Inc Drivers FATFS Middlewares -name '*.h' -not -path '*/portable/*'))) \
        $(shell find Middlewares -type d -name ARM_CM0) Drivers/CMSIS/Device/ST/STM32G0xx/Include)

CPU     := -mcpu=cortex-m0plus -mthumb -mfloat-abi=soft
CFLAGS  := $(CPU) -std=gnu11 -Os -g3 -Wall -ffunction-sections -fdata-sections \
           -DUSE_HAL_DRIVER -DSTM32G0B1xx $(INCS) -MMD -MP
ifeq ($(DISPLAY),1)
CFLAGS  += -DENABLE_DISPLAY
endif
LDFLAGS := $(CPU) -TSTM32G0B1RETX_FLASH.ld --specs=nano.specs --specs=nosys.specs \
           -u _printf_float -Wl,--gc-sections -Wl,-Map=$(BUILD)/$(TARGET).map

.PHONY: all test flash clean
all: $(BUILD)/$(TARGET).bin

$(BUILD)/$(TARGET).elf: $(OBJS)
	$(PREFIX)gcc $(LDFLAGS) $^ -lm -o $@
	$(PREFIX)size $@

$(BUILD)/$(TARGET).bin: $(BUILD)/$(TARGET).elf
	$(PREFIX)objcopy -O binary $< $@

$(BUILD)/%.o: %.c
	@mkdir -p $(@D)
	$(PREFIX)gcc $(CFLAGS) -c $< -o $@

$(BUILD)/%.o: %.s
	@mkdir -p $(@D)
	$(PREFIX)gcc $(CPU) -x assembler-with-cpp -c $< -o $@

test:
	$(MAKE) -C tests

flash: $(BUILD)/$(TARGET).bin
	STM32_Programmer_CLI -c port=SWD -w $< 0x08000000 -rst

clean:
	rm -rf $(BUILD)
	$(MAKE) -C tests clean

-include $(OBJS:.o=.d)
