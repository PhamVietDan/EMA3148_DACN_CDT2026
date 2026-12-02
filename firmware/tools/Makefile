# Command-line build for the STM32H743 port. Run from the project root: make -f tools/Makefile
# App/ is compiled with the strict warning set from PROJECT_PLAN §0.7; generated code keeps -Wall.
TARGET  := Drone_H743
BUILD   := build
PREFIX  := arm-none-eabi-
CC      := $(PREFIX)gcc
SIZE    := $(PREFIX)size
OBJCOPY := $(PREFIX)objcopy

MCU     := -mcpu=cortex-m7 -mthumb -mfpu=fpv5-d16 -mfloat-abi=hard
DEFS    := -DDEBUG -DUSE_HAL_DRIVER -DSTM32H743xx -DUSE_PWR_LDO_SUPPLY
INCS    := -ICore/Inc -IUSB_DEVICE/App -IUSB_DEVICE/Target \
           -IDrivers/STM32H7xx_HAL_Driver/Inc -IDrivers/STM32H7xx_HAL_Driver/Inc/Legacy \
           -IMiddlewares/Third_Party/FreeRTOS/Source/include \
           -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS \
           -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM7/r0p1 \
           -IMiddlewares/ST/STM32_USB_Device_Library/Core/Inc \
           -IMiddlewares/ST/STM32_USB_Device_Library/Class/CDC/Inc \
           -IDrivers/CMSIS/Device/ST/STM32H7xx/Include -IDrivers/CMSIS/Include \
           -IApp

CFLAGS_COMMON := $(MCU) -std=gnu11 -g3 -O1 $(DEFS) $(INCS) -ffunction-sections -fdata-sections \
                 -fstack-usage --specs=nano.specs -MMD -MP
CFLAGS_GEN    := $(CFLAGS_COMMON) -Wall
CFLAGS_APP    := $(CFLAGS_COMMON) -Wall -Wextra -Wdouble-promotion -Wshadow -Wformat=2

LDFLAGS := $(MCU) -TSTM32H743VITX_FLASH.ld --specs=nosys.specs --specs=nano.specs \
           -Wl,-Map=$(BUILD)/$(TARGET).map -Wl,--gc-sections -Wl,--print-memory-usage \
           -Wl,--start-group -lc -lm -Wl,--end-group

rwildcard = $(foreach d,$(wildcard $(1:=/*)),$(call rwildcard,$d,$2) $(filter $(subst *,%,$2),$d))

GEN_SRCS := $(call rwildcard,Core,*.c) $(wildcard Drivers/STM32H7xx_HAL_Driver/Src/*.c) \
            $(call rwildcard,Middlewares,*.c) $(call rwildcard,USB_DEVICE,*.c)
APP_SRCS := $(call rwildcard,App,*.c)
ASM_SRCS := $(wildcard Core/Startup/*.s)

GEN_OBJS := $(GEN_SRCS:%.c=$(BUILD)/%.o)
APP_OBJS := $(APP_SRCS:%.c=$(BUILD)/%.o)
ASM_OBJS := $(ASM_SRCS:%.s=$(BUILD)/%.o)

all: $(BUILD)/$(TARGET).elf $(BUILD)/$(TARGET).hex

$(BUILD)/$(TARGET).elf: $(GEN_OBJS) $(APP_OBJS) $(ASM_OBJS)
	$(CC) $^ $(LDFLAGS) -o $@
	$(SIZE) $@

$(BUILD)/$(TARGET).hex: $(BUILD)/$(TARGET).elf
	$(OBJCOPY) -O ihex $< $@

$(GEN_OBJS): $(BUILD)/%.o: %.c
	@mkdir -p $(dir $@)
	$(CC) -c $(CFLAGS_GEN) $< -o $@

$(APP_OBJS): $(BUILD)/%.o: %.c
	@mkdir -p $(dir $@)
	$(CC) -c $(CFLAGS_APP) $< -o $@

$(ASM_OBJS): $(BUILD)/%.o: %.s
	@mkdir -p $(dir $@)
	$(CC) -c $(MCU) -x assembler-with-cpp $< -o $@

clean:
	rm -rf $(BUILD)

-include $(GEN_OBJS:.o=.d) $(APP_OBJS:.o=.d)

.PHONY: all clean
