# =============================================================================
# Makefile for LineFollower (STM32F411CEU6, C + C++17)
# =============================================================================
TARGET      := LineFollower
BUILD_DIR   := build

CC          := arm-none-eabi-gcc
CXX         := arm-none-eabi-g++
AS          := arm-none-eabi-gcc -x assembler-with-cpp
OBJCOPY     := arm-none-eabi-objcopy
SIZE        := arm-none-eabi-size

MCU         := -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard

DEFS        := -DUSE_HAL_DRIVER -DSTM32F411xE
INCLUDES    := \
	-ICore/Inc \
	-IApp/Inc \
	-Iline_follower_ws/src/lf_core/include \
	-IDrivers/STM32F4xx_HAL_Driver/Inc \
	-IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy \
	-IDrivers/CMSIS/Device/ST/STM32F4xx/Include \
	-IDrivers/CMSIS/Include

COMMON_FLAGS := $(MCU) $(DEFS) $(INCLUDES) -Og -g3 -Wall -Wextra \
                -ffunction-sections -fdata-sections

CFLAGS      := $(COMMON_FLAGS) -std=gnu11
CXXFLAGS    := $(COMMON_FLAGS) -std=gnu++17 -fno-exceptions -fno-rtti \
               -fno-threadsafe-statics
ASFLAGS     := $(MCU) -g3

LDSCRIPT    := STM32F411CEUX_FLASH.ld
LDFLAGS     := $(MCU) -T$(LDSCRIPT) --specs=nano.specs --specs=nosys.specs \
               -Wl,-Map=$(BUILD_DIR)/$(TARGET).map,--cref -Wl,--gc-sections \
               -Wl,--start-group -lc -lm -lstdc++ -lsupc++ -Wl,--end-group

C_SRCS      := $(wildcard Core/Src/*.c) \
               $(wildcard Drivers/STM32F4xx_HAL_Driver/Src/*.c)
CXX_SRCS    := $(wildcard App/Src/*.cpp) \
               $(wildcard line_follower_ws/src/lf_core/src/lf_core/*.cpp)
ASM_SRCS    := Core/Startup/startup_stm32f411ceux.s

OBJS        := $(patsubst %.c,$(BUILD_DIR)/%.o,$(C_SRCS)) \
               $(patsubst %.cpp,$(BUILD_DIR)/%.o,$(CXX_SRCS)) \
               $(patsubst %.s,$(BUILD_DIR)/%.o,$(ASM_SRCS))
DEPS        := $(OBJS:.o=.d)

.PHONY: all clean flash

all: $(BUILD_DIR)/$(TARGET).elf $(BUILD_DIR)/$(TARGET).hex $(BUILD_DIR)/$(TARGET).bin
	$(SIZE) $(BUILD_DIR)/$(TARGET).elf

$(BUILD_DIR)/$(TARGET).elf: $(OBJS) $(LDSCRIPT)
	@mkdir -p $(dir $@)
	$(CXX) $(OBJS) $(LDFLAGS) -o $@

$(BUILD_DIR)/%.o: %.c
	@mkdir -p $(dir $@)
	$(CC) -c $(CFLAGS) -MMD -MP -MF"$(@:.o=.d)" $< -o $@

$(BUILD_DIR)/%.o: %.cpp
	@mkdir -p $(dir $@)
	$(CXX) -c $(CXXFLAGS) -MMD -MP -MF"$(@:.o=.d)" $< -o $@

$(BUILD_DIR)/%.o: %.s
	@mkdir -p $(dir $@)
	$(AS) -c $(ASFLAGS) $< -o $@

$(BUILD_DIR)/%.hex: $(BUILD_DIR)/%.elf
	$(OBJCOPY) -O ihex $< $@

$(BUILD_DIR)/%.bin: $(BUILD_DIR)/%.elf
	$(OBJCOPY) -O binary -S $< $@

clean:
	rm -rf $(BUILD_DIR)

-include $(DEPS)
