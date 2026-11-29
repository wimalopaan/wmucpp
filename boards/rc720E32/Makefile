CPU = cortex-m0plus
MCUFLAGS = -mthumb -mcpu=$(CPU)
OPTFLAGS = -g -Os -flto

CUBE_DIR ?= ../../../STM32CubeG0
CPPFLAGS += -I. -I../../include_stm32
CPPFLAGS += -I$(CUBE_DIR)/Drivers/CMSIS/Core/Include
CPPFLAGS += -I$(CUBE_DIR)/Drivers/CMSIS/Device/ST/STM32G0xx/Include
CPPFLAGS += -I$(CUBE_DIR)/Drivers/STM32G0xx_HAL_Driver/Inc
CPPFLAGS += -DSTM32G0B1xx

CXXFLAGS += $(OPTFLAGS) -std=c++26
CXXFLAGS += -fno-exceptions -fno-unwind-tables -fno-rtti -fno-threadsafe-statics
CXXFLAGS += -funsigned-char -funsigned-bitfields -fshort-enums
CXXFLAGS += -ffunction-sections -fdata-sections -ftemplate-depth=2048
CXXFLAGS += -fstrict-aliasing -Wstrict-aliasing=1 -Wall -Wextra $(MCUFLAGS)

LDSCRIPT = link_g0b1.ld
LDFLAGS += -Wl,--gc-sections -Wl,--no-warn-rwx-segments -specs=nano.specs
LDFLAGS += $(MCUFLAGS) -T$(LDSCRIPT)

CC = arm-none-eabi-gcc
CXX = arm-none-eabi-g++
OBJCOPY = arm-none-eabi-objcopy
SIZE = arm-none-eabi-size

BUILD_DIR = build
SOURCES = rc720E32_02.cc system_g0.cc
OBJECTS = $(patsubst %.cc,$(BUILD_DIR)/%.o,$(SOURCES)) $(BUILD_DIR)/startup_g0b1.o
DEPS = $(patsubst %.cc,$(BUILD_DIR)/%.d,$(SOURCES))
ELF = $(BUILD_DIR)/rc720E32_02.elf
BIN = $(BUILD_DIR)/rc720E32_02.bin

.DEFAULT_GOAL := all
.DELETE_ON_ERROR:
.PHONY: all clean

all: $(BIN)

$(BUILD_DIR):
	mkdir -p $@

$(BUILD_DIR)/%.o: %.cc Makefile | $(BUILD_DIR)
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) -MMD -MP -c $< -o $@

$(BUILD_DIR)/startup_g0b1.o: startup_g0b1.s Makefile | $(BUILD_DIR)
	$(CC) $(MCUFLAGS) -c $< -o $@

$(ELF): $(OBJECTS) $(LDSCRIPT) Makefile
	$(CXX) $(OBJECTS) $(OPTFLAGS) $(LDFLAGS) -o $@

$(BIN): $(ELF)
	$(OBJCOPY) -O binary -S $< $@
	$(SIZE) $<

clean:
	$(RM) -r -- $(BUILD_DIR)

-include $(DEPS)
