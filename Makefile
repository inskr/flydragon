# flydragon firmware build (arm-none-eabi-gcc) and host tests.
#
#   make        build build/firmware/flydragon.{elf,bin,hex}
#   make test   build and run host unit tests + baseline replay
#   make check  verify .ioc, Keil paths, and Makefile/Keil source parity
#   make size   print Flash/RAM usage for the ELF
#   make clean  remove build/
#
# Keil MDK remains supported through MDK-ARM/flydragon.uvprojx.

TARGET := flydragon
BUILD_DIR := build/firmware
HOST_BUILD_DIR := build/host-tests

CROSS_COMPILE ?= arm-none-eabi-
CC := $(CROSS_COMPILE)gcc
OBJCOPY := $(CROSS_COMPILE)objcopy
SIZE := $(CROSS_COMPILE)size

# Owned code is held to -Wall -Wextra -Werror. Vendor HAL/CMSIS/InvenSense
# warnings are isolated with -w so they cannot hide warnings in owned code.
OWNED_SOURCES := \
	Algo/gyro_cal.c \
	Algo/mixer.c \
	Algo/pid.c \
	App/fc_ctrl.c \
	App/fc_state.c \
	App/fc_telemetry.c \
	App/rc_map.c \
	App/rc_parser.c \
	App/scheduler.c \
	BSP/bsp_imu.c \
	BSP/bsp_motor.c \
	BSP/bsp_rc.c \
	BSP/bsp_time.c \
	BSP/bsp_watchdog.c \
	Core/Src/gpio.c \
	Core/Src/main.c \
	Core/Src/spi.c \
	Core/Src/stm32f1xx_hal_msp.c \
	Core/Src/stm32f1xx_it.c \
	Core/Src/syscalls.c \
	Core/Src/system_stm32f1xx.c \
	Core/Src/tim.c \
	Core/Src/usart.c \
	Drivers_Custom/mpu6050/IIC.c \
	Drivers_Custom/mpu6050/mpu6050.c \
	Drivers_Custom/nrf24l01/nrf24L01.c

VENDOR_SOURCES := \
	Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal.c \
	Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_cortex.c \
	Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_dma.c \
	Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_exti.c \
	Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_flash.c \
	Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_flash_ex.c \
	Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_gpio.c \
	Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_gpio_ex.c \
	Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_pwr.c \
	Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_rcc.c \
	Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_rcc_ex.c \
	Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_spi.c \
	Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_tim.c \
	Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_tim_ex.c \
	Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_uart.c \
	ThirdParty/invensense/inv_mpu.c \
	ThirdParty/invensense/inv_mpu_dmp_motion_driver.c

ASM_SOURCES := Core/Startup/startup_stm32f103xb_gcc.s
C_SOURCES := $(OWNED_SOURCES) $(VENDOR_SOURCES)

OWNED_OBJECTS := $(addprefix $(BUILD_DIR)/,$(OWNED_SOURCES:.c=.o))
VENDOR_OBJECTS := $(addprefix $(BUILD_DIR)/,$(VENDOR_SOURCES:.c=.o))
ASM_OBJECTS := $(addprefix $(BUILD_DIR)/,$(ASM_SOURCES:.s=.o))
OBJECTS := $(OWNED_OBJECTS) $(VENDOR_OBJECTS) $(ASM_OBJECTS)
DEPS := $(OBJECTS:.o=.d)

CPU_FLAGS := -mcpu=cortex-m3 -mthumb -mfloat-abi=soft
CPPFLAGS := \
	-DUSE_HAL_DRIVER \
	-DSTM32F103xB \
	-ICore/Inc \
	-IAlgo \
	-IApp \
	-IBSP \
	-IDrivers_Custom/mpu6050 \
	-IDrivers_Custom/nrf24l01 \
	-IThirdParty/invensense \
	-IDrivers/STM32F1xx_HAL_Driver/Inc \
	-IDrivers/STM32F1xx_HAL_Driver/Inc/Legacy \
	-IDrivers/CMSIS/Device/ST/STM32F1xx/Include \
	-IDrivers/CMSIS/Include

CFLAGS := $(CPU_FLAGS) -std=c11 -Os -g3 \
	-ffunction-sections -fdata-sections -fno-common \
	-MMD -MP
OWNED_CFLAGS := $(CFLAGS) -Wall -Wextra -Werror
VENDOR_CFLAGS := $(CFLAGS) -w
ASFLAGS := $(CPU_FLAGS) -g3 -MMD -MP

LDSCRIPT := STM32F103C8Tx_FLASH.ld
LDFLAGS := $(CPU_FLAGS) -T$(LDSCRIPT) \
	-specs=nano.specs \
	-Wl,--gc-sections \
	-Wl,-Map=$(BUILD_DIR)/$(TARGET).map,--cref
LDLIBS := -lm

ELF := $(BUILD_DIR)/$(TARGET).elf
BIN := $(BUILD_DIR)/$(TARGET).bin
HEX := $(BUILD_DIR)/$(TARGET).hex

.PHONY: all test check size clean help
all: $(ELF) $(BIN) $(HEX) size

$(ELF): $(OBJECTS) $(LDSCRIPT)
	@mkdir -p $(dir $@)
	$(CC) $(OBJECTS) $(LDFLAGS) $(LDLIBS) -o $@

$(BIN): $(ELF)
	$(OBJCOPY) -O binary $< $@

$(HEX): $(ELF)
	$(OBJCOPY) -O ihex $< $@

$(BUILD_DIR)/%.o: %.c
	@mkdir -p $(dir $@)
	$(CC) $(CPPFLAGS) $(if $(filter $(OWNED_SOURCES),$<),$(OWNED_CFLAGS),$(VENDOR_CFLAGS)) -c $< -o $@

$(BUILD_DIR)/%.o: %.s
	@mkdir -p $(dir $@)
	$(CC) $(CPPFLAGS) $(ASFLAGS) -c $< -o $@

test:
	cmake -S tests -B $(HOST_BUILD_DIR)
	cmake --build $(HOST_BUILD_DIR)
	ctest --test-dir $(HOST_BUILD_DIR) --output-on-failure

check:
	python3 tools/check_project.py

size: $(ELF)
	$(SIZE) $<

clean:
	rm -rf build

help:
	@echo "make        build firmware ELF/BIN/HEX"
	@echo "make test   run host unit tests and baseline replay"
	@echo "make check  verify .ioc, Keil paths, and source parity"
	@echo "make size   print Flash/RAM usage"
	@echo "make clean  remove build/"

-include $(DEPS)
