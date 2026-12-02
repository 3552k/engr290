# ENGR 290 hovercraft firmware (ATmega328P / Arduino Nano, 16 MHz)
#   make          build build/hovercraft.hex
#   make upload   build and flash over USB
#   make monitor  show the debug output (9600 baud) and send keys, Ctrl+C to exit
#   make clean
#
#   make upload-servo-test   flash servo_test.c (move the servo by keyboard)
#   make upload-top-us-test  flash top_us_test.c (print top sensor distances)
#   make upload-fan-test     flash fan_test.c (drive the fans by keyboard)
#
# Arduino-library version (arduino_code/hovercraft, servo_test, fan_test, top_us_test):
#   make arduino                         build arduino_code/hovercraft with arduino-cli
#   make upload-arduino                  build and flash arduino_code/hovercraft
#   make upload-arduino SKETCH=fan_test  same for a test sketch
#   (or open the sketch folder in the Arduino IDE: board "Arduino Nano",
#    processor "ATmega328P (Old Bootloader)")

MCU     := atmega328p
F_CPU   := 16000000UL
TARGET  := build/hovercraft
SOURCES := main.c imu.c

# Use avr-gcc/avrdude from PATH, or else the copies the Arduino IDE installed.
AVR_DIR  := $(firstword $(wildcard $(HOME)/.arduino15/packages/arduino/tools/avr-gcc/*/bin))
AVR_CC   := $(or $(shell command -v avr-gcc),$(AVR_DIR)/avr-gcc)
OBJCOPY  := $(or $(shell command -v avr-objcopy),$(AVR_DIR)/avr-objcopy)
SIZE     := $(or $(shell command -v avr-size),$(AVR_DIR)/avr-size)
DUDE_DIR := $(firstword $(wildcard $(HOME)/.arduino15/packages/arduino/tools/avrdude/6.3.0-arduino*))
AVRDUDE  := $(or $(shell command -v avrdude),$(DUDE_DIR)/bin/avrdude)
DUDE_CONFIG := $(if $(shell command -v avrdude),,-C $(DUDE_DIR)/etc/avrdude.conf)

PORT ?= $(or $(firstword $(wildcard /dev/ttyUSB* /dev/ttyACM*)),/dev/ttyUSB0)
# 57600 = old Nano bootloader; use BAUD=115200 for the new one
BAUD ?= 57600
# matches uart_init() in main.c
MONITOR_BAUD := 9600

OBJECTS := $(SOURCES:%.c=build/%.o)
CFLAGS  := -std=c11 -Os -Wall -Wextra -mmcu=$(MCU) -DF_CPU=$(F_CPU) \
           -ffunction-sections -fdata-sections -MMD -MP
LDFLAGS := -mmcu=$(MCU) -Wl,--gc-sections

.PHONY: all upload monitor clean arduino upload-arduino servo-test upload-servo-test top-us-test upload-top-us-test fan-test upload-fan-test

all: $(TARGET).hex
	$(SIZE) -C --mcu=$(MCU) $(TARGET).elf

build:
	mkdir -p build

build/%.o: %.c | build
	$(AVR_CC) $(CFLAGS) -c $< -o $@

$(TARGET).elf: $(OBJECTS)
	$(AVR_CC) $(LDFLAGS) $^ -lm -o $@

$(TARGET).hex: $(TARGET).elf
	$(OBJCOPY) -O ihex -R .eeprom $< $@

upload: all
	$(AVRDUDE) $(DUDE_CONFIG) -p $(MCU) -c arduino -P $(PORT) -b $(BAUD) -D -U flash:w:$(TARGET).hex:i

servo-test:
	$(MAKE) TARGET=build/servo_test SOURCES=servo_test.c all

upload-servo-test:
	$(MAKE) TARGET=build/servo_test SOURCES=servo_test.c upload

top-us-test:
	$(MAKE) TARGET=build/top_us_test SOURCES=top_us_test.c all

upload-top-us-test:
	$(MAKE) TARGET=build/top_us_test SOURCES=top_us_test.c upload

fan-test:
	$(MAKE) TARGET=build/fan_test SOURCES=fan_test.c all

upload-fan-test:
	$(MAKE) TARGET=build/fan_test SOURCES=fan_test.c upload

# Shows the board's output and sends each key you press. Ctrl+C exits and
# restores the terminal settings.
monitor:
	@test -c "$(PORT)" || { echo "No serial device at $(PORT). Try PORT=/dev/ttyUSB0"; exit 1; }
	@stty -F "$(PORT)" $(MONITOR_BAUD) raw -echo -ixon -ixoff -crtscts
	@echo "Connected to $(PORT) at $(MONITOR_BAUD) baud. Ctrl+C to exit."
	@settings=$$(stty -g); \
	cat "$(PORT)" & reader=$$!; \
	trap 'kill $$reader 2>/dev/null; stty "$$settings"' EXIT; \
	trap 'exit 0' INT TERM; \
	stty -icanon -echo; \
	cat > "$(PORT)"

# ---- Arduino-library version ----
ARDUINO_CLI ?= $(or $(shell command -v arduino-cli),/opt/arduino-ide/resources/app/lib/backend/resources/arduino-cli)
ARDUINO_CFG := $(if $(wildcard $(HOME)/.arduinoIDE/arduino-cli.yaml),--config-file $(HOME)/.arduinoIDE/arduino-cli.yaml)
SKETCH ?= hovercraft
SKETCH_DIR := arduino_code/$(SKETCH)
# BAUD=57600 = old Nano bootloader, BAUD=115200 = new one (same switch as above)
FQBN ?= arduino:avr:nano:cpu=$(if $(filter 115200,$(BAUD)),atmega328,atmega328old)

arduino:
	$(ARDUINO_CLI) $(ARDUINO_CFG) compile --fqbn $(FQBN) --build-path build/arduino/$(SKETCH) $(SKETCH_DIR)

upload-arduino: arduino
	$(ARDUINO_CLI) $(ARDUINO_CFG) upload --fqbn $(FQBN) -p $(PORT) --input-dir build/arduino/$(SKETCH) $(SKETCH_DIR)

clean:
	$(RM) -r build

-include $(OBJECTS:.o=.d)
