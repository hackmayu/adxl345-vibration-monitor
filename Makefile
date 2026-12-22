SKETCH = firmware/vibration_monitor
CFLAGS = -std=c99 -Wall -Wextra -Werror -O1 -I$(SKETCH)/src
FQBN = esp32:esp32:esp32
PORT = /dev/ttyUSB0

.PHONY: test firmware flash clean

test:
	@mkdir -p build
	$(CC) $(CFLAGS) -fsanitize=address,undefined $(SKETCH)/src/*.c tests/test_vibration.c -lm -o build/test
	./build/test

firmware:
	arduino-cli compile --fqbn $(FQBN) --warnings all $(SKETCH)

flash: firmware
	arduino-cli upload --fqbn $(FQBN) -p $(PORT) $(SKETCH)

clean:
	rm -rf build
