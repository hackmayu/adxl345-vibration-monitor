# ADXL345 vibration monitor

ESP32 firmware that samples an Analog Devices ADXL345 accelerometer, logs the vibration level and dominant frequency over serial, and raises an alarm when vibration rises above what it learned as normal.

## How it works

```text
ADXL345 FIFO -> INT1 interrupt -> sampling task -> queue -> analysis task -> serial log, LED
                                  (I2C, 400 Hz)            (RMS, FFT, alarm)
```

- **Driver** (`src/adxl345.c`): C driver that uses the sensor's FIFO and watermark interrupt, so the ESP32 wakes once per 16 samples. Bus functions are passed in, which lets the tests use a simulated sensor.
- **Tasks** (`vibration_monitor.ino`): the interrupt only notifies the FreeRTOS sampling task. Full windows go to a lower-priority analysis task as pointers, so slow analysis never blocks sampling. Lost data is counted and the affected window is discarded.
- **Analysis** (`src/vibration.c`): removes gravity, applies a Hann window and runs a 256-point FFT. Bins are 1.56 Hz apart, and interpolation finds peaks between them.
- **Alarm**: learns the mean and spread of the first 16 windows (about 10 s), then needs three windows in a row over the threshold to trigger, and three below it to clear.

## Wiring

| ADXL345 | ESP32 |
|---|---|
| VCC, CS | 3.3 V |
| GND, SDO | GND |
| SDA | GPIO 21 |
| SCL | GPIO 22 |
| INT1 | GPIO 27 |

## Build

```sh
make test       # unit tests on a PC
make firmware   # needs arduino-cli with the esp32 core
make flash PORT=/dev/ttyUSB0
```

Keep the machine running normally for the first 10 seconds while the monitor learns its baseline.

## Limits

- Only the Z axis is analysed, up to 200 Hz.
- The baseline is relearned at every power-up.

## Status

The unit tests pass, with frequency error under 0.2 Hz on simulated tones, and the firmware compiles for the ESP32. It has not been run on a board with a sensor yet.
