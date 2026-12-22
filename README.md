# 📳 ADXL345 Vibration Monitor

[![CI](https://github.com/hackmayu/adxl345-vibration-monitor/actions/workflows/ci.yml/badge.svg)](https://github.com/hackmayu/adxl345-vibration-monitor/actions/workflows/ci.yml)
![Language](https://img.shields.io/badge/language-C%20%2F%20C%2B%2B-blue)
![MCU](https://img.shields.io/badge/MCU-ESP32-green)
![RTOS](https://img.shields.io/badge/RTOS-FreeRTOS-orange)

ESP32 firmware that listens to a machine's vibration through an Analog Devices ADXL345 accelerometer. It learns what normal looks like, then raises an alarm when the vibration rises above it.

Each line of the serial log covers one window of 0.64 seconds (example values):

```text
rms_g=0.0712 peak_hz=50.0 peak_g=0.1003 alarm=0 lost=0
```

**Contents:** [Features](#-features) · [Architecture](#%EF%B8%8F-architecture) · [Signal processing](#-signal-processing) · [Alarm](#-alarm) · [Key design decisions](#-key-design-decisions) · [Wiring](#-wiring) · [Build and run](#-build-and-run) · [Testing](#-testing) · [Limits and status](#-limits-and-status)

## ✨ Features

- Own C driver for the ADXL345, using its FIFO and watermark interrupt
- Two FreeRTOS tasks, so slow analysis never blocks sampling
- 256-point FFT written from scratch, with interpolation between bins
- Alarm level learned from the machine itself
- Lost data is counted and never analysed
- Driver and analysis are tested on a PC with a simulated sensor

## 🏗️ Architecture

### System overview

```mermaid
flowchart TB
    M["Vibrating<br/>machine"] --> S

    subgraph SENSOR["ADXL345"]
        S["Accelerometer<br/>400 samples/s"] --> F[("FIFO<br/>32 samples")]
    end

    subgraph ESP["ESP32 with FreeRTOS"]
        I["INT1 interrupt"]
        T1["Sampling task<br/>priority 3"]
        Q[("Queue of<br/>full windows")]
        T2["Analysis task<br/>priority 1"]
    end

    F -->|16 samples ready| I
    I -->|notify| T1
    F -->|I2C, 400 kHz| T1
    T1 --> Q --> T2
    T2 --> LOG["Serial log"]
    T2 --> LED["Alarm LED"]
```

### Software layers

```mermaid
flowchart TB
    INO["vibration_monitor.ino<br/>tasks, queues, interrupt, I2C functions"]
    DRV["adxl345.c<br/>sensor driver"]
    VIB["vibration.c<br/>RMS, FFT, alarm"]
    HW["ESP32 I2C"]
    SIM["Simulated sensor<br/>tests/test_vibration.c"]

    INO --> DRV
    INO --> VIB
    DRV -->|on the ESP32| HW
    DRV -->|in tests| SIM
```

The driver reaches the bus through two function pointers, `read` and `write`. The same driver code therefore runs on the ESP32 and in the PC tests.

### One window, step by step

```mermaid
sequenceDiagram
    participant A as ADXL345
    participant I as Interrupt
    participant S as Sampling task
    participant N as Analysis task

    loop 16 times, every 40 ms
        A->>I: INT1 goes high (16 samples waiting)
        I->>S: task notification
        S->>A: read the FIFO over I2C
        A-->>S: x, y, z samples
    end
    S->>N: pointer to 256 samples
    N->>N: RMS, FFT, alarm check
    N-->>S: window returned for reuse
    Note over N: prints one log line
```

### Moving windows without copying

Three windows of 256 samples circulate between two queues. Only pointers move, never the samples.

```mermaid
flowchart LR
    FREE[("free_windows")] -->|take an empty one| S["Sampling task"]
    S -->|filled| FULL[("full_windows")]
    FULL --> A["Analysis task"]
    A -->|finished| FREE
```

### Project layout

```text
adxl345-vibration-monitor/
├── firmware/vibration_monitor/
│   ├── vibration_monitor.ino   tasks, queues, interrupt
│   └── src/
│       ├── adxl345.c/.h        sensor driver
│       └── vibration.c/.h      signal processing and alarm
├── tests/
│   ├── test.h                  minimal test macros
│   └── test_vibration.c        simulated sensor and unit tests
├── .github/workflows/ci.yml    runs the tests on every push
└── Makefile
```

## 📈 Signal processing

```mermaid
flowchart TB
    A["256 samples<br/>Z axis"] --> B["Remove the mean<br/>(gravity)"]
    B --> C["RMS<br/>vibration level"]
    B --> D["Hann window"]
    D --> E["256-point FFT"]
    E --> G["Strongest bin"]
    G --> H["Interpolate<br/>between bins"]
    H --> P["Peak frequency"]
```

| Setting | Value | Why |
|---|---|---|
| Sample rate | 400 Hz | Sees vibration up to 200 Hz |
| Window | 256 samples, 0.64 s | A power of two, as the FFT needs |
| Bin spacing | 1.56 Hz | 400 ÷ 256; interpolation then finds peaks between bins |
| Hann window | | Reduces leakage from tones that don't fit the window exactly |

## 🚨 Alarm

```mermaid
stateDiagram-v2
    [*] --> Learning
    Learning --> Normal: 16 windows (about 10 s)
    Normal --> Alarm: 3 windows in a row above the threshold
    Alarm --> Normal: 3 windows in a row at or below it
```

While learning, the monitor measures the mean and spread of the RMS level. Then:

```text
threshold = mean + max(4 × standard deviation, 0.02 g)
```

The 0.02 g minimum stops a very steady machine from triggering on tiny changes. Needing three windows in a row stops a single bump from doing so.

## 🧠 Key design decisions

| Decision | Reason |
|---|---|
| Use the sensor's FIFO | The ESP32 wakes once per 16 samples instead of for every sample |
| The interrupt only notifies a task | I2C is too slow to use inside an interrupt handler |
| Sampling has the higher priority | The FIFO must be emptied before it overflows; analysis can wait |
| Discard a window after an overrun | A gap in the samples would corrupt the spectrum |
| Wait at most 60 ms for the interrupt | Recovers if an edge was missed while INT1 stayed high |
| Running mean and variance (Welford) | Learns the baseline without storing past values |

## 🔌 Wiring

| ADXL345 | ESP32 |
|---|---|
| VCC, CS | 3.3 V |
| GND, SDO | GND |
| SDA | GPIO 21 |
| SCL | GPIO 22 |
| INT1 | GPIO 27 |

The alarm LED is on GPIO 2. CS high selects I2C, and SDO low selects address `0x53`.

## 🔧 Build and run

You need an ESP32 board, an ADXL345 module and `arduino-cli` with the esp32 core.

```sh
make firmware                   # compile
make flash PORT=/dev/ttyUSB0    # upload
```

1. Fix the sensor firmly to the machine.
2. Open a serial terminal at **115200 baud**.
3. Keep the machine running normally for the first 10 seconds while the monitor learns.

| Log field | Meaning |
|---|---|
| `rms_g` | Overall vibration level, in g |
| `peak_hz` | Strongest frequency |
| `peak_g` | Approximate amplitude at that frequency |
| `alarm` | 1 while the alarm is on |
| `lost` | Number of times data was lost |

## ✅ Testing

```sh
make test
```

The tests run on a PC with no hardware. They use a simulated ADXL345 to check the driver, and generated signals to check the FFT, frequency accuracy and alarm. Frequency error is under 0.2 Hz on the test tones. GitHub Actions runs them on every push.

## 📌 Limits and status

- Only the Z axis is analysed, up to 200 Hz.
- The baseline is relearned at every power-up.
- The unit tests pass and the firmware compiles for the ESP32. **It has not been run on a board with a sensor yet.**
