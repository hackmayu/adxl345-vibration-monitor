/*
 * ESP32 vibration monitor.
 *
 *   INT1 interrupt -> sampling task (reads the sensor FIFO over I2C)
 *                  -> queue of full windows
 *                  -> analysis task (RMS, FFT, alarm) -> serial and LED
 *
 * Wiring: SDA 21, SCL 22, INT1 27, CS to 3.3 V, SDO to GND.
 */
#include <Wire.h>

#include "src/adxl345.h"
#include "src/vibration.h"

static const int PIN_SDA = 21, PIN_SCL = 22, PIN_INT1 = 27, PIN_LED = 2;
static const float SAMPLE_RATE_HZ = 400.0f;
static const uint8_t WATERMARK = 16; /* interrupt every 40 ms */

typedef struct {
    float z_g[VIB_WINDOW];
} window_t;

static window_t windows[3];
static QueueHandle_t free_windows, full_windows; /* carry window_t pointers, not copies */
static TaskHandle_t sampling_task;
static volatile uint32_t lost_data;

static bool bus_write(void *, uint8_t reg, uint8_t value)
{
    Wire.beginTransmission(ADXL345_I2C_ADDRESS);
    Wire.write(reg);
    Wire.write(value);
    return Wire.endTransmission() == 0;
}

static bool bus_read(void *, uint8_t reg, uint8_t *data, size_t length)
{
    Wire.beginTransmission(ADXL345_I2C_ADDRESS);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) { /* repeated start */
        return false;
    }
    if (Wire.requestFrom((uint8_t)ADXL345_I2C_ADDRESS, length) != length) {
        return false;
    }
    return Wire.readBytes(data, length) == length;
}

static const adxl345_bus_t bus = {bus_write, bus_read, NULL};

static void IRAM_ATTR on_watermark()
{
    BaseType_t woken = pdFALSE;
    vTaskNotifyGiveFromISR(sampling_task, &woken);
    portYIELD_FROM_ISR(woken);
}

static void sampling(void *)
{
    adxl345_sample_t samples[ADXL345_FIFO_DEPTH];
    window_t *window = NULL;
    uint16_t filled = 0;

    while (adxl345_init(&bus, ADXL345_400_HZ, ADXL345_4G, WATERMARK) != ADXL345_OK) {
        Serial.println("ADXL345 not found, check wiring");
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
    attachInterrupt(digitalPinToInterrupt(PIN_INT1), on_watermark, RISING);

    for (;;) {
        uint8_t count;
        bool overrun;

        /* The timeout recovers if an edge was missed while INT1 stayed high. */
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(60));
        if (adxl345_read_fifo(&bus, samples, ADXL345_FIFO_DEPTH, &count, &overrun) != ADXL345_OK) {
            overrun = true;
            count = 0;
        }
        if (overrun) { /* a gap would corrupt the spectrum: restart the window */
            lost_data = lost_data + 1;
            filled = 0;
            continue;
        }
        for (uint8_t i = 0; i < count; i++) {
            if (window == NULL && xQueueReceive(free_windows, &window, 0) != pdTRUE) {
                lost_data = lost_data + 1;
                break; /* analysis is behind: drop this batch, never block sampling */
            }
            window->z_g[filled++] = samples[i].z * ADXL345_G_PER_LSB;
            if (filled == VIB_WINDOW) {
                xQueueSend(full_windows, &window, 0);
                window = NULL;
                filled = 0;
            }
        }
    }
}

static void analysis(void *)
{
    vib_detector_t detector;
    window_t *window;

    vib_detector_init(&detector);
    for (;;) {
        vib_result_t result;

        xQueueReceive(full_windows, &window, portMAX_DELAY);
        vib_analyze(window->z_g, SAMPLE_RATE_HZ, &result);
        xQueueSend(free_windows, &window, 0);

        bool alarm = vib_detector_update(&detector, result.rms_g);
        digitalWrite(PIN_LED, alarm ? HIGH : LOW);
        Serial.printf("rms_g=%.4f peak_hz=%.1f peak_g=%.4f alarm=%d lost=%lu\n", result.rms_g,
                      result.peak_hz, result.peak_g, alarm, (unsigned long)lost_data);
    }
}

void setup()
{
    Serial.begin(115200);
    pinMode(PIN_LED, OUTPUT);
    pinMode(PIN_INT1, INPUT);
    Wire.begin(PIN_SDA, PIN_SCL, 400000);

    free_windows = xQueueCreate(3, sizeof(window_t *));
    full_windows = xQueueCreate(3, sizeof(window_t *));
    for (window_t &w : windows) {
        window_t *p = &w;
        xQueueSend(free_windows, &p, 0);
    }
    xTaskCreatePinnedToCore(analysis, "analysis", 4096, NULL, 1, NULL, 1);
    xTaskCreatePinnedToCore(sampling, "sampling", 4096, NULL, 3, &sampling_task, 1);
}

void loop()
{
    vTaskDelete(NULL); /* all work happens in the two tasks */
}
