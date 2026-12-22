/* ADXL345 accelerometer driver. Bus access is injected, so it runs on any MCU or on a PC. */
#ifndef ADXL345_H
#define ADXL345_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ADXL345_I2C_ADDRESS 0x53u /* SDO/ALT ADDRESS pin tied low */
#define ADXL345_FIFO_DEPTH 32u
#define ADXL345_G_PER_LSB (1.0f / 256.0f) /* full-resolution mode, every range */

typedef enum {
    ADXL345_OK = 0,
    ADXL345_ERR_BUS,
    ADXL345_ERR_ID,
    ADXL345_ERR_ARG
} adxl345_status_t;

typedef enum { /* BW_RATE codes */
    ADXL345_100_HZ = 0x0A,
    ADXL345_200_HZ = 0x0B,
    ADXL345_400_HZ = 0x0C,
    ADXL345_800_HZ = 0x0D
} adxl345_rate_t;

typedef enum { /* DATA_FORMAT range bits */
    ADXL345_2G = 0,
    ADXL345_4G = 1,
    ADXL345_8G = 2,
    ADXL345_16G = 3
} adxl345_range_t;

typedef struct {
    int16_t x, y, z;
} adxl345_sample_t;

typedef struct {
    bool (*write)(void *context, uint8_t reg, uint8_t value);
    bool (*read)(void *context, uint8_t reg, uint8_t *data, size_t length);
    void *context;
} adxl345_bus_t;

/* Checks the device ID, then starts FIFO stream mode with the watermark on INT1. */
adxl345_status_t adxl345_init(const adxl345_bus_t *bus, adxl345_rate_t rate,
                              adxl345_range_t range, uint8_t watermark);

/* Drains up to max samples. *overrun is set if the sensor discarded data. */
adxl345_status_t adxl345_read_fifo(const adxl345_bus_t *bus, adxl345_sample_t *samples,
                                   uint8_t max, uint8_t *count, bool *overrun);

#ifdef __cplusplus
}
#endif
#endif
