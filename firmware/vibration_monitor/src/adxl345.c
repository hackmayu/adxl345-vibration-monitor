#include "adxl345.h"

#define REG_DEVID 0x00u
#define REG_BW_RATE 0x2Cu
#define REG_POWER_CTL 0x2Du
#define REG_INT_ENABLE 0x2Eu
#define REG_INT_MAP 0x2Fu
#define REG_INT_SOURCE 0x30u
#define REG_DATA_FORMAT 0x31u
#define REG_DATAX0 0x32u
#define REG_FIFO_CTL 0x38u
#define REG_FIFO_STATUS 0x39u

#define DEVID_VALUE 0xE5u
#define POWER_MEASURE 0x08u
#define FORMAT_FULL_RES 0x08u
#define FIFO_STREAM 0x80u
#define FIFO_ENTRIES_MASK 0x3Fu
#define INT_WATERMARK 0x02u
#define INT_OVERRUN 0x01u

adxl345_status_t adxl345_init(const adxl345_bus_t *bus, adxl345_rate_t rate,
                              adxl345_range_t range, uint8_t watermark)
{
    uint8_t id = 0;

    if (watermark == 0u || watermark >= ADXL345_FIFO_DEPTH) {
        return ADXL345_ERR_ARG;
    }
    if (!bus->read(bus->context, REG_DEVID, &id, 1)) {
        return ADXL345_ERR_BUS;
    }
    if (id != DEVID_VALUE) {
        return ADXL345_ERR_ID;
    }

    /* Configure in standby with interrupts off; start measuring last. */
    const uint8_t setup[][2] = {
        {REG_POWER_CTL, 0},
        {REG_INT_ENABLE, 0},
        {REG_FIFO_CTL, 0}, /* bypass mode empties the FIFO */
        {REG_BW_RATE, (uint8_t)rate},
        {REG_DATA_FORMAT, (uint8_t)(FORMAT_FULL_RES | (uint8_t)range)},
        {REG_FIFO_CTL, (uint8_t)(FIFO_STREAM | watermark)},
        {REG_INT_MAP, 0}, /* everything on INT1 */
        {REG_INT_ENABLE, INT_WATERMARK},
        {REG_POWER_CTL, POWER_MEASURE},
    };

    for (size_t i = 0; i < sizeof(setup) / sizeof(setup[0]); i++) {
        if (!bus->write(bus->context, setup[i][0], setup[i][1])) {
            return ADXL345_ERR_BUS;
        }
    }
    return ADXL345_OK;
}

static int16_t join(uint8_t low, uint8_t high)
{
    return (int16_t)(uint16_t)(low | ((uint16_t)high << 8));
}

adxl345_status_t adxl345_read_fifo(const adxl345_bus_t *bus, adxl345_sample_t *samples,
                                   uint8_t max, uint8_t *count, bool *overrun)
{
    uint8_t source, entries, raw[6];

    *count = 0;
    *overrun = false;

    /* Overrun clears when data is read, so look at it first. */
    if (!bus->read(bus->context, REG_INT_SOURCE, &source, 1) ||
        !bus->read(bus->context, REG_FIFO_STATUS, &entries, 1)) {
        return ADXL345_ERR_BUS;
    }
    *overrun = (source & INT_OVERRUN) != 0u;
    entries &= FIFO_ENTRIES_MASK;
    if (entries > max) {
        entries = max;
    }

    for (uint8_t i = 0; i < entries; i++) {
        /* One 6-byte burst per sample: each burst pops exactly one FIFO entry. */
        if (!bus->read(bus->context, REG_DATAX0, raw, sizeof(raw))) {
            return ADXL345_ERR_BUS;
        }
        samples[i].x = join(raw[0], raw[1]);
        samples[i].y = join(raw[2], raw[3]);
        samples[i].z = join(raw[4], raw[5]);
        (*count)++;
    }
    return ADXL345_OK;
}
