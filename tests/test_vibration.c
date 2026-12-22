#include <math.h>
#include <string.h>

#include "adxl345.h"
#include "test.h"
#include "vibration.h"

#define TWO_PI 6.28318531f

/* Simulated ADXL345: a register file plus a FIFO that pops on each data burst. */
typedef struct {
    uint8_t reg[64];
    adxl345_sample_t fifo[ADXL345_FIFO_DEPTH];
    uint8_t entries;
    int calls_until_failure; /* negative: never fail */
    uint8_t last_write;
} fake_t;

static bool bus_ok(fake_t *f)
{
    return f->calls_until_failure < 0 || f->calls_until_failure-- > 0;
}

static bool fake_write(void *context, uint8_t reg, uint8_t value)
{
    fake_t *f = context;
    if (!bus_ok(f)) {
        return false;
    }
    f->reg[reg] = value;
    f->last_write = reg;
    return true;
}

static bool fake_read(void *context, uint8_t reg, uint8_t *data, size_t length)
{
    fake_t *f = context;
    if (!bus_ok(f)) {
        return false;
    }
    if (reg == 0x32 && length == 6u && f->entries > 0u) {
        adxl345_sample_t s = f->fifo[0];
        const int16_t axes[3] = {s.x, s.y, s.z};
        for (int i = 0; i < 3; i++) {
            data[2 * i] = (uint8_t)((uint16_t)axes[i] & 0xFFu);
            data[2 * i + 1] = (uint8_t)((uint16_t)axes[i] >> 8);
        }
        f->entries--;
        memmove(&f->fifo[0], &f->fifo[1], f->entries * sizeof(f->fifo[0]));
        return true;
    }
    f->reg[0x39] = f->entries;
    memcpy(data, &f->reg[reg], length);
    return true;
}

static void test_driver(void)
{
    fake_t f = {.calls_until_failure = -1};
    const adxl345_bus_t bus = {fake_write, fake_read, &f};
    adxl345_sample_t s[ADXL345_FIFO_DEPTH];
    uint8_t n;
    bool overrun;

    CHECK(adxl345_init(&bus, ADXL345_400_HZ, ADXL345_4G, 16) == ADXL345_ERR_ID);
    f.reg[0x00] = 0xE5;
    CHECK(adxl345_init(&bus, ADXL345_400_HZ, ADXL345_4G, 0) == ADXL345_ERR_ARG);
    CHECK(adxl345_init(&bus, ADXL345_400_HZ, ADXL345_4G, 32) == ADXL345_ERR_ARG);
    CHECK(adxl345_init(&bus, ADXL345_400_HZ, ADXL345_4G, 16) == ADXL345_OK);
    CHECK(f.reg[0x2C] == 0x0C);    /* 400 Hz */
    CHECK(f.reg[0x31] == 0x09);    /* full resolution, +/-4 g */
    CHECK(f.reg[0x38] == 0x90);    /* stream mode, watermark 16 */
    CHECK(f.reg[0x2E] == 0x02);    /* watermark interrupt */
    CHECK(f.reg[0x2D] == 0x08);    /* measuring... */
    CHECK(f.last_write == 0x2D);   /* ...and only started last */

    f.fifo[0] = (adxl345_sample_t){256, -256, -1};
    f.fifo[1] = (adxl345_sample_t){1023, -1024, 0};
    f.entries = 2;
    CHECK(adxl345_read_fifo(&bus, s, ADXL345_FIFO_DEPTH, &n, &overrun) == ADXL345_OK);
    CHECK(n == 2u && !overrun);
    CHECK(s[0].x == 256 && s[0].y == -256 && s[0].z == -1);
    CHECK(s[1].x == 1023 && s[1].y == -1024 && s[1].z == 0);

    f.entries = 5;
    f.reg[0x30] = 0x01;
    CHECK(adxl345_read_fifo(&bus, s, 3, &n, &overrun) == ADXL345_OK);
    CHECK(n == 3u && f.entries == 2u && overrun);

    /* Fail each bus transaction in turn: init makes 1 read and 9 writes. */
    for (int i = 0; i < 10; i++) {
        f.calls_until_failure = i;
        CHECK(adxl345_init(&bus, ADXL345_400_HZ, ADXL345_4G, 16) == ADXL345_ERR_BUS);
    }
    f.calls_until_failure = 3; /* status reads and one sample succeed */
    CHECK(adxl345_read_fifo(&bus, s, 3, &n, &overrun) == ADXL345_ERR_BUS && n == 1u);
}

static void test_fft(void)
{
    /* Compare with a directly evaluated DFT. */
    float re[16], im[16], xr[16], xi[16], worst = 0;

    for (int i = 0; i < 16; i++) {
        re[i] = xr[i] = (float)((i * 7) % 5) - 2.0f;
        im[i] = xi[i] = (float)((i * 3) % 7) - 3.0f;
    }
    vib_fft(re, im, 16);
    for (int k = 0; k < 16; k++) {
        float sr = 0, si = 0;
        for (int i = 0; i < 16; i++) {
            float a = -TWO_PI * (float)((k * i) % 16) / 16.0f;
            sr += xr[i] * cosf(a) - xi[i] * sinf(a);
            si += xr[i] * sinf(a) + xi[i] * cosf(a);
        }
        worst = fmaxf(worst, fmaxf(fabsf(sr - re[k]), fabsf(si - im[k])));
    }
    CHECK(worst < 1e-3f);
}

static void test_analyze(void)
{
    static float w[VIB_WINDOW];
    const float tones[] = {12.5f, 50.0f, 73.3f, 151.0f}; /* on and between bins */
    vib_result_t r;

    for (unsigned t = 0; t < 4u; t++) {
        for (unsigned i = 0; i < VIB_WINDOW; i++) { /* 0.5 g tone on 1 g of gravity */
            w[i] = 1.0f + 0.5f * sinf(TWO_PI * tones[t] * (float)i / 400.0f);
        }
        vib_analyze(w, 400.0f, &r);
        CHECK(fabsf(r.peak_hz - tones[t]) < 0.2f);
        CHECK(fabsf(r.rms_g - 0.3536f) < 0.01f);
        CHECK(r.peak_g > 0.42f && r.peak_g < 0.51f); /* Hann loses up to 15 % between bins */
    }

    for (unsigned i = 0; i < VIB_WINDOW; i++) {
        w[i] = 1.0f;
    }
    vib_analyze(w, 400.0f, &r); /* silence must not produce NaN */
    CHECK(r.rms_g == 0.0f && r.peak_g == 0.0f && r.peak_hz == r.peak_hz);
}

static void test_detector(void)
{
    vib_detector_t d;

    vib_detector_init(&d);
    for (unsigned i = 0; i < VIB_LEARN_WINDOWS; i++) {
        CHECK(!vib_detector_update(&d, i % 2u ? 0.051f : 0.049f));
    }
    CHECK(fabsf(d.threshold_g - 0.07f) < 1e-4f); /* quiet machine: minimum margin applies */

    CHECK(!vib_detector_update(&d, 0.3f)); /* a short knock is ignored */
    CHECK(!vib_detector_update(&d, 0.3f));
    CHECK(!vib_detector_update(&d, 0.05f));

    CHECK(!vib_detector_update(&d, 0.3f));
    CHECK(!vib_detector_update(&d, 0.3f));
    CHECK(vib_detector_update(&d, 0.3f)); /* sustained: alarm */

    CHECK(vib_detector_update(&d, 0.05f));
    CHECK(vib_detector_update(&d, 0.05f));
    CHECK(!vib_detector_update(&d, 0.05f)); /* sustained quiet: clears */

    vib_detector_init(&d);
    for (unsigned i = 0; i < VIB_LEARN_WINDOWS; i++) {
        vib_detector_update(&d, i % 2u ? 0.12f : 0.08f);
    }
    CHECK(fabsf(d.threshold_g - 0.1826f) < 1e-3f); /* noisy machine: 4 sigma applies */
}

int main(void)
{
    test_driver();
    test_fft();
    test_analyze();
    test_detector();
    return REPORT();
}
