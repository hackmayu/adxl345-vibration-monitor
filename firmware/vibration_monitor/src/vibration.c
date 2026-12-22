#include "vibration.h"

#include <math.h>
#include <string.h>

#define PI_F 3.14159265f

void vib_fft(float *re, float *im, uint16_t n)
{
    /* Bit-reversal permutation. */
    for (uint16_t i = 1, j = 0; i < n; i++) {
        uint16_t bit = n >> 1;

        for (; j & bit; bit >>= 1) {
            j ^= bit;
        }
        j ^= bit;
        if (i < j) {
            float t = re[i];
            re[i] = re[j];
            re[j] = t;
            t = im[i];
            im[i] = im[j];
            im[j] = t;
        }
    }

    for (uint16_t half = 1; half < n; half <<= 1) {
        for (uint16_t k = 0; k < half; k++) {
            float angle = -PI_F * (float)k / (float)half;
            float wr = cosf(angle), wi = sinf(angle);

            for (uint16_t a = k; a < n; a = (uint16_t)(a + 2u * half)) {
                uint16_t b = (uint16_t)(a + half);
                float tr = re[b] * wr - im[b] * wi;
                float ti = re[b] * wi + im[b] * wr;

                re[b] = re[a] - tr;
                im[b] = im[a] - ti;
                re[a] += tr;
                im[a] += ti;
            }
        }
    }
}

void vib_analyze(float samples[VIB_WINDOW], float sample_rate_hz, vib_result_t *result)
{
    static float im[VIB_WINDOW]; /* static: too large for a small task stack */
    float mean = 0, energy = 0;

    for (uint16_t i = 0; i < VIB_WINDOW; i++) {
        mean += samples[i];
    }
    mean /= (float)VIB_WINDOW;

    for (uint16_t i = 0; i < VIB_WINDOW; i++) {
        float v = samples[i] - mean;
        float hann = 0.5f - 0.5f * cosf(2.0f * PI_F * (float)i / (float)VIB_WINDOW);

        energy += v * v;
        samples[i] = v * hann;
    }
    memset(im, 0, sizeof(im));
    vib_fft(samples, im, VIB_WINDOW);

    /* Magnitudes of the bins below Nyquist; reuse samples[] to hold them. */
    uint16_t best = 1;
    for (uint16_t i = 0; i < VIB_WINDOW / 2u; i++) {
        samples[i] = sqrtf(samples[i] * samples[i] + im[i] * im[i]);
        if (i > 1u && samples[i] > samples[best]) {
            best = i;
        }
    }

    /* Hann-window interpolation finds the frequency between two bins. */
    float offset = 0;
    if (best < VIB_WINDOW / 2u - 1u && samples[best] > 0.0f) {
        bool right = samples[best + 1u] > samples[best - 1u];
        float ratio = (right ? samples[best + 1u] : samples[best - 1u]) / samples[best];

        offset = (2.0f * ratio - 1.0f) / (ratio + 1.0f);
        if (offset < 0.0f) {
            offset = 0.0f;
        }
        if (!right) {
            offset = -offset;
        }
    }

    result->rms_g = sqrtf(energy / (float)VIB_WINDOW);
    result->peak_hz = ((float)best + offset) * sample_rate_hz / (float)VIB_WINDOW;
    /* 2/N for a one-sided spectrum, divided by the Hann window's mean of 0.5. */
    result->peak_g = samples[best] * 4.0f / (float)VIB_WINDOW;
}

void vib_detector_init(vib_detector_t *detector)
{
    memset(detector, 0, sizeof(*detector));
}

bool vib_detector_update(vib_detector_t *d, float rms_g)
{
    if (d->learned < VIB_LEARN_WINDOWS) {
        /* Welford's running mean and variance: no history buffer needed. */
        float delta = rms_g - d->mean;

        d->learned++;
        d->mean += delta / (float)d->learned;
        d->m2 += delta * (rms_g - d->mean);
        if (d->learned == VIB_LEARN_WINDOWS) {
            float margin = VIB_SIGMA * sqrtf(d->m2 / (float)(VIB_LEARN_WINDOWS - 1u));

            d->threshold_g = d->mean + (margin > VIB_MIN_MARGIN_G ? margin : VIB_MIN_MARGIN_G);
        }
        return false;
    }

    /* Change state only after several windows in a row disagree with it. */
    if ((rms_g > d->threshold_g) != d->alarm) {
        if (++d->streak >= VIB_CONFIRM_WINDOWS) {
            d->alarm = !d->alarm;
            d->streak = 0;
        }
    } else {
        d->streak = 0;
    }
    return d->alarm;
}
