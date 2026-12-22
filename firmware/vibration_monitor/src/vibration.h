/* Turns windows of acceleration into RMS, dominant frequency and an alarm. */
#ifndef VIBRATION_H
#define VIBRATION_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define VIB_WINDOW 256u        /* samples per window, a power of two */
#define VIB_LEARN_WINDOWS 16u  /* windows used to learn what normal looks like */
#define VIB_CONFIRM_WINDOWS 3u /* consecutive windows needed to change the alarm */
#define VIB_SIGMA 4.0f         /* alarm threshold in standard deviations */
#define VIB_MIN_MARGIN_G 0.02f /* smallest rise over normal that can alarm */

typedef struct {
    float rms_g;   /* vibration level with gravity and offset removed */
    float peak_hz; /* strongest frequency */
    float peak_g;  /* its approximate amplitude */
} vib_result_t;

typedef struct {
    uint16_t learned;
    float mean, m2;
    float threshold_g;
    uint8_t streak;
    bool alarm;
} vib_detector_t;

/* In-place radix-2 FFT. n must be a power of two. */
void vib_fft(float *re, float *im, uint16_t n);

/* Overwrites samples, which it uses as working memory. */
void vib_analyze(float samples[VIB_WINDOW], float sample_rate_hz, vib_result_t *result);

void vib_detector_init(vib_detector_t *detector);
bool vib_detector_update(vib_detector_t *detector, float rms_g); /* returns the alarm state */

#ifdef __cplusplus
}
#endif
#endif
