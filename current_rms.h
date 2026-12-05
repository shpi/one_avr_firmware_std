#ifndef SHPI_CURRENT_RMS_H
#define SHPI_CURRENT_RMS_H

#include <stdint.h>

#define CURRENT_RMS_SAMPLES 400U
#define CURRENT_RMS_VALID 1U
#define CURRENT_RMS_FAULT 2U
#define CURRENT_RMS_INVALID UINT16_MAX

/* 400 * 1023^2 fits uint32_t; no sample buffer is needed. */
struct current_rms_accumulator {
    uint32_t sum;
    uint32_t squares;
    uint16_t count;
    uint8_t clipped;
};

static inline void current_rms_reset(volatile struct current_rms_accumulator *window)
{
    window->sum = 0;
    window->squares = 0;
    window->count = 0;
    window->clipped = 0;
}

static inline void current_rms_add(volatile struct current_rms_accumulator *window,
                                   uint16_t sample)
{
    if (window->count >= CURRENT_RMS_SAMPLES) return;
    if (sample == 0 || sample >= 1023) window->clipped = 1;
    if (sample > 1023) sample = 1023;
    window->sum += sample;
    window->squares += (uint32_t)sample * sample;
    window->count++;
}

static inline uint16_t current_rms_sqrt(uint32_t value)
{
    uint32_t result = 0, bit = 1UL << 30;
    while (bit > value) bit >>= 2;
    while (bit) {
        if (value >= result + bit) {
            value -= result + bit;
            result = (result >> 1) + bit;
        } else {
            result >>= 1;
        }
        bit >>= 2;
    }
    return (uint16_t)result;
}

/* Run only in main, after ADC interrupts have stopped writing this window.
 * sqrt(E[x^2] - E[x]^2) removes the sensor's DC bias without a sine assumption.
 * Integer output is rounded down; both products need 64 bits before dividing.
 */
static inline uint16_t current_rms_result(const volatile struct current_rms_accumulator *window)
{
    if (window->count != CURRENT_RMS_SAMPLES || window->clipped)
        return CURRENT_RMS_INVALID;
    uint64_t numerator = (uint64_t)window->count * window->squares -
                         (uint64_t)window->sum * window->sum;
    uint32_t denominator = (uint32_t)window->count * window->count;
    return current_rms_sqrt((uint32_t)(numerator / denominator));
}

#endif
