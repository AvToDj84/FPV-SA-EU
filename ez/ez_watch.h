/* Relative changes in completed Band Scan sweeps. 2026-12-28, GPL-3.0-or-later. */
#pragma once
#include <stdbool.h>
#include <stdint.h>

#define EZ_WATCH_BINS 450
#define EZ_WATCH_LEARN 8
typedef struct {
  uint8_t high[EZ_WATCH_BINS];
  uint8_t learned;
  uint16_t rbw;
} ez_watch_t;

// One byte per bin, rounded up in dBm. Use the largest reference within a
// bin either side so a small shift of a stationary signal does not retrigger.
bool ez_watch_ready(ez_watch_t *w, const float *s, int n, uint16_t rbw);
float ez_watch_rise(const ez_watch_t *w, int i, int n, float dbm);
