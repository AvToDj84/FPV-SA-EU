/* Relative changes in completed Band Scan sweeps. 2026-12-28, GPL-3.0-or-later. */
#include "ez_watch.h"
#include <math.h>

bool ez_watch_ready(ez_watch_t *w, const float *s, int n, uint16_t rbw)
{
  if (!rbw || n < 3 || n > EZ_WATCH_BINS) { w->learned = 0; return false; }
  if (w->rbw != rbw) { w->rbw = rbw; w->learned = 0; }
  for (int i = 0; i < n; i++)
    if (!(s[i] >= -200 && s[i] <= 55)) { w->learned = 0; return false; }
  if (w->learned >= EZ_WATCH_LEARN) return true;
  for (int i = 0; i < n; i++) {
    uint8_t v = (int)ceilf(s[i]) + 200;
    if (!w->learned || w->high[i] < v) w->high[i] = v;
  }
  w->learned++;
  return false;
}

float ez_watch_rise(const ez_watch_t *w, int i, int n, float dbm)
{
  int h = w->high[i];
  if (i && w->high[i - 1] > h) h = w->high[i - 1];
  if (i + 1 < n && w->high[i + 1] > h) h = w->high[i + 1];
  return dbm - (h - 200);
}
