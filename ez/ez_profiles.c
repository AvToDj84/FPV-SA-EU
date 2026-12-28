/* Alternating SD records. 2026-12-28. GPL-3.0-or-later. */
#include "ez_profiles.h"
#include <stddef.h>
#include <string.h>

_Static_assert(sizeof(ez_profile_t) == 96 && offsetof(ez_profile_t, crc) == 92, "Profile layout");

static uint32_t crc32(const ez_profile_t *p)
{
  const unsigned char *s = (const unsigned char *)p;
  uint32_t crc = ~0u;
  for (unsigned i = 0; i < offsetof(ez_profile_t, crc); i++) {
    crc ^= s[i];
    for (int k = 0; k < 8; k++) crc = (crc >> 1) ^ (crc & 1 ? 0xedb88320u : 0);
  }
  return ~crc;
}

static void filename(char *name, int slot, int side)
{
  memcpy(name, "EZP1A.PRF", 10);
  name[3] += slot;
  name[4] += side;
}

bool ez_profile_read(FIL *file, int slot, ez_pair_t *pair)
{
  if ((unsigned)slot >= EZ_SLOTS) return false;
  pair->latest = -1;
  pair->damaged = 0;
  for (int side = 0; side < 2; side++) {
    char name[10];
    filename(name, slot, side);
    ez_profile_t *p = &pair->copy[side];
    p->generation = 0;
    FRESULT r = f_open(file, name, FA_READ);
    if (r == FR_NO_FILE) continue;
    if (r != FR_OK) return false;
    UINT n = 0;
    if (f_size(file) == sizeof *p) r = f_read(file, p, sizeof *p, &n);
    if (f_close(file) != FR_OK || r != FR_OK) return false;
    if (n != sizeof *p || p->magic != EZ_PROFILE_MAGIC || p->slot != slot ||
        !p->generation || p->reserved || p->crc != crc32(p) || !ez_profile_valid(p)) {
      pair->damaged = 1;
      continue;
    }
    if (pair->latest < 0 || pair->copy[pair->latest].generation < p->generation)
      pair->latest = side;
  }
  return true;
}

bool ez_profile_write(FIL *file, int slot, ez_pair_t *pair)
{
  if ((unsigned)slot >= EZ_SLOTS || pair->damaged) return false;
  int side = pair->latest == 0 ? 1 : 0;
  ez_profile_t *p = &pair->copy[side];
  uint32_t last = pair->latest < 0 ? 0 : pair->copy[pair->latest].generation;
  if (last == UINT32_MAX || !ez_profile_valid(p)) return false;
  p->magic = EZ_PROFILE_MAGIC;
  p->slot = slot;
  p->generation = last + 1;
  p->crc = crc32(p);
  uint32_t check_crc = p->crc;
  char name[10];
  filename(name, slot, side);
  // Never truncate a file on open. An existing target must have been a known
  // valid older generation in the immediately preceding read of both copies.
  FRESULT r = f_open(file, name, FA_WRITE | FA_CREATE_NEW);
  bool created = r == FR_OK;
  if (r == FR_EXIST && last > 0) {
    // Verify the existing record again before reusing its sectors.
    ez_profile_t *old = &pair->copy[1-side];
    r = f_open(file, name, FA_READ | FA_WRITE);
    if (r != FR_OK) return false;
    UINT n = 0;
    if (f_size(file) != sizeof *old || f_read(file, old, sizeof *old, &n) != FR_OK ||
        n != sizeof *old || old->magic != EZ_PROFILE_MAGIC || old->slot != slot ||
        old->generation >= last || !old->generation || old->reserved || old->crc != crc32(old) ||
        !ez_profile_valid(old) || f_lseek(file, 0) != FR_OK) {
      f_close(file);
      return false;
    }
  } else if (!created) return false;
  UINT n = 0;
  r = f_write(file, p, sizeof *p, &n);
  if (f_close(file) != FR_OK || r != FR_OK) return false;
  if (n != sizeof *p) {
    if (created) f_unlink(name);
    return false;
  }
  return ez_profile_read(file, slot, pair) && pair->latest == side &&
         pair->copy[side].generation == last + 1 && pair->copy[side].crc == check_crc;
}
