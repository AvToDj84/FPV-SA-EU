/* Local measurement profiles. 2026-12-28. GPL-3.0-or-later. */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "../FatFs/ff.h"

#define EZ_SLOTS 8
#define EZ_PROFILE_MAGIC 0x01395045u  // EP9, format 1 with the immutable E6 band numbers
// Fixed little-endian record. No hardware settings, output state, pointers,
// cal data or memory dumps. All reserved fields must be zero.
typedef struct {
  uint32_t magic, generation;
  uint64_t signal, center, generator;
  uint32_t fav_lo, fav_hi, custom_lo, custom_hi, filter_lo, filter_hi, width;
  int16_t level_x10;
  uint8_t band, tx_band, last_band, span, att, limit, step, mod, watch, flags, slot;
  char name[15];
  uint32_t reserved, crc;
} ez_profile_t;

typedef struct {
  ez_profile_t copy[2];
  int8_t latest;                 // -1 means no usable copy
  uint8_t damaged;               // any invalid copy prevents overwrite
} ez_pair_t;

bool ez_profile_valid(const ez_profile_t *p);   // UI-specific ranges
bool ez_profile_read(FIL *file, int slot, ez_pair_t *pair);
// Caller fills the inactive copy. Protect the newest generation on every error.
bool ez_profile_write(FIL *file, int slot, ez_pair_t *pair);
