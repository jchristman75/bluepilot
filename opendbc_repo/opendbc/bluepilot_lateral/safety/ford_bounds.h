/**
 * BluePilot: the panda's bounds (ford.h ford_bp_init). Generated with core/module_tables.py PANDA_BOUNDS: do not edit by
 * hand. The comment wording in this repo was adjusted by hand; the generator is to be brought in line (#68).
 * tests/test_limits.py pins it to core/module_tables.py, and tests/test_safety_param_bits.py pins every number to
 * the pair it was first given: a number is never reused or renumbered.
 *
 * Car init sends one number (startup bits 7-11, values_ext FordSafetyFlagsSP.BP_BOUND; 0: none). Each number names one
 * pair: a module's own gain curve (ford_gain_curves.h, 1-based; 0: path angle refused) and its own CAN FD lateral
 * acceleration table (ford_limit_tables.h, 1-based; 0: comma's cap). Rows whose modules share both share the
 * number, so the panda holds only bounds taken from the module's own calibration, confirmed and reviewed, and a
 * number it doesn't have is no bound (no path angle, comma's cap).
 */

#pragma once

#define FORD_BP_BOUND_COUNT 15U
#define FORD_BP_BOUNDS_INIT { \
  {.gain_curve = 1U, .limit_table = 1U},  /* 1: PREVIEW_F150_2021, LIMIT_F150_2021 */ \
  {.gain_curve = 0U, .limit_table = 2U},  /* 2: no curve, LIMIT_BRONCO_SPORT_2025 */ \
  {.gain_curve = 0U, .limit_table = 3U},  /* 3: no curve, LIMIT_ESCAPE_2025 */ \
  {.gain_curve = 0U, .limit_table = 1U},  /* 4: no curve, LIMIT_F150_2021 */ \
  {.gain_curve = 2U, .limit_table = 4U},  /* 5: PREVIEW_EXPLORER_2020, comma's cap */ \
  {.gain_curve = 3U, .limit_table = 5U},  /* 6: PREVIEW_MAVERICK_2022, LIMIT_MAVERICK_2022 */ \
  {.gain_curve = 4U, .limit_table = 4U},  /* 7: PREVIEW_LX6C, comma's cap */ \
  {.gain_curve = 5U, .limit_table = 4U},  /* 8: PREVIEW_F150_2021_BA, comma's cap */ \
  {.gain_curve = 6U, .limit_table = 6U},  /* 9: PREVIEW_RANGER, LIMIT_RANGER */ \
  {.gain_curve = 7U, .limit_table = 7U},  /* 10: PREVIEW_MUSTANG_2024, LIMIT_MUSTANG_2024 */ \
  {.gain_curve = 8U, .limit_table = 3U},  /* 11: PREVIEW_MACHE_2021, LIMIT_ESCAPE_2025 */ \
  {.gain_curve = 9U, .limit_table = 1U},  /* 12: PREVIEW_F150_2024, LIMIT_F150_2021 */ \
  {.gain_curve = 0U, .limit_table = 8U},  /* 13: no curve, LIMIT_EXPLORER_2025 */ \
  {.gain_curve = 10U, .limit_table = 4U},  /* 14: PREVIEW_F150_2021_BC_CB, comma's cap */ \
  {.gain_curve = 11U, .limit_table = 3U}   /* 15: PREVIEW_CORSAIR_2023, LIMIT_ESCAPE_2025 */ \
}
