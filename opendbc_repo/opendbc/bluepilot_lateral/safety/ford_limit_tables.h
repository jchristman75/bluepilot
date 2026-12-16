/**
 * BluePilot: the steering modules' own lateral acceleration limits for the panda's CAN FD cap (ford.h ford_bp_init and
 * ford_bp_lmc_tx). Generated with core/module_tables.py PANDA_LIMITS from each module's own calibration: do not edit by
 * hand. The comment wording in this repo was adjusted by hand; the generator is to be brought in line (#68).
 * tests/test_limits.py pins these numbers to core/limits.py LIMIT_TABLES.
 *
 * Each table, by its number in a bound (ford_bounds.h; core/module_tables.py PANDA_LIMITS, where its rows and the files it
 * comes from are named): the module's speed axis (km/h)
 * and its mode-1 lateral acceleration limit there (m/s^2), confirmed on every row it names, read straight between the
 * points and held flat past the ends. A table at comma's cap is a module with no limit of its own (confirmed): the panda
 * keeps comma's cap there. Every table falls or stays flat with speed, so the panda reads it at its lowest recent speed
 * sample less 1 m/s, never under what the module allows at the car's speed, and never above comma's cap.
 */

#pragma once

#define FORD_BP_LIMIT_TABLE_COUNT 8U
#define FORD_BP_LIMIT_TABLES_INIT { \
  {  /* 1: LIMIT_F150_2021 */ \
    .speeds = {0.0, 15.0, 30.0, 60.0, 100.0, 130.0, 160.0, 220.0}, \
    .lat_accel = {3.0, 3.0, 3.0, 3.0, 2.5, 2.1999512, 2.0, 0.099853516}, \
  }, \
  {  /* 2: LIMIT_BRONCO_SPORT_2025 */ \
    .speeds = {0.0, 15.0, 30.0, 60.0, 100.0, 130.0, 160.0, 220.0}, \
    .lat_accel = {3.0, 3.0, 3.0, 3.0, 3.0, 3.0, 2.0, 0.0}, \
  }, \
  {  /* 3: LIMIT_ESCAPE_2025 */ \
    .speeds = {0.0, 15.0, 30.0, 60.0, 100.0, 130.0, 160.0, 220.0}, \
    .lat_accel = {2.5999756, 2.5999756, 2.5999756, 2.5999756, 2.5999756, 2.5999756, 1.1999512, 0.0}, \
  }, \
  {  /* 4: no module limit: comma's cap */ \
    .speeds = {0.0, 15.0, 30.0, 60.0, 100.0, 130.0, 160.0, 220.0}, \
    .lat_accel = {3.5886, 3.5886, 3.5886, 3.5886, 3.5886, 3.5886, 3.5886, 3.5886}, \
  }, \
  {  /* 5: LIMIT_MAVERICK_2022 */ \
    .speeds = {0.0, 7.0, 18.0, 30.0, 60.0, 100.0, 160.0, 200.0}, \
    .lat_accel = {2.3000488, 2.3000488, 2.3000488, 2.3000488, 2.3000488, 2.3000488, 1.1999512, 0.8000488}, \
  }, \
  {  /* 6: LIMIT_RANGER */ \
    .speeds = {0.0, 18.0, 30.0, 60.0, 100.0, 130.0, 160.0, 200.0}, \
    .lat_accel = {2.6999512, 2.6999512, 2.6999512, 2.6999512, 2.6999512, 2.6999512, 2.6999512, 2.6999512}, \
  }, \
  {  /* 7: LIMIT_MUSTANG_2024 */ \
    .speeds = {0.0, 7.0, 18.0, 30.0, 60.0, 100.0, 160.0, 220.0}, \
    .lat_accel = {2.0, 2.0, 2.0, 2.0, 2.0, 2.0, 1.6999512, 0.010009766}, \
  }, \
  {  /* 8: LIMIT_EXPLORER_2025 */ \
    .speeds = {0.0, 15.0, 30.0, 60.0, 100.0, 130.0, 160.0, 220.0}, \
    .lat_accel = {3.0, 3.0, 3.0, 3.0, 2.5, 2.1999512, 2.0, 0.099975586}, \
  } \
}
