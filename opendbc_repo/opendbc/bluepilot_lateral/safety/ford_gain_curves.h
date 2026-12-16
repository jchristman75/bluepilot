/**
 * BluePilot: the steering modules' own path angle gain curves and rates for the panda (ford.h ford_bp_init,
 * lateral.h ford_bp_path_angle_gain_max and ford_bp_path_cmd_checks). Generated with core/module_tables.py from each module's own
 * calibration: do not edit by hand. The comment wording in this repo was adjusted by hand; the generator is to be
 * brought in line (#68). tests/test_limits.py pins these numbers to core/limits.py GAIN_CURVES.
 *
 * Each curve, by its number in a bound (ford_bounds.h; core/module_tables.py PANDA_CURVES, where its rows and
 * the files it comes from are named): the module's
 * curvature rate (1/m per s) and path angle rate (rad/s), preview time floor (s), its preview time when it starts (s: the lowest of its rows'
 * ModuleRow.t_start, from its confirmed start-up), its gain margin (the least that covers every row on it, its module's gain over
 * the table's and its speed under the panda's: core/module_tables.py PANDA_CURVES_MARGIN), the speed axis of its distance clamps (km/h), the
 * lower and upper preview distance (m), and its K2 table (1/m per rad) on FORD_BP_GAIN_D_AXIS_INIT (m).
 * And the most curvature signal the panda lets through on it (1/m; 1.0: none of its own): where the module's
 * preview distance steps as its preview time falls past a point, the signal is held so its T never gets there
 * (core/module_tables.py PANDA_CURVES_CURVATURE_MAX).
 * The lower distance is the module's, but its upper at a speed where the module's preview at its T max reaches the
 * upper: the module steers there at the upper whatever its lower is (generated as panda_d_low).
 * Each distance point is the least of itself and every later one, so the gain never rises with speed and the
 * panda may read it at its lowest recent speed sample.
 */

#pragma once

#define FORD_BP_GAIN_CURVE_COUNT 11U
#define FORD_BP_GAIN_D_AXIS_INIT {10.0, 20.0, 30.0, 40.0, 50.0, 60.0, 70.0, 80.0, 100.0, 150.0}
#define FORD_BP_GAIN_CURVES_INIT { \
  {  /* 1: PREVIEW_F150_2021 */ \
    .curvature_rate = 0.003, \
    .path_angle_rate = 0.1, \
    .preview_time_min = 1.35, \
    .preview_time_at_start = 2.0, \
    .margin = 1.1, \
    .curvature_max = 1.0, \
    .speeds = {0.0, 15.0, 30.0, 60.0, 100.0, 130.0, 160.0, 220.0}, \
    .d_low = {15.0, 15.0, 25.0, 41.666664, 46.944443, 46.944443, 57.77778, 79.44444}, \
    .d_high = {15.0, 15.0, 25.0, 41.666664, 55.555557, 72.22222, 88.888885, 122.22222}, \
    .k2 = {0.196, 0.098, 0.0653, 0.049, 0.0392, 0.0327, 0.028, 0.0245, 0.0196, 0.0131}, \
  }, \
  {  /* 2: PREVIEW_EXPLORER_2020 */ \
    .curvature_rate = 0.003, \
    .path_angle_rate = 0.1, \
    .preview_time_min = 3.0, \
    .preview_time_at_start = 0.0, \
    .margin = 1.01, \
    .curvature_max = 1.0, \
    .speeds = {0.0, 7.0, 18.0, 30.0, 60.0, 100.0, 160.0, 200.0}, \
    .d_low = {85.0, 85.0, 85.0, 85.0, 85.0, 85.0, 85.0, 85.0}, \
    .d_high = {140.0, 140.0, 140.0, 140.0, 140.0, 140.0, 140.0, 140.0}, \
    .k2 = {0.4, 0.2, 0.1333, 0.1, 0.08, 0.0667, 0.0571, 0.05, 0.04, 0.0266}, \
  }, \
  {  /* 3: PREVIEW_MAVERICK_2022 */ \
    .curvature_rate = 0.01, \
    .path_angle_rate = 0.1, \
    .preview_time_min = 3.5, \
    .preview_time_at_start = 5.0, \
    .margin = 1.09, \
    .curvature_max = 1.0, \
    .speeds = {0.0, 7.0, 18.0, 30.0, 60.0, 100.0, 160.0, 200.0}, \
    .d_low = {30.0, 30.0, 30.0, 30.0, 30.0, 30.0, 30.0, 30.0}, \
    .d_high = {150.0, 150.0, 150.0, 150.0, 150.0, 150.0, 150.0, 150.0}, \
    .k2 = {0.4, 0.2, 0.1333, 0.1, 0.08, 0.0667, 0.0571, 0.05, 0.04, 0.0267}, \
  }, \
  {  /* 4: PREVIEW_LX6C */ \
    .curvature_rate = 0.003, \
    .path_angle_rate = 0.1, \
    .preview_time_min = 3.5, \
    .preview_time_at_start = 5.0, \
    .margin = 1.1, \
    .curvature_max = 1.0, \
    .speeds = {0.0, 7.0, 18.0, 30.0, 60.0, 100.0, 160.0, 200.0}, \
    .d_low = {30.0, 30.0, 30.0, 30.0, 30.0, 30.0, 30.0, 30.0}, \
    .d_high = {150.0, 150.0, 150.0, 150.0, 150.0, 150.0, 150.0, 150.0}, \
    .k2 = {0.4, 0.2, 0.1333, 0.1, 0.08, 0.0667, 0.0571, 0.05, 0.04, 0.0266}, \
  }, \
  {  /* 5: PREVIEW_F150_2021_BA */ \
    .curvature_rate = 0.003, \
    .path_angle_rate = 0.1, \
    .preview_time_min = 3.0, \
    .preview_time_at_start = 5.0, \
    .margin = 1.1, \
    .curvature_max = 1.0, \
    .speeds = {0.0, 7.0, 18.0, 30.0, 60.0, 100.0, 160.0, 200.0}, \
    .d_low = {45.0, 45.0, 45.0, 49.85, 80.1515, 93.1481, 95.0, 95.0}, \
    .d_high = {130.0, 130.0, 130.0, 130.0, 130.0, 130.0, 154.074, 172.5926}, \
    .k2 = {0.4, 0.2, 0.1333, 0.1, 0.08, 0.0667, 0.0571, 0.05, 0.04, 0.0266}, \
  }, \
  {  /* 6: PREVIEW_RANGER */ \
    .curvature_rate = 0.003, \
    .path_angle_rate = 0.1, \
    .preview_time_min = 3.0, \
    .preview_time_at_start = 5.0, \
    .margin = 1.08, \
    .curvature_max = 1.0, \
    .speeds = {0.0, 18.0, 30.0, 60.0, 100.0, 130.0, 160.0, 200.0}, \
    .d_low = {25.0, 30.0, 40.0, 70.0, 82.5, 87.5, 90.0, 95.0}, \
    .d_high = {40.0, 45.0, 55.0, 95.0, 118.0, 128.0, 140.0, 150.0}, \
    .k2 = {0.4, 0.2, 0.1333, 0.1, 0.08, 0.0667, 0.0571, 0.05, 0.04, 0.0266}, \
  }, \
  {  /* 7: PREVIEW_MUSTANG_2024 */ \
    .curvature_rate = 0.003, \
    .path_angle_rate = 0.1, \
    .preview_time_min = 3.0, \
    .preview_time_at_start = 5.0, \
    .margin = 1.12, \
    .curvature_max = 1.0, \
    .speeds = {0.0, 18.0, 30.0, 60.0, 100.0, 130.0, 160.0, 200.0}, \
    .d_low = {17.5, 17.5, 25.0, 40.0, 83.333336, 108.333336, 133.33333, 166.66667}, \
    .d_high = {5.0, 40.0, 40.0, 40.0, 83.333336, 138.88889, 180.55556, 222.22223}, \
    .k2 = {0.4, 0.2, 0.1333, 0.1, 0.08, 0.0667, 0.0571, 0.05, 0.04, 0.0266}, \
  }, \
  {  /* 8: PREVIEW_MACHE_2021 */ \
    .curvature_rate = 0.003, \
    .path_angle_rate = 0.1, \
    .preview_time_min = 3.5, \
    .preview_time_at_start = 3.5, \
    .margin = 1.1, \
    .curvature_max = 1.0, \
    .speeds = {0.0, 15.0, 30.0, 60.0, 100.0, 130.0, 160.0, 220.0}, \
    .d_low = {30.0, 30.0, 30.0, 30.0, 60.0, 60.0, 60.0, 60.0}, \
    .d_high = {150.0, 150.0, 150.0, 150.0, 150.0, 150.0, 150.0, 150.0}, \
    .k2 = {0.4, 0.2, 0.1333, 0.1, 0.08, 0.0667, 0.0571, 0.05, 0.04, 0.0266}, \
  }, \
  {  /* 9: PREVIEW_F150_2024 */ \
    .curvature_rate = 0.003, \
    .path_angle_rate = 0.1, \
    .preview_time_min = 1.35, \
    .preview_time_at_start = 2.1, \
    .margin = 1.13, \
    .curvature_max = 1.0, \
    .speeds = {0.0, 15.0, 30.0, 60.0, 100.0, 130.0, 160.0, 220.0}, \
    .d_low = {16.666666, 16.666666, 16.666666, 33.333332, 46.944443, 46.944443, 57.77778, 79.44444}, \
    .d_high = {25.0, 28.0, 30.0, 48.0, 83.333336, 108.333336, 133.33333, 183.33333}, \
    .k2 = {0.20383999, 0.101919994, 0.067912, 0.050959997, 0.040767998, 0.034007996, 0.029120002, 0.025479998, 0.020383999, 0.013623999}, \
  }, \
  {  /* 10: PREVIEW_F150_2021_BC_CB */ \
    .curvature_rate = 0.003, \
    .path_angle_rate = 0.1, \
    .preview_time_min = 3.0, \
    .preview_time_at_start = 5.0, \
    .margin = 1.13, \
    .curvature_max = 0.004044, \
    .speeds = {0.0, 7.0, 18.0, 30.0, 60.0, 100.0, 160.0, 200.0}, \
    .d_low = {0.0, 7.77, 20.0, 33.33, 66.66, 100.0, 160.0, 200.0}, \
    .d_high = {0.0, 7.77, 20.0, 33.33, 66.66, 111.111, 177.0, 222.222}, \
    .k2 = {0.3464, 0.1732, 0.1155, 0.0866, 0.0693, 0.0577, 0.0495, 0.0433, 0.0346, 0.0231}, \
  }, \
  {  /* 11: PREVIEW_CORSAIR_2023 */ \
    .curvature_rate = 0.003, \
    .path_angle_rate = 0.1, \
    .preview_time_min = 3.0, \
    .preview_time_at_start = 3.0, \
    .margin = 1.13, \
    .curvature_max = 1.0, \
    .speeds = {0.0, 15.0, 30.0, 60.0, 100.0, 130.0, 160.0, 220.0}, \
    .d_low = {14.5833, 14.583333, 29.166666, 58.333332, 83.333336, 108.333336, 133.33333, 183.33333}, \
    .d_high = {18.75, 18.75, 37.5, 75.0, 138.88889, 180.55556, 222.22223, 275.0}, \
    .k2 = {0.4409, 0.2205, 0.147, 0.1102, 0.0882, 0.0735, 0.063, 0.0551, 0.0441, 0.0294}, \
  } \
}
