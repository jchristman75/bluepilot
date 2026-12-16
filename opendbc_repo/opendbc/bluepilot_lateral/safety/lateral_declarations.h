/**
 * BluePilot lateral-control extensions shared across safety modes: declarations.
 * See lateral.h in this directory for the implementation.
 */

#pragma once

#include "../../safety/declarations.h"

// BluePilot: the host bindings. The library is written against comma's opendbc safety names; a host
// whose names differ defines these before including safety/ford.h (HOSTS.md, "Host bindings"). The
// defaults are upstream opendbc's (sunnypilot/opendbc), so a host on those names defines nothing.
// Type of FordBpPathLimits.base: the host's curvature limit struct. The library reads only its
// max_curvature, curvature_to_can and frequency.
#ifndef BP_HOST_CURVATURE_LIMITS
#define BP_HOST_CURVATURE_LIMITS CurvatureSteeringLimits
#endif
// The host's curvature state: desired_last is the last curvature command.
#ifndef BP_HOST_CURVATURE_STATE
#define BP_HOST_CURVATURE_STATE safety.curvature_state
#endif
// The host's real-time message-rate check, taking a BP_HOST_CURVATURE_LIMITS by value.
#ifndef BP_HOST_RT_CURVATURE_RATE_CHECK
#define BP_HOST_RT_CURVATURE_RATE_CHECK rt_curvature_rate_limit_check
#endif
// The library's own state, a FordBpSafetyState (safety/ford_state.h) the host keeps in each of its redundant
// safety state copies.
#ifndef BP_HOST_STATE
#define BP_HOST_STATE safety.bp
#endif
// Whether lateral control is allowed: controls_allowed or the host's lateral-only engagement (MADS).
#ifndef BP_HOST_LAT_ALLOWED
#define BP_HOST_LAT_ALLOWED() (safety.controls_allowed || safety.controls_allowed_lateral)
#endif
// The second-speed cross-check upstream runs inside its curvature check. A host that runs it in its
// RX hook instead defines this as ((void)0).
#ifndef BP_HOST_SPEED_MISMATCH_CHECK
#define BP_HOST_SPEED_MISMATCH_CHECK() speed_mismatch_check((float)safety.vehicle_speed_2.values[0] / VEHICLE_SPEED_FACTOR)
#endif
// comma's band around the measured curvature on rows without path angle: a host whose Ford mode measures the curvature
// on the yaw rate the module steers on (the brake module's compensated one, 0x077) defines this as its curvature limit
// struct (max_curvature_error, curvature_error_min_speed). Undefined: no band on any row, as before

// BluePilot: limits for a path command of curvature plus path angle.
typedef struct {
  BP_HOST_CURVATURE_LIMITS base;
  // Lateral acceleration cap on the implied curvature, m/s^2. comma's value is ISO_LATERAL_ACCEL plus
  // the average road roll (~3.6); BluePilot keeps a lower cap on CAN FD. core/limits.py holds the same
  // numbers for the controller (pinned by safety/tests/test_ford_bluepilot.py).
  float max_lateral_accel;
  int max_path_angle;        // path angle wire steps
  float path_angle_to_can;   // path angle wire steps per rad
} FordBpPathLimits;

#define FORD_BP_GAIN_SPEEDS 8      // points of a module's distance tables by speed
#define FORD_BP_GAIN_DISTANCES 10  // points of a module's K2 table by distance

// BluePilot: one steering module's path angle gain by speed, from its own calibration. The module previews
// d = 0.28 * v_kph * T ahead, with T never under preview_time_min once it is running and at
// preview_time_at_start when it starts, takes d_high where d is past it and else
// at least d_low (as the modules steer), and steers for K2(d) per radian of path angle, linear between the
// points of its table (the distance axis is the same on every module with a path-angle row, generated:
// ford_gain_curves.h). Each distance point is
// the least of itself and every later one, so the gain never rises with speed. core/limits.py
// GainCurve is the same.
typedef struct FordBpGainCurve {
  float curvature_rate;                   // 1/m per s: how fast the module moves its copy of the curvature signal
  float path_angle_rate;                  // rad/s: the same for the path angle signal
  float preview_time_min;                 // s
  float preview_time_at_start;            // s: T when the module starts (its confirmed start-up)
  float margin;                           // the bound over the module's gain: covers its rounding of its K2 table and the speed it steers by (generated)
  float curvature_max;                    // 1/m: the most curvature signal the module may be sent, so its preview time never
                                          // falls to where its preview distance steps (generated; 1.0: none of its own)
  float speeds[FORD_BP_GAIN_SPEEDS];      // km/h
  float d_low[FORD_BP_GAIN_SPEEDS];       // m: the module's, or its d_high where its preview at T max reaches it (generated)
  float d_high[FORD_BP_GAIN_SPEEDS];      // m
  float k2[FORD_BP_GAIN_DISTANCES];       // 1/m per rad
} FordBpGainCurve;

#define FORD_BP_LIMIT_SPEEDS 8  // points of a module's lateral acceleration limit by speed

// BluePilot: one steering module's own lateral acceleration limit by speed in the mode BluePilot requests, confirmed
// (ford_limit_tables.h, generated; core/limits.py LimitTable is the same): its speed axis from 0 km/h and the limit there,
// falling or flat with speed. The panda's cap on CAN FD for a car whose row names it (ford.h ford_bp_lmc_tx).
typedef struct FordBpLimitTable {
  float speeds[FORD_BP_LIMIT_SPEEDS];     // km/h, the first 0
  float lat_accel[FORD_BP_LIMIT_SPEEDS];  // m/s^2
} FordBpLimitTable;

// BluePilot: a limit table at this speed (km/h, at or above its first point), m/s^2: straight between its points, held
// flat past its end.
static inline float ford_bp_limit_at(const FordBpLimitTable *table, float speed_kph);

// BluePilot: one of the panda's bounds (ford_bounds.h, generated; core/module_tables.py PANDA_BOUNDS is the same), by
// the number car init sends: a module's own gain curve (ford_gain_curves.h, 1-based; 0: path angle refused) and its own
// CAN FD lateral acceleration table (ford_limit_tables.h, 1-based; 0: comma's cap).
typedef struct {
  uint8_t gain_curve;
  uint8_t limit_table;
} FordBpBound;

// BluePilot: the check's state (ford_bp_path_cmd_checks), FordBpLateralState, is in BP_HOST_STATE.path_check (ford_state.h),
// so each of the host's redundant safety state copies runs the check on its own; reset at init (ford.h ford_bp_init).

// BluePilot: linear between the points of a table, holding its end values (helpers.h
// safety_interpolate's rule, for tables of any length).
static inline float ford_bp_interpolate(const float xs[], const float ys[], int size, float x);

// BluePilot: the most curvature this car's steering module adds per radian of path angle, 1/m per rad,
// by speed; 0 without its curve.
static inline float ford_bp_path_angle_gain_max(float speed);

// BluePilot: comma's lateral acceleration and lateral jerk limits on the curvature a path command
// implies, with the module's own rates.
static inline bool ford_bp_path_cmd_checks(int desired_curvature, int desired_path_angle, bool steer_control_enabled,
                                           bool refused, const FordBpPathLimits *limits);
