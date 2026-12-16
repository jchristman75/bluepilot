/**
 * BluePilot Ford lateral-control extensions: state and implementations.
 * See ford_declarations.h in this directory for the declarations.
 */

#pragma once

// ---- plain-English guide ----
// This is panda firmware (C), not openpilot. The panda sits between the comma and the truck and checks every
// steering frame before it goes on the bus; a frame that breaks a rule is refused (never sent). This file is the
// firmware-control ("Database Tuning") check and the start-up code that picks which check runs. The rules
// themselves are in lateral.h (ford_bp_path_cmd_checks).
// ---------------------------------
#include "../safety/ford_declarations.h"  // declarations for this file
#include "../safety/lateral.h"  // the shared path-command check
#include "../safety/ford_limit_tables.h"  // the per-module lateral acceleration tables
#include "../safety/ford_bounds.h"  // the bound table (bound number -> gain curve + limit table)
// BluePilot's own lateral (classic/, bp-dev's): its check, beside this one; ford_bp_init picks at most one
#include "../safety/classic/ford.h"  // classic's check


// BluePilot: the limit sets ford_bp_lmc_tx picks from. base is comma's Ford set (modes/ford.h
// FORD_STEERING_LIMITS), repeated here because a host's struct may be narrower. The path angle signal
// (LatCtlPath_An_Actl) is 0.0005 rad per wire step, bounded at 0.5 rad either way.
#define FORD_BP_LIMITS(max_lat_accel) {                                                          \
  .base = {                                                                                      \
    .max_curvature = 1000,              /* 0.02 rad/m * curvature_to_can */                      \
    .curvature_to_can = 50000,          /* CAN units per rad/m */                                \
    .frequency = 20U,                   /* Hz */                                                 \
  },                                                                                             \
  .max_lateral_accel = (max_lat_accel),                                                          \
  .max_path_angle = 1000,               /* 0.5 rad * path_angle_to_can */                        \
  .path_angle_to_can = 2000,            /* CAN units per rad */                                  \
}

// BluePilot: LateralMotionControl (CAN) or LateralMotionControl2 (CAN FD) with BluePilot lateral on.
// ford_tx_hook decodes the raw values. Curvature may steer, and path angle too on a steering module
// whose table row uses it (car init gave its gain curve), bounded together by ford_bp_path_cmd_checks. On every
// other module path angle must be inactive, as in comma's Ford safety: the bound on it rests on that module's
// own gain and rates. Path offset and curvature rate must be inactive on every module: BluePilot doesn't send
// them and no limit for them has been tested.
// ===== check one LateralMotionControl / LateralMotionControl2 frame (firmware control) =====
static inline bool ford_bp_lmc_tx(bool canfd, unsigned int raw_curvature, unsigned int raw_curvature_rate,
                                  unsigned int raw_path_offset, unsigned int raw_path_angle, bool steer_control_enabled) {
  // static inside the one function that reads them (MISRA 8.9)
  // comma's cap, ISO_LATERAL_ACCEL plus the average road roll (~3.6 m/s^2): on CAN, and on CAN FD without a table
  // comma's limits, with comma's 3.6 m/s^2 cap
  static const FordBpPathLimits FORD_BP_STEERING_LIMITS = FORD_BP_LIMITS(ISO_LATERAL_ACCEL + (EARTH_G * AVERAGE_ROAD_ROLL));

  // the "inactive" raw value of curvature rate (differs CAN vs CAN FD)
  const unsigned int inactive_curvature_rate = canfd ? FORD_CANFD_INACTIVE_CURVATURE_RATE : FORD_INACTIVE_CURVATURE_RATE;
  // curvature rate and path offset must be inactive, always
  bool violation = (raw_curvature_rate != inactive_curvature_rate) || (raw_path_offset != FORD_INACTIVE_PATH_OFFSET);
  // path angle must be inactive unless this module has a gain curve
  violation |= (BP_HOST_STATE.path_check.curve == NULL) && (raw_path_angle != FORD_INACTIVE_PATH_ANGLE);

  // a frame the relay-malfunction flag blocks never goes out either (safety.h safety_tx_hook): it must not become the
  // last frame sent
  violation |= safety.relay_malfunction;  // a relay fault blocks the frame anyway

  int desired_curvature = from_offset(raw_curvature, FORD_INACTIVE_CURVATURE);  // curvature relative to its zero point
  int desired_path_angle = raw_path_angle - FORD_INACTIVE_PATH_ANGLE;  // path angle relative to its zero point
  // CAN FD, on a car whose row names its module's own lateral acceleration limit (the row table): that limit, never
  // above comma's cap. Read at the check's own speed, its lowest recent sample less 1 m/s: every table falls or stays
  // flat with speed, so that is at least what the module allows at the car's speed (generated, ford_limit_tables.h)
  FordBpPathLimits limits = FORD_BP_STEERING_LIMITS;  // start from comma's limits
  if (canfd && (BP_HOST_STATE.limit != NULL)) {  // CAN FD with a module table:
    static const float BP_KPH_PER_MPS_LIMIT = 3.6;  // m/s to km/h
    // speed for the lookup: lowest recent speed sample minus 1 m/s (at least 1 m/s), in km/h
    const float speed_kph = safety_max_float((safety.vehicle_speed.min / VEHICLE_SPEED_FACTOR) - 1.0, 1.0) * BP_KPH_PER_MPS_LIMIT;
    // cap = the lower of comma's and the module's own at that speed
    limits.max_lateral_accel = ford_bp_min_float(FORD_BP_STEERING_LIMITS.max_lateral_accel, ford_bp_limit_at(BP_HOST_STATE.limit, speed_kph));
  }
  violation = ford_bp_path_cmd_checks(desired_curvature, desired_path_angle, steer_control_enabled, violation, &limits);  // run the shared rules (lateral.h)
  return violation;  // true = refuse the frame
}

// BluePilot: read the startup bits and reset BluePilot's own state. param_sp is current_safety_param_sp,
// delivered via USB 0xdf before the safety model is set (a separate uint16 from ford_init's param;
// pattern: subaru_common.h). Three checks, at most one of them on (core/values_ext.py FordSafetyFlagsSP):
//   - bit 6: firmware control, this check (ford_bp_lmc_tx). Bits 7-11: the number of this car's steering module's bound
//     (ford_bounds.h): its own gain curve (path angle accepted only with one; else it must be inactive) and its own CAN
//     FD lateral acceleration table (none: comma's cap). 0, or a number the panda doesn't have: no bound. The host names
//     the number; only the panda holds the pairs, each one taken from the module's own calibration, confirmed and reviewed;
//   - else bit 5: BluePilot's own lateral, its check (classic/ford.h ford_bpc_lmc_tx), with bits 0-4 its pinion source;
//   - neither: the host's stock lateral safety, verbatim.
// The last curvature command is the host's and is reset by its set_safety_hooks. Returns whether the classic check's
// pinion source is on, i.e. whether ford_init applies its pinion RX check (classic/ford.h ford_bpc_init).
// ===== at start-up: read the bits the host sent and set this check up =====
static inline bool ford_bp_init(uint16_t param_sp) {
  const uint16_t FORD_PARAM_SP_BP_FIRMWARE = 64;  // bit 6 (64): firmware control
  const uint16_t FORD_PARAM_SP_BP_BOUND_SHIFT = 7;  // bound number starts at bit 7
  // 5-bit mask
  const uint16_t FORD_PARAM_SP_BP_BOUND = 31;  // bits 7-11, one field, no marker bit: 0 is no bound
  // the bits classic/ford.h reads (0-5): clear while firmware control runs, so its check is off
  const uint16_t FORD_PARAM_SP_BPC_BITS = 63;  // bits 0-5 (classic's)
  // The bounds, by the number car init sends: generated with core/module_tables.py PANDA_BOUNDS (safety/ford_bounds.h;
  // tests/test_limits.py pins the two to each other).
  static const FordBpBound FORD_BP_BOUNDS[FORD_BP_BOUND_COUNT] = FORD_BP_BOUNDS_INIT;  // the bound table
  BP_HOST_STATE.firmware = GET_FLAG(param_sp, FORD_PARAM_SP_BP_FIRMWARE);  // is bit 6 set
  // the bound number (0 if firmware control is off)
  const uint16_t number = BP_HOST_STATE.firmware ? ((param_sp >> FORD_PARAM_SP_BP_BOUND_SHIFT) & FORD_PARAM_SP_BP_BOUND) : 0U;
  // read field by field, so a number past the table is caught by the array's bounds check, which a whole-struct copy
  // passes (no bound: curve and table 0)
  FordBpBound bound = {.gain_curve = 0U, .limit_table = 0U};  // start with "no bound"
  if ((number >= 1U) && (number <= FORD_BP_BOUND_COUNT)) {  // a valid number...
    bound.gain_curve = FORD_BP_BOUNDS[number - 1U].gain_curve;  // ...look up its curve
    bound.limit_table = FORD_BP_BOUNDS[number - 1U].limit_table;  // ...and its table
  }
  // Each module's own lateral acceleration limit, by its bound: generated from its own calibration, confirmed
  // (safety/ford_limit_tables.h with core/module_tables.py; tests/test_limits.py pins the two to each other).
  static const FordBpLimitTable FORD_BP_LIMIT_TABLES[FORD_BP_LIMIT_TABLE_COUNT] = FORD_BP_LIMIT_TABLES_INIT;  // the per-module limit tables
  const uint16_t limit = bound.limit_table;  // this bound's table number
  // Each module's own gain curve and rates with its preview time when it starts, by its bound: generated from its calibration
  // and its confirmed start-up (safety/ford_gain_curves.h with core/module_tables.py; tests/test_limits.py pins the two).
  static const FordBpGainCurve FORD_BP_GAIN_CURVES[FORD_BP_GAIN_CURVE_COUNT] = FORD_BP_GAIN_CURVES_INIT;  // the per-module gain curves
  const uint16_t curve = bound.gain_curve;  // this bound's curve number
  const bool path_angle = (curve >= 1U) && (curve <= FORD_BP_GAIN_CURVE_COUNT);  // path angle allowed only with a valid curve
  // point at the table, or NULL for comma's cap
  BP_HOST_STATE.limit = ((limit >= 1U) && (limit <= FORD_BP_LIMIT_TABLE_COUNT)) ? &FORD_BP_LIMIT_TABLES[limit - 1U] : NULL;
  // the tracked ranges start at zero, as the module's steering does at power-up
  BP_HOST_STATE.path_check = (FordBpLateralState){0};  // clear the tracked copies (module starts at zero)
  BP_HOST_STATE.path_check.curve = path_angle ? &FORD_BP_GAIN_CURVES[curve - 1U] : NULL;  // point at the gain curve, or NULL for no path angle
  BP_HOST_STATE.path_check.ts = safety_ts;  // start the clock (the hook's own time, the same in both state copies)
  // set up classic's check (bits 0-5), or turn it off if firmware control runs
  return ford_bpc_init(BP_HOST_STATE.firmware ? 0U : (param_sp & FORD_PARAM_SP_BPC_BITS));
}

// BluePilot: count the speed samples the host takes (0x415 on the main bus, its ford_rx_hook's UPDATE_VEHICLE_SPEED) since
// the safety mode was set, up to the six it keeps: the check reads its speed at their lowest, which is zero until all
// six are in, so lateral.h's start-up hold waits for them. Reset at init (path_check); runs whichever check is on.
// ===== every received message: one more speed sample? =====
static inline void ford_bp_rx_hook(const CANPacket_t *msg) {
  // addr and bus compared directly, as the host's speed update matches them (not every host has msg_matches)
  const bool speed_sample = (msg->addr == FORD_BrakeSysFeatures) && (msg->bus == FORD_MAIN_BUS);  // a speed sample
  if (speed_sample && (BP_HOST_STATE.path_check.speed_samples < (uint32_t)MAX_SAMPLE_VALS)) {  // one more, under six:
    BP_HOST_STATE.path_check.speed_samples += 1U;  // count it
  }
}
