/**
 * BluePilot lateral-control extensions shared across safety modes: implementation.
 * See lateral_declarations.h in this directory for the declarations.
 */

#pragma once

#include "../safety/lateral_declarations.h"  // declarations
#include "../safety/ford_gain_curves.h"  // the generated gain curves

// the panda's tracked state (ranges of the module's copies, last command, timers) is BP_HOST_STATE.path_check (ford_state.h)

// table lookup: lateral acceleration limit at a speed (km/h)
static inline float ford_bp_limit_at(const FordBpLimitTable *table, float speed_kph) {
  float y = table->lat_accel[FORD_BP_LIMIT_SPEEDS - 1];  // past the last point: the last value
  for (int i = 1; i < FORD_BP_LIMIT_SPEEDS; i++) {  // walk the speed points...
    if (speed_kph <= table->speeds[i]) {  // ...find the segment...
      y = table->lat_accel[i - 1] + (((table->lat_accel[i] - table->lat_accel[i - 1]) * (speed_kph - table->speeds[i - 1])) /  // ...and interpolate
                                     (table->speeds[i] - table->speeds[i - 1]));
      break;  // (stop)
    }
  }
  return y;  // the limit, m/s^2
}

// the lower of two numbers (upstream's helpers have a float max, not a float min)
static inline float ford_bp_min_float(float a, float b) {
  return (a < b) ? a : b;  // the lower one
}

// general straight-line table interpolation
static inline float ford_bp_interpolate(const float xs[], const float ys[], int size, float x) {
  float y = ys[size - 1];  // past the last point: last value
  if (x <= xs[0]) {  // before the first point...
    y = ys[0];  // ...first value
  } else {
    for (int i = 1; i < size; i++) {  // walk the points...
      if (x <= xs[i]) {  // ...find the segment...
        y = ys[i - 1] + (((ys[i] - ys[i - 1]) * (x - xs[i - 1])) / (xs[i] - xs[i - 1]));  // ...interpolate
        break;  // (stop)
      }
    }
  }
  return y;  // result
}

// BluePilot: a Ford steering module follows the transmitted path at its preview distance d: the
// curvature it steers for is curvature + K2(d) * path angle, with K2 = 1.96 to 2.2 over d on the newer
// lateral library and 4 to 4.17 over d on the older one.
// d grows with speed and shrinks in a curve, and each module has its own tables for it. This is the largest K2
// this car's module can have at this speed (the shortest preview its tables allow, through its own K2 table), times
// its curve's margin; 0 without a curve, where no path angle is accepted (ford.h ford_bp_init).
// core/limits.py path_angle_gain_max is the same curve.
// the largest path angle gain this module can have at this speed (with margin); 0 = no path angle
static inline float ford_bp_path_angle_gain_max(float speed) {
  // the distance axis of every module's K2 table, m (generated: ford_gain_curves.h)
  static const float BP_GAIN_D_AXIS[FORD_BP_GAIN_DISTANCES] = FORD_BP_GAIN_D_AXIS_INIT;  // distance axis of the K2 tables
  static const float BP_KPH_PER_MPS = 3.6;  // m/s to km/h
  static const float BP_PREVIEW_M_PER_KPH_S = 0.28;  // the modules' own d = 0.28 * v_kph * T
  // the module's own gain with its curve's margin, the least that covers every row on the curve (generated,
  // ford_gain_curves.h): the module's own rounding of its K2 table (0.45 % at most on BD, confirmed; none
  // beyond rounding on the older-library modules) and the speed it steers by (on BD up to 1/64 km/h and one sample's age under this
  // one, confirmed; 6 % on the modules where that was not confirmed), rounded up to the hundredth
  // (core/module_tables.py PANDA_CURVES_MARGIN)
  const FordBpGainCurve *curve = BP_HOST_STATE.path_check.curve;  // this module's curve (NULL = none)
  // start: no gain
  float gain = 0.0f;
  if (curve != NULL) {  // a curve exists:
    const float speed_kph = speed * BP_KPH_PER_MPS;  // speed in km/h
    const float d_high = ford_bp_interpolate(curve->speeds, curve->d_high, FORD_BP_GAIN_SPEEDS, speed_kph);  // upper preview distance at this speed
    const float d_low = ford_bp_interpolate(curve->speeds, curve->d_low, FORD_BP_GAIN_SPEEDS, speed_kph);  // lower preview distance at this speed
    // T at the module's floor, or lower where it starts lower: the module may start or restart at any time
    // distance at the shortest preview time
    const float d_raw = BP_PREVIEW_M_PER_KPH_S * speed_kph * ford_bp_min_float(curve->preview_time_min, curve->preview_time_at_start);
    // as the modules steer (confirmed on BD and RB3C): past the upper distance, at the upper one; below it,
    // at least at the lower one, also where the lower is above the upper
    const float d = (d_raw > d_high) ? d_high : safety_max_float(d_raw, d_low);  // clamp between the lower and upper distances
    gain = ford_bp_interpolate(BP_GAIN_D_AXIS, curve->k2, FORD_BP_GAIN_DISTANCES, d) * curve->margin;  // K2 at that distance, times the margin
  }
  return gain;  // result
}

// BluePilot: comma's steer_curvature_cmd_checks (opendbc/safety/lateral.h), for an EPS without a steer
// power signal, applied to a path command of curvature and path angle. Without path angle (no gain curve) it is
// comma's check: the cap, the jerk limit on the curvature signal and, on a host that measures the curvature on 0x077
// (BP_HOST_CURVATURE_BAND_LIMITS), its band around the measured curvature; with path angle, no band.
// The module steers for curvature + K2 * path angle, so a band on the curvature alone would bound the wrong signal:
// the band is on the rows without path angle only
// With path angle the module steers for
//     curvature + K2 * path angle
// with a gain K2 somewhere between zero and ford_bp_path_angle_gain_max(speed). It does not steer by the wire values
// but by its own copies of them: it moves each copy toward the last frame it read, at its own rate (the curve's
// curvature and path angle rates, confirmed), or takes the frame at once (when it starts to steer), or drops the copy
// to zero (the inactive frame, a restart). So a copy can be anywhere between where it was, zero and the frames it
// was sent since, and the module can hold an old curvature with a new path angle. The panda keeps the range each copy
// can be in: both ends move toward the last frame it let through at the module's rate, and that frame and zero are
// always inside. Then, comma's rules:
//   * maximum: the lateral acceleration cap on the frame, as comma has it, on the curvature signal (K2 = 0) and on
//     the implied curvature at the largest gain (what the module steers for is linear in K2, so every gain in between
//     is inside; a large curvature can't hide behind an opposite path angle);
//   * and on the most the copies can steer for once the module has this frame, each range at its worse end (zero
//     for a path angle that takes away, so at the largest gain for one that adds and none for the other): no higher
//     than the cap, or than what they could already steer for (a cap that fell as the car sped up: the frame itself
//     is under it, so the copies come back as fast as the module moves them);
//   * jerk: comma's, on the curvature signal and on the implied curvature at the largest gain.
// After a violation, and while lateral control is not allowed, the last command is zero, on every host. The
// controller restarts from zero too (core/limits.py window, which mirrors this function).
#ifdef BP_HOST_CURVATURE_BAND_LIMITS
// comma's band around the measured curvature (opendbc/safety/lateral.h steer_curvature_cmd_checks), for a row without
// path angle: above curvature_error_min_speed, a command inside the band stays inside it, and one outside moves toward
// it by at least the relaxed jerk step, in both never past the band's edge or what the controller can reach (the row's
// own lateral acceleration cap; comma's "inside" branch has no such allowance, which on a row whose cap is low refuses
// the controller's capped command in an ordinary curve). The host measures the curvature on 0x077, the yaw the module steers on; a row with path angle keeps
// no band, because the module steers for more than the curvature there by design
// comma's band rule: keep the command near measured curvature (rows without path angle only)
static inline bool ford_bp_curvature_band_violation(int desired_curvature, int max_curvature_delta_can, float max_lateral_accel,
                                                    const BP_HOST_CURVATURE_LIMITS *base) {
  // Lower than ISO 11270 lateral jerk limit, which is 5.0 m/s^3
  // jerk limit, ~3.6 m/s^3
  static const float BP_BAND_MAX_LATERAL_JERK = 3.0 + (EARTH_G * AVERAGE_ROAD_ROLL);  // ~3.6 m/s^3
  const BP_HOST_CURVATURE_LIMITS *band = &BP_HOST_CURVATURE_BAND_LIMITS;  // the band's settings
  bool violation = false;  // start: no violation
  if ((safety.vehicle_speed.values[0] / VEHICLE_SPEED_FACTOR) > band->curvature_error_min_speed) {  // above the band's minimum speed:
    int highest_desired_curvature = BP_HOST_CURVATURE_STATE.desired_last + max_curvature_delta_can;  // normal upper limit: one jerk step above the last command
    int lowest_desired_curvature = BP_HOST_CURVATURE_STATE.desired_last - max_curvature_delta_can;  // normal lower limit: one jerk step below
    // flipped fudge to avoid false positives
    // fastest recent speed + 1 m/s (makes the relaxed step smaller = stricter)
    const float fudged_speed_error = (safety.vehicle_speed.max / VEHICLE_SPEED_FACTOR) + 1.;
    const float max_curvature_rate_sec_relaxed = BP_BAND_MAX_LATERAL_JERK / (fudged_speed_error * fudged_speed_error);  // relaxed jerk in curvature per second
    // relaxed step per frame, in wire steps
    const int max_curvature_delta_relaxed_can = (max_curvature_rate_sec_relaxed / (float)base->frequency * base->curvature_to_can) - 1.;
    // the controller clips its command to the row's lateral acceleration limit and to the signal's range, so requiring
    // more curvature than either can never be met
    // the curvature the cap allows at that speed
    const int max_curvature_accel_can = (max_lateral_accel / (fudged_speed_error * fudged_speed_error) * base->curvature_to_can) - 1.;
    const int max_curvature_relaxed_can = safety_min_int(max_curvature_accel_can, base->max_curvature);  // also no more than the signal's range
    // lower edge of the band around measured curvature
    const int lowest_desired_curvature_error = BP_HOST_CURVATURE_STATE.meas.min - band->max_curvature_error - 1;
    const int highest_desired_curvature_error = BP_HOST_CURVATURE_STATE.meas.max + band->max_curvature_error + 1;  // upper edge of the band
    if (BP_HOST_CURVATURE_STATE.desired_last < lowest_desired_curvature_error) {  // last command was below the band:
      // the command must move up toward the band by at least the relaxed step (or reach the band, or the cap)
      const int required = safety_min_int(safety_min_int(BP_HOST_CURVATURE_STATE.desired_last + max_curvature_delta_relaxed_can,
                                                 lowest_desired_curvature_error), max_curvature_relaxed_can);
      lowest_desired_curvature = safety_max_int(lowest_desired_curvature, required);  // raise the lower limit to that
    } else if (BP_HOST_CURVATURE_STATE.desired_last > highest_desired_curvature_error) {  // last command was above the band:
      // the command must move down by at least the relaxed step (or reach the band, or the cap)
      const int required = safety_max_int(safety_max_int(BP_HOST_CURVATURE_STATE.desired_last - max_curvature_delta_relaxed_can,
                                                 highest_desired_curvature_error), -max_curvature_relaxed_can);
      highest_desired_curvature = safety_min_int(highest_desired_curvature, required);  // lower the upper limit to that
    } else {  // last command was inside the band:
      // inside the band, a command stays inside it, but never past what the controller can reach (its row's cap), as
      // the wind-up branches above: in a curve the car takes harder than the cap (a low row cap, the car speeding up),
      // the band's inner edge lies past the cap, and the controller's command at the cap is the closest it can come
      // stay inside the band (upper side), but never beyond the cap
      highest_desired_curvature = safety_min_int(highest_desired_curvature, safety_max_int(highest_desired_curvature_error, -max_curvature_relaxed_can));
      // stay inside the band (lower side), but never beyond the cap
      lowest_desired_curvature = safety_max_int(lowest_desired_curvature, safety_min_int(lowest_desired_curvature_error, max_curvature_relaxed_can));
    }
    // violation if the command is outside the limits
    violation = safety_max_limit_check(desired_curvature, highest_desired_curvature, lowest_desired_curvature);
  }
  return violation;  // result
}
#endif

// ===== the shared rules for one steering frame (curvature + path angle) =====
static inline bool ford_bp_path_cmd_checks(int desired_curvature, int desired_path_angle, bool steer_control_enabled,
                                           bool refused, const FordBpPathLimits *limits) {
  // Lower than ISO 11270 lateral jerk limit, which is 5.0 m/s^3
  // jerk limit, ~3.6 m/s^3
  static const float BP_MAX_LATERAL_JERK = 3.0 + (EARTH_G * AVERAGE_ROAD_ROLL);  // ~3.6 m/s^3
  // After the safety mode is set no steering frame is accepted until an inactive frame has gone out and this long
  // after it: the ranges start at zero whatever the module was sent before, and the inactive frame is what makes the
  // module drop its copies to zero (within 24 ms on eight modules and 28 ms on the 2021-22 Mach-E, confirmed, from when
  // the module takes the frame; the 2024-26 F-150's largest case estimated, not confirmed; the time from the bus until
  // the module takes the frame not confirmed), so the ranges need no module's own frame time-out; and the speed samples the cap is read at are zero until six
  // have come in (120 ms at 0x415's ordinary 20 ms). 28 + 120 ms, rounded up (core/limits.py INIT_HOLD). The gate is that
  // time since the first admitted inactive frame and six speed samples received since the mode was set (ford.h
  // ford_bp_rx_hook), so a late or missing speed message can't leave the cap read at zero speed; the module's readiness
  // is not an input to it; 2 s before
  static const uint32_t BP_INIT_HOLD_US = 150000U;  // 0.15 s hold after start-up

  const BP_HOST_CURVATURE_LIMITS *base = &limits->base;  // comma's base limits
  FordBpLateralState *state = &BP_HOST_STATE.path_check;  // the tracked state
  const FordBpGainCurve *curve = state->curve;  // this module's gain curve (NULL = no path angle)
  const float fudged_speed = safety_max_float((safety.vehicle_speed.min / VEHICLE_SPEED_FACTOR) - 1.0, 1.0);  // lowest recent speed sample minus 1 m/s (at least 1 m/s)
  const float c = (float)desired_curvature;  // this frame's curvature, as a number
  const float p = (float)desired_path_angle;  // this frame's path angle, as a number
  // a frame the caller refuses never reaches the module: it is not the last frame sent, and the next ramp starts from zero
  bool violation = refused;  // start with whatever the caller already refused

  BP_HOST_SPEED_MISMATCH_CHECK();  // (host check that its speed readings agree)

  // *** where the module's copies can be: each end of a range moved toward the last frame it was sent, at its rate,
  // for the time since (that frame and zero are always inside its range) ***
  const uint32_t ts = safety_ts;  // now, microseconds (the hook's own time, the same in both state copies)
  const float elapsed = (float)safety_get_ts_elapsed(ts, state->ts) / 1e6;  // seconds since last frame
  state->ts = ts;  // remember now
  if (!state->started && state->inactive_sent) {  // not started yet but the first inactive frame has gone out...
    // ...started once 0.15 s have passed since it and six speed samples are in
    state->started = (safety_get_ts_elapsed(ts, state->init_ts) >= BP_INIT_HOLD_US) && (state->speed_samples >= (uint32_t)MAX_SAMPLE_VALS);
  }
  violation |= steer_control_enabled && !state->started;  // a steering frame before the hold is over is refused
  if (curve != NULL) {  // path-angle modules:
    const float curvature_step = curve->curvature_rate * elapsed * base->curvature_to_can;  // how far the curvature copy could have moved since last frame
    const float path_angle_step = curve->path_angle_rate * elapsed * limits->path_angle_to_can;  // how far the path angle copy could have moved
    // low end of curvature range moves toward the last frame sent (keeping it and zero inside)
    state->curvature_low = ford_bp_min_float(state->curvature_low + curvature_step, ford_bp_min_float((float)state->curvature_sent, 0.0f));
    state->curvature_high = safety_max_float(state->curvature_high - curvature_step, safety_max_float((float)state->curvature_sent, 0.0f));  // high end likewise
    // low end of path angle range likewise
    state->path_angle_low = ford_bp_min_float(state->path_angle_low + path_angle_step, ford_bp_min_float((float)state->path_angle_sent, 0.0f));
    state->path_angle_high = safety_max_float(state->path_angle_high - path_angle_step, safety_max_float((float)state->path_angle_sent, 0.0f));  // high end likewise
  }
  // and where they can be once the module has this frame
  const float curvature_low = ford_bp_min_float(state->curvature_low, c);  // curvature range including this frame
  const float curvature_high = safety_max_float(state->curvature_high, c);  // (upper)
  const float path_angle_low = ford_bp_min_float(state->path_angle_low, p);  // path angle range including this frame
  const float path_angle_high = safety_max_float(state->path_angle_high, p);  // (upper)

  if (BP_HOST_LAT_ALLOWED() && steer_control_enabled) {  // steering allowed and this frame asks to steer:
    // *** signal ranges ***
    violation |= safety_max_limit_check(desired_curvature, base->max_curvature, -base->max_curvature);  // curvature within the signal range
    violation |= safety_max_limit_check(desired_path_angle, limits->max_path_angle, -limits->max_path_angle);  // path angle within the signal range
    // and the most curvature signal this module may be sent (generated: ford_gain_curves.h curvature_max). Its preview
    // time falls with its copy of the curvature signal, which moves only toward the frames; where its preview distance
    // steps as that time falls past a point (BC with PL3V-14D007-CB: its gain steps at once, confirmed), the signal
    // is held so its time never gets there (core/limits.py window)
    if (curve != NULL) {  // path-angle modules:
      const float max_curvature_signal_f = curve->curvature_max * base->curvature_to_can;  // the most, in wire steps
      const int max_curvature_signal = (int)max_curvature_signal_f;  // truncated: core/limits.py GainCurve.curvature_max_can
      violation |= safety_max_limit_check(desired_curvature, max_curvature_signal, -max_curvature_signal);  // curvature within it
    }

    // *** implied curvature, in curvature wire steps ***
    // The gain falls with speed, and one assumed too low lets through more than a module with a higher gain should
    // get: read at the lowest recent speed sample. The controller reads it 1 m/s lower still.
    const float gain = ford_bp_path_angle_gain_max(safety.vehicle_speed.min / VEHICLE_SPEED_FACTOR) *  // largest gain at the lowest recent speed, in wire-step units
                       base->curvature_to_can / limits->path_angle_to_can;
    const int implied = ROUND(c + (gain * p));  // total curvature the module would steer for (curvature + gain x path angle)
    const int implied_last = ROUND((float)BP_HOST_CURVATURE_STATE.desired_last + (gain * (float)state->path_angle_last));  // the same for the last command

    // *** lateral accel limit, on the curvature signal and on the implied curvature ***
    const float max_curvature = limits->max_lateral_accel / (fudged_speed * fudged_speed);  // cap on curvature: a_lat / v^2
    const int max_curvature_can = (max_curvature * base->curvature_to_can) + 1.;  // in wire steps (+1 allowance)
    violation |= safety_max_limit_check(desired_curvature, max_curvature_can, -max_curvature_can);  // curvature signal within the cap
    violation |= safety_max_limit_check(implied, max_curvature_can, -max_curvature_can);  // total curvature within the cap
    // and on the most the module's copies can steer for once it has this frame: no higher than the cap (with the half
    // step the implied curvature's rounding allows), or than what they could already steer for
    const float cap = (float)max_curvature_can + 0.5f;  // cap plus a half step for rounding
    const float copies_high = state->curvature_high + (gain * state->path_angle_high);  // most the copies could already steer for (upper)
    const float copies_low = state->curvature_low + (gain * state->path_angle_low);  // most the copies could already steer for (lower)
    violation |= (curvature_high + (gain * path_angle_high)) > safety_max_float(cap, copies_high);  // upper: no more than the cap, or what the copies already could
    violation |= (curvature_low + (gain * path_angle_low)) < ford_bp_min_float(-cap, copies_low);  // lower: likewise

    // *** lateral jerk limit, on both ***
    const float max_curvature_rate_sec = BP_MAX_LATERAL_JERK / (fudged_speed * fudged_speed);  // jerk in curvature per second at this speed
    const float max_curvature_delta = max_curvature_rate_sec / (float)base->frequency;  // per frame (20 Hz)
    const int max_curvature_delta_can = (max_curvature_delta * base->curvature_to_can) + 1.;  // in wire steps (+1 allowance)
    // curvature may move at most one jerk step from the last command
    violation |= safety_max_limit_check(desired_curvature, BP_HOST_CURVATURE_STATE.desired_last + max_curvature_delta_can,
                                        BP_HOST_CURVATURE_STATE.desired_last - max_curvature_delta_can);
    violation |= safety_max_limit_check(implied, implied_last + max_curvature_delta_can, implied_last - max_curvature_delta_can);  // total curvature likewise

#ifdef BP_HOST_CURVATURE_BAND_LIMITS
    // *** curvature error from measured, on a row without path angle ***
    if (curve == NULL) {  // rows without path angle:
      violation |= ford_bp_curvature_band_violation(desired_curvature, max_curvature_delta_can, limits->max_lateral_accel, base);  // comma's band rule
    }
#endif

    // *** real time rate limit check ***
    violation |= BP_HOST_RT_CURVATURE_RATE_CHECK(*base);  // comma's timing-based rate check
  }
  BP_HOST_CURVATURE_STATE.desired_last = desired_curvature;  // remember this curvature as the last command
  state->path_angle_last = desired_path_angle;  // remember this path angle

  // Curvature and path angle must be 0 while not steering
  if (!steer_control_enabled) {  // not steering:
    violation |= (desired_curvature != 0) || (desired_path_angle != 0);  // both must be exactly zero
  }

  // No steering allowed when controls are not allowed
  violation |= !BP_HOST_LAT_ALLOWED() && steer_control_enabled;  // steering while the panda doesn't allow it is refused

  // the module gets this frame only if it passes; its copies move toward it from here
  if (!violation) {  // frame passed:
    // the hold runs from the first inactive frame that goes out
    if (!steer_control_enabled && !state->inactive_sent) {  // first inactive frame...
      state->inactive_sent = true;  // ...note it
      state->init_ts = ts;  // ...start the 0.15 s hold timer
    }
    state->curvature_low = curvature_low;  // copies' ranges now include this frame
    state->curvature_high = curvature_high;  // (upper)
    state->path_angle_low = path_angle_low;  // (path angle lower)
    state->path_angle_high = path_angle_high;  // (path angle upper)
    state->curvature_sent = desired_curvature;  // last frame sent to the module
    state->path_angle_sent = desired_path_angle;  // (path angle)
  }

  // the next ramp starts from zero
  if (violation || !BP_HOST_LAT_ALLOWED()) {  // refused, or steering not allowed:
    BP_HOST_CURVATURE_STATE.desired_last = 0;  // last command goes to zero (next ramp starts from zero)
    state->path_angle_last = 0;  // (path angle too)
  }

  return violation;  // true = refuse
}
