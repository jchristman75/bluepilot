/**
 * BluePilot Ford lateral-control extensions: the library's mutable safety state.
 * The host keeps one FordBpSafetyState in each of its redundant safety state copies (upstream's SafetyState,
 * as `bp`), so both copies run every check on their own state and the redundancy check compares it. The
 * library reaches it through BP_HOST_STATE (lateral_declarations.h). Only standard types here, and pointers to the
 * library's own tables by their tags: the host includes this from its declarations, before its own types exist.
 * Two checks keep state here, at most one of them running: BluePilot's own lateral (classic/) and firmware control.
 */

#ifndef BLUEPILOT_LATERAL_SAFETY_FORD_STATE_H
#define BLUEPILOT_LATERAL_SAFETY_FORD_STATE_H

#include <stdbool.h>
#include <stdint.h>

// firmware control's tables (lateral_declarations.h), named here so its state can point at the rows car init picks
struct FordBpGainCurve;   // a steering module's own path angle gain curve and rates
struct FordBpLimitTable;  // a steering module's own lateral acceleration limit by speed

// firmware control's path command check (lateral.h ford_bp_path_cmd_checks): where the steering module's own copies of
// the curvature and path angle signals can be, the last frame it was sent and the start-up hold. Reset at init.
typedef struct {
  const struct FordBpGainCurve *curve;  // this car's steering module's gain curve, from the startup bits; NULL: no path angle
  int path_angle_last;           // the last path angle command, wire steps, beside the host's last curvature command
  float curvature_low;           // where the module's own copies of the two signals can be, wire steps: it moves each
  float curvature_high;          // toward the last frame it was sent at its own rate, or drops it to zero, so a copy
  float path_angle_low;          // can be anywhere between where it was, that frame and zero (low <= 0 <= high)
  float path_angle_high;
  int curvature_sent;            // the last frame the module was sent, wire steps
  int path_angle_sent;
  uint32_t ts;                   // when the ranges were last moved, us
  uint32_t init_ts;              // when the first inactive frame since the safety mode was set went out, us
  uint32_t speed_samples;        // speed samples the host took since the mode was set, counted up to its six (ford.h ford_bp_rx_hook)
  bool inactive_sent;            // an inactive frame went out since the mode was set: the module has dropped its copies
  bool started;                  // the hold after that frame is over, and the six speed samples are in
} FordBpLateralState;

typedef struct {
  // BluePilot's own lateral (classic/): its state
  // last commanded values for the path_angle / path_offset rate-of-change checks
  int desired_path_angle_last;
  int desired_path_offset_last;
  // angle mode's shadow curvature from Lane_Assist_Data1, wire units, scale 1e-6 1/m (LANE_ASSIST_DATA1.md)
  int16_t shadow_curvature_raw;
  // row of ford_bpc_pinion_geometry for the pinion angle_meas source, 0 (the invalid row) while it is off
  uint8_t pinion_geometry_index;
  bool lateral;             // SP safety-param bit 5 (without bit 6): classic's 4-signal lateral checks instead of stock
  bool pinion_curvature;    // the pinion angle_meas source is on (bit 0, with a valid geometry index)
  bool angle_mode_engaged;  // angle mode, from Lane_Assist_Data1's unused bits
  // firmware control (ford.h): its state
  bool firmware;                          // startup bit 6: firmware control's check runs instead of the host's stock one
  const struct FordBpLimitTable *limit;   // the CAN FD lateral acceleration table the startup bits name; NULL: comma's cap
  FordBpLateralState path_check;          // the path command check's ranges, last command and timers
} FordBpSafetyState;

#endif  // BLUEPILOT_LATERAL_SAFETY_FORD_STATE_H
