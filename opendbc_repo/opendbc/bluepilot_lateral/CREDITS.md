# Credits

The BluePilot Ford lateral library: Ford's four-signal lateral control in curvature and angle
modes, the CAN messages that carry it, and the panda safety that checks it. Everything here is
under the MIT terms in [LICENSE](LICENSE).

## Contributors

- **Alan Polk (`alan-polk`)**: principal author of the curvature and angle controllers, the
  human-turn behavior, the angle-mode side channel and its panda safety, and the lane centering
  trim; with Jacob Neulight, the firmware-table lateral control ("Database Tuning": `core/`,
  `layer/` and the panda check in `safety/`).
- **tonesto7**: the CAN message builders and BluePilot's early releases.
- **John Christman**: lateral integration, platform data, and the angle-mode anti-stall work.
- **Jacob Neulight**: the steering-pinion curvature measurement and its panda safety, the
  shadow-curvature measurement, and with Alan Polk the firmware-table lateral control: the
  per-module table rows, gain curves and limit tables, and the panda check built on them.
- **Blue Genie (`blue-genie`)**: the split of BluePilot's lateral control into opendbc that this
  library grew from.
- **ghbarker**: the lane centering trim's confidence blend, fallback, filter and rate limit.
- **Nathan Ingraham**: the angle-mode high-speed damping adjustment.
- **Praeuner**: the angle-mode damping range.
- **OneFast440**: the early Ford safety declarations.
- **nitrobass24**: the library's structure, its inputs and settings plumbing, and the safety tests
  and CI.

## Third-party code

### comma.ai's opendbc

MIT, Copyright (c) 2020, Comma.ai, Inc.

- `can/fordcan_ext.py`: `create_lat_ctl_msg` and `create_lat_ctl2_msg`, comma's Ford lateral
  message builders from `opendbc/car/ford/fordcan.py`, with ramp-type and precision parameters
  added.
- `safety/classic/lateral.h`: the measured-table rate check, curvature-error band and lateral-accel
  cap, from comma's earlier checks in `opendbc/safety/lateral.h`, and `ford_bpc_curvature_cmd_checks`,
  adapted from comma's `steer_curvature_cmd_checks`.
- `safety/classic/ford.h`: the rate-of-change shape of the path angle and path offset checks, the
  curvature-error band in the shadow-curvature check, and the message-rate formula.
- `safety/lateral.h`: firmware control's curvature check, comma's `steer_curvature_cmd_checks`
  (its cap, jerk limit and band around the measured curvature), for a steering module without a
  steer power signal.
- `classic/lateral_curv_ext.py`: `apply_ford_curvature_limits_ext`, adapted from comma's
  `apply_ford_curvature_limits`, with its road-roll and lateral-accel constants.
- Small pieces: the message packing (`classic/controller.py`, `core/carcontroller_ext.py`), the
  yaw-rate curvature measurement (`classic/controller.py`, `layer/lateral.py`), and the model
  time-index formula (`host_types.py`).
- The BluePilot safety tests start from comma's Ford safety test skeletons.

### StarPilot

MIT, Copyright (c) 2026, firestar5683 and StarPilot contributors

- `classic/lane_center_trim.py`: the lane-centering core (the correction formula, lookahead clip,
  lane-line probability, std and width gates, the 0.004 correction limit and the lane-line
  handling), ported from StarPilot's `selfdrive/controls/lib/lane_centering.py`
  (`LaneCenteringController`, originally by jc01rho). The confidence blend, fallback, filter and
  rate limit are BluePilot's.
