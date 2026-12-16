# BluePilot lateral

BluePilot's Ford lateral control as a library an opendbc fork mounts at `opendbc/bluepilot_lateral/`: two controllers and the choice between them, a table of Ford steering modules, the read that tells which module a car has, the CAN messages, and the panda safety that checks them.

## Who steers

Chosen once, at car start, from two settings and the steering module's row (`core/values_ext.ford_safety_param`); the panda is told then which of its checks to run. Users see the setting `FordPrefFirmwareLateral` as **"Database Tuning"** (the table of modules is "BluePilot's database" to them); this code calls what it turns on *firmware control*.

| | "Database Tuning" off (the default) | on, the module has a row | on, no row (no answer, unknown, kept on the fallback) |
|---|---|---|---|
| steers | BluePilot's own lateral (`classic/`, bp-dev's) | firmware control (`core/`) | BluePilot's own lateral (`classic/`) |
| tuning | all of BluePilot's lateral settings | none (a host grays them out) | all of BluePilot's lateral settings |
| panda | its check (`safety/classic/`), startup bit 5 | the module's own bound (`safety/ford.h`), bit 6 and bits 7-11 | its check, bit 5 |

"Disable BP Lateral Control" on: the host's stock command on the host's stock check, either way. The module's part numbers are read at every start and shown whichever steers. With firmware control on, a module the table marks not supported runs dashcam only; with it off, BluePilot's own lateral steers it.

`classic/` is bp-dev's lateral moved from BluePilotDev/bluepilot-lateral `fc63ddac0` (curvature and angle mode, the lane-centering trim, the pinion yaw source, every setting), with these changes, none of which depends on the module's table row (listed in `classic/controller.py`): the driver's own turn sends the inactive frame in both modes (classic's own detector, `classic/human_turn.py`), lateral follows the panda, "Disable BP Lateral Control" is read at car start only, and the angle-mode bits ride the host's own Lane_Assist_Data1 (Ford's own lane keeping while openpilot isn't steering). Its panda check measures the curvature on 0x091 (or the pinion), as bp-dev's does.

**This is a modified Ford safety model.** With BluePilot lateral on, the panda bounds the steering command by lateral acceleration and lateral jerk, comma's numbers, and keeps comma's band around the measured curvature only on a module whose row has no path angle (measured on the brake module's compensated yaw rate, 0x077, on a host that measures there); path angle may steer, inside the same bounds, on a steering module whose table row has path angle switched on, and is refused on every other. A fork chooses whether to ship it. With it off, the host's stock Ford safety runs unchanged.

## How firmware control steers

Every Ford it steers is steered by curvature, from the planner's desired curvature alone. What else happens depends on the steering module (PSCM) the car answers with at start:

| level | when | what is sent |
|---|---|---|
| fallback | the module didn't answer, or its part numbers have no table row | curvature, with comma's stock ramp type and precision |
| curvature | a row whose numbers come from the module's own calibration | curvature, with the row's constants, inside the module's own lateral acceleration limit |
| full | a row confirmed against the module itself or on a drive | the same; on a row whose path angle switch is on, curvature moves at the module's own rate and path angle carries the rest of the request in the module's own gain. The switch is on only for a row whose preview and rates are in the row and whose module's whole steering step and inactive frame were confirmed against the module (`tests/test_strategy.py`), and off on every other |
| not supported | a row that says the module takes no lane message built here | nothing: the host runs the car dashcam only. The 2024 Transit's row (KK21-14D003-AM, no lane centering) is the one today |

Path offset and curvature rate are always sent inactive.

- `core/strategy.py`: the table, keyed on the module's strategy (F188) and data file (F10A), exact matches only. Ford changes both over the air.
- The steering module's part numbers come from Ford's firmware query (`car/ford/values.py`: F188, and F10A and F124 logged), never cached for a Ford (`car/car_helpers.py`). Both are BluePilot's Ford car code's (ford-op/opendbc `bp-full`): on a host without them no row matches ([HOSTS.md](HOSTS.md), At car start).
- `core/carcontroller_ext.py`: the controller. `core/request.py`: when to ask the module at all. `core/limits.py`: the panda's window, as the controller sees it. `core/module_tables.py`: every row's numbers and the panda's tables, generated from each module's own calibration (never edited by hand).
- `can/fordcan_ext.py` and `core/carcontroller_ext.py` `_frame`: how a lane message is built and packed.
- `layer/`: what BluePilot adds over the core: `layer/lateral.py` (the host-facing object: inputs, restart, status) and `layer/health.py` (what the module says: Denied, or its inputs Faulty). The core imports nothing of it.
- `safety/`: the panda's check and its tests. The real car controller against the compiled check (`safety/tests/sim_ford_bluepilot_window.py`) runs in a job of its own ([HOSTS.md](HOSTS.md), Running the tests).

## Using it

- [HOSTS.md](HOSTS.md): what a host provides, the hook sites, and how to run the tests.
- [FORKS.md](FORKS.md): how a fork takes the library: a submodule or a stamped copy, and working with BluePilot.
- [can/LANE_ASSIST_DATA1.md](can/LANE_ASSIST_DATA1.md): the Lane_Assist_Data1 bits angle mode uses.
- [CREDITS.md](CREDITS.md) and [LICENSE](LICENSE) (MIT).

History before 2026-09-15 lives in [BluePilotDev/bluepilot](https://github.com/BluePilotDev/bluepilot).
