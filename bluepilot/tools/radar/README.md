# BluePilot raw-radar tools (CAN-FD Fords)

The code on the car lives in `bluepilot/selfdrive/controls/radar/`:

| File | What it does |
|---|---|
| `mrr_tracker.py` | Decodes the raw Delphi MRR detections (`FORD_CADS_64`, 22 frames per 20 Hz scan on the radar bus) and tracks them: merge detections per object, persistent IDs, confirm 6 of 10 scans, drop after 10 misses. Raw IDs start at 1,000,000. |
| `lead_match.py` | radard lead matching for many tracks: clamp the big models' lead stds (~6e4), gate before picking, keep the matched track per lead (sticky), and no low-speed lead from a raw track alone. Installed only in the BluePilot radard process. |
| `radard_bp.py` | The radard loop when `BPRawRadar` is on: raw tracks + card's Steer_Assist_Data point into the stock `RadarD`, on the little cores. |

`openpilot/selfdrive/controls/radard.py` hands over to `radard_bp.main()` when `raw_radar_enabled(CP)`
(CAN-FD Ford, radar not disabled, `BPRawRadar` set). With the param off, nothing changes.

## Why

openpilot's CAN-FD Ford mode reads only the one object Ford's collision-mitigation system picks
(`Steer_Assist_Data`). It skips stopped cars far ahead, so those leads are camera-only and the camera
needs seconds to tell "stopped" from "slow": late, hard braking (route 52e t=257, a stopped car first
seen at 117 m was only recognized as stopped at 67 m). The raw radar had it from ~150 m, closing at
exactly vEgo.

## Tools

```bash
# replay one route both ways (ROUTE_DIR holds <route>--<n>/rlog.zst segment folders)
python -m bluepilot.tools.radar.radar_replay ROUTE_DIR out/52e_logged.npz --mode logged
python -m bluepilot.tools.radar.radar_replay ROUTE_DIR out/52e_bp.npz --mode bp
# compare every <name>_logged / <name>_bp pair in a folder
python -m bluepilot.tools.radar.compare out/
```

`logged` replays the logged radarTracks through the real RadarD (parity with the logged radarState:
99.4% lead presence, 99.6% radar flag). `bp` runs exactly what `radard_bp` runs on the car.

## Results (2026-11-10, Mach-E, 15 drives, 163 min moving, highway + city)

| | Today (Steer_Assist_Data) | BluePilot raw radar |
|---|---|---|
| Lead frames backed by radar | 84.4% | 97.9% |
| Radar <-> vision switches per min | 3.6 | 1.4 |
| Leads only BP has (phantoms) / only today has (lost) | | 0 / 0 |
| Seconds a radar lead was known stopped while today's lead still read as moving | | 20.7 |

Other CAN-FD Fords (CAN-only logs, raw track vs. each truck's own Steer_Assist_Data object):
F-150 Lightning 99.2-99.7% matched, F-150 97.8-99.6%, Mach-E (another owner) 99.4-99.9%,
Ranger 88.7-100%; range within 0.3-0.8 m (p95 < 2 m), closing speed within 0.03-0.15 m/s.
CAN Fords (Explorer, Escape, Bronco Sport, Maverick, Focus) use the 8-byte CAN MRR format and
upstream's parser; this does not apply to them.

CPU: the tracker takes 2.7 ms per scan on a comma little core (5% of one core at 20 Hz).

## In-lane nudge (lane_nudge.py, BPLaneNudge)

Moves the car up to 0.30 m toward the clear side of its lane while passing a truck or other long vehicle in the
next lane, like BlueCruise. `radard_bp` runs the policy on the raw tracks (`MrrTracker.side_tracks`: near-edge
return and peak amplitude per track) and publishes `laneNudgeBP` at 20 Hz, always (shadow) when `BPRawRadar` is
on. modeld passes the offset to Blendful, which shifts its lane-center target, so the nudge rides on Blendful's
trust, yield and jerk limits and adds no steering path. Steering needs `BPLaneNudge` and `Blendful`.

```bash
# Phase 0 data: moving detections, lane lines, blind-spot flags per segment
python -m bluepilot.tools.radar.nudge_extract ROUTE_DIR OUT_DIR
# the policy over whole routes, exactly as on the car
python -m bluepilot.tools.radar.nudge_replay OUT_DIR ROUTE_DIR [ROUTE_DIR ...]
```

Offline results (2026-12-01, Mach-E, 8 highway drives, 12.9 h, 8.3 h engaged on the highway):

| | |
|---|---|
| Lateral scatter of a track about its 1 s mean | 0.10 m median, 0.14 m p90 |
| Left/right sign | a vehicle on a side lights that side's blind-spot flag 70% of the time vs 8.5% the other side |
| Size: amplitude (RCS) | does NOT separate trucks from cars (camera-labeled sample of 48) |
| Size: chain length of same-speed returns along the side | trucks 9.7-31 m, cars 3.1-5.4 m (threshold 8 m) |
| Nudge events | 13.7 per engaged highway hour, median 7.7 s, median peak 0.20 m, 94% large vehicles |
| Camera check of sampled events | real truck on the matching side in nearly all; misses were night/tunnel frames or the hold phase |
| BoundaryAlert_* (0x4E0-0x4E7) while driving | all-zero frames from the camera; no side-target data |

Cars do not trigger (car-only events were mostly a truck ahead in our own lane seen at its corner).
