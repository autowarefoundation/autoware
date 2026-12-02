# Steering smoothness: closed-loop study and trajectory stitching

> **Status 2026-12-02: stitching was removed again.** On the car it caused steering oscillations at the start of every ride and did not feel better than without it afterwards. The bridge is back to smoothing and resampling only (fork PR `fix/remove-stitching`). The study below is kept as a record of the simulation results, which did not predict the start-of-ride oscillation.

State 2026-11-28. Question: why is the steering in the car not smooth, and what can the trajectory generation do about it
without changing the UDP interface to the MABX?

## Setup (single machine, ad-hil branch `feature/smooth-study`, `tools/smooth/README.md`)
- Autoware plans: standard `planning_simulator.launch.xml` of this repo, Ioniq 5 vehicle, recorded
  `/planning/trajectory` (10 Hz) on the campus map (two parts of `campus_ost_lanelet_1903750`: 215 m and 226 m, up to
  8 m/s, 90 deg turn, curves, two hairpins) and the sample map (straight, and a pass of a parked car).
- Chain: the real code of `autobox_trajectory_bridge.py` and `autobox_udp_sender.py` produces the exact AWTJ packet
  (44444, 1016 B) from those plans and the current pose of the simulated car, every 0.1 s.
- Controller and vehicle: the original 6 DoF Simulink model with its Enhanced Stanley (curvature feed-forward,
  yaw-rate term, steering actuator) = the MABX tracking controller; the Planner snippet is not used, the decoded packet
  goes to the Stanley directly. VDC and plant unchanged. Runs faster than real time.
- Limits: Autoware is replayed (selected by the car's progress), not in the loop; no localization noise, no transport
  latency.

## Findings
1. **Autoware's replanning reaches the steering directly.** From one plan to the next, Autoware's path at the car moves
   by 28 mm (p95, max 22 cm) laterally and 9 mrad (p95, max 120 mrad) in heading, mostly in curves at low speed. The
   bridge and the sender pass every plan straight through, so each new packet is a step in the Stanley's lateral
   error, heading error and curvature. The controller is sensitive: at 5 m/s, 1 mm lateral jump is about 0.2 deg and
   1 mrad heading jump about 0.6 deg at the steering wheel. Open loop this is a steering-wheel step of 11-15 deg (p95)
   per packet; closed loop 6 direction reversals per second and spikes of 1400-2100 deg/s.
   The sender's own re-sampling (the window starts at the car every packet) is small: 0.85-0.9 deg (p95).
2. **float32 coordinates.** x and y go into the packet as float32. On the sample map (y ~ 73,900 m) that is a 7.8 mm
   grid: a +-1 deg steering-wheel sawtooth on a straight. The campus map (LocalCartesian, coordinates < 200 m) is not
   affected (0.015 mm). Any map with large coordinates (MGRS) would be; the packet format is fixed, so keep the
   local map frame small.
3. **Hairpins beyond the steering limit.** Autoware plans curvatures of 0.28-0.35 1/m in the two campus hairpins; the
   Ioniq 5 can drive 0.235 1/m (`max_steer_angle` 0.615 rad). The steering saturates for 5-9 s and the car cuts the
   hairpin by up to 0.9-1.9 m. Not a smoothness issue (excluded from the KPIs below), but a planning issue.
4. **Speed flicker changes the curvature feed-forward.** The Stanley takes `kappa_ff` at `t(sp) + 0.37 s`. When
   Autoware's speed profile flickers between "go" and "stop 4 m ahead" (boundary departure prevention on the narrow
   campus roads), the time column and with it the look-ahead point jump: up to 37 deg at the steering wheel. This is
   left as it is: a stop must never be delayed.

## Change: stitching in `autobox_trajectory_bridge.py` (autoware_launch fork, branch `feature/trajectory-stitching`)
Near the car the previous output path is kept (same geometry in the map frame); a new plan only enters ahead of it:
keep `max(2 m, 0.5 s * v)`, then a quintic lateral blend over `max(16 m, 4 s * v)`. Heading and curvature of the blended
path are computed exactly (offset curve), the speed profile is Autoware's. Reset to the plain plan: first plan, gap
> 1 s, reverse, car > 1.5 m off the previous path, heading > 30 deg off, no overlap. Parameters `stitch_*` in
`autobox_link.launch.xml`; on for the standard stack, **off for the MRM stream** (see below). Self-test:
`autobox_trajectory_bridge.py --selftest` (14 checks, 6 more for the stitching). Cost: ~6 ms per plan.

## Results (closed loop, v > 1 m/s, saturated hairpins excluded)
| Run | steering-wheel rate RMS [deg/s] | rate max [deg/s] | acceleration RMS [deg/s2] | part > 1 Hz RMS [deg] | direction reversals [1/s] | lateral jerk p95 [m/s3] | path deviation p95 [m] |
|---|---|---|---|---|---|---|---|
| campus, today | 131 | 2105 | 9100 | 4.0 | 6.3 | 0.32 | 0.28 |
| campus, stitching | 40 | 1258 | 2130 | 1.0 | 1.3 | 0.21 | 0.26 |
| campus2, today | 81 | 1388 | 4350 | 2.1 | 6.3 | 0.69 | 0.094 |
| campus2, stitching | 51 | 427 | 350 | 0.52 | 1.4 | 0.65 | 0.091 |

Blend length sweep (campus / campus2, part > 1 Hz RMS in deg): 2 s 1.95 / 1.35, 3 s 1.11 / 0.66, **4 s 1.01 / 0.52**,
5 s 1.04 / 0.50. A longer keep zone (1 s) brings nothing. The remaining campus maximum (1258 deg/s) is the speed flicker
of finding 4.

Counter-check, parked car passed by Autoware's avoidance (sample map, 0.4 m shift at up to 8 m/s): minimum clearance
0.737 m today and 0.737 m with every blend length (3, 4, 5 s); path deviation while moving 0.10 m in all runs.

The bridge node was run in the planning simulator (campus, 64 s to the goal): no reset, no error, no timing warning.

![steering wheel, campus2](img/steering_stitching_campus2.png)

## Open
- **MRM stream:** the same stitching would also remove the re-anchoring of `/mrm/trajectory` at the ego every 20 Hz
  cycle after the trigger (the planner then acts as a 20 Hz lateral controller). Before switching it on for source 2,
  MRM-001/002 must be checked at the bridge output (at the switch the kept part is the previous MRM output, 50 ms old)
  and the MRM scenarios rerun.
- Remaining 10 Hz ripple of +-10-20 deg/s in the steering rate: the sender starts its window at the car in every packet
  (open loop 0.85 deg p95). A sample grid fixed along the path would remove it, but changes the documented
  "car at index 6" property of the packet: to be agreed with the MABX side.
- On the car: compare the steering with and without stitching on the same route (`stitch_enable` parameter).
