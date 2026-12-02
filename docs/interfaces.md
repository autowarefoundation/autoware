# Interfaces

## Architecture: one MRM core, two platform adapters
The MRM core is identical in simulation and on the car. Only the adapters differ.

```
map, GNSS localization, perception, /mrm/trigger
   -> mrm_route_generator -> Autoware planning (built-in) -> /planning/trajectory
   -> mrm_stop_planner -> /mrm/trajectory (+ /mrm/status)

SIM adapter:  fake_nominal -> sim_trajectory_mux (switches on trigger) -> Autoware control -> simulator
CAR adapter:  autobox_trajectory_bridge (input /mrm/trajectory) -> autobox_udp_sender -> MABX (trajectory 44444, status 44445)
              /mrm/trigger -> mrm_trigger_udp_sender -> MABX (trigger 44455)
```

## Core interfaces
| Topic | Type | Direction |
|---|---|---|
| `/localization/kinematic_state` | `nav_msgs/Odometry` | in (GNSS-based ego pose and speed) |
| `/planning/trajectory` | `autoware_planning_msgs/Trajectory` | in (Autoware planning output) |
| `/mrm/trigger` | `std_msgs/Bool` | in: the trigger *request* (RViz "Set Emergency" button or `ros2 topic pub`, sim and car). `false` withdraws it (disarm) |
| `/mrm/triggered` | `std_msgs/Bool` | out of the trigger gate (10 Hz): the request *takes effect* (route frozen, stop latched, switch command to the MABX). `/mrm/trigger_status` (`DiagnosticStatus`: idle / pending + reason / triggered) |
| `/mrm/trajectory` | `autoware_planning_msgs/Trajectory` | out |
| `/perception/object_recognition/objects` | `autoware_perception_msgs/PredictedObjects` | in (static objects for the footprint check, MRM-008) |
| `/mrm/status` | `diagnostic_msgs/DiagnosticStatus` (see below) | out, diagnostics only |

The core must not contain sim-only or car-only code. All new topics use the `/mrm/` prefix.

## Car side (existing, in `src/launcher/autoware_launch/vehicle/ioniq5_vehicle_launch`)
- `autobox_trajectory_bridge.py`: Autoware trajectory -> resampled and smoothed `ControllerTrajectory` on `/HI5/autoware_controller_trajectory`. For the MRM its `input_topic` is `/mrm/trajectory` (default today: `/planning/trajectory`).
- `autobox_udp_sender.py`: 31-point UDP packet to the MABX (10.0.10.20:44444), and the trajectory status packet (44445, see below).
- `autobox_trajectory_bridge.py` only smooths the first `max_output_length_m` (60 m; the packet reaches at most 24 m ahead, Autoware's trajectory starts a few m behind the car), which keeps the load low.
- `vehicle_status_publisher.py`: reports AUTONOMOUS/DRIVE permanently, so Autoware plans as if engaged while the MABX drives.
- Localization is GNSS-based (`sensor_kit/ioniq5_sensor_kit_launch`). We assume it is always available.
- The built-in Autoware MRM must not interfere with the MRM trajectory: in the MRM stack its comfortable stop does not limit the planned velocity (`autoware_mrm_comfortable_stop_to_planning:=false`, set by `mrm.launch.xml` / `mrm_planning_simulator.launch.xml`).

## Network isolation on the car
The nominal AD system is ROS 2 on the same network. Run the MRM Autoware in its own `ROS_DOMAIN_ID` / CycloneDDS config (`config/cyclonedds.xml`) so that generic Autoware topics (`/planning/*`, `/control/*`, ...) don't collide. Only UDP to the MABX crosses over (trajectory, status, trigger).

## Route generator (`mrm_route_generator`)
- The nominal goal is unknown, so the route follows the current lane (straight successors preferred) for `route_length_m` (200 m) and ends `goal_back_m` before the end of the last lanelet.
- Autoware refuses goals whose footprint leaves the lane. The route therefore ends at a lanelet that can take the goal: not degenerate, one-way, turning at most `goal_max_turn_deg` (30), at least `goal_min_width_m` (2.1 m, the narrow-road halves of the campus map are 1.84-2.4 m) wide, and long enough for `goal_back_m` (5 m).
- The map is read from `map_path` (lanelet2 file + `map_projector_info.yaml`). Projectors: `MGRS`, `LocalCartesian`, `TransverseMercator` (see `docs/car-integration.md`).
- First route: `/api/routing/set_route_points`. Later changes: `/api/routing/change_route_points` (Autoware answers "already set" to `set_route_points`). Re-routing while autonomous works in the planning simulator.
- **Reroutes are refused by Autoware when the car is on a lane the old route does not contain** (mission planner `check_reroute_safety`: "New route is not safe", then "Cannot find the start index of the route"; they need `max(10 s * speed, 30 m)` of shared route). This is exactly the situation after the nominal system took a turn the straight-ahead route does not have. The plan then stays on the old lanes (invisible to the stop planner until the car is 3 m away, then no trajectory at all). After such a refusal the route is cleared (`/planning/clear_route`, the adapi's `clear_route` refuses while driving) and set again. A plain refusal otherwise is retried with backoff (`retry_interval_s` 0.5 s, doubling, at most `retry_max_interval_s` 2 s); "The planned route is empty" moves the goal to an earlier lanelet of the chain.
- **Plan watchdog**: if Autoware's plan (`/planning/trajectory`) is more than `plan_far_m` (1.0 m) from the car for `plan_far_time_s` (0.3 s), the route is cleared and set again (at most every `plan_reset_min_interval_s`, 2 s). 0.5 m was tried and fires in normal curves; the reset then makes the plan lag more.
- **Timing**: the ego lanelet and the watchdog are evaluated at `check_rate_hz` (20 Hz, lanelet lookup 0.05 ms thanks to a precomputed index); only the route *request* waits (`min_request_interval_s` 0.3 s, `reset_delay_s` 0.1 s, the retry backoff). A different ego lanelet has to win `ego_switch_ticks` (2) checks in a row. Candidate lanelets: `max_heading_diff_deg` 45, `max_lanelet_dist_m` 2.0.
- A new route is requested when there is none, the route state is not `SET`, the ego left the route, the plan is far from the car, or less than `min_remaining_m` (130 m) is left. **The route must stay beyond the comfortable stop distance** (1 m/s2, 1 m/s3: 38 m at 30 km/h, 103 m at 50 km/h): if it ends sooner, Autoware plans a stop at the goal and the stop planner takes it for an obstacle stop (up to 2.5 m/s2). 200 m / 130 m are sized for 50 km/h; the chain is followed `goal_search_extra_m` (100 m) further before it is cut back to a lanelet that can take the goal. If the map ends (the goal would not change), the old route stays.
- After the trigger (`/mrm/trigger`) the route is frozen.
- Several parallel lanelets often contain the ego (forks, adjacent lanes). The ego lanelet is chosen by containment, distance and heading; a lanelet on the current route wins only if it is as good as the best one (score within 0.15, about 0.05 rad of heading). A loose tolerance (1.0) kept the straight route lanelet for 3-11 m of 16 of 44 turns on the campus map.

## Stop planner (`mrm_stop_planner`)
- Input: `/planning/trajectory` (Autoware's plan), `/localization/kinematic_state`, `/perception/object_recognition/objects`, `/mrm/trigger`. Output: `/mrm/trajectory`, `/mrm/status` (below).
- The footprint comes from the vehicle model's `vehicle_info.param.yaml` (`mrm_core.launch.xml` argument `vehicle_model`).
- Runs at 20 Hz on the latest ego pose, so the first trajectory point is the ego rear axle in every cycle (MRM-001), also in standby.
- Geometry: Autoware's planned path (lane following, avoidance, lane change) with a cubic lateral offset from the ego pose back onto that path (MRM-002), sized for `blend_lat_acc_mps2` (0.5). At 8 m/s, 0.8 m offset plus 4 deg heading error need about 49 m, which is longer than the stop distance, so the car may stop before it is back on Autoware's path.
- Speed: only the jerk-limited stop profile (`decel_mps2` 1.0, `jerk_mps3` 1.0). **Autoware's planned speeds are not used**: in hot standby Autoware does not control the car, so its speed at the ego lags or leads the real speed (it replans only if the deviation is more than 5.5 m/s). A first version that used them as a limit produced a deceleration burst and speed bumps in the first meters.
- Autoware's **stop points** are used (a plan point <= `plan_stop_speed_mps` that is at least `plan_stop_min_dist_m` ahead, e.g. an obstacle). If the plan stops before the comfortable stop, the planner stops there with up to `plan_max_decel_mps2` (2.5) and `plan_max_jerk_mps3` (1.5), Autoware's absolute limits. With 1.0 m/s3 a stop from 8 m/s needs 22.7 m even at 2.5 m/s2, with 1.5 m/s3 19.5 m. If even that is not enough, the status says so and the maximum is used.
- The stop point itself is always a trajectory sample, and speeds never rise along the trajectory.
- **Speed limits of Autoware's plan** (`limit_topic` `/planning/scenario_planning/lane_driving/trajectory`, before the velocity smoother; `limit_min_dist_m` 2, `limit_tolerance_mps` 0.3, `limit_horizon_m` 150): the stop profile is made steeper (up to `plan_max_decel_mps2` / `plan_max_jerk_mps3`) so that the MRM speed is below every plan speed limit ahead. `/mrm/status` warnings `speed_limit`, `speed_limit_infeasible`, `no_speed_limits` (no recent plan on that topic); keys `limit_decel_used`, `limit_at_m`, `limit_mps` (the limit the comfortable stop misses most).
- On the trigger the stop profile and the stop point are latched, so the stop point does not creep while braking. A later obstacle may only move the stop point closer.
- Standby with an invalid input (no ego state, no plan, plan older than `max_input_age_s`, ego more than `max_offset_m` off the path): nothing is published (MRM-004). After the trigger the last plan is used.
- Obstacle: with the team's avoidance parameters, Autoware shifts its plan around a parked car that fits inside the lane (0.42 m in the sample map, lanes there are only about 3 m wide) and stops in front of one that does not fit. The MRM follows whatever Autoware plans.
- Scenario results (simulator, sample vehicle, steady 8 m/s): planned peak deceleration 1.005 m/s2, measured 1.13 m/s2 and jerk 1.1 m/s3. The stop profile starts at the car's current acceleration (`accel_start`, `accel_filter_s` 0.3 s; derived from the odometry speed), so there is no step in acceleration at the switch: trigger while the nominal accelerates (+1 m/s2): measured 1.19 m/s2 and 1.28 m/s3 (with a start at 0: 1.6 m/s2 and 3.7 m/s3).
- **Objects (MRM-008):** the ego footprint at every trajectory pose up to the stop point is checked against the perceived objects that move slower than `object_static_speed_mps` (1.0, the team's moving threshold; faster ones are left to Autoware's plan: obstacle stop / cruise). Conflict = closer than `object_margin_m` (0.1). An object that is already closer than the margin at the ego pose (the nominal passes it narrowly) only counts if the path gets more than `object_close_tolerance_m` (0.05) closer, so a narrow pass does not cause a hard stop by itself. On a conflict: first a longer blend is tried (`blend_extend_factors` 1.5, 2, 3, 5 x the default length): it stays on the ego's side longer and joins Autoware's path later. This adds no own lateral logic, it is only a slower return with less lateral acceleration. If every blend conflicts, the planner stops `object_stop_margin_m` (1.0) before the first conflicting pose with up to 2.5 m/s2 / 1.5 m/s3, as for Autoware's stop points. Cost: about 5 ms per cycle in the worst case (40 objects, 14 m/s, all blends checked).

## `/mrm/status`
`diagnostic_msgs/DiagnosticStatus`, name `mrm_stop_planner`, 20 Hz. `message` = `<state>` or `<state>: <warnings>`.

| State | Meaning | Level |
|---|---|---|
| `standby` | not triggered, a valid trajectory is published every cycle | OK, WARN with warnings |
| `active` | triggered, braking along the latched stop | OK / WARN |
| `stopped` | triggered, speed < 0.05 m/s and less than 0.5 m to the stop point | OK / WARN |
| `invalid` | no trajectory published this cycle (in standby: MRM-004); the reason is the message | ERROR |

Warnings (key `warnings`, comma separated). The trajectory is still published:

| Warning | Meaning |
|---|---|
| `path_short` | Autoware's path ends before the stop point; the trajectory stops at its end (MRM-007) |
| `plan_stop_infeasible` | Autoware stops closer than 2.5 m/s2 / 1.5 m/s3 allow; the maximum is used |
| `object_blend_extended` | a longer blend keeps the footprint away from an object |
| `object_stop` | every blend meets an object: stops before it (with more than the comfortable deceleration if needed) |
| `object_stop_infeasible` | ... and cannot stop before it; the maximum is used |
| `no_objects` | no object list for `max_objects_age_s` (1.0 s): the path is not checked against objects |
| `stale_plan` | triggered and Autoware's trajectory is older than `max_input_age_s`: the last one is still used |

Other keys: `state`, `triggered`, `plan_age_s`, `offset_m`, `heading_err_rad`, `blend_len_m`, `stop_distance_m`, `path_remaining_m`, `max_curvature`, and when they apply: `plan_stop_m`, `decel_used`, `blend_factor`, `object_conflict_m`.

## UDP to the MicroAutoBox (all 10.0.10.20, little endian, fixed size)
| Port | Packet | Sender | Rate |
|---|---|---|---|
| 44444 | trajectory, 31 points, 1016 B (version 3) | `autobox_udp_sender.py` | with every trajectory |
| 44445 | trajectory status, 80 B (`AWTS`, version 1) | `autobox_udp_sender.py` | 50 Hz |
| 44455 | MRM trigger, 28 B (`AWMT`, version 1) | `mrm_trigger_udp_sender` (MRM stack only) | 50 Hz |

`autobox_ip:=127.0.0.1` sends all three to localhost (dry run). Nothing comes back from the MABX.
`mrm_planning_simulator.launch.xml autobox_ip:=10.0.10.20` sends the same three packets from the simulator (bench test of the MABX model, off by default). Both use `ioniq5_vehicle_launch/launch/autobox_link.launch.xml`.
The MATLAB deserializers for 44445 and 44455 live in the MABX Simulink model, not in this repo.

## MRM trigger (`mrm_trigger_udp`)
The trigger starts on the MRM PC and goes to the MABX, which switches to the MRM trajectory:
```
RViz "Set Emergency" -> mrm_trigger_button (/mrm/set_emergency) ┐
ros2 topic pub /mrm/trigger ...                                 ┴-> /mrm/trigger (request) -> mrm_trigger_gate
                                   /mrm/triggered (effect) -> route generator, stop planner, mrm_trigger_udp_sender -> MABX :44455
```
- **RViz button**: the MRM launch files remap RViz's `/api/autoware/set/emergency` to `/mrm/set_emergency` and `/api/autoware/get/emergency` to `/mrm/emergency_state` (arguments `rviz_emergency_service` / `rviz_emergency_topic` of `autoware.launch.xml`; the standard stacks keep the upstream names). `mrm_trigger_button` serves `tier4_external_api_msgs/srv/SetEmergency`: `true` publishes `/mrm/trigger` True, `false` is refused (latched). It publishes the latched state at 10 Hz, so the button turns red also after a trigger from the shell, and repeats `/mrm/trigger` True at 10 Hz once triggered (nodes that start late latch too). Autoware's own external emergency (vehicle_cmd_gate) is not reachable from RViz in the MRM stacks.
- **Shell**: `ros2 topic pub --times 3 /mrm/trigger std_msgs/msg/Bool "{data: true}"` (domain 101 on the car).
- **Trigger gate** (`trigger_gate`, parameters `max_offset_m` 1.0, `max_heading_deg` 10.0, launch arguments `trigger_max_offset_m`, `trigger_max_heading_deg`): a request only takes effect when the routing state is SET, the stop planner publishes a valid, fresh standby trajectory (`/mrm/status` state `standby`, not older than 0.3 s) and the car is within the limits of Autoware's plan (`offset_m`, `heading_err_rad` of `/mrm/status`). Until then the request is *pending* (warning in the log and `/mrm/trigger_status`) and takes effect as soon as the condition holds. Once effective it stays effective until the request is withdrawn.
- **Effect** (`/mrm/triggered` True): route frozen, stop point latched, trigger = 1 to the MABX, simulator mux switches. **Disarm**: `/mrm/trigger` False (or "Clear Emergency" in RViz) sets all of it back, the MRM returns to hot standby and the MABX gets trigger = 0 (it switches back to the nominal trajectory).
- **Sender** (`trigger_udp_sender`, parameters `autobox_ip`, `port` 44455, `rate_hz` 50): sends cyclically, also before any trigger (trigger = 0), so the MABX can tell a dead link (no new `seq`) from standby. On the trigger the first packet with 1 goes out immediately, not at the next cycle. The simulator starts no sender (the sim mux reacts to `/mrm/trigger` directly).
- The earlier MABX -> PC receiver (port 45000) is removed.

Trigger packet (`mrm_trigger_udp/packet.py`), 28 bytes:

| Offset | Type | Field |
|---|---|---|
| 0 | uint32 | magic `0x41574D54` ("AWMT") |
| 4 | uint16 | version 1 |
| 6 | uint8 | trigger: 0 standby, 1 triggered (after the trigger gate, 0 again after a disarm) |
| 7 | uint8 | reserved |
| 8 | uint32 | seq, +1 per packet |
| 12 / 16 | int32 / uint32 | send time sec / nanosec (ROS time) |
| 20 / 24 | int32 / uint32 | time the trigger took effect, 0 before |

## Trajectory points (port 44444)
31 points: 6 behind the car every 0.5 m, the car (index 6), 24 ahead. The tracking controller interpolates linearly between points on each point's `s` and `t`, so the spacing ahead follows the curvature (`autobox_udp_sender.py`, `allowed_spacing`):
- the heading changes at most `max_heading_step_deg` (0.55 deg) and the time at most `max_time_step_s` (0.2 s) between two points, within `min_spacing_m` (0.25 m) and `max_spacing_m` (1.0 m);
- corners: R = 30 m gives 0.29 m, R <= 26 m the 0.25 m floor; straights (R >= 105 m): 1 m;
- the curvature is the largest within 1 m ahead of a point, so the spacing shrinks before a corner starts;
- the trajectory end (stop point, MRM-007) is always a point if it is within the 24 points.

Horizon ahead: on a straight at 30 km/h 24 m = 2.9 s, at 50 km/h 1.7 s; in a corner with R = 20 m at 30 km/h 6 m = 0.7 s (the tracker looks ahead less than 1 s; nobody drives 30 km/h through such a corner). Below `min_horizon` (1 s) the sender warns. The header field `spacing_mm` is the smallest spacing ahead, information only (the MABX uses `s` and `t` of each point).

## Trajectory status (port 44445)
Tells the tracking controller whether the trajectory stream on 44444 is up to date and valid. Sent by `autobox_udp_sender.py` at 50 Hz in both stacks. It always refers to the last trajectory packet (`traj_seq` / `traj_stamp` = its seq and stamp). Floats that are not available are NaN; a NaN compares false, so `traj_age_s <= 0.1` fails safely. 80 bytes:

| Offset | Type | Field | Meaning |
|---|---|---|---|
| 0 | uint32 | magic | `0x41575453` ("AWTS") |
| 4 | uint16 | version | 1 |
| 6 | uint16 | reserved | |
| 8 | uint32 | seq | status packet counter |
| 12 / 16 | int32 / uint32 | stamp | send time (ROS time) |
| 20 | uint32 | traj_seq | seq of the last trajectory packet |
| 24 / 28 | int32 / uint32 | traj_stamp | stamp of that packet (odometry stamp it was built from) |
| 32 | float32 | traj_age_s | now - stamp of the planner trajectory in it (MRM-004) |
| 36 | float32 | since_last_traj_s | now - send time of that packet (stream stopped?) |
| 40 | uint8 | valid | 1 = `since_last_traj_s` and `traj_age_s` <= `status_max_age_s` (0.1 s MRM stack, MRM-004; 0.3 s standard stack, planning runs at ~10 Hz), car <= 3 m from the trajectory and, in the MRM stack, `/mrm/status` received within 0.5 s and not `invalid` |
| 41 | uint8 | source | 0 unknown, 1 standard stack (`/planning/trajectory`), 2 MRM stack (`/mrm/trajectory`) |
| 42 | uint8 | mrm_state | 0 n/a, 1 standby, 2 active, 3 stopped, 4 invalid |
| 43 | uint8 | mrm_level | `/mrm/status` level 0 OK, 1 WARN, 2 ERROR, 3 STALE, 255 n/a |
| 44 | uint8 | triggered | 1 = the MRM stack has latched the trigger |
| 45 | uint8 | n_valid | valid points in the last trajectory packet |
| 46 | uint16 | warnings | `/mrm/status` warnings, bit 0 `path_short`, 1 `plan_stop_infeasible`, 2 `object_blend_extended`, 3 `object_stop`, 4 `object_stop_infeasible`, 5 `no_objects`, 6 `stale_plan` |
| 48 | float32 | horizon_s | planned time ahead of the car in the last packet |
| 52 | float32 | end_speed_mps | speed at its last valid point (0 = the window ends in standstill, MRM-007) |
| 56 | float32 | ego_offset_m | car to trajectory distance (MRM-001) |
| 60 | float32 | heading_err_rad | car heading - trajectory heading at the car (MRM-002) |
| 64 | float32 | odom_age_s | now - stamp of the odometry used for the last packet |
| 68 | float32 | plan_age_s | `/mrm/status`: age of Autoware's plan in the MRM |
| 72 | float32 | stop_distance_m | `/mrm/status`: distance to the MRM stop point |
| 76 | float32 | path_remaining_m | `/mrm/status`: length of Autoware's path ahead |

Parameters of `autobox_udp_sender`: `status_port` (44445, 0 = off), `status_rate_hz`, `trajectory_source`, `status_max_age_s`, `mrm_status_topic`; `vehicle_interface.launch.xml` sets source and max age from `trajectory_input_topic`.
