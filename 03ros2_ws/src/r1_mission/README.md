# r1_mission

Competition mission manager for R1.

## Corridor planning and execution

`config/mission.yaml` defines three horizontal and three vertical corridor
centre lines, station poses, and short access connections. All coordinates
are in metres in the ROS map frame; `yaw_deg=0` faces map +X.

The mission calls Nav2 `ComputePathToPose` with `GridBased`, configured as
`SmacPlannerLattice`. A global costmap filter favours the configured centre
lines using nonlethal costs; the physical map and the frozen startup
obstacles still determine collision and clearance. The local costmap does
not use that preference filter.

The bundled `r1_navigation/config/omni_5mm.json` is an `omni` action set
for the 5 mm global map. Its main driving actions are forward travel and
turns in place. Long strafing is excluded from the global search. MPPI
uses its own setting, `motion_model: Omni`, and can make small lateral
corrections. The launch file resolves the installed action set's path.

`lattice_plan.py` checks the returned position and heading, joins adjacent
straight actions, and checks the sweep of the rectangular footprint.
An unreachable work station or a route with insufficient clearance stops
planning. There is no fallback to an unconstrained grid route or to the old
Dijkstra planner.

Selecting a start zone requests the eight checkpoint legs from the global
planner using the configured start pose, validates the route and publishes
it on `/r1/planned_route`, without commanding motion. At mission start the
same planner computes the route against the cleared global costmap. The
optional startup scan inserts a frozen set of occupied cells and recomputes
the route before navigation begins.

`rounded_track.py` joins suitable right-angle bends with tangent circular arcs.
`mission.corridors.corner_radius_m` is the preferred radius (0.22 m by default;
zero disables rounding). An arc must leave at least 25 mm of swept footprint
clearance. If it cannot fit, the two straight tracks remain separate and the
drive checks the pivot between them. Work station poses and the connectors
used for their final alignment remain the same. The return from the lane
to either start zone begins with a longitudinal retreat, then uses the
short side correction if both parts pass the clearance check.

`mission_drive.py` sends each connected straight–arc–straight track as one
Nav2 MPPI Omni `FollowPath` goal. The preview uses the same sampled poses.
`/r1/execution_segment` publishes what is actually sent to MPPI. A safety
guard stops the robot before replanning a recovery with separate straight
tracks. Main track lateral velocity is limited to 0.012 m/s and station
corrections to 0.03 m/s. The drive also monitors the 80 mm budget for measured
continuous lateral displacement.

Execution requires fresh OPS odometry. In live mode the base additionally
checks fresh S2 status, motor readiness, and the motion enable state.
R1 calculates the body velocity, the velocity smoother applies the command
limits, and S2 executes the velocity command. The task manager retains the
eight checkpoints, dwell times, and optional QR confirmation.

The canonical route file and `CorridorNetwork.plan()` are retained for
offline comparisons. `use_canonical_routes` is a legacy launch argument;
the mission uses Lattice for both preview and driving.

`r1_navigation/maps/competition_field.json` describes the field in the existing
R1 frame (turntable on the right). After geometry changes, run
`python3 maps/generate_nominal_map.py` from `r1_navigation` to regenerate the
Nav2 PGM. The turntable occupancy covers its allowed placement range inside
the field, not just its nominal visual center.

## Startup scan maneuver

With `RunMission.perform_startup_scan=true`, the mission captures the startup
obstacles and freezes them in the navigation map. By default the capture is
performed at the selected start zone (`pre_scan_maneuver=false`).

An optional pre-scan manoeuvre remains available:

```text
pre_scan_maneuver=false
pre_scan_departure_m=0.35
pre_scan_clockwise_deg=90.0
pre_scan_settle_s=0.4
```

If enabled, the mission checks the departure and rotation before moving.
The N10P driver can run continuously, but competition planning consumes
only the captured startup point cloud. Neither costmap subscribes directly
to `/scan`.

For sensor-free navigation testing, the current `r1_ui` configuration has
both `mission_startup_scan_enabled` and `mission_wait_for_task_code` set to
`false`. The same global corridor planner and motion controller are used.
