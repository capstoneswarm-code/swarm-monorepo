# Run SWARM navigation

Start from `~/Documents/swarm-mono` on the Pi. The launcher selects ROS domain 79 on swarm1 and 78 on swarm2. It loads that Pi’s calibrated `src/wheel_ekf_demo/hardware.yaml` by default. Stop the previous navigation launch with Ctrl+C before starting another.

## Mini demo with rectangular planning

```bash
bash src/wheel_ekf_demo/start_nav2.sh profile:=mini_demo orientation_aware:=true explore:=true
```

Both robots measure 7⅜ inches forward of the axle, 3 inches behind it and 3 inches to each side. The two costmaps use the same rectangle with 1 cm of padding on each edge. The 2 cm Smac State Lattice uses 16 headings, forward straight segments, forward curves and pivots. GridBased remains the planner ID used by the behavior trees.

If both stopping fields in `swarm_chassis.yaml` are empty, this mode uses the operator’s provisional estimates of **0.05 m travel and 0.5 s from a stop request to rest**. The mini StopZone still extends at least 0.07 m beyond the leading padded edge during straight travel. A measured pair of `stop_travel_m` and `stop_time_s` takes precedence. A partially specified pair produces a launch error. To use an existing per-robot chassis file, append `chassis_config:=/absolute/path/to/chassis.yaml`. Pass the same file to the viewer with `--chassis-config`.

The explorer checks the padded body at the live heading in the SLAM map and raw global costmap. It tries up to four fitting headings per candidate and asks `/compute_path_to_pose` to plan from the live robot pose. A successful path must also keep its full swept rectangle inside observed free space. A blocked start, fresh-data interruption or planner timeout pauses dispatch. Repeated no-path outcomes trigger the regional retry policy. Home uses the recorded start pose and heading. Nav2 replans during navigation, and the controller, Collision Monitor and wheel watchdog remain in the command chain.

## Other launch choices

Autonomous exploration is enabled by default. Append `explore:=false` for an explicitly requested manual session.

| Mode | Command |
| --- | --- |
| Standard warehouse | `bash src/wheel_ekf_demo/start_nav2.sh profile:=standard` |
| Original mini demo with NavFn | `bash src/wheel_ekf_demo/start_nav2.sh profile:=mini_demo orientation_aware:=false` |

Both use the earlier NavFn global geometry. The original mini mode requires its configured stopping-distance and stopping-time pair. Standard also accepts the original enclosing `robot_radius` argument. The shared measured front corner is approximately 0.2022 m from the axle. A site-specific hardware file can be supplied through `hardware_config:=/absolute/path/to/hardware.yaml`.

## Viewer and diagnostics

Use the SSH viewer command in README.md. The blue body shows the configured chassis. Yellow and magenta follow the local and global padded footprint vertices. The red dotted outline is the published StopZone. In lattice mode the frontier overlay distinguishes untested cells, the goal under review and the confirmed goal. Existing snapshots with radius-only data still display their rings.

For live tests use `test_planner_on_pi.py` and `trace_first_motion.py` in the zip’s directory. The package README includes transfer, testing, Git and rollback commands for both robots.
