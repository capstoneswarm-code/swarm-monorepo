# Cooperative mapping for swarm1 and swarm2

Install this directory on both robots. It works with the December 1
`wheel_ekf_demo` snapshot and leaves that directory intact. Cooperative launch
makes a runtime copy, reads each robot's Nav2 profile and uses the hardware YAML
you supply on that robot. The two ROS domains stay isolated (swarm1 **79**,
swarm2 **78**).

- **Solo:** Each robot starts its own SLAM Toolbox and frontier explorer. The
  browser shows two local maps, each with its own robot, trail, and goal.
- **Merge:** Swarm1 proposes a rigid transform from two different overlapping
  grid snapshot pairs. Swarm2 independently checks wall agreement. Once both
  accept, they fuse their latest raw submaps in their respective local frames.
  In the browser the two panels become one map with both robots.
- **Distributed refinement:** Each Pi matches its own timestamped LiDAR scans
  against the other Pi's submap and shares the resulting relative pose
  constraint. Swarm1 anchors the shared frame and refines the pose between the
  two submaps when the reciprocal constraints agree. Solo SLAM keeps optimizing
  each local trajectory. This is distributed SLAM at the **submap level**:
  it does not rewrite SLAM Toolbox's internal keyframe poses or run a joint
  keyframe optimizer. Weak or ambiguous scans are rejected, and the last
  validated transform stays in use when useful matches are unavailable.
- **Goals and collision avoidance:** In the shared frame, goals must be at
  least **2.05 m** apart. Robots advertise new reservations before dispatch;
  swarm2 yields if there is a simultaneous conflict. Nav2 still checks each
  path against the live LiDAR. After registration a second guard checks
  the commanded motion against the peer's position, and holds motion when
  shared alignment or pose data goes stale. The cooperative cruise cap is
  **0.35 m/s** or the existing lower cap. The original hardware watchdog,
  Collision Monitor remains in the chain. In cooperative exploration and
  return-home trees, a planner failure can clear and wait, but backup is
  reserved for a FollowPath progress failure (105) without a concurrent
  planner error. Predicted collision/no valid control (106) does not trigger
  reverse. There is no added cooldown.

Before alignment there is no common frame for comparing goals or poses.
Collision avoidance in that phase uses each robot's own sensors. Space the
robots apart at startup. A two-metre goal gap does not guarantee disjoint
routes; on a head-on encounter in a narrow hallway both may stop and need room
to pass. It is possible to get a false map match in repetitive places, so
supervise the first run and confirm the displayed alignment before relying on it.

## Install

1. Stop the old cooperative or standalone launches on both Pis.
2. Copy `cooperative_mapping_v19.zip` into `~/Downloads` on **both** Pis.
3. On each Pi:

```bash
cd ~/Documents/swarm-mono
python3 -m zipfile -e ~/Downloads/cooperative_mapping_v19.zip src/
sudo apt install python3-opencv python3-scipy python3-numpy python3-yaml openssh-client
python3 -m unittest discover -s src/cooperative_mapping -v
```

No new ROS package needs to be built. The existing ROS Kilted workspace must
already be built. If you use separate calibration files, pass the actual
one for that Pi to `--hardware-config`.

The robots use the previous peer SSH setup: each Pi's
`~/.ssh/swarm_peer_ed25519` key can log in to the other Pi without a password.
On each Pi set `PEER` to the other Pi's actual SSH destination, verify the server
host key on first use, and test:

```bash
# Example on swarm1. On swarm2, use swarm1@<current-swarm1-IP>.
PEER=swarm2@172.26.61.141
ssh -i ~/.ssh/swarm_peer_ed25519 -o IdentitiesOnly=yes -o BatchMode=yes "$PEER" hostname
```

If that key doesn't exist, create it with
`ssh-keygen -t ed25519 -N '' -f ~/.ssh/swarm_peer_ed25519`.
Install only its public half on the peer:
`ssh-copy-id -i ~/.ssh/swarm_peer_ed25519.pub "$PEER"`.
Use your currently working Pi IP addresses in place of old DHCP addresses.

## Run

On **each Pi**, using the `PEER` value for that Pi:

```bash
cd ~/Documents/swarm-mono
bash src/cooperative_mapping/start.sh \
  --radius 0.14 \
  --hardware-config "$PWD/src/wheel_ekf_demo/hardware.yaml" \
  --peer-ssh "$PEER"
```

Use your measured radius. Add `--prepare-only` to validate the copied profile
without launching hardware, or `--no-explore` to start the stack without
automatic goals. Keep the robots stationary for gyro calibration. For the
first moving run, start with different views of a shared asymmetric junction
or room. Two unchanged scans of a featureless hall may never register; the
robots will stay in solo mode until there's enough overlap.

## View

From the laptop, forward the viewer on **one** robot:

```bash
ssh -NT -L 127.0.0.1:8767:127.0.0.1:8768 swarm2
```

Open **http://127.0.0.1:8767/** in a current browser. The launcher already
serves the page; no separate viewer process or second browser tunnel is needed.
The same page shows both local maps before alignment, then one shared map
with both robots' trails and goals. Goal markers are reservations. The
viewer also shows peer holds and the count of accepted reciprocal constraints.
If live alignment is lost during the same run, it keeps the last verified
shared map on screen and marks it offline. Stale peer positions are not drawn
as live robots.

Each map has an **Inspect** link. It opens the same distance and connected-area
tools as the solo viewer, with snapshot import/export and a portable ZIP of the
2D points, scan and region data. The main page overlays both robots' navigation
paths, frontier candidates, actual local/global footprint radii and latest scans.
Motion diagnostics show linear and angular velocity before and after each
command stage, and what the encoders and EKF measured. These are latest
samples, so record a ROS bag if the order within a stop or turn matters. The
sent L/R pair shows the logical targets handed to the motor board; the encoder
pair is the measured speed in the same body convention.

### Keep rolling on clear routes

Both cooperative profiles let Nav2 follow gentle heading changes as arcs
instead of pivoting for a heading change of about 11°. They start considering
in-place alignment around 37° and still align at the goal if needed.
The speed floor in path and arrival regulation is 0.14 m/s or the selected
controller's lower cruise setting. This is a controller target; Collision
Monitor can still reduce it or stop the robot. The cooperative bridge allows a
0.20 s settle after a sustained in-place pivot. Rolling arcs do not pause.

While following the same goal, Nav2 keeps a recent path if it still passes
the global path check. A changed goal, invalid or expired path, or failed
tracking still requests a new path. If recovery needs its Wait behavior,
the cooperative duration is at most one second. Backup remains available
for the same progress failures.

The reverse limit matches the 0.15 m/s retreat requests. Pivot limits return
to 2.4 rad/s on swarm1 and the source profile's 2.0 rad/s on swarm2. The
controller uses the source profile's angular acceleration limit again, so
its planned braking starts earlier. The smoother also drops yaw commands
faster during braking (3.0 rad/s² on the supplied profiles). The acceleration
ramps and translational braking stay as before. Swarm1 still uses up to
0.9 m of lookahead.
The forward cruise cap, collision zones, peer guard and command timeouts are
unchanged. Check that each robot rolls through gentle arcs at the new
requested speeds before relying on the setting in tight spaces.

## How much overlap?

Automatic registration tries occupied wall contours as well as interior
features. No starting poses are entered. It needs at least **4% of the sampled known cells in
each map** to overlap, at least **200 sampled known cells** and **20 sampled
overlapping occupied cells** in each direction, and at least **60%** of the
overlapping occupied samples within **0.18 m** of a wall in the other map.
It also needs at least 4 mutual visual feature matches, 3 fit inliers
(at least 40% of the matches), and features spread over at least 0.8 m
with non-collinear geometry. Fewer than 10 inliers must also be supported by
shared walls in more than one direction. Before acceptance, two distinct map pairs must
produce consistent transforms. The readout shows the latest candidate's checks;
overlap percentages are unknown until the matcher finds a candidate transform.

Practically, give both robots a view of the same room **and** its doorway or
an asymmetric junction. A long straight hallway can exceed 4% overlap and
still have too little information to place the maps along the hallway.

## Diagnose

On either Pi, check peer SSH and the current process state:

```bash
curl -fsS http://127.0.0.1:8769/state | python3 -m json.tool
source /opt/ros/kilted/setup.bash
case "$(hostname -s)" in
  swarm1) export ROS_DOMAIN_ID=79 ;;
  swarm2) export ROS_DOMAIN_ID=78 ;;
esac
ros2 topic echo /swarm/status --once --qos-durability transient_local
```

If the link drops after the first merge, restore the tunnel and wait for a
valid matching pose; the guard does not blindly resume solo motion. Ctrl+C
on both cooperative runners, then use the original `wheel_ekf_demo/start_nav2.sh`
to go back to independent operation.

This bundle was checked offline with the supplied launch profiles, synthetic
map/scan geometry, and the reservation and command-gate policies. Validate
actual registration, LiDAR visibility between the robots, and stopping
distance on the Pis before unsupervised use.

### Repeated collision recovery or IMU startup failure

Cooperative navigation can run the existing Wait once per navigation action.
After planner or controller failure, the explorer gives other approaches
priority immediately. Approaches stay eligible; the preference clears after
progress or success. If the only selection is the same failed approach and the
costmap is unchanged, the explorer selects a known-free, footprint-clear
target 0.70–1.40 m away. The target must be reachable in the global costmap
and outside peer reservations. It goes through the normal Nav2 action and
collision checks; exploration resumes when the robot arrives. Recent
repositioning sites are skipped to avoid shuttling between them. If no safe
spot remains, the robot holds. No timed cooldown was added.

The cooperative bridge retries transient IMU I/O during initialization only.
If it still reports an I2C error, shut down the Pi and power cycle the robot
and sensor before relaunching; don't bypass the IMU or run with stale data.

A success inside goal tolerance without useful motion does not clear the
collision history. Following two controller collision aborts without moving
away, the explorer tries open-space repositioning even if the costmap has
updated. Repositioning uses a short-lookahead Nav2 controller, capped at
0.18 m/s, with the same collision policies and a 0.20 m arrival tolerance.
It plans one attempt for that spot and can select another if it fails.

After map merge, the explorers give lower priority to an approach that would
cross or pass close to the peer's current path. The peer normally advertises
its current Nav2 plan; the candidate's approach is estimated as a straight
segment for scoring. This preference does not make a frontier ineligible or
guarantee that the eventual routes will be disjoint. Close-range collision and
goal reservation checks still apply.

If the peer guard stops the current route after merging, the explorer
remembers the block after canceling the goal and sending zero velocity. It
can request a local pull-aside even if the robots' current separation is
outside the travel margin. It checks a straight 45 cm or 25 cm move that
increases separation and stays inside known free space. With enough room to
turn, it may instead request a reachable nearby open area. If there is no
local maneuver and the robots are outside the margin, it checks different
outward frontiers. It retries the old blocked approach only after one robot
changes position. The 2.05 m gap still applies to exploration goals.

The action starts only after the peer guard has confirmed the other robot
is stationary for this request. Swarm2 goes first if both request at once.
The guard keeps the turning margin and only permits straight outward motion
inside it. The live LiDAR collision zones, Nav2 collision checks, and motion
watchdog still apply. If an attempted escape gains no clearance, the same
robot leaves the next move to its peer until their relative positions change.
If neither has a clear move, both remain stopped.

Once a live shared map is verified, each Pi keeps its last shared view. If
the peer stops during that run, the viewer labels the shared view offline
instead of splitting it. After restarting, open **Last shared map** to
inspect or export the previous run while the new run builds local maps again.
The archive is display-only: robots still need a fresh live alignment for
cooperative motion, and it is never used as a navigation map or pose seed.

Repeated planner no-path failures near the same pose can also trigger a
nearby reposition attempt, even if the costmap refreshes. It must still
have a Nav2 route and pass collision checks. When no frontier is reachable,
the explorer distinguishes disconnected approach cells from an empty
frontier set; known free floor alone is not a frontier.

The cooperative global planner and frontier selector use the measured robot
radius with existing padding, without the single-robot profile's extra 4 cm
planning margin. The local costmap, RPP collision prediction, peer guard and
Collision Monitor remain active. Cost **253** means the global costmap places
the robot inside an inflated obstacle footprint; the white SLAM image does not
show that planner-only inflation. If a wall or disconnected route remains
inside the measured footprint, the robot still holds.

### Escape from a static obstacle

The cooperative launcher can recover beside walls before or after map merge.
If the global costmap inflates the current cell, Nav2 rejects an approach by
a wall, or the Collision Monitor repeatedly stops motion, the explorer checks
25 cm and 45 cm moves along the robot's current heading in both directions,
with 15 cm as a fallback.
It checks the swept footprint against known free cells and requires more
clearance at the destination. This can move the robot out of inflation
without asking the global planner for a complete route from that start.
It uses Nav2's collision-checked straight-drive behaviors, then replans.
The same blocked maneuver is not dispatched repeatedly from the same pose.

After a repeated Collision Monitor stop, the explorer also requires a fresh
local LiDAR scan to verify that the escape's swept stop envelope is clear
and that the move increases live clearance. This covers a chair that is
visible to LiDAR before it appears in the map. If no verified move is
available, the explorer holds and checks subsequent scans. Ordinary frontier
goals resume once clearance is confirmed; changing the map revision alone
does not restart the loop. Inspect `/inspect/swarm1/` for the local map
before merge; `/inspect/shared/` requires a shared map or an archive.

An all-around LiDAR stop zone covers the padded physical footprint at every
speed. An outer zone adds clearance in the direction of a slow straight
command. Turns, higher speeds, and other commands keep the full outer radius
in every direction. The footprint approach check, LiDAR freshness checks and
peer motion guard remain active. A move through occupied or unknown space is
rejected, including when the robot cannot safely clear a corner without
being repositioned. Test on the Pis with a clear retreat path first.

After one Wait, a failed collision retry now returns to goal selection instead
of cycling through more global/local costmap clears. The progress-failure
BackUp rule still applies. Shared map refinement ignores sub-cell corrections
and waits for peer acknowledgement before advancing the alignment version.
Unchanged maps are republished as a heartbeat every four seconds rather than
on every map timer tick. These changes reduce avoidable churn; they do not
repair lost ROS TF.

### Stop-and-go motion with Nav2 error 102

A solo swarm1 run logged time-stamped `odom` to `map` lookups newer than
the last available TF, followed by Nav2 aborts and stale command rejection.
The cooperative profile uses a 5 cm SLAM grid, publishes the grid every
2 seconds, and uses 5 cm / 0.05 rad minimum travel thresholds for scan
matching. It requests 10 Hz for the controller. This reduces work in solo
and shared mode; it does not change how often SLAM publishes TF, local
obstacle updates, or command freshness checks. The original standalone
parameters are untouched.

The rolling local costmap and backup checker now use the planner's `map`
frame. The controller can use the latest common transform rather than asking
for a `map` transform at the newer odometry timestamp. The local costmap
still uses live LiDAR; it can now shift with a SLAM loop closure. Collision
Monitor's scan motion correction still uses `odom`.

The explorer leaves the goal active through brief pose lookup misses. It
still cancels for sustained pose loss, a stale map, repeated Collision Monitor
stops, or a goal timeout. Missing pose data is never replaced with a cached
steering command. Peer collision checks and reservations still apply.

If a Pi has no local map, start with `--no-explore` and capture the launch
output with `2>&1 | tee /tmp/swarm-start.log`. Check the first error from
`async_slam_toolbox_node` or `sllidar_node` before investigating merge.
Without an active SLAM node, the planner waiting for `map` and an empty
cooperative viewer are downstream symptoms.
