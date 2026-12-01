"""Generate launch-time Nav2 parameters for the measured SWARM chassis."""

import json
import math
from pathlib import Path
import warnings

import yaml


def box(front: float, rear: float, left: float, right: float) -> str:
    return json.dumps([[front, left], [-rear, left], [-rear, -right], [front, -right]])


def stopping_box(extents, travel, angle, direction):
    """Bound all body corners during a stop; no assumed fixed turn centre.

    Heading can move either way up to angle; centre travel is bounded by travel.
    In a direction band the centre cannot move backwards relative to its
    initial heading if the heading excursion is less than pi/2.
    """
    f, b, l, r = extents
    corners = ((f,l), (-b,l), (-b,-r), (f,-r))
    angle = min(abs(angle), math.pi)
    xs, ys = [], []
    for x, y in corners:
        phase = math.atan2(y, x)
        angles = [-angle, angle, 0.]
        angles += [k*math.pi/2-phase for k in range(-4, 5)
                   if -angle <= k*math.pi/2-phase <= angle]
        for t in angles:
            xs.append(x*math.cos(t)-y*math.sin(t))
            ys.append(x*math.sin(t)+y*math.cos(t))
    side = travel * math.sin(min(angle, math.pi/2))
    ahead = travel if direction >= 0 or angle >= math.pi/2 else 0.
    behind = travel if direction <= 0 or angle >= math.pi/2 else 0.
    return box(max(xs)+ahead, -min(xs)+behind, max(ys)+side, -min(ys)+side)


def oriented_stop_zones(zone, extents, travel, stop_time, radius, smooth):
    """First match wins in Nav2 VelocityPolygon; fallback covers out-of-band commands."""
    vmax, wmax = smooth["max_velocity"][0], smooth["max_velocity"][2]
    vmin = smooth["min_velocity"][0]
    horizon = max(.5, stop_time)
    names = []
    def add(name, points, lo, hi, angular):
        names.append(name)
        zone[name] = dict(points=points, linear_min=lo, linear_max=hi,
                          theta_min=-angular, theta_max=angular)
    add("rest", box(*extents), 0., 0., 0.)
    add("straight_ahead", stopping_box(extents, travel, 0., 1), 0., vmax, 0.)
    add("straight_back", stopping_box(extents, travel, 0., -1), vmin, 0., 0.)
    # A pivot command can retain some translation from a preceding command.
    # Use the full travel bound for uncertain prior linear motion; do not
    # assume a pivot is stationary at the instant braking begins.
    # For normal forward/backward motion, keep the directional envelope.
    add("pivot", stopping_box(extents, travel, wmax*horizon, 0), 0., 0., wmax)
    for rate, suffix in ((.10,"low"), (.20,"medium"), (wmax,"full")):
        add("ahead_"+suffix, stopping_box(extents, travel, rate*horizon, 1), 0., vmax, rate)
        add("back_"+suffix, stopping_box(extents, travel, rate*horizon, -1), vmin, 0., rate)
    # Preserve the previous full-sweep safety envelope for unexpected commands.
    extent = max(radius + math.sqrt(2)*.01, math.hypot(max(extents[:2]), max(extents[2:]))) + travel
    add("swept", box(extent,extent,extent,extent), -1., 1., 4.)
    zone.update(type="velocity_polygon", holonomic=False, min_points=1, velocity_polygons=names)


LATTICE_FILE = Path(__file__).with_name("swarm_diff_drive_2cm.json")
LATTICE_RESOLUTION = .02
# Preserve ZIP #3 geometry and planner endpoint tolerance.
ORIENTED_PADDING = .01
ORIENTED_GOAL_MARGIN = 0.
ORIENTED_GOAL_TOLERANCE = .05


def configure(defaults: Path, profile: str, radius: float | None, chassis: Path | None,
              orientation_aware: bool = False):
    config = yaml.safe_load(defaults.read_text())
    mini = profile == "mini_demo"
    if profile not in ("standard", "mini_demo"):
        raise ValueError("Choose standard or mini_demo")
    if orientation_aware and not mini:
        raise ValueError("orientation_aware:=true requires profile:=mini_demo")
    measured = yaml.safe_load(Path(__file__).with_name("swarm_chassis.yaml").read_text())
    geometry = yaml.safe_load(chassis.read_text()) if chassis else measured
    keys = ("front_m", "rear_m", "left_m", "right_m")
    front, rear, left, right = (float(geometry[key]) for key in keys)
    if any(not math.isfinite(geometry[k]) or not measured[k] <= geometry[k] <= 1 for k in keys):
        raise ValueError("Chassis extents must enclose the measured SWARM chassis on every side")
    minimum = math.hypot(max(front, rear), max(left, right))
    if radius is None:
        radius = minimum
    if not math.isfinite(radius) or not minimum <= radius <= 1:
        raise ValueError(f"Supply enclosing robot_radius >= {minimum:.6f} m (round up)")
    if mini:
        travel, stop_time = geometry.get("stop_travel_m"), geometry.get("stop_time_s")
        if orientation_aware and travel is None and stop_time is None:
            travel, stop_time = .05, .5
            warnings.warn("Using provisional stopping bounds of 0.05 m and 0.5 s. "
                          "The moving StopZone retains its 0.07 m minimum extension.", stacklevel=2)
        if travel is None or stop_time is None:
            raise ValueError("mini_demo awaits measured stopping distance and time")
        travel, stop_time = float(travel), float(stop_time)
        if not (math.isfinite(travel) and 0 < travel <= 1 and math.isfinite(stop_time) and stop_time > 0):
            raise ValueError("Stopping bounds must be positive finite values; travel must be <= 1 m")
    global_radius = radius if mini else radius + .04
    for name, clearance in (("local_costmap", radius), ("global_costmap", global_radius)):
        params = config[name][name]["ros__parameters"]
        params["robot_radius"] = clearance
        params["footprint_padding"] = .01
        params["inflation_layer"]["inflation_radius"] = clearance + .10
        if name == "global_costmap":
            params["obstacle_layer"]["footprint_clearing_enabled"] = False
        elif mini:
            params["footprint"] = box(front, rear, left, right)
            params["resolution"] = .02
    if orientation_aware:
        global_map = config["global_costmap"]["global_costmap"]["ros__parameters"]
        global_map.update(footprint=box(front, rear, left, right), resolution=LATTICE_RESOLUTION)
        # The rectangle, not a second circular radius, is authoritative.
        for name in ("local_costmap", "global_costmap"):
            params = config[name][name]["ros__parameters"]
            params.pop("robot_radius", None)
        metadata = json.loads(LATTICE_FILE.read_text())["lattice_metadata"]
        if metadata["motion_model"] != "diff" or metadata["grid_resolution"] != LATTICE_RESOLUTION:
            raise ValueError("Expected a differential-drive primitive set at 0.02 m resolution")
        planner = config["planner_server"]["ros__parameters"]
        planner["GridBased"] = dict(
            plugin="nav2_smac_planner::SmacPlannerLattice", lattice_filepath=str(LATTICE_FILE.resolve()),
            tolerance=planner["GridBased"]["tolerance"], allow_unknown=False, allow_reverse_expansion=False,
            smooth_path=False, lookup_table_size=2.02, max_planning_time=2.0, rotation_penalty=5.0,
        )
    zone = config["collision_monitor"]["ros__parameters"]["StopZone"]
    zone.update(visualize=True, polygon_pub_topic="/collision_monitor/stop_zone")
    if not mini:
        zone["radius"] = radius + .07
        return config, global_radius

    smooth = config["velocity_smoother"]["ros__parameters"]
    smooth.update(max_velocity=[.08, 0., .40], min_velocity=[-.05, 0., -.40])
    control = config["controller_server"]["ros__parameters"]
    for controller in ("FollowPath", "HomeFollowPath"):
        control[controller].update(desired_linear_vel=.08, lookahead_dist=.22,
                                   min_approach_linear_velocity=.03, rotate_to_heading_angular_vel=.40)
    control["explore_goal_checker"]["xy_goal_tolerance"] = .08
    padding = .01
    f, b, l, r = (v + padding for v in (front, rear, left, right))
    if orientation_aware:
        # Use the same padded extents as both costmaps and the explorer.
        # Keep the existing minimum measured/provisional stop travel.
        oriented_stop_zones(zone, (f,b,l,r), max(.07, travel), stop_time, radius, smooth)
        for controller in ("FollowPath", "HomeFollowPath"):
            # Lattice primitives have a 0.24 m arc radius. This parameter
            # regulates speed, not feasibility. Shorter lookahead avoids
            # cutting across a turn in a 2 cm grid.
            control[controller].update(lookahead_dist=.12, regulated_linear_scaling_min_radius=.24)
        return config, global_radius
    # A square enclosing the entire corner sweep also covers all intermediate headings.
    sweep = radius + math.sqrt(2) * padding
    travel = max(.07, travel)
    zone.update(type="velocity_polygon", holonomic=False, min_points=1,
                velocity_polygons=["rest", "straight_ahead", "straight_back", "pivot", "swept"])
    def band(points, low, high, angular):
        return dict(points=points, linear_min=low, linear_max=high,
                    theta_min=-angular, theta_max=angular)

    zone["rest"] = band(box(f,b,l,r), 0., 0., 0.)
    zone["straight_ahead"] = band(box(f+travel,b,l,r), 0., 1., 0.)
    zone["straight_back"] = band(box(f,b+travel,l,r), -1., 0., 0.)
    zone["pivot"] = band(box(sweep,sweep,sweep,sweep), 0., 0., 4.)
    # Small steering corrections should not demand a full pivot in a corridor.
    # Bound displacement of any corner by arc length and lateral center
    # travel by path length times the maximum heading excursion.
    shallow_rate = .05
    angle = shallow_rate * max(.5, stop_time)
    if angle < math.pi / 2:
        drift = sweep * angle
        side = drift + travel * math.sin(angle)
        zone["shallow_ahead"] = band(box(f+drift+travel,b+drift,l+side,r+side), 0., 1., shallow_rate)
        zone["shallow_back"] = band(box(f+drift,b+drift+travel,l+side,r+side), -1., 0., shallow_rate)
        zone["velocity_polygons"][-1:-1] = ["shallow_ahead", "shallow_back"]
    extent = sweep + travel
    zone["swept"] = band(box(extent,extent,extent,extent), -1., 1., 4.)
    return config, global_radius
