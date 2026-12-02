"""Separate Nav2 planning clearance from the checked physical footprint."""
import math

from wall_escape import configure_escape_stop


NAVIGATION_MARGIN_M = 0.10
PHYSICAL_FOOTPRINT_TOPIC = "/swarm/physical_footprint"


def body_polygon(radius: float) -> list[tuple[float, float]]:
    """Circumscribe the measured circle, so no polygon edge clips the body."""
    count = 32
    outer = radius / math.cos(math.pi / count)
    return [(outer * math.cos(math.tau * i / count),
             outer * math.sin(math.tau * i / count)) for i in range(count)]


def configure_clearance(config: dict, radius: float) -> None:
    navigation_radius = radius + NAVIGATION_MARGIN_M
    for name in ("local_costmap", "global_costmap"):
        costmap = config[name][name]["ros__parameters"]
        costmap["robot_radius"] = navigation_radius
        costmap["footprint"] = "[]"
        costmap["footprint_padding"] = 0.0
        # Footprint clearing with the larger planning circle could erase
        # real LiDAR hits needed by the escape behaviors.
        costmap["obstacle_layer"]["footprint_clearing_enabled"] = False
        costmap["inflation_layer"]["inflation_radius"] = navigation_radius + 0.10

    behavior = config["behavior_server"]["ros__parameters"]
    behavior["local_footprint_topic"] = PHYSICAL_FOOTPRINT_TOPIC
    behavior["global_footprint_topic"] = PHYSICAL_FOOTPRINT_TOPIC
    # Both behavior costmap checkers still see lethal obstacle cells. They
    # check the physical swept footprint instead of the planning margin.
    monitor = config["collision_monitor"]["ros__parameters"]
    monitor["FootprintApproach"]["footprint_topic"] = PHYSICAL_FOOTPRINT_TOPIC
    monitor["StopZone"]["radius"] = radius + 0.07
    configure_escape_stop(config, radius)
