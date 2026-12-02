"""Serve the existing single-map inspector for a selected cooperative map."""
import base64
from collections import OrderedDict
from threading import Lock
from urllib.parse import urlsplit, parse_qs
from uuid import uuid4

from core import transform
from distributed import compose
from map_analysis import export_zip, snapshot_payload
from web_map import PAGE, png_grid


def xyz(pose):
    return dict(zip(("x", "y", "yaw"), pose)) if pose else None


class Inspector:
    def __init__(self, node) -> None:
        self.node = node
        self.lock = Lock()
        self.export_lock = Lock()
        self.images = OrderedDict()
        self.snapshots = OrderedDict()
        self.page = PAGE.replace("fetch('/", "fetch('./")
        self.page = self.page.replace("<h1>Swarm map inspector</h1>",
                                      '<h1>Swarm map inspector</h1><a href="/">Back to swarm view</a>')
        self.page = self.page.replace(
            " drawClearance();\n if(state.pose)",
            """ drawClearance();
 const other=state.peer;
 if(other?.pose){const p=other.pose,a=worldToPixel(p.x,p.y),r=other.radius/meta.resolution;
 ctx.beginPath();ctx.arc(...a,r,0,Math.PI*2);ctx.fillStyle='#d14f23';ctx.fill();
 for(const [n,c] of [['local','#d4ad00'],['global','#da42b3']]){
   const clearance=other.clearance?.[n]?.radius;if(!$('nav-clearance').checked||!clearance)continue;
   ctx.beginPath();ctx.arc(...a,clearance/meta.resolution,0,Math.PI*2);
   ctx.lineWidth=1.5/view.scale;ctx.strokeStyle=c;ctx.stroke();
 }
 if(other.goal){const g=worldToPixel(other.goal.x,other.goal.y),s=7/view.scale;
   ctx.strokeStyle='#d14f23';ctx.lineWidth=2/view.scale;ctx.beginPath();
   ctx.moveTo(g[0]-s,g[1]-s);ctx.lineTo(g[0]+s,g[1]+s);
   ctx.moveTo(g[0]-s,g[1]+s);ctx.lineTo(g[0]+s,g[1]-s);ctx.stroke();
 }
 if($('nav-waypoints').checked&&other.navigation?.points?.length){
   ctx.strokeStyle='#d14f23';ctx.lineWidth=2/view.scale;ctx.beginPath();
   other.navigation.points.forEach((p,i)=>i?ctx.lineTo(...worldToPixel(...p)):ctx.moveTo(...worldToPixel(...p)));
   ctx.stroke();
 }
 }
 if(state.pose)""",
        )

    def metadata(self, grid, version):
        with self.lock:
            if version not in self.images:
                h, w = grid.data.shape
                self.images[version] = dict(version=version, width=w, height=h,
                    resolution=grid.resolution, ox=grid.x, oy=grid.y, yaw=grid.yaw,
                    png=base64.b64encode(png_grid(grid.data)).decode(),
                    stamp_sec=0, stamp_nanosec=0)
                if len(self.images) > 4:
                    self.images.popitem(last=False)
            return self.images[version]

    def get(self, url):
        parsed = urlsplit(url)
        _, _, key, route = parsed.path.split("/", 3)
        if key not in ("swarm1", "swarm2", "shared", "last-shared"):
            raise ValueError("Unknown map")
        if route == "":
            return self.page.encode(), "text/html; charset=utf-8", None
        if route == "export":
            token = parse_qs(parsed.query).get("token", [""])[0]
            with self.lock:
                item = self.snapshots.get(token)
            if item is None or item[0] != key:
                raise ValueError("Snapshot expired. Resume live and pause again.")
            if not self.export_lock.acquire(blocking=False):
                raise ValueError("Another export is running.")
            try:
                return export_zip(item[1], self.page), "application/zip", f"{key}-map-export.zip"
            finally:
                self.export_lock.release()
        grid, version, state, scan = self.node.inspection_data(key)
        if route == "state":
            return state, "application/json", None
        if grid is None:
            raise ValueError("Map unavailable. For a lost shared alignment, return to the swarm view.")
        meta = self.metadata(grid, version)
        if route == "map":
            return meta, "application/json", None
        if route == "snapshot":
            payload = snapshot_payload(grid.data, meta, state, scan)
            payload["token"] = uuid4().hex
            with self.lock:
                self.snapshots[payload["token"]] = key, payload
                if len(self.snapshots) > 4:
                    self.snapshots.popitem(last=False)
            return payload, "application/json", None
        raise ValueError("Unknown inspector route")


def pose_state(robot, debug, alignment=None):
    """Represent a robot in the selected inspector's coordinate frame."""
    pose = robot.get("pose")
    goal = (robot.get("intent") or {}).get("goal")
    nav = debug.get("navigation")
    if alignment is not None:
        pose = compose(alignment, pose) if pose else None
        goal = compose(alignment, goal) if goal else None
        if nav and nav["points"]:
            nav = dict(nav, points=transform(nav["points"], alignment).tolist())
    return dict(pose=xyz(pose), goal=xyz(goal), radius=robot.get("radius", 0.14),
                status=("Navigating" if goal else debug.get("status", "")),
                navigation=nav, clearance=debug.get("clearance", {}),
                frontiers=debug.get("frontiers") if alignment is None else None)
