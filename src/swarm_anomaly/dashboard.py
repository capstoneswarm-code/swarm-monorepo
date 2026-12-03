"""Local warehouse dashboard for saved references and physical robot exports."""

import base64
import json
import math
import sqlite3
from contextlib import closing, suppress
from dataclasses import asdict
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from importlib.resources import files
from pathlib import Path
from tempfile import TemporaryDirectory
from typing import Any
from urllib.parse import urlsplit

import numpy as np

from swarm_anomaly.alignment import RigidTransform, resample_to_reference
from swarm_anomaly.detection import compare_maps
from swarm_anomaly.maps import UNKNOWN, OccupancyMap, load_map, load_map_pair
from swarm_anomaly.registration import landmark_fit, suggest_alignment
from swarm_anomaly.snapshots import MAX_CELLS, MAX_UPLOAD, load_snapshot, pack_grid, unpack_grid
from swarm_anomaly.warehouse_demo import write_warehouse_demo


class References:
    def __init__(self, path: Path) -> None:
        self.path = path
        path.parent.mkdir(parents=True, exist_ok=True)
        with closing(sqlite3.connect(path)) as db, db:
            db.execute(
                "CREATE TABLE IF NOT EXISTS maps "
                "(id INTEGER PRIMARY KEY, name TEXT UNIQUE COLLATE NOCASE, grid TEXT)"
            )

    def save(self, name: str, grid: OccupancyMap) -> int:
        if not isinstance(name, str) or not 1 <= len(name.strip()) <= 100:
            raise ValueError("Enter a reference name between 1 and 100 characters.")
        with closing(sqlite3.connect(self.path)) as db, db:
            try:
                cursor = db.execute(
                    "INSERT INTO maps(name,grid) VALUES(?,?)",
                    (name.strip(), json.dumps(pack_grid(grid))),
                )
            except sqlite3.IntegrityError as exc:
                raise ValueError(
                    "That reference name already exists. Choose another name."
                ) from exc
            return int(cursor.lastrowid)

    def listing(self) -> list[dict[str, Any]]:
        with closing(sqlite3.connect(self.path)) as db:
            return [
                {"id": i, "name": n}
                for i, n in db.execute("SELECT id,name FROM maps ORDER BY name COLLATE NOCASE")
            ]

    def get(self, key: int) -> dict[str, Any]:
        with closing(sqlite3.connect(self.path)) as db:
            row = db.execute("SELECT grid FROM maps WHERE id=?", (key,)).fetchone()
        if row is None:
            raise ValueError("Choose a saved reference.")
        return json.loads(row[0])


def analyze(action: str, body: dict[str, Any], library: References) -> dict[str, Any]:
    source = unpack_grid(body["observed"])
    ref = unpack_grid(library.get(int(body["reference"])))
    if action == "preview":
        mode = body.get("mode")
        if mode == "auto":
            fit = suggest_alignment(ref, source)
            if fit is None:
                return {"aligned": False}
        elif mode == "corners":
            fit = landmark_fit(
                np.asarray(body["ref_points"], dtype=float),
                np.asarray(body["obs_points"], dtype=float),
                max(ref.resolution, source.resolution),
            )
        elif mode == "common":
            fit = RigidTransform()
        else:
            raise ValueError("Choose an alignment method.")
    elif action == "compare":
        fit = RigidTransform(**body["transform"])
    else:
        raise ValueError("Unknown analysis action.")
    aligned = resample_to_reference(ref, source, transform=fit)
    known = int(np.count_nonzero((ref.cells != UNKNOWN) & (aligned.cells != UNKNOWN)))
    if action == "preview":
        return {
            "aligned": True,
            "transform": asdict(fit),
            "grid": pack_grid(aligned),
            "coverage": known / ref.cells.size,
            "known": known,
        }
    if not known:
        raise ValueError("The maps have no overlapping known cells. Review the alignment.")
    area = body["min_area_cm2"]
    if type(area) not in (int, float) or not math.isfinite(area) or not 0 < area <= 1e9:
        raise ValueError("Enter a positive minimum area in cm² (up to 1 billion).")
    # Float32 ROS resolution can put an integral cell count just above an integer.
    count = area / (ref.resolution * 100) ** 2
    if math.isclose(count, round(count), rel_tol=1e-7):
        count = round(count)
    tolerance = body.get("tolerance_cm", 0)
    if type(tolerance) not in (int, float) or not math.isfinite(tolerance) or tolerance < 0:
        raise ValueError("Enter a nonnegative boundary tolerance in cm.")
    result = compare_maps(
        ref, aligned, min_cells=max(1, math.ceil(count)), tolerance_m=tolerance / 100
    )
    colors = np.zeros(len(result.changes) + 1, dtype=np.uint8)
    for change in result.changes:
        colors[change.id] = 1 if change.kind == "added" else 2
    ranked = sorted(result.changes, key=lambda c: -c.cell_count)
    return {
        "changes": [asdict(c) for c in ranked[:200]],
        "total": len(ranked),
        "min_cells": result.min_cells,
        "coverage": result.comparable_fraction,
        "added": int((colors == 1).sum()),
        "removed": int((colors == 2).sum()),
        "mask": base64.b64encode(colors[result.labels].tobytes()).decode("ascii"),
    }


def handler_for(library: References, demo: Path) -> type[BaseHTTPRequestHandler]:
    assets = files("swarm_anomaly").joinpath("templates")

    class Handler(BaseHTTPRequestHandler):
        def send_bytes(self, data: bytes, media_type: str, status: int = 200) -> None:
            self.send_response(status)
            self.send_header("Content-Type", media_type)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.end_headers()
            self.wfile.write(data)

        def reply(self, value: object, status: int = 200) -> None:
            self.send_bytes(json.dumps(value, allow_nan=False).encode(), "application/json", status)

        def do_GET(self) -> None:
            path = urlsplit(self.path).path
            resources = {
                "/": ("dashboard.html", "text/html; charset=utf-8"),
                "/dashboard.js": ("dashboard.js", "text/javascript"),
                "/dashboard.css": ("dashboard.css", "text/css"),
            }
            if path in resources:
                name, media = resources[path]
                self.send_bytes(assets.joinpath(name).read_bytes(), media)
            elif path == "/api/references":
                self.reply(library.listing())
            elif path.startswith("/api/references/") and path.rsplit("/", 1)[1].isdecimal():
                try:
                    self.reply(library.get(int(path.rsplit("/", 1)[1])))
                except (ValueError, OverflowError):
                    self.reply({"error": "Reference not found."}, 404)
            elif path in ("/warehouse/", "/warehouse/map.png", "/warehouse/alerts.json"):
                name = path.split("/")[-1] or "index.html"
                media = {
                    "index.html": "text/html; charset=utf-8",
                    "map.png": "image/png",
                    "alerts.json": "application/json",
                }[name]
                self.send_bytes((demo / name).read_bytes(), media)
            else:
                self.send_error(HTTPStatus.NOT_FOUND)

        def do_POST(self) -> None:
            path = self.path
            if path not in (
                "/api/upload",
                "/api/reference-files",
                "/api/save",
                "/api/preview",
                "/api/compare",
            ):
                self.send_error(HTTPStatus.NOT_FOUND)
                return
            origin = self.headers.get("Origin")
            host = self.headers.get("Host", "")
            if host.split(":")[0] not in ("localhost", "127.0.0.1") or (
                origin and origin != f"http://{host}"
            ):
                self.reply({"error": "Use the local dashboard to submit maps."}, 403)
                return
            try:
                length = int(self.headers.get("Content-Length", "0"))
                if not 0 < length <= MAX_UPLOAD:
                    self.reply({"error": "Choose a nonempty file or request up to 32 MiB."}, 413)
                    return
                expected = "application/zip" if path == "/api/upload" else "application/json"
                if self.headers.get_content_type() != expected:
                    self.reply({"error": "Unsupported request format."}, 415)
                    return
                raw = self.rfile.read(length)
                if path == "/api/upload":
                    self.reply(pack_grid(load_snapshot(raw)))
                    return
                body = json.loads(raw)
                if not isinstance(body, dict):
                    raise ValueError("Expected a map request.")
                if path == "/api/reference-files":
                    grid = load_map_pair(
                        body["yaml"],
                        body["image_name"],
                        base64.b64decode(body["image"], validate=True),
                        max_cells=MAX_CELLS,
                    )
                    self.reply(pack_grid(grid))
                elif path == "/api/save":
                    self.reply({"id": library.save(body["name"], unpack_grid(body["grid"]))}, 201)
                else:
                    self.reply(analyze(path.split("/")[-1], body, library))
            except (ValueError, KeyError, TypeError, OverflowError, OSError) as exc:
                self.reply({"error": str(exc)}, 400)

    return Handler


def run_dashboard(port: int, database: Path, references: list[Path]) -> None:
    library = References(database)
    for path in references:
        grid = load_snapshot(path.read_bytes()) if path.suffix.lower() == ".zip" else load_map(path)
        match = next(
            (x for x in library.listing() if x["name"].casefold() == path.stem.casefold()), None
        )
        if match is None:
            library.save(path.stem, grid)
        elif library.get(match["id"]) != pack_grid(grid):
            raise ValueError(f"A different reference already uses the name '{path.stem}'.")
    with TemporaryDirectory() as temp:
        demo = Path(temp)
        write_warehouse_demo(demo, quiet=True)
        with ThreadingHTTPServer(("127.0.0.1", port), handler_for(library, demo)) as server:
            print(f"Warehouse dashboard at http://127.0.0.1:{server.server_port}/", flush=True)
            with suppress(KeyboardInterrupt):
                server.serve_forever()
