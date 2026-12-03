"""Read the occupancy grid from a SWARM viewer ZIP without running its viewer."""

import base64
import io
import json
import zipfile
import zlib
from typing import Any

import numpy as np

from swarm_anomaly.maps import FREE, OCCUPIED, UNKNOWN, OccupancyMap

MAX_CELLS = 4_000_000
MAX_UPLOAD = 32 * 1024 * 1024


def pack_grid(grid: OccupancyMap) -> dict[str, Any]:
    height, width = grid.cells.shape
    return {
        "width": width,
        "height": height,
        "resolution": grid.resolution,
        "ox": grid.origin[0],
        "oy": grid.origin[1],
        "yaw": grid.origin[2],
        "encoding": "int8-row-major-bottom-up",
        "grid_b64": base64.b64encode(grid.cells.tobytes()).decode("ascii"),
    }


def unpack_grid(meta: dict[str, Any]) -> OccupancyMap:
    if not isinstance(meta, dict) or meta.get("encoding") != "int8-row-major-bottom-up":
        raise ValueError("Unsupported occupancy grid encoding.")
    w, h = meta.get("width"), meta.get("height")
    if type(w) is not int or type(h) is not int or min(w, h) <= 0 or w * h > MAX_CELLS:
        raise ValueError("Invalid occupancy grid dimensions.")
    geometry = [meta.get(key) for key in ("resolution", "ox", "oy", "yaw")]
    if any(type(n) not in (int, float) for n in geometry):
        raise ValueError("Missing or invalid grid resolution or origin.")
    encoded = meta.get("grid_b64")
    if not isinstance(encoded, str) or len(encoded) != 4 * ((w * h + 2) // 3):
        raise ValueError("Grid length does not match its dimensions.")
    raw = np.frombuffer(base64.b64decode(encoded, validate=True), dtype=np.int8)
    if raw.size != w * h or np.any((raw < -1) | (raw > 100)):
        raise ValueError("Invalid occupancy values or grid length.")
    cells = np.full(raw.shape, UNKNOWN, dtype=np.int8)
    cells[(raw >= 0) & (raw <= 25)] = FREE
    cells[raw >= 65] = OCCUPIED
    resolution, x, y, yaw = geometry
    return OccupancyMap(cells.reshape(h, w), resolution, (x, y, yaw))


def load_snapshot(data: bytes) -> OccupancyMap:
    if len(data) > MAX_UPLOAD:
        raise ValueError("Export exceeds the 32 MiB upload limit.")
    try:
        with zipfile.ZipFile(io.BytesIO(data)) as archive:
            entries = [entry for entry in archive.infolist() if entry.filename == "snapshot.json"]
            if len(entries) != 1 or entries[0].file_size > MAX_UPLOAD:
                raise ValueError(
                    "Choose a SWARM export containing one snapshot.json (up to 32 MiB)."
                )
            payload = json.loads(archive.read(entries[0]))
    except (zipfile.BadZipFile, RuntimeError, EOFError, zlib.error) as exc:
        raise ValueError("Cannot read the robot export ZIP.") from exc
    if not isinstance(payload, dict) or payload.get("schema") != "swarm-map-snapshot-v1":
        raise ValueError("Unsupported SWARM snapshot format.")
    return unpack_grid(payload.get("map"))
