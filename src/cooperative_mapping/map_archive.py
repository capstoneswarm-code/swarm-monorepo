"""A bounded, display-only archive of the last verified shared map."""
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import tempfile

from core import Grid, MAX_BODY


class SharedArchive:
    def __init__(self, path: Path) -> None:
        self.path = path
        self.latest = None
        self.saved_key = None
        try:
            with path.open("rb") as file:
                data = file.read(MAX_BODY + 1)
            if len(data) > MAX_BODY:
                raise ValueError("Archived grid exceeds the size limit")
            payload = json.loads(data)
            pose = payload["pose"]
            if not isinstance(pose, list) or len(pose) != 3 or not all(math.isfinite(v) for v in pose):
                raise ValueError("Invalid transform in archive")
            if not all(isinstance(payload[k], str) for k in ("run_id", "peer_run_id", "captured")):
                raise ValueError("Invalid archive metadata")
            self.latest = dict(payload, grid=Grid.unpack(payload["packet"]))
            if "votes" in payload:
                try:
                    votes = Grid.unpack(payload["votes"])
                    grid = self.latest["grid"]
                    if votes.data.shape != grid.data.shape or votes.geometry != grid.geometry:
                        self.latest.pop("votes", None)
                except (ValueError, TypeError, KeyError):
                    self.latest.pop("votes", None)
            self.saved_key = self.key(self.latest)
        except (OSError, ValueError, TypeError, KeyError):
            pass  # A missing/corrupt display archive never affects live SLAM.

    @staticmethod
    def key(snapshot: dict) -> tuple:
        return (snapshot["run_id"], snapshot["peer_run_id"], snapshot["packet"]["revision"],
                tuple(snapshot["pose"]), (snapshot.get("votes") or {}).get("revision"))

    def remember(self, output: dict, run_id: str, peer_run_id: str) -> None:
        latest = dict(run_id=run_id, peer_run_id=peer_run_id,
                      packet=output["packet"], grid=output["grid"], pose=output["pose"],
                      captured=datetime.now(timezone.utc).isoformat(timespec="seconds"))
        if output.get("votes"):
            latest["votes"] = output["votes"]
        if self.latest is None or self.key(self.latest) != self.key(latest):
            self.latest = latest

    def for_session(self, run_id: str, peer_run_id: str | None) -> dict | None:
        latest = self.latest
        if (latest and latest["run_id"] == run_id
                and (peer_run_id is None or latest["peer_run_id"] == peer_run_id)):
            return latest
        return None

    def flush(self) -> None:
        latest = self.latest
        if latest is None:
            return
        key = self.key(latest)
        if key == self.saved_key:
            return
        payload = {k: v for k, v in latest.items() if k != "grid"}
        body = json.dumps(payload, separators=(",", ":"), allow_nan=False).encode()
        if len(body) > MAX_BODY:
            raise ValueError("Shared map archive exceeds the size limit")
        self.path.parent.mkdir(parents=True, exist_ok=True)
        temporary = None
        try:
            with tempfile.NamedTemporaryFile(dir=self.path.parent, delete=False) as f:
                temporary = f.name
                f.write(body)
                f.flush()
                os.fsync(f.fileno())
            os.replace(temporary, self.path)
            self.saved_key = key
        finally:
            if temporary:
                Path(temporary).unlink(missing_ok=True)
