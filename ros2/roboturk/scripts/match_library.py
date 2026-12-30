"""Index completed Webots sessions. Review progress lives outside the recorded run."""

from datetime import datetime, timezone
from functools import lru_cache
import gzip
import json
import math
from pathlib import Path
import re
from uuid import uuid4
from zipfile import BadZipFile
from zlib import error as ZlibError

import numpy as np

from controller_versions import MATCH_VERSIONS_FILE


def archive_folder(folder):
    path = Path(folder)
    return path if (path / "roles.json.gz").is_file() else path / "match"


def archive_ready(folder):
    archive = archive_folder(folder)
    return (archive / "roles.json.gz").is_file() and (archive / "positions.npz").is_file()


def read_recording(folder):
    folder = archive_folder(folder)
    with gzip.open(folder / "roles.json.gz", "rt") as source:
        log = json.load(source)
    with np.load(folder / "positions.npz") as records:
        samples = records["states"]
    keys, raw_frames = log["keys"], log["frames"]
    if not raw_frames or samples.shape != (len(raw_frames), 4 + 3 * len(keys)):
        raise ValueError("Positions and roles must contain the same match samples")
    if not np.isfinite(samples).all():
        raise ValueError("Match positions must be finite")
    return log, samples


def version_path(folder):
    for directory in (folder, folder.parent):
        path = directory / MATCH_VERSIONS_FILE
        if path.is_file():
            return path
    return None


@lru_cache(maxsize=512)
def _summary(directory, archive, versions, _signature):
    # Retain only the small index row, never the arrays or the forecast model.
    spec_path = directory / "spec.json"
    spec = json.loads(spec_path.read_text())
    if spec["mode"] != "league_match":
        return None
    log, _ = read_recording(archive)
    frames = log["frames"]
    last = frames[-1]
    dt = float(log["dt"])
    if (last.get("stage") != "POST_GAME" or not math.isfinite(dt) or dt <= 0
            or any(not math.isclose(frame["clock"], i * dt, abs_tol=1e-4)
                   for i, frame in enumerate(frames))):
        return None
    metadata = directory / "match.json"
    if metadata.is_file():
        launch = json.loads(metadata.read_text())
        created = datetime.fromisoformat(launch["created_at"])
        mode, team = launch["mode"], launch["team"]
    else:
        # Older setups wrote spec.json immediately before starting Webots.
        stat = spec_path.stat()
        stamp = min(getattr(stat, "st_birthtime", stat.st_mtime), stat.st_mtime)
        created = datetime.fromtimestamp(stamp, timezone.utc)
        mode, team = ("practice" if spec.get("team_strategies") else "game"), None
    snapshot = json.loads(versions.read_text()) if versions else spec["controller_versions"]
    teams = {}
    for color in ("blue", "yellow"):
        entry = snapshot["teams"][color]
        teams[color] = {key: entry[key] for key in ("id", "name", "version")}
    score = last["score"]
    if len(score) != 2 or any(type(goals) is not int for goals in score):
        return None
    return dict(
        id=directory.name, created_at=created.astimezone(timezone.utc).isoformat(),
        estimated=not metadata.is_file(), mode=mode, team=team, teams=teams, score=score,
        periods=spec.get("periods", 2), half_seconds=spec["half_seconds"],
        frames=len(frames), dt=dt, duration=last["clock"],
        robots=[f"{color[0].upper()}{number}" for color, number in log["keys"]],
    )


def match_info(directory):
    if not re.fullmatch("[a-f0-9]{12}", directory.name) or directory.is_symlink():
        return None
    try:
        archive = archive_folder(directory / "run")
        versions = version_path(archive)
        files = [directory / "spec.json", archive / "roles.json.gz", archive / "positions.npz"]
        if (directory / "match.json").is_file():
            files.append(directory / "match.json")
        if versions:
            files.append(versions)
        return _summary(directory, archive, versions, tuple(p.stat().st_mtime_ns for p in files))
    except (OSError, EOFError, KeyError, AttributeError, TypeError, ValueError, IndexError,
            BadZipFile, ZlibError):
        # An interrupted run or one damaged archive must not hide the rest of the library.
        return None


def _review(info, data):
    if info and isinstance(data, dict):
        frame, robot = data.get("frame"), data.get("robot")
        if type(frame) is int and 0 <= frame < info["frames"] and robot in info["robots"]:
            return dict(frame=frame, robot=robot, seconds=round(frame * info["dt"], 4))
    raise ValueError("Select a recorded frame and robot from a completed match.")


def save_review(directory, data):
    review = _review(match_info(directory), data)
    temporary = directory / f".review-{uuid4().hex}.tmp"
    try:
        temporary.write_text(json.dumps(review) + "\n")
        temporary.replace(directory / "review.json")
    finally:
        temporary.unlink(missing_ok=True)
    return review


def library(root):
    rows = []
    for spec in root.glob("*/spec.json"):
        info = match_info(spec.parent)
        if not info:
            continue
        try:
            review = _review(info, json.loads((spec.parent / "review.json").read_text()))
        except (OSError, ValueError):
            review = None
        rows.append(dict(info, review=review))
    return sorted(rows, key=lambda row: row["created_at"], reverse=True)
