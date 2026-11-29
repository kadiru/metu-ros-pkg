"""Replay the remaining playing time with the selected Webots source checkout."""

import argparse
import gzip
import json
import math
from pathlib import Path
import subprocess
import sys

import numpy as np

from roboturk.five_roles import CFG, TEAMS, kickoff


PLAYING = ("NORMAL_FIRST_HALF", "NORMAL_SECOND_HALF")


def remainder_periods(log, tick, timing):
    frame = log["frames"][tick]
    dt = log["dt"]
    stage, left = frame.get("stage"), frame.get("stage_seconds")
    if stage in PLAYING and left is not None:
        periods = [(stage, max(0, round(left / dt)))]
        if stage == PLAYING[0]:
            second = timing.get("half_seconds") if timing.get("periods") == 2 else max(
                (sample.get("stage_seconds") or 0 for sample in log["frames"]
                 if sample.get("stage") == PLAYING[1]), default=0,
            )
            if second:
                periods.append((PLAYING[1], round(second / dt)))
    else:
        periods = [(None, round((log["frames"][-1]["clock"] - frame["clock"]) / dt))]
    periods = [period for period in periods if period[1] > 0]
    if not periods:
        raise ValueError("Choose a frame before the match ends.")
    return periods


def match_totals(log, start=0):
    """Count a reception when the intended robot is the first to control the pass."""
    frames, keys = log["frames"], log["keys"]
    totals = {team: dict(goals=0, passes=0, completed=0, shots=0) for team in TEAMS}
    kicks = [event for event in log["events"] if event["event"] in
             ("pass", "restart_pass", "kickoff_kick", "shot") and event["tick"] >= start]
    for team, initial, final in zip(TEAMS, frames[start]["score"], frames[-1]["score"], strict=True):
        totals[team]["goals"] = final - initial
    for index, event in enumerate(kicks):
        actor = event["actor"]
        receiver = event.get("receiver")
        tick = event["tick"]
        team = totals[keys[actor][0]]
        if receiver is None:
            team["shots"] += event["event"] == "shot"
            continue
        team["passes"] += 1
        end = tick + 1 + round(2.5 / log["dt"])
        if index + 1 < len(kicks):
            end = min(end, kicks[index + 1]["tick"] + 1)
        for frame in frames[tick + 1:end]:
            if frame.get("restart") != frames[tick].get("restart"):
                break
            owner = frame.get("control")
            if owner is not None and owner != actor:
                team["completed"] += owner == receiver
                break
    return {"score": frames[-1]["score"], "teams": totals}


def play_remainder(runner, root, webots):
    spec = json.loads((root / "fork.json").read_text())
    initial = spec["initial"]
    dt = CFG.dt
    frames, positions, events = [], [], []
    restart_offset = 0
    for index, (stage, ticks) in enumerate(spec["periods"]):
        segment = root / f"period-{index + 1}"
        if index:
            world = kickoff(spec["seed"] + 202, TEAMS[1 - spec["seed"] % 2], -initial["sign"])
            initial.update(
                robots=[[r.key.team, r.key.id, r.x, r.y, r.yaw, 0, 0, 0] for r in world.robots],
                ball=[0, 0, 0, 0, CFG.ball_radius, 0], owner=None, sign=world.attack_sign,
            )
            restart_offset = frames[-1]["restart"] + 1
        seconds = math.ceil((ticks + 1) * dt)
        # Older runners use a short timeout for previews without a pause marker.
        # A preview past this segment's end leaves the runner in fast mode.
        initial["preview_seconds"] = seconds + 1
        state = segment.with_suffix(".json")
        state.write_text(json.dumps(initial, allow_nan=False))
        command = [sys.executable, str(runner), str(segment), "--fork-state", str(state),
                   "--seed", str(spec["seed"]), "--seconds", str(seconds), "--live-viewer"]
        if webots:
            command.extend(["--webots", webots])
        subprocess.run(command, check=True, timeout=max(65, 2 * seconds))
        with gzip.open(segment / "roles.json.gz", "rt") as source:
            trace = json.load(source)
        if len(trace["frames"]) <= ticks:
            raise ValueError("Webots ended before the period clock expired.")
        offset = len(frames)
        for step, frame in enumerate(trace["frames"][:ticks]):
            frames.append(dict(frame, clock=round((offset + step) * dt, 6), stage=stage,
                               stage_seconds=round((ticks - step) * dt, 6) if stage else None,
                               restart=restart_offset + frame["restart"]))
        with np.load(segment / "positions.npz") as data:
            positions.extend(data["states"][:ticks])
            last_position = data["states"][ticks].copy()
        for event in trace["events"]:
            if event["tick"] < ticks:
                events.append({key: value + offset if key in ("tick", "kick_tick") else value
                               for key, value in event.items()})
        final = trace["frames"][ticks]
        initial["score"] = final["score"]
    frames.append(dict(final, clock=round(len(frames) * dt, 6), stage="POST_GAME",
                       stage_seconds=0.0, restart=restart_offset + final["restart"]))
    positions.append(last_position)
    archive = root / "match"
    archive.mkdir()
    recording = dict(trace, frames=frames, events=events, score=final["score"], seconds=len(frames) * dt)
    (archive / "roles.json.gz").write_bytes(gzip.compress(json.dumps(recording, separators=(",", ":")).encode(), mtime=0))
    np.savez_compressed(archive / "positions.npz", states=np.array(positions))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runner", type=Path)
    parser.add_argument("root", type=Path)
    parser.add_argument("--webots")
    args = parser.parse_args()
    play_remainder(args.runner, args.root, args.webots)
