"""Run two Webots trials from a Hoca possession frame, changing one team's evaluator."""

import argparse
from copy import deepcopy
import json
from pathlib import Path
import re
import subprocess
import sys
from uuid import uuid4

import numpy as np

from controller_versions import load_catalog, source_build
from decision_timeline import DecisionTimelines, fork_input, webots_path
from match_remainder import match_totals
from roboturk.pass_evaluation import COORDINATED, MOTION_AWARE, RANKED
from role_viewer import read_recording, recorded_versions


STACK = Path(__file__).resolve().parents[1]


def opening_result(trace, actor):
    frames, keys = trace["frames"], trace["keys"]

    def robot(index):
        team, number = keys[index]
        return f"{team[0].upper()}{number}"

    takeover = next((i for i, frame in enumerate(frames)
                     if frame.get("control") not in (None, actor)), len(frames))
    first = next((e for e in trace["events"] if e.get("actor") == actor and e["tick"] < takeover
                  and e.get("pass_evaluation")), None)
    kick = next((e for e in trace["events"] if e.get("actor") == actor and e["tick"] < takeover
                 and e["event"] == "pass"), None)
    report = first["pass_evaluation"] if first else None
    base = {"actor": robot(actor), "decision_tick": first["tick"] if first else 0,
            "evaluation": report, "kick_tick": kick["tick"] if kick else None,
            "receiver": robot(kick["receiver"]) if kick else None}
    if not kick:
        owner = frames[takeover]["control"] if takeover < len(frames) else None
        result = f"{robot(owner)} took possession before the pass" if owner is not None else "No pass in the opening possession"
        return dict(base, outcome=result, outcome_tick=takeover if owner is not None else None)
    deadline = kick["tick"] + round(2.5 / trace["dt"])
    next_kick = next((e["tick"] for e in trace["events"] if e["tick"] > kick["tick"] and "origin" in e), deadline)
    if (takeover > min(next_kick, deadline) or takeover >= len(frames)
            or frames[takeover]["restart"] != frames[kick["tick"]]["restart"]):
        deflection = next((e for e in trace["events"] if e["event"] == "kick_trace"
                           and e["kick_tick"] == kick["tick"] and e["outcome"] == "deflected"), None)
        if deflection:
            return dict(base, outcome="Deflected · no confirmed reception", outcome_tick=deflection["tick"])
        return dict(base, outcome="No confirmed reception", outcome_tick=None)
    owner = frames[takeover]["control"]
    outcome = f"{robot(owner)} received" if owner == kick["receiver"] else (
        f"{robot(owner)} intercepted" if keys[owner][0] != keys[actor][0] else f"{robot(owner)} recovered"
    )
    return dict(base, outcome=outcome, outcome_tick=takeover)


def run_pair(sessions, match_id, tick, seconds=8, webots=None):
    source = f"/matches/{match_id}/"
    folder = sessions / match_id / "run" / "match"
    log, samples = read_recording(folder)
    config = json.loads((folder / "config.json").read_text())
    if not 0 <= tick < len(log["frames"]):
        raise ValueError("Choose a recorded possession frame.")
    initial = fork_input(log, samples, tick, config)
    actor = initial["owner"]
    if actor is None:
        raise ValueError("Choose a frame with an established ball carrier.")
    team, _ = log["keys"][actor]
    opponent = "yellow" if team == "blue" else "blue"
    versions = recorded_versions(folder, catalog=load_catalog())["teams"]
    strategies = initial["options"].setdefault("team_strategies", {
        side: dict(strategy="balanced", pass_preference=0, controller=release["implementation"])
        for side, release in versions.items()
    })
    if (versions[team]["implementation"] not in ("balanced", "priority")
            or strategies[team].get("pass_evaluator") not in (None, RANKED)):
        raise ValueError("This pair compares a recorded ranked evaluator with the motion-aware evaluator.")
    build = source_build(STACK)
    opponent_evaluator = strategies[opponent].get("pass_evaluator") or (
        COORDINATED if strategies[opponent].get("controller") == "coordinated" else RANKED
    )
    timelines = DecisionTimelines(sessions, webots)
    records, summaries = [], []
    baseline_state = None
    for evaluator, title in ((RANKED, "Ranked"), (MOTION_AWARE, "Motion-aware")):
        state = deepcopy(initial)
        state["options"]["team_strategies"][team]["pass_evaluator"] = evaluator
        state["preview_seconds"] = seconds + 1
        variant = uuid4().hex[:12]
        key = f"{source}?trial={variant}"
        run = timelines.directory(key) / "trial"
        run.mkdir(parents=True)
        fork = run / "fork.json"
        fork.write_text(json.dumps(state, allow_nan=False, indent=2) + "\n")
        command = [sys.executable, str(STACK / "scripts/run_five_roles.py"), str(run / "match"),
                   "--seed", str(log["seed"]), "--seconds", str(seconds), "--fork-state", str(fork),
                   "--live-viewer", "--motion-audit"]
        if webots:
            command += ["--webots", str(webots)]
        limits = state["options"]["team_limits"]
        if config.get("practice_limits_file") and limits and limits[team] == limits[opponent]:
            limit_file = run / "limits.json"
            limit_file.write_text(json.dumps(limits[team]) + "\n")
            command += ["--practice-limits-file", str(limit_file)]
        print(f"Running {team} {evaluator} at {source} frame {tick}", file=sys.stderr, flush=True)
        with (run / "launch.log").open("w") as output:
            subprocess.run(command, stdout=output, stderr=subprocess.STDOUT, check=True, timeout=90)
        trace, actual = read_recording(run / "match")
        if len(actual) < round(seconds / log["dt"]) or trace["keys"] != log["keys"]:
            raise ValueError(f"Incomplete Webots trial in {run}")
        if baseline_state is None:
            baseline_state = actual[0].copy()
        elif not np.array_equal(baseline_state, actual[0]):
            raise ValueError("The Webots starts differ between evaluators.")
        if trace["frames"][0]["control"] != actor:
            raise ValueError("The reconstructed start lost the recorded carrier.")
        report = opening_result(trace, actor)
        summaries.append(dict(report, evaluator=evaluator, label=title, variant=variant,
                              totals=match_totals(trace)))
        releases = deepcopy(versions)
        name = {"balanced": "Hoca Team", "priority": "Hoca Local"}[releases[team]["implementation"]]
        releases[team].update(id=f"{releases[team]['id']}:{evaluator}", name=f"{name} · {title}",
                              pass_evaluator=evaluator)
        releases[opponent]["pass_evaluator"] = opponent_evaluator
        start = log["frames"][tick]["clock"]
        records.append((key, dict(source=key, title=f"{team.title()} · {title} evaluator",
                                  team=team, status="finished", run=run.name, run_mode="pass-comparison",
                                  fork_tick=tick, fork_time=start, trial_end=start + trace["frames"][-1]["clock"],
                                  build=build, controller_versions=dict(build=build, teams=releases))))
    comparison = dict(team=team, opponent=opponent, opponent_evaluator=opponent_evaluator,
                      opponent_version=versions[opponent]["version"], seconds=seconds, runs=summaries)
    for key, record in records:
        timelines.save(key, dict(record, pass_comparison=comparison))
    return dict(match_id=match_id, fork_tick=tick, fork_time=records[0][1]["fork_time"],
                seed=log["seed"], build=build, team_strategies=strategies,
                limits=initial["options"]["team_limits"], **comparison)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("sessions", type=Path)
    parser.add_argument("match_id", help="Hoca's 12-character match ID")
    parser.add_argument("tick", type=int, help="Recorded frame where the carrier controls the ball")
    parser.add_argument("--seconds", type=int, default=8)
    parser.add_argument("--webots", type=Path)
    args = parser.parse_args()
    if not re.fullmatch(r"[a-f0-9]{12}", args.match_id) or args.seconds <= 0:
        parser.error("Choose a valid match ID and a positive trial duration.")
    print(json.dumps(run_pair(args.sessions.resolve(), args.match_id, args.tick, args.seconds,
                              args.webots or webots_path({})), indent=2))
