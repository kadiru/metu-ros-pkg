"""Compare three Blue pass controllers against fixed Yellow on matched Webots starts."""

import argparse
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
from copy import deepcopy
import json
import math
from pathlib import Path
import random
import re
from statistics import median
import subprocess
import sys
from uuid import uuid4

from controller_versions import load_catalog, source_build
from decision_timeline import DecisionTimelines, fork_input, webots_path
from match_remainder import match_totals
from roboturk.five_roles import CFG
from roboturk.pass_evaluation import COORDINATED, MOTION_AWARE, RANKED
from role_viewer import read_recording, recorded_versions


STACK = Path(__file__).resolve().parents[1]
HANDOFF = "pass-handoff"
VARIANTS = (
    ("ranked", "Ranked", RANKED),
    ("motion-aware", "Motion-aware", MOTION_AWARE),
    (HANDOFF, "Pass handoff", MOTION_AWARE),
)


def opening_result(trace, actor):
    frames, keys = trace["frames"], trace["keys"]

    def robot(index):
        team, number = keys[index]
        return f"{team[0].upper()}{number}"

    takeover = next((i for i, frame in enumerate(frames)
                     if frame.get("control") not in (None, actor)
                     or frame["restart"] != frames[0]["restart"]), len(frames))
    first = next((e for e in trace["events"] if e.get("actor") == actor and e["tick"] < takeover
                  and e.get("pass_evaluation")), None)
    launch = next((e for e in trace["events"] if e.get("actor") == actor and e["tick"] < takeover
                   and "origin" in e), None)
    kick = launch if launch and launch["event"] == "pass" else None
    report = first["pass_evaluation"] if first else None
    base = {"actor": robot(actor), "decision_tick": first["tick"] if first else 0,
            "evaluation": report, "kick_tick": kick["tick"] if kick else None,
            "release_s": round(frames[kick["tick"]]["clock"] - frames[0]["clock"], 3) if kick else None,
            "receiver": robot(kick["receiver"]) if kick else None}
    if not kick:
        if launch:
            return dict(base, result="other_release", outcome="Shot before a pass was released",
                        outcome_tick=launch["tick"])
        owner = frames[takeover]["control"] if takeover < len(frames) else None
        lost = owner is not None and keys[owner][0] != keys[actor][0]
        result = f"{robot(owner)} took possession before the pass" if owner not in (None, actor) else "No pass in the opening possession"
        return dict(base, result="pre_release_loss" if lost else "no_pass",
                    outcome=result, outcome_tick=takeover if owner not in (None, actor) else None)
    deadline = kick["tick"] + round(2.5 / trace["dt"])
    next_kick = next((e["tick"] for e in trace["events"] if e["tick"] > kick["tick"] and "origin" in e), len(frames))
    if (takeover > deadline or takeover >= next_kick or takeover >= len(frames)
            or frames[takeover]["restart"] != frames[kick["tick"]]["restart"]):
        deflection = next((e for e in trace["events"] if e["event"] == "kick_trace"
                           and e["kick_tick"] == kick["tick"] and e["outcome"] == "deflected"), None)
        if deflection:
            return dict(base, result="deflected", outcome="Deflected · no confirmed reception", outcome_tick=deflection["tick"])
        return dict(base, result="unconfirmed", outcome="No confirmed reception", outcome_tick=None)
    owner = frames[takeover]["control"]
    outcome = f"{robot(owner)} received" if owner == kick["receiver"] else (
        f"{robot(owner)} intercepted" if keys[owner][0] != keys[actor][0] else f"{robot(owner)} recovered"
    )
    result = "received" if owner == kick["receiver"] else (
        "intercepted" if keys[owner][0] != keys[actor][0] else "recovered_by_teammate"
    )
    return dict(base, result=result, outcome=outcome, outcome_tick=takeover)


def run_variants(initial, seed, seconds, webots, practice, locations, *, team="blue",
                 variants=VARIANTS, controllers=None):
    baseline = None
    actor = initial["owner"]
    for variant, label, evaluator in variants:
        run, run_id = locations[variant]
        state = deepcopy(initial)
        strategy = state["options"]["team_strategies"][team]
        strategy["pass_evaluator"] = evaluator
        overrides = controllers if controllers is not None else {HANDOFF: HANDOFF}
        strategy["controller"] = overrides.get(variant, strategy["controller"])
        run.mkdir(parents=True)
        fork = run / "fork.json"
        fork.write_text(json.dumps(state, allow_nan=False, indent=2) + "\n")
        command = [sys.executable, str(STACK / "scripts/run_five_roles.py"), str(run / "match"),
                   "--seed", str(seed), "--seconds", str(seconds), "--fork-state", str(fork),
                   "--live-viewer", "--motion-audit", "--webots", str(webots)]
        if practice:
            limits = state["options"]["team_limits"]
            limit_file = run / "limits.json"
            limit_file.write_text(json.dumps(limits[team]) + "\n")
            command += ["--practice-limits-file", str(limit_file)]
        with (run / "launch.log").open("w") as output:
            subprocess.run(command, stdout=output, stderr=subprocess.STDOUT, check=True, timeout=90, cwd=STACK)
        trace, actual = read_recording(run / "match")
        if len(actual) < round(seconds / trace["dt"]):
            raise ValueError(f"Incomplete Webots trial in {run}")
        frame = trace["frames"][0]
        observed = (trace["keys"], actual[0].tolist(), frame["opening_velocities"],
                    frame["ball_z"], frame["ball_vz"], frame["attack_sign"], frame["score"])
        if baseline is None:
            baseline = observed
        elif observed != baseline:
            raise ValueError(f"The Webots starts differ at {run}")
        if frame["control"] != actor:
            raise ValueError(f"The reconstructed start lost the recorded carrier in {run}")
        yield dict(opening_result(trace, actor), controller=strategy["controller"], evaluator=evaluator,
                   label=label, variant=run_id, key=variant, totals=match_totals(trace),
                   body_contacts=trace["robot_clearance"]["contact_episodes"],
                   trial_seconds=trace["frames"][-1]["clock"])


def fresh_start(initial, seed):
    rng = random.Random(seed)
    lane = seed % 3
    sign = rng.choice((-1, 1))
    mirror = rng.choice((-1, 1))
    ox, oy = rng.uniform(-1.65, -0.95), rng.uniform(-0.65, 0.65)
    carrier_yaw = rng.uniform(-0.35, 0.85)
    field_players = rng.sample((1, 2, 3, 4), 4)
    carrier = field_players[0]
    v = rng.uniform(0.0, 0.42)

    def jitter():
        return rng.uniform(-0.09, 0.09)

    def pose(team, number, x, y, yaw, vx=0.0, vy=0.0):
        return [team, number, sign * x, sign * mirror * y,
                yaw * mirror + (math.pi if sign < 0 else 0), sign * vx, sign * mirror * vy, 0.0]

    robots = [
        pose("blue", 0, -4.18, 0, 0),
        pose("blue", carrier, ox, oy, carrier_yaw),
        pose("blue", field_players[1], ox + 1.75 + jitter(), oy + 0.42 + jitter(), rng.uniform(-2.8, 2.8)),
        pose("blue", field_players[2], ox + 1.12 + jitter(), oy - 1.50 + jitter(), rng.uniform(-2.8, 2.8)),
        pose("blue", field_players[3], ox - 1.22 + jitter(), oy + 0.84 + jitter(), rng.uniform(-0.8, 0.3)),
        pose("yellow", 0, 4.18, 0, math.pi),
        pose("yellow", 1, ox + 0.57 + jitter(), oy + 0.56 + jitter(), -2.5, -v, -v / 2),
        pose("yellow", 2, ox + 1.07 + jitter(), oy + (0.29 if lane else 0.94) + jitter(), math.pi, -v / 2),
        pose("yellow", 3, ox + 0.70 + jitter(), oy + (-0.82 if lane == 2 else -2.0) + jitter(), 2.3, 0.0, v),
        pose("yellow", 4, 2.1 + jitter(), 1.25 + jitter(), math.pi),
    ]
    ball_x = ox + CFG.possession_x * math.cos(carrier_yaw)
    ball_y = oy + CFG.possession_x * math.sin(carrier_yaw)
    return dict(initial, robots=sorted(robots, key=lambda row: row[:2]), owner=carrier, sign=sign,
                ball=[sign * ball_x, sign * mirror * ball_y, 0.0, 0.0, CFG.ball_radius, 0.0],
                score=[0, 0])


def fresh_panel(output, initial, first_seed, starts, seconds, webots, practice, jobs):
    output.mkdir(parents=True, exist_ok=False)

    def play(seed):
        locations = {key: (output / str(seed) / key, None) for key, _, _ in VARIANTS}
        results = list(run_variants(fresh_start(initial, seed), seed, seconds, webots, practice, locations))
        print(f"Finished fresh Webots start {seed}", file=sys.stderr, flush=True)
        return dict(seed=seed, layout=("open flank", "one blocked lane", "two blocked lanes")[seed % 3],
                    runs=results)

    with ThreadPoolExecutor(max_workers=jobs) as pool:
        cases = list(pool.map(play, range(first_seed, first_seed + starts)))
    totals = []
    for key, label, _ in VARIANTS:
        reports = [run for case in cases for run in case["runs"] if run["key"] == key]
        counts = Counter(run["result"] for run in reports)
        times = [run["release_s"] for run in reports if run["release_s"] is not None]
        totals.append(dict(key=key, label=label, starts=starts, attempts=len(times),
                           completed=counts["received"], interceptions=counts["intercepted"],
                           pre_release_losses=counts["pre_release_loss"],
                           median_release_s=round(median(times), 3) if times else None,
                           outcomes=dict(counts), body_contacts=sum(run["body_contacts"] for run in reports)))
    return dict(first_seed=first_seed, starts=starts, seconds=seconds, totals=totals, cases=cases)


def run_comparison(sessions, match_id, tick, seconds, webots, fresh=None):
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
    catalog = load_catalog()
    versions = recorded_versions(folder, catalog=catalog)["teams"]
    strategies = initial["options"].setdefault("team_strategies", {
        side: dict(strategy="balanced", pass_preference=0, controller=release["implementation"])
        for side, release in versions.items()
    })
    team, _ = log["keys"][actor]
    opponent = "yellow" if team == "blue" else "blue"
    implementation = versions[team]["implementation"]
    if implementation not in ("balanced", "priority") or strategies[team].get("pass_evaluator") not in (None, RANKED):
        raise ValueError("Choose a possession frame recorded with a ranked baseline.")
    if fresh and (team != "blue" or implementation != "balanced"):
        raise ValueError("The fresh panel starts from a Blue Hoca Team v1.0.0 match configuration.")
    variants = VARIANTS if implementation == "balanced" else VARIANTS[:2]
    build = source_build(STACK)
    opponent_evaluator = strategies[opponent].get("pass_evaluator") or (
        COORDINATED if strategies[opponent].get("controller") == "coordinated" else RANKED
    )
    limits = initial["options"]["team_limits"]
    practice = bool(config.get("practice_limits_file") and limits and limits["blue"] == limits["yellow"])
    timelines = DecisionTimelines(sessions, webots)
    locations = {}
    for variant, _, _ in variants:
        run_id = uuid4().hex[:12]
        locations[variant] = timelines.directory(f"{source}?trial={run_id}") / "trial", run_id
    summaries = list(run_variants(initial, log["seed"], seconds, webots, practice, locations,
                                  team=team, variants=variants))
    start = log["frames"][tick]["clock"]
    comparison = dict(team=team, opponent=opponent, opponent_evaluator=opponent_evaluator,
                      opponent_version=versions[opponent]["version"], seconds=seconds, runs=summaries)

    def save_trials():
        for report in summaries:
            release = deepcopy(versions)
            if report["key"] == HANDOFF:
                release_id = "team-wide@1.1.0"
                release[team] = {"id": release_id, **catalog["releases"][release_id]}
            elif report["key"] != "ranked":
                release[team].update(id=f"{release[team]['id']}:{MOTION_AWARE}",
                                     name=f"{release[team]['name']} · Motion-aware")
            release[team]["pass_evaluator"] = report["evaluator"]
            release[opponent]["pass_evaluator"] = opponent_evaluator
            key = f"{source}?trial={report['variant']}"
            timelines.save(key, dict(source=key, title=f"{team.title()} · {report['label']}",
                                     team=team, status="finished", run="trial", run_mode="pass-comparison",
                                     fork_tick=tick, fork_time=start, trial_end=start + report["trial_seconds"],
                                     build=build, controller_versions=dict(build=build, teams=release),
                                     pass_comparison=comparison))

    save_trials()
    print("Saved Hoca trials " + ", ".join(f"{row['label']}={row['variant']}" for row in summaries),
          file=sys.stderr, flush=True)
    panel = None
    if fresh:
        output, first_seed, starts, jobs = fresh
        panel = fresh_panel(output, initial, first_seed, starts, seconds, webots, practice, jobs)
        comparison["fresh"] = {key: value for key, value in panel.items() if key != "cases"}
        save_trials()
    return dict(match_id=match_id, fork_tick=tick, fork_time=start,
                seed=log["seed"], build=build, team_strategies=strategies, limits=limits,
                **comparison, fresh_cases=panel["cases"] if panel else [])


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("sessions", type=Path)
    parser.add_argument("match_id", help="Hoca's 12-character match ID")
    parser.add_argument("tick", type=int, help="Recorded frame where the carrier controls the ball")
    parser.add_argument("--seconds", type=int, default=8)
    parser.add_argument("--webots", type=Path)
    parser.add_argument("--fresh-output", type=Path, help="Store fresh matched starts in this new directory.")
    parser.add_argument("--fresh-seed", type=int, default=39104000)
    parser.add_argument("--fresh-starts", type=int, default=24)
    parser.add_argument("--jobs", type=int, default=3, help="Number of fresh Webots starts to run concurrently.")
    args = parser.parse_args()
    if not re.fullmatch(r"[a-f0-9]{12}", args.match_id) or min(args.seconds, args.fresh_starts, args.jobs) <= 0:
        parser.error("Choose a valid match ID and positive trial duration and start count.")
    if args.fresh_output and args.fresh_output.exists():
        parser.error("Choose a new fresh-output directory.")
    webots = args.webots.resolve() if args.webots else webots_path({})
    if not webots:
        parser.error("Choose a Webots executable.")
    fresh = (args.fresh_output.resolve(), args.fresh_seed, args.fresh_starts, args.jobs) if args.fresh_output else None
    print(json.dumps(run_comparison(args.sessions.resolve(), args.match_id, args.tick, args.seconds,
                                    webots, fresh), indent=2))
