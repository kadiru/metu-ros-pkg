"""Replay the published pre-kick losses in Webots and register the trials in Hoca."""

import argparse
from concurrent.futures import ThreadPoolExecutor
from copy import deepcopy
from hashlib import sha256
import json
from pathlib import Path
import shutil
from uuid import uuid4

import numpy as np

from compare_pass_evaluators import STACK, run_variants
from controller_versions import MATCH_VERSIONS_FILE, load_catalog, source_build
from decision_timeline import DecisionTimelines, webots_path
from roboturk.pass_evaluation import MOTION_AWARE
from role_viewer import read_recording


VARIANTS = (
    ("pass-handoff", "v1.1.0", MOTION_AWARE),
    ("pass-early-shield", "Earlier shielding", MOTION_AWARE),
    ("pass-early-abort", "Earlier abort", MOTION_AWARE),
)
BASELINE = VARIANTS[0][0]
RELEASE_IDS = {"blue": "team-wide@1.1.0", "yellow": "team-wide@1.0.0"}


def run_case(timelines, recorded, case, seconds, webots):
    seed = case["seed"]
    prior = recorded / str(seed) / BASELINE
    fork = (prior / "fork.json").read_bytes()
    initial = json.loads(fork)
    expected = next(row for row in case["runs"] if row["key"] == BASELINE)
    actor = initial["owner"]
    original, prior_samples = read_recording(prior / "match")
    old_loss = expected["outcome_tick"]
    thief = original["frames"][old_loss]["control"]
    if original["seed"] != seed or thief is None or original["keys"][thief][0] != "yellow":
        raise ValueError(f"Recording does not contain the reported Yellow takeover for {seed}")
    practice = (prior / "limits.json").is_file()
    match_id = uuid4().hex[:12]
    source = f"/matches/{match_id}/"
    locations = {}
    for key, _, _ in VARIANTS:
        run_id = uuid4().hex[:12]
        locations[key] = timelines.directory(f"{source}?trial={run_id}") / "trial", run_id
    rows = list(run_variants(initial, seed, seconds, webots, practice, locations,
                             variants=VARIANTS, controllers={key: key for key, _, _ in VARIANTS}))
    for row in rows:
        path = locations[row["key"]][0] / "match"
        trace, samples = read_recording(path)
        if not np.array_equal(samples[0], prior_samples[0]) or (
            trace["frames"][0]["opening_velocities"] != original["frames"][0]["opening_velocities"]
        ):
            raise ValueError(f"Recorded opening does not match Webots on {seed}")
        frame = trace["frames"][old_loss]
        control = frame["control"]
        row["control_at_original_loss"] = None if control is None else (
            f"{trace['keys'][control][0][0].upper()}{trace['keys'][control][1]}"
        )
        row["first_yellow_tick"] = next((
            tick for tick, frame in enumerate(trace["frames"])
            if frame["control"] is not None and trace["keys"][frame["control"]][0] == "yellow"
        ), None)
        yellow_tick = row["first_yellow_tick"]
        row["first_yellow_s"] = trace["frames"][yellow_tick]["clock"] if yellow_tick is not None else None
        row["carrier_controlled_every_frame"] = all(frame["control"] == actor for frame in trace["frames"])
        if row["result"] == "no_pass" and row["carrier_controlled_every_frame"]:
            row["outcome"] = f"{row['actor']} kept the ball through full trial"
            row["outcome_tick"] = len(trace["frames"]) - 1
        if row["outcome_tick"] is not None:
            row["outcome_s"] = trace["frames"][row["outcome_tick"]]["clock"]
        last_setup_tick = row["kick_tick"] if row["kick_tick"] is not None else row["outcome_tick"]
        opening = trace["frames"] if last_setup_tick is None else trace["frames"][:last_setup_tick + 1]
        row["setup_count"] = sum(
            "Pass outlet" in frame["roles"] and (tick == 0 or "Pass outlet" not in trace["frames"][tick - 1]["roles"])
            for tick, frame in enumerate(opening)
            if frame["control"] == actor
        )
        if row["key"] == BASELINE and (
            row["result"] != "pre_release_loss" or row["outcome_tick"] != old_loss
            or not np.array_equal(samples, prior_samples)
        ):
            raise ValueError(f"v1.1.0 did not exactly reproduce the recorded loss for {seed}")
    outcome = dict(seed=seed, match=source, layout=case["layout"], start_sha256=sha256(fork).hexdigest(),
                   original_loss_tick=old_loss, original_loss_s=original["frames"][old_loss]["clock"],
                   runs=rows)
    return outcome, locations


def publish(timelines, sessions, trials, seconds, build, releases):
    cases = [{
        "seed": outcome["seed"], "path": outcome["match"], "trial": outcome["runs"][0]["variant"],
    } for outcome, _ in trials]
    for outcome, locations in trials:
        source = outcome["match"]
        parent = sessions / source.split("/")[2] / "run" / "match"
        parent.mkdir(parents=True)
        baseline = locations[BASELINE][0] / "match"
        for name in ("config.json", "positions.npz", "roles.json.gz"):
            shutil.copyfile(baseline / name, parent / name)
        stamp = dict(teams=releases, build=build)
        (parent / MATCH_VERSIONS_FILE).write_text(json.dumps(stamp) + "\n")
        comparison = dict(
            team="blue", opponent="yellow", seconds=seconds, runs=outcome["runs"],
            cases=cases, seed=outcome["seed"], original_loss_s=outcome["original_loss_s"],
            original_loss_tick=outcome["original_loss_tick"],
        )
        for row in outcome["runs"]:
            versions = deepcopy(releases)
            if row["key"] != BASELINE:
                versions["blue"].update(id=row["key"], implementation=row["key"],
                                        name=row["label"], version=None)
            key = f"{source}?trial={row['variant']}"
            timelines.save(key, dict(source=key, title=f"Blue · {row['label']}", team="blue",
                status="finished", run="trial", run_mode="pass-comparison", fork_tick=0,
                fork_time=0.0, trial_end=row["trial_seconds"], build=build,
                controller_versions=dict(teams=versions, build=build), pass_comparison=comparison))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("sessions", type=Path, help="Hoca match archive directory")
    parser.add_argument("recorded", type=Path, help="Native run directory from the 24-start comparison")
    parser.add_argument("--reference", type=Path,
                        default=STACK / "media/match-viewer/pass-handoff-comparison.json")
    parser.add_argument("--webots", type=Path)
    args = parser.parse_args()
    reference = json.loads(args.reference.read_text())
    cases = [case for case in reference["fresh_cases"] if any(
        row["key"] == BASELINE and row["result"] == "pre_release_loss" for row in case["runs"]
    )]
    if not cases:
        parser.error("The reference comparison has no pre-kick losses.")
    webots = args.webots.resolve() if args.webots else webots_path({})
    if not webots:
        parser.error("Choose a Webots executable.")
    build = source_build()
    catalog = load_catalog()
    releases = {team: dict(catalog["releases"][key], id=key) for team, key in RELEASE_IDS.items()}
    sessions = args.sessions.resolve()
    timelines = DecisionTimelines(sessions, webots)
    seconds = reference["fresh"]["seconds"]

    def play(case):
        return run_case(timelines, args.recorded.resolve(), case, seconds, webots)

    with ThreadPoolExecutor(max_workers=min(3, len(cases))) as pool:
        trials = list(pool.map(play, cases))
    publish(timelines, sessions, trials, seconds, build, releases)
    print(json.dumps(dict(build=build, source_build=reference["build"], opponent=releases["yellow"]["id"],
                          seconds=seconds, cases=[outcome for outcome, _ in trials]), indent=2))


if __name__ == "__main__":
    main()
