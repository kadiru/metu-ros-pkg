"""Store a Hoca timeline and run its candidate from a recorded open-play state."""

import gzip
import hashlib
import json
import os
from datetime import datetime, timezone
from pathlib import Path
import re
import shutil
import signal
import subprocess
import sys
from threading import Lock, Thread
import time
from urllib.parse import urlencode
from uuid import uuid4

from coach_drafts import (RELAY_PARENT, RELAY_SOURCE, RELAY_TICK, RUNTIME_PATHS, apply_relay_example,
                          changed_runtime, coaching_history, coaching_requests, commit_release, describe_draft,
                          draft_definition)
from controller_versions import controller_strategy, load_catalog, match_releases, source_build
from decision_changes import STACK, checkout, create_candidate, git, validate_request
from match_remainder import remainder_periods
from roboturk.five_roles import CFG


TRIAL_SECONDS = 8


def fork_input(log, samples, tick, config):
    frame = log["frames"][tick]
    if (
        frame.get("mode", "running") != "running"
        or frame.get("restricted_to")
        or frame.get("placer") is not None
        or any(phase in ("Kickoff", "Restart") for phase in frame.get("phases", []))
    ):
        raise ValueError("Choose an open-play frame after the restart.")
    allocation = frame.get("allocation") or []
    velocities = [item.get("measured_velocity") for item in allocation]
    if (
        len(velocities) != len(log["keys"])
        or any(not v or len(v) != 3 for v in velocities)
        or len(log["keys"]) != 10
        or log["dt"] != CFG.dt
        or frame.get("ball_z") is None
        or frame.get("ball_vz") is None
    ):
        raise ValueError("This trial requires a 5v5 frame with recorded robot velocities.")
    positions = samples[tick]
    limits = next(
        (item["limits"] for item in reversed(log["frames"][: tick + 1]) if item.get("limits")),
        log.get("limits"),
    )
    options = (
        "team_strategies",
        "receive_profile",
        "open_play_policy",
        "smooth_carry",
        "tackle_policy",
        "tackle_selector",
        "keeper_cover",
        "keeper_timing",
        "keeper_lane",
        "pivot_fetch",
        "trajectory_planner",
        "errt_fallback",
        "commit_waypoints",
        "release_waypoint_early",
        "touchline_recovery",
        "crowded_fetch",
        "spin_releases",
        "pass_intercepts",
    )
    return {
        "robots": [
            list(key) + list(positions[4 + 3 * i : 7 + 3 * i]) + velocity
            for i, (key, velocity) in enumerate(zip(log["keys"], velocities, strict=True))
        ],
        "ball": list(positions[:4]) + [frame["ball_z"], frame["ball_vz"]],
        "sign": frame.get("attack_sign", log.get("sign", 1)),
        "owner": frame.get("control"),
        "score": frame["score"],
        "options": {key: config[key] for key in options if key in config} | {"team_limits": limits},
    }


def branch_replay(parent, timeline, trial=None, *, streaming=False):
    tick = timeline["fork_tick"]
    origin = parent["frames"][tick]
    take = tick if trial or streaming else tick + 1
    frames = parent["frames"][:take]
    positions = parent["positions"][:take]
    events = [event for event in parent["events"] if event[0] < tick]
    if trial:
        if parent["keys"] != trial["keys"] or parent["dt"] != trial["dt"]:
            raise ValueError("The Webots trial uses a different replay format.")
        for frame in trial["frames"]:
            stage = frame.get("stage") if timeline.get("run_mode") == "remainder" else (
                "Continued match"
                if timeline.get("promoted") and frame["t"] >= TRIAL_SECONDS
                else "Branch trial"
            )
            frames.append(dict(frame, t=round(origin["t"] + frame["t"], 6), stage=stage))
        positions.extend(trial["positions"])
        for index, label, kind, team, *extra in trial["events"]:
            if index == 0 and kind == "period" and label == origin.get("stage"):
                continue
            if extra and extra[0]:
                extra = [
                    extra[0]
                    | {
                        field: extra[0][field] + tick
                        for field in ("tick", "kick_tick")
                        if field in extra[0]
                    }
                ]
            events.append([tick + index, label, kind, team, *extra])
    elif not streaming:
        # The coach is changing this decision. The parent event at the fork belongs to its future.
        frames[-1] = dict(origin, stage="Branch point")
    return dict(
        parent,
        frames=frames,
        positions=positions,
        events=events,
        forecast=None,
        intro=dict(parent["intro"], frame=tick),
        active_timeline="branch",
    )


def candidate_controllers(record, manifest, build, strategies, recorded=None):
    teams = dict(recorded or match_releases(load_catalog(), None, strategies))
    target = record.get("team", "blue")
    selected = record.get("selected_controller")
    identity = record.get("controller", {})
    release_id = identity.get("id")
    if release_id and build and not build["working_copy_sha256"]:
        release_id += f"@{build['commit'][:12]}"
    original = {key: value for key, value in teams[target].items() if key != "definition"}
    definition = None if selected else draft_definition(manifest, identity)
    teams[target] = selected or dict(
        original, id=release_id,
        name=record.get("controller", {}).get("name", record["title"]),
        version=manifest.get("candidate_version"),
        implementation=manifest.get("implementation")
        or record.get("controller", {}).get("implementation")
        or teams[target]["implementation"],
        candidate=True, **({"definition": definition} if definition else {}),
    )
    return {"build": build, "teams": teams}


class DecisionTimelines:
    def __init__(self, root, webots, stack=STACK):
        self.root = root / "decision-timelines"
        self.webots = webots
        self.stack = stack
        self.lock = Lock()
        self.running = None
        self.process = None
        self.installed_controllers = None

    def controllers(self):
        if self.installed_controllers is None:
            catalog = load_catalog()
            self.installed_controllers = {}
            for release_id in catalog["installed"]:
                release = catalog["releases"][release_id]
                try:
                    date = git(self.stack, "show", "-s", "--format=%cI", release["introduced_by"])
                except ValueError:
                    date = None
                self.installed_controllers[release_id] = dict(
                    id=release_id,
                    name=release["name"],
                    version=release["version"],
                    implementation=release["implementation"],
                    created_at=date,
                    updated_at=date,
                    parent_id=release.get("parent"),
                    report={key: release[key] for key in ("title", "description", "trigger", "changes", "depends_on")},
                    **({"definition": release["definition"]} if "definition" in release else {}),
                )
        saved = {}
        for path in sorted((self.root / "controllers").glob("*.json")):
            release = json.loads(path.read_text())
            if "report" in release or release["id"] not in saved:
                saved[release["id"]] = release
        for release in saved.values():
            if release.get("name") == "Relay Outlet" and release.get("implementation") == "relay-outlet":
                release["name"] = "Hoca Lab"
                release.setdefault("report", {})["title"] = "Relay outlet"
        return self.installed_controllers | saved

    def backfill_controller_reports(self):
        legacy = {key for key, item in self.controllers().items()
                  if item.get("commit") and "observations" not in item.get("report", {})}
        if not legacy:
            return
        for path in (*self.root.glob("*/timeline.json"), *self.root.glob("*/alternatives/*/timeline.json")):
            record = json.loads(path.read_text())
            controller, build = record.get("controller"), record.get("build")
            if controller and build and f"{controller['id']}@{build['commit'][:12]}" in legacy:
                if record["status"] in ("ready", "continuing", "finished"):
                    self.save_controller(record)

    def save_controller(self, record):
        build = record.get("build")
        identity = record.get("controller")
        if (not identity or not build or build.get("working_copy_sha256") or record.get("selected_controller")
                or record.get("draft_state")):
            return
        team = record["controller_versions"]["teams"][record["team"]]
        commit = build["commit"]
        if not team["version"]:
            return
        manifest_path = Path(record["record"])
        repo = Path(git(self.stack, "rev-parse", "--show-toplevel"))
        relative = manifest_path.relative_to(record["worktree"])
        try:
            manifest = json.loads(git(repo, "show", f"{commit}:{relative.as_posix()}"))
        except ValueError:
            return
        request_file = manifest_path.with_name("request.json")
        request = json.loads(request_file.read_text()) if request_file.is_file() else {}
        evidence = request.get("evidence", {})
        plan = manifest["change_plan"]
        source, _, variant = record["source"].partition("?trial=")
        replay_url = f"{source}?timeline=branch&frame={record['fork_tick']}"
        if variant:
            replay_url += f"&trial={variant}"
        report = {
            "trigger": request.get("title", record["title"]),
            "description": request.get("intent", ""),
            "observations": [request["observation"]] if request.get("observation") else [
                event["label"] for event in evidence.get("events", [])
                if isinstance(event, dict) and event.get("tick") == record["fork_tick"]
                and isinstance(event.get("label"), str) and event["label"]
            ],
            "changes": plan["changes"], "depends_on": plan["dependencies"],
            "source_url": f"{source}?frame={record['fork_tick']}", "replay_url": replay_url,
            "comparisons": manifest.get("comparisons", []),
        }
        version = dict(
            identity,
            id=f"{identity['id']}@{commit[:12]}",
            commit=commit,
            version=team["version"],
            implementation=team["implementation"],
            updated_at=git(self.stack, "show", "-s", "--format=%cI", commit),
            report=report,
        )
        version.pop("definition", None)
        if "definition" in team:
            version["definition"] = team["definition"]
        self.store_release(version)

    def store_release(self, version):
        commit = version["commit"]
        report = version["report"]
        root = self.root / "controllers"
        root.mkdir(parents=True, exist_ok=True)
        name = re.sub(r"[^a-z0-9]+", "-", version["name"].lower()).strip("-")[:64] or "controller"
        number = re.sub(r"[^0-9.]", "", version["version"]) or "build"
        path = root / f"{name}-v{number}-{commit[:12]}.json"
        pending = path.with_suffix(".tmp")
        pending.write_text(json.dumps(version, indent=2) + "\n")
        pending.replace(path)
        changes = "\n".join(f"- {change}" for change in report["changes"])
        dependencies = "\n".join(f"- {item}" for item in report["depends_on"])
        observed = "\n".join(f"- {item}" for item in report["observations"])
        wiring = "\n".join(
            f"- `{edge['caller']}.{edge['slot']}` → `{edge['module']}` (revision {edge['revision']})"
            for edge in version.get("definition", {}).get("connections", [])
        )
        history = []
        for item in report.get("coaching_notes", []):
            history.append(
                f"### {item['title']}\n\n"
                f"{item['created_at']} · [Match frame {item['tick']}]({item['source_url']})\n\n"
                + (f"Observed: {item['observation']}\n\n" if item["observation"] else "")
                + f"Requested: {item['intent']}\n\n"
                + (f"Test: {item['acceptance']}\n\n" if item["acceptance"] else "")
                + ("\n".join(f"- {change}" for change in item["changes"])
                   if item["changes"] else "Implementation details pending.")
            )
        note = path.with_suffix(".md")
        draft = note.with_suffix(".md.tmp")
        draft.write_text(
            f"# {version['name']} v{version['version']}\n\n"
            + (f"{report['title']}\n\n" if report.get("title") else "") +
            f"Created {version['created_at']} · Updated {version['updated_at']}\n\n"
            f"Source commit `{commit}`\n\n"
            + (f"Parent: [{report['parent_name']}]({report['parent_url']})\n\n" if report.get("parent_url") else "")
            + f"## Change summary\n\n{changes}\n\n"
            + (f"## Module connections\n\n{wiring}\n\n" if wiring else "")
            + ("## Coaching history\n\n" + "\n\n".join(history) + "\n\n" if history else
               f"## Why it changed\n\n{report['trigger']}\n\n{report['description']}\n\n"
               + (f"## Observed\n\n{observed}\n\n" if observed else ""))
            + f"## Dependencies\n\n{dependencies}\n\n"
            f"[Original moment]({report['source_url']}) · [Webots trial]({report['replay_url']})\n"
        )
        draft.replace(note)

    def directory(self, source):
        path, _, variant = source.partition("?trial=")
        root = self.root / hashlib.sha256(path.encode()).hexdigest()[:20]
        return root / "alternatives" / variant if variant else root

    def alternatives(self, source):
        root = self.directory(source)
        variants = [path.parent.name for path in sorted(root.glob("alternatives/*/timeline.json"))]
        keys = [("", source)] + [(variant, f"{source}?trial={variant}") for variant in variants]
        return [dict(variant=variant, title=record["title"], promoted=bool(record.get("promoted")),
                     run_mode=record.get("run_mode"), draft_state=record.get("draft_state"),
                     draft_created_at=record.get("draft_created_at"),
                     team=record["team"], fork_tick=record["fork_tick"],
                     coaching_frames=[int(path.stem.split("-")[1]) for path in coaching_requests(Path(record["record"]))]
                     if record.get("draft_state") and record.get("record") else [],
                     coached=bool(record.get("record")))
                for variant, key in keys if (record := self.read(key))
                and not record.get("archived") and record.get("draft_state") != "discarded"]

    def read(self, source):
        path = self.directory(source) / "timeline.json"
        if not path.is_file():
            return None
        record = json.loads(path.read_text())
        attached = (
            self.running == source and self.process is not None and self.process.poll() is None
        )
        if (
            record["status"] in ("running", "switching", "continuing")
            and not attached
            and self.running != source
        ):
            record["status"] = "failed"
        return dict(record, resumable=attached and record["status"] == "ready")

    def save(self, source, record):
        path = self.directory(source) / "timeline.json"
        pending = path.with_suffix(".tmp")
        pending.write_text(
            json.dumps({k: v for k, v in record.items() if k != "resumable"}, indent=2) + "\n"
        )
        pending.replace(path)

    def create(self, source, request, log, *, separate=False, recorded=None, draft=False):
        validate_request(request)
        parent_source = source
        if separate or draft:
            fingerprint = hashlib.sha256(json.dumps(request, sort_keys=True).encode()).hexdigest()[:12]
            source += f"?trial={fingerprint}"
        clip = request["evidence"]
        tick = clip["review"]["tick"]
        if tick >= len(log["frames"]) or clip["source"].get("seed") != log["seed"]:
            raise ValueError("Choose a decision frame from this recording.")
        time = log["frames"][tick].get("clock", round(tick * log["dt"], 4))
        with self.lock:
            if request.get("target_draft") is not None:
                return self.append_coaching_request(parent_source, request, draft)
            existing = self.read(source)
            if existing:
                if existing.get("draft_state") == "discarded":
                    raise ValueError("This draft was discarded. Create a fresh draft from the match.")
                saved = Path(existing["record"]).with_name("request.json")
                if saved.is_file() and request == json.loads(saved.read_text()):
                    return existing, False
                raise ValueError("This match already has a candidate timeline.")
            current = (recorded or {}).get("teams", {}).get(request["team"], {})
            parent_id = request.get("controller_base") or current.get("id")
            example = request.get("example")
            if example and (not draft or (parent_source, tick, request["team"], parent_id)
                            != (RELAY_SOURCE, RELAY_TICK, "blue", RELAY_PARENT)):
                raise ValueError("The Relay Outlet example uses Blue's recorded controller at B1's pass.")
            parent = self.controllers().get(parent_id) if parent_id else None
            if request.get("controller_base") and parent is None:
                raise ValueError("Choose an available controller version to build on.")
            recorded_build = (recorded or {}).get("build") or {}
            same_controller = parent_id == current.get("id") and not recorded_build.get("working_copy_sha256")
            base = (recorded_build.get("commit") if same_controller else None) or (parent or {}).get("commit")
            candidate = create_candidate(request, stack=self.stack, base=base or "HEAD")
            if example:
                manifest_file = Path(candidate["record"])
                if not json.loads(manifest_file.read_text()).get("example_commit"):
                    apply_relay_example(Path(candidate["worktree"]), manifest_file)
            now = datetime.now(timezone.utc).isoformat(timespec="seconds")
            new_name = "" if draft else request.get("controller_name", "").strip()
            record = {key: value for key, value in candidate.items() if key != "created"} | {
                "source": source,
                "title": request["title"],
                "team": request["team"],
                "parent_timeline": "main",
                "fork_tick": tick,
                "fork_time": time,
                "status": "awaiting",
                "run": None,
                "trial_end": time,
                "controller": {
                    "id": candidate["branch"],
                    "name": new_name or (parent["name"] if parent else request["title"]),
                    "created_at": parent["created_at"] if parent and not new_name else now,
                    "updated_at": now,
                    "parent_id": parent_id,
                    "implementation": (parent or current).get("implementation"),
                },
            }
            if parent and "definition" in parent:
                record["controller"]["definition"] = parent["definition"]
            if draft:
                record.update(draft_state="editing", draft_created_at=now)
            self.directory(source).mkdir(parents=True, exist_ok=True)
            self.save(source, record)
            return dict(record, resumable=False), True

    def append_coaching_request(self, source, request, draft):
        variant, note_id = request["target_draft"], request.get("draft_id")
        if (not draft or request.get("example") or request.get("controller_base") or not isinstance(variant, str)
                or not re.fullmatch(r"[a-f0-9]{12}", variant) or not isinstance(note_id, str)
                or not re.fullmatch(r"[a-f0-9-]{36}", note_id)):
            raise ValueError("Choose a valid coaching draft.")
        record = self.read(f"{source}?trial={variant}")
        if (not record or record.get("draft_state") != "editing" or record.get("archived")
                or record["team"] != request["team"]):
            raise ValueError("Choose an open draft for this match and team.")
        manifest = Path(record["record"])
        notes = coaching_requests(manifest)
        for path in notes:
            if path.stem.endswith(f"-{note_id}"):
                if json.loads(path.read_text())["request"] == request:
                    return record, False
                raise ValueError("This coaching note was already saved. Reopen the event to add another.")
        folder = manifest.with_name("coaching-requests")
        folder.mkdir(exist_ok=True)
        tick = request["evidence"]["review"]["tick"]
        path = folder / f"{len(notes) + 1:06d}-{tick}-{note_id}.json"
        pending = path.with_suffix(".tmp")
        pending.write_text(json.dumps(dict(created_at=datetime.now(timezone.utc).isoformat(timespec="seconds"),
                                           request=request), indent=2) + "\n")
        pending.replace(path)
        return record, True

    def workspace_stack(self, record):
        return Path(record["worktree"]) / self.stack.relative_to(
            Path(git(self.stack, "rev-parse", "--show-toplevel"))
        )

    def draft_details(self, record):
        path = Path(record["record"])
        manifest = json.loads(path.read_text())
        stack = self.workspace_stack(record)
        details = describe_draft(stack, manifest, record, self.controllers())
        details["coaching_notes"] = coaching_history(path, record, manifest)
        tested = record.get("build")
        tested_definition = (record.get("controller_versions") or {}).get("teams", {}).get(record["team"], {}).get("definition")
        details["wiring_tested"] = details["definition"] == tested_definition
        details["can_save"] = bool((details["files"] or details["definition_changed"]) and tested
                                   and record["status"] in ("ready", "finished")
                                   and record.get("verified_draft") and details["wiring_tested"])
        return details

    def finish_draft(self, source, action, title=None, comparison=None):
        with self.lock:
            record = self.read(source)
            if not record or not record.get("draft_state"):
                raise ValueError("Open a coaching draft first.")
            if record["draft_state"] == "saved" and action == "save-version":
                return record
            if record["draft_state"] == "discarded" and action == "discard-draft":
                return record
            if record["draft_state"] != "editing" or record["status"] in ("running", "continuing", "switching"):
                raise ValueError("Finish replaying the open draft before making that change.")
            if action == "discard-draft":
                if self.running == source:
                    self.stop(record)
                record["draft_state"] = "discarded"
            else:
                if not isinstance(title, str) or not 0 < len(title.strip()) <= 100 or any(ord(c) < 32 for c in title):
                    raise ValueError("Enter a change title of up to 100 characters.")
                details = self.draft_details(record)
                if record.get("verified_draft") and not details["wiring_tested"]:
                    raise ValueError("The controller wiring changed after the replay. Replay the draft before saving.")
                if not details["can_save"]:
                    raise ValueError("Replay the draft's source changes before saving a version.")
                path = Path(record["record"])
                request = json.loads(path.with_name("request.json").read_text())
                parent, _, variant = source.partition("?trial=")
                fork_frame = record["fork_tick"]
                identity = record["controller"]
                parent_id = identity["parent_id"]
                base = self.controllers().get(parent_id)
                parent_link = dict(parent_name=f"{base['name']} v{base['version']}",
                                   parent_url=f"{parent}?{urlencode({'controller': parent_id})}") if base else {}
                report = dict(title=title.strip(), trigger=request["title"], description=request["intent"],
                              observations=[request["observation"]] if request.get("observation") else [],
                              changes=details["changes"] or details["files"], depends_on=details["depends_on"],
                              coaching_notes=details["coaching_notes"],
                              files=details["files"], comparison=comparison,
                              source_url=f"{parent}?frame={fork_frame}",
                              replay_url=f"{parent}?timeline=branch&trial={variant}&frame={fork_frame}",
                              **parent_link)
                now = datetime.now(timezone.utc).isoformat(timespec="seconds")
                release = dict(id=f"{identity['id']}@{details['version']}", name=details["name"],
                               version=details["version"], family_id=details["family_id"],
                               implementation=details["implementation"], parent_id=identity["parent_id"],
                               created_at=record.get("draft_created_at") or identity["updated_at"],
                               updated_at=now, report=report,
                               source=source, team=record["team"], draft_branch=record["branch"],
                               tested_build=record["build"], replay_mode=record["run_mode"],
                               **({"definition": details["definition"]} if details["definition"] else {}))
                release = commit_release(self.workspace_stack(record), path, release, record["build"])
                self.store_release(release)
                record.update(draft_state="saved", saved_release=release, expected_commit=release["commit"],
                              title=f"{record['team'].title()} · {release['name']} v{release['version']}")
                record["controller_versions"]["teams"][record["team"]] = release
            self.save(source, record)
            return record

    def select_controller(self, source, release_id, team, tick, log, samples, config, *, full=False,
                          recorded_build=None):
        release = self.controllers().get(release_id) if isinstance(release_id, str) else None
        if team not in ("blue", "yellow") or not release:
            raise ValueError("Choose a team and a saved controller version.")
        if type(tick) is not int or not 0 <= tick < len(log["frames"]):
            raise ValueError("Choose a frame on the main timeline.")
        fork_input(log, samples, tick, config)
        with self.lock:
            repo = Path(git(self.stack, "rev-parse", "--show-toplevel"))
            build = release.get("commit") or recorded_build or git(self.stack, "rev-parse", "HEAD")
            run_kind = ":remainder" if full else ""
            fingerprint = hashlib.sha256(f"{release_id}:{team}:{tick}:{build}{run_kind}".encode()).hexdigest()[:12]
            key = f"{source}?trial={fingerprint}"
            if self.read(key):
                return key
            worktree = self.root / "builds" / build
            if not worktree.exists():
                worktree.parent.mkdir(parents=True, exist_ok=True)
                checkout(repo, worktree, build)
            record = {
                "source": key, "title": f"{team.title()} · {release['name']} v{release['version']}",
                "team": team, "worktree": str(worktree), "selected_controller": release,
                "expected_commit": build, "parent_timeline": "main", "fork_tick": tick,
                "fork_time": log["frames"][tick]["clock"], "status": "awaiting", "run": None,
                "trial_end": log["frames"][tick]["clock"],
            }
            self.directory(key).mkdir(parents=True, exist_ok=True)
            self.save(key, record)
            return key

    def run(self, source, log, samples, config, duration, recorded=None, *, timing=None, full=False):
        with self.lock:
            record = self.read(source)
            if not record or record.get("promoted") or record.get("archived") or record.get("draft_state") in ("discarded", "saved"):
                raise ValueError("Open a candidate timeline that has yet to take over.")
            initial = fork_input(log, samples, record["fork_tick"], config)
            periods = remainder_periods(log, record["fork_tick"], timing or {}) if full else None
            initial["preview_seconds"] = TRIAL_SECONDS
            stack = self.workspace_stack(record)
            runner = stack / "scripts/run_five_roles.py"
            if not runner.is_file():
                raise ValueError("The candidate workspace is unavailable.")
            build = source_build(stack, RUNTIME_PATHS)
            if record.get("expected_commit") and (
                not build or build["commit"] != record["expected_commit"] or build["working_copy_sha256"]
            ):
                raise ValueError("The saved controller checkout no longer matches its version.")
            manifest = json.loads(Path(record["record"]).read_text()) if record.get("record") else {}
            if record.get("controller") and build and not build["working_copy_sha256"]:
                record["controller"]["updated_at"] = git(
                    stack, "show", "-s", "--format=%cI", build["commit"]
                )
            options = initial["options"]
            versions = candidate_controllers(
                record, manifest, build, options.get("team_strategies"), recorded
            )
            target = record.get("team", "blue")
            if record.get("draft_state") and not (
                versions["teams"][target].get("definition") != record["controller"].get("definition")
                or changed_runtime(stack, manifest["base_commit"])
            ):
                raise ValueError("Apply the coaching change in the draft workspace before replaying it.")
            strategies = options.get("team_strategies") or {
                team: {"strategy": "balanced", "pass_preference": 0} for team in ("blue", "yellow")
            }
            other = "yellow" if target == "blue" else "blue"
            opponent = versions["teams"][other]
            if opponent.get("commit") and opponent["commit"] != build["commit"]:
                raise ValueError("These teams require different controller builds. Choose compatible versions.")
            for team, version in versions["teams"].items():
                strategies[team] = controller_strategy(strategies[team], version)
            options["team_strategies"] = strategies
            if self.running is not None:
                active = self.read(self.running)
                if active["status"] != "ready":
                    raise ValueError("Wait for the active branch to finish.")
                self.stop(active)
            run = self.directory(source) / uuid4().hex[:12]
            run.mkdir()
            spec = run / "fork.json"
            spec.write_text(json.dumps(dict(initial=initial, periods=periods, seed=log["seed"])
                                       if full else initial, allow_nan=False))
            status = dict(
                record,
                status="running",
                run=run.name,
                build=build,
                trial_end=record["fork_time"],
                controller_versions=versions,
                run_mode="remainder" if full else "preview",
                verified_draft=False,
            )
            command = [
                sys.executable,
                str(runner),
                str(run / "match"),
                "--fork-state",
                str(spec),
                "--seed",
                str(log["seed"]),
                "--seconds",
                str(max(TRIAL_SECONDS + 1, duration)),
                "--live-viewer",
            ]
            if full:
                command = [sys.executable, str(Path(__file__).with_name("match_remainder.py")), str(runner), str(run)]
            if self.webots:
                command.extend(["--webots", self.webots])
            with (run / "launch.log").open("w") as output:
                process = subprocess.Popen(
                    command, stdout=output, stderr=subprocess.STDOUT, start_new_session=True
                )
            self.running, self.process = source, process
            try:
                self.save(source, status)
            except OSError:
                self.stop(status)
                raise
            Thread(target=self.monitor, args=(source, process, status), daemon=True).start()
            return status

    def monitor(self, source, process, status):
        folder = self.trial_folder(status)
        if status.get("run_mode") == "remainder":
            process.wait()
            with self.lock:
                if self.process is process:
                    try:
                        complete = process.returncode == 0 and (folder / "positions.npz").is_file()
                        self.save(source, self.finished_record(status, folder, "finished")
                                  if complete else dict(status, status="failed"))
                        if complete:
                            self.register_release(status)
                    finally:
                        self.running, self.process = None, None
            return
        ready = folder / "preview-ready"
        until = time.monotonic() + 55
        while process.poll() is None and not ready.is_file() and time.monotonic() < until:
            time.sleep(0.05)
        with self.lock:
            if self.process is not process:
                return
            if ready.is_file() and process.poll() is None:
                self.save(source, self.finished_record(status, folder / "preview", "ready"))
                self.register_release(status)
            elif process.poll() is None:
                self.stop(status)
                self.save(source, dict(status, status="failed"))
                return
        process.wait()
        with self.lock:
            if self.process is not process:
                return
            latest = self.read(source)
            try:
                if process.returncode == 0 and latest.get("promoted"):
                    self.save(source, self.finished_record(latest, folder, "finished"))
                elif process.returncode == 0 and (folder / "roles.json.gz").is_file():
                    self.save(source, self.finished_record(latest, folder, "ready"))
                elif latest["status"] != "ready":
                    self.save(source, dict(latest, status="failed"))
            finally:
                self.running, self.process = None, None

    def register_release(self, status):
        try:
            self.save_controller(status)
        except (OSError, ValueError) as error:
            print(f"Could not save the controller release: {error}", file=sys.stderr)

    def finished_record(self, status, folder, phase):
        with gzip.open(folder / "roles.json.gz", "rt") as roles:
            trace = json.load(roles)
        return dict(
            status,
            status=phase,
            trial_end=round(status["fork_time"] + trace["frames"][-1]["clock"], 6),
            verified_draft=bool(status.get("draft_state") and status.get("build")
                                and source_build(self.workspace_stack(status), RUNTIME_PATHS) == status["build"]),
        )

    def promote(self, source, stop_parent, *, merge=True):
        with self.lock:
            record = self.read(source)
            if record and record.get("draft_state"):
                raise ValueError("A coaching draft stays on its own timeline. Save it as a controller version.")
            if not record or record.get("archived") or not record["resumable"]:
                raise ValueError(
                    "Run the trial and wait for Webots to pause at the end of the preview."
                )
            build = record["build"]
            if (
                not build
                or build["working_copy_sha256"]
                or (not record.get("selected_controller") and
                    build["commit"] == json.loads(Path(record["record"]).read_text())["base_commit"])
            ):
                raise ValueError(
                    "Commit the controller change and run a trial of that commit before continuing."
                )
            if merge:
                if record.get("selected_controller"):
                    raise ValueError("Use this saved controller for the match from its trial.")
                self.merge_trial(build["commit"])
            self.save(source, dict(record, status="switching"))
            try:
                stop_parent()
                promoted = dict(record, status="continuing", promoted=True, merged=merge)
                self.save(source, promoted)
                (self.trial_folder(record) / "continue-branch").touch()
            except (OSError, ValueError):
                self.save(source, record)
                raise
            return promoted

    def merge_trial(self, commit):
        master = git(self.stack, "symbolic-ref", "--short", "HEAD")
        if master not in ("main", "master"):
            raise ValueError("Open Hoca from the main checkout to verify the merge.")
        try:
            git(self.stack, "merge-base", "--is-ancestor", commit, "HEAD")
        except ValueError:
            if git(self.stack, "status", "--porcelain"):
                raise ValueError("Finish the local edits on main before merging this trial.") from None
            try:
                git(self.stack, "merge", "--ff-only", commit)
            except ValueError:
                raise ValueError("Main has diverged. Merge the tested commit, then return to Hoca.") from None

    def stop(self, record):
        process = self.process
        if process is None:
            return
        if process.poll() is None:
            folder = self.trial_folder(record)
            try:
                (folder / "stop-branch").touch()
                process.wait(timeout=3)
            except (OSError, subprocess.TimeoutExpired):
                try:
                    os.killpg(process.pid, signal.SIGTERM)
                    process.wait(timeout=5)
                except ProcessLookupError:
                    process.wait()
                except subprocess.TimeoutExpired:
                    raise ValueError("Webots is still shutting down. Try again shortly.") from None
        self.running, self.process = None, None

    def close(self):
        with self.lock:
            if self.running:
                self.stop(self.read(self.running))

    def trial_folder(self, record):
        return self.directory(record["source"]) / record["run"] / "match"


def webots_path(spec):
    if spec.get("webots"):
        return spec["webots"]
    runtime = Path(os.environ.get("ROBOTURK_RUNTIME", STACK.parents[2] / "runtime"))
    bundled = runtime / "Webots-nightly.app/Contents/MacOS/webots"
    return shutil.which("webots") or (str(bundled) if bundled.is_file() else None)
