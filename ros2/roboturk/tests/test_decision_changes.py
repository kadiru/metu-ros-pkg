import importlib
import json
from pathlib import Path
from unittest.mock import Mock

import pytest


@pytest.fixture
def change_tool(monkeypatch):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1] / "scripts"))
    return importlib.import_module("decision_changes")


def request_value():
    return {
        "format": "roboturk.decision_change_request.v1",
        "title": "Crowded Yellow outlet",
        "team": "yellow",
        "intent": "Prefer an outlet a teammate can receive cleanly.",
        "acceptance": "Compare receptions on matched starts.",
        "evidence": {
            "format": "roboturk.telemetry_clip.v1",
            "source": {"controller_versions": {"teams": {"yellow": {"id": "team-wide@1.0.0"}}}},
            "range": {"start_tick": 89, "end_tick": 91},
            "review": {"tick": 90},
            "samples": [{"tick": 89}, {"tick": 90}, {"tick": 91}],
        },
    }


@pytest.mark.parametrize("sparse", [False, True])
def test_branch_copies_source_and_keeps_request_and_baseline_separate(change_tool, tmp_path, sparse):
    repo = tmp_path / "baseline"
    stack = repo / "ros2/roboturk"
    stack.mkdir(parents=True)
    git = change_tool.git
    git(repo, "init", "--initial-branch=master")
    code = stack / "controller.py"
    code.write_text("DECISION = 'baseline'\n")
    (repo / "historical.txt").write_text("Other project files\n")
    git(repo, "add", ".")
    git(repo, "-c", "user.name=Kadir Uyanik", "-c", "user.email=717445+kadiru@users.noreply.github.com", "commit", "-m", "Fixture baseline")
    commit = git(repo, "rev-parse", "HEAD")
    if sparse:
        git(repo, "sparse-checkout", "set", "--no-cone", "--stdin", data="/ros2/roboturk/\n")
    code.write_text("DECISION = 'uncommitted baseline edit'\n")

    request = request_value()
    created = change_tool.create_candidate(request, stack=stack)
    candidate = Path(created["worktree"])
    assert created["created"]
    assert (candidate / "ros2/roboturk/controller.py").read_text() == "DECISION = 'baseline'\n"
    assert (candidate / "historical.txt").exists() is not sparse
    assert git(repo, "branch", "--show-current") == "master"
    assert code.read_text() == "DECISION = 'uncommitted baseline edit'\n"
    record = Path(created["record"])
    assert json.loads(record.with_name("request.json").read_text()) == request
    manifest = json.loads(record.read_text())
    assert manifest["base_commit"] == commit
    assert manifest["recorded_release"] == "team-wide@1.0.0"
    assert manifest["candidate_version"] is None
    assert not change_tool.create_candidate(request, stack=stack)["created"]


def test_rejects_missing_decision_frame(change_tool):
    value = request_value()
    value["evidence"]["review"]["tick"] = 93
    with pytest.raises(ValueError, match="contain the decision frame"):
        change_tool.validate_request(value)


@pytest.mark.parametrize(
    ("layers", "breaks", "version"),
    [
        (["behavior"], False, "1.2.4"),
        (["behavior", "interaction"], False, "1.3.0"),
        (["interaction", "strategy"], False, "2.0.0"),
        (["behavior"], True, "2.0.0"),
    ],
)
def test_version_uses_highest_changed_layer(change_tool, layers, breaks, version):
    assert change_tool.next_version("1.2.3", layers, breaks_contract=breaks) == version


def test_match_timeline_replaces_parent_future_and_reindexes_trial_events(change_tool):
    timeline = importlib.import_module("decision_timeline")
    parent = dict(
        keys=[["blue", 0]], dt=0.04, intro={"frame": 0, "robot": 0},
        frames=[{"t": 0.0}, {"t": 0.04, "stage": "First half"}, {"t": 0.08}], positions=[[0], [1], [2]],
        events=[[0, "Shared", "period", None], [1, "Original pass", "pass", "blue"]],
    )
    trial = dict(
        keys=parent["keys"], dt=parent["dt"], frames=[{"t": 0.0}, {"t": 0.04}],
        positions=[[1], [3]], events=[
            [0, "First half", "period", None],
            [0, "Branch shot", "shot", "blue", {"tick": 0}],
            [1, "", "kick_trace", "blue", {"tick": 1, "kick_tick": 0}],
        ],
    )
    pending = timeline.branch_replay(parent, {"fork_tick": 1})
    assert [item[1] for item in pending["events"]] == ["Shared"]
    assert pending["frames"][-1]["stage"] == "Branch point"
    branch = timeline.branch_replay(parent, {"fork_tick": 1}, trial)
    assert branch["positions"] == [[0], [1], [3]]
    assert [frame["t"] for frame in branch["frames"]] == [0, 0.04, 0.08]
    assert [item[1] for item in branch["events"]] == ["Shared", "Branch shot", ""]
    assert branch["events"][-1][4] == {"tick": 2, "kick_tick": 1}
    assert parent["events"][-1][1] == "Original pass"
    assert parent["positions"] == [[0], [1], [2]]


def test_hoca_remembers_one_candidate_per_recording(change_tool, tmp_path, monkeypatch):
    timeline = importlib.import_module("decision_timeline")
    request = request_value()
    request["evidence"]["source"]["seed"] = 123
    saved = tmp_path / "request.json"
    saved.write_text(json.dumps(request))
    monkeypatch.setattr(timeline, "create_candidate", lambda value, **kwargs: {
        "branch": "candidate/example", "record": str(tmp_path / "candidate.json"), "created": True,
    })
    source = "/matches/123456789abc/"
    log = {"seed": 123, "frames": [{}] * 100, "dt": 0.04}
    record, created = timeline.DecisionTimelines(tmp_path, None).create(source, request, log)
    assert created
    assert record["fork_time"] == 3.6
    reopened = timeline.DecisionTimelines(tmp_path, None)
    assert reopened.read(source) == record
    assert reopened.create(source, request, log) == (record, False)
    with pytest.raises(ValueError, match="already has a candidate"):
        reopened.create(source, dict(request, title="Another request"), log)
    alternative, _ = reopened.create(source, dict(request, title="Another request", team="blue"), log, separate=True)
    assert alternative["source"].startswith(source + "?trial=")
    assert reopened.read(source) == record
    alternatives = reopened.alternatives(source)
    assert [item["title"] for item in alternatives] == [record["title"], "Another request"]
    assert [(item["team"], item["fork_tick"], item["coached"]) for item in alternatives] == [
        ("yellow", 90, True), ("blue", 90, True),
    ]
    reopened.save(source, dict(record, archived=True))
    assert reopened.read(source)["archived"]
    assert [item["title"] for item in reopened.alternatives(source)] == ["Another request"]


def test_new_controller_branches_from_the_recorded_build(change_tool, tmp_path, monkeypatch):
    timeline = importlib.import_module("decision_timeline")
    service = timeline.DecisionTimelines(tmp_path, None)
    parent_release = dict(name="Parent", created_at="yesterday", implementation="balanced")
    monkeypatch.setattr(service, "controllers", lambda: {"original": parent_release})
    candidate = Mock(return_value={"branch": "candidate/recovery", "record": "candidate.json", "created": True})
    monkeypatch.setattr(timeline, "create_candidate", candidate)
    request = dict(request_value(), controller_name="Recovery")
    request["evidence"]["source"]["seed"] = 123
    log = {"seed": 123, "dt": .04, "frames": [{}] * 100}
    original = dict(build={"commit": "a" * 40}, teams={"yellow": {"id": "original"}})
    record, _ = service.create("/matches/123456789abc/", request, log, recorded=original)
    assert candidate.call_args.kwargs["base"] == "a" * 40
    assert record["controller"]["parent_id"] == "original"
    assert record["controller"]["name"] == "Recovery"
    assert record["controller"]["created_at"] != parent_release["created_at"]


def test_coached_draft_saves_only_the_replayed_change_once(change_tool, tmp_path, monkeypatch):
    timeline = importlib.import_module("decision_timeline")
    repo = tmp_path / "repo"
    stack = repo / "ros2/roboturk"
    code = stack / "src/passing.py"
    code.parent.mkdir(parents=True)
    code.write_text("OUTLET = 'front'\n")
    git = change_tool.git
    git(repo, "init", "-b", "master")
    git(repo, "config", "user.name", "Kadir Uyanik")
    git(repo, "config", "user.email", "717445+kadiru@users.noreply.github.com")
    git(repo, "add", ".")
    git(repo, "commit", "-m", "Original controller")
    base = git(repo, "rev-parse", "HEAD")
    service = timeline.DecisionTimelines(tmp_path, None, stack=stack)
    parent = dict(id="original", name="Hoca Team", version="1.0.0", created_at="yesterday", implementation="balanced")
    monkeypatch.setattr(service, "installed_controllers", {"original": parent})
    request = dict(request_value(), observation="The forward pass was intercepted.")
    request["evidence"]["source"]["seed"] = 123
    match = {"seed": 123, "dt": .04, "frames": [{}] * 100}
    recorded = dict(build={"commit": base}, teams={"yellow": parent})
    main = "/matches/123456789abc/"
    record, _ = service.create(main, request, match, recorded=recorded, draft=True)
    assert record["controller"]["parent_id"] == "original"
    key = record["source"]
    draft = service.workspace_stack(record)
    path = Path(record["record"])
    follow_up = dict(request, title="Cushion the reception", target_draft=key.partition("?trial=")[2],
                     draft_id="6b04af45-c76a-4497-9eb4-be1779c691ca")
    follow_up["evidence"] = dict(request["evidence"], review={"tick": 91, "time_s": 3.64})
    assert service.create(main, follow_up, match, draft=True) == (record, True)
    assert service.create(main, follow_up, match, draft=True) == (record, False)
    with pytest.raises(ValueError, match="for this match and team"):
        service.create(main, dict(follow_up, team="blue"), match, draft=True)
    notes = service.draft_details(record)["coaching_notes"]
    assert [note["tick"] for note in notes] == [91, 90]
    assert service.alternatives(main)[0]["coaching_frames"] == [91]
    manifest = json.loads(path.read_text())
    manifest["change_plan"]["layers"] = ["interaction"]
    manifest["change_plan"]["changes"] = ["Offer a rear outlet.", "Cushion before turning."]
    manifest["coaching_results"] = {"original": ["Offer a rear outlet."],
                                    notes[0]["id"]: ["Cushion before turning."]}
    path.write_text(json.dumps(manifest))
    outlet = draft / "src/passing.py"
    outlet.write_text("OUTLET = 'rear'\n")
    extra = draft / "src/receive.py"
    extra.write_text("CUSHION = True\n")
    unrelated = draft / "notes.txt"
    unrelated.write_text("Separate draft notes.\n")
    git(draft, "add", "notes.txt")
    tested = timeline.source_build(draft, timeline.RUNTIME_PATHS)
    record.update(status="finished", run_mode="remainder", build=tested, verified_draft=True,
                  controller_versions={"teams": {"yellow": parent}})
    service.save(key, record)
    assert list(service.controllers()) == ["original"]
    assert service.draft_details(record)["version"] == "1.1.0"
    outlet.write_text("OUTLET = 'changed since replay'\n")
    with pytest.raises(ValueError, match="source changed after the replay"):
        service.finish_draft(key, "save-version", "Rear outlet")
    outlet.write_text("OUTLET = 'rear'\n")
    saved = service.finish_draft(key, "save-version", "Rear outlet")
    release = saved["saved_release"]
    assert release["parent_id"] == "original"
    assert release["name"] == "Hoca Team"
    assert release["version"] == "1.1.0"
    assert release["report"]["title"] == "Rear outlet"
    assert release["report"]["parent_url"] == f"{main}?controller=original"
    original_note, new_note = reversed(release["report"]["coaching_notes"])
    assert original_note["changes"] == ["Offer a rear outlet."]
    assert new_note["changes"] == ["Cushion before turning."]
    assert new_note["source_url"] == f"{main}?frame=91&team=yellow"
    assert release["tested_build"] == tested
    assert service.finish_draft(key, "save-version", "Rear outlet")["saved_release"] == release
    assert release["id"] in service.controllers()
    markdown = next((service.root / "controllers").glob("*.md")).read_text()
    assert markdown.index("Change summary") < markdown.index("Cushion the reception") < markdown.index(request["title"])
    with pytest.raises(ValueError, match="for this match and team"):
        service.create(main, follow_up, match, draft=True)
    assert git(repo, "rev-parse", "HEAD") == base
    assert code.read_text() == "OUTLET = 'front'\n"
    assert git(draft, "diff", "--cached", "--name-only", "--relative") == "notes.txt"
    assert set(release["report"]["files"]) == {"src/passing.py", "src/receive.py"}

    discarded, _ = service.create(main, dict(request, title="Discarded", controller_base=release["id"]),
                                  match, recorded=recorded, draft=True)
    assert discarded["controller"]["parent_id"] == release["id"]
    assert service.draft_details(discarded)["version"] == "1.1.1"
    assert json.loads(Path(discarded["record"]).read_text())["base_commit"] == release["commit"]
    assert service.finish_draft(discarded["source"], "discard-draft")["draft_state"] == "discarded"
    assert [item["title"] for item in service.alternatives(main)] == [saved["title"]]
    assert Path(discarded["record"]).is_file()


def test_controller_picker_orders_numeric_versions_before_dates(change_tool):
    controllers = importlib.import_module("controller_versions")
    releases = [
        dict(id="1.9", version="1.9.0", updated_at="2026-11-29T01:00:00-08:00"),
        dict(id="1.10-older", version="1.10.0", updated_at="2026-11-28T18:00:00-08:00"),
        dict(id="2.0", version="2.0.0", updated_at=None),
        dict(id="1.10-newer", version="1.10.0", updated_at="2026-11-29T03:00:00+00:00"),
    ]
    assert [item["id"] for item in controllers.newest_releases(releases)] == [
        "2.0", "1.10-newer", "1.10-older", "1.9",
    ]


def test_draft_can_rewire_one_connection_and_save_only_the_tested_definition(change_tool, tmp_path, monkeypatch):
    timeline = importlib.import_module("decision_timeline")
    from roboturk.five_strategy import WIRED_DEFINITION, decode_strategies, pass_connections

    repo = tmp_path / "repo"
    stack = repo / "ros2/roboturk"
    runner = stack / "scripts/run_five_roles.py"
    runner.parent.mkdir(parents=True)
    runner.write_text("# Test fixture for writing a Webots launch spec.\n")
    git = change_tool.git
    git(repo, "init", "-b", "master")
    git(repo, "config", "user.name", "Kadir Uyanik")
    git(repo, "config", "user.email", "717445+kadiru@users.noreply.github.com")
    git(repo, "add", ".")
    git(repo, "commit", "-m", "Base wiring")
    base = git(repo, "rev-parse", "HEAD")
    service = timeline.DecisionTimelines(tmp_path, None, stack=stack)
    evaluator = dict(caller="pass-handoff", slot="pass_evaluator", module="ranked-v1", revision=1)
    release = dict(caller="pass-handoff", slot="pass_release", module="flat-or-chip-v1", revision=1)
    definition = dict(format=WIRED_DEFINITION, connections=[evaluator, release])
    parent = dict(id="original", name="Hoca Team", version="1.2.1", created_at="yesterday",
                  implementation="pass-handoff", definition=definition)
    monkeypatch.setattr(service, "installed_controllers", {"original": parent})
    request = request_value()
    request["evidence"]["source"]["seed"] = 123
    match = {"seed": 123, "dt": .04, "frames": [{}] * 100}
    recorded = dict(build={"commit": base}, teams={"yellow": parent, "blue": dict(implementation="balanced")})
    record, _ = service.create("/matches/123456789abc/", request, match, recorded=recorded, draft=True)
    path = Path(record["record"])
    manifest = json.loads(path.read_text())
    rewired = dict(evaluator, module="motion-aware-v1")
    manifest["controller_definition"] = dict(definition, connections=[rewired, release])
    path.write_text(json.dumps(manifest))
    with pytest.raises(ValueError, match="Increase the pass_evaluator connection revision"):
        service.draft_details(record)
    for bad in (dict(definition, connections=[evaluator, evaluator]), dict(definition, connections=[evaluator]),
                dict(definition, connections=[evaluator, dict(release, module="ranked-v1")]),
                dict(definition, connections=[evaluator, dict(release, revision=True)])):
        with pytest.raises(ValueError):
            pass_connections(bad)
    rewired["revision"] = 2
    path.write_text(json.dumps(manifest))
    monkeypatch.setattr(timeline, "fork_input", lambda *args: {"options": {}})
    monkeypatch.setattr(timeline, "subprocess", Mock())
    monkeypatch.setattr(timeline, "Thread", Mock())
    key = record["source"]
    running = service.run(key, match, [], {}, 10, recorded["teams"])
    spec = json.loads((service.trial_folder(running).parent / "fork.json").read_text())
    choices = decode_strategies(spec["options"]["team_strategies"])
    assert (choices["yellow"].pass_evaluator, choices["yellow"].pass_release) == ("motion-aware-v1", "flat-or-chip-v1")
    assert choices["blue"].pass_evaluator is None
    assert service.draft_details(running)["files"] == []
    completed = dict(running, status="finished", verified_draft=True)
    service.save(key, completed)
    rewired["revision"] = 3
    path.write_text(json.dumps(manifest))
    with pytest.raises(ValueError, match="wiring changed after the replay"):
        service.finish_draft(key, "save-version", "Motion-aware wiring")
    rewired["revision"] = 2
    path.write_text(json.dumps(manifest))
    saved = service.finish_draft(key, "save-version", "Motion-aware wiring")["saved_release"]
    assert saved["definition"] == manifest["controller_definition"]
    assert saved["parent_id"] == "original"
    assert git(repo, "rev-parse", "HEAD") == base


def test_remainder_uses_playing_time_and_counts_only_postfork_outcomes(change_tool):
    remainder = importlib.import_module("match_remainder")
    first, second = remainder.PLAYING
    log = dict(dt=.04, keys=[["blue", 0], ["blue", 1], ["yellow", 0]], events=[
        dict(tick=0, event="shot", actor=0),
        dict(tick=1, event="pass", actor=0, receiver=1),
        dict(tick=3, event="pass", actor=1, receiver=0),
    ], frames=[
        dict(stage=first, stage_seconds=13, score=[0, 0], control=0, restart=1),
        dict(stage=first, stage_seconds=12, score=[1, 0], control=0, restart=1),
        dict(stage=first, stage_seconds=11.96, score=[1, 0], control=1, restart=1),
        dict(stage=second, stage_seconds=5, score=[1, 0], control=1, restart=2),
        dict(stage=second, stage_seconds=4.96, score=[1, 1], control=2, restart=2),
    ])
    assert remainder.remainder_periods(log, 1, {"periods": 2, "half_seconds": 5}) == [(first, 300), (second, 125)]
    assert remainder.remainder_periods(log, 3, {"periods": 2, "half_seconds": 5}) == [(second, 125)]
    stats = remainder.match_totals(log, 1)
    assert stats["score"] == [1, 1]
    assert stats["teams"]["blue"] == {"shots": 0, "passes": 2, "completed": 1, "goals": 0}
    assert stats["teams"]["yellow"]["goals"] == 1


def test_merge_handoff_resumes_only_after_stopping_parent(change_tool, tmp_path):
    timeline = importlib.import_module("decision_timeline")
    repo = tmp_path / "repo"
    repo.mkdir()
    git = change_tool.git
    git(repo, "init", "-b", "master")
    git(repo, "config", "user.name", "Kadir Uyanik")
    git(repo, "config", "user.email", "717445+kadiru@users.noreply.github.com")
    controller = repo / "controller.py"
    controller.write_text("decision = 'parent'\n")
    git(repo, "add", ".")
    git(repo, "commit", "-m", "Parent")
    git(repo, "switch", "-c", "candidate")
    controller.write_text("decision = 'candidate'\n")
    git(repo, "commit", "-am", "Candidate")
    candidate = git(repo, "rev-parse", "HEAD")
    git(repo, "switch", "master")
    manifest = tmp_path / "candidate.json"
    manifest.write_text(json.dumps({"base_commit": git(repo, "rev-parse", "HEAD")}))
    source = "/matches/123456789abc/"
    service = timeline.DecisionTimelines(tmp_path, None, stack=repo)
    service.process = Mock()
    service.process.poll.return_value = None
    service.running = source
    record = dict(
        source=source, record=str(manifest), status="ready", run="trial",
        build=dict(commit=candidate, working_copy_sha256=None),
    )
    folder = service.trial_folder(record)
    folder.mkdir(parents=True)
    service.save(source, record)
    signal_file = folder / "continue-branch"

    def stop_parent():
        assert git(repo, "rev-parse", "HEAD") == candidate
        assert service.read(source)["status"] == "switching"
        assert not signal_file.exists()

    assert service.promote(source, stop_parent)["status"] == "continuing"
    assert signal_file.exists()
    assert service.read(source)["promoted"]
    assert service.process.poll() is None


def test_continue_with_saved_controller_leaves_main_at_its_current_commit(change_tool, tmp_path):
    timeline = importlib.import_module("decision_timeline")
    service = timeline.DecisionTimelines(tmp_path, None)
    service.merge_trial = Mock(side_effect=AssertionError("Continuation must not merge"))
    key = "/matches/123456789abc/?trial=abc123abc123"
    service.running = key
    service.process = Mock()
    service.process.poll.return_value = None
    record = dict(source=key, status="ready", run="trial", selected_controller={"id": "relay-v1"},
                  build=dict(commit="a" * 40, working_copy_sha256=None))
    folder = service.trial_folder(record)
    folder.mkdir(parents=True)
    service.save(key, record)
    stop_parent = Mock()
    assert service.promote(key, stop_parent, merge=False)["status"] == "continuing"
    stop_parent.assert_called_once()
    service.merge_trial.assert_not_called()
    assert (folder / "continue-branch").exists()


def test_team_switch_keeps_the_other_teams_release(change_tool):
    timeline = importlib.import_module("decision_timeline")
    picked = {"id": "relay-v1", "name": "Relay Outlet", "implementation": "relay-outlet"}
    original = {"blue": {"id": "blue-v1"}, "yellow": {"id": "yellow-v2"}}
    record = {"team": "blue", "selected_controller": picked}
    result = timeline.candidate_controllers(record, {}, {"commit": "a"}, {}, original)
    assert result["teams"] == {"blue": picked, "yellow": original["yellow"]}
    assert original["blue"]["id"] == "blue-v1"
