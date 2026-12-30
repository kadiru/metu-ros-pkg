import importlib
from datetime import datetime
import gzip
import json
from pathlib import Path
from unittest.mock import Mock

import numpy as np
import pytest

from roboturk.match_limits import GAME_LIMITS


@pytest.fixture
def sessions(monkeypatch):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1] / "scripts"))
    module = importlib.import_module("match_sessions")
    monkeypatch.setattr(
        module, "source_build", lambda: dict(number=49, commit="a" * 40, working_copy_sha256=None)
    )
    return module


def test_match_launch_uses_selected_timing_and_preserves_preset_defaults(
    sessions, monkeypatch, tmp_path
):
    preset = tmp_path / "preset.json"
    preset.write_text(json.dumps(dict(mode="league_match", half_seconds=30, seconds=540)))
    manager = sessions.MatchSessions(tmp_path / "matches", preset, Mock())
    process = Mock()
    process.wait.return_value = process.poll.return_value = 0
    monkeypatch.setattr(sessions.subprocess, "Popen", Mock(return_value=process))

    game = manager.start(dict(mode="game", team="blue", half_seconds=60, periods=2))
    launch = json.loads((game.directory / "match.json").read_text())
    assert datetime.fromisoformat(launch["created_at"]).tzinfo is not None
    assert (launch["mode"], launch["team"]) == ("game", "blue")
    game_spec = json.loads((game.directory / "spec.json").read_text())
    assert (game_spec["half_seconds"], game_spec["periods"]) == (60, 2)
    assert game.limit_path is None
    assert game.controller_versions["teams"]["blue"]["id"] == "team-wide@1.0.0"

    limits = dict(GAME_LIMITS, max_kick=10)
    strategy = dict(strategy="balanced", pass_preference=0)
    practice = manager.start(
        dict(
            mode="practice",
            strategies=dict.fromkeys(("blue", "yellow"), strategy),
            controller_versions={"blue": "coordinated@1.0.0", "yellow": "local-priority@1.0.0"},
            limits=limits,
            half_seconds=300,
            periods=1,
        )
    )
    practice_spec = json.loads((practice.directory / "spec.json").read_text())
    assert (practice_spec["half_seconds"], practice_spec["periods"]) == (300, 1)
    assert practice_spec["seconds"] > 600
    assert json.loads(practice.limit_path.read_text()) == limits
    assert practice_spec["team_strategies"]["blue"]["controller"] == "coordinated"
    assert practice_spec["team_strategies"]["yellow"]["controller"] == "priority"
    assert practice_spec["controller_versions"] == practice.controller_versions
    assert practice.controller_versions["build"]["commit"] == "a" * 40
    assert practice.controller_versions["artifacts"]["world"]["sha256"]

    for version in ("team-wide@1.2.0", "team-wide@1.2.1"):
        composed = manager.start(dict(
            mode="practice",
            strategies=dict.fromkeys(("blue", "yellow"), strategy),
            controller_versions={"blue": version, "yellow": "team-wide@1.1.0"},
        ))
        spec = json.loads((composed.directory / "spec.json").read_text())
        definition = spec["controller_versions"]["teams"]["blue"]["definition"]
        assert spec["team_strategies"]["blue"]["controller_definition"] == definition
        choices = sessions.decode_strategies(spec["team_strategies"])
        assert choices["blue"].controller == choices["yellow"].controller == "pass-handoff"
        assert choices["blue"].pass_evaluator == "ranked-v1"
        assert choices["blue"].pass_release == "flat-or-chip-v1"
        assert choices["yellow"].pass_release is None

    default = manager.start(dict(mode="game", team="yellow"))
    assert (default.options["half_seconds"], default.options["periods"]) == (30, 2)


@pytest.mark.parametrize(
    "invalid",
    [
        dict(half_seconds=0),
        dict(half_seconds=60.5),
        dict(half_seconds=True),
        dict(half_seconds=301),
        dict(periods=3),
        dict(periods="2"),
        dict(limits=GAME_LIMITS),
        dict(controller_versions={"blue": "coordinated@1.0.0", "yellow": "team-wide@1.0.0"}),
    ],
)
def test_game_rejects_invalid_timing_and_motion_overrides(sessions, invalid):
    with pytest.raises(ValueError):
        sessions.session_options(dict(mode="game", team="blue") | invalid)


def _recorded_match(directory, *, stamp=None, complete=True):
    archive = directory / "run/match"
    archive.mkdir(parents=True)
    teams = {
        side: dict(id=f"team-wide@{v}", name="Hoca Team", version=v)
        for side, v in (("blue", "1.2.0"), ("yellow", "1.0.0"))
    }
    spec = dict(mode="league_match", half_seconds=30, controller_versions=dict(teams=teams))
    (directory / "spec.json").write_text(json.dumps(spec))
    if stamp is not None:
        (directory / "match.json").write_text(json.dumps(
            dict(created_at=stamp, mode="game", team="yellow")
        ))
    frames = [
        dict(clock=0, stage="FIRST_HALF", score=[0, 0]),
        dict(clock=0.04, stage="POST_GAME" if complete else "SECOND_HALF", score=[2, 0]),
    ]
    log = dict(dt=0.04, frames=frames, keys=[["blue", 2], ["yellow", 3]])
    with gzip.open(archive / "roles.json.gz", "wt") as stream:
        json.dump(log, stream)
    np.savez(archive / "positions.npz", states=np.zeros((2, 10)))
    return archive


def test_saved_matches_restore_progress_without_rewriting_original(sessions, tmp_path):
    store = importlib.import_module("match_library")
    first = tmp_path / "81548effb199"
    second = tmp_path / "9cda44b067a3"
    archive = _recorded_match(first, stamp="2026-12-09T03:50:16+00:00")
    _recorded_match(second, stamp="2026-12-11T01:50:16+00:00")
    # A replay export and a new review must leave play order and all source files intact.
    (archive.parent / "viewer.html").touch()
    before = {p: p.read_bytes() for p in first.rglob("*") if p.is_file()}
    store.save_review(first, {"frame": 1, "robot": "B2", "seconds": 900})
    store._summary.cache_clear()
    recent, older = store.library(tmp_path)
    assert recent["id"] == second.name and recent["review"] is None
    assert older["review"] == dict(frame=1, robot="B2", seconds=0.04)
    assert older["team"] == "yellow" and older["score"] == [2, 0]
    assert older["created_at"] == "2026-12-09T03:50:16+00:00"
    assert older["teams"]["blue"]["version"] == "1.2.0"
    assert older["teams"]["yellow"]["version"] == "1.0.0"
    assert not older["estimated"]
    for frame, robot in [(-1, "B2"), (2, "B2"), (True, "B2"), (1, "B9")]:
        with pytest.raises(ValueError):
            store.save_review(first, {"frame": frame, "robot": robot})
    assert store.library(tmp_path)[1] == older
    store.save_review(first, {"frame": 0, "robot": "Y3"})
    assert store.library(tmp_path)[1]["review"]["robot"] == "Y3"
    assert all(p.read_bytes() == contents for p, contents in before.items())


def test_library_separates_full_legacy_sessions_from_clips_and_damaged_runs(sessions, tmp_path):
    store = importlib.import_module("match_library")
    replay = tmp_path / "81548effb199"
    archive = _recorded_match(replay)
    (replay / "review.json").write_text("incomplete")
    _recorded_match(tmp_path / "111111111111", complete=False)
    _recorded_match(tmp_path / "222222222222")
    (tmp_path / "222222222222/spec.json").unlink()
    _recorded_match(tmp_path / "decision-timelines/333333333333")
    bad = _recorded_match(tmp_path / "444444444444")
    np.savez(bad / "positions.npz", states=np.zeros((1, 10)))
    corrupt = _recorded_match(tmp_path / "555555555555")
    (corrupt / "roles.json.gz").write_bytes(b"incomplete")
    assert store.library(tmp_path / "empty") == []
    row, = store.library(tmp_path)
    assert row["estimated"] and row["review"] is None and row["id"] == replay.name
    (archive / "positions.npz").unlink()
    assert store.library(tmp_path) == []
