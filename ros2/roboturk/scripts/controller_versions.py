"""Identify selectable controller releases and the source build used by a match."""

from datetime import datetime
import hashlib
import json
from pathlib import Path
import re
import subprocess

from roboturk.five_strategy import DECISION_CONTROLLERS, validate_connection_revisions


ROOT = Path(__file__).resolve().parents[1]
CATALOG = ROOT / "docs/controller-versions.json"
MATCH_VERSIONS_FILE = "controller-versions.json"


def load_catalog():
    catalog = json.loads(CATALOG.read_text())
    releases = catalog["releases"]
    for release_id in catalog["installed"]:
        release = releases[release_id]
        if release["implementation"] not in DECISION_CONTROLLERS:
            raise ValueError(f"Controller release {release_id} has no installed implementation.")
        if "definition" in release:
            if release["implementation"] != "pass-handoff":
                raise ValueError(f"Controller release {release_id} requires the pass handoff.")
            parent = releases.get(release.get("parent"), {})
            validate_connection_revisions(release["definition"], parent.get("definition"))
    return catalog


def release_version(version):
    return tuple(map(int, version.split("."))) if re.fullmatch(r"\d+\.\d+\.\d+", version or "") else ()


def newest_releases(releases):
    def order(release):
        date = release.get("updated_at")
        return release_version(release.get("version")), datetime.fromisoformat(date).timestamp() if date else 0

    return sorted(releases, key=order, reverse=True)


def match_releases(catalog, requested, strategies):
    """Resolve picker IDs or preserve the controller IDs used by older clients."""
    releases = catalog["releases"]
    available = catalog["installed"]
    if requested is None:
        by_implementation = {releases[key]["implementation"]: key for key in available if "definition" not in releases[key]}
        requested = {
            team: by_implementation.get((strategies or {}).get(team, {}).get("controller", "balanced"))
            for team in ("blue", "yellow")
        }
    if not isinstance(requested, dict) or set(requested) != {"blue", "yellow"}:
        raise ValueError("Choose a controller version for both teams.")
    if any(type(key) is not str or key not in available for key in requested.values()):
        raise ValueError("Choose an installed controller version for each team.")
    return {team: {"id": key, **releases[key]} for team, key in requested.items()}


def controller_strategy(entry, release):
    strategy = dict(entry, controller=release["implementation"])
    strategy.pop("controller_definition", None)
    if "definition" in release:
        strategy.pop("pass_evaluator", None)
        strategy["controller_definition"] = release["definition"]
    return strategy


def source_build(root=ROOT, paths=(".",)):
    """Use Git ancestry for the build number and distinguish local working copies."""
    def git(*args):
        return subprocess.check_output(["git", *args], cwd=root, stderr=subprocess.DEVNULL)

    try:
        commit = git("rev-parse", "HEAD").strip().decode("ascii")
        number = int(git("rev-list", "--first-parent", "--count", "HEAD"))
        tracked = git("diff", "--binary", "HEAD", "--", *paths)
        untracked = git("ls-files", "--others", "--exclude-standard", "-z", "--", *paths)
        delta = None
        if tracked or untracked:
            digest = hashlib.sha256(tracked)
            for path in sorted(untracked.split(b"\0")[:-1]):
                file = root / path.decode(errors="surrogateescape")
                digest.update(path + b"\0")
                contents = str(file.readlink()).encode() if file.is_symlink() else file.read_bytes()
                digest.update(hashlib.sha256(contents).digest())
            delta = digest.hexdigest()
    except (OSError, subprocess.CalledProcessError):
        return None
    return {"number": number, "commit": commit, "working_copy_sha256": delta}


def match_artifacts(spec):
    """Fingerprint the shared world and the policy inputs selected by the match spec."""
    paths = {
        "world": "src/roboturk_ros/webots/worlds/ssl_five_roles.wbt",
        "pass_ranker": "policies/recipient_3v3_v1/selectors.json",
        **{key: spec.get(key) for key in ("open_play_policy", "receive_profile", "tackle_policy")},
    }
    return {
        key: {"path": name, "sha256": hashlib.sha256((ROOT / name).read_bytes()).hexdigest()}
        for key, name in paths.items()
        if name and (ROOT / name).is_file()
    }
