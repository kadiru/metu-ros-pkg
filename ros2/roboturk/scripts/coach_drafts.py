"""Build and publish immutable controller versions from a tested coaching draft."""

import json
from pathlib import Path

from controller_versions import release_version, source_build
from decision_changes import git, next_version
from roboturk.five_strategy import WIRED_DEFINITION, validate_connection_revisions


RUNTIME_PATHS = ("scripts", "src", "policies")
RELAY_COMMIT = "2acb222706d00ee6ff8a9e203deef3c507ee67eb"
RELAY_SOURCE = "/matches/9cda44b067a3/"
RELAY_TICK = 92
RELAY_PARENT = "team-wide@1.0.0"
PERSONAL_IDENT = "Kadir Uyanik <717445+kadiru@users.noreply.github.com>"


def apply_relay_example(repo, record_path):
    """Copy the published experiment's controller patch into this draft workspace."""
    path = Path(record_path)
    record = json.loads(path.read_text())
    original = (
        "ros2/roboturk/docs/controller-changes/secure-and-recycle-through-b3-dd539ae0293c/"
        "candidate.json"
    )
    example = json.loads(git(repo, "show", f"{RELAY_COMMIT}:{original}"))
    patch = git(repo, "diff", "--binary", f"{RELAY_COMMIT}^", RELAY_COMMIT, "--", "ros2/roboturk/src", strip=False)
    if not patch:
        raise ValueError("The saved Relay Outlet example is unavailable in this checkout.")
    git(repo, "apply", "--check", "-", data=patch)
    git(repo, "apply", "-", data=patch)
    record.update(change_plan=example["change_plan"], implementation=example["implementation"],
                  suggested_title="Shielded relay outlet", example_commit=RELAY_COMMIT)
    path.write_text(json.dumps(record, indent=2) + "\n")


def release_family(release_id, parent):
    return parent.get("family_id") or release_id or parent.get("id")


def coaching_requests(record_path):
    return sorted(record_path.with_name("coaching-requests").glob("*.json"))


def coaching_history(path, record, manifest):
    requests = [("original", dict(request=json.loads(path.with_name("request.json").read_text()),
                                  created_at=record.get("draft_created_at")))]
    requests.extend((note.stem, json.loads(note.read_text())) for note in coaching_requests(path))
    implemented = manifest.get("coaching_results", {})
    source = record["source"].partition("?")[0]
    history = []
    original_changes = manifest["change_plan"]["changes"] if len(requests) == 1 else []
    for key, entry in reversed(requests):
        request = entry["request"]
        review = request["evidence"]["review"]
        history.append(dict(
            id=key, title=request["title"], intent=request["intent"],
            observation=request.get("observation"), acceptance=request.get("acceptance"),
            created_at=entry["created_at"], tick=review["tick"], time_s=review.get("time_s"),
            source_url=f"{source}?frame={review['tick']}&team={record['team']}",
            changes=implemented.get(key, original_changes),
        ))
    return history


def draft_definition(manifest, identity):
    parent = identity.get("definition")
    if "controller_definition" not in manifest:
        return parent
    definition = manifest["controller_definition"]
    implementation = manifest.get("implementation") or identity.get("implementation")
    if (implementation != "pass-handoff" or not isinstance(definition, dict)
            or definition.get("format") != WIRED_DEFINITION):
        raise ValueError("Declare explicit pass connections for the pass handoff.")
    validate_connection_revisions(definition, parent)
    return definition


def describe_draft(stack, manifest, record, controllers):
    identity = record["controller"]
    parent_id = identity.get("parent_id")
    parent = controllers.get(parent_id, {})
    family = release_family(parent_id, parent) or identity["id"]
    versions = [release["version"] for release_id, release in controllers.items()
                if release_family(release_id, release) == family and release_version(release.get("version"))]
    latest = max(versions, default=None, key=release_version)
    files = changed_runtime(stack, manifest["base_commit"])
    plan = manifest["change_plan"]
    implementation = manifest.get("implementation") or identity["implementation"]
    definition = draft_definition(manifest, identity)
    title = manifest.get("suggested_title") or manifest.get("suggested_name") or record["title"]
    version = next_version(latest, plan["layers"] or ("behavior",),
                           breaks_contract=bool(plan.get("breaks_contract"))) if latest else "1.0.0"
    return dict(name=parent.get("name", identity["name"]), title=title,
                version=version, family_id=family, implementation=implementation,
                definition=definition, definition_changed=definition != identity.get("definition"),
                files=files, changes=plan["changes"], depends_on=plan["dependencies"])


def changed_runtime(stack, base):
    tracked = git(stack, "diff", "--name-only", "--no-renames", "-z", "--relative", base, "--", *RUNTIME_PATHS)
    untracked = git(stack, "ls-files", "--others", "--exclude-standard", "-z", "--", *RUNTIME_PATHS)
    return sorted(set(filter(None, (tracked + untracked).split("\0"))))


def commit_release(stack, record_path, release, tested):
    """Commit only the tested runtime and its release receipt on the draft branch."""
    if git(stack, "branch", "--show-current") != release["draft_branch"]:
        raise ValueError("Open the draft's own Git branch before saving the version.")
    repo = Path(git(stack, "rev-parse", "--show-toplevel"))
    receipt = record_path.with_name("release.json")
    head = git(stack, "rev-parse", "HEAD")
    try:
        previous = json.loads(git(repo, "show", f"{head}:{receipt.relative_to(repo).as_posix()}"))
    except ValueError:
        previous = None
    if (previous and previous["source"] == release["source"] and previous["tested_build"] == tested
            and previous.get("definition") == release.get("definition")):
        if source_build(stack, RUNTIME_PATHS)["working_copy_sha256"]:
            raise ValueError("The saved draft checkout has local edits. Use its published commit.")
        return previous | {"commit": head}
    if source_build(stack, RUNTIME_PATHS) != tested:
        raise ValueError("The source changed after the replay. Replay the draft again before saving.")
    for identity in ("GIT_AUTHOR_IDENT", "GIT_COMMITTER_IDENT"):
        if not git(stack, "var", identity).startswith(PERSONAL_IDENT + " "):
            raise ValueError("Set the verified RoboTurk Git identity in this workspace before saving.")
    receipt.write_text(json.dumps(release, indent=2) + "\n")
    files = [*changed_runtime(stack, "HEAD"), str(record_path.relative_to(stack)), str(receipt.relative_to(stack))]
    git(stack, "add", "-A", "--", *files)
    git(stack, "commit", "--only", "-m", f"Save controller {release['name']} v{release['version']}", "--", *files)
    return release | {"commit": git(stack, "rev-parse", "HEAD")}
