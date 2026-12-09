"""Team playbooks for the 5v5 assignment and possession controller."""

from dataclasses import dataclass


@dataclass(frozen=True)
class Playbook:
    name: str
    attack: str
    description: str
    wing_width: float = 0.0
    wing_advance: float = 0.0
    shoot_range: float = 2.45
    pass_pressure: float = 1.32
    receiver_progress: float = 0.75


PLAYBOOKS = {
    "balanced": Playbook(
        "Balanced", "Build the attack", "Keep two passing options and one player behind the ball."
    ),
    "wide": Playbook(
        "Wide build-up",
        "Work the wings",
        "Spread teammates wider and look for a pass earlier.",
        wing_width=0.42,
        pass_pressure=1.64,
        receiver_progress=0.48,
    ),
    "direct": Playbook(
        "Direct attack",
        "Drive to goal",
        "Move support forward and take open shots from farther out.",
        wing_width=-0.16,
        wing_advance=0.40,
        shoot_range=3.0,
        pass_pressure=0.95,
        receiver_progress=1.02,
    ),
}
PASS_PREFERENCES = {-1: "Carry more", 0: "Preset default", 1: "Pass more"}
DECISION_CONTROLLERS = {
    "balanced": (
        "Team-wide assignment",
        "Assign roles together to reduce total travel and role changes.",
    ),
    "pass-handoff": (
        "Pass handoff",
        "Reserve the receiver and wait for a clear lane and receiving pose.",
    ),
    "pass-early-shield": ("Earlier shielding", "Protect the ball sooner while the receiver prepares."),
    "pass-early-abort": ("Earlier abort", "Leave pass setup when pressure is likely to arrive first."),
    "priority": ("Local Priority", "Fill each role in order with the best available robot."),
    "coordinated": (
        "Coordinated",
        "Position two passing options together and check where defenders could intercept.",
    ),
}


@dataclass(frozen=True)
class TeamStrategy:
    book: Playbook
    pass_preference: int = 0
    controller: str = "balanced"
    pass_evaluator: str | None = None
    pass_release: str | None = None

    def pass_is_available(self, keeper, pressure, progress):
        return (
            keeper
            or pressure < self.book.pass_pressure + 0.18 * self.pass_preference
            or progress > self.book.receiver_progress - 0.18 * self.pass_preference
        )


BALANCED = TeamStrategy(PLAYBOOKS["balanced"])
WIRED_DEFINITION = "roboturk.controller_definition.v2"
PASS_SLOTS = ("pass_evaluator", "pass_release")


def pass_connections(definition):
    from .pass_evaluation import PASS_EVALUATORS
    from .five_pass_release import PASS_RELEASES

    if not isinstance(definition, dict):
        raise ValueError("Unknown controller definition format.")
    if definition.get("format") == WIRED_DEFINITION and definition.keys() == {"format", "connections"}:
        edges = definition["connections"]
    elif definition.get("format") == "roboturk.controller_definition.v1" and definition.keys() == {"format", "modules"}:
        modules = definition["modules"]
        if not isinstance(modules, dict):
            raise ValueError("Pin a pass evaluator and release selector in the controller definition.")
        edges = [dict(caller="pass-handoff", slot=slot, module=module, revision=1)
                 for slot, module in modules.items()]
    else:
        raise ValueError("Unknown controller definition format.")
    registries = dict(zip(PASS_SLOTS, (PASS_EVALUATORS, PASS_RELEASES), strict=True))
    if not isinstance(edges, list):
        raise ValueError("List the pass handoff connections.")
    connections = {}
    for edge in edges:
        if not isinstance(edge, dict) or edge.keys() != {"caller", "slot", "module", "revision"}:
            raise ValueError("Each connection needs a caller, slot, module and revision.")
        slot, module, revision = edge["slot"], edge["module"], edge["revision"]
        if (edge["caller"] != "pass-handoff" or not isinstance(slot, str)
                or slot not in registries or slot in connections):
            raise ValueError("Each pass handoff slot must have one connection.")
        if not isinstance(module, str) or module not in registries[slot]:
            raise ValueError(f"Unknown module for {slot}.")
        if type(revision) is not int or revision < 1:
            raise ValueError("Use a positive whole number for each connection revision.")
        connections[slot] = (module, revision)
    if connections.keys() != registries.keys():
        raise ValueError("Connect the pass evaluator and release selector.")
    return connections


def pass_modules(definition):
    connections = pass_connections(definition)
    return tuple(connections[slot][0] for slot in PASS_SLOTS)


def validate_connection_revisions(definition, parent=None):
    connections = pass_connections(definition)
    if parent is not None:
        for slot, (module, revision) in pass_connections(parent).items():
            chosen, updated = connections[slot]
            if updated < revision or (chosen != module and updated == revision):
                raise ValueError(f"Increase the {slot} connection revision when you change its module.")


def decode_strategies(config=None):
    if config is None:
        return dict.fromkeys(("blue", "yellow"), BALANCED)
    if not isinstance(config, dict) or set(config) != {"blue", "yellow"}:
        raise ValueError("Choose a strategy for both teams.")
    from .pass_evaluation import PASS_EVALUATORS

    strategies = {}
    for team, entry in config.items():
        required = {"strategy", "pass_preference"}
        allowed = required | {"controller", "pass_evaluator", "controller_definition"}
        if not isinstance(entry, dict) or not required <= entry.keys() <= allowed:
            raise ValueError("Choose a strategy and pass preference for each team.")
        name, preference = entry["strategy"], entry["pass_preference"]
        controller = entry.get("controller", "balanced")
        if (
            type(name) is not str
            or name not in PLAYBOOKS
            or type(preference) is not int
            or preference not in PASS_PREFERENCES
        ):
            raise ValueError("Unknown strategy or pass preference.")
        if type(controller) is not str or controller not in DECISION_CONTROLLERS:
            raise ValueError("Unknown decision controller.")
        evaluator = entry.get("pass_evaluator")
        release = None
        if "controller_definition" in entry:
            if controller != "pass-handoff" or evaluator is not None:
                raise ValueError("Use the pinned modules with the pass handoff controller.")
            evaluator, release = pass_modules(entry["controller_definition"])
        if evaluator is not None and (type(evaluator) is not str or evaluator not in PASS_EVALUATORS):
            raise ValueError("Unknown pass evaluator.")
        strategies[team] = TeamStrategy(PLAYBOOKS[name], preference, controller, evaluator, release)
    return strategies


def describe_play(
    strategy, phase, *, command="", task=None, in_flight=False, decision=None, interception=None
):
    if phase == "Attack":
        play = strategy.book.attack
        step = "Receive the pass" if in_flight else task or "Find an outlet"
        reason = decision or strategy.book.description
    elif phase == "Defend" and interception:
        play, step = "Intercept the pass", "Meet the ball before the receiver"
        reason = interception.reason()
    elif phase == "Defend":
        play = "Press and cover"
        step = "Cover the pass" if in_flight else "Press the carrier"
        reason = "The opponent controls the ball or has a pass in flight."
    elif phase == "Recover":
        play, step = "Recover possession", "Close down the loose ball"
        reason = "The ball is loose. A chaser approaches while teammates offer outlets."
    elif phase == "Kickoff":
        play = "Kickoff"
        step = (
            "Build the formation"
            if command.startswith("PREPARE_KICKOFF")
            else task or "Wait for the kickoff"
        )
        reason = decision or "The referee has awarded a kickoff."
    elif phase == "Restart":
        play = "Free kick"
        step = "Place the ball" if command.startswith("BALL_PLACEMENT") else "Restart play"
        reason = "The referee has awarded a free kick."
    else:
        play, step = "Referee hold", "Wait for the referee"
        reason = "The referee is holding play."
    default = strategy.controller == "balanced"
    return dict(
        strategy=strategy.book.name if default else DECISION_CONTROLLERS[strategy.controller][0],
        passing=PASS_PREFERENCES[strategy.pass_preference] if default else strategy.book.name,
        play=play,
        step=step,
        reason=reason,
    )
