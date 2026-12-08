"""Team-local 5v5 decisions. The match owns skill execution and safety."""

from __future__ import annotations

from collections.abc import Iterable, Mapping
from dataclasses import dataclass
from itertools import product
import math
from typing import TYPE_CHECKING, Protocol

from .counterpass import clearance, shot_window
from .model import Intent, Robot, RobotKey, Skill, World
from .pass_evaluation import (
    COORDINATED, MOTION_AWARE, PASS_EVALUATORS, RANKED, PassEvaluation, pass_speed, pass_target,
)

if TYPE_CHECKING:
    from numpy.typing import NDArray

    from .five_strategy import TeamStrategy


Point = tuple[float, float]
Lineup = tuple[Robot, ...]
RoleCosts = Mapping[tuple[RobotKey, str], float]


@dataclass(frozen=True)
class AttackDecision:
    intent: Intent
    reason: str = ""
    pass_evaluation: PassEvaluation | None = None


class TeamController(Protocol):
    assignment_basis: str
    prepare_receiver: bool
    handoff_pressure: str

    def lineup(
        self, eligible: Iterable[Lineup], roles: tuple[str, ...], costs: RoleCosts
    ) -> Lineup:
        """Choose from lineups that preserve reserved carrier, receiver and contain roles."""
        ...

    def wings(self, world: World, team: str, left: Point, right: Point) -> tuple[Point, Point]:
        """Choose support targets during attack. The match applies field constraints."""
        ...

    def attack(
        self, world: World, carrier: Robot, strategy: TeamStrategy, weights: NDArray, keeper: bool
    ) -> AttackDecision:
        """Propose a pass, dribble, or shot for the shared carrier skills."""
        ...

    def kickoff(self, world: World, kicker: Robot, kick_limit: float) -> AttackDecision:
        """Choose a teammate and target for the kickoff restart."""
        ...


class BalancedController:
    assignment_basis = "roster_cost"
    pass_evaluator = RANKED
    prepare_receiver = False
    handoff_pressure = ""
    visible_only = False
    shot_reason = ""

    def lineup(self, eligible, roles, costs):
        return min(eligible, key=lambda order: sum(costs[r.key, n] for r, n in zip(order, roles)))

    def wings(self, world, team, left, right):
        return left, right

    def kickoff(self, world, kicker, kick_limit):
        ball = world.ball
        team = kicker.key.team
        others = [r for r in world.robots if r.key != kicker.key and r.visible]
        choices = []
        for mate in others:
            if mate.key.team != team or mate.key.id == 0:
                continue
            target = pass_target(mate)
            distance = math.hypot(target[0] - ball.x, target[1] - ball.y)
            if not 0.60 <= distance <= 3.1:
                continue
            speed = min(pass_speed(ball, target, True), kick_limit)
            gap = clearance(ball.x, ball.y, *target, (r for r in others if r != mate), speed)
            if gap >= 0.24:
                choices.append((min(gap, 0.65) - 0.12 * distance, mate.key, target))
        if choices and ball.visible and kicker.visible:
            _, receiver, target = max(choices)
            jersey = f"{team[0].upper()}{receiver.id}"
            return AttackDecision(
                Intent(Skill.PASS, target, receiver), f"{jersey} has a clear kickoff lane."
            )
        return AttackDecision(
            Intent(Skill.HOLD, (ball.x, ball.y)), "Wait for a clear kickoff lane."
        )

    def attack(self, world, carrier, strategy, weights, keeper):
        team = carrier.key.team
        ball, sign = world.ball, world.direction(team)
        others = [r for r in world.robots if r.key != carrier.key and (r.visible or not self.visible_only)]
        gx, gy, gap = shot_window(ball.x, ball.y, sign, others)
        if sign * (gx - ball.x) < strategy.book.shoot_range and gap > 0.13:
            return AttackDecision(Intent(Skill.SHOOT, (gx, gy)), self.shot_reason)
        pressure = min((math.hypot(r.x - ball.x, r.y - ball.y) for r in others
                        if r.key.team != team), default=math.inf)
        evaluator = PASS_EVALUATORS[strategy.pass_evaluator or self.pass_evaluator]
        evaluation = evaluator(world, carrier, strategy, weights, keeper, pressure)
        choice = evaluation.choice
        intent = Intent(Skill.PASS, choice.target, choice.receiver) if choice else Intent(Skill.DRIBBLE, (gx, gy))
        return AttackDecision(intent, evaluation.reason, evaluation)


class LocalPriorityController(BalancedController):
    assignment_basis = "role_priority"

    def lineup(self, eligible, roles, costs):
        # A lexicographic choice gives each role first pick from robots that can
        # fill it while preserving the reservations in the remaining slots.
        return min(eligible, key=lambda order: tuple(costs[r.key, n] for r, n in zip(order, roles)))


class PassHandoffController(BalancedController):
    pass_evaluator = MOTION_AWARE
    prepare_receiver = True


class EarlyShieldController(PassHandoffController):
    handoff_pressure = "shield"


class EarlyAbortController(PassHandoffController):
    handoff_pressure = "abort"


class CoordinatedController(BalancedController):
    pass_evaluator = COORDINATED
    visible_only = True
    shot_reason = "An open shot is within range."

    def wings(self, world, team, left, right):
        ball = world.ball
        rivals = [r for r in world.robots if r.visible and r.key.team != team]
        sign = world.direction(team)

        def options(anchor, side):
            for advance, spread in ((0, 0), (0, 0.42), (-0.58, 0.22), (0.38, -0.32)):
                x = max(-4.30, min(4.30, anchor[0] + sign * advance))
                y = max(-2.73, min(2.73, anchor[1] + sign * side * spread))
                gap = clearance(ball.x, ball.y, x, y, rivals, 2.3)
                space = min((math.hypot(q.x - x, q.y - y) for q in rivals), default=1.0)
                value = min(0.65, gap) + 0.35 * min(1.0, space) - 0.22 * math.hypot(advance, spread)
                yield (x, y), value

        def pair_value(pair):
            (a, va), (b, vb) = pair
            # Reward outlets on different bearings, so one defender cannot
            # block both with the same move.
            separation = math.dist(a, b) / max(
                1.0, math.dist(a, (ball.x, ball.y)) + math.dist(b, (ball.x, ball.y))
            )
            return va + vb + 0.24 * separation

        a, b = max(product(options(left, 1), options(right, -1)), key=pair_value)
        return a[0], b[0]

CONTROLLERS: dict[str, TeamController] = {
    "balanced": BalancedController(),
    "pass-handoff": PassHandoffController(),
    "pass-early-shield": EarlyShieldController(),
    "pass-early-abort": EarlyAbortController(),
    "priority": LocalPriorityController(),
    "coordinated": CoordinatedController(),
}
