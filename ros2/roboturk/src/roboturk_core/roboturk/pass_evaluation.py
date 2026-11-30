"""Versioned 5v5 receiver selection. Return a target and the evidence for the choice."""

from dataclasses import dataclass, replace
import math

from .counterpass import clearance
from .model import RobotKey
from .three_recipient import features


RANKED = "ranked-v1"
COORDINATED = "coordinated-v1"
MOTION_AWARE = "motion-aware-v1"


@dataclass(frozen=True)
class PassOption:
    receiver: RobotKey
    target: tuple[float, float]
    progress: float
    score: float | None = None
    rejection: str = ""
    lane_gap: float | None = None
    receiver_space: float | None = None
    blocker: RobotKey | None = None


@dataclass(frozen=True)
class PassEvaluation:
    evaluator: str
    options: tuple[PassOption, ...]
    choice: PassOption | None
    reason: str

    def telemetry(self):
        def name(key):
            return f"{key.team[0].upper()}{key.id}" if key else None

        def rounded(value):
            return round(value, 3) if value is not None else None

        return {
            "evaluator": self.evaluator, "receiver": name(self.choice.receiver) if self.choice else None,
            "reason": self.reason,
            "options": [
                {"receiver": name(row.receiver), "progress_m": rounded(row.progress),
                 "score": rounded(row.score), "rejection": row.rejection,
                 "lane_gap_m": rounded(row.lane_gap), "receiver_space_m": rounded(row.receiver_space),
                 "blocker": name(row.blocker)} for row in self.options
            ],
        }


def pass_target(mate):
    return (
        max(-4.22, min(4.22, mate.x + 0.16 * mate.vx)),
        max(-2.68, min(2.68, mate.y + 0.16 * mate.vy)),
    )


def pass_speed(ball, target, receive):
    distance = math.hypot(target[0] - ball.x, target[1] - ball.y)
    return min(2.6, 1.70 + 0.23 * distance) if receive else 2.6


def candidates(world, carrier, weights, back_limit):
    team = carrier.key.team
    sign = world.direction(team)
    for mate in world.robots:
        if mate.key.team != team or mate.key == carrier.key or mate.key.id == 0:
            continue
        progress = sign * (mate.x - carrier.x)
        distance = math.hypot(mate.x - carrier.x, mate.y - carrier.y)
        option = PassOption(mate.key, pass_target(mate), progress)
        if not 0.72 < distance < 4.1:
            yield replace(option, rejection="Outside pass distance")
        elif progress < back_limit:
            yield replace(option, rejection=f"More than {-back_limit:g} m behind the carrier")
        else:
            yield replace(option, score=float(features(world, carrier, mate) @ weights) + 0.8 * progress)


def ranked(world, carrier, strategy, weights, keeper, pressure):
    options = tuple(candidates(world, carrier, weights, back_limit=-0.60))
    choice = max((row for row in options if row.score is not None), key=lambda row: row.score, default=None)
    if choice and strategy.pass_is_available(keeper, pressure, choice.progress):
        return PassEvaluation(RANKED, options, choice, "Highest fitted receiver score plus forward progress.")
    reason = "Playbook favors carrying in this situation." if choice else "No receiver met the range limits."
    return PassEvaluation(RANKED, options, None, reason)


def with_lane_checks(world, carrier, strategy, weights, keeper, pressure, *, evaluator, back_limit):
    ball = world.ball
    others = [r for r in world.robots if r.visible and r.key != carrier.key]
    rivals = [r for r in others if r.key.team != carrier.key.team]
    options = []
    for row in candidates(world, carrier, weights, back_limit):
        if row.rejection:
            options.append(row)
            continue
        if not world.robot(row.receiver).visible:
            options.append(replace(row, rejection="Receiver is out of view"))
            continue
        if not strategy.pass_is_available(keeper, pressure, row.progress):
            options.append(replace(row, rejection="Playbook favors carrying"))
            continue
        speed = pass_speed(ball, row.target, True) if evaluator == MOTION_AWARE else 2.3
        gap, blocker = min(
            ((clearance(ball.x, ball.y, *row.target, (r,), speed), r.key)
             for r in others if r.key != row.receiver), default=(1.5, None),
        )
        space = min((math.dist((r.x + 0.4 * r.vx, r.y + 0.4 * r.vy), row.target)
                     for r in rivals), default=1.0)
        score = row.score + 1.4 * min(0.55, gap) + 0.4 * min(0.8, space)
        rejection = "Lane gap below 0.20 m" if gap < 0.20 else "Receiver space below 0.32 m" if space < 0.32 else ""
        options.append(replace(row, score=score, lane_gap=gap, receiver_space=space,
                               blocker=blocker if gap < 1.5 else None, rejection=rejection))
    choice = max((row for row in options if not row.rejection), key=lambda row: row.score, default=None)
    reason = "Highest score among outlets with a clear lane and room to receive." if choice else "Carry while the outlets clear."
    return PassEvaluation(evaluator, tuple(options), choice, reason)


def coordinated(world, carrier, strategy, weights, keeper, pressure):
    return with_lane_checks(world, carrier, strategy, weights, keeper, pressure,
                            evaluator=COORDINATED, back_limit=-0.60)


def motion_aware(world, carrier, strategy, weights, keeper, pressure):
    return with_lane_checks(world, carrier, strategy, weights, keeper, pressure,
                            evaluator=MOTION_AWARE, back_limit=-1.6)


PASS_EVALUATORS = {RANKED: ranked, COORDINATED: coordinated, MOTION_AWARE: motion_aware}
