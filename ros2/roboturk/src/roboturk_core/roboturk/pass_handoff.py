"""Reserve a receiver and gate a pass on both robots being ready."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import TYPE_CHECKING

from .model import RobotKey, unit, wrap

if TYPE_CHECKING:
    from .pass_evaluation import PassEvaluation
    from .five_pass_release import PassRelease


@dataclass(frozen=True)
class PassPressure:
    gap: float
    projected_gap: float
    away: tuple[float, float]

    @classmethod
    def observe(cls, world, actor):
        ball = world.ball
        marker = min(
            (r for r in world.robots if r.visible and r.key.team != actor.key.team),
            key=lambda r: math.hypot(ball.x - r.x, ball.y - r.y),
            default=None,
        )
        if marker is None:
            return cls(math.inf, math.inf, (0.0, 0.0))
        dx, dy = ball.x - marker.x, ball.y - marker.y
        away = unit(dx, dy)
        gap = math.hypot(dx, dy)
        closing = (marker.vx - ball.vx) * away[0] + (marker.vy - ball.vy) * away[1]
        return cls(gap, max(0.0, gap - 0.32 * max(0.0, closing)), away)

    @property
    def threatens_setup(self):
        return self.projected_gap < 0.48

    def retreat(self, distance, ramp, *, project=True):
        gap = self.projected_gap if project else self.gap
        speed = 0.76 * max(0.0, min(1.0, (distance - gap) / ramp))
        return tuple(speed * component for component in self.away)


@dataclass(frozen=True)
class PreparedPass:
    actor: RobotKey
    receiver: RobotKey
    target: tuple[float, float]
    expires: float
    release: PassRelease | None = None
    evaluation: PassEvaluation | None = None

    def pose(self, ball, cfg):
        dx, dy = unit(self.target[0] - ball.x, self.target[1] - ball.y)
        return (
            self.target[0] + cfg.possession_x * dx,
            self.target[1] + cfg.possession_x * dy,
            math.atan2(-dy, -dx),
        )

    def receiver_ready(self, world, cfg):
        mate = world.robot(self.receiver)
        x, y, yaw = self.pose(world.ball, cfg)
        return (
            math.hypot(x - mate.x, y - mate.y) < 0.13
            and abs(wrap(yaw - mate.yaw)) < 0.26
            and math.hypot(mate.vx, mate.vy) < 0.45
        )


class PassHandoff:
    def __init__(self):
        self.plan = None
        self.retry_actor = None
        self.retry_after = 0.0

    def cancel(self, now, retry_delay=0.28):
        if self.plan:
            self.retry_actor = self.plan.actor
            self.retry_after = now + retry_delay
            self.plan = None

    def available(self, actor, now):
        return actor != self.retry_actor or now >= self.retry_after
