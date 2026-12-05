"""Reserve a receiver and gate a ground pass on both robots being ready."""

from dataclasses import dataclass
import math

from .model import RobotKey, unit, wrap


@dataclass(frozen=True)
class PreparedPass:
    actor: RobotKey
    receiver: RobotKey
    target: tuple[float, float]
    expires: float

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

    def cancel(self, now):
        if self.plan:
            self.retry_actor = self.plan.actor
            self.retry_after = now + 0.28
            self.plan = None

    def available(self, actor, now):
        return actor != self.retry_actor or now >= self.retry_after
