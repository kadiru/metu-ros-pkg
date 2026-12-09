"""Select the release for an already chosen 5v5 receiving target."""

from dataclasses import dataclass
import math

from .carpet import SWITCH_RATIO, ground_step
from .chip import chip_pass
from .counterpass import clearance
from .model import RobotKey, launch_velocity
from .pass_evaluation import pass_speed


FLAT_OR_CHIP = "flat-or-chip-v1"
FLAT_CLEARANCE = 0.20


@dataclass(frozen=True)
class PassRelease:
    speed: float
    elevation: float
    reason: str
    flat_gap: float
    blocker: RobotKey | None = None
    landing: tuple[float, float] | None = None

    def telemetry(self):
        return {
            "module": FLAT_OR_CHIP,
            "kind": "chip" if self.elevation else "flat",
            "reason": self.reason,
            "flat_gap_m": round(self.flat_gap, 3),
            "blocker": f"{self.blocker.team[0].upper()}{self.blocker.id}" if self.blocker else None,
            "landing": self.landing,
        }


def flat_or_chip(world, actor, receiver, target, motion, receive, allow_chip):
    ball = world.ball
    distance = math.dist((ball.x, ball.y), target)
    speed = min(motion.max_kick, pass_speed(ball, target, receive))
    if speed <= 0:
        return None
    blockers = [robot for robot in world.robots if robot.visible and robot.key not in (actor, receiver)]
    gap, blocker = min(
        ((clearance(ball.x, ball.y, *target, (robot,), speed), robot.key) for robot in blockers),
        default=(1.5, None),
    )
    if gap >= FLAT_CLEARANCE:
        if ground_step(speed, SWITCH_RATIO * speed, 60.0)[0] >= distance + 0.04:
            return PassRelease(speed, 0.0, "The ground lane is clear and the ball can reach the receiver.",
                               gap)
        return None
    chip = chip_pass(world, actor, receiver, target, motion) if allow_chip else None
    if chip is None:
        return None
    speed_along, _, _ = launch_velocity(chip.speed, 0, chip.elevation)
    landing_time = math.dist((ball.x, ball.y), chip.landing) / speed_along
    if any(math.dist((robot.x + landing_time * robot.vx, robot.y + landing_time * robot.vy), chip.landing) < 0.32
           for robot in blockers):
        return None
    name = f"{blocker.team[0].upper()}{blocker.id}"
    return PassRelease(chip.speed, chip.elevation,
                       f"{name} closes the ground lane. The chip clears it and lands in open space.",
                       gap, blocker, chip.landing)


PASS_RELEASES = {FLAT_OR_CHIP: flat_or_chip}
