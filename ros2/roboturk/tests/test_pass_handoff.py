from dataclasses import replace
import math

import numpy as np

from roboturk.five_decision import AttackDecision, PassHandoffController
from roboturk.five_play import open_play
from roboturk.five_roles import CFG, FiveRoles
from roboturk.five_strategy import BALANCED
from roboturk.model import Ball, Intent, Referee, Robot, RobotKey, Skill, World


PASSER, OUTLET, OTHER = (RobotKey("blue", i) for i in (1, 2, 3))
MARKER = RobotKey("yellow", 1)


class SwitchingEvaluator(PassHandoffController):
    receiver = OUTLET

    def attack(self, world, carrier, strategy, weights, keeper):
        return AttackDecision(Intent(Skill.PASS, (1.5, 0), self.receiver))


def opening(receiver_yaw):
    poses = {
        "blue": ((-4.18, 0), (-CFG.possession_x, 0), (1.5 + CFG.possession_x, 0), (0, 2), (0, -2)),
        "yellow": ((4.18, 0), (1, 0.7), (2, 1), (2, -1), (1, -1.6)),
    }
    robots = tuple(Robot(RobotKey(team, i), x, y, receiver_yaw if team == "blue" and i == 2 else 0)
                   for team, points in poses.items() for i, (x, y) in enumerate(points))
    roles = FiveRoles()
    roles.control = roles.candidate = PASSER
    roles.last_touch = 0.0
    roles.samples = 3
    return World(0, robots, Ball(0, 0), Referee.RUNNING), roles


def tick(world, roles, controller):
    return open_play(
        world, roles, dict.fromkeys(("blue", "yellow"), np.zeros(6)), {}, None,
        touchline=False, controllers={"blue": controller, "yellow": PassHandoffController()},
        strategies=dict.fromkeys(("blue", "yellow"), BALANCED),
    )[:3]


def test_pass_handoff_assigns_before_release_and_keeps_its_receiver():
    world, roles = opening(0.0)
    controller = SwitchingEvaluator()
    commands, flights, lineup = tick(world, roles, controller)
    assert lineup[OUTLET].role == "Pass outlet"
    assert commands[OUTLET].omega != 0
    assert commands[PASSER].dribbler and not commands[PASSER].kick and not flights

    controller.receiver = OTHER
    world = replace(world, time=0.5, robots=tuple(
        replace(robot, yaw=math.pi) if robot.key == OUTLET else robot for robot in world.robots
    ))
    commands, flights, lineup = tick(world, roles, controller)
    assert commands[PASSER].kick > 0
    assert flights[PASSER].receiver == OUTLET
    assert lineup[OUTLET].role == "Pass outlet"


def test_blocked_lane_cancels_the_pending_pass_even_after_receiver_is_ready():
    world, roles = opening(0.0)
    controller = SwitchingEvaluator()
    tick(world, roles, controller)
    assert roles.handoff.plan is not None
    world = replace(world, time=0.4, robots=tuple(
        replace(robot, yaw=math.pi) if robot.key == OUTLET else
        replace(robot, y=0.02) if robot.key == MARKER else robot
        for robot in world.robots
    ))
    commands, flights, lineup = tick(world, roles, controller)
    assert roles.handoff.plan is None
    assert lineup[OUTLET].role != "Pass outlet"
    assert commands[PASSER].dribbler and not commands[PASSER].kick and not flights
