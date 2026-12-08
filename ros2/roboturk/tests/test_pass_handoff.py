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


def closing_marker(world, *, receiver_yaw=None):
    return replace(world, time=world.time + 0.16, robots=tuple(
        replace(robot, x=0.1, y=0.67, vy=-0.8) if robot.key == MARKER else
        replace(robot, yaw=receiver_yaw) if robot.key == OUTLET and receiver_yaw is not None else robot
        for robot in world.robots
    ))


def test_earlier_shield_backs_away_while_keeping_the_receiver_assignment():
    baseline, shield = SwitchingEvaluator(), SwitchingEvaluator()
    shield.handoff_pressure = "shield"
    world, roles = opening(0.0)
    before, _, _ = tick(closing_marker(world), roles, baseline)
    world, roles = opening(0.0)
    after, flights, lineup = tick(closing_marker(world), roles, shield)
    assert after[PASSER].vy < before[PASSER].vy
    assert lineup[OUTLET].role == "Pass outlet"
    assert after[PASSER].dribbler and not after[PASSER].kick and not flights


def test_earlier_abort_uses_closing_motion_but_allows_an_immediately_ready_pass():
    abort = SwitchingEvaluator()
    abort.handoff_pressure = "abort"
    world, roles = opening(0.0)
    tick(world, roles, abort)
    assert roles.handoff.plan is not None
    pressure = closing_marker(world)
    commands, flights, lineup = tick(pressure, roles, abort)
    assert roles.handoff.plan is None
    assert not roles.handoff.available(PASSER, pressure.time)
    assert lineup[OUTLET].role != "Pass outlet"
    assert commands[PASSER].dribbler and not commands[PASSER].kick and not flights

    world, roles = opening(0.0)
    tick(world, roles, abort)
    commands, flights, _ = tick(closing_marker(world, receiver_yaw=math.pi), roles, abort)
    assert commands[PASSER].kick > 0
    assert flights[PASSER].receiver == OUTLET
