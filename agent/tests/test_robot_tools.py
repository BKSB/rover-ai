"""Tests des outils sur le faux robot, sans modèle : agent/.venv/Scripts/python -m pytest"""

import json
import math

import pytest

from fake_robot import MAX_MOVE_MS, STEP_MS, FakeRobot
from robot_tools import DRIVE_SPEED_M_S, robot_tools

# Le robot arrondit chaque `move` au pas de simulation : 20 cm demandés en font 20,16.
STEP_M = DRIVE_SPEED_M_S * STEP_MS / 1000

# Réponse du vrai contrôleur, dans un journal du serveur TCP.
BUSY = {"status": "rejected", "reason": "already_moving", "remaining_ms": 1024}


class BusyRobot(FakeRobot):
    """Refuse après `moves_left` déplacements, comme s'il roulait déjà. Le vrai ne le fait qu'au
    premier, si l'agent précédent a été coupé en plein `move`. La durée est examinée d'abord."""

    def __init__(self, moves_left):
        super().__init__()
        self.moves_left = moves_left

    def request(self, command):
        if self.moves_left == 0 and command["duration_ms"] <= MAX_MOVE_MS:
            self.commands.append(command)
            return dict(BUSY)
        reply = super().request(command)
        if reply["status"] == "completed":
            self.moves_left -= 1
        return reply


def call(robot, name, *arguments):
    """Résultat d'un outil, tel que le modèle le lit."""
    tools = {tool.__name__: tool for tool in robot_tools(robot)}
    return json.loads(tools[name](*arguments))


def durations_ms(robot):
    return [command["duration_ms"] for command in robot.commands]


def test_short_trip_is_a_single_move():
    robot = FakeRobot()
    result = call(robot, "drive", "forward", 20)
    assert durations_ms(robot) == [2000]
    assert (result["status"], result["executed_s"]) == ("completed", 2.016)
    assert "went about 20 cm forward" in result["note"]
    assert robot.x_m == pytest.approx(0.20, abs=STEP_M)


def test_long_trip_is_split_into_equal_moves():
    robot = FakeRobot()
    result = call(robot, "drive", "forward", 60)
    # Le premier envoi est refusé : c'est lui qui apprend la limite. Les suivants font 6 s juste.
    assert durations_ms(robot) == [6000, 3000, 3000]
    assert (result["status"], result["executed_s"]) == ("completed", 6.016)
    assert "went about 60 cm forward" in result["note"]
    assert robot.x_m == pytest.approx(0.60, abs=2 * STEP_M)


def test_trip_just_above_the_limit_has_no_tiny_last_move():
    robot = FakeRobot()
    call(robot, "drive", "forward", 40.1)
    assert durations_ms(robot) == [4010, 2005, 2005]


@pytest.mark.parametrize(
    ("obstacle_at_m", "moves"),
    [
        (0.0, 1),
        (0.30, 1),
        # Le premier morceau s'arrête pile devant l'obstacle : le second est interrompu à 0 ms.
        (0.384, 2),
        (1.0, 3),
    ],
)
def test_trip_ends_at_obstacle(obstacle_at_m, moves):
    robot = FakeRobot(obstacle_at_m)
    result = call(robot, "drive", "forward", 500)
    assert (result["status"], result["reason"]) == ("interrupted", "obstacle_ahead")
    assert robot.x_m == pytest.approx(obstacle_at_m, abs=STEP_M)
    assert result["executed_s"] == pytest.approx(robot.x_m / DRIVE_SPEED_M_S)
    # Plus aucun `move` après celui qui a rencontré l'obstacle.
    assert durations_ms(robot) == [50_000] + [3846] * moves


def test_long_backward_trip_is_refused_not_split():
    # Aucun capteur arrière n'arrête le robot.
    robot = FakeRobot()
    refusal = call(robot, "drive", "backward", 60)
    assert refusal == {"status": "rejected", "reason": "too_long", "max_cm": 40}
    assert durations_ms(robot) == [6000]
    assert robot.x_m == 0
    # La limite annoncée est acceptée telle quelle.
    assert call(robot, "drive", "backward", refusal["max_cm"])["status"] == "completed"
    assert robot.x_m == pytest.approx(-0.40, abs=STEP_M)


def test_trip_refused_after_moving_is_interrupted_not_rejected():
    # Pour le modèle, `rejected` veut dire que le robot n'a pas bougé du tout.
    robot = BusyRobot(moves_left=2)
    result = call(robot, "drive", "forward", 100)
    assert (result["status"], result["reason"]) == ("interrupted", "already_moving")
    assert durations_ms(robot) == [10_000, 3333, 3333, 3333]
    assert result["executed_s"] == pytest.approx(robot.x_m / DRIVE_SPEED_M_S)


@pytest.mark.parametrize("distance_cm", [20, 100])
def test_trip_refused_before_moving_stays_rejected(distance_cm):
    robot = BusyRobot(moves_left=0)
    result = call(robot, "drive", "forward", distance_cm)
    assert result == {"status": "rejected", "reason": "already_moving", "remaining_s": 1.024}
    assert robot.x_m == 0


def test_endless_trip_is_refused_without_moving():
    robot = FakeRobot()
    result = call(robot, "drive_for", "forward", 61)
    assert result == {"status": "rejected", "reason": "too_long", "max_s": 60}
    assert durations_ms(robot) == [61_000]
    assert robot.x_m == 0


@pytest.mark.parametrize(
    ("obstacle_at_m", "direction", "claimed"),
    [(math.inf, "forward", True), (0.05, "forward", False), (math.inf, "backward", False)],
)
def test_no_obstacle_is_claimed_only_after_a_completed_forward_trip(
    obstacle_at_m, direction, claimed
):
    note = call(FakeRobot(obstacle_at_m), "drive", direction, 10)["note"]
    assert ("no obstacle met" in note) == claimed


@pytest.mark.parametrize(
    ("name", "arguments", "linear_m_s", "angular_rad_s", "duration_ms"),
    [
        ("drive", ("forward", 20), 0.1, 0.0, 2000),
        ("drive", ("backward", 10), -0.1, 0.0, 1000),
        ("drive_for", ("forward", 3), 0.1, 0.0, 3000),
        ("turn", ("left", 90), 0.0, 1.0, 1571),
        ("turn", ("right", 60), 0.0, -1.0, 1047),
    ],
)
def test_intent_becomes_a_move(name, arguments, linear_m_s, angular_rad_s, duration_ms):
    robot = FakeRobot()
    call(robot, name, *arguments)
    assert robot.commands == [
        {
            "type": "move",
            "linear_speed_m_s": linear_m_s,
            "angular_speed_rad_s": angular_rad_s,
            "duration_ms": duration_ms,
        }
    ]


@pytest.mark.parametrize(
    ("robot", "name", "arguments"),
    [
        (FakeRobot(), "drive", ("forward", 20)),
        (FakeRobot(obstacle_at_m=0.0), "drive", ("forward", 20)),
        (FakeRobot(), "drive", ("backward", 60)),
        (FakeRobot(), "turn", ("left", 1)),
        (BusyRobot(moves_left=0), "drive", ("forward", 20)),
    ],
    ids=["completed", "interrupted", "too_long", "too_short", "already_moving"],
)
def test_model_never_reads_milliseconds(robot, name, arguments):
    assert not [key for key in call(robot, name, *arguments) if key.endswith("_ms")]


@pytest.mark.parametrize(
    ("direction", "distance_cm"),
    [
        ("avant", 5),
        ("left", 5),
        *(("forward", amount) for amount in (True, 0, -5, "20", None, math.inf, math.nan)),
    ],
)
def test_invalid_arguments_never_reach_the_robot(direction, distance_cm):
    robot = FakeRobot()
    assert call(robot, "drive", direction, distance_cm)["reason"] == "invalid_arguments"
    assert robot.commands == []
