"""Le faux robot répond-il comme le vrai ? Sans cela, les tests des outils ne prouvent rien."""

import json
import math
from pathlib import Path

import pytest

from fake_robot import FakeRobot
from robot_tools import DRIVE_SPEEDS, TURN_SPEEDS

# Échanges enregistrés sur le contrôleur dans Webots. `cargo test` rejoue le même fichier : si une
# règle du Rust change, il échoue ; une fois le fichier corrigé, c'est ici que ça échoue.
# `obstacle_after_ms` : durée de marche avant au bout de laquelle les capteurs voient le mur.
CONTRACT = Path(__file__).parents[2] / "contract" / "replies.jsonl"
EXCHANGES = [json.loads(line) for line in CONTRACT.read_text(encoding="utf-8").splitlines()]

POSITION_TOLERANCE_M = 1e-9
HEADING_TOLERANCE_RAD = 1e-9


def move(linear_speed_m_s, angular_speed_rad_s, duration_ms):
    return {
        "type": "move",
        "linear_speed_m_s": linear_speed_m_s,
        "angular_speed_rad_s": angular_speed_rad_s,
        "duration_ms": duration_ms,
    }


@pytest.mark.parametrize("line", range(1, len(EXCHANGES) + 1))
def test_fake_answers_as_recorded_in_contract(line):
    exchange = EXCHANGES[line - 1]
    command, after_ms = exchange["command"], exchange["obstacle_after_ms"]
    robot = FakeRobot()
    if after_ms is not None:
        robot = FakeRobot(obstacle_at_m=command.get("linear_speed_m_s", 0.0) * after_ms / 1000)
    # En texte : le modèle lit du JSON, où l'ordre des champs et 2016.0 au lieu de 2016 se voient.
    assert json.dumps(robot.request(command)) == json.dumps(exchange["reply"])


def test_every_tool_speed_is_accepted_in_contract():
    # Le faux robot accepte toute vitesse. C'est le Rust, en rejouant le contrat, qui dit si
    # celles des outils sont permises.
    accepted = {
        (exchange["command"]["linear_speed_m_s"], exchange["command"]["angular_speed_rad_s"])
        for exchange in EXCHANGES
        if exchange["reply"].get("status") == "completed"
    }
    assert {*DRIVE_SPEEDS.values(), *TURN_SPEEDS.values()} <= accepted


@pytest.mark.parametrize("side", [1, -1])
def test_pose_follows_moves(side):
    robot = FakeRobot()
    robot.request(move(0.1, 0.0, 320))
    robot.request(move(0.0, side * 1.0, 1568))
    robot.request(move(0.1, 0.0, 640))
    # Gauche : cap et y positifs. 1,568 rad est presque un quart de tour.
    assert robot.heading_rad == pytest.approx(side * 1.568, abs=HEADING_TOLERANCE_RAD)
    x_m, y_m = 0.032 + 0.064 * math.cos(1.568), side * 0.064 * math.sin(1.568)
    assert (robot.x_m, robot.y_m) == pytest.approx((x_m, y_m), abs=POSITION_TOLERANCE_M)


@pytest.mark.parametrize("side", [1, -1])
def test_wall_is_seen_only_when_facing_it(side):
    # Mesuré dans Webots, par rotations de 160 ms : vu à 37 degrés, plus du tout à 46, ni au-delà.
    robot = FakeRobot(obstacle_at_m=0.0)
    seen = []
    for _ in range(20):
        robot.request(move(0.0, side * 1.0, 160))
        seen.append(robot.request({"type": "get_state"})["front_sensors"] == "obstacle_ahead")
    assert seen == [True] * 4 + [False] * 16
    # Demi-tour fait : le mur est derrière et n'arrête plus le robot.
    assert robot.request(move(0.1, 0.0, 1000))["status"] == "completed"


def test_unknown_command_is_an_error_not_an_invented_reply():
    with pytest.raises(ValueError):
        FakeRobot().request({"type": "stop"})
