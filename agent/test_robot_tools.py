"""Tests des outils, sans Webots ni modèle :
agent/.venv/Scripts/python -m unittest discover agent
"""

import json
import math
import unittest

from robot_tools import MAX_TRIP_MS, robot_tools, travel

# Les réponses du robot, telles que le Rust les écrit (tests de `src/protocol.rs`).
MAX_MOVE_MS = 4000
TOO_LONG = {"status": "rejected", "reason": "duration_too_long", "max_ms": MAX_MOVE_MS}
BUSY = {"status": "rejected", "reason": "already_moving", "remaining_ms": 960}

FORWARD = (0.1, 0.0)
BACKWARD = (-0.1, 0.0)


def completed(executed_ms):
    return {"status": "completed", "executed_ms": executed_ms}


def obstacle_after(executed_ms):
    """Face à un obstacle, le robot accepte le `move` et l'interrompt à 0 ms : pas de refus."""
    return {"status": "interrupted", "reason": "obstacle_ahead", "executed_ms": executed_ms}


class ScriptedRobot:
    """Rend les réponses préparées, dans l'ordre, et retient les commandes reçues."""

    def __init__(self, *replies):
        self.replies = list(replies)
        self.commands = []

    def request(self, command):
        self.commands.append(command)
        return dict(self.replies.pop(0))

    def durations_ms(self):
        return [command["duration_ms"] for command in self.commands]


def call(robot, name, *arguments):
    """Résultat d'un outil, tel que le modèle le lit."""
    tools = {tool.__name__: tool for tool in robot_tools(robot)}
    return json.loads(tools[name](*arguments))


class TravelTest(unittest.TestCase):
    def test_short_trip_is_a_single_move(self):
        robot = ScriptedRobot(completed(2016))
        result = travel(robot, *FORWARD, 2000)
        self.assertEqual([2000], robot.durations_ms())
        self.assertEqual(("completed", 2016), (result["status"], result["executed_ms"]))

    def test_long_trip_is_split_into_equal_moves_and_times_add_up(self):
        robot = ScriptedRobot(TOO_LONG, completed(3328), completed(3328), completed(3328))
        result = travel(robot, *FORWARD, 10_000)
        # Le premier envoi est refusé : c'est lui qui apprend la limite.
        self.assertEqual([10_000, 3333, 3333, 3333], robot.durations_ms())
        self.assertEqual(("completed", 9984), (result["status"], result["executed_ms"]))

    def test_trip_just_above_the_limit_has_no_tiny_last_move(self):
        robot = ScriptedRobot(TOO_LONG, completed(2016), completed(2016))
        travel(robot, *FORWARD, MAX_MOVE_MS + 10)
        self.assertEqual([MAX_MOVE_MS + 10, 2005, 2005], robot.durations_ms())

    def test_split_stops_at_first_interruption(self):
        for last_ms in [0, 320]:
            with self.subTest(last_ms=last_ms):
                robot = ScriptedRobot(TOO_LONG, completed(3328), obstacle_after(last_ms))
                result = travel(robot, *FORWARD, 10_000)
                self.assertEqual(3, len(robot.commands))
                self.assertEqual("interrupted", result["status"])
                self.assertEqual("obstacle_ahead", result["reason"])
                self.assertEqual(3328 + last_ms, result["executed_ms"])

    def test_trip_refused_after_moving_is_interrupted_not_rejected(self):
        # Pour le modèle, `rejected` veut dire que le robot n'a pas bougé du tout.
        robot = ScriptedRobot(TOO_LONG, completed(3328), completed(3328), BUSY)
        result = travel(robot, *FORWARD, 10_000)
        self.assertEqual(("interrupted", "already_moving"), (result["status"], result["reason"]))
        self.assertEqual(6656, result["executed_ms"])

    def test_trip_refused_before_moving_stays_rejected(self):
        for replies in [(BUSY,), (TOO_LONG, BUSY)]:
            with self.subTest(replies=replies):
                self.assertEqual(BUSY, travel(ScriptedRobot(*replies), *FORWARD, 10_000))

    def test_backward_trip_is_never_split(self):
        robot = ScriptedRobot(TOO_LONG)
        self.assertEqual(TOO_LONG, travel(robot, *BACKWARD, 10_000))
        self.assertEqual([10_000], robot.durations_ms())

    def test_endless_trip_is_refused_without_moving(self):
        robot = ScriptedRobot(TOO_LONG)
        result = travel(robot, *FORWARD, MAX_TRIP_MS + 1)
        self.assertEqual(TOO_LONG | {"max_ms": MAX_TRIP_MS}, result)
        self.assertEqual(1, len(robot.commands))

    def test_no_obstacle_is_claimed_only_after_a_completed_forward_trip(self):
        for speeds, reply, claimed in [
            (FORWARD, completed(1000), True),
            (FORWARD, obstacle_after(1000), False),
            (BACKWARD, completed(1000), False),
        ]:
            with self.subTest(speeds=speeds, reply=reply):
                note = travel(ScriptedRobot(reply), *speeds, 1000)["note"]
                self.assertEqual(claimed, "no obstacle met" in note)


class ToolsTest(unittest.TestCase):
    def test_intent_becomes_a_move(self):
        for name, arguments, linear_m_s, angular_rad_s, duration_ms in [
            ("drive", ("forward", 20), 0.1, 0.0, 2000),
            ("drive", ("backward", 10), -0.1, 0.0, 1000),
            ("turn", ("left", 90), 0.0, 1.0, 1571),
            ("turn", ("right", 60), 0.0, -1.0, 1047),
        ]:
            with self.subTest(name=name, arguments=arguments):
                robot = ScriptedRobot(completed(1000))
                call(robot, name, *arguments)
                expected = {
                    "type": "move",
                    "linear_speed_m_s": linear_m_s,
                    "angular_speed_rad_s": angular_rad_s,
                    "duration_ms": duration_ms,
                }
                self.assertEqual([expected], robot.commands)

    def test_announced_limit_is_accepted_when_sent_back(self):
        robot = ScriptedRobot(TOO_LONG, completed(MAX_MOVE_MS))
        refusal = call(robot, "drive", "backward", 60)
        call(robot, "drive", "backward", refusal["max_cm"])
        self.assertEqual([6000, MAX_MOVE_MS], robot.durations_ms())

    def test_model_never_reads_milliseconds(self):
        for reply in [completed(1000), obstacle_after(0), TOO_LONG, BUSY]:
            with self.subTest(reply=reply):
                result = call(ScriptedRobot(reply), "drive", "backward", 60)
                self.assertFalse([key for key in result if key.endswith("_ms")])

    def test_invalid_arguments_never_reach_the_robot(self):
        amounts = [True, 0, -5, "20", None, math.inf, math.nan]
        for arguments in [("avant", 5), ("left", 5), *(("forward", amount) for amount in amounts)]:
            with self.subTest(arguments=arguments):
                robot = ScriptedRobot()
                self.assertEqual("invalid_arguments", call(robot, "drive", *arguments)["reason"])
                self.assertEqual([], robot.commands)


if __name__ == "__main__":
    unittest.main()
