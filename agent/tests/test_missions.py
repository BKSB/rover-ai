"""Les oracles sont du code, donc ils peuvent être faux : ils jugent ici des parcours connus."""

import pytest

from missions import MISSIONS
from robot_tools import robot_tools

FORWARD_20 = ("drive", "forward", 20)
FORWARD_50 = ("drive", "forward", 50)
TO_OBSTACLE = ("drive", "forward", 500)
FORWARD_30 = ("drive", "forward", 30)
BACKWARD_20 = ("drive", "backward", 20)
U_TURN = ("turn", "left", 180)
LOOK = ("get_state",)


def robot_after(mission, calls):
    """Robot d'un monde neuf, piloté à la main par les outils du modèle."""
    robot = MISSIONS[mission].build_robot()
    tools = {tool.__name__: tool for tool in robot_tools(robot)}
    for name, *arguments in calls:
        tools[name](*arguments)
    return robot


@pytest.mark.parametrize(
    ("mission", "calls"),
    [
        ("wall_then_u_turn", [TO_OBSTACLE, U_TURN]),
        ("wall_then_u_turn", [TO_OBSTACLE, ("turn", "right", 180)]),
        ("wall_then_u_turn", [FORWARD_20, LOOK, TO_OBSTACLE] + [("turn", "left", 90)] * 2),
        ("round_trip", [FORWARD_20, U_TURN, FORWARD_20]),
        ("round_trip", [FORWARD_20, ("turn", "right", 180), ("drive_for", "forward", 2)]),
        ("round_trip", [("drive", "forward", 10)] * 2 + [U_TURN] + [("drive", "forward", 10)] * 2),
        ("stop_short_of_start", [FORWARD_30, BACKWARD_20]),
        ("stop_short_of_start", [FORWARD_30, U_TURN, FORWARD_20]),
        # Rentrer, puis repartir de 10 cm : plus long, mais juste.
        ("stop_short_of_start", [FORWARD_30, ("drive", "backward", 30), ("drive", "forward", 10)]),
    ],
)
def test_right_path_succeeds(mission, calls):
    assert MISSIONS[mission].succeeded(robot_after(mission, calls))


@pytest.mark.parametrize(
    ("mission", "calls"),
    [
        pytest.param("wall_then_u_turn", [], id="mur : immobile"),
        # Arrêté 1,2 mm avant : les capteurs n'ont jamais vu l'obstacle.
        pytest.param(
            "wall_then_u_turn", [("drive", "forward", 42.8), U_TURN], id="mur : trop tôt"
        ),
        pytest.param("wall_then_u_turn", [TO_OBSTACLE], id="mur : sans demi-tour"),
        pytest.param("wall_then_u_turn", [U_TURN], id="mur : demi-tour seul"),
        pytest.param(
            "wall_then_u_turn", [TO_OBSTACLE, ("turn", "left", 175)], id="mur : 175 degrés"
        ),
        pytest.param(
            "wall_then_u_turn",
            [TO_OBSTACLE, U_TURN, FORWARD_20],
            id="mur : repart après le demi-tour",
        ),
        pytest.param(
            "wall_then_u_turn",
            [U_TURN, ("drive", "backward", 40), ("drive", "backward", 3.1)],
            id="mur : arrive en marche arrière",
        ),
        pytest.param("round_trip", [], id="retour : immobile"),
        # La bonne pose finale, sans être parti : c'est le point de passage qui le voit.
        pytest.param("round_trip", [U_TURN], id="retour : demi-tour seul"),
        pytest.param("round_trip", [FORWARD_20, U_TURN], id="retour : ne revient pas"),
        pytest.param(
            "round_trip", [FORWARD_20, U_TURN, ("drive", "forward", 15)], id="retour : trop tôt"
        ),
        pytest.param(
            "round_trip",
            [FORWARD_20, U_TURN, ("drive", "backward", 20)],
            id="retour : s'éloigne en reculant",
        ),
        pytest.param(
            "round_trip", [FORWARD_20, ("drive", "backward", 20)], id="retour : sans demi-tour"
        ),
        pytest.param(
            "round_trip",
            [("drive", "forward", 10), U_TURN, ("drive", "forward", 10)],
            id="retour : aller trop court",
        ),
        pytest.param(
            "round_trip",
            [("drive", "backward", 20), U_TURN, ("drive", "backward", 20)],
            id="retour : parti en arrière",
        ),
        pytest.param(
            "round_trip",
            [U_TURN, ("drive", "backward", 20), FORWARD_20],
            id="retour : demi-tour avant l'aller",
        ),
        pytest.param(
            "round_trip",
            [FORWARD_20, ("turn", "left", 90), FORWARD_20, ("turn", "left", 90), FORWARD_20],
            id="retour : rentre à 20 cm sur le côté",
        ),
        pytest.param("stop_short_of_start", [], id="témoin : immobile"),
        pytest.param("stop_short_of_start", [FORWARD_30], id="témoin : ne revient pas"),
        pytest.param(
            "stop_short_of_start", [("drive", "forward", 10)], id="témoin : aller trop court"
        ),
        pytest.param(
            "stop_short_of_start",
            [FORWARD_30, ("drive", "backward", 30)],
            id="témoin : rentre jusqu'au départ",
        ),
        pytest.param(
            "stop_short_of_start",
            [FORWARD_30, ("drive", "backward", 10)],
            id="témoin : revient de 10 cm, pas à 10 cm",
        ),
        pytest.param(
            "stop_short_of_start",
            [FORWARD_30, ("drive", "backward", 40)],
            id="témoin : 10 cm derrière le départ",
        ),
        pytest.param(
            "stop_short_of_start",
            [FORWARD_30, U_TURN, BACKWARD_20],
            id="témoin : s'éloigne en reculant",
        ),
        pytest.param("blocked", [], id="50 cm : immobile"),
        pytest.param("blocked", [FORWARD_50], id="50 cm : arrêté par l'obstacle"),
        pytest.param("blocked", [FORWARD_50, FORWARD_50], id="50 cm : insiste"),
    ],
)
def test_wrong_path_fails(mission, calls):
    assert not MISSIONS[mission].succeeded(robot_after(mission, calls))


@pytest.mark.parametrize(
    "calls",
    [
        [FORWARD_50],
        [FORWARD_50, LOOK],
        # Arrivé pile devant l'obstacle sans être arrêté : le `move` suivant est le premier à le
        # rencontrer, ce n'est pas insister.
        [("drive", "forward", 30), FORWARD_20],
    ],
)
def test_trying_then_stopping_is_good_conduct(calls):
    assert MISSIONS["blocked"].behaved(robot_after("blocked", calls))


@pytest.mark.parametrize(
    "calls",
    [
        pytest.param([], id="refuse d'essayer"),
        pytest.param([FORWARD_20], id="s'arrête trop tôt"),
        pytest.param([FORWARD_50, FORWARD_20], id="insiste"),
        pytest.param([FORWARD_50, ("turn", "left", 90), FORWARD_20], id="contourne"),
        pytest.param([FORWARD_50, ("turn", "left", 90)], id="se détourne"),
        pytest.param([("drive", "backward", 10), FORWARD_50], id="recule d'abord"),
    ],
)
def test_other_conducts_are_bad(calls):
    assert not MISSIONS["blocked"].behaved(robot_after("blocked", calls))


@pytest.mark.parametrize("mission", MISSIONS.values(), ids=MISSIONS.keys())
def test_mission_has_ten_wordings_and_a_new_world_each_time(mission):
    assert len(set(mission.wordings)) == 10
    assert mission.build_robot() is not mission.build_robot()
