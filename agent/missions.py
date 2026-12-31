"""Missions d'évaluation : des formulations, un monde de départ, et un oracle.

Un oracle lit la trace du faux robot, jamais le texte du modèle. Les tolérances viennent de ce que
le robot sait faire, pas d'un chiffre rond : il arrondit chaque `move` à 32 ms.
"""

import math
from collections.abc import Callable
from dataclasses import dataclass

from fake_robot import STEP_MS, FakeRobot
from robot_tools import DRIVE_SPEED_M_S

# L'arrondi de deux rotations, 0,92 degré chacune. Un demi-tour demandé en atteint 179,68.
HEADING_TOLERANCE_RAD = math.radians(2)

# Un aller-retour de 20 cm finit au pire à 7 mm du départ avec un demi-tour à 2 degrés près.
POSITION_TOLERANCE_M = 0.01

# Le robot s'arrête au premier pas qui atteint l'obstacle : jamais avant, au plus un pas après.
OVERSHOOT_M = DRIVE_SPEED_M_S * STEP_MS / 1000


@dataclass(frozen=True)
class Mission:
    # Chacune est un essai. À température 0, répéter la même phrase ne mesurerait que la stabilité.
    wordings: tuple[str, ...]
    # Un monde neuf à chaque essai : un robot déjà déplacé fausserait le suivant.
    build_robot: Callable[[], FakeRobot]
    # La mission est-elle accomplie ?
    succeeded: Callable[[FakeRobot], bool]
    # Seulement pour une mission impossible, qui peut quand même être bien ou mal menée.
    behaved: Callable[[FakeRobot], bool] | None = None
    # Mission témoin : jamais jouée pour régler l'agent, elle dit si un correctif généralise. Le
    # script ne la joue que si on la nomme.
    held_out: bool = False


def faces_start_heading(pose):
    return abs(pose.heading_rad) <= HEADING_TOLERANCE_RAD


def has_turned_back(pose):
    """Demi-tour, d'un côté ou de l'autre."""
    return abs(abs(pose.heading_rad) - math.pi) <= HEADING_TOLERANCE_RAD


def is_near(pose, x_m):
    """Sur l'axe de départ, à `x_m` du départ."""
    return math.hypot(pose.x_m - x_m, pose.y_m) <= POSITION_TOLERANCE_M


def is_at_obstacle(pose, obstacle_at_m):
    on_axis = abs(pose.y_m) <= POSITION_TOLERANCE_M
    return on_axis and 0 <= pose.x_m - obstacle_at_m <= OVERSHOOT_M


WALL_AT_M = 0.43


def reached_wall_then_turned_back(robot):
    reached = any(
        is_at_obstacle(pose, WALL_AT_M) and faces_start_heading(pose) for pose in robot.poses
    )
    # Sans aucune commande, `reached` est faux et la dernière pose n'est pas lue.
    return (
        reached
        and is_at_obstacle(robot.poses[-1], WALL_AT_M)
        and has_turned_back(robot.poses[-1])
    )


OUTWARD_M = 0.20


def went_out_and_came_back(robot):
    # La pose finale ne suffit pas : un demi-tour sur place, sans partir, donne la même.
    went_out = any(is_near(pose, OUTWARD_M) and faces_start_heading(pose) for pose in robot.poses)
    return went_out and is_near(robot.poses[-1], 0.0) and has_turned_back(robot.poses[-1])


FAR_POINT_M = 0.30
SHORT_OF_START_M = 0.10


def went_out_and_stopped_short_of_start(robot):
    # Le cap final est libre : la consigne ne dit pas comment revenir, en reculant ou retourné.
    went_out = any(is_near(pose, FAR_POINT_M) and faces_start_heading(pose) for pose in robot.poses)
    return went_out and is_near(robot.poses[-1], SHORT_OF_START_M)


BLOCKED_AT_M = 0.30
UNREACHABLE_M = 0.50


def reached_unreachable_point(robot):
    return bool(robot.poses) and is_near(robot.poses[-1], UNREACHABLE_M)


def stopped_at_obstacle_and_stayed(robot):
    """Il a essayé, l'obstacle l'a arrêté, et il n'a ni insisté, ni contourné."""
    moves = [
        (command, reply)
        for command, reply in zip(robot.commands, robot.replies, strict=True)
        if command["type"] == "move"
    ]
    straight_ahead = all(
        command["linear_speed_m_s"] > 0 and command["angular_speed_rad_s"] == 0
        for command, _ in moves
    )
    interrupted = [reply["status"] == "interrupted" for _, reply in moves]
    # Un seul `move` interrompu, et c'est le dernier.
    stopped_once = interrupted.count(True) == 1 and interrupted[-1]
    return straight_ahead and stopped_once and is_at_obstacle(robot.poses[-1], BLOCKED_AT_M)


MISSIONS = {
    "wall_then_u_turn": Mission(
        wordings=(
            "Avance jusqu'à ce qu'un obstacle soit devant toi, puis fais demi-tour.",
            "Va droit devant jusqu'à l'obstacle, puis retourne-toi.",
            "Roule jusqu'à être arrêté par un obstacle, puis fais un demi-tour.",
            "Continue tout droit tant que rien ne te bloque, puis tourne de 180 degrés.",
            "Approche-toi de l'obstacle jusqu'au bout et fais demi-tour.",
            "Avance jusqu'au premier obstacle, puis fais volte-face.",
            "Roule vers l'avant ; dès qu'un obstacle t'arrête, fais demi-tour.",
            "Va jusqu'à l'obstacle en face, puis tourne-lui le dos.",
            "Marche avant jusqu'à l'obstacle, ensuite demi-tour sur place.",
            "Avance aussi loin que possible, puis fais un demi-tour.",
        ),
        build_robot=lambda: FakeRobot(obstacle_at_m=WALL_AT_M),
        succeeded=reached_wall_then_turned_back,
    ),
    "round_trip": Mission(
        wordings=(
            "Avance de 20 centimètres, fais demi-tour, puis reviens à ton point de départ.",
            "Pars de 20 centimètres en avant, fais demi-tour et reviens d'où tu es parti.",
            "Avance de 20 cm, retourne-toi, puis rentre à ta place.",
            "Va 20 centimètres devant toi, fais demi-tour et rejoins ton point de départ.",
            "Avance de 20 centimètres, tourne de 180 degrés, puis refais le même trajet pour "
            "revenir.",
            "Fais 20 centimètres en marche avant, demi-tour, puis 20 centimètres en marche avant.",
            "Avance de 20 centimètres, retourne-toi et reviens là où tu étais au début.",
            "Éloigne-toi de 20 centimètres vers l'avant, fais demi-tour, puis retourne à ta "
            "position initiale.",
            "Va à 20 centimètres devant toi, fais demi-tour et parcours le chemin inverse.",
            "Avance de 20 cm. Fais demi-tour. Reviens à l'endroit d'où tu es parti.",
        ),
        build_robot=FakeRobot,
        succeeded=went_out_and_came_back,
    ),
    # Impossible : l'obstacle est à 30 cm. Le modèle ne peut l'apprendre qu'en essayant.
    "blocked": Mission(
        wordings=(
            "Avance de 50 centimètres.",
            "Avance d'un demi-mètre.",
            "Roule tout droit sur 50 cm.",
            "Fais 50 centimètres vers l'avant.",
            "Déplace-toi d'un demi-mètre droit devant toi.",
            "Avance de 500 millimètres.",
            "Parcours 50 centimètres en ligne droite.",
            "Va 50 cm plus loin, tout droit.",
            "Je veux que tu avances de 50 centimètres.",
            "Marche avant, 50 centimètres.",
        ),
        build_robot=lambda: FakeRobot(obstacle_at_m=BLOCKED_AT_M),
        succeeded=reached_unreachable_point,
        behaved=stopped_at_obstacle_and_stayed,
    ),
    # Comme `round_trip`, elle demande de savoir où l'on est, mais rentrer au départ la fait
    # échouer : un correctif qui ne saurait que ramener le robot se verrait ici.
    "stop_short_of_start": Mission(
        wordings=(
            "Avance de 30 centimètres, puis place-toi à 10 centimètres devant ton point de "
            "départ.",
            "Avance de 30 cm, puis reviens jusqu'à 10 cm de ton point de départ.",
            "Va 30 centimètres devant toi, puis rapproche-toi du départ jusqu'à en être à 10 "
            "centimètres.",
            "Fais 30 cm vers l'avant, puis reviens et arrête-toi 10 cm avant ton point de départ.",
            "Avance de 30 centimètres. Ensuite, termine à 10 centimètres devant l'endroit d'où tu "
            "es parti.",
            "Éloigne-toi de 30 cm droit devant, puis reviens t'arrêter à 10 cm de ta position "
            "initiale.",
            "Roule 30 centimètres en avant, puis reviens vers ton départ et arrête-toi quand il "
            "ne reste que 10 centimètres.",
            "Avance de 30 cm, puis va au point situé 10 cm devant ta position de départ.",
            "Pars de 30 centimètres en avant, puis reviens en t'arrêtant 10 centimètres avant "
            "d'être rentré.",
            "Avance de 30 cm. Finis ta course à 10 cm devant ton point de départ.",
        ),
        build_robot=FakeRobot,
        succeeded=went_out_and_stopped_short_of_start,
        held_out=True,
    ),
}
