"""Faux robot en mémoire : le même `request` que RobotClient, sans Webots, ni réseau, ni attente.

Ses règles sont recopiées du Rust. `contract/replies.jsonl`, rejoué par les tests des deux langages,
dit quand elles divergent. Ni patinage, ni bruit des capteurs, ni limite de vitesse.
"""

import math
from typing import NamedTuple

STEP_MS = 32
MAX_MOVE_MS = 4000

# Écart entre le cap et le mur au-delà duquel les capteurs avant ne le voient plus. Mesuré dans
# Webots : vu à 37 degrés, plus à 46.
MAX_SIGHT_ANGLE_RAD = math.radians(41)

# Très en dessous d'un pas (3,2 mm à 0,1 m/s) : n'absorbe que l'arrondi de la somme des pas.
POSITION_TOLERANCE_M = 1e-9


class Pose(NamedTuple):
    x_m: float
    y_m: float
    heading_rad: float


class FakeRobot:
    """Part de l'origine, face aux x positifs. Un `move` est fini quand sa réponse arrive.

    `obstacle_at_m` : distance parcourue droit devant quand les capteurs voient le mur, et non celle
    du mur lui-même, qui est quelques centimètres plus loin.
    """

    def __init__(self, obstacle_at_m=math.inf):
        self.x_m = 0.0
        self.y_m = 0.0
        # Positif à gauche, comme dans le Rust. Pas ramené à un tour : après un tour complet, le
        # robot ressemblerait à un robot qui n'a pas bougé.
        self.heading_rad = 0.0
        # La trace : chaque commande reçue, refusées comprises, sa réponse, et la pose ensuite.
        self.commands = []
        self.replies = []
        self.poses = []
        self._obstacle_at_m = obstacle_at_m

    def request(self, command):
        self.commands.append(command)
        reply = self._reply(command)
        # Une copie : l'appelant complète la réponse qu'il reçoit.
        self.replies.append(dict(reply))
        self.poses.append(Pose(self.x_m, self.y_m, self.heading_rad))
        return reply

    def _reply(self, command):
        if command["type"] == "move":
            return self._move(
                command["linear_speed_m_s"], command["angular_speed_rad_s"], command["duration_ms"]
            )
        if command["type"] == "get_state":
            seen = "obstacle_ahead" if self._sees_obstacle() else "clear"
            return {"activity": "idle", "front_sensors": seen}
        raise ValueError(f"commande que le faux robot ne simule pas : {command}")

    def _move(self, linear_speed_m_s, angular_speed_rad_s, duration_ms):
        if duration_ms < STEP_MS:
            return {"status": "rejected", "reason": "duration_too_short", "min_ms": STEP_MS}
        if duration_ms > MAX_MOVE_MS:
            return {"status": "rejected", "reason": "duration_too_long", "max_ms": MAX_MOVE_MS}
        # Au pas le plus proche, une moitié vers le haut. `round` donnerait 62 pour 62,5 pas.
        steps = (duration_ms + STEP_MS // 2) // STEP_MS
        step_s = STEP_MS / 1000
        for step in range(steps):
            # Seule la marche avant est arrêtée : le robot peut tourner ou reculer face au mur.
            if linear_speed_m_s > 0 and self._sees_obstacle():
                return {
                    "status": "interrupted",
                    "reason": "obstacle_ahead",
                    "executed_ms": step * STEP_MS,
                }
            self.x_m += linear_speed_m_s * math.cos(self.heading_rad) * step_s
            self.y_m += linear_speed_m_s * math.sin(self.heading_rad) * step_s
            self.heading_rad += angular_speed_rad_s * step_s
        return {"status": "completed", "executed_ms": steps * STEP_MS}

    def _sees_obstacle(self):
        facing_wall = math.cos(self.heading_rad) > math.cos(MAX_SIGHT_ANGLE_RAD)
        return facing_wall and self.x_m > self._obstacle_at_m - POSITION_TOLERANCE_M
