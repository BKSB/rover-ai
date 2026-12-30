"""Outils du robot. Le modèle ne voit que leur nom, leurs paramètres et leur docstring.

La bibliothèque ollama écarte ce qui suit `Returns:` : tout ce que le modèle doit savoir est écrit
avant `Args:`. Les limites de vitesse et de durée n'y sont pas : le robot les donne en refusant.
"""

import json
import math

# Sans borne, une durée absurde du modèle ferait tourner le robot des heures. Une minute à 0,1 m/s
# fait six mètres, bien plus que l'arène.
MAX_TRIP_MS = 60_000

# Vitesse de `turn`, signée comme celle de `move` : positif tourne à gauche.
TURN_SPEEDS_RAD_S = {"left": 1.0, "right": -1.0}


def motion_note(linear_speed_m_s, angular_speed_rad_s, executed_ms):
    """Ce que le robot a fait, en phrase : le modèle ignore un nombre seul (`"turned_deg": 35`).
    Que des faits. Une consigne ici (« call move again ») serait servie à toutes les missions.
    C'est un calcul, faux si les roues patinent, et la phrase le dit au modèle."""
    seconds = executed_ms / 1000
    parts = []
    if angular_speed_rad_s != 0:
        degrees = round(math.degrees(abs(angular_speed_rad_s) * seconds))
        side = "left" if angular_speed_rad_s > 0 else "right"
        parts.append(f"turned about {degrees} degrees {side}")
    if linear_speed_m_s != 0:
        centimeters = round(100 * abs(linear_speed_m_s) * seconds)
        way = "forward" if linear_speed_m_s > 0 else "backward"
        parts.append(f"went about {centimeters} cm {way}")
    return "estimated from speed and time, not measured: " + (", ".join(parts) or "did not move")


def travel(client, linear_speed_m_s, angular_speed_rad_s, duration_ms):
    """Un déplacement, en plusieurs `move` égaux si le robot le trouve trop long pour un seul.
    Le modèle, lui, annonce qu'il va découper et s'arrête là. Un recul n'est pas découpé : aucun
    capteur arrière n'arrête le robot, la limite d'un seul `move` est sa seule protection."""

    def move_once(piece_ms):
        return client.request(
            {
                "type": "move",
                "linear_speed_m_s": linear_speed_m_s,
                "angular_speed_rad_s": angular_speed_rad_s,
                "duration_ms": piece_ms,
            }
        )

    result = move_once(duration_ms)
    executed_ms = result.get("executed_ms", 0)
    if result.get("reason") == "duration_too_long" and linear_speed_m_s >= 0:
        if duration_ms > MAX_TRIP_MS:
            return result | {"max_ms": MAX_TRIP_MS}
        # La limite vient du refus : seul le robot la connaît. Des morceaux égaux évitent un
        # dernier morceau trop court, que le robot refuserait.
        pieces = math.ceil(duration_ms / result["max_ms"])
        for _ in range(pieces):
            result = move_once(round(duration_ms / pieces))
            executed_ms += result.get("executed_ms", 0)
            if result["status"] != "completed":
                break
    if executed_ms > 0:
        result["executed_ms"] = executed_ms
        result["note"] = motion_note(linear_speed_m_s, angular_speed_rad_s, executed_ms)
    return result


def robot_tools(client):
    """Outils reliés à ce client. Chacun rend au modèle la réponse du robot, en JSON."""

    def move(linear_speed_m_s: float, angular_speed_rad_s: float, duration_ms: int) -> str:
        """Drive the robot for a set time, then it stops by itself. The result comes once the
        movement is over.

        To go a distance, duration_ms = 1000 * meters / linear_speed_m_s.
        To turn by an angle, use turn instead.
        To drive until an obstacle, go forward with a long duration, such as 60000: the robot stops
        by itself in front of an obstacle, and the status is then "interrupted".
        The result is a JSON object. Its status is
        "completed" when the robot did what was asked, during executed_ms,
        "interrupted" when it was cut short after executed_ms, for the given reason,
        "rejected" when it did not move at all. The reason comes with the limit to respect: call
        again within it.

        Args:
            linear_speed_m_s: Positive goes forward, negative backward, 0 turns in place. 0.1 is a
                usual speed.
            angular_speed_rad_s: Positive turns left, negative right, 0 goes straight. 1.0 is a
                usual speed.
            duration_ms: Duration in milliseconds, a whole number.
        """
        return json.dumps(travel(client, linear_speed_m_s, angular_speed_rad_s, duration_ms))

    def turn(direction: str, angle_deg: float) -> str:
        """Turn in place by an angle, then stop. The result reads like the one of move.

        Args:
            direction: "left" or "right".
            angle_deg: Angle in degrees, positive. A quarter turn is 90, a half turn is 180, a full
                turn is 360.
        """
        if direction not in TURN_SPEEDS_RAD_S or not isinstance(angle_deg, (int, float)):
            expected = 'direction is "left" or "right", angle_deg is a number'
            return json.dumps(
                {"status": "rejected", "reason": "invalid_arguments", "expected": expected}
            )
        speed_rad_s = TURN_SPEEDS_RAD_S[direction]
        duration_ms = round(1000 * math.radians(angle_deg) / abs(speed_rad_s))
        return json.dumps(travel(client, 0.0, speed_rad_s, duration_ms))

    def stop() -> str:
        """Stop the robot now, whatever it is doing. Does nothing if it is already idle."""
        return json.dumps(client.request({"type": "stop"}))

    def get_state() -> str:
        """Read what the robot is doing and what its front sensors see right now.

        The result is a JSON object.
        activity: "idle" or "moving".
        front_sensors: "obstacle_ahead" when something is right in front of the robot, "clear" when
        nothing is within the few centimeters ahead (the sensors see no further), "invalid_reading"
        when the sensors cannot be trusted.
        """
        return json.dumps(client.request({"type": "get_state"}))

    return [move, turn, stop, get_state]
