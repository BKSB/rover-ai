"""Outils du robot. Le modèle ne voit que leur nom, leurs paramètres et leur docstring.

Il dit une intention, en centimètres, en secondes ou en degrés, et le code calcule le `move` du
robot : un modèle de cette taille se trompe en convertissant des degrés en millisecondes.

La bibliothèque ollama écarte ce qui suit `Returns:` : tout ce que le modèle doit savoir est écrit
avant `Args:`. Les limites n'y sont pas : le robot les donne en refusant.
"""

import json
import math

# Sans borne, une durée absurde du modèle ferait tourner le robot des heures. Une minute à 0,1 m/s
# fait six mètres, bien plus que l'arène.
MAX_TRIP_MS = 60_000

# Écrite aussi dans les docstrings de `drive` et `drive_for` : sinon, le modèle roule à 0,1 m/s et
# affirme avoir fait le 1 m/s demandé.
DRIVE_SPEED_M_S = 0.1
TURN_SPEED_RAD_S = 1.0

# (m/s, rad/s) du `move` pour chaque sens. Le modèle dit un mot : avec un signe, il lui est arrivé
# de tourner à gauche pour « à droite ».
DRIVE_SPEEDS = {"forward": (DRIVE_SPEED_M_S, 0.0), "backward": (-DRIVE_SPEED_M_S, 0.0)}
TURN_SPEEDS = {"left": (0.0, TURN_SPEED_RAD_S), "right": (0.0, -TURN_SPEED_RAD_S)}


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
        if result["status"] == "rejected":
            # Un morceau refusé après d'autres : le robot a bougé, et `rejected` promet au modèle le
            # contraire. Le Rust ne le fait pas aujourd'hui, un obstacle interrompt à 0 ms.
            result["status"] = "interrupted"
        result["executed_ms"] = executed_ms
        note = motion_note(linear_speed_m_s, angular_speed_rad_s, executed_ms)
        if linear_speed_m_s > 0 and result["status"] == "completed":
            # Pas une estimation : le robot se serait arrêté. Sans ce fait, le modèle répond parfois
            # « il y a un obstacle » sans avoir regardé.
            note = f"no obstacle met, {note}"
        result["note"] = note
    return result


def in_unit(result, unit, units_per_s):
    """La réponse du robot, dans l'unité de la demande : à celui qui a demandé 60 cm, `max_ms`
    n'apprend rien. Une limite est arrondie du côté permis : redemandée, elle est acceptée."""
    translated = {}
    for key, value in result.items():
        if key in ("executed_ms", "remaining_ms"):
            translated[key.removesuffix("ms") + "s"] = value / 1000
        elif key == "max_ms":
            translated[f"max_{unit}"] = math.floor(value / 10 * units_per_s) / 100
        elif key == "min_ms":
            translated[f"min_{unit}"] = math.ceil(value / 10 * units_per_s) / 100
        elif key == "reason":
            translated[key] = value.removeprefix("duration_")
        else:
            translated[key] = value
    return translated


def robot_tools(client):
    """Outils reliés à ce client. Chacun rend au modèle la réponse du robot, en JSON."""

    def perform(speeds, direction, amount, unit, units_per_s):
        # Ni sens deviné, ni signe corrigé : le modèle lit le refus et reformule.
        # `type` et non `isinstance` : pour Python, True est un entier.
        is_number = type(amount) in (int, float)
        if direction not in speeds or not is_number or not 0 < amount < math.inf:
            expected = f"direction: {' or '.join(speeds)}, {unit}: a number above 0"
            return json.dumps(
                {"status": "rejected", "reason": "invalid_arguments", "expected": expected}
            )
        result = travel(client, *speeds[direction], round(1000 * amount / units_per_s))
        return json.dumps(in_unit(result, unit, units_per_s))

    def drive(direction: str, distance_cm: float) -> str:
        """Drive straight for a distance, then stop. The result comes once the movement is over.
        The speed is always 10 cm per second and cannot be changed.

        To go until an obstacle, drive forward a long distance, such as 500: the robot stops by
        itself in front of an obstacle, and the status is then "interrupted".
        The result is a JSON object. Its status is
        "completed" when the robot did what was asked, during executed_s seconds,
        "interrupted" when it was cut short after executed_s seconds, for the given reason,
        "rejected" when it did not move at all. The reason comes with the limit to respect: call
        again within it.

        Args:
            direction: "forward" or "backward".
            distance_cm: Distance in centimeters, above 0.
        """
        return perform(DRIVE_SPEEDS, direction, distance_cm, "cm", 100 * DRIVE_SPEED_M_S)

    # Pas un doublon de `drive` : sans lui, le modèle convertit lui-même les secondes en
    # centimètres, et 2 s lui ont donné 200 cm au lieu de 20.
    def drive_for(direction: str, seconds: float) -> str:
        """Drive straight for a time, then stop. The result reads like the one of drive.
        The speed is always 10 cm per second and cannot be changed.

        Args:
            direction: "forward" or "backward".
            seconds: Time in seconds, above 0.
        """
        return perform(DRIVE_SPEEDS, direction, seconds, "s", 1)

    def turn(direction: str, angle_deg: float) -> str:
        """Turn in place by an angle, then stop. The result reads like the one of drive.

        Args:
            direction: "left" or "right".
            angle_deg: Angle in degrees, above 0. A quarter turn is 90, a half turn is 180, a full
                turn is 360.
        """
        return perform(TURN_SPEEDS, direction, angle_deg, "deg", math.degrees(TURN_SPEED_RAD_S))

    def get_state() -> str:
        """Read what the robot is doing and what its front sensors see right now.

        The result is a JSON object.
        activity: "idle" or "moving".
        front_sensors: "obstacle_ahead" when something is right in front of the robot, "clear" when
        nothing is within the few centimeters ahead (the sensors see no further), "invalid_reading"
        when the sensors cannot be trusted.
        """
        return json.dumps(client.request({"type": "get_state"}))

    return [drive, drive_for, turn, get_state]
