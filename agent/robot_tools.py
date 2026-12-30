"""Outils du robot. Le modèle ne voit que leur nom, leurs paramètres et leur docstring.

La bibliothèque ollama écarte ce qui suit `Returns:` : tout ce que le modèle doit savoir est écrit
avant `Args:`. Les limites de vitesse et de durée n'y sont pas : le robot les donne en refusant.
"""


def robot_tools(client):
    """Outils reliés à ce client. Chacun rend la ligne JSON du robot telle quelle."""

    def move(linear_speed_m_s: float, angular_speed_rad_s: float, duration_ms: int) -> str:
        """Drive the robot for a set time, then it stops by itself. The result comes once the
        movement is over.

        To go a distance, duration_ms = 1000 * meters / linear_speed_m_s.
        To turn by an angle, duration_ms = 1000 * radians / angular_speed_rad_s. At 1.0 rad/s, a
        quarter turn (1.57 radians) takes 1570 ms and a half turn (3.14 radians) takes 3140 ms.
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
        return client.request(
            {
                "type": "move",
                "linear_speed_m_s": linear_speed_m_s,
                "angular_speed_rad_s": angular_speed_rad_s,
                "duration_ms": duration_ms,
            }
        )

    def stop() -> str:
        """Stop the robot now, whatever it is doing. Does nothing if it is already idle."""
        return client.request({"type": "stop"})

    def get_state() -> str:
        """Read what the robot is doing and what its front sensors see right now.

        The result is a JSON object.
        activity: "idle" or "moving".
        front_sensors: "obstacle_ahead" when something is right in front of the robot, "clear" when
        nothing is within the few centimeters ahead (the sensors see no further), "invalid_reading"
        when the sensors cannot be trusted.
        """
        return client.request({"type": "get_state"})

    return [move, stop, get_state]
