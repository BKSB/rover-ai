"""Client de test : python scripts/test_client.py <scénario de 1 à 6>, simulation Webots lancée."""

import json
import os
import signal
import socket
import sys
import time


def move(id, duration_ms):
    # Cercle de 5 cm de rayon : les scénarios s'enchaînent sans jamais atteindre un mur.
    command = {"type": "move", "linear_speed_m_s": 0.04, "angular_speed_rad_s": 0.8, "duration_ms": duration_ms}
    return json.dumps({"id": id, "command": command}, allow_nan=False)


def get_state(id):
    return json.dumps({"id": id, "command": {"type": "get_state"}})


STOP = json.dumps({"id": "2", "command": {"type": "stop"}})
KILL = "(le script se tue)"
SCENARIOS = {
    "1": [move("1", 2000)],
    "2": [move("1", 2000), move("2", 1000)],
    "3": [move("1", 4000), STOP],
    "4": ["avance", STOP],
    "5": [move("1", 4000), KILL],
    # Au repos, pendant un déplacement, puis de nouveau au repos.
    "6": [get_state("1"), move("2", 1500), get_state("3"), get_state("4")],
}

lines = SCENARIOS[sys.argv[1]]
with socket.create_connection(("127.0.0.1", 4242), timeout=10) as connection:
    replies = connection.makefile(encoding="utf-8")
    for line in lines:
        print("->", line, flush=True)
        if line == KILL:
            os.kill(os.getpid(), signal.SIGTERM)
        connection.sendall(line.encode() + b"\n")
        time.sleep(1)
    # Chaque ligne envoyée reçoit exactement une réponse.
    for _ in lines:
        print("<-", replies.readline().rstrip() or "connexion fermée par le robot")
