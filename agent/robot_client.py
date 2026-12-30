"""Connexion au robot : une ligne JSON par demande, une par réponse. Ne connaît pas le modèle."""

import json
import socket
import uuid

ADDRESS = ("127.0.0.1", 4242)

# Un `move` dure au plus 4 s simulées, et Webots peut tourner moins vite que le temps réel.
# Trop court, on déclarerait perdu un robot qui roule encore.
REPLY_TIMEOUT_S = 10

# Le robot n'accepte qu'un client à la fois, et ferme aussitôt la connexion d'un second.
LOST_HINT = "Webots s'est-il arrêté, ou un autre client est-il déjà connecté ?"


class RobotError(Exception):
    """Le robot ne répond plus correctement : on ne sait pas ce qu'il a fait."""


class RobotClient:
    """Une seule demande à la fois. Après une RobotError, la connexion est fermée."""

    def __init__(self, address=ADDRESS):
        try:
            self._connection = socket.create_connection(address, timeout=REPLY_TIMEOUT_S)
        except OSError as error:
            raise RobotError(f"connexion impossible ({error}). Webots est-il lancé ?") from error
        self._replies = self._connection.makefile(encoding="utf-8")

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()

    def close(self):
        self._replies.close()
        self._connection.close()

    def request(self, command):
        """Envoie une instruction et renvoie le contenu de sa réponse : un résultat ou un état."""
        request_id = str(uuid.uuid4())
        line = json.dumps({"id": request_id, "command": command}, allow_nan=False)
        try:
            self._connection.sendall(line.encode() + b"\n")
            return self._content(self._replies.readline(), request_id)
        except TimeoutError as error:
            # Fermer empêche de prendre plus tard cette réponse en retard pour la suivante.
            self.close()
            raise RobotError(f"aucune réponse en {REPLY_TIMEOUT_S} s à {line}") from error
        except OSError as error:
            self.close()
            raise RobotError(f"connexion perdue ({error}). {LOST_HINT}") from error
        except RobotError:
            self.close()
            raise

    @staticmethod
    def _content(line, request_id):
        # Sans saut de ligne final, la réponse est vide ou coupée en deux.
        if not line.endswith("\n"):
            raise RobotError(f"connexion fermée par le robot. {LOST_HINT}")
        # Une seule demande est en cours : un autre identifiant est `null` (demande illisible) ou
        # un bug. Rendre cette ligne attribuerait au modèle le résultat d'une autre action, et
        # l'ignorer ferait attendre une réponse qui ne viendra pas.
        reply = json.loads(line)
        if reply.pop("id") != request_id:
            raise RobotError(f"réponse à une autre demande que {request_id} : {line.rstrip()}")
        # L'identifiant a fini de servir : seul ce client le crée et le vérifie. Il ne reste que
        # `outcome` ou `state`, un nom qui n'apprend rien à celui qui a envoyé la demande.
        [content] = reply.values()
        return content
