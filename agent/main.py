"""Agent du robot, simulation Webots lancée : python agent/main.py <modèle> "<consigne>"."""

import sys

import ollama

from robot_client import RobotClient, RobotError
from robot_tools import robot_tools
from tool_loop import run

# Le rôle et les règles générales. Le mode d'emploi de chaque outil est dans sa docstring.
# Langue imposée : libre de la deviner, le modèle répond en espagnol à « Avance de 20 cm. ».
SYSTEM_PROMPT = (
    "You are the pilot of a small wheeled robot. "
    "Your tools are your only way to sense and to act. "
    "If no tool can do what is asked, do not try: say that you cannot do it. "
    "In your answer, report only what the tool results confirm. An action that was interrupted or "
    "rejected is not done: say so, and say why. "
    "Always reply in French."
)


def main():
    # Sans cela, un emoji du modèle fait planter le script quand la sortie va dans un fichier.
    sys.stdout.reconfigure(encoding="utf-8")
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    model, instruction = sys.argv[1:]
    print(f"[modèle] {model}")
    try:
        with RobotClient() as client:
            dialogue = run(model, SYSTEM_PROMPT, instruction, robot_tools(client))
    except RobotError as error:
        sys.exit(f"Robot : {error}")
    except (ConnectionError, ollama.ResponseError) as error:
        sys.exit(f"Ollama : {error}")
    sys.exit(0 if dialogue.answer else 1)


if __name__ == "__main__":
    main()
