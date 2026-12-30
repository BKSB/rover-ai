"""Boucle d'appel d'outils, sans robot : python agent/tool_loop.py <modèle> "<consigne>"."""

import inspect
import json
import sys
import time

import ollama

# Un tour est un appel au modèle. Au-delà, il tourne en rond.
MAX_TURNS = 5

# À 0, le modèle prend toujours le mot le plus probable. Deux lancements se ressemblent alors
# beaucoup, sans être toujours identiques : qwen3:8b varie encore un peu.
TEMPERATURE = 0

# Le rôle et les règles générales. Le sens de chaque valeur reste dans la docstring de l'outil.
# Langue imposée : libre de la deviner, le modèle répond en espagnol à « Avance de 20 cm. ».
SYSTEM_PROMPT = (
    "You are the pilot of a small wheeled robot. "
    "Your tools are your only way to sense and to act: never claim to have seen or done anything "
    "without them. If no tool can do what is asked, say so. "
    "Always reply in French."
)


# Le modèle lit cette docstring, sauf ce qui suivrait `Returns:` : la bibliothèque l'écarte.
def get_state() -> str:
    """Read what the robot is doing and what its front sensors see right now.

    The result is a JSON object.
    activity: "idle" or "moving".
    front_sensors: "obstacle_ahead" when something is right in front of the robot, "clear" when
    nothing is within the few centimeters ahead (the sensors see no further), "invalid_reading"
    when the sensors cannot be trusted.
    """
    # Valeur factice. Un modèle qui n'appelle pas l'outil dirait plutôt que la voie est libre.
    return json.dumps({"activity": "idle", "front_sensors": "obstacle_ahead"})


TOOLS = {tool.__name__: tool for tool in [get_state]}


def run_tool(name, arguments):
    """Résultat de l'outil, ou erreur que le modèle peut lire pour se corriger."""
    if name not in TOOLS:
        return json.dumps({"error": f"unknown tool: {name}", "available_tools": list(TOOLS)})
    tool = TOOLS[name]
    try:
        # Vérifié avant l'appel : une TypeError venue de l'outil lui-même reste un bug visible.
        inspect.signature(tool).bind(**arguments)
    except TypeError as error:
        return json.dumps({"error": f"invalid arguments for {name}: {error}"})
    return tool(**arguments)


def show(message):
    """Affiche un message de l'historique, tel que le modèle le voit."""
    if message.thinking:
        print(f"[raisonnement] {message.thinking.strip()}", flush=True)
    for call in message.tool_calls or []:
        arguments = json.dumps(dict(call.function.arguments), ensure_ascii=False)
        print(f"[appel demandé] {call.function.name}({arguments})", flush=True)
    if message.role == "system":
        print(f"[système] {message.content}", flush=True)
    elif message.role == "user":
        print(f"[consigne] {message.content}", flush=True)
    elif message.role == "tool":
        print(f"[résultat rendu] {message.tool_name} -> {message.content}", flush=True)
    elif message.content or not message.tool_calls:
        print(f"[réponse] {message.content or '(vide)'}", flush=True)


def show_duration(response):
    """Affiche la durée d'un tour, mesurée par Ollama en nanosecondes."""
    # Le chargement est à part : il ne compte qu'au premier appel, et fausserait la comparaison.
    load_s = response.load_duration / 1e9
    answer_s = response.total_duration / 1e9 - load_s
    print(
        f"[durée] {answer_s:.2f} s, {response.eval_count} tokens (chargement : {load_s:.2f} s)",
        flush=True,
    )


def run(model, instruction):
    """Dialogue jusqu'à une réponse en texte. Renvoie False si MAX_TURNS n'y a pas suffi."""
    start = time.perf_counter()
    messages = []

    def add(message):
        messages.append(message)
        show(message)

    add(ollama.Message(role="system", content=SYSTEM_PROMPT))
    add(ollama.Message(role="user", content=instruction))
    for turn in range(1, MAX_TURNS + 1):
        response = ollama.chat(
            model=model,
            messages=messages,
            tools=list(TOOLS.values()),
            options={"temperature": TEMPERATURE},
        )
        reply = response.message
        add(reply)
        show_duration(response)
        if not reply.tool_calls:
            print(f"[total] {time.perf_counter() - start:.2f} s, tours : {turn}", flush=True)
            return True
        for call in reply.tool_calls:
            result = run_tool(call.function.name, call.function.arguments)
            add(ollama.Message(role="tool", tool_name=call.function.name, content=result))
    print(f"[arrêt] toujours pas de réponse après {MAX_TURNS} tours", flush=True)
    return False


if __name__ == "__main__":
    # Sans cela, un emoji du modèle fait planter le script quand la sortie va dans un fichier.
    sys.stdout.reconfigure(encoding="utf-8")
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    model, instruction = sys.argv[1:]
    print(f"[modèle] {model}")
    try:
        answered = run(model, instruction)
    except (ConnectionError, ollama.ResponseError) as error:
        sys.exit(f"Ollama : {error}")
    sys.exit(0 if answered else 1)
