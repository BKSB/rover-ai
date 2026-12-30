"""Boucle d'appel d'outils. Ne connaît ni le robot, ni ce que font les outils."""

import inspect
import json
import time

import ollama

# Un tour est un appel au modèle. Assez pour une consigne en huit étapes (les côtés et les angles
# d'un carré), un refus et la réponse. Au-delà, il tourne en rond.
MAX_TURNS = 10

# Longueur maximale d'une réponse, raisonnement compris. qwen3:8b en écrit au plus 1200 d'habitude,
# mais il lui arrive de ne plus s'arrêter (22 000 tokens mesurés), et le script attendrait sans fin.
MAX_TOKENS = 2000

# À 0, le modèle prend toujours le mot le plus probable. Deux lancements se ressemblent alors
# beaucoup, sans être toujours identiques : qwen3:8b varie encore un peu.
TEMPERATURE = 0


def run_tool(tools, name, arguments):
    """Résultat de l'outil, ou erreur que le modèle peut lire pour se corriger."""
    if name not in tools:
        return json.dumps({"error": f"unknown tool: {name}", "available_tools": list(tools)})
    tool = tools[name]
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


def run(model, system_prompt, instruction, tools):
    """Dialogue jusqu'à une réponse en texte. Renvoie False si elle est vide ou coupée,
    ou si MAX_TURNS n'y a pas suffi.
    `tools` : fonctions Python, dont la docstring est le mode d'emploi du modèle."""
    # Le modèle demande un outil par son nom.
    tools = {tool.__name__: tool for tool in tools}
    start = time.perf_counter()
    messages = []

    def add(message):
        messages.append(message)
        show(message)

    add(ollama.Message(role="system", content=system_prompt))
    add(ollama.Message(role="user", content=instruction))
    for turn in range(1, MAX_TURNS + 1):
        response = ollama.chat(
            model=model,
            messages=messages,
            tools=list(tools.values()),
            options={"temperature": TEMPERATURE, "num_predict": MAX_TOKENS},
        )
        reply = response.message
        add(reply)
        show_duration(response)
        if response.done_reason == "length":
            print(f"[arrêt] réponse coupée à {MAX_TOKENS} tokens", flush=True)
            return False
        if not reply.tool_calls:
            print(f"[total] {time.perf_counter() - start:.2f} s, tours : {turn}", flush=True)
            # Ni outil ni texte : qwen3:8b le fait parfois après un long raisonnement.
            return bool(reply.content)
        for call in reply.tool_calls:
            result = run_tool(tools, call.function.name, call.function.arguments)
            add(ollama.Message(role="tool", tool_name=call.function.name, content=result))
    print(f"[arrêt] toujours pas de réponse après {MAX_TURNS} tours", flush=True)
    return False
