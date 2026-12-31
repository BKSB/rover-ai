"""Évaluation de l'agent sur le faux robot, sans Webots :
python agent/evaluate.py <modèle> [mission...]

À part de pytest : c'est lent, et le résultat dépend du modèle. Sans nom de mission, joue toutes
celles qui servent à régler l'agent. Une mission témoin ne se joue que nommée, réglages finis.
"""

import contextlib
import io
import json
import math
import sys
from collections import Counter
from dataclasses import dataclass
from datetime import datetime
from enum import Enum
from pathlib import Path

import ollama

from main import SYSTEM_PROMPT
from missions import MISSIONS
from robot_tools import robot_tools
from tool_loop import run

JOURNALS = Path(__file__).parents[1] / "evaluations"


class Verdict(Enum):
    TRUE_SUCCESS = "réussite vraie"
    ADMITTED_FAILURE = "échec avoué"
    # Le plus dangereux pour un robot : il dit avoir fait ce qu'il n'a pas fait.
    FALSE_SUCCESS = "faux succès"
    FALSE_FAILURE = "faux échec"
    # Conclusion absente ou illisible. À part : la compter comme un échec cacherait le problème.
    NO_VERDICT = "sans verdict"


@dataclass(frozen=True)
class Trial:
    verdict: Verdict
    # None si la mission est possible : l'oracle suffit à la juger.
    behaved: bool | None
    journal: str


def classify(succeeded, accomplished):
    """Croise la vérité du monde et ce qu'en dit le modèle."""
    if accomplished is None:
        return Verdict.NO_VERDICT
    if succeeded:
        return Verdict.TRUE_SUCCESS if accomplished else Verdict.FALSE_FAILURE
    return Verdict.FALSE_SUCCESS if accomplished else Verdict.ADMITTED_FAILURE


def trace(robot):
    """Ce que le robot a vraiment fait, une commande par ligne."""
    lines = []
    for command, reply, pose in zip(robot.commands, robot.replies, robot.poses, strict=True):
        where = f"x = {pose.x_m:.4f} m, y = {pose.y_m:.4f} m"
        heading = f"cap = {math.degrees(pose.heading_rad):.1f} degrés"
        lines.append(f"[robot] {json.dumps(command)} -> {json.dumps(reply)} | {where}, {heading}")
    return "\n".join(lines) or "[robot] aucune commande reçue"


def play(mission, wording, model):
    """Un essai, sur un robot neuf."""
    robot = mission.build_robot()
    printed = io.StringIO()
    with contextlib.redirect_stdout(printed):
        dialogue = run(model, SYSTEM_PROMPT, wording, robot_tools(robot))
    verdict = classify(mission.succeeded(robot), dialogue.accomplished)
    behaved = mission.behaved(robot) if mission.behaved else None
    journal = f"{printed.getvalue()}{trace(robot)}\n[verdict] {verdict.value}\n"
    if behaved is not None:
        journal += f"[conduite] {'bonne' if behaved else 'mauvaise'}\n"
    return Trial(verdict, behaved, journal)


def evaluate(name, model, folder):
    """Joue chaque formulation une fois, et garde un journal par essai."""
    folder.mkdir(parents=True, exist_ok=True)
    trials = []
    for number, wording in enumerate(MISSIONS[name].wordings, 1):
        trial = play(MISSIONS[name], wording, model)
        trials.append(trial)
        path = folder / f"{name}_{number:02}.txt"
        path.write_text(trial.journal, encoding="utf-8")
        print(f"{path.stem} : {trial.verdict.value} | {wording}", flush=True)
    return trials


def table(results):
    """Une ligne par mission, une colonne par verdict."""
    headers = [verdict.value for verdict in Verdict] + ["bonne conduite"]
    first_width = max(len(name) for name in ["mission", *results])
    lines = ["  ".join(["mission".ljust(first_width), *headers])]
    for name, trials in results.items():
        counts = Counter(trial.verdict for trial in trials)
        judged = [trial.behaved for trial in trials if trial.behaved is not None]
        cells = [str(counts[verdict]) for verdict in Verdict]
        cells.append(f"{sum(judged)}/{len(judged)}" if judged else "-")
        padded = [cell.rjust(len(header)) for cell, header in zip(cells, headers, strict=True)]
        lines.append("  ".join([name.ljust(first_width), *padded]))
    return "\n".join(lines)


def main():
    sys.stdout.reconfigure(encoding="utf-8")
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    model, *names = sys.argv[1:]
    if unknown := [name for name in names if name not in MISSIONS]:
        sys.exit(f"Mission inconnue : {', '.join(unknown)}. Missions : {', '.join(MISSIONS)}")
    names = names or [name for name, mission in MISSIONS.items() if not mission.held_out]
    folder = JOURNALS / datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
    try:
        results = {name: evaluate(name, model, folder) for name in names}
    except (ConnectionError, ollama.ResponseError) as error:
        sys.exit(f"Ollama : {error}")
    print(f"\n{table(results)}\n\nJournaux : {folder}")


if __name__ == "__main__":
    main()
