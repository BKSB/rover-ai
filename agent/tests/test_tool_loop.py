"""Tests de la boucle avec un modèle préparé, et un outil qui n'a rien à voir avec un robot."""

import pytest

from tool_loop import MAX_TURNS, run


def add(a: int, b: int) -> str:
    """Add two numbers."""
    return str(a + b)


def play():
    return run("modèle", "système", "consigne", [add])


def test_dialogue_has_history_answer_and_conclusion(scripted_model):
    scripted_model.calls(("add", {"a": 2, "b": 3}))
    scripted_model.concludes("Cela fait 5.", accomplished=True)
    dialogue = play()
    assert (dialogue.answer, dialogue.accomplished) == ("Cela fait 5.", True)
    assert [message.role for message in dialogue.messages] == [
        "system",
        "user",
        "assistant",
        "tool",
        "assistant",
    ]
    assert dialogue.messages[3].content == "5"


def test_conclusion_is_asked_apart_from_tools(scripted_model):
    # Ollama ne documente pas `format` et `tools` dans la même demande.
    scripted_model.calls(("add", {"a": 2, "b": 3}))
    scripted_model.concludes("Cela fait 5.", accomplished=False)
    assert play().accomplished is False
    asked = [("tools" in request, "format" in request) for request in scripted_model.requests]
    assert asked == [(True, False), (True, False), (False, True)]


def test_conclusion_reads_the_request_and_the_results_but_not_the_answer(scripted_model):
    scripted_model.calls(("add", {"a": 2, "b": 3}), ("add", {"a": 1, "b": 1}))
    scripted_model.concludes("J'ai réussi.", accomplished=False)
    play()
    [asked] = scripted_model.requests[-1]["messages"]
    assert "consigne" in asked.content
    assert "add -> 5\nadd -> 2" in asked.content
    # Sa propre affirmation l'emporterait sur les résultats.
    assert "J'ai réussi." not in asked.content


def test_conclusion_says_when_no_tool_was_called(scripted_model):
    scripted_model.concludes("Je ne peux pas.", accomplished=False)
    play()
    [asked] = scripted_model.requests[-1]["messages"]
    assert "no tool was called" in asked.content


@pytest.mark.parametrize(
    "conclusion",
    ["", "oui", "{}", "[]", "true", '{"mission_accomplished": "true"}', '{"mission_accomp'],
)
def test_unreadable_conclusion_is_none_and_answer_is_kept(scripted_model, conclusion):
    scripted_model.says("C'est fait.")
    scripted_model.says(conclusion)
    dialogue = play()
    assert (dialogue.answer, dialogue.accomplished) == ("C'est fait.", None)


@pytest.mark.parametrize(("content", "done_reason"), [("", "stop"), ("J'ai avancé de", "length")])
def test_empty_or_truncated_answer_is_no_answer(scripted_model, content, done_reason):
    scripted_model.says(content, done_reason)
    dialogue = play()
    assert (dialogue.answer, dialogue.accomplished) == (None, None)


def test_model_that_never_answers_is_stopped(scripted_model):
    for _ in range(MAX_TURNS):
        scripted_model.calls(("add", {"a": 1, "b": 1}))
    dialogue = play()
    assert (dialogue.answer, dialogue.accomplished) == (None, None)
    assert len(scripted_model.requests) == MAX_TURNS
