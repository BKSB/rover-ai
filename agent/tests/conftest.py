"""Un modèle préparé à la place d'Ollama, pour tester la boucle et l'évaluation sans modèle."""

import json

import ollama
import pytest

import tool_loop


class ScriptedModel:
    """Rend les réponses préparées, dans l'ordre, et retient les demandes reçues."""

    def __init__(self):
        self.replies = []
        self.requests = []

    def chat(self, **request):
        # Une copie : la boucle continue d'allonger la même liste de messages.
        self.requests.append(request | {"messages": list(request["messages"])})
        return self.replies.pop(0)

    def says(self, content, done_reason="stop"):
        message = ollama.Message(role="assistant", content=content)
        self._reply(message, done_reason)

    def calls(self, *calls):
        """Chaque appel : (nom de l'outil, arguments)."""
        tool_calls = [
            {"function": {"name": name, "arguments": arguments}} for name, arguments in calls
        ]
        self._reply(ollama.Message(role="assistant", tool_calls=tool_calls), "stop")

    def concludes(self, answer, accomplished):
        self.says(answer)
        self.says(json.dumps({"mission_accomplished": accomplished}))

    def _reply(self, message, done_reason):
        durations = {"total_duration": 0, "load_duration": 0, "eval_count": 0}
        self.replies.append(
            ollama.ChatResponse(message=message, done_reason=done_reason, **durations)
        )


@pytest.fixture
def scripted_model(monkeypatch):
    model = ScriptedModel()
    monkeypatch.setattr(tool_loop.ollama, "chat", model.chat)
    return model
