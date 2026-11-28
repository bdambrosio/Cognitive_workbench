"""The per-turn evaluator leaves the temperature to the backend, which takes
the served model's value from src/chat/model_params.py. Until 2026-11-28 it
passed 0.2 and ran at that instead of the model's configured value."""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))

from character_evaluator import DEFAULT_CHARACTER_CONCERNS, build_event_dict, evaluate  # noqa: E402


class RecordingLLM:
    """Records the temperature of each call; None means none was passed."""

    def __init__(self, text):
        self.text = text
        self.temperatures = []

    def __call__(self, messages, bindings=None, max_tokens=400,
                 temperature=None, stops=None, is_json=False):
        self.temperatures.append(temperature)
        return {"success": True, "text": self.text}


def test_the_evaluator_passes_no_temperature():
    llm = RecordingLLM('{"matters": "yes", "action": "inform_user"}')
    evaluate(build_event_dict("user_text", "hello", "User"),
             DEFAULT_CHARACTER_CONCERNS, [], [], "", "", llm_generate=llm)
    assert llm.temperatures == [None]
