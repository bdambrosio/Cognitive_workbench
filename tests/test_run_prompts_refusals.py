"""run-prompts reaches only `main` and the hosted models named under
measure/models/. It has no URL argument, so that it cannot be used as a
general POST tool. Both refusals must happen before any request is made.
"""
import importlib.util
import os
import sys

_SRC = os.path.join(os.path.dirname(__file__), '..', 'src')
sys.path.insert(0, _SRC)

_spec = importlib.util.spec_from_file_location(
    'run_prompts_tool', os.path.join(_SRC, 'tools', 'run-prompts', 'tool.py'))
tool = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(tool)


class _NoCalls:
    """A backend on which any use fails the test."""

    def __getattr__(self, name):
        raise AssertionError(f"backend.{name} was used")


def test_a_url_is_not_accepted_as_a_model():
    result = tool.react_invoke(
        {"prompts": ["hi"], "model": "http://example.com:8000"},
        backend=_NoCalls())
    assert result["status"] == "error"


def test_a_url_argument_is_refused():
    result = tool.react_invoke(
        {"prompts": ["hi"], "base_url": "http://example.com:8000"},
        backend=_NoCalls())
    assert result["status"] == "error"


def test_a_hosted_model_is_refused_when_the_allowance_is_spent(tmp_path, monkeypatch):
    """With no allowance left, no request is made: the backend's chat()
    must not be reached."""
    from utils import prompt_allowance
    monkeypatch.setattr(prompt_allowance, '_PATH', tmp_path / 'allowance.json')
    prompt_allowance.set_remaining(1)
    monkeypatch.setenv('FIREWORKS_API_KEY', 'not-a-real-key')
    sent = []
    monkeypatch.setattr(tool._ChatBackend, 'chat',
                        lambda self, *a, **k: sent.append(a) or 'x')
    turn = tool.backend_from_llm_config({'server': 'local', 'model': 'm'})
    result = tool.react_invoke(
        {"prompts": ["a", "b"], "model": "fw_glm53flash_low"}, backend=turn)
    assert result["status"] == "error"
    assert sent == []
    assert prompt_allowance.remaining() == 1
