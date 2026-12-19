"""run-prompts reaches only `main` and the models named under measure/models/.

The refusal must happen before any request is made: the tool has no URL
argument so that it cannot be used as a general POST tool.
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
    assert "unknown model" in result["text"]


def test_a_path_outside_the_model_folder_is_not_accepted():
    result = tool.react_invoke(
        {"prompts": ["hi"], "model": "../../scenarios/jill-chat"},
        backend=_NoCalls())
    assert result["status"] == "error"
    assert "unknown model" in result["text"]
