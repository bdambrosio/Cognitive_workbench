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
