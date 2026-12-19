"""run-prompts sends prompts only to the local servers it names.

Both refusals must happen before any request is made: the tool exists
without a URL argument so that prompts cannot leave the machine.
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
    """A backend on which any model call fails the test."""
    is_cloud = False

    def __getattr__(self, name):
        raise AssertionError(f"backend.{name} was used")


def test_a_url_is_not_accepted_as_a_backend():
    result = tool.react_invoke(
        {"prompts": ["hi"], "backend": "http://example.com:8000"},
        backend=_NoCalls())
    assert result["status"] == "error"
    assert "unknown backend" in result["text"]


def test_a_hosted_turn_backend_is_refused():
    hosted = _NoCalls()
    hosted.is_cloud = True
    result = tool.react_invoke({"prompts": ["hi"]}, backend=hosted)
    assert result["status"] == "error"
    assert "local servers only" in result["text"]
