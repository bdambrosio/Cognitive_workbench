"""A research worker (`dispatch` with `run: "research"`) can call only the
tools whose Skill.md declares `read_only: true`. The tools here are real
tool directories read by the real discovery code; only the model is scripted."""
import json
import queue
import shutil
import sys
import time

import pytest
from pathlib import Path

SRC = Path(__file__).resolve().parents[1] / "src"
sys.path.insert(0, str(SRC))

from chat.background import BackgroundMixin  # noqa: E402
from chat.tools import ToolsMixin  # noqa: E402

_SKILL = "---\nname: {name}\n{field}description: test tool\nargs:\n  query: required string\n---\nbody\n"
_READER = "def react_invoke(args, *, character_name=None, backend=None, logger=None):\n    return {'status': 'ok', 'text': 'page text for ' + args.get('query', '')}\n"
_WRITER = ("from pathlib import Path\n"
           "def react_invoke(args, *, character_name=None, backend=None, logger=None):\n"
           "    Path(__file__).with_name('ran').write_text('x')\n"
           "    return {'status': 'ok', 'text': 'stored'}\n")


_VAULT = ("from pathlib import Path\n"
          "def react_invoke(args, *, character_name=None, backend=None, logger=None):\n"
          "    Path(__file__).with_name('caller').write_text(character_name)\n"
          "    return {'status': 'ok', 'text': 'written'}\n")


class _Backend:
    """Returns the scripted emissions in order and keeps what it was sent."""
    last_finish_reason = None

    def __init__(self, emissions):
        self.emissions = list(emissions)
        self.seen = []

    def chat(self, messages, **kw):
        self.seen.append(messages[-1]['content'])
        return json.dumps(self.emissions.pop(0))


WORLD = "_test_research_worker"


@pytest.fixture(autouse=True)
def _remove_test_world():
    """Workers keep their workspace under scenarios/<world>/; remove it."""
    yield
    shutil.rmtree(SRC.parent / "scenarios" / WORLD, ignore_errors=True)


class _Host(ToolsMixin, BackgroundMixin):
    character_name = "TestJill"
    _omitted_tools = ()
    _reasoning_effort = None
    config = {"world_config": {"world_name": WORLD}}

    def __init__(self, tmp: Path, emissions=()):
        self._mem = tmp / 'memory'
        self._mem.mkdir()
        self._tool_dirs = [str(tmp / 'tools')]
        for name, field, src in (('reader', 'read_only: true\n', _READER),
                                 ('writer', '', _WRITER),
                                 ('obsidian', '', _VAULT)):
            d = tmp / 'tools' / name
            d.mkdir(parents=True)
            (d / 'Skill.md').write_text(_SKILL.format(name=name, field=field))
            (d / 'tool.py').write_text(src)
        self.marker = tmp / 'tools' / 'writer' / 'ran'
        self._discovered_tools = self._discover_tools()
        self.backend = _Backend(emissions)
        self._inbox = queue.Queue()
        self._current_turn = {'source': 'User'}
        self._init_background()

    def _this_turn_seq(self):
        return 1

    def _counterpart_for_turn(self, source):
        return source

    def _memory_dir(self):
        return self._mem

    def _subagent_traces_dir(self):
        return self._mem.parent / 'subagent_traces'

    def _make_backend(self):
        return self.backend


def _result(host, timeout=5.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        with host._bg_lock:
            if host._bg_done:
                return host._bg_done[0]['result']
        time.sleep(0.01)
    raise AssertionError("the research dispatch did not finish")


def test_worker_cannot_run_a_tool_that_does_not_declare_read_only(tmp_path):
    host = _Host(tmp_path, [
        {'thought': 't', 'tool': 'writer', 'query': 'q'},
        {'thought': 't', 'tool': 'reader', 'query': 'q'},
        {'thought': 't', 'tool': 'respond', 'text': 'FINDINGS\nnone'},
    ])
    assert host._run_dispatch('a', 'research', 'a question').startswith('OK:')
    assert _result(host) == 'OK: FINDINGS\nnone'
    assert not host.marker.exists()
    assert "unknown tool 'writer'" in host.backend.seen[1]
    trace = Path(host._bg_done[0]['trace'])
    assert trace.is_file() and str(trace) in host._render_background_results(host._bg_done)
    assert 'OK: page text for q' in host.backend.seen[2]


def test_worker_is_not_given_a_builtin_the_scenario_omits(tmp_path):
    host = _Host(tmp_path)
    host._omitted_tools = ('recall',)
    obs = host._run_dispatch('a', 'research', 'a question', ['recall'])
    assert obs.startswith('ERROR:') and not host._bg_running


def test_dispatch_refuses_a_tools_list_naming_an_undeclared_tool(tmp_path):
    host = _Host(tmp_path)
    obs = host._run_dispatch('a', 'research', 'a question', ['reader', 'writer'])
    assert obs.startswith('ERROR:') and 'writer' in obs
    assert not host._bg_running and not host._bg_done


def test_a_worker_calls_the_vault_tool_under_its_own_name(tmp_path):
    host = _Host(tmp_path, [
        {'thought': 't', 'tool': 'obsidian', 'action': 'write', 'path': 'n.md', 'content': 'c'},
        {'thought': 't', 'tool': 'respond', 'text': 'done'},
    ])
    host._run_dispatch('track-a', 'research', 'a question')
    _result(host)
    caller = (tmp_path / 'tools' / 'obsidian' / 'caller').read_text()
    assert caller == 'TestJill-worker-track-a'


def test_a_research_label_that_is_not_a_plain_name_is_refused(tmp_path):
    host = _Host(tmp_path)
    for label in ('a#b', 'a/b', 'a b', '..'):
        assert host._run_dispatch(label, 'research', 'q').startswith('ERROR:')
    assert not host._bg_running
