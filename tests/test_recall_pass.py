"""The memories shown on a message turn are chosen by a second pass over the
nearest ten (docs/proposals/2026-12-08-recall-judge.md). No model: the
embedder is a word-hash, and the stand-in for the pass keeps the memories
whose text contains a given word, wherever they rank."""
import json
import re
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
from test_own_notes import loop  # noqa: E402,F401  (fixture)

QUERY = "which graphics card does the desktop serve the model from"
NEAR = ["the desktop graphics card does serve the model from memory quickly",
        "which graphics card the desktop does serve from is the larger card",
        "the desktop does serve the model from the second graphics card slot",
        "the model the desktop does serve from the graphics card was changed"]
FAR = "the graphics card reserved for the model: the desktop keeps the smaller one free"


class _Pass:
    """Keeps the memories containing `word`; `answer` overrides the reply."""
    def __init__(self, word, answer=None):
        self.word, self.answer, self.asked = word, answer, 0

    def chat(self, messages, **kw):
        user = messages[-1]['content']
        if 'MEMORIES\n' not in user:
            return 'distinct'
        self.asked += 1
        if self.answer is not None:
            return self.answer
        lines = re.findall(r'^(m\d+): (.*)$', user.split('MEMORIES\n', 1)[1], re.M)
        return json.dumps({'needed': [i for i, t in lines if self.word in t]})


@pytest.fixture
def mem(loop):  # noqa: F811
    loop.backend = _Pass('reserved')
    loop._persist_to_disk = lambda: None
    loop.resource_manager.index_collection("Tester", "Collection_mem")
    ids = [loop._remember(t, entity='User') for t in NEAR + [FAR]]
    loop.ids = dict(zip(NEAR + [FAR], ids))
    assert [r[0] for r in loop._recall(QUERY, k=10)].index(FAR) >= 3   # not among the three nearest
    return loop


def _near_missed(mem):
    p = mem._near_misses_path()
    return [json.loads(l)['note_id'] for l in p.read_text().splitlines()] if p.is_file() else []


def test_the_memory_the_pass_names_is_shown_even_when_it_is_not_among_the_three_nearest(mem):
    shown = mem._recall_for_message(QUERY, 'User', '')
    assert [r[0] for r in shown] == [FAR]
    assert mem.ids[FAR] not in _near_missed(mem)     # it was shown, so it did not come close


def test_nothing_is_shown_when_the_pass_names_nothing(mem):
    mem.backend = _Pass('no memory has this word')
    assert mem._recall_for_message(QUERY, 'User', '') == []


@pytest.mark.parametrize('answer', ['I think the second one.', '{"needed": "m1"}', '',
                                    '{"needed": [4]}', '{"needed": ["m1", "m11"]}'])
def test_an_answer_that_cannot_be_read_shows_the_three_nearest(mem, answer):
    mem.backend = _Pass('reserved', answer=answer)
    shown = mem._recall_for_message(QUERY, 'User', '')
    assert mem.backend.asked == 1
    assert [r[3] for r in shown] == [r[3] for r in mem._recall(QUERY, k=3)]


def test_a_failed_call_shows_the_three_nearest(mem):
    def boom(messages, **kw):
        raise TimeoutError("backend down")
    mem.backend.chat = boom
    shown = mem._recall_for_message(QUERY, 'User', '')
    assert [r[3] for r in shown] == [r[3] for r in mem._recall(QUERY, k=3)]
