"""Correcting memories (agreed with Jill, 2026-12-02): the contradiction
check at write time flags, never hides, and the `memory` tool settles it.
No model: the embedder is a word-hash, and the judge is a stand-in that
names the HELD lines saying "cannot"."""
import json
import re
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
from test_own_notes import loop  # noqa: E402,F401  (fixture)


class _Judge:
    """Answers the revision probe with `distinct`, and the contradiction
    probe with the numbers of the HELD lines containing 'cannot'."""
    def __init__(self):
        self.held_seen = []

    def chat(self, messages, **kw):
        user = messages[-1]['content']
        if 'HELD:\n1.' not in user:
            return 'distinct'
        held = user.split('HELD:\n', 1)[1].split('\n\nWhich', 1)[0]
        lines = re.findall(r'^(\d+)\. (.*)$', held, re.M)
        self.held_seen += [t for _, t in lines]
        hits = [n for n, t in lines if 'cannot' in t]
        return ', '.join(hits) or 'none'


@pytest.fixture
def mem(loop):  # noqa: F811
    loop.backend = _Judge()
    loop._persist_to_disk = lambda: None
    loop.resource_manager.index_collection("Tester", "Collection_mem")
    return loop


OLD = "jill and jack cannot share files through the scratch directories of the sandbox"
NEW = "jill and jack can share files through the scratch directories because the sandbox reads the whole repository"


def _shown(loop, query):
    return {r[3]: r[5] for r in loop._recall(query, k=3, threshold=0.1)}


def test_a_correction_from_the_review_channel_flags_the_claim_and_is_shown_with_it(mem):
    old = mem._remember(OLD, entity='User')
    new = mem._remember(NEW, entity='Claude')
    props = mem.resource_manager.get_resource(old)['properties']
    assert props['flagged_by'] == [new]
    assert not props.get('superseded_by')            # flagged, not hidden
    shown = _shown(mem, "share files scratch directories")
    assert shown[old]['flag']['by'] == new
    assert 'can share files' in shown[old]['flag']['text']


def test_memories_from_any_channel_are_compared(mem):
    """`entity` is the channel a memory came from, not its subject; a
    correction made with one counterpart reaches a claim made with another."""
    old = mem._remember("jack cannot share files through the scratch directories of the sandbox", entity='Jack')
    new = mem._remember(NEW, entity='Sentinel')
    assert mem.resource_manager.get_resource(old)['properties']['flagged_by'] == [new]


def test_the_memory_tool_supersedes_restores_keeps_and_logs(mem, tmp_path):
    old = mem._remember(OLD, entity='User')
    new = mem._remember(NEW, entity='Claude')
    assert mem._run_memory('supersede', {'id': old, 'by': new}).startswith('ERROR')       # no reason
    assert mem._run_memory('supersede', {'id': 'Collection_mem', 'by': new, 'reason': 'x'}).startswith('ERROR')
    assert mem._run_memory('supersede', {'id': old, 'by': new,
                                         'reason': 'the sandbox reads the whole repository'}).startswith('OK')
    assert old not in _shown(mem, "share files scratch directories")
    assert mem._run_memory('restore', {'id': old, 'reason': 'superseded by mistake'}).startswith('OK')
    assert old in _shown(mem, "share files scratch directories")
    mem.resource_manager.get_resource(old)['properties']['flagged_by'] = [new]
    assert mem._run_memory('keep', {'id': old, 'reason': 'both hold'}).startswith('OK')
    assert _shown(mem, "share files scratch directories")[old]['flag'] is None
    assert mem._run_memory('retire', {'id': old, 'reason': 'wrong as stated'}).startswith('OK')
    assert old not in _shown(mem, "share files scratch directories")
    events = [json.loads(l)['event'] for l in (tmp_path / 'memories.jsonl').read_text().splitlines()]
    assert events[-4:] == ['superseded', 'restored', 'flag_kept', 'retired']


def test_a_flag_follows_its_correction_when_that_correction_is_replaced(mem):
    old = mem._remember(OLD, entity='User')
    new = mem._remember(NEW, entity='Claude')
    newer = mem._remember("jill and jack share files by reading each other's scratch directories", entity='Claude')
    assert mem._run_memory('supersede', {'id': new, 'by': newer, 'reason': 'restated'}).startswith('OK')
    assert _shown(mem, "share files scratch directories")[old]['flag']['by'] == newer
    assert mem._run_memory('retire', {'id': newer, 'reason': 'wrong'}).startswith('OK')
    assert _shown(mem, "share files scratch directories")[old]['flag'] is None


def test_a_correction_survives_a_restart(mem):
    """The tool's change and the flag are on disk, not only in memory."""
    old = mem._remember(OLD, entity='User')
    new = mem._remember(NEW, entity='Claude')
    del mem._persist_to_disk                         # the real save, as the tool runs it
    mem._run_memory('supersede', {'id': old, 'by': new, 'reason': 'the sandbox reads the whole repository'})
    from infospace_resource_manager import InfospaceResourceManager
    again = InfospaceResourceManager(mem.resource_manager.world_name,
                                     world_config={"world_name": mem.resource_manager.world_name})
    assert again.load_from_file()
    assert again.get_resource(old)['properties']['superseded_by'] == new


def test_a_write_time_revision_settles_a_flag_and_is_logged_like_a_tool_supersede(mem, tmp_path):
    """Every path that supersedes a memory leaves the same fields and the
    same event: here the write-time revision check, after a flag."""
    old = mem._remember(OLD, entity='User')
    mem._remember(NEW, entity='Claude')                         # flags `old`
    mem.backend.chat = lambda messages, **kw: (
        'revision' if 'HELD:\n1.' not in messages[-1]['content'] else 'none')
    newer = mem._remember(OLD.replace('cannot', 'still cannot'), entity='User')
    props = mem.resource_manager.get_resource(old)['properties']
    assert props['superseded_by'] == newer and 'flagged_by' not in props
    last = [json.loads(l) for l in (tmp_path / 'memories.jsonl').read_text().splitlines()
            if json.loads(l).get('note_id') == old][-1]
    assert last['event'] == 'superseded' and last['superseded_by'] == newer
    assert last['before']['flagged_by']
