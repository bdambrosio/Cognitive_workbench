"""Her own Notes and Collections, and `revise` on her concerns (2026-12-02).
Driven through the tool entry points she calls. No model; the embedder is
replaced by a word-hash so passages that share words are near."""
import hashlib
import json
import shutil
import sys
import threading
import uuid
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from chat.chat_loop import ChatLoop                              # noqa: E402
from chat import concerns as C                                   # noqa: E402
from chat import notes as N                                      # noqa: E402
from infospace_resource_manager import InfospaceResourceManager  # noqa: E402


def _embed(self, text):
    v = np.zeros(384, dtype='float32')
    for w in str(text).lower().split():
        v[int(hashlib.md5(w.encode()).hexdigest(), 16) % 384] += 1.0
    return v


@pytest.fixture
def loop(tmp_path, monkeypatch):
    monkeypatch.setattr(InfospaceResourceManager, '_generate_embedding', _embed)
    world = f"pytest_scratch_{uuid.uuid4().hex[:8]}"
    mgr = InfospaceResourceManager(world, world_config={"world_name": world})
    mgr.indexing_deferred = True
    inst = object.__new__(ChatLoop)
    inst.character_name = "Tester"
    inst.config = {'world_config': {'world_name': world}}
    inst.resource_manager = mgr
    inst._faiss_lock = threading.Lock()
    inst._memory_dir = lambda: tmp_path
    for cid, kind in (("Collection_ac", "agent_concerns"), ("Collection_uc", "user_concerns"),
                      ("Collection_mem", "memories")):
        mgr.resource_registry[cid] = {
            "name": cid, "type": mgr.resource_types.Collection, "location": (0, 0),
            "description": kind, "remove_on_take": False,
            "properties": {"content": [], "format": "list", "collection_name": kind, "kind": kind}}
    inst._agent_concerns_collection_id = "Collection_ac"
    inst._user_concerns_collection_id = "Collection_uc"
    inst._memories_collection_id = "Collection_mem"
    yield inst
    shutil.rmtree(Path(__file__).parent.parent / "scenarios" / world, ignore_errors=True)


def _restart(loop):
    """What a restart does to her store: the next call opens it from disk."""
    loop._own_notes_mgr = None


def _concern(loop, cid, text, **props):
    ok, nid, err, _ = loop.resource_manager.create_note("Tester", text, "text", "pytest", "", "", props)
    assert ok, err
    loop.resource_manager.add_to_collection(cid, nid, "Tester")
    return nid


def test_a_note_is_written_found_and_read_back_after_a_restart(loop):
    assert loop._run_note('create', {'name': 'day-thread', 'text': 'the training is at six tonight'}).startswith('OK')
    assert loop._run_note('update', {'name': 'day-thread', 'text': 'the training moved to friday'}).startswith('OK')
    _restart(loop)
    out = loop._run_note('search', {'query': 'training moved'})
    assert "'day-thread'" in out and 'friday' in out and 'six tonight' not in out
    assert loop._run_note('read', {'name': 'day-thread'}).endswith('the training moved to friday')
    assert 'read 20' in loop._run_note('list', {})            # the read was recorded


def test_creating_a_name_that_exists_is_refused_and_the_note_is_unchanged(loop):
    loop._run_note('create', {'name': 'plan', 'text': 'first text'})
    assert loop._run_note('create', {'name': 'plan', 'text': 'second text'}).startswith('ERROR')
    assert loop._run_note('read', {'name': 'plan'}).endswith('first text')


def test_size_and_count_limits(loop, monkeypatch):
    assert 'at most' in loop._run_note('create', {'name': 'big', 'text': 'x' * (N.NOTE_MAX_CHARS + 1)})
    monkeypatch.setattr(N, 'NOTE_CAP', 2)
    loop._run_note('create', {'name': 'a', 'text': 'one'})
    loop._run_note('create', {'name': 'b', 'text': 'two'})
    assert 'Delete one first' in loop._run_note('create', {'name': 'c', 'text': 'three'})


def test_a_deleted_note_is_in_the_graveyard_and_no_longer_found(loop, tmp_path):
    loop._run_note('create', {'name': 'old', 'text': 'the meeting moved to tuesday'})
    assert loop._run_note('delete', {'name': 'old', 'reason': 'done'}).startswith('OK')
    grave = [json.loads(l) for l in (tmp_path / N._GRAVEYARD).read_text().splitlines()]
    assert grave[0]['name'] == 'old' and 'tuesday' in grave[0]['note']['properties']['content']
    assert loop._run_note('search', {'query': 'meeting tuesday'}).startswith('EMPTY')


def test_nothing_is_deleted_when_the_graveyard_cannot_be_written(loop, tmp_path):
    loop._run_note('create', {'name': 'keep', 'text': 'still here'})
    (tmp_path / N._GRAVEYARD).mkdir()                         # a directory cannot be appended to
    assert loop._run_note('delete', {'name': 'keep', 'reason': 'done'}).startswith('ERROR')
    assert loop._run_note('read', {'name': 'keep'}).endswith('still here')


def test_collections_group_notes_and_search_one_of_them(loop):
    loop._run_note('create', {'name': 'pv', 'text': 'battery voltage fell to fifty volts'})
    loop._run_note('create', {'name': 'cadem', 'text': 'battery of tests at the training'})
    assert loop._run_collection('create', {'name': 'house', 'description': 'the house'}).startswith('OK')
    loop._run_collection('add', {'name': 'house', 'note': 'pv'})
    _restart(loop)
    out = loop._run_note('search', {'query': 'battery', 'collection': 'house'})
    assert "'pv'" in out and "'cadem'" not in out
    loop._run_collection('remove', {'name': 'house', 'note': 'pv'})
    assert loop._run_note('search', {'query': 'battery', 'collection': 'house'}).startswith('EMPTY')
    assert loop._run_collection('delete', {'name': 'house', 'reason': 'done'}).startswith('OK')
    assert loop._run_note('read', {'name': 'pv'}).endswith('fifty volts')
    assert loop._run_collection('delete', {'name': N.ALL, 'reason': 'done'}).startswith('ERROR')


def test_her_notes_are_not_in_her_memories_and_concerns_are_searched_read_only(loop):
    nid = _concern(loop, "Collection_ac", "Check the battery voltage", kind='agent_concern',
                   status='active', instruction='read the meter')
    loop._run_note('create', {'name': 'pv', 'text': 'battery voltage fell'})
    assert loop._run_note('search', {'query': 'battery voltage', 'scope': 'memories'}).startswith('EMPTY')
    out = loop._run_note('search', {'query': 'battery voltage', 'scope': 'concerns'})
    assert nid in out and "'pv'" not in out
    assert 'read the meter' in loop._run_note('read', {'scope': 'concerns', 'id': nid})


def test_revise_follows_the_concern_rules(loop):
    own = _concern(loop, "Collection_ac", "Watch the S&P close", kind='agent_concern', status='active',
                   instruction='check the close', seed=False)
    seed = _concern(loop, "Collection_ac", "What is Bruce working toward", kind='agent_concern',
                    status='active', instruction='ask', seed=True)
    user = _concern(loop, "Collection_uc", "Space management", kind='user_concern', status='active')
    events = []
    loop._write_autonomy_event = events.append
    assert loop._run_revise(own, {'reason': 'test', 'text': 'Watch the Nasdaq close', 'rhythm_hours': 2}).startswith('OK')
    props = loop.resource_manager.get_resource(own)['properties']
    assert props['content'] == 'Watch the Nasdaq close' and props['rhythm_hours'] >= C._MINT_RHYTHM_MIN_HOURS
    assert events[-1]['changes']['text']['from'] == 'Watch the S&P close'
    assert 'scenario file' in loop._run_revise(seed, {'reason': 'test', 'instruction': 'other'})
    assert loop._run_revise(seed, {'reason': 'test', 'wip': 'asked on monday'}).startswith('OK')
    assert 'context' in loop._run_revise(user, {'reason': 'test', 'text': 'Storage'})
    assert loop._run_revise(user, {'reason': 'test', 'context': 'asked about disks'}).startswith('OK')


def test_revise_and_deletes_need_a_reason(loop):
    own = _concern(loop, "Collection_ac", "Watch the market", kind="agent_concern",
                   status="active", instruction="check it")
    assert 'reason' in loop._run_revise(own, {'text': 'Watch the close'})
    loop._run_note('create', {'name': 'x', 'text': 'y'})
    assert 'reason' in loop._run_note('delete', {'name': 'x'})
    assert loop._run_note('read', {'name': 'x'}).endswith('y')
    loop._run_collection('create', {'name': 'c'})
    assert 'reason' in loop._run_collection('delete', {'name': 'c'})


def test_a_retired_concern_reopens_only_under_the_cap(loop, monkeypatch):
    nid = _concern(loop, "Collection_ac", "Old pursuit", kind='agent_concern', status='abandoned',
                   instruction='go on', seed=False)
    loop._write_autonomy_event = lambda e: None
    monkeypatch.setattr(C, '_AGENT_CONCERN_POPULATION_CAP', 0)
    assert 'cap' in loop._run_revise(nid, {'reason': 'test', 'reopen': True})
    monkeypatch.setattr(C, '_AGENT_CONCERN_POPULATION_CAP', 12)
    assert loop._run_revise(nid, {'reason': 'test', 'reopen': True}).startswith('OK')
    assert loop.resource_manager.get_resource(nid)['properties']['status'] == 'active'


def test_a_store_file_that_will_not_load_is_left_as_it_is(loop):
    loop._run_note('create', {'name': 'keep', 'text': 'still here'})
    path = loop._own_notes_mgr.resources_file
    path.write_text(path.read_text()[:-20])                   # cut short
    before = path.read_text()
    _restart(loop)
    assert loop._run_note('list', {}).startswith('ERROR')
    assert path.read_text() == before


def test_a_concern_reopens_only_with_an_instruction_and_not_after_deletion(loop, tmp_path):
    loop._write_autonomy_event = lambda e: None
    bare = _concern(loop, "Collection_ac", "A watch with nothing to do", kind='agent_concern',
                    status='abandoned', seed=False)
    assert 'no instruction' in loop._run_revise(bare, {'reason': 'test', 'reopen': True})
    assert loop._run_revise(bare, {'reason': 'test', 'reopen': True, 'instruction': 'check X'}).startswith('OK')
    assert loop._run_revise(bare, {'reason': 'test', 'instruction': ''}).startswith('ERROR')
    (tmp_path / 'concerns_graveyard.jsonl').write_text(json.dumps({'note_id': 'Note_999999', 'note': {}}) + '\n')
    assert 'mint' in loop._run_revise('Note_999999', {'reopen': True})


def test_the_browser_view_shows_each_note_and_leaves_last_read_alone(loop):
    """The view is Bruce's read of her store. `last_read` records her own
    reads and orders `note list`, so a view must not change it."""
    loop._run_note('create', {'name': 'day-thread', 'text': 'the training is at six'})
    loop._run_collection('create', {'name': 'logs', 'description': 'daily logs'})
    loop._run_collection('add', {'name': 'logs', 'note': 'day-thread'})
    loop._run_note('create', {'name': 'unread', 'text': 'never opened'})
    loop._run_note('read', {'name': 'day-thread'})
    before = json.loads(json.dumps(loop._notes_store().resource_registry, default=str))

    view = loop.own_notes_view()

    by_name = {n['name']: n for n in view['notes']}
    assert by_name['day-thread']['text'] == 'the training is at six'
    assert by_name['day-thread']['collections'] == ['logs']
    assert by_name['day-thread']['store_id'].startswith('Note_')
    assert by_name['day-thread']['created_at']
    assert by_name['unread']['last_read'] is None
    assert {c['name']: c['notes'] for c in view['collections']}['logs'] == ['day-thread']
    after = json.loads(json.dumps(loop._notes_store().resource_registry, default=str))
    assert after == before


def test_the_browser_view_does_not_create_a_store_that_does_not_exist(loop):
    store = loop.resource_manager.resources_file.parent.parent / "Tester-notes"
    assert loop.own_notes_view() == {'notes': [], 'collections': []}
    assert not store.exists()
