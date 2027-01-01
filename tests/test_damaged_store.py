"""An agent whose stored memory cannot be read completely does not start, and
the file stays as it is. It used to start with what had been read, and its next
save replaced the file."""

import json
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))

from chat.chat_loop import ChatLoop                         # noqa: E402
from core.extensions.jill import Jill                       # noqa: E402
from infospace_resource_manager import ResourceIndexer      # noqa: E402
from test_follow_up import live                             # noqa: E402

KEPT = ['The first thing.', 'The second thing.', 'The third thing.']


def memories(agent):
    return [r['properties']['content'] for r in agent.resource_manager.resource_registry.values()
            if r['properties'].get('kind') == 'memory']


@pytest.fixture(params=[ChatLoop, Jill], ids=['chat', 'core'])
def stored(request, tmp_path):
    """(how to start the agent, its file), with three memories in it."""
    agent = live(tmp_path, request.param)
    for text in KEPT:
        ok, nid, error, _ = agent.resource_manager.create_note('Tester', text, 'text', 'test', '', None, {'kind': 'memory'})
        assert ok, error
        agent.resource_manager.mark_persistent(nid, 'Tester')
    assert agent.resource_manager.save_to_file()
    return lambda: live(tmp_path, request.param), agent.resource_manager.resources_file


def cut_short(text, _second):
    return text[:len(text) // 2]


def one_memory_damaged(text, second):
    data = json.loads(text)
    del data['note_instances'][second]['location']
    return json.dumps(data)


def one_collection_damaged(text, _second):
    data = json.loads(text)
    del next(iter(data['collection_instances'].values()))['location']
    return json.dumps(data)


def one_relation_damaged(text, second):
    data = json.loads(text)
    data['relation_instances'] = {'Relation_1': {'properties': {'source': second, 'target': second}}}
    return json.dumps(data)


def without_the_memories(text, _second):
    data = json.loads(text)
    del data['note_instances']
    return json.dumps(data)


def _spoil(section, key, change):
    def damage(text, second):
        data = json.loads(text)
        if section == 'relation_instances':
            data[section] = {'Relation_1': {'name': 'r', 'properties': {'source': second, 'target': second, 'persistent': True}}}
        entry = data[section][second if section == 'note_instances' else next(iter(data[section]))]
        change(entry) if key is None else change(entry['properties'], key)
        return json.dumps(data)
    return damage


#: These load, and the next save leaves them out or empties them.
SILENT = {
    'a memory without its properties': _spoil('note_instances', None, lambda e: e.pop('properties')),
    'a memory not marked as stored': _spoil('note_instances', 'persistent', lambda p, k: p.pop(k)),
    'a collection without its properties': _spoil('collection_instances', None, lambda e: e.pop('properties')),
    'a collection without its members': _spoil('collection_instances', 'content', lambda p, k: p.pop(k)),
    'a collection whose members are a text': _spoil('collection_instances', 'content', lambda p, k: p.update({k: 'Note_1'})),
    'a relation without its source': _spoil('relation_instances', 'source', lambda p, k: p.pop(k)),
}


@pytest.mark.parametrize('damage', [*(pytest.param(d, id=n) for n, d in SILENT.items()), cut_short, one_memory_damaged, one_collection_damaged, one_relation_damaged, without_the_memories])
def test_a_file_that_cannot_be_read_completely_stops_the_start_and_stays_as_it_is(stored, damage):
    start, file = stored
    second = next(n for n, r in json.loads(file.read_text())['note_instances'].items() if r['properties'].get('content') == KEPT[1])
    file.write_text(damage(file.read_text(), second))
    before = file.read_bytes()
    with pytest.raises(RuntimeError, match='resources.json'):
        start()
    assert file.read_bytes() == before


def test_a_sound_file_is_enough_to_start_even_when_the_search_index_cannot_be_rebuilt(stored, monkeypatch):
    start, _file = stored
    monkeypatch.setattr(ResourceIndexer, 'reindex_persistent_resources', lambda self: 1 / 0)
    assert memories(start()) == KEPT


def test_what_a_normal_save_leaves_loose_does_not_stop_the_start(stored):
    """A collection can name a note that was not stored with it, and a relation
    can have such an end."""
    start, file = stored
    data = json.loads(file.read_text())
    next(iter(data['collection_instances'].values()))['properties']['content'].append('Note_999')
    data['relation_instances'] = {'Relation_1': {'name': 'r', 'properties': {'source': 'Note_999', 'target': 'Note_1', 'persistent': True}}}
    file.write_text(json.dumps(data))
    assert memories(start()) == KEPT


def test_a_research_worker_does_not_go_on_with_part_of_its_store(tmp_path):
    from chat.subagents.workspace import Workspace
    open_it = lambda: Workspace({'world_name': str(tmp_path)}, 'Tester-worker-x')
    store = open_it()
    for text in KEPT:
        store.store(text, 'fetch-text')
    store._mgr.save_to_file()
    file = store._mgr.resources_file
    data = json.loads(file.read_text())
    second = next(n for n, r in data['note_instances'].items() if KEPT[1] in str(r['properties'].get('content')))
    file.write_text(one_memory_damaged(file.read_text(), second))
    before = file.read_bytes()
    with pytest.raises(RuntimeError, match='resources.json'):
        open_it()
    assert file.read_bytes() == before
