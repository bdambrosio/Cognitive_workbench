"""A Collection's search returns only the current text of current members
(2026-12-02). Before this, a chunk store kept the chunks of a Note that was
rewritten, deleted or taken out of the Collection, and search returned that
old text until the next restart. Memory recall reads through this search."""
import hashlib
import shutil
import sys
import uuid
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from infospace_resource_manager import InfospaceResourceManager  # noqa: E402


def _embed(text):
    """Words hashed into 384 dimensions: texts that share words are near."""
    v = np.zeros(384, dtype='float32')
    for w in str(text).lower().split():
        v[int(hashlib.md5(w.encode()).hexdigest(), 16) % 384] += 1.0
    return v


@pytest.fixture
def mgr(monkeypatch):
    world = f"pytest_scratch_{uuid.uuid4().hex[:8]}"
    m = InfospaceResourceManager(world, world_config={"world_name": world})
    monkeypatch.setattr(m, '_generate_embedding', _embed)
    m.indexing_deferred = True          # the store-wide index is not under test
    yield m
    shutil.rmtree(Path(__file__).parent.parent / "scenarios" / world, ignore_errors=True)


def _collection_with(mgr, *texts):
    ok, cid, err, _ = mgr.create_collection("Tester", [], 'list', 'pytest', '', 'c', {})
    assert ok, err
    ids = []
    for t in texts:
        ok, nid, err, _ = mgr.create_note("Tester", t, 'text', 'pytest', '', '', {})
        assert ok, err
        mgr.add_to_collection(cid, nid, "Tester")
        ids.append(nid)
    mgr.index_collection("Tester", cid)
    return cid, ids


def _found(mgr, cid, query):
    ok, results, err = mgr.search_collection("Tester", cid, query, limit=5)
    assert ok, err
    return [r['document'] for r in results]


def test_a_rewritten_note_is_found_with_its_new_text_only(mgr):
    cid, (nid,) = _collection_with(mgr, "the meeting moved to tuesday")
    mgr.update_note_content(nid, "the meeting moved to friday")
    assert _found(mgr, cid, "meeting moved") == ["the meeting moved to friday"]


def test_a_deleted_note_is_not_found(mgr):
    cid, (gone, kept) = _collection_with(mgr, "the meeting moved to tuesday", "the meeting is in room four")
    mgr.delete_resource(gone)
    assert _found(mgr, cid, "meeting moved tuesday") == ["the meeting is in room four"]


def test_a_note_taken_out_of_the_collection_is_not_found_there_but_still_exists(mgr):
    cid, (out, kept) = _collection_with(mgr, "the meeting moved to tuesday", "the meeting is in room four")
    ok, count, err = mgr.remove_from_collection(cid, out, "Tester")
    assert ok and count == 1, err
    assert _found(mgr, cid, "meeting moved tuesday") == ["the meeting is in room four"]
    assert mgr.get_resource(out) is not None


def test_old_chunks_do_not_crowd_out_a_current_match(mgr):
    cid, (busy, other) = _collection_with(mgr, "alpha beta gamma", "alpha delta")
    for t in ("alpha beta gamma 1", "alpha beta gamma 2", "alpha beta gamma 3", "zeta"):
        mgr.update_note_content(busy, t)
    ok, results, err = mgr.search_collection("Tester", cid, "alpha beta gamma", limit=1)
    assert ok and [r['document'] for r in results] == ["alpha delta"], err


def test_a_note_rewritten_back_to_an_earlier_text_is_returned_once(mgr):
    cid, (nid,) = _collection_with(mgr, "the meeting moved to tuesday")
    mgr.update_note_content(nid, "the meeting moved to friday")
    mgr.update_note_content(nid, "the meeting moved to tuesday")
    assert _found(mgr, cid, "meeting moved") == ["the meeting moved to tuesday"]
