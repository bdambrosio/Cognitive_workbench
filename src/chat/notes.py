"""The agent's own Notes and Collections, and changes to her own concerns
and memories (Bruce's request, agreed with Jill, 2026-12-02).

Four built-in tools:

- `note`: create, read, update, delete, search and list her own Notes.
  `search` and `read` also reach her concerns and her memories, read-only.
- `collection`: create, add, remove, read, delete and list her own
  Collections of those Notes.
- `revise`: change one of her concerns through the concern rules.
- `memory`: supersede, retire, keep or restore one of her memories
  (`_run_memory`).

HER OWN STORE. Her Notes and Collections live in a resource manager of
their own, `scenarios/<world>/resources/<name>-notes/`, apart from the store
that holds her concerns and memories. Names there cannot meet a system
name, `note` and `collection` cannot write a concern or a memory, and her notes are not
in her automatic memory recall: she reaches them by name or by `search`
(Jill's terms, 2026-12-02).

Rules:
- A name is unique within Notes and within Collections. Creating a name that
  exists is refused; it never replaces.
- A Note is at most NOTE_MAX_CHARS characters, and the store holds at most
  NOTE_CAP Notes. When it is full she deletes one: there is no automatic
  ageing. `list` shows when each Note was last read and last written, least
  recently used first.
- Every Note is a member of the Collection `all`, which cannot be deleted
  or edited, so a search with no Collection covers every Note.
- A deleted Note or Collection is first written whole to
  `<memory>/notes_graveyard.jsonl`. If that write fails, nothing is deleted.
"""

import json
import logging
import re
from datetime import datetime, timezone
from typing import Any, Dict, List, Optional, Tuple

from chat.memories import memory_is_live

logger = logging.getLogger(__name__)

NOTE_MAX_CHARS = 8000
NOTE_CAP = 200
NAME_MAX_CHARS = 80
ALL = 'all'
_KIND = 'own_note'
_GRAVEYARD = 'notes_graveyard.jsonl'
_SEARCH_LIMIT = 5
_PASSAGE_CHARS = 600
_SCOPES = ('mine', 'concerns', 'memories')


def _now() -> str:
    return datetime.now(timezone.utc).isoformat(timespec='seconds')


def _clean_name(name: Any) -> str:
    if not isinstance(name, str):
        return ''
    return ' '.join(name.split())


class NotesMixin:

    # -- her store ---------------------------------------------------------

    def _notes_store(self):
        """Her own resource manager, opened on first use. Each Collection's
        search index lives in memory only, so it is rebuilt here."""
        mgr = getattr(self, '_own_notes_mgr', None)
        if mgr is not None:
            return mgr
        from infospace_resource_manager import InfospaceResourceManager
        world_config = (getattr(self, 'config', None) or {}).get('world_config') or {}
        world = world_config.get('world_name') or self.resource_manager.world_name
        mgr = InfospaceResourceManager(world_name=world, world_config={'world_name': world},
                                       agent_name=f"{self.character_name}-notes")
        # Her Notes are searched through each Collection's own index; the
        # store-wide per-Note index is not used.
        mgr.indexing_deferred = True
        # A store file that exists but will not load is never replaced: the
        # empty store made below would be saved over her Notes.
        if mgr.resources_file.is_file() and not mgr.load_from_file():
            raise RuntimeError(f"{mgr.resources_file} exists but could not be read; "
                               f"nothing was changed")
        if ALL not in mgr.named_collections:
            ok, cid, err, _ = mgr.create_collection(
                self.character_name, [], 'list', 'note', '', ALL, {'kind': 'own_collection'})
            if not ok:
                raise RuntimeError(f"notes store: {err}")
            mgr.resource_registry[cid]['properties']['description'] = 'Every one of your Notes.'
            mgr.mark_persistent(cid, self.character_name)
            mgr.save_to_file()
        for cid in mgr.named_collections.values():
            mgr.index_collection(self.character_name, cid)
        self._own_notes_mgr = mgr
        return mgr

    def _own_note_id(self, mgr, name: str) -> Optional[str]:
        nid = mgr.named_notes.get(name)
        return nid if nid in mgr.resource_registry else None

    def _own_collection_id(self, mgr, name: str) -> Optional[str]:
        cid = mgr.named_collections.get(name)
        return cid if cid in mgr.resource_registry else None

    def _to_graveyard(self, record: Dict[str, Any]) -> Optional[str]:
        """Append one deleted object to the graveyard. Returns an error
        message, or None when written."""
        path = self._memory_dir() / _GRAVEYARD
        try:
            path.parent.mkdir(parents=True, exist_ok=True)
            with open(path, 'a', encoding='utf-8') as f:
                f.write(json.dumps({'deleted_at': _now(), **record},
                                   ensure_ascii=False, default=str) + '\n')
        except OSError as e:
            logger.warning(f"[{self.character_name}] notes graveyard write failed: {e}")
            return f"the graveyard could not be written ({e}), so nothing was deleted"
        return None

    def _save_notes(self, mgr) -> None:
        if not mgr.save_to_file():
            logger.warning(f"[{self.character_name}] notes store save failed")

    def own_notes_view(self) -> Dict[str, Any]:
        """Every one of her Notes and Collections, for the resource browser
        to show. Read-only: it changes no field of the store, `last_read`
        included, which records her own reads only (agreed with Jill,
        2026-12-19). The graveyard is not included. A character that has
        never used its Notes has no store, and a view does not make one."""
        if getattr(self, '_own_notes_mgr', None) is None:
            main_file = self.resource_manager.resources_file
            store_file = (main_file.parent.parent / f"{self.character_name}-notes"
                          / main_file.name)
            if not store_file.is_file():
                return {'notes': [], 'collections': []}
        with self._faiss_lock:
            mgr = self._notes_store()
            reg = mgr.resource_registry
            members = {name: [n for n in reg[cid]['properties'].get('content') or []
                              if n in reg]
                       for name, cid in mgr.named_collections.items() if cid in reg}
            notes = []
            for name, nid in mgr.named_notes.items():
                if nid not in reg:
                    continue
                p = reg[nid]['properties']
                notes.append({
                    'name': name, 'store_id': nid,
                    'created_at': p.get('created_at'),
                    'last_written': p.get('last_written'),
                    'last_read': p.get('last_read'),
                    'length': len(str(p.get('content') or '')),
                    'collections': sorted(c for c, ids in members.items()
                                          if nid in ids and c != ALL),
                    'text': str(p.get('content') or ''),
                })
            collections = [{
                'name': name, 'store_id': mgr.named_collections[name],
                'description': reg[mgr.named_collections[name]]['properties'].get('description') or '',
                'notes': [reg[n]['properties'].get('note_name') for n in ids],
            } for name, ids in members.items()]
        return {'notes': notes, 'collections': collections}

    # -- note --------------------------------------------------------------

    def _run_note(self, op: Any, args: Dict[str, Any]) -> str:
        op = str(op or '').strip().lower()
        handlers = {'create': self._note_create, 'read': self._note_read,
                    'update': self._note_update, 'delete': self._note_delete,
                    'search': self._note_search, 'list': self._note_list}
        if op not in handlers:
            return "ERROR: `op` is one of create, read, update, delete, search, list"
        try:
            with self._faiss_lock:
                return handlers[op](args)
        except Exception as e:
            logger.warning(f"[{self.character_name}] note {op} failed: {e}", exc_info=True)
            return f"ERROR: note {op} failed: {e}"

    def _check_text(self, text: Any) -> Tuple[Optional[str], Optional[str]]:
        text = str(text or '').strip()
        if not text:
            return None, "ERROR: `text` is empty"
        if len(text) > NOTE_MAX_CHARS:
            return None, (f"ERROR: `text` is {len(text):,} characters; a Note holds at most "
                          f"{NOTE_MAX_CHARS:,}. Shorten it or split it into two Notes.")
        return text, None

    def _note_create(self, a: Dict[str, Any]) -> str:
        mgr = self._notes_store()
        name = _clean_name(a.get('name'))
        if not name or len(name) > NAME_MAX_CHARS:
            return f"ERROR: `name` is required, at most {NAME_MAX_CHARS} characters"
        if self._own_note_id(mgr, name):
            return f"ERROR: a Note named {name!r} exists; use op update to change its text"
        text, err = self._check_text(a.get('text'))
        if err:
            return err
        count = len(self._own_note_ids(mgr))
        if count >= NOTE_CAP:
            return (f"ERROR: you have {count} Notes, the most the store holds. Delete one "
                    f"first; `list` shows the least recently used first.")
        wanted = a.get('collections') or []
        if isinstance(wanted, str):
            wanted = [wanted]
        if not isinstance(wanted, list):
            return "ERROR: `collections` is a list of Collection names"
        cids = []
        for c in wanted:
            cid = self._own_collection_id(mgr, _clean_name(c))
            if not cid:
                return f"ERROR: no Collection named {c!r}; nothing was created"
            if cid not in cids:
                cids.append(cid)
        ok, nid, err, _ = mgr.create_note(self.character_name, text, 'text', 'note', '',
                                          name, {'kind': _KIND})
        if not ok:
            return f"ERROR: {err}"
        props = mgr.resource_registry[nid]['properties']
        props['last_written'] = _now()
        mgr.mark_persistent(nid, self.character_name)
        all_cid = self._own_collection_id(mgr, ALL)
        for cid in [all_cid] + [c for c in cids if c != all_cid]:
            mgr.add_to_collection(cid, nid, self.character_name)
        self._save_notes(mgr)
        where = ', '.join(_clean_name(c) for c in wanted)
        return (f"OK: Note {name!r} created, {len(text):,} characters"
                + (f", in {where}" if where else '') + f". {count + 1} of {NOTE_CAP} Notes.")

    def _note_read(self, a: Dict[str, Any]) -> str:
        scope = str(a.get('scope') or 'mine').strip().lower()
        if scope == 'mine':
            mgr = self._notes_store()
            name = _clean_name(a.get('name'))
            nid = self._own_note_id(mgr, name)
            if not nid:
                return f"ERROR: no Note named {name!r}; `list` shows your Notes"
            props = mgr.resource_registry[nid]['properties']
            props['last_read'] = _now()
            self._save_notes(mgr)
            colls = [n for n, cid in mgr.named_collections.items()
                     if nid in (mgr.resource_registry.get(cid, {}).get('properties', {})
                                .get('content') or []) and n != ALL]
            return (f"OK: Note {name!r}, last written {props.get('last_written', '?')}"
                    + (f", in {', '.join(colls)}" if colls else '') + "\n"
                    + str(props.get('content') or ''))
        if scope not in _SCOPES:
            return "ERROR: `scope` is mine, concerns or memories"
        nid = str(a.get('id') or a.get('name') or '').strip()
        note = self.resource_manager.get_resource(nid) if re.fullmatch(r'Note_\d+', nid) else None
        props = (note or {}).get('properties') or {}
        kinds = ('agent_concern', 'user_concern') if scope == 'concerns' else ('memory',)
        if props.get('kind') not in kinds:
            return f"ERROR: {nid or '(no id)'} is not one of your {scope}; give its Note id from search"
        fields = ['kind', 'status', 'entity', 'created_at']
        if scope == 'concerns':
            fields += ['instruction', 'rhythm_hours', 'activation', 'strength', 'seed',
                       'self_minted', 'personal_thread', 'system_spawned', 'wip', 'context']
        else:
            fields += ['category', 'polarity', 'superseded_by', 'retired']
        lines = [f"OK: {nid} (read-only)", str(props.get('content') or '')]
        lines += [f"{k}: {props[k]}" for k in fields if props.get(k) not in (None, '')]
        return "\n".join(lines)

    def _note_update(self, a: Dict[str, Any]) -> str:
        mgr = self._notes_store()
        name = _clean_name(a.get('name'))
        nid = self._own_note_id(mgr, name)
        if not nid:
            return f"ERROR: no Note named {name!r}; use op create for a new Note"
        text, err = self._check_text(a.get('text'))
        if err:
            return err
        old = str(mgr.resource_registry[nid]['properties'].get('content') or '')
        ok, err = mgr.update_note_content(nid, text, reindex=False)
        if not ok:
            return f"ERROR: {err}"
        mgr.resource_registry[nid]['properties']['last_written'] = _now()
        self._save_notes(mgr)
        return (f"OK: Note {name!r} rewritten, {len(old):,} -> {len(text):,} characters. "
                f"The old text is not kept.")

    def _note_delete(self, a: Dict[str, Any]) -> str:
        mgr = self._notes_store()
        name = _clean_name(a.get('name'))
        nid = self._own_note_id(mgr, name)
        if not nid:
            return f"ERROR: no Note named {name!r}"
        if not str(a.get('reason') or '').strip():
            return "ERROR: give `reason`: why the Note is deleted"
        err = self._to_graveyard({'type': 'note', 'name': name, 'note_id': nid,
                                  'reason': str(a.get('reason') or '')[:300],
                                  'note': mgr.resource_registry[nid]})
        if err:
            return f"ERROR: {err}"
        ok, err = mgr.delete_resource(nid)
        if not ok:
            return f"ERROR: {err}"
        self._save_notes(mgr)
        return f"OK: Note {name!r} deleted; a copy is in {_GRAVEYARD}"

    def _note_search(self, a: Dict[str, Any]) -> str:
        query = str(a.get('query') or '').strip()
        if not query:
            return "ERROR: `query` is empty"
        scope = str(a.get('scope') or 'mine').strip().lower()
        if scope == 'mine':
            mgr = self._notes_store()
            coll = _clean_name(a.get('collection')) or ALL
            cid = self._own_collection_id(mgr, coll)
            if not cid:
                return f"ERROR: no Collection named {coll!r}"
            label = lambda nid: repr(mgr.resource_registry[nid]['properties'].get('note_name'))  # noqa: E731
            targets = [(mgr, cid)]
        elif scope == 'concerns':
            mgr = self.resource_manager
            targets = [(mgr, c) for c in (self._agent_concerns_collection_id,
                                          self._user_concerns_collection_id) if c]
            label = lambda nid: f"{nid} [{mgr.resource_registry[nid]['properties'].get('status')}]"  # noqa: E731
        elif scope == 'memories':
            mgr = self.resource_manager
            targets = [(mgr, self._memories_collection_id)] if self._memories_collection_id else []

            def label(nid):
                p = mgr.resource_registry[nid]['properties']
                return nid + ('' if memory_is_live(p) else ' [retired]')
        else:
            return "ERROR: `scope` is mine, concerns or memories"
        hits: List[Tuple[float, str, str]] = []
        for m, cid in targets:
            if cid not in m.vector_stores:
                m.index_collection(self.character_name, cid)
            ok, results, err = m.search_collection(self.character_name, cid, query,
                                                   limit=_SEARCH_LIMIT)
            if not ok:
                return f"ERROR: {err}"
            for r in results or []:
                nid = (r.get('metadata') or {}).get('source_note_id')
                if nid in m.resource_registry:
                    hits.append((float(r.get('score') or 0.0), nid,
                                 ' '.join(str(r.get('document') or '').split())))
        if not hits:
            return f"EMPTY: nothing in {scope} matched"
        hits.sort(key=lambda h: h[0], reverse=True)
        lines = [f"OK: passages from {scope}, nearest in meaning first; "
                 + ("read a Note by name" if scope == 'mine' else "read one with its Note id")]
        for score, nid, passage in hits[:_SEARCH_LIMIT]:
            lines.append(f"- {label(nid)} ({score:.2f}): {passage[:_PASSAGE_CHARS]}")
        return "\n".join(lines)

    def _own_note_ids(self, mgr) -> List[str]:
        return [rid for rid, r in mgr.resource_registry.items()
                if rid.startswith('Note_') and (r.get('properties') or {}).get('kind') == _KIND]

    def _note_list(self, a: Dict[str, Any]) -> str:
        mgr = self._notes_store()
        coll = _clean_name(a.get('collection')) or ALL
        cid = self._own_collection_id(mgr, coll)
        if not cid:
            return f"ERROR: no Collection named {coll!r}"
        members = [n for n in mgr.resource_registry[cid]['properties'].get('content') or []
                   if n in mgr.resource_registry]
        if not members:
            return f"EMPTY: no Notes in {coll!r}"

        def used(nid):
            p = mgr.resource_registry[nid]['properties']
            return max(p.get('last_read') or '', p.get('last_written') or '')
        lines = [f"OK: {len(members)} Note(s) in {coll!r}, least recently used first; "
                 f"{len(self._own_note_ids(mgr))} of {NOTE_CAP} Notes in all"]
        for nid in sorted(members, key=used):
            p = mgr.resource_registry[nid]['properties']
            head = ' '.join(str(p.get('content') or '')[:80].split())
            lines.append(f"- {p.get('note_name')!r}: {p.get('length', 0):,} chars, "
                         f"written {p.get('last_written', '?')}, read {p.get('last_read') or 'never'}: {head}")
        return "\n".join(lines)

    # -- collection --------------------------------------------------------

    def _run_collection(self, op: Any, args: Dict[str, Any]) -> str:
        op = str(op or '').strip().lower()
        handlers = {'create': self._coll_create, 'add': self._coll_add,
                    'remove': self._coll_remove, 'read': self._coll_read,
                    'delete': self._coll_delete, 'list': self._coll_list}
        if op not in handlers:
            return "ERROR: `op` is one of create, add, remove, read, delete, list"
        try:
            with self._faiss_lock:
                return handlers[op](args)
        except Exception as e:
            logger.warning(f"[{self.character_name}] collection {op} failed: {e}", exc_info=True)
            return f"ERROR: collection {op} failed: {e}"

    def _own_collection(self, mgr, a: Dict[str, Any], editable: bool = True
                        ) -> Tuple[Optional[str], Optional[str], str]:
        name = _clean_name(a.get('name'))
        cid = self._own_collection_id(mgr, name)
        if not cid:
            return None, f"ERROR: no Collection named {name!r}; `collection list` shows them", name
        if editable and name == ALL:
            return None, f"ERROR: {ALL!r} holds every Note and cannot be changed or deleted", name
        return cid, None, name

    def _coll_create(self, a: Dict[str, Any]) -> str:
        mgr = self._notes_store()
        name = _clean_name(a.get('name'))
        if not name or len(name) > NAME_MAX_CHARS:
            return f"ERROR: `name` is required, at most {NAME_MAX_CHARS} characters"
        if self._own_collection_id(mgr, name):
            return f"ERROR: a Collection named {name!r} exists"
        description = ' '.join(str(a.get('description') or '').split())[:500]
        ok, cid, err, _ = mgr.create_collection(self.character_name, [], 'list', 'collection', '',
                                                name, {'kind': 'own_collection'})
        if not ok:
            return f"ERROR: {err}"
        mgr.resource_registry[cid]['properties']['description'] = description
        mgr.mark_persistent(cid, self.character_name)
        mgr.index_collection(self.character_name, cid)
        self._save_notes(mgr)
        return f"OK: Collection {name!r} created; add Notes to it with op add"

    def _coll_member(self, mgr, a: Dict[str, Any]) -> Tuple[Optional[str], Optional[str], Optional[str], str, str]:
        cid, err, cname = self._own_collection(mgr, a)
        if err:
            return None, None, err, cname, ''
        nname = _clean_name(a.get('note'))
        nid = self._own_note_id(mgr, nname)
        if not nid:
            return None, None, f"ERROR: no Note named {nname!r}", cname, nname
        return cid, nid, None, cname, nname

    def _coll_add(self, a: Dict[str, Any]) -> str:
        mgr = self._notes_store()
        cid, nid, err, cname, nname = self._coll_member(mgr, a)
        if err:
            return err
        if nid in (mgr.resource_registry[cid]['properties'].get('content') or []):
            return f"OK: {nname!r} is already in {cname!r}"
        ok, count, err = mgr.add_to_collection(cid, nid, self.character_name)
        if not ok:
            return f"ERROR: {err}"
        self._save_notes(mgr)
        return f"OK: {nname!r} added to {cname!r}, which now holds {count} Note(s)"

    def _coll_remove(self, a: Dict[str, Any]) -> str:
        mgr = self._notes_store()
        cid, nid, err, cname, nname = self._coll_member(mgr, a)
        if err:
            return err
        ok, count, err = mgr.remove_from_collection(cid, nid, self.character_name)
        if not ok:
            return f"ERROR: {err}"
        self._save_notes(mgr)
        return f"OK: {nname!r} taken out of {cname!r}; the Note itself is kept"

    def _coll_read(self, a: Dict[str, Any]) -> str:
        mgr = self._notes_store()
        cid, err, name = self._own_collection(mgr, a, editable=False)
        if err:
            return err
        props = mgr.resource_registry[cid]['properties']
        members = [n for n in props.get('content') or [] if n in mgr.resource_registry]
        lines = [f"OK: Collection {name!r}, {len(members)} Note(s). {props.get('description') or ''}".rstrip()]
        for nid in members:
            p = mgr.resource_registry[nid]['properties']
            lines.append(f"- {p.get('note_name')!r}: {' '.join(str(p.get('content') or '')[:120].split())}")
        return "\n".join(lines)

    def _coll_delete(self, a: Dict[str, Any]) -> str:
        mgr = self._notes_store()
        cid, err, name = self._own_collection(mgr, a)
        if err:
            return err
        if not str(a.get('reason') or '').strip():
            return "ERROR: give `reason`: why the Collection is deleted"
        err = self._to_graveyard({'type': 'collection', 'name': name, 'collection_id': cid,
                                  'reason': str(a.get('reason') or '')[:300],
                                  'collection': mgr.resource_registry[cid]})
        if err:
            return f"ERROR: {err}"
        ok, err = mgr.delete_resource(cid)
        if not ok:
            return f"ERROR: {err}"
        self._save_notes(mgr)
        return f"OK: Collection {name!r} deleted; its Notes are kept"

    def _coll_list(self, a: Dict[str, Any]) -> str:
        mgr = self._notes_store()
        lines = ["OK: your Collections"]
        for name, cid in sorted(mgr.named_collections.items()):
            props = (mgr.resource_registry.get(cid) or {}).get('properties') or {}
            lines.append(f"- {name!r}: {props.get('item_count', 0)} Note(s). "
                         f"{props.get('description') or ''}".rstrip())
        return "\n".join(lines)

    # -- revise ------------------------------------------------------------

    def _in_concern_graveyard(self, nid: str) -> bool:
        path = self._memory_dir() / 'concerns_graveyard.jsonl'
        try:
            with open(path, encoding='utf-8') as f:
                return any(f'"note_id": "{nid}"' in line for line in f)
        except FileNotFoundError:
            return False
        except OSError as e:
            logger.warning(f"[{self.character_name}] concerns graveyard unreadable: {e}")
            return False

    def _run_revise(self, concern_id: Any, args: Dict[str, Any]) -> str:
        """Change one of her concerns. What may change depends on the
        concern:
        - her non-seed agent concerns: text, instruction, rhythm, wip, and
          reopening one that was retired or satisfied (the cap applies);
        - seeds: wip only, because the scenario file rewrites their text,
          instruction and rhythm at every restart;
        - system-spawned concerns: nothing;
        - user concerns (her model of the user): the context only."""
        from chat.concerns import (_AGENT_CONCERN_POPULATION_CAP, _MINT_RHYTHM_MAX_HOURS,
                                   _MINT_RHYTHM_MIN_HOURS, _snap_rhythm_hours)
        nid = str(concern_id or '').strip()
        note = self.resource_manager.get_resource(nid) if nid else None
        props = (note or {}).get('properties') or {}
        kind = props.get('kind')
        if note is None and nid and self._in_concern_graveyard(nid):
            return (f"ERROR: {nid} was deleted when its grace period after retirement ended, "
                    f"and cannot be reopened. Its last state is in concerns_graveyard.jsonl; "
                    f"to take it up again, make a new concern with `mint`.")
        if kind not in ('agent_concern', 'user_concern'):
            return f"ERROR: {nid or '(no id)'} is not one of your concerns; read the ids with concern-state"
        given = {k: args.get(k) for k in ('text', 'instruction', 'rhythm_hours', 'wip',
                                          'context', 'reopen') if args.get(k) is not None}
        if 'reopen' in given and str(given['reopen']).strip().lower() not in ('true', '1', 'yes'):
            del given['reopen']
        if not given:
            return "ERROR: give at least one of text, instruction, rhythm_hours, wip, context, reopen"
        if not str(args.get('reason') or '').strip():
            return "ERROR: give `reason`: why the concern is revised"
        text_now = str(props.get('content') or '')[:140]
        if kind == 'user_concern':
            allowed = {'context'}
            why = "a user concern is your model of the user: only its context can be revised"
        elif props.get('system_spawned'):
            return f"ERROR: {nid} is system-spawned follow-up work and cannot be revised: {text_now}"
        elif props.get('seed'):
            allowed = {'wip'}
            why = ("a seed's text, instruction and rhythm come from the scenario file and are "
                   "restored at every restart; propose a change to the user instead. Only its wip can be revised")
        else:
            allowed = {'text', 'instruction', 'rhythm_hours', 'wip', 'reopen'}
            why = "an agent concern has no context"
        refused = sorted(set(given) - allowed)
        if refused:
            return f"ERROR: {', '.join(refused)} cannot be revised on {nid}: {why}"

        changed: Dict[str, Tuple[Any, Any]] = {}
        now = _now()
        with self._faiss_lock:
            if 'reopen' in given:
                if props.get('status') == 'active':
                    return f"ERROR: {nid} is already active: {text_now}"
                # The same gates as creating one (Jill, 2026-12-02): a
                # non-seed concern without an instruction cannot fire and is
                # refused at create, so it is refused here too.
                if not str(given.get('instruction') or props.get('instruction') or '').strip():
                    return (f"ERROR: {nid} has no instruction, so it could not fire; give "
                            f"`instruction` with `reopen`")
                if props.get('personal_thread'):
                    return (f"ERROR: {nid} is an ended personal concern and cannot be reopened; "
                            f"to take the thread up again, make a new one with `mint`")
                n = self._active_nonseed_agent_count()
                if n >= _AGENT_CONCERN_POPULATION_CAP:
                    return (f"ERROR: {n} non-seed concerns are active, the cap of "
                            f"{_AGENT_CONCERN_POPULATION_CAP}; retire one before reopening {nid}")
            if 'rhythm_hours' in given:
                try:
                    requested = float(given['rhythm_hours'])
                except (TypeError, ValueError):
                    return "ERROR: `rhythm_hours` must be a number"
                rhythm = _snap_rhythm_hours(max(_MINT_RHYTHM_MIN_HOURS,
                                                min(_MINT_RHYTHM_MAX_HOURS, requested)))
                changed['rhythm_hours'] = (props.get('rhythm_hours'), rhythm)
            if 'text' in given:
                new_text = ' '.join(str(given['text']).split())
                if not new_text:
                    return "ERROR: `text` is empty"
                changed['text'] = (props.get('content'), new_text)
            if 'instruction' in given:
                new_instr = str(given['instruction']).strip()
                if not new_instr:
                    return "ERROR: `instruction` is empty; a concern without one cannot fire"
                changed['instruction'] = (props.get('instruction'), new_instr[:600])
            for field in ('wip', 'context'):
                if field in given:
                    changed[field] = (props.get(field), str(given[field]).strip()[:2000])
            # Every value is checked; now apply.
            if 'text' in changed:
                ok, err = self.resource_manager.update_note_content(nid, changed['text'][1])
                if not ok:
                    return f"ERROR: {err}"
            if 'instruction' in changed:
                props['instruction'] = changed['instruction'][1]
            if 'rhythm_hours' in changed:
                props['rhythm_hours'] = changed['rhythm_hours'][1]
                props['rhythm_source'] = 'self'
            for field in ('wip', 'context'):
                if field in changed:
                    props[field] = changed[field][1]
                    props[f'{field}_updated_at'] = now
            if 'reopen' in given:
                ok, err = self._set_concern_status(nid, 'active')
                if not ok:
                    return f"ERROR: {err}"
                props.pop('retire_reason', None)
                changed['status'] = ('retired or satisfied', 'active')
        self._write_autonomy_event({
            'event': 'concern_revised', 'concern_id': nid, 'concern_kind': kind,
            'reason': str(args.get('reason') or '')[:600],
            'changes': {k: {'from': str(v[0])[:600] if v[0] is not None else None,
                            'to': str(v[1])[:600]} for k, v in changed.items()}})
        self._persist_to_disk()
        return (f"OK: revised {nid}: {', '.join(changed)}. Now: "
                f"{str(props.get('content') or '')[:200]}")

    # -- memory --------------------------------------------------------------

    def _run_memory(self, op: Any, args: Dict[str, Any]) -> str:
        """Correct her own memories (agreed with Jill, 2026-12-02).

        - `supersede` (id, by, reason): `by`, a live memory, replaces `id`.
        - `retire` (id, reason): `id` was wrong, with nothing to replace it.
        - `keep` (id, reason): the contradiction check flagged `id`, and it
          still holds; the flag is cleared.
        - `restore` (id, reason): undo a supersede or retire.

        A reason is required and says what was wrong or what replaced it.
        Every change is logged to memories.jsonl with the state it
        replaced. A superseded or retired memory is no longer recalled; the
        note is kept, so `restore` can bring it back."""
        op = str(op or '').strip().lower()
        if op not in ('supersede', 'retire', 'keep', 'restore'):
            return "ERROR: `op` is one of supersede, retire, keep, restore"
        nid = str(args.get('id') or '').strip()
        reason = ' '.join(str(args.get('reason') or '').split())[:600]

        def memory(i):
            note = self.resource_manager.get_resource(i) if re.fullmatch(r'Note_\d+', i or '') else None
            props = (note or {}).get('properties') or {}
            return props if props.get('kind') == 'memory' else None

        props = memory(nid)
        if props is None:
            return f"ERROR: {nid or '(no id)'} is not one of your memories; find its id with note search, scope memories"
        if not reason:
            return "ERROR: give `reason`: what was wrong, or what replaced it"
        by = str(args.get('by') or '').strip() or None
        # Checked under the lock, so a write-time revision on another thread
        # cannot change the state between the check and the change.
        with self._faiss_lock:
            live = memory_is_live(props)
            live_by = None if live else props.get('superseded_by')
            if op == 'supersede':
                if memory(by) is None or by == nid:
                    return f"ERROR: `by` must be another of your memories; {by or '(none)'} is not"
                if not memory_is_live(memory(by)):
                    return f"ERROR: {by} is itself superseded or retired; restore it first"
            if op in ('supersede', 'retire') and not live:
                return f"ERROR: {nid} is already superseded or retired; restore it first"
            if op == 'keep' and not props.get('flagged_by'):
                return f"ERROR: {nid} is not flagged"
            if op == 'restore' and live:
                return f"ERROR: {nid} is neither superseded nor retired"
            # Memories this one replaced stay out of recall when it is
            # retired; they are named, so one can be restored if still true.
            replaced = ([i for i, n in self.resource_manager.resource_registry.items()
                         if isinstance(n, dict) and (n.get('properties') or {}).get('superseded_by') == nid]
                        if op == 'retire' else [])
            self._set_memory_state(nid, op, by=by if op == 'supersede' else None,
                                   reason=reason, trigger='memory tool')
        self._persist_to_disk()
        done = {'supersede': f"superseded by {by}; no longer recalled",
                'retire': "retired; no longer recalled", 'keep': "flag cleared; it stays as it is",
                'restore': "restored; recalled again"}[op]
        if op == 'retire' and replaced:
            done += (f". It had replaced {', '.join(replaced)}, which stay out of recall; "
                     f"restore one if what it held is still true")
        if op == 'restore' and live_by and memory(live_by) is not None \
                and memory_is_live(memory(live_by)):
            done += (f". {live_by}, which had replaced it, is still recalled too; "
                     f"retire or supersede one of them if only one holds")
        return f"OK: {nid} {done}. It read: {str(props.get('content') or '')[:200]}"
