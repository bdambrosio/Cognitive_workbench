"""A research worker's private workspace: its own Notes store, made when its
task starts and deleted when the task ends (Bruce's design, agreed with Jill,
2026-11-27).

The store is an ordinary `InfospaceResourceManager` scoped by the worker's
name, so it lives in `scenarios/<world>/resources/<worker name>/`, apart from
the character's own store, with its own indexes. Nothing in it is ever
deleted note by note; the whole directory is removed at the end.

What the worker gets from it:
- every tool result is kept whole as a Note, so nothing is lost when the
  working log shows only the start of a long result;
- a tool argument may name a Note and receives its text;
- `search` over everything gathered, by meaning;
- its own named notes (a plan, findings), which are what a later leg of the
  same task starts from in place of the whole log.

The harness uses it for one more thing: `check_quotes` compares each
quotation in the worker's report with the text its tools returned, before
the store is deleted.
"""

import logging
import re
import shutil
from typing import Any, Dict, List, Optional, Tuple

logger = logging.getLogger(__name__)

#: A Note id as the store writes it. A tool argument that is exactly one of
#: these is replaced by that Note's text.
NOTE_ID = re.compile(r'Note_\d+')
_COLLECTION = 'workspace'
_TOOL_RESULT = 'tool_result'
_OWN_NOTE = 'own_note'


class Workspace:
    def __init__(self, world_config: Dict[str, Any], name: str):
        """`name` is the worker's name; it is also the directory name, so it
        must be the `<character>-worker-<label>` form the dispatcher builds."""
        from infospace_resource_manager import InfospaceResourceManager
        world = (world_config or {}).get('world_name') or 'chat'
        self.name = name
        self._mgr = InfospaceResourceManager(
            world_name=world, world_config={'world_name': world}, agent_name=name)
        # Notes are searched through the collection's own index, built on the
        # first `search`. The store's per-note index is not needed here.
        self._mgr.indexing_deferred = True
        self.dir = self._mgr.base_dir
        file = self._mgr.resources_file
        if file.is_file() and not self._mgr.load_from_file():
            raise RuntimeError(f"{file} exists but could not be read completely; "
                               f"nothing was changed")
        cid = self._mgr.named_collections.get(_COLLECTION)
        if not cid:
            ok, cid, err, _ = self._mgr.create_collection(
                name, [], 'list', 'research-worker', '', _COLLECTION,
                {'kind': 'workspace'})
            if not ok or not cid:
                raise RuntimeError(f"workspace for {name}: {err}")
            self._mgr.mark_persistent(cid, name)
        self._cid = cid

    # -- notes -------------------------------------------------------------

    def _add(self, text: str, kind: str, source: str, value: str,
             note_name: str) -> str:
        ok, nid, err, _ = self._mgr.create_note(
            self.name, text, 'text', source, value, note_name, {'kind': kind})
        if not ok or not nid:
            raise RuntimeError(f"workspace note not created: {err}")
        self._mgr.mark_persistent(nid, self.name)
        self._mgr.add_to_collection(self._cid, nid, self.name)
        return nid

    def store(self, text: str, tool: str, asked: str = '') -> str:
        """Keep one tool result whole. Returns its Note id."""
        return self._add(text, _TOOL_RESULT, tool, asked[:200], '')

    def write(self, name: str, content: str) -> str:
        """Create or replace one of the worker's own named notes."""
        return self._add(content, _OWN_NOTE, 'research-worker', '', name)

    def _notes(self, kind: Optional[str] = None) -> List[Tuple[str, Dict[str, Any]]]:
        out = []
        for rid, res in self._mgr.resource_registry.items():
            if not NOTE_ID.fullmatch(rid):
                continue
            props = res.get('properties') or {}
            if kind is None or props.get('kind') == kind:
                out.append((rid, props))
        return sorted(out, key=lambda x: int(x[0].split('_')[1]))

    def text(self, note_id: str) -> Optional[str]:
        """The text of a tool-result Note by id, or of one of the worker's
        own notes by id or by the name it was written under."""
        note_id = self._mgr.named_notes.get(note_id or '', note_id or '')
        res = self._mgr.resource_registry.get(note_id) if NOTE_ID.fullmatch(note_id) else None
        if not res:
            return None
        props = res.get('properties') or {}
        if props.get('kind') not in (_TOOL_RESULT, _OWN_NOTE):
            return None
        return str(props.get('content') or '')

    def own_notes(self) -> List[Tuple[str, str]]:
        """The worker's own notes as (name, text), oldest first."""
        return [(str(p.get('note_name') or rid), str(p.get('content') or ''))
                for rid, p in self._notes(_OWN_NOTE)]

    def index(self) -> List[str]:
        """One line per tool-result Note: id, tool, size and its first words."""
        lines = []
        for rid, p in self._notes(_TOOL_RESULT):
            text = str(p.get('content') or '')
            head = ' '.join(text[:90].split())
            asked = str(p.get('source_value') or '')
            lines.append(f"{rid}  {p.get('source_skill')}"
                         + (f" ({asked[:60]})" if asked else '')
                         + f"  {len(text):,} chars: {head}")
        return lines

    def source_text(self) -> str:
        """What the worker's tools returned, for the quote check. A result
        that was an error or empty is left out: such a line often repeats the
        worker's own query, which is not a source."""
        texts = (str(p.get('content') or '') for _, p in self._notes(_TOOL_RESULT))
        return "\n".join(t for t in texts if not t.startswith(('ERROR:', 'EMPTY:')))

    def search(self, query: str, limit: int = 5) -> List[Tuple[str, float, str]]:
        """Passages nearest in meaning to `query`: (Note id, score, passage)."""
        if self._cid not in self._mgr.vector_stores:
            self._mgr.index_collection(self.name, self._cid, index_type='semantic')
        ok, results, err = self._mgr.search_collection(
            self.name, self._cid, query, limit=limit)
        if not ok:
            raise RuntimeError(err or 'search failed')
        return [(str((r.get('metadata') or {}).get('source_note_id') or '?'),
                 float(r.get('score') or 0.0), str(r.get('document') or ''))
                for r in results or []]

    # -- lifetime ----------------------------------------------------------

    def save(self) -> None:
        """Write the store to disk, so a restart can resume the task."""
        self._mgr.save_to_file()

    def delete(self) -> None:
        """Remove the whole store. Refuses any directory that is not a
        worker's own store."""
        d = self.dir
        if d.name != self.name or '-worker-' not in d.name or d.parent.name != 'resources':
            logger.error(f"workspace delete refused for {d}")
            return
        shutil.rmtree(d, ignore_errors=True)


# -- quote check -------------------------------------------------------------

# The QUOTE label as a worker may write it: any case, a list mark or a
# number before it; a number, a short bracketed note or emphasis marks after
# it. The repeat counts are bounded so a long run of marks cannot make the
# match slow.
_LABEL = (r'[^\w\n]{0,12}(?:\d{1,3}[.)][ \t]{0,4})?\*{0,3}[ \t]{0,4}(?i:quote)'
          r'(?:[ \t]{0,4}(?:\d{1,3}|\([^)\n]{0,24}\)|\[[^\]\n]{0,24}\]))?'
          r'[ \t]{0,4}\*{0,3}[ \t]{0,4}:[ \t]{0,4}\*{0,3}[ \t]{0,4}')
# An entry runs from its label to the next field of the answer form: a
# SOURCE or QUOTE label, a numbered CLAIM, or a section heading. It does not
# stop at a blank line, at a numbered line or at a line that merely begins
# "Claim:", because a quotation may contain any of them.
_QUOTE_ENTRY = re.compile(
    r'^' + _LABEL + r'(.+?)'
    r'(?=\n[^\w\n]{0,12}(?:\d{1,3}[.)][ \t]{0,4})?\*{0,3}[ \t]{0,4}(?i:source|quote)\b[^\n:]{0,28}:'
    r'|\n[^\w\n]{0,12}\d{1,3}[.)][ \t]{0,4}\*{0,3}[ \t]{0,4}(?i:claim)\b[^\n:]{0,8}:'
    r'|\n[ \t#*]{0,8}(?:FINDINGS|UNVERIFIED|GAPS|NOTES WRITTEN|QUOTE CHECK)\b'
    r'|\n[ \t#*]{0,8}GOAL[ \t*]*(?::|\r?$)|\Z)',
    re.MULTILINE | re.DOTALL)
# Anything that looks like a quotation label, for counting what was not read.
_ANY_LABEL = re.compile(r'(?i)\bquot(?:e|es|ation|ations)\b[^\n:\u2014-]{0,28}[:\u2014-]')
_OPEN, _CLOSE = '"\u201c\u201e\u00ab', '"\u201d\u201c\u00bb'
_JOIN = re.compile(r'"\s*(?:…|\.\.\.)\s*"|\[(?:…|\.\.\.)\]|…|\.\.\.')


def _plain(text: str) -> str:
    """Text with the differences that do not change wording removed:
    typographic quotes and dashes, markdown emphasis marks at the edge of a
    word, and runs of whitespace. Three of twelve verbatim quotations failed
    an exact match on 2026-11-27 for those reasons alone."""
    # A worker sometimes writes a quotation mark inside its report with a
    # backslash before it, as it would inside JSON (first live task,
    # 2026-11-27: `the \\"correctness\\" of the citation`).
    text = text.replace('\\"', '"').replace("\\'", "'")
    text = (text.replace('\u2018', "'").replace('\u2019', "'")
                .replace('\u201c', '"').replace('\u201d', '"')
                .replace('\u201e', '"').replace('\u00ab', '"').replace('\u00bb', '"')
                .replace('\u2013', '-').replace('\u2014', '-'))
    text = re.sub(r'(?<!\w)[*_`]+|[*_`]+(?!\w)', '', text)
    return re.sub(r'\s+', ' ', text).strip().lower()


def _quoted(value: str) -> str:
    """The quotation in a QUOTE entry. When the entry opens with a quotation
    mark, the text from that mark to the last closing mark, so a page
    reference after it is left out. Otherwise the whole entry: words the
    worker put before or around a quoted phrase are part of what it claims
    the source says."""
    value = value.strip()
    if value and value[0] in _OPEN:
        ends = [i for i, c in enumerate(value) if c in _CLOSE and i > 0]
        if ends:
            return value[1:ends[-1]]
    return value


def _cut(source: str, start: int, end: int) -> bool:
    """Whether source[start:end] is cut out of a longer word or number:
    "gain was 80." out of "gain was 80.8", ".8 percent" out of "80.8
    percent", "significant" out of "non-significant". Text in a script
    written without spaces is never treated as cut."""
    def word(c: str) -> bool:
        return c.isascii() and c.isalnum()
    before, after = source[max(0, start - 2):start], source[end:end + 2]
    first, last = source[start], source[end - 1]
    if before:
        b1 = before[-1]
        if word(first) and (word(b1) or (b1 in '.,-' and len(before) > 1
                                         and word(before[-2])
                                         and (b1 == '-' or first.isdigit()))):
            return True
        if first in '.,' and b1.isdigit() and end - start > 1 and source[start + 1].isdigit():
            return True
    if after:
        a1 = after[0]
        if word(last) and (word(a1) or (a1 in '.,-' and len(after) > 1
                                        and word(after[1])
                                        and (a1 == '-' or last.isdigit()))):
            return True
        if last in '.,' and a1.isdigit() and end - start > 1 and source[end - 2].isdigit():
            return True
    return False


def _has(source: str, piece: str) -> bool:
    """`piece` occurs in `source` at least once without being cut out of a
    longer word or number."""
    if not piece:
        return False
    at = source.find(piece)
    while at >= 0:
        if not _cut(source, at, at + len(piece)):
            return True
        at = source.find(piece, at + 1)
    return False


def check_quotes(report: str, source_text: str) -> List[Tuple[str, bool, int]]:
    """For each QUOTE entry in a worker's report: the quotation, whether all
    of its words are in the text the worker's tools returned, and how many
    separate passages it was joined from with ellipses (1 for an ordinary
    quotation). A joined quotation is found only if every passage is. This
    compares copied text with its source; it judges no meaning."""
    source = _plain(source_text)
    out = []
    for m in _QUOTE_ENTRY.finditer(report or ''):
        quote = _quoted(m.group(1))
        pieces = [p for p in (_plain(x).strip(' "\'') for x in _JOIN.split(quote)) if p]
        out.append((' '.join(quote.split()),
                    bool(pieces) and all(_has(source, p) for p in pieces),
                    len(pieces)))
    return out


def quote_counts(report: str, source_text: str) -> Tuple[int, int, int]:
    """(found, checked, labels not read as an entry): the counts the QUOTE
    CHECK block reports."""
    results = check_quotes(report, source_text)
    labels = len(_ANY_LABEL.findall(report or ''))
    return (sum(1 for _, f, _ in results if f), len(results),
            max(labels - len(results), 0))


def quote_check_block(report: str, source_text: str) -> str:
    """The lines the harness adds under a worker's report. '' when the report
    has no QUOTE label at all."""
    results = check_quotes(report, source_text)
    labels = len(_ANY_LABEL.findall(report or ''))
    if not labels:
        return ''
    lines = ["QUOTE CHECK (by the harness: each quotation above compared with "
             "the text this worker's tools returned)"]
    for n, (quote, found, pieces) in enumerate(results, 1):
        verdict = ('NOT FOUND' if not found else
                   'found' if pieces == 1 else
                   f'found, as {pieces} separate passages joined by the worker')
        lines.append(f"{n}. {verdict}: \"{quote[:70]}{'…' if len(quote) > 70 else ''}\"")
    missing = sum(1 for _, f, _ in results if not f)
    if results:
        lines.append(f"{len(results) - missing} of {len(results)} found."
                     + (" NOT FOUND means these exact words were not in the text "
                        "the worker's tools returned. Treat such a quotation as "
                        "unverified." if missing else ""))
    if labels > len(results):
        lines.append(f"{labels - len(results)} QUOTE label(s) in the report could "
                     f"not be read as an entry and were not checked. Treat those "
                     f"quotations as unchecked.")
    return "\n".join(lines)
