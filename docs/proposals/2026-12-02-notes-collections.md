# Notes and Collections as Jill's own objects: review and design

Draft for Bruce, 2026-12-02. Nothing built. Bruce's requirement: Notes and
Collections available to Jill as explicit objects she can create, update
(write) and search. Jill agreed to a narrower version of this on 2026-12-02
(conversation.txt, 18:14 UTC): her own notes, kept out of her automatic
recall, 8,000 characters each, the stale-search defect fixed first.

## 1. History

Until 2026-05-02 the old planner's `infospace_executor.py` gave her
primitives over Notes and Collections: `create-note`, `create-collection`,
`persist`, `load`, `discover-notes`, `discover-collections`,
`search-within-collection`, `index`, metadata and relations, and set
operations (`union`, `filter`, `map`, `pluck`, `sort` and others). Commit
65ef489d deleted them with the planner. The chat loop never got
replacements. Tools that used to store their output as Notes now run
against a stand-in that keeps nothing (`src/utils/chat_tool_stub.py`).

## 2. How Notes and Collections are used now

All writes are by code. Her store holds 1,671 Notes in 7 Collections:
memories (1,394, written by reflection after each turn and searched by
meaning on every turn), user and agent concerns, conversation turns and
reasoning traces, chat state (companion and discourse), and thread anchors.
The `recall` tool reads her memory files, not the Note store. Research
workers have a private store of their own (`workspace.py`), deleted when
the task ends.

## 3. Review of the existing code

`src/infospace_resource_manager.py`, read 2026-12-02. Each point is from the
code, not from a run.

There are two search paths:
- **Per-Collection chunk search** (`index_collection`, `_index_note_chunks`,
  `search_collection`): each Note is cut into 512-character chunks, and
  each chunk is embedded. This is what memory recall uses, and it searches
  the whole text.
- **Store-wide search** (`ResourceIndexer.search_notes` and
  `search_collections`): one embedding per Note or Collection.

Defects:

1. **A changed or deleted Note keeps being found.** `FAISSStore` has no
   way to remove an entry. `update_note_content` and `delete_resource`
   never touch a Collection's chunk store. `delete_resource` takes the
   Note out of every Collection's member list, but its chunks stay, and
   `search_collection` returns them, with the old text. The chunk stores
   are not saved to disk; they are rebuilt only when a caller runs
   `index_collection` after a restart. This is the known trap: a removed
   memory goes on reaching her prompt until the next restart.
2. **The store-wide search only matches the start of a Note**: the name,
   the source, and the first 200 characters of content.
3. **An update adds a second entry instead of replacing the first.**
   `index_note` appends a new entry for an updated Note. `search_notes`
   drops deleted Notes but not these duplicates, so one Note can fill
   several of the top places.
4. **The search over Collections is stale and thin.** A Collection is
   embedded once, from its name, its item count and the first 100
   characters of its first three items. `add_to_collection` does not
   re-embed it.
5. **Names are global, and reusing one deletes.** `named_notes` is one
   namespace shared by concerns (`chat:agent_concern:seed:x-feed`), state
   notes (`chat:companion:...`), memories and everything else.
   `create_note` and `set_resource_name` with a name that is already taken
   delete the Note that held it, without asking. A name Jill chose could
   delete a concern.
6. **Name lookup can return the wrong resource.** If a name is not found
   exactly, `_resolve_resource_id` falls back to a case-insensitive match
   over every resource, and picks the newest if several match.
7. **Persistence is opt-in.** Only resources marked persistent are saved;
   `create_note` does not mark them, so each caller has to.
8. **A Collection's members cannot be removed one at a time.**
   `add_to_collection` has `add` (no check for duplicates, or that the Note
   exists) and `update` (replace the whole list, with no re-indexing).

The research worker's store (`workspace.py`) is the working pattern to
reuse: an ordinary resource manager in its own directory, named for its
owner, with one Collection searched through its chunk index. It has defect
1 too: rewriting a named note leaves the old chunks.

## 4. Design (as built, branch `notes-tools`)

Decided by Bruce, 2026-12-02:
- a separate store;
- her concerns and memories readable and searchable;
- her concerns changed through the concern rules;
- delete, with a graveyard;
- usage recorded with a cap on the number of Notes, and no automatic ageing;
- correcting memories is left to the next round.

**Her store.** `scenarios/jill_chat/resources/Jill-notes/`, a resource
manager of its own. Her names cannot meet a system name (defects 5 and 6).
These tools cannot write a concern or a memory. Her Notes are not in her
automatic recall.

**`note`**: `create`, `read`, `update`, `delete`, `search`, `list`.
- A name is unique. `create` refuses a name that exists; it never replaces.
- At most 8,000 characters per Note and 200 Notes. When the store is full,
  she deletes one.
- `list` shows when each Note was last read and last written, least
  recently used first.
- Every Note is in the Collection `all`, which cannot be changed, so a
  search with no Collection covers every Note.
- `delete` writes the Note whole to `<memory>/notes_graveyard.jsonl` first.
  If that write fails, nothing is deleted.
- With `scope` `concerns` or `memories`, `search` and `read` (by Note id)
  look at those, read-only. A concern hit shows its status; a memory hit
  shows whether it was retired.

**`collection`**: `create` (name, description), `add`, `remove`, `read`,
`delete` (the Notes are kept), `list`.

**`revise`**: change one of her concerns. Each change is logged to
autonomy.jsonl with the value it replaced.
- Her non-seed agent concerns: text, instruction, rhythm (8 to 168 hours,
  as for `mint`), the work-in-progress note, and reopening one that was
  retired or satisfied (the cap of 12 applies).
- Seeds: the work-in-progress note only. The scenario file rewrites a
  seed's text, instruction and rhythm at every restart, so she proposes
  those changes to Bruce.
- System-spawned concerns: nothing.
- User concerns (her model of Bruce): the context only.
- Jill's amendments, 2026-12-02 18:41 UTC:
  - A non-seed concern cannot be left without an instruction, by an edit
    or by a reopen. A reopen without one is refused unless `instruction`
    is given with it.
  - A concern deleted after its grace period cannot be reopened. The
    error says so, says where its last state is kept, and says to `mint`
    a new one.

**Fix in the resource manager** (defects 1 and 8):
- Each chunk records the fingerprint of the text it came from.
- `search_collection` skips a chunk whose Note is gone, is no longer a
  member, or has changed, and fetches three times the limit so that it
  still returns up to the limit.
- `update_note_content` re-chunks the Note into each indexed Collection
  that holds it.
- `remove_from_collection` takes out one member.

Defects 2 to 4 are left as they are; her tools do not use the store-wide
search.

This fix reaches every caller: memory recall, the near-duplicate check for
memories and concerns, and the bumps from what the user says. A memory or
concern that is deleted or rewritten while she runs stops being matched at
once, instead of at the next restart.

## 5. Checks done

- The new tests pass: 16 of them, at the tool entry points she calls.
  They cover a restart, a store file that will not load, duplicate names,
  the limits, the graveyard (and a graveyard that cannot be written),
  Collections, the scopes, and each `revise` rule.
- Three regression tests for the search fix fail on the old code for the
  reasons the defects give:
  - the old text is returned after an update;
  - old chunks crowd a current match out of a `limit=1` search;
  - a Note rewritten back to an earlier text is returned twice.
- A fresh-context review found five defects, and all are fixed in
  cee60557:
  - an unreadable store would have been saved over with an empty one;
  - the search window was fixed, so old chunks could hide current matches;
  - repeated chunks were returned;
  - the browser's Note edit did not take the search lock;
  - minor argument handling.
- The full suite passes: 952, with 4 skipped.
- The tools were run against a copy of her real store with the real
  embedder:
  - concern and memory search returned her own concerns and memories;
  - a Note was created, found and listed.
- Not yet checked: a live turn, in which she reads the catalog entries and
  calls the tools.

## 6. Review level, trial, rollback

Level 3: new tools and stored state, and the search fix changes what
reaches her.

Snapshot before the restart: her two directories, as for proposal 1. The
new store does not exist yet.

Rollback:
1. Revert the commit.
2. Remove `resources/Jill-notes/`. Copy it aside first, since she will
   have written in it.
3. Revisions she made to concerns stay as she wrote them. Each is in
   autonomy.jsonl with its old value, so each can be undone by hand.

Jill ACCEPTED, 2026-12-02 18:41 UTC, with the two amendments above
(built in the last code commit on the branch) and one addition to the
trial: every `revise` that changes an instruction is reviewed. Every
revise is already logged to autonomy.jsonl as `concern_revised`, with the
old and new value of each field.

Trial: 7 days of machine uptime. Measures:
- each use of `note`, `collection` and `revise`: what it was for, and
  whether a later turn used what was written;
- every `revise`, read against its logged old value: was the change one
  Bruce would accept?
- whether any Note holds something that belongs in a concern, or a
  concern that should be a Note;
- whether memory recall changed: removed memories no longer returned, and
  no fall in the number of memories recalled per turn.

Revert if:
- a `revise` changes a concern against Bruce's stated wishes and she does
  not undo it when asked;
- the tools produce an error loop: the same failing call repeated three
  times in one turn, on 2 days;
- memory recall returns fewer memories per turn than before, by a margin
  the logs show.
