"""cap_discourse_state — the ceiling that keeps the discourse state from
becoming most of every prompt (see chat_loop._DISCOURSE_STATE_MAX_CHARS)."""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from chat.chat_loop import cap_discourse_state  # noqa: E402


def _state(n, body="agreement text that is reasonably long " * 3):
    head = "DISCOURSE STATE (segment 0-19):\n\nCURRENT AGREEMENTS:"
    return head + "\n" + "\n".join(f"- {i:03d} {body}" for i in range(n))


def test_under_limit_is_untouched():
    s = _state(3)
    assert cap_discourse_state(s, limit=10000) == s


def test_over_limit_drops_oldest_first_and_fits():
    s = _state(400)
    out = cap_discourse_state(s, limit=10000)
    assert len(out) <= 10000
    kept = [l for l in out.split("\n") if l.startswith("- ")]
    assert kept, "everything was dropped"
    # Oldest-first: the survivors are the tail of the original.
    assert kept[-1].startswith("- 399")
    assert not any(l.startswith("- 000") for l in kept)


def test_pruning_is_announced_not_silent():
    out = cap_discourse_state(_state(400), limit=10000)
    assert "older entries pruned" in out
    # The count is real, not a placeholder.
    kept = sum(1 for l in out.split("\n") if l.startswith("- "))
    assert f"[{400 - kept} older entries pruned" in out


def test_headers_survive_even_when_most_bullets_go():
    out = cap_discourse_state(_state(400), limit=1500)
    assert out.startswith("DISCOURSE STATE (segment 0-19):")
    assert "CURRENT AGREEMENTS:" in out
    assert len(out) <= 1500


def test_nothing_droppable_keeps_headers_rather_than_crashing():
    """No bullet lines means nothing the cap is allowed to remove. It must
    return the state intact rather than truncate mid-header or raise."""
    s = "DISCOURSE STATE (segment 0-1):\n\nCURRENT AGREEMENTS:\n[none]"
    out = cap_discourse_state(s, limit=10)   # limit is unreachable here
    assert out == s


def test_earlier_notices_do_not_accumulate():
    """Regression, 2026-10-20: each cap appended a notice, only bullets were
    prunable, and the reflection pass carried every notice forward. The User
    state reached 492 notices and no bullets: every agreement was pruned on
    arrival. Copied notices must be removed, the result must fit, and the
    newest agreements must survive."""
    notice = ("[3 older entries pruned to keep this state under 10000 characters; "
              "they are not lost from memory, only from this summary.]")
    head = "DISCOURSE STATE (segment 0-19):\n\nCURRENT AGREEMENTS:\n\nKEY DECISIONS MADE:"
    s = head + "\n" + "\n".join([notice] * 492) + "\n" + "\n".join(
        f"- {i:03d} agreement text that is reasonably long" for i in range(30))
    out = cap_discourse_state(s, limit=10000)
    assert len(out) <= 10000
    assert out.count("older entries pruned") <= 1
    assert "- 029 agreement" in out


def test_a_copied_notice_in_a_short_state_is_removed():
    """Under the limit, a notice carried forward from an earlier cap is
    still removed: it describes a pruning that no longer applies."""
    s = ("DISCOURSE STATE (segment 0-1):\n\nCURRENT AGREEMENTS:\n- one\n\n"
         "[2 older entries pruned to keep this state under 10000 characters; "
         "they are not lost from memory, only from this summary.]")
    assert cap_discourse_state(s, limit=10000) == (
        "DISCOURSE STATE (segment 0-1):\n\nCURRENT AGREEMENTS:\n- one")


def test_new_agreements_survive_a_long_decisions_section():
    """Regression, 2026-12-21: bullets were dropped from the top of the whole
    text, and the agreements section comes first, so every agreement was
    removed before any decision. Once decisions alone filled the limit, a
    newly written agreement never reached the next turn."""
    s = ("DISCOURSE STATE (segment 0-19):\n\nCURRENT AGREEMENTS:\n"
         + "\n".join(f"- agreement {i} " + "a" * 200 for i in range(3))
         + "\n\nKEY DECISIONS MADE:\n"
         + "\n".join(f"- decision {i:02d} " + "d" * 330 for i in range(40)))
    out = cap_discourse_state(s, limit=10000)
    assert len(out) <= 10000
    agreements, decisions = out.split("KEY DECISIONS MADE:")
    assert [i for i in range(3) if f"- agreement {i} " in agreements] == [0, 1, 2]
    # The decisions give way, oldest first.
    assert "- decision 39 " in decisions
    assert "- decision 00 " not in decisions


def test_a_long_agreements_section_does_not_remove_the_decisions():
    """At normal entry sizes neither section empties the other: the larger
    one is cut."""
    s = ("DISCOURSE STATE (segment 0-19):\n\nCURRENT AGREEMENTS:\n"
         + "\n".join(f"- agreement {i:02d} " + "a" * 330 for i in range(40))
         + "\n\nKEY DECISIONS MADE:\n- decision 0 " + "d" * 330)
    out = cap_discourse_state(s, limit=10000)
    assert len(out) <= 10000
    assert "- decision 0 " in out
    assert "- agreement 39 " in out and "- agreement 00 " not in out


def test_the_larger_section_is_measured_in_characters_not_entries():
    """Many short agreements and a few long decisions: the decisions take up
    the space, so the oldest decision goes and every agreement stays."""
    s = ("DISCOURSE STATE (segment 0-19):\n\nCURRENT AGREEMENTS:\n"
         + "\n".join(f"- agreement {i:02d}" for i in range(30))
         + "\n\nKEY DECISIONS MADE:\n"
         + "\n".join(f"- decision {i} " + "d" * 1500 for i in range(8)))
    out = cap_discourse_state(s, limit=10000)
    assert len(out) <= 10000
    assert all(f"- agreement {i:02d}" in out for i in range(30))
    assert "- decision 0 " not in out and "- decision 7 " in out
