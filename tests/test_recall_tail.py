"""The recall subagent can read the end of a long record.

From a live fault (2026-12-08): asked what was last discussed the night
before, the subagent read lines 1 to 50 of a 147,000-line conversation.txt
(messages from May), found the day by grep, which returns the earliest
matches, and ran out of steps walking forward. It had no way to read the
end of a file or to learn how long one was.
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'src'))

import chat.subagents.recall as rec  # noqa: E402


def _mem(tmp_path, body):
    d = tmp_path / 'memory'
    d.mkdir()
    (d / 'conversation.txt').write_text(body)
    return d


def test_tail_returns_the_last_lines_with_their_line_numbers(tmp_path):
    d = _mem(tmp_path, ''.join(f"message {i}\n" for i in range(1, 501)))
    out = rec._tool_read(d, 'conversation.txt', None, None, tail=3)
    assert out == "498|message 498\n499|message 499\n500|message 500\n"


def test_a_tail_longer_than_the_cap_keeps_the_end_and_says_the_start_was_cut(tmp_path):
    d = _mem(tmp_path, ''.join(f"{i} " + 'x' * 200 + "\n" for i in range(1, 501)))
    out = rec._tool_read(d, 'conversation.txt', None, None, tail=400)
    assert out.rstrip().endswith('500|500 ' + 'x' * 200)
    assert '101|101 ' not in out                 # the first line asked for did not fit
    assert out.startswith('…(the start of this range was cut')
    first = out.split('\n')[1]
    assert first.split('|')[0] == first.split('|')[1].split(' ')[0]   # a whole line, with its number


def test_list_gives_each_file_length_in_lines(tmp_path):
    d = _mem(tmp_path, "one\ntwo\nthree")        # no newline after the last line
    assert 'conversation.txt' in rec._tool_list(d)
    assert '\t3 lines\t' in rec._tool_list(d)
