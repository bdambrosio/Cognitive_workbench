"""Where the model's reasoning of each kind of character ends up."""
import json
import logging
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'src'))

from chat.backend import _ChatBackend  # noqa: E402
from chat.chat_loop import ChatLoop  # noqa: E402


@pytest.mark.parametrize('chat, in_log, in_file', [
    ({}, True, False),                                                       # Jill
    ({'lived_sensors': {'surroundings': 'recall'}}, False, False),            # has not been asked
    ({'lived_sensors': {'surroundings': 'recall'}, 'save_reasoning': True}, False, True),
])
def test_reasoning_goes_only_where_the_character_was_told(tmp_path, monkeypatch, caplog, chat, in_log, in_file):
    monkeypatch.setattr(ChatLoop, '_memory_dir', lambda self: tmp_path)
    monkeypatch.setattr(_ChatBackend, '_post_adapting', lambda *a, **k: SimpleNamespace(ok=True, json=lambda: {
        'choices': [{'finish_reason': 'stop', 'message': {'content': 'Good evening.', 'reasoning': 'A nod would do.'}}]}))
    her = ChatLoop('Someone', {
        'llm_config': {'server_url': 'http://127.0.0.1:9', 'model': 'nvidia/Qwen3.8-Flash-Next-FP4-Local'}, 'chat': chat})
    caplog.clear()

    with caplog.at_level(logging.INFO, logger='chat_loop'):
        assert her.backend.chat([{'role': 'user', 'content': 'Hello'}], max_tokens=50) == 'Good evening.'

    assert ('Good evening.' in caplog.text) is in_log
    assert ('A nod would do.' in caplog.text) is in_log
    f = tmp_path / 'model_reasoning.jsonl'
    assert [json.loads(line)['reasoning'] for line in f.read_text().splitlines()] == ['A nod would do.'] if in_file else not f.exists()


def test_a_private_log_quotes_no_character_and_still_says_that_something_is_wrong():
    import launcher
    line = lambda name, level: logging.LogRecord(name, level, '/src/chat/concerns.py', 7, 'no match for %r', ('I sold the ring',), None)
    out = []
    for record in (line('chat_loop', logging.INFO), line('chat_loop', logging.WARNING), line('chat_loop', logging.ERROR)):
        if launcher.without_words(record):
            out.append(record.getMessage())
    assert len(out) == 2 and 'I sold the ring' not in out[0] and 'concerns.py:7' in out[0]
