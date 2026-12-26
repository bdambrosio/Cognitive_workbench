"""What a hosted model file's settings do to a launch and to a request."""
import sys
from pathlib import Path

import pytest
import requests

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'src'))

from chat.backend import backend_from_llm_config        # noqa: E402
import launcher                                         # noqa: E402

HOSTED = {'server': 'local', 'model': 'accounts/fireworks/models/glm-5p3-flash',
          'vllm_url': 'https://example.invalid/v1', 'api_key': 'FAKE_KEY',
          'reasoning_effort': 'medium'}


@pytest.fixture
def sent(monkeypatch):
    """The bodies posted; every reply is one word."""
    bodies = []

    class Reply:
        status_code, ok, text = 200, True, ''

        def json(self):
            return {'choices': [{'finish_reason': 'stop',
                                 'message': {'content': 'yes'}}]}

    monkeypatch.setenv('FAKE_KEY', 'not-a-real-key')
    monkeypatch.setattr(requests, 'post',
                        lambda url, **kw: bodies.append(kw['json']) or Reply())
    return bodies


@pytest.mark.parametrize('settings, effort, limit', [
    ({}, 'low', 8),
    ({'reduced_effort': 'none'}, 'none', 8),
    ({'reduced_effort': 'low', 'reduced_headroom': 1024}, 'low', 1032),
])
def test_a_no_thinking_call_follows_the_model_file(sent, settings, effort, limit):
    backend = backend_from_llm_config({**HOSTED, **settings})
    ask = [{'role': 'user', 'content': 'x'}]
    for declined in ({'reasoning_effort': 'none'}, {'enable_thinking': False}):
        backend.chat(ask, max_tokens=8, **declined)
        assert (sent[-1]['reasoning_effort'], sent[-1]['max_tokens']) == (effort, limit)
    backend.chat(ask, max_tokens=8)
    assert (sent[-1]['reasoning_effort'], sent[-1]['max_tokens']) == ('medium', 8)


def test_model_flag_moves_every_character_or_refuses(monkeypatch):
    monkeypatch.setenv('FIREWORKS_API_KEY', 'not-a-real-key')
    scenario = {'characters': {'A': {'llm_config': {'reasoning_levels': 'model'}},
                               'B': {}}}
    launcher.use_hosted_model(scenario, 'fw_glm53flash')
    for character in scenario['characters'].values():
        assert character['llm_config']['model'].endswith('glm-5p3-flash')
        assert 'reasoning_levels' not in character['llm_config']
    with pytest.raises(ValueError, match='fw_glm53flash'):
        launcher.use_hosted_model(scenario, 'qwen_local')      # a local file
    monkeypatch.delenv('FIREWORKS_API_KEY')
    with pytest.raises(RuntimeError, match='FIREWORKS_API_KEY'):
        launcher.use_hosted_model(scenario, 'fw_glm53flash')
