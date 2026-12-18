"""What a config with `reasoning_levels: model` sends to the local server.

The local server on port 5000 is swapped between Qwen3.8-Flash-Next (vLLM)
and GLM-5.3-Flash (TabbyAPI). The GLM chat template turns any effort other
than low or high, and a request that sends none, into "max". These tests read
the request body that reaches the wire, for a served model reported by a
faked /v1/models.
"""

import sys
from pathlib import Path

import pytest
import requests

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'src'))

from chat.backend import _ChatBackend               # noqa: E402
from chat.model_params import UnknownModel          # noqa: E402
from chat.subagents.subagent import Subagent        # noqa: E402

GLM = 'GLM-5.3-Flash-exl3-sc_2.10bpw'
QWEN = 'nvidia/Qwen3.8-Flash-Next-FP4-Local'


class _Resp:
    def __init__(self, payload, status=200):
        self._payload = payload
        self.status_code = status
        self.ok = status == 200
        self.text = ''
        self.reason = 'OK'

    def json(self):
        return self._payload


@pytest.fixture
def server(monkeypatch):
    """A fake port-5000 server: reports one model and records each body."""
    box = {'model': GLM, 'bodies': [], 'reply': 'an answer </end> trailing'}

    def fake_get(url, **kw):
        return _Resp({'data': [{'id': box['model'], 'max_model_len': 131072}]})

    def fake_post(url, **kw):
        box['bodies'].append(kw.get('json'))
        return _Resp({'choices': [{'finish_reason': 'stop',
                                   'message': {'content': box['reply']}}]})

    monkeypatch.setattr(requests, 'get', fake_get)
    monkeypatch.setattr(requests, 'post', fake_post)
    return box


def _backend(levels='model', **kw):
    return _ChatBackend(server='local', model='', base_url='http://127.0.0.1:5000',
                        reasoning_levels=levels, **kw)


def _send(server, backend, **kw):
    text = backend.chat([{'role': 'user', 'content': 'x'}], max_tokens=64, **kw)
    return server['bodies'][-1], text


def test_glm_reduced_call_sends_low_and_no_thinking_switch(server):
    body, _ = _send(server, _backend(), reasoning_effort='none')
    assert body.get('reasoning_effort') == 'low'
    assert 'chat_template_kwargs' not in body


def test_glm_default_call_sends_high(server):
    body, _ = _send(server, _backend())
    assert body.get('reasoning_effort') == 'high'
    assert 'thinking_token_budget' not in body


def test_glm_medium_raises_instead_of_becoming_max(server):
    with pytest.raises(RuntimeError, match='not allowed'):
        _send(server, _backend(), reasoning_effort='medium')
    assert server['bodies'] == []


def test_glm_stops_are_applied_client_side_only(server):
    body, text = _send(server, _backend(), stops=['</end>'])
    assert 'stop' not in body
    assert text == 'an answer '


def test_qwen_reduced_call_turns_thinking_off(server):
    server['model'] = QWEN
    body, _ = _send(server, _backend(), reasoning_effort='none')
    assert body.get('chat_template_kwargs') == {'enable_thinking': False}
    assert 'reasoning_effort' not in body


def test_qwen_default_call_sends_medium_and_keeps_wire_stops(server):
    server['model'] = QWEN
    body, _ = _send(server, _backend(), stops=['</end>'])
    assert body.get('reasoning_effort') == 'medium'
    assert body.get('stop') == ['</end>']


def test_without_the_flag_nothing_changes(server):
    """Claims-review configs do not set the flag and must send what they
    declare, including no effort at all."""
    body, _ = _send(server, _backend(levels=None), stops=['</end>'])
    assert 'reasoning_effort' not in body
    assert body.get('stop') == ['</end>']


def test_an_unlisted_served_model_raises(server):
    server['model'] = 'Qwen/Qwen3.8-27B'
    with pytest.raises(UnknownModel):
        _send(server, _backend())


def test_the_flag_and_a_baseline_cannot_both_be_set():
    with pytest.raises(RuntimeError, match='both set'):
        _backend(reasoning_effort='low')


def test_a_subagent_on_glm_keeps_its_low_ceiling(server, tmp_path):
    sub = Subagent(_backend(), tmp_path)
    assert sub.reasoning_effort == 'low'


def test_glm_reduced_call_gets_headroom_for_its_thinking(server):
    """An 8-token verdict probe returned empty on GLM, which cannot turn
    thinking off (5 of 5, 2026-11-13)."""
    body, _ = _send(server, _backend(), reasoning_effort='none')
    assert body.get('max_tokens') == 64 + 1024


def test_qwen_reduced_call_gets_no_headroom(server):
    server['model'] = QWEN
    body, _ = _send(server, _backend(), reasoning_effort='none')
    assert body.get('max_tokens') == 64


def test_enable_thinking_false_is_a_reduced_call(server):
    """The voice address check and assess ask for no thinking this way."""
    body, _ = _send(server, _backend(), enable_thinking=False)
    assert body.get('reasoning_effort') == 'low'
    assert body.get('max_tokens') == 64 + 1024
    assert 'chat_template_kwargs' not in body


def test_nemochonk_sends_capped_high_or_low_and_never_a_thinking_switch(server):
    """Mistral's vLLM fork answers chat_template_kwargs with a 400."""
    server['model'] = 'nemochonk'
    body, _ = _send(server, _backend())
    assert body.get('reasoning_effort') == 'high'
    assert body.get('thinking_token_budget') == 500
    body, _ = _send(server, _backend(), thinking_token_budget=200)
    assert body.get('thinking_token_budget') == 200
    for kw in ({'reasoning_effort': 'none'}, {'enable_thinking': False}):
        body, _ = _send(server, _backend(), stops=['</end>'], **kw)
        assert body.get('reasoning_effort') == 'low'
        assert 'chat_template_kwargs' not in body
        assert 'stop' not in body
        assert body.get('max_tokens') == 64 + 1024
        assert body.get('thinking_token_budget') == 250


def test_the_flag_is_refused_on_a_cloud_route(monkeypatch):
    monkeypatch.setenv('FAKE_KEY_FOR_TEST', 'x')
    with pytest.raises(RuntimeError, match='local server only'):
        _ChatBackend(server='local', model='glm-5p3-flash',
                     base_url='https://example.invalid/v1',
                     api_key='FAKE_KEY_FOR_TEST', reasoning_levels='model')
