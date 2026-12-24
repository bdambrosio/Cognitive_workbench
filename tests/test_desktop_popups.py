"""Which published messages get a desktop popup, and how much of the message
it shows (the rule agreed with Jill, 2026-12-24)."""

import json
import sys
from pathlib import Path
from types import MethodType
from unittest.mock import MagicMock

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'src'))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from chat.chat_loop import ChatLoop  # noqa: E402
from desktop_popups import Notifier, popup_for  # noqa: E402
from test_react_main_loop import Host  # noqa: E402

TEXT = 'The bank says the payment is late.'


def message(trigger, popup=None):
    m = {'type': 'say', 'text': TEXT, 'trigger': trigger}
    return m if popup is None else {**m, 'popup': popup}


@pytest.mark.parametrize('trigger, urgent', [
    ('schedule: PV battery check', True), ('dispatch: gguf-survey', False)])
@pytest.mark.parametrize('choice', [None, 'suppress', 'text'])
def test_pv_and_dispatch_results_cannot_be_silenced(trigger, urgent, choice):
    popup = popup_for(message(trigger, choice))
    assert popup.text == TEXT and popup.urgent is urgent


@pytest.mark.parametrize('trigger', [
    'schedule: Morning mail summary', 'sensor:mail-watcher',
    'concern: watch the bank'])
def test_other_unprompted_messages_show_text_only_when_she_chooses(trigger):
    unset = popup_for(message(trigger))
    assert unset.label == trigger and unset.text == ''
    assert popup_for(message(trigger, 'text')).text == TEXT
    assert popup_for(message(trigger, 'suppress')) is None


def test_a_reminder_shows_its_text_unless_she_suppresses_it():
    assert popup_for(message('reminder: a5')).text == TEXT
    assert popup_for(message('reminder: a5', 'suppress')) is None


@pytest.mark.parametrize('sender', ['User', 'Claude', 'Jack', 'Voice',
                                    'User@telegram:Bruce', ''])
def test_a_reply_to_someone_gets_no_popup(sender):
    assert popup_for(message(sender, 'text')) is None


def character(replies):
    """A ChatLoop whose turn, reply handling and publishing are the real ones;
    everything else it owns (memory, concerns, prompts) is a mock."""
    host = Host([json.dumps({'thought': 't', 'tool': 'respond', **r})
                 for r in replies])
    her = MagicMock()
    her.character_name, her._peers = 'Jill', []
    her.sent = []
    her._action_pub.put = lambda raw: her.sent.append(json.loads(raw))
    her._assign_turn_seq.return_value = 1
    her._take_background_results.return_value = []

    def react(source, text, orientation, **_):
        host._turn_popup = her._turn_popup
        result = host._run_react_loop(source, text, orientation)
        her._turn_popup = host._turn_popup
        return result

    her._run_react_loop = react
    for name in ('_process_user_turn', '_process_user_turn_inner', '_publish_say'):
        setattr(her, name, MethodType(getattr(ChatLoop, name), her))
    return her


def test_her_choice_applies_to_its_own_message_only():
    her = character([{'popup': 'suppress', 'text': 'first'},
                     {'text': 'second'},
                     {'popup': 'loud', 'text': 'third'}])
    for _ in range(3):
        her._process_user_turn('Jill', 'go', False, autonomous=True,
                               trigger='concern: x')
    assert [m['text'] for m in her.sent] == ['first', 'second', 'third']
    assert popup_for(her.sent[0]) is None
    assert popup_for(her.sent[1]) == popup_for(her.sent[2]) == ('concern: x', '', False)


def test_a_dispatch_result_in_another_turn_always_leaves_a_label():
    her = character([{'popup': 'suppress', 'text': 'the result'},
                     {'text': 'the result'}])
    her._take_background_results.return_value = [{'label': 'survey'}]
    for _ in range(2):
        her._process_user_turn('Jill', 'go', False, autonomous=True,
                               trigger='concern: x')
    assert [popup_for(m) for m in her.sent] == [('concern: x', '', False)] * 2


def test_a_popup_replaces_only_the_earlier_one_from_its_source(tmp_path, monkeypatch):
    """A stand-in notify-send logs its arguments and prints a new id."""
    log = tmp_path / 'calls'
    fake = tmp_path / 'notify-send'
    fake.write_text(f'#!/bin/sh\necho "$*" >> {log}\nwc -l < {log}\n')
    fake.chmod(0o755)
    monkeypatch.setenv('PATH', f'{tmp_path}:/usr/bin:/bin')
    notifier = Notifier('Jill')
    for trigger in ('schedule: PV battery check', 'concern: x',
                    'schedule: PV battery check'):
        notifier.show(trigger, popup_for(message(trigger)))
    first, other, again = log.read_text().splitlines()
    assert '--replace-id' not in first and '--replace-id' not in other
    assert '--replace-id=1 ' in again
