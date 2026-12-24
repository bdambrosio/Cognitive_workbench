"""Which published messages get a desktop popup, and how much of the message
it shows (the rule agreed with Jill, 2026-12-24)."""

import json
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'src'))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from chat.zenoh_io import ZenohMixin  # noqa: E402
from desktop_popups import popup_for  # noqa: E402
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
    'concern: watch the bank', 'reminder: a5'])
def test_other_unprompted_messages_show_text_only_when_she_chooses(trigger):
    unset = popup_for(message(trigger))
    assert unset.label == trigger and unset.text == ''
    assert popup_for(message(trigger, 'text')).text == TEXT
    assert popup_for(message(trigger, 'suppress')) is None


@pytest.mark.parametrize('sender', ['User', 'Claude', 'Jack', 'Voice',
                                    'User@telegram:Bruce', ''])
def test_a_reply_to_someone_gets_no_popup(sender):
    assert popup_for(message(sender, 'text')) is None


@pytest.mark.parametrize('written, published', [
    ('suppress', 'suppress'), ('text', 'text'), ('loud', None)])
def test_her_choice_is_published_and_kept_out_of_the_reply(written, published):
    class Character(Host, ZenohMixin):
        pass

    class Topic:
        def put(self, raw):
            self.sent = json.loads(raw)

    her = Character([json.dumps({'thought': 't', 'tool': 'respond',
                                 'popup': written, 'text': TEXT})])
    her._turn_popup = None
    her._action_pub = Topic()
    reply, *_ = her._run_react_loop('Tester', 'go', None)
    her._publish_say(reply, trigger='concern: x', popup=her._turn_popup)
    assert her._action_pub.sent['text'] == TEXT
    assert her._action_pub.sent.get('popup') == published
