"""Jill: the core with what only she has.

    desk.py      her world: a person at a screen, who talks with her
    user.py      that person's concerns, and what came of what she did for them
    schedule.py  what he has asked for at set times
    code.py      the code that she can read
    peers.py     other agents on this machine, and what she says to them
    reflection.py  what she keeps of a turn once it is over
    words.py     her own words for things
    rules.py     rules on which she and the Hogsworth characters still differ. Each
                 stays here until one form of it has been tested on both
"""
from chat.actions import ActionsMixin
from chat.claims import ClaimsMixin
from chat.threads import ThreadsMixin
from core.extensions.jill.code import Code
from core.extensions.jill.desk import Desk
from core.extensions.jill.peers import Peers
from core.extensions.jill.reflection import Reflection
from core.extensions.jill.rules import Rules
from core.extensions.jill.schedule import Schedule
from core.extensions.jill.user import User
from core.extensions.jill.words import Words
from core.loop import ChatLoop


class Jill(Desk, User, Words, Rules, Reflection, Schedule, Peers, Code,
           ActionsMixin, ClaimsMixin, ThreadsMixin, ChatLoop):
    pass
