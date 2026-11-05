"""last_finish_reason is the finish reason of the last call on the calling
thread. The post-turn pass shares the backend with the turn loop; a reader
that checked a shared attribute after its own call could see the other
thread's result. The companion update refuses to store a model cut off at
the token ceiling on this value (2026-11-05), so a shared attribute could
have stored the runaway it refuses."""
import os
import sys
import threading
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))
from chat.backend import _ChatBackend


def test_another_threads_call_does_not_change_what_this_thread_reads():
    backend = _ChatBackend(server='local', model='Qwen3.8-27B',
                           base_url='http://127.0.0.1:1')
    backend.last_finish_reason = 'length'
    seen_on_other = {}

    def other():
        seen_on_other['before'] = backend.last_finish_reason
        backend.last_finish_reason = 'stop'
        seen_on_other['after'] = backend.last_finish_reason

    t = threading.Thread(target=other)
    t.start()
    t.join()

    assert seen_on_other == {'before': None, 'after': 'stop'}
    assert backend.last_finish_reason == 'length'
