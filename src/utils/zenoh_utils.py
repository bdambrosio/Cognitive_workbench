#!/usr/bin/env python3
"""
Zenoh utility functions for common operations across nodes.
"""

from datetime import datetime, timedelta
from typing import Any, Dict, Iterable, Optional
import json
import logging
import os
import random

logger = logging.getLogger('zenoh_utils')


def make_localhost_config():
    """Create a Zenoh config scoped to localhost only.

    Keeps multicast scouting for local peer discovery but restricts
    it to the loopback interface, preventing LAN cross-talk.

    CW_BUS_PORT, when set, is the discovery port. Processes with different
    values never see each other's messages, so two launchers can run side by
    side; the launcher sets it from a scenario's `port_offset`.
    """
    bus_port = os.environ.get('CW_BUS_PORT')
    import platform
    import zenoh
    config = zenoh.Config()
    if platform.system() == "Darwin":
        # macOS does not route multicast over the loopback interface by
        # default, so Zenoh's multicast scouting never discovers the other
        # sessions and the CLI reports the chat loop as unreachable. Use
        # gossip discovery with a fixed local rendezvous endpoint instead.
        #
        # Each session listens on BOTH the shared rendezvous port (7447) and
        # an ephemeral port. The first session to start binds 7447 and acts
        # as the rendezvous; the rest fail that bind (non-fatal) but still
        # listen on their ephemeral port and connect out to 7447. Gossip then
        # advertises every session's ephemeral endpoint so they form DIRECT
        # peer links. Listening only on 7447 is not enough: with --affect/
        # --canvas a bridge subprocess grabs 7447 first, leaving the CLI and
        # the agent as connect-only peers with no way to reach each other (a
        # plain peer does not relay between them). Verified: the 3-session
        # topology fails with 7447 alone and succeeds once the ephemeral
        # listen endpoint is added.
        config.insert_json5("scouting/multicast/enabled", "false")
        config.insert_json5("scouting/gossip/enabled", "true")
        rendezvous = bus_port or '7447'
        config.insert_json5("listen/endpoints",
                            f'["tcp/127.0.0.1:{rendezvous}", "tcp/127.0.0.1:0"]')
        config.insert_json5("listen/exit_on_failure", "false")
        config.insert_json5("connect/endpoints", f'["tcp/127.0.0.1:{rendezvous}"]')
        config.insert_json5("connect/exit_on_failure", "false")
    else:
        # Linux: loopback is "lo" and supports multicast scouting.
        config.insert_json5("scouting/multicast/interface", '"lo"')
        config.insert_json5("listen/endpoints", '["tcp/127.0.0.1:0"]')
        if bus_port:
            config.insert_json5("scouting/multicast/address",
                                f'"224.0.0.224:{bus_port}"')
    return config


def datetime_handler(obj):
    if isinstance(obj, datetime):
        return obj.isoformat()  # More standard format
    elif isinstance(obj, timedelta):
        return obj.total_seconds()
    else:
        return str(obj) 


def decode_zenoh_error_payload(reply_str: str) -> str:
    """Decode hex payload from Zenoh error messages.
    
    Args:
        reply_str: String representation of Zenoh reply object
        
    Returns:
        Formatted string with decoded error message, or empty string if decoding fails
    """
    try:
        # Look for hex values in the format [54, 69, 6d, 65, 6f, 75, 74]
        if 'slices: [[' in reply_str:
            start = reply_str.find('slices: [[') + 10
            end = reply_str.find(']]', start)
            if start > 8 and end > start:
                hex_str = reply_str[start:end]
                # Extract hex values and convert to ASCII
                hex_values = [int(x.strip(), 16) for x in hex_str.split(',')]
                decoded = ''.join([chr(x) for x in hex_values])
                return f" (decoded: '{decoded}')"
    except:
        pass
    return "" 


def zenoh_get_with_retry(session: Any,
                         key_expr: str,
                         payload: Optional[bytes] = None,
                         base_timeout: float = 1.0,
                         retries: int = 3,
                         backoff_factor: float = 2.0,
                         jitter: float = 0.1,
                         block_mode: bool = False,
                         block_timeout: float = 300.0) -> Optional[Dict[str, Any]]:
    """Perform a Zenoh get with exponential backoff and graceful fallback.

    Returns parsed JSON dict on first ok reply, or None on timeout/exhaustion.
    In block_mode, makes a single long attempt (intended for debugger breakpoints).
    """
    try:
        if block_mode:
            logger.warning(f"Zenoh get in BLOCK mode, timeout={block_timeout:.1f}s, key={key_expr[:60]}...")
            for reply in session.get(key_expr, payload=payload, timeout=block_timeout):
                if reply.ok:
                    try:
                        return json.loads(reply.ok.payload.to_bytes().decode('utf-8'))
                    except Exception as e:
                        logger.error(f"Failed to parse Zenoh reply JSON (block mode): {e}")
                        return None
            return None

        attempt = 0
        timeout = base_timeout
        while attempt < retries:
            attempt += 1
            try:
                if attempt > 1:  # Only log retries, not first attempt
                    logger.debug(f"Zenoh get retry {attempt}/{retries}, timeout={timeout:.2f}s, key={key_expr[:60]}...")
                replies: Iterable = session.get(key_expr, payload=payload, timeout=timeout)
                got_any = False
                for reply in replies:
                    got_any = True
                    if reply.ok:
                        try:
                            data = json.loads(reply.ok.payload.to_bytes().decode('utf-8'))
                            return data
                        except Exception as e:
                            logger.error(f"Failed to parse Zenoh reply JSON: {e}")
                            return None
                if not got_any and attempt == retries:  # Only log on final failure
                    logger.warning(f"No Zenoh replies after {retries} attempts for key={key_expr[:60]}...")
            except Exception as e:
                if attempt == retries:  # Only log error on final attempt
                    logger.error(f"Zenoh get error after {retries} attempts for key={key_expr[:60]}...: {e}")

            sleep_jitter = random.uniform(-jitter, jitter)
            timeout = max(0.1, timeout * backoff_factor + sleep_jitter)

        return None
    except Exception as e:
        logger.error(f"zenoh_get_with_retry fatal error: {e}")
        return None