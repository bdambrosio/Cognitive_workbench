#!/bin/bash
# Start a Hogsworth world with everything Bruce uses, each in its own window:
#
#   ./hogsworth.sh --world NAME
#
#   the watch window: everything that happens, as it happens. The engine runs
#     behind it and writes what it has to say to scenarios/NAME/engine.txt
#   you: your place in the world, where you type
#   the viewer, in the browser: http://127.0.0.1:8791
#
# A world that does not exist yet is made, after asking. What is already
# running for this world is left alone, so this also reopens a closed window.
# To stop, press Ctrl-C once in the watch window and wait until it says
# (ended): everybody finishes what they are at, up to 3 minutes. Only then
# start it again. Pressing it again changes nothing. Closing the watch window
# stops the world in the same way.
cd "$(dirname "$(readlink -f "$0")")" || exit 1
PY=$PWD/zenoh_venv/bin/python

# What runs in the watch window.
if [ "$1" = --engine ]; then
    SAYS=$PWD/scenarios/$2/engine.txt
    # In a session of its own, so that Ctrl-C reaches it only through `stop`.
    (cd src && exec setsid "$PY" launcher.py draconia.yaml --world-name "$2" --autonomy >> "$SAYS" 2>&1) &
    engine=$!
    "$PY" src/places/worlds.py watch "$2" &
    watch=$!
    stopping=
    stop() {
        # Only the first counts: the launcher takes a second one as "at once",
        # and a window that is closed says so more than once.
        if [ "$stopping" ]; then
            printf '\nStill finishing, please wait.\n'
            return
        fi
        stopping=yes
        printf '\nFinishing what is under way and saving, up to 3 minutes. Please wait for (ended).\n'
        kill -INT $engine
    }
    trap stop INT TERM HUP
    while kill -0 $engine 2> /dev/null; do wait $engine; done
    kill $watch
    if [ ! "$stopping" ]; then
        printf '\nTHE ENGINE HAS STOPPED BY ITSELF. Its last words:\n'
        tail -n 15 "$SAYS"
    fi
    exit
fi

if [ "$1" != --world ] || [ -z "$2" ]; then
    sed -n '2,17s/^# \{0,1\}//p' "$0"
    $PY src/places/worlds.py list
    exit 1
fi
WORLD=$2
if [ ! -e "scenarios/$WORLD" ]; then
    read -rp "There is no world called $WORLD. Make it? [y/N] " yes
    [ "$yes" = y ] || exit 1
    $PY src/places/worlds.py new "$WORLD" || exit 1
    echo "To send all the invitations, type in your window:"
    echo "    /post scenarios/$WORLD/letters/invitation_*.txt"
fi

# window TITLE WHAT_RUNS COMMAND: opens it, unless WHAT_RUNS is running
window() {
    if pgrep -f "$2" > /dev/null; then
        echo "$1: already running"
    else
        gnome-terminal --window --title="$1" -- bash -c "$3; echo; echo '(ended)'; exec bash"
    fi
}
window "$WORLD: watch" "launcher.py draconia.yaml --world-name $WORLD --autonomy\$" "./hogsworth.sh --engine $WORLD"
window "$WORLD: you" "bruce.py $WORLD\$" "$PY src/places/bruce.py $WORLD"
if ! pgrep -f "turn_viewer.py scenarios/$WORLD --port 8791\$" > /dev/null; then
    pkill -f "turn_viewer.py scenarios/[^ ]* --port 8791\$"     # one for another world
    sleep 1
    setsid "$PY" src/turn_viewer.py "scenarios/$WORLD" --port 8791 > /dev/null 2>&1 &
    sleep 2
fi
xdg-open http://127.0.0.1:8791 > /dev/null 2>&1
