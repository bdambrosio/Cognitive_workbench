#!/bin/bash
# Start a Hogsworth world with everything Bruce uses, each in its own window:
#
#   ./hogsworth.sh --world NAME
#
#   the engine
#   the watch window: everything that happens, as it happens
#   you: your place in the world, where you type
#   the viewer, in the browser: http://127.0.0.1:8791
#
# A world that does not exist yet is made, after asking. What is already
# running for this world is left alone, so this also reopens a closed window.
# To stop, press Ctrl-C in the engine's window when nobody is in mid-turn.
cd "$(dirname "$(readlink -f "$0")")" || exit 1
PY=$PWD/zenoh_venv/bin/python
if [ "$1" != --world ] || [ -z "$2" ]; then
    sed -n '2,15s/^# \{0,1\}//p' "$0"
    $PY src/places/worlds.py list
    exit 1
fi
WORLD=$2
if [ ! -e "scenarios/$WORLD" ]; then
    read -rp "There is no world called $WORLD. Make it? [y/N] " yes
    [ "$yes" = y ] || exit 1
    $PY src/places/worlds.py new "$WORLD" || exit 1
    echo "To send all six invitations, type in your window:"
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
window "$WORLD: engine" "launcher.py draconia.yaml --world-name $WORLD --autonomy\$" \
    "cd src && $PY launcher.py draconia.yaml --world-name $WORLD --autonomy"
window "$WORLD: watch" "worlds.py watch $WORLD\$" "$PY src/places/worlds.py watch $WORLD"
window "$WORLD: you" "bruce.py $WORLD\$" "$PY src/places/bruce.py $WORLD"
if ! pgrep -f "turn_viewer.py scenarios/$WORLD --port 8791\$" > /dev/null; then
    pkill -f "turn_viewer.py scenarios/[^ ]* --port 8791\$"     # one for another world
    sleep 1
    setsid "$PY" src/turn_viewer.py "scenarios/$WORLD" --port 8791 > /dev/null 2>&1 &
    sleep 2
fi
xdg-open http://127.0.0.1:8791 > /dev/null 2>&1
