#!/usr/bin/env bash
# Copy scenarios/jill_chat to /data (a separate drive) and keep the newest four
# dated copies. An old copy is removed only after the new one has been checked.
# Run daily by the user timer jill-backup.timer, with fourteen copies kept. It
# is personal data: it goes to /data only, never into git.
#
# The daily timer places-backup.timer uses it for scenarios/draconia_chat, with
# sixty copies kept.
#
#   src/scripts/backup_jill.sh [source folder] [backup folder on /data] [copies kept]
set -euo pipefail

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
SOURCE="${1:-$REPO/scenarios/jill_chat}"
DEST="${2:-/data/jill_backup}"
KEEP="${3:-4}"
TRIES=5

fail() {
    echo "$(date '+%F %T') FAILED: $1" >&2
    notify-send -u critical "Backup of $(basename "$SOURCE") failed" "$1" || true
    exit 1
}

mountpoint -q /data || fail "/data is not mounted"
[[ "$DEST" == /data/* ]] || fail "$DEST is not on /data"
[[ -d "$SOURCE" ]] || fail "$SOURCE does not exist"

NAME="$(basename "$SOURCE")"
NEW="$DEST/$(date +%F)"
PARTIAL="$DEST/partial"
if [[ -d "$NEW" ]]; then
    echo "$(date '+%F %T') $NEW already exists; nothing to do"
    exit 0
fi
mkdir -p "$PARTIAL"
chmod 700 "$DEST"

# Jill may be writing while this runs. Copy, then compare every file by
# checksum; if anything changed meanwhile, copy again.
ok=no
for try in $(seq "$TRIES"); do
    # rsync exits 24 when a file went away during the copy; the comparison
    # decides whether that matters.
    rsync -a --delete "$SOURCE" "$PARTIAL/" || [[ $? -eq 24 ]] || fail "the copy stopped with an error"
    if differs="$(rsync -anc --delete --itemize-changes "$SOURCE" "$PARTIAL/")" && [[ -z "$differs" ]]; then
        ok=yes
        break
    fi
    [[ "$try" -eq "$TRIES" ]] || sleep "${RETRY_WAIT:-60}"
done
[[ "$ok" == yes ]] || fail "the copy did not match after $TRIES tries; earlier copies were kept"
mv "$PARTIAL" "$NEW"
echo "$(date '+%F %T') saved $NEW, $(find "$NEW" -type f | wc -l) files, $(du -sh "$NEW" | cut -f1)"

# Only folders named as a date are ever removed.
mapfile -t dated < <(find "$DEST" -mindepth 1 -maxdepth 1 -type d -regextype posix-extended \
    -regex '.*/[0-9]{4}-[0-9]{2}-[0-9]{2}' | sort -r)
for old in "${dated[@]:$KEEP}"; do
    rm -rf -- "$old"
    echo "$(date '+%F %T') removed $old"
done
