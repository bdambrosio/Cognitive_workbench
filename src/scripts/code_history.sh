#!/bin/bash
# Write docs/code-history.txt.gz: the git history of src/chat and docs, with
# patches. For characters whose tools may not open git, because git also holds
# old copies of the character sheets (see exec_scope in scenarios/draconia.yaml).
# A commit that also changed anything in scenarios/ keeps its patch here, but
# its message is left out, since the message may describe a sheet.
# Compressed so that a text search of docs/ does not match the whole history.
# Run it again after commits: the file is not updated by itself.
set -euo pipefail
cd "$(dirname "$0")/../.."
paths=(src/chat docs)
out=docs/code-history.txt.gz
tmp=$(mktemp "$out.XXXX"); trap 'rm -f "$tmp"' EXIT
{
  echo "History of ${paths[*]}, newest first, to commit $(git rev-parse --short HEAD), written $(date '+%Y-%m-%d %H:%M')."
  echo "Later changes are not here."
  git rev-list HEAD -- "${paths[@]}" | while read -r c; do
    echo; git show -s --format='==== commit %h  %ad  %an' --date=iso "$c"
    if git show --format= --name-only "$c" | grep -q '^scenarios/'; then
      echo '(message left out: the commit also changed scenarios/)'
    else
      git show -s --format=%B "$c"
    fi
    git show --format= --no-ext-diff "$c" -- "${paths[@]}"
  done
} | gzip > "$tmp"
chmod 644 "$tmp"; mv "$tmp" "$out"; trap - EXIT
ls -l "$out"
