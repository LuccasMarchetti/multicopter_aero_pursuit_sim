#!/usr/bin/env bash
# Copy recorded sessions and studies into the data archive: never overwrites, never deletes.
#
#   tools/archive_datasets.sh [SOURCE ...]
#
# SOURCE: a datasets folder, local or [user@]host:path (default: this repository's datasets/).
# Archive: $AERO_ARCHIVE, default ~/aero_data on luccas-X99 and luccas@100.114.65.33:aero_data
# elsewhere. Each source lands in <archive>/<host>/<folder holding datasets>/, so sessions of two
# machines never collide. A source and the archive cannot both be remote.
set -euo pipefail

repo=$(cd "$(dirname "$0")/.." && pwd)
if [ "$(hostname)" = luccas-X99 ]; then default=$HOME/aero_data; else default=luccas@100.114.65.33:aero_data; fi
dest=${AERO_ARCHIVE:-$default}
[ $# -gt 0 ] || set -- "$repo/datasets"

for src in "$@"; do
  src=${src%/}
  if [[ $src == *:* ]]; then host=${src%%:*}; host=${host#*@}; path=${src#*:}; else host=$(hostname); path=$src; fi
  [ "$(basename "$path")" = datasets ] || { echo "skip $src: not a datasets folder" >&2; continue; }
  target=$dest/$host/$(basename "$(dirname "$path")")
  if [[ $target == *:* ]]; then ssh "${target%%:*}" mkdir -p "${target#*:}"; else mkdir -p "$target"; fi
  echo "== $src -> $target"
  rsync -a --ignore-existing --info=stats1 "$src/" "$target/datasets/"
  changed=$(rsync -anc --out-format='%n' "$src/" "$target/datasets/" | grep -v '/$' || true)
  if [ -n "$changed" ]; then
    echo "differs from the archive (changed after archiving or still recording; archive kept):" >&2
    echo "$changed" | head -20 >&2
  fi
done
