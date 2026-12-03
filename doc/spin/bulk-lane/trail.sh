#!/bin/sh
# usage: trail.sh <name>: replay the trail of out/<name> (of out/<name>/short
# when a shortened liveness trail exists), labelled steps only.
# "<<<<<START OF CYCLE>>>>>" marks where a liveness trail starts to repeat.
d="$(dirname "$0")/out/$1"
[ -f "$d/short/bulk-lane.pml.trail" ] && d=$d/short
cd "$d" || exit 1
spin -t $(cat flags) bulk-lane.pml 2>&1 | grep -E "^ *P[0-9]|START OF CYCLE|assert|trail ends|invalid end" | sed 's/^ *//'
