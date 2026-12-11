#!/bin/sh
# usage: [MODE=safety|live|livenw|wlive|lgrant] [MEMLIM=MB] [TMO=s] [DEPTH=n] [SHORT_TMO=s] [MODEL=file] run.sh <name> <spin -D flags...>
# One configuration of lane-bw.pml, in out/<name>/ with the model as run.
#  MODE=safety (default): assertions + invalid end states, breadth first
#                         (a trail is a shortest one).
#  MODE=ltl:<name>: the ltl <name> of the model, the same way.
#  MODE=live|livenw|wlive|lgrant: ltl p_live | p_live_nw | p_wlive |
#                         p_lgrant under weak fairness (pan -a -f), depth first.
# A liveness run which finds a cycle is searched again in out/<name>/short/
# under growing depth limits (pan -m), for at most SHORT_TMO seconds (default
# 60), to get a short trail.  The verdict is the one of the first run.
# Every pan runs in a memory cage (systemd scope, 32 GB, no swap), unless
# batch.sh already put the whole batch in one (LANE_BW_CAGED).  No core dumps.
cd "$(dirname "$0")" || exit 1
ulimit -c 0
model=${MODEL:-lane-bw.pml}; m=$(basename "$model")
name=$1; shift
mode=${MODE:-safety}
cage() {
	if [ -n "$LANE_BW_CAGED" ]; then "$@"
	else systemd-run --user --scope -q -p MemoryMax=32G -p MemorySwapMax=0 "$@"; fi
}
src=$(realpath "$model")
d=out/$name; mkdir -p "$d"; cd "$d" || exit 1
rm -f "$m.trail" "short/$m.trail" pan.log
cp "$src" . && echo "$@" > flags && echo "$mode" > mode && echo "$m" > model
spin -a "$@" "$m" > spin.log 2>&1 || { cat spin.log; exit 1; }
case $mode in
safety)	cf="-DSAFETY -DNOCLAIM -DBFS"; pf="" ;;
live)	cf=""; pf="-a -f -N p_live" ;;
livenw)	cf=""; pf="-a -f -N p_live_nw" ;;
wlive)	cf=""; pf="-a -f -N p_wlive" ;;
lgrant)	cf=""; pf="-a -f -N p_lgrant" ;;
ltl:*)	cf=""; pf="-a -f -N ${mode#ltl:}" ;;	# any ltl of the model (bulk-lane-bw.pml)
*)	echo "bad MODE"; exit 1 ;;
esac
cc="gcc -O2 -w -DCOLLAPSE -DVECTORSZ=1024 -DMEMLIM=${MEMLIM:-4000}"
$cc $cf -o pan pan.c 2>> spin.log || { tail spin.log; exit 1; }
start=$(date +%s)
cage timeout -s INT ${TMO:-600} ./pan $pf -m${DEPTH:-1000000} > pan.log 2>&1
echo $(( $(date +%s) - start )) > wall
echo "== $name [$mode] $*"
grep -E "^pan:1:|errors:|states, stored|max search depth|out of memory|Search not completed|Interrupted" pan.log | cut -c1-150
if [ $mode != safety ] && [ -f "$m.trail" ]; then
	# Iterative deepening: the first depth limit at which a cycle is found.
	# The search under a depth limit is not complete, but a cycle it finds
	# is a real one, and a short one.
	mkdir -p short && cd short || exit 1
	rm -f "$m.trail"
	cp ../"$m" ../flags ../model . && cp ../pan .
	t0=$(date +%s); dl=30
	while [ $dl -lt 100000 ] && [ $(( $(date +%s) - t0 )) -lt ${SHORT_TMO:-60} ]; do
		cage timeout -s INT ${SHORT_TMO:-60} ./pan $pf -m$dl > pan.log 2>&1
		[ -f "$m.trail" ] && break
		dl=$(( dl + dl / 5 + 2 ))
	done
	if [ -f "$m.trail" ]; then echo "   short: cycle found with -m$dl"; echo $dl > depth
	else echo "   short: none within ${SHORT_TMO:-60}s"; fi
fi
