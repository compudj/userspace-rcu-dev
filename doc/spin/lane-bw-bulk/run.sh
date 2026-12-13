#!/bin/sh
# usage: [MODE=safety|dfs|ltl:<name>] [CCFLAGS=...] [MEMLIM=MB] [TMO=s] [DEPTH=n] [SHORT_TMO=s] run.sh <name> <spin -D flags...>
# One configuration of lane-bw-bulk.pml, in out/<name>/ with the model as run.
#  MODE=safety (default): assertions + invalid end states, breadth first
#                         (a trail is a shortest one).
#  MODE=dfs:              the same checks, depth first with partial order
#                         reduction: far fewer states (the breadth-first
#                         search also stores the states inside each atomic
#                         step), but a trail is long.  For the large sizes.
#  MODE=ltl:<name>:       the ltl <name> of the model under weak fairness
#                         (pan -a -f), depth first.
# A liveness run which finds a cycle is searched again in out/<name>/short/
# under growing depth limits (pan -m), for at most SHORT_TMO seconds (default
# 60), to get a short trail.  The verdict is the one of the first run.
# Every pan runs in its own memory cgroup (systemd scope, MEMLIM + 2 GB, no
# swap).  No core dumps.
cd "$(dirname "$0")" || exit 1
ulimit -c 0
m=lane-bw-bulk.pml
name=$1; shift
mode=${MODE:-safety}
memlim=${MEMLIM:-4000}
cage() {
	systemd-run --user --scope -q -p MemoryMax=$(( memlim + 2048 ))M -p MemorySwapMax=0 -- "$@"
}
src=$(realpath "$m")
d=out/$name; mkdir -p "$d"; cd "$d" || exit 1
rm -f "$m.trail" "short/$m.trail" pan.log
cp "$src" . && echo "$@" > flags && echo "$mode" > mode && echo "$m" > model
spin -a "$@" "$m" > spin.log 2>&1 || { cat spin.log; exit 1; }
case $mode in
safety)	cf="-DSAFETY -DNOCLAIM -DBFS"; pf="" ;;
dfs)	cf="-DSAFETY -DNOCLAIM"; pf="" ;;
ltl:*)	cf="-DNFAIR=3"; pf="-a -f -N ${mode#ltl:}" ;;
*)	echo "bad MODE"; exit 1 ;;
esac
cc="gcc -O2 -w -DCOLLAPSE -DVECTORSZ=1024 -DMEMLIM=$memlim $CCFLAGS"
$cc $cf -o pan pan.c 2>> spin.log || { tail spin.log; exit 1; }
start=$(date +%s)
cage timeout -s INT ${TMO:-600} ./pan $pf -m${DEPTH:-1000000} > pan.log 2>&1
echo $(( $(date +%s) - start )) > wall
echo "== $name [$mode] $*"
grep -E "^pan:1:|errors:|states, stored|max search depth|out of memory|Search not completed|Interrupted" pan.log | cut -c1-150
if [ "${mode#ltl:}" != "$mode" ] && [ -f "$m.trail" ]; then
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
