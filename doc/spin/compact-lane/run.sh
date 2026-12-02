#!/bin/sh
# usage: [MODE=safety|live|livenw|wlive] [MEMLIM=MB] [TMO=s] [DEPTH=n] [SHORT_TMO=s] run.sh <name> <spin -D flags...>
# One configuration of compact-lane.pml, in out/<name>/ with the model as run.
#  MODE=safety (default): assertions + invalid end states, breadth first
#                         (a trail is a shortest one).
#  MODE=live:  ltl p_live under weak fairness (pan -a -f), depth first.
#  MODE=livenw: ltl p_live_nw, the same way (for -DNO_TIMEOUT).
#  MODE=wlive: ltl p_wlive, the same way.
# A liveness run which finds a cycle is searched again in out/<name>/short/
# under growing depth limits (pan -m), for at most SHORT_TMO seconds (default
# 60), to get a short trail.  The verdict is the one of the first run.
cd "$(dirname "$0")" || exit 1
name=$1; shift
mode=${MODE:-safety}
d=out/$name; mkdir -p "$d"; cd "$d" || exit 1
rm -f compact-lane.pml.trail short/compact-lane.pml.trail
cp ../../compact-lane.pml . && echo "$@" > flags && echo "$mode" > mode
spin -a "$@" compact-lane.pml > spin.log 2>&1 || { cat spin.log; exit 1; }
case $mode in
safety)	cf="-DSAFETY -DNOCLAIM -DBFS"; pf="" ;;
live)	cf=""; pf="-a -f -N p_live" ;;
livenw)	cf=""; pf="-a -f -N p_live_nw" ;;
wlive)	cf=""; pf="-a -f -N p_wlive" ;;
*)	echo "bad MODE"; exit 1 ;;
esac
cc="gcc -O2 -w -DCOLLAPSE -DVECTORSZ=1024 -DMEMLIM=${MEMLIM:-4000}"
$cc $cf -o pan pan.c 2>> spin.log || { tail spin.log; exit 1; }
start=$(date +%s)
timeout -s INT ${TMO:-600} ./pan $pf -m${DEPTH:-1000000} > pan.log 2>&1
echo $(( $(date +%s) - start )) > wall
echo "== $name [$mode] $*"
grep -E "^pan:1:|errors:|states, stored|max search depth|out of memory|Search not completed|Interrupted" pan.log | cut -c1-150
if [ $mode != safety ] && [ -f compact-lane.pml.trail ]; then
	# Iterative deepening: the first depth limit at which a cycle is found.
	# The search under a depth limit is not complete, but a cycle it finds
	# is a real one, and a short one.
	mkdir -p short && cd short || exit 1
	rm -f compact-lane.pml.trail
	cp ../compact-lane.pml ../flags . && cp ../pan .
	t0=$(date +%s); m=30
	while [ $m -lt 100000 ] && [ $(( $(date +%s) - t0 )) -lt ${SHORT_TMO:-60} ]; do
		timeout -s INT ${SHORT_TMO:-60} ./pan $pf -m$m > pan.log 2>&1
		[ -f compact-lane.pml.trail ] && break
		m=$(( m + m / 5 + 2 ))
	done
	if [ -f compact-lane.pml.trail ]; then echo "   short: cycle found with -m$m"; echo $m > depth
	else echo "   short: none within ${SHORT_TMO:-60}s"; fi
fi
