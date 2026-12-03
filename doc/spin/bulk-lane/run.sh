#!/bin/sh
# usage: [MODE=safety|p_bulk|p_bulk_nc|p_wlive|p_prom|p_step|p_comp] [MEMLIM=MB] [TMO=s]
#        [DEPTH=n] [SHORT_TMO=s] run.sh <name> <spin -D flags...>
# One configuration of bulk-lane.pml, in out/<name>/ with the model as run.
#  MODE=safety (default): assertions + invalid end states (deadlock),
#        breadth first: a trail is a shortest one.
#  MODE=p_xxx: that ltl property under weak fairness (pan -a -f), depth first.
# A liveness run which finds a cycle is searched again in out/<name>/short/
# under growing depth limits (pan -m), for at most SHORT_TMO seconds (default
# 60), to get a short trail.  The verdict is the one of the first run.
cd "$(dirname "$0")" || exit 1
name=$1; shift
mode=${MODE:-safety}
d=out/$name; mkdir -p "$d"; cd "$d" || exit 1
rm -f bulk-lane.pml.trail short/bulk-lane.pml.trail pan.log
cp ../../bulk-lane.pml . && echo "$@" > flags && echo "$mode" > mode
spin -a "$@" bulk-lane.pml > spin.log 2>&1 || { cat spin.log; exit 1; }
case $mode in
safety)	cf="-DSAFETY -DNOCLAIM -DBFS"; pf="" ;;
p_*)	cf=""; pf="-a -f -N $mode" ;;
*)	echo "bad MODE"; exit 1 ;;
esac
cc="gcc -O2 -w -DCOLLAPSE -DVECTORSZ=1024 -DMEMLIM=${MEMLIM:-4000}"
$cc $cf -o pan pan.c 2>> spin.log || { tail spin.log; exit 1; }
start=$(date +%s)
timeout -s INT ${TMO:-600} ./pan $pf -m${DEPTH:-1000000} > pan.log 2>&1
echo $(( $(date +%s) - start )) > wall
echo "== $name [$mode] $*"
grep -E "^pan:1:|errors:|states, stored|max search depth|out of memory|Search not completed|Interrupted" pan.log | cut -c1-150
if [ $mode != safety ] && [ -f bulk-lane.pml.trail ]; then
	# Iterative deepening: the first depth limit at which a cycle is found.
	# The search under a depth limit is not complete, but a cycle it finds
	# is a real one, and a short one.
	mkdir -p short && cd short || exit 1
	rm -f bulk-lane.pml.trail
	cp ../bulk-lane.pml ../flags . && cp ../pan .
	t0=$(date +%s); m=30
	while [ $m -lt 100000 ] && [ $(( $(date +%s) - t0 )) -lt ${SHORT_TMO:-60} ]; do
		timeout -s INT ${SHORT_TMO:-60} ./pan $pf -m$m > pan.log 2>&1
		[ -f bulk-lane.pml.trail ] && break
		m=$(( m + m / 5 + 2 ))
	done
	if [ -f bulk-lane.pml.trail ]; then echo "   short: cycle found with -m$m"; echo $m > depth
	else echo "   short: none within ${SHORT_TMO:-60}s"; fi
fi
