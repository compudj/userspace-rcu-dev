#!/bin/sh
# usage: regress.sh: the FIFO, no-WANT setting of lane-bw.pml against
# the model it replaced, doc/spin/compact-lane/compact-lane.pml, read from
# git (commit 297de599) into out/old-compact-lane.pml.
# Same verdict on every row, and the same state count on the rows which
# complete.  Runs in out/reg-new-* and out/reg-old-*.  About 1 minute.
cd "$(dirname "$0")" || exit 1
mkdir -p out
git show 297de599:doc/spin/compact-lane/compact-lane.pml > out/old-compact-lane.pml || exit 1
SAF="-DP_MUTEX -DP_LANE_ATT -DP_ACTIVE -DP_NOHOLDWAIT"
SAFEP="-DP_MUTEX -DP_LANE_ATT -DP_NOHOLDWAIT"
E="-DSTALE -DDOOR2 -DW_UNDO"
rc=0
while IFS="|" read -r name mode flags; do
	MODE=$mode MODEL=lane-bw.pml ./run.sh reg-new-$name -DLANE_FIFO $flags > /dev/null 2>&1
	MODE=$mode MODEL=out/old-compact-lane.pml ./run.sh reg-old-$name $flags > /dev/null 2>&1
	r=""
	for v in new old; do
		l=out/reg-$v-$name/pan.log
		r="$r $(sed -n 's/.*errors: \([0-9]*\).*/\1/p' $l | tail -1)/$(sed -n 's/^ *\([0-9.e+]*\) states, stored.*/\1/p' $l | tail -1)"
	done
	set -- $r
	if [ "$1" = "$2" ]; then v=SAME; else v=DIFFERENT; rc=1; fi
	printf "%-22s %-6s new(errors/states)=%-16s old=%-16s %s\n" $name $mode $1 $2 $v
done <<T
head-safe-w2|safety|$SAF -DNWR=2 -DNW=2 $E
ep-safe-w2|safety|-DFIX_EPISODE $SAFEP -DNWR=2 -DNW=2 $E
wl-safe-w2|safety|-DFIX_WAIT_IN_LANE -DFIX_STEP_KEEP -DP_MUTEX -DP_ACTIVE -DP_NOHOLDWAIT -DNWR=2 -DNW=2 $E
head-live-s1|live|
ep-live-w2-nw2-e|live|-DFIX_EPISODE -DNWR=2 -DNW=2 $E
ep-livenw-s1-notmo|livenw|-DFIX_EPISODE -DNO_TIMEOUT
head-wlive-nocomp-w2|wlive|-DNO_COMP -DNWR=2
ep-wlive-nocomp-w2|wlive|-DFIX_EPISODE -DNO_COMP -DNWR=2
ep-wlive-loop-s1|wlive|-DFIX_EPISODE -DCOMP_LOOP
T
exit $rc
