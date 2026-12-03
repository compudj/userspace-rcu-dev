#!/bin/sh
# usage: summary.sh [names...]: one line per run directory of out/.
# Columns: name, mode, expected (HOLD|FAIL|BIG), result, verdict, complete,
# states stored, memory (MB), pan time (s), wall (s), trail file, flags.
#  result   HOLD     errors: 0
#           FAIL     an assertion, an invalid end state or an acceptance cycle
#           NONE     pan gave no summary (killed, did not build)
#  complete yes      the search ended by itself with no error: HOLD is a proof
#                    at these sizes
#           stopped  timeout, depth limit or memory limit: HOLD then only means
#                    "none in the states visited"
#           n/a      FAIL: the search stops at the error by design
#  verdict  OK when result == expected and a HOLD is complete, else UNEXPECTED.
#           expected BIG: OK when errors: 0, complete or stopped (read the
#           complete column: stopped is not a proof).
cd "$(dirname "$0")/out" || exit 1
[ $# -gt 0 ] || set -- $(ls)
# The first violation of a run is the last field; its trail is the trail column.
printf "%-28s %-6s %-4s %-4s %-10s %-8s %10s %8s %7s %5s  %s | %s\n" \
	name mode exp res verdict complete states mem_MB pan_s wall trail flags
for n in "$@"; do
	[ -f "$n/pan.log" ] || { printf "%-28s (no pan.log)\n" "$n"; continue; }
	l=$n/pan.log
	mode=$(cat $n/mode 2>/dev/null); exp=$(cat $n/expect 2>/dev/null || echo "-")
	err=$(sed -n 's/.*errors: \([0-9]*\).*/\1/p' $l | tail -1)
	states=$(sed -n 's/^ *\([0-9.e+]*\) states, stored.*/\1/p' $l | tail -1)
	mem=$(sed -n 's/^ *\([0-9.]*\)\ttotal actual memory usage.*/\1/p' $l | tail -1)
	t=$(sed -n 's/^pan: elapsed time \([0-9.e+-]*\) seconds.*/\1/p' $l | tail -1)
	wall=$(cat $n/wall 2>/dev/null)
	if [ -z "$err" ]; then res=NONE; elif [ "$err" = 0 ]; then res=HOLD; else res=FAIL; fi
	if [ $res = FAIL ]; then comp=n/a
	elif grep -qE "Search not completed|max search depth too small|out of memory|Interrupted" $l; then comp=stopped
	elif [ $res = HOLD ]; then comp=yes; else comp=no; fi
	if [ "$exp" = "-" ]; then v=-
	elif [ "$exp" = BIG ] && [ $res = HOLD ]; then v=OK	# complete or not: see the column
	elif [ $res = "$exp" ] && [ $comp != stopped ]; then v=OK; else v=UNEXPECTED; fi
	tr=$(ls $n/short/*.trail 2>/dev/null || ls $n/*.trail 2>/dev/null)
	what=$(grep -m1 -E "^pan:1: " $l | sed 's/^pan:1: //')
	printf "%-28s %-6s %-4s %-4s %-10s %-8s %10s %8s %7s %5s  %s | %s%s\n" \
		"$n" "$mode" "$exp" "$res" "$v" "$comp" "${states:--}" "${mem:--}" "${t:-0}" "${wall:--}" \
		"${tr:--}" "$(cat $n/flags)" "${what:+ | $what}"
done
