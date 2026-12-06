#!/bin/bash
#
# Run every test of this directory and judge it against its "Result:"
# header.  Print one line per test, then "mismatches: N".  Exit 1 on a
# mismatch.
#
# The tests named C11-* run under RC11 (rc11.cat, from herd7's own
# library).  The others run under the LKMM copy in ../model.  Set MM to a
# kernel's tools/memory-model directory to run them under that model
# instead.
#
# Usage: ./run.sh [test.litmus ...]

H=${HERD7:-$HOME/.opam/5.2.1/bin/herd7}
C11DIR=${C11DIR:-$HOME/.opam/5.2.1/share/herdtools7/herd}
D=$(cd "$(dirname "$0")" && pwd)

if [ $# -eq 0 ]; then
	set -- "$D"/*.litmus
fi

bad=0
for f in "$@"; do
	f=$(cd "$(dirname "$f")" && pwd)/$(basename "$f")
	exp=$(sed -n 's/^ \* Result: *//p' "$f" | head -1)
	case "$(basename "$f")" in
	C11-*)
		out=$(cd "$C11DIR" && "$H" -model rc11.cat -macros c11.def "$f" 2>&1) ;;
	*)
		if [ -n "$MM" ]; then
			out=$(cd "$MM" && "$H" -conf linux-kernel.cfg "$f" 2>&1)
		else
			out=$(cd "$D" && "$H" -I ../model -conf linux-kernel.cfg "$f" 2>&1)
		fi ;;
	esac
	got=$(echo "$out" | sed -n 's/^Observation [^ ]* \([A-Za-z]*\) .*/\1/p')
	echo "$out" | grep -q '^Flag data-race' && got="$got DATARACE"
	[ -z "$got" ] && got="ERROR: $(echo "$out" | head -2 | tr '\n' ' ')"
	m=ok
	[ "$exp" = "$got" ] || { m=MISMATCH; bad=$((bad + 1)); }
	printf '%-48s %-20s %-20s %s\n' "$(basename "$f" .litmus)" "$exp" "$got" "$m"
done
echo "mismatches: $bad"
[ $bad -eq 0 ]
