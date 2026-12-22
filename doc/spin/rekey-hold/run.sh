#!/bin/bash
# Run the checks and the red controls of the models in this directory.  Usage: ./run.sh [dir]
set -u
D=$(cd "$(dirname "$0")" && pwd)
SRC=$D/rekey-hold.pml
W=${1:-$(mktemp -d)}
MEM=${MEM:-24000}	# MB per run
run() {	# name, want (0 or 1 errors), kind (S: asserts, L, Y: progress), knobs
	local d="$W/$1" want=$2 cc opt e; shift 2
	case $1 in
	# At most CAP commits per hold, none after a sync.  Breadth first.
	S) cc="-DSAFETY -DBFS"; opt= ;;
	# Progress, with weak fairness.
	L) cc="-DNFAIR=3"; opt="-a -f -m20000000 -N progress" ;;
	Y) cc="-DNFAIR=3"; opt="-a -f -m20000000 -N sync" ;;
	esac
	[ "$1" = S ] || set -- "$@" -DLIVE
	shift
	mkdir -p "$d" && cd "$d" || exit 1
	spin -a "$@" "$SRC" > gen.log 2>&1 && gcc -O2 $cc -DVECTORSZ=512 \
		-DMEMLIM=$MEM -DCOLLAPSE -o pan pan.c > cc.log 2>&1 ||
		{ echo "$(basename "$d"): BUILD FAILED"; return; }
	timeout ${LIMIT:-1200} ./pan $opt > out 2>&1 || echo "rc $?" >> out
	e=$(sed -n 's/.*errors: \([0-9]*\).*/\1/p' out | head -1)
	echo "$(basename "$d"): errors ${e:-?}, want $want, $(awk '/states, stored/ {print $1}' out | head -1) states$([ $want = 0 ] && grep -q 'not completed\|max search depth too small\|reached -DMEMLIM\|^rc ' out && echo ', INCOMPLETE') $(grep -m1 -o 'assertion violated.*\|acceptance cycle' out)"
}
run safe-2r2w-cap1 0 S -DNR_READERS=2 -DNR_REKEYS=2 -DCAP=1
run safe-2r3w-cap1 0 S -DNR_READERS=2 -DNR_REKEYS=3 -DCAP=1
run safe-2r3w-cap2 0 S -DNR_READERS=2 -DNR_REKEYS=3 -DCAP=2
run safe-2r3w-cap3 0 S -DNR_READERS=2 -DNR_REKEYS=3 -DCAP=3
run safe-2r4w-cap2 0 S -DNR_READERS=2 -DNR_REKEYS=4 -DCAP=2
run safe-3r2w-cap2 0 S -DNR_READERS=3 -DNR_REKEYS=2 -DCAP=2
run safe-1r1s2w-cap2 0 S -DNR_READERS=1 -DNR_SYNCS=1 -DNR_REKEYS=2 -DCAP=2
run live-2r2w-cap1 0 L -DNR_READERS=2 -DNR_REKEYS=2 -DCAP=1
run live-2r2w-cap2 0 L -DNR_READERS=2 -DNR_REKEYS=2 -DCAP=2
run live-2r3w-cap2 0 L -DNR_READERS=2 -DNR_REKEYS=3 -DCAP=2
run live-1r1s2w-cap2 0 L -DNR_READERS=1 -DNR_SYNCS=1 -DNR_REKEYS=2 -DCAP=2
run sync-1r1s2w-cap2 0 Y -DNR_READERS=1 -DNR_SYNCS=1 -DNR_REKEYS=2 -DCAP=2
run red-noflip 1 L -DNR_READERS=2 -DNR_REKEYS=1 -DRED_NOFLIP
run red-nofifo 1 L -DNR_READERS=2 -DNR_REKEYS=2 -DRED_NOFIFO
run red-anonymous 1 L -DNR_READERS=2 -DNR_REKEYS=2 -DRED_ANONYMOUS
run red-nodrain 1 S -DNR_READERS=2 -DNR_REKEYS=3 -DCAP=2 -DRED_NODRAIN
run red-latedrain 1 S -DNR_READERS=2 -DNR_REKEYS=3 -DCAP=2 -DRED_LATEDRAIN
run red-nocap 1 S -DNR_READERS=2 -DNR_REKEYS=2 -DRED_NOCAP
run red-earlyflip 1 S -DNR_READERS=2 -DNR_REKEYS=3 -DCAP=2 -DRED_EARLYFLIP
run red-synckeep 1 S -DNR_READERS=1 -DNR_SYNCS=1 -DNR_REKEYS=2 -DCAP=2 -DRED_SYNCKEEP
run red-syncnowait 1 S -DNR_READERS=1 -DNR_SYNCS=1 -DNR_REKEYS=2 -DCAP=2 -DRED_SYNCNOWAIT
run app-safe-2r3w-cap2 0 S -DAPPLOCK -DNR_READERS=2 -DNR_REKEYS=3 -DCAP=2
run app-safe-1r1s2w-cap2 0 S -DAPPLOCK -DNR_READERS=1 -DNR_SYNCS=1 -DNR_REKEYS=2 -DCAP=2
run app-live-2r2w-cap2 0 L -DAPPLOCK -DNR_READERS=2 -DNR_REKEYS=2 -DCAP=2
run app-live-1r1s2w-cap2 0 L -DAPPLOCK -DNR_READERS=1 -DNR_SYNCS=1 -DNR_REKEYS=2 -DCAP=2
run app-sync-1r1s2w-cap2 0 Y -DAPPLOCK -DNR_READERS=1 -DNR_SYNCS=1 -DNR_REKEYS=2 -DCAP=2
run app-red-lockunderhold 1 S -DAPPLOCK -DRED_LOCKUNDERHOLD -DNR_READERS=2 -DNR_REKEYS=1
SRC=$D/move-count.pml
run count-2s3w 0 S -DNR_SLOTS=2 -DNR_REKEYS=3
run count-3s4w 0 S -DNR_SLOTS=3 -DNR_REKEYS=4
run count-2s3w-2q 0 S -DNR_SLOTS=2 -DNR_REKEYS=3 -DNR_READERS=2
run count-red-after 1 S -DRED_AFTER
run count-red-before 1 S -DRED_BEFORE
run count-red-nocheck 1 S -DRED_NOCHECK
run count-red-rawexit 1 S -DNR_SLOTS=3 -DRED_RAWEXIT
run count-red-oddeven 1 S -DRED_ODDEVEN
SRC=$D/hold-wake.pml
run wake 0 S -DSEQ
run wake-red-flag 1 S -DRED_FLAG
run wake-red-nocount 1 S -DRED_NOCOUNT
echo "output in $W"
