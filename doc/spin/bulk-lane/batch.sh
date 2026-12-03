#!/bin/sh
# usage: [JOBS=8] [FILTER=regex] [LIST=1] batch.sh
# Runs every configuration of the table below with run.sh, JOBS at a time,
# each in out/<name>/, then prints summary.sh.
#  FILTER=regex  only the names which match (grep -E, anchored at the start)
#  LIST=1        print the table and run nothing
# Table: name | mode | expected | MEMLIM MB | TMO s | flags
#  expected FAIL = a red control: the run must find the violation.
#  expected HOLD = the head: must complete with errors: 0.
#  expected BIG  = the head at a size which may not complete in TMO: errors: 0
#                  is required, "complete" is not.  summary.sh says which.
# The fix-* rows are not in the table: fixrows() makes one from each head-*
# row, with -DFIX_GATE_SEQ (the gate sequence of 3d950a41) and, for a safety
# row, -DP_SEQIDLE.  Every fix-* row must HOLD: fix-pbulk-b2-coh is the row
# where the head FAILs (F1).  The rows of the fix which are not such a copy
# (its red controls, their controls, NBULK=3) are in the table, "gate
# sequence" section.
#  The new rows only:  FILTER='fix-|red-seq-|ctl-seq-|ctl-b3-' ./batch.sh
# Worst case memory: the two BIG rows (90 + 40 GB) + 6 * 8 GB = 178 GB.
# Run it in one memcg:
#   systemd-run --user --scope -p MemoryMax=180G -p MemorySwapMax=0 ./batch.sh
cd "$(dirname "$0")" || exit 1
SAF="-DP_MUTEX -DP_SEAM -DP_NOHOLDWAIT -DP_ORDER -DP_BULKEXCL -DP_ROOTTAKE"
W2="-DNWR=2 -DNW=2 -DW_PROMOTE -DTWOWORD"
RC="-DNRC=1"
CO="-DNCO=1 -DCO_KEEP"
LOOP="-DBULK_LOOP -DRC_LOOP -DCO_LOOP"
FIX="-DFIX_GATE_SEQ"
FIXS="-DFIX_GATE_SEQ -DP_SEQIDLE"
base() {
cat <<T
# --- validation: the red controls (must FAIL), each next to its control
red-gplane-assert|safety|FAIL|4000|600|$SAF -DRED_GP_IN_LANE
red-gplane-dl-w|safety|FAIL|4000|600|-DRED_GP_IN_LANE
red-gplane-dl-rc|safety|FAIL|4000|600|-DRED_GP_IN_LANE $RC
red-keepw-assert|safety|FAIL|4000|600|$SAF -DRED_SEAM_KEEPS_WLOCK
red-keepw-dl-online|safety|FAIL|4000|600|-DRED_SEAM_KEEPS_WLOCK -DONLINE
red-keepw-dl-co|safety|FAIL|4000|600|-DRED_SEAM_KEEPS_WLOCK -DNCO=1 -DNWR=0
ctl-keepw-nosection|safety|HOLD|4000|600|-DRED_SEAM_KEEPS_WLOCK
red-sample|safety|FAIL|4000|600|$SAF -DRED_SAMPLE_FIRST
ctl-sample-online|safety|HOLD|4000|600|$SAF -DRED_SAMPLE_FIRST -DONLINE
red-nogp|safety|FAIL|4000|600|$SAF -DRED_NO_GATE_GP
red-root-assert|safety|FAIL|4000|600|$SAF -DRED_ROOT_ACROSS_SEAM
red-root-dl-notmo|safety|FAIL|4000|600|-DRED_ROOT_ACROSS_SEAM -DNO_TIMEOUT
red-root-pbulk|p_bulk|FAIL|4000|600|-DRED_ROOT_ACROSS_SEAM
red-root-pwlive|p_wlive|FAIL|4000|600|-DRED_ROOT_ACROSS_SEAM -DBULK_LOOP
red-root-pcomp|p_comp|FAIL|4000|600|-DRED_ROOT_ACROSS_SEAM -DNO_TIMEOUT -DNCO=1
red-nocas|safety|FAIL|4000|600|$SAF -DRED_NOCAS -DNWR=2
red-enterhold|safety|FAIL|4000|600|$SAF -DRED_ENTER_HOLDING
red-noactive-pwlive|p_wlive|FAIL|4000|600|-DRED_NO_ACTIVE_CHECK -DNWR=2 -DBULK_LOOP
red-noactive-pprom|p_prom|FAIL|4000|600|-DRED_NO_ACTIVE_CHECK -DNWR=2 -DW_PROMOTE -DNO_TIMEOUT
red-noactive-pstep|p_step|FAIL|4000|600|-DRED_NO_ACTIVE_CHECK $RC -DRC_LOOP -DNO_TIMEOUT
# --- the head: safety and no deadlock (claims 1, 3, 4; must HOLD)
head-safe-s1|safety|HOLD|4000|600|$SAF
head-safe-s1-online|safety|HOLD|4000|600|$SAF -DONLINE
head-safe-seam0|safety|HOLD|4000|600|$SAF $W2 -DNSEAM=0
head-safe-w2|safety|HOLD|8000|900|$SAF $W2
head-safe-w2-seam2|safety|HOLD|8000|900|$SAF $W2 -DNSEAM=2
head-safe-w2-online|safety|HOLD|8000|900|$SAF $W2 -DONLINE
head-safe-w2-notmo|safety|HOLD|8000|900|$SAF $W2 -DNO_TIMEOUT
head-safe-w2-loop|safety|HOLD|8000|900|$SAF $W2 -DBULK_LOOP
head-safe-rc|safety|HOLD|8000|900|$SAF $W2 $RC -DNSEAM=2
head-safe-rc-online|safety|HOLD|8000|900|$SAF $W2 $RC -DONLINE
head-safe-rc-notmo|safety|HOLD|8000|900|$SAF $W2 $RC -DNO_TIMEOUT
head-safe-rc-loop|safety|HOLD|8000|900|$SAF $W2 $RC $LOOP
head-safe-co|safety|HOLD|8000|900|$SAF $W2 $CO
head-safe-co-nokeep|safety|HOLD|8000|900|$SAF $W2 -DNCO=1
head-safe-co-online|safety|HOLD|8000|900|$SAF $W2 $CO -DONLINE
head-safe-co-loop|safety|HOLD|8000|900|$SAF $W2 $CO $LOOP
head-safe-b2|safety|HOLD|8000|900|$SAF $W2 -DNBULK=2
head-safe-b2-coh|safety|HOLD|8000|900|$SAF $W2 -DNBULK=2 -DCOHERENT1 -DBULK_LOOP
head-safe-b2-loop|safety|HOLD|8000|900|$SAF $W2 -DNBULK=2 -DBULK_LOOP
head-safe-b2-rc-online|safety|HOLD|8000|900|$SAF -DNBULK=2 -DNWR=1 -DNW=2 -DW_PROMOTE $RC -DONLINE
head-safe-b2-co|safety|HOLD|8000|900|$SAF -DNBULK=2 -DNWR=1 -DNW=2 $CO
head-safe-w3|safety|HOLD|8000|1800|$SAF -DNWR=3 -DNW=2 -DW_PROMOTE
head-safe-w3-online|safety|HOLD|8000|1800|$SAF -DNWR=3 -DNW=2 -DW_PROMOTE -DONLINE
head-safe-rcco-w1|safety|HOLD|8000|1800|$SAF -DNWR=1 -DNW=2 -DW_PROMOTE $RC $CO
head-safe-all5-nw1|safety|BIG|40000|2400|$SAF -DNWR=2 -DNW=1 -DW_PROMOTE $RC $CO
head-safe-all5-nw2|safety|BIG|90000|2400|$SAF -DNWR=2 -DNW=2 -DW_PROMOTE $RC $CO
# --- the head: liveness under weak fairness (must HOLD)
head-pbulk-s1|p_bulk|HOLD|4000|600|
head-pbulk-w2|p_bulk|HOLD|8000|900|$W2
head-pbulk-w2-online|p_bulk|HOLD|8000|900|$W2 -DONLINE
head-pbulk-w2-seam2|p_bulk|HOLD|8000|900|$W2 -DNSEAM=2
head-pbulk-rc|p_bulk|HOLD|8000|900|$W2 $RC -DRC_LOOP
head-pbulk-co|p_bulk|HOLD|8000|900|$W2 $CO -DCO_LOOP
head-pbulk-b2|p_bulk|HOLD|8000|900|$W2 -DNBULK=2 -DBULK_LOOP
head-pbulk-b2-coh|p_bulk|FAIL|8000|900|$W2 -DNBULK=2 -DCOHERENT1 -DBULK_LOOP
head-pbulknc-b2-coh|p_bulk_nc|HOLD|8000|900|$W2 -DNBULK=2 -DCOHERENT1 -DBULK_LOOP
head-pbulk-b2-coh-once|p_bulk|HOLD|8000|900|$W2 -DNBULK=2 -DCOHERENT1
head-pwlive-b2-coh|p_wlive|HOLD|8000|900|$W2 -DNBULK=2 -DCOHERENT1 -DBULK_LOOP
head-pbulk-w3|p_bulk|HOLD|8000|1800|-DNWR=3 -DNW=2 -DW_PROMOTE
head-pwlive-w2|p_wlive|HOLD|8000|900|$W2 -DBULK_LOOP
head-pwlive-w2-online|p_wlive|HOLD|8000|900|$W2 -DBULK_LOOP -DONLINE
head-pwlive-w2-seam2|p_wlive|HOLD|8000|900|$W2 -DBULK_LOOP -DNSEAM=2
head-pwlive-rc|p_wlive|HOLD|8000|900|$W2 $RC $LOOP
head-pwlive-co|p_wlive|HOLD|8000|900|$W2 $CO $LOOP
head-pwlive-b2|p_wlive|HOLD|8000|900|$W2 -DNBULK=2 -DBULK_LOOP
head-pwlive-w3|p_wlive|HOLD|8000|1800|-DNWR=3 -DNW=2 -DW_PROMOTE -DBULK_LOOP
head-pprom-w2|p_prom|HOLD|8000|900|$W2 -DBULK_LOOP
head-pprom-w2-notmo|p_prom|HOLD|8000|900|$W2 -DBULK_LOOP -DNO_TIMEOUT
head-pprom-rc|p_prom|HOLD|8000|900|$W2 $RC $LOOP
head-pstep-rc|p_step|HOLD|8000|900|$W2 $RC $LOOP
head-pstep-rc-notmo|p_step|HOLD|8000|900|$W2 $RC $LOOP -DNO_TIMEOUT
head-pstep-rc-online|p_step|HOLD|8000|900|$W2 $RC $LOOP -DONLINE
head-pcomp-co|p_comp|HOLD|8000|900|$W2 $CO $LOOP
head-pcomp-co-nokeep|p_comp|HOLD|8000|900|$W2 -DNCO=1 $LOOP
T
}
table() {
base
cat <<T
# --- the gate sequence (-DFIX_GATE_SEQ): red controls of the fix, each
# --- next to its control, then the fix one size up (three bulk ops)
red-seq-reread-pbulk|p_bulk|FAIL|8000|900|$W2 -DNBULK=2 -DCOHERENT1 -DBULK_LOOP $FIX -DRED_SEQ_REREAD
red-seq-nomax-assert|safety|FAIL|4000|600|$SAF $FIXS -DNBULK=2 -DCOHERENT1 -DRED_SEQ_NOMAX
ctl-seq-nomax-assert|safety|HOLD|4000|600|$SAF $FIXS -DNBULK=2 -DCOHERENT1
red-seq-nomax-pbulk|p_bulk|FAIL|4000|600|$FIX -DNBULK=2 -DCOHERENT1 -DBULK_LOOP0 -DRED_SEQ_NOMAX
ctl-seq-nomax-pbulk|p_bulk|HOLD|4000|600|$FIX -DNBULK=2 -DCOHERENT1 -DBULK_LOOP0
red-seq-nowait|safety|FAIL|4000|600|$SAF $FIXS -DNBULK=2 -DRED_SEQ_NOWAIT
ctl-seq-nowait|safety|HOLD|4000|600|$SAF $FIXS -DNBULK=2
ctl-b3-pbulk-coh|p_bulk|FAIL|8000|900|-DNBULK=3 -DNWR=1 -DCOHERENT1 -DBULK_LOOP
fix-b3-pbulk-coh|p_bulk|HOLD|8000|900|-DNBULK=3 -DNWR=1 -DCOHERENT1 -DBULK_LOOP $FIX
fix-b3-pbulk-coh-w2|p_bulk|HOLD|16000|1800|-DNBULK=3 $W2 -DCOHERENT1 -DBULK_LOOP $FIX
fix-b3-pbulk-coh-once|p_bulk|HOLD|8000|900|-DNBULK=3 -DNWR=1 -DCOHERENT1 $FIX
fix-b3-safe-coh|safety|HOLD|8000|900|$SAF $FIXS -DNBULK=3 -DNWR=1 -DCOHERENT1 -DBULK_LOOP
fix-b3-safe-coh-w2|safety|HOLD|16000|1800|$SAF $FIXS -DNBULK=3 $W2 -DCOHERENT1 -DBULK_LOOP
fix-b3-safe-coh-online|safety|HOLD|8000|900|$SAF $FIXS -DNBULK=3 -DNWR=1 -DCOHERENT1 -DBULK_LOOP -DONLINE
red-b3-seq-nomax-assert|safety|FAIL|8000|900|$SAF $FIXS -DNBULK=3 -DNWR=1 -DCOHERENT1 -DRED_SEQ_NOMAX
red-b3-seq-reread-pbulk|p_bulk|FAIL|8000|900|-DNBULK=3 -DNWR=1 -DCOHERENT1 -DBULK_LOOP $FIX -DRED_SEQ_REREAD
T
fixrows
}
# One fix-* row per head-* row: the same sizes with the gate sequence.
fixrows() {
	base | grep '^head-' | while IFS="|" read -r name mode exp mem tmo flags; do
		[ "$exp" = FAIL ] && exp=HOLD
		if [ "$mode" = safety ]; then f="$flags $FIXS"; else f="$flags $FIX"; fi
		echo "fix-${name#head-}|$mode|$exp|$mem|$tmo|$f"
	done
}
list=$(table | grep -v '^#' | grep -E "^(${FILTER:-.*})" )
[ -n "$LIST" ] && { echo "$list"; exit 0; }
echo "$list" | xargs -P ${JOBS:-8} -d '\n' -n 1 sh -c '
	IFS="|" read -r name mode exp mem tmo flags <<X
$1
X
	MODE=$mode MEMLIM=$mem TMO=$tmo ./run.sh "$name" $flags > /dev/null 2>&1
	echo "$exp" > "out/$name/expect"
	echo "done $name"
' sh
./summary.sh $(echo "$list" | cut -d"|" -f1)
