#!/bin/sh
# usage: [JOBS=8] [FILTER=regex] [LIST=1] batch.sh
# Runs every configuration of the table below with run.sh, JOBS at a time,
# each in out/<name>/, then prints summary.sh.
#  FILTER=regex  only the names which match (grep -E)
#  LIST=1        print the table and run nothing
# Table: name | mode | expected | MEMLIM MB | TMO s | flags
#  expected FAIL = a control or a known violation: the run must find it.
#  expected HOLD = must complete with errors: 0.
# Worst case memory: JOBS * the largest MEMLIM (8 * 16 GB = 128 GB).
cd "$(dirname "$0")" || exit 1
SAF="-DP_MUTEX -DP_LANE_ATT -DP_ACTIVE -DP_NOHOLDWAIT"
SAFEP="-DP_MUTEX -DP_LANE_ATT -DP_NOHOLDWAIT"		# P_ACTIVE has no meaning under FIX_EPISODE
SAFWL="-DP_MUTEX -DP_ACTIVE -DP_NOHOLDWAIT"		# P_LANE_ATT is broken on purpose by FIX_WAIT_IN_LANE
E="-DSTALE -DDOOR2 -DW_UNDO"
A3="-DLANE_AT=3 -DDRETRIES=2 -DACQ_AGE=2"
EP="-DFIX_EPISODE"
WL="-DFIX_WAIT_IN_LANE -DFIX_STEP_KEEP"
table() {
cat <<T
# --- validation of the model
val-live-nowriter|live|HOLD|4000|600|-DNWR=0
val-live-wops2|live|HOLD|4000|600|-DWOPS=2
val-live-wops2-w2|live|HOLD|4000|600|-DNWR=2 -DWOPS=2 $E
val-wlive-oneshot|wlive|HOLD|4000|600|
red-nocas|safety|FAIL|4000|600|$SAF -DRED_NOCAS
red-enterhold|safety|FAIL|4000|600|$SAF -DRED_ENTER_HOLDING
red-laneatt-wl|safety|FAIL|4000|600|$SAF $WL
# --- head (46188dc8, before the lane episode): safety (must hold)
head-safe-s1|safety|HOLD|4000|600|$SAF
head-safe-s1-e|safety|HOLD|4000|600|$SAF $E
head-safe-w2|safety|HOLD|4000|600|$SAF -DNWR=2 -DNW=2 $E
head-safe-w2-a3|safety|HOLD|4000|600|$SAF -DNWR=2 -DNW=2 $E $A3
head-safe-w3|safety|HOLD|16000|1800|$SAF -DNWR=3 -DNW=2 $E
head-safe-w2-loop|safety|HOLD|4000|600|$SAF -DNWR=2 -DNW=2 $E -DCOMP_LOOP
head-safe-w2-notmo|safety|HOLD|4000|600|$SAF -DNWR=2 -DNW=2 $E -DNO_TIMEOUT
# --- head: claim 1, the compaction call may never return (must FAIL)
head-live-s1|live|FAIL|4000|600|
head-livenw-s1-notmo|livenw|FAIL|4000|600|-DNO_TIMEOUT
head-livenw-w2-notmo|livenw|FAIL|4000|600|-DNO_TIMEOUT -DNWR=2 -DNW=2 $E
head-live-s1-e|live|FAIL|4000|600|$E
head-live-w2|live|FAIL|4000|600|-DNWR=2
head-live-w2-nw2-e|live|FAIL|4000|600|-DNWR=2 -DNW=2 $E
head-live-w3|live|FAIL|4000|600|-DNWR=3
head-live-a3|live|FAIL|4000|600|$A3
# --- head: claim 2, an earned writer may never commit (must FAIL)
head-wlive-loop-s1|wlive|FAIL|4000|600|-DCOMP_LOOP
head-wlive-nocomp-w2|wlive|FAIL|4000|600|-DNO_COMP -DNWR=2
# --- FIX_EPISODE: the scheme the code now uses
ep-live-s1|live|HOLD|4000|600|$EP
ep-live-s1-e|live|HOLD|4000|600|$EP $E
ep-livenw-s1-notmo|livenw|HOLD|4000|600|$EP -DNO_TIMEOUT
ep-livenw-w2-notmo|livenw|HOLD|4000|600|$EP -DNO_TIMEOUT -DNWR=2 -DNW=2 $E
ep-live-nw2-e|live|HOLD|4000|600|$EP -DNW=2 $E
ep-live-a3-e|live|HOLD|4000|600|$EP $A3 $E
ep-live-w2|live|HOLD|4000|600|$EP -DNWR=2
ep-live-w2-nw2-e|live|HOLD|4000|600|$EP -DNWR=2 -DNW=2 $E
ep-live-w2-a3-e|live|HOLD|4000|600|$EP -DNWR=2 $A3 $E
ep-live-w3|live|HOLD|8000|1800|$EP -DNWR=3
ep-live-w3-e|live|HOLD|16000|1800|$EP -DNWR=3 $E
ep-live-w3-nw2-e|live|HOLD|16000|1800|$EP -DNWR=3 -DNW=2 $E
ep-wlive-loop-s1|wlive|HOLD|4000|600|$EP -DCOMP_LOOP
ep-wlive-loop-w2-e|wlive|HOLD|8000|1800|$EP -DCOMP_LOOP -DNWR=2 -DNW=2 $E
ep-wlive-nocomp-w2|wlive|HOLD|4000|600|$EP -DNO_COMP -DNWR=2
ep-wlive-nocomp-w3|wlive|HOLD|8000|1800|$EP -DNO_COMP -DNWR=3
ep-safe-w2|safety|HOLD|4000|600|$EP $SAFEP -DNWR=2 -DNW=2 $E
ep-safe-w2-notmo|safety|HOLD|4000|600|$EP $SAFEP -DNWR=2 -DNW=2 $E -DNO_TIMEOUT
ep-safe-w3|safety|HOLD|16000|1800|$EP $SAFEP -DNWR=3 -DNW=2 $E
ctl-ep-noactive|live|FAIL|4000|600|$EP -DNO_ACTIVE_CHECK
ctl-ep-noactive-w2|live|FAIL|4000|600|$EP -DNO_ACTIVE_CHECK -DNWR=2 -DNW=2 $E
ctl-ep-nocarry|live|FAIL|4000|600|$EP -DNO_CARRY
# --- FIX_WAIT_IN_LANE + FIX_STEP_KEEP: the other candidate
wl-live-s1|live|HOLD|4000|600|$WL
wl-live-s1-e|live|HOLD|4000|600|$WL $E
wl-livenw-s1-notmo|livenw|HOLD|4000|600|$WL -DNO_TIMEOUT
wl-livenw-w2-notmo|livenw|HOLD|4000|600|$WL -DNO_TIMEOUT -DNWR=2 -DNW=2 $E
wl-live-nw2-e|live|HOLD|4000|600|$WL -DNW=2 $E
wl-live-a3-e|live|HOLD|4000|600|$WL $A3 $E
wl-live-w2|live|HOLD|4000|600|$WL -DNWR=2
wl-live-w2-nw2-e|live|HOLD|4000|600|$WL -DNWR=2 -DNW=2 $E
wl-live-w2-a3-e|live|HOLD|4000|600|$WL -DNWR=2 $A3 $E
wl-live-w3|live|HOLD|8000|1800|$WL -DNWR=3
wl-live-w3-e|live|HOLD|16000|1800|$WL -DNWR=3 $E
wl-live-w3-nw2-e|live|HOLD|16000|1800|$WL -DNWR=3 -DNW=2 $E
wl-wlive-loop-s1|wlive|HOLD|4000|600|$WL -DCOMP_LOOP
wl-wlive-loop-w2-e|wlive|HOLD|8000|1800|$WL -DCOMP_LOOP -DNWR=2 -DNW=2 $E
wl-wlive-nocomp-w2|wlive|HOLD|4000|600|$WL -DNO_COMP -DNWR=2
wl-wlive-nocomp-w3|wlive|HOLD|8000|1800|$WL -DNO_COMP -DNWR=3
wl-safe-w2|safety|HOLD|4000|600|$WL $SAFWL -DNWR=2 -DNW=2 $E
wl-safe-w2-notmo|safety|HOLD|4000|600|$WL $SAFWL -DNWR=2 -DNW=2 $E -DNO_TIMEOUT
wl-safe-w3|safety|HOLD|16000|1800|$WL $SAFWL -DNWR=3 -DNW=2 $E
ctl-wl-nostepkeep|live|FAIL|4000|600|-DFIX_WAIT_IN_LANE
ctl-wl-noactive|live|FAIL|4000|600|$WL -DNO_ACTIVE_CHECK
ctl-wl-nocarry|live|FAIL|4000|600|$WL -DNO_CARRY
T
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
