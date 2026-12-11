#!/bin/sh
# usage: [JOBS=6] [FILTER=regex] [LIST=1] [CAGE_G=32] batch.sh
# Runs every configuration of the table below with run.sh, each in
# out/<name>/, then prints summary.sh.
#  FILTER=regex  only the rows whose line starts with a match (grep -E on
#                "name|mode|...": end a full name with \\|, not with $)
#  LIST=1        print the table and run nothing
# The whole batch runs in ONE memory cage (systemd scope, CAGE_G GB, no
# swap), with core dumps off.  Rows with MEMLIM <= 4000 MB run JOBS at a
# time (6 x 4 GB = 24 GB); the larger rows run one at a time.
# Table: name | mode | expected | MEMLIM MB | TMO s | pan depth | flags
#  expected FAIL = a control: the run must find the violation.
#  expected HOLD = must complete with errors: 0.
#  b1-wlive-nocomp-w2-notmo is expected FAIL, but it is not a control.
#  Under NO_TIMEOUT, writer 1 stays in its refused wait until the word is
#  free.  Writer 2 frees the word and takes it again for ever, so the
#  wait's exit is enabled only from time to time, and weak fairness does
#  not force it.  The real wait is bounded.  p_live_nw excludes this case
#  for the compactor; p_wlive has no such exclusion.  The row fails the
#  same way on the FIFO lane, without WANT, and in compact-lane.pml.
cd "$(dirname "$0")" || exit 1
C="-DFIX_EPISODE -DWANT"				# the current code
S="-DP_MUTEX -DP_LANE_ATT -DP_NOHOLDWAIT -DP_WANT_SELF"	# P_ACTIVE has no meaning under FIX_EPISODE
E="-DSTALE -DDOOR2 -DW_UNDO"
A3="-DLANE_AT=3 -DDRETRIES=2 -DACQ_AGE=2"
F="-DLANE_FIFO"
NB="-DBW_NOBOUND"
D=1000000
DL=20000000	# COMP_LOOP rows are deep (1.1 GB of stack)
table() {
cat <<T
# --- controls of the safety properties (bounded-wait lane, B=1)
red-nocas|safety|FAIL|4000|600|$D|$C $S -DRED_NOCAS
red-enterhold|safety|FAIL|4000|600|$D|$C $S -DRED_ENTER_HOLDING
# --- the current code on the FIFO lane: the reference
fifo-live-s1|live|HOLD|4000|600|$D|$C $F
fifo-live-w2-nw2-e|live|HOLD|4000|600|$D|$C $F -DNWR=2 -DNW=2 $E
fifo-livenw-w2-notmo|livenw|HOLD|4000|600|$D|$C $F -DNO_TIMEOUT -DNWR=2 -DNW=2 $E
fifo-wlive-nocomp-w2|wlive|HOLD|4000|600|$D|$C $F -DNO_COMP -DNWR=2
fifo-wlive-nocomp-w3|wlive|HOLD|4000|600|$D|$C $F -DNO_COMP -DNWR=3
fifo-wlive-loop-w2-e|wlive|HOLD|12000|1800|$DL|$C $F -DCOMP_LOOP -DNWR=2 -DNW=2 $E
fifo-safe-w2|safety|HOLD|12000|1800|$D|$C $F $S -DNWR=2 -DNW=2 $E
# --- RED: bounded-wait lane with NO bound.  p_wlive and p_live must FAIL.
nb-wlive-nocomp-w2|wlive|FAIL|4000|600|$D|$C $NB -DNO_COMP -DNWR=2
nb-wlive-nocomp-w3|wlive|FAIL|4000|600|$D|$C $NB -DNO_COMP -DNWR=3
nb-wlive-loop-s1|wlive|FAIL|4000|600|$DL|$C $NB -DCOMP_LOOP
nb-live-s1|live|FAIL|4000|600|$D|$C $NB
nb-live-w2-nw2-e|live|FAIL|4000|600|$D|$C $NB -DNWR=2 -DNW=2 $E
nb-lgrant-nocomp-w2|lgrant|FAIL|4000|600|$D|$C $NB -DNO_COMP -DNWR=2
nb-safe-w2|safety|HOLD|12000|1800|$D|$C $NB $S -DNWR=2 -DNW=2 $E
# --- HEAD: bounded-wait lane, B=1.  Claim 1: the compaction call returns.
b1-live-s1|live|HOLD|4000|600|$D|$C
b1-live-s1-e|live|HOLD|4000|600|$D|$C $E
b1-live-nw2-e|live|HOLD|4000|600|$D|$C -DNW=2 $E
b1-live-a3-e|live|HOLD|4000|600|$D|$C $A3 $E
b1-live-w2|live|HOLD|4000|600|$D|$C -DNWR=2
b1-live-w2-nw2-e|live|HOLD|4000|600|$D|$C -DNWR=2 -DNW=2 $E
b1-live-w2-a3-e|live|HOLD|12000|1800|$D|$C -DNWR=2 $A3 $E
b1-live-w2-k0|live|HOLD|4000|600|$D|$C -DNWR=2 -DNW=2 -DWANT_K0
b1-live-w2-m1|live|HOLD|4000|600|$D|$C -DNWR=2 -DNW=2 -DWANT_M=1
b1-live-w2-m3|live|HOLD|4000|600|$D|$C -DNWR=2 -DNW=2 -DWANT_M=3
b1-livenw-s1-notmo|livenw|HOLD|4000|600|$D|$C -DNO_TIMEOUT
b1-livenw-w2-notmo|livenw|HOLD|4000|600|$D|$C -DNO_TIMEOUT -DNWR=2 -DNW=2 $E
b1-live-w3|live|HOLD|28000|3600|$D|$C -DNWR=3
b1-live-w3-nw2-e|live|HOLD|28000|3600|$D|$C -DNWR=3 -DNW=2 $E
# --- HEAD, B=1.  Claim 2: a writer which earned the lane commits.
b1-wlive-loop-s1|wlive|HOLD|4000|600|$DL|$C -DCOMP_LOOP
b1-wlive-loop-w2-e|wlive|HOLD|12000|1800|$DL|$C -DCOMP_LOOP -DNWR=2 -DNW=2 $E
b1-wlive-nocomp-w2|wlive|HOLD|4000|600|$D|$C -DNO_COMP -DNWR=2
b1-wlive-nocomp-w2-nw2|wlive|HOLD|4000|600|$D|$C -DNO_COMP -DNWR=2 -DNW=2
b1-wlive-nocomp-w2-a3|wlive|HOLD|4000|600|$D|$C -DNO_COMP -DNWR=2 -DLANE_AT=3
b1-wlive-nocomp-w2-k0|wlive|HOLD|4000|600|$D|$C -DNO_COMP -DNWR=2 -DWANT_K0
b1-wlive-nocomp-w2-m1|wlive|HOLD|4000|600|$D|$C -DNO_COMP -DNWR=2 -DWANT_M=1
b1-wlive-nocomp-w2-notmo|wlive|FAIL|4000|600|$D|$C -DNO_COMP -DNWR=2 -DNO_TIMEOUT
b1-wlive-nocomp-w3|wlive|HOLD|4000|600|$D|$C -DNO_COMP -DNWR=3
b1-wlive-nocomp-w3-nw2|wlive|HOLD|12000|1800|$D|$C -DNO_COMP -DNWR=3 -DNW=2
b1-wlive-loop-w3-wops1|wlive|HOLD|28000|3600|$DL|$C -DCOMP_LOOP -DNWR=3 -DNW=2 $E -DWOPS=1
b1-lgrant-nocomp-w2|lgrant|HOLD|4000|600|$D|$C -DNO_COMP -DNWR=2
# --- HEAD, B=1.  Safety.
b1-safe-s1-e|safety|HOLD|4000|600|$D|$C $S $E
b1-safe-w2|safety|HOLD|12000|1800|$D|$C $S -DNWR=2 -DNW=2 $E
b1-safe-w2-a3|safety|HOLD|28000|3600|$D|$C $S -DNWR=2 -DNW=2 $E $A3
b1-safe-w2-loop|safety|HOLD|12000|1800|$D|$C $S -DNWR=2 -DNW=2 $E -DCOMP_LOOP
b1-safe-w2-notmo|safety|HOLD|12000|1800|$D|$C $S -DNWR=2 -DNW=2 $E -DNO_TIMEOUT
b1-safe-w3|safety|HOLD|28000|3600|$D|$C $S -DNWR=3
b1-safe-w3-nw2-e|safety|HOLD|28000|3600|$D|$C $S -DNWR=3 -DNW=2 $E
# --- the bound raised: B=2, and B=0 (FIFO by the bounded-wait code path)
b2-live-w2-nw2-e|live|HOLD|12000|1800|$D|$C -DBW_B=2 -DNWR=2 -DNW=2 $E
b2-wlive-loop-w2-e|wlive|HOLD|12000|1800|$DL|$C -DBW_B=2 -DCOMP_LOOP -DNWR=2 -DNW=2 $E
b2-wlive-nocomp-w3|wlive|HOLD|4000|600|$D|$C -DBW_B=2 -DNO_COMP -DNWR=3
b2-safe-w2|safety|HOLD|12000|1800|$D|$C -DBW_B=2 $S -DNWR=2 -DNW=2 $E
b3-wlive-nocomp-w3|wlive|HOLD|4000|600|$D|$C -DBW_B=3 -DNO_COMP -DNWR=3
b0-live-w2-nw2-e|live|HOLD|4000|600|$D|$C -DBW_B=0 -DNWR=2 -DNW=2 $E
b0-wlive-nocomp-w3|wlive|HOLD|4000|600|$D|$C -DBW_B=0 -DNO_COMP -DNWR=3
# --- preemption of a waiter: at most n times per lock() call; no limit = RED
pre1-live-s1|live|HOLD|4000|600|$D|$C -DPREEMPT=1
pre1-live-w2|live|HOLD|12000|1800|$D|$C -DPREEMPT=1 -DNWR=2
pre1-live-w2-nw2-e|live|HOLD|28000|3600|$D|$C -DPREEMPT=1 -DNWR=2 -DNW=2 $E
pre1-wlive-loop-s1|wlive|HOLD|4000|600|$DL|$C -DPREEMPT=1 -DCOMP_LOOP
pre1-wlive-nocomp-w2|wlive|HOLD|4000|600|$D|$C -DPREEMPT=1 -DNO_COMP -DNWR=2
pre1-wlive-nocomp-w3|wlive|HOLD|12000|1800|$D|$C -DPREEMPT=1 -DNO_COMP -DNWR=3
pre2-wlive-nocomp-w2|wlive|HOLD|4000|600|$D|$C -DPREEMPT=2 -DNO_COMP -DNWR=2
pre1-safe-w2|safety|HOLD|28000|3600|$D|$C -DPREEMPT=1 $S -DNWR=2 -DNW=2 $E
preinf-wlive-nocomp-w2|wlive|FAIL|4000|600|$D|$C -DPREEMPT_INF -DNO_COMP -DNWR=2
preinf-live-s1|live|FAIL|4000|600|$D|$C -DPREEMPT_INF
# --- controls of the scheme itself, on the bounded lane (must FAIL)
ctl-noactive-wlive|wlive|FAIL|4000|600|$D|$C -DNO_ACTIVE_CHECK -DNO_COMP -DNWR=2
ctl-noactive-live|live|FAIL|4000|600|$D|$C -DNO_ACTIVE_CHECK
ctl-noactive-live-w2|live|FAIL|4000|600|$D|$C -DNO_ACTIVE_CHECK -DNWR=2 -DNW=2 $E
ctl-nocarry-live|live|FAIL|4000|600|$D|$C -DNO_CARRY
# --- the scheme of compact-lane.pml (every op queues while active != 0), B=1
ep-b1-live-w2-nw2-e|live|HOLD|4000|600|$D|-DFIX_EPISODE -DNWR=2 -DNW=2 $E
ep-b1-wlive-nocomp-w3|wlive|HOLD|4000|600|$D|-DFIX_EPISODE -DNO_COMP -DNWR=3
ep-nb-wlive-nocomp-w2|wlive|FAIL|4000|600|$D|-DFIX_EPISODE $NB -DNO_COMP -DNWR=2
T
}
list=$(table | grep -v '^#' | grep -E "^(${FILTER:-.*})" )
[ -n "$LIST" ] && { echo "$list"; exit 0; }
[ -n "$list" ] || { echo "no row matches"; exit 1; }
if [ -z "$LANE_BW_CAGED" ]; then
	exec systemd-run --user --scope -q -p MemoryMax=${CAGE_G:-32}G -p MemorySwapMax=0 \
		env LANE_BW_CAGED=1 "$0" "$@"
fi
ulimit -c 0
one='
	IFS="|" read -r name mode exp mem tmo depth flags <<X
$1
X
	MODE=$mode MEMLIM=$mem TMO=$tmo DEPTH=$depth ./run.sh "$name" $flags > /dev/null 2>&1
	echo "$exp" > "out/$name/expect"
	echo "done $name"
'
small=$(echo "$list" | awk -F"|" '$4 <= 4000')
big=$(echo "$list" | awk -F"|" '$4 > 4000')
[ -n "$small" ] && echo "$small" | xargs -P ${JOBS:-6} -d '\n' -n 1 sh -c "$one" sh
[ -n "$big" ] && echo "$big" | xargs -P 1 -d '\n' -n 1 sh -c "$one" sh
./summary.sh $(echo "$list" | cut -d"|" -f1)
