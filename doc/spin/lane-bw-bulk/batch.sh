#!/bin/sh
# usage: [FILTER=regex] [LIST=1] [JOBS_SMALL=24] [JOBS_MID=10] [JOBS_BIG=5]
#        [MIDT=3600] [BIGT=7200] batch.sh
# Every configuration of lane-bw-bulk.pml, each in out/<name>/ (run.sh), each
# pan in its own memory cgroup of MEMLIM + 2 GB, no swap.  Three tiers, one
# after the other, so that the sum of the cgroups stays under 400 GB:
#   MEMLIM <= 8000 MB   JOBS_SMALL at a time (24 x 10 GB = 240 GB at most)
#   MEMLIM <= 30000 MB  JOBS_MID at a time   (10 x 32 GB = 320 GB at most)
#   MEMLIM  > 30000 MB  JOBS_BIG at a time   ( 5 x 62 GB = 310 GB at most)
# MIDT and BIGT are the timeouts (s) of the rows of the last two tiers.
# LIST=1 prints the rows.  At the end summary.sh prints one line per row;
# "UNEXPECTED" marks a row whose result is not the expected one, or which
# did not complete.
#
# Row: name|mode|expected|MEMLIM (MB)|timeout (s)|flags
#  h-*  the head (the code as read at cce6a070): must HOLD, search complete.
#  r-*  red controls (one planted bug each): must FAIL.
#  n-*  NO_TIMEOUT rows: the refused wait never gives up.  Expected FAIL for
#       the liveness claims (the wait's time limit is needed), HOLD for
#       safety.
#  c-*  a control of a control: RED_SEAM_KEEPS_WLOCK without ONLINE has no
#       deadlock (must HOLD); it shows that r-seamkeep-online-dl needs QSBR.
cd "$(dirname "$0")" || exit 1
A="-DP_MUTEX -DP_SEAM -DP_ORDER -DP_BULKEXCL -DP_WANT_SELF"
H="-DBULK_LOOP -DBULK_OP"
K="-DW_PROMOTE -DNRC=1 -DRC_LOOP -DBULK_STALE"	# rank episodes + stale bails
rows() {
	# sizes: tag|flags|mode of the safety rows|MEMLIM (MB)|timeout (s)
	# With 3 writers and more the safety rows are depth first (MODE=dfs):
	# the breadth-first search of b2w3-nw2 with the rank actors passed
	# 1.5e8 states at depth 102 and did not fit in 30 GB.
	sizes="b1w2||safety|4000|3000
b2w2|-DNBULK=2|safety|4000|3000
b1w2-nw2|-DNW=2|safety|4000|3000
b2w2-nw2|-DNBULK=2 -DNW=2|safety|8000|3000
b1w3|-DNWR=3|dfs|30000|MIDT
b2w3|-DNBULK=2 -DNWR=3|dfs|30000|MIDT
b1w3-nw2|-DNWR=3 -DNW=2|dfs|30000|MIDT
b2w3-nw2|-DNBULK=2 -DNWR=3 -DNW=2|dfs|60000|BIGT
b1w4|-DNWR=4|dfs|60000|BIGT"
	echo "$sizes" | while IFS="|" read -r tag f sm m tmo; do
		# head, without and with the rank actors
		echo "h-safe-$tag|$sm|HOLD|$m|$tmo|$A $H $f"
		echo "h-safe-$tag-k|$sm|HOLD|$m|$tmo|$A $H $K $f"
		for p in p_bulk p_wop p_wlive p_strand; do
			echo "h-$p-$tag|ltl:$p|HOLD|$m|$tmo|$H $f"
			echo "h-$p-$tag-k|ltl:$p|HOLD|$m|$tmo|$H $K $f"
		done
		echo "h-p_step-$tag-k|ltl:p_step|HOLD|$m|$tmo|$H $K $f"
	done
	# the breadth-first safety rows of 3 writers which are known to fit
	echo "h-bfs-b1w3|safety|HOLD|8000|3000|$A $H -DNWR=3"
	echo "h-bfs-b2w3|safety|HOLD|8000|3000|$A $H -DNBULK=2 -DNWR=3"
	echo "h-bfs-b1w3-nw2|safety|HOLD|8000|3000|$A $H -DNWR=3 -DNW=2"
	# variants of the head at 2 bulk ops, 2 writers, 2 words, rank actors
	V="-DNBULK=2 -DNW=2"
	for v in "seam2|-DNSEAM=2" "seam0|-DNSEAM=0" "online|-DONLINE" \
		"online-seam2|-DONLINE -DNSEAM=2" "nocoh|-DNO_COHERENT" \
		"allcoh|-DALL_COHERENT" "a3|-DLANE_AT=3 -DWANT_M=3" "k0|-DWANT_K0" \
		"fifo|-DLN_B=0 -DWL_B=0" "b2|-DLN_B=2 -DWL_B=2" "m1|-DWANT_M=1"; do
		t=${v%%|*}; f=${v#*|}
		echo "h-safe-v-$t|safety|HOLD|8000|3000|$A $H $K $V $f"
		for p in p_bulk p_wop p_wlive p_strand p_step; do
			echo "h-$p-v-$t|ltl:$p|HOLD|8000|3000|$H $K $V $f"
		done
	done
	# writers which stop (valid end states), bulk ops which run once
	echo "h-safe-wops2|safety|HOLD|4000|3000|$A -DBULK_OP -DNBULK=2 -DWOPS=2 -DNW=2"
	echo "h-safe-wops2-loop|safety|HOLD|4000|3000|$A $H -DNBULK=2 -DWOPS=2 -DNW=2"
	echo "h-safe-nobulk|safety|HOLD|4000|3000|-DP_MUTEX -DP_ORDER -DP_WANT_SELF -DNBULK=0 -DNWR=3 -DNW=2"
	echo "h-p_wlive-nobulk|ltl:p_wlive|HOLD|4000|3000|-DNBULK=0 -DNWR=3 -DNW=2"
	# NO_TIMEOUT
	echo "n-safe-b1w2|safety|HOLD|4000|3000|$A $H -DNO_TIMEOUT"
	echo "n-safe-b2w2-nw2-k|safety|HOLD|8000|3000|$A $H $K $V -DNO_TIMEOUT"
	for p in p_bulk p_wop p_wlive; do
		echo "n-$p-b1w2|ltl:$p|FAIL|4000|3000|$H -DNO_TIMEOUT"
	done
	# red controls, at the smallest size and one size up
	for s in "b1w2|" "b2w3|-DNBULK=2 -DNWR=3" "b1w2-nw2-k|$K -DNW=2"; do
		t=${s%%|*}; f=${s#*|}
		echo "r-nocas-$t|safety|FAIL|4000|3000|$A $H -DRED_NOCAS $f"
		echo "r-seamkeep-pseam-$t|safety|FAIL|4000|3000|$A $H -DRED_SEAM_KEEPS_WLOCK $f"
		echo "r-seamkeep-online-dl-$t|safety|FAIL|4000|3000|-DP_MUTEX -DP_ORDER $H -DRED_SEAM_KEEPS_WLOCK -DONLINE $f"
		echo "c-seamkeep-dl-$t|safety|HOLD|8000|3000|-DP_MUTEX -DP_ORDER $H -DRED_SEAM_KEEPS_WLOCK $f"
		echo "r-nogategp-$t|safety|FAIL|4000|3000|$A $H -DRED_NO_GATE_GP $f"
		echo "r-flip-porder-$t|safety|FAIL|4000|3000|$A $H -DRED_FLIP_IN_LANE $f"
		echo "r-flip-dl-$t|safety|FAIL|4000|3000|-DP_MUTEX -DP_SEAM $H -DRED_FLIP_IN_LANE $f"
		echo "r-flip-p_strand-$t|ltl:p_strand|FAIL|4000|3000|$H -DRED_FLIP_IN_LANE $f"
		for p in p_wlive p_wop p_strand; do
			echo "r-lnnb-$p-$t|ltl:$p|FAIL|4000|3000|$H -DLN_NOBOUND $f"
		done
		for p in p_bulk p_wop; do
			echo "r-wlnb-$p-$t|ltl:$p|FAIL|4000|3000|$H -DWL_NOBOUND $f"
		done
		echo "r-noact-p_wlive-$t|ltl:p_wlive|FAIL|4000|3000|$H -DNO_ACTIVE_CHECK $f"
	done
	# red controls of the depth-first safety mode, at the largest size
	echo "r-dfs-nogategp-b2w3-nw2|dfs|FAIL|8000|3000|$A $H -DNBULK=2 -DNWR=3 -DNW=2 -DRED_NO_GATE_GP"
	echo "r-dfs-flip-dl-b2w3-nw2|dfs|FAIL|8000|3000|-DP_MUTEX -DP_SEAM $H -DNBULK=2 -DNWR=3 -DNW=2 -DRED_FLIP_IN_LANE"
	echo "r-lnnb-p_step-b1w2-nw2-k|ltl:p_step|FAIL|4000|3000|$H $K -DNW=2 -DLN_NOBOUND"
	echo "r-noseq-dl-b2w2|safety|FAIL|4000|3000|$A -DBULK_OP -DNBULK=2 -DRED_NO_SEQ_DONE -DWOPS=1"
	echo "r-noseq-dl-b2w3|safety|FAIL|4000|3000|$A -DBULK_OP -DNBULK=2 -DNWR=3 -DRED_NO_SEQ_DONE -DWOPS=1"
}
list=$(rows | sed "s/|MIDT|/|${MIDT:-3600}|/; s/|BIGT|/|${BIGT:-7200}|/" | grep -E "^(${FILTER:-.*})")
[ -n "$LIST" ] && { echo "$list"; exit 0; }
[ -n "$list" ] || { echo "no row matches"; exit 1; }
ulimit -c 0
runtier() {	# $1: jobs; stdin: rows
	xargs -r -P "$1" -d '\n' -n 1 sh -c '
		IFS="|" read -r name mode exp mem tmo flags <<X
$1
X
		DEPTH=$( [ "$mem" -gt 8000 ] && echo 20000000 || echo 2000000 ) \
		MODE=$mode MEMLIM=$mem TMO=$tmo ./run.sh "$name" $flags > /dev/null 2>&1
		echo "$exp" > "out/$name/expect"
		echo "done $name"
	' sh
}
start=$(date +%s)
echo "$list" | awk -F"|" '$4 <= 8000' | runtier ${JOBS_SMALL:-24}
echo "$list" | awk -F"|" '$4 > 8000 && $4 <= 30000' | runtier ${JOBS_MID:-10}
echo "$list" | awk -F"|" '$4 > 30000' | runtier ${JOBS_BIG:-5}
echo "batch wall: $(( $(date +%s) - start )) s"
./summary.sh $(echo "$list" | cut -d"|" -f1)
