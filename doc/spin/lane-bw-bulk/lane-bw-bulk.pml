/*
 * lane-bw-bulk.pml -- the Fractal Trie writer locks on one FINE shared
 * trie: point writers which escalate to the bounded-wait lane (episodes,
 * want set), together with bulk operations (bulk gate and its grace
 * period, @bulk_lock, @writer_lock, drain seams, the FINE -> FT-wide-lock
 * flip of point ops while the gate is raised).
 *
 * Models: userspace-rcu, commit cce6a070 (branch ft/unpub-free-audit).
 * Read in the tree; nothing was built or run except spin and gcc on this
 * file.  It joins doc/spin/lane-bw/lane-bw.pml (the lane: its "-DFIX_EPISODE
 * -DWANT" is the only lane kept here) and doc/spin/bulk-lane/bulk-lane.pml
 * (the bulk op: its -DFIX_GATE_SEQ gate is the only gate kept here).
 * Scripts: run.sh, batch.sh, summary.sh, trail.sh.
 *
 * QUESTION.  With the lock modes the code uses (ft-lifecycle.h:1267-1277:
 * @writer_lock bounded wait, @bulk_lock FIFO, @lane.lock bounded wait):
 *  1. is there a deadlock;
 *  2. does every wait of a bulk op end;
 *  3. does every point op end, also one which earned the lane, while bulk
 *     ops come and go;
 *  4. is a point op which holds or waits for the lane when the gate goes
 *     up stranded?
 *
 * ACTORS (NP = NBULK + NWR + NRC; ids: bulk, then writers, then recount)
 *  bulk    0..NBULK-1  one bulk op: gate enter and its grace period (or
 *                      the wait for another owner's), @bulk_lock, the
 *                      writer scope (@writer_lock), NSEAM + 1 body
 *                      segments with a drain seam between two, scope
 *                      exit, gate exit.  With -DBULK_OP each segment runs
 *                      one bracketed op (ft_op_begin .. ft_op_end, one
 *                      word): ft-rekey.h:10050, ft-graft.h:3095.
 *                      Bulk 0 is a rekey (FT_BULK_COHERENT, ft-rekey.h:
 *                      10419); the others are FT_BULK_WRITER_ONLY (graft).
 *  recount NRC (0..1)   cds_ft_rank_recount_step (ft-lifecycle.h:1990): the
 *                      writer scope, a read section, a global lane episode
 *                      (ft_rank_lane_enter), one promotion.  In the scope's
 *                      raised branch it holds @writer_lock AND a section
 *                      while it queues on the lane.
 *  writer  NWR of them point ops in a loop: writer scope (FINE section, or
 *                      @writer_lock when the gate is raised), attempts on
 *                      one lock word, lane escalation as lane-bw.pml.
 *
 * ---------------------------------------------------------------------
 * LOCK TABLE (file:line in src/fractal-trie at cce6a070)
 *
 *  field              writers serialized by        read without it
 *  -----------------  ---------------------------  ----------------------
 *  bulk_gate_nr,      @move_gate_lock (pthread     bulk_state: ONE load in
 *  move_gate_nr,      mutex; held only inside      ft_writer_lock_scope_
 *  bulk_state,        gate enter/exit and          enter, inside the
 *  gate_seq_started,  ft_bulk_gate_seq_done;       scope's read section
 *  gate_seq_done      the cond wait drops it)      (fractal-trie-
 *                     internal.h:5891-6170, 6325)  internal.h:4725)
 *  @bulk_lock         cds_fair_mutex, FIFO         -
 *                     (ft-lifecycle.h:1268)
 *  @writer_lock       cds_fair_mutex, bounded      -
 *                     wait (ft-lifecycle.h:1267)
 *  @lane.lock         cds_fair_mutex, bounded      -
 *                     wait (ft-lifecycle.h:1277)
 *  lane.active,       nothing: atomic counts,      ft_op_begin (global),
 *  lane.global        raised in the lane, lowered  ft_want_refuses
 *                     by ft_op_episode_end         (active): relaxed loads
 *  lane.want_node[],  nothing: a cmpxchg claims    ft_want_refuses, at
 *  want_ep[]          an entry (ft_want_add)       each steered take
 *  node lock word     itself: one cmpxchg          ft_lane_refused_wait
 *                     (ft_dlm_lock_now)            polls it
 *  read sections      per thread                   a grace period waits
 *                                                  for each section open
 *                                                  when it began
 *  op->retry, in_lane, lane_published, ep_global, ep_lost,
 *  ft_acq_want_refused, ft_acq_refused word, ft_wlock_held,
 *  ft_wscope_rcu_held: thread-local.
 *
 * STEPS.  Each line is one atomic step.  Where two code steps are merged,
 * the reason is given: the merged step loses no interleaving which another
 * actor can tell apart.
 *
 *  bulk: gate enter    the @move_gate_lock section of ft_bulk_gate_enter_gp
 *                      (internal.h:5920-5950): bulk_gate_nr++,
 *                      move_gate_nr++, bulk_state, own_gp, my_seq or snap.
 *  bulk: GP start      synchronize_rcu begins: the snapshot of the open
 *                      sections.  Separate from the gate section: a point
 *                      op may open its section or sample between the two.
 *  bulk: GP end +      synchronize_rcu returns (a guard, no store) and
 *        seq done      ft_bulk_gate_seq_done (one @move_gate_lock section).
 *  bulk: cond wait     a non-owner which found a sequence pending waits
 *                      for gate_seq_done >= snap (internal.h:6140-6160).
 *  bulk: bulk_lock     enqueue; grant (FIFO).
 *  bulk: scope enter   its own gate is raised, so the scope takes
 *                      @writer_lock (internal.h:4810-4821): enqueue; grant.
 *  bulk: bracketed op  ft_op_begin (queue on the lane or not); lane grant;
 *                      take; commit + ft_op_end.
 *  bulk: seam          ft_writer_lock_gp_wait (internal.h:5397): unlock
 *                      @writer_lock; GP start; GP end + park enqueue
 *                      (ft_writer_lock_park); grant.
 *  bulk: scope exit +  unlock @writer_lock, unlock @bulk_lock
 *        bulk unlock   (ft_bulk_gate_exit calls ft_bulk_lock_exit first).
 *                      One step: no actor reads both locks.
 *  bulk: gate exit     the @move_gate_lock section of ft_bulk_gate_exit.
 *  writer: scope 1     read_lock (internal.h:4720).
 *  writer: scope 2     the ONE load of bulk_state.  Clear: keep the
 *                      section (FINE mode).  Raised: read_unlock and
 *                      enqueue on @writer_lock; then the grant.
 *  writer: ft_op_begin the queue decision (one load of lane.global) and,
 *                      if it queues, the enqueue.  One step: the decision's
 *                      only use is the enqueue.
 *  writer: lane grant  + ft_op_lane_enter (publish if earned) + the
 *                      attempt's read_lock.  One step: nobody else can
 *                      take the lane in between, and no other step reads
 *                      the lane holder.
 *  writer: take        as lane-bw.pml: want add or want refusal, then the
 *                      cmpxchg.  A thread in the lane or holding
 *                      @writer_lock ignores the want set
 *                      (ft_want_refuses, mutation-helpers.h:4150).
 *  writer: commit      release the word + ft_op_attempt_close (read_unlock,
 *                      lane unlock).
 *  writer: op end      ft_op_episode_end + ft_writer_lock_scope_exit
 *                      (unlock @writer_lock, or read_unlock).
 *  writer: bail        ft_txn_attempt_bail: age, ft_op_episode_lost, lane
 *                      unlock.  A laned attempt keeps a bridging section.
 *  writer: refused     ft_lane_refused_wait: passes when the word is clear
 *          wait        or (unless -DNO_TIMEOUT) at any time; then the
 *                      bridging section closes.
 *
 * THE BOUNDED-WAIT MUTEXES (@lane.lock and @writer_lock): the abstraction
 * of lane-bw.pml.  Any waiter which runs may take the free lock; the
 * oldest waiter is passed at most B times (LN_B, WL_B; default 1), then
 * the lock is reserved for it.  B stands for the time bound of
 * include/urcu/fair-mutex.h.  B = 0 is FIFO.  -DLN_NOBOUND and
 * -DWL_NOBOUND remove the bound (red controls).
 *
 * ---------------------------------------------------------------------
 * INVARIANTS (one knob each).  [doc] = stated by the code or
 * doc/fractal-trie-locking.txt; [mine] = proposed here.
 *
 *  invalid end      [doc] no deadlock (pan without -E): no state where
 *                   every live actor waits.  Red: RED_SEAM_KEEPS_WLOCK with
 *                   ONLINE; RED_FLIP_IN_LANE; RED_NO_SEQ_DONE (NBULK=2).
 *  -DP_MUTEX        [doc] a lock word never has two holders.
 *                   Red: RED_NOCAS.
 *  -DP_SEAM         [doc R4-R6] at the start of a grace period wait the
 *                   waiter is not in the lane, holds no node lock, no read
 *                   section and no @writer_lock.
 *                   Red: RED_SEAM_KEEPS_WLOCK.
 *  -DP_ORDER        [doc R1, R2, R13] nobody queues on @writer_lock while in
 *                   the lane or holding a node lock; nobody queues on the
 *                   lane while holding a node lock; nobody queues on
 *                   @bulk_lock while holding @writer_lock, the lane or a
 *                   section.  Red: RED_FLIP_IN_LANE.
 *  -DP_BULKEXCL     [doc, internal.h:4690-4715] while a bulk op holds
 *                   @writer_lock in its body no other actor takes a lock
 *                   word, and no take of the bulk op is refused.
 *                   Red: RED_NO_GATE_GP.
 *  -DP_WANT_SELF    [doc] a writer never refuses itself on an entry of its
 *                   own episode (FT_LD_WANT_SELF "must stay 0").  No red.
 *
 *  ltl p_bulk       [] (bulk 0 in flight -> <> not in flight).  Property 2.
 *                   Red: WL_NOBOUND.
 *  ltl p_wlive      [] (writer 1 earned the lane -> <> its op is over).
 *                   Property 3, as lane-bw.pml.  Red: LN_NOBOUND,
 *                   NO_ACTIVE_CHECK.
 *  ltl p_wop        [mine] [] (writer 1 in an op -> <> the op is over).
 *                   Stronger than p_wlive: it also covers the wait on
 *                   @writer_lock.  Red: WL_NOBOUND, LN_NOBOUND.
 *  ltl p_step      [] (a recount step began -> <> it returned).
 *  ltl p_strand     [mine] [] (gate raised and writer 1 holds or waits for
 *                   the lane -> <> its op is over).  Property 4.
 *                   Red: RED_FLIP_IN_LANE, LN_NOBOUND.
 *                   All under weak fairness (pan -a -f).
 *
 * The bound "counted in grants" is, as in lane-bw.pml, the bound B of the
 * mutex abstraction: the claims are per op and are liveness claims.  No
 * safety counter is given for a whole op: an op queues again at each
 * attempt, and without fairness the count of grants to others while it
 * sits between two lock() calls has no bound.
 *
 * KNOBS
 *  sizes   NBULK (0..2), NWR (1..3), NW (lock words, 1..2), NSEAM (seams
 *          of a bulk op, 0..2), LANE_AT (losses which earn the lane; real
 *          64..4096; default 2), WANT_M (losses before an episode turns
 *          global; real 16; default 2), LN_B, WL_B (default 1).
 *  rank    NRC=1, RC_LOOP  the recount actor; it starts again for ever.
 *          W_PROMOTE   a FINE writer may run the follow-on promotion at
 *                      its scope exit (ft_rank_scope_follow_on,
 *                      mutation-helpers.h:23763): it samples the gate
 *                      again, then holds the lane under a global episode.
 *  env     BULK_LOOP   each bulk op starts again for ever.
 *          BULK_STALE  an attempt of a bulk op's bracketed op may bail
 *                      with no lock refusal (a stale plan), until the op
 *                      earned the lane.  So the bulk op enters the lane
 *                      holding @writer_lock.
 *          BULK_OP     each body segment runs one bracketed op.
 *          NO_COHERENT bulk 0 is WRITER_ONLY too.
 *          ALL_COHERENT every bulk op is a rekey.
 *          WOPS=n      each writer stops after n ops (0: never stops).
 *          ONLINE      QSBR: a writer is a reader from the start of its op
 *                      to its end, also while it waits on @writer_lock
 *                      (ft_writer_lock_take stays online) and on the lane.
 *                      A quiescent state is assumed between two ops.  A
 *                      bulk op is a reader from its scope entry to a seam
 *                      and from the park's grant to its scope exit; it is
 *                      offline in each grace period, on @bulk_lock and in
 *                      the park (ft_writer_lock_park).
 *          NO_TIMEOUT  the refused wait ends only when the word is clear.
 *          WANT_K0     the want set is always full (as lane-bw.pml).
 *  bugs    LN_NOBOUND, WL_NOBOUND  no bound on the mutex.
 *          NO_ACTIVE_CHECK  writers ignore lane.active and lane.global.
 *          RED_NOCAS            a writer's take ignores the holder.
 *          RED_SEAM_KEEPS_WLOCK a seam waits for its grace period with
 *                               @writer_lock held (the bug the comment at
 *                               internal.h:4860 describes).
 *          RED_NO_GATE_GP       the gate waits for no grace period.
 *          RED_NO_SEQ_DONE      a gate owner never calls
 *                               ft_bulk_gate_seq_done.  Not with BULK_LOOP.
 *          RED_FLIP_IN_LANE     a FINE point op samples the gate again at
 *                               each attempt, after ft_op_begin; if raised
 *                               it drops its section and takes @writer_lock,
 *                               also from inside the lane (breaks R1).
 *
 * NOT MODELLED (the assumption which stands in is after the colon)
 *  - The inside of the fair mutex, and time: B grants stand for the time
 *    bound; every bounded wait is "may give up at any time".
 *  - Preemption of a lane waiter (PREEMPT of lane-bw.pml): weak fairness
 *    stands for "every thread gets a CPU".
 *  - ft_op_lane_try (reader promotion, mutation-helpers.h:4297) and
 *    compaction (lane-bw.pml has the compactor).  A recount step is one
 *    promotion of at most two words; the rank word, the heat and what a
 *    promotion stores are left out.
 *  - ft_acq_lane_backoff (the second door, mutation-helpers.h:13597): an
 *    attempt here has one lock set, and the door needs 4 refused sets.
 *  - Proxy refusals: a refusal is a LOCK on the word.
 *  - Weak memory ordering: Spin is sequentially consistent
 *    (doc/litmus/FT-lane-active*).
 *  - COARSE, EXTERNAL_SYNC and exclusive tries, a second trie, nested
 *    scopes, plain readers and the reader side of the move gate.
 *  - What a refused take of a bulk op does next in the code: here it
 *    ages and tries again (P_BULKEXCL flags it).
 *  - The body of a bulk op besides its bracketed ops; seams of non-bulk
 *    callers (cds_ft_make_exclusive).
 */

#ifndef NBULK
#define NBULK 1
#endif
#ifndef NWR
#define NWR 2
#endif
#ifndef NW
#define NW 1
#endif
#ifndef NSEAM
#define NSEAM 1
#endif
#ifndef LANE_AT
#define LANE_AT 2
#endif
#ifndef WANT_M
#define WANT_M 2
#endif
#ifndef LN_B
#define LN_B 1
#endif
#ifndef WL_B
#define WL_B 1
#endif
#ifndef WOPS
#define WOPS 0
#endif

#ifndef NRC
#define NRC 0
#endif
#define NP	(NBULK + NWR + NRC)
#define W1	NBULK			/* id of writer 1 */
#define NONE	255
#if NBULK > 0
#define NBL	NBULK
#else
#define NBL	1
#endif

#ifdef NO_COHERENT
#define COHERENT(id)	false
#else
#ifdef ALL_COHERENT
#define COHERENT(id)	true
#else
#define COHERENT(id)	((id) == 0)
#endif
#endif

/* The three mutexes.  A bounded-wait queue holds the waiters only. */
chan lane = [NP] of { byte };		/* lane.lock, bounded wait */
chan wlk = [NP] of { byte };		/* writer_lock, bounded wait */
chan blk = [NBL] of { byte };		/* bulk_lock, FIFO: the head holds */
byte lholder, wholder;			/* id + 1 of the holder */
#ifndef LN_NOBOUND
byte lbyp;				/* grants past the oldest lane waiter */
#define LN_MAY		(lbyp < LN_B)
#else
#define LN_MAY		true
#endif
#ifndef WL_NOBOUND
byte wbyp;
#define WL_MAY		(wbyp < WL_B)
#else
#define WL_MAY		true
#endif

/* The bulk gate. */
byte gate_nr;				/* bulk_gate_nr == bulk_state */
byte move_nr;				/* move_gate_nr */
byte gs_started;			/* gate_seq_started - gate_seq_done */
byte tgt[NBL];				/* my_seq or snap, - gate_seq_done */
byte bodyof;				/* ghost: id + 1 of the bulk op in its body */
bit bfl[NBL];				/* ghost: the bulk op is in flight */
byte sd, si;				/* scratch */

/* Read-side sections and grace periods. */
byte rd;				/* bit id: the actor is in a section */
byte gpw[NBL];				/* sections the bulk op's GP waits for */

/* The lane's episodes and the want set (lane-bw.pml). */
byte lactive, lglobal;
byte wantc[NW];
byte wantm[NP];
bit epg[NP];
byte eplost[NP];
bit wref[NP];
byte owner[NW];				/* lock word: 0 free, else id + 1 */
#ifdef P_MUTEX
byte nheld[NW];
#endif
byte retry[NP];
bit inlane[NP];
bit pub[NP];
byte refw[NP] = NONE;
byte nown[NP];				/* ghost: lock words held */
bit inop[NP];				/* ghost: a point op is in progress */
bit lw[NP];				/* ghost: holds or waits for the lane */
bit rk[NP];				/* the op is a rank lane episode */
bit rcin;				/* ghost: a recount step is in progress */

#define EARNED(id)	(retry[id] >= LANE_AT)
#define WL(id)		(wholder == (id) + 1)
#ifdef NO_ACTIVE_CHECK
#define SEES_ACTIVE(id)	false
#define SEES_GLOBAL(id)	false
#else
#define SEES_ACTIVE(id)	(lactive != 0)
#define SEES_GLOBAL(id)	(lglobal != 0)
#endif
#define QUEUES(id)	(pub[id] || wref[id] || SEES_GLOBAL(id) || EARNED(id))
#define EARNER(id)	(inlane[id] && pub[id] && !epg[id])
/* ft_want_refuses: not in the lane, not holding writer_lock */
#define STEERS(id, w)	(!inlane[id] && !WL(id) && SEES_ACTIVE(id) && wantc[w] != 0)
#ifdef NO_TIMEOUT
#define WAIT_OVER(id)	(refw[id] == NONE || owner[refw[id]] == 0)
#else
#define WAIT_OVER(id)	true
#endif

#define RLOCK(id)	rd = rd | (1 << (id))

inline runlock(id)		/* read_unlock: the grace periods see it */
{
	rd = rd & ~(1 << (id));
	gpw[0] = gpw[0] & ~(1 << (id))
#if NBULK > 1
	; gpw[1] = gpw[1] & ~(1 << (id))
#endif
}

/* The attempt's read section (ft_op_begin), for a holder of writer_lock.
 * A FINE op's attempt nests in its scope section. */
inline att_open(id)
{
	if
	:: WL(id) -> RLOCK(id)
	:: else
	fi
}

inline att_close(id)
{
#ifndef ONLINE
	if
	:: WL(id) -> runlock(id)
	:: else
	fi
#else
	skip
#endif
}

inline age(id)			/* ft_op_conflict */
{
	if
	:: retry[id] < LANE_AT -> retry[id]++
	:: else
	fi
}

inline turn_global(id)		/* ft_op_lane_turn_global */
{
	if
	:: pub[id] && !epg[id] -> lglobal++; epg[id] = 1;
		printf("P%d  ft_op_lane_turn_global: global=%d\n", id, lglobal)
	:: else
	fi
}

inline want_add(id, w)		/* ft_want_add */
{
	if
	:: pub[id] && !epg[id] && !((wantm[id] >> w) & 1) ->
#ifdef WANT_K0
		turn_global(id)
#else
		wantm[id] = wantm[id] | (1 << w); wantc[w]++;
		printf("P%d  ft_want_add: word %d\n", id, w)
#endif
	:: else
	fi
}

inline episode_lost(id, w)	/* ft_op_episode_lost */
{
	if
	:: pub[id] && !epg[id] ->
		if
		:: w != NONE -> want_add(id, w)
		:: else
		fi;
		if
		:: eplost[id] < WANT_M -> eplost[id]++
		:: else
		fi;
		if
		:: eplost[id] >= WANT_M -> turn_global(id)
		:: else
		fi
	:: else
	fi
}

inline episode_end(id)		/* ft_op_episode_end; the op is over */
{
	if
	:: pub[id] ->
		if
		:: (wantm[id] & 1) -> wantc[0]--
		:: else
		fi;
#if NW > 1
		if
		:: (wantm[id] & 2) -> wantc[1]--
		:: else
		fi;
#endif
		wantm[id] = 0;
		if
		:: epg[id] -> lglobal--; epg[id] = 0
		:: else
		fi;
		eplost[id] = 0;
		lactive--; pub[id] = 0;
		printf("P%d  ft_op_episode_end: active=%d\n", id, lactive)
	:: else
	fi;
	retry[id] = 0
}

/* ft_op_begin, first half: the queue decision and the enqueue.  Inside
 * an atomic.  Jumps to @notq when the op does not queue.  (A cpp macro:
 * an inline cannot take a label.) */
#define OP_BEGIN_Q(id, notq) \
	refw[id] = NONE; \
	if \
	:: QUEUES(id) -> \
		assert(!P_ORDER_ON || nown[id] == 0); \
		wref[id] = 0; \
		lane!id; lw[id] = 1; \
		printf("P%d  ft_op_begin: queues on the lane (retry=%d global=%d)\n", \
			id, retry[id], lglobal) \
	:: else -> \
		wref[id] = 0; \
		att_open(id); \
		goto notq \
	fi

#ifdef P_ORDER
#define P_ORDER_ON 1
#else
#define P_ORDER_ON 0
#endif

inline lane_enter(id)		/* ft_op_lane_enter after the lock; inside an atomic */
{
	lholder = id + 1;
	if
	:: (EARNED(id) || rk[id]) && !pub[id] -> lactive++; pub[id] = 1
	:: else
	fi;
	if		/* ft_rank_lane_enter: global at once */
	:: rk[id] -> turn_global(id)
	:: else
	fi;
	inlane[id] = 1;
	att_open(id)
}

inline lane_grant(id)		/* cds_fair_mutex_lock(&lane.lock) returns */
{
	do
	:: atomic { lholder == 0 && lane?[eval(id)] ->
		lane?eval(id);
#ifndef LN_NOBOUND
		lbyp = 0;
#endif
		lane_enter(id);
		printf("P%d  lane: granted (the oldest waiter), active=%d\n", id, lactive);
		break }
	:: atomic { lholder == 0 && !lane?[eval(id)] && LN_MAY ->
		lane??eval(id);
#ifndef LN_NOBOUND
		lbyp++;
#endif
		lane_enter(id);
		printf("P%d  lane: granted PAST the oldest waiter, active=%d\n", id, lactive);
		break }
	od
}

inline lane_unlock(id)		/* ft_op_lane_exit; inside an atomic */
{
	if
	:: inlane[id] -> lholder = 0; inlane[id] = 0; lw[id] = 0
	:: else
	fi
}

#ifdef P_MUTEX
#define PM_INC(w)	nheld[w]++; assert(nheld[w] <= 1)
#define PM_DEC(w)	nheld[w]--
#else
#define PM_INC(w)	skip
#define PM_DEC(w)	skip
#endif
#ifdef P_BULKEXCL
#define PBX		assert(bodyof == 0)
#else
#define PBX		skip
#endif

/*
 * ft_rank_promote_locked, then the unlock of ft_rank_lane_exit.  The
 * caller holds the lane under a global episode.  It takes N (word 0),
 * then with NW > 1 the child (word 1) while it holds N.  A take blocks
 * while the word is held (ft_rank_take_retry), and may give up at any
 * time then (its time limit).
 */
inline promote_locked(id)
{
	if
	:: atomic { owner[0] == 0 ->
		PBX; owner[0] = id + 1; nown[id]++; PM_INC(0);
		printf("P%d  ft_rank_promote_locked: take N (word 0)\n", id) };
#if NW > 1
		if
		:: atomic { owner[1] == 0 ->
			owner[1] = id + 1; nown[id]++; PM_INC(1);
			printf("P%d  ft_rank_promote_locked: take the child (word 1), holding N\n", id) }
		:: atomic { owner[1] != 0 ->
			printf("P%d  ft_rank_take_retry: the child REFUSED past the time limit\n", id) }
		fi;
#endif
		atomic {
			owner[0] = 0; nown[id]--; PM_DEC(0);
#if NW > 1
			if
			:: owner[1] == id + 1 -> owner[1] = 0; nown[id]--; PM_DEC(1)
			:: else
			fi;
#endif
			lane_unlock(id);
			printf("P%d  ft_rank_promote_locked: release; ft_rank_lane_exit: unlock\n", id) }
	:: atomic { owner[0] != 0 ->
		lane_unlock(id);
		printf("P%d  ft_rank_take_retry: N REFUSED past the time limit; ft_rank_lane_exit: unlock\n", id) }
	fi
}

inline wl_enqueue(id)		/* cds_fair_mutex_lock(&writer_lock) begins */
{
#ifdef P_ORDER
	assert(nown[id] == 0 && !inlane[id]);
#endif
	wlk!id
}

inline wl_grant(id)		/* cds_fair_mutex_lock(&writer_lock) returns */
{
	do
	:: atomic { wholder == 0 && wlk?[eval(id)] ->
		wlk?eval(id);
#ifndef WL_NOBOUND
		wbyp = 0;
#endif
		wholder = id + 1;
		printf("P%d  writer_lock: granted (the oldest waiter)\n", id);
		break }
	:: atomic { wholder == 0 && !wlk?[eval(id)] && WL_MAY ->
		wlk??eval(id);
#ifndef WL_NOBOUND
		wbyp++;
#endif
		wholder = id + 1;
		printf("P%d  writer_lock: granted PAST the oldest waiter\n", id);
		break }
	od
}

inline seq_done(id)		/* ft_bulk_gate_seq_done; inside an atomic */
{
	if
	:: tgt[id] > 0 ->
		sd = tgt[id]; si = 0;
		do
		:: si < NBULK ->
			if
			:: tgt[si] > sd -> tgt[si] = tgt[si] - sd
			:: else -> tgt[si] = 0
			fi;
			si++
		:: else -> break
		od;
		gs_started = gs_started - sd; sd = 0; si = 0
	:: else		/* a later owner was first (gate_seq_overtaken) */
	fi
}

inline gp_start(id)		/* synchronize_rcu begins; inside an atomic */
{
#ifdef P_SEAM
	assert(!((rd >> id) & 1) && !WL(id) && !inlane[id] && nown[id] == 0);
#endif
	gpw[id] = rd & ~(1 << id)
}

active [NBULK] proctype bulk()	/* ids 0..NBULK-1 */
{
	byte id, seg;
	bit own;

	id = _pid;
again:
	atomic {	/* ft_bulk_gate_enter_gp: the move_gate_lock section */
		bfl[id] = 1;
		if
		:: gate_nr == 0 -> own = 1	/* ft_bulk_state_has_consumer: FINE */
		:: else
		fi;
		gate_nr++;
		if
		:: COHERENT(id) ->
			if
			:: move_nr == 0 -> own = 1
			:: else
			fi;
			move_nr++
		:: else
		fi;
		if
		:: own -> gs_started++; tgt[id] = gs_started
		:: !own -> tgt[id] = gs_started	/* snap; 0: nothing pending */
		fi;
		printf("P%d  ft_bulk_gate_enter_gp: bulk_state=%d own_gp=%d seq/snap=%d\n",
			id, gate_nr, own, tgt[id])
	};
	if
	:: atomic { own ->
#ifdef RED_NO_GATE_GP
		gpw[id] = 0;
#else
		gp_start(id);
#endif
		printf("P%d  gate: synchronize_rcu begins, waits for sections %d\n", id, gpw[id]) };
		atomic { gpw[id] == 0 ->
			own = 0;
#ifndef RED_NO_SEQ_DONE
			seq_done(id);
#endif
			printf("P%d  gate: synchronize_rcu returns; ft_bulk_gate_seq_done\n", id) }
	:: atomic { !own && tgt[id] == 0 ->
		printf("P%d  gate: no sequence pending (or the cond wait is over)\n", id) }
	fi;
	atomic {	/* ft_bulk_lock_enter */
#ifdef P_ORDER
		assert(!WL(id) && !inlane[id] && !((rd >> id) & 1) && nown[id] == 0);
#endif
		blk!id;
		printf("P%d  ft_bulk_lock_enter: enqueue\n", id) };
	atomic { blk?<eval(id)> ->
		printf("P%d  bulk_lock: granted\n", id) };
	atomic {	/* ft_writer_lock_scope_enter: gate raised -> ft_writer_lock_take */
		wl_enqueue(id);
#ifdef ONLINE
		RLOCK(id);
#endif
		printf("P%d  ft_writer_lock_scope_enter: enqueue on writer_lock\n", id) };
	wl_grant(id);
	atomic { seg = 0; bodyof = id + 1 };
body:
#ifdef BULK_OP
bop:	atomic {	/* ft_op_begin */
		OP_BEGIN_Q(id, btake)
	};
	lane_grant(id);
btake:	atomic {	/* ft_dlm_lock_now: a holder of writer_lock ignores the want set */
#ifdef BULK_STALE
		if	/* a bail which no lock caused (a stale plan): it ages the op */
		:: retry[id] < LANE_AT ->
			age(id); episode_lost(id, NONE);
			att_close(id); lane_unlock(id);
			printf("P%d  bulk body: attempt bails (stale), retry=%d\n", id, retry[id]);
			goto bop
		:: true
		fi;
#endif
		if
		:: EARNER(id) -> want_add(id, 0)
		:: else
		fi;
		if
		:: owner[0] == 0 ->
			owner[0] = id + 1; nown[id]++;
#ifdef P_MUTEX
			nheld[0]++; assert(nheld[0] <= 1);
#endif
			printf("P%d  bulk body: take word 0\n", id)
		:: else ->
			printf("P%d  bulk body: word 0 REFUSED (held by P%d)\n", id, owner[0] - 1);
#ifdef P_BULKEXCL
			assert(false);
#endif
			age(id); episode_lost(id, 0);
			att_close(id); lane_unlock(id);
			goto bop
		fi
	};
	atomic {	/* commit; ft_op_end */
		owner[0] = 0; nown[id]--;
#ifdef P_MUTEX
		nheld[0]--;
#endif
		att_close(id); lane_unlock(id);
		episode_end(id);
		printf("P%d  bulk body: commit, release word 0, ft_op_end\n", id)
	};
#endif
	if
	:: atomic { seg < NSEAM ->	/* ft_writer_lock_gp_wait */
		seg++;
#ifndef RED_SEAM_KEEPS_WLOCK
		wholder = 0; bodyof = 0;
#ifdef ONLINE
		runlock(id);
#endif
#endif
		printf("P%d  ft_writer_lock_gp_wait: unlock writer_lock\n", id) };
		atomic {
#ifdef RED_SEAM_KEEPS_WLOCK
#ifdef ONLINE
			runlock(id);
#endif
#endif
			gp_start(id);
			printf("P%d  seam: synchronize_rcu begins, waits for sections %d\n", id, gpw[id]) };
#ifndef RED_SEAM_KEEPS_WLOCK
		atomic { gpw[id] == 0 ->
			wl_enqueue(id);
			printf("P%d  seam: synchronize_rcu returns; ft_writer_lock_park: enqueue\n", id) };
		wl_grant(id);
		atomic { bodyof = id + 1;
#ifdef ONLINE
			RLOCK(id);
#endif
			printf("P%d  seam: body goes on\n", id) };
#else
		atomic { gpw[id] == 0 ->
#ifdef ONLINE
			RLOCK(id);
#endif
			printf("P%d  seam: synchronize_rcu returns (RED: lock kept)\n", id) };
#endif
		goto body
	:: atomic { seg >= NSEAM ->	/* scope exit; ft_bulk_gate_exit: ft_bulk_lock_exit */
		wholder = 0; bodyof = 0; seg = 0;
#ifdef ONLINE
		runlock(id);
#endif
		blk?eval(id);
		printf("P%d  ft_writer_lock_scope_exit; ft_bulk_lock_exit\n", id) }
	fi;
	atomic {	/* ft_bulk_gate_exit: the move_gate_lock section */
		if
		:: COHERENT(id) -> move_nr--
		:: else
		fi;
		gate_nr--;
		bfl[id] = 0;
		printf("P%d  ft_bulk_gate_exit: bulk_state=%d\n", id, gate_nr)
#ifdef BULK_LOOP
		; goto again
#endif
	}
}

active [NWR] proctype writer()	/* ids NBULK..NP-1: a point op loop */
{
	byte id, w;
	bit laned;
#if WOPS > 0
	byte ops;
#endif

	id = _pid;
newop:
#if WOPS > 0
	if
	:: atomic { ops < WOPS -> ops++ }
	:: atomic { ops >= WOPS -> goto stop }
	fi;
#endif
	atomic {	/* ft_writer_lock_scope_enter: read_lock */
		inop[id] = 1;
		RLOCK(id);
		printf("P%d  ft_writer_lock_scope_enter: read_lock\n", id)
	};
	if		/* the ONE load of bulk_state */
	:: atomic { gate_nr == 0 ->
		printf("P%d  scope: gate clear, FINE, keeps the section\n", id) }
	:: atomic { gate_nr != 0 ->
#ifndef ONLINE
		runlock(id);
#endif
		wl_enqueue(id);
		printf("P%d  scope: gate RAISED, read_unlock, enqueue on writer_lock\n", id) };
		wl_grant(id)
	fi;
attempt:
	atomic {	/* ft_op_begin */
		OP_BEGIN_Q(id, take)
	};
	lane_grant(id);
take:
#ifdef RED_FLIP_IN_LANE
	if
	:: atomic { !WL(id) && gate_nr != 0 ->
#ifndef ONLINE
		runlock(id);
#endif
		wl_enqueue(id);
		printf("P%d  RED: gate raised mid-op, enqueue on writer_lock (in lane: %d)\n",
			id, inlane[id]) };
		wl_grant(id)
	:: atomic { WL(id) || gate_nr == 0 -> skip }
	fi;
#endif
	atomic {	/* descend; ft_dlm_acquire_set -> ft_dlm_lock_now */
		if
		:: w = 0
#if NW > 1
		:: w = 1
#endif
		fi;
		if
		:: EARNER(id) -> want_add(id, w)
		:: !EARNER(id) && STEERS(id, w) ->
#ifdef P_WANT_SELF
			assert(!((wantm[id] >> w) & 1));
#endif
			wref[id] = 1;
			printf("P%d  ft_dlm_lock_now: word %d in the want set, refuses itself\n", id, w);
			goto refused
		:: else
		fi;
		if
#ifdef RED_NOCAS
		:: true ->
#else
		:: owner[w] == 0 ->
#endif
#ifdef P_BULKEXCL
			assert(bodyof == 0);
#endif
			owner[w] = id + 1; nown[id]++;
#ifdef P_MUTEX
			nheld[w]++; assert(nheld[w] <= 1);
#endif
			printf("P%d  ft_dlm_lock_now: take word %d (writer_lock held: %d, in lane: %d)\n",
				id, w, WL(id), inlane[id])
		:: else ->
			refw[id] = w;
			printf("P%d  ft_dlm_lock_now: word %d REFUSED (held by P%d)\n",
				id, w, owner[w] - 1);
			goto refused
		fi
	};
	atomic {	/* the commit releases the word; ft_op_attempt_close */
		owner[w] = 0; nown[id]--;
#ifdef P_MUTEX
		nheld[w]--;
#endif
		att_close(id); lane_unlock(id);
		printf("P%d  commit, release word %d, attempt closed\n", id, w);
		w = 0
	};
	atomic {	/* ft_op_episode_end; ft_writer_lock_scope_exit */
		episode_end(id);
#ifdef W_PROMOTE
		/* ft_rank_scope_follow_on -> ft_rank_promote: only a scope with
		 * a section; it samples the gate again; then ft_rank_lane_enter */
		if
		:: !WL(id) && gate_nr == 0 ->
			rk[id] = 1; lane!id; lw[id] = 1;
			printf("P%d  ft_rank_promote: follow-on, queues on the lane\n", id);
			goto promote
		:: true		/* no candidate, or the gate is raised */
		fi;
#endif
		if
		:: WL(id) -> wholder = 0
		:: else
		fi;
		runlock(id);
		inop[id] = 0;
		printf("P%d  op done, scope exit\n", id)
	};
	goto newop;
#ifdef W_PROMOTE
promote:
	lane_grant(id);
	promote_locked(id);
	atomic {	/* ft_op_episode_end of the rank op; the scope's read_unlock */
		episode_end(id); rk[id] = 0;
		runlock(id);
		inop[id] = 0;
		printf("P%d  follow-on over, scope exit\n", id)
	};
	goto newop;
#endif
refused:
	atomic {	/* ft_txn_attempt_bail */
		laned = inlane[id];
		if
		:: !wref[id] -> age(id)
		:: else		/* a want refusal does not age */
		fi;
		episode_lost(id, refw[id]);
		w = 0;
		lane_unlock(id);
		printf("P%d  ft_txn_attempt_bail: retry=%d laned=%d\n", id, retry[id], laned);
		if
		:: !laned -> att_close(id); refw[id] = NONE; goto attempt
		:: else		/* the bridging section stays open */
		fi
	};
	atomic { WAIT_OVER(id) ->	/* ft_lane_refused_wait */
		laned = 0; refw[id] = NONE;
		att_close(id);
		printf("P%d  ft_lane_refused_wait: over\n", id) };
	goto attempt;
#if WOPS > 0
stop:	skip
#endif
}

#if NRC > 0
active [NRC] proctype recount()	/* id NBULK+NWR: cds_ft_rank_recount_step, ft-lifecycle.h:1990 */
{
	byte id;

	id = _pid;
again:
	atomic {	/* CDS_FT_SCOPED_WRITER: read_lock */
		rcin = 1;
		RLOCK(id);
		printf("P%d  recount: ft_writer_lock_scope_enter: read_lock\n", id)
	};
	if
	:: atomic { gate_nr == 0 ->	/* FINE; flavor->read_lock nests; ft_rank_lane_enter */
		rk[id] = 1; lane!id; lw[id] = 1;
		printf("P%d  recount: gate clear; queues on the lane\n", id) }
	:: atomic { gate_nr != 0 ->
#ifndef ONLINE
		runlock(id);
#endif
		wl_enqueue(id);
		printf("P%d  recount: gate RAISED, enqueue on writer_lock\n", id) };
		wl_grant(id);
		atomic {	/* flavor->read_lock; ft_rank_lane_enter */
			RLOCK(id);
			rk[id] = 1; lane!id; lw[id] = 1;
			printf("P%d  recount: read_lock; queues on the lane, holding writer_lock\n", id) }
	fi;
	lane_grant(id);
	promote_locked(id);
	atomic {	/* ft_op_episode_end; read_unlock; scope exit */
		episode_end(id); rk[id] = 0;
		if
		:: WL(id) -> wholder = 0
		:: else
		fi;
		runlock(id);
		rcin = 0;
		printf("P%d  recount: step returns\n", id)
#ifdef RC_LOOP
		; goto again
#endif
	}
}

ltl p_step { [] (rcin -> <> !rcin) }
#endif
#if NBULK > 0
ltl p_bulk { [] (bfl[0] -> <> !bfl[0]) }
#endif
ltl p_wlive { [] ((retry[W1] >= LANE_AT) -> <> (retry[W1] < LANE_AT)) }
ltl p_wop { [] (inop[W1] -> <> !inop[W1]) }
ltl p_strand { [] ((gate_nr > 0 && lw[W1]) -> <> !inop[W1]) }
