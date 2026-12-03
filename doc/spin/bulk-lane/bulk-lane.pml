/*
 * bulk-lane.pml -- the Fractal Trie bulk gate and window, the FT-wide
 * writer lock, the escalation lane, node lock words, promotions, recount
 * steps, compaction steps and grace periods, on one FINE shared trie.
 *
 * Models: userspace-rcu, commit e59f2720 (branch ft/combined).  Read
 * with git show; nothing was built or run except spin and gcc on this
 * file.  Scripts: run.sh (one configuration), batch.sh (all of them),
 * summary.sh, trail.sh.  Results: RUN-REPORT-2026-12-02.txt (head) and
 * RUN-REPORT-2026-12-02-gate-seq.txt (-DFIX_GATE_SEQ).
 * With -DFIX_GATE_SEQ the gate's wait is the one of commit 3d950a41
 * (branch ft/gate-seq, ft_bulk_gate_enter_gp at
 * fractal-trie-internal.h:5362).  That is the wait the code now uses.
 * Only the gate entry changes with the knob: the rest is still read at
 * e59f2720.
 * The lane, the episode count and the lock words are those of
 * doc/spin/compact-lane/compact-lane.pml (its FIX_EPISODE is the code now).
 *
 * QUESTION.  Does every wait end?  The waits: the gate's grace period, the
 * bulk lock, the FT-wide writer lock (scope entry and the park after a
 * seam), a seam's grace period, the lane, a refused word (bounded), a
 * promotion's take (bounded).
 *
 * ACTORS (ids in this order; NP = NBULK + NWR + NRC + NCO)
 *  bulk     0..NBULK-1   one bulk op: gate, gate GP, bulk lock, FT-wide
 *                        lock, NSEAM + 1 body segments with a drain seam
 *                        between two.  A segment does nothing, or one
 *                        bracketed op (ft_op_begin .. ft_op_end, one word),
 *                        or the root path (word 0, no ft_op_begin).
 *  writer   NWR of them  FINE point ops: scope, attempts (one word, two
 *                        with -DTWOWORD), then with -DW_PROMOTE the
 *                        follow-on promotion at the scope exit.
 *  recount  NRC (0..1)   cds_ft_rank_recount_step: scope, read section,
 *                        a lane episode, one promotion.
 *  compact  NCO (0..1)   ft_compact_step, one key: read section, scope, an
 *                        op per walk, the refused wait capped at CWAITS.
 *
 * ---------------------------------------------------------------------
 * LOCK TABLE (decides the steps)
 *
 *  field              writers serialized by        read without it
 *  -----------------  ---------------------------  ----------------------
 *  bulk_gate_nr,      move_gate_lock (pthread      bulk_state: ONE load in
 *  gate_gp_nr,        mutex; no wait under it      ft_writer_lock_scope_
 *  bulk_state         except the cond wait)        enter (ft_bulk_active),
 *                                                  inside a read section;
 *                                                  one load in
 *                                                  ft_rank_promote
 *  gate_seq_started,  move_gate_lock (3d950a41,    never: every access is
 *  gate_seq_done      in place of gate_gp_nr)      under the lock
 *  bulk_lock queue    cds_fair_mutex (FIFO)        -
 *  writer_lock queue  cds_fair_mutex (FIFO)        -
 *  lane.lock queue    cds_fair_mutex (FIFO)        -
 *  lane.active        uatomic inc/sub (a count)    ft_op_begin: one load
 *                                                  before the op queues
 *  node lock word,    itself: one cmpxchg          ft_lane_refused_wait
 *  root_lock          (ft_dlm_lock_now); released  polls it
 *                     by the holder
 *  read sections      per thread                   a grace period waits
 *                                                  for each section which
 *                                                  began before it
 *  op->retry, in_lane, lane_published, ft_acq_refused_word,
 *  ft_wlock_held, ft_wscope_rcu_held: thread-local.
 *
 * STEPS (each line is one atomic step; the real function is in the printf)
 *  gate enter      the move_gate_lock section: nr++, bulk_state, own_gp.
 *  GP start        the snapshot of the sections open now (gpw bitmask).
 *                  Separate from the gate store: a point op may open its
 *                  section, or sample, between the two.
 *  GP end          blocks until every snapshotted section closed.
 *  cond wait       a bulk op which found gate_gp_nr != 0 in its gate
 *                  section waits for gate_gp_nr == 0.
 *  With -DFIX_GATE_SEQ (3d950a41), in place of the three gate steps:
 *  gate enter      the same section; an owner also takes my_seq =
 *                  ++gate_seq_started in it (5466); a non-owner which
 *                  finds a sequence pending takes snap =
 *                  gate_seq_started in it (5554) and waits.
 *  GP end          synchronize_rcu returns.  No lock: its own step.
 *  seq done        ft_bulk_gate_seq_done (5340), one move_gate_lock
 *                  section: gate_seq_done = max(gate_seq_done, my_seq),
 *                  broadcast.
 *  cond wait       passes once gate_seq_done reached snap (5562-5564).
 *                  The guard never becomes false again: snap is fixed.
 *  fair mutexes    enqueue (the tail exchange) and grant, two steps.
 *  scope enter     read_lock; then ONE load of bulk_state: clear keeps
 *                  the section, raised drops it and queues on the FT-wide
 *                  lock.  Two steps: this split is the code's own fix.
 *  ft_op_begin     as compact-lane.pml: load lane.active, enqueue, grant,
 *                  enter (publish if earned) + the attempt's read_lock.
 *  take / commit   one cmpxchg try-take; the commit releases.
 *  attempt close   read_unlock + lane unlock; episode end separate.
 *  bail            age, close; a laned attempt then waits for the refused
 *                  word inside a bridging read section (one step which
 *                  passes when the word is clear or, unless NO_TIMEOUT,
 *                  at any time).
 *  seam            ft_writer_lock_gp_wait: unlock, GP start, GP end +
 *                  park enqueue, grant.
 *  promotion       check bulk_state (FINE gives up when raised), lane
 *                  lock, publish, take N (blocks while refused; may give
 *                  up at any time unless NO_TIMEOUT), take the child the
 *                  same way while holding N, store + release, lane
 *                  unlock, episode end.
 *
 * ---------------------------------------------------------------------
 * INVARIANTS (one knob each)
 *
 *  invalid end      no state where every actor waits (pan without -E).
 *                   A grace period held back by a section of a waiting
 *                   actor is such a state.
 *  -DP_MUTEX        a lock word never has two holders.
 *                   Red control: RED_NOCAS.
 *  -DP_SEAM         at the start of any grace period wait the waiter is
 *                   not in the lane, holds no node lock, holds no read
 *                   section, and does not hold the FT-wide lock.
 *                   The code checks it with assert(!ft_op_in_lane()),
 *                   ft_seam_check and assert(!ft_wlock_held).
 *                   Red controls: RED_GP_IN_LANE, RED_SEAM_KEEPS_WLOCK,
 *                   RED_ROOT_ACROSS_SEAM.
 *  -DP_NOHOLDWAIT   no actor queues on the lane while it holds a node
 *                   lock.  The code asserts it too (urcu_assert_debug
 *                   in ft_op_lane_enter).  Red control: RED_ENTER_HOLDING.
 *  -DP_ORDER        no actor queues on the FT-wide lock while it holds a
 *                   node lock or the lane; none queues on the bulk lock
 *                   while it holds the FT-wide lock, the lane, a node
 *                   lock or a read section.  This is the lock order
 *                   bulk_lock -> writer_lock -> lane -> words.
 *  -DP_BULKEXCL     while a bulk op is in its body (bulk lock and FT-wide
 *                   lock held, not at a seam) no other actor takes a lock
 *                   word, and no take of the bulk op's bracketed op is
 *                   refused.  ft-compact.h: "Excluding that case is
 *                   what lets bulk ops take no node lock of their own".
 *                   Red controls: RED_SAMPLE_FIRST,
 *                   RED_NO_GATE_GP.
 *  -DP_ROOTTAKE     the bulk op's root take is never refused.  Every
 *                   caller of ft_root_lock_take ignores its return, and
 *                   ft_flip_txn_record_root aborts on an unheld root of
 *                   a shared FINE trie.
 *
 *  -DP_SEQIDLE      (FIX_GATE_SEQ only) after each ft_bulk_gate_seq_done,
 *                   gate_seq_started - gate_seq_done is at most the
 *                   number of owners still in flight.  With no owner
 *                   left this is the assertion of cds_ft_destroy,
 *                   gate_seq_done == gate_seq_started
 *                   (ft-lifecycle.h:1171-1177): every seq <= started
 *                   has an owner which raises done to at least seq.
 *                   Red control: RED_SEQ_NOMAX.
 *
 *  ltl p_bulk       [] (bulk 0 in flight -> <> not in flight).
 *  ltl p_bulk_nc    the same, except for the runs where bulk 0 stays for
 *                   ever in the gate's cond wait (while (gate_gp_nr)
 *                   pthread_cond_wait).  That wait has no hand-off: a
 *                   rekey which starts again and again (COHERENT1 with
 *                   BULK_LOOP) owns a new gate grace period each time, so
 *                   the wait is enabled only from time to time, which
 *                   weak fairness does not serve.  p_bulk fails there by
 *                   that run; p_bulk_nc says whether it is the only one.
 *  ltl p_wlive      [] (writer 1 earned the lane -> <> its op commits).
 *  ltl p_step       [] (a recount step began -> <> it returned).
 *  ltl p_prom       [] (writer 1 began a promotion -> <> it is over).
 *  ltl p_comp       [] (a compaction step began -> <> it returned).
 *                   All under weak fairness (pan -a -f).
 *
 * KNOBS
 *  sizes   NBULK (1..3), NWR (0..3), NRC (0..1), NCO (0..1), NW (lock
 *          words, 1..2; word 0 is the root word), NSEAM (seams of a bulk
 *          op, 0..2), LANE_AT (lost attempts which earn the lane; real
 *          64..4096), CWAITS (FT_COMPACT_STEP_WAITS; real 8).
 *  env     WOPS=n     each writer stops after n ops (0: never stops).
 *          BULK_LOOP  the bulk op starts again for ever.
 *          BULK_LOOP0 only bulk op 0 starts again; the others run once.
 *          RC_LOOP    the recount step starts again for ever.
 *          CO_LOOP    the compaction step starts again for ever.
 *          CO_KEEP    a BUSY compaction step keeps its lane episode for
 *                     the next step (cds_ft_compact, keep = true).  Else
 *                     the episode ends after the step left its scope and
 *                     its section (the public step).
 *          COHERENT1  bulk op 1 is a rekey (FT_BULK_COHERENT, the move
 *                     gate): it owns a gate grace period also when it
 *                     joins an open window (move_gate_nr 0 -> 1).
 *          W_PROMOTE  writers run the follow-on promotion.
 *          TWOWORD    a writer may take both words in one attempt.
 *          ONLINE     QSBR, or a caller's own read section around each
 *                     call: an actor is a reader from the start of its
 *                     op to its end, also while it waits on the FT-wide
 *                     lock (ft_writer_lock_take stays online) and on the
 *                     lane.  The bulk op is a reader in its body and
 *                     while it queues at its scope entry; it is offline
 *                     in every grace period, on the bulk lock and in the
 *                     park (ft_writer_lock_park).
 *          NO_TIMEOUT the refused wait and the promotion's takes never
 *                     give up.
 *  fix     FIX_GATE_SEQ  the gate sequence of 3d950a41 in place of
 *                     gate_gp_nr.  The model keeps the two counters
 *                     relative to gate_seq_done, so they stay small in
 *                     a run which never ends: gs_started is
 *                     gate_seq_started - gate_seq_done, gs_tgt[b] is
 *                     my_seq or snap of bulk b minus gate_seq_done.
 *                     When gate_seq_done moves, every value in use
 *                     moves the other way.  A target done has reached
 *                     is kept as 0 (only its sign is read).
 *          Bugs planted in the fix (each needs FIX_GATE_SEQ):
 *          RED_SEQ_REREAD  the waiter reads its target again at each
 *                     wake-up: while (ft_bulk_gate_gp_pending()) wait.
 *                     This is the wait of e59f2720 (gate_gp_nr != 0).
 *          RED_SEQ_NOMAX   the owner stores gate_seq_done = my_seq
 *                     without the test: an owner which ends after a
 *                     later one takes gate_seq_done back.
 *          RED_SEQ_NOWAIT  a non-owner never waits.
 *  bugs    RED_GP_IN_LANE       the bulk op's bracket is a published lane
 *                     episode and a seam sits inside it.
 *          RED_SEAM_KEEPS_WLOCK a seam waits for its grace period with
 *                     the FT-wide lock held.
 *          RED_SAMPLE_FIRST     the scope samples the gate BEFORE it
 *                     opens its section (the code before the fix which
 *                     ft_writer_lock_scope_enter documents).
 *          RED_NO_GATE_GP       the gate waits for no grace period.
 *          RED_ROOT_ACROSS_SEAM the root word taken in a segment is
 *                     released after the seam which follows.
 *          RED_NO_ACTIVE_CHECK  ft_op_begin ignores lane.active (the lane
 *                     before the episode scheme, as NO_ACTIVE_CHECK of
 *                     compact-lane.pml).
 *          RED_NOCAS            a writer's take ignores the holder.
 *          RED_ENTER_HOLDING    a writer passes through the lane between
 *                     its take and its commit.
 *
 * NOT MODELLED (the assumption which stands in is after the colon)
 *  - Weak memory ordering: Spin is sequentially consistent.  The pairing
 *    of the lane.active publish with the word's release is the subject of
 *    doc/litmus/FT-lane-active+refused+rebegin*.
 *  - Time: every bounded wait (ft_lane_refused_wait, ft_rank_take_retry,
 *    FT_RANK_STEP_NS) is "may give up at any time".  The model cannot say
 *    how long anything takes.
 *  - COARSE, external-sync and exclusive tries, and the COARSE promotion
 *    (ft_rank_promote_excl): every scope takes the FT-wide lock there.
 *  - The second trie of a graft or merge: the source is exclusive
 *    (asserted or refused BUSY in the code), so it has no waiter.
 *  - ft->root_lock and the root node's lock word are one word here (word
 *    0), taken by writers, promotions, compaction and the bulk root path.
 *    In the code promotions take node words only, never root_lock.
 *  - ft_acq_lane_backoff (the second door to the lane), park_quiescent,
 *    ft_acq_contended ageing: an op ages one per lost attempt.
 *  - The transient read section of the bulk op's own scope entry, and
 *    the online instants of a QSBR bulk thread between two waits.
 *  - Plain readers, and the reader side of the move gate (move_active):
 *    a reader never waits, its section ends.
 *  - Callers which break the API: a bulk op called inside a read section
 *    (the gate's grace period would wait for its own caller).
 *  - Seams of non-bulk callers (cds_ft_make_exclusive), nested scopes
 *    (ft_wlock_depth), the commit engine, the ordered list locks, a
 *    recount step of more than one node, a compaction step of more than
 *    one key, the stale-plan retries of compaction (compact-lane.pml).
 *  - What a refused bulk root take does next: the model flags it
 *    (P_ROOTTAKE) and goes on without the record; the code calls abort().
 */

#ifndef NBULK
#define NBULK 1
#endif
#ifndef NWR
#define NWR 1
#endif
#ifndef NRC
#define NRC 0
#endif
#ifndef NCO
#define NCO 0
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
#ifndef CWAITS
#define CWAITS 1
#endif
#ifndef WOPS
#define WOPS 0
#endif

#define NP	(NBULK + NWR + NRC + NCO)
#define NONE	255
#define W1	NBULK			/* id of writer 1 */

chan lane = [NP] of { byte };		/* lane.lock: FIFO, the head holds */
chan wlk = [NP] of { byte };		/* writer_lock */
chan blk = [NBULK] of { byte };		/* bulk_lock */
byte lholder, wholder;			/* ghost: id + 1 of the holder */
byte bodyof;				/* ghost: id + 1 of the bulk op in its body */
byte lactive;				/* lane->active (a count) */
byte gate_nr;				/* bulk_gate_nr == bulk_state */
#ifdef FIX_GATE_SEQ
short gs_started;			/* gate_seq_started - gate_seq_done */
short gs_tgt[NBULK];			/* my_seq or snap, - gate_seq_done */
bit gs_use[NBULK];			/* gs_tgt[b] is a live my_seq or snap */
byte gs_own;				/* ghost: owners which took a sequence
					 * and did not reach seq_done yet */
short gs_d;				/* scratch of gate_seq_done_ */
#else
byte gate_gp_nr;
#endif
byte owner[NW];				/* lock word: 0 free, else id + 1 */
byte nheld[NW];				/* ghost: holders of the word */
byte rd[NP];				/* read-side nesting */
byte gpw[NBULK];			/* GP of bulk b waits for these ids (bits) */

byte retry[NP];				/* op->retry, saturating at LANE_AT */
bit inlane[NP];				/* op->in_lane */
bit pub[NP];				/* op->lane_published */
byte refw[NP] = NONE;			/* ft_acq_refused_word */
byte nown[NP];				/* ghost: lock words held */

bit binflight, rcstep, wprom, costep;	/* ghosts for the ltl properties */
bit condw;				/* ghost: bulk 0 is in the gate's cond wait */
byte gi;				/* scratch of gp_start, 0 outside it */

#define EARNED(id)	(retry[id] >= LANE_AT)
#ifdef NO_TIMEOUT
#define WAIT_OVER(id)	(refw[id] == NONE || owner[refw[id]] == 0)
#else
#define WAIT_OVER(id)	true
#endif

inline rd_lock(id)
{
	rd[id]++
}

inline rd_unlock(id)
{
	d_step {
		assert(rd[id] > 0);
		rd[id]--;
		if
		:: rd[id] == 0 ->
			gpw[0] = gpw[0] & (255 - (1 << id));
#if NBULK > 1
			gpw[1] = gpw[1] & (255 - (1 << id))
#endif
#if NBULK > 2
			; gpw[2] = gpw[2] & (255 - (1 << id))
#endif
		:: else
		fi
	}
}

/* synchronize_rcu, first half: wait for the sections open now. */
inline gp_start(id)
{
	d_step {
#ifdef P_SEAM
		assert(!inlane[id]);		/* assert(!ft_op_in_lane()) */
		assert(nown[id] == 0);		/* ft_seam_check */
		assert(wholder != id + 1);	/* a holder never waits for a GP */
		assert(rd[id] == 0);
#endif
		gpw[id] = 0;
		gi = 0;
		do
		:: gi < NP ->
			if
			:: gi != id && rd[gi] > 0 ->
				gpw[id] = gpw[id] | (1 << gi)
			:: else
			fi;
			gi++
		:: else -> break
		od;
		gi = 0;
		printf("P%d  synchronize_rcu: waits for mask %d\n", id, gpw[id])
	}
}

inline take(id, tw)
{
	owner[tw] = id + 1; nheld[tw]++; nown[id]++;
#ifdef P_MUTEX
	assert(nheld[tw] <= 1);
#endif
	printf("P%d  ft_dlm_lock_now: take word %d\n", id, tw)
}

inline release(id, tw)
{
	owner[tw] = 0; nheld[tw]--; nown[id]--
}

inline age(id)			/* ft_op_conflict */
{
	if
	:: retry[id] < LANE_AT -> retry[id]++
	:: else
	fi
}

inline publish(id)		/* ft_op_lane_publish */
{
	if
	:: !pub[id] -> lactive++; pub[id] = 1
	:: else
	fi
}

inline lane_lock(id)		/* cds_fair_mutex_lock(&lane->lock) */
{
	atomic {
#ifdef P_NOHOLDWAIT
		assert(nown[id] == 0);
#endif
		lane!id;
		printf("P%d  lane: enqueue\n", id)
	};
	atomic {
		lane?<eval(id)>;
		lholder = id + 1;
		printf("P%d  lane: granted\n", id)
	}
}

inline lane_unlock(id)		/* inside an atomic */
{
	lane?eval(id);
	lholder = 0;
	inlane[id] = 0
}

inline wlk_enqueue(id)		/* inside an atomic */
{
#ifdef P_ORDER
	assert(nown[id] == 0 && !inlane[id]);
#endif
	wlk!id;
	printf("P%d  writer_lock: enqueue\n", id)
}

inline wlk_unlock(id)		/* inside an atomic */
{
	wlk?eval(id);
	wholder = 0
}

/*
 * ft_op_begin.  With no lane entry it is one step, which jumps to @next
 * (a label right after the call).  A cpp macro: an inline cannot take a
 * label.
 */
inline op_begin_load(id)	/* inside an atomic */
{
	refw[id] = NONE;
	if
	:: !inlane[id] ->
#ifdef RED_NO_ACTIVE_CHECK
		want = EARNED(id)
#else
		want = (lactive != 0 || EARNED(id))
#endif
	:: else ->
		want = 0;
		if
		:: !pub[id] && EARNED(id) -> publish(id)
		:: else
		fi
	fi;
	printf("P%d  ft_op_begin: active=%d retry=%d in_lane=%d -> %d\n",
		id, lactive, retry[id], inlane[id], want)
}

inline op_lane_enter(id)	/* ft_op_lane_enter after the lock, then read_lock */
{
	atomic {
		if
		:: EARNED(id) -> publish(id)
		:: else
		fi;
		inlane[id] = 1;
		rd_lock(id);
		printf("P%d  ft_op_lane_enter: in lane, active=%d published=%d\n",
			id, lactive, pub[id])
	}
}

#define op_begin(id, next) \
	atomic { op_begin_load(id); \
		if \
		:: !want -> rd_lock(id); goto next \
		:: else -> want = 0 \
		fi }; \
	lane_lock(id); \
	op_lane_enter(id)

/* ft_op_attempt_close: read_unlock, leave the lane.  Inside an atomic. */
inline attempt_close(id)
{
	rd_unlock(id);
	if
	:: inlane[id] -> lane_unlock(id);
		printf("P%d  ft_op_lane_exit: unlock\n", id)
	:: else
	fi
}

/* ft_op_episode_end + the op is over.  Inside an atomic. */
inline episode_end(id)
{
	if
	:: pub[id] -> lactive--; pub[id] = 0
	:: else
	fi;
	retry[id] = 0
}

/* ft_op_end: two steps when the op owes an episode, else one. */
inline op_end_episode(id)
{
	atomic { episode_end(id);
		printf("P%d  ft_op_episode_end: active=%d\n", id, lactive) }
}

#define op_end(id, next) \
	atomic { attempt_close(id); \
		if \
		:: !pub[id] -> retry[id] = 0; goto next \
		:: else \
		fi }; \
	op_end_episode(id)

/*
 * ft_txn_attempt_bail.  A laned attempt opens a bridging section before
 * it closes its own, and waits for the refused word inside it.
 */
inline bail(id)
{
	atomic {
		laned = inlane[id];
		age(id);
		if
		:: laned -> lane_unlock(id)	/* bridge: rd unchanged */
		:: else -> rd_unlock(id); refw[id] = NONE
		fi;
		printf("P%d  ft_txn_attempt_bail: retry=%d laned=%d\n",
			id, retry[id], laned)
	};
	if
	:: atomic { laned && WAIT_OVER(id) ->
		laned = 0; refw[id] = NONE; rd_unlock(id);
		printf("P%d  ft_lane_refused_wait: over\n", id) }
	:: atomic { !laned -> skip }
	fi
}

/*
 * ft_writer_lock_scope_enter, FINE arm.  @rcu: the scope keeps its read
 * section (gate clear).  Else it holds the FT-wide lock.
 */
inline scope_enter(id, rcu)
{
#ifdef RED_SAMPLE_FIRST
	atomic { rcu = (gate_nr == 0);
		printf("P%d  scope_enter: RED sample first, bulk_state=%d\n",
			id, gate_nr) };
	if
	:: atomic { rcu -> rd_lock(id) }
	:: atomic { !rcu -> wlk_enqueue(id) }
	fi;
#else
	atomic { rd_lock(id); printf("P%d  scope_enter: read_lock\n", id) };
	atomic {
		rcu = (gate_nr == 0);
		printf("P%d  scope_enter: bulk_state=%d\n", id, gate_nr);
		if
		:: !rcu -> rd_unlock(id); wlk_enqueue(id)
		:: else
		fi
	};
#endif
	if
	:: atomic { !rcu -> wlk?<eval(id)>; wholder = id + 1;
#ifdef P_BULKEXCL
		assert(bodyof == 0);
#endif
		printf("P%d  writer_lock: granted\n", id) }
	:: atomic { rcu -> skip }
	fi
}

inline scope_exit(id, rcu)	/* inside an atomic */
{
	if
	:: rcu -> rd_unlock(id)
	:: else -> wlk_unlock(id)
	fi;
	rcu = 0;
	printf("P%d  scope_exit\n", id)
}

/*
 * ft_rank_promote_locked, the lane held and published.  N is any word;
 * with two words the other one may be its internal child.  A take blocks
 * while the word is held (ft_rank_take_retry spins) and may give up at
 * any time (the deadline, or a tombstone), unless NO_TIMEOUT.
 */
inline promote(id)
{
	atomic {
		if
		:: pw = 0
#if NW > 1
		:: pw = 1
#endif
		fi;
#ifdef P_BULKEXCL
		assert(bodyof == 0);
#endif
		if
		:: owner[pw] == 0 -> take(id, pw); pn = 1
#ifndef NO_TIMEOUT
		:: true -> pn = 0;
			printf("P%d  ft_rank_take_retry: gave up on N=%d\n", id, pw)
#endif
		fi
	};
#if NW > 1
	if
	:: atomic { pn && owner[1 - pw] == 0 -> take(id, 1 - pw); pn = 2 }
	:: atomic { pn -> printf("P%d  promote: no child taken\n", id) }
	:: atomic { !pn -> skip }
	fi;
#endif
	atomic {
		if
		:: pn == 2 -> release(id, 1 - pw); release(id, pw)
		:: pn == 1 -> release(id, pw)
		:: else
		fi;
		printf("P%d  ft_rank_promote_locked: release (took %d)\n", id, pn);
		pn = 0; pw = 0
	}
}

/* ft_rank_lane_enter .. ft_rank_lane_exit around one promotion. */
inline rank_episode(id)
{
	lane_lock(id);
	atomic { publish(id); inlane[id] = 1;
		printf("P%d  ft_rank_lane_enter: active=%d\n", id, lactive) };
	promote(id);
	atomic { lane_unlock(id);
		printf("P%d  ft_rank_lane_exit: unlock\n", id) };
	atomic { episode_end(id);
		printf("P%d  ft_rank_lane_exit: episode end, active=%d\n",
			id, lactive) }
}

/* ft_writer_lock_gp_wait. */
inline seam(id)
{
	atomic {
#ifndef RED_SEAM_KEEPS_WLOCK
		wlk_unlock(id); bodyof = 0;
#endif
#ifdef ONLINE
		rd_unlock(id);		/* synchronize_rcu goes offline */
#endif
		printf("P%d  ft_writer_lock_gp_wait: seam %d\n", id, seg)
	};
	gp_start(id);
#ifndef RED_SEAM_KEEPS_WLOCK
	atomic { gpw[id] == 0 -> wlk_enqueue(id);
		printf("P%d  GP over; ft_writer_lock_park\n", id) };
	atomic { wlk?<eval(id)>; wholder = id + 1; bodyof = id + 1;
#ifdef ONLINE
		rd_lock(id);
#endif
		printf("P%d  writer_lock: granted (park)\n", id) }
#else
	atomic { gpw[id] == 0 ->
#ifdef ONLINE
		rd_lock(id);
#endif
		printf("P%d  GP over (RED: lock kept)\n", id) }
#endif
}

#ifdef FIX_GATE_SEQ
/*
 * gate_seq_done moved up by gs_d (down when gs_d < 0, RED_SEQ_NOMAX only):
 * the target of bulk b moves the other way.  Without RED_SEQ_NOMAX
 * gate_seq_done never moves down, so a target it reached stays reached and
 * is kept as 0.
 */
#ifdef RED_SEQ_NOMAX
#define GS_REBASE(b)	gs_tgt[b] = (gs_use[b] -> gs_tgt[b] - gs_d : 0)
#else
#define GS_REBASE(b)	gs_tgt[b] = (gs_use[b] && gs_tgt[b] > gs_d -> gs_tgt[b] - gs_d : 0)
#endif

/* my_seq = ++ft->gate_seq_started, in the publish section (5466) */
inline gate_seq_own(id)
{
	gs_started++; gs_tgt[id] = gs_started; gs_use[id] = 1; gs_own++
}

/* ft_bulk_gate_seq_done (5340): one move_gate_lock section */
inline gate_seq_done_(id)
{
	d_step {
#ifdef RED_SEQ_NOMAX
		gs_d = gs_tgt[id];	/* gate_seq_done = my_seq, no test */
#else
		gs_d = (gs_tgt[id] > 0 -> gs_tgt[id] : 0);	/* the max */
#endif
		gs_started = gs_started - gs_d;
		GS_REBASE(0);
#if NBULK > 1
		GS_REBASE(1);
#endif
#if NBULK > 2
		GS_REBASE(2);
#endif
		gs_tgt[id] = 0; gs_use[id] = 0; gs_own--;
		printf("P%d  ft_bulk_gate_seq_done: gate_seq_done += %d, started - done = %d\n",
			id, gs_d, gs_started);
		gs_d = 0;
#ifdef P_SEQIDLE
		assert(gs_started >= 0 && gs_started <= gs_own);
#endif
	}
}

/* ft_bulk_gate_gp_pending (5330), under the lock */
#ifdef RED_SEQ_NOWAIT
#define GATE_PENDING	false
#else
#define GATE_PENDING	(gs_started > 0)
#endif
/* the loop condition of the cond wait (5564), negated */
#ifdef RED_SEQ_REREAD
#define GATE_WAIT_OVER(id)	(gs_started <= 0)
#else
#define GATE_WAIT_OVER(id)	(gs_tgt[id] <= 0)
#endif
#else
#define GATE_PENDING		(gate_gp_nr != 0)
#define GATE_WAIT_OVER(id)	(gate_gp_nr == 0)
#endif

active [NBULK] proctype bulk()
{
	byte id, seg, w;
	bool want, laned, owngp, rootheld;

	id = _pid;
again:
	atomic {	/* ft_bulk_gate_enter_gp, the move_gate_lock section */
		gate_nr++;
		if
		:: id == 0 -> binflight = 1
		:: else
		fi;
#ifndef RED_NO_GATE_GP
		if
#ifdef FIX_GATE_SEQ
#ifdef COHERENT1
		:: gate_nr == 1 || id == 1 -> owngp = 1; gate_seq_own(id)
#else
		:: gate_nr == 1 -> owngp = 1; gate_seq_own(id)
#endif
#else
#ifdef COHERENT1
		:: gate_nr == 1 || id == 1 -> owngp = 1; gate_gp_nr++
#else
		:: gate_nr == 1 -> owngp = 1; gate_gp_nr++
#endif
#endif
		:: else
		fi;
#endif
#ifdef FIX_GATE_SEQ
		printf("P%d  ft_bulk_gate_enter_gp: bulk_state=%d own_gp=%d started - done = %d\n",
			id, gate_nr, owngp, gs_started);
#else
		printf("P%d  ft_bulk_gate_enter_gp: bulk_state=%d own_gp=%d gate_gp_nr=%d\n",
			id, gate_nr, owngp, gate_gp_nr);
#endif
		/*
		 * The same section decides the cond wait: with no gate GP
		 * under way the op goes on at once, and never waits later.
		 */
		if
		:: !owngp && !GATE_PENDING -> goto blkq
		:: !owngp && GATE_PENDING ->
#ifdef FIX_GATE_SEQ
			/* snap = ft->gate_seq_started (5554) */
			gs_tgt[id] = gs_started; gs_use[id] = 1;
			printf("P%d  gate cond wait: snap - done = %d\n",
				id, gs_tgt[id]);
#endif
			condw = (id == 0 -> 1 : condw)
		:: else
		fi
	};
	if
	:: atomic { owngp -> gp_start(id) };
#ifdef FIX_GATE_SEQ
		atomic { gpw[id] == 0 ->
			printf("P%d  gate synchronize_rcu returns\n", id) };
		atomic { gate_seq_done_(id); owngp = 0;
			printf("P%d  gate GP over\n", id) }
#else
		atomic { gpw[id] == 0 -> gate_gp_nr--; owngp = 0;
			printf("P%d  gate GP over\n", id) }
#endif
	:: atomic { !owngp && GATE_WAIT_OVER(id) ->	/* pthread_cond_wait loop */
		condw = (id == 0 -> 0 : condw);
#ifdef FIX_GATE_SEQ
		gs_tgt[id] = 0; gs_use[id] = 0;
#endif
		printf("P%d  gate cond wait over\n", id) }
	fi;
blkq:
	atomic {	/* ft_bulk_lock_enter (offline) */
#ifdef P_ORDER
		assert(wholder != id + 1 && !inlane[id] && nown[id] == 0 &&
			rd[id] == 0);
#endif
		blk!id; printf("P%d  bulk_lock: enqueue\n", id)
	};
	atomic { blk?<eval(id)>; printf("P%d  bulk_lock: granted\n", id) };
	atomic {	/* the bulk op's scope: its own gate is raised */
		assert(gate_nr != 0);
		wlk_enqueue(id);
#ifdef ONLINE
		rd_lock(id)		/* ft_writer_lock_take stays online */
#endif
	};
	atomic { wlk?<eval(id)>; wholder = id + 1; bodyof = id + 1;
		printf("P%d  writer_lock: granted, bulk body\n", id) };
	seg = 0;
body:
	if
	:: goto bracket
	:: goto root
	:: goto endseg
	fi;
bracket:
#ifdef RED_GP_IN_LANE
	lane_lock(id);
	atomic { publish(id); inlane[id] = 1;
		printf("P%d  RED: bracket holds a published lane episode\n", id) };
	seam(id);
	atomic { lane_unlock(id) };
	atomic { episode_end(id) };
	goto endseg;
#else
	op_begin(id, btake);
btake:	atomic {
		if
		:: w = 0
#if NW > 1
		:: w = 1
#endif
		fi;
		if
		:: owner[w] == 0 -> take(id, w)
		:: else ->
			refw[id] = w;
			printf("P%d  bulk bracket: word %d REFUSED (held by P%d)\n",
				id, w, owner[w] - 1);
#ifdef P_BULKEXCL
			assert(false);
#endif
			w = 0;
			goto bbail
		fi
	};
	atomic { release(id, w); w = 0;
		printf("P%d  bulk bracket: commit, release\n", id) };
	op_end(id, endseg);
	goto endseg;
bbail:	bail(id);
	goto bracket;
#endif
root:	atomic {	/* ft_root_lock_take: no ft_op_begin, return ignored */
		if
		:: owner[0] == 0 -> take(id, 0); rootheld = 1
		:: else ->
			printf("P%d  ft_root_lock_take: REFUSED (held by P%d): FT ROOT UNHELD, abort()\n",
				id, owner[0] - 1);
#ifdef P_ROOTTAKE
			assert(false);
#endif
			goto endseg
		fi
	};
#ifdef RED_ROOT_ACROSS_SEAM
	if
	:: atomic { seg < NSEAM -> skip }
	:: atomic { seg >= NSEAM -> release(id, 0); rootheld = 0 }
	fi;
#else
	atomic { release(id, 0); rootheld = 0;
		printf("P%d  root commit, release\n", id) };
#endif
endseg:
	if
	:: seg < NSEAM ->
		seam(id);
		atomic {
			if
			:: rootheld -> release(id, 0); rootheld = 0
			:: else
			fi;
			seg++
		};
		goto body
	:: atomic { seg >= NSEAM ->
		wlk_unlock(id); bodyof = 0; seg = 0;
		printf("P%d  bulk scope exit\n", id) }
	fi;
	atomic { blk?eval(id); printf("P%d  ft_bulk_lock_exit\n", id) };
	atomic {	/* ft_bulk_gate_exit, the move_gate_lock section */
		gate_nr--;
#ifdef ONLINE
		rd_unlock(id);
#endif
		if
		:: id == 0 -> binflight = 0
		:: else
		fi;
		printf("P%d  ft_bulk_gate_exit: bulk_state=%d\n", id, gate_nr)
	};
#ifdef BULK_LOOP
	goto again
#endif
#ifdef BULK_LOOP0
	if
	:: id == 0 -> goto again
	:: else
	fi
#endif
}

active [NWR] proctype writer()	/* a FINE point op loop */
{
	byte id, w, pw, pn;
	bool want, laned, rcu;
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
#ifdef ONLINE
	atomic { rd_lock(id) };
#endif
	scope_enter(id, rcu);
attempt:
	op_begin(id, wtake);
wtake:	atomic {	/* descend; ft_dlm_acquire_set -> ft_dlm_lock_now */
		if
		:: w = 0
#if NW > 1
		:: w = 1
#endif
		fi;
#ifdef P_BULKEXCL
		assert(bodyof == 0);
#endif
		if
#ifdef RED_NOCAS
		:: true ->
#else
		:: owner[w] == 0 ->
#endif
			take(id, w)
		:: else ->
			refw[id] = w;
			printf("P%d  ft_dlm_lock_now: word %d REFUSED (held by P%d)\n",
				id, w, owner[w] - 1);
			w = 0;
			goto refused
		fi
	};
#if defined(TWOWORD) && NW > 1
	if
	:: atomic { owner[1 - w] == 0 -> take(id, 1 - w);
		release(id, 1 - w); release(id, w); w = 0;
		printf("P%d  commit, release both words\n", id) };
		goto committed
	:: atomic { owner[1 - w] != 0 ->
		refw[id] = 1 - w; release(id, w);
		printf("P%d  ft_dlm_lock_now: word %d REFUSED, first released\n",
			id, 1 - w);
		w = 0;
		goto refused }
	:: skip
	fi;
#endif
#ifdef RED_ENTER_HOLDING
	lane_lock(id);
	atomic { lane?eval(id); lholder = 0 };
#endif
	atomic {	/* the commit; it releases the word */
		release(id, w);
		printf("P%d  commit, release word %d\n", id, w);
		w = 0
	};
committed:
	op_end(id, wdone);
wdone:
#ifdef W_PROMOTE
	/* ft_rank_scope_follow_on -> ft_rank_promote, one attempt */
	if
	:: atomic { rcu && gate_nr == 0 ->
		if
		:: id == W1 -> wprom = 1
		:: else
		fi;
		printf("P%d  ft_rank_promote: gate clear, go\n", id) };
		rank_episode(id);
		wprom = (id == W1 -> 0 : wprom)
	:: atomic { true ->
		printf("P%d  no promotion (no candidate, gate raised, or no section)\n", id) }
	fi;
#endif
	atomic {
		scope_exit(id, rcu);
#ifdef ONLINE
		rd_unlock(id);
#endif
		printf("P%d  op done\n", id)
	};
	goto newop;
refused:
	bail(id);
	goto attempt;
#if WOPS > 0
stop:	skip
#endif
}

#if NRC > 0
active [NRC] proctype recount()	/* cds_ft_rank_recount_step */
{
	byte id, pw, pn;
	bool rcu;

	id = _pid;
step:
	atomic { rcstep = 1;
#ifdef ONLINE
		rd_lock(id);
#endif
		printf("P%d  cds_ft_rank_recount_step\n", id) };
	scope_enter(id, rcu);
	atomic { rd_lock(id) };		/* flavor->read_lock() */
	rank_episode(id);		/* the lane wait is inside the section */
	atomic {
		rd_unlock(id);
		scope_exit(id, rcu);
#ifdef ONLINE
		rd_unlock(id);
#endif
		rcstep = 0;
		printf("P%d  recount step returns\n", id)
	};
#ifdef RC_LOOP
	goto step
#endif
}
#endif

#if NCO > 0
active [NCO] proctype compact()	/* ft_compact_step, one key */
{
	byte id, w, waits;
	bool want, rcu;

	id = _pid;
step:
	atomic { costep = 1; waits = CWAITS;
#ifdef ONLINE
		rd_lock(id);
#endif
		rd_lock(id);		/* the step's section, BEFORE the scope */
		printf("P%d  ft_compact_step: read_lock, retry=%d published=%d\n",
			id, retry[id], pub[id]) };
	scope_enter(id, rcu);
walk:
	op_begin(id, ctake);
ctake:	atomic {
		if
		:: w = 0
#if NW > 1
		:: w = 1
#endif
		fi;
#ifdef P_BULKEXCL
		assert(bodyof == 0);
#endif
		if
		:: owner[w] == 0 -> take(id, w)
		:: else ->
			refw[id] = w;
			printf("P%d  compaction: word %d REFUSED (held by P%d)\n",
				id, w, owner[w] - 1);
			w = 0;
			goto crefused
		fi
	};
	atomic { release(id, w); w = 0;
		printf("P%d  relocation committed, released\n", id) };
	op_end(id, cend);	/* ft_compact_op_end + ft_op_episode_end */
	goto cend;
crefused:
	if
	:: atomic { waits > 0 ->	/* FT_COMPACT_REPLAN_OR_STOP */
		waits--; age(id);
		attempt_close(id);	/* ft_compact_replan_wait */
		printf("P%d  ft_compact_replan_wait: retry=%d waits left %d\n",
			id, retry[id], waits) };
		atomic { WAIT_OVER(id) -> refw[id] = NONE;
			printf("P%d  ft_lane_refused_wait: over\n", id) };
		goto walk
	:: atomic { waits == 0 ->	/* the step returns BUSY */
		age(id);
		attempt_close(id);
		refw[id] = NONE;
		printf("P%d  step BUSY: retry=%d published=%d\n",
			id, retry[id], pub[id]) }
	fi;
	atomic {
		scope_exit(id, rcu);
		rd_unlock(id);
#ifdef ONLINE
		rd_unlock(id);
#endif
#ifdef CO_KEEP
		costep = 0
#endif
	};
#ifndef CO_KEEP
	atomic {	/* ft_compact_episode_end, after the scope and the section */
		if
		:: pub[id] -> lactive--; pub[id] = 0
		:: else
		fi;
		costep = 0;
		printf("P%d  ft_compact_episode_end: active=%d\n", id, lactive)
	};
#endif
	goto step;		/* the caller steps again, the key resumes */
cend:
	atomic {
		scope_exit(id, rcu);
		rd_unlock(id);
#ifdef ONLINE
		rd_unlock(id);
#endif
		costep = 0;
		printf("P%d  compaction step returns, key done\n", id)
	};
#ifdef CO_LOOP
	goto step
#endif
}
#endif

ltl p_bulk { [] (binflight -> <> !binflight) }
ltl p_bulk_nc { (<> [] condw) || [] (binflight -> <> !binflight) }
#if NWR > 0
ltl p_wlive { [] ((retry[W1] >= LANE_AT) -> <> (retry[W1] < LANE_AT)) }
ltl p_prom { [] (wprom -> <> !wprom) }
#endif
ltl p_step { [] (rcstep -> <> !rcstep) }
ltl p_comp { [] (costep -> <> !costep) }
