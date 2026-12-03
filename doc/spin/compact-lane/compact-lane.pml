/*
 * compact-lane.pml -- the Fractal Trie escalation lane, one compaction
 * call and steady point writers.
 *
 * Models: userspace-rcu, commit 46188dc8 (branch ft/mythos-rev3).  Read
 * with git show; nothing was built or run except spin and gcc on this
 * file.  Without a FIX_* knob, the model is that code, before the lane
 * episode ("head" in batch.sh).  The code now uses FIX_EPISODE (struct
 * ft_lane).  Scripts: run.sh (one configuration), batch.sh (all of
 * them), summary.sh, trail.sh.  Results: RUN-REPORT-2026-12-02.txt.
 *
 * QUESTION.  Does cds_ft_compact() always return beside point writers
 * which never stop?
 *
 * ACTORS.  Process 0 is the compactor (one cds_ft_compact call, one key,
 * NW relocations on its path).  Processes 1..NWR are point writers; each
 * op takes one lock word of that path, commits and releases.
 *
 * ---------------------------------------------------------------------
 * LOCK TABLE (step 1 of the method; decides the steps below)
 *
 *  field              writers serialized by        read without it
 *  -----------------  ---------------------------  ----------------------
 *  lane.lock queue    cds_fair_mutex (MCS, FIFO:   -
 *                     the tail exchange is the
 *                     arrival order; the holder
 *                     hands off)
 *  lane.active        the lane mutex (publish in   ft_op_begin(): one
 *                     ft_op_lane_enter after the   relaxed load, BEFORE
 *                     lock, or in ft_op_begin      the op queues.  This
 *                     when already in the lane;    is the split which
 *                     clear in ft_op_lane_exit     matters.
 *                     before the unlock)
 *  meta->state LOCK   itself: one cmpxchg          ft_lane_refused_wait()
 *  (a node lock       (ft_dlm_lock_now); released  polls it with nothing
 *  word)              by the holder (a record of   held
 *                     its commit, or
 *                     ft_meta_lock_release)
 *  op->retry,         the op's own thread          -
 *  in_lane,
 *  lane_published
 *  ft_acq_refused_    thread-local                 -
 *  word,
 *  ft_acq_contended
 *  st->op_retry       the compaction caller        -
 *
 * STEPS.  Each line is one atomic step of the model.
 *
 *  ft_op_begin         clear the refused word; load lane.active; decide
 *                      to queue (active || earned).  One step: one load.
 *  lane enqueue        cds_fair_mutex_lock: the tail exchange.
 *  lane grant          blocks until the process is the head.
 *  lane enter          publish active=1 if earned; in_lane=1.  Separate
 *                      from the grant: a peer may load active between.
 *  take                ft_dlm_lock_now: load + cmpxchg.  One step: a
 *                      cmpxchg which loses gives the same refusal as a
 *                      load which sees LOCK, with the same stamp.
 *  commit              the commit and the release of the word (the
 *                      release is a record of the commit).
 *  lane exit (clear)   active=0 when this op published it.
 *  lane exit (unlock)  cds_fair_mutex_unlock.  Separate from the clear.
 *  bail                ft_op_conflict: retry++.
 *  refused wait        ft_lane_refused_wait: one step which passes when
 *                      the word is clear, or (unless -DNO_TIMEOUT) at any
 *                      time: the ladder is bounded (~1.3 ms).
 *  door 2              ft_acq_lane_backoff: enqueue, grant, unlock.
 *
 * COMPACTOR (ft-compact.h).  cds_ft_compact_step: op seeded with the
 * carried retry; ft_op_begin; ft_compact_descend; ft_op_end.  The descent
 * walks the words in order and relocates each one not yet relocated (each
 * relocation takes, commits, releases its own word).  A walk only moves
 * down; it starts again at word 0 only after a bail.  On a refused take,
 * FT_COMPACT_REPLAN_OR_STOP ages the op.  While retries are left, it
 * runs ft_compact_replan_wait = ft_op_end;
 * ft_lane_refused_wait; ft_op_begin, then walks again.  With no retry
 * left the step returns BUSY (ft_op_end, no ageing, no wait) and the
 * one-shot loop of cds_ft_compact steps again with no cap.  Relocated
 * nodes stay relocated across walks (recompact_private): reloc[].
 *
 * WRITER (ft-remove.h cds_ft_remove loop, as the pattern).  for (;;) {
 * ft_op_begin; take; commit+release; break } ft_op_end; or refused:
 * ft_txn_attempt_bail = age, ft_op_end, and ft_lane_refused_wait ONLY IF
 * the attempt was laned; retry.
 *
 * ---------------------------------------------------------------------
 * INVARIANTS (one knob each)
 *
 *  -DP_MUTEX        a lock word never has two holders.
 *                   True by construction of the cmpxchg step; the red
 *                   control is -DRED_NOCAS.
 *  -DP_LANE_ATT     the lane mutex is held only between ft_op_begin and
 *                   the end of ft_op_end of the same op.
 *                   -DFIX_WAIT_IN_LANE breaks it on purpose: that fix IS
 *                   holding the lane across the wait between two attempts.
 *  -DP_ACTIVE       active != 0 only while the lane is held by the op
 *                   which published it (ft_op_lane_enter and
 *                   ft_op_lane_exit).  Not checked under -DFIX_EPISODE,
 *                   which makes active a count that outlives the turn.
 *  -DP_NOHOLDWAIT   no op queues on the lane while it holds a lock word.
 *                   The code asserts it too (urcu_assert_debug in
 *                   ft_op_lane_enter and ft_lock_ctx_holds_nothing).
 *                   Red control: -DRED_ENTER_HOLDING.
 *  invalid end      no deadlock (pan without -E).
 *
 *  ltl p_live       <> comp_done: the compaction call returns.
 *                   Claim 1 of the run report.  Run with weak fairness
 *                   (pan -f).
 *  ltl p_live_nw    the same, except for the runs where the compactor
 *                   stays in ft_lane_refused_wait for ever.  For
 *                   -DNO_TIMEOUT: the wait is then a blocking guard, and
 *                   a word which is taken again and again leaves it
 *                   enabled only from time to time, which weak fairness
 *                   does not serve.  The real wait polls and is bounded,
 *                   so such a run is a product of the model.  p_live
 *                   under NO_TIMEOUT fails by that run alone, with or
 *                   without a fix: use p_live_nw there.
 *  ltl p_wlive      [] (writer 1 earned the lane -> <> its op commits).
 *                   Claim 2 of the run report.  Use with -DCOMP_LOOP so
 *                   that the compactor is there for ever.
 *
 * KNOBS
 *  sizes     NWR (writers, 0..3), NW (words on the path, 1..2),
 *            LANE_AT (lost attempts which earn the lane; real 64..4096),
 *            DRETRIES (FT_COMPACT_DESCEND_RETRIES; real 8),
 *            ACQ_AGE (FT_ACQ_LANE_AGE; real 4).
 *  env       WOPS=n      each writer stops after n ops (0: never stops).
 *            COMP_LOOP   the compactor starts a new key for ever.
 *            NO_COMP     no compactor (writers against writers; p_wlive
 *                        only).
 *            STALE       a writer's commit makes the compactor's plan of
 *                        that word stale: its acquire then fails with no
 *                        refused word (read-set check), so no wait.
 *            W_UNDO      a writer's commit on word w replaces that node by
 *                        one which is not relocated (reloc[w] = 0); the
 *                        next walk relocates it again.  [guess: not
 *                        established in the code; a pessimistic knob]
 *            DOOR2       ft_acq_lane_backoff for the compactor.  The
 *                        compactor never drains ft_acq_contended (only
 *                        ft_txn_attempt_bail does, and ft-compact.h does
 *                        not call it), so after ACQ_AGE refusals every
 *                        refused acquire made outside the lane passes
 *                        through the lane once.
 *            NO_TIMEOUT  the refused wait never gives up.
 *  bugs      NO_ACTIVE_CHECK  writers ignore lane.active in ft_op_begin.
 *            NO_CARRY    each step starts at retry 0 (the code before
 *                        47e332b2).
 *            RED_NOCAS   a writer's take ignores the holder.
 *            RED_ENTER_HOLDING  a writer passes through the lane between
 *                        its take and its commit.
 *  fixes     FIX_EPISODE      active is a count.  An op which earned the
 *                        lane raises it once and lowers it when the op
 *                        (the compactor: the key) commits, not at each
 *                        ft_op_lane_exit.
 *            FIX_WAIT_IN_LANE an op which published does not leave the
 *                        lane on a refusal: it keeps the mutex and the
 *                        flag across ft_lane_refused_wait and retries.
 *            FIX_STEP_KEEP    with FIX_WAIT_IN_LANE: a published
 *                        compaction step does not stop at
 *                        FT_COMPACT_DESCEND_RETRIES (it would leave the
 *                        lane at the BUSY return).
 */

#ifndef NWR
#define NWR 1
#endif
#ifndef NW
#define NW 1
#endif
#ifndef LANE_AT
#define LANE_AT 2
#endif
#ifndef DRETRIES
#define DRETRIES 1
#endif
#ifndef ACQ_AGE
#define ACQ_AGE 1
#endif
#ifndef WOPS
#define WOPS 0
#endif

#define NP	(NWR + 1)
#define NONE	255

chan lane = [NP] of { byte };	/* the fair mutex: FIFO, the head holds */
byte holder;			/* ghost: id + 1 of the lane holder */
byte lactive;			/* lane->active (a count under FIX_EPISODE) */
byte owner[NW];			/* lock word: 0 free, else id + 1 */
byte nheld[NW];			/* ghost: holders of the word */
#ifdef STALE
bit stale[NW];			/* a writer committed since the plan read */
#endif
bit reloc[NW];			/* the node of this word is relocated */
bool comp_done;

byte retry[NP];			/* op->retry, saturating at LANE_AT */
bit inlane[NP];			/* op->in_lane */
bit pub[NP];			/* op->lane_published */
byte refw[NP] = NONE;		/* ft_acq_refused_word */
bit inatt[NP];			/* ghost: between ft_op_begin and ft_op_end */
byte nown[NP];			/* ghost: lock words held */
byte cont0;			/* compactor's ft_acq_contended, saturating */

#define EARNED(id)	(retry[id] >= LANE_AT)

#ifdef NO_ACTIVE_CHECK
#define SEES_ACTIVE(id)	((id) == 0 && lactive != 0)
#else
#define SEES_ACTIVE(id)	(lactive != 0)
#endif

#ifdef NO_TIMEOUT
#define WAIT_OVER(id)	(refw[id] == NONE || owner[refw[id]] == 0)
#else
#define WAIT_OVER(id)	true
#endif

inline age(id)			/* ft_op_conflict */
{
	if
	:: retry[id] < LANE_AT -> retry[id]++
	:: else
	fi
}

inline publish(id)		/* ft_op_lane_publish */
{
#ifdef FIX_EPISODE
	if
	:: !pub[id] -> lactive++; pub[id] = 1
	:: else
	fi
#else
	lactive = 1; pub[id] = 1
#endif
}

inline lane_lock(id)		/* cds_fair_mutex_lock */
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
		holder = id + 1;
		printf("P%d  lane: granted\n", id)
	}
}

inline lane_unlock(id)		/* cds_fair_mutex_unlock; inside an atomic */
{
	lane?eval(id);
	holder = 0
}

inline op_begin(id)		/* ft_op_begin */
{
	atomic {
		inatt[id] = 1;
		refw[id] = NONE;
		if
		:: !inlane[id] ->
			want = (SEES_ACTIVE(id) || EARNED(id))
		:: else ->
			want = 0;
			if
			:: !pub[id] && EARNED(id) -> publish(id)
			:: else
			fi
		fi;
		printf("P%d  ft_op_begin: active=%d retry=%d in_lane=%d -> %d\n",
			id, lactive, retry[id], inlane[id], want)
	};
	if
	:: atomic { want -> want = 0 };
		lane_lock(id);
		atomic {	/* ft_op_lane_enter, after the lock */
			if
			:: EARNED(id) -> publish(id)
			:: else
			fi;
			inlane[id] = 1;
			printf("P%d  ft_op_lane_enter: in lane, active=%d published=%d\n",
				id, lactive, pub[id])
		}
	:: atomic { !want -> skip }
	fi
}

/* ft_op_end.  @keep: FIX_WAIT_IN_LANE applies to this call. */
inline op_end(id, keep)
{
	if
#ifdef FIX_WAIT_IN_LANE
	:: atomic { keep && inlane[id] && pub[id] ->
		inatt[id] = 0;
		printf("P%d  ft_op_end: FIX keeps the lane and active\n", id) }
	:: atomic { inlane[id] && !(keep && pub[id]) && pub[id] ->
		lactive = 0; pub[id] = 0;
		printf("P%d  ft_op_lane_exit: active=0\n", id) };
		atomic { lane_unlock(id); inlane[id] = 0; inatt[id] = 0;
			printf("P%d  ft_op_lane_exit: unlock\n", id) }
#else
#ifndef FIX_EPISODE
	:: atomic { inlane[id] && pub[id] ->
		lactive = 0; pub[id] = 0;
		printf("P%d  ft_op_lane_exit: active=0\n", id) };
		atomic { lane_unlock(id); inlane[id] = 0; inatt[id] = 0;
			printf("P%d  ft_op_lane_exit: unlock\n", id) }
#endif
#endif
#ifdef FIX_EPISODE
	:: atomic { inlane[id] ->
#else
	:: atomic { inlane[id] && !pub[id] ->
#endif
		lane_unlock(id); inlane[id] = 0; inatt[id] = 0;
		printf("P%d  ft_op_lane_exit: unlock\n", id) }
	:: atomic { !inlane[id] -> inatt[id] = 0 }
	fi
}

/* The op (the compactor: the key) is over: FIX_EPISODE lowers the count. */
inline episode_end(id)
{
#ifdef FIX_EPISODE
	if
	:: pub[id] -> lactive--; pub[id] = 0
	:: else
	fi;
#endif
	retry[id] = 0
}

active proctype compactor()	/* id 0: cds_ft_compact */
{
	byte r, pos;
	bool want;

#ifdef NO_COMP
	goto out;
#endif
step:	/* cds_ft_compact_step: ft_txn_op_init, optxn.retry = st->op_retry */
	atomic {
		r = DRETRIES;
#ifdef NO_CARRY
		retry[0] = 0;
#endif
		printf("P0  cds_ft_compact_step: retry=%d\n", retry[0])
	};
	op_begin(0);
descend:	/* restart: the walk starts again at the root */
	atomic {
		pos = 0;
walk:		/* skip the nodes already relocated (recompact_private) */
		do
		:: pos < NW && reloc[pos] -> pos++
		:: else -> break
		od;
		if
		:: pos == NW -> goto keydone
		:: else
		fi;
#ifdef STALE
		stale[pos] = 0;
#endif
		printf("P0  ft_compact_descend: plan word %d\n", pos)
	};
	atomic {	/* ft_dlm_acquire_set -> ft_dlm_lock_now */
		if
		:: owner[pos] == 0 ->
			owner[pos] = 1; nheld[pos]++; nown[0]++;
			printf("P0  ft_dlm_lock_now: take word %d\n", pos);
			goto commit
		:: else ->
			refw[0] = pos;
			printf("P0  ft_dlm_lock_now: word %d REFUSED (held by P%d)\n",
				pos, owner[pos] - 1);
			goto refused
		fi
	};
commit:
	atomic {
		owner[pos] = 0; nheld[pos]--; nown[0]--;
#ifdef STALE
		if
		:: stale[pos] ->
			printf("P0  acquire: plan of word %d stale, released\n", pos);
			goto refused
		:: else
		fi;
#endif
		printf("P0  relocation of word %d committed, released\n", pos);
		reloc[pos] = 1;
		pos++;
		goto walk
	};
refused:
#ifdef DOOR2
	if
	:: atomic { cont0 < ACQ_AGE -> cont0++ }
	:: atomic { cont0 >= ACQ_AGE && inlane[0] -> skip }
	:: atomic { cont0 >= ACQ_AGE && !inlane[0] ->
			printf("P0  ft_acq_lane_backoff\n") };
		lane_lock(0);
		atomic { lane_unlock(0);
			printf("P0  ft_acq_lane_backoff: unlock\n") }
	fi;
#endif
	if
#ifdef FIX_STEP_KEEP
	:: atomic { r > 0 || pub[0] ->
		if
		:: r > 0 -> r--
		:: else
		fi;
#else
	:: atomic { r > 0 -> r--;
#endif
		age(0);		/* FT_COMPACT_REPLAN_OR_STOP */
		printf("P0  FT_COMPACT_REPLAN_OR_STOP: retry=%d, walks left %d\n",
			retry[0], r) };
		/* ft_compact_replan_wait */
		op_end(0, 1);
cwaitl:		atomic { WAIT_OVER(0) ->
			printf("P0  ft_lane_refused_wait: over (word %d, holder %d)\n",
				refw[0], holder);
			refw[0] = NONE };
		op_begin(0);
		goto descend
#ifdef FIX_STEP_KEEP
	:: atomic { r == 0 && !pub[0] ->
#else
	:: atomic { r == 0 ->
#endif
		printf("P0  step returns BUSY\n") };
		op_end(0, 0);
		goto step
	fi;
keydone:
	op_end(0, 0);
	atomic {
		episode_end(0);
		pos = 0;
#ifdef COMP_LOOP
		reloc[0] = 0;
#if NW > 1
		reloc[1] = 0;
#endif
		printf("P0  key committed; next key\n");
		goto step
#else
		comp_done = true;
		printf("P0  key committed: cds_ft_compact returns\n")
#endif
	};
out:	skip
}

active [NWR] proctype writer()	/* ids 1..NWR: a point op loop */
{
	byte id, w;
	bool want, laned;
#if WOPS > 0
	byte ops;
#endif

	id = _pid;
newop:	/* ft_txn_op_init */
#if WOPS > 0
	if
	:: atomic { ops < WOPS -> ops++ }
	:: atomic { ops >= WOPS -> goto stop }
	fi;
#endif
attempt:
	op_begin(id);
	atomic {	/* descend; ft_dlm_acquire_set -> ft_dlm_lock_now */
		if
		:: w = 0
#if NW > 1
		:: w = 1
#endif
		fi;
		if
#ifdef RED_NOCAS
		:: true ->
#else
		:: owner[w] == 0 ->
#endif
			owner[w] = id + 1; nheld[w]++; nown[id]++;
			printf("P%d  ft_dlm_lock_now: take word %d\n", id, w);
			goto held
		:: else ->
			refw[id] = w;
			printf("P%d  ft_dlm_lock_now: word %d REFUSED (held by P%d)\n",
				id, w, owner[w] - 1);
			goto refused
		fi
	};
held:
#ifdef RED_ENTER_HOLDING
	lane_lock(id);
	atomic { lane_unlock(id) };
#endif
	atomic {	/* the commit; it releases the word */
		owner[w] = 0; nheld[w]--; nown[id]--;
#ifdef STALE
		stale[w] = 1;
#endif
#ifdef W_UNDO
		reloc[w] = 0;
#endif
		printf("P%d  commit, release word %d\n", id, w);
		w = 0
	};
	op_end(id, 0);
	atomic { episode_end(id); printf("P%d  op done\n", id) };
	goto newop;
refused:
	atomic {	/* ft_txn_attempt_bail: ft_op_conflict */
		laned = inlane[id];
		age(id);
		w = 0;
		printf("P%d  ft_txn_attempt_bail: retry=%d laned=%d\n",
			id, retry[id], laned)
	};
	op_end(id, 1);
	if
	:: atomic { laned && WAIT_OVER(id) -> laned = 0;
		printf("P%d  ft_lane_refused_wait: over\n", id);
		refw[id] = NONE }
	:: atomic { !laned -> refw[id] = NONE }
	fi;
	goto attempt;
#if WOPS > 0
stop:	skip
#endif
}

#if defined(P_MUTEX) || defined(P_LANE_ATT) || defined(P_ACTIVE)
active proctype monitor()
{
end:	if
#ifdef P_MUTEX
	:: atomic { nheld[0] > 1 -> printf("P_MUTEX\n"); assert(false) }
#if NW > 1
	:: atomic { nheld[1] > 1 -> printf("P_MUTEX\n"); assert(false) }
#endif
#endif
#ifdef P_LANE_ATT
	:: atomic { holder != 0 && !inatt[holder - 1] ->
		printf("P_LANE_ATT\n"); assert(false) }
#endif
#ifdef P_ACTIVE
	:: atomic { lactive != 0 && (holder == 0 || !pub[holder - 1]) ->
		printf("P_ACTIVE\n"); assert(false) }
#endif
	fi
}
#endif

ltl p_live { <> comp_done }
ltl p_live_nw { (<> [] compactor@cwaitl) || (<> comp_done) }
#if NWR > 0
ltl p_wlive { [] ((retry[1] >= LANE_AT) -> <> (retry[1] < LANE_AT)) }
#endif
