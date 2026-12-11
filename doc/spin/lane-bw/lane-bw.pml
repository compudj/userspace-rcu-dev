/*
 * lane-bw.pml -- the Fractal Trie escalation lane on a bounded-wait
 * mutex: one compaction call and steady point writers.
 *
 * Models: userspace-rcu at the commit which creates the lane mutex with
 * CDS_FAIR_MUTEX_BOUNDED_WAIT (ft-lifecycle.h, cds_ft_create); its parent
 * is 297de599.  Read in the tree; nothing was built or run except spin
 * and gcc on this file.  It extends and replaces
 * doc/spin/compact-lane/compact-lane.pml (46188dc8; in git at 297de599).
 *  - "-DFIX_EPISODE -DWANT" is the current code (C in batch.sh).
 *  - With -DLANE_FIFO and without -DWANT the model is compact-lane.pml,
 *    state for state (checked by regress.sh).
 * Scripts: run.sh, batch.sh, summary.sh, trail.sh.
 *
 * QUESTION.  The maintainer's goal for the lane: no updater starves,
 * and throughput is preferred to arrival order.  So the claims are per
 * OP: an op which earned the lane commits (p_wlive), and the compaction
 * call returns (p_live).  No property here is about the order of the
 * grants: barging is intended.  Do the two claims hold when each lock()
 * call of an op arrives as the youngest waiter, and only the oldest
 * waiter is protected, by a bound B?
 *
 * ACTORS.  Process 0 is the compactor (one cds_ft_compact call, one key,
 * NW relocations on its path).  Processes 1..NWR are point writers; each
 * op takes one lock word of that path, commits and releases.
 *
 * ---------------------------------------------------------------------
 * LOCK TABLE
 *
 *  field              writers serialized by        read without it
 *  -----------------  ---------------------------  ----------------------
 *  lane.lock          cds_fair_mutex, bounded      -
 *                     wait: its queues are under
 *                     its own QLOCK.  Abstracted
 *                     (THE LANE MUTEX below).
 *  lane.active,       nothing: atomic counts.      ft_op_begin (global),
 *  lane.global        Raised by the op inside the  ft_want_refuses
 *                     lane (ft_op_lane_publish,    (active): relaxed
 *                     ft_op_lane_turn_global);     loads, outside the
 *                     lowered by ft_op_episode_    lane.
 *                     end, outside the lane.
 *  lane.want_node[],  nothing: a cmpxchg claims    ft_want_refuses, at
 *  want_ep[]          an entry (ft_want_add); the  every take outside
 *                     owner episode clears it.     the lane.
 *  meta->state LOCK   itself: one cmpxchg          ft_lane_refused_wait
 *  (a node lock       (ft_dlm_lock_now); released  polls it with nothing
 *  word)              by the holder.               held.
 *  op->retry,         the op's own thread          -
 *  in_lane,
 *  lane_published,
 *  ep_global, ep_lost
 *  ft_acq_refused_    thread-local                 -
 *  word, ft_acq_
 *  contended, ft_acq_
 *  want_refused
 *
 * STEPS.  Each line is one atomic step of the model.
 *
 *  ft_op_begin         clear the stamps; decide to queue: the op holds
 *                      an episode, or earned one, or the want set
 *                      refused its last attempt, or lane.global != 0.
 *                      One step: one load of a shared word.
 *  lane enqueue        cds_fair_mutex_lock: the call begins.
 *  lane grant          the caller takes the lock (see below).
 *  lane enter          publish (active++) if earned; in_lane = 1.
 *  take                ft_dlm_lock_now.  The earner adds the word to the
 *                      want set, then load + cmpxchg.  A thread outside
 *                      the lane refuses itself when active != 0 and the
 *                      word is in the set.  One step: the loads of
 *                      active and of the set are separate loads in the
 *                      code, but Spin is sequentially consistent and the
 *                      only use of their result is this one decision; a
 *                      stale read is the interleaving "take before the
 *                      add".  (The relaxed publish is a herd7 question:
 *                      doc/litmus/FT-lane-active*.  Not rerun here.)
 *  commit              the commit and the release of the word.
 *  lane exit           cds_fair_mutex_unlock (ft_op_lane_exit).
 *  episode end         ft_op_episode_end: drop the want entries, lower
 *                      global and active.  After the unlock, a separate
 *                      step.
 *  bail                ft_txn_attempt_bail: age (unless a want refusal),
 *                      ft_op_episode_lost (add the refused word; global
 *                      after WANT_M losses).
 *  refused wait        ft_lane_refused_wait: passes when the word is
 *                      clear, or (unless -DNO_TIMEOUT) at any time.
 *  door 2              ft_acq_lane_backoff: enqueue, grant, unlock.
 *
 * THE LANE MUTEX (include/urcu/fair-mutex.h, bounded-wait mode).
 * Abstraction: a set of waiters ordered by the time of their lock()
 * call.  A new call is the youngest: an op's next attempt re-arrives at
 * the tail, its age is not carried.
 *  - Grant: when the lock is free, ANY waiter which runs may take it,
 *    whatever its age.  This covers the offer to the RUN head, the free
 *    lock taken by a spinner, a promoted sleeper or a new arrival
 *    (barging: an arrival is a waiter for one step).
 *  - Bound: @bypass counts the grants made to others since the current
 *    oldest waiter became the oldest.  At BW_B the lock is reserved:
 *    only the oldest waiter may take it, also if it is off its CPU for
 *    now (the reservation of the code).  BW_B stands for the code's
 *    time bound: starved after max(STARVE_MIN_NS, STARVE_C x Q x P),
 *    then served at the first release at which it runs, or reserved
 *    after STARVED_SPIN_NS / RESERVE_NS; plus the finite takes past a
 *    starved waiter whose park request is still queued.  The code's
 *    bound counts from the waiter's arrival; the model's from the time
 *    it became the oldest.  The model's is weaker, so a claim which
 *    holds here holds under the code's rule.
 *    BW_B=0 is FIFO.  -DBW_NOBOUND removes the bound (red control).
 *  - Preemption (-DPREEMPT=n): a waiter may leave its CPU at most n
 *    times per lock() call.  While off, it cannot take the lock; if the
 *    lock is reserved for it, the lock stays idle.  It runs again by a
 *    step of its own.  Under pan -f (weak fairness, per process) this
 *    assumes: a waiter which is off its CPU gets one again, and it is
 *    not preempted for ever at the moment it could take the lock.
 *    -DPREEMPT_INF removes the limit (red control of that assumption).
 *    Every other thread can stall at any step by plain interleaving;
 *    weak fairness assumes that each of them eventually runs.  That
 *    stands for the list of fair-mutex.h ("The bound holds for a waiter
 *    which gets a CPU, and only while these threads get one too").
 *
 * COMPACTOR and WRITER: as compact-lane.pml, plus under -DWANT the want
 * set, the global turn, no ageing on a want refusal, the ageing and the
 * episode loss at the BUSY return, and ft_acq_contended drained at each
 * walk (ft_compact_replan_wait, ft_compact_op_end).
 *
 * ---------------------------------------------------------------------
 * INVARIANTS (one knob each)
 *
 *  -DP_MUTEX        a lock word never has two holders.  Red: RED_NOCAS.
 *  -DP_LANE_ATT     the lane mutex is held only between ft_op_begin and
 *                   the end of the attempt of the same op.
 *  -DP_ACTIVE       legacy; no meaning under FIX_EPISODE.
 *  -DP_NOHOLDWAIT   no op queues on the lane while it holds a lock word.
 *                   Red: RED_ENTER_HOLDING.
 *  -DP_WANT_SELF    [proposed here] a writer never refuses itself on an
 *                   entry of its own episode (the FT_LD_WANT_SELF
 *                   witness of the code, "must stay 0").  No red
 *                   control: the model's EARNED never turns false.
 *  invalid end      no deadlock (pan without -E).
 *
 *  ltl p_live       <> comp_done: the compaction call returns.
 *  ltl p_live_nw    the same, except for the runs where the compactor
 *                   stays in ft_lane_refused_wait for ever (NO_TIMEOUT).
 *  ltl p_wlive      [] (writer 1 earned the lane -> <> its op commits).
 *                   Over the op's whole run of attempts and lane entries.
 *  ltl p_lgrant     [] (writer 1 inside lock() -> <> granted).  Diagnosis
 *                   only: it separates "one entry starves" from "the op
 *                   needs entries without end".
 *
 * KNOBS
 *  lane      LANE_FIFO, BW_B=n (default 1), BW_NOBOUND, PREEMPT=n,
 *            PREEMPT_INF.
 *  code      FIX_EPISODE + WANT: the current code.  WANT_M (losses
 *            before the episode turns global; real 16, default 2).
 *            WANT_K0: the want set is always full, so every add turns
 *            the episode global at once (real: 16 entries).
 *  sizes     NWR (writers, 0..3), NW (words, 1..2), LANE_AT, DRETRIES,
 *            ACQ_AGE: as compact-lane.pml.
 *  env       WOPS=n, COMP_LOOP, NO_COMP, STALE, W_UNDO, DOOR2,
 *            NO_TIMEOUT: as compact-lane.pml.
 *  bugs      NO_ACTIVE_CHECK  writers ignore lane.active and lane.global
 *                        (they are never steered and never join).
 *            NO_CARRY, RED_NOCAS, RED_ENTER_HOLDING: as compact-lane.pml.
 *  legacy    without WANT: FIX_EPISODE alone is the scheme of
 *            compact-lane.pml (every op queues while active != 0);
 *            FIX_WAIT_IN_LANE, FIX_STEP_KEEP.  Kept for the regression.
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

#ifndef WANT_M
#define WANT_M 2
#endif
#ifndef BW_B
#define BW_B 1
#endif
#ifndef PREEMPT
#define PREEMPT 0
#endif
#if defined(WANT) && !defined(FIX_EPISODE)
#error "WANT needs FIX_EPISODE: the want set belongs to an episode"
#endif
#if defined(WANT) && defined(FIX_WAIT_IN_LANE)
#error "WANT is the current code: no attempt keeps the lane"
#endif

#define NP	(NWR + 1)
#define NONE	255

/*
 * The lane mutex.
 *  LANE_FIFO: the queue holds the holder (its head) and the waiters, in
 *	arrival order.  Only the head is granted.
 *  default (bounded wait): the queue holds the waiters only, in the
 *	order of their lock() calls: the head is the oldest waiter.
 *	@bypass counts the grants made to another waiter since the head
 *	became the oldest.
 */
chan lane = [NP] of { byte };
byte holder;			/* ghost: id + 1 of the lane holder */
bit lq[NP];			/* ghost: inside lock(), not granted yet */
#ifndef LANE_FIFO
byte bypass;
#if PREEMPT > 0 || defined(PREEMPT_INF)
#define HAVE_PREEMPT
bit off[NP];			/* the waiter is off its CPU */
#ifndef PREEMPT_INF
byte npre[NP];			/* times off its CPU in this lock() call */
#endif
#endif
#endif
#ifdef HAVE_PREEMPT
#define ONCPU(id)	(!off[id])
#else
#define ONCPU(id)	true
#endif
#ifdef BW_NOBOUND
#define MAY_BYPASS	true
#else
#define MAY_BYPASS	(bypass < BW_B)
#endif
byte lglobal;			/* lane->global */
byte wantc[NW];			/* want set: episodes which want the word */
byte wantm[NP];			/* want set: the words of this op's episode */
bit epg[NP];			/* op->ep_global */
byte eplost[NP];		/* op->ep_lost, saturating at WANT_M */
bit wref[NP];			/* ft_acq_want_refused */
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
#define SEES_GLOBAL(id)	((id) == 0 && lglobal != 0)
#else
#define SEES_ACTIVE(id)	(lactive != 0)
#define SEES_GLOBAL(id)	(lglobal != 0)
#endif

/* ft_op_begin: does the op queue on the lane? */
#ifdef WANT
#define QUEUES(id)	(pub[id] || wref[id] || SEES_GLOBAL(id) || EARNED(id))
#else
#define QUEUES(id)	(SEES_ACTIVE(id) || EARNED(id))
#endif
/* ft_want_earner: set by ft_op_begin, cleared by ft_op_lane_turn_global */
#define EARNER(id)	(inlane[id] && pub[id] && !epg[id])
/* ft_want_refuses */
#define STEERS(id, w)	(!inlane[id] && SEES_ACTIVE(id) && wantc[w] != 0)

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
		turn_global(id)	/* the set is full */
#else
		wantm[id] = wantm[id] | (1 << w); wantc[w]++;
		printf("P%d  ft_want_add: word %d\n", id, w)
#endif
	:: else
	fi
}

inline episode_lost(id, w)	/* ft_op_episode_lost; only under WANT */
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
		lq[id] = 1;
		printf("P%d  lane: enqueue\n", id)
	};
#ifdef LANE_FIFO
	atomic {
		lane?<eval(id)>;
		holder = id + 1; lq[id] = 0;
		printf("P%d  lane: granted\n", id)
	}
#else
	do
	:: atomic { holder == 0 && ONCPU(id) && lane?[eval(id)] ->
		lane?eval(id);
		holder = id + 1; lq[id] = 0; bypass = 0;
#if defined(HAVE_PREEMPT) && !defined(PREEMPT_INF)
		npre[id] = 0;
#endif
		printf("P%d  lane: granted (the oldest waiter)\n", id);
		break }
	:: atomic { holder == 0 && ONCPU(id) && !lane?[eval(id)] &&
			MAY_BYPASS ->
		lane??eval(id);
		holder = id + 1; lq[id] = 0;
#ifndef BW_NOBOUND
		bypass++;
#endif
#if defined(HAVE_PREEMPT) && !defined(PREEMPT_INF)
		npre[id] = 0;
#endif
		printf("P%d  lane: granted PAST the oldest waiter (bypass=%d)\n",
			id, bypass);
		break }
#ifdef HAVE_PREEMPT
#ifdef PREEMPT_INF
	:: atomic { !off[id] -> off[id] = 1;
#else
	:: atomic { !off[id] && npre[id] < PREEMPT -> off[id] = 1; npre[id]++;
#endif
		printf("P%d  lane: the waiter is off its CPU\n", id) }
	:: atomic { off[id] -> off[id] = 0;
		printf("P%d  lane: the waiter runs again\n", id) }
#endif
	od
#endif
}

inline lane_unlock(id)		/* cds_fair_mutex_unlock; inside an atomic */
{
#ifdef LANE_FIFO
	lane?eval(id);
#endif
	holder = 0
}

inline op_begin(id)		/* ft_op_begin */
{
	atomic {
		inatt[id] = 1;
		refw[id] = NONE;
		if
		:: !inlane[id] ->
			want = QUEUES(id)
		:: else ->
			want = 0;
			if
			:: !pub[id] && EARNED(id) -> publish(id)
			:: else
			fi
		fi;
		printf("P%d  ft_op_begin: active=%d global=%d retry=%d want_refused=%d -> queue=%d\n",
			id, lactive, lglobal, retry[id], wref[id], want)
#ifdef WANT
		; wref[id] = 0
#endif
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
#if defined(FIX_EPISODE) && !defined(WANT)
	if
	:: pub[id] -> lactive--; pub[id] = 0
	:: else
	fi;
#endif
#ifdef WANT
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
#ifdef WANT
		if
		:: EARNER(0) -> want_add(0, pos)
		:: !EARNER(0) && STEERS(0, pos) ->
			wref[0] = 1;
			printf("P0  ft_dlm_lock_now: word %d in the want set, refuses itself\n", pos);
			goto refused
		:: else
		fi;
#endif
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
#ifdef WANT
	/*
	 * ft_dlm_acquire_set, eagain: a want refusal is not counted.  Else
	 * ft_acq_contended++, then ft_acq_lane_backoff.  The count is
	 * drained at the end of each walk (below).
	 */
	if
	:: atomic { wref[0] -> skip }
	:: atomic { !wref[0] && (inlane[0] || cont0 + 1 < ACQ_AGE) ->
		if
		:: cont0 < ACQ_AGE -> cont0++
		:: else
		fi }
	:: atomic { !wref[0] && !inlane[0] && cont0 + 1 >= ACQ_AGE ->
			cont0 = ACQ_AGE;
			printf("P0  ft_acq_lane_backoff\n") };
		lane_lock(0);
		atomic { lane_unlock(0);
			printf("P0  ft_acq_lane_backoff: unlock\n") }
	fi;
#else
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
#ifdef WANT
		if		/* FT_COMPACT_REPLAN_OR_STOP */
		:: !wref[0] -> age(0)
		:: else		/* a want refusal does not age */
		fi;
		cont0 = 0;
		episode_lost(0, refw[0]);
#else
		age(0);		/* FT_COMPACT_REPLAN_OR_STOP */
#endif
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
#ifdef WANT
		/* cds_ft_compact_step: the last walk lost */
		if
		:: !wref[0] -> age(0)
		:: else
		fi;
		cont0 = 0;
		episode_lost(0, refw[0]);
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
#ifdef WANT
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
#endif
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
#ifdef WANT
		if
		:: !wref[id] -> age(id)
		:: else		/* a want refusal does not age */
		fi;
		episode_lost(id, refw[id]);
#else
		age(id);
#endif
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
/* Diagnosis only, not a claim of the lane: one lock() call returns. */
ltl p_lgrant { [] (lq[1] -> <> !lq[1]) }
#endif
