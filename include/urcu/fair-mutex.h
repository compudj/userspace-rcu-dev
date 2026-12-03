// SPDX-FileCopyrightText: 2026 Mathieu Desnoyers <mathieu.desnoyers@efficios.com>
//
// SPDX-License-Identifier: LGPL-2.1-or-later

#ifndef _URCU_FAIR_MUTEX_H
#define _URCU_FAIR_MUTEX_H

/*
 * Fair (FIFO) mutex: an MCS-style queue lock built on wfcqueue.
 *
 * cds_fair_mutex_lock() takes the lock in arrival order, and
 * cds_fair_mutex_unlock() hands it to the next waiter.
 * cds_fair_mutex_trylock() takes it only when its queue is empty.  The
 * caller supplies a struct cds_fair_mutex_node, usually on its stack.
 * The node is the thread's place in the queue.  It must stay valid from
 * the lock, or a successful try, until the unlock returns.  The holder
 * is the first node of the queue.  Only the holder dequeues, so no
 * internal lock is needed.
 *
 * Positions.  Each node carries a sequence number, one more than the one
 * of the node before it.  @served is the number of the holder.  So a
 * waiter knows its position: its number minus @served, where 1 is next.
 * A node may also have no number for a while: see "Missing numbers".
 *
 * Spin or sleep.  A waiter within the window (position <= @window)
 * spins.  It polls its own node and @served, for a budget which grows
 * with its position.  Past the budget, or beyond the window, it sleeps
 * on its node's futex word.
 *
 * Early wake.  A wake-up takes microseconds, often longer than a hold.  If
 * a sleeping waiter were woken only by its grant, each hand-off would pay
 * a whole wake-up, and the lock would convoy.  So at each hand-off, the
 * releaser also wakes the sleeping waiters which enter the window, at
 * most CDS_FAIR_MUTEX_MAX_PINS of them.  They spin again.  The releaser
 * wakes them after the grant, so that the next holder does not wait for
 * the wake-up system call.
 *
 * The releaser touches these nodes after the grant.  So it pins them
 * before the grant: it sets KICKED on each of them.  The thread of a
 * node does not return from its unlock while KICKED is set.  So the node
 * cannot be reused while the releaser still touches it.
 *
 * Window size.  The window starts at CDS_FAIR_MUTEX_WINDOW_INIT.  It grows
 * by one each time a waiter slept and found its grant on waking (a late
 * grant).  It shrinks by one after CDS_FAIR_MUTEX_DECAY acquisitions in a
 * row which were not late.  It stays between 1 and the cap of the holder:
 * min(CDS_FAIR_MUTEX_WINDOW_MAX, half the CPUs which the holder may run
 * on).  A waiter also limits the window to its own cap.  So a waiter
 * which may run on few CPUs spins only near the head of the queue.
 *
 * The walk.  Each release walks the queue from the window edge to the
 * end of the window.  It pins the sleepers which it passes.  The edge is
 * the last node which a walk reached.  The next release starts after it.
 * The walk follows the window of the lock, not the cap of each waiter.
 * So the edge may pass a waiter whose cap is smaller.  That waiter may
 * then sleep until its grant.
 *
 * The edge only moves forward.  So two cases would leave sleepers in the
 * window which no release wakes:
 *   - the window shrinks: the edge may then be past waiters which now
 *     sleep beyond the window.  The holder then clears the edge.  So its
 *     release walks again from its successor.
 *   - a release has no pin left for a sleeper: its walk stops before
 *     that sleeper.  So the next release pins it.
 *
 * Missing numbers.  A locker reads the number of the node before it,
 * and stores its own number before its link.  The thread of the node
 * before it may be preempted before it stores its number.  Then the
 * locker spins for CDS_FAIR_MUTEX_SEQ_ATTEMPTS, and links with no
 * number (CDS_FAIR_MUTEX_NOSEQ).  If the node before it has no number,
 * the locker links with no number at once.  A holder fills the number
 * in later: the releaser for its successor, and the walk for each node
 * which it passes.  Until then, the waiter sleeps, as it does beyond
 * the window.  So a locker waits for the locker before it only within
 * its own budget, and these waits do not add up along the queue.
 *
 * Lifetime.  The releaser touches the lock only while it holds it.  It
 * touches another node only while the thread of that node cannot return
 * from its unlock:
 *   - the releaser has not granted the lock yet, so the node is queued;
 *   - the node is pinned (KICKED);
 *   - the node is the new holder, it announced a sleep (PARKED), and
 *     TEARDOWN is not set yet.
 * Waiters read the lock without holding it.  So the holder may unlock
 * the lock and free it at once, when no other thread is queued on it or
 * will lock it.
 *
 * The enqueue can be preempted between its tail exchange and its link.
 * Until the enqueuer runs again:
 *   - if it has not stored its number yet, the next locker spins for a
 *     budget, then links with no number;
 *   - the unlock of the node before it spins, then sleeps in growing
 *     steps, until the link.
 *
 * Real-time threads.  No wait in the lock spins without end.  The wait
 * of a locker for the number of the node before it spins for a budget,
 * then gives up.  Every other wait spins at most for a budget, then
 * sleeps.  So a real-time locker does not keep a preempted thread of
 * lower priority off its CPU.  One wait has no bound: the unlock waits
 * for the link of a preempted enqueuer (see above).  It sleeps, so the
 * enqueuer can run, but it lasts until the enqueuer links.
 *
 * Futexes.  Only threads of one process may use the lock, so it uses
 * private futexes.  Without a futex system call, FUTEX_WAIT returns 0
 * even when the word already differs.  A real sleep also returns 0, so the
 * waiter cannot tell the two apart.  So it checks its word just before
 * the call: a grant which lands before that check does not count as late.
 */

#include <errno.h>
#include <stdint.h>
#include <stdlib.h>
#include <stdbool.h>
#include <sched.h>

#include <urcu/wfcqueue.h>
#include <urcu/uatomic.h>
#include <urcu/wait-ladder.h>
#include <urcu/futex.h>

#include <urcu/compiler.h>
#include <urcu/arch.h>
#include <urcu/assert.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifdef CDS_FAIR_MUTEX_DBG_POLL
/* Probe: count teardown-wait sleep rungs (diagnosis builds only). */
static __thread unsigned long cds_fmtx_dbg_polls __attribute__((unused));
#endif

enum cds_fair_mutex_state {
	CDS_FAIR_MUTEX_WAITING	= 0,
	CDS_FAIR_MUTEX_GRANTED	= (1 << 0),
	CDS_FAIR_MUTEX_TEARDOWN	= (1 << 2),	/* the granter left this node */
	CDS_FAIR_MUTEX_PARKED	= (1 << 3),	/* waiter announced a sleep */
	CDS_FAIR_MUTEX_KICKED	= (1 << 4),	/* pinned by an early waker */
	/*
	 * Set by the unpin, in the same atomic add which clears KICKED: the
	 * add carries KICKED into WOKEN.  A waiter sets PARKED, then calls
	 * FUTEX_WAIT.  The pin, the wake and the unpin may all come between
	 * these two steps.  Without WOKEN, the word would then be PARKED
	 * again: the value it sleeps on.  The early wake would be lost.  With
	 * WOKEN, the word differs, so its FUTEX_WAIT returns at once.  The
	 * unpark, the next sleep announcement and the grant clear WOKEN.
	 */
	CDS_FAIR_MUTEX_WOKEN	= (1 << 5),
};

/* Private futexes: only threads of this process use the lock. */
#define CDS_FAIR_MUTEX_FUTEX_WAIT	(FUTEX_WAIT | FUTEX_PRIVATE_FLAG)
#define CDS_FAIR_MUTEX_FUTEX_WAKE	(FUTEX_WAKE | FUTEX_PRIVATE_FLAG)

#ifndef CDS_FAIR_MUTEX_WINDOW_MAX
#define CDS_FAIR_MUTEX_WINDOW_MAX	8
#endif
#ifndef CDS_FAIR_MUTEX_WINDOW_INIT
#define CDS_FAIR_MUTEX_WINDOW_INIT	2
#endif
#define CDS_FAIR_MUTEX_DECAY		1024
/*
 * Spin budget of a waiter in the window, in caa_cpu_relax() calls:
 * CDS_FAIR_MUTEX_SPIN_PER_POS times its position, at most
 * CDS_FAIR_MUTEX_SPIN_MAX.
 */
#define CDS_FAIR_MUTEX_SPIN_PER_POS	4096
#define CDS_FAIR_MUTEX_SPIN_MAX		11000
/*
 * caa_cpu_relax() calls of a locker which waits for the number of the
 * node before it.  Past them, it links with no number.  A test build may
 * set it to 0, to test the numbering by the holders.  Then every locker
 * which has a predecessor links with no number.
 */
#ifndef CDS_FAIR_MUTEX_SEQ_ATTEMPTS
#define CDS_FAIR_MUTEX_SEQ_ATTEMPTS	1000
#endif
/* Pins one release may hold. */
#define CDS_FAIR_MUTEX_MAX_PINS		4
/*
 * caa_cpu_relax() calls before these waits stop spinning, and sleep in
 * growing steps:
 *   - the waits of the unlock for TEARDOWN and for the unpin;
 *   - the wait of a pinned waiter for its unpin.
 */
#define CDS_FAIR_MUTEX_WAIT_ATTEMPTS	1000

struct cds_fair_mutex_node;

struct cds_fair_mutex {
	/* Written by every locker. */
	struct cds_wfcq_tail tail __attribute__((aligned(CAA_CACHE_LINE_SIZE)));
	/* The head and the fields below: written by the holder only. */
	struct __cds_wfcq_head head __attribute__((aligned(CAA_CACHE_LINE_SIZE)));
	unsigned long served;		/* sequence number of the holder */
	unsigned long window;
	unsigned long ontime;		/* acquisitions in a row, none late */
	/*
	 * The window edge: the last node which a walk reached, and its
	 * number.  The holders move it, about one step per hand-off.  An
	 * edge at or before the new holder may have left the queue.  The
	 * releaser then restarts the walk from the new holder, without
	 * reading the old edge.
	 */
	unsigned long edge_seq;
	struct cds_fair_mutex_node *edge;
};

struct cds_fair_mutex_node {
	struct cds_wfcq_node node;
	int32_t state;			/* enum cds_fair_mutex_state */
	int late;			/* slept, found the grant on waking */
	int teardown;			/* the granter may still touch us */
	unsigned long seq;		/* number, 0 or CDS_FAIR_MUTEX_NOSEQ */
};

static inline
void cds_fair_mutex_init(struct cds_fair_mutex *t)
{
	__cds_wfcq_init(&t->head, &t->tail);
	t->served = 0;
	t->window = CDS_FAIR_MUTEX_WINDOW_INIT;
	t->ontime = 0;
	t->edge_seq = 0;
	t->edge = NULL;
}

/*
 * Return the number of CPUs this thread may run on, or 2 if it cannot
 * tell.  A cpu_set_t holds CPU_SETSIZE CPUs.  With more possible CPUs,
 * sched_getaffinity() fails with EINVAL: retry with larger sets.
 */
static inline
long __cds_fair_mutex_nr_cpus(void)
{
	cpu_set_t set;

	if (!sched_getaffinity(0, sizeof(set), &set))
		return CPU_COUNT(&set);
#ifdef CPU_ALLOC
	{
		int err = errno;
		size_t n;

		for (n = 2 * CPU_SETSIZE; err == EINVAL && n <= (1U << 20);
				n *= 2) {
			size_t size = CPU_ALLOC_SIZE(n);
			cpu_set_t *s = CPU_ALLOC(n);
			long count = -1;

			if (!s)
				break;
			if (!sched_getaffinity(0, size, s))
				count = CPU_COUNT_S(size, s);
			else
				err = errno;	/* before CPU_FREE() */
			CPU_FREE(s);
			if (count >= 0)
				return count;
		}
	}
#endif
	return 2;
}

/*
 * Return the window cap: half the CPUs this thread may run on, between
 * 1 and CDS_FAIR_MUTEX_WINDOW_MAX.  Each thread computes it at its first
 * call, so a later change of its affinity is not seen.
 */
static inline
unsigned long cds_fair_mutex_window_cap(void)
{
	static __thread long cap = -1;

	if (cap < 0) {
		long n = __cds_fair_mutex_nr_cpus();

		cap = n / 2;
		if (cap > CDS_FAIR_MUTEX_WINDOW_MAX)
			cap = CDS_FAIR_MUTEX_WINDOW_MAX;
		if (cap < 1)
			cap = 1;
	}
	return (unsigned long) cap;
}

/*
 * Special values of a node's sequence number.  It is 0 while its thread
 * waits for the number of the node before it.  It is CDS_FAIR_MUTEX_NOSEQ
 * if its thread linked it with no number.  A holder then gives it a real
 * number.
 */
#define CDS_FAIR_MUTEX_NOSEQ	(~0UL)

/* Return the number after @seq.  Skip 0 and CDS_FAIR_MUTEX_NOSEQ. */
static inline
unsigned long __cds_fair_mutex_next_seq(unsigned long seq)
{
	seq++;
	return seq == CDS_FAIR_MUTEX_NOSEQ || !seq ? 1 : seq;
}

/* Return true if @seq is neither 0 nor CDS_FAIR_MUTEX_NOSEQ. */
static inline
bool __cds_fair_mutex_has_seq(unsigned long seq)
{
	return seq && seq != CDS_FAIR_MUTEX_NOSEQ;
}

/* Wait until @bit is set (@set) or clear (!@set) in our own state word. */
static inline
void __cds_fair_mutex_wait_bit(struct cds_fair_mutex_node *w, int32_t bit,
		bool set)
{
	struct urcu_wait_ladder wl = URCU_WAIT_LADDER_INIT;
	unsigned int i;

	for (i = 0; i < CDS_FAIR_MUTEX_WAIT_ATTEMPTS; i++) {
		if (!!(uatomic_load(&w->state, CMM_ACQUIRE) & bit) == set)
			return;
		caa_cpu_relax();
	}
	while (!!(uatomic_load(&w->state, CMM_ACQUIRE) & bit) != set) {
#ifdef CDS_FAIR_MUTEX_DBG_POLL
		cds_fmtx_dbg_polls++;
#endif
		urcu_wait_ladder_wait(&wl, 0);
	}
}

/*
 * Announce a sleep (PARKED), then sleep once on our futex word.  With
 * @thr 0, sleep at any position.  A non-zero @thr says that our caller
 * found us beyond the window, or with no number.  Then sleep only if
 * this is still true.  While we are pinned (KICKED), first wait for the
 * unpin or our grant.
 * Return 0 if not granted.  Return 1 if granted before we announced the
 * sleep: the granter will not touch our node again.  Return 2 if granted
 * after it: the granter wakes us, then sets TEARDOWN.  Set @w->late if a
 * real sleep ended in the grant.
 */
static inline
int __cds_fair_mutex_park(struct cds_fair_mutex *t,
		struct cds_fair_mutex_node *w, unsigned long thr)
{
	bool slept = false;
	int32_t st, parked;
	unsigned long seq;

	for (;;) {
		/*
		 * Acquire: this load can see our grant, and then our caller
		 * holds the lock.  The barrier after the wait in
		 * cds_fair_mutex_lock() already orders the critical section
		 * after the grant.  But ThreadSanitizer does not model
		 * fences.  Without the acquire it reports every access to
		 * the protected data, and to the holder-only fields, as a
		 * race with the previous holder.  The same holds for the
		 * load at the end of this function.  On x86 an acquire load
		 * is a plain load.
		 */
		st = uatomic_load(&w->state, CMM_ACQUIRE);
		if (st & CDS_FAIR_MUTEX_GRANTED)
			return 1;
		/*
		 * Still pinned: do not announce a sleep on the futex.  There
		 * are two reasons:
		 *   - the announce below would erase KICKED.  The unpin would
		 *     then add a KICKED which nobody clears, and our unlock
		 *     would wait for it forever.
		 *   - the kicker may already have sent its wake.  A futex
		 *     sleep would then last until our grant.
		 * The pin lasts from the releaser's walk to its unpin: the
		 * grant and up to CDS_FAIR_MUTEX_MAX_PINS + 1 wake-up system
		 * calls.  So wait for the unpin or our grant.  Spin first.
		 * If the releaser is preempted, the wait then sleeps in
		 * growing steps.
		 */
		if (st & CDS_FAIR_MUTEX_KICKED) {
			struct urcu_wait_ladder wl = URCU_WAIT_LADDER_INIT;

			while ((uatomic_load(&w->state) &
					(CDS_FAIR_MUTEX_KICKED |
					 CDS_FAIR_MUTEX_GRANTED)) ==
					CDS_FAIR_MUTEX_KICKED)
				urcu_wait_ladder_wait(&wl,
						CDS_FAIR_MUTEX_WAIT_ATTEMPTS);
			continue;
		}
		/*
		 * The word is 0 or WOKEN here.  Clear WOKEN: its kick is over,
		 * and only a word of exactly PARKED can be pinned again.
		 */
		urcu_posix_assert(!(st & ~CDS_FAIR_MUTEX_WOKEN));
		parked = CDS_FAIR_MUTEX_PARKED;
		if (uatomic_cmpxchg(&w->state, st, parked) == st)
			break;
	}
	/*
	 * The cmpxchg is a full barrier: PARKED before the read of @served
	 * and of our number.  The releaser stores @served, and the walk
	 * stores a missing number, then reads our state.  So either we see
	 * the new value, or the releaser sees PARKED and can wake us.  See
	 * doc/litmus/FM-served+parked.litmus and FM-seqfill.litmus.
	 *
	 * With a non-zero @thr, read the window again too.  It may have
	 * grown since our caller read it.  The walk may then have passed us
	 * while we were awake.  With the old window, we would then sleep
	 * unpinned inside the new one until our grant.
	 */
	if (thr) {
		thr = uatomic_load(&t->window, CMM_RELAXED);
		if (thr > cds_fair_mutex_window_cap())
			thr = cds_fair_mutex_window_cap();
	}
	/*
	 * With @thr 0, sleep even at position 0.  At position 0, the
	 * releaser has stored @served for us, but has not granted us yet.
	 * If it is preempted there, a spin would last as long as the
	 * preemption.  Its grant wakes us.
	 */
	seq = uatomic_load(&w->seq);
	if (!thr || !__cds_fair_mutex_has_seq(seq) ||
			(long) (seq - uatomic_load(&t->served)) > (long) thr) {
		for (;;) {
			/* Changed already: no sleep, so not late. */
			if (uatomic_load(&w->state) != parked)
				break;
			if (!futex_noasync(&w->state,
					CDS_FAIR_MUTEX_FUTEX_WAIT, parked,
					NULL, NULL, 0)) {
				slept = true;	/* a real sleep, not EAGAIN */
				break;
			}
			if (errno == EAGAIN)
				break;
			if (errno != EINTR)
				abort();
		}
	}
	for (;;) {
		/* Acquire: see the first load of this function. */
		st = uatomic_load(&w->state, CMM_ACQUIRE);
		if (st & CDS_FAIR_MUTEX_GRANTED) {
			if (slept)
				w->late = 1;
			return 2;
		}
		/* Unpark.  Keep a pin, clear WOKEN. */
		if (uatomic_cmpxchg(&w->state, st, st & CDS_FAIR_MUTEX_KICKED) == st)
			return 0;
	}
}

/*
 * Wait for our grant.  Within the window, spin, then sleep past the
 * budget.  Beyond the window, or with no number, sleep.
 */
static inline
void __cds_fair_mutex_wait(struct cds_fair_mutex *t, struct cds_fair_mutex_node *w)
{
	unsigned long budget = 0;

	for (;;) {
		long pos;
		unsigned long k, seq;
		int r;

		if (uatomic_load(&w->state, CMM_ACQUIRE) & CDS_FAIR_MUTEX_GRANTED)
			return;		/* granted while not parked: no TEARDOWN */
		seq = uatomic_load(&w->seq, CMM_RELAXED);
		pos = (long) (seq - uatomic_load(&t->served, CMM_RELAXED));
		if (pos < 1)
			pos = 1;
		k = uatomic_load(&t->window, CMM_RELAXED);
		if (k > cds_fair_mutex_window_cap())
			k = cds_fair_mutex_window_cap();	/* our own cap */
		if (__cds_fair_mutex_has_seq(seq) && (unsigned long) pos <= k) {
			if (budget < CDS_FAIR_MUTEX_SPIN_MAX &&
					budget < CDS_FAIR_MUTEX_SPIN_PER_POS *
						(unsigned long) pos) {
				unsigned long j, pause = (unsigned long) (pos - 1) * 8 + 1;

				for (j = 0; j < pause; j++)
					caa_cpu_relax();
				budget += pause;
				continue;
			}
			r = __cds_fair_mutex_park(t, w, 0);
		} else {
			r = __cds_fair_mutex_park(t, w, k);
		}
		if (r == 1)
			return;
		if (r == 2) {
			/*
			 * The granter may still be waking us.  It sets TEARDOWN
			 * once it is done with our node.  Only the reuse of our
			 * node must wait for that, so our unlock waits for
			 * TEARDOWN at its end.
			 */
			w->teardown = 1;
			return;
		}
		budget = 0;
	}
}

/* Prepare @w before it enters the queue. */
static inline
void __cds_fair_mutex_node_init(struct cds_fair_mutex_node *w)
{
	cds_wfcq_node_init(&w->node);
	uatomic_store(&w->state, CDS_FAIR_MUTEX_WAITING, CMM_RELAXED);
	w->late = 0;
	w->teardown = 0;
	/* 0 until we store our number.  Our successor may read it. */
	uatomic_store(&w->seq, 0, CMM_RELAXED);
}

/*
 * We made @w the tail of the empty queue: we hold the lock.  Number @w,
 * then link it after the head.
 */
static inline
void __cds_fair_mutex_first(struct cds_fair_mutex *t,
		struct cds_fair_mutex_node *w)
{
	unsigned long seq = __cds_fair_mutex_next_seq(
			uatomic_load(&t->served, CMM_RELAXED));

	uatomic_store(&w->seq, seq, CMM_RELEASE);
	uatomic_store(&t->served, seq, CMM_RELAXED);
	cds_wfcq_enqueue_end(&t->head, NULL, &w->node);
}

/* Holder only: adapt the window. */
static inline
void __cds_fair_mutex_adapt_window(struct cds_fair_mutex *t,
		struct cds_fair_mutex_node *w)
{
	unsigned long k = t->window, nk = k;
	unsigned long cap = cds_fair_mutex_window_cap();

	if (w->late) {
		if (k < cap)
			nk = k + 1;
		t->ontime = 0;
	} else if (++t->ontime >= CDS_FAIR_MUTEX_DECAY) {
		t->ontime = 0;
		if (k > 1)
			nk = k - 1;
	}
	if (nk > cap)
		nk = cap;
	if (nk != k) {
		uatomic_store(&t->window, nk, CMM_RELAXED);
		/*
		 * After a shrink, the edge may be past waiters which now
		 * sleep beyond the window.  The edge never moves back, so
		 * restart the walk from the next holder.
		 */
		if (nk < k)
			t->edge = NULL;
	}
}

/*
 * Take the lock: append @w to the queue, and wait for our turn.
 */
static inline
void cds_fair_mutex_lock(struct cds_fair_mutex *t, struct cds_fair_mutex_node *w)
{
	struct cds_wfcq_node *pred_node;

	__cds_fair_mutex_node_init(w);
	pred_node = cds_wfcq_enqueue_begin(&t->head, &t->tail, &w->node);
	if (!pred_node) {
		/* The queue was empty: we hold the lock. */
		__cds_fair_mutex_first(t, w);
	} else {
		/*
		 * The node before us cannot be dequeued before our link, so
		 * we may read it.  Our number must be stored before the link:
		 * the releaser reads it once it reaches us.  Its thread cannot
		 * reuse that node before our read either: our link, a release
		 * store, orders the read before it.  So the read can be
		 * relaxed.  See doc/litmus/FM-predseq+reuse.litmus and
		 * FM-predseq+reuse+relaxed-link.litmus.
		 */
		struct cds_fair_mutex_node *pred = caa_container_of(pred_node,
				struct cds_fair_mutex_node, node);
		unsigned int i;
		unsigned long seq = 0;

		/*
		 * The thread of the node before us stores its number, or
		 * CDS_FAIR_MUTEX_NOSEQ, before its link.  That thread may be
		 * preempted before the store.  So spin at most
		 * CDS_FAIR_MUTEX_SEQ_ATTEMPTS times, then link with no
		 * number.  If the node before us has no number, link with no
		 * number at once.  A holder gives us a number later.  So this
		 * spin does not grow with the number of lockers before us.
		 */
		for (i = 0; i < CDS_FAIR_MUTEX_SEQ_ATTEMPTS; i++) {
			seq = uatomic_load(&pred->seq, CMM_RELAXED);
			if (seq)
				break;
			caa_cpu_relax();
		}
		seq = __cds_fair_mutex_has_seq(seq) ?
			__cds_fair_mutex_next_seq(seq) : CDS_FAIR_MUTEX_NOSEQ;
		uatomic_store(&w->seq, seq, CMM_RELEASE);
		cds_wfcq_enqueue_end(&t->head, pred_node, &w->node);
		__cds_fair_mutex_wait(t, w);
	}
	/*
	 * Order the critical section after the grant.  Pairs with the
	 * grant's cmpxchg.  See doc/litmus/FM-grant+mb.litmus.  The loads
	 * of __cds_fair_mutex_park() which see the grant are acquire loads
	 * too, but only for ThreadSanitizer.  The litmus test models this
	 * barrier, not those loads.
	 */
	cmm_smp_mb();
	__cds_fair_mutex_adapt_window(t, w);
}

/*
 * cds_fair_mutex_trylock - Take the lock only if it is free.
 * @t: the lock.
 * @w: the caller's node, as for cds_fair_mutex_lock.
 *
 * Take the lock when its queue is empty, with one compare-and-swap of
 * the queue's tail.  Never wait, and never queue.  It loads the tail
 * first, and makes no store when the queue is not empty.
 *
 * Return true when the call took the lock.  The caller then holds it,
 * as after cds_fair_mutex_lock.  The caller releases it with
 * cds_fair_mutex_unlock(@t, @w).  As with cds_fair_mutex_lock, the
 * critical section of the previous holder happens before the caller's.
 *
 * Return false when the lock is held, or has waiters.  The call can
 * also fail on a free lock, when another thread queues at the same
 * time.  A false return orders nothing, and leaves @w unused.
 *
 * A successful try takes no turn from a waiter: it succeeds only on an
 * empty queue.
 */
static inline
bool cds_fair_mutex_trylock(struct cds_fair_mutex *t,
		struct cds_fair_mutex_node *w)
{
	struct cds_wfcq_node *empty = &t->head.node;

	if (uatomic_load(&t->tail.p, CMM_RELAXED) != empty)
		return false;
	__cds_fair_mutex_node_init(w);
	/*
	 * The release orders the stores of the init before the compare-and-
	 * swap makes @w the tail.  A locker which queues behind us then reads
	 * our number and links to our node.  The acquire is there for
	 * ThreadSanitizer only, as are the acquire loads of
	 * __cds_fair_mutex_park().
	 */
	if (uatomic_cmpxchg_mo(&t->tail.p, empty, &w->node, CMM_ACQ_REL,
			CMM_RELAXED) != empty)
		return false;
	/*
	 * The barrier which cds_fair_mutex_lock issues once it holds the
	 * lock.  The compare-and-swap above is not a full barrier, and
	 * __cds_fair_mutex_first() reads @served, which only holders write.
	 * So the barrier comes right after the compare-and-swap.  Pairs
	 * with the full barrier of the last holder's dequeue, which emptied
	 * the queue.  See doc/litmus/FM-trylock.litmus, which models this
	 * barrier with a release compare-and-swap.
	 */
	cmm_smp_mb();
	__cds_fair_mutex_first(t, w);
	__cds_fair_mutex_adapt_window(t, w);
	return true;
}

/*
 * Pin @n if its state is exactly PARKED: it announced a sleep, and holds
 * no pin and no WOKEN.  Return true if we pinned it.
 */
static inline
bool __cds_fair_mutex_pin(struct cds_fair_mutex_node *n)
{
	const int32_t parked = CDS_FAIR_MUTEX_WAITING | CDS_FAIR_MUTEX_PARKED;

	return uatomic_load(&n->state, CMM_RELAXED) == parked &&
		uatomic_cmpxchg(&n->state, parked,
			parked | CDS_FAIR_MUTEX_KICKED) == parked;
}

/*
 * After the release: wake @n, then unpin it.  The unpin turns KICKED into
 * WOKEN.  WOKEN is clear at this point: only an unpin sets it, and only
 * one pin can be held on a node.
 */
static inline
void __cds_fair_mutex_kick(struct cds_fair_mutex_node *n)
{
	(void) futex_noasync(&n->state, CDS_FAIR_MUTEX_FUTEX_WAKE, 1,
			NULL, NULL, 0);
	uatomic_add_mo(&n->state, CDS_FAIR_MUTEX_KICKED, CMM_RELEASE);
}

/*
 * Release the lock and hand it to the next node.  Return true if the
 * queue was empty after us: the lock is then free.  Before it returns,
 * the unlock waits until no other thread touches @w any more.
 */
static inline
bool cds_fair_mutex_unlock(struct cds_fair_mutex *t, struct cds_fair_mutex_node *w)
{
	struct cds_fair_mutex_node *pins[CDS_FAIR_MUTEX_MAX_PINS];
	struct cds_fair_mutex_node *sn, *e, *ne;
	struct cds_wfcq_node *self, *succ;
	unsigned long target, es;
	int state = 0, npin = 0, i;
	int32_t old;

	self = __cds_wfcq_dequeue_with_state_blocking(&t->head, &t->tail,
			&state);
	urcu_posix_assert(self == &w->node);
	(void) self;
	if (state & CDS_WFCQ_STATE_LAST)
		goto out;		/* the lock is free: touch it no more */
	succ = __cds_wfcq_first_blocking(&t->head, &t->tail);
	urcu_posix_assert(succ != NULL);
	sn = caa_container_of(succ, struct cds_fair_mutex_node, node);
	if (!__cds_fair_mutex_has_seq(uatomic_load(&sn->seq, CMM_RELAXED)))
		uatomic_store(&sn->seq, __cds_fair_mutex_next_seq(w->seq),
				CMM_RELAXED);
	uatomic_store(&t->served, sn->seq, CMM_RELAXED);
	/*
	 * @served and sn->seq before the state reads.  See
	 * doc/litmus/FM-served+parked.litmus.
	 */
	cmm_smp_mb();

	/* Move the window edge, and pin the sleepers which enter the window. */
	target = sn->seq + uatomic_load(&t->window, CMM_RELAXED);
	e = t->edge;
	es = t->edge_seq;
	/* Signed differences: the numbers wrap. */
	if (!e || (long) (es - sn->seq) <= 0) {
		e = sn;
		es = sn->seq;
	}
	while ((long) (target - es) > 0) {
		struct cds_wfcq_node *n;

		n = __cds_wfcq_next_nonblocking(&t->head, &t->tail, &e->node);
		if (!n || n == CDS_WFCQ_WOULDBLOCK)
			break;
		ne = caa_container_of(n, struct cds_fair_mutex_node, node);
		if (!__cds_fair_mutex_has_seq(uatomic_load(&ne->seq,
				CMM_RELAXED))) {
			/*
			 * Linked with no number: give it one, before we read
			 * its state.  Pairs with the cmpxchg of
			 * __cds_fair_mutex_park() which announces its sleep.
			 * See doc/litmus/FM-seqfill.litmus.
			 */
			uatomic_store(&ne->seq, __cds_fair_mutex_next_seq(es),
					CMM_RELAXED);
			cmm_smp_mb();
		}
		if (npin < CDS_FAIR_MUTEX_MAX_PINS) {
			if (__cds_fair_mutex_pin(ne))
				pins[npin++] = ne;
		} else if (uatomic_load(&ne->state, CMM_RELAXED) ==
				CDS_FAIR_MUTEX_PARKED) {
			/*
			 * No pin left for a sleeper: stop the edge before it,
			 * so that the next releaser wakes it.
			 */
			break;
		}
		e = ne;
		es = e->seq;
	}
	t->edge = e;
	t->edge_seq = es;

	/* Grant.  Keep a pin, drop every other bit. */
	do {
		old = uatomic_load(&sn->state);
	} while (uatomic_cmpxchg(&sn->state, old, CDS_FAIR_MUTEX_GRANTED |
			(old & CDS_FAIR_MUTEX_KICKED)) != old);
	if (old & CDS_FAIR_MUTEX_PARKED) {
		if (futex_noasync(&sn->state, CDS_FAIR_MUTEX_FUTEX_WAKE, 1,
				NULL, NULL, 0) < 0)
			abort();
		uatomic_or_mo(&sn->state, CDS_FAIR_MUTEX_TEARDOWN, CMM_RELEASE);
	}
	/* After the release: wake the pinned nodes, then unpin them. */
	for (i = 0; i < npin; i++)
		__cds_fair_mutex_kick(pins[i]);
out:
	/* Our node may be reused once our granter and any pin are done. */
	if (w->teardown)
		__cds_fair_mutex_wait_bit(w, CDS_FAIR_MUTEX_TEARDOWN, true);
	if (uatomic_load(&w->state, CMM_ACQUIRE) & CDS_FAIR_MUTEX_KICKED)
		__cds_fair_mutex_wait_bit(w, CDS_FAIR_MUTEX_KICKED, false);
	return state & CDS_WFCQ_STATE_LAST;
}

#ifdef __cplusplus
}
#endif

#endif /* _URCU_FAIR_MUTEX_H */
