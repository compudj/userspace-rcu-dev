// SPDX-FileCopyrightText: 2026 Mathieu Desnoyers <mathieu.desnoyers@efficios.com>
//
// SPDX-License-Identifier: LGPL-2.1-or-later

#ifndef _URCU_FAIR_MUTEX_H
#define _URCU_FAIR_MUTEX_H

/*
 * Fair mutex, with two modes.  The mode is chosen at init and never
 * changes:
 *   - FIFO, the default (cds_fair_mutex_init()): a queue lock.  It
 *     grants the lock in arrival order.
 *   - bounded wait (cds_fair_mutex_init_attr() with
 *     CDS_FAIR_MUTEX_BOUNDED_WAIT): the lock goes only to a waiter which
 *     runs, and the oldest waiter is served within a bound set by time.
 *
 * The calls are the same in both modes: cds_fair_mutex_lock(),
 * cds_fair_mutex_trylock() and cds_fair_mutex_unlock().  The caller
 * supplies a struct cds_fair_mutex_node, usually on its stack.  The
 * lock keeps the address of the node, so the node must stay valid
 * from the lock, or a successful try, until the unlock returns.
 *
 * Which mode.  A FIFO hand-off goes to the next waiter in the queue,
 * even when that waiter is off its CPU.  The lock then stays idle until
 * the waiter runs again.  This is fast when every waiter keeps its CPU.
 * It collapses when waiters lose their CPU: more threads than CPUs, CPU
 * hogs, a CPU quota.  Bounded wait offers the lock to a waiter which
 * runs, and takes the offer back if it is not accepted in time.  It
 * keeps a small set of waiters running and puts the others to sleep.
 * It costs more per hand-off when every waiter keeps its CPU.
 *
 * The mode is in the first word of the lock, on the cache line which a
 * lock call writes next in both modes.  Only threads of one process may
 * use the lock: it uses private futexes.
 */

#include <errno.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <stdbool.h>
#include <sched.h>
#include <time.h>

#include <urcu/list.h>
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

/* Attribute of cds_fair_mutex_init_attr(): the bounded-wait mode. */
#define CDS_FAIR_MUTEX_BOUNDED_WAIT	(1U << 0)

/* Private futexes: only threads of this process use the lock. */
#define CDS_FAIR_MUTEX_FUTEX_WAIT	(FUTEX_WAIT | FUTEX_PRIVATE_FLAG)
/*
 * A FUTEX_WAKE may name freed memory: see __cds_fair_mutex_bw_unpin().
 * These backends read and write nothing at the address of a wake:
 *   - Linux: a private futex is keyed by its address (get_futex_key());
 *   - src/compat_futex.c: its fallbacks wake every waiter, or do nothing.
 * This comment does not cover the FreeBSD and OpenBSD backends.
 */
#define CDS_FAIR_MUTEX_FUTEX_WAKE	(FUTEX_WAKE | FUTEX_PRIVATE_FLAG)

/* ---- FIFO mode ---- */

/*
 * FIFO mode: an MCS-style queue lock built on wfcqueue.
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

struct __cds_fair_mutex_fifo_node;

struct __cds_fair_mutex_fifo {
	uint32_t attr;			/* see struct cds_fair_mutex */
	/* Written by every locker, as attr is read by every locker. */
	struct cds_wfcq_tail tail;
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
	struct __cds_fair_mutex_fifo_node *edge;
};

struct __cds_fair_mutex_fifo_node {
	struct cds_wfcq_node node;
	int32_t state;			/* enum cds_fair_mutex_state */
	int late;			/* slept, found the grant on waking */
	int teardown;			/* the granter may still touch us */
	unsigned long seq;		/* number, 0 or CDS_FAIR_MUTEX_NOSEQ */
};

static inline
void __cds_fair_mutex_fifo_init(struct __cds_fair_mutex_fifo *t)
{
	t->attr = 0;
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
void __cds_fair_mutex_wait_bit(struct __cds_fair_mutex_fifo_node *w, int32_t bit,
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
int __cds_fair_mutex_park(struct __cds_fair_mutex_fifo *t,
		struct __cds_fair_mutex_fifo_node *w, unsigned long thr)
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
void __cds_fair_mutex_wait(struct __cds_fair_mutex_fifo *t, struct __cds_fair_mutex_fifo_node *w)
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
void __cds_fair_mutex_node_init(struct __cds_fair_mutex_fifo_node *w)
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
void __cds_fair_mutex_first(struct __cds_fair_mutex_fifo *t,
		struct __cds_fair_mutex_fifo_node *w)
{
	unsigned long seq = __cds_fair_mutex_next_seq(
			uatomic_load(&t->served, CMM_RELAXED));

	uatomic_store(&w->seq, seq, CMM_RELEASE);
	uatomic_store(&t->served, seq, CMM_RELAXED);
	cds_wfcq_enqueue_end(&t->head, NULL, &w->node);
}

/* Holder only: adapt the window. */
static inline
void __cds_fair_mutex_adapt_window(struct __cds_fair_mutex_fifo *t,
		struct __cds_fair_mutex_fifo_node *w)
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
void __cds_fair_mutex_fifo_lock(struct __cds_fair_mutex_fifo *t, struct __cds_fair_mutex_fifo_node *w)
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
		struct __cds_fair_mutex_fifo_node *pred = caa_container_of(pred_node,
				struct __cds_fair_mutex_fifo_node, node);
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
 * __cds_fair_mutex_fifo_trylock - Take the lock only if it is free.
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
bool __cds_fair_mutex_fifo_trylock(struct __cds_fair_mutex_fifo *t,
		struct __cds_fair_mutex_fifo_node *w)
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
bool __cds_fair_mutex_pin(struct __cds_fair_mutex_fifo_node *n)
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
void __cds_fair_mutex_kick(struct __cds_fair_mutex_fifo_node *n)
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
bool __cds_fair_mutex_fifo_unlock(struct __cds_fair_mutex_fifo *t, struct __cds_fair_mutex_fifo_node *w)
{
	struct __cds_fair_mutex_fifo_node *pins[CDS_FAIR_MUTEX_MAX_PINS];
	struct __cds_fair_mutex_fifo_node *sn, *e, *ne;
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
	sn = caa_container_of(succ, struct __cds_fair_mutex_fifo_node, node);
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
		ne = caa_container_of(n, struct __cds_fair_mutex_fifo_node, node);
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


/* ---- Bounded-wait mode ---- */

/*
 * Bounded-wait mode: two queues (RUN, SLEEP) under QLOCK, offer/accept
 * hand-off.
 *
 * What "bounded wait" means here.  The bound is set by time, not by a
 * count of hand-offs.  The oldest waiter is starved once its age passes
 * max(STARVE_MIN_NS, STARVE_C x Q x P): Q waiters, P the measured
 * hand-off period.  A starved waiter is woken if it sleeps, and is
 * served at the first release at which it runs.  It spins for
 * STARVED_SPIN_NS at most.  Then it parks, and the next release leaves
 * the lock free, reserved for it, and wakes it.  The same reservation is
 * made when it has still not taken the lock RESERVE_NS after its arrival.
 *
 * While the park request of the starved waiter is still in the request
 * queue, no QLOCK holder knows that its budget is spent.  So a thread
 * which finds the lock free, and whose section does not reach that
 * request, takes the lock past the starved waiter.  This happens a
 * finite number of times.  A section misses the request only when:
 *   - DRAIN_MAX or more requests are ahead of it, or
 *   - an enqueuer has not linked its node (see the list below).
 * The unlock() of the thread which took the lock serves DRAIN_MAX more
 * requests, or every request it can reach if it leaves the lock free.  So
 * the queue ahead of the request shrinks at each such take, until a
 * section serves the request.
 *
 * A refused park request does not set t->starved_parked.  A section which
 * finds the lock free for the starved waiter refuses its park, and that
 * waiter looks at the free lock again.  The lock is not reserved for it,
 * so the same section, or another thread, may take the lock first.  Its
 * next park request is served under a held lock or dropped.  Both set
 * t->starved_parked.
 *
 * The bound holds for a waiter which gets a CPU, and only while these
 * threads get one too:
 *   - the owner of the lock, and a holder of QLOCK;
 *   - an enqueuer which has not linked its node yet, when that node
 *     hides one of the waiter's requests from the QLOCK holders.  The
 *     node is then queued ahead of the request, or right behind it (see
 *     "One wait is accepted as it is" below);
 *   - the server of one of the waiter's requests, while it owes that
 *     waiter a wake (__cds_fair_mutex_bw_req_wakes(),
 *     __cds_fair_mutex_bw_wake_pin_wait());
 *   - the waiter which the free lock is reserved for, and the releaser
 *     which owes that waiter its wake after its release of QLOCK.
 *     Nobody else can take the lock until that waiter takes it;
 *   - the waiters which __cds_fair_mutex_bw_active() counts (in RUN,
 *     promoted, or retracted), and the threads which owe them a wake.
 *     While one of them is counted, a release which leaves the lock free
 *     promotes no sleeper.
 * The lock does not give them a CPU.
 *
 * This mode is not meant for real-time (SCHED_FIFO, SCHED_RR) callers
 * mixed with fair-class threads.  It has no protection against priority
 * inversion: a real-time waiter can keep off its CPU a fair-class thread
 * of the list above.
 *
 * Whatever the scheduling class, a wait spins or polls for a budget, then
 * sleeps on a futex.  This holds also for a poster whose node is still in
 * the wake list of the server of its previous request: it sleeps until
 * that server drops the node (__cds_fair_mutex_bw_wake_pin_wait()).  The
 * owner which waits for QLOCK sleeps on the lock word until the holder
 * releases QLOCK (__cds_fair_mutex_bw_qlock_sleep()).  unlock() sleeps on
 * its node until the last pin is dropped
 * (__cds_fair_mutex_bw_pins_wait()).  An offerer or a promoter pins the
 * node of the waiter it serves, so that the node stays alive until its
 * last access (node->pinned).  So this wait also depends on two threads
 * which are not in the list above:
 *   - the previous owner, which offered the lock to this node, until it
 *     drops its pin;
 *   - a promoter which woke this node, until it drops its pin after its
 *     FUTEX_WAKE.
 * unlock() waits only after it has handed the lock over or left it free.
 * So this wait delays only the thread which unlocks, and no waiter.
 *
 * No wait of this mode sleeps on a timer, except where futex_noasync()
 * falls back to compat_futex_async() (include/urcu/futex.h).  It does so
 * on Linux when futex() fails with ENOSYS, and always on Cygwin.  There,
 * FUTEX_WAKE does nothing.  FUTEX_WAIT polls the word with sleeps which
 * grow from 1 ms to 8 ms (src/compat_futex.c).  So a futex sleep of this
 * mode may end about 8 ms after its condition holds.
 *
 * Names.  The litmus tests named in the comments are herd7 tests.  Those
 * of this mode (FM-A+*, MP+*, SB+*, WPIN+*, C11-*) are in
 * doc/litmus/fair-mutex-bw/.  The others (FM-grant+mb, FM-predseq+reuse,
 * FM-served+parked) are in doc/litmus/.
 *
 * The lock word has six bits:
 *   - LOCKED: the lock is held.
 *   - QLOCK: a bit lock which protects the queues and the counts (the
 *     fields under "Under QLOCK" in struct __cds_fair_mutex_bw).
 *   - WAITERS: run_len, sleep_len, inflight or t->retracted is not 0.
 *   - RESERVED: last resort, the free lock is kept for t->reserved.
 *   - ARRIVALS: a request is in the request queue, or is about to be.
 *   - QWAIT: the lock owner sleeps on the word until QLOCK is released.
 * The fast paths compare the word with exact values (0, LOCKED).  Under
 * QLOCK only its holder changes the word, with two exceptions.  A poster
 * sets ARRIVALS with an atomic OR at any time.  The lock owner sets QWAIT
 * with a compare-and-swap; the release of QLOCK clears it.
 *
 * Request queue.  Only the lock owner waits for QLOCK: in its unlock,
 * and in the section of a starved waiter which accepted an offer.  Every
 * other thread makes ONE attempt on QLOCK.  If QLOCK is busy, the thread
 * posts a request instead.  We call it a poster.  To post, it:
 *   - writes the request in its node (node->req);
 *   - counts itself in t->arriving;
 *   - enqueues the node in the wait-free request queue;
 *   - sets ARRIVALS with an atomic OR.
 * Then it waits on its node until a QLOCK holder served the request.  It
 * polls the node for QSPIN_NS, then sleeps on a futex in the node.  The
 * holder which served a sleeping poster wakes it right after it released
 * QLOCK: no system call is made under QLOCK.  No poster waits on a timer,
 * except with the compat_futex_async() fallback (see above).
 *
 * There are four requests:
 *   - ARRIVE: a new waiter asks to be placed in RUN or SLEEP;
 *   - WOKEN: a promoted sleeper which woke asks to join RUN;
 *   - REJOIN: a retracted waiter asks to join RUN;
 *   - PARK: a spinner whose budget is spent asks to move to SLEEP.
 * A node is queued once at a time.  Its owner posts the next request
 * only after the last one was served.  In between, it does not accept an
 * offer or leave lock().
 *
 * After its OR a poster loads the word.  QLOCK set: the holder releases
 * after the OR and sees the request.  QLOCK clear: the poster tries QLOCK
 * once; if it loses, the winner took QLOCK after the OR.  So no poster
 * ever needs to win QLOCK.
 *
 * A waiting poster still takes QLOCK when it finds it clear, also under a
 * held lock: its section serves a batch of requests, its own among them.
 * Otherwise a release which keeps LOCKED would leave it waiting for the
 * whole hold.  This is for speed; see __cds_fair_mutex_bw_request().  An
 * arrival does the same while it is awake (__cds_fair_mutex_bw_lock_slow()).
 * A poster which went to sleep takes nothing any more: its one attempt
 * after the post is all the protocol needs, and the owner's unlock serves
 * it.
 *
 * A waiter which posted a request posts no park request until it has
 * loaded a word with QLOCK clear (node->park_hold).  One exception: the
 * patience post of a spinner, QSPIN_NS after its budget, at a holder which
 * still keeps QLOCK (__cds_fair_mutex_bw_spin()).  So it posts at most two
 * requests while one holder keeps QLOCK, plus one per QSPIN_NS of that
 * holder once its budget is spent.  This
 * bounds the release which leaves the lock free: see
 * __cds_fair_mutex_bw_qunlock_free().
 *
 * That release refuses every park request it serves.  This is what keeps
 * a waiter it promoted from being parked by the same section.  (The rule
 * of node->park_hold did so too, before the patience post.  It no longer
 * does on its own.)
 *
 * One wait is accepted as it is.  The queue is a wfcqueue: an enqueue is
 * two stores, the tail and then the link.  While an enqueuer is preempted
 * between them, two kinds of requests cannot be reached:
 *   - the one queued right ahead of its node: the dequeue cannot tell
 *     that this request is the last linked one;
 *   - those queued behind its node.
 * A poster which takes QLOCK and cannot reach its own request leaves,
 * and waits until that enqueuer runs again.  The wait is finite and
 * bounded by that thread's scheduler delay.  Nothing here removes it.
 * The poster does not spin through it.  After such a section, it no
 * longer takes QLOCK on a free lock for that request.  It sleeps on its
 * node after QSPIN_NS.  The enqueuer makes its own attempt on QLOCK when
 * it runs, and whoever serves the poster wakes it.
 *
 * Each QLOCK section starts by serving at most DRAIN_MAX requests, so
 * that its length stays bounded.  Requests left in the queue are counted
 * in t->arriving and keep ARRIVALS set, which closes both fast paths.  A
 * release which keeps LOCKED leaves them to the owner: its unlock takes
 * QLOCK.  A release which leaves the lock free serves all the requests it
 * can reach first, because nobody is bound to take QLOCK again (see
 * __cds_fair_mutex_bw_qunlock_free()).
 *
 * RUN and SLEEP are both ordered by arrival time (arr_ns): a waiter
 * which moves from RUN to SLEEP, or back, keeps its age.
 *
 * Node states, and who moves a node from one to the next:
 *   - IDLE -> RUN or SLEEP: the arrival, under QLOCK.
 *   - IDLE -> ARRIVING: an arrival which found QLOCK busy, before its
 *     post.  ARRIVING -> ARR_SLEEP: the arrival, after QSPIN_NS.
 *   - ARRIVING -> RUN or SLEEP, ARR_SLEEP -> SLEEP: the QLOCK holder
 *     which serves the request.
 *   - SLEEP -> PROMOTED: a promotion.  PROMOTED -> RUN: the woken waiter.
 *   - RUN -> OFFERED: the releaser.  OFFERED -> GRANTED: the waiter's
 *     own compare-and-swap (accept).  OFFERED -> RETRACTED: the
 *     releaser's compare-and-swap after OFFER_NS (take back).
 *   - RETRACTED -> RUN: the waiter itself.
 *   - RUN -> SLEEP: under QLOCK, when the spin budget is spent.
 *
 * A look: a RUN spinner reads the lock word every POLL_CLOCK polls.
 * When the word shows the lock free, or its budget is spent, it makes
 * one attempt on QLOCK.  When its budget is spent and QLOCK is busy, it
 * posts a park request and sleeps on it; see __cds_fair_mutex_bw_spin()
 * for the two cases in which it first waits QSPIN_NS more.
 *
 * A spin budget is spent once.  A section may not grant a park request:
 *   - it refuses the request when the lock is free for the waiter, which
 *     stays in RUN;
 *   - it drops the request when the waiter was offered the lock
 *     meanwhile, whether or not the offer was then taken back.
 * In both cases the waiter does not spin a second budget.  If it does
 * not take the lock, it asks to park again at its next look which finds
 * the lock held.
 *
 * A retracted waiter is in no list.  The releaser counts it in
 * t->retracted (and marks the node) when it frees the lock, so that the
 * word keeps WAITERS: the fast path and trylock stay closed until the
 * waiter re-joins RUN or takes the lock, where it leaves the count.
 *
 * Hand-off: the releaser offers the lock to the RUN head (the oldest
 * running waiter) and keeps LOCKED.  Only a running thread can accept.
 * So an offer never goes to an off-CPU waiter; the one exception is the
 * reservation below.  If the offer is not accepted within OFFER_NS, the
 * releaser takes it back.  When RUN is empty, or the offer is taken
 * back, the releaser leaves the lock free.  The first waiter which runs
 * and sees it free takes it: a promoted sleeper, a spinner or a new
 * arrival.
 *
 * Promotion happens under QLOCK, at most once per release and per take
 * of a free lock.  r is the running-set target: the wanted length of
 * RUN.  The SLEEP head is woken in three cases:
 *   - RUN plus the promotions in flight are fewer than r;
 *   - its age is over PROMO_C x Q x P, and fewer than r promotions are
 *     in flight;
 *   - it is starved.
 * A starved waiter is the oldest, so it is the RUN head once it joins.
 * It gets the first release at which it runs (grant on join).  Its spin
 * budget is STARVED_SPIN_NS.  When that is spent it parks as any waiter,
 * and stays the starved waiter (t->starved_parked).  From then on a
 * release does not offer the lock past it while it is not in RUN (it
 * sleeps, it was promoted and has not joined yet, or it is retracted):
 * the release leaves the lock free, reserved for it, and wakes it if it
 * sleeps (__cds_fair_mutex_bw_starved_away()).
 *
 * A park request of the starved waiter can be dropped.  The waiter was
 * offered the lock while it waited for the request, so it could not
 * accept.  The offer is still open, or was taken back.  That counts as
 * a park:
 * t->starved_parked is set all the same.  Any QLOCK section can be the
 * one which drops the request: the release which took the offer back, a
 * later unlock(), or the section of a newcomer on a free lock.  What
 * happens next depends on the lock at that time:
 *   - held: the owner's release makes no offer past the retracted
 *     waiter, and reserves the lock for it;
 *   - free, or about to be left free: the section which drops the
 *     request reserves the lock at once (__cds_fair_mutex_bw_serve()).
 *     It does not take the lock itself, also when it found the lock
 *     free and not reserved before it took QLOCK
 *     (__cds_fair_mutex_bw_may_take()).
 * So no younger thread takes the lock past the starved waiter after the
 * drop, except the owner at that time.
 *
 * The lock is also reserved for the starved waiter when it has not taken
 * the lock RESERVE_NS after its arrival and the lock goes free.  A
 * reservation is the only hand-off to a waiter which may be off its CPU.
 * It ends only when that waiter takes the lock.
 */

/*
 * Constants.  Every budget is in nanoseconds.  Q is the number of
 * waiters, P the measured hand-off period, L the measured wake latency.
 *
 * RMAX: upper clamp of the running set.  The running set needs about
 *   ceil(L / P) running waiters; 4 is above every value measured as
 *   useful, and limits the CPU burnt.
 * STARVE_MIN_NS, STARVE_C: the oldest waiter is starved after
 *   max(STARVE_MIN_NS, STARVE_C x Q x P).  Q x P is its FIFO wait.
 * PROMO_C: the oldest sleeper is woken early (promoted) after
 *   PROMO_C x Q x P, and an arrival does not take a running slot while
 *   a sleeper is that old.  So a sleeper gets at least 1 / PROMO_C of
 *   its fair share.
 *   2 and 4 cost 10-25% throughput for no gain in the tail latency.
 *   For Q x P above 125 us the starvation rule comes first.
 * RESERVE_NS: last resort: a starved waiter off-CPU for this
 *   long gets the free lock reserved.
 * STARVED_SPIN_NS: spin budget of the starved waiter.  Long, so that it
 *   spins through an ordinary hold and takes the offer.  When it is spent
 *   the waiter parks and the next release reserves the lock for it.
 * L_*: wake latency L, measured (wake issued -> wakee runs), EWMA 1/16,
 *   clamped for use to [L_MIN, L_MAX].
 * SPIN_HOLD_L: a waiter spins through the expected wait only when the
 *   measured period P <= SPIN_HOLD_L x L.  Above it a park costs at most
 *   L / P <= 1/16 of the lock time per hand-off, so it parks after 2 x L.
 * GAP_NS: a spinner whose two clock reads (some 100 ns apart) are more
 *   than GAP_NS apart was descheduled: evidence of oversubscription.
 *   Larger than an interrupt, smaller than a scheduler slice.
 * SURPLUS: hand-offs in a row with a spare running waiter before the set
 *   shrinks by one.
 * REFRESH_NS: the affinity clamp is recomputed at most this often.
 * QSPIN_NS: the owner's QLOCK spin before it sleeps on the lock word, and
 *   the poll of a poster (or an arrival) before it sleeps on its node.
 * IDLE_NS: underrun = the lock stayed free longer than this while
 *   waiters slept.  A running waiter takes a free word within one or two
 *   cache-line transfers (< 0.5 us on one socket), so a longer idle
 *   means no running waiter was there.
 */
#ifndef CDS_FAIR_MUTEX_BW_RMAX
#define CDS_FAIR_MUTEX_BW_RMAX		4
#endif
#ifndef CDS_FAIR_MUTEX_BW_STARVE_MIN_NS
#define CDS_FAIR_MUTEX_BW_STARVE_MIN_NS	1000000ULL
#endif
#ifndef CDS_FAIR_MUTEX_BW_STARVE_C
#define CDS_FAIR_MUTEX_BW_STARVE_C		4
#endif
#ifndef CDS_FAIR_MUTEX_BW_PROMO_C
#define CDS_FAIR_MUTEX_BW_PROMO_C		8
#endif
#define CDS_FAIR_MUTEX_BW_RESERVE_NS	100000000ULL
#ifndef CDS_FAIR_MUTEX_BW_STARVED_SPIN_NS
#define CDS_FAIR_MUTEX_BW_STARVED_SPIN_NS	1000000ULL
#endif
#define CDS_FAIR_MUTEX_BW_L_INIT_NS	4000
#define CDS_FAIR_MUTEX_BW_L_MIN_NS		1000
#define CDS_FAIR_MUTEX_BW_L_MAX_NS		50000
#define CDS_FAIR_MUTEX_BW_SPIN_HOLD_L	16
#define CDS_FAIR_MUTEX_BW_GAP_NS		50000
#define CDS_FAIR_MUTEX_BW_SURPLUS		64
#define CDS_FAIR_MUTEX_BW_REFRESH_NS	100000000ULL
#ifndef CDS_FAIR_MUTEX_BW_QSPIN_NS
#define CDS_FAIR_MUTEX_BW_QSPIN_NS		20000
#endif
#define CDS_FAIR_MUTEX_BW_IDLE_NS		1000
#define CDS_FAIR_MUTEX_BW_POLL_CLOCK	8	/* polls per clock read */


#ifdef CDS_FAIR_MUTEX_STATS
/*
 * CDS_FAIR_MUTEX_STATS changes the size of struct cds_fair_mutex, in
 * both modes.  Every translation unit which shares a lock, or a structure
 * which embeds one, must be built with the same setting.
 */
struct __cds_fair_mutex_bw_stats {
	unsigned long handoff, r_sum, promo, starve, reserve, retract,
		grow, shrink_s, shrink_p, refresh;
	/*
	 * Request queue: requests posted; releases which left the lock
	 * free; turns of their loops (total, and the most in one release).
	 */
	unsigned long req, free_rel, free_turns, free_turns_max;
	/*
	 * Offers retracted from a waiter whose park request was pending (r
	 * is not shrunk for those).  Looks of a spinner which took no
	 * action and went on spinning: it lost QLOCK, or it did not post a
	 * park (look_kept_spinning).
	 */
	unsigned long retract_park, look_kept_spinning;
	/*
	 * Park requests which a release that leaves the lock free did not
	 * grant: refused,
	 * because the lock is free for the waiter; dropped, because the
	 * waiter is no longer in RUN (it was offered the lock, or the offer
	 * was taken back).
	 */
	unsigned long free_park_refused, free_park_dropped;
	/*
	 * Posters asleep on their request which a server woke (counted when
	 * the wake is recorded, under QLOCK); posters which, before they
	 * could sleep on their request, slept until the server of their
	 * previous request dropped their node from its wake list.
	 */
	unsigned long req_wake, req_wait_pinned;
	/*
	 * The brake of a waiting poster or arrival
	 * (__cds_fair_mutex_bw_brake()): requests which gave up their
	 * sections on a free lock, and under a held lock.  Each is counted
	 * once per request at most.
	 */
	unsigned long stall_free, stall_locked;
	/* Sleeps of the lock owner on the word, until QLOCK was released. */
	unsigned long qlock_sleep;
	/*
	 * Reservations made when a park request of the starved waiter was
	 * dropped (__cds_fair_mutex_bw_serve()).  They are counted in
	 * reserve too.
	 */
	unsigned long reserve_drop;
	/*
	 * Looks of a spinner in RUN whose spin budget is spent
	 * (__cds_fair_mutex_bw_spin()).  Each one takes QLOCK, posts a park
	 * request, or spins on.
	 */
	unsigned long look_spent;
	/*
	 * Park requests of the starved waiter which a section did not
	 * grant (__cds_fair_mutex_bw_serve()).  Refused: the lock was free
	 * for it.  Dropped: it was offered the lock, and the offer may since
	 * have been taken back.  Unlike free_park_*, these count in every
	 * QLOCK section, not only in a release which leaves the lock free.
	 */
	unsigned long starved_park_refused, starved_park_dropped;
	/*
	 * FUTEX_WAIT calls of unlock() on node->pinned with PIN_WAIT set
	 * (__cds_fair_mutex_bw_pins_wait()).  pin_woken counts those which
	 * returned 0: a wake, or a spurious wake-up.  The others returned
	 * at once (EAGAIN) or on a signal (EINTR).
	 */
	unsigned long pin_sleep, pin_woken;
};
#define __CDS_FM_STAT(t, f)	uatomic_inc(&(t)->pol.st.f)
#define __CDS_FM_STAT_ADD(t, f, v)	uatomic_add(&(t)->pol.st.f, v)
/* Racy maximum: a lost update is harmless. */
#define __CDS_FM_STAT_MAX(t, f, v)					\
	do {								\
		if ((unsigned long) (v) >				\
				uatomic_load(&(t)->pol.st.f, CMM_RELAXED)) \
			uatomic_store(&(t)->pol.st.f, (v), CMM_RELAXED); \
	} while (0)
#else
#define __CDS_FM_STAT(t, f)	do { } while (0)
#define __CDS_FM_STAT_ADD(t, f, v)	do { } while (0)
#define __CDS_FM_STAT_MAX(t, f, v)	do { (void) (v); } while (0)
#endif

/* All fields: relaxed atomic accesses; a lost update is harmless. */
struct __cds_fair_mutex_bw_pol {
	int32_t r;		/* running-set target, in [1, clamp] */
	int32_t clamp;		/* min(RMAX, affinity CPUs - 1), >= 1 */
	uint32_t surplus;	/* hand-offs in a row with a spare */
	uint64_t p_ns;		/* EWMA of the contended hand-off period */
	uint64_t l_ns;		/* EWMA of the wake latency */
	uint64_t last_ho;	/* time of the last contended hand-off */
	uint64_t clamp_ns;	/* time of the last clamp refresh */
	uint32_t clamp_due;	/* feedback found the clamp stale: refresh */
	uint64_t free_ns;	/* left free with sleepers at, or 0 */
#ifdef CDS_FAIR_MUTEX_STATS
	struct __cds_fair_mutex_bw_stats st;
#endif
};

static inline
uint64_t __cds_fair_mutex_bw_now(void)
{
	struct timespec ts;

	clock_gettime(CLOCK_MONOTONIC, &ts);
	return (uint64_t) ts.tv_sec * 1000000000ULL + ts.tv_nsec;
}

static inline
void __cds_fair_mutex_bw_pol_init(struct __cds_fair_mutex_bw_pol *p)
{
	memset(p, 0, sizeof(*p));
	p->r = 1;
	p->clamp = 1;
	p->l_ns = CDS_FAIR_MUTEX_BW_L_INIT_NS;
}

/*
 * The clamp lives in the lock.  It is recomputed from the affinity of
 * the calling thread, which needs sched_getaffinity().  Feedback to the
 * set (a grow or a shrink) often runs under QLOCK, where no system call
 * is made.  So the work is split in two.
 *
 * __cds_fair_mutex_bw_clamp() may run under QLOCK.  It returns the clamp
 * we have.  When that is older than REFRESH_NS it also notes that a
 * refresh is due.
 *
 * __cds_fair_mutex_bw_clamp_refresh() does a refresh which is due.  Its
 * caller does not hold QLOCK.  It owns the lock or is inside lock(), so
 * the lock stays alive during the refresh.  These calls are the refresh
 * points: in unlock() before it takes QLOCK, in
 * __cds_fair_mutex_bw_take_free(), and in the spin of lock() after a
 * gap.
 *
 * So an affinity or cpuset change is seen at the first refresh point
 * after a feedback event which found the clamp older than REFRESH_NS.
 * That event itself used the old clamp.
 *
 * The init sets clamp_due, so the first refresh is due at once.  The
 * init makes no system call.  The clamp is 1 until the first refresh, but
 * only a grow reads it.  A grow needs a lock left free with waiters
 * asleep, which only unlock() does (__cds_fair_mutex_bw_left_free()), and
 * that unlock() refreshed the clamp first.  A lock which is never
 * contended never calls sched_getaffinity().
 */
static inline
int32_t __cds_fair_mutex_bw_clamp(struct __cds_fair_mutex_bw_pol *p, uint64_t now)
{
	uint64_t last = uatomic_load(&p->clamp_ns, CMM_RELAXED);

	if ((!last || now - last >= CDS_FAIR_MUTEX_BW_REFRESH_NS) &&
			!uatomic_load(&p->clamp_due, CMM_RELAXED))
		uatomic_store(&p->clamp_due, 1, CMM_RELAXED);
	return uatomic_load(&p->clamp, CMM_RELAXED);
}

/* Not under QLOCK.  Two threads may refresh at once: harmless. */
static inline
void __cds_fair_mutex_bw_clamp_refresh(struct __cds_fair_mutex_bw_pol *p)
{
	int32_t c;

	if (!uatomic_load(&p->clamp_due, CMM_RELAXED))
		return;
	uatomic_store(&p->clamp_due, 0, CMM_RELAXED);
	c = (int32_t) __cds_fair_mutex_nr_cpus() - 1;
	if (c > CDS_FAIR_MUTEX_BW_RMAX)
		c = CDS_FAIR_MUTEX_BW_RMAX;
	if (c < 1)
		c = 1;
	uatomic_store(&p->clamp, c, CMM_RELAXED);
	uatomic_store(&p->clamp_ns, __cds_fair_mutex_bw_now(), CMM_RELAXED);
#ifdef CDS_FAIR_MUTEX_STATS
	uatomic_inc(&p->st.refresh);
#endif
	if (uatomic_load(&p->r, CMM_RELAXED) > c)
		uatomic_store(&p->r, c, CMM_RELAXED);
}

static inline
int32_t __cds_fair_mutex_bw_r(struct __cds_fair_mutex_bw_pol *p)
{
	return uatomic_load(&p->r, CMM_RELAXED);
}

/* Underrun: the lock went free (or idle) while waiters slept. */
static inline
void __cds_fair_mutex_bw_grow(struct __cds_fair_mutex_bw_pol *p, uint64_t now)
{
	int32_t c = __cds_fair_mutex_bw_clamp(p, now), r;

	uatomic_store(&p->surplus, 0, CMM_RELAXED);
	r = uatomic_load(&p->r, CMM_RELAXED);
	if (r < c) {
		uatomic_store(&p->r, r + 1, CMM_RELAXED);
#ifdef CDS_FAIR_MUTEX_STATS
		uatomic_inc(&p->st.grow);
#endif
	}
}

/* Surplus or spinner preemption: shrink by one, not below 1. */
static inline
void __cds_fair_mutex_bw_shrink(struct __cds_fair_mutex_bw_pol *p, bool preempt)
{
	int32_t r = uatomic_load(&p->r, CMM_RELAXED);

	(void) __cds_fair_mutex_bw_clamp(p, __cds_fair_mutex_bw_now());
	if (r > 1) {
		uatomic_store(&p->r, r - 1, CMM_RELAXED);
#ifdef CDS_FAIR_MUTEX_STATS
		if (preempt)
			uatomic_inc(&p->st.shrink_p);
		else
			uatomic_inc(&p->st.shrink_s);
#endif
	}
	(void) preempt;
}

/* By the new owner: @spare is true when another running waiter remains. */
static inline
void __cds_fair_mutex_bw_surplus(struct __cds_fair_mutex_bw_pol *p, bool spare)
{
	uint32_t s;

	if (!spare) {
		uatomic_store(&p->surplus, 0, CMM_RELAXED);
		return;
	}
	s = uatomic_load(&p->surplus, CMM_RELAXED) + 1;
	if (s >= CDS_FAIR_MUTEX_BW_SURPLUS) {
		s = 0;
		__cds_fair_mutex_bw_shrink(p, false);
	}
	uatomic_store(&p->surplus, s, CMM_RELAXED);
}

static inline
uint64_t __cds_fair_mutex_bw_ewma(uint64_t avg, uint64_t sample)
{
	if (!avg)
		return sample;
	return (uint64_t) ((int64_t) avg + ((int64_t) sample - (int64_t) avg) / 16);
}

/* By the releaser of a contended hand-off: sample the period P. */
static inline
void __cds_fair_mutex_bw_handoff(struct __cds_fair_mutex_bw_pol *p, uint64_t now)
{
	uint64_t last = uatomic_load(&p->last_ho, CMM_RELAXED);

	if (last && now > last) {
		uint64_t d = now - last;

		if (d > 100000000ULL)
			d = 100000000ULL;
		uatomic_store(&p->p_ns,
			__cds_fair_mutex_bw_ewma(uatomic_load(&p->p_ns, CMM_RELAXED), d),
			CMM_RELAXED);
	}
	uatomic_store(&p->last_ho, now, CMM_RELAXED);
#ifdef CDS_FAIR_MUTEX_STATS
	uatomic_inc(&p->st.handoff);
	uatomic_add(&p->st.r_sum, uatomic_load(&p->r, CMM_RELAXED));
#endif
}

/* By a woken waiter: sample the wake latency L. */
static inline
void __cds_fair_mutex_bw_wake_sample(struct __cds_fair_mutex_bw_pol *p,
		uint64_t wake_ns, uint64_t now)
{
	uint64_t d = now > wake_ns ? now - wake_ns : 0;

	if (d > 1000000ULL)
		d = 1000000ULL;
	uatomic_store(&p->l_ns,
		__cds_fair_mutex_bw_ewma(uatomic_load(&p->l_ns, CMM_RELAXED), d),
		CMM_RELAXED);
}

static inline
uint64_t __cds_fair_mutex_bw_l(struct __cds_fair_mutex_bw_pol *p)
{
	uint64_t l = uatomic_load(&p->l_ns, CMM_RELAXED);

	if (l < CDS_FAIR_MUTEX_BW_L_MIN_NS)
		l = CDS_FAIR_MUTEX_BW_L_MIN_NS;
	if (l > CDS_FAIR_MUTEX_BW_L_MAX_NS)
		l = CDS_FAIR_MUTEX_BW_L_MAX_NS;
	return l;
}

/*
 * Spin budget of a waiter @pos hand-offs from the lock: 2 x L of slack
 * (break-even with a park and a wake) beyond its expected wait pos x P,
 * the latter counted only for holds short enough to be worth spinning.
 */
static inline
uint64_t __cds_fair_mutex_bw_budget(struct __cds_fair_mutex_bw_pol *p,
		unsigned int pos)
{
	uint64_t l = __cds_fair_mutex_bw_l(p), per, b = 2 * l;

	per = uatomic_load(&p->p_ns, CMM_RELAXED);
	if (per && per <= CDS_FAIR_MUTEX_BW_SPIN_HOLD_L * l)
		b += (uint64_t) (pos ? pos : 1) * per;
	return b;
}

static inline
uint64_t __cds_fair_mutex_bw_starve_ns(struct __cds_fair_mutex_bw_pol *p,
		unsigned int q)
{
	uint64_t x = CDS_FAIR_MUTEX_BW_STARVE_C * (uint64_t) q *
		uatomic_load(&p->p_ns, CMM_RELAXED);

	return x > CDS_FAIR_MUTEX_BW_STARVE_MIN_NS ? x : CDS_FAIR_MUTEX_BW_STARVE_MIN_NS;
}

static inline
uint64_t __cds_fair_mutex_bw_promo_ns(struct __cds_fair_mutex_bw_pol *p,
		unsigned int q)
{
	return CDS_FAIR_MUTEX_BW_PROMO_C * (uint64_t) q *
		uatomic_load(&p->p_ns, CMM_RELAXED);
}

/* By a releaser which leaves the lock free while waiters sleep. */
static inline
void __cds_fair_mutex_bw_left_free(struct __cds_fair_mutex_bw_pol *p, uint64_t now)
{
	uatomic_store(&p->free_ns, now, CMM_RELAXED);
}

/* By the next owner: grow when the lock idled while waiters slept. */
static inline
void __cds_fair_mutex_bw_taken(struct __cds_fair_mutex_bw_pol *p, uint64_t now)
{
	uint64_t f = uatomic_load(&p->free_ns, CMM_RELAXED);

	if (!f)
		return;
	uatomic_store(&p->free_ns, 0, CMM_RELAXED);
	if (now > f && now - f > CDS_FAIR_MUTEX_BW_IDLE_NS)
		__cds_fair_mutex_bw_grow(p, now);
}



/*
 * OFFER_NS: how long a releaser waits for its offer to be accepted
 * before it takes it back.  An accept is about two cache-line transfers
 * (0.2-0.4 us in one L3, about 1 us across sockets).
 * DRAIN_MAX: requests served at the start of one QLOCK section.
 */
#ifndef CDS_FAIR_MUTEX_BW_OFFER_NS
#define CDS_FAIR_MUTEX_BW_OFFER_NS		2000
#endif
#ifndef CDS_FAIR_MUTEX_BW_DRAIN_MAX
#define CDS_FAIR_MUTEX_BW_DRAIN_MAX	4
#endif

enum {
	CDS_FAIR_MUTEX_BW_LOCKED	= 1,
	CDS_FAIR_MUTEX_BW_QLOCK	= 2,
	CDS_FAIR_MUTEX_BW_WAITERS	= 4,
	CDS_FAIR_MUTEX_BW_RESERVED	= 8,
	CDS_FAIR_MUTEX_BW_ARRIVALS	= 16,
	/*
	 * Set by the lock owner, with a compare-and-swap, while QLOCK is
	 * set: it sleeps on the word.  Cleared by the release of QLOCK,
	 * whose holder then wakes the owner (__cds_fair_mutex_bw_qunlock()).
	 */
	CDS_FAIR_MUTEX_BW_QWAIT	= 32,
};

enum __cds_fair_mutex_bw_state {
	CDS_FAIR_MUTEX_BW_IDLE	= 0,
	CDS_FAIR_MUTEX_BW_RUN	= 1,
	CDS_FAIR_MUTEX_BW_SLEEP	= 2,
	CDS_FAIR_MUTEX_BW_PROMOTED	= 3,
	CDS_FAIR_MUTEX_BW_OFFERED	= 4,
	CDS_FAIR_MUTEX_BW_GRANTED	= 5,
	CDS_FAIR_MUTEX_BW_RETRACTED = 6,
	CDS_FAIR_MUTEX_BW_ARRIVING	= 7,	/* in the request queue, running */
	CDS_FAIR_MUTEX_BW_ARR_SLEEP = 8,	/* in the request queue, asleep */
};
/* What a waiter asks of a QLOCK holder through the request queue. */
enum __cds_fair_mutex_bw_req {
	CDS_FAIR_MUTEX_BW_REQ_NONE	= 0,	/* not queued, or served */
	CDS_FAIR_MUTEX_BW_REQ_ARRIVE = 1,	/* place me in RUN or SLEEP */
	CDS_FAIR_MUTEX_BW_REQ_WOKEN = 2,	/* promoted and awake: join RUN */
	CDS_FAIR_MUTEX_BW_REQ_REJOIN = 3,	/* retracted: join RUN again */
	CDS_FAIR_MUTEX_BW_REQ_PARK	= 4,	/* budget spent: RUN -> SLEEP */
	/*
	 * Flag, set by the poster with a compare-and-swap on its pending
	 * request: it sleeps on the futex of node->req.  The server which
	 * reads the flag in its final exchange owes a wake.  Never set on
	 * an ARRIVE: an arrival sleeps on node->state (ARR_SLEEP).
	 */
	CDS_FAIR_MUTEX_BW_REQ_WAIT	= 8,
};

#define CDS_FAIR_MUTEX_BW_F_STARVED	1

struct __cds_fair_mutex_bw_node;

struct __cds_fair_mutex_bw {
	uint32_t attr;			/* see struct cds_fair_mutex */
	int32_t word;
	/* Under QLOCK. */
	unsigned int run_len, sleep_len, inflight;
	unsigned int retracted;			/* retracted, not yet back */
	struct cds_list_head run, sleep;
	struct __cds_fair_mutex_bw_node *reserved;	/* RESERVED is set */
	struct __cds_fair_mutex_bw_node *starved;	/* the one starved waiter */
	int starve_mode;			/* last starved one served */
	/*
	 * t->starved spent its spin budget: it was parked, or its park
	 * request was dropped because an offer was open on it or had been
	 * taken back (__cds_fair_mutex_bw_serve()).  Until it takes the
	 * lock, a release does not offer past it while it is not in RUN
	 * (asleep, promoted or retracted), and reserves the lock for it
	 * (__cds_fair_mutex_bw_starved_away(),
	 * __cds_fair_mutex_bw_maybe_reserve()).  A section which drops the
	 * request on a free lock reserves at once.
	 */
	int starved_parked;
	/*
	 * Posters to wake when QLOCK is released: those which this QLOCK
	 * section served and which sleep on their request.  Linked through
	 * node->wake_next, newest first.  Empty whenever QLOCK is free: each
	 * release detaches the list before it releases, and wakes after.
	 */
	struct __cds_fair_mutex_bw_node *req_wake;
	struct __cds_fair_mutex_bw_pol pol;
	/* Request queue: enqueue by anyone, dequeue under QLOCK. */
	struct __cds_wfcq_head aq_head;
	struct cds_wfcq_tail aq_tail __attribute__((aligned(CAA_CACHE_LINE_SIZE)));
	unsigned int arriving;		/* atomic: requests counted, not yet served */
	/*
	 * Atomic: the ARRIVE requests among them.  The other requests come
	 * from waiters which run_len, inflight or t->retracted count already.
	 * The queue length Q of the age rules is the sum of those three,
	 * sleep_len and this (__cds_fair_mutex_bw_q()).
	 */
	unsigned int arrivals;
	/* Written by each new owner, read by spinners (a hint). */
	int owner_cpu __attribute__((aligned(CAA_CACHE_LINE_SIZE)));
};

/* node->wake_pinned */
enum {
	CDS_FAIR_MUTEX_BW_WPIN		= 1,	/* a wake list may hold the node */
	CDS_FAIR_MUTEX_BW_WPIN_WAIT	= 2,	/* the owner sleeps until the drop */
};

/*
 * node->pinned is a count of pins, plus this flag: the owner sleeps in
 * unlock() until the count is 0 (__cds_fair_mutex_bw_pins_wait()).
 */
#define CDS_FAIR_MUTEX_BW_PIN_WAIT	(1 << 30)

struct __cds_fair_mutex_bw_node {
	struct cds_list_head list;	/* in RUN or SLEEP, under QLOCK */
	struct cds_wfcq_node qnode;	/* in the request queue */
	/*
	 * The request, written by the owner before the enqueue; also a futex
	 * word.  The server stores REQ_NONE when it is done: for an arrival
	 * before the state store which releases it, for the others with an
	 * exchange, as its last access to the request.  When that exchange
	 * returns REQ_WAIT the server owes a wake: it links the node in
	 * t->req_wake, and once it has released QLOCK it wakes this futex
	 * and drops the wake pin which the poster took for it
	 * (wake_pinned; __cds_fair_mutex_bw_req_wait(),
	 * __cds_fair_mutex_bw_req_wakes()).
	 */
	int32_t req;
	int32_t state;			/* futex word */
	/*
	 * A count of pins, and a futex word.  A waker or an offerer may
	 * touch us while it holds a pin.  A pin is taken under QLOCK by a
	 * promoter and by an offerer.  The node's owner also takes one
	 * before it sleeps on wake_pinned
	 * (__cds_fair_mutex_bw_wake_pin_wait()).  That pin keeps the node
	 * alive for the second wake of the server which holds the wake pin.
	 * unlock() does not return while the count is not 0: it sets
	 * PIN_WAIT and sleeps on this word.  The drop which brings the count
	 * to 0 wakes it (__cds_fair_mutex_bw_unpin()).  The count says
	 * nothing about wake_next, so it does not keep the owner from
	 * sleeping on a request: its holder may be off its CPU for long.
	 */
	int32_t pinned;
	/*
	 * The pin of the wake lists; also a futex word.  WPIN is set by the
	 * node's owner before it sets REQ_WAIT, on behalf of the server which
	 * will read that flag.  That server may link the node in its list
	 * (wake_next), and clears the word after its wake.  When our own
	 * compare-and-swap on the request fails, nobody saw the flag and we
	 * clear WPIN ourselves.  While the word is not 0 the owner sets no
	 * REQ_WAIT, and unlock() does not return.  WPIN_WAIT: the owner
	 * sleeps on this word until the server clears it.
	 *
	 * This is not node->pinned on purpose.  Only a wake list uses
	 * wake_next, so only this pin has to keep a poster from REQ_WAIT.
	 * With one count for both, a poster would poll for as long as a
	 * promoter or an offerer holds its pin.
	 */
	int32_t wake_pinned;
	uint32_t flags;
	uint32_t pos;			/* RUN position at join */
	uint32_t retracted;		/* counted in t->retracted, under QLOCK */
	/*
	 * Owner only.  Set at every post; cleared in spin() by a load of the
	 * word with QLOCK clear.  While set, no park request is posted.
	 */
	uint32_t park_hold;
	/*
	 * The next poster to wake (t->req_wake).  Written under QLOCK by the
	 * server which read REQ_WAIT, read by that same thread after its
	 * release of QLOCK, before it drops the wake pin.  The node is in one
	 * such list at a time: its owner sets REQ_WAIT only when wake_pinned
	 * is 0, and a node in a list holds its owner's wake pin
	 * (__cds_fair_mutex_bw_req_wait()).
	 */
	struct __cds_fair_mutex_bw_node *wake_next;
	uint64_t arr_ns, wake_ns;
};

static inline
void __cds_fair_mutex_bw_init(struct __cds_fair_mutex_bw *t)
{
	t->attr = CDS_FAIR_MUTEX_BOUNDED_WAIT;
	t->word = 0;
	t->run_len = t->sleep_len = t->inflight = 0;
	t->retracted = 0;
	CDS_INIT_LIST_HEAD(&t->run);
	CDS_INIT_LIST_HEAD(&t->sleep);
	t->reserved = NULL;
	t->starved = NULL;
	t->starve_mode = 0;
	t->starved_parked = 0;
	t->req_wake = NULL;
	__cds_wfcq_init(&t->aq_head, &t->aq_tail);
	t->arriving = 0;
	t->arrivals = 0;
	__cds_fair_mutex_bw_pol_init(&t->pol);
	/* The first clamp refresh is due at once, at the first refresh point. */
	t->pol.clamp_due = 1;
	t->owner_cpu = -1;
}

/* Insert @w in @head, ordered by arrival time, from the tail. */
static inline
void __cds_fair_mutex_bw_insert(struct cds_list_head *head,
		struct __cds_fair_mutex_bw_node *w)
{
	struct cds_list_head *pos = head->prev;

	while (pos != head && cds_list_entry(pos, struct __cds_fair_mutex_bw_node,
				list)->arr_ns > w->arr_ns)
		pos = pos->prev;
	cds_list_add(&w->list, pos);
}

/* Under QLOCK: @w, if it was retracted and counted, is a waiter no more. */
static inline
void __cds_fair_mutex_bw_unretract(struct __cds_fair_mutex_bw *t,
		struct __cds_fair_mutex_bw_node *w)
{
	if (w->retracted) {
		w->retracted = 0;
		t->retracted--;
	}
}

static inline
void __cds_fair_mutex_bw_join_run(struct __cds_fair_mutex_bw *t,
		struct __cds_fair_mutex_bw_node *w)
{
	__cds_fair_mutex_bw_unretract(t, w);
	__cds_fair_mutex_bw_insert(&t->run, w);
	t->run_len++;
	w->pos = t->run_len;
	uatomic_store(&w->state, CDS_FAIR_MUTEX_BW_RUN, CMM_RELAXED);
}

/*
 * Under QLOCK (so LOCKED is stable): may @w take the lock now?  With
 * @freeing the caller is about to leave the lock free: LOCKED counts as
 * clear.  (It is still set in the word when the caller is the owner; its
 * last compare-and-swap clears it.)
 */
static inline
bool __cds_fair_mutex_bw_free_for(struct __cds_fair_mutex_bw *t,
		struct __cds_fair_mutex_bw_node *w, bool freeing)
{
	return (freeing || !(uatomic_load(&t->word, CMM_RELAXED) &
			CDS_FAIR_MUTEX_BW_LOCKED)) &&
		(!t->reserved || t->reserved == w);
}

/*
 * Under QLOCK: the queue length Q of the age rules.  Every waiter the lock
 * knows: in RUN, in SLEEP, promoted and not yet in RUN, retracted and not
 * yet back in RUN, and the arrivals still in the request queue.  The
 * other requests in the queue come from waiters counted here already.
 * t->arrivals counts an arrival from its post, a little before
 * its request can be dequeued; t->retracted misses a
 * retracted waiter until its releaser's QLOCK section counted it.
 */
static inline
unsigned int __cds_fair_mutex_bw_q(struct __cds_fair_mutex_bw *t)
{
	return t->run_len + t->sleep_len + t->inflight + t->retracted +
		uatomic_load(&t->arrivals, CMM_RELAXED);
}

/*
 * Under QLOCK: the head of the request queue when it is an arrival, else
 * NULL.  This is the oldest request, and the only one we can read without
 * a dequeue.  When its enqueuer has not linked it yet (WOULDBLOCK),
 * nothing is known.  A queued node is alive: its owner waits in lock().
 *
 * Only the head is seen.  The queue is in posting order, not in age
 * order, so an older arrival can be deeper.  It is seen when the A
 * requests ahead of it are served.  A section under a held lock serves
 * DRAIN_MAX of them, and there is at least one such section per hand-off
 * period P (the owner's unlock), so the age rules see that arrival at
 * most ceil(A / DRAIN_MAX) x P late.  A release which leaves the lock
 * free serves the whole queue.
 */
static inline
struct __cds_fair_mutex_bw_node *__cds_fair_mutex_bw_queued_arrival(
		struct __cds_fair_mutex_bw *t)
{
	struct __cds_fair_mutex_bw_node *a;
	struct cds_wfcq_node *qn;

	if (!uatomic_load(&t->arriving, CMM_RELAXED))
		return NULL;
	qn = __cds_wfcq_first_nonblocking(&t->aq_head, &t->aq_tail);
	if (!qn || qn == CDS_WFCQ_WOULDBLOCK)
		return NULL;
	a = caa_container_of(qn, struct __cds_fair_mutex_bw_node, qnode);
	/* Atomic load: a poster may set REQ_WAIT now.  An ARRIVE never has it. */
	return uatomic_load(&a->req, CMM_RELAXED) == CDS_FAIR_MUTEX_BW_REQ_ARRIVE ?
		a : NULL;
}

/*
 * Under QLOCK: is the oldest waiter which does not run older than its
 * fair share?  The oldest is the SLEEP head, or the arrival at the head
 * of the request queue.
 */
static inline
bool __cds_fair_mutex_bw_overdue(struct __cds_fair_mutex_bw *t, uint64_t now)
{
	struct __cds_fair_mutex_bw_node *a = __cds_fair_mutex_bw_queued_arrival(t);
	uint64_t old = UINT64_MAX;

	if (t->sleep_len)
		old = cds_list_entry(t->sleep.next, struct __cds_fair_mutex_bw_node,
				list)->arr_ns;
	if (a && a->arr_ns < old)
		old = a->arr_ns;
	return now > old && now - old >
		__cds_fair_mutex_bw_promo_ns(&t->pol, __cds_fair_mutex_bw_q(t));
}

/*
 * Under QLOCK: do what the dequeued request of @a asks.  Constant time,
 * except for the ordered insert in RUN or SLEEP
 * (__cds_fair_mutex_bw_insert()): it walks the list from its tail, so a
 * QLOCK section grows with the number of waiters.
 *
 * An arrival which runs (ARRIVING) is placed as lock_slow() would place
 * itself.  An arrival which sleeps (ARR_SLEEP) goes to SLEEP: it stays in
 * its futex wait, and a promotion wakes it as any sleeper, so no wake is
 * owed here.
 *
 * A park is refused when the lock is free for @a.  Under a section which
 * does not leave the lock free this is policy, not safety: without it @a
 * would sleep and be woken at once, for nothing.  What makes a parked
 * waiter safe next to a free lock is the promotion in the release which
 * leaves the lock free (__cds_fair_mutex_bw_qunlock_free()).
 * We cannot give @a the lock here (it may be off-CPU); @a finds itself
 * still in RUN and looks at the word.  A park is also dropped when @a was
 * offered the lock or retracted meanwhile.
 *
 * A dropped park of the starved waiter.  That waiter did not accept the
 * offer because it waited for this request, and it does not accept while
 * it sleeps on it.  Its spin budget is spent all the same.  Without a
 * record here no rule would look at it: it is not parked, its age may be
 * under RESERVE_NS, and the releaser which took the offer back would
 * leave the lock free for any newcomer.  So we set t->starved_parked, as
 * a park does.  Any section may be the one which drops the request, so
 * the record alone is not enough:
 *   - Under a held lock, the owner's release comes next.  It makes no
 *     offer past @a while @a is retracted, and reserves the lock for it
 *     (__cds_fair_mutex_bw_starved_away(),
 *     __cds_fair_mutex_bw_maybe_reserve()).
 *   - On a free lock (or with @freeing) no release is bound to come
 *     before the next take.  The section itself could be that take: a
 *     newcomer serves the queue first, then looks at the lock.  So we
 *     reserve the lock for @a here, and __cds_fair_mutex_bw_may_take()
 *     reads t->reserved, not the bit of the word which the section
 *     started from.  @a is retracted then (an offer is open only under a
 *     held lock).  It is counted in t->retracted, it runs or we owe it
 *     the wake of this request, and it takes the reserved lock when it
 *     asks to re-join.  Nobody has to be promoted for it.
 * A park which is refused (@a is in RUN and the lock is free for it)
 * leaves no record: @a is told to look at the free lock.
 *
 * @freeing: the caller is the release which leaves the lock free.  It
 * refuses a park as if LOCKED were clear, also when it is the owner and
 * LOCKED is still set.  This one is safety: that release promotes one
 * sleeper only, so a waiter it parked after that promotion would sleep
 * next to a free lock.
 *
 * Two rules stand against that park: this refusal, and the rule of
 * node->park_hold (no park request right after a served request).  Both
 * are kept, and each does what the other cannot:
 *   - The refusal is what safety rests on.  park_hold stops most such
 *     requests, but not a patience post (__cds_fair_mutex_bw_spin()):
 *     with park_hold alone, a waiter promoted by the release posts its
 *     park after its patience, that release parks it and leaves the
 *     lock free, and nobody wakes it.
 *   - park_hold is what bounds most turns of that release: two
 *     requests per thread and holder, plus the patience posts, which
 *     the clock bounds (see __cds_fair_mutex_bw_qunlock_free()).  With
 *     the refusal alone a refused waiter posts its park again at once,
 *     and the release turns for as long as it does.
 *
 * A served node is in RUN or SLEEP, in flight or retracted before QLOCK is
 * released, as if its owner had done the work in its own section.
 *
 * The wake.  A poster other than an arrival may sleep on node->req.  It
 * says so with REQ_WAIT, and we read the flag in the exchange which ends
 * the request.  Flag set: we owe the poster a wake.  We make no futex
 * call under QLOCK: we link the node in t->req_wake (O(1)), and the
 * release of this QLOCK section wakes it right after it released
 * (__cds_fair_mutex_bw_req_wakes()).  So when a release leaves the lock free
 * with this waiter in RUN, the waiter may still be asleep for a moment,
 * with its wake owed by a thread which runs and does nothing else first.
 * The release may count it as active, as it counts a promoted sleeper
 * whose wake the promoter owes.
 * Flag clear: the poster is polling, or its compare-and-swap comes after
 * our exchange and fails.  The node stays valid until the wake: the
 * poster took the wake pin before it set the flag, and the waker drops
 * that pin after the wake.
 */
static inline
void __cds_fair_mutex_bw_serve(struct __cds_fair_mutex_bw *t,
		struct __cds_fair_mutex_bw_node *a, uint64_t now, bool freeing)
{
	/* The poster may set REQ_WAIT at any time: mask it. */
	switch (uatomic_load(&a->req, CMM_RELAXED) & ~CDS_FAIR_MUTEX_BW_REQ_WAIT) {
	case CDS_FAIR_MUTEX_BW_REQ_ARRIVE:
		/* The state store is what the arrival waits for: req first. */
		uatomic_store(&a->req, CDS_FAIR_MUTEX_BW_REQ_NONE, CMM_RELAXED);
		uatomic_dec(&t->arrivals);
		/*
		 * The compare-and-swap to RUN releases the arrival, which
		 * reads pos at once (__cds_fair_mutex_bw_spin()): write pos
		 * before it.  run_len is stable under QLOCK.  When the
		 * compare-and-swap fails the arrival goes to SLEEP, where pos
		 * is not read until __cds_fair_mutex_bw_join_run() writes it.
		 */
		a->pos = t->run_len + 1;
		if (t->run_len < (unsigned int) __cds_fair_mutex_bw_r(&t->pol) &&
				!__cds_fair_mutex_bw_overdue(t, now) &&
				uatomic_cmpxchg(&a->state, CDS_FAIR_MUTEX_BW_ARRIVING,
					CDS_FAIR_MUTEX_BW_RUN) ==
				CDS_FAIR_MUTEX_BW_ARRIVING) {
			__cds_fair_mutex_bw_insert(&t->run, a);
			t->run_len++;
		} else {
			__cds_fair_mutex_bw_insert(&t->sleep, a);
			t->sleep_len++;
			/* From ARRIVING or ARR_SLEEP: the arrival's own CAS loses. */
			(void) uatomic_xchg(&a->state, CDS_FAIR_MUTEX_BW_SLEEP);
		}
		return;
	case CDS_FAIR_MUTEX_BW_REQ_WOKEN:
		/* PROMOTED until here: counted in flight until it is in RUN. */
		t->inflight--;
		__cds_fair_mutex_bw_join_run(t, a);
		break;
	case CDS_FAIR_MUTEX_BW_REQ_REJOIN:
		/* RETRACTED until here: only its owner's request changes that. */
		__cds_fair_mutex_bw_join_run(t, a);
		break;
	case CDS_FAIR_MUTEX_BW_REQ_PARK:
		/* RUN is stable under QLOCK: an offer is made under QLOCK. */
		if (uatomic_load(&a->state, CMM_RELAXED) == CDS_FAIR_MUTEX_BW_RUN &&
				!__cds_fair_mutex_bw_free_for(t, a, freeing)) {
			cds_list_del(&a->list);
			t->run_len--;
			__cds_fair_mutex_bw_insert(&t->sleep, a);
			t->sleep_len++;
			if (t->starved == a)
				t->starved_parked = 1;
			uatomic_store(&a->state, CDS_FAIR_MUTEX_BW_SLEEP, CMM_RELAXED);
		} else {
			bool run = uatomic_load(&a->state, CMM_RELAXED) ==
				CDS_FAIR_MUTEX_BW_RUN;

			if (t->starved == a) {
				if (run)
					__CDS_FM_STAT(t, starved_park_refused);
				else
					__CDS_FM_STAT(t, starved_park_dropped);
			}
			/*
			 * Dropped (OFFERED or RETRACTED): the starved waiter
			 * spent its budget all the same.  See above.
			 */
			if (!run && t->starved == a) {
				t->starved_parked = 1;
				if (!t->reserved &&
						__cds_fair_mutex_bw_free_for(t, a,
							freeing)) {
					t->reserved = a;
					__CDS_FM_STAT(t, reserve);
					__CDS_FM_STAT(t, reserve_drop);
				}
			}
			if (freeing) {
				if (run)
					__CDS_FM_STAT(t, free_park_refused);
				else
					__CDS_FM_STAT(t, free_park_dropped);
			}
		}
		break;
	default:
		abort();
	}
	/*
	 * The poster goes on from here: our last access to the request.  An
	 * exchange, not a store: it reads REQ_WAIT and ends the request in
	 * one step, so the poster's compare-and-swap either came first (we
	 * see the flag) or fails.  Then the link, the wake and the pin drop
	 * touch the node only through the poster's pin.  The node is in no
	 * other list of this kind: see node->wake_next.
	 */
	if (uatomic_xchg(&a->req, CDS_FAIR_MUTEX_BW_REQ_NONE) &
			CDS_FAIR_MUTEX_BW_REQ_WAIT) {
		a->wake_next = t->req_wake;
		t->req_wake = a;
		__CDS_FM_STAT(t, req_wake);
	}
}

/*
 * Under QLOCK: serve at most @max queued requests, oldest first.  Return
 * the number served.  Each one is one __cds_fair_mutex_bw_serve().
 *
 * QLOCK is the mutual exclusion which the dequeue needs.  The dequeue is
 * the nonblocking one: when an enqueuer was preempted between its two
 * stores, we stop and leave its node, and those behind it, for a later
 * section.  That enqueuer has not set ARRIVALS yet.  The converse holds
 * through the release order of that OR, not through program order alone:
 * once a holder's clear has read an enqueuer's OR, that enqueuer's link
 * is visible to the holder (__cds_fair_mutex_bw_post()).
 *
 * @freeing: see __cds_fair_mutex_bw_serve().
 */
static inline
unsigned int __cds_fair_mutex_bw_drain(struct __cds_fair_mutex_bw *t, uint64_t now,
		unsigned int max, bool freeing)
{
	struct cds_wfcq_node *qn;
	unsigned int nr = 0;

	while (nr < max && uatomic_load(&t->arriving, CMM_RELAXED)) {
		qn = __cds_wfcq_dequeue_nonblocking(&t->aq_head, &t->aq_tail);
		if (!qn || qn == CDS_WFCQ_WOULDBLOCK)
			break;
		uatomic_dec(&t->arriving);
		nr++;
		__cds_fair_mutex_bw_serve(t, caa_container_of(qn,
			struct __cds_fair_mutex_bw_node, qnode), now, freeing);
	}
	return nr;
}

/*
 * One attempt to take QLOCK from the word value @v (QLOCK clear).  On
 * success, start the section by serving a bounded batch of requests.
 */
static inline
bool __cds_fair_mutex_bw_qtrylock_nr(struct __cds_fair_mutex_bw *t, int32_t v,
		unsigned int *nr)
{
	*nr = 0;
	if (uatomic_cmpxchg(&t->word, v, v | CDS_FAIR_MUTEX_BW_QLOCK) != v)
		return false;
	if (uatomic_load(&t->arriving, CMM_RELAXED))
		*nr = __cds_fair_mutex_bw_drain(t, __cds_fair_mutex_bw_now(),
			CDS_FAIR_MUTEX_BW_DRAIN_MAX, false);
	return true;
}

static inline
bool __cds_fair_mutex_bw_qtrylock(struct __cds_fair_mutex_bw *t, int32_t v)
{
	unsigned int nr;

	return __cds_fair_mutex_bw_qtrylock_nr(t, v, &nr);
}

/*
 * The lock owner waited QSPIN_NS for QLOCK: sleep on the lock word until
 * the holder releases QLOCK.  We set QWAIT with a compare-and-swap on a
 * word which has QLOCK, and FUTEX_WAIT compares the word with the flagged
 * value.  The holder releases QLOCK with a compare-and-swap or an
 * exchange of the whole word (__cds_fair_mutex_bw_qunlock()).  So it
 * reads the flag in the step which clears it, and then calls FUTEX_WAKE.
 * No wake is lost: litmus test SB+qwait+futex.  A release which stores
 * the word would lose it: +store.  A poster's OR of ARRIVALS only makes
 * FUTEX_WAIT return at once; the caller looks again.  Only the lock owner
 * sleeps here, so one wake is enough.
 */
static inline
void __cds_fair_mutex_bw_qlock_sleep(struct __cds_fair_mutex_bw *t)
{
	int32_t v = uatomic_load(&t->word, CMM_RELAXED);

	if (!(v & CDS_FAIR_MUTEX_BW_QLOCK))
		return;
	if (!(v & CDS_FAIR_MUTEX_BW_QWAIT)) {
		if (uatomic_cmpxchg(&t->word, v, v | CDS_FAIR_MUTEX_BW_QWAIT) != v)
			return;
		v |= CDS_FAIR_MUTEX_BW_QWAIT;
	}
	__CDS_FM_STAT(t, qlock_sleep);
	if (futex_noasync(&t->word, CDS_FAIR_MUTEX_FUTEX_WAIT, v,
			NULL, NULL, 0) &&
			errno != EAGAIN && errno != EINTR)
		abort();
}

/*
 * Take QLOCK, waiting for it.  For the lock owner only.  The owner does
 * not starve here: while LOCKED is set nothing is promoted or offered, so
 * every other thread makes a bounded number of attempts on QLOCK (it
 * arrives, joins RUN, parks) and then sleeps or waits for the owner.  A
 * waiting poster takes QLOCK again under LOCKED only while each of its
 * sections serves a request (see __cds_fair_mutex_bw_request()), and the
 * requests posted under one hold are bounded as well.
 *
 * We poll for QSPIN_NS, then sleep until the holder releases QLOCK
 * (__cds_fair_mutex_bw_qlock_sleep()).  When another thread takes QLOCK
 * before we run again, we sleep again at our next clock read.
 * Return the word without QLOCK.
 */
static inline
int32_t __cds_fair_mutex_bw_qlock(struct __cds_fair_mutex_bw *t)
{
	uint64_t t0 = 0;
	unsigned int i = 0;
	int32_t v;

	for (;;) {
		v = uatomic_load(&t->word, CMM_RELAXED);
		if (!(v & CDS_FAIR_MUTEX_BW_QLOCK) &&
				__cds_fair_mutex_bw_qtrylock(t, v))
			return v;
		if (!(++i % CDS_FAIR_MUTEX_BW_POLL_CLOCK)) {
			uint64_t n = __cds_fair_mutex_bw_now();

			if (!t0)
				t0 = n;
			else if (n - t0 > CDS_FAIR_MUTEX_BW_QSPIN_NS)
				__cds_fair_mutex_bw_qlock_sleep(t);
		}
		caa_cpu_relax();
	}
}

/* Under QLOCK: the word to store at the release, without ARRIVALS. */
static inline
int32_t __cds_fair_mutex_bw_bits(struct __cds_fair_mutex_bw *t, bool locked)
{
	int32_t v = locked ? CDS_FAIR_MUTEX_BW_LOCKED : 0;

	if (t->run_len || t->sleep_len || t->inflight || t->retracted)
		v |= CDS_FAIR_MUTEX_BW_WAITERS;
	if (t->reserved)
		v |= CDS_FAIR_MUTEX_BW_RESERVED;
	return v;
}

/*
 * Under QLOCK: clear ARRIVALS and return the word, which from now on only a
 * poster can change, by setting ARRIVALS again.  An arrival counts
 * itself and enqueues before it sets the bit, and sets it with release
 * order.  The AND below is sequentially consistent, so it has the acquire
 * half: when it clears a bit, the count and the link of the arrival which
 * set it are visible to us.  So after this clear, either t->arriving shows
 * the arrival, or its OR is still to come and makes a compare-and-swap
 * from the returned value fail.  Both halves are needed: a relaxed AND,
 * or a read of t->arriving before the clear, can miss the count (litmus
 * tests FM-A+post+qunlock+fix+relaxed-clear and
 * FM-A+post+qunlock+fix+read-before-clear).
 */
static inline
int32_t __cds_fair_mutex_bw_arr_clear(struct __cds_fair_mutex_bw *t)
{
	int32_t cur = uatomic_load(&t->word, CMM_RELAXED);

	if (cur & CDS_FAIR_MUTEX_BW_ARRIVALS) {
		uatomic_and(&t->word, ~CDS_FAIR_MUTEX_BW_ARRIVALS);
		cur &= ~CDS_FAIR_MUTEX_BW_ARRIVALS;
	}
	return cur;
}

/*
 * Drop a pin of @p.  The owner of @p may sleep on this word in unlock()
 * (__cds_fair_mutex_bw_pins_wait()).  The add which brings the count to
 * 0 also reads PIN_WAIT, in the same step, and then we wake the owner.
 * No wake is lost: litmus test SB+pinwait+futex; with a load of the flag
 * before the add, +load-add.  That test needs the flag read in the same
 * step, not a full order.  The add needs release order: the acquire loads
 * of unlock() pair with it (litmus test FM-A+two-pinners).  It is
 * sequentially consistent, which is more than that.
 *
 * The drop is our last access to the memory of @p.  FUTEX_WAKE must come
 * after it: a wake before the drop is lost if the owner looks again and
 * sleeps again.  So the call may name a node which its owner has reused
 * or freed.  This happens when the owner was not asleep yet: it saw the
 * count at 0 and returned from unlock().  The call reads and writes
 * nothing at that address (a private futex is keyed by its address).  At
 * worst it wakes a thread which sleeps on a futex at that same address.
 * Every futex wait has to tolerate a spurious wake-up (futex(2)).
 */
static inline
void __cds_fair_mutex_bw_unpin(struct __cds_fair_mutex_bw_node *p)
{
	if (uatomic_add_return(&p->pinned, -1) == CDS_FAIR_MUTEX_BW_PIN_WAIT)
		(void) futex_noasync(&p->pinned, CDS_FAIR_MUTEX_FUTEX_WAKE, 1,
				NULL, NULL, 0);
}

/*
 * QLOCK released: wake the posters which our section served and which
 * sleep on their request.  @a is the list we detached from t->req_wake
 * under QLOCK.  We do not touch the lock here, only the nodes.
 *
 * Each node is alive through the wake pin its owner took for us.  The
 * owner may have gone on already (the exchange of
 * __cds_fair_mutex_bw_serve() released it, and a FUTEX_WAIT which comes
 * after that exchange returns at once): its unlock() does not return
 * while the wake pin is set.  So the order for each node is: read the
 * link, wake, drop the wake pin.  After the drop the node is not ours any
 * more.  Litmus test WPIN+deferred; a read of the link after the drop
 * sees a reused node (its variant +link-after-unpin), and so does an
 * unlock() which waits for node->pinned only (+pinned-wait).
 *
 * The drop is an exchange, which reads WPIN_WAIT.  Flag set: the owner
 * posted its next request and sleeps on node->wake_pinned until our drop
 * (__cds_fair_mutex_bw_wake_pin_wait()).  We owe it a second wake, on
 * that word, after the drop.  The node is alive for that call too: the
 * owner took node->pinned for us before it set the flag, and we drop it
 * last.  Litmus tests WPIN+wait+futex (no wake is lost) and
 * WPIN+wait+life (the second pin; without it, +nopin).
 *
 * At most one wake per request which the section served: DRAIN_MAX for
 * a section which keeps LOCKED and serves the start batch only, and one
 * per turn of the loop of __cds_fair_mutex_bw_req_section() or
 * __cds_fair_mutex_bw_qunlock_free() else.
 */
static inline
void __cds_fair_mutex_bw_req_wakes(struct __cds_fair_mutex_bw_node *a)
{
	struct __cds_fair_mutex_bw_node *next;

	for (; a; a = next) {
		next = a->wake_next;
		(void) futex_noasync(&a->req, CDS_FAIR_MUTEX_FUTEX_WAKE, 1,
				NULL, NULL, 0);
		if (uatomic_xchg(&a->wake_pinned, 0) &
				CDS_FAIR_MUTEX_BW_WPIN_WAIT) {
			(void) futex_noasync(&a->wake_pinned,
					CDS_FAIR_MUTEX_FUTEX_WAKE, 1,
					NULL, NULL, 0);
			__cds_fair_mutex_bw_unpin(a);
		}
	}
}

/*
 * Release QLOCK and keep (or set) LOCKED.  The owner is sure to take
 * QLOCK again when requests are left: ARRIVALS makes its fast unlock
 * fail.  ARRIVALS is cleared only when no request is counted and none
 * set the bit since __cds_fair_mutex_bw_arr_clear().  The read of the count
 * comes after that clear, which orders it after every OR the clear read
 * (release OR, acquire clear).  Return true if we woke a poster.
 *
 * QWAIT.  The lock owner may sleep on the word until we release QLOCK
 * (__cds_fair_mutex_bw_qlock_sleep()).  It may set QWAIT at any time
 * while we hold QLOCK.  So we release with a compare-and-swap or an
 * exchange, which reads the flag in the step which clears it.  A
 * compare-and-swap which fails on QWAIT alone is tried once more.  If we
 * read the flag, we wake the owner after the release.
 *
 * After the release we do not read or write the lock.  The wakes of the
 * posters touch pinned nodes only.  The wake of the owner names the
 * address of the word and reads nothing there.  That address may be
 * stale.  When we are the offerer (__cds_fair_mutex_bw_unlock()), the
 * starved waiter may accept before our release and then wait for QLOCK
 * as the new owner.  It may see QLOCK clear before our wake, run on,
 * unlock and destroy the lock.  Our FUTEX_WAKE then has the effect
 * described at __cds_fair_mutex_bw_unpin().
 */
static inline
bool __cds_fair_mutex_bw_qunlock(struct __cds_fair_mutex_bw *t, bool locked)
{
	int32_t cur = __cds_fair_mutex_bw_arr_clear(t);
	int32_t v = __cds_fair_mutex_bw_bits(t, locked);
	/* The posters we owe a wake: detached under QLOCK. */
	struct __cds_fair_mutex_bw_node *rw = t->req_wake;
	int32_t old;
	bool woke;

	urcu_posix_assert(locked);
	t->req_wake = NULL;
	for (;;) {
		if (!uatomic_load(&t->arriving, CMM_RELAXED)) {
			old = uatomic_cmpxchg(&t->word, cur, v);
			if (old == cur)
				break;
			if (!(old & CDS_FAIR_MUTEX_BW_ARRIVALS)) {
				/* Only QWAIT was set since the clear. */
				cur = old;
				continue;
			}
		}
		/*
		 * ARRIVALS stays: once it is set, only QWAIT can still
		 * change under QLOCK, and the exchange reads it.
		 */
		old = uatomic_xchg(&t->word, v | CDS_FAIR_MUTEX_BW_ARRIVALS);
		break;
	}
	woke = rw != NULL;	/* before the wakes: then rw may be freed */
	if (old & CDS_FAIR_MUTEX_BW_QWAIT)
		(void) futex_noasync(&t->word, CDS_FAIR_MUTEX_FUTEX_WAKE, 1,
				NULL, NULL, 0);
	__cds_fair_mutex_bw_req_wakes(rw);
	return woke;
}

/* Under QLOCK.  Return the node to wake once QLOCK is dropped, or NULL. */
static inline
struct __cds_fair_mutex_bw_node *__cds_fair_mutex_bw_promote(struct __cds_fair_mutex_bw *t,
		uint64_t now)
{
	struct __cds_fair_mutex_bw_node *h;
	unsigned int q;
	uint64_t age;
	bool starved;
	struct __cds_fair_mutex_bw_node *a;

	/*
	 * The oldest waiter may still be in the request queue.  When the
	 * arrival at its head is older than the SLEEP head, place it first
	 * (one more request): the age tests below then see it, and a
	 * starved arrival is served as a starved sleeper is.
	 */
	a = __cds_fair_mutex_bw_queued_arrival(t);
	if (a && (!t->sleep_len || a->arr_ns < cds_list_entry(t->sleep.next,
			struct __cds_fair_mutex_bw_node, list)->arr_ns))
		(void) __cds_fair_mutex_bw_drain(t, now, 1, false);
	if (!t->sleep_len)
		return NULL;
	/*
	 * The lock is reserved for a waiter which sleeps: wake that one,
	 * whatever the rules below say.  Nobody else can take the lock.  This
	 * is the starved waiter which parked; the release which reserved the
	 * lock for it calls us right after (__cds_fair_mutex_bw_unlock()).
	 * It keeps its flag and stays t->starved.
	 */
	h = t->reserved;
	if (h && uatomic_load(&h->state, CMM_RELAXED) == CDS_FAIR_MUTEX_BW_SLEEP) {
		starved = false;
		goto wake;
	}
	h = cds_list_entry(t->sleep.next, struct __cds_fair_mutex_bw_node, list);
	q = __cds_fair_mutex_bw_q(t);
	age = now > h->arr_ns ? now - h->arr_ns : 0;
	/*
	 * Starvation mode: once a starved waiter is served, the next one is
	 * starved at the floor alone (as Go's sync.Mutex), until the oldest
	 * sleeper is younger than the floor.  Long holds then hand off in
	 * age order instead of in bursts of 4 x Q x P.
	 */
	starved = !t->starved && age > (t->starve_mode ?
		CDS_FAIR_MUTEX_BW_STARVE_MIN_NS :
		__cds_fair_mutex_bw_starve_ns(&t->pol, q));
	if (!starved && age <= CDS_FAIR_MUTEX_BW_STARVE_MIN_NS)
		t->starve_mode = 0;
	if (!starved && t->run_len + t->inflight >=
			(unsigned int) __cds_fair_mutex_bw_r(&t->pol) &&
			!(t->inflight < (unsigned int) __cds_fair_mutex_bw_r(&t->pol) &&
				age > __cds_fair_mutex_bw_promo_ns(&t->pol, q)))
		return NULL;
wake:
	cds_list_del(&h->list);
	t->sleep_len--;
	t->inflight++;
	if (starved) {
		h->flags |= CDS_FAIR_MUTEX_BW_F_STARVED;
		t->starved = h;
		__CDS_FM_STAT(t, starve);
	}
	__CDS_FM_STAT(t, promo);
	uatomic_add(&h->pinned, 1);
	h->wake_ns = now;
	/*
	 * Release: the sleeper reads wake_ns and the fields set under QLOCK
	 * once it sees PROMOTED (litmus test MP+promote+sleep).
	 */
	uatomic_store(&h->state, CDS_FAIR_MUTEX_BW_PROMOTED, CMM_RELEASE);
	return h;
}

/*
 * Under QLOCK, the lock about to be left free: last-resort reservation.
 * The age of the starved waiter is tested here only, and only unlock()
 * calls this, when it is about to leave the lock free.  No timer runs:
 * under a hold longer than RESERVE_NS nothing is reserved until the
 * owner's unlock, and a starved waiter which crosses RESERVE_NS next to a
 * free lock gets no reservation before the next such unlock().
 *
 * A starved waiter which spent its spin budget (t->starved_parked: it
 * parked, or its park request was dropped) gets the reservation at once,
 * whatever its age.  It may be asleep in SLEEP: the caller promotes it
 * next (__cds_fair_mutex_bw_promote()).  When its park was dropped it is
 * retracted, and it runs or the server of that request owes it a wake.
 */
static inline
void __cds_fair_mutex_bw_maybe_reserve(struct __cds_fair_mutex_bw *t, uint64_t now)
{
	struct __cds_fair_mutex_bw_node *s = t->starved;

	if (s && !t->reserved && (t->starved_parked ||
			now - s->arr_ns > CDS_FAIR_MUTEX_BW_RESERVE_NS)) {
		t->reserved = s;
		__CDS_FM_STAT(t, reserve);
	}
}

static inline
void __cds_fair_mutex_bw_wake(struct __cds_fair_mutex_bw_node *p)
{
	if (!p)
		return;
	(void) futex_noasync(&p->state, CDS_FAIR_MUTEX_FUTEX_WAKE, 1,
			NULL, NULL, 0);
	__cds_fair_mutex_bw_unpin(p);
}

/*
 * A waiter which will attempt QLOCK again without being asked: a RUN
 * spinner looks at the free word or parks, a promoted sleeper and a
 * retracted waiter ask to join RUN.  This holds only for a waiter with
 * no request in the queue: one which posted, and saw QLOCK held, waits
 * for its request and attempts nothing.
 *
 * A waiter counted here runs, or has a wake owed by a thread which runs.
 * One which was promoted has a wake owed by its promoter.  One whose
 * request was served is polling its node, or sleeps on it with a wake
 * owed by the server: the QLOCK holder which served it wakes it right
 * after its release of QLOCK (__cds_fair_mutex_bw_req_wakes()), ours
 * included.  None sleeps on a timer, except with the compat_futex_async()
 * fallback.  (A served poster which napped on the wait ladder would have
 * nobody to wake it: the release would then skip the promotion and leave
 * the lock free with every waiter asleep.  With the compat_futex_async()
 * fallback, a served poster is in that case.  FUTEX_WAKE does nothing,
 * and the poster sees the serve at its next poll, up to about 8 ms
 * later.)
 */
static inline
bool __cds_fair_mutex_bw_active(struct __cds_fair_mutex_bw *t)
{
	return t->run_len || t->inflight || t->retracted;
}

/*
 * Release QLOCK and leave the lock free (or reserved).  @p is the node
 * the caller has to wake, or NULL.  Return the node to wake.
 *
 * QWAIT is never set here, so the compare-and-swap below does not look
 * at it.  Only the lock owner sets QWAIT, while it waits for QLOCK.
 * Either we are the owner and hold QLOCK, or we took QLOCK on a free
 * lock.  Nobody takes a lock whose QLOCK is held, so the lock then has
 * no owner.
 *
 * Nobody owns the lock, so nobody is bound to take QLOCK again, and a
 * poster which saw QLOCK held waits for us.  So we serve every request we
 * can reach before we leave.  Then, if no waiter is active and the
 * caller promoted nobody (@p is NULL), we promote a sleeper.
 *
 * When requests are counted and none can be reached, an enqueuer is
 * between its count and its OR.  If its OR comes before our
 * compare-and-swap, the compare-and-swap fails and we look again.  If it
 * comes after, the poster finds QLOCK clear and takes it.  A request
 * whose OR our clear has read is counted and linked for us: the OR has
 * release order and the clear the acquire half.  Without that order we
 * could read the bit, miss the count, and leave with ARRIVALS clear over
 * a queued request.
 *
 * Bound.  Each turn of the two loops serves one request or makes one
 * compare-and-swap.  The number of turns is not bounded by a constant:
 * each turn needs a request.  A thread has at most one request pending
 * when we take QLOCK, and posts at most two more while we hold it: after
 * a post it posts no park until it loads a word with QLOCK clear
 * (node->park_hold), we promote one sleeper at most, and we offer
 * nothing.  So a thread posts an arrival and its join after a promotion,
 * or a park and that join, or one request.  Without the patience posts
 * (below), the turns are bounded by 3 x the number of waiting threads.
 * The statistics count the turns (free_turns, free_turns_max).
 *
 * The promotion.  @p is promoted once; if that waiter could join RUN and
 * park again while we hold QLOCK, we would leave it asleep next to a free
 * lock with nobody to promote it.  We refuse that park: we serve with
 * @freeing, so LOCKED, which is still set in the word when we are the
 * owner, does not make us park anybody.  (Its join request also set its
 * park_hold, so it posts no park at once.  That alone is not enough: after
 * its budget and QSPIN_NS it posts one all the same.  The refusal alone is
 * not enough either: park_hold is what bounds our turns.  See
 * __cds_fair_mutex_bw_serve().)  A
 * park is still served here when the lock is reserved for another node:
 * that node is the starved waiter.  A park of the starved waiter itself is
 * refused here, as the lock is free for it; and when the lock was reserved
 * for it while it slept, the same section promoted it.
 * A spinner may post more than two requests under one holder, but only
 * one per QSPIN_NS of a holder which keeps QLOCK that long, once its
 * budget is spent (__cds_fair_mutex_bw_spin()).  Those turns are bounded
 * by the clock: a turn here is far shorter than QSPIN_NS.
 *
 * The posters to wake.  Each request served here may leave one node in
 * t->req_wake, so the list is bounded as the turns are.  We detach it
 * before the compare-and-swap and put it back when that fails: we still
 * hold QLOCK then, and more nodes may be added.  The wakes come after the
 * successful compare-and-swap, so after the lock went free.  A poster we
 * left in RUN may sleep until then: its wake is in flight, as the wake of
 * the sleeper we promoted is.
 *
 * The lock is not touched after the successful compare-and-swap: the
 * wakes touch pinned nodes only.
 */
static inline
struct __cds_fair_mutex_bw_node *__cds_fair_mutex_bw_qunlock_free(
		struct __cds_fair_mutex_bw *t, struct __cds_fair_mutex_bw_node *p,
		uint64_t now)
{
	struct __cds_fair_mutex_bw_node *rw;
	unsigned int turns = 0;
	int32_t cur, v;

	__CDS_FM_STAT(t, free_rel);
	for (;;) {
		cur = __cds_fair_mutex_bw_arr_clear(t);
		while (uatomic_load(&t->arriving, CMM_RELAXED) &&
				__cds_fair_mutex_bw_drain(t, now, 1, true)) {
			turns++;
			__CDS_FM_STAT(t, free_turns);
		}
		if (!p && !__cds_fair_mutex_bw_active(t))
			p = __cds_fair_mutex_bw_promote(t, now);
		v = __cds_fair_mutex_bw_bits(t, false);
		if (uatomic_load(&t->arriving, CMM_RELAXED))
			v |= CDS_FAIR_MUTEX_BW_ARRIVALS;
		/* Statistics before the release: no access to the lock after it. */
		__CDS_FM_STAT_MAX(t, free_turns_max, turns);
		rw = t->req_wake;
		t->req_wake = NULL;
		/*
		 * Nobody owns the lock, so nobody has set QWAIT, and the
		 * compare-and-swap cannot clear it unread.
		 */
		urcu_posix_assert(!(cur & CDS_FAIR_MUTEX_BW_QWAIT));
		if (uatomic_cmpxchg(&t->word, cur, v) == cur) {
			__cds_fair_mutex_bw_req_wakes(rw);
			return p;
		}
		/* A request set ARRIVALS since the clear.  QLOCK is still ours. */
		t->req_wake = rw;
		turns++;
		__CDS_FM_STAT(t, free_turns);
	}
}

static inline
void __cds_fair_mutex_bw_owned(struct __cds_fair_mutex_bw *t)
{
	uatomic_store(&t->owner_cpu, sched_getcpu(), CMM_RELAXED);
}

/*
 * Under QLOCK: return true if @w may take the lock.  @v is the word from
 * which we took QLOCK.  LOCKED does not change under QLOCK, so @v still
 * shows it.  The reservation is read in t->reserved, not in @v.  A
 * request which this section served may have reserved the lock since: a
 * dropped park of the starved waiter (__cds_fair_mutex_bw_serve()).
 */
static inline
bool __cds_fair_mutex_bw_may_take(struct __cds_fair_mutex_bw *t, int32_t v,
		struct __cds_fair_mutex_bw_node *w)
{
	return !(v & CDS_FAIR_MUTEX_BW_LOCKED) &&
		(!t->reserved || t->reserved == w);
}

/*
 * Under QLOCK, @w owns the lock or is taking it.  t->starved stays on the
 * starved waiter until here, also across an offer, so that no second
 * waiter is starved while its offer is open or retracted.
 */
static inline
void __cds_fair_mutex_bw_served(struct __cds_fair_mutex_bw *t,
		struct __cds_fair_mutex_bw_node *w)
{
	if (t->starved == w) {
		t->starved = NULL;
		t->starved_parked = 0;
	}
	if (w->flags & CDS_FAIR_MUTEX_BW_F_STARVED)
		t->starve_mode = 1;
}

/*
 * Under QLOCK, in unlock(): return true if the starved waiter spent its
 * spin budget and is not in RUN.  It is then in one of these states:
 *   - SLEEP, or PROMOTED and not joined yet: it parked;
 *   - RETRACTED: its park request was dropped.  Or it parked, came
 *     back to RUN, and an offer to it was taken back.  It is not asleep
 *     in SLEEP: it runs, or the server of its request owes it a wake.
 *     It takes the reserved lock when it asks to re-join.
 * No other state is possible here.  OFFERED and GRANTED need an offer,
 * and only the owner makes one.  The owner is our caller.
 * When this returns true, the release makes no offer.  An offer would go
 * to a younger waiter.  With a waiter in RUN at every release, the
 * starved one would never be served.  So the release leaves the lock
 * free and reserved instead.  The states read here change under QLOCK
 * only.
 */
static inline
bool __cds_fair_mutex_bw_starved_away(struct __cds_fair_mutex_bw *t)
{
	int32_t s;

	if (!t->starved_parked)
		return false;
	s = uatomic_load(&t->starved->state, CMM_RELAXED);
	return s == CDS_FAIR_MUTEX_BW_SLEEP || s == CDS_FAIR_MUTEX_BW_PROMOTED ||
		s == CDS_FAIR_MUTEX_BW_RETRACTED;
}

/* Under QLOCK, lock free and ours to take, @w in no list. */
static inline
void __cds_fair_mutex_bw_take_free(struct __cds_fair_mutex_bw *t,
		struct __cds_fair_mutex_bw_node *w, uint64_t now)
{
	struct __cds_fair_mutex_bw_node *p;

	__cds_fair_mutex_bw_unretract(t, w);
	if (t->reserved == w)
		t->reserved = NULL;
	__cds_fair_mutex_bw_served(t, w);
	__cds_fair_mutex_bw_taken(&t->pol, now);
	p = __cds_fair_mutex_bw_promote(t, now);
	__cds_fair_mutex_bw_qunlock(t, true);
	__cds_fair_mutex_bw_wake(p);
	/* We own the lock: the clamp refresh which feedback asked for. */
	__cds_fair_mutex_bw_clamp_refresh(&t->pol);
	__cds_fair_mutex_bw_owned(t);
}
/*
 * Release QLOCK from a section which began with the word @v and did not
 * take the lock.
 */
static inline
void __cds_fair_mutex_bw_qrelease(struct __cds_fair_mutex_bw *t, int32_t v,
		uint64_t now)
{
	if (v & CDS_FAIR_MUTEX_BW_LOCKED)
		__cds_fair_mutex_bw_qunlock(t, true);
	else
		__cds_fair_mutex_bw_wake(__cds_fair_mutex_bw_qunlock_free(t, NULL, now));
}

/*
 * Post the request @kind of @w.  The kind (and, for an arrival, the node
 * state) is written before the enqueue, which publishes the node.  Count,
 * enqueue, then set ARRIVALS: a holder which clears the bit then finds
 * the count, or our OR comes after its clear.
 *
 * Program order is not enough for that on a weakly ordered CPU: the
 * count is a relaxed increment, and the enqueue is a full barrier only in
 * some builds.  The OR has release order, and the holder's clear
 * (__cds_fair_mutex_bw_arr_clear(), a sequentially consistent AND) has the
 * acquire half.  So a holder whose clear reads our OR also sees the count
 * and the link.  Litmus tests FM-A+post+qunlock+fix,
 * C11-post+qunlock+fix, FM-A+post+qunlock-free+fix and
 * FM-A+post+drain+fix; without the release order, FM-A+post+qunlock and
 * C11-post+qunlock find a holder which misses the count.
 */
static inline
void __cds_fair_mutex_bw_post(struct __cds_fair_mutex_bw *t,
		struct __cds_fair_mutex_bw_node *w, enum __cds_fair_mutex_bw_req kind)
{
	uatomic_store(&w->req, kind, CMM_RELAXED);
	/* No park request from here until we see QLOCK clear. */
	w->park_hold = 1;
	cds_wfcq_node_init(&w->qnode);
	if (kind == CDS_FAIR_MUTEX_BW_REQ_ARRIVE)
		uatomic_inc(&t->arrivals);
	uatomic_inc(&t->arriving);
	(void) cds_wfcq_enqueue(&t->aq_head, &t->aq_tail, &w->qnode);
	uatomic_or_mo(&t->word, CDS_FAIR_MUTEX_BW_ARRIVALS, CMM_RELEASE);
	__CDS_FM_STAT(t, req);
}

/*
 * QLOCK taken (from the word @v) by @w, which posted a request.  Return
 * true if @w took the lock.
 *
 * With LOCKED set there is nothing to do: the start batch served what it
 * could and the owner comes for the rest.  With the lock free, serve the
 * queue up to our own request, then take the lock if it is ours to take.
 * We run, and we hold QLOCK: this is a take, not a hand-off.
 *
 * Bound of that loop: the queue is FIFO and a request posted after ours
 * is behind ours, so the loop serves the requests which were ahead of
 * ours when we enqueued.  That is less than the number of
 * waiting threads, since a thread has one request at a time.  The loop
 * also stops at an enqueuer which has not linked its node: one queued
 * ahead of our request, or the one queued right behind it.  Then our
 * request is still pending, we cannot take the lock, and we leave it free
 * and wait.  This is accepted: the wait ends when that enqueuer runs
 * again, so it is bounded by its scheduler delay, and it is inherent to
 * the two stores of the wfcqueue enqueue.
 */
static inline
bool __cds_fair_mutex_bw_req_section(struct __cds_fair_mutex_bw *t,
		struct __cds_fair_mutex_bw_node *w, int32_t v)
{
	uint64_t now = __cds_fair_mutex_bw_now();
	int32_t s;

	if (v & CDS_FAIR_MUTEX_BW_LOCKED) {
		__cds_fair_mutex_bw_qunlock(t, true);
		return false;
	}
	while (uatomic_load(&w->req, CMM_RELAXED) != CDS_FAIR_MUTEX_BW_REQ_NONE &&
			__cds_fair_mutex_bw_drain(t, now, 1, false))
		__CDS_FM_STAT(t, free_turns);
	s = uatomic_load(&w->state, CMM_RELAXED);
	if (uatomic_load(&w->req, CMM_RELAXED) == CDS_FAIR_MUTEX_BW_REQ_NONE &&
			(s == CDS_FAIR_MUTEX_BW_RUN || s == CDS_FAIR_MUTEX_BW_SLEEP ||
				s == CDS_FAIR_MUTEX_BW_RETRACTED) &&
			__cds_fair_mutex_bw_free_for(t, w, false)) {
		if (s != CDS_FAIR_MUTEX_BW_RETRACTED)
			cds_list_del(&w->list);
		if (s == CDS_FAIR_MUTEX_BW_RUN)
			t->run_len--;
		else if (s == CDS_FAIR_MUTEX_BW_SLEEP)
			t->sleep_len--;
		__cds_fair_mutex_bw_take_free(t, w, now);
		return true;
	}
	__cds_fair_mutex_bw_wake(__cds_fair_mutex_bw_qunlock_free(t, NULL, now));
	return false;
}

/*
 * Our node is still in the wake list of the server of our previous
 * request (w->wake_pinned is set), and we have a new request to sleep on.
 * That server runs its wakes right after its release of QLOCK, but it may
 * be off its CPU, or still inside its QLOCK section.  We do not poll for
 * it: we sleep on w->wake_pinned until it clears the word.
 *
 * The protocol is the one of REQ_WAIT, one level down.  We set WPIN_WAIT
 * with a compare-and-swap, the server reads it with the exchange which
 * drops the wake pin, and FUTEX_WAIT compares the same word with the
 * flagged value: no wake is lost.  The server calls FUTEX_WAKE on the word
 * after that exchange, when our unlock() may no longer be held back by
 * the wake pin.  So we take w->pinned for it first, and it drops that pin
 * after the wake.  When our compare-and-swap fails the wake pin was
 * dropped meanwhile, nobody saw the flag, and we drop w->pinned ourselves.
 *
 * The caller looks at w->wake_pinned again.  Nobody but us sets it.
 */
static inline
void __cds_fair_mutex_bw_wake_pin_wait(struct __cds_fair_mutex_bw_node *w)
{
	int32_t flagged = CDS_FAIR_MUTEX_BW_WPIN | CDS_FAIR_MUTEX_BW_WPIN_WAIT;

	uatomic_add(&w->pinned, 1);
	if (uatomic_cmpxchg(&w->wake_pinned, CDS_FAIR_MUTEX_BW_WPIN, flagged) !=
			CDS_FAIR_MUTEX_BW_WPIN) {
		uatomic_add_mo(&w->pinned, -1, CMM_RELEASE);
		return;
	}
	while (uatomic_load(&w->wake_pinned, CMM_ACQUIRE)) {
		if (futex_noasync(&w->wake_pinned, CDS_FAIR_MUTEX_FUTEX_WAIT,
				flagged, NULL, NULL, 0) &&
				errno != EAGAIN && errno != EINTR)
			abort();
	}
}

/*
 * The brake of a waiting poster or arrival.  Some QLOCK sections of ours
 * show that an enqueuer has not linked its node, and that this node hides
 * our request.  The node is queued ahead of ours, or right behind it.
 * More sections would not serve us either.  Each kind of section is
 * given up once, and for the rest of the request:
 *   - STALL_FREE: a section on a free lock.  It serves every request it
 *     can reach, so that enqueuer hides ours.  No section on a free
 *     word any more.
 *   - STALL_LOCKED: a section under a held lock whose batch served
 *     nothing.  No section under LOCKED any more: it would only take
 *     QLOCK from the owner, which waits for it.
 * With both set we take nothing, and the clock of the sleep runs.
 */
enum {
	CDS_FAIR_MUTEX_BW_STALL_FREE	= 1,
	CDS_FAIR_MUTEX_BW_STALL_LOCKED	= 2,
};

/* The brake after a section which began with the word @v and served @nr. */
static inline
unsigned int __cds_fair_mutex_bw_stall(int32_t v, unsigned int nr)
{
	if (!(v & CDS_FAIR_MUTEX_BW_LOCKED))
		return CDS_FAIR_MUTEX_BW_STALL_FREE;
	return nr ? 0 : CDS_FAIR_MUTEX_BW_STALL_LOCKED;
}

/*
 * The brake @stalled after one more section of ours, which began with the
 * word @v, served @nr requests and not ours.  The statistics count each
 * bit when it is first set: how often a request gave up its sections.
 */
static inline
unsigned int __cds_fair_mutex_bw_brake(struct __cds_fair_mutex_bw *t,
		unsigned int stalled, int32_t v, unsigned int nr)
{
	unsigned int s = __cds_fair_mutex_bw_stall(v, nr);

	(void) t;
	if (s & ~stalled) {
		if (s == CDS_FAIR_MUTEX_BW_STALL_FREE)
			__CDS_FM_STAT(t, stall_free);
		else
			__CDS_FM_STAT(t, stall_locked);
	}
	return stalled | s;
}

/* May a waiting poster with the brake @stalled try QLOCK on the word @v? */
static inline
bool __cds_fair_mutex_bw_may_try(int32_t v, unsigned int stalled)
{
	if (v & CDS_FAIR_MUTEX_BW_QLOCK)
		return false;
	return !(stalled & ((v & CDS_FAIR_MUTEX_BW_LOCKED) ?
		CDS_FAIR_MUTEX_BW_STALL_LOCKED : CDS_FAIR_MUTEX_BW_STALL_FREE));
}

/*
 * Sleep until the pending request @kind of @w is served.  We always
 * return after it was served.  The return value is for the statistics:
 * true when we first had to wait for the wake pin (see below).
 *
 * The wake pin first: the server which reads REQ_WAIT calls FUTEX_WAKE on
 * w->req after the exchange which lets us go on, and after it released
 * QLOCK.  We may take the lock, release it and return from unlock()
 * before that call.  unlock() waits for the wake pin.  The server drops
 * it after the wake.  When our compare-and-swap fails the request was
 * served, nobody saw the flag, and we drop the wake pin ourselves.
 *
 * No REQ_WAIT while the wake pin is set.  A server which read our flag
 * keeps the node in its list of posters to wake, linked through
 * w->wake_next, until it drops our wake pin.  We may be past that request
 * already (it was served before we called FUTEX_WAIT, or FUTEX_WAIT was
 * interrupted), and be here for the next one.  If we set the flag again
 * now, a second server could link the node in its own list while the
 * first one still reads the link.  So we set the flag only when
 * wake_pinned is 0: a list which holds the node holds the wake pin which
 * we took, so no list holds it then, and none can before our flag is
 * set.  The acquire load orders the first server's read of the link
 * before the second server's store (litmus test WPIN+relist; without
 * the look, +nocheck; with a look at w->pinned instead, +pinned-check).
 *
 * That first server may be off its CPU for long, so we do not poll for
 * its drop.  We sleep until it drops the wake pin
 * (__cds_fair_mutex_bw_wake_pin_wait()).  A pin of a promoter or of an offerer (w->pinned) does not concern us:
 * neither uses w->wake_next.
 *
 * No wake is lost: the flag is set with a compare-and-swap and read with
 * an exchange on the same word, and FUTEX_WAIT compares that word with
 * the flagged value.  The loop absorbs a wake left over from an earlier
 * request of this node.
 *
 * The compare-and-swap fails when the request was served already.  We
 * then go on, and read what the server wrote under QLOCK before its
 * exchange (w->pos, the lists).  So the failure order is acquire: it
 * pairs with that exchange, as the acquire loads of the other exits do.
 * With a relaxed failure order nothing orders those reads after the
 * server's writes (litmus tests C11-reqwait+cas-fail and
 * MP+reqwait+cas-fail; +relaxed-fail).
 */
static inline
bool __cds_fair_mutex_bw_req_wait(struct __cds_fair_mutex_bw_node *w,
		enum __cds_fair_mutex_bw_req kind)
{
	int32_t flagged = (int32_t) kind | CDS_FAIR_MUTEX_BW_REQ_WAIT;
	bool waited = false;

	/* The 0 is read by an acquire load, whatever the path to it. */
	while (uatomic_load(&w->wake_pinned, CMM_ACQUIRE)) {
		__cds_fair_mutex_bw_wake_pin_wait(w);
		waited = true;
	}
	uatomic_add(&w->wake_pinned, CDS_FAIR_MUTEX_BW_WPIN);
	if (uatomic_cmpxchg_mo(&w->req, (int32_t) kind, flagged,
			CMM_SEQ_CST_FENCE, CMM_ACQUIRE) != (int32_t) kind) {
		uatomic_add_mo(&w->wake_pinned, -CDS_FAIR_MUTEX_BW_WPIN,
				CMM_RELEASE);
		return waited;
	}
	while (uatomic_load(&w->req, CMM_ACQUIRE) != CDS_FAIR_MUTEX_BW_REQ_NONE) {
		if (futex_noasync(&w->req, CDS_FAIR_MUTEX_FUTEX_WAIT, flagged,
				NULL, NULL, 0) &&
				errno != EAGAIN && errno != EINTR)
			abort();
	}
	return waited;
}

/*
 * Post @kind and wait until a QLOCK holder served it.  Return true if we
 * took the lock in our own section.  We poll the node for QSPIN_NS, then
 * sleep on it (__cds_fair_mutex_bw_req_wait()); the server wakes us after
 * its release of QLOCK.
 *
 * While we wait we take QLOCK whenever we find it clear, also when the
 * lock is held.  This is for speed, the protocol does not need it: a
 * release which keeps LOCKED leaves the requests to the owner's unlock,
 * and without this we would wait for the whole hold, then be offered the
 * lock while asleep on our request.  Our section starts with the
 * batch of DRAIN_MAX requests, so it serves ours when fewer than
 * DRAIN_MAX are ahead; else we come again.
 *
 * Under a held lock we come again only while our last section served a
 * request.  A section which served nothing met an enqueuer which has not
 * linked its node: more sections would only take QLOCK from the owner,
 * which waits for it.  From then on we take no section under LOCKED, and
 * the owner's unlock serves us.
 *
 * On a free lock we come again until one section of ours has run.  That
 * section serves every request it can reach.  If ours is still pending
 * after it, such an enqueuer hides it (its node is ahead of ours, or
 * right behind it), and we take no section on a free word any more.
 * That enqueuer makes its own attempt on QLOCK when it runs, and the
 * holder which then serves us wakes us.
 *
 * Both rules are the brake (stalled, see CDS_FAIR_MUTEX_BW_STALL_FREE).
 * Each of our sections restarts the clock of the sleep.  Without the
 * brake a poster whose request such an enqueuer hides would take QLOCK
 * again and again and never reach the sleep: it would spin for as long as
 * that enqueuer is off its CPU.  With it, the sections which serve
 * nothing are at most two per request, and the others are bounded by the
 * requests ahead of ours.  No clock is in that argument.
 *
 * The sleep.  We sleep when no look found a word we may try for QSPIN_NS:
 * QLOCK was held, or the brake was set for that word.  From then on
 * we take nothing.  That is sound: we made our one attempt after the
 * post, so a QLOCK holder is bound to see the request (see "Request queue" in
 * the comment of the bounded-wait mode), and whoever serves it wakes us.  A stalled poster has more:
 * its own QLOCK compare-and-swap came after its post, so its count and
 * its link were visible to every later holder whatever the order of the
 * OR in __cds_fair_mutex_bw_post().
 */
static inline
bool __cds_fair_mutex_bw_request(struct __cds_fair_mutex_bw *t,
		struct __cds_fair_mutex_bw_node *w, enum __cds_fair_mutex_bw_req kind)
{
	uint64_t t0 = 0, n;
	unsigned int i = 0, nr, stalled = 0;
	int32_t v;

	__cds_fair_mutex_bw_post(t, w, kind);
	/*
	 * QLOCK held now: its holder releases after our OR and sees us.
	 * QLOCK clear: nobody may come, so we must try once; if we lose,
	 * the winner took QLOCK after our OR.
	 */
	v = uatomic_load(&t->word, CMM_RELAXED);
	for (;;) {
		if (!(v & CDS_FAIR_MUTEX_BW_QLOCK) &&
				__cds_fair_mutex_bw_qtrylock_nr(t, v, &nr)) {
			if (__cds_fair_mutex_bw_req_section(t, w, v))
				return true;
			/* If it did not serve us: the brake. */
			stalled = __cds_fair_mutex_bw_brake(t, stalled, v, nr);
			t0 = 0;
		}
		for (;;) {
			if (uatomic_load(&w->req, CMM_ACQUIRE) ==
					CDS_FAIR_MUTEX_BW_REQ_NONE)
				return false;
			caa_cpu_relax();
			if (++i % CDS_FAIR_MUTEX_BW_POLL_CLOCK)
				continue;
			v = uatomic_load(&t->word, CMM_RELAXED);
			if (__cds_fair_mutex_bw_may_try(v, stalled))
				break;
			n = __cds_fair_mutex_bw_now();
			if (!t0) {
				t0 = n;
			} else if (n - t0 > CDS_FAIR_MUTEX_BW_QSPIN_NS) {
				/* Served and woken; no try on QLOCK any more. */
				if (__cds_fair_mutex_bw_req_wait(w, kind))
					__CDS_FM_STAT(t, req_wait_pinned);
				return false;
			}
		}
	}
}
static inline
void __cds_fair_mutex_bw_sleep(struct __cds_fair_mutex_bw *t,
		struct __cds_fair_mutex_bw_node *w);

/* In RUN (or RETRACTED).  Return when we own the lock. */
static inline
void __cds_fair_mutex_bw_spin(struct __cds_fair_mutex_bw *t,
		struct __cds_fair_mutex_bw_node *w)
{
	uint64_t t0 = __cds_fair_mutex_bw_now(), prev = t0, n, budget, tpat;
	unsigned int i = 0;
	int32_t s, v;

	/*
	 * Every spin has a budget, the starved waiter's too: when it is
	 * spent we park, and sleep on a futex.
	 */
	budget = (w->flags & CDS_FAIR_MUTEX_BW_F_STARVED) ?
		CDS_FAIR_MUTEX_BW_STARVED_SPIN_NS :
		__cds_fair_mutex_bw_budget(&t->pol, w->pos);
	/* The clock of the patience post starts when the budget is spent. */
	tpat = t0 + budget;
	for (;;) {
		s = uatomic_load(&w->state, CMM_ACQUIRE);
		if (s == CDS_FAIR_MUTEX_BW_OFFERED) {
			if (uatomic_cmpxchg(&w->state, CDS_FAIR_MUTEX_BW_OFFERED,
					CDS_FAIR_MUTEX_BW_GRANTED) ==
					CDS_FAIR_MUTEX_BW_OFFERED) {
				if (w->flags & CDS_FAIR_MUTEX_BW_F_STARVED) {
					/* Ours now: served, under QLOCK. */
					(void) __cds_fair_mutex_bw_qlock(t);
					__cds_fair_mutex_bw_served(t, w);
					__cds_fair_mutex_bw_qunlock(t, true);
				}
				__cds_fair_mutex_bw_owned(t);
				return;
			}
			continue;
		}
		if (s == CDS_FAIR_MUTEX_BW_RETRACTED) {
			/* Taken back while we did not run: re-join. */
			v = uatomic_load(&t->word, CMM_RELAXED);
			if (!(v & CDS_FAIR_MUTEX_BW_QLOCK) &&
					__cds_fair_mutex_bw_qtrylock(t, v)) {
				n = __cds_fair_mutex_bw_now();
				if (__cds_fair_mutex_bw_may_take(t, v, w)) {
					__cds_fair_mutex_bw_take_free(t, w, n);
					return;
				}
				__cds_fair_mutex_bw_join_run(t, w);
				__cds_fair_mutex_bw_qrelease(t, v, n);
			} else if (__cds_fair_mutex_bw_request(t, w,
					CDS_FAIR_MUTEX_BW_REQ_REJOIN)) {
				return;
			}
			prev = __cds_fair_mutex_bw_now();
			continue;
		}
		if (++i % CDS_FAIR_MUTEX_BW_POLL_CLOCK) {
			caa_cpu_relax();
			continue;
		}
		n = __cds_fair_mutex_bw_now();
		if (n - prev > CDS_FAIR_MUTEX_BW_GAP_NS) {
			__cds_fair_mutex_bw_shrink(&t->pol, true);
			/* Not under QLOCK, inside lock(): a refresh point. */
			__cds_fair_mutex_bw_clamp_refresh(&t->pol);
		}
		prev = n;
		if (n - t0 > budget)
			__CDS_FM_STAT(t, look_spent);
		v = uatomic_load(&t->word, CMM_RELAXED);
		/*
		 * The QLOCK section which was open at our last post is over:
		 * a park request is allowed again.
		 */
		if (!(v & CDS_FAIR_MUTEX_BW_QLOCK))
			w->park_hold = 0;
		/*
		 * A free lock reserved for another waiter is not ours: only
		 * a starved waiter (the one it can be reserved for) looks.
		 */
		if (!(v & (CDS_FAIR_MUTEX_BW_LOCKED | CDS_FAIR_MUTEX_BW_QLOCK |
				((w->flags & CDS_FAIR_MUTEX_BW_F_STARVED) ? 0 :
					CDS_FAIR_MUTEX_BW_RESERVED))) ||
				n - t0 > budget) {
			bool timeout = n - t0 > budget;

			/*
			 * One attempt on QLOCK.  A look which loses it goes on
			 * spinning, and is not posted: a request cannot grant a
			 * free lock, and nothing depends on the look winning.
			 * The winner acts on the free lock: it takes it, and its
			 * unlock offers to the RUN head, where we still are; or
			 * it leaves it free and we look again.  A look can lose
			 * many times, but each loss is another thread's QLOCK
			 * section, and we do not wait: when the budget is spent
			 * we park, and the age rules serve us.  Two cases where
			 * the winner does not serve us, both finite: the lock is
			 * reserved for another node (until that node takes it),
			 * and a poster's own section which cannot reach its
			 * request (until its enqueuer links).
			 *
			 * A park is posted, but not while park_hold is set: the
			 * QLOCK section which served our last request is still
			 * open.  Without this rule a spinner could post a park
			 * per turn of a release which leaves the lock free, and
			 * a waiter which that release promoted could park again
			 * behind it.
			 */
			if ((v & CDS_FAIR_MUTEX_BW_QLOCK) ||
					!__cds_fair_mutex_bw_qtrylock(t, v)) {
				/*
				 * Nor when the word shows the lock free for us: such
				 * a park would be refused, and with three waiters the
				 * posts alone could keep the lock free for ever (each
				 * poster wins QLOCK in turn, cannot reach its own
				 * request behind an enqueuer which has not linked
				 * yet, and leaves).
				 *
				 * Both rules withhold the park for a
				 * time only.  A holder which keeps QLOCK
				 * may be off its CPU, and we must not
				 * spin for as long as it is.  So we post
				 * the park all the same, and sleep on it
				 * (patience), at a look which finds
				 * QLOCK held QSPIN_NS after tpat.  tpat
				 * is the end of the budget, or the time
				 * when our last park request was served
				 * without parking us.  The holder serves
				 * the park when it runs.  If it refuses
				 * the park, the lock is free for us: it
				 * wakes us and we look again.
				 *
				 * What the two rules were for still holds.  The turns
				 * of a release which leaves the lock free: one more
				 * post per waiter per QSPIN_NS, a time
				 * in which a holder which runs has long released.  The
				 * three posters: a poster whose own section cannot
				 * reach its request takes QLOCK no more on a free word
				 * (CDS_FAIR_MUTEX_BW_STALL_FREE), and a patience post
				 * needs a look which found QLOCK held.
				 */
				if (!timeout) {
					__CDS_FM_STAT(t, look_kept_spinning);
					caa_cpu_relax();
					continue;
				}
				if ((w->park_hold ||
						!(v & (CDS_FAIR_MUTEX_BW_LOCKED |
							CDS_FAIR_MUTEX_BW_RESERVED))) &&
						(!(v & CDS_FAIR_MUTEX_BW_QLOCK) ||
						 n - tpat <=
							CDS_FAIR_MUTEX_BW_QSPIN_NS)) {
					__CDS_FM_STAT(t, look_kept_spinning);
					caa_cpu_relax();
					continue;
				}
				if (__cds_fair_mutex_bw_request(t, w,
						CDS_FAIR_MUTEX_BW_REQ_PARK))
					return;
				s = uatomic_load(&w->state, CMM_ACQUIRE);
				if (s == CDS_FAIR_MUTEX_BW_SLEEP ||
						s == CDS_FAIR_MUTEX_BW_PROMOTED) {
					__cds_fair_mutex_bw_sleep(t, w);
					return;
				}
				/*
				 * Not parked: the lock was free for us,
				 * or we were offered it or retracted.
				 * The budget stays spent: t0 is not
				 * moved.  A second budget would let a
				 * waiter whose park was dropped spin on
				 * in RUN, for as many budgets as parks
				 * are dropped.  No age rule looks at a
				 * waiter in RUN.
				 * So we post the park again at the next
				 * look which finds the lock held and
				 * fails to take QLOCK.  That is one post
				 * per QLOCK section at most (park_hold).
				 * Each post which does not park us means
				 * that the lock was released or offered
				 * meanwhile.  Only the clock of the
				 * patience post restarts: a patience
				 * post needs QSPIN_NS of a holder which
				 * keeps QLOCK, again.
				 */
				prev = tpat = __cds_fair_mutex_bw_now();
				continue;
			}
			s = uatomic_load(&w->state, CMM_RELAXED);
			if (s == CDS_FAIR_MUTEX_BW_OFFERED &&
					uatomic_cmpxchg(&w->state,
						CDS_FAIR_MUTEX_BW_OFFERED,
						CDS_FAIR_MUTEX_BW_GRANTED) ==
					CDS_FAIR_MUTEX_BW_OFFERED) {
				__cds_fair_mutex_bw_served(t, w);
				__cds_fair_mutex_bw_qunlock(t, true);
				__cds_fair_mutex_bw_owned(t);
				return;
			}
			s = uatomic_load(&w->state, CMM_RELAXED);
			if (__cds_fair_mutex_bw_may_take(t, v, w)) {
				if (s == CDS_FAIR_MUTEX_BW_RUN) {
					cds_list_del(&w->list);
					t->run_len--;
				}
				__cds_fair_mutex_bw_take_free(t, w, n);
				return;
			}
			if (s == CDS_FAIR_MUTEX_BW_RETRACTED) {
				__cds_fair_mutex_bw_join_run(t, w);
				s = CDS_FAIR_MUTEX_BW_RUN;
			}
			if (timeout) {
				/* Budget spent: park, keeping our age. */
				cds_list_del(&w->list);
				t->run_len--;
				__cds_fair_mutex_bw_insert(&t->sleep, w);
				t->sleep_len++;
				if (t->starved == w)
					t->starved_parked = 1;
				uatomic_store(&w->state, CDS_FAIR_MUTEX_BW_SLEEP,
					CMM_RELAXED);
				__cds_fair_mutex_bw_qrelease(t, v, n);
				__cds_fair_mutex_bw_sleep(t, w);
				return;
			}
			__cds_fair_mutex_bw_qrelease(t, v, n);
			continue;
		}
		if (uatomic_load(&t->owner_cpu, CMM_RELAXED) == sched_getcpu()) {
			sched_yield();
			prev = __cds_fair_mutex_bw_now();
		}
		caa_cpu_relax();
	}
}

/* In SLEEP until promoted, then join RUN.  Return when we own the lock. */
static inline
void __cds_fair_mutex_bw_sleep(struct __cds_fair_mutex_bw *t,
		struct __cds_fair_mutex_bw_node *w)
{
	uint64_t n;
	int32_t v;

	for (;;) {
		if (uatomic_load(&w->state, CMM_ACQUIRE) != CDS_FAIR_MUTEX_BW_SLEEP)
			break;
		if (futex_noasync(&w->state, CDS_FAIR_MUTEX_FUTEX_WAIT,
				CDS_FAIR_MUTEX_BW_SLEEP, NULL, NULL, 0) &&
				errno != EAGAIN && errno != EINTR)
			abort();
	}
	n = __cds_fair_mutex_bw_now();
	__cds_fair_mutex_bw_wake_sample(&t->pol, w->wake_ns, n);
	v = uatomic_load(&t->word, CMM_RELAXED);
	if (!(v & CDS_FAIR_MUTEX_BW_QLOCK) && __cds_fair_mutex_bw_qtrylock(t, v)) {
		t->inflight--;
		if (__cds_fair_mutex_bw_may_take(t, v, w)) {
			__cds_fair_mutex_bw_take_free(t, w, n);
			return;
		}
		__cds_fair_mutex_bw_join_run(t, w);
		__cds_fair_mutex_bw_qrelease(t, v, n);
	} else if (__cds_fair_mutex_bw_request(t, w, CDS_FAIR_MUTEX_BW_REQ_WOKEN)) {
		return;
	}
	__cds_fair_mutex_bw_spin(t, w);
}

/*
 * Not inlined, like __cds_fair_mutex_bw_unlock(): this code is large,
 * and inlined in cds_fair_mutex_lock() it slows the lock of the FIFO
 * mode.
 */
static __attribute__((noinline))
void __cds_fair_mutex_bw_lock_slow(struct __cds_fair_mutex_bw *t,
		struct __cds_fair_mutex_bw_node *w)
{
	uint64_t n = __cds_fair_mutex_bw_now(), t0 = 0;
	unsigned int i = 0, nr, stalled = 0;
	int32_t v, s;

	uatomic_store(&w->state, CDS_FAIR_MUTEX_BW_IDLE, CMM_RELAXED);
	uatomic_store(&w->req, CDS_FAIR_MUTEX_BW_REQ_NONE, CMM_RELAXED);
	w->pinned = 0;
	w->wake_pinned = 0;
	w->flags = 0;
	w->pos = 0;
	w->retracted = 0;
	w->park_hold = 0;
	w->arr_ns = n;
	/* One attempt on QLOCK: when it is free, no queue is needed. */
	v = uatomic_load(&t->word, CMM_RELAXED);
	if (!(v & CDS_FAIR_MUTEX_BW_QLOCK) && __cds_fair_mutex_bw_qtrylock(t, v)) {
		if (__cds_fair_mutex_bw_may_take(t, v, w)) {
			__cds_fair_mutex_bw_take_free(t, w, n);
			return;
		}
		/*
		 * In-flight promotions are not running yet: not counted here.
		 * An arrival does not take a RUN slot from a sleeper which is
		 * overdue (older than its fair share).
		 */
		if (t->run_len < (unsigned int) __cds_fair_mutex_bw_r(&t->pol) &&
				!__cds_fair_mutex_bw_overdue(t, n)) {
			__cds_fair_mutex_bw_join_run(t, w);
			__cds_fair_mutex_bw_qrelease(t, v, n);
			__cds_fair_mutex_bw_spin(t, w);
		} else {
			__cds_fair_mutex_bw_insert(&t->sleep, w);
			t->sleep_len++;
			uatomic_store(&w->state, CDS_FAIR_MUTEX_BW_SLEEP, CMM_RELAXED);
			__cds_fair_mutex_bw_qrelease(t, v, n);
			__cds_fair_mutex_bw_sleep(t, w);
		}
		return;
	}
	/*
	 * QLOCK is busy.  Do not wait for it: post an arrival, and let a
	 * QLOCK holder place us.  ARRIVING is stored before the post.
	 */
	uatomic_store(&w->state, CDS_FAIR_MUTEX_BW_ARRIVING, CMM_RELAXED);
	__cds_fair_mutex_bw_post(t, w, CDS_FAIR_MUTEX_BW_REQ_ARRIVE);
	/*
	 * QLOCK held now: its holder releases after our OR and sees us.
	 * QLOCK clear: nobody may come, so we must try once; if we lose,
	 * the winner took QLOCK after our OR.
	 *
	 * Then we wait to be placed, as __cds_fair_mutex_bw_request() waits to
	 * be served: we take QLOCK whenever we find it clear, also under a
	 * held lock, and our section's start batch places us when fewer than
	 * DRAIN_MAX requests are ahead of ours.  Without this an arrival
	 * which lost its try waits for the whole hold.  The same brake
	 * (stalled): after a section under LOCKED which served nothing we take
	 * none under LOCKED, and after a section on a free lock which did not
	 * place us we take none on a free word.
	 *
	 * One difference: the sleep.  After QSPIN_NS an arrival sleeps in the
	 * queue (ARR_SLEEP), stalled or not, where a holder places it in
	 * SLEEP without a wake.  It never naps on a timer: an arrival which a
	 * holder placed in RUN is awake, so the release which leaves the lock
	 * free may count it as active.
	 *
	 * Why the sleep is sound.  A sleeping arrival needs a QLOCK holder to
	 * come.  It made its one attempt after its post ("Request queue" above),
	 * and the OR of __cds_fair_mutex_bw_post() has release order, so a
	 * holder which clears ARRIVALS finds the count.  A stalled arrival
	 * has a second reason which does not depend on that order: its own
	 * QLOCK compare-and-swap came after its post, and its own release
	 * found the count and left ARRIVALS set.
	 */
	v = uatomic_load(&t->word, CMM_RELAXED);
	for (;;) {
		if (!(v & CDS_FAIR_MUTEX_BW_QLOCK) &&
				__cds_fair_mutex_bw_qtrylock_nr(t, v, &nr)) {
			if (__cds_fair_mutex_bw_req_section(t, w, v))
				return;
			/* If it did not place us: the brake. */
			stalled = __cds_fair_mutex_bw_brake(t, stalled, v, nr);
			t0 = 0;
		}
		/* Wait to be placed. */
		for (;;) {
			s = uatomic_load(&w->state, CMM_ACQUIRE);
			if (s != CDS_FAIR_MUTEX_BW_ARRIVING)
				goto placed;
			caa_cpu_relax();
			if (++i % CDS_FAIR_MUTEX_BW_POLL_CLOCK)
				continue;
			v = uatomic_load(&t->word, CMM_RELAXED);
			if (__cds_fair_mutex_bw_may_try(v, stalled))
				break;
			n = __cds_fair_mutex_bw_now();
			if (!t0) {
				t0 = n;
			} else if (n - t0 > CDS_FAIR_MUTEX_BW_QSPIN_NS) {
				goto sleep;
			}
		}
	}
sleep:
	/*
	 * Sleep in the queue.  A holder which finds ARR_SLEEP puts us in
	 * SLEEP and wakes nobody: a promotion wakes this same futex word.
	 */
	if (uatomic_cmpxchg(&w->state, CDS_FAIR_MUTEX_BW_ARRIVING,
			CDS_FAIR_MUTEX_BW_ARR_SLEEP) == CDS_FAIR_MUTEX_BW_ARRIVING) {
		while (uatomic_load(&w->state, CMM_ACQUIRE) ==
				CDS_FAIR_MUTEX_BW_ARR_SLEEP) {
			if (futex_noasync(&w->state, CDS_FAIR_MUTEX_FUTEX_WAIT,
					CDS_FAIR_MUTEX_BW_ARR_SLEEP, NULL, NULL, 0) &&
					errno != EAGAIN && errno != EINTR)
				abort();
		}
	}
placed:
	s = uatomic_load(&w->state, CMM_ACQUIRE);
	if (s == CDS_FAIR_MUTEX_BW_SLEEP || s == CDS_FAIR_MUTEX_BW_PROMOTED)
		__cds_fair_mutex_bw_sleep(t, w);
	else
		__cds_fair_mutex_bw_spin(t, w);
}

static inline
void __cds_fair_mutex_bw_lock(struct __cds_fair_mutex_bw *t, struct __cds_fair_mutex_bw_node *w)
{
	if (uatomic_cmpxchg(&t->word, 0, CDS_FAIR_MUTEX_BW_LOCKED) == 0) {
		w->pinned = 0;
		w->wake_pinned = 0;
		__cds_fair_mutex_bw_owned(t);
		return;
	}
	__cds_fair_mutex_bw_lock_slow(t, w);
}

/* Take the lock only when it is free and nobody waits (word == 0). */
static inline
bool __cds_fair_mutex_bw_trylock(struct __cds_fair_mutex_bw *t,
		struct __cds_fair_mutex_bw_node *w)
{
	if (uatomic_load(&t->word, CMM_RELAXED) != 0)
		return false;
	if (uatomic_cmpxchg(&t->word, 0, CDS_FAIR_MUTEX_BW_LOCKED) != 0)
		return false;
	w->pinned = 0;
	w->wake_pinned = 0;
	__cds_fair_mutex_bw_owned(t);
	return true;
}

/*
 * unlock(): our node @w may be reused once every pin is dropped.  Wait
 * for that.  A drop is a few instructions away when its holder runs, so
 * we poll first.  Then we sleep, since the holder may be off its CPU:
 *   - on w->wake_pinned, as a poster does
 *     (__cds_fair_mutex_bw_wake_pin_wait()): the server which holds the
 *     wake pin wakes us when it drops it;
 *   - then on w->pinned.  We set PIN_WAIT with a compare-and-swap, and
 *     FUTEX_WAIT compares the word with the flagged value.  The drop
 *     which brings the count to 0 reads the flag in that same step and
 *     wakes us (__cds_fair_mutex_bw_unpin()).  No wake is lost: litmus
 *     test SB+pinwait+futex; with a drop which reads the flag first,
 *     +load-add.
 * Nobody takes a new pin meanwhile: a promoter and an offerer pin a node
 * which is in SLEEP or RUN, and ours is in no list.  The loads are
 * acquire: they pair with the release of each drop (litmus test
 * FM-A+two-pinners).
 */
static inline
void __cds_fair_mutex_bw_pins_wait(struct __cds_fair_mutex_bw *t,
		struct __cds_fair_mutex_bw_node *w)
{
	unsigned int i;
	int32_t v;
	int ret;

	(void) t;	/* Statistics only. */
	for (i = 0; i < CDS_FAIR_MUTEX_WAIT_ATTEMPTS; i++) {
		if (!uatomic_load(&w->wake_pinned, CMM_ACQUIRE) &&
				!uatomic_load(&w->pinned, CMM_ACQUIRE))
			return;
		caa_cpu_relax();
	}
	while (uatomic_load(&w->wake_pinned, CMM_ACQUIRE))
		__cds_fair_mutex_bw_wake_pin_wait(w);
	for (;;) {
		v = uatomic_load(&w->pinned, CMM_ACQUIRE);
		if (!(v & ~CDS_FAIR_MUTEX_BW_PIN_WAIT))
			break;
		if (!(v & CDS_FAIR_MUTEX_BW_PIN_WAIT)) {
			if (uatomic_cmpxchg(&w->pinned, v,
					v | CDS_FAIR_MUTEX_BW_PIN_WAIT) != v)
				continue;
			v |= CDS_FAIR_MUTEX_BW_PIN_WAIT;
		}
		__CDS_FM_STAT(t, pin_sleep);
		ret = futex_noasync(&w->pinned, CDS_FAIR_MUTEX_FUTEX_WAIT, v,
				NULL, NULL, 0);
		if (ret && errno != EAGAIN && errno != EINTR)
			abort();
		if (!ret)
			__CDS_FM_STAT(t, pin_woken);
	}
	/* The count is 0 and stays 0: drop our flag. */
	uatomic_store(&w->pinned, 0, CMM_RELAXED);
}

/*
 * Release.  Return true if nobody waited.  The last access to the lock
 * is the store which leaves it free, or the release of QLOCK before an
 * offer which a running waiter accepts.  (After that release of QLOCK one
 * FUTEX_WAKE may still name the lock word: see
 * __cds_fair_mutex_bw_qunlock().)
 *
 * Not inlined: this function is large, and inlined in
 * cds_fair_mutex_unlock() it slows the FIFO mode's unlock.  Its own
 * fast path pays for one call.
 */
static __attribute__((noinline))
bool __cds_fair_mutex_bw_unlock(struct __cds_fair_mutex_bw *t, struct __cds_fair_mutex_bw_node *w)
{
	struct __cds_fair_mutex_bw_node *n, *p;
	bool ret = false;
	uint64_t now;

	if (uatomic_cmpxchg(&t->word, CDS_FAIR_MUTEX_BW_LOCKED, 0) ==
			CDS_FAIR_MUTEX_BW_LOCKED) {
		ret = true;
		goto out;
	}
	/*
	 * We own the lock and do not hold QLOCK yet: the clamp refresh which
	 * an earlier feedback event asked for.
	 */
	__cds_fair_mutex_bw_clamp_refresh(&t->pol);
	(void) __cds_fair_mutex_bw_qlock(t);
	now = __cds_fair_mutex_bw_now();
	__cds_fair_mutex_bw_handoff(&t->pol, now);
	if (!cds_list_empty(&t->run) && !__cds_fair_mutex_bw_starved_away(t)) {
		unsigned int i = 0;
		bool retracted = false, parking, woke;

		n = cds_list_entry(t->run.next, struct __cds_fair_mutex_bw_node, list);
		cds_list_del(&n->list);
		t->run_len--;
		__cds_fair_mutex_bw_surplus(&t->pol, t->run_len >= 1);
		p = __cds_fair_mutex_bw_promote(t, now);
		/*
		 * Pin @n before the offer: once @n accepts, only the pin
		 * keeps its node alive for our polls.  The release orders our
		 * critical section before the accept (litmus tests
		 * MP+offer+accept and FM-A+offer+accept+pindrop).
		 */
		uatomic_add(&n->pinned, 1);
		uatomic_store(&n->state, CDS_FAIR_MUTEX_BW_OFFERED, CMM_RELEASE);
		woke = __cds_fair_mutex_bw_qunlock(t, true);
		/* Test @p before the wake drops its pin. */
		woke |= p != NULL;
		__cds_fair_mutex_bw_wake(p);
		/*
		 * The wakes are system calls: they may take longer than
		 * OFFER_NS.  Start the offer clock after them, so that @n has
		 * OFFER_NS to accept from the time we watch.
		 */
		if (woke)
			now = __cds_fair_mutex_bw_now();
		for (;;) {
			if (uatomic_load(&n->state, CMM_RELAXED) ==
					CDS_FAIR_MUTEX_BW_GRANTED)
				break;
			if (!(++i % CDS_FAIR_MUTEX_BW_POLL_CLOCK) &&
					__cds_fair_mutex_bw_now() - now >
					CDS_FAIR_MUTEX_BW_OFFER_NS) {
				retracted = uatomic_cmpxchg(&n->state,
						CDS_FAIR_MUTEX_BW_OFFERED,
						CDS_FAIR_MUTEX_BW_RETRACTED) ==
					CDS_FAIR_MUTEX_BW_OFFERED;
				break;
			}
			caa_cpu_relax();
		}
		if (!retracted) {
			/*
			 * Our last access to @n: the drop (as above).  @n
			 * may be in its unlock() already, asleep on this pin.
			 */
			__cds_fair_mutex_bw_unpin(n);
			goto out;
		}
		/*
		 * A waiter with a pending request does not accept an
		 * offer.  When that request is a park, the retract says
		 * nothing about r: do not shrink for it.  A racy read is
		 * enough for this hint, and it must come before our
		 * QLOCK section, which serves the request.  @n is pinned.
		 */
		parking = (uatomic_load(&n->req, CMM_RELAXED) &
			~CDS_FAIR_MUTEX_BW_REQ_WAIT) == CDS_FAIR_MUTEX_BW_REQ_PARK;
		/* Still ours.  @n re-joins RUN itself when it runs. */
		(void) __cds_fair_mutex_bw_qlock(t);
		/*
		 * @n may have re-joined RUN already (it does so under QLOCK
		 * while we still hold LOCKED).  If not, count it until it
		 * does: only @n changes its state from RETRACTED, under QLOCK.
		 */
		if (uatomic_load(&n->state, CMM_RELAXED) ==
				CDS_FAIR_MUTEX_BW_RETRACTED) {
			n->retracted = 1;
			t->retracted++;
		}
		/*
		 * No __cds_fair_mutex_bw_unpin() here.  @n waits inside lock()
		 * while we own the lock, so it does not sleep on this pin
		 * (PIN_WAIT).  And we make no futex call under QLOCK.
		 */
		uatomic_add_mo(&n->pinned, -1, CMM_RELEASE);
		__CDS_FM_STAT(t, retract);
		if (parking)
			__CDS_FM_STAT(t, retract_park);
		else
			__cds_fair_mutex_bw_shrink(&t->pol, true);
		now = __cds_fair_mutex_bw_now();
	}
	__cds_fair_mutex_bw_maybe_reserve(t, now);
	p = __cds_fair_mutex_bw_promote(t, now);
	if (t->sleep_len || t->inflight)
		__cds_fair_mutex_bw_left_free(&t->pol, now);
	p = __cds_fair_mutex_bw_qunlock_free(t, p, now);
	__cds_fair_mutex_bw_wake(p);
out:
	/*
	 * Our node may be reused once every pin is dropped.  Acquire: pairs
	 * with the release of each drop (litmus test FM-A+two-pinners).
	 */
	if (uatomic_load(&w->pinned, CMM_ACQUIRE) ||
			uatomic_load(&w->wake_pinned, CMM_ACQUIRE))
		__cds_fair_mutex_bw_pins_wait(t, w);
	return ret;
}

/* ---- The lock: one mode or the other ---- */

/*
 * Each mode's structure starts with @attr, so the mode can be read
 * through either member of the union (their common initial sequence).
 * It is written by the init only.
 */
struct cds_fair_mutex {
	union {
		struct __cds_fair_mutex_fifo fifo;
		struct __cds_fair_mutex_bw bw;
	} u __attribute__((aligned(CAA_CACHE_LINE_SIZE)));
};

struct cds_fair_mutex_node {
	union {
		struct __cds_fair_mutex_fifo_node fifo;
		struct __cds_fair_mutex_bw_node bw;
	} u;
};

static inline
bool __cds_fair_mutex_bounded(const struct cds_fair_mutex *t)
{
	return t->u.fifo.attr & CDS_FAIR_MUTEX_BOUNDED_WAIT;
}

/*
 * cds_fair_mutex_init_attr - Initialize a lock in the mode @attr.
 * @attr: 0 (FIFO) or CDS_FAIR_MUTEX_BOUNDED_WAIT.  Abort on any other bit.
 */
static inline
void cds_fair_mutex_init_attr(struct cds_fair_mutex *t, unsigned int attr)
{
	if (attr & ~CDS_FAIR_MUTEX_BOUNDED_WAIT)
		abort();
	if (attr & CDS_FAIR_MUTEX_BOUNDED_WAIT)
		__cds_fair_mutex_bw_init(&t->u.bw);
	else
		__cds_fair_mutex_fifo_init(&t->u.fifo);
}

/* cds_fair_mutex_init - Initialize a FIFO lock. */
static inline
void cds_fair_mutex_init(struct cds_fair_mutex *t)
{
	cds_fair_mutex_init_attr(t, 0);
}

/*
 * cds_fair_mutex_lock - Take the lock.
 * @w: the caller's node.  It must stay valid until the unlock returns.
 *
 * The critical section of the previous holder happens before the
 * caller's.
 */
static inline
void cds_fair_mutex_lock(struct cds_fair_mutex *t, struct cds_fair_mutex_node *w)
{
	if (__cds_fair_mutex_bounded(t))
		__cds_fair_mutex_bw_lock(&t->u.bw, &w->u.bw);
	else
		__cds_fair_mutex_fifo_lock(&t->u.fifo, &w->u.fifo);
}

/*
 * cds_fair_mutex_trylock - Take the lock only if it is free.
 * @w: the caller's node, as for cds_fair_mutex_lock().
 *
 * Never wait.  Succeed only when the lock is free and has no waiter, so
 * a successful try takes no turn from a waiter.  The call can also fail
 * on a free lock, when another thread takes or queues on it at the same
 * time.
 *
 * Return true when the call took the lock.  The caller then holds it,
 * as after cds_fair_mutex_lock(), and releases it with
 * cds_fair_mutex_unlock(@t, @w).  A false return orders nothing, and
 * leaves @w unused.
 */
static inline
bool cds_fair_mutex_trylock(struct cds_fair_mutex *t,
		struct cds_fair_mutex_node *w)
{
	if (__cds_fair_mutex_bounded(t))
		return __cds_fair_mutex_bw_trylock(&t->u.bw, &w->u.bw);
	return __cds_fair_mutex_fifo_trylock(&t->u.fifo, &w->u.fifo);
}

/*
 * cds_fair_mutex_unlock - Release the lock.
 * @w: the node passed to the lock or the successful try.
 *
 * Return true when no other thread waited: the lock is then free.
 * The unlock returns only when no other thread touches @w any more.
 * Right after its unlock, the holder may free the memory of the lock,
 * when no other thread is queued on it or will lock it.
 */
static inline
bool cds_fair_mutex_unlock(struct cds_fair_mutex *t, struct cds_fair_mutex_node *w)
{
	if (__cds_fair_mutex_bounded(t))
		return __cds_fair_mutex_bw_unlock(&t->u.bw, &w->u.bw);
	return __cds_fair_mutex_fifo_unlock(&t->u.fifo, &w->u.fifo);
}

#ifdef __cplusplus
}
#endif

#endif /* _URCU_FAIR_MUTEX_H */
