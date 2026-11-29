// SPDX-FileCopyrightText: 2022-2026 Mathieu Desnoyers <mathieu.desnoyers@efficios.com>
//
// SPDX-License-Identifier: MIT

/*
 * The read side of the shared transaction descriptor cache: grace period
 * and per-CPU counters.  See <urcu/rcu-txn-cache.h>.
 *
 * Ported from libside (src/lib/librcu/rcu.c), atomic mode only: the read side
 * increments its counters with an atomic and a full fence, and every barrier
 * of the grace period below is a seq_cst fence (cmm_smp_mb).  The letters (A)
 * to (H) name the same barriers as in libside.  (A) is the fence after the
 * "begin" increment of urcu_txn_cache_read_begin().  (B) and (F) are both
 * the fence after the "end" increment of urcu_txn_cache_read_end().  (B)
 * orders the section before the increment, and (F) orders the increment
 * before the futex load of the wake-up.
 */

#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#ifndef _LGPL_SOURCE
#define _LGPL_SOURCE		/* urcu-wait.h uses the static wfstack API */
#endif

#include <errno.h>
#include <poll.h>		/* urcu-wait.h */
#include <stdbool.h>
#include <stdlib.h>
#include <urcu/assert.h>
#include <string.h>
#include <pthread.h>

#include <urcu/rcu-txn-cache.h>
#include "compat-smp.h"

#ifdef URCU_TXN_CACHE_READ_NEST
DEFINE_URCU_TLS(unsigned int, urcu_txn_cache_read_nest);
#endif
#include "urcu-wait.h"

struct urcu_txn_cache_rcu urcu_txn_cache_rcu = {
	.gp_lock = PTHREAD_MUTEX_INITIALIZER,
};

/* Wait/wakeup scheme with single waiter/many wakers. */
static
void wait_gp_prepare(struct urcu_txn_cache_rcu *d)
{
	uatomic_store(&d->futex, -1, CMM_RELAXED);
	/*
	 * This memory barrier (H) pairs with memory barrier (F).  It orders
	 * the store to the futex before the loads of the readers' counters,
	 * so those loads do not leak outside of futex state -1.
	 */
	cmm_smp_mb();
}

static
void wait_gp_end(struct urcu_txn_cache_rcu *d)
{
	/*
	 * This memory barrier (G) pairs with memory barrier (F).  It orders
	 * the loads of the readers' counters before the store to the futex.
	 */
	cmm_smp_mb();
	uatomic_store(&d->futex, 0, CMM_RELAXED);
}

static
void wait_gp(struct urcu_txn_cache_rcu *d)
{
	/*
	 * This memory barrier (G) pairs with memory barrier (F).  It orders
	 * the loads of the readers' counters before the load of the futex.
	 */
	cmm_smp_mb();
	while (uatomic_load(&d->futex, CMM_RELAXED) == -1) {
		if (!futex_async(&d->futex, FUTEX_WAIT, -1, NULL, NULL, 0)) {
			/* Spurious wake-up, or the state changed: re-check. */
			continue;
		}
		switch (errno) {
		case EAGAIN:
			/* Value already changed. */
			return;
		case EINTR:
			/* Retry if interrupted by a signal. */
			break;
		default:
			/* Unexpected error. */
			abort();
		}
	}
}

/* @active_readers is an input/output parameter. */
static
void check_active_readers(struct urcu_txn_cache_rcu *d, bool *active_readers)
{
	uintptr_t sum[2] = { 0, 0 };	/* begin - end */
	int i;

	/*
	 * Acquire: a reader's "end" increment releases its section.  Seeing
	 * it here orders the section before whatever follows the grace
	 * period, such as the reuse of a block.  The fences of the grace
	 * period already give that order, but ThreadSanitizer does not model
	 * fences.  It would report each reuse as a race with the reader.  The
	 * acquire costs only on the grace period's slow path, not on the read
	 * side.  See doc/litmus/TXN-cache-end.litmus and
	 * TXN-cache-end+relaxed.litmus.
	 */
	for (i = 0; i < d->nr_cpus; i++) {
		struct urcu_txn_cache_rcu_cpu *c = &d->percpu[i];

		if (active_readers[0])
			sum[0] -= uatomic_load(&c->count[0].end, CMM_ACQUIRE);
		if (active_readers[1])
			sum[1] -= uatomic_load(&c->count[1].end, CMM_ACQUIRE);
	}

	/*
	 * This memory barrier (C) pairs with either of memory barriers (A)
	 * or (B) (one is sufficient).
	 *
	 * Read the end counts before the begin counts.  So we never see an
	 * "end" without its "begin": "begin" is always incremented before
	 * "end", as (A) or (B) guarantee.
	 */
	cmm_smp_mb();

	for (i = 0; i < d->nr_cpus; i++) {
		struct urcu_txn_cache_rcu_cpu *c = &d->percpu[i];

		if (active_readers[0])
			sum[0] += uatomic_load(&c->count[0].begin, CMM_RELAXED);
		if (active_readers[1])
			sum[1] += uatomic_load(&c->count[1].begin, CMM_RELAXED);
	}
	if (active_readers[0])
		active_readers[0] = sum[0];
	if (active_readers[1])
		active_readers[1] = sum[1];
}

/*
 * Wait for the previous period to have no active readers.
 *
 * @active_readers is an input/output parameter.
 */
static
void wait_for_prev_period_readers(struct urcu_txn_cache_rcu *d,
		bool *active_readers)
{
	unsigned int prev_period = d->period ^ 1;

	/*
	 * If a prior scan already observed that no readers are present for
	 * the previous period, there is no need to scan again.
	 */
	if (!active_readers[prev_period])
		return;
	/*
	 * Wait for the sums of the CPU begin/end counts to match for the
	 * previous period.
	 */
	for (;;) {
		wait_gp_prepare(d);
		check_active_readers(d, active_readers);
		if (!active_readers[prev_period]) {
			wait_gp_end(d);
			break;
		}
		wait_gp(d);
	}
}

/*
 * One grace period, from a fresh state.
 *
 * The grace period completes when it observes that there are no active
 * readers within each of the periods.
 *
 * The active_readers state is initially true for each period, until the
 * grace period observes that no readers are present for that period, at
 * which point it becomes false.  Called with gp_lock held.
 */
static
void urcu_txn_cache_gp(struct urcu_txn_cache_rcu *d)
{
	bool active_readers[2] = { true, true };

	/*
	 * This memory barrier (D) pairs with memory barriers (A) and (B) on
	 * the read side.
	 *
	 * It orders prior loads and stores before the loads of the readers'
	 * "end"/"begin" counts.  So read-side critical sections which exist
	 * after the grace period completes are ordered after loads and stores
	 * performed before it.
	 */
	cmm_smp_mb();

	check_active_readers(d, active_readers);
	if (!active_readers[0] && !active_readers[1])
		goto end;

	wait_for_prev_period_readers(d, active_readers);
	/*
	 * If the scan found no readers in the current period either, the
	 * grace period completes immediately.
	 */
	if (!active_readers[d->period])
		goto end;

	/*
	 * Flip period: 0 -> 1, 1 -> 0.  gp_lock makes this the only writer,
	 * so a load and a store do what libside's atomic XOR does.
	 */
	uatomic_store(&d->period, d->period ^ 1, CMM_RELAXED);

	wait_for_prev_period_readers(d, active_readers);
end:
	/*
	 * This memory barrier (E) pairs with memory barriers (A) and (B) on
	 * the read side.
	 *
	 * It orders the loads of the readers' "end"/"begin" counts before the
	 * loads and stores that follow.  So read-side critical sections which
	 * existed before the grace period are ordered before loads and stores
	 * performed after it.
	 */
	cmm_smp_mb();
	uatomic_inc(&d->nr_gp, CMM_RELAXED);
}

/*
 * Callers waiting for the grace period that the first of them runs.
 * Shared as in the liburcu flavors (synchronize_rcu() in src/urcu.c):
 * libside does not need it.
 */
static DEFINE_URCU_WAIT_QUEUE(gp_waiters);

void urcu_txn_cache_synchronize(void)
{
	struct urcu_txn_cache_rcu *d = &urcu_txn_cache_rcu;
	DEFINE_URCU_WAIT_NODE(wait, URCU_WAIT_WAITING);
	struct urcu_waiters waiters;
	bool active_readers[2] = { true, true };

	/*
	 * Fast path, from libside: with memory barriers (D) and (E) around
	 * one scan of all CPUs for both periods, no reader accounted for is
	 * a grace period by itself.
	 */
	cmm_smp_mb();					/* (D) */
	check_active_readers(d, active_readers);
	if (!active_readers[0] && !active_readers[1]) {
		cmm_smp_mb();				/* (E) */
		return;
	}

	/*
	 * Share the grace period with concurrent callers.  Join the queue.
	 * Only the first caller in it runs a grace period; the others wait
	 * to be woken.  The memory barrier implied by urcu_wait_add() orders
	 * each caller's prior accesses before its insertion, and the wakeup
	 * comes after the leader's barrier (E).
	 */
	if (urcu_wait_add(&gp_waiters, &wait) != 0) {
		urcu_adaptative_busy_wait(&wait);
		return;
	}
	urcu_wait_set_state(&wait, URCU_WAIT_RUNNING);

	pthread_mutex_lock(&d->gp_lock);
	/*
	 * Take every caller queued so far.  The grace period below starts
	 * after this, from a fresh state: the scan above may be older than a
	 * waiter's call, so its result does not cover that waiter.
	 */
	urcu_move_waiters(&waiters, &gp_waiters);
	urcu_txn_cache_gp(d);
	pthread_mutex_unlock(&d->gp_lock);

	urcu_wake_all_waiters(&waiters);
}

static pthread_mutex_t urcu_txn_cache_rcu_ref_lock = PTHREAD_MUTEX_INITIALIZER;
static unsigned long urcu_txn_cache_rcu_refcount;	/* under ref_lock */

int urcu_txn_cache_rcu_get(void)
{
	struct urcu_txn_cache_rcu *d = &urcu_txn_cache_rcu;
	struct urcu_txn_cache_rcu_cpu *percpu;
	int n, ret = 0;

	pthread_mutex_lock(&urcu_txn_cache_rcu_ref_lock);
	if (urcu_txn_cache_rcu_refcount)
		goto take;
	n = get_possible_cpus_array_len();
	if (n < 1)
		n = 1;
	/* Aligned, so that each CPU's counters sit on lines of their own. */
	if (posix_memalign((void **) &percpu, URCU_TXN_CACHE_LINE_SIZE,
			(size_t) n * sizeof(*percpu))) {
		ret = -ENOMEM;
		goto end;
	}
	memset(percpu, 0, (size_t) n * sizeof(*percpu));
	d->nr_cpus = n;
	uatomic_store(&d->percpu, percpu, CMM_RELEASE);
take:
	urcu_txn_cache_rcu_refcount++;
end:
	pthread_mutex_unlock(&urcu_txn_cache_rcu_ref_lock);
	return ret;
}

void urcu_txn_cache_rcu_put(void)
{
	struct urcu_txn_cache_rcu *d = &urcu_txn_cache_rcu;
	struct urcu_txn_cache_rcu_cpu *percpu = NULL;

	pthread_mutex_lock(&urcu_txn_cache_rcu_ref_lock);
	urcu_posix_assert(urcu_txn_cache_rcu_refcount);
	if (!--urcu_txn_cache_rcu_refcount) {
		percpu = d->percpu;
		uatomic_store(&d->percpu, NULL, CMM_RELAXED);
		d->nr_cpus = 0;
	}
	pthread_mutex_unlock(&urcu_txn_cache_rcu_ref_lock);
	free(percpu);
}
