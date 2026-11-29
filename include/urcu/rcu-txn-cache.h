// SPDX-FileCopyrightText: 2022-2026 Mathieu Desnoyers <mathieu.desnoyers@efficios.com>
//
// SPDX-License-Identifier: MIT

#ifndef _URCU_RCU_TXN_CACHE_H
#define _URCU_RCU_TXN_CACHE_H

/*
 * The read side of the shared transaction descriptor cache.
 *
 * The SW engine keeps retired descriptor blocks in a cache that all threads
 * share (urcu_txn_sw_retire() in src/urcu-txn.c).  A reader which finds a
 * parked proxy in a slot reads two words of the block which owns it, within
 * a read section of the cache (urcu_txn_sw_resolve() in <urcu/rcu-txn-sw.h>).
 * Normally a block is reused after a grace period of the CALLER's flavor,
 * through call_rcu.  The cache's own grace period lets a retire wait for
 * those readers ITSELF, when the cache of a CPU is over its limit.  This
 * slows a burst of writers down instead of growing the cache without bound.
 *
 * It needs an RCU of its own.  A retire runs inside a read-side critical
 * section of the caller's flavor.  The Fractal Trie holds one across each
 * point operation.  A synchronize_rcu() of that flavor would never return
 * there.  A grace period of the cache waits only for proxy resolutions,
 * which never block.
 *
 * Every read section of the cache is nested inside a read-side critical
 * section of the caller's flavor.  So a grace period of the caller's flavor
 * also covers the cache's readers, and the steady-state reclaim through
 * call_rcu stays correct.
 *
 * This is not the escalation domain of the MCAS front-end
 * (struct urcu_txn_domain in <urcu/rcu-txn.h>), which is about locking.
 *
 * The algorithm is the per-CPU counter RCU of libside
 * (src/lib/librcu/rcu.{h,c}), in its atomic mode only.  Readers increment
 * the counters of the CPU they run on with an atomic followed by a full
 * fence.  The grace period uses seq_cst fences.  The rseq + membarrier mode
 * of libside is left out on purpose.  It makes the read side nearly free,
 * but every grace period then sends IPIs to every CPU running the process.
 * Here the read side is rare: it runs only when a load finds a proxy.  The
 * grace period runs during a burst of writers, where IPIs to every CPU are
 * the cost to avoid.
 *
 * No thread registration: a reader counts on the counters of the CPU it runs
 * on, and may end its section on another CPU.  The grace period sums the
 * begin and end counts over all CPUs.
 */

#ifndef _GNU_SOURCE
#define _GNU_SOURCE		/* sched_getcpu */
#endif
#include <sched.h>
#include <stdbool.h>
#include <stdint.h>
#include <pthread.h>
#include <urcu/compiler.h>
#include <urcu/arch.h>
#include <urcu/uatomic.h>
#include <urcu/futex.h>
#include <urcu/config.h>
#include <urcu/tls-compat.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Debug builds count the read sections each thread is inside, so that a
 * dereference of a transaction descriptor can check it runs within one
 * (urcu_txn_cache_read_held()).
 */
#if defined(DEBUG_RCU) || defined(CONFIG_RCU_DEBUG)
# define URCU_TXN_CACHE_READ_NEST
extern DECLARE_URCU_TLS(unsigned int, urcu_txn_cache_read_nest);
#endif

/* Keep each CPU's counters off the lines the hardware prefetches together. */
#define URCU_TXN_CACHE_LINE_SIZE	256

struct urcu_txn_cache_rcu_count {
	uintptr_t begin;
	uintptr_t end;
};

struct urcu_txn_cache_rcu_cpu {
	struct urcu_txn_cache_rcu_count count[2];	/* indexed by period */
} __attribute__((__aligned__(URCU_TXN_CACHE_LINE_SIZE)));

struct urcu_txn_cache_rcu {
	struct urcu_txn_cache_rcu_cpu *percpu;	/* NULL: no reference held */
	int nr_cpus;
	int32_t futex;
	unsigned int period;
	pthread_mutex_t gp_lock;
	unsigned long nr_gp;			/* grace periods run, for tests */
};

/* The one instance, in liburcu-common (src/urcu-txn-cache.c). */
extern struct urcu_txn_cache_rcu urcu_txn_cache_rcu;

struct urcu_txn_cache_read_state {
	struct urcu_txn_cache_rcu_count *count;	/* the CPU's counters */
};

/*
 * Wake up urcu_txn_cache_synchronize().  Called concurrently from many
 * threads.
 */
static inline
void urcu_txn_cache_wake_up_gp(struct urcu_txn_cache_rcu *d)
{
	if (caa_unlikely(uatomic_load(&d->futex, CMM_RELAXED) == -1)) {
		uatomic_store(&d->futex, 0, CMM_RELAXED);
		(void) futex_async(&d->futex, FUTEX_WAKE, 1, NULL, NULL, 0);
	}
}

static inline
void urcu_txn_cache_read_begin(struct urcu_txn_cache_rcu *d,
		struct urcu_txn_cache_read_state *rs)
{
	unsigned int period;
	int cpu;

#ifdef URCU_TXN_CACHE_READ_NEST
	URCU_TLS(urcu_txn_cache_read_nest)++;
#endif
	/* Some user must hold a reference (urcu_txn_cache_rcu_get()). */
	urcu_assert_debug(d->percpu);
	cpu = sched_getcpu();
	if (caa_unlikely(cpu < 0 || cpu >= d->nr_cpus))
		cpu = 0;
	period = uatomic_load(&d->period, CMM_RELAXED);
	rs->count = &d->percpu[cpu].count[period];
	/*
	 * (A): a full fence after the "begin" increment.  The contents of the
	 * read section do not leak before it.  A C11 seq_cst read-modify-write
	 * alone does not order a later non-seq_cst load, such as the slot
	 * reload of urcu_txn_sw_resolve_slow().  The grace period could then
	 * miss this reader while it reloads a proxy.  Pairs with the fences
	 * of urcu_txn_cache_synchronize().  See
	 * doc/litmus/TXN-cache-begin.litmus.
	 */
	(void) uatomic_add_return(&rs->count->begin, 1, CMM_SEQ_CST_FENCE);
}

static inline
void urcu_txn_cache_read_end(struct urcu_txn_cache_rcu *d,
		struct urcu_txn_cache_read_state *rs)
{
#ifdef URCU_TXN_CACHE_READ_NEST
	URCU_TLS(urcu_txn_cache_read_nest)--;
#endif
	/*
	 * (B), (F): a full fence after the "end" increment.  The contents of
	 * the read section do not leak after it.  The increment is ordered
	 * before the load of the futex word in the wake-up.  Without the
	 * fence, that load can miss a waiter which just set the futex word: a
	 * lost wakeup.  See doc/litmus/TXN-cache-end.litmus for (B), and
	 * TXN-cache-wakeup.litmus for (F).
	 */
	(void) uatomic_add_return(&rs->count->end, 1, CMM_SEQ_CST_FENCE);
	urcu_txn_cache_wake_up_gp(d);
}

/*
 * Return true if the calling thread is within a read section of the cache.
 * Without the debug count, always return true.
 */
static inline
bool urcu_txn_cache_read_held(void)
{
#ifdef URCU_TXN_CACHE_READ_NEST
	return URCU_TLS(urcu_txn_cache_read_nest) != 0;
#else
	return true;
#endif
}

/*
 * Wait for every read section of the cache begun before the
 * call.  Concurrent callers share one grace period.  Must not be called from
 * inside a read section of the cache.
 *
 * A read section of the cache must not block.  It must not wait for a lock
 * that a caller of this function can hold either.  A retire that steals
 * calls this function with its pool lock held, and with the caller's own
 * locks.
 */
void urcu_txn_cache_synchronize(void);

/*
 * Take a reference on the cache's read side.  The first reference allocates
 * its per-CPU counters.  Return 0, or -ENOMEM with no reference taken.
 * There is no fallback without the counters, so the caller must stop on an
 * error.  urcu_txn_cache_get() calls this.
 *
 * urcu_txn_cache_rcu_put() drops the reference.  The last one frees the
 * counters.  By then, no thread may be in a read section of the cache or
 * waiting for its grace period.
 */
int urcu_txn_cache_rcu_get(void);
void urcu_txn_cache_rcu_put(void);

#ifdef __cplusplus
}
#endif

#endif /* _URCU_RCU_TXN_CACHE_H */
