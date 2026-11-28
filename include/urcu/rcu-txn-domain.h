// SPDX-FileCopyrightText: 2022-2026 Mathieu Desnoyers <mathieu.desnoyers@efficios.com>
//
// SPDX-License-Identifier: MIT

#ifndef _URCU_RCU_TXN_DOMAIN_H
#define _URCU_RCU_TXN_DOMAIN_H

/*
 * The RCU domain of the transaction descriptors.
 *
 * A reader which finds a parked proxy in a slot reads two words of the
 * transaction block which owns it, within a section of this domain
 * (urcu_txn_sw_resolve() in <urcu/rcu-txn-sw.h>).  Today the block is
 * freed after a grace period of the CALLER's flavor, through call_rcu.  This
 * domain lets the descriptor allocator wait for those readers ITSELF, when the
 * descriptor cache of a CPU is over its limit: it slows a burst of writers
 * down instead of growing the cache without bound.
 *
 * It must be a domain of its own.  The allocator runs inside a read-side
 * critical section of the caller's flavor (every point op holds one), where a
 * synchronize_rcu() of that flavor would never return.  A grace period of this
 * domain waits only for proxy resolutions, which never block.
 *
 * Every read-side critical section of this domain is nested inside one of the
 * caller's flavor.  So a grace period of the caller's flavor also covers this
 * domain, and the steady-state reclaim through call_rcu stays correct.
 *
 * The algorithm is the per-CPU counter RCU of libside
 * (src/lib/librcu/rcu.{h,c}), in its atomic mode only: readers increment the
 * counters of the CPU they run on with a seq_cst atomic, and the grace period
 * uses seq_cst fences.  The rseq + membarrier mode of libside is left out on
 * purpose.  It makes the read side nearly free, but every grace period then
 * sends IPIs to every CPU running the process.  Here the read side runs only
 * when a load finds a proxy, which is rare, and the grace period runs during a
 * burst of writers, where IPIs to every CPU are the cost to avoid.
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
 * Debug builds count the resolve sections each thread is inside, so that a
 * dereference of a transaction descriptor can check it runs within one
 * (urcu_txn_domain_read_held()).
 */
#if defined(DEBUG_RCU) || defined(CONFIG_RCU_DEBUG)
# define URCU_TXN_DOMAIN_READ_NEST
extern DECLARE_URCU_TLS(unsigned int, urcu_txn_domain_read_nest);
#endif

/* Keep each CPU's counters off the lines the hardware prefetches together. */
#define URCU_TXN_DOMAIN_LINE_SIZE	256

struct urcu_txn_domain_count {
	uintptr_t begin;
	uintptr_t end;
};

struct urcu_txn_domain_cpu {
	struct urcu_txn_domain_count count[2];	/* indexed by period */
} __attribute__((__aligned__(URCU_TXN_DOMAIN_LINE_SIZE)));

struct urcu_txn_domain {
	struct urcu_txn_domain_cpu *percpu;	/* NULL: domain disabled */
	int nr_cpus;
	int32_t futex;
	unsigned int period;
	pthread_mutex_t gp_lock;
	unsigned long nr_gp;			/* grace periods run, for tests */
};

/* The one instance, in liburcu-common (src/urcu-txn-domain.c). */
extern struct urcu_txn_domain urcu_txn_domain;

struct urcu_txn_domain_read_state {
	struct urcu_txn_domain_count *count;	/* NULL: domain disabled */
};

/*
 * Wake up urcu_txn_domain_synchronize().  Called concurrently from many
 * threads.
 */
static inline
void urcu_txn_domain_wake_up_gp(struct urcu_txn_domain *d)
{
	if (caa_unlikely(uatomic_load(&d->futex, CMM_RELAXED) == -1)) {
		uatomic_store(&d->futex, 0, CMM_RELAXED);
		(void) futex_async(&d->futex, FUTEX_WAKE, 1, NULL, NULL, 0);
	}
}

static inline
void urcu_txn_domain_read_begin(struct urcu_txn_domain *d,
		struct urcu_txn_domain_read_state *rs)
{
	unsigned int period;
	int cpu;

#ifdef URCU_TXN_DOMAIN_READ_NEST
	URCU_TLS(urcu_txn_domain_read_nest)++;
#endif
	/* urcu_txn_domain_init() must have succeeded first. */
	urcu_assert_debug(d->percpu);
	cpu = sched_getcpu();
	if (caa_unlikely(cpu < 0 || cpu >= d->nr_cpus))
		cpu = 0;
	period = uatomic_load(&d->period, CMM_RELAXED);
	rs->count = &d->percpu[cpu].count[period];
	/*
	 * A full fence after the "begin" increment: the contents of the
	 * read-side critical section do not leak before it.  A C11 seq_cst
	 * read-modify-write alone does not order a later non-seq_cst load,
	 * such as the slot reload of urcu_txn_sw_resolve_slow().  The grace
	 * period could then miss this reader while it reloads a proxy.  Pairs
	 * with the fences of the grace period.
	 */
	(void) uatomic_add_return(&rs->count->begin, 1, CMM_SEQ_CST_FENCE);
}

static inline
void urcu_txn_domain_read_end(struct urcu_txn_domain *d,
		struct urcu_txn_domain_read_state *rs)
{
#ifdef URCU_TXN_DOMAIN_READ_NEST
	URCU_TLS(urcu_txn_domain_read_nest)--;
#endif
	/*
	 * A full fence around the "end" increment: the contents of the
	 * read-side critical section do not leak after it, and it is ordered
	 * before the load of the futex word in the wake-up.  Without the
	 * fence, the load can miss a waiter that just set the futex word, and
	 * the waiter sleeps with nobody to wake it.
	 */
	(void) uatomic_add_return(&rs->count->end, 1, CMM_SEQ_CST_FENCE);
	urcu_txn_domain_wake_up_gp(d);
}

/*
 * Is the calling thread within a resolve section?  Always true in a build
 * without the debug count.
 */
static inline
bool urcu_txn_domain_read_held(void)
{
#ifdef URCU_TXN_DOMAIN_READ_NEST
	return URCU_TLS(urcu_txn_domain_read_nest) != 0;
#else
	return true;
#endif
}

/*
 * Wait for every read-side critical section of the domain begun before the
 * call.  Concurrent callers share one grace period.  Must not be called from
 * inside a read-side critical section of the domain.
 *
 * A read-side critical section of the domain must not block, nor wait for a
 * lock that a caller of this function can hold: a retire that steals calls
 * it while holding its pool lock and the caller's own locks.
 */
void urcu_txn_domain_synchronize(void);

/*
 * Allocate the domain's per-CPU counters.  Returns 0, or -ENOMEM.  It is
 * idempotent and thread-safe.  The library tries it at load time.  Call it
 * before the domain's first use, and stop on an error: the domain has no
 * other mode.  urcu_txn_sw_setup() calls it.
 */
int urcu_txn_domain_init(void);

#ifdef __cplusplus
}
#endif

#endif /* _URCU_RCU_TXN_DOMAIN_H */
