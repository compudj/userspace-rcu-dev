// SPDX-FileCopyrightText: 2026 Mathieu Desnoyers <mathieu.desnoyers@efficios.com>
//
// SPDX-License-Identifier: LGPL-2.1-or-later

/*
 * urcu-txn: shared library state of the RCU transaction engines.
 *
 * The engines themselves -- <urcu/rcu-txn-mcas.h> (concurrent MCAS) and
 * <urcu/rcu-txn-sw.h> (single-updater) -- are header-inline.  What lives here
 * is their only shared MUTABLE state: one per-CPU size-classed descriptor slab
 * per engine (<urcu/rcu-txn-slab.h>), plus the constructor initializing both.
 *
 * Defining the instances once, in liburcu-common, makes every TU that includes
 * an engine header share one slab per engine: freelists recycle blocks across
 * TUs and the arena footprint (nclass x ncpu) is paid once per process.  A
 * header-static definition would instead hand each including TU its own arenas
 * and superblocks -- cross-TU frees would still be safe (origin-arena lookup
 * from the superblock header), but nothing would ever share.
 *
 * Running the constructor here also narrows the init-ordering window: an ELF
 * object's dependencies are initialized before it, so any application or
 * library constructor that commits a transaction finds the slabs already
 * initialized when linked against the shared liburcu-common.  (Under static
 * linking the ordering among archive members and application TUs is weaker; a
 * transaction committed before this constructor runs simply sees the slab
 * disabled and falls back to exact posix_memalign blocks.)
 */

#ifndef _GNU_SOURCE
#define _GNU_SOURCE		/* sched_getcpu (rcu-txn-slab.h) */
#endif
#ifndef _LGPL_SOURCE
#define _LGPL_SOURCE
#endif

#include <errno.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <urcu/assert.h>
#include <pthread.h>
#include <urcu/rcu-txn-sw.h>
#include <urcu/rcu-txn-mcas.h>	/* engine layer only (flavor-free) */
#include <urcu/rcu-txn-cache.h>
#include "compat-smp.h"
#include "urcu-getenv.h"

struct urcu_slab urcu_txn_sw_slab;
struct urcu_slab urcu_txn_slab;

/* Byte size per record-count class; filled at init, must outlive the slab. */
static size_t urcu_txn_sw_slab_bytes[URCU_TXN_SW_SLAB_NCLASS];
static size_t urcu_txn_slab_bytes[URCU_TXN_SLAB_NCLASS];

static __attribute__((constructor))
void urcu_txn_slab_ctor(void)
{
	int i;

	/*
	 * On 32-bit, leave the slabs disabled: their address space grows
	 * with the number of CPUs (see <urcu/rcu-txn-slab.h>).
	 */
#if (CAA_BITS_PER_LONG == 32)
	return;
#endif
	/* URCU_TXN_NO_CACHE: leave the slabs disabled. */
	if (urcu_secure_getenv("URCU_TXN_NO_CACHE"))
		return;
	for (i = 0; i < URCU_TXN_SW_SLAB_NCLASS; i++)
		urcu_txn_sw_slab_bytes[i] =
				urcu_txn_sw_blocksize(urcu_txn_sw_slab_rc[i]);
	urcu_slab_init(&urcu_txn_sw_slab, urcu_txn_sw_slab_bytes,
			URCU_TXN_SW_SLAB_NCLASS, "txn_sw");
	for (i = 0; i < URCU_TXN_SLAB_NCLASS; i++)
		urcu_txn_slab_bytes[i] =
				urcu_txn_blocksize(urcu_txn_slab_rc[i]);
	urcu_slab_init(&urcu_txn_slab, urcu_txn_slab_bytes,
			URCU_TXN_SLAB_NCLASS, "txn");
}

/* See urcu_txn_in_fallback(): the invariant this exists to let embedders assert. */
__thread int urcu_txn_fb_depth;

/*
 * See urcu_txn_sw_resolve() and "Readers and reclaim" in <urcu/rcu-txn-sw.h>.
 *
 * The caller's proxy may be stale: its block may already serve another
 * transaction.  So load the slot again within the resolve section, and
 * resolve what it holds then.  If the slot is settled now, this
 * load-acquire orders the caller's later loads after it.  A proxy gets the
 * same from the load-acquire of its selector (urcu_txn_sw_proxy_get).
 */
void *urcu_txn_sw_resolve_slow(void **slot, uintptr_t tag)
{
	struct urcu_txn_cache_read_state rs;
	void *v;

	urcu_txn_cache_read_begin(&urcu_txn_cache_rcu, &rs);
	v = uatomic_load(slot, CMM_ACQUIRE);
	if (urcu_txn_sw_is_proxy(v, tag))
		v = urcu_txn_sw_proxy_get((const struct urcu_txn_sw_proxy *)
				((uintptr_t) v & ~tag));
	urcu_txn_cache_read_end(&urcu_txn_cache_rcu, &rs);
	return v;
}

/*
 * Retired descriptor blocks (urcu_txn_sw_retire).
 *
 * A committed transaction that parked proxies retires its block: a reader may
 * still hold one of its proxies.  Readers only dereference a proxy within a
 * read section of the cache (<urcu/rcu-txn-cache.h>), and every one sits
 * inside a read-side critical section of the caller's flavor.  So either
 * grace period makes the block reusable:
 *
 *   - Steady state: a per-CPU pool gathers retired blocks into batches.  A
 *     full batch is handed to the caller flavor's call_rcu().  The callback
 *     only marks the batch done.  The next retire on that pool frees the
 *     blocks of every done batch to the slab.  The callback never frees a
 *     block, so it never races with a steal.
 *
 *   - Burst: when a pool holds more pending bytes than the limit, the
 *     retiring thread steals.  It waits for one cache grace period, then frees
 *     every pending block of the pool at once.  The pool lets go of a stolen
 *     batch, and its callback frees the batch record (struct
 *     urcu_txn_sw_batch, not the blocks it listed).  This bounds the memory
 *     that retired descriptors hold when the caller flavor's grace periods are
 *     slow, e.g. under QSBR with a thread that does not report quiescent
 *     states.
 *
 * The limit is a mutation burst limiter.  It trades cache footprint for
 * synchronization.  A smaller one steals more often, and each steal makes a
 * writer wait for a cache grace period.  A larger one lets retired blocks
 * pile up while the flavor's grace periods lag.  Writers then work on cold
 * memory.  The default, 16 KiB per CPU, is the smallest one that showed no
 * cost in test_urcu_ft.
 *
 * A batch holds blocks retired with one call_rcu() function only: a grace
 * period of one flavor does not cover the readers of another.
 *
 * doc/litmus/TXN-recycle.litmus checks the steady state, and
 * TXN-steal.litmus the burst.  TXN-reuse+monotonic.litmus checks that a
 * reused block is reset before its install.
 *
 * Bounds.  Each pool holds, besides the pending bytes the limit caps:
 *   - an open batch of at most URCU_TXN_SW_BATCH - 1 blocks, until a retire
 *     fills it, a steal runs, or the last reference drains the cache
 *     (urcu_txn_cache_put()).  rcu_barrier() does not free it;
 *   - batches whose callback ran, until the next retire on that pool reaps
 *     them;
 *   - the batch record of each stolen batch, about 300 bytes per 32
 *     blocks, until its callback runs and frees it.
 *
 * The records that wait for a callback are capped process-wide (the
 * in-flight limit, 1024 by default).  At the cap, a retire steals instead
 * of handing a batch to call_rcu().  It does so when the open batch fills,
 * and when the open batch holds blocks of another flavor.  So while the
 * caller flavor's grace periods stall, the steal bounds the blocks and the
 * cap bounds the records.  The count is global, not per pool: a callback
 * may run after the last urcu_txn_cache_put() freed the pools.
 *
 * The cap is soft.  Each pool tests and raises the count under its own
 * lock.  Pools that test it at once can each pass it by one record, so the
 * count can exceed the cap by nr_pools - 1.  The cap also couples the
 * flavors.  Once one flavor whose callbacks stall fills it, every full
 * batch of every flavor steals.  That costs one cache grace period per 32
 * retires on each pool.
 */
#define URCU_TXN_SW_BATCH	32

/* urcu_txn_sw_batch.state */
enum {
	URCU_TXN_SW_BATCH_QUEUED = 0,	/* handed to call_rcu(), on pool->queued */
	URCU_TXN_SW_BATCH_DONE,		/* the callback ran */
	URCU_TXN_SW_BATCH_STOLEN,	/* blocks freed by a steal, unlinked */
};

struct urcu_txn_sw_batch {
	struct rcu_head head;
	struct urcu_txn_sw_batch *next;	/* on queued or free_batches */
	void (*call_rcu_fn)(struct rcu_head *, void (*)(struct rcu_head *));
	int state;				/* URCU_TXN_SW_BATCH_* */
	unsigned int nr;
	size_t bytes;
	struct urcu_txn_sw_block *blk[URCU_TXN_SW_BATCH];
};

struct urcu_txn_sw_pool {
	pthread_mutex_t lock;
	struct urcu_txn_sw_batch *open;		/* being filled */
	struct urcu_txn_sw_batch *queued;	/* handed to call_rcu() */
	struct urcu_txn_sw_batch *free_batches;	/* batch records to reuse */
	size_t pending;				/* bytes of blocks not yet freed */
} __attribute__((aligned(CAA_CACHE_LINE_SIZE)));

static struct urcu_txn_sw_pool *urcu_txn_sw_pools;
static int urcu_txn_sw_nr_pools;
static size_t urcu_txn_cache_limit = 16UL << 10;	/* bytes per CPU; 0: none */
static unsigned long urcu_txn_cache_steals;
/* Batch records handed to call_rcu() whose callback has not run yet. */
static unsigned long urcu_txn_cache_in_flight_records;
static unsigned long urcu_txn_cache_in_flight_max = 1024;	/* 0: none */

static pthread_mutex_t urcu_txn_cache_ref_lock = PTHREAD_MUTEX_INITIALIZER;
static unsigned long urcu_txn_cache_refcount;	/* under ref_lock */
static bool urcu_txn_cache_env_read;			/* under ref_lock */

int urcu_txn_cache_get(void)
{
	struct urcu_txn_sw_pool *pools;
	const char *env;
	int i, n, ret;

	pthread_mutex_lock(&urcu_txn_cache_ref_lock);
	if (urcu_txn_cache_refcount) {
		urcu_txn_cache_refcount++;
		pthread_mutex_unlock(&urcu_txn_cache_ref_lock);
		return 0;
	}
	if (!urcu_txn_cache_env_read) {
		urcu_txn_cache_env_read = true;
		env = urcu_secure_getenv("URCU_TXN_CACHE_LIMIT");
		if (env)
			urcu_txn_cache_set_limit(strtoul(env, NULL, 0));
	}
	ret = urcu_txn_cache_rcu_get();
	if (ret)
		goto end;
	n = get_possible_cpus_array_len();
	if (n < 1)
		n = 1;
	if (posix_memalign((void **) &pools, CAA_CACHE_LINE_SIZE,
			(size_t) n * sizeof(*pools))) {
		urcu_txn_cache_rcu_put();
		ret = -ENOMEM;
		goto end;
	}
	for (i = 0; i < n; i++) {
		struct urcu_txn_sw_pool *p = &pools[i];

		pthread_mutex_init(&p->lock, NULL);
		p->open = p->queued = p->free_batches = NULL;
		p->pending = 0;
	}
	urcu_txn_sw_nr_pools = n;
	uatomic_store(&urcu_txn_sw_pools, pools, CMM_RELEASE);
	urcu_txn_cache_refcount = 1;
end:
	pthread_mutex_unlock(&urcu_txn_cache_ref_lock);
	return ret;
}

void urcu_txn_cache_put(void)
{
	struct urcu_txn_sw_pool *pools;
	int i;

	pthread_mutex_lock(&urcu_txn_cache_ref_lock);
	urcu_posix_assert(urcu_txn_cache_refcount);
	if (--urcu_txn_cache_refcount) {
		pthread_mutex_unlock(&urcu_txn_cache_ref_lock);
		return;
	}
	/*
	 * The last reference: no commit can run any more.  Free every
	 * retired block, then the pools.  A batch record that a pending
	 * callback still owns is marked stolen: that callback frees it, and
	 * touches no pool.
	 */
	urcu_txn_cache_drain();
	pools = urcu_txn_sw_pools;
	for (i = 0; i < urcu_txn_sw_nr_pools; i++)
		pthread_mutex_destroy(&pools[i].lock);
	uatomic_store(&urcu_txn_sw_pools, NULL, CMM_RELAXED);
	urcu_txn_sw_nr_pools = 0;
	free(pools);
	urcu_txn_cache_rcu_put();
	pthread_mutex_unlock(&urcu_txn_cache_ref_lock);
}

size_t urcu_txn_cache_get_limit(void)
{
	return uatomic_load(&urcu_txn_cache_limit, CMM_RELAXED);
}

void urcu_txn_cache_set_limit(size_t bytes)
{
	uatomic_store(&urcu_txn_cache_limit, bytes, CMM_RELAXED);
}

unsigned long urcu_txn_cache_steal_count(void)
{
	return uatomic_load(&urcu_txn_cache_steals, CMM_RELAXED);
}

size_t urcu_txn_cache_pending(void)
{
	struct urcu_txn_sw_pool *pools =
		uatomic_load(&urcu_txn_sw_pools, CMM_ACQUIRE);
	size_t sum = 0;
	int i;

	if (!pools)
		return 0;	/* before a successful setup */
	for (i = 0; i < urcu_txn_sw_nr_pools; i++)
		sum += uatomic_load(&pools[i].pending, CMM_RELAXED);
	return sum;
}

/*
 * call_rcu() callback: the batch's grace period has elapsed.  Mark it done,
 * for the pool's next reap.  A steal may have taken the batch first.  Then
 * its blocks are already freed and the pool no longer knows it.  The
 * callback frees the batch record itself.
 */
static void urcu_txn_sw_batch_done(struct rcu_head *head)
{
	struct urcu_txn_sw_batch *b = caa_container_of(head,
			struct urcu_txn_sw_batch, head);

	uatomic_dec(&urcu_txn_cache_in_flight_records);
	if (uatomic_xchg(&b->state, URCU_TXN_SW_BATCH_DONE) ==
			URCU_TXN_SW_BATCH_STOLEN)
		free(b);
}

/*
 * A drain chains the blocks it takes through their rcu_head, which a retired
 * block no longer uses: it is in no call_rcu() queue.
 */
static inline struct urcu_txn_sw_block **urcu_txn_sw_block_chain_next(
		struct urcu_txn_sw_block *blk)
{
	return (struct urcu_txn_sw_block **) &blk->rcu_head.next.next;
}

/*
 * Take the blocks of @b: free them to the slab, or push them on @chain when
 * it is not NULL.  The batch record @b is left as is.
 */
static void urcu_txn_sw_batch_free_blocks(struct urcu_txn_sw_pool *p,
		struct urcu_txn_sw_batch *b, struct urcu_txn_sw_block **chain)
{
	unsigned int i;

	for (i = 0; i < b->nr; i++) {
		struct urcu_txn_sw_block *blk = b->blk[i];

		if (chain) {
			*urcu_txn_sw_block_chain_next(blk) = *chain;
			*chain = blk;
		} else {
			urcu_txn_sw__block_free(blk);
		}
	}
	uatomic_store(&p->pending, p->pending - b->bytes, CMM_RELAXED);
	b->nr = 0;
	b->bytes = 0;
}

static struct urcu_txn_sw_batch *urcu_txn_sw_batch_get(
		struct urcu_txn_sw_pool *p,
		void (*call_rcu_fn)(struct rcu_head *, void (*)(struct rcu_head *)))
{
	struct urcu_txn_sw_batch *b = p->free_batches;

	if (b)
		p->free_batches = b->next;
	else if (!(b = malloc(sizeof(*b))))
		return NULL;
	b->next = NULL;
	b->call_rcu_fn = call_rcu_fn;
	b->state = URCU_TXN_SW_BATCH_QUEUED;
	b->nr = 0;
	b->bytes = 0;
	return b;
}

/* Hand the open batch to its flavor's call_rcu(). */
static void urcu_txn_sw_batch_queue(struct urcu_txn_sw_pool *p)
{
	struct urcu_txn_sw_batch *b = p->open;

	p->open = NULL;
	b->next = p->queued;
	p->queued = b;
	/*
	 * Count the record before the call.  A synchronous call_rcu_fn runs
	 * the callback inside the call, and the callback drops the count.
	 */
	uatomic_inc(&urcu_txn_cache_in_flight_records);
	b->call_rcu_fn(&b->head, urcu_txn_sw_batch_done);
}

/* Free the blocks of every done batch, and keep its record for reuse. */
static void urcu_txn_sw_pool_reap(struct urcu_txn_sw_pool *p)
{
	struct urcu_txn_sw_batch **pb = &p->queued, *b;

	while ((b = *pb) != NULL) {
		if (uatomic_load(&b->state, CMM_ACQUIRE) !=
				URCU_TXN_SW_BATCH_DONE) {
			pb = &b->next;
			continue;
		}
		urcu_txn_sw_batch_free_blocks(p, b, NULL);
		*pb = b->next;
		b->next = p->free_batches;
		p->free_batches = b;
	}
}

/*
 * The pool holds more than the limit: wait for a grace period of the
 * cache's read side, then free every pending block.  No reader can still be
 * dereferencing them: each was retired before the grace period started.
 */
/*
 * Take every pending block of @p, as urcu_txn_sw_batch_free_blocks() does.
 * Call with @p->lock held.  A block may be freed only after a cache grace
 * period which began after it was retired:
 *  - a steal waits for that grace period before this call, and passes a
 *    NULL @chain, so the blocks are freed here;
 *  - a drain passes @chain, then waits for the grace period, then frees
 *    @chain.
 */
static void urcu_txn_sw_pool_free_pending(struct urcu_txn_sw_pool *p,
		struct urcu_txn_sw_block **chain)
{
	struct urcu_txn_sw_batch *b, *next;

	if (p->open)
		urcu_txn_sw_batch_free_blocks(p, p->open, chain);
	/*
	 * Free the blocks of every queued batch, and unlink it.  A batch whose
	 * callback has run keeps its record for reuse.  Any other is now the
	 * callback's: it frees the record when it sees STOLEN.  So the queued
	 * list holds only batches whose blocks are still pending.
	 */
	b = p->queued;
	p->queued = NULL;
	for (; b; b = next) {
		next = b->next;
		urcu_txn_sw_batch_free_blocks(p, b, chain);
		if (uatomic_xchg(&b->state, URCU_TXN_SW_BATCH_STOLEN) ==
				URCU_TXN_SW_BATCH_DONE) {
			b->next = p->free_batches;
			p->free_batches = b;
		}
	}
}

static void urcu_txn_sw_pool_steal(struct urcu_txn_sw_pool *p)
{
	urcu_txn_cache_synchronize();
	uatomic_inc(&urcu_txn_cache_steals);
	urcu_txn_sw_pool_free_pending(p, NULL);
}

void urcu_txn_cache_drain(void)
{
	struct urcu_txn_sw_pool *pools =
		uatomic_load(&urcu_txn_sw_pools, CMM_ACQUIRE);
	struct urcu_txn_sw_block *chain = NULL, *blk;
	int i;

	if (!pools)
		return;
	urcu_assert_debug(!urcu_txn_cache_read_held());
	/*
	 * Take the pending blocks of each pool in turn, under its lock only.
	 * Then one grace period covers them all: each was retired before it
	 * began.  Holding every pool lock across the grace period would do
	 * the same, but one thread would then hold one lock per possible CPU.
	 */
	for (i = 0; i < urcu_txn_sw_nr_pools; i++) {
		struct urcu_txn_sw_pool *p = &pools[i];
		struct urcu_txn_sw_batch *b;

		pthread_mutex_lock(&p->lock);
		urcu_txn_sw_pool_free_pending(p, &chain);
		if (p->open) {
			free(p->open);	/* never queued: no callback owns it */
			p->open = NULL;
		}
		while ((b = p->free_batches) != NULL) {
			p->free_batches = b->next;
			free(b);
		}
		pthread_mutex_unlock(&p->lock);
	}
	if (!chain)
		return;
	urcu_txn_cache_synchronize();
	while ((blk = chain) != NULL) {
		chain = *urcu_txn_sw_block_chain_next(blk);
		urcu_txn_sw__block_free(blk);
	}
}

static bool urcu_txn_sw_in_flight_full(void)
{
	unsigned long max = uatomic_load(&urcu_txn_cache_in_flight_max,
			CMM_RELAXED);

	return max && uatomic_load(&urcu_txn_cache_in_flight_records,
			CMM_RELAXED) >= max;
}

unsigned long urcu_txn_cache_get_in_flight_max(void)
{
	return uatomic_load(&urcu_txn_cache_in_flight_max, CMM_RELAXED);
}

void urcu_txn_cache_set_in_flight_max(unsigned long records)
{
	uatomic_store(&urcu_txn_cache_in_flight_max, records, CMM_RELAXED);
}

unsigned long urcu_txn_cache_in_flight(void)
{
	return uatomic_load(&urcu_txn_cache_in_flight_records, CMM_RELAXED);
}

void urcu_txn_sw_retire(struct urcu_txn_sw_block *blk,
		void (*call_rcu_fn)(struct rcu_head *, void (*)(struct rcu_head *)))
{
	struct urcu_txn_sw_pool *p;
	size_t limit;
	int cpu;

	/*
	 * Never within a resolve section: a steal waits for every section.  A
	 * retire that waits for the pool lock inside one would deadlock with
	 * the stealer that holds it.
	 */
	urcu_assert_debug(!urcu_txn_cache_read_held());
	/* Some user must hold a reference (urcu_txn_cache_get()). */
	urcu_assert_debug(urcu_txn_sw_pools);
	cpu = sched_getcpu();
	if (caa_unlikely(cpu < 0 || cpu >= urcu_txn_sw_nr_pools))
		cpu = 0;
	p = &urcu_txn_sw_pools[cpu];
	pthread_mutex_lock(&p->lock);
	urcu_txn_sw_pool_reap(p);
	if (p->open && p->open->call_rcu_fn != call_rcu_fn) {
		/*
		 * An empty batch needs no grace period of either flavor: give
		 * it the new flavor.  A steal leaves the open batch empty.
		 */
		if (!p->open->nr) {
			p->open->call_rcu_fn = call_rcu_fn;
		} else if (urcu_txn_sw_in_flight_full()) {
			urcu_txn_sw_pool_steal(p);	/* empties p->open */
			p->open->call_rcu_fn = call_rcu_fn;
		} else {
			urcu_txn_sw_batch_queue(p);
		}
	}
	if (!p->open && !(p->open = urcu_txn_sw_batch_get(p, call_rcu_fn))) {
		/*
		 * No memory for a batch record: steal instead.  A steal
		 * allocates nothing.  Its grace period also covers @blk, whose
		 * commit settled before it, so @blk is freed right after.
		 */
		urcu_txn_sw_pool_steal(p);
		pthread_mutex_unlock(&p->lock);
		urcu_txn_sw__block_free(blk);
		return;
	}
	p->open->blk[p->open->nr++] = blk;
	p->open->bytes += urcu_txn_sw_blocksize(blk->cap);
	uatomic_store(&p->pending,
		p->pending + urcu_txn_sw_blocksize(blk->cap), CMM_RELAXED);
	if (p->open->nr == URCU_TXN_SW_BATCH) {
		/*
		 * At the in-flight cap, steal instead of queueing, so that no
		 * new record waits for a callback.
		 */
		if (urcu_txn_sw_in_flight_full())
			urcu_txn_sw_pool_steal(p);
		else
			urcu_txn_sw_batch_queue(p);
	}
	limit = urcu_txn_cache_get_limit();
	if (limit && p->pending > limit)
		urcu_txn_sw_pool_steal(p);
	pthread_mutex_unlock(&p->lock);
}

/*
 * ☠ A DESTRUCTOR CENSUS CANNOT SURVIVE THE FAILURE IT MEASURES.  The regime
 * worth measuring here is the one where the process is SIGKILLed by a memcg --
 * and SIGKILL runs no destructor, so every number this file collects is lost
 * exactly when it matters.  Measured: the 64 GiB arm died with no census at all.
 *
 * So dump on a timer as well.  URCU_CENSUS_MS=N starts a detached thread that
 * prints every N ms; the last line before the kill is then the reading from
 * INSIDE the blowup rather than from the healthy run that survived to exit.
 */
#ifdef URCU_TXN_CENSUS_PERIODIC
#include <pthread.h>

void urcu_txn_census_dump(void);		/* prints whatever is compiled in */

static void *urcu_txn_census_thread(void *arg)
{
	unsigned long ms = (unsigned long) (uintptr_t) arg;

	for (;;) {
		struct timespec ts = {
			.tv_sec = (time_t) (ms / 1000),
			.tv_nsec = (long) (ms % 1000) * 1000000L,
		};

		nanosleep(&ts, NULL);
		urcu_txn_census_dump();
	}
	return NULL;
}

static __attribute__((constructor))
void urcu_txn_census_init(void)
{
	const char *e = getenv("URCU_CENSUS_MS");
	unsigned long ms;
	pthread_attr_t attr;
	pthread_t th;

	if (!e)
		return;
	ms = strtoul(e, NULL, 10);
	if (!ms)
		return;
	pthread_attr_init(&attr);
	pthread_attr_setdetachstate(&attr, PTHREAD_CREATE_DETACHED);
	if (pthread_create(&th, &attr, urcu_txn_census_thread,
			(void *) (uintptr_t) ms))
		fprintf(stderr, "# URCU census thread failed to start\n");
	pthread_attr_destroy(&attr);
	fprintf(stderr, "# URCU census armed: every %lu ms\n", ms);
}
#endif /* URCU_TXN_CENSUS_PERIODIC */

#ifdef URCU_TXN_SEMANTIC_RETRY
unsigned long urcu_txn_sem_wait, urcu_txn_sem_won, urcu_txn_sem_capped;
unsigned long urcu_txn_sem_patience = URCU_TXN_WAIT_PATIENCE;

static __attribute__((constructor))
void urcu_txn_sem_init(void)
{
	const char *e = getenv("URCU_TXN_SEM_PATIENCE");

	if (e)
		urcu_txn_sem_patience = strtoul(e, NULL, 10);
	fprintf(stderr, "# URCU_TXN SEMANTIC RETRY armed: patience=%lu%s\n",
		urcu_txn_sem_patience,
		urcu_txn_sem_patience ? " (back-off)" : " (BLOCKING)");
}

static __attribute__((destructor))
void urcu_txn_sem_report(void)
{
	unsigned long w = uatomic_load(&urcu_txn_sem_wait, CMM_RELAXED);
	unsigned long k = uatomic_load(&urcu_txn_sem_won, CMM_RELAXED);
	unsigned long c = uatomic_load(&urcu_txn_sem_capped, CMM_RELAXED);

	if (!(w | k | c))
		return;
	fprintf(stderr, "# URCU_TXN SEMANTIC RETRY: engaged=%lu won=%lu capped=%lu won%%=%.1f\n",
		w, k, c, 100.0 * (double) k / (double) (w + 1));
}
#endif /* URCU_TXN_SEMANTIC_RETRY */

#ifdef URCU_TXN_DEBUG_ABORT_PLANTED
unsigned long urcu_txn_abort_planted0;
unsigned long urcu_txn_abort_plantedN;
unsigned long urcu_txn_abort_lost_validate;
unsigned long urcu_txn_abort_lost_write;

static __attribute__((destructor))
void urcu_txn_abort_planted_report(void)
{
	unsigned long z = uatomic_load(&urcu_txn_abort_planted0, CMM_RELAXED);
	unsigned long n = uatomic_load(&urcu_txn_abort_plantedN, CMM_RELAXED);

	if (!(z | n))
		return;
	fprintf(stderr, "# URCU_TXN ABORT reclaim: planted==0 (owes NO grace period)=%lu "
		"planted>0 (owes one)=%lu  wasted%%=%.1f\n",
		z, n, 100.0 * (double) z / (double) (z + n + 1));
	fprintf(stderr, "# URCU_TXN ABORT kind: lost a VALIDATE (guard)=%lu lost a WRITE=%lu validate%%=%.1f\n",
		uatomic_load(&urcu_txn_abort_lost_validate, CMM_RELAXED),
		uatomic_load(&urcu_txn_abort_lost_write, CMM_RELAXED),
		100.0 * (double) uatomic_load(&urcu_txn_abort_lost_validate, CMM_RELAXED) /
		(double) (uatomic_load(&urcu_txn_abort_lost_validate, CMM_RELAXED) +
			uatomic_load(&urcu_txn_abort_lost_write, CMM_RELAXED) + 1));
}
#endif /* URCU_TXN_DEBUG_ABORT_PLANTED */

#ifdef URCU_TXN_SETTLE_DELAY
/*
 * Width of the settle delay seam, in cpu_relax spins.  Read once; 0 = inert.
 */
unsigned long urcu_txn_settle_delay_spins;

static __attribute__((constructor))
void urcu_txn_settle_delay_init(void)
{
	const char *e = getenv("URCU_TXN_SETTLE_DELAY_SPINS");

	if (e)
		urcu_txn_settle_delay_spins = strtoul(e, NULL, 10);
	fprintf(stderr, "# URCU_TXN_SETTLE_DELAY armed: spins=%lu\n",
		urcu_txn_settle_delay_spins);
}
#endif /* URCU_TXN_SETTLE_DELAY */

#ifdef URCU_TXN_DEBUG_SETTLE
/*
 * Counters for the settle-premise check (urcu_txn_dbg_parked_check).
 * Diagnostic only, and defined here for the same reason the other engine
 * instances are: one definition in liburcu-common rather than one per TU.
 */
__thread void *urcu_txn_dbg_foreign_slot[URCU_TXN_DBG_FOREIGN_MAX];
__thread void *urcu_txn_dbg_foreign_cur[URCU_TXN_DBG_FOREIGN_MAX];
__thread unsigned int urcu_txn_dbg_foreign_n;
unsigned long urcu_txn_dbg_settle_checked;
unsigned long urcu_txn_dbg_settle_foreign;
unsigned long urcu_txn_dbg_settle_sibling;

/*
 * The census.  checked is what makes a zero FOREIGN mean something: a zero with
 * checked=0 says the settle never ran, not that the premise held.
 */
__attribute__((destructor))
static void urcu_txn_dbg_settle_report(void)
{
	fprintf(stderr,
		"# URCU_TXN_SETTLE checked=%lu FOREIGN=%lu same_slot_sibling=%lu\n",
		uatomic_load(&urcu_txn_dbg_settle_checked, CMM_RELAXED),
		uatomic_load(&urcu_txn_dbg_settle_foreign, CMM_RELAXED),
		uatomic_load(&urcu_txn_dbg_settle_sibling, CMM_RELAXED));
}
#endif /* URCU_TXN_DEBUG_SETTLE */

#ifdef URCU_TXN_CENSUS_PERIODIC
/*
 * The periodic dump: whatever counters this build compiled in.  Same TU as the
 * destructors, so it simply calls them -- one definition of each line, whether
 * it is printed on a timer or at exit.
 */
void urcu_txn_census_dump(void)
{
#ifdef URCU_TXN_DEBUG_ABORT_PLANTED
	urcu_txn_abort_planted_report();
#endif
#ifdef URCU_TXN_SEMANTIC_RETRY
	urcu_txn_sem_report();
#endif
#ifdef URCU_TXN_DEBUG_SETTLE
	urcu_txn_dbg_settle_report();
#endif
}
#endif /* URCU_TXN_CENSUS_PERIODIC */
