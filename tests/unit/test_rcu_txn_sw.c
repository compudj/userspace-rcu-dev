// SPDX-FileCopyrightText: 2026 Mathieu Desnoyers <mathieu.desnoyers@efficios.com>
//
// SPDX-License-Identifier: LGPL-2.1-or-later

/*
 * Unit test for urcu_txn_sw_txn: the multi-edge transaction layer of the
 * single-updater engine, focusing on the commit() shortcuts -- the single-edge fast path
 * (no proxy at all) and auto-install -- the explicit-install caveat, the
 * record-array realloc-grow path, and the find() and discard() accessors.
 *
 * commit() owns reclaim: it frees the txn at once on the single-edge / empty
 * paths and defers it through call_rcu() once proxies are parked.  The test
 * therefore runs under an RCU flavor (memb) and drains the deferred frees with
 * rcu_barrier() before exit.
 */

#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#ifndef _LGPL_SOURCE
#define _LGPL_SOURCE
#endif

#include <stdbool.h>
#include <sched.h>

#include <urcu/compiler.h>
#include <urcu-qsbr.h>
#include <urcu-call-rcu.h>
#include <urcu/rcu-txn-sw.h>

#include "tap.h"

#define NR_TESTS 47

/* Per-record tag: bit 0 of the proxy pointer (latches are 16B-aligned). */
#define TEST_TAG	1UL

static int is_proxy(void *v)
{
	return (unsigned long) v & 1UL;
}

/* Resolve what @slot holds, as a reader does: through the slot. */
static void *resolve(void **slot)
{
	return urcu_txn_sw_resolve(slot, *slot, TEST_TAG);
}

static unsigned long reclaim_calls;

/*
 * Counting reclaim deferral: proves commit_flavor() routes the parked group
 * block through the SUPPLIED call_rcu_fn (not a hardcoded call_rcu), then defers
 * the real free so rcu_barrier() drains it.  This is the shape a flavor-agnostic
 * embedder uses (passing its flavor->update_call_rcu).
 */
static void counting_call_rcu(struct rcu_head *head,
		void (*func)(struct rcu_head *))
{
	reclaim_calls++;
	call_rcu(head, func);
}

/*
 * Synchronous reclaim: an exclusive (no concurrent reader) embedder frees the
 * group block in place, with no grace period -- what the fractal trie does on
 * its exclusive build.
 */
static void sync_call_rcu(struct rcu_head *head,
		void (*func)(struct rcu_head *))
{
	func(head);
}

/*
 * A flavor whose grace periods stall: keep each callback, and run them all
 * only when the test says so (stash_run).
 */
#define STASH_MAX	4096
static struct rcu_head *stash_head[STASH_MAX];
static void (*stash_func[STASH_MAX])(struct rcu_head *);
static unsigned int stash_nr;

static void stash_call_rcu(struct rcu_head *head,
		void (*func)(struct rcu_head *))
{
	if (stash_nr == STASH_MAX)
		abort();
	stash_head[stash_nr] = head;
	stash_func[stash_nr] = func;
	stash_nr++;
}

static void stash_run(void)
{
	unsigned int i;

	for (i = 0; i < stash_nr; i++)
		stash_func[i](stash_head[i]);
	stash_nr = 0;
}

static void stash_commit(void (*call_rcu_fn)(struct rcu_head *,
		void (*)(struct rcu_head *)))
{
	void *s1 = (void *) 0x10, *s2 = (void *) 0x20;
	struct urcu_txn_sw_txn _t, *t = &_t;

	urcu_txn_sw_init(t);
	urcu_txn_sw_record(t, &s1, s1, (void *) 0x11, TEST_TAG);
	urcu_txn_sw_record(t, &s2, s2, (void *) 0x21, TEST_TAG);
	(void) urcu_txn_sw_commit_flavor(t, call_rcu_fn);
}

/*
 * Called from test 14, while the in-flight limit is reached.  Check a
 * retire whose flavor differs from the open batch's.  This thread is pinned
 * (test 6), so every commit retires into one pool.
 */
static void test_in_flight_mismatch(void)
{
	unsigned long s0, f0;
	int i;

	/* A stash block in the open batch, then one of another flavor. */
	stash_commit(stash_call_rcu);
	s0 = urcu_txn_cache_steal_count();
	f0 = urcu_txn_cache_in_flight();
	stash_commit(sync_call_rcu);
	ok(urcu_txn_cache_steal_count() == s0 + 1 &&
			urcu_txn_cache_in_flight() == f0,
		"at the limit, a retire of another flavor steals the open "
		"batch (steals +%lu, in flight %lu -> %lu)",
		urcu_txn_cache_steal_count() - s0, f0,
		urcu_txn_cache_in_flight());
	/*
	 * The next stash commit meets the sync block in the open batch, and
	 * steals it too.  Then fill that batch until it steals: a full-batch
	 * steal leaves the open record empty.
	 */
	stash_commit(stash_call_rcu);
	s0 = urcu_txn_cache_steal_count();
	for (i = 0; i < 64 && urcu_txn_cache_steal_count() == s0; i++)
		stash_commit(stash_call_rcu);
	s0 = urcu_txn_cache_steal_count();
	stash_commit(sync_call_rcu);
	ok(urcu_txn_cache_steal_count() == s0,
		"an empty open batch takes another flavor with no steal "
		"(steals +%lu)", urcu_txn_cache_steal_count() - s0);
}

int main(void)
{
	int err;

	err = create_all_cpu_call_rcu_data(0);
	if (err)
		diag("Per-CPU call_rcu() workers unavailable, using default.");

	rcu_register_thread();
	plan_tests(NR_TESTS);
	if (urcu_txn_cache_get()) {
		diag("urcu_txn_cache_get: cannot allocate the engine's state");
		return 1;
	}

	/*
	 * 1. Single-edge fast path: a commit reached in PREPARE with exactly one
	 * recorded edge stores the new target directly -- no proxy is ever
	 * installed, so commit frees the txn at once (no grace period).
	 */
	{
		void *slot = (void *) 0x100;
		struct urcu_txn_sw_txn _t, *t = &_t;
		enum urcu_txn_status st;

		urcu_txn_sw_init(t);
		ok(urcu_txn_sw_reserve(t, 4), "init + reserve");
		urcu_txn_sw_record(t, &slot, (void *) 0x100, (void *) 0x200, TEST_TAG);
		st = urcu_txn_sw_commit(t);		/* single edge: frees now */
		ok(st == URCU_TXN_STATUS_OK, "single-edge commit returns OK");
		ok(slot == (void *) 0x200, "single-edge slot holds the new target directly");
		ok(!is_proxy(slot), "single-edge never parks a proxy");
	}

	/*
	 * 2. Multi-edge auto-install: a commit reached in PREPARE with two or more
	 * edges installs every proxy first, then flips the group; all slots settle
	 * to new and commit defers the txn through call_rcu.
	 */
	{
		void *s1 = (void *) 0x10, *s2 = (void *) 0x20, *s3 = (void *) 0x30;
		struct urcu_txn_sw_txn _t, *t = &_t;
		enum urcu_txn_status st;

		urcu_txn_sw_init(t);
		urcu_txn_sw_reserve(t, 4);
		urcu_txn_sw_record(t, &s1, (void *) 0x10, (void *) 0x11, TEST_TAG);
		urcu_txn_sw_record(t, &s2, (void *) 0x20, (void *) 0x21, TEST_TAG);
		urcu_txn_sw_record(t, &s3, (void *) 0x30, (void *) 0x31, TEST_TAG);
		st = urcu_txn_sw_commit(t);		/* multi-edge: parks proxies */
		ok(st == URCU_TXN_STATUS_OK, "multi-edge commit returns OK");
		ok(s1 == (void *) 0x11 && s2 == (void *) 0x21 &&
			s3 == (void *) 0x31, "multi-edge slots all settled to new");
	}

	/*
	 * 3. Explicit install + single edge: once install() parks the proxy a
	 * reader may already hold it, so commit MUST flip the group (the fast path
	 * is unavailable) and defer reclaim through call_rcu.
	 */
	{
		void *slot = (void *) 0x100;
		struct urcu_txn_sw_txn _t, *t = &_t;
		enum urcu_txn_status st;

		urcu_txn_sw_init(t);
		urcu_txn_sw_reserve(t, 4);
		urcu_txn_sw_record(t, &slot, (void *) 0x100, (void *) 0x200, TEST_TAG);
		urcu_txn_sw_install(t);
		ok(is_proxy(slot) && resolve(&slot) == (void *) 0x100,
			"explicit install parks a proxy resolving to old");
		ok(urcu_txn_sw_is_proxy(slot, TEST_TAG),
			"urcu_txn_sw_is_proxy sees the parked proxy");
		st = urcu_txn_sw_commit(t);
		ok(st == URCU_TXN_STATUS_OK,
			"explicitly-installed single edge commits OK");
		ok(slot == (void *) 0x200, "explicitly-installed slot settles to new");
		ok(!urcu_txn_sw_is_proxy(slot, TEST_TAG),
			"urcu_txn_sw_is_proxy sees no proxy once settled");
	}

	/*
	 * 4. Realloc-grow: record more edges than the initial capacity WITHOUT a
	 * reserve(), forcing the record array to realloc-grow; commit auto-installs
	 * the whole set and every slot settles to its new target.
	 */
	{
		enum { NR_EDGES = 3 * URCU_TXN_SW_CAP + 1 };
		void *slots[NR_EDGES];
		struct urcu_txn_sw_txn _t, *t = &_t;
		enum urcu_txn_status st;
		bool all_recorded = true, all_new = true;
		unsigned int i;

		urcu_txn_sw_init(t);
		for (i = 0; i < NR_EDGES; i++) {
			slots[i] = (void *) (((unsigned long) (i + 1)) << 8);
			if (!urcu_txn_sw_record(t, &slots[i], slots[i],
				(void *) ((((unsigned long) (i + 1)) << 8) | 0x10), TEST_TAG))
				all_recorded = false;
		}
		ok(all_recorded, "record realloc-grows past the initial capacity");
		st = urcu_txn_sw_commit(t);
		ok(st == URCU_TXN_STATUS_OK,
			"realloc-grown multi-edge commit returns OK");
		for (i = 0; i < NR_EDGES; i++)
			if (slots[i] != (void *) ((((unsigned long) (i + 1)) << 8) | 0x10))
				all_new = false;
		ok(all_new, "all realloc-grown slots settled to new");
	}

	/*
	 * 4b. Large write sets.  From URCU_TXN_SW_HASH_MIN records, the
	 * read-your-own-writes lookup uses a hash index.  It must answer what a
	 * scan answers: the first record of a slot, and NULL for a slot never
	 * recorded.  Look each slot up right after recording it, so that the
	 * index is built, then grown and rebuilt as the write set grows.  Add a
	 * second record of one slot, then discard and reuse the handle.
	 */
	{
		enum { NR_BIG = 4 * URCU_TXN_SW_HASH_MIN + 5, NR_REUSE = 3 * URCU_TXN_SW_HASH_MIN };
		static void *big[NR_BIG];
		void *absent = NULL;
		struct urcu_txn_sw_txn _t, *t = &_t;
		bool first = true, settled = true;
		unsigned int i;

		urcu_txn_sw_init(t);
		for (i = 0; i < NR_BIG; i++) {
			big[i] = (void *) (((unsigned long) (i + 1)) << 8);
			urcu_txn_sw_record(t, &big[i], big[i],
				(void *) ((((unsigned long) (i + 1)) << 8) | 0x10), TEST_TAG);
			if (urcu_txn_sw_find(t, &big[i]) != &t->latches[i])
				first = false;
		}
		/* A second record of slot 5: the lookup must still find the first. */
		urcu_txn_sw_record(t, &big[5], big[5], (void *) 0x5550, TEST_TAG);
		for (i = 0; i < NR_BIG; i++)
			if (urcu_txn_sw_find(t, &big[i]) != &t->latches[i])
				first = false;
		ok(first, "large write set: each slot finds its first record");
		ok(urcu_txn_sw_find(t, &absent) == NULL,
			"large write set: a slot never recorded is not found");
		urcu_txn_sw_discard(t);

		/* The discarded handle starts again from no record. */
		for (i = 0; i < NR_REUSE; i++)
			urcu_txn_sw_record(t, &big[i], big[i],
				(void *) ((((unsigned long) (i + 1)) << 8) | 0x20), TEST_TAG);
		first = true;
		for (i = 0; i < NR_BIG; i++)
			if (urcu_txn_sw_find(t, &big[i]) !=
					(i < NR_REUSE ? &t->latches[i] : NULL))
				first = false;
		ok(first, "reused large write set: found exactly the new records");
		ok(urcu_txn_sw_commit(t) == URCU_TXN_STATUS_OK,
			"reused large write set commits");
		for (i = 0; i < NR_BIG; i++)
			if (big[i] != (void *) ((((unsigned long) (i + 1)) << 8) |
					(i < NR_REUSE ? 0x20 : 0)))
				settled = false;
		ok(settled, "reused large write set: recorded slots settled, others kept");
	}

	/*
	 * 5. Inline (caller-storage) lone-edge: urcu_txn_sw_init_inline backs the
	 * record array with an on-stack latch buffer (no allocation).  A single
	 * recorded edge takes the fast path -- one direct store, no proxy -- and
	 * commit_flavor() never touches the reclaim fn or frees the inline buffer.
	 */
	{
		void *slot = (void *) 0x100;
		struct urcu_txn_sw_latch buf[1];
		struct urcu_txn_sw_txn _t, *t = &_t;
		enum urcu_txn_status st;

		ok(((unsigned long) buf & 0xfUL) == 0,
			"inline latch buffer is 16-byte aligned (tag room)");
		urcu_txn_sw_init_inline(t, buf, 1);
		urcu_txn_sw_record(t, &slot, (void *) 0x100, (void *) 0x200, TEST_TAG);
		st = urcu_txn_sw_commit_flavor(t, sync_call_rcu);	/* lone edge: fn unused */
		ok(st == URCU_TXN_STATUS_OK, "inline lone-edge commit_flavor returns OK");
		ok(slot == (void *) 0x200 && !is_proxy(slot),
			"inline lone-edge slot holds new directly, no proxy");
	}

	/*
	 * Pin this thread to one CPU, so that every retire below lands in the
	 * same per-CPU pool.
	 */
	{
		cpu_set_t set;
		int cpu = sched_getcpu();

		CPU_ZERO(&set);
		CPU_SET(cpu < 0 ? 0 : cpu, &set);
		if (sched_setaffinity(0, sizeof(set), &set))
			diag("cannot pin the test thread; test 6 may miscount");
	}

	/*
	 * 6. commit_flavor routes parked-block reclaim through the SUPPLIED fn.
	 * Retired blocks gather in batches of 32.  A full batch goes through
	 * its call_rcu_fn.  So 32 multi-edge commits make exactly one call to
	 * counting_call_rcu, which a later rcu_barrier() drains.  This checks
	 * that the call_rcu_fn passed by the embedder defers the reclaim, not
	 * the call_rcu() the header was compiled with.
	 */
	{
		void *s1 = (void *) 0x10, *s2 = (void *) 0x20, *s3 = (void *) 0x30;
		struct urcu_txn_sw_txn _t, *t = &_t;
		enum urcu_txn_status st = URCU_TXN_STATUS_OK;
		bool settled = true;
		size_t old_limit = urcu_txn_cache_get_limit();
		int i;

		/*
		 * No limit, so no steal.  A steal would free the open batch
		 * before it fills, and no batch would reach counting_call_rcu.
		 */
		urcu_txn_cache_set_limit(0);
		reclaim_calls = 0;
		for (i = 0; i < 32; i++) {
			s1 = (void *) 0x10;
			s2 = (void *) 0x20;
			s3 = (void *) 0x30;
			urcu_txn_sw_init(t);
			urcu_txn_sw_record(t, &s1, (void *) 0x10, (void *) 0x11, TEST_TAG);
			urcu_txn_sw_record(t, &s2, (void *) 0x20, (void *) 0x21, TEST_TAG);
			urcu_txn_sw_record(t, &s3, (void *) 0x30, (void *) 0x31, TEST_TAG);
			if (urcu_txn_sw_commit_flavor(t, counting_call_rcu) !=
					URCU_TXN_STATUS_OK)
				st = URCU_TXN_STATUS_MEMORY_ERROR;
			if (s1 != (void *) 0x11 || s2 != (void *) 0x21 ||
					s3 != (void *) 0x31)
				settled = false;
		}
		urcu_txn_cache_set_limit(old_limit);
		ok(st == URCU_TXN_STATUS_OK, "commit_flavor multi-edge returns OK");
		ok(settled, "commit_flavor slots all settled to new");
		ok(reclaim_calls == 1,
			"commit_flavor routed reclaim through the supplied call_rcu_fn "
			"(%lu calls for one batch)", reclaim_calls);
	}

	/*
	 * 7. Synchronous (exclusive) reclaim: a multi-edge commit_flavor with an
	 * in-place reclaim fn frees the group block before returning -- no grace
	 * period owed.  Slots still settle to new; a leak/UAF here would be caught
	 * by ASAN since no rcu_barrier covers this block.
	 */
	{
		void *s1 = (void *) 0x40, *s2 = (void *) 0x50;
		struct urcu_txn_sw_txn _t, *t = &_t;
		enum urcu_txn_status st;

		urcu_txn_sw_init(t);
		urcu_txn_sw_record(t, &s1, (void *) 0x40, (void *) 0x41, TEST_TAG);
		urcu_txn_sw_record(t, &s2, (void *) 0x50, (void *) 0x51, TEST_TAG);
		st = urcu_txn_sw_commit_flavor(t, sync_call_rcu);
		ok(st == URCU_TXN_STATUS_OK,
			"exclusive (synchronous-reclaim) multi-edge commit returns OK");
		ok(s1 == (void *) 0x41 && s2 == (void *) 0x51,
			"exclusive multi-edge slots settled to new, block freed in place");
	}

	/*
	 * 8. find: a recorded slot returns its record, with old and new in
	 * its proxy.  A slot not recorded returns NULL, and so does every
	 * slot once the commit consumed the records.
	 */
	{
		void *s1 = (void *) 0x10, *s2 = (void *) 0x20, *s3 = (void *) 0x30;
		const struct urcu_txn_sw_latch *l;
		struct urcu_txn_sw_txn _t, *t = &_t;

		urcu_txn_sw_init(t);
		ok(!urcu_txn_sw_find(t, &s1), "find on an empty txn is NULL");
		urcu_txn_sw_record(t, &s1, (void *) 0x10, (void *) 0x11, TEST_TAG);
		urcu_txn_sw_record(t, &s2, (void *) 0x20, (void *) 0x21, TEST_TAG);
		l = urcu_txn_sw_find(t, &s2);
		ok(l && l->proxy.ptr[0] == (void *) 0x20 &&
			l->proxy.ptr[1] == (void *) 0x21,
			"find returns the record of a recorded slot");
		ok(!urcu_txn_sw_find(t, &s3), "find on a slot not recorded is NULL");
		urcu_txn_sw_commit_flavor(t, sync_call_rcu);
		ok(!urcu_txn_sw_find(t, &s1), "find after the commit is NULL");
	}

	/*
	 * 9. find past URCU_TXN_SW_BLOOM_MIN records, where the RYW filter is
	 * armed: every recorded slot is found, and a slot not recorded is not.
	 */
	{
		enum { NR_EDGES = 2 * URCU_TXN_SW_BLOOM_MIN };
		void *slots[NR_EDGES + 1];
		struct urcu_txn_sw_txn _t, *t = &_t;
		bool all_found = true;
		unsigned int i;

		urcu_txn_sw_init(t);
		for (i = 0; i < NR_EDGES; i++) {
			slots[i] = (void *) (((unsigned long) (i + 1)) << 8);
			urcu_txn_sw_record(t, &slots[i], slots[i],
				(void *) ((unsigned long) slots[i] | 0x10), TEST_TAG);
		}
		for (i = 0; i < NR_EDGES; i++) {
			const struct urcu_txn_sw_latch *l =
				urcu_txn_sw_find(t, &slots[i]);

			if (!l || l->proxy.ptr[1] !=
					(void *) ((unsigned long) slots[i] | 0x10))
				all_found = false;
		}
		ok(all_found, "find returns every record of a long txn");
		ok(!urcu_txn_sw_find(t, &slots[NR_EDGES]),
			"find on a slot not recorded is NULL in a long txn");
		urcu_txn_sw_commit_flavor(t, sync_call_rcu);
	}

	/*
	 * 10. discard: the slots keep their values and the txn has no
	 * records.  It then records and commits like a new one, both after a
	 * discard and after a commit followed by a discard.
	 */
	{
		void *s1 = (void *) 0x10, *s2 = (void *) 0x20;
		struct urcu_txn_sw_txn _t, *t = &_t;
		enum urcu_txn_status st;

		urcu_txn_sw_init(t);
		urcu_txn_sw_record(t, &s1, (void *) 0x10, (void *) 0x11, TEST_TAG);
		urcu_txn_sw_record(t, &s2, (void *) 0x20, (void *) 0x21, TEST_TAG);
		urcu_txn_sw_discard(t);
		ok(s1 == (void *) 0x10 && s2 == (void *) 0x20 &&
			!urcu_txn_sw_find(t, &s1),
			"discard leaves the slots and drops the records");
		urcu_txn_sw_record(t, &s1, (void *) 0x10, (void *) 0x12, TEST_TAG);
		urcu_txn_sw_record(t, &s2, (void *) 0x20, (void *) 0x22, TEST_TAG);
		st = urcu_txn_sw_commit_flavor(t, sync_call_rcu);
		ok(st == URCU_TXN_STATUS_OK && s1 == (void *) 0x12 &&
			s2 == (void *) 0x22, "a discarded txn records and commits");
		urcu_txn_sw_discard(t);
		urcu_txn_sw_record(t, &s1, (void *) 0x12, (void *) 0x13, TEST_TAG);
		urcu_txn_sw_record(t, &s2, (void *) 0x22, (void *) 0x23, TEST_TAG);
		st = urcu_txn_sw_commit_flavor(t, sync_call_rcu);
		ok(st == URCU_TXN_STATUS_OK && s1 == (void *) 0x13 &&
			s2 == (void *) 0x23,
			"a committed txn records and commits again after a discard");
	}

	/*
	 * 11. discard keeps caller storage: an inline txn records into the
	 * same buffer again, and its lone edge commits directly.
	 */
	{
		void *slot = (void *) 0x100;
		struct urcu_txn_sw_latch buf[1];
		struct urcu_txn_sw_txn _t, *t = &_t;
		enum urcu_txn_status st;

		urcu_txn_sw_init_inline(t, buf, 1);
		urcu_txn_sw_record(t, &slot, (void *) 0x100, (void *) 0x200, TEST_TAG);
		urcu_txn_sw_discard(t);
		ok(t->latches == buf && slot == (void *) 0x100,
			"inline discard keeps the caller's buffer");
		urcu_txn_sw_record(t, &slot, (void *) 0x100, (void *) 0x300, TEST_TAG);
		st = urcu_txn_sw_commit_flavor(t, sync_call_rcu);
		ok(st == URCU_TXN_STATUS_OK && slot == (void *) 0x300,
			"inline txn records and commits after a discard");
	}

	/*
	 * 12. The cache limit bounds retired blocks while grace periods stall.
	 * This thread is a QSBR reader that reports no quiescent state here, so
	 * no grace period of the flavor can complete and no batch callback runs.
	 * Only the cache steal can reclaim.  With a 64 KiB limit, the pending
	 * bytes must stay within the limit plus one batch, and the pool must
	 * steal.  With no limit (the negative control), they must grow past it.
	 */
	{
		const size_t limit = 64 * 1024;
		unsigned long steals = urcu_txn_cache_steal_count();
		size_t old_limit = urcu_txn_cache_get_limit();
		size_t peak = 0, base;
		int i, j;

		for (j = 0; j < 2; j++) {
			urcu_txn_cache_set_limit(j == 0 ? limit : 0);
			base = urcu_txn_cache_pending();
			peak = 0;
			for (i = 0; i < 4000; i++) {
				void *s1 = (void *) 0x10, *s2 = (void *) 0x20,
					*s3 = (void *) 0x30;
				struct urcu_txn_sw_txn _t, *t = &_t;
				size_t pend;

				urcu_txn_sw_init(t);
				urcu_txn_sw_record(t, &s1, s1, (void *) 0x11, TEST_TAG);
				urcu_txn_sw_record(t, &s2, s2, (void *) 0x21, TEST_TAG);
				urcu_txn_sw_record(t, &s3, s3, (void *) 0x31, TEST_TAG);
				(void) urcu_txn_sw_commit(t);
				pend = urcu_txn_cache_pending();
				if (pend > peak)
					peak = pend;
			}
			if (j == 0) {
				ok(peak <= limit + 64 * 1024,
					"with a 64 KiB limit, pending stays bounded "
					"(peak %zu bytes)", peak);
				ok(urcu_txn_cache_steal_count() > steals,
					"the pool stole (%lu times)",
					urcu_txn_cache_steal_count() - steals);
			} else {
				ok(peak - base > limit,
					"red control: with no limit, pending grows "
					"past 64 KiB (%zu bytes)", peak - base);
			}
		}
		urcu_txn_cache_set_limit(old_limit);
	}

	/*
	 * 14. The in-flight limit bounds the batch records while callbacks
	 * stall.  stash_call_rcu() runs no callback until stash_run().
	 * With the byte limit off, only the in-flight limit can steal.
	 * 40000 commits make 1250 batches.  With a limit of 1024, at most
	 * 1024 wait for their callback.  With none (the negative control),
	 * all 1250 do.
	 */
	{
		size_t old_limit = urcu_txn_cache_get_limit();
		unsigned long old_max = urcu_txn_cache_get_in_flight_max();
		unsigned long steals[2] = { 0, 0 };
		long peak[2] = { 0, 0 }, base;
		int i, j;

		rcu_barrier();	/* earlier callbacks: count from 0 */
		urcu_txn_cache_set_limit(0);
		for (j = 0; j < 2; j++) {
			urcu_txn_cache_set_in_flight_max(j == 0 ? 1024 : 0);
			base = (long) urcu_txn_cache_in_flight();
			steals[j] = urcu_txn_cache_steal_count();
			for (i = 0; i < 40000; i++) {
				void *s1 = (void *) 0x10, *s2 = (void *) 0x20;
				struct urcu_txn_sw_txn _t, *t = &_t;
				long n;

				urcu_txn_sw_init(t);
				urcu_txn_sw_record(t, &s1, s1, (void *) 0x11, TEST_TAG);
				urcu_txn_sw_record(t, &s2, s2, (void *) 0x21, TEST_TAG);
				(void) urcu_txn_sw_commit_flavor(t, stash_call_rcu);
				n = (long) urcu_txn_cache_in_flight() - base;
				if (n > peak[j])
					peak[j] = n;
			}
			steals[j] = urcu_txn_cache_steal_count() - steals[j];
			if (j == 0)
				test_in_flight_mismatch();
			stash_run();
		}
		ok(peak[0] <= 1024,
			"with an in-flight limit of 1024, at most 1024 "
			"batch records wait (peak %ld)", peak[0]);
		ok(peak[1] > 1024,
			"negative control: with no limit, %ld wait", peak[1]);
		ok(steals[0] > 0 && steals[1] == 0,
			"at the limit the pool steals (%lu), with none it does "
			"not (%lu)", steals[0], steals[1]);
		urcu_txn_cache_set_in_flight_max(old_max);
		urcu_txn_cache_set_limit(old_limit);
	}

	/*
	 * 13. Teardown drain: a partial batch stays in its pool, and
	 * rcu_barrier() does not free it.  urcu_txn_cache_drain() does.
	 */
	{
		size_t old_limit = urcu_txn_cache_get_limit();
		void *s1, *s2;
		struct urcu_txn_sw_txn _t, *t = &_t;
		size_t before;
		int i;

		urcu_txn_cache_set_limit(0);
		rcu_barrier();
		urcu_txn_cache_drain();
		for (i = 0; i < 3; i++) {
			s1 = (void *) 0x10;
			s2 = (void *) 0x20;
			urcu_txn_sw_init(t);
			urcu_txn_sw_record(t, &s1, (void *) 0x10, (void *) 0x11, TEST_TAG);
			urcu_txn_sw_record(t, &s2, (void *) 0x20, (void *) 0x21, TEST_TAG);
			(void) urcu_txn_sw_commit_flavor(t, counting_call_rcu);
		}
		rcu_barrier();
		before = urcu_txn_cache_pending();
		urcu_txn_cache_drain();
		ok(before > 0 && urcu_txn_cache_pending() == 0,
			"drain frees a partial batch that rcu_barrier() leaves "
			"(%zu bytes pending before, %zu after)", before,
			urcu_txn_cache_pending());
		urcu_txn_cache_set_limit(old_limit);
	}

	rcu_barrier();
	urcu_txn_cache_put();
	rcu_unregister_thread();
	free_all_cpu_call_rcu_data();
	return exit_status();
}
