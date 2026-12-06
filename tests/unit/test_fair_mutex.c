// SPDX-FileCopyrightText: 2026 Mathieu Desnoyers <mathieu.desnoyers@efficios.com>
//
// SPDX-License-Identifier: LGPL-2.1-or-later

/*
 * Unit test for the fair (FIFO) mutex (urcu/fair-mutex.h).
 *
 * Validates:
 *   - single-threaded lock/unlock sanity;
 *   - mutual exclusion under contention: a non-atomic counter incremented
 *     inside the critical section must equal the number of acquisitions, and
 *     the concurrent-holder count must never exceed 1;
 *   - liveness: all threads complete (no deadlock).
 *
 * FIFO acquisition order is by construction (the wait-free enqueue xchg is the
 * single linearization point) and is not asserted here.
 */

#define _LGPL_SOURCE

#include <pthread.h>
#include <stdlib.h>
#include <stdint.h>
#include <sched.h>
#include <stdbool.h>

#include "tap.h"
#include <urcu/uatomic.h>
#include <urcu/fair-mutex.h>

#define NR_TESTS	11

static struct cds_fair_mutex mutex;

/* Non-atomic: only consistent if mutual exclusion holds. The whole point. */
static unsigned long protected_counter;

static int32_t nr_in_cs;
static int32_t max_in_cs;
static int32_t overlap_detected;

static int nr_threads = 8;
static unsigned long nr_iter = 50000;

/* Mixed stress: the tries which took the lock, and those which failed. */
static unsigned long nr_try_ok, nr_try_fail;

static void critical_section(unsigned int *seed)
{
	int32_t cur;

	cur = uatomic_add_return(&nr_in_cs, 1);
	if (cur != 1)
		uatomic_store(&overlap_detected, 1, CMM_RELAXED);
	if (cur > uatomic_load(&max_in_cs))
		uatomic_store(&max_in_cs, cur, CMM_RELAXED);

	protected_counter++;

	/* Occasionally widen the window to provoke queuing/parking. */
	if (seed && (rand_r(seed) & 0xf) == 0)
		sched_yield();

	uatomic_add(&nr_in_cs, -1);
}

static void *worker(void *arg)
{
	unsigned long i;
	unsigned int seed = (unsigned int)(uintptr_t)arg + 1;
	struct cds_fair_mutex_node w;

	for (i = 0; i < nr_iter; i++) {
		cds_fair_mutex_lock(&mutex, &w);
		critical_section(&seed);
		cds_fair_mutex_unlock(&mutex, &w);
	}
	return NULL;
}

/*
 * Every other acquisition is a try.  A failed try falls back to the
 * blocking lock, so each thread still runs nr_iter critical sections.
 */
static void *mixed_worker(void *arg)
{
	unsigned long i;
	unsigned int seed = (unsigned int)(uintptr_t)arg + 1;
	struct cds_fair_mutex_node w;

	for (i = 0; i < nr_iter; i++) {
		if (!(i & 1) && cds_fair_mutex_trylock(&mutex, &w)) {
			uatomic_inc(&nr_try_ok);
		} else {
			if (!(i & 1))
				uatomic_inc(&nr_try_fail);
			cds_fair_mutex_lock(&mutex, &w);
		}
		critical_section(&seed);
		cds_fair_mutex_unlock(&mutex, &w);
	}
	return NULL;
}

static int32_t waiter_done;

/* Queue behind the main thread, which holds the lock. */
static void *queued_waiter(void *arg)
{
	struct cds_fair_mutex_node w;

	(void) arg;
	cds_fair_mutex_lock(&mutex, &w);
	protected_counter++;
	cds_fair_mutex_unlock(&mutex, &w);
	uatomic_store(&waiter_done, 1, CMM_RELEASE);
	return NULL;
}

static void run_workers(void *(*fn)(void *))
{
	pthread_t *tids;
	int i, ret;

	tids = calloc(nr_threads, sizeof(*tids));
	if (!tids)
		abort();
	for (i = 0; i < nr_threads; i++) {
		ret = pthread_create(&tids[i], NULL, fn,
				(void *)(uintptr_t)i);
		if (ret)
			abort();
	}
	for (i = 0; i < nr_threads; i++)
		pthread_join(tids[i], NULL);
	free(tids);
}

int main(int argc, char **argv)
{
	unsigned long expected, st_iter = 1000;
	int i;

	if (argc > 1)
		nr_threads = atoi(argv[1]);
	if (argc > 2)
		nr_iter = strtoul(argv[2], NULL, 10);

	plan_tests(NR_TESTS);

	cds_fair_mutex_init(&mutex);

	/* 1. Single-threaded lock/unlock sanity. */
	{
		struct cds_fair_mutex_node w;

		for (i = 0; i < (int)st_iter; i++) {
			cds_fair_mutex_lock(&mutex, &w);
			protected_counter++;
			cds_fair_mutex_unlock(&mutex, &w);
		}
		ok(protected_counter == st_iter,
			"single-threaded: %lu lock/unlock cycles, counter exact",
			st_iter);
	}

	/* 2-4. Concurrent stress. */
	run_workers(worker);

	expected = st_iter + (unsigned long)nr_threads * nr_iter;

	ok(!uatomic_load(&overlap_detected),
		"mutual exclusion: never more than one holder in the CS");
	ok(uatomic_load(&max_in_cs) == 1,
		"max concurrent holders observed == 1");
	ok(protected_counter == expected,
		"no lost updates: counter = %lu (expected %lu) over %d threads",
		protected_counter, expected, nr_threads);

	/* 5-7. Trylock on a free lock, on a held lock, and after the unlock. */
	{
		struct cds_fair_mutex_node w1, w2;
		void *tail;
		bool r;

		r = cds_fair_mutex_trylock(&mutex, &w1);
		ok(r && uatomic_load(&mutex.u.fifo.tail.p) == (void *) &w1.u.fifo.node,
			"trylock: a try on a free lock takes it");
		tail = uatomic_load(&mutex.u.fifo.tail.p);
		r = cds_fair_mutex_trylock(&mutex, &w2);
		ok(!r && uatomic_load(&mutex.u.fifo.tail.p) == tail,
			"trylock: a try on a held lock fails, and leaves "
			"the tail");
		protected_counter++;
		(void) cds_fair_mutex_unlock(&mutex, &w1);
		r = cds_fair_mutex_trylock(&mutex, &w2);
		if (r) {
			protected_counter++;
			(void) cds_fair_mutex_unlock(&mutex, &w2);
		}
		ok(r && uatomic_load(&mutex.u.fifo.tail.p) ==
				(void *) &mutex.u.fifo.head.node,
			"trylock: a try after the unlock takes the lock, "
			"and the unlock frees it");
		expected += 2;
	}

	/* 8. Trylock on a lock with a waiter. */
	{
		struct cds_fair_mutex_node w1, w2;
		pthread_t tid;
		void *tail;
		bool r;

		cds_fair_mutex_lock(&mutex, &w1);
		if (pthread_create(&tid, NULL, queued_waiter, NULL))
			abort();
		/* Wait until the waiter is the tail. */
		while (uatomic_load(&mutex.u.fifo.tail.p) == (void *) &w1.u.fifo.node)
			sched_yield();
		tail = uatomic_load(&mutex.u.fifo.tail.p);
		r = cds_fair_mutex_trylock(&mutex, &w2);
		ok(!r && uatomic_load(&mutex.u.fifo.tail.p) == tail &&
				!uatomic_load(&waiter_done),
			"trylock: a try on a lock with a waiter fails, "
			"and leaves the queue");
		protected_counter++;
		(void) cds_fair_mutex_unlock(&mutex, &w1);
		pthread_join(tid, NULL);
		expected += 2;
	}

	/* 9-11. Threads which mix lock and trylock. */
	run_workers(mixed_worker);
	expected += (unsigned long)nr_threads * nr_iter;
	ok(!uatomic_load(&overlap_detected) &&
			uatomic_load(&max_in_cs) == 1,
		"mixed lock and trylock: never more than one holder");
	ok(protected_counter == expected,
		"mixed lock and trylock: counter = %lu (expected %lu)",
		protected_counter, expected);
	ok(nr_try_ok + nr_try_fail ==
			(unsigned long)nr_threads * ((nr_iter + 1) / 2),
		"mixed lock and trylock: %lu tries took the lock, %lu failed",
		nr_try_ok, nr_try_fail);

	return exit_status();
}
