// SPDX-FileCopyrightText: 2026 Mathieu Desnoyers <mathieu.desnoyers@efficios.com>
//
// SPDX-License-Identifier: LGPL-2.1-or-later

/*
 * Unit test for the fair mutex (urcu/fair-mutex.h), in both modes: FIFO
 * and bounded wait.
 *
 * Validates, in each mode:
 *   - single-threaded lock/unlock sanity;
 *   - mutual exclusion under contention: a non-atomic counter incremented
 *     inside the critical section must equal the number of acquisitions, and
 *     the concurrent-holder count must never exceed 1;
 *   - liveness: all threads complete (no deadlock);
 *   - trylock on a free lock, a held lock, and a lock with a waiter;
 *   - long holds: no acquisition waits longer than the bound of
 *     long_hold_bound_ns().  FIFO: each thread also takes the lock at
 *     least 1/8 as often as the thread which takes it most.  The
 *     bounded-wait mode promises a wait bound, not a share: it lets a
 *     running waiter go first, so only the bound is checked there;
 *   - oversubscription: at least 32 threads share two CPUs, with short
 *     critical sections, for SOAK_MS.  The environment variable
 *     TEST_FAIR_MUTEX_SOAK_MS overrides SOAK_MS.  Mutual exclusion and
 *     the counter are checked as under contention.  Waiters lose their
 *     CPU there.  The starvation rule and the reservations of the
 *     bounded-wait mode exist for that case.
 *
 * Built with CDS_FAIR_MUTEX_STATS, the test prints the statistics of the
 * bounded-wait mode on TAP diagnostic lines ("# ...").  It prints them
 * for the oversubscription phase, and for the whole mode.  A green run
 * then shows which paths of that mode ran.  The oversubscription phase
 * aims at one rare path, reserve_drop.  There, a section which leaves
 * the lock free drops a park request of the starved waiter, and reserves
 * the lock for it.  The test does not check that this path ran.
 *
 * FIFO acquisition order is by construction (the wait-free enqueue xchg is the
 * single linearization point) and is not asserted here.
 *
 * Usage: test_fair_mutex [threads [iterations]].  Run it also on two CPUs
 * (taskset): the bounded-wait mode is meant for more threads than CPUs.
 */

#define _LGPL_SOURCE

#include <pthread.h>
#include <stdlib.h>
#include <stdint.h>
#include <sched.h>
#include <stdbool.h>
#include <stdio.h>
#include <time.h>

#include "tap.h"
#include <urcu/uatomic.h>
#include <urcu/fair-mutex.h>

/* Tests run in each mode. */
#define NR_MODE_TESTS	14
#define NR_TESTS	(2 * NR_MODE_TESTS)

/*
 * Long holds: each thread holds the lock LONG_HOLD_NS, for
 * LONG_HOLD_RUN_NS in all.  See long_hold_bound_ns() for the wait bound.
 */
#define LONG_HOLD_NS		1000000ULL
#define LONG_HOLD_RUN_NS	1000000000ULL
#define LONG_HOLD_SLACK_NS	250000000ULL

/* Oversubscription: duration, and the minimum number of threads. */
#define SOAK_MS			2000
#define SOAK_MIN_THREADS	32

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

/* Long holds: set once the run is over; worst wait, in ns. */
static int32_t long_hold_stop;
static uint64_t long_hold_max_wait;
static unsigned long *long_hold_count;

/* Oversubscription: set once the run is over. */
static int32_t soak_stop;

static uint64_t now_ns(void)
{
	struct timespec ts;

	clock_gettime(CLOCK_MONOTONIC, &ts);
	return (uint64_t) ts.tv_sec * 1000000000ULL + ts.tv_nsec;
}

/*
 * A word which changes when a lock call changes the lock: the queue tail
 * (FIFO), or the lock word (bounded wait).
 */
static uintptr_t lock_state(void)
{
	if (mutex.u.fifo.attr & CDS_FAIR_MUTEX_BOUNDED_WAIT)
		return (uintptr_t) uatomic_load(&mutex.u.bw.word);
	return (uintptr_t) uatomic_load(&mutex.u.fifo.tail.p);
}

/* lock_state() of a free lock with no waiter. */
static uintptr_t free_state(void)
{
	if (mutex.u.fifo.attr & CDS_FAIR_MUTEX_BOUNDED_WAIT)
		return 0;
	return (uintptr_t) &mutex.u.fifo.head.node;
}

/* lock_state() of a lock held through @w, with no waiter. */
static uintptr_t held_state(struct cds_fair_mutex_node *w)
{
	if (mutex.u.fifo.attr & CDS_FAIR_MUTEX_BOUNDED_WAIT)
		return CDS_FAIR_MUTEX_BW_LOCKED;
	return (uintptr_t) &w->u.fifo.node;
}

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

/* Hold the lock LONG_HOLD_NS per acquisition, until long_hold_stop. */
static void *long_hold_worker(void *arg)
{
	unsigned long id = (unsigned long) (uintptr_t) arg;
	struct cds_fair_mutex_node w;

	while (!uatomic_load(&long_hold_stop, CMM_RELAXED)) {
		uint64_t t0 = now_ns(), t1, wait;

		cds_fair_mutex_lock(&mutex, &w);
		t1 = now_ns();
		wait = t1 - t0;
		critical_section(NULL);
		if (wait > long_hold_max_wait)	/* under the lock */
			long_hold_max_wait = wait;
		long_hold_count[id]++;
		while (now_ns() - t1 < LONG_HOLD_NS)
			caa_cpu_relax();
		cds_fair_mutex_unlock(&mutex, &w);
	}
	return NULL;
}

/* Run short critical sections until soak_stop is set. */
static void *soak_worker(void *arg)
{
	unsigned long *count = arg;
	struct cds_fair_mutex_node w;

	while (!uatomic_load(&soak_stop, CMM_RELAXED)) {
		cds_fair_mutex_lock(&mutex, &w);
		critical_section(NULL);
		(*count)++;
		cds_fair_mutex_unlock(&mutex, &w);
	}
	return NULL;
}

#ifdef CDS_FAIR_MUTEX_STATS
/* Print the counters of @a, minus those of @b when @b is not NULL. */
static void print_stats(const char *mode, const char *what,
		const struct __cds_fair_mutex_bw_stats *a,
		const struct __cds_fair_mutex_bw_stats *b)
{
	static const struct __cds_fair_mutex_bw_stats zero;

	if (!b)
		b = &zero;
#define D(f)	(a->f - b->f)
	diag("%s: %s stats: starve %lu reserve %lu reserve_drop %lu "
		"look_spent %lu starved_park_refused %lu "
		"starved_park_dropped %lu qlock_sleep %lu pin_sleep %lu "
		"pin_woken %lu req_wait_pinned %lu retract %lu "
		"retract_park %lu free_park_refused %lu "
		"free_park_dropped %lu req %lu req_wake %lu",
		mode, what, D(starve), D(reserve), D(reserve_drop),
		D(look_spent), D(starved_park_refused),
		D(starved_park_dropped), D(qlock_sleep), D(pin_sleep),
		D(pin_woken), D(req_wait_pinned), D(retract),
		D(retract_park), D(free_park_refused), D(free_park_dropped),
		D(req), D(req_wake));
#undef D
}
#endif

/*
 * Run max(nr_threads, SOAK_MIN_THREADS) threads on the first two CPUs
 * which this thread may use.  Stop them when the soak time is over.
 * Return the number of critical sections run.
 */
static unsigned long run_soak(void)
{
	int i, j, n = nr_threads > SOAK_MIN_THREADS ?
		nr_threads : SOAK_MIN_THREADS;
	unsigned long *count, total = 0, ms = SOAK_MS;
	const char *env = getenv("TEST_FAIR_MUTEX_SOAK_MS");
	pthread_attr_t attr;
	pthread_t *tids;
	cpu_set_t set, two;

	if (env)
		ms = strtoul(env, NULL, 10);
	CPU_ZERO(&two);
	if (sched_getaffinity(0, sizeof(set), &set))
		abort();
	for (i = 0, j = 0; i < CPU_SETSIZE && j < 2; i++) {
		if (CPU_ISSET(i, &set)) {
			CPU_SET(i, &two);
			j++;
		}
	}
	if (pthread_attr_init(&attr) ||
			pthread_attr_setaffinity_np(&attr, sizeof(two), &two))
		abort();
	count = calloc(n, sizeof(*count));
	tids = calloc(n, sizeof(*tids));
	if (!count || !tids)
		abort();
	uatomic_store(&soak_stop, 0);
	for (i = 0; i < n; i++) {
		if (pthread_create(&tids[i], &attr, soak_worker, &count[i]))
			abort();
	}
	{
		struct timespec ts = {
			.tv_sec = ms / 1000,
			.tv_nsec = (ms % 1000) * 1000000,
		};

		nanosleep(&ts, NULL);
	}
	uatomic_store(&soak_stop, 1);
	for (i = 0; i < n; i++) {
		pthread_join(tids[i], NULL);
		total += count[i];
	}
	pthread_attr_destroy(&attr);
	free(tids);
	free(count);
	return total;
}

/*
 * The wait bound of the long-hold test.  The bounded-wait mode starves
 * its oldest waiter once its age passes max(STARVE_MIN_NS,
 * STARVE_C x Q x P).  Here Q is the number of waiters, below the number
 * of threads T.  P, the hand-off period, is about LONG_HOLD_NS.  So the
 * oldest waiter is starved after about
 * max(STARVE_MIN_NS, STARVE_C x T x LONG_HOLD_NS): 32 ms with the
 * default 8 threads.  It then takes the lock at the next release, or at
 * the release after its park.  LONG_HOLD_SLACK_NS covers that release
 * and the scheduler delays of a loaded test machine.  A FIFO waiter
 * waits about T x LONG_HOLD_NS, so the same bound holds for it.
 */
static uint64_t long_hold_bound_ns(void)
{
	uint64_t starve = CDS_FAIR_MUTEX_BW_STARVE_C * (uint64_t) nr_threads *
		LONG_HOLD_NS;

	if (starve < CDS_FAIR_MUTEX_BW_STARVE_MIN_NS)
		starve = CDS_FAIR_MUTEX_BW_STARVE_MIN_NS;
	return starve + LONG_HOLD_SLACK_NS;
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

static void run_mode(unsigned int attr, const char *mode)
{
	unsigned long expected, st_iter = 1000;
	int i;

	protected_counter = 0;
	uatomic_store(&nr_in_cs, 0);
	uatomic_store(&max_in_cs, 0);
	uatomic_store(&overlap_detected, 0);
	nr_try_ok = nr_try_fail = 0;
	uatomic_store(&waiter_done, 0);
	cds_fair_mutex_init_attr(&mutex, attr);

	/* 1. Single-threaded lock/unlock sanity. */
	{
		struct cds_fair_mutex_node w;

		for (i = 0; i < (int)st_iter; i++) {
			cds_fair_mutex_lock(&mutex, &w);
			protected_counter++;
			cds_fair_mutex_unlock(&mutex, &w);
		}
		ok(protected_counter == st_iter,
			"%s: single-threaded: %lu lock/unlock cycles, counter exact",
			mode, st_iter);
	}

	/* 2-4. Concurrent stress. */
	run_workers(worker);

	expected = st_iter + (unsigned long)nr_threads * nr_iter;

	ok(!uatomic_load(&overlap_detected),
		"%s: mutual exclusion: never more than one holder in the CS",
		mode);
	ok(uatomic_load(&max_in_cs) == 1,
		"%s: max concurrent holders observed == 1", mode);
	ok(protected_counter == expected,
		"%s: no lost updates: counter = %lu (expected %lu) over %d "
		"threads", mode, protected_counter, expected, nr_threads);

	/* 5-7. Trylock on a free lock, on a held lock, and after the unlock. */
	{
		struct cds_fair_mutex_node w1, w2;
		uintptr_t state;
		bool r;

		r = cds_fair_mutex_trylock(&mutex, &w1);
		ok(r && lock_state() == held_state(&w1),
			"%s: trylock: a try on a free lock takes it", mode);
		state = lock_state();
		r = cds_fair_mutex_trylock(&mutex, &w2);
		ok(!r && lock_state() == state,
			"%s: trylock: a try on a held lock fails, and leaves "
			"the lock as it was", mode);
		protected_counter++;
		(void) cds_fair_mutex_unlock(&mutex, &w1);
		r = cds_fair_mutex_trylock(&mutex, &w2);
		if (r) {
			protected_counter++;
			(void) cds_fair_mutex_unlock(&mutex, &w2);
		}
		ok(r && lock_state() == free_state(),
			"%s: trylock: a try after the unlock takes the lock, "
			"and the unlock frees it", mode);
		expected += 2;
	}

	/* 8. Trylock on a lock with a waiter. */
	{
		struct cds_fair_mutex_node w1, w2;
		pthread_t tid;
		uintptr_t state;
		bool r;

		cds_fair_mutex_lock(&mutex, &w1);
		if (pthread_create(&tid, NULL, queued_waiter, NULL))
			abort();
		/*
		 * Wait until the lock shows the waiter: it is the tail
		 * (FIFO), or it set WAITERS or ARRIVALS (bounded wait).
		 */
		while (lock_state() == held_state(&w1))
			sched_yield();
		state = lock_state();
		r = cds_fair_mutex_trylock(&mutex, &w2);
		/*
		 * In the bounded-wait mode the waiter changes the word while it
		 * moves between RUN and SLEEP: compare the FIFO tail only.
		 */
		ok(!r && !uatomic_load(&waiter_done) &&
				((mutex.u.fifo.attr & CDS_FAIR_MUTEX_BOUNDED_WAIT) ||
				 lock_state() == state),
			"%s: trylock: a try on a lock with a waiter fails",
			mode);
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
		"%s: mixed lock and trylock: never more than one holder",
		mode);
	ok(protected_counter == expected,
		"%s: mixed lock and trylock: counter = %lu (expected %lu)",
		mode, protected_counter, expected);
	ok(nr_try_ok + nr_try_fail ==
			(unsigned long)nr_threads * ((nr_iter + 1) / 2),
		"%s: mixed lock and trylock: %lu tries took the lock, %lu "
		"failed", mode, nr_try_ok, nr_try_fail);

	/* 12-13. Long holds. */
	{
		unsigned long min = ~0UL, max = 0;
		pthread_t *tids;

		long_hold_count = calloc(nr_threads, sizeof(*long_hold_count));
		tids = calloc(nr_threads, sizeof(*tids));
		if (!long_hold_count || !tids)
			abort();
		uatomic_store(&long_hold_stop, 0);
		long_hold_max_wait = 0;
		for (i = 0; i < nr_threads; i++) {
			if (pthread_create(&tids[i], NULL, long_hold_worker,
					(void *) (uintptr_t) i))
				abort();
		}
		{
			struct timespec ts = {
				.tv_sec = LONG_HOLD_RUN_NS / 1000000000ULL,
				.tv_nsec = LONG_HOLD_RUN_NS % 1000000000ULL,
			};

			nanosleep(&ts, NULL);
		}
		uatomic_store(&long_hold_stop, 1);
		for (i = 0; i < nr_threads; i++) {
			pthread_join(tids[i], NULL);
			if (long_hold_count[i] < min)
				min = long_hold_count[i];
			if (long_hold_count[i] > max)
				max = long_hold_count[i];
		}
		if (attr & CDS_FAIR_MUTEX_BOUNDED_WAIT)
			ok(min >= 1 && !uatomic_load(&overlap_detected),
				"%s: long holds: each thread took the lock "
				"(per thread: min %lu, max %lu)",
				mode, min, max);
		else
			ok(min >= 1 && min >= max / 8 &&
					!uatomic_load(&overlap_detected),
				"%s: long holds: each thread took the lock "
				"at least 1/8 as often as the most (per "
				"thread: min %lu, max %lu)", mode, min, max);
		ok(long_hold_max_wait < long_hold_bound_ns(),
			"%s: long holds: worst wait %.1f ms (bound %.0f ms)",
			mode, long_hold_max_wait / 1e6,
			long_hold_bound_ns() / 1e6);
		free(tids);
		free(long_hold_count);
	}

	/* 14. Oversubscription. */
	{
		unsigned long n, c0 = protected_counter;
#ifdef CDS_FAIR_MUTEX_STATS
		struct __cds_fair_mutex_bw_stats st0 = mutex.u.bw.pol.st;
#endif

		n = run_soak();
		ok(!uatomic_load(&overlap_detected) &&
				uatomic_load(&max_in_cs) == 1 &&
				protected_counter - c0 == n,
			"%s: oversubscription: never more than one holder, "
			"%lu critical sections, counter exact", mode, n);
#ifdef CDS_FAIR_MUTEX_STATS
		if (attr & CDS_FAIR_MUTEX_BOUNDED_WAIT) {
			print_stats(mode, "oversubscription",
				&mutex.u.bw.pol.st, &st0);
			print_stats(mode, "whole mode", &mutex.u.bw.pol.st,
				NULL);
		}
#endif
	}
}

int main(int argc, char **argv)
{
	if (argc > 1)
		nr_threads = atoi(argv[1]);
	if (argc > 2)
		nr_iter = strtoul(argv[2], NULL, 10);

	plan_tests(NR_TESTS);
	run_mode(0, "fifo");
	run_mode(CDS_FAIR_MUTEX_BOUNDED_WAIT, "bounded wait");
	return exit_status();
}
