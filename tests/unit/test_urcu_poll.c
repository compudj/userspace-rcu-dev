// SPDX-FileCopyrightText: 2026 Mathieu Desnoyers <mathieu.desnoyers@efficios.com>
//
// SPDX-License-Identifier: GPL-2.0-or-later

/*
 * Test the start of a polled grace period on each flavor
 * (start_poll_synchronize_rcu() and poll_state_synchronize_rcu()).
 *
 * A start takes no mutex while the poll worker is active: the fast path
 * of src/urcu-poll-impl.h.  It runs only when a start comes while a
 * grace period of another start is still pending.  A test with one
 * updater, which waits for each poll in turn, never runs it.
 *
 * The witness: this program defines pthread_mutex_lock() and
 * pthread_mutex_trylock().  The flavor libraries call both through the
 * dynamic linker, so they reach these definitions.  (Some builds take
 * the mutex with trylock in a loop.)  These count the takes of the
 * calling thread while it is inside a start.  The slow path takes the
 * mutex, so a start which took no mutex ran the fast path.
 *
 * Per flavor:
 *   1. One thread starts a poll, and waits until the poll returns true.
 *      Then it waits for the worker callback with rcu_barrier().  The
 *      worker is then idle, so the next start takes the slow path.
 *      Every start must count a mutex take.  This shows that the
 *      witness sees the takes of the library.
 *   2. Several threads start and poll at once.  Every poll must end
 *      within POLL_BOUND_MS, and at least one start must take no mutex.
 */

#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif

#include <dlfcn.h>
#include <pthread.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <sched.h>
#include <time.h>
#include <unistd.h>

#include <urcu/flavor.h>
#include <urcu/uatomic.h>

#include "tap.h"

extern const struct rcu_flavor_struct urcu_memb_flavor;
extern const struct rcu_flavor_struct urcu_mb_flavor;
extern const struct rcu_flavor_struct urcu_bp_flavor;
extern const struct rcu_flavor_struct urcu_qsbr_flavor;

#define NR_FLAVORS		4
#define TESTS_PER_FLAVOR	3
#define SERIAL_STARTS		20
#define MAX_THREADS		8
#define RUN_MS			1000
#define POLL_BOUND_MS		10000

static const struct {
	const char *name;
	const struct rcu_flavor_struct *flavor;
	bool qsbr;
} flavors[NR_FLAVORS] = {
	{ "memb", &urcu_memb_flavor, false },
	{ "mb", &urcu_mb_flavor, false },
	{ "bp", &urcu_bp_flavor, false },
	{ "qsbr", &urcu_qsbr_flavor, true },
};

/* The witness.  Thread-local: a start counts only its own takes. */
static __thread int counting;
static __thread unsigned long nr_takes;

static int (*real_lock)(pthread_mutex_t *);
static int (*real_trylock)(pthread_mutex_t *);

/*
 * Library constructors may take a mutex before main(), so look the real
 * functions up on first use.  Two threads may race on it: both store
 * the same value.
 */
static void *real_fn(void *volatile *cache, const char *name)
{
	void *fn = uatomic_load(cache, CMM_RELAXED);

	if (!fn) {
		fn = dlsym(RTLD_NEXT, name);
		if (!fn)
			abort();
		uatomic_store(cache, fn, CMM_RELAXED);
	}
	return fn;
}

int pthread_mutex_lock(pthread_mutex_t *mutex)
{
	int (*fn)(pthread_mutex_t *);

	if (counting)
		nr_takes++;
	fn = (int (*)(pthread_mutex_t *)) real_fn((void *volatile *) &real_lock,
			"pthread_mutex_lock");
	return fn(mutex);
}

int pthread_mutex_trylock(pthread_mutex_t *mutex)
{
	int (*fn)(pthread_mutex_t *);

	if (counting)
		nr_takes++;
	fn = (int (*)(pthread_mutex_t *)) real_fn((void *volatile *) &real_trylock,
			"pthread_mutex_trylock");
	return fn(mutex);
}

static unsigned long now_ms(void)
{
	struct timespec ts;

	clock_gettime(CLOCK_MONOTONIC, &ts);
	return (unsigned long) ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}

/* Start a poll.  Return true if the start took no mutex. */
static bool start_poll(const struct rcu_flavor_struct *f,
		struct urcu_gp_poll_state *state)
{
	unsigned long takes;

	nr_takes = 0;
	counting = 1;
	*state = f->update_start_poll_synchronize_rcu();
	counting = 0;
	takes = nr_takes;
	return takes == 0;
}

/* Wait until @state is reached.  Return false after POLL_BOUND_MS. */
static bool wait_poll(const struct rcu_flavor_struct *f, bool qsbr,
		struct urcu_gp_poll_state state)
{
	unsigned long start = now_ms();

	while (!f->update_poll_state_synchronize_rcu(state)) {
		if (qsbr)
			f->read_quiescent_state();
		if (now_ms() - start > POLL_BOUND_MS)
			return false;
		(void) sched_yield();
	}
	return true;
}

struct thread_arg {
	const struct rcu_flavor_struct *flavor;
	bool qsbr;
	unsigned long end_ms;
	unsigned long starts, fast, stuck;
};

static void *poll_thread(void *_arg)
{
	struct thread_arg *arg = _arg;
	const struct rcu_flavor_struct *f = arg->flavor;

	f->register_thread();
	while (now_ms() < arg->end_ms) {
		struct urcu_gp_poll_state state;

		if (start_poll(f, &state))
			arg->fast++;
		arg->starts++;
		if (!wait_poll(f, arg->qsbr, state)) {
			arg->stuck++;
			break;
		}
		if (arg->qsbr)
			f->read_quiescent_state();
	}
	f->unregister_thread();
	return NULL;
}

static void test_flavor(const char *name, const struct rcu_flavor_struct *f,
		bool qsbr, unsigned int nr_threads)
{
	struct thread_arg args[MAX_THREADS];
	pthread_t tids[MAX_THREADS];
	unsigned long starts = 0, fast = 0, stuck = 0, end_ms;
	unsigned int i, locked = 0;
	bool serial_ok = true;

	/* 1. Serial starts: each finds the worker idle. */
	f->register_thread();
	for (i = 0; i < SERIAL_STARTS; i++) {
		struct urcu_gp_poll_state state;

		if (!start_poll(f, &state))
			locked++;
		if (!wait_poll(f, qsbr, state)) {
			serial_ok = false;
			break;
		}
		/* Wait for the worker callback: the worker is then idle. */
		if (qsbr)
			f->thread_offline();
		f->barrier();
		if (qsbr)
			f->thread_online();
	}
	f->unregister_thread();
	ok(serial_ok && locked == SERIAL_STARTS,
		"%s: each of %u serial starts takes the mutex (%u did)",
		name, SERIAL_STARTS, locked);

	/* 2. Concurrent starts. */
	end_ms = now_ms() + RUN_MS;
	for (i = 0; i < nr_threads; i++) {
		args[i] = (struct thread_arg) {
			.flavor = f, .qsbr = qsbr, .end_ms = end_ms,
		};
		if (pthread_create(&tids[i], NULL, poll_thread, &args[i]))
			abort();
	}
	for (i = 0; i < nr_threads; i++) {
		if (pthread_join(tids[i], NULL))
			abort();
		starts += args[i].starts;
		fast += args[i].fast;
		stuck += args[i].stuck;
	}
	ok(stuck == 0, "%s: every poll of %u threads ends (%lu stuck)",
		name, nr_threads, stuck);
	ok(fast > 0, "%s: a start takes no mutex while the worker runs "
		"(%lu of %lu starts)", name, fast, starts);
}

int main(void)
{
	unsigned int i, nr_threads;
	long nr_cpus;

#ifndef __ELF__
	/* The witness needs run-time binding of pthread_mutex_lock(). */
	plan_skip_all("needs ELF symbol interposition");
#endif
	plan_tests(NR_FLAVORS * TESTS_PER_FLAVOR);

	nr_cpus = sysconf(_SC_NPROCESSORS_ONLN);
	nr_threads = nr_cpus > MAX_THREADS ? MAX_THREADS :
		nr_cpus < 2 ? 2 : (unsigned int) nr_cpus;

	for (i = 0; i < NR_FLAVORS; i++)
		test_flavor(flavors[i].name, flavors[i].flavor,
			flavors[i].qsbr, nr_threads);

	return exit_status();
}
