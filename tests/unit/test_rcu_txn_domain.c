// SPDX-FileCopyrightText: 2026 Mathieu Desnoyers <mathieu.desnoyers@efficios.com>
//
// SPDX-License-Identifier: LGPL-2.1-or-later

/*
 * Unit test for the RCU domain of the transaction descriptors
 * (urcu/rcu-txn-domain.h).
 *
 * Readers enter the domain, load a shared object, and check several times that
 * it is still live before they leave.  The updater replaces the object, waits
 * for a grace period of the domain, then poisons the old one.  A reader which
 * finds a poisoned object inside its section is a grace period that returned
 * too early.  The old object is freed only after the NEXT grace period.
 *
 * Some readers move to another CPU inside their section, so a section begins
 * on one CPU's counters and ends on another CPU: the grace period must still
 * see it.
 *
 * Several updaters, each with its own object, wait at the same time, so they
 * share grace periods: the test checks that fewer grace periods ran than were
 * asked for, and that sharing lost none of them.
 *
 * TXN_DOMAIN_RED=1 skips the wait (red control): the test must then fail.
 * TXN_DOMAIN_MS sets the duration (default 2000 ms).
 */

#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif

#include <pthread.h>
#include <sched.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <time.h>
#include <unistd.h>

#include "tap.h"
#include <urcu/uatomic.h>
#include <urcu/rcu-txn-domain.h>

#define NR_TESTS	5
#define NR_READERS	8
#define NR_UPDATERS	4

struct obj {
	int alive;	/* 1 live, 0 poisoned */
};

static struct obj *shared[NR_UPDATERS];
static int stop;
static bool red;
static unsigned long nr_bad, nr_sections, nr_migrations, nr_calls, nr_unsynced;

static double now_ms(void)
{
	struct timespec ts;

	clock_gettime(CLOCK_MONOTONIC, &ts);
	return ts.tv_sec * 1e3 + ts.tv_nsec / 1e6;
}

static void move_to_other_cpu(unsigned int *seed)
{
	cpu_set_t set;
	long n = sysconf(_SC_NPROCESSORS_ONLN);
	int cpu = sched_getcpu();

	if (n < 2 || cpu < 0)
		return;
	CPU_ZERO(&set);
	CPU_SET((cpu + 1 + (int) (rand_r(seed) % (unsigned int) (n - 1))) % (int) n, &set);
	if (!sched_setaffinity(0, sizeof(set), &set))
		uatomic_inc(&nr_migrations, CMM_RELAXED);
}

static void *reader(void *arg)
{
	unsigned int seed = (unsigned int) (uintptr_t) arg;
	bool migrate = ((uintptr_t) arg) & 1;
	unsigned long n = 0;

	while (!uatomic_load(&stop, CMM_RELAXED)) {
		struct urcu_txn_domain_read_state rs;
		struct obj *p;
		int i;

		urcu_txn_domain_read_begin(&urcu_txn_domain, &rs);
		p = uatomic_load(&shared[n % NR_UPDATERS], CMM_ACQUIRE);
		if (migrate && (rand_r(&seed) & 0xff) == 0)
			move_to_other_cpu(&seed);
		for (i = 0; i < 16; i++) {
			if (!uatomic_load(&p->alive, CMM_RELAXED))
				uatomic_inc(&nr_bad, CMM_RELAXED);
			caa_cpu_relax();
		}
		urcu_txn_domain_read_end(&urcu_txn_domain, &rs);
		n++;
	}
	uatomic_add(&nr_sections, n, CMM_RELAXED);
	return NULL;
}

static struct obj *obj_new(void)
{
	struct obj *o = (struct obj *) malloc(sizeof(*o));

	if (!o)
		abort();
	o->alive = 1;
	return o;
}

static void *updater(void *arg)
{
	struct obj **slot = &shared[(uintptr_t) arg];
	struct obj *to_free = NULL;
	unsigned long n = 0;

	while (!uatomic_load(&stop, CMM_RELAXED)) {
		struct obj *old = *slot;

		uatomic_store(slot, obj_new(), CMM_RELEASE);
		if (!red && !urcu_txn_domain_synchronize())
			uatomic_inc(&nr_unsynced, CMM_RELAXED);
		uatomic_store(&old->alive, 0, CMM_RELAXED);
		/* Readers may still hold a pointer to it until the next GP. */
		free(to_free);
		to_free = red ? NULL : old;	/* red: leak, never free */
		n++;
	}
	free(to_free);
	uatomic_add(&nr_calls, n, CMM_RELAXED);
	return NULL;
}

int main(void)
{
	pthread_t th[NR_READERS], up[NR_UPDATERS];
	const char *ms_env = getenv("TXN_DOMAIN_MS");
	double duration = ms_env ? atof(ms_env) : 2000.0, t0, t;
	unsigned long gp0;
	int i;

	red = getenv("TXN_DOMAIN_RED") != NULL;
	plan_tests(NR_TESTS);

	ok(urcu_txn_domain.percpu != NULL, "domain initialized (%d CPUs)",
		urcu_txn_domain.nr_cpus);
	t0 = now_ms();
	ok(urcu_txn_domain_synchronize(), "grace period with no reader");
	diag("idle grace period: %.3f ms", now_ms() - t0);

	for (i = 0; i < NR_UPDATERS; i++)
		shared[i] = obj_new();
	for (i = 0; i < NR_READERS; i++)
		if (pthread_create(&th[i], NULL, reader, (void *) (uintptr_t) (i + 1)))
			abort();
	gp0 = uatomic_load(&urcu_txn_domain.nr_gp, CMM_RELAXED);
	for (i = 0; i < NR_UPDATERS; i++)
		if (pthread_create(&up[i], NULL, updater, (void *) (uintptr_t) i))
			abort();
	t0 = now_ms();
	do {
		usleep(10000);
		t = now_ms();
	} while (t - t0 < duration);
	uatomic_store(&stop, 1, CMM_RELAXED);
	for (i = 0; i < NR_UPDATERS; i++)
		pthread_join(up[i], NULL);
	for (i = 0; i < NR_READERS; i++)
		pthread_join(th[i], NULL);
	for (i = 0; i < NR_UPDATERS; i++)
		free(shared[i]);

	gp0 = uatomic_load(&urcu_txn_domain.nr_gp, CMM_RELAXED) - gp0;
	diag("%lu synchronize calls, %lu grace periods run (%.1f calls each), "
		"%lu read sections, %lu migrations inside a section%s",
		nr_calls, gp0, gp0 ? (double) nr_calls / (double) gp0 : 0.0,
		nr_sections, nr_migrations, red ? ", RED CONTROL (no wait)" : "");
	ok(nr_unsynced == 0, "every grace period ran");
	ok(red || gp0 < nr_calls, "concurrent callers shared grace periods");
	ok(nr_bad == 0, "no reader saw a poisoned object (%lu bad loads)",
		nr_bad);
	return exit_status();
}
