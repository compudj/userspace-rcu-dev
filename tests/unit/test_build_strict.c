// SPDX-FileCopyrightText: 2026 Mathieu Desnoyers <mathieu.desnoyers@efficios.com>
//
// SPDX-License-Identifier: GPL-2.0-or-later

/*
 * Build the inline (_LGPL_SOURCE) headers in strict ISO C mode.  The
 * Makefile builds this file twice, with -std=c99 and with -std=c11.  It
 * passes no config.h and no feature-test macro.  So a function which
 * the C library declares only under such a macro fails the build.
 *
 * Each header below includes the wait ladder (<urcu/wait-ladder.h>).
 * These exported headers are left out, because today they need a
 * feature-test macro:
 *   - the flavor headers of memb, mb and qsbr, such as <urcu/urcu.h>:
 *     <urcu/futex.h> calls syscall();
 *   - <urcu/fair-mutex.h>, which also calls sched_getaffinity();
 *   - most <urcu/rcu-txn*.h> headers, which call sched_getcpu() or
 *     posix_memalign().
 * <urcu/urcu-bp.h> does not include <urcu/futex.h>, so it is built here.
 */

#define _LGPL_SOURCE

#include <stddef.h>

#include <urcu/config.h>

#include "tap.h"

/*
 * A build with the compiler's atomic builtins needs C11: <urcu/compiler.h>
 * refuses C99 then.  The C99 build of such a configuration skips the
 * headers.
 */
#if defined(CONFIG_RCU_USE_ATOMIC_BUILTINS) && \
	!(defined(__STDC_VERSION__) && __STDC_VERSION__ >= 201112L)
# define TEST_BUILD_STRICT_SKIP
#endif

#ifndef TEST_BUILD_STRICT_SKIP
#include <urcu/wait-ladder.h>
#include <urcu/wfstack.h>
#include <urcu/wfcqueue.h>
#include <urcu/rculfqueue.h>
#include <urcu/call-rcu.h>
#include <urcu/urcu-bp.h>
#include <urcu/cds.h>
#include <urcu/fractal-trie.h>

static void test_wfstack(void)
{
	struct cds_wfs_stack s;
	struct cds_wfs_node n;

	cds_wfs_init(&s);
	cds_wfs_node_init(&n);
	cds_wfs_push(&s, &n);
	ok(cds_wfs_pop_blocking(&s) == &n && cds_wfs_empty(&s),
		"cds_wfs push, pop");
	cds_wfs_destroy(&s);
}

static void test_wfcqueue(void)
{
	struct cds_wfcq_head head;
	struct cds_wfcq_tail tail;
	struct cds_wfcq_node n;

	cds_wfcq_init(&head, &tail);
	cds_wfcq_node_init(&n);
	cds_wfcq_enqueue(&head, &tail, &n);
	ok(cds_wfcq_dequeue_blocking(&head, &tail) == &n &&
		cds_wfcq_empty(&head, &tail), "cds_wfcq enqueue, dequeue");
	cds_wfcq_destroy(&head, &tail);
}

static void test_wait_ladder(void)
{
	struct urcu_wait_ladder wl = URCU_WAIT_LADDER_INIT;

	/* One sleep on the first microsecond rung. */
	urcu_wait_ladder_wait(&wl, 0);
	ok(wl.step == 1, "urcu_wait_ladder_wait");
}

#endif /* !TEST_BUILD_STRICT_SKIP */

int main(void)
{
#ifdef TEST_BUILD_STRICT_SKIP
	plan_skip_all("compiler atomics need C11");
	return exit_status();
#else
	plan_tests(3);

	test_wfstack();
	test_wfcqueue();
	test_wait_ladder();

	return exit_status();
#endif
}
