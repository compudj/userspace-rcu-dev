// SPDX-FileCopyrightText: 2026 Mathieu Desnoyers <mathieu.desnoyers@efficios.com>
//
// SPDX-License-Identifier: LGPL-2.1-or-later

/*
 * Fractal Trie: rekey hold.
 *
 * Internal implementation file.  Included exactly once from fractal-trie.c.
 *
 * A reader takes a hold on a trie, and new rekeys then wait until it releases
 * the hold.  A lookup, a rank query or a key walk takes one after some failed
 * tries (ft_move_try_failed()).  An application takes one for a scan
 * (cds_ft_rekey_hold()).
 *
 * The state is in struct ft_rekey_hold_state:
 *  - cnt[2]: the number of holds in each entry.  cur: the entry where new holds
 *    go;
 *  - turn: a FIFO lock.  Its owner is the rekey whose turn it is;
 *  - used: the number of rekeys which have a slot;
 *  - granted: the slots which are granted and not taken yet.
 *
 * A rekey needs a slot, which it takes before it raises the move gate.  At most
 * FT_REKEY_HOLD_CAP slots are in use or granted at any time.  With no hold, the
 * rekey takes a free slot.  Otherwise, it waits for the holds, in its turn:
 *
 *	wait until used == 0			(a)
 *	wait until cnt[!cur] == 0		(b)
 *	cur = !cur				the flip
 *	wait until cnt[!cur] == 0		(c)
 *	grant FT_REKEY_HOLD_CAP slots, to itself and to the next rekeys
 *
 * WHY TWO ENTRIES.  With one counter, holds which overlap would keep it above
 * 0, and the rekey would wait forever.  After the flip, new holds go to the
 * other entry.  The old one only gets the holds of readers which had already
 * loaded cur, at most one per thread.  So (c) ends once the holds end.
 *
 * WHAT A HOLD SEES.  At most FT_REKEY_HOLD_CAP rekeys commit during a hold,
 * because a commit needs a slot.  Call a batch the slots which one wait grants.
 * There are three cases:
 *  - the hold starts before (a) ends, or while no rekey waits for holds.  Only
 *    the slots in use or granted at that time can commit.  The next rekey which
 *    needs a new slot waits for the hold;
 *  - the hold starts after (a), and the rekey waits for it at (b) or (c).  No
 *    slot is in use, so no rekey commits during the hold;
 *  - the hold starts after (a), and the rekey does not wait for it.  Only the
 *    next batch can commit.  The rekey after that batch waits for the hold.
 *
 * (a) comes before (b) for this reason.  Suppose that the rekey waited for the
 * used slots after (b).  A hold could start between the two.  It would see an
 * older rekey commit, and then a full batch.
 *
 * WHO WAITS.  Holds and releases never wait.  A rekey waits before it raises
 * the gate, and owns nothing but the turn (and the lock of the application on
 * an EXTERNAL_SYNC trie).  It waits offline under QSBR: a rekey which has a
 * slot can wait for a grace period, and a thread which waited online for that
 * slot would block it.
 *
 * ORDERING.  See FT-rekey-hold in doc/litmus:
 *  - a full barrier after cnt[i]++, and one in the rekey between its read of
 *    used and its first read of cnt;
 *  - the flip and used-- are releases, and their reads are acquires;
 *  - cnt[i]-- is a release, and its read in the rekey an acquire;
 *  - a full barrier between cnt[i]-- or used-- and the read of @waiters, and in
 *    the waiter between @waiters++ and the check of its count.
 *
 * SLEEP AND WAKE-UP.  Several threads can sleep for different counts: the owner
 * of the turn, and callers of cds_ft_rekey_hold_sync().  They share one futex
 * word, @seq.  A waiter reads @seq, then checks its count, then sleeps if @seq
 * is still the same.  A waker changes a count, then increments @seq if there
 * are waiters.  @seq is never reset.  A flag which waiters set and wakers
 * clear would not do: a second waiter could set it again between the check and
 * the sleep of the first one, which would then sleep through its wake-up
 * (test_rekey_hold_sync_stream).
 *
 * The Spin models are in doc/spin/rekey-hold: rekey-hold.pml, and hold-wake.pml
 * for the wake-ups.
 */
#ifndef _FT_REKEY_HOLD_H
#define _FT_REKEY_HOLD_H

#include <limits.h>
#include <urcu/futex.h>

/* Polls of the condition before a waiter sleeps. */
#define FT_REKEY_HOLD_SPINS	100

/*
 * The number of holds which this thread has, on any trie.  A rekey by such a
 * thread could wait for its own hold.
 */
static __thread unsigned long ft_rekey_hold_depth;
static __thread struct cds_fair_mutex_node ft_rekey_turn_waiter;

#if defined(DEBUG_RCU) || defined(CONFIG_RCU_DEBUG)
/*
 * Test hook (_cds_ft_debug_rekey_hold_sleep_set_hook): called when a waiter is
 * about to sleep, after it checked its count.  A test widens that window, to
 * check that no wake-up is lost in it.  NULL: no hook.
 */
static void (*ft_rekey_hold_sleep_hook)(void);
#endif

static
void ft_rekey_hold_init(struct cds_ft *ft)
{
	struct ft_rekey_hold_state *hs = &ft->hold;

	hs->cnt[0] = hs->cnt[1] = 0;
	hs->cur = 0;
	hs->used = 0;
	hs->granted = 0;
	hs->waiters = 0;
	hs->seq = 0;
	cds_fair_mutex_init(&hs->turn);
}

/*
 * Wake the threads which wait for a count that the caller just changed.  Use
 * futex_async(): a release can run in a signal handler.
 */
static inline
void ft_rekey_hold_wake(struct ft_rekey_hold_state *hs)
{
	/* Order the change before the read of @waiters. */
	cmm_smp_mb();
	if (caa_likely(!uatomic_load(&hs->waiters, CMM_RELAXED)))
		return;
	uatomic_inc(&hs->seq);
	/* Order the new @seq before the wake-up. */
	cmm_smp_mb();
	(void) futex_async(&hs->seq, FUTEX_WAKE, INT_MAX, NULL, NULL, 0);
}

/* Wait until *@word is less than @below.  The last read is an acquire. */
static
void ft_rekey_hold_wait(struct ft_rekey_hold_state *hs, unsigned long *word,
		unsigned long below)
{
	unsigned int spins;

	for (spins = 0; spins < FT_REKEY_HOLD_SPINS; spins++) {
		if (uatomic_load(word, CMM_ACQUIRE) < below)
			return;
		caa_cpu_relax();
	}
	uatomic_inc(&hs->waiters);
	/* Order @waiters before the check of the count. */
	cmm_smp_mb();
	for (;;) {
		/* Read @seq before the check: see SLEEP AND WAKE-UP. */
		int32_t seq = uatomic_load(&hs->seq, CMM_ACQUIRE);

		if (uatomic_load(word, CMM_ACQUIRE) < below)
			break;
#if defined(DEBUG_RCU) || defined(CONFIG_RCU_DEBUG)
		if (caa_unlikely(ft_rekey_hold_sleep_hook != NULL))
			ft_rekey_hold_sleep_hook();
#endif
		/* Any return, an error included, checks again. */
		(void) futex_async(&hs->seq, FUTEX_WAIT, seq, NULL, NULL, 0);
	}
	uatomic_dec(&hs->waiters);
}

/*
 * Stop the process if the caller of @what would deadlock: it is in a read-side
 * section, or it has a hold.  Check it even with no hold in the way, so that a
 * misuse does not depend on timing.
 */
static
void ft_rekey_hold_check_caller(struct cds_ft *ft, const char *what)
{
	ft_bulk_refuse_read_section(ft);
	if (caa_unlikely(ft_rekey_hold_depth)) {
		fprintf(stderr, "[Fatal] Fractal Trie: %s on cds_ft=%p by a "
			"thread which has a rekey hold: it could wait for "
			"itself\n", what, (void *) ft);
		fflush(stderr);
		abort();
	}
}

/*
 * Go offline, then wait for the turn of the caller.  The caller goes online
 * again itself, once it has its slot or its hold.  See WHO WAITS.
 */
static inline
void ft_rekey_turn_lock(struct cds_ft *ft)
{
	ft->group->flavor->thread_offline();
	cds_fair_mutex_lock(&ft->hold.turn, &ft_rekey_turn_waiter);
}

static inline
void ft_rekey_turn_unlock(struct cds_ft *ft)
{
	(void) cds_fair_mutex_unlock(&ft->hold.turn, &ft_rekey_turn_waiter);
}

/*
 * Take a slot for a rekey of @ft, and wait for the holds in its way.  Call it
 * before the move gate.  Pass the result to ft_rekey_slot_put(), on every exit.
 * Return false if the rekey took no slot: an exclusive trie has no reader.
 */
static
bool ft_rekey_slot_get(struct cds_ft *ft)
{
	struct ft_rekey_hold_state *hs = &ft->hold;

	if (ft->exclusive)
		return false;
	ft_rekey_hold_check_caller(ft, "rekey");
	ft_rekey_turn_lock(ft);
	if (hs->granted) {
		uatomic_inc(&hs->used);
		hs->granted--;
		goto out;
	}
	ft_rekey_hold_wait(hs, &hs->used, FT_REKEY_HOLD_CAP);
	/*
	 * Order the read of @used before the reads of @cnt.  A hold which the
	 * commit of a finished rekey overlaps is then seen here.
	 */
	cmm_smp_mb();
	if (caa_unlikely(uatomic_load(&hs->cnt[0], CMM_ACQUIRE) ||
			uatomic_load(&hs->cnt[1], CMM_ACQUIRE))) {
		unsigned int old = hs->cur;

#ifndef FT_RED_REKEY_HOLD_NODRAIN
		ft_rekey_hold_wait(hs, &hs->used, 1);		/* (a) */
#endif
		cmm_smp_mb();
		ft_rekey_hold_wait(hs, &hs->cnt[!old], 1);	/* (b) */
		uatomic_store(&hs->cur, !old, CMM_RELEASE);	/* the flip */
		/* Order the flip before the read of the old entry. */
		cmm_smp_mb();
#ifndef FT_RED_REKEY_HOLD_NOWAIT
		ft_rekey_hold_wait(hs, &hs->cnt[old], 1);	/* (c) */
#endif
		hs->granted = FT_REKEY_HOLD_CAP - 1;
	}
	uatomic_inc(&hs->used);
out:
	ft_rekey_turn_unlock(ft);
	ft->group->flavor->thread_online();
	return true;
}

static
void ft_rekey_slot_put(struct cds_ft *ft, bool taken)
{
	struct ft_rekey_hold_state *hs = &ft->hold;

	if (!taken)
		return;
	/* Order the commit before the slot is free. */
	cmm_smp_mb();
	uatomic_dec(&hs->used);
	ft_rekey_hold_wake(hs);
}

void cds_ft_rekey_hold(struct cds_ft *ft, struct cds_ft_rekey_hold *h)
{
	struct ft_rekey_hold_state *hs = &ft->hold;

	ft_rekey_hold_depth++;
	h->entry = uatomic_load(&hs->cur, CMM_ACQUIRE);
	uatomic_inc(&hs->cnt[h->entry]);
	/* Order the hold before the reads under it. */
	cmm_smp_mb();
}

void cds_ft_rekey_release(struct cds_ft *ft, struct cds_ft_rekey_hold *h)
{
	struct ft_rekey_hold_state *hs = &ft->hold;

	/* Order the reads under the hold before its end. */
	cmm_smp_mb();
	uatomic_dec(&hs->cnt[h->entry]);
	ft_rekey_hold_wake(hs);
	ft_rekey_hold_depth--;
}

void cds_ft_rekey_hold_sync(struct cds_ft *ft, struct cds_ft_rekey_hold *h)
{
	struct ft_rekey_hold_state *hs = &ft->hold;

	/* An exclusive trie has one user, so no rekey to wait for. */
	if (ft->exclusive) {
		cds_ft_rekey_hold(ft, h);
		return;
	}
	ft_rekey_hold_check_caller(ft, "cds_ft_rekey_hold_sync");
	ft_rekey_turn_lock(ft);
	/*
	 * Take back the slots which no rekey took.  If no other rekey comes,
	 * nothing else would use them up.
	 */
	hs->granted = 0;
	cds_ft_rekey_hold(ft, h);
	ft_rekey_turn_unlock(ft);
	/* The rekeys which already have a slot. */
	ft_rekey_hold_wait(hs, &hs->used, 1);
	ft->group->flavor->thread_online();
}

#endif /* _FT_REKEY_HOLD_H */
