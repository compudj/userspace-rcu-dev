// SPDX-FileCopyrightText: 2023 Mathieu Desnoyers <mathieu.desnoyers@efficios.com>
//
// SPDX-License-Identifier: LGPL-2.1-or-later

/*
 * Userspace RCU library - Grace period polling API
 */

#include <pthread.h>
#include <stdbool.h>

#include <urcu/urcu-poll.h>
#include <urcu/call-rcu.h>
#include <urcu/uatomic.h>

/*
 * The worker callback and the slow path of start_poll_synchronize_rcu()
 * update these fields under @lock.  Two paths take no lock:
 * poll_state_synchronize_rcu() and the fast path of
 * start_poll_synchronize_rcu().  They load @current_state and @active,
 * and the fast path raises @latest_target with a cmpxchg.  So every
 * access to these three fields which can race with them is atomic, and
 * every path raises @latest_target with a cmpxchg
 * (urcu_poll_raise_target()).
 */
struct urcu_poll_worker_state {
	struct urcu_gp_poll_state current_state;
	struct urcu_gp_poll_state latest_target;	/* Most recent snapshot taken */
	struct rcu_head rcu_head;
	pthread_mutex_t lock;
	bool active;
};

static struct urcu_poll_worker_state poll_worker_gp_state = {
	.lock = PTHREAD_MUTEX_INITIALIZER,
};

/*
 * Raise @latest_target to @target, unless it is already at or above it.
 * A cmpxchg loop, so that a raise never lowers a concurrent one.  A
 * successful cmpxchg is a full barrier.
 */
static
void urcu_poll_raise_target(unsigned long target)
{
	unsigned long old, prev;

	old = uatomic_load(&poll_worker_gp_state.latest_target.grace_period_id);
	while ((long)(target - old) > 0) {
		prev = uatomic_cmpxchg(&poll_worker_gp_state.latest_target.grace_period_id,
			old, target);
		if (prev == old)
			break;
		old = prev;
	}
}

static
void urcu_poll_worker_cb(struct rcu_head *head __attribute__((__unused__)))
{
	unsigned long current_gp;

	mutex_lock(&poll_worker_gp_state.lock);
	/*
	 * A new grace period has been reached.  The release store pairs
	 * with the acquire load of poll_state_synchronize_rcu().
	 */
	current_gp = poll_worker_gp_state.current_state.grace_period_id + 1;
	uatomic_store(&poll_worker_gp_state.current_state.grace_period_id,
		current_gp, CMM_RELEASE);
	if ((long)(uatomic_load(&poll_worker_gp_state.latest_target.grace_period_id) - current_gp) >= 0) {
		/* Need to re-queue. */
		call_rcu(&poll_worker_gp_state.rcu_head, urcu_poll_worker_cb);
	} else {
		/* No target seen at or after this grace period. */
		uatomic_store(&poll_worker_gp_state.active, false);
		/*
		 * A fast-path starter may have raised @latest_target after
		 * the load above.  This is store buffering.  The starter
		 * stores @latest_target, then loads @active.  The worker
		 * stores @active, then loads @latest_target.  With a full
		 * barrier on each side, at least one of them sees the other.
		 * So either the starter sees the worker idle and takes the
		 * slow path, or the worker sees the new target and re-queues
		 * here.  See doc/litmus/URCU-poll-start+idle.litmus.
		 */
		cmm_smp_mb();
		if ((long)(uatomic_load(&poll_worker_gp_state.latest_target.grace_period_id) - current_gp) >= 0) {
			uatomic_store(&poll_worker_gp_state.active, true);
			call_rcu(&poll_worker_gp_state.rcu_head, urcu_poll_worker_cb);
		}
	}
	mutex_unlock(&poll_worker_gp_state.lock);
}

/*
 * Start polling on grace period. If no worker is currently active,
 * snapshot the current value and start a worker callback. If the worker
 * is currently active, snapshot the current value + 1, and set this
 * value as the latest snapshot, which will cause the worker to re-queue
 * itself with call_rcu to issue one more grace period.
 *
 * Because it uses call_rcu, it needs to be called from a registered RCU
 * thread.
 */
struct urcu_gp_poll_state start_poll_synchronize_rcu(void)
{
	struct urcu_gp_poll_state new_target_gp_state;
	bool was_active = false;

	/*
	 * Order the caller's prior accesses, such as the removal of an
	 * object, before the load of the counter which sets the target.
	 * The grace period of the target then begins after them.  The
	 * mutex of the slow path gives the same order.  The fast path may
	 * do no cmpxchg (another starter may have raised the target
	 * already), so it needs this barrier.  See
	 * doc/litmus/URCU-poll-start+gp.litmus.
	 */
	cmm_smp_mb();

	/*
	 * Fast path, without the mutex, while the worker is active.  The
	 * target is the counter + 1, as on the slow path when the worker
	 * is active.  Raise @latest_target to it, then check that the
	 * worker is still active.  If it went idle meanwhile, it may not
	 * have seen the new target: take the slow path.  The full barrier
	 * pairs with the one in urcu_poll_worker_cb() after the worker
	 * goes idle.
	 */
	if (uatomic_load(&poll_worker_gp_state.active)) {
		unsigned long target;

		target = uatomic_load(&poll_worker_gp_state.current_state.grace_period_id) + 1;
		urcu_poll_raise_target(target);
		cmm_smp_mb();
		if (uatomic_load(&poll_worker_gp_state.active)) {
			new_target_gp_state.grace_period_id = target;
			return new_target_gp_state;
		}
	}

	mutex_lock(&poll_worker_gp_state.lock);
	new_target_gp_state.grace_period_id = poll_worker_gp_state.current_state.grace_period_id;
	was_active = poll_worker_gp_state.active;
	if (!was_active)
		uatomic_store(&poll_worker_gp_state.active, true);
	else
		new_target_gp_state.grace_period_id++;
	/*
	 * A fast-path starter may have raised @latest_target above this
	 * target already, without the mutex.  Do not lower it.
	 */
	urcu_poll_raise_target(new_target_gp_state.grace_period_id);
	if (!was_active)
		call_rcu(&poll_worker_gp_state.rcu_head, urcu_poll_worker_cb);
	mutex_unlock(&poll_worker_gp_state.lock);
	return new_target_gp_state;
}

/*
 * Poll the grace period state. Return true if quiescence was reached
 * since the snapshot was taken, return false if quiescence was not
 * reached since snapshot.
 */
bool poll_state_synchronize_rcu(struct urcu_gp_poll_state target_gp_state)
{
	unsigned long current_gp;

	/*
	 * Take no lock and store nothing: a caller may poll in a loop.  The
	 * acquire load pairs with the release store of
	 * urcu_poll_worker_cb().  When the target is reached, every access
	 * after this call is ordered after the grace period.  See
	 * doc/litmus/URCU-poll-start+gp.litmus.
	 */
	current_gp = uatomic_load(&poll_worker_gp_state.current_state.grace_period_id,
		CMM_ACQUIRE);
	return (long)(target_gp_state.grace_period_id - current_gp) < 0;
}
