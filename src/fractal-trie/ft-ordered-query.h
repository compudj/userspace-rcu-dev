// SPDX-FileCopyrightText: 2012-2026 Mathieu Desnoyers <mathieu.desnoyers@efficios.com>
//
// SPDX-License-Identifier: LGPL-2.1-only

/*
 * src/fractal-trie/ft-ordered-query.h
 *
 * Userspace RCU library - Fractal Trie: ordered-trie query operations --
 * rank / select / skip.
 *
 *   rank   -- cds_ft_count_keys / cds_ft_count_keys_prefix
 *   select -- cds_ft_lookup_nth / cds_ft_lookup_nth_last
 *   skip   -- cds_ft_iter_skip_forward / cds_ft_iter_skip_reverse
 *
 * These ordered-position queries are read-only.  They walk the trie and use
 * the per-node key counters to skip whole subtrees in O(depth).  The
 * iterator skip also uses ft_rebuild_path for its cursor.  They were parked
 * at the tail of ft-merge.h after the merge consolidation.  They have
 * nothing to do with merge.
 *
 * Implementation unit: fractal-trie.c #includes it once, in dependency
 * order, directly after ft-merge.h.  It is not a standalone header.
 *
 * It sits in the write zone on purpose, after the shared-scanner redirect.
 * Rank, select and skip are cold compared to point lookups.  So they share
 * the out-of-line node scanners instead of inlining a copy at each site.
 */
#ifndef FRACTAL_TRIE_IMPL
#error "ft-ordered-query.h is an implementation unit; #include it from fractal-trie.c only"
#endif

/*
 * Return the count of @nf for the rank queries.  It is its nr_keys, or
 * ft_rank_count_at for an uncounted node.
 */
static inline
unsigned long ft_rank_node_count(struct cds_ft *ft,
		struct cds_ft_inode_flag *nf)
{
	bool uncounted;

	if (caa_likely(!ft_rank_uncounted_on(ft)))
		return ft_nr_keys_load(cds_ft_item_to_metadata(ft_node_ptr(nf)));
	/*
	 * A query with reader promotion notes a candidate
	 * (ft_rank_rd_begin).
	 */
	return ft_rank_count_at_rd(ft, nf, ft_rank_rd_cur, NULL, &uncounted);
}

/*
 * Count keys in a child node (nr_keys if internal, 1 if external).
 */
static inline
unsigned long ft_child_key_count(struct cds_ft *ft,
		struct cds_ft_inode_flag *child)
{
	if (!ft_node_external(child))
		return ft_rank_node_count(ft, child);
	return 1;
}

/*
 * Handle compressed node in cds_ft_lookup_nth().
 *
 * Fill the compressed path into ordinal_key.  Advance level and
 * node_flag past the compressed segment.
 *
 * Return FT_DESCENT_BREAK if the child is an external (leaf) node,
 * FT_DESCENT_CONTINUE otherwise.
 */
static
enum ft_descent_action ft_lookup_nth_compressed(
		struct cds_ft_inode_flag **node_flag_p,
		int *level_p, uint8_t *ordinal_key)
{
	struct cds_ft_inode_flag *node_flag = *node_flag_p;
	int level = *level_p;
	struct cds_ft_compressed_node *cn =
		ft_compressed_node_ptr(node_flag);

	ft_fill_compressed_path(cn, ordinal_key, level - 1);
	level += cn->len - 1;
	node_flag = ft_cn_child_dereference_acquire_prefetch(cn);
	assert(node_flag != NULL);	/* compressed node always has a live child (by construction) */
	if (ft_node_external(node_flag)) {
		/*
		 * The caller's loop exits on BREAK, so it skips the level++
		 * that lands a descended child at its depth.  Take that step
		 * here, so the leaf's key length counts the run's last byte.
		 */
		*node_flag_p = node_flag;
		*level_p = level + 1;
		return FT_DESCENT_BREAK;
	}
	*node_flag_p = node_flag;
	*level_p = level;
	return FT_DESCENT_CONTINUE;
}

/*
 * Lookup the nth key (0-indexed) in forward (smallest-first) order.
 *
 * Descends through the trie using per-node nr_keys counters to skip
 * entire subtrees, yielding O(depth) time complexity rather than
 * O(n) iteration.
 *
 * At each internal node:
 * 1. If external_nodes are present, they represent the key at this
 *    depth (shortest in the subtree). If n == 0, found. Else n -= 1.
 * 2. Iterate children in ascending ordinal order. For each child,
 *    determine its key count (nr_keys if internal, 1 if external).
 *    If n < count, descend. Else n -= count and continue.
 */
/*
 * Fail a rank or skip pass which met a state that a trie at rest never
 * has.  Tear the witness of the pass, so that the query tries again.
 *
 * A rekey causes three such states, when it moves a node which the pass
 * reads:
 *   - ft_skip_reanchor() returns NULL: the child moved to a shorter key,
 *     and the slot is stale;
 *   - the rewind does not fit: the child moved to a longer key
 *     (ft_rank_rewind_fits());
 *   - the pass counts its depth past the maximum key length: the node moved
 *     to a shorter key, next to longer ones (FT_RANK_CHECK_KEY_END()).
 * Only a pass during a move meets them, and such a pass has a witness.
 * So the assert below holds on a valid trie.
 *
 * ft_skip_reanchor() also returns NULL on a malformed trie: the parent
 * chain has a cycle, or a skip pointer sits at the root.  Without a
 * witness, the assert then stops the program.  An NDEBUG build returns
 * NOT_FOUND.
 */
#define FT_RANK_PASS_TORN()						\
	do {								\
		assert(wit);						\
		if (wit)						\
			ft_witness_tear(wit);				\
		iter->node = NULL;					\
		iter->cache_valid = false;				\
		iter->path_len = 0;					\
		iter->status = CDS_FT_STATUS_NOT_FOUND;			\
		goto end;						\
	} while (0)

/*
 * Tear a rank or skip pass whose next write would end past the maximum key
 * length.  @end_depth is the number of key bytes from the root to the end
 * of that write.
 *
 * At rest no key ends past that length.  During a move, the pass can count
 * its depth too large (see FT_RANK_PASS_TORN()).  The write would then go
 * past the end of the key buffer.
 *
 * Use it before each write of the key buffer.  Two places need no check:
 *   - ft_rebuild_path() writes only bytes of the start key, whose length
 *     ft_rank_skip_run() checked;
 *   - the copy to the iterator takes only bytes which the pass already
 *     wrote.
 * The inequality walk makes the same check (see FT_INEQ_CLIMB_TORN()).
 */
#define FT_RANK_CHECK_KEY_END(end_depth)				\
	do {								\
		if (caa_unlikely((ssize_t) (end_depth) >		\
				(ssize_t) ft->group->max_key_len))	\
			FT_RANK_PASS_TORN();				\
	} while (0)

/*
 * Return true if a rank or skip pass can back up by @rewind bytes without
 * going before the start of its key buffer.  Otherwise the caller must
 * fail the pass with FT_RANK_PASS_TORN().  @child_depth is the number of
 * key bytes from the root to the start of the skip pointer's run.
 *
 * The rewind always fits while no key moves.  The merged run then starts
 * on the path which the pass came down.  A rekey can move the skip child
 * to a longer key after the pass loaded the slot.  @rewind is then
 * measured on the new path, and can exceed @child_depth.
 *
 * A rewind measured on a new path can also fit.  The pass then goes on at a
 * wrong depth.  FT_RANK_CHECK_KEY_END() keeps it inside its buffer, and the
 * check of the move count rejects its result.
 */
static inline
bool ft_rank_rewind_fits(int child_depth, unsigned int rewind)
{
	return (unsigned int) child_depth >= rewind;
}

/*
 * A RANK PASS WHICH RAN SHORT.  A pass chooses a subtree by its key count,
 * then descends into it.  If a writer removes keys there in between, the
 * children hold fewer keys than the count, and the descent runs out.  The
 * key of the rank is then further on, in a subtree which the pass skipped
 * when it chose this one.  So the pass starts again: from the root, or
 * from the start key of a skip.  The iterator still holds that key,
 * because a pass writes the iterator only when it ends.
 *
 * The retries have no cap: with one, the query would return NOT_FOUND for a
 * rank which exists.  RULE FOR WRITERS: change the keys of a shared trie and
 * their counts in one commit.  A retry then runs short only if a writer commits
 * again during it, so the query is lock-free.  With two commits, a writer which
 * stops between them would keep the query spinning.
 *
 * During a move, a rekey can also make a pass run short.  The pass then tears
 * its witness, and the query tries again.
 */
#define FT_RANK_PASS_RAN_SHORT(counter)					\
	do {								\
		if (caa_unlikely(ft_witness_stale(ft, wit)))		\
			FT_RANK_PASS_TORN();				\
		FT_RANK_DBG_INC(counter);				\
		goto again;						\
	} while (0)

/*
 * Counts of the rare arms of the rank passes, and of the tries of a rank
 * walk during a move, for the tests (_cds_ft_debug_rank_pass_counts).
 * Each arm of a rank pass is reached only when a writer changed the trie
 * under the pass.  test_urcu_ft_inv.c copies this order in its RSK_A_*
 * and RKSEQ_A_* enums, and test_urcu_ft_unit.c in its RWF_C_* enum.
 * Change them together.
 *
 * Built with DEBUG_RCU or CONFIG_RCU_DEBUG (--enable-rcu-debug), or with
 * FT_DEBUG_RANK_WALK_COUNTS.  An increment is a store by a reader into a
 * word shared by every reader.  Under writer churn the arms are not rare,
 * so the cache line would move between reader CPUs.  A build without
 * these options keeps the passes read-only.
 */
enum ft_rank_dbg {
	FT_RD_FWD_EXT_MERGE,	/* forward, the start key's node merged into a run */
	FT_RD_FWD_UP_MERGE,	/* forward walk-up, an ancestor merged */
	FT_RD_FWD_DESC_MERGE,	/* forward descent, a node merged */
	FT_RD_REV_UP_MERGE_COUNT, /* reverse walk-up, an ancestor merged: count */
	FT_RD_REV_UP_MERGE_DESC, /* reverse walk-up, an ancestor merged: descend */
	FT_RD_REV_DESC_MERGE,	/* reverse descent, a node merged */
	FT_RD_REWIND2,		/* any merge arm above, with rewind >= 2 */
	FT_RD_NTH_SHORT,	/* lookup_nth / _last retried a short pass */
	FT_RD_SKIP_SHORT,	/* a skip retried a short pass */
	FT_RD_REV_RESIDUAL,	/* reverse: siblings held fewer than counted */
	FT_RD_END_NO_SELF,	/* start key removed: the node stays */
	/* Start key removed, per end of ft_rebuild_path and direction. */
	FT_RD_END_LEAF_FWD,
	FT_RD_END_LEAF_REV,
	FT_RD_END_NO_CHILD_FWD,
	FT_RD_END_NO_CHILD_REV,
	FT_RD_END_RUN_AFTER_FWD,
	FT_RD_END_RUN_AFTER_REV,
	FT_RD_END_RUN_BEFORE_FWD,
	FT_RD_END_RUN_BEFORE_REV,
	/* The tries of a rank query during a move. */
	FT_RD_WALK_OK,		/* without rank stats: a try passed */
	FT_RD_WALK_RETRY,	/* and a try failed */
	FT_RD_WALK_TORN,	/* a step or the first lookup of a try tore */
	/*
	 * With rank stats: the tries of all rank queries.  Without rank stats:
	 * only those of the count queries.
	 */
	FT_RD_PASS_OK,		/* a try passed */
	FT_RD_PASS_RETRY,	/* a try failed */
	FT_RD_HOLD,		/* a query took a rekey hold */
	FT_RD_NR,
};

/*
 * Define FT_DEBUG_RANK_WALK_COUNTS to keep the counts in a release build.
 * A benchmark can then take its counts from such a build, and its timings
 * from a build without it.
 */
#if defined(DEBUG_RCU) || defined(CONFIG_RCU_DEBUG) || \
		defined(FT_DEBUG_RANK_WALK_COUNTS)
#define FT_RANK_DBG_COUNTS
#endif

#ifdef FT_RANK_DBG_COUNTS
static unsigned long ft_rank_dbg_count[FT_RD_NR];

#define FT_RANK_DBG_INC(i)	uatomic_inc(&ft_rank_dbg_count[i])
#else
#define FT_RANK_DBG_INC(i)	do { } while (0)
#endif
#define FT_RANK_DBG_MERGE(i, rewind)				\
	do {							\
		FT_RANK_DBG_INC(i);				\
		if ((rewind) >= 2)				\
			FT_RANK_DBG_INC(FT_RD_REWIND2);		\
	} while (0)

int _cds_ft_debug_rank_pass_counts(unsigned long *counts, unsigned int nr);

/*
 * Copy the first @nr counts of enum ft_rank_dbg into @counts (0 past
 * FT_RD_NR), and return 1.  In a build without the counts, store 0 in
 * each and return 0.
 */
int _cds_ft_debug_rank_pass_counts(unsigned long *counts, unsigned int nr)
{
	unsigned int i;

	for (i = 0; i < nr; i++) {
#ifdef FT_RANK_DBG_COUNTS
		counts[i] = i < FT_RD_NR ?
			uatomic_read(&ft_rank_dbg_count[i]) : 0;
#else
		counts[i] = 0;
#endif
	}
#ifdef FT_RANK_DBG_COUNTS
	return 1;
#else
	return 0;
#endif
}

/* A try of a rank query failed: see ft_move_try_failed(). */
static inline
void ft_rank_try_failed(struct cds_ft *ft, struct ft_move_tries *mt)
{
	if (ft_move_try_failed(ft, mt))
		FT_RANK_DBG_INC(FT_RD_HOLD);
}

/*
 * A RANK WALK DURING A REKEY.  With rank stats off, a rank op is a walk:
 * lookup_first or lookup_last, then n steps.  A rekey which commits during
 * the walk can make it count the moved keys twice or not at all.
 *
 * While no move is in flight (ft_move_active), the walk needs no check.  A
 * rekey whose gate rises after the ft_move_active() sample waits for the
 * caller's read section, which spans the walk.  It waits in the gate's grace
 * period.
 *
 * While a move is in flight, the walk is a try (see THE MOVE COUNT).  If the
 * move count is the same after it, no rekey committed during it, and the
 * result stands.  Otherwise the walk restores the iterator and tries again.
 *
 * The check covers the whole try, so each of its lookups runs one pass
 * (ft_ineq_try_pass()).  A try ends early when a step sees the count change.
 * It then counts as failed.
 *
 * Point writers and the other bulk ops do not change the move count.  A detach,
 * graft or cross-trie merge adds or removes keys, so the ranks change anyway.
 * A graft_swap replaces a subtree in one store, and a walk inside the old
 * subtree stays in it.  But the commit of a bulk op in the middle of a lookup
 * can make it start again from the root, or tear it.  The try fails if it
 * tore.  Each time, another writer committed, so the walk is still lock-free.
 *
 * An exclusive trie needs no check.  On an EXTERNAL_SYNC trie with rekey, the
 * walk is always a try (@rekey_always_coherent).
 *
 * The walk takes no lock and waits for nobody.  It can run in a signal handler
 * which interrupted a writer of the trie.  Under QSBR, the handler must first
 * check that the thread is online: a writer goes offline when it waits.
 *
 * Use:
 *	ft_rank_walk_begin(ft, &w, iter);
 *	do {
 *		walk;
 *	} while (ft_rank_walk_again(ft, &w, iter));
 */
struct ft_rank_walk {
	bool checked;		/* a move is in flight: check the count */
	bool failed;		/* this try tore, or it ended early */
	struct ft_move_try t;
	struct ft_move_tries mt;
	/* The iterator before the first try, restored after a failed one. */
	struct ft_ineq_iter_state saved;
	size_t saved_prefix_len;
	struct cds_ft_node *saved_pos_key_node;
	unsigned long saved_gate_gen;
};

#if defined(DEBUG_RCU) || defined(CONFIG_RCU_DEBUG)
/* See _cds_ft_debug_rank_walk_fail_tries(). */
static __thread unsigned int ft_rank_walk_fail_tries;
#endif

int _cds_ft_debug_rank_walk_fail_tries(unsigned int nr);

/*
 * Test hook: fail the check of the next @nr tries of this thread's rank walks.
 * While some of them are left, a walk checks the move count even with no move
 * in flight.  Return 1, or 0 in a build without the hook.
 */
int _cds_ft_debug_rank_walk_fail_tries(unsigned int nr)
{
#if defined(DEBUG_RCU) || defined(CONFIG_RCU_DEBUG)
	ft_rank_walk_fail_tries = nr;
	return 1;
#else
	(void) nr;
	return 0;
#endif
}

static inline
void ft_rank_walk_arm(struct cds_ft *ft, struct ft_rank_walk *w)
{
	w->failed = false;
	ft_move_try_begin(ft, &w->t);
}

/*
 * Start a rank walk on @ft from @iter (see A RANK WALK DURING A REKEY above).
 * During a move, save @iter so that a failed try can restore it.
 */
static inline
void ft_rank_walk_begin(struct cds_ft *ft, struct ft_rank_walk *w,
		struct cds_ft_iter *iter)
{
	w->checked = false;
	if (ft->exclusive)
		return;
	w->checked = ft_move_active(ft);
#if defined(DEBUG_RCU) || defined(CONFIG_RCU_DEBUG)
	if (caa_unlikely(ft_rank_walk_fail_tries))
		w->checked = true;
#endif
	if (caa_likely(!w->checked))
		return;
	/*
	 * ft_rank_walk_try_step() may hop a cell from the position of @iter.
	 * That is sound because the gate waits for a grace period.  The gate of
	 * an always-coherent trie does not, so drop the position there.
	 */
	if (ft->rekey_always_coherent)
		iter_auto_invalidate_cache(iter);
	ft_ineq_iter_state_save(iter, &w->saved);
	w->saved_prefix_len = iter->prefix_len;
	w->saved_pos_key_node = iter->pos_key_node;
	w->saved_gate_gen = iter->gate_gen;
	ft_move_tries_begin(&w->mt);
	ft_rank_walk_arm(ft, w);
}

/*
 * End a walk.  Return true if it was a try which failed.  The caller must then
 * walk again: the iterator is as it was before the first try.
 */
static inline
bool ft_rank_walk_again(struct cds_ft *ft, struct ft_rank_walk *w,
		struct cds_ft_iter *iter)
{
	bool valid;

	if (caa_likely(!w->checked))
		return false;
	valid = ft_move_try_ok(ft, &w->t);
#if defined(DEBUG_RCU) || defined(CONFIG_RCU_DEBUG)
	if (caa_unlikely(ft_rank_walk_fail_tries)) {
		ft_rank_walk_fail_tries--;
		valid = false;
	}
#endif
	if (valid && !w->failed) {
		FT_RANK_DBG_INC(FT_RD_WALK_OK);
		ft_move_tries_end(ft, &w->mt);
		return false;
	}
	FT_RANK_DBG_INC(FT_RD_WALK_RETRY);
	ft_ineq_iter_state_restore(iter, &w->saved);
	iter->prefix_len = w->saved_prefix_len;
	iter->pos_key_node = w->saved_pos_key_node;
	iter->gate_gen = w->saved_gate_gen;
	ft_rank_try_failed(ft, &w->mt);
	ft_rank_walk_arm(ft, w);
	return true;
}

/* Return the try which a lookup of the walk belongs to, or NULL. */
static inline
const struct ft_move_try *ft_rank_walk_try(const struct ft_rank_walk *w)
{
	return w->checked ? &w->t : NULL;
}

/*
 * Note the result @st of a lookup of the walk.  CDS_FT_STATUS_BUSY_ERROR fails
 * the try: the lookup tore (ft_ineq_try_pass()).
 */
static inline
void ft_rank_walk_note(struct ft_rank_walk *w, enum cds_ft_status st)
{
	if (caa_unlikely(w->checked && st == CDS_FT_STATUS_BUSY_ERROR)) {
		FT_RANK_DBG_INC(FT_RD_WALK_TORN);
		w->failed = true;
	}
}

/*
 * Step @iter one key forward if @forward, else backward, in the try @t.
 *
 * A STEP CAN HOP CELLS WHILE THE GATE IS UP.  The step drops a position which a
 * coherent step carried (ft_ineq_drop_carried_position()).  It keeps a position
 * which the iterator held when the walk started.  So the first step of a skip
 * from a cached position hops one cell of the ordered list, though the gate is
 * up.  It is sound because no move can have rewritten that link yet:
 *  - a position is kept only when iter_auto_invalidate_cache() found no move in
 *    flight (ft_move_active()), at the end of the op which made it;
 *  - a cached position may not cross a grace period, so it was made in the
 *    caller's current read-side critical section;
 *  - the raise of the gate from 0 starts a grace period, and every mover waits
 *    for it before it changes anything (ft_bulk_gate_enter_gp()).  That grace
 *    period waits for this section.
 * This holds for each try of the walk: all run in that one section.  The lookup
 * of the first step ends with iter_auto_invalidate_cache(), which drops the
 * position while the gate is up.  So the later steps descend.
 *
 * An always-coherent trie (@rekey_always_coherent) has no such grace period.
 * There ft_rank_walk_begin() drops the position before the first try, so no
 * step hops.
 *
 * Return CDS_FT_STATUS_BUSY_ERROR if the lookup tore.  Otherwise return its
 * status.
 */
static inline
enum cds_ft_status ft_rank_walk_try_step(struct cds_ft *ft,
		struct cds_ft_iter *iter, bool forward,
		const struct ft_move_try *t)
{
	FT_INEQ_STEP_HOOK(FT_INEQ_HOOK_WALK_STEP, iter->node);
	/*
	 * Descend from the key, not from a node which a coherent step
	 * carried.
	 */
	ft_ineq_drop_carried_position(iter);
	return ft_ineq_try_pass(ft, iter, forward ? FT_LOOKUP_GT : FT_LOOKUP_LT,
			FT_LOOKUP_LIMIT_NONE, t);
}

/*
 * Step @n keys forward if @forward, else backward, from the position of
 * @iter.  A step unpositions the iterator and returns NOT_FOUND when it
 * runs off the end.  That is the out-of-range result of the rank-on path.
 *
 * With no move in flight, a step is cds_ft_next() or cds_ft_prev().  In a try,
 * it is ft_rank_walk_try_step().  The try ends early when a step tore, or when
 * the move count changed.  It then failed, and ft_rank_walk_again() returns
 * true.
 */
static inline
enum cds_ft_status ft_rank_walk_steps(struct cds_ft *ft,
		struct cds_ft_iter *iter, unsigned long n, bool forward,
		struct ft_rank_walk *w)
{
	enum cds_ft_status st = CDS_FT_STATUS_OK;
	unsigned long i;

	if (caa_likely(!w->checked)) {
		for (i = 0; i < n && st == CDS_FT_STATUS_OK; i++)
			st = forward ? cds_ft_next(ft, iter) :
					cds_ft_prev(ft, iter);
		return st;
	}
	for (i = 0; i < n && st == CDS_FT_STATUS_OK; i++) {
		st = ft_rank_walk_try_step(ft, iter, forward, &w->t);
		ft_rank_walk_note(w, st);
		/*
		 * Fail the try here, and do not leave it to the last check of
		 * the count.
		 */
		if (caa_unlikely(ft_move_try_stale(ft, &w->t))) {
			w->failed = true;
			break;
		}
	}
	/*
	 * Do not confirm the position (ft_iter_carry_key()).  A step
	 * can hop cells from a cached position, and leave the old key in the
	 * iterator.  It does so once the gate went down, or as the first step
	 * from the position held on entry (see ft_rank_walk_try_step()).  A
	 * confirmed position would make the caller's next cds_ft_next()
	 * descend from that old key, and return the same key again.  While
	 * the gate is up, a step ends with no cached position, so no step
	 * needs the confirmation.
	 */
	return st;
}

/*
 * Return true if the result of the try @t stands: no rekey committed during
 * it, and its one pass did not tear.  @wit is the witness of that pass.
 */
static inline
bool ft_rank_pass_ok(struct cds_ft *ft, const struct ft_move_try *t,
		const struct ft_visit_witness *wit)
{
#if defined(DEBUG_RCU) || defined(CONFIG_RCU_DEBUG)
	if (caa_unlikely(ft_two_descents_hook != NULL))
		ft_two_descents_hook(ft);
#endif
	if (caa_likely(ft_move_try_ok(ft, t) && !wit->torn)) {
		FT_RANK_DBG_INC(FT_RD_PASS_OK);
		return true;
	}
	FT_RANK_DBG_INC(FT_RD_PASS_RETRY);
	return false;
}

/*
 * Return the count of the internal or compressed node @nf for a count query.
 * @wit is the witness of the query's pass, or NULL with no move in flight.
 *
 * When order statistics are off, the count falls back to a structural walk
 * of the subtree with ft_subtree_key_count.  That function is defined in
 * ft-mutation-helpers.h.  The bulk ops share it: they also need on-demand
 * subtree key counts when rank stats are off.
 */
static
unsigned long ft_count_node(struct cds_ft *ft, struct cds_ft_inode_flag *nf,
		const struct ft_visit_witness *wit)
{
	bool uncounted;

	if (!ft->rank_stats)
		return ft_subtree_key_count(ft, nf, wit);
	if (caa_likely(!ft_rank_uncounted_on(ft)))
		return ft_nr_keys_load(
			cds_ft_item_to_metadata(ft_node_ptr(nf)));
	/* See ft_rank_node_count() for the candidate. */
	return ft_rank_count_at_rd(ft, nf, ft_rank_rd_cur, wit, &uncounted);
}

/*
 * Handle compressed node in ft_count_prefix_pass().
 *
 * Return FT_DESCENT_CONTINUE to advance past the compressed path.
 * Return FT_DESCENT_END when the prefix is fully consumed inside the
 * compressed node.  The count is then written to *count_ret.
 */
static
enum ft_descent_action ft_count_prefix_compressed(
		struct cds_ft *ft,
		struct cds_ft_inode_flag **node_flag_p,
		unsigned int *i_p, const uint8_t *prefix,
		size_t prefix_len, const struct ft_visit_witness *wit,
		unsigned long *count_ret)
{
	struct cds_ft_inode_flag *node_flag = *node_flag_p;
	unsigned int i = *i_p;
	struct cds_ft_compressed_node *cn =
		ft_compressed_node_ptr(node_flag);
	unsigned int remaining = prefix_len - i;
	unsigned int cmp = cn->len < remaining ? cn->len : remaining;
	unsigned int j;

	j = ft_match_compressed_key(&prefix[i], cn, cmp);
	if (j < cmp) {
		*count_ret = 0;
		return FT_DESCENT_END;
	}
	if (cn->len >= remaining) {
		/*
		 * Prefix ends inside this compressed path: the keys under the
		 * prefix are exactly those in the compressed node's subtree.
		 */
		*count_ret = ft_count_node(ft, node_flag, wit);
		return FT_DESCENT_END;
	}
	*i_p = i + cn->len - 1;
	*node_flag_p = ft_cn_child_dereference_acquire_prefetch(cn);
	return FT_DESCENT_CONTINUE;
}

/*
 * One pass of cds_ft_count_keys_prefix: descend along the ordinals of @prefix,
 * then count the keys below.  @wit is the witness of the pass, or NULL with no
 * move in flight.
 */
static
unsigned long ft_count_prefix_pass(struct cds_ft *ft, const uint8_t *prefix,
		size_t prefix_len, const struct ft_visit_witness *wit)
{
	struct cds_ft_inode_flag *node_flag;
	unsigned long count;
	unsigned int i;

	node_flag = ft_root_dereference_acquire_prefetch(ft);

	for (i = 0; i < prefix_len; i++) {
		unsigned int rewind;

		if (ft_node_external(node_flag))
			return 0;
		if (ft_node_compressed(node_flag)) {
			if (ft_count_prefix_compressed(ft, &node_flag, &i,
					prefix, prefix_len, wit, &count) ==
					FT_DESCENT_END)
				return count;
			continue;
		}
		/*
		 * Surgical re-anchor on a skip-compressed mismatch (no
		 * spin on a frozen slot).  rewind > 0 means that a
		 * concurrent chain-merge moved the encoded position
		 * shallower.  The count is over a fixed prefix, so just
		 * re-descend from the root.  This is idempotent, and
		 * there is no rank to undercount.
		 */
		node_flag = ft_node_get_nth_reanchor(ft, node_flag, prefix[i],
				&rewind);
		if (caa_unlikely(rewind)) {
			if (ft_witness_stale(ft, wit))
				return 0;	/* the try failed */
			node_flag = ft_root_dereference_acquire_prefetch(ft);
			i = (unsigned int) -1;	/* loop ++ -> restart at 0 */
		}
	}

	if (!node_flag)
		return 0;
	/* External node: one key (possibly with duplicates). */
	if (ft_node_external(node_flag))
		return 1;
	return ft_count_node(ft, node_flag, wit);
}

/*
 * Return the number of keys under @prefix.  Run ft_count_prefix_pass() again
 * if a rekey commits during it (see THE MOVE COUNT).  Such a pass can count the
 * moved keys twice or not at all.  It can also count twice some keys which did
 * not move: see ft_subtree_key_count().
 *
 * With no move in flight, one pass is enough.  A rekey which starts later waits
 * for the caller's read-side section before it changes anything.  An exclusive
 * trie needs no check either.
 */
static
unsigned long ft_count_prefix_run(struct cds_ft *ft, const uint8_t *prefix,
		size_t prefix_len)
{
	struct ft_visit_witness wit;
	struct ft_move_tries mt;
	struct ft_move_try t;
	unsigned long count;

	if (caa_likely(ft->exclusive || !ft_move_active(ft)))
		return ft_count_prefix_pass(ft, prefix, prefix_len, NULL);
#if defined(DEBUG_RCU) || defined(CONFIG_RCU_DEBUG)
	if (caa_unlikely(ft_coherent_entry_hook != NULL))
		ft_coherent_entry_hook(ft);
#endif
	ft_move_tries_begin(&mt);
	for (;;) {
		ft_move_try_begin(ft, &t);
		ft_witness_init_try(&wit, &t);
		count = ft_count_prefix_pass(ft, prefix, prefix_len, &wit);
		if (caa_likely(ft_rank_pass_ok(ft, &t, &wit)))
			break;
		ft_rank_try_failed(ft, &mt);
	}
	ft_move_tries_end(ft, &mt);
	return count;
}

unsigned long cds_ft_count_keys_prefix(struct cds_ft *ft,
		const uint8_t *_prefix, size_t prefix_len)
{
	const struct cds_ft_key_map *km = &ft->group->key_map;
	uint8_t ordinal_buf[FT_MAX_KEY_LEN];
	const uint8_t *prefix;
	unsigned long count;
	struct ft_rank_rd rd;
	bool rd_armed;

	CDS_FT_SCOPED_READER(ft);
	CDS_FT_ASSERT_RCU_READ_LOCKED(ft);
	rd_armed = ft_rank_rd_begin(ft, &rd);

	/*
	 * The root split counter: the count of the whole trie is the sum
	 * of the shards.  It is exact at rest.  Beside writers the sum can
	 * be negative.  It can miss the add of an insert, and still see the
	 * add of a later remove of the same key.  Return 0 for a negative
	 * sum.  This path only loads, so the reader stores nothing.
	 */
	if (!prefix_len && ft->rank_root_split) {
		long sum = ft_root_split_sum(ft);

		count = sum > 0 ? (unsigned long) sum : 0;
		goto out;
	}
	if (prefix_len > ft->group->max_key_len) {
		count = 0;
		goto out;
	}
	if (caa_likely(km->identity)) {
		prefix = _prefix;
	} else {
		ft_key_to_ordinals(ordinal_buf, _prefix, prefix_len, km);
		prefix = ordinal_buf;
	}
	count = ft_count_prefix_run(ft, prefix, prefix_len);
out:
	/* After the tries, when no hold is left: this may take locks. */
	if (rd_armed)
		ft_rank_rd_end(ft, &rd);
	FT_TP(count_prefix, count);
	return count;
}

unsigned long cds_ft_count_keys(struct cds_ft *ft)
{
	return cds_ft_count_keys_prefix(ft, NULL, 0);
}

/* The key of @iter, saved across the tries of ft_rank_run(). */
struct ft_rank_saved_key {
	size_t key_len;
	size_t key_off;
	uint8_t key[FT_MAX_KEY_LEN];
};

static
void ft_rank_saved_key_save(const struct cds_ft_iter *iter,
		struct ft_rank_saved_key *s)
{
	s->key_len = iter->key_len;
	s->key_off = iter->key_off;
	memcpy(s->key, iter_key(iter), iter->ft->group->max_key_len);
}

static
void ft_rank_saved_key_restore(struct cds_ft_iter *iter,
		const struct ft_rank_saved_key *s)
{
	iter->key_len = s->key_len;
	iter->key_off = s->key_off;
	memcpy(iter_key(iter), s->key, iter->ft->group->max_key_len);
}

/*
 * Run @pass, a rank descent, until no rekey commits during it.
 *
 * A rank descent reads one child's key count, then the next child's.  A
 * rekey that moves a subtree between two nodes changes both counts in one
 * commit.  A descent that straddles it counts the subtree twice or
 * not at all, and returns the key at a wrong rank.
 *
 * With no move in flight, descend once with no check.  The mover raises the
 * gate and waits a grace period before it changes anything, so nothing moves
 * under this read section.  During a move, check the move count around the
 * descent, and try again if it changed (see THE MOVE COUNT).
 *
 * Keep the caller's key on a miss, as a cds_ft_lookup() miss does.  A
 * pass which finds a key writes it into @iter.  A pass which finds
 * nothing leaves the key alone.  So a failed try can leave its key in @iter.
 * Save the key before the first try, and restore it after a failed one.
 */
static
void ft_rank_run(struct cds_ft *ft, struct cds_ft_iter *iter,
		unsigned long n,
		enum cds_ft_status (*pass)(struct cds_ft *,
			struct cds_ft_iter *, unsigned long,
			struct ft_visit_witness *))
{
	struct ft_rank_saved_key saved;
	struct ft_visit_witness wit;
	struct ft_move_tries mt;
	struct ft_move_try t;

	CDS_FT_ASSERT_RCU_READ_LOCKED(ft);
	if (caa_likely(!ft_move_active(ft))) {
		(void) pass(ft, iter, n, NULL);
		return;
	}
#if defined(DEBUG_RCU) || defined(CONFIG_RCU_DEBUG)
	if (caa_unlikely(ft_coherent_entry_hook != NULL))
		ft_coherent_entry_hook(ft);
#endif
	ft_rank_saved_key_save(iter, &saved);
	ft_move_tries_begin(&mt);
	for (;;) {
		ft_move_try_begin(ft, &t);
		ft_witness_init_try(&wit, &t);
		(void) pass(ft, iter, n, &wit);
		if (caa_likely(ft_rank_pass_ok(ft, &t, &wit)))
			break;
		ft_rank_saved_key_restore(iter, &saved);
		ft_rank_try_failed(ft, &mt);
	}
	ft_move_tries_end(ft, &mt);
	ft_iter_carry_key(iter);
}

/*
 * One rank descent of cds_ft_lookup_nth.
 * If @wit is not NULL, set its @torn when the pass cannot finish.
 */
static
enum cds_ft_status ft_lookup_nth_rank_pass(struct cds_ft *ft,
		struct cds_ft_iter *iter, unsigned long n,
		struct ft_visit_witness *wit)
{
	struct cds_ft_inode_flag *node_flag;
	uint8_t ordinal_key[FT_MAX_KEY_LEN];
	int level;
	unsigned long remaining;
	bool chose;

again:
	remaining = n;
	chose = false;
	iter_debug_path_snapshot(iter);
	memset(ordinal_key, 0, ft->group->max_key_len * sizeof(ordinal_key[0]));

	node_flag = ft_root_dereference_acquire_prefetch(ft);

	ft_delay_reader();

	for (level = 1; ; level++) {
		struct cds_ft_metadata *metadata;
		struct cds_ft_inode_flag *child;
		struct cds_ft_node *ext;
		uint8_t child_key = 0;
		int pivot;

		if (ft_node_external(node_flag))
			break;

		metadata = cds_ft_item_to_metadata(ft_node_ptr(node_flag));

		/* Keys at this node's depth come first in ordinal order. */
		ext = ft_dereference_external_acquire(metadata->external_nodes);
		if (ext) {
			if (remaining == 0) {
				/* Found: the key at this node's depth. */
				iter->key_len = level - 1;
				iter->key_off = 0;
				{
					int j;

					for (j = 0; j < level - 1; j++)
						iter_key(iter)[j] = ordinal_key[j];
				}
				iter->node = ext;
				iter->cache_valid = true;
				iter_debug_path_update(iter);
				iter->path_len = level;
				iter->status = CDS_FT_STATUS_OK;
				goto end;
			}
			remaining--;
		}

		if (ft_node_compressed(node_flag)) {
			enum ft_descent_action act;

			FT_RANK_CHECK_KEY_END(level - 1 +
				ft_compressed_node_ptr(node_flag)->len);
			act = ft_lookup_nth_compressed(&node_flag,
				&level, ordinal_key);
			if (act == FT_DESCENT_BREAK)
				break;
			continue;
		}
		/* Iterate children in ascending ordinal order. */
		pivot = -1;
		child = ft_node_get_direction(ft, node_flag, pivot, &child_key, FT_RIGHT, true);
		while (child) {
			unsigned long child_keys;

#ifdef FEATURE_FT_SKIP_COMPRESSED
			/*
			 * Skip-validate failure: a concurrent split/merge
			 * reparented the skip child.  @node_flag may have
			 * been recompacted away at the same time.  Re-anchor
			 * on the live structure through the skip child's
			 * parent chain.  The precise / inequality readers
			 * use the same single mechanism.  It is never a spin
			 * or a frozen re-read.
			 *   rewind == 0: @node_flag was recompacted in place.
			 *     Re-scan its live version from the same pivot.
			 *     The rank accumulation is unchanged: we only
			 *     re-scan children past @pivot.
			 *   rewind > 0: a transient single-child @node_flag
			 *     merged into a longer compressed.  Its pivot is
			 *     -1, so nothing is accumulated for it yet.
			 *     Descend INTO that merged node: re-scanning the
			 *     shallower holder would double-count.
			 *     The merged node starts @rewind key bytes
			 *     above the depth of @child.  So level -=
			 *     rewind: the loop's level++ then hands the
			 *     merged node to the compressed handler at
			 *     its own depth.  remaining is unchanged.
			 *     The precise lookup backs up by rewind + 1
			 *     instead: it re-reads the holder, which
			 *     sits one byte above the merged node.
			 */
			if (caa_unlikely(ft_node_skip_compressed(child))) {
				unsigned int rewind;
				struct cds_ft_inode_flag *merged;
				struct cds_ft_inode_flag *anchor;

				/*
				 * Surgical re-anchor: resolve @child via the
				 * live skip child's parent chain and continue
				 * forward.  Never re-scan a slot or restart
				 * from the root.  A re-descent from the root
				 * would re-count a concurrently-growing trie
				 * and undercount the rank.  ft_skip_reanchor
				 * returns NULL only on a stale slot or a
				 * malformed trie: see FT_RANK_PASS_TORN.
				 *   rewind == 0: @merged is the resolved live
				 *     child at @child_key.  Use it and fall
				 *     through to the rank accumulation, which
				 *     only advances.
				 *   rewind > 0:  @node_flag (a transient single
				 *     child) was absorbed into a longer
				 *     compressed.  Descend INTO it.
				 */
				anchor = ft_skip_reanchor(ft, child, &rewind, &merged);
				if (caa_unlikely(!anchor))
					FT_RANK_PASS_TORN();	/* a stale slot */
				if (caa_likely(rewind == 0)) {
					node_flag = anchor;
					child = merged;
				} else {
					if (caa_unlikely(!ft_rank_rewind_fits(
							level, rewind)))
						FT_RANK_PASS_TORN();
					node_flag = merged;
					level -= (int) rewind;
					goto next_level;
				}
			}
#endif
			child_keys = ft_child_key_count(ft, child);

			if (remaining < child_keys) {
				/* Target is in this child's subtree. Descend. */
				FT_RANK_CHECK_KEY_END(level);
				ordinal_key[level - 1] = child_key;
				node_flag = child;
				chose = true;
				goto next_level;
			}
			remaining -= child_keys;
			pivot = child_key;
			/* Widen the step to the next child (FT_DELAY_INJECT). */
			ft_delay_reader();
			child = ft_node_get_direction(ft, node_flag, pivot, &child_key, FT_RIGHT, true);
		}

		/* Exhausted all children without finding. */
		break;

next_level:
		;
	}

	/* Reached a leaf (external node). */
	if (node_flag && ft_node_external(node_flag) && remaining == 0) {
		iter->key_len = level - 1;
		iter->key_off = 0;
		{
			int j;

			for (j = 0; j < level - 1; j++)
				iter_key(iter)[j] = ordinal_key[j];
		}
		iter->node = (struct cds_ft_node *) ft_node_ptr(node_flag);
		iter->cache_valid = true;
		iter_debug_path_update(iter);
		iter->path_len = level;
		iter->status = CDS_FT_STATUS_OK;
		goto end;
	}

	/*
	 * The pass ran out of children.  Retry only if it chose a subtree by
	 * its count on the way down (see A RANK PASS WHICH RAN SHORT).  Without
	 * such a choice, the counts it read cover the whole trie.  Then the
	 * trie holds no key of rank @n.
	 */
	if (chose)
		FT_RANK_PASS_RAN_SHORT(FT_RD_NTH_SHORT);
	iter->node = NULL;
	iter->cache_valid = true;
	iter_debug_path_update(iter);
	iter->path_len = 0;
	iter->status = CDS_FT_STATUS_NOT_FOUND;

end:
	/* A rank pass lands on no cell: see ft_iter_key_from_upwalk. */
	iter->ord_cell_node = NULL;
	return iter->status;
}

enum cds_ft_status cds_ft_lookup_nth(struct cds_ft *ft,
		struct cds_ft_iter *iter,
		unsigned long n)
{
	CDS_FT_SCOPED_READER(ft);
	FT_TP(lookup_nth_enter, n);
	ft_iter_note_gate(ft, iter);

	CDS_FT_ASSERT_RCU_READ_LOCKED(ft);

	/*
	 * Order statistics off: there is no per-node rank to descend by.
	 * Position at the first (smallest) key and step forward n with
	 * cds_ft_next.  When n is out of range, the walk returns NOT_FOUND and
	 * leaves the iterator unpositioned.  This matches the rank-on path.
	 * During a rekey, see ft_rank_walk_begin.  It does not call
	 * cds_ft_iter_skip_forward, so a trace shows no iter_skip_forward
	 * events inside lookup_nth.
	 */
	if (!ft->rank_stats) {
		struct ft_rank_walk w;
		enum cds_ft_status st;

		ft_rank_walk_begin(ft, &w, iter);
		do {
			st = ft_lookup_first_walk(ft, iter,
					ft_rank_walk_try(&w));
			ft_rank_walk_note(&w, st);
			if (st == CDS_FT_STATUS_OK && n)
				st = ft_rank_walk_steps(ft, iter, n, true, &w);
		} while (ft_rank_walk_again(ft, &w, iter));
		FT_TP(lookup_nth_exit, (int) st);
		return st;
	}

	/*
	 * A miss leaves the current key unchanged, as a cds_ft_lookup() miss
	 * does.  But a miss also clears the position.  After a cell landing,
	 * the key is only in the structure, at that position.  The rank
	 * passes do not read the current key, so nothing has copied it yet.
	 * Copy it to the front of iter_key now.
	 */
	ft_iter_current_key_to_front(iter);
	{
		struct ft_rank_rd rd;
		bool rd_armed = ft_rank_rd_begin(ft, &rd);

		ft_rank_run(ft, iter, n, ft_lookup_nth_rank_pass);
		if (rd_armed)
			ft_rank_rd_end(ft, &rd);
	}
	iter_auto_invalidate_cache(iter);
	FT_TP(lookup_nth_exit, (int) iter->status);
	return iter->status;
}

/*
 * Handle compressed node in cds_ft_lookup_nth_last().
 *
 * In reverse order, process the child subtree first (larger keys),
 * then fall through to external_nodes (smallest = last).
 *
 * Return:
 * - FT_DESCENT_CONTINUE when descending into the child;
 * - FT_DESCENT_BREAK when the child is external (leaf);
 * - FT_DESCENT_END when the child keys are exhausted.  *remaining_p
 *   is updated.  The caller falls through to check_ext_nth_last.
 */
static
enum ft_descent_action ft_lookup_nth_last_compressed(struct cds_ft *ft,
		struct ft_visit_witness *wit,
		struct cds_ft_inode_flag **node_flag_p,
		int *level_p, unsigned long *remaining_p,
		uint8_t *ordinal_key)
{
	struct cds_ft_inode_flag *node_flag = *node_flag_p;
	int level = *level_p;
	struct cds_ft_compressed_node *cn =
		ft_compressed_node_ptr(node_flag);

	unsigned long child_keys;
	/*
	 * Load the child once: the count compared and the node descended
	 * into must be the same one.  A writer may change cn->child between
	 * two loads.
	 */
	struct cds_ft_inode_flag *child =
		ft_cn_child_dereference_acquire_prefetch(cn);

	assert(child != NULL);	/* compressed node always has a live child */
	child_keys = ft_child_key_count(ft, child);

	if (*remaining_p < child_keys) {
		ft_fill_compressed_path(cn,
			ordinal_key, level - 1);
		level += cn->len - 1;
		node_flag = child;
		if (ft_node_external(node_flag)) {
			/* As in ft_lookup_nth_compressed: the loop skips level++. */
			*node_flag_p = node_flag;
			*level_p = level + 1;
			return FT_DESCENT_BREAK;
		}
		*node_flag_p = node_flag;
		*level_p = level;
		return FT_DESCENT_CONTINUE;
	}
	*remaining_p -= child_keys;
	return FT_DESCENT_END;
}

/*
 * Lookup the nth key (0-indexed) in reverse (largest-first) order.
 *
 * Same principle as cds_ft_lookup_nth, but it descends from the right.
 * At each internal node, iterate children in descending ordinal order
 * first.  Then check external_nodes last: they are the smallest key
 * in the subtree.
 */
/*
 * One rank descent of cds_ft_lookup_nth_last.
 * If @wit is not NULL, set its @torn when the pass cannot finish.
 */
static
enum cds_ft_status ft_lookup_nth_last_rank_pass(struct cds_ft *ft,
		struct cds_ft_iter *iter, unsigned long n,
		struct ft_visit_witness *wit)
{
	struct cds_ft_inode_flag *node_flag;
	uint8_t ordinal_key[FT_MAX_KEY_LEN];
	int level;
	unsigned long remaining;
	bool chose;

again:
	remaining = n;
	chose = false;
	iter_debug_path_snapshot(iter);
	memset(ordinal_key, 0, ft->group->max_key_len * sizeof(ordinal_key[0]));

	node_flag = ft_root_dereference_acquire_prefetch(ft);

	for (level = 1; ; level++) {
		struct cds_ft_metadata *metadata;
		struct cds_ft_inode_flag *child;
		struct cds_ft_node *ext;
		uint8_t child_key = 0;
		int pivot;

		if (ft_node_external(node_flag))
			break;

		metadata = cds_ft_item_to_metadata(ft_node_ptr(node_flag));

		if (ft_node_compressed(node_flag)) {
			enum ft_descent_action act;

			FT_RANK_CHECK_KEY_END(level - 1 +
				ft_compressed_node_ptr(node_flag)->len);
			act = ft_lookup_nth_last_compressed(ft, wit,
				&node_flag, &level, &remaining,
				ordinal_key);
			if (act == FT_DESCENT_END)
				goto check_ext_nth_last;
			chose = true;	/* it compared the run's count */
			if (act == FT_DESCENT_BREAK)
				break;
			continue;
		}
		/* Iterate children in descending ordinal order first. */
		pivot = FT_ENTRY_PER_NODE;
		child = ft_node_get_direction(ft, node_flag, pivot, &child_key, FT_LEFT, true);
		while (child) {
			unsigned long child_keys;

#ifdef FEATURE_FT_SKIP_COMPRESSED
			/* Skip-validate failure: re-anchor on the live structure
			 * (see cds_ft_lookup_nth -- same single mechanism). */
			if (caa_unlikely(ft_node_skip_compressed(child))) {
				unsigned int rewind;
				struct cds_ft_inode_flag *merged;
				struct cds_ft_inode_flag *anchor;

				/*
				 * Surgical re-anchor (see cds_ft_lookup_nth):
				 * resolve @child via the live skip child's
				 * parent chain and continue forward.  Never
				 * re-scan or restart from root.  On NULL, see
				 * FT_RANK_PASS_TORN.
				 */
				anchor = ft_skip_reanchor(ft, child, &rewind, &merged);
				if (caa_unlikely(!anchor))
					FT_RANK_PASS_TORN();	/* a stale slot */
				if (caa_likely(rewind == 0)) {
					node_flag = anchor;
					child = merged;
				} else {
					if (caa_unlikely(!ft_rank_rewind_fits(
							level, rewind)))
						FT_RANK_PASS_TORN();
					node_flag = merged;
					level -= (int) rewind;
					goto next_level;
				}
			}
#endif
			child_keys = ft_child_key_count(ft, child);

			if (remaining < child_keys) {
				/* Target is in this child's subtree. Descend. */
				FT_RANK_CHECK_KEY_END(level);
				ordinal_key[level - 1] = child_key;
				node_flag = child;
				chose = true;
				goto next_level;
			}
			remaining -= child_keys;
			pivot = child_key;
			/* Widen the step to the next child (FT_DELAY_INJECT). */
			ft_delay_reader();
			child = ft_node_get_direction(ft, node_flag, pivot, &child_key, FT_LEFT, true);
		}

check_ext_nth_last:
		/* External_nodes at this depth are the smallest (last in reverse). */
		ext = ft_dereference_external_acquire(metadata->external_nodes);
		if (ext) {
			if (remaining == 0) {
				iter->key_len = level - 1;
				iter->key_off = 0;
				{
					int j;

					for (j = 0; j < level - 1; j++)
						iter_key(iter)[j] = ordinal_key[j];
				}
				iter->node = ext;
				iter->cache_valid = true;
				iter_debug_path_update(iter);
				iter->path_len = level;
				iter->status = CDS_FT_STATUS_OK;
				goto end;
			}
			remaining--;
		}

		/* Exhausted all children without finding. */
		break;

next_level:
		;
	}

	/* Reached a leaf (external node). */
	if (node_flag && ft_node_external(node_flag) && remaining == 0) {
		iter->key_len = level - 1;
		iter->key_off = 0;
		{
			int j;

			for (j = 0; j < level - 1; j++)
				iter_key(iter)[j] = ordinal_key[j];
		}
		iter->node = (struct cds_ft_node *) ft_node_ptr(node_flag);
		iter->cache_valid = true;
		iter_debug_path_update(iter);
		iter->path_len = level;
		iter->status = CDS_FT_STATUS_OK;
		goto end;
	}

	/*
	 * The pass ran out of children.  Retry only if it chose a subtree by
	 * its count on the way down (see A RANK PASS WHICH RAN SHORT).  Without
	 * such a choice, the counts it read cover the whole trie.  Then the
	 * trie holds no key of rank @n.
	 */
	if (chose)
		FT_RANK_PASS_RAN_SHORT(FT_RD_NTH_SHORT);
	iter->node = NULL;
	iter->cache_valid = true;
	iter_debug_path_update(iter);
	iter->path_len = 0;
	iter->status = CDS_FT_STATUS_NOT_FOUND;

end:
	/* A rank pass lands on no cell: see ft_iter_key_from_upwalk. */
	iter->ord_cell_node = NULL;
	return iter->status;
}

enum cds_ft_status cds_ft_lookup_nth_last(struct cds_ft *ft,
		struct cds_ft_iter *iter,
		unsigned long n)
{
	CDS_FT_SCOPED_READER(ft);
	FT_TP(lookup_nth_last_enter, n);
	ft_iter_note_gate(ft, iter);

	CDS_FT_ASSERT_RCU_READ_LOCKED(ft);

	/*
	 * Order statistics off: position at the last (largest) key and step
	 * back n with cds_ft_prev.  Out-of-range n leaves the iterator
	 * unpositioned.  This matches the rank-on path.  During a rekey, see
	 * ft_rank_walk_begin.  It does not call cds_ft_iter_skip_reverse, so
	 * a trace shows no iter_skip_reverse events inside lookup_nth_last.
	 */
	if (!ft->rank_stats) {
		struct ft_rank_walk w;
		enum cds_ft_status st;

		ft_rank_walk_begin(ft, &w, iter);
		do {
			st = ft_lookup_last_walk(ft, iter,
					ft_rank_walk_try(&w));
			ft_rank_walk_note(&w, st);
			if (st == CDS_FT_STATUS_OK && n)
				st = ft_rank_walk_steps(ft, iter, n, false, &w);
		} while (ft_rank_walk_again(ft, &w, iter));
		FT_TP(lookup_nth_last_exit, (int) st);
		return st;
	}

	/*
	 * A miss leaves the current key unchanged, as a cds_ft_lookup() miss
	 * does.  But a miss also clears the position.  After a cell landing,
	 * the key is only in the structure, at that position.  The rank
	 * passes do not read the current key, so nothing has copied it yet.
	 * Copy it to the front of iter_key now.
	 */
	ft_iter_current_key_to_front(iter);
	{
		struct ft_rank_rd rd;
		bool rd_armed = ft_rank_rd_begin(ft, &rd);

		ft_rank_run(ft, iter, n, ft_lookup_nth_last_rank_pass);
		if (rd_armed)
			ft_rank_rd_end(ft, &rd);
	}
	iter_auto_invalidate_cache(iter);
	FT_TP(lookup_nth_last_exit, (int) iter->status);
	return iter->status;
}

/*
 * Match a compressed node's path bytes against @key starting at @i
 * and step past it.
 *
 * On success, return FT_DESCENT_CONTINUE after these steps:
 * - fill ordinal_key across the compressed span;
 * - advance *i_p, so that the caller's for-loop increment lands on
 *   the next byte after the span;
 * - update *node_flag_p to cn->child.
 *
 * Return FT_DESCENT_END on any mismatch: the key is shorter than the
 * compressed path, or a byte differs.
 */
static inline_lookup
enum ft_descent_action ft_rebuild_path_compressed(
		struct cds_ft_inode_flag **node_flag_p,
		unsigned int *i_p,
		const uint8_t *key, size_t key_len,
		uint8_t *ordinal_key)
{
	struct cds_ft_inode_flag *node_flag = *node_flag_p;
	struct cds_ft_compressed_node *cn = ft_compressed_node_ptr(node_flag);
	unsigned int i = *i_p;
	unsigned int j;

	if (i + cn->len > key_len)
		return FT_DESCENT_END;
	for (j = 0; j < cn->len; j++) {
		uint8_t ord = key[i + j];

		if (ord != cn->key_bytes[j])
			return FT_DESCENT_END;
		ordinal_key[i + j] = ord;
	}
	i += cn->len - 1;
	node_flag = ft_cn_child_dereference_acquire_prefetch(cn);
	assert(node_flag != NULL);	/* compressed node always has a live child (by construction) */
	*node_flag_p = node_flag;
	*i_p = i;
	return FT_DESCENT_CONTINUE;
}

/*
 * Where ft_rebuild_path() stopped.  A writer may have removed the key since
 * the iterator was positioned on it.  The path then stops early, and the
 * skip counts from the position the key held, as cds_ft_next() does.
 */
enum ft_rebuild_end {
	FT_REBUILD_AT_KEY,	/* at depth key_len: @deepest holds the key, or did */
	FT_REBUILD_LEAF,	/* @deepest is the leaf of a shorter key */
	FT_REBUILD_NO_CHILD,	/* @path[depth] has no child for byte @depth */
	FT_REBUILD_RUN_AFTER,	/* @path[depth], a run, holds keys after the key */
	FT_REBUILD_RUN_BEFORE,	/* @path[depth], a run, holds keys before it */
};

/*
 * Descend from the root along @key.  Fill @ordinal_key with the key bytes.
 * Fill @path[i] with the node which the descent read key byte i from.  It
 * is an internal node, or a compressed node for each byte it spans.  Return
 * the depth where the descent stopped, and set *@end_p to the reason.  Set
 * *@deepest_p to the node at that depth, except for FT_REBUILD_NO_CHILD.
 * Return -1 if the trie is empty.
 *
 * A commit on the path of @key can make the descent start again from the root.
 * If a rekey committed since the query's try began, tear @wit and return -1:
 * the query must try again anyway.
 *
 * The skip passes walk up through @path, not through the parent pointers.
 * A writer can change those after this descent.  For example, the insert
 * of the first key below a leaf makes a new node at the leaf's depth, and
 * makes it the leaf's parent.  The hop from the leaf to that node spans no
 * key byte.  A climb which counted one byte per hop would read every level
 * above it one byte off.
 *
 * A node of @path may have been unlinked since this descent.  Under RCU
 * the pass may still read it.  This rests on a premise: a node unlinked
 * from the trie keeps its child slots, its external_nodes and its nr_keys.
 * A writer which retires a node records a tombstone in its state word, and
 * stores nothing else into it.  These retire paths were read for stores
 * after the tombstone record: remove, compaction, rekey, graft, merge and
 * the glue.  None was found.  (The rekey path ft_rekey_cow_stop copies
 * the node, then retires the source.)  A writer which breaks the premise
 * makes a walk-up count, or descend through, slots it emptied.
 */
static inline_lookup
int ft_rebuild_path(struct cds_ft *ft, struct ft_visit_witness *wit,
		const uint8_t *key, size_t key_len,
		uint8_t *ordinal_key,
		struct cds_ft_inode_flag **deepest_p,
		struct cds_ft_inode_flag **path,
		enum ft_rebuild_end *end_p)
{
	struct cds_ft_inode_flag *node_flag;
	unsigned int i;

	node_flag = ft_root_dereference_acquire_prefetch(ft);
	if (!node_flag)
		return -1;	/* empty trie */

	for (i = 0; i < key_len; i++) {
		uint8_t ordinal;

		if (ft_node_external(node_flag)) {
			/* The leaf of a shorter key: it sorts before @key. */
			*deepest_p = node_flag;
			*end_p = FT_REBUILD_LEAF;
			return (int) i;
		}

		if (ft_node_compressed(node_flag)) {
			struct cds_ft_inode_flag *cnf = node_flag;
			enum ft_descent_action act;
			unsigned int first = i;

			act = ft_rebuild_path_compressed(&node_flag, &i,
				key, key_len, ordinal_key);
			if (act == FT_DESCENT_END) {
				struct cds_ft_compressed_node *cn =
					ft_compressed_node_ptr(cnf);
				unsigned int j;

				/*
				 * The run's bytes differ from @key, or @key
				 * ends inside the run.  So every key below the
				 * run sorts on one side of @key.  If @key ends
				 * inside the run, it is a prefix of those keys:
				 * they sort after it.
				 */
				*end_p = FT_REBUILD_RUN_AFTER;
				for (j = 0; j < cn->len && i + j < key_len; j++) {
					if (cn->key_bytes[j] != key[i + j]) {
						if (cn->key_bytes[j] < key[i + j])
							*end_p = FT_REBUILD_RUN_BEFORE;
						break;
					}
				}
				path[i] = cnf;
				*deepest_p = cnf;
				return (int) i;
			}
			assert(act == FT_DESCENT_CONTINUE);
			for (; first <= i; first++)
				path[first] = cnf;
			continue;
		}
		ordinal = key[i];
		ordinal_key[i] = ordinal;
		path[i] = node_flag;
		{
			unsigned int rewind;

			/*
			 * Surgical re-anchor (no frozen-slot spin).  rewind > 0:
			 * a concurrent chain-merge moved the position
			 * shallower.  Rebuild this fixed path from the root
			 * (idempotent).
			 */
			node_flag = ft_node_get_nth_reanchor(ft, node_flag, ordinal,
					&rewind);
			if (caa_unlikely(rewind)) {
				if (ft_witness_stale(ft, wit)) {
					ft_witness_tear(wit);
					return -1;
				}
				node_flag = ft_root_dereference_acquire_prefetch(ft);
				i = (unsigned int) -1;	/* loop ++ -> restart at 0 */
				continue;
			}
		}
		if (!node_flag) {
			*end_p = FT_REBUILD_NO_CHILD;
			return (int) i;
		}
	}
	/*
	 * Deepest node reached: the node at depth key_len.  The skip passes
	 * read from it whether the key ends at a node or at a leaf.
	 */
	*deepest_p = node_flag;
	*end_p = FT_REBUILD_AT_KEY;
	return (int) key_len;
}

/*
 * Handle compressed node in cds_ft_iter_skip_forward's descend_forward
 * loop.
 *
 * Fill the ordinal_key entries for the compressed path.  Then advance
 * level and node_flag past the compressed segment.
 *
 * Return FT_DESCENT_BREAK if the child is an external (leaf) node,
 * FT_DESCENT_CONTINUE otherwise.
 */
static inline_lookup
enum ft_descent_action ft_skip_forward_compressed(
		struct cds_ft_inode_flag **node_flag_p,
		int *level_p, uint8_t *ordinal_key)
{
	struct cds_ft_inode_flag *node_flag = *node_flag_p;
	int level = *level_p;
	struct cds_ft_compressed_node *cn =
		ft_compressed_node_ptr(node_flag);
	int j;

	urcu_assert_debug(level >= 0 && level + cn->len <= FT_MAX_KEY_LEN);
	for (j = 0; j < cn->len; j++) {
		ordinal_key[level + j] = cn->key_bytes[j];
	}
	level += cn->len;
	node_flag = ft_cn_child_dereference_acquire_prefetch(cn);
	assert(node_flag != NULL);	/* compressed node always has a live child (by construction) */
	if (ft_node_external(node_flag)) {
		*node_flag_p = node_flag;
		*level_p = level;
		return FT_DESCENT_BREAK;
	}
	*node_flag_p = node_flag;
	*level_p = level;
	return FT_DESCENT_CONTINUE;
}

/*
 * Skip forward by @n keys from the current iterator position using
 * local traversal.
 *
 * Walk up from the current leaf.  At each ancestor, count the keys in
 * rightward siblings, until enough are accumulated.  Then descend into
 * the target subtree using the lookup_nth algorithm.  Only touch
 * nodes between the start and end positions, so concurrent mutations
 * in unrelated key ranges do not affect the result.
 */
/*
 * Put @iter back at the start of a rank skip: the key @key of @len bytes at
 * the front of its buffer, on @node.  The cache is dropped, so the pass
 * reads the key from the buffer and not from @node.
 */
static inline
void ft_iter_restart(struct cds_ft_iter *iter, const uint8_t *key, size_t len,
		struct cds_ft_node *node)
{
	memcpy(iter_key(iter), key, len);
	iter->key_len = len;
	iter->key_off = 0;
	iter->node = node;
	iter->ord_cell_node = NULL;
	iter->cache_valid = false;
	iter->path_len = 0;
}

/*
 * The relative form of ft_rank_run(), for skip_forward and skip_reverse.
 * They start from @iter's key and overwrite @iter with the result.  So
 * during a move, copy the start key to the front of the buffer first, and
 * restore it before each try.
 *
 * The copy runs before the first try, so the move count does not cover it.
 * It needs no check: no move commits during it (see ft_iter_materialize_key).
 */
static
void ft_rank_skip_run(struct cds_ft *ft, struct cds_ft_iter *iter,
		unsigned long n,
		enum cds_ft_status (*pass)(struct cds_ft *,
			struct cds_ft_iter *, unsigned long,
			struct ft_visit_witness *))
{
	uint8_t start[FT_MAX_KEY_LEN];
	struct cds_ft_node *start_node;
	struct ft_visit_witness wit;
	struct ft_move_tries mt;
	struct ft_move_try t;
	bool moving;
	size_t len;

	CDS_FT_ASSERT_RCU_READ_LOCKED(ft);
	moving = ft_move_active(ft);
	if (moving)
		ft_iter_materialize_key(iter);
	/* The passes and the copy below use this length on fixed arrays. */
	if (caa_unlikely(!valid_key_len(ft, ft_iter_resolve_key_len(iter)))) {
		iter->node = NULL;
		iter->cache_valid = false;
		iter_debug_path_update(iter);
		iter->status = CDS_FT_STATUS_INVALID_ARGUMENT_ERROR;
		return;
	}
	if (caa_likely(!moving)) {
		(void) pass(ft, iter, n, NULL);
		return;
	}
	len = iter->key_len;
	memcpy(start, iter_key(iter), len);
	start_node = iter->node;
#if defined(DEBUG_RCU) || defined(CONFIG_RCU_DEBUG)
	if (caa_unlikely(ft_coherent_entry_hook != NULL))
		ft_coherent_entry_hook(ft);
#endif
	ft_move_tries_begin(&mt);
	for (;;) {
		ft_iter_restart(iter, start, len, start_node);
		ft_move_try_begin(ft, &t);
		ft_witness_init_try(&wit, &t);
		(void) pass(ft, iter, n, &wit);
		if (caa_likely(ft_rank_pass_ok(ft, &t, &wit)))
			break;
		ft_rank_try_failed(ft, &mt);
	}
	ft_move_tries_end(ft, &mt);
	ft_iter_carry_key(iter);
}

/*
 * One rank pass of cds_ft_iter_skip_forward.
 * If @wit is not NULL, set its @torn when the pass cannot finish.
 */
static
enum cds_ft_status ft_iter_skip_forward_rank_pass(struct cds_ft *ft,
		struct cds_ft_iter *iter, unsigned long n,
		struct ft_visit_witness *wit)
{
	uint8_t ordinal_key[FT_MAX_KEY_LEN];
	struct cds_ft_inode_flag *path[FT_MAX_KEY_LEN];
	unsigned long remaining;
	int depth, level = 0;
	bool at_external_nodes;
	struct cds_ft_inode_flag *deepest = NULL;
	struct cds_ft_inode_flag *descend_from = NULL;
	enum ft_rebuild_end end = FT_REBUILD_AT_KEY;


again:
	iter_debug_path_snapshot(iter);

	/* Rebuild path from root to current key. */
	depth = ft_rebuild_path(ft, wit, ft_iter_read_key(iter),
			ft_iter_resolve_key_len(iter),
			ordinal_key, &deepest, path, &end);
	if (depth < 0)
		goto not_found;

	remaining = n;

	/*
	 * The start key is gone: count from the position it held.  Keys
	 * up to that position are behind us.
	 *   - LEAF: the shorter key's leaf sorts before it.  Walk up from
	 *     the leaf's parent.
	 *   - NO_CHILD, RUN_BEFORE: no key below byte @depth sorts after
	 *     it.  Walk up from @path[@depth], which counts its children
	 *     after that byte.
	 *   - RUN_AFTER: the run's keys are the next ones.  Descend into
	 *     the run if it holds the target.  Otherwise count it, and walk
	 *     up from @path[@depth].
	 */
	switch (end) {
	case FT_REBUILD_AT_KEY:
		break;
	case FT_REBUILD_LEAF:
		FT_RANK_DBG_INC(FT_RD_END_LEAF_FWD);
		level = depth;
		goto walk_up;
	case FT_REBUILD_RUN_AFTER:
		FT_RANK_DBG_INC(FT_RD_END_RUN_AFTER_FWD);
	{
		struct cds_ft_compressed_node *cn =
			ft_compressed_node_ptr(deepest);
		struct cds_ft_inode_flag *rc = ft_load_resolved(cn->child);
		unsigned long ck = ft_child_key_count(ft, rc);
		int j;

		if (remaining <= ck) {
			FT_RANK_CHECK_KEY_END(depth + cn->len);
			remaining--;
			for (j = 0; j < cn->len; j++)
				ordinal_key[depth + j] = cn->key_bytes[j];
			level = depth + cn->len;
			descend_from = rc;
			goto descend_forward;
		}
		remaining -= ck;
		level = depth + 1;
		goto walk_up;
	}
	case FT_REBUILD_NO_CHILD:
		FT_RANK_DBG_INC(FT_RD_END_NO_CHILD_FWD);
		level = depth + 1;
		goto walk_up;
	case FT_REBUILD_RUN_BEFORE:
		FT_RANK_DBG_INC(FT_RD_END_RUN_BEFORE_FWD);
		level = depth + 1;
		goto walk_up;
	}

	/*
	 * Determine whether the current key sits at an internal or
	 * compressed node's external_nodes (variable-length prefix key)
	 * or at a leaf child.
	 */
	at_external_nodes = !ft_node_external(deepest);

	/*
	 * If at external_nodes of an internal/compressed node, all
	 * children of that node are to the right.  Try to satisfy the
	 * skip within them.
	 */
	if (at_external_nodes) {
		struct cds_ft_inode_flag *parent = deepest;

#if defined(DEBUG_RCU) || defined(CONFIG_RCU_DEBUG)
		/* Only the debug count needs this load. */
		if (!ft_dereference_external_acquire(cds_ft_item_to_metadata(
				ft_node_ptr(parent))->external_nodes))
			FT_RANK_DBG_INC(FT_RD_END_NO_SELF);
#endif
		/*
		 * Scan the children, which sort after the key, and descend
		 * into the one which holds the target.  If they run out,
		 * go up with @remaining reduced by the keys they held.
		 *
		 * Do not decide from the node's count first.  That count
		 * includes the key while the node holds it, and the pass
		 * reads external_nodes apart from the count.  A writer
		 * which inserts or removes the key between the two reads
		 * would make the pass leave the subtree one key early.
		 */
		{
			remaining--;	/* 0-indexed within the children */

			if (ft_node_compressed(parent)) {
				struct cds_ft_compressed_node *cn =
					ft_compressed_node_ptr(parent);
				unsigned long ck;
				int j;

				/* Load the child once: count and descend. */
				struct cds_ft_inode_flag *cc =
					ft_load_resolved(cn->child);

				assert(cc != NULL);	/* compressed node always has a live child */
				ck = ft_child_key_count(ft, cc);
				if (remaining < ck) {
					FT_RANK_CHECK_KEY_END(depth + cn->len);
					for (j = 0; j < cn->len; j++) {
						ordinal_key[depth + j] =
							cn->key_bytes[j];
					}
					level = depth + cn->len;
					descend_from = cc;
					goto descend_forward;
				}
				remaining -= ck;
			} else {
				struct cds_ft_inode_flag *child;
				uint8_t child_key = 0;
				int pivot = -1;

				child = ft_node_get_direction(ft, parent, pivot,
						&child_key, FT_RIGHT, true);
				while (child) {
					unsigned long ck;

#ifdef FEATURE_FT_SKIP_COMPRESSED
					/*
					 * Surgical re-anchor.  @at_pos is the
					 * live resolved child at @child_key.
					 *   rewind == 0: @parent was recompacted
					 *     in place.  Use @at_pos directly.
					 *   rewind > 0: a writer removed the
					 *     start key after the path rebuild.
					 *     @parent then had one child left,
					 *     and merged into the run below it.
					 *     @at_pos is that run: it starts
					 *     @rewind bytes above the child's
					 *     depth, and holds every key left
					 *     below @parent.  Descend into it if
					 *     it holds the target.  Otherwise
					 *     count it, and do not scan @parent
					 *     further.
					 * On a NULL from ft_skip_reanchor, see
					 * FT_RANK_PASS_TORN.
					 */
					if (caa_unlikely(ft_node_skip_compressed(child))) {
						unsigned int rewind;
						struct cds_ft_inode_flag *at_pos;
						struct cds_ft_inode_flag *anchor =
							ft_skip_reanchor(ft, child, &rewind, &at_pos);

						if (caa_unlikely(!anchor))
							FT_RANK_PASS_TORN();	/* a stale slot */
						if (caa_unlikely(rewind)) {
							FT_RANK_DBG_MERGE(FT_RD_FWD_EXT_MERGE, rewind);
							ck = ft_child_key_count(ft, at_pos);
							if (remaining < ck) {
								if (caa_unlikely(!ft_rank_rewind_fits(
										depth + 1, rewind)))
									FT_RANK_PASS_TORN();
								level = depth + 1 -
									(int) rewind;
								descend_from = at_pos;
								goto descend_forward;
							}
							remaining -= ck;
							break;
						}
						parent = anchor;
						child = at_pos;
						continue;
					}
#endif
					ck = ft_child_key_count(ft, child);
					if (remaining < ck) {
						FT_RANK_CHECK_KEY_END(depth + 1);
						ordinal_key[depth] = child_key;
						level = depth + 1;
						descend_from = child;
						goto descend_forward;
					}
					remaining -= ck;
					pivot = child_key;
					child = ft_node_get_direction(ft, parent, pivot,
							&child_key, FT_RIGHT, true);
				}
			}
			remaining++;	/* back to 1-indexed for the walk-up */
		}
		/* Continue walking up from depth-1. */
		level = depth;
	} else {
		/* At a leaf child: start walking up from the parent. */
		level = depth;
	}

walk_up:
	/*
	 * Walk up: at each ancestor, count keys in rightward siblings
	 * of the child we came from.  @path[level] is the node the path
	 * rebuild read byte @level from (see ft_rebuild_path).
	 */
	{
		for (level--; level >= 0; level--) {
			struct cds_ft_inode_flag *ancestor = path[level];
			struct cds_ft_inode_flag *child;
			uint8_t child_key = 0;
			int pivot;

			/*
			 * Compressed path levels have no siblings: skip.
			 */
			if (ft_node_compressed(ancestor))
				continue;

			pivot = ordinal_key[level];
			child = ft_node_get_direction(ft, ancestor, pivot,
					&child_key, FT_RIGHT, true);
			while (child) {
				unsigned long ck;

	#ifdef FEATURE_FT_SKIP_COMPRESSED
				/*
				 * Surgical re-anchor.  @at_pos is the live
				 * resolved sibling at @child_key.
				 *   rewind == 0: @ancestor was recompacted in
				 *     place.  Use @at_pos directly.
				 *   rewind > 0: a writer removed the start
				 *     key's branch after the path rebuild.
				 *     @ancestor then had one child left, and
				 *     merged into the run below it.  @at_pos is
				 *     that run.  It starts @rewind bytes above
				 *     the sibling's depth and holds every key
				 *     left below @ancestor.  Count it, and do
				 *     not scan @ancestor further.
				 * On a NULL from ft_skip_reanchor, see
				 * FT_RANK_PASS_TORN.
				 */
				if (caa_unlikely(ft_node_skip_compressed(child))) {
					unsigned int rewind;
					struct cds_ft_inode_flag *at_pos;
					struct cds_ft_inode_flag *anchor =
						ft_skip_reanchor(ft, child, &rewind, &at_pos);

					if (caa_unlikely(!anchor))
						FT_RANK_PASS_TORN();	/* a stale slot */
					if (caa_unlikely(rewind)) {
						FT_RANK_DBG_MERGE(FT_RD_FWD_UP_MERGE, rewind);
						ck = ft_child_key_count(ft, at_pos);
						if (remaining <= ck) {
							if (caa_unlikely(!ft_rank_rewind_fits(
									level + 1, rewind)))
								FT_RANK_PASS_TORN();
							remaining--;
							level = level + 1 - (int) rewind;
							descend_from = at_pos;
							goto descend_forward;
						}
						remaining -= ck;
						break;
					}
					ancestor = anchor;
					child = at_pos;
					continue;
				}
	#endif
				ck = ft_child_key_count(ft, child);
				if (remaining <= ck) {
					FT_RANK_CHECK_KEY_END(level + 1);
					remaining--;  /* enter this subtree (1-indexed within) */
					ordinal_key[level] = child_key;
					level = level + 1;
					descend_from = child;
					goto descend_forward;
				}
				remaining -= ck;
				pivot = child_key;
				child = ft_node_get_direction(ft, ancestor, pivot,
						&child_key, FT_RIGHT, true);
			}
			/*
			 * No external_nodes to count going up in forward direction
			 * (they sort before children, so they're behind us).
			 */
		}
	}

	/* Exhausted the trie. */
not_found:
	iter->node = NULL;
	iter->cache_valid = true;
	iter_debug_path_update(iter);
	iter->path_len = 0;
	iter->status = CDS_FT_STATUS_NOT_FOUND;
	goto end;

descend_forward:
	/*
	 * We found the subtree containing the target.  Now descend into
	 * it using the forward lookup_nth algorithm.  At each internal
	 * node, check external_nodes first.  Then iterate children in
	 * ascending ordinal order.
	 */
	{
		/*
		 * @descend_from is the node at descent level @level.  The
		 * going-up / at-external block placed it there right before
		 * its goto here.
		 */
		struct cds_ft_inode_flag *node_flag = descend_from;

		for (;;) {
			struct cds_ft_metadata *metadata;
			struct cds_ft_inode_flag *child;
			uint8_t child_key = 0;
			int pivot;

			if (ft_node_external(node_flag))
				break;

			metadata = cds_ft_item_to_metadata(
					ft_node_ptr(node_flag));

			{
				struct cds_ft_node *ext =
					ft_dereference_external_acquire(
						metadata->external_nodes);

				if (ext) {
				if (remaining == 0) {
					int j;

					iter->key_len = level;
					iter->key_off = 0;
					for (j = 0; j < level; j++)
						iter_key(iter)[j] = ordinal_key[j];
					iter->node = ext;
					iter->cache_valid = true;
					iter_debug_path_update(iter);
					iter->path_len = level + 1;
					iter->status = CDS_FT_STATUS_OK;
					goto end;
				}
				remaining--;
			}
			} /* ext scope */

			if (ft_node_compressed(node_flag)) {
				enum ft_descent_action act;

				FT_RANK_CHECK_KEY_END(level +
					ft_compressed_node_ptr(node_flag)->len);
				act = ft_skip_forward_compressed(
					&node_flag, &level,
					ordinal_key);
				if (act == FT_DESCENT_BREAK)
					break;
				continue;
			}
			pivot = -1;
			child = ft_node_get_direction(ft, node_flag, pivot,
					&child_key, FT_RIGHT, true);
			while (child) {
				unsigned long ck;

#ifdef FEATURE_FT_SKIP_COMPRESSED
				/*
				 * Surgical re-anchor (descend phase; see cds_ft_lookup_nth).
				 *   rewind == 0: @merged is the live resolved child at
				 *     @child_key.  Use it directly.
				 *   rewind > 0: a transient single-child
				 *     @node_flag (pivot == -1, nothing
				 *     accumulated) merged into a longer
				 *     compressed.  Descend INTO it, with
				 *     remaining unchanged (the depth: below).
				 * On NULL, see FT_RANK_PASS_TORN.
				 */
				if (caa_unlikely(ft_node_skip_compressed(child))) {
					unsigned int rewind;
					struct cds_ft_inode_flag *merged;
					struct cds_ft_inode_flag *anchor =
						ft_skip_reanchor(ft, child, &rewind, &merged);

					if (caa_unlikely(!anchor))
						FT_RANK_PASS_TORN();	/* a stale slot */
					if (caa_likely(rewind == 0)) {
						node_flag = anchor;
						child = merged;
						continue;
					}
					/*
					 * @node_flag is at depth @level, and
					 * its child at @level + 1.  The merged
					 * node starts @rewind bytes above the
					 * child.  ft_skip_forward_compressed
					 * fills the key from that depth.
					 * Unlike the loop of lookup_nth,
					 * next_forward_level does not
					 * increment @level.
					 */
					if (caa_unlikely(!ft_rank_rewind_fits(
							level + 1, rewind)))
						FT_RANK_PASS_TORN();
					node_flag = merged;
					FT_RANK_DBG_MERGE(FT_RD_FWD_DESC_MERGE, rewind);
					level += 1 - (int) rewind;
					goto next_forward_level;
				}
#endif
				ck = ft_child_key_count(ft, child);
				if (remaining < ck) {
					FT_RANK_CHECK_KEY_END(level + 1);
					ordinal_key[level] = child_key;
					level++;
					node_flag = child;
					goto next_forward_level;
				}
				remaining -= ck;
				pivot = child_key;
				child = ft_node_get_direction(ft, node_flag, pivot,
						&child_key, FT_RIGHT, true);
			}
			break;

next_forward_level:
			;
		}

		/* Reached a leaf. */
		if (ft_node_ptr(node_flag) &&
		    ft_node_external(node_flag) &&
		    remaining == 0) {
			int j;

			iter->key_len = level;
			iter->key_off = 0;
			for (j = 0; j < level; j++)
				iter_key(iter)[j] = ordinal_key[j];
			iter->node = (struct cds_ft_node *)
				ft_node_ptr(node_flag);
			iter->cache_valid = true;
			iter_debug_path_update(iter);
			iter->path_len = level + 1;
			iter->status = CDS_FT_STATUS_OK;
			goto end;
		}
		/* See A RANK PASS WHICH RAN SHORT. */
		FT_RANK_PASS_RAN_SHORT(FT_RD_SKIP_SHORT);
	}

end:
	/* A rank pass lands on no cell: see ft_iter_key_from_upwalk. */
	iter->ord_cell_node = NULL;
	return iter->status;
}

enum cds_ft_status cds_ft_iter_skip_forward(struct cds_ft *ft,
		struct cds_ft_iter *iter,
		unsigned long n)
{
	CDS_FT_SCOPED_READER(ft);
	FT_TP(iter_skip_forward_enter, n);
	ft_iter_note_gate(ft, iter);

	CDS_FT_ASSERT_RCU_READ_LOCKED(ft);

	if (!iter->node) {
		FT_TP(iter_skip_forward_exit, (int) CDS_FT_STATUS_NOT_FOUND);
		return CDS_FT_STATUS_NOT_FOUND;
	}
	if (n == 0) {
		FT_TP(iter_skip_forward_exit, (int) CDS_FT_STATUS_OK);
		return CDS_FT_STATUS_OK;
	}

	/*
	 * Order statistics off: no per-node count to jump whole subtrees by, so
	 * step forward one key at a time.  cds_ft_next unpositions the iterator
	 * and returns NOT_FOUND when it runs off the end.  This is exactly the
	 * out-of-range result the rank-on path produces.
	 */
	if (!ft->rank_stats) {
		struct ft_rank_walk w;
		enum cds_ft_status st;

		ft_rank_walk_begin(ft, &w, iter);
		do {
			st = ft_rank_walk_steps(ft, iter, n, true, &w);
		} while (ft_rank_walk_again(ft, &w, iter));
		FT_TP(iter_skip_forward_exit, (int) st);
		return st;
	}

	{
		struct ft_rank_rd rd;
		bool rd_armed = ft_rank_rd_begin(ft, &rd);

		ft_rank_skip_run(ft, iter, n,
			ft_iter_skip_forward_rank_pass);
		if (rd_armed)
			ft_rank_rd_end(ft, &rd);
	}
	iter_auto_invalidate_cache(iter);
	FT_TP(iter_skip_forward_exit, (int) iter->status);
	return iter->status;
}

/*
 * Handle compressed node in cds_ft_iter_skip_reverse's descend_reverse
 * loop.
 *
 * In reverse, process the child subtree first (larger keys), then
 * fall through to external_nodes (smallest = last).
 *
 * Return:
 * - FT_DESCENT_CONTINUE when descending into the child;
 * - FT_DESCENT_BREAK when the child is external (leaf);
 * - FT_DESCENT_END when the child keys are exhausted.  *remaining_p
 *   is updated.  The caller falls through to
 *   check_ext_descend_reverse.
 */
static inline_lookup
enum ft_descent_action ft_skip_reverse_compressed(struct cds_ft *ft,
		struct ft_visit_witness *wit,
		struct cds_ft_inode_flag **node_flag_p,
		int *level_p, unsigned long *remaining_p,
		uint8_t *ordinal_key)
{
	struct cds_ft_inode_flag *node_flag = *node_flag_p;
	int level = *level_p;
	struct cds_ft_compressed_node *cn =
		ft_compressed_node_ptr(node_flag);

	unsigned long ck;
	/* Load the child once (see ft_lookup_nth_last_compressed). */
	struct cds_ft_inode_flag *child =
		ft_cn_child_dereference_acquire_prefetch(cn);

	assert(child != NULL);	/* compressed node always has a live child */
	ck = ft_child_key_count(ft, child);

	if (*remaining_p < ck) {
		int j;

		urcu_assert_debug(level >= 0 && level + cn->len <= FT_MAX_KEY_LEN);
		for (j = 0; j < cn->len; j++) {
			ordinal_key[level + j] = cn->key_bytes[j];
		}
		level += cn->len;
		node_flag = child;
		if (ft_node_external(node_flag)) {
			*node_flag_p = node_flag;
			*level_p = level;
			return FT_DESCENT_BREAK;
		}
		*node_flag_p = node_flag;
		*level_p = level;
		return FT_DESCENT_CONTINUE;
	}
	*remaining_p -= ck;
	return FT_DESCENT_END;
}

/*
 * Handle a compressed ancestor in cds_ft_iter_skip_reverse's walk-up
 * loop.  The caller skips intermediate path levels (same compressed
 * node at adjacent levels).  At the entry level, the only candidate is
 * the compressed node's external_nodes.  They sort before all children,
 * so they are leftward of the current key.  Count or claim them.
 *
 * Return FT_DESCENT_END when the external_nodes match: the iter
 * has been written and iter->status is set to CDS_FT_STATUS_OK.
 * Otherwise return FT_DESCENT_CONTINUE for the caller to keep walking up.
 */
static inline_lookup
enum ft_descent_action ft_skip_reverse_walk_up_compressed(
		struct cds_ft_inode_flag *ancestor,
		int level,
		unsigned long *remaining_p,
		uint8_t *ordinal_key,
		struct cds_ft_iter *iter)
{
	struct cds_ft_metadata *ameta;
	struct cds_ft_node *a_ext;

	/*
	 * The caller (cds_ft_iter_skip_reverse) guarantees that this is the
	 * compressed ancestor's shallow boundary.  The intermediate-level
	 * skip is decided there, so this code need not re-derive it.
	 */
	ameta = cds_ft_item_to_metadata(ft_node_ptr(ancestor));
	a_ext = ft_dereference_external_acquire(ameta->external_nodes);
	if (a_ext) {
		if (*remaining_p == 1) {
			int j;

			iter->key_len = level;
			iter->key_off = 0;
			for (j = 0; j < level; j++)
				iter_key(iter)[j] = ordinal_key[j];
			iter->node = a_ext;
			iter->cache_valid = true;
			iter_debug_path_update(iter);
			iter->path_len = level + 1;
			iter->status = CDS_FT_STATUS_OK;
			return FT_DESCENT_END;
		}
		(*remaining_p)--;
	}
	return FT_DESCENT_CONTINUE;
}

/*
 * Skip backward by @n keys from the current iterator position using
 * local traversal.
 *
 * Walk up from the current leaf.  At each ancestor, count the keys in
 * leftward siblings and in external_nodes, which sort before children.
 * When enough are accumulated, descend into the target subtree using
 * the reverse lookup_nth_last algorithm.
 */
/*
 * One rank pass of cds_ft_iter_skip_reverse.
 * If @wit is not NULL, set its @torn when the pass cannot finish.
 */
static
enum cds_ft_status ft_iter_skip_reverse_rank_pass(struct cds_ft *ft,
		struct cds_ft_iter *iter, unsigned long n,
		struct ft_visit_witness *wit)
{
	uint8_t ordinal_key[FT_MAX_KEY_LEN];
	struct cds_ft_inode_flag *path[FT_MAX_KEY_LEN];
	unsigned long remaining;
	int depth, level;
	bool at_external_nodes;
	struct cds_ft_inode_flag *deepest = NULL;
	struct cds_ft_inode_flag *descend_from = NULL;
	enum ft_rebuild_end end = FT_REBUILD_AT_KEY;


again:
	iter_debug_path_snapshot(iter);

	/* Rebuild path from root to current key. */
	depth = ft_rebuild_path(ft, wit, ft_iter_read_key(iter),
			ft_iter_resolve_key_len(iter),
			ordinal_key, &deepest, path, &end);
	if (depth < 0)
		goto not_found;

	remaining = n;

	/*
	 * Determine whether the current key sits at an internal or
	 * compressed node's external_nodes or at a leaf child.
	 */
	at_external_nodes = !ft_node_external(deepest);
	(void) at_external_nodes;

	/*
	 * Whether at external_nodes or at a leaf child, we start the
	 * upward walk from the same level.  (At external_nodes all
	 * children are to the right, so there's nothing to the left.)
	 */
	level = depth;

	/*
	 * The start key is gone: count from the position it held (see the
	 * forward pass).
	 *   - LEAF: the shorter key's leaf is the first key before it.
	 *     Return it if it is the target.  Otherwise count it, and
	 *     walk up.
	 *   - NO_CHILD, RUN_AFTER: no key below byte @depth sorts before
	 *     it.  Walk up from @path[@depth], which counts its
	 *     external_nodes.
	 *   - RUN_BEFORE: the run's keys are the next ones.  Descend into
	 *     the run if it holds the target.  Otherwise count it, and
	 *     walk up.
	 */
	switch (end) {
	case FT_REBUILD_AT_KEY:
		break;
	case FT_REBUILD_LEAF:
		FT_RANK_DBG_INC(FT_RD_END_LEAF_REV);
		if (remaining == 1) {
			int j;

			iter->key_len = depth;
			iter->key_off = 0;
			for (j = 0; j < depth; j++)
				iter_key(iter)[j] = ordinal_key[j];
			iter->node = (struct cds_ft_node *) ft_node_ptr(deepest);
			iter->cache_valid = true;
			iter_debug_path_update(iter);
			iter->path_len = depth + 1;
			iter->status = CDS_FT_STATUS_OK;
			goto end;
		}
		remaining--;
		break;
	case FT_REBUILD_NO_CHILD:
		FT_RANK_DBG_INC(FT_RD_END_NO_CHILD_REV);
		level = depth + 1;
		break;
	case FT_REBUILD_RUN_AFTER:
		FT_RANK_DBG_INC(FT_RD_END_RUN_AFTER_REV);
		level = depth + 1;
		break;
	case FT_REBUILD_RUN_BEFORE:
		FT_RANK_DBG_INC(FT_RD_END_RUN_BEFORE_REV);
	{
		unsigned long ck = ft_child_key_count(ft, deepest);

		if (remaining <= ck) {
			remaining--;
			descend_from = deepest;
			goto descend_reverse;
		}
		remaining -= ck;
		break;
	}
	}

	/*
	 * Walk up: at each ancestor, count keys in leftward siblings
	 * of the child we came from.  Also count external_nodes at the
	 * ancestor: they sort before all children.  @path[level] is the
	 * node the path rebuild read byte @level from (see
	 * ft_rebuild_path).
	 */
	{
		for (level--; level >= 0; level--) {
			struct cds_ft_inode_flag *ancestor = path[level];
			struct cds_ft_inode_flag *child;
			struct cds_ft_metadata *ameta;
			uint8_t child_key = 0;
			unsigned long left_keys = 0;
			int pivot;

			/*
			 * Skip intermediate compressed path levels (same
			 * compressed node at adjacent levels).  At the entry
			 * level, only external_nodes matter (no siblings).
			 */
			if (ft_node_compressed(ancestor)) {
				enum ft_descent_action act;
				bool at_shallow_boundary;

				/*
				 * Process the compressed ancestor's external_nodes only
				 * at its shallow boundary; skip the intermediate in-span
				 * levels.  The level above the boundary is another
				 * node.
				 */
				at_shallow_boundary = (level == 0) ||
					(path[level - 1] != ancestor);
				if (!at_shallow_boundary)
					continue;
				act = ft_skip_reverse_walk_up_compressed(ancestor,
					level, &remaining, ordinal_key, iter);
				if (act == FT_DESCENT_END)
					goto end;
				assert(act == FT_DESCENT_CONTINUE);
				continue;
			}

			ameta = cds_ft_item_to_metadata(ft_node_ptr(ancestor));

			/* Count leftward siblings. */
			pivot = ordinal_key[level];
			child = ft_node_get_direction(ft, ancestor, pivot,
					&child_key, FT_LEFT, true);
			while (child) {
	#ifdef FEATURE_FT_SKIP_COMPRESSED
				/*
				 * Surgical re-anchor.  @at_pos is the live
				 * resolved sibling at @child_key.
				 *   rewind == 0: @ancestor was recompacted in
				 *     place.  Use @at_pos directly.
				 *   rewind > 0: a writer removed the start
				 *     key's branch after the path rebuild, and
				 *     @ancestor merged into the run below it
				 *     (see the forward pass).  @at_pos is that
				 *     run.  Count it, and do not scan
				 *     @ancestor further.  The loop below, which
				 *     descends, descends into the run instead
				 *     if it holds the target.
				 * On a NULL from ft_skip_reanchor, see
				 * FT_RANK_PASS_TORN.
				 */
				if (caa_unlikely(ft_node_skip_compressed(child))) {
					unsigned int rewind;
					struct cds_ft_inode_flag *at_pos;
					struct cds_ft_inode_flag *anchor =
						ft_skip_reanchor(ft, child, &rewind, &at_pos);

					if (caa_unlikely(!anchor))
						FT_RANK_PASS_TORN();	/* a stale slot */
					if (caa_unlikely(rewind)) {
						FT_RANK_DBG_MERGE(FT_RD_REV_UP_MERGE_COUNT, rewind);
						left_keys += ft_child_key_count(ft, at_pos);
						break;
					}
					ancestor = anchor;
					child = at_pos;
					continue;
				}
	#endif
				left_keys += ft_child_key_count(ft, child);
				pivot = child_key;
				child = ft_node_get_direction(ft, ancestor, pivot,
						&child_key, FT_LEFT, true);
			}

			/* External_nodes at ancestor sort before all children. */
			{
				struct cds_ft_node *a_ext =
					ft_dereference_external_acquire(ameta->external_nodes);

				if (a_ext)
					left_keys++;

				if (remaining <= left_keys) {
					/*
					 * Target is among the leftward siblings or
					 * external_nodes.  Descend in reverse order:
					 * iterate leftward siblings from the current
					 * child in descending ordinal order, then
					 * check external_nodes last.
					 */
					pivot = ordinal_key[level];
					child = ft_node_get_direction(ft, ancestor, pivot,
							&child_key, FT_LEFT, true);
					while (child) {
						unsigned long ck;

	#ifdef FEATURE_FT_SKIP_COMPRESSED
						/*
						 * Surgical re-anchor, as in the
						 * counting loop above.  On a
						 * merge (rewind > 0), descend
						 * into the run if it holds
						 * the target.  Otherwise count
						 * it and stop scanning.  On a
						 * NULL, see FT_RANK_PASS_TORN.
						 */
						if (caa_unlikely(ft_node_skip_compressed(child))) {
							unsigned int rewind;
							struct cds_ft_inode_flag *at_pos;
							struct cds_ft_inode_flag *anchor =
								ft_skip_reanchor(ft, child, &rewind, &at_pos);

							if (caa_unlikely(!anchor))
								FT_RANK_PASS_TORN();	/* a stale slot */
							if (caa_unlikely(rewind)) {
								FT_RANK_DBG_MERGE(FT_RD_REV_UP_MERGE_DESC, rewind);
								ck = ft_child_key_count(ft, at_pos);
								if (remaining <= ck) {
									if (caa_unlikely(!ft_rank_rewind_fits(
											level + 1, rewind)))
										FT_RANK_PASS_TORN();
									remaining--;
									level = level + 1 -
										(int) rewind;
									descend_from = at_pos;
									goto descend_reverse;
								}
								remaining -= ck;
								break;
							}
							ancestor = anchor;
							child = at_pos;
							continue;
						}
	#endif
						ck = ft_child_key_count(ft, child);
						if (remaining <= ck) {
							FT_RANK_CHECK_KEY_END(level + 1);
							remaining--;
							ordinal_key[level] = child_key;
							level = level + 1;
							descend_from = child;
							goto descend_reverse;
						}
						remaining -= ck;
						pivot = child_key;
						child = ft_node_get_direction(ft, 
								ancestor, pivot,
								&child_key, FT_LEFT, true);
					}

					/* Must be the external_nodes. */
					if (a_ext && remaining == 1) {
						int j;

						iter->key_len = level;
						iter->key_off = 0;
						for (j = 0; j < level; j++)
							iter_key(iter)[j] = ordinal_key[j];
						iter->node = a_ext;
					iter->cache_valid = true;
					iter_debug_path_update(iter);
					iter->path_len = level + 1;
					iter->status = CDS_FT_STATUS_OK;
					goto end;
				}
				/*
				 * The siblings held fewer keys than the count
				 * above: a writer removed some in between.
				 * @remaining is down by the keys this loop
				 * saw.  Take off the key at @ancestor too
				 * (@a_ext), then go up.
				 */
				FT_RANK_DBG_INC(FT_RD_REV_RESIDUAL);
				if (a_ext)
					remaining--;
				continue;
			}
			remaining -= left_keys;
			}
		}
	}

	/* Exhausted the trie. */
not_found:
	iter->node = NULL;
	iter->cache_valid = true;
	iter_debug_path_update(iter);
	iter->path_len = 0;
	iter->status = CDS_FT_STATUS_NOT_FOUND;
	goto end;

descend_reverse:
	/*
	 * Descend into the target subtree using the reverse algorithm.
	 * At each internal node, iterate children in descending ordinal
	 * order first.  Then check external_nodes last.
	 */
	{
		/*
		 * @descend_from is the node at descent level @level.  The
		 * going-up block placed it there right before its goto here.
		 */
		struct cds_ft_inode_flag *node_flag = descend_from;

		for (;;) {
			struct cds_ft_metadata *metadata;
			struct cds_ft_inode_flag *child;
			uint8_t child_key = 0;
			int pivot;

			if (ft_node_external(node_flag))
				break;

			metadata = cds_ft_item_to_metadata(
					ft_node_ptr(node_flag));

			if (ft_node_compressed(node_flag)) {
				enum ft_descent_action act;

				FT_RANK_CHECK_KEY_END(level +
					ft_compressed_node_ptr(node_flag)->len);
				act = ft_skip_reverse_compressed(ft, wit,
					&node_flag, &level, &remaining,
					ordinal_key);
				if (act == FT_DESCENT_BREAK)
					break;
				if (act == FT_DESCENT_END)
					goto check_ext_descend_reverse;
				continue;
			}
			pivot = FT_ENTRY_PER_NODE;
			child = ft_node_get_direction(ft, node_flag, pivot,
					&child_key, FT_LEFT, true);
			while (child) {
				unsigned long ck;

#ifdef FEATURE_FT_SKIP_COMPRESSED
				/*
				 * Surgical re-anchor (descend phase; see cds_ft_lookup_nth).
				 *   rewind == 0: @merged is the live resolved child at
				 *     @child_key.  Use it directly.
				 *   rewind > 0: a transient single-child
				 *     @node_flag merged into a longer
				 *     compressed.  Descend INTO it, with
				 *     remaining unchanged (the depth: below).
				 * On NULL, see FT_RANK_PASS_TORN.
				 */
				if (caa_unlikely(ft_node_skip_compressed(child))) {
					unsigned int rewind;
					struct cds_ft_inode_flag *merged;
					struct cds_ft_inode_flag *anchor =
						ft_skip_reanchor(ft, child, &rewind, &merged);

					if (caa_unlikely(!anchor))
						FT_RANK_PASS_TORN();	/* a stale slot */
					if (caa_likely(rewind == 0)) {
						node_flag = anchor;
						child = merged;
						continue;
					}
					/* As in the forward pass. */
					if (caa_unlikely(!ft_rank_rewind_fits(
							level + 1, rewind)))
						FT_RANK_PASS_TORN();
					node_flag = merged;
					FT_RANK_DBG_MERGE(FT_RD_REV_DESC_MERGE, rewind);
					level += 1 - (int) rewind;
					goto next_reverse_level;
				}
#endif
				ck = ft_child_key_count(ft, child);
				if (remaining < ck) {
					FT_RANK_CHECK_KEY_END(level + 1);
					ordinal_key[level] = child_key;
					level++;
					node_flag = child;
					goto next_reverse_level;
				}
				remaining -= ck;
				pivot = child_key;
				child = ft_node_get_direction(ft, node_flag, pivot,
						&child_key, FT_LEFT, true);
			}

check_ext_descend_reverse:
			{
				struct cds_ft_node *ext =
					ft_dereference_external_acquire(
						metadata->external_nodes);

				if (ext && remaining == 0) {
				int j;

				iter->key_len = level;
				iter->key_off = 0;
				for (j = 0; j < level; j++)
					iter_key(iter)[j] = ordinal_key[j];
				iter->node = ext;
				iter->cache_valid = true;
				iter_debug_path_update(iter);
				iter->path_len = level + 1;
				iter->status = CDS_FT_STATUS_OK;
				goto end;
			}
			}
			break;

next_reverse_level:
			;
		}

		/* Reached a leaf. */
		if (ft_node_ptr(node_flag) &&
		    ft_node_external(node_flag) &&
		    remaining == 0) {
			int j;

			iter->key_len = level;
			iter->key_off = 0;
			for (j = 0; j < level; j++)
				iter_key(iter)[j] = ordinal_key[j];
			iter->node = (struct cds_ft_node *)
				ft_node_ptr(node_flag);
			iter->cache_valid = true;
			iter_debug_path_update(iter);
			iter->path_len = level + 1;
			iter->status = CDS_FT_STATUS_OK;
			goto end;
		}
		/* See A RANK PASS WHICH RAN SHORT. */
		FT_RANK_PASS_RAN_SHORT(FT_RD_SKIP_SHORT);
	}

end:
	/* A rank pass lands on no cell: see ft_iter_key_from_upwalk. */
	iter->ord_cell_node = NULL;
	return iter->status;
}

enum cds_ft_status cds_ft_iter_skip_reverse(struct cds_ft *ft,
		struct cds_ft_iter *iter,
		unsigned long n)
{
	CDS_FT_SCOPED_READER(ft);
	FT_TP(iter_skip_reverse_enter, n);
	ft_iter_note_gate(ft, iter);

	CDS_FT_ASSERT_RCU_READ_LOCKED(ft);

	if (!iter->node) {
		FT_TP(iter_skip_reverse_exit, (int) CDS_FT_STATUS_NOT_FOUND);
		return CDS_FT_STATUS_NOT_FOUND;
	}
	if (n == 0) {
		FT_TP(iter_skip_reverse_exit, (int) CDS_FT_STATUS_OK);
		return CDS_FT_STATUS_OK;
	}

	/*
	 * Order statistics off: step backward one key at a time.  cds_ft_prev
	 * unpositions the iterator and returns NOT_FOUND when it runs off the
	 * front.  This matches the out-of-range result of the rank-on path.
	 */
	if (!ft->rank_stats) {
		struct ft_rank_walk w;
		enum cds_ft_status st;

		ft_rank_walk_begin(ft, &w, iter);
		do {
			st = ft_rank_walk_steps(ft, iter, n, false, &w);
		} while (ft_rank_walk_again(ft, &w, iter));
		FT_TP(iter_skip_reverse_exit, (int) st);
		return st;
	}

	{
		struct ft_rank_rd rd;
		bool rd_armed = ft_rank_rd_begin(ft, &rd);

		ft_rank_skip_run(ft, iter, n,
			ft_iter_skip_reverse_rank_pass);
		if (rd_armed)
			ft_rank_rd_end(ft, &rd);
	}
	iter_auto_invalidate_cache(iter);
	FT_TP(iter_skip_reverse_exit, (int) iter->status);
	return iter->status;
}

