// SPDX-FileCopyrightText: 2012-2026 Mathieu Desnoyers <mathieu.desnoyers@efficios.com>
//
// SPDX-License-Identifier: LGPL-2.1-only

/*
 * src/fractal-trie/ft-inequality.h
 *
 * Userspace RCU library - Fractal Trie: inequality lookups: le / ge / lt / gt / first / last.
 *
 * Implementation unit: #included once by fractal-trie.c, in dependency
 * order, into a single translation unit (preserves cross-module inlining).
 * Not a standalone header.
 */
#ifndef FRACTAL_TRIE_IMPL
#error "ft-inequality.h is an implementation unit; #include it from fractal-trie.c only"
#endif

/*
 * Iterator-based inequality lookup. The input key and key_len are read
 * from @iter (set via cds_ft_iter_set_key). On success these are written
 * back into @iter:
 *  - the result key and key length;
 *  - the node, the status and the path.
 * Subsequent iteration / backtracking calls can then reuse the state.
 *
 * @limit overrides the key: FT_LOOKUP_LIMIT_FIRST uses key_len
 * prefix_len, FT_LOOKUP_LIMIT_LAST uses max_key_len.
 *
 * Prefix-scoped traversal: when iter->prefix_len > 0, the traversal
 * is confined to the subtree rooted at the prefix. Backtracking stops
 * at the prefix boundary instead of the root. LIMIT_FIRST finds the
 * smallest key within the prefix subtree. LIMIT_LAST descends using
 * the actual prefix key bytes followed by 0xFF to find the greatest
 * key within the prefix subtree.
 */
/*
 * Return the incoming byte of @child: its slot in its internal parent.
 * @child may be skip-encoded.  It must not be a leaf.
 *
 * The byte names the branch which a climb came up from, even while
 * writers run.  A writer sets the byte only on a node which no reader can
 * reach yet: a fresh node or a copy, before its publish
 * (ft_meta_incoming_byte_place()).  An rcu-debug build checks this, with
 * the blind spots which ft_ib_node_reachable() lists.  A rekey publishes a
 * copy of the top of the subtree it moves.  A climb through the old top
 * then reads the old byte, which matches its old parent.  Besides, only a
 * group with speculative keys calls this (use_keycopy), and its tries
 * refuse every rekey (ft_rekey_refuse_uncovered()).
 */
static inline_lookup
uint8_t ft_ineq_climb_child_byte(const struct cds_ft *ft,
		struct cds_ft_inode_flag *child)
{
	struct cds_ft_metadata *meta;

	child = ft_resolve_skip_compressed(ft, child);
	if (ft_node_compressed(child))
		meta = cds_ft_item_to_metadata((struct cds_ft_inode *)
				ft_compressed_node_ptr(child));
	else
		meta = cds_ft_item_to_metadata(ft_node_ptr(child));
	return ft_meta_incoming_byte(meta);
}

/*
 * The descent by key leaves the key at byte @pos of compressed run @cn,
 * and goes on into the run's subtree.  Mark the levels from there on as
 * off-key: lower the off-key boundary to @level + @pos, the level of
 * byte @pos.  @level is the level at which the walk entered the run.
 * Also copy the run's bytes from @pos on into @ordinal_key, because the
 * climb reads them below the boundary.  Copy them even when the caller
 * does not keep @ordinal_key (@fill_ordinal false).
 *
 * A climb can still reach one of these levels.  A writer can split the
 * run after the descent read it.  The min/max descent below the run
 * climbs if it reads a non-root node with no child, and then meets the
 * node of the split.  This happens with correct writers, when in-place
 * updates race with the scan (see the empty-node case there).
 */
static inline_lookup
void ft_ineq_run_leaves_key(const struct cds_ft_compressed_node *cn,
		ssize_t level, unsigned int pos, uint8_t *ordinal_key,
		ssize_t *off_key_level_p)
{
	unsigned int j;

	for (j = pos; j < cn->len; j++)
		ordinal_key[level - 1 + j] = cn->key_bytes[j];
	if (level + (ssize_t) pos < *off_key_level_p)
		*off_key_level_p = level + (ssize_t) pos;
}

/*
 * Handle a compressed node during inequality descent.
 *
 * Matches key bytes against the compressed path (respecting the
 * limit mode), fills ordinal_key and iter_path, and determines
 * the action: continue descent, break, go up, or descend into
 * children.
 *
 * On mismatch, the direction relative to the lookup mode decides
 * whether to backtrack (GOING_UP) or descend into the compressed
 * subtree (DESCEND_CHILDREN).
 */
static inline_lookup
enum ft_descent_action ft_inequality_compressed(struct cds_ft_inode_flag **node_flag_p,
		ssize_t *level_p, ssize_t key_depth,
		enum ft_lookup_inequality mode,
		enum ft_lookup_limit limit,
		const uint8_t **iter_key_p,
		const uint8_t *input_key,
		struct cds_ft_iter *iter,
		uint8_t *ordinal_key,
		ssize_t *off_key_level_p,
		bool *skip_eq_external_nodes_p,
		const bool fill_ordinal)
{
	struct cds_ft_inode_flag *node_flag = *node_flag_p;
	struct cds_ft_compressed_node *cn = ft_compressed_node_ptr(node_flag);
	int level = *level_p;
	int remaining = key_depth - level;
	int cmp = cn->len < remaining ? cn->len : remaining;
	const uint8_t *cmp_key;
	uint8_t last_key_buf[FT_MAX_KEY_LEN];
	unsigned int mpos = 0;
	int cmp_result;
	int j;

	FT_TP(ineq_compressed_enter, (const void *) cn, level, (int) mode);

	/* Build contiguous comparison key for this limit mode. */
	switch (limit) {
	case FT_LOOKUP_LIMIT_NONE:
		cmp_key = *iter_key_p;
		break;
	case FT_LOOKUP_LIMIT_FIRST:
		cmp_key = input_key + level - 1;
		break;
	case FT_LOOKUP_LIMIT_LAST: {
		unsigned int prefix_bytes = 0;

		if ((size_t)level <= iter->prefix_len) {
			prefix_bytes = iter->prefix_len - level + 1;
			if (prefix_bytes > (unsigned int)cmp)
				prefix_bytes = cmp;
			memcpy(last_key_buf, input_key + level - 1,
				prefix_bytes);
		}
		if (prefix_bytes < (unsigned int)cmp)
			memset(last_key_buf + prefix_bytes, 0xff,
				cmp - prefix_bytes);
		cmp_key = last_key_buf;
		break;
	}
	default:
		cmp_key = NULL;
		assert(0);
	}

	cmp_result = ft_key_cmp_ordinals(cmp_key, cn->key_bytes, cmp, cmp,
					true, &mpos);

	/* Fill ordinal_key and iter_path for the matched prefix. */
	if (fill_ordinal)
		for (j = 0; j < (cmp_result ? (int)mpos : cmp); j++)
			ordinal_key[level - 1 + j] = cmp_key[j];
	/* Advance iter_key for LIMIT_NONE. */
	if (limit == FT_LOOKUP_LIMIT_NONE)
		*iter_key_p += (cmp_result ? mpos + 1 : (unsigned int)cmp);

	if (cmp_result) {
		/*
		 * Mismatch at position mpos.  Check direction
		 * relative to the lookup mode.
		 *
		 * key > path at mismatch: GE/GT go up, LE/LT descend.
		 * key < path at mismatch: GE/GT descend, LE/LT go up.
		 */
		if (fill_ordinal)
			ordinal_key[level - 1 + mpos] = cmp_key[mpos];
		if ((cmp_result > 0 && (mode == FT_LOOKUP_GE || mode == FT_LOOKUP_GT)) ||
		    (cmp_result < 0 && (mode == FT_LOOKUP_LE || mode == FT_LOOKUP_LT)) ||
		    (size_t) level - 1 + mpos < iter->prefix_len) {
			/*
			 * Going-up: the whole compressed subtree is on the wrong
			 * side of the key, so back-track from the compressed node
			 * itself.
			 *
			 * The same holds, whichever side it is on, for a run
			 * which leaves the key INSIDE the scope prefix: no key
			 * below it is in the scope.  The caller ends the lookup
			 * for a climb which starts inside the prefix.
			 *
			 * Return its SHALLOW boundary depth: @level, where
			 * its internal parent is the dispatcher at @level-1.
			 * Do not return the interior divergence position
			 * @level+mpos.  The divergence offset inside a
			 * compressed span is irrelevant to going-up: a
			 * compressed node has no within-span siblings.
			 *
			 * The parent-pointer cursor seeds up_parent = the
			 * internal parent directly and proceeds to the
			 * sibling search.
			 */
			*level_p = level;
			iter_debug_path_snapshot(iter);
			FT_TP(ineq_compressed, (const void *) cn, level,
				cmp_result, mpos, (int) FT_DESCENT_GOING_UP);
			return FT_DESCENT_GOING_UP;
		}
		/*
		 * Descend into the compressed subtree.  The key leaves the
		 * run at byte @mpos.
		 */
		ft_ineq_run_leaves_key(cn, level, mpos, ordinal_key,
				off_key_level_p);
		level += cn->len - 1;
		node_flag = ft_cn_child_dereference_acquire_prefetch(cn);
		assert(node_flag != NULL);	/* compressed node always has a live child */
		/*
		 * The descent result at this position is cn->child, not the
		 * compressed node itself.  cn->child is the dispatcher for
		 * the byte at index level - 1, the byte AFTER the compressed
		 * prefix.  going_up relies on this to find the sibling of
		 * the failing byte in cn->child.
		 */
		*skip_eq_external_nodes_p = false;
		*node_flag_p = node_flag;
		*level_p = level;
		iter_debug_path_snapshot(iter);
		FT_TP(ineq_compressed, (const void *) cn, level,
			cmp_result, mpos,
			(int) FT_DESCENT_DESCEND_CHILDREN);
		return FT_DESCENT_DESCEND_CHILDREN;
	}

	if (cn->len > remaining) {
		/* Key shorter than compressed path. */
		if (mode == FT_LOOKUP_GE || mode == FT_LOOKUP_GT) {
			/* The key ends at byte @cmp of the run. */
			ft_ineq_run_leaves_key(cn, level, cmp, ordinal_key,
					off_key_level_p);
			level += cn->len - 1;
			node_flag = ft_cn_child_dereference_acquire_prefetch(cn);
			assert(node_flag != NULL);	/* compressed node always has a live child */
			*skip_eq_external_nodes_p = false;
			*node_flag_p = node_flag;
			*level_p = level;
			iter_debug_path_snapshot(iter);
			FT_TP(ineq_compressed, (const void *) cn, level,
				cmp_result, (unsigned int) cmp,
				(int) FT_DESCENT_DESCEND_CHILDREN);
			return FT_DESCENT_DESCEND_CHILDREN;
		}
		/* Going-up from the compressed node: shallow boundary (see
		 * the mismatch case above) -- not the interior @level+cmp-1. */
		*level_p = level;
		iter_debug_path_snapshot(iter);
		FT_TP(ineq_compressed, (const void *) cn, level,
			cmp_result, (unsigned int) cmp,
			(int) FT_DESCENT_GOING_UP);
		return FT_DESCENT_GOING_UP;
	}

	/* Full match: advance past compressed path. */
	level += cn->len - 1; /* -1: for loop increments */
	node_flag = ft_cn_child_dereference_acquire_prefetch(cn);
	assert(node_flag != NULL);	/* compressed node always has a live child (by construction) */
	if (ft_node_external(node_flag))
		goto out_break;

	*node_flag_p = node_flag;
	*level_p = level;
	FT_TP(ineq_compressed, (const void *) cn, level,
		cmp_result, (unsigned int) cmp,
		(int) FT_DESCENT_CONTINUE);
	return FT_DESCENT_CONTINUE;

out_break:
	*node_flag_p = node_flag;
	*level_p = level;
	FT_TP(ineq_compressed, (const void *) cn, level,
		cmp_result, (unsigned int) cmp,
		(int) FT_DESCENT_BREAK);
	return FT_DESCENT_BREAK;
}

/*
 * Handle a compressed node during the inequality minmax descent.
 *
 * On a LEFTMOST (GE/GT) descent, first check external_nodes at
 * the entry depth of the compressed node.  If they are present
 * and not suppressed:
 *  - set *ret_node_p;
 *  - decrement *level_p by one;
 *  - return FT_DESCENT_FOUND_MINMAX.
 * The caller can then jump straight to found_minmax.
 *
 * Otherwise fill ordinal_key and iter_path across every level
 * spanned by the compressed path, advance @level to the span's
 * end, and step to cn->child.  Returns FT_DESCENT_BREAK when
 * the child is external (descent is done), otherwise
 * FT_DESCENT_CONTINUE.
 */
static inline_lookup
enum ft_descent_action ft_inequality_minmax_compressed(
		struct cds_ft_inode_flag **node_flag_p,
		ssize_t *level_p,
		struct cds_ft_node **ret_node_p,
		bool *skip_eq_external_nodes_p,
		uint8_t *ordinal_key,
		enum ft_direction dir,
		const bool fill_ordinal)
{
	struct cds_ft_inode_flag *node_flag = *node_flag_p;
	struct cds_ft_compressed_node *cn = ft_compressed_node_ptr(node_flag);
	ssize_t level = *level_p;

	if (dir == FT_LEFTMOST) {
		struct cds_ft_metadata *cn_meta = cds_ft_item_to_metadata(
			(struct cds_ft_inode *) cn);
		struct cds_ft_node *ext =
			ft_dereference_external(cn_meta->external_nodes);

		if (ext && !*skip_eq_external_nodes_p) {
			*ret_node_p = ext;
			*level_p = level - 1;
			return FT_DESCENT_FOUND_MINMAX;
		}
	}
	/*
	 * Fill ordinal_key and path entries for every level spanned
	 * by the compressed path.  The going-up code needs a valid
	 * entry at each level to call ft_node_get_direction (which
	 * returns NULL for siblings, causing the going-up walk to
	 * continue ascending).
	 */
	if (fill_ordinal)
		ft_fill_compressed_path(cn, ordinal_key, level - 1);
	level += cn->len - 1;
	node_flag = ft_cn_child_dereference_acquire_prefetch(cn);
	if (!node_flag) {
		/*
		 * Invariant violation: a reachable compressed node always
		 * has a non-NULL child, *even transiently*.
		 *
		 * cn->child is wired before the compressed node is
		 * published to its parent's slot.  It is never cleared in
		 * place.  An empty compressed node is pruned in one of two
		 * ways:
		 *  - the parent's slot is replaced with the compressed
		 *    node's external_nodes;
		 *  - the whole branch is detached.
		 * Either way the compressed node itself is no longer
		 * reachable when it becomes empty.  So observing NULL here
		 * is a writer bug.  Abort loudly instead of silently
		 * propagating a corrupt node_flag.
		 *
		 * An internal node is different: a min/max scan can read
		 * one with no child while writers insert and remove in
		 * place (see the empty-node case of ft_ineq_descend()).
		 * That scan loads many slots, one at a time.  Here the
		 * reader loads one word, which is never cleared in place.
		 */
		fprintf(stderr,
			"BUG: cds_ft_lookup_inequality minmax: "
			"compressed %p has NULL child\n",
			(const void *) node_flag);
		abort();
	}
	*node_flag_p = node_flag;
	*level_p = level;
	if (ft_node_external(node_flag))
		return FT_DESCENT_BREAK;
	*skip_eq_external_nodes_p = false;
	return FT_DESCENT_CONTINUE;
}

#if defined(DEBUG_RCU) || defined(CONFIG_RCU_DEBUG)
/*
 * Test hook, set by _cds_ft_debug_ineq_step_set_hook().  A test uses it to
 * commit a move in the middle of one step of ft_ineq_descend.  It is called
 * with the node the walk is at, at five points:
 *  - FT_INEQ_HOOK_CLIMB: before the climb reads a parent word;
 *  - FT_INEQ_HOOK_REANCHOR: before a skip slot is re-anchored;
 *  - FT_INEQ_HOOK_DESCEND: at each node of the slow-path descent by key,
 *    before the walk reads the node;
 *  - FT_INEQ_HOOK_WALK_STEP: before a step of an unlocked rank walk try
 *    (ft_rank_walk_plain_step());
 *  - FT_INEQ_HOOK_MINMAX: at each node of the min/max descent, before the
 *    walk reads the node.
 * NULL means no hook.
 */
enum ft_ineq_hook_point {
	FT_INEQ_HOOK_CLIMB,
	FT_INEQ_HOOK_REANCHOR,
	FT_INEQ_HOOK_DESCEND,
	FT_INEQ_HOOK_WALK_STEP,
	FT_INEQ_HOOK_MINMAX,
};
static void (*ft_ineq_step_hook)(struct cds_ft *ft, int point,
		const void *node);
# define FT_INEQ_STEP_HOOK(point, node)					\
	do {								\
		if (caa_unlikely(ft_ineq_step_hook != NULL))		\
			ft_ineq_step_hook(ft, (point), (node));		\
	} while (0)
/*
 * Under !keep_ordinal, no descent fills ordinal_key above @off_key_level.
 * The min/max descent does not fill the bytes of a run it follows
 * either.  So a debug build fills ordinal_key with 0xff first.  A read
 * of a byte which no descent wrote then gets the same value on every
 * run.  A test which hits such a read fails every time.
 */
# define FT_INEQ_ORDINAL_POISON()					\
	memset(ordinal_key, 0xff, ft->group->max_key_len *		\
		sizeof(ordinal_key[0]))
/*
 * Count the min/max scans which find no child in a non-root internal
 * node.  Count apart those whose node still has a child (nr_child)
 * after the scan.  Tests use these counts to check when a scan reads a
 * node with a child as empty.  Read them with
 * _cds_ft_debug_minmax_empty_counts().
 */
static unsigned long ft_minmax_empty_nonroot, ft_minmax_empty_with_child;
# define FT_MINMAX_EMPTY_COUNT_PREP(node_flag)				\
	struct cds_ft_inode_flag *ft_mm_scanned = (node_flag)
# define FT_MINMAX_EMPTY_COUNT()					\
	ft_minmax_empty_count(ft_mm_scanned)
static __attribute__((noinline, cold))
void ft_minmax_empty_count(struct cds_ft_inode_flag *node_flag)
{
	struct cds_ft_metadata *meta;

	if (!ft_node_internal(node_flag))
		return;
	meta = cds_ft_item_to_metadata(ft_node_ptr(node_flag));
	if (ft_parent_is_root_position(ft_load_resolved(meta->parent_word)))
		return;
	uatomic_inc(&ft_minmax_empty_nonroot);
	if (ft_meta_nr_child_load(meta) > 0)
		uatomic_inc(&ft_minmax_empty_with_child);
}
#else
# define FT_INEQ_STEP_HOOK(point, node)	do { } while (0)
# define FT_INEQ_ORDINAL_POISON()	do { } while (0)
# define FT_MINMAX_EMPTY_COUNT_PREP(node_flag)	do { } while (0)
# define FT_MINMAX_EMPTY_COUNT()	do { } while (0)
#endif

/*
 * End a pass which met a state that a trie at rest never has: tear the
 * witness, unposition the iterator and end the pass.  A pass which
 * straddles a move to a key of a different length can meet three such
 * states (see struct ft_visit_witness):
 *  - a climb runs out of ancestors before it reaches its level.  At rest
 *    the climb stops at or below the scope's prefix, never above the root;
 *  - a skip slot is stale (ft_skip_reanchor() returns NULL);
 *  - the walk counts its level past the key length.  It reached a node
 *    of the moved subtree at the level of the old, longer chain: by such
 *    a climb, or by a descent which read the node before the move.  A
 *    run or a leaf below the node, at its new depth, then ends too deep.
 * Without a witness this is a bug: assert, and fail the lookup rather than
 * follow a NULL pointer or write past the key buffer.  So a pass which can
 * overlap such a move must pass a witness (see @wit of ft_ineq_descend()).
 *
 * A step of an unlocked rank walk try which gives up at a restart from the
 * root ends this way too (ft_ineq_walk_gives_up()).
 */
#define FT_INEQ_CLIMB_TORN()						\
	do {								\
		assert(wit);						\
		if (wit)						\
			ft_witness_tear(wit);				\
		iter->node = NULL;					\
		iter->status = CDS_FT_STATUS_NOT_FOUND;			\
		goto end;						\
	} while (0)

/*
 * Count a restart from the root of a pass of an unlocked rank walk try.  The
 * pass is a plain step, or one pass of the two-pass lookup which starts the try
 * (ft_ineq_two_pass()).  Return true if the pass must give up.  It gives up
 * when the rekey commit count changed since the try started, or when
 * @wit->walk_try->retries reaches FT_RANK_WALK_STEP_RETRIES.  Return false for
 * any other pass (@wit or @wit->walk_try NULL).
 */
static inline
bool ft_ineq_walk_gives_up(const struct cds_ft *ft,
		const struct ft_visit_witness *wit)
{
	struct ft_rank_walk_try *wt;

	if (!wit || !wit->walk_try)
		return false;
	wt = wit->walk_try;
	return ++wt->retries >= FT_RANK_WALK_STEP_RETRIES ||
		uatomic_load(&ft->rank_walk_seq, CMM_RELAXED) != wt->seq;
}

/*
 * Re-descend from the root by the input key.  Use it when a reanchor
 * returns @rewind > 0: on the way down, on the way up, or in a descent to
 * a min or a max.  A concurrent merge then moved the walk's position
 * shallower.
 *
 * A merge can fold the sibling into the slot of the walk's own path byte,
 * one or more levels up.  A strict re-scan of the anchor from that byte
 * then skips the sibling.  A min/max descent of the anchor ignores the
 * key, so it can return a key below the input key.  The descent from the
 * root compares the key at every level, so it is right whatever the merge
 * did.
 *
 * Each restart needs a peer's merge commit in between, so a walk restarts only
 * while writers make progress.  A pass of an unlocked rank walk try does not
 * wait for them.  It gives up when the rekey commit count changed, or when the
 * step's count of restarts and disagreeing pairs reaches
 * FT_RANK_WALK_STEP_RETRIES (ft_ineq_walk_gives_up()).  From the root, a walk
 * reaches only committed structure, so a writer which runs this descent cannot
 * wait on its own merge.  The witness keeps the nodes of the abandoned attempt.
 * A two-pass reader then sees two passes differ and takes one more pass.
 *
 * @site names the caller for -DFT_DEBUG_INEQ_RESTART.
 */
enum ft_ineq_restart_site {
	FT_INEQ_RESTART_DESCENT,
	FT_INEQ_RESTART_GOING_UP,
	FT_INEQ_RESTART_MINMAX,
	FT_INEQ_RESTART_FORCED,
	FT_INEQ_RESTART_NR_SITES,
};
#ifdef FT_DEBUG_INEQ_RESTART
unsigned long ft_ineq_restarts[FT_INEQ_RESTART_NR_SITES];
# define FT_INEQ_RESTART_COUNT(site)	uatomic_inc(&ft_ineq_restarts[site])
#else
# define FT_INEQ_RESTART_COUNT(site)	do { } while (0)
#endif
#define FT_INEQ_RESTART_FROM_ROOT(site)					\
	do {								\
		FT_INEQ_RESTART_COUNT(site);				\
		if (ft_ineq_walk_gives_up(ft, wit))			\
			FT_INEQ_CLIMB_TORN();				\
		going_up = false;					\
		descended_past_key = false;				\
		off_key_level = SSIZE_MAX;				\
		if (keep_ordinal)					\
			memset(ordinal_key, 0, ft->group->max_key_len *	\
				sizeof(ordinal_key[0]));		\
		else							\
			FT_INEQ_ORDINAL_POISON();			\
		node_flag = ft_root_dereference_prefetch(ft);		\
		up_node = node_flag;					\
		up_node_lo = 0;						\
		iter_key = input_key;					\
		goto slow_path;						\
	} while (0)

#if defined(DEBUG_RCU) || defined(CONFIG_RCU_DEBUG)
/* See _cds_ft_debug_ineq_force_restarts(). */
static __thread unsigned int ft_ineq_forced_restarts;
# define FT_INEQ_FORCED_RESTART()					\
	do {								\
		if (caa_unlikely(ft_ineq_forced_restarts) && wit) {	\
			ft_ineq_forced_restarts--;			\
			FT_INEQ_RESTART_FROM_ROOT(FT_INEQ_RESTART_FORCED); \
		}							\
	} while (0)
#else
# define FT_INEQ_FORCED_RESTART()	do { } while (0)
#endif

int _cds_ft_debug_ineq_force_restarts(unsigned int nr);

/*
 * Test hook: make this thread restart from the root the next @nr times that a
 * pass with a witness enters the descent by key.  Each restart acts as if a
 * merge had moved the position.  A restart from the root is always correct, so
 * the result does not change.  The restarts count against the cap of
 * ft_ineq_walk_gives_up(), so a test can reach that cap without the timing of a
 * real merge.  Return 1, or 0 in a build without the hook.
 */
int _cds_ft_debug_ineq_force_restarts(unsigned int nr)
{
#if defined(DEBUG_RCU) || defined(CONFIG_RCU_DEBUG)
	ft_ineq_forced_restarts = nr;
	return 1;
#else
	(void) nr;
	return 0;
#endif
}

/*
 * Tier-2 inequality descent.  It does the relational key seek
 * (LE/GE/LT/GT/first/last) and the up/down tree traversal which the seek
 * uses to cross subtree boundaries.
 *
 * It is reached only when the tier-1 ordered-cell fast path in
 * cds_ft_lookup_inequality_impl did not apply:
 *  - an uncached / scoped / first-or-last / seed-from-node entry;
 *  - a relational seek from a key.
 *
 * inline_ineq governs the inlining.  By default (feature off) there is one
 * shared copy, which takes the mode at run time.  With
 * FEATURE_INLINE_INEQUALITY_LOOKUP it is force-inlined and specialized per
 * mode at each caller, as before.
 */
static inline_ineq
enum cds_ft_status ft_ineq_descend(struct cds_ft *ft,
		struct cds_ft_iter *iter,
		enum ft_lookup_inequality mode,
		enum ft_lookup_limit limit,
		const bool use_keycopy,
		const bool seed_from_node __attribute__((unused)),
		/*
		 * COHERENCE witness.  When set, every node this traversal
		 * visits is folded into @wit.  A SECOND traversal can then be
		 * compared against the first, and a torn read detected.  See
		 * struct ft_visit_witness.
		 *
		 * A traversal which can overlap a commit that changes the
		 * depth of a node must pass a witness, even for a single
		 * pass.  FT_INEQ_CLIMB_TORN ends the pass on it.  Two callers
		 * do: the coherent two-pass, and the step of an unlocked rank
		 * walk try (ft_rank_walk_plain_step()).  The other call sites
		 * pass a compile-time NULL, so the accumulation below folds
		 * away entirely.
		 */
		struct ft_visit_witness *wit)
{
	ssize_t key_depth, level;
	struct cds_ft_inode_flag *node_flag;
	struct cds_ft_node *ret_node;
	uint8_t ordinal_key[FT_MAX_KEY_LEN];
	/*
	 * OFF-KEY BOUNDARY: the shallowest level at which the traversal stopped
	 * following the search key and took a branch of its own.  Such a branch
	 * is one of:
	 *  - a going-up sibling;
	 *  - a min/max child in the descend_children descent;
	 *  - the rest of a compressed run which the key leaves, by a
	 *    different byte or by ending inside it (ft_ineq_run_leaves_key).
	 * SSIZE_MAX means the traversal is still on the key.
	 *
	 * At and below it, the going-up sibling scan must start from the byte
	 * the traversal ACTUALLY took (ordinal_key[level - 1]).  It must never
	 * start from the search key.  The key names a branch that is already
	 * behind us.  A scan from it hands back a subtree the traversal has
	 * already consumed.
	 *
	 * Above it the two agree by construction: the descent fills ordinal_key
	 * with the key's own bytes.  The search key is the cheaper source
	 * there.  It needs no ordinal_key under @keep_ordinal == false.
	 *
	 * Declared at the top of the function, so that no jump skips the init.
	 * Every `goto` into going_up / descend_children is backward, or
	 * forward past this point.
	 */
	ssize_t off_key_level = SSIZE_MAX;
	/*
	 * @keep_ordinal: compile-time true for every instantiation EXCEPT
	 * (use_keycopy && limit == LIMIT_NONE).  In that one case:
	 *  - the matched leaf is the sole result-key source
	 *    (ft_speculative_keycopy_unconditional);
	 *  - on-key going-up dispatch reads input_key.
	 * So ordinal_key is dead ABOVE @off_key_level.  The compiler then
	 * eliminates (DCE) its memset, its per-level descent fills and its
	 * fallback copies.  The fills are here and in the compressed helpers,
	 * via fill_ordinal.
	 *
	 * Two slots record the off-key byte: the going-up sibling scan and the
	 * minmax scan.  They are written on both paths.  They are what
	 * @off_key_level reads back.  The store costs the same as a scratch
	 * byte.
	 */
	const bool keep_ordinal = !(use_keycopy &&
			limit == FT_LOOKUP_LIMIT_NONE);
	enum ft_direction dir;
	const uint8_t *input_key = NULL;	/* set below; init for the hoisted cell-fastpath goto end */
	const uint8_t *iter_key;
	size_t key_len = 0;
	bool going_up = false, skip_eq_external_nodes;
	/*
	 * Did the key walk already step STRICTLY PAST the search key before
	 * entering the min/max descent?  A compressed divergence does exactly
	 * that.  ft_inequality_compressed() follows cn->child on the greater
	 * side of the mismatch, then answers DESCEND_CHILDREN.  So every key at
	 * or below that child is already strictly greater than the search key.
	 * This INCLUDES the child's own external_nodes.
	 *
	 * Distinct from @going_up, which records the same fact for the
	 * backtracking route.
	 */
	bool descended_past_key = false;
	/*
	 * Parent-pointer going-up cursor (structural up_node form,
	 * mirroring the iter_skip walk-up).
	 *  - @up_node is the deepest live node the descent established.
	 *  - @up_node_lo is the shallowest depth it covers: its TRUE
	 *    shallow boundary.  For a compressed run it is several levels
	 *    below @up_node.
	 *
	 * Both are tracked as the descent proceeds.  So the going-up seed is
	 * live: it is taken from the descent, not read back from a recorded
	 * path.  The cursor is then climbed via ft_get_parent_rcu up to the
	 * going-up @level.
	 *
	 * The seed could instead be @node_flag and the end-of-key-adjusted
	 * @level.  Seeding from the deepest node and its true shallow
	 * boundary avoids two problems of that choice:
	 *  - the level adjustment desync;
	 *  - the compressed-span boundary ambiguity.
	 */
	struct cds_ft_inode_flag *up_node = NULL;
	ssize_t up_node_lo = 0;
	/* @cur's holder as the fast path read it, for the climb (NULL: none). */
	struct cds_ft_inode_flag *slot_holder = NULL;
	/*
	 * @use_keycopy is a compile-time literal at each instantiation (see the
	 * two cds_ft_lookup_inequality_impl callers in the dispatcher below).
	 * So always_inline constant-folds every per-call gate on it.
	 *
	 * When set, on a configured speculative skip-compressed group:
	 *  - the result key is recovered from the matched leaf;
	 *  - the min-descent follows skip pointers.  It does not read the
	 *    compressed node and does not fill ordinal_key.
	 * Otherwise the descent rebuilds ordinal_key from the live compressed
	 * nodes (the fill + re-anchor path).
	 */

	CDS_FT_ASSERT_RCU_READ_LOCKED(ft);

	switch (limit) {
	case FT_LOOKUP_LIMIT_NONE:
		/*
		 * Continuation from the current position.  Its length may be
		 * the deferred LAZY sentinel.  A cell walk that fell to the
		 * descent on a scoped step leaves it.  Resolve it from the
		 * leaf.  No-op for fixed / descent / set_key positions.
		 */
		key_len = ft_key_len(ft, ft_iter_resolve_key_len(iter));
		if (!valid_key_len(ft, key_len)) {
			iter->node = NULL;
			iter->cache_valid = false;
			iter_debug_path_update(iter);
			iter->status = CDS_FT_STATUS_INVALID_ARGUMENT_ERROR;
			goto end;
		}
		break;
	case FT_LOOKUP_LIMIT_FIRST:
		key_len = iter->prefix_len;
		break;
	case FT_LOOKUP_LIMIT_LAST:
		key_len = ft->group->max_key_len;
		break;
	}

	key_depth = key_len + 1;

	switch (mode) {
	case FT_LOOKUP_GE:
	case FT_LOOKUP_LE:
	case FT_LOOKUP_GT:
	case FT_LOOKUP_LT:
		break;
	default:
		abort();	/* Internal library error. */
	}

	/*
	 * Read the input key in place from the iterator buffer -- no snapshot
	 * copy.  The input bytes are never overwritten while still needed:
	 *  - Every write to iter_key(iter) (the result) is terminal (goto
	 *    end) or sourced from the separate ordinal_key / leaf-copy buffer.
	 *  - All input reads (the descent and the going-up backtrack) precede
	 *    any terminal write.
	 * The lone self-aliasing case is the equal-match write below.  It is a
	 * no-op and is guarded.
	 *
	 * Input-key source:
	 *  - Only a LIMIT_NONE continuation (cds_ft_next/prev, the relational
	 *    lookups) iterates from the iterator's CURRENT key.  On a lazy-ref
	 *    cell group that key is read IN PLACE from the live node (no prior
	 *    copy).
	 *  - LIMIT_FIRST/LIMIT_LAST are absolute.  They key off the prefix in
	 *    iter_key, NOT the current position.  So they must NOT reference
	 *    the node: a reused iterator's stale node would mis-seed the
	 *    search.
	 */
	if (limit == FT_LOOKUP_LIMIT_NONE)
		input_key = ft_iter_read_key(iter);
	else
		input_key = iter_key(iter);
	iter_key = input_key;

	FT_TP(ineq_enter, (int) mode, input_key, key_len);

	if (keep_ordinal)
		memset(ordinal_key, 0, ft->group->max_key_len * sizeof(ordinal_key[0]));
	else
		FT_INEQ_ORDINAL_POISON();
	node_flag = ft_root_dereference_prefetch(ft);
	up_node = node_flag;		/* root covers depth 0 */
	up_node_lo = 0;

	/*
	 * Empty root short-circuit: when the root has no children,
	 * there is nothing to traverse and no inequality match is
	 * possible.  The root is always an internal node
	 * (root-is-internal invariant, ft-helpers.h), so its metadata
	 * is read with no tag check.  An empty root is a type-0
	 * popcount_2l node with an all-zero bitmap header.
	 */
	{
		unsigned int type_idx = ft_node_type(node_flag);
		const struct cds_ft_type *type = &ft_types[type_idx];
		struct cds_ft_metadata *metadata = cds_ft_item_to_metadata_fast(
				ft_node_ptr(node_flag), type->order);

		/*
		 * Empty trie: no internal children and no NIL-key entries.
		 * Loading nr_child instead of probing the bitmap works for
		 * every internal node class.
		 */
		if (ft_meta_nr_child_load(metadata) == 0 &&
				!uatomic_load(&metadata->external_nodes, CMM_RELAXED)) {
			iter->node = NULL;
			iter->cache_valid = true;
			iter_debug_path_snapshot(iter);
			iter->path_len = 1;
			iter->status = CDS_FT_STATUS_NOT_FOUND;
			goto end;
		}
	}

	/*
	 * Fast path: reuse the iterator's cached position from a prior
	 * lookup when it is still valid and covers the full key
	 * depth.  This avoids redundant per-level ft_node_get_nth(ft, )
	 * lookups (which are the expensive, cache-miss-prone part of
	 * the downward walk).  The caller must hold the RCU read-side
	 * lock continuously for the cached pointers to remain valid.
	 */
	iter_debug_path_check(iter);
	/*
	 * Continuation fast path: recover the position from iter->node by
	 * backtracking up the live parent chain.
	 *
	 * Reuse the cached position only when it is EXACTLY at this key
	 * (path_len == key_depth and iter->node set).  iter->node is then
	 * the deepest position for the key.
	 *
	 * A cached position can be deeper (path_len > key_depth), e.g. an
	 * inequality result that landed on a longer key.  It is not the
	 * right cursor for this key, and falls to slow_path.
	 *
	 * Only a LIMIT_NONE continuation takes this path.  LIMIT_FIRST and
	 * LIMIT_LAST are absolute: their search key is the scope prefix,
	 * then 0xff bytes for LIMIT_LAST.  A cached position at the same
	 * depth may be at another key.  For example, after a lookup of a
	 * key of max_key_len bytes, cds_ft_lookup_last took that key as an
	 * exact match of the 0xff search key: it returned that node with
	 * the key 0xff...0xff.
	 *
	 * The caller must hold the RCU read-side lock continuously for
	 * iter->node to stay valid.
	 */
	if (limit == FT_LOOKUP_LIMIT_NONE &&
			iter->cache_valid && iter->node &&
			(ssize_t)iter->path_len == key_depth &&
			key_depth > 1) {
		for (level = 1; level < key_depth; level++) {
			if (keep_ordinal)
				ordinal_key[level - 1] = input_key[level - 1];
		}
		{
			/*
			 * Cross-call continuation: recover the deepest trie node
			 * for iter->key from the cached position iter->node (the
			 * dup-chain head), not from a recorded descent path.  A
			 * prefix key sits at an internal/compressed holder whose
			 * external_nodes == iter->node; otherwise iter->node is a
			 * leaf child (a tag-0 external flag).  ft_get_parent_rcu
			 * on the head reaches the holder in O(1) (head->prev ==
			 * holder) and never walks the dup chain.
			 */
			struct cds_ft_inode_flag *cur =
				(struct cds_ft_inode_flag *) iter->node;
			struct cds_ft_inode_flag *holder =
				ft_get_parent_rcu(ft, cur);
			unsigned int cont_rewind = 0;

			/*
			 * No holder: @cur's shape is unknown.  A leaf arm would
			 * leave the climb to read @cur's parent again.
			 */
			if (!holder) {
				node_flag = ft_root_dereference_prefetch(ft);
				iter_key = input_key;
				goto slow_path;
			}

			if (holder && !ft_node_external(holder) &&
			    ft_node_external_nodes(holder) ==
					(struct cds_ft_node *) iter->node) {
				node_flag = holder;
			} else if (holder && !ft_node_external(holder) &&
					!ft_node_compressed(holder) &&
					!ft_node_skip_compressed(holder) &&
					(ft_node_get_nth_reanchor(ft, holder,
						input_key[key_depth - 2],
						&cont_rewind) != cur ||
					 cont_rewind)) {
				/*
				 * ☠ NEITHER SHAPE: DO NOT INFER "SLOT LEAF"
				 * FROM THE FAILED external_nodes EQUALITY.
				 *
				 * The arm below reads a failed equality as
				 * "then @cur is a leaf child".  That is a
				 * negative inference over two DIFFERENT
				 * shapes.
				 *
				 * It is wrong for a PREFIX-KEY HEAD whose
				 * holder has just had its external_nodes
				 * cleared by a concurrent remove
				 * (ft-remove.h, the in-place one-key clear).
				 * The head is still linked and still
				 * reachable.  The equality fails.  The head
				 * is then treated as a leaf.
				 *
				 * A leaf's holder sits one level ABOVE it.
				 * A prefix-key head's holder sits AT its own
				 * depth.  So the going-up seed below is
				 * planted one level too shallow.  Every key
				 * the iteration reconstructs from there is
				 * short by one or more LEADING bytes.  This
				 * happens on the correct node, with
				 * CDS_FT_STATUS_OK.  The result is cached,
				 * so the next step inherits it.
				 *
				 * Ask the POSITIVE question instead.  A
				 * genuine slot leaf is the value which the
				 * holder's slot for this key's last byte
				 * actually holds.  Ask with the READER
				 * accessor, ft_node_get_nth_reanchor:
				 * ft_node_get_nth is documented
				 * writer/debug-only.  A non-zero @rewind is
				 * itself a "cannot classify".  It is handled
				 * exactly as the descent's own reanchor call
				 * below handles it.
				 *
				 * ☠ THE INDEX IS @key_depth - 2, NOT - 1.
				 * @key_depth is key_len + 1 (see its
				 * assignment).  The slow-path loop consumes
				 * input_key[level - 1] for level in
				 * 1 .. key_depth - 1.  So the DEEPEST
				 * dispatched byte is
				 * input_key[key_depth - 2].  It is the byte
				 * a leaf's holder keys on.
				 *
				 * @key_depth - 1 is one PAST the key:
				 *  - On the buffer source, it reads the
				 *    buffer's FT_KEY_READABLE_PAD.
				 *  - On the IN-LEAF source, it runs off the
				 *    allocation (ASAN
				 *    heap-buffer-overflow).
				 *  - Its stale byte mismatches most live
				 *    leaves.  This dumps ~70% of leaf
				 *    continuations onto slow_path.
				 *
				 * When neither shape answers, the cached
				 * position cannot be classified at all.
				 * Re-descend from the root, which is
				 * authoritative.
				 *
				 * Compressed / skip-compressed holders skip
				 * this check: the slot question is not asked
				 * the same way of a run.  An external holder
				 * likewise falls through to the leaf arm.  An
				 * absent one went to the slow path above.
				 */
				node_flag = ft_root_dereference_prefetch(ft);
				iter_key = input_key;
				goto slow_path;
			} else {
				node_flag = cur;
				/*
				 * @cur is a leaf.  Climb from the @holder read
				 * above, not from a second read of @cur's
				 * parent.  A concurrent insert under @cur's key
				 * can make @cur the prefix-key head of a new,
				 * deeper node in between.  The climb would then
				 * start one level too deep.  This holds for an
				 * internal holder and for a compressed run.  A
				 * parent word never carries skip-length bits, so
				 * a skip-compressed holder cannot occur.
				 */
				if (!ft_node_external(holder) &&
						!ft_node_skip_compressed(holder))
					slot_holder = holder;
			}
		}
		/*
		 * If the cached path entry is a compressed node, the
		 * fast path cannot determine the correct loop exit
		 * state (compressed nodes span multiple levels).
		 * Fall back to the slow path.
		 */
		if (ft_node_compressed(node_flag) ||
		    ft_node_skip_compressed(node_flag)) {
			node_flag = ft_root_dereference_prefetch(ft);
			iter_key = input_key;
			goto slow_path;
		}
		/*
		 * Reconstruct the loop exit value of @level to match
		 * what the traversal loop would have produced:
		 *  - key_depth     if last node is internal (loop ran
		 *                  to completion),
		 *  - key_depth - 1 if last node is external, NULL, or
		 *                  the path ended early (loop broke).
		 */
		if (!ft_node_external(node_flag))
			level = key_depth;
		else
			level = key_depth - 1;
		/*
		 * Cross-call fast path: the cached deepest node is the going-up
		 * seed.  It is never compressed/skip here (those fall back to
		 * slow_path above), so its shallow boundary is its own depth.
		 */
		up_node = node_flag;
		up_node_lo = key_depth - 1;
		if (slot_holder) {
			/*
			 * The leaf's dispatcher, as read once: see above.  Its
			 * shallow boundary is the one the climb would compute
			 * for @cur's parent at @level = key_depth - 1.
			 */
			up_node = slot_holder;
			up_node_lo = ft_node_compressed(slot_holder) ?
				key_depth - 1 - (ssize_t)
					ft_compressed_node_ptr(slot_holder)->len :
				key_depth - 2;
		}
		FT_TP(fastpath_enter, (int) mode,
			(const void *) node_flag, (int) level);
		goto post_traversal;
	}

slow_path:
	FT_TP(slowpath_enter, (int) mode, (int) iter->cache_valid,
		(int) iter->path_len);
	FT_INEQ_FORCED_RESTART();
	for (level = 1; level < key_depth; level++) {
		uint8_t key_value;

		if (wit)			/* K-side descent */
			ft_witness_visit(wit, ft_node_ptr(node_flag));
		FT_INEQ_STEP_HOOK(FT_INEQ_HOOK_DESCEND, node_flag);
		if (ft_node_compressed(node_flag)) {
			enum ft_descent_action act;
			ssize_t cmp_entry_level = level;
			struct cds_ft_inode_flag *cn_flag = node_flag;

			/*
			 * At rest no run ends past the key length.  During a
			 * move the walk can count its level too deep
			 * (FT_INEQ_CLIMB_TORN).  Filling the run would then
			 * write past the key length.
			 */
			if (caa_unlikely(level - 1 +
					(ssize_t) ft_compressed_node_ptr(node_flag)->len >
					(ssize_t) ft->group->max_key_len))
				FT_INEQ_CLIMB_TORN();
			act = ft_inequality_compressed(&node_flag,
				&level, key_depth, mode, limit,
				&iter_key, input_key, iter,
				ordinal_key, &off_key_level,
				&skip_eq_external_nodes, keep_ordinal);
			if (act == FT_DESCENT_GOING_UP &&
					cmp_entry_level <= (ssize_t) iter->prefix_len) {
				/*
				 * The run starts inside the scope prefix, so it
				 * is the only way into the scope.  The key lies
				 * beyond its subtree, or the run leaves the
				 * prefix: either way no key in the scope
				 * matches.  The going-up loop is bounded at
				 * prefix_len and would not run.  The fall-through
				 * would then descend into the run and return a
				 * key from the wrong side, or from outside the
				 * scope.
				 */
				iter->node = NULL;
				iter->cache_valid = true;
				iter_debug_path_update(iter);
				iter->path_len = iter->prefix_len + 1;
				iter->status = CDS_FT_STATUS_NOT_FOUND;
				goto end;
			}
			if (act == FT_DESCENT_GOING_UP) {
				/*
				 * @node_flag is the compressed node; it occupies
				 * depths [cmp_entry_level-1, +cn->len).  Seed the
				 * cursor at its TRUE shallow boundary so the
				 * going-up climb reaches its internal parent.
				 */
				up_node = node_flag;
				up_node_lo = cmp_entry_level - 1;
				goto going_up;
			}
			/*
			 * Descend / break / continue: @node_flag is cn->child
			 * at the advanced @level (span 1 -- chain-merge forbids
			 * compressed-under-compressed).  A leaf child is not
			 * kept: the run stays the cursor, at its own shallow
			 * boundary, as for a leaf below an internal node.
			 */
			if (ft_node_external(node_flag)) {
				up_node = cn_flag;
				up_node_lo = cmp_entry_level - 1;
			} else {
				up_node = node_flag;
				up_node_lo = level;
			}
			if (act == FT_DESCENT_DESCEND_CHILDREN) {
				/*
				 * A DIVERGENCE, not an end-of-key stop: the helper
				 * already cleared @skip_eq_external_nodes for this
				 * exact reason.  Record it so the assignment at the
				 * descent entry does not put the skip back.
				 */
				descended_past_key = true;
				goto descend_children;
			}
			if (act == FT_DESCENT_BREAK)
				break;
			if (level + 1 >= key_depth) {
				skip_eq_external_nodes = false;
				/*
				 * A compressed full-match consumed the whole key and
				 * landed on cn->child (which may hold this key as a
				 * prefix-key external).
				 *
				 * For GE/GT (RIGHT), descend into that
				 * subtree.  Its leftmost is the smallest key
				 * >= the search key.
				 *
				 * For LE/LT (LEFT), every key in the subtree
				 * is >= the search key.  Descending would
				 * return the subtree MAX, which is strictly
				 * greater: wrong.  Break to post_traversal
				 * instead, exactly as the non-compressed
				 * path does.  post_traversal returns
				 * cn->child's own external_nodes for LE (the
				 * equal match).  It climbs for LT's strict
				 * predecessor.
				 */
				if (mode == FT_LOOKUP_LE || mode == FT_LOOKUP_LT)
					break;
				goto descend_children;
			}
			continue;
		}

		switch (limit) {
		case FT_LOOKUP_LIMIT_NONE:
			key_value = *(iter_key++);
			break;
		case FT_LOOKUP_LIMIT_FIRST:
			key_value = input_key[level - 1];
			break;
		case FT_LOOKUP_LIMIT_LAST:
			if ((size_t) level <= iter->prefix_len)
				key_value = input_key[level - 1];
			else
				key_value = 0xff;
			break;
		}
		/*
		 * Record ordinal_key[level - 1] BEFORE the NULL-break so the
		 * going-up phase has the dispatch byte even for a dead-end
		 * descent.  The parent-pointer walk keys off ordinal_key
		 * (iter_key desyncs once level steps by span > 1), so this
		 * must be set regardless of whether descent continues.
		 */
		if (keep_ordinal)
			ordinal_key[level - 1] = key_value;
		{
			unsigned int rewind;

			/*
			 * Surgical re-anchor on a skip-compressed mismatch (no
			 * spin on a frozen slot).  rewind > 0: a concurrent
			 * chain-merge moved the encoded position shallower;
			 * re-descend the fixed key path from the root, exactly
			 * like the fast-path fallback above.
			 */
			node_flag = ft_node_get_nth_reanchor(ft, node_flag,
					key_value, &rewind);
			if (caa_unlikely(rewind))
				FT_INEQ_RESTART_FROM_ROOT(FT_INEQ_RESTART_DESCENT);
		}
		if (!node_flag) {
			FT_TP(slowpath_step, (int) level, key_value,
				(const void *) node_flag, 1);
			break;
		}
		/*
		 * The child established at @level (span 1).  A leaf is not
		 * kept: @up_node stays its dispatcher, so the climb does not
		 * read the leaf's parent again (see the fast path's leaf arm).
		 */
		if (!ft_node_external(node_flag)) {
			up_node = node_flag;
			up_node_lo = level;
		}
		FT_TP(slowpath_step, (int) level, key_value,
			(const void *) node_flag, 0);
		dbg_printf("cds_ft_lookup_inequality iter key lookup %u finds node_flag %p\n",
				(unsigned int) key_value, node_flag);
		if (ft_node_external(node_flag))
			break;
	}

	/*
	 * The slow-path traversal has freshly populated the iterator
	 * path.  Capture a grace-period snapshot so that subsequent
	 * check() calls can validate this new path.  The fast path
	 * (goto post_traversal above) skips this: its cached path was
	 * already validated by iter_debug_path_check().
	 */
	iter_debug_path_snapshot(iter);

post_traversal:
	FT_TP(post_traversal, (int) mode, (int) level,
		(const void *) node_flag);
	ft_delay_reader();
	/*
	 * If the descent consumed the whole key, normalize @level to the
	 * end-of-key depth (key_depth - 1) BEFORE the equal-match check below.
	 *
	 * At the end of the key, the loop stops in one of two ways:
	 *  - it breaks on an external leaf, with level == key_depth - 1;
	 *  - the key terminates on an INTERNAL node, and level reaches
	 *    key_depth.  The loop overshoots by one.
	 *
	 * Such an internal node may hold the key as a prefix-key external (it
	 * also has a longer-key subtree).  It is then the exact match.  The
	 * LE/GE arm's ft_node_internal branch returns its external_nodes.
	 * Without this normalization that arm is skipped, and the exact
	 * prefix-key match is missed.  This is the non-compressed analogue of
	 * the compressed full-match handled in the slow-path loop above.
	 */
	if (level >= key_depth)
		level = key_depth - 1;
	switch (mode) {
	case FT_LOOKUP_LE:
	case FT_LOOKUP_GE:
		if (level == key_depth - 1) {
			struct cds_ft_node *external_nodes;

			if (ft_node_internal(node_flag)) {
				struct cds_ft_metadata *metadata;
				const struct cds_ft_type *type = &ft_types[ft_node_type(node_flag)];

				metadata = cds_ft_item_to_metadata_fast(ft_node_ptr(node_flag), type->order);
				external_nodes = ft_dereference_external(metadata->external_nodes);
			} else if (ft_node_compressed(node_flag)) {
				struct cds_ft_metadata *metadata =
					cds_ft_item_to_metadata(ft_node_ptr(node_flag));
				external_nodes = ft_dereference_external(metadata->external_nodes);
			} else {
				external_nodes = (struct cds_ft_node *) node_flag;
			}
			if (external_nodes) {
				/*
				 * End of key lookup succeeded.  We got an
				 * equal match.
				 *
				 * The result key equals the search key.  For
				 * LIMIT_NONE and LIMIT_FIRST that is the input,
				 * read in place from iter_key(iter).  So the
				 * copy is a no-op self-copy unless a separate
				 * buffer is in use.
				 *
				 * For LIMIT_LAST the search key is the scope
				 * prefix, then 0xff up to @key_len.  Only the
				 * prefix is in the input.  So copy the prefix
				 * and write the 0xff bytes.
				 *
				 * memmove: @input_key may be the up-walk key
				 * at this same buffer's TAIL (iter_key +
				 * key_off), which the front write overlaps.
				 */
				size_t in_len = limit == FT_LOOKUP_LIMIT_LAST ?
					iter->prefix_len : key_len;

				iter->key_len = key_len;
				iter->key_off = 0;
				if (!ft_speculative_keycopy(ft, external_nodes,
						iter_key(iter), (ssize_t) key_len)) {
					if (input_key != iter_key(iter))
						memmove(iter_key(iter), input_key, in_len);
					memset(iter_key(iter) + in_len, 0xff,
						key_len - in_len);
				}
				iter->node = external_nodes;
				iter->cache_valid = true;
				iter_debug_path_update(iter);
				iter->path_len = level + 1;
				iter->status = CDS_FT_STATUS_OK;
				goto end;
			}
		}
		break;
	case FT_LOOKUP_LT:
	case FT_LOOKUP_GT:
		break;
	default:
		assert(0);
	}

	/*
	 * LE/LT dead-ended at an external LEAF that is a PROPER PREFIX of the
	 * search key.  The descent matched the leaf's whole key (depth @level)
	 * but the search key is longer, so leaf_key < search_key.
	 *
	 * The leaf is the largest key <= the search key:
	 *  - A leaf has no extensions.  So no key lies strictly between it and
	 *    the search key on this path.
	 *  - It is larger than any left-sibling branch, which diverges at a
	 *    smaller byte.
	 *
	 * going_up skips external leaves: it only returns the external_nodes
	 * of internal/compressed nodes.  So return the leaf here.
	 *
	 * This is only the proper-prefix case.  The exact-length match
	 * (@level == key_depth - 1) is already handled by the LE/GE arm above
	 * for LE.  For LT, strictness excludes it.
	 *
	 * node_flag may be NULL here (the descent's empty-slot break).
	 * ft_node_external() also matches NULL.  That is a mid-key dead-end,
	 * NOT a proper-prefix leaf.  Fall through to going_up, which
	 * backtracks to the nearest lesser key.
	 *
	 * Scoped traversal: a leaf above the scope prefix (level < prefix_len)
	 * is outside the scope.  The scope guard before descend_children
	 * answers NOT_FOUND for it.
	 *
	 * LIMIT_LAST takes this arm too.  Its search key is the scope prefix
	 * padded with 0xff up to the maximum key length.  A leaf whose key is
	 * the prefix followed only by 0xff bytes is a proper prefix of that
	 * search key, and it is the greatest key in the scope.  Left to
	 * going_up, it was skipped for the next smaller key.
	 */
	if ((mode == FT_LOOKUP_LE || mode == FT_LOOKUP_LT) &&
			node_flag && ft_node_external(node_flag) &&
			level >= (ssize_t) iter->prefix_len &&
			level < key_depth - 1) {
		int j;

		assert(level <= (int) ft->group->max_key_len);
		iter->key_len = level;
		iter->key_off = 0;
		if (!keep_ordinal)
			ft_speculative_keycopy_unconditional(ft,
				(const struct cds_ft_node *) ft_node_ptr(node_flag),
				iter_key(iter), level);
		else if (!ft_speculative_keycopy(ft,
				(const struct cds_ft_node *) ft_node_ptr(node_flag),
				iter_key(iter), level)) {
			for (j = 0; j < level; j++)
				iter_key(iter)[j] = ordinal_key[j];
		}
		iter->node = (struct cds_ft_node *) ft_node_ptr(node_flag);
		iter->cache_valid = true;
		iter_debug_path_update(iter);
		iter->path_len = level + 1;
		iter->status = CDS_FT_STATUS_OK;
		goto end;
	}

	/*
	 * For GE/GT: if the descent completed and the node at end-of-key
	 * is internal, any descendant key is strictly longer and therefore
	 * strictly greater. Skip backtracking and descend into children
	 * directly.
	 *
	 * For GE, the post-traversal above already returned if the node
	 * had external_nodes (the equal match). Reaching this point means
	 * no equal match exists, so descendant keys are the closest >=.
	 *
	 * For GT, the skip_eq_external_nodes flag (set below) will
	 * prevent the minmax descent from returning this node's own
	 * external_nodes (which are the equal match, not GT).
	 *
	 * LE/LT do not need this.  Their upward backtracking already
	 * checks external_nodes at each internal node going up.  That is
	 * the correct direction to find shorter (lesser) prefix keys.
	 */
	if ((mode == FT_LOOKUP_GT || mode == FT_LOOKUP_GE) &&
			!ft_node_external(node_flag))
		goto descend_children;

	/*
	 * LE/LT, relational (LIMIT_NONE), with the search key exhausted at or
	 * above the prefix boundary.  This is one of:
	 *  - the empty key (level == prefix_len == 0);
	 *  - a query equal to the scope prefix.
	 *
	 * The going-up loop below would not run: there is no shorter key to
	 * back-track to.  Control would fall through to descend_children and
	 * wrongly return the subtree MAX.
	 *
	 * No key is strictly less than the boundary.  The only <= match is the
	 * boundary node's own external_nodes.  LE returns them.  LT excludes
	 * them.  Otherwise the result is NOT_FOUND.
	 *
	 * LIMIT_FIRST/LAST want the subtree min/max here, so they are excluded.
	 */
	if (limit == FT_LOOKUP_LIMIT_NONE &&
			(mode == FT_LOOKUP_LE || mode == FT_LOOKUP_LT) &&
			level <= (ssize_t) iter->prefix_len && node_flag &&
			!ft_node_external(node_flag)) {
		struct cds_ft_node *ext = NULL;

		if (mode == FT_LOOKUP_LE) {
			struct cds_ft_metadata *m;

			if (ft_node_compressed(node_flag))
				m = cds_ft_item_to_metadata(ft_node_ptr(node_flag));
			else
				m = cds_ft_item_to_metadata_fast(ft_node_ptr(node_flag),
					ft_types[ft_node_type(node_flag)].order);
			ext = ft_dereference_external(m->external_nodes);
		}
		if (ext) {
			int j;

			iter->key_len = iter->prefix_len;
			iter->key_off = 0;
			if (!keep_ordinal)
				ft_speculative_keycopy_unconditional(ft, ext,
					iter_key(iter), (ssize_t) iter->prefix_len);
			else if (!ft_speculative_keycopy(ft, ext, iter_key(iter),
					(ssize_t) iter->prefix_len)) {
				for (j = 0; j < (int) iter->prefix_len; j++)
					iter_key(iter)[j] = ordinal_key[j];
			}
			iter->node = ext;
		} else {
			iter->node = NULL;
		}
		iter->cache_valid = true;
		iter_debug_path_update(iter);
		iter->path_len = iter->prefix_len + 1;
		iter->status = ext ? CDS_FT_STATUS_OK : CDS_FT_STATUS_NOT_FOUND;
		goto end;
	}

going_up:
	/* Ensure iter_key is exactly at the position matching the level we stopped at. */
	iter_key = input_key + level;

	/*
	 * Find highest value left/right of current node.
	 *  1. Start at current level.
	 *  2. If we cannot find any key left/right of ours, go one level
	 *     up and seek highest value left/right of current
	 *     (recursively).
	 *  3. When we find one, get the rightmost/leftmost child of its
	 *     rightmost/leftmost child (recursively).
	 *
	 * Prefix-scoped traversal: backtracking stops at
	 * iter->prefix_len instead of 0, confining the search to the
	 * prefix subtree. When prefix_len == 0 this is identical to
	 * the original behavior.
	 */
	switch (mode) {
	case FT_LOOKUP_LE:
	case FT_LOOKUP_LT:
		dir = FT_LEFT;
		break;
	case FT_LOOKUP_GE:
	case FT_LOOKUP_GT:
		dir = FT_RIGHT;
		break;
	default:
		assert(0);
	}
	/*
	 * Parent-pointer going-up cursor.  Two nodes are obtained via live
	 * back-pointer reads:
	 *  - the node at @level;
	 *  - the dispatcher at @level-1, which is scanned for a sibling.
	 * These reads may observe a fresher version than the descent
	 * snapshot.  This is intentional (freshness) and semantically valid.
	 *
	 * Anchor on @up_parent = node at depth @level-1.  It is always valid
	 * for level > prefix_len, because the descent filled it.
	 * Node-at-level is not: it is NULL on a dead-end descent.
	 * @up_parent_lo is the shallowest depth @up_parent covers (> 1 for a
	 * compressed run).
	 *
	 * The loop decrements @level.  Once @level-1 drops below
	 * @up_parent_lo, climb @up_parent to its own parent via
	 * ft_get_parent_rcu.  The climb accumulates the span: cn->len for a
	 * compressed node, 1 for an internal node.
	 *
	 * @up_node (node at @level) is carried from the previous iteration's
	 * @up_parent, the node we just climbed past.  So it is never derived
	 * by dereferencing a possibly-NULL node-at-level.  It is read only
	 * inside the LE/LT block below, which the first iteration
	 * (going_up == false) skips.
	 */
	{	/* Scope the going-up cursor locals so they fall out of scope before descend_children/end (avoids -Wjump-misses-init false positives). */
		struct cds_ft_inode_flag *up_parent;
		ssize_t up_parent_lo;
		bool up_first = true;

		/*
		 * Climb @up_node (the deepest live node the descent
		 * established) up to the node covering the going-up @level.
		 * The climb is needed for two reasons:
		 *  - the end-of-key adjustment may have knocked the loop
		 *    @level back by one;
		 *  - a compressed run spans several levels.
		 * @up_node is then node-at-level.  The LE/LT block reads it
		 * and the loop carries it.
		 */
		while (level < up_node_lo) {
			struct cds_ft_inode_flag *gp;

			if (wit)		/* the climb */
				ft_witness_visit(wit, ft_node_ptr(up_node));
			FT_INEQ_STEP_HOOK(FT_INEQ_HOOK_CLIMB, up_node);
			gp = ft_get_parent_rcu(ft, up_node);
			if (caa_unlikely(!gp))
				FT_INEQ_CLIMB_TORN();

			up_node_lo -= ft_node_compressed(gp) ?
				(ssize_t) ft_compressed_node_ptr(gp)->len : 1;
			up_node = gp;
		}
		/*
		 * Derive @up_parent = node at @level-1 (the dispatcher
		 * scanned for a sibling).
		 *
		 * If @up_node already covers @level-1, it IS the dispatcher.
		 * It is then one of:
		 *  - a compressed run.  It has no within-span sibling, and
		 *    the !ft_node_internal test below skips it.
		 *  - a dead-end whose dispatcher we never descended past.
		 *
		 * Otherwise the dispatcher is @up_node's parent, one depth
		 * shallower (parenthood is by slot).
		 */
		if (up_node_lo <= level - 1) {
			up_parent = up_node;
			up_parent_lo = up_node_lo;
		} else {
			FT_INEQ_STEP_HOOK(FT_INEQ_HOOK_CLIMB, up_node);
			up_parent = ft_get_parent_rcu(ft, up_node);
			if (caa_unlikely(!up_parent &&
					level > (ssize_t) iter->prefix_len))
				FT_INEQ_CLIMB_TORN();
			up_parent_lo = (up_parent && ft_node_compressed(up_parent)) ?
				level - (ssize_t) ft_compressed_node_ptr(up_parent)->len :
				level - 1;
		}
		for (; level > (ssize_t) iter->prefix_len; level--) {
			uint8_t key_value;

			ft_delay_reader();
			if (!up_first) {
				/*
				 * Climbed one level (level-- since last
				 * iter).  The old dispatcher becomes the new
				 * node-at-level.  The new dispatcher is its
				 * parent once we cross below its span.
				 */
				up_node = up_parent;
				if (level - 1 < up_parent_lo) {
					struct cds_ft_inode_flag *gp;

					FT_INEQ_STEP_HOOK(FT_INEQ_HOOK_CLIMB,
						up_parent);
					gp = ft_get_parent_rcu(ft, up_parent);

					if (caa_unlikely(!gp))
						FT_INEQ_CLIMB_TORN();
					up_parent_lo -= ft_node_compressed(gp) ?
						(ssize_t) ft_compressed_node_ptr(gp)->len : 1;
					up_parent = gp;
				}
			}
			up_first = false;
			/*
			 * Return external node if trying to find LE/LT
			 * inequality and encountering an external node when
			 * going upward.
			 */
			if (going_up && dir == FT_LEFT &&
			    !ft_node_external(up_node)) {
				struct cds_ft_metadata *metadata;

				if (ft_node_compressed(up_node))
					metadata = cds_ft_item_to_metadata(
						ft_node_ptr(up_node));
				else {
					const struct cds_ft_type *type = &ft_types[ft_node_type(up_node)];
					metadata = cds_ft_item_to_metadata_fast(
						ft_node_ptr(up_node),
						type->order);
				}
				{
				struct cds_ft_node *external_nodes = ft_dereference_external(metadata->external_nodes);

				if (external_nodes) {
					int j;

					/* A leaf past the key length: see FT_INEQ_CLIMB_TORN. */
					if (caa_unlikely(level >
							(int) ft->group->max_key_len))
						FT_INEQ_CLIMB_TORN();
					iter->key_len = level;
					iter->key_off = 0;
					if (!keep_ordinal)
						ft_speculative_keycopy_unconditional(ft,
							external_nodes, iter_key(iter), level);
					else if (!ft_speculative_keycopy(ft, external_nodes,
							iter_key(iter), level)) {
						for (j = 0; j < level; j++)
							iter_key(iter)[j] = ordinal_key[j];
					}
					iter->node = external_nodes;
					iter->cache_valid = true;
					iter_debug_path_update(iter);
					iter->path_len = level + 1;
					iter->status = CDS_FT_STATUS_OK;
					goto end;
				}
				}
			}

			switch (limit) {
			case FT_LOOKUP_LIMIT_NONE:
				/*
				 * Read the key byte only where the scan below
				 * uses it.  Off the key (off_key_level), the
				 * scan reads ordinal_key.  Inside a run, there
				 * are no siblings to scan.  There the level can
				 * be past the key length.  An up-walk fills the
				 * key at the tail of the buffer (@key_off), so
				 * the byte can then be past the end of the
				 * buffer.
				 */
				--iter_key;
				key_value = (level < off_key_level &&
						ft_node_internal(up_parent)) ?
					*iter_key : 0;
				break;
			case FT_LOOKUP_LIMIT_FIRST:
				key_value = input_key[level - 1];
				break;
			case FT_LOOKUP_LIMIT_LAST:
				if ((size_t) level <= iter->prefix_len)
					key_value = input_key[level - 1];
				else
					key_value = 0xff;
				break;
			}
			/*
			 * Standard sibling lookup. Parent is level - 1. We are
			 * looking for sibling of the byte at ordinal_key[level - 1].
			 * Skip levels where the path entry is not an internal node
			 * (compressed or external entries from compressed path
			 * traversal have no siblings).
			 */
			if (!ft_node_internal(up_parent)) {
				FT_TP(ineq_going_up_step, level,
					(const void *) up_parent,
					0, (uint8_t) key_value);
				going_up = true;
				continue;
			}
			/*
			 * OFF-KEY LEVEL: the traversal already left the
			 * search key here.  It took a sibling, or a min/max
			 * step of the descend_children descent.  So the key
			 * names a branch behind us.  Scan from the byte
			 * actually taken instead.  ft_node_get_leftright is
			 * strictly ordered, so it then returns the next
			 * branch and the scan always advances.
			 *
			 * Placed after the non-internal skip, not before:
			 *  - Only a level that scans needs an origin.
			 *  - Only such a level is guaranteed to HAVE the
			 *    byte.  It is the level whose internal parent a
			 *    scan dispatched through.  That is where the two
			 *    byte-record slots write.
			 *
			 * Under @use_keycopy, ordinal_key may lack the byte of
			 * a level inside a run.  The min/max descent does not
			 * record the bytes of a run when it follows a skip
			 * pointer, or when it passes fill_ordinal false to
			 * ft_inequality_minmax_compressed().  At rest such a
			 * level takes the skip above.  But a writer can split
			 * the run after the descent read it.  The level is
			 * then an internal node which the descent never saw.
			 * So under @use_keycopy, scan from the incoming byte
			 * of @up_node, the node the climb came from.  That
			 * byte is its slot in @up_parent
			 * (ft_ineq_climb_child_byte()).  A leaf has no
			 * incoming byte, and @up_node == @up_parent means the
			 * climb did not come up from a child of @up_parent.
			 * Both keep ordinal_key.
			 *
			 * The switch above still runs on every level.  It
			 * carries the LIMIT_NONE iter_key back-step, which
			 * the shallower, on-key levels of this same climb
			 * read.
			 */
			if (caa_unlikely(level >= off_key_level)) {
				if (use_keycopy && up_node != up_parent &&
						!ft_node_external(up_node))
					key_value = ft_ineq_climb_child_byte(ft,
							up_node);
				else
					key_value = ordinal_key[level - 1];
			}
			node_flag = ft_node_get_leftright(ft, up_parent, key_value,
					&ordinal_key[level - 1],
					dir, true /* validate_lookup */);
	#ifdef FEATURE_FT_SKIP_COMPRESSED
			/*
			 * Fill path only (!use_keycopy): a skip-encoded sibling must be
			 * resolved to fill ordinal_key.  Re-anchor the scanned parent on
			 * the live structure via the child's parent chain and re-scan it
			 * (the single skip concurrency mechanism), rather than spin.
			 * @rewind > 0 (merge) means the parent merged shallower: re-descend
			 * from the root (FT_INEQ_RESTART_FROM_ROOT).
			 * ft_skip_reanchor never returns NULL on a well-formed trie.
			 *
			 * Under use_keycopy the skip-encoded sibling is left
			 * raw.  The descend_children skip-follow follows it,
			 * and the leaf copy supplies the spanned bytes.  So
			 * no re-anchor is needed here.
			 */
			while (!use_keycopy && node_flag &&
					caa_unlikely(ft_node_skip_compressed(node_flag))) {
				unsigned int rewind;
				struct cds_ft_inode_flag *at_pos;
				struct cds_ft_inode_flag *anchor;

				FT_INEQ_STEP_HOOK(FT_INEQ_HOOK_REANCHOR, node_flag);
				anchor = ft_skip_reanchor(ft, node_flag, &rewind,
						&at_pos);

				if (caa_unlikely(!anchor))
					FT_INEQ_CLIMB_TORN();	/* a stale slot */
				if (caa_likely(rewind == 0)) {
					/*
					 * Surgical: @at_pos is the live
					 * resolved sibling at this depth.
					 * A re-scan of @anchor for the
					 * unchanged dispatch byte
					 * ordinal_key[level - 1] would find
					 * it.  The ft_node_get_leftright
					 * above already recorded the sibling
					 * byte.  So use @at_pos directly
					 * instead of re-scanning.  Keep the
					 * path's parent entry live.
					 */
					node_flag = at_pos;
					break;
				}
				/* A merge: see FT_INEQ_RESTART_FROM_ROOT. */
				FT_INEQ_RESTART_FROM_ROOT(FT_INEQ_RESTART_GOING_UP);
			}
	#endif
			if (keep_ordinal)
				dbg_printf("cds_ft_lookup_inequality find sibling from %u at %u finds node_flag %p\n",
						(unsigned int) key_value, (unsigned int) ordinal_key[level - 1],
						node_flag);
			else
				dbg_printf("cds_ft_lookup_inequality find sibling from %u finds node_flag %p\n",
						(unsigned int) key_value, node_flag);
			/* If found left/right sibling, find rightmost/leftmost child. */
			if (node_flag) {
				/* Record the sibling in the path. */
				/*
				 * Seed the cursor at the found sibling
				 * (depth @level, its shallow boundary)
				 * before descend_children -> minmax.  If
				 * the first minmax step reads a node with no
				 * child (see the empty-node case below), it
				 * re-enters going-up with the cursor live.
				 */
				up_node = node_flag;
				up_node_lo = level;
				/*
				 * The sibling is this traversal's own
				 * branch, not the search key's.  From here
				 * down, a later climb scans from ordinal_key.
				 */
				if (level < off_key_level)
					off_key_level = level;
				/*
				 * Reaching a sibling IS backtracking: up to
				 * the parent, then over to a
				 * strictly-greater/lesser sibling subtree.
				 * This holds even when the sibling is found
				 * on the first iteration without climbing
				 * further.
				 *
				 * Mark @going_up so the minmax descent below
				 * does NOT set skip_eq_external_nodes.  The
				 * sibling subtree's first external_nodes is
				 * a different prefix key (strictly greater
				 * for GT).  It is not the search key's equal
				 * match, so it must not be skipped.
				 *
				 * Without this, GT into an immediate sibling
				 * whose subtree root is a prefix key skips
				 * that prefix key entirely.  Example:
				 * next("y") with keys "z" < "zz1".
				 */
				going_up = true;
				if (keep_ordinal)
					FT_TP(ineq_going_up_step, level,
						(const void *) up_parent,
						1, ordinal_key[level - 1]);
				else
					FT_TP(ineq_going_up_step_nokey, level,
						(const void *) up_parent, 1);
				break;
			}
			FT_TP(ineq_going_up_step, level,
				(const void *) up_parent,
				0, (uint8_t) key_value);
			going_up = true;
		}

		/*
		 * Prefix-scoped traversal: if backtracking exhausted the
		 * scope without finding a sibling, handle the prefix
		 * boundary.
		 *
		 * For LE/LT the prefix key itself (shorter than the search
		 * key) may be the closest match: return its external_nodes
		 * if present.
		 *
		 * For GE/GT no key within the scope satisfies the inequality.
		 *
		 * When going_up is false (e.g. LIMIT_FIRST/LIMIT_LAST
		 * reaching the prefix node without backtracking), we fall
		 * through to the downward min/max search below.
		 */
		if (going_up && level == (ssize_t) iter->prefix_len) {
			if (dir == FT_LEFT) {
				/*
				 * Node at prefix_len is the going-up cursor's
				 * @up_parent.  It is obtained via a live
				 * back-pointer read.
				 *
				 * This block is reached only via normal loop
				 * exit: no sibling was found while
				 * backtracking down to prefix_len.  The last
				 * iteration ran at level == prefix_len + 1,
				 * with the invariant:
				 *   up_parent == node at level - 1
				 *             == node at prefix_len.
				 */
				struct cds_ft_inode_flag *pfx_flag = up_parent;

				if (!ft_node_external(pfx_flag)) {
					struct cds_ft_metadata *metadata;

					if (ft_node_compressed(pfx_flag))
						metadata = cds_ft_item_to_metadata(
							ft_node_ptr(pfx_flag));
					else {
						const struct cds_ft_type *type =
							&ft_types[ft_node_type(pfx_flag)];
						metadata = cds_ft_item_to_metadata_fast(
							ft_node_ptr(pfx_flag),
							type->order);
					}
					struct cds_ft_node *external_nodes =
						ft_dereference_external(metadata->external_nodes);

					if (external_nodes) {
						int j;

						iter->key_len = iter->prefix_len;
						iter->key_off = 0;
						if (!keep_ordinal)
							ft_speculative_keycopy_unconditional(ft,
								external_nodes, iter_key(iter),
								(ssize_t) iter->prefix_len);
						else if (!ft_speculative_keycopy(ft, external_nodes,
								iter_key(iter),
								(ssize_t) iter->prefix_len)) {
							for (j = 0; j < (int) iter->prefix_len; j++)
								iter_key(iter)[j] = ordinal_key[j];
						}
						iter->node = external_nodes;
						iter->cache_valid = true;
						iter_debug_path_update(iter);
						iter->path_len = iter->prefix_len + 1;
						iter->status = CDS_FT_STATUS_OK;
						goto end;
					}
				}
			}
			iter->node = NULL;
			iter->cache_valid = true;
			iter_debug_path_update(iter);
			iter->path_len = iter->prefix_len + 1;
			iter->status = CDS_FT_STATUS_NOT_FOUND;
			goto end;
		}
	}

	/*
	 * Fall-through dead-end within the scope prefix.  The descent broke
	 * on an empty slot at level <= prefix_len: the prefix path itself
	 * does not exist.  The going-up loop above is bounded at prefix_len.
	 * So it never ran, and the going_up NOT_FOUND arm did not trigger.
	 *
	 * descend_children below would misread the NULL (tag 0) as an
	 * external-node match and return OK with iter->node == NULL.  No key
	 * with the scope prefix exists: report NOT_FOUND.
	 *
	 * Every `goto descend_children` jumps past this guard with a non-NULL
	 * @node_flag.  Only the fall-through path can carry NULL.
	 */
	if (!node_flag) {
		iter->node = NULL;
		iter->cache_valid = true;
		iter_debug_path_update(iter);
		iter->path_len = iter->prefix_len + 1;
		iter->status = CDS_FT_STATUS_NOT_FOUND;
		goto end;
	}

	/*
	 * Scope guard: the descent stopped on an external leaf at or above
	 * the scope prefix.  The going-up loop is bounded at prefix_len, so
	 * it did not run.  descend_children below would return this leaf.
	 *
	 * - level < prefix_len: the leaf's key is shorter than the scope
	 *   prefix.  It is outside the scope.
	 * - level == prefix_len: the leaf's key is the scope prefix.  It is
	 *   the only key in the scope.  LIMIT_FIRST and LIMIT_LAST return it
	 *   below.  For a relational lookup, the arms above already returned
	 *   it when it satisfies the inequality.
	 *
	 * In the other cases no key in the scope matches: report NOT_FOUND.
	 * A sibling found by the going-up loop is deeper than prefix_len, so
	 * it never reaches this guard.
	 */
	if (!(use_keycopy && ft_node_skip_compressed(node_flag)) &&
			ft_node_external(node_flag) &&
			(level < (ssize_t) iter->prefix_len ||
			 (level == (ssize_t) iter->prefix_len &&
			  limit == FT_LOOKUP_LIMIT_NONE))) {
		iter->node = NULL;
		iter->cache_valid = true;
		iter_debug_path_update(iter);
		iter->path_len = iter->prefix_len + 1;
		iter->status = CDS_FT_STATUS_NOT_FOUND;
		goto end;
	}

descend_children:
	/*
	 * A skip-encoded sibling may be carried over from going_up
	 * (use_keycopy).  The loop's skip-follow below resolves it.  It is
	 * not tested as external here: its tag bits would otherwise be
	 * misread as an external node.
	 */
	if (!(use_keycopy && ft_node_skip_compressed(node_flag))
			&& ft_node_external(node_flag)) {
		int j;

		/* A leaf past the key length: see FT_INEQ_CLIMB_TORN. */
		if (caa_unlikely(level > (int) ft->group->max_key_len))
			FT_INEQ_CLIMB_TORN();
		iter->key_len = level;
		iter->key_off = 0;
		if (!keep_ordinal)
			ft_speculative_keycopy_unconditional(ft,
				(const struct cds_ft_node *) ft_node_ptr(node_flag),
				iter_key(iter), level);
		else if (!ft_speculative_keycopy(ft,
				(const struct cds_ft_node *) ft_node_ptr(node_flag),
				iter_key(iter), level)) {
			for (j = 0; j < level; j++)
				iter_key(iter)[j] = ordinal_key[j];
		}
		iter->node = (struct cds_ft_node *) ft_node_ptr(node_flag);
		iter->cache_valid = true;
		iter_debug_path_update(iter);
		iter->path_len = level + 1;
		iter->status = CDS_FT_STATUS_OK;
		goto end;
	}

	level++;

	/*
	 * The min/max descent below picks its own branch at every level it
	 * reaches, so all of them are off-key.  A descent can be entered
	 * straight from the key walk: GE/GT past the end of the key, or a
	 * compressed divergence.  It has then taken no sibling.  A compressed
	 * divergence has already marked the shallower level where the key left
	 * the run.
	 */
	if (level < off_key_level)
		off_key_level = level;

	/*
	 * From this point, we are guaranteed to be able to find a
	 * "lower than"/"greater than" match. ft_attach_node() and
	 * ft_detach_node() both guarantee that it is not possible for a
	 * lookup to reach a dead-end.
	 */

	/*
	 * Find rightmost/leftmost child of rightmost/leftmost child
	 * (recursively).
	 *
	 * skip_eq_external_nodes: set when the minmax descent is entered
	 * without backtracking (going_up == false) and the mode is
	 * strictly GT.  The external_nodes at the first node are then at
	 * the same position as the search key: equal, not strictly
	 * greater.  Skip them on the first iteration so the descent
	 * continues to a proper child.
	 */
	/*
	 * ☠ @descended_past_key is the third case, and leaving it out SKIPPED A
	 * LIVE KEY.  The skip is only correct when this node's external_nodes
	 * sit AT the search key.  That holds for:
	 *  - the end-of-key stop;
	 *  - the compressed FULL MATCH that lands on cn->child.
	 *
	 * After a compressed DIVERGENCE the descent is already strictly past
	 * the key.  The first node's external_nodes are then the GT answer.
	 * Skipping them returns the next key instead.  Example:
	 * cds_ft_lookup_gt("aa") over {"ab","abb"} answered "abb".
	 *
	 * ft_inequality_compressed() had cleared the flag on that path.  This
	 * assignment used to overwrite the answer.
	 */
	skip_eq_external_nodes = (!going_up && !descended_past_key &&
			mode == FT_LOOKUP_GT);
	switch (mode) {
	case FT_LOOKUP_LE:
	case FT_LOOKUP_LT:
		dir = FT_RIGHTMOST;
		break;
	case FT_LOOKUP_GE:
	case FT_LOOKUP_GT:
		dir = FT_LEFTMOST;
		break;
	default:
		assert(0);
	}
	/*
	 * Handle the root of a group whose maximum key length is 0 here: the
	 * loop below runs no iteration at that depth (max_tree_depth is 1).
	 * The root has no child there.  Do what the loop does for such a node.
	 * A leftmost descent returns the root's NIL key, unless
	 * skip_eq_external_nodes skips it.  Any other descent goes up.
	 */
	if (caa_unlikely(level >= (int) ft->group->max_tree_depth)) {
		if (dir == FT_LEFTMOST && !skip_eq_external_nodes &&
				ft_node_internal(node_flag)) {
			const struct cds_ft_type *type = &ft_types[ft_node_type(node_flag)];
			struct cds_ft_metadata *metadata = cds_ft_item_to_metadata_fast(
					ft_node_ptr(node_flag), type->order);

			ret_node = ft_dereference_external(metadata->external_nodes);
			if (ret_node) {
				level--;
				goto found_minmax;
			}
		}
		level--;
		going_up = true;
		goto going_up;
	}
	for (; level < (int) ft->group->max_tree_depth; level++) {
		if (wit)			/* the sibling descent */
			ft_witness_visit(wit, ft_node_ptr(node_flag));
		FT_INEQ_STEP_HOOK(FT_INEQ_HOOK_MINMAX, node_flag);
#ifdef FEATURE_FT_SKIP_COMPRESSED
		/*
		 * Skip-encoded compressed child: follow it directly without
		 * reading the compressed node.
		 *
		 * The spanned length is in the pointer's upper bits
		 * (ft_skip_len == cn->len).  So this reproduces the level
		 * advance of ft_inequality_minmax_compressed exactly.  The
		 * only thing dropped is the ordinal_key span fill.  The
		 * leaf-key copy supplies those bytes for the result.
		 *
		 * A skip-compressed node cannot carry external_nodes: that
		 * is a terminating fork, which the encoding cannot express.
		 * So nothing terminates inside the span, and no min/max
		 * candidate is skipped.
		 *
		 * Resolving here, at the loop top, also keeps the external /
		 * internal tests below from misreading the skip pointer's
		 * tag bits.
		 */
		if (use_keycopy && caa_unlikely(ft_node_skip_compressed(node_flag))) {
			level += (ssize_t) ft_skip_len(node_flag) - 1;
			node_flag = ft_skip_child_ptr(node_flag);
			skip_eq_external_nodes = false;
			up_node = node_flag;	/* live child below the span */
			up_node_lo = level;
			/*
			 * Mirror ft_inequality_minmax_compressed:
			 *  - An external child is the leaf at the span end.
			 *    Break with @level already at the key length
			 *    (no loop level++).
			 *  - An internal child continues the descent (the
			 *    loop level++ lands on it).
			 */
			if (ft_node_external(node_flag))
				break;
			continue;
		}
#endif
		/*
		 * Return external node associated to internal node if
		 * trying to find GE/GT inequality and encountering an
		 * external node when going downward.
		 */
		if (dir == FT_LEFTMOST && ft_node_internal(node_flag)
				&& !skip_eq_external_nodes) {
			const struct cds_ft_type *type = &ft_types[ft_node_type(node_flag)];
			struct cds_ft_metadata *metadata = cds_ft_item_to_metadata_fast(
					ft_node_ptr(node_flag), type->order);
			struct cds_ft_node *external_nodes = ft_dereference_external(metadata->external_nodes);

			if (external_nodes) {
				ret_node = external_nodes;
				level--;
				goto found_minmax;
			}
		}
		/* Return external node. */
		if (ft_node_external(node_flag))
			break;
		/*
		 * Resolve a skip-encoded node to its compressed form.
		 *  - Under use_keycopy this is a no-op: skip pointers were
		 *    already followed at the loop top.
		 *  - On the fill path it converts a skip pointer, so that
		 *    the compressed handler can read cn->key_bytes.
		 */
		node_flag = ft_resolve_skip_compressed(ft, node_flag);
		/*
		 * Compressed node: traverse the compressed path to reach the
		 * child, filling ordinal_key.  Under use_keycopy this is only
		 * the regular (non-skip-encoded) form, for spans longer than
		 * FT_SKIP_LEN_MAX.  The fill is then harmless: the result key
		 * comes from the leaf copy.
		 */
		if (ft_node_compressed(node_flag)) {
			enum ft_descent_action act;

			/* The same check as for a run of the descent by key. */
			if (caa_unlikely(level - 1 +
					(ssize_t) ft_compressed_node_ptr(node_flag)->len >
					(ssize_t) ft->group->max_key_len))
				FT_INEQ_CLIMB_TORN();
			act = ft_inequality_minmax_compressed(
				&node_flag, &level, &ret_node,
				&skip_eq_external_nodes,
				ordinal_key, dir, keep_ordinal);
			if (act == FT_DESCENT_FOUND_MINMAX)
				goto found_minmax;
			if (act == FT_DESCENT_BREAK)
				break;
			assert(act == FT_DESCENT_CONTINUE);
			up_node = node_flag;	/* minmax cn->child at the advanced @level */
			up_node_lo = level;
			continue;
		}
		skip_eq_external_nodes = false;
		FT_MINMAX_EMPTY_COUNT_PREP(node_flag);
		node_flag = ft_node_get_minmax(ft, node_flag,
				&ordinal_key[level - 1], dir,
				true /* validate_lookup */);
		if (caa_unlikely(!node_flag))
			FT_MINMAX_EMPTY_COUNT();
		/*
		 * Prefetch the min/max child's body for the next iteration's
		 * scan.
		 *
		 * ft_maybe_prefetch fires only on internal/compressed
		 * children.  It drops external, NULL and non-canonical-skip
		 * children.  So it never reintroduces the harmful
		 * external-leaf prefetch.
		 *
		 * The lead comes from the GE/GT external-nodes metadata read
		 * at the loop top.  It is enough to overlap the body miss.
		 * Measured: ~+3-4% on single-thread cds_ft_next over the
		 * 1M-key DNS set.
		 *
		 * The going-up sibling scan has no such lead and did NOT
		 * benefit, so the prefetch was not added there.
		 */
		ft_maybe_prefetch(node_flag);
#ifdef FEATURE_FT_SKIP_COMPRESSED
		if (node_flag && caa_unlikely(ft_node_skip_compressed(node_flag))) {
			if (use_keycopy) {
				/*
				 * Leaf-copy path: a skip-encoded min/max
				 * child is returned raw.  The loop top
				 * follows it on the next iteration.  The key
				 * drives the descent and the leaf copy
				 * supplies the spanned bytes, so no
				 * re-anchor.
				 */
				up_node = node_flag;
				up_node_lo = level;
				continue;
			}
			{
				/*
				 * Fill path (no leaf-key offset): ordinal_key
				 * must be filled from the live compressed
				 * node.  So re-anchor the scanned node on
				 * the live structure via the child's parent
				 * chain and re-scan, rather than spin.
				 *
				 * @rewind > 0 (merge): re-descend from the
				 * root (FT_INEQ_RESTART_FROM_ROOT).
				 *
				 * ft_skip_reanchor never returns NULL on a
				 * well-formed trie.
				 */
				unsigned int rewind;
				struct cds_ft_inode_flag *at_pos;
				struct cds_ft_inode_flag *anchor;

				FT_INEQ_STEP_HOOK(FT_INEQ_HOOK_REANCHOR, node_flag);
				anchor = ft_skip_reanchor(ft, node_flag, &rewind,
						&at_pos);

				if (caa_unlikely(!anchor))
					FT_INEQ_CLIMB_TORN();	/* a stale slot */
				if (caa_likely(rewind == 0))
					node_flag = at_pos;
				else
					FT_INEQ_RESTART_FROM_ROOT(FT_INEQ_RESTART_MINMAX);
			}
		}
#endif
		/*
		 * The node has no child: climb out of it.  Back level one
		 * step so that the going-up cursor resumes at the parent,
		 * and let going_up find the next sibling at a higher level.
		 *
		 * At rest, only the root has no child.  ft_detach_node()
		 * replaces the whole single-child chain above a removed key
		 * in one commit, at the first ancestor which keeps a child,
		 * or at the root.
		 *
		 * The scan takes no lock, so a non-root node can read as
		 * empty here while it holds children.  The scan reads the
		 * bitmap, then the slot of each set bit.  In between,
		 * in-place removes (FEATURE_FT_DELETE_IN_PLACE) can clear
		 * every slot which the scan will load.  An in-place insert
		 * (FEATURE_FT_INSERT_IN_PLACE) lands where the scan has
		 * already read, and keeps the node large enough for the
		 * removes to stay in place.
		 *
		 * The climb is correct then: it misses only keys inserted or
		 * removed during the lookup, which the reader contract
		 * allows.  The comment of test_minmax_empty_scan_race lists
		 * the node types and the scan directions where this happens.
		 * Other tests build a node which stays empty, with
		 * _cds_ft_debug_empty_holder().
		 */
		if (caa_unlikely(!node_flag)) {
			level--;
			/*
			 * The climb out of the empty subtree must EXCLUDE
			 * the branch that led into it.  Otherwise the
			 * going-up scan re-derives it forever.
			 *
			 * @off_key_level, set on the way in, already covers
			 * every level of this descent:
			 *  - Each level scans from the byte it took
			 *    (ordinal_key[level - 1]).
			 *  - ft_node_get_leftright is strictly ordered
			 *    (smallest v > n for RIGHT).
			 * So the origin advances at every level and the
			 * climb is monotone.
			 *
			 * That endless re-derivation is the long-standing
			 * STALL of the cross-trie oracle.  LTTng caught
			 * 100001 byte-identical going_up steps.  Each had
			 * the same level, the same parent, the same ord_key
			 * and found_sibling=1.  No peer event was
			 * interleaved.  It was a self-contained infinite
			 * loop, not a contention livelock.
			 *
			 * The comment above assumes going_up "find[s] the
			 * NEXT sibling".  That holds only if the scan starts
			 * PAST the exhausted branch AT EVERY LEVEL IT
			 * CLIMBS.  A level whose dispatcher is compressed
			 * cannot scan at all.  So an exclusion bound to one
			 * level is dropped there.  The next level up then
			 * falls back to the search key, which names the
			 * emptied subtree again.
			 */
			going_up = true;
			goto going_up;
		}
		up_node = node_flag;		/* minmax child established at @level */
		up_node_lo = level;
		if (keep_ordinal)
			dbg_printf("cds_ft_lookup_inequality find minmax at %u finds node_flag %p\n",
					(unsigned int) ordinal_key[level - 1], node_flag);
		else
			dbg_printf("cds_ft_lookup_inequality find minmax finds node_flag %p\n",
					node_flag);
		if (ft_node_external(node_flag))
			break;
	}
	/*
	 * Every break path in the descent loop sets node_flag to a
	 * validated external (compressed-branch external child or
	 * minmax-branch external return).  An empty node (minmax ==
	 * NULL above) does not reach this assert: it jumps to going_up
	 * and re-enters the search at a higher level.
	 */
	assert(ft_node_ptr(node_flag));
	ret_node = (struct cds_ft_node *) node_flag;
	/*
	 * At rest no external node sits deeper than the last level, so @level
	 * never passes max_key_len.  A walk which straddles a move can count too
	 * deep (FT_INEQ_CLIMB_TORN).  Copying @level bytes would then overflow
	 * the key buffer.
	 */
	if (caa_unlikely(level > (int) ft->group->max_key_len))
		FT_INEQ_CLIMB_TORN();
found_minmax:
	{
		int j;

		iter->key_len = level;
		iter->key_off = 0;
		if (!keep_ordinal)
			ft_speculative_keycopy_unconditional(ft, ret_node,
				iter_key(iter), level);
		else if (!ft_speculative_keycopy(ft, ret_node, iter_key(iter),
				level)) {
			for (j = 0; j < level; j++)
				iter_key(iter)[j] = ordinal_key[j];
		}
		iter->node = ret_node;
		iter->cache_valid = true;
		iter_debug_path_update(iter);
		iter->path_len = level + 1;
		iter->status = ret_node ? CDS_FT_STATUS_OK : CDS_FT_STATUS_NOT_FOUND;
	}
end:
	/*
	 * A descent lands on no cell, so a cell cached for @iter->node comes
	 * from an earlier op.  Forget it before the epilogue spells the key:
	 * see ft_iter_key_from_upwalk.
	 */
	iter->ord_cell_node = NULL;
	FT_TP(ineq_result, (int) mode,
		input_key,
		input_key && key_len <= ft->group->max_key_len ? key_len : 0,
		iter->node ? iter_key(iter) : NULL,
		iter->node ? FT_TP_ITER_KEY_LEN(iter) : 0,
		(int) iter->status);
	iter_auto_invalidate_cache(iter);
	return iter->status;
}

/*
 * Inequality lookup entry point: tier-1 ordered-cell fast path, then the tier-2
 * descent.  cds_ft_next / cds_ft_prev on a cached cursor (GT/LT, LIMIT_NONE)
 * resolve the successor / predecessor cell with a single dependent load.  They
 * never touch the tree.  Everything else falls through to ft_ineq_descend.
 * That is: uncached, scoped, first, last, seed and relational seek.  Always
 * inlined under FEATURE_INLINE_LOOKUP.  So the cell hop stays a few loads,
 * whatever the tier-2 inlining choice.
 */
static inline_lookup
enum cds_ft_status cds_ft_lookup_inequality_impl(struct cds_ft *ft,
		struct cds_ft_iter *iter,
		enum ft_lookup_inequality mode,
		enum ft_lookup_limit limit,
		const bool use_keycopy,
		const bool seed_from_node,
		struct ft_visit_witness *wit)	/* NULL = no coherence witness */
{
	struct ft_ord_cell *cur = NULL;

	CDS_FT_ASSERT_RCU_READ_LOCKED(ft);

	/*
	 * Tier-1 ordered-cell fast path.  Hoisted above the key_len computation:
	 * it advances via ord_next / ord_prev and never resolves the (deferred,
	 * LAZY) length.  @seed_from_node suppresses it for the splice-time
	 * predecessor seed (a FRESH head whose cell is not yet spliced).  That
	 * caller wants the cross-call node-recovery path in the descent instead.
	 */
	if (!seed_from_node &&
			(mode == FT_LOOKUP_GT || mode == FT_LOOKUP_LT) &&
			limit == FT_LOOKUP_LIMIT_NONE &&
			iter->cache_valid && iter->node &&
			ft_ord_cell_fastpath_ok(ft, iter) &&
			/* No cell to hop from: the descent below re-derives. */
			(cur = ft_ord_cell_cursor(iter)) != NULL) {
		struct ft_ord_cell *nxt = (mode == FT_LOOKUP_GT) ?
			ft_ord_cell_resolve_ord(&cur->lnode.next) :
			ft_ord_cell_resolve_ord(&cur->lnode.prev);

		if (wit) {			/* the cell hop's two cells */
			ft_witness_visit(wit, cur);
			ft_witness_visit(wit, nxt);
		}

		/* Sentinel topology: off-the-end resolves to the sentinel pseudo-cell;
		 * map it to NULL so iter_land reports NOT_FOUND (end of list).
		 *
		 * The key the walk was on stays the current key, as after a
		 * descent which finds nothing.  Copy it to the buffer now:
		 * iter_land then forgets the node which holds it.
		 */
		if (ft_ord_is_end(ft, nxt)) {
			nxt = NULL;
			ft_iter_materialize_key(iter);
		}
		ft_ord_cell_iter_land(ft, iter, nxt);
#ifndef FT_NO_ORD_PREFETCH
		/* One-hop NTA prefetch of the cell the next call will land on. */
		if (nxt) {
			struct ft_ord_cell *nn = (mode == FT_LOOKUP_GT) ?
				ft_ord_cell_resolve_ord(&nxt->lnode.next) :
				ft_ord_cell_resolve_ord(&nxt->lnode.prev);
			if (!ft_ord_is_end(ft, nn))
				__builtin_prefetch((const void *) nn, 0, 0);
		}
#endif
		FT_TP(ineq_result, (int) mode, NULL, 0,
			iter->node ? iter_key(iter) : NULL,
			iter->node ? FT_TP_ITER_KEY_LEN(iter) : 0,
			(int) iter->status);
		iter_auto_invalidate_cache(iter);
		return iter->status;
	}

	return ft_ineq_descend(ft, iter, mode, limit, use_keycopy,
			seed_from_node, wit);
}

/*
 * Dispatcher: resolve the immutable @use_keycopy config once, then tail-call
 * the matching always_inline instantiation.  @use_keycopy is true for a
 * speculative skip-compressed group with a leaf-key offset.  Each variant's
 * hot loop then has the per-call use_keycopy gates constant-folded away.
 * Mirrors the do_cds_ft_lookup_inner (descend_cand, skip_compressed)
 * specialization.  The config is immutable after group create, so this branch
 * is perfectly predicted and amortized over a full traversal.
 *
 * inline_lookup (force-inline) into each entry point.
 * cds_ft_lookup_le/ge/lt/gt pass compile-time-constant @mode and @limit.
 * cds_ft_next/prev resolve to _gt/_lt.  So inlining lets @mode AND @limit --
 * not just @use_keycopy -- DCE each wrapper down to its single arm.  The six
 * specialized bodies cost .so size, but the HOT footprint shrinks.  A
 * workload runs one DCE'd wrapper, which is smaller than the shared generic.
 * Measured: ~+10% ST and +4-22% MT on 1M-key DNS iterate.
 */
static inline_lookup
enum cds_ft_status cds_ft_lookup_inequality(struct cds_ft *ft,
		struct cds_ft_iter *iter,
		enum ft_lookup_inequality mode,
		enum ft_lookup_limit limit)
{
	if (ft->speculative_key_offset_active && ft->group->speculative &&
			(ft->group->flags & CDS_FT_FLAG_SKIP_COMPRESSED))
		return cds_ft_lookup_inequality_impl(ft, iter, mode, limit,
				true, false, NULL);
	return cds_ft_lookup_inequality_impl(ft, iter, mode, limit,
			false, false, NULL);
}

/*
 * Limit-none relational specializations, installed as fn-pointers by
 * ft_install_lookup_ops.  Each bakes three constants into the force-inline
 * cds_ft_lookup_inequality_impl: its mode, LIMIT_NONE and use_keycopy.  So
 * the body DCEs to a single arm.  They are referenced only via the installed
 * pointer.  So they stay real out-of-line symbols, and the public entry is a
 * bare indirect tail-call.  The RCU read lock is taken here (mirroring the
 * lookup-API inners).
 */
#define FT_INEQ_SPEC(name, mode, kc)					\
	static enum cds_ft_status name(struct cds_ft *ft,		\
			struct cds_ft_iter *iter)			\
	{								\
		CDS_FT_SCOPED_READER(ft);				\
		return cds_ft_lookup_inequality_impl(ft, iter,		\
				(mode), FT_LOOKUP_LIMIT_NONE, (kc), false, \
				NULL);					\
	}
FT_INEQ_SPEC(ft_ineq_le_keycopy, FT_LOOKUP_LE, true)
FT_INEQ_SPEC(ft_ineq_le_eager,   FT_LOOKUP_LE, false)
FT_INEQ_SPEC(ft_ineq_ge_keycopy, FT_LOOKUP_GE, true)
FT_INEQ_SPEC(ft_ineq_ge_eager,   FT_LOOKUP_GE, false)
FT_INEQ_SPEC(ft_ineq_lt_keycopy, FT_LOOKUP_LT, true)
FT_INEQ_SPEC(ft_ineq_lt_eager,   FT_LOOKUP_LT, false)
FT_INEQ_SPEC(ft_ineq_gt_keycopy, FT_LOOKUP_GT, true)
FT_INEQ_SPEC(ft_ineq_gt_eager,   FT_LOOKUP_GT, false)
#undef FT_INEQ_SPEC

/*
 * ===========================================================================
 * REKEY-COHERENT RELATIONAL LOOKUPS (le / ge / lt / gt, hence next / prev).
 * ===========================================================================
 *
 * The reader half of the in-trie-move coherence design.  A relational answer is
 * a statement about the trie's SHAPE (the neighbour of a key).  So unlike an
 * exact lookup, it cannot be validated against the key it was asked for.  A
 * traversal that STRADDLES a move's commit can return a node that is a real,
 * live neighbour of nothing.  The trie never held that relation at any
 * instant.
 *
 * The check is therefore a REPETITION, not a validation.  Run the whole
 * traversal TWICE.  Accept only if both passes visited exactly the same nodes
 * in the same order (struct ft_visit_witness) and landed on the same result.
 * This is sound for two reasons:
 *
 *  - a single traversal can witness a torn view only by straddling a commit;
 *  - two SEQUENTIAL traversals cannot both straddle the same commit.  A
 *    read barrier orders them (see struct ft_visit_witness).
 *
 * The exact-key proof gets this antisymmetry from descend-then-up-walk.  Here
 * it comes from pass1-before-pass2.
 *
 * Comparing the visited ADDRESSES rather than just the result is what makes it
 * work.  A torn pass can land on a stable node, so results alone agree.  But a
 * move COWs the stitch points it moves into FRESH addresses.  The stitch
 * points are the junction, the subtree top and the boundary cells.  So any
 * pass that saw the neighbourhood mid-move folds a different address set.  It
 * is also ABA-immune: RCU will not hand an address back inside a read section,
 * so an oscillating rekey cannot forge agreement.
 *
 * COST: gated by struct cds_ft::move_active (ft_move_active).  With no move in
 * flight these entry points tail-call the ordinary specialization.  The whole
 * mechanism then costs ONE load of a quiet word.  The doubled traversal (and
 * its doubled tracepoints) is paid only inside a move window.
 *
 * NOT COVERED.  Two cases need design step 4's linearizability oracle, not
 * more checking here:
 *
 *  - a walker parked ON a moving run's interior cell steps out through the new
 *    outer link and skips the keys in between;
 *  - a leaf that only changes KEY (not address, not neighbourhood) between
 *    the two passes is accepted with the pass-2 key.
 */

/* Defined below; the coherent path uses the ONE shared out-of-line descent
 * rather than force-inlining a second copy per mode. */
static enum cds_ft_status cds_ft_lookup_inequality_impl_shared(struct cds_ft *ft,
		struct cds_ft_iter *iter, enum ft_lookup_inequality mode,
		enum ft_lookup_limit limit, const bool use_keycopy,
		const bool seed_from_node, struct ft_visit_witness *wit);

/*
 * Everything a relational lookup READS from and WRITES to the iterator.  The
 * two passes must be fed byte-identical input.  But by the time pass 2 starts,
 * pass 1 has already overwritten that input with its RESULT.  This covers
 * the search key, the cached position and the cell cursor.  So the input is
 * snapshotted once
 * and restored between passes.  @key covers the whole key buffer because the
 * descent both reads its search key from it and writes its result key into it.
 */
struct ft_ineq_iter_state {
	struct cds_ft_node *node;
	struct ft_ord_cell *ord_cell;
	struct cds_ft_node *ord_cell_node;
	size_t key_len;
	size_t key_off;
	size_t path_len;
	enum cds_ft_status status;
	bool cache_valid;
#ifdef URCU_FRACTAL_TRIE_DEBUG_PATH
	struct urcu_gp_poll_state gp_state;
	bool gp_state_valid;
#endif
	uint8_t key[FT_MAX_KEY_LEN];
};

static
void ft_ineq_iter_state_save(struct cds_ft_iter *iter,
		struct ft_ineq_iter_state *s)
{
	s->node = iter->node;
	s->ord_cell = iter->ord_cell;
	s->ord_cell_node = iter->ord_cell_node;
	s->key_len = iter->key_len;
	s->key_off = iter->key_off;
	s->path_len = iter->path_len;
	s->status = iter->status;
	s->cache_valid = iter->cache_valid;
#ifdef URCU_FRACTAL_TRIE_DEBUG_PATH
	s->gp_state = iter->gp_state;
	s->gp_state_valid = iter->gp_state_valid;
#endif
	memcpy(s->key, iter_key(iter), iter->ft->group->max_key_len);
}

static
void ft_ineq_iter_state_restore(struct cds_ft_iter *iter,
		const struct ft_ineq_iter_state *s)
{
	iter->node = s->node;
	iter->ord_cell = s->ord_cell;
	iter->ord_cell_node = s->ord_cell_node;
	iter->key_len = s->key_len;
	iter->key_off = s->key_off;
	iter->path_len = s->path_len;
	iter->status = s->status;
	iter->cache_valid = s->cache_valid;
#ifdef URCU_FRACTAL_TRIE_DEBUG_PATH
	iter->gp_state = s->gp_state;
	iter->gp_state_valid = s->gp_state_valid;
#endif
	memcpy(iter_key(iter), s->key, iter->ft->group->max_key_len);
}

/*
 * Will the tier-1 ordered-cell hop serve this call?  Mirrors the gate at the top
 * of cds_ft_lookup_inequality_impl (with seed_from_node false, which every
 * public relational entry passes).  Only used to decide whether the search key
 * gets read at all.  A drift from the real gate costs the hop, never
 * correctness: the descent answers the same relational question.
 */
static
bool ft_ineq_cell_hop_applies(const struct cds_ft *ft,
		const struct cds_ft_iter *iter,
		enum ft_lookup_inequality mode, enum ft_lookup_limit limit)
{
	return (mode == FT_LOOKUP_GT || mode == FT_LOOKUP_LT) &&
		limit == FT_LOOKUP_LIMIT_NONE &&
		iter->cache_valid && iter->node &&
		ft_ord_cell_fastpath_ok(ft, iter);
}

/*
 * CONFIRM the position a traversal just returned, so the next continuation step
 * has a baseline.  Free and drift-free.  An EAGER traversal already wrote the
 * answer's key into iter_key as it walked it.  So the key the answer was FOUND
 * UNDER is right there.  No up-walk is needed.  The pass ends in
 * iter_auto_invalidate_cache, which keeps that key: it spells a key again
 * only for a cell landing (ft_iter_key_from_upwalk).  So the carried key
 * is never one which the leaf only got after the answer.
 */
static
void ft_ineq_carry_traversed_key(struct cds_ft_iter *iter)
{
	iter->pos_key_node = (iter->cache_valid && iter->node) ?
		iter->node : NULL;
}

/*
 * PIN the search key of a CONTINUATION (a relational step taken from the
 * iterator's current position rather than from a set_key bound).
 *
 * On a coherence-capable trie there is no in-leaf key.  So ft_iter_read_key()
 * rematerializes the current key STRUCTURALLY by walking the position's parent
 * chain.  That walk is a long multi-read that a move can tear.  It is also
 * one that each pass would redo.  So a torn walk would feed BOTH passes the
 * same bogus key, and they would agree on the wrong answer.  The witness
 * cannot see it either: it folds the nodes the TRAVERSAL visits, and this
 * walk happens before the traversal starts.
 *
 * So the key is derived here instead, with two up-walks which must agree
 * (ft_iter_upwalk_key_twice).  The key is pinned as a VALUE at the front
 * of the iterator buffer.  The cached position
 * is cleared so that the descent reads that buffer.  This also makes both
 * passes a clean top-descent from the root, the design's uniform shape.
 *
 * Returns false when the walks are torn, or when they give a fixed-length
 * group a key of another length.  The caller must then re-derive.
 *
 * Returns true WITHOUT pinning in two cases:
 *  - The search key is already a value in the buffer.  This holds for
 *    a LIMIT_FIRST/LAST endpoint and for a trie without cell links.  It
 *    holds too when the iterator has no cached position, as after a
 *    set_key bound.
 *  - The cached position has no cell: ft_ord_cell_cursor returns NULL.
 *    The passes then keep the position.  This is sound only because no
 *    move commits while an iterator keeps a position with the gate up
 *    (see ft_iter_spell_key_coherent).
 *
 * A continuation that HAS a carried key never reaches here: the caller turns
 * it into a descent from that key.  This function derives a key for a
 * position that has none.  That is why it must be the two-walk form and not
 * a single materialize.
 */
static
bool ft_ineq_pin_search_key(struct cds_ft *ft, struct cds_ft_iter *iter,
		enum ft_lookup_inequality mode, enum ft_lookup_limit limit)
{
	size_t n;
	bool torn;

	(void) mode;
	if (limit != FT_LOOKUP_LIMIT_NONE || !iter->cache_valid || !iter->node)
		return true;		/* key is a value in iter_key already */
	if (!ft_iter_upwalk_key_twice(ft, iter, iter_key(iter), &n, &torn))
		return !torn;		/* torn -> re-derive; else nothing to pin */
	/*
	 * In a fixed-length group, a key of another length must not be
	 * pinned.  Both walks gave this length, so it is not a race.  A valid
	 * trie has no such key: see ft_iter_spell_key_coherent.  Debug builds
	 * check it.  A release build returns false, and the caller retries.
	 */
	if (ft->group->key_len != CDS_FT_LEN_VARIABLE &&
			n != ft->group->key_len) {
		urcu_assert_debug(0);
		return false;
	}
	iter->key_off = 0;		/* the walk moved it to the front */
	iter->key_len = n;
	iter->path_len = n + 1;
	iter->cache_valid = false;	/* pinned: read the buffer, top-descend */
	return true;
}

/*
 * The gate is down, or this reader's move window has ended
 * (ft_ineq_two_pass).  But @iter may still sit on a position a coherent
 * step confirmed while a move was in flight.  That move may have completed
 * since, and moved the node.  The fast path would then hop the cells from
 * the node's NEW place.  The step could land in the other namespace, below
 * the key it returned last.  Instead descend once from the carried key:
 * one descent is now coherent.  Dropping the carry returns the iterator to
 * the fast path for the steps after that.
 */
static inline
void ft_ineq_drop_carried_position(struct cds_ft_iter *iter)
{
	if (caa_unlikely(iter->node && iter->cache_valid &&
			iter->pos_key_node == iter->node)) {
		iter->pos_key_node = NULL;
		iter->cache_valid = false;	/* top-descend from iter_key */
	}
}

/*
 * The two-pass relational lookup itself.  Runs under the caller's RCU read-side
 * lock.  Both passes and the input snapshot must be one section.  Only within
 * it are the compared addresses meaningful and the pointers valid.
 *
 * Retries on disagreement rather than reporting an error: an incoherent
 * derivation cannot be repaired, only re-taken.  That makes a reader LOCK-FREE
 * (not wait-free) for as long as moves keep restructuring the neighbourhood it
 * is reading.  The design accepts this price inside a move window, and only
 * there.  Once the window the reader started in has ended, or the gate is
 * found lowered, the loop ends and one pass gives the result, as in
 * ft_lookup_two_descents.  An
 * always-coherent trie is the exception: its readers retry until a pass
 * pair agrees.
 *
 * @wt is NULL, except in an unlocked rank walk try (see A RANK WALK DURING A
 * REKEY in ft-ordered-query.h).  The loop then also ends when the rekey commit
 * count is no longer @wt->seq, or when @wt->retries reaches
 * FT_RANK_WALK_STEP_RETRIES.  It then returns CDS_FT_STATUS_BUSY_ERROR, with
 * @iter as on entry, and the try fails.  Both passes carry @wt in their
 * witness, so their restarts from the root count in @wt->retries too.  A pass
 * which gives up tears its witness (ft_ineq_walk_gives_up()).  Its pair then
 * disagrees, and the loop returns.
 */
static
enum cds_ft_status ft_ineq_two_pass(struct cds_ft *ft, struct cds_ft_iter *iter,
		enum ft_lookup_inequality mode, enum ft_lookup_limit limit,
		struct ft_rank_walk_try *wt)
{
	struct ft_ineq_iter_state in, pinned;
	struct ft_visit_witness w1, w2;
	struct cds_ft_node *node1;
	enum cds_ft_status st1, st2;
	unsigned long window, cur;

	CDS_FT_ASSERT_RCU_READ_LOCKED(ft);
#if defined(DEBUG_RCU) || defined(CONFIG_RCU_DEBUG)
	if (caa_unlikely(ft_coherent_entry_hook != NULL))
		ft_coherent_entry_hook(ft);
#endif
	window = ft_move_window(ft);
	ft_ineq_iter_state_save(iter, &in);
	/*
	 * AGREED DESIGN (with Mathieu, 2026-07-25): A CONTINUATION DOES NOT HOP
	 * THE ORDERED-LIST CELLS WHILE A MOVE IS IN FLIGHT.  It re-descends
	 * from the key the last confirmed step produced.
	 *
	 * The move is made detectable by the COW of the moved subtree's TOP, and
	 * that is ALL the COW that is needed.  But detectability only reaches
	 * traversals that read the TREE.  The cell hop deliberately bypasses
	 * the tree: that is its whole point.  The link it reads is one the
	 * move rewrites IN PLACE, on a cell the graft SHARES rather than
	 * replaces.  So a walker parked on the moved run's last cell hops into
	 * the run's new neighbourhood and skips every key in between.  No
	 * reader can detect that, at any number of passes, because nothing it
	 * observed changed address.  Re-descending puts the step back on the
	 * path where the COW is visible.  The two-pass then covers it like any
	 * other descent.
	 *
	 * REJECTED on the way here (do not re-attempt): COWing the cells instead.
	 * Boundary-only cell COW does not work.  Giving the run's last cell an
	 * old copy forces its predecessor's link to be rewritten in place.  So
	 * the escape point just moves inward, and induction takes it to the
	 * whole run.
	 * Full-run cell COW would work but makes a move O(n) in the moved subtree's
	 * keys, which is the property rekey exists to avoid.  Measured: a
	 * reader-side hop validation does NOT substitute (residual unchanged per
	 * step, at 2x reader cost).
	 *
	 * The hop remains the steady-state path: with no move in flight the gate
	 * keeps this whole branch unreachable and next/prev stays one dependent
	 * load.
	 *
	 * ONE EXCEPTION, outside this function.  The first plain step of an
	 * unlocked rank walk try can hop from the position which the iterator
	 * held on entry.  ft_rank_walk_plain_step() says why that hop is sound.
	 */
	if (limit == FT_LOOKUP_LIMIT_NONE && iter->cache_valid && iter->node &&
			iter->pos_key_node == iter->node) {
		in.cache_valid = false;		/* carried key = the search key */
		ft_ineq_iter_state_restore(iter, &in);
	}
	for (;;) {
		if (ft_ineq_pin_search_key(ft, iter, mode, limit)) {
			ft_ineq_iter_state_save(iter, &pinned);
			ft_witness_init(&w1);
			w1.walk_try = wt;
			st1 = cds_ft_lookup_inequality_impl_shared(ft, iter,
					mode, limit, false, false, &w1);
			node1 = iter->node;
			ft_ineq_iter_state_restore(iter, &pinned);
#if defined(DEBUG_RCU) || defined(CONFIG_RCU_DEBUG)
			if (caa_unlikely(ft_two_descents_hook != NULL))
				ft_two_descents_hook(ft);
#endif
			/*
			 * Order pass 1 before pass 2: see struct
			 * ft_visit_witness.
			 */
			cmm_smp_rmb();
			ft_witness_init(&w2);
			w2.walk_try = wt;
			st2 = cds_ft_lookup_inequality_impl_shared(ft, iter,
					mode, limit, false, false, &w2);
			/*
			 * Fault injection last: it must not consume its
			 * countdown on a pass pair that genuinely disagreed.
			 */
			if (caa_likely(st1 == st2 && node1 == iter->node &&
					ft_witness_equal(&w1, &w2) &&
					!ft_rekey_fault_miss())) {
				ft_ineq_carry_traversed_key(iter);
				return st2;
			}
		}
		/*
		 * A pin which fails on every try stays in this loop until
		 * the move window changes.  On an always-coherent trie the
		 * window never changes.  A valid trie gives no such pin:
		 * see ft_iter_spell_key_coherent.
		 */
		ft_ineq_iter_state_restore(iter, &in);
		if (wt) {
			if (++wt->retries >= FT_RANK_WALK_STEP_RETRIES ||
					uatomic_load(&ft->rank_walk_seq,
						CMM_RELAXED) != wt->seq)
				return CDS_FT_STATUS_BUSY_ERROR;
		}
		cur = ft_move_window(ft);
		if (!cur || cur != window)
			break;
	}
	/* The window ended: one pass is coherent (ft_lookup_two_descents). */
	ft_ineq_drop_carried_position(iter);
	/* One pass confirms no position (see @pos_key_node). */
	iter->pos_key_node = NULL;
	return cds_ft_lookup_inequality(ft, iter, mode, limit);
}

/*
 * REKEY-coherent relational specializations.  When ft->rekey_coherence is
 * set, ft_install_lookup_ops installs them on ft->lookup_{le,ge,lt,gt}_fn.
 * They replace the ft_ineq_*_eager ones.  Only the EAGER (no in-leaf key)
 * variants have coherent siblings.  rekey_coherence implies
 * !speculative_key_offset_active, hence use_keycopy false.  A speculative
 * trie can never host a move: the library cannot rewrite an
 * application-stored key.
 *
 * The gate sample rides the CALLER's read-side critical section.  The
 * traversal below runs in that same section.  That is what makes one sample
 * per call sound (struct cds_ft::move_active).  Fast mode tail-calls the
 * ordinary specialization so no second copy of the force-inlined descent is
 * emitted.  The _walk form takes the @wt of ft_ineq_two_pass.
 */
#define FT_INEQ_SPEC_COHERENT(name, fast, mode)				\
	static inline enum cds_ft_status name##_walk(struct cds_ft *ft,	\
			struct cds_ft_iter *iter,			\
			struct ft_rank_walk_try *wt)			\
	{								\
		if (caa_likely(!ft_move_active(ft))) {			\
			ft_ineq_drop_carried_position(iter);		\
			return fast(ft, iter);				\
		}							\
		CDS_FT_SCOPED_READER(ft);				\
		return ft_ineq_two_pass(ft, iter, (mode),		\
				FT_LOOKUP_LIMIT_NONE, wt);		\
	}								\
	static enum cds_ft_status name(struct cds_ft *ft,		\
			struct cds_ft_iter *iter)			\
	{								\
		return name##_walk(ft, iter, NULL);			\
	}
FT_INEQ_SPEC_COHERENT(ft_ineq_le_coherent, ft_ineq_le_eager, FT_LOOKUP_LE)
FT_INEQ_SPEC_COHERENT(ft_ineq_ge_coherent, ft_ineq_ge_eager, FT_LOOKUP_GE)
FT_INEQ_SPEC_COHERENT(ft_ineq_lt_coherent, ft_ineq_lt_eager, FT_LOOKUP_LT)
FT_INEQ_SPEC_COHERENT(ft_ineq_gt_coherent, ft_ineq_gt_eager, FT_LOOKUP_GT)
#undef FT_INEQ_SPEC_COHERENT

/*
 * Iterator-based inequality lookup public API.
 * The caller sets the key via cds_ft_iter_set_key() before calling.
 * On return the iterator holds the result:
 *   - key and key length;
 *   - node and path;
 *   - status.
 */
enum cds_ft_status cds_ft_lookup_le(struct cds_ft *ft,
		struct cds_ft_iter *iter)
{
	ft_iter_assert_bound(ft, iter);
	ft_iter_note_gate(ft, iter);
	return (*ft->lookup_le_fn)(ft, iter);
}

enum cds_ft_status cds_ft_lookup_ge(struct cds_ft *ft,
		struct cds_ft_iter *iter)
{
	ft_iter_assert_bound(ft, iter);
	ft_iter_note_gate(ft, iter);
	return (*ft->lookup_ge_fn)(ft, iter);
}

enum cds_ft_status cds_ft_lookup_lt(struct cds_ft *ft,
		struct cds_ft_iter *iter)
{
	ft_iter_assert_bound(ft, iter);
	ft_iter_note_gate(ft, iter);
	return (*ft->lookup_lt_fn)(ft, iter);
}

enum cds_ft_status cds_ft_lookup_gt(struct cds_ft *ft,
		struct cds_ft_iter *iter)
{
	ft_iter_assert_bound(ft, iter);
	ft_iter_note_gate(ft, iter);
	return (*ft->lookup_gt_fn)(ft, iter);
}

/*
 * Return true if a move may be in flight on @ft.  cds_ft_lookup_first and
 * _last then skip the O(1) endpoint of the ordered list.  That path reads
 * the end cell first, and spells its key from the parent words later.  A
 * move which commits in between gives the cell a new key, under which it
 * may no longer be the end.  The result then matches the trie neither
 * before the move nor after it.  Two agreeing up-walks would not help:
 * both give the new key.  The two-pass descent (ft_ineq_two_pass) builds
 * the key during the descent which finds the node, and compares two
 * passes.
 */
static inline
bool ft_ord_endpoint_moving(struct cds_ft *ft)
{
	return caa_unlikely(ft->rekey_coherence) && ft_move_active(ft);
}

/*
 * Run cds_ft_lookup_first(), or cds_ft_lookup_last() for
 * ft_lookup_last_walk(), with the @wt of ft_ineq_two_pass.  An unlocked
 * rank walk try passes its state.  Every other caller passes NULL.
 */
static inline
enum cds_ft_status ft_lookup_first_walk(struct cds_ft *ft,
		struct cds_ft_iter *iter, struct ft_rank_walk_try *wt)
{
	size_t saved_key_len = iter->key_len;
	enum cds_ft_status status;

	ft_iter_assert_bound(ft, iter);
	ft_iter_note_gate(ft, iter);
	CDS_FT_SCOPED_READER(ft);
	dbg_printf("cds_ft_lookup_first\n");
	/* O(1) endpoint: the minimum cell of the ordinal-cell list.  Only
	 * for an unscoped lookup with no move in flight (see
	 * ft_ord_endpoint_moving).
	 * Resolve a flip proxy: head/tail transition atomically with the
	 * neighbour edges during a concurrent splice/unsplice/run move.
	 * iter_auto_invalidate_cache: honour the UNCACHED contract like every
	 * other epilogue.  Materialize the lazy leaf-referenced key and drop
	 * the cached position so it is not reused across a lock window. */
	if (ft_ord_cell_fastpath_ok(ft, iter) && !ft_ord_endpoint_moving(ft)) {
		/* ft_ord_first: NULL when the list is empty (iter_land -> NOT_FOUND). */
		status = ft_ord_cell_iter_land(ft, iter, ft_ord_first(ft));
		iter_auto_invalidate_cache(iter);
		return status;
	}
	/*
	 * LIMIT_FIRST sets key_len to prefix_len internally.
	 * When prefix_len == 0 this corresponds to a traversal of the
	 * entire trie.
	 * When prefix_len > 0 it descends through the prefix key
	 * bytes.  Then one of two things happens:
	 *   - the GE post-traversal returns the prefix key itself if
	 *     it has external_nodes;
	 *   - or the LEFTMOST minmax descent finds the smallest
	 *     descendant.
	 */
	if (iter->prefix_len)
		ft_iter_current_key_to_front(iter);
	iter->key_len = iter->prefix_len;
	/* Descend as le/ge/lt/gt do: under a move, take the two-pass. */
	if (caa_unlikely(ft->rekey_coherence && ft_move_active(ft)))
		status = ft_ineq_two_pass(ft, iter, FT_LOOKUP_GE,
				FT_LOOKUP_LIMIT_FIRST, wt);
	else
		status = cds_ft_lookup_inequality(ft, iter,
				FT_LOOKUP_GE, FT_LOOKUP_LIMIT_FIRST);
	if (status != CDS_FT_STATUS_OK)
		iter->key_len = saved_key_len;
	return status;
}

enum cds_ft_status cds_ft_lookup_first(struct cds_ft *ft,
		struct cds_ft_iter *iter)
{
	return ft_lookup_first_walk(ft, iter, NULL);
}

static inline
enum cds_ft_status ft_lookup_last_walk(struct cds_ft *ft,
		struct cds_ft_iter *iter, struct ft_rank_walk_try *wt)
{
	size_t saved_key_len = iter->key_len;
	enum cds_ft_status status;

	ft_iter_assert_bound(ft, iter);
	ft_iter_note_gate(ft, iter);
	CDS_FT_SCOPED_READER(ft);
	dbg_printf("cds_ft_lookup_last\n");
	/* O(1) endpoint: the maximum cell of the ordinal-cell list, under the
	 * same conditions as in cds_ft_lookup_first.  Resolve a flip proxy (see
	 * cds_ft_lookup_first, incl. the UNCACHED auto-invalidate rationale). */
	if (ft_ord_cell_fastpath_ok(ft, iter) && !ft_ord_endpoint_moving(ft)) {
		/* ft_ord_last: NULL when the list is empty (iter_land -> NOT_FOUND). */
		status = ft_ord_cell_iter_land(ft, iter, ft_ord_last(ft));
		iter_auto_invalidate_cache(iter);
		return status;
	}
	/*
	 * LIMIT_LAST always uses key_len = max_key_len. When
	 * prefix_len > 0, the traversal uses actual prefix key bytes
	 * for levels 1..prefix_len then 0xFF for the remaining
	 * levels.  It thus descends as deep as possible along the rightmost
	 * path within the prefix subtree. LE backtracking (bounded
	 * at prefix_len) then finds the greatest actual key.
	 */
	if (iter->prefix_len)
		ft_iter_current_key_to_front(iter);
	iter->key_len = ft->group->max_key_len;
	/* As in cds_ft_lookup_first: under a move, take the two-pass. */
	if (caa_unlikely(ft->rekey_coherence && ft_move_active(ft)))
		status = ft_ineq_two_pass(ft, iter, FT_LOOKUP_LE,
				FT_LOOKUP_LIMIT_LAST, wt);
	else
		status = cds_ft_lookup_inequality(ft, iter,
				FT_LOOKUP_LE, FT_LOOKUP_LIMIT_LAST);
	if (status != CDS_FT_STATUS_OK)
		iter->key_len = saved_key_len;
	return status;
}

enum cds_ft_status cds_ft_lookup_last(struct cds_ft *ft,
		struct cds_ft_iter *iter)
{
	return ft_lookup_last_walk(ft, iter, NULL);
}

/*
 * Shared, non-inlined copy of the inequality descent for the write path.  The
 * ordered-cell maintenance in ft-detach (ft_ord_cell_find_rel,
 * ft_ord_cell_find_pred_from_head, ft_merge_ord_interleave) reaches
 * cds_ft_lookup_inequality_impl at five sites.  The impl is force-inlined for
 * the read hot path.  The ft_ineq_* specializations DCE it on constant
 * mode/limit.  Without this copy, each of those write-side sites inlined the
 * full ~20 KB descent, ~90 KB total.  A #define in fractal-trie.c redirects
 * the mutation modules to this one shared copy.  Read-side callers keep the
 * inlined original.
 */
static enum cds_ft_status cds_ft_lookup_inequality_impl_shared(struct cds_ft *ft,
		struct cds_ft_iter *iter, enum ft_lookup_inequality mode,
		enum ft_lookup_limit limit, const bool use_keycopy,
		const bool seed_from_node, struct ft_visit_witness *wit)
{
	return cds_ft_lookup_inequality_impl(ft, iter, mode, limit, use_keycopy,
			seed_from_node, wit);
}
