// SPDX-FileCopyrightText: 2012-2026 Mathieu Desnoyers <mathieu.desnoyers@efficios.com>
//
// SPDX-License-Identifier: LGPL-2.1-only

/*
 * src/fractal-trie/ft-detach.h
 *
 * Userspace RCU library - Fractal Trie: detach a sub-trie into a transient trie.
 *
 * Implementation unit: #included once by fractal-trie.c, in dependency
 * order, into a single translation unit (preserves cross-module inlining).
 * Not a standalone header.
 */
#ifndef FRACTAL_TRIE_IMPL
#error "ft-detach.h is an implementation unit; #include it from fractal-trie.c only"
#endif

/*
 * The refusals of the subtree detach.  No peer writer can make
 * ft_detach_node refuse there:
 *  - cds_ft_detach holds the bulk gate and the FT-wide lock;
 *  - the merge detaches an exclusive source, whose caller serializes
 *    its writers;
 *  - an externally synchronized trie has its writers serialized by the
 *    caller too.
 * Only the lock fault knob can (cds_ft_fault_lock_countdown).  It
 * refuses once, then disarms itself.
 * So in a build without FEATURE_FT_FAULT_INJECT, the first refusal
 * means a broken invariant, and the process stops.
 *
 * A fault build re-descends after a refusal.  A refusal which never
 * ends would retry forever, so the process stops past
 * FT_DETACH_REFUSALS_MAX refusals in one op.  The bound only has to
 * exceed the one refusal of the lock knob.
 */
#ifdef FEATURE_FT_FAULT_INJECT
#define FT_DETACH_REFUSALS_MAX	1024U
#endif

/*
 * Stop the process: ft_detach_node returned @ret, which the subtree
 * detach cannot report.  @refusals is the count of refusals in this op.
 */
static __attribute__((noinline, cold, noreturn))
void ft_detach_keylen_abort(const struct cds_ft *ft, int ret,
		unsigned int refusals)
{
	if (ret == -EAGAIN)
		fprintf(stderr, "FT DETACH: the subtree detach of cds_ft %p "
			"refused %u times in one op.  No peer writer can "
			"refuse it: an invariant is broken.  Aborting.\n",
			(const void *) ft, refusals);
	else
		fprintf(stderr, "FT DETACH: the subtree detach of cds_ft %p "
			"returned %d, which needs a fold (-EDOM) or a peer "
			"writer (-ENOENT).  It has neither: an invariant is "
			"broken.  Aborting.\n", (const void *) ft, ret);
	fflush(stderr);
	abort();
}

/*
 * ft_detach_keylen - Internal detach helper.
 *
 * Identical to cds_ft_detach except that:
 *   - @key_len is already resolved into bytes (no CDS_FT_LEN_DEFAULT).
 *   - The fixed-length-vs-non-root rejection is NOT performed.  See
 *     ft_graft_keylen for the merge use case that motivates this.
 *   - Argument NULL check and the FT_TP_KEY/FT_TP tracepoints are
 *     the public wrapper's responsibility.
 *
 * A non-root detach in a fixed-length group returns a subtree handle
 * whose keys are shorter than the group's fixed length.  This handle is
 * for internal use only.  Re-graft it with ft_graft_keylen at the same
 * prefix before any public API consumer uses it.
 */
static
enum cds_ft_status ft_detach_keylen(struct cds_ft *ft,
		const uint8_t *_key, size_t key_len,
		struct cds_ft **result_ft)
{
	struct cds_ft *detached;
	struct cds_ft_inode_flag *child;
	enum cds_ft_status status;
	struct ft_op optxn;
	unsigned int refusals = 0;

	*result_ft = NULL;

	CDS_FT_SCOPED_WRITER(ft);
	ft_txn_op_init(ft, &optxn);
	ft_op_plain_begin(ft, &optxn);

	const struct cds_ft_key_map *km = &ft->group->key_map;
	uint8_t ordinal_buf[FT_MAX_KEY_LEN];
	const uint8_t *key;

	if (caa_likely(km->identity)) {
		key = _key;
	} else {
		ft_key_to_ordinals(ordinal_buf, _key, key_len, km);
		key = ordinal_buf;
	}

	if (key_len == 0) {
		struct cds_ft_metadata *rmeta = ft_root_metadata(ft);
		struct cds_ft_inode *fresh_node;
		struct cds_ft_metadata *fresh_meta;
		/*
		 * The root split counter: the moved root has no count word,
		 * so sum its children (design section 9.1.5.1).  The bulk
		 * window excludes the writers of @ft, so the sum is exact.
		 * The sum and the root swap which moves the summed keys sit
		 * in one FT-wide-lock section: no drain seam
		 * (ft_writer_lock_gp_wait) comes between them, or point
		 * writers could change the count first.  @rs_seam checks it.
		 */
		unsigned long rs_count = 0, rs_seam = FT_SEAM_NONE;

		/* Check if source trie is empty. */
		if (ft_meta_nr_child(rmeta) == 0 && !rmeta->external_nodes)
			return CDS_FT_STATUS_NOT_FOUND;
		if (ft->rank_root_split) {
			rs_count = ft_rank_count_at(ft, ft->root);
			rs_seam = FT_SEAM_SNAP();
		}

		status = cds_ft_create(ft->group, NULL, &detached);
		if (status != CDS_FT_STATUS_OK)
			return status;
		/*
		 * The detached trie is returned exclusive: no external
		 * handle to @detached existed before this call, so no
		 * RCU reader can be inside it at return.  A subsequent
		 * graft of @detached therefore skips its synchronize_rcu,
		 * coalescing the detach+graft pair to a single grace
		 * period.  Callers that publish @detached to concurrent
		 * readers must call cds_ft_make_shared first.
		 */
		detached->exclusive = true;
#ifdef FEATURE_FT_VERIFY_AT_MUTATION
		/*
		 * Carry the source's verify-at-mutation cadence into the
		 * detached trie.  Otherwise the detached trie would reset
		 * to the default period of 1.  That brings back the O(N)
		 * per-mutation cost on the detached subtree.  The source
		 * was tuned to a larger period to avoid exactly that cost.
		 * The counter is reset (calloc'd in cds_ft_create).
		 */
		detached->verify_at_mutation_period = ft->verify_at_mutation_period;
#endif

		/*
		 * Pre-reserve the root-swap flip-txn (root + head/tail) BEFORE the
		 * swap.  At this point @ft is still pristine.  @detached owns
		 * only its own empty root.  So an OOM here aborts cleanly: tear
		 * down @detached and leave @ft untouched.  List off uses the
		 * lone-edge ft_root_edge_flip below (no txn).  This is the
		 * whole-trie root detach, not a hot path.
		 */
		struct ft_flip_txn *root_txn = NULL;

		if (ft->group->ordered_list_set) {
			root_txn = ft_flip_txn_create_bounded(ft,
				FT_ROOT_LIST_SWAP_MAX_EDGES,
				ft_op_is_plain(&optxn));
			if (!root_txn) {
				cds_ft_destroy(detached);
				return CDS_FT_STATUS_MEMORY_ERROR;
			}
		}

		/*
		 * Allocate a fresh empty root for the source trie
		 * before swapping.
		 */
		fresh_node = alloc_cds_ft_node(ft, &ft_types[0], &fresh_meta);
		if (!fresh_node) {
			if (root_txn)
				ft_flip_txn_destroy(root_txn);
			cds_ft_destroy(detached);
			return CDS_FT_STATUS_MEMORY_ERROR;
		}
		/* Fresh root for @ft: name its owner while still invisible. */
		fresh_meta->parent_word = ft_trie_parent(ft);
		/*
		 * It becomes the source's root.  Give it the state of a new
		 * root, as cds_ft_create does (design section 7.5).  The
		 * detached root keeps its depth, 0, and its state.
		 */
		ft_rank_build_state(ft, fresh_meta, 0, NULL, NULL);

		/*
		 * Move the source root into the detached trie.
		 * Free the empty root that cds_ft_create allocated for
		 * the detached trie, and replace it with the source root.
		 * @detached is a fresh handle not yet returned to the caller.
		 * So its empty root was never reader-visible.  Free it
		 * UNPUBLISHED: immediately, with no grace period and no
		 * freeze-on-free tombstone.  It was never live in any trie.
		 */
		free_cds_ft_node_unpublished(detached, ft_node_ptr(detached->root));
		/* No readers in detached root yet. */
		detached->root = ft->root;
		FT_TP(root_publish, (const void *) detached,
			(const void *) detached->root);
		/*
		 * The node changes trie, so its back-edge must name @detached:
		 * it still names @ft.  The node is still @ft's live root until
		 * the root flip below, so @ft's readers can load this word.
		 * Store it with CMM_STORE_SHARED for them.  The pair cannot
		 * tear: the old and the new parent word are both root
		 * positions, and ft_resolve_parent_slot returns the trie's root
		 * slot for a root position without reading the offset.
		 */
		{
			struct cds_ft_metadata *m = cds_ft_item_to_metadata(
				ft_node_ptr(detached->root));

			uatomic_store(&m->parent_word, ft_trie_parent(detached));
			ft_meta_parent_slot_offset_set(m, 0);
		}
		uatomic_store(&detached->max_used_key_len,
			      uatomic_load(&ft->max_used_key_len, CMM_RELAXED),
			      CMM_RELAXED);
		ft_forget_key_len_walk(ft);

		/*
		 * Give source a fresh empty root.  A root detach moves the
		 * WHOLE trie.  So when the ordered list is enabled, @ft's
		 * entire ordered cell run becomes @detached's:
		 *   - The cells' internal links are unchanged.
		 *   - @ft's root swap and its sentinel clear are fused into
		 *     ONE flip (ft_root_list_swap_publish, src/disappear
		 *     side).  A concurrent reader never sees @ft with its
		 *     structure emptied but its ordered list still populated,
		 *     or the reverse.  A reader mid-iteration follows its RCU
		 *     snapshot into @detached.
		 *   - The run's OUTER links (first->prev, last->next) are NOT
		 *     relinked in that flip (relink_dest NULL).  They stay at
		 *     @ft's sentinel, which is straddler-safe.  They move to
		 *     @detached's sentinel only after the drain
		 *     (ft_ord_finalize_circular).
		 * @detached has no readers yet, so point its sentinel at the run
		 * with plain stores.
		 */
		if (ft->group->ordered_list_set) {
			struct ft_ord_cell *first = ft_ord_first(ft);
			struct ft_ord_cell *last = ft_ord_last(ft);

			/*
			 * relink_dest NULL: clear @ft's sentinel and swap
			 * the root.  Do NOT relink the moved run's outer
			 * links in the flip.  They stay pointing at @ft's
			 * (cleared) sentinel.  An @ft reader straddling the
			 * move recognises that sentinel as its own end.  It
			 * would dereference a foreign @detached sentinel as
			 * a cell.  @detached has no readers, so point its
			 * sentinel at the run by plain store.  The run's
			 * outer links are finalized to @detached's sentinel
			 * after the drain below (ft_ord_finalize_circular).
			 */
			ft_root_list_swap_publish(ft, root_txn, &ft->root,
				ft->root, ft_node_flag(fresh_node, 0),
				first, NULL, last, NULL, NULL, false);
			if (first) {
				detached->ord_sentinel.node.next =
					ft_ord_cell_lnode(first);
				detached->ord_sentinel.node.prev =
					ft_ord_cell_lnode(last);
			}
		} else {
			/*
			 * No ordered list: the root pointer is the only
			 * reader-visible slot.  Still express it as a
			 * single-edge flip descriptor.  It commits as one
			 * release store, like a bare rcu_assign_pointer.
			 * This keeps the root swap a recorded edge like
			 * every other structural publish.
			 */
			ft_root_edge_flip(ft, &ft->root, ft->root,
				ft_node_flag(fresh_node, 0));
		}
		/* The root split counter: the swap moved the keys. */
		FT_SEAM_CHECK(rs_seam);
		ft_root_split_add(ft, -(long) rs_count);
		ft_root_split_add(detached, (long) rs_count);
		FT_TP(root_publish, (const void *) ft, (const void *) ft->root);

		/*
		 * Drain @ft's readers that entered before the root swap.  They
		 * may still be inside the moved subtree, or parked in the moved
		 * ordered run.  The exclusivity promise on @detached must hold
		 * at return, not eventually.  Two things rely on it:
		 *   - a later graft skips ITS grace period;
		 *   - mutation frees on @detached are SYNCHRONOUS.
		 * Skip for exclusive sources, which carry no RCU readers by
		 * construction.
		 */
		if (!ft->exclusive)
			ft_writer_lock_gp_wait(ft);

		/*
		 * Drain done: restore @detached's list to circular form.  The
		 * moved run's outer links were left at @ft's sentinel for
		 * straddler safety.  Point them at @detached's sentinel now,
		 * for its own removes and reverse walks.
		 */
		if (ft->group->ordered_list_set)
			ft_ord_finalize_circular(detached);

		*result_ft = detached;
		return CDS_FT_STATUS_OK;
	}

	/*
	 * key_len > 0: a plain key-guided descent to the detach target
	 * @child.  No branch-point snapshot is tracked here.  ft_detach_node
	 * starts from @child's own slot.  It finds the surviving ancestor by
	 * climbing parent pointers, the same upward walk as cds_ft_remove's
	 * count==1 prune.  So the descent only has to locate @child, its
	 * slot and its parent.
	 *
	 * A refused ft_detach_node comes back here (see
	 * FT_DETACH_REFUSALS_MAX).
	 */
retry:
	{
		struct ft_descent d;
		const uint8_t *ik = key;
		/* The key ends this many bytes into the run @child. */
		unsigned int cut = 0;

		ft_descent_init(&d, ft);

		for (; d.depth < key_len; ) {
			uint8_t kv;

			if (!d.nf)
				return CDS_FT_STATUS_NOT_FOUND;
			if (ft_node_external(d.nf))
				return CDS_FT_STATUS_NOT_FOUND;
			if (ft_node_compressed(d.nf)) {
				struct cds_ft_compressed_node *cn =
					ft_compressed_node_ptr(d.nf);
				unsigned int remaining =
					(unsigned int) (key_len - d.depth);

				/*
				 * The run's bytes must match the key.  A key
				 * that ends inside the run detaches the run's
				 * tail: stop at the run, and build the
				 * detached root from the bytes after the cut.
				 * This is the rekey's src_cut.
				 */
				if ((unsigned int) cn->len > remaining) {
					if (ft_match_compressed_key(ik, cn,
							remaining) != remaining)
						return CDS_FT_STATUS_NOT_FOUND;
					cut = remaining;
					break;
				}
				if (ft_match_compressed_key(ik, cn,
						(unsigned int) cn->len) !=
						(unsigned int) cn->len)
					return CDS_FT_STATUS_NOT_FOUND;
				ft_descent_traverse_compressed(ft, &d, cn, &ik);
				continue;
			}
			kv = *(ik++);
			ft_descent_step(ft, &d, kv);
		}

		child = d.nf;

		if (!child)
			return CDS_FT_STATUS_NOT_FOUND;

		/*
		 * Compute the external node count of the subtree
		 * being detached before it is removed from the trie.
		 */
		{
			unsigned long detached_count;
			/* No seam between the count read and its add. */
			unsigned long dc_seam = FT_SEAM_SNAP();
			struct ft_glue glue;
			struct cds_ft_inode_flag *new_root = NULL;

			if (!ft_node_external(child)) {
				struct cds_ft_metadata *child_meta =
					cds_ft_item_to_metadata(
						ft_node_ptr(child));
				/*
				 * Read the exact count: an uncounted node
				 * holds no count (design section 7.5).  No
				 * other writer changes a count in the bulk
				 * window before the seam below.
				 */
				detached_count = ft_rank_uncounted_on(ft) ?
					ft_rank_count_at(ft,
						ft_resolve_skip_compressed(ft,
							child)) :
					ft_nr_keys_get(child_meta);
			} else {
				detached_count = 1;	/* One key (possibly with duplicates). */
			}

			/*
			 * Non-root detach STRIPS the @key prefix from every
			 * moved leaf, so the detached leaves carry a key that no
			 * longer matches their (now-shallower) position.  Create
			 * the detached trie with speculative keys OFF: its
			 * lookups reconstruct the key from the structure (EAGER)
			 * and never read the stale stored field.  The app may
			 * re-stamp the leaves and create a speculative trie if it
			 * needs speculative lookups on the detached data.  (Root
			 * detach, above, preserves every key and keeps the
			 * group's speculative mode.)
			 */
			struct cds_ft_attr detached_attr = {
				.speculative_keys_disabled = true,
			};

			status = cds_ft_create(ft->group, &detached_attr,
					&detached);
			if (status != CDS_FT_STATUS_OK)
				return status;
			ft_glue_init(&glue);
			glue.op = &optxn;
			/*
			 * The detached trie is returned exclusive.  The
			 * synchronize_rcu below drains in-flight readers of
			 * the source.  Only then is @child published as
			 * @detached's root.  So no RCU reader is inside
			 * @detached at return.  Callers that publish
			 * @detached to concurrent readers must call
			 * cds_ft_make_shared first.
			 */
			detached->exclusive = true;
#ifdef FEATURE_FT_VERIFY_AT_MUTATION
			/* Mirror of the root-detach branch above; see rationale there. */
			detached->verify_at_mutation_period = ft->verify_at_mutation_period;
#endif

			/*
			 * Materialize the detached trie's internal root NOW.
			 * Build it invisibly, while nothing has been published.
			 * The trie root invariant requires an internal node.
			 * A compressed/skip-compressed @child needs fresh
			 * allocations to peel its first path byte.  This is
			 * the LAST fallible step.  After the detach publish
			 * there would be no rollback.  The subtree would be
			 * unreachable from both tries: silent data loss.
			 *   - @glue tracks the fresh nodes.
			 *   - The live grandchild's back-pointer flip is
			 *     deferred to the post-drain commit below.
			 *   - The peeled compressed node's free is deferred
			 *     likewise.
			 * An abort leaves the source pristine.
			 */
			if (!ft_node_external(child)) {
				new_root = ft_make_root_internal_glue(detached,
						&glue, child, cut,
						ft_op_is_plain(&optxn));
				if (new_root ==
				    (struct cds_ft_inode_flag *) (long) -ENOMEM) {
					ft_glue_abort(detached, &glue);
					cds_ft_destroy(detached);
					return CDS_FT_STATUS_MEMORY_ERROR;
				}
			}

			/*
			 * Detach child from the source trie and prune
			 * empty branches above.  After this, child is
			 * no longer reachable from the live trie for
			 * new readers.
			 */
			{
				/*
				 * Subtree-move detach
				 * (free_detached_subtree == false): preserve
				 * @child as the root of the new @detached
				 * trie.  ft_detach_node starts from @child's
				 * own slot.  It then does this:
				 *   - climbs parent pointers to the
				 *     surviving ancestor and unlinks the
				 *     branch there;
				 *   - in free-walk phase 1, reclaims the
				 *     intermediate single-child chain (the
				 *     @nr_clear elevated links).
				 * Phase 2 would free @child and below.  It
				 * is gated off for move-style.
				 *
				 * Ordered list on: the detached subtree's
				 * keys form a contiguous run in @ft's
				 * ordered cell list.  Capture that run's
				 * endpoints: the structural min/max heads
				 * of the intact @child subtree.  A prefix
				 * key at the detach point, if any, is the
				 * run minimum.  Hand the endpoints to
				 * ft_detach_node with a deferred-publish
				 * @pub.  The structural unlink and the
				 * ordered-cell run-detach then commit in
				 * ONE flip.  A reader never sees the run
				 * gone from the structure but still in the
				 * ordered list, or the reverse.  @run.armed
				 * reports that the flip carried the run.
				 */
				struct ft_remove_pub pub = { .armed = false };
				struct ft_detach_run run = { .armed = false };
				struct ft_remove_pub *pubp = NULL;
				struct ft_detach_run *runp = NULL;
				int ret;

				if (ft->group->ordered_list_set) {
					run.into = detached;
					run.rfirst = ft_subtree_minmax_head(ft, child, false);
					run.rlast = ft_subtree_minmax_head(ft, child, true);
					pubp = &pub;
					runp = &run;
				}
				/*
				 * Fold the whole-subtree count removal onto
				 * the structural unlink.  @count_delta
				 * -detached_count rides ft_detach_node's own
				 * commit.  So the surviving ancestor's
				 * -detached_count walk flips ATOMICALLY with
				 * the detach.  It is exact under concurrent
				 * writers.  It uses the same
				 * magnitude-agnostic machinery as the leaf
				 * -1 fold.  There is no pre-decrement.
				 * There is no post-detach propagate walk
				 * over the now-freed intermediate chain.
				 */
				struct ft_lock_ctx lctx;

				/*
				 * JOIN THE ESCALATION LANE for the lock-set
				 * this detach takes.  The op has no retry loop
				 * of its own, so it needs no AGING.  It needs
				 * DEFERENCE.  ft_op_begin() queues it behind a
				 * global episode.  It ignores the want set of
				 * a scoped episode, since it holds the FT-wide
				 * lock.  A refusal here would abort the
				 * process (ft_detach_keylen_abort).  A peer
				 * which loses to this detach adds the word to
				 * the set.  After FT_LANE_WANT_M lost
				 * attempts, the peer's episode turns global.
				 *
				 * ★ THE BRACKET IS THIS CALL AND NOTHING MORE.
				 * ft_detach_keylen waits for a grace period
				 * after it (ft_writer_lock_gp_wait, below: one
				 * on each of the two paths).  A
				 * writer parked on the escalation lane is an
				 * ONLINE, non-quiescent QSBR reader.  Such a
				 * reader stops the grace period the writer
				 * would then wait for.  ft_writer_lock_gp_wait
				 * asserts this rule (!ft_op_in_lane).
				 * ft_detach_node itself takes no grace period.
				 * There is no ft_writer_lock_gp_wait anywhere
				 * in ft-remove.h.  So a bracket around exactly
				 * this call is provably clear of one.
				 */
#ifdef FEATURE_FT_FAULT_INJECT
				/*
				 * Sample the knob before the detach: it
				 * disarms itself when it fires.
				 */
				const bool fault_armed = ft_fault_lock_armed();
#endif

				ft_op_begin(&optxn);
				ft_lock_ctx_init(&lctx, NULL, &optxn);
				ret = ft_detach_node(ft, &lctx, d.nfp, d.up[0].slot, d.depth,
						false, NULL, pubp, runp, NULL, NULL, 0,
						-(long) detached_count, NULL, false,
						NULL, NULL,
						false /*bulk: never in place*/);
				ft_op_end(&optxn);
				assert(ret != -ENOENT);
				if (ret < 0) {
					/*
					 * Every error here leaves @ft
					 * pristine.  The deferred flip
					 * never ran, and run.armed
					 * stays false.  The folded
					 * count edges were in a txn
					 * which did not commit, so none
					 * of them was applied.
					 */
					ft_glue_abort(detached, &glue);
					cds_ft_destroy(detached);
					switch (ret) {
					case -ENOMEM:
					case FT_COMMIT_ENOMEM:
#ifdef FEATURE_FT_FAULT_INJECT
						if (ret == FT_COMMIT_ENOMEM)
							uatomic_inc(&cds_ft_cov_detach_commit_enomem);
#endif
						return CDS_FT_STATUS_MEMORY_ERROR;
					case -EAGAIN:
						refusals++;
#ifdef FEATURE_FT_FAULT_INJECT
						urcu_assert_debug(fault_armed);
						uatomic_inc(&cds_ft_cov_detach_refusals);
						if (refusals <= FT_DETACH_REFUSALS_MAX)
							goto retry;
#endif
						/* fallthrough */
					default:
						ft_detach_keylen_abort(ft, ret,
							refusals);
					}
				}
				/*
				 * The root split counter: the detach commit
				 * moved @detached_count keys out of @ft.  No
				 * other thread sees the result trie yet, so
				 * no writer changes it before this add
				 * (design section 9.1.5.1).  The count read
				 * above and this commit sit in one
				 * FT-wide-lock section: ft_detach_node takes
				 * no drain seam (ft_writer_lock_gp_wait).
				 */
				FT_SEAM_CHECK(dc_seam);
				ft_root_split_add(ft, -(long) detached_count);
				ft_root_split_add(detached, (long) detached_count);
				/*
				 * The structural flip carried the run on
				 * every success path, so nothing is left to
				 * unsplice.  This rests on two callee facts:
				 * - _ft_node_replace_ptr arms @pub for every
				 *   non-NULL newptr, whatever @in_place is
				 *   (ft_popcount_node_replace_ptr and
				 *   ft_pigeon_node_replace_ptr in
				 *   ft-mutation-node.h).  So a promote takes
				 *   ft_detach_node's pub-armed arm, which
				 *   commits through ft_remove_one_commit and
				 *   carries @run.
				 * - ft_node_recompact sets *@old_node_ret on
				 *   every 0 return (its FT_RECOMPACT_DEL
				 *   tail in ft-mutation-node.h).  So a
				 *   delete takes ft_detach_node's fused
				 *   recompaction arm, which carries @run.
				 * The shape-D collapse and the promote into
				 * a compressed parent need no such fact:
				 * both pass @run to ft_remove_commit_rec
				 * directly.
				 * If either fact changes, the run stays
				 * linked in @ft's list while its subtree is
				 * gone.  An unarmed @run stops every build.
				 */
				if (caa_unlikely(ft->group->ordered_list_set &&
						!run.armed)) {
					fprintf(stderr, "FT DETACH: the subtree detach left its run in the ordered list\n");
					fflush(stderr);
					abort();
				}
			}

			/*
			 * If the detached child is an internal node, it
			 * becomes the detached trie's root directly.
			 * Its metadata.external_nodes carries the
			 * entries at the detach key, which become
			 * NIL-key entries in the detached trie.  Free
			 * the empty root that cds_ft_create allocated
			 * and replace it.
			 *
			 * If the child is an external node, place it in
			 * the detached trie's (empty) root metadata as
			 * a NIL-key entry.
			 */
			if (!ft_node_external(child)) {
				/*
				 * Drain source-trie readers that entered
				 * before ft_detach_node published the unlink.
				 * They may still hold pointers into @child's
				 * subtree.  Without this grace period, such a
				 * reader's going-up walk can go wrong:
				 *   - it observes the @child.parent = NULL
				 *     store published below, while its
				 *     @cur_nf is still a node inside the
				 *     subtree;
				 *   - it breaks out of its walk as if it had
				 *     reached @ft's root;
				 *   - it returns a spurious result drawn from
				 *     the now-detached internal pointer chain.
				 * This is the escape that the
				 * inv_ordered_no_escape_graft invariant guards
				 * against.  Skip for exclusive sources: those
				 * carry no RCU readers by construction.
				 *
				 * After this grace period, no reader holds a
				 * pointer into @child's subtree.  @detached is
				 * also a fresh handle.  So @detached has no
				 * concurrent readers and is returned in
				 * exclusive mode.  A later graft of @detached
				 * therefore skips its own GP.  The
				 * detach+graft pair costs a single grace
				 * period.
				 */
				if (!ft->exclusive)
					ft_writer_lock_gp_wait(ft);
				/*
				 * COMMIT (failure-free): the internal root was
				 * materialized build-invisibly BEFORE the
				 * detach published anything (see the
				 * ft_make_root_internal_glue call above).
				 * Then, in order:
				 *   - wire the deferred live back-pointer of
				 *     the grandchild moved under the fresh
				 *     cluster.  This is safe now: the drain
				 *     above guarantees no reader still
				 *     up-walks from inside the subtree;
				 *   - install the root;
				 *   - reclaim the peeled-away compressed node.
				 */
				ft_glue_apply_deferred(detached, &glue);
				/*
				 * @detached is a fresh handle with no readers
				 * yet.  Its placeholder empty root was never
				 * reader-visible.  So free it UNPUBLISHED:
				 * immediately, with no tombstone.  It was
				 * never live.
				 */
				free_cds_ft_node_unpublished(detached,
					ft_node_ptr(detached->root));
				/* No readers in detached root yet. */
				detached->root = new_root;
				FT_TP(root_publish, (const void *) detached,
					(const void *) detached->root);
				/*
				 * This node is now @detached's root: name that
				 * trie in its back-edge.  @detached has no
				 * readers yet, so a plain store is enough.
				 */
				{
					struct cds_ft_metadata *m = cds_ft_item_to_metadata(
						ft_node_ptr(new_root));
					m->parent_word = ft_trie_parent(detached);
#ifdef FEATURE_FT_SKIP_COMPRESSED
					ft_meta_parent_slot_offset_set(m, 0);
#endif
				}
				/*
				 * Re-state the detached content (design
				 * sections 7.4 and 7.5).  It moved to a smaller
				 * depth: the nodes which land below the
				 * uncounted depth are demoted and pinned.  The
				 * seam above waited for a grace period, and the
				 * detach's count fold committed before it.  So
				 * no reader of @ft reaches these nodes, no fold
				 * bakes into them later, and @detached is
				 * exclusive: the walk uses plain stores.
				 *
				 * Any change here must keep the walk's
				 * preconditions:
				 *   - it runs after the last seam, or on an
				 *     exclusive source, which has no seam and
				 *     no reader;
				 *   - no count fold ever runs into @detached;
				 *   - every fresh node of this path is tracked
				 *     in glue.built
				 *     (ft_make_root_internal_glue).
				 */
				if (detached->rank_state) {
					struct ft_rank_restate rs = {
						.ft = detached, .glue = &glue,
					};
					struct cds_ft_inode_flag *rc =
						ft_resolve_skip_compressed(ft,
							child);

					/*
					 * When the detach cuts a run at its
					 * start (cut 0), a fresh root of
					 * @detached replaces the run.  It
					 * starts where the run started, so it
					 * takes the run's place: rule 1 of
					 * design section 7.3.
					 */
					if (!cut && ft_node_compressed(rc))
						rs.replaced =
							ft_flag_to_metadata(ft,
								rc);
					(void) ft_rank_restate_walk(&rs,
						detached->root, 0, NULL);
				}
				ft_glue_free_old(detached, &glue);
				ft_glue_fini(&glue);
			} else {
				struct cds_ft_metadata *dmeta =
					ft_root_metadata(detached);

				/*
				 * Drain source-trie readers here too.  They
				 * may still be parked in one of these places:
				 *   - on the detached external chain (a
				 *     lookup that returned the head, or a
				 *     duplicate-chain walk);
				 *   - in the moved ordered run.
				 * The exclusivity promise on @detached must
				 * hold AT RETURN.  A later graft of @detached
				 * legitimately skips its own grace period.
				 * Exclusive-mode mutations free SYNCHRONOUSLY.
				 * So a parked reader would dereference freed
				 * memory.  The drain also precedes the prev
				 * re-point below.  So no reader's up-walk from
				 * the chain head can escape into @detached's
				 * root.  Skip for exclusive sources (no RCU
				 * readers by construction).
				 */
				if (!ft->exclusive)
					ft_writer_lock_gp_wait(ft);
				/*
				 * No re-state walk: the detached content is
				 * one leaf, which has no state.  The root of
				 * @detached is the one cds_ft_create built,
				 * with the state of a new root.  The count
				 * store below leaves an uncounted root alone.
				 */
				ft_metadata_set_external_nodes(detached->root, dmeta,
					(struct cds_ft_node *)
					ft_node_ptr(child));
				/*
				 * detached->root: parent is legitimately NULL.
				 * Pair the prev publish for consistency.
				 */
				ft_publish_external_nodes_prev(ft, detached->root,
					(struct cds_ft_node *)
					ft_node_ptr(child));
				ft_nr_keys_store(detached, dmeta, detached_count, CMM_RELAXED);
			}
		}
		{
			size_t fm = uatomic_load(&ft->max_used_key_len,
						 CMM_RELAXED);
			uatomic_store(&detached->max_used_key_len,
				      fm > key_len ? fm - key_len : 0,
				      CMM_RELAXED);
			ft_forget_key_len_walk(ft);
		}

		/*
		 * Restore @detached's ordinal-cell list to its circular
		 * form.  The drains above have retired any @ft reader
		 * straddling the moved run.  The run-install left the
		 * run's outer links at @ft's former neighbours, which is
		 * straddler-safe.  Point them at @detached's sentinel now,
		 * for the exclusive trie's own removes and reverse walks.
		 */
		if (ft->group->ordered_list_set)
			ft_ord_finalize_circular(detached);

		*result_ft = detached;
		return CDS_FT_STATUS_OK;
	}
}

enum cds_ft_status cds_ft_detach(struct cds_ft *ft,
		const uint8_t *_key, size_t _key_len,
		struct cds_ft **result_ft)
{
	size_t key_len;
	enum cds_ft_status status;
	FT_BW_OP(FT_BW_DETACH);

	FT_TP_KEY(detach_enter, ft, _key, _key_len);

	*result_ft = NULL;

	if (!ft) {
		FT_TP(detach_exit, (int) CDS_FT_STATUS_INVALID_ARGUMENT_ERROR);
		return CDS_FT_STATUS_INVALID_ARGUMENT_ERROR;
	}
	/*
	 * Root-level detach (key_len == 0) is valid for both
	 * variable-length and fixed-length groups.  See cds_ft_graft.
	 */
	if (_key_len == 0) {
		key_len = 0;
	} else {
		key_len = ft_key_len(ft, _key_len);
		if (!valid_key_len(ft, key_len) ||
				ft->group->key_len != CDS_FT_LEN_VARIABLE) {
			FT_TP(detach_exit, (int) CDS_FT_STATUS_INVALID_ARGUMENT_ERROR);
			return CDS_FT_STATUS_INVALID_ARGUMENT_ERROR;
		}
	}

	{
		/* G5.5: point ops on @ft take the FT-wide lock for this window. */
		CDS_FT_SCOPED_BULK_GATE(ft, FT_BULK_WRITER_ONLY);

		status = ft_detach_keylen(ft, _key, key_len, result_ft);
	}
	FT_TP(detach_exit, (int) status);
	return status;
}

