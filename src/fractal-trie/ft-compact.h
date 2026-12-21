// SPDX-FileCopyrightText: 2012-2026 Mathieu Desnoyers <mathieu.desnoyers@efficios.com>
//
// SPDX-License-Identifier: LGPL-2.1-only

/*
 * src/fractal-trie/ft-compact.h
 *
 * Userspace RCU library - Fractal Trie: cds_ft_compact: node and ordinal-cell relocation.
 *
 * Implementation unit: #included once by fractal-trie.c, in dependency
 * order, into a single translation unit (preserves cross-module inlining).
 * Not a standalone header.
 */
#ifndef FRACTAL_TRIE_IMPL
#error "ft-compact.h is an implementation unit; #include it from fractal-trie.c only"
#endif

/*
 * cds_ft_compact internals.
 *
 * Relocate every internal node of a trie into fresh, densely-packed
 * allocations, in DFS descent order.  This defragments the node arenas.
 * The old ranges drain as relocated nodes are freed.  The allocator reclaims
 * the ranges that become empty (see ft_do_free_item).
 *
 * The relative layout order is not a measurable performance lever: DFS,
 * BFS+DFS and density-DFS all tie.  The win is to recover the locality lost
 * to churn/graft, so we use plain DFS.
 *
 * Concurrency: point writers may run beside a step.  Each relocation takes
 * the lock set of the node it moves, like a point op, and checks its plan
 * under it.  A stale plan returns -EAGAIN, and the descent walks the key
 * again (FT_COMPACT_DESCEND_RETRIES).  A bulk op may run between two steps
 * (see cds_ft_compact_step).  Concurrent RCU readers are fine.  Each node is
 * republished (ft_node_recompact) and its old copy is RCU-freed
 * (cds_ft_free_item).  So a reader observes the old or the new node, never a
 * freed one.
 *
 * ft_compact_relocate_compressed relocates the compressed nodes too:
 * - A traditional compressed node is relocated through its grandparent
 *   slot.
 * - A skip-compressed node is recovered from its skip pointer with
 *   ft_skip_to_compressed.  The grandparent slot is not repointed: it holds
 *   a skip pointer to the target, not to cn.
 *
 * This covers a skip whose target is an external leaf.  cn is relocated.
 * The leaf is not, because leaves are application-owned.  The descent ends
 * at the loop's ft_node_external check.
 *
 * An internal skip target is then relocated through cn->child.  There, the
 * dual-pointer publish of ft_node_recompact updates both cn->child and the
 * skip pointer.
 */
/* A relocation publish is at most the forward edge + a compressed parent's SKIP_X dual. */
#define FT_RELOCATE_COMMIT_MAX_EDGES	2
/*
 * Relocate the internal node @nf, which the descent read from *@holder, into
 * a fresh slot.  RCU-free the old one.  On failure, leave the node in place
 * and set *@bail to the errno:
 * - -ENOMEM: an allocation failed.  The caller stops the pass rather than
 *   walk into more failed allocations.
 * - -EAGAIN: a point writer changed *@holder or a node of the lock set since
 *   the descent read it (see ft_node_recompact).  The caller walks the key
 *   again.
 *
 * @ctx carries the walk's held set and op handle into the recompaction's {C, P,
 * GP} acquire.
 */
static
void ft_compact_relocate_at(struct cds_ft *ft,
		struct cds_ft_inode_flag **holder,
		struct cds_ft_inode_flag *nf,
		const struct ft_lock_ctx *ctx,
		int *bail)
{
	unsigned int type_index = ft_node_type(nf);
	struct cds_ft_inode *node = ft_node_ptr(nf), *old_ret = NULL;
	struct cds_ft_metadata *meta = cds_ft_item_to_metadata(node);
	/*
	 * Before any lock: a point writer may be committing this word.  So
	 * load it atomically, and resolve a parked proxy through the word.
	 * The value only sizes the reservation below.
	 */
	struct cds_ft_inode_flag *parent =
		ft_parent_node(ft_load_resolved(meta->parent_word));
	struct ft_pub_rec rec = { .ctx = ctx, .n = 0 };
	const bool plain = ft_lock_ctx_plain(ctx);
	struct ft_flip_txn *txn = NULL;
	int ret;

	/*
	 * The recompacted node's forward publish carries a SKIP_X dual when its
	 * parent is compressed.  The dual is a second reader-visible edge.
	 * Either way, the freeze-on-free tombstone of the old copy that this
	 * relocation retires is recorded into the SAME commit (atomic detach,
	 * §4.B).
	 *
	 * So ALWAYS pre-reserve a bounded txn BEFORE ft_node_recompact.  It
	 * holds the forward edge, the SKIP_X dual for a compressed parent, and
	 * the tombstone.
	 *
	 * The reservation comes first because ft_node_recompact records into
	 * it.  The copied slots and the children's re-parent
	 * (ft_reparent_record) ride this txn, so they flip in the same commit
	 * as the forward publish.
	 *
	 * A non-compressed parent was formerly a lone on-stack forward store.
	 * It is now a 2-edge flip (forward + tombstone).
	 *
	 * A reservation failure leaves the node in place.  This is the same
	 * best-effort contract as a node / cell allocation failure.  Nothing
	 * reader-visible has changed.  Nothing is reserved-but-leaked at the
	 * return.
	 */
	{
		unsigned int cap = (parent && (ft_node_compressed(parent) ||
				ft_node_skip_compressed(parent))) ?
			FT_RELOCATE_COMMIT_MAX_EDGES + 1 : 2;

		txn = ft_flip_txn_create_bounded(ft, cap, plain);
		if (!txn) {
			*bail = -ENOMEM;
			return;		/* OOM: best-effort, leave in place */
		}
	}
	ret = ft_node_recompact(FT_RECOMPACT_RELOCATE, ft, type_index,
			&ft_types[type_index], node, meta, holder,
			0, NULL, NULL, NULL, &old_ret, holder == &ft->root,
				false, &rec, txn, NULL, ctx, plain);
	if (ret != 0) {
		/*
		 * The recompact failed.  The cause is one of:
		 * - a node or reservation failure inside the recompact, before
		 *   any reader-visible store;
		 * - the copy met a peer's parked flip proxy and abandoned
		 *   itself;
		 * - a lock-set acquire that a peer already holds;
		 * - under the locks, the slot no longer holds the planned
		 *   node: a point writer changed it.
		 *
		 * Every one of them returns before the child re-parent sweep.
		 * So nothing was recorded into @rec, no mark is still held and
		 * no copy is unfreed.  Best-effort: leave the node in place.
		 * A later compaction pass retries a bailed relocation.
		 *
		 * Point writers run beside the step, so the contended causes
		 * do occur.  @bail keeps -EAGAIN apart from -ENOMEM.
		 * cds_ft_compact_step reports -EAGAIN as CDS_FT_COMPACT_BUSY,
		 * not _OOM.  A caller told OOM frees memory.  A caller told
		 * BUSY only resumes.  Before that, the descent walks the key
		 * again (FT_COMPACT_REPLAN_OR_STOP).
		 */
		if (txn)
			ft_flip_txn_destroy(txn);	/* reserved, unused */
		*bail = ret;		/* -EAGAIN (contended) or -ENOMEM, kept apart */
		return;
	}
	/*
	 * Commit atomically, through the pre-reserved @txn:
	 * - the recorded forward publish;
	 * - a compressed parent's SKIP_X dual;
	 * - the old copy's freeze-on-free tombstone.
	 *
	 * This is the moment the relocated node becomes reader-reachable at
	 * *holder and the old copy is frozen dead.
	 */
	/*
	 * Every word this commit records is owned by a node of the acquired
	 * set {C, P, GP}, or by the root lock.  So a point writer cannot make
	 * it abort, and this check is defensive.  A failed commit installs
	 * nothing and consumes @txn, as for a point op (see
	 * ft_remove_commit_rec).  *@holder still names the OLD copy, so do not
	 * free it.  Free the fresh copy, which was never published, as the
	 * point ops do.  On an abort, the descent then walks this key again.
	 * A memory error stops the pass as -ENOMEM.
	 */
	{
		struct cds_ft_inode_flag *fresh = NULL;
		enum urcu_txn_status st;
		unsigned int i;

		for (i = 0; i < rec.n; i++)
			if (rec.slot[i] == holder)
				fresh = rec.new_val[i];
		ft_compact_fault_commit(txn);	/* test-only */
		st = ft_remove_commit_rec(ft, &rec, NULL, NULL, txn, false);
		ft_fault_glue_commit_disarm();	/* if no commit consumed it */
		if (caa_unlikely(st != URCU_TXN_STATUS_OK)) {
			if (fresh)
				free_cds_ft_node_unpublished(ft,
					ft_node_ptr(fresh));
			*bail = st == URCU_TXN_STATUS_ABORT ? -EAGAIN : -ENOMEM;
			return;
		}
	}
	/*
	 * Free the old node, which was just unpublished.  On a shared trie,
	 * readers may still hold it, so free it after a grace period.  Its
	 * range's nr_live decrements in the callback, so a fully-drained
	 * range self-reclaims.
	 *
	 * On an exclusive trie, there is no reader: free it at once.  The
	 * walk does not read it again: the descent loads the next node from
	 * *@holder, which names the copy.
	 */
#ifdef FT_RED_COMPACT_PASS_LEAK
	/*
	 * Red control, never shipped: leak the first old node that a pass
	 * relocates in this process.  Run test_compact_pass_bulk_source alone
	 * (its name as the argument of test_urcu_ft_unit): its leak check must
	 * then fail.  In a full run, an earlier compaction test gets the leak.
	 */
	{
		static int leaked;

		if (old_ret && !uatomic_xchg(&leaked, 1))
			old_ret = NULL;
	}
#endif
	if (old_ret) {
		if (plain)
			free_cds_ft_node(ft, old_ret);
		else
			cds_ft_free_item_deferred(ft,
				cds_ft_item_to_metadata(old_ret));
	}
}

/*
 * Hand a relocation's marks to its commit.  This is the shape that
 * ft_node_recompact records for {C, P}:
 * - @set[0] is RETIRED (its tombstone chains onto the mark at per-node,
 *   sits beside the anchor's release above);
 * - @set[1] is RELEASED.
 */
static inline
void ft_compact_record_terminals(struct ft_flip_txn *t,
		const struct ft_lock_ctx *ctx, const struct ft_dlm_member *set,
		struct cds_ft_metadata *retired)
{
	if (!set[0].held.shared) {
		ft_flip_txn_lock_register_held(t, &set[0].held);
		(void) ft_flip_txn_record_anchor_release(t, &set[0].held,
			retired);
	}
	ft_flip_txn_record_retire_anchored(t, ctx, &set[0].held, retired);
	if (set[1].nf && !set[1].held.shared) {
		ft_flip_txn_lock_register_held(t, &set[1].held);
		ft_flip_txn_record_release_lock(t, set[1].held.lock,
			set[1].held.lock_snap);
	}
}

/* Drop the marks a relocation's acquire took, before any txn owns them. */
static inline
void ft_compact_unlock_set(const struct ft_dlm_member *set, unsigned int nr)
{
	unsigned int i;

	for (i = 0; i < nr; i++)
		if (set[i].nf && !set[i].held.shared)
			ft_meta_lock_release(set[i].held.lock);
}

/* Does the slot word @w hold a skip word whose compressed node is @cn? */
static inline
bool ft_compact_skip_names(struct cds_ft *ft, struct cds_ft_inode_flag *w,
		struct cds_ft_compressed_node *cn)
{
	return w && !ft_node_flip_proxy(w) && ft_node_skip_compressed(w) &&
		ft_skip_to_compressed(ft, w) == cn;
}

/*
 * Relocate a compressed node @cn into a fresh slot, keeping the same length.
 *
 * The length is unchanged, so the skip pointer's encoded length still
 * matches the relocated node: cn2->len == skip_len.  This holds whether a
 * reader resolves the old or the new node via the skip child's back-pointer.
 * The parent-pointer flip is exactly the transient that ft_skip_reanchor
 * already tolerates.  The old node stays alive until its grace period.
 *
 * A compressed node never carries external_nodes: that would fork a path
 * that must remain skippable.  So the only reference to redirect is its
 * child's back-pointer.
 *
 * The grandparent slot is repointed only for a traditional (non-skip)
 * compressed node.  A skip pointer addresses the target, not @cn, so it
 * needs no change.
 *
 * @gp_slot: grandparent slot holding the cn flag (traditional), or NULL (skip).
 * @skip_slot: in the skip form, the grandparent slot holding the skip word
 *           that resolves to @cn; NULL in the traditional form.
 * @gp_nf:   the grandparent: the node whose slot names @cn, directly or by a
 *           skip pointer.  It owns the back edge of @cn.  In the traditional
 *           form, it contains @gp_slot.  On a fine trie, this function locks
 *           it.
 * Returns the new compressed node.  On failure, returns @cn unchanged and
 * sets *@bail so the caller can stop the pass.
 */
static
struct cds_ft_compressed_node *ft_compact_relocate_compressed(struct cds_ft *ft,
		struct cds_ft_compressed_node *cn,
		struct cds_ft_inode_flag **gp_slot,
		struct cds_ft_inode_flag **skip_slot,
		struct cds_ft_inode_flag *gp_nf,
		unsigned int cn_depth,
		const struct ft_lock_ctx *ctx,
		int *bail)
{
	struct cds_ft_metadata *cn_meta =
		cds_ft_item_to_metadata((struct cds_ft_inode *) cn);
	struct cds_ft_metadata *cn2_meta;
	struct cds_ft_compressed_node *cn2;
	struct cds_ft_inode_flag *cn2_flag;
	const bool plain = ft_lock_ctx_plain(ctx);
	enum urcu_txn_status cst;
	/*
	 * THE RELOCATION'S LOCK SET (doc/design/ft-lockset-inventory.md §1,
	 * row 4).  This relocation RETIRES @cn and rewrites the words @cn owns:
	 * - its child's back edge;
	 * - for a traditional compressed node, the grandparent slot that names
	 *   it.
	 *
	 * It used to do all of that holding NOTHING.  The exclusion was the
	 * caller's writer scope: a "caller's responsibility" TODO rather than
	 * a contract.
	 *
	 * Under the FINE strategy it now takes the same shape that
	 * ft_node_recompact takes for {C, P}:
	 * - @cn with a RETIRE terminal;
	 * - the grandparent (traditional only) with a RELEASE terminal;
	 * - one all-or-none acquire;
	 * - the plan read UNDER the lock.
	 *
	 * A COARSE or EXCLUSIVE trie keeps the unlocked shape below.  No
	 * per-node peer exists there.
	 */
	bool fine = ft_lock_fine_shared(ft);
	struct ft_dlm_member set[2];
	uint8_t len;

	memset(set, 0, sizeof(set));
	if (fine) {
		int dret;

		set[0] = (struct ft_dlm_member){
			.nf = ft_compressed_node_flag(cn), .node = cn_meta,
			/* validates @cn is still the grandparent's child */
			.guard_child = gp_nf ? cn_meta : NULL,
			.guard_pf = gp_nf };
		/*
		 * The grandparent owns the back edge of @cn (FT-SLOT-3),
		 * which the copy below takes over.  So lock it in the skip
		 * form too, where @gp_slot is NULL.  Otherwise a point writer
		 * may move @cn under a new grandparent meanwhile, and the
		 * copy would name the retired one.
		 */
		if (gp_nf) {
			unsigned int gp_span = ft_node_span(ft, gp_nf);

			if (gp_span > cn_depth) {
				*bail = -EAGAIN;	/* not @cn's parent: stale */
				return cn;
			}
			set[1] = (struct ft_dlm_member){
				.nf = gp_nf,
				.node = ft_flag_to_metadata(ft, gp_nf) };
		}
		dret = ft_dlm_acquire_set(ft, ctx, set, 2, false);
		if (dret) {
			*bail = dret == -ENOMEM ? -ENOMEM : -EAGAIN;
			return cn;
		}
		/*
		 * RE-VALIDATE under the lock: the walk sampled the grandparent
		 * slot with nothing held.  @cn itself cannot be retired or split
		 * any more, and re-homing its child needs @cn's lock.
		 */
		if (gp_slot) {
			struct cds_ft_inode_flag *cur = rcu_dereference(*gp_slot);

			if (ft_node_flip_proxy(cur) || !ft_node_compressed(cur) ||
					ft_compressed_node_ptr(cur) != cn) {
				ft_compact_unlock_set(set, 2);
				*bail = -EAGAIN;
				return cn;
			}
		}
		/*
		 * The walk may have found @cn through its child's back-pointer,
		 * which a point writer can move.  So check under the
		 * grandparent's lock that the parent of @cn is still the
		 * grandparent.  In the skip form, check also that the skip word
		 * still resolves to @cn.
		 */
		if ((gp_nf && ft_parent_node(ft_load_resolved(
				cn_meta->parent_word))
				!= gp_nf) ||
				(skip_slot && !ft_compact_skip_names(ft,
					rcu_dereference(*skip_slot), cn))) {
			ft_compact_unlock_set(set, 2);
			*bail = -EAGAIN;
			return cn;
		}
	}
	len = cn->len;
	cn2 = alloc_compressed_node(ft, len, &cn2_meta);
	if (!cn2) {
		ft_compact_unlock_set(set, 2);
		*bail = -ENOMEM;
		return cn;	/* OOM: leave in place (best-effort) */
	}
	cn2->len = len;
	cn2->child = cn->child;
	memcpy(cn2->key_bytes, cn->key_bytes, len);
	cn2_meta->parent_word = cn_meta->parent_word;
	/*
	 * The relocated compressed node keeps the SAME slot in the SAME
	 * parent, so its parent-slot offset is identical.  Copy it on every
	 * build.  The offset is no longer skip-specific: it backs the O(1)
	 * slot recovery of the parent-pointer backtrack.  Without the copy, a
	 * position-based remove that climbs via ft_get_parent_slot would read
	 * a fresh-zeroed offset and resolve the wrong slot.
	 */
	ft_meta_parent_slot_offset_set(cn2_meta,
		ft_meta_parent_slot_offset(cn_meta));
	/* Same slot in the same parent => same incoming edge byte (up-walk source). */
	cn2_meta->incoming_byte = cn_meta->incoming_byte;
	ft_meta_nr_child_set(cn2_meta, ft_meta_nr_child(cn_meta));		/* == 1 for a compressed node */
	cn2_meta->external_nodes = NULL;		/* never set on a compressed node */
	ft_rank_copy_state(ft, cn2_meta, cn_meta);
	ft_nr_keys_store(ft,cn2_meta, ft_nr_keys_get(cn_meta), CMM_RELAXED);
	cn2_flag = ft_compressed_node_flag(cn2);
	if (gp_slot) {
		/*
		 * Traditional compressed node: TWO reader-followable edges
		 * move.
		 * - The live child's back-reference (internal: parent+offset;
		 *   external: prev).
		 * - The grandparent forward slot.
		 *
		 * Commit them as ONE pre-reserved flip txn.  The old code took
		 * two steps: a bare back-ref store, then a lone forward flip.
		 * That left a window with two defects:
		 * - An up-walk from the still-reachable child entered the
		 *   NOT-YET-PUBLISHED copy.
		 * - A stale copy would be published over a peer mutation made
		 *   between the steps (the stale-plan class).
		 *
		 * ft_reparent_record dispatches the child kind and co-commits
		 * the (parent, offset) pair.  The forward edge is a plain
		 * structural record.  It has no SKIP_X dual, because the
		 * descent never chains two compressed nodes.
		 *
		 * OOM: nothing recorded is installed.  Destroy the txn, free
		 * the unpublished copy, leave @cn in place and stop the pass.
		 */
		/*
		 * + (fine) @cn's anchor release, its retire, and the
		 * grandparent's release.
		 */
		struct ft_flip_txn *t = ft_flip_txn_create_bounded(ft,
			fine ? 6 : 3, plain);

		if (!t) {
			free_compressed_node_unpublished(ft, cn2);
			ft_compact_unlock_set(set, 2);
			*bail = -ENOMEM;
			return cn;
		}
		/*
		 * ☞ THE TERMINALS FIRST.  They register @cn's mark.  The child
		 * re-parent just below writes @cn's own words (FT-SLOT-3).  So
		 * the owner of those words has to be in the registry when that
		 * record is made.  The slot record further down states this
		 * rule.
		 *
		 * When the terminals were recorded after, every such back edge
		 * committed as a CAS (FT_DEBUG_MW_KEPT, HEAD_BACK /
		 * PARENT_WORD).
		 *
		 * The order within one txn changes nothing else.  The
		 * terminals write @cn's and the grandparent's state words.
		 * The re-parent writes the child's.
		 */
		if (fine)
			ft_compact_record_terminals(t, ctx, set, cn_meta);
		ft_reparent_record(ft, t, cn2->child, cn2_flag, &cn2->child,
			/*child_marked=*/ false, /*hold_ctx=*/ NULL,
			/*check_child=*/ false);	/* span-preserving */
		/*
		 * The dual's owner is the GRANDPARENT node that contains
		 * @gp_slot.  The caller read the slot out of it, so it passes
		 * it.  The recorder parks the edge SW when the txn owns that
		 * node or excludes every writer.  It records no MW: any other
		 * record aborts.
		 */
		/*
		 * Under the lock, hand the marks to @t BEFORE the slot record.
		 * The record's owner is then in the registry when the record
		 * is made.  (The marks were handed over above, before the
		 * child re-parent.)
		 *
		 * Read the slot's expected-old THROUGH @t.  A raw re-read
		 * could land on a peer's parked proxy.
		 */
		ft_flip_txn_record_reserved(t,
			gp_nf ? &ft_flag_to_metadata(ft, gp_nf)->core :
				FT_OWNER_UNPLUMBED,
			(void **) gp_slot,
			fine ? ft_txn_load(t->mtxn, (void **) gp_slot,
				FT_FLIP_PROXY_TAG) : *gp_slot,
			cn2_flag);
		cst = ft_flip_txn_commit(ft, t);
		if (cst != URCU_TXN_STATUS_OK) {
			free_compressed_node_unpublished(ft, cn2);
			/* An ABORT is a peer, not memory pressure. */
			*bail = cst == URCU_TXN_STATUS_ABORT ? -EAGAIN : -ENOMEM;
			return cn;
		}
	} else if (fine) {
		/*
		 * Skip form under the lock.  The child's back-reference
		 * redirect is still the publish.  But it rides a txn WITH
		 * @cn's retire.  So the relocation and the old copy's
		 * tombstone flip together, and the lock's release is the
		 * commit's.
		 */
		struct ft_flip_txn *t = ft_flip_txn_create_bounded(ft, 6,
			false);

		if (!t) {
			free_compressed_node_unpublished(ft, cn2);
			ft_compact_unlock_set(set, 2);
			*bail = -ENOMEM;
			return cn;
		}
		/* The terminals first, for the reason the arm above gives. */
		ft_compact_record_terminals(t, ctx, set, cn_meta);
		ft_reparent_record(ft, t, cn2->child, cn2_flag, &cn2->child,
			/*child_marked=*/ false, /*hold_ctx=*/ NULL,
			/*check_child=*/ false);	/* span-preserving */
		cst = ft_flip_txn_commit(ft, t);
		if (cst != URCU_TXN_STATUS_OK) {
			free_compressed_node_unpublished(ft, cn2);
			*bail = cst == URCU_TXN_STATUS_ABORT ? -EAGAIN : -ENOMEM;
			return cn;
		}
	} else {
		/*
		 * Skip form.  The skip pointer addresses the TARGET.  So the
		 * child's back-reference redirect IS the lone structural edge
		 * that publishes the relocation.  It is a single atomic store,
		 * with no two-step window.
		 */
		ft_set_parent(ft, cn2->child, cn2_flag, &cn2->child);
	}
	/*
	 * Freeze the retired compressed node dead (§4.B freeze-on-free) before it
	 * is freed.
	 *
	 * Its structural unlink is one of:
	 * - the bare child back-reference redirect above (skip case,
	 *   gp_slot == NULL);
	 * - the grandparent forward flip (traditional).
	 *
	 * Neither is yet a flip-txn edge this mark can ride, so it is a
	 * lone-edge mark.  The atomic mark+unlink fold, which mirrors
	 * ft_compact_relocate_at, awaits the bidir-list weld
	 * (project_ft_bidir_list_integration).
	 *
	 * The mark is placed AFTER the unlink, so that a live, reader-reachable
	 * node is never marked dead.  @cn is already detached: it is
	 * unreachable via its child's back-pointer / grandparent slot.  On a
	 * shared trie, it merely awaits its grace period.  This is exactly the
	 * transient that ft_skip_reanchor already tolerates.
	 *
	 * The mark just adds the advisory tombstone bit.  A future concurrent
	 * writer's freeze-guard CAS will consult it.
	 */
	if (!fine)	/* fine: the commit's retire record already did */
		ft_meta_tombstone_set_flip(cn_meta);
#ifdef FT_DEBUG_TOMBSTONE_AUDIT
	/*
	 * Freeze-on-free guard (doc §4.B).  The compactor's deferred free
	 * bypasses free_compressed_node's assert.  So enforce it here, at
	 * the retire site.  Every relocated-away compressed node must be
	 * tombstoned before it is freed.
	 */
	assert(ft_meta_tombstone(cn_meta));
#endif
	/*
	 * Free it as ft_compact_relocate_at does.  The caller goes on from
	 * @cn2.
	 */
	if (plain) {
		free_compressed_node(ft, cn);
		return cn2;
	}
	FT_TP(compressed_free, (const void *) ft_compressed_node_flag(cn));
	/* cds_ft_free_item_deferred owns the balance (fractal-trie-alloc.c). */
	cds_ft_free_item_deferred(ft, cn_meta);
	return cn2;
}

/*
 * Relocate one ordinal cell into a fresh slot from the dedicated cell arena.
 *
 * The active recompaction context routes the allocation into a private cell
 * range.  So cells relocated in key-traversal order pack densely there.
 * This dense ord-walk stride makes ordered iteration a sequential scan
 * rather than a random pointer chase.
 *
 * Returns the new cell.  On failure, returns @old unchanged (best-effort:
 * leave it in place) and sets *@bail so the caller can stop the pass.
 *
 * On a COARSE or exclusive trie, atomicity reuses ft_ord_cell_swap for
 * the two ordered-list edges.
 * pred->ord_next and succ->ord_prev flip together via the flip-latch.  So a
 * bidirectional ordered reader never sees a half-relocated list.
 * ord_cell_head / ord_cell_tail follow.
 *
 * That swap is the abortable commit boundary.  On a flip-txn OOM it installs
 * nothing and returns -ENOMEM.  This relocation then leaves @old in place
 * (best-effort) and discards the never-published new cell.
 *
 * The head's UPWARD reference (head->prev) must also name the new cell.
 * An up-walk reader then resolves the old or the new cell, and both carry
 * an IDENTICAL parent.  @old stays live until its grace period.  How the
 * back edge moves depends on the trie:
 * - FINE: the list replace (ft_ord_cell_swap_edges), the back edge and the
 *   holder's release commit in ONE txn, under the holder's lock (see THE
 *   CELL'S LOCK below).  That lock settles @old->parent.  The commit may
 *   park a proxy on head->prev, which its readers resolve at the load
 *   (ft_dereference_prev_resolved).
 * - COARSE or exclusive: ft_ord_cell_swap commits the list edges, then a
 *   PLAIN RCU store re-points the back edge.  That store installs no
 *   proxy.  The trie's writer exclusion settles @old->parent.
 *
 * With the ordered list off, a cell has no list links.  A reader reaches
 * it only through head->prev.  So the relocation only moves that back
 * edge.  On a FINE trie, the same commit marks @old deleted under @old's
 * lock, as the list replace does with the list on.
 *
 * @old keeps its own links for parked ordered readers.  It is RCU-freed,
 * and its general-arena range drains for reclaim.
 */
static
struct ft_ord_cell *ft_compact_relocate_cell(struct cds_ft *ft,
		struct ft_ord_cell *old, struct cds_ft_inode_flag *holder_nf,
			const struct ft_lock_ctx *ctx,
		int *bail)
{
	struct ft_meta_core *meta;
	struct cds_ft_node *head = ft_load_resolved(old->node);
	struct ft_ord_cell *new_cell;
	const bool plain = ft_lock_ctx_plain(ctx);
	int sret;
	/*
	 * THE CELL'S LOCK (doc/design/ft-lockset-inventory.md §1, row 4).  The
	 * relocation rewrites the head's back edge (@head->prev).  The owner of
	 * that word is the chain's HOLDER: the node whose slot or
	 * @external_nodes names @head.  The relocation used to rewrite it
	 * holding nothing.
	 *
	 * Under the FINE strategy:
	 * - take the holder first;
	 * - re-read the plan under it;
	 * - commit the list replace and the back edge in ONE txn, with the
	 *   holder's release.
	 *
	 * The list edges themselves stay the [DESIGN] MW lane.  A COARSE or
	 * EXCLUSIVE trie keeps the unlocked two-store shape below.
	 */
	bool fine = ft_lock_fine_shared(ft);
	struct ft_held_anchor h = { 0 };
	void *prev_old = NULL;

	if (fine) {
		int aret;

		if (!holder_nf || !head) {
			*bail = -EAGAIN;
			return old;
		}
		aret = ft_acquire_member(ft, ctx, holder_nf,
			ft_flag_to_metadata(ft, holder_nf), &h, false);
		if (aret) {
			*bail = aret == -ENOMEM ? -ENOMEM : -EAGAIN;
			return old;
		}
		/*
		 * RE-VALIDATE under the lock.  All three must still hold:
		 * - the cell carries @head;
		 * - @head names the cell;
		 * - the cell names @holder_nf.
		 *
		 * A peer that re-parented or replaced the chain in between is
		 * a -EAGAIN.  The step reports it as BUSY, never as an OOM.
		 */
		/*
		 * When @head is the holder's @external_nodes, @old->parent
		 * names the holder WITH the prefix-head bit
		 * (ft_head_parent_word).  So strip the bit before comparing.
		 * ft_node_ptr_raw keeps bit 4 on a type-0 internal flag.  An
		 * unstripped compare refuses the right holder on every
		 * attempt: a BUSY the step would resume forever.
		 *
		 * A parked proxy on it is a peer's re-home in flight: stale.
		 */
		prev_old = rcu_dereference(head->prev);
		if (old->node != head || ft_node_flip_proxy(prev_old) ||
				ft_ord_cell_ptr(prev_old) != old ||
				ft_node_flip_proxy(old->parent) ||
				ft_node_ptr_raw(ft_parent_prefix_strip(
					ft_parent_node(old->parent))) !=
				ft_node_ptr_raw(holder_nf)) {
			if (!h.shared)
				ft_meta_lock_release(h.lock);
			*bail = -EAGAIN;
			return old;
		}
	}
	new_cell = (struct ft_ord_cell *) cds_ft_alloc_cell_item(ft);
	if (!new_cell) {
		if (fine && !h.shared)
			ft_meta_lock_release(h.lock);
		*bail = -ENOMEM;
		return old;		/* OOM: best-effort, leave in place */
	}
	if (ft_debug_counters())
		uatomic_inc(&ft->group->nr_cells_allocated);
	meta = ft_cell_core(new_cell);
	new_cell->node = head;
	new_cell->parent = old->parent;
	/* Carry the head's edge byte across the relocation (up-walk key source). */
	meta->incoming_byte = ft_cell_core(old)->incoming_byte;
	if (!ft->cell_links) {
		new_cell->lnode.prev = NULL;
		new_cell->lnode.next = NULL;
	}
	if (fine) {
		/*
		 * ONE commit under the holder: the list replace (with the list
		 * off, only @old's mark), the back edge
		 * and the holder's release.
		 *
		 * The two-store shape below is legal because its window is
		 * observationally empty (see there).  But under the lock the
		 * back edge is a word of the locked holder.  It belongs in the
		 * lock's commit like every other one.
		 *
		 * An ABORT installed nothing and released the lock with it.
		 */
		struct ft_flip_txn *t = ft_flip_txn_create_bounded(ft,
			FT_ORD_CELL_SWAP_REC_MAX_EDGES +
			1 /* @head->prev */ + 1 /* the holder's release */,
			false);
		enum urcu_txn_status st;

		if (!t) {
			if (ft_debug_counters())
				uatomic_inc(&ft->group->nr_cells_freed);
			cds_ft_free_cell_unpublished(ft, meta);
			if (!h.shared)
				ft_meta_lock_release(h.lock);
			*bail = -ENOMEM;
			return old;
		}
		if (!h.shared) {
			ft_flip_txn_lock_register_held(t, &h);
			ft_flip_txn_record_release_lock(t, h.lock, h.lock_snap);
		}
		/*
		 * ord_prev / ord_next are set from @old's neighbours by the
		 * replace.
		 *
		 * ☠ ITS STATUS IS NOT OPTIONAL.  -ENOENT (@old already
		 * deleted) and -EAGAIN (a neighbour mid-delete) record NOTHING
		 * for the list.  Committing the back edge alone would then
		 * point @head->prev at a cell that is not in the list.
		 */
		/* Two cell words, recorded without asking who owns them. */
		/*
		 * ☞ STAGE 2: the FT's recorder, so the two neighbour edges get
		 * an owner (see ft_ord_cell_swap).  @old's own cell lock is
		 * already registered just above -- this take adds its pred and
		 * succ, whose words the same edges write.
		 */
		{
			struct ft_cell_plan plan = {
				.cell = old,
				/*
				 * ☠ @h IS THE HOLDER'S ANCHOR, NOT @old'S CELL
				 * LOCK.  The acquire above takes @holder_nf's
				 * metadata, which is a trie node.  So it does
				 * NOT hold @old's own cell word, and this plan
				 * must take it.
				 *
				 * Reading @h as if it covered the cell left
				 * exactly one of the swap's three records
				 * unheld.  It was measured as 310,164 against
				 * 620,328 held.  That 2:1 named which record it
				 * was.
				 */
				.cell_lock_held = false,
				.pred = ft_ord_cell_resolve_ord(
					&old->lnode.prev),
				.succ = ft_ord_cell_resolve_ord(
					&old->lnode.next),
			};
			struct ft_ord_cell_edge
				edges[FT_ORD_CELL_SWAP_MAX_EDGES] = { 0 };
			/*
			 * The holder's lock is registered in @t, and @ctx does
			 * not name @t.  A refused take queues on the lane
			 * only when the op holds nothing
			 * (ft_lock_ctx_holds_nothing).  So pass @cctx, which
			 * names @t and chains @ctx.  A refused take then sees
			 * the holder's lock and returns without queueing.  When
			 * @h.shared, the op already held the holder through
			 * @ctx, and @cctx still sees that hold.
			 */
			struct ft_lock_ctx cctx = {
				.held = {
					.txn = t,
					.outer = ctx ? &ctx->held : NULL,
				},
				.op = ctx ? ctx->op : NULL,
			};
			unsigned int n;

			sret = ft_cell_lockset_take(ft, &cctx, t, &plan);
			if (!sret && !ft->cell_links) {
				/*
				 * No list, so no link to move.  Only mark @old
				 * deleted, so that a stale op retries.
				 */
				n = ft_ord_cell_listoff_mark_edge(old, edges,
					0);
				ft_ord_cell_record_into_ft(ft, t, edges, n);
			} else if (!sret) {
				n = ft_ord_cell_swap_edges(ft, old, new_cell,
					edges, 0);
				urcu_assert_debug(n <=
					FT_ORD_CELL_SWAP_MAX_EDGES);
				ft_ord_cell_record_into_ft(ft, t, edges, n);
			}
		}
		if (sret) {
			ft_flip_txn_destroy(t);	/* releases the registered lock */
			if (ft_debug_counters())
				uatomic_inc(&ft->group->nr_cells_freed);
			cds_ft_free_cell_unpublished(ft, meta);
			*bail = sret == -ENOMEM ? -ENOMEM : -EAGAIN;
			return old;
		}
		/*
		 * ☞ NAMED BY ITS HOLDER.  The word belongs to the chain holder,
		 * which @h took above.  @prev_old was read and re-validated
		 * under that lock: it still names @old, with no parked proxy.
		 * So it is the owned record:
		 * - the per-record gate parks it when this txn owns the
		 *   holder;
		 * - a SHARED take is not owned here.  Such a take is held
		 *   through another frame and is not registered here.  The
		 *   record then parks only where the trie excludes writers.
		 *   Otherwise the recorder calls abort().
		 *
		 * Under the MCAS engine, the unowned record was MW.  It was
		 * FT_DEBUG_MW_KEPT's largest ft_unit population (HEAD_BACK,
		 * ~620k per run).
		 * -DFT_DEBUG_COMPACT_CELL_UNOWNED takes the unowned spelling.
		 */
#ifndef FT_DEBUG_COMPACT_CELL_UNOWNED
		ft_flip_txn_record_head_back_edge_owned(t, (void **) &head->prev,
			prev_old, (void *) ft_ord_cell_flag(new_cell),
			&ft_flag_to_metadata(ft, holder_nf)->core
			FT_BE_SITE(FT_BE_COMPACT_CELL, ctx));
#else
		ft_flip_txn_record_head_back_edge(t, (void **) &head->prev,
			prev_old, (void *) ft_ord_cell_flag(new_cell)
			FT_BE_SITE(FT_BE_COMPACT_CELL, ctx));
#endif
		ft_compact_fault_commit(t);	/* test-only */
		st = ft_flip_txn_commit(ft, t);
		if (st != URCU_TXN_STATUS_OK) {
			if (ft_debug_counters())
				uatomic_inc(&ft->group->nr_cells_freed);
			cds_ft_free_cell_unpublished(ft, meta);
			*bail = st == URCU_TXN_STATUS_ABORT ? -EAGAIN : -ENOMEM;
			return old;
		}
		goto relocated;
	}
	/*
	 * With the list on, the swap sets ord_prev / ord_next from @old's
	 * neighbours.
	 */
	sret = ft->cell_links ? ft_ord_cell_swap(ft, old, new_cell, plain) : 0;
	if (sret != 0) {
		/*
		 * The swap installed nothing, so @old stays fully in the
		 * ordered list.  The cause is one of:
		 * - a reservation OOM (-ENOMEM);
		 * - a prepare refused / a commit aborted by a peer (-EAGAIN).
		 *
		 * Discard @new_cell: it was never published, so no reader can
		 * reach it.  Leave @old in place.  This is the same
		 * best-effort contract as the cell-allocation failure above.
		 */
		if (ft_debug_counters())
			uatomic_inc(&ft->group->nr_cells_freed);
		cds_ft_free_cell_unpublished(ft, meta);
		/* An aborted swap is a peer; a failed reservation is memory. */
		*bail = sret == -EAGAIN ? -EAGAIN : -ENOMEM;
		return old;
	}
	/*
	 * Retarget the relocated head's node->cell back-link to @new_cell.
	 *
	 * This is the SECOND store of the cell relocation.  ft_ord_cell_swap
	 * already moved the ordered-list neighbour links in its own flip.  So
	 * by shape this store "should" fuse with that swap.  It need not.
	 *
	 * A fused proxied edge would be legal: head->prev readers resolve
	 * a parked proxy at the load, via ft_dereference_prev_resolved.  But it
	 * is unnecessary here.
	 *
	 * @old and @new_cell are observationally IDENTICAL in every field a
	 * reader reaches through this back-link:
	 * - node, parent and incoming_byte are copied above;
	 * - ft_ord_cell_swap points new_cell's ord_prev/ord_next at @old's
	 *   pred/succ and leaves @old's own links intact.  Both cells still
	 *   point at the same pred/succ.
	 *
	 * So a reader resolving the old-XOR-new back-link mid-relocation sees
	 * the same node, parent and predecessor/successor.  The inter-store
	 * window is observationally empty.
	 *
	 * Commit it as a lone-edge flip: one release store, no proxy.  It is
	 * byte-identical to the bare rcu_assign_pointer it replaces.  It is
	 * captured as a {slot, old, new} descriptor, like every other
	 * structural edge.
	 */
	{
		struct ft_ord_cell_edge edge = {
			.slot = (struct ft_ord_cell **) &head->prev,
			.old_target = (struct ft_ord_cell *) head->prev,
			.new_target = (struct ft_ord_cell *)
				ft_ord_cell_flag(new_cell),
		};

		/*
		 * The [debt] HEAD-WORD class again.  This arm is the COARSE /
		 * EXCLUSIVE lone-edge flip.  The FINE path above replaces it
		 * with a recorded back edge under the holder.  This arm had NO
		 * audit arm, so compaction could not appear in the class's
		 * zeros either way.  @holder_nf is the owner the fine path
		 * locks.
		 */
		ft_ch_audit_head(ft, head, holder_nf);
		ft_ord_cell_flip_one(&edge);
	}
relocated:
	/*
	 * Free it as ft_compact_relocate_at does.  The step drops the cell
	 * which its iterator has cached: see ft_compact_step().
	 */
	if (plain)
		ft_ord_cell_free(ft, old);
	else	/* counts the free itself: see ft_free_item_account() */
		cds_ft_free_cell_deferred(ft, ft_cell_core(old));
	return new_cell;
}

/*
 * @cell_head is the chain the step's lookup landed on, reached by the walk.
 * Relocate its cell unless this pass already moved it (its range is then
 * recompact_private).  This mirrors the node descent, so a re-visit does
 * not re-allocate.  Return true when the cell moved.
 */
static inline
bool ft_compact_cell_at(struct cds_ft *ft, struct cds_ft_node *cell_head,
		struct cds_ft_inode_flag *holder_nf,
		const struct ft_lock_ctx *ctx, unsigned long *relocated,
		int *bail)
{
	void *prev = rcu_dereference(cell_head->prev);
	struct ft_ord_cell *cell;

	if (ft_node_flip_proxy(prev))
		return false;	/* a peer's commit in flight on the head: skip */
	/*
	 * @cell_head was a head when the walk reached it, so its prev named
	 * its cell.  A promote or a replace since then freezes the old head,
	 * and leaves its prev naming the cell.  So prev never points to a
	 * node here.  If it does, stop, in every build: the move would treat
	 * a node as a cell.
	 */
	if (caa_unlikely(ft_node_external(prev))) {
		fprintf(stderr, "[Fatal] FT COMPACT CELL: head %p prev %p "
			"names no cell\n", (void *) cell_head, prev);
		fflush(stderr);
		abort();
	}
	cell = ft_ord_cell_ptr(prev);
	if (cds_ft_item_in_recompact_private(cell))
		return false;
	ft_compact_relocate_cell(ft, cell, holder_nf, ctx, bail);
	if (*bail)
		return false;
	(*relocated)++;
	return true;
}

/*
 * Forward relocate-descent.  Walk from the root to the leaf for @key (the
 * user key).  Relocate every internal node on the path that has not already
 * been relocated this pass (recompact_private).
 *
 * The walk mirrors the lookup descent's ordinal mapping and skip/compressed
 * advancement.  Unlike the read descent, it tracks the holder at each step,
 * so that it can republish.
 *
 * A skip target is relocated through the compressed node's cn->child slot.
 * So ft_node_recompact republishes both cn->child and the skip pointer.
 *
 * Increments *@relocated per node moved.  Stops the descent and sets *@bail
 * if a relocation hits an allocation failure.  The node stays in place.
 * Further nodes on this path would likely fail the same way.
 *
 * The walk enters each node with that node's PLAIN flag: a skip-compressed
 * node by its compressed node's own flag, not by the skip word.
 *
 * @cell_head, when set, is the chain the step's lookup landed on.  Its
 * ordered cell is relocated from HERE (ft_compact_cell_at).  This is the one
 * frame that knows the chain's holder.  The cell's lock is taken on it.
 */
/* How many times one key's walk restarts after a point writer's change. */
#define FT_COMPACT_DESCEND_RETRIES	8

/*
 * How many times one step waits between two walks, for all its keys: one
 * key's worth, ~10 ms.  A lost walk past it ends the step BUSY.
 */
#define FT_COMPACT_STEP_WAITS		FT_COMPACT_DESCEND_RETRIES

/*
 * A relocation found its plan stale, or ran out of memory.  On -EAGAIN, a
 * point writer changed that part of the trie since the walk read it, or
 * the want set refused a take (struct ft_lane): walk the key again from
 * the root while retries are left.  Otherwise return with *bail set.  The
 * step then reports BUSY, or OOM for -ENOMEM, and the next step resumes
 * at this key.  This uses the locals of
 * ft_compact_descend, and jumps to its restart label.
 */
#define FT_COMPACT_REPLAN_OR_STOP()					\
	do {								\
		if (*bail == -EAGAIN && retries && !*waits)		\
			FT_CD_INC(FT_CD_WAIT_CAPPED);			\
		else if (*bail == -EAGAIN && retries) {			\
			if (!ft_acq_want_refused)			\
				ft_op_conflict(op);	/* age it */	\
			retries--;					\
			*bail = 0;					\
			(*waits)--;					\
			ft_compact_replan_wait(op);			\
			holder = &ft->root;				\
			holder_owner = NULL;				\
			depth = 0;					\
			goto restart;					\
		}							\
		if (*bail)						\
			return;						\
	} while (0)

/*
 * Counts of the compaction steps of the process, for the tests
 * (_cds_ft_debug_compact_counts):
 *   - FT_CD_STEPS: the steps;
 *   - FT_CD_BUSY: the BUSY steps;
 *   - FT_CD_BUSY_RUN_MAX: the most BUSY steps in a row on one key;
 *   - FT_CD_LANE_EARNED: the walks which entered the escalation lane
 *     because the op earned it;
 *   - FT_CD_LANE_JOINED: the walks which entered it because another op's
 *     episode was active (lane->active);
 *   - FT_CD_LANE_NS_MAX and FT_CD_LANE_NS_SUM: the longest and the total
 *     time such a walk held its lane turn, in ns;
 *   - FT_CD_KEPT ... FT_CD_WAIT_BLOCKED: see each one below.
 * The thread of a pass writes them, never a reader.  Passes on several
 * tries can run at once, so the maxima are updated with a cmpxchg
 * (ft_rank_ns_max).  Debug builds only (DEBUG_RCU or CONFIG_RCU_DEBUG),
 * like the rank pass counts: in a release build they are not kept, and
 * no lane time is measured.
 */
enum { FT_CD_STEPS, FT_CD_BUSY, FT_CD_BUSY_RUN_MAX, FT_CD_LANE_EARNED,
	FT_CD_LANE_JOINED, FT_CD_LANE_NS_MAX, FT_CD_LANE_NS_SUM,
	FT_CD_KEPT,	/* a walk lost while the key held a lane episode */
	FT_CD_WAITS,	/* waits between two walks */
	FT_CD_WAIT_CAPPED,	/* steps ended BUSY with no wait left */
	FT_CD_STEP_WAITS_MAX,	/* the most waits in one step */
	FT_CD_WAIT_BLOCKED,	/* waits which found the refused word locked */
	FT_CD_CELLS,	/* cells moved */
	FT_CD_NR };
#if defined(DEBUG_RCU) || defined(CONFIG_RCU_DEBUG)
static unsigned long ft_compact_dbg[FT_CD_NR];

#define FT_CD_INC(i)		uatomic_inc(&ft_compact_dbg[i])
#define FT_CD_ADD(i, v)		uatomic_add(&ft_compact_dbg[i], v)
#define FT_CD_MAX(i, v)		ft_rank_ns_max(&ft_compact_dbg[i], v)
#else
#define FT_CD_INC(i)		do { } while (0)
#define FT_CD_ADD(i, v)		do { (void) (v); } while (0)
#define FT_CD_MAX(i, v)		do { (void) (v); } while (0)
#endif

int _cds_ft_debug_compact_counts(unsigned long *counts, unsigned int nr);

/*
 * Copy up to @nr of the counts above into @counts (0 past FT_CD_NR), and
 * return 1.  In a build without the counts, store 0 in each and return 0.
 */
int _cds_ft_debug_compact_counts(unsigned long *counts, unsigned int nr)
{
	unsigned int i;

	for (i = 0; i < nr; i++) {
#if defined(DEBUG_RCU) || defined(CONFIG_RCU_DEBUG)
		counts[i] = i < FT_CD_NR ?
			uatomic_read(&ft_compact_dbg[i]) : 0;
#else
		counts[i] = 0;
#endif
	}
#if defined(DEBUG_RCU) || defined(CONFIG_RCU_DEBUG)
	return 1;
#else
	return 0;
#endif
}

#if defined(DEBUG_RCU) || defined(CONFIG_RCU_DEBUG)
/*
 * Test hook: the lost attempts each compaction key starts with, so that a
 * test can make a pass earn the lane on demand.  0 by default.
 */
static unsigned long ft_compact_preage;

void _cds_ft_debug_compact_preage(unsigned long n);
void _cds_ft_debug_compact_preage(unsigned long n)
{
	uatomic_set(&ft_compact_preage, n);
}

/*
 * Test hook: the number of walks of each key which lose in each step.  A
 * lost walk acts as if a point writer had changed the key's path.  0 by
 * default.
 */
static unsigned long ft_compact_lose;

void _cds_ft_debug_compact_lose(unsigned long n);
void _cds_ft_debug_compact_lose(unsigned long n)
{
	uatomic_set(&ft_compact_lose, n);
}

#endif

/*
 * Test hook: hold the lock of @ft's root node for @us microseconds.  It
 * stands for a point writer at a bulk gate's edge, which holds node locks
 * beside a step that holds the FT-wide writer lock.  Set *@held to 1 once
 * the lock is taken.  Call it from a thread of its own, online: it holds
 * back grace periods while it holds the lock.  Return 0 after the hold,
 * -EAGAIN if ft_dlm_lock_now refused the take, or -EINVAL if the root is
 * not a plain internal node.
 *
 * A rekey or a merge has no such peer.  Its bulk gate waits for a grace
 * period, so a point writer which started before the gate has ended.  A
 * later one waits for the FT-wide lock, which the op holds.  So a rekey
 * or a merge which meets the held lock aborts (ft_bulk_failure_allowed).
 * Run the hook beside one only to see that abort
 * (test_bulk_nopeer_abort).  The hook is built in every build, so that
 * the test also runs in a release build.
 */
int _cds_ft_debug_hold_root_lock(struct cds_ft *ft, unsigned long us,
		int *held);
int _cds_ft_debug_hold_root_lock(struct cds_ft *ft, unsigned long us,
		int *held)
{
	const struct rcu_flavor_struct *flavor = ft->group->flavor;
	struct cds_ft_inode_flag *nf;
	struct cds_ft_metadata *m;
	uintptr_t snap;
	int ret = -EINVAL;

	flavor->read_lock();
	nf = rcu_dereference(ft->root);
	if (nf && !ft_node_external(nf) && !ft_node_compressed(nf) &&
			!ft_node_skip_compressed(nf) &&
			!ft_node_flip_proxy(nf)) {
		m = cds_ft_item_to_metadata(ft_node_ptr(nf));
		ret = ft_dlm_lock_now(FT_META_CORE(m), &snap);
		if (!ret) {
			uatomic_set(held, 1);
			(void) usleep(us);
			ft_meta_lock_release(FT_META_CORE(m));
		}
	}
	flavor->read_unlock();
	return ret;
}

#if defined(DEBUG_RCU) || defined(CONFIG_RCU_DEBUG)

/*
 * Test hook: the red control of the seam check (ft_seam_held_check), a
 * run which must fail.  Take the lock of @ft's root node, then wait at a
 * drain seam (ft_writer_lock_gp_wait) while holding it.  The check then
 * aborts the process.  Return -EINVAL if the root is not a plain internal
 * node, or -EAGAIN if its lock is already taken.  Return 0 if the seam
 * returned: the check did not fire.  Call it outside any read section
 * and writer scope.
 */
int _cds_ft_debug_seam_red(struct cds_ft *ft);
int _cds_ft_debug_seam_red(struct cds_ft *ft)
{
	const struct rcu_flavor_struct *flavor = ft->group->flavor;
	struct cds_ft_inode_flag *nf;
	struct cds_ft_metadata *m = NULL;
	uintptr_t snap;
	int ret = -EINVAL;

	flavor->read_lock();
	nf = rcu_dereference(ft->root);
	if (nf && !ft_node_external(nf) && !ft_node_compressed(nf) &&
			!ft_node_skip_compressed(nf) &&
			!ft_node_flip_proxy(nf)) {
		m = cds_ft_item_to_metadata(ft_node_ptr(nf));
		ret = ft_dlm_lock_now(FT_META_CORE(m), &snap);
	}
	flavor->read_unlock();
	if (ret)
		return ret;
	ft_writer_lock_gp_wait(ft);
	ft_meta_lock_release(FT_META_CORE(m));
	return 0;
}

/*
 * Test hook: the red control of the seam check for a BORN lock.  Build a
 * fresh node and lock it at birth on a flip txn (ft_flip_txn_lock_born).
 * Then run the seam check (ft_seam_held_check) while the txn holds that
 * lock.  The check must abort the process.
 *
 * The hook calls the check directly, not ft_writer_lock_gp_wait.  A born
 * lock is held by an open flip txn.  On a shared trie,
 * ft_writer_lock_gp_wait aborts first on that open txn ("FT TXN ACROSS
 * SEAM").  That abort would hide whether the seam check sees the born
 * lock.  The hook does not make the trie exclusive to avoid that abort.
 * The spine takes its born locks only on a shared FINE trie
 * (ft_flip_txn_lock_born_spine, called from ft-insert.h and
 * ft-remove.h).
 *
 * Return -ENOMEM if the node or the txn cannot be allocated.  Return 0
 * if the check did not fire: the txn is then destroyed, and the node is
 * freed unpublished.  Call it outside any read section and writer
 * scope.
 * The hook exists only in an rcu-debug build, as the check does
 * (FT_NLC_ARMED).
 */
int _cds_ft_debug_seam_red_born(struct cds_ft *ft);
int _cds_ft_debug_seam_red_born(struct cds_ft *ft)
{
	struct cds_ft_metadata *m;
	struct cds_ft_inode *node;
	struct ft_flip_txn *t;

	node = alloc_cds_ft_node(ft, &ft_types[0], &m);
	if (!node)
		return -ENOMEM;
	t = ft_flip_txn_create(ft, false);
	if (!t) {
		free_cds_ft_node_unpublished(ft, node);
		return -ENOMEM;
	}
	ft_flip_txn_lock_born(t, m);
	ft_seam_held_check("_cds_ft_debug_seam_red_born");
	ft_flip_txn_destroy(t);
	free_cds_ft_node_unpublished(ft, node);
	return 0;
}

/* Return the metadata of @ft's root if it is a plain internal node. */
static struct cds_ft_metadata *ft_debug_plain_root(struct cds_ft *ft)
{
	struct cds_ft_inode_flag *nf = rcu_dereference(ft->root);

	if (!nf || ft_node_external(nf) || ft_node_compressed(nf) ||
			ft_node_skip_compressed(nf) || ft_node_flip_proxy(nf))
		return NULL;
	return cds_ft_item_to_metadata(ft_node_ptr(nf));
}

/*
 * Test hook: the red control of ft_nr_child_live_check, a run which must
 * fail.  Take the lock of @ft's root node.  Then add one to nr_child of
 * @live's root, whose lock word is free.  Readers reach that root, and
 * this thread holds a node lock, so the check must abort the process.
 * The word is free, so the call does not wait, and
 * ft_nr_child_wait_check does not run.
 *
 * Return -EINVAL if a root is not a plain internal node, if both tries
 * have the same root, or if @live is exclusive.  Return -EAGAIN if the
 * lock of @ft's root cannot be taken now.  Return 0 if the check did not
 * fire: the count is then restored and the lock released.
 * Call it outside any read section and writer scope.  The hook exists
 * only in an rcu-debug build, as the check does.
 */
int _cds_ft_debug_nr_child_red(struct cds_ft *ft, struct cds_ft *live);
int _cds_ft_debug_nr_child_red(struct cds_ft *ft, struct cds_ft *live)
{
	const struct rcu_flavor_struct *flavor = ft->group->flavor;
	struct cds_ft_metadata *m, *lm;
	uintptr_t snap;
	int ret = -EINVAL;

	flavor->read_lock();
	m = ft_debug_plain_root(ft);
	lm = ft_debug_plain_root(live);
	if (m && lm && m != lm && !live->exclusive) {
		ret = ft_dlm_lock_now(FT_META_CORE(m), &snap);
		if (!ret) {
			ft_meta_nr_child_inc(lm);
			uatomic_add(&lm->state, -FT_STATE_NR_CHILD_ONE);
			ft_meta_lock_release(FT_META_CORE(m));
		}
	}
	flavor->read_unlock();
	return ret;
}

/*
 * Test hook: the red control of ft_flip_txn_rel_order_check, a run which
 * must fail.  On a FINE shared trie, take the lock of @ft's root node,
 * register it on a flip txn, then record a count edit on it before any
 * release is staged.  The check then aborts the process.  Return -EINVAL
 * if the root is not a plain internal node, -EAGAIN if its lock is
 * already taken, or -ENOMEM.  Return 0 if the check did not fire; the
 * txn is then destroyed, and nothing is published.  Call it from an
 * online thread, outside any read section and writer scope.
 */
int _cds_ft_debug_rel_order_red(struct cds_ft *ft);
int _cds_ft_debug_rel_order_red(struct cds_ft *ft)
{
	const struct rcu_flavor_struct *flavor = ft->group->flavor;
	struct cds_ft_inode_flag *nf;
	struct cds_ft_metadata *m;
	struct ft_flip_txn *t;
	uintptr_t snap;
	int ret = -EINVAL;

	flavor->read_lock();
	nf = rcu_dereference(ft->root);
	if (nf && !ft_node_external(nf) && !ft_node_compressed(nf) &&
			!ft_node_skip_compressed(nf) &&
			!ft_node_flip_proxy(nf)) {
		m = cds_ft_item_to_metadata(ft_node_ptr(nf));
		ret = ft_dlm_lock_now(FT_META_CORE(m), &snap);
		if (!ret) {
			t = ft_flip_txn_create(ft, false);
			if (!t) {
				ft_meta_lock_release(FT_META_CORE(m));
				ret = -ENOMEM;
			} else {
				ft_flip_txn_lock_register(t, FT_META_CORE(m),
					snap);
				ft_flip_txn_record_nr_child_inc(t, m);
				ft_flip_txn_destroy(t);
			}
		}
	}
	flavor->read_unlock();
	return ret;
}
#endif

#ifdef FEATURE_FT_HOLD_TRACE
/*
 * The second thread of _cds_ft_debug_excl_red.  It claims the stamp of
 * @arg's node without taking its lock, as an op that forgot its lock
 * would.  The oracle aborts the process in the claim.  If it does
 * not, yield the stamp, so that no stamp of this thread outlives it.
 */
static void *ft_excl_red_thread(void *arg)
{
	struct cds_ft_metadata *m = (struct cds_ft_metadata *) arg;

	ft_hold_trace_note(FT_META_CORE(m), FT_META_CORE(m), false, __func__,
		__LINE__);
	ft_hold_trace_drop_tolerant(FT_META_CORE(m));
	return NULL;
}

/*
 * Test hook: the red control of the E.2 exclusion oracle
 * (ft_owner_stamp_claim), a run which must fail.  Take the lock of @ft's
 * root node and claim its stamp, as ft_dlm_acquire_set_at does for a
 * member it took.  Then let a second thread claim the same stamp
 * without the lock.  The oracle then aborts the process.  Return
 * -EINVAL if the root is not a plain internal node, -EAGAIN if
 * ft_dlm_lock_now refuses its lock, or the negated pthread_create
 * error.  Return 0 if the process did not abort, as in an
 * FT_EXCL_REPORT_ONLY build.  Call it outside any read section and
 * writer scope.  The hook exists only in a FEATURE_FT_HOLD_TRACE build,
 * as the oracle does.
 */
int _cds_ft_debug_excl_red(struct cds_ft *ft);
int _cds_ft_debug_excl_red(struct cds_ft *ft)
{
	const struct rcu_flavor_struct *flavor = ft->group->flavor;
	struct cds_ft_inode_flag *nf;
	struct cds_ft_metadata *m = NULL;
	pthread_t tid;
	uintptr_t snap;
	int ret = -EINVAL;

	flavor->read_lock();
	nf = rcu_dereference(ft->root);
	if (nf && !ft_node_external(nf) && !ft_node_compressed(nf) &&
			!ft_node_skip_compressed(nf) &&
			!ft_node_flip_proxy(nf)) {
		m = cds_ft_item_to_metadata(ft_node_ptr(nf));
		ret = ft_dlm_lock_now(FT_META_CORE(m), &snap);
	}
	flavor->read_unlock();
	if (ret)
		return ret;
	ft_hold_trace_note(FT_META_CORE(m), FT_META_CORE(m), false, __func__,
		__LINE__);
	ret = pthread_create(&tid, NULL, ft_excl_red_thread, m);
	if (!ret)
		(void) pthread_join(tid, NULL);
	else
		ret = -ret;
	/* The release drops our entry and yields our stamp. */
	ft_meta_lock_release(FT_META_CORE(m));
	return ret;
}
#endif

#ifdef FEATURE_FT_FAULT_INJECT
/*
 * Test hook for the growth of a flip txn's staged release list
 * (ft_flip_txn_release_after_add).  On one flip txn, take the lock of
 * @ft's root node and record its release.  Then build @n fresh nodes
 * locked at birth.  Each lock stages one release.  When @n + 1 is above
 * the floor (FT_FLIP_TXN_FLOOR_REL_AFTER), the list grows.  Then commit.  To
 * fail that growth, arm cds_ft_fault_relafter_countdown before the call.
 *
 * With @reserve 1, first pre-reserve the txn as a bounded op does.
 * Reserve @n + 1 records (ft_flip_txn_reserve), one per release record:
 * the root's and each fresh node's.  These records are pure releases and
 * store nothing, but a bounded op counts them.  That reservation also
 * sizes the list for the @n + 1 releases, so staging never grows it, and
 * the commit cannot fail.  Then reserve a lock set of @n + 1
 * (ft_flip_txn_reserve_lockset), so that registering the @n + 1 locks
 * never allocates either.
 *
 * With @reserve 2, stage first and reserve after, as an op which widens
 * a txn it did not pre-reserve.  Stage the root's release and those of
 * @n fresh nodes on the txn as created.  Then widen it by @n records
 * (ft_flip_txn_reserve_extra), and reserve a lock set of 2 * @n + 1.
 * Then stage the releases of @n more fresh nodes.  The widening must
 * count the @n + 1 releases already staged, which store no record.
 * Otherwise the list grows after the reservation.
 *
 * Store the commit's status in @status: 0 for OK, -ENOMEM for
 * MEMORY_ERROR, -EAGAIN for any other status.  @status is written only
 * when the hook returns 0 or -EBUSY.
 *
 * Return:
 *   - -EINVAL if the root is not a plain internal node;
 *   - -EAGAIN if the root's lock is already taken;
 *   - -ENOMEM if a node, the txn or its reservation cannot be
 *     allocated;
 *   - -EBUSY if the root's lock is still held after the commit;
 *   - 0 otherwise.
 * The fresh nodes are freed unpublished.  Call it from an online thread,
 * outside any read section and writer scope.
 */
int _cds_ft_debug_rel_after_grow(struct cds_ft *ft, unsigned int n,
		int reserve, int *status);
int _cds_ft_debug_rel_after_grow(struct cds_ft *ft, unsigned int n,
		int reserve, int *status)
{
	const struct rcu_flavor_struct *flavor = ft->group->flavor;
	struct cds_ft_inode **fresh;
	struct cds_ft_inode_flag *nf;
	struct cds_ft_metadata *m = NULL, *fm;
	struct ft_flip_txn *t;
	unsigned int i, nr = 0, nr_fresh;
	bool oom = false;
	uintptr_t snap;
	int ret = -EINVAL;

	nr_fresh = reserve == 2 ? 2 * n : n;
	fresh = (struct cds_ft_inode **) calloc(nr_fresh ? nr_fresh : 1,
			sizeof(*fresh));
	if (!fresh)
		return -ENOMEM;
	flavor->read_lock();
	nf = rcu_dereference(ft->root);
	if (nf && !ft_node_external(nf) && !ft_node_compressed(nf) &&
			!ft_node_skip_compressed(nf) &&
			!ft_node_flip_proxy(nf)) {
		m = cds_ft_item_to_metadata(ft_node_ptr(nf));
		ret = ft_dlm_lock_now(FT_META_CORE(m), &snap);
	}
	if (ret)
		goto out;
	t = ft_flip_txn_create(ft, false);
	if (t && reserve == 1 && (!ft_flip_txn_reserve(t, n + 1) ||
			!ft_flip_txn_reserve_lockset(t, n + 1))) {
		ft_flip_txn_destroy(t);
		t = NULL;
	}
	if (!t) {
		ft_meta_lock_release(FT_META_CORE(m));
		ret = -ENOMEM;
		goto out;
	}
	ft_flip_txn_lock_register(t, FT_META_CORE(m), snap);
	ft_flip_txn_record_release_lock(t, FT_META_CORE(m), snap);
	for (nr = 0; nr < n; nr++) {
		fresh[nr] = alloc_cds_ft_node(ft, &ft_types[0], &fm);
		if (!fresh[nr])
			break;
		ft_flip_txn_lock_born(t, fm);
	}
	if (nr == n && reserve == 2) {
		if (!ft_flip_txn_reserve_extra(t, n) ||
				!ft_flip_txn_reserve_lockset(t, 2 * n + 1))
			oom = true;
		for (; !oom && nr < nr_fresh; nr++) {
			fresh[nr] = alloc_cds_ft_node(ft, &ft_types[0], &fm);
			if (!fresh[nr])
				break;
			ft_flip_txn_lock_born(t, fm);
		}
	}
	if (oom || nr < nr_fresh) {
		ft_flip_txn_destroy(t);
		ret = -ENOMEM;
		goto out;
	}
	switch (ft_flip_txn_commit(ft, t)) {
	case URCU_TXN_STATUS_OK:
		*status = 0;
		break;
	case URCU_TXN_STATUS_MEMORY_ERROR:
		*status = -ENOMEM;
		break;
	default:
		*status = -EAGAIN;
		break;
	}
	ret = (ft_meta_state_load(m) & FT_STATE_LOCK) ? -EBUSY : 0;
out:
	flavor->read_unlock();
	for (i = 0; i < nr; i++)
		free_cds_ft_node_unpublished(ft, fresh[i]);
	free(fresh);
	return ret;
}
#endif

#if defined(DEBUG_RCU) || defined(CONFIG_RCU_DEBUG)
/* When this thread's compaction op entered the lane. */
static __thread struct timespec ft_compact_lane_t0;
#endif

/*
 * ft_op_begin() for compaction.  In debug builds, also count a lane entry
 * and start its clock.
 */
static inline
void ft_compact_op_begin(struct ft_op *op)
{
	ft_op_begin(op);
#if defined(DEBUG_RCU) || defined(CONFIG_RCU_DEBUG)
	if (op->in_lane) {
		FT_CD_INC(ft_op_earned_lane(op) ?
			FT_CD_LANE_EARNED : FT_CD_LANE_JOINED);
		clock_gettime(CLOCK_MONOTONIC, &ft_compact_lane_t0);
	}
#endif
}

/*
 * Close a compaction attempt: one walk of a key.  The key's lane episode,
 * if any, goes on.  It ends when the key is done (ft_op_episode_end in the
 * step), when the public step returns, or at cds_ft_compact_end.
 * Refusals counted by the lock acquires (ft_acq_contended) belong to this
 * attempt: a lost walk was aged for them already (ft_compact_replan_wait,
 * or the step's BUSY return), and those of a walk that went on to succeed
 * belong to no retry.  Drop them, so they do not age the thread's next
 * op.  In debug builds, charge the time the op held the lane.
 */
static inline
void ft_compact_op_end(struct ft_op *op)
{
#if defined(DEBUG_RCU) || defined(CONFIG_RCU_DEBUG)
	bool laned = op->in_lane;
#endif

	ft_op_attempt_close(op);
	ft_acq_contended = 0;
#if defined(DEBUG_RCU) || defined(CONFIG_RCU_DEBUG)
	if (laned) {
		struct timespec t1;
		unsigned long ns;

		clock_gettime(CLOCK_MONOTONIC, &t1);
		ns = (unsigned long) ((t1.tv_sec - ft_compact_lane_t0.tv_sec) *
			1000000000L + (t1.tv_nsec - ft_compact_lane_t0.tv_nsec));
		FT_CD_ADD(FT_CD_LANE_NS_SUM, ns);
		FT_CD_MAX(FT_CD_LANE_NS_MAX, ns);
	}
#endif
}

/*
 * Between two walks of one key, close the attempt and wait for the word
 * which refused it to clear.  The word held a LOCK, or a peer's parked
 * proxy.  Then open the next attempt.  A point op waits the same way on a
 * proxy, and on a LOCK only when it held the lane (ft_txn_attempt_bail).
 * The pass waits even when it does not hold the lane.  Without the wait, a
 * writer which holds the word for one commit can make every walk of the
 * key lose.  The wait yields and is bounded (ft_lane_refused_wait).  No
 * node lock is held here: each relocation releases its own.
 * ft_compact_op_begin() then enters the lane if the op holds an episode
 * or earned one, if a global episode runs, or if the want set refused its
 * last walk (struct ft_lane).
 *
 * The wait runs inside the step's read-side section, which keeps the
 * refused word's node allocated while it is polled.  So it holds back
 * grace periods.  Each wait lasts ~1.3 ms at most.  A step waits at most
 * FT_COMPACT_STEP_WAITS times, ~10 ms, for all its keys.  The next lost
 * walk ends the step BUSY, and the key's lost walks carry to the next
 * step.
 *
 * The step waits, and is capped, the same way when it holds the FT-wide
 * writer lock (bulk mode, or a COARSE trie).  That lock does not exclude
 * every point writer on a FINE trie.  At the bulk gate's two edges, point
 * ops which sampled the gate clear still run beside the step with DLM
 * node locks only (ft_bulk_window_owner).  So do FINE promotions
 * (ft_rank_promote) and FINE recount steps.  Any of them can hold the
 * refused word.  Writers queued on the FT-wide lock wait for the step's
 * waits too.  The cap bounds the step's waits on refused words, and so
 * that part of their delay.
 *
 * The cap does not bound the step's wait to enter the lane.  That wait
 * ends because the lane serves its oldest waiter within a time bound
 * (struct ft_lane).  The bound needs the lane's owner and its running
 * waiters to run, and none of them waits on the step:
 *  - no lane holder takes the FT-wide lock (ft_writer_lock_take asserts
 *    it), and the step holds no node lock while it waits;
 *  - a waiter waits only inside the lane's own lock call.
 */
static inline
void ft_compact_replan_wait(struct ft_op *op)
{
	struct ft_acq_stamps st;

	if (op->lane_published) {
		FT_LANE_DBG_INC(FT_LD_KEPT);
		FT_CD_INC(FT_CD_KEPT);
	}
	/* Age the op once per refused lock-set, as ft_txn_attempt_bail. */
	while (ft_acq_contended) {
		ft_op_conflict(op);
		ft_acq_contended--;
	}
	ft_acq_stamps_take(&st);	/* ft_compact_op_end clears them */
	ft_op_episode_lost(op, &st);	/* the want set (struct ft_lane) */
	ft_compact_op_end(op);
	FT_CD_INC(FT_CD_WAITS);
	if (ft_lane_refused_wait(op->flavor, &st))
		FT_CD_INC(FT_CD_WAIT_BLOCKED);
	ft_compact_op_begin(op);
}

static
void ft_compact_descend(struct cds_ft *ft, const uint8_t *key,
		size_t key_len, struct cds_ft_node *cell_head,
		unsigned long *relocated, int *bail, unsigned int *waits,
		struct ft_op *op)
{
	const struct cds_ft_key_map *km = &ft->group->key_map;
	struct cds_ft_inode_flag **holder = &ft->root;
	/* The node containing *@holder (NULL at the root slot), and its start. */
	struct cds_ft_inode_flag *holder_owner = NULL;
	struct ft_lock_ctx ctx;
	size_t depth = 0;
	/* Walks of this key that a point writer's change may restart. */
	unsigned int retries = FT_COMPACT_DESCEND_RETRIES;

	/*
	 * No outer held set.  Each relocation acquires, commits and releases
	 * its own lock-set.  So the only dedupe that matters is the intra-set
	 * one, which ft_dlm_acquire_set already does.
	 */
	/*
	 * On a stale plan, the descent walks the key again, up to
	 * FT_COMPACT_DESCEND_RETRIES times (FT_COMPACT_REPLAN_OR_STOP).
	 * Each re-plan ages @op, as a point op's retry does, unless the want
	 * set refused the walk.  A peer which starves on one of these
	 * anchors has it in its want set (struct ft_lane).  The pass's take
	 * of it then refuses itself, and the next walk queues on the lane
	 * behind that peer.  In bulk mode the pass holds the FT-wide lock
	 * and ignores the want set.
	 *
	 * Nothing under this descent waits for a grace period.  So holding a
	 * lane turn across it cannot stall the readers it would then wait on.
	 */
	ft_lock_ctx_init(&ctx, NULL, op);

restart:
#if defined(DEBUG_RCU) || defined(CONFIG_RCU_DEBUG)
	/* Test hook: lose this walk (_cds_ft_debug_compact_lose). */
	if (FT_COMPACT_DESCEND_RETRIES - retries <
			uatomic_load(&ft_compact_lose, CMM_RELAXED)) {
		*bail = -EAGAIN;
		FT_COMPACT_REPLAN_OR_STOP();
	}
#endif
	for (;;) {
		struct cds_ft_inode_flag *nf = rcu_dereference(*holder);
		struct cds_ft_inode_flag **child_slot = NULL;
		struct cds_ft_inode_flag *raw;
		uint8_t ord;

		if (!nf)
			return;		/* the key was removed */
		if (ft_node_flip_proxy(nf) || ft_node_compressed(nf) ||
				ft_node_skip_compressed(nf)) {
			/*
			 * *@holder held a plain child when the walk chose it.
			 * Now a point writer's commit is in flight on it (a
			 * parked proxy), or has put a compressed node there.
			 * The plan is stale: walk this key again.
			 */
			*bail = -EAGAIN;
			FT_COMPACT_REPLAN_OR_STOP();
		}
		if (ft_node_external(nf)) {
			/* reached a leaf: is it the chain the lookup landed on? */
			if (cell_head && holder_owner &&
					ft_node_ptr(nf) ==
						(struct cds_ft_inode *) cell_head)
				if (ft_compact_cell_at(ft, cell_head,
						holder_owner, &ctx, relocated,
						bail))
					FT_CD_INC(FT_CD_CELLS);
			FT_COMPACT_REPLAN_OR_STOP();
			return;
		}
		if (!cds_ft_metadata_in_recompact_private(
				cds_ft_item_to_metadata(ft_node_ptr(nf)))) {
			ft_compact_relocate_at(ft, holder, nf, &ctx, bail);
			FT_COMPACT_REPLAN_OR_STOP();
			(*relocated)++;
			nf = rcu_dereference(*holder);	/* the relocated node */
			if (!nf || ft_node_flip_proxy(nf) ||
					ft_node_external(nf) ||
					ft_node_compressed(nf) ||
					ft_node_skip_compressed(nf))
				goto restart;	/* changed again */
		}
		/*
		 * Enter the node before descending past it, so that its
		 * children anchor on the levels its span covers.  Enter the
		 * RELOCATED node, so that the table names a live boundary.
		 *
		 * The node is entered over one key byte.  *@holder is always a
		 * plain internal node: a compressed run arrives through the
		 * arms below, which enter it over its own length.  This is the
		 * same one byte that the depth++ below consumes.
		 */
		if (depth >= key_len) {
			/*
			 * Consumed the whole key: a PREFIX head, held by @nf.
			 * No lock is held yet, and a point writer may commit
			 * this word.  So load it atomically, and resolve a
			 * parked proxy.  A stale value only skips the cell for
			 * this pass.
			 */
			if (cell_head && ft_dereference_external(
					cds_ft_item_to_metadata(
					ft_node_ptr(nf))->external_nodes) ==
						cell_head)
				if (ft_compact_cell_at(ft, cell_head, nf,
						&ctx, relocated, bail))
					FT_CD_INC(FT_CD_CELLS);
			FT_COMPACT_REPLAN_OR_STOP();
			return;
		}
		ord = key_to_ordinal(key[depth], km);
		raw = ft_node_get_nth_skip(nf, &child_slot, ord, FT_PF_NONE);
		if (!raw)
			return;		/* child absent (e.g. concurrent removal) */
		holder_owner = nf;
		depth++;		/* child-index byte (matches iter_key = *key++) */
		if (ft_node_skip_compressed(raw)) {
			struct cds_ft_compressed_node *cn =
				ft_skip_to_compressed(ft, raw);
			unsigned int span = ft_skip_len(raw);

			/*
			 * A stale skip word can resolve to a node that is no
			 * longer its compressed node.  Check the length the
			 * skip word encodes before trusting it, here and on the
			 * already-relocated shortcut below.
			 */
			if (!cn || cn->len != span) {
				*bail = -EAGAIN;
				FT_COMPACT_REPLAN_OR_STOP();
			}

			/*
			 * Relocate the compressed node carrying the skip.
			 *
			 * ft_skip_to_compressed recovers it through the
			 * child's back-pointer.  So a skip whose target is
			 * an external leaf is handled too.  The parent of
			 * such a leaf is cell-indirect.  A point writer may
			 * move that back-pointer: the relocation checks
			 * under its locks that the skip still resolves to
			 * cn, and re-plans otherwise.
			 *
			 * The grandparent slot is a skip pointer addressing
			 * the target, not cn.  So it needs no repoint (NULL).
			 *
			 * Continue at cn->child.  An internal target is
			 * relocated next iteration.  An external leaf is not
			 * itself relocatable: it ends the descent at the
			 * loop's ft_node_external check.
			 */
			if (!cds_ft_metadata_in_recompact_private(
					cds_ft_item_to_metadata((struct cds_ft_inode *) cn))) {
				cn = ft_compact_relocate_compressed(ft, cn, NULL,
					child_slot, nf, (unsigned int) depth,
					&ctx, bail);
				FT_COMPACT_REPLAN_OR_STOP();
				(*relocated)++;
			}
			/*
			 * Enter the LIVE compressed node by its own flag.
			 * The skip word would also resolve to it, through the
			 * child's back-pointer.  But a skip word in the table
			 * makes a later anchor query name the elided node
			 * instead of a member (see the header).
			 */
			holder_owner = ft_compressed_node_flag(cn);
			depth += span;
			holder = &cn->child;
		} else if (ft_node_compressed(raw)) {
			struct cds_ft_compressed_node *cn = ft_compressed_node_ptr(raw);
			unsigned int span = cn->len;

			/* Traditional: the grandparent slot (child_slot) holds the cn flag. */
			if (!cds_ft_metadata_in_recompact_private(
					cds_ft_item_to_metadata((struct cds_ft_inode *) cn))) {
				cn = ft_compact_relocate_compressed(ft, cn, child_slot,
					NULL, nf, (unsigned int) depth, &ctx,
					bail);
				FT_COMPACT_REPLAN_OR_STOP();
				(*relocated)++;
			}
			holder_owner = ft_compressed_node_flag(cn);
			/* The grandparent slot now holds the relocated node's flag. */
			depth += span;
			holder = &cn->child;
		} else {
			holder = child_slot;	/* plain internal or external child */
		}
	}
}

/* Default per-step relocation budget when cds_ft_compact_step(batch == 0). */
#define FT_COMPACT_BATCH_DEFAULT	64

/*
 * Resumable compaction state.  Heap-allocated by cds_ft_compact_begin so the
 * caller treats it as opaque.
 *
 * The navigation iterator is left in its default CACHED mode.  Within a
 * step's read-lock window it advances incrementally on its cached path.
 * This works because relocation preserves key order, and because the step
 * drops the iterator's cached cell after each key, since the walk may have
 * moved it.  The iterator retains the cursor key itself.
 *
 * Between steps the path is invalidated, so the iterator's key is the only
 * resume token.  The private-range context persists and is merged at end.
 */
struct cds_ft_compact_state {
	struct cds_ft *ft;
	struct cds_ft_iter *iter;
	struct ft_recompact_alloc_ctx ctx;
	bool started;
	bool done;
	/*
	 * Set when the last step stopped because a relocation hit an allocation
	 * failure (memory pressure).  The bound iterator cursor is left AT the
	 * interrupted key.  So a subsequent step re-attempts that key
	 * INCLUSIVELY (cds_ft_lookup_ge).  Resume must lose no key: leaving
	 * even one node of a key un-relocated pins its whole old arena range
	 * against reclaim.
	 * Reset at each step entry (a fresh attempt clears it).
	 */
	int bail;		/* 0, or the errno that stopped the last step */
	/*
	 * The lost walks and the learned cost of the current key, carried
	 * from step to step.  Each step builds a new op, seeded with these.
	 * So a key which keeps losing earns the escalation lane
	 * (ft_op_earned_lane), as a point op does after its retries.  One
	 * step alone ages its op by about FT_COMPACT_DESCEND_RETRIES + 1,
	 * well under FT_OP_LANE_MIN.  Reset when the cursor passes a key.
	 */
	unsigned long op_retry;
	unsigned int op_cost;
	/*
	 * The current key's op raised lane->active (op->lane_published).
	 * Carried like op_retry, between the steps of cds_ft_compact.  The
	 * episode ends when the key is done, when the public step returns,
	 * or at cds_ft_compact_end if the pass stops before.
	 */
	int op_published;
	/* The episode's want-set state, carried as op_published is. */
	int op_ep_global;
	unsigned long op_ep;
	unsigned int op_ep_lost;
	unsigned long busy_run;	/* BUSY steps in a row on the current key */
	bool cache_swept;	/* the first step flushed the slab caches */
};


/*
 * Start a pass and return its state.  On failure, return NULL.  *@busy
 * is then true if another pass of @ft is in flight, and false if an
 * allocation failed.
 *
 * The cmpxchg on @ft->active_compact claims the one pass of the trie, as
 * cds_ft_rank_recount_begin claims rank_recount_active.  Of two threads
 * which begin at once, only one gets the pass.
 */
static
struct cds_ft_compact_state *ft_compact_begin_ex(struct cds_ft *ft,
		bool *busy)
{
	struct cds_ft_compact_state *st;

	*busy = false;
	st = calloc(1, sizeof(*st));
	if (!st)
		return NULL;
	if (cds_ft_iter_create(ft, &st->iter) != CDS_FT_STATUS_OK) {
		free(st);
		return NULL;
	}
	ft_recompact_alloc_init(&st->ctx);
	st->ft = ft;
	if (uatomic_cmpxchg(&ft->active_compact, NULL, st) != NULL) {
		*busy = true;
		cds_ft_iter_destroy(st->iter);
		free(st);
		return NULL;
	}
	/*
	 * Empty the slab caches, and send the group's frees to the arenas
	 * until the end.  A cached slot counts as live, so it would keep a
	 * range which the pass empties from being reclaimed.
	 */
	ft_alloc_cache_bypass_begin(ft->group);
	return st;
}

enum cds_ft_status cds_ft_compact_begin(struct cds_ft *ft,
		struct cds_ft_compact_state **stp)
{
	bool busy;

	if (!stp)
		return CDS_FT_STATUS_INVALID_ARGUMENT_ERROR;
	*stp = NULL;
	/* Refuse a caller inside a read-side section (see fractal-trie.h). */
	if (!ft || ft_in_read_section(ft->group->flavor))
		return CDS_FT_STATUS_INVALID_ARGUMENT_ERROR;
	*stp = ft_compact_begin_ex(ft, &busy);
	if (!*stp)
		return busy ? CDS_FT_STATUS_BUSY_ERROR :
			CDS_FT_STATUS_MEMORY_ERROR;
	return CDS_FT_STATUS_OK;
}

#if defined(DEBUG_RCU) || defined(CONFIG_RCU_DEBUG)
int _cds_ft_debug_compact_episode_open(struct cds_ft_compact_state *st);

/* True if the pass's current key holds a lane episode. */
int _cds_ft_debug_compact_episode_open(struct cds_ft_compact_state *st)
{
	return st->op_published;
}
#endif

/* End the lane episode the pass's current key holds, if any. */
static
void ft_compact_episode_end(struct cds_ft_compact_state *st)
{
	if (st->op_published) {
		struct ft_op op = { .lane = &st->ft->lane,
			.lane_published = 1, .ep_global = st->op_ep_global,
			.ep = st->op_ep, .ep_lost = st->op_ep_lost };

		ft_op_episode_end(&op);
		st->op_published = 0;
		st->op_ep_global = 0;
		st->op_ep = 0;
		st->op_ep_lost = 0;
	}
}

/*
 * One step.  @keep: keep the current key's lane episode open across the
 * return, for a caller which steps again at once (cds_ft_compact).
 * Otherwise end it: the public step returns to a caller which may pause,
 * and the writers of the trie must not stay queued meanwhile.  The key's
 * lost attempts are carried either way, so the next step publishes again
 * at its first attempt.
 */
static
enum cds_ft_compact_status ft_compact_step(struct cds_ft_compact_state *st,
		size_t batch, bool keep)
{
	struct cds_ft *ft = st->ft;
	const struct rcu_flavor_struct *flavor = ft->group->flavor;
	unsigned long relocated = 0;
	unsigned int waits = FT_COMPACT_STEP_WAITS;
	bool resume_inclusive, parked = false;
	struct ft_op optxn;

	ft_txn_op_init(ft, &optxn);
	ft_op_plain_begin(ft, &optxn);
	if (st->done)
		return CDS_FT_COMPACT_DONE;
	if (!st->cache_swept) {
		ft_alloc_cache_sweep(ft->group);
		st->cache_swept = true;
	}
#if defined(DEBUG_RCU) || defined(CONFIG_RCU_DEBUG)
	ft_dbg_no_hold = 1;	/* the hold hook is for the writers */
#endif
	optxn.retry = st->op_retry;
	optxn.txn.cost = st->op_cost;
	optxn.lane_published = st->op_published;
	optxn.ep_global = st->op_ep_global;
	optxn.ep = st->op_ep;
	optxn.ep_lost = st->op_ep_lost;
#if defined(DEBUG_RCU) || defined(CONFIG_RCU_DEBUG)
	/* Test hook: start each key aged (_cds_ft_debug_compact_preage). */
	if (optxn.retry < uatomic_load(&ft_compact_preage, CMM_RELAXED))
		optxn.retry = uatomic_load(&ft_compact_preage, CMM_RELAXED);
#endif
	FT_CD_INC(FT_CD_STEPS);
	if (batch == 0)
		batch = FT_COMPACT_BATCH_DEFAULT;

	/*
	 * If the previous step stopped on OOM, its bound cursor is the
	 * interrupted (not-fully-relocated) key.  Re-attempt it INCLUSIVELY on
	 * this step's first lookup (lookup_ge, >=).  Do not advance past it
	 * (lookup_gt, >).  Completing that key is what lets its old range
	 * drain.
	 *
	 * The descent is idempotent (already-relocated nodes are recompact_
	 * private), so the re-attempt only finishes the un-relocated remainder.
	 */
	resume_inclusive = st->bail != 0;
	st->bail = 0;

	/*
	 * Route this step's relocations into private ranges.  Hold the RCU
	 * read lock for the whole batch:
	 * - it keeps the iterator's reads and our descents safe;
	 * - it defers our own call_rcu node frees until the read-unlock
	 *   between steps.
	 *
	 * At that read-unlock the drained ranges reclaim and concurrent
	 * mutations get their window.
	 */
	ft_recompact_alloc_set_active(&st->ctx);
	flavor->read_lock();
	/*
	 * ☞ THE MODE FLIP, PER STEP.  A fine trie's point op samples the bulk
	 * gate once per op, from inside a read-side section.  A bulk op
	 * publishes the gate, then waits one grace period.  That drains every
	 * op that saw the gate clear.  Every later op queues on the FT-wide
	 * lock (ft_writer_lock_scope_enter, G5.25).
	 *
	 * Compaction follows the same protocol one STEP at a time.  The scope
	 * is entered inside this step's read-side section.  So the gate's
	 * grace period covers the batch.  A bulk op that starts between two
	 * steps makes the next step queue.
	 *
	 * Sampling once for a whole cds_ft_compact pass would not do.  The
	 * gate's grace period could then complete between two steps, and the
	 * bulk body would run beside a compaction that holds no FT-wide lock.
	 * Excluding that case is what lets bulk ops take no node lock of their
	 * own.
	 *
	 * So no scope may span the pass either.  On a FINE trie a scope that
	 * samples the gate clear keeps a read-side section until it exits.  A
	 * pass-long scope would then stop every grace period of the flavor
	 * for the whole pass: reclaim, the bulk gate and synchronize_rcu.
	 *
	 * The step's DLM locks (the relocations' lock sets) stay.  In bulk
	 * mode a step takes BOTH, like a point op.  The reason is that at the
	 * gate's two edges it meets ops that hold DLM locks only.
	 */
	{
	CDS_FT_SCOPED_WRITER(ft);

	while (relocated < batch) {
		uint8_t key[FT_MAX_KEY_LEN];
		size_t key_len;
		enum cds_ft_status s;

		/*
		 * Cached iter: lookup_gt advances incrementally on the cached
		 * path within this read-lock window.  The path was invalidated
		 * at the previous read-unlock.  So the first lookup of each
		 * batch re-descends the current structure, from the iterator's
		 * retained key.  On an OOM resume it does so inclusively (see
		 * above).
		 */
		if (!st->started)
			s = cds_ft_lookup_first(ft, st->iter);
		else if (resume_inclusive)
			s = cds_ft_lookup_ge(ft, st->iter);
		else
			s = cds_ft_lookup_gt(ft, st->iter);
		resume_inclusive = false;	/* only the first lookup re-attempts */
		st->started = true;
		/*
		 * A leaf with a bad stored key length has no key to descend
		 * by (cds_ft_group_attr_set_key_len_offset).  Leave its path
		 * where it is, and step to the next key on the ordered list.
		 *
		 * Each such leaf counts against @batch, so that a long run of
		 * them does not make one long step.  When the budget runs out
		 * on one, set the iterator to the key of that leaf read from
		 * the trie.  That key does not depend on the stored length.
		 * The next step resumes after the leaf.
		 */
		while (s == CDS_FT_STATUS_OK && cds_ft_iter_get_key(st->iter,
				key, sizeof(key), &key_len) ==
				CDS_FT_STATUS_INVALID_ARGUMENT_ERROR) {
			if (++relocated >= batch) {
				uint8_t scratch[FT_MAX_KEY_LEN];
				const uint8_t *ordinals;

				key_len = ft_node_structural_key(ft,
						cds_ft_iter_node(st->iter),
						scratch, &ordinals);
				ft_ordinals_to_key(key, ordinals, key_len,
						&ft->group->key_map);
				cds_ft_iter_set_key(st->iter, key, key_len);
				parked = true;
				break;
			}
			s = cds_ft_next(ft, st->iter);
		}
		if (parked)
			break;
		if (s != CDS_FT_STATUS_OK) {	/* NOT_FOUND or error: finished */
			st->done = true;
			break;
		}
		ft_compact_op_begin(&optxn);
		ft_compact_descend(ft, key, key_len, st->iter->node,
				&relocated, &st->bail, &waits, &optxn);
		/*
		 * The walk may have moved the cell which the iterator has
		 * cached, and freed the old one.  Drop it.  The next lookup, or
		 * cds_ft_iter_bind_key() below, reads the cell from the head's
		 * prev.
		 */
		st->iter->ord_cell_node = NULL;
		if (st->bail == -EAGAIN) {
			struct ft_acq_stamps lost;

			/* The last walk lost: age it per refused lock-set. */
			while (ft_acq_contended) {
				ft_op_conflict(&optxn);
				ft_acq_contended--;
			}
			/*
			 * The step ends BUSY.  Add the refused word to the
			 * want set of the key's episode, and count the loss
			 * toward FT_LANE_WANT_M (struct ft_lane).
			 * ft_compact_replan_wait does the same between two
			 * walks.
			 */
			ft_acq_stamps_take(&lost);
			ft_op_episode_lost(&optxn, &lost);
		}
		ft_compact_op_end(&optxn);
		if (!st->bail) {
			/*
			 * The key is done: end its lane episode, and the next
			 * key starts unaged.
			 */
			ft_op_episode_end(&optxn);
			optxn.retry = 0;
			optxn.txn.cost = 0;
			st->busy_run = 0;
		}
		/*
		 * ☞ THE CELL IS NOW RELOCATED INSIDE THE WALK
		 * (ft_compact_descend).  That frame has the chain's HOLDER and
		 * its depth.  The cell's lock is taken on these.  The rest of
		 * this note describes that relocation.
		 *
		 * Relocate this key's cell into a dense private cell range, in
		 * the same key order the iterator visits.  The ordered cell
		 * list then becomes a near-sequential scan.  iter->node is the
		 * chain head; its cell is head->prev.
		 *
		 * Skip a cell already moved this pass (its range is
		 * recompact_private).  This mirrors the node descent, so the
		 * pass is idempotent and re-visits do not re-allocate.
		 *
		 * Skip it too when the descent stopped on OOM.  The head node
		 * may be un-relocated, and the resume re-attempts this whole
		 * key anyway.
		 */
		if (st->bail)
			break;		/* stop the pass; the resume re-attempts */
	}
	}	/* the step's writer scope */
	/*
	 * Drop the cached path before releasing the read lock: the nodes it
	 * references become eligible for the grace-period free once unlocked.
	 *
	 * Bind, do not just invalidate.  Binding materializes the iterator's
	 * key into its own buffer.  On a reference-keycopy / ordinal-cell group
	 * the live key is a leaf reference, which does NOT survive the unlock.
	 * The next step re-descends from that key.  On an OOM stop, this is the
	 * interrupted key.
	 *
	 * A step which stopped on a leaf with a bad stored key length set the
	 * key into the iterator's buffer above, which also dropped the path.
	 * It has nothing to bind.
	 */
	if (!parked)
		cds_ft_iter_bind_key(st->iter);
	flavor->read_unlock();
	ft_recompact_alloc_set_active(NULL);
	/*
	 * A bail takes precedence (the caller resumes from the interrupted
	 * key); otherwise report completion or that more remains.  -EAGAIN and
	 * -ENOMEM are reported APART: a caller told OOM frees memory, which is
	 * the wrong remedy for a peer that merely held a lock-set.
	 */
	st->op_retry = optxn.retry;
	st->op_cost = optxn.txn.cost;
	st->op_published = optxn.lane_published;
	st->op_ep_global = optxn.ep_global;
	st->op_ep = optxn.ep;
	st->op_ep_lost = optxn.ep_lost;
#if defined(DEBUG_RCU) || defined(CONFIG_RCU_DEBUG)
	ft_dbg_no_hold = 0;
#endif
	if (st->bail == -EAGAIN && optxn.lane_published)
		FT_CD_INC(FT_CD_KEPT);	/* BUSY, laned */
	FT_CD_MAX(FT_CD_STEP_WAITS_MAX,
		FT_COMPACT_STEP_WAITS - waits);
	if (!keep)
		ft_compact_episode_end(st);
	if (st->bail == -EAGAIN) {
		unsigned long run = ++st->busy_run;

		FT_CD_INC(FT_CD_BUSY);
		FT_CD_MAX(FT_CD_BUSY_RUN_MAX, run);
	}
	if (st->bail)
		return st->bail == -EAGAIN ? CDS_FT_COMPACT_BUSY :
			CDS_FT_COMPACT_OOM;
	return st->done ? CDS_FT_COMPACT_DONE : CDS_FT_COMPACT_MORE;
}

enum cds_ft_compact_status cds_ft_compact_step(struct cds_ft_compact_state *st,
		size_t batch)
{
	/* Refuse a caller inside a read-side section (see fractal-trie.h). */
	if (!st || ft_in_read_section(st->ft->group->flavor))
		return CDS_FT_COMPACT_INVALID_ARGUMENT;
	return ft_compact_step(st, batch, false);
}

void cds_ft_compact_end(struct cds_ft_compact_state *st)
{
	/*
	 * A pass of cds_ft_compact can stop with a key's lane episode open
	 * (OOM): end it, or every writer of the trie would queue on the lane
	 * for good.
	 */
	ft_compact_episode_end(st);
	ft_recompact_alloc_merge(&st->ctx);
	ft_alloc_cache_bypass_end(st->ft->group);
	cds_ft_iter_destroy(st->iter);
	/* No other pass began during the merge. */
	urcu_assert_debug(uatomic_load(&st->ft->active_compact) == st);
	/*
	 * Release the claim last.  The cmpxchg orders the merge above, which
	 * clears the recompact_private flags, before the next pass's claim on
	 * this trie.  A pass on another trie can also read these flags (see
	 * struct cds_ft_alloc_range).  It clears this pass's claim only.  It
	 * reads st->ft, so it comes before free().
	 */
	(void) uatomic_cmpxchg(&st->ft->active_compact, st, NULL);
	free(st);
}

enum cds_ft_compact_status cds_ft_compact(struct cds_ft *ft)
{
	const struct rcu_flavor_struct *flavor;
	struct cds_ft_compact_state *st;
	enum cds_ft_compact_status s;
	bool busy;

	/*
	 * The pass reports quiescent states between its steps.  A caller
	 * inside a read-side section would lose its protection there.
	 */
	if (!ft || ft_in_read_section(ft->group->flavor))
		return CDS_FT_COMPACT_INVALID_ARGUMENT;
	flavor = ft->group->flavor;

	/*
	 * No writer scope here: each step enters its own (see
	 * cds_ft_compact_step), so grace periods complete between steps.
	 */
	st = ft_compact_begin_ex(ft, &busy);
	if (!st)	/* another pass is in flight, or no memory */
		return busy ? CDS_FT_COMPACT_BUSY : CDS_FT_COMPACT_OOM;
	/*
	 * One-shot: drive to completion, but STOP on the first OOM rather than
	 * walking the rest of the trie into doomed allocations.  The trie stays
	 * valid and partially compacted; a caller that wants to free memory and
	 * continue should drive cds_ft_compact_begin/step/end (which resumes).
	 *
	 * On BUSY, step again: the next step resumes at the same key.  A key
	 * which keeps losing earns the lane after enough steps (see struct
	 * cds_ft_compact_state), so the loop ends.  Stepping again here,
	 * rather than keeping the cursor across calls, leaves no pass state
	 * on the trie between calls.  It also leaves no private ranges which
	 * a caller could strand by not calling again.
	 */
	do {
		s = ft_compact_step(st, 0, true);
		/*
		 * Let grace periods complete between two steps under EVERY
		 * flavor.  A step ends its own read-side section, but under a
		 * quiescent-state flavor (QSBR) the calling thread remains a
		 * reader until it reports a quiescent state.  Without one, no
		 * grace period completes before the pass returns.  Every
		 * relocation retires its transaction descriptor after a grace
		 * period, and the descriptor slab never gives memory back: a
		 * pass over 200000 keys then left 350 MB of it resident for
		 * good.
		 *
		 * The step has bound its iterator, so the pass holds no
		 * reference here.  The caller holds none either, by contract.
		 * A no-op under the other flavors.
		 */
		if (flavor->read_ongoing())
			flavor->read_quiescent_state();
	} while (s == CDS_FT_COMPACT_MORE || s == CDS_FT_COMPACT_BUSY);
	cds_ft_compact_end(st);
	return s;	/* DONE, or OOM if a step stopped the pass */
}
