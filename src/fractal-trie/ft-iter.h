// SPDX-FileCopyrightText: 2012-2026 Mathieu Desnoyers <mathieu.desnoyers@efficios.com>
//
// SPDX-License-Identifier: LGPL-2.1-only

/*
 * src/fractal-trie/ft-iter.h
 *
 * Userspace RCU library - Fractal Trie: the public iterator (create/destroy/get_key/set_key/bind/reset/copy) and batched cell next/prev iteration.
 *
 * Implementation unit: #included once into the fractal-trie.c translation
 * unit (preserves cross-module inlining).  Not a standalone header.
 */
#ifndef FRACTAL_TRIE_IMPL
#error "ft-iter.h is an implementation unit; #include it from fractal-trie.c only"
#endif

/*
 * Sentinel stored in iter->key_len: the length is DEFERRED.  The ordinal-cell
 * land stores it for a VARIABLE-length identity group.
 * ft_iter_resolve_key_len() resolves it on demand.  The length comes from the
 * leaf (key_len_offset) when present, else from the parent up-walk.  A keyless
 * cell walk therefore reads neither the key nor the length.
 *
 * SIZE_MAX is never a valid key length (max_key_len bounds it).  A consumer
 * that forgets to resolve hits an obvious overflow, not a silently-stale value.
 */
#define FT_ITER_KEY_LEN_LAZY	((size_t) -1)

/*
 * The key length which the library uses for a leaf whose stored length is
 * above the group's maximum.  Such a leaf breaks the contract of
 * cds_ft_group_attr_set_key_len_offset().  A copy by the stored length would
 * overrun the buffer, so the library never copies by it.  valid_key_len()
 * refuses this value.  So an operation which needs the key returns
 * INVALID_ARGUMENT, until the iterator moves.
 */
#define FT_KEY_LEN_INVALID	((size_t) -2)

/*
 * Return the key length stored in the leaf of @node, at the group's
 * key_len_offset.  Return FT_KEY_LEN_INVALID if it is above the group's
 * maximum.
 */
static inline_lookup
size_t ft_leaf_stored_key_len(const struct cds_ft_group *group,
		const struct cds_ft_node *node)
{
	size_t len = *(const size_t *) ft_node_off(node,
			group->key_len_offset);

	if (caa_unlikely(len > group->max_key_len))
		return FT_KEY_LEN_INVALID;
	return len;
}

/*
 * Lazy-ref accessor model (scoped to the ordinal-cell ordered list).
 *
 * This applies to a cell group with a leaf-key offset and an identity key
 * map.  There, the result key of an ordered iteration is held as a LIVE
 * REFERENCE into the matched leaf (iter->node + speculative_key_offset).  It
 * is not copied into iter_key(iter) on every cell-walk step.
 *
 * That removes the per-step key copy, and it saves a real leaf load.  The
 * cell walk never touches the leaf otherwise: its node and ord_next co-reside
 * in the 32B cell.  The descent path differs: its going-up anchor would load
 * the leaf regardless.  That is why the by-reference key was a wash there.
 *
 * iter_key(iter) is therefore NOT the current key for such a position.  Every
 * reader of the current-position key MUST go through ft_iter_read_key().
 * Missing one silently corrupts (e.g. cds_ft_remove_all locating a wrong key).
 */
static inline_lookup
bool ft_iter_key_referenced(const struct cds_ft_iter *iter)
{
	const struct cds_ft_group *group = iter->ft->group;

	return group->ordered_list_set && iter->ft->speculative_key_offset_active &&
		group->key_map.identity && iter->cache_valid && iter->node;
}

/*
 * Return the bytes of @iter's key for a trace event.  Read them in the leaf
 * for an in-leaf key, else in iter_key at iter->key_off.  Do not build the
 * key as ft_iter_read_key() does: an event must not change the iterator.
 * On an ordered walk of a fixed-length group without an in-leaf key, the
 * buffer may then hold an older key.
 */
static inline __attribute__((unused))
const uint8_t *ft_tp_iter_key_bytes(const struct cds_ft_iter *iter)
{
	if (ft_iter_key_referenced(iter))
		return (const uint8_t *) ft_node_off(iter->node,
			iter->ft->group->speculative_key_offset);
	return iter_key(iter) + iter->key_off;
}

/*
 * Resolve the current head's cell for a cell-walk step:
 *  - When the cached cursor still refers to iter->node, use it.  This does
 *    not touch the leaf.
 *  - Else re-enter the walk via the head's prev.  This costs one leaf load,
 *    paid once per walk entry.
 * Return NULL when there is no cell to re-enter from.
 *
 * ☠ A CHAIN MEMBER'S prev IS A NODE, NOT A CELL.  @iter->node was a head when
 * the reader found it.  But a concurrent same-parent rekey merge splices a
 * moved head into an existing chain.  This DEMOTES the head in place: its
 * prev becomes the new predecessor node.
 *
 * Cast as a cell, that node's bytes gave the up-walk a NULL "parent" and a
 * heap address as the cell.  cds_ft_item_to_metadata faulted on it.
 * MEASURED: inv_rekey_merge_same_parent_coherent_readers, SIGSEGV in a reader
 * on every run.
 *
 * A member carries its head's key, so the head's cell is the member's
 * position.  Hop to it.  The cost is O(chain length), as in ft_ext_head_prev.
 */
static inline_lookup
struct ft_ord_cell *ft_ord_cell_cursor(const struct cds_ft_iter *iter)
{
	struct cds_ft_node *cur = iter->node;
	void *prev;
	unsigned long hops = 0;

	/* No position, no cell: see @ord_cell_node in struct cds_ft_iter. */
	if (caa_unlikely(!cur))
		return NULL;
	if (iter->ord_cell_node == cur)
		return iter->ord_cell;
	prev = ft_dereference_prev_resolved(cur);
#ifndef FT_DEBUG_NO_CURSOR_MEMBER_HOP
	while (prev && ft_node_external((struct cds_ft_inode_flag *) prev)) {
		ft_chain_hop_note(iter->ft, iter->node, ++hops,
				"ft_ord_cell_cursor");
		cur = (struct cds_ft_node *) prev;
		prev = ft_dereference_prev_resolved(cur);
	}
#else
	(void) hops;
#endif
	return prev ? ft_ord_cell_ptr(prev) : NULL;
}

/*
 * The climb's recent history, recorded only by the violation-dump build below.
 * Declared unconditionally so the walk can carry a NULL pointer to it in an
 * ordinary build without a second set of declarations.
 */
#define FT_UPWALK_HIST	8
struct ft_upwalk_hist {
	struct cds_ft_inode_flag *nf;
	uintptr_t state;
	void *rcu_func;		/* cds_ft_free_item_rcu{,_arena} => queued/freed */
	struct cds_ft_inode_flag *parent_raw;	/* meta->parent_word, unlaundered */
	struct cds_ft_inode_flag **slot;	/* the (parent, PSO) pair's slot */
	struct cds_ft_inode_flag *slot_val;	/* what that slot actually holds */
};

#ifdef FT_DEBUG_PARENT_VIOLATION
#include <stdio.h>
/*
 * One flag arms BOTH parent-word dumps: this one and ft_get_parent_rcu's in
 * ft-helpers.h.  They check the same invariant at the two loads that carry
 * it.  A report from either is only readable beside the other.
 *
 * Self-diagnosing form of the parent-word assert below.  The bare assert says
 * only THAT a parent read is illegal.  At -O1 every local naming WHICH node
 * produced it is optimized out of the core.  The interesting half is then
 * unrecoverable: the node whose @parent_word yielded the bad value.  That
 * node is the one suspected of having been freed while still referenced.
 * Dump it at the point of detection instead, where the walk is still live.
 *
 * @from is that node (NULL when the bad value came from @cell->parent itself).
 *
 * The two words at @bad are printed raw.  A metadata slot returned to its
 * range freelist has @free_list_next over @parent_word.  A stale parent read
 * therefore lands on a struct cds_ft_metadata_alloc, whose rcu_head is
 * {next, func}.  A @bad[1] that symbolizes to cds_ft_free_item_rcu or
 * cds_ft_free_item_rcu_arena is the freed-item signature.  Symbolize
 * offline: those callbacks are static to fractal-trie-alloc.c.
 *
 * The dump names the node whose parent_word was clobbered.  But the DANGLING
 * LINK is one level BELOW that, on the last node still alive.  That link is
 * what has to be explained.  @hist therefore carries each level.  The
 * live -> freed boundary is then visible in the dump, not inferred from it.
 *
 * Naming the boundary is still not naming the STALE EDGE.  A live node whose
 * parent_word reaches a freed node is equally consistent with two causes.
 *  (a) A retire missed this child's back-pointer.
 *  (b) The back-pointer was never stale at all.  The node ABOVE it was
 *      itself freed and reallocated under the link that reached it.
 * The FORWARD edge tells the two apart.  This node's own (parent, PSO) pair
 * derives a slot.  That slot must hold this very node.  The DEEPEST level
 * whose slot does NOT hold it is where the structure first disagrees with
 * itself.  The level below that names the op to look at.
 */
__attribute__((noinline, cold, unused))
static void ft_upwalk_parent_violation(const struct cds_ft *ft,
		struct ft_ord_cell *cell, struct cds_ft_inode_flag *from,
		struct cds_ft_inode_flag *bad, unsigned int level,
		const struct ft_upwalk_hist *hist)
{
	fprintf(stderr, "FT_UPWALK_VIOLATION: illegal parent %p at level %u\n",
		(void *) bad, level);
	fprintf(stderr, "  ft=%p cell=%p cell->node=%p cell->parent=%p\n",
		(const void *) ft, (void *) cell,
		cell ? (void *) cell->node : NULL,
		cell ? (void *) cell->parent : NULL);
	if (cell) {
		struct ft_meta_core *cm = ft_cell_core(cell);

		fprintf(stderr, "  cell core=%p state=0x%lx\n",
			(void *) cm, (unsigned long) ft_core_state_load(cm));
	}
	if (from) {
		struct cds_ft_metadata *fm = ft_flag_to_metadata(ft, from);

		fprintf(stderr, "  from=%p meta=%p parent_word=%p external_nodes=%p state=0x%lx\n",
			(void *) from, (void *) fm, (void *) fm->parent_word,
			(void *) fm->external_nodes,
			(unsigned long) ft_meta_state_load(fm));
		fprintf(stderr, "  from rcu_head words: %p %p\n",
			((void **) fm)[-2], ((void **) fm)[-1]);
	}
	fprintf(stderr, "  bad rcu_head words: %p %p\n",
		((void **) bad)[0], ((void **) bad)[1]);
	if (hist) {
		unsigned int i, n = level < FT_UPWALK_HIST ?
			level : FT_UPWALK_HIST;

		/*
		 * DIFFERS is flagged on the RAW words, deliberately.
		 * Resolving a skip form here would dereference a slot that
		 * is already suspect.  A fault there could lose the whole
		 * dump.  A slot holding the SKIP form of the same node
		 * differs raw-wise.  So decode any flag offline before
		 * calling the slot stale.  Both words are printed for
		 * exactly that.
		 */
		fprintf(stderr, "  climb (deepest first), TOMB = state bit 1,\n"
			"  DIFFERS = the slot my own (parent, PSO) pair derives does not hold me (raw):\n");
		for (i = 0; i < n; i++)
			fprintf(stderr, "    L%u nf=%p state=0x%lx%s rcu_func=%p praw=%p slot=%p *slot=%p%s\n",
				i, (void *) hist[i].nf,
				(unsigned long) hist[i].state,
				(hist[i].state & FT_STATE_TOMBSTONE) ?
					" TOMB" : " live",
				hist[i].rcu_func,
				(void *) hist[i].parent_raw,
				(void *) hist[i].slot,
				(void *) hist[i].slot_val,
				(hist[i].slot && hist[i].slot_val != hist[i].nf) ?
					"  <== DIFFERS" : "");
	}
	fflush(stderr);
	abort();
}
# define ft_upwalk_check_parent(ft, cell, from, bad, level, hist)	\
	do {								\
		if (caa_unlikely((bad) && ft_node_external(bad)))	\
			ft_upwalk_parent_violation((ft), (cell), (from),	\
					(bad), (level), (hist));	\
	} while (0)
#else
# define ft_upwalk_check_parent(ft, cell, from, bad, level, hist)	\
	do {								\
		(void) (cell); (void) (from); (void) (level);		\
		(void) (hist);						\
		assert(!(bad) || !ft_node_external(bad));		\
	} while (0)
#endif

#if defined(DEBUG_RCU) || defined(CONFIG_RCU_DEBUG)
/*
 * Test hook (_cds_ft_debug_upwalk_step_set_hook): called in every key
 * up-walk at each node above the head, before the walk reads the node's
 * parent word.  @node is the node's flag pointer.  A test uses it to
 * commit moves in the middle of one up-walk.  Those moves can up-walk
 * too, and call the hook again.  NULL: no hook.
 */
static void (*ft_upwalk_step_hook)(struct cds_ft *ft, const void *node);
#endif

/*
 * Rebuild the ORDINAL key for a cell head @cell by walking UP the parent
 * chain.  Each level's branch byte is recovered structurally:
 *   - external head: its last byte = the head's cell-metadata incoming_byte
 *     (unless its parent is a compressed node, whose key_bytes already span
 *     through the head's position).
 *   - internal node: metadata->incoming_byte (skip the root, which has none).
 *   - compressed node: its key_bytes[] span PLUS metadata->incoming_byte (the
 *     slot byte under which it hangs in its parent -- separate from key_bytes).
 * Fill @out from the END (the caller sizes it to @max_len bytes) and return
 * the key length.  The key occupies @out[@max_len - length .. @max_len).
 * Return 0 when @cell is NULL or when the key does not fit in @max_len bytes.
 *
 * This is the structural key source for the ordered-list walk.  It needs NO
 * speculative_key_offset (in-leaf key) and NO parent-bitmap inversion.  It
 * makes the ordered list usable on an EAGER / no-leaf-key trie.  Valid only
 * while the RCU lock that produced @cell is held continuously.
 */
static inline_lookup
size_t ft_rebuild_key_upwalk_ext(const struct cds_ft *ft,
		struct ft_ord_cell *cell, uint8_t *out, size_t max_len,
		bool *underflow)
{
	struct cds_ft_inode_flag *nf;
	struct cds_ft_inode_flag *from = NULL;	/* whose parent_word gave @nf */
	unsigned int level = 0;
	bool is_prefix;
#ifdef FT_DEBUG_PARENT_VIOLATION
	struct ft_upwalk_hist hist[FT_UPWALK_HIST];
	struct ft_upwalk_hist *histp = hist;
#else
	struct ft_upwalk_hist *histp = NULL;
#endif
	size_t pos = max_len;	/* fill DEEPEST-byte-first leftward from the end */

	(void) ft;
	if (!cell)
		return 0;

	/*
	 * Resolve a cds_ft_merge / graft_swap flip proxy on every parent load.
	 * A concurrent bulk op re-parents nodes via a type-7 proxy.  The proxy
	 * is installed BEFORE the op's drain.  Without the resolve, an up-walk
	 * running under the reader's RCU lock would dereference the proxy as a
	 * node.  The resolve gives the view-appropriate (old-or-merged) parent,
	 * consistent across the walk.
	 */
	/*
	 * Launder the head's parent through ft_parent_node() exactly as the climb
	 * below does.  A parent word at a ROOT POSITION names the owning TRIE,
	 * not a node.  It must never be walked as a node.  ft_parent_node()
	 * turns that stamp into NULL, and the root-position arm below already
	 * handles NULL.  Every other parent reader in the tree goes through it:
	 * ft-verify, ft-compact, ft-insert and this function's own climb.  This
	 * load was the only one that did not.
	 *
	 * The laundering is an identity TODAY.  The walk deliberately does not
	 * rely on that.  It is an identity for two reasons:
	 *  - A head always hangs under a node.  Even a lone nil key is held by
	 *    a childless-internal wrapper AT the root.  So @cell->parent is an
	 *    internal or compressed flag, whose low nibble is never 0.
	 *  - No writer stamps a cell.  Every ft_trie_parent() store targets a
	 *    metadata @parent_word.
	 * Measured: ZERO root-position cells in 215 M up-walks across both
	 * spacings and ft_unit.
	 *
	 * The walk is written this way so that it stays correct if cells ever
	 * adopt the owner stamp that the metadata parent words already carry.
	 * It would otherwise silently dereference a struct cds_ft as a node.
	 */
	/*
	 * ACQUIRE, not rcu_dereference: the head's incoming_byte below is
	 * read from @cell, not through this pointer.  Its writer stores the
	 * byte before it publishes the parent (ft_set_parent_at), so only an
	 * acquire here orders the byte read after this load.
	 *
	 * The acquires also order the two walks of ft_iter_upwalk_key_twice.
	 * Each parent-word load of the second walk comes after every
	 * parent-word load of the first.  Do not relax them: the two walks
	 * could then overlap, and their agreement would prove nothing.
	 */
	nf = ft_parent_node(ft_load_acquire_resolved(cell->parent));
	/*
	 * A PREFIX head's parent word says so on the word itself, with
	 * FT_PARENT_PREFIX_HEAD.  The flag was set when the head was installed
	 * at the holder's external_nodes.  Every re-home since has carried it.
	 * It is the head-shape answer.  It stays right on a DEAD head, whose
	 * holder no longer names it: the node the word names is unchanged.
	 */
	is_prefix = ft_parent_prefix_head(nf);
	nf = ft_parent_prefix_strip(nf);
	/*
	 * A parent link names an INTERNAL or COMPRESSED node, never an external
	 * one.  ft_get_parent_rcu asserts the same invariant on its own load.
	 * It is asserted here too: this walk is the other consumer of a parent
	 * word, and it had no check at all.
	 *
	 * It is not a formality.  A metadata slot returned to its range freelist
	 * has @free_list_next written over @parent_word.  They are the same
	 * bytes; see the layout note on struct cds_ft_metadata.  A freelist
	 * link is >= 8-byte aligned, so ft_node_external() ACCEPTS it.
	 *
	 * Without this check, the walk carries that link into
	 * ft_flag_to_metadata below.  It dies two frames later inside
	 * cds_ft_item_to_metadata, on an address in the metadata region.
	 * Nothing left on the stack names the stale reference.  Trap it at the
	 * LOAD instead, where @cell and the walk are still in the frame.
	 */
	ft_upwalk_check_parent(ft, cell, NULL, nf, 0, histp);

	/*
	 * Fill the buffer FROM THE END.  Write the deepest (leaf-edge) byte at
	 * out[max_len-1] and grow leftward.  The key ends up in correct order
	 * in out[pos .. max_len), with NO reversal.
	 *
	 * The length is DERIVED from the walk: pos drops by the number of bytes
	 * the walk contributes.  No key_len is needed, so variable-length keys
	 * with no in-leaf length work.
	 *
	 * A compressed span lands as one contiguous forward memcpy: its
	 * key_bytes are already in key order.  On underflow past out[0], fail:
	 * return 0, and set @*underflow when it is given.  An empty key also
	 * returns 0, but leaves @*underflow alone.  The key STARTS at
	 * out[max_len - returned]; the caller keeps that offset.
	 *
	 * Head's last byte:
	 *  - The head hangs off an internal node: it sits in a slot.  The slot
	 *    byte is the head's cell-metadata incoming_byte.
	 *  - The head's parent is a compressed node: the head is that node's
	 *    child and carries no separate edge byte.  The compressed key_bytes
	 *    run through the head's position.
	 */
	if (!nf) {
		/*
		 * Head AT A ROOT POSITION: @cell->parent was NULL, or a trie
		 * stamp that the load above resolved to NULL.  Its byte stands
		 * alone.  Unobserved in practice (see the load's measurement).
		 * The arm is kept, not removed: a stamped cell would land here.
		 */
		struct ft_meta_core *hmeta = ft_cell_core(cell);

		if (pos == 0)
			goto underflow;
		out[--pos] = ft_core_incoming_byte(hmeta);
	} else if (!ft_node_compressed(ft_resolve_skip_compressed(ft, nf))) {
		/*
		 * Parent is an internal (slot-array) node.  Write the head's edge
		 * byte ONLY when the head hangs off a SLOT.  A PREFIX key sits at the
		 * parent's external_nodes: the key ENDS at the parent.  Its
		 * last byte IS the parent's own incoming edge, which is written
		 * when the parent is processed below.  It must not be counted
		 * twice here.  Fixed-length tries have no prefix keys, so this
		 * is always a slot head there.
		 *
		 * ★ ONE WORD ANSWERS IT, and it is the word already loaded above.
		 * The head's back edge carries its own shape
		 * (FT_PARENT_PREFIX_HEAD).  The parent it names and the shape
		 * it has come from a SINGLE load, so they cannot disagree.
		 * This replaces two inferences.  Both were two-word reads, and
		 * both were measurably wrong:
		 *
		 *  - "not the parent's external_nodes" is NOT "hangs off a slot".  A
		 *    parked reader legitimately holds the cell of a head whose key a
		 *    concurrent remove has already taken out.  The remove that
		 *    makes the key of a PREFIX head disappear is an IN-PLACE
		 *    clear of the holder's external_nodes.  The holder stays.
		 *    Its external_nodes reads NULL, or a re-inserted head of
		 *    the same key.  The inference then turns the dead prefix
		 *    head into a slot head and appends its own last byte a
		 *    second time.
		 *    MEASURED with a key->node oracle over {Bdd,Bds,Bs} while
		 *    "Bd" is churned.  About 1.5 M keys per 8 s run spelled
		 *    "Bdd" on the "Bd" node.  100% came from a node whose
		 *    removal had started.  The parent's slot for that byte held
		 *    a DIFFERENT node.  This is a legal key on the wrong node,
		 *    which a universe check cannot see.
		 *  - "is the head in the parent's slot for its byte" tears the same
		 *    way.  A glue commit wraps a slot head "m" under a fresh
		 *    internal node as its prefix head
		 *    (inv_merge_rerooted_nosplit_branch).  That leaves a LIVE
		 *    head "in neither place", 39/39.
		 *
		 * ☠ AND A RE-READ OF THIS WORD IS NOT A REPAIR, it is a second
		 * straddle.  A re-read used to back the holder query.  It took
		 * the SHAPE from a later load, while the climb below kept the
		 * PARENT from the earlier one.  Now the shape lives on the
		 * word.  A re-home committed between the two loads then hands
		 * back "prefix head" for a parent that is no longer the one
		 * being walked.  The key comes out a byte short
		 * (inv_merge_rerooted_glue_no_escape, len-0 keys).  Read it
		 * ONCE.
		 */
		if (!is_prefix) {
			struct ft_meta_core *hmeta = ft_cell_core(cell);

			if (pos == 0)
				goto underflow;
			out[--pos] = ft_core_incoming_byte(hmeta);
		}
	}
	/* else parent compressed: the head byte is covered by its key_bytes. */

	while (nf) {
		struct cds_ft_inode_flag *rnf;
		struct cds_ft_metadata *meta;

		/* Same invariant, re-checked per level: see the load above. */
		ft_upwalk_check_parent(ft, cell, from, nf, level, histp);
#if defined(DEBUG_RCU) || defined(CONFIG_RCU_DEBUG)
		if (caa_unlikely(ft_upwalk_step_hook != NULL))
			ft_upwalk_step_hook((struct cds_ft *) ft, nf);
#endif
		rnf = ft_resolve_skip_compressed(ft, nf);
		meta = ft_flag_to_metadata(ft, nf);
#ifdef FT_DEBUG_PARENT_VIOLATION
		if (level < FT_UPWALK_HIST) {
			struct cds_ft_inode_flag *praw = meta->parent_word;
			struct cds_ft_inode_flag *pnode = ft_parent_node(praw);

			hist[level].nf = nf;
			hist[level].state = ft_meta_state_load(meta);
			/* rcu_head sits immediately BEFORE the metadata. */
			hist[level].rcu_func = ((void **) meta)[-1];
			hist[level].parent_raw = praw;
			hist[level].slot = NULL;
			hist[level].slot_val = NULL;
			/*
			 * The forward edge, for the back-edge comparison in the
			 * dump.  Resolved only while the parent word still names
			 * a node OR a root position (whose slot is &ft->root).
			 * A freelist link is 8-mod-16.  It clears neither
			 * ft_parent_is_trie's alignment nor ft_node_external's
			 * tag.  The slot address would be computed off junk.
			 */
			if (!pnode || !ft_node_external(pnode)) {
				hist[level].slot = ft_get_parent_slot(meta,
						(struct cds_ft *) ft);
				if (hist[level].slot)
					hist[level].slot_val =
						*hist[level].slot;
			}
		}
#endif

		if (ft_node_compressed(rnf)) {
			const struct cds_ft_compressed_node *cn =
				(const struct cds_ft_compressed_node *)
				ft_node_ptr(rnf);
			unsigned int len = cn->len;

			/*
			 * Compressed span in key order (key_bytes[0..len)).
			 * It sits immediately to the LEFT of what we've written
			 * so far.  A single forward memcpy places it correctly.
			 */
			if (pos < len)
				goto underflow;
			pos -= len;
			memcpy(&out[pos], cn->key_bytes, len);
		}
		/*
		 * This node's incoming edge byte (the slot byte in its parent).
		 * Read meta->parent_word ONCE (resolving a concurrent bulk op's
		 * flip proxy).  Use it for both the compressed-parent test and
		 * the advance.
		 *
		 * The byte is contributed only when the PARENT is an internal
		 * (slot-array) node.  A compressed parent's last key_byte
		 * already IS this edge, and it is counted when that parent is
		 * processed.  So skip it here.  This mirrors the head's skip
		 * when its parent is compressed.  The root has no parent and
		 * contributes none.
		 */
		{
			/*
			 * ACQUIRE: see the head's parent load above.  It
			 * orders the incoming byte, and the two walks of
			 * ft_iter_upwalk_key_twice.
			 */
			struct cds_ft_inode_flag *parent =
				ft_parent_node(ft_load_acquire_resolved(
						meta->parent_word));

			if (parent && !ft_node_compressed(
					ft_resolve_skip_compressed(ft, parent))) {
				if (pos == 0)
					goto underflow;
				out[--pos] = ft_meta_incoming_byte(meta);
			}
			from = nf;	/* whose parent_word produced the next @nf */
			nf = parent;
			level++;
		}
	}

	/* Key now occupies out[pos .. max_len) in key order; length = max_len - pos. */
	return max_len - pos;
underflow:
	if (underflow)
		*underflow = true;
	return 0;
}

static inline_lookup
size_t ft_rebuild_key_upwalk(const struct cds_ft *ft, struct ft_ord_cell *cell,
		uint8_t *out, size_t max_len)
{
	return ft_rebuild_key_upwalk_ext(ft, cell, out, max_len, NULL);
}

/*
 * Return false if @iter has a LAZY key length but no position.  A LAZY
 * length is read later from the position.  Without one, it has no
 * source, and an up-walk would spell an empty key.  Every op ends with
 * this true, a miss included: iter_auto_invalidate_cache checks it in
 * debug builds.
 */
static inline
bool ft_iter_lazy_len_ok(const struct cds_ft_iter *iter)
{
	return iter->key_len != FT_ITER_KEY_LEN_LAZY ||
		(iter->cache_valid && iter->node);
}

/*
 * One-shot structural materialization for a VARIABLE-length EAGER ordered-list
 * iterator (no in-leaf key, no key_len_offset).  The parent up-walk derives
 * BOTH the key bytes (into iter_key) AND the length in a SINGLE walk.
 *
 * Cache the length in iter->key_len, which clears the LAZY sentinel.  A later
 * read_key / resolve_key_len in the same step then reuses it and does not
 * walk again.  Return the length (0 on a NIL key / overflow / missing cell).
 */
static inline_lookup
size_t ft_iter_upwalk_into_buf(struct cds_ft_iter *iter)
{
	size_t max_len = iter->ft->group->max_key_len;
	struct ft_ord_cell *cell = ft_ord_cell_cursor(iter);
	size_t n = 0;

	/*
	 * A LAZY length is set only by a landing on a cell, which keeps
	 * that cell.  So no cell here means a LAZY length was left on an
	 * iterator which lost its position.  The walk below would then
	 * return the empty key, as if it succeeded.
	 */
	urcu_assert_debug(cell || iter->key_len != FT_ITER_KEY_LEN_LAZY);
	if (cell)
		n = ft_rebuild_key_upwalk(iter->ft, cell, iter_key(iter), max_len);
	iter->key_len = n;
	iter->key_off = max_len - n;	/* key lives at iter_key[key_off ..) */
	iter->path_len = n + 1;
	return n;
}

/*
 * Return true when ft_iter_read_key() spells @iter's key with an up-walk.
 * It does so when the key is in the structure only.  That is a cell
 * position of an ordered-list group (iter->node is not NULL), with no key
 * in the leaf and none in iter_key:
 *  - A fixed-length group: @ord_cell_node equals iter->node.  Only a cell
 *    landing (ft_ord_cell_iter_land) sets it so, and it leaves the key out
 *    of iter_key.  A descent writes the key of its result into iter_key.
 *  - A variable-length group: the length is LAZY.  It stays LAZY until a
 *    walk fills iter_key.
 * Otherwise iter_key already holds the key.  A new walk could then spell
 * a later key, from a move which committed after that key was read.
 *
 * The fixed-length test must match only a landing of the current op.  A
 * descent which ends on the node of an earlier landing must not look like
 * a landing.  So each descent clears @ord_cell_node when it sets
 * iter->node: the point descent, ft_ineq_descend and the rank passes.
 * The ops after which the caller may leave its read-side section clear it
 * too: see struct cds_ft_iter.
 *
 * During a move, an op can start with @ord_cell_node set.  This happens
 * when an earlier op of the same read-side section ended before the gate
 * rose.  This is safe: the gate waits a grace period for that section
 * before any move commits.  See ft_iter_spell_key_coherent.
 */
static inline_lookup
bool ft_iter_key_from_upwalk(const struct cds_ft_iter *iter)
{
	const struct cds_ft_group *group = iter->ft->group;

	return group->ordered_list_set &&
		!iter->ft->speculative_key_offset_active &&
		iter->cache_valid && iter->node &&
		(group->key_len != CDS_FT_LEN_VARIABLE ?
		 iter->ord_cell_node == iter->node :
		 iter->key_len == FT_ITER_KEY_LEN_LAZY);
}

static inline_lookup
const uint8_t *ft_iter_read_key(const struct cds_ft_iter *iter)
{
	const struct cds_ft_group *group = iter->ft->group;

	if (ft_iter_key_referenced(iter))
		return (const uint8_t *) ft_node_off(iter->node,
				group->speculative_key_offset);
	/*
	 * EAGER ordered-list walk (no in-leaf key): rematerialize the current
	 * key STRUCTURALLY via the parent up-walk into iter_key.
	 *
	 * This is reached only when a key consumer asks for the key.  A
	 * keyless/count walk never calls this, so the O(depth) walk is paid
	 * strictly on demand.
	 *
	 * The walk recovers ORDINAL bytes from the trie structure.  That is
	 * what iter_key holds for ANY key map (consumers remap via
	 * ft_ordinals_to_key), so there is no identity requirement.
	 *
	 *  - FIXED-length: walk into the buffer, after a cell landing only
	 *    (ft_iter_key_from_upwalk).  The length is group->key_len.
	 *  - VARIABLE-length: derive the length from the SAME walk.
	 *    ft_iter_upwalk_into_buf caches it.  The LAZY sentinel coordinates
	 *    this with ft_iter_resolve_key_len, so one walk serves both.
	 */
	if (ft_iter_key_from_upwalk(iter)) {
		if (group->key_len == CDS_FT_LEN_VARIABLE) {
			/*
			 * The up-walk fills the key at the buffer TAIL and records
			 * iter->key_off.  See above for the LAZY sentinel.
			 */
			ft_iter_upwalk_into_buf((struct cds_ft_iter *) iter);
			return iter_key(iter) + iter->key_off;
		} else {
			struct ft_ord_cell *cell = ft_ord_cell_cursor(iter);
			size_t max_len = group->max_key_len;
			size_t n;

			if (cell && (n = ft_rebuild_key_upwalk(iter->ft, cell,
					iter_key(iter), max_len)) != 0) {
				((struct cds_ft_iter *) iter)->key_off =
					max_len - n;
				return iter_key(iter) + (max_len - n);
			}
		}
	}
	return iter_key(iter) + iter->key_off;
}

/*
 * Resolve (and cache) the iterator's current-position key length.
 *
 * For a deferred-length cell position, read the length once and cache it
 * into iter->key_len (and path_len).  The length comes from the leaf, or from
 * the parent up-walk (see below).  Otherwise return iter->key_len unchanged.
 * That is a no-op for fixed-length, non-identity, descent and non-cell
 * positions.
 *
 * EVERY reader of the current-position length must call this before reading
 * iter->key_len:
 *  - cds_ft_iter_get_key;
 *  - cds_ft_remove*;
 *  - the skip rebuilds;
 *  - bind;
 *  - the max-key-len scan.
 *
 * The LAZY sentinel is only ever set with cache_valid && node, so the leaf
 * read is safe.
 */
static inline_lookup
size_t ft_iter_resolve_key_len(struct cds_ft_iter *iter)
{
	if (caa_unlikely(iter->key_len == FT_ITER_KEY_LEN_LAZY)) {
		/*
		 * VARIABLE-length EAGER ordered-list (no in-leaf KEY at
		 * speculative_key_offset).  The key source is the iter buffer.
		 * Clearing the LAZY sentinel doubles as "buffer filled" for
		 * ft_iter_read_key.  So the length MUST come from the parent
		 * up-walk: the same walk fills iter_key (+ key_off) and derives
		 * the length.  This holds even when an in-leaf LENGTH
		 * (key_len_offset) is configured.
		 *
		 * Only a leaf-referenced key (in-leaf key present) may take the
		 * leaf-length shortcut: its key reads never touch the buffer.
		 */
		if (!iter->ft->group->key_len_offset_set ||
				!iter->ft->speculative_key_offset_active) {
			ft_iter_upwalk_into_buf(iter);
			return iter->key_len;
		}
		iter->key_len = ft_leaf_stored_key_len(iter->ft->group,
			iter->node);
		iter->path_len = iter->key_len + 1;
	}
	return iter->key_len;
}

/*
 * Derive the CURRENT position's key from the structure, twice.  Accept it only
 * if both walks agree.  The acquires of ft_rebuild_key_upwalk_ext order the
 * second walk after the first.  On success @out[0 .. *@out_len) holds the
 * key, moved to the front.  @torn separates "the walks disagreed"
 * (re-derive) from "no cell to walk from".
 *
 * A walk which underflows counts as torn.  A walk which returns 0 without
 * an underflow spelled the empty key, a key of length 0.
 *
 * The check compares the key bytes, not the nodes the walks visit.  So it
 * does not prove that no move committed during a walk.  Two walks can each
 * be torn by a different move, and still return the same wrong key.  This
 * is safe because no caller walks while a move can commit: see
 * ft_iter_spell_key_coherent.
 *
 * Each walk relies on one fact: the incoming byte of a node which readers
 * reach never changes (ft_meta_incoming_byte_place).
 *
 * On failure @out holds the bytes of the second walk.  The caller must
 * overwrite or restore them: ft_iter_spell_key_coherent walks again, and
 * ft_ineq_in_tries restores the state it saved.
 */
static inline_lookup
bool ft_iter_upwalk_key_twice(struct cds_ft *ft, struct cds_ft_iter *iter,
		uint8_t *out, size_t *out_len, bool *torn)
{
	size_t max_len = ft->group->max_key_len;
	uint8_t first_pass[FT_MAX_KEY_LEN];
	struct ft_ord_cell *cell;
	bool uf1 = false, uf2 = false;
	size_t n1, n2;

	*torn = false;
	/*
	 * Cell-sourced: the up-walk starts at the head's cell.  A list-off
	 * trie does not need it.  Its iter_key is never by reference (see
	 * ft_iter_key_referenced).  So the previous descent already wrote
	 * the search key there as a VALUE, and that value is the carried
	 * key.
	 */
	if (!ft->cell_links)
		return false;
	cell = ft_ord_cell_cursor(iter);
	if (!cell)
		return false;
	n1 = ft_rebuild_key_upwalk_ext(ft, cell, first_pass, max_len, &uf1);
	cell = ft_ord_cell_cursor(iter);
	/*
	 * A missing cell for the second walk counts as torn.  A walk from
	 * no cell returns 0 without an underflow, as for the empty key.  So
	 * after an empty first key, it would count as agreement.
	 */
	if (caa_unlikely(!cell)) {
		*torn = true;
		return false;
	}
	n2 = ft_rebuild_key_upwalk_ext(ft, cell, out, max_len, &uf2);
	/*
	 * With no move during the walks, both walks underflow only on a
	 * key too long for the group.  That is a state of the trie, not a
	 * race.  The caller would retry forever (see
	 * ft_iter_spell_key_coherent).
	 */
	urcu_assert_debug(!(uf1 && uf2));
	if (uf1 || uf2 || n1 != n2 || memcmp(first_pass + (max_len - n1),
			out + (max_len - n2), n1) != 0) {
		*torn = true;
		return false;
	}
	memmove(out, out + (max_len - n2), n2);
	*out_len = n2;
	return true;
}

/*
 * Spell the key of @iter's cell position into the front of iter_key, with
 * two up-walks which must agree (ft_iter_upwalk_key_twice).  The caller
 * runs this while the move gate is up.
 *
 * One up-walk reads one parent word per level.  A move which commits
 * between two reads makes the walk join bytes from before and after it:
 * a key the position never had.  The step would then start from that key, and
 * no check of the step itself would see it.
 *
 * Today no move commits during the walks.  A cell position exists while
 * the gate is up only in these cases:
 *  - The position was kept by an op which ended before the gate rose, in
 *    the same read-side section.  The gate waits a grace period for that
 *    section before any move commits.  Each op ends in
 *    iter_auto_invalidate_cache, which drops the position while the gate
 *    is up.  So no later position is kept.
 *  - An op in the same section lands on a cell from such a position.
 *    No other op lands on a cell while the gate is up:
 *    cds_ft_lookup_first and _last skip the O(1) endpoint
 *    (ft_ord_endpoint_moving), and ft_ineq_in_tries descends from the key.
 * An always-coherent trie keeps no position: its gate is always up.
 *
 * Two rules keep this true:
 *  - Every public iterator op which changes the position must end in
 *    iter_auto_invalidate_cache, as the first case above says.  On an
 *    always-coherent trie, nothing else drops the position.  A new op
 *    without it breaks the argument above.
 *  - A QSBR thread must not keep a cached position across its own call to
 *    a bulk op, as across any other quiescent state.  The bulk op waits
 *    for the grace period of the gate, and that wait is a quiescent state
 *    of the calling thread.  So the grace period does not wait for the
 *    caller's own section.  The gate aborts a bulk op called inside a
 *    read-side section, but it cannot see a QSBR read-side section.
 *
 * So the second walk is a guard for a future caller which walks during a
 * move.  That caller needs more: check the move count around the
 * walks (see THE MOVE COUNT).  These cases already count as torn:
 *  - the two walks give lengths which differ;
 *  - a walk underflows;
 *  - in a fixed-length group, the key has another length.
 * The loop retries while the move window stays the same.  Once the window
 * ends, one walk is coherent (ft_move_window).
 *
 * The last two cases are not races.  They are states of the trie: a key
 * too long for the group, or a key of the wrong length.  Both walks see
 * them, and so does every retry.  A torn result leaves the loop only
 * when the move window changes:
 *  - On an always-coherent trie, the window is always 1.  The loop would
 *    spin forever.
 *  - On a gated trie, the loop ends when the mover lowers the gate.  If
 *    the mover waits for a grace period before that, it waits for this
 *    reader.  Reader and mover would wait for each other forever.
 * ft_ineq_in_tries() does not look at the window.  With such a key, it
 * would spin forever on both kinds of trie.
 * Today a valid trie has neither state.  Insert refuses a key longer than
 * the group allows.  Rekey refuses a move whose keys would grow too long,
 * and any change of length in a fixed-length group.  Merge refuses
 * prefixes of different lengths in a fixed-length group.  Debug builds
 * check it: two walks which agree must not give one of these keys
 * (ft_iter_upwalk_key_twice and below).
 *
 * Return false in these cases.  The caller then takes the one-walk path.
 *  - There is no cell position to spell.
 *  - The window has ended, and the one walk returns 0: an underflow, or
 *    the empty key.
 *
 * Once the window has ended, in a fixed-length group, the one walk must
 * give a key of the group's length.  A valid trie has no other key, and
 * debug builds check it.  A release build keeps such a key with its own
 * length, and returns true.  The op then refuses the length.  The
 * one-walk path is not safe with it: it would copy the group's length
 * from a shorter key, and read past the end of iter_key.
 */
static __attribute__((noinline, cold))
bool ft_iter_spell_key_coherent(struct cds_ft *ft, struct cds_ft_iter *iter)
{
	size_t max_len = ft->group->max_key_len;
	unsigned long window, cur;
	struct ft_ord_cell *cell;
	bool torn;
	size_t n;

	window = ft_move_window(ft);
	for (;;) {
		if (ft_iter_upwalk_key_twice(ft, iter, iter_key(iter), &n,
				&torn)) {
			/* A fixed-length group: see ft_ineq_pin_search_key. */
			if (ft->group->key_len == CDS_FT_LEN_VARIABLE ||
					n == ft->group->key_len)
				break;
			/* The walks agreed: a state, see above. */
			urcu_assert_debug(0);
			torn = true;
		}
		if (!torn)
			return false;
		cur = ft_move_window(ft);
		if (!cur || cur != window) {
			cell = ft_ord_cell_cursor(iter);
			n = ft_rebuild_key_upwalk(ft, cell, iter_key(iter),
					max_len);
			if (!n)
				return false;
			memmove(iter_key(iter), iter_key(iter) + (max_len - n),
				n);
			break;
		}
	}
	/* A fixed-length group: see the end of the comment above. */
	urcu_assert_debug(ft->group->key_len == CDS_FT_LEN_VARIABLE ||
			n == ft->group->key_len);
	iter->key_off = 0;
	iter->key_len = n;
	iter->path_len = n + 1;
	return true;
}

/*
 * Copy a live leaf-referenced key into iter_key so it survives the position
 * being detached (UNCACHED auto-invalidate, bind, any cache_valid clear).
 * This is a no-op self-copy when the key is already a value there.  Bytes
 * are ordinal (ft_iter_key_referenced requires an identity map).
 *
 * On a trie with rekey, while a move can be in flight, the key of a cell
 * position comes from an up-walk.  Spell it with two up-walks which must
 * agree (ft_iter_spell_key_coherent).
 *
 * Resolve the length first.  A deferred-length position then materializes
 * both the key and the length before its node is dropped.
 */
static inline_lookup
void ft_iter_materialize_key(struct cds_ft_iter *iter)
{
	size_t klen;
	const uint8_t *cur;

	if (caa_unlikely(iter->ft->rekey_coherence) &&
			ft_iter_key_from_upwalk(iter) &&
			ft_move_active(iter->ft) &&
			ft_iter_spell_key_coherent(iter->ft, iter))
		return;
	klen = ft_iter_resolve_key_len(iter);
	cur = ft_iter_read_key(iter);

	/*
	 * Pin the current key at the FRONT of iter_key (key_off = 0).
	 *
	 * The hot cell-walk read keeps the up-walk key at the buffer TAIL (no
	 * move).  But materialize is the bind / UNCACHED path: the next
	 * operation re-descends from the saved key.  The relational descent
	 * reads its search key from iter_key and writes its result into the
	 * SAME buffer.  That is only safe when the key starts at offset 0
	 * (result == search before divergence).
	 *
	 * Use memmove because @cur may overlap iter_key.  @cur is the up-walk
	 * tail or a leaf reference.
	 */
	if (cur != iter_key(iter)) {
		if (caa_likely(klen != FT_KEY_LEN_INVALID))
			memmove(iter_key(iter), cur, klen);
		iter->key_off = 0;
	}
}

/*
 * Bring the current key to the front of iter_key.  The lookups by the current
 * key (cds_ft_lookup, _partial and _longest_match) read it there.  The
 * scoped lookups read the prefix there too.  Two things leave the key
 * elsewhere.
 *  - A step of the ordered list (ft_ord_cell_iter_land) leaves the key, and on
 *    a variable-length group its length, in the node it landed on.
 *  - An up-walk which reads the key leaves it at the end of the buffer
 *    (@key_off).
 *
 * Copy from the node only while the cached position is valid.  After
 * cds_ft_iter_bind_key(), or on an UNCACHED iterator, the buffer already
 * holds the key.  The node may then be freed, because the caller may have
 * left its read-side section.
 *
 * Forget the cell, since the buffer now holds the key.
 *
 * This is the cold part.  Call it through ft_iter_current_key_to_front(),
 * or through ft_lookup_from_moved_key() on a lookup path: they keep the
 * test for a key already at the front inline.
 */
static __attribute__((noinline, cold))
void ft_iter_current_key_to_front_slow(struct cds_ft_iter *iter)
{
	if (iter->cache_valid && iter->node &&
			iter->ord_cell_node == iter->node) {
		ft_iter_materialize_key(iter);
	} else if (iter->key_off &&
			iter->key_len <= iter->ft->group->max_key_len -
				iter->key_off) {
		memmove(iter_key(iter), iter_key(iter) + iter->key_off,
			iter->key_len);
		iter->key_off = 0;
	}
	iter->ord_cell = NULL;
	iter->ord_cell_node = NULL;
	urcu_assert_debug(iter->key_len != FT_ITER_KEY_LEN_LAZY);
}

/* Return true if the current key of @iter is at the front of iter_key. */
static inline_lookup
bool ft_iter_current_key_at_front(const struct cds_ft_iter *iter)
{
	return caa_likely(!iter->ord_cell_node && !iter->key_off);
}

static inline_lookup
void ft_iter_current_key_to_front(struct cds_ft_iter *iter)
{
	if (!ft_iter_current_key_at_front(iter))
		ft_iter_current_key_to_front_slow(iter);
}

/*
 * Bring the current key of @iter to the front of iter_key, then look it up
 * with @fn.  The lookups by the current key call this when the key is
 * elsewhere.
 *
 * This is out of line so that cds_ft_lookup(), cds_ft_lookup_partial() and
 * cds_ft_lookup_longest_match() stay a test and a tail call.  A call in
 * their body would make them set up a stack frame on each lookup.
 */
static __attribute__((noinline, cold))
enum cds_ft_status ft_lookup_from_moved_key(struct cds_ft *ft,
		struct cds_ft_iter *iter, cds_ft_lookup_iter_fn fn)
{
	ft_iter_current_key_to_front_slow(iter);
	return fn(ft, iter);
}

/*
 * Land an ordinal-cell walk result on @iter: materialize the head's key from
 * its leaf and cache the cell as the walk cursor.  @cell == NULL reports
 * NOT_FOUND (end of list).  Shared by the cell fast path and the O(1)
 * lookup_first / lookup_last endpoints.  Returns iter->status.
 */
static inline_lookup
enum cds_ft_status ft_ord_cell_iter_land(struct cds_ft *ft,
		struct cds_ft_iter *iter, struct ft_ord_cell *cell)
{
	struct cds_ft_node *node;
	size_t rlen;

	if (!cell) {
		iter->node = NULL;
		iter->ord_cell = NULL;
		iter->ord_cell_node = NULL;
		iter->cache_valid = false;
		/*
		 * An unresolved length means that the key is still in the node
		 * of the old position, which this landing forgets.  Make the
		 * current key empty.  Only cds_ft_lookup_first and _last get
		 * here with such a length, on an empty list: a step saves its
		 * key before it lands.
		 */
		if (iter->key_len == FT_ITER_KEY_LEN_LAZY) {
			iter->key_len = 0;
			iter->key_off = 0;
		}
		iter_debug_path_update(iter);
		iter->status = CDS_FT_STATUS_NOT_FOUND;
		return iter->status;
	}
	node = ft_load_resolved(cell->node);
	iter->node = node;
	iter->ord_cell = cell;
	iter->ord_cell_node = node;
	iter->cache_valid = true;
	/*
	 * A cell landing does not spell the key.  Even if it lands on the
	 * node a coherent step confirmed, iter_key no longer holds that key
	 * in the carried form (@pos_key_node), so drop the carry.
	 */
	iter->pos_key_node = NULL;
	/*
	 * Materialize as little as possible.  The cell walk's point is that a
	 * keyless / count traversal touches NO leaf.
	 *
	 *  - Identity map, or EAGER group: no key copy.
	 *    With an identity map and an in-leaf key, the key is read in place
	 *    from the leaf (see ft_iter_key_referenced).  In an EAGER group (no
	 *    in-leaf key), the up-walk in ft_iter_read_key recovers the ordinal
	 *    bytes structurally, identity or not.
	 *    A VARIABLE-length group also DEFERS the length.  iter->key_len is
	 *    the LAZY sentinel.  ft_iter_resolve_key_len() resolves it on
	 *    demand, only in the key-consuming ops (get_key / remove / skip /
	 *    bind).  So a keyless variable-length walk reads neither the key
	 *    nor the length from the leaf.
	 *    A FIXED-length group takes its length from group->key_len (no
	 *    leaf touch either).
	 *  - Non-identity map WITH an in-leaf key: the leaf bytes are in
	 *    application order.  They must be remapped to ordinal order now,
	 *    and that needs the length now.  Read the length (from the leaf,
	 *    for variable) and copy the key into iter_key.
	 *    ft_iter_key_referenced is then false, so consumers use the
	 *    buffer.
	 */
	if (caa_likely(ft->group->key_map.identity ||
			!ft->speculative_key_offset_active)) {
		if (ft->group->key_len != CDS_FT_LEN_VARIABLE) {
			iter->key_len = ft->group->key_len;
			iter->path_len = ft->group->key_len + 1;
		} else {
			iter->key_len = FT_ITER_KEY_LEN_LAZY;
			iter->path_len = 0;	/* materialized with the length */
		}
	} else {
		rlen = (ft->group->key_len != CDS_FT_LEN_VARIABLE) ?
			ft->group->key_len :
			ft_leaf_stored_key_len(ft->group, node);
		if (caa_likely(rlen != FT_KEY_LEN_INVALID))
			ft_speculative_keycopy_unconditional(ft, node,
				iter_key(iter), (ssize_t) rlen);
		iter->key_len = rlen;
		iter->path_len = rlen + 1;
	}
	iter_debug_path_update(iter);
	iter->status = CDS_FT_STATUS_OK;
	return iter->status;
}

/*
 * Return true when the ordinal-cell O(1) endpoints / fast path can serve
 * @iter.  All of these must hold:
 *  - the list is enabled;
 *  - the result key and its length are recoverable, from the leaf or from
 *    the parent up-walk;
 *  - the traversal is unscoped.
 */
static inline_lookup
bool ft_ord_cell_fastpath_ok(const struct cds_ft *ft,
		const struct cds_ft_iter *iter)
{
	/*
	 * EAGER structural up-walk.  An ordered-list group with NO in-leaf key
	 * (no speculative_key_offset) gets BOTH the result key AND its length
	 * from the parent up-walk (ft_iter_read_key / ft_iter_resolve_key_len).
	 * This holds for fixed OR variable length.  It needs no in-leaf key and
	 * no key_len_offset.  The walk recovers ORDINAL bytes, so it serves any
	 * key map (a non-identity map is applied on result-key copy-out).
	 */
	bool up_walk = ft->group->ordered_list_set &&
		!ft->speculative_key_offset_active;

	return ft->group->ordered_list_set &&
		(up_walk ||
		 /*
		  * In-leaf key (ft_ord_cell_iter_land reads/remaps it from the
		  * leaf): needs the length too -- fixed, or variable with an
		  * in-leaf length (key_len_offset).
		  */
		 (ft->group->key_len != CDS_FT_LEN_VARIABLE ||
			ft->group->key_len_offset_set)) &&
		iter->prefix_len == 0;
}

enum cds_ft_status cds_ft_iter_create(struct cds_ft *ft, struct cds_ft_iter **result_iter)
{
	size_t max_key_len = ft->group->max_key_len;
	/*
	 * Tail pad of FT_KEY_READABLE_PAD bytes after the key buffer so
	 * the descent can SIMD-load 32 bytes past key[key_len-1] without
	 * faulting.  The iter-based lookup paths pass FT_KEY_READABLE_PAD
	 * as @key_readable_pad (bytes safely loadable past key end).
	 */
	size_t key_size  = (max_key_len + FT_KEY_READABLE_PAD) * sizeof(uint8_t);
	struct cds_ft_iter *iter = calloc(1, sizeof(*iter) + key_size);

	CDS_FT_SCOPED_READER(ft);
	if (!iter) {
		*result_iter = NULL;
		return CDS_FT_STATUS_MEMORY_ERROR;
	}
	iter->ft = ft;
	iter->cache_mode = CDS_FT_ITER_CACHED;
	*result_iter = iter;
	FT_TP(iter_create, (const void *) ft, (const void *) *result_iter);
	return CDS_FT_STATUS_OK;
}

void cds_ft_iter_destroy(struct cds_ft_iter *iter)
{
	FT_TP(iter_destroy, (const void *) iter->ft, (const void *) iter);
	free(iter);
}

enum cds_ft_status cds_ft_iter_status(const struct cds_ft_iter *iter)
{
	return iter->status;
}

enum cds_ft_status cds_ft_iter_get_key(struct cds_ft_iter *iter,
		uint8_t *result_key, size_t result_key_max_len, size_t *result_key_len)
{
	size_t klen = ft_iter_resolve_key_len(iter);

	if (caa_unlikely(klen == FT_KEY_LEN_INVALID)) {
		*result_key_len = 0;
		return CDS_FT_STATUS_INVALID_ARGUMENT_ERROR;
	}
	*result_key_len = klen;
	if (klen > result_key_max_len)
		return CDS_FT_STATUS_OVERFLOW_ERROR;
	/*
	 * Lazy-ref: when the current key is a live reference into iter->node,
	 * read it from the leaf; else from the iter_key value.
	 * ft_iter_resolve_key_len above materialized a deferred
	 * (variable-length) length from the same leaf.  The contract is the
	 * same as for reusing the cached position: the RCU lock is held
	 * continuously.  Cross-CS callers call cds_ft_iter_bind_key() first.
	 */
	ft_ordinals_to_key(result_key, ft_iter_read_key(iter), klen,
			&iter->ft->group->key_map);
	return CDS_FT_STATUS_OK;
}

/*
 * Can a key be read from the leaf alone?  The leaf must hold the key bytes
 * (speculative_key_offset).  It must also give the length: the group's fixed
 * length, or an in-leaf length (key_len_offset).  A variable-length group may
 * declare the key bytes without the length.
 */
static inline
bool ft_leaf_key_readable(const struct cds_ft *ft)
{
	return ft->speculative_key_offset_active &&
		(ft->group->key_len != CDS_FT_LEN_VARIABLE ||
		 ft->group->key_len_offset_set);
}

/*
 * How many up-walks cds_ft_node_get_key and cds_ft_cell_get_key make
 * before they return BUSY.
 */
#define FT_GET_KEY_WALKS	4

/*
 * Has @node been removed?  As ft_node_is_removed(), but resolve a commit
 * in flight on node->next first.  A removal which is committed but not yet
 * settled leaves a proxy there, and the proxy has the mark bit clear.
 */
static inline
bool ft_node_is_removed_resolved(const struct cds_ft_node *node)
{
	struct cds_ft_node *n = (struct cds_ft_node *) node;
	void *raw = (void *) rcu_dereference(n->next);

	if (caa_unlikely((uintptr_t) raw & FT_HLIST_TAG))
		raw = ft_sw_resolve((void **) &n->next, raw, FT_HLIST_TAG);
	return ((uintptr_t) raw & CDS_FT_NODE_REMOVED_FLAG) != 0;
}

enum ft_cell_key_state {
	FT_CELL_KEY_LIVE,
	FT_CELL_KEY_LEFT,	/* the key left the cell, or was removed */
	FT_CELL_KEY_MOVING,	/* the head changed during the check */
};

/*
 * Does @cell still hold a key in the trie?  Its head must name it in prev,
 * and must not be removed.  A cell which a rekey or compaction replaced
 * keeps naming its old head, but that head now names the new cell.  A
 * cell whose key left the trie names a removed head.
 *
 * A head promotion or a replace changes the head in one commit.  It marks
 * the old head removed, and makes @cell name the new head.  @cell keeps
 * its key.  The check reads two words of the head, so it can read one
 * before that commit and one after it.  So read @cell->node again after
 * the check.  When it changed, the answer is MOVING, and the caller checks
 * again.
 */
static inline
enum ft_cell_key_state ft_cell_key_state(struct ft_ord_cell *cell)
{
	struct cds_ft_node *head = ft_load_resolved(cell->node);
	enum ft_cell_key_state state = FT_CELL_KEY_LEFT;
	void *prev;

	if (!head)
		return FT_CELL_KEY_LEFT;
	prev = ft_dereference_prev_resolved(head);
	if (prev && ((uintptr_t) prev & FT_ORD_CELL_TAG) &&
	    ft_ord_cell_ptr(prev) == cell &&
	    !ft_node_is_removed_resolved(head))
		state = FT_CELL_KEY_LIVE;
	cmm_smp_rmb();
	if (ft_load_resolved(cell->node) != head)
		return FT_CELL_KEY_MOVING;
	return state;
}

/*
 * Rebuild a key by the up-walk, and walk again when a move tore the walk.
 * Start from the cell of @node's chain head, or from @cell when @node is
 * NULL.
 *
 * ☠ A WALK OF MANY LOADS CAN CROSS TWO MOVES.  A bulk op which enters the
 * gate (a rekey, a merge or a graft) can retire the start cell and leave
 * its old path frozen.  A second op of the same gate burst then
 * re-parents a live ancestor of that path, with no grace period between
 * them.  A walk which crosses both commits joins the bottom of the old
 * path to the top of the new one.  It spells a key the node never had.
 * Two checks catch it.  A third one catches a torn walk which is too long.
 *
 * The gate check is a sequence count.  Read @gate_gen, then the gate,
 * both with acquire.  After the walk, read the gate again, then
 * @gate_gen.  Trust the walk only when the gate was clear both times and
 * @gate_gen did not change.  A bulk op bumps @gate_gen at its gate entry,
 * before its first commit, and every commit is a release.  So a walk which
 * reads a commit of an op that entered after the first read then reads
 * the new @gate_gen.
 *
 * The cell check covers a cell retired before the call, which the gate
 * check cannot see.  A rekey can retire the cell, and a later one can
 * re-parent its old path, both before the walk.  So after the walk,
 * check that the start cell still holds a key (ft_cell_key_state).  The
 * retire is committed before the later re-parent.  So a walk which read
 * the re-parent then sees the retire.
 *
 * The length check: a torn walk can be longer than any key.  It then
 * fails the test against the group's maximum, or runs out of buffer.  The
 * walk reports the second case in @underflow, so that it is not taken for
 * an empty key.
 *
 * Return OK with the key at @*ordinals and its length in @*klen.  Return
 * NOT_FOUND when @node has no cell or was removed, or when @cell no longer
 * holds a key.  Return BUSY when FT_GET_KEY_WALKS walks all failed a check.
 */
static
enum cds_ft_status ft_settled_key_upwalk(const struct cds_ft *ft,
		const struct cds_ft_node *node, struct ft_ord_cell *cell,
		uint8_t scratch[FT_MAX_KEY_LEN], const uint8_t **ordinals,
		size_t *klen)
{
	unsigned int walk;

	for (walk = 0; walk < FT_GET_KEY_WALKS; walk++) {
		unsigned long gen = uatomic_load(&ft->gate_gen, CMM_ACQUIRE);
		bool clear = !uatomic_load(&ft->bulk_state, CMM_ACQUIRE);
		bool underflow = false;
		void *prev = NULL;
		size_t len;

		if (node) {
			prev = ft_ext_head_prev(ft,
					(struct cds_ft_node *) node, NULL,
					false);
			if (!prev)
				return CDS_FT_STATUS_NOT_FOUND;
			cell = ft_ord_cell_ptr(prev);
		}
		len = ft_rebuild_key_upwalk_ext(ft, cell, scratch,
				FT_MAX_KEY_LEN, &underflow);
		cmm_smp_rmb();
		if (node) {
			if (ft_node_is_removed_resolved(node))
				return CDS_FT_STATUS_NOT_FOUND;
			/* @node moved to another cell during the walk. */
			if (ft_ext_head_prev(ft, (struct cds_ft_node *) node,
					NULL, false) != prev)
				continue;
		}
		switch (ft_cell_key_state(cell)) {
		case FT_CELL_KEY_LIVE:
			break;
		case FT_CELL_KEY_LEFT:
			if (!node)
				return CDS_FT_STATUS_NOT_FOUND;
			continue;	/* @node's key moved: walk again */
		case FT_CELL_KEY_MOVING:
			continue;
		}
		if (!clear || uatomic_load(&ft->bulk_state, CMM_ACQUIRE) ||
		    uatomic_load(&ft->gate_gen, CMM_RELAXED) != gen)
			continue;
		if (caa_unlikely(underflow || len > ft->group->max_key_len))
			continue;
		*ordinals = scratch + (FT_MAX_KEY_LEN - len);
		*klen = len;
		return CDS_FT_STATUS_OK;
	}
	return CDS_FT_STATUS_BUSY_ERROR;
}

enum cds_ft_status cds_ft_node_get_key(const struct cds_ft *ft,
		const struct cds_ft_node *node, uint8_t *result_key,
		size_t result_key_max_len, size_t *result_key_len)
{
	const struct cds_ft_group *group = ft->group;
	const uint8_t *ordinals = NULL, *leaf_key = NULL;
	size_t klen;
	uint8_t scratch[FT_MAX_KEY_LEN];

	if (!node)
		return CDS_FT_STATUS_INVALID_ARGUMENT_ERROR;
	if (ft_leaf_key_readable(ft)) {
		/*
		 * In-leaf key: @node stores its key bytes, and for a
		 * variable-length group its length.  A member of a duplicate
		 * chain stores its own copy too.  The bytes are the
		 * application's key, not ordinals.  So copy them with no key
		 * map.
		 */
		leaf_key = (const uint8_t *) ft_node_off(node,
				group->speculative_key_offset);
		klen = (group->key_len != CDS_FT_LEN_VARIABLE) ? group->key_len :
			ft_leaf_stored_key_len(group, node);
	} else {
		/*
		 * No in-leaf key: rebuild the ordinal key by the structural parent
		 * up-walk from the head's cell.  cds_ft_iter_get_key uses the
		 * same EAGER source.
		 *
		 * Every key has a cell, with the list on or off.
		 *
		 * @node may be a member of a duplicate chain, not its head.  The
		 * caller may have it from a duplicate walk.  Or the caller found
		 * a head, and cds_ft_rekey_merge then spliced it onto another
		 * chain.  A member's prev is its predecessor node, not a cell.
		 * Every member has its head's key, so hop to the head and read
		 * the head's cell.  A never-inserted node has no prev, so it has
		 * no key to read.
		 *
		 * A move can tear the walk: see ft_settled_key_upwalk.
		 */
		enum cds_ft_status s = ft_settled_key_upwalk(ft, node, NULL,
				scratch, &ordinals, &klen);

		if (s != CDS_FT_STATUS_OK) {
			*result_key_len = 0;
			return s;
		}
	}
	if (caa_unlikely(klen == FT_KEY_LEN_INVALID)) {
		*result_key_len = 0;
		return CDS_FT_STATUS_INVALID_ARGUMENT_ERROR;
	}
	*result_key_len = klen;
	if (klen > result_key_max_len)
		return CDS_FT_STATUS_OVERFLOW_ERROR;
	if (leaf_key)
		memcpy(result_key, leaf_key, klen);
	else
		ft_ordinals_to_key(result_key, ordinals, klen, &group->key_map);
	return CDS_FT_STATUS_OK;
}

/*
 * Rebuild the key of @node from the trie, as ordinals, by the up-walk
 * from the cell of its chain head.  Fill @scratch from its end, point
 * @*ordinals at the first ordinal byte, and return the length.
 *
 * A bound on key lengths needs this on a trie whose leaves store their
 * length (cds_ft_group_attr_set_key_len_offset).  That length is
 * application memory, and a value shorter than the key would lower the
 * bound.  The cost is a walk up to the root.
 *
 * Every caller has @node from an iterator, so @node is a chain head on
 * the ordered list.  Such a head always has a cell.  Without one, the
 * function returns 0.
 *
 * The caller holds the RCU read lock.  The key is exact while writers
 * are kept out of @node's path, as in a move.  With point writers
 * running (ft_recompute_stats_fine), a walk torn by a writer stays
 * inside @scratch, and gives a wrong length only.
 */
static
size_t ft_node_structural_key(const struct cds_ft *ft,
		const struct cds_ft_node *node,
		uint8_t scratch[FT_MAX_KEY_LEN], const uint8_t **ordinals)
{
	void *prev = ft_ext_head_prev(ft, (struct cds_ft_node *) node,
			NULL, false);
	size_t len = 0;

	urcu_assert_debug(prev);
	if (prev)
		len = ft_rebuild_key_upwalk(ft, ft_ord_cell_ptr(prev),
				scratch, FT_MAX_KEY_LEN);
	*ordinals = scratch + (FT_MAX_KEY_LEN - len);
	return len;
}

/*
 * Return true when the leaves store their key length: a variable-length
 * group with an in-leaf key.  That length is application memory, so a
 * bound on key lengths also reads the key from the trie.
 */
static inline
bool ft_leaf_key_len_stored(const struct cds_ft *ft)
{
	return ft_leaf_key_readable(ft) &&
		ft->group->key_len == CDS_FT_LEN_VARIABLE;
}

/*
 * Return the length to count for the key at @iter in a bound on key
 * lengths.  Where the leaf stores the length, return the larger of the
 * stored and the structural length.  A stored length above the group's
 * maximum counts as the maximum.
 */
static
size_t ft_iter_key_len_bound(struct cds_ft_iter *iter)
{
	const struct cds_ft *ft = iter->ft;
	size_t klen = ft_iter_resolve_key_len(iter), slen;
	uint8_t scratch[FT_MAX_KEY_LEN];
	const uint8_t *ordinals;

	if (caa_unlikely(klen == FT_KEY_LEN_INVALID))
		klen = ft->group->max_key_len;
	if (!ft_leaf_key_len_stored(ft) || !iter->node)
		return klen;
	slen = ft_node_structural_key(ft, iter->node, scratch, &ordinals);
	return slen > klen ? slen : klen;
}

enum cds_ft_status cds_ft_iter_get_prefix(struct cds_ft_iter *iter,
		uint8_t *result_key, size_t result_key_max_len, size_t *result_key_len)
{
	*result_key_len = iter->prefix_len;
	if (iter->prefix_len > result_key_max_len)
		return CDS_FT_STATUS_OVERFLOW_ERROR;
	/*
	 * The prefix is at the front of the buffer, or at @key_off after an
	 * up-walk.  After a step of the ordered list, the current key is still
	 * in the node.  The buffer then holds an older key of the scope, which
	 * has the same prefix.
	 */
	ft_ordinals_to_key(result_key, iter_key(iter) + iter->key_off,
			iter->prefix_len,
			&iter->ft->group->key_map);
	return CDS_FT_STATUS_OK;
}

/*
 * Internal: set the iterator's search key from ALREADY-ORDINAL bytes (no key
 * map application; the public cds_ft_iter_set_key remaps and validates).  Used
 * by the bulk-op machinery, which converts the caller's key once at the public
 * entry and threads the ordinal form internally.
 */
static
void ft_iter_set_key_ordinals(struct cds_ft_iter *iter, const uint8_t *ordinals,
		size_t key_len)
{
	/*
	 * Setting a new key invalidates the cached position: the next
	 * operation re-descends from the root by the new key.
	 */
	/* The zero-length key may come with a NULL @ordinals. */
	if (key_len)
		memcpy(iter_key(iter), ordinals, key_len);
	iter->cache_valid = false;
	iter_debug_path_clear(iter);
	iter->path_len = 0;
	iter->key_len = key_len;
	iter->key_off = 0;	/* search key sits at the front of iter_key */
	/* A shorter key has no such prefix: it is in no scope. */
	if (iter->prefix_len > key_len)
		iter->prefix_len = 0;
	/*
	 * Drop the cached cell with the position, as cds_ft_iter_bind_key
	 * does.  cds_ft_iter_set_key is how an iterator is carried across a
	 * dropped read-side lock, and the cell may be freed meanwhile.
	 * ft_ord_cell_cursor trusts it whenever its node matches @node: a
	 * node which was removed and inserted again matches.
	 */
	iter->ord_cell = NULL;
	iter->ord_cell_node = NULL;
}

enum cds_ft_status cds_ft_iter_set_key(struct cds_ft_iter *iter, const uint8_t *key, size_t key_len)
{
	const struct cds_ft_key_map *km = &iter->ft->group->key_map;
	uint8_t ordinal_buf[FT_MAX_KEY_LEN];
	const uint8_t *key_ordinals;

	key_len = ft_key_len(iter->ft, key_len);
	FT_TP(iter_set_key_enter, (const void *) iter->ft, (const void *) iter,
		key, key_len == CDS_FT_LEN_ERROR ? 0 : key_len,
		(int) iter->key_len, (int) iter->path_len);
	if (key_len > iter->ft->group->max_key_len)
		return CDS_FT_STATUS_INVALID_ARGUMENT_ERROR;
	if (caa_likely(km->identity)) {
		key_ordinals = key;
	} else {
		ft_key_to_ordinals(ordinal_buf, key, key_len, km);
		key_ordinals = ordinal_buf;
	}
	ft_iter_set_key_ordinals(iter, key_ordinals, key_len);
	FT_TP(iter_set_key_exit, (const void *) iter->ft, (const void *) iter,
		(int) iter->path_len);
	return CDS_FT_STATUS_OK;
}

/*
 * The prefix is a subset of the current key. Set the key before setting
 * the prefix length.
 */
enum cds_ft_status cds_ft_iter_set_prefix_len(struct cds_ft_iter *iter, size_t prefix_len)
{
	/* The scoped lookups read the prefix at the front of the buffer. */
	ft_iter_current_key_to_front(iter);
	if (prefix_len > ft_iter_resolve_key_len(iter) ||
			iter->key_len == FT_KEY_LEN_INVALID) {
		FT_TP(iter_set_prefix_len, (const void *) iter->ft,
			(const void *) iter, (int) prefix_len);
		return CDS_FT_STATUS_INVALID_ARGUMENT_ERROR;
	}
	iter->prefix_len = prefix_len;
	FT_TP(iter_set_prefix_len, (const void *) iter->ft,
		(const void *) iter, (int) prefix_len);
	return CDS_FT_STATUS_OK;
}

void cds_ft_iter_reset(struct cds_ft_iter *iter)
{
	FT_TP(iter_reset, (const void *) iter->ft, (const void *) iter);
	iter->cache_valid = false;
	iter->gate_gen = 0;
	iter->ord_cell = NULL;
	iter->ord_cell_node = NULL;
	iter_debug_path_clear(iter);
	iter->status = CDS_FT_STATUS_OK;
	iter->path_len = 0;
	iter->key_len = 0;
	iter->prefix_len = 0;
	iter->node = NULL;
#ifdef DEBUG_CLEAR_ITER
	{
		const struct cds_ft_group *ft_group = iter->ft->group;

		/* Reset to 0 for debugging. */
		memset(iter_key(iter), 0, ft_group->max_key_len * sizeof(uint8_t));
	}
#endif
}

void cds_ft_iter_bind_key(struct cds_ft_iter *iter)
{
	FT_TP(iter_bind_key, (const void *) iter->ft, (const void *) iter);
	/*
	 * Materialize a live leaf-referenced key into the iterator's own buffer
	 * BEFORE detaching.  A resume in another critical section then
	 * re-descends from the stable buffer, not from the leaf.  The leaf may
	 * be reclaimed after the unlock.  For groups whose key is already a
	 * value, this is a no-op self-copy and a plain invalidate.
	 */
	ft_iter_materialize_key(iter);
	iter->cache_valid = false;
	iter_debug_path_clear(iter);
	iter->path_len = 0;
	iter->node = NULL;
	/*
	 * Drop the cached cell too.  It is valid only inside the read-side
	 * section that landed on it: compaction or a head change can free it
	 * after that.  ft_ord_cell_cursor trusts it whenever its node matches
	 * @node, and a later point lookup can land on that same node again.
	 */
	iter->ord_cell = NULL;
	iter->ord_cell_node = NULL;
}

/*
 * Keys a library walk visits per read-side section.  A walk over a whole
 * trie must not hold one section throughout: no grace period of the flavor
 * could complete until it ends.
 */
#define FT_WALK_KEYS_PER_SECTION	1024

/*
 * Let a grace period complete in the middle of a walk on @iter.  Call it
 * from inside the walk's read-side section, with @iter on a key.  The next
 * cds_ft_next() re-descends from that key and returns its successor.
 *
 * This only helps when the walk's section is the outermost one.  Inside a
 * caller's section the unlock drops one nesting level and nothing more.
 * Under QSBR the unlock is a no-op: only the caller can report a quiescent
 * state.
 *
 * The caller must keep writers out of the walked keys: a walk that drops
 * its section is not a snapshot.
 */
static
void ft_walk_yield(struct cds_ft_iter *iter)
{
	const struct rcu_flavor_struct *flavor = iter->ft->group->flavor;

	cds_ft_iter_bind_key(iter);
	flavor->read_unlock();
	flavor->read_lock();
}

void cds_ft_iter_copy(struct cds_ft_iter *dst, const struct cds_ft_iter *src)
{
	dst->status = src->status;
	dst->cache_mode = src->cache_mode;
	dst->cache_valid = src->cache_valid;
	dst->gate_gen = src->gate_gen;	/* see ft_iter_note_gate */
	dst->path_len = src->path_len;
	dst->key_len = src->key_len;
	dst->key_off = src->key_off;
	dst->prefix_len = src->prefix_len;
	dst->node = src->node;
	dst->ord_cell = src->ord_cell;
	dst->ord_cell_node = src->ord_cell_node;
#ifdef URCU_FRACTAL_TRIE_DEBUG_PATH
	dst->gp_state = src->gp_state;
	dst->gp_state_valid = src->gp_state_valid;
#endif
	/*
	 * Copy the key buffer only when the source key is a VALUE there.  It is
	 * NOT one in three cases:
	 *  - The key is a live leaf reference (identity cell position with an
	 *    in-leaf key).  iter_key(src) is stale.  @dst shares src->node and
	 *    cache_valid, so it reads the key from the same leaf.
	 *  - The length is the deferred LAZY sentinel (EAGER identity cell
	 *    position, no in-leaf key).  Nothing was materialized yet.  @dst
	 *    shares the position and re-derives the key and the length from
	 *    the up-walk on demand.  Copying would be a SIZE_MAX memcpy.
	 *  - The length is FT_KEY_LEN_INVALID.  There is no key to copy.
	 * The last two are longer than the buffer, so one comparison finds
	 * them both.
	 * Copy at key_off.  A key materialized by the up-walk lives at the
	 * buffer TAIL.  It is mirrored to the same offset in @dst (key_off is
	 * copied above).
	 */
	if (!ft_iter_key_referenced(src) &&
			src->key_len <= src->ft->group->max_key_len -
				src->key_off)
		memcpy(iter_key(dst) + src->key_off,
			iter_key(src) + src->key_off, src->key_len);
}

struct cds_ft_node *cds_ft_iter_node(const struct cds_ft_iter *iter)
{
	return iter->node;
}

/*
 * Iterator-free ordered batched gather, shared by cds_ft_cell_next_batch /
 * cds_ft_cell_prev_batch.
 *
 * Walk @ft's ordered cell list from @cursor.  A NULL @cursor means the list
 * minimum for forward, the maximum for reverse.  Emit up to @cap opaque CELL
 * handles into @buf.  Write the resume cell to @next_cursor: the one after
 * the last emitted, NULL at the end.
 *
 * The walk predicts the physical next cell with cmm_ptr_eq.  Post-compaction
 * the cells are contiguous in key order at @stride.  A cell's
 * ord_next/ord_prev then usually resolves to cur +/- stride.  cmm_ptr_eq
 * validates the arithmetic guess and lets the compiler address the NEXT load
 * off it.  This breaks the dependent-load chain, so the gather pipelines.
 * The prediction pays only on a compacted arena and is a no-op otherwise.
 *
 * @forward is a literal at both call sites, so always_inline folds the
 * direction out.
 *
 * Cell-native: the cursor, the emitted handles and the resume cursor are all
 * CELLS.  The walk never touches an external head node, neither to emit nor
 * to resume.  There is no node<->cell round-trip, hence no resume cache is
 * needed.  The caller recovers the node from a cell via cds_ft_cell_node().
 * That is an inlined load of the hot cell line, not a cold node->prev.  The
 * caller materializes keys lazily via cds_ft_cell_get_key().  A keyless (no
 * in-leaf key) ordered scan thus touches ZERO external-head cachelines in
 * the library.
 *
 * ORDERED-LIST ONLY: the step IS the cell ord_next / ord_prev walk.  A
 * list-off trie has no cell list, so it yields CDS_FT_STATUS_NOT_SUPPORTED
 * (*count = 0, *next_cursor = NULL).  Use the iterator there (cds_ft_next /
 * cds_ft_prev, structural descent).
 *
 * RCU CONTRACT: @cursor and every emitted cell are valid only while the read
 * lock that produced @cursor is held continuously (see cds_ft_cell_get_key).
 */
static inline_lookup
enum cds_ft_status ft_cell_batch_dir(struct cds_ft *ft,
		const struct cds_ft_cell *cursor, const struct cds_ft_cell **buf,
		size_t cap, size_t *count,
		const struct cds_ft_cell **next_cursor, const bool forward)
{
	size_t n = 0;
	const uintptr_t stride = (uintptr_t) 1 << FT_ORD_CELL_ALLOC_ORDER;
	struct ft_ord_cell *cur;

	CDS_FT_ASSERT_RCU_READ_LOCKED(ft);
	*next_cursor = NULL;
	*count = 0;
	if (caa_unlikely(!ft->cell_links))
		return CDS_FT_STATUS_NOT_SUPPORTED;
	if (caa_unlikely(cap == 0))
		return CDS_FT_STATUS_OK;
	if (cursor)
		cur = (struct ft_ord_cell *) cursor;	/* resume AT the cell */
	else
		cur = ft_ord_cell_resolve_ord(forward ?
			&ft->ord_sentinel.node.next :
			&ft->ord_sentinel.node.prev);
	/*
	 * Sentinel topology: a link off the end resolves to one of two values.
	 *  - The trie's own sentinel pseudo-cell.
	 *  - NULL, transiently, while a cross-trie run move has NULL-terminated
	 *    a moved run before its finalize.
	 * Both are ft_ord_is_end.  So terminate on that, not on "== sentinel"
	 * or "!= NULL".
	 *
	 * @loaded may thus be NULL here.  The MLP guess/cmm_ptr_eq stays
	 * correct because @guess is never NULL: cmm_ptr_eq(NULL, guess) is
	 * false.  A NULL @loaded falls through and terminates the loop.  It
	 * does not mis-fold.
	 */
	while (n < cap && !ft_ord_is_end(ft, cur)) {
		struct ft_ord_cell *loaded, *guess;

		buf[n++] = (const struct cds_ft_cell *) cur;
		loaded = forward ?
			ft_ord_cell_resolve_ord(&cur->lnode.next) :
			ft_ord_cell_resolve_ord(&cur->lnode.prev);
		guess = (struct ft_ord_cell *) (forward ?
			(uintptr_t) cur + stride :
			(uintptr_t) cur - stride);
		cur = cmm_ptr_eq(loaded, guess) ? guess : loaded;
	}
	/* End of list (cur is the sentinel) => no resume cursor. */
	*next_cursor = ft_ord_is_end(ft, cur) ?
		NULL : (const struct cds_ft_cell *) cur;
	*count = n;
	return CDS_FT_STATUS_OK;
}

enum cds_ft_status cds_ft_cell_next_batch(struct cds_ft *ft,
		const struct cds_ft_cell *cursor, const struct cds_ft_cell **buf,
		size_t cap, size_t *count, const struct cds_ft_cell **next_cursor)
{
	return ft_cell_batch_dir(ft, cursor, buf, cap, count, next_cursor, true);
}

enum cds_ft_status cds_ft_cell_prev_batch(struct cds_ft *ft,
		const struct cds_ft_cell *cursor, const struct cds_ft_cell **buf,
		size_t cap, size_t *count, const struct cds_ft_cell **next_cursor)
{
	return ft_cell_batch_dir(ft, cursor, buf, cap, count, next_cursor, false);
}

/* Invariant offset of the head-node pointer within the opaque cell. */
size_t cds_ft_cell_node_offset(void)
{
	return offsetof(struct ft_ord_cell, node);
}

/*
 * Public API back-end for the proxy path of cds_ft_cell_node() (declared in
 * <urcu/fractal-trie.h>).  The caller found bit 0 set in the cell's node
 * pointer: the word holds the proxy of a commit in flight.  Resolve it to
 * the committed head.  Kept out of line, as cds_ft_node_next_resolve() is,
 * so that the engine stays opaque to API users.
 *
 * A cell->node proxy carries FT_FLIP_PROXY_TAG, not the engine tag.  The
 * inline test reads bit 0 only, so the assert below checks that the flip
 * tag has it.
 */
urcu_static_assert(CDS_FT_NODE_TXN_PROXY_TAG & FT_FLIP_PROXY_TAG,
		"cds_ft_cell_node() must see the proxy tag of a cell->node record",
		ft_cell_node_proxy_tag_visible);
struct cds_ft_node *cds_ft_cell_node_resolve(const struct cds_ft_cell *cell)
{
	struct ft_ord_cell *c = (struct ft_ord_cell *) cell;

	return ft_load_resolved(c->node);
}

/*
 * Materialize a key from an opaque cell handle (the lazy companion to the cell
 * batch).  The sources are the same as for cds_ft_node_get_key: the in-leaf
 * key when configured, else the parent up-walk.  But the CELL drives them, so
 * the up-walk path never touches the external head node.
 */
enum cds_ft_status cds_ft_cell_get_key(const struct cds_ft *ft,
		const struct cds_ft_cell *cell_opaque, uint8_t *result_key,
		size_t result_key_max_len, size_t *result_key_len)
{
	const struct cds_ft_group *group = ft->group;
	struct ft_ord_cell *cell = (struct ft_ord_cell *) cell_opaque;
	const uint8_t *ordinals = NULL, *leaf_key = NULL;
	size_t klen;
	uint8_t scratch[FT_MAX_KEY_LEN];

	if (!cell)
		return CDS_FT_STATUS_INVALID_ARGUMENT_ERROR;
	if (ft_leaf_key_readable(ft)) {
		const struct cds_ft_node *node =
			ft_load_resolved(cell->node);

		/* The application's bytes: see cds_ft_node_get_key. */
		leaf_key = (const uint8_t *) ft_node_off(node,
				group->speculative_key_offset);
		klen = (group->key_len != CDS_FT_LEN_VARIABLE) ? group->key_len :
			ft_leaf_stored_key_len(group, node);
	} else {
		/* A move can tear the walk: see ft_settled_key_upwalk. */
		enum cds_ft_status s = ft_settled_key_upwalk(ft, NULL, cell,
				scratch, &ordinals, &klen);

		if (s != CDS_FT_STATUS_OK) {
			*result_key_len = 0;
			return s;
		}
	}
	if (caa_unlikely(klen == FT_KEY_LEN_INVALID)) {
		*result_key_len = 0;
		return CDS_FT_STATUS_INVALID_ARGUMENT_ERROR;
	}
	*result_key_len = klen;
	if (klen > result_key_max_len)
		return CDS_FT_STATUS_OVERFLOW_ERROR;
	if (leaf_key)
		memcpy(result_key, leaf_key, klen);
	else
		ft_ordinals_to_key(result_key, ordinals, klen, &group->key_map);
	return CDS_FT_STATUS_OK;
}

bool cds_ft_group_ordered_list(const struct cds_ft_group *group)
{
	return group->ordered_list_set;
}

bool cds_ft_group_rank_stats(const struct cds_ft_group *group)
{
	return group->rank_stats_set;
}

unsigned int cds_ft_group_rank_uncounted_depth(
		const struct cds_ft_group *group)
{
	return group->rank_uncounted_depth;
}

bool cds_ft_group_rank_dynamic(const struct cds_ft_group *group)
{
	return group->rank_dynamic;
}

bool cds_ft_group_rank_root_split(const struct cds_ft_group *group)
{
	return group->rank_root_split;
}

bool cds_ft_group_rank_reader_promote(const struct cds_ft_group *group)
{
	return group->rank_reader_promote;
}

unsigned int cds_ft_group_rekey_hold_tries(const struct cds_ft_group *group)
{
	return group->rekey_hold_tries;
}

enum cds_ft_writer_sync cds_ft_group_writer_sync(
		const struct cds_ft_group *group)
{
	return group->writer_sync;
}

enum cds_ft_status cds_ft_iter_set_cache_mode(struct cds_ft_iter *iter,
		enum cds_ft_iter_cache_mode mode)
{
	switch (mode) {
	case CDS_FT_ITER_CACHED:
		break;
	case CDS_FT_ITER_UNCACHED:
		/*
		 * Switching to uncached mode: any previously cached
		 * path may become stale if the caller drops the RCU
		 * read-side lock, so invalidate it now.  Materialize a
		 * reference-keycopy key first (same as the per-op uncached
		 * auto-invalidate), so the next re-descent reads the saved
		 * key rather than a stale leaf.
		 */
		if (iter->cache_mode == CDS_FT_ITER_CACHED) {
			ft_iter_materialize_key(iter);
			iter->cache_valid = false;
			iter_debug_path_clear(iter);
			iter->path_len = 0;
			/*
			 * Forget the cell too, as cds_ft_iter_bind_key does.
			 * The caller may now leave its read-side section, and
			 * the cell may then be freed.  See struct cds_ft_iter.
			 */
			iter->ord_cell = NULL;
			iter->ord_cell_node = NULL;
		}
		break;
	default:
		return CDS_FT_STATUS_INVALID_ARGUMENT_ERROR;
	}
	iter->cache_mode = mode;
	return CDS_FT_STATUS_OK;
}

enum cds_ft_iter_cache_mode cds_ft_iter_get_cache_mode(
		const struct cds_ft_iter *iter)
{
	return iter->cache_mode;
}
