// SPDX-FileCopyrightText: 2012-2026 Mathieu Desnoyers <mathieu.desnoyers@efficios.com>
//
// SPDX-License-Identifier: LGPL-2.1-only

/*
 * src/fractal-trie/ft-lookup.h
 *
 * Userspace RCU library - Fractal Trie: point lookups: exact / eager / candidate / partial / longest-match.
 *
 * Implementation unit: #included once by fractal-trie.c, in dependency
 * order, into a single translation unit (preserves cross-module inlining).
 * Not a standalone header.
 */
#ifndef FRACTAL_TRIE_IMPL
#error "ft-lookup.h is an implementation unit; #include it from fractal-trie.c only"
#endif

/*
 * REKEY-COHERENT POINT LOOKUPS
 *
 * The exact, partial, longest-match and candidate lookups take this path.
 *
 * With no move in flight, the coherent entry points tail-call the ordinary
 * specialization.  They then cost one load of a quiet word (struct
 * cds_ft::move_active).  This is sound because a mover raises the gate and
 * waits a grace period BEFORE it touches the structure.  So no move changes the
 * trie under a reader which found the gate down.
 *
 * Otherwise, the move count tells if a rekey committed during the descent, and
 * the lookup starts over if one did (ft_lookup_in_tries).  This covers a hit
 * and a miss alike.
 *
 * Must run under the caller's RCU read lock, like any traversal.
 */
#ifdef FEATURE_FT_FAULT_INJECT
extern long cds_ft_fault_rekey_countdown;
#endif

/*
 * Test-only: force ONE coherence check to report a MISS.  A concurrent in-trie
 * rekey which commits during the try would do the same.
 * The point lookups and the relational lookups share this helper.  So a
 * single knob (cds_ft_fault_rekey_countdown) arms whichever check runs next.
 * Self-clearing,
 * so it cannot livelock the retry loop it exists to exercise.  Compiles to a
 * constant false without FEATURE_FT_FAULT_INJECT.
 */
static inline_lookup
bool ft_rekey_fault_miss(void)
{
#ifdef FEATURE_FT_FAULT_INJECT
	if (caa_unlikely(cds_ft_fault_rekey_countdown >= 0)) {
		if (cds_ft_fault_rekey_countdown == 0) {
			cds_ft_fault_rekey_countdown = -1;
			return true;
		}
		cds_ft_fault_rekey_countdown--;
	}
#endif
	return false;
}

#if defined(DEBUG_RCU) || defined(CONFIG_RCU_DEBUG)
/*
 * Test hook (_cds_ft_debug_two_descents_set_hook): called at the end of each
 * try of a coherent lookup or of a rank query, before it checks the move count
 * (ft_lookup_try_ok, ft_rank_pass_ok).  A test uses it to commit a change on
 * the path there.  NULL: no hook.
 */
static void (*ft_two_descents_hook)(struct cds_ft *ft);

/*
 * Test hook (_cds_ft_debug_coherent_entry_set_hook): called once by
 * ft_lookup_in_tries, ft_ineq_in_tries, ft_rank_run, ft_rank_skip_run and
 * ft_count_prefix_run, when they found a move in flight.  It runs before their
 * first read of the move count.  A test uses it to lower the gate there.
 * NULL: no hook.
 */
static void (*ft_coherent_entry_hook)(struct cds_ft *ft);
#endif

/*
 * End the try @t of a coherent lookup.  Return true if its result stands: no
 * rekey committed during it, and its descent (@wit) did not tear.
 */
static inline
bool ft_lookup_try_ok(struct cds_ft *ft, const struct ft_move_try *t,
		const struct ft_visit_witness *wit)
{
#if defined(DEBUG_RCU) || defined(CONFIG_RCU_DEBUG)
	if (caa_unlikely(ft_two_descents_hook != NULL))
		ft_two_descents_hook(ft);
#endif
	/*
	 * Fault injection last: it must not consume its countdown on a try
	 * which failed anyway.
	 */
	return ft_move_try_ok(ft, t) && !wit->torn && !ft_rekey_fault_miss();
}

/*
 * A lookup during a move.  It runs in tries.  A try is one descent, between two
 * reads of the move count (see THE MOVE COUNT).  It fails if a rekey committed
 * during it, or if the descent tore.  The descent of the last try populates
 * @iter, as a single descent does.
 *
 * An insert or a remove does not make a try fail.  One descent beside point
 * writers is what a lookup runs with no move in flight.
 *
 * So the lookup takes no lock and waits for nobody.  After some failed tries,
 * it takes a hold (ft_move_tries), and then at most FT_REKEY_HOLD_CAP rekeys
 * can commit before it returns.
 *
 * @tracking selects the exact, partial or longest-match descent.  The
 * match length and node of a partial or longest-match descent go to
 * @match_len and @match_node.  @descend_cand selects the candidate
 * descent, which skips the key compares at compressed nodes.
 */
static
enum cds_ft_status ft_lookup_in_tries(struct cds_ft *ft,
		const uint8_t *key, size_t key_len, size_t key_readable_pad,
		struct cds_ft_node **result_node, struct cds_ft_iter *iter,
		enum ft_prefix_tracking tracking, size_t *match_len,
		struct cds_ft_node **match_node, bool descend_cand,
		bool skip_compressed)
{
	struct cds_ft_node *n, *m;
	struct ft_visit_witness wit;
	struct ft_move_tries mt;
	struct ft_move_try t;
	enum cds_ft_status st;
	size_t len;

	CDS_FT_ASSERT_RCU_READ_LOCKED(ft);
#if defined(DEBUG_RCU) || defined(CONFIG_RCU_DEBUG)
	if (caa_unlikely(ft_coherent_entry_hook != NULL))
		ft_coherent_entry_hook(ft);
#endif
	ft_move_tries_begin(&mt);
	for (;;) {
		n = m = NULL;
		len = 0;
		ft_move_try_begin(ft, &t);
		ft_witness_init_try(&wit, &t);
		st = do_cds_ft_lookup_wit(ft, key, key_len,
				key_readable_pad, &n, iter, tracking, &len,
				&m, &wit, descend_cand, skip_compressed);
		if (caa_likely(ft_lookup_try_ok(ft, &t, &wit)))
			break;
		(void) ft_move_try_failed(ft, &mt);
	}
	ft_move_tries_end(ft, &mt);
	if (result_node)
		*result_node = n;
	if (match_len)
		*match_len = len;
	if (match_node)
		*match_node = m;
	return st;
}

/*
 * REKEY-coherent exact lookup specializations.  They are installed on
 * ft->lookup_key_fn in place of ft_lookup_precise_{sc,nosc} when
 * ft->rekey_coherence.  Fast mode tail-calls the ordinary specialization.  So
 * with no move in flight this costs the gate load and nothing else.
 * Otherwise they run in tries, as above.  Not in the hot .text cluster.
 * They are real symbols (fn-ptr targets), so not inlined.
 */
static
enum cds_ft_status ft_lookup_precise_coherent_sc(struct cds_ft *ft,
		const uint8_t *key, size_t key_len, size_t key_readable_pad,
		struct cds_ft_node **result_node)
{
	if (caa_likely(!ft_move_active(ft)))
		return ft_lookup_precise_sc(ft, key, key_len, key_readable_pad,
				result_node);
	key_len = ft_key_len(ft, key_len);
	if (!valid_key_len(ft, key_len))
		return ft_lookup_key_len_error(result_node);
	CDS_FT_SCOPED_READER(ft);
	return ft_lookup_in_tries(ft, key, key_len, key_readable_pad,
			result_node, NULL, FT_PREFIX_TRACK_NONE, NULL, NULL,
			false, true);
}

static
enum cds_ft_status ft_lookup_precise_coherent_nosc(struct cds_ft *ft,
		const uint8_t *key, size_t key_len, size_t key_readable_pad,
		struct cds_ft_node **result_node)
{
	if (caa_likely(!ft_move_active(ft)))
		return ft_lookup_precise_nosc(ft, key, key_len, key_readable_pad,
				result_node);
	key_len = ft_key_len(ft, key_len);
	if (!valid_key_len(ft, key_len))
		return ft_lookup_key_len_error(result_node);
	CDS_FT_SCOPED_READER(ft);
	return ft_lookup_in_tries(ft, key, key_len, key_readable_pad,
			result_node, NULL, FT_PREFIX_TRACK_NONE, NULL, NULL,
			false, false);
}

#ifdef FEATURE_FT_KEY_MAP
/*
 * Non-identity key_map REKEY-coherent exact lookup.  Remap once, then run the
 * lookup in tries.  It takes ordinal bytes, like every internal descent.
 */
static
enum cds_ft_status ft_lookup_key_coherent_nonidentity(struct cds_ft *ft,
		const uint8_t *key, size_t key_len, size_t key_readable_pad,
		struct cds_ft_node **result_node)
{
	uint8_t ordinals[FT_MAX_KEY_LEN];

	if (caa_likely(!ft_move_active(ft)))
		return ft_lookup_key_nonidentity(ft, key, key_len,
				key_readable_pad, result_node);
	(void) key_readable_pad;
	key_len = ft_key_len(ft, key_len);
	if (!valid_key_len(ft, key_len))
		return ft_lookup_key_len_error(result_node);
	CDS_FT_SCOPED_READER(ft);
	ft_key_to_ordinals(ordinals, key, key_len, &ft->group->key_map);
	return ft_lookup_in_tries(ft, ordinals, key_len,
			FT_KEY_READABLE_PAD, result_node, NULL,
			FT_PREFIX_TRACK_NONE, NULL, NULL,
			false, ft_group_skip_compressed(ft->group));
}
#endif /* FEATURE_FT_KEY_MAP */

enum cds_ft_status cds_ft_eager_lookup_key(struct cds_ft *ft,
		const uint8_t *key, size_t _key_len, size_t _key_readable_pad,
		struct cds_ft_node **result_node)
{
	return (*ft->lookup_key_fn)(ft, key, _key_len,
			_key_readable_pad, result_node);
}

/*
 * REKEY-coherent candidate lookup specializations, installed on
 * ft->lookup_candidate_key_fn when ft->rekey_coherence.  With no move in
 * flight, they call the plain specialization.  Otherwise they run the
 * lookup in tries, in candidate mode (ft_lookup_in_tries()).
 */
static
enum cds_ft_status ft_lookup_cand_coherent_sc(struct cds_ft *ft,
		const uint8_t *key, size_t key_len, size_t key_readable_pad,
		struct cds_ft_node **result_node)
{
	if (caa_likely(!ft_move_active(ft)))
		return ft_lookup_cand_sc(ft, key, key_len, key_readable_pad,
				result_node);
	key_len = ft_key_len(ft, key_len);
	if (!valid_key_len(ft, key_len))
		return ft_lookup_key_len_error(result_node);
	CDS_FT_SCOPED_READER(ft);
	return ft_lookup_in_tries(ft, key, key_len, key_readable_pad,
			result_node, NULL, FT_PREFIX_TRACK_NONE, NULL, NULL,
			true, true);
}

static
enum cds_ft_status ft_lookup_cand_coherent_nosc(struct cds_ft *ft,
		const uint8_t *key, size_t key_len, size_t key_readable_pad,
		struct cds_ft_node **result_node)
{
	if (caa_likely(!ft_move_active(ft)))
		return ft_lookup_cand_nosc(ft, key, key_len, key_readable_pad,
				result_node);
	key_len = ft_key_len(ft, key_len);
	if (!valid_key_len(ft, key_len))
		return ft_lookup_key_len_error(result_node);
	CDS_FT_SCOPED_READER(ft);
	return ft_lookup_in_tries(ft, key, key_len, key_readable_pad,
			result_node, NULL, FT_PREFIX_TRACK_NONE, NULL, NULL,
			true, false);
}

#ifdef FEATURE_FT_KEY_MAP
static
enum cds_ft_status ft_lookup_candidate_key_coherent_nonidentity(
		struct cds_ft *ft, const uint8_t *key, size_t key_len,
		size_t key_readable_pad, struct cds_ft_node **result_node)
{
	uint8_t ordinals[FT_MAX_KEY_LEN];

	if (caa_likely(!ft_move_active(ft)))
		return ft_lookup_candidate_key_nonidentity(ft, key, key_len,
				key_readable_pad, result_node);
	key_len = ft_key_len(ft, key_len);
	if (!valid_key_len(ft, key_len))
		return ft_lookup_key_len_error(result_node);
	CDS_FT_SCOPED_READER(ft);
	ft_key_to_ordinals(ordinals, key, key_len, &ft->group->key_map);
	return ft_lookup_in_tries(ft, ordinals, key_len,
			FT_KEY_READABLE_PAD, result_node, NULL,
			FT_PREFIX_TRACK_NONE, NULL, NULL, true,
			ft_group_skip_compressed(ft->group));
}
#endif /* FEATURE_FT_KEY_MAP */

/*
 * cds_ft_lookup_candidate_key - Fast candidate lookup.
 *
 * Skips key comparison at compressed nodes during traversal,
 * returning a candidate node that may not be an exact match.
 * The caller MUST verify the returned node's key matches the
 * lookup key.  If it does not match, the key is not in the trie.
 *
 * This is faster than cds_ft_eager_lookup_key for workloads with long
 * compressed paths (e.g. reverse DNS, file paths).  It eliminates
 * per-node key comparisons and does a single verification at the end
 * instead.
 */
FT_LOOKUP_DISPATCH("lookup_candidate_key")
enum cds_ft_status cds_ft_lookup_candidate_key(struct cds_ft *ft,
		const uint8_t *key, size_t _key_len, size_t _key_readable_pad,
		struct cds_ft_node **result_node)
{
	return (*ft->lookup_candidate_key_fn)(ft, key, _key_len,
			_key_readable_pad, result_node);
}

/*
 * Specialized iter-form lookup inners.  iter is always non-NULL on
 * this path: path tracking is the whole point of the iter API.  So
 * each inner bakes that into the wrapper call along with the
 * (descend_cand, skip_compressed) pair.  iter already holds
 * ordinals-mapped key bytes, so there is no non-identity branch on
 * this path.  See cds_ft_iter_set_key: non-identity key_map remapping
 * happens at iter-set time, not at lookup time.
 */
static FT_LOOKUP_FAST_PATH("lookup")
enum cds_ft_status ft_lookup_iter_precise_sc(struct cds_ft *ft,
		struct cds_ft_iter *iter)
{
	enum cds_ft_status status;
	CDS_FT_SCOPED_READER(ft);
	FT_TP_ITER_KEY(lookup_enter, iter);
	status = do_cds_ft_lookup_nodc_sc(ft, iter_key(iter), iter->key_len,
			FT_KEY_READABLE_PAD, NULL, iter,
			FT_PREFIX_TRACK_NONE, NULL, NULL);
	FT_TP(lookup_exit, (int) status);
	return status;
}

static FT_LOOKUP_SLOW_PATH("lookup")
enum cds_ft_status ft_lookup_iter_precise_nosc(struct cds_ft *ft,
		struct cds_ft_iter *iter)
{
	enum cds_ft_status status;
	CDS_FT_SCOPED_READER(ft);
	FT_TP_ITER_KEY(lookup_enter, iter);
	status = do_cds_ft_lookup_nodc_nosc(ft, iter_key(iter), iter->key_len,
			FT_KEY_READABLE_PAD, NULL, iter,
			FT_PREFIX_TRACK_NONE, NULL, NULL);
	FT_TP(lookup_exit, (int) status);
	return status;
}

/*
 * REKEY-coherent iterator EXACT lookup (installed on ft->lookup_iter_fn when
 * ft->rekey_coherence): the iter-form sibling of ft_lookup_precise_coherent_*.
 * The search key is SNAPSHOTTED first.  The descent's epilogue
 * (iter_auto_invalidate_cache, UNCACHED mode) may materialize the FOUND leaf's
 * key into iter_key(iter).  Without the snapshot, a second try would
 * run with the wrong key.  The exact iter descent always top-descends from
 * the root: it has no cross-call cache path, unlike the inequality descent.
 * So re-calling it is a clean fresh descent.
 */
static
enum cds_ft_status ft_lookup_iter_precise_coherent_sc(struct cds_ft *ft,
		struct cds_ft_iter *iter)
{
	uint8_t search[FT_MAX_KEY_LEN];
	enum cds_ft_status status;
	size_t klen = iter->key_len;

	/*
	 * The coherent path copies the key to a stack buffer of the maximum
	 * length.  Send a length which does not fit to the plain descent,
	 * which refuses it.
	 */
	if (caa_likely(!ft_move_active(ft)) ||
			caa_unlikely(!valid_key_len(ft, klen)))
		return ft_lookup_iter_precise_sc(ft, iter);
	CDS_FT_SCOPED_READER(ft);
	FT_TP_ITER_KEY(lookup_enter, iter);
	memcpy(search, iter_key(iter), klen);
	status = ft_lookup_in_tries(ft, search, klen, FT_KEY_READABLE_PAD,
			NULL, iter, FT_PREFIX_TRACK_NONE, NULL, NULL, false, true);
	ft_iter_carry_key(iter);
	FT_TP(lookup_exit, (int) status);
	return status;
}

static
enum cds_ft_status ft_lookup_iter_precise_coherent_nosc(struct cds_ft *ft,
		struct cds_ft_iter *iter)
{
	uint8_t search[FT_MAX_KEY_LEN];
	enum cds_ft_status status;
	size_t klen = iter->key_len;

	/*
	 * The coherent path copies the key to a stack buffer of the maximum
	 * length.  Send a length which does not fit to the plain descent,
	 * which refuses it.
	 */
	if (caa_likely(!ft_move_active(ft)) ||
			caa_unlikely(!valid_key_len(ft, klen)))
		return ft_lookup_iter_precise_nosc(ft, iter);
	CDS_FT_SCOPED_READER(ft);
	FT_TP_ITER_KEY(lookup_enter, iter);
	memcpy(search, iter_key(iter), klen);
	status = ft_lookup_in_tries(ft, search, klen, FT_KEY_READABLE_PAD,
			NULL, iter, FT_PREFIX_TRACK_NONE, NULL, NULL, false, false);
	ft_iter_carry_key(iter);
	FT_TP(lookup_exit, (int) status);
	return status;
}

FT_LOOKUP_DISPATCH("lookup")
enum cds_ft_status cds_ft_lookup(struct cds_ft *ft,
		struct cds_ft_iter *iter)
{
	ft_iter_assert_bound(ft, iter);
	ft_iter_note_gate(ft, iter);
	if (!ft_iter_current_key_at_front(iter))
		return ft_lookup_from_moved_key(ft, iter, ft->lookup_iter_fn);
	return (*ft->lookup_iter_fn)(ft, iter);
}

/*
 * Specialized partial_key inners (tracking=PARTIAL, identity key_map).
 * Always precise descent (descend_cand=false) because partial-match
 * needs per-step compressed verification.
 */
static FT_LOOKUP_FAST_PATH("lookup_partial_key")
enum cds_ft_status ft_lookup_partial_key_sc(struct cds_ft *ft,
		const uint8_t *key, size_t _key_len, size_t *match_len,
		struct cds_ft_node **result_node)
{
	struct cds_ft_node *partial_node = NULL;
	size_t partial_len = 0;
	size_t key_len = ft_key_len(ft, _key_len);

	if (!valid_key_len(ft, key_len)) {
		*match_len = 0;
		*result_node = NULL;
		return CDS_FT_STATUS_INVALID_ARGUMENT_ERROR;
	}
	CDS_FT_SCOPED_READER(ft);
	do_cds_ft_lookup_nodc_sc(ft, key, key_len, 0, NULL, NULL,
			FT_PREFIX_TRACK_PARTIAL, &partial_len, &partial_node);
	*match_len = partial_len;
	*result_node = partial_node;
	return partial_node ? CDS_FT_STATUS_OK : CDS_FT_STATUS_NOT_FOUND;
}

static FT_LOOKUP_SLOW_PATH("lookup_partial_key")
enum cds_ft_status ft_lookup_partial_key_nosc(struct cds_ft *ft,
		const uint8_t *key, size_t _key_len, size_t *match_len,
		struct cds_ft_node **result_node)
{
	struct cds_ft_node *partial_node = NULL;
	size_t partial_len = 0;
	size_t key_len = ft_key_len(ft, _key_len);

	if (!valid_key_len(ft, key_len)) {
		*match_len = 0;
		*result_node = NULL;
		return CDS_FT_STATUS_INVALID_ARGUMENT_ERROR;
	}
	CDS_FT_SCOPED_READER(ft);
	do_cds_ft_lookup_nodc_nosc(ft, key, key_len, 0, NULL, NULL,
			FT_PREFIX_TRACK_PARTIAL, &partial_len, &partial_node);
	*match_len = partial_len;
	*result_node = partial_node;
	return partial_node ? CDS_FT_STATUS_OK : CDS_FT_STATUS_NOT_FOUND;
}

/*
 * Non-identity key_map fallback for partial_key.  Routes through
 * the generic do_cds_ft_lookup dispatcher because non-identity is
 * rare; ordinals[] is allocated on stack inside this fn so
 * call/return overhead is acceptable.
 */
#ifdef FEATURE_FT_KEY_MAP
static FT_LOOKUP_SLOW_PATH("lookup_partial_key")
enum cds_ft_status ft_lookup_partial_key_nonidentity(struct cds_ft *ft,
		const uint8_t *key, size_t _key_len, size_t *match_len,
		struct cds_ft_node **result_node)
{
	struct cds_ft_node *partial_node = NULL;
	size_t partial_len = 0;
	size_t key_len = ft_key_len(ft, _key_len);
	uint8_t ordinals[FT_MAX_KEY_LEN];

	if (!valid_key_len(ft, key_len)) {
		*match_len = 0;
		*result_node = NULL;
		return CDS_FT_STATUS_INVALID_ARGUMENT_ERROR;
	}
	CDS_FT_SCOPED_READER(ft);
	ft_key_to_ordinals(ordinals, key, key_len, &ft->group->key_map);
	do_cds_ft_lookup(ft, ordinals, key_len, 0, NULL, NULL,
			FT_PREFIX_TRACK_PARTIAL, &partial_len, &partial_node,
			false);
	*match_len = partial_len;
	*result_node = partial_node;
	return partial_node ? CDS_FT_STATUS_OK : CDS_FT_STATUS_NOT_FOUND;
}
#endif /* FEATURE_FT_KEY_MAP */

/*
 * The REKEY-coherent partial_key entry points, installed on
 * ft->lookup_partial_key_fn when ft->rekey_coherence.  With no move in
 * flight, they call the plain specialization.  Otherwise they run the
 * lookup in tries with partial tracking.  The caller of the helper has
 * resolved and checked @key_len, and holds the read lock.
 */
static
enum cds_ft_status ft_lookup_partial_key_in_tries(struct cds_ft *ft,
		const uint8_t *key, size_t key_len, size_t *match_len,
		struct cds_ft_node **result_node, bool skip_compressed)
{
	struct cds_ft_node *partial_node = NULL;
	size_t partial_len = 0;

	ft_lookup_in_tries(ft, key, key_len, 0, NULL, NULL,
			FT_PREFIX_TRACK_PARTIAL, &partial_len, &partial_node,
			false, skip_compressed);
	*match_len = partial_len;
	*result_node = partial_node;
	return partial_node ? CDS_FT_STATUS_OK : CDS_FT_STATUS_NOT_FOUND;
}

static
enum cds_ft_status ft_lookup_partial_key_coherent_sc(struct cds_ft *ft,
		const uint8_t *key, size_t _key_len, size_t *match_len,
		struct cds_ft_node **result_node)
{
	size_t key_len;

	if (caa_likely(!ft_move_active(ft)))
		return ft_lookup_partial_key_sc(ft, key, _key_len, match_len,
				result_node);
	key_len = ft_key_len(ft, _key_len);
	if (!valid_key_len(ft, key_len)) {
		*match_len = 0;
		*result_node = NULL;
		return CDS_FT_STATUS_INVALID_ARGUMENT_ERROR;
	}
	CDS_FT_SCOPED_READER(ft);
	return ft_lookup_partial_key_in_tries(ft, key, key_len, match_len,
			result_node, true);
}

static
enum cds_ft_status ft_lookup_partial_key_coherent_nosc(struct cds_ft *ft,
		const uint8_t *key, size_t _key_len, size_t *match_len,
		struct cds_ft_node **result_node)
{
	size_t key_len;

	if (caa_likely(!ft_move_active(ft)))
		return ft_lookup_partial_key_nosc(ft, key, _key_len, match_len,
				result_node);
	key_len = ft_key_len(ft, _key_len);
	if (!valid_key_len(ft, key_len)) {
		*match_len = 0;
		*result_node = NULL;
		return CDS_FT_STATUS_INVALID_ARGUMENT_ERROR;
	}
	CDS_FT_SCOPED_READER(ft);
	return ft_lookup_partial_key_in_tries(ft, key, key_len, match_len,
			result_node, false);
}

#ifdef FEATURE_FT_KEY_MAP
static
enum cds_ft_status ft_lookup_partial_key_coherent_nonidentity(
		struct cds_ft *ft, const uint8_t *key, size_t _key_len,
		size_t *match_len, struct cds_ft_node **result_node)
{
	uint8_t ordinals[FT_MAX_KEY_LEN];
	size_t key_len;

	if (caa_likely(!ft_move_active(ft)))
		return ft_lookup_partial_key_nonidentity(ft, key, _key_len,
				match_len, result_node);
	key_len = ft_key_len(ft, _key_len);
	if (!valid_key_len(ft, key_len)) {
		*match_len = 0;
		*result_node = NULL;
		return CDS_FT_STATUS_INVALID_ARGUMENT_ERROR;
	}
	CDS_FT_SCOPED_READER(ft);
	ft_key_to_ordinals(ordinals, key, key_len, &ft->group->key_map);
	return ft_lookup_partial_key_in_tries(ft, ordinals, key_len,
			match_len, result_node,
			ft_group_skip_compressed(ft->group));
}
#endif /* FEATURE_FT_KEY_MAP */

FT_LOOKUP_DISPATCH("lookup_partial_key")
enum cds_ft_status cds_ft_lookup_partial_key(struct cds_ft *ft,
		const uint8_t *key, size_t _key_len, size_t *match_len,
		struct cds_ft_node **result_node)
{
	return (*ft->lookup_partial_key_fn)(ft, key, _key_len, match_len,
			result_node);
}

/*
 * Helper: write the partial descent's result back into @iter.
 */
static inline
enum cds_ft_status ft_lookup_partial_iter_finish(enum cds_ft_status status,
		size_t partial_len, struct cds_ft_node *partial_node,
		struct cds_ft_iter *iter)
{
	if (caa_unlikely(status < 0)) {
		/* The descent refused the key. */
		iter->node = NULL;
		iter->status = status;
		return status;
	}
	iter->node = partial_node;
	iter->key_len = partial_len;
	iter->path_len = partial_len + 1;
	iter->status = partial_node ? CDS_FT_STATUS_OK : CDS_FT_STATUS_NOT_FOUND;
	return iter->status;
}

/*
 * Specialized partial (iter form) inners.  Same as lookup_iter_*
 * but with tracking=PARTIAL and the post-descent iter override.
 */
static FT_LOOKUP_FAST_PATH("lookup_partial")
enum cds_ft_status ft_lookup_partial_iter_sc(struct cds_ft *ft,
		struct cds_ft_iter *iter)
{
	struct cds_ft_node *partial_node = NULL;
	enum cds_ft_status status;
	size_t partial_len = 0;

	CDS_FT_SCOPED_READER(ft);
	status = do_cds_ft_lookup_nodc_sc(ft, iter_key(iter), iter->key_len,
			FT_KEY_READABLE_PAD, NULL, iter,
			FT_PREFIX_TRACK_PARTIAL, &partial_len, &partial_node);
	return ft_lookup_partial_iter_finish(status, partial_len, partial_node,
			iter);
}

static FT_LOOKUP_SLOW_PATH("lookup_partial")
enum cds_ft_status ft_lookup_partial_iter_nosc(struct cds_ft *ft,
		struct cds_ft_iter *iter)
{
	struct cds_ft_node *partial_node = NULL;
	enum cds_ft_status status;
	size_t partial_len = 0;

	CDS_FT_SCOPED_READER(ft);
	status = do_cds_ft_lookup_nodc_nosc(ft, iter_key(iter), iter->key_len,
			FT_KEY_READABLE_PAD, NULL, iter,
			FT_PREFIX_TRACK_PARTIAL, &partial_len, &partial_node);
	return ft_lookup_partial_iter_finish(status, partial_len, partial_node,
			iter);
}

/*
 * REKEY-coherent partial (iter form), installed on
 * ft->lookup_partial_iter_fn when ft->rekey_coherence.  The search key is
 * copied first, as in ft_lookup_iter_precise_coherent_sc: a descent may
 * write the found key into iter_key(iter).  The entry points send a
 * length which does not fit the copy to the plain descent, which
 * refuses it.
 */
static
enum cds_ft_status ft_lookup_partial_iter_in_tries(struct cds_ft *ft,
		struct cds_ft_iter *iter, bool skip_compressed)
{
	uint8_t search[FT_MAX_KEY_LEN];
	struct cds_ft_node *partial_node = NULL;
	enum cds_ft_status status;
	size_t klen = iter->key_len;
	size_t partial_len = 0;

	CDS_FT_SCOPED_READER(ft);
	memcpy(search, iter_key(iter), klen);
	status = ft_lookup_in_tries(ft, search, klen,
			FT_KEY_READABLE_PAD, NULL, iter,
			FT_PREFIX_TRACK_PARTIAL, &partial_len, &partial_node,
			false, skip_compressed);
	status = ft_lookup_partial_iter_finish(status, partial_len,
			partial_node, iter);
	ft_iter_carry_key(iter);
	return status;
}

static
enum cds_ft_status ft_lookup_partial_iter_coherent_sc(struct cds_ft *ft,
		struct cds_ft_iter *iter)
{
	if (caa_likely(!ft_move_active(ft)) ||
			caa_unlikely(!valid_key_len(ft, iter->key_len)))
		return ft_lookup_partial_iter_sc(ft, iter);
	return ft_lookup_partial_iter_in_tries(ft, iter, true);
}

static
enum cds_ft_status ft_lookup_partial_iter_coherent_nosc(struct cds_ft *ft,
		struct cds_ft_iter *iter)
{
	if (caa_likely(!ft_move_active(ft)) ||
			caa_unlikely(!valid_key_len(ft, iter->key_len)))
		return ft_lookup_partial_iter_nosc(ft, iter);
	return ft_lookup_partial_iter_in_tries(ft, iter, false);
}

FT_LOOKUP_DISPATCH("lookup_partial")
enum cds_ft_status cds_ft_lookup_partial(struct cds_ft *ft,
		struct cds_ft_iter *iter)
{
	ft_iter_assert_bound(ft, iter);
	ft_iter_note_gate(ft, iter);
	if (!ft_iter_current_key_at_front(iter))
		return ft_lookup_from_moved_key(ft, iter, ft->lookup_partial_iter_fn);
	return (*ft->lookup_partial_iter_fn)(ft, iter);
}

/*
 * Helper: derive the public-API return value for longest_match
 * from the descent result.  Sets *match_len / *result_node and
 * returns CDS_FT_STATUS_OK / INTERNAL_MATCH, NOT_FOUND for an empty
 * trie, or a negative status when the descent itself failed.
 */
static inline
enum cds_ft_status ft_lookup_longest_match_key_finish(
		enum cds_ft_status ret,
		size_t longest_len, struct cds_ft_node *match_node,
		size_t *match_len, struct cds_ft_node **result_node)
{
	if (ret < 0) {
		*match_len = 0;
		*result_node = NULL;
		return ret;
	}
	if (longest_len == FT_MATCH_LEN_NONE) {
		*match_len = 0;
		*result_node = NULL;
		return CDS_FT_STATUS_NOT_FOUND;
	}
	*match_len = longest_len;
	*result_node = match_node;
	return match_node ? CDS_FT_STATUS_OK : CDS_FT_STATUS_INTERNAL_MATCH;
}

static FT_LOOKUP_FAST_PATH("lookup_longest_match_key")
enum cds_ft_status ft_lookup_longest_match_key_sc(struct cds_ft *ft,
		const uint8_t *key, size_t _key_len, size_t *match_len,
		struct cds_ft_node **result_node)
{
	struct cds_ft_node *match_node = NULL;
	size_t longest_len = 0;
	enum cds_ft_status ret;
	size_t key_len = ft_key_len(ft, _key_len);

	if (!valid_key_len(ft, key_len)) {
		*match_len = 0;
		*result_node = NULL;
		return CDS_FT_STATUS_INVALID_ARGUMENT_ERROR;
	}
	CDS_FT_SCOPED_READER(ft);
	ret = do_cds_ft_lookup_nodc_sc(ft, key, key_len, 0, NULL, NULL,
			FT_PREFIX_TRACK_LONGEST, &longest_len, &match_node);
	return ft_lookup_longest_match_key_finish(ret, longest_len,
			match_node, match_len, result_node);
}

static FT_LOOKUP_SLOW_PATH("lookup_longest_match_key")
enum cds_ft_status ft_lookup_longest_match_key_nosc(struct cds_ft *ft,
		const uint8_t *key, size_t _key_len, size_t *match_len,
		struct cds_ft_node **result_node)
{
	struct cds_ft_node *match_node = NULL;
	size_t longest_len = 0;
	enum cds_ft_status ret;
	size_t key_len = ft_key_len(ft, _key_len);

	if (!valid_key_len(ft, key_len)) {
		*match_len = 0;
		*result_node = NULL;
		return CDS_FT_STATUS_INVALID_ARGUMENT_ERROR;
	}
	CDS_FT_SCOPED_READER(ft);
	ret = do_cds_ft_lookup_nodc_nosc(ft, key, key_len, 0, NULL, NULL,
			FT_PREFIX_TRACK_LONGEST, &longest_len, &match_node);
	return ft_lookup_longest_match_key_finish(ret, longest_len,
			match_node, match_len, result_node);
}

#ifdef FEATURE_FT_KEY_MAP
static FT_LOOKUP_SLOW_PATH("lookup_longest_match_key")
enum cds_ft_status ft_lookup_longest_match_key_nonidentity(struct cds_ft *ft,
		const uint8_t *key, size_t _key_len, size_t *match_len,
		struct cds_ft_node **result_node)
{
	struct cds_ft_node *match_node = NULL;
	size_t longest_len = 0;
	enum cds_ft_status ret;
	size_t key_len = ft_key_len(ft, _key_len);
	uint8_t ordinals[FT_MAX_KEY_LEN];

	if (!valid_key_len(ft, key_len)) {
		*match_len = 0;
		*result_node = NULL;
		return CDS_FT_STATUS_INVALID_ARGUMENT_ERROR;
	}
	CDS_FT_SCOPED_READER(ft);
	ft_key_to_ordinals(ordinals, key, key_len, &ft->group->key_map);
	ret = do_cds_ft_lookup(ft, ordinals, key_len, 0, NULL, NULL,
			FT_PREFIX_TRACK_LONGEST, &longest_len, &match_node, false);
	return ft_lookup_longest_match_key_finish(ret, longest_len,
			match_node, match_len, result_node);
}
#endif /* FEATURE_FT_KEY_MAP */

/*
 * REKEY-coherent longest_match_key (installed on
 * ft->lookup_longest_match_key_fn when ft->rekey_coherence).  Same shape
 * as the coherent partial_key above, with longest-match tracking.
 */
static
enum cds_ft_status ft_lookup_longest_match_key_in_tries(struct cds_ft *ft,
		const uint8_t *key, size_t key_len, size_t *match_len,
		struct cds_ft_node **result_node, bool skip_compressed)
{
	struct cds_ft_node *match_node = NULL;
	size_t longest_len = 0;
	enum cds_ft_status ret;

	ret = ft_lookup_in_tries(ft, key, key_len, 0, NULL, NULL,
			FT_PREFIX_TRACK_LONGEST, &longest_len, &match_node,
			false, skip_compressed);
	return ft_lookup_longest_match_key_finish(ret, longest_len,
			match_node, match_len, result_node);
}

static
enum cds_ft_status ft_lookup_longest_match_key_coherent_sc(struct cds_ft *ft,
		const uint8_t *key, size_t _key_len, size_t *match_len,
		struct cds_ft_node **result_node)
{
	size_t key_len;

	if (caa_likely(!ft_move_active(ft)))
		return ft_lookup_longest_match_key_sc(ft, key, _key_len,
				match_len, result_node);
	key_len = ft_key_len(ft, _key_len);
	if (!valid_key_len(ft, key_len)) {
		*match_len = 0;
		*result_node = NULL;
		return CDS_FT_STATUS_INVALID_ARGUMENT_ERROR;
	}
	CDS_FT_SCOPED_READER(ft);
	return ft_lookup_longest_match_key_in_tries(ft, key, key_len,
			match_len, result_node, true);
}

static
enum cds_ft_status ft_lookup_longest_match_key_coherent_nosc(
		struct cds_ft *ft, const uint8_t *key, size_t _key_len,
		size_t *match_len, struct cds_ft_node **result_node)
{
	size_t key_len;

	if (caa_likely(!ft_move_active(ft)))
		return ft_lookup_longest_match_key_nosc(ft, key, _key_len,
				match_len, result_node);
	key_len = ft_key_len(ft, _key_len);
	if (!valid_key_len(ft, key_len)) {
		*match_len = 0;
		*result_node = NULL;
		return CDS_FT_STATUS_INVALID_ARGUMENT_ERROR;
	}
	CDS_FT_SCOPED_READER(ft);
	return ft_lookup_longest_match_key_in_tries(ft, key, key_len,
			match_len, result_node, false);
}

#ifdef FEATURE_FT_KEY_MAP
static
enum cds_ft_status ft_lookup_longest_match_key_coherent_nonidentity(
		struct cds_ft *ft, const uint8_t *key, size_t _key_len,
		size_t *match_len, struct cds_ft_node **result_node)
{
	uint8_t ordinals[FT_MAX_KEY_LEN];
	size_t key_len;

	if (caa_likely(!ft_move_active(ft)))
		return ft_lookup_longest_match_key_nonidentity(ft, key,
				_key_len, match_len, result_node);
	key_len = ft_key_len(ft, _key_len);
	if (!valid_key_len(ft, key_len)) {
		*match_len = 0;
		*result_node = NULL;
		return CDS_FT_STATUS_INVALID_ARGUMENT_ERROR;
	}
	CDS_FT_SCOPED_READER(ft);
	ft_key_to_ordinals(ordinals, key, key_len, &ft->group->key_map);
	return ft_lookup_longest_match_key_in_tries(ft, ordinals, key_len,
			match_len, result_node,
			ft_group_skip_compressed(ft->group));
}
#endif /* FEATURE_FT_KEY_MAP */

FT_LOOKUP_DISPATCH("lookup_longest_match_key")
enum cds_ft_status cds_ft_lookup_longest_match_key(struct cds_ft *ft,
		const uint8_t *key, size_t _key_len, size_t *match_len,
		struct cds_ft_node **result_node)
{
	return (*ft->lookup_longest_match_key_fn)(ft, key, _key_len,
			match_len, result_node);
}

/*
 * Helper: write descent result back into iter for longest_match iter.
 */
static inline
enum cds_ft_status ft_lookup_longest_match_iter_finish(
		enum cds_ft_status ret,
		size_t longest_len, struct cds_ft_node *match_node,
		struct cds_ft_iter *iter)
{
	if (ret < 0) {
		iter->node = NULL;
		iter->status = ret;
		goto end;
	}
	if (longest_len == FT_MATCH_LEN_NONE) {
		iter->node = NULL;
		iter->status = CDS_FT_STATUS_NOT_FOUND;
		goto end;
	}
	iter->node = match_node;
	iter->key_len = longest_len;
	iter->path_len = longest_len + 1;
	iter->status = match_node ? CDS_FT_STATUS_OK : CDS_FT_STATUS_INTERNAL_MATCH;
	iter->cache_valid = true;
	iter_debug_path_snapshot(iter);
end:
	iter_auto_invalidate_cache(iter);
	return iter->status;
}

static FT_LOOKUP_FAST_PATH("lookup_longest_match")
enum cds_ft_status ft_lookup_longest_match_iter_sc(struct cds_ft *ft,
		struct cds_ft_iter *iter)
{
	struct cds_ft_node *match_node = NULL;
	size_t longest_len = 0;
	enum cds_ft_status ret;

	CDS_FT_SCOPED_READER(ft);
	ret = do_cds_ft_lookup_nodc_sc(ft, iter_key(iter), iter->key_len,
			FT_KEY_READABLE_PAD, NULL, iter,
			FT_PREFIX_TRACK_LONGEST, &longest_len, &match_node);
	return ft_lookup_longest_match_iter_finish(ret, longest_len,
			match_node, iter);
}

static FT_LOOKUP_SLOW_PATH("lookup_longest_match")
enum cds_ft_status ft_lookup_longest_match_iter_nosc(struct cds_ft *ft,
		struct cds_ft_iter *iter)
{
	struct cds_ft_node *match_node = NULL;
	size_t longest_len = 0;
	enum cds_ft_status ret;

	CDS_FT_SCOPED_READER(ft);
	ret = do_cds_ft_lookup_nodc_nosc(ft, iter_key(iter), iter->key_len,
			FT_KEY_READABLE_PAD, NULL, iter,
			FT_PREFIX_TRACK_LONGEST, &longest_len, &match_node);
	return ft_lookup_longest_match_iter_finish(ret, longest_len,
			match_node, iter);
}

/*
 * REKEY-coherent longest_match (iter form), installed on
 * ft->lookup_longest_match_iter_fn when ft->rekey_coherence.  Same shape
 * as the coherent partial iter form above.
 */
static
enum cds_ft_status ft_lookup_longest_match_iter_in_tries(
		struct cds_ft *ft, struct cds_ft_iter *iter,
		bool skip_compressed)
{
	uint8_t search[FT_MAX_KEY_LEN];
	struct cds_ft_node *match_node = NULL;
	size_t klen = iter->key_len;
	size_t longest_len = 0;
	enum cds_ft_status ret;

	CDS_FT_SCOPED_READER(ft);
	memcpy(search, iter_key(iter), klen);
	ret = ft_lookup_in_tries(ft, search, klen,
			FT_KEY_READABLE_PAD, NULL, iter,
			FT_PREFIX_TRACK_LONGEST, &longest_len, &match_node,
			false, skip_compressed);
	ret = ft_lookup_longest_match_iter_finish(ret, longest_len,
			match_node, iter);
	ft_iter_carry_key(iter);
	return ret;
}

static
enum cds_ft_status ft_lookup_longest_match_iter_coherent_sc(struct cds_ft *ft,
		struct cds_ft_iter *iter)
{
	if (caa_likely(!ft_move_active(ft)) ||
			caa_unlikely(!valid_key_len(ft, iter->key_len)))
		return ft_lookup_longest_match_iter_sc(ft, iter);
	return ft_lookup_longest_match_iter_in_tries(ft, iter, true);
}

static
enum cds_ft_status ft_lookup_longest_match_iter_coherent_nosc(
		struct cds_ft *ft, struct cds_ft_iter *iter)
{
	if (caa_likely(!ft_move_active(ft)) ||
			caa_unlikely(!valid_key_len(ft, iter->key_len)))
		return ft_lookup_longest_match_iter_nosc(ft, iter);
	return ft_lookup_longest_match_iter_in_tries(ft, iter, false);
}

FT_LOOKUP_DISPATCH("lookup_longest_match")
enum cds_ft_status cds_ft_lookup_longest_match(struct cds_ft *ft,
		struct cds_ft_iter *iter)
{
	ft_iter_assert_bound(ft, iter);
	ft_iter_note_gate(ft, iter);
	if (!ft_iter_current_key_at_front(iter))
		return ft_lookup_from_moved_key(ft, iter, ft->lookup_longest_match_iter_fn);
	return (*ft->lookup_longest_match_iter_fn)(ft, iter);
}
