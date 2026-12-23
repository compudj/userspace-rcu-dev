// SPDX-FileCopyrightText: 2012-2026 Mathieu Desnoyers <mathieu.desnoyers@efficios.com>
//
// SPDX-License-Identifier: LGPL-2.1-only

/*
 * src/fractal-trie/fractal-trie.c
 *
 * Userspace RCU library - Fractal Trie
 *
 * ===================== High-level architecture =====================
 *
 * The Fractal Trie is a concurrent, RCU-protected ordered map from
 * opaque byte keys to application-owned nodes.  Lookups and ordered
 * traversals are wait-free under the RCU read-side lock.  They run
 * concurrently with mutations.  How writers exclude each other is a group
 * attribute: by default the point updates run concurrently.
 *
 * The public contract lives in <urcu/fractal-trie.h>: semantics,
 * guarantees, locking rules and error codes.  This comment is the
 * implementation map.
 *
 * Source layout
 * -------------
 *   fractal-trie.c          core: read descent; point / range / rank
 *                           lookups; ordered iteration; insert / remove /
 *                           replace; the bulk ops; compaction.
 *   fractal-trie-internal.h struct layouts, tagged-pointer encodings, the
 *                           node-type table, and inline helpers.
 *   fractal-trie-alloc.c    the strided internal-node allocator and the
 *                           external (leaf) buddy arena.
 *   <urcu/rcu-txn-sw.h>     the single-writer atomic multi-pointer "flip"
 *                           transaction, used to commit a set of edges at
 *                           once (wrapped by ft-txn-engine.h).
 *   <urcu/rcu-txn-sw-list.h> the link node of the ordered cell list.
 *
 * Node model
 * ----------
 * Internal nodes adapt to their child density:
 *   - cascaded popcount bitmaps for small and medium fan-out;
 *   - a 256-entry "pigeon" array for dense nodes.
 * Internal nodes are sized in powers of two.  The low (tag) bits of the
 * child pointer encode the node type and configuration.  So the read
 * path dispatches with no extra load.
 *
 * External (leaf) nodes are application-owned: they embed struct
 * cds_ft_node.  Same-key duplicates form a next-linked chain off the
 * head.
 *
 * Path compression
 * ----------------
 * Single-child chains collapse into compressed (Patricia / ART-style)
 * nodes that store the shared bytes inline.
 *
 * The "skip-compressed" encoding (FEATURE_FT_SKIP_COMPRESSED) goes
 * further on 64-bit arches with free high pointer bits.  It packs the
 * skip length and the child pointer into the parent slot.  A speculative
 * descent then bypasses the compressed node's cache line entirely.
 *
 * -DNO_FEATURE_FT_COMPRESS disables compression altogether.
 *
 * Memory layout
 * -------------
 * The internal-node allocator strides item data and metadata onto
 * separate cache lines.  The read hot path touches only the dense item
 * region.  This is why resident memory overstates the cache-hot working
 * set (see fractal-trie-alloc.c).  Internal nodes are reclaimed via
 * call_rcu.
 *
 * Ordered iteration
 * -----------------
 * When enabled (the default), the library threads the duplicate-chain
 * heads into a key-ordered list of "ordinal cells".  The cells are small
 * and library-owned.  They are kept off the descent hot path.
 * cds_ft_next / cds_ft_prev and the batched cell walk step that list.
 *
 * Disabling it (cds_ft_group_attr_set_ordered_list false) links no cell
 * into a list.  Each key still has its cell, so memory use is the same.
 * Mutations are faster: an insert or a remove does not link or unlink a
 * cell, so it does not lock the keys next to it.  Ordered iteration then
 * walks the trie structure, and the batched cell walk is refused
 * (cds_ft_group_attr_set_ordered_list lists what changes).
 *
 * Read descent
 * ------------
 * There are two descent encodings per group (enum
 * cds_ft_lookup_optimization):
 *   - SPECULATIVE skips the per-node byte comparison.  It returns a
 *     candidate that the caller (or the speculative-lookup wrapper)
 *     validates.
 *   - EAGER compares exactly at each step.
 * Both return verified results.
 *
 * Inequality and rank / skip queries use per-node key counters to skip
 * whole subtrees in O(depth).
 *
 * next / prev / remove and key reconstruction go back up the trie.  They
 * follow parent back-pointers (and the cell list for ordered walks), not
 * a recorded descent path.
 *
 * Mutation and concurrency model
 * ------------------------------
 * How writers exclude each other is the group's writer sync (enum
 * cds_ft_writer_sync, documented in the header):
 *   - LOCK_FINE, the default: the point updates run concurrently, and
 *     coordinate through per-node lock-sets.  A bulk op flips the trie to
 *     its trie-wide writer lock for as long as it runs.
 *   - LOCK_COARSE: every update takes the trie-wide writer lock.
 *   - EXTERNAL_SYNC: the caller serializes the writers.
 * CDS_FT_SCOPED_WRITER is where an update enters that scheme.  No update
 * needs the caller's exclusion on a FINE or COARSE trie.
 *
 * Every change to published state follows a build-invisibly -> publish
 * -> reclaim discipline:
 *   1. Assemble a new node cluster where readers cannot reach it.
 *   2. Make it visible by a single release store.  A multi-edge commit,
 *      such as a non-empty merge, instead uses one transaction of the
 *      rcu-txn engine, which flips all affected edges at once.
 *   3. Free the displaced nodes after a grace period.
 * A reader therefore always observes a complete prior-or-result state,
 * never a partial one.  The rcu-mutation rules spell out the discipline.
 * The verify-at-mutation build option (-DFEATURE_FT_VERIFY_AT_MUTATION)
 * checks it.
 *
 * The bulk ops move or combine whole sub-tries between tries of one
 * group.  They are graft, graft-swap, detach, merge and merge_at.  Rekey
 * graft and rekey merge are their same-trie counterparts: they move a
 * sub-trie to another key within one trie.  When the destination already
 * holds keys, merge and merge_at combine the two sub-tries and commit the
 * result in one transaction.
 *
 * A trie is either exclusive or concurrent:
 *   - exclusive: no concurrent readers.  Reclaim is synchronous, and the
 *     trie can be the source of a graft, graft-swap, merge or merge_at.
 *   - concurrent: RCU readers are permitted.  Those ops refuse it as a
 *     source with CDS_FT_STATUS_BUSY_ERROR.
 *
 * Reclamation
 * -----------
 * Deferred frees go through call_rcu; a fully-drained allocator range
 * releases its pages (MADV_DONTNEED on Linux) from inside the callback.
 * cds_ft_compact relocates live nodes into dense fresh ranges to recover
 * fragmentation; the emptied ranges reclaim after a grace period.
 * ===================================================================
 */

#define _LGPL_SOURCE
#include <stdint.h>
#include <errno.h>
#include <limits.h>
#include <string.h>
#include <assert.h>
#include <endian.h>
#include <stdbool.h>
#include <sys/mman.h>
#ifdef __linux__
#include <sys/prctl.h>
#include <sys/syscall.h>
#include <unistd.h>
#endif
#include <urcu/fractal-trie.h>
#include <urcu/compiler.h>
#include <urcu/arch.h>
#include <urcu-pointer.h>
#include <urcu/uatomic.h>
#include "urcu-utils.h"
#include "compat-smp.h"	/* the root split counter: possible CPUs */

/*
 * ☠ Include this header BEFORE fractal-trie-internal.h, which pulls
 * ft-txn-engine.h.  That file defines ft_txn_record() and ft_txn_commit()
 * only when this header is included first, because they call the debug
 * instruments declared here.  In the other order the build would fail at
 * their first use.
 */
#include "ft-txn-rec-dbg.h"
/*
 * The bulk-window dump belongs to the TU that owns the FT bodies.
 * fractal-trie-alloc.c includes the same header.  Without this define it would
 * emit a second report that is permanently EMPTY.  An empty report reads
 * exactly like a configuration miss.  That is the one misread the instrument
 * exists to prevent.
 */
#define FT_BW_OWNS_DUMP
#include "fractal-trie-internal.h"

#ifdef FEATURE_FT_PROBE_REANCHOR
/*
 * Reanchor level-move coverage.
 *
 * A descent raises skip_conflict only when a reanchor lands SHALLOWER
 * (rewind != 0).  This happens because a peer chain-merge moved the encoded
 * position.  Graft and insert bail on this condition; ft-merge.h does not.
 *
 * Measured over the suite, the rewind counters read ZERO against millions of
 * reanchors.  So no test validates the existing bails, or a new one.  The
 * counters are here so that an oracle built to drive that race can say when
 * it finally does.
 */
unsigned long ft_probe_mrg_desc[3], ft_probe_mrg_conf[3];
unsigned long ft_probe_ranch[2], ft_probe_rewind[2];
unsigned long ft_probe_mspin[5];
unsigned long ft_probe_rspin[6];
unsigned long ft_probe_rspin_x[3], ft_probe_rspin_n[3];
unsigned long ft_probe_rspin_e[3][2];
static const char *const ft_probe_mrg_name[3] = { "src", "mergepoint", "dst" };
static __attribute__((destructor))
void ft_probe_mrg_report(void)
{
	unsigned int i;

	fprintf(stderr, "MRGPROBE");
	for (i = 0; i < 3; i++)
		fprintf(stderr, " %s: descents=%lu conflicts=%lu",
			ft_probe_mrg_name[i], ft_probe_mrg_desc[i],
			ft_probe_mrg_conf[i]);
	fprintf(stderr, " | reanchor compressed=%lu rewinds=%lu slot=%lu rewinds=%lu",
		ft_probe_ranch[0], ft_probe_rewind[0],
		ft_probe_ranch[1], ft_probe_rewind[1]);
	fprintf(stderr, " | mergespin ops=%lu contended=%lu (exclsrc=%lu livesrc=%lu) levelmove=%lu deepest=%lu\n",
		ft_probe_mspin[0], ft_probe_mspin[1], ft_probe_mspin[4],
		ft_probe_mspin[1] - ft_probe_mspin[4], ft_probe_mspin[2],
		ft_probe_mspin[3]);
	/*
	 * Each loop's retries are split by the contract.  The contract decides
	 * whether a persistent-handle bracket is expressible there at all:
	 *   excl = the retries that landed under it;
	 *   live = the retries that did not.
	 */
	fprintf(stderr, "RSPIN retry_merge=%lu deepest=%lu (excl=%lu live=%lu offc=%lu)"
		" | retry_attach=%lu deepest=%lu (excl=%lu live=%lu offc=%lu)"
		" | retry_swap=%lu deepest=%lu (excl=%lu live=%lu offc=%lu)\n",
		ft_probe_rspin[0], ft_probe_rspin[1],
		ft_probe_rspin_x[0], ft_probe_rspin[0] - ft_probe_rspin_x[0],
		ft_probe_rspin_n[0],
		ft_probe_rspin[2], ft_probe_rspin[3],
		ft_probe_rspin_x[1], ft_probe_rspin[2] - ft_probe_rspin_x[1],
		ft_probe_rspin_n[1],
		ft_probe_rspin[4], ft_probe_rspin[5],
		ft_probe_rspin_x[2], ft_probe_rspin[4] - ft_probe_rspin_x[2],
		ft_probe_rspin_n[2]);
	/*
	 * Slot 0 is shared by TWO loops.  Its offc cannot say which one ran,
	 * nor whether either ran at all.  Total ENTRIES per site, split by the
	 * contract, answers both.
	 */
	fprintf(stderr, "RSPIN-ENTRIES merge_subpos{oncontract=%lu offcontract=%lu}"
		" rekey_subpos{oncontract=%lu offcontract=%lu}"
		" graft_swap{oncontract=%lu offcontract=%lu}\n",
		ft_probe_rspin_e[0][1], ft_probe_rspin_e[0][0],
		ft_probe_rspin_e[1][1], ft_probe_rspin_e[1][0],
		ft_probe_rspin_e[2][1], ft_probe_rspin_e[2][0]);
}
#endif

#include "fractal-trie-trace.h"

#include "bitmap.h"

/*
 * The implementation is split into per-module units.  They are #included
 * below, in dependency order, into this single translation unit.  So the
 * compiler still inlines across module boundaries (e.g. the descent into each
 * lookup), exactly as when this was one 25k-line file.  FRACTAL_TRIE_IMPL
 * gates each unit against stray standalone inclusion.
 */
#define FRACTAL_TRIE_IMPL
#include "ft-tables.h"
#include "ft-delay.h"
#include "ft-helpers.h"
#include "ft-txn-kind-stats.h"	/* -DFT_DEBUG_TXN_KIND record-kind counters */
#include "ft-txn-hlist.h"	/* duplicate-chain transactional hlist */
#include "ft-trace-helpers.h"
#include "ft-lookup-node.h"
#include "ft-descent.h"
#include "ft-iter.h"
#include "ft-lookup.h"

/*
 * With FEATURE_INLINE_INEQUALITY_LOOKUP off, the inequality descent is shared.
 * It is then itself a cold tier-2 path.  So route its up/down scanners through
 * the same shared copies that the write path uses.  The whole library then has
 * one get_direction and one get_minmax, with no extra inlined copy in
 * ft_ineq_descend.  With the flag on, the descent inlines them for speed.
 */
#ifndef FEATURE_INLINE_INEQUALITY_LOOKUP
#define ft_node_get_direction	ft_node_get_direction_shared
#define ft_node_get_minmax	ft_node_get_minmax_shared
#endif
#include "ft-inequality.h"
#ifndef FEATURE_INLINE_INEQUALITY_LOOKUP
#undef ft_node_get_direction
#undef ft_node_get_minmax
#endif

/*
 * Redirect the write path to the shared, non-inlined copies of the large
 * read-path helpers:
 *   - the node scanners (ft-lookup-node.h);
 *   - the inequality descent (ft-inequality.h).
 * Otherwise the write path would force-inline them at every site.  The
 * mutation modules call each helper once instead of duplicating it.  Together
 * this is about -23% .text.  The read modules above keep the inlined
 * originals.
 *
 * The redirect stays open through every module below.  Those are all cold
 * paths or write paths: the mutation path, compaction and the ft-show.h
 * display renderers.  So they all share the out-of-line copies.  Nothing hot
 * follows, so the redirect is never closed.
 */
#define ft_node_get_nth           ft_node_get_nth_shared
#define ft_node_get_nth_skip      ft_node_get_nth_skip_shared
#define ft_node_get_nth_reanchor  ft_node_get_nth_reanchor_shared
#define ft_node_get_direction     ft_node_get_direction_shared
#define ft_node_get_minmax        ft_node_get_minmax_shared
#define cds_ft_lookup_inequality_impl cds_ft_lookup_inequality_impl_shared
#include "ft-mutation-helpers.h"
#include "ft-mutation-node.h"
#include "ft-cluster-build.h"
#include "ft-insert.h"
#include "ft-remove.h"

#ifdef FEATURE_FT_FAULT_INJECT
extern long cds_ft_fault_commit_countdown;
extern int cds_ft_fault_commit_oom;
extern void (*cds_ft_fault_rekey_fail_hook)(struct cds_ft *ft, int ret);
extern bool cds_ft_fault_any_armed(void);
extern unsigned long cds_ft_cov_rekey_commit_fail[3];
extern unsigned long cds_ft_cov_rekey_commit_fail_fold[5];
extern unsigned long cds_ft_cov_rekey_store_enomem;
extern unsigned long cds_ft_cov_rekey_fill_enomem;
extern unsigned long cds_ft_cov_rekey_nosplit_stale;
extern unsigned long cds_ft_cov_merge_contended[8];
extern unsigned long cds_ft_cov_graft_retry[9];
#endif

#include "ft-graft.h"
#include "ft-detach.h"
#include "ft-merge.h"
#include "ft-rekey-hold.h"	/* readers keep rekeys away */
#include "ft-rekey.h"	/* same-trie move: see the unit header */
#include "ft-ordered-query.h"
#include "ft-lifecycle.h"
#include "ft-verify.h"
#include "ft-compact.h"
#include "ft-show.h"

/*
 * Public API back-end for cds_ft_node_next_rcu()'s proxy path (declared in
 * <urcu/fractal-trie.h>).
 *
 * The raw "next" value of a duplicate successor can carry the engine proxy
 * tag.  The tag means that a bulk commit is mid-flight on the slot, e.g. a
 * merge appending a src run at this chain's tail.  Resolve such a value to
 * the committed successor, with the removal tombstone stripped.
 *
 * This is kept out of line so that the transactional engine and its headers
 * stay opaque to API users.  A duplicate-chain walk is not a fast path, so
 * the cost of the call does not matter.
 */
urcu_static_assert(CDS_FT_NODE_TXN_PROXY_TAG == FT_TXN_TAG,
		"FT public duplicate-next proxy tag must equal the engine proxy tag",
		ft_node_next_proxy_tag_matches_engine);
struct cds_ft_node *cds_ft_node_next_resolve(struct cds_ft_node *node,
		void *raw)
{
	return ft_hlist_resolve_slot(&node->next, raw);
}

/*
 * TEST/DEBUG: hold the move mode gate open without performing a move.  A
 * SINGLE-THREADED test needs this to exercise the coherent reader path at all.
 * With no mover the gate is closed, and readers correctly take the fast path.
 * The coherence tests would then assert against dead code.  The blocking
 * contract is the same as for a real move: do not call this from an RCU
 * read-side critical section.
 */
/*
 * Bulk-op nesting depth for THIS thread.  ft_dlm_acquire_set_at reads it to
 * tell two callers apart:
 *   - a point op, which must widen;
 *   - the bulk op that is holding the gate, which must not widen against
 *     itself.
 * It is a depth count because bulk bodies nest.
 */
__thread unsigned long ft_bulk_self_depth;
/* The part of it which _cds_ft_debug_bulk_gate_enter raised: see ft_in_bulk_op. */
__thread unsigned long ft_bulk_debug_gate_depth;
/* Escalation lane depth for THIS thread: see ft_op_in_lane. */
__thread unsigned int ft_op_lane_depth;

#ifdef FT_DEBUG_FORCE_ACQ_HEAP
unsigned long ft_acq_heap_taken;

__attribute__((destructor))
static void ft_acq_heap_dump(void)
{
	fprintf(stderr, "FT ACQHEAP: overflow allocations taken = %lu%s\n",
		ft_acq_heap_taken, ft_acq_heap_taken ? "" :
		"  <-- PATH NEVER RAN: this build proves nothing");
}
#endif

#ifdef FT_DEBUG_WIDEN_OWNER
struct ft_wo_site ft_wo_site_tbl[FT_WO_SITES];
unsigned long ft_wo_site_overflow;
unsigned long ft_wo_acq_total, ft_wo_gate_enters;
unsigned long ft_wo_live, ft_wo_self_bulk;
unsigned long ft_wo_txn_top, ft_wo_txn_chain, ft_wo_txn_none;
unsigned long ft_bl_acq, ft_bl_root, ft_bl_members;

__attribute__((destructor))
static void ft_wo_dump(void)
{
	unsigned int i;

	/*
	 * THREE ZEROS LOOK ALIKE AND MEAN DIFFERENT THINGS.  They are
	 * separated here, not left for a reader to guess:
	 *   no acquire            The choke point never ran.  This is a
	 *                         configuration miss (not a lock_fine trie).
	 *                         Everything below is vacuous.
	 *   no gate enter         No bulk op ran at all.  This is a statement
	 *                         about the ARM.
	 *   gates but no overlap  Bulk ops ran and never coincided with an
	 *                         acquire.  This is a statement about the
	 *                         WORKLOAD.  It is the only one of the three
	 *                         that is a result.
	 */
	if (!ft_wo_acq_total) {
		fprintf(stderr, "FT WIDENOWNER: THE ACQUIRE CHOKE POINT NEVER "
			"RAN -- this build proves nothing.  Run a lock_fine "
			"trie.\n");
		return;
	}
	if (!ft_wo_gate_enters) {
		fprintf(stderr, "FT WIDENOWNER: %lu acquires, and NO BULK OP "
			"EVER ENTERED THE GATE -- a CONFIGURATION MISS, not a "
			"measurement: run concurrent bulk and point ops.\n",
			ft_wo_acq_total);
		return;
	}
	if (!ft_wo_live) {
		fprintf(stderr, "FT WIDENOWNER: %lu acquires, %lu gate enters, "
			"but NONE OVERLAPPED (self_bulk %lu) -- the widening "
			"would never have fired in this workload.\n",
			ft_wo_acq_total, ft_wo_gate_enters, ft_wo_self_bulk);
		return;
	}
	fprintf(stderr,
		"FT WIDENOWNER: acquires=%lu gate_enters=%lu live=%lu "
		"self_bulk=%lu\n"
		"  release owner (LOWER BOUND -- a site's txn need not be in "
		"any ctx frame):\n"
		"                  txn_top=%lu txn_chain=%lu txn_none=%lu\n"
		"  site table:     overflow=%lu\n",
		ft_wo_acq_total, ft_wo_gate_enters, ft_wo_live, ft_wo_self_bulk,
		ft_wo_txn_top, ft_wo_txn_chain, ft_wo_txn_none,
		ft_wo_site_overflow);
	fprintf(stderr,
		"  BULK-OP ACQUIRES: %lu (%lu members) | reaching the ROOT: "
		"%lu%s\n",
		ft_bl_acq, ft_bl_members, ft_bl_root,
		ft_bl_acq ? "" : "  <-- none seen");
	for (i = 0; i < FT_WO_SITES; i++) {
		struct ft_wo_site *s = &ft_wo_site_tbl[i];

		if (!s->fn || !s->live)
			continue;
		fprintf(stderr, "  SITE %-34s:%-5d live=%-10lu fine=%lu\n",
			s->fn, s->line, s->live, s->fine);
	}
}
#endif

void _cds_ft_debug_move_gate_enter(struct cds_ft *ft)
{
	ft_move_gate_enter(ft);
}

void _cds_ft_debug_move_gate_exit(struct cds_ft *ft)
{
	ft_move_gate_exit(ft);
}

/*
 * TEST/DEBUG: set the move count of @ft (cds_ft::move_count).  An odd value
 * makes the next rekey of a shared @ft stop the process
 * (ft_move_count_record()).
 */
void _cds_ft_debug_move_count_set(struct cds_ft *ft, unsigned long count);
void _cds_ft_debug_move_count_set(struct cds_ft *ft, unsigned long count)
{
	uatomic_set(&ft->move_count, count);
}

#if defined(DEBUG_RCU) || defined(CONFIG_RCU_DEBUG)
/*
 * TEST/DEBUG: set ft_rekey_hold_sleep_hook to @fn, or remove it with NULL.  Set
 * it while no rekey and no cds_ft_rekey_hold_sync runs.
 */
void _cds_ft_debug_rekey_hold_sleep_set_hook(void (*fn)(void));
void _cds_ft_debug_rekey_hold_sleep_set_hook(void (*fn)(void))
{
	ft_rekey_hold_sleep_hook = fn;
}
#endif

/* TEST/DEBUG: return the move count of @ft. */
unsigned long _cds_ft_debug_move_count(const struct cds_ft *ft);
unsigned long _cds_ft_debug_move_count(const struct cds_ft *ft)
{
	return ft_move_count_read(ft);
}

/* TEST/DEBUG: return true while a bulk op's gate is raised on @ft. */
int _cds_ft_debug_bulk_active(struct cds_ft *ft);
int _cds_ft_debug_bulk_active(struct cds_ft *ft)
{
	return ft_bulk_active(ft);
}

#if defined(DEBUG_RCU) || defined(CONFIG_RCU_DEBUG)
/*
 * TEST/DEBUG: set ft_point_scope_hook to @fn, or remove it with NULL.
 * Call it while no remove runs.  This exists only in an rcu-debug
 * build.
 */
void _cds_ft_debug_point_scope_set_hook(void (*fn)(struct cds_ft *));
void _cds_ft_debug_point_scope_set_hook(void (*fn)(struct cds_ft *))
{
	ft_point_scope_hook = fn;
}

/*
 * TEST/DEBUG: set ft_two_descents_hook to @fn, or remove it with
 * NULL.  Call it while no lookup runs.  This exists only in an
 * rcu-debug build.
 */
void _cds_ft_debug_two_descents_set_hook(void (*fn)(struct cds_ft *));
void _cds_ft_debug_two_descents_set_hook(void (*fn)(struct cds_ft *))
{
	ft_two_descents_hook = fn;
}

/*
 * TEST/DEBUG: set ft_coherent_entry_hook to @fn, or remove it with
 * NULL.  Call it while no lookup runs.  This exists only in an
 * rcu-debug build.
 */
void _cds_ft_debug_coherent_entry_set_hook(void (*fn)(struct cds_ft *));
void _cds_ft_debug_coherent_entry_set_hook(void (*fn)(struct cds_ft *))
{
	ft_coherent_entry_hook = fn;
}

/*
 * TEST/DEBUG: set ft_iter_epilogue_hook to @fn, or remove it with NULL.  Set it
 * while no other thread uses an iterator: each iterator op of a debug build
 * reads the hook with a plain load.
 */
void _cds_ft_debug_iter_epilogue_set_hook(void (*fn)(struct cds_ft *));
void _cds_ft_debug_iter_epilogue_set_hook(void (*fn)(struct cds_ft *))
{
	ft_iter_epilogue_hook = fn;
}

/*
 * TEST/DEBUG: set ft_commit_window_hook to @fn, or remove it with NULL.
 * @fn runs in each commit which parks proxies (two records or more),
 * after the park and before the flip.  Set it while no writer runs:
 * every commit of a debug build reads the hook with a plain load.
 * This exists only in an rcu-debug build.
 */
void _cds_ft_debug_commit_window_set_hook(void (*fn)(struct cds_ft *));
void _cds_ft_debug_commit_window_set_hook(void (*fn)(struct cds_ft *))
{
	ft_commit_window_hook = fn;
}

/* TEST/DEBUG: the same for ft_commit_flipped_hook, which runs after the flip. */
void _cds_ft_debug_commit_flipped_set_hook(void (*fn)(struct cds_ft *));
void _cds_ft_debug_commit_flipped_set_hook(void (*fn)(struct cds_ft *))
{
	ft_commit_flipped_hook = fn;
}

/*
 * TEST/DEBUG: set ft_remove_all_seed_hook to @fn, or remove it with NULL.
 * Set it while no remove_all runs: every cds_ft_remove_all of a debug
 * build reads the hook with a plain load.  This exists only in an
 * rcu-debug build.
 */
void _cds_ft_debug_remove_all_seed_set_hook(void (*fn)(struct cds_ft *));
void _cds_ft_debug_remove_all_seed_set_hook(void (*fn)(struct cds_ft *))
{
	ft_remove_all_seed_hook = fn;
}

/*
 * TEST/DEBUG: set ft_descent_step_hook to @fn, or remove it with NULL.
 * Call it while no other thread runs a lookup: every descent of a debug
 * build reads the hook with a plain load.  This exists only in an
 * rcu-debug build.
 */
void _cds_ft_debug_descent_step_set_hook(
		void (*fn)(struct cds_ft *, const void *));
void _cds_ft_debug_descent_step_set_hook(
		void (*fn)(struct cds_ft *, const void *))
{
	ft_descent_step_hook = fn;
}

/*
 * TEST/DEBUG: set ft_upwalk_step_hook to @fn, or remove it with NULL.
 * The hook is process-wide.  Every key up-walk of every trie reads it with
 * a plain load, in readers and in writers.  So call this while no other
 * thread uses any trie.  This exists only in an rcu-debug build.
 */
void _cds_ft_debug_upwalk_step_set_hook(
		void (*fn)(struct cds_ft *, const void *));
void _cds_ft_debug_upwalk_step_set_hook(
		void (*fn)(struct cds_ft *, const void *))
{
	ft_upwalk_step_hook = fn;
}

/*
 * TEST/DEBUG: set ft_ineq_step_hook to @fn, or remove it with NULL.  The
 * hook is process-wide, read with a plain load.  So call this while no
 * other thread uses any trie.  This exists only in an rcu-debug build.
 */
void _cds_ft_debug_ineq_step_set_hook(
		void (*fn)(struct cds_ft *, int, const void *));
void _cds_ft_debug_ineq_step_set_hook(
		void (*fn)(struct cds_ft *, int, const void *))
{
	ft_ineq_step_hook = fn;
}

/*
 * TEST/DEBUG: set ft_scan_slot_hook to @fn, or remove it with NULL.  The
 * hook is process-wide, read with a plain load.  So call this while no
 * other thread uses any trie.  This exists only in an rcu-debug build.
 */
void _cds_ft_debug_scan_slot_set_hook(void (*fn)(const void *node,
		unsigned int byte, unsigned int max_child));
void _cds_ft_debug_scan_slot_set_hook(void (*fn)(const void *node,
		unsigned int byte, unsigned int max_child))
{
	ft_scan_slot_hook = fn;
}

#ifdef FEATURE_FT_SKIP_COMPRESSED
/*
 * TEST/DEBUG: set ft_skip_reanchor_hook to @fn, or remove it with NULL.
 * The hook is process-wide, read with a plain load.  So call this while
 * no other thread uses any trie.  This exists only in an rcu-debug build
 * with skip-compressed nodes.
 */
void _cds_ft_debug_skip_reanchor_set_hook(void (*fn)(struct cds_ft *ft,
		const void *skip_ptr));
void _cds_ft_debug_skip_reanchor_set_hook(void (*fn)(struct cds_ft *ft,
		const void *skip_ptr))
{
	ft_skip_reanchor_hook = fn;
}
#endif

/*
 * TEST/DEBUG: store in @nonroot the number of min/max scans which found
 * no child in a non-root node.  Store in @with_child how many of them
 * still had a child after the scan.  The counts are process-wide and
 * never reset, so a test compares two reads.
 */
void _cds_ft_debug_minmax_empty_counts(unsigned long *nonroot,
		unsigned long *with_child);
void _cds_ft_debug_minmax_empty_counts(unsigned long *nonroot,
		unsigned long *with_child)
{
	*nonroot = uatomic_read(&ft_minmax_empty_nonroot);
	*with_child = uatomic_read(&ft_minmax_empty_with_child);
}

/*
 * TEST/DEBUG: return the number of removes of a prefix key which found
 * their plan stale and retried (see ft_rm_prefix_plan_stale).  The count
 * is process-wide and never reset, so a test compares two reads.
 */
unsigned long _cds_ft_debug_rm_prefix_plan_stale(void);
unsigned long _cds_ft_debug_rm_prefix_plan_stale(void)
{
	return uatomic_read(&ft_rm_prefix_plan_stale);
}
#endif

/*
 * TEST/DEBUG (NOT public API).  Raise and lower the gate that detach, graft,
 * graft_swap and merge_at raise.  Only the gate: not the bulk lock that
 * serializes their bodies.  A thread that holds it stands in for such an op
 * waiting for its turn, so another bulk op can still run.  Call both from
 * the same thread.
 */
void _cds_ft_debug_bulk_gate_enter(struct cds_ft *ft)
{
	ft_bulk_gate_enter_gp(ft, FT_BULK_WRITER_ONLY);
	ft_bulk_debug_gate_depth++;
}

void _cds_ft_debug_bulk_gate_exit(struct cds_ft *ft)
{
	ft_bulk_debug_gate_depth--;
	ft_bulk_gate_exit(ft, FT_BULK_WRITER_ONLY);
}

/*
 * TEST/DEBUG (NOT public API).  Raise and lower a rekey's gate, without
 * the bulk lock.  The thread which holds it stands in for a rekey which
 * waits for its turn on the bulk lock.  The move window stays open, and
 * other rekeys can still run.  Call both from the same thread.
 */
void _cds_ft_debug_move_gate_only_enter(struct cds_ft *ft);
void _cds_ft_debug_move_gate_only_enter(struct cds_ft *ft)
{
	ft_bulk_gate_enter_gp(ft, FT_BULK_COHERENT);
	ft_bulk_debug_gate_depth++;
}

void _cds_ft_debug_move_gate_only_exit(struct cds_ft *ft);
void _cds_ft_debug_move_gate_only_exit(struct cds_ft *ft)
{
	ft_bulk_debug_gate_depth--;
	ft_bulk_gate_exit(ft, FT_BULK_COHERENT);
}

/*
 * Set the hop count at which a debug build reports a walk along a duplicate
 * chain (ft_chain_hop_note).  0 restores the default, 2^20.  A test sets it
 * low to reach it with a short chain.  It does nothing in a release build.
 * TEST/DEBUG, NOT public API.
 */
void _cds_ft_debug_chain_hops_report_set(unsigned long hops)
{
#if defined(DEBUG_RCU) || defined(CONFIG_RCU_DEBUG)
	CMM_STORE_SHARED(ft_chain_hops_report_at,
		hops ? hops : FT_EXT_CHAIN_HOPS_REPORT);
#else
	(void) hops;
#endif
}

/*
 * TEST/DEBUG (coherent-rekey sub-step 2, NOT public API).
 *
 * Return the trie root as an opaque address.  A test uses it to observe that
 * a COW relocation moved the root's identity.
 */
void *_cds_ft_debug_root(struct cds_ft *ft)
{
	return (void *) rcu_dereference(ft->root);
}

/*
 * TEST/DEBUG (coherent-rekey sub-step 2, NOT public API).
 *
 * Drive ft_rekey_cow_stop on the trie ROOT as a self-contained in-place
 * clone.  All as ONE commit (a mixed SW/MW one, under the MCAS engine):
 *   - build a fresh-address copy of the root;
 *   - re-parent its children onto the copy;
 *   - retire the old root;
 *   - republish at &ft->root.
 *
 * This is the smallest complete consumer of the S_top COW primitive.  The
 * root has no parent to lock.  Its forward slot is guarded by @root_lock:
 * ft_flip_txn_lock_root takes it and re-validates @root under it.  So this
 * isolates the COW + interior re-parent + retire from the rest of a rekey
 * stitch.
 *
 * On a coarse trie the writer scope takes the FT-wide writer lock, which
 * guards the slot.  On an exclusive trie the single-writer rule below is what
 * makes the park legal.
 *
 * SINGLE-WRITER use only (no concurrent root relocation).
 *
 * Returns:
 *   0        The root is now at a fresh address, contents unchanged.
 *   -EINVAL  The root is not an internal POPCOUNT/PIGEON node without a
 *            co-located external list (sub-step-2 scope).
 *   another negative errno on a bail (not expected single-threaded).
 */
int _cds_ft_debug_cow_replace_root(struct cds_ft *ft)
{
	/*
	 * A writer scope like every writer's: on a coarse trie it takes the
	 * FT-wide writer lock, which the root recorder checks.
	 */
	CDS_FT_SCOPED_WRITER(ft);
	struct cds_ft_inode_flag *root = rcu_dereference(ft->root);
	struct cds_ft_inode_flag *root_prime;
	struct cds_ft_metadata *old_root_meta;
	struct ft_flip_txn *txn;
	struct ft_held_anchor marks[FT_ENTRY_PER_NODE + 1];
	unsigned int nr_marks = 0, i, ti;
	bool marks_consumed = false;
	enum urcu_txn_status st;
	int ret;

	if (!root || ft_node_flip_proxy(root))
		return -EINVAL;
	ti = ft_node_type(root);
	if (ft_types[ti].type_class != FT_POPCOUNT &&
			ft_types[ti].type_class != FT_PIGEON)
		return -EINVAL;
	old_root_meta = cds_ft_item_to_metadata(ft_node_ptr(root));
	if (old_root_meta->external_nodes)
		return -EINVAL;			/* sub-step-2 scope */

	txn = ft_flip_txn_create(ft, false);
	if (!txn)
		return -ENOMEM;
	/* PHASE B, STEP B6: the one door, at creation (see the rekey writer). */
	ft_flip_txn_arm_structural(ft, txn);
	/* Single-threaded: no peer can take a lock released in the commit. */
	FT_INTXN_REL_SET_HOOK(txn);

	/* The ROOT is its own anchor under every spacing: byte-depth 0. */
	ret = ft_rekey_cow_stop(ft, NULL, txn, root, 0 /*cut*/,
			&root_prime, marks, &nr_marks);
	if (ret) {
		ft_flip_txn_destroy(txn);	/* pre-commit bail: destroy caller-owned txn */
		goto sweep;
	}

	ft_rekey_cow_stop_record(ft, NULL, txn, root, root_prime, marks);

	/* Forward publish ft->root: root -> root', under @root_lock like every
	 * other root writer (+1 reserved for the lock's release terminal). */
	if (!ft_flip_txn_reserve_extra(txn, 1 + FT_ROOT_LOCK_MAX_RECORDS)) {
		free_cds_ft_node_unpublished(ft, ft_node_ptr(root_prime));
		ft_flip_txn_destroy(txn);
		ret = -ENOMEM;
		goto sweep;
	}
	/*
	 * @root_prime becomes @ft's root: name the owner while it is still
	 * unpublished (the bail above frees it as such).
	 */
	cds_ft_item_to_metadata(ft_node_ptr(root_prime))->parent_word =
		ft_trie_parent(ft);
	(void) ft_flip_txn_lock_root(txn, NULL, (void **) &ft->root, root);
	ft_flip_txn_record_root(txn, (void **) &ft->root, root, root_prime);

	st = ft_flip_txn_commit(ft, txn);		/* consumes txn */
	if (st == URCU_TXN_STATUS_OK) {
		marks_consumed = true;	/* every mark released by its state edge */
		cds_ft_free_item_deferred(ft, old_root_meta);	/* old root freed after GP */
		ret = 0;
	} else {
		/*
		 * Abort: the only cause left is an acquire miss or a moved
		 * root.  The SW parks never flipped, so root_prime stayed
		 * unpublished.  Reclaim it.
		 * Its shared interior children are untouched and still owned
		 * by the live old root.
		 *
		 * This is unreachable under the contract here, which is
		 * single-writer, all-SW and pre-reserved: the commit is
		 * deterministically OK.  It is kept leak-free for a future
		 * concurrent reuse of this path.
		 */
		free_cds_ft_node_unpublished(ft, ft_node_ptr(root_prime));
		ret = -EAGAIN;
	}

sweep:
	/*
	 * The caller-owned release, on bail/abort paths ONLY.  A successful
	 * commit already released every mark through its state edge.  Clearing
	 * again would take a peer's fresh mark off a node that is LIVE and
	 * CLEAN by then.
	 */
	if (!marks_consumed)
		for (i = 0; i < nr_marks; i++)
			/*
			 * ☠ @txn_owned is skipped: ft_rekey_cow_stop registers
			 * its marks now, and registration TRANSFERS the clear to
			 * the txn's terminals.  ONE OWNER PER FENCE.
			 */
			if (!marks[i].shared && !marks[i].txn_owned) {
				/*
				 * STRICT: @marks_consumed above already
				 * excludes the committed case that the
				 * comment at sweep: describes.  So reaching
				 * here means that the op bailed and still
				 * holds the mark.  Asking the word instead
				 * is what took the peer's fresh mark that
				 * the comment warns about.
				 */
				ft_meta_lock_release(marks[i].lock);
				/*
				 * SCRUB only RELEASED-LIVE (finding A).  A
				 * TOMBSTONED word is a CONSUMED fence and must
				 * keep answering holds().  Dedupe-on-dead is
				 * the designed flow.  Taking a dead word
				 * hard-refuses forever (the exp-MW storm).
				 */
				if (!(ft_core_state_load(marks[i].lock) &
						FT_STATE_TOMBSTONE))
					marks[i].shared = true;
			}
	return ret;
}

/*
 * TEST/DEBUG (coherent-rekey sub-step 3, NOT public API).
 *
 * Descend @key (converted to ordinal) and return the node flag AT that key as
 * an opaque address.  A test uses it to observe that a rekey moved the
 * moved-subtree top (S_top) to a FRESH address.  Return NULL if the key is
 * absent or if its path traverses a non-plain-internal node.
 */
/*
 * Does @flag (a value from _cds_ft_debug_child_at) carry a CO-LOCATED external
 * chain, i.e. a key ending exactly at this node's position?
 *
 * Test-only, for the same reason as the compressed query beside it.  A test
 * builds this shape to reach a branch gated on it.  The test must be able to
 * say that it built the shape.  Otherwise asserting the outcome alone passes
 * on any other refusal.
 */
int _cds_ft_debug_flag_has_external_chain(struct cds_ft *ft, void *flag)
{
	struct cds_ft_inode_flag *nf = (struct cds_ft_inode_flag *) flag;
	struct cds_ft_metadata *meta;

	if (!nf || ft_node_external(nf))
		return 0;
	nf = ft_resolve_flip_proxy(nf);
	if (ft_node_compressed(nf))
		return 0;	/* a compressed node never carries one */
	meta = ft_flag_to_metadata(ft, nf);
	return meta && meta->external_nodes ? 1 : 0;
}

/*
 * Is path compression compiled in?
 *
 * Test-only.  A test that builds a compressed shape must tell two cases
 * apart:
 *   - "this build cannot make one": skip;
 *   - "this build should have made one and did not": fail.
 * A bare structural check collapses the two.  It would skip silently through
 * a regression.
 */
int _cds_ft_debug_compress_enabled(void)
{
#ifdef FEATURE_FT_COMPRESS
	return 1;
#else
	return 0;
#endif
}

/*
 * Is the SKIP-COMPRESSED encoding compiled in?
 *
 * This is distinct from path compression: a build can keep compressed runs
 * and still spell every slot plainly.  The canonical shape does not depend
 * on this encoding (ft_group_canonical_compressed).  A test of that shape
 * asks _cds_ft_debug_compress_enabled.  Ask this one only to test the
 * pointer encoding itself.
 *
 * Test-only.  Ask the LIBRARY; do not reproduce this as a #ifdef in the test.
 * The test object and the library can be compiled with different flags.
 */
int _cds_ft_debug_skip_compressed_enabled(void)
{
#ifdef FEATURE_FT_SKIP_COMPRESSED
	return 1;
#else
	return 0;
#endif
}

/*
 * Does @ft use the skip-compressed encoding?  A build with the feature can
 * still create a group without it: ft_skip_compressed_validate() turns it off
 * when its mmap() probe fails, for example under ThreadSanitizer.  A test of a
 * shape whose legality depends on skip mode must ask this for its own trie.
 *
 * Test-only.
 */
int _cds_ft_debug_ft_skip_compressed(struct cds_ft *ft)
{
	return ft_group_skip_compressed(ft->group);
}

/*
 * The first bit of the skip-length field (FT_SKIP_LEN_SHIFT), or 0 on a
 * build without the encoding.  A test which builds a "tagged" node
 * pointer sets a bit in that field.  Test-only.
 */
int _cds_ft_debug_skip_len_shift(void);
int _cds_ft_debug_skip_len_shift(void)
{
#ifdef FEATURE_FT_SKIP_COMPRESSED
	return FT_SKIP_LEN_SHIFT;
#else
	return 0;
#endif
}

/*
 * Is the in-place occupancy-bitmap tier compiled in?
 *
 * Test-only.  It must be ASKED OF THE LIBRARY, not reproduced as a test-side
 * #ifdef.  A test that maintains its own copy of a build flag reports on its
 * own copy.  A build whose library and tests disagree then reads as a pass.
 *
 * The bulk ops never edit in place, on any trie (ft-helpers.h).  So this
 * flag says only whether the POINT ops may.
 *
 * This answers for the INSERT tier.  The delete tier has its own switch,
 * FEATURE_FT_DELETE_IN_PLACE.
 */
int _cds_ft_debug_in_place_enabled(void)
{
#ifdef FEATURE_FT_INSERT_IN_PLACE
	return 1;
#else
	return 0;
#endif
}

/*
 * Is @flag (a value from _cds_ft_debug_child_at) a COMPRESSED node?
 *
 * Test-only shape introspection.  A test builds a geometry to reach a
 * kind-specific branch.  It has to be able to say that it built it.  Without
 * this, asserting only the outcome passes whenever ANY other branch produces
 * the same outcome.
 */
int _cds_ft_debug_flag_is_compressed(void *flag)
{
	struct cds_ft_inode_flag *nf = (struct cds_ft_inode_flag *) flag;

	if (!nf)
		return 0;
#ifdef FEATURE_FT_SKIP_COMPRESSED
	if (ft_node_skip_compressed(nf))
		return 1;
#endif
	return ft_node_compressed(nf) ? 1 : 0;
}

/*
 * Is @flag (a value from _cds_ft_debug_child_at) an EXTERNAL head?
 *
 * The SKIP test comes first and is load-bearing.  A skip pointer onto an
 * external leaf carries low tag bits 0, and ft_node_external() matches those
 * on the raw value.  Every kind-testing site in the trie uses the same
 * dispatch order.
 */
int _cds_ft_debug_flag_is_external(void *flag)
{
	struct cds_ft_inode_flag *nf = (struct cds_ft_inode_flag *) flag;

	if (!nf)
		return 0;
#ifdef FEATURE_FT_SKIP_COMPRESSED
	if (ft_node_skip_compressed(nf))
		return 0;
#endif
	return ft_node_external(nf) ? 1 : 0;
}

void *_cds_ft_debug_child_at(struct cds_ft *ft, const uint8_t *key,
		size_t key_len)
{
	uint8_t ord[FT_MAX_KEY_LEN];
	struct ft_descent d;
	const uint8_t *ik = ord;

	if (key_len == 0 || key_len > FT_MAX_KEY_LEN)
		return NULL;
	ft_key_to_ordinals(ord, key, key_len, &ft->group->key_map);
	ft_descent_init(&d, ft);
	while (d.depth < key_len) {
		if (!d.nf || ft_node_external(d.nf) || ft_node_compressed(d.nf))
			return NULL;
#ifdef FEATURE_FT_SKIP_COMPRESSED
		if (ft_node_skip_compressed(d.nf))
			return NULL;
#endif
		ft_descent_step(ft, &d, *(ik++));
	}
	return (void *) d.nf;
}



/*
 * TEST/DEBUG (coherent-rekey sub-step 3, NOT public API): the SIMPLEST
 * complete one-decide rekey-graft.
 *
 * Move the subtree "S_top" hanging at @src_key to the ABSENT @dst_key, as ONE
 * flip-txn:
 *   1. COW S_top to a fresh S_top' (SW re-parents + retire, locked);
 *   2. graft S_top' at the dst point (forward publish);
 *   3. clear the src slot (detach).
 * The publish and the detach park under the move gate's exclusion.  (Under
 * the MCAS engine they were MW, with the dst parent and the src slot
 * unlocked.)  All three are recorded into one txn and committed once.  So a
 * reader sees the subtree at src XOR dst atomically.
 *
 * This is the analog of _cds_ft_debug_cow_replace_root for the full stitch.
 * It is scoped to the simplest shape, so it needs no cell / GLUE / merge
 * machinery:
 *   - S_top is a plain internal POPCOUNT/PIGEON node with no co-located
 *     external list (ft_rekey_cow_stop's sub-step-2 scope), hanging at
 *     @src_key.
 *   - The SRC JUNCTION BP (= S_top's parent) and the DST PARENT are DISTINCT
 *     and do not alias each other's parent (the shape gate below).  They MAY
 *     share a parent or not.  In the default, concurrent-safe build, EVERY
 *     popcount delete recompacts.  So BP is rebuilt on the removal and
 *     republished into its parent.  That parent is one of:
 *       - the node whose lock the graft's dst-parent recompaction already
 *         holds.  The lock is REUSED via @src_held_hint, not re-acquired.
 *       - a node that this detach acquires itself, guarded.
 *     Both are try-locks that abort rather than block, so their order is
 *     deadlock-free.
 *   - @dst_key is ABSENT.  It is reached by a NOSPLIT graft into a spare slot
 *     with append room (no compressed-divergence GLUE split).
 *   - The trie's ordered list may be ON.  The moved subtree's contiguous cell
 *     run unsplices from the src ordered position and re-splices at the dst
 *     position.  This is SIX recorded cell edges in the SAME commit.  They
 *     park under their cell locks.  The dst splice
 *     position must be clear of the run's own ordered neighbourhood
 *     (adjacency guard below).
 *
 * Every structural edge parks on a word this op holds the DLM node lock of:
 *   - cow_stop's S_top edges;
 *   - the graft's dst-parent recompaction;
 *   - the detach's BP recompaction.  BP's parent is held by the graft via
 *     @src_held_hint, or acquired here.
 * So every structural edge passes ft_flip_txn_licensed().
 *
 * @src_key and @dst_key are APPLICATION keys (converted to ordinal
 * internally).  They are DISJOINT (neither a prefix of the other) and of
 * EQUAL length, on a FIXED-length group.  See the scope checks at the top of
 * the body for why each is required.
 *
 * CONCURRENCY.  Abort-clean: every bail leaves the trie byte-for-byte as
 * before.  This function is ONE ATTEMPT.  ft_rekey_graft_simple_locked wraps
 * it in the retry loop that owns the persistent handle and the escalation
 * turn.  That loop ABSORBS the transient codes:
 *   -EIO     the graft's up-front acquire lost a race;
 *   -EAGAIN  a cow_stop / detach acquire, an incoherently derived splice
 *            position, or the final commit aborted.
 * Callers therefore see only:
 *   0
 *   -EINVAL  the controlled shape above is not met;
 *   -ENOMEM  reserve.
 *
 * Retrying externally is NOT equivalent.  It was the old arrangement.  A
 * fresh handle per call never ages, so a contended writer never qualifies
 * for its turn.  The concurrent oracles exercise exactly that contract:
 * inv_rekey_graft_{disjoint,shared,coherent_readers}.
 *
 * One case is NOT yet multi-writer safe in general: a dst splice neighbour
 * INTERIOR to a peer's concurrently-moving run (see the splice position
 * validation below).  It is out of reach in the tested layouts.  Only the
 * per-FT move seqcount / relational coherence work closes it.
 */


/*
 * TEST-ONLY: strip @leaf's holder of every child, and leave the holder itself
 * WIRED where it is.  This is the "dead interior node" shape.
 *
 * Why a hook, and not a test that provokes the shape: with correct writers,
 * no non-root node is left with no child at rest.  A min/max scan can read a
 * node as empty while in-place writers race with it, and
 * test_minmax_empty_scan_race builds that race.  But that test needs the
 * scan-slot hook, which exists only in an rcu-debug build.  This hook exists in
 * every build, and it keeps the node empty for as long as a test needs.
 *
 * The holder's external children are handed back through @out, not freed.
 * They are CALLER-OWNED nodes (the application allocated them), so the
 * library must not free them.  The test needs them to reclaim its own
 * memory.
 *
 * Returns 0 with *@out_n set.  Returns -1 if:
 *   - the holder is not an internal node;
 *   - @out is too small;
 *   - the trie is empty.
 *
 * Leaves the trie in a state cds_ft_verify REJECTS, on purpose.  Callers
 * walk it and assert what they test.  Then they insert a new leaf for each
 * stripped key and drain the trie: cds_ft_destroy() alone leaks the holder.
 */
int _cds_ft_debug_empty_holder(struct cds_ft *ft, struct cds_ft_node *leaf,
		struct cds_ft_node **out, unsigned int out_max,
		unsigned int *out_n)
{
	struct cds_ft_inode_flag *holder_flag;
	struct cds_ft_metadata *meta;
	unsigned int b, n = 0;

	if (!ft || !leaf || !out || !out_n)
		return -1;
	holder_flag = ft_node_holder(ft, leaf);
	if (!holder_flag || !ft_node_internal(holder_flag))
		return -1;
	meta = cds_ft_item_to_metadata(ft_node_ptr(holder_flag));

	/*
	 * Collect first, clear after.  On a popcount layout, the slot index is
	 * a rank over the occupancy bitmap.  A slot cleared mid-scan would
	 * change what the remaining ft_node_get_nth_skip calls see there.
	 */
	for (b = 0; b < 256; b++) {
		struct cds_ft_inode_flag **slot = NULL;
		struct cds_ft_inode_flag *child =
			ft_node_get_nth_skip(holder_flag, &slot, (uint8_t) b,
					FT_PF_NONE);

		if (!child || !slot)
			continue;
		if (!ft_node_external(child))
			return -1;	/* subtree, not a leaf: caller picked wrong */
		if (n >= out_max)
			return -1;
		out[n++] = (struct cds_ft_node *) ft_node_ptr(child);
	}
	for (b = 0; b < 256; b++) {
		struct cds_ft_inode_flag **slot = NULL;

		if (!ft_node_get_nth_skip(holder_flag, &slot, (uint8_t) b,
				FT_PF_NONE) || !slot)
			continue;
		rcu_assign_pointer(*slot, NULL);
	}
	if (meta->external_nodes) {
		if (n >= out_max)
			return -1;
		out[n++] = meta->external_nodes;
		rcu_assign_pointer(meta->external_nodes, NULL);
	}
	ft_meta_nr_child_set(meta, 0);
	*out_n = n;
	return 0;
}

#ifdef FT_ENABLE_TRACING
/*
 * Harness-facing violation hook (two-writer external-head campaign, 2026-09-04).
 *
 * A standalone reproducer cannot reach FT_TRACE_FREEZE.  A bare
 * `lttng snapshot record` from the harness is a fork+exec: MILLISECONDS.  In
 * that time the ring wraps past the very window the violation names (see the
 * FAST STOP note in fractal-trie-trace.h).  So route it through the library:
 * emit the violation FIRST, then freeze, stop and snapshot.
 *
 * It lives HERE, not in fractal-trie-alloc.c.  The question the trace has to
 * answer is "where is this node hanging".  The resolvers that answer it are
 * in this translation unit: ft_node_holder across the cell indirection, and
 * the metadata behind a tagged flag.  @node's own words say nothing on their
 * own.  A lost key's node is typically untouched.  It is the HOLDER's history
 * that carries the loss.
 *
 * Defensive by construction.  A lost key's holder may be retired.  So every
 * dereference past @node->prev is guarded and reports 0 rather than
 * faulting.  A fault here would take the snapshot with it.
 */
void cds_ft_debug_ext_violation(unsigned int kind, struct cds_ft *ft,
		struct cds_ft_node *node, uint64_t key0);
void cds_ft_debug_ext_violation(unsigned int kind, struct cds_ft *ft,
		struct cds_ft_node *node, uint64_t key0)
{
	void *prev = NULL;
	struct cds_ft_inode_flag *holder = NULL;
	struct cds_ft_node *hext = NULL;
	uintptr_t hstate = 0;
	int anc_tomb = -1, anc_root = -1;

	if (node) {
		prev = rcu_dereference(node->prev);
		holder = ft_node_holder(ft, node);
	}
	if (holder && !ft_node_external(holder)) {
		struct cds_ft_metadata *hm = ft_flag_to_metadata(ft, holder);

		if (hm)
			hstate = ft_meta_state_load(hm);
		/*
		 * ☠ THE HEAD IS NOT ALWAYS IN THE SAME FIELD.  A COMPRESSED
		 * holder keeps its single external child in cn->child;
		 * meta->external_nodes is legitimately NULL there.  Reading the
		 * metadata field unconditionally reported "the holder's head is
		 * empty" for every compressed holder.  That manufactured a
		 * whole SHAPE that does not exist: 1 of 4 rows in the first
		 * histogram.  Dispatch on the holder kind exactly as
		 * cds_ft_remove's own four-way branch does.
		 */
		if (ft_node_compressed(holder) || ft_node_skip_compressed(holder)) {
			struct cds_ft_compressed_node *cn =
				ft_node_skip_compressed(holder) ?
					ft_skip_to_compressed(ft, holder) :
					ft_compressed_node_ptr(holder);

			if (cn)
				hext = (struct cds_ft_node *)
					ft_node_ptr(ft_load_resolved(
							cn->child));
		} else if (hm) {
			hext = hm->external_nodes;
		}
	}
	/*
	 * @self ANCHORS THE ADDRESS SPACE.  item_retire and friends carry a raw
	 * __builtin_return_address.  ASLR makes that unresolvable after the
	 * process is gone.  So this function emits its own address.  The
	 * analysis can then recover the .so load base (self - nm offset) and
	 * turn every caller in the trace into a file:line.
	 */
	/*
	 * Bounded up-walk.  It runs at abort time on a structure that a peer
	 * may be mutating, so it must not fault and must not spin.  Every
	 * dereference is guarded and the hop count is capped at FT_MAX_DEPTH.
	 */
	if (holder && !ft_node_external(holder)) {
		struct cds_ft_inode_flag *nf = holder;
		int hops;

		for (hops = 0; hops <= FT_MAX_DEPTH; hops++) {
			struct cds_ft_metadata *m;

			if (!nf || ft_node_external(nf))
				break;
			m = ft_flag_to_metadata(ft, nf);
			if (!m)
				break;
			if (anc_tomb < 0 &&
			    (ft_meta_state_load(m) & FT_STATE_TOMBSTONE))
				anc_tomb = hops;
			if (ft_parent_is_trie(rcu_dereference(m->parent_word))) {
				anc_root = hops;
				break;
			}
			nf = ft_parent_node(rcu_dereference(m->parent_word));
		}
	}
	FT_TP(ext_violation, kind, node, holder, hext, (uint64_t) hstate,
		ft_dbg_rm_site, anc_tomb, anc_root,
		(const void *) &cds_ft_debug_ext_violation, key0);
	/*
	 * ALSO ON STDERR.  The shape of a loss is (holder tombstoned?, is the
	 * node still its head?, which refusal site?).  All three are right
	 * here, so a plain un-traced run can be classified too.
	 *
	 * That matters because the reproducer cannot go GREEN while any shape
	 * remains.  So the metric for a candidate fix is a SHAPE HISTOGRAM
	 * over many runs.  Paying for a flight-recorder session per sample
	 * would cost more than the samples are worth.
	 */
	fprintf(stderr, "EXTVIOL kind=%u node=%p prev=%p holder=%p hext=%p "
		"hstate=0x%lx rmsite=%u tomb=%d headis=%s anctomb=%d ancroot=%d "
		"stale_ext=%lu stale_det=%lu stale_orph=%lu fold=%lu alone=%lu rmstale=%lu\n",
		kind, (void *) node, prev, (void *) holder, (void *) hext,
		(unsigned long) hstate, ft_dbg_rm_site,
		(hstate & FT_STATE_TOMBSTONE) ? 1 : 0,
		hext == node ? "node" : (hext ? "other" : "null"),
		anc_tomb, anc_root,
		uatomic_load(&ft_dbg_plan_stale_ext, CMM_RELAXED),
		uatomic_load(&ft_dbg_plan_stale_detach, CMM_RELAXED),
		uatomic_load(&ft_dbg_orphan_walk_stale, CMM_RELAXED),
		uatomic_load(&ft_dbg_plan_stale_fold, CMM_RELAXED),
		uatomic_load(&ft_dbg_plan_stale_alone, CMM_RELAXED),
		uatomic_load(&ft_dbg_rm_stale_holder, CMM_RELAXED));
	ft_trace_capture();
}
#endif

unsigned long _cds_ft_debug_lock_underflows(void);
int _cds_ft_debug_lock_underflows_armed(void);
unsigned long _cds_ft_debug_lock_owned_self(void);
void _cds_ft_debug_registry_yields(unsigned long *orphan_reg,
		unsigned long *stp_reg);
void _cds_ft_debug_restate_bails(unsigned long *bails, unsigned long *reg);
unsigned long _cds_ft_debug_detach_copy_handouts(void);
void _cds_ft_debug_insert_abort_frees(unsigned long *frees,
		unsigned long *reg);
void _cds_ft_debug_key_shorter_slot_frees(unsigned long *frees,
		unsigned long *nodes, unsigned long *reg);
unsigned long _cds_ft_debug_gate_gp_waits(struct cds_ft *ft);
#if defined(DEBUG_RCU) || defined(CONFIG_RCU_DEBUG)
unsigned long _cds_ft_debug_gate_seq_overtaken(struct cds_ft *ft);
void _cds_ft_debug_gate_owner_delay(struct cds_ft *ft, unsigned int us);
#endif

/*
 * Return the number of bulk gate entries on @ft which waited for an
 * owner's grace period (the piggyback waits of ft_bulk_gate_enter_gp).
 * Counted in every build.
 */
unsigned long _cds_ft_debug_gate_gp_waits(struct cds_ft *ft)
{
	unsigned long n;

	pthread_mutex_lock(&ft->move_gate_lock);
	n = ft->gate_gp_waits;
	pthread_mutex_unlock(&ft->move_gate_lock);
	return n;
}

#if defined(DEBUG_RCU) || defined(CONFIG_RCU_DEBUG)
/*
 * Return the number of gate owners on @ft which found @gate_seq_done
 * already past their own sequence: a later owner finished its grace
 * period first.  Debug builds only, like the knob below.  A release
 * build exports neither, and inv_bulk_gate_vs_rekey_stream skips its
 * [overlap] leg.
 */
unsigned long _cds_ft_debug_gate_seq_overtaken(struct cds_ft *ft)
{
	unsigned long n;

	pthread_mutex_lock(&ft->move_gate_lock);
	n = ft->gate_seq_overtaken;
	pthread_mutex_unlock(&ft->move_gate_lock);
	return n;
}

/*
 * Test knob: make each writer-only gate owner on @ft sleep @us
 * microseconds after its grace period, before it raises
 * @gate_seq_done.  A coherent owner (a rekey) which came later can
 * then finish first.  0 turns it off.
 */
void _cds_ft_debug_gate_owner_delay(struct cds_ft *ft, unsigned int us)
{
	uatomic_store(&ft->gate_owner_delay_us, us);
}
#endif

/*
 * Return the number of lock releases which drove a lock word's
 * take/release balance below zero, summed over every trie in the
 * process.  Such a word was released more often than taken, or released
 * after its node was freed.  Return 0 when the lock tracker is not built
 * in (FT_DT_ARMED).
 */
unsigned long _cds_ft_debug_lock_underflows(void)
{
#if FT_DT_ARMED
	return uatomic_read(&ft_dt_underflow);
#else
	return 0;
#endif
}

/*
 * _cds_ft_debug_lock_underflows_armed: return 1 when the build counts lock
 * underflows (FT_DT_ARMED), else 0.
 */
int _cds_ft_debug_lock_underflows_armed(void)
{
	return FT_DT_ARMED;
}

/*
 * Return the number of lock words whose owner, in the lock tracker, is
 * the calling thread.  Count over every trie in the process.  A thread
 * which holds no lock should see 0, or the count of words it took in a
 * tombstoned node not yet freed.  Return 0 when the tracker is not built
 * in (FT_DT_ARMED).
 */
unsigned long _cds_ft_debug_lock_owned_self(void)
{
	unsigned long n = 0;
#if FT_DT_ARMED
	unsigned int self = ft_ll_violation_tid(), i;

	for (i = 0; i < FT_DT_SLOTS; i++) {
		struct ft_dt_ent *e = &ft_dt_tab[i];

		ft_dt_ent_lock(e);
		if (e->word && e->tid == self)
			n++;
		ft_dt_ent_unlock(e);
	}
#endif
	return n;
}

/*
 * Store two test counters, summed over every trie in the process:
 *   - in *@orphan_reg, the orphan locks which a deferred detach
 *     registered on its caller's txn;
 *   - in *@stp_reg, the rekey bails (bail_build) which found the S_top'
 *     copy registered on the txn they destroy.
 * Both are 0 in a build without FEATURE_FT_FAULT_INJECT, which does not
 * count them.
 */
void _cds_ft_debug_registry_yields(unsigned long *orphan_reg,
		unsigned long *stp_reg)
{
#ifdef FEATURE_FT_FAULT_INJECT
	*orphan_reg = uatomic_read(&ft_yield_orphan_reg);
	*stp_reg = uatomic_read(&ft_yield_stp_reg);
#else
	*orphan_reg = 0;
	*stp_reg = 0;
#endif
}

/*
 * Store two test counters, summed over every trie in the process:
 *   - in *@bails, the rekey bails at the re-state reservation;
 *   - in *@reg, those of them which found a node with an entry in the
 *     txn's lock registry: the copy of the moved top (S_top'), or the
 *     detach's copy of the junction (its DEL copy).
 * Both are 0 in a build without FEATURE_FT_FAULT_INJECT.
 */
void _cds_ft_debug_restate_bails(unsigned long *bails, unsigned long *reg)
{
#ifdef FEATURE_FT_FAULT_INJECT
	*bails = uatomic_read(&ft_yield_rs_bail);
	*reg = uatomic_read(&ft_yield_rs_reg);
#else
	*bails = 0;
	*reg = 0;
#endif
}

#if FT_OPEN_TXN_LIST
/*
 * Stop the process if a flip txn still open on this thread has
 * @core in its lock registry.  See FT_OPEN_TXN_LIST.
 */
void ft_open_txn_free_check(const struct ft_meta_core *core)
{
	const struct ft_flip_txn *t;
	unsigned int i;

	for (t = ft_open_txns; t; t = t->open_next) {
		for (i = 0; i < t->nr_locks; i++) {
			if (t->locks[i].meta != core)
				continue;
			fprintf(stderr, "FT UNPUBLISHED FREE OF A REGISTERED "
				"LOCK: core %p is entry %u%s of open flip txn "
				"%p, freed before the txn's destroy\n",
				(const void *) core, i,
				t->locks[i].born ? " (born)" : "",
				(const void *) t);
			fflush(stderr);
			abort();
		}
	}
}
#endif

/*
 * Store two test counters, summed over every trie in the process:
 *   - in *@frees, the failed insert commits whose rollback
 *     (ft_insert_abort_cb) freed a fresh cluster;
 *   - in *@reg, the nodes of those clusters which had an entry in the
 *     commit txn's lock registry just before the commit.
 * Both are 0 in a build without FEATURE_FT_FAULT_INJECT.
 */
void _cds_ft_debug_insert_abort_frees(unsigned long *frees,
		unsigned long *reg)
{
#ifdef FEATURE_FT_FAULT_INJECT
	*frees = uatomic_read(&ft_yield_ia_frees);
	*reg = uatomic_read(&ft_yield_ia_reg);
#else
	*frees = 0;
	*reg = 0;
#endif
}

/*
 * Store three test counters, summed over every trie in the process:
 *   - in *@frees, the key-shorter splits which freed their fresh
 *     cluster on a parent-slot disagreement;
 *   - in *@nodes, the nodes freed there;
 *   - in *@reg, the entries of the split's txn registry at those
 *     bails, before the txn's destroy.
 * All are 0 in a build without FEATURE_FT_FAULT_INJECT.
 */
void _cds_ft_debug_key_shorter_slot_frees(unsigned long *frees,
		unsigned long *nodes, unsigned long *reg)
{
#ifdef FEATURE_FT_FAULT_INJECT
	*frees = uatomic_read(&ft_yield_ksf_frees);
	*nodes = uatomic_read(&ft_yield_ksf_nodes);
	*reg = uatomic_read(&ft_yield_ksf_reg);
#else
	*frees = 0;
	*nodes = 0;
	*reg = 0;
#endif
}

/*
 * Return the number of record_only detaches (ft_detach_node) which
 * failed after their junction recompaction, and so handed their
 * unpublished DEL copy to the caller.  The count is summed over every
 * trie in the process.  Return 0 in a build without
 * FEATURE_FT_FAULT_INJECT.
 */
unsigned long _cds_ft_debug_detach_copy_handouts(void)
{
#ifdef FEATURE_FT_FAULT_INJECT
	return uatomic_read(&ft_yield_dc_handout);
#else
	return 0;
#endif
}

/*
 * TEST/DEBUG (NOT public API).  Uncounted nodes
 * (cds_ft_group_attr_set_rank_dynamic).
 *
 * _cds_ft_debug_rank_force_demote: make the next @n count walks of the
 * calling thread that meet a counted node demote the top counted node on
 * their path, as if its refusals had reached the threshold.  It does
 * nothing without the dynamic mode.
 *
 * _cds_ft_debug_rank_demotions: return the number of demotions recorded
 * on @ft.  A record whose commit aborted is counted too.
 *
 * _cds_ft_debug_rank_uncounted_nodes: return the number of uncounted
 * nodes of @ft.  Call it from a read-side
 * critical section.  The answer is exact only when no writer runs.
 *
 * _cds_ft_debug_rank_demoted_nodes: the same, counting only the nodes at a
 * start depth of the initial depth or more.  Only a committed demotion, or
 * a node built from a demoted one, makes them.  Without an uncounted
 * depth, the initial depth is 0: this counts every uncounted node, the
 * root included.
 *
 * _cds_ft_debug_rank_demoted_carries: return the number of fresh nodes and
 * copies that took the state of a demoted node.  Return ULONG_MAX on a
 * build without RCU debug, which does not keep it.
 */
void _cds_ft_debug_rank_force_demote(unsigned int n)
{
	ft_rank_force_demote = n;
}

unsigned long _cds_ft_debug_rank_demotions(struct cds_ft *ft)
{
	return uatomic_read(&ft->rank_demotions);
}

/*
 * _cds_ft_debug_rank_restate: return the counters of the re-state walk
 * (design section 7.4), summed over all tries.  Set *@walks to the number
 * of walks, *@nodes to the nodes they descended into, and *@records to the
 * existing nodes whose word they changed.  A walk whose commit aborted
 * counts too.
 */
void _cds_ft_debug_rank_restate(unsigned long *walks, unsigned long *nodes,
		unsigned long *records)
{
	*walks = uatomic_read(&ft_rank_restate_walks);
	*nodes = uatomic_read(&ft_rank_restate_nodes);
	*records = uatomic_read(&ft_rank_restate_records);
}

/*
 * _cds_ft_debug_rank_root_heat: return the heat of the root of @ft,
 * decayed to the current epoch.  Call it when no writer runs.
 */
unsigned long _cds_ft_debug_rank_root_heat(struct cds_ft *ft)
{
	return ft_rank_heat_raw(ft_root_metadata(ft), ft_rank_epoch_now());
}

/*
 * Return the metadata of the node which starts at depth @len on the path
 * of @key, or NULL when no node starts there.
 */
static
struct cds_ft_metadata *ft_debug_rank_meta_at(struct cds_ft *ft,
		const uint8_t *key, size_t len)
{
	struct cds_ft_inode_flag *nf;
	struct ft_descent d;
	const uint8_t *ik = key;

	ft_descent_init(&d, ft);
	while (d.depth < len) {
		if (!d.nf || ft_node_external(d.nf))
			return NULL;
		d.nf = ft_resolve_skip_compressed(ft, d.nf);
		if (ft_node_compressed(d.nf)) {
			struct cds_ft_compressed_node *cn =
				ft_compressed_node_ptr(d.nf);

			if (d.depth + cn->len > len ||
					ft_match_compressed_key(ik, cn,
						cn->len) != cn->len)
				return NULL;
			ft_descent_traverse_compressed(ft, &d, cn, &ik);
			continue;
		}
		ft_descent_step(ft, &d, *(ik++));
	}
	nf = d.nf;
	if (!nf || ft_node_external(nf))
		return NULL;
	nf = ft_resolve_skip_compressed(ft, nf);
	return ft_flag_to_metadata(ft, nf);
}

/*
 * _cds_ft_debug_rank_node_at: find the node which starts at depth @len on
 * the path of @key.  Set *@uncounted to its state and *@heat to its heat,
 * decayed to the current epoch.  Return 0, or -1 when no node starts
 * there.  Call it when no writer runs.
 */
int _cds_ft_debug_rank_node_at(struct cds_ft *ft, const uint8_t *key,
		size_t len, int *uncounted, unsigned long *heat)
{
	struct cds_ft_metadata *m = ft_debug_rank_meta_at(ft, key, len);

	if (!m)
		return -1;
	*uncounted = ft_rank_word_uncounted(ft_rank_word_load(m));
	*heat = ft_rank_heat_raw(m, ft_rank_epoch_now());
	return 0;
}

/*
 * _cds_ft_debug_rank_node_set_heat: find the node as
 * _cds_ft_debug_rank_node_at does, and store @heat as its heat at the
 * current epoch.  Return 0, or -1 when no node starts there.  Call it
 * when no writer runs.
 */
int _cds_ft_debug_rank_node_set_heat(struct cds_ft *ft, const uint8_t *key,
		size_t len, unsigned long heat);
int _cds_ft_debug_rank_node_set_heat(struct cds_ft *ft, const uint8_t *key,
		size_t len, unsigned long heat)
{
	struct cds_ft_metadata *m = ft_debug_rank_meta_at(ft, key, len);

	if (!m)
		return -1;
	ft_rank_heat_store(m, heat, ft_rank_epoch_now());
	return 0;
}

/*
 * _cds_ft_debug_rank_promote_t: set *@writer to the heat below which a
 * writer promotes a node (FT_RANK_PROMOTE_T, T).  Set *@reader to the
 * heat below which a rank query notes a candidate (FT_RANK_RD_T: 2T, or
 * the bench knob).
 *
 * _cds_ft_debug_rank_epoch: return the current epoch of the heat clock.
 */
void _cds_ft_debug_rank_promote_t(unsigned long *writer,
		unsigned long *reader);
void _cds_ft_debug_rank_promote_t(unsigned long *writer,
		unsigned long *reader)
{
	*writer = FT_RANK_PROMOTE_T;
	*reader = FT_RANK_RD_T;
}

unsigned long _cds_ft_debug_rank_epoch(void);
unsigned long _cds_ft_debug_rank_epoch(void)
{
	return ft_rank_epoch_now();
}

/*
 * _cds_ft_debug_rank_restate_slot_ryw: return the number of child slots,
 * over all tries, which a re-state walk read from its txn's records
 * rather than from the node (a same-trie move).
 */
unsigned long _cds_ft_debug_rank_restate_slot_ryw(void);
unsigned long _cds_ft_debug_rank_restate_slot_ryw(void)
{
	return uatomic_read(&ft_rank_restate_slot_ryw);
}

/*
 * _cds_ft_debug_rank_restate_absorbed_top: return the number of re-state
 * walks, over all tries, which started at the detach's collapse run
 * because the collapse absorbed the top.  See step 3a'' of
 * ft_rekey_graft_simple_attempt.
 */
unsigned long _cds_ft_debug_rank_restate_absorbed_top(void);
unsigned long _cds_ft_debug_rank_restate_absorbed_top(void)
{
	return uatomic_read(&ft_rank_restate_absorbed_top);
}

/*
 * _cds_ft_debug_rank_restate_counted_parent: return the number of
 * re-state walks, over all tries, whose publish point is below a counted
 * node.
 */
unsigned long _cds_ft_debug_rank_restate_counted_parent(void)
{
	return uatomic_read(&ft_rank_restate_counted_parent);
}

/*
 * Count the uncounted nodes at @nf and below, whose start depth is
 * @min_depth or more.  @depth is the start depth of @nf.
 */
static
unsigned long ft_debug_rank_uncounted_below(struct cds_ft *ft,
		struct cds_ft_inode_flag *nf, unsigned int depth,
		unsigned int min_depth)
{
	struct cds_ft_inode_flag *child;
	unsigned long n;
	uint8_t child_key = 0;
	int pivot = -1;

	if (!nf || ft_rank_flag_leaf(nf) || !ft_rank_flag_uncounted(ft, nf))
		return 0;
	nf = ft_resolve_skip_compressed(ft, nf);
	n = depth >= min_depth;
	if (ft_node_compressed(nf))
		return n + ft_debug_rank_uncounted_below(ft,
			ft_load_resolved(ft_compressed_node_ptr(nf)->child),
			depth + ft_compressed_node_ptr(nf)->len, min_depth);
	child = ft_node_get_direction(ft, nf, pivot, &child_key, FT_RIGHT,
			true);
	while (child) {
		n += ft_debug_rank_uncounted_below(ft, child, depth + 1,
			min_depth);
		pivot = child_key;
		child = ft_node_get_direction(ft, nf, pivot, &child_key,
				FT_RIGHT, true);
	}
	return n;
}

unsigned long _cds_ft_debug_rank_uncounted_nodes(struct cds_ft *ft)
{
	return ft_debug_rank_uncounted_below(ft,
		ft_root_dereference_acquire_prefetch(ft), 0, 0);
}

unsigned long _cds_ft_debug_rank_demoted_nodes(struct cds_ft *ft)
{
	return ft_debug_rank_uncounted_below(ft,
		ft_root_dereference_acquire_prefetch(ft), 0,
		ft->rank_initial_depth);
}

unsigned long _cds_ft_debug_rank_demoted_carries(struct cds_ft *ft)
{
#if defined(DEBUG_RCU) || defined(CONFIG_RCU_DEBUG)
	return uatomic_read(&ft->rank_demoted_carries);
#else
	(void) ft;
	return ULONG_MAX;
#endif
}

/*
 * TEST/DEBUG (NOT public API).  Promotion
 * (doc/design/ft-rank-stats-uncounted-hot-nodes.md, section 5.3).
 *
 * _cds_ft_debug_rank_epoch_advance: move the heat clock forward by @n
 * epochs, for every trie.  With 8 <= @n <= 65528, a node written in the
 * last 8 epochs cools down to a zero heat.  The epoch tag wraps at
 * 65536, so a node written 65528 epochs ago or more can look hot again.
 *
 * _cds_ft_debug_rank_promote_off: while @off, no writer promotes a node.
 * The reader promotions ignore it.
 */
void _cds_ft_debug_rank_epoch_advance(unsigned int n)
{
	uatomic_add(&ft_rank_epoch_bias, (unsigned long) n);
}

void _cds_ft_debug_rank_promote_off(int off)
{
	uatomic_store(&ft_rank_promote_off, off);
}

/*
 * TEST/DEBUG (NOT public API).  Reader promotion
 * (doc/design/ft-rank-stats-uncounted-hot-nodes.md, section 5.6).
 *
 * _cds_ft_debug_rank_reader_counts: copy the reader counts of the
 * process (FT_RRD_*) into @counts[0..@nr).  Return the number of counts
 * kept by this build: FT_RRD_NR in a debug build, 0 otherwise (the
 * counts are then 0).
 * _cds_ft_debug_rank_reader_miss: the next @n reader attempts which hold
 * the lane end as MISS, without the promotion.
 * _cds_ft_debug_rank_reader_lane_max: the longest lane episode of a
 * reader promotion, in ns; 0 outside debug builds.
 * _cds_ft_debug_rank_lane_hold: take the lane of @ft from this thread,
 * so that a reader's try fails.  @mode 1 takes the mutex, 2 also raises
 * @active and @global (a rank episode is global), 0 undoes the last
 * hold.  One hold at a time per process.
 */
unsigned int _cds_ft_debug_rank_reader_counts(unsigned long *counts,
		unsigned int nr)
{
	unsigned int i;

	for (i = 0; i < nr; i++) {
#if defined(DEBUG_RCU) || defined(CONFIG_RCU_DEBUG) || \
	defined(FT_BENCH_RANK_READER)
		counts[i] = i < FT_RRD_NR ? uatomic_read(&ft_rank_rd_dbg[i]) :
			0;
#else
		counts[i] = 0;
#endif
	}
#if defined(DEBUG_RCU) || defined(CONFIG_RCU_DEBUG) || \
	defined(FT_BENCH_RANK_READER)
	return FT_RRD_NR;
#else
	return 0;
#endif
}

#ifdef FT_BENCH_RANK_READER
/*
 * BENCH ONLY, not public API: built with FT_BENCH_RANK_READER, for
 * design section 5.6.12, test 13.
 *
 * _cds_ft_bench_rank_reader_set: make the rank queries note candidates
 * whose heat is below @t, and try up to @k of them per call.  @t
 * defaults to FT_RANK_READER_PROMOTE_T (2T).  The writers' T is
 * FT_RANK_PROMOTE_T.  @k is clamped to [1, FT_BENCH_RD_K_MAX].  Call it
 * before the readers start.
 *
 * _cds_ft_bench_rank_reader_redemotions: return the number of demotion
 * records which found a node that a reader had promoted (see
 * ft_bench_rd_set).
 */
void _cds_ft_bench_rank_reader_set(unsigned long t, unsigned int k);
unsigned long _cds_ft_bench_rank_reader_redemotions(void);

void _cds_ft_bench_rank_reader_set(unsigned long t, unsigned int k)
{
	if (k < 1)
		k = 1;
	if (k > FT_BENCH_RD_K_MAX)
		k = FT_BENCH_RD_K_MAX;
	uatomic_store(&ft_bench_rd_t, t);
	uatomic_store(&ft_bench_rd_k, k);
}

unsigned long _cds_ft_bench_rank_reader_redemotions(void)
{
	return uatomic_read(&ft_bench_rd_redemote);
}
#endif

void _cds_ft_debug_rank_reader_miss(unsigned int n)
{
	uatomic_store(&ft_test_rd_miss, n);
}

unsigned long _cds_ft_debug_rank_reader_lane_max(void)
{
	return uatomic_read(&ft_rank_lane_rd_ns_max);
}

static struct cds_fair_mutex_node ft_rank_hold_node;
static struct cds_ft *ft_rank_hold_ft;
static int ft_rank_hold_active;

void _cds_ft_debug_rank_lane_hold(struct cds_ft *ft, int mode)
{
	if (!mode) {
		if (!ft_rank_hold_ft)
			return;
		if (ft_rank_hold_active) {
			uatomic_dec(&ft_rank_hold_ft->lane.global);
			uatomic_dec(&ft_rank_hold_ft->lane.active);
		}
		(void) cds_fair_mutex_unlock(&ft_rank_hold_ft->lane.lock,
			&ft_rank_hold_node);
		ft_rank_hold_ft = NULL;
		ft_rank_hold_active = 0;
		return;
	}
	cds_fair_mutex_lock(&ft->lane.lock, &ft_rank_hold_node);
	ft_rank_hold_ft = ft;
	ft_rank_hold_active = mode == 2;
	if (ft_rank_hold_active) {
		uatomic_inc(&ft->lane.active);
		uatomic_inc(&ft->lane.global);
	}
}

void ft_rank_scope_follow_on_ext(struct cds_ft *ft, bool rcu)
{
	if (caa_unlikely(ft_rank_fo_nf != NULL))
		ft_rank_scope_follow_on(ft, rcu);
}

void ft_rank_fo_forget(struct cds_ft *ft, struct cds_ft_metadata *metadata)
{
	if (caa_unlikely(ft_rank_fo_nf != NULL) && ft_rank_fo_ft == ft &&
			ft_flag_to_metadata(ft, ft_rank_fo_nf) == metadata)
		ft_rank_fo_nf = NULL;
}

/*
 * TEST/DEBUG (NOT public API).  The promotion
 * (doc/design/ft-rank-stats-uncounted-hot-nodes.md, section 5.3).
 *
 * _cds_ft_debug_rank_promotions: the nodes @ft promoted.
 * _cds_ft_debug_rank_promote_root: promote @ft's root as a writer's
 * follow-on would, whatever its heat, in a writer scope of its own; from
 * a read-side section, outside any writer op.  Return an enum
 * ft_rank_promote_ret.
 * _cds_ft_debug_rank_take_gaveup: the takes of the process given up at
 * their time bound.  _cds_ft_debug_rank_lane_max: the longest lane
 * episode of a promotion, and of a recount step, in ns.
 * _cds_ft_debug_rank_gaveup: the promotions of @ft given up on a held
 * lock or a miss.
 * _cds_ft_debug_rank_fo_pending: true when this thread holds a writer's
 * follow-on candidate not consumed yet.
 * _cds_ft_debug_rank_set_commit_hook: call @fn at the start of every
 * commit of a dynamic trie, with the txn's locks held; NULL removes it.
 * _cds_ft_debug_rank_lane: the lane episodes of the process, and the time
 * all writers were held, in ns: the sum and the most.
 * _cds_ft_debug_rank_recount_passes: the passes @st completed.
 * _cds_ft_debug_rank_recount_miss: make the next @n promotions of a
 * recount step count as misses.
 * _cds_ft_debug_rank_uncounted_height: the height of the uncounted region
 * of @ft, from a read-side section.  The height of an uncounted node is 0
 * when all its children are counted, else 1 plus the most height of its
 * uncounted children.  The region's height is that of the root.  Return
 * -1 when nothing is uncounted.
 *
 * In a release build, a reader promotion moves none of
 * _cds_ft_debug_rank_promotions, _cds_ft_debug_rank_take_gaveup,
 * _cds_ft_debug_rank_lane_max, _cds_ft_debug_rank_gaveup and
 * _cds_ft_debug_rank_lane (FT_RANK_RD_STATS).
 */
unsigned long _cds_ft_debug_rank_promotions(struct cds_ft *ft)
{
	return uatomic_read(&ft->rank_promotions);
}

int _cds_ft_debug_rank_promote_root(struct cds_ft *ft)
{
	/*
	 * Run in a writer scope of its own, as a writer's follow-on does.
	 * The scope excludes COARSE writers.  On an exclusive trie, the
	 * caller is the only writer.  The exit runs no follow-on, since no
	 * commit in this scope noted a candidate.
	 */
	CDS_FT_SCOPED_WRITER(ft);

	return ft_rank_promote(ft, ft_root_dereference_acquire_prefetch(ft),
		true);
}

unsigned long _cds_ft_debug_rank_gaveup(struct cds_ft *ft)
{
	return uatomic_read(&ft->rank_gaveup);
}

void _cds_ft_debug_rank_set_commit_hook(void (*fn)(struct cds_ft *))
{
	ft_rank_commit_hook = fn;
}

void _cds_ft_debug_root_split_set_hook(void (*fn)(const struct cds_ft *));
long _cds_ft_debug_root_split_sum(struct cds_ft *ft);

/*
 * _cds_ft_debug_root_split_set_hook: call @fn after each successful
 * commit which changes the key count of a root split trie, outside a
 * bulk op.  The call comes before the commit adds its delta to a shard.
 * NULL removes the hook.  Test use: set it before the writers start.
 * See ft_root_split_hook for what a hook which blocks holds up.
 */
void _cds_ft_debug_root_split_set_hook(void (*fn)(const struct cds_ft *))
{
	ft_root_split_hook = fn;
}

/*
 * _cds_ft_debug_root_split_sum: return the sum of the shards of @ft as a
 * signed value, without the clamp of cds_ft_count_keys.  Return 0 when
 * @ft has no root split counter.
 */
long _cds_ft_debug_root_split_sum(struct cds_ft *ft)
{
	if (!ft->rank_root_split)
		return 0;
	return ft_root_split_sum(ft);
}

void _cds_ft_debug_rank_lane(unsigned long *episodes, unsigned long *ns,
		unsigned long *ns_max)
{
	*episodes = uatomic_read(&ft_rank_lane_episodes);
	*ns = uatomic_read(&ft_rank_lane_ns);
	*ns_max = uatomic_read(&ft_rank_lane_ns_max);
}

unsigned long _cds_ft_debug_rank_take_gaveup(void)
{
	return uatomic_read(&ft_rank_take_gaveup);
}

void _cds_ft_debug_rank_lane_max(unsigned long *prom, unsigned long *step)
{
	*prom = uatomic_read(&ft_rank_lane_prom_ns_max);
	*step = uatomic_read(&ft_rank_lane_step_ns_max);
}

unsigned long _cds_ft_debug_rank_recount_passes(
		struct cds_ft_rank_recount_state *st)
{
	return st->passes;
}

void _cds_ft_debug_rank_recount_miss(unsigned int n)
{
	ft_test_rc_miss = n;
}

static
long ft_debug_rank_height(struct cds_ft *ft, struct cds_ft_inode_flag *nf)
{
	struct cds_ft_inode_flag *c;
	unsigned int pos = 0;
	long h = -1;
	int slot;

	if (!nf || ft_rank_flag_leaf(nf) || !ft_rank_flag_uncounted(ft, nf))
		return -1;
	nf = ft_resolve_skip_compressed(ft, nf);
	while ((slot = ft_rank_next_slot(ft, nf, pos, &c)) >= 0) {
		long ch = ft_debug_rank_height(ft, c);

		pos = (unsigned int) slot + 1;
		if (ch > h)
			h = ch;
	}
	return h + 1;
}

long _cds_ft_debug_rank_uncounted_height(struct cds_ft *ft)
{
	return ft_debug_rank_height(ft, ft_root_dereference_acquire_prefetch(ft));
}

/*
 * TEST/DEBUG (NOT public API): true when this thread holds a writer's
 * follow-on candidate not consumed yet.
 */
int _cds_ft_debug_rank_fo_pending(void)
{
	return ft_rank_fo_nf != NULL;
}
