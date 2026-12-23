// SPDX-FileCopyrightText: 2012-2026 Mathieu Desnoyers <mathieu.desnoyers@efficios.com>
//
// SPDX-License-Identifier: LGPL-2.1-only

#ifndef _URCU_FRACTAL_TRIE_H
#define _URCU_FRACTAL_TRIE_H

/*
 * urcu/fractal-trie.h
 *
 * Userspace RCU library - Fractal Trie
 *
 * For use with URCU_API_MAP (API mapping of liburcu), include this
 * file _after_ including your URCU flavor.  The modern
 * <urcu/urcu-*.h> flavor headers clear the API mapping at the end of
 * the header; with those, use cds_ft_group_create_flavor() (explicit
 * flavor argument) instead of cds_ft_group_create().
 *
 * A concurrent, RCU-protected ordered trie. It maps variable-length
 * or fixed-length byte keys to user-defined nodes.
 *
 * Keys are opaque byte sequences. No byte value is reserved or used
 * as a sentinel: any byte value may appear at any position in a key.
 * This differs from tries that rely on NUL or other terminal
 * characters.
 *
 * Keys are ordered most-significant-byte first: the byte at offset 0
 * is the most significant and the last byte is the least significant.
 * This is the lexicographic order of the byte sequences. It is also
 * the big-endian form of an integer key. Ordered iteration and the
 * range queries (<=, >=, <, >) use this order.
 *
 * Lookups and traversals are wait-free under the RCU read-side lock.
 * They can proceed concurrently with mutations. The internal structure
 * is acyclic by construction: no sequence of concurrent updates can
 * introduce a cycle. So all lookups and traversals complete in bounded
 * time, with three exceptions.  These calls can start over when a writer
 * commits during them, so they are lock-free and not wait-free:
 * - in a group with rekey enabled, the lookups, cds_ft_count_keys,
 *   cds_ft_count_keys_prefix and the calls of the last item (see
 *   cds_ft_group_attr_set_rekey);
 * - in every group, cds_ft_count_keys_prefix, cds_ft_node_get_key and
 *   cds_ft_cell_get_key;
 * - with order statistics, cds_ft_lookup_nth, cds_ft_lookup_nth_last,
 *   cds_ft_iter_skip_forward and cds_ft_iter_skip_reverse.
 * One option makes some calls take locks:
 * cds_ft_group_attr_set_rank_reader_promote.
 * cds_ft_count_entries allocates memory, so it may block.
 *
 * The trie supports:
 *
 * - exact lookup;
 * - partial (prefix) match;
 * - ordered iteration;
 * - duplicate key chains;
 * - range queries (<=, >=, <, >).
 *
 * A longest-match lookup reports the deepest trie position matching a
 * prefix of the input key, even if that position has no external node.
 *
 * Performance characteristics:
 *
 * - Lookup: At most 2 cache-line accesses per key byte.
 * - Ordered traversal: At most 3 cache-line accesses per node.
 *
 * Prefix / path compression:
 *
 * Chains of single-child nodes along a shared prefix are
 * path-compressed automatically and transparently; no configuration
 * is required.  Compression can be disabled at compile time with
 * -DNO_FEATURE_FT_COMPRESS, and the related skip-compressed lookup
 * optimization with -DNO_FEATURE_FT_SKIP_COMPRESSED.
 *
 * Memory use:
 *
 * Internal nodes are reclaimed via RCU (call_rcu), so readers never
 * access freed memory even for the trie's own internal structure.
 * Internal nodes adapt to the key population automatically. Memory
 * efficiency is comparable to adaptive radix tree schemes, with no
 * user tuning or configuration.
 *
 * Resident memory (RSS) overstates the actual *cache-hot* working set.
 * The RSS of a Fractal Trie is higher than that of other trie
 * implementations, but its cache-hot set can be denser.
 *
 * Graft, graft-swap, detach, and merge:
 *
 * These operations move entire sub-tries between trie instances within
 * the same group. Merge combines the sub-tries instead of moving them.
 *
 * "O(1)" below means independent of the subtree size. It does not mean
 * one store: the write-side cost is more than a single pointer store.
 *
 * Each of these operations also unlinks content from a source trie.
 * Graft-swap unlinks content from the destination too. So when
 * concurrent readers are possible, the operation may issue a
 * synchronize_rcu. This drains the readers of the unlinked content
 * before its nodes are reclaimed.
 *
 * What concurrent readers see is still published atomically. A reader
 * observes either the complete prior state or the complete result,
 * never a partial state.
 *
 * - Graft (cds_ft_graft) attaches the content of a source trie
 *   at a key position in a destination trie. The destination
 *   must have no content at or below the graft point. On
 *   success the source trie becomes empty and can be reused or
 *   destroyed.
 *
 * - Graft-swap (cds_ft_graft_swap) exchanges the content at a
 *   key position in a destination trie with the content of
 *   another trie. Unlike plain graft, the destination does not
 *   need to be empty at the graft point: any pre-existing
 *   content is moved into the swap trie. Concurrent readers
 *   see either the old content or the new content, never an
 *   empty intermediate state.
 *
 * - Detach (cds_ft_detach) removes the sub-structure rooted at
 *   a key position. It returns it as a new, independent trie
 *   instance. The key lengths of that instance are relative to the
 *   detach point.
 *
 * - Merge-at (cds_ft_merge_at) combines a source sub-trie into a
 *   destination and re-keys it. The content under a source prefix is
 *   unioned into the destination under a possibly different prefix.
 *   Each moved key keeps whatever suffix follows the prefix. Unlike
 *   graft, the destination may already hold entries under that
 *   prefix: the two sub-tries are unioned and same-key duplicate
 *   chains are concatenated.
 *
 *   Merge-at expresses re-keying patterns such as archive moves, tier
 *   promotion and partition rename. A detach + graft pair cannot
 *   express them on a fixed-length group. There, the source and
 *   destination prefixes must be of equal length, so that the moved
 *   keys keep the fixed length.
 *
 * - Merge (cds_ft_merge) is the same-prefix case of merge-at. A
 *   single key is both the source selector and the destination
 *   attach point, so nothing is re-keyed. A zero-length key merges
 *   two whole tries at the root.
 *
 * - Rekey (cds_ft_rekey_graft / cds_ft_rekey_merge) moves a subtree
 *   to a new key WITHIN one trie. It is the same-trie analog of graft
 *   and merge-at. Graft requires an empty destination. Merge unions
 *   into an occupied one. The source and destination keys must be
 *   disjoint, and the trie must be EAGER (not speculative). Same-trie
 *   moves are their own entry points because they are made coherent
 *   for concurrent readers. cds_ft_merge_at is cross-trie only.
 *
 * Root-level operations (key_len 0) work with both fixed-length
 * and variable-length key groups. Non-root operations (key_len
 * > 0) require a variable-length key group
 * (CDS_FT_LEN_VARIABLE): in a fixed-length group every key
 * must equal the group's fixed length, so a shorter prefix
 * needed to address an interior graft or detach point cannot be
 * expressed, and the call returns
 * CDS_FT_STATUS_INVALID_ARGUMENT_ERROR.
 *
 * Together, these operations serve as the transplant, exchange and
 * split primitives for bulk operations.
 *
 * A typical bulk-load pattern has two steps:
 *
 *   1. Populate a staging trie offline, with no RCU or locking
 *      overhead.
 *   2. Graft it into the live trie in a single O(1) step.
 *
 * This keeps the writer critical section minimal, regardless of the
 * number of nodes being moved.
 *
 * A complementary bulk-removal pattern has three steps:
 *
 *   1. Detach (or graft-swap) a sub-trie in O(1).
 *   2. Wait for a single grace period.
 *   3. Drain the detached trie locally.
 *
 * This reduces the cost from one grace period per node to one grace
 * period in total.
 *
 * Reader contract:
 *
 * Every read-side operation (lookup, traversal, iteration,
 * count, ...) must satisfy the discipline matching the trie's
 * mode:
 *
 *   Concurrent mode (default):
 *     - the RCU read-side lock is held by the caller for the
 *       duration of the read, OR
 *     - the caller guarantees mutual exclusion against concurrent
 *       mutations on this trie (e.g. by holding a lock that
 *       serialises all mutations).  Bulk operations are mutations
 *       too: cds_ft_graft, cds_ft_graft_swap, cds_ft_detach,
 *       cds_ft_merge, cds_ft_merge_at, cds_ft_rekey_graft and
 *       cds_ft_rekey_merge.
 *
 *   Exclusive mode:
 *     - the caller guarantees mutual exclusion against any
 *       concurrent access on this trie.  Exclusive-mode mutations
 *       assume that there are no concurrent readers.  They skip
 *       the RCU synchronisation primitives (synchronize_rcu,
 *       call_rcu).  So holding the RCU read-side lock on its own
 *       does not protect against use-after-free in this mode.
 *
 * The library never calls rcu_read_lock() on a READER's behalf.
 * (Point updates differ: see "Mutation API" below.)
 *
 * If FEATURE_FT_EXCL_VALIDATE is compiled in, the library
 * *validates* the discipline above and aborts on violation.  It
 * does not enforce the discipline.  Compliance is the caller's
 * responsibility.  The validator catches:
 *
 *   - writer/writer overlap in any mode;
 *   - reader/writer overlap in exclusive mode;
 *   - reader/writer overlap in concurrent mode for readers that did
 *     not hold the RCU read-side lock at entry (i.e. readers
 *     asserting the mutex-claim path).  Readers that did hold the
 *     RCU read-side lock are permitted to overlap with a single
 *     writer.
 *
 * Detection in concurrent mode is point-in-time.  Consider a reader
 * that holds neither the RCU read-side lock nor an external mutex.
 * It is not detected if it overlaps with no writer in this run.
 *
 * Per-function comments below that say "the RCU read-side lock
 * must be held" describe the concurrent-mode case.  In exclusive
 * mode the caller's mutual exclusion replaces that requirement.
 *
 * Caller Duties:
 *
 * The library trusts its caller, not the keys.  To keep memory and
 * latency bounded when keys are hostile, the caller must ensure:
 *   - a bound on the number of keys, or on the memory of the tries.  The
 *     library has no quota of its own.
 *   - a bound on the number of nodes under one key.  An insert of a
 *     duplicate walks the whole chain of that key.  It holds the lock of
 *     the node which holds the chain while it walks.  So N inserts of one
 *     key cost O(N^2), and the other writers which need that lock wait.
 *     If a peer chooses the keys, use cds_ft_insert_unique() or count the
 *     duplicates.
 *   - a bound on the size of one operation.  One transaction holds fewer
 *     than 2^30 records.  cds_ft_remove_all() makes at least one record
 *     per node of the chain, so it supports fewer than 2^30 nodes under
 *     one key.  A merge supports fewer than 2^31 keys.  Past either
 *     limit, the behaviour is undefined.
 *   - memory for writers.  Most operations which fail to allocate return
 *     CDS_FT_STATUS_MEMORY_ERROR and change nothing.  A few steps come
 *     after the point where the operation can still be undone.  There, a
 *     failed allocation calls abort().
 *   - quiescent states at a steady rate under QSBR, or short read-side
 *     critical sections under the other flavors.  Retired memory is
 *     freed only after a grace period.
 *   - per-CPU call_rcu workers (create_all_cpu_call_rcu_data()).  One
 *     default worker cannot keep up with concurrent writers.
 *   - rank statistics only where the count queries need them.  Every
 *     count-changing writer then updates the root count, so writers
 *     serialize on the root.  An uncounted depth or the dynamic mode
 *     avoids this: see cds_ft_group_attr_set_rank_uncounted_depth and
 *     cds_ft_group_attr_set_rank_dynamic.
 *   - no call to cds_ft_compact inside a read-side critical section, and
 *     no RCU-protected reference held across it.  On a shared trie, each
 *     relocation frees memory only after a grace period.  Under QSBR, the
 *     call reports quiescent states for the calling thread.
 *
 * Iterator Lifecycle and RCU Locking:
 *
 * The `cds_ft_iter` object can operate in two cache modes.  Select the
 * mode with cds_ft_iter_set_cache_mode().
 *
 * CDS_FT_ITER_CACHED (default):
 *
 * The iterator reuses its current position (the result node) to
 * accelerate subsequent sequential operations.  Examples are
 * cds_ft_next(), cds_ft_prev() and cds_ft_remove_all().  cds_ft_remove() and
 * cds_ft_replace() take the target node explicitly: see their note
 * below.
 *
 * The position is an RCU-protected pointer.  So the RCU read-side
 * lock must be held CONTINUOUSLY between the operation that populates
 * the iterator (e.g., cds_ft_lookup) and the operation that reuses it.
 * If the RCU read-side lock is dropped, the cached position may
 * reference memory reclaimed after a grace period.
 *
 * On an exclusive trie (cds_ft_make_exclusive), an update frees the
 * memory it retires at once, with no grace period.  So a cached position
 * does not survive the caller's own updates, even under the read-side
 * lock.  Before an update, call cds_ft_iter_bind_key() on each iterator
 * which you reuse after it.
 *
 * If you need to drop the RCU read-side lock between operations, call
 * cds_ft_iter_bind_key() WHILE STILL HOLDING the lock.
 * cds_ft_iter_bind_key() snapshots the iterator's current key into its
 * own storage and clears the cached position.  The next position-reusing
 * operation (e.g., cds_ft_remove_all) then falls back to a safe, fresh
 * top-down traversal by that key.
 *
 * Clearing the node pointer alone would not be enough: the snapshot
 * matters.  In a speculative group configured with a leaf-key offset,
 * the cached key is held as a live REFERENCE into the result node.
 * That reference is valid only while the read-side lock is held.  Bind
 * copies the key out before that node can be reclaimed.
 *
 * Example A (Continuous lock -- fast):
 * rcu_read_lock();
 * cds_ft_lookup(ft, iter);
 * cds_ft_remove(ft, iter, cds_ft_iter_node(iter)); // node still live; no re-descent
 * rcu_read_unlock();
 *
 * Example B (Dropped lock -- snapshot the key, re-derive from it):
 * Bind the key while STILL HOLDING the lock.  After the unlock the cached
 * position is gone but the key is retained, so a position-reusing
 * operation re-descends by it.  cds_ft_remove_all takes no node argument.
 * With the cached position cleared, it derives everything from the key,
 * under the writer mutex alone:
 *
 * rcu_read_lock();
 * cds_ft_lookup(ft, iter);
 * cds_ft_iter_bind_key(iter);         // snapshot the key + drop cached position
 * rcu_read_unlock();
 * ...
 * lock(&writer_mutex);
 * cds_ft_remove_all(ft, iter, &head); // re-descends by the snapshotted key
 * unlock(&writer_mutex);
 *
 * cds_ft_remove() and cds_ft_replace() take the target node explicitly
 * (@node / @old_node).  This is normally cds_ft_iter_node(iter), the
 * iterator's current position.  They dereference it directly via
 * @node->prev, with no re-descent.  The RCU read-side lock must
 * therefore be held CONTINUOUSLY from when that node was obtained until
 * the call, so the node has not been reclaimed.
 *
 * After a dropped lock the node is stale.  Look it up again under the
 * lock and pass the fresh node.  Bind resets the iterator's cached
 * position but cannot refresh a node you already hold.
 *
 * Note: CDS_FT_ITER_UNCACHED iterators do not require this.  After each
 * operation, the cached position is discarded automatically and any
 * referenced key is snapshotted.
 *
 * Debug validation (URCU_FRACTAL_TRIE_DEBUG_PATH):
 *
 * Building with URCU_FRACTAL_TRIE_DEBUG_PATH defined enables run-time
 * detection of stale cached positions.  Each position records an RCU
 * grace-period snapshot when populated and checks it on reuse.  If a
 * full grace period has elapsed since the position was populated, the
 * cached pointer may reference freed memory.  The program then aborts
 * with a diagnostic.  struct cds_ft_iter is opaque, so this option
 * does not affect the application ABI: only the library needs to be
 * rebuilt.
 *
 * CDS_FT_ITER_UNCACHED:
 *
 * The iterator discards its cached position after each operation
 * returns. Every subsequent operation performs a fresh top-down
 * traversal from the root for the current key. The RCU read-side lock
 * only needs to be held during each individual operation and while
 * accessing the returned node. It may be dropped between operations.
 *
 * This mode suits iteration patterns where the caller needs to drop
 * the RCU read-side lock between steps.  Examples are performing
 * blocking work and acquiring other locks.
 *
 * Example C (Uncached mode, per-step locking with refcount):
 * cds_ft_iter_set_cache_mode(iter, CDS_FT_ITER_UNCACHED);
 * rcu_read_lock();
 * cds_ft_for_each_rcu(ft, iter) {
 *         struct my_entry *e = cds_ft_entry(
 *                 cds_ft_iter_node(iter),
 *                 struct my_entry, ft_node);
 *         refcount_inc(&e->refcount);
 *         rcu_read_unlock();
 *
 *         do_blocking_work(e);
 *         refcount_dec(&e->refcount);
 *
 *         rcu_read_lock();
 * }
 * rcu_read_unlock();
 *
 * A RANGE LOOKUP IS NOT A SNAPSHOT.  A range lookup does not see the trie at
 * one single moment.  Other threads can insert and remove keys during the call.
 * This holds for cds_ft_lookup_le, _ge, _lt, _gt, _first and _last.  It also
 * holds for cds_ft_next and cds_ft_prev:
 *  - The call does not skip a key which stays in the trie during the whole
 *    call.  The one exception is a step from a removed key (see below).
 *  - It can skip a key inserted during the call, and return one further away.
 *    For example, the trie holds "abc", but not "ab" or "a".  A thread calls
 *    cds_ft_lookup_lt from "abc".  During the call, another thread inserts
 *    "ab", then "a".  The call can return "a", although "ab" is nearer and was
 *    inserted first.
 *  - It can return a key which is removed during the call.
 *
 * A step from a removed key can use old neighbours.  cds_ft_next and
 * cds_ft_prev can start from the cached position.  If the key at that position
 * was removed, the step can use the neighbours which it had when it was
 * removed.  So the step can skip a key inserted after that removal, even one
 * inserted before the call.  It can also return a key which was removed before
 * the call.  cds_ft_lookup_gt and cds_ft_lookup_lt do the same when they start
 * from the cached position.  They do not after cds_ft_iter_set_key().
 *
 * To avoid this, use the CDS_FT_ITER_UNCACHED mode, or call
 * cds_ft_iter_bind_key() before the step.  The step then descends from the
 * root.
 *
 * AN ITERATOR DOES NOT FOLLOW A REKEY.  An iterator is at a key, not at a
 * node.  A rekey (cds_ft_rekey_graft, cds_ft_rekey_merge) can move the node
 * which the iterator found to another key.  The iterator then stays at the
 * old key, in both cache modes.  On an exclusive trie, this needs a call to
 * cds_ft_iter_bind_key() before the rekey, as before any update (see above).
 *
 * After the rekey:
 *  - cds_ft_next, cds_ft_prev, cds_ft_iter_skip_forward and
 *    cds_ft_iter_skip_reverse start from the old key.
 *  - cds_ft_iter_get_key returns the old key.  To get the new key, call
 *    cds_ft_node_get_key on the node.
 *  - cds_ft_remove and cds_ft_replace return CDS_FT_STATUS_NOT_FOUND for the
 *    moved node.  To act on it, first look up its new key with the iterator.
 *  - cds_ft_remove_all acts on the old key, not on the moved node.  If other
 *    nodes are at the old key now, it removes them.  Otherwise it returns
 *    CDS_FT_STATUS_NOT_FOUND.
 *
 * So a rekey does not make a scan with an iterator go backwards.  But the scan
 * can miss a moved key, or return its node twice, under the old key and under
 * the new one.  To prevent this, take a hold before the scan: see
 * cds_ft_rekey_hold_sync.
 *
 * Include this file _after_ including your URCU flavor.
 */

#include <urcu/compiler.h>
#include <urcu-call-rcu.h>
#include <urcu-flavor.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdbool.h>
#include <limits.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Opaque types forward declarations. */
struct cds_ft;
struct cds_ft_attr;
struct cds_ft_group_attr;
struct cds_ft_iter;
struct cds_ft_group;
struct cds_ft_cell;	/* opaque ordered-list cell handle (cell batch API) */

/* Fractal Trie lookup and mutation constants. */
/*
 * As a key length argument, CDS_FT_LEN_DEFAULT means the group's fixed key
 * length.  Its value is SIZE_MAX.  So a fixed-length group accepts a length
 * of SIZE_MAX, and reads its fixed number of bytes from @key.  A
 * variable-length group refuses it.  Check a length which comes from an
 * untrusted source, such as the network, before the call: on a fixed-length
 * group, the library reads that many bytes even if @key is shorter.
 */
#define CDS_FT_LEN_DEFAULT		SIZE_MAX

/* Fractal Trie attribute constants. */
#define CDS_FT_LEN_VARIABLE		SIZE_MAX
#define CDS_FT_MAX_LEN_UNLIMITED	SIZE_MAX
#define CDS_FT_KEY_MAP_SIZE		256

/*
 * Status codes returned by Fractal Trie operations.
 *
 * Success codes are >= 0. Error codes are < 0. Callers can test
 * (ret < 0) to catch all errors.
 */
enum cds_ft_status {
	/* Success return codes (>= 0). */
	CDS_FT_STATUS_OK			= 0,	/* Operation completed successfully. */
	CDS_FT_STATUS_NOT_FOUND			= 1,	/* No node found. */
	CDS_FT_STATUS_DUPLICATE_FOUND		= 2,	/* Duplicate node exists. */
	CDS_FT_STATUS_INTERNAL_MATCH		= 3,	/* Match ends at an internal node. */

	/* Error return codes (< 0). */
	CDS_FT_STATUS_INVALID_ARGUMENT_ERROR	= -1,	/* Invalid argument. */
	CDS_FT_STATUS_MEMORY_ERROR		= -2,	/* Memory allocation failure. */
	CDS_FT_STATUS_OVERFLOW_ERROR		= -3,	/* Buffer too small for key length. */
	CDS_FT_STATUS_BUSY_ERROR		= -4,	/* Resource busy. */
	CDS_FT_STATUS_POPULATED_ERROR		= -5,	/* Destination already populated. */
	CDS_FT_STATUS_INTEGRITY_ERROR		= -6,	/* Integrity verification failure. */
	CDS_FT_STATUS_NOT_SUPPORTED		= -7	/* Operation unavailable for this trie's configuration (e.g. node-cursor ordered walk on a list-off trie), or feature not compiled in. */
};

/*
 * Lookup optimization hint for a Fractal Trie group.
 *
 * Selects the trie's descent encoding to favour one lookup style
 * over the other.  Both styles return precise (verified) results;
 * the choice only affects per-step cost on the descent and which
 * lookup API is the cheapest to use.
 */
enum cds_ft_lookup_optimization {
	/*
	 * CDS_FT_LOOKUP_OPTIMIZE_SPECULATIVE (default):
	 *   Cheapest for cds_ft_lookup_candidate_key and
	 *   cds_ft_speculative_lookup_key.  cds_ft_eager_lookup_key
	 *   still works, at a small extra per-step cost.
	 */
	CDS_FT_LOOKUP_OPTIMIZE_SPECULATIVE = 0,

	/*
	 * CDS_FT_LOOKUP_OPTIMIZE_EAGER:
	 *   Cheapest for cds_ft_eager_lookup_key.
	 *   cds_ft_lookup_candidate_key and cds_ft_speculative_lookup_key
	 *   still work, without the speculative descent's savings.
	 */
	CDS_FT_LOOKUP_OPTIMIZE_EAGER,
};

/*
 * NUMA placement policy for a Fractal Trie group's internal-node
 * allocator.  Affects where the kernel places pages backing the
 * group's internal/compressed-node arenas.  No effect on caller-
 * provided external node storage.
 */
enum cds_ft_numa_policy {
	/*
	 * CDS_FT_NUMA_DEFAULT: honor an explicit per-process NUMA policy, but
	 * interleave the library's arenas when none is set.  The three cases:
	 *
	 *   - The process set MPOL_BIND / PREFERRED / LOCAL.  This is done
	 *     with numactl --membind / --preferred / --localalloc, with
	 *     set_mempolicy or with numa_set_*.  The library applies no
	 *     mbind() of its own and the kernel honors that policy.  An
	 *     explicit application intent is never overridden.
	 *   - process set MPOL_INTERLEAVE (numactl --interleave): upgraded to
	 *     the library's THP-friendly 2 MiB-granular interleave.
	 *   - no process policy set (would be first-touch): the library
	 *     interleaves its own arenas across the allowed nodes itself
	 *     (equivalent to CDS_FT_NUMA_INTERLEAVE).
	 *
	 * That last case is why this is NOT plain first-touch.  A Fractal
	 * Trie is a shared, read-mostly, random-access structure.  First-touch
	 * piles it onto the builder's node, with two effects:
	 *
	 *   - one memory controller bottlenecks every other node's readers;
	 *   - Linux auto-NUMA-balancing thrashes the unbound pages (PTE-scan
	 *     + TLB-shootdown storms).
	 *
	 * Interleaving the library's OWN arenas avoids that by default.  The
	 * library never touches application memory.  It still defers to any
	 * policy the application stated.
	 *
	 * This is the default value of a freshly-created group attr.  To force
	 * a placement regardless of process policy, use INTERLEAVE or LOCAL.
	 * The env var CDS_FT_NUMA_INTERLEAVE=0 globally disables the library's
	 * mbind().
	 */
	CDS_FT_NUMA_DEFAULT = 0,

	/*
	 * CDS_FT_NUMA_INTERLEAVE: round-robin the trie's memory
	 * across the calling thread's allowed NUMA nodes in 2 MiB
	 * chunks.
	 *
	 * Best for workloads with concurrent readers distributed across
	 * NUMA nodes.  Every reader sees the same balanced cross-node
	 * access pattern.  So the worst-case cross-NUMA cost is bounded
	 * by (NR_NODES - 1) / NR_NODES of accesses.  Each 2 MiB chunk
	 * prefers a single node, which enables transparent hugepage
	 * collapse.  When that node is full, the chunk's pages go to
	 * another node.
	 */
	CDS_FT_NUMA_INTERLEAVE,

	/*
	 * CDS_FT_NUMA_LOCAL: explicit first-touch placement.  Pages
	 * land on whichever NUMA node first faults them (typically the
	 * writer thread).  Mechanically the library skips its own mbind().
	 * The distinction from DEFAULT: LOCAL forces first-touch even when
	 * no process policy is set, whereas DEFAULT interleaves in that
	 * case.  Use LOCAL when you specifically want the trie on the
	 * faulting thread's node.
	 *
	 * Best for single-threaded workloads and for tries accessed
	 * exclusively by threads on the writer's node.  Readers
	 * distributed over several nodes pay full cross-NUMA latency for
	 * every access, since all pages live on one node.
	 */
	CDS_FT_NUMA_LOCAL,
};

/*
 * Iterator cache mode.
 *
 * Controls whether the iterator reuses its cached position across
 * operations or re-descends from the root each time.
 */
enum cds_ft_iter_cache_mode {
	/*
	 * CDS_FT_ITER_CACHED (default):
	 *   The iterator reuses its current position between operations,
	 *   so next/prev/remove_all continue from it instead of
	 *   re-descending from the root.
	 *   The RCU read-side lock must be held CONTINUOUSLY between the
	 *   operation that populates the iterator and any operation that
	 *   reuses its position.  Otherwise the position may reference
	 *   memory reclaimed after a grace period.
	 */
	CDS_FT_ITER_CACHED = 0,

	/*
	 * CDS_FT_ITER_UNCACHED:
	 *   The iterator discards its cached position after each
	 *   operation returns. Every subsequent operation performs a
	 *   fresh top-down traversal from the root for the current key.
	 *   The RCU read-side lock must be held only during each
	 *   individual operation and while accessing the returned
	 *   node.  It may be dropped between operations.
	 *
	 *   This mode is suitable for iteration patterns where the
	 *   caller needs to drop the RCU read-side lock between steps
	 *   (e.g. to perform blocking work, acquire mutexes, or call
	 *   into subsystems that must not run in an RCU critical
	 *   section).
	 *
	 *   Example (uncached, per-step locking with refcount):
	 *
	 *     cds_ft_iter_set_cache_mode(iter,
	 *                               CDS_FT_ITER_UNCACHED);
	 *     rcu_read_lock();
	 *     cds_ft_for_each_rcu(ft, iter) {
	 *             struct my_entry *e = cds_ft_entry(
	 *                     cds_ft_iter_node(iter),
	 *                     struct my_entry, ft_node);
	 *             refcount_inc(&e->refcount);
	 *             rcu_read_unlock();
	 *
	 *             do_blocking_work(e);
	 *             refcount_dec(&e->refcount);
	 *
	 *             rcu_read_lock();
	 *     }
	 *     rcu_read_unlock();
	 */
	CDS_FT_ITER_UNCACHED = 1,
};

/*
 * Duplicate nodes with the same key are chained into a doubly-linked
 * list. The last item of this list has a NULL next pointer.
 * The node needs to be zeroed or initialized with cds_ft_node_init
 * before being inserted into a Fractal Trie.
 *
 * The prev pointer is library-internal and must not be accessed by the
 * application; walk duplicate chains through next, via
 * cds_ft_node_next_rcu() or the cds_ft_for_each_duplicate*() macros.
 *
 * Note that removal from a Fractal Trie does _not_ reset node->next,
 * because it can still be accessed by concurrent RCU readers. After
 * removing a node, the user must wait for a grace period (e.g. via
 * call_rcu() or synchronize_rcu()) and then re-initialize the node.
 * Only then may the node be re-inserted.
 *
 * This structure must be aligned on 8 bytes, on 32-bit architectures
 * too: the library keeps tags in the three low bits of a node pointer.
 * A 32-bit compiler aligns it on 4 bytes only.  There, give the member
 * an 8-byte alignment, for example with __attribute__((aligned(8))).
 * An insert, a replace or a remove of a node whose address is not a
 * multiple of 8 returns CDS_FT_STATUS_INVALID_ARGUMENT_ERROR.
 */
/*
 * ☞ BOTH WORDS ARE TRANSACTED SLOTS.  src/fractal-trie/fractal-trie-internal.h
 * carries THE TRANSACTED-SLOT REGISTER, which is authoritative for owner and
 * record kind.  The summary for these two words:
 *
 * @next -- the duplicate-chain forward link.  It is EXCLUDED by one of:
 *
 *   - the chain HOLDER's node lock (the holder is the head's immediate
 *     parent);
 *   - the FT-wide writer lock instead, for a bulk run-append.
 *
 * A store to @next is a single-writer (SW) park.  It checks no old
 * value.  What excludes other writers is the lock above, together with a
 * re-read of @next while that lock is held.
 * Bit 0 is the engine tag, bit 1 the removal MARK.
 * ☠ A MARKED @next IS TERMINAL.  The append refuses it.
 *
 * @prev -- OVERLOADED: the role decides the encoding.
 *
 *   - On a chain MEMBER it names the predecessor NODE.  Headness is
 *     ft_node_external(prev), which is why this is not a kernel-style
 *     pprev.
 *   - On the HEAD it names the key's cell (tagged bit 0), with the
 *     ordered list on or off.
 *
 * Owner is the holder either way.  Recorded with the FLIP-PROXY tag (0xF),
 * never the bit-0 hlist tag, because the resting value can itself carry
 * bit 0.
 * ☠ Reading it: a head's prev may carry a PARKED PROXY.  Stripping bit 0
 * alone then yields a misaligned descriptor address.  Resolve through
 * ft_dereference_prev_resolved unless you hold the holder or the bulk gate.
 */
struct cds_ft_node {
	void *prev;			/* library-internal back-reference; do not access */
	struct cds_ft_node *next;
};

/*
 * Library-internal: bit 1 of cds_ft_node.next is a removal tombstone.  The
 * mutation side sets it when the node leaves the trie.  A position-based
 * remove can then detect an already-removed node in O(1), without
 * re-descending.  Every chain traversal masks it off.
 *
 * Bit 0 is reserved for the transactional engine's in-band proxy tag, so
 * that the duplicate chain can be committed as a concurrent transaction.
 * A mid-commit "next" carries the proxy on bit 0.  The accessor below
 * resolves it once the chain rides the engine.
 *
 * The insert and replace entries refuse a node which is not aligned on
 * 8 bytes.  So bits 0 and 1 of a pointer to a node are always free.
 *
 * Applications must therefore not read cds_ft_node.next directly.  Walk
 * duplicate chains via cds_ft_node_next_rcu() (which masks the bit), or
 * via the cds_ft_for_each_duplicate*() macros built on it.  Treat a
 * removed node as opaque until re-initialized with cds_ft_node_init().
 */
#define CDS_FT_NODE_REMOVED_FLAG	2UL

/*
 * Library-internal: bit 0 of cds_ft_node.next is the transactional engine's
 * in-band proxy tag (equal to URCU_TXN_TAG; asserted in the library).  A
 * duplicate-chain successor read observes it only while a concurrent bulk
 * commit is in flight.  An example of such a commit is a merge appending a
 * src run at this chain's tail.
 *
 * cds_ft_cell_node() tests the same bit in a cell's node pointer.  A proxy
 * there carries another library tag, which also has bit 0 set.
 */
#define CDS_FT_NODE_TXN_PROXY_TAG	1UL

/*
 * Library-internal back-end for the proxy path of cds_ft_node_next_rcu().
 * @raw is the value of @node->next, and it carries the engine proxy tag (an
 * in-flight commit).  Load @node->next again within a resolve section,
 * resolve it to the committed successor, then strip the removal tombstone.
 *
 * Deliberately NOT inlined, for two reasons:
 *
 *   - a duplicate-chain walk is not a fast path;
 *   - keeping it out of line keeps the transactional engine (and its
 *     headers) opaque to API users.
 *
 * Reach it only through cds_ft_node_next_rcu().
 */
extern struct cds_ft_node *cds_ft_node_next_resolve(struct cds_ft_node *node,
		void *raw);

static inline
struct cds_ft_node *_cds_ft_node_next_rcu(struct cds_ft_node *node, void *raw)
{
	if (caa_unlikely((uintptr_t) raw & CDS_FT_NODE_TXN_PROXY_TAG))
		return cds_ft_node_next_resolve(node, raw);
	return (struct cds_ft_node *) ((uintptr_t) raw & ~CDS_FT_NODE_REMOVED_FLAG);
}

/*
 * rcu_dereference of a duplicate's successor.  Common case: strip the removal
 * tombstone (CDS_FT_NODE_REMOVED_FLAG) inline.  If the value instead carries the
 * engine proxy tag (a bulk commit mid-flight on this chain's tail), resolve it
 * out of line via cds_ft_node_next_resolve().
 */
#define cds_ft_node_next_rcu(node)					\
	__extension__ ({						\
		struct cds_ft_node *__cds_ft_n = (node);		\
		_cds_ft_node_next_rcu(__cds_ft_n,			\
			(void *) rcu_dereference(__cds_ft_n->next));	\
	})

#define cds_ft_entry(ptr, type, member)		caa_container_of(ptr, type, member)

/*
 * cds_ft_node_init - Initialize Fractal Trie node.
 * @node: The node.
 */
static inline
void cds_ft_node_init(struct cds_ft_node *node)
{
	node->prev = NULL;
	node->next = NULL;
}

/*
 * External-node arena with end-of-zone over-read safety.  It suits
 * application leaf structures (those containing a struct cds_ft_node)
 * when the caller needs a trailing readable pad past stored keys for
 * SIMD-friendly comparison.
 *
 * Pattern: the application embeds struct cds_ft_node in its own leaf
 * struct.  It allocates each leaf from this arena via
 * cds_ft_external_arena_alloc and inserts it into the trie.  Every
 * allocation is guaranteed at least 32 bytes of padding past its last
 * byte that are safe to over-read.  So the library's SIMD leaf compare
 * never faults reading past a stored key.
 *
 * Lifetime: all-or-nothing.  cds_ft_external_arena_destroy frees
 * every allocation served by the arena.  The caller is responsible
 * for ensuring no RCU readers (and no remaining trie keys) reach
 * any allocation before destroy.
 *
 * Allocations are 8-byte aligned and zero-initialised.
 *
 * NUMA: each range is placed with CDS_FT_NUMA_DEFAULT.  With no process
 * policy, the range is interleaved across the allowed nodes: each 2 MiB
 * chunk prefers (MPOL_PREFERRED) one node.  When that node is full, its
 * pages go to another node.  A process interleave policy
 * (e.g. numactl --interleave) gets the same 2 MiB interleave.  A process
 * BIND, PREFERRED or LOCAL policy is left to the kernel at fault time.
 * CDS_FT_NUMA_INTERLEAVE=0 in the environment skips all of this, so pages
 * land on the node that first touches them.
 *
 * Thread-safety: cds_ft_external_arena_alloc is internally
 * synchronised by a per-arena mutex, so multiple writer threads may
 * share a single arena.  cds_ft_external_arena_destroy is NOT
 * synchronised and must be called once, with no concurrent users.
 */
struct cds_ft_external_arena;
struct cds_ft_external_arena_attr;

/*
 * cds_ft_optimize - Per-arena page-size policy: trade RSS against throughput.
 *
 * CDS_FT_OPTIMIZE_THROUGHPUT (default): advise 2 MiB transparent hugepages.
 *   Cuts DTLB misses on large tries (measured +7% T1 / +14% T192 on the
 *   internal node arena).  A 2 MiB-advised range faults a whole hugepage on
 *   first touch, so a small / sparse trie pays a ~2 MiB RSS floor per range.
 *
 * CDS_FT_OPTIMIZE_RSS: advise 4 KiB pages (MADV_NOHUGEPAGE).  No hugepage
 *   floor: a small or sparse trie faults only the pages it touches.  The
 *   cost is more DTLB pressure once the working set is large.
 *
 * The floor is per group, not per trie.  The tries of one group share
 * its arenas, and a group has one arena per node size and kind
 * (internal, compressed, ordered-list cell).  Even a small trie touches
 * several of them.  Measured with transparent hugepages enabled, one
 * group holding one trie of 7 keys cost 12.6 MB and 18 MB resident
 * with THROUGHPUT (two setups), and 53 KB with RSS.  So a program with many small
 * tries either puts them in one group, or gives each group RSS.  With
 * transparent hugepages disabled system-wide, both behave like RSS.
 *
 * With THROUGHPUT, each arena also keeps a per-CPU slab cache of free
 * node slots.  Writers on many CPUs then do not all take the arena's
 * lock.  Each CPU which allocates or frees nodes of an arena keeps at
 * most 4 KiB of free slots for it in the cache.  The memory cost is
 * larger than that: each cached slot keeps its whole range resident,
 * and a range is up to 2 MiB.  So the cache of one CPU can keep up to
 * (4 KiB / node size) ranges of an arena resident.  This happens after
 * the tries of a group remove most of their keys.
 *
 * A CPU also keeps batches of free slots.  A remove in a trie which is
 * not exclusive frees its nodes only after a grace period.  Each CPU
 * gathers these frees in a batch of up to 32 slots per arena.  A batch
 * waits for its grace period only once it is full.  After the grace
 * period, the CPU keeps the batch for its own next allocations.  It
 * keeps up to 1.25 times as many batches as it had waiting for a grace
 * period at its recent peak, plus one.  It gives the others back to the
 * arena.  Each slot of a batch can keep a range resident too.
 *
 * So rcu_barrier() alone does not give these slots back.  A batch which
 * is not full has not started its grace period.  A batch after its
 * grace period stays on its CPU.  Three things give these slots back:
 *   - before an arena maps a new range, it empties the caches which no
 *     thread is using at that moment.  Their partial batches then wait
 *     for their grace period without waiting to fill;
 *   - cds_ft_compact empties all the caches of the group when it begins.
 *     The old copies of the nodes it moved go to the arena, never to a
 *     cache.  On an exclusive trie, they are freed at once.  On a shared
 *     trie, they are freed after a grace period.  To wait for those frees,
 *     call the rcu_barrier() of the group's RCU flavor after cds_ft_compact
 *     or cds_ft_compact_end.  A pass ends when cds_ft_compact returns, or
 *     at cds_ft_compact_end.  Until then, every free in the group bypasses
 *     the caches and goes to the arena, whichever writer does it.  Nodes
 *     freed after the pass can go to a cache again.  So can nodes freed
 *     before the pass, when their batch was still waiting for its grace
 *     period;
 *   - cds_ft_group_cache_shrink empties all the caches and batches of
 *     the group.
 * With RSS, the arenas keep no such cache.
 */
enum cds_ft_optimize {
	CDS_FT_OPTIMIZE_THROUGHPUT = 0,
	CDS_FT_OPTIMIZE_RSS = 1,
};

/*
 * cds_ft_external_arena_attr_create - Allocate an external-arena attr.
 *
 * Initialized to the defaults (CDS_FT_OPTIMIZE_THROUGHPUT).  Destroy it with
 * cds_ft_external_arena_attr_destroy().  Returns CDS_FT_STATUS_OK on success,
 * or CDS_FT_STATUS_MEMORY_ERROR on allocation failure.
 */
enum cds_ft_status cds_ft_external_arena_attr_create(
		struct cds_ft_external_arena_attr **attr);

/*
 * cds_ft_external_arena_attr_destroy - Free an external-arena attr.
 *
 * Frees an attr allocated by cds_ft_external_arena_attr_create().  @attr may
 * be NULL, in which case this is a no-op.
 */
void cds_ft_external_arena_attr_destroy(struct cds_ft_external_arena_attr *attr);

/*
 * cds_ft_external_arena_attr_set_optimize - Set the arena's page-size policy.
 *
 * See enum cds_ft_optimize.  Returns CDS_FT_STATUS_OK, or
 * CDS_FT_STATUS_INVALID_ARGUMENT_ERROR for an unknown @opt.
 */
enum cds_ft_status cds_ft_external_arena_attr_set_optimize(
		struct cds_ft_external_arena_attr *attr, enum cds_ft_optimize opt);

/*
 * cds_ft_external_arena_create - Create a leaf-allocation arena.
 *
 * @attr: external-arena attributes, or NULL for defaults
 *   (CDS_FT_OPTIMIZE_THROUGHPUT).  The arena copies what it needs; the caller
 *   may destroy @attr immediately afterwards.
 *
 * The arena starts empty; ranges are mmap'd on demand by
 * cds_ft_external_arena_alloc.
 *
 * Returns the arena handle on success, NULL on memory error.
 */
struct cds_ft_external_arena *cds_ft_external_arena_create(
		const struct cds_ft_external_arena_attr *attr);

/*
 * cds_ft_external_arena_alloc - Allocate from @arena.
 * @arena: Arena returned by cds_ft_external_arena_create.
 * @size:  Number of bytes the caller needs.  Rounded up internally
 *         to the next power of two (the slot's "size class").
 *         Requests below 16 bytes are bumped to 16 bytes.  Requests
 *         above 4 MiB are rejected with NULL.
 *
 * Returns a pointer aligned to its size class, with the slot
 * zero-initialised.  Returns NULL if the size class is out of range
 * or a backing-range allocation fails.
 */
void *cds_ft_external_arena_alloc(struct cds_ft_external_arena *arena,
		size_t size);

/*
 * cds_ft_external_arena_free - Return @ptr to @arena's freelist.
 * @arena: Arena that allocated @ptr.
 * @ptr:   Pointer previously returned by cds_ft_external_arena_alloc.
 *
 * No size argument is needed.  The freed slot becomes available for
 * reuse by subsequent allocations.
 *
 * Caller must ensure no RCU reader still references @ptr (e.g.
 * via synchronize_rcu after removal from any published trie).  The
 * arena does not defer reclamation.
 */
void cds_ft_external_arena_free(struct cds_ft_external_arena *arena,
		void *ptr);

/*
 * cds_ft_external_arena_destroy - Free @arena and every allocation.
 * @arena: Arena to destroy (may be NULL).
 *
 * Caller must ensure no RCU readers reach any allocation served
 * by this arena before calling.
 */
void cds_ft_external_arena_destroy(struct cds_ft_external_arena *arena);

/*
 * Key-based lookup API
 */

/*
 * cds_ft_lookup_candidate_key - Fast candidate lookup by key (no
 *                               validation).  The foundation of the
 *                               speculative path.
 * @ft: The Fractal Trie.
 * @key: Pointer to the key (may be NULL if @key_len is 0).
 * @key_len: Key length in bytes.
 * - > 0: Explicit key length (must not exceed trie's max length).
 * - 0: NIL key (zero-length).
 * - CDS_FT_LEN_DEFAULT: Use the trie's configured fixed length.
 * @key_readable_pad: Number of bytes past the end of @key (starting at
 *                    key + key_len) that are safe to load without
 *                    faulting.  0 means none is promised (the safe
 *                    default); a value >= 32 enables the fastest
 *                    comparison path.  cds_ft_external_arena reserves
 *                    such a trailing pad on every allocation.  Passing a
 *                    value larger than what is actually safe to read is
 *                    undefined behavior.
 * @result_node: Candidate node output. Set to a node if a candidate is
 *               found, or NULL if not found or on error.
 *
 * The fastest lookup: the returned node is a CANDIDATE that may not be
 * an exact match.  The caller MUST compare the returned node's key
 * against the lookup key to confirm.  If the keys do not match, the
 * lookup key is not in the trie.  cds_ft_speculative_lookup_key wraps
 * this with the validating compare.  It is the recommended entry point
 * for callers that want an exact match.
 *
 * A rekey which commits during this lookup makes it start over.  See
 * cds_ft_group_attr_set_rekey.
 *
 * Returns CDS_FT_STATUS_OK on success (candidate found),
 * CDS_FT_STATUS_NOT_FOUND if no candidate, or a negative cds_ft_status
 * on error.
 *
 * An RCU read-side lock must be held while calling this function and
 * while accessing the returned node.
 */
enum cds_ft_status cds_ft_lookup_candidate_key(struct cds_ft *ft,
		const uint8_t *key, size_t key_len, size_t key_readable_pad,
		struct cds_ft_node **result_node);

/*
 * cds_ft_speculative_lookup_key - Speculative descent + caller-side
 *                                 key validation.  The recommended
 *                                 lookup; matches the trie's default
 *                                 SPECULATIVE optimization.
 * @ft: The Fractal Trie.
 * @key: Key to look up (may be NULL if @key_len is 0).
 * @key_len: Key length in bytes (must be the resolved byte count, not
 *           CDS_FT_LEN_DEFAULT).
 * @key_readable_pad: Padding past @key end (see cds_ft_lookup_candidate_key).
 * @key_offset: Byte offset from the (struct cds_ft_node *) stored in
 *              the trie to the start of the user-stored key bytes.
 *              Typically computed as
 *              offsetof(user_struct, key_field) -
 *              offsetof(user_struct, ft_node_field).
 * @result_node: Result output. Set to the matched node on OK, NULL on
 *               NOT_FOUND or on error.
 *
 * Equivalent to cds_ft_lookup_candidate_key followed by a memcmp of
 * @key against the candidate's stored key bytes (at @key_offset).
 * cds_ft_eager_lookup_key returns the same result with library-side
 * validation instead.
 *
 * A rekey which commits during this lookup makes it start over.  See
 * cds_ft_group_attr_set_rekey.
 *
 * Returns CDS_FT_STATUS_OK on success (match found),
 * CDS_FT_STATUS_NOT_FOUND if no match, or a negative cds_ft_status
 * on error.
 *
 * An RCU read-side lock must be held while calling this function and
 * while accessing the returned node.
 */
static inline
enum cds_ft_status cds_ft_speculative_lookup_key(struct cds_ft *ft,
		const uint8_t *key, size_t key_len, size_t key_readable_pad,
		size_t key_offset, struct cds_ft_node **result_node)
{
	struct cds_ft_node *found = NULL;
	enum cds_ft_status status;

	status = cds_ft_lookup_candidate_key(ft, key, key_len,
			key_readable_pad, &found);
	if (status != CDS_FT_STATUS_OK) {
		if (result_node)
			*result_node = NULL;
		return status;
	}
	/*
	 * key_len == 0: nothing to validate (and @key may be NULL).
	 * @key_offset may be negative: add it as a signed value.
	 */
	if (key_len != 0 && memcmp(key, (const uint8_t *) found +
			(ptrdiff_t) key_offset, key_len) != 0) {
		if (result_node)
			*result_node = NULL;
		return CDS_FT_STATUS_NOT_FOUND;
	}
	if (result_node)
		*result_node = found;
	return CDS_FT_STATUS_OK;
}

/*
 * cds_ft_eager_lookup_key - Exact lookup by key with library-side
 *                           validation (precise descent).
 * @ft: The Fractal Trie.
 * @key: Pointer to the key (may be NULL if @key_len is 0).
 * @key_len: Key length in bytes; same as cds_ft_speculative_lookup_key
 *           except CDS_FT_LEN_DEFAULT is also accepted (resolved to the
 *           trie's configured fixed length).
 * @key_readable_pad: Padding past @key end (see cds_ft_lookup_candidate_key).
 * @result_node: Node output. Set to the first node of the duplicate chain
 *               if a match is found, or NULL if not found or on error.
 *
 * Same result as cds_ft_speculative_lookup_key, but the library validates
 * the key during a precise descent, so no @key_offset is needed.  Fastest
 * when the group is tuned with CDS_FT_LOOKUP_OPTIMIZE_EAGER; on the default
 * speculative-tuned trie it still works but pays a small extra per-step
 * cost.
 *
 * A rekey which commits during this lookup makes it start over.  See
 * cds_ft_group_attr_set_rekey.
 *
 * Returns CDS_FT_STATUS_OK on success (match found),
 * CDS_FT_STATUS_NOT_FOUND if no match, or a negative cds_ft_status
 * on error.
 *
 * An RCU read-side lock must be held while calling this function and
 * while accessing the returned node.
 */
enum cds_ft_status cds_ft_eager_lookup_key(struct cds_ft *ft,
		const uint8_t *key, size_t key_len, size_t key_readable_pad,
		struct cds_ft_node **result_node);

/*
 * cds_ft_lookup_partial_key - Look up by key, find closest partial match.
 * @ft: The Fractal Trie.
 * @key: Key to look up (may be NULL if @key_len is 0).
 * @key_len: Key length in bytes:
 * - > 0: Explicit key length (must not exceed trie's max length).
 * - 0: NIL key (zero-length).
 * - CDS_FT_LEN_DEFAULT: Use the trie's configured fixed length.
 * @match_len: Length of the matching sub-key (output).
 *             The returned node's key is the first @match_len
 *             bytes of @key.
 * @result_node: Node output. Set to the first node of a duplicate chain if
 *               a match is found. If no node matches the full key, set to
 *               the closest ancestor (partial match). Set to NULL if no
 *               match is found or on error.
 *
 * Returns CDS_FT_STATUS_OK on success (match found),
 * CDS_FT_STATUS_NOT_FOUND if no match, or a negative cds_ft_status
 * on error.
 *
 * A rekey which commits during this lookup makes it start over.  See
 * cds_ft_group_attr_set_rekey.
 *
 * An RCU read-side lock must be held while calling this function and
 * while accessing the returned node.
 */
enum cds_ft_status cds_ft_lookup_partial_key(struct cds_ft *ft,
		const uint8_t *key, size_t key_len, size_t *match_len,
		struct cds_ft_node **result_node);

/*
 * cds_ft_lookup_longest_match_key - Find how far the key matches the trie.
 * @ft: The Fractal Trie.
 * @key: Key to look up (may be NULL if @key_len is 0).
 * @key_len: Key length in bytes:
 * - > 0: Explicit key length (must not exceed trie's max length).
 * - 0: NIL key (zero-length).
 * - CDS_FT_LEN_DEFAULT: Use the trie's configured fixed length.
 * @match_len: Length of the longest matching sub-key (output).
 *             This is the deepest position in the trie that matches
 *             a prefix of @key, including internal nodes with no
 *             external nodes attached. The matching sub-key is the
 *             first @match_len bytes of @key. The root matches the
 *             empty prefix, so @match_len is 0 when no byte of @key
 *             matches. It is also 0 for an empty trie.
 * @result_node: Node output. Set to the first node of a duplicate chain
 *               if the longest match has an external node (status is
 *               CDS_FT_STATUS_OK). Set to NULL if the longest match
 *               ends at an internal node (status is
 *               CDS_FT_STATUS_INTERNAL_MATCH), if the trie is empty,
 *               or on error.
 *
 * Returns CDS_FT_STATUS_OK if the longest match has an external node.
 * At length 0, this is a stored zero-length key.
 * Returns CDS_FT_STATUS_INTERNAL_MATCH if the longest match ends at
 * an internal node with no external nodes attached.
 * Returns CDS_FT_STATUS_NOT_FOUND if the trie is empty.
 * Returns a negative cds_ft_status on error.
 *
 * A rekey which commits during this lookup makes it start over.  See
 * cds_ft_group_attr_set_rekey.
 *
 * An RCU read-side lock must be held while calling this function and
 * while accessing the returned node.
 */
enum cds_ft_status cds_ft_lookup_longest_match_key(struct cds_ft *ft,
		const uint8_t *key, size_t key_len, size_t *match_len,
		struct cds_ft_node **result_node);

/*
 * Iterator-based lookup API
 *
 * These functions use a cds_ft_iter to hold input key, output key,
 * result node, status, and cached position. Set the input key
 * with cds_ft_iter_set_key() before calling, or keep the current key
 * which an earlier operation left (see below).
 *
 * The @ft argument must be the trie the iterator was created for
 * (cds_ft_iter_create). The descent uses @ft while the key handling
 * uses the iterator's bound trie. So passing a different trie mixes
 * their key mappings and produces undefined results.
 *
 * On return, the iterator holds:
 *
 * - the result key (cds_ft_iter_get_key());
 * - the result node (cds_ft_iter_node());
 * - the status (cds_ft_iter_status());
 * - the cached position.
 *
 * The function also returns the status, for convenience.
 *
 * Scope: a scoped iterator (cds_ft_iter_set_prefix_len()) confines
 * cds_ft_next() / _prev() / _first() / _last() and the range lookups to
 * keys sharing that prefix.
 *
 * The RCU read-side lock must be held while calling these functions
 * and while accessing the returned node or reusing the iterator's
 * cached position.
 */

/*
 * The current key of an iterator is the key cds_ft_iter_get_key() returns.
 * The lookups by key and the walk change it as follows.
 *
 * - cds_ft_iter_set_key() sets it.
 * - An operation which finds a node sets it to the key of that node.
 * - cds_ft_lookup_partial() and cds_ft_lookup_longest_match() cut it to the
 *   part which matched.  If they match nothing, set a key before the next
 *   lookup.
 * - A cds_ft_lookup() which finds nothing leaves it unchanged.  So does a
 *   cds_ft_next() or cds_ft_prev() which goes past the last or the first
 *   key.
 * - After cds_ft_lookup_first() or cds_ft_lookup_last() found nothing, do
 *   not rely on it: set a key.
 *
 * cds_ft_lookup(), cds_ft_lookup_partial() and cds_ft_lookup_longest_match()
 * search for the current key.  So they can follow a walk with no
 * cds_ft_iter_set_key() in between.
 *
 * After a walk, the library may still read the current key from the node the
 * walk is on.  So the key is part of the cached position.  Call
 * cds_ft_iter_bind_key() before you drop the RCU read-side lock, as for any
 * operation which reuses the position.
 */

/*
 * cds_ft_lookup - Look up a node by key (iterator-based).
 * @ft: The Fractal Trie.
 * @iter: Iterator.  The lookup is for its current key.
 *        On return, the iterator holds the result node, status,
 *        and cached position.
 *
 * Returns CDS_FT_STATUS_OK on success (match found),
 * CDS_FT_STATUS_NOT_FOUND if no match, or a negative cds_ft_status
 * on error. The status is also stored in the iterator
 * (cds_ft_iter_status()).
 *
 * A rekey which commits during this lookup makes it start over.  See
 * cds_ft_group_attr_set_rekey.
 */
enum cds_ft_status cds_ft_lookup(struct cds_ft *ft,
		struct cds_ft_iter *iter);

/*
 * cds_ft_lookup_partial - Look up by key, find closest partial match
 *                         (iterator-based).
 * @ft: The Fractal Trie.
 * @iter: Iterator.  The lookup is for its current key.
 *        On return, the iterator holds the result node, status,
 *        and cached position. The iterator's key length is set to
 *        the matching sub-key length, and the result node is the
 *        closest ancestor with external nodes.
 *
 * Returns CDS_FT_STATUS_OK on success (match found),
 * CDS_FT_STATUS_NOT_FOUND if no match, or a negative cds_ft_status
 * on error. The status is also stored in the iterator
 * (cds_ft_iter_status()).
 *
 * A rekey which commits during this lookup makes it start over.  See
 * cds_ft_group_attr_set_rekey.
 */
enum cds_ft_status cds_ft_lookup_partial(struct cds_ft *ft,
		struct cds_ft_iter *iter);

/*
 * cds_ft_lookup_longest_match - Find how far the key matches the trie
 *                               (iterator-based).
 * @ft: The Fractal Trie.
 * @iter: Iterator.  The lookup is for its current key.
 *        On return, the iterator's key length is set to the longest
 *        matching sub-key length. This is the deepest position in
 *        the trie that matches a prefix of the input key, including
 *        internal nodes with no external nodes attached. The result
 *        node (cds_ft_iter_node()) is set as follows:
 *        - the longest match has an external node: the first node
 *          of a duplicate chain (status is CDS_FT_STATUS_OK);
 *        - the longest match ends at an internal node: NULL
 *          (status is CDS_FT_STATUS_INTERNAL_MATCH).
 *        The root matches the empty prefix, so the key length is 0
 *        when no byte of the key matches.
 *        The cached position is populated.
 *
 * Returns CDS_FT_STATUS_OK if the longest match has an external node.
 * At length 0, this is a stored zero-length key.
 * Returns CDS_FT_STATUS_INTERNAL_MATCH if the longest match ends at
 * an internal node with no external nodes attached.
 * Returns CDS_FT_STATUS_NOT_FOUND if the trie is empty. The result
 * node is then NULL.
 * Returns a negative cds_ft_status on error.
 * The status is also stored in the iterator (cds_ft_iter_status()).
 *
 * A rekey which commits during this lookup makes it start over.  See
 * cds_ft_group_attr_set_rekey.
 */
enum cds_ft_status cds_ft_lookup_longest_match(struct cds_ft *ft,
		struct cds_ft_iter *iter);

/*
 * cds_ft_lookup_le - Look up first node with key <= iterator key.
 * @ft: The Fractal Trie.
 * @iter: Iterator with key set via cds_ft_iter_set_key().
 *        On return, the iterator holds the result key, key length,
 *        node, status, and cached position.
 *
 * Returns CDS_FT_STATUS_OK on success, CDS_FT_STATUS_NOT_FOUND if
 * no node with key <= the iterator key exists, or a negative
 * cds_ft_status on error. The status is also stored in the iterator
 * (cds_ft_iter_status()).
 *
 * Other threads can insert and remove keys during the call.  See A RANGE LOOKUP
 * IS NOT A SNAPSHOT at the top of this file.
 */
enum cds_ft_status cds_ft_lookup_le(struct cds_ft *ft,
		struct cds_ft_iter *iter);

/*
 * cds_ft_lookup_ge - Look up first node with key >= iterator key.
 * @ft: The Fractal Trie.
 * @iter: Iterator with key set via cds_ft_iter_set_key().
 *        On return, the iterator holds the result key, key length,
 *        node, status, and cached position.
 *
 * Returns CDS_FT_STATUS_OK on success, CDS_FT_STATUS_NOT_FOUND if
 * no node with key >= the iterator key exists, or a negative
 * cds_ft_status on error. The status is also stored in the iterator
 * (cds_ft_iter_status()).
 *
 * Other threads can insert and remove keys during the call.  See A RANGE LOOKUP
 * IS NOT A SNAPSHOT at the top of this file.
 */
enum cds_ft_status cds_ft_lookup_ge(struct cds_ft *ft,
		struct cds_ft_iter *iter);

/*
 * cds_ft_lookup_lt - Look up first node with key < iterator key.
 * @ft: The Fractal Trie.
 * @iter: Iterator with key set via cds_ft_iter_set_key().
 *        On return, the iterator holds the result key, key length,
 *        node, status, and cached position.
 *
 * Returns CDS_FT_STATUS_OK on success, CDS_FT_STATUS_NOT_FOUND if
 * no node with key < the iterator key exists, or a negative
 * cds_ft_status on error. The status is also stored in the iterator
 * (cds_ft_iter_status()).
 *
 * Other threads can insert and remove keys during the call.  See A RANGE LOOKUP
 * IS NOT A SNAPSHOT at the top of this file.
 */
enum cds_ft_status cds_ft_lookup_lt(struct cds_ft *ft,
		struct cds_ft_iter *iter);

/*
 * cds_ft_lookup_gt - Look up first node with key > iterator key.
 * @ft: The Fractal Trie.
 * @iter: Iterator with key set via cds_ft_iter_set_key().
 *        On return, the iterator holds the result key, key length,
 *        node, status, and cached position.
 *
 * Returns CDS_FT_STATUS_OK on success, CDS_FT_STATUS_NOT_FOUND if
 * no node with key > the iterator key exists, or a negative
 * cds_ft_status on error. The status is also stored in the iterator
 * (cds_ft_iter_status()).
 *
 * Other threads can insert and remove keys during the call.  See A RANGE LOOKUP
 * IS NOT A SNAPSHOT at the top of this file.
 */
enum cds_ft_status cds_ft_lookup_gt(struct cds_ft *ft,
		struct cds_ft_iter *iter);

/*
 * cds_ft_lookup_first - Look up the node with the lowest key.
 * @ft: The Fractal Trie.
 * @iter: Iterator. On return, holds the result key, key length,
 *        node, status, and cached position.
 *
 * Returns CDS_FT_STATUS_OK on success, CDS_FT_STATUS_NOT_FOUND if
 * the trie holds no key within the iterator's scoped prefix (or is
 * empty), or a negative cds_ft_status on error. The status is also
 * stored in the iterator (cds_ft_iter_status()).  On NOT_FOUND or
 * error, do not use the key of the iterator before you set a new one.
 * Its length is the one from before the call, or 0.  The key buffer
 * past the scoped prefix is unspecified.
 *
 * Other threads can insert and remove keys during the call.  See A RANGE LOOKUP
 * IS NOT A SNAPSHOT at the top of this file.
 *
 * A rekey which commits during this lookup makes it start over.  See
 * cds_ft_group_attr_set_rekey.
 */
enum cds_ft_status cds_ft_lookup_first(struct cds_ft *ft,
		struct cds_ft_iter *iter);

/*
 * cds_ft_lookup_last - Look up the node with the greatest key.
 * @ft: The Fractal Trie.
 * @iter: Iterator. On return, holds the result key, key length,
 *        node, status, and cached position.
 *
 * Returns CDS_FT_STATUS_OK on success, CDS_FT_STATUS_NOT_FOUND if
 * the trie holds no key within the iterator's scoped prefix (or is
 * empty), or a negative cds_ft_status on error. The status is also
 * stored in the iterator (cds_ft_iter_status()).  On NOT_FOUND or
 * error, do not use the key of the iterator before you set a new one.
 * Its length is the one from before the call, or 0.  The key buffer
 * past the scoped prefix is unspecified.
 *
 * Other threads can insert and remove keys during the call.  See A RANGE LOOKUP
 * IS NOT A SNAPSHOT at the top of this file.
 *
 * A rekey which commits during this lookup makes it start over.  See
 * cds_ft_group_attr_set_rekey.
 */
enum cds_ft_status cds_ft_lookup_last(struct cds_ft *ft,
		struct cds_ft_iter *iter);

/*
 * cds_ft_next - Find the next node in lexicographical order.
 * @ft: The Fractal Trie.
 * @iter: Iterator positioned at the current node.
 *        On return, advanced to the next node. The iterator holds
 *        the result key, key length, node, status, and cached
 *        position.
 *
 * Equivalent to cds_ft_lookup_gt().  If the current key was removed, this call
 * can skip a key inserted after that.  It can also return a removed key.  See A
 * RANGE LOOKUP IS NOT A SNAPSHOT at the top of this file.
 */
static inline
enum cds_ft_status cds_ft_next(struct cds_ft *ft,
		struct cds_ft_iter *iter)
{
	return cds_ft_lookup_gt(ft, iter);
}

/*
 * cds_ft_prev - Find the previous node in lexicographical order.
 * @ft: The Fractal Trie.
 * @iter: Iterator positioned at the current node.
 *        On return, moved to the previous node. The iterator holds
 *        the result key, key length, node, status, and cached
 *        position.
 *
 * Equivalent to cds_ft_lookup_lt().  If the current key was removed, this call
 * can skip a key inserted after that.  It can also return a removed key.  See A
 * RANGE LOOKUP IS NOT A SNAPSHOT at the top of this file.
 */
static inline
enum cds_ft_status cds_ft_prev(struct cds_ft *ft,
		struct cds_ft_iter *iter)
{
	return cds_ft_lookup_lt(ft, iter);
}

/*
 * cds_ft_for_each_rcu - Iterate through all (or prefix-scoped) nodes in key order.
 * @ft: The Fractal Trie (struct cds_ft *).
 * @iter: Iterator (struct cds_ft_iter *), used as loop cursor.
 *
 * The iterator holds the current key (cds_ft_iter_get_key()),
 * node (cds_ft_iter_node()), and status (cds_ft_iter_status()) at
 * each step. Check (cds_ft_iter_status(iter) < 0) after the loop
 * to detect errors.
 *
 * Use cds_ft_iter_set_key and cds_ft_iter_set_prefix_len on @iter to
 * perform prefix-scoped iteration.
 *
 * An RCU read-side lock must be held when the macro invokes trie
 * operations (cds_ft_lookup_first, cds_ft_next) and while accessing
 * the returned node.
 *
 * For CDS_FT_ITER_CACHED iterators, the RCU read-side critical
 * section must therefore span the entire loop. The cached position
 * can otherwise reference memory reclaimed after a grace period.
 *
 * For CDS_FT_ITER_UNCACHED iterators, the lock may be dropped and
 * reacquired within the loop body, because the cached position is
 * discarded after each operation:
 *
 *   cds_ft_iter_set_cache_mode(iter, CDS_FT_ITER_UNCACHED);
 *   rcu_read_lock();
 *   cds_ft_for_each_rcu(ft, iter) {
 *           ...access node under lock...
 *           rcu_read_unlock();
 *           ...blocking work...
 *           rcu_read_lock();
 *   }
 *   rcu_read_unlock();
 */
#define cds_ft_for_each_rcu(ft, iter)					\
	for (cds_ft_lookup_first((ft), (iter));				\
			cds_ft_iter_node(iter);				\
			cds_ft_next((ft), (iter)))

/*
 * cds_ft_for_each_entry_rcu - Iterate through all (or prefix-scoped) entries in key order.
 * @ft: The Fractal Trie (struct cds_ft *).
 * @iter: Iterator (struct cds_ft_iter *), used as loop cursor.
 * @pos: Pointer to the containing structure (__typeof__(*(pos)) *),
 *       set at each iteration step.
 * @member: Name of the struct cds_ft_node member within @pos's type.
 *
 * This is the cds_ft_entry() equivalent of cds_ft_for_each_rcu().
 * @pos is only valid when cds_ft_iter_node(@iter) is non-NULL; it
 * must not be used after the loop exits.
 *
 * Best suited for tries with unique keys, where each key position
 * has exactly one node:
 *
 *   cds_ft_for_each_entry_rcu(ft, iter, entry, ft_node) {
 *           ...use entry directly...
 *   }
 *
 * When duplicates are present, prefer cds_ft_for_each_rcu() for
 * the outer trie loop combined with a
 * cds_ft_for_each_duplicate_entry*_rcu() inner loop (see
 * "Duplicate traversal macros" below).
 *
 * An RCU read-side lock must be held when the macro invokes trie
 * operations and while accessing the returned entry. See
 * cds_ft_for_each_rcu() for the locking rules for each cache mode.
 */
#define cds_ft_for_each_entry_rcu(ft, iter, pos, member)			\
	for (cds_ft_lookup_first((ft), (iter));					\
			cds_ft_iter_node(iter) != NULL ?			\
				((pos) = cds_ft_entry(cds_ft_iter_node(iter),	\
					__typeof__(*(pos)), member), 1) : 0;	\
			cds_ft_next((ft), (iter)))

/*
 * cds_ft_for_each_batched_rcu - In-order traversal, batched (amortized calls).
 * @ft: The Fractal Trie (struct cds_ft *).
 * @cell: Loop variable (const struct cds_ft_cell *), set to each ordered cell.
 * @buf: Caller scratch array of const struct cds_ft_cell *[@cap].
 * @cap: Capacity of @buf (a larger batch amortizes the call boundary further;
 *       32-64 is plenty).
 *
 * Batched in-order traversal built on the iterator-free
 * cds_ft_cell_next_batch().  It refills @buf with one library call per
 * @cap cells and iterates it INLINE.  So the ordered cell-list walk pays
 * the call boundary once per batch instead of once per cell.  There is NO
 * iterator object in scope, so none of the stale-position hazards of an
 * iterator apply.  But a scan can skip keys while a move runs: see
 * cds_ft_cell_next_batch().
 *
 * From @cell, recover:
 *
 *   - the head node with cds_ft_cell_node(@cell, off).  Here off is
 *     cds_ft_cell_node_offset(), cached once outside the loop;
 *   - the key with cds_ft_cell_get_key(ft, @cell, ...).
 *
 * ORDERED-LIST ONLY: stepping in key order needs the cell list.  On a
 * list-off trie (cds_ft_group_attr_set_ordered_list(attr, false)) this
 * loop iterates NOTHING.  cds_ft_cell_next_batch then returns
 * CDS_FT_STATUS_NOT_SUPPORTED, which the macro cannot surface.  Code that
 * may run on either kind of trie must branch on
 * cds_ft_group_ordered_list(group).  When it is false, use
 * cds_ft_for_each_rcu().
 *
 * Same RCU read-lock requirement as cds_ft_for_each_rcu().
 *
 * Despite the batching, this expands to a SINGLE flat loop.  `break` and
 * `continue` in the body behave exactly as in a plain for loop: `break`
 * terminates the whole traversal, not just the current batch.
 *
 *   const struct cds_ft_cell *cell, *batch[64];
 *   size_t off = cds_ft_cell_node_offset();
 *   uint8_t key[256];		// >= cds_ft_group_max_key_len(group)
 *   size_t key_len;
 *   rcu_read_lock();
 *   cds_ft_for_each_batched_rcu(ft, cell, batch, 64) {
 *           struct cds_ft_node *node = cds_ft_cell_node(cell, off);
 *           cds_ft_cell_get_key(ft, cell, key, sizeof key, &key_len);
 *           ...use node and its key...
 *   }
 *   rcu_read_unlock();
 */
#define cds_ft_for_each_batched_rcu(ft, cell, buf, cap)				\
	for (struct { const struct cds_ft_cell *cur; size_t n, i; int started; } \
			_ftb = { NULL, 0, 0, 0 };				\
		(_ftb.i < _ftb.n ||						\
			((!_ftb.started || _ftb.cur != NULL) &&			\
			(cds_ft_cell_next_batch((ft), _ftb.cur, (buf), (cap),	\
				&_ftb.n, &_ftb.cur),				\
			 _ftb.started = 1, _ftb.i = 0, _ftb.n > 0))) &&		\
			(((cell) = (buf)[_ftb.i]), 1);				\
		_ftb.i++)

/*
 * cds_ft_for_each_reverse_batched_rcu - Reverse in-order traversal, batched.
 * The descending-key-order counterpart of cds_ft_for_each_batched_rcu().
 * Visit every cell from the largest key down, batching via
 * cds_ft_cell_prev_batch().  The arguments, the RCU rules and the
 * ORDERED-LIST-ONLY contract are the same: a list-off trie iterates
 * nothing.  Branch on cds_ft_group_ordered_list() and use
 * cds_ft_for_each_reverse_rcu() on a list-off trie.
 */
#define cds_ft_for_each_reverse_batched_rcu(ft, cell, buf, cap)			\
	for (struct { const struct cds_ft_cell *cur; size_t n, i; int started; } \
			_ftb = { NULL, 0, 0, 0 };				\
		(_ftb.i < _ftb.n ||						\
			((!_ftb.started || _ftb.cur != NULL) &&			\
			(cds_ft_cell_prev_batch((ft), _ftb.cur, (buf), (cap),	\
				&_ftb.n, &_ftb.cur),				\
			 _ftb.started = 1, _ftb.i = 0, _ftb.n > 0))) &&		\
			(((cell) = (buf)[_ftb.i]), 1);				\
		_ftb.i++)

/*
 * cds_ft_for_each_reverse_rcu - Iterate through all (or prefix-scoped) nodes in reverse key order.
 * @ft: The Fractal Trie (struct cds_ft *).
 * @iter: Iterator (struct cds_ft_iter *), used as loop cursor.
 *
 * The iterator holds the current key (cds_ft_iter_get_key()),
 * node (cds_ft_iter_node()), and status (cds_ft_iter_status()) at
 * each step. Check (cds_ft_iter_status(iter) < 0) after the loop
 * to detect errors.
 *
 * Use cds_ft_iter_set_key and cds_ft_iter_set_prefix_len on @iter to
 * perform prefix-scoped iteration.
 *
 * An RCU read-side lock must be held when the macro invokes trie
 * operations and while accessing the returned node. See
 * cds_ft_for_each_rcu() for the locking rules for each cache mode.
 */
#define cds_ft_for_each_reverse_rcu(ft, iter)				\
	for (cds_ft_lookup_last((ft), (iter));				\
			cds_ft_iter_node(iter);				\
			cds_ft_prev((ft), (iter)))

/*
 * cds_ft_for_each_entry_reverse_rcu - Iterate through all (or prefix-scoped) entries in reverse key order.
 * @ft: The Fractal Trie (struct cds_ft *).
 * @iter: Iterator (struct cds_ft_iter *), used as loop cursor.
 * @pos: Pointer to the containing structure (__typeof__(*(pos)) *),
 *       set at each iteration step.
 * @member: Name of the struct cds_ft_node member within @pos's type.
 *
 * This is the cds_ft_entry() equivalent of cds_ft_for_each_reverse_rcu().
 * @pos is only valid when cds_ft_iter_node(@iter) is non-NULL; it
 * must not be used after the loop exits.
 *
 * Best suited for tries with unique keys. When duplicates are
 * present, prefer cds_ft_for_each_reverse_rcu() for the outer
 * trie loop combined with a cds_ft_for_each_duplicate_entry*_rcu()
 * inner loop (see "Duplicate traversal macros" below).
 *
 * An RCU read-side lock must be held when the macro invokes trie
 * operations and while accessing the returned entry. See
 * cds_ft_for_each_rcu() for the locking rules for each cache mode.
 */
#define cds_ft_for_each_entry_reverse_rcu(ft, iter, pos, member)		\
	for (cds_ft_lookup_last((ft), (iter));					\
			cds_ft_iter_node(iter) != NULL ?			\
				((pos) = cds_ft_entry(cds_ft_iter_node(iter),	\
					__typeof__(*(pos)), member), 1) : 0;	\
			cds_ft_prev((ft), (iter)))

/*
 * Duplicate traversal macros
 *
 * Expected usage patterns:
 *
 * (1) Unique keys (or only the chain head matters):
 *     Use cds_ft_for_each_entry_rcu() directly:
 *
 *       cds_ft_for_each_entry_rcu(ft, iter, entry, ft_node) {
 *               ...use entry...
 *       }
 *
 * (2) Duplicate keys:
 *     Use cds_ft_for_each_rcu() for the outer trie traversal,
 *     then a cds_ft_for_each_duplicate_entry*_rcu() inner loop
 *     to walk the chain with typed entries:
 *
 *       cds_ft_for_each_rcu(ft, iter) {
 *               struct cds_ft_node *node = cds_ft_iter_node(iter);
 *               cds_ft_for_each_duplicate_entry_rcu(entry, node, ft_node) {
 *                       ...use entry...
 *               }
 *       }
 *
 *     The outer loop positions the iterator at each distinct key.
 *     Extracting the containing struct there would be redundant:
 *     the inner loop re-derives it, starting from the same chain
 *     head.
 */

/*
 * cds_ft_for_each_duplicate_rcu - Iterate through duplicates.
 * @pos: struct cds_ft_node *, start of duplicate list and loop cursor.
 *
 * Iterate through duplicates returned by cds_ft_lookup*().
 * This must be done while rcu_read_lock() is held.
 * _NOT_ safe against node removal within iteration.
 */
#define cds_ft_for_each_duplicate_rcu(pos)				\
	for (; (pos) != NULL; (pos) = cds_ft_node_next_rcu(pos))

/*
 * cds_ft_for_each_duplicate_entry_rcu - Iterate through duplicate entries.
 * @pos: Pointer to the containing structure (__typeof__(*(pos)) *),
 *       set at each iteration step.
 * @node: struct cds_ft_node *, start of duplicate list and loop cursor.
 * @member: Name of the struct cds_ft_node member within @pos's type.
 *
 * This is the cds_ft_entry() equivalent of cds_ft_for_each_duplicate_rcu().
 * Iterate through duplicates returned by cds_ft_lookup*().
 * This must be done while rcu_read_lock() is held.
 * @pos is only valid when @node is non-NULL; it must not be used
 * after the loop exits.
 * _NOT_ safe against node removal within iteration.
 */
#define cds_ft_for_each_duplicate_entry_rcu(pos, node, member)		\
	for (; (node) != NULL ?						\
			((pos) = cds_ft_entry(node,			\
				__typeof__(*(pos)), member), 1) : 0;	\
			(node) = cds_ft_node_next_rcu(node))

/*
 * cds_ft_for_each_duplicate_safe_rcu - Iterate through duplicates.
 * @pos: struct cds_ft_node *, start of duplicate list and loop cursor.
 * @p: struct cds_ft_node *, temporary pointer to next.
 *
 * Iterate through duplicates returned by cds_ft_lookup*().
 * Safe against node removal within iteration.
 * This must be done while rcu_read_lock() is held.
 */
#define cds_ft_for_each_duplicate_safe_rcu(pos, p)			\
	for (; (pos) != NULL ?						\
			((p) = cds_ft_node_next_rcu(pos), 1) : 0;	\
			(pos) = (p))

/*
 * cds_ft_for_each_duplicate_entry_safe_rcu - Iterate through duplicate entries.
 * @pos: Pointer to the containing structure (__typeof__(*(pos)) *),
 *       set at each iteration step.
 * @node: struct cds_ft_node *, start of duplicate list and loop cursor.
 * @p: struct cds_ft_node *, temporary pointer to next.
 * @member: Name of the struct cds_ft_node member within @pos's type.
 *
 * This is the cds_ft_entry() equivalent of cds_ft_for_each_duplicate_safe_rcu().
 * Iterate through duplicates returned by cds_ft_lookup*().
 * Safe against node removal within iteration.
 * This must be done while rcu_read_lock() is held.
 * @pos is only valid when @node is non-NULL; it must not be used
 * after the loop exits.
 */
#define cds_ft_for_each_duplicate_entry_safe_rcu(pos, node, p, member)	\
	for (; (node) != NULL ?						\
			((pos) = cds_ft_entry(node,			\
				__typeof__(*(pos)), member),		\
			(p) = cds_ft_node_next_rcu(node), 1) : 0;	\
			(node) = (p))

/*
 * Mutation API
 *
 * "Atomically" in this section is with respect to concurrent RCU readers.
 * A reader observes either the complete prior state or the complete result,
 * never a partial one.  It does NOT make an operation atomic against other
 * concurrent updates.  Each operation below states the caller's
 * mutual-exclusion requirement.
 *
 * RCU read side, point updates.  The point updates are cds_ft_insert,
 * cds_ft_insert_unique, cds_ft_insert_replace, cds_ft_replace,
 * cds_ft_remove and cds_ft_remove_all.  Each one takes read-side critical
 * sections of the trie's flavor internally, around its accesses to the
 * shared structure.  The caller need not hold one, and a section the
 * caller does hold simply nests.
 *
 * The exceptions are the caller-owned references:
 *
 *   - cds_ft_remove and cds_ft_replace dereference the node passed in;
 *   - a CDS_FT_ITER_CACHED iterator carries a node from a previous lookup.
 *
 * So the caller must have held the read-side lock continuously since
 * obtaining that node (see each function).
 *
 * Bulk operations (graft, graft_swap, detach, merge, rekey) can wait for
 * grace periods.  They must NOT be called inside a read-side critical
 * section.
 */

/*
 * cds_ft_insert - Insert @node at @key, allowing duplicates.
 * @ft: The Fractal Trie.
 * @key: Key at which @node should be inserted (may be NULL if @key_len is 0).
 * @key_len: Key length in bytes:
 * - > 0: Explicit key length (must not exceed trie's max length).
 * - 0: NIL key (zero-length).
 * - CDS_FT_LEN_DEFAULT: Use the trie's configured fixed length.
 * @node: Node to insert.  A tag in the top bits of its address is
 *        refused by a group which uses the skip-compressed encoding
 *        (see cds_ft_group_attr_set_lookup_optimization()).
 *
 * Returns CDS_FT_STATUS_OK on success, or a negative cds_ft_status
 * on error.  On failure, @node has not been published and is left
 * reusable: the same node may be passed to a subsequent insert
 * attempt.
 *
 * Update concurrency depends on the group's writer sync
 * (cds_ft_group_attr_set_writer_sync):
 *
 *   CDS_FT_WRITER_LOCK_FINE (the default): may run concurrently with
 *   cds_ft_insert, cds_ft_insert_unique, cds_ft_insert_replace, cds_ft_replace,
 *   cds_ft_remove and cds_ft_remove_all on the same trie, including on the same
 *   key.
 *   It may also run concurrently with cds_ft_compact and
 *   cds_ft_compact_step.
 *
 *   CDS_FT_WRITER_LOCK_COARSE: writers serialize on one FT-wide writer
 *   lock, so any mix of update operations may be called concurrently.
 */
enum cds_ft_status cds_ft_insert(struct cds_ft *ft,
		const uint8_t *key, size_t key_len,
		struct cds_ft_node *node);

/*
 * cds_ft_insert_unique - Insert @node at @key, without duplicates.
 * @ft: The Fractal Trie.
 * @key: Key at which @node should be added (may be NULL if @key_len is 0).
 * @key_len: Key length in bytes:
 * - > 0: Explicit key length (must not exceed trie's max length).
 * - 0: NIL key (zero-length).
 * - CDS_FT_LEN_DEFAULT: Use the trie's configured fixed length.
 * @node: Node to insert.  A tag in the top bits of its address is
 *        refused by a group which uses the skip-compressed encoding
 *        (see cds_ft_group_attr_set_lookup_optimization()).
 * @result_node: Node output. Set to @node if successfully inserted. Set to
 *               the existing node if a duplicate exists. Set to NULL on
 *               error.
 *
 * Returns CDS_FT_STATUS_OK on success (node inserted, *@result_node
 * is @node). Returns CDS_FT_STATUS_DUPLICATE_FOUND if a duplicate
 * exists (*@result_node is the existing node). Returns a negative
 * cds_ft_status on error.  On failure (including DUPLICATE_FOUND),
 * @node has not been published and is left reusable for a subsequent
 * insert attempt.
 *
 * A pointer to an existing node returned by this function is safe to
 * dereference only in one of two cases:
 *
 *   - the writer mutual exclusion is still held;
 *   - the caller wraps the operation in its own RCU read-side critical
 *     section.
 *
 * Update concurrency depends on the group's writer sync
 * (cds_ft_group_attr_set_writer_sync):
 *
 *   CDS_FT_WRITER_LOCK_FINE (the default): may run concurrently with
 *   cds_ft_insert, cds_ft_insert_unique, cds_ft_insert_replace, cds_ft_replace,
 *   cds_ft_remove and cds_ft_remove_all on the same trie, including on the same
 *   key.
 *   It may also run concurrently with cds_ft_compact and
 *   cds_ft_compact_step.
 *
 *   ☞ The op takes the duplicate chain's HOLDER lock and derives its routing
 *   under it.  That conversion is deliberately SMALLER than cds_ft_remove's,
 *   and the difference is worth knowing before converting another op: remove
 *   re-validates its ROUTING under the lock because its three arms are three
 *   different structural transforms, so a stale decision publishes an illegal
 *   shape.  Replace has ONE transform in every arm -- repoint the single slot
 *   that holds @old_node -- recorded with that node as the expected-old, so a
 *   stale slot ABORTS the commit instead.  The expected-old IS the routing
 *   validation; what the lock adds is EXCLUSION, plus the tombstone refusal a
 *   stale slot ADDRESS needs (a recompaction COWs the holder and retires the
 *   old copy, whose body STILL holds @old_node -- so the CAS would succeed,
 *   into a dead node).  Neither op re-validates from the root.
 *
 *   CDS_FT_WRITER_LOCK_COARSE: writers serialize on one FT-wide writer
 *   lock, so any mix of update operations may be called concurrently.
 */
enum cds_ft_status cds_ft_insert_unique(struct cds_ft *ft,
		const uint8_t *key, size_t key_len,
		struct cds_ft_node *node,
		struct cds_ft_node **result_node);

/*
 * cds_ft_insert_replace - Insert @node at @key, replacing the existing
 *                         duplicate chain.
 * @ft: The Fractal Trie.
 * @key: Key at which @node should be inserted (may be NULL if @key_len is 0).
 * @key_len: Key length in bytes:
 * - > 0: Explicit key length (must not exceed trie's max length).
 * - 0: NIL key (zero-length).
 * - CDS_FT_LEN_DEFAULT: Use the trie's configured fixed length.
 * @node: Node to insert.  A tag in the top bits of its address is
 *        refused by a group which uses the skip-compressed encoding
 *        (see cds_ft_group_attr_set_lookup_optimization()).
 * @result_node: Node output. Set to the head of the previously existing
 *               duplicate chain if a key match existed, or NULL if no
 *               previous node existed at this key. Set to NULL on error.
 *
 * Atomically inserts @node at @key, replacing any existing duplicate
 * chain. If a chain was replaced, *@result_node points to the head
 * of the old chain. A grace period must be observed (e.g.,
 * synchronize_rcu, call_rcu) after success before reclaiming the old
 * chain's memory.
 *
 * Returns CDS_FT_STATUS_OK on success (node inserted, no prior node
 * existed). Returns CDS_FT_STATUS_DUPLICATE_FOUND on success when a
 * prior duplicate chain was replaced (*@result_node is the old head).
 * A commit lost to a peer is retried inside the call.  It is never
 * returned.
 * Returns CDS_FT_STATUS_INVALID_ARGUMENT_ERROR or
 * CDS_FT_STATUS_MEMORY_ERROR on error.  On error, @node has not been
 * published and is left reusable for a subsequent insert attempt.
 *
 * Update concurrency depends on the group's writer sync
 * (cds_ft_group_attr_set_writer_sync):
 *
 *   CDS_FT_WRITER_LOCK_FINE (the default): may run concurrently with
 *   cds_ft_insert, cds_ft_insert_unique, cds_ft_insert_replace, cds_ft_replace,
 *   cds_ft_remove and cds_ft_remove_all on the same trie, including on the same
 *   key.
 *
 *   The op acquires the chain holder before it derives what it displaces.
 *   The commit freezes the WHOLE displaced chain, not only its head.
 *   Freezing only the head would leave live members unmarked.  A
 *   concurrent cds_ft_insert could then append onto one of them and lose
 *   the key.
 *
 *   The freeze length is a BOUND, not a hint.  The last member is recorded
 *   against the derived NULL.  So a duplicate appended concurrently fails
 *   the expected-old check and ABORTS the attempt.  It is not marked into a
 *   tombstone.
 *
 *   An attempt that loses publishes nothing and is re-derived.  A later
 *   cds_ft_remove of a node in the displaced chain returns
 *   CDS_FT_STATUS_NOT_FOUND.
 *
 *   It may also run concurrently with cds_ft_compact and
 *   cds_ft_compact_step.
 *
 *   CDS_FT_WRITER_LOCK_COARSE: writers serialize on one FT-wide writer
 *   lock, so any mix of update operations may be called concurrently.
 */
enum cds_ft_status cds_ft_insert_replace(struct cds_ft *ft,
		const uint8_t *key, size_t key_len,
		struct cds_ft_node *node,
		struct cds_ft_node **result_node);

/*
 * cds_ft_replace - Replace an existing node by a new node at the same key.
 * @ft: The Fractal Trie.
 * @iter: Identifies the key at which @old_node sits (set by the lookup
 *        that returned @old_node).  Used only for its key, to locate
 *        @old_node's slot.  If a rekey moved @old_node away from that
 *        key, the call returns CDS_FT_STATUS_NOT_FOUND.  If the caller set
 *        @iter to another key, the call returns CDS_FT_STATUS_NOT_FOUND or
 *        replaces @old_node.  Which one it does is not specified.
 * @old_node: Node to replace (normally cds_ft_iter_node(iter)), currently
 *            present in the trie.  It is dereferenced directly via
 *            @old_node->prev, so it must be live.  In concurrent mode,
 *            hold the RCU read-side lock continuously from when @old_node
 *            was obtained until this call.  In exclusive mode, the
 *            caller's mutual exclusion replaces that.  After a dropped
 *            lock, look up @old_node again first.  cds_ft_iter_bind_key()
 *            snapshots the iterator's key to resume across the dropped
 *            lock.  It cannot refresh a node you already hold.
 * @new_node: Node to insert in place of @old_node. Must be
 *            initialized with cds_ft_node_init() before this call.
 *            A tag in the top bits of its address is refused by a
 *            group which uses the skip-compressed encoding (see
 *            cds_ft_group_attr_set_lookup_optimization()).
 *
 * Atomically replaces @old_node with @new_node in the duplicate
 * chain at the iterator's key position. The @new_node inherits the
 * position of @old_node in the chain. A grace period must be
 * observed (e.g., synchronize_rcu, call_rcu) after success before
 * reclaiming @old_node memory.
 *
 * Returns CDS_FT_STATUS_OK on success, CDS_FT_STATUS_NOT_FOUND if
 * @old_node is not found at the iterator position, or a negative
 * cds_ft_status on error.  A publish that loses an expected-value CAS
 * is absorbed internally: the call re-derives and re-attempts.  So
 * success is never reported without @new_node installed.
 *
 * Update concurrency depends on the group's writer sync
 * (cds_ft_group_attr_set_writer_sync):
 *
 *   CDS_FT_WRITER_LOCK_FINE (the default): may run concurrently with
 *   cds_ft_insert, cds_ft_insert_unique, cds_ft_insert_replace, cds_ft_replace,
 *   cds_ft_remove and cds_ft_remove_all on the same trie, including on the same
 *   key.
 *
 *   The chain holder is acquired before the routing is derived.
 *   @expected_old IS the routing re-validation: a stale slot aborts the
 *   commit.  An attempt that loses either one publishes nothing and is
 *   re-derived.
 *
 *   It may also run concurrently with cds_ft_compact and
 *   cds_ft_compact_step.
 *
 *   CDS_FT_WRITER_LOCK_COARSE: writers serialize on one FT-wide writer
 *   lock, so any mix of update operations may be called concurrently.
 */
enum cds_ft_status cds_ft_replace(struct cds_ft *ft,
		struct cds_ft_iter *iter,
		struct cds_ft_node *old_node,
		struct cds_ft_node *new_node);

/*
 * cds_ft_remove - Remove @node at @iter position.
 * @ft: The Fractal Trie.
 * @iter: Identifies the key at which @node sits (set by the lookup that
 *        returned @node).  Used only for its key, to locate @node's
 *        slot.  If a rekey moved @node away from that key, the call
 *        returns CDS_FT_STATUS_NOT_FOUND.  If the caller set @iter to
 *        another key, the call returns CDS_FT_STATUS_NOT_FOUND or
 *        removes @node.  Which one it does is not specified.
 * @node: Node to remove (normally cds_ft_iter_node(iter)).  It is
 *        dereferenced directly via @node->prev, so it must be live.  In
 *        concurrent mode, hold the RCU read-side lock continuously from
 *        when @node was obtained until this call.  In exclusive mode, the
 *        caller's mutual exclusion replaces that.  After a dropped lock,
 *        look up @node again first.  cds_ft_iter_bind_key() snapshots the
 *        iterator's key to resume across the dropped lock.  It cannot
 *        refresh a node you already hold.
 *
 * Returns CDS_FT_STATUS_OK on success, CDS_FT_STATUS_NOT_FOUND if
 * the node is not found, or a negative cds_ft_status on error.
 * A grace period must be observed (e.g., synchronize_rcu, call_rcu)
 * after success before reclaiming @node memory.
 *
 * Removing many keys from a live trie: each removal also retires memory
 * of the library, which it frees after a grace period.  No grace period
 * ends while the caller stays in one read-side section (under QSBR:
 * while it passes no quiescent state).  So a loop which removes many keys
 * in one section keeps all that memory until the section ends.  The
 * library keeps freed memory for reuse, so the process keeps that peak
 * even after the trie is destroyed.  Leave the section every so many
 * removals instead, for example every 1024.  The lock is needed only from
 * the lookup to the remove.  To empty a whole subtree, detach it first:
 * see "Efficient bulk-removal pattern" under "Graft and detach API".
 *
 * Update concurrency depends on the group's writer sync
 * (cds_ft_group_attr_set_writer_sync):
 *
 *   CDS_FT_WRITER_LOCK_FINE (the default): may run concurrently with
 *   cds_ft_insert, cds_ft_insert_unique, cds_ft_insert_replace, cds_ft_replace,
 *   cds_ft_remove and cds_ft_remove_all on the same trie, including on the same
 *   key.
 *
 *   It may also run concurrently with cds_ft_compact and
 *   cds_ft_compact_step.
 *
 *   CDS_FT_WRITER_LOCK_COARSE: writers serialize on one FT-wide writer
 *   lock, so any mix of update operations may be called concurrently.
 */
enum cds_ft_status cds_ft_remove(struct cds_ft *ft,
		struct cds_ft_iter *iter,
		struct cds_ft_node *node);

/*
 * cds_ft_remove_all - Remove the entire duplicate chain at @iter position.
 * @ft: The Fractal Trie.
 * @iter: Iterator position identifying the key.
 *        If the iterator holds a valid cached position from a prior
 *        lookup, remove_all reuses it to avoid a full traversal.
 *        WARNING (CDS_FT_ITER_CACHED only): You may want to drop the RCU
 *        read-side lock between the positioning lookup and this call.
 *        Then call cds_ft_iter_bind_key() WHILE STILL HOLDING that lock.
 *        It snapshots the key and clears the cached position.  remove_all
 *        then re-descends by the key.  CDS_FT_ITER_UNCACHED iterators
 *        handle this automatically.
 * @result_node: Node output. Set to the head of the removed duplicate
 *               chain on success, or NULL if no node is found or on
 *               error.
 *
 * Removes the key and all associated duplicate nodes from the trie.
 * On success, *@result_node points to the head of the removed chain.
 * The caller can traverse it with cds_ft_for_each_duplicate_rcu()
 * under rcu_read_lock.  A grace period must be observed (e.g.,
 * synchronize_rcu, call_rcu) after success before reclaiming memory
 * of any nodes in the chain.  For a loop which removes many keys, see
 * cds_ft_remove.
 *
 * Returns CDS_FT_STATUS_OK on success, CDS_FT_STATUS_NOT_FOUND if
 * no node is found at the iterator position, or a negative
 * cds_ft_status on error.
 *
 * CDS_FT_STATUS_MEMORY_ERROR reports an allocation failure while
 * restructuring the trie around the removed key.  The key is then NOT
 * removed: the chain is still reachable and *@result_node is NULL.
 * The call may be retried once the caller has freed memory.
 *
 * An allocation failure while pruning an already-emptied internal
 * holder is NOT an error.  The key's removal is published before the
 * holder is pruned, so the removal has already succeeded
 * (CDS_FT_STATUS_OK).  Completing the prune is deferred to a later
 * mutation through that slot.
 *
 * This function never returns CDS_FT_STATUS_BUSY_ERROR.  A lock lost to
 * a concurrent writer is absorbed by this op's own retry loop.  The loop
 * ages the conflict, so a contended caller queues on the trie's
 * escalation lane instead of spinning.
 *
 * Update concurrency depends on the group's writer sync
 * (cds_ft_group_attr_set_writer_sync):
 *
 *   CDS_FT_WRITER_LOCK_FINE (the default): may run concurrently with
 *   cds_ft_insert, cds_ft_insert_unique, cds_ft_insert_replace, cds_ft_replace,
 *   cds_ft_remove and cds_ft_remove_all, INCLUDING ON THE SAME KEY.
 *
 *   The chain head is derived with nothing held, then re-validated:
 *   - the leaf shape under ft_detach_node's lock-set, as the point remove;
 *   - the prefix shape under the holder's lock, with the clear's
 *     expected-old as the check.
 *   An attempt that loses either one publishes nothing and is re-derived.
 *
 *   It may also run concurrently with cds_ft_compact and
 *   cds_ft_compact_step.
 *
 *   CDS_FT_WRITER_LOCK_COARSE: writers serialize on one FT-wide writer
 *   lock, so any mix of update operations may be called concurrently.
 */
enum cds_ft_status cds_ft_remove_all(struct cds_ft *ft,
		struct cds_ft_iter *iter,
		struct cds_ft_node **result_node);

/*
 * Graft and detach API
 *
 * These operations move entire sub-tries between trie instances
 * within the same group. They appear as single operations to
 * concurrent RCU readers: a reader sees either the complete sub-trie
 * or nothing, never a partial state.
 *
 * Graft attaches the content of a source trie at a key position in a
 * destination trie. Detach removes the sub-structure at a key position
 * and returns it as a new trie instance. These are the transplant and
 * split primitives for bulk operations.
 *
 * Root-level operations (key_len 0) work with both fixed-length and
 * variable-length key groups. Non-root operations (key_len > 0)
 * require a variable-length key group (CDS_FT_LEN_VARIABLE). A
 * fixed-length group rejects any key whose length differs from the
 * group's fixed length.
 *
 * Efficient bulk-load pattern:
 *
 * A common usage is to populate a sub-trie offline and then graft it
 * into the main trie in a single O(1) operation. Because the source
 * trie has no concurrent readers or writers during population, no RCU
 * read-side lock and no mutual exclusion are needed for the inserts.
 * Concurrent RCU readers see either the pre-graft state or the
 * post-graft state, never a partial view. So the writer mutual
 * exclusion on the main trie is held for a short, bounded time. That
 * time does not depend on the number of nodes being grafted, except
 * for the O(depth) descent and the key-count propagation. This pattern
 * is well suited for batch loading, sharding, and periodic bulk updates
 * where minimizing the writer critical section on the live trie is
 * important.
 *
 *   // Phase 1: populate offline, no locking needed.
 *   cds_ft_create(group, NULL, &staging);
 *   for each (key, node) in batch:
 *       cds_ft_insert(staging, key, key_len, node);
 *
 *   // Phase 2: graft into the live trie, O(1).  Under fine-grained
 *   // writer locking the source must be exclusive, so make it
 *   // exclusive once population is complete:
 *   cds_ft_make_exclusive(staging);
 *   // No writer mutex is needed under CDS_FT_WRITER_LOCK_FINE (the
 *   // default).  A keyed graft into a trie without rank state runs
 *   // beside the point ops, as a point update.  The root graft and a
 *   // graft into a trie with rank state are bulk ops.  The library
 *   // serializes them on the FT-wide writer lock (see cds_ft_graft).
 *   // Under CDS_FT_WRITER_LOCK_COARSE the library serializes every
 *   // writer, bulk or not.
 *   cds_ft_graft(live_trie, prefix, prefix_len, staging);
 *   // staging is now empty but still valid; it can be reused
 *   // for the next batch or destroyed with cds_ft_destroy().
 *
 * Both source and destination tries must belong to the same group.
 * Update concurrency is documented per operation below and depends on
 * the group's writer sync (cds_ft_group_attr_set_writer_sync).
 * Do NOT call these operations from within an RCU read-side critical
 * section. They can block internally on synchronize_rcu() to drain
 * readers. Inside a read-side critical section, that deadlocks or
 * never completes. No RCU read-side lock is required. The source trie
 * must not be the same object as the destination trie.
 *
 * Efficient bulk-removal pattern:
 *
 * Detach (or graft_swap) removes an entire sub-trie from the live
 * trie in a single O(1) operation and drains it before returning.
 * The operation performs one internal grace period. After it, no
 * concurrent reader can still hold a reference to any node in the
 * detached sub-trie. The returned trie is therefore purely local.
 * The caller can iterate it and free all external nodes directly. It
 * needs no further synchronize_rcu and no grace period per node.
 * Removing N nodes then costs the single grace period the operation
 * already performed, followed by a local iteration. It no longer costs
 * N grace periods (or N call_rcu callbacks).  The loop below runs on the
 * detached trie.  A loop which removes many keys from a live trie must
 * leave its read-side section from time to time: see cds_ft_remove.
 *
 *   // Phase 1: detach from the live trie, O(1) under lock.
 *   lock(&writer_mutex);
 *   cds_ft_detach(live_trie, prefix, prefix_len, &detached);
 *   unlock(&writer_mutex);
 *
 *   // Phase 2: detach already drained in-flight readers and returned
 *   // a purely local trie, so free directly -- no synchronize_rcu here.
 *   while (cds_ft_lookup_first(detached, iter) == CDS_FT_STATUS_OK) {
 *           struct cds_ft_node *node, *p;
 *           cds_ft_remove_all(detached, iter, &node);
 *           cds_ft_for_each_duplicate_safe_rcu(node, p) {
 *                   free(cds_ft_entry(node, struct my_entry, ft_node));
 *           }
 *   }
 *   cds_ft_destroy(detached);
 */

/*
 * cds_ft_graft - Attach a source trie at a key position in the destination.
 * @dst_ft: Destination Fractal Trie.
 * @key: Key identifying the graft point (may be NULL if @key_len is 0).
 * @key_len: Key length in bytes:
 * - > 0: Explicit key length.
 * - 0: Graft at the root (NIL prefix).
 * @src_ft: Source Fractal Trie. Must be in the same group as @dst_ft.
 *          Under every writer sync, @src_ft must be EXCLUSIVE
 *          (cds_ft_make_exclusive): it has no
 *          concurrent readers or writers. It must stay exclusive for
 *          the whole call, until this call returns. A live concurrent
 *          source is rejected with CDS_FT_STATUS_BUSY_ERROR (see below). On
 *          success, @src_ft becomes empty. The caller retains ownership
 *          of the (now empty) @src_ft object.
 *
 * Attaches the entire content of @src_ft at the position identified
 * by @key in @dst_ft as a single operation visible to concurrent RCU
 * readers. Fails if the destination already has any content (internal
 * or external nodes) at or below the graft point. On success,
 * @src_ft is left empty; it remains a valid trie in the group and
 * can be reused or destroyed.
 *
 * The operation validates that @key_len plus the maximum used key
 * length of @src_ft does not exceed the group's maximum key length.
 *
 * Root-level graft (@key_len 0) works with both fixed-length and
 * variable-length key groups. Non-root graft (@key_len > 0)
 * requires a variable-length key group (CDS_FT_LEN_VARIABLE).
 *
 * Source-exclusivity requirement.  It holds under every writer sync.
 * A cross-trie graft consumes @src_ft's whole content.  It holds only
 * @dst_ft's writer lock.  An exclusive @src_ft is private,
 * so no second lock is taken and there is no cross-trie deadlock.  A LIVE
 * (concurrent, non-exclusive) @src_ft would require a second lock with no
 * lock order.  It is therefore rejected with CDS_FT_STATUS_BUSY_ERROR
 * BEFORE anything is modified.  Make it exclusive first with
 * cds_ft_make_exclusive().  The "offline staging trie" pattern above
 * already builds @src_ft privately.  @dst_ft may be a live concurrent
 * trie.
 *
 * On ANY failure, @src_ft is left UNCHANGED: the graft is assembled
 * invisibly and only commits once it cannot fail.  So no content is ever
 * stranded.  This holds for BUSY, POPULATED, OVERFLOW and a memory error.
 *
 * Returns CDS_FT_STATUS_OK on success (@src_ft left empty).
 * Returns CDS_FT_STATUS_BUSY_ERROR if @src_ft is a live concurrent trie
 * (make it exclusive first).  Contention and the state of @dst_ft never
 * cause it.
 * Returns CDS_FT_STATUS_POPULATED_ERROR if the graft point is already
 * populated (destination has content at or below @key).
 * Returns CDS_FT_STATUS_OVERFLOW_ERROR if the grafted keys would
 * exceed the group's maximum key length.
 * Returns CDS_FT_STATUS_INVALID_ARGUMENT_ERROR if the tries are not
 * in the same group, or if @src_ft is the same object as @dst_ft.
 * Returns a negative cds_ft_status on other errors.
 *
 * Update concurrency depends on the group's writer sync
 * (cds_ft_group_attr_set_writer_sync):
 *
 *   CDS_FT_WRITER_LOCK_FINE (the default): the DESTINATION may be a live
 *   trie carrying concurrent writers.  NO caller-side mutex is needed,
 *   against bulk peers OR against the point-update operations.
 *
 *   A KEYED graft (@key_len > 0) into a trie WITHOUT RANK STATE is a point
 *   update.  It takes per-node locks at the graft point, as cds_ft_insert
 *   does.  It runs beside the other point updates and the other keyed
 *   grafts, and waits no grace period.  Under contention it retries.  A
 *   graft which keeps losing waits its turn in the same queue as a point
 *   insert.  A trie has rank state when its group keeps rank statistics
 *   and sets cds_ft_group_attr_set_rank_uncounted_depth,
 *   cds_ft_group_attr_set_rank_dynamic or
 *   cds_ft_group_attr_set_rank_root_split.  The rule against a read-side
 *   section above still holds: on a destination which is not exclusive,
 *   the same call waits a grace period for a root graft or a trie with
 *   rank state.
 *
 *   The ROOT graft (@key_len 0), and any graft into a trie with rank
 *   state, is a BULK op.  The library orders it against the point-update
 *   operations with the FT-WIDE WRITER LOCK, as follows.
 *
 *   A bulk op first publishes the BULK-IN-PROGRESS state and waits a grace
 *   period, which drains the point mutations already in flight.  Each
 *   point op holds a read-side section of its own while it samples the
 *   bulk state, so one grace period retires them.  The caller of a point
 *   op holds none.  Do not call a bulk op from inside a read-side
 *   section.
 *   While that state is live, every writer entering a writer scope takes
 *   the FT-wide lock instead of skipping it.  Point ops FLIP OUT of fine
 *   locking for the duration (the `ft->lock_fine && !ft_bulk_active(ft)`
 *   test in ft_writer_lock_scope_enter).  Bulk peers first queue on the
 *   destination's @bulk_lock, which a bulk op holds from its start to its
 *   end.  Then they queue on the FT-wide lock.  So bulk cross-trie
 *   attaches on one destination SERIALIZE: they take turns and do not run
 *   concurrently.  A keyed graft which starts while a bulk op runs takes
 *   the FT-wide lock too, as any point update does.
 *
 *   The SOURCE must still be EXCLUSIVE.  This removes the need to exclude
 *   writers on it.
 *
 *   A ROOT-LEVEL attach into an EMPTY destination (key_len 0 /
 *   dst_key_len 0) takes its turn like the other bulk peers.  If a peer
 *   which went first populated the destination (a bulk peer, a keyed
 *   graft or a point insert), this call does one of two things:
 *   - cds_ft_graft reports POPULATED_ERROR;
 *   - cds_ft_merge_at falls through to the ordinary merge into a populated
 *     destination.
 *   No peer holds the destination's root during this call's turn, so
 *   this case never returns CDS_FT_STATUS_BUSY_ERROR.  In every outcome
 *   the losing side keeps its keys: neither op's content is discarded.
 *
 *   CDS_FT_WRITER_LOCK_COARSE: writers serialize on one FT-wide writer
 *   lock per trie, so any mix of update operations may be called
 *   concurrently.
 *
 * On a group with uncounted nodes
 * (cds_ft_group_attr_set_rank_uncounted_depth or
 * cds_ft_group_attr_set_rank_dynamic), the moved nodes land at a greater
 * depth.  So the graft decides again, for each moved node and each node
 * it builds, whether it keeps a count.  It does so with a walk down from
 * the graft point.  The walk visits the uncounted nodes of the source,
 * and the nodes the graft builds.  So the graft costs time in the size of
 * that region, not only in @key_len.  The destination's writers wait for
 * the walk.  No size limit applies: the graft never refuses a large
 * region.  Each existing node which changes uses a little memory until a
 * grace period ends, as any change does.
 */
enum cds_ft_status cds_ft_graft(struct cds_ft *dst_ft,
		const uint8_t *key, size_t key_len,
		struct cds_ft *src_ft);

/*
 * cds_ft_graft_swap - Swap trie content with content at the graft point.
 * @dst_ft: Destination Fractal Trie.
 * @key: Key identifying the graft point (may be NULL if @key_len is 0).
 * @key_len: Key length in bytes:
 * - > 0: Explicit key length.
 * - 0: Graft at the root (NIL prefix).
 * @swap_ft: Fractal Trie to exchange content with. Must be in the same
 *           group as @dst_ft. Under every writer sync, @swap_ft
 *           must be EXCLUSIVE
 *           (cds_ft_make_exclusive): it has no concurrent readers or
 *           writers. It must stay exclusive for the whole call, until
 *           this call returns. A live concurrent @swap_ft is rejected with
 *           CDS_FT_STATUS_BUSY_ERROR (see below). On entry, its content is
 *           grafted into @dst_ft at @key. On success, it receives the
 *           content that was previously at @key in @dst_ft, or is empty if
 *           the graft point had no content. The caller retains ownership.
 *
 * Exchanges the content at @key in @dst_ft with the content of
 * @swap_ft.  Concurrent RCU readers traversing @dst_ft observe
 * the swap atomically: they see either the old content or the new
 * content, never an empty intermediate state.
 *
 * On success, the previous content at the graft point (if any) is
 * placed into @swap_ft. The caller can check cds_ft_empty(@swap_ft)
 * to determine whether there was pre-existing content. If @swap_ft
 * is non-empty, the "Efficient bulk-removal pattern" described above
 * applies. After a single grace period, the caller can drain @swap_ft
 * locally without per-node grace periods.
 *
 * On success @swap_ft stays exclusive, whatever the mode of @dst_ft.
 * When the swap returns, no reader of @dst_ft is left inside the
 * content moved into @swap_ft (see the paragraph above).  Call
 * cds_ft_make_shared() to give @swap_ft
 * concurrent readers or writers.
 *
 * Source-exclusivity requirement.  @swap_ft is the consumed source of the
 * exchange.  Like the source of cds_ft_graft, it must be EXCLUSIVE under
 * every writer sync.  The op then holds only
 * @dst_ft's writer lock, with no cross-trie deadlock.  A LIVE (concurrent,
 * non-exclusive) @swap_ft is rejected with CDS_FT_STATUS_BUSY_ERROR before
 * anything is modified.  Make it exclusive first with
 * cds_ft_make_exclusive().  @dst_ft may be a live concurrent trie.  On any
 * failure (BUSY, OVERFLOW or a memory error) both tries are left UNCHANGED.
 *
 * The operation validates that @key_len plus the maximum used key
 * length of @swap_ft does not exceed the group's maximum key length.
 *
 * Root-level swap (@key_len 0) works with both fixed-length and
 * variable-length key groups. Non-root swap (@key_len > 0)
 * requires a variable-length key group (CDS_FT_LEN_VARIABLE).
 *
 * Returns CDS_FT_STATUS_OK on success.
 * Returns CDS_FT_STATUS_BUSY_ERROR if @swap_ft is a live concurrent trie
 * (make it exclusive first).  Contention and the state of @dst_ft never
 * cause it.
 * Returns CDS_FT_STATUS_OVERFLOW_ERROR if the grafted keys would
 * exceed the group's maximum key length.
 * Returns CDS_FT_STATUS_INVALID_ARGUMENT_ERROR if the tries are not
 * in the same group, or if @swap_ft is the same object as @dst_ft.
 * Returns a negative cds_ft_status on other errors.
 *
 * Update concurrency depends on the group's writer sync
 * (cds_ft_group_attr_set_writer_sync):
 *
 *   CDS_FT_WRITER_LOCK_FINE (the default): the DESTINATION may be a live
 *   trie carrying concurrent writers.  NO caller-side mutex is needed,
 *   against bulk peers OR against the point-update operations.  The library
 *   handles both with ONE mechanism: the FT-WIDE WRITER LOCK.
 *
 *   A bulk op first publishes the BULK-IN-PROGRESS state and waits a grace
 *   period, which drains the point mutations already in flight.  Each
 *   point op holds a read-side section of its own while it samples the
 *   bulk state, so one grace period retires them.  The caller of a point
 *   op holds none.  Do not call a bulk op from inside a read-side
 *   section.
 *   While that state is live, every writer entering a writer scope takes
 *   the FT-wide lock instead of skipping it.  Point ops FLIP OUT of fine
 *   locking for the duration (the `ft->lock_fine && !ft_bulk_active(ft)`
 *   test in ft_writer_lock_scope_enter).  Bulk peers first queue on the
 *   destination's @bulk_lock, which a bulk op holds from its start to its
 *   end.  Then they queue on the FT-wide lock.  So cross-trie attaches on
 *   one destination SERIALIZE: they take turns and do not run
 *   concurrently.
 *
 *   A keyed swap of a non-empty @swap_ft into a trie without rank
 *   state (see cds_ft_graft) first tries a keyed graft.  When nothing
 *   is under @key, that graft does the whole swap.  The swap is then a
 *   point update, as a keyed graft is.  It waits no grace period.  The
 *   point writers of @dst_ft keep their per-node locks.  @swap_ft ends
 *   empty.  When @key holds content, or @swap_ft is empty, the swap
 *   takes the bulk path above.
 *
 *   The SOURCE must still be EXCLUSIVE.  This removes the need to exclude
 *   writers on it.
 *
 *   CDS_FT_WRITER_LOCK_COARSE: writers serialize on one FT-wide writer
 *   lock per trie, so any mix of update operations may be called
 *   concurrently.
 *
 * On a group with uncounted nodes
 * (cds_ft_group_attr_set_rank_uncounted_depth or
 * cds_ft_group_attr_set_rank_dynamic), the content of @swap_ft lands at
 * a greater depth, and the displaced content at a smaller one.  So the op
 * decides again, for each moved node and each node it builds, whether it
 * keeps a count.  It does so with two walks:
 *   - the first goes down from the graft point, before the commit.  It
 *     visits the uncounted nodes of @swap_ft's content, and the nodes the
 *     op builds;
 *   - the second goes down from the root of @swap_ft, after the grace
 *     period that follows the commit.  It visits the uncounted nodes of
 *     the displaced content, and its counted nodes which land below the
 *     uncounted depth.
 * So the op costs time in the size of these regions, not only in
 * @key_len.  No size limit applies.  The op holds the destination's
 * writer lock during both walks, so the destination's writers wait for
 * them.  Each existing node which changes in the first walk uses a little
 * memory until a grace period ends, as any change does.
 */
enum cds_ft_status cds_ft_graft_swap(struct cds_ft *dst_ft,
		const uint8_t *key, size_t key_len,
		struct cds_ft *swap_ft);

/*
 * cds_ft_detach - Detach the sub-structure at a key position.
 * @ft: The Fractal Trie.
 * @key: Key identifying the detach point (may be NULL if @key_len is 0).
 * @key_len: Key length in bytes:
 * - > 0: Explicit key length.
 * - 0: Detach at the root (detach everything).
 * @result_ft: Output. On success, set to a new trie containing
 *             the content that was at @key. The new trie belongs to
 *             the same group. The caller takes ownership.
 *
 * Removes the sub-structure rooted at @key as a single operation
 * visible to concurrent RCU readers and returns it as a new trie
 * instance. The new trie supports all normal operations: lookup,
 * iteration, further detach, graft and destroy. The key lengths
 * within the detached trie are relative to the detach point:
 * the @key prefix is stripped.
 *
 * See "Efficient bulk-removal pattern" above for how to drain and
 * free the detached sub-trie with a single grace period.
 *
 * Root-level detach (@key_len 0) works with both fixed-length and
 * variable-length key groups. Non-root detach (@key_len > 0)
 * requires a variable-length key group (CDS_FT_LEN_VARIABLE).
 *
 * The returned trie is in exclusive mode: no RCU reader can be
 * inside it at return.  A subsequent graft of the detached trie
 * therefore needs no grace-period drain of its own.  So detach+graft
 * costs a single grace period.  Callers that publish
 * the detached trie to concurrent readers must call
 * cds_ft_make_shared() first.
 *
 * Returns CDS_FT_STATUS_OK on success.
 * Returns CDS_FT_STATUS_NOT_FOUND if nothing exists at @key.
 * Returns a negative cds_ft_status on error (including memory
 * allocation failure for the result trie).
 *
 * Update concurrency depends on the group's writer sync
 * (cds_ft_group_attr_set_writer_sync):
 *
 *   CDS_FT_WRITER_LOCK_FINE (the default): no caller-side mutex is needed
 *   on @ft.  The whole body runs inside the BULK GATE (see cds_ft_graft).
 *   The op publishes the bulk-in-progress state.  It then waits a grace
 *   period to drain the point mutations already in flight.  For the
 *   duration, every writer scope on @ft takes the FT-wide writer lock
 *   instead of skipping it, point ops included.  So bulk peers and point
 *   ops queue on one word.  The DETACHED trie is handed back EXCLUSIVE by
 *   construction, so it has no concurrent writer to coordinate with.
 *
 *   This op waits for grace periods inside its body (drain seams).  A
 *   point op on @ft may run at a seam, between two of its commits.  Bulk
 *   ops on @ft serialize on a second lock, held across those seams.  See
 *   enum cds_ft_writer_sync.
 *
 *   CDS_FT_WRITER_LOCK_COARSE: writers serialize on one FT-wide writer
 *   lock per trie, so any mix of update operations may be called
 *   concurrently.
 *
 * On a group with uncounted nodes
 * (cds_ft_group_attr_set_rank_uncounted_depth or
 * cds_ft_group_attr_set_rank_dynamic), the detached content lands at a
 * smaller depth.  So the detach decides again, for each detached node
 * and each node it builds, whether it keeps a count.  It does so with a
 * walk down from the root of the detached trie, after the grace period
 * which follows the unlink.  The walk visits the uncounted nodes of the
 * detached content, and its counted nodes which land below the uncounted
 * depth.  So the detach costs time in the size of that region, not only
 * in @key_len.  No size limit applies.  The detach holds the writer lock
 * of @ft during the walk, so the writers of @ft wait for it.
 */
enum cds_ft_status cds_ft_detach(struct cds_ft *ft,
		const uint8_t *key, size_t key_len,
		struct cds_ft **result_ft);

/*
 * cds_ft_merge - Move @src_ft's content under @key into @dst_ft.
 * @dst_ft: Destination Fractal Trie.
 * @key: Key prefix that selects the @src_ft sub-trie to move and
 *       the @dst_ft attach point.  May be NULL if @key_len is 0.
 * @key_len: Length of @key in bytes.  Use 0 to merge every key in
 *           @src_ft into @dst_ft (whole-trie merge).
 * @src_ft: Source Fractal Trie.  Must belong to the same group as
 *          @dst_ft and must not equal @dst_ft.  Under every writer
 *          sync it must be EXCLUSIVE
 *          (cds_ft_make_exclusive), exactly as for cds_ft_merge_at and
 *          cds_ft_graft.  It must stay exclusive for the whole call: no
 *          reader and no other writer may access @src_ft before this
 *          call returns.  If another writer changes @src_ft during the
 *          call, the merge can abort the process.  A live concurrent
 *          source would need a second trie's writer lock with no lock
 *          order.  It is rejected with
 *          CDS_FT_STATUS_BUSY_ERROR.  Detach the region first if the source
 *          must stay live to its readers.  cds_ft_detach returns the
 *          detached trie exclusive, so detach-then-merge is the supported
 *          idiom.
 *
 * Moves @src_ft's content under prefix @key into @dst_ft at the
 * same prefix, preserving original key bytes.  @src_ft keys that
 * do not start with @key are left untouched in @src_ft.  Unlike
 * cds_ft_graft, @dst_ft may already contain entries under @key.
 *
 * The @key_len == 0 case is a whole-trie merge: every key in
 * @src_ft is moved into @dst_ft, and @src_ft becomes empty on
 * success.
 *
 * Atomicity: the entire merge is published to concurrent RCU
 * readers of @dst_ft as a single atomic transition.  A reader
 * sees either the complete pre-merge @dst_ft or the complete
 * post-merge @dst_ft.  It never sees a partially-applied merge or
 * a half-spliced duplicate chain at any key.  Same-key
 * duplicate chains under @key are concatenated.  On an ordered-list
 * group the moved keys' ordered-list links are spliced as part of
 * the same atomic commit.  So ordered iteration over @dst_ft observes
 * the merge atomically too.
 *
 * @src_ft's moved nodes are reclaimed under the usual RCU discipline;
 * @src_ft retains only the keys that do not start with @key.
 *
 * Returns CDS_FT_STATUS_OK on success (including the no-op case
 * where @src_ft has no content under @key).
 * Returns CDS_FT_STATUS_INVALID_ARGUMENT_ERROR in these cases:
 * - either trie pointer is NULL;
 * - @dst_ft == @src_ft;
 * - the tries are not in the same group;
 * - @key_len exceeds the group's maximum key length.
 * Returns CDS_FT_STATUS_BUSY_ERROR, with both tries unchanged, if
 * @src_ft is not exclusive.  Make it exclusive first
 * (cds_ft_make_exclusive).  Contention and the state of @dst_ft never
 * cause it.
 * Returns a negative cds_ft_status on memory allocation failure.  Both
 * tries are then left individually valid AND no moved entry is stranded.
 * The merge is built invisibly.  The source is emptied only once the
 * destination placement is fully secured.  By then every node is drawn
 * from a pre-filled reserve, and the single publish slot is pre-allocated.
 * So the source unlink is the last fallible step.  Any allocation shortfall
 * rolls the whole operation back cleanly: the merge never leaks.
 * Past the source unlink, the merge makes no allocation, so it cannot
 * fail.  A failed commit there would lose the moved keys, so it aborts the
 * process.
 *
 * Update concurrency depends on the group's writer sync
 * (cds_ft_group_attr_set_writer_sync):
 *
 *   CDS_FT_WRITER_LOCK_FINE (the default): identical to cds_ft_merge_at.
 *   This function is a one-line wrapper over it, with the same key on both
 *   sides.  No caller-side mutex is needed on @dst_ft.  The bulk gate flips
 *   its point ops onto the FT-wide writer lock for the window.  Bulk peers
 *   queue on that same lock.  @src_ft must be EXCLUSIVE, as there.
 *
 *   The source is exclusive, so this op has no drain seam: it waits for
 *   no grace period between two of its commits, and no point op on
 *   @dst_ft runs between them.
 *
 *   CDS_FT_WRITER_LOCK_COARSE: writers serialize on one FT-wide writer
 *   lock per trie, so any mix of update operations may be called
 *   concurrently.
 *
 * On a group with uncounted nodes
 * (cds_ft_group_attr_set_rank_uncounted_depth or
 * cds_ft_group_attr_set_rank_dynamic), see cds_ft_merge_at for the cost.
 */
enum cds_ft_status cds_ft_merge(struct cds_ft *dst_ft,
		const uint8_t *key, size_t key_len,
		struct cds_ft *src_ft);

/*
 * cds_ft_merge_at - Cross-key variant of cds_ft_merge.
 * @dst_ft: Destination Fractal Trie.
 * @dst_key: Attach prefix in @dst_ft.  May be NULL if
 *           @dst_key_len is 0.
 * @dst_key_len: Length of @dst_key in bytes.
 * @src_ft: Source Fractal Trie.  Must belong to the same group as
 *          @dst_ft and must NOT equal @dst_ft -- a same-trie move is a
 *          REKEY (see cds_ft_rekey_graft / cds_ft_rekey_merge).  Must be
 *          EXCLUSIVE (cds_ft_make_exclusive), under every writer
 *          sync.  It must stay exclusive for the whole call: no reader
 *          and no other writer may access @src_ft before this call
 *          returns.  If another writer changes @src_ft during the call,
 *          the merge can abort the process.  A live source is rejected
 *          with CDS_FT_STATUS_BUSY_ERROR.
 * @src_key: Source-side prefix selecting which @src_ft sub-trie to
 *           move.  May be NULL if @src_key_len is 0.
 * @src_key_len: Length of @src_key in bytes.
 *
 * Same as cds_ft_merge except that the source-side prefix
 * (@src_key) and destination-side prefix (@dst_key) may differ:
 * @src_ft's content under @src_key is moved into @dst_ft at
 * @dst_key.  Each moved key K = @src_key || S becomes
 * @dst_key || S in @dst_ft.  cds_ft_merge is the special case
 * where @dst_key == @src_key.
 *
 * Useful for re-keying patterns (archive moves, tier promotion,
 * partition rename) that cannot be expressed via the public
 * cds_ft_detach + cds_ft_graft pair on fixed-length groups.
 *
 * The operation is cross-trie only: @src_ft must differ from @dst_ft.  It
 * has the same whole-operation-atomic contract as cds_ft_merge.  @src_key
 * selects the source subtree to move.  @dst_key is both the destination
 * attach point and the prefix that replaces @src_key on each moved key.
 *
 * To move a subtree to a new key WITHIN one trie, use the dedicated rekey
 * entry points:
 * - cds_ft_rekey_graft, for an empty destination;
 * - cds_ft_rekey_merge, for a union into an occupied destination.
 * A same-trie cds_ft_merge_at is rejected with
 * CDS_FT_STATUS_INVALID_ARGUMENT_ERROR.
 *
 * Returns the same statuses as cds_ft_merge.  In addition, it returns
 * CDS_FT_STATUS_INVALID_ARGUMENT_ERROR in these cases:
 * - @src_key_len or @dst_key_len exceeds the group's maximum key length;
 * - the group has fixed-length keys and @dst_key_len != @src_key_len.  A
 *   fixed-length group accepts only keys of its fixed length.  The moved
 *   keys keep that length only when the source and destination prefixes
 *   are equally long;
 * - the group has fixed-length keys and @dst_key_len is longer than that
 *   fixed length.  No key can start with such a prefix;
 * - @src_ft == @dst_ft.  A same-trie move must use cds_ft_rekey_graft /
 *   cds_ft_rekey_merge.
 *
 * Update concurrency depends on the group's writer sync
 * (cds_ft_group_attr_set_writer_sync):
 *
 *   CDS_FT_WRITER_LOCK_FINE (the default): the DESTINATION may be a live
 *   trie carrying concurrent writers.  NO caller-side mutex is needed,
 *   against bulk peers OR against the point-update operations.  The library
 *   handles both with ONE mechanism: the FT-WIDE WRITER LOCK.
 *
 *   A bulk op first publishes the BULK-IN-PROGRESS state and waits a grace
 *   period, which drains the point mutations already in flight.  Each
 *   point op holds a read-side section of its own while it samples the
 *   bulk state, so one grace period retires them.  The caller of a point
 *   op holds none.  Do not call a bulk op from inside a read-side
 *   section.
 *   While that state is live, every writer entering a writer scope takes
 *   the FT-wide lock instead of skipping it.  Point ops FLIP OUT of fine
 *   locking for the duration (the `ft->lock_fine && !ft_bulk_active(ft)`
 *   test in ft_writer_lock_scope_enter).  Bulk peers first queue on the
 *   destination's @bulk_lock, which a bulk op holds from its start to its
 *   end.  Then they queue on the FT-wide lock.  So cross-trie attaches on
 *   one destination SERIALIZE: they take turns and do not run
 *   concurrently.
 *
 *   The SOURCE must still be EXCLUSIVE.  This removes the need to exclude
 *   writers on it.
 *
 *   A ROOT-LEVEL attach into an EMPTY destination (key_len 0 /
 *   dst_key_len 0) takes its turn like the other bulk peers.  If a peer
 *   which went first populated the destination, this call does one of
 *   two things:
 *   - cds_ft_graft reports POPULATED_ERROR;
 *   - cds_ft_merge_at falls through to the ordinary merge into a populated
 *     destination.
 *   No peer holds the destination's root during this call's turn, so
 *   this case never returns CDS_FT_STATUS_BUSY_ERROR.  In every outcome
 *   the losing side keeps its keys: neither op's content is discarded.
 *
 *   CDS_FT_WRITER_LOCK_COARSE: writers serialize on one FT-wide writer
 *   lock per trie, so any mix of update operations may be called
 *   concurrently.
 *
 * On a group with uncounted nodes
 * (cds_ft_group_attr_set_rank_uncounted_depth or
 * cds_ft_group_attr_set_rank_dynamic), the moved keys can land at
 * another depth, and the merge builds fresh nodes where the two tries
 * overlap.  So the merge decides again, for each moved node and each
 * node it builds, whether it keeps a count.  It does so with a walk down
 * from the merge point, before the commit.  The walk visits the nodes
 * the merge builds, and the uncounted nodes of the moved source content.
 * When the keys move to a shorter key, it also visits the moved counted
 * nodes which land at a start depth below the uncounted depth: they
 * become uncounted.  When the destination is empty at the root, the
 * merge detaches the source content, as cds_ft_detach does, and the walk
 * runs on it.  So the merge costs time in the size of these regions, not
 * only in the key lengths.  No size limit applies.  The merge holds the
 * destination's writer lock during the walk, so the destination's
 * writers wait for it.  Each existing node which changes uses a little
 * memory until a grace period ends, as any change does.
 */
enum cds_ft_status cds_ft_merge_at(struct cds_ft *dst_ft,
		const uint8_t *dst_key, size_t dst_key_len,
		struct cds_ft *src_ft,
		const uint8_t *src_key, size_t src_key_len);

/*
 * cds_ft_rekey_graft - Move a subtree to a new, unoccupied key within one trie.
 * @ft: Fractal Trie to rekey in place.
 * @dst_key: Destination prefix -- the new key position.  Must be ABSENT
 *           (no content at or below it), else CDS_FT_STATUS_POPULATED_ERROR.
 * @dst_key_len: Length of @dst_key in bytes.
 * @src_key: Source prefix selecting the subtree to move.
 * @src_key_len: Length of @src_key in bytes.
 *
 * Moves @ft's content under @src_key to @dst_key within the SAME trie: each
 * moved key K = @src_key || S becomes @dst_key || S.  This is the same-trie
 * analog of cds_ft_graft (the destination must be empty) as cds_ft_merge_at is
 * of cds_ft_merge.  @src_key and @dst_key must be DISJOINT: neither is a
 * prefix of the other.  Otherwise the move would be circular.
 *
 * The trie must be EAGER (not created with speculative leaf keys).  A move
 * re-parents each leaf under @dst_key but cannot rewrite its app-owned stored
 * key.  So a speculative trie is refused with
 * CDS_FT_STATUS_INVALID_ARGUMENT_ERROR.
 *
 * On a FIXED-length group, @dst_key and @src_key must have the same length.
 * Every moved key then keeps the group's one key length.  A move between
 * prefixes of different lengths would change it, so it is refused with
 * CDS_FT_STATUS_INVALID_ARGUMENT_ERROR and the trie is left untouched.  So
 * is, on such a group, a shape which the atomic writer does not cover (see
 * below).  Both refusals come before the check for an absent @src_key.  A
 * VARIABLE-length group takes prefixes of any two lengths.
 *
 * COMPILED IN ON EVERY BUILD, including -DNO_FEATURE_FT_MERGE.  An empty
 * destination makes this a graft, not a union.  So none of the merge
 * subsystem is on its path, and the build configuration never takes this
 * call away.  Its sibling cds_ft_rekey_merge exists for the occupied
 * destination.  That flag DOES take it away: see there.
 *
 * ☞ It can still answer CDS_FT_STATUS_NOT_SUPPORTED, for a reason that has
 * nothing to do with the build.  A same-trie move is served by the atomic
 * writer or not at all.  Staging one through a detached subtree would hide
 * live keys from readers for a grace period.  So a SHAPE outside that
 * writer's cut is refused with NOT_SUPPORTED on every build alike.  On a
 * fixed-length group it is refused with INVALID_ARGUMENT_ERROR instead (see
 * above).
 *
 * Returns CDS_FT_STATUS_OK (including when @src_key is absent -- a no-op),
 * CDS_FT_STATUS_POPULATED_ERROR if @dst_key is occupied, CDS_FT_STATUS_MEMORY_ERROR,
 * or CDS_FT_STATUS_INVALID_ARGUMENT_ERROR (NULL @ft, a key length exceeding the
 * group maximum, prefixes of different lengths or an uncovered shape on a
 * fixed-length group, overlapping keys, or a speculative trie),
 * CDS_FT_STATUS_OVERFLOW_ERROR (a moved key would exceed the group maximum
 * length), or CDS_FT_STATUS_NOT_SUPPORTED (the group did not opt in with
 * cds_ft_group_attr_set_rekey(), or an uncovered shape on a variable-length
 * group, see above).
 *
 * Update concurrency: this is a bulk op, like cds_ft_graft.  Under
 * CDS_FT_WRITER_LOCK_FINE or _COARSE the caller needs no mutex of its own.
 * Do not call it from inside a read-side section: the op waits for a grace
 * period, unless @ft is exclusive.
 *
 * The op also waits for the holds of @ft, unless @ft is exclusive.  A thread
 * which has a hold must not call it.  Other cases deadlock too: see THE RULE
 * above struct cds_ft_rekey_hold.
 *
 * While the op runs, point ops on @ft queue on the trie-wide writer lock, and
 * readers take the slower coherent lookup path.
 * Under CDS_FT_WRITER_EXTERNAL_SYNC the caller's writer exclusion must be
 * held.
 *
 * On a group with uncounted nodes
 * (cds_ft_group_attr_set_rank_uncounted_depth or
 * cds_ft_group_attr_set_rank_dynamic), the moved keys can land at
 * another depth.  So the rekey decides again, for each moved node and
 * each node it builds, whether it keeps a count.  It does so with a walk
 * down from the destination, before its commit.  The walk visits the
 * nodes the rekey builds, and the uncounted nodes of the moved content.
 * When the keys move to a shorter key, it also visits the moved counted
 * nodes which land at a start depth below the uncounted depth: they
 * become uncounted.  So the rekey costs time in the size of that region,
 * not only in the key lengths.  No size limit applies.  The rekey holds
 * the writer lock of @ft during the walk, so the writers of @ft wait for
 * it.  Each existing node which changes uses a little memory until a
 * grace period ends, as any change does.
 */
enum cds_ft_status cds_ft_rekey_graft(struct cds_ft *ft,
		const uint8_t *dst_key, size_t dst_key_len,
		const uint8_t *src_key, size_t src_key_len);

/*
 * cds_ft_rekey_merge - Move a subtree to a new key within one trie, unioning
 *                      into any content already at the destination.
 * @ft: Fractal Trie to rekey in place.
 * @dst_key: Destination prefix -- the new key position.  May already hold
 *           content: the moved subtree is unioned into it and same-key
 *           duplicate chains are concatenated (as cds_ft_merge_at does).
 * @dst_key_len: Length of @dst_key in bytes.
 * @src_key: Source prefix selecting the subtree to move.
 * @src_key_len: Length of @src_key in bytes.
 *
 * This is the merge (occupied-destination) counterpart of
 * cds_ft_rekey_graft.  It is to cds_ft_rekey_graft what cds_ft_merge_at is
 * to cds_ft_graft.  It has the same disjoint-key and EAGER requirements, and
 * the same rules on a fixed-length group.  It returns the same statuses as
 * cds_ft_rekey_graft, except that it never returns
 * CDS_FT_STATUS_POPULATED_ERROR: an occupied @dst_key is merged into.
 *
 * ONE FURTHER DIFFERENCE FROM ITS GRAFT SIBLING: the union into an occupied
 * destination is built out of the merge subsystem.  So a library compiled
 * with -DNO_FEATURE_FT_MERGE answers CDS_FT_STATUS_NOT_SUPPORTED for EVERY
 * call here, as cds_ft_merge and cds_ft_merge_at do.  cds_ft_rekey_graft
 * stays compiled in on such a build.  Query cds_ft_merge_enabled() to tell
 * the two configurations apart.  Do not infer it from a NOT_SUPPORTED:
 * either entry can also return that for an uncovered SHAPE.
 *
 * Update concurrency: the same as cds_ft_rekey_graft.
 *
 * On a group with uncounted nodes
 * (cds_ft_group_attr_set_rank_uncounted_depth or
 * cds_ft_group_attr_set_rank_dynamic), the rekey decides again, for each
 * moved node and each node it builds, whether it keeps a count.  It does
 * so as cds_ft_rekey_graft does, at the same cost.
 */
enum cds_ft_status cds_ft_rekey_merge(struct cds_ft *ft,
		const uint8_t *dst_key, size_t dst_key_len,
		const uint8_t *src_key, size_t src_key_len);

/*
 * A hold: a reader keeps the rekeys of a trie away.
 *
 * A rekey between two calls to cds_ft_next can move a key from ahead of a scan
 * to behind it.  The scan then misses the key.  A move the other way makes the
 * scan return the key twice.  There are two ways to take a hold:
 *  - cds_ft_rekey_hold_sync waits for the rekeys under way.  After it returns,
 *    no rekey commits until the release.  Use it for a scan;
 *  - cds_ft_rekey_hold never waits, but at most 8 rekeys can still commit
 *    after it returns.  It only limits how many rekeys disturb the reader.
 *
 * A scan with no key moved by a rekey:
 *
 *	struct cds_ft_rekey_hold h;
 *
 *	cds_ft_rekey_hold_sync(ft, &h);
 *	rcu_read_lock();
 *	... scan ...
 *	rcu_read_unlock();
 *	cds_ft_rekey_release(ft, &h);
 *
 * New rekeys of the trie (cds_ft_rekey_graft, cds_ft_rekey_merge) wait until
 * the hold is released.  The other updates do not wait for a hold: inserts,
 * removes, grafts, detaches and merges.  So a hold does not help against an
 * application which moves keys with a detach and a graft.  Under
 * CDS_FT_WRITER_EXTERNAL_SYNC, a rekey waits while its caller owns the writer
 * lock of the application.  So the other updates then wait for that lock.
 *
 * A hold may span several read-side critical sections.  Several threads can
 * have a hold at the same time.  One thread can have several, but only the
 * first can come from cds_ft_rekey_hold_sync (see THE RULE).
 *
 * THE RULE.  Three calls can wait until other threads release their holds:
 * cds_ft_rekey_graft, cds_ft_rekey_merge and cds_ft_rekey_hold_sync.  If a
 * hold cannot be released before such a call returns, this is a deadlock.  It
 * is like a call to synchronize_rcu() inside a read-side critical section.  So
 * a thread which has a hold must not:
 *  - make one of these three calls, on any trie.  With two tries, two threads
 *    could wait for each other.  On a trie which is not exclusive, the library
 *    stops the process;
 *  - wait for a thread which may be in one of these calls;
 *  - wait for a lock whose owner may be in one of these calls.  Under
 *    CDS_FT_WRITER_EXTERNAL_SYNC, the writer lock of the application is such a
 *    lock.  So do not take it under a hold, not even to insert a key.
 *
 * Keep a hold for a short time: every rekey of the trie waits for it.  The
 * holds of a trie share a few counters, so taking one is not as cheap as a
 * read-side critical section.
 *
 * Release a hold in the thread which took it.  Every release, and every rekey,
 * must have returned before cds_ft_destroy and cds_ft_make_exclusive.
 */
struct cds_ft_rekey_hold {
	unsigned int entry;	/* internal */
};

/*
 * cds_ft_rekey_hold - Take a hold without waiting.
 * @ft: The Fractal Trie.
 * @h: The hold.  The caller keeps it until cds_ft_rekey_release.
 *
 * Never waits, so it may be called inside a read-side critical section.  A few
 * rekeys, at most 8, can still commit after it returns.  Then none does until
 * the release.
 */
void cds_ft_rekey_hold(struct cds_ft *ft, struct cds_ft_rekey_hold *h);

/*
 * cds_ft_rekey_hold_sync - Take a hold, and wait for the rekeys under way.
 * @ft: The Fractal Trie.
 * @h: The hold.  The caller keeps it until cds_ft_rekey_release.
 *
 * After it returns, no rekey of @ft commits until the release.
 *
 * It waits for the rekeys under way, and they wait for grace periods.  So the
 * rules of synchronize_rcu() apply.  Do not call it inside a read-side critical
 * section.  Do not call it with a lock which a reader may wait for inside a
 * read-side critical section.  Under QSBR, it reports a quiescent state for the
 * calling thread.
 *
 * It can also wait for the holds of other threads: a rekey which came first
 * waits for them, and this call waits for that rekey.  So THE RULE above
 * applies to it.
 */
void cds_ft_rekey_hold_sync(struct cds_ft *ft, struct cds_ft_rekey_hold *h);

/*
 * cds_ft_rekey_release - Release a hold.
 * @ft: The Fractal Trie.
 * @h: The hold, from cds_ft_rekey_hold or cds_ft_rekey_hold_sync.
 *
 * Never waits.
 */
void cds_ft_rekey_release(struct cds_ft *ft, struct cds_ft_rekey_hold *h);

/*
 * Trie lifecycle
 *
 * A group is a set of Fractal Trie instances that share allocation
 * arenas and configuration.  The configuration is the key length, the
 * lookup optimization, the NUMA / page-size policy and the ordered-list
 * mode.
 *
 * Groups exist for the bulk operations: cds_ft_graft, cds_ft_graft_swap,
 * cds_ft_detach, cds_ft_merge and cds_ft_merge_at.  Those move or combine
 * whole sub-tries between tries.  This is sound and cheap only when the
 * tries share a group's arenas and key mapping.  Create a group with
 * cds_ft_group_create(), then create tries within it with cds_ft_create().
 */

/*
 * _cds_ft_group_create - API used by the cds_ft_group_create wrappers
 * below.  Do not use directly.
 */
enum cds_ft_status _cds_ft_group_create(const struct cds_ft_group_attr *attr,
		struct cds_ft_group **result_ft_group,
		const struct rcu_flavor_struct *flavor);

/*
 * cds_ft_group_create_flavor - Create a Fractal Trie group tied to an
 *                              explicit RCU flavor.
 * @attr: Fractal Trie attributes.
 * @result_ft_group: Fractal Trie group output. Set to the newly created
 *                   trie group on success, or NULL on error.
 * @flavor: Flavor of liburcu used to synchronize the group's tries
 *          (e.g. &urcu_memb_flavor, &urcu_qsbr_flavor).
 *
 * The @attr pointer is used to specify the Fractal Trie attributes. If
 * NULL, use default attribute values. The @attr can be destroyed
 * by the caller immediately after cds_ft_group_create_flavor()
 * returns. The caller keeps ownership of @attr. Default attributes
 * select a variable key length.
 *
 * This is the form to use with the modern <urcu/urcu-*.h> flavor
 * headers.  Those clear the URCU API mapping at the end of the header
 * (urcu/map/clear.h), which makes cds_ft_group_create() unavailable.
 * Mirrors cds_lfht_new_flavor().
 *
 * Returns CDS_FT_STATUS_OK on success, or a negative cds_ft_status
 * on error.
 */
static inline
enum cds_ft_status cds_ft_group_create_flavor(const struct cds_ft_group_attr *attr,
		struct cds_ft_group **result_ft_group,
		const struct rcu_flavor_struct *flavor)
{
	return _cds_ft_group_create(attr, result_ft_group, flavor);
}

#ifdef URCU_API_MAP
/*
 * cds_ft_group_create - Create a Fractal Trie group.
 * @attr: Fractal Trie attributes.
 * @result_ft_group: Fractal Trie group output. Set to the newly created
 *                   trie group on success, or NULL on error.
 *
 * Same as cds_ft_group_create_flavor().  The group is bound to the RCU
 * flavor selected by the URCU API mapping of the previously included
 * flavor header.  That is a legacy <urcu.h> / <urcu-qsbr.h>-style
 * include, or URCU_API_MAP defined before a modern flavor header.
 *
 * Returns CDS_FT_STATUS_OK on success, or a negative cds_ft_status
 * on error.
 */
static inline
enum cds_ft_status cds_ft_group_create(const struct cds_ft_group_attr *attr,
		struct cds_ft_group **result_ft_group)
{
	return _cds_ft_group_create(attr, result_ft_group, &rcu_flavor);
}
#endif /* URCU_API_MAP */

/*
 * cds_ft_group_destroy - Destroy a Fractal Trie group.
 * @ft_group: The Fractal Trie group.
 *
 * Return CDS_FT_STATUS_OK on success, or CDS_FT_STATUS_BUSY_ERROR
 * if it is not possible to destroy the group because trie instances
 * created from it still exist.  Return
 * CDS_FT_STATUS_INVALID_ARGUMENT_ERROR, and destroy nothing, if it is
 * called from within a read-side critical section.  Under QSBR such a
 * call cannot be detected.
 *
 * The tries of a group free their nodes after a grace period, and
 * cds_ft_destroy() does not wait for these frees.  This function
 * does.  Before it frees the group's memory, it empties the caches as
 * cds_ft_group_cache_shrink() does, and calls rcu_barrier().  When it returns,
 * the memory of the group and of all its tries is returned.  The call
 * takes about one grace period.  The calling thread must be registered
 * with the group's RCU flavor, and online under QSBR.  Like
 * rcu_barrier(), it must not be called from within a read-side
 * critical section, nor from a call_rcu callback.
 */
enum cds_ft_status cds_ft_group_destroy(struct cds_ft_group *ft_group);

/*
 * cds_ft_group_cache_shrink - Empty the slab caches of a group.
 * @ft_group: The Fractal Trie group.
 *
 * With CDS_FT_OPTIMIZE_THROUGHPUT, each CPU keeps a slab cache of free
 * node slots for each arena of the group (see enum cds_ft_optimize).  A
 * cached slot keeps its whole range resident.  This function gives every
 * cached slot back to its arena.  A range with no live node left then
 * gives its memory back to the system.  The arena keeps its newest
 * range even when it is empty, because new nodes are allocated from it.
 *
 * It moves no node.  A range which still holds a live node stays
 * resident.  cds_ft_compact() moves nodes out of sparse ranges.
 *
 * A remove frees the internal nodes and ordered-list cells which the
 * trie no longer needs.  Unless the trie is exclusive
 * (cds_ft_make_exclusive()), their slots are free only after a grace
 * period.  Each CPU gathers the slots it frees into batches, which wait
 * for a grace period together.  This function waits for those frees: it
 * calls the rcu_barrier() of the group's RCU flavor.  When it returns,
 * every slot freed before the call is back in its arena.  Slots freed
 * during the call can stay in any cache or batch, and the caches fill
 * again as the tries change.
 *
 * With CDS_FT_OPTIMIZE_RSS, the group has no slab cache.  This function
 * then only waits for the frees.
 *
 * It may run concurrently with any operation on the tries of the group,
 * cds_ft_compact() included, but not with cds_ft_group_destroy().  It
 * waits for the lock of each cache, which other threads hold only for
 * short sections.  It takes about one grace period.  It hands batches
 * to call_rcu(), so the calling thread must be registered with the
 * group's RCU flavor, and online under QSBR.  Like rcu_barrier(), it
 * must not be called from within a read-side critical section, nor
 * from a call_rcu callback.  Called from within a read-side critical
 * section, it prints an error and does nothing.  Under QSBR such a call
 * cannot be detected.  It is not async-signal-safe.
 */
void cds_ft_group_cache_shrink(struct cds_ft_group *ft_group);

/*
 * cds_ft_create - Create a Fractal Trie.
 * @ft_group: The Fractal Trie group.
 * @attr: Per-instance Fractal Trie attributes (may be NULL for defaults).
 * @result_ft: Fractal Trie output. Set to the newly created trie on
 *          success, or NULL on error.
 *
 * If @attr is NULL, defaults are used (exclusive = false).  The @attr
 * can be destroyed by the caller immediately after cds_ft_create()
 * returns; the caller keeps ownership of @attr.
 *
 * Returns CDS_FT_STATUS_OK on success, or a negative cds_ft_status
 * on error.
 */
enum cds_ft_status cds_ft_create(struct cds_ft_group *ft_group,
		const struct cds_ft_attr *attr,
		struct cds_ft **result_ft);

/*
 * cds_ft_destroy - Destroy a Fractal Trie.
 * @ft: The Fractal Trie.
 *
 * There should be no more concurrent insert, delete, nor look-up
 * performed on the Fractal Trie while it is being destroyed (ensured
 * by the caller).
 *
 * The trie should be drained first.  Destroying a non-empty trie does
 * not reclaim its remaining internal nodes and ordered-list cells.  It
 * also leaves the application's external nodes unreachable, with their
 * linkage fields dangling.  See the "Efficient
 * bulk-removal pattern" above for draining a trie with a single
 * grace period.
 *
 * This does not wait for a grace period.  The trie's nodes are freed
 * after one, and cds_ft_group_destroy() waits for these frees.
 *
 * No compaction pass may run in another thread during the call.  A pass
 * begun with cds_ft_compact_begin and never ended is ended here, as by
 * cds_ft_compact_end: its state pointer is dead afterwards.
 */
void cds_ft_destroy(struct cds_ft *ft);

/*
 * Trie properties
 */

/*
 * cds_ft_empty - Test whether a Fractal Trie contains any nodes.
 * @ft: The Fractal Trie.
 *
 * Returns true if the trie contains no nodes, false otherwise.
 *
 * An RCU read-side lock must be held while calling this function.
 * The result is a snapshot: concurrent updates may change the
 * emptiness state at any time.
 */
bool cds_ft_empty(struct cds_ft *ft);

/*
 * cds_ft_count_keys - Return the number of unique keys in a Fractal Trie.
 * @ft: The Fractal Trie.
 *
 * Returns the number of distinct keys that have at least one external
 * node. Duplicates at the same key are counted as one.
 *
 * O(1) when the group enables order statistics
 * (cds_ft_group_attr_set_rank_stats) and the root keeps a count.  With
 * an uncounted depth (cds_ft_group_attr_set_rank_uncounted_depth), the
 * root keeps no count.  In the dynamic mode
 * (cds_ft_group_attr_set_rank_dynamic), writers may make the root
 * uncounted for a time.  The call then adds the counts of the children
 * of each uncounted node, which is much slower: see "Read-side cost" at
 * cds_ft_group_attr_set_rank_uncounted_depth.  Without order statistics
 * (the default), O(size): a structural enumeration of the trie.  The RCU
 * read-side lock must be held while calling this function. Concurrent
 * updates may occur, so the result is an approximation when updates are
 * in progress.
 *
 * If a rekey of the trie commits during the call, the call starts over.  So
 * a rekey does not make it count a key twice, or miss one.  After it started
 * over 3 times (the default), new rekeys wait until the call returns: see
 * cds_ft_group_attr_set_rekey_hold_tries.  When the call is O(size), they
 * can wait for the time of several walks of the trie.  With the root split
 * counter, described next, the call does not start over.
 *
 * With the root split counter on
 * (cds_ft_group_attr_set_rank_root_split), the call does not walk the
 * trie, even with uncounted nodes.  It adds up one counter per
 * possible CPU.  Each insert, remove or bulk operation which changes
 * the number of keys adds its change to the counter of its CPU, just
 * after the change is visible to lookups.  The result is exact when no
 * insert, remove or bulk operation runs during the call.  While writers
 * run, it may be off in either direction by the operations in
 * progress.  It may then miss a key which a lookup already finds.  A
 * negative sum is returned as 0.
 *
 * With cds_ft_group_attr_set_rank_reader_promote, this call may take
 * locks and write to the trie before it returns.  See that function.
 */
unsigned long cds_ft_count_keys(struct cds_ft *ft);

/*
 * cds_ft_count_keys_prefix - Return the number of unique keys under a prefix.
 * @ft: The Fractal Trie.
 * @prefix: The key prefix to count under.
 * @prefix_len: Length of the prefix in bytes. Use 0 to count all keys
 *              (equivalent to cds_ft_count_keys).
 *
 * Returns the number of distinct keys whose key starts with @prefix.
 *
 * O(prefix_len) when the group enables order statistics
 * (cds_ft_group_attr_set_rank_stats): it reads a maintained count, not a
 * full scan.  Where the prefix ends at an uncounted node, the call adds
 * the counts of its children instead, as cds_ft_count_keys does.
 * Without order statistics (the default), O(size of the matching
 * subtree): the prefix descent is the same, but the count is then a
 * structural enumeration.  The RCU read-side lock must be held while
 * calling this function.
 *
 * The result is an approximation while updates are in progress.  A rekey
 * which commits during the call makes it start over: see cds_ft_count_keys.
 *
 * With cds_ft_group_attr_set_rank_reader_promote, this call may take
 * locks and write to the trie before it returns.  See that function.
 */
unsigned long cds_ft_count_keys_prefix(struct cds_ft *ft,
		const uint8_t *prefix, size_t prefix_len);

/*
 * cds_ft_lookup_nth - Lookup the nth key in forward (smallest-first) order.
 * @ft: The Fractal Trie.
 * @iter: Iterator (must be created via cds_ft_iter_create).
 * @n: 0-indexed rank from the first (smallest) key.
 *
 * Finds the key at rank @n in the trie's sorted key order. On success the
 * iterator points to the first external node of the nth key and the
 * result key is accessible via cds_ft_iter_get_key().
 *
 * Returns CDS_FT_STATUS_OK on success or CDS_FT_STATUS_NOT_FOUND if
 * @n >= the number of keys. O(depth) when the group enables order statistics
 * (cds_ft_group_attr_set_rank_stats); otherwise (the default) O(n), iterating
 * forward from the first key.
 * The RCU read-side lock must be held.
 *
 * While writers run, the result is a key which is in the trie, or was
 * during the call.  Its rank can be off by the keys inserted or removed
 * during the call.  With order statistics, a concurrent remove can make
 * the descent run short.  The call then starts again.  The number of new
 * starts has no bound, but each one needs another commit during the call.
 *
 * With cds_ft_group_attr_set_rank_reader_promote, this call may take
 * locks and write to the trie before it returns.  See that function.
 *
 * A rekey which commits during this call makes it start over: see
 * cds_ft_group_attr_set_rekey.
 */
enum cds_ft_status cds_ft_lookup_nth(struct cds_ft *ft,
		struct cds_ft_iter *iter,
		unsigned long n);

/*
 * cds_ft_lookup_nth_last - Lookup the nth key from the last (largest) key.
 * @ft: The Fractal Trie.
 * @iter: Iterator (must be created via cds_ft_iter_create).
 * @n: 0-indexed rank from the last (largest) key. 0 is the largest key.
 *
 * With order statistics enabled (cds_ft_group_attr_set_rank_stats) this
 * descends from the right (largest children first) using per-node key
 * counters, in O(depth).  So concurrent updates to the low end of the key
 * space do not affect the traversal.  Otherwise (the default) it positions
 * at the last key and steps back @n, in O(n).
 *
 * On success the iterator points at the nth-from-last key
 * (cds_ft_iter_node() / cds_ft_iter_get_key()).  On NOT_FOUND it is left
 * unpositioned (cds_ft_iter_node() returns NULL).
 * Returns CDS_FT_STATUS_NOT_FOUND if @n >= the number of keys.
 * The RCU read-side lock must be held.
 *
 * While writers run, the result is a key which is in the trie, or was
 * during the call.  Its rank can be off by the keys inserted or removed
 * during the call.  With order statistics, a concurrent remove can make
 * the descent run short.  The call then starts again.  The number of new
 * starts has no bound, but each one needs another commit during the call.
 *
 * With cds_ft_group_attr_set_rank_reader_promote, this call may take
 * locks and write to the trie before it returns.  See that function.
 *
 * A rekey which commits during this call makes it start over: see
 * cds_ft_group_attr_set_rekey.
 */
enum cds_ft_status cds_ft_lookup_nth_last(struct cds_ft *ft,
		struct cds_ft_iter *iter,
		unsigned long n);

/*
 * cds_ft_iter_skip_forward - Skip forward by @n keys from the current position.
 * @ft: The Fractal Trie.
 * @iter: Iterator positioned at a valid key.
 * @n: Number of keys to skip forward. 0 is a no-op.
 *
 * With order statistics enabled (cds_ft_group_attr_set_rank_stats) this
 * traverses locally from the current position, in O(depth).  It touches
 * only nodes between the start and end positions.  So concurrent mutations
 * in unrelated key ranges do not affect the result.  Otherwise (the
 * default) it advances @n keys via cds_ft_next, in O(n).
 *
 * On success the iterator is repositioned at the target key
 * (cds_ft_iter_node() / cds_ft_iter_get_key()).  On NOT_FOUND it is left
 * unpositioned (cds_ft_iter_node() returns NULL).  Returns
 * CDS_FT_STATUS_NOT_FOUND if the target is out of range. The RCU
 * read-side lock must be held.
 *
 * While writers run, the same holds as for cds_ft_lookup_nth().  If a
 * writer removed the start key, the call counts from the position the
 * key held, as cds_ft_next() and cds_ft_prev() do.
 *
 * With cds_ft_group_attr_set_rank_reader_promote, this call may take
 * locks and write to the trie before it returns.  See that function.
 *
 * A rekey which commits during this call makes it start over: see
 * cds_ft_group_attr_set_rekey.
 */
enum cds_ft_status cds_ft_iter_skip_forward(struct cds_ft *ft,
		struct cds_ft_iter *iter,
		unsigned long n);

/*
 * cds_ft_iter_skip_reverse - Skip backward by @n keys from the current position.
 * @ft: The Fractal Trie.
 * @iter: Iterator positioned at a valid key.
 * @n: Number of keys to skip backward. 0 is a no-op.
 *
 * With order statistics enabled (cds_ft_group_attr_set_rank_stats) this
 * traverses locally from the current position, in O(depth).  It touches
 * only nodes between the start and end positions.  So concurrent mutations
 * in unrelated key ranges do not affect the result.  Otherwise (the
 * default) it steps back @n keys via cds_ft_prev, in O(n).
 *
 * On success the iterator is repositioned at the target key
 * (cds_ft_iter_node() / cds_ft_iter_get_key()).  On NOT_FOUND it is left
 * unpositioned (cds_ft_iter_node() returns NULL).  Returns
 * CDS_FT_STATUS_NOT_FOUND if @n exceeds the number of preceding keys.
 * The RCU read-side lock must be held.
 *
 * While writers run, the same holds as for cds_ft_lookup_nth().  If a
 * writer removed the start key, the call counts from the position the
 * key held, as cds_ft_next() and cds_ft_prev() do.
 *
 * With cds_ft_group_attr_set_rank_reader_promote, this call may take
 * locks and write to the trie before it returns.  See that function.
 *
 * A rekey which commits during this call makes it start over: see
 * cds_ft_group_attr_set_rekey.
 */
enum cds_ft_status cds_ft_iter_skip_reverse(struct cds_ft *ft,
		struct cds_ft_iter *iter,
		unsigned long n);

/*
 * cds_ft_count_entries - Count the external nodes in a Fractal Trie.
 * @ft: The Fractal Trie.
 * @count: Number of external nodes (output).
 *
 * Sets *@count to the total number of external nodes (user-visible nodes)
 * currently stored in the trie, including duplicates. Each node in a
 * duplicate chain is counted individually.
 *
 * This function has O(n) time complexity where n is the number of
 * external nodes. The RCU read-side lock must be held while calling
 * this function. Concurrent updates may occur during the traversal,
 * so the result is an approximation when updates are in progress.
 *
 * It allocates an iterator, so it may block in the memory allocator.
 *
 * Returns CDS_FT_STATUS_OK on success, also when the trie is empty.
 * On error, sets *@count to 0 and returns:
 * - CDS_FT_STATUS_MEMORY_ERROR if the iterator cannot be allocated;
 * - the error which stopped the traversal otherwise.
 */
enum cds_ft_status cds_ft_count_entries(struct cds_ft *ft,
		unsigned long *count);

/*
 * cds_ft_max_used_key_len - Return the maximum key length inserted.
 * @ft: The Fractal Trie.
 *
 * Returns a bound on the maximum key length currently held by this
 * trie instance. This is a conservative (over-)estimate: it is
 * updated on insert but not decremented on remove or detach.
 * An operation can raise it and then fail.  It keeps the higher value.
 * cds_ft_recompute_stats() lowers it to the longest key in the trie.
 *
 * Two cases lower it:
 * - A same-trie rekey.  Its own overflow gate may find the estimate
 *   too coarse to answer.  It then recomputes the estimate exactly
 *   first.  So a successful unequal-length cds_ft_rekey_* may leave a
 *   SMALLER value than it found.
 * - A bulk operation with an EXCLUSIVE source: cds_ft_graft,
 *   cds_ft_graft_swap, or cds_ft_merge_at at the source's root.  When
 *   this estimate would refuse the source with
 *   CDS_FT_STATUS_OVERFLOW_ERROR, the operation recomputes the
 *   source's value before answering.  The caller does not need to call
 *   cds_ft_recompute_stats() first.
 * The result is still an upper bound on every key present.  That is
 * all any caller may rely on.
 *
 * Returns 0 if the trie is empty or has never had a key inserted.
 *
 * It does not require the RCU read-side lock to be held.  While a
 * cds_ft_recompute_stats() call runs, it also reads the lengths which
 * that call has recorded, and returns the larger value.
 */
size_t cds_ft_max_used_key_len(const struct cds_ft *ft);

/*
 * cds_ft_recompute_stats - Recompute conservative statistics.
 * @ft: The Fractal Trie.
 *
 * Iterate through the trie to recompute the exact maximum used key
 * length.  This operation can lower the value, unlike insert which only
 * ever increases it.
 *
 * Call it from a registered thread, outside any RCU read-side critical
 * section.  It takes its own, and it may wait for a grace period, so it
 * may block.  Inside a read-side critical section it returns
 * CDS_FT_STATUS_INVALID_ARGUMENT_ERROR and changes nothing.  (Under QSBR a
 * read-side critical section cannot be detected.  The call then reports a
 * quiescent state for the calling thread.)
 *
 * On a CDS_FT_WRITER_LOCK_FINE trie it may run beside the point writers.
 * It waits for a running bulk operation (graft, merge, rekey, detach) to
 * end, and bulk operations wait for it.  While a bulk operation waits for
 * it, the point writers serialize on the trie-wide writer lock.  When the
 * call returns, the value is at or above the length of every key in the
 * trie, and it stays so.  During the call, cds_ft_max_used_key_len() never
 * reads a value below a key in the trie.  The value may stay above the
 * exact one when point writers insert or remove keys during the walk.
 * Under CDS_FT_WRITER_LOCK_COARSE it takes the trie-wide writer lock.
 * Under CDS_FT_WRITER_EXTERNAL_SYNC the caller excludes the other
 * writers, as for any update.
 *
 * Typically used after a batch of removals or a detach operation
 * when the caller needs an accurate max_used_key_len for a
 * subsequent graft validation.
 *
 * Returns CDS_FT_STATUS_OK on success.
 */
enum cds_ft_status cds_ft_recompute_stats(struct cds_ft *ft);

/*
 * cds_ft_rank_stats_recount - Make the uncounted nodes counted again.
 * @ft: The Fractal Trie instance.
 *
 * On a group with the dynamic rank mode
 * (cds_ft_group_attr_set_rank_dynamic), writers make hot nodes
 * uncounted, and make them counted again once their writes cool down.
 * This call makes every uncounted node counted, whatever its heat.  It
 * waits for no grace period.  It runs the steps of
 * cds_ft_rank_recount_begin / _step / _end with force on, until the
 * recount is DONE.  Under QSBR, it reports a quiescent state between two
 * steps.  Each step holds every writer of the trie back (see the
 * resumable recount below).
 *
 * A node whose lock a writer keeps holding stays uncounted.  So does a
 * node whose child a writer makes uncounted meanwhile.  So the call gives
 * up with CDS_FT_STATUS_BUSY_ERROR past a bound in passes.  With no
 * writer running, every node is counted on return, except the nodes whose
 * start depth is below the uncounted depth
 * (cds_ft_group_attr_set_rank_uncounted_depth).  Those stay uncounted for
 * good.
 *
 * The call is meant for a quiet period.  Beside writers, a hot node it
 * promotes is demoted again at once.  To recount beside writers, drive
 * the steps with force off.
 *
 * Must be called outside any RCU read-side critical section, by a
 * registered thread which is online under QSBR.  Writers may run
 * concurrently on a CDS_FT_WRITER_LOCK_FINE or COARSE group.  With
 * CDS_FT_WRITER_EXTERNAL_SYNC, the caller must exclude the writers, as
 * for a mutating call.
 *
 * Returns:
 *   CDS_FT_STATUS_OK: done;
 *   CDS_FT_STATUS_BUSY_ERROR: another recount of @ft is in flight (a
 *     state of cds_ft_rank_recount_begin not ended yet: end it first,
 *     the call does not wait for it), or the writers kept refusing the
 *     recount past the bound, and nodes are left uncounted;
 *   CDS_FT_STATUS_MEMORY_ERROR: allocation failure;
 *   CDS_FT_STATUS_NOT_SUPPORTED: the group does not have the dynamic
 *     mode;
 *   CDS_FT_STATUS_INVALID_ARGUMENT_ERROR: a NULL @ft, or a call inside a
 *     read-side critical section.
 */
enum cds_ft_status cds_ft_rank_stats_recount(struct cds_ft *ft);

/*
 * Status of a cds_ft_rank_recount_step.
 */
enum cds_ft_rank_recount_status {
	CDS_FT_RANK_RECOUNT_DONE	= 0,	/* the recount is over */
	CDS_FT_RANK_RECOUNT_MORE	= 1,	/* more work remains */
	CDS_FT_RANK_RECOUNT_BUSY	= 2,	/* a writer held a lock */
	CDS_FT_RANK_RECOUNT_INVALID_ARGUMENT = 3,	/* nothing done */
};

/*
 * Resumable recount (cds_ft_rank_recount_begin / _step / _end).
 *
 * Does the work of cds_ft_rank_stats_recount in steps, which the caller
 * drives.  Each step runs in one read-side critical section of its own,
 * which ends with the step: no node pointer of the walk survives a step.
 * Under a quiescent-state flavor (QSBR), the caller may report a
 * quiescent state or go offline between two steps.  The step API does
 * not do it.  Each step tolerates the trie changing, during the step and
 * between steps: its cursor is a key, and each step descends from the
 * root to it again.
 *
 * On a CDS_FT_WRITER_LOCK_FINE shared trie, every writer of the trie
 * queues while a step runs.  A step stops after it visits @batch nodes,
 * or once 100 us have passed since it began, at the end of the node it
 * is visiting.  A step does not wait long for a lock which a writer
 * holds.  It tries to take the lock for at most 20 us, then counts the
 * node as refused.  So one step stalls the writers for at most 100 us of
 * its own work, plus the descent to its cursor and the end of its last
 * node.  Preemption of the step's thread adds to that.  Outside a step,
 * a writer may promote a cold uncounted node which its own op found.  It
 * does so after its op ends.  The other writers queue meanwhile, for at
 * most 50 us plus one lock attempt.
 *
 * The recount runs in passes.  A pass visits the uncounted nodes in key
 * order.  It promotes a node only when all its children are counted.  It
 * defers the others to a later pass.  A step goes on with the pass from
 * its cursor, for up to @batch nodes.  A pass that reaches the end of
 * the trie starts the next one at the beginning.  The recount is DONE
 * after a pass that promoted nothing, missed nothing and was refused
 * nothing.  Under force, that pass must also have deferred nothing.
 * cds_ft_rank_recount_last_pass gives the counts of the last pass, and
 * their sums over all passes.  With no writer running, the recount needs
 * at most one pass more than the number of uncounted nodes on the
 * longest path from the root.  Every uncounted node is then counted,
 * except these:
 *   - the nodes whose start depth is below the uncounted depth;
 *   - without force, the hot nodes and their uncounted ancestors.
 *
 *   struct cds_ft_rank_recount_state *st;
 *   enum cds_ft_rank_recount_status s;
 *   if (cds_ft_rank_recount_begin(ft, false, &st) != CDS_FT_STATUS_OK)
 *           return;   // see cds_ft_rank_recount_begin for the causes
 *   do {
 *           s = cds_ft_rank_recount_step(st, batch);
 *           // On CDS_FT_RANK_RECOUNT_BUSY, loop: a new pass tries
 *           // the refused nodes again.  A caller may also give up and
 *           // end the recount.
 *   } while (s != CDS_FT_RANK_RECOUNT_DONE);
 *   cds_ft_rank_recount_end(st);
 */
struct cds_ft_rank_recount_state;

/*
 * The counts of one pass of a recount (cds_ft_rank_recount_last_pass).
 *   @promoted  nodes made counted.
 *   @deferred  nodes the pass would have promoted (not pinned, and cold
 *              or under force) but for a child that was not counted
 *              yet.  Another pass may promote them: it helps when the
 *              pass promoted something.
 *   @refused   promotions that failed because a writer held a lock.  A
 *              later pass may succeed: retry later.
 *   @hot       nodes skipped as hot, without force only: writers stop
 *              there often.  Wait for their heat to decay, or force.
 *   @missed    nodes the pass could not visit: a node retired under the
 *              walk, a skip slot that did not re-anchor, a path too
 *              long.  Another pass gets them.
 */
struct cds_ft_rank_recount_pass {
	unsigned long promoted;
	unsigned long deferred;
	unsigned long refused;
	unsigned long hot;
	unsigned long missed;
};

/*
 * cds_ft_rank_recount_begin - Start a resumable recount of @ft.
 * @ft: The Fractal Trie instance.
 * @force: Promote hot nodes too.
 * @stp: Receives an opaque state to drive with cds_ft_rank_recount_step,
 *       or NULL on failure.
 *
 * Without @force, the recount skips a node whose recent writes (its heat)
 * are many: writers that stop there would demote it again at once.  Such
 * a node, and its uncounted ancestors, may stay uncounted when the walk
 * ends.  This is the form to run beside writers.  With @force, every
 * uncounted node is promoted, whatever its heat: the form for a quiet
 * period, which cds_ft_rank_stats_recount uses.
 *
 * Only one recount may be in flight per trie at a time.  Release the
 * state with cds_ft_rank_recount_end before cds_ft_destroy of @ft, which
 * aborts otherwise.  Until then, cds_ft_rank_stats_recount on @ft returns
 * CDS_FT_STATUS_BUSY_ERROR.
 *
 * Returns:
 *   CDS_FT_STATUS_OK: *@stp is a new state;
 *   CDS_FT_STATUS_INVALID_ARGUMENT_ERROR: @ft or @stp is NULL;
 *   CDS_FT_STATUS_NOT_SUPPORTED: the group of @ft does not have the
 *     dynamic rank mode, so there is nothing to recount;
 *   CDS_FT_STATUS_MEMORY_ERROR: allocation failure;
 *   CDS_FT_STATUS_BUSY_ERROR: a recount of @ft is already in flight.
 */
enum cds_ft_status cds_ft_rank_recount_begin(struct cds_ft *ft, bool force,
		struct cds_ft_rank_recount_state **stp);

/*
 * cds_ft_rank_recount_step - Visit up to @batch uncounted nodes, and
 * promote those it can.
 * @st: State from cds_ft_rank_recount_begin.
 * @batch: Maximum uncounted nodes to visit this step (0 selects 64).
 *
 * Must be called outside any RCU read-side critical section, by a
 * registered thread which is online under QSBR: the step's read-side
 * critical section does nothing for an offline QSBR thread, and that is
 * not detected.  Writers may run concurrently on a
 * CDS_FT_WRITER_LOCK_FINE or COARSE group.  With
 * CDS_FT_WRITER_EXTERNAL_SYNC, the caller must exclude the writers, as
 * for a mutating call.
 *
 * Returns:
 *   CDS_FT_RANK_RECOUNT_MORE: the step stopped at its batch or its time
 *     bound; or a pass ended that promoted or missed a node; or, under
 *     force, a pass ended that deferred a node.  Call again.
 *   CDS_FT_RANK_RECOUNT_DONE: a pass ended that promoted, missed and
 *     was refused nothing (and, under force, deferred nothing): the
 *     recount is over.  Later calls return DONE again.
 *   CDS_FT_RANK_RECOUNT_BUSY: a pass ended that promoted and missed
 *     nothing, but a writer's lock refused a promotion.  Call again:
 *     the next pass retries it.
 *   CDS_FT_RANK_RECOUNT_INVALID_ARGUMENT: a NULL @st, or a call inside a
 *     read-side critical section.
 * The trie is valid at every step boundary.
 */
enum cds_ft_rank_recount_status cds_ft_rank_recount_step(
		struct cds_ft_rank_recount_state *st, size_t batch);

/*
 * cds_ft_rank_recount_last_pass - The counts of the passes completed.
 * @st: State from cds_ft_rank_recount_begin.
 * @last: Out, may be NULL: the counts of the last pass completed.
 * @total: Out, may be NULL: the sums over every pass completed.
 *
 * Returns false, filling nothing, for a NULL @st or before the first
 * pass completed.  A step that returns CDS_FT_RANK_RECOUNT_BUSY or
 * CDS_FT_RANK_RECOUNT_DONE has just completed a pass.  So may one that
 * returns CDS_FT_RANK_RECOUNT_MORE.  See struct cds_ft_rank_recount_pass
 * for what each count suggests.
 */
bool cds_ft_rank_recount_last_pass(const struct cds_ft_rank_recount_state *st,
		struct cds_ft_rank_recount_pass *last,
		struct cds_ft_rank_recount_pass *total);

/*
 * cds_ft_rank_recount_end - Finish a recount and release its state.
 * @st: State from cds_ft_rank_recount_begin.
 *
 * Must be called exactly once after cds_ft_rank_recount_begin, whether
 * the recount reached DONE or the caller stopped early.  Stopping early
 * leaves the nodes not promoted yet as they are.
 */
void cds_ft_rank_recount_end(struct cds_ft_rank_recount_state *st);

/*
 * Group queries
 */

/*
 * cds_ft_group_key_len - Return the key length configured for a group.
 * @group: The Fractal Trie group.
 *
 * Returns the fixed key length if the group is in fixed-length mode.
 * Returns CDS_FT_LEN_VARIABLE if the group supports variable-length keys.
 */
size_t cds_ft_group_key_len(const struct cds_ft_group *group);

/*
 * cds_ft_group_max_key_len - Return the maximum key length allowed by a group.
 * @group: The Fractal Trie group.
 *
 * Returns the maximum length (in bytes) of any key that can be stored
 * in a trie of this group.
 *
 * This value is intended for use by callers to allocate buffers for
 * output parameters (e.g., result_key). Even if the group is configured
 * as "unlimited," this function returns a finite, implementation-defined
 * maximum.
 */
size_t cds_ft_group_max_key_len(const struct cds_ft_group *group);

/*
 * cds_ft_group_key_map - Return the key map configured for a group.
 * @group: The Fractal Trie group.
 * @key_to_ordinal: Mapping from external key to ordered values.
 *                  (output, caller-provided array of CDS_FT_KEY_MAP_SIZE elements)
 * @ordinal_to_key: Mapping from ordered values to external key.
 *                  (output, caller-provided array of CDS_FT_KEY_MAP_SIZE elements)
 *
 * The key map is the order-preserving byte permutation set at group
 * creation; see cds_ft_group_attr_set_key_map for its meaning and
 * constraints.  Returns CDS_FT_STATUS_OK and fills both arrays if a
 * map was set with cds_ft_group_attr_set_key_map.  This holds for the
 * identity permutation too.  Returns CDS_FT_STATUS_NOT_FOUND if no map
 * was set.
 */
enum cds_ft_status cds_ft_group_key_map(const struct cds_ft_group *group, uint8_t *key_to_ordinal, uint8_t *ordinal_to_key);

/*
 * cds_ft_group_ordered_list - Whether a group maintains the key-ordered cell list.
 * @group: The Fractal Trie group.
 *
 * True when the group enabled the ordered list (the default;
 * cds_ft_group_attr_set_ordered_list(attr, false) disables it).  Immutable for
 * the life of the group.
 *
 * It is the precondition for the cell-cursor ordered walk:
 * cds_ft_cell_next_batch / cds_ft_cell_prev_batch and the
 * cds_ft_for_each_batched_rcu macros.  A list-off group has no cell list to
 * step.  So generic code should branch to cds_ft_for_each_rcu() when this
 * returns false.
 *
 * Note: cds_ft_node_get_key() does not need the list.  It works on a
 * list-off trie too, since reading ONE key needs no stepping.
 */
bool cds_ft_group_ordered_list(const struct cds_ft_group *group);

/*
 * cds_ft_group_rank_stats - Whether a group maintains per-node order-statistics
 *   key counts.
 * @group: The Fractal Trie group.
 *
 * True when the group enabled order statistics
 * (cds_ft_group_attr_set_rank_stats(attr, true); the default is OFF).
 * Immutable for the life of the group.
 *
 * This affects the rank / select / count queries: cds_ft_count_keys /
 * _prefix, cds_ft_lookup_nth / _last, cds_ft_iter_skip_forward / _reverse.
 * When true, they read a maintained per-node count and run in O(1) /
 * O(depth).  When false, they remain correct but fall back to a full
 * enumeration (count) or first/last + next/prev iteration (select / skip).
 */
bool cds_ft_group_rank_stats(const struct cds_ft_group *group);

/*
 * cds_ft_group_rank_uncounted_depth - Get the uncounted depth of a group.
 * @group: The Fractal Trie group.
 *
 * Return the depth set with cds_ft_group_attr_set_rank_uncounted_depth.
 * Return 0 when the feature is off, which includes a group without order
 * statistics.  Immutable for the life of the group.
 */
unsigned int cds_ft_group_rank_uncounted_depth(
		const struct cds_ft_group *group);

/*
 * cds_ft_group_rank_dynamic - Get whether a group uses the dynamic rank mode.
 * @group: The Fractal Trie group.
 *
 * Return the value set with cds_ft_group_attr_set_rank_dynamic.  Return
 * false for a group without order statistics.  Immutable for the life of
 * the group.
 */
bool cds_ft_group_rank_dynamic(const struct cds_ft_group *group);

/*
 * cds_ft_group_rank_root_split - Get whether a group uses the root split
 *                                counter.
 * @group: The Fractal Trie group.
 *
 * Return the value set with cds_ft_group_attr_set_rank_root_split.
 * Return false for a group without order statistics.  Immutable for the
 * life of the group.
 */
bool cds_ft_group_rank_root_split(const struct cds_ft_group *group);

/*
 * cds_ft_group_rank_reader_promote - Get whether the rank queries of a
 *                                    group may promote cold nodes.
 * @group: The Fractal Trie group.
 *
 * Return the value set with cds_ft_group_attr_set_rank_reader_promote.
 * Return false for a group without order statistics.  Immutable for the
 * life of the group.
 */
bool cds_ft_group_rank_reader_promote(const struct cds_ft_group *group);

/*
 * cds_ft_group_rekey_hold_tries - Get the number of failed tries after which a
 *                                 call takes a hold.
 * @group: The Fractal Trie group.
 *
 * See cds_ft_group_attr_set_rekey_hold_tries.  Immutable for the life of the
 * group.
 */
unsigned int cds_ft_group_rekey_hold_tries(const struct cds_ft_group *group);

/*
 * Attributes
 */

/*
 * cds_ft_group_attr_create - Create a Fractal Trie attribute structure.
 * @result: Attribute output. Set to the newly created attribute
 *          structure on success, or NULL on error.
 *
 * Returns CDS_FT_STATUS_OK on success, or a negative cds_ft_status
 * on error.
 */
enum cds_ft_status cds_ft_group_attr_create(struct cds_ft_group_attr **result);

/*
 * cds_ft_group_attr_destroy - Destroy a Fractal Trie attribute structure.
 * @attr: Fractal Trie attributes.
 */
void cds_ft_group_attr_destroy(struct cds_ft_group_attr *attr);

/*
 * cds_ft_group_attr_set_key_len - Set Fractal Trie key length attribute.
 * @attr: Fractal Trie attributes.
 * @key_len: Key length.
 * - CDS_FT_LEN_VARIABLE for variable length keys.
 * - > 0 for fixed length keys.
 * - 0 for a trie fixed to NIL keys only.
 *
 * Returns CDS_FT_STATUS_OK on success, or a negative cds_ft_status
 * on error.
 */
enum cds_ft_status cds_ft_group_attr_set_key_len(struct cds_ft_group_attr *attr, size_t key_len);

/*
 * cds_ft_group_attr_set_max_key_len - Set the maximum key length attribute.
 * @attr: Fractal Trie attributes.
 * @max_key_len: Maximum key length in bytes:
 * - n > 0: Limits keys to a maximum of n bytes.
 * - 0: Limits keys to length 0 (only NIL keys allowed).
 * - CDS_FT_MAX_LEN_UNLIMITED: No user-defined limit.
 *
 * Returns CDS_FT_STATUS_OK on success.
 * Returns CDS_FT_STATUS_INVALID_ARGUMENT_ERROR if @max_key_len
 * exceeds implementation-defined limits.
 */
enum cds_ft_status cds_ft_group_attr_set_max_key_len(struct cds_ft_group_attr *attr, size_t max_key_len);

/*
 * cds_ft_group_attr_set_key_map - Set Fractal Trie key map attribute.
 * @attr: Fractal Trie attributes.
 * @key_to_ordinal: Mapping from external key to ordered values.
 *                  (caller-provided array of CDS_FT_KEY_MAP_SIZE elements)
 * @ordinal_to_key: Mapping from ordered values to external key.
 *                  (caller-provided array of CDS_FT_KEY_MAP_SIZE elements)
 *
 * Both arrays must be permutations of 0..CDS_FT_KEY_MAP_SIZE-1.
 * @ordinal_to_key must be the exact inverse of @key_to_ordinal:
 * ordinal_to_key[key_to_ordinal[i]] == i for all i.  This bijection
 * defines the trie's key ordering.  Maps that are not exact inverses
 * are rejected.
 *
 * The map is an order-preserving bijection only: it re-orders the byte
 * alphabet but never folds distinct bytes onto one ordinal.  Folding
 * (e.g. case-insensitive matching) is intentionally unsupported here.
 * The speculative lookup fast path validates by comparing external key
 * bytes directly (memcmp against the candidate's stored key).  So a
 * non-injective map would let descent reach a leaf that validation then
 * rejects.  For case-folding or other canonicalization, normalize keys
 * to a canonical form in the application before insert and lookup.
 * Then leave the map unset, or set a bijection.
 *
 * Any map set here makes every operation translate its key bytes
 * through the map.  Lookups then take a slower path.  This holds for
 * the identity permutation too.  For the default lexicographic order,
 * do not call this function.
 *
 * Returns CDS_FT_STATUS_OK on success.
 * Returns CDS_FT_STATUS_INVALID_ARGUMENT_ERROR if either pointer is
 * NULL or the maps are not exact inverse permutations.
 */
enum cds_ft_status cds_ft_group_attr_set_key_map(struct cds_ft_group_attr *attr,
		const uint8_t *key_to_ordinal, const uint8_t *ordinal_to_key);

/*
 * cds_ft_group_attr_set_lookup_optimization - Select the trie's
 *                                             descent encoding for
 *                                             this group.
 * @attr: Fractal Trie group attributes.
 * @opt: One of enum cds_ft_lookup_optimization
 *       (SPECULATIVE or EAGER).
 *
 * SPECULATIVE is the default for a freshly created group attr and the
 * faster descent.  EAGER does a strict per-step exact compare at every
 * node (via cds_ft_eager_lookup_key); select it explicitly if you need
 * that.
 * Both modes return identical results and differ only in descent cost.
 *
 * Requirement: on 64-bit architectures, SPECULATIVE may use the
 * skip-compressed encoding, which stores data in unused high pointer
 * bits.
 *
 * On Linux the library asks the kernel whether address tagging is on:
 * the tagged address ABI (AArch64 MTE and top byte ignore, HWASan,
 * RISC-V pointer masking) and x86 LAM.  If it is, the group does not
 * use the skip-compressed encoding.  The check runs on the calling
 * thread, in cds_ft_group_attr_create(), in this function, and in
 * cds_ft_group_create() with a NULL attr.  It cannot see tagging turned
 * on later, nor tags the kernel does not know about, such as AArch64 PAC
 * signatures on data pointers.
 *
 * A group which uses the encoding cannot store a node pointer
 * (struct cds_ft_node *) with a bit set in those high bits.
 * cds_ft_insert(), cds_ft_insert_unique(), cds_ft_insert_replace() and
 * cds_ft_replace() refuse such a pointer with
 * CDS_FT_STATUS_INVALID_ARGUMENT_ERROR.  A group which does not use it
 * (EAGER, or tagging detected) stores the pointer as it is, tag
 * included, and hands it back unchanged.
 *
 * Returns CDS_FT_STATUS_OK on success,
 * CDS_FT_STATUS_INVALID_ARGUMENT_ERROR for an unknown @opt value.
 * Never returns NOT_SUPPORTED: both modes work on every architecture.
 */
enum cds_ft_status cds_ft_group_attr_set_lookup_optimization(
		struct cds_ft_group_attr *attr,
		enum cds_ft_lookup_optimization opt);

/*
 * cds_ft_group_attr_set_speculative_key_offset - Provide the leaf-key
 *                                                offset for speculative
 *                                                inequality lookups.
 * @attr: Fractal Trie group attributes.
 * @key_offset: Byte offset from the (struct cds_ft_node *) stored in the
 *              trie to the start of the caller-stored key bytes.  It is
 *              the same value passed to cds_ft_speculative_lookup_key.
 *              Typically: offsetof(user_struct, key_field) -
 *              offsetof(user_struct, ft_node_field).
 *
 * KEY REPRESENTATION CONTRACT: the bytes at @key_offset must be exactly
 * the bytes the application passed to cds_ft_insert() / the lookup APIs
 * for this node.  They are NOT the application's native scalar.  For
 * integer keys that is the big-endian form emitted by the
 * cds_ft_u64_to_key() API family, not the host-order integer.
 *
 * The iterator holds its key in ordinal order.  So the library applies the
 * group's key map when it copies these bytes into the iterator, and a
 * non-identity cds_ft_key_map is supported.  cds_ft_iter_get_key,
 * cds_ft_node_get_key and cds_ft_cell_get_key return the application's
 * bytes.
 *
 * Their byte order must therefore match what the trie was built with.
 * This differs from the candidate / speculative point lookups.  There,
 * the caller-side validation never makes the library interpret the
 * stored bytes.
 *
 * Optional, and only meaningful on a SPECULATIVE group on a
 * skip-compressed-capable arch (64-bit).  When provided, the
 * ordered-inequality lookups (cds_ft_lookup_ge/gt/le/lt,
 * cds_ft_next/prev) capture their result key by copying it from the
 * matched leaf.  The leaf already stores the full key for caller-side
 * validation.  Copying it is faster than rebuilding it from the trie
 * structure during descent.
 *
 * Those lookups read the bytes from the live leaf.  So the key bytes at
 * @key_offset must be present before the node is inserted, and must not
 * change while the node is in the trie.  This is the same stability
 * requirement cds_ft_group_attr_set_key_len_offset states for the length.
 *
 * When not set (or on an EAGER / non-skip-compressed group) the
 * inequality lookups rebuild the key from the trie structure instead.
 * The result is the same, without the leaf-copy fast path.  Key length is
 * taken from the group's fixed key_len (or the leaf's trie depth for
 * variable-length keys), so no separate length offset is required.
 *
 * key_offset may be negative.  So a key stored before the node in the
 * embedding struct is supported, as for cds_ft_speculative_lookup_key.
 * Pass the difference of the two offsetof values.  The library adds it as
 * a signed value.
 *
 * Returns CDS_FT_STATUS_OK on success,
 * CDS_FT_STATUS_INVALID_ARGUMENT_ERROR for a NULL @attr.
 */
enum cds_ft_status cds_ft_group_attr_set_speculative_key_offset(
		struct cds_ft_group_attr *attr,
		size_t key_offset);

/*
 * cds_ft_group_attr_set_key_len_offset - Declare where the caller's leaf stores
 *   its key length, generalizing the ordered cell list to variable-length keys.
 *
 * @offset: byte offset from the (struct cds_ft_node *) stored in the trie to a
 *   size_t in the caller's leaf holding that entry's key length.  @offset may
 *   be negative, as for cds_ft_group_attr_set_speculative_key_offset.
 *
 * Optional, and only meaningful together with
 * cds_ft_group_attr_set_ordered_list on a VARIABLE-length-key group: it
 * lets cds_ft_next / cds_ft_prev obtain the result key length directly from
 * the leaf.  Unused for fixed-length groups (the length is the group's
 * fixed key_len).  The caller must store the length as a size_t at @offset
 * before insertion and not change it while the node is in the trie.
 *
 * The library refuses a stored length above the group's maximum key length.
 * An operation which needs the key of that node then returns
 * CDS_FT_STATUS_INVALID_ARGUMENT_ERROR.  To remove that node, look it up
 * by its key with cds_ft_iter_set_key() and cds_ft_lookup().  Then pass it
 * to cds_ft_remove().  The library does not detect any other wrong length.
 *
 * Returns CDS_FT_STATUS_OK on success,
 * CDS_FT_STATUS_INVALID_ARGUMENT_ERROR for a NULL @attr.
 */
enum cds_ft_status cds_ft_group_attr_set_key_len_offset(
		struct cds_ft_group_attr *attr,
		size_t offset);

/*
 * cds_ft_group_attr_set_ordered_list - Enable (@ordered_list true) or disable
 *   (@ordered_list false) the library-owned ordered sibling list.  Enabled is
 *   the DEFAULT in a library built with FEATURE_FT_ORD_CELL (the default build).
 *
 * When ENABLED, the library maintains the distinct keys in key order to
 * accelerate cds_ft_next / cds_ft_prev and cds_ft_for_each*_batched.  This is
 * entirely library-internal: struct cds_ft_node is unchanged and the
 * application declares no offset and stores no ordering fields.  No
 * application-leaf order storage is ever needed.
 *
 * Forming the iteration result key does require a key source, one of:
 * - cds_ft_group_attr_set_speculative_key_offset, plus
 *   cds_ft_group_attr_set_key_len_offset for a variable-length-key group;
 * - an identity-mapped group, where the key is recovered from the trie
 *   structure.
 *
 * DISABLED is for a write-heavy group that rarely iterates in key order.
 * The group then mutates faster.  An insert or a remove does not link or
 * unlink the key in the list, so it does not lock the keys next to it.  A
 * key uses as much memory as with the list on.  Ordered iteration
 * (cds_ft_next / cds_ft_prev / cds_ft_for_each_rcu), the first/last,
 * relational and rank lookups, and rekey still work.  They walk the trie
 * structure instead of the list, so a step costs more.
 * cds_ft_node_get_key works as with the list on.  One thing is refused:
 * cds_ft_cell_next_batch and cds_ft_cell_prev_batch return
 * CDS_FT_STATUS_NOT_SUPPORTED, so cds_ft_for_each_batched_rcu and its
 * reverse iterate nothing.
 *
 * On by default, so passing true is normally redundant (it re-affirms the
 * default).  Returns CDS_FT_STATUS_OK on success,
 * CDS_FT_STATUS_INVALID_ARGUMENT_ERROR for a NULL @attr.
 */
enum cds_ft_status cds_ft_group_attr_set_ordered_list(
		struct cds_ft_group_attr *attr, bool ordered_list);

/*
 * cds_ft_group_attr_set_rekey - Opt this group's tries into in-trie MOVE (rekey).
 * @attr: Group attributes.
 * @rekey: true to allow cds_ft_rekey_graft() / cds_ft_rekey_merge() on tries
 *         created from this group.
 *
 * DEFAULT: false.  Without this opt-in the rekey entry points answer
 * CDS_FT_STATUS_NOT_SUPPORTED and leave the trie unchanged.
 *
 * Why it is opt-in rather than always available:
 *
 *  - A trie that can host a move must carry the COHERENT lookup path.
 *    While a move is in flight, a lookup on that path checks if a rekey
 *    of the trie committed during its descent.  If one did, the lookup
 *    starts over.  An insert or a remove does not make this check fail.
 *    The lookup takes no lock and waits for nobody.  These lookups take
 *    that path:
 *    - the exact lookups (cds_ft_eager_lookup_key, cds_ft_lookup);
 *    - the partial lookups (cds_ft_lookup_partial_key,
 *      cds_ft_lookup_partial);
 *    - the longest-match lookups (cds_ft_lookup_longest_match_key,
 *      cds_ft_lookup_longest_match);
 *    - the candidate lookups (cds_ft_lookup_candidate_key, and through it
 *      cds_ft_speculative_lookup_key);
 *    - the range lookups (cds_ft_lookup_le, _ge, _lt, _gt), cds_ft_next
 *      and cds_ft_prev;
 *    - cds_ft_lookup_first and cds_ft_lookup_last.
 *    A trie that will never rekey should not carry this path.
 *    cds_ft_node_get_key and cds_ft_cell_get_key check the move count too,
 *    when they read the key from the trie structure.  They do so in every
 *    group, also without this opt-in.
 *    The batch scans do not take this path: cds_ft_cell_next_batch,
 *    cds_ft_cell_prev_batch, cds_ft_for_each_batched_rcu and
 *    cds_ft_for_each_reverse_batched_rcu.  A batch scan can skip keys
 *    while a move runs: see cds_ft_cell_next_batch.
 *
 *  - Under CDS_FT_WRITER_EXTERNAL_SYNC the move gate's grace period would be
 *    taken while YOUR writer exclusion is held.  The library can neither
 *    drop that lock nor place itself outside it.  Opting in on such a group
 *    therefore selects a different reader discipline.  Readers run the
 *    coherent path UNCONDITIONALLY.  This removes the mode
 *    transition, and with it the grace period.  The readers pay for it all
 *    the time, also while no rekey runs:
 *    - each lookup reads the move count twice.  It is on its own cache
 *      line, which each rekey writes;
 *    - cds_ft_next and cds_ft_prev descend from the root at each step.  They
 *      do not follow the ordered list;
 *    - cds_ft_lookup_first and cds_ft_lookup_last descend too.
 *
 *  - A move which commits during cds_ft_lookup_nth / _last,
 *    cds_ft_iter_skip_forward / _reverse or cds_ft_count_keys / _prefix could
 *    make the call count keys twice or not at all.  The library detects
 *    this, and the call starts over.  It takes no lock and waits for no
 *    writer.  But it starts over for each rekey of the trie which commits
 *    during it, wherever the moved keys are.  The lookups above do the same.
 *    One call does not start over: cds_ft_count_keys with the root split
 *    counter (cds_ft_group_attr_set_rank_root_split).
 *
 *  - After 3 failed tries by default, these calls take a hold (see
 *    cds_ft_rekey_hold).  New rekeys then wait until the call returns, so
 *    rekeys cannot keep it from ending.
 *    cds_ft_group_attr_set_rekey_hold_tries changes the number of tries.
 *    Without rank stats, these calls visit one by one the keys which they
 *    count.  They then take longer.  So more rekeys can commit during a call,
 *    and new rekeys wait longer for its hold.
 *
 * A move also requires an EAGER trie: it re-parents leaves without rewriting an
 * application-stored speculative key.  On a group that opted in, a
 * speculative trie refuses the move with CDS_FT_STATUS_INVALID_ARGUMENT_ERROR.
 * Without the opt-in, NOT_SUPPORTED comes first.
 *
 * Returns CDS_FT_STATUS_OK, or CDS_FT_STATUS_INVALID_ARGUMENT_ERROR if @attr is
 * NULL.
 */
enum cds_ft_status cds_ft_group_attr_set_rekey(
		struct cds_ft_group_attr *attr, bool rekey);

/*
 * cds_ft_group_attr_set_rekey_hold_tries - Set the number of failed tries after
 *                                          which a call takes a hold.
 * @attr: Fractal Trie group attributes.
 * @nr_tries: The number of failed tries, at least 1.  The default is 3.
 *
 * This is for these calls:
 * - the rank queries (cds_ft_lookup_nth, cds_ft_lookup_nth_last,
 *   cds_ft_iter_skip_forward, cds_ft_iter_skip_reverse, cds_ft_count_keys and
 *   cds_ft_count_keys_prefix);
 * - the lookups listed at cds_ft_group_attr_set_rekey;
 * - cds_ft_node_get_key and cds_ft_cell_get_key.
 * While a rekey of the trie runs, such a call works in tries.  A try fails if a
 * rekey commits during it, and the call then starts over.  Another writer can
 * also make a try fail.
 *
 * After @nr_tries failed tries, the call takes a hold (cds_ft_rekey_hold).  It
 * releases the hold before it returns.  Rekeys can then make at most 8 more
 * tries fail.  A small number makes rekeys wait more often.  A large one lets a
 * call start over more often.
 *
 * Returns CDS_FT_STATUS_OK, or CDS_FT_STATUS_INVALID_ARGUMENT_ERROR if @attr is
 * NULL or @nr_tries is 0.
 */
enum cds_ft_status cds_ft_group_attr_set_rekey_hold_tries(
		struct cds_ft_group_attr *attr, unsigned int nr_tries);

/*
 * cds_ft_group_attr_set_rank_stats - Enable (@rank_stats true) or disable
 *   (@rank_stats false) maintenance of the per-node order-statistics key
 *   counts.  DISABLED is the default.
 *
 * The order-statistics counts (a per-node subtree total of distinct keys) back
 * the rank / select / count queries:
 *   - cds_ft_count_keys / cds_ft_count_keys_prefix
 *   - cds_ft_lookup_nth / cds_ft_lookup_nth_last
 *   - cds_ft_iter_skip_forward / cds_ft_iter_skip_reverse
 *
 * When ENABLED, every mutation propagates the count along the path to the
 * root.  So the queries above read a maintained aggregate:
 *   - cds_ft_count_keys is O(1), or O(possible CPUs) with the root split
 *     counter (cds_ft_group_attr_set_rank_root_split);
 *   - cds_ft_count_keys_prefix is O(prefix_len);
 *   - the select / skip queries are O(depth).
 * This costs a root-ward count propagation on every insert / remove.
 *
 * Every count-changing mutation updates the root count.  So these writers
 * serialize on the root.  Rank stats work with every writer sync:
 *   - a CDS_FT_WRITER_LOCK_FINE writer locks each node whose count it
 *     changes, up to the root.  It holds these locks from their take to
 *     the end of its commit, not for its whole op.
 *   - a CDS_FT_WRITER_LOCK_COARSE writer holds the FT-wide lock for its
 *     whole op.
 * A group with an uncounted depth, or with the dynamic mode, keeps no root
 * count (cds_ft_group_attr_set_rank_uncounted_depth,
 * cds_ft_group_attr_set_rank_dynamic).  Its writers do not meet at the
 * root, and its count queries are slower.  A group with the root split
 * counter keeps no root count either
 * (cds_ft_group_attr_set_rank_root_split).  Its cds_ft_count_keys sums
 * per-CPU counters instead.
 *
 * When DISABLED (the default), the library maintains no count.  Those
 * queries stay correct but fall back to enumeration / iteration:
 *   - cds_ft_count_keys and cds_ft_count_keys_prefix enumerate the
 *     (sub)tree in O(size);
 *   - cds_ft_lookup_nth / _last and cds_ft_iter_skip_forward / _reverse
 *     iterate n steps via cds_ft_next / cds_ft_prev.
 * With the ordered list off as well, each iteration step is itself an
 * O(depth) structural traversal.  So select / skip become O(n.depth): the
 * two flags interact for that cost class.
 *
 * Off by default, so passing false is normally redundant.  Returns
 * CDS_FT_STATUS_OK on success, CDS_FT_STATUS_INVALID_ARGUMENT_ERROR for a NULL
 * @attr.
 */
enum cds_ft_status cds_ft_group_attr_set_rank_stats(
		struct cds_ft_group_attr *attr, bool rank_stats);

/*
 * cds_ft_group_attr_set_rank_uncounted_depth - Keep writers of a
 *   rank-stats group off the root count, by not counting the top @depth
 *   key bytes.
 * @attr: Fractal Trie group attributes.
 * @depth: The uncounted depth L, in key bytes.  0 (the default) turns the
 *   feature off.
 *
 * Only matters when order statistics are on
 * (cds_ft_group_attr_set_rank_stats).  It is ignored otherwise.
 *
 * The start depth of a node is the number of key bytes consumed above it.
 * With @depth = L > 0, a node whose start depth is below L keeps no count.
 * The root is always such a node.  Every other node keeps an exact count.
 * A writer updates the count of each counted node between its change and
 * depth L.  It takes the lock of each of these nodes, and updates their
 * counts atomically with the structure.  Writers then no longer meet on
 * the root count.
 *
 * Choosing L.  Writers still meet on the counted nodes just below depth L.
 * A larger L spreads them over more nodes, and shortens the chain of locks
 * each writer takes.  It also makes the count queries slower.  Where
 * writers meet depends on the keys.  So choose L by measuring with the
 * application's own keys.
 *
 * Read-side cost.  These queries compute the count of an uncounted node
 * by adding the counts of its children:
 *   - cds_ft_count_keys and cds_ft_count_keys_prefix;
 *   - cds_ft_lookup_nth and cds_ft_lookup_nth_last;
 *   - cds_ft_iter_skip_forward and cds_ft_iter_skip_reverse.
 * So cds_ft_count_keys reads one count per counted node whose parent is
 * uncounted, instead of the root count.  One benchmark ran on one NUMA
 * node, with 65536 4-byte keys which share their first 2 bytes.
 * Compared with L = 0:
 *   - at L = 1, cds_ft_count_keys was about 5 times slower, and
 *     cds_ft_lookup_nth about 1.3 times slower;
 *   - at L = 3, cds_ft_count_keys was about 400 times slower, and
 *     cds_ft_lookup_nth about 3 times slower.
 * Writers ran as fast at L = 1 as at L = 3, and as fast as without order
 * statistics.  Point lookups and cds_ft_next / cds_ft_prev are unaffected.
 * With the root split counter (cds_ft_group_attr_set_rank_root_split),
 * cds_ft_count_keys does not pay this cost.  The other queries above
 * still do.
 *
 * Under concurrent writers, the sum of the children's counts is not
 * atomic.  For example, a key is removed from a child already read.  Then
 * another key is inserted in a child not yet read.  The sum counts both
 * keys, so it is above the key count at every instant.  The results of
 * these queries are then approximate.  They are exact when no writer runs.
 *
 * Bulk ops move subtrees to another depth.  cds_ft_graft,
 * cds_ft_graft_swap, cds_ft_detach, cds_ft_merge, cds_ft_merge_at,
 * cds_ft_rekey_graft and cds_ft_rekey_merge decide again whether each
 * node they move keeps a count, at a cost given in their comments.
 *
 * Returns CDS_FT_STATUS_OK, or CDS_FT_STATUS_INVALID_ARGUMENT_ERROR for a
 * NULL @attr or a @depth above 256 (the longest key).  With order
 * statistics on, cds_ft_group_create also returns
 * CDS_FT_STATUS_INVALID_ARGUMENT_ERROR when @depth is not below the
 * group's key length: every node would then be uncounted.  For
 * variable-length keys, the bound is the maximum key length.
 */
enum cds_ft_status cds_ft_group_attr_set_rank_uncounted_depth(
		struct cds_ft_group_attr *attr, unsigned int depth);

/*
 * cds_ft_group_attr_set_rank_dynamic - Let writers choose the uncounted
 *                                      nodes at run time.
 * @attr: Fractal Trie group attributes.
 * @dynamic: true to turn the dynamic mode on.
 *
 * It applies only with order statistics on
 * (cds_ft_group_attr_set_rank_stats).  Each node then stores whether it
 * keeps its count.  A writer notes each time it fails to take the lock
 * of a counted node because another writer holds it.  When this happens
 * often enough on one node, the writer makes a node uncounted.  That is
 * the refused node when it is the root or its parent is uncounted.
 * Otherwise it is the highest counted ancestor of the refused node.  So
 * the uncounted nodes stay the top of the trie.  The rank queries sum the
 * children of an uncounted node, as with
 * cds_ft_group_attr_set_rank_uncounted_depth.
 *
 * The uncounted depth, when set, gives the initial uncounted nodes.  A node
 * at a start depth below it is uncounted.  A bulk op which moves a node
 * to another start depth decides its state again.
 * Without it, a new trie has no uncounted node, not even the root.  With
 * the root split counter (cds_ft_group_attr_set_rank_root_split), the
 * root is always uncounted, and writers never make it counted.
 *
 * As with an uncounted depth, the bulk ops are supported.
 * The results of the rank queries are approximate while writers run, and
 * exact when none runs.
 *
 * Only FINE writers (CDS_FT_WRITER_LOCK_FINE) make nodes uncounted at
 * run time.  With CDS_FT_WRITER_LOCK_COARSE or
 * CDS_FT_WRITER_EXTERNAL_SYNC, writers take no node lock, so no lock is
 * ever refused.  The uncounted nodes are then only those at a start
 * depth below the uncounted depth, and the root when the root split
 * counter is on.  Writers still check each uncounted node they stop
 * at, which costs a little.
 *
 * Returns CDS_FT_STATUS_OK, or CDS_FT_STATUS_INVALID_ARGUMENT_ERROR for a
 * NULL @attr.
 */
enum cds_ft_status cds_ft_group_attr_set_rank_dynamic(
		struct cds_ft_group_attr *attr, bool dynamic);

/*
 * cds_ft_group_attr_set_rank_root_split - Keep the trie's key count
 *                                         in per-CPU counters.
 * @attr: Fractal Trie group attributes.
 * @root_split: true to turn the root split counter on.
 *
 * With order statistics, the root normally keeps the count of the
 * whole trie.  Every insert or remove which changes the number of keys
 * updates it, so writers contend on the root.  With the root split
 * counter on, the root keeps no count, and is never made counted.
 * Each writer adds its change of the key count to a counter of its
 * current CPU instead, just after the change is visible.  An insert of
 * a new key adds 1.  A remove of the last cds_ft_node of a key adds -1.
 * An insert of a duplicate, a replace, or a remove of one duplicate
 * adds nothing.  Each trie of the group allocates one counter per
 * possible CPU, each on a cache line of its own.
 *
 * cds_ft_count_keys adds the counters up.  Its cost grows with the
 * number of possible CPUs, not with the size of the trie.  Its result
 * is exact when no writer runs.  The comment of cds_ft_count_keys says
 * how far off it can be while writers run.
 *
 * cds_ft_lookup_nth, cds_ft_lookup_nth_last and the iterator skips do
 * not use the counters.  They read the root as an uncounted node: they
 * add the counts of its children (see "Read-side cost" at
 * cds_ft_group_attr_set_rank_uncounted_depth).  Without an uncounted
 * depth, they then cost as at an uncounted depth of 1.
 * cds_ft_count_keys_prefix with a non-empty prefix does not use the
 * counters either.
 *
 * The root split counter combines with
 * cds_ft_group_attr_set_rank_uncounted_depth and
 * cds_ft_group_attr_set_rank_dynamic.  It needs order statistics
 * (cds_ft_group_attr_set_rank_stats): the bulk operations read the
 * count they move from the per-node counts.  Without order statistics,
 * cds_ft_group_create returns CDS_FT_STATUS_INVALID_ARGUMENT_ERROR.
 *
 * Returns CDS_FT_STATUS_OK, or CDS_FT_STATUS_INVALID_ARGUMENT_ERROR for
 * a NULL @attr.
 */
enum cds_ft_status cds_ft_group_attr_set_rank_root_split(
		struct cds_ft_group_attr *attr, bool root_split);

/*
 * cds_ft_group_attr_set_rank_reader_promote - Let the rank queries make
 *                                             uncounted nodes counted again.
 * @attr: Fractal Trie group attributes.
 * @reader_promote: true to turn reader participation on.
 *
 * It needs the dynamic rank mode (cds_ft_group_attr_set_rank_dynamic)
 * and FINE writers (CDS_FT_WRITER_LOCK_FINE).  In the dynamic mode,
 * writers make hot nodes uncounted, and make them counted again when a
 * writer finds them cold.  A node whose writes stopped is found by no
 * writer.  It stays uncounted, and each rank query adds up its
 * children.
 *
 * With this option, these calls may make one such node counted again
 * before they return:
 *   - cds_ft_count_keys and cds_ft_count_keys_prefix;
 *   - cds_ft_lookup_nth and cds_ft_lookup_nth_last;
 *   - cds_ft_iter_skip_forward and cds_ft_iter_skip_reverse.
 * They do so only for a node which they had to add up, and whose
 * children are all counted.  A writer finds a node cold when its recent
 * write rate is low.  These calls accept a rate up to twice as high.
 * So a node which still gets a few writes may also be made counted
 * again, and a writer may make it uncounted again later.  The result of
 * the call does not change.
 *
 * Such a call makes at most one attempt, inside the caller's read-side
 * section.  It takes an internal lock of the trie only if that lock is
 * free, with a single atomic operation.  It then takes the locks of the
 * node and of its children, as a writer does.  It stops waiting for a
 * node lock after about 20 us.  Meanwhile, writers of the trie may wait
 * for it, and grace periods are delayed.  It waits for no grace period.
 * The release of the internal lock can also wait.  Another thread may have
 * been preempted while it was joining the queue of that lock.  The release
 * then waits until that thread runs again.  So with this option, these calls
 * are not lock-free.
 * A call which makes no attempt stores nothing.  An attempt which finds
 * the lock busy, or the node already counted, stores at most to that
 * lock.  Without this option (the default), the rank queries store
 * nothing.
 *
 * The calls make no attempt on an exclusive trie, or while a bulk
 * operation runs.  The owner of an exclusive trie can call
 * cds_ft_rank_stats_recount instead.
 *
 * Returns CDS_FT_STATUS_OK, or CDS_FT_STATUS_INVALID_ARGUMENT_ERROR
 * for a NULL @attr.  cds_ft_group_create returns
 * CDS_FT_STATUS_INVALID_ARGUMENT_ERROR when the option is on without
 * the dynamic mode, or with a writer sync other than
 * CDS_FT_WRITER_LOCK_FINE (cds_ft_group_attr_set_writer_sync).  With
 * the other writer syncs, writers take no node lock.  So writers make
 * no node uncounted, and there is nothing to promote.  With
 * CDS_FT_WRITER_EXTERNAL_SYNC, the calls would also write without the
 * application's lock.
 */
enum cds_ft_status cds_ft_group_attr_set_rank_reader_promote(
		struct cds_ft_group_attr *attr, bool reader_promote);

/*
 * cds_ft_group_attr_set_numa_policy - Select the trie group's NUMA
 *                                     placement policy for its internal
 *                                     allocator.
 * @attr: Fractal Trie group attributes.
 * @policy: One of enum cds_ft_numa_policy (DEFAULT, INTERLEAVE, LOCAL).
 *
 * Defaults to CDS_FT_NUMA_DEFAULT when the group attr is freshly
 * created.  The library then honors any explicit per-process NUMA policy,
 * and interleaves its own arenas when none is set.  See the enum doc for
 * the full rationale: first-touch is a performance cliff for a shared,
 * random-access trie.  Applications can force a placement via INTERLEAVE
 * or LOCAL.
 *
 * Selection guide:
 *   - DEFAULT:    honor an explicit process policy (MPOL_BIND / PREFERRED /
 *                 LOCAL set via numactl / set_mempolicy).  Upgrade an
 *                 explicit MPOL_INTERLEAVE to 2 MiB granularity.
 *                 Interleave when no process policy is set.  The good
 *                 default for most callers; never overrides a stated
 *                 process intent.
 *   - INTERLEAVE: 2 MiB-granular round-robin across allowed NUMA nodes.
 *                 Best for multi-reader workloads with readers distributed
 *                 across NUMA nodes.  Single-threaded performance is within
 *                 noise of LOCAL on modern x86 (the L2/L3 prefetcher works
 *                 fine over 2 MiB chunks of contiguous physical memory).
 *                 Enables transparent hugepage collapse by having each
 *                 2 MiB chunk prefer a single node.
 *   - LOCAL:      explicit first-touch (skip mbind).  Forces first-touch
 *                 even when no process policy is set, whereas DEFAULT
 *                 interleaves in that case.  Use when you specifically
 *                 want the trie on the faulting thread's node
 *                 (single-threaded / single-node access).
 *
 * The CDS_FT_NUMA_INTERLEAVE=0 environment variable, if set, forces
 * the library to skip mbind regardless of the group's policy.  This is
 * useful for debugging without recompiling.  Otherwise the group's
 * policy takes effect.
 *
 * No effect on caller-provided external node storage.
 * cds_ft_external_arena_create has no group context.  It applies
 * CDS_FT_NUMA_DEFAULT: it honors an explicit process policy and
 * interleaves otherwise.
 *
 * Returns CDS_FT_STATUS_OK on success,
 * CDS_FT_STATUS_INVALID_ARGUMENT_ERROR for an unknown @policy value.
 */
enum cds_ft_status cds_ft_group_attr_set_numa_policy(
		struct cds_ft_group_attr *attr,
		enum cds_ft_numa_policy policy);

/*
 * cds_ft_group_attr_set_optimize - Select the group's page-size policy.
 *
 * Sets the page-size policy for the group's internal + compressed node
 * arenas (see enum cds_ft_optimize); the default is
 * CDS_FT_OPTIMIZE_THROUGHPUT.  With the default, each group costs
 * 12 to 18 MB resident however small its tries are.  A program which
 * creates many groups should select CDS_FT_OPTIMIZE_RSS.  Returns
 * CDS_FT_STATUS_OK, or CDS_FT_STATUS_INVALID_ARGUMENT_ERROR for an
 * unknown @opt.
 */
enum cds_ft_status cds_ft_group_attr_set_optimize(
		struct cds_ft_group_attr *attr,
		enum cds_ft_optimize opt);

/*
 * The group's structural-writer concurrency strategy (MW lock-escalation
 * model, doc/design/mw-writer-lock-escalation-model.md).  Readers are
 * wait-free under every strategy, with the exceptions listed at the top
 * of this file.  The strategy selects only how concurrent
 * structural WRITERS coordinate.
 *
 * CDS_FT_WRITER_LOCK_COARSE: writers serialize under one FT-wide writer lock
 *   per trie (classic RCU single-writer).  This is the single-writer opt-in.
 * CDS_FT_WRITER_LOCK_FINE (the DEFAULT): writers coordinate through
 *   fine-grained per-node lock-sets.  Writers on disjoint subtrees proceed in
 *   parallel.  Only structural collisions serialize.  There is no FT-wide
 *   writer mutex.  On a trie that also maintains order statistics, every
 *   count-changing writer also locks the root, unless the group has
 *   uncounted nodes (cds_ft_group_attr_set_rank_uncounted_depth or
 *   cds_ft_group_attr_set_rank_dynamic).  These writers serialize there
 *   (see cds_ft_group_attr_set_rank_stats).
 *
 * CDS_FT_WRITER_EXTERNAL_SYNC: the application serializes its own writers.
 *   See the enumerator below.
 *
 * Under every strategy, a cross-trie graft, graft_swap, merge or merge_at
 * needs an EXCLUSIVE source (see those functions).
 *
 * Bulk operations on a CDS_FT_WRITER_LOCK_FINE trie (the mode flip).  The
 * bulk operations are:
 *   - cds_ft_graft and cds_ft_graft_swap;
 *   - cds_ft_merge and cds_ft_merge_at;
 *   - cds_ft_detach;
 *   - cds_ft_rekey_graft and cds_ft_rekey_merge.
 * A bulk operation does not exclude point operations through the per-node
 * lock-sets.  It flips the trie to another mode instead:
 *   1. it publishes a bulk-in-progress state on the trie;
 *   2. it waits one grace period, so that the point operations already in
 *      flight drain;
 *   3. from then on, every writer on that trie takes the FT-wide writer
 *      lock instead of skipping it.
 * So bulk and point writers serialize on one lock while a bulk operation is
 * live.  The caller needs no mutex of its own for that.  The cost is that
 * point operations on that trie run one at a time during a bulk operation.
 *
 * Drain seams.  A bulk operation may wait for more grace periods inside its
 * body.  It drops the FT-wide writer lock across each of them, so a point
 * operation can run there.  A second trie-wide lock serializes bulk
 * operations against each other.  It is held across those grace periods.
 *
 * Every point operation is converted.  These may run concurrently with each
 * other on a FINE trie, including on the same key:
 *   - cds_ft_insert, cds_ft_insert_unique and cds_ft_insert_replace;
 *   - cds_ft_replace;
 *   - cds_ft_remove and cds_ft_remove_all;
 *   - cds_ft_recompute_stats;
 *   - cds_ft_compact and cds_ft_compact_step.
 * Only one compaction pass runs at a time on a trie.  While a pass is in
 * flight, a second cds_ft_compact returns CDS_FT_COMPACT_BUSY, and a
 * second cds_ft_compact_begin returns CDS_FT_STATUS_BUSY_ERROR.
 * Compaction copies a node's key count under the node's lock, which a
 * point writer takes to change that count.  So the copy is exact, also
 * with rank statistics.  cds_ft_recompute_stats writes only the
 * key-length hint (max_used_key_len and max_used_key_len_walked), which
 * compaction neither reads nor writes.  Its walk is an RCU reader, and
 * compaction keeps every key reachable for readers: the old copy of a
 * node or the new one.
 *
 * The transition log and its open design items are in
 * doc/design/mw-to-fine-locking-remainder.md, section "Moved from the
 * public header (2026-11-19)".
 */
enum cds_ft_writer_sync {
	CDS_FT_WRITER_LOCK_COARSE = 1,
	CDS_FT_WRITER_LOCK_FINE = 2,
	/*
	 * Writer synchronization is EXTERNAL to the library: the application
	 * serializes its own writers and the library takes no writer lock.
	 * The name says WHERE the synchronization lives, not what it is.  The
	 * caller is free to meet the contract however it likes:
	 *   - a single mutating thread;
	 *   - its own mutex around every mutating call;
	 *   - a partitioned schedule.
	 * The other two enumerators name the lock THE LIBRARY takes; here
	 * there is none to name.
	 *
	 * Behaves as CDS_FT_WRITER_LOCK_COARSE in every other respect.  Only the
	 * FT-wide writer mutex goes away: this is what "the synchronization is
	 * external" means.
	 *
	 * So the application's exclusion must cover EVERY writer entry of
	 * the trie: the mutating calls, the bulk ops, cds_ft_recompute_stats,
	 * cds_ft_rank_recount_step, cds_ft_compact and each
	 * cds_ft_compact_step.  A bulk op runs no grace period to drain the
	 * point writers here: only the application's exclusion keeps them
	 * out of its body.
	 *
	 * ☠ THIS IS NOT cds_ft_attr_set_exclusive / cds_ft_make_exclusive,
	 * and the distinction is READERS.  An EXCLUSIVE trie is the stronger,
	 * &mut-like promise: no concurrent access of ANY kind.  The library
	 * spends it by skipping reader-visible publication discipline.
	 * Here READERS ARE UNAFFECTED.  Proxies, tags and grace periods all
	 * stay.  Concurrent lookups and iterations remain legal exactly as
	 * under COARSE.  The only promise is about WRITERS.
	 *
	 * ☞ Violating it is undefined behaviour.  A build with
	 * -DFEATURE_FT_EXCL_VALIDATE catches it.  The access validator keeps
	 * its single-OWNER claim for any non-fine trie.  So a second writer
	 * entering concurrently reports "writer conflict -- owner ...,
	 * entering thread ...".  Run the test suite that way at least once:
	 * test_external_sync_* in tests/unit/test_urcu_ft_unit.c is that run.
	 */
	CDS_FT_WRITER_EXTERNAL_SYNC = 3,
};

/*
 * cds_ft_group_attr_set_writer_sync - Select the group's writer
 *   synchronization strategy (enum cds_ft_writer_sync).  The default is
 *   CDS_FT_WRITER_LOCK_FINE.  Returns CDS_FT_STATUS_OK, or
 *   CDS_FT_STATUS_INVALID_ARGUMENT_ERROR for an unknown @sync.
 *
 * Every strategy can be combined with order statistics
 * (cds_ft_group_attr_set_rank_stats).  Under CDS_FT_WRITER_LOCK_FINE, a
 * writer locks each node whose count it changes.
 *
 * Real-time writers.  A writer can wait on two fair mutexes of the
 * trie.  Both are in bounded-wait mode (<urcu/fair-mutex.h>):
 *   - the writer mutex: every writer takes it under
 *     CDS_FT_WRITER_LOCK_COARSE, and some operations take it under
 *     CDS_FT_WRITER_LOCK_FINE;
 *   - the escalation lane.  Under CDS_FT_WRITER_LOCK_FINE, a writer
 *     waits there when its attempts keep failing on conflicts with
 *     other writers.  At times, every writer of the trie waits there.
 * A waiting writer gets its turn within a time bound, so it does not
 * starve.  The bound holds only while the threads which use the mutex
 * get a CPU.  A real-time (SCHED_FIFO or SCHED_RR) writer can keep
 * another writer off its CPU.  Then a writer's wait has no bound.  So
 * run the writers of a trie as SCHED_OTHER threads, or run each
 * real-time writer on CPUs which no other writer of the trie uses.
 * Under CDS_FT_WRITER_EXTERNAL_SYNC, the application serializes the
 * writers, so a writer waits only on the application's own exclusion.
 */
enum cds_ft_status cds_ft_group_attr_set_writer_sync(
		struct cds_ft_group_attr *attr,
		enum cds_ft_writer_sync sync);

/*
 * cds_ft_group_writer_sync - Get the writer synchronization strategy
 *   a group runs with.
 * @group: The Fractal Trie group.
 *
 * Return the writer synchronization strategy the group runs with.  It is
 * the one requested with cds_ft_group_attr_set_writer_sync, or
 * CDS_FT_WRITER_LOCK_FINE when none was requested.  It does not change
 * during the life of the group.
 */
enum cds_ft_writer_sync cds_ft_group_writer_sync(
		const struct cds_ft_group *group);

/*
 * cds_ft_attr_create - Create a per-instance Fractal Trie attribute
 *                      structure.
 * @result: Attribute output. Set to the newly created attribute
 *          structure on success, or NULL on error.
 *
 * Returns CDS_FT_STATUS_OK on success, or a negative cds_ft_status
 * on error.
 */
enum cds_ft_status cds_ft_attr_create(struct cds_ft_attr **result);

/*
 * cds_ft_attr_destroy - Destroy a per-instance Fractal Trie attribute
 *                       structure.
 * @attr: Fractal Trie attributes.
 */
void cds_ft_attr_destroy(struct cds_ft_attr *attr);

/*
 * cds_ft_attr_set_exclusive - Set the exclusive access discipline
 *                             attribute.
 * @attr: Fractal Trie attributes.
 * @exclusive: true if the trie will be accessed under exclusive
 *             discipline (single-threaded or mutex-protected, no
 *             concurrent RCU readers); false if concurrent RCU
 *             readers are permitted.
 *
 * Default: false (concurrent RCU readers permitted).
 *
 * Returns CDS_FT_STATUS_OK on success.
 */
enum cds_ft_status cds_ft_attr_set_exclusive(struct cds_ft_attr *attr,
		bool exclusive);

/*
 * cds_ft_attr_set_speculative_keys - Per-trie opt-out of speculative leaf keys.
 * @attr: Fractal Trie attributes.
 * @enabled: true (default) -- this trie uses the group's speculative
 *           result-key capture
 *           (cds_ft_group_attr_set_speculative_key_offset).  It reads each
 *           matched leaf's stored key field on lookup.
 *           false -- this trie behaves as if the group had NO speculative
 *           key offset.  Every lookup reconstructs the result key from the
 *           trie structure (the EAGER path) and NEVER reads the stored leaf
 *           key.
 *
 * Has no effect on a group that was not configured with a speculative key
 * offset (such a group is always EAGER).
 *
 * Use false for a trie whose leaves' stored keys do not match their positions:
 *   - a STAGING source built for a non-root graft.  Its leaves are stamped
 *     with their FUTURE destination key (dst prefix + suffix) rather than
 *     their current staging position;
 *   - the DESTINATION of a graft_swap or a re-keying merge_at that you do not
 *     speculative-look-up;
 *   - (the result of a non-root cds_ft_detach is created this way
 *     automatically, since the detach strips the key prefix).
 *
 * The library only ever READS the speculative key field.  It cannot rewrite
 * the field across a re-keying move, because it owns neither the field's
 * layout nor its capacity.  So the caller must maintain "stored key ==
 * position" across such moves.  With this attribute, a trie within a
 * speculative group opts out of that responsibility by foregoing the
 * speculative read.
 *
 * Default: true (inherit the group).  Returns CDS_FT_STATUS_OK, or
 * CDS_FT_STATUS_INVALID_ARGUMENT_ERROR if @attr is NULL.
 */
enum cds_ft_status cds_ft_attr_set_speculative_keys(struct cds_ft_attr *attr,
		bool enabled);

/*
 * In-trie rekey (cds_ft_rekey_graft / cds_ft_rekey_merge) has no per-trie
 * attribute.  It is a group opt-in: see cds_ft_group_attr_set_rekey().  The
 * default is off.  Without the opt-in, the rekey functions return
 * CDS_FT_STATUS_NOT_SUPPORTED and leave the trie unchanged.
 *
 * A rekey can block on a grace period.  Do not call it from within an RCU
 * read-side critical section.  The cost to readers is described at
 * cds_ft_group_attr_set_rekey().
 */

/*
 * cds_ft_make_exclusive - Transition a Fractal Trie to exclusive
 *                         access discipline.
 * @ft: The Fractal Trie.
 *
 * Blocks until in-flight RCU readers have drained (one grace period),
 * then marks the trie as exclusive.  The trie can then be the source of
 * a cross-trie graft, graft_swap, merge or merge_at.  Those return
 * CDS_FT_STATUS_BUSY_ERROR for a shared source.
 *
 * The caller asserts that no new RCU reader enters the trie from the
 * start of this call, until a matching cds_ft_make_shared() call, if
 * any.  The grace period of this call then drains every reader of the
 * trie.  A reader which entered during the call might not be drained:
 * it could still run beside the exclusive owner.  Examples:
 * single-threaded access, or mutex-protected access without RCU readers.
 *
 * Do not call it from within an RCU read-side critical section.  With
 * most flavors, its grace period would wait for the caller's own
 * section.  With the QSBR flavor, the grace period takes the caller
 * offline instead, so the call ends the caller's section.  A debug
 * build asserts this rule, except with QSBR, whose read-side sections
 * leave no trace the library can see.
 *
 * Do not call it while a cds_ft_recompute_stats() call runs on the trie:
 * that call keeps reading the trie after this one returns.
 *
 * A compaction pass of the trie (cds_ft_compact_begin to
 * cds_ft_compact_end) may stay open across this call.  On an exclusive
 * trie, a compaction step takes no node locks.  So a step is an update
 * like any other: no other thread may use the trie while it runs.  This
 * holds for the steps of a cds_ft_compact call too.  An open pass does
 * not stop the trie from being the source of a bulk operation.  But do
 * not step the pass while that operation runs.  Neither takes a lock on
 * the trie, so the step would move and free nodes which the operation is
 * moving.
 *
 * No-op if the trie is already exclusive.
 */
void cds_ft_make_exclusive(struct cds_ft *ft);

/*
 * cds_ft_make_shared - Transition a Fractal Trie to SHARED access
 *                          discipline -- the inverse of
 *                          cds_ft_make_exclusive.
 * @ft: The Fractal Trie.
 *
 * Marks the trie as permitting concurrent RCU readers.  Cheap:
 * does not block.  Typically called before publishing the trie
 * handle to reader threads.
 *
 * After this call, the trie cannot be the source of a cross-trie graft,
 * graft_swap, merge or merge_at.  Those return CDS_FT_STATUS_BUSY_ERROR
 * for a shared source.
 */
void cds_ft_make_shared(struct cds_ft *ft);

/*
 * cds_ft_is_exclusive - Query the access discipline of a Fractal Trie.
 * @ft: The Fractal Trie.
 *
 * Returns true if the trie is currently in exclusive discipline,
 * false if concurrent RCU readers are permitted.
 */
bool cds_ft_is_exclusive(const struct cds_ft *ft);

/*
 * cds_ft_excl_validate_enabled - Query whether the optional
 *                                access-discipline validator is
 *                                compiled into the library.
 *
 * Returns true if the library was built with -DFEATURE_FT_EXCL_VALIDATE.
 * The validator then detects two kinds of conflict at the public API
 * boundary:
 *   - writer/writer conflicts (any mode);
 *   - writer/reader conflicts (exclusive mode).
 * A detected conflict abort()s the process with a violation report.
 *
 * Returns false if the validator is compiled out (the default); the
 * validator helpers are then no-ops.
 *
 * Primarily intended for tests: a negative test that deliberately
 * violates the contract can query this accessor and SKIP itself when
 * the validator is absent.
 */
bool cds_ft_excl_validate_enabled(void);

/*
 * cds_ft_merge_enabled - Query whether the merge subsystem is compiled in.
 *
 * The merge family can be compiled out with -DNO_FEATURE_FT_MERGE.  The
 * family is cds_ft_merge, cds_ft_merge_at, cds_ft_rekey_merge and the
 * graft paths that reuse them.  Compiling it out drops ~20 KiB of .text
 * for a deployment that never merges.  Those entries then return
 * CDS_FT_STATUS_NOT_SUPPORTED.  ☞ cds_ft_rekey_GRAFT is NOT in that
 * family and stays available on such a build: an empty destination is a
 * graft, not a union.
 *
 * Returns false in such a build, true otherwise.
 *
 * Primarily intended for tests, for the same reason
 * cds_ft_excl_validate_enabled exists.  A test that exercises merge
 * directly can query this and SKIP itself rather than fail.  The
 * merge-less configuration can then be tested at all, instead of being
 * build-only.
 */
bool cds_ft_merge_enabled(void);

/*
 * cds_ft_verify_at_mutation_enabled - Query whether the optional
 *                                     verify-at-mutation feature is
 *                                     compiled into the library.
 *
 * Returns true if the library was built with
 * -DFEATURE_FT_VERIFY_AT_MUTATION.  The writer scope-exit hook then
 * samples cds_ft_verify at a per-trie tunable period (see
 * cds_ft_verify_at_mutation_period_set).  Returns false if the
 * feature is compiled out (the default).  The period setter / getter
 * then return CDS_FT_STATUS_NOT_SUPPORTED.
 *
 * Use as a build-time gate from tests.  A negative test that relies
 * on the verify cadence can then SKIP itself rather than silently
 * pass on a non-VAM build.
 */
bool cds_ft_verify_at_mutation_enabled(void);

/*
 * cds_ft_verify_at_mutation_period_set - Set the verify-at-mutation
 *                                        sampling period for @ft.
 *
 * When the library is built with -DFEATURE_FT_VERIFY_AT_MUTATION,
 * cds_ft_verify is run automatically once every @period mutations:
 *
 *   period == 0 : disable the verify walk on this trie;
 *   period == 1 : verify every mutation (the historical
 *                 -DFEATURE_FT_VERIFY_AT_MUTATION cadence; this is
 *                 the default at cds_ft_create() time);
 *   period >  1 : verify every @period mutations -- useful on large
 *                 tries where O(N) per mutation is impractical.
 *
 * Setting a new period resets the cadence, so the next verify lands
 * @period mutations from now.
 *
 * Returns CDS_FT_STATUS_OK on success, or
 * CDS_FT_STATUS_NOT_SUPPORTED when the library was built without
 * FEATURE_FT_VERIFY_AT_MUTATION.  The call reports the mismatch
 * loudly, so that a test that relies on the verify cadence cannot
 * accidentally run with verify-at-mutation compiled out.  Use
 * cds_ft_verify_at_mutation_enabled() to gate the call.
 *
 * Write-side only (mutex-held); not safe to call concurrently with
 * writers on the same trie.
 */
enum cds_ft_status cds_ft_verify_at_mutation_period_set(struct cds_ft *ft,
		unsigned long period);

/*
 * cds_ft_verify_at_mutation_period_get - Read the verify-at-mutation
 *                                        sampling period for @ft
 *                                        into *@period.
 *
 * Returns CDS_FT_STATUS_OK on success, or
 * CDS_FT_STATUS_NOT_SUPPORTED when the library was built without
 * FEATURE_FT_VERIFY_AT_MUTATION -- distinguishing build-disabled
 * from a runtime period == 0.
 */
enum cds_ft_status cds_ft_verify_at_mutation_period_get(
		const struct cds_ft *ft, unsigned long *period);

/*
 * Iterator management
 *
 * It is recommended that the user keeps a per-thread pool of
 * iterators in a TLS variable to minimize memory allocation.
 */

/*
 * cds_ft_iter_create - Allocate and initialize an iterator.
 * @ft: The Fractal Trie this iterator is bound to.
 * @result_iter: Iterator output. Set to the newly created iterator
 *               on success, or NULL on error.
 *
 * The iterator lifetime is bound to the Trie. The Trie must not be
 * destroyed while iterators to that trie exist.
 *
 * Returns CDS_FT_STATUS_OK on success, or a negative cds_ft_status
 * on error.
 */
enum cds_ft_status cds_ft_iter_create(struct cds_ft *ft, struct cds_ft_iter **result_iter);

/*
 * cds_ft_iter_destroy - Free an iterator.
 * @iter: The iterator to free.
 */
void cds_ft_iter_destroy(struct cds_ft_iter *iter);

/*
 * cds_ft_iter_set_cache_mode - Set the iterator's cache mode.
 * @iter: The iterator.
 * @mode: Cache mode to set.
 *
 * Switching from CDS_FT_ITER_CACHED to CDS_FT_ITER_UNCACHED
 * immediately clears any cached position (snapshotting a referenced
 * key first, as cds_ft_iter_bind_key() does). Switching from UNCACHED
 * to CACHED is always safe since there is no stale position.
 *
 * May be called at any point in the iterator's lifetime.
 *
 * Returns CDS_FT_STATUS_OK on success, or a negative cds_ft_status
 * on error.
 */
enum cds_ft_status cds_ft_iter_set_cache_mode(struct cds_ft_iter *iter,
		enum cds_ft_iter_cache_mode mode);

/*
 * cds_ft_iter_get_cache_mode - Get the iterator's cache mode.
 * @iter: The iterator.
 *
 * Returns the current cache mode.
 */
enum cds_ft_iter_cache_mode cds_ft_iter_get_cache_mode(
		const struct cds_ft_iter *iter);

/*
 * cds_ft_iter_get_key - Retrieve the current key from an iterator.
 * @iter: The iterator.
 * @result_key: Output buffer for the key.
 * @result_key_max_len: Size of the @result_key buffer.
 * @result_key_len: Length of the key written (output).
 *
 * Returns CDS_FT_STATUS_OK on success.
 * Returns CDS_FT_STATUS_OVERFLOW_ERROR if the buffer is too small.
 * Returns CDS_FT_STATUS_INVALID_ARGUMENT_ERROR, and sets *@result_key_len
 * to 0, if the key length which the application stored in the leaf is
 * above the group's maximum (cds_ft_group_attr_set_key_len_offset()).
 */
enum cds_ft_status cds_ft_iter_get_key(struct cds_ft_iter *iter,
		uint8_t *result_key, size_t result_key_max_len, size_t *result_key_len);

/*
 * cds_ft_iter_get_prefix - Retrieve the current prefix from an iterator.
 * @iter: The iterator.
 * @result_key: Output buffer for the prefix.
 * @result_key_max_len: Size of the @result_key buffer.
 * @result_key_len: Length of the prefix written (output).
 *
 * Returns CDS_FT_STATUS_OK on success.
 * Returns CDS_FT_STATUS_OVERFLOW_ERROR if the buffer is too small.
 */
enum cds_ft_status cds_ft_iter_get_prefix(struct cds_ft_iter *iter,
		uint8_t *result_key, size_t result_key_max_len, size_t *result_key_len);

/*
 * cds_ft_iter_set_key - Set the key for the next lookup operation.
 * @iter: The iterator.
 * @key: The key to set.
 * @key_len: Key length in bytes.
 *
 * Setting a key always invalidates the iterator's cached position; the
 * next lookup re-descends from the root by the new key.  This is the
 * required mechanism to safely reuse an iterator after the RCU
 * read-side lock was dropped since the last operation.
 *
 * The prefix length (cds_ft_iter_set_prefix_len()) stays, and the scope
 * is then that prefix of the new key.  A key shorter than the prefix
 * length sets the prefix length to 0: the iterator is no longer scoped.
 *
 * Returns CDS_FT_STATUS_OK on success, or a negative cds_ft_status
 * on error.
 */
enum cds_ft_status cds_ft_iter_set_key(struct cds_ft_iter *iter, const uint8_t *key, size_t key_len);

/*
 * cds_ft_iter_set_prefix_len - Set the prefix length for iteration.
 * @iter: The iterator.
 * @prefix_len: Length of the key prefix for scoped traversal.
 *              Must be <= the current key length (set the key first).
 *              Set to 0 to iterate over the entire trie.
 *
 * Returns CDS_FT_STATUS_OK on success.
 * Returns CDS_FT_STATUS_INVALID_ARGUMENT_ERROR if @prefix_len
 * exceeds the current key length.
 */
enum cds_ft_status cds_ft_iter_set_prefix_len(struct cds_ft_iter *iter, size_t prefix_len);

/*
 * cds_ft_iter_reset - Reset an iterator to its initial state.
 * @iter: The iterator.
 *
 * Clears the key, prefix, cached position, status, and result node.
 * The iterator remains bound to its Fractal Trie.
 */
void cds_ft_iter_reset(struct cds_ft_iter *iter);

/*
 * cds_ft_iter_bind_key - Snapshot the current key into the iterator and drop
 *                        the cached position (for cross-critical-section resume).
 * @iter: The iterator.
 *
 * Drops the RCU-protected position cached in the iterator and snapshots its
 * current key into the iterator's own storage.  The next operation is then
 * forced to perform a fresh top-down traversal from that key.  The key and
 * prefix length are preserved.
 *
 * For CDS_FT_ITER_CACHED iterators this must be called if the RCU read-side
 * lock is dropped between operations on the same iterator.  There are two
 * reasons:
 *   - it prevents use-after-free of the cached node;
 *   - after an ordered lookup, the current key may be held as a LIVE
 *     REFERENCE into the matched leaf.  That reference is valid only while
 *     that lock is held.  The ordered lookups are cds_ft_lookup_first /
 *     cds_ft_next / the relational lookups.
 * The second reason applies in a speculative skip-compressed group configured
 * with a leaf-key offset (cds_ft_group_attr_set_speculative_key_offset()) or
 * the library-owned ordered list (cds_ft_group_attr_set_ordered_list()).
 * Bind copies the key out WHILE STILL HOLDING the lock, so the iterator no
 * longer depends on the soon-to-be-reclaimable leaf.
 *
 * CDS_FT_ITER_UNCACHED iterators do not require this call.  After each
 * operation, the cached position is discarded automatically, and any
 * referenced key is snapshotted.
 *
 * After bind the iterator resumes like an uncached one:
 *   - cds_ft_iter_get_key() still returns the bound key;
 *   - the next cds_ft_next() in a fresh critical section re-descends from
 *     the root and yields the bound key's successor.  This is robust even if
 *     the bound key was removed in the meantime.
 * Note that bind also drops the current result: cds_ft_iter_node() returns
 * NULL until that re-descent.  A plain uncached iterator instead keeps the
 * last operation's result node readable until its next operation.
 *
 * Piecewise iteration:
 *
 *   bool resuming = false;
 *   for (;;) {
 *           rcu_read_lock();
 *           if (resuming)
 *                   cds_ft_next(ft, iter);          // successor of the bound key
 *           else
 *                   cds_ft_lookup_first(ft, iter);
 *           while (cds_ft_iter_node(iter)) {
 *                   cds_ft_iter_get_key(iter, ...); // process this key
 *                   if (batch_full)
 *                           break;
 *                   cds_ft_next(ft, iter);
 *           }
 *           if (!cds_ft_iter_node(iter)) {          // reached the end
 *                   rcu_read_unlock();
 *                   break;
 *           }
 *           cds_ft_iter_bind_key(iter);             // snapshot before unlocking
 *           rcu_read_unlock();
 *           resuming = true;
 *           // ... work outside the read-side critical section ...
 *   }
 */
void cds_ft_iter_bind_key(struct cds_ft_iter *iter);

/*
 * cds_ft_iter_copy - Copy an iterator's state.
 * @dst: Destination iterator.
 * @src: Source iterator.
 *
 * Both iterators must be bound to the same Fractal Trie.
 *
 * The copy carries @src's cached position.  When @src's result key is
 * held as a live reference into a leaf, it carries that dependency too.
 * So @dst is valid only while the RCU read-side lock that produced
 * @src's position is held continuously.  Reusing @dst's position then
 * carries the same stale-position hazard as @src's.  To carry @dst across a
 * critical section, cds_ft_iter_bind_key() it (or @src before copying)
 * while the lock is held.
 */
void cds_ft_iter_copy(struct cds_ft_iter *dst, const struct cds_ft_iter *src);

/*
 * cds_ft_iter_status - Return the status of the last operation on an iterator.
 * @iter: The iterator.
 *
 * Returns the cds_ft_status set by the last lookup or iteration
 * step performed on this iterator. Check (ret < 0) to detect errors.
 */
enum cds_ft_status cds_ft_iter_status(const struct cds_ft_iter *iter);

/*
 * cds_ft_iter_node - Return the current node from an iterator.
 * @iter: The iterator.
 *
 * Returns the node found by the last lookup, or NULL if the last
 * lookup found nothing.
 */
struct cds_ft_node *cds_ft_iter_node(const struct cds_ft_iter *iter);

/*
 * Cell batch iteration
 */

/*
 * cds_ft_node_get_key - Materialize a key from a bare external node pointer.
 * @ft: The Fractal Trie @node belongs to.
 * @node: An external node: the head of a duplicate chain (e.g. from a point
 *        lookup, or cds_ft_cell_node()), or any other member of the chain
 *        (e.g. from cds_ft_for_each_duplicate_rcu()).
 * @result_key: Output buffer for the key.
 * @result_key_max_len: Size of the @result_key buffer.
 * @result_key_len: Length of the key written (output).
 *
 * Reconstructs @node's key without an iterator object -- the same key
 * cds_ft_iter_get_key() would return.  Every member of a duplicate chain has
 * the key of the chain's head.  The key comes from an in-leaf key when
 * the group declares a speculative key offset, and for a variable-length
 * group also a key length offset.  Otherwise it comes from the trie
 * structure.  Both sources work with the ordered list off, unlike
 * cds_ft_cell_next_batch().
 *
 * When the key comes from the trie structure, a member's key is read through
 * its head: the function walks the chain back to the head.  So its cost grows
 * with the member's position in the chain.  To get the key of every member of
 * a long chain, get the head's key once rather than each member's.  The walk
 * has no hop limit.  In a debug build (--enable-rcu-debug), a walk which
 * reaches 2^20 hops prints one report on stderr.  The result does not change.
 *
 * RCU CONTRACT: @node is valid only while the RCU read-side lock that
 * produced it is held CONTINUOUSLY.  The same holds for the trie structure
 * its key is read from.  An UNCACHED caller can carry an iterator across a
 * critical section, because the iterator materializes the key into its own
 * storage.  A bare node pointer must NOT outlive its read-side critical
 * section.  This is the within-CS companion to the iterator, for a node from
 * a point lookup.  For a batched ordered scan use the cell batch
 * (cds_ft_cell_get_key()) instead.
 *
 * Returns CDS_FT_STATUS_OK on success.
 * Returns CDS_FT_STATUS_INVALID_ARGUMENT_ERROR if @node is NULL, or if its
 * stored key length is above the group's maximum
 * (cds_ft_group_attr_set_key_len_offset()).
 * Returns CDS_FT_STATUS_OVERFLOW_ERROR if the buffer is too small.
 * Returns CDS_FT_STATUS_NOT_FOUND when the key comes from the trie structure
 * and @node was removed from @ft.
 *
 * OK does not prove that the key is still in @ft.  To know that, look the key
 * up.  There are two cases:
 * - cds_ft_detach() or cds_ft_graft_swap() took @node out of @ft.  They wait
 *   for the readers before they change @node.  So the call returns OK, with the
 *   last key which @node had in @ft.  This holds until the caller leaves its
 *   read-side critical section.
 * - The key comes from the leaf.  The call then does not check if @node was
 *   removed.
 *
 * When the key comes from the trie structure, a rekey which commits during the
 * call makes it start over, as a lookup does (see
 * cds_ft_group_attr_set_rekey).  The call takes no lock and waits for nobody.
 */
enum cds_ft_status cds_ft_node_get_key(const struct cds_ft *ft,
		const struct cds_ft_node *node, uint8_t *result_key,
		size_t result_key_max_len, size_t *result_key_len);

/*
 * cds_ft_cell_next_batch - Iterator-free ordered batched walk, cell handles.
 * @ft: The Fractal Trie.
 * @cursor: Cell to start AT (inclusive); NULL starts at the list minimum.
 * @buf: Output array of up to @cap opaque cell handles, in ascending key order.
 * @cap: Capacity of @buf.
 * @count: Output -- number of cells written to @buf (0 at the end of the walk).
 * @next_cursor: Output -- the cell to pass as @cursor next, or NULL at the end.
 *
 * Walks @ft's ordered cell list without an iterator object.  It emits opaque
 * CELL handles a batch at a time, so the per-call boundary is paid once per
 * @cap cells.  From each handle, recover the node with cds_ft_cell_node()
 * (off the cached cds_ft_cell_node_offset()) and the key with
 * cds_ft_cell_get_key().  Stop when @next_cursor comes back NULL, NOT when
 * *@count is 0.  A NULL cursor is BOTH the start sentinel and the end signal:
 *
 *   const struct cds_ft_cell *cur = NULL;
 *   size_t off = cds_ft_cell_node_offset(), n, i;
 *   do {
 *           if (cds_ft_cell_next_batch(ft, cur, buf, N, &n, &cur) != CDS_FT_STATUS_OK)
 *                   break;       // list off: use cds_ft_for_each_rcu() instead
 *           for (i = 0; i < n; i++) {
 *                   struct cds_ft_node *node = cds_ft_cell_node(buf[i], off);
 *                   cds_ft_cell_get_key(ft, buf[i], k, sizeof k, &kl);
 *           }
 *   } while (cur);
 *
 * ORDERED-LIST ONLY: a list-off trie (cds_ft_group_attr_set_ordered_list(attr,
 * false)) has no cell list.  The call then returns
 * CDS_FT_STATUS_NOT_SUPPORTED (*@count = 0, *@next_cursor = NULL).  Use
 * cds_ft_next()/cds_ft_for_each_rcu() (a stateful iterator) there.  Query the
 * mode up front with cds_ft_group_ordered_list().
 *
 * RCU CONTRACT: @cursor and every returned cell are valid only while the RCU
 * read-side lock that produced @cursor is held CONTINUOUSLY.  A cell handle
 * (and any node/key derived from it) must not outlive its critical section.
 * For a resumable scan that spans grace periods, use the iterator.
 *
 * MOVES: the walk does not check for a move (cds_ft_rekey_graft,
 * cds_ft_rekey_merge).  A move rewrites in place the links of the cells
 * it moves.  Moves exist only on a group which allows rekey
 * (cds_ft_group_attr_set_rekey).  There, a walk during a move can see
 * some cells as they were before the move and others as they are after
 * it.  So it can skip a run of keys, also keys which the move does not
 * change.  When a scan must not miss a key during a move, use the
 * iterator.  While a move is in flight, cds_ft_next and cds_ft_prev find
 * the next key as the range lookups do, with a descent from the root.
 *
 * Returns CDS_FT_STATUS_OK (batch in @buf/@count, possibly 0 at the end), or
 * CDS_FT_STATUS_NOT_SUPPORTED on a list-off trie.
 */
enum cds_ft_status cds_ft_cell_next_batch(struct cds_ft *ft,
		const struct cds_ft_cell *cursor, const struct cds_ft_cell **buf,
		size_t cap, size_t *count, const struct cds_ft_cell **next_cursor);

/*
 * cds_ft_cell_prev_batch - Reverse (descending-key-order) cds_ft_cell_next_batch.
 * @cursor NULL starts at the list maximum; otherwise identical, stepping down.
 */
enum cds_ft_status cds_ft_cell_prev_batch(struct cds_ft *ft,
		const struct cds_ft_cell *cursor, const struct cds_ft_cell **buf,
		size_t cap, size_t *count, const struct cds_ft_cell **next_cursor);

/*
 * cds_ft_cell_node_offset - Byte offset of the head-node pointer in a cell.
 *
 * Invariant for the process.  Fetch it once, cache it, and pass it to
 * cds_ft_cell_node() per element with no further library call.  It is a
 * runtime getter rather than a header constant.  This keeps the cell opaque
 * and the offset ABI-stable: a caller that fetches it at runtime keeps
 * working if the layout ever changes.
 */
size_t cds_ft_cell_node_offset(void);

/*
 * Library-internal back-end for the proxy path of cds_ft_cell_node().
 * @cell's node pointer has bit 0 set (CDS_FT_NODE_TXN_PROXY_TAG): it
 * holds the proxy of a commit in flight.  Load the pointer again and
 * return the committed head.  Reach it only through cds_ft_cell_node().
 */
extern struct cds_ft_node *cds_ft_cell_node_resolve(
		const struct cds_ft_cell *cell);

static inline
struct cds_ft_node *_cds_ft_cell_node_rcu(const struct cds_ft_cell *cell,
		void *raw)
{
	if (caa_unlikely((uintptr_t) raw & CDS_FT_NODE_TXN_PROXY_TAG))
		return cds_ft_cell_node_resolve(cell);
	return (struct cds_ft_node *) raw;
}

/*
 * cds_ft_cell_node - Recover the head node from an opaque cell handle, given a
 * cached @node_offset from cds_ft_cell_node_offset().  A MACRO (not an inline) so
 * rcu_dereference resolves in the CALLER's translation unit, where the RCU
 * flavor is included.
 *
 * The cell belongs to its key, not to one head.  Three calls change the
 * head of a key and keep its cell: cds_ft_replace(),
 * cds_ft_insert_replace(), and cds_ft_remove() of a head that has
 * duplicates.  The cell's node pointer moves to the new head in the commit
 * that publishes that head.  So, within one read-side critical section, a
 * cell read after a lookup of its key never names an older head than the
 * lookup found.
 *
 * A cell stops following its key in two cases.  The key leaves the trie,
 * or compaction or a rekey (cds_ft_rekey_graft(), cds_ft_rekey_merge())
 * moves the key to a new cell.  The old cell stays readable until the
 * read-side lock is released.  It keeps naming the head it had when the
 * key left it.
 *
 * If the pointer holds the proxy of a commit in flight, the macro calls
 * cds_ft_cell_node_resolve() to get the committed head.  @cell and
 * @node_offset are each evaluated once.
 */
#define cds_ft_cell_node(cell, node_offset)				\
	__extension__ ({						\
		const struct cds_ft_cell *__cds_ft_c = (cell);		\
		_cds_ft_cell_node_rcu(__cds_ft_c,			\
			(void *) rcu_dereference(			\
				*(struct cds_ft_node *const *)		\
				((const char *) __cds_ft_c +		\
					(node_offset))));		\
	})

/*
 * cds_ft_cell_get_key - Materialize a key from an opaque cell handle (the lazy
 * companion to the cell batch).  Same key sources as cds_ft_node_get_key.
 * Same RCU contract as cds_ft_cell_next_batch().
 *
 * Returns CDS_FT_STATUS_OK.
 * Returns CDS_FT_STATUS_INVALID_ARGUMENT_ERROR if @cell is NULL, or if the
 * stored key length of its node is above the group's maximum
 * (cds_ft_group_attr_set_key_len_offset()).
 * Returns CDS_FT_STATUS_OVERFLOW_ERROR if @result_key is too small.
 * Returns CDS_FT_STATUS_NOT_FOUND when the key comes from the trie
 * structure and @cell no longer holds a key: its key was removed, or a
 * rekey or a compaction moved it to another cell.
 *
 * For a cell which cds_ft_detach() or cds_ft_graft_swap() takes out of @ft, and
 * for a rekey which commits during the call, see cds_ft_node_get_key().
 *
 * On an exclusive trie, an update frees at once the cells which it removes or
 * moves.  Do not use there a cell handle taken before the last update.
 */
enum cds_ft_status cds_ft_cell_get_key(const struct cds_ft *ft,
		const struct cds_ft_cell *cell, uint8_t *result_key,
		size_t result_key_max_len, size_t *result_key_len);

/*
 * Key conversion helpers
 */

/*
 * cds_ft_key_to_u64 - Convert a Fractal Trie key to an unsigned 64-bit integer.
 * @ft: The Fractal Trie.
 * @key: Key to convert from (input). May be NULL if @key_len is 0.
 * @key_len: Key length in bytes:
 * - > 0: Explicit key length.
 * - 0: NIL key (returns 0).
 * - CDS_FT_LEN_DEFAULT: Use the trie's configured fixed length.
 *
 * Works whenever the resolved @key_len falls in [1..8].  A fixed-length
 * trie needs a configured length <= 8 (pass CDS_FT_LEN_DEFAULT or a
 * matching explicit length).  A variable-length trie needs an
 * explicit length.  Behaves as a big-endian conversion over that
 * many bytes.
 *
 * Returns 0 if the resolved @key_len exceeds 8 or is invalid for
 * this trie's configuration (e.g. CDS_FT_LEN_DEFAULT on a
 * variable-length trie).
 */
uint64_t cds_ft_key_to_u64(const struct cds_ft *ft, const uint8_t *key, size_t key_len);

/*
 * cds_ft_u64_to_key - Convert an unsigned 64-bit integer to a Fractal Trie key.
 * @ft: The Fractal Trie.
 * @v: Value to convert from.
 * @key: Key to convert to (output). Should provide enough space for the
 * trie's max key length.
 * @key_len: Key length in bytes:
 * - > 0: Explicit key length.
 * - 0: NIL key (no-op).
 * - CDS_FT_LEN_DEFAULT: Use the trie's configured fixed length.
 *
 * Works whenever the resolved @key_len falls in [1..8].  A fixed-length
 * trie needs a configured length <= 8 (pass CDS_FT_LEN_DEFAULT or a
 * matching explicit length).  A variable-length trie needs an
 * explicit length.  Truncates the most significant bits beyond the
 * key range.
 *
 * No-op if the resolved @key_len exceeds 8 or is invalid for this
 * trie's configuration (e.g. CDS_FT_LEN_DEFAULT on a variable-length
 * trie).
 */
void cds_ft_u64_to_key(const struct cds_ft *ft, uint64_t v, uint8_t *key, size_t key_len);

/*
 * cds_ft_key_to_u32 - Convert a Fractal Trie key to an unsigned 32-bit integer.
 * @ft: The Fractal Trie.
 * @key: Key to convert from (input). May be NULL if @key_len is 0.
 * @key_len: Key length in bytes:
 * - > 0: Explicit key length.
 * - 0: NIL key (returns 0).
 * - CDS_FT_LEN_DEFAULT: Use the trie's configured fixed length.
 *
 * Works whenever the resolved @key_len falls in [1..4].  A fixed-length
 * trie needs a configured length <= 4 (pass CDS_FT_LEN_DEFAULT or a
 * matching explicit length).  A variable-length trie needs an
 * explicit length.
 *
 * Returns 0 if the resolved @key_len exceeds 4 or is invalid for
 * this trie's configuration (e.g. CDS_FT_LEN_DEFAULT on a
 * variable-length trie).
 */
uint32_t cds_ft_key_to_u32(const struct cds_ft *ft, const uint8_t *key, size_t key_len);

/*
 * cds_ft_u32_to_key - Convert an unsigned 32-bit integer to a Fractal Trie key.
 * @ft: The Fractal Trie.
 * @v: Value to convert from.
 * @key: Key to convert to (output). Should provide enough space for the
 * trie's max key length.
 * @key_len: Key length in bytes:
 * - > 0: Explicit key length.
 * - 0: NIL key (no-op).
 * - CDS_FT_LEN_DEFAULT: Use the trie's configured fixed length.
 *
 * Works whenever the resolved @key_len falls in [1..4].  A fixed-length
 * trie needs a configured length <= 4 (pass CDS_FT_LEN_DEFAULT or a
 * matching explicit length).  A variable-length trie needs an
 * explicit length.  Truncates the most significant bits beyond the
 * key range.
 *
 * No-op if the resolved @key_len exceeds 4 or is invalid for this
 * trie's configuration (e.g. CDS_FT_LEN_DEFAULT on a variable-length
 * trie).
 */
void cds_ft_u32_to_key(const struct cds_ft *ft, uint32_t v, uint8_t *key, size_t key_len);

/*
 * Signed integer key helpers.
 *
 * These helpers convert between signed integers and Fractal Trie keys.
 * The sign bit is flipped so that the big-endian byte ordering used by
 * the trie preserves the natural signed integer ordering:
 *
 *   INT64_MIN  -> 0x0000000000000000   (sorts first)
 *   -1         -> 0x7FFFFFFFFFFFFFFF
 *    0         -> 0x8000000000000000
 *   INT64_MAX  -> 0xFFFFFFFFFFFFFFFF   (sorts last)
 *
 * The same principle applies to 32-bit signed integers.
 *
 * The key may be narrower than the integer type (e.g. a 2-byte key
 * representing a signed 16-bit range within a 64-bit integer).  The
 * sign bit is then at position (key_len * 8 - 1), not at the MSB of
 * the full integer type. The key-to-integer helpers sign-extend from the
 * key's MSB to fill the integer. The integer-to-key helpers flip the
 * sign bit at the key's MSB and truncate to the key width.
 */

/*
 * cds_ft_key_to_s64 - Convert a Fractal Trie key to a signed 64-bit integer.
 * @ft: The Fractal Trie.
 * @key: Key to convert from (input). May be NULL if @key_len is 0.
 * @key_len: Key length in bytes:
 * - > 0: Explicit key length.
 * - 0: NIL key (returns 0).
 * - CDS_FT_LEN_DEFAULT: Use the trie's configured fixed length.
 *
 * Works whenever the resolved @key_len falls in [1..8].  A fixed-length
 * trie needs a configured length <= 8 (pass CDS_FT_LEN_DEFAULT or a
 * matching explicit length).  A variable-length trie needs an
 * explicit length.  When the key is narrower than 8 bytes the
 * result is sign-extended to 64 bits.
 *
 * Returns 0 if the resolved @key_len is 0, exceeds 8, or is invalid
 * for this trie's configuration (e.g. CDS_FT_LEN_DEFAULT on a
 * variable-length trie).
 */
int64_t cds_ft_key_to_s64(const struct cds_ft *ft, const uint8_t *key, size_t key_len);

/*
 * cds_ft_s64_to_key - Convert a signed 64-bit integer to a Fractal Trie key.
 * @ft: The Fractal Trie.
 * @v: Value to convert from.
 * @key: Key to convert to (output). Should provide enough space for the
 * trie's max key length.
 * @key_len: Key length in bytes:
 * - > 0: Explicit key length.
 * - 0: NIL key (no-op).
 * - CDS_FT_LEN_DEFAULT: Use the trie's configured fixed length.
 *
 * Works whenever the resolved @key_len falls in [1..8].  A fixed-length
 * trie needs a configured length <= 8 (pass CDS_FT_LEN_DEFAULT or a
 * matching explicit length).  A variable-length trie needs an
 * explicit length.  Truncates the most significant bits beyond the
 * key range.
 *
 * No-op if the resolved @key_len is 0, exceeds 8, or is invalid for
 * this trie's configuration (e.g. CDS_FT_LEN_DEFAULT on a
 * variable-length trie).
 */
void cds_ft_s64_to_key(const struct cds_ft *ft, int64_t v, uint8_t *key, size_t key_len);

/*
 * cds_ft_key_to_s32 - Convert a Fractal Trie key to a signed 32-bit integer.
 * @ft: The Fractal Trie.
 * @key: Key to convert from (input). May be NULL if @key_len is 0.
 * @key_len: Key length in bytes:
 * - > 0: Explicit key length.
 * - 0: NIL key (returns 0).
 * - CDS_FT_LEN_DEFAULT: Use the trie's configured fixed length.
 *
 * Works whenever the resolved @key_len falls in [1..4].  A fixed-length
 * trie needs a configured length <= 4 (pass CDS_FT_LEN_DEFAULT or a
 * matching explicit length).  A variable-length trie needs an
 * explicit length.  When the key is narrower than 4 bytes the
 * result is sign-extended to 32 bits.
 *
 * Returns 0 if the resolved @key_len is 0, exceeds 4, or is invalid
 * for this trie's configuration (e.g. CDS_FT_LEN_DEFAULT on a
 * variable-length trie).
 */
int32_t cds_ft_key_to_s32(const struct cds_ft *ft, const uint8_t *key, size_t key_len);

/*
 * cds_ft_s32_to_key - Convert a signed 32-bit integer to a Fractal Trie key.
 * @ft: The Fractal Trie.
 * @v: Value to convert from.
 * @key: Key to convert to (output). Should provide enough space for the
 * trie's max key length.
 * @key_len: Key length in bytes:
 * - > 0: Explicit key length.
 * - 0: NIL key (no-op).
 * - CDS_FT_LEN_DEFAULT: Use the trie's configured fixed length.
 *
 * Works whenever the resolved @key_len falls in [1..4].  A fixed-length
 * trie needs a configured length <= 4 (pass CDS_FT_LEN_DEFAULT or a
 * matching explicit length).  A variable-length trie needs an
 * explicit length.
 *
 * No-op if the resolved @key_len is 0, exceeds 4, or is invalid for
 * this trie's configuration (e.g. CDS_FT_LEN_DEFAULT on a
 * variable-length trie).
 */
void cds_ft_s32_to_key(const struct cds_ft *ft, int32_t v, uint8_t *key, size_t key_len);

/*
 * Diagnostics
 */

/*
 * cds_ft_verify - Verify integrity of the entire Fractal Trie.
 * @ft: The Fractal Trie.
 * @out: File stream for diagnostic output on failure (may be NULL
 *       to suppress output).
 *
 * Walks the whole trie checking its internal structural invariants
 * (child and key counts, parent back-pointers, compressed-node
 * invariants).
 *
 * Scoped to ONE trie: a node reachable from two tries of a group is
 * self-consistent in each and passes here.  Use cds_ft_verify_disjoint
 * to check a set of tries against each other.
 *
 * Must be called with mutual exclusion wrt updaters.  With
 * cds_ft_group_attr_set_rank_reader_promote, the rank queries listed
 * there are updaters too: they may take node locks and store counts.
 *
 * Returns CDS_FT_STATUS_OK if the trie passes all checks, or
 * CDS_FT_STATUS_INTEGRITY_ERROR on integrity violation.
 */
enum cds_ft_status cds_ft_verify(const struct cds_ft *ft, FILE *out);

/*
 * cds_ft_verify_disjoint - Verify several tries, and that they share no node.
 * @fts: Array of @nr_fts tries; no NULL entries.
 * @nr_fts: Number of tries in @fts.
 * @out: File stream for diagnostic output on failure (may be NULL
 *       to suppress output).
 *
 * Runs the cds_ft_verify walk on each trie in turn, all against ONE
 * visited set.  A node reachable from more than one of them is then
 * reported, instead of passing as it does per-trie.
 *
 * The cross-trie operations (cds_ft_graft, cds_ft_graft_swap,
 * cds_ft_merge_at with src != dst) MOVE nodes between tries of a group;
 * none of them shares one.  An aliased node keeps every per-trie
 * invariant intact and only shows up later, as a mutation in one trie
 * corrupting another.
 *
 * Must be called with mutual exclusion wrt updaters of ALL @fts: an
 * in-flight cross-trie operation legitimately holds a node between two
 * tries.
 *
 * Returns CDS_FT_STATUS_OK if every trie passes and they are disjoint,
 * CDS_FT_STATUS_INTEGRITY_ERROR on integrity violation, or
 * CDS_FT_STATUS_INVALID_ARGUMENT_ERROR if @fts has a NULL entry.
 */
enum cds_ft_status cds_ft_verify_disjoint(struct cds_ft *const *fts,
		size_t nr_fts, FILE *out);

/*
 * enum cds_ft_compact_status - Drive/result status for the compaction API.
 *
 * Returned by cds_ft_compact_step and cds_ft_compact.  cds_ft_compact
 * never returns MORE.
 *
 * From cds_ft_compact_step, OOM and BUSY both mean "stopped early, resume
 * from the interrupted key".  They are distinct because the caller's
 * remedy differs:
 *   - OOM asks the caller to free memory;
 *   - BUSY asks it only to try again.  A relocation lost a lock-set to a
 *     peer and nothing is wrong with memory.
 * Reporting contention as OOM would send a caller freeing memory it does
 * not need to free.
 *
 * From cds_ft_compact, BUSY means that another compaction pass of the
 * trie is in flight, and nothing was done.  Writer contention does not
 * stop that call.
 */
enum cds_ft_compact_status {
	CDS_FT_COMPACT_DONE	= 0,	/* reached the last key (terminal success) */
	CDS_FT_COMPACT_MORE	= 1,	/* more work remains; call cds_ft_compact_step again */
	CDS_FT_COMPACT_OOM	= 2,	/* stopped on memory pressure; free memory and resume */
	CDS_FT_COMPACT_BUSY	= 3,	/* step: stopped on writer contention, just resume;
					 * cds_ft_compact: another pass is in
					 * flight, nothing done */
	CDS_FT_COMPACT_INVALID_ARGUMENT = 4,	/* refused, nothing done */
};

/*
 * cds_ft_compact - Defragment a trie's internal-node arenas in place.
 *
 * Recovers the descent locality and resident memory that churn or
 * graft-based population fragmentation cost a trie over time.
 *
 * One-shot convenience wrapper around cds_ft_compact_begin/step/end.  Point
 * writers, bulk ops and cds_ft_recompute_stats need no caller exclusion,
 * except under CDS_FT_WRITER_EXTERNAL_SYNC: there the caller must exclude
 * every other writer, as for a mutating call.  On a
 * CDS_FT_WRITER_LOCK_FINE trie, a point writer may run beside the call: each
 * relocation locks the nodes it moves, as a point op does.  A step queues
 * behind a live bulk op.  On a CDS_FT_WRITER_LOCK_COARSE trie, each step takes
 * the FT-wide writer lock.  Concurrent RCU readers are permitted throughout.
 * Other tries sharing the group keep mutating: the group stays online.
 *
 * Returns:
 *   - CDS_FT_COMPACT_DONE once the pass reached the last key (see
 *     cds_ft_compact_step);
 *   - CDS_FT_COMPACT_OOM if an allocation failed (see below);
 *   - CDS_FT_COMPACT_BUSY, with nothing done, while another pass of @ft is
 *     in flight (from cds_ft_compact_begin or cds_ft_compact);
 *   - CDS_FT_COMPACT_INVALID_ARGUMENT, with nothing done, for a NULL @ft or
 *     a call from inside a read-side critical section (see below).
 *
 * On an allocation failure, the call leaves the affected node in place and
 * STOPS, rather than walking the rest of the trie into doomed allocations.
 * The trie stays valid and correct, only partially compacted.  A caller
 * which wants to free memory and continue should drive the resumable
 * cds_ft_compact_begin/step/end API instead.  cds_ft_compact does not
 * resume across calls.
 *
 * Writer contention does not stop the call.  Point writers may change
 * the part of the trie that a relocation planned on.  The step then
 * stops on that key, and the call steps again from it.  A key which
 * keeps losing takes the trie's escalation lane, as a point operation
 * does after many lost retries.  The lane is a fair mutex: it serves its
 * oldest waiter within a time bound.  Until that key is relocated, the
 * trie's point writers take the lane too, one at a time.  So the call
 * completes beside steady writers.
 *
 * On an exclusive trie, the old copies are freed at once.  On a shared
 * trie, memory reclaim is deferred: call_rcu callbacks free the old copies,
 * after a grace period.  So resident memory does not drop when this
 * returns.  A caller that needs to observe the lower RSS (e.g. before
 * measuring) must call the rcu_barrier() of the group's RCU flavor after
 * this returns.
 *
 * Grace periods must be able to complete DURING the call as well.  On a
 * shared trie, each relocation retires memory after one, and a pass which
 * holds them all up keeps every retired item until it returns.  So do not
 * call this inside a read-side critical section, and do not hold an
 * RCU-protected reference across it.  Under a quiescent-state flavor
 * (QSBR) the calling thread reports quiescent states between the steps of
 * the pass.  A call from inside a read-side critical section is refused,
 * under every flavor but QSBR.  QSBR cannot tell a read-side section from
 * an online thread: there the caller must make sure it holds no reference.
 *
 * To defragment a whole group, call this on each trie the group contains.
 */
enum cds_ft_compact_status cds_ft_compact(struct cds_ft *ft);

/*
 * Resumable compaction (cds_ft_compact_begin / _step / _end).
 *
 * Lets a long compaction be interleaved with concurrent mutations of the
 * SAME trie.  The caller drives it.  No other writer of @ft needs the
 * caller's exclusion, as for cds_ft_compact.  The grace periods that drain
 * reclaimed ranges complete between steps.  They free the old copies of
 * a step, and let a bulk op start.  Inside a read-side critical section,
 * none completes until the caller leaves it.  So cds_ft_compact_step
 * refuses a call from inside a read-side critical section, as
 * cds_ft_compact does, under every flavor but QSBR.
 * cds_ft_compact_begin refuses it too, so that the mistake shows at the
 * start of the pass.  QSBR cannot tell a read-side section from an online
 * thread.  There the check puts the calling thread offline and back
 * online, which reports a quiescent state at the start of each call.  So
 * under QSBR the caller must hold no RCU-protected reference across the
 * call.  Each step tolerates the structure changing, during the step and
 * between steps.
 *
 *   struct cds_ft_compact_state *st;
 *   enum cds_ft_compact_status s;
 *   if (cds_ft_compact_begin(ft, &st) != CDS_FT_STATUS_OK)
 *           ... no memory, or another pass is in flight ...
 *   do {
 *           s = cds_ft_compact_step(st, batch);
 *           if (s == CDS_FT_COMPACT_OOM) {
 *                   ... free memory, then loop to resume from the same key ...
 *           }
 *           // On CDS_FT_COMPACT_BUSY, loop to resume from the same key.
 *   } while (s != CDS_FT_COMPACT_DONE);
 *   cds_ft_compact_end(st);
 */
struct cds_ft_compact_state;

/*
 * cds_ft_compact_begin - Start a resumable compaction of @ft.
 * @ft: The Fractal Trie.
 * @stp: Set to an opaque state to drive with cds_ft_compact_step, or to
 *       NULL on an error.
 *
 * Returns CDS_FT_STATUS_OK, or:
 *   - CDS_FT_STATUS_BUSY_ERROR if a compaction is already in progress on
 *     @ft, begun by this thread or another (cds_ft_compact included);
 *   - CDS_FT_STATUS_MEMORY_ERROR on allocation failure;
 *   - CDS_FT_STATUS_INVALID_ARGUMENT_ERROR for a NULL @ft or @stp, or a
 *     call from inside a read-side critical section (see above).
 * Only one may be in flight per trie at a time; end the current one with
 * cds_ft_compact_end first.  The state must be released with
 * cds_ft_compact_end.
 */
enum cds_ft_status cds_ft_compact_begin(struct cds_ft *ft,
		struct cds_ft_compact_state **stp);

/*
 * cds_ft_compact_step - Relocate about @batch nodes.
 * @st: State from cds_ft_compact_begin.
 * @batch: Number of moves after which the step stops (0 selects a
 *         default).  Internal nodes, compressed nodes and cells each
 *         count as one move, and so does a leaf skipped for an invalid
 *         stored key length.  The step checks the count only between two
 *         keys, so it can go past @batch by the moves of one key.
 *
 * On a shared trie, no writer of @ft needs the caller's exclusion, except
 * under CDS_FT_WRITER_EXTERNAL_SYNC (see cds_ft_compact).  On a
 * CDS_FT_WRITER_LOCK_FINE trie, each relocation locks the nodes it moves, as
 * a point op does.  If a point writer changed them first, the step walks the
 * key again.  The step also takes part in the bulk-op mode flip on its own,
 * like a point op.  While a bulk op (detach, graft, graft_swap, merge,
 * rekey) is live on @ft, the step queues on the trie-wide writer lock.
 *
 * On an exclusive trie, the step takes no lock, and neither does a bulk op
 * on its exclusive source.  So do not step the pass while @ft is the source
 * of a live bulk op.  The step would move and free nodes which the op is
 * moving.
 *
 * Returns:
 *   CDS_FT_COMPACT_MORE - more work remains; call again.
 *   CDS_FT_COMPACT_DONE - the pass reached the last key.  The pass walks
 *                         the keys in increasing order, from the first
 *                         one.  Content which gets a key below its cursor
 *                         during the pass is not visited.  Examples: a
 *                         concurrent insert, a rekey to a smaller key, and
 *                         content which a graft_swap or a merge brings in.
 *                         Such content needs another pass.
 *   CDS_FT_COMPACT_OOM  - stopped early: a relocation hit an allocation
 *                         failure.
 *   CDS_FT_COMPACT_BUSY - stopped early: a relocation lost a lock-set to a
 *                         peer.
 *   CDS_FT_COMPACT_INVALID_ARGUMENT - nothing done: a NULL @st, or a call
 *                         from inside a read-side critical section (see
 *                         above).  The pass stays open.
 * The trie is valid at every step boundary.  On CDS_FT_COMPACT_OOM or
 * CDS_FT_COMPACT_BUSY the bound cursor is left at the interrupted key.
 * After an OOM, free memory first.  Then call this again to RESUME.  On
 * BUSY there is nothing to free.  The step then re-attempts that key
 * inclusively and loses no key.  (An un-relocated node of any key pins its
 * whole old arena range against reclaim.)  @st carries the walks the key
 * lost from step to step.  A point operation takes the escalation lane
 * after a number of lost attempts.  Once the key has lost that many walks,
 * the step takes the lane too (see cds_ft_compact).
 * When the step returns, the trie's writers no longer queue behind its
 * key, so a caller may pause between steps.  The next step takes the lane
 * again at its first attempt.  (cds_ft_compact keeps the writers queued
 * across its own BUSY steps, since it steps again at once.)
 * Between two walks of a key, a step waits up to ~1.3 ms for the lock
 * word which refused the last walk.  It waits inside its read-side
 * section, so it holds back grace periods.  A step waits at most 8 times
 * in all, ~10 ms; the next lost walk ends it BUSY.  While a bulk op is
 * live on a shared trie, the step holds the trie-wide writer lock.  It
 * waits the same way then: while the bulk op starts and ends, point
 * operations can still hold node locks beside it.
 */
enum cds_ft_compact_status cds_ft_compact_step(struct cds_ft_compact_state *st,
		size_t batch);

/*
 * cds_ft_compact_end - Finish a compaction and release its state.
 * @st: State from cds_ft_compact_begin.
 *
 * Must be called exactly once after cds_ft_compact_begin, whether the
 * compaction ran to completion or the caller stopped early. Stopping early is
 * fine: it merges the work done so far and leaves a valid, partially-compacted
 * trie. Releases all resources held by @st.  The next pass may begin once
 * it returns.
 *
 * cds_ft_destroy ends a pass which was never ended.  @st is then dead:
 * do not call this on it after cds_ft_destroy.
 */
void cds_ft_compact_end(struct cds_ft_compact_state *st);

/*
 * cds_ft_show_format - Output format for cds_ft_show().
 *
 * CDS_FT_SHOW_PRETTY: human-readable indented text, suitable for
 *   debugging printouts.  Emits level headers, node kinds, and
 *   per-edge key-byte values.
 * CDS_FT_SHOW_JSON:   machine-readable JSON tree.  The root document
 *   is an object with "ft" (pointer) and "root" (node).  Each node
 *   carries "ptr", "kind", "level", optional "nr_child", and a
 *   "children" array whose entries are {"key_byte": N, "child": <node>}.
 *   Compressed nodes additionally carry "path_len" and "child".  External
 *   nodes carry just "ptr" and "kind".  Intended for programmatic
 *   consumption (visualizers, test assertions).
 */
enum cds_ft_show_format {
	CDS_FT_SHOW_PRETTY,
	CDS_FT_SHOW_JSON,
};

/*
 * cds_ft_show - Print content of the Fractal Trie.
 * @ft: The Fractal Trie.
 * @out: File stream output.
 * @fmt: Output format (see enum cds_ft_show_format).
 */
void cds_ft_show(const struct cds_ft *ft, FILE *out,
		enum cds_ft_show_format fmt);

/*
 * cds_ft_show_stats - Print Fractal Trie statistics.
 * @ft: The Fractal Trie.
 * @out: File stream output.
 */
void cds_ft_show_stats(const struct cds_ft *ft, FILE *out);

/*
 * cds_ft_status_to_string - Convert a status value to string.
 * @status: The status value.
 *
 * Return a pointer to a const string representing the status.
 */
const char *cds_ft_status_to_string(enum cds_ft_status status);

#ifdef __cplusplus
}
#endif

#endif /* _URCU_FRACTAL_TRIE_H */
