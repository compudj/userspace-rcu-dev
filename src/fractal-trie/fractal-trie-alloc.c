// SPDX-FileCopyrightText: 2025-2026 Mathieu Desnoyers <mathieu.desnoyers@efficios.com>
//
// SPDX-License-Identifier: LGPL-2.1-only

/*
 * RCU Fractal Trie allocator for internal nodes.
 *
 * This allocator maximizes cache and TLB locality for the read-side fast
 * paths (lookups and traversals).  It separates item data from metadata:
 *
 *   - They sit on different cache lines.
 *   - They sit in different pages.  Each range places the item array and
 *     the metadata array in separate pages (see the layout below).
 *
 * A lookup or ordered traversal touches only the densely-packed item
 * region.  It never touches the metadata or bitmap regions.  This has two
 * consequences:
 *
 *   - The metadata pages stay out of the DTLB working set of the reader.
 *   - Resident memory (RSS) overstates the cache-hot working set.  The
 *     Fractal Trie keeps a denser cache-hot set than other trie
 *     implementations, even though its RSS is higher.
 *
 * The allocator achieves this with a strided allocation.
 *
 * Layout of allocation arena ranges for read-side items of size
 * item_len (power of 2):
 *
 *   nr_items = cds_ft_page_size / item_len, or fewer in the cell arena,
 *   whose metadata then fits in the second page (see cds_ft_arena_create).
 *
 *   Offset                 Content
 *
 *   0:                     array of nr_items elements of item_len each
 *   cds_ft_page_size:             struct cds_ft_alloc_range
 *   cds_ft_page_size + offsetof(struct cds_ft_alloc_range, metadata):
 *                          array of nr_items struct cds_ft_metadata_alloc
 *                          (struct ft_cell_meta_alloc in the cell arena)
 *   2 * cds_ft_page_size - nr_items * sizeof(struct cds_ft_bitmap):
 *                          reverse array of nr_items struct cds_ft_bitmap (only for bitmap-bearing arenas)
 *
 * An allocation arena contains a linked list of allocation ranges.
 */

#include <errno.h>
#include <string.h>
#include <stdlib.h>
#include <sys/mman.h>
#ifdef __linux__
#include <sys/syscall.h>
#include <unistd.h>
#endif
#include <urcu/fractal-trie.h>
#include <urcu/list.h>
#include <urcu/uatomic.h>
#include "fractal-trie-internal.h"
#include "urcu-getenv.h"

#ifdef FT_DEBUG_REMOVE_RETRY_CAP
__thread uint64_t ft_dbg_arena_ns;
__thread unsigned int ft_dbg_arena_waits;

static void ft_dbg_arena_mutex_lock(pthread_mutex_t *m)
{
	uint64_t t0 = ft_dbg_gp_clock();

	pthread_mutex_lock(m);
	ft_dbg_arena_ns += ft_dbg_gp_clock() - t0;
	ft_dbg_arena_waits++;
}
# define pthread_mutex_lock(m) ft_dbg_arena_mutex_lock(m)
#endif
#include "fractal-trie-trace.h"
#include "urcu-utils.h"
#include "compat-getcpu.h"
#include "compat-smp.h"

/*
 * Per-CPU slab caches: a small cache of free slots per CPU, in front of
 * each arena.  See "PER-CPU SLAB CACHES" before ft_cache_alloc.  An
 * immediate-free build never reuses a slot, so it has none.
 * FT_NO_SLAB_CACHE compiles them out, for comparison.
 */
#if !defined(FT_IMMEDIATE_FREE) && !defined(FT_NO_SLAB_CACHE)
# define FT_SLAB_CACHE
#endif

/* The most bytes of free slots which one CPU's cache keeps for one arena. */
#ifndef FT_SLAB_CACHE_MAX_FREE_BYTES
# define FT_SLAB_CACHE_MAX_FREE_BYTES	4096
#endif

/* An arena whose cache would hold fewer slots has none. */
#define FT_SLAB_CACHE_MIN_SLOTS	4

/* A batch holds at most half a cache, and at least one slot. */
urcu_static_assert(FT_SLAB_CACHE_MIN_SLOTS >= 2,
		"ft_cache_batch_len would be 0", ft_slab_cache_min_slots_too_small);

#ifdef FT_SLAB_CACHE
# ifdef FT_SLAB_CACHE_STATS
/*
 * Measurement only.  The counts of one cache, written under its lock.
 * @busy is written atomically instead, by the threads whose trylock
 * failed.  Never freed: the report at exit reads them after the group
 * is gone.
 */
struct ft_slab_cache_stats {
	struct ft_slab_cache_stats *next;
	unsigned int order, cpu;
	unsigned long pop, push, refill, refill_slots, ret, ret_slots, busy,
		grow_flush, batch, reap, take, trim;
};
# endif

/*
 * The most slots in one batch of deferred frees.  It is the batch size
 * of the rcu-txn retire path (URCU_TXN_SW_BATCH), and a quarter of the
 * cache of 32-byte slots.  It also bounds the freed slots which wait in
 * the open batch of one CPU and one arena until the batch fills.
 */
#define FT_SLAB_BATCH	32

/*
 * A batch of slots freed on one CPU, which wait for one grace period
 * together (see BATCHED DEFERRED FREES).
 */
struct ft_slab_batch {
	struct rcu_head head;
	struct ft_slab_batch *next;	/* on queued or free_batches; stale while open */
	struct cds_list_head ready_node;	/* on ready, newest first */
	int done;			/* the callback ran */
	unsigned int nr;
	struct cds_ft_metadata_alloc *slot[FT_SLAB_BATCH];
};

struct ft_slab_cache {
	pthread_mutex_t lock;
	unsigned int nr;			/* slots held */
	struct ft_slab_batch *open;		/* being filled */
	struct ft_slab_batch *queued, *queued_tail;	/* oldest first */
	struct ft_slab_batch *free_batches;	/* records to reuse */
	struct cds_list_head ready;		/* done batches, the reservoir */
	unsigned int nr_queued;			/* batches on @queued */
	unsigned int nr_ready;			/* batches on @ready */
	unsigned int queued_peak;		/* decaying peak of @nr_queued */
#ifdef FT_SLAB_CACHE_STATS
	struct ft_slab_cache_stats *st;
#endif
	struct cds_ft_metadata_alloc *slot[];	/* oldest first */
};
#endif

static void ft_free_note(struct ft_meta_core *core);
static void ft_free_core_deferred(struct cds_ft *ft, struct ft_meta_core *core);

static void ft_cache_flush_arena(struct cds_ft_alloc_arena *arena, bool wait);
static void ft_cache_flush_group(struct cds_ft_group *g);

/*
 * Superblock size for the bump-allocator backing range_create.
 *
 * Each arena owns a list of superblocks.  Ranges are carved out of the
 * head superblock with a bump pointer.  A new superblock is mmap'd when
 * the head fills up.  The size is large enough that VMA fragmentation is
 * negligible.  It is small enough to avoid wasting address space on tiny
 * tries.
 *
 * The mmap is MAP_NORESERVE (lazily faulted).  So a superblock costs its
 * full size in VIRTUAL address space but almost no physical memory.
 *
 * On 32-bit, a process has only ~3 GiB of address space.  A bulk op's
 * node reserve eagerly creates one arena per node order and kind, hence
 * one superblock each.  A dozen 64 MiB superblocks would exhaust the
 * address space.  So keep the 32-bit superblock small.  The mmap calls
 * are slightly more frequent.  That does not matter next to staying
 * inside the address space.
 */
#ifndef FT_SUPERBLOCK_SIZE
# if (CAA_BITS_PER_LONG < 64)
#  define FT_SUPERBLOCK_SIZE (2UL * 1024 * 1024)
# else
#  define FT_SUPERBLOCK_SIZE (64UL * 1024 * 1024)
# endif
#endif

struct cds_ft_alloc_arena;

struct cds_ft_alloc_superblock {
	void *base;
	size_t size;
	size_t used;
	struct cds_list_head node;
};

__attribute__((visibility("hidden")))
size_t cds_ft_page_size;

/*
 * struct cds_ft_metadata_alloc and struct cds_ft_alloc_range are defined
 * in fractal-trie-internal.h so that the hot-path helpers
 * (cds_ft_item_to_range, cds_ft_item_to_metadata_fast,
 * cds_ft_item_to_bitmap) can inline into fractal-trie.c.  The arena
 * struct stays opaque to readers and is defined here.
 */
struct cds_ft_alloc_arena {
	/*
	 * These fields are read on every allocation and free, from every
	 * CPU.  They do not change after arena create.  They sit on lines
	 * of their own, away from @lock and the lists it protects.  Every
	 * acquisition of @lock writes those lines.
	 */
	struct cds_ft_group *ft_group;
	size_t item_len_order;
	size_t max_nr_items_per_range;
	/*
	 * The stride of the metadata array, and the offset of the core in
	 * a slot.  A node's slot is a struct cds_ft_metadata_alloc.  A
	 * cell's slot is the smaller struct ft_cell_meta_alloc.
	 */
	size_t slot_size;
	size_t core_offset;
	char *name;
	bool bitmap;
	bool compressed;	/* Dedicated compressed-node arena (speculative groups). */
	bool cell;		/* Dedicated ordinal-cell arena (every group). */
#ifdef FT_SLAB_CACHE
	/*
	 * One slab cache per possible CPU, indexed by CPU number, each
	 * created on the first use on its CPU.  @cache_max_slots is the
	 * capacity of a cache in slots, 0 when the arena has no caches.
	 */
	struct ft_slab_cache **cache;
	unsigned int nr_cache;
	unsigned int cache_max_slots;
#endif

	pthread_mutex_t lock __attribute__((aligned(CAA_CACHE_LINE_SIZE)));
	struct cds_list_head ranges;			/* List head of struct cds_ft_alloc_range. */
	struct cds_list_head superblocks;		/* List head of struct cds_ft_alloc_superblock. */
	/*
	 * Ranges that currently hold reusable freed slots, in MRU order.
	 * These are the ranges whose per-range free_list_head != NULL.
	 *
	 * ft_arena_put_locked moves a range to the head when a slot is
	 * freed into it.  So the next allocation reuses the hottest
	 * just-freed slot.  This recovers the locality that the former
	 * single per-arena freelist provided.
	 *
	 * Freelists are kept per range so that a drained range can be
	 * reclaimed in O(1), without a walk of a shared list.
	 */
	struct cds_list_head partial_ranges;
	/*
	 * Reclaimed ranges available for reuse.
	 *
	 * When a range fills then fully drains, its node body and its
	 * metadata after the header page are released with MADV_DONTNEED
	 * (see ft_arena_reclaim_range).  The range is then parked here.
	 * range_create recycles it before it allocates a fresh one.  This
	 * avoids a new mmap, and avoids re-applying the NUMA/THP policy.
	 *
	 * Both layouts use this list.  Beyond FT_ARENA_FREE_RANGES_MAX
	 * parked ranges, a far range is munmap'd instead, which also
	 * returns its VA.
	 */
	struct cds_list_head free_ranges;
	unsigned long nr_free_ranges;	/* ranges on @free_ranges */
};

static
void *cds_ft_range_get_nth_item(struct cds_ft_alloc_range *range, size_t n)
{
	/*
	 * Items occupy the page unit just before the range header:
	 *
	 *   - default layout: page_size;
	 *   - FT_FAR_METADATA: the leading 2 MiB of the macro
	 *     (range == macro base + 2 MiB).
	 */
	return (((char *) range) - FT_RANGE_PAGE_UNIT) + (n << range->arena->item_len_order);
}

/*
 * Slot geometry: find the core, the range and the item of a slot of
 * either kind.  The arena gives the stride and the core offset (see
 * struct ft_cell_meta_alloc).
 */
static inline
struct cds_ft_metadata_alloc *ft_range_slot(
		const struct cds_ft_alloc_arena *arena,
		struct cds_ft_alloc_range *range, size_t index)
{
	return (struct cds_ft_metadata_alloc *) (void *)
		((char *) range->metadata + index * arena->slot_size);
}

static inline
struct ft_meta_core *ft_slot_core(const struct cds_ft_alloc_arena *arena,
		struct cds_ft_metadata_alloc *slot)
{
	return (struct ft_meta_core *) (void *)
		((char *) slot + arena->core_offset);
}

static inline
struct cds_ft_alloc_range *ft_slot_range(
		const struct cds_ft_alloc_arena *arena,
		struct cds_ft_metadata_alloc *slot)
{
	size_t index = ft_slot_core(arena, slot)->alloc_index;
	struct cds_ft_alloc_range *range;

	range = (struct cds_ft_alloc_range *) (void *) ((char *) slot -
			index * arena->slot_size -
			offsetof(struct cds_ft_alloc_range, metadata));
	assert(index < arena->max_nr_items_per_range);
	urcu_assert_debug(range->arena == arena);
	return range;
}

/*
 * Return true if @core belongs to a cell.  A caller that has only a
 * core reads @kind to know the slot layout and the stride of its range.
 */
static inline
bool ft_core_is_cell(const struct ft_meta_core *core)
{
	urcu_assert_debug(core->kind == FT_META_KIND_NODE ||
		core->kind == FT_META_KIND_CELL);
	return core->kind == FT_META_KIND_CELL;
}

static inline
struct cds_ft_metadata_alloc *ft_core_slot(struct ft_meta_core *core)
{
	if (ft_core_is_cell(core))
		return (struct cds_ft_metadata_alloc *) (void *)
			caa_container_of(core, struct ft_cell_meta_alloc, core);
	return caa_container_of(
		caa_container_of(core, struct cds_ft_metadata, core),
		struct cds_ft_metadata_alloc, metadata);
}

static
struct cds_ft_alloc_range *ft_core_range(struct ft_meta_core *core)
{
	size_t index = core->alloc_index;
	size_t stride = ft_core_is_cell(core) ?
		sizeof(struct ft_cell_meta_alloc) :
		sizeof(struct cds_ft_metadata_alloc);
	struct cds_ft_alloc_range *range;

	range = (struct cds_ft_alloc_range *) (void *)
		((char *) ft_core_slot(core) - index * stride -
		 offsetof(struct cds_ft_alloc_range, metadata));
	assert(index < range->arena->max_nr_items_per_range);
	urcu_assert_debug(range->arena->cell == ft_core_is_cell(core));
	return range;
}

static
void *ft_core_item(struct ft_meta_core *core)
{
	return cds_ft_range_get_nth_item(ft_core_range(core),
		core->alloc_index);
}

static
void *ft_slot_item(const struct cds_ft_alloc_arena *arena,
		struct cds_ft_metadata_alloc *slot)
{
	return cds_ft_range_get_nth_item(ft_slot_range(arena, slot),
		ft_slot_core(arena, slot)->alloc_index);
}

/*
 * Set the index of @slot to @index, and its kind from @arena.
 * ft_core_range needs both to find the range from a core alone.  The
 * kind gives the stride.
 */
static inline
void ft_slot_set_index(const struct cds_ft_alloc_arena *arena,
		struct cds_ft_metadata_alloc *slot, size_t index)
{
	struct ft_meta_core *core = ft_slot_core(arena, slot);

	core->alloc_index = index;
	core->kind = arena->cell ? FT_META_KIND_CELL : FT_META_KIND_NODE;
}

/*
 * Clear the metadata of @slot, after its rcu_head.  Then set its index
 * to @index and its kind from @arena.
 */
static
void ft_clear_slot_metadata(const struct cds_ft_alloc_arena *arena,
		struct cds_ft_metadata_alloc *slot, size_t index)
{
	size_t off = offsetof(struct cds_ft_metadata_alloc, metadata);

	memset((char *) slot + off, 0, arena->slot_size - off);
	ft_slot_set_index(arena, slot, index);
}

static
struct cds_ft_alloc_range *cds_ft_metadata_to_range(struct cds_ft_metadata *metadata)
{
	return ft_core_range(&metadata->core);
}

struct cds_ft_metadata *cds_ft_item_to_metadata(void *p)
{
	struct cds_ft_alloc_range *range;

	/*
	 * @p must be a NODE, not a parked transaction proxy.
	 *
	 * This is the choke point for "treat this word as an arena item".
	 * The very next line dereferences the range header derived from @p.
	 *
	 * The mistake this assert catches: a caller reads a transacted slot
	 * RAW and hands the parked proxy straight here.  The proxy is a
	 * descriptor-record POINTER that carries the whole in-band tag.
	 * Without the assert, that caller faults on foreign memory, and
	 * nothing in the backtrace names the raw read.
	 *
	 * An arena item is (1 << item_len_order)-aligned and can never carry
	 * the whole tag.  So the assert only ever fires on that mistake.
	 * Resolve the slot (ft_resolve_flip_proxy / ft_txn_read) before
	 * naming a node.
	 */
	assert(((uintptr_t) p & FT_PARENT_TAG_MASK) != FT_PARENT_TAG_MASK);
	range = cds_ft_item_to_range(p);
	/* A cell's slot has no struct cds_ft_metadata: see ft_cell_core. */
	urcu_assert_debug(!range->arena->cell);
	return cds_ft_item_to_metadata_fast(p, range->arena->item_len_order);
}

size_t cds_ft_item_order(void *p)
{
	struct cds_ft_alloc_range *range = cds_ft_item_to_range(p);
	return range->arena->item_len_order;
}

void *cds_ft_metadata_to_item(struct cds_ft_metadata *metadata)
{
	return ft_core_item(&metadata->core);
}

static
size_t cds_ft_arena_range_alloc_size(const struct cds_ft_alloc_arena *arena)
{
	size_t pg = FT_RANGE_PAGE_UNIT;

	if (arena->bitmap)
		return 2 * pg;
	else
		return pg + sizeof(struct cds_ft_alloc_range) +
			arena->max_nr_items_per_range * arena->slot_size;
}

/*
 * mbind() with MPOL_INTERLEAVE round-robins page placement across
 * the calling thread's allowed NUMA nodes, applied at superblock
 * creation while no page is faulted yet.
 *
 * It is enabled by default.  The fractal trie targets workloads where
 * many concurrent readers traverse shared data.  There, spreading the
 * arena across NUMA nodes wins by a wide margin over first-touch, which
 * concentrates it on a single node.
 *
 * Set CDS_FT_NUMA_INTERLEAVE=0 to opt out and fall back to first-touch
 * placement.  This is useful for workloads with thread-local working
 * sets, and for benchmarking against the no-policy baseline.
 *
 * Transparent hugepages are a separate, orthogonal concern.
 * ft_apply_thp_policy() handles them per arena, from the cds_ft_optimize
 * attribute.  The 2 MiB-granular interleave below is about NUMA placement
 * only.  The page size does not affect it.
 */
#ifdef __linux__
/*
 * mempolicy mode numbers -- match the linux/mempolicy.h enum.  Re-declared
 * locally to avoid pulling in the libnuma headers.
 */
#define FT_MPOL_DEFAULT		0
#define FT_MPOL_PREFERRED	1
#define FT_MPOL_BIND		2
#define FT_MPOL_INTERLEAVE	3
#define FT_MPOL_LOCAL		4	/* Linux 3.8+ */
#define FT_MPOL_F_MEMS_ALLOWED	(1U << 2)
#define FT_MAX_NUMA_NODES	1024
#define FT_NODEMASK_LONGS	(FT_MAX_NUMA_NODES / (sizeof(unsigned long) * 8))
#define FT_NODEMASK_BITS_PER_LONG	(sizeof(unsigned long) * 8)
/*
 * FT_NODEMASK_LONGS divides, so FT_MAX_NUMA_NODES must be a whole number of
 * words.  Otherwise the nodemask[] array rounds DOWN.  The scan in
 * ft_apply_interleave is bounded by FT_MAX_NUMA_NODES and would read past
 * the array.
 *
 * A machine with more NUMA nodes than this ceiling makes get_mempolicy()
 * return EINVAL.  The caller already treats that as "skip the interleave".
 */
urcu_static_assert(FT_MAX_NUMA_NODES % (sizeof(unsigned long) * 8) == 0,
		"FT_MAX_NUMA_NODES must be a whole number of words",
		ft_nodemask_whole_words);

/*
 * The range size formulas count the header with sizeof: metadata[] must
 * start where the struct ends.
 */
urcu_static_assert(offsetof(struct cds_ft_alloc_range, metadata) ==
		sizeof(struct cds_ft_alloc_range),
		"metadata[] must start at the end of the range header",
		ft_range_metadata_at_end);
#define FT_HUGEPAGE_SIZE	(2UL * 1024 * 1024)	/* 2 MiB */

/*
 * MADV_HUGEPAGE / MADV_NOHUGEPAGE (asm-generic/mman-common.h values 14/15).
 *
 * glibc only exposes them under _GNU_SOURCE.  So define them locally, like
 * the FT_MPOL_* numbers above.  This guarantees that ft_apply_thp_policy()
 * can advise THP per arena, whatever feature-test macros this translation
 * unit was built with.
 *
 * Without these the madvise() silently compiles out.  The per-arena policy
 * is then NOT applied on a kernel with transparent_hugepage=always.
 */
#ifndef MADV_NOHUGEPAGE
#define MADV_NOHUGEPAGE		15
#endif
#ifndef MADV_HUGEPAGE
#define MADV_HUGEPAGE		14
#endif
#ifndef MADV_DONTNEED
#define MADV_DONTNEED		4
#endif

/*
 * Whether MADV_DONTNEED on private anonymous memory zero-fills on refault.
 *
 * Linux guarantees it.  madvise(2) says that the range reads as
 * zero-fill-on-demand after MADV_DONTNEED.  The allocator relies on it:
 *
 *   - A reclaimed range's node-body region is released with MADV_DONTNEED.
 *   - The bump-allocation paths later hand it back out WITHOUT an explicit
 *     memset.  They trust the refault to read zero.  A fresh node must
 *     start zeroed.
 *
 * Some platforms (e.g. FreeBSD) do NOT zero on refault after
 * MADV_DONTNEED.  They keep the previous life's bytes instead.  There the
 * recycled body must be cleared on reuse.  ft_clear_recycled_slot does
 * that when this is 0.
 *
 * NOTE: the non-Linux path is provided for correctness.  But FT also
 * depends on Linux-only NUMA syscalls.  So non-Linux support as a whole is
 * incomplete and UNTESTED.
 */
#ifdef __linux__
#define FT_MADV_DONTNEED_ZEROES	1
#else
#define FT_MADV_DONTNEED_ZEROES	0
#endif

/*
 * MAP_NORESERVE: the arena maps are multi-MiB but fault in lazily and stay
 * mostly untouched, so do not reserve swap/commit for them up front.  Under
 * strict overcommit (vm.overcommit_memory=2) reserving the whole range would
 * otherwise fail the mmap even though almost none of it ever becomes resident.
 * Defined to 0 where the platform lacks the flag (then it is a plain map).
 */
#ifndef MAP_NORESERVE
#define MAP_NORESERVE		0
#endif

/*
 * Return 1 if the env var CDS_FT_NUMA_INTERLEAVE=0 is set, 0 otherwise.
 *
 * The variable is a debug override.  It tells the library to skip ALL
 * mbind() calls regardless of group policy.  Placement is then left
 * entirely to whatever the kernel / process policy decides.
 */
static
int ft_interleave_env_forces_skip(void)
{
	static int cached = -1;
	const char *env;
	int v;

	v = uatomic_load(&cached, CMM_RELAXED);
	if (v != -1)
		return v;
	env = urcu_secure_getenv("CDS_FT_NUMA_INTERLEAVE");
	v = (env && env[0] == '0') ? 1 : 0;
	uatomic_store(&cached, v, CMM_RELAXED);
	return v;
}

/*
 * Per-arena Transparent Huge Page (THP) policy for FT allocator mappings.
 *
 * Page size does NOT affect cache-line selection on this hardware:
 *
 *   - The L1 is virtually indexed from the page offset.
 *   - The L2/L3 (and the L3 slice hash) are physically indexed.
 *   - A 2 MiB and a 4 KiB mapping over the *same physical frames* give
 *     identical cache behaviour.  A same-frames split-the-PMD experiment
 *     verified this.
 *
 * So THP is purely a TLB tradeoff.  The caller selects it per arena with
 * @huge.  @huge comes from the cds_ft_optimize attribute of the group or
 * of the external arena.  The default is CDS_FT_OPTIMIZE_THROUGHPUT, which
 * means huge.
 *
 *   huge (THROUGHPUT) -> MADV_HUGEPAGE.  2 MiB pages cut DTLB misses ~1000x;
 *     on the internal node arena (structured descent, reused hot top) this is
 *     measured +7% T1 / +14% T192.  On the external (leaf) arena it is
 *     throughput-neutral but banks DTLB headroom for large tries.  Costs a
 *     ~2 MiB RSS floor per range (a hugepage faults whole on first touch).
 *
 *   !huge (RSS) -> MADV_NOHUGEPAGE.  4 KiB pages, no hugepage floor: a small /
 *     sparse trie faults only what it touches.  Right for many small tries.
 *
 * This is advice only, with no eager populate.  So worker first-touch still
 * places pages on the local NUMA node.  The 2 MiB-granular mbind interleave
 * (ft_apply_interleave) is orthogonal and unaffected.
 */
static
void ft_apply_thp_policy(void *base, size_t size, int huge)
{
	if (huge) {
#ifdef MADV_HUGEPAGE
		(void) madvise(base, size, MADV_HUGEPAGE);
#endif
	} else {
#ifdef MADV_NOHUGEPAGE
		(void) madvise(base, size, MADV_NOHUGEPAGE);
#endif
	}
}

/*
 * Query the calling thread's process-default NUMA policy mode (set by
 * numactl, set_mempolicy(), or libnuma).  Returns one of FT_MPOL_*.
 * Returns FT_MPOL_DEFAULT on query failure (treat as "no policy set").
 */
static
int ft_query_process_mempolicy_mode(void)
{
	int mode = FT_MPOL_DEFAULT;
	long r;

	r = syscall(__NR_get_mempolicy, &mode, NULL, 0UL, NULL, 0UL);
	if (r < 0)
		return FT_MPOL_DEFAULT;
	return mode;
}

/*
 * The process-wide position in the per-2 MiB-chunk node rotation.
 *
 * The rotation used to be per REGION.  It restarted at the first allowed
 * node every time, so every region's first chunk was hard-bound to that
 * one node.  Under a strict MPOL_BIND, a process whose arenas are mostly
 * small piled onto that node.  Arenas are mostly small with many groups,
 * or with node orders that never grow past their first chunk.
 *
 * Measured 2026-09-26 on a 24-node box, with 24 processes creating groups
 * in a loop:
 *
 *   - Node 0 filled up (30 GB) while ~700 GB stayed free on the other
 *     nodes.
 *   - The kernel's policy-constrained OOM killer took processes
 *     machine-wide (a VM included).
 *
 * Each region now reserves a contiguous slice of one shared counter.  So
 * the chunks keep rotating across regions, groups and threads.
 */
static unsigned long ft_interleave_next_chunk;

/*
 * Apply the configured NUMA placement policy to the @size bytes at
 * @base.  There are three policies.  The CDS_FT_NUMA_INTERLEAVE=0 env
 * var forces a skip of all three.
 *
 *   - CDS_FT_NUMA_INTERLEAVE: per-2 MiB-chunk mbind(MPOL_PREFERRED)
 *     round-robin across the calling thread's allowed nodes.  Placing whole
 *     2 MiB spans keeps contiguous virtual ranges node-local, unlike
 *     the kernel's 4 KiB-fine interleave.  The hardware prefetcher and
 *     NUMA locality favour this.  This coarse granularity is the
 *     measured win.  (The page size is a separate choice, see
 *     ft_apply_thp_policy.)  The rotation is PROCESS-WIDE
 *     (ft_interleave_next_chunk): each region takes the next slice of
 *     it, so region after region continues across the nodes.
 *     The policy falls back to whole-region MPOL_INTERLEAVE at native
 *     page granularity in three cases:
 *       - @base isn't 2 MiB-aligned;
 *       - the region is smaller than 2 MiB;
 *       - only one node is allowed.
 *
 *   - CDS_FT_NUMA_LOCAL: single mbind(MPOL_LOCAL) over the whole
 *     region.  Pages allocated within @base land on the local node
 *     of whichever thread first faults each page.  Persists even if
 *     the process policy is set to something else (e.g., interleave-
 *     all under a numactl wrapper).
 *
 *   - CDS_FT_NUMA_DEFAULT: query the process / libnuma policy via
 *     get_mempolicy().  If the process policy is DEFAULT or INTERLEAVE,
 *     treat this group as INTERLEAVE (apply 2 MiB-chunk MPOL_PREFERRED).
 *     For a process INTERLEAVE policy, this gives the kernel's intent a
 *     THP-friendly placement.  For any other process policy
 *     (PREFERRED/BIND/LOCAL), skip mbind and let the kernel honor the
 *     process policy directly.
 */
static
void ft_apply_interleave(void *base, size_t size,
		enum cds_ft_numa_policy policy)
{
	unsigned long nodemask[FT_NODEMASK_LONGS] = { 0 };
	int allowed_nodes[FT_MAX_NUMA_NODES];
	unsigned long any = 0;
	int nr_allowed = 0;
	size_t i, off;
	long r;

	if (ft_interleave_env_forces_skip())
		return;

	if (policy == CDS_FT_NUMA_DEFAULT) {
		/*
		 * Default policy: interleave the FT arenas across the allowed
		 * nodes, UNLESS the caller has expressed an explicit
		 * per-process NUMA preference.  Then honor it: never override
		 * a stated intent.
		 *
		 * Rationale: FT is a shared, read-mostly, random-access
		 * structure.  First-touch placement piles it onto the
		 * builder's node.  Then:
		 *
		 *   - a single memory controller bottlenecks every other
		 *     node's readers;
		 *   - auto-NUMA-balancing thrashes the unbound pages.
		 *
		 * Interleave (an explicit mbind) spreads the bandwidth and
		 * exempts the pages from balancing.
		 *
		 *   MPOL_DEFAULT   (no preference)        -> interleave (good default)
		 *   MPOL_INTERLEAVE(process asked for it) -> interleave, upgraded to
		 *                                            our THP-friendly 2 MiB
		 *                                            granularity
		 *   MPOL_BIND / PREFERRED / LOCAL         -> honor it, leave the region
		 *                                            to the process policy
		 *
		 * The interleave below uses the MEMS_ALLOWED node set, so a cpuset
		 * that restricts nodes is still respected.  Opt out with env
		 * CDS_FT_NUMA_INTERLEAVE=0 or an explicit CDS_FT_NUMA_LOCAL group
		 * policy.
		 */
		int mode = ft_query_process_mempolicy_mode();

		if (mode != FT_MPOL_DEFAULT && mode != FT_MPOL_INTERLEAVE)
			return;
		policy = CDS_FT_NUMA_INTERLEAVE;
	}

	if (policy == CDS_FT_NUMA_LOCAL) {
		/*
		 * MPOL_LOCAL (Linux 3.8+).  Single mbind over the whole
		 * region.  Pages fault local to the thread that touches
		 * them first; if THP is enabled, hugepages allocate
		 * locally too.  No nodemask needed.
		 */
		(void) syscall(__NR_mbind, base, size, FT_MPOL_LOCAL,
				NULL, 0UL, 0);
		return;
	}

	/* CDS_FT_NUMA_INTERLEAVE: per-2 MiB-chunk MPOL_PREFERRED rotation. */
	r = syscall(__NR_get_mempolicy, NULL, nodemask, (unsigned long) FT_MAX_NUMA_NODES,
			NULL, FT_MPOL_F_MEMS_ALLOWED);
	if (r < 0)
		return;
	for (i = 0; i < FT_NODEMASK_LONGS; i++)
		any |= nodemask[i];
	if (!any)
		return;
	/* Enumerate allowed node IDs. */
	for (i = 0; i < FT_MAX_NUMA_NODES; i++) {
		size_t idx = i / FT_NODEMASK_BITS_PER_LONG;
		size_t bit = i % FT_NODEMASK_BITS_PER_LONG;
		if (nodemask[idx] & (1UL << bit))
			allowed_nodes[nr_allowed++] = (int) i;
	}
	/*
	 * Per-2 MiB-chunk MPOL_PREFERRED fast path.  It needs:
	 *
	 *   - 2 MiB alignment;
	 *   - at least one hugepage of room;
	 *   - multiple allowed nodes, for round-robin to do anything useful.
	 *
	 * PREFERRED, not BIND: when the chunk's node is full, the kernel
	 * puts the page on another node.  BIND fails the fault instead,
	 * and the OOM killer runs while other nodes have free memory.
	 * An explicit PREFERRED policy has no MPOL_F_MOF, so
	 * auto-NUMA-balancing does not migrate these pages, as for BIND
	 * and INTERLEAVE.
	 */
	if (nr_allowed > 1 &&
	    ((uintptr_t) base & (FT_HUGEPAGE_SIZE - 1)) == 0 &&
	    size >= FT_HUGEPAGE_SIZE) {
		unsigned long nr_chunks = size / FT_HUGEPAGE_SIZE;
		unsigned long chunk = uatomic_add_return(
			&ft_interleave_next_chunk, nr_chunks) - nr_chunks;

		for (off = 0; off + FT_HUGEPAGE_SIZE <= size;
				off += FT_HUGEPAGE_SIZE, chunk++) {
			unsigned long single[FT_NODEMASK_LONGS] = { 0 };
			int node = allowed_nodes[chunk % (unsigned long) nr_allowed];
			single[node / FT_NODEMASK_BITS_PER_LONG] =
				1UL << (node % FT_NODEMASK_BITS_PER_LONG);
			(void) syscall(__NR_mbind,
				(char *) base + off, FT_HUGEPAGE_SIZE,
				FT_MPOL_PREFERRED, single,
				(unsigned long) FT_MAX_NUMA_NODES, 0);
		}
		/*
		 * Trailing sub-2MB region: spread it across all allowed
		 * nodes at native-page granularity.
		 */
		if (off < size) {
			(void) syscall(__NR_mbind,
				(char *) base + off, size - off,
				FT_MPOL_INTERLEAVE, nodemask,
				(unsigned long) FT_MAX_NUMA_NODES, 0);
		}
		return;
	}
	/* Fallback: whole region INTERLEAVE at native page granularity. */
	(void) syscall(__NR_mbind, base, size, FT_MPOL_INTERLEAVE,
			nodemask, (unsigned long) FT_MAX_NUMA_NODES, 0);
}
#else
static inline void ft_apply_interleave(void *base __attribute__((unused)),
		size_t size __attribute__((unused)),
		enum cds_ft_numa_policy policy __attribute__((unused))) {}
static inline void ft_apply_thp_policy(void *base __attribute__((unused)),
		size_t size __attribute__((unused)),
		int huge __attribute__((unused))) {}
#endif

/*
 * Allocate a fresh superblock big enough to host at least one
 * range of size min_size.  Pages are mmap'd anonymous, so they are
 * lazily zero-initialized on first touch.
 *
 * NUMA placement: if @numa_policy is INTERLEAVE/DEFAULT (and not
 * overridden by CDS_FT_NUMA_INTERLEAVE=0), apply per-2 MiB-chunk
 * mbind(MPOL_PREFERRED) round-robin across the calling thread's allowed
 * NUMA nodes.
 *
 * The 2 MiB granularity keeps each contiguous 2 MiB virtual span on a
 * single node, unlike the kernel's default 4 KiB-fine interleave.  The
 * hardware prefetcher and NUMA locality both favour this.  This coarse
 * interleave is the real measured win.  It is independent of page size.
 *
 * Transparent hugepages are advised ON (MADV_HUGEPAGE) or OFF
 * (MADV_NOHUGEPAGE) according to @huge.  See ft_apply_thp_policy() for
 * the per-arena rationale.
 */
static __attribute__((unused))
struct cds_ft_alloc_superblock *superblock_create(size_t min_size,
		enum cds_ft_numa_policy numa_policy, int huge)
{
	struct cds_ft_alloc_superblock *sb;
	size_t size;
	void *base;

	size = FT_SUPERBLOCK_SIZE > min_size ? FT_SUPERBLOCK_SIZE : min_size;
	/* Round up to page boundary. */
	size = (size + cds_ft_get_page_size() - 1) & ~(cds_ft_get_page_size() - 1);
	base = mmap(NULL, size, PROT_READ | PROT_WRITE,
			MAP_PRIVATE | MAP_ANONYMOUS | MAP_NORESERVE, -1, 0);
	if (base == MAP_FAILED)
		return NULL;
	ft_apply_interleave(base, size, numa_policy);
	ft_apply_thp_policy(base, size, huge);
	sb = malloc(sizeof(*sb));
	if (!sb) {
		munmap(base, size);
		return NULL;
	}
	sb->base = base;
	sb->size = size;
	sb->used = 0;
	return sb;
}

static
void superblock_destroy(struct cds_ft_alloc_superblock *sb)
{
	cds_list_del(&sb->node);
	munmap(sb->base, sb->size);
	free(sb);
}

/*
 * Recycle a previously reclaimed range (both layouts), or return NULL if none
 * is parked on the arena's free list.
 *
 * A recycled range's node body and its metadata after the header page
 * were MADV_DONTNEED'd.  On Linux they re-fault zero on use.  Its header
 * page stays mapped, and the mapping keeps the range's NUMA / THP policy.
 * So reusing it avoids a fresh mmap + re-policy.  Reset the per-range
 * bookkeeping before returning.
 *
 * Caller must hold arena->lock.
 */
static
struct cds_ft_alloc_range *range_recycle(struct cds_ft_alloc_arena *arena)
{
	struct cds_ft_alloc_range *range;

	if (cds_list_empty(&arena->free_ranges))
		return NULL;
	range = cds_list_first_entry(&arena->free_ranges,
			struct cds_ft_alloc_range, node);
	cds_list_del(&range->node);
	arena->nr_free_ranges--;
	range->next_unused = 0;
	range->nr_live = 0;
	range->free_list_head = NULL;
	range->recompact_private = false;
	CDS_INIT_LIST_HEAD(&range->partial_node);
	return range;
}

/*
 * Allocate a fresh range when no recycled range is available.  Two layouts:
 * far-metadata gets its own 2 MiB-aligned mmap; near-metadata carves from the
 * arena's superblock pool (creating a new superblock when the head is
 * exhausted).  Caller must hold arena->lock.
 */
#ifdef FT_FAR_METADATA
static
struct cds_ft_alloc_range *range_create_fresh(struct cds_ft_alloc_arena *arena)
{
	/*
	 * Far-metadata range: a 2 MiB-aligned mmap of its own (over-map +
	 * trim to 2 MiB), not carved from a superblock.
	 *
	 *   - The leading 2 MiB is one dense run of node bodies.
	 *   - The remainder (starting at base + 2 MiB) holds the range
	 *     header + metadata[] array.
	 *
	 * So range == base + 2 MiB.  item->range is (item & ~MASK) + 2 MiB.
	 * The metadata offset is the constant base + 2 MiB.
	 */
	size_t alloc_size = cds_ft_arena_range_alloc_size(arena);
	size_t mapped = (alloc_size + cds_ft_get_page_size() - 1) & ~(cds_ft_get_page_size() - 1);
	size_t raw_size = mapped + FT_FAR_MACRO_SIZE;
	struct cds_ft_alloc_range *range;
	void *raw, *base;
	uintptr_t pre, post;
	int huge = (arena->ft_group->optimize == CDS_FT_OPTIMIZE_THROUGHPUT);

	raw = mmap(NULL, raw_size, PROT_READ | PROT_WRITE,
			MAP_PRIVATE | MAP_ANONYMOUS | MAP_NORESERVE, -1, 0);
	if (raw == MAP_FAILED)
		return NULL;
	base = (void *) (((uintptr_t) raw + FT_FAR_MACRO_MASK) & ~(uintptr_t) FT_FAR_MACRO_MASK);
	pre = (uintptr_t) base - (uintptr_t) raw;
	post = raw_size - pre - mapped;
	if (pre)
		(void) munmap(raw, pre);
	if (post)
		(void) munmap((char *) base + mapped, post);
	ft_apply_interleave(base, mapped, arena->ft_group->numa_policy);
	ft_apply_thp_policy(base, mapped, huge /* internal: group cds_ft_optimize */);
	range = (struct cds_ft_alloc_range *) ((char *) base + FT_FAR_MACRO_SIZE);
	range->arena = arena;
	range->next_unused = 0;
	range->nr_live = 0;
	range->free_list_head = NULL;
	range->recompact_private = false;
	CDS_INIT_LIST_HEAD(&range->partial_node);
	return range;
}
#else
static
struct cds_ft_alloc_range *range_create_fresh(struct cds_ft_alloc_arena *arena)
{
	size_t alloc_size = cds_ft_arena_range_alloc_size(arena);
	size_t alloc_size_aligned = (alloc_size + cds_ft_get_page_size() - 1) & ~(cds_ft_get_page_size() - 1);
	struct cds_ft_alloc_superblock *sb;
	struct cds_ft_alloc_range *range;
	void *ptr;
	int huge = (arena->ft_group->optimize == CDS_FT_OPTIMIZE_THROUGHPUT);

	if (cds_list_empty(&arena->superblocks))
		goto create_sb;
	sb = cds_list_first_entry(&arena->superblocks,
			struct cds_ft_alloc_superblock, node);
	if (sb->used + alloc_size_aligned > sb->size)
		goto create_sb;
	goto carve;
create_sb:
	sb = superblock_create(alloc_size_aligned,
			arena->ft_group->numa_policy, huge);
	if (!sb)
		return NULL;
	cds_list_add(&sb->node, &arena->superblocks);
carve:
	ptr = (char *) sb->base + sb->used;
	sb->used += alloc_size_aligned;
	/* mmap'd anonymous pages are zero-initialized; no memset needed. */
	range = (struct cds_ft_alloc_range *) ((char *) ptr + cds_ft_get_page_size());
	range->arena = arena;
	/* next_unused / nr_live / free_list_head are zero from the fresh mmap. */
	CDS_INIT_LIST_HEAD(&range->partial_node);
	return range;
}
#endif /* FT_FAR_METADATA */

/*
 * Obtain a range for the arena: hand back a recycled range if one is parked,
 * otherwise allocate a fresh one.  Caller must hold arena->lock.
 */
static
struct cds_ft_alloc_range *range_create(struct cds_ft_alloc_arena *arena)
{
	struct cds_ft_alloc_range *range;

	range = range_recycle(arena);
	if (range)
		return range;
	return range_create_fresh(arena);
}

/*
 * Remove a range from the arena's range list.  Default ranges are owned by
 * the superblock (reclaimed at superblock destroy); far-metadata ranges own
 * their 2 MiB macro mmap and unmap it here.  Used at arena teardown for both
 * the live (arena->ranges) and recycled (arena->free_ranges) range lists.
 */
static
void range_destroy(struct cds_ft_alloc_range *range)
{
	cds_list_del(&range->node);
#ifdef FT_FAR_METADATA
	{
		size_t alloc_size = cds_ft_arena_range_alloc_size(range->arena);
		size_t mapped = (alloc_size + cds_ft_get_page_size() - 1) & ~(cds_ft_get_page_size() - 1);

		/* base == range - 2 MiB (items occupy the leading 2 MiB). */
		(void) munmap((char *) range - FT_FAR_MACRO_SIZE, mapped);
	}
#endif
}

/*
 * A far-layout arena parks at most this many drained ranges, and unmaps
 * any further one.  So a burst of range turnover, such as a compaction
 * beside writers, does not keep its peak for good.  A near-layout range is
 * carved from a superblock and cannot be unmapped alone.  It is always
 * parked, with only its header page resident.
 */
#ifndef FT_ARENA_FREE_RANGES_MAX
# define FT_ARENA_FREE_RANGES_MAX	8
#endif

/*
 * The size of one range mapping of @arena, from the start of its node body
 * to its end, rounded up to a page.  The reclaim returns the memory after
 * the header page up to that end, and unmaps a far range with this size.
 */
static
size_t ft_range_mapped_size(const struct cds_ft_alloc_arena *arena)
{
	size_t alloc_size = cds_ft_arena_range_alloc_size(arena);

	return (alloc_size + cds_ft_get_page_size() - 1) &
		~(cds_ft_get_page_size() - 1);
}

#ifdef FT_FAR_METADATA
/*
 * Far ranges munmap'd by ft_arena_reclaim_range, for the tests
 * (_cds_ft_debug_arena_unmaps).  Only the far layout unmaps ranges, so a
 * near build does not define the symbol.
 */
static unsigned long ft_arena_unmaps;

unsigned long _cds_ft_debug_arena_unmaps(void);
unsigned long _cds_ft_debug_arena_unmaps(void)
{
	return uatomic_read(&ft_arena_unmaps);
}
#endif

/*
 * Reclaim a drained range (nr_live == 0, fully bumped).  The caller has
 * already removed its links from arena->ranges and arena->partial_ranges
 * under arena->lock.  The range is unreachable.  So the page-returning
 * syscall runs here OUTSIDE arena->lock, to keep mutator latency bounded.
 *
 * MADV_DONTNEED returns the RAM of the node-body region and of the metadata
 * after the header page.  The range is then parked on arena->free_ranges for
 * range_create to recycle, or unmapped when enough are parked (far layout).
 * The comment in the body gives the reasons.
 */
static
void ft_arena_reclaim_range(struct cds_ft_alloc_arena *arena,
		struct cds_ft_alloc_range *range)
{
	char *body = (char *) range - FT_RANGE_PAGE_UNIT;
	char *meta = (char *) range + cds_ft_get_page_size();
	char *end = body + ft_range_mapped_size(arena);
	bool park;

	/*
	 * Return the node-body region to the OS.  It is the leading
	 * FT_RANGE_PAGE_UNIT, just before the range header.
	 *
	 * Return the metadata after the header page too.  It is a 64-byte
	 * struct cds_ft_metadata_alloc per item: as large as the body for
	 * the smallest items.  Keeping it mapped left about 1.5 MB per
	 * parked range, 1.2 GB after a compaction beside writers (third
	 * review, C-2).  On Linux it re-faults zero, as a fresh mmap does.
	 * A recycled range hands out its slots by bump allocation only.
	 * ft_clear_recycled_slot clears each slot's metadata and bitmap as
	 * it hands it out.  The header page stays: it holds the list linkage
	 * and the arena pointer.  It also keeps the mapping's NUMA / THP
	 * policy in place, so reuse is a syscall-free re-fault.
	 *
	 * The range is parked on free_ranges for range_create to recycle,
	 * up to FT_ARENA_FREE_RANGES_MAX ranges.  Recycling is preferred to
	 * munmap for two reasons:
	 *
	 *   - It avoids the munmap + mmap + re-mbind + re-THP churn that
	 *     range turnover (e.g. recompaction) would otherwise pay.
	 *   - MADV_DONTNEED only takes mmap_lock for read.  munmap takes it
	 *     for write, which stalls other threads' faults.
	 */
	(void) madvise(body, FT_RANGE_PAGE_UNIT, MADV_DONTNEED);
	if (end > meta)
		(void) madvise(meta, (size_t) (end - meta), MADV_DONTNEED);
	pthread_mutex_lock(&arena->lock);
#ifdef FT_FAR_METADATA
	park = arena->nr_free_ranges < FT_ARENA_FREE_RANGES_MAX;
#else
	park = true;
#endif
	if (park) {
		cds_list_add(&range->node, &arena->free_ranges);
		arena->nr_free_ranges++;
	}
	pthread_mutex_unlock(&arena->lock);
#ifdef FT_FAR_METADATA
	/* Unreachable now: it is on no list. */
	if (!park) {
		(void) munmap((char *) range - FT_FAR_MACRO_SIZE,
			ft_range_mapped_size(arena));
		uatomic_inc(&ft_arena_unmaps);
	}
#endif
}

#ifdef DEBUG_COUNTERS
/*
 * DEBUG_COUNTERS-only leak introspection (no public header decl; tests
 * weak-reference it).  Report the internal + compressed node-arena occupancy
 * of @ft's group:
 *
 *   @live_ranges       ranges still backed by RAM (on arena->ranges);
 *   @reclaimed_ranges  ranges whose pages were released via MADV_DONTNEED
 *                      and that are parked on arena->free_ranges;
 *   @internal_items    sum of per-range nr_live for the internal arenas;
 *   @compressed_items  sum of per-range nr_live for the compressed arenas;
 *   @range_bytes       the per-range page unit.
 *
 * Resident node-arena bytes ~= live_ranges * range_bytes.
 *
 * Caller must ensure no concurrent arena mutation: the lists are walked
 * without the arena lock.  It first calls ft_group_cache_shrink(), which
 * does not check its caller.  So it must not run inside a read-side
 * critical section.  The shrink gives
 * the slots of the group's slab caches back to their ranges.  This can
 * reclaim ranges, so a call changes the allocation pattern which
 * follows.
 */
void cds_ft_debug_arena_resident(const struct cds_ft *ft, size_t *live_ranges,
		size_t *reclaimed_ranges, size_t *internal_items,
		size_t *compressed_items, size_t *range_bytes);
void cds_ft_debug_arena_resident(const struct cds_ft *ft, size_t *live_ranges,
		size_t *reclaimed_ranges, size_t *internal_items,
		size_t *compressed_items, size_t *range_bytes)
{
	struct cds_ft_group *group = ft->group;
	size_t lr = 0, rr = 0, internal_li = 0, compressed_li = 0;
	int i;

	/*
	 * A slot in a slab cache or in a batch is free, but counts as live
	 * in its range.
	 */
	ft_group_cache_shrink(group);

	for (i = 0; i <= FT_ALLOC_ORDER_MAX; i++) {
		struct cds_ft_alloc_arena *arenas[2];
		int a;

		arenas[0] = group->arena_order[i];		/* internal */
		arenas[1] = group->compressed_arena_order[i];	/* compressed */
		if (arenas[1] == arenas[0])
			arenas[1] = NULL;	/* shared: avoid double count */
		for (a = 0; a < 2; a++) {
			struct cds_ft_alloc_arena *arena = arenas[a];
			struct cds_ft_alloc_range *r;

			if (arena == NULL)
				continue;
			cds_list_for_each_entry(r, &arena->ranges, node) {
				lr++;
				if (a == 0)
					internal_li += r->nr_live;
				else
					compressed_li += r->nr_live;
			}
			cds_list_for_each_entry(r, &arena->free_ranges, node)
				rr++;
		}
	}
	if (live_ranges)
		*live_ranges = lr;
	if (reclaimed_ranges)
		*reclaimed_ranges = rr;
	if (internal_items)
		*internal_items = internal_li;
	if (compressed_items)
		*compressed_items = compressed_li;
	if (range_bytes)
		*range_bytes = FT_RANGE_PAGE_UNIT;
}
#endif /* DEBUG_COUNTERS */

#ifdef FT_SLAB_CACHE
/* Possible CPUs, read once: the cache array length of every arena. */
static int ft_cache_nr_cpus;

/*
 * Give @arena its per-CPU cache array.  An arena of a CDS_FT_OPTIMIZE_RSS
 * group gets none: a cache keeps free slots, and their ranges, resident.
 * An arena whose cache would hold fewer than FT_SLAB_CACHE_MIN_SLOTS
 * slots gets none either.  If the allocation fails, the arena has no
 * caches.
 */
static
void ft_cache_arena_init(struct cds_ft_alloc_arena *arena)
{
	unsigned int max = FT_SLAB_CACHE_MAX_FREE_BYTES >> arena->item_len_order;
	size_t size;
	int n;

	if (arena->ft_group->optimize == CDS_FT_OPTIMIZE_RSS ||
			max < FT_SLAB_CACHE_MIN_SLOTS)
		return;
	n = uatomic_load(&ft_cache_nr_cpus, CMM_RELAXED);
	if (!n) {
		n = get_possible_cpus_array_len();
		if (n <= 0)
			return;
		uatomic_store(&ft_cache_nr_cpus, n, CMM_RELAXED);
	}
	/* Every CPU reads it: keep it off its neighbours' lines. */
	size = n * sizeof(*arena->cache);
	size = (size + CAA_CACHE_LINE_SIZE - 1) & ~(size_t) (CAA_CACHE_LINE_SIZE - 1);
	if (posix_memalign((void **) &arena->cache, CAA_CACHE_LINE_SIZE, size)) {
		arena->cache = NULL;
		return;
	}
	memset(arena->cache, 0, size);
	arena->nr_cache = n;
	arena->cache_max_slots = max;
}

static
void ft_slab_batch_free_list(struct ft_slab_batch *b)
{
	while (b) {
		struct ft_slab_batch *next = b->next;

		free(b);
		b = next;
	}
}

/*
 * Free the caches of @arena and their batch records, at arena destroy,
 * without giving their slots back.  The ranges are destroyed whole, and
 * the slots go with them.  No free can arrive any more:
 * rcu_barrier runs before the arenas are freed, so no batch callback is
 * pending either.  Nothing at destroy checks that nr_live is 0.  A check
 * of that kind would have to shrink the caches first.
 */
static
void ft_cache_arena_fini(struct cds_ft_alloc_arena *arena)
{
	unsigned int i;

	for (i = 0; i < arena->nr_cache; i++) {
		struct ft_slab_cache *c = arena->cache[i];
		struct ft_slab_batch *b, *tmp;

		if (!c)
			continue;

		free(c->open);
		ft_slab_batch_free_list(c->queued);
		ft_slab_batch_free_list(c->free_batches);
		cds_list_for_each_entry_safe(b, tmp, &c->ready, ready_node)
			free(b);
		pthread_mutex_destroy(&c->lock);
		free(c);
	}
	free(arena->cache);
}
#else
static inline void ft_cache_arena_init(struct cds_ft_alloc_arena *arena __attribute__((unused))) {}
static inline void ft_cache_arena_fini(struct cds_ft_alloc_arena *arena __attribute__((unused))) {}
#endif

static
struct cds_ft_alloc_arena *cds_ft_arena_create(struct cds_ft_group *ft_group,
		const char *arena_name, size_t item_len_order, bool bitmap)
{
	bool cell = arena_name && !strcmp(arena_name, "cds_ft_alloc_cell");
	size_t slot_size = cell ? sizeof(struct ft_cell_meta_alloc) :
		sizeof(struct cds_ft_metadata_alloc);
	struct cds_ft_alloc_arena *arena;
	size_t max_items_per_range;

	if (!uatomic_load(&cds_ft_page_size, CMM_RELAXED))
		uatomic_store(&cds_ft_page_size, urcu_get_page_len(),
				CMM_RELAXED);

	/* Reject page sizes larger than the compile-time maximum. */
	if (cds_ft_get_page_size() > (1UL << FT_MAX_PAGE_ORDER)) {
		errno = EINVAL;
		return NULL;
	}
#ifdef FT_PAGE_SIZE_FIXED
	/*
	 * Architectures that hardcode page_size in the inline helpers
	 * (cds_ft_get_page_size) must match the kernel's reported page
	 * size at runtime.  Reject otherwise -- a mismatch would corrupt
	 * item-to-metadata address derivation on the read-side fast path.
	 */
	if (cds_ft_get_page_size() != FT_PAGE_SIZE_FIXED) {
		errno = EINVAL;
		return NULL;
	}
#endif
	/* item_len must be no larger than cds_ft_page_size. */
	if ((1UL << item_len_order) > cds_ft_get_page_size()) {
		errno = EINVAL;
		return NULL;
	}
#ifdef FT_FAR_METADATA
	/* Items fill the leading 2 MiB; metadata (+ bitmap) live past base+2MiB. */
	max_items_per_range = FT_FAR_MACRO_SIZE >> item_len_order;
	/* Bitmap arenas: header + metadata + bitmap must fit the second 2 MiB. */
	if (bitmap && (sizeof(struct cds_ft_alloc_range) +
			max_items_per_range * (sizeof(struct cds_ft_metadata_alloc) +
				sizeof(struct cds_ft_bitmap)) > FT_FAR_MACRO_SIZE)) {
		errno = EINVAL;
		return NULL;
	}
#else
	max_items_per_range = cds_ft_get_page_size() >> item_len_order;
	/*
	 * A cell range holds only as many cells as fit with their metadata
	 * in the page after the items, after the range header.  The range
	 * then stays two pages.  On LP64 with FT_NEAR_METADATA and 4 KiB
	 * pages, a release build fits 124 cells of 128.  All 128 would
	 * spill the metadata 128 bytes into a third page.
	 */
	if (cell && !bitmap) {
		size_t fit = (cds_ft_get_page_size() -
			sizeof(struct cds_ft_alloc_range)) / slot_size;

		if (fit && fit < max_items_per_range)
			max_items_per_range = fit;
	}
	/* Ensure that range header, metadata array and bitmaps fit in a page. */
	if (bitmap && (sizeof(struct cds_ft_alloc_range) +
			max_items_per_range * (sizeof(struct cds_ft_metadata_alloc) +
				sizeof(struct cds_ft_bitmap)) > cds_ft_get_page_size())) {
		errno = EINVAL;
		return NULL;
	}
#endif
	/* Aligned: the struct keeps its lock off the read-mostly lines. */
	if (posix_memalign((void **) &arena, CAA_CACHE_LINE_SIZE,
			sizeof(struct cds_ft_alloc_arena))) {
		arena = NULL;
		goto error_alloc;
	}
	memset(arena, 0, sizeof(*arena));
	arena->ft_group = ft_group;
	arena->item_len_order = item_len_order;
	arena->max_nr_items_per_range = max_items_per_range;
	arena->slot_size = slot_size;
	arena->core_offset = cell ? offsetof(struct ft_cell_meta_alloc, core) :
		offsetof(struct cds_ft_metadata_alloc, metadata) +
		offsetof(struct cds_ft_metadata, core);
	arena->bitmap = bitmap;
	/*
	 * The dedicated compressed-node arena (speculative groups route
	 * compressed nodes here via cds_ft_alloc_compressed_item).  Lets the
	 * compactor keep relocated compressed nodes in their own private
	 * ranges, separate from internal nodes of the same order.
	 */
	arena->compressed = arena_name &&
		!strcmp(arena_name, "cds_ft_alloc_compressed");
	arena->cell = cell;
	CDS_INIT_LIST_HEAD(&arena->ranges);
	CDS_INIT_LIST_HEAD(&arena->partial_ranges);
	CDS_INIT_LIST_HEAD(&arena->free_ranges);
	CDS_INIT_LIST_HEAD(&arena->superblocks);
	if (arena_name) {
		arena->name = strdup(arena_name);
		if (!arena->name)
			goto error_alloc;
	}
	pthread_mutex_init(&arena->lock, NULL);
	ft_cache_arena_init(arena);
	return arena;

error_alloc:
	free(arena);
	errno = ENOMEM;
	return NULL;
}

static
void cds_ft_arena_destroy(struct cds_ft_alloc_arena *arena)
{
	struct cds_ft_alloc_range *range, *range_tmp;
	struct cds_ft_alloc_superblock *sb, *sb_tmp;

	if (!arena)
		return;
	ft_cache_arena_fini(arena);
	pthread_mutex_destroy(&arena->lock);
	/*
	 * No separate partial_ranges drain is needed.  partial_ranges is an
	 * auxiliary index, linked via range->partial_node.  Every range on
	 * it is simultaneously on arena->ranges, linked via range->node.
	 * So the ranges + free_ranges walks below already free every range.
	 *
	 * The partial_node links are left dangling on teardown.  This is
	 * safe ONLY because partial_ranges is never traversed once the
	 * ranges are freed.  Any future teardown step that walks
	 * partial_ranges must run BEFORE these loops.
	 */
	cds_list_for_each_entry_safe(range, range_tmp, &arena->ranges, node)
		range_destroy(range);
	/*
	 * Reclaimed ranges parked on free_ranges also need teardown:
	 *
	 *   - Far ranges still own their mapping and must be munmap'd.
	 *     range_destroy does so.
	 *   - Near ranges are freed with their superblock below.  So
	 *     range_destroy just unlinks them here.
	 */
	cds_list_for_each_entry_safe(range, range_tmp, &arena->free_ranges, node)
		range_destroy(range);
	cds_list_for_each_entry_safe(sb, sb_tmp, &arena->superblocks, node)
		superblock_destroy(sb);
	free(arena->name);
	free(arena);
}

/*
 * Per-thread recompaction allocation context (NULL except on a thread running
 * cds_ft_compact).  See struct ft_recompact_alloc_ctx and the routing below.
 */
static __thread struct ft_recompact_alloc_ctx *ft_recompact_alloc_tls;

void ft_recompact_alloc_init(struct ft_recompact_alloc_ctx *ctx)
{
	size_t i;

	for (i = 0; i <= FT_ALLOC_ORDER_MAX; i++) {
		ctx->cur[i] = NULL;
		ctx->cur_compressed[i] = NULL;
	}
	ctx->cur_cell = NULL;
	CDS_INIT_LIST_HEAD(&ctx->all);
}

void ft_recompact_alloc_set_active(struct ft_recompact_alloc_ctx *ctx)
{
	ft_recompact_alloc_tls = ctx;
}

/*
 * Can an EMPTY range on @arena's general list be reclaimed?
 *
 * The frontier, the first range on the list, is kept while it still has bump
 * room: the next allocation would bump into it.  Reclaiming it there would
 * make a single node that comes and goes recycle a range each time.  Any other
 * empty range is reclaimed, whether or not its bump pointer reached the end.
 * A compaction leaves such ranges behind: a merged private range is bumped
 * only partway, and the next pass empties it.  Kept, it stays resident until
 * the trie is destroyed.
 *
 * Call with @arena->lock held.
 */
static
bool ft_range_reclaimable(const struct cds_ft_alloc_arena *arena,
		const struct cds_ft_alloc_range *range)
{
	if (range->nr_live)
		return false;
	if (range->next_unused == arena->max_nr_items_per_range)
		return true;
	return cds_list_first_entry(&arena->ranges, struct cds_ft_alloc_range,
			node) != range;
}

/*
 * Unlink an empty range from @arena's general and partial lists, so that
 * ft_arena_reclaim_range can reclaim it after the lock is dropped.  Its
 * freed slots are discarded with it.  Call with @arena->lock held.
 */
static
void ft_range_unlink_for_reclaim(struct cds_ft_alloc_range *range)
{
	if (range->free_list_head)
		cds_list_del(&range->partial_node);
	cds_list_del(&range->node);
}

void ft_recompact_alloc_merge(struct ft_recompact_alloc_ctx *ctx)
{
	struct cds_ft_alloc_range *range, *tmp;

	/*
	 * Splice the private ranges into their arenas' general range lists so
	 * the general allocator sees them.  They hold the densely-relocated
	 * nodes; any free slots (the last, partially-filled range per order)
	 * become reusable through the normal frontier/partial paths.  Clearing
	 * recompact_private makes them ordinary ranges again.
	 */
	cds_list_for_each_entry_safe(range, tmp, &ctx->all, node) {
		struct cds_ft_alloc_arena *arena = range->arena;
		struct cds_ft_alloc_range *prev = NULL;
		bool reclaim = false;

		pthread_mutex_lock(&arena->lock);
		cds_list_del(&range->node);
		/* ft_cache_free reads it without the lock. */
		CMM_STORE_SHARED(range->recompact_private, false);
		if (range->nr_live == 0) {
			/* Drained while private: reclaim it now. */
			reclaim = true;
		} else {
			/*
			 * Prepending makes this range the frontier.  The range
			 * that was the frontier no longer is, so reclaim it if
			 * it is empty.  It emptied while it was the frontier,
			 * and no later free would reclaim it.
			 */
			if (!cds_list_empty(&arena->ranges)) {
				prev = cds_list_first_entry(&arena->ranges,
					struct cds_ft_alloc_range, node);
				if (prev->nr_live)
					prev = NULL;
			}
			cds_list_add(&range->node, &arena->ranges);
			if (prev)
				ft_range_unlink_for_reclaim(prev);
			/*
			 * Slots freed while the range was private were threaded
			 * on its own free list WITHOUT the partial_ranges
			 * listing (see ft_arena_free_locked).  Restore the
			 * "listed iff free_list_head != NULL" invariant, so
			 * that the general allocator can reuse them.
			 */
			if (range->free_list_head)
				cds_list_add(&range->partial_node,
					&arena->partial_ranges);
		}
		pthread_mutex_unlock(&arena->lock);
		if (reclaim)
			ft_arena_reclaim_range(arena, range);
		if (prev)
			ft_arena_reclaim_range(arena, prev);
	}
}

bool cds_ft_metadata_in_recompact_private(struct cds_ft_metadata *metadata)
{
	return CMM_LOAD_SHARED(cds_ft_metadata_to_range(metadata)->recompact_private);
}

bool cds_ft_item_in_recompact_private(void *item)
{
	return CMM_LOAD_SHARED(cds_ft_item_to_range(item)->recompact_private);
}

/*
 * Clear the metadata and the bitmap of a slot which bump allocation hands
 * out.
 *
 * A fresh mmap range presents zeroed metadata + bitmap.  A recycled range
 * may not.  At reclaim, its node body and its metadata after the header
 * page were returned with MADV_DONTNEED (ft_arena_reclaim_range).  Where
 * that zeroes on refault (FT_MADV_DONTNEED_ZEROES), they come back zero.
 * The header page stays mapped: it carries the recycle linkage.  The first
 * metadata[] entries can share that page.  They keep the previous life's
 * contents: the 0xfe poison written on free, or stale counts and
 * occupancy bits.  Where MADV_DONTNEED does not zero, all of metadata[]
 * and the reverse bitmap[] can keep them.
 *
 * Clearing them here makes a bump slot from a recycled range equivalent to
 * one from a fresh range.  The freelist path provides the same guarantee
 * for reused slots.
 *
 * On Linux the node body itself is not touched.  It re-faults zero, after
 * MADV_DONTNEED on a recycled range and from the fresh mmap otherwise.  On
 * platforms where MADV_DONTNEED does not zero on refault, it is cleared
 * explicitly below (see FT_MADV_DONTNEED_ZEROES).
 *
 * alloc_index must be assigned before the bitmap address is derived:
 * cds_ft_metadata_to_item reads it.
 */
static
void ft_clear_recycled_slot(struct cds_ft_alloc_arena *arena,
		struct cds_ft_metadata_alloc *item, size_t item_index)
{
	ft_clear_slot_metadata(arena, item, item_index);
	if (arena->bitmap) {
		void *p = ft_slot_item(arena, item);

		memset(cds_ft_item_to_bitmap(p, arena->item_len_order), 0,
				sizeof(struct cds_ft_bitmap));
	}
	if (!FT_MADV_DONTNEED_ZEROES) {
		/*
		 * Where MADV_DONTNEED does not zero on refault, a recycled
		 * range's node body still holds the previous life's bytes.
		 * Clear it, as the freelist-reuse path does.  Compiled out on
		 * Linux, where the body re-faults zero.
		 */
		void *p = ft_slot_item(arena, item);

		memset(p, 0, 1UL << arena->item_len_order);
	}
}

/*
 * Clear a slot for its next use: its node body, its metadata except
 * alloc_index, and its bitmap.  A slot from a slab cache may be a bump
 * slot, whose alloc_index ft_arena_take_locked just set.  This clear
 * covers all that ft_clear_recycled_slot clears, so it fits both kinds.
 */
static
void ft_clear_reused_slot(struct cds_ft_alloc_arena *arena,
		struct cds_ft_metadata_alloc *fl)
{
	size_t saved_alloc_index = ft_slot_core(arena, fl)->alloc_index;
	void *p = ft_slot_item(arena, fl);

	memset(p, 0, 1U << arena->item_len_order);
	ft_clear_slot_metadata(arena, fl, saved_alloc_index);
	if (arena->bitmap) {
		struct cds_ft_bitmap *bitmap =
			cds_ft_item_to_bitmap(p, arena->item_len_order);

		memset(bitmap, 0, sizeof(struct cds_ft_bitmap));
	}
}

/*
 * Take a slot of @arena and count it live in its range.  Call with
 * @arena->lock held.  The slot is not cleared: the caller clears it after
 * it drops the lock.  *@bump tells which clear it needs.
 *
 * Reuse a freed slot from the most-recently-used range that still has
 * one.  ft_arena_put_locked keeps partial_ranges MRU-ordered, so its head
 * holds the hottest just-freed slot.  This preserves the locality that
 * the former single per-arena freelist provided.  A range sits on
 * partial_ranges exactly while its free_list_head != NULL.  A freed slot
 * kept its alloc_index.
 *
 * With no reusable slot, bump the frontier range.  The frontier is the
 * most recent range, first in the list.  If there is no range, or the
 * frontier has no room left, create a new range and prepend it to the
 * list.  A bump slot gets its alloc_index here.
 *
 * A new range is a recycled one, or else a fresh mapping.  Without
 * @may_grow, do not map a fresh range: set *@need_grow and return NULL.
 * The caller can then give the slots of the slab caches back first (see
 * ft_cache_flush_arena).  Also return NULL when no range can be created.
 */
static
struct cds_ft_metadata_alloc *ft_arena_take_locked(
		struct cds_ft_alloc_arena *arena, bool *bump, bool may_grow,
		bool *need_grow)
{
	struct cds_ft_metadata_alloc *item;
	struct cds_ft_alloc_range *range;
	size_t item_index;

	if (!cds_list_empty(&arena->partial_ranges)) {
		range = cds_list_first_entry(&arena->partial_ranges,
				struct cds_ft_alloc_range, partial_node);
		item = range->free_list_head;
		range->free_list_head = item->free_list_next;
		if (!range->free_list_head)
			cds_list_del(&range->partial_node);
		range->nr_live++;
		*bump = false;
		return item;
	}
	if (cds_list_empty(&arena->ranges))
		goto create_range;
	range = cds_list_first_entry(&arena->ranges, struct cds_ft_alloc_range, node);
	if (range->next_unused + 1 > arena->max_nr_items_per_range)
		goto create_range;
	else
		goto room_left;
create_range:
	if (!may_grow && cds_list_empty(&arena->free_ranges)) {
		*need_grow = true;
		return NULL;
	}
	range = range_create(arena);
	if (!range)
		return NULL;
	/* Add range to head of list. */
	cds_list_add(&range->node, &arena->ranges);
room_left:
	/* First range in list has room left. */
	item_index = range->next_unused++;
	range->nr_live++;
	item = ft_range_slot(arena, range, item_index);
	ft_slot_set_index(arena, item, item_index);
	*bump = true;
	return item;
}

/*
 * Give a slot back to @arena, and count it dead in its range.  If the
 * range is now drained, unlink it for reclaim (see ft_range_reclaimable)
 * and return true.  The slot goes with the range.  The caller must then
 * reclaim the range with ft_arena_reclaim_range, after it drops
 * @arena->lock.  Otherwise, put the slot on its range's free list and
 * return false.
 *
 * The range must not be private to a compaction (see
 * ft_arena_free_locked).
 * Call with @arena->lock held.
 */
static inline
bool ft_arena_put_locked(struct cds_ft_alloc_arena *arena,
		struct cds_ft_alloc_range *range,
		struct cds_ft_metadata_alloc *metadata_alloc)
{
	bool was_empty;

	assert(range->nr_live > 0);
	/* ft_cache_free reads the flag without the lock: check its choice. */
	urcu_assert_debug(!range->recompact_private);
	/* A free repeated at once would link the slot to itself. */
	urcu_assert_debug(range->free_list_head != metadata_alloc);
	range->nr_live--;
	if (ft_range_reclaimable(arena, range)) {
		/*
		 * The range still sits on partial_ranges via its earlier
		 * freed slots (free_list_head != NULL), unless it held a
		 * single item.  Unlink it from both lists under the lock, so
		 * that it is unreachable.
		 */
		ft_range_unlink_for_reclaim(range);
		return true;
	}
	was_empty = (range->free_list_head == NULL);
	metadata_alloc->free_list_next = range->free_list_head;
	range->free_list_head = metadata_alloc;
	/*
	 * Keep partial_ranges MRU-ordered so the next allocation reuses this
	 * hot just-freed slot.  partial_node is on the list iff
	 * free_list_head != NULL: add it if the range had no freed slots
	 * before, otherwise move it to the head.
	 */
	if (was_empty)
		cds_list_add(&range->partial_node, &arena->partial_ranges);
	else
		cds_list_move(&range->partial_node, &arena->partial_ranges);
	return false;
}

/*
 * Free @metadata_alloc to @arena, whether or not its range is private to
 * a compaction.  Return true when the caller must reclaim the range, as
 * ft_arena_put_locked does.  Call with @arena->lock held.
 */
static
bool ft_arena_free_locked(struct cds_ft_alloc_arena *arena,
		struct cds_ft_alloc_range *range,
		struct cds_ft_metadata_alloc *metadata_alloc)
{
	if (caa_unlikely(range->recompact_private)) {
		/*
		 * The range belongs to the private context of an in-flight
		 * compaction.  Two things must not happen:
		 *
		 *  - Unlinking range->node, as the reclaim arm of
		 *    ft_arena_put_locked does.  range->node sits on the
		 *    context's own list (ctx->all).  The compactor thread
		 *    mutates that list under the per-arena locks of OTHER
		 *    arenas.  The unlink would corrupt it.
		 *
		 *  - Pushing the range onto partial_ranges.  Unrelated
		 *    allocations would then land INSIDE the private range.
		 *    cds_ft_metadata_in_recompact_private would misclassify
		 *    them as already-relocated.
		 *
		 * So thread the slot on the range's own free list only.
		 * ft_recompact_alloc_merge restores the partial/reclaim
		 * invariants when the range becomes ordinary.
		 */
		assert(range->nr_live > 0);
		range->nr_live--;
		metadata_alloc->free_list_next = range->free_list_head;
		range->free_list_head = metadata_alloc;
		return false;
	}
	return ft_arena_put_locked(arena, range, metadata_alloc);
}

/* Reclaim each range of @list (linked by range->node), off every lock. */
static inline
void ft_arena_reclaim_list(struct cds_ft_alloc_arena *arena,
		struct cds_list_head *list)
{
	struct cds_ft_alloc_range *range, *tmp;

	cds_list_for_each_entry_safe(range, tmp, list, node) {
		cds_list_del(&range->node);
		ft_arena_reclaim_range(arena, range);
	}
}

#ifdef FT_SLAB_CACHE
/*
 * PER-CPU SLAB CACHES.
 *
 * Each arena has one mutex, @arena->lock.  Writers take it to allocate,
 * and writers and call_rcu workers take it to free.  At 14 writers on
 * 4-byte keys, about half of the acquisitions were contended, and the
 * waits took 45% of the writers' time.  Every acquisition also writes
 * the mutex's cache line, from every CPU.  A spin before the futex sleep
 * did not lower the wait.  The cost is the transfer of the line, not the
 * sleep.
 *
 * So a slab cache, a small stack of free slots, sits in front of the
 * arena on each CPU:
 *  - an allocation pops a slot from its CPU's cache;
 *  - a free pushes the slot to the freeing CPU's cache.  A free which
 *    waits for a grace period first waits in a batch of that cache (see
 *    BATCHED DEFERRED FREES);
 *  - an empty cache takes half its capacity from the arena, and a full
 *    one gives the older half back, each under one hold of
 *    @arena->lock.
 * So @arena->lock is taken about @cache_max_slots / 2 times less often,
 * and each CPU writes mostly its own cache.
 *
 * A cache owns no memory, unlike the rcu-txn descriptor slab
 * (urcu/rcu-txn-slab.h), which owns its memory per CPU.  A cache holds
 * pointers to slots of the arena's ranges, and the ranges keep their
 * accounting.  A free goes to the freeing CPU's cache, not to the CPU
 * which allocated the slot.  That is the cache from which the freeing
 * CPU's writers allocate.
 *
 * A cache has its own lock.  The allocation and free paths only try to
 * take it.  The try fails when another thread holds the lock.  That
 * thread was preempted on this CPU, or it moved to another CPU after it
 * read its CPU number.  The op then uses the arena, as without caches.
 * So a preempted holder never makes another thread wait on a cache.
 * Only the flushes and the debug counts wait for it.  A flush comes
 * from a compaction or from cds_ft_group_cache_shrink.
 * The lock order is the cache's lock, then @arena->lock.  Those waits
 * cannot deadlock as long as:
 *  - a holder of @arena->lock waits on nothing.  It does not wait on a
 *    cache lock, a grace period, or anything a compaction holds;
 *  - a holder of a cache lock waits only on @arena->lock.  It may also
 *    hand a batch to call_rcu (see ft_cache_close_open).  call_rcu
 *    waits for no callback and takes no lock of the FT;
 *  - a flush holds no lock.  The only thing a compaction holds when it
 *    flushes is its claim on the pass (@active_compact), and no holder
 *    of a cache lock or of @arena->lock waits on that claim.
 *    cds_ft_group_cache_shrink holds nothing when it flushes, nor when
 *    it calls rcu_barrier.  So no lock is held while rcu_barrier waits
 *    for the callbacks, which may take @arena->lock.
 *
 * A slot in a cache still counts as live in its range (nr_live), until it
 * goes back to the arena.  So no range with a slot in a cache can drain,
 * be reclaimed or be recycled.  Every reclaim decision reads nr_live under
 * @arena->lock, as without caches.  The cost is memory: a cache holds at
 * most FT_SLAB_CACHE_MAX_FREE_BYTES of free slots, but can keep up to
 * @cache_max_slots ranges resident.  Its reservoir holds free slots too:
 * up to 1.25 times the decaying peak of its queued batches, plus one
 * batch (see THE RESERVOIR).  Each of those slots can keep a range
 * resident as well.  Three things give those slots back:
 *  - before a fresh range is mapped, the arena flushes the caches whose
 *    lock it can take (cds_ft_arena_alloc), so a cached slot is used
 *    before new memory.  The flush also hands the open batches to
 *    call_rcu, so that a later reap or flush can give their slots back.
 *    A cache in use at that moment is skipped, and an ENOMEM can then
 *    come while it holds free slots;
 *  - a compaction flushes the caches of the group when it begins, and
 *    again at its first step.  Until its end, frees bypass the caches
 *    and the batches, and a batch done meanwhile goes to the arena.
 *    The free reads the group's @cache_bypass under the cache's lock.
 *    So a range which the pass empties reaches nr_live 0 and is
 *    reclaimed.  Pops stay on, but an empty cache does not refill.  It
 *    takes no slot from a ready batch either: the flush drained the
 *    reservoir, and a done batch goes to the arena until the end of the
 *    pass.  The pass frees its old nodes with cds_ft_free_item_deferred,
 *    whose
 *    callback never fills a cache.  So those frees reach the arena even
 *    when they run after the pass's end;
 *  - cds_ft_group_cache_shrink flushes the caches and the batches of
 *    the group, waiting for each cache's lock (see BATCHED DEFERRED
 *    FREES).
 * The bypass serves memory only.  Two other rules keep the slots of a
 * compaction's private ranges apart from the caches:
 *  - ft_cache_free and ft_cache_defer check recompact_private, so such
 *    a slot never enters a cache or a batch.  The reap asserts it in
 *    debug builds;
 *  - while ft_recompact_alloc_tls is set, the compaction thread
 *    allocates from its private ranges only, and never pops a cache.
 *
 * A free to the arena writes the free-list link over the slot's parent
 * word.  ft_upwalk_check_parent relies on it to catch a stale reader of
 * a freed node.  So a push writes a link too.
 */

#ifdef FT_SLAB_CACHE_STATS
static struct ft_slab_cache_stats *ft_cache_stats_head;
static unsigned long ft_cache_grow_flushes;
# define FT_CACHE_STAT(c, field, n)	((c)->st->field += (n))

static void ft_cache_stats_report(void) __attribute__((destructor));
static void ft_cache_stats_report(void)
{
	struct ft_slab_cache_stats sum[FT_ALLOC_ORDER_MAX + 1], *st;
	unsigned int nr[FT_ALLOC_ORDER_MAX + 1] = { 0 };
	unsigned int o;

	if (!getenv("FT_SLAB_CACHE_STATS"))
		return;
	memset(sum, 0, sizeof(sum));
	for (st = uatomic_load(&ft_cache_stats_head, CMM_ACQUIRE); st; st = st->next) {
		struct ft_slab_cache_stats *s = &sum[st->order];

		nr[st->order]++;
		s->pop += st->pop;
		s->push += st->push;
		s->refill += st->refill;
		s->refill_slots += st->refill_slots;
		s->ret += st->ret;
		s->ret_slots += st->ret_slots;
		s->busy += uatomic_load(&st->busy, CMM_RELAXED);
		s->batch += st->batch;
		s->reap += st->reap;
		s->take += st->take;
		s->trim += st->trim;
	}
	for (o = 0; o <= FT_ALLOC_ORDER_MAX; o++) {
		struct ft_slab_cache_stats *s = &sum[o];

		if (!nr[o])
			continue;
		fprintf(stderr, "FT_SLAB_CACHE order=%u caches=%u pop=%lu push=%lu refill=%lu refill_slots=%lu ret=%lu ret_slots=%lu busy=%lu batch=%lu reap=%lu take=%lu trim=%lu\n",
			o, nr[o], s->pop, s->push, s->refill, s->refill_slots,
			s->ret, s->ret_slots, s->busy, s->batch, s->reap,
			s->take, s->trim);
	}
	fprintf(stderr, "FT_SLAB_CACHE grow_flushes=%lu\n",
		uatomic_load(&ft_cache_grow_flushes, CMM_RELAXED));
}

static
void ft_cache_stat_grow_flush(struct cds_ft_alloc_arena *arena __attribute__((unused)))
{
	uatomic_inc(&ft_cache_grow_flushes);
}
#else
# define FT_CACHE_STAT(c, field, n)	do { } while (0)
static inline
void ft_cache_stat_grow_flush(struct cds_ft_alloc_arena *arena __attribute__((unused))) {}
#endif

static inline
bool ft_cache_any(struct cds_ft_alloc_arena *arena)
{
	return arena->cache_max_slots != 0;
}

/*
 * Return the cache of the current CPU, and create it on first use.
 * Return NULL when the arena has no caches, when the CPU number is out
 * of range, or when the allocation fails.
 */
static
struct ft_slab_cache *ft_cache_get(struct cds_ft_alloc_arena *arena)
{
	struct ft_slab_cache *c, *old;
	size_t size;
	int cpu;

	if (!arena->cache_max_slots)
		return NULL;
	cpu = urcu_sched_getcpu();
	if (cpu < 0 || (unsigned int) cpu >= arena->nr_cache)
		return NULL;
	c = uatomic_load(&arena->cache[cpu], CMM_ACQUIRE);
	if (caa_likely(c))
		return c;
	size = sizeof(*c) + arena->cache_max_slots * sizeof(c->slot[0]);
	size = (size + CAA_CACHE_LINE_SIZE - 1) & ~(size_t) (CAA_CACHE_LINE_SIZE - 1);
	if (posix_memalign((void **) &c, CAA_CACHE_LINE_SIZE, size))
		return NULL;
	pthread_mutex_init(&c->lock, NULL);
	c->nr = 0;
	c->open = c->queued = c->queued_tail = c->free_batches = NULL;
	CDS_INIT_LIST_HEAD(&c->ready);
	c->nr_queued = c->nr_ready = c->queued_peak = 0;
#ifdef FT_SLAB_CACHE_STATS
	c->st = calloc(1, sizeof(*c->st));
	if (!c->st) {
		pthread_mutex_destroy(&c->lock);
		free(c);
		return NULL;
	}
	c->st->order = arena->item_len_order;
	c->st->cpu = cpu;
#endif
	/* The cmpxchg is fully ordered: it publishes the init. */
	old = uatomic_cmpxchg(&arena->cache[cpu], NULL, c);
	if (old) {
#ifdef FT_SLAB_CACHE_STATS
		free(c->st);
#endif
		pthread_mutex_destroy(&c->lock);
		free(c);
		return old;
	}
#ifdef FT_SLAB_CACHE_STATS
	{
		struct ft_slab_cache_stats *h;

		do {
			h = uatomic_load(&ft_cache_stats_head, CMM_RELAXED);
			c->st->next = h;
		} while (uatomic_cmpxchg(&ft_cache_stats_head, h, c->st) != h);
	}
#endif
	return c;
}

/*
 * Give @n slots back to @arena, under one hold of @arena->lock.  The
 * ranges they drain are added to @reclaim.
 */
static
void ft_cache_return(struct cds_ft_alloc_arena *arena,
		struct cds_ft_metadata_alloc **slot, unsigned int n,
		struct cds_list_head *reclaim)
{
	unsigned int i;

	pthread_mutex_lock(&arena->lock);
	for (i = 0; i < n; i++) {
		struct cds_ft_alloc_range *range =
			ft_slot_range(arena, slot[i]);

		if (ft_arena_put_locked(arena, range, slot[i]))
			cds_list_add(&range->node, reclaim);
	}
	pthread_mutex_unlock(&arena->lock);
}

/*
 * Push @metadata_alloc on @c.  A full cache first gives its older half
 * back to the arena.  Call with @c->lock held.
 */
static
void ft_cache_push_locked(struct cds_ft_alloc_arena *arena,
		struct ft_slab_cache *c,
		struct cds_ft_metadata_alloc *metadata_alloc,
		struct cds_list_head *reclaim)
{
#if defined(DEBUG_RCU) || defined(CONFIG_RCU_DEBUG)
	{
		/*
		 * Catch a double free into this cache.  Both copies would sit
		 * in it, and two pops would hand the slot to two owners.
		 * Without the caches, a double free is caught in two cases
		 * only.  Either it drains the range (the nr_live assert), or
		 * it repeats at once (the free-list head check in
		 * ft_arena_put_locked).  This check sees only this cache.
		 */
		unsigned int i;

		for (i = 0; i < c->nr; i++)
			urcu_assert_debug(c->slot[i] != metadata_alloc);
	}
#endif
	if (c->nr == arena->cache_max_slots) {
		unsigned int half = arena->cache_max_slots / 2;

		ft_cache_return(arena, c->slot, half, reclaim);
		memmove(c->slot, c->slot + half,
			(c->nr - half) * sizeof(c->slot[0]));
		c->nr -= half;
		FT_CACHE_STAT(c, ret, 1);
		FT_CACHE_STAT(c, ret_slots, half);
	}
	/*
	 * Write a free-list link over the parent word (the state word in a
	 * cell's slot), as a free to the arena does.  A stale reader of this slot is then caught (see
	 * PER-CPU SLAB CACHES).  The pop clears the link.
	 */
	metadata_alloc->free_list_next = c->nr ? c->slot[c->nr - 1] :
		metadata_alloc;
	c->slot[c->nr++] = metadata_alloc;
	FT_CACHE_STAT(c, push, 1);
}

/*
 * BATCHED DEFERRED FREES.
 *
 * A free in a trie which is not exclusive must wait for a grace period
 * before its slot is reused.  One call_rcu per slot made the call_rcu
 * worker run one callback per slot.  The worker also freed each slot
 * into the cache of the CPU it ran on.  That CPU is often not the one
 * whose writers allocate the slot again.  The slot then reached those
 * writers only through the arena: 49% of the frees went back to the
 * arena, at 14 writers on 4-byte keys.  Instead,
 * the freeing CPU's cache gathers its frees into a batch of up to
 * FT_SLAB_BATCH slots, the way the rcu-txn engine retires its
 * descriptors (urcu_txn_sw_retire):
 *  - a free adds the slot to the cache's open batch.  It writes nothing
 *    in the slot: readers may still use it;
 *  - a full batch is handed to the group flavor's call_rcu, once;
 *  - the callback only marks the batch done;
 *  - a later alloc or deferred free on that cache reaps the done batch:
 *    it moves the batch to the reservoir (see THE RESERVOIR).  An alloc
 *    which finds the cache empty takes a slot from a ready batch.  It
 *    notes the slot freed (ft_free_note) at that point.
 * So the worker runs one callback per batch, and no slot's cache line
 * moves to the worker's CPU.  And a slot goes back to the cache of the
 * CPU which freed it, where that CPU's writers allocate.
 *
 * The callback runs after the grace period.  It stores @done with
 * release, and the reap loads it with acquire.  So the reap comes after
 * the grace period: every reader of the batch's slots has finished.
 * The store is the callback's last access to the batch.  The call_rcu
 * of liburcu does not touch the rcu_head after the callback returns
 * either.  So the record can be reused, or freed, as soon as its last
 * slot has left it.
 *
 * A batch stays on its CPU until allocs on that CPU take all its slots,
 * a flush gives it back, or the reservoir trims it.  So rcu_barrier
 * alone does not give its slots back:
 *  - an open batch is not handed to call_rcu until it fills;
 *  - a done batch waits on its CPU: on the queue until the next alloc
 *    or deferred free, then in the reservoir.
 * cds_ft_group_cache_shrink hands every open batch to call_rcu, calls
 * rcu_barrier, then flushes.  A flush gives the slots of the done
 * batches back to the arena, not to the cache.
 *
 * A free falls back to one call_rcu for its slot, with
 * cds_ft_free_item_rcu, when the batch cannot take it:
 *  - the CPU has no cache, or another thread holds its lock;
 *  - a compaction is running;
 *  - the slot's range is private to a compaction;
 *  - no memory is left for a batch record.
 */

/*
 * Return the size of a full batch.  It is FT_SLAB_BATCH, or half the
 * cache when that is smaller.  A batch starts its grace period only once
 * it is full.  So for large nodes, whose cache holds few slots, a batch
 * stays within half of the cache's bytes, and fills as soon.
 */
static inline
unsigned int ft_cache_batch_len(struct cds_ft_alloc_arena *arena)
{
	unsigned int half = arena->cache_max_slots / 2;

	return half < FT_SLAB_BATCH ? half : FT_SLAB_BATCH;
}

static
void ft_slab_batch_done(struct rcu_head *head)
{
	struct ft_slab_batch *b = caa_container_of(head,
			struct ft_slab_batch, head);

	/* The last access to @b: its record may be reused once it is empty. */
	uatomic_store(&b->done, 1, CMM_RELEASE);
}

static
void ft_slab_batch_call_rcu(struct cds_ft_alloc_arena *arena,
		struct ft_slab_batch *b)
{
	arena->ft_group->flavor->update_call_rcu(&b->head, ft_slab_batch_done);
}

/*
 * Queue the open batch of @c, if it has one, and hand it to call_rcu.
 * Call with @c->lock held.  The hand-off is under the lock, so every
 * batch on the queue has its callback queued.  So once a flush has
 * taken @c->lock, a later rcu_barrier waits for the callback of every
 * batch which the flush saw.
 */
static
void ft_cache_close_open(struct cds_ft_alloc_arena *arena,
		struct ft_slab_cache *c)
{
	struct ft_slab_batch *b = c->open;

	if (!b)
		return;
	c->open = NULL;
	b->done = 0;
	b->next = NULL;
	if (c->queued_tail)
		c->queued_tail->next = b;
	else
		c->queued = b;
	c->queued_tail = b;
	c->nr_queued++;
	/* The reservoir's bound follows this peak (ft_cache_promote). */
	if (c->nr_queued > c->queued_peak)
		c->queued_peak = c->nr_queued;
	FT_CACHE_STAT(c, batch, 1);
	ft_slab_batch_call_rcu(arena, b);
}

/*
 * Take the oldest batch of @c off its queue if its callback ran.  Return
 * it, or NULL.  Call with @c->lock held.
 */
static
struct ft_slab_batch *ft_cache_pop_done(struct ft_slab_cache *c)
{
	struct ft_slab_batch *b = c->queued;

	if (!b || !uatomic_load(&b->done, CMM_ACQUIRE))
		return NULL;
	c->queued = b->next;
	if (!c->queued)
		c->queued_tail = NULL;
	c->nr_queued--;
	FT_CACHE_STAT(c, reap, 1);
	return b;
}

static
void ft_cache_recycle_batch(struct ft_slab_cache *c, struct ft_slab_batch *b)
{
	b->next = c->free_batches;
	c->free_batches = b;
}

/*
 * Record with ft_free_note that the slot @m of a done batch is free.
 * Call it when @m leaves the batch, for the arena or for an allocation.
 */
static
void ft_cache_batch_slot_note(struct cds_ft_alloc_arena *arena,
		struct cds_ft_metadata_alloc *m)
{
	ft_free_note(ft_slot_core(arena, m));
	/*
	 * ft_cache_defer read recompact_private false, and the
	 * callback's release orders that read before this one.  The
	 * compaction sets the flag only on a range which range_create
	 * just made, before any slot of it is live.  A slot in a batch is
	 * live, so the flag is still false.
	 */
	urcu_assert_debug(!CMM_LOAD_SHARED(
		ft_slot_range(arena, m)->recompact_private));
}

/*
 * Give the slots left in the done batch @b back to the arena.  @b goes
 * on the records to reuse.  Call with @c->lock held.
 */
static
void ft_cache_reap_batch(struct cds_ft_alloc_arena *arena,
		struct ft_slab_cache *c, struct ft_slab_batch *b,
		struct cds_list_head *reclaim)
{
	unsigned int i;

	for (i = 0; i < b->nr; i++)
		ft_cache_batch_slot_note(arena, b->slot[i]);
	if (b->nr) {
		pthread_mutex_lock(&arena->lock);
		for (i = 0; i < b->nr; i++) {
			struct cds_ft_alloc_range *range =
				ft_slot_range(arena, b->slot[i]);

			if (ft_arena_free_locked(arena, range, b->slot[i]))
				cds_list_add(&range->node, reclaim);
		}
		pthread_mutex_unlock(&arena->lock);
	}
	ft_cache_recycle_batch(c, b);
}

/*
 * THE RESERVOIR.  The slots which a CPU frees come back to its cache in
 * bursts, one grace period after the free.  Measured at 14 writers on
 * 4-byte keys (test_urcu_ft, QSBR, FT_SLAB_CACHE_STATS), about 2700
 * slots of one cache waited for their grace period.  The cache holds 128
 * slots.  Pushing them into the cache as they came back overflowed it,
 * and a full cache gives half its slots to the arena.  The cache then ran
 * empty before the next burst.  It refilled from the arena with slots
 * freed on other CPUs.  So about half the slots went through the arena,
 * and took its lock.
 *
 * So a done batch is not pushed into the cache.  It moves to @ready, the
 * reservoir.  An allocation which finds the cache empty takes a slot
 * from the newest ready batch, before it refills from the arena.  The
 * newest was freed last, so it waited the least.  The slots stay in
 * their batch until they are allocated.  Moving them into the cache
 * would copy each slot, for no gain: the cache keeps only the slots
 * freed without a grace period and those of the arena refills.  The
 * reservoir's slots were freed at least a grace period ago, so they are
 * rarely in L2 any more.  The gain is the arena's lock and its per-slot
 * work, not a warmer cache.
 *
 * The bound: the ready and queued batches together stay within 1.25
 * times the peak of the queued batches, plus one batch.  The queued
 * batches are those handed to call_rcu and not yet moved to the
 * reservoir.  The peak decays (see ft_cache_promote).  So the batches of
 * a CPU hold at most a quarter more than at their recent peak, plus one
 * batch.  The reservoir only keeps that memory for longer.  Past the
 * bound, the oldest ready batch goes to the arena.  Take a CPU which
 * frees much more than it allocates.  Once its peak has decayed, it
 * gives its slots back at about the rate it frees them.
 *
 * A batch record whose last slot has left it goes on free_batches, for
 * the next batch of its CPU.  So free_batches can keep as many records
 * as were ever in use at once, about 300 bytes each.  The bound limits
 * that number too.  Every flush frees the records on free_batches: the
 * flush before a fresh range is mapped, and the flushes of a compaction
 * and of cds_ft_group_cache_shrink.  So the shrink gives that memory
 * back as well.
 */

/*
 * Move the done batches at the head of @c's queue to the reservoir.
 * Then decay the peak, and give the oldest ready batches to the arena
 * while the batches exceed the bound.  During a compaction, done batches
 * go to the arena.  Call with @c->lock held.
 */
static
void ft_cache_promote(struct cds_ft_alloc_arena *arena,
		struct ft_slab_cache *c, struct cds_list_head *reclaim)
{
	bool bypass = uatomic_load(&arena->ft_group->cache_bypass,
			CMM_RELAXED);
	struct ft_slab_batch *b;
	unsigned int bound, gap;
	bool popped = false;

	while ((b = ft_cache_pop_done(c))) {
		popped = true;
		if (bypass) {
			ft_cache_reap_batch(arena, c, b, reclaim);
			continue;
		}
		cds_list_add(&b->ready_node, &c->ready);
		c->nr_ready++;
	}
	/*
	 * This decays the peak on each call which moved a done batch.  Done
	 * batches come back in bursts, one per grace period.  So the peak
	 * decays about once per grace period while the CPU frees.  It loses
	 * 1/8 of its gap to @nr_queued, at least 1.  It halves the gap in
	 * about 6 grace periods.  Under a steady load, ft_cache_close_open
	 * raises the peak again.
	 */
	gap = c->queued_peak - c->nr_queued;
	if (popped && gap)
		c->queued_peak -= gap / 8 ? gap / 8 : 1;
	bound = c->queued_peak + c->queued_peak / 4 + 1;
	while (c->nr_ready && c->nr_ready + c->nr_queued > bound) {
		b = cds_list_entry(c->ready.prev, struct ft_slab_batch,
				ready_node);
		cds_list_del(&b->ready_node);
		c->nr_ready--;
		FT_CACHE_STAT(c, trim, 1);
		ft_cache_reap_batch(arena, c, b, reclaim);
	}
}

/*
 * Take a slot from the newest ready batch of @c.  Return NULL when the
 * reservoir is empty.  A batch which gives its last slot goes on the
 * records to reuse.  Call with @c->lock held.
 */
static
struct cds_ft_metadata_alloc *ft_cache_pop_ready(
		struct cds_ft_alloc_arena *arena, struct ft_slab_cache *c)
{
	struct cds_ft_metadata_alloc *m;
	struct ft_slab_batch *b;

	if (cds_list_empty(&c->ready))
		return NULL;
	b = cds_list_entry(c->ready.next, struct ft_slab_batch, ready_node);
	m = b->slot[--b->nr];
	ft_cache_batch_slot_note(arena, m);
	FT_CACHE_STAT(c, take, 1);
	if (!b->nr) {
		cds_list_del(&b->ready_node);
		c->nr_ready--;
		ft_cache_recycle_batch(c, b);
	}
	return m;
}

/*
 * Free @metadata_alloc after a grace period, through the current CPU's
 * open batch (see BATCHED DEFERRED FREES).  Return false when the caller
 * must use one call_rcu for this slot instead.
 */
static
bool ft_cache_defer(struct cds_ft_alloc_arena *arena,
		struct cds_ft_alloc_range *range,
		struct cds_ft_metadata_alloc *metadata_alloc)
{
	struct cds_list_head reclaim;
	struct ft_slab_batch *b;
	struct ft_slab_cache *c;

	/* The slot would go to the arena anyway (see ft_cache_free). */
	if (CMM_LOAD_SHARED(range->recompact_private))
		return false;
	c = ft_cache_get(arena);
	if (!c)
		return false;
	if (pthread_mutex_trylock(&c->lock)) {
#ifdef FT_SLAB_CACHE_STATS
		uatomic_inc(&c->st->busy);
#endif
		return false;
	}
	/*
	 * During a compaction, a batch would keep its slots out of the
	 * arena until a reap.  One call_rcu per slot gives them to the arena
	 * when its grace period ends.
	 */
	if (uatomic_load(&arena->ft_group->cache_bypass, CMM_RELAXED))
		goto fallback;
	b = c->open;
	if (!b) {
		b = c->free_batches;
		if (b)
			c->free_batches = b->next;
		else if (!(b = malloc(sizeof(*b))))
			goto fallback;
		b->nr = 0;
		c->open = b;
	}
	b->slot[b->nr++] = metadata_alloc;
	if (b->nr == ft_cache_batch_len(arena))
		ft_cache_close_open(arena, c);
	CDS_INIT_LIST_HEAD(&reclaim);
	if (c->queued || c->nr_ready)
		ft_cache_promote(arena, c, &reclaim);
	pthread_mutex_unlock(&c->lock);
	ft_arena_reclaim_list(arena, &reclaim);
	return true;

fallback:
	pthread_mutex_unlock(&c->lock);
	return false;
}

/*
 * Allocate a slot from the current CPU's cache, and clear it.  Return
 * NULL when the caller must use the arena instead:
 *  - the CPU has no cache, or another thread holds its lock;
 *  - the cache is empty during a compaction;
 *  - the refill found no slot without mapping a fresh range.
 */
static
struct cds_ft_metadata_alloc *ft_cache_alloc(struct cds_ft_alloc_arena *arena)
{
	struct cds_ft_metadata_alloc *item;
	struct ft_slab_cache *c = ft_cache_get(arena);
	struct cds_list_head reclaim;

	if (!c)
		return NULL;
	if (pthread_mutex_trylock(&c->lock)) {
#ifdef FT_SLAB_CACHE_STATS
		uatomic_inc(&c->st->busy);
#endif
		return NULL;
	}
	CDS_INIT_LIST_HEAD(&reclaim);
	if (c->queued || c->nr_ready)
		ft_cache_promote(arena, c, &reclaim);
	/*
	 * Use the reservoir only when the cache is empty.  The cache is a
	 * stack, and a slot freed without a grace period goes on its top.
	 * That slot is the likeliest to be still in this CPU's L2.
	 */
	if (!c->nr && (item = ft_cache_pop_ready(arena, c)))
		goto found;
	if (!c->nr) {
		unsigned int want = arena->cache_max_slots / 2;
		bool bump, need_grow = false;

		if (uatomic_load(&arena->ft_group->cache_bypass, CMM_RELAXED))
			goto bypass;
		pthread_mutex_lock(&arena->lock);
		while (c->nr < want) {
			item = ft_arena_take_locked(arena, &bump, false,
					&need_grow);
			if (!item)
				break;
			c->slot[c->nr++] = item;
		}
		pthread_mutex_unlock(&arena->lock);
		FT_CACHE_STAT(c, refill, 1);
		FT_CACHE_STAT(c, refill_slots, c->nr);
		if (!c->nr)
			goto bypass;
	}
	item = c->slot[--c->nr];
found:
	FT_CACHE_STAT(c, pop, 1);
	pthread_mutex_unlock(&c->lock);
	ft_arena_reclaim_list(arena, &reclaim);
	ft_clear_reused_slot(arena, item);
	return item;

bypass:
	pthread_mutex_unlock(&c->lock);
	ft_arena_reclaim_list(arena, &reclaim);
	return NULL;
}

/*
 * Free @metadata_alloc into the current CPU's cache.  A full cache first
 * gives its older half back to the arena.  Return false when the caller
 * must free to the arena instead:
 *  - the CPU has no cache, or another thread holds its lock;
 *  - a compaction is running;
 *  - the slot's range is private to a compaction.
 */
static
bool ft_cache_free(struct cds_ft_alloc_arena *arena,
		struct cds_ft_alloc_range *range,
		struct cds_ft_metadata_alloc *metadata_alloc)
{
	struct cds_list_head reclaim;
	struct ft_slab_cache *c;

	/*
	 * A private range's slots must not be handed out to other ops (see
	 * ft_arena_free_locked).  The flag is read without the lock.  The
	 * compaction thread stores it before the range hands out its first
	 * slot, and every free of such a slot comes after that store:
	 *  - the compaction thread frees in program order;
	 *  - any other free follows a sequence of steps.  The node is
	 *    published (release).  A writer unlinks it and calls call_rcu.
	 *    The worker then loads the range header through a dependency.
	 * A herd7 test of that sequence finds no stale read of the flag.  A
	 * new free path which finds slots by address, not through published
	 * pointers, would break that sequence.  In debug builds,
	 * ft_arena_put_locked checks the flag again under the lock.  A stale
	 * true, read after the merge cleared the flag, only sends the free
	 * to the arena.
	 */
	if (CMM_LOAD_SHARED(range->recompact_private))
		return false;
	c = ft_cache_get(arena);
	if (!c)
		return false;
	if (pthread_mutex_trylock(&c->lock)) {
#ifdef FT_SLAB_CACHE_STATS
		uatomic_inc(&c->st->busy);
#endif
		return false;
	}
	if (uatomic_load(&arena->ft_group->cache_bypass, CMM_RELAXED)) {
		pthread_mutex_unlock(&c->lock);
		return false;
	}
	CDS_INIT_LIST_HEAD(&reclaim);
	ft_cache_push_locked(arena, c, metadata_alloc, &reclaim);
	pthread_mutex_unlock(&c->lock);
	ft_arena_reclaim_list(arena, &reclaim);
	return true;
}

/*
 * Give every slot of every cache of @arena back to it, and the slots of
 * every done batch.  With @wait, wait for each cache's lock.  Without
 * it, skip a cache whose lock is held: its holder is using it.  Also
 * hand each open batch to call_rcu.  A later reap or flush, once the
 * batch's callback has run, gives its slots back.  Free the records of
 * the batches emptied here, and those already on free_batches.
 */
static
void ft_cache_flush_arena(struct cds_ft_alloc_arena *arena, bool wait)
{
	struct cds_list_head reclaim;
	struct ft_slab_batch *unused = NULL;
	unsigned int i;

	if (!arena)
		return;
	CDS_INIT_LIST_HEAD(&reclaim);
	for (i = 0; i < arena->nr_cache; i++) {
		struct ft_slab_cache *c =
			uatomic_load(&arena->cache[i], CMM_ACQUIRE);
		struct ft_slab_batch **pb, *b;

		if (!c)
			continue;
		if (wait)
			pthread_mutex_lock(&c->lock);
		else if (pthread_mutex_trylock(&c->lock))
			continue;
		ft_cache_close_open(arena, c);
		/* Every done batch, not only those at the head. */
		c->queued_tail = NULL;
		for (pb = &c->queued; (b = *pb); ) {
			if (!uatomic_load(&b->done, CMM_ACQUIRE)) {
				c->queued_tail = b;
				pb = &b->next;
				continue;
			}
			*pb = b->next;
			c->nr_queued--;
			FT_CACHE_STAT(c, reap, 1);
			ft_cache_reap_batch(arena, c, b, &reclaim);
		}
		while (!cds_list_empty(&c->ready)) {
			b = cds_list_entry(c->ready.next, struct ft_slab_batch,
					ready_node);
			cds_list_del(&b->ready_node);
			c->nr_ready--;
			ft_cache_reap_batch(arena, c, b, &reclaim);
		}
		if (c->nr) {
			ft_cache_return(arena, c->slot, c->nr, &reclaim);
			FT_CACHE_STAT(c, ret, 1);
			FT_CACHE_STAT(c, ret_slots, c->nr);
			c->nr = 0;
		}
		/*
		 * A record on free_batches is no longer in use: its callback
		 * ran, and its last slot has left it (see BATCHED DEFERRED
		 * FREES).  Chain the records to free them after the unlock.
		 */
		while ((b = c->free_batches)) {
			c->free_batches = b->next;
			b->next = unused;
			unused = b;
		}
		pthread_mutex_unlock(&c->lock);
	}
	ft_arena_reclaim_list(arena, &reclaim);
	ft_slab_batch_free_list(unused);
}

/* Flush the caches of every arena of @g, waiting for each cache's lock. */
static
void ft_cache_flush_group(struct cds_ft_group *g)
{
	int i;

	for (i = 0; i <= FT_ALLOC_ORDER_MAX; i++) {
		struct cds_ft_alloc_arena *a =
			uatomic_load(&g->arena_order[i], CMM_ACQUIRE);
		struct cds_ft_alloc_arena *c =
			uatomic_load(&g->compressed_arena_order[i], CMM_ACQUIRE);

		ft_cache_flush_arena(a, true);
		if (c != a)
			ft_cache_flush_arena(c, true);
	}
	ft_cache_flush_arena(uatomic_load(&g->cell_arena, CMM_ACQUIRE), true);
}

void ft_alloc_cache_bypass_begin(struct cds_ft_group *g)
{
	/*
	 * Fully ordered: the new count is visible before the flush takes
	 * the first cache lock.  A free which takes that lock after the
	 * flush then reads the new count.
	 */
	(void) uatomic_add_return(&g->cache_bypass, 1);
	ft_cache_flush_group(g);
}

/*
 * The begin's flush can miss a cache which another thread creates while
 * it runs.  A free into that cache can still read the count as zero, and
 * push a slot: the free's own loads are not fully ordered, and a herd7
 * test of this pattern allows it.  This second flush, at the first step,
 * gives such slots back.  It takes each cache's lock later, when the new
 * count has long been visible, and a free which takes the lock after it
 * reads the new count.  Both flushes serve memory only (see PER-CPU SLAB
 * CACHES): a slot left in a cache keeps its range resident, nothing more.
 */
void ft_alloc_cache_sweep(struct cds_ft_group *g)
{
	ft_cache_flush_group(g);
}

/*
 * Every exit of a compaction must reach this, through cds_ft_compact_end
 * (also from cds_ft_destroy).  An exit which skipped it would leave the
 * group's frees bypassing the caches for good: slower, never unsafe.
 */
void ft_alloc_cache_bypass_end(struct cds_ft_group *g)
{
	(void) uatomic_sub_return(&g->cache_bypass, 1);
}

/*
 * Add the slots in the caches of @arena, and in their batches, to *@nr.
 * Add the batch records the caches hold, in use or not, to *@nr_rec.
 * Return true if @arena uses caches, even if no CPU has created one yet.
 */
static
bool ft_cache_count_arena(struct cds_ft_alloc_arena *arena, long *nr,
		long *nr_rec)
{
	unsigned int i;

	if (!arena || !arena->nr_cache)
		return false;
	for (i = 0; i < arena->nr_cache; i++) {
		struct ft_slab_cache *c =
			uatomic_load(&arena->cache[i], CMM_ACQUIRE);
		struct ft_slab_batch *b;

		if (!c)
			continue;
		pthread_mutex_lock(&c->lock);
		*nr += c->nr;
		if (c->open) {
			*nr += c->open->nr;
			(*nr_rec)++;
		}
		for (b = c->queued; b; b = b->next) {
			*nr += b->nr;
			(*nr_rec)++;
		}
		cds_list_for_each_entry(b, &c->ready, ready_node) {
			*nr += b->nr;
			(*nr_rec)++;
		}
		for (b = c->free_batches; b; b = b->next)
			(*nr_rec)++;
		pthread_mutex_unlock(&c->lock);
	}
	return true;
}

/*
 * Add to *@nr the slots held by the slab caches of @g and by their
 * batches.  Add to *@nr_rec the batch records of those caches.  Return
 * false when no arena of @g uses caches.
 */
static
bool ft_cache_count_group(struct cds_ft_group *g, long *nr, long *nr_rec)
{
	bool found = false;
	int i;

	for (i = 0; i <= FT_ALLOC_ORDER_MAX; i++) {
		struct cds_ft_alloc_arena *a =
			uatomic_load(&g->arena_order[i], CMM_ACQUIRE);
		struct cds_ft_alloc_arena *c =
			uatomic_load(&g->compressed_arena_order[i], CMM_ACQUIRE);

		found |= ft_cache_count_arena(a, nr, nr_rec);
		if (c != a)
			found |= ft_cache_count_arena(c, nr, nr_rec);
	}
	found |= ft_cache_count_arena(uatomic_load(&g->cell_arena,
			CMM_ACQUIRE), nr, nr_rec);
	return found;
}

/*
 * Test hook.  Return the number of slots held by the slab caches of @g
 * and by their batches, or -1 when no arena of @g uses caches.
 */
long _cds_ft_debug_cache_slots(struct cds_ft_group *g);
long _cds_ft_debug_cache_slots(struct cds_ft_group *g)
{
	long nr = 0, nr_rec = 0;

	return ft_cache_count_group(g, &nr, &nr_rec) ? nr : -1;
}

/*
 * Test hook.  Return the number of batch records held by the slab
 * caches of @g, in use or kept for reuse, or -1 when no arena of @g
 * uses caches.
 */
long _cds_ft_debug_cache_records(struct cds_ft_group *g);
long _cds_ft_debug_cache_records(struct cds_ft_group *g)
{
	long nr = 0, nr_rec = 0;

	return ft_cache_count_group(g, &nr, &nr_rec) ? nr_rec : -1;
}
#else
static inline
void ft_cache_stat_grow_flush(struct cds_ft_alloc_arena *arena __attribute__((unused))) {}

static inline
bool ft_cache_any(struct cds_ft_alloc_arena *arena __attribute__((unused)))
{
	return false;
}

static inline
struct cds_ft_metadata_alloc *ft_cache_alloc(struct cds_ft_alloc_arena *arena __attribute__((unused)))
{
	return NULL;
}

static inline
bool ft_cache_free(struct cds_ft_alloc_arena *arena __attribute__((unused)),
		struct cds_ft_alloc_range *range __attribute__((unused)),
		struct cds_ft_metadata_alloc *metadata_alloc __attribute__((unused)))
{
	return false;
}

static void ft_cache_flush_arena(struct cds_ft_alloc_arena *arena __attribute__((unused)),
		bool wait __attribute__((unused))) {}
static inline
bool ft_cache_defer(struct cds_ft_alloc_arena *arena __attribute__((unused)),
		struct cds_ft_alloc_range *range __attribute__((unused)),
		struct cds_ft_metadata_alloc *metadata_alloc __attribute__((unused)))
{
	return false;
}
static void ft_cache_flush_group(struct cds_ft_group *g __attribute__((unused))) {}
void ft_alloc_cache_bypass_begin(struct cds_ft_group *g __attribute__((unused))) {}
void ft_alloc_cache_sweep(struct cds_ft_group *g __attribute__((unused))) {}
void ft_alloc_cache_bypass_end(struct cds_ft_group *g __attribute__((unused))) {}

long _cds_ft_debug_cache_slots(struct cds_ft_group *g);
long _cds_ft_debug_cache_slots(struct cds_ft_group *g __attribute__((unused)))
{
	return -1;
}

long _cds_ft_debug_cache_records(struct cds_ft_group *g);
long _cds_ft_debug_cache_records(struct cds_ft_group *g __attribute__((unused)))
{
	return -1;
}
#endif /* FT_SLAB_CACHE */

/*
 * The first flush hands the open batches to call_rcu.  rcu_barrier waits
 * for their callbacks, and for the per-slot callbacks of the frees which
 * fell back.  The second flush gives the slots of the batches back.
 */
void ft_group_cache_shrink(struct cds_ft_group *ft_group)
{
	ft_cache_flush_group(ft_group);
	ft_group->flavor->barrier();
	ft_cache_flush_group(ft_group);
}

static
struct ft_meta_core *cds_ft_arena_alloc(struct cds_ft_alloc_arena *arena)
{
	struct cds_ft_metadata_alloc *item;
	struct cds_ft_alloc_range *range;
	size_t item_index;
	bool bump, need_grow = false;

	/*
	 * A recompaction context is active on this thread.  Bump-allocate
	 * into a per-order private fresh range.  The range is created
	 * lazily.  It is kept off the arena's general lists until
	 * ft_recompact_alloc_merge splices it in.  So the relocated nodes
	 * pack densely.  Unrelated concurrent allocations on other threads
	 * (ctx == NULL) are unaffected by the path below.
	 */
	{
		struct ft_recompact_alloc_ctx *ctx = ft_recompact_alloc_tls;

		if (caa_unlikely(ctx != NULL)) {
			size_t order = arena->item_len_order;
			/*
			 * Internal, compressed-node and cell arenas may share
			 * item-length orders, but they are distinct arenas.
			 * So keep a separate private current-range for each.
			 * Otherwise items of different kinds at the same
			 * order would share a range.
			 */
			struct cds_ft_alloc_range **curp;

			if (arena->cell)
				curp = &ctx->cur_cell;
			else
			if (arena->compressed)
				curp = &ctx->cur_compressed[order];
			else
				curp = &ctx->cur[order];

			assert(order <= FT_ALLOC_ORDER_MAX);
			pthread_mutex_lock(&arena->lock);
			range = *curp;
			if (!range || range->next_unused ==
					arena->max_nr_items_per_range) {
				range = range_create(arena);
				if (!range) {
					errno = ENOMEM;
					pthread_mutex_unlock(&arena->lock);
					return NULL;
				}
				range->recompact_private = true;
				*curp = range;
				cds_list_add(&range->node, &ctx->all);
			}
			item_index = range->next_unused++;
			range->nr_live++;
			item = ft_range_slot(arena, range, item_index);
			/*
			 * Clear the bump slot: a recycled range's kept-mapped
			 * metadata/bitmap may carry the previous life's contents.
			 * See ft_clear_recycled_slot.
			 */
			ft_clear_recycled_slot(arena, item, item_index);
			pthread_mutex_unlock(&arena->lock);
			return ft_slot_core(arena, item);
		}
	}

	item = ft_cache_alloc(arena);
	if (item)
		return ft_slot_core(arena, item);

	pthread_mutex_lock(&arena->lock);
	item = ft_arena_take_locked(arena, &bump, !ft_cache_any(arena),
			&need_grow);
	pthread_mutex_unlock(&arena->lock);
	if (!item && need_grow) {
		/*
		 * Before a fresh range is mapped, give the free slots of the
		 * caches back: they may be all this arena needs.  Without
		 * this, every cache could keep a distinct range resident
		 * (see PER-CPU SLAB CACHES).
		 */
		ft_cache_flush_arena(arena, false);
		ft_cache_stat_grow_flush(arena);
		pthread_mutex_lock(&arena->lock);
		item = ft_arena_take_locked(arena, &bump, true, &need_grow);
		pthread_mutex_unlock(&arena->lock);
	}
	if (!item) {
		errno = ENOMEM;
		return NULL;
	}
	/*
	 * The slot is counted live, so no other thread reaches it.  Clear
	 * it without the lock.  A bump slot of a recycled range may still
	 * hold the metadata and bitmap of its previous use
	 * (ft_clear_recycled_slot).
	 */
	if (bump)
		ft_clear_recycled_slot(arena, item,
			ft_slot_core(arena, item)->alloc_index);
	else
		ft_clear_reused_slot(arena, item);
	return ft_slot_core(arena, item);
}

#ifdef FEATURE_FT_FAULT_INJECT
/*
 * ☞ Every countdown knob below is also listed in cds_ft_fault_any_armed.
 * Add a new knob there too, or a rekey aborts on the refusal it forces.
 */
/*
 * Test-only allocation fault injection (single-threaded use; compiled out
 * unless FEATURE_FT_FAULT_INJECT).
 *
 * -1 disables.  Arm to N: the next N item allocations succeed and the
 * (N+1)-th returns NULL (simulated -ENOMEM).  Then it auto-disarms.
 *
 * Used to drive mutators through every OOM error path.  Both
 * cds_ft_alloc_item and cds_ft_alloc_compressed_item route here.
 */
long cds_ft_fault_alloc_countdown = -1;
/*
 * Separate fault counter for flip-transaction allocations
 * (ft_flip_txn_create_bounded).  It has the same arm-to-N semantics as the
 * arena counter above, but is independent of it.  Flip-txns are raw malloc,
 * not arena items.  So a test arms THIS to drive the grow-and-abort /
 * pre-reserve commit paths without perturbing the arena-fault tests:
 *
 *   - the ft_ord_cell_flip_try abort;
 *   - the ft_chain_compress_fused / ft_detach_node txn pre-reservation
 *     failure.
 */
long cds_ft_fault_flip_countdown = -1;

/*
 * Test-only per-node LOCK-acquisition fault injection (§9.3).
 * Counts down over these lock takes, and fails the (n+1)-th exactly as a
 * peer holding the node's FT_STATE_LOCK would:
 *  - every single-member take (ft_acquire_member_at, -EAGAIN);
 *  - the re-parent marks and the splice holders of a glue commit
 *    (ft_glue_acquire_reparent_marks, ft_glue_acquire_splice_holders);
 *  - two holder takes of a LOCK_FINE insert (_cds_ft_insert).
 * A multi-member take (ft_dlm_acquire_set) does not count.
 *
 * Why this knob has to exist: many of these takes never meet a peer in a
 * test.  A bulk op has no peer at all, and few tests contend one word.  So
 * every bail path they feed (drop the fresh copy, unlock the members already
 * held, re-descend) would be DEAD CODE that a green soak says nothing about.
 * This makes the acquire fail on demand so those paths are actually executed
 * and the abort boundary (byte-for-byte clean, no leaked lock, no leaked
 * allocation) is tested rather than assumed.
 */
long cds_ft_fault_lock_countdown = -1;

/*
 * Test-only FINAL-COMMIT abort injection for the coherent-rekey merge fold.
 * Counts down over the fold's one commit and forces the (n+1)-th to abort.
 * Under the MCAS engine, a peer that won a raced MW slot aborted it the same
 * way.  Under the single-writer engine, a commit aborts only when a lock was
 * not acquired.
 *
 * Why this knob has to exist is stated as a measurement, not as an argument.
 * The shared-destination merge oracle contends the fold's acquires HARD.
 * Over 71218 merges it took:
 *
 *   - the publish-parent fence miss 62342 times;
 *   - the overlap spine 89 times;
 *   - the commit_edges miss 1079 times;
 *   - THIS exit 0 times.
 *
 * Every acquire sits ahead of the commit.  So a peer that could make the
 * commit lose has already been turned away by one of them.  Real contention
 * therefore does not reach the fold's LONGEST unwind.  That unwind has:
 *
 *   - a fully built cluster;
 *   - both glues;
 *   - the src side's retires;
 *   - every fence still held.
 *
 * Only injection reaches it.
 *
 * It routes through the engine's own unpublished-discard path
 * (@acquire_miss):
 *
 *   - age the handle;
 *   - clear every registered LOCK;
 *   - report ABORT.
 *
 * So the unwind under test is the real one and not a synthesised status.
 */
long cds_ft_fault_commit_countdown = -1;

/*
 * Test-only: when non-zero, cds_ft_fault_commit_countdown latches the
 * engine's sticky out-of-memory mark (ft_txn_reserve_fault) instead of
 * missing an acquire.  The commit then reports MEMORY_ERROR, as after a
 * failed reserve, and the rekey returns CDS_FT_STATUS_MEMORY_ERROR.
 */
int cds_ft_fault_commit_oom;

/* Test-only: see ft-txn-engine.h. */
long cds_ft_fault_plain_late_countdown = -1;

/*
 * Test-only fault injection for ft_flip_txn_reserve, which sizes or
 * grows the record reservation of a flip-txn.  Same arm-to-N semantics
 * as the counters above: the (N+1)-th call fails, as an allocation
 * failure would.  It latches the engine's sticky out-of-memory mark, as
 * a real failure does (ft_txn_reserve_fault).  The arena and flip-txn
 * counters fail other allocations.  So only this knob reaches the bails
 * after a failed ft_flip_txn_reserve_extra, such as the rekey's marks
 * loop.  A call which must also grow the staged release list consults
 * the knob a second time, for that growth
 * (ft_flip_txn_rel_after_reserve).
 */
long cds_ft_fault_reserve_countdown = -1;

/*
 * Test-only fault injection for the collect of the nodes which a rekey
 * merge adopts (ft_rs_adopt_collect).  Same arm-to-N semantics: the
 * (N+1)-th collect fails as its allocation would.
 */
long cds_ft_fault_adopt_countdown = -1;

/*
 * Test-only fault injection for the growth of a flip-txn's lock registry
 * (ft_flip_txn_locks_grow) and of its @covered set
 * (ft_flip_txn_covered_grow).  Only a growth past the current capacity
 * counts, since only that one allocates.  Same arm-to-N semantics: the
 * (N+1)-th growth fails, as malloc() would.  The other knobs fail other
 * allocations.  So only this one reaches the out-of-memory stops of
 * ft_flip_txn_lock_register and ft_flip_txn_cover_member.  It also fails
 * the reservations which pre-size the two arrays
 * (ft_flip_txn_reserve_locks, ft_flip_txn_reserve_lockset).
 */
long cds_ft_fault_lockreg_countdown = -1;

/*
 * Test-only fault injection for the growth of a flip-txn's staged
 * release list (@rel_after, ft_flip_txn_release_after_add).  Same
 * arm-to-N semantics: the (N+1)-th growth fails, as malloc() would.
 * The txn then latches its out-of-memory mark, and its commit reports
 * MEMORY_ERROR.  A pre-reserved txn never reaches this growth.  Its
 * record reservation already sized the list
 * (ft_flip_txn_rel_after_reserve).
 */
long cds_ft_fault_relafter_countdown = -1;

/*
 * Test-only arm-yield counter: the releases which a pre-reserved txn
 * staged past the list's inline floor (FT_FLIP_TXN_FLOOR_REL_AFTER).
 * They fill the room which its record reservation added.  A test reads
 * the counter to show that a txn used that room.
 */
unsigned long cds_ft_fault_relafter_resv_staged;

/*
 * Test-only fault injection for a record_only detach (ft_detach_node)
 * which fails after its junction recompaction.  The real failures there
 * need a peer.  It counts down over the record_only detaches which built
 * a DEL copy, and makes the (N+1)-th return -EAGAIN at once.  The detach
 * then hands the unpublished DEL copy to its caller, which frees it after
 * it destroys its txn.
 */
long cds_ft_fault_detach_copy_countdown = -1;

/*
 * Test-only commit abort for the one-commit of a fresh key
 * (ft_insert_one_commit, reached from cds_ft_insert,
 * cds_ft_insert_unique and cds_ft_insert_replace).  A real abort there
 * needs a peer.  A value N >= 0 lets N of those commits pass and forces
 * the next one to abort, through the engine's own discard path
 * (@acquire_miss).  The knob then resets itself to -1.  The insert's
 * rollback (ft_insert_abort_cb) frees the fresh cluster, and the insert
 * retries without the fault.  cds_ft_fault_replace_countdown also
 * counts the fresh-key commit of cds_ft_insert_replace.
 */
long cds_ft_fault_insert_commit_countdown = -1;

/*
 * Test-only parent-slot disagreement for the key-shorter split
 * (ft_insert_compressed_key_shorter).  A real one needs a peer which
 * re-homes the compressed node between the descent and the recheck.
 * A value N >= 0 lets N of those rechecks pass and forces the next
 * one to disagree.  The knob then resets itself to -1.  The split
 * then frees its fresh cluster, destroys its txn and returns -EAGAIN,
 * and the insert re-descends without the fault.
 */
long cds_ft_fault_key_shorter_slot_countdown = -1;

/*
 * Test-only COMMIT-abort injection for the REPLACE FAMILY:
 *
 *   - _cds_ft_insert_replace's chain + one-commit publishes;
 *   - cds_ft_replace's two HEAD arms.
 *
 * Counts down over those commits and forces the (n+1)-th to abort.
 * Under the MCAS engine, a peer that won a raced MW slot aborted it the same
 * way.  Under the single-writer engine, a commit aborts only when a lock was
 * not acquired.
 *
 * Why this knob has to exist is stated as a measurement, not as an argument.
 * All FIVE of those abort arms run ZERO times across the whole fault-audit
 * suite.  So do the two that the head path already had.  The suite is
 * ft_unit and ft_inv both, with every arm instrumented and counted.  Two
 * reasons compound:
 *
 *   - The replace family was contract-excluded under LOCK_FINE when this
 *     was measured, so no peer raced it.  It has been FINE-concurrent since
 *     aa20b4a9.
 *   - Its commits carry only §4.B GUARDS, never an acquire.  So
 *     cds_ft_fault_lock_countdown, which fails an ACQUIRE, cannot reach
 *     them either.
 *
 * The existing fault sweep drives cds_ft_insert only.  So the arms that
 * decide whether a lost replace is reported as success were, until this
 * knob, unexecutable.
 *
 * It routes through the engine's own unpublished-discard path
 * (@acquire_miss):
 *
 *   - age the handle;
 *   - clear every registered LOCK;
 *   - report ABORT.
 *
 * So what runs is the real unwind and not a synthesised status.
 */
long cds_ft_fault_replace_countdown = -1;

/*
 * Test-only refused-acquire injection for the relocations of
 * cds_ft_compact_step.
 *
 * It refuses the lock-set acquire of ft_node_recompact before the acquire
 * starts, as a point writer beside the step can.  ft_node_recompact then
 * returns -EAGAIN with nothing held and nothing published.  Three variables
 * drive it:
 * - cds_ft_fault_compact_countdown: the number of acquires to let pass
 *   before the first refusal (-1: off);
 * - cds_ft_fault_compact_repeat: the number of acquires then refused in a
 *   row, so that a test can outlast the descent's re-plans;
 * - cds_ft_fault_compact_refused: the number of refusals so far.
 */
long cds_ft_fault_compact_countdown = -1;
long cds_ft_fault_compact_repeat = 1;
unsigned long cds_ft_fault_compact_refused;

/*
 * Test-only: fail the commit of a compaction relocation, of a node or
 * of a cell (ft_compact_fault_commit).
 * - cds_ft_fault_compact_commit_countdown: the number of relocation
 *   commits to let pass before the one which fails (-1: off).  One
 *   commit fails, then the knob turns itself off.
 * - cds_ft_fault_compact_commit_oom: when non-zero, the commit reports
 *   MEMORY_ERROR (the engine's sticky out-of-memory mark) instead of
 *   ABORT (a missed acquire).
 */
long cds_ft_fault_compact_commit_countdown = -1;
int cds_ft_fault_compact_commit_oom;

/*
 * Count of the one-child copies which the rekey canonicalizes, in
 * ft_compress_single_child_if_needed with a record-only glue.  A copy has
 * one child only when the rekey source is a residue.  A residue is a
 * non-root internal with one child and no key.  In skip-compressed mode no
 * known path leaves one (see inv_rekey_from_residue).  So a test reads this
 * count to know whether its run reached the path.
 */
unsigned long cds_ft_cov_rekey_single_canon;

/*
 * Test-only seam hook, called by ft_writer_lock_gp_wait between releasing the
 * FT-wide lock and waiting for the grace period.  A test uses it to park a
 * bulk op at its seam, where point writers may run.
 */
void (*cds_ft_fault_seam_hook)(struct cds_ft *ft);

/*
 * Test-only graft window hook.  A keyed graft takes no bulk gate, so a point
 * writer may change the trie between the graft's unlocked reads and its
 * locks.  The hook is called in those windows, with @stage:
 *  - 0: the descent found a NOSPLIT graft point, and nothing is locked;
 *  - 1: the descent found the compressed node to split, and nothing is
 *    locked;
 *  - 2: a recompaction of any op is about to take its lock set.  For the
 *    NOSPLIT reserve of a graft, the descent found the graft point empty,
 *    and nothing is locked yet.  A test filters on the thread.
 * A test parks the op there, inside its read-side section.
 */
void (*cds_ft_fault_graft_window_hook)(struct cds_ft *ft, int stage);

/*
 * Test-only refused-acquire injection for cds_ft_remove_all.
 *
 * WHY THIS EXISTS.  remove_all's contention arm reports
 * CDS_FT_STATUS_BUSY_ERROR.  Its allocation arm reports MEMORY_ERROR.  No
 * workload reaches the contention arm on its own.  The op requires caller
 * writer-exclusion, so no peer can refuse it a lock-set.  Measured over
 * both suites, its failure tail ran ZERO times in 4,807,509 calls.  So the
 * arm that the fine-grained conversion needs has no other way to run.
 *
 * The injection is scoped to the dynamic extent of remove_all's own detach
 * (ft_removeall_fault_scope_enter/exit), not to a mode.  The plain path of
 * an exclusive trie takes no lock, so the knob has no effect there.  The
 * reason for the scope: 99.95% of its commits go through ft_detach_node,
 * which builds its txn internally.  Measured commits:
 *
 *   - detach: 697,344 of 697,675;
 *   - holder-commit: 101;
 *   - NIL-commit: 7.
 */
long cds_ft_fault_removeall_countdown = -1;

/*
 * Test-only refusal of the merge source unlink.  While it is > 0,
 * ft_merge_unlink_src_subtree decrements it and returns -EAGAIN without
 * calling ft_detach_node.  The source is left unchanged, as after a
 * refused lock.  test_merge_unlink_refusal_bound uses it to reach the
 * bound on the refusals in one op (FT_MERGE_UNLINK_REFUSALS_MAX).  The
 * lock knob cannot reach that bound: it refuses once and disarms itself.
 */
long cds_ft_fault_unlink_refusals;

/*
 * Test-only level-move on the dst descent of a merge.  While it is > 0,
 * each merge attempt decrements it and raises skip_conflict on its dst
 * descent, as a peer chain-merge would.  The knob counts as armed
 * (cds_ft_fault_any_armed), so ft_merge_contended_check lets the merge
 * re-descend.  test_merge_contended_exits uses it: no peer writer runs
 * during a merge, so nothing else reaches that re-descend.
 */
long cds_ft_fault_merge_reanchor;

/*
 * Test-only level-move on the dst descent of a graft.  While it is > 0,
 * each attempt of cds_ft_graft or cds_ft_graft_swap decrements it and
 * raises skip_conflict on its dst descent, as a peer chain-merge would.
 * The knob counts as armed (cds_ft_fault_any_armed).  At rest the
 * descent never takes this exit.  So without the knob, only a race with
 * a peer writer reaches that retry.
 */
long cds_ft_fault_graft_reanchor;

/*
 * Test-only move of the parent of a graft_swap point.  It applies when
 * a graft_swap fuses its content into the compressed parent of the
 * graft point.  While the knob is > 0, each such attempt decrements it.
 * The attempt then finds that parent moved, as if a peer had replaced
 * it.  The knob counts as armed (cds_ft_fault_any_armed).
 */
long cds_ft_fault_graft_swap_fuse;

/*
 * Test-only stale NOSPLIT graft point.  While it is > 0, each graft
 * attempt which reaches the NOSPLIT store decrements it.  The attempt
 * then takes the staleness guard of that store and re-descends, as if
 * a peer had compressed the parent of the graft point.  The knob counts
 * as armed (cds_ft_fault_any_armed).
 * At rest the descent never takes this exit.  So without the knob, only a
 * race with a peer writer reaches that retry.
 */
long cds_ft_fault_graft_nosplit_stale;

/*
 * Test-only stale attach node in a merge.  While it is > 0, each merge
 * attempt which reaches the NOSPLIT store decrements it.  The attempt then
 * takes the exit for a compressed attach node and retries.  The knob
 * counts as armed (cds_ft_fault_any_armed).  No peer writer runs during a
 * merge, so without the knob no test reaches that exit.
 */
long cds_ft_fault_merge_nosplit_stale;

/*
 * Test-only stale attach node in a rekey graft.  While it is > 0, each
 * rekey attempt which reaches the NOSPLIT graft store decrements it.  The
 * attempt then takes the exit for a compressed attach node and retries.
 * The knob counts as armed (cds_ft_fault_any_armed).  No peer writer runs
 * during a rekey, so without the knob no test reaches that exit.
 */
long cds_ft_fault_rekey_nosplit_stale;

/*
 * Test-only allocation failure of the NOSPLIT prepare of a graft.  While
 * it is > 0, each graft attempt which reaches that prepare decrements
 * it.  The graft then fails the prepare with MEMORY_ERROR, without
 * running it.  The node reserve covers the prepare's nodes, so no other
 * knob fails their allocation.  cds_ft_fault_reserve_countdown can fail
 * the prepare from inside (test_graft_nosplit_prepare_inner_oom).  The
 * knob counts as armed (cds_ft_fault_any_armed).
 */
long cds_ft_fault_graft_nosplit_prepare_oom;

/*
 * Coverage of the prepare's own failure: how many times the NOSPLIT
 * prepare of a graft ran and returned MEMORY_ERROR.  A prepare skipped
 * by the knob above did not run, so it is not counted.  A test reads
 * this count to check that its run failed inside the prepare.
 */
unsigned long cds_ft_cov_graft_nosplit_prepare_enomem;

/*
 * Coverage of the txn pre-reserve of a GLUE graft (FT_GRAFT_PREP_GLUE:
 * the key diverges inside a compressed node).  With the ordered list
 * on, the graft creates its src-root retire txn and its run splice txn
 * after the build.  This counts the GLUE grafts which failed either
 * create.  cds_ft_fault_flip_countdown can fail either one.  A test
 * reads this count to check that its run failed there, with a built
 * cluster to free.
 */
unsigned long cds_ft_cov_graft_retire_txn_enomem;

/*
 * Test-only allocation failure of the cell-lock take
 * (ft_cell_lockset_take).  The knob counts the takes which lock at least
 * one cell.  Armed to N, it lets the first N through.  It makes the
 * (N+1)-th return -ENOMEM with nothing taken, then disarms itself.  This
 * is what the take returns when ft_dlm_acquire_set cannot allocate its
 * lock array.  The lock knob cannot reach that path.  It does not count
 * a take through ft_dlm_acquire_set, and it fails with -EAGAIN.
 *
 * The knob is a plain variable, not an atomic.  Arm it only while one
 * thread runs cell takes.
 */
long cds_ft_fault_cell_take_countdown = -1;

/*
 * Coverage of the error paths of the subtree detach (ft_detach_keylen).
 * A test reads them to check that its run reached the path:
 *  - @cds_ft_cov_detach_refusals counts the refused detaches which
 *    re-descend (-EAGAIN);
 *  - @cds_ft_cov_detach_commit_enomem counts the detaches which report
 *    MEMORY_ERROR for a failed allocation at the commit
 *    (FT_COMMIT_ENOMEM).
 */
unsigned long cds_ft_cov_detach_refusals;
unsigned long cds_ft_cov_detach_commit_enomem;

/*
 * Test-only allocation failure of a remove commit.  The knob counts the
 * commits which ft_remove_commit_rec and ft_remove_one_commit run on a
 * flip txn.  It skips a record-only fold into the caller's txn, and a
 * commit with a NULL txn.  Armed to N, it lets the first N through.  The
 * (N+1)-th commit then reports MEMORY_ERROR with nothing installed, and
 * the knob disarms itself.
 *
 * A real commit fails this way when its record set must grow past its
 * reservation and the allocation fails.  The commit latches the same
 * sticky out-of-memory mark (ft_txn_reserve_fault), after its last
 * record.  Latched earlier, the mark would fail the records which
 * follow, and a debug build asserts on a record which fails
 * (__ft_flip_txn_record_tag_ctx).
 *
 * The knob is a plain variable, not an atomic.  Arm it only while one
 * thread runs remove commits.
 */
long cds_ft_fault_remove_commit_countdown = -1;

/*
 * The detach commits which failed with FT_COMMIT_ENOMEM, one counter per
 * commit route of ft_detach_node (enum ft_detach_route).  A test reads
 * them to check which routes its run reached.
 */
unsigned long cds_ft_cov_detach_route_enomem[4];

/*
 * The refused empty-swap detaches of cds_ft_graft_swap which re-descend
 * (-EAGAIN).  See FT_GRAFT_SWAP_REFUSALS_MAX.
 */
unsigned long cds_ft_cov_graft_swap_refusals;

/*
 * Test-only failure of the commit of a graft, merge or graft_swap attach
 * (ft_fault_glue_commit).  The knob counts those commits.  Armed to N, it
 * lets the first N through.  The (N+1)-th commit then fails with nothing
 * installed, and the knob disarms itself.  With
 * @cds_ft_fault_glue_commit_oom set, it fails as a failed allocation
 * (MEMORY_ERROR).  Otherwise it fails as a lock-set miss (ABORT).
 *
 * The knob is a plain variable, not an atomic.  Arm it only while one
 * thread runs these ops.
 */
long cds_ft_fault_glue_commit_countdown = -1;
int cds_ft_fault_glue_commit_oom;

/*
 * The failed attach commits after which the op restored the source
 * content, one counter per route (enum ft_glue_revert_route).  A test
 * reads them to check which routes its run reached.
 */
unsigned long cds_ft_cov_glue_revert[6];

/*
 * Test-only: when set, the same-trie rekey calls it after each failed
 * attempt, with the attempt's return code
 * (ft_rekey_graft_simple_locked).  The attempt has unwound by then.  So
 * the trie must be as it was before the op, and a test compares it
 * there.  This also sees the failures which the retry loop absorbs.
 */
void (*cds_ft_fault_rekey_fail_hook)(struct cds_ft *ft, int ret);

/*
 * The failed commits of a rekey, per route: [0] a graft at a NOSPLIT
 * graft point, [1] a graft at a GLUE graft point, [2] a merge.  The
 * second array counts the same failures per fold mode of the source
 * detach (enum ft_rekey_fold_mode).  A test reads them to check which
 * routes its run reached.
 */
unsigned long cds_ft_cov_rekey_commit_fail[3];
unsigned long cds_ft_cov_rekey_commit_fail_fold[5];

/*
 * The graft-point stores of a rekey which failed for lack of memory.
 */
unsigned long cds_ft_cov_rekey_store_enomem;

/*
 * The rekeys which failed to fill their node reserve.
 */
unsigned long cds_ft_cov_rekey_fill_enomem;

/*
 * The rekey graft attempts which found a compressed attach node.
 */
unsigned long cds_ft_cov_rekey_nosplit_stale;

/*
 * The contended exits of a merge attempt, per exit (enum
 * ft_merge_contended_exit in ft-merge.h).
 */
unsigned long cds_ft_cov_merge_contended[8];

/*
 * The retry exits of cds_ft_graft and cds_ft_graft_swap, per exit (enum
 * ft_graft_retry_exit in ft-graft.h).
 */
unsigned long cds_ft_cov_graft_retry[9];
#endif

#ifdef FEATURE_FT_PROBE_EMPTY_INSERT
/*
 * A/B counters for the born-empty insert candidate (ft-insert.h).  They
 * are reported at exit so that a soak run records BOTH the catch and the
 * bail.  A change that makes the defect vanish while its bail never fires
 * has not fixed anything.  Four already-refuted removal-side candidates
 * were settled by this rule.
 */
unsigned long cds_ft_probe_empty_publish_split;
unsigned long cds_ft_probe_empty_publish_attach;
unsigned long cds_ft_probe_reach_split;
unsigned long cds_ft_probe_reach_attach;

__attribute__((destructor))
static void cds_ft_probe_empty_report(void)
{
	fprintf(stderr, "EMPTYPUB split=%lu attach=%lu (reached split=%lu attach=%lu)\n",
		cds_ft_probe_empty_publish_split,
		cds_ft_probe_empty_publish_attach,
		cds_ft_probe_reach_split, cds_ft_probe_reach_attach);
}
#endif

#ifdef FEATURE_FT_PROBE_GRAFT_SWAP
/*
 * B4 residual probe (ft-graft.h, cds_ft_graft_swap).
 *
 * The oracle inv_graft_swap_shared_dst_nolist dies with this message:
 * "depth 1: internal node N parent mismatch: got (nil)".
 * It means that the extract side re-rooted into @swap_ft a node that is
 * STILL wired into dst at the graft point.
 *
 * Rather than argue about which compare is missing, COUNT the class.  After
 * this op's OWN insert commit reported OK, re-descend to @key.  Ask whether
 * the occupant that this attempt planned to displace is still there.
 * @reoccupy > 0 is the corruption, caught one statement before it is
 * committed.
 */
unsigned long cds_ft_probe_gs_commit_ok;
unsigned long cds_ft_probe_gs_reoccupy;
unsigned long cds_ft_probe_gs_slot_moved;
unsigned long cds_ft_probe_gs_retry;
unsigned long cds_ft_probe_gs_exact;
unsigned long cds_ft_probe_gs_kshort;
unsigned long cds_ft_probe_gs_delegate;
unsigned long cds_ft_probe_gs_fused;
unsigned long cds_ft_probe_gs_ext_child;
/*
 * @torn: the descent's TWO loads of the graft-point slot disagreed.
 *
 *   - Load #1: ft_descent_step sets d->nf from
 *     ft_node_get_nth_reanchor_slot.
 *   - Load #2: ft_graft_swap_descend then does *raw_ret = *d->nfp.
 *
 * The expected-old comes from #2.  The extracted occupant (d->nf) comes
 * from #1.  So a peer that swaps the graft point between the two loads
 * makes the op RATIFY displacing one node while RE-ROOTING another.
 *
 * @alias: swap_ft's root already IS the dst occupant on entry (the downstream
 * double-ownership state).
 *
 * @canon_alias: what we are about to publish equals what we quoted as
 * expected-old.  This is the no-op replace.
 */
unsigned long cds_ft_probe_gs_fuse_pcn;
unsigned long cds_ft_probe_gs_fuse_ccn;
unsigned long cds_ft_probe_gs_fuse_len;
unsigned long cds_ft_probe_gs_fuse_incoh;
unsigned long cds_ft_probe_gs_fuse_incoh_committed;
unsigned long cds_ft_probe_gs_torn;
unsigned long cds_ft_probe_gs_alias;
unsigned long cds_ft_probe_gs_canon_alias;

__attribute__((destructor))
static void cds_ft_probe_gs_report(void)
{
	fprintf(stderr, "GSPROBE commit_ok=%lu reoccupy=%lu slot_moved=%lu "
		"retry=%lu | torn=%lu alias=%lu canon_alias=%lu "
		"| shapes exact=%lu kshort=%lu delegate=%lu "
		"fused=%lu ext_child=%lu | fuse_pcn=%lu fuse_ccn=%lu fuse_len=%lu "
		"fuse_incoh=%lu incoh_committed=%lu\n",
		cds_ft_probe_gs_commit_ok, cds_ft_probe_gs_reoccupy,
		cds_ft_probe_gs_slot_moved, cds_ft_probe_gs_retry,
		cds_ft_probe_gs_torn, cds_ft_probe_gs_alias,
		cds_ft_probe_gs_canon_alias,
		cds_ft_probe_gs_exact, cds_ft_probe_gs_kshort,
		cds_ft_probe_gs_delegate, cds_ft_probe_gs_fused,
		cds_ft_probe_gs_ext_child, cds_ft_probe_gs_fuse_pcn,
		cds_ft_probe_gs_fuse_ccn, cds_ft_probe_gs_fuse_len,
		cds_ft_probe_gs_fuse_incoh,
		cds_ft_probe_gs_fuse_incoh_committed);
}
#endif

#ifdef FEATURE_FT_PROBE_PROMOTE
/*
 * §4.B unguarded external-promote probe.
 *
 * ft_node_replace_ptr's promote arm stores into the LIVE holder when @pub
 * is NULL.  The §4.B guard for that holder sits inside the
 * `pub && pub->armed` branch.  So the pub-less variant mutates before
 * acquiring.
 *
 * @pub is NULL exactly when the ordered list is off.  So the unguarded
 * variant needs a LIST-OFF trie AND a promote.  Counted at the call site;
 * see FT_PROMOTE_PROBE_INC.
 */
unsigned long cds_ft_probe_promote_deferred;
unsigned long cds_ft_probe_promote_immediate;
unsigned long cds_ft_probe_promote_guarded;

__attribute__((destructor))
static void cds_ft_probe_promote_report(void)
{
	fprintf(stderr, "PROMOTEPROBE promotes: deferred=%lu immediate(UNGUARDED)=%lu | §4.B acquire ran=%lu\n",
		cds_ft_probe_promote_deferred, cds_ft_probe_promote_immediate, cds_ft_probe_promote_guarded);
}
#endif

#ifdef FEATURE_FT_FAULT_INJECT

/*
 * Test-only REKEY-coherence second-walk fault injection
 * (automatic under the move gate).  Counts down over coherence checks and
 * forces the (n+1)-th to report a MISS, exactly as a concurrent in-trie
 * rekey that restructured the reader's path would.  The coherence checks
 * are the point lookup's two descents and the relational two-pass.  Both
 * go through ft_rekey_fault_miss().
 *
 * Why this knob has to exist: with no concurrent rekey the two passes
 * always AGREE.  So the coherent lookup's mismatch/retry arm is DEAD CODE,
 * and a green single-threaded soak says nothing about it.  This forces one
 * miss on demand.  The re-descend loop is then actually executed.  It is
 * shown to still return the correct (coherent) result, rather than assumed
 * to.  The forced miss is self-clearing (resets to -1 when it fires), so
 * it cannot livelock the loop.
 */
long cds_ft_fault_rekey_countdown = -1;

bool cds_ft_fault_any_armed(void);

/*
 * Return true when any fault knob is armed.  A rekey then retries a
 * refusal instead of aborting (see FT_REKEY_EAGAIN in ft-rekey.h).  A new
 * knob which can force a refusal or a failed commit must be added here.
 */
bool cds_ft_fault_any_armed(void)
{
	return cds_ft_fault_alloc_countdown >= 0 ||
		cds_ft_fault_flip_countdown >= 0 ||
		cds_ft_fault_lock_countdown >= 0 ||
		cds_ft_fault_commit_countdown >= 0 ||
		cds_ft_fault_reserve_countdown >= 0 ||
		cds_ft_fault_adopt_countdown >= 0 ||
		cds_ft_fault_lockreg_countdown >= 0 ||
		cds_ft_fault_relafter_countdown >= 0 ||
		cds_ft_fault_detach_copy_countdown >= 0 ||
		cds_ft_fault_insert_commit_countdown >= 0 ||
		cds_ft_fault_key_shorter_slot_countdown >= 0 ||
		cds_ft_fault_replace_countdown >= 0 ||
		cds_ft_fault_compact_countdown >= 0 ||
		cds_ft_fault_compact_commit_countdown >= 0 ||
		cds_ft_fault_removeall_countdown >= 0 ||
		cds_ft_fault_unlink_refusals > 0 ||
		cds_ft_fault_merge_reanchor > 0 ||
		cds_ft_fault_graft_reanchor > 0 ||
		cds_ft_fault_graft_swap_fuse > 0 ||
		cds_ft_fault_graft_nosplit_stale > 0 ||
		cds_ft_fault_merge_nosplit_stale > 0 ||
		cds_ft_fault_rekey_nosplit_stale > 0 ||
		cds_ft_fault_graft_nosplit_prepare_oom > 0 ||
		cds_ft_fault_cell_take_countdown >= 0 ||
		cds_ft_fault_remove_commit_countdown >= 0 ||
		cds_ft_fault_glue_commit_countdown >= 0 ||
		cds_ft_fault_rekey_countdown >= 0;
}
#endif

/*
 * Per-thread active node-allocation reserve set (MW §11 drop-mechanics).
 *
 * The reserve is a bulk op's OOM-avoidance pool.  graft / merge /
 * graft_swap pre-fill it while they can still fail cleanly.  Then they
 * ACTIVATE it.  From then on, every cds_ft_alloc_item into the target trie
 * DRAWS from the pool instead of the fallible arena.  So the commit cannot
 * fail mid-way.
 *
 * It is NOT a per-trie field.  That would be safe only while an FT-wide
 * writer lock serialized bulk ops on a trie.  The FT-wide-lock drop removes
 * that serialization.  Two concurrent grafts into one live dst would then
 * both stamp the same field and collide.
 *
 * A reserve is a stack-local owned by ONE op on ONE thread.  So its
 * activation state is naturally THREAD-LOCAL.  Each writer's bulk op owns
 * its reserve, and a peer on the same dst has its own.  There is no shared
 * field and no collision.
 *
 * A single op can activate ONE reserve on TWO tries.  The case is the
 * merge same-trie rekey: dst + the detach product @tmp.  So this is a
 * small array of {trie, reserve} records, not one slot.
 *
 * The old per-trie single-activation invariant was
 * assert(!ft->active_reserve) in activate.  It becomes: a trie is covered
 * by at most one record at a time (asserted).
 *
 * FT_TLS_RESERVE_MAX bounds concurrent activations on one thread (2 today).
 * An overflow asserts, so that a future nesting shape surfaces loudly
 * instead of silently corrupting.
 */
#define FT_TLS_RESERVE_MAX	4
struct ft_tls_reserve_rec {
	const struct cds_ft *ft;
	struct cds_ft_alloc_reserve *r;
};
static __thread struct ft_tls_reserve_rec ft_tls_reserves[FT_TLS_RESERVE_MAX];
static __thread unsigned int ft_tls_reserve_nr;


/* The reserve this thread has activated on @ft, or NULL. */
static inline
struct cds_ft_alloc_reserve *ft_tls_reserve_for(const struct cds_ft *ft)
{
	unsigned int i;

	for (i = 0; i < ft_tls_reserve_nr; i++)
		if (ft_tls_reserves[i].ft == ft)
			return ft_tls_reserves[i].r;
	return NULL;
}

bool cds_ft_alloc_reserve_covers(const struct cds_ft *ft)
{
	return ft_tls_reserve_for(ft) != NULL;
}

static
struct ft_meta_core *cds_ft_alloc_item_from_raw(struct cds_ft *ft,
		struct cds_ft_alloc_arena **arena_p,
		const char *arena_name,
		size_t item_len_order, bool bitmap,
		enum cds_ft_alloc_kind kind)
{
	struct cds_ft_alloc_arena *arena;

	/*
	 * Draw from this thread's active node-allocation reserve for @ft.
	 * The draw sits ABOVE the fault hook and the arena.  So a bulk op
	 * that pre-filled a reserve cannot fail here mid-commit.  The fault
	 * hook only bites during the fill, before the reserve is activated.
	 * Cells are never reserved.
	 *
	 * The reserve set is thread-local.  A peer writer on @ft (or
	 * another trie) has its own.  No synchronization is needed.  The nr
	 * guard keeps the common no-reserve path to a single TLS load.
	 */
	if (kind != CDS_FT_ALLOC_KIND_CELL && ft_tls_reserve_nr) {
		struct cds_ft_alloc_reserve *r = ft_tls_reserve_for(ft);

		if (r) {
			unsigned int *cnt = &r->count[kind][item_len_order];

			if (*cnt)
				return &r->items[kind][item_len_order][--(*cnt)]->core;
#ifndef FEATURE_FT_COMPRESS
			if (kind == CDS_FT_ALLOC_KIND_NODE && r->branch_count
					&& item_len_order == r->branch_order)
				return &r->branch[--r->branch_count]->core;
#endif
			/*
			 * The reserve is active but exhausted for this (kind,
			 * order).  The op's manifest under-counted what it
			 * allocates.
			 *
			 * Surface it in debug.  Otherwise the op would fall
			 * through to a fallible allocation here, and the
			 * reserve's no-fail guarantee would be lost.  The
			 * report names the missing bucket, so a manifest can
			 * be extended to a new shape.  Production falls
			 * through, and degrades to pre-reserve behaviour.
			 *
			 * The report names ONE ATTEMPT's manifest.  An
			 * aborted attempt gives its items back
			 * (ft_alloc_reserve_refund), so a retry loop cannot
			 * walk a bucket down round by round.
			 */
			fprintf(stderr,
				"ft alloc reserve underflow: kind=%d order=%zu\n",
				(int) kind, item_len_order);
			assert(0);
		}
	}

#ifdef FEATURE_FT_FAULT_INJECT
	if (cds_ft_fault_alloc_countdown >= 0) {
		if (cds_ft_fault_alloc_countdown == 0) {
			cds_ft_fault_alloc_countdown = -1;
			errno = ENOMEM;
			return NULL;
		}
		cds_ft_fault_alloc_countdown--;
	}
#endif
	if (!uatomic_load(&cds_ft_page_size, CMM_RELAXED))
		uatomic_store(&cds_ft_page_size, urcu_get_page_len(),
				CMM_RELAXED);
	if ((1UL << item_len_order) > cds_ft_get_page_size()) {
		errno = EINVAL;
		return NULL;
	}
	arena = uatomic_load(arena_p, CMM_ACQUIRE);
	if (caa_unlikely(!arena)) {
		pthread_mutex_lock(&ft->group->arena_lock);
		arena = *arena_p;
		if (!arena) {
			arena = cds_ft_arena_create(ft->group, arena_name, item_len_order, bitmap);
			if (!arena) {
				pthread_mutex_unlock(&ft->group->arena_lock);
				return NULL;
			}
			uatomic_store(arena_p, arena, CMM_RELEASE);
		}
		pthread_mutex_unlock(&ft->group->arena_lock);
	}
	return cds_ft_arena_alloc(arena);
}

/*
 * Every allocation, from the arena or from the thread's reserve, goes
 * through here.  So the read-after-free probe clears its stamp here (see
 * FT_RAF_PROBE).
 */
static
struct ft_meta_core *cds_ft_alloc_item_from(struct cds_ft *ft,
		struct cds_ft_alloc_arena **arena_p,
		const char *arena_name,
		size_t item_len_order, bool bitmap,
		enum cds_ft_alloc_kind kind)
{
	struct ft_meta_core *m = cds_ft_alloc_item_from_raw(ft, arena_p,
			arena_name, item_len_order, bitmap, kind);

#ifdef FT_RAF_PROBE
	if (m)
		uatomic_store(&m->raf_freed, 0UL, CMM_RELAXED);
#endif
	return m;
}

struct cds_ft_metadata *cds_ft_alloc_item(struct cds_ft *ft, size_t item_len_order, bool bitmap)
{
	return ft_core_node(cds_ft_alloc_item_from(ft,
		&ft->group->arena_order[item_len_order],
		"cds_ft_alloc", item_len_order, bitmap,
		CDS_FT_ALLOC_KIND_NODE));
}

/*
 * Allocate a compressed node.
 *
 * A skip-compressed group routes it to a separate arena set.  The
 * compressed-node pages then don't share allocator pages with the
 * internal nodes, which ARE on the cand-mode descent hot path.
 * Compressed nodes are cold for lookup in such a group: the descent
 * never reads compressed-node bodies, only the skip_len high bits.
 *
 * Non-speculative groups can still use this entry point but get the
 * same single-arena-set behavior as cds_ft_alloc_item (caller routes).
 */
__attribute__((visibility("hidden")))
struct cds_ft_metadata *cds_ft_alloc_compressed_item(struct cds_ft *ft,
		size_t item_len_order)
{
	struct cds_ft_alloc_arena **arena_p;

	if (ft->group->speculative)
		arena_p = &ft->group->compressed_arena_order[item_len_order];
	else
		arena_p = &ft->group->arena_order[item_len_order];
	return ft_core_node(cds_ft_alloc_item_from(ft, arena_p,
		ft->group->speculative ? "cds_ft_alloc_compressed" : "cds_ft_alloc",
		item_len_order, false,
		ft->group->speculative ? CDS_FT_ALLOC_KIND_COMPRESSED :
			CDS_FT_ALLOC_KIND_NODE));
}

#if defined(DEBUG_RCU) || defined(CONFIG_RCU_DEBUG)
/*
 * DEBUG BUILDS: STOP ON A CELL RETIRED TWICE.
 *
 * Here a retire is any free of a cell through cds_ft_free_cell*:
 * deferred, at once, or of a cell never published.  A second retire
 * gives the slot back to the allocator again.  The slot can then go to a
 * new cell while readers still reach the old one.
 *
 * The check uses @func of the slot's rcu_head, which nothing touches
 * while the cell is live.  The first retire sets @func from NULL to a
 * marker.  A call_rcu of the slot replaces the marker with its callback,
 * which is not NULL either.  So a second retire finds @func set, and
 * stops the process.  With the cmpxchg, two racing retires cannot both
 * find NULL.  The allocation of the slot clears @func, so a retire after
 * the slot was allocated again is not caught.
 */
#define FT_CELL_RETIRED_MARK	((void (*)(struct rcu_head *)) 0x1UL)

static
struct ft_cell_meta_alloc *ft_cell_core_slot(struct ft_meta_core *core)
{
	return caa_container_of(core, struct ft_cell_meta_alloc, core);
}

static
void ft_cell_retire_check(struct ft_meta_core *core, const char *site,
		const void *caller)
{
	struct ft_cell_meta_alloc *slot = ft_cell_core_slot(core);
	void (*old)(struct rcu_head *);

	old = uatomic_cmpxchg(&slot->rcu_head.func, NULL,
		FT_CELL_RETIRED_MARK);
	if (caa_unlikely(old)) {
		fprintf(stderr, "[Fatal] FT CELL RETIRED TWICE: cell %p "
			"(slot %p) in %s called from %p, rcu_head.func %p\n",
			ft_core_item(core), (void *) slot, site, caller,
			(void *) (uintptr_t) old);
		fflush(stderr);
		abort();
	}
}

static
void ft_cell_retire_clear(struct ft_meta_core *core)
{
	uatomic_set(&ft_cell_core_slot(core)->rcu_head.func, NULL);
}
#else
static inline
void ft_cell_retire_check(struct ft_meta_core *core __attribute__((unused)),
		const char *site __attribute__((unused)),
		const void *caller __attribute__((unused)))
{
}

static inline
void ft_cell_retire_clear(struct ft_meta_core *core __attribute__((unused)))
{
}
#endif

/*
 * Allocate an ordinal cell from the group's dedicated cell arena.
 *
 * The uniform 32 B cells then pack contiguously in their own item region.
 * This is the dense stride that cds_ft_compact relocates them into.  Cells
 * are never mixed with the internal-node or compressed-node arenas.
 */
__attribute__((visibility("hidden")))
void *cds_ft_alloc_cell_item(struct cds_ft *ft)
{
	struct ft_meta_core *core;

	core = cds_ft_alloc_item_from(ft, &ft->group->cell_arena,
		"cds_ft_alloc_cell", FT_ORD_CELL_ALLOC_ORDER, false,
		CDS_FT_ALLOC_KIND_CELL);
	if (!core)
		return NULL;
	/* Every allocation path sets the kind (ft_slot_set_index). */
	urcu_assert_debug(core->kind == FT_META_KIND_CELL);
	ft_cell_retire_clear(core);
	return ft_core_item(core);
}

/*
 * Record the free of @metadata in the non-owner-clear detector
 * (FT_DT_NOTE_FREED) and in the item_reclaim trace event.  Every route
 * which gives a slot back must call this function.  A slot goes back to
 * an arena or a cache, or from a ready batch straight to an allocation.
 * ft_do_free_item calls it for the direct frees, the call_rcu callbacks
 * and the arena drain's bulk reclaim.  ft_cache_batch_slot_note calls it
 * for the slots of the batches.  Do not move
 * it to the wrappers (cds_ft_free_item and its siblings): they miss
 * those routes.
 *
 * The non-owner-clear table is keyed by ADDRESS.  A free which the table
 * does not see leaves a stale "held by tid T" against the slot.  When
 * the allocator hands the slot out again, the next legitimate take of
 * the NEW item reads as a steal.
 */
static
void ft_free_note(struct ft_meta_core *core __attribute__((unused)))
{
	FT_DT_NOTE_FREED(core);

#ifdef FT_ENABLE_TRACING
	/*
	 * THE push itself.  It is keyed on the ITEM pointer, to match
	 * item_alloc / item_free.  @via 0 means that no site set it: a
	 * call_rcu callback, or the reap of a batch.
	 */
	FT_TP(item_reclaim, ft_core_item(core),
		(unsigned int) (ft_dbg_free_via ? ft_dbg_free_via
					: FT_DBG_VIA_RCU));
#endif
}

/*
 * Free @metadata now.  The call_rcu callbacks and the exclusive-mode
 * fast path share this body.  It poisons the slot (FT_IMMEDIATE_FREE
 * testing mode), or returns the slot to the current CPU's slab cache or
 * to the arena.  With @may_cache false, the slot goes to the arena (see
 * cds_ft_free_item_deferred for why).
 */
static
void ft_do_free_item(struct ft_meta_core *core,
		bool may_cache __attribute__((unused)))
{
	ft_free_note(core);

	struct cds_ft_metadata_alloc *metadata_alloc = ft_core_slot(core);


#ifdef FT_IMMEDIATE_FREE
	/*
	 * Immediate-free testing mode: poison metadata and node data
	 * so any subsequent access crashes deterministically and the
	 * slot is never reused.  See cds_ft_free_item() docstring for
	 * the safety constraints.
	 */
	{
		struct cds_ft_alloc_range *range = ft_core_range(core);
		struct cds_ft_alloc_arena *arena = range->arena;
		size_t item_len = 1UL << arena->item_len_order;
		void *item = ft_core_item(core);

#ifdef FT_RAF_PROBE
		unsigned long raf = core->raf_freed;
#endif

		/* Single-threaded testing mode: no arena->lock needed. */
		assert(range->nr_live > 0);
		range->nr_live--;
		memset(item, 0xfe, item_len);
		memset(metadata_alloc, 0xfe, arena->slot_size);
#ifdef FT_RAF_PROBE
		/* Keep the probe's stamp, so a read is still reported. */
		core->raf_freed = raf;
#endif
	}
#else
	{
		struct cds_ft_alloc_range *range = ft_core_range(core);
		struct cds_ft_alloc_arena *arena = range->arena;
		bool reclaim;

		if (may_cache && ft_cache_free(arena, range, metadata_alloc))
			return;
		pthread_mutex_lock(&arena->lock);
		reclaim = ft_arena_free_locked(arena, range, metadata_alloc);
		pthread_mutex_unlock(&arena->lock);
		if (reclaim)
			ft_arena_reclaim_range(arena, range);
	}
#endif
}

static
void cds_ft_do_free_item(struct ft_meta_core *core)
{
	ft_do_free_item(core, true);
}

/*
 * Node-allocation reserve.  See struct cds_ft_alloc_reserve and the API
 * docstrings in fractal-trie-internal.h.
 *
 * The fill uses the low-level alloc entries (cds_ft_alloc_item /
 * cds_ft_alloc_compressed_item).  So the items are NOT leak-counted here:
 * the count lives in alloc_cds_ft_node.  This keeps the debug node
 * accounting balanced:
 *  - a drawn-and-used item is counted once, in alloc_cds_ft_node;
 *  - a drained (unused) item is freed uncounted.
 */
int cds_ft_alloc_reserve_add(struct cds_ft *ft, struct cds_ft_alloc_reserve *r,
		enum cds_ft_alloc_kind kind, size_t item_len_order, bool bitmap,
		unsigned int n)
{
	unsigned int i;

	assert(kind == CDS_FT_ALLOC_KIND_NODE ||
		kind == CDS_FT_ALLOC_KIND_COMPRESSED);
	assert(item_len_order <= FT_ALLOC_ORDER_MAX);
	/* Fill before activate: these are real (fallible) allocations. */
	assert(!ft_tls_reserve_for(ft));
	assert(r->count[kind][item_len_order] + n <= CDS_FT_ALLOC_RESERVE_CAP);
	for (i = 0; i < n; i++) {
		struct cds_ft_metadata *m;

		if (kind == CDS_FT_ALLOC_KIND_COMPRESSED)
			m = cds_ft_alloc_compressed_item(ft, item_len_order);
		else
			m = cds_ft_alloc_item(ft, item_len_order, bitmap);
		if (!m)
			return -ENOMEM;
		r->items[kind][item_len_order][r->count[kind][item_len_order]++] = m;
	}
	return 0;
}

#ifndef FEATURE_FT_COMPRESS
int cds_ft_alloc_reserve_add_branch(struct cds_ft *ft,
		struct cds_ft_alloc_reserve *r, size_t item_len_order, bool bitmap,
		unsigned int n)
{
	unsigned int i;

	assert(item_len_order <= FT_ALLOC_ORDER_MAX);
	assert(!ft_tls_reserve_for(ft));
	assert(!r->branch_count || r->branch_order == item_len_order);
	assert(r->branch_count + n <= CDS_FT_ALLOC_RESERVE_BRANCH_CAP);
	r->branch_order = item_len_order;
	for (i = 0; i < n; i++) {
		struct cds_ft_metadata *m;

		m = cds_ft_alloc_item(ft, item_len_order, bitmap);
		if (!m)
			return -ENOMEM;
		r->branch[r->branch_count++] = m;
	}
	return 0;
}
#endif

void cds_ft_alloc_reserve_activate(struct cds_ft *ft,
		struct cds_ft_alloc_reserve *r)
{
	assert(!ft_tls_reserve_for(ft));	/* a trie: activated at most once */
	assert(ft_tls_reserve_nr < FT_TLS_RESERVE_MAX);
	ft_tls_reserves[ft_tls_reserve_nr].ft = ft;
	ft_tls_reserves[ft_tls_reserve_nr].r = r;
	ft_tls_reserve_nr++;
}

void cds_ft_alloc_reserve_deactivate(struct cds_ft *ft)
{
	unsigned int i;

	for (i = 0; i < ft_tls_reserve_nr; i++) {
		if (ft_tls_reserves[i].ft == ft) {
			/* Order-independent removal (dst/tmp deactivate in any order). */
			ft_tls_reserves[i] = ft_tls_reserves[--ft_tls_reserve_nr];
			ft_tls_reserves[ft_tls_reserve_nr].ft = NULL;
			ft_tls_reserves[ft_tls_reserve_nr].r = NULL;
			return;
		}
	}
	assert(0);	/* deactivate without a matching activate */
}

#ifdef FT_ENABLE_TRACING
/* The fast-stop flag itself; see FT_TRACE_FREEZE in fractal-trie-trace.h. */
int ft_trace_frozen;
#endif

#ifdef FT_ENABLE_TRACING
/*
 * The reclaim ROUTE, so ft_do_free_item can say which path pushed an item
 * back on the freelist.  Normally maintained by FT_DEBUG_CLIMB_AUDIT; tracing
 * needs it independently, and the two must not define it twice.
 */
__thread unsigned long ft_dbg_free_via;
#endif


void cds_ft_alloc_reserve_drain(struct cds_ft *ft,
		struct cds_ft_alloc_reserve *r)
{
	unsigned int k, o, i;

	assert(!ft_tls_reserve_for(ft));	/* deactivate before drain */
	(void) ft;
#ifdef FT_ENABLE_TRACING
	ft_dbg_free_via = FT_DBG_VIA_DRAIN;
#endif
	for (k = 0; k < CDS_FT_ALLOC_RESERVE_NR_KIND; k++) {
		for (o = 0; o <= FT_ALLOC_ORDER_MAX; o++) {
			for (i = 0; i < r->count[k][o]; i++) {
				cds_ft_do_free_item(&r->items[k][o][i]->core);
			}
			r->count[k][o] = 0;
		}
	}
#ifndef FEATURE_FT_COMPRESS
	for (i = 0; i < r->branch_count; i++)
		cds_ft_do_free_item(&r->branch[i]->core);
	r->branch_count = 0;
#endif
}

#ifdef FT_DEBUG_TOMBSTONE_AUDIT
unsigned long ft_unpub_free_calls;
#endif


#ifdef FT_RAF_PROBE
/*
 * The read-after-free probe (see FT_RAF_PROBE).  A probe id is never
 * reused, unlike a tid.  So a stamp names one thread for the whole run.
 */
static unsigned long ft_raf_next_id;
static __thread unsigned long ft_raf_id;
static unsigned long ft_raf_hits;
static int ft_raf_count_mode = -1;

unsigned long ft_raf_self(void)
{
	if (caa_unlikely(!ft_raf_id))
		ft_raf_id = uatomic_add_return(&ft_raf_next_id, 1);
	return ft_raf_id;
}

void ft_raf_hit(unsigned long stamp, const char *file, int line)
{
	int mode = uatomic_load(&ft_raf_count_mode, CMM_RELAXED);

	if (mode < 0) {
		const char *e = getenv("FT_RAF_PROBE_COUNT");

		mode = e && atoi(e) > 0;
		uatomic_store(&ft_raf_count_mode, mode, CMM_RELAXED);
	}
	if (uatomic_add_return(&ft_raf_hits, 1) <= 16 || !mode)
		fprintf(stderr, "FT RAF HIT: %s:%d kind %lu\n",
			file, line, stamp & 3);
	if (!mode)
		abort();
}

static void __attribute__((destructor)) ft_raf_report(void)
{
	fprintf(stderr, "FT RAF PROBE: %lu reads after free\n",
		uatomic_load(&ft_raf_hits, CMM_RELAXED));
}

#define FT_RAF_MARK(m, k) uatomic_store(&(m)->raf_freed,		\
	FT_RAF_STAMP(ft_raf_self(), (unsigned long) (k)), CMM_RELAXED)
#else
#define FT_RAF_MARK(m, k) do { } while (0)
#endif
/*
 * The kind to stamp on a free which waits for a grace period.  Under
 * FT_IMMEDIATE_FREE, cds_ft_free_item_deferred frees at once instead, so
 * the stamp says immediate.
 */
#ifdef FT_IMMEDIATE_FREE
#define FT_RAF_KIND_GP	FT_RAF_KIND_IMMEDIATE
#else
#define FT_RAF_KIND_GP	FT_RAF_KIND_DEFERRED
#endif

#ifndef FT_IMMEDIATE_FREE
static
void cds_ft_free_item_rcu(struct rcu_head *rcu_head)
{
	struct cds_ft_metadata_alloc *metadata_alloc =
		caa_container_of(rcu_head, struct cds_ft_metadata_alloc, rcu_head);
	cds_ft_do_free_item(&metadata_alloc->metadata.core);
}

/* The callback of cds_ft_free_item_deferred: it never fills a cache. */
static
void cds_ft_free_item_rcu_arena(struct rcu_head *rcu_head)
{
	struct cds_ft_metadata_alloc *metadata_alloc =
		caa_container_of(rcu_head, struct cds_ft_metadata_alloc, rcu_head);
	ft_do_free_item(&metadata_alloc->metadata.core, false);
}

/*
 * The same two callbacks for a cell.  A callback has only the rcu_head,
 * and a cell's slot has another layout.
 */
static
void ft_free_cell_rcu(struct rcu_head *rcu_head)
{
	struct ft_cell_meta_alloc *slot =
		caa_container_of(rcu_head, struct ft_cell_meta_alloc, rcu_head);
	cds_ft_do_free_item(&slot->core);
}

static
void ft_free_cell_rcu_arena(struct rcu_head *rcu_head)
{
	struct ft_cell_meta_alloc *slot =
		caa_container_of(rcu_head, struct ft_cell_meta_alloc, rcu_head);
	ft_do_free_item(&slot->core, false);
}
#endif

/*
 * Release a metadata slot back to its arena.
 *
 * Concurrent-mode tries defer the actual freelist push by call_rcu
 * so concurrent RCU readers cannot dereference a slot the writer
 * has just unlinked.
 *
 * Exclusive-mode tries forbid concurrent readers.
 * cds_ft_make_exclusive() drains pre-existing readers via
 * synchronize_rcu before flipping the flag.  So the slot can be
 * pushed back synchronously, and the next allocation can reuse it
 * immediately.  This avoids the call_rcu round-trip.
 *
 * FT_IMMEDIATE_FREE testing mode poisons every slot in either
 * mode (see ft_do_free_item).
 */
static
void ft_free_core(struct cds_ft *ft, struct ft_meta_core *core)
{
#ifdef FT_IMMEDIATE_FREE
	FT_RAF_MARK(core, FT_RAF_KIND_IMMEDIATE);
#else
	FT_RAF_MARK(core, ft->exclusive ? FT_RAF_KIND_IMMEDIATE :
		FT_RAF_KIND_DEFERRED);
#endif
#ifdef FT_IMMEDIATE_FREE
	/*
	 * Immediate free for use-after-free detection by mutation
	 * code.  Poisons metadata and node data so any subsequent
	 * access crashes deterministically.  Do NOT return to the
	 * free list.
	 *
	 * IMPORTANT: this mode is only safe for single-threaded
	 * mutation testing WITHOUT concurrent RCU readers.
	 *
	 * The item data poison would corrupt concurrent exact
	 * lookups (which only traverse item data and never touch
	 * metadata).  The metadata poison would additionally
	 * corrupt the concurrent paths that read metadata fields
	 * (parent, external_nodes, nr_keys) on the read-side:
	 *  - inequality lookups;
	 *  - iteration;
	 *  - skip-compressed traversal.
	 *
	 * Use this mode exclusively for validating that mutation
	 * paths do not access freed memory.
	 */
	(void) ft;
	cds_ft_do_free_item(core);
#else
	if (ft->exclusive) {
#ifdef FT_ENABLE_TRACING
		ft_dbg_free_via = FT_DBG_VIA_EXCLUSIVE;
		cds_ft_do_free_item(core);
		ft_dbg_free_via = 0;
#else
		cds_ft_do_free_item(core);
#endif
	} else {
		struct cds_ft_metadata_alloc *metadata_alloc =
			ft_core_slot(core);
		struct cds_ft_alloc_range *range = ft_core_range(core);
		struct cds_ft_alloc_arena *arena = range->arena;
		const struct rcu_flavor_struct *flavor = arena->ft_group->flavor;

		/* Usually one call_rcu per batch (BATCHED DEFERRED FREES). */
		if (ft_cache_defer(arena, range, metadata_alloc))
			return;
		flavor->update_call_rcu(&metadata_alloc->rcu_head,
			arena->cell ? ft_free_cell_rcu : cds_ft_free_item_rcu);
	}
#endif
}

void cds_ft_free_item(struct cds_ft *ft, struct cds_ft_metadata *metadata)
{
	ft_rank_fo_forget(ft, metadata);
	ft_free_core(ft, &metadata->core);
}

#ifndef FT_IMMEDIATE_FREE
/*
 * Give an UNPUBLISHED item back to this thread's active reserve for @ft.
 * An attempt that drew from the reserve and then aborted returns what it
 * drew this way.  Return false when the item does not belong in a reserve
 * bucket; the caller then frees it to the arena.
 *
 * THE RESERVE'S OTHER HALF.  ft_bulk_node_reserve_fill sizes a reserve to a
 * superset of what ONE attempt at a bulk op's commit allocates.  The draw
 * path above treats an empty bucket as an under-counted manifest.  But the
 * ops that draw from a reserve RETRY.  On every contention bail,
 * ft_graft_keylen:
 *  - re-descends from retry_attach;
 *  - re-allocates that attempt's nodes: the fresh source root, and a whole
 *    glue cluster for a diverge shape.
 *
 * It does so after freeing the previous attempt's nodes to the ARENA.
 *
 * Each round therefore shrank the reserve by one attempt's worth.  Enough
 * rounds exhausted it, however generous the fill was.  This was measured
 * as a kind=0 order=5 underflow (the fresh source root), once a contended
 * same-trie rekey reached its ninth round.
 *
 * A refund makes an aborted attempt reserve-NEUTRAL.  One attempt's
 * manifest then bounds a whole retry loop.  No constant can provide that
 * property.
 *
 * The refund is SAFE: the item was never published, so no reader can reach
 * it and this thread still owns it.
 *
 * It is also cheaper than the free/alloc round trip it replaces.  The item
 * goes straight back to the bucket it came from, with:
 *  - no arena lock;
 *  - no grace period;
 *  - no change to range->nr_live.
 *
 * The slot stays live because it stays ours.  It is accounted exactly once,
 * when it is finally freed (by a later use, or by
 * cds_ft_alloc_reserve_drain).
 *
 * The item is CLEARED the way the arena's freelist-reuse path clears a
 * recycled slot: body, metadata with alloc_index preserved, reverse bitmap.
 * The reason is that the draw path hands items out as they are:
 *  - a reserve filled by cds_ft_alloc_reserve_add holds untouched arena
 *    items;
 *  - alloc_cds_ft_node's callers rely on the allocator returning zeroed
 *    memory.
 *
 * A used item is not zero.  Refunding one without the clear would hand the
 * next draw a dirty node.
 *
 * The item's ARENA names its bucket exactly: there is one arena per (kind,
 * order).  That lookup is also what rejects everything a reserve never
 * holds:
 *  - ordinal cells;
 *  - any item not from @ft's group's node arenas.
 *
 * The lazy arena create above publishes those two group slots with a
 * release store, so they are read as atomics here.  A relaxed load is
 * enough because this only compares pointer identity.  The comparison can
 * only come out wrong when a slot is still read as NULL.  That case falls
 * through to the plain arena free, which is what the caller did before this
 * refund existed.
 */
static
bool ft_alloc_reserve_refund(struct cds_ft *ft, struct cds_ft_metadata *metadata)
{
	struct cds_ft_alloc_reserve *r;
	struct cds_ft_metadata_alloc *item;
	struct cds_ft_alloc_arena *arena;
	enum cds_ft_alloc_kind kind;
	size_t order, alloc_index;
	unsigned int *cnt;
	bool full;
	void *p;

	if (!ft_tls_reserve_nr)
		return false;
	r = ft_tls_reserve_for(ft);
	if (!r)
		return false;
	arena = cds_ft_metadata_to_range(metadata)->arena;
	order = arena->item_len_order;
	if (order > FT_ALLOC_ORDER_MAX)
		return false;
	if (arena == uatomic_load(&ft->group->arena_order[order], CMM_RELAXED))
		kind = CDS_FT_ALLOC_KIND_NODE;
	else if (arena == uatomic_load(&ft->group->compressed_arena_order[order],
			CMM_RELAXED))
		kind = CDS_FT_ALLOC_KIND_COMPRESSED;
	else
		return false;		/* a cell, or not this group's node arena */
	cnt = &r->count[kind][order];
	full = *cnt >= CDS_FT_ALLOC_RESERVE_CAP;
#ifndef FEATURE_FT_COMPRESS
	/* A long branch drew past the bucket: its excess goes back to @branch. */
	if (full && (kind != CDS_FT_ALLOC_KIND_NODE || order != r->branch_order
			|| r->branch_count >= CDS_FT_ALLOC_RESERVE_BRANCH_CAP))
		return false;
#else
	if (full)
		return false;		/* bucket full: the arena takes it back */
#endif
	item = caa_container_of(metadata, struct cds_ft_metadata_alloc, metadata);
	p = cds_ft_metadata_to_item(metadata);
	alloc_index = metadata->alloc_index;
	memset(p, 0, 1UL << order);
	ft_clear_recycled_slot(arena, item, alloc_index);
#ifndef FEATURE_FT_COMPRESS
	if (full) {
		r->branch[r->branch_count++] = metadata;
		return true;
	}
#endif
	r->items[kind][order][(*cnt)++] = metadata;
	return true;
}
#endif	/* !FT_IMMEDIATE_FREE */

/*
 * Immediate-free path for items that were never published -- no reader
 * can hold a reference, so call_rcu would only delay arena reuse.
 * Always routes through the synchronous body, regardless of exclusive
 * mode or FT_IMMEDIATE_FREE configuration.  See declaration in
 * fractal-trie-internal.h for the safety contract.
 */
static
void ft_free_core_unpublished(struct cds_ft *ft __attribute__((unused)),
		struct ft_meta_core *core,
		struct cds_ft_metadata *metadata __attribute__((unused)))
{
#if FT_OPEN_TXN_LIST
	ft_open_txn_free_check(core);
#endif
#ifdef FT_DEBUG_TOMBSTONE_AUDIT
	/*
	 * Count the calls.  A green is then a claim about the CODE, not
	 * about whether this path runs at all.  An assert that nothing
	 * reaches is not coverage.
	 */
	uatomic_inc(&ft_unpub_free_calls);
	/*
	 * THE OTHER HALF of free_cds_ft_node's freeze-on-free guard.  That
	 * guard asserts that everything reaching the DEFERRED path carries
	 * the one-way tombstone.  It states the converse in prose only:
	 * "abandoned fresh (never-reader-visible) nodes use
	 * free_cds_ft_node_unpublished and do not reach here."  That
	 * converse was never checked.
	 *
	 * The tombstone is set only by a retire, i.e. only on a node that
	 * WAS published.  So this path's contract excludes a tombstoned
	 * item: "items that were never published, no reader can hold a
	 * reference".
	 *
	 * Freeing a tombstoned item immediately goes wrong in three steps:
	 *  - its metadata returns to the range freelist, under readers and
	 *    writers that may still hold it;
	 *  - free_list_next then lands on parent_word;
	 *  - an ancestor climb later dereferences parent_word.
	 *
	 * This is asserted rather than tolerated because the CALLER chooses
	 * the immediate path.  Nothing else can catch a site that picks it
	 * for a node it has already published.
	 */
	assert(!ft_core_tombstone(core));
#endif
	/*
	 * Stamp the item after the checks above.  The tombstone assert
	 * reads it through ft_core_tombstone(), a checked accessor.  A
	 * stamp placed first would make the read-after-free probe report
	 * that read.
	 */
	FT_RAF_MARK(core, FT_RAF_KIND_UNPUBLISHED);
#ifndef FT_IMMEDIATE_FREE
	/*
	 * An attempt that drew this item from a reserve gets it back.  A
	 * retry loop then cannot drain the reserve that is supposed to cover
	 * it.  Excluded under FT_IMMEDIATE_FREE, whose whole point is that a
	 * freed slot is poisoned and never reused.
	 */
	if (metadata && ft_alloc_reserve_refund(ft, metadata))
		return;
#endif
#ifdef FT_ENABLE_TRACING
	ft_dbg_free_via = FT_DBG_VIA_UNPUB;
	cds_ft_do_free_item(core);
	ft_dbg_free_via = 0;
#else
	cds_ft_do_free_item(core);
#endif
}

void cds_ft_free_item_unpublished(struct cds_ft *ft,
		struct cds_ft_metadata *metadata)
{
	ft_free_core_unpublished(ft, &metadata->core, metadata);
}

/*
 * Free a cell, given its core.  A cell's slot holds only the rcu_head and
 * the core (struct ft_cell_meta_alloc).  So these three functions call the
 * free paths that take a core.  They skip the steps that need a node:
 * ft_rank_fo_forget and the reserve refund.
 */
void cds_ft_free_cell(struct cds_ft *ft, struct ft_meta_core *core)
{
	urcu_assert_debug(core->kind == FT_META_KIND_CELL);
	ft_cell_retire_check(core, __func__,
		__builtin_return_address(0));
	ft_free_core(ft, core);
}

void cds_ft_free_cell_unpublished(struct cds_ft *ft, struct ft_meta_core *core)
{
	urcu_assert_debug(core->kind == FT_META_KIND_CELL);
	ft_cell_retire_check(core, __func__,
		__builtin_return_address(0));
	ft_free_core_unpublished(ft, core, NULL);
}

void cds_ft_free_cell_deferred(struct cds_ft *ft, struct ft_meta_core *core)
{
	urcu_assert_debug(core->kind == FT_META_KIND_CELL);
	ft_cell_retire_check(core, __func__,
		__builtin_return_address(0));
	ft_free_core_deferred(ft, core);
}

/*
 * Always-deferred free, for the compactor on a SHARED trie: routes through
 * call_rcu.  On an exclusive trie, the compactor frees each old copy at
 * once, through cds_ft_free_item and cds_ft_free_cell.
 *
 * (FT_IMMEDIATE_FREE testing mode keeps its poison-now behavior, like
 * cds_ft_free_item.)
 *
 * The slot goes back to the arena, never to a slab cache.  The callback
 * can run after cds_ft_compact_end, when frees use the caches again.  A
 * cached slot would keep its range resident.  A program which calls
 * rcu_barrier() after cds_ft_compact would then not get that memory
 * back.  The other caller, the test hook _cds_ft_debug_cow_replace_root,
 * is rare, so its arena lock costs little.
 */
/*
 * ☠ THE LEAK BALANCE IS THIS FUNCTION'S JOB, NOT ITS CALLERS'.
 *
 * The counted free paths are WRAPPERS: free_cds_ft_node and
 * free_compressed_node bump the balance around cds_ft_free_item.  This
 * entry has no wrapper.  So for a long time each caller was expected to
 * bump the balance by hand.  Three of the five did not:
 *  - the rekey's old S_top (the rekey has since left this function);
 *  - the old root;
 *  - one compaction site.
 *
 * This made cds_ft_group_destroy report a leak of EXACTLY ONE NODE PER
 * SERVED REKEY.  The node was allocated, genuinely reclaimed, and never
 * counted.  It cost a full flight-recorder hunt to find that the node in
 * the report was not lost at all.
 *
 * A balance nobody owns drifts, so this owns it.  The arena knows which kind of
 * item it hands out, so the kind needs no parameter and no caller can get it
 * wrong.  ☞ The two callers that used to count themselves no longer do.
 */
static
void ft_free_item_account(struct ft_meta_core *core)
{
	struct cds_ft_alloc_range *range;
	struct cds_ft_alloc_arena *arena;
	struct cds_ft_group *group;

	/*
	 * Test the predicate FIRST.  This sits on the deferred-free hot
	 * path.  The range/arena/group walk is three dependent loads, and a
	 * build without counters must not pay for them.
	 */
	if (!ft_debug_counters())
		return;
	range = ft_core_range(core);
	arena = range->arena;
	group = arena->ft_group;
	if (arena->cell) {
		uatomic_inc(&group->nr_cells_freed);
		return;
	}
	uatomic_inc(&group->nr_nodes_freed);
	if (arena->compressed)
		uatomic_inc(&group->nr_compressed_freed);
	else
		uatomic_inc(&group->nr_internal_freed);
}

static
void ft_free_core_deferred(struct cds_ft *ft __attribute__((unused)),
		struct ft_meta_core *core)
{
	ft_free_item_account(core);
	FT_RAF_MARK(core, FT_RAF_KIND_GP);
#ifdef FT_IMMEDIATE_FREE
	cds_ft_do_free_item(core);
#else
	{
	struct cds_ft_metadata_alloc *metadata_alloc = ft_core_slot(core);
	struct cds_ft_alloc_range *range = ft_core_range(core);
	struct cds_ft_alloc_arena *arena = range->arena;
	const struct rcu_flavor_struct *flavor = arena->ft_group->flavor;

	flavor->update_call_rcu(&metadata_alloc->rcu_head,
		arena->cell ? ft_free_cell_rcu_arena :
			cds_ft_free_item_rcu_arena);
	}
#endif
}

void cds_ft_free_item_deferred(struct cds_ft *ft,
		struct cds_ft_metadata *metadata)
{
	ft_rank_fo_forget(ft, metadata);
	ft_free_core_deferred(ft, &metadata->core);
}

/*
 * TEST/DEBUG (not public API).
 *
 * Return the number of live items in the arenas of the group of @ft:
 * nodes, compressed nodes and cells, reserved items included.  A test
 * compares it before and after an op which must leave the trie as it
 * was.  It must run with no writer active, from a thread registered with
 * the group's RCU flavor (online under QSBR), outside any read-side
 * critical section.  It first calls
 * cds_ft_group_cache_shrink, which waits for the deferred frees and
 * gives the slots of the group's slab caches back to their ranges.  This
 * can reclaim ranges, so a call changes the allocation pattern which
 * follows.
 */
unsigned long _cds_ft_debug_live_items(struct cds_ft *ft);
unsigned long _cds_ft_debug_live_items(struct cds_ft *ft)
{
	struct cds_ft_group *g = ft->group;
	struct cds_ft_alloc_arena *a[2 * (FT_ALLOC_ORDER_MAX + 1) + 1];
	unsigned long sum = 0;
	int i, n = 0;

	/*
	 * A slot in a slab cache or in a batch is free, but counts as live
	 * in its range.
	 */
	cds_ft_group_cache_shrink(g);
	for (i = 0; i <= FT_ALLOC_ORDER_MAX; i++) {
		a[n++] = g->arena_order[i];
		a[n++] = g->compressed_arena_order[i];
	}
	a[n++] = g->cell_arena;
	for (i = 0; i < n; i++) {
		struct cds_ft_alloc_range *range;

		if (!a[i])
			continue;
		pthread_mutex_lock(&a[i]->lock);
		cds_list_for_each_entry(range, &a[i]->ranges, node)
			sum += range->nr_live;
		pthread_mutex_unlock(&a[i]->lock);
	}
	return sum;
}

void cds_ft_free_all_arenas(struct cds_ft_group *ft_group)
{
	int i;

	for (i = 0; i <= FT_ALLOC_ORDER_MAX; i++) {
		if (ft_group->arena_order[i]) {
			cds_ft_arena_destroy(ft_group->arena_order[i]);
			ft_group->arena_order[i] = NULL;
		}
		if (ft_group->compressed_arena_order[i]) {
			cds_ft_arena_destroy(ft_group->compressed_arena_order[i]);
			ft_group->compressed_arena_order[i] = NULL;
		}
	}
	if (ft_group->cell_arena) {
		cds_ft_arena_destroy(ft_group->cell_arena);
		ft_group->cell_arena = NULL;
	}
}

/*
 * External-node arena (public API): power-of-two size-class buddy
 * allocator backed by a linked list of mmap'd ranges.
 *
 * Each range is FT_EXT_ARENA_RANGE_SIZE bytes, aligned to its own
 * size (via over-mmap-and-trim) so range_base = item & ~(SIZE-1).
 * Each range starts with a 1 MiB per-cell metadata bitmap (1 byte /
 * 16-byte cell).  A byte says whether its cell is the start of an
 * allocated or free block, and at what order.
 * cds_ft_external_arena_free recovers the order from any item pointer
 * with one mask + one load.
 *
 * Cross-class buddy splitting, in alloc(O):
 *  - check freelist[O] first;
 *  - on miss, scan freelist[O+1..MAX] for a larger free block and
 *    pop it;
 *  - split it down to order O.  Each split pushes one smaller-order
 *    half onto the corresponding freelist.
 *
 * Cross-class buddy merging, in free(ptr):
 *  - read the block's order O from the cell map;
 *  - check its buddy, at offset ^ (1 << O);
 *  - if the buddy is also free at the same order, remove it from
 *    its freelist, mark one cell as "interior" and merge into an
 *    order-(O+1) block;
 *  - recurse upward.
 *
 * The trailing FT_EXT_ARENA_GUARD_SIZE bytes of every range are
 * reserved as a never-allocated guard.  The library's 32-byte SIMD
 * leaf compare can then safely over-read past the last
 * bump-allocated slot in the range.
 */

#define FT_EXT_ARENA_MIN_ORDER		4	/* 16 B minimum slot */
#define FT_EXT_ARENA_MAX_ORDER		22	/* 4 MiB maximum slot */
#define FT_EXT_ARENA_NR_CLASSES					\
	(FT_EXT_ARENA_MAX_ORDER - FT_EXT_ARENA_MIN_ORDER + 1)
#define FT_EXT_ARENA_RANGE_ORDER	24	/* 16 MiB per range */
#define FT_EXT_ARENA_RANGE_SIZE		(1UL << FT_EXT_ARENA_RANGE_ORDER)
#define FT_EXT_ARENA_RANGE_MASK		(FT_EXT_ARENA_RANGE_SIZE - 1)
#define FT_EXT_ARENA_GUARD_SIZE		4096UL
#define FT_EXT_ARENA_MIN_SLOT_SIZE	(1UL << FT_EXT_ARENA_MIN_ORDER)
#define FT_EXT_ARENA_NUM_CELLS						\
	(FT_EXT_ARENA_RANGE_SIZE / FT_EXT_ARENA_MIN_SLOT_SIZE)
/*
 * Cell sentinel for "not a block start" (interior of a larger block, or
 * unallocated region).
 *
 * Real cell values encode:
 *  - bit 0 = free;
 *  - bits 1-7 = (order - MIN_ORDER + 1).
 *
 * The +1 reserves the all-zero value as the sentinel.  A freshly mmap'd
 * range then reads CELL_NONE everywhere WITHOUT an eager memset.  The
 * 1 MiB cells[] of a 16 MiB range faults lazily: only the cells the
 * allocator touches.  Real values are therefore >= 2; value 1 is an unused
 * hole (uint8_t has ample room).
 */
#define FT_EXT_ARENA_CELL_NONE		0x00

static inline
uint8_t ft_ext_arena_cell_pack(int order, int is_free)
{
	return (uint8_t) ((((order) - FT_EXT_ARENA_MIN_ORDER + 1) << 1) |
			((is_free) ? 1 : 0));
}

static inline
int ft_ext_arena_cell_order(uint8_t c)
{
	return (int) (((c >> 1) & 0x7F) - 1) + FT_EXT_ARENA_MIN_ORDER;
}

static inline
int ft_ext_arena_cell_is_free(uint8_t c)
{
	return c & 0x01;
}

/* Doubly-linked freelist node -- fits in 16 B (MIN_SLOT_SIZE). */
struct cds_ft_external_arena_freenode {
	struct cds_ft_external_arena_freenode *next;
	struct cds_ft_external_arena_freenode *prev;
};

struct cds_ft_external_arena_range {
	struct cds_list_head node;		/* per-arena list */
	size_t bump;				/* next un-bumped byte offset */
	uint8_t cells[FT_EXT_ARENA_NUM_CELLS];	/* per-cell block metadata */
	/*
	 * Slots start at the first MIN_SLOT-aligned offset past
	 * sizeof(struct cds_ft_external_arena_range).
	 */
};

struct cds_ft_external_arena {
	pthread_mutex_t lock;
	struct cds_list_head ranges;
	struct cds_ft_external_arena_range *active_range;
	struct cds_ft_external_arena_freenode *freelist[FT_EXT_ARENA_NR_CLASSES];
	int huge;	/* THP policy for ranges: from the create-time cds_ft_optimize. */
};

/* External-arena attributes (cds_ft_external_arena_attr_*). */
struct cds_ft_external_arena_attr {
	enum cds_ft_optimize optimize;
};

enum cds_ft_status cds_ft_external_arena_attr_create(
		struct cds_ft_external_arena_attr **attr)
{
	struct cds_ft_external_arena_attr *a = calloc(1, sizeof(*a));

	if (!a)
		return CDS_FT_STATUS_MEMORY_ERROR;
	a->optimize = CDS_FT_OPTIMIZE_THROUGHPUT;
	*attr = a;
	return CDS_FT_STATUS_OK;
}

void cds_ft_external_arena_attr_destroy(struct cds_ft_external_arena_attr *attr)
{
	free(attr);
}

enum cds_ft_status cds_ft_external_arena_attr_set_optimize(
		struct cds_ft_external_arena_attr *attr, enum cds_ft_optimize opt)
{
	switch (opt) {
	case CDS_FT_OPTIMIZE_THROUGHPUT:
	case CDS_FT_OPTIMIZE_RSS:
		attr->optimize = opt;
		return CDS_FT_STATUS_OK;
	}
	return CDS_FT_STATUS_INVALID_ARGUMENT_ERROR;
}

static
int ft_ext_arena_order_for_size(size_t size)
{
	int o;

	if (size <= (1UL << FT_EXT_ARENA_MIN_ORDER))
		return FT_EXT_ARENA_MIN_ORDER;
	/* Smallest order with (1 << order) >= size. */
	o = 64 - __builtin_clzll((unsigned long long)(size - 1));
	return o;
}

static inline
size_t ft_ext_arena_offset_in_range(const void *ptr)
{
	return (uintptr_t) ptr & FT_EXT_ARENA_RANGE_MASK;
}

static inline
struct cds_ft_external_arena_range *ft_ext_arena_range_of(const void *ptr)
{
	return (struct cds_ft_external_arena_range *)
		((uintptr_t) ptr & ~(uintptr_t) FT_EXT_ARENA_RANGE_MASK);
}

static inline
size_t ft_ext_arena_cell_index(const void *ptr)
{
	return ft_ext_arena_offset_in_range(ptr) / FT_EXT_ARENA_MIN_SLOT_SIZE;
}

static
struct cds_ft_external_arena_range *
ft_ext_arena_range_create(int huge)
{
	void *raw, *aligned;
	uintptr_t pre, post;
	size_t raw_size = 2 * FT_EXT_ARENA_RANGE_SIZE;
	struct cds_ft_external_arena_range *r;

	raw = mmap(NULL, raw_size, PROT_READ | PROT_WRITE,
		MAP_PRIVATE | MAP_ANONYMOUS | MAP_NORESERVE, -1, 0);
	if (raw == MAP_FAILED)
		return NULL;
	aligned = (void *)(((uintptr_t) raw + FT_EXT_ARENA_RANGE_MASK) &
			~(uintptr_t) FT_EXT_ARENA_RANGE_MASK);
	pre = (uintptr_t) aligned - (uintptr_t) raw;
	post = raw_size - pre - FT_EXT_ARENA_RANGE_SIZE;
	if (pre)
		(void) munmap(raw, pre);
	if (post)
		(void) munmap((char *) aligned + FT_EXT_ARENA_RANGE_SIZE, post);
	/*
	 * External arena isn't tied to a specific group, so it uses
	 * CDS_FT_NUMA_DEFAULT.  ft_apply_interleave then looks at the
	 * process policy:
	 *  - MPOL_DEFAULT (no process policy): interleave the range.
	 *  - MPOL_INTERLEAVE (typical numactl --interleave wrapper):
	 *    promote it to 2 MiB-chunk MPOL_PREFERRED for NUMA-local
	 *    contiguous spans.
	 *  - LOCAL/PREFERRED/BIND: no mbind.  The kernel honors the
	 *    process choice at fault time.
	 */
	ft_apply_interleave(aligned, FT_EXT_ARENA_RANGE_SIZE,
			CDS_FT_NUMA_DEFAULT);
	/* THP per the arena's create-time cds_ft_optimize; see ft_apply_thp_policy. */
	ft_apply_thp_policy(aligned, FT_EXT_ARENA_RANGE_SIZE, huge);

	r = (struct cds_ft_external_arena_range *) aligned;
	CDS_INIT_LIST_HEAD(&r->node);
	/*
	 * No cells[] memset.  FT_EXT_ARENA_CELL_NONE is 0, and the fresh
	 * mmap is already zero-filled.  So every cell (header region,
	 * unbumped tail) reads "not a block start".  The 1 MiB cells[] array
	 * faults lazily: only the cells the allocator touches.
	 *
	 * First slot offset rounds the struct size up to MIN_SLOT_SIZE so
	 * cell-index math is uniform.
	 */
	r->bump = (sizeof(*r) + FT_EXT_ARENA_MIN_SLOT_SIZE - 1)
			& ~(FT_EXT_ARENA_MIN_SLOT_SIZE - 1);
	return r;
}

static inline
void ft_ext_arena_freelist_push(struct cds_ft_external_arena *a,
		int order, struct cds_ft_external_arena_freenode *fn)
{
	int idx = order - FT_EXT_ARENA_MIN_ORDER;
	struct cds_ft_external_arena_freenode *head = a->freelist[idx];

	fn->next = head;
	fn->prev = NULL;
	if (head)
		head->prev = fn;
	a->freelist[idx] = fn;
}

static inline
void ft_ext_arena_freelist_remove(struct cds_ft_external_arena *a,
		int order, struct cds_ft_external_arena_freenode *fn)
{
	int idx = order - FT_EXT_ARENA_MIN_ORDER;

	if (fn->prev)
		fn->prev->next = fn->next;
	else
		a->freelist[idx] = fn->next;
	if (fn->next)
		fn->next->prev = fn->prev;
}

static inline
struct cds_ft_external_arena_freenode *
ft_ext_arena_freelist_pop(struct cds_ft_external_arena *a, int order)
{
	int idx = order - FT_EXT_ARENA_MIN_ORDER;
	struct cds_ft_external_arena_freenode *fn = a->freelist[idx];

	if (fn)
		ft_ext_arena_freelist_remove(a, order, fn);
	return fn;
}

static
void *ft_ext_arena_bump_alloc(struct cds_ft_external_arena *a, int order)
{
	struct cds_ft_external_arena_range *r;
	size_t slot_size = 1UL << order;
	size_t aligned_bump;
	void *p;

	if (!a->active_range) {
		r = ft_ext_arena_range_create(a->huge);
		if (!r)
			return NULL;
		cds_list_add(&r->node, &a->ranges);
		a->active_range = r;
	}
	r = a->active_range;
	aligned_bump = (r->bump + slot_size - 1) & ~(slot_size - 1);
	if (aligned_bump + slot_size + FT_EXT_ARENA_GUARD_SIZE
			> FT_EXT_ARENA_RANGE_SIZE) {
		/* Doesn't fit; start a fresh range. */
		r = ft_ext_arena_range_create(a->huge);
		if (!r)
			return NULL;
		cds_list_add(&r->node, &a->ranges);
		a->active_range = r;
		aligned_bump = (r->bump + slot_size - 1) & ~(slot_size - 1);
		if (aligned_bump + slot_size + FT_EXT_ARENA_GUARD_SIZE
				> FT_EXT_ARENA_RANGE_SIZE)
			return NULL;	/* even a fresh range too small */
	}
	p = (char *) r + aligned_bump;
	r->bump = aligned_bump + slot_size;
	return p;
}

struct cds_ft_external_arena *cds_ft_external_arena_create(
		const struct cds_ft_external_arena_attr *attr)
{
	enum cds_ft_optimize optimize = attr ? attr->optimize :
			CDS_FT_OPTIMIZE_THROUGHPUT;
	struct cds_ft_external_arena *a;
	int i;

	if (!uatomic_load(&cds_ft_page_size, CMM_RELAXED))
		uatomic_store(&cds_ft_page_size, urcu_get_page_len(),
				CMM_RELAXED);
	a = calloc(1, sizeof(*a));
	if (!a)
		return NULL;
	pthread_mutex_init(&a->lock, NULL);
	CDS_INIT_LIST_HEAD(&a->ranges);
	a->active_range = NULL;
	a->huge = (optimize == CDS_FT_OPTIMIZE_THROUGHPUT);
	for (i = 0; i < FT_EXT_ARENA_NR_CLASSES; i++)
		a->freelist[i] = NULL;
	return a;
}

void *cds_ft_external_arena_alloc(struct cds_ft_external_arena *a,
		size_t size)
{
	int target_order, cur;
	void *p = NULL;
	struct cds_ft_external_arena_range *r;

	if (!a || !size)
		return NULL;
	target_order = ft_ext_arena_order_for_size(size);
	if (target_order > FT_EXT_ARENA_MAX_ORDER)
		return NULL;
	if (target_order < FT_EXT_ARENA_MIN_ORDER)
		target_order = FT_EXT_ARENA_MIN_ORDER;

	pthread_mutex_lock(&a->lock);
	/* Scan freelists from target order upward. */
	for (cur = target_order; cur <= FT_EXT_ARENA_MAX_ORDER; cur++) {
		if (a->freelist[cur - FT_EXT_ARENA_MIN_ORDER]) {
			p = ft_ext_arena_freelist_pop(a, cur);
			break;
		}
	}
	if (!p) {
		/* No freelist; bump from active range (creating one if needed). */
		p = ft_ext_arena_bump_alloc(a, target_order);
		cur = target_order;
		if (!p)
			goto unlock;
	}
	/* Split @p (currently at order @cur) down to @target_order. */
	while (cur > target_order) {
		size_t lower_off = ft_ext_arena_offset_in_range(p);
		size_t upper_off = lower_off + (1UL << (cur - 1));
		struct cds_ft_external_arena_range *rr = ft_ext_arena_range_of(p);
		struct cds_ft_external_arena_freenode *upper =
			(struct cds_ft_external_arena_freenode *)
			((char *) rr + upper_off);

		cur--;
		rr->cells[upper_off / FT_EXT_ARENA_MIN_SLOT_SIZE] =
			ft_ext_arena_cell_pack(cur, 1);
		ft_ext_arena_freelist_push(a, cur, upper);
	}
	r = ft_ext_arena_range_of(p);
	r->cells[ft_ext_arena_cell_index(p)] = ft_ext_arena_cell_pack(target_order, 0);
unlock:
	pthread_mutex_unlock(&a->lock);
	if (p)
		memset(p, 0, 1UL << target_order);
	return p;
}

void cds_ft_external_arena_free(struct cds_ft_external_arena *a, void *ptr)
{
	struct cds_ft_external_arena_range *r;
	int order;
	uint8_t cell;

	if (!a || !ptr)
		return;
	r = ft_ext_arena_range_of(ptr);
	/*
	 * Read the block's cell metadata before taking a->lock.  cells[] is
	 * otherwise mutated only under the lock.
	 *
	 * The unlocked read is safe because the cell that starts an
	 * allocated block is immutable until that block is freed:
	 *  - buddy merge only combines free blocks (the merge guard below
	 *    requires the buddy be free);
	 *  - split / alloc only write the cell of the block they carve or
	 *    hand out, never an allocated block's start cell.
	 *
	 * The caller owns @ptr's still-allocated block.  Freeing an unowned
	 * or already-freed pointer is caller misuse, caught by the assert
	 * below.  So no other thread can be writing this cell concurrently,
	 * and the order decoded here is still valid once the lock is held.
	 */
	cell = r->cells[ft_ext_arena_cell_index(ptr)];
	order = ft_ext_arena_cell_order(cell);
	/*
	 * Guard against freeing a pointer this arena never handed out, or a
	 * double free:
	 *  - An unallocated cell is FT_EXT_ARENA_CELL_NONE (0).  It decodes
	 *    to order 3, below FT_EXT_ARENA_MIN_ORDER.  The freelist index
	 *    (order - FT_EXT_ARENA_MIN_ORDER) would be -1, and the push
	 *    below would scribble freelist[-1].
	 *  - An already-free cell has the is_free bit set.
	 *
	 * The assert catches either as a diagnosable abort instead of
	 * silently corrupting the heap.  It is an assert only: a build with
	 * NDEBUG has no such guard.
	 */
	assert(order >= FT_EXT_ARENA_MIN_ORDER &&
			order <= FT_EXT_ARENA_MAX_ORDER &&
			!ft_ext_arena_cell_is_free(cell));

	pthread_mutex_lock(&a->lock);
	/* Try to merge upward with the buddy at each order. */
	while (order < FT_EXT_ARENA_MAX_ORDER) {
		size_t off = ft_ext_arena_offset_in_range(ptr);
		size_t buddy_off = off ^ (1UL << order);
		uint8_t buddy_cell;
		struct cds_ft_external_arena_freenode *buddy;
		void *merged;
		void *cleared;

		buddy_cell = r->cells[buddy_off / FT_EXT_ARENA_MIN_SLOT_SIZE];
		if (buddy_cell != ft_ext_arena_cell_pack(order, 1))
			break;
		buddy = (struct cds_ft_external_arena_freenode *)
			((char *) r + buddy_off);
		ft_ext_arena_freelist_remove(a, order, buddy);
		merged = (off < buddy_off) ? ptr : (void *) buddy;
		cleared = (off < buddy_off) ? (void *) buddy : ptr;
		r->cells[ft_ext_arena_cell_index(cleared)] = FT_EXT_ARENA_CELL_NONE;
		ptr = merged;
		order++;
	}
	r->cells[ft_ext_arena_cell_index(ptr)] = ft_ext_arena_cell_pack(order, 1);
	ft_ext_arena_freelist_push(a, order,
		(struct cds_ft_external_arena_freenode *) ptr);
	pthread_mutex_unlock(&a->lock);
}

void cds_ft_external_arena_destroy(struct cds_ft_external_arena *a)
{
	struct cds_ft_external_arena_range *r, *tmp;

	if (!a)
		return;
	cds_list_for_each_entry_safe(r, tmp, &a->ranges, node) {
		cds_list_del(&r->node);
		(void) munmap(r, FT_EXT_ARENA_RANGE_SIZE);
	}
	pthread_mutex_destroy(&a->lock);
	free(a);
}


#ifdef FT_RED_REKEY_NOLOCK
unsigned long ft_red_rekey_nolock_taken;

__attribute__((destructor))
static void ft_red_rekey_nolock_report(void)
{
	fprintf(stderr, "# FT_RED_REKEY_NOLOCK scopes_skipped=%lu\n",
		uatomic_load(&ft_red_rekey_nolock_taken, CMM_RELAXED));
}
#endif

#ifdef FT_DEBUG_BULK_ELEV
unsigned long ft_bulk_elev_self;
unsigned long ft_bulk_elev_peer;
unsigned long ft_bulk_take_self;
unsigned long ft_bulk_take_peer;
unsigned long ft_bulk_gate_calls;
unsigned long ft_bulk_scope_under_gate;

__attribute__((destructor))
static void ft_bulk_elev_report(void)
{
	fprintf(stderr, "# FT_DEBUG_BULK_ELEV elev self=%lu peer=%lu  "
		"wide_lock_taken self=%lu peer=%lu\n",
		uatomic_load(&ft_bulk_elev_self, CMM_RELAXED),
		uatomic_load(&ft_bulk_elev_peer, CMM_RELAXED),
		uatomic_load(&ft_bulk_take_self, CMM_RELAXED),
		uatomic_load(&ft_bulk_take_peer, CMM_RELAXED));
	fprintf(stderr, "# FT_DEBUG_BULK_ELEV gate_calls=%lu "
		"outer_scopes_under_own_gate=%lu\n",
		uatomic_load(&ft_bulk_gate_calls, CMM_RELAXED),
		uatomic_load(&ft_bulk_scope_under_gate, CMM_RELAXED));
}
#endif
