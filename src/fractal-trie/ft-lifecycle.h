// SPDX-FileCopyrightText: 2012-2026 Mathieu Desnoyers <mathieu.desnoyers@efficios.com>
//
// SPDX-License-Identifier: LGPL-2.1-only

/*
 * src/fractal-trie/ft-lifecycle.h
 *
 * Userspace RCU library - Fractal Trie: group / trie / attr create +
 * destroy, group accessors, verify-at-mutation knobs.
 *
 * Implementation unit: #included once by fractal-trie.c, in dependency
 * order, into a single translation unit (preserves cross-module inlining).
 * Not a standalone header.
 */
#ifndef FRACTAL_TRIE_IMPL
#error "ft-lifecycle.h is an implementation unit; #include it from fractal-trie.c only"
#endif

enum cds_ft_status cds_ft_count_entries(struct cds_ft *ft,
		unsigned long *count)
{
	struct cds_ft_iter *iter;
	enum cds_ft_status status;
	unsigned long nr = 0;

	*count = 0;

	CDS_FT_SCOPED_READER(ft);
	CDS_FT_ASSERT_RCU_READ_LOCKED(ft);

	status = cds_ft_iter_create(ft, &iter);
	if (status != CDS_FT_STATUS_OK) {
		FT_TP(count_entries, (unsigned long) 0);
		return status;
	}
	cds_ft_for_each_rcu(ft, iter) {
		struct cds_ft_node *node = cds_ft_iter_node(iter);

		cds_ft_for_each_duplicate_rcu(node)
			nr++;
	}
	status = cds_ft_iter_status(iter);
	cds_ft_iter_destroy(iter);
	if (status < 0)
		nr = 0;
	else
		status = CDS_FT_STATUS_OK;	/* NOT_FOUND ends the walk */
	*count = nr;
	FT_TP(count_entries, nr);
	return status;
}

/*
 * Validate that the pointer bits used by the skip-compressed encoding
 * are outside the process's virtual address range, and that the
 * process does not use them as tag bits.  Return true when the bits
 * are available.
 *
 * First ask the kernel whether address tagging is on (see
 * ft_addr_tagging_enabled).  Then try to mmap a page at the encoding boundary:
 *   - The mapping succeeds, or fails with EEXIST: the bit is within the
 *     VA range.  Skip-compressed cannot be used safely.
 *   - It fails with ENOMEM (address beyond TASK_SIZE): the bit is
 *     available.  A positive control must first rule out a spurious
 *     ENOMEM from a global mmap failure (see below).
 *   - Any other failure (EPERM, EINVAL, EAGAIN, seccomp, ...): treat
 *     the bit as unavailable, to stay conservative.
 */
#ifdef FEATURE_FT_SKIP_COMPRESSED
#ifndef PR_GET_TAGGED_ADDR_CTRL
# define PR_GET_TAGGED_ADDR_CTRL	56
#endif
#ifndef PR_TAGGED_ADDR_ENABLE
# define PR_TAGGED_ADDR_ENABLE		(1UL << 0)
#endif
#ifndef ARCH_GET_UNTAG_MASK
# define ARCH_GET_UNTAG_MASK		0x4001
#endif

/*
 * Return true when the process may hand us pointers with a tag in the
 * bits the skip encoding uses.  A node pointer with such a tag would be
 * read as a skip pointer.
 *
 * Linux reports two kinds of tagging:
 *   - PR_GET_TAGGED_ADDR_CTRL: the tagged address ABI, on AArch64 (top
 *     byte ignore, MTE) and RISC-V (pointer masking).  MTE and HWASan
 *     turn it on at process start.
 *   - ARCH_GET_UNTAG_MASK: x86 LAM.  The mask clears the tag bits.
 * EINVAL means the kernel or the arch has no such option: no tagging.
 * Any other failure (seccomp, ...) counts as tagging, to stay
 * conservative.
 *
 * This sees only what the calling thread has enabled when the group
 * attributes are set up.  A program which turns tagging on later, or
 * makes tagged pointers without telling the kernel, is not seen.
 */
static
bool ft_addr_tagging_enabled(void)
{
#ifdef __linux__
	int ret;

# if defined(URCU_ARCH_AMD64) && defined(SYS_arch_prctl)
	{
		unsigned long mask = ~0UL;

		if (syscall(SYS_arch_prctl, ARCH_GET_UNTAG_MASK, &mask) == 0) {
			if ((mask & FT_SKIP_LEN_MASK) != FT_SKIP_LEN_MASK)
				return true;
		} else if (errno != EINVAL) {
			return true;
		}
	}
# endif
	ret = prctl(PR_GET_TAGGED_ADDR_CTRL, 0, 0, 0, 0);
	if (ret < 0)
		return errno != EINVAL;
	if (ret & PR_TAGGED_ADDR_ENABLE)
		return true;
#endif
	return false;
}

/*
 * Map, or unmap, the probe page at 1UL << FT_SKIP_LEN_SHIFT.  Under
 * ThreadSanitizer, call the kernel directly.  ThreadSanitizer intercepts
 * mmap() and refuses a fixed mapping outside its application range with
 * EPERM.  The probe would then never see the kernel's ENOMEM, and no group
 * would use the skip-compressed encoding under ThreadSanitizer.  The probe
 * page is never accessed, so the sanitizer has nothing to track.
 */
static
void *ft_skip_probe_mmap(void *addr, size_t len)
{
#ifdef CMM_SANITIZE_THREAD
	/* syscall() returns -1 and sets errno on failure, as mmap() does. */
	long ret = syscall(SYS_mmap, addr, len, PROT_NONE,
		MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED_NOREPLACE, -1, 0);

	return ret == -1 ? MAP_FAILED : (void *) ret;
#else
	return mmap(addr, len, PROT_NONE,
		MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED_NOREPLACE, -1, 0);
#endif
}

static
void ft_skip_probe_munmap(void *addr, size_t len)
{
#ifdef CMM_SANITIZE_THREAD
	(void) syscall(SYS_munmap, addr, len);
#else
	munmap(addr, len);
#endif
}

static
bool ft_skip_compressed_validate(void)
{
	size_t page = urcu_get_page_len();
	void *p, *ctrl;

	if (ft_addr_tagging_enabled())
		return false;
	p = ft_skip_probe_mmap((void *)(1UL << FT_SKIP_LEN_SHIFT), page);
	if (p != MAP_FAILED) {
		/* Mapping succeeded: the bit is within the VA range. */
		ft_skip_probe_munmap(p, page);
		return false;
	}
	if (errno != ENOMEM)
		return false;	/* EEXIST / EPERM / EINVAL / seccomp / ... */
	/*
	 * ENOMEM is overloaded.  It means "address beyond TASK_SIZE", which
	 * is what we want to confirm.  It is also returned for a global mmap
	 * failure, regardless of the address.  The notable case is
	 * vm.max_map_count exhaustion.
	 *
	 * Cross-check with a positive control: map one page at a
	 * kernel-chosen address.
	 *   - The control succeeds: mmap is healthy.  The boundary ENOMEM
	 *     was a genuine out-of-range rejection, so the bit is available.
	 *   - The control also fails: mmap is failing globally.  The
	 *     boundary ENOMEM proves nothing.  Stay conservative and leave
	 *     skip-compressed disabled.
	 */
	ctrl = mmap(NULL, page, PROT_NONE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
	if (ctrl == MAP_FAILED)
		return false;
	munmap(ctrl, page);
	return true;
}
#endif

enum cds_ft_status cds_ft_group_attr_create(struct cds_ft_group_attr **result)
{
	struct cds_ft_group_attr *attr = calloc(1, sizeof(struct cds_ft_group_attr));

	if (!attr) {
		*result = NULL;
		return CDS_FT_STATUS_MEMORY_ERROR;
	}
	attr->key_len = CDS_FT_LEN_DEFAULT;
	attr->max_key_len = FT_MAX_KEY_LEN;
	attr->key_map.identity = true;
	/*
	 * Default lookup optimization is SPECULATIVE: speculative
	 * descent with validate-and-retry, plus opportunistic
	 * skip-compressed pointer encoding on supported archs.
	 * Callers that need strict EAGER (per-step exact compare, no
	 * skip-compressed) must call
	 * cds_ft_group_attr_set_lookup_optimization(attr,
	 * CDS_FT_LOOKUP_OPTIMIZE_EAGER) explicitly.
	 */
	attr->speculative = true;
#ifdef FEATURE_FT_SKIP_COMPRESSED
	if (ft_skip_compressed_validate())
		attr->flags |= CDS_FT_FLAG_SKIP_COMPRESSED;
#endif
	/*
	 * The ordered sibling list is ON by default.  The library-owned cell
	 * is allocated per head regardless.  So the key-ordered fast paths
	 * are available out of the box: cds_ft_next, cds_ft_prev and
	 * cds_ft_for_each*_batched.  A group that never iterates in key
	 * order may want to skip the per-mutation splice / unsplice.  It
	 * opts out with cds_ft_group_attr_set_ordered_list(attr, false).
	 */
	attr->ordered_list_set = true;
	/*
	 * Order-statistics (per-node nr_keys) default OFF: calloc already left
	 * rank_stats_set false.  A group opts in with
	 * cds_ft_group_attr_set_rank_stats(attr, true).  It then gets:
	 *   - O(1) cds_ft_count_keys;
	 *   - O(depth) cds_ft_lookup_nth and cds_ft_iter_skip_*.
	 * Otherwise those queries fall back to enumeration / iteration.
	 */
	/*
	 * NUMA placement default: CDS_FT_NUMA_DEFAULT, which defers to an
	 * explicit process / libnuma policy (see ft_apply_interleave).
	 *   - The process policy is MPOL_BIND, PREFERRED or LOCAL (numactl
	 *     wrappers, set_mempolicy() calls): the library applies no
	 *     mbind() of its own.  The kernel honors the process policy.
	 *   - The process policy is MPOL_INTERLEAVE, or no process policy
	 *     is set: the library interleaves its own arenas.
	 * Applications that want explicit library-side placement should opt
	 * in via cds_ft_group_attr_set_numa_policy:
	 *   - CDS_FT_NUMA_INTERLEAVE for multi-reader workloads;
	 *   - CDS_FT_NUMA_LOCAL for single-threaded / sharded workloads.
	 */
	attr->numa_policy = CDS_FT_NUMA_DEFAULT;
	attr->optimize = CDS_FT_OPTIMIZE_THROUGHPUT;
	*result = attr;
	return CDS_FT_STATUS_OK;
}

void cds_ft_group_attr_destroy(struct cds_ft_group_attr *attr)
{
	free(attr);
}

enum cds_ft_status cds_ft_group_attr_set_key_len(struct cds_ft_group_attr *attr, size_t key_len)
{
	attr->key_len = key_len;
	return CDS_FT_STATUS_OK;
}

enum cds_ft_status cds_ft_group_attr_set_max_key_len(struct cds_ft_group_attr *attr, size_t max_key_len)
{
	if (max_key_len == CDS_FT_MAX_LEN_UNLIMITED) {
		attr->max_key_len = FT_MAX_KEY_LEN;
		return CDS_FT_STATUS_OK;
	}
	if (max_key_len > FT_MAX_KEY_LEN)
		return CDS_FT_STATUS_INVALID_ARGUMENT_ERROR;
	attr->max_key_len = max_key_len;
	return CDS_FT_STATUS_OK;
}

enum cds_ft_status cds_ft_group_attr_set_key_map(struct cds_ft_group_attr *attr,
		const uint8_t *key_to_ordinal, const uint8_t *ordinal_to_key)
{
#ifndef FEATURE_FT_KEY_MAP
	/* Built without non-identity key-map support (byte-ordinal keys only). */
	(void) attr;
	(void) key_to_ordinal;
	(void) ordinal_to_key;
	return CDS_FT_STATUS_NOT_SUPPORTED;
#else
	size_t i;

	if (!key_to_ordinal || !ordinal_to_key)
		return CDS_FT_STATUS_INVALID_ARGUMENT_ERROR;
	/*
	 * Verify the two maps are exact inverse permutations.  Checking
	 * ordinal_to_key[key_to_ordinal[i]] == i for every i is sufficient:
	 *   - it forces key_to_ordinal to be injective, hence a bijection
	 *     over the byte values;
	 *   - it forces ordinal_to_key to be its inverse, hence also a
	 *     bijection.
	 * So both maps are valid permutations.
	 */
	for (i = 0; i < sizeof(attr->key_map.key_to_ordinal); i++) {
		if (ordinal_to_key[key_to_ordinal[i]] != i)
			return CDS_FT_STATUS_INVALID_ARGUMENT_ERROR;
	}
	attr->key_map.identity = false;
	memcpy(attr->key_map.key_to_ordinal, key_to_ordinal, sizeof(attr->key_map.key_to_ordinal));
	memcpy(attr->key_map.ordinal_to_key, ordinal_to_key, sizeof(attr->key_map.ordinal_to_key));
	return CDS_FT_STATUS_OK;
#endif /* FEATURE_FT_KEY_MAP */
}

enum cds_ft_status cds_ft_group_attr_set_lookup_optimization(
		struct cds_ft_group_attr *attr,
		enum cds_ft_lookup_optimization opt)
{
	switch (opt) {
	case CDS_FT_LOOKUP_OPTIMIZE_EAGER:
		attr->speculative = false;
		attr->flags &= ~CDS_FT_FLAG_SKIP_COMPRESSED;
		return CDS_FT_STATUS_OK;
	case CDS_FT_LOOKUP_OPTIMIZE_SPECULATIVE:
		/*
		 * Speculative descent always works.  Opportunistically
		 * enable the skip-compressed pointer encoding when the
		 * arch supports it.  On archs without it, the descent
		 * still skips per-step byte compares.  It only lacks the
		 * extra compressed-CL bypass.
		 */
		attr->speculative = true;
#ifdef FEATURE_FT_SKIP_COMPRESSED
		if (ft_skip_compressed_validate())
			attr->flags |= CDS_FT_FLAG_SKIP_COMPRESSED;
#endif
		return CDS_FT_STATUS_OK;
	}
	return CDS_FT_STATUS_INVALID_ARGUMENT_ERROR;
}

enum cds_ft_status cds_ft_group_attr_set_speculative_key_offset(
		struct cds_ft_group_attr *attr,
		size_t key_offset)
{
	if (!attr)
		return CDS_FT_STATUS_INVALID_ARGUMENT_ERROR;
	attr->speculative_key_offset = key_offset;
	attr->speculative_key_offset_set = true;
	return CDS_FT_STATUS_OK;
}

enum cds_ft_status cds_ft_group_attr_set_key_len_offset(
		struct cds_ft_group_attr *attr,
		size_t offset)
{
	if (!attr)
		return CDS_FT_STATUS_INVALID_ARGUMENT_ERROR;
	attr->key_len_offset = offset;
	attr->key_len_offset_set = true;
	return CDS_FT_STATUS_OK;
}

enum cds_ft_status cds_ft_group_attr_set_ordered_list(
		struct cds_ft_group_attr *attr, bool ordered_list)
{
	if (!attr)
		return CDS_FT_STATUS_INVALID_ARGUMENT_ERROR;
	attr->ordered_list_set = ordered_list;
	return CDS_FT_STATUS_OK;
}

/*
 * ☞ REKEY IS OPT-IN, and the default is OFF.  (MATHIEU, 2026-09-20.)
 *
 * There are two reasons.  The second is a correctness one.
 *
 * 1. A move can start at any time.  So a trie that can host an in-trie MOVE
 *    has to carry the COHERENT lookup specializations.  With them, every
 *    exact, partial, longest-match and candidate lookup can descend
 *    twice.  A trie that will never rekey pays for a capability it never
 *    uses.  This flag is what lets ft_install_lookup_ops select the plain
 *    variants instead.
 *
 * 2. Under CDS_FT_WRITER_EXTERNAL_SYNC the move gate's grace period is taken
 *    while the APPLICATION holds its own writer exclusion.  The library can
 *    neither drop that exclusion nor get outside of it.  Opting IN there
 *    turns on @rekey_always_coherent, which removes that grace period
 *    entirely.  So the opt-in is also the place where the library decides
 *    how to serve the request.  See cds_ft::rekey_always_coherent.
 *
 * ☠ A REFUSAL IS A CLAIM ABOUT THE TRIE, not a return code.  A caller that
 * does not opt in gets CDS_FT_STATUS_NOT_SUPPORTED from the rekey entries,
 * NOT a silent no-op.  Tests that exercise rekey must opt in.  Both suites
 * carry a positive control that FAILS when no rekey actually ran.  Without
 * it, a missed creator reads as a green suite with zero rekey coverage.
 */
enum cds_ft_status cds_ft_group_attr_set_rekey(
		struct cds_ft_group_attr *attr, bool rekey)
{
	if (!attr)
		return CDS_FT_STATUS_INVALID_ARGUMENT_ERROR;
	attr->rekey_set = rekey;
	return CDS_FT_STATUS_OK;
}

enum cds_ft_status cds_ft_group_attr_set_rekey_hold_tries(
		struct cds_ft_group_attr *attr, unsigned int nr_tries)
{
	if (!attr || !nr_tries)
		return CDS_FT_STATUS_INVALID_ARGUMENT_ERROR;
	attr->rekey_hold_tries = nr_tries;
	return CDS_FT_STATUS_OK;
}

enum cds_ft_status cds_ft_group_attr_set_rank_stats(
		struct cds_ft_group_attr *attr, bool rank_stats)
{
	if (!attr)
		return CDS_FT_STATUS_INVALID_ARGUMENT_ERROR;
	attr->rank_stats_set = rank_stats;
	return CDS_FT_STATUS_OK;
}

enum cds_ft_status cds_ft_group_attr_set_rank_uncounted_depth(
		struct cds_ft_group_attr *attr, unsigned int depth)
{
	if (!attr || depth > FT_MAX_KEY_LEN)
		return CDS_FT_STATUS_INVALID_ARGUMENT_ERROR;
	attr->rank_uncounted_depth = depth;
	return CDS_FT_STATUS_OK;
}

enum cds_ft_status cds_ft_group_attr_set_rank_dynamic(
		struct cds_ft_group_attr *attr, bool dynamic)
{
	if (!attr)
		return CDS_FT_STATUS_INVALID_ARGUMENT_ERROR;
	attr->rank_dynamic = dynamic;
	return CDS_FT_STATUS_OK;
}

enum cds_ft_status cds_ft_group_attr_set_rank_root_split(
		struct cds_ft_group_attr *attr, bool root_split)
{
	if (!attr)
		return CDS_FT_STATUS_INVALID_ARGUMENT_ERROR;
	attr->rank_root_split = root_split;
	return CDS_FT_STATUS_OK;
}

enum cds_ft_status cds_ft_group_attr_set_rank_reader_promote(
		struct cds_ft_group_attr *attr, bool reader_promote)
{
	if (!attr)
		return CDS_FT_STATUS_INVALID_ARGUMENT_ERROR;
	attr->rank_reader_promote = reader_promote;
	return CDS_FT_STATUS_OK;
}

enum cds_ft_status cds_ft_group_attr_set_numa_policy(
		struct cds_ft_group_attr *attr,
		enum cds_ft_numa_policy policy)
{
	switch (policy) {
	case CDS_FT_NUMA_DEFAULT:
	case CDS_FT_NUMA_INTERLEAVE:
	case CDS_FT_NUMA_LOCAL:
		attr->numa_policy = policy;
		return CDS_FT_STATUS_OK;
	}
	return CDS_FT_STATUS_INVALID_ARGUMENT_ERROR;
}

enum cds_ft_status cds_ft_group_attr_set_optimize(
		struct cds_ft_group_attr *attr,
		enum cds_ft_optimize opt)
{
	switch (opt) {
	case CDS_FT_OPTIMIZE_THROUGHPUT:
	case CDS_FT_OPTIMIZE_RSS:
		attr->optimize = opt;
		return CDS_FT_STATUS_OK;
	}
	return CDS_FT_STATUS_INVALID_ARGUMENT_ERROR;
}

enum cds_ft_status cds_ft_group_attr_set_writer_sync(
		struct cds_ft_group_attr *attr,
		enum cds_ft_writer_sync sync)
{
	switch (sync) {
	case CDS_FT_WRITER_LOCK_COARSE:
	case CDS_FT_WRITER_LOCK_FINE:
	case CDS_FT_WRITER_EXTERNAL_SYNC:
		attr->writer_sync = sync;
		attr->writer_sync_set = true;
		return CDS_FT_STATUS_OK;
	}
	return CDS_FT_STATUS_INVALID_ARGUMENT_ERROR;
}

enum cds_ft_status cds_ft_attr_create(struct cds_ft_attr **result)
{
	struct cds_ft_attr *attr = calloc(1, sizeof(struct cds_ft_attr));

	if (!attr) {
		*result = NULL;
		return CDS_FT_STATUS_MEMORY_ERROR;
	}
	/*
	 * The per-instance attr carries two flags.  calloc leaves both
	 * false, which is the default:
	 *   - @exclusive false: concurrent RCU readers are permitted (see
	 *     cds_ft_attr_set_exclusive);
	 *   - @speculative_keys_disabled false: the trie inherits the
	 *     group's setting (see cds_ft_attr_set_speculative_keys).
	 */
	*result = attr;
	return CDS_FT_STATUS_OK;
}

void cds_ft_attr_destroy(struct cds_ft_attr *attr)
{
	free(attr);
}

enum cds_ft_status cds_ft_attr_set_exclusive(struct cds_ft_attr *attr,
		bool exclusive)
{
	attr->exclusive = exclusive;
	return CDS_FT_STATUS_OK;
}

enum cds_ft_status cds_ft_attr_set_speculative_keys(struct cds_ft_attr *attr,
		bool enabled)
{
	if (!attr)
		return CDS_FT_STATUS_INVALID_ARGUMENT_ERROR;
	attr->speculative_keys_disabled = !enabled;
	return CDS_FT_STATUS_OK;
}

/*
 * Abort in a debug build when the caller of @what is inside a read-side
 * section of @ft's flavor.  read_ongoing() returns the read-side
 * nesting of every flavor but QSBR.  Under QSBR it returns whether the
 * thread is online, and a QSBR section leaves no trace.  So take the
 * thread offline and ask again.  Offline is a no-op for the other
 * flavors, which still return their nesting.  QSBR then returns 0: the
 * check cannot see its sections.  The offline time is a quiescent
 * state, which the grace period of the call is anyway.
 */
static
void ft_assert_no_read_section(struct cds_ft *ft, const char *what)
{
#if defined(DEBUG_RCU) || defined(CONFIG_RCU_DEBUG)
	const struct rcu_flavor_struct *flavor = ft->group->flavor;
	int nesting;

	if (!flavor->read_ongoing())
		return;
	flavor->thread_offline();
	nesting = flavor->read_ongoing();
	flavor->thread_online();
	if (caa_unlikely(nesting)) {
		fprintf(stderr, "FT: %s called inside a read-side section\n",
			what);
		fflush(stderr);
		abort();
	}
#else
	(void) ft;
	(void) what;
#endif
}

/*
 * TEST/DEBUG (NOT public API).  Make cds_ft_make_exclusive call
 * @fn(@ft, @arg) between its grace period and its store to
 * @exclusive, in debug builds.  A test uses it to run a reader
 * there.  A NULL @fn removes the hook.
 */
static void (*ft_test_make_exclusive_hook)(struct cds_ft *, void *);
static void *ft_test_make_exclusive_arg;

void _cds_ft_debug_make_exclusive_hook(void (*fn)(struct cds_ft *, void *),
		void *arg);
void _cds_ft_debug_make_exclusive_hook(void (*fn)(struct cds_ft *, void *),
		void *arg)
{
	ft_test_make_exclusive_arg = arg;
	ft_test_make_exclusive_hook = fn;
}

void cds_ft_make_exclusive(struct cds_ft *ft)
{
	ft_assert_no_read_section(ft, "cds_ft_make_exclusive");
	CDS_FT_SCOPED_WRITER(ft);
	if (ft->exclusive)
		return;
	/* The debug detector: see FT_EXCL_GOING_DRAINED. */
	ft_excl_going_set(ft, FT_EXCL_GOING_GP);
	ft_writer_lock_gp_wait(ft);
	ft_excl_going_set(ft, FT_EXCL_GOING_DRAINED);
#if defined(DEBUG_RCU) || defined(CONFIG_RCU_DEBUG)
	if (ft_test_make_exclusive_hook)
		ft_test_make_exclusive_hook(ft, ft_test_make_exclusive_arg);
#endif
	ft->exclusive = true;
	ft_forget_key_len_walk(ft);
}

void cds_ft_make_shared(struct cds_ft *ft)
{
	CDS_FT_SCOPED_WRITER(ft);
	ft_excl_going_set(ft, FT_EXCL_GOING_NONE);
	ft->exclusive = false;
}

bool cds_ft_is_exclusive(const struct cds_ft *ft)
{
	return ft->exclusive;
}

bool cds_ft_excl_validate_enabled(void)
{
#ifdef FEATURE_FT_EXCL_VALIDATE
	return true;
#else
	return false;
#endif
}

bool cds_ft_merge_enabled(void)
{
#ifdef NO_FEATURE_FT_MERGE
	return false;
#else
	return true;
#endif
}

bool cds_ft_verify_at_mutation_enabled(void)
{
#ifdef FEATURE_FT_VERIFY_AT_MUTATION
	return true;
#else
	return false;
#endif
}

/*
 * Set the verify-at-mutation sampling period for @ft.  When the
 * library is built with -DFEATURE_FT_VERIFY_AT_MUTATION, the writer
 * scope-exit hook runs cds_ft_verify once every @period mutations.
 *
 *   period == 0 : disable the verify walk on this trie (the
 *                 increment-and-compare still runs in the hook).
 *   period == 1 : verify at every mutation (the historical
 *                 -DFEATURE_FT_VERIFY_AT_MUTATION cadence).
 *   period >  1 : verify every @period mutations -- useful on large
 *                 tries where O(N) per mutation is impractical.
 *
 * The counter is reset to 0 on each period boundary.  So it never
 * exceeds @period - 1.  Long-running workloads have no overflow and
 * no cadence drift to worry about.
 *
 * Returns CDS_FT_STATUS_OK on success.  Returns
 * CDS_FT_STATUS_NOT_SUPPORTED if the library was built without
 * FEATURE_FT_VERIFY_AT_MUTATION.  The call reports the mismatch
 * loudly rather than silently doing nothing.  So a test that relies
 * on the verify cadence cannot accidentally run with
 * verify-at-mutation compiled out.  Use
 * cds_ft_verify_at_mutation_enabled() to gate the call.
 *
 * Write-side only (mutex-held); not safe to call concurrently
 * with writers on the same trie.
 */
enum cds_ft_status cds_ft_verify_at_mutation_period_set(struct cds_ft *ft,
		unsigned long period)
{
#ifdef FEATURE_FT_VERIFY_AT_MUTATION
	ft->verify_at_mutation_period = period;
	ft->verify_at_mutation_counter = 0;
	return CDS_FT_STATUS_OK;
#else
	(void) ft;
	(void) period;
	return CDS_FT_STATUS_NOT_SUPPORTED;
#endif
}

/*
 * Read the verify-at-mutation sampling period for @ft into
 * *@period.
 *
 * Returns CDS_FT_STATUS_OK on success.  Returns
 * CDS_FT_STATUS_NOT_SUPPORTED if the library was built without
 * FEATURE_FT_VERIFY_AT_MUTATION.  This distinguishes the
 * build-disabled case from a runtime period == 0.
 */
enum cds_ft_status cds_ft_verify_at_mutation_period_get(
		const struct cds_ft *ft, unsigned long *period)
{
#ifdef FEATURE_FT_VERIFY_AT_MUTATION
	*period = ft->verify_at_mutation_period;
	return CDS_FT_STATUS_OK;
#else
	(void) ft;
	(void) period;
	return CDS_FT_STATUS_NOT_SUPPORTED;
#endif
}

enum cds_ft_status _cds_ft_group_create(const struct cds_ft_group_attr *attr,
		struct cds_ft_group **result_ft_group,
		const struct rcu_flavor_struct *flavor)
{
	struct cds_ft_group *ft_group;
	size_t key_len = CDS_FT_LEN_DEFAULT,
	       max_key_len = FT_MAX_KEY_LEN;

	ft_specialized_scan_layout_assert();
	if (attr) {
		key_len = attr->key_len;
		max_key_len = attr->max_key_len;
	}
	/* max_tree_depth 0 is for pointer to root node */
	if (key_len != CDS_FT_LEN_VARIABLE && key_len > max_key_len) {
		*result_ft_group = NULL;
		return CDS_FT_STATUS_INVALID_ARGUMENT_ERROR;
	}
	/*
	 * At an uncounted depth of the key length or more, every node is
	 * uncounted, and every count query walks the whole trie.  The depth
	 * is ignored without rank stats.
	 */
	if (attr && attr->rank_stats_set && attr->rank_uncounted_depth >=
			(key_len != CDS_FT_LEN_VARIABLE ? key_len : max_key_len)) {
		*result_ft_group = NULL;
		return CDS_FT_STATUS_INVALID_ARGUMENT_ERROR;
	}
	/*
	 * Refuse the root split without rank stats.  The uncounted depth
	 * and the dynamic mode are ignored there, but the root split can be
	 * neither kept nor ignored:
	 *   - kept, its bulk ops would find no per-node count of the keys
	 *     they move, and would walk each moved subtree;
	 *   - ignored, a caller who asked for a cheap cds_ft_count_keys
	 *     would get an O(size) one, with no warning.
	 */
	if (attr && attr->rank_root_split && !attr->rank_stats_set) {
		*result_ft_group = NULL;
		return CDS_FT_STATUS_INVALID_ARGUMENT_ERROR;
	}
	/*
	 * Refuse reader promotion without the dynamic mode, or without FINE
	 * writers.  The other writer syncs take no node lock, so their
	 * writers make no node uncounted.  With CDS_FT_WRITER_EXTERNAL_SYNC,
	 * a reader would also write without the application's lock.
	 */
	if (attr && attr->rank_reader_promote &&
			(!attr->rank_stats_set || !attr->rank_dynamic ||
			 (attr->writer_sync_set &&
			  attr->writer_sync != CDS_FT_WRITER_LOCK_FINE))) {
		*result_ft_group = NULL;
		return CDS_FT_STATUS_INVALID_ARGUMENT_ERROR;
	}
	/* Aligned for the counters at its end (see struct cds_ft_group). */
	if (posix_memalign((void **) &ft_group, CAA_CACHE_LINE_SIZE,
			sizeof(*ft_group))) {
		*result_ft_group = NULL;
		return CDS_FT_STATUS_MEMORY_ERROR;
	}
	memset(ft_group, 0, sizeof(*ft_group));
	/*
	 * Each group holds a reference on the commit engine's per-CPU state.
	 * Fail here, not at a commit.
	 */
	if (urcu_txn_cache_get()) {
		free(ft_group);
		*result_ft_group = NULL;
		return CDS_FT_STATUS_MEMORY_ERROR;
	}
	ft_group->key_len = key_len;
	ft_group->max_key_len = max_key_len;
	ft_group->max_tree_depth = max_key_len + 1;
	assert(ft_group->max_tree_depth <= FT_MAX_DEPTH);
	ft_group->flavor = flavor;
	pthread_mutex_init(&ft_group->arena_lock, NULL);
	if (attr) {
		ft_group->key_map = attr->key_map;
		ft_group->flags = attr->flags;
		ft_group->speculative = attr->speculative;
		ft_group->speculative_key_offset = attr->speculative_key_offset;
		ft_group->speculative_key_offset_set = attr->speculative_key_offset_set;
		ft_group->key_len_offset = attr->key_len_offset;
		ft_group->key_len_offset_set = attr->key_len_offset_set;
		ft_group->ordered_list_set = attr->ordered_list_set;
		ft_group->rekey_set = attr->rekey_set;
		ft_group->rekey_hold_tries = attr->rekey_hold_tries;
		ft_group->rank_stats_set = attr->rank_stats_set;
		ft_group->numa_policy = attr->numa_policy;
		ft_group->optimize = attr->optimize;
		/*
		 * DLM (per-node lock-sets) is the default.  calloc-zero is not a
		 * valid strategy any more: the enumerator that occupied 0 is
		 * gone.  Hence @writer_sync_set.  Unset means "no choice
		 * made", which resolves to LOCK_FINE.
		 */
		ft_group->writer_sync = attr->writer_sync_set ?
			attr->writer_sync : CDS_FT_WRITER_LOCK_FINE;
		/*
		 * Rank stats keep the requested writer sync
		 * (cds_ft_group_attr_set_rank_stats).  The uncounted depth and
		 * the dynamic mode mean nothing without rank stats.
		 */
		if (ft_group->rank_stats_set) {
			ft_group->rank_uncounted_depth =
				attr->rank_uncounted_depth;
			ft_group->rank_dynamic = attr->rank_dynamic;
			ft_group->rank_root_split = attr->rank_root_split;
			ft_group->rank_reader_promote =
				attr->rank_reader_promote;
		}
	} else {
		/*
		 * NULL attr: mirror the defaults set by
		 * cds_ft_group_attr_create:
		 *   - identity key map;
		 *   - SPECULATIVE lookup optimization, with opportunistic
		 *     SKIP_COMPRESSED on supported archs;
		 *   - the DEFAULT NUMA policy: interleave unless the process
		 *     set an explicit preference (see ft_apply_interleave).
		 */
		ft_group->key_map.identity = true;
		ft_group->speculative = true;
#ifdef FEATURE_FT_SKIP_COMPRESSED
		if (ft_skip_compressed_validate())
			ft_group->flags |= CDS_FT_FLAG_SKIP_COMPRESSED;
#endif
		ft_group->ordered_list_set = true;	/* on by default; see attr_create */
		ft_group->rekey_set = false;		/* OFF by default: opt-in */
		ft_group->numa_policy = CDS_FT_NUMA_DEFAULT;
		ft_group->optimize = CDS_FT_OPTIMIZE_THROUGHPUT;
		ft_group->writer_sync = CDS_FT_WRITER_LOCK_FINE;	/* DLM default */
	}
	if (!ft_group->rekey_hold_tries)
		ft_group->rekey_hold_tries = FT_REKEY_HOLD_DEFAULT_TRIES;

	*result_ft_group = ft_group;
	FT_TP(group_create, (const void *) ft_group);
	return CDS_FT_STATUS_OK;
}

static bool ft_group_barrier_allowed(const struct cds_ft_group *ft_group,
		const char *site);

enum cds_ft_status cds_ft_group_destroy(struct cds_ft_group *ft_group)
{
	if (uatomic_load(&ft_group->nr_ft_instances, CMM_RELAXED) != 0)
		return CDS_FT_STATUS_BUSY_ERROR;
	if (!ft_group_barrier_allowed(ft_group, "cds_ft_group_destroy"))
		return CDS_FT_STATUS_INVALID_ARGUMENT_ERROR;
	FT_TP(group_destroy, (const void *) ft_group);
	/*
	 * Wait for the deferred frees of every trie of the group.  A
	 * pending callback would touch an arena after it is freed below.
	 * rcu_barrier alone is not enough.  A slot in an open batch of a
	 * slab cache has no callback queued, and a reader may still use
	 * it.  So ft_group_cache_shrink() first hands the open batches
	 * to call_rcu, then calls rcu_barrier.  This is the one wait of
	 * the teardown, and the point where the group's memory is known
	 * to be returned.
	 */
	ft_group_cache_shrink(ft_group);
	/*
	 * All tries are destroyed (nr_ft_instances == 0).  So every
	 * allocated ordered-list cell and every allocated internal or
	 * compressed node should have had its free issued (the balances
	 * count a free when it is issued).  Both balances are group-scoped
	 * because the bulk ops migrate cells and nodes between the group's
	 * tries.
	 */
	if (ft_debug_counters() &&
	    ft_group->nr_cells_allocated != ft_group->nr_cells_freed) {
		fprintf(stderr,
			"[error] Fractal Trie leaked %ld ordered-list cells. Allocated: %lu, freed: %lu.\n",
			(long) (ft_group->nr_cells_allocated - ft_group->nr_cells_freed),
			ft_group->nr_cells_allocated, ft_group->nr_cells_freed);
	}
	if (ft_debug_counters() &&
	    ft_group->nr_nodes_allocated != ft_group->nr_nodes_freed) {
		fprintf(stderr, "[error] Fractal Trie leaked %ld nodes. Allocated: %lu, freed: %lu.\n",
			(long) (ft_group->nr_nodes_allocated - ft_group->nr_nodes_freed),
			ft_group->nr_nodes_allocated, ft_group->nr_nodes_freed);
		fprintf(stderr, "  internal: alloc=%lu freed=%lu leaked=%ld\n",
			ft_group->nr_internal_alloc, ft_group->nr_internal_freed,
			(long) (ft_group->nr_internal_alloc - ft_group->nr_internal_freed));
		fprintf(stderr, "  compressed: alloc=%lu freed=%lu leaked=%ld\n",
			ft_group->nr_compressed_alloc, ft_group->nr_compressed_freed,
			(long) (ft_group->nr_compressed_alloc - ft_group->nr_compressed_freed));
	}
	cds_ft_free_all_arenas(ft_group);
	pthread_mutex_destroy(&ft_group->arena_lock);
	free(ft_group);
	/*
	 * Drop the group's reference on the commit engine's state.  The last
	 * group drains the retired descriptors; the barrier above ran their
	 * batch callbacks.
	 */
	urcu_txn_cache_put();
	return CDS_FT_STATUS_OK;
}

#ifdef DEBUG_COUNTERS
/*
 * DEBUG_COUNTERS-only cell leak introspection (no public header decl; tests
 * weak-reference it).  Reports the group's ordered-list cell alloc / free
 * balance.
 *
 * Cells migrate between the group's tries via the bulk ops.  So the balance
 * is meaningful only at group granularity.  After every trie is drained,
 * @allocated should equal @freed.
 *
 * Caller must ensure no concurrent cell mutation.
 */
void cds_ft_debug_cell_balance(const struct cds_ft_group *group,
		unsigned long *allocated, unsigned long *freed)
{
	if (allocated)
		*allocated = group->nr_cells_allocated;
	if (freed)
		*freed = group->nr_cells_freed;
}

/*
 * DEBUG_COUNTERS-only node leak introspection (no public header decl; tests
 * weak-reference it).  Reports the group's internal/compressed node alloc /
 * free balance.
 *
 * Nodes migrate between the group's tries via the bulk ops.  So the balance
 * is meaningful only at group granularity.  After every trie is drained,
 * @allocated should equal @freed.
 *
 * Caller must ensure no concurrent node mutation.
 */
void cds_ft_debug_node_balance(const struct cds_ft_group *group,
		unsigned long *allocated, unsigned long *freed)
{
	if (allocated)
		*allocated = group->nr_nodes_allocated;
	if (freed)
		*freed = group->nr_nodes_freed;
}

/*
 * Report how many up-walks started on a duplicate-chain MEMBER and hopped to
 * its head (ft_ext_head_word).
 *
 * This is the positive control for the same-parent splice oracle.  A run of
 * the oracle's merge flavours that never took that branch has not exercised
 * what it claims to.  Test-only, no public header declaration.
 */
void cds_ft_debug_ext_member_hops(const struct cds_ft_group *group,
		unsigned long *hops)
{
	if (hops)
		*hops = group->nr_ext_member_hops;
}
#endif

/*
 * Root-is-internal probe (no public header decl; the inv suite weak-references
 * it).  Reads ft->root under the caller's RCU read lock and returns whether it
 * tags a plain internal node.
 *
 * The inv suite uses it to sample the root CONCURRENTLY with a re-rooting
 * bulk op (graft_swap).  No mutator should ever publish a
 * transient compressed / skip-compressed root.  If one did, it would show up
 * here.  A post-op probe cannot see it, because it runs after
 * canonicalization.
 */
int cds_ft_debug_root_is_internal(struct cds_ft *ft);
int cds_ft_debug_root_is_internal(struct cds_ft *ft)
{
	/*
	 * Resolve a flip proxy.  The empty-dst root-level graft fuses the root
	 * swap with the ordered-list head/tail transfer in one flip.  That
	 * parks a transient proxy here.  The proxy resolves to an internal
	 * node in BOTH phases (old empty root XOR new src root).  So the
	 * root-always-internal invariant this probe checks still holds
	 * through the flip.
	 */
	struct cds_ft_inode_flag *rf = ft_root_dereference(ft);

	return ft_node_internal(rf) ? 1 : 0;
}

/*
 * Install per-API lookup function pointers on @ft based on group
 * flags.  Called once at cds_ft_create.  Pointers are stable for
 * the trie's lifetime because the group flags (key_map.identity,
 * CDS_FT_FLAG_SKIP_COMPRESSED) are immutable after group creation.
 */
static
void ft_install_lookup_ops(struct cds_ft *ft)
{
	const struct cds_ft_group *group = ft->group;
	bool sc = ft_group_skip_compressed(group);
	/*
	 * Limit-none relational entries.  Resolve the immutable use_keycopy
	 * config once and install the matching specialization.  Then
	 * cds_ft_lookup_le/ge/lt/gt (and cds_ft_next/prev) tail-call through
	 * @ft with no per-call config branch.
	 *
	 * This is independent of key_map.identity: ft_speculative_keycopy
	 * handles non-identity via ft_key_to_ordinals.  So it is installed
	 * before the early non-identity return below.
	 */
	bool kc = ft->speculative_key_offset_active && group->speculative &&
			(group->flags & CDS_FT_FLAG_SKIP_COMPRESSED);

	/*
	 * REKEY-coherent relational entries, which check the move count.
	 * They fall through to the plain specializations below
	 * whenever no move is in flight.  @kc is necessarily false here,
	 * because rekey_coherence implies !speculative_key_offset_active.  So
	 * only the EAGER siblings exist.
	 */
	if (ft->rekey_coherence) {
		assert(!kc);
		ft->lookup_le_fn = ft_ineq_le_coherent;
		ft->lookup_ge_fn = ft_ineq_ge_coherent;
		ft->lookup_lt_fn = ft_ineq_lt_coherent;
		ft->lookup_gt_fn = ft_ineq_gt_coherent;
	} else {
		ft->lookup_le_fn = kc ? ft_ineq_le_keycopy : ft_ineq_le_eager;
		ft->lookup_ge_fn = kc ? ft_ineq_ge_keycopy : ft_ineq_ge_eager;
		ft->lookup_lt_fn = kc ? ft_ineq_lt_keycopy : ft_ineq_lt_eager;
		ft->lookup_gt_fn = kc ? ft_ineq_gt_keycopy : ft_ineq_gt_eager;
	}

	/*
	 * Iter-form lookup_iter_fn.  The iter always carries ordinals-mapped
	 * key bytes (see cds_ft_iter_set_key).  So the non-identity key_map
	 * case is handled at iter-set time.  The lookup-time inner only
	 * needs (skip_compressed) specialization.
	 */
	/*
	 * REKEY-coherent iterator exact lookup (opt-in) swaps in the
	 * coherent variant.  It needs no key map (iter holds ordinal bytes).
	 */
	if (ft->rekey_coherence)
		ft->lookup_iter_fn = sc
			? ft_lookup_iter_precise_coherent_sc
			: ft_lookup_iter_precise_coherent_nosc;
	else
		ft->lookup_iter_fn = sc
			? ft_lookup_iter_precise_sc : ft_lookup_iter_precise_nosc;
	ft->lookup_iter_plain_fn = sc
		? ft_lookup_iter_precise_sc : ft_lookup_iter_precise_nosc;
	/*
	 * Partial-match (tracking=PARTIAL) is precise descent.  Iter form
	 * has no non-identity issue (iter holds ordinals already).
	 * Longest-match (tracking=LONGEST) is also always precise descent.
	 * Same shape as partial.  REKEY-coherent tries take the two
	 * descents for both while a move is in flight, as for the exact
	 * lookup.
	 */
	if (ft->rekey_coherence) {
		ft->lookup_partial_iter_fn = sc
			? ft_lookup_partial_iter_coherent_sc
			: ft_lookup_partial_iter_coherent_nosc;
		ft->lookup_longest_match_iter_fn = sc
			? ft_lookup_longest_match_iter_coherent_sc
			: ft_lookup_longest_match_iter_coherent_nosc;
	} else {
		ft->lookup_partial_iter_fn = sc
			? ft_lookup_partial_iter_sc
			: ft_lookup_partial_iter_nosc;
		ft->lookup_longest_match_iter_fn = sc
			? ft_lookup_longest_match_iter_sc
			: ft_lookup_longest_match_iter_nosc;
	}
#ifdef FEATURE_FT_KEY_MAP
	if (caa_unlikely(!group->key_map.identity)) {
		/* REKEY-coherent lookups swap in the coherent variants. */
		ft->lookup_key_fn = ft->rekey_coherence ?
			ft_lookup_key_coherent_nonidentity :
			ft_lookup_key_nonidentity;
		ft->lookup_candidate_key_fn = ft->rekey_coherence ?
			ft_lookup_candidate_key_coherent_nonidentity :
			ft_lookup_candidate_key_nonidentity;
		ft->lookup_partial_key_fn = ft->rekey_coherence ?
			ft_lookup_partial_key_coherent_nonidentity :
			ft_lookup_partial_key_nonidentity;
		ft->lookup_longest_match_key_fn = ft->rekey_coherence ?
			ft_lookup_longest_match_key_coherent_nonidentity :
			ft_lookup_longest_match_key_nonidentity;
		return;
	}
#endif
	/*
	 * REKEY-coherent lookups (opt-in) swap in the coherent variants.
	 * The plain variants are unchanged otherwise.
	 */
	if (ft->rekey_coherence)
		ft->lookup_key_fn = sc
			? ft_lookup_precise_coherent_sc
			: ft_lookup_precise_coherent_nosc;
	else
		ft->lookup_key_fn = sc
			? ft_lookup_precise_sc : ft_lookup_precise_nosc;
	if (ft->rekey_coherence)
		ft->lookup_candidate_key_fn = sc
			? ft_lookup_cand_coherent_sc
			: ft_lookup_cand_coherent_nosc;
	else
		ft->lookup_candidate_key_fn = sc
			? ft_lookup_cand_sc : ft_lookup_cand_nosc;
	if (ft->rekey_coherence) {
		ft->lookup_partial_key_fn = sc
			? ft_lookup_partial_key_coherent_sc
			: ft_lookup_partial_key_coherent_nosc;
		ft->lookup_longest_match_key_fn = sc
			? ft_lookup_longest_match_key_coherent_sc
			: ft_lookup_longest_match_key_coherent_nosc;
	} else {
		ft->lookup_partial_key_fn = sc
			? ft_lookup_partial_key_sc : ft_lookup_partial_key_nosc;
		ft->lookup_longest_match_key_fn = sc
			? ft_lookup_longest_match_key_sc
			: ft_lookup_longest_match_key_nosc;
	}
}

enum cds_ft_status cds_ft_create(struct cds_ft_group *ft_group,
		const struct cds_ft_attr *attr,
		struct cds_ft **result_ft)
{
	struct cds_ft *ft;
	struct cds_ft_inode *root_node;
	struct cds_ft_metadata *metadata;
	const struct cds_ft_type *type0 = &ft_types[0];

	/*
	 * Use posix_memalign, not calloc.  The trie pointer is stored in the
	 * TRANSACTED metadata->parent slot of its root (ft_trie_parent).  So
	 * it must clear FT's whole in-band tag.  malloc only promises
	 * _Alignof(max_align_t).  That is 16 on LP64, but 8 on common 32-bit
	 * ABIs, which would let a trie pointer alias the tag space.  Freed
	 * with free() as before.  The lane's want set asks for cache-line
	 * alignment (struct ft_lane): take the larger of the two.
	 */
	if (posix_memalign((void **) &ft,
			FT_PARENT_TRIE_ALIGN > _Alignof(struct cds_ft) ?
				FT_PARENT_TRIE_ALIGN : _Alignof(struct cds_ft),
			sizeof(*ft))) {
		*result_ft = NULL;
		return CDS_FT_STATUS_MEMORY_ERROR;
	}
	memset(ft, 0, sizeof(*ft));
	urcu_posix_assert(!((uintptr_t) ft & FT_PARENT_TAG_MASK));
	ft->group = ft_group;
	/* Every trie has cells.  Only the list links follow the group's mode. */
	ft->cell_links = ft_group->ordered_list_set;
	/* Cache the group's order-statistics mode (per-node nr_keys upkeep). */
	ft->rank_stats = ft_group->rank_stats_set;
	ft->rank_uncounted_depth = ft_group->rank_uncounted_depth;
	ft->rank_dynamic = ft_group->rank_dynamic;
	ft->rank_root_split = ft_group->rank_root_split;
	ft->rank_reader_promote = ft_group->rank_reader_promote;
	ft->rank_state = ft->rank_stats &&
		(ft->rank_uncounted_depth || ft->rank_dynamic ||
		 ft->rank_root_split);
	/*
	 * Without an uncounted depth, no node starts uncounted because of
	 * its start depth, not even the root.  The dynamic mode demotes the
	 * hot nodes, the root included.
	 *
	 * The root split pins the root uncounted, as an uncounted depth of
	 * 1 or more does.  Only the root has the start depth 0, so a depth
	 * of 1 makes only the root uncounted.  The count of the trie is then
	 * in the shards (ft_root_split_add).
	 */
	ft->rank_initial_depth = ft->rank_uncounted_depth;
	if (ft->rank_root_split && !ft->rank_initial_depth)
		ft->rank_initial_depth = 1;
	if (ft->rank_root_split) {
		int n = get_possible_cpus_array_len();

		if (n < 1)
			n = 1;
		/*
		 * Allocate the shards here, never lazily.  An add follows a
		 * publish which already took effect, so the add must not
		 * fail.  Align the array, so that each shard has a cache line
		 * of its own.
		 */
		if (posix_memalign((void **) &ft->root_shards,
				CAA_CACHE_LINE_SIZE,
				(size_t) n * sizeof(struct ft_root_shard))) {
			free(ft);
			*result_ft = NULL;
			return CDS_FT_STATUS_MEMORY_ERROR;
		}
		memset(ft->root_shards, 0,
			(size_t) n * sizeof(struct ft_root_shard));
		ft->nr_root_shards = (unsigned int) n;
	}
	/*
	 * A fresh trie's ordinal-cell list is empty.  Init the circular
	 * sentinel so it points at itself.  The zeroed struct would leave it
	 * NULL, which is not a valid empty circular list.  Done
	 * unconditionally, because it is cheap.  Every created trie flows
	 * through here, including the transient detach / merge tries.
	 */
	urcu_txn_sw_list_init(&ft->ord_sentinel);
	/*
	 * The three ownerless words' lock anchors.  A zeroed @state is CLEAN,
	 * which is what ft_dlm_lock_now expects to CAS from.  @kind marks a
	 * lock, so ft_core_node returns NULL for it.
	 */
	memset(&ft->ord_begin_lock, 0, sizeof(ft->ord_begin_lock));
	memset(&ft->ord_end_lock, 0, sizeof(ft->ord_end_lock));
	memset(&ft->root_lock, 0, sizeof(ft->root_lock));
	ft->ord_begin_lock.kind = FT_META_KIND_LOCK;
	ft->ord_end_lock.kind = FT_META_KIND_LOCK;
	ft->root_lock.kind = FT_META_KIND_LOCK;
	/*
	 * Effective per-trie speculative-key state.  It is true when both
	 * hold:
	 *   - the group is configured for speculative result-key capture;
	 *   - this trie did not opt out via
	 *     cds_ft_attr_set_speculative_keys(attr, false).
	 * Set BEFORE ft_install_lookup_ops, which keys @kc off it.  An
	 * opted-out trie then gets the EAGER lookup specializations.
	 */
	ft->speculative_key_offset_active = ft_group->speculative_key_offset_set &&
		(!attr || !attr->speculative_keys_disabled);
	/*
	 * History: REKEY coherence was for a time not an opt-in, and the
	 * opt-in attr was removed.  The reason was that the MOVE GATE
	 * (struct cds_ft::move_active) makes coherence free when no move is
	 * in flight.  So every trie that CAN host an in-trie move carried
	 * the coherent lookup variants and decided per call.  The next
	 * comment says why it is an opt-in again.
	 *
	 * Which tries can host a move: EAGER ones only.  A move changes a
	 * leaf's key, and the library cannot rewrite an application-stored
	 * speculative key.  So a speculative trie must never host a move,
	 * and needs no coherence.  The ordered list is NOT required.  The
	 * readers check the move count, and a continuation descends from the
	 * carried key.  Neither needs a cell.  Set BEFORE
	 * ft_install_lookup_ops, which selects the specializations off it.
	 */
	/*
	 * ☞ AND NOW IT IS AN OPT-IN AGAIN, for a reason the move gate does
	 * not cover.  The note above is still right about COST: the gate
	 * does make coherence free while no move is in flight.  But it
	 * assumed the gate's grace period is always payable.  Under
	 * CDS_FT_WRITER_EXTERNAL_SYNC it is not: it is taken under an
	 * exclusion the library does not own.  So the capability is declared
	 * (cds_ft_group_attr_set_rekey).  A trie that never rekeys carries
	 * no coherent variant at all.
	 *
	 * Which tries can still host a move, given the opt-in: EAGER ones
	 * only.  A move changes a leaf's key, and the library cannot rewrite
	 * an application-stored speculative key.
	 */
	ft->rekey_coherence = ft_group->rekey_set &&
			!ft->speculative_key_offset_active;
	/*
	 * EXTERNAL_SYNC + rekey => readers never leave the coherent path.
	 * So the move gate publishes no mode change and owes no grace
	 * period.  Decided HERE, before ft_install_lookup_ops, and immutable
	 * after it.  The reason is the same as for @rekey_coherence: the
	 * specializations are selected off it.  So a concurrent reader's
	 * fn-ptr choice is race-free.
	 */
	/*
	 * ☠ FROM THE GROUP, NOT FROM @ft->external_sync, WHICH IS NOT SET
	 * YET.  That assignment is ~30 lines below this one.  Reading the
	 * trie's own field here would be a constant false, and the failure
	 * would be SILENT.  Every external-sync trie would quietly keep the
	 * move gate's grace period.  Removing that grace period is the
	 * exact thing this flag exists for.
	 */
	ft->rekey_always_coherent = ft->rekey_coherence &&
			ft_group->writer_sync == CDS_FT_WRITER_EXTERNAL_SYNC;
	ft_install_lookup_ops(ft);
#ifdef FEATURE_FT_VERIFY_AT_MUTATION
	/*
	 * Default to verify-every-mutation cadence to preserve the
	 * historical -DFEATURE_FT_VERIFY_AT_MUTATION behavior.  Tests
	 * working with large tries can call
	 * cds_ft_verify_at_mutation_period_set() to dial it down.
	 * Counter is already zero from the memset above.
	 */
	ft->verify_at_mutation_period = 1;
#endif
	if (attr)
		ft->exclusive = attr->exclusive;
	/*
	 * Mirror the group's writer sync, so that the writer-scope hook
	 * (ft_writer_lock_scope_enter) reads one trie field.  @lock_fine in
	 * struct cds_ft says which locks a FINE trie takes.
	 */
	ft->lock_fine = (ft_group->writer_sync == CDS_FT_WRITER_LOCK_FINE);
	/*
	 * The caller's contract replaces the FT-wide writer mutex, and NOTHING
	 * else.  @lock_fine is false here.  So every kind, lock-set and door
	 * decision reads exactly as it does on a COARSE trie.  @exclusive
	 * stays false, so the reader-visible discipline is untouched.
	 */
	ft->external_sync = (ft_group->writer_sync
			== CDS_FT_WRITER_EXTERNAL_SYNC);
	cds_fair_mutex_init_attr(&ft->writer_lock, CDS_FAIR_MUTEX_BOUNDED_WAIT);
	cds_fair_mutex_init(&ft->bulk_lock);
	ft_rekey_hold_init(ft);
	/* Move mode gate (struct cds_ft::move_active): movers only. */
	pthread_mutex_init(&ft->move_gate_lock, NULL);
	ft->gate_gen = 1;	/* 0 means "not recorded" in an iterator */
	pthread_cond_init(&ft->move_gate_cond, NULL);
	/*
	 * Writer-contention escalation lane for the concurrent-mode ops
	 * (ft_txn_op_init, doc §11).  Bounded wait: see struct ft_lane.
	 */
	cds_fair_mutex_init_attr(&ft->lane.lock, CDS_FAIR_MUTEX_BOUNDED_WAIT);
	ft->lane.active = 0;
	ft->lane.global = 0;
	ft->lane.ep_seq = 0;
	memset(ft->lane.want_node, 0, sizeof(ft->lane.want_node));
	memset(ft->lane.want_ep, 0, sizeof(ft->lane.want_ep));

	/*
	 * Allocate the root node (smallest popcount_2l type, initially empty).
	 *
	 * ft->root always points to an internal node, even when the
	 * trie has no entries (nr_child == 0).  This is the one place
	 * where a node with 0 children is allowed; all other internal
	 * nodes are pruned when their last child is removed.  The node
	 * itself may be replaced by graft or graft-swap, but the
	 * invariant on the slot is maintained across all operations.
	 *
	 * The root is a regular internal node whose metadata
	 * (nr_child, external_nodes) is accessed the same way as any
	 * other node's.  Its metadata carries the NIL-key entries, so
	 * transplanting a root node between tries is a single pointer
	 * swap with no metadata relocation.
	 */
	root_node = alloc_cds_ft_node(ft, type0, &metadata);
	if (!root_node) {
		free(ft->root_shards);
		free(ft);
		*result_ft = NULL;
		return CDS_FT_STATUS_MEMORY_ERROR;
	}
	ft->root = ft_node_flag(root_node, 0);
	/*
	 * The root starts uncounted (start depth 0) when an uncounted depth
	 * or the root split counter is set.  Otherwise it starts counted,
	 * with no key: there is no node to take a state from.
	 */
	ft_rank_build_state(ft, metadata, 0, NULL, NULL);
	/* The root's back-edge names its owning trie (see ft_trie_parent). */
	metadata->parent_word = ft_trie_parent(ft);
	FT_TP(root_publish, (const void *) ft, (const void *) ft->root);

	uatomic_inc(&ft_group->nr_ft_instances, CMM_RELAXED);
	*result_ft = ft;
	FT_TP(ft_create, (const void *) ft, (const void *) ft_group);
	return CDS_FT_STATUS_OK;
}

/*
 * There should be no more concurrent add, delete, nor look-up performed
 * on the Fractal Trie while it is being destroyed (ensured by the
 * caller).
 */
void cds_ft_destroy(struct cds_ft *ft)
{
	assert(ft->move_gate_nr == 0);		/* no move may still hold the gate */
	assert(ft->bulk_gate_nr == 0);		/* nor any other bulk op */
	/*
	 * Nor a published word left uncovered by a finished grace period
	 * (see @gate_seq_started).  Equal does not mean that no owner is in
	 * flight: the @bulk_gate_nr assert above checks that.  Read under
	 * the lock, as every access of the pair is.
	 */
	pthread_mutex_lock(&ft->move_gate_lock);
	assert(ft->gate_seq_done == ft->gate_seq_started);
	pthread_mutex_unlock(&ft->move_gate_lock);

	/*
	 * A compaction the caller never ended would otherwise strand its
	 * private ranges (relocated nodes in arena-untracked ranges) and leak
	 * its state/iter.  Finalize it here.  cds_ft_compact_end merges the
	 * private ranges back into the arenas and frees the state.  That
	 * leaves a consistent trie to tear down.
	 */
	if (caa_unlikely(uatomic_load(&ft->active_compact) != NULL)) {
		fprintf(stderr,
			"cds_ft_destroy: trie %p destroyed with a compaction still in progress; finalizing (missing cds_ft_compact_end)\n",
			(void *) ft);
		cds_ft_compact_end(ft->active_compact);
	}
	FT_TP(ft_destroy, (const void *) ft);
	/*
	 * Free root node.  No concurrent readers at this point.  The root was a
	 * published (reader-visible) node throughout the trie's life.  So it
	 * gets its freeze-on-free tombstone like any other retired node (doc
	 * §4.B).  Here it is a teardown no-op, but it keeps the
	 * mark-before-free invariant universal (see FT_DEBUG_TOMBSTONE_AUDIT).
	 */
	ft_meta_tombstone_set_flip(cds_ft_item_to_metadata(ft_node_ptr(ft->root)));
	free_cds_ft_node(ft, ft_node_ptr(ft->root));
	/*
	 * No rcu_barrier here.  The deferred frees this trie queued touch
	 * only their range, arena and group, never @ft.  So @ft can go
	 * before they run.  cds_ft_group_destroy waits for them, because
	 * it frees the arenas.  A wait here cost a whole barrier per trie,
	 * and the internal destroys in merge and detach paid it inside the
	 * op.
	 */
	/*
	 * A recount state not ended would keep pointing at @ft.  Checked
	 * in every build, since the state is the caller's.
	 */
	if (caa_unlikely(uatomic_load(&ft->rank_recount_active))) {
		fprintf(stderr, "cds_ft_destroy: trie %p destroyed with a "
			"recount state not ended (cds_ft_rank_recount_end)\n",
			(void *) ft);
		abort();
	}
	pthread_cond_destroy(&ft->move_gate_cond);
	pthread_mutex_destroy(&ft->move_gate_lock);
	uatomic_dec(&ft->group->nr_ft_instances, CMM_RELAXED);
	/* The take/release balance must not outlive the lock words it keys. */
	FT_DT_NOTE_FORGOTTEN(&ft->root_lock);
	FT_DT_NOTE_FORGOTTEN(&ft->ord_begin_lock);
	FT_DT_NOTE_FORGOTTEN(&ft->ord_end_lock);
	free(ft->root_shards);
	free(ft);
}

/*
 * Group / trie accessors: key lengths, key map, and emptiness query.
 */
size_t cds_ft_group_key_len(const struct cds_ft_group *group)
{
	return group->key_len;
}

size_t cds_ft_group_max_key_len(const struct cds_ft_group *group)
{
	return group->max_key_len;
}

/*
 * Read the hint as a caller outside the bulk lock may: the larger of the
 * hint and the length recorded in an open walk_floor.  A recompute stores
 * the hint, and only then finds a record which landed meanwhile.  Until its
 * retry, the record alone covers that key.  The floor load is acquire: once
 * it finds the window closed, the hint load sees the value stored before
 * the close.  doc/litmus/FT-floor+gp+during-max.litmus checks this order.
 */
size_t cds_ft_max_used_key_len(const struct cds_ft *ft)
{
	size_t f = uatomic_load(&ft->walk_floor, CMM_ACQUIRE);
	size_t hint = uatomic_load(&ft->max_used_key_len, CMM_RELAXED);

	if (f > FT_WALK_FLOOR_OPEN && f - 1 > hint)
		return f - 1;
	return hint;
}

enum cds_ft_status cds_ft_group_key_map(const struct cds_ft_group *group, uint8_t *key_to_ordinal, uint8_t *ordinal_to_key)
{
	if (group->key_map.identity)
		return CDS_FT_STATUS_NOT_FOUND;
	memcpy(key_to_ordinal, group->key_map.key_to_ordinal, sizeof(group->key_map.key_to_ordinal));
	memcpy(ordinal_to_key, group->key_map.ordinal_to_key, sizeof(group->key_map.ordinal_to_key));
	return CDS_FT_STATUS_OK;
}

bool cds_ft_empty(struct cds_ft *ft)
{
	struct cds_ft_inode_flag *root_flag;
	struct cds_ft_inode *root_node;
	struct cds_ft_metadata *rmeta;

	CDS_FT_SCOPED_READER(ft);
	CDS_FT_ASSERT_RCU_READ_LOCKED(ft);

	root_flag = ft_root_dereference(ft);
	root_node = ft_node_ptr(root_flag);

	/*
	 * The root is always an internal node (root-is-internal invariant,
	 * ft-helpers.h).  Every root record and root publish checks the
	 * value it installs, in every build (ft_root_check_publishable).
	 * So no tag dispatch is needed before reading metadata.
	 */
	rmeta = cds_ft_item_to_metadata(root_node);

	/*
	 * Empty trie: the root has no children and no NIL-key entries.
	 * For popcount root, nr_child is derived from the bitmap.  A
	 * freshly-allocated (calloc'd) root with bitmap == 0 correctly
	 * reports nr_child == 0.  Resolve a parked proxy in the state
	 * word (§9): a peer's mid-commit FT_STATE_PROXY word would
	 * otherwise read as garbage count bits.
	 */
	if (ft_meta_nr_child_load(rmeta) != 0)
		return false;
	return !uatomic_load(&rmeta->external_nodes, CMM_RELAXED);
}

/*
 * Trie statistics introspection: walk the trie collecting per-level,
 * per-node-type counts and child-count distributions, then render them.
 * Public debug API (cds_ft_recompute_stats / cds_ft_show_stats); off all hot
 * paths.  Lives here beside the other group-level introspection accessors.
 */
struct cds_ft_node_stats {
	uint64_t count;
	uint64_t distribution[257];
};

struct cds_ft_stats_level {
	uint64_t nr_external_nodes;
	uint64_t nr_metadata_external_nodes;
	uint64_t nr_duplicate_external_nodes;
	uint64_t nr_internal_nodes;
	uint64_t nr_compressed_nodes;
	struct cds_ft_node_stats node_stats[FT_TYPE_MAX_NR];
	bool has_nodes;
};

struct cds_ft_stats {
	struct cds_ft_stats_level level[FT_MAX_DEPTH];
};

/*
 * Compute the exact maximum key length of the keys the trie holds RIGHT NOW.
 * Store it over the conservative hint.  This is the recompute proper, WITHOUT
 * the writer scope.  Return CDS_FT_STATUS_OK, or the iterator's error status.
 *
 * It is split out because a caller that is ALREADY inside the writer scope
 * needs it.  ft_rekey_graft_simple_locked repairs the hint from here before
 * its shape gate reads it.  CDS_FT_SCOPED_WRITER nests on one trie
 * (@ft_wlock_depth), so that caller could take it again.  The split says
 * which of the two things a call site wants, rather than relying on the
 * nesting.
 *
 * ☠ THE EXCLUSION IS THE CALLER'S, and the store LOWERS.  A walk misses a key
 * when a peer writer inserts a longer one under it.  Such a walk under-states
 * the hint, and the overflow checks of graft, merge and rekey trust the hint.
 * Every caller excludes the other writers:
 * - ft_moved_keys_overflow calls this only on an exclusive source trie;
 * - ft_rekey_graft_simple_locked calls it in bulk mode, under the FT-wide
 *   lock;
 * - cds_ft_recompute_stats calls it only when the trie is not a shared FINE
 *   trie.  On a shared FINE trie it uses ft_recompute_stats_fine instead.
 */
static
enum cds_ft_status ft_recompute_max_used_key_len(struct cds_ft *ft)
{
	struct cds_ft_iter *iter;
	enum cds_ft_status status;
	size_t max_len = 0;
	unsigned long nr_keys = 0;

	status = cds_ft_iter_create(ft, &iter);
	if (status != CDS_FT_STATUS_OK)
		return status;
	cds_ft_for_each_rcu(ft, iter) {
		/* The hint must not drop below a key the trie holds. */
		size_t klen = ft_iter_key_len_bound(iter);

		if (klen > max_len)
			max_len = klen;
		if (!(++nr_keys % FT_WALK_KEYS_PER_SECTION))
			ft_walk_yield(iter);
	}
	status = cds_ft_iter_status(iter);
	cds_ft_iter_destroy(iter);
	if (status < 0)
		return status;
	uatomic_store(&ft->max_used_key_len, max_len, CMM_RELAXED);
	/*
	 * HINT FIRST, THEN THE WATERMARK OF THE WALK.  A peer raise that lands
	 * between the two stores leaves them unequal.  That costs one extra
	 * walk later and never skips a needed one.  The reverse order could
	 * record "already exact" over a value the walk never saw.
	 */
	uatomic_store(&ft->max_used_key_len_walked, max_len, CMM_RELAXED);
	return CDS_FT_STATUS_OK;
}

/*
 * Recompute the hint of a shared FINE trie while the point writers keep
 * running.
 *
 * - ft->bulk_lock keeps out every bulk op and a second recompute.  A rekey
 *   can lower the hint with a plain store (ft_recompute_max_used_key_len).
 *   A bulk op can also raise the hint outside a read-side section, which
 *   the next point does not cover.
 * - The call opens the floor, then waits for a grace period.  An insert
 *   raises the hint, recording into an open floor, in the read-side section
 *   of the attempt which commits its key (ft_raise_max_used_key_len).  A
 *   section which began before the grace period has ended when the walk
 *   starts, so the walk sees a key committed in it.  A section which began
 *   later sees the open floor.
 * - The walk runs in its own read-side section.  Every
 *   FT_WALK_KEYS_PER_SECTION keys it binds the iterator's key, ends the
 *   section and reports a quiescent state, so that grace periods complete
 *   under every flavor, QSBR included.  The floor covers the keys which
 *   writers insert meanwhile, and a remove only leaves the hint high.
 * - The close stores the hint first, then closes with a compare-and-swap.
 *   A record that lands in between makes the swap fail, and the store is
 *   redone with it.
 *
 * doc/litmus/FT-floor+gp*.litmus model this protocol.
 */
static
enum cds_ft_status ft_recompute_stats_fine(struct cds_ft *ft)
{
	const struct rcu_flavor_struct *flavor = ft->group->flavor;
	struct cds_ft_iter *iter;
	enum cds_ft_status status;
	size_t max_len = 0, f, nm;
	unsigned long nr_keys = 0;

	/*
	 * The grace period below waits for every point writer's read-side
	 * section.  A point writer can wait in it for the lane,
	 * @writer_lock or a node lock, so this thread must hold none of
	 * them.  Nor may it be in a writer-scope section: the grace period
	 * would wait for this thread itself.  cds_ft_recompute_stats
	 * checked that the caller is in no read-side section.
	 */
	urcu_assert_debug(!ft_op_in_lane());
	urcu_assert_debug(!ft_wlock_held);
	urcu_assert_debug(!ft_wscope_rcu_held);
	ft_seam_held_check("ft_recompute_stats_fine");
	ft_bulk_lock_enter(ft);
#ifndef FT_RED_RECOMPUTE_NO_FLOOR
	uatomic_store(&ft->walk_floor, FT_WALK_FLOOR_OPEN, CMM_RELAXED);
	flavor->update_synchronize_rcu();
#endif
	status = cds_ft_iter_create(ft, &iter);
	if (status < 0)
		goto close;
	flavor->read_lock();
	cds_ft_for_each_rcu(ft, iter) {
		/* The hint must not drop below a key the trie holds. */
		size_t klen = ft_iter_key_len_bound(iter);

		if (klen > max_len)
			max_len = klen;
		if (!(++nr_keys % FT_WALK_KEYS_PER_SECTION)) {
			cds_ft_iter_bind_key(iter);
			flavor->read_unlock();
			flavor->read_quiescent_state();
			flavor->read_lock();
		}
	}
	flavor->read_unlock();
	status = cds_ft_iter_status(iter);
	cds_ft_iter_destroy(iter);
close:
	if (status < 0) {
		/* Leave the hint as it was: it is still an upper bound. */
		uatomic_store(&ft->walk_floor, FT_WALK_FLOOR_CLOSED, CMM_RELEASE);
		ft_bulk_lock_exit(ft);
		return status;
	}
	for (;;) {
		f = uatomic_load(&ft->walk_floor, CMM_RELAXED);
		nm = f > FT_WALK_FLOOR_OPEN && f - 1 > max_len ? f - 1 : max_len;
		uatomic_store(&ft->max_used_key_len, nm, CMM_RELAXED);
		if (uatomic_cmpxchg(&ft->walk_floor, f, FT_WALK_FLOOR_CLOSED) == f)
			break;
	}
	/*
	 * max_used_key_len_walked equals max_used_key_len only if no insert
	 * recorded a longer key.  A raise after the close also makes them
	 * differ.  That costs one extra walk later, and never skips a needed
	 * one.
	 */
	uatomic_store(&ft->max_used_key_len_walked, max_len, CMM_RELAXED);
	ft_bulk_lock_exit(ft);
	return CDS_FT_STATUS_OK;
}

/*
 * True when the calling thread is inside a read-side critical section of
 * @flavor.  Under QSBR, read_ongoing() only says that the thread is online,
 * and a section cannot be told apart.  Going offline answers that: QSBR then
 * reports no reader, while the other flavors' offline does nothing.  Under
 * QSBR this is a quiescent state, as the grace-period wait would be anyway.
 */
static
bool ft_in_read_section(const struct rcu_flavor_struct *flavor)
{
	bool in;

	if (!flavor->read_ongoing())
		return false;
	flavor->thread_offline();
	in = flavor->read_ongoing();
	flavor->thread_online();
	return in;
}

/*
 * Check that this thread may wait in the rcu_barrier() of @ft_group's
 * flavor.  The barrier waits for callbacks, and so for grace periods.
 * A point writer can wait for the lane, @writer_lock or a node lock
 * inside its read-side section.  If this thread held one of them, the
 * barrier would wait for a writer which waits for this thread.  A debug
 * build checks that it holds none, as for ft_recompute_stats_fine().
 *
 * Return false if this thread is in a read-side section.  rcu_barrier()
 * would then return at once, without waiting, and
 * cds_ft_group_destroy() would free arenas which pending callbacks
 * still use.  Under QSBR this check cannot see a section.  There,
 * rcu_barrier() puts the thread offline and waits, so it does not
 * return early.
 */
static
bool ft_group_barrier_allowed(const struct cds_ft_group *ft_group,
		const char *site)
{
	urcu_assert_debug(!ft_op_in_lane());
	urcu_assert_debug(!ft_wlock_held);
	urcu_assert_debug(!ft_wscope_rcu_held);
	ft_seam_held_check(site);
	return !ft_in_read_section(ft_group->flavor);
}

void cds_ft_group_cache_shrink(struct cds_ft_group *ft_group)
{
	if (!ft_group_barrier_allowed(ft_group, "cds_ft_group_cache_shrink")) {
		fprintf(stderr, "[error] liburcu: cds_ft_group_cache_shrink() "
			"called from within a read-side critical section; "
			"nothing done.\n");
		return;
	}
	ft_group_cache_shrink(ft_group);
}

/*
 * THE STEPPED RECOUNT (cds_ft_rank_recount_begin / _step / _end), in
 * key-order passes, as cds_ft_compact_step walks the keys.
 *
 * A pass visits the uncounted nodes in key order: each node is named by
 * its path, the slot bytes and runs that lead to it, and a parent comes
 * before its children.  It promotes a node only when all its children are
 * counted; a node with an uncounted child is deferred to a later pass.  A
 * pinned node is never promoted, but the walk goes through it to its
 * children like through any uncounted node.
 *
 * A step goes on with the pass from a cursor, the path of the last node
 * it visited: it descends from the root again, in a read-side section of
 * its own, and skips the nodes up to the cursor.  No node pointer
 * survives a step.  Whatever a writer changes behind the cursor, the next
 * pass sees.  On a FINE shared trie, each step is one episode of the
 * escalation lane (see THE PROMOTION): every writer of the trie queues
 * for the step's length.  @batch bounds it in nodes visited, and
 * FT_RANK_STEP_NS bounds it in time.  Once FT_RANK_STEP_NS has
 * passed, the step stops after the node it is visiting.  A promotion
 * of the step gives up a take which is still refused at that time.
 *
 * A step that meets a retired node, a skip slot that does not re-anchor
 * at its own depth, or a path too long for its buffer, counts a miss and
 * skips that subtree: the pass then cannot end the recount.
 */

/*
 * A path is at most the key bytes above a node, plus one byte per
 * compressed node, whose run may repeat its slot's byte.
 */
#define FT_RANK_RC_KEYMAX	(2 * FT_MAX_KEY_LEN + 2)

/* Test hook (_cds_ft_debug_rank_recount_miss): promotions to miss. */
static unsigned int ft_test_rc_miss;

struct cds_ft_rank_recount_state {
	struct cds_ft *ft;
	struct ft_op op;	/* binds the lane of @ft */
	bool force;		/* promote hot nodes too */
	bool started;		/* the cursor is set (else: a pass begins) */
	bool done;		/* the recount is over */
	uint64_t deadline;	/* the step's end (FT_RANK_STEP_NS) */
	unsigned int kind;	/* the cursor's kind: see ft_rank_rc_after */
	size_t len;		/* the cursor's path length */
	uint8_t key[FT_RANK_RC_KEYMAX];	/* the cursor's path */
	struct cds_ft_rank_recount_pass cur;	/* the pass under way */
	struct cds_ft_rank_recount_pass last;	/* the last pass completed */
	struct cds_ft_rank_recount_pass total;	/* every pass completed */
	unsigned long passes;	/* passes completed */
};

/*
 * True when the node at path @q (kind @kind) comes after the cursor of
 * @st.  A compressed node (kind 0) and its internal child (kind 1) share
 * a path: the parent comes first.  A path that is a proper prefix of the
 * cursor's is an ancestor: it comes before.
 */
static
bool ft_rank_rc_after(const struct cds_ft_rank_recount_state *st,
		const uint8_t *q, size_t qlen, unsigned int kind)
{
	size_t n = qlen < st->len ? qlen : st->len;
	int c;

	if (!st->started)
		return true;
	c = n ? memcmp(q, st->key, n) : 0;
	if (c)
		return c > 0;
	if (qlen != st->len)
		return qlen > st->len;
	return kind > st->kind;
}

/*
 * True when a subtree whose root path is @q may hold a node after the
 * cursor: @q comes after it, or @q is a prefix of it.
 */
static
bool ft_rank_rc_reaches(const struct cds_ft_rank_recount_state *st,
		const uint8_t *q, size_t qlen)
{
	size_t n = qlen < st->len ? qlen : st->len;

	if (!st->started || qlen <= st->len)
		return !st->started || !n || memcmp(q, st->key, n) >= 0;
	return memcmp(q, st->key, n) >= 0;
}

/*
 * Promote @nf in a recount step: under the step's lane episode on a FINE
 * shared trie, else under the writer exclusion or on an exclusive trie.
 */
static
enum ft_rank_promote_ret ft_rank_rc_promote(
		struct cds_ft_rank_recount_state *st, struct cds_ft_inode_flag *nf)
{
	struct cds_ft *ft = st->ft;
	uint64_t deadline;

	if (ft_test_rc_miss) {
		ft_test_rc_miss--;
		return FT_RANK_PROMOTE_MISS;
	}
	if (!ft_lock_fine_shared(ft))
		return ft_rank_promote_excl(ft, nf);
	deadline = ft_rank_ns() + FT_RANK_PROMOTE_NS;
	if (deadline > st->deadline)
		deadline = st->deadline;
	return ft_rank_promote_locked(ft, nf, deadline, true);
}

/*
 * Visit the node @nf, at slot @slot of a node whose path is
 * @buf[0..@plen), and its subtree.  @slot < 0 for the root, or for a
 * compressed node's child.  Return false when the step must stop: the
 * batch is spent, or FT_RANK_STEP_NS has passed.  The cursor then names
 * the last node visited.
 */
static
bool ft_rank_rc_visit(struct cds_ft_rank_recount_state *st,
		struct cds_ft_inode_flag *nf, uint8_t *buf, size_t plen, int slot,
		size_t *budget)
{
	struct cds_ft *ft = st->ft;
	struct cds_ft_inode_flag *child;
	struct cds_ft_metadata *m;
	unsigned int kind;
	size_t len = plen;
	uint8_t child_key = 0;
	unsigned long w;
	int pivot = -1;

	if (!nf || ft_rank_flag_leaf(nf))
		return true;
#ifdef FEATURE_FT_SKIP_COMPRESSED
	if (ft_node_skip_compressed(nf)) {
		struct cds_ft_inode_flag *at_pos = NULL;
		unsigned int rewind = 0;

		/* As the readers and ft_rank_next_slot resolve it. */
		(void) ft_skip_reanchor(ft, nf, &rewind, &at_pos);
		if (!at_pos || rewind) {
			st->cur.missed++;
			return true;
		}
		if (ft_node_external(at_pos))
			return true;
		nf = at_pos;
	}
#endif
	m = ft_flag_to_metadata(ft, nf);
	w = ft_rank_word_load(m);
	/* Below a counted node, every node is counted (the top rule). */
	if (!ft_rank_word_uncounted(w))
		return true;
	if (ft_meta_state_load(m) & FT_STATE_TOMBSTONE) {
		st->cur.missed++;
		return true;
	}
	if (slot >= 0) {
		if (len + 1 > FT_RANK_RC_KEYMAX) {
			st->cur.missed++;
			return true;
		}
		buf[len++] = (uint8_t) slot;
	}
	if (ft_node_compressed(nf)) {
		struct cds_ft_compressed_node *cn = ft_compressed_node_ptr(nf);

		kind = 0;
		if (len + cn->len > FT_RANK_RC_KEYMAX) {
			st->cur.missed++;
			return true;
		}
		memcpy(buf + len, cn->key_bytes, cn->len);
		len += cn->len;
	} else {
		kind = 1;
	}
	if (!ft_rank_rc_reaches(st, buf, len))
		return true;
	if (ft_rank_rc_after(st, buf, len, kind)) {
		bool ok;

		if (ft_rank_word_pinned(w)) {
			/* Never promoted: the walk goes through. */
		} else if (!st->force && ft_rank_heat_at(m, w,
				ft_rank_epoch_now()) >= FT_RANK_PROMOTE_T) {
			/* Hot: writers stop here. */
			st->cur.hot++;
		} else if (ft_rank_children_sum(ft, nf, &ok), !ok) {
			/* A child is uncounted: a later pass may promote it. */
			st->cur.deferred++;
		} else {
			switch (ft_rank_rc_promote(st, nf)) {
			case FT_RANK_PROMOTE_DONE:
				st->cur.promoted++;
				break;
			case FT_RANK_PROMOTE_REFUSED:
				st->cur.refused++;
				break;
			case FT_RANK_PROMOTE_MISS:
				st->cur.missed++;
				break;
			default:
				st->cur.deferred++;
				break;
			}
		}
		/* @nf is visited: move the cursor to it. */
		memcpy(st->key, buf, len);
		st->len = len;
		st->kind = kind;
		st->started = true;
		if (!--*budget || ft_rank_ns() >= st->deadline)
			return false;
	}
	/* Then its children, in key order. */
	if (!kind)
		return ft_rank_rc_visit(st, ft_load_resolved(
				ft_compressed_node_ptr(nf)->child), buf, len,
				-1, budget);
	child = ft_node_get_direction(ft, nf, pivot, &child_key, FT_RIGHT,
		true);
	while (child) {
		if (!ft_rank_rc_visit(st, child, buf, len, child_key, budget))
			return false;
		pivot = child_key;
		child = ft_node_get_direction(ft, nf, pivot, &child_key,
				FT_RIGHT, true);
	}
	return true;
}

/*
 * Begin a recount of @ft.  On failure, return NULL and set *@err:
 * -EBUSY when a recount is in flight, -ENOMEM on allocation failure.
 */
static
struct cds_ft_rank_recount_state *ft_rank_recount_begin_ex(struct cds_ft *ft,
		bool force, int *err)
{
	struct cds_ft_rank_recount_state *st;

	st = calloc(1, sizeof(*st));
	if (!st) {
		*err = -ENOMEM;
		return NULL;
	}
	if (uatomic_cmpxchg(&ft->rank_recount_active, 0, 1) != 0) {
		free(st);
		*err = -EBUSY;
		return NULL;
	}
	st->ft = ft;
	st->force = force;
	return st;
}

enum cds_ft_status cds_ft_rank_recount_begin(struct cds_ft *ft, bool force,
		struct cds_ft_rank_recount_state **stp)
{
	int err;

	if (!stp)
		return CDS_FT_STATUS_INVALID_ARGUMENT_ERROR;
	*stp = NULL;
	if (!ft)
		return CDS_FT_STATUS_INVALID_ARGUMENT_ERROR;
	if (!ft->rank_dynamic)
		return CDS_FT_STATUS_NOT_SUPPORTED;
	*stp = ft_rank_recount_begin_ex(ft, force, &err);
	if (*stp)
		return CDS_FT_STATUS_OK;
	return err == -EBUSY ? CDS_FT_STATUS_BUSY_ERROR :
		CDS_FT_STATUS_MEMORY_ERROR;
}

enum cds_ft_rank_recount_status cds_ft_rank_recount_step(
		struct cds_ft_rank_recount_state *st, size_t batch)
{
	struct cds_ft *ft;
	const struct rcu_flavor_struct *flavor;
	uint8_t buf[FT_RANK_RC_KEYMAX];
	bool more;

	if (!st)
		return CDS_FT_RANK_RECOUNT_INVALID_ARGUMENT;
	ft = st->ft;
	flavor = ft->group->flavor;
	if (st->done)
		return CDS_FT_RANK_RECOUNT_DONE;
	if (ft_in_read_section(flavor))
		return CDS_FT_RANK_RECOUNT_INVALID_ARGUMENT;
	if (!batch)
		batch = 64;
	{
		/* The writer lock or the caller excludes COARSE writers. */
		CDS_FT_SCOPED_WRITER(ft);
		bool lane = ft_lock_fine_shared(ft);
		uint64_t t0 = 0;

		if (!ft->exclusive)
			flavor->read_lock();
		if (lane) {
			ft_txn_op_init(ft, &st->op);
			ft_rank_lane_enter(&st->op, &t0);
		}
		st->deadline = ft_rank_ns() + FT_RANK_STEP_NS;
		more = !ft_rank_rc_visit(st,
			ft_root_dereference_acquire_prefetch(ft), buf, 0, -1,
			&batch);
		if (lane)
			ft_rank_lane_exit(&st->op, t0, FT_RANK_LANE_STEP);
		if (!ft->exclusive)
			flavor->read_unlock();
	}
	if (more)
		return CDS_FT_RANK_RECOUNT_MORE;
	/* The end of a pass. */
	st->last = st->cur;
	st->total.promoted += st->cur.promoted;
	st->total.deferred += st->cur.deferred;
	st->total.refused += st->cur.refused;
	st->total.hot += st->cur.hot;
	st->total.missed += st->cur.missed;
	st->passes++;
	memset(&st->cur, 0, sizeof(st->cur));
	st->started = false;
	if (st->last.promoted || st->last.missed)
		return CDS_FT_RANK_RECOUNT_MORE;
	if (st->last.refused)
		return CDS_FT_RANK_RECOUNT_BUSY;
	/*
	 * Nothing promoted, nothing refused.  A deferred node then waits
	 * for a child the walk did not promote: under force, one it could
	 * not visit, which another pass reaches; without force, a hot one.
	 */
	if (st->force && st->last.deferred)
		return CDS_FT_RANK_RECOUNT_MORE;
	st->done = true;
	return CDS_FT_RANK_RECOUNT_DONE;
}

bool cds_ft_rank_recount_last_pass(const struct cds_ft_rank_recount_state *st,
		struct cds_ft_rank_recount_pass *last,
		struct cds_ft_rank_recount_pass *total)
{
	if (!st || !st->passes)
		return false;
	if (last)
		*last = st->last;
	if (total)
		*total = st->total;
	return true;
}

void cds_ft_rank_recount_end(struct cds_ft_rank_recount_state *st)
{
	if (!st)
		return;
	uatomic_store(&st->ft->rank_recount_active, 0);
	free(st);
}

/*
 * The bound of cds_ft_rank_stats_recount, in passes.  Each pass is
 * finite: it visits each node at most once.  With no writer running, the
 * recount ends after h + 2 passes, where h is the height of the
 * uncounted region (see below).  A path has at most FT_RANK_RC_KEYMAX
 * levels.  Writers can keep refusing takes, and keep making nodes
 * uncounted: past the bound, give up.
 */
#define FT_RANK_RECOUNT_PASS_MAX	(FT_RANK_RC_KEYMAX + 2)

/*
 * Termination with no writer running.  The height of a node in the
 * uncounted region is 0 when all its children are counted, else 1 plus
 * the most of the heights of its uncounted children.  Let h be the
 * height of the region: the most height of its nodes.  A pass promotes
 * every uncounted, unpinned node whose children are all counted when the
 * walk reaches it.  So pass k promotes every unpinned node of height
 * k - 1 or less (by induction: their children were promoted by pass
 * k - 1 at the latest).  With no writer running, no take is refused and
 * nothing is missed: at rest, a skip slot's encoded length equals the
 * length of its compressed node (cds_ft_verify checks it), so it
 * re-anchors at its own depth.  Pass h + 1 promotes the last nodes.  Pass
 * h + 2 changes nothing and returns DONE.  Pinned nodes hold up
 * nothing: pinned means a start depth below the uncounted depth, which
 * cds_ft_verify checks, so every ancestor of a pinned node is pinned,
 * and no unpinned uncounted node has a pinned child.  With writers
 * running, the bound in passes ends the loop.
 */
enum cds_ft_status cds_ft_rank_stats_recount(struct cds_ft *ft)
{
	const struct rcu_flavor_struct *flavor;
	struct cds_ft_rank_recount_state *st;
	enum cds_ft_rank_recount_status s;
	enum cds_ft_status ret = CDS_FT_STATUS_OK;
	int err;

	if (!ft || ft_in_read_section(ft->group->flavor))
		return CDS_FT_STATUS_INVALID_ARGUMENT_ERROR;
	if (!ft->rank_dynamic)
		return CDS_FT_STATUS_NOT_SUPPORTED;
	flavor = ft->group->flavor;
	/*
	 * Forced: the contract is about every node, hot ones included.
	 * It is meant for quiet periods.  Beside writers, a forced
	 * promotion of a hot node is demoted again at once: drive the
	 * steps with force off instead.
	 */
	st = ft_rank_recount_begin_ex(ft, true, &err);
	if (!st)
		return err == -EBUSY ? CDS_FT_STATUS_BUSY_ERROR :
			CDS_FT_STATUS_MEMORY_ERROR;
	for (;;) {
		s = cds_ft_rank_recount_step(st, 0);
		if (s == CDS_FT_RANK_RECOUNT_DONE)
			break;
		if (st->passes > FT_RANK_RECOUNT_PASS_MAX ||
				s == CDS_FT_RANK_RECOUNT_INVALID_ARGUMENT) {
			ret = CDS_FT_STATUS_BUSY_ERROR;
			break;
		}
		/* A quiescent state between steps, under QSBR. */
		if (!ft->exclusive && flavor->read_ongoing())
			flavor->read_quiescent_state();
	}
	cds_ft_rank_recount_end(st);
	return ret;
}

enum cds_ft_status cds_ft_recompute_stats(struct cds_ft *ft)
{
	enum cds_ft_status status;

	/*
	 * The caller of an older version held the read-side lock.  On a
	 * shared FINE trie the wait for a grace period would then never end,
	 * so refuse it on every trie.
	 */
	if (!ft || ft_in_read_section(ft->group->flavor))
		return CDS_FT_STATUS_INVALID_ARGUMENT_ERROR;
	if (ft_lock_fine_shared(ft) && !ft->external_sync)
		return ft_recompute_stats_fine(ft);
	{
		/* The writer lock or the caller excludes the other writers. */
		CDS_FT_SCOPED_WRITER(ft);

		ft->group->flavor->read_lock();
		status = ft_recompute_max_used_key_len(ft);
		ft->group->flavor->read_unlock();
	}
	return status;
}

static
void calc_stats_node(const struct cds_ft *ft __attribute__((unused)),
		struct cds_ft_inode_flag *node_flag, struct cds_ft_stats *stats, int level)
{
	unsigned long node_type = ft_node_type(node_flag);
	struct cds_ft_node_stats *node_stats = &stats->level[level].node_stats[node_type];
	const struct cds_ft_metadata *metadata;

	metadata = cds_ft_item_to_metadata(ft_node_ptr(node_flag));
	node_stats->count++;
	/*
	 * Proxy-resolved load (§9).  The raw state word is the ARRAY INDEX
	 * here.  The 9-bit count field of a mid-flip FT_STATE_PROXY word can
	 * read up to 511, which overruns distribution[257].
	 */
	node_stats->distribution[ft_meta_nr_child_load(metadata)]++;
	stats->level[level].nr_internal_nodes++;
	stats->level[level].has_nodes = true;
}

static
void calc_stats_node_recursive(const struct cds_ft *ft, struct cds_ft_inode_flag *node_flag,
		struct cds_ft_stats *stats, int level);

static
void calc_stats_node_recursive(const struct cds_ft *ft, struct cds_ft_inode_flag *node_flag,
		struct cds_ft_stats *stats, int level)
{
	unsigned int key;

	for (key = 0; key < 256; key++) {
		struct cds_ft_inode_flag *child_node_flag;

		child_node_flag = ft_node_get_nth(ft, node_flag, NULL, (uint8_t) key, FT_PF_NONE);
		if (!child_node_flag)
			continue;
		if (ft_node_internal(child_node_flag)) {
			struct cds_ft_metadata *metadata = cds_ft_item_to_metadata(ft_node_ptr(child_node_flag));
			struct cds_ft_node *external_nodes =
				ft_dereference_external_acquire(metadata->external_nodes);

			calc_stats_node(ft, child_node_flag, stats, level);
			if (external_nodes) {
				struct cds_ft_node *iter_node;
				unsigned int count = 0;

				iter_node = external_nodes;
				cds_ft_for_each_duplicate_rcu(iter_node) {
					if (count++ == 0)
						stats->level[level].nr_metadata_external_nodes++;
					else
						stats->level[level].nr_duplicate_external_nodes++;
					stats->level[level].has_nodes = true;
				}
			}
			calc_stats_node_recursive(ft, child_node_flag, stats, level + 1);
		} else if (ft_node_compressed(child_node_flag)) {
			struct cds_ft_compressed_node *cn =
				ft_compressed_node_ptr(child_node_flag);
			struct cds_ft_metadata *metadata =
				cds_ft_item_to_metadata((struct cds_ft_inode *) cn);
			struct cds_ft_node *external_nodes =
				ft_dereference_external_acquire(metadata->external_nodes);
			struct cds_ft_inode_flag *cn_child;
			int j;

			stats->level[level].nr_internal_nodes++;
			stats->level[level].nr_compressed_nodes++;
			stats->level[level].has_nodes = true;
			if (external_nodes) {
				struct cds_ft_node *iter_node;
				unsigned int count = 0;

				iter_node = external_nodes;
				cds_ft_for_each_duplicate_rcu(iter_node) {
					if (count++ == 0)
						stats->level[level].nr_metadata_external_nodes++;
					else
						stats->level[level].nr_duplicate_external_nodes++;
					stats->level[level].has_nodes = true;
				}
			}
			for (j = 1; j < cn->len; j++) {
				stats->level[level + j].nr_internal_nodes++;
				stats->level[level + j].nr_compressed_nodes++;
				stats->level[level + j].has_nodes = true;
			}
			/* Proxy-resolved (§9): raw cn->child is type-classified + recursed. */
			cn_child = ft_cn_child_dereference_acquire_prefetch(cn);
			if (cn_child &&
			    !ft_node_external(cn_child))
				calc_stats_node_recursive(ft, cn_child, stats, level + cn->len);
			else if (cn_child) {
				struct cds_ft_node *iter_node;
				unsigned int count = 0;

				iter_node = (struct cds_ft_node *) ft_node_ptr(cn_child);
				cds_ft_for_each_duplicate_rcu(iter_node) {
					if (count++ == 0)
						stats->level[level + cn->len].nr_external_nodes++;
					else
						stats->level[level + cn->len].nr_duplicate_external_nodes++;
					stats->level[level + cn->len].has_nodes = true;
				}
			}
		} else {
			struct cds_ft_node *iter_node;
			unsigned int count = 0;

			iter_node = (struct cds_ft_node *) ft_node_ptr(child_node_flag);
			cds_ft_for_each_duplicate_rcu(iter_node) {
				if (count++ == 0)
					stats->level[level].nr_external_nodes++;
				else
					stats->level[level].nr_duplicate_external_nodes++;
				stats->level[level].has_nodes = true;
			}
		}
	}
}

static
void do_show_stats(const struct cds_ft *ft, FILE *out, const struct cds_ft_stats *stats)
{
	int level;

	fprintf(out, "Fractal Trie (%p) Statistics\n", ft);
	fprintf(out, "---------------------------------------------------\n");
	for (level = 0; level < FT_MAX_DEPTH; level++) {
		const struct cds_ft_stats_level *stats_level = &stats->level[level];
		unsigned long type;

		if (!stats_level->has_nodes)
			break;
		fprintf(out, "Level: %d\n", level);
		if (stats_level->nr_external_nodes) {
			print_indent(out, 1);
			fprintf(out, "External nodes: %" PRIu64 "\n", stats_level->nr_external_nodes);
		}
		if (stats_level->nr_metadata_external_nodes) {
			print_indent(out, 1);
			fprintf(out, "Metadata external nodes: %" PRIu64 "\n", stats_level->nr_metadata_external_nodes);
		}
		if (stats_level->nr_duplicate_external_nodes) {
			print_indent(out, 1);
			fprintf(out, "Duplicate external nodes: %" PRIu64 "\n", stats_level->nr_duplicate_external_nodes);
		}
		if (stats_level->nr_internal_nodes) {
			print_indent(out, 1);
			fprintf(out, "Internal nodes: %" PRIu64 "\n", stats_level->nr_internal_nodes);
		}
		if (stats_level->nr_compressed_nodes) {
			print_indent(out, 1);
			fprintf(out, "Compressed nodes: %" PRIu64 "\n", stats_level->nr_compressed_nodes);
		}
		for (type = 0; type < FT_TYPE_MAX_NR; type++) {
			const struct cds_ft_node_stats *node_stats = &stats->level[level].node_stats[type];
			uint64_t nr_nodes = node_stats->count;

			if (nr_nodes) {
				unsigned int i;
				bool first = true;

				print_indent(out, 2);
				fprintf(out, "Internal node type %lu: %" PRIu64 " (", type, nr_nodes);
				for (i = 0; i <= 256; i++) {
					if (node_stats->distribution[i]) {
						fprintf(out, "%s%u: %" PRIu64,
							(!first ? ", " : ""), i, node_stats->distribution[i]);
						first = false;
					}
				}
				fprintf(out, ")\n");
			}
		}
	}
	fprintf(out, "---------------------------------------------------\n");
}

void cds_ft_show_stats(const struct cds_ft *ft, FILE *out)
{
	struct cds_ft_inode_flag *node_flag;
	struct cds_ft_stats *stats;
	int level = 0;

	/*
	 * struct cds_ft_stats is several MiB.  It holds a per-level
	 * node-type distribution histogram (257 buckets) for each of
	 * FT_MAX_DEPTH levels.  That is far too large for the stack on
	 * threads with a small stack (e.g. musl's 128 KiB default).  So
	 * heap-allocate it.
	 */
	stats = calloc(1, sizeof(*stats));
	if (!stats) {
		fprintf(out, "Fractal Trie (%p) Statistics: out of memory\n", ft);
		return;
	}

	/* Proxy-resolved root load (§9) -- cds_ft_show_stats has no exclusion contract. */
	node_flag = ft_root_dereference(ft);

	/* Root is always present and always internal. */
	calc_stats_node(ft, node_flag, stats, level);
	calc_stats_node_recursive(ft, node_flag, stats, level + 1);
	do_show_stats(ft, out, stats);
	free(stats);
}
