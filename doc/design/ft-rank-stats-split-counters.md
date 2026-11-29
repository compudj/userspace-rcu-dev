# Rank stats with concurrent writers: split counters -- design proposal

Status: tabled, 2026-11-29.  Nothing here is implemented.  The design adds
a lot of complexity.  It waits for a use case that needs rank stats with
FINE writers.  It is an alternative to `ft-rank-stats-count-domains.md`,
and starts from the same problem.

## 1. The problem

With rank stats on, every node carries `nr_keys`, the number of keys in its
subtree.  `cds_ft_count_keys` reads the root's count, and the order queries
(`cds_ft_lookup_nth`, `cds_ft_iter_skip_forward` / `_reverse`) descend by
counts.  An insert or a remove records the new count of every ancestor in its
own commit.

`cds_ft_group_attr_set_rank_stats` turns a FINE group into a COARSE one.
`ft-rank-stats-count-domains.md` section 2 gives three reasons:

1. The root count is in every write set.  Every insert and remove writes it.
   So exact counts serialize these writers at the root, whatever the
   locking.
2. A count record is a blind park: it stores the new value without checking
   the old one.  Two FINE writers that both store the root's N + 1 lose one
   update.  A FINE point op locks only C, P and GP: the node it changes, its
   parent and its grandparent.  No lock covers the ancestors above GP.
3. A relocation copies the count.  Under FINE, a peer can recompact an
   ancestor while this op's delta still targets the old body.  The delta
   lands where no reader looks, and is lost.

COARSE runs all the writers of a trie under one `cds_fair_mutex`.  Under
contention that mutex convoyed.  In the measurement of f4a7a5d0, COARSE
writers stayed near 77,000 writes per second from 4 to 32 writers.  The early
wake of that commit raised this to between 252,000 and 1,020,000.  But COARSE
still runs one writer at a time.

Without rank stats, `cds_ft_count_keys` walks the whole trie, in O(n).  The
caller holds the RCU read-side lock during the whole walk, so no grace period
can complete until it ends.

## 2. Decisions so far

Decided by Mathieu Desnoyers on 2026-11-28:

- No sharded total alone.  A bulk op (graft, merge, detach) moves a subtree
  without walking it, because the subtree root carries its own count.  With
  a total kept only at the root, every bulk op would walk the subtree it
  moves.
- One per-CPU lock per trie.  A point op takes the lock of its CPU once.
  That lock guards every shard of that CPU in the trie.  So a point op pays
  for one lock, not for one atomic add per split ancestor (not measured).
- Bulk ops take none of these locks.  They exclude point writers by other
  means, so they read and adjust the shards directly.  Which means, and
  whether they cover a count read before a drain seam and applied after it,
  is open question 9.
- Shards belong to a node, not to a key prefix, so that compaction can lay
  them out with their node.
- A split, a join and a move of a count object are serialized by the lock
  of its node (sections 4.2 to 4.4).
- The root is always split.  Other nodes are split by traffic, not by depth
  (section 4).
- The split detector counts writes from another CPU per epoch of a coarse
  clock.  Its fields are racy, with relaxed atomics (section 4.1).
- The join signal is the epoch of the last update, packed with a 48-bit
  count in each shard word.  Compaction joins the cold nodes (section 4.1).
- The clock is the vDSO's CLOCK_MONOTONIC_COARSE, read once per
  count-changing point op.  A per-CPU epoch refreshed at each tick replaces
  it only if a benchmark shows the read is a bottleneck.
- Starting thresholds, to confirm by measurement: split at 64 writes from
  another CPU in one tick; join when no shard, or only one CPU's shard, was
  updated in the last 8 ticks.
- The split budget is a group attribute: a fraction of the group's
  node-arena bytes, 1/8 by default, with the roots exempt (open question
  2).

## 3. The count of a node

The count of a node is its bias plus the sum of its shards:

    count = bias + sum over CPUs of shard[cpu]

- A node that is not split has a bias only.
- A split node also has a block of per-CPU shards.

This makes the two conversions unequal:

- Splitting a node is O(1).  Allocate a block of zero shards.  The current
  count stays as the bias.
- Joining a node back is O(CPUs).  Add the shards into the bias, then drop the
  block.  The shards must not change meanwhile.

### 3.1 Where the count lives

Reason 3 decides this.  Writers update a count without holding its node's
lock.  So the count cannot live in the node's body.  A recompaction would copy
it while a writer adds to the old copy.

So a counted node points to a count object.  The object holds the bias,
and the shard block of a split node.  A relocation copies the pointer,
not the value.  A writer that loaded the pointer through the old body still
updates the same object.  The object is freed only when its node leaves the
trie, after a grace period, as node memory is today.  This answers reason 3.

A count object can also move to a new place, for its layout.  Section 4.4
shows how compaction does that beside the writers.

## 4. Which nodes are split

- The root is always split.  Every count-changing write reaches it.
- Every other node starts with a bias only.  It is split when its count is
  written often, from many CPUs.

The traffic decides, not the depth.  So a bulk op that moves a subtree to a
new depth needs no conversion.  A split node deep in the trie is still
correct: it costs memory.  Compaction joins it back once its traffic drops
(sections 4.1 and 4.3).

### 4.1 Detecting the traffic

To split: a write to the bias from another CPU than the last writer moves
the cache line once.  So the count object counts these writes, per unit of
time.  It keeps:

- the CPU of the last writer;
- an epoch, read from a coarse clock (CLOCK_MONOTONIC_COARSE, a few ms per
  tick);
- the number of writes from another CPU in that epoch.

A writer from the same CPU as the last one updates none of them.  A writer
from another CPU reads the clock.  If the epoch moved, it starts the count
again at 1.  Otherwise it adds 1.  Past a threshold T, it splits the node,
as section 4.2 shows.  The fields sit on the line of the bias, which the
writer writes anyway.  They are updated with relaxed atomics.  A lost
increment or a stale CPU only moves the split by a few writes.  It never
changes a count.

To join: compaction joins the split nodes which went cold, as section 4.3
shows.  To tell which, each shard word holds two fields:

- a 48-bit signed count;
- the 16-bit epoch of its last update.

A point op reads the coarse clock once, under its per-CPU lock, and stores
that epoch in every shard it updates.  The shard stays one word, so this
adds no memory.  Compaction never joins the root.  It joins another split
node in two cases:

- no shard was updated in the last few epochs;
- only one CPU's shard was.

A hot node is not joined, so it does not split again after each pass.

The epoch wraps: at about 4 ms per tick, 16 bits last about 260 s.  A shard
idle for a multiple of that looks recent, so compaction keeps its node split
until a later pass.  That is safe.

A node is never joined if compaction never runs.  That is still correct, and
costs only the memory of its shards (open question 2).

### 4.2 Splitting

A split, a join and a move of one count object are serialized by the lock
of its node.  A point op holds only C, P and GP, so a writer that wants to
split an ancestor tries that node's lock.  If the lock is taken, it skips
the split: the split is only a hint.

Under the node's lock, the splitter publishes a block of zero shards.  The
other point writers keep running:

- a writer that loads no block adds to the bias;
- a writer that loads the block adds to the shard of the CPU whose lock it
  holds;
- a writer that loaded no block just before the block was published still
  adds to the bias.  The count stays right, since it is bias plus shards.

### 4.3 Joining

A join runs under the node's lock, beside the point writers:

1. take the node's lock;
2. publish "no block": point writers from now on add to the bias;
3. take and release each per-CPU lock, one at a time;
4. add the shards into the bias;
5. release the node's lock, and free the block after a grace period.

Step 3 works because a writer loads the block pointer while it holds its
per-CPU lock (section 5).  So a writer that saw the block holds one of these
locks until it is done with it.  Once each lock has been taken once, no
writer uses the block any more, and step 4 reads still shards.  Step 3
never holds more than one per-CPU lock at a time.

### 4.4 Moving a count object

A move is the same protocol.  In step 2, the node points to the new object.
In step 4, the bias and shards of the old object are added into the bias of
the new one.  Compaction moves count objects this way, along with the nodes
it relocates.  It already takes the lock of each node it relocates.

## 5. Updates

A point op that changes the number of keys:

1. takes the per-CPU lock of the CPU it runs on;
2. under that lock, loads the count-object pointer and the block pointer of
   each ancestor of the change, up to the root;
3. adds the delta to each of them:
   - if the node is split, to the shard of the CPU whose lock it holds;
   - if not, to its bias, with an atomic add;
4. releases the lock.

Every count update, the bias included, runs under the per-CPU lock.  A join
or a move waits for the writers by cycling these locks, as section 4.3
shows.  A bias add outside the lock could still land in a count object which
a move has already read.  The bias add stays atomic: writers on other CPUs
add to the same bias under their own locks.

A migration between steps 1 and 4 is harmless: the lock guards the shards of
the CPU it names, wherever the thread runs.

A point op does these steps before it leaves its read-side section.  A bulk
op waits for the point ops in flight before it reads a count, so that wait
covers their count updates too.  Otherwise a bulk op could sum a count that
is one key off.

An add never loses an update.  This answers reason 2.  The root is always
split, so no single word is in every write set any more.  This answers
reason 1.

The cost is that the counts no longer change atomically with the
structure.  A reader can see a key without its count, or a count without
its key.

## 6. Reads

- `cds_ft_count_keys`: the root's count, O(CPUs).
- `cds_ft_count_keys_prefix`: descend to the prefix, then read one count:
  O(prefix length), plus O(CPUs) if that node is split.
- `cds_ft_lookup_nth`, `cds_ft_iter_skip_forward` / `_reverse`: descend by
  counts, as today.  Each split node on
  the way costs O(CPUs) per child count it reads.

Under concurrent writers, all of these are approximate.  Today a COARSE
rank-stats trie reads one root count, so its total is linearizable.  The
comment of `cds_ft_count_keys` already calls its result "an approximation
when updates are in progress".  So its documented contract still holds, but
its behaviour changes.  The contracts of the order queries do not say the
same: open question 12.

## 7. Bulk ops

A bulk op excludes point writers (but see open question 9).  It reads a
subtree's count as bias plus shards.  It adds that count to each new
ancestor and subtracts it from each old one.  Each split node it reads costs
O(CPUs).  It never walks the subtree it moves.

## 8. Open questions

1. The thresholds.  Agreed starting points, to be confirmed by measurement:
   - split at T = 64 writes from another CPU in one tick;
   - join when no shard, or only one CPU's shard, was updated in the last 8
     ticks.
2. A bound on split nodes.  Decided: a group attribute,
   `cds_ft_group_attr_set_split_budget()` (name to settle).  It caps the
   bytes of all split blocks of the group's tries at a fraction of the
   group's node-arena bytes, 1/8 by default.  The roots are exempt, so a
   small trie can still split its root.  At the budget, a split is refused
   and the node keeps its bias, which stays correct.  The bound is soft:
   removes can leave the group over it, and compaction's joins bring it
   back.  A fraction of 0 allows no split but the roots.  To check: that
   the arena allocator gives the group's node bytes cheaply.
3. Memory per trie, and `CDS_FT_OPTIMIZE_RSS`: split less, or not at all.
4. The count object: one more allocation and one more pointer per counted
   node.  Can it sit next to the node in the same arena slot, and still be
   left behind by a relocation?
5. The per-CPU lock.  Its section is short, but a writer on the same CPU can
   find the holder preempted.  Proposed: spin briefly, then sleep.
6. Order queries that read through split nodes: how much does O(CPUs) per
   child count cost, compared with today's COARSE select?
7. Proof work, before any code:
   - herd7 for the online split (section 4.2) and the bias atomic adds against
     a reader;
   - the Spin model checker for split, join and bulk moves together.
8. Which consumer needs order queries beside FINE writers?  A consumer which
   needs only the total could use a sharded root count alone.  Decision 1
   rejects that, because each bulk op would then walk the subtree it moves.
   Is that cost acceptable for such a consumer?
9. How bulk ops exclude point writers.  A bulk op flips the trie to a mode
   where every writer takes the FT-wide writer lock.  It drops that lock at
   each drain seam, where point ops can run.  The comment above the bulk ops
   in include/urcu/fractal-trie.h says so.  Answered, by reading the code at
   3ac67206: no bulk op carries across a seam a count that a point writer
   can change.
   - `cds_ft_detach` reads the count (ft-detach.h:316) and subtracts it from
     the live ancestors (:503) with no seam between.  It stores it into the
     detached root (:657) after two seams, once the subtree has left the
     live trie.
   - `cds_ft_graft_swap` does the same.  It reads the count at
     ft-graft.h:4543 and folds it at :5351.  It stores it into the swap
     trie's root at :5549, after the seam at :5485.
   - `cds_ft_graft` and `cds_ft_merge` count an exclusive source trie.  The
     seams of the detach that merge calls (ft-merge.h:3797) are skipped on
     an exclusive trie.
   - The rekeys have no seam.
   The rule to keep: a bulk op never carries the count of a subtree that
   point writers can still reach across a seam.  It reads that count again
   after the seam instead.  A debug check could enforce it.
10. The cost of a join or a move: O(CPUs) lock cycles, each one uncontended
    unless that CPU is writing.  Compaction pays it for each split node it
    joins or moves.
11. The clock read on each count-changing point op.  Decided: start with
    CLOCK_MONOTONIC_COARSE through the vDSO.  Move to a per-CPU epoch,
    refreshed at each tick, if a benchmark shows the read is a bottleneck.
12. What the order queries return when a child's count disagrees with the
    keys under it.  Answered, by reading ft-ordered-query.h at c4c1784a.
    One pass descends by subtracting child counts.  It does not retry:
    ft_rank_two_pass retries only while a rekey move is in flight.  So:
    - a count too high sends the pass into a child which runs out of keys:
      NOT_FOUND, although n is below the number of keys;
    - a count too low lands the pass one child further: the key of a
      neighbouring rank.
    The header of `cds_ft_lookup_nth` says NOT_FOUND only for n at or past
    the number of keys.  This can likely happen today too.  Under COARSE
    each commit is atomic, but a descent spans commits.  That is from
    reading the code, not from a test.
    Proposed: document that under concurrent updates these queries are
    approximate, as `cds_ft_count_keys` is.  A bounded retry on a NOT_FOUND
    which the root count contradicts is the other option.
