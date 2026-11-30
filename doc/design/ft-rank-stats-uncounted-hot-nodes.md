# Rank stats with concurrent writers: uncounted hot nodes -- design proposal

Status: tabled, 2026-11-29.  Nothing here is implemented.  It waits for a
use case that needs rank stats with FINE writers.  It builds on
`ft-rank-stats-count-domains.md`.  It replaces
`ft-rank-stats-split-counters.md`, an earlier version of this note that
proposed per-CPU split counters (section 9).

## 1. The problem

With rank stats on, every node carries `nr_keys`, the number of keys in its
subtree.  `cds_ft_count_keys` reads the root's count.  The order queries
(`cds_ft_lookup_nth`, `cds_ft_iter_skip_forward` / `_reverse`) descend by
counts.  An insert or a remove records the new count of every ancestor in
its own commit.

`cds_ft_group_attr_set_rank_stats` turns a FINE group into a COARSE one.
`ft-rank-stats-count-domains.md` section 2 gives three reasons:

1. The root count is in every write set.  Every insert and remove writes it.
   So exact counts serialize these writers at the root, whatever the
   locking.
2. A count record is a blind park: it stores the new value without checking
   the old one.  Two FINE writers that both store the root's N + 1 lose one
   update.  A FINE point op locks only {C, P}, plus GP when P is compressed.
   No lock covers the ancestors above them.
3. A relocation copies the count.  Under FINE, a peer can recompact an
   ancestor while this op's delta still targets the old body.  The delta
   lands where no reader looks, and is lost.

A fourth problem follows from the same locks.  Some structure changes build
fresh nodes whose counts they derive from a node they read.  The split of a
compressed run is one (`ft-insert.h`, the `old_child_nr_keys` read).  A
writer deeper in the subtree is not excluded by the splitter's locks.  Its
delta is then lost, or counted twice, in the fresh nodes.

COARSE avoids all four: it runs one writer at a time, under one
`cds_fair_mutex`.  Commit f4a7a5d0 added an early wake to that lock.  With
it, `test_urcu_ft` measured these COARSE writes per second, on 16 CPUs:

- 4 writers: 1,020,000;
- 8 writers: 899,000;
- 16 writers: 300,000.

So a consumer that needs fewer writes than that may only need a better
COARSE lock.  Work on that lock continues.  Section 8 says what FINE could
give above it.

## 2. The idea

A node whose count is written too often stops keeping it.  Such a node is
uncounted.  A reader computes the count of an uncounted node.  It adds the
key that ends at the node, if any, to the counts of its children.  Where a
child is uncounted too, it walks further down.  Every other node keeps its
count, exact, as today.

This is the count-domains design of `ft-rank-stats-count-domains.md`, with
one change.  Traffic decides which nodes are uncounted, not depth or subtree
size.

- With uniform keys, the root is the only hot node.  Uncounting the root
  removes the word that is in every write set (reason 1).  Its 256 children
  are written about 256 times less often each.
- With skewed keys, the nodes on a shared prefix are hot.  Reversed DNS
  names, for example, almost all start with `com.`.  These nodes are
  uncounted, plus perhaps one level below them.

The uncounted nodes form the top of the trie: every ancestor of an
uncounted node is uncounted too.  A writer stops its climb below the first
uncounted node (section 3).  A counted node above it would miss that
writer's delta.  Sections 4, 5 and 7 keep this invariant.

## 3. The rule: a count is protected by its node's lock

This is section 3.1 of `ft-rank-stats-count-domains.md`, unchanged.  A
node's `nr_keys` is protected by that node's own lock, like its body.

- An insert or a remove locks every counted ancestor of the change, up to
  the first uncounted one.  It re-reads each count under the lock.  Its
  count edges then park on words it holds.  This answers reason 2.
- A peer that recompacts a counted node holds that node's lock.  So it
  cannot copy a count this op is changing.  This answers reason 3.
- A split of a compressed run holds the run's lock.  A writer below the run
  that changes a count needs the run's lock too, since the run is counted
  and on its chain.  So the split's derived counts are read under exclusion.
  This answers the fourth problem.  A split of an uncounted run derives no
  count: its fresh nodes start uncounted.
- The uncounted nodes are in no write set.  This answers reason 1.

The counts stay in the op's own commit, so they change atomically with the
structure, as today.

An uncounted node holds a reserved value in `nr_keys` (count-domains,
section 3.2).  A promoting node holds a second one (section 5.2).  The word
stores the count shifted left by one.  Bit 0 carries the txn proxy tag.
The reserved values fit in the other bits, so they need no layout change.

## 4. Which nodes are uncounted

A writer uncounts a node when the node's lock is contended.  Under this
design, the writers below a counted node all acquire its lock.  When they
meet there, their acquires are refused, and they retry.  That is the cost
the design removes, and the refused writer sees it first.

Each writer counts its own refused acquires, per node, in thread-local
storage.  Once it sees enough refusals on one node in a short time, it
uncounts that node (section 5.1).  So the detection adds no state to the
node.  It adds no write to the node's cache line either.  It is slower and
noisier than a shared counter: each writer must see the contention itself.
The threshold and the time window are open question 1.

A writer uncounts a node only when the node is the root, or when its
parent is already uncounted.  A promoting parent does not count as
uncounted here.  So the root goes first, and the uncounted nodes stay the
top of the trie.  The root could also start uncounted, since with uniform
keys it is the hot node anyway.  Whether to, and who decides, is open
question 2.

Compaction, or a writer that sees the traffic drop, makes a node counted
again (section 5.2).

A cap on the number of uncounted nodes bounds the read cost (section 6).
At the cap, a hot node stays counted, and its writers keep contending.  That
is correct, and slower.

## 5. Changing state

### 5.1 Counted to uncounted

Count-domains calls this a demotion.  It runs online, beside the writers.
The writer that detects the contention takes the node's lock, stores the
reserved value, and releases the lock.

A writer that reads "counted" just before the change is harmless.  It locks
the node, re-reads `nr_keys` under the lock, finds the reserved value, and
stops below the node.  Count-domains section 4.3 gives the same argument.

### 5.2 Uncounted to counted

This also runs online, in three steps:

1. Lock the node.  Mark it "promoting": store a second reserved value in
   `nr_keys`, distinct from the uncounted one.  Release the lock.  From
   then on, writers in its subtree lock the node as if it were counted.
   They record no count into it, and they do not uncount its children
   (section 4).  Readers still compute its count from its children.
2. Wait for a grace period, without holding the node's lock.  A writer that
   read "uncounted" before step 1 climbs inside a read-side section, so it
   has committed its counts after the grace period.  So has a writer that
   uncounted a child of the node on the strength of that read.
3. Lock the node.  Now no writer can change a count in its subtree without
   this lock.  A child may hold a reserved value.  Then store the uncounted
   value back, release the lock, and give up.  The promotion is retried
   later.
   Otherwise sum the counts of its children, at most 256.  Add the key
   that ends at the node, if there is one.  Store the sum and release the
   lock.  The node is counted.

Promote bottom-up only: promote a node only when all its children are
counted.  An uncounted or promoting child holds a reserved value, which
step 3 cannot add.  Uncounting runs top-down (section 4).  So the uncounted
nodes stay the top of the trie.

This replaces the promotion of count-domains section 4.3, which could run
only under exclusion.  The race diagram there is the reason for step 2.
Whether these three steps are enough is open question 3.

## 6. Reads

- `cds_ft_count_keys`: the root's count when the root is counted.  When it
  is not, the reader adds the counts of the root's children and the key
  that ends at the root.  It walks down through uncounted children.  With
  only the root uncounted, that is at most 256 loads, plus one.
- `cds_ft_count_keys_prefix`: as above, from the prefix's node.
- `cds_ft_lookup_nth` and the iterator skips already read the count of each
  child at each level, in key order.  This is the rank pass of
  `ft-ordered-query.h`.  They read no count of the node they descend into.
  So an uncounted node costs nothing more there.  An uncounted child does:
  its count is computed from its own children.

Each addend is exact.  A sum read while writers run is not linearizable: a
writer can move a key from a child already read to one not yet read.  The
comment of `cds_ft_count_keys` already calls its result "an approximation
when updates are in progress".  So its contract holds, but its behaviour
changes: today a COARSE rank-stats trie reads one root count.

Two options, open question 4:

- document the results as approximate while writers run;
- read the sum twice, and fall back to an exclusive read after a bounded
  number of disagreements.

The order queries already read counts from several commits.  A descent
subtracts child counts, one commit after another.  `ft_rank_two_pass`
checks a descent against a second one only while a rekey move is in flight.
The previous version of this note found, by reading `ft-ordered-query.h`,
what a wrong count then gives:

- a count too high ends in NOT_FOUND, though n is below the number of keys;
- a count too low lands on a neighbouring rank.

## 7. Bulk ops

The bulk ops are graft, merge, detach and rekey.  A bulk op runs under the
FT-wide writer lock, which excludes point writers.  It drops that lock at
each drain seam, where point ops can run.  A bulk op that moves a subtree
whose root is counted moves that count in O(1), as today.  A bulk op that
moves an uncounted subtree root computes its count as a reader does.  The
work is bounded by the uncounted nodes in the moved subtree.

A bulk op may place a subtree with an uncounted root under a counted
node.  It then computes and stores the count of each uncounted node of that
subtree, bottom-up, before the next drain seam.  Point writers cannot change
these counts meanwhile: the bulk op holds the FT-wide writer lock.  So the
uncounted nodes stay at the top of the trie.

The previous version of this note found a rule for the drain seams.  It
still holds.  A bulk op never carries across a seam the count of a subtree
that point writers can still reach.  It reads that count again after the
seam.  By reading the code at 3ac67206, every bulk op follows this rule.

## 8. Costs and limits

- Lock-set size.  A count-changing op locks its counted chain, not only
  {C, P}.  A sorted lock set holds at most 16 members
  (`FT_LOCK_ORDER_MAX`).  The counted depth below the first uncounted node
  must stay within that bound.  A compressed run is one node, whatever its
  length.
- A hot subtree.  Its writers contend on its counted root until that root
  is uncounted.  Under COARSE they block on the trie-wide lock instead.
  Here they refuse, retry, and are ordered by the escalation lane.
- Reads.  Each uncounted node on a read path adds up to 257 loads.  The cap
  of section 4 bounds it.
- Memory.  A node needs no new field: `nr_keys` holds the reserved values.
  The detection adds only per-thread state (section 4).
- The ceiling.  Once the hot nodes are uncounted, writers no longer meet
  on counts.  FINE still has limits of its own:
  - the {C, P} node locks;
  - the root lock;
  - the mutex of each node arena (`arena->lock`), shared by the tries of a
    group.

  The last FINE measurement had rank stats off.  It used the DNS churn
  benchmark of the efficios-trie-benchmark repository at its commit
  79b3760, with liburcu at 1d96ed43.  With its per-node writer strategy,
  FINE measured 425,000 writes per second with one writer.  It reached
  1,108,000 with 8 writers, and fell to 580,000 with 16.  This design
  cannot go above that curve.  The COARSE figures of section 1 come from
  `test_urcu_ft`, a different benchmark.  So the gain over a tuned COARSE
  lock is known only once both run on one benchmark (section 10).

## 9. Why not split counters

The earlier version of this note kept a count at every node, split into
per-CPU shards on hot nodes.  A review found that it cannot keep counts
exact:

- Writers updated counts without the node's lock, so the derived counts of
  the fourth problem drifted for good.
- A reader during a join or a move of a count object could count the shards
  twice, or not at all.
- A sum of signed shards could go below zero.
- The counts no longer changed atomically with the structure.

It also cost memory and reads:

- one per-CPU lock per trie;
- a per-CPU block per split node, about 3 KB at 384 CPUs;
- O(CPUs) reads per split child.

Uncounted hot nodes keep the exact counts of today below the hot nodes, at
no memory cost per node.

## 10. Measure first

1. FINE with rank stats off, on the benchmark of f4a7a5d0 (section 1).
   That is `test_urcu_ft` with 4-byte keys and a 65536-key set, 1 reader
   and 1 to 16 writers.  This curve is the ceiling of any design here.  If
   it is under about twice a tuned COARSE lock at 8 to 16 writers, stop.
2. On the DNS benchmark keys (the efficios-trie-benchmark repository):
   - the counted chain depth below the root, against the 16-member bound;
   - the rate of refused acquires with only the root uncounted.

## 11. Open questions

1. The refusal threshold and its time window (section 4).
2. The cap on uncounted nodes, and whether it is a group attribute.
   Whether the root starts uncounted, and who decides it.
3. A Spin model of the promotion of section 5.2.  It runs beside writers,
   beside an uncounting of the same node, and beside an uncounting of one
   of its children.
4. Approximate sums, or a bounded double read (section 6).
5. Which consumer needs order queries beside FINE writers?  A consumer that
   needs only the total could keep rank stats off and maintain a per-CPU
   total, exact when no writer runs.
