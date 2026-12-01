# Rank stats with concurrent writers: uncounted hot nodes

Status, 2026-12-01.  These parts of this note are implemented:

- The lock rule of section 3.  A FINE group no longer turns COARSE when
  it enables rank stats.
- The static form, a fixed uncounted depth
  (`cds_ft_group_attr_set_rank_uncounted_depth`, section 4.1).
- The dynamic form (`cds_ft_group_attr_set_rank_dynamic`, sections 4.2
  to 5.5).  Writers demote hot nodes and promote cold ones.
- The recount: `cds_ft_rank_stats_recount` and its steps (section 5.3).

These parts are a design only:

- The cap on the number of uncounted nodes (section 4.2).
- The bulk ops on groups with uncounted nodes (section 7).
- An optional split counter at the root (section 9).

The herd7 tests `doc/litmus/FT-rankpro-locks*.litmus` check the
orderings of the promotion.

This note builds on `ft-rank-stats-count-domains.md`.  It replaces an
earlier version, which proposed per-CPU split counters at every hot node
(section 9).

## 1. The problem

With rank stats on, every node carries `nr_keys`, the number of keys in its
subtree.  `cds_ft_count_keys` reads the root's count.  The order queries
(`cds_ft_lookup_nth`, `cds_ft_iter_skip_forward` / `_reverse`) descend by
counts.  An insert or a remove records the new count of every ancestor in
its own commit.

Until 2026-12-01, `cds_ft_group_attr_set_rank_stats` turned a FINE group
into a COARSE one.  `ft-rank-stats-count-domains.md` section 2 gives three
reasons:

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
`cds_fair_mutex`.  The lock rule of section 3 avoids reasons 2 to 4 under
FINE: a writer locks each counted node before it records its count.  A
FINE rank-stats group now does so.  Reason 1 remains: every writer of the
trie takes the root's lock, from its count walk to its commit.

`test_urcu_ft` measured these writes per second, with 1 reader, on 16 CPUs
of one NUMA node.  The keys are 4 bytes, below 65536, so they share their
first two bytes.

| writers | COARSE, rank | FINE, counted root | FINE, no rank |
|---------|--------------|--------------------|---------------|
| 4       | 995,000      | 2,030,000          | 2,060,000     |
| 8       | 910,000      | 1,940,000          | 1,990,000     |
| 16      | 572,000      | 1,670,000          | 1,700,000     |
| 32      | 584,000      | 1,570,000          | 1,610,000     |

On these keys the root's lock costs FINE writers 3% at most.  So
uncounted nodes matter only where writers meet more often: on the root,
or on a hot node below it.  That depends on the keys and the load.

The DNS churn benchmark of the efficios-trie-benchmark repository
(`bench_scale_ft.c`, branch `zipf-dns-rank`) shows such a case.  Its
keys are DNS names, such as `com.google.churn012345.zone7`, over 24
domains, beside 1,000,000 other names.  Its writers pick their keys
uniformly, or with a Zipf distribution over the domains.  On 16 CPUs of
one NUMA node, with 16 writers, writes per second:

| keys                   | FINE, counted root | FINE, best static L | FINE, dynamic | FINE, no rank |
|------------------------|--------------------|---------------------|---------------|---------------|
| uniform                | 383,000            | 1,373,000 (L = 16)  | 1,541,000     | 1,616,000     |
| Zipf over domains, 1.2 | 349,000            | not measured        | 1,459,000     | 1,486,000     |
| Zipf over domains, 2.0 | 320,000            | 661,000 (L = 16)    | 1,337,000     | 1,403,000     |

The library was built with `-O2 -DNDEBUG -march=native`, with the code
this note describes.  The static L column comes from an earlier run,
before the promotion existed.

These keys are deep, so a writer locks a long counted chain.  A counted
root then costs FINE writers 75%.  A static depth helps while the writers
spread out.  When they meet in one domain, its subtree still has a
counted top below any L, and the writers meet there again.  The dynamic
form follows them.  Each figure is one run: they vary by up to 20%.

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

The uncounted nodes form the top of the trie: every node below a counted
node is counted.  A writer stops its climb below the first uncounted node
(section 3).  A counted node above that point would miss the writer's
delta.  Sections 4, 5 and 7 keep this invariant.

## 3. The rule: a count is protected by its node's lock

This is section 3.1 of `ft-rank-stats-count-domains.md`, unchanged.  A
node's `nr_keys` is protected by that node's own lock, like its body.

- An insert or a remove locks every counted ancestor of the change, up to
  the first uncounted one.  It re-reads each count under the lock.  Its
  count edges then park on words it holds.  This answers reason 2.
- A peer that recompacts a counted node holds that node's lock.  So it
  cannot copy a count this op is changing.  This answers reason 3.
- A split of a counted compressed run holds the run's lock.  A writer
  below the run that changes a count needs the run's lock too, since the
  run is counted and on its chain.  So the split reads the counts it
  derives under exclusion.
- A split of an uncounted run, above a counted child, builds a counted
  piece from the child's count (`old_child_nr_keys`).  A writer below the
  child stops its climb below the run, so the run's lock does not exclude
  it.  So the split also holds the child's lock
  (`ft_insert_dlm_acquire_split`).  These two bullets answer the fourth
  problem.
- The uncounted nodes are in no write set.  This answers reason 1.

The counts stay in the op's own commit, so they change atomically with the
structure, as today.

The `nr_keys` word also says whether the node is counted (section 5.1).
No new field is needed.

## 4. Which nodes are uncounted

### 4.1 Static: a fixed depth

The start depth of a node is the number of key bytes consumed above it.
With an uncounted depth L, a node is uncounted when its start depth is
below L.  A node takes this state when it is built, and keeps it.  A bulk
op would move a subtree to another depth, so such a group refuses the
bulk ops.

On `test_urcu_ft`, L = 1, 2 and 3 all ran writers as fast as FINE
without rank stats.  The run used 65536 dense 4-byte keys and 4 to 32
writers, on one NUMA node.  At L = 1 and 2 the writers do meet on the
counted node of byte 2.  About one write in ten is refused there once,
and retries.  A retry is cheap, and two thirds of the writes hold that
node already for their structure change.  So the refusals did not show
in throughput.  This is one dense key set on one node: it is not a rule
for choosing L.  On DNS keys, no L follows a hot domain (section 1).

### 4.2 Dynamic: the state is stored

The dynamic form changes the set at run time.  The state then cannot be a
function of the position: it is stored in the node's `nr_keys` word
(section 5.1).

A node becomes uncounted when writers meet on it (demotion, section 5.2).
It becomes counted again when its writes have cooled down (promotion,
section 5.3).  The uncounted nodes stay the top of the trie:

- demote a node only when it is the root, or its parent is uncounted.
- promote a node only when all its children are counted.

The initial uncounted nodes are those whose start depth is below the
static depth L, when the group sets one.  They are pinned: they are
never promoted.  A fresh node at such a depth starts uncounted and
pinned too.  Its ancestors are at smaller depths, so they are pinned
as well, and the top rule holds.  Without L, no node starts uncounted,
not even the root.  Writers demote the root when they meet there.

A cap on the number of uncounted nodes would bound the read cost
(section 8).  At the cap, a hot node would stay counted, and its
writers would keep contending.  That is correct, and slower.  No cap
is implemented yet (open question 6).

## 5. Changing state

### 5.1 The state word

A counted node's `nr_keys` holds its count, shifted left by one.  Bit 0
carries the txn proxy tag.  An uncounted node holds no count.  Its word
holds the UNCOUNTED flag, which is the top bit.  A pinned node also has
the pinned bit, bit 9 (section 4.2).  In a counted word, bit 9 is part
of the count.

The heat of section 5.4 is not in this word.  In `nr_keys` it would
need a CAS, beside the count and the parked proxies.  It is two fields
of the node's metadata instead: an 8-bit heat, and the 16-bit epoch at
which it was last written.  On a 64-bit build they fill tail padding,
and the metadata keeps its 48 bytes; on a 32-bit build it grows by 4
bytes.  The heat is only a signal.  Writers load and store it relaxed,
with no lock, and a lost update is fine.

A count must fit below the UNCOUNTED flag.  On a 32-bit build that
leaves 2^30 keys per node (open question 7).

### 5.2 Counted to uncounted (demotion)

A writer whose take of a counted node on its count walk is refused notes
it, in thread-local storage.  Each entry names the node and the time of
its first refusal.  After K refusals on the same node within a window W,
the node is due.  The detection adds no state to the node and no write
to its cache line.  Each writer must see the contention itself.  K and W
are open question 1.

The next count walk of that writer which holds the due node demotes it.
Only a node whose parent is uncounted may be demoted.  When the parent of
the due node is counted, the walk demotes the top counted node above it
instead.  Without this carry, a hot node below a counted parent would
stay counted for good.  Its writers hold it while they take the nodes
above it, so these nodes see no refusal of their own.  So the writers of a
deep hot node demote the nodes above it first, one per demotion.

The demotion is a record in the writer's own commit, under the node's
lock.  It stores UNCOUNTED in place of a count, with the heat saturated.
The climb stops there.  When the op replaces the node with a fresh copy,
the writer stores UNCOUNTED on the copy instead.  The saturated heat
delays the next promotion: a node just demoted is hot.

The writer reads the parent's state without the parent's lock, after
it took the node.  A promotion of the parent takes the node before it
stores the parent's count, so it finds the node demoted and gives up
(section 5.3).

A writer that read "counted" just before the change is harmless.  It locks
the node, reads the word again under the lock, finds UNCOUNTED, and stops
its climb below the node.

### 5.3 Uncounted to counted (promotion)

A promotion makes an uncounted node N counted again while writers run.
It takes N's lock, then the lock of each child node of N, in key order.
A leaf child needs no lock: N's lock covers its slot.  The promotion
gives up if a child is uncounted.  With all the locks held, it stores
N's count: the sum of the children's counts, plus one when a key ends
at N.  Then it releases everything.

Why the count is exact.  Take a child C of N.  A writer which could
change the sum is in one of these cases:

- It changes a count below C.  It holds C, and reads N's state only
  after that take.  If it held C before the promotion, it has
  committed when the promotion gets C.  C's count then includes its
  change.  If it takes C after the promotion released C, it finds N
  counted, and climbs to N.
- It changes N itself.  It holds N.
- It demotes C.  It holds C, and reads N's state.  The promotion then
  finds C uncounted, and gives up.

The herd7 tests `doc/litmus/FT-rankpro-locks*.litmus` check these
orderings.  Each variant drops one of them, and herd7 then finds the
bad outcome.

The escalation lane.  Each trie has a lane (`struct ft_lane`): a FIFO
mutex and an `active` word.  An op which retried past its budget takes
the lane and raises `active`.  Every other op then queues at the start
of its next attempt, and only the attempts already in flight run on.
One such hold of the lane is an episode.

On a FINE trie a promotion runs as one episode.  So a lock which it
wants can only be held by an attempt in flight.  That attempt commits
or aborts, releases the lock, and then queues.  The lane plays no part
in the count's exactness.  It bounds the retries:

- A refused take spins for at most 20 us, with no yield.  Every writer
  of the trie waits meanwhile, and a yield could stretch that wait to a
  time slice.
- A promotion gives up once 50 us have passed in all.
- A promotion by a recount step also gives up at the end of the step,
  100 us after the step began.

When a writer's promotion gives up, it saturates the node's heat.  So
writers do not start another episode against the same held lock at
once.  A recount step leaves the heat alone, and counts the node as
refused.

So a lock held for long costs a give-up, never a deadlock.  No grace
period enters this wait.  The lane holder waits for none.  No point op
waits for one while it holds a node lock.  The bulk ops, which do, are
refused on these groups (section 7).

On a COARSE or external-sync trie, the writer exclusion replaces the
locks and the lane.  On an exclusive trie, no other thread runs.  The
promotion is then one step, with no lock.

Who promotes:

- A writer.  Its count walk stops at an uncounted, unpinned node N.
  When that stop is sampled (section 5.4) and finds N cold, the writer
  notes N.  It promotes N when its outermost writer scope exits, after
  its op ended, on every kind of trie.  It then holds no node lock and
  is not in the lane.  On a COARSE or external-sync trie, the writer
  exclusion still covers it.  One attempt: it may give up.
- The recount: `cds_ft_rank_stats_recount()`, or its steps
  (`cds_ft_rank_recount_begin`, `_step` and `_end`).
  - It runs in passes over the uncounted nodes, in key order, a parent
    before its children.  A pass promotes a node only when all its
    children are counted.  It defers the others to a later pass.
  - A step goes on from a key cursor, as `cds_ft_compact_step` does.
    It runs in one read-side section and one lane episode of its own.
    It visits at most `batch` uncounted nodes, and stops after 100 us.
    That bounds how long every writer waits for it.  No node pointer
    survives a step, so the next pass sees what writers changed.
  - A retired node, or a skip slot which does not re-anchor at its own
    depth, counts as a miss.  A pass with a miss cannot end the
    recount.  At rest neither happens: a skip slot's length matches its
    compressed node, which `cds_ft_verify` checks.
  - `cds_ft_rank_recount_last_pass` gives the promoted, deferred,
    refused, hot and missed counts of each pass.
  - Without force, a pass skips hot nodes, and so defers their
    ancestors.  This is the form to run beside writers.
  - The height of an uncounted node is 0 when all its children are
    counted.  Otherwise it is 1 plus the greatest height of its
    uncounted children.  With no writer, pass k promotes the nodes of
    height k - 1.  So the recount ends after at most h + 2 passes,
    where h is the greatest height.  Pinned nodes hold up nothing: all
    their ancestors are pinned too.
  - `cds_ft_rank_stats_recount` runs with force.  Its contract is that
    every unpinned node is counted on return when no writer runs, hot
    ones included.  It is meant for quiet periods.  Under QSBR it
    passes a quiescent state between steps.  It gives up with
    `CDS_FT_STATUS_BUSY_ERROR` past a bound in passes.
- Readers store nothing.

History.  An earlier design marked N PROMOTING and finished it after a
polled grace period; a later one let writers run during the promotion
with a cursor and an accumulator, checked with a Spin model which is
not in the tree.  Both
worked, and both were more machinery than the problem needs: the lane
already keeps new writer attempts out, so plain locks suffice.

### 5.4 The heat: a decaying write rate

The heat of an uncounted node estimates how often its subtree is
written.  Only the first uncounted node above a change gains heat: the
node where the writer's climb stops.  A writer promotes only such a
node (section 5.3).

- A writer samples one in 16 of its stops at an uncounted node.  A
  pinned node gains no heat.  A sampled stop loads the heat and its
  epoch, and decays the heat to the current epoch.  It adds one, and
  stores both, relaxed and with no lock.  Two writers which sample at
  once lose one sample: the heat is only a signal.  At 255 the heat
  saturates.  A saturated heat at the current epoch is left alone, so
  a hot node costs a shared read, not a write.  When a sampled stop
  leaves the heat below T, the writer promotes the node (section 5.3).
- A demotion stores the saturated heat.
- Decay is lazy.  An epoch is a coarse time step, read from
  `CLOCK_MONOTONIC_COARSE` (open question 2).  The heat halves each
  epoch with no sweep, and a node no one writes cools down by itself.

The epoch tag is 16 bits and wraps after 65536 epochs, about 18 minutes.
A node untouched for that long or more may look hotter than it is.  That
delays a promotion; it never breaks a count.

### 5.5 Fresh nodes

With a stored state, every node a writer builds must start in the right
state.  A fresh node starts uncounted in three cases:

- It takes the place of an uncounted node.  A copy (recompaction,
  relocation) is one such node.  The piece of a split which starts where
  the run started is another.  It takes the state word of that node, heat
  included.
- It is built right above an uncounted node.  It starts uncounted, with
  the heat of that node.  This keeps the top rule of section 4.2.  It is
  pinned only when its own start depth is below L.
- Its start depth is below L (section 4.2).

Otherwise it starts counted, with its count from the builder.  For
example, the suffix of a split uncounted run starts counted when the
child below it is counted.  `ft_rank_build_state` and
`ft_rank_copy_state` apply this rule at each builder site.

The copier reads the source's state under the source's lock.  A
promotion of the source holds that lock, so it cannot make the source
counted under the copy.

## 6. Reads

- `cds_ft_count_keys`: the root's count when the root is counted.  When it
  is not, the reader adds the counts of the root's children and the key
  that ends at the root.  It walks down through uncounted children.
- `cds_ft_count_keys_prefix`: as above, from the prefix's node.
- `cds_ft_lookup_nth` and the iterator skips already read the count of each
  child at each level, in key order.  An uncounted child adds the sum of its
  own children.

Each addend is exact.  A sum read while writers run is not atomic.  For
example, a key is removed from a child already read, then another key is
inserted in a child not yet read.  The sum counts both.  The static form
documents the rank queries as approximate while writers run, and exact
when none runs.  The dynamic form keeps that contract.

On `test_urcu_ft` with the static form, rank queries were slower than
with a counted root:

| L | `cds_ft_count_keys` | `cds_ft_lookup_nth` |
|---|---------------------|---------------------|
| 1 | about 5 times       | about 1.3 times     |
| 3 | about 400 times     | about 3 times       |

On the DNS benchmark of section 1, measured at rest after the writers
ran, a call took:

| form                   | `cds_ft_count_keys` | `cds_ft_lookup_nth` |
|------------------------|---------------------|---------------------|
| counted root           | 30 ns               | 3.5 us              |
| static, L = 8 to 12    | 2.5 to 6 us         | 4.5 to 8 us         |
| static, L = 16         | 470 us              | 390 us              |
| dynamic                | 17 to 54 us         | 14 to 34 us         |
| dynamic, then recount  | 23 to 27 ns         | 2.3 to 3.6 us       |

The dynamic form left 90 to 320 nodes uncounted after a 3-second run,
deep in the trie.  The writers' follow-on promotes a node only once its
writes cool down, and these writers never stop.  The last row runs
`cds_ft_rank_stats_recount` once the writers stopped.  It took 0.2 to
0.7 ms, and left no node uncounted.  The static rows come from an
earlier run, before the promotion existed.  An optional split counter at
the root would make `cds_ft_count_keys` cheap again (section 9).

## 7. Bulk ops

The static form refuses the bulk ops (graft, graft_swap, detach, merge,
merge_at, rekey_graft, rekey_merge).  The dynamic form refuses them too, in
its first version.  With a stored state they could be supported.  A bulk
op could place a subtree with an uncounted root under a counted node.  It
would then compute and store the counts of the subtree's uncounted nodes,
bottom-up, under the FT-wide writer lock.  Point writers can run during a
drain seam (`ft_writer_lock_gp_wait`) of a bulk op.  So a bulk op never
carries across a seam a count which they can still reach.

## 8. Costs and limits

- Lock-set size.  A count-changing op locks its counted chain, not only
  {C, P}.  A sorted lock set holds at most 16 members
  (`FT_LOCK_ORDER_MAX`).  The counted depth below the first uncounted node
  must stay within that bound.  A compressed run is one node, whatever its
  length.
- A hot subtree.  Its writers contend on its counted root until that root
  is uncounted.  Under COARSE they block on the trie-wide lock instead.
  Here they refuse, retry, and are ordered by the escalation lane.
- Reads.  Each uncounted node on a read path adds up to 257 loads.  A
  cap would bound it (section 4.2).  None is implemented yet.
- Memory.  The state is in `nr_keys`.  The heat adds three bytes per
  node, which fill tail padding of the metadata on a 64-bit build
  (section 5.1).  The detection adds only per-thread state
  (section 5.2).
- Writer stalls.  On a FINE trie, each promotion holds every writer of
  the trie back for up to 50 us.  Each recount step holds them back
  for up to 100 us of its own work (section 5.3).
- The ceiling.  Once the hot nodes are uncounted, writers no longer meet
  on counts.  FINE still has limits of its own:
  - the {C, P} node locks;
  - the root lock;
  - the mutex of each node arena (`arena->lock`), shared by the tries of a
    group.

  The last DNS measurement of FINE before section 1 had rank stats off.
  It used the DNS churn benchmark of the efficios-trie-benchmark
  repository at its commit
  79b3760, with liburcu at 1d96ed43.  With its per-node writer strategy,
  FINE measured 425,000 writes per second with one writer.  It reached
  1,108,000 with 8 writers, and fell to 580,000 with 16.  This design
  cannot go above that curve.  Section 1 measures FINE with rank stats on
  this benchmark.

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

A split counter at the root alone is a different case, and a planned
complement.  It would be optional: a group which needs a fast
`cds_ft_count_keys` beside uncounted nodes turns it on, and others keep
the plain root.  `cds_ft_count_keys` would then sum the root's shards,
whatever the uncounted nodes below it.  Only `cds_ft_lookup_nth`, the iterator
skips and the bulk ops would still sum uncounted nodes.  No builder
derives a count from the root's, so the first problem above does not
arise there.  The others still need a design: the shards must change
atomically with the structure, and the total must stay exact when no
writer runs.  The promotion must not assume that the root holds a count
word, since the root may keep its count in the shards instead.

## 10. Measure first

Done:

- on `test_urcu_ft`: the FINE ceiling of the static form (section 4.1),
  its read cost (section 6), and FINE writers with a counted root
  (section 1);
- on the DNS benchmark: writers of the static and dynamic forms, with
  uniform and Zipf keys (section 1), and the read cost at rest
  (section 6).

Still to measure:

1. Rank queries while the writers run, beside the writes.
2. Writers spread over two NUMA nodes, where a refused take costs more.
3. For the dynamic form: how often nodes change state under a steady load.
   A node that flips back and forth costs a lane episode at each
   promotion.

## 11. Open questions

1. The demotion threshold K and its window W (section 5.2).  The code
   uses K = 8 and W = 10 ms, which no measurement has tuned.
2. The epoch length and the promotion threshold T (section 5.4).  The
   code uses fixed defines: an epoch of 2^24 ns (about 16.8 ms), T = 4,
   and a sample of 1 stop in 16.  No measurement has tuned them.
3. Done, as history: Spin models of the earlier promotion designs
   (section 5.3).  They are not in the tree.  The lane design rests on
   the lock orderings of the FT-rankpro-locks herd7 tests, and on the
   bound of the lane's retries.  It has no model of its own.
4. Done: writers and the recount promote; readers store nothing.
5. Done: the audit of the builder sites (section 5.5).
6. The cap on uncounted nodes.
7. 32-bit builds: the UNCOUNTED flag leaves 2^30 keys per node.
8. Which consumer needs order queries beside FINE writers?  A consumer that
   needs only the total could keep rank stats off and maintain a per-CPU
   total, exact when no writer runs.
