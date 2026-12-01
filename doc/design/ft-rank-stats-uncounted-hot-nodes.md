# Rank stats with concurrent writers: uncounted hot nodes

Status, 2026-12-01.  Part of this note is implemented:

- The lock rule of section 3.  A FINE group no longer turns COARSE when
  it enables rank stats.
- The static form, a fixed uncounted depth
  (`cds_ft_group_attr_set_rank_uncounted_depth`, section 4.1).
- The dynamic form without promotion
  (`cds_ft_group_attr_set_rank_dynamic`).  This is the state word of
  section 5.1, the demotion of section 5.2 and the fresh nodes of
  section 5.5.  Only a demotion sets the heat, to its maximum.  No code
  sets the epoch or PROMOTING.

These parts are a design only:

- The promotion (section 5.3) and the heat which drives it
  (section 5.4).  So today an uncounted node stays uncounted, and the
  uncounted set only grows.
- The cap on the number of uncounted nodes (section 4.2).
- An optional split counter at the root (section 9).

The herd7 tests `doc/litmus/FT-rankdyn-*.litmus` check the orderings of
the promotion.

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

| keys                  | FINE, counted root | FINE, best static L | FINE, dynamic | FINE, no rank |
|-----------------------|--------------------|---------------------|---------------|---------------|
| uniform               | 369,000            | 1,373,000 (L = 16)  | 1,573,000     | 1,636,000     |
| Zipf over domains, 2.0 | 306,000           | 661,000 (L = 16)    | 1,127,000     | 1,387,000     |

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
delta.  Sections 4, 5 and 7 keep this invariant.  The promotion would
allow one short exception, which it then undoes (section 5.3).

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

- demote a node only when its parent is uncounted.  The root is always
  uncounted, so it is never demoted.
- promote a node only when all its children are counted.

For the demotion rule, a PROMOTING parent counts as counted: a writer
which finds it does not demote the child.  For the promotion rule, a
PROMOTING child does not count as counted.  The promotion then gives up
(section 5.3, step 3).

The initial set is the static depth L when one is set, and only the root
otherwise.  A cap on the number of uncounted nodes would bound the read
cost (section 8).  At the cap, a hot node would stay counted, and its
writers would keep contending.  That is correct, and slower.  No cap is
implemented yet (open question 6).

## 5. Changing state

### 5.1 The state word

A counted node's `nr_keys` holds its count, shifted left by one.  Bit 0
carries the txn proxy tag.  An uncounted or promoting node holds no count.
Its word holds instead:

- a flag: UNCOUNTED or PROMOTING;
- an 8-bit heat (section 5.4);
- the 8-bit epoch at which the heat was last written.

The flags use the top bits, so a count must fit below them.  On a 32-bit
build that leaves 2^29 keys per node (open question 7).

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

The writer reads the parent's state without the parent's lock.  That
read and the commit fall in one read-side section, so a promotion of the
parent waits for it (section 5.3, step 2).

A writer that read "counted" just before the change is harmless.  It locks
the node, reads the word again under the lock, finds UNCOUNTED, and stops
its climb below the node.

### 5.3 Uncounted to counted (promotion)

Three steps, online, beside the writers:

1. Mark.  CAS the word from UNCOUNTED to PROMOTING.  Start a polled grace
   period (`update_start_poll_synchronize_rcu` of the flavor).  Store its
   cookie in a per-trie table of pending promotions, keyed by the node.
   The cookie is an `unsigned long`, too wide for the word.  If the table
   is full, do not mark.
   From then on, writers in the node's subtree lock the node as if it were
   counted.  They record no count into it.  Readers still compute its count
   from its children.
2. Wait for the grace period.  A writer reads the state and commits in one
   read-side section: each attempt of a point op opens its section in
   `ft_op_begin()` and closes it in `ft_op_end()`.  So a writer that read
   UNCOUNTED before step 1 has committed after the grace period.  So has a
   writer that demoted a child on the strength of that read.
3. Finish, under the node's lock.  No writer can change a count in the
   subtree without that lock.  First read the state and the pending slot
   again under the lock: the node must still be PROMOTING, and the grace
   period of the slot's own cookie must be over.  Otherwise store nothing.
   If a child is UNCOUNTED or PROMOTING, store UNCOUNTED back, with the
   heat saturated.  Then give up.  A child was demoted or marked
   meanwhile.  The saturated heat keeps readers from marking the node again
   until it has cooled down.  Otherwise sum the
   children's counts, add the key that ends at the node if there is one,
   and store the sum.  The node is counted.
   Both the finish and the give-up free the pending slot, under the node's
   lock.

Who runs each step:

- A reader that sums the node may mark it (step 1).  It does so when the
  node is UNCOUNTED, its heat is below a threshold T, and every child it
  just read is counted.  The sum is needed anyway, so the check costs
  nothing more.

- A reader that finds the node PROMOTING, with its grace period over, may
  finish it (step 3).  It try-locks the node.  If the take is refused, it
  stores nothing and sums as usual.  Otherwise it stores the exact sum it
  computes under the lock, and releases the lock.  A reader has no pending
  delta, so the sum is stored as it is.  Later readers then read one count
  instead of summing.

  Readers must not store to nodes often.  A reader stores at most twice per
  promotion: the mark, and the finish.  A reader that finds the node hot,
  or PROMOTING with its grace period not over, stores nothing.  A
  promotion that gives up leaves the heat saturated (step 3), so marks
  cannot repeat at the rate of the sums.  The heat decay is computed on
  load, never stored by a reader.
- A writer whose climb reaches a PROMOTING node already holds its lock.  If
  the grace period of its cookie is over, the writer finishes (step 3)
  inside its own commit.  Its own delta to a child is still pending in its
  txn, so it stores the sum plus that delta.  It then frees the table slot.
- `cds_ft_rank_stats_recount()`, a dedicated call, forces the promotion:
  mark the frontier nodes, wait one grace period, and finish each under its
  lock.  It finishes a node only on the cookie of its own mark, not any
  node it finds PROMOTING.  This is the forced path, outside any hot path.

A PROMOTING node that nobody finishes stays PROMOTING.  Readers keep
summing it, which is correct.

### 5.4 The heat: a decaying write rate

The heat of an uncounted node estimates how often its subtree is written.
Only the first uncounted node above a change gains heat: the node where
the writer's climb stops.  Promotion happens only there (section 4.2).

- A writer samples 1 count-changing op in 16.  A sampled writer loads the
  word, decays the heat to the current epoch, adds one, and CASes the word.
  A lost CAS is dropped: this is a heuristic.  At 255 the heat saturates.
  A saturated heat at the current epoch is left alone, so a hot node costs
  a shared read, not a write.
- Decay is lazy.  An epoch is a coarse time step, read from
  `CLOCK_MONOTONIC_COARSE` (open question 2).  A reader or writer that
  loads the word computes `heat >> (now - epoch)`.  So the heat halves
  each epoch with no sweep, and a node no one writes cools down by itself.

The epoch tag is 8 bits and wraps.  A node untouched for 256 epochs or
more may look hotter than it is.  That delays a promotion; it never breaks
a count.

### 5.5 Fresh nodes

With a stored state, every node a writer builds must start in the right
state.  A fresh node starts uncounted in three cases:

- It takes the place of an uncounted node.  A copy (recompaction,
  relocation) is one such node.  The piece of a split which starts where
  the run started is another.  It takes the state word of that node, heat
  included.
- It is built right above an uncounted node.  It takes the state word of
  that node.  This keeps the top rule of section 4.2.
- Its start depth is below the initial depth (section 4.2).

Otherwise it starts counted, with its count from the builder.  For
example, the suffix of a split uncounted run starts counted when the
child below it is counted.  `ft_rank_build_state` and
`ft_rank_copy_state` apply this rule at each builder site.

With the promotion, a copy of a PROMOTING node will start UNCOUNTED
instead, with the heat saturated.  The pending slot is keyed by the node,
so the copy has no cookie.  The copier holds the node's lock, and frees
the slot.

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

| form                 | `cds_ft_count_keys` | `cds_ft_lookup_nth` |
|----------------------|---------------------|---------------------|
| counted root         | 30 ns               | 4 us                |
| static, L = 8 to 12  | 2.5 to 6 us         | 4.5 to 8 us         |
| static, L = 16       | 470 us              | 390 us              |
| dynamic              | 25 to 90 us         | 25 to 65 us         |

The dynamic form demoted 100 to 350 nodes in a 3-second run, deep in the
trie, and nothing promotes them back yet.  An optional split counter at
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
- Memory.  A node needs no new field: `nr_keys` holds the state.  The
  detection adds only per-thread state (section 5.2).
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
  cannot go above that curve.  Section 1 measures FINE and COARSE with
  rank stats on `test_urcu_ft`.  The DNS benchmark has not run with rank
  stats yet (section 10).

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
   A node that flips back and forth costs a grace period each time.

## 11. Open questions

1. The demotion threshold K and its window W (section 5.2).  The code
   uses K = 8 and W = 10 ms, which no measurement has tuned.
2. The epoch length and the promotion threshold T (section 5.4).  Group
   attributes, or fixed?
3. Done: a Spin model of sections 5.2 and 5.3.  Without the grace
   period it finds the lost update.  Under the rules above it holds.  Its
   searches are complete up to 3 writers or 2 readers.  It does not
   model:
   - a node that moves;
   - the two walks of the insert.  The chain take comes before the list
     take, then the record walk.  The record walk must treat a node it
     did not lock in the first walk as a refusal.
   - memory ordering.  The herd7 tests `doc/litmus/FT-rankdyn-*.litmus`
     check it.
4. A reader that finishes a promotion takes a node lock outside any
   writer op.  How it gets a lock context for the try-lock, and that the
   take never waits.
5. Done: the audit of the builder sites (section 5.5).
6. The cap on uncounted nodes, and the size of the pending table.
7. 32-bit builds: the flags leave 2^29 keys per node.
8. Which consumer needs order queries beside FINE writers?  A consumer that
   needs only the total could keep rank stats off and maintain a per-CPU
   total, exact when no writer runs.
