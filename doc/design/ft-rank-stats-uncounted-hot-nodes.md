# Rank stats with concurrent writers: uncounted hot nodes

Status, 2026-12-02.  These parts of this note are implemented:

- The lock rule of section 3.  A FINE group no longer turns COARSE when
  it enables rank stats.
- The static form, a fixed uncounted depth
  (`cds_ft_group_attr_set_rank_uncounted_depth`, section 4.1).
- The dynamic form (`cds_ft_group_attr_set_rank_dynamic`, sections 4.2
  to 5.5).  Writers demote hot nodes and promote cold ones.
- The recount: `cds_ft_rank_stats_recount` and its steps (section 5.3).
- The seven bulk ops on groups with uncounted nodes (section 7).

These parts are a design only:

- The cap on the number of uncounted nodes (section 4.2).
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
below L.  A node takes this state when it is built, and keeps it until
a bulk op moves it.  A bulk op can move a subtree to another depth.  It
then sets the state of each moved node again (section 7).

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
waits for one while it holds a node lock.  The bulk ops wait for grace
periods: when they enter the bulk window, and at their drain seams.
All seven run on groups with uncounted nodes (section 7).  Section 7.2
gives why a bulk op does not deadlock with a promotion.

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

There are seven bulk ops: graft, graft_swap, detach, merge, merge_at,
rekey_graft and rekey_merge.  This section is the design which lets
them run on a group with an uncounted depth or with the dynamic form.
Its open points were decided on 2026-12-01 (open question 9).

All seven implement it (`ft_rank_restate_walk`).

### 7.1 Counts in a bulk op today

- A bulk op moves a subtree whole.  Its nodes keep their `nr_keys`
  words, at a new start depth.
- It reads the count of the moved root, with `ft_nr_keys_get` or
  `ft_node_key_count`.
- It folds that count into the destination's ancestors, in the commit
  that publishes the move (`glue.count_delta`,
  `ft_flip_txn_record_count_parent`).  The commit that unlinks the
  source folds the opposite delta into the source's ancestors.
- The fold is the count walk of the point writers.  On these groups
  `ft_rank_walk_locks` is true, so it already stops below the first
  uncounted ancestor.  It takes no lock: the bulk op excludes every
  writer (`ft_flip_txn_excludes_all`).
- A fresh node of a bulk op stores the count its builder computed.

Three things break with uncounted nodes:

1. The count reads.  On an uncounted node they return the state bits
   shifted right, not a count.
2. The depth.  A static group needs every node uncounted exactly when
   its start depth is below L.  A move breaks that for the nodes which
   cross L.  In the dynamic form, an uncounted moved root can land
   below a counted node, and a pinned node can land at depth L or
   more.
3. The fresh nodes.  These bulk builders do not call
   `ft_rank_build_state`:
   - the fresh roots;
   - the nodes which `ft_split_compressed_graft_build` builds itself;
   - the merged nodes of the merge;
   - the rekey's copies.

   The builders which go through `ft_build_branch` do call it, but two
   of them pass a wrong depth (section 7.5).

The source and the destination are always in the same group.  The
cross-trie ops check it, and a detached trie joins the group of its
source.  So both have the same L and the same form.

### 7.2 When writers can see the moved subtree

Every bulk op runs in a bulk window.  The op enters it with
`CDS_FT_SCOPED_BULK_GATE` or `ft_move_gate_enter`.  It raises the gate,
waits for one grace period, and takes the bulk lock (`bulk_lock`).  The
window lasts from the end of that grace period to the gate's exit.  In
the window, every writer scope of the destination takes its FT-wide
lock.  Point writers, the writers' promotions and the recount steps run
in a writer scope, so they queue on that lock.  The source of a
cross-trie op is exclusive, so it has no point writers.

At a drain seam (`ft_writer_lock_gp_wait`), the bulk op drops the
FT-wide lock while it waits for a grace period.  Point writers run
then.  Between two seams, only the bulk op changes counts, and
`ft_rank_count_at` returns an exact count.

A writer admitted at a seam relies on the top rule.  Its climb stops
below the first uncounted node.  If that node were below a counted one,
the counted node would miss the writer's change.  So the top rule must
hold at every seam, and when the window ends.

A promotion or a recount step never waits for a bulk op in a cycle.  At
a seam, the bulk op holds the bulk lock and keeps the gate raised.  It
holds no FT-wide lock and no node lock, and it is not in the lane.  No
promotion and no step takes the bulk lock or waits for the gate.  The
other waits are these:

| actor | holds | waits for |
| --- | --- | --- |
| bulk op, at a seam | bulk lock | a grace period, then the FT-wide lock |
| step on FINE, at a seam | FT-wide lock, read section | the lane, then node locks, bounded |
| step on FINE, begun before it | read section | the lane, then node locks, bounded |
| step on COARSE, at a seam | FT-wide lock, read section | nothing |
| promotion on FINE, begun before it | read section | the lane, then node locks, bounded |
| promotion on COARSE, at a seam | FT-wide lock | nothing |

A bounded wait ends after `FT_RANK_PROMOTE_NS` for a promotion, and
after `FT_RANK_STEP_NS` for a step.

On a FINE trie, no writer's promotion begins in the window.  A writer
scope which finds the gate raised takes no read-side section, so it
keeps no candidate (`ft_rank_txn_follow_on`).  `ft_rank_promote` also
gives up on a FINE trie while the gate is raised (`ft_bulk_active`).
On a COARSE trie, `ft_rank_promote` returns through
`ft_rank_promote_excl` before that check.  So a COARSE writer admitted
at a seam can promote a node there.  It does so in its own scope,
under the FT-wide lock, and takes no node lock.

The bulk op's grace period waits for the read-side section of a step or
of a FINE promotion.  Its take of the FT-wide lock waits for a step or
a COARSE promotion.  Every node lock take of a promotion or a step is
bounded in time (`ft_rank_take_retry`, `FT_RANK_TAKE_NS`).  So is the
promotion (`FT_RANK_PROMOTE_NS`) and the step (`FT_RANK_STEP_NS`).  So
the read-side section which the grace period waits for is bounded,
and every wait ends.  The time bounds carry this argument.

One premise adds to this: the bulk op holds no node lock at a seam.
With it, the takes do not even contend with the bulk op.  The seam rule
of `ft_writer_lock_gp_wait` states it.  `ft_seam_check` tests it under
`FEATURE_FT_HOLD_TRACE`.  Nothing enforces it in a release build.

The wait for the lane is not bounded by time.  A lane holder which
entered its writer scope in the window holds the FT-wide lock, so a
step cannot run beside it.  Any other lane holder entered its scope
before the window.  It does not need the FT-wide lock, and waits for
nothing the bulk op holds at a seam.  This is a
reading of the code, not a proof.  The concurrency review must confirm
it.

### 7.3 The new state of a node

The publish point is the slot where the commit links the moved or
fresh nodes.  The publish parent is the node which owns that slot.
The state of a moved or fresh node depends on its new
start depth n, and on the new state of its parent.  So it is decided
top-down, from the stable node above the publish point.  The counts
are then computed bottom-up.

Static form (uncounted depth L, no dynamic mode):

- n below L: uncounted and pinned, heat zero.
- n at L or more: counted, with its exact count.

Dynamic form, with L (L is 0 without an uncounted depth):

- n below L: uncounted and pinned, heat zero.  A counted node is
  demoted, and needs no count.  Its parent is at a smaller depth, so
  it is uncounted and pinned too.
- n at L or more, new parent counted: counted, with its exact count.
  So every uncounted node below it is made counted too.
- n at L or more, new parent uncounted or no parent: the node keeps
  its state.  An uncounted node stays uncounted and keeps its heat.  A
  pinned node stays uncounted, and loses its pin.  A counted node stays
  counted.

A fresh node in the last case follows these rules, in order:

1. It takes the place of an existing uncounted node: it keeps that
   node's state and heat.  A copy, a split piece which starts where
   the run started, and a merged node which replaces a destination
   node take such a place.
2. One of its children was uncounted before the op, or is a fresh node
   which these rules make uncounted: it is uncounted.  It takes the
   highest heat among those children.
3. Otherwise it is counted.

Under an uncounted parent, these are the two cases of section 5.5.
Under a counted parent, either case would build an uncounted fresh
node below a counted one, and break the top rule.  There the fresh
node is counted, as any node is.  So the bulk builders do not apply
section 5.5.  The walk of section 7.4 sets the states instead.

### 7.4 How the new state is written

1. The exact count.  After the last seam before the commit, the op
   computes the moved count with `ft_rank_count_at`.  That count feeds
   the fold, as today.  `ft_rank_count_at` is in
   `ft-mutation-helpers.h`, beside `ft_rank_children_sum`.
   `ft_node_key_count` calls it when the stored state is on.
2. The fold changes in one point only: it samples no heat for a bulk
   op (section 7.6).  The bulk op demotes no ancestor of the
   destination.  It could not, for two reasons.  A static group may
   have uncounted nodes only below L.  The dynamic form would lose the
   exact counts above the publish point.
3. The bulk builders set no rank state.  A fresh node keeps the word
   its builder leaves.
4. A walk sets the states, after the last seam before its writes
   take effect (item 6).  A writer admitted at a seam can still change
   a state.  A FINE writer can demote a node there.  A COARSE writer
   can promote one.  In the destination, the walk starts at the
   publish point.  The content
   which leaves the live trie gets a walk of its own, from the root of
   the trie which receives it (section 7.5).  So graft_swap runs two
   walks.  The state of the stable node above a walk's start is final.
   So the walk knows the final state of each node's parent.  On the way
   down, it decides the state of each fresh and moved node by section
   7.3.  A fresh node under an uncounted parent needs the states of its
   children before the op, so the walk looks below it first.  On the
   way up, it computes the count of each node which ends counted.
   The walk stores the final count of each fresh node.  A count fold
   of the same txn which later adds its delta to one of these nodes
   would count that delta twice.  So each fold of the txn takes one of
   two orders:

   - (a) the fold runs before the walk;
   - (b) the fold starts above every node of the walk.

   The ops take them as follows:

   - detach: (a).  Its walk runs after its commit and its seam.  The
     empty-destination arm of merge_at is a detach (section 7.5).
   - graft, graft_swap, merge and the other arms of merge_at: (b).
     They run the walk first.  Their fold starts at the publish parent,
     the node which owns the publish point.  merge_at removes its
     source content in commits of the source trie, which holds no node
     of the walk.
   - rekey_graft and rekey_merge: both.  A rekey moves a subtree within
     one trie, in one commit.  The fold of its source removal can reach
     the fresh node which the commit links at the publish point
     (`pending_pub_slot` in `struct ft_flip_txn`).  So that fold runs
     before the walk: (a).  The publish fold starts at the publish
     parent: (b).  It runs after the walk when the op splits a node or
     merges at the destination.  When the op attaches without a split
     (`ft_store_at_graft_point`), it runs before the walk
     (`glue.deferred_count_base`).

   One rekey case differs.  The source removal can leave the publish
   parent with one child.  Its collapse then builds a fresh run in
   place of the publish parent, and of the compressed node above it if
   there is one.  The value which the commit publishes is then a
   skip-compressed slot value over that run (section 7.6).  So the walk
   starts at the run, at the run's start depth.  The node above the run
   is the walk's parent.  A publish fold which runs after the walk
   skips the run, whose count the walk stored (`rank_restate_top` in
   `struct ft_flip_txn`).  It charges the nodes above the run.

   A fold of the source removal may already have added its delta to a
   fresh node of the walk.  The walk overwrites that count with the
   exact one.  It reads child slots and words through the txn, since
   the removal has already recorded its edits of nodes the walk can
   reach.  A rekey has no seam.  It reserves the walk's records just
   before the walk, after the bulk gate, while a failure is still
   clean.

   In debug builds, `ft_rank_restate_baked` checks the order for every
   op.  The txn keeps every fresh node whose count the walk stored, in
   a set which grows as needed.  Each later fold asserts that it adds
   no delta to one of them.
5. The walk does not descend below a node in two cases:
   - an existing node whose start depth and state do not change;
   - a node which is counted before and after the op.  Every node
     below it is counted, stays counted, and keeps its count.
6. The walk writes each word in one of three ways:
   - a fresh node, still unpublished: a plain store;
   - an existing node which is in the destination after the commit: a
     record in that commit.  The record is tagged
     `FT_NR_KEYS_PROXY_TAG`, as the count folds are;
   - an existing node which leaves the live trie: a plain store after
     the next seam.  The seam waits for a grace period, so no reader of
     the live trie can reach the node then.  The detached content and
     graft_swap's displaced content are such nodes.  The op already
     stores `detached_count` and `old_count` that way.
7. Some copies replace a node at the same place, outside the walk.
   Such a copy keeps the node's state (`ft_rank_copy_state`).  A point
   op's copy does the same.
   The rekey's copies above the walk's top, and the recompaction of the
   node which owns the publish slot, are such copies.

What follows:

- The state words flip with the structure.  A reader never sees a
  moved node in its old state at its new place.  A point writer
  admitted at a seam finds the top rule true.
- The re-state adds nothing to a failed op.  A record on a source node
  takes effect only at the commit.  So a failed cross-trie op leaves
  the source unchanged, and a failed rekey leaves its trie unchanged.
- No count is carried across a seam on a node point writers can reach.
- A second record on one slot merges onto the first (`ft_txn_record`).
  It must pass the first record's new value as its old one, with the
  same tag.  So the walk reads each word through the txn, as the fold
  does.  A re-state record and a count fold on the same node then do
  not conflict.

The records have no cap.  `urcu_txn_sw_record` grows the record array
on demand.  On out of memory it fails before the commit.  The failure
is sticky: the commit reports it.  The op then returns
`CDS_FT_STATUS_MEMORY_ERROR` with both tries unchanged.

One constraint comes with it.  Several bulk ops reserve their txn up
front (`ft_flip_txn_create_bounded`), at a point where a failure is
still clean.  Their records after that point must not allocate.  For
example, the merge reserves its txn before it unlinks the source.  The
unlink is its last step which can fail.  Every record after it must
not allocate.  So these ops count the nodes they will re-state, and add
that number to the reservation.  The count must come after the last
seam before the commit: a demotion at a seam can grow the region.

One reserved txn spans a seam: graft_swap's `extract_txn`, on the swap
trie.  It is reserved before the seam and commits after it.  It
carries no re-state record: the displaced content gets plain stores.

### 7.5 Per op

The moved subtrees, and where their new state is set:

| op | moved subtree | start depth | its new state is set |
|----|---------------|-------------|----------------------|
| graft | the source's content | 0 to k | by records in the attach commit |
| graft_swap | the swap trie's content | 0 to k | by records in the dst commit |
| graft_swap | dst's old content | k to 0 | by plain stores, after the seam |
| detach | the content at k | k to 0 | by plain stores, after the seam |
| merge | the source-only subtrees | unchanged | by records in the merge commit |
| merge_at | the source-only subtrees | s to d | by records in the merge commit |
| rekey_graft, rekey_merge | the subtree at s | s to d | by records in the rekey commit |

k is the length of the op's key.  s and d are the source and
destination key lengths.  A root-level graft, graft_swap or detach
(k = 0) moves a root to depth 0: nothing changes depth.

merge_at has four arms in `ft_merge_at_inner`:

- the union (`ft_merge_spine_copy`), which builds merged nodes;
- a whole source (s = 0): a graft (`ft_graft_keylen`);
- an empty destination root: a detach, then a root swap
  (`ft_detach_keylen`);
- a destination with no key at d: the source subtree is grafted there
  (`ft_merge_graft_subpos_inplace`).

The last three take the graft and detach rules.

The rules per op:

- graft (`ft_graft_keylen`).  The count read is `src_count`.  The
  attach commit can still fail and restore the source root.  The
  records then never take effect.  merge_at and graft_swap reach the
  graft through `ft_graft_keylen` too.  The source keeps a fresh root.
  The walk does not reach it.  So the op gives it the state of a new
  root, as `cds_ft_create` does (`ft_rank_build_state` at depth 0).
  It is the one fresh node of a bulk builder which sets its own state.
- graft_swap.  The delta is the swap trie's count minus the displaced
  count.  Both counts are exact sums, read before the commit.  The
  displaced content is re-stated from the swap trie's root, after the
  seam of `cds_ft_graft_swap`.
- detach (`ft_detach_keylen`).  The count read is `detached_count`.
  The subtree moves to a shallower depth.  The nodes which land below
  L are demoted and pinned, in both forms.  In the dynamic form with L
  = 0, the new root keeps its state: it has no parent.  The plain
  stores run after the last seam, from the result trie's root.  A root
  detach leaves a fresh root in the source, built at depth 0.
- merge and merge_at, the union arm.  `ft_merge_child_count` and the
  merged count need the exact sums.  A merged node is fresh: the walk
  sets its state.  cds_ft_merge does not change depths.  So in a
  static group, the walk sets only the states of the merged nodes.
- rekey_graft and rekey_merge (`ft_rekey_one_decide`).  The moved
  subtree is live in the same trie.  The walk takes these nodes as
  fresh:
  - the nodes built at the destination, and for rekey_merge the
    merged nodes of the source side;
  - the copy of the moved top (`ft_rekey_cow_stop`), which keeps its
    state;
  - the copies which the source removal builds when it recompacts or
    collapses a node.

  The walk visits only those it reaches from its top.  The others keep
  the state of the node they replace (section 7.4, item 7).
- The depth given to `ft_rank_build_state`.  `ft_build_branch` passes
  the index into its key as the depth.  Two bulk callers pass a local
  buffer which starts at index 0, so the depth is wrong:
  - the rekey's survivor run (`ft-rekey.h`, a one-byte buffer);
  - the old suffix of `ft_split_compressed_graft_build`
    (`ft-graft.h`).

  With the walk, the bulk paths skip `ft_rank_build_state`.
  `ft_build_branch` is on a bulk path exactly when it gets a glue: the
  insert calls it without one.  So these two depths set no state, and
  need no fix.  In a rekey whose source lies below the split, the old
  suffix replaces the child of the split run.  That child held the
  moved keys.  So the old suffix keeps the child's state
  (`ft_rank_copy_state`).  Its count is the child's exact count minus
  the moved keys.  The rekey's survivor run is on the source path, and
  the walk does not reach it.  It replaces the resting node: the
  collapse retires that node and lays the run in its place.  So it
  keeps that node's state (`ft_rank_copy_state`), as the copies of
  item 7 of section 7.4 do.  The run can be an ancestor of the
  destination's publish point.  Its state is then final before the
  walk starts.

### 7.6 Edge cases

- A compressed node has one start depth, so a run which crosses L is
  uncounted.  A split at the boundary builds each piece with its own
  start depth.
- A skip-compressed slot names the run's child.  The moved root is
  resolved (`ft_resolve_skip_compressed`) before its word is read.  The
  re-state walk reads the children with `ft_rs_next_child`.  A reader
  finds the run of a skip slot through the back-pointer of its child.
  For a run which the op built, that back-pointer names the old parent
  until the commit.  So the walk finds such a run among the fresh
  nodes, by its child.  It decodes any other skip slot as a reader
  does.  A slot that does not re-anchor cannot occur in the window, and
  is a bug there.
- The fold stops at an uncounted ancestor of the publish point, as a
  point writer's climb does.  It does not sample that node's heat.  A
  bulk op samples no heat, for two reasons.  Bulk ops are rare, so
  their stops say little about how often a node is written.  And no
  promotion candidate is then queued inside a bulk window.  The count
  walk which the bulk ops share with the point writers skips
  `ft_rank_heat_sample` for them.
- The heat and its epoch live in the node's metadata, and move with
  it.  The epoch comes from `CLOCK_MONOTONIC_COARSE`, so it means the
  same thing in any trie.

### 7.7 Verify and cost

`cds_ft_verify` needs no new check.  `ft_verify_rank_state` already
checks three rules:

- the top rule;
- a node is pinned exactly when its start depth is below L;
- in the static form, a node is uncounted exactly when its start depth
  is below L.

`cds_ft_verify` also checks the stored count of every counted node.
`test_rank_bulk_graft`, `test_rank_bulk_graft_swap`,
`test_rank_bulk_detach`, `test_rank_bulk_merge` and
`test_rank_bulk_rekey` verify the tries after each op.  They cover a
move across L in each direction, and the dynamic form.

The cost is accepted.  The API comments of the seven ops state it:

- The re-state visits the moved uncounted region.  A move to a
  shallower depth also visits the counted nodes which land below L.
  Today a graft does work in the key length.  With the re-state, it
  does work in the size of that region.
- It all runs in the bulk window, so the destination's point writers
  wait for it.  There is no size limit: no op refuses a large region.
- Each recorded node costs one record and one parked proxy.  The
  parked record array is held until a grace period, as for any
  commit.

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
5. Done for the point ops: the audit of the builder sites (section
   5.5).  The bulk builders set no rank state.  One walk sets it
   (section 7.4).
6. The cap on uncounted nodes.
7. 32-bit builds: the UNCOUNTED flag leaves 2^30 keys per node.
8. Which consumer needs order queries beside FINE writers?  A consumer that
   needs only the total could keep rank stats off and maintain a per-CPU
   total, exact when no writer runs.
9. Done: the bulk ops' decisions (section 7).
   - A dynamic group keeps a moved uncounted node uncounted below an
     uncounted parent.  There, a fresh node which takes the place of an
     uncounted node keeps its state.  Another fresh node is uncounted
     when one of its children ends uncounted, with the highest heat
     among them.
   - The re-state cost is accepted.  The API comments of the seven
     bulk ops state it.
   - The new states are recorded in the op's commit.  The content
     which leaves the live trie gets plain stores after the last seam.
     A top-down walk sets them.
   - A bulk op samples no heat.
