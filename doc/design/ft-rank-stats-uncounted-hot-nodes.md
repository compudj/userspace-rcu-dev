# Rank stats with concurrent writers: uncounted hot nodes

Status, 2026-12-03.  These parts of this note are implemented:

- The lock rule of section 3.  A FINE group no longer turns COARSE when
  it enables rank stats.
- The static form, a fixed uncounted depth
  (`cds_ft_group_attr_set_rank_uncounted_depth`, section 4.1).
- The dynamic form (`cds_ft_group_attr_set_rank_dynamic`, sections 4.2
  to 5.5).  Writers demote hot nodes and promote cold ones.
- The recount: `cds_ft_rank_stats_recount` and its steps (section 5.3).
- The seven bulk ops on groups with uncounted nodes (section 7).
- The optional split counter at the root
  (`cds_ft_group_attr_set_rank_root_split`, section 9.1).
- Optional reader participation in the promotion
  (`cds_ft_group_attr_set_rank_reader_promote`, section 5.6): a rank
  query may promote one cold node inline, when the lane is free.

These parts are a design only:

- The cap on the number of uncounted nodes (section 4.2).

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
- Readers store nothing, by default.  A FINE group may opt in to let
  its rank queries promote a cold node inline, when the lane is free
  (section 5.6).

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

### 5.6 Reader participation in promotion (opt-in)

Status, 2026-12-03: implemented.  The maintainer decided every point
(section 5.6.2).  File and line references are at c8fbc0b8, before
the code of this section.

#### 5.6.1 The problem

Section 6 measured the dynamic form at rest, after its writers ran.
The run left 90 to 320 nodes uncounted.  A `cds_ft_count_keys` took
17 to 54 us, against 23 to 27 ns after `cds_ft_rank_stats_recount`.

Besides the recount, which the application must call, only writers
promote.  A writer promotes a node only from a sampled stop at it
(section 5.4).  Two kinds of nodes then stay uncounted:

- A node which was still warm, at a heat of T or more, when its writes
  stopped.  Its heat falls below T within about 100 ms.  Six epochs of
  2^24 ns halve a saturated heat of 255 to 3, below T = 4
  (`ft-mutation-helpers.h:21300`, and section 11, item 2).  But no
  writer stops at it any more, so no writer promotes it.  Readers pay
  its sum until a recount runs.  Section 6 measured this case.  It also
  happens beside steady writers, when the writes move to another part
  of the trie.
- A node which stays warm.  Its writers keep it uncounted, by design.

Readers sum the first kind anyway.  The sum finds the node at no extra
cost.  This section lets a reader promote it, when the group opts in.
A reader also promotes a node of the second kind once its heat falls
below 2T, when its writes slow down (decision 8).  Above 2T, the second
kind stays the price of the writers' speed.

#### 5.6.2 Decisions (maintainer, 2026-12-03, final)

Each decision has its reasons in the section it names.

1. Opt-in, with a group attribute:
   `cds_ft_group_attr_set_rank_reader_promote`.  By default, readers
   store nothing.  Group create refuses the attribute without the
   dynamic mode, or without `CDS_FT_WRITER_LOCK_FINE` (section 5.6.4).
2. Inline.  A rank query makes at most one attempt per call.  It makes
   it at the end of the call, still in the caller's read section.  It
   runs the writers' locked promotion, with a deadline of 20 us
   (section 5.6.5).
3. The reader takes the lane only with a new public
   `cds_fair_mutex_trylock`, in `include/urcu/fair-mutex.h`.  It gets a
   litmus test and a unit test (sections 5.6.6 and 5.6.12).
4. No worker thread, no PENDING bit, no requests, no fork rule, no
   destroy flush (section 5.6.3).
5. The costs of section 5.6.11 are accepted.
6. The comment of `cds_ft_group_attr_set_rank_dynamic` states that the
   dynamic mode demotes nothing with COARSE or EXTERNAL_SYNC writers
   (section 5.6.4).  No behaviour changes.
7. The reader enters no writer scope (section 5.6.6).
8. The reader's heat threshold is 2T (`FT_RANK_READER_PROMOTE_T`),
   twice the writers' T.  Only the reader's candidate test uses it.
   The writers' follow-on, the demotion and the recount keep T.  So a
   reader also promotes a node whose writes slowed down but did not
   stop, and writers may demote it again.  Test 13 measured T, 2T, 4T
   and 8T beside steady writers (section 5.6.12).  2T is the cautious
   step.  It is the smallest step above T, and it gets most of the
   read gain: the count_keys median was 13% to 49% faster than at T.
   It has the fewest re-demotions: 4T had 0.9 to 5.3 times more.  The
   writers' throughput at T, 2T and 4T was within noise: -1.8%, -1.5%
   and -2.2% against no reader promotion, in the worst case.  Only 8T
   stands out, at -4.3%.  4T stays an option for later measurements.
9. One attempt per call.  320 uncounted nodes then take at least 320
   calls.  Test 13 measured batches of up to 16 attempts (section
   5.6.12).  At rest, a batch cleared the nodes a few ms sooner.
   Beside writers, it read no faster, and its longest promoting call
   grew from about 0.46 ms to about 1 ms.  The few ms saved at rest do
   not pay for that longer stall.
10. No per-thread opt-out.  A thread-local switch would change no
    signature.  It can be added when a user needs some readers kept
    read-only, for example real-time readers.
11. A reader updates the statistics of the promotion in debug builds
    only: the lane episodes, the promotions and the give-ups.  These
    are shared counters.  The maintainer's rule is that a reader
    stores only what its promotion needs, so a reader makes no store
    to a shared counter in a release build.  In release builds, a
    reader stores only these (`FT_RANK_RD_STATS`, section 5.6.8,
    item 5):
    - the trylock and the lane (`active` and the mutex);
    - the node locks and the count store of the promotion;
    - the heat, on a give-up.
    The writers keep their statistics.  So a release build cannot
    count the readers' promotions.  The concurrent test
    (`inv_rank_reader_promote_vs_writers`) checks in its debug runs
    that the readers promoted while the writers ran.  In its release
    runs, the witnesses are a shrink of the uncounted set and the
    drain after the threads stop (section 5.6.12, test 10).  This
    loss is accepted.

The review of this section raised three design questions.  The
maintainer decided them on 2026-12-03:

- DQ1, the exclusive trie.  The contract of `cds_ft_make_exclusive` is
  tightened.  No new reader may enter the trie once the call is made,
  until a matching `cds_ft_make_shared`.  The old text said "after this
  call returns".  The grace period of the call then drains every
  reader, so no reader attempt runs beside the exclusive owner (section
  5.6.6).
- DQ2, who reads the mutex's queue.  Only the fair mutex does.
  `cds_fair_mutex_trylock` loads the tail first, and makes no store
  when the queue is not empty.  The FT loads only the lane's `active`,
  never a field of the mutex.
- DQ3, where the trylock gets its acquire ordering.  On success, the
  trylock runs the same `cmm_smp_mb()` as `cds_fair_mutex_lock`
  (`include/urcu/fair-mutex.h:575`).  The error-injection litmus test
  drops that barrier (section 5.6.12, test 11).  A false return orders
  nothing.  The compare-and-swap also has acquire order, for
  ThreadSanitizer only, which does not model `cmm_smp_mb()`.  The
  litmus tests model a release compare-and-swap.

The code review raised two more questions, decided on 2026-12-03:

- The release wait of the lane.  Its release waits for a locker which
  queued behind the reader and was preempted before its link.  That
  wait has no time bound.  Section 7.2 needs only that every wait
  ends, not a time bound: the locker waits for nothing before its
  link, so no wait cycle forms.  This holds for the writers' release
  too.  No design change (sections 5.6.5, 5.6.8 and 7.2).
- The bulk legs of the concurrent test (`inv_rank_bulk_vs_writers`)
  with `FT_INV_RANK_READER_PROMOTE` set do not require a cross-depth
  rekey re-state record on d2.  Kept: the default runs, which leave
  the option off, keep that check.  The cause is reasoned, not
  traced: the first gate had no such record on d2 in both runs with
  the option, and the readers promote the nodes which those walks
  would change.

The decisions of 2026-11-30 and 12-01 still hold.  There is no
per-node read counter, so reads do not bounce cache lines.  Reader
stores are bounded by the promotions, never by the reads.  A sum taken
in a read section beside writers is not exact, so no reader stores it
as a count.

#### 5.6.3 Rejected options

- A worker thread, on the model of the rculfhash resize worker.  The
  reader would mark the node and queue a request.  That needed:
  - a PENDING mark;
  - requests which name the node by its path, and a second descent;
  - an expiry for marks left on nodes which a bulk op moved, or whose
    path changed;
  - fork handling, and a flush at destroy.
  That is too much machinery on behalf of a reader.
- `call_rcu`.  A request would wait a grace period for nothing.  A
  promotion may wait on node locks, and it would block every reclaim
  callback queued behind it.
- Mark only, and let a writer finish.  The cold nodes of section 5.6.1
  have no writer.  That is why they stay uncounted.
- Mark, then a later reader finishes (commit b8612dc2).  That design
  waited for a grace period between the mark and the finish.  The lane
  design needs no grace period, so it needs no second step.
- A new call which promotes only the nodes that this thread's reads
  noted.  The application would run it outside its read section.  The
  recount already exists for the whole trie.  The new call would only
  save the walk.  But it is one more call to make at the right time.
  A caller which never makes it gains nothing.

#### 5.6.4 FINE writers only

Group create refuses the attribute unless the group uses FINE writers
(`CDS_FT_WRITER_LOCK_FINE`) and the dynamic mode.  Two reasons:

a. With COARSE or EXTERNAL_SYNC, no node lock is taken.  So no take is
   refused, no node is demoted, and no node is a candidate.
b. With EXTERNAL_SYNC, the reader would also write beside the
   application's writers, without the application's lock.  The FT
   cannot take that lock.

Reason a, checked in the code at c8fbc0b8:

- Group create accepts the dynamic mode with any writer sync
  (`_cds_ft_group_create`, `ft-lifecycle.h:630`).  No check refuses
  it.
- A COARSE or external-sync trie has `lock_fine` false
  (`ft-lifecycle.h:1156`).  Its txns have `trie_wide_excl` set, since
  `ft_txn_content_sw_ok` returns true when `lock_fine` is false
  (`ft-mutation-helpers.h:4350` and `:4499`).
- The count walk owns each counted node through
  `ft_rank_own_counted` (`:21920`).  It returns at once when the txn
  excludes every writer (`ft_flip_txn_excludes_all`).  It takes no
  node lock, so no take is refused, and `ft_rank_note_refusal` never
  runs.
- `ft_flip_txn_lock_or_guard_parent_ex` takes a node lock only when
  `lock_fine` is set (`:17167`).  So the txn registers no node lock.
- `ft_rank_demote_due` (`:21190`) demotes only a node which the txn
  owns (`ft_flip_txn_owns`, `:8024`).  That checks the txn's lock
  registry (`ft_flip_txn_holds`, `:7972`).  The registry is empty, so
  it returns false, even with the force hook
  (`_cds_ft_debug_rank_force_demote`).
- A fresh node starts uncounted only from an uncounted source or child,
  or at a start depth below L (`ft_rank_build_state`,
  `ft-helpers.h:4011`).  With no demotion, these are pinned nodes.
- A pinned node gains no heat, and `ft_rank_promote` refuses it
  (`ft-mutation-helpers.h:21813`).
- A group's tries share their writer sync, so a bulk op cannot bring a
  demoted node from a FINE trie.

So without FINE writers, the dynamic mode keeps only the pinned nodes
uncounted.  It acts as the static form, plus the cost of the stop
checks.  The comment of `cds_ft_group_attr_set_rank_dynamic` does not
say so today.  Decision 6 adds it (sections 5.6.9 and 5.6.10).

An exclusive trie.  The reader makes no attempt there.  An exclusive
trie takes no node lock, so the reader's locks would exclude nothing.
The FT does not know how the application orders the threads which use
an exclusive trie.  Several of them may read it at once, for example
under the read side of an application lock.  A store by one of them
would then race with the others.  The owner can call
`cds_ft_rank_stats_recount` instead.

#### 5.6.5 Design

The reader notes a candidate during the sum (step 1).  At the end of
the rank query call, it makes one attempt (steps 2 to 5).  It is still
in the caller's read section throughout.

1. Noting a candidate, during the sum.  `ft_rank_count_at` sums an
   uncounted node (`ft-mutation-helpers.h:21550`).  A reader form of
   it notes the first node N which meets all of these:
   - N's word is UNCOUNTED and not pinned;
   - every child of N was counted in this sum (N has height 0);
   - N's heat, decayed to now, is below `FT_RANK_READER_PROMOTE_T`
     (2T, decision 8).
   The heat check runs only for a node which meets the first two.  It
   reads the coarse clock once per call, and N's heat and heat epoch
   with two relaxed loads.  The noted node is a pointer, valid in the
   read section.  It is a hint: nothing relies on it being right.

2. Where the reader form runs.  Only the public rank queries use it,
   through `ft_rank_node_count` (`ft-ordered-query.h:37`).  Every rank
   query calls it for an uncounted node.  The bulk ops, the builders
   and the recount keep the plain `ft_rank_count_at`.

3. The skips.  At the end of the query call, the query has its result.
   The reader skips the attempt, and stores nothing, when:
   - no candidate was noted;
   - the trie is exclusive;
   - the thread is already inside an FT op.  A rank query called from
     inside a writer, such as a verify, makes no attempt.  The thread
     is inside an FT op when it:
     - is in a writer scope (`ft_wscope_depth`);
     - holds the FT-wide lock (`ft_wlock_held`);
     - is in the lane (`ft_op_lane_depth`);
     - holds list locks (`ft_list_locked_txns`);
   - the bulk gate is raised (`ft_bulk_active(ft)`).  The reader
     samples it inside the read section, as a point writer does
     (section 5.6.6);
   - N's word, loaded again, is counted or pinned;
   - N is retired.

4. The lane, with one CAS.  The reader builds a fresh op
   (`ft_txn_op_init`), as `ft_rank_promote` does.  It loads the lane's
   `active` (`struct ft_lane`, `fractal-trie-internal.h:182`).  A
   non-zero `active` means that a writer earned the lane and retries.
   The reader leaves the lane to that writer.  When `active` is 0, the
   reader calls `cds_fair_mutex_trylock`.  The try loads the queue's
   tail.  It makes no store when the queue is not empty.  Otherwise it
   makes one CAS on the tail, from the empty queue to the reader's
   node.  If the try fails, the reader gives up, and stores nothing
   more.  It never queues on the lane.  After a successful try, it
   loads `active` again.  The first load may be stale.  Between two
   attempts, a writer whose episode runs releases the mutex but keeps
   `active` raised.  It raised `active` before that unlock, and the
   unlock emptied the queue with a full barrier.  The try read the
   empty tail, then ran its own barrier.  So the second load sees the
   raise, and the reader leaves the lane at once.
   Then, in the lane:
   - Load N's word again.  If it is counted, a peer promoted it
     meanwhile.  Leave the lane without raising `active`.
   - Otherwise raise `active` (`ft_op_lane_publish`), as
     `ft_rank_lane_enter` does (`ft-mutation-helpers.h:21741`).  Run
     `ft_rank_promote_locked(ft, N, deadline)` (`:21675`).  The
     deadline is `ft_rank_ns() + FT_RANK_READER_PROMOTE_NS` (20 us).
     Leave the lane with `ft_rank_lane_exit` (`:21771`).  That lowers
     `active` and counts the episode.

5. The outcome.  `ft_rank_promote_locked` returns one of these:
   - DONE: it stored N's count;
   - NONE: under N's lock, N was counted or pinned, or a child was
     uncounted;
   - REFUSED: a take of N or of a child was still refused at the
     deadline, or found the node retired;
   - MISS: a slot of N did not resolve to a child: a skip slot which
     did not re-anchor, or re-anchored shallower
     (`ft_rank_next_slot`).

   On REFUSED or MISS, saturate N's heat (`ft_rank_heat_saturate`,
   `ft-helpers.h:3981`).  In debug builds only, count a give-up, as
   `ft_rank_promote` does (`ft-mutation-helpers.h:21830`, decision
   11).  Readers then skip N for about 84 ms: five epochs halve a
   saturated heat of 255 to 7, below 2T = 8.  On DONE
   or NONE, store nothing more.

Bounded waits.  The reader holds no lock when it starts.  It takes the
lane only with the CAS.  A refused node take spins for at most
`FT_RANK_TAKE_NS` (20 us), and never past the reader's deadline
(`ft_rank_take_retry`, `:21623`).  So the reader's spins end within
about 20 us.  The attempt also takes up to 257 free locks and stores
one count.  A preempted reader holds the lane longer, as a preempted
writer's follow-on does.  The release has one wait with no time bound,
as for every lane holder.  A locker which queued behind the reader,
and was then preempted before its link, must link first.  Before its
link, that locker waits for nothing: it spins at most
`CDS_FAIR_MUTEX_SEQ_ATTEMPTS` times.  So this wait ends.  The writers
keep `FT_RANK_PROMOTE_NS` (50 us).

One attempt per call.  The uncounted region shrinks by at most one
node per reading call, from the bottom.  A parent becomes a candidate
once its children are counted.

#### 5.6.6 Why the reader needs no writer scope, and how it is ordered

No writer scope (decision 7).  The writers' follow-on runs
`ft_rank_promote` inside its outermost writer scope, at the exit
(`ft_excl_writer_scope_exit`, `fractal-trie-internal.h:6174`).
`_cds_ft_debug_rank_promote_root` opens a scope of its own
(`fractal-trie.c:1520`).  On a FINE shared trie, that scope gives two
things (`ft_writer_lock_scope_enter`, `fractal-trie-internal.h:4328`
and `:4330`):

- a read section, which keeps N allocated;
- a sample of the bulk gate, inside that section.

The reader already holds a read section: the caller's, which spans the
query call.  It samples the gate itself (step 3).  So it needs no
scope.  It must not enter one either:

- when the gate is raised, a scope takes the FT-wide lock, and that
  wait has no time bound;
- a scope's exit runs the writers' follow-on.

`ft_rank_promote_locked` itself needs no scope.  It takes the node
locks with `ft_rank_take_retry`, and its caller holds a lane episode.

The debug check of `FEATURE_FT_EXCL_VALIDATE` needs no change.  On a
FINE shared trie it counts the writers, and claims no owner
(`ft_excl_writer_enter`, `fractal-trie-internal.h:5987`).  A reader
promotion changes no key, so it is not counted as a writer.

How the gate sample orders the reader against a bulk op.  A bulk op
opens the window with `ft_bulk_gate_enter_gp`
(`fractal-trie-internal.h:5456`):

1. It stores `bulk_state` (`:5544`).
2. On a FINE shared trie, `ft_bulk_state_has_consumer` is true
   (`:5282`).  So the first opener waits for a grace period of the
   group's flavor.  A later opener finds `bulk_state` already non-zero.
   It waits for the newest grace period pending at its arrival, if any
   (`ft_bulk_gate_gp_pending`, `:5419`).
3. Only then does the bulk body take a lock or record a word.

The reader loads `bulk_state` in its read section, after the sum.  It
holds that section until the attempt ends.

- It reads non-zero: it skips.
- It reads 0: its load missed the store of the first opener.  That
  store comes before the grace period starts.  So the read section
  began before the grace period started.  By the RCU guarantee, the
  section then ends before the grace period ends.  The attempt is in
  the section, so it ends before step 3.

This is the argument of the point writers' sample ("the sample races
nothing", `fractal-trie-internal.h:4353`).  The reader's section must
be of the group's flavor.  Every rank query already requires that.
Under QSBR, the reader stays online during the attempt: the CAS does
not park, so the reader never goes offline in the lane.

An exclusive trie.  `cds_ft_make_exclusive` waits for a grace period,
then sets `exclusive` (`ft-lifecycle.h:518`).  Its caller promises
that no reader enters the trie once the call is made (DQ1).  The grace
period drains the readers which entered before.  So no attempt runs
beside the exclusive owner.

The one CAS.  The lane's lock is a `cds_fair_mutex`.  Its empty-queue
arm (`include/urcu/fair-mutex.h:523`) takes the lock after an exchange
on the tail.  A CAS from the empty tail to the reader's node, then the
same arm, is a try of the lock.  The reader cannot build it from the
public calls.  It would load the lane, then take the blocking lock.  A
writer can queue between the load and the lock.  The reader would then
wait with no bound.  So the try is a new public call of `fair-mutex.h`,
`cds_fair_mutex_trylock` (section 5.6.10).

#### 5.6.7 Interactions

- The writers' follow-on.  Both run `ft_rank_promote_locked` in a lane
  episode.  The lane serializes them.  The second finds N counted
  under N's lock, and changes no count.  A reader which finds the lane
  held by a follow-on gives up.
- Demotion.  A demotion of a child C holds C, and reads N's state.  The
  promotion takes C, or finds C uncounted and gives up (section 5.3).
  This does not depend on who promotes.  A reader never demotes.
- The recount.  A recount step holds the lane for its episode.  The
  reader's try then fails, and it gives up.
- The bulk ops.  No reader attempt overlaps a bulk window (section
  5.6.6).  So the re-state walk of section 7.4 never meets a reader
  store.  A rank query with rank stats can take the FT-wide
  lock during a move (`ft_rank_pair_lock`, `ft-ordered-query.h`).  It
  releases it before `ft_rank_rd_end`, where the attempt runs.  The
  attempt lengthens the gate's grace period by the reader's spins, at
  most the reader's deadline, plus its takes and stores (section
  5.6.5).
- Compaction.  A relocation holds N's lock and leaves the old N
  retired.  The reader's take of a retired N is refused by its
  tombstone, and the promotion gives up.  A compaction step may hold
  the lane.  The reader's try then fails.  A compaction step may also
  hold the FT-wide lock and wait for the lane.  The reader's hold of
  the lane is bounded, so that wait ends.
- The lane's rule.  No thread takes the FT-wide lock while it holds
  the lane (`fractal-trie-internal.h:4103`).  The reader never takes
  the FT-wide lock.  It never waits for a grace period in the lane
  either: `ft_writer_lock_gp_wait` asserts `!ft_op_in_lane()`.  So no
  cycle forms.
- Pinned nodes and the root split.  A pinned node is never a
  candidate.  The root of a root split trie is pinned.
  `cds_ft_count_keys` then reads the shards and sums no node, so it
  notes nothing.  A trie whose uncounted nodes are all pinned pays
  nothing more: the word which the sum loads already says pinned.
- Fresh nodes (section 5.5).  The option adds no state to a node, so
  no builder changes.

#### 5.6.8 Exact at rest: proof sketch

1. The reader never stores its sum as a count.  The stored count is
   the sum which `ft_rank_promote_locked` takes under N's lock and
   every child's lock.
2. The argument of section 5.3 covers every writer, and does not
   depend on the promoter.  It needs three facts about the promoter:
   - it takes N's lock and each child's lock: the reader runs
     `ft_rank_promote_locked` unchanged;
   - N stays allocated during the promotion: the caller's read section
     spans the attempt, and a retired N refuses the take;
   - it runs outside a bulk window: section 5.6.6.
3. The top rule holds.  The promotion checks, under the locks, that
   every child is counted.  It checks the pinned bit under N's lock.
4. No deadlock.  The reader waits for a node lock only until its
   deadline.  At its release, it may wait for a locker which queued
   behind it to link.  That locker links without waiting for the
   reader (section 5.6.5).  So every wait of the reader ends.  The
   reader cannot be part of a wait cycle.  Its read section grows by
   its spins, and by its takes, its stores and its release.  A
   writer's follow-on grows its section the same way.  The grace
   period argument of section 7.2 needs only that every wait ends.
5. Bounded stores.  A reader stores only when all of these hold:
   - N is uncounted and unpinned;
   - its children were counted;
   - its heat is below 2T;
   - no bulk op is active;
   - the lane's `active` was 0 before and after the reader's try, and
     the try took the lane.
   A DONE makes N counted, so the first condition fails for later
   readers.  A give-up saturates the heat, so the third condition
   fails for about 84 ms.  A reader which loses a race finds the
   lane busy, or N counted.  It then stores nothing more than its CAS
   and its release.  So the stores are per promotion, not per read.
   Outside debug builds, it updates no statistic (decision 11).

The herd7 tests of `doc/litmus/FT-rankpro-locks*.litmus` stay as they
are: the promotion's orderings do not change.
`cds_fair_mutex_trylock` is new.  It gets its own litmus test against
lock and unlock (section 5.6.12, test 11).

#### 5.6.9 API draft

```c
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
```

No other new call.  The comments of the six rank queries gain these
sentences:

```c
 * With cds_ft_group_attr_set_rank_reader_promote, this call may take
 * locks and write to the trie before it returns.  See that function.
```

The comment of `cds_ft_group_attr_set_rank_dynamic` gains a paragraph
(decision 6):

```c
 * Only FINE writers (CDS_FT_WRITER_LOCK_FINE) make nodes uncounted at
 * run time.  With CDS_FT_WRITER_LOCK_COARSE or
 * CDS_FT_WRITER_EXTERNAL_SYNC, writers take no node lock, so no lock is
 * ever refused.  The uncounted nodes are then only those at a start
 * depth below the uncounted depth, and the root when the root split
 * counter is on.  Writers still check each uncounted node they stop
 * at, which costs a little.
```

New test hooks, not public:

- `_cds_ft_debug_rank_reader_counts`: attempts, and their outcomes
  (DONE, REFUSED, MISS, NONE), and the skips (exclusive, nested, bulk
  gate, counted on the first re-check, lane active, try failed,
  counted on the re-check in the lane).  Debug builds only.
- `_cds_ft_debug_rank_lane_hold`: hold the lane of a trie from a test
  thread, so that a reader's try fails.  It can also raise `active`.
- `_cds_ft_debug_rank_reader_miss`: make the next @n reader attempts
  which hold the lane end as MISS, without the promotion.  Test 6 uses
  it.  A MISS needs a skip slot which does not re-anchor, which a test
  cannot place between the sum and the attempt.
- `_cds_ft_debug_rank_reader_lane_max`: the longest lane episode of a
  reader promotion, in ns.  Test 7 uses it.  `_cds_ft_debug_rank_lane`
  gives the longest episode of the process, writers' follow-ons
  included.

`_cds_ft_debug_rank_promote_off` stops the writers' follow-on only.
The reader path ignores it.  So test 10 can run with reader promotions
alone.

#### 5.6.10 What changes, per site (at c8fbc0b8)

- `include/urcu/fair-mutex.h:513`: add `cds_fair_mutex_trylock`
  after `cds_fair_mutex_lock`.  It loads the tail, and returns false
  with no store when the queue is not empty.  Otherwise it is the
  empty-queue arm of `cds_fair_mutex_lock`, behind a CAS on the tail
  instead of the exchange, and the same barrier after the grant.  Its
  API comment:

  ```c
  /*
   * cds_fair_mutex_trylock - Take the lock only if it is free.
   * @t: the lock.
   * @w: the caller's node, as for cds_fair_mutex_lock.
   *
   * Take the lock when its queue is empty, with one compare-and-swap of
   * the queue's tail.  Never wait, and never queue.  It loads the tail
   * first, and makes no store when the queue is not empty.
   *
   * Return true when the call took the lock.  The caller then holds it,
   * as after cds_fair_mutex_lock.  The caller releases it with
   * cds_fair_mutex_unlock(@t, @w).  As with cds_fair_mutex_lock, the
   * critical section of the previous holder happens before the caller's.
   *
   * Return false when the lock is held, or has waiters.  The call can
   * also fail on a free lock, when another thread queues at the same
   * time.  A false return orders nothing, and leaves @w unused.
   *
   * A successful try takes no turn from a waiter: it succeeds only on an
   * empty queue.
   */
  static inline
  bool cds_fair_mutex_trylock(struct cds_fair_mutex *t,
  		struct cds_fair_mutex_node *w);
  ```

- `doc/litmus/FM-trylock.litmus` and an error-injection variant
  (section 5.6.12, test 11).  A unit test of
  `cds_fair_mutex_trylock` beside those of the fair mutex.
- `src/fractal-trie/ft-mutation-helpers.h:3774`: next to
  `ft_op_lane_enter`, `ft_op_lane_try`.  It loads `active` and calls
  `cds_fair_mutex_trylock`.  After a successful try, it loads `active`
  again (section 5.6.5, step 4).  It raises `ft_op_lane_depth` and sets
  `op->in_lane`, as `ft_op_lane_enter` does.
- `src/fractal-trie/ft-mutation-helpers.h:21550`: a reader form of
  `ft_rank_count_at` which notes the candidate (section 5.6.5, step 1).
- `src/fractal-trie/ft-mutation-helpers.h:21797`: next to
  `ft_rank_promote`, `ft_rank_promote_reader`: steps 3 to 5 of section
  5.6.5.  A new `FT_RANK_READER_PROMOTE_NS` (20 us) beside
  `FT_RANK_PROMOTE_NS` (`:21420`).
- `src/fractal-trie/ft-mutation-helpers.h:21675`
  (`ft_rank_promote_locked`): no change, apart from a `stats` argument
  (decision 11).  `:21771` (`ft_rank_lane_exit`) takes an
  `enum ft_rank_lane_kind` in place of its `bool step`, so that a
  reader's episode has its own longest time.  `ft_rank_promote` and
  the recount step pass their kind.
- `src/fractal-trie/ft-ordered-query.h:37` (`ft_rank_node_count`):
  call the reader form.  The candidate is a local of the query
  (`struct ft_rank_rd`).  The sums are deep in the rank passes, so it is
  not passed down as an argument.  A thread-local pointer
  (`ft_rank_rd_cur`) names it while the query runs.  Only the outermost
  query of a thread sets it (`ft_rank_rd_begin`), and only with the
  option on.  `ft_rank_count_at` becomes the reader form with no
  candidate, so the sum has one implementation.  A sum of another trie
  notes nothing: the candidate keeps its trie.
- `src/fractal-trie/ft-ordered-query.h:97` (`cds_ft_count_keys_prefix`,
  at `out:`, which `cds_ft_count_keys` calls), `:686`
  (`cds_ft_lookup_nth`), `:956` (`cds_ft_lookup_nth_last`), `:1762`
  (`cds_ft_iter_skip_forward`) and `:2375`
  (`cds_ft_iter_skip_reverse`): call `ft_rank_promote_reader` before
  the return.
- `src/fractal-trie/fractal-trie-internal.h:2659` and `:2865`: a
  `rank_reader_promote` field in the group and in `struct cds_ft`,
  beside `rank_dynamic`.  The attr gets one too.
- `src/fractal-trie/fractal-trie-internal.h:5248`: the comment of
  `ft_bulk_state_has_consumer` lists the rank promotions, the writers'
  and the readers', as consumers of `bulk_state`.
- `src/fractal-trie/ft-lifecycle.h:417`: the setter, beside the
  dynamic one.  `:667`: refuse it without the dynamic mode, or without
  FINE writers.  `:720`: copy it to the group.  `:1021`: mirror it in
  the trie.
- `src/fractal-trie/fractal-trie.c:1455`: the test hooks.
- `include/urcu/fractal-trie.h:3771`: the new attr, beside the dynamic
  one.  Update the comments of the six rank queries (`:2798` for
  `cds_ft_count_keys`), and of `cds_ft_group_attr_set_rank_dynamic`
  (`:3741`, decision 6).
- `include/urcu/fractal-trie.h:4104`: the tightened contract of
  `cds_ft_make_exclusive` (DQ1).
- This note, once the code is in: the status at the top, section 5.3
  (who promotes), and section 11, item 11.

Apart from those arguments, nothing changes in the writers' paths, the
demotion, the recount, the bulk ops, compaction, the builders, or the
promotion itself.

#### 5.6.11 Costs

- A reader, option on, no candidate:
  - no uncounted node on its path: nothing more;
  - each uncounted node it sums: one more test of a bool;
  - a summed node which is pinned or has an uncounted child: nothing
    more.  The sum already loaded the words it tests;
  - a summed node of height 0 which is warm: one coarse clock read per
    call, and two relaxed loads of N's metadata.  The sum itself loads
    up to 257 words, so this is small.
  So a read with no candidate costs what it costs today, plus the
  candidate test.
- A reader whose attempt fails: the loads of the skips and of the
  lane, and at most one CAS on the lane's tail.  That CAS writes a
  line which every lane locker writes.  It happens at most once per
  call, and only when `active` was 0.  The CAS may take the lane while
  the reader then finds `active` raised or N counted.  The unlock then
  writes that line once more.
- A reader which promotes: it pays the locks inline, as a writer's
  follow-on does.  Its spins are bounded by the reader's deadline
  (20 us).  It holds the lane meanwhile.  So the writers of the trie
  which queue on the lane wait up to that deadline, and grace periods
  are delayed as long.  A group with real-time readers should keep the
  option off.
- Writers: each reader promotion is one lane episode, as a writer's
  follow-on (section 8).  The episodes are per promotion: at most one
  per node per cool-down.  At rest there is no writer to hold back.
- Churn: readers promote below 2T, writers below T (decision 8).  So
  a reader may promote a node which still gets writes, and a writer
  may demote it again.  Test 13 counted these re-demotions beside
  steady writers: 7 to 114 per 3 s run, against 1 to 20 at T.  The
  demotions were 1.15 to 1.5 times those at T.  The writers'
  throughput was within noise: -1.5% against no reader promotion in
  the worst case, and -1.8% at T.
- Memory: no per-node state.  One bool per group and per trie.  The
  candidate is one pointer per query.

#### 5.6.12 Tests for the code round

1. Default off: on a dynamic trie with cold uncounted nodes, run every
   rank query.  No reader counter moves, and no node state changes.
2. Attr refused: with COARSE, with EXTERNAL_SYNC, and without the
   dynamic mode, `cds_ft_group_create` returns
   `CDS_FT_STATUS_INVALID_ARGUMENT_ERROR`.
3. A reader promotes a cold node left by writers.  Run the DNS-like
   writers, stop them, then run `cds_ft_count_keys` in a loop with the
   option on.  The uncounted height
   (`_cds_ft_debug_rank_uncounted_height`) falls to the height of the
   pinned nodes, or to -1 when there are none.  Count the reads and the
   time it took.  `cds_ft_verify` passes, and the count matches a key
   walk.  A red control: the same run with the option off keeps nodes
   uncounted above the pinned ones.
4. Hot nodes: without an epoch advance
   (`_cds_ft_debug_rank_epoch_advance`), right after a demotion, the
   readers promote nothing.
5. Lane busy: hold the lane (`_cds_ft_debug_rank_lane_hold`).  A query
   whose sum reaches a cold node N makes no store: N's word, its heat
   and the lane's `active` are unchanged.  The lane busy counter moves.
   Release the lane: the next query promotes N.
6. REFUSED and MISS.  A writer holds the lock of a child C of N: its
   commit hook (`_cds_ft_debug_rank_set_commit_hook`) sleeps.  A query
   whose sum reaches N then gives up with REFUSED, and N's heat is
   saturated.  The next queries within the cool-down make no attempt.
   The same for MISS, with `_cds_ft_debug_rank_reader_miss`.
7. Reader deadline: in test 6, the reader's lane episode lasts at most
   `FT_RANK_READER_PROMOTE_NS` plus a margin
   (`_cds_ft_debug_rank_reader_lane_max`).
8. Bulk window: raise the gate (`_cds_ft_debug_bulk_gate_enter`).  A
   query whose sum reaches a cold node makes no attempt, and the bulk
   gate counter moves.  Lower it: the next query promotes.
9. Exclusive trie: make the trie exclusive.  No attempt.  Make it
   shared again: the next query promotes.
10. Run `test_urcu_ft_inv` on the `--enable-rcu-debug` tree.  Readers
    with the option run beside FINE writers, with demotions and epoch
    advances.  No txn self-check fires.  `cds_ft_verify` passes at
    rest after each round.  A red control: with
    `FT_RED_RANK_NO_CHILD_LOCK`, and the writers' follow-on turned off
    (`_cds_ft_debug_rank_promote_off`), the run must fail.  The reader
    promotions then are the only ones.  It fails through the lock
    class check of a writer's commit, which finds counted the node
    where its count walk stopped.  A release build of the same red
    control fails only rarely, through `cds_ft_verify`: once in six
    3 s runs, and in none of two 1 s runs.  A second red control,
    `FT_RED_RANK_READER_UNLOCKED_SUM`, makes the reader store the sum
    of its query, taken without locks.  It must fail in any build,
    through `cds_ft_verify` (a count mismatch).  After each leg, nodes
    are demoted again, and rank queries alone must promote them all
    (`rnth_rdp_drain`).  A debug build also checks that the readers
    promoted while the writers ran, where a demotion can commit (not
    at L >= 2 without in-place updates).  A release build counts no reader
    promotion (decision 11): its witnesses are a shrink of the
    uncounted set and that drain, and neither shows the readers
    promoting beside the writers.  Also beside bulk ops (graft, merge,
    detach, rekey) and compaction steps: no hang under a time bound.
11. `cds_fair_mutex_trylock`:
    - a herd7 litmus test, `doc/litmus/FM-trylock.litmus`: a holder
      stores in its critical section and unlocks; a second thread's
      try succeeds, and its critical section reads the store.  The
      code as it is: the stale read is never seen;
    - an error-injection variant, `FM-trylock+nomb.litmus`: the try
      drops the barrier after its CAS (DQ3).  herd7 then finds the
      stale read;
    - a unit test: a try on a free lock succeeds; a try on a held lock,
      or on a lock with a waiter, fails and leaves the lock as it was;
      threads which mix lock and trylock keep a shared counter exact.
12. Run tests 3, 5, 6 and 10 alone, with the test filter.  Run them on
    the build without compressed nodes, and on the build without
    skip-compressed nodes.
13. Measure on the DNS benchmark: the reads at rest after the writers
    stop, against the rows of section 6.  Then the reads beside the
    writers (section 10, item 1), with the longest `synchronize_rcu`.
    It decided the reader threshold (decision 8) and the attempts per
    call (decision 9).
14. The reader threshold at its edge.  Each case starts on a new trie,
    with an uncounted node N whose children are counted.  It sets N's
    heat (`_cds_ft_debug_rank_node_set_heat`), then checks:
    - at 2T, a query makes no attempt, and N stays uncounted;
    - at 2T - 1, a query promotes N;
    - at T, 32 inserts below N run with the writers' follow-on on.
      Two of their stops at N are sampled, so N's heat ends at T + 2:
      at T or more, and below 2T.  No writer promotes N, and a query
      then does.  This checks that the writers keep T;
    - a control of the last case: at 0, the same inserts make a writer
      promote N.
    An epoch halves the heat, so a case during which an epoch ends is
    retried.

The code round implements these tests as follows:

- In `test_urcu_ft_unit`:
  - test 1: `test_rank_reader_promote_default_off`;
  - test 2: `test_rank_reader_promote_attr`;
  - test 3: `test_rank_reader_promote_cold`, with its red control.
    Forced demotions leave the cold nodes, not the DNS-like writers.
    Each round runs `cds_ft_count_keys` and prefix counts;
  - test 4: `test_rank_reader_promote_hot`;
  - test 5: `test_rank_reader_promote_lane_busy`;
  - tests 6 and 7: `test_rank_reader_promote_giveup`;
  - tests 8 and 9: `test_rank_reader_promote_bulk_exclusive`;
  - test 14: `test_rank_reader_promote_threshold`.
- Test 10: `inv_rank_reader_promote_vs_writers` in `test_urcu_ft_inv`,
  and the bulk legs of `inv_rank_bulk_vs_writers` with
  `FT_INV_RANK_READER_PROMOTE` set to a non-zero number.
- Test 11: `tests/unit/test_fair_mutex.c` and
  `doc/litmus/FM-trylock*.litmus`.

Test 12 runs in each gate, alone (by name or by test range), on the
builds without skip-compressed nodes and without in-place updates.
No gate build turns compressed nodes off.

Test 13 ran on 2026-12-03, in two benches.  Both run the DNS churn
bench with FINE writers in the dynamic mode.  They vary:
- the writers: 8 or 16;
- the key pattern: uniform, Zipf 0.99 over keys, or Zipf 1.2 over
  domains.

Each point is the median of 3 runs of 3 s, on an idle node.  The
writers run on one NUMA node (8 cores, 16 hardware threads), with the
memory on that node.  The second bench also binds the other threads
of the bench to that node.  With 16 writers there, every hardware
thread runs a writer, and the other threads preempt writers.  One
paced reader runs count_keys and lookup_nth once per ms beside the
writers.  The writers stop after 3 s.  150 ms later, a thread calls
count_keys in a loop until no demoted node is left, at most 20000
times.  This is the clear loop.  In part of the second bench, a
thread also calls `synchronize_rcu` in a loop.

- At rest, at T, with one attempt per call (first bench).  The clear
  loop promoted one node per call, 148 to 223 nodes in 1.6 to 5.6 ms.
  count_keys then took 15 ns, against 13 to 28 us before.
- Grace periods (second bench).  Beside the writers, they were the
  same with and without reader promotion.  The median was 53 us with
  8 writers and 0.5 ms with 16.  The longest was 14 to 16 ms.  During
  the clear loop, the longest grace period was 0.13 to 0.31 ms with
  reader promotion.  Without it, the loop's full count_keys walks made
  it 0.25 to 0.34 ms.  So the reader's attempt did not lengthen the
  longest grace period.
- Beside steady writers, at T.  Against no reader promotion, the
  second bench moved the count_keys median by -19% to +5%, and the
  demoted nodes by -13% to +3%.  It measured the writers' throughput
  twice, with and without the `synchronize_rcu` thread: it moved by
  -1% to +3% in all 12 points.  The first bench saw -5% (Zipf 1.2,
  16 writers) and -4% (uniform, 8 writers), within run-to-run ranges
  which overlap.  The second bench is the one kept: it repeats the
  comparison, and it binds all its threads to the node.
- A higher reader threshold, set with the bench knob (second bench,
  one attempt per call).  The re-demotions are per 3 s run.  The last
  column is the writers' throughput against no reader promotion, in
  the worst of the six points:

  | reader threshold | count_keys median vs T | re-demotions | writers |
  |------------------|------------------------|--------------|---------|
  | T                | -                      | 1 to 20      | -1.8%   |
  | 2T               | -13% to -49%           | 7 to 114     | -1.5%   |
  | 4T               | -30% to -60%           | 31 to 147    | -2.2%   |
  | 8T               | -36% to -64%           | 63 to 169    | -4.3%   |

  Against 2T, 4T had 0.9 to 5.3 times the re-demotions.
- Several attempts per call, set with the bench knob (second bench,
  at T).  A call tries up to k nodes:

  | k  | clear loop at rest | longest call at rest | longest promoting call beside writers |
  |----|--------------------|----------------------|---------------------------------------|
  | 1  | 2.5 to 10 ms       | 65 to 272 us         | 0.20 to 0.46 ms                       |
  | 4  | 0.9 to 2.6 ms      | 61 to 126 us         | 0.24 to 1.0 ms                        |
  | 16 | 0.5 to 0.9 ms      | 92 to 141 us         | 0.22 to 0.78 ms                       |

  Beside writers, count_keys was no faster with k = 4 or 16 than with
  k = 1.  The writers' throughput did not change with k.
  At k = 1, the clear loop took 2.5 to 10 ms here, against 1.6 to
  5.6 ms in the first bench.  The second bench started it with more
  demoted nodes (154 to 271), and each call took longer.  Its
  `synchronize_rcu` thread is not the cause: its runs without that
  thread took as long.  No run shows the cause.

Decisions 8 and 9 were then made (section 5.6.2).  Limits: one host,
one key set, one paced reader.  The re-demotion count is a hint.  It
matches a node by its address, and it misses the demotion of a fresh
copy (`ft_rank_demote_survivor`).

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
the root would make `cds_ft_count_keys` cheap again (section 9.1).
Reader participation, when the group opts in, would promote these
nodes as the readers meet them (section 5.6).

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
and every wait ends.  The argument needs only that every wait ends,
not a time bound on each.  One wait has no time bound: a lane release
waits for a locker which queued behind the holder and was preempted
before its link.  That locker waits for nothing before its link, so
no wait cycle forms.  This holds for a writer's release as for a
reader's (section 5.6.5).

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
     (`ft_store_at_graft_point_prepare`, then
     `ft_store_at_graft_point_commit`), it runs before the walk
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
complement.  It is optional: a group which needs a fast
`cds_ft_count_keys` beside uncounted nodes turns it on, and others keep
the plain root.  `cds_ft_count_keys` then sums the root's shards,
whatever the uncounted nodes below it.  Only `cds_ft_lookup_nth`, the
iterator skips and the bulk ops still sum uncounted nodes.  No builder
derives a count from the root's, so the first problem above does not
arise there.  The second does not arise either: the root's shards never
move.  The third remains: beside writers the sum can go below zero, and
`cds_ft_count_keys` then returns 0.  The shards do not change
atomically with the structure.  They change just after it, so the
total is exact when no writer is in flight, and only then.  The
promotion must not assume that the root holds a count word.  Section
9.1 gives the design.

### 9.1 The root split counter

Status: implemented on the branch ft/root-split, 2026-12-02.  The
maintainer's decisions are in section 9.1.1.  File and line references
are at 42aac677, before the code of the root split.

#### 9.1.1 Decisions

The maintainer decided these points.  They are not open.

1. It is an opt-in group attribute,
   `cds_ft_group_attr_set_rank_root_split(attr, bool)`.  Its getter is
   `cds_ft_group_rank_root_split(group)`.  The names follow
   `cds_ft_group_attr_set_rank_dynamic` and `cds_ft_group_rank_dynamic`.
   It is valid only with rank stats.  When it is on, the root keeps no
   count word.  The root is never demoted and never promoted.
2. The count of the trie lives in per-CPU shards.  There is one
   counter per possible CPU, each on a cache line of its own (section
   9.1.7).  A counter is an `unsigned long`, and the sum is read as
   signed (section 9.1.6).  The index is `urcu_sched_getcpu()`, or 0
   when it fails.
3. The thread which ran the op updates the shard with a relaxed
   `uatomic_add` or `uatomic_sub`, with no fence.  It does not use a
   txn record (section 9.1.4.1).  A migration between the read of the
   CPU and the add is harmless: the add is atomic, and any shard is
   correct.
4. Every insert and every remove updates its shard after its commit
   succeeded.  An aborted attempt touches no shard.  So the sum is
   exact whenever no writer is between its commit and its shard
   update.  Beside writers, `cds_ft_count_keys` may be off in either
   direction by the ops in flight.  It clamps a negative sum at 0.
   The API comments state this limit (section 9.1.11).
5. Another order was rejected: one of the two ops would update its
   shard before its commit.  A sum read at one instant would then err
   on one side only.  But `cds_ft_count_keys` reads the shards one at
   a time, so its sum can err on both sides anyway (section 9.1.4.1
   has an example).
6. A point op adds the delta which its count folds noted in its txn,
   when `ft_flip_txn_commit` succeeds (section 9.1.4).  This relies on
   the delta of each fold being the key change of its commit.  The new
   check of `cds_ft_verify` tests that premise (section 9.1.3).
7. A bulk op adds its delta to the shards of each trie it changes,
   right after each commit, under its exclusion (section 9.1.5.1).
   The delta of a trie is the change of its number of distinct keys.
   For merge, merge_at and rekey_merge it is smaller than the moved
   count when keys exist on both sides.
8. The bulk ops keep reading counts from the trie
   (`ft_rank_count_at`).  They do not read the shards, even on an
   exclusive source.
9. `cds_ft_create` allocates the shards of every trie of the group,
   the transient tries included.  Never lazily (section 9.1.5.2).
10. One array per trie.  A split per NUMA node may follow a
    measurement.
11. With L = 0, the rank queries pay one more load per node.  Every
    point builder also calls `ft_rank_build_state`.  Both costs are
    accepted, and will be measured.  There is no fast path for "only
    the root is uncounted".

Why the attribute needs rank stats.  With rank stats, a bulk op gets
the exact moved count without a walk of the whole moved subtree.  The
word of a counted node gives the count of its subtree at once.  Only
the uncounted region at the top of the moved subtree must be summed,
down to its first counted nodes.  These are the nodes which the
re-state walk of section 7.4 already visits.  Without rank stats, every
bulk op would walk the whole moved subtree to count its keys before
its shard add.  Section 9.1.5 checks this per op.

#### 9.1.2 The idea: the root is pinned uncounted, as with L >= 1

With an uncounted depth L >= 1, the root is already uncounted and
pinned today.  Its start depth is 0, which is below L.
`ft_rank_build_state` makes it so at every build of a root
(`ft-helpers.h:4034` and `:4044`).  So the code already supports a
root with no count word: every writer, every bulk op and every reader.
The root split reuses that state.

When the attribute is on, `cds_ft_create` sets:

- `ft->rank_state` to true, even without L and without the dynamic
  mode (today it is `rank_stats && (L || dynamic)`,
  `ft-lifecycle.h:999`);
- `ft->rank_initial_depth` to max(L, 1), in place of L
  (`ft-lifecycle.h:1006`).

Only the root has the start depth 0.  The root is always a plain
internal node (`ft-verify.h:1472`).  It consumes one key byte, so its
children start at depth 1.  So with L = 0, the depth 1 makes only the
root uncounted and pinned.  With L >= 1
nothing changes in the node states.  `cds_ft_group_rank_uncounted_depth`
still returns the L which the caller set.

Then `cds_ft_count_keys` reads the shards instead of summing the
root's children.

#### 9.1.3 The sites of the root count word, and what changes

This list gives every place which reads or writes the root's count
today, or assumes that the root has one.  Each entry says what the
site does today, then what changes with the root split.

Sites which change:

- `cds_ft_count_keys` (`ft-ordered-query.h:191`).  Today it calls
  `cds_ft_count_keys_prefix(ft, NULL, 0)`.  That reads the root
  (`:121`) and calls `ft_rank_node_count` on it (`:166`-`:182`,
  `:37`).  This is one load when the root is counted, and
  `ft_rank_count_at` (`ft-mutation-helpers.h:21508`) otherwise.  With
  the root split, it sums the shards and clamps at 0 (section 9.1.6).
- `cds_ft_count_keys_prefix` with `prefix_len` 0.  Today it takes the
  same path.  With the root split, it sums the shards, as
  `cds_ft_count_keys` does.  A longer prefix ends below the root, and
  is unchanged.
- `cds_ft_verify`, in `ft_verify_one` (`ft-verify.h:1451`).  Today it
  computes `root_nr_keys` (`:1510`), and does not use it.  The new
  check compares it with the shard sum, read as signed.
  `cds_ft_verify` requires mutual exclusion with updaters, so the sum
  is exact there.
- The count folds (`ft_flip_txn_record_count_parent_ctx`,
  `ft-mutation-helpers.h:22152`).  Today, with uncounted nodes, the
  climb stops below the first one and does not take its lock.  With a
  counted root and no uncounted node, every insert and remove locks
  the root and records its count.  With the root split, the climb
  stops below the root at the latest.  So the root's lock and count
  leave every write set.  The fold also notes its delta for the
  shards (section 9.1.4).
- The dynamic start state (`ft-lifecycle.h:997`-`:1006`).  Without
  L, no node starts uncounted today, the root included.  Writers may
  demote the root.  With the root split, the root starts
  uncounted and pinned, and stays so.
- The fresh roots (`ft_rank_build_state` at depth 0, through
  `ft_make_root_internal_glue` and `ft_build_extracted_root_glue`).
  Today they are uncounted and pinned when L >= 1.  With the root
  split, they are so with L = 0 too.
- The detach result root (`ft-detach.h:725`).  Today it stores
  `detached_count` in the fresh root.  With uncounted nodes, the
  re-state walk then gives the root its state (section 7.4).  With the
  root split, the walk makes it uncounted and pinned.  The shards of
  the result trie get `detached_count` (section 9.1.5).

Sites which need no code change:

- `cds_ft_lookup_nth` and `_last` (`ft-ordered-query.h:673`, `:943`;
  passes at `:472`, `:791`).  They descend from the root, and read
  the count of each child.  They never read the root's own count.  No
  bound check reads it either: an `n` out of range runs out of
  children and returns `NOT_FOUND`.  The children of the root are
  counted with L = 0.  With L >= 1 or the dynamic mode, they are
  summed as today.
- The iterator skips (`ft_wit_child_key_count`,
  `ft-ordered-query.h:1216`).  They read child counts only.
  `ft_wit_nr_keys_load` (`:1226`) has no caller.
- `cds_ft_empty` (`ft-lifecycle.h:1272`).  It reads `nr_child` and the
  NIL-key slot of the root, not its count.
- `ft_verify_rank_state` (`ft-verify.h:529`).  It checks the top rule,
  "pinned iff start depth < `rank_initial_depth`", and in the static
  form "uncounted iff start depth < `rank_initial_depth`".  These hold
  as they are with `rank_initial_depth` = max(L, 1).
- The demotion, `ft_rank_demote_due` (`ft-mutation-helpers.h:21148`).
  It demotes a counted node whose parent is uncounted, or the root.
  The root is never counted, so it is never due.  The carry stops at
  a child of the root at most.
- The promotion: `ft_rank_promote_excl`, `ft_rank_promote_locked` and
  `ft_rank_promote`.  Each refuses a pinned node
  (`ft-mutation-helpers.h:21617`, `:21647`, `:21771`).  The root is
  pinned, so no promotion stores a count in it.  A promotion of a
  child of the root takes the child and its own children, and never
  reads the root's count.  So the promotion already meets the rule of
  section 9: it does not assume that the root has a count word.
- The heat (section 5.4).  A sampled stop skips a pinned node.  So the
  root gains no heat, and a climb which stops at the root samples
  nothing.
- The recount (`cds_ft_rank_recount_begin`, `ft-lifecycle.h:1757`).
  It returns `NOT_SUPPORTED` without the dynamic mode.  A pass goes
  through a pinned node (`:1672`).  Its contract stays true: every
  unpinned node is counted on return.  The root stays uncounted.  The
  recount writes no shard.
- The static form with L >= 1.  The root is already uncounted and
  pinned.  The node states do not change.  Only `cds_ft_count_keys`
  and the shard adds change.
- The bulk count reads of a root (`ft-graft.h:2670`, `:4636`).  They
  call `ft_rank_count_at` when `rank_state` is set, and
  `ft_nr_keys_get` otherwise.  The root split sets `rank_state`.
  So `ft_rank_count_at` sums the root's children, as with L >= 1
  today.  The bulk ops keep reading counts from the trie, never from
  the shards (section 9.1.1, point 8).
- `cds_ft_recompute_stats` (`ft-lifecycle.h:1921`).  It recomputes the
  maximum key length only.

The debug counter `_cds_ft_debug_rank_uncounted_nodes`
(`fractal-trie.c:1424`) then counts the root as uncounted.
`_cds_ft_debug_rank_demoted_nodes` skips it, since its start depth is
below `rank_initial_depth`.

#### 9.1.4 The point ops: where each learns its delta

Every count change of a point op goes through one function: the count
fold `ft_flip_txn_record_count_parent_ctx`
(`ft-mutation-helpers.h:22152`).  Today, with a counted root, the
folds of the committed txns are what keeps the root's count exact.
`cds_ft_verify` checks that count.  So the delta of a fold equals the
change in the number of distinct keys which its commit makes.

The ops and their deltas:

- `cds_ft_insert`, `cds_ft_insert_unique`.  A new key: the +1 fold
  (`ft-insert.h:711`), then `ft_insert_one_commit` (`:4991`, `:5019`).
  A duplicate append changes no count.  It records no fold, and
  commits no structural txn (`:4994`-`:4998`).
- `cds_ft_insert_replace`.  An absent key: +1, through
  `ft_insert_one_commit` (`ft-insert.h:7387`, `:7416`).  A replace: 0.
- `cds_ft_replace`: 0.  It records no fold.
- `cds_ft_remove`.  The last entry of a key: -1.  It rides the commit
  which unlinks the leaf.  `ft_detach_node` (`ft-remove.h:3066`) takes
  it as `count_delta` (calls at `:9705`, `:10069`).
  `ft_chain_compress_fused` takes it in the fused shape (`:9831`).  The
  fold may land in `commit_txn`, `orphan_txn` or the fused txn
  (`:7207`-`:7217`).  The removal of one duplicate among several: 0.
- `cds_ft_remove_all`: -1 for the key, however many duplicates
  (`ft-remove.h:11013`, `:11322`).  The NIL key starts its fold at the
  root (`ft-mutation-helpers.h:22563`).  With the root uncounted, the
  climb stops at once.  The delta still counts.

No point op inserts or removes several keys in one call.

The one post-commit spot.  Every txn commit of the FT goes through
`ft_flip_txn_commit` (`ft-mutation-helpers.h:9676`).  It holds the only
call to `ft_txn_commit` (`:9820`).  So the design is:

- The fold adds its delta to a new field of `struct ft_flip_txn`,
  beside `rank_carry` (`ft-mutation-helpers.h:3126`).  It does so
  only when the trie has the root split and the thread is not in a
  bulk op (`ft_in_bulk_op`, `fractal-trie-internal.h`).  It adds the
  delta wherever its climb stops.
- The constructors of the txn (`ft_flip_txn_create_at`,
  `ft_flip_txn_create_on_at`) clear the field, as they clear
  `rank_carry` (`ft-mutation-helpers.h:4457`, `:4762`).
  `ft_flip_txn_commit` frees the txn on every outcome (`:10002`).
  So a failed attempt carries nothing into its retry.
- On success, `ft_flip_txn_commit` adds the field to the shard of the
  current CPU.  It does so after the lock releases of its success
  branch (`:9958`-`:9994`), so the add does not lengthen a lock hold.
  On a failure it adds nothing.

So a commit adds its delta once, after it took effect.  An aborted
commit adds nothing.  A commit with no fold adds nothing.

The bulk op test is per thread.  `ft_bulk_self_depth` counts the
bulk gate holds of the thread.  The test hook
`_cds_ft_debug_bulk_gate_enter` raises it too, so that the holder's
own point ops do not wait for its gate.  That thread runs no bulk op:
its inserts are point ops, and must note their delta.  So the hook
also raises `ft_bulk_debug_gate_depth`, and `ft_in_bulk_op` is true
only when `ft_bulk_self_depth` is above it.  The other readers of
`ft_bulk_self_depth` (the gate itself, the heat sample, the
follow-on candidate) keep the full depth.

Since the test is per thread, not per trie, one rule follows: no
public point op, on any trie, may run on a thread while
`ft_in_bulk_op` is true.  The folds of such an op would note no
delta, and the shards of its trie would stay off by that delta for
good.  Only the at-rest check of `cds_ft_verify` would show it.  No
bulk body calls a public point op today.  The six public point ops
open their writer scope with `CDS_FT_SCOPED_POINT_WRITER`, which
asserts the rule in debug builds.  They are insert, insert_unique,
insert_replace, replace, remove and remove_all.  The holder of the
test hook's gate passes: its point ops are point ops.  If the rule
ever had to go, the fix would store the gated trie per thread.  A
fold would then be bulk only on that trie.

The add goes to the shards of the trie which the txn commits into
(`t->ft`, `ft-mutation-helpers.h:3342`).  A point op's txn changes
one trie.  A debug assert checks that every fold of the txn names
that trie.

An alternative was one add per public op, at its exit, from the op's
own outcome.  It needs the outcome to be threaded out of the many
remove arms.  The fold-based spot needs no such threading.  The
maintainer chose the fold-based spot (section 9.1.1, point 6).

##### 9.1.4.1 How a shard is updated

| update | cost per op | exact at rest | sum coherent beside writers |
|--------|-------------|---------------|-----------------------------|
| plain load, then plain store | cheapest | no: updates are lost | no |
| relaxed atomic add (chosen) | one uncontended atomic RMW | yes | no |
| compare-and-swap loop | one atomic RMW, plus a retry loop | yes | no |
| per-CPU lock, plain add, unlock | two atomics and a lock word | yes | no |
| per-CPU lock, shard as a txn record | one more lock and one more record | yes | no |
| rseq per-CPU add | about a plain store | yes | no |

Plain load, then plain store.  A thread can be preempted or migrated
between its load and its store.  Another thread can then update the
same shard.  One of the two stores overwrites the other, and that
update is lost for good.  So the sum drifts, even at rest.

Atomic add.  `uatomic_add` and `uatomic_sub`: `lock add` on x86,
`ldadd` on arm64 with LSE.  It is one atomic read-modify-write.  The
line is usually owned by the CPU already, so it does not contend.  The
sum is exact at rest.  This is the maintainer's choice, relaxed and
with no fence (section 9.1.6).  liburcu already keeps per-CPU counters
with atomic adds, but with full ordering:

- the per-CPU counters of the txn cache's RCU, with a seq_cst fence
  (`include/urcu/rcu-txn-cache.h:144`, `:162`);
- the split counters of `rculfhash.c`, with `uatomic_add_return`
  (`:753`, `:781`).

Compare-and-swap loop.  It costs the same instruction, and adds a
retry loop.  It gains nothing for a pure add.

Per-CPU lock, plain add, unlock.  Two atomics and a lock word, for the
same result.  No gain.

Per-CPU lock, with the shard as a record in the op's txn.  The +1 or
-1 then commits with the structure.  Each shard is coherent with the
content, and the gap between the commit and the add closes.  But the
sum is still not coherent.  `cds_ft_count_keys` reads the shards one
at a time.  A commit during the sum is counted when its shard is not
read yet, and missed when it is.  An example with the shards of CPUs X
and Y, and one key K in the trie.  K' is another key:

| reader | thread on CPU Y | thread on CPU X |
|--------|-----------------|-----------------|
| reads Y: 1 | | |
| | removes K; Y becomes 0 | |
| | | inserts K'; X becomes 1 |
| reads X: 1; the sum is 2 | | |

At most one key was present at any time, and the reader returns 2.  A
coherent sum needs a snapshot of all shards.  There are three ways,
and each fails here:

- The reader takes every per-CPU lock.  Readers would then write, and
  block writers.  That breaks the rule that readers store nothing.
- The reader validates several words at once.  The txn engine has no
  reader-side multi-word validation.
- One counted word.  That is today's counted root: the contention this
  feature removes.

This form also costs, per point op, one more lock and one more txn
record.  The shard words become txn-managed: writers park proxies in
them, so readers must resolve proxies.  The bounds of the lock set and
of the records grow by one.  So it narrows the window, but buys no
coherence.  Its exactness at rest is the same as the atomic add's.

rseq per-CPU add.  A restartable sequence adds with a plain store, and
stays exact: the kernel restarts it on preemption or migration.  But
liburcu has no rseq code today.  It is a possible later optimization,
not part of this round.

#### 9.1.5 The bulk ops

A bulk op's fold notes no delta (the `ft_in_bulk_op` test above).
The op adds its deltas itself.  The delta of a trie is the change of
its number of distinct keys.  For a graft or a detach, it is the moved
count.  For a merge, it is not: same-key duplicate chains are
concatenated, so a key found on both sides counts once.

Each count below is already computed today, to feed the folds of the
op.  The three root-level arms are the exception (section 9.1.5.1).
So the shard adds need no new walk.

The tables of this section use these letters:

- n: the moved count (`src_count`, `detached_count`, `cnt_src`, or the
  count of the source subtree);
- s: the count of graft_swap's swap trie (`swap_count`);
- o: the count which graft_swap displaces from dst (`old_count`);
- m: the merged count (`merged_keys`);
- c, d: the count of the destination before a merge (`cnt_dst` for
  merge and merge_at, `d_keys` for rekey_merge).

| op | trie | delta | where the count is read today |
|----|------|-------|------------------------------|
| graft | dst | + n | `ft-graft.h:2670` |
| graft | src | - n | the same; the source keeps a fresh empty root |
| graft_swap | dst | + (s - o) | `ft-graft.h:4636`, `:4660`-`:4676` |
| graft_swap | swap trie | + (o - s) | the same |
| detach | source | - n | `ft-detach.h:328`; its fold at `:520` |
| detach | result | + n | the same |
| merge, merge_at (union) | dst | + (m - c) | `ft-merge.h:2773`; counts by `ft_node_key_count` (`:84`, `:89`) |
| merge, merge_at (union) | src | - n | its unlink fold, `ft-merge.h:209`-`:220` |
| merge_at, no key at d | dst | + n | `ft-merge.h:3297` |
| merge_at, empty dst root | as detach | | `ft_detach_keylen` |
| merge_at, whole source | as graft | | `ft_graft_keylen` |
| rekey_graft | its trie | 0 (- n + n) | `ft-rekey.h:4653`, `:7152` |
| rekey_merge | its trie | m - d - n | `ft-rekey.h:5759`-`:5774`, `:8377` |

The arms of merge_at take the names of section 7.5.

A rekey_graft nets 0, so it adds nothing.  A rekey_merge
nets 0 only when no moved key already exists under the destination.
Otherwise the trie loses one key per key found on both sides.  The
API asks for disjoint prefixes, not for disjoint keys after the move.

How each count is read.  `ft_node_key_count`
(`ft-mutation-helpers.h:22689`) and `ft_rank_count_at` stop at the
first counted node: a counted word is the count of its subtree.  So
the summed region is the uncounted top of the moved subtree:

- static form: the nodes of start depth below L, so at most the levels
  from the op's key length down to L;
- dynamic form: the uncounted nodes inside the moved subtree, which
  are at its top (the top rule);
- with the root split and L = 0: a moved root adds its own children,
  at most 257 loads.

The re-state walk visits the same region (section 7.4, item 5).  No
op needs more.  Without rank stats, `ft_node_key_count` falls back to
`ft_subtree_key_count`, a walk of the whole subtree.

Exclusion.  Each add runs before the op leaves its bulk window.  The
bulk lock is then held.  The FT-wide lock is held too, except at a
seam.  The source of a cross-trie op is exclusive.  A detach result
trie is not yet visible to any other thread.  The add itself needs no
exclusion: it is atomic, and adds commute.  The exclusion only makes
the count exact: no writer changes the moved subtree between the read
of its count and the commit.

So each count read and the publish of the keys it counts sit in one
FT-wide-lock section.  No drain seam (`ft_writer_lock_gp_wait`) may
come between them: after a seam, point writers may have changed the
count.  These reads of the count of a live trie rely on it:

- the root detach;
- the non-root detach: `ft_detach_node` takes no seam;
- the root-level graft_swap: its seam comes after the dst add;
- the graft_swap below the root: no seam comes before its dst commit;
- the rekey merge: one commit;
- the union arm of merge and merge_at (`cnt_dst`, read in
  `ft_merge_at_inner`, added in `ft_merge_spine_copy`): merge_at
  refuses a source which is not exclusive, before it takes a lock.
  The spine copy calls nothing which reaches `ft_writer_lock_gp_wait`.
  The one seam on the merge_at path is in the `ft_detach_keylen` of
  the source, which skips it for an exclusive trie.

In debug builds, each of these reads snapshots a per-thread count of
the seams (`FT_SEAM_SNAP`, `fractal-trie-internal.h`).  The add
checks that the count did not change (`FT_SEAM_CHECK`).

Three kinds of counts need no such check, because no writer reaches
their trie:

- the source counts of graft and merge;
- the counts of the transient tries;
- the counts of graft_swap's swap trie.  Some of its adds come after
  the seam of graft_swap.

One test of the destination's `rank_root_split` serves both tries in
the root-level graft_swap and in the root swap of merge_at.  The
bulk ops refuse tries of different groups, so both tries have the
root split or neither has.  If cross-group bulk ops were ever allowed,
these arms would need a test per trie.

##### 9.1.5.1 One add per commit

The rule.  Each commit which changes the number of distinct keys of a
trie adds that trie's delta right after the commit succeeds.  The op
does not wait for its end.  So no failure exit can skip the add of a
commit which already took effect.  A commit which changes two tries
adds to both.

For each op, the table gives each commit, its delta and the spot of
its add.  "After X" means right after X succeeded.  All lines are at
42aac677.

| op, arm | commit | delta | add |
|---------|--------|-------|-----|
| graft, root level | the dual root swap (`ft-graft.h:2635`), one commit on both tries | dst + n, src - n | after it |
| graft, fused | the attach commit (`ft-graft.h:3684` or `:3731`) also retires the src root | dst + n, src - n | after it |
| graft, separate | 1. the src root swap (`ft-graft.h:3589`) | src - n | after it |
| | 2. the attach commit (`:3684` or `:3731`) | dst + n | after it |
| graft_swap, root level | 1. the dst root swap (`ft-graft.h:4343`) | dst + (s - o) | after it |
| | 2. the plain store of the swap trie's root, after a grace period (`:4356`) | swap + (o - s) | after it |
| graft_swap | 1. the dst commit: the replacing insert (`ft-graft.h:5233`), or the detach of an empty swap (`:5517`) | dst + (s - o) | after it |
| | 2. the swap trie's root retire (`:5440` or `:5447`) | swap - s | after it |
| | 3. after the seam (`:5654`), the install of the displaced content: the `extract_txn` commit (`:5795`-`:5806`), or the plain store of an external key (`:5705`) | swap + o | after it |
| detach, root | the root swap (`ft-detach.h:201`, or `:219` with the list off) | src - n, result + n | after it |
| detach | `ft_detach_node` (`ft-detach.h:518`) | src - n, result + n | after the check at `:525`-`:539` |
| merge, merge_at, union, root source | 1. `src_side_txn` (`ft-merge.h:2477`), or the lone root store (`:2489`) with the list off | src - n | after it |
| | 2. the dst commit (`:2794`) | dst + (m - c) | after it |
| merge, merge_at, union | 1. the src unlink (`ft-merge.h:2493`, through `ft_detach_node` at `:209`) | src - n | after it |
| | 2. the dst commit (`:2794`) | dst + (m - c) | after it |
| merge_at, no key at d | 1. the src unlink (`ft-merge.h:3239`) | src - n | after it |
| | 2. the dst glue commit (`:3298`) | dst + n | after it |
| merge_at, whole source | as graft (`ft_graft_keylen`) | | |
| merge_at, empty dst root | 1. a detach into a transient trie (`ft-merge.h:3954`) | as detach | as detach |
| | 2. the root swap (`appear_txn`, `:4049`) | dst + n, transient - n | after it |
| rekey_graft | one commit: the source removal records into the shared txn (`ft-rekey.h:8030`-`:8034`, `record_only`); the attach commits it (`:7762`, `:8905` or `:9102`) | 0 | none |
| rekey_merge | the same one commit | m - d - n | after it |

The letters are those of section 9.1.5.

Four counts are new reads.  Today the root-level graft, graft_swap
and root detach move a root whole, with its count word.  They read no
count.  merge_at into an empty destination root swaps in the root of
the transient trie of its detach, and reads no count either.  With the
root split, the root has no count word.  So these arms read the count
with `ft_rank_count_at` on the moved root, before the commit: at most
257 loads, more where the children are uncounted too.  The source and the swap trie are exclusive, and the bulk window
excludes the writers of the destination, so these sums are exact.

Failure exits after the first commit:

- graft, separate arm.  After the src root swap, the attach can
  abort.  The op then retries the attach (`ft-graft.h:3783` and
  below).  No error return follows the swap: the only return after
  `:3589` is the success at `:3904`.  Between the two commits, the
  moved keys are in neither trie: src has already added - n, dst not
  yet + n.  That is an op in flight, as section 9.1.6 allows.
- graft_swap.  Every build error jumps to `prep_oom` (`:5903`) before
  the dst commit.  A failed dst commit retries (`retry_swap`).  When
  the detach of an empty swap runs out of memory, the op returns
  `CDS_FT_STATUS_MEMORY_ERROR` through `prep_oom` (`:5566`-`:5568`).
  Both leave the tries unchanged.  After the dst commit, no error exit
  remains: the swap trie's retire, the seam and `extract_txn` follow,
  and the op returns success.
- detach.  Each failure frees the result trie and returns before
  `ft_detach_node` (`ft-detach.h:396`, `:473`, `:538`).  After it, the
  only return is the success at `:748`.
- merge and merge_at, union arm.  The src unlink is the last step
  which can fail.  The dst commit after it is unfailable
  (`ft_flip_txn_commit_unfailable` aborts the process).
- merge_at, no key at d.  The src unlink is the point of no return
  (`ft-merge.h:3251`, `already_unlinked`).  After it, a failure of the
  dst attach retries (`retry_merge`, `:3046`-`:3049`, `:3074`-`:3077`):
  out of memory counts as transient there.  No error return follows
  the unlink.
- rekey.  One commit.  A failure discards both halves.

So no op undoes a commit with a compensating commit.  Every op either
fails before its first commit, or retries until its last commit
succeeds.  With one add per commit, the shards follow each commit, and
the retries need nothing more.  If a later change adds an error exit
after a commit, that exit must keep the add of the commit already
done.  If it adds a compensating commit, that commit adds the opposite
delta.

Verify-at-mutation (`FEATURE_FT_VERIFY_AT_MUTATION`) may run
`cds_ft_verify` at the exit of any writer scope, nested ones
included.  `cds_ft_verify` checks the shard sum.  So a bulk op which
publishes in an inner scope must make its add before that scope
exits.  `ft_detach_keylen`, run inside merge_at, does.

##### 9.1.5.2 The transient tries

Only the detach creates a trie: `ft-detach.h:68` (root detach) and
`ft-detach.h:353`.  merge_at's empty-dst-root arm gets its transient
trie from `ft_detach_keylen` (`ft-merge.h:3954`), so through the same
two sites.  graft_swap uses the caller's swap trie, and merge creates
no trie.

Both sites call `cds_ft_create(ft->group, ...)`.  So the new trie
takes the group of the source, root split included: `cds_ft_create`
copies the rank fields from the group (`ft-lifecycle.h:997`-`:1006`).
The per-trie attr of `:353` only turns speculative keys off.  The
shards are allocated in `cds_ft_create`, so the result trie has them
before the detach commit.  Its adds go to its own shards (table
above).

The allocation is at create, never lazy.  An add follows a commit
which already took effect, so it must not fail.  An allocation at
create fails before any commit: both sites already return the error
of `cds_ft_create` before the op changes anything (`ft-detach.h:69`,
`:355`-`:356`).

#### 9.1.6 Exact at rest: proof sketch

Let S be the sum of the shards, in unsigned modular arithmetic.  The
claim: when no insert, remove or bulk op is in flight, S is the number
of distinct keys of the trie.

1. `cds_ft_create` zeroes the shards.  The trie is empty: S = 0.
2. The set of keys changes only when a writer publishes a change.  A
   point op publishes in a txn commit.  Its commit changes the number
   of keys by the sum of its fold deltas (section 9.1.4).  A bulk op
   also publishes with plain stores.  These are a root swap with the
   ordered list off (`ft_root_edge_flip`), or a store into an
   exclusive trie.  The publishes of a bulk op change the number of
   keys by its deltas of section 9.1.5.
3. Each committed point txn adds its deltas once, after the commit.
   A txn which fails adds nothing, and is freed with its field.  Each bulk op adds its delta once per trie, after the commit.
4. Nothing else writes the shards.  The demotion, the promotion, the
   recount, compaction and `cds_ft_recompute_stats` change no key.
   They do not touch the shards.
5. So S equals the number of keys minus the deltas of the ops between
   their commit and their add.  At rest there are none.

"At rest" means: every insert, remove and bulk op call which committed
has returned, and no such call runs during the sum.  A sum which
overlaps a call can be off by that call, in either direction.  An op
which completes during the sum is in flight for it too.  For example, a
remove adds -1 to a shard which the sum already read, then an insert
adds +1 to a shard not yet read.

A QSBR caller.  The add runs before the op returns, so before the
writer's next quiescent state.  A grace period does not make the sum
exact: an op which starts after the grace period began is not waited
for.  The caller knows from its own synchronization that the writers
are at rest, as for `cds_ft_verify`.  Examples are a join, a mutex or
a barrier.  That synchronization also orders the relaxed shard loads
after the adds.

Width.  A shard drifts without bound when keys are inserted on one CPU
and removed on another.  On a 32-bit build, it wraps after 2^32 ops.
So each shard is an `unsigned long`, updated in modular arithmetic.
The sum of the shards is then exact modulo 2^32 (or 2^64).  The true
count is below 2^31 on a 32-bit build: each key needs its own node, in
a 4 GB address space.  So the sum read as a `long` is exact at rest.
Beside writers, a negative value is clamped at 0.  A signed `long`
shard would overflow, which C leaves undefined.

#### 9.1.7 Memory and layout

The element type:

```c
struct ft_root_shard {
	unsigned long count;
} __attribute__((__aligned__(CAA_CACHE_LINE_SIZE)));
```

The alignment makes `sizeof` a multiple of `CAA_CACHE_LINE_SIZE`, so
each element fills one line.  `rculfhash.c` declares
`struct ht_items_count` the same way (`rculfhash.c:327`).  But it
allocates the array with `calloc` (`:717`), which does not align the
base.  The root split must not copy that.  It allocates the array with
`posix_memalign(&p, CAA_CACHE_LINE_SIZE, n * sizeof(struct
ft_root_shard))`, then zeroes it.  `urcu-txn-cache.c:302`-`:311` does
the same for its per-CPU data.  So the base is aligned, each shard
starts a line, and no other field shares a shard's line.

`CAA_CACHE_LINE_SIZE` is the line size used.  It is 128 on x86
(`include/urcu/arch/x86.h:22`).  That also keeps the adjacent-line
prefetch from pairing two shards.  It is 128 on s390, 256 on ppc and sparc64,
and 64 elsewhere, aarch64 included (`include/urcu/arch/generic.h:21`).

The size n is the number of possible CPUs,
`get_possible_cpus_array_len()` (`src/compat-smp.h:243`, `:272`).
`rculfhash.c:688` and `urcu-call-rcu-impl.h:129` use it too.  It can
be below 1 on error, so the FT clamps it to 1, as
`urcu-txn-cache.c:302`-`:303` does.  On a machine whose possible CPUs
are 0-383, that is 384 shards of 128 bytes: 48 KB per trie.

The index is `urcu_sched_getcpu()`, reduced modulo n in case the
fallback of `get_possible_cpus_array_len` returned too few.  When
`urcu_sched_getcpu()` fails, `rculfhash.c:737`-`:739` uses the item's
hash.  An FT op has no hash.  The FT uses shard 0 (section 9.1.1, point 2).
That shard is then shared by every such thread.  It stays exact,
since the add is atomic.

Allocation and placement:

- `cds_ft_create` (`ft-lifecycle.h:969`) allocates the array when the
  group has the root split.  On failure it returns
  `CDS_FT_STATUS_MEMORY_ERROR`.  `cds_ft_destroy` frees it
  (`ft-lifecycle.h:1229`), as does the failure path (`:1141`).
- `struct cds_ft` (`fractal-trie-internal.h:2727`) gets the array
  pointer and n.  Both are written once, at create.  They go beside
  the read-mostly rank fields (`:2854`-`:2879`), not beside a field
  which writers update.  The shards themselves are outside the struct.
- the rank fields of `struct cds_ft_group` (`:2643`-`:2658`) and `struct
  cds_ft_group_attr` (`:6954`-`:7003`) get a `bool rank_root_split`.
- NUMA.  `memset` faults the array in on the node of the creating
  thread.  A writer's add then targets a line which stays in its own
  cache, modified, until a reader reads it.  So the home node matters
  on a miss only: the first add after a sum, and the sum itself.  The
  design keeps one array per trie.  A split per NUMA node is left to
  a later measurement (section 9.1.1, point 10).
- Every trie of the group pays the array.  This includes the
  transient tries which detach creates, for itself and for merge_at
  (section 9.1.5.2).  The allocation is at create, never lazy.

#### 9.1.8 Cost

Write side, per insert or remove which changes the count:

- Today, with a counted root: the root's lock and a count record on
  the root's line, in every write set.  Section 1 measured what that
  costs FINE writers: 3% on dense 4-byte keys, 75% on DNS keys.
- With the root split: one `uatomic_add` on a line local to the CPU,
  after the commit.  The root leaves the count walk.  A writer still
  takes the root's lock when its structure change is at the root, as
  on any node.
- With L >= 1 or the dynamic mode, the root is already out of the
  count walk.  The root split adds the `uatomic_add` and nothing else.
- Bulk ops.  The root-level graft, graft_swap and root detach now
  read the moved count (section 9.1.5.1).  Today they read none.  The
  read is a sum over the uncounted top of the moved trie.  Section 6
  measured such a sum at 17 to 54 us in the dynamic form.  Writers of
  the destination wait for it, in the bulk window.

Read side: `cds_ft_count_keys` loads n words, one per line.  At rest
each line may sit in the cache of the CPU that last wrote it.  The
loads are independent, so the CPU can overlap their misses.  This is
not measured.  An estimate at n = 384 is a few microseconds: between
the counted root (30 ns) and the dynamic sum (17 to 54 us) of section
6.  The cost depends on n only, not on the shape of the trie.

`cds_ft_lookup_nth` and the iterator skips do not change.

#### 9.1.9 Tests for the code round

- Exact at rest after concurrent writers: FINE, COARSE and
  external-sync tries, writers on many CPUs, inserts and removes with
  duplicates.  Stop the writers, then compare `cds_ft_count_keys` with
  a walk and with the test's own count.  Run the static form with L =
  0 and L >= 1, and the dynamic form.  `cds_ft_verify` checks the shard
  sum against the root's computed count.
- The clamp.  A reader runs beside writers which remove keys down to
  an empty trie.  It never gets more than the keys plus the writers
  in flight.  It never gets a negative sum wrapped to a huge
  `unsigned long`.  A test hook which holds a writer between its
  commit and its add makes the negative sum certain
  (`test_rank_root_split_clamp`).  The hook runs inside the held
  writer's scope.  On a COARSE trie, that scope holds the FT-wide
  lock, and the remove of the main thread would wait for it.  So the
  test relies on FINE writers, the group default.
- An aborted commit adds nothing: a test hook which fails the commit
  once, then the count at rest.
- The bulk ops, on both tries: graft, graft_swap, detach, merge,
  merge_at (each arm), rekey_graft, and rekey_merge with keys found on
  both sides.  Count both tries at rest after each op, and after a
  failed op (out of memory, `BUSY`).
- Writers at the seams of a bulk op, then the count at rest.  By
  default, `inv_rank_bulk_vs_writers` runs its legs d0r and s2r with
  the root split on.
- The attribute refused without rank stats: `cds_ft_group_create`
  returns `CDS_FT_STATUS_INVALID_ARGUMENT_ERROR`.
- The root stays uncounted and pinned: under the dynamic mode, with
  hot writers on the root, through `cds_ft_rank_stats_recount` and the
  writers' promotions.  Then `cds_ft_verify` and the count at rest.
- The NIL key: insert and remove the zero-length key, then the count.
- `cds_ft_count_keys_prefix` with `prefix_len` 0 equals
  `cds_ft_count_keys`.
- The tests which expect no uncounted node after a recount must allow
  the root.
- Run each new ft_unit test also on the builds with features off
  (`NO_FEATURE_FT_SKIP_COMPRESSED`, and `NO_FEATURE_FT_INSERT_IN_PLACE`
  with `NO_FEATURE_FT_DELETE_IN_PLACE`), release and debug.
- `FT_TEST_RANK_ROOT_SPLIT` turns the root split on in every rank
  group of ft_unit and ft_inv.  `cds_ft_verify` then checks the shard
  sum at each of its calls.

#### 9.1.11 Draft API comments

For `cds_ft_count_keys`, a paragraph to add after the existing one on
the cost.  Its first sentence says that the cost described above does
not apply:

```c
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
```

How this differs from today:

- A counted root is one load.  The result is a count which the trie
  had at one instant during the call, even beside writers.
- The sum over uncounted nodes is exact at rest.  Beside writers it
  may be off in either direction by the ops which commit during the
  call.  Each addend is a committed count, so the sum is never
  negative.
- The root split is exact at rest too.  Beside writers it may also
  miss an op which committed before the call and has not updated its
  counter yet.  The sum can then go below zero, hence the clamp.

For the new attribute:

```c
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
 * cds_ft_group_rank_root_split - Get whether a group uses the root split
 *                                counter.
 * @group: The Fractal Trie group.
 *
 * Return the value set with cds_ft_group_attr_set_rank_root_split.
 * Return false for a group without order statistics.  Immutable for the
 * life of the group.
 */
bool cds_ft_group_rank_root_split(const struct cds_ft_group *group);
```

These comments of `include/urcu/fractal-trie.h` describe a root count,
or a root which writers may demote.  They change with the root split:

- `cds_ft_count_keys`: the cost paragraph says that the call sums the
  children of each uncounted node.
- `cds_ft_group_attr_set_rank_stats`: "cds_ft_count_keys is O(1)", and
  "its count queries are slower" for a group with uncounted nodes.
- `cds_ft_group_attr_set_rank_uncounted_depth`, "Read-side cost": "So
  cds_ft_count_keys reads one count per counted node whose parent is
  uncounted".
- `cds_ft_group_attr_set_rank_dynamic`: "Without it, a new trie has no
  uncounted node, not even the root", and the demotion of the root.

The uncounted depth and the dynamic mode are ignored without rank
stats.  The root split is refused instead.  Otherwise a caller who
asks for a cheap count without rank stats would get an O(size) count
with no warning.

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
   and a sample of 1 stop in 16.  No measurement has tuned them.  The
   readers' threshold of 2T (section 5.6.2, decision 8) was chosen on
   the DNS bench, relative to this T.
3. Done, as history: Spin models of the earlier promotion designs
   (section 5.3).  They are not in the tree.  The lane design rests on
   the lock orderings of the FT-rankpro-locks herd7 tests, and on the
   bound of the lane's retries.  It has no model of its own.
4. Done: writers and the recount promote; by default, readers store
   nothing.  Readers may opt in (item 11).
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
10. Done: the root split counter's points (section 9.1.1).
11. Done: reader participation in the promotion (section 5.6).  The
    maintainer decided every point, and the code is in.
