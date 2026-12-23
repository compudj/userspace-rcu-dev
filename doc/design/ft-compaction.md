<!--
SPDX-FileCopyrightText: 2026 EfficiOS Inc.

SPDX-License-Identifier: CC-BY-4.0
-->

# Fractal Trie compaction

Status: description of the code at commit 26e81f22.  It is not a plan.

This note describes `cds_ft_compact()`: what it moves, how each move
is made safe for readers and writers, how memory comes back, and what
a pass costs.  It is for a developer who will use compaction in an
application, or review or change `src/fractal-trie/ft-compact.h`.

`doc/fractal-trie-overview.md` introduces the terms used here: node
kinds, cells, arenas and ranges, the transaction engine, node locks,
the bulk gate and the escalation lane.  Its section 10 is the short
form of this note.  The caller-facing contract is in
`include/urcu/fractal-trie.h`.  When this note and the code disagree,
the code is right.

This note adds a few terms:

- **head**: the first external node of the duplicate chain of a key;
- **skip pointer**: a child slot which uses the skip encoding.  It
  points to the child of a compressed node and holds the length of the
  run;
- **lane episode**: the time during which one update, or one key of a
  pass, has the escalation lane working for it.  It starts when the
  update has lost enough attempts.  It ends when the update is done.
  A step of the resumable form also ends it when it returns (section
  5).

Function names below are in `src/fractal-trie/ft-compact.h` unless
another file is given.


## 1. The problem

The allocator of a group gives a new node the next free slot of its
size.  The place of a node in memory follows the time of its
allocation, not its key.  A trie which only grows is still fairly
dense.  Two things spread it:

- **Churn.**  Each insert and remove can replace a node by a copy of
  another size, in another range.  After many of them, the nodes of
  one path are in many ranges, and many ranges hold a few live nodes
  between free slots.  The allocator gives the pages of a range back
  only when the range holds no live node at all.
- **Grafts.**  A graft moves a subtree without copying it.  Its nodes
  stay where the staging trie allocated them.

Readers pay for it in two ways:

- a descent touches more pages and more TLB entries for the same keys;
- an ordered walk follows cells which are scattered, so each step can
  be a cache miss.

The process also keeps more resident memory than the keys need.


## 2. Design intent

**Updates do not keep the layout dense.  The application repairs it
when it chooses.**  An update which moved neighbours around to stay
compact would cost every insert and remove, while it holds node locks.
FT keeps updates short and lets the layout degrade.  Compaction is one
explicit operation per trie.  The application knows when its workload
is quiet, and how much write latency it can spend.

**A move is an ordinary update.**  Compaction adds no new way to
publish.  Each move copies one object and publishes the copy with the
same transaction and the same node locks as a point update.  So
readers need nothing new, and writers can run beside it.

**A pass can be cut into steps.**  A whole pass over a large trie is
long.  Grace periods and bulk operations must be able to run in the
middle.


## 3. What a pass moves

| Object | Moved | Order of the copies |
|---|---|---|
| Internal nodes | yes | depth-first, along the keys in key order |
| Compressed nodes, behind a plain pointer or a skip pointer | yes | with the internal nodes, in their own arena |
| Cells | always (list on or off) | key order |
| External nodes | never | they belong to the application |

### The walk

A pass keeps an iterator on the trie.  It visits the keys in key
order.  For each key, `ft_compact_descend()` walks from the root to
the key.  At each node of the path:

- if the node is already in a private range of this pass (see
  below), it was moved
  earlier, for a smaller key.  The walk goes on;
- otherwise the node is moved now.

At the end of the path, the cell of the key is moved, with the ordered
list on or off (section 4).

So the first key moves its whole path.  Each next key moves only the
part of its path which it does not share with the keys before it.  The
result is the order of a depth-first descent.

The pass visits keys, not nodes, so that its only state between two
steps is a key.  The trie can change in any way between two steps.
The next step still finds its place by a lookup of that key.  The walk
is also idempotent: running a key twice moves nothing twice.

The overview says why the plain depth-first order is enough.

### Private ranges

While a step runs, the allocations of its thread do not go to the
group's general ranges.  They go to fresh ranges which belong to the
pass (`struct ft_recompact_alloc_ctx`, in
`fractal-trie-internal.h`).  The pass has one current range per node
size, one per compressed-node size, and one for cells.

There are two reasons:

- the copies are packed one after the other, with nothing between
  them;
- the allocations of other writers do not land among them.

A flag on the range also answers "was this node already moved in this
pass?" with no extra bookkeeping.

The routing is switched on at the start of each step and off at its
end.  So the caller's own updates between two steps allocate normally.

`cds_ft_compact_end()` hands the private ranges to their arenas
(`ft_recompact_alloc_merge()`, in `fractal-trie-alloc.c`).  From then
on they are ordinary ranges, and their free slots can be reused.


## 4. How each kind of object moves

Each move has the three phases of any update: build, publish, reclaim.
A failure before the publish changes nothing which a reader can see,
and frees the copy.

The locks below are those of a shared `FINE` trie.  On a `COARSE` trie
the step holds the trie-wide writer lock and takes no node lock.  On
an exclusive trie it takes no lock.

### Internal node (`ft_compact_relocate_at()`)

1. Reserve a transaction large enough for the publish.
2. Copy the node into a fresh slot of the same size
   (`ft_node_recompact()`, in `ft-mutation-node.h`).  This takes the locks of the node, of its
   parent, and of the node above the parent when the parent is a
   compressed node.  Under the locks it checks that the parent's slot
   still names the node.
3. Record, in the one transaction:
   - the parent's slot, from the old node to the copy;
   - when the parent is a compressed node behind a skip pointer, that
     skip pointer in the node above, which also points to the node;
   - the parent pointer of each child, from the old node to the copy;
   - the mark which says that the old node is dead.
4. Commit.  The copy is now the node which readers reach.
5. Free the old node: after a grace period on a shared trie, at once
   on an exclusive trie.

The dead mark is in the same commit as the publish.  A writer which
still holds a pointer to the old node finds the mark when it tries to
lock the node, and starts again.

### Compressed node (`ft_compact_relocate_compressed()`)

Call P the node whose slot leads to the compressed node, and C the
child of the compressed node.  The copy has the same length and the
same bytes.  What must be redirected depends on the form of P's slot:

- **plain pointer.**  P's slot points to the compressed node.  The
  move redirects P's slot and the parent pointer of C;
- **skip pointer.**  P's slot points to C and holds the length of the
  run.  Neither changes.  Only the parent pointer of C is redirected.
  A reader which needs the bytes of the run reaches the old copy or
  the new one through the parent pointer of C.  Both hold the same
  bytes and the
  same length.

In both forms the move locks the compressed node and P.  P's lock
covers the parent pointer of the compressed node, which the copy takes
over.  Without it, a writer could move the compressed node under
another node during the copy.

When C is an external node, the compressed node moves and C stays.

### Cell (`ft_compact_relocate_cell()`)

With the ordered list on, the copy takes the place of the old cell in
the ordered list.  Three
pointers change: the link of the previous cell, the link of the next
cell, and the pointer from the head to its cell.

- On a `FINE` trie, the three change in one commit.  The move holds
  the lock of the node which holds the key's chain, and the cell locks
  of the old cell and of its two neighbours.  The lock of that node
  covers the pointer of the head.  A word under a lock is written in
  the commit which releases the lock.
- On a `COARSE` or `EXTERNAL_SYNC` trie, the three also change in one
  commit.  The trie's writer exclusion keeps the other writers away, so
  the move takes no lock of its own.  An exclusive trie does the same
  with plain stores.

The pointer of the head must move in the same commit as the links.  A
reader may take the new cell from the list and ask for its key at once.
`cds_ft_cell_get_key()` returns `NOT_FOUND` for a cell which its head
does not name.

Either way, a reader which walks the list in either direction never
sees the cell half replaced.  A reader which goes from the head up to
its parent finds the old cell or the new one.  Both name the same
parent.

The old cell keeps its own links until it is freed.  A reader which
stands on it can still step to its neighbours.

With the ordered list off, a cell has no links.  The move changes only
the pointer from the head to its cell.  On a `FINE` trie, the move
holds the lock of the old cell.  It also holds the lock of the node
which holds the key's chain, as above.  It marks the old cell deleted
in the same commit.  A remove also takes the lock of its cell and
checks the mark.  So a remove which read the old cell retries.
`COARSE` and exclusive tries take no cell lock.


## 5. Running beside writers

### Point writers and the stale plan

On a `FINE` trie, point updates run during a step.  A move follows the
steps of one attempt of a point update:

1. the walk reads the trie with no lock, and decides what to move: a
   **plan**;
2. the move takes its node locks.  Each take is tried once and never
   waits;
3. under the locks, it checks the plan again.

The plan is **stale** in three cases:

- a lock is refused;
- a check under the locks fails;
- the walk meets a slot which a writer is publishing at that moment.

The move then gives up, with nothing changed.  The walk starts again
from the root for the same key.

One key is walked at most 8 more times in a step
(`FT_COMPACT_DESCEND_RETRIES`).  Between two walks, the step waits.
It waits for what refused the last walk: a lock, or a commit in
progress.  Each wait lasts about 1.3 ms at most.  A step waits at most
8 times in all (`FT_COMPACT_STEP_WAITS`), so about 10 ms.  These two
figures are bounds from the header, not measurements.  Past them, the
step returns `CDS_FT_COMPACT_BUSY`.

The step waits inside its read-side section.  The section keeps the
node of the refused lock allocated while the step polls it.  The cost:
a step which meets writers can hold back grace periods for about
10 ms, whatever its batch.

### Progress

A key could lose forever against steady writers.  The pass uses the
remedy of a point update, the escalation lane:

1. The state of the pass counts the walks which the current key lost,
   across steps.
2. When the count reaches the threshold of a point update, the key
   opens a lane episode.
3. From then on, a writer which tries to take a node the key needs is
   sent to queue on the lane.
4. If the key still loses 16 times (`FT_LANE_WANT_M`, in
   `fractal-trie-internal.h`), or needs more
   nodes than the lane can list, every point writer of the trie
   queues on the lane.

The lane is a fair mutex.  It serves its oldest waiter within a time
bound.

`cds_ft_compact()` keeps the episode open across its own `BUSY` steps,
until the key is moved: it steps again at once.  A step of the
resumable form ends the episode before it returns.  The writers must
not stay queued on the lane while the caller pauses.  The count of
lost walks is kept, so the next step opens an episode again at its
first attempt.

### Bulk operations

A bulk operation does three things in order: it raises the bulk gate,
it waits one grace period, and only then it takes the trie-wide writer
lock.  It clears the gate after it has released that lock.

A compaction step follows the rule of a point update.  It reads the
gate once, inside its read-side section:

- a step which reads the gate clear runs with node locks.  The grace
  period of a bulk operation which arrives later waits for the end of
  the step;
- a step which reads the gate raised takes the trie-wide writer lock.
  If the bulk operation holds it, the step waits there.  The step
  takes its node locks too.

The step needs the node locks because the trie-wide lock does not
always exclude the point updates.  Twice, the step can hold it while a
point update runs with node locks only:

- **near the start** of a bulk operation.  The gate is raised and its
  grace period still runs.  The bulk operation does not have the lock
  yet, so the step can take it.  The point updates which read the gate
  clear have not ended;
- **near the end.**  The bulk operation has released the lock and has
  not cleared the gate yet.  The step can take the lock.  A point
  update which read the gate clear still runs.

The comment above `ft_compact_replan_wait()` names two more peers
which hold node locks only beside such a step, on a `FINE` trie: the
promotions and the recount steps of the rank statistics.  They read
the bulk gate too, and make no attempt while it is raised.  So they
too can run beside a step which holds the trie-wide lock.  A step
without node locks would also break them.

A promotion of a node N takes the locks of N and of its children.  It
sums the counts of the children and stores the sum in N.  A recount
step promotes the same way.  C is a child of N, and C' the copy of C
which the step makes.  Without node locks, this order is possible:

    promotion of N            step                  point update
    ---------------------     -------------------   ------------------
    lock N and C
    read the count of C
                              copy C to C',
                              without C's lock
                                                    lock C', change
                                                    the count of C'
    store the sum in N,
    unlock

The sum in N misses the change, so the count of N is wrong.

The gate is read once per step.  Neither alternative works:

- read it once per pass, and leave the read-side section between two
  steps.  The grace period of a bulk operation could then end between
  two steps.  The bulk operation would run beside a pass which holds
  no trie-wide lock;
- read it once per pass, and stay in one read-side section.  A `FINE`
  writer which reads the gate clear stays in a read-side section until
  it is done.  The pass would stop every grace period of the RCU
  flavor until its end.

So a bulk operation can run between two steps.  It can change the
trie in any way.  The next step finds its key again by a lookup.

### The other modes

- `CDS_FT_WRITER_LOCK_COARSE`: each step takes the trie-wide writer
  lock.
- `CDS_FT_WRITER_EXTERNAL_SYNC`: the caller excludes every other
  writer around `cds_ft_compact()` and around each step.
- Exclusive trie: a step takes no lock, publishes with plain stores
  and frees the old copies at once.  No other thread may use the trie
  during a step.

The lock order and the checks are in `doc/fractal-trie-locking.txt`.


## 6. How memory comes back

### Old copies

On a shared trie, each old copy is freed by a `call_rcu()` callback.
The callback lowers the count of live nodes of the old range.

A step runs inside one read-side section, from its first key to its
last.  So the old copies of a step are freed, at the earliest, after
the step returns.  This is one reason for steps: a pass in one
read-side section would keep every old copy until its end.

### Empty ranges

When a range has no live node left, the allocator takes it off the
arena's lists and releases its pages (`ft_arena_reclaim_range()`, in
`fractal-trie-alloc.c`).  On Linux this is `MADV_DONTNEED` on the node
bodies and on their metadata.  The range stays mapped and is kept for
reuse, up to 8 ranges per arena (`FT_ARENA_FREE_RANGES_MAX`, in the same
file).  Beyond
that it is unmapped.  Reuse is preferred for two reasons:

- a reused range is not mapped again, and its NUMA and huge page
  settings are not applied again;
- `MADV_DONTNEED` takes the lock of the address space for read.
  `munmap()` takes it for write, which stalls the page faults of the
  other threads.

One range is not released while it has unused slots: the range which
the arena currently allocates from.  So after a pass, each arena can
keep one mostly empty range resident.

### Why the slab caches are bypassed

With `CDS_FT_OPTIMIZE_THROUGHPUT`, each CPU keeps free slots in a
cache.  It also gathers the frees which wait for a grace period into
batches, and may keep the slots of a batch for its next allocations.
A slot kept this way still counts as live in its range.  So a single
kept slot would keep an old range from becoming empty, and the pass
would not give that memory back.

A pass therefore changes the allocator of the whole group, from
`cds_ft_compact_begin()` to `cds_ft_compact_end()`
(`ft_alloc_cache_bypass_begin()` and `ft_alloc_cache_bypass_end()`,
in `fractal-trie-alloc.c`):

- at the begin it empties every cache of the group;
- until the end, a free goes to its arena.  It does not go to a cache
  or to a batch.  A batch whose grace period ends during the pass goes
  to the arena too;
- a CPU can still allocate from what its cache holds, but an empty
  cache is not filled again.

This holds for every trie of the group and for every thread, not only
for the pass.  It also holds while the caller pauses between two
steps.

The first step empties the caches a second time.  The flush at the
begin can miss a cache which another thread creates while the flush
runs.  A free into that cache may not see the bypass yet.  The second
flush gives such slots back.  It does not miss the same cache: it
takes the lock of each cache much later, when the bypass has long been
visible.  A free which takes that lock after it sees the bypass.  Both
flushes are about memory only: a missed slot keeps its range resident,
nothing more.

The bypass lasts for the whole pass, while the routing of allocations
lasts for one step.  The two protect different things.  The routing
concerns the allocations of the pass, which happen only inside a step.
The bypass concerns the frees of all the other threads, which happen
at any time.  A writer which frees a node of an old range between two
steps must not leave the slot in a cache.  The end of the pass does
not empty the caches, so such a slot would keep its old range resident
after the pass.

The old copies of the pass do not depend on the bypass.  Their frees
never go to a cache, even when they run after the end of the pass.

On a shared trie, the resident memory drops after the `rcu_barrier()`
of the group's flavor, not when the pass returns.


## 7. The API

### One call

`cds_ft_compact(ft)` runs a whole pass: begin, steps of the default
batch until the end, then end.  Between two steps it reports a
quiescent state for the calling thread under QSBR.

| Return | Meaning |
|---|---|
| `CDS_FT_COMPACT_DONE` | The pass reached the last key.  A key added below its position during the pass was not visited |
| `CDS_FT_COMPACT_OOM` | An allocation failed.  The pass stopped.  The trie is valid and partly compacted |
| `CDS_FT_COMPACT_BUSY` | Another pass is open on this trie.  Nothing was done |
| `CDS_FT_COMPACT_INVALID_ARGUMENT` | A NULL trie, or a call inside a read-side section.  Nothing was done |

Contention from writers does not end the call: it steps again until
the key is moved.

### Resumable

    struct cds_ft_compact_state *st;
    enum cds_ft_compact_status s;

    if (cds_ft_compact_begin(ft, &st) != CDS_FT_STATUS_OK)
            return;
    for (;;) {
            s = cds_ft_compact_step(st, batch);
            /* app_free_memory() is the application's own call. */
            if (s == CDS_FT_COMPACT_OOM && app_free_memory())
                    s = CDS_FT_COMPACT_MORE;
            if (s != CDS_FT_COMPACT_MORE && s != CDS_FT_COMPACT_BUSY)
                    break;
            /* Under QSBR, report a quiescent state here. */
    }
    cds_ft_compact_end(st);

`cds_ft_compact_begin()` returns:

| Return | Meaning |
|---|---|
| `CDS_FT_STATUS_OK` | The pass is open |
| `CDS_FT_STATUS_BUSY_ERROR` | Another pass is open on this trie |
| `CDS_FT_STATUS_MEMORY_ERROR` | An allocation failed |
| `CDS_FT_STATUS_INVALID_ARGUMENT_ERROR` | A NULL argument, or a call inside a read-side section |

`cds_ft_compact_step(st, batch)` moves objects until it has moved
`batch` of them.  A batch of 0 selects 64
(`FT_COMPACT_BATCH_DEFAULT`).  The count includes internal nodes,
compressed nodes and cells.  It also includes each key which the step
skips for an invalid stored key length (section 10).  The step checks
the count before each key only.  So it can pass `batch` by the moves
of one key.  It returns:

| Return | Meaning | The next step |
|---|---|---|
| `CDS_FT_COMPACT_MORE` | The batch is done | goes on after the last key |
| `CDS_FT_COMPACT_DONE` | The pass reached the last key.  A key added below its position during the pass was not visited | (call `cds_ft_compact_end()`) |
| `CDS_FT_COMPACT_BUSY` | A key lost all its walks to writers | starts at that same key |
| `CDS_FT_COMPACT_OOM` | An allocation failed; the node stays in place | starts at that same key, after the caller freed memory |
| `CDS_FT_COMPACT_INVALID_ARGUMENT` | A NULL state, or a call inside a read-side section.  Nothing was done | the pass stays open; call it again from outside the section |

After `BUSY` or `OOM`, the next step starts at the interrupted key,
not after it.  The reason: a single node left in an old range keeps
the whole range resident.

`cds_ft_compact_end()` must be called once for each successful begin,
whatever the last status.  It does three things:

- it ends the lane episode of the current key, if one is open;
- it hands the private ranges to the arenas;
- it turns the slab caches back on.

`cds_ft_destroy()` ends a pass which was left open.

### Rules for the caller

- Call no compaction function inside a read-side section.
  `cds_ft_compact()`, `cds_ft_compact_begin()` and
  `cds_ft_compact_step()` refuse such a call.  Under QSBR the library
  cannot see a read-side section.  There, each of these calls reports
  a quiescent state for the calling thread when it starts.  So hold no
  node found by a lookup across a call.
- Under QSBR with the resumable form, report a quiescent state or go
  offline during a long pause between two steps.  Until the next step
  starts, the thread holds back every grace period.
- One pass per trie at a time.
- A pass may stay open across `cds_ft_make_exclusive()`.  On an
  exclusive trie a step takes no lock, so no other thread may use the
  trie while a step runs.  This holds for the steps of
  `cds_ft_compact()` too.  The library does not check this rule.

A trie with an open pass may also be the source of a bulk operation.
Between two steps the pass holds no node and no lock.  The next
step finds its key again by a lookup (see "Bulk operations" in
section 5).  The source of a cross-trie graft or merge is exclusive,
so no step runs during the operation (see the last rule above).  The
nodes which the pass already moved may leave with the operation, to
another trie of the group.  They are freed there like any other node.


## 8. Costs

| Cost | When | Size |
|---|---|---|
| CPU | during a step | one copy and one commit per moved object |
| Memory peak | during the pass | the old copies which wait for a grace period, on top of the new ones |
| Delayed grace periods | during each step | one step is one read-side section.  Its length is the work of the batch, plus up to about 10 ms of waits when it meets writers (section 5) |
| Allocator contention, group-wide | while the pass is open, pauses included | every free of every thread takes the arena lock (section 6) |
| Writers of the trie | during a step | a point update which meets a locked node starts its attempt again; point writers may queue on the lane while a key of the pass holds an episode |

Each commit also retires a transaction descriptor, which is freed
after a grace period.  On 64-bit, the descriptor pool does not give
memory back to the system (32-bit builds have no descriptor pool).  So a pass during which no grace period ends leaves a
high-water mark.  The comment in `cds_ft_compact()` records such a
case: 350 MB after a pass over 200000 keys, before the call reported
quiescent states under QSBR.


## 9. When and how to run it

The overview gives the general advice: after churn or grafts, on each
trie of the group, in steps beside traffic.  Three points add to it:

- **In a quiet period, with one call**, if the workload has quiet
  periods.
- **A small batch does not bound a step.**  A smaller batch gives a
  shorter read-side section and a lower memory peak, for more calls.
  But a step which meets writers can still wait about 10 ms inside
  its read-side section (section 5).
- **`cds_ft_group_cache_shrink()` is not needed** after a pass for the
  nodes which the pass moved: their frees never go to a cache.

How often to run it depends on the workload.  The library does not
decide, and has no measure of fragmentation in its API.  An
application can compare lookup latency, or resident memory against
the number of keys, before and after a pass.


## 10. Limits

- A pass does not move external nodes.  Their locality is the
  application's concern.  `cds_ft_external_arena_create()` can keep
  them together.
- A pass compacts one trie.  There is no call which compacts a group.
- An old range is returned only when every node in it is freed.  Nodes
  of other tries of the group keep it resident.  So do nodes which
  writers allocate into it during the pass.  Compact each trie of the
  group to move their nodes out.
- An allocation failure leaves the trie valid and partly compacted.
  The nodes which were not moved keep their old ranges resident.
- Keys inserted during a pass, before the key which the pass has
  reached, are not visited by that pass.  Their new nodes come from the
  general ranges.
- A node which the pass already moved can leave the dense ranges
  again.  A writer which grows or shrinks it allocates the new copy
  from the general ranges.  Only the allocations of the compacting
  thread are routed, and only during a step.
- A key whose external node stores an invalid key length
  (`cds_ft_group_attr_set_key_len_offset()`) cannot be walked to.  The
  pass leaves its path in place and goes on.
