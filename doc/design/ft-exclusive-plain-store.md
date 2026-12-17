# Plain-store updates on an exclusive trie

Status: design note, for review.  Base: c4dd84e1.  Implemented for
every mutation op (§9.4).
Rule settled by Mathieu on 2026-12-15 (§3).

## 1. The problem

An exclusive trie has one writer and no readers
(`cds_ft_make_exclusive`).  The library uses this today in a few
places:
- the writer scope skips the FT-wide writer lock;
- a freed node goes back to the allocator at once, with no grace
  period.  Compaction was the exception: until 2026-12-17, its steps
  deferred their frees;
- the legacy exclusive-only in-place tier
  (`ft_in_place_insert_excl_ok`, ft-helpers.h) lets the build-path
  `ft_node_set_nth` store into a live node without a lock.  Removed on
  2026-12-16 (Q4);
- compaction takes no node lock.  Until 2026-12-17, it took them when
  it moved an internal node, but not a compressed node or a cell
  (`ft_lock_fine_shared()`, ft-compact.h).

A point update (insert, remove, replace) on an exclusive trie still
pays for the protections that only a shared trie needs:
- the transaction engine.  Each change is a record.  A read goes
  through read-your-own-writes.  A commit publishes the records in
  three steps: proxies, one selector flip, then a settle pass;
- the transaction descriptors.  A commit which parked proxies retires
  its descriptor through call_rcu.  When a per-CPU pool holds too many
  retired descriptors, the retire steals.  It waits for a grace period
  of the descriptor cache, then frees them;
- the node locks.  `ft_dlm_acquire_set_at` has no exclusive exit, so a
  point op takes the locks of its lock set, and the cell list locks.
  No other writer and no compaction step can contend for them.

The main user is the bulk replace of a zone: all the keys under one
prefix, such as the names of one DNS zone.  It has three phases:
1. build the new zone in an exclusive staging trie;
2. swap it in with a detach and a graft;
3. drain the old zone.  The detach returns it exclusive.

At 100,000 names, the build and the drain take 99.9% of the time of
the replace (measured on 2026-12-14).  The graft and the detach do not
(graft as a point op, ft-graft-point-op.md).

## 2. Where the time goes

Profile of c4dd84e1: a zone replace of 100,000 names over 1M
background keys.  The data is in
ft-mythos/lookup-prof/prof/zone100k-{build,drain}-c4dd.data.  Under
`perf record -g`, the profiled phase ran about 20 times slower than the
same phase without perf.  The cause is not established.  So the table
gives shares, not times.

| inclusive share | build (inserts) | drain (removes) |
|---|---|---|
| node recompaction | 52% | 6% |
| transaction engine (records, read-your-own-writes, commit) | about 45% | 15% |
| node locks (`ft_dlm_acquire_set_at`, `ft_cell_lockset_take`) | small | 16% |
| descriptor retire with a cache steal (`check_active_readers`) | - | 6% |

The shares overlap: a recompaction records its back edges.

## 3. Design intent

The rule (Mathieu, 2026-12-15): on an exclusive trie, a mutation op
does no synchronization.  An exclusive trie has no reader and no
second writer.  So nothing can see a partial update, and nothing can
contend for a lock.  The rule covers every op which changes the trie:
the point ops, the bulk ops and compaction.  Synchronization here
means each of:
- the transaction engine's publication: records, commit, descriptors;
- node locks and cell list locks;
- the FT-wide writer lock (already skipped today);
- the bulk gate, and the grace period it waits for;
- every other wait for readers: a grace period or an rcu_barrier
  inside the op;
- deferred frees: a node which the op retires is freed without a
  grace period.  A compaction pass still flushes the slab caches of the
  group.  That hands the frees which shared tries had deferred to
  call_rcu, and does not wait;
- the escalation lane, and the retry loops which only another writer
  can trigger.

Each op is adapted in turn, one op at a time.  An op which records its
changes keeps the same code: the same descent, the same reserve, the
same recompaction, the same record calls.  The layer underneath
changes, for every op on an exclusive trie:

1. **Records become plain stores.**  `ft_flip_txn_record*` stores the
   new value at once.  Read-your-own-writes needs no lookup: memory
   holds the new value.
2. **Commit does nothing visible.**  No proxy, no selector, no settle.
3. **No descriptor.**  The op allocates none, so none is retired, and
   no cache steal waits for a grace period.
4. **No node locks.**  On an exclusive trie, the lock-set takes return
   at once.
5. **No failure after the first store.**  On an exclusive trie, every
   failure exit of an op comes before its first store.  The op's
   context records that it has stored.  A failure exit which finds that
   mark stops the process (D2).
6. **A free comes after the op's last read of the node.**  On an
   exclusive trie a free is immediate, so a node the op still walks
   must not be freed yet.  Where each op frees the nodes it replaces is
   checked when the op is adapted.  The comment at
   ft-mutation-node.h (old node "freed after a grace period") does not
   describe the exclusive case and is corrected then.

The switch is one test of `ft->exclusive`, taken once per op at the
start of its writer scope and kept in the op's context.  The trie
cannot change mode during an op.  An exclusive trie has one writer,
and that writer is the one which would call `cds_ft_make_shared`.  In
the other direction, the caller of `cds_ft_make_exclusive` declares
that no other writer runs from that call on.

## 4. Choices and their reasons

### D1. Every op, one at a time

The rule has no exception by op class.  One rule is simpler to state,
review and keep true than a list of exceptions, and every op on an
exclusive trie pays for protections which protect nothing there.  The
work starts with the point ops: insert, remove and replace.  Inserts
and removes are the build and the drain of a zone replace (§2).  Then
come the bulk ops, one at a time, then compaction.

Two ops need more than the record layer:
- The rekey's folds assume that every edit is a record in its
  descriptor.  On the plain path, an edit is already in memory when the
  fold reads it.  The audit of 2026-12-16 (§9.4) found one wrong read,
  in `cds_ft_rekey_merge`.  The op publishes the merged node in a slot,
  and copies the node which holds that slot.  The publish is announced
  in the txn, and stored only at the end.  The copy looked at the
  announcement only when the txn had a record set, which a plain txn
  never has.  So it would have kept the old node, and the merged node
  would be lost.  The copy now looks at the announcement on a plain txn
  too.  The audit found no such read in `cds_ft_rekey_graft`.  The twin
  test later found one in its source detach (§9.4).
- Compaction used to defer its frees even on an exclusive trie.  Its
  comments gave the reason: the walk keeps reading nodes it has just
  unpublished.  The audit of 2026-12-17 found that true in one case
  only, the cell which the pass's iterator has cached.  The step now
  drops that cached cell after each key.  So on the plain path each old
  copy is freed at once (§9.4).

### D2. Audit, then assert (Mathieu, 2026-12-15)

With the engine, a failure after some records is harmless: the op
discards its transaction, and the trie never saw the change.  On the
plain path a store is in memory at once.  A failure after the first
store would leave the trie half changed.

On an exclusive trie, most late failures go away with the
synchronization:
- no contention exit: no peer takes a lock or changes a word;
- no commit failure: the plain commit has nothing which can fail;
- no descriptor growth: the plain path has no descriptor.

What remains is an allocation made after the op's first record.  An op
is meant to reserve its memory first, but no check proves it.  So:
- each op's failure exits are audited when the op is adapted.  An exit
  found after the first store is moved before it: the allocation moves
  into the op's reserve;
- the mark of item 5 checks the result.  The check sits on the failure
  path, which is cold, so it costs nothing on success and stops the
  process in every build.

An undo log was the alternative.  It needs no audit, but it costs two
stores per record, and it guards against exits which the audit
removes.

### D3. Same code above the record layer

A separate plain-store copy of insert and remove would double the
mutators.  The record API already names every word an op changes.
Plain stores under it keep one mutator per op.

### D4. Skip the locks

The lock-set takes return at once on an exclusive trie.  They cost
16% of the drain (§2), and no peer can contend for them (§1).
Skipping them leaves the lock words untouched.  So a later
`cds_ft_make_shared` finds every lock free, as it does today.

### D5. Ordering

No reader exists, so the order of the stores does not matter.  A trie
made shared again is reached through a handle the caller publishes
after `cds_ft_make_shared`.  That publish is the release which orders
every earlier plain store, as for the frees an exclusive trie already
does at once.

## 5. What it costs and what it does not change

- A shared trie keeps the engine, the locks and the descriptors.  Its
  path gains one predictable branch per record call.  The A/B must
  show no change there (§7).
- Recompaction stays.  A node which grows still needs a larger copy.
  A store in place needs room in the node.  The in-place insert tier
  (FEATURE_FT_INSERT_IN_PLACE) already does that, on every trie.
- The legacy exclusive-only tier becomes a special case of the plain
  path.  It is removed now that the plain path covers its site (Q4).
- The hold ledger, the tombstone audit and the other debug checks
  which read records see none on the plain path.  Each must skip it,
  with a comment at the check which says why.

## 6. Risks

- **Code which reads a slot raw after recording it, and expects the
  old value.**  Under the engine, a raw read returns the old value
  until the commit.  Under plain stores, it returns the new one.  Each
  such read must be found and converted before the switch.  This is
  the main audit of the work.
- **A record used as a validate** (old == new, or an expected-old
  compare).  On an exclusive trie no peer can change the word, so the
  validate always passes.  On the plain path it stores nothing and
  logs nothing.
- **Compaction on an exclusive trie.**  Compaction may run on an
  exclusive trie.  As for every other op there, the caller ensures
  exclusive access: the steps of a pass and the trie's updates come
  from the one owner, one after the other (Mathieu, 2026-12-15).  The
  library adds no check.  `cds_ft_make_exclusive` has a debug-only
  assert that no pass is open; it is stricter than that contract.

## 7. Tests and measurements

- ft_unit and ft_inv on exclusive tries, with the plain path on.
- A twin test: the same op sequence on an exclusive trie and on a
  shared one.  Same keys, same counts, `cds_ft_verify` OK on both.
- The late-failure check: a test-only knob which fails an op after its
  first store must stop the process.  A death test checks it, and a
  run without the knob passes.
- A debug counter of the failure exits taken on exclusive tries, over
  ft_unit and ft_inv.  It shows which exits the tests reach.  It is a
  sample: the audit decides.
- The fault knobs which fail a commit after its records have no effect
  on the plain path, whose commit cannot fail.  Their tests skip
  exclusive tries, and say so.
- A/B with the zone rig: build and drain phases, base against the plain
  path.  Point ops on a shared trie: no change.

## 8. Open questions

- Q1. Which ops take the plain path: the point ops only, or every
  mutation op?  Settled on 2026-12-15: every mutation op (§3, D1).
- Q2. Settled (Mathieu, 2026-12-15): audit each op's exits, then
  assert that none follows the first store (D2).
- Q3. Compaction and a mode switch.  Settled on 2026-12-15: compaction
  may run on an exclusive trie, and the caller ensures exclusive
  access.  No check is added.
- Q4. Remove the legacy exclusive-only in-place tier, or keep it?
  Settled on 2026-12-15: remove it once the plain path covers
  `ft_node_set_nth`, the one site which uses it.  Done on 2026-12-16:
  `ft_node_set_nth` stores in place only in a plain op.  An op which is
  not plain recompacts the node on an exclusive trie, as on a shared
  one.  In ft_unit and ft_inv no such op stored in place through it
  before the change: 0 calls, against 556,409 in plain ops.
- Q5. After a remove on an exclusive trie, may the chain
  canonicalization leave a node with one child when it declines or
  cannot allocate (§9.1)?  Settled on 2026-12-15, for every trie: the
  canonical shape is the same in both pointer encodings, so no removal
  leaves that node.  Each removal folds the collapse into its own
  commit, in skip-off groups too, and the separate canonicalization is
  removed (commits 1e2ff51b to f0f29be7).  Since 63f7d8e0, builds
  without skip encoding build the canonical shape too.

## 9. Audit of the point ops (2026-12-15)

Three read-only audits checked insert, remove and replace at
d80e5b58.  They asked two questions.  Which failure exits come after
the op's first record (D2)?  Which reads of a recorded slot expect its
old value (§6, the first risk)?  The reports are kept outside the
tree, in ft-mythos/excl-audit/.

### 9.1 Failure exits after the first record

The fault knobs and debug probes are left out of this table (§9.3).

| op | exits gone on an exclusive trie | exits left |
|---|---|---|
| insert | all 12 | none |
| replace | all 7 | none |
| remove | all but 2 | 2, below |

Each exit which goes is one of these:
- a lock take which misses or cannot allocate;
- a re-check against a peer;
- a splice conflict;
- a commit failure.

None of them can happen when the lock takes return at once, no other
writer runs, and the commit cannot fail.  The audits rate four insert
exits and one replace exit as likely gone, not certain.  One of them
is the predecessor search of §9.2, which can fail with an internal
error whose cause was not found.

The two exits left in remove:
- The chain merge (`ft_chain_compress_fused`, ft-remove.h) records
  lock releases.  Then it can still decline (a merged run over 255
  bytes) or fail to allocate.  On the plain path no lock is taken, so
  a release record stores nothing, and must not set the mark of §3
  item 5.  These two exits then come before the first store.

A third exit was the chain canonicalization
(`ft_canonicalize_chain_compress`), which ran after the remove's commit,
as a separate op.  It is removed (Q5).

So D2 holds for the three ops without moving an allocation, once
§9.2 and §9.3 are done.

### 9.2 Reads of a recorded slot

D5 holds for other readers.  But the op itself reads what it has
stored, so the order of its stores can matter to its own reads.  The
audits found one such read in insert, and one which was not checked in
replace.  The other reads find the same value on both paths, or go
through read-your-own-writes.
- For a split of a compressed node, the predecessor search of
  `ft_insert_one_commit` (ft-insert.h) descends from the root.  Its
  comment says why: "The old compressed node is intact".  On the plain
  path, the forward edge to the new cluster is in memory before the
  search.  The back edge of the old node's live child is stored only
  after it.  When the search backtracks, it climbs back edges.  So it
  could go down through the new cluster, then climb back into the old
  compressed node.  The audit did not find such a climb, and did not
  rule it out.  Decided (Mathieu, 2026-12-15): the plain path stores
  that back edge before the search.  A climb from the live child then
  reaches the new cluster, not the old compressed node.  No other
  reader exists to see the earlier store (D5).
- For a prefix key, insert_replace parks the new head at an internal
  node, then runs the same search.  The search may meet that head
  before its cell is in the list.  The replace audit did not check
  what the search then returns.  The insert audit rates the same shape
  likely safe.

### 9.3 What the plain path must do

- The lock take returns at once, but still fills the lock snapshot of
  the held word.  The release and retire records build their values
  from it.
- The take returns before its allocating step and before the cell
  take fault knob.  Both come after the op's records, and both can
  fail.
- A guard returns at once when the op has no descriptor.  It also
  returns at once when `ft_flip_txn_excludes_all` is true, as it is on
  an exclusive trie (`ft_txn_content_sw_ok`).  Otherwise it aborts.
  The plain path keeps one of the two true.
- The fault knobs and debug probes which fail an op after its records
  still fire on an exclusive trie today.  Each must do nothing there
  (§7).  The reports list them.

### 9.4 For the ops which come later

The survivor redirect of the count walk (ft-mutation-helpers.h)
assumes that back edges still hold their old values.  In remove, no
count walk crosses a slot which the op recorded earlier, so the
redirect is never taken.  Insert and replace were not checked for it.
Graft and the rekey were audited on 2026-12-16, and the other ops on
2026-12-17.  The audits of 2026-12-17 found that none of those ops takes
the redirect.  For the merge and the swap this is likely, not certain.

Graft (`cds_ft_graft`) was audited on 2026-12-16, at b68613a0.  Since
this change it takes the plain path when the destination is exclusive.
The report is ft-mythos/excl-audit/graft.md.
- Graft writes the source trie through the destination's transaction.
  The source is always exclusive, so the destination alone decides
  whether the op is plain.
- Every failure exit after the first record is a lock take which
  misses or cannot allocate, or a commit failure.  On the plain path
  the lock takes return at once and the commit cannot fail.  So no such
  exit is taken.  The audit rates five of the eight exits as likely
  gone, not certain.
- Every allocation already comes before the first record.
- The audit found no read of a recorded slot which expects its old
  value.  It rates the count walk as likely never redirected: no slot
  which graft stores early is the parent slot of a node the walk climbs.
- The root graft and a graft into a trie with rank state still raise
  the bulk gate.  On an exclusive destination the gate waits for no
  grace period and takes no mutex (see the end of this section).
- `cds_ft_merge` calls the same body when the destination point is
  empty and it takes the whole source.  So this audit covers that case
  of the merge.

The rekey (`cds_ft_rekey_graft` and `cds_ft_rekey_merge`) was audited
the same day.  The reports are rekey-graft.md and rekey-merge.md, in
the same directory.  At the audit, these exits came after its first
store, and on the plain path each would stop the process:
- refusals of a shape which the op could test before its first store;
- allocations which could move into the reserve;
- in `cds_ft_rekey_merge`, a fold check which always fails on the
  plain path (D1).

Both rekeys have taken the plain path on an exclusive trie since
2026-12-17.  They share one body, which has three arms.  When the
destination holds keys, `cds_ft_rekey_merge` merges the moved keys into
them (the merge arm), and `cds_ft_rekey_graft` refuses.  Otherwise the
source subtree is grafted at the destination: in place (the NOSPLIT
arm), or under a fresh cluster when the destination splits a compressed
run (the GLUE arm).

For the two graft arms:
- The shape refusals now come before the first store.  The fold and the
  source detach draw their nodes from the reserve, which stays filled
  until the detach ends.
- No allocation can fail after the first store.  On a plain txn the
  record reserve always succeeds, because there is no record set to
  size.  The GLUE arm's split build draws from the node reserve too.
  It can retire a node of the source, which is a store, and then
  allocate more nodes.  The audit missed this, and 50f96b25 allocated
  them from the arena.
- postsore-map.md, in the same directory, rates each other exit after
  the first store.  It rates most of them as likely unreachable, not
  certain.  It could not settle three -EDOM exits of the detach on the
  GLUE arm.  edomfuzz.c drove 1.6 million rekey grafts on shared tries,
  and none returned -EDOM.  If one fires on the plain path, the D2
  check stops the process.
- The twin test found one wrong read, which the audit missed.  The
  source detach must read the old parent of a child.  It finds the
  source's skip words through that child's parent field.  But the graft
  store re-parents this child before the detach.  On the engine, that
  edge is a record, which lands only at the op's last commit.  On the
  plain path, it was a store at once.  So the detach read the new
  parent, and refused after the first store.  Now the plain path holds
  these edges back until the detach is done (`hold_live` of struct
  ft_glue).
- The twin test runs rekey grafts on the exclusive twin and the shared
  one, and compares the two tries after every 64 ops.  They match:
  5854 rekey grafts succeeded on the exclusive twin, over the
  first 8 group modes.  Its red control (FT_RED_PLAIN_REKEY_LIVE_NOW) stores the
  edges at once again.  The test then stops on the D2 check.

For the merge arm, the first store is the copy of the node which holds
the publish slot, or the source detach when there is no such copy:
- The merge build and its wrap come before the first store, so they may
  still fail.
- On the plain path, these steps now run right after the build:
  - the edges of the ordered list are computed, when the moved keys
    interleave with the destination's.  This allocates, and it spells
    keys by walking up from the cells, so it must see the trie as it
    was before the move;
  - the list of the nodes which the merge adopts is made, for the rank
    walk.
- The copy and the source detach draw their nodes from the reserve.
- One shape refusal (-ENOTSUP) still comes after the first store.  No
  merge can reach it.  It needs the source key below the destination
  node, and the op refuses two keys where one is a prefix of the other.
- Two checks in `ft_rekey_graft_simple_attempt` still come after the
  detach.  They refuse when the detach did not make the copy which a
  lookup relies on.  Neither can fire:
  - the detach is told never to edit in place.  So a source junction
    which keeps a child is copied, or collapsed into a run, and one left
    childless is reported as an orphan.  The detach always reports
    something, which is what the first check asks;
  - the second check is for a junction which also holds the
    destination's child.  It keeps that child, so it is always copied or
    collapsed, and that copy takes the announced publish.

  A search agrees.  It ran every rekey merge on every set of two to four
  keys, of up to 3 bytes over three letters, and of up to 5 bytes over
  two letters.  It also ran random sets of up to 60 keys.  That is 2.8
  billion rekeys on an exclusive trie, in 6 group modes and 3 builds
  (default, no compression, no skip-compression), and neither check
  fired.  If one does, the D2 check stops the process.
- A temporary probe reported each allocation between the first store and
  the commit, over the twin test.  Two are left.  One is the hash index
  of the glue's fences (ft_glue_fidx_sync).  When it cannot grow, the
  lookup scans the list instead, so the op does not fail.  The other is
  a list in the rank walk (ft_rank_restate_note).  Only debug builds make
  it, and they stop the process when it cannot grow.
- The twin test now also runs rekey merges, and it has four more group
  modes, with an uncounted depth of 2.  35950 rekey merges succeeded on
  the exclusive twin, and the two tries match.  The red control was a
  hand edit: the copy looks at the announced publish only when the txn
  has a record set, as before.  The test then stops on the D2 check.
- `test_plain_bulk_oom` runs `cds_ft_graft` and the two rekeys on an
  exclusive trie.  It fails each node allocation of an op in turn.  For
  a rekey merge, it also fails the list of adopted nodes.  A run which
  fails must leave the trie unchanged.  The other allocations, such as
  the edges of the ordered list, have no fault knob.  Without the
  reserve in the split build, the test stops on the D2 check.

On an exclusive trie, the bulk gate now takes no mutex and waits for no
grace period.  The op still stores the gate's words and bumps its
generation.  So an iterator positioned before the op finds that its
position is stale.  A rekey also frees the old top of the source at once
now.  Before, it used the compactor's free, which then deferred even on
an exclusive trie.

`test_plain_no_wait` checks this for every mutation op.  Its group uses a
copy of the RCU flavor which counts each grace period, barrier, poll and
deferred free.  No op on an exclusive trie makes any.  The test does not
count `cds_ft_compact_begin`.  It flushes the slab caches of the group,
and so hands their batches to call_rcu.  These batches can hold frees
which a shared trie of the group deferred.

The remaining ops were audited on 2026-12-17, at 18a4bcd3, and have taken
the plain path since: `cds_ft_remove_all`, `cds_ft_detach`,
`cds_ft_graft_swap`, `cds_ft_merge`, `cds_ft_merge_at` and compaction.  The
reports are remove-all-detach.md, graft-swap.md, merge.md and compact.md,
in the same directory.
- `remove_all`, the detach and `graft_swap` needed no change of order.
- A merge commits twice: the source side, then the destination.  Its
  source is always exclusive, but the op is plain only when the
  destination is exclusive too.
- When the destination holds keys under the merge point, the merge made
  one allocation after the source side: the list of the nodes it adopts.
  On failure, it went on without the list.  It now makes the list before
  the source side, on every trie, and reports the failure.
- When the destination point is empty and the source key is not, the
  merge builds its attach before it unlinks the source, because the
  unlink can fail.  On the plain path that build stores into the
  destination.  So it runs after the unlink there.  If it fails, the op
  already owns the moved keys, and it builds the attach again.
- Compaction commits once per object it moves.  A step which runs out of
  memory leaves a valid trie, and the next step goes on from the same
  key, as on a shared trie.

The tests of the point ops, the graft and the rekeys now cover these
ops too:
- `test_plain_twin` runs every op on the exclusive twin and the shared
  one.  It also compares the second trie which a detach, a swap or a
  merge leaves;
- `test_plain_bulk_oom` fails each node allocation of each bulk op and of
  a compaction pass;
- these two tests and `test_plain_no_wait` count the live nodes and
  cells of the group before the first op, and after both tries are
  emptied.

That count found two leaks, on shared tries as well:
- `cds_ft_graft_swap` with an empty trie, when the key ended inside a
  compressed run: the run was never freed;
- `cds_ft_rekey_merge` with the ordered list off, when a moved key was
  already in the destination: the cell of the moved key was never freed.

A build which overwrites each freed node (FT_IMMEDIATE_FREE) found two
reads of a freed node.  One is in a debug check of the merge.  The other
is in the rekey: it read the metadata of the old top of the source to
decide who frees it, after the glue could have freed it.  Both reads now
come before the first free.

The allocation probe was run again, over all the ops.  Between the first
store of an op and its end, it found no new allocation whose failure
matters.  One such allocation is in a free: it can create a slab cache.
When it cannot, it gives the slot to the arena, and the op goes on.

### 9.5 Not covered

These parts were read by grep only:
- the re-parent sweep of recompaction;
- the lock-take internals;
- part of the remove body;
- several record helpers.

Each report lists its own gaps.
