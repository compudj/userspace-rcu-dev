# Plain-store updates on an exclusive trie

Status: design note, for review.  No code yet.  Base: c4dd84e1.
Rule settled by Mathieu on 2026-12-15 (§3).

## 1. The problem

An exclusive trie has one writer and no readers
(`cds_ft_make_exclusive`).  The library uses this today in a few
places:
- the writer scope skips the FT-wide writer lock;
- a freed node goes back to the allocator at once, with no grace
  period.  Compaction is the exception: its steps still defer their
  frees (ft-compact.h);
- the legacy exclusive-only in-place tier
  (`ft_in_place_insert_excl_ok`, ft-helpers.h) lets the build-path
  `ft_node_set_nth` store into a live node without a lock;
- compaction takes no node lock (`fine = ft->lock_fine &&
  !ft->exclusive`, ft-compact.h).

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
  grace period.  Most frees already are; compaction's are not yet (D1);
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
   at once.  Compaction already skips its node locks there.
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
  fold reads it.  What a fold would then read wrongly is not known yet.
  Check each fold before the rekey is adapted.
- Compaction defers its frees even on an exclusive trie today, because
  its walk keeps reading nodes it has just unpublished (ft-compact.h).
  On the plain path, it frees such a node once the walk has left it,
  not after a grace period.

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
  path.  It will be removed once the plain path covers its site (Q4).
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
  `ft_node_set_nth`, the one site which uses it.
