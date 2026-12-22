# Fractal Trie: graft as a point operation

Status: design, 2026-12-14.  Questions settled by Mathieu the same day
(§7).  Nothing is implemented.
Base: ft/unpub-free-audit at 4f7655d8.

## 1. The problem

`cds_ft_graft` moves the whole content of an exclusive source trie under
one key of a destination trie.  `cds_ft_graft_swap` exchanges the
subtrie under one key with the content of another trie.

Both raise the bulk gate on the destination (ft-graft.h:4311 and 4634).
The gate costs every user of the destination, not only the graft:

- it waits for a grace period before the graft starts;
- while it is raised, every point writer of the destination takes the
  FT-wide lock, so the point writers run one at a time.

The use case is a zone update.  A zone is the set of keys under one
prefix, such as the names of one DNS zone.  The application detaches
the zone, rebuilds it in a private trie and grafts it back.  Point
writers keep updating other zones of the destination meanwhile.  The
graft point is empty when the zone is grafted back, and the graft only
changes a few words near one key, as a point insert does.

In the zone_update rig (1M background keys, single runs, 2337c5db), a
detach + graft took 64 to 124 us per op, the gate wait included.  The
share of the gate was not measured.

## 2. Goal

Run graft as a point operation on a destination with fine locking:

- no bulk gate and no FT-wide lock;
- the same locks a point insert takes on the same words;
- the destination's point writers keep running beside it.

Readers see what they see today: nothing, then the whole source
subtrie, in one commit.  The read side does not change.

graft_swap gets the same path when the destination has nothing under
the key (D6).

## 3. What the gate gives the graft today

The graft point has two shapes:

- NOSPLIT: the key ends on a byte of an inner node {p};
- GLUE: the key diverges inside a compressed node CN, which must be
  split.

The graft relies on the gate in six places.  Each needs a replacement
before the gate can go.

1. **No peer writer.**  Graft's writer scope takes the FT-wide lock while
   the gate is raised (fractal-trie-internal.h:4857).  So every retry
   exit treats contention as impossible and aborts the process
   (`ft_bulk_retry_check`, ft-graft.h:66).

2. **Occupancy is decided without a lock.**  `ft_graft_build` and
   the NOSPLIT prepare (`ft_store_at_graft_point_prepare`) decide
   "the graft point is empty" on an unlocked descent.  The NOSPLIT
   reserve then locks {p} and recompacts it.  Under the gate no peer
   can fill the slot.  Without it, a point insert can fill it between
   the descent and the lock.  The recompaction already refuses that
   case, so NOSPLIT needs no new check (D2).  Its "Fenced ADD" check
   (`ft_node_recompact`) finds the peer's child at the reserved byte
   under the lock, and returns -EAGAIN.

3. **The source is swapped before the last check.**  With the ordered
   list off, the source retire is fused into the attach commit
   (`src_swap_fused`, ft-graft.h:3862).  With the list on, the source
   root is detached before the attach commit.  A failed attach then
   undoes the swap (`ft_graft_unswap_src`).  A POPULATED result after
   the swap is not undone: it only asserts (ft-graft.h:3251).  Under
   the gate no peer fills the graft point, so this case cannot happen.
   Without the gate, a release build would return POPULATED with the
   source content already detached.  The API promises that a failure
   leaves the source unchanged.

4. **Rank counts are walked with no lock context.**  The graft records
   its count walk with `ft_flip_txn_record_count_parent` and no lock.
   That is allowed only because `ft_flip_txn_excludes_all` returns true
   for the owner of the bulk window (ft-mutation-helpers.h:9411).  A
   point insert locks the count chain (ft-insert.h:528, 780).  On a
   group whose ranks are not counted, the graft also runs
   `ft_rank_restate_walk`.  That walk grows with the size of the moved
   subtrie.

5. **`max_used_key_len` is raised by a plain store after the commit**
   (ft-graft.h:4249).  A point insert calls `ft_raise_max_used_key_len`
   before its commit (ft-insert.h:4332).  Without the gate, a peer
   insert can raise the hint between the graft's load and its store.
   The smaller value then lands last, and the hint under-states a key
   which the trie holds.  The rekey and graft overflow checks trust the
   hint.  The grafted keys would also be visible before the hint covers
   them.

6. **The GLUE split locks less than an insert's split.**  Both fence CN
   before they read the split plan.  The insert takes {CN, P, CN's
   internal child}, all or none.  It also guards CN.parent == P
   (ft-insert.h:1259-1330).  The graft build takes CN alone.  It fences
   the publish parent later, separately (ft-graft.h:3712), and takes no
   child lock.  Under the gate no peer changes P or the child in
   between.  Without it, a peer can recompact P or the child after the
   graft fenced CN.  The insert's lock set and guard exist to refuse
   that case.

One part needs no change.  The ordered-list splice already takes a
fixed set of at most six words (`ft_cell_lockset_take`), whatever the
size of the subtrie.  It checks `pred->next == succ` again under those
locks.

## 4. Design

### D1. The op bracket

Each attempt runs as a point op of the destination:

- `ft_op_begin` and its read section, from the descent to the commit;
- the destination's normal writer scope, so a FINE trie takes no
  FT-wide lock;
- the source stays exclusive, as today.  No reader can reach it, so its
  replaced nodes are freed at once, with no grace period.  The
  destination nodes which the graft replaces are freed after a grace
  period, as a point insert frees them.

A retry exit becomes a real retry, as for a point insert.  It goes
through the same escalation to the lane.  `ft_bulk_retry_check` lets it
retry on a shared FINE trie, where point peers can run.

### D2. Check the plan again under the lock

The descent reads the graft point with no lock.  So the graft checks what
it read again, under the lock which protects it.  It holds that lock until
the commit.  P is the node which holds the slot the graft publishes into.

- **NOSPLIT, a free byte:** the key ends on a free byte of {p}.  The
  reserve recompacts {p} under the lock of {p}.  It refuses an occupied
  byte, and the graft retries.  A debug assertion after the reserve checks
  that the slot is empty.
- **NOSPLIT, below a leaf:** the key runs past a leaf L.  For example, the
  trie holds "ab" and the graft point is "abc".  The graft builds a
  branch, moves L under it, and publishes the branch in the slot of L.
  This shape has no reserve, so it needs its own check.  The graft locks
  P, then checks that the slot still holds L.  An insert below L can have
  moved L under another branch.  A remove or a replace can have taken L
  out.  The graft then retries.
- **GLUE:** the build locks CN before it reads its plan.  The publish
  locks P.

In the last two shapes, P can be compressed, and its slot in the
grandparent can hold the skip form.  The commit then rewrites that slot
too, so the graft also holds the grandparent.

When the graft point is occupied, the answer is POPULATED, and it needs no
lock.  The key then ends inside a compressed node, on an inner node or on
a leaf.  The descent read that content inside the graft.  A refusal
changes nothing, so POPULATED is linearizable at that read.

A refusal before the commit leaves both tries as they were.  A stale
descent (a peer split or recompacted a node on the path) retries.  The
retry can meet another shape, so it keeps nothing from the attempt before.

### D3. One commit publishes the destination and retires the source

The source is detached in the same commit which publishes it into the
destination, in both list modes.  List off does this today.  List on
moves from swap-then-undo to the fused commit.  So no refusal can come
after the source changed, and the post-swap POPULATED case goes away.

### D4. Rank counts

A point insert takes the locks of its count chain before its splice
(ft-insert.h:528).  The graft takes the same locks on its parents, and
records its count walk with that lock context.  The walk is bounded by
the key length.

A group whose ranks are not counted needs `ft_rank_restate_walk`, whose
cost grows with the moved subtrie.  Such grafts keep the bulk path.

### D5. `max_used_key_len`

Call `ft_raise_max_used_key_len` before the commit, as a point insert
does.

### D6. graft_swap

A keyed `cds_ft_graft_swap` into a trie without rank state first runs
the keyed graft, without the gate.  When nothing is under the key, a
swap leaves the source empty, as a graft does.  So the graft is the
whole swap.  The graft checks under its locks that nothing is there
(D2).  Otherwise it refuses with POPULATED before it publishes
anything.  The swap then raises the gate and takes the bulk path, from
the state the caller passed in.  The root-level swap raises the gate
first, as today.  So does a swap into a trie with rank state.
A keyed swap with an empty source skips the graft and takes the bulk
path.  A graft of an empty source returns at once, without looking
under the key.  So it would leave the content under the key in place.

On every path the source ends exclusive.  It was exclusive on entry.
The graft path leaves it empty.  The bulk paths wait for the readers
of the destination to leave the displaced content.  Only then do they
move that content into the source.

### D7. What stays on the bulk path

- the root-level graft (`key_len == 0`).  It replaces the whole root.
  Its emptiness fence does not cover `external_nodes`, which a point
  insert parks on the root with no lock
  (ft-mutation-helpers.h:16562-16577).  Today the gate keeps that insert
  out;
- a trie with rank state: uncounted depth, dynamic mode or root split
  (D4);
- graft_swap at the root, into a trie with rank state, or into a target
  which is not empty (D6).

### D8. The caller's contract

The paths of D7 still wait for a grace period.  So graft keeps the
contract of a bulk op: it must not be called from inside a read-side
section.  The header text which describes graft as serialized on the
FT-wide lock (include/urcu/fractal-trie.h:1993-2002 and 2106-2128) is
updated in the same series.

## 5. Tests

Red tests, one per new check.  Each has a red control: the build with
that check removed must fail the test.

`test_graft_point_window` (ft_unit, fault-inject builds) covers all
four cases.  A test hook parks the graft between an unlocked read and
its lock, while a point insert changes the destination.  Every case
runs with the ordered list on and off, and must retry at least once.

1. NOSPLIT fill (D2).  A point insert fills the graft point just before
   the reserve takes its locks, or fills it and relocates {p}.
   Expected: POPULATED, the source unchanged, the destination holds the
   insert's key.  Red control: without the "Fenced ADD" check of
   `ft_node_recompact`, the copy stores into the occupied byte.  The
   assertion of `ft_popcount_1l_node_set_nth` then stops the process.
2. GLUE lock set (D2).  A point insert splits CN, or relocates P,
   between the graft's descent and its fences.  Expected: the graft
   retries and succeeds, and every key of both is present.  Red
   controls: remove the CN fence or the fence of P.  The commit then
   records a word which the graft does not hold.
   `ft_flip_txn_licensed()` refuses that record, and
   `ft_flip_txn_unlicensed_abort()` stops the process.
3. graft_swap fallback (D6).  The target fills before the lock, as in
   case 1.  Expected: the swap falls back to the bulk path.  The
   insert's key ends in the source, and the original keys of the source
   end in the destination.  Red control: a swap which returns the
   graft's POPULATED, with no fallback, fails the test.
4. List on (D3).  A POPULATED graft with the list on leaves the source
   as it was.  There is no red control: the swap-then-undo code is
   gone.

An ft_inv oracle runs FINE point writers on the destination while
grafts run.  It checks every key and the rank counts after each round,
with the list and the ranks on and off.  The current
`inv_concurrent_point_vs_bulk_graft` (test_urcu_ft_inv.c:10146) runs
with the list and the ranks off.  Its red control, with the gate's lock
elevation removed, stayed green in all 6 runs.

The new ft_unit tests also run on the feature-off gate trees.

## 6. Measurements

Interleaved A/B on the same node, the base being the commit before:

- detach + graft latency, with and without point writers on the
  destination;
- point writer throughput on the destination while grafts run;
- point writer throughput with no grafts (expected: no change).

## 7. Decided (Mathieu, 2026-12-14)

- Groups whose ranks are not counted keep the bulk path for graft.
- The root-level graft keeps the bulk path.
- A point graft retries like a point insert and escalates to the lane.
- With the list on, the source is retired in the attach commit (D3).
