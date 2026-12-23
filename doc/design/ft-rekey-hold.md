# Fractal Trie: rekey hold

Status: implemented, 2026-12-22.  The hold is in
`src/fractal-trie/ft-rekey-hold.h`, and the rank queries are in
`src/fractal-trie/ft-ordered-query.h`.  The lookups use the same check: see the
end of section 7.

**The goal: the rank queries are lock-free.**  They take no lock, wait for no
other thread, and do not return `CDS_FT_STATUS_BUSY_ERROR`.  Section 7 names one
exception, an option which is off by default.  A try fails only
if another operation made progress.

## 1. The problem

A rekey moves keys while readers run.  A reader which it disturbs tries
again.  This leaves two gaps.

- **A reader can fail many times.**  Rekeys which run back to back can make a
  rank query start over again and again.  Its read-side critical section then
  stays open.  The FT-wide lock would stop the rekeys, but it stops more than
  them: the point writers while a move gate is up, and every writer of a COARSE
  trie.  If the reader is preempted under that lock, they all wait for it.
- **A retry covers one call.**  A scan makes many calls to `cds_ft_next()`.
  A rekey between two of them can move a key from ahead of the scan to
  behind it.  The scan then misses the key.  A move the other way makes the
  scan return the key twice.

A *hold* closes both.  A reader takes it, and new rekeys then wait until the
reader releases it.  The other writers do not wait.

Lock freedom does not need the hold: section 7 gets it from the way a try is
checked.  The hold adds a bound on the tries which rekeys can spoil, and it
covers a scan.

## 2. The API

```c
struct cds_ft_rekey_hold;	/* on the caller's stack */

void cds_ft_rekey_hold(struct cds_ft *ft, struct cds_ft_rekey_hold *h);
void cds_ft_rekey_hold_sync(struct cds_ft *ft, struct cds_ft_rekey_hold *h);
void cds_ft_rekey_release(struct cds_ft *ft, struct cds_ft_rekey_hold *h);
```

- `cds_ft_rekey_hold()` never waits, so it may be called inside a read-side
  critical section.  **A few rekeys can still commit after it returns**: at
  most `CAP`, which is 8 (`FT_REKEY_HOLD_CAP`).
- After `cds_ft_rekey_hold_sync()` returns, no rekey commits until the
  release.  It can wait, so it must be called outside of a read-side
  critical section.  It suits a scan.
- A hold may span several read-side critical sections.

The first call cannot promise what the second one does.  A rekey which
already has its slot may be waiting for a grace period, and so for the
caller's own critical section.  Waiting for that rekey would deadlock.

## 3. The algorithm

It has two entries: a rekey which waits for holds flips the current one.  A queue
and slots handle many concurrent rekeys.

State, per trie:

- `cnt[2]`: the number of holds in each entry;
- `cur`: the current entry, where new holds go;
- `turn`: a FIFO mutex.  Its owner is the rekey whose turn it is;
- `used`: the number of rekeys which have a slot;
- `granted`: the slots which are granted and not taken yet.

```
hold:      i = cur;  cnt[i]++;  h->i = i
release:   cnt[h->i]--;  wake the rekey which waits for it

rekey:
   lock(turn)
   if granted > 0:
           granted--;  used++			/* take a granted slot */
   else:
           wait until used < CAP
           if cnt[0] == 0 and cnt[1] == 0:
                   used++				/* no hold */
           else:
                   wait until used == 0			(a)
                   wait until cnt[!cur] == 0		(b)
                   cur = !cur				/* the flip */
                   wait until cnt[!cur] == 0		(c)
                   granted = CAP - 1;  used++
   unlock(turn)
   raise the move gate, and run the rekey as today
   used--;  wake every thread which waits for it	/* on every exit */
```

The rekey waits before the move gate, with no lock but `turn`.  Once it has
its slot, it never backs out because of a hold.

It waits offline for a QSBR flavor, from `lock(turn)` on.  A rekey which has
a slot can wait for a grace period.  A thread which waits online for that
slot would block the grace period, and both would hang.  For the same
reason, check first that the caller is not in a read-side critical section.

**Why two entries.**  With one counter, holds which overlap keep it above 0
forever, and the rekey starves.  After the flip, new holds go to the other
entry.  The old entry only gets the holds of readers which had already
loaded `cur`, at most one per thread.  So (c) ends once the holds end.

**Why a hold sees at most `CAP` commits.**  A commit needs a slot.  At most
`CAP` slots are in use or granted at any time.  Take a hold which starts:

- before (a) ends, or with no rekey waiting for holds.  It sees the commits
  of the slots in use or granted at that time.  The next rekey which wants a
  new slot waits for the hold, at (b) or (c);
- after (a), in the new entry.  No slot is in use then.  So it sees the next
  batch only, and the rekey after that batch waits for it.

**The order of (a), (b) and the flip matters.**  Suppose that a rekey waits
for the used slots after (b).  A hold can start between the two.  An older
rekey then commits beside it, and frees its slot.  The hold sees this commit,
and then a full batch.

## 4. Many concurrent rekeys

- **Order.**  Rekeys get their slots in the order of their arrival.  A new
  one cannot take the slot which another one waits for.
- **Readers.**  The number of rekey threads does not change what a hold
  sees.
- **Throughput under holds.**  If holds of duration H always overlap, one
  flip takes about H, and lets `CAP` rekeys commit.  With 64 rekeys,
  H = 1 ms and `CAP` = 8, that is 8 flips.  The last rekey ends after about
  11 ms, if a grace period takes 200 us and a commit 20 us.  These two
  figures are assumed.
- **Other writers.**  Rekeys which queue have no gate up.  So inserts and
  removes stay on their fast path, and grafts and merges go on.
- **Threads which wake up.**  Among the rekeys, only the owner of `turn` sleeps
  on the counters.  Callers of `cds_ft_rekey_hold_sync()` can sleep there too.  A
  wake-up wakes all of them, and each one checks its counter again.

**The cost without holds.**  Each rekey takes `turn` for a short time, and
reads the two counters.  `CAP` also limits how many rekeys run at once.  The
commits themselves already run one at a time, under `@bulk_lock`.

The table gives the rekeys per second of all threads together, with no hold.
Each thread moves its own subtree, of 256 keys or of 4 keys.  "None" is the
library without the hold code.

| keys, threads | none | `CAP` 4 | `CAP` 8 | `CAP` 16 | `CAP` 64 |
|---|---|---|---|---|---|
| 256 keys, 8 threads | 2139 | 2912 | 2138 | 2141 | 2146 |
| 256 keys, 16 threads | 1995 | 2857 | 2009 | 1986 | 1983 |
| 256 keys, 64 threads | 1962 | 2731 | 2280 | 1968 | 1952 |
| 4 keys, 16 threads | 42155 | 42349 | 41650 | 42837 | 40162 |
| 4 keys, 64 threads | 12301 | 17422 | 18317 | 23225 | 12629 |

- With 64 threads or fewer, `CAP` 64 is no limit.  Its rate is within 5%
  of the library without the hold code, so the cost of `turn` and of the
  counters is small.  The gains come from the limit.
- `CAP` 8 is not measurably slower than no hold code in any row.
- No value is the best in every row: 4 is for the moves of 256 keys, and 16 for
  those of 4 keys with 64 threads.  The reason is not known.
- 4 is close to a sharp drop.  With 256 keys, the rate falls by a quarter
  between `CAP` 5 and 6 with 8 threads, and between 4 and 5 with 64 threads.

With holds which always overlap, 32 threads and 256 keys, `CAP` 4, 8 and 16 are
within 5% of each other.

These are medians of 5 or 7 runs of 3 seconds, on 64 cores of an AMD machine
with 192 cores.  The build is `-O2 -DNDEBUG -march=native`, with fine writer
locking and the QSBR flavor.

**What has no bound.**  The library cannot limit how long an application
keeps a hold.  Every rekey of the trie waits for it.  A rekey which will be
refused, because its destination is populated for example, waits too.

## 5. cds_ft_rekey_hold_sync()

```
lock(turn)
granted = 0				/* take back the unused slots */
i = cur;  cnt[i]++;  h->i = i
unlock(turn)
wait until used == 0
```

It takes its turn among the rekeys.  So a stream of these calls cannot
starve the rekeys, nor the reverse.  Taking back the unused slots matters:
if no other rekey comes, nothing else uses them up.  The caller waits
offline, as a rekey does.

It can wait for the holds of other readers: a rekey ahead of it in the queue
waits for them first.  Two long scans then run one after the other if a rekey
is queued between them.

## 6. Rules for the application

**A rekey waits for the holds of its trie.  Do not call it if this wait would
keep a hold from being released.**  This is a deadlock.  It is like a call to
`synchronize_rcu()` inside a read-side critical section.
`cds_ft_rekey_hold_sync()` can wait for the holds too, and has the same rule.

The rule forbids:

1. a rekey, or `cds_ft_rekey_hold_sync()`, by a thread which has a hold, on any
   trie.  On the same trie, it could wait for its own hold.  With two tries, two
   threads could wait for each other.  The library counts the holds of each
   thread, and stops the process on such a call;
2. under a hold, a wait for a thread which may be in one of these calls;
3. under a hold, a wait for a lock which another thread may own while it is in
   one of these calls.  With external writer synchronization, the application's
   writer lock is such a lock.  So a thread which has a hold must not take
   it.

Before `cds_ft_destroy()` and `cds_ft_make_exclusive()`, every
`cds_ft_rekey_release()` must have returned.

**There is only one kind of hold.**  A query which takes a hold (section 7)
takes the same one as the application.  It cannot break the rule: it releases
the hold before it returns, and it waits for nobody.

**External writer synchronization.**  Nothing is different.  The rekey waits
under the application's writer lock, so its wait delays the other updates of the
application.  For the holds of the queries, this wait is about as long as one
query, or longer if the reader is preempted.  `cds_ft_rekey_hold_sync()` does not
need the application's lock.

## 7. The rank queries

The rank queries are `cds_ft_lookup_nth()`, `cds_ft_lookup_nth_last()`,
`cds_ft_iter_skip_forward()`, `cds_ft_iter_skip_reverse()`,
`cds_ft_count_keys()` and `cds_ft_count_keys_prefix()`.  A count is one
pass, with or without rank stats.  With the root split counter,
`cds_ft_count_keys()` does not check the move count.

With rank stats, a query descends by the key counts.  One descent is a *pass*.
Without rank stats, it does a *walk*: a first lookup, then one step per key.  A
*try* is one attempt at the whole query.  During a move, a try is one
pass or one walk.

**Why the count changes in the commit.**  A count which is odd during a commit,
as in a seqlock, would make the query wait: no try could start until the commit
ends.  If the rekey thread is preempted there, the query could not end.

**The move count.**  A rekey changes the trie in one commit, with one flip of a
selector (`<urcu/rcu-txn-sw.h>`).  Each trie gets a word, the move count.  The
rekey records one more edge in that same commit: the move count goes from `m`
to `m + 2`.  So the count changes at the same instant as the keys move.  It is
always even: bit 0 set means that the word holds a proxy, which the reader must
resolve.

```
try:   c1 = load(move_count)		/* resolved, acquire */
       run one pass, or one walk
       read barrier
       c2 = load(move_count)		/* resolved */
       if c1 != c2:  a rekey committed during this try; try again
       if the pass or a step is torn:  another bulk op did it; try again
       return the result
```

- **No wait.**  While a commit is under way, the count still has one definite
  value: the old one before the flip, the new one after it.  A rekey thread can
  stop at any step, and the query still ends.  This also holds for a signal
  handler which interrupted the rekey thread.
- **Lock freedom.**  The count differs only if a rekey committed during the
  try.
- **One pass is enough.**  A pass which the count accepts needs no second pass to
  compare with.

**After some failed tries, the query takes a hold.**  It then tries again until
a try succeeds, and releases the hold.  A rekey can spoil a try only with a
commit during that try.  So rekeys can spoil at most `CAP` tries under the hold.
Other writers can spoil more.

**Other writers.**  Inserts, removes and other bulk ops do not change the move
count, and a hold does not stop them.  They can still delay a query:

- a pass can run short: a writer removes keys from a subtree after the pass
  chose it by its count.  The pass then starts again;
- any bulk op can make a step start again from the root, or tear it.

Each time, another writer made progress, so the query stays lock-free.  But a
hold puts no bound on these.

**A pass which runs short** starts again, with no cap.  With a cap, the query
would return `NOT_FOUND` for a rank which exists.  A pass runs short again only if
a writer committed again during it, so the query is still lock-free.  Writers must
change the keys and their counts in one commit: see A RANK PASS WHICH RAN SHORT in
`ft-ordered-query.h`.

**Rules for the code.**

- *Read the move count only with `ft_move_count_read()`*, which resolves the
  proxy.  With plain loads, a try which crosses the flip could read the same
  proxy twice, and pass its check.
- *A walk which ends early fails its try* (`ft_rank_walk_steps()`).  This does
  not depend on the last check of the count.
- *A pass which cannot go on tears its witness* (`FT_INEQ_CLIMB_TORN`,
  `FT_RANK_PASS_TORN`).  Another bulk op can cause this, with no change of the
  count.  So the query checks the witness too, not only the count.
- *A pass which runs short starts again* (`FT_RANK_PASS_RAN_SHORT`).  If the
  count changed, it tears its witness instead.
- *The rekey loads and records the count under the writer exclusion*, in the
  attempt which commits.
- *A debug build checks that the commit of a rekey records the count*, in
  `ft_flip_txn_commit()`.

**The exception: promotion by readers.**  With
`cds_ft_group_attr_set_rank_reader_promote()`, a query can promote a node after
it has its result.  It takes the writers' lane with one try.  But its release of
the lane can wait for a thread which is preempted (see READER PROMOTION in
`ft-mutation-helpers.h`).  The option is off by default.  Its documentation
says that the rank queries are then not lock-free.

**The API.**  A rank query never returns
`CDS_FT_STATUS_BUSY_ERROR`.  `cds_ft_group_attr_set_rekey_hold_tries()` sets the
number of failed tries before the query takes a hold.  The default is 3, with
every writer synchronization.

**The lookups.**  The lookups by key, the range lookups, `cds_ft_next()` and
`cds_ft_prev()` check the move count and take a hold in the same way
(`ft_lookup_in_tries()`, `ft_ineq_in_tries()`).

They used to descend twice, and to start over if the two descents visited
different nodes.  This had two costs:

- *Point writers could starve a lookup.*  A writer which replaced a node on the
  path made the two descents differ.  The rekey waits for the lookup's
  read-side critical section before it lowers its gate.  So the lookup could
  try again for as long as such writes went on.  With external writer
  synchronization, this was true without any rekey.
- *Two descents for each lookup*, always, with external writer synchronization.

One thread, 1 million random keys of 8 bytes, ns per operation, with no rekey
running:

| trie | operation | two descents | move count |
|---|---|---|---|
| external sync | lookup by key | 561 | 393 |
| external sync | `cds_ft_lookup_ge()` | 618 | 484 |
| external sync | `cds_ft_next()` | 551 | 445 |
| fine writer locks | lookup by key | 283 | 282 |
| fine writer locks | `cds_ft_lookup_ge()` | 470 | 463 |
| fine writer locks | `cds_ft_next()` | 24 | 24 |

These are medians of 7 runs of 3 seconds, on the machine of section 4.  With
external writer synchronization, `cds_ft_next()` still descends from the root at
each step.

With the move count, a rekey anywhere in the trie fails a try.  Two descents
failed only if the rekey changed their path.  So more rekeys can disturb a
lookup than before, but the hold bounds how many.

**`cds_ft_node_get_key()` and `cds_ft_cell_get_key()`** use the same check
when they read the key from the trie.  They walk up from the ordered cell of the
key.  Only a rekey can tear this walk.  Every other operation keeps the key bytes
which a node spells, as long as readers can reach the node.  So a graft, a merge
or a detach records no count, and waits for no hold.

The count does not catch two rekeys which both commit before the walk.  The
first one retires the cell, which keeps its old parent.  The second one moves a
node above that parent.  A walk from the retired cell then spells a key which
never existed, and the count does not change during it.  A second check catches
this: after the walk, the cell must still hold a key.  Both checks are needed
(`FT-get-key-frozen` in `doc/litmus/`).

A detach or a `cds_ft_graft_swap()` takes nodes out of the trie, then waits for
the readers.  In between, these calls still return the last key of such a node.
The walk cannot see the unlink: only a descent from the root could.

## 8. Memory ordering

| ordering | without it | test in `doc/litmus/` |
|---|---|---|
| full barrier after `cnt[i]++`, and in the rekey before its first read of `cnt`, after its read of `used` | a rekey finds the slot of an earlier one free, and misses a hold which that one's commit overlaps | `FT-rekey-hold+seen` |
| `used--` is a release, and so is the flip | a hold in the new entry overlaps a commit whose slot was already free at (a) | `FT-rekey-hold+slots` |
| `cnt[i]--` is a release, and its read an acquire | a read under the hold sees a commit which waited for the release | `FT-rekey-hold+release` |
| full barrier between `cnt[i]--` and the check for a waiter, and in the waiter before it looks again | the rekey sleeps, and nobody wakes it | `FT-rekey-hold+wake` |
| the same for `used--` | the rekey at (a), or `cds_ft_rekey_hold_sync()`, sleeps, and nobody wakes it | `FT-rekey-hold+usedwake` |
| the first read of the move count is an acquire | a try reads one slot from before a flip and one from after it, and accepts them | `FT-move-count`, `FT-move-count+two` |
| read barrier before the second read of the move count | the same | the same tests |
| both of the above | a lookup reads the old top of a moved subtree, then a key inserted below it after the move, and accepts them | `FT-move-count+insert` |
| the first read of the move count is an acquire, or a read barrier between the up-walk and the check of its cell | a walk reads the second of two rekeys, and still finds the cell which the first one retired | `FT-get-key-frozen` |

`cds_ft_rekey_hold_sync()` also reads `used` with an acquire, so that the
scan sees the last commits whole.

Each test comes with one or two controls which weaken an ordering.  herd7
then finds the bad outcome.

## 9. What is checked, and what is not

`doc/spin/rekey-hold/run.sh` checks sections 3, 5, 6 and the move count of
section 7 with Spin.  It takes a few minutes.

| property | configurations |
|---|---|
| a hold sees at most `CAP` commits | 2 readers with 2 rekeys (`CAP` 1), 3 rekeys (`CAP` 1, 2, 3) and 4 rekeys (`CAP` 2); 3 readers with 2 rekeys (`CAP` 2) |
| the same, and no commit after `cds_ft_rekey_hold_sync()` | 1 reader, 1 such call, 2 rekeys (`CAP` 2) |
| a rekey ends, if every hold ends | 2 readers with 2 rekeys (`CAP` 1, 2) and 3 rekeys (`CAP` 2); 1 reader, 1 `hold_sync` and 2 rekeys (`CAP` 2) |
| `cds_ft_rekey_hold_sync()` ends | 1 reader, 1 such call, 2 rekeys (`CAP` 2) |
| the first four properties, with each rekey under a lock of the application | 2 readers with 2 and 3 rekeys (`CAP` 2); 1 reader, 1 `hold_sync` and 2 rekeys (`CAP` 2) |
| if the move count is the same, the try saw every slot at the same version, and ran to its end.  If a try fails, a rekey committed during it.  The rekey thread can stop at any step | 1 query, 2 slots, 3 commits; 1 query, 3 slots, 4 commits; 2 queries, 2 slots, 3 commits |

`hold-wake.pml` checks the wake-ups: a waiter reads its count, then sleeps on a
futex word in a separate step.

Seventeen controls break the algorithm in one place each, or a rule of section 6.
Spin finds each of them.

Not covered:

- the grace period of the move gate, and QSBR;
- the rest of section 7: the changes in the pass, the other writers, and the
  bound of `CAP` tries.  The bound follows from two checked properties: a hold
  sees at most `CAP` commits, and a rekey spoils
  a try only if it commits during it;
- the rule that a rekey changes nothing which a reader can see outside of its
  one commit.  The comment THE INVARIANT, above the call
  of `ft_move_count_record()` in `ft-rekey.h`, states it.  Debug checks cover a part of it.  Some direct stores
  were only checked by reading.

## 10. Tests

In `test_urcu_ft_unit.c`:

- `test_rekey_hold_scan`: a scan under a hold returns each key once.  The same
  scan without one misses or repeats keys;
- `test_rekey_hold_keeps_rekeys_away`: no commit under
  `cds_ft_rekey_hold_sync()`, while a point insert and a remove go on;
- `test_rekey_hold_cap`: at most `CAP` commits under a hold, with 64 rekey
  threads;
- `test_rekey_hold_no_starvation`: 1, 8 and 64 rekey threads end beside holds
  which always overlap;
- `test_rekey_hold_sync_stream`: no wake-up is lost between several sleepers;
- `test_rekey_under_own_hold_stops`: the rule of section 6;
- `test_rank_query_in_rekey_commit`: the queries run from inside the commit of a
  rekey, before and after the flip;
- `test_rank_rekey_stream`: a query takes a hold after its failed tries;
- `test_get_key_torn_by_rekeys`: two rekeys commit in the middle of a key walk.

In `test_urcu_ft_inv.c`, `inv_rank_walk_vs_rekey` runs queries beside rekeys which
run back to back, also with external writer synchronization.
`inv_get_key_vs_rekey` does the same for `cds_ft_node_get_key()`.

## 11. Open questions

1. **`CAP`.**  It stays at 8.  Section 4 has the measurements: 8 is not slower
   than no hold code, and no value is the best everywhere.  A larger value
   also lets more tries fail under a hold.
2. **Other bulk ops.**  A graft or a detach adds or removes keys, but moves
   none within the trie.  A hold does not stop them.
3. **The scaling of holds.**  Two shared counters are enough if holds are
   rare.  If applications take one for each scan, the counters limit how
   scans scale.  Counters per CPU, as in SRCU, would then replace them.
