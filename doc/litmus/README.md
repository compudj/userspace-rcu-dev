# Litmus tests for the Fractal Trie, the transaction engine and the fair mutex

Most of these tests run under the Linux kernel memory model (LKMM),
with herd7. The TXN-cache tests use the C11 model instead: see their
section below. The LKMM tests model userspace-rcu code through the
primitives the two share:

- `uatomic_cmpxchg` is `cmpxchg`, a full barrier when it succeeds;
- a relaxed `uatomic_load` or `uatomic_store` is `READ_ONCE` or
  `WRITE_ONCE`;
- an acquire `uatomic_load` is `smp_load_acquire`;
- the flavor's `update_synchronize_rcu` is `synchronize_rcu`;
- a read-side critical section is `rcu_read_lock` / `rcu_read_unlock`.

This is a mapping, not an identity. Each test says what it leaves out.

Run them with the copy of the memory model in `model/`, from this
directory:

    herd7 -I model -conf linux-kernel.cfg FT-floor+gp.litmus

That copy carries one change which upstream does not have yet: see
`model/README.md`. Under upstream LKMM, TXN-recycle gives Sometimes
with a data-race flag (DATARACE). Its section below says why. Every
other LKMM test here gives the same result under both models: on
2026-12-04, each of them ran with herd7 7.58 under the copy and under
upstream LKMM (Linux 29a091362b99). The TXN-cache tests run under the
C11 model, so this does not concern them.

Each test writes the bad outcome in its `exists` clause. "Never" means
that herd7 finds no execution with that outcome. The `Result:` line of
each header is the expected verdict.

## FT-twodesc: the two descents of a rekey-coherent lookup

**The code no longer does this.** Lookups check the move count since
2026-12-22: see FT-move-count+insert, for the same bad outcome. The
text below describes the older code. The tests stay as an example of a
check by two reads of the same path.

On a trie which opted in to rekey, a lookup descends twice while a move
is in flight. It accepts the result only if both descents agree. A move
copies the top T of the moved subtree to T'. The nodes below T, such as
C_1, keep their address under T'. An insert through T' can then publish
a new head N in place in C_1. A descent which reads T, then N, is torn:
that view never existed. The bad outcome of every test: both descents
read this torn view, so they agree on it.

N is published after the move unlinks T. A read barrier between the
descents orders every load of the first before every load of the
second. So once the first descent reads N, the second cannot read T.
Without the barrier, the load of N is only an rcu_dereference. It
orders the loads which depend on its value, and the second descent's
loads do not. The same barrier sat in ft_lookup_two_descents and
ft_ineq_two_pass.

| Test | What it changes | Result |
|------|-----------------|--------|
| FT-twodesc+ext | nothing: the code as it was | Never |
| FT-twodesc+ext+normb | no read barrier between the descents | Sometimes |
| FT-twodesc+ext+normb+acq | no barrier, but an acquire load of external_nodes | Never |
| FT-twodesc+inplace+normb | no barrier; the insert sets a bitmap bit, read with an acquire | Never |
| FT-twodesc+inplace+normb+relaxed | as above, with relaxed bitmap loads | Sometimes |

## FT-floor+gp: the window of cds_ft_recompute_stats

`cds_ft_recompute_stats` can lower `max_used_key_len` while FINE point
writers insert keys. The window (`walk_floor`) keeps the value at or
above every key which is in the trie when the call returns. The bad
outcome of every test: right after the call returns, its caller finds
the key in the trie and the value below the key's length.

| Test | What it changes | Result |
|------|-----------------|--------|
| FT-floor+gp | nothing: the code as it is | Never |
| FT-floor+gp+nosync | no grace period after the window opens | Sometimes |
| FT-floor+gp+relaxed | the insert's floor loads are relaxed, not acquire | Sometimes |
| FT-floor+gp+noreread | no re-read of the floor after a failed record | Sometimes |
| FT-floor+gp+closefirst | the close comes before the hint store | Sometimes |
| FT-floor+gp+aftercommit | the insert raises the hint after its commit | Sometimes |
| FT-floor+gp+beforesection | the insert raises the hint before its read-side section | Sometimes |

The six variants are error injections into FT-floor+gp. Each changes one
thing, and herd7 then finds the bad outcome. So each of those orderings
is needed: in each insert attempt, the raise comes inside the read-side
section and before the commit (ft_raise_max_used_key_len).

Two more tests add a reader which runs during the call:

| Test | What it models | Result |
|------|----------------|--------|
| FT-floor+gp+during-max | the reader reads walk_floor (acquire), then the hint, and takes the larger, as cds_ft_max_used_key_len() does | Never |
| FT-floor+gp+during-hintonly | the reader reads only the hint | Sometimes |

The second shows the moment which the first closes: between the
recompute's store and its retry, the hint alone can be below a key
which recorded its length in walk_floor.

The raise must also stay inside the insert's writer scope. A graft,
merge or rekey reads the hint after its gate's grace period, and the
scope's read-side section is what that grace period waits for.

Checked with herd7 7.58 on 2026-11-26, with the memory model of a
kernel tree's `tools/memory-model`. Checked again on 2026-12-04 with
the copy in `model/` and with upstream LKMM: same results. On
2026-12-04, FT-floor+gp+during-max took about 9 minutes, and each other
test of this section 2 s to 3 minutes.

## TXN-steal, TXN-recycle, TXN-reuse: reuse of a descriptor block

These are ports of the kernel's RCU-txn tests
(Documentation/litmus-tests/rcu/RCU-txn+*.litmus, from the patch
"Documentation/litmus-tests: Add RCU pseudo-transaction tests") to the
single-writer engine of <urcu/rcu-txn-sw.h>.

TXN-recycle needs the change which the copy in `model/` carries:
commit 90aff78db146 ("tools/memory-model: Let a grace period bound a
plain load"). Without it, the LKMM reports a data race in TXN-recycle.
Its rules do not let rcu_read_unlock() and the grace period bound the
reader's plain loads when another process does the reuse, after a
release/acquire hand-off. The commit adds a test of that pattern,
Documentation/litmus-tests/rcu/RCU+sync+handoff.litmus.

SRCU stands for the read side of the descriptor cache
(<urcu/rcu-txn-cache.h>):

- `srcu_read_lock` and `srcu_read_unlock` are
  `urcu_txn_cache_read_begin` and `urcu_txn_cache_read_end`;
- `synchronize_srcu` is `urcu_txn_cache_synchronize`.

The TXN-cache tests below check that the cache's counters give it that
guarantee.

A retired block comes back in one of two ways (src/urcu-txn.c). The
pool steals it after a grace period of the cache, or it recycles it
after a grace period of the caller's flavor. A reader that finds a
proxy loads its slot again within a read section of the cache. The bad
outcome of every test: a reader mixes two uses of one block. In
TXN-steal and TXN-recycle, it reads what the next use stored. In
TXN-steal+reuse and TXN-reuse, it resolves a proxy through a selector
or a target that the other use left in the block.

The reader resolves a proxy as urcu_txn_sw_resolve_slow() and
urcu_txn_sw_proxy_get() do. It loads the slot with acquire, which gives
the proxy. Then it loads proxy->group, the selector through it with
acquire, and proxy->ptr[selector]. The loads of proxy->group and
proxy->ptr[] are plain, and each one is address-dependent on the proxy.
Litmus C has no arrays, so the selector holds the address of the chosen
target cell instead of an index. TXN-steal, TXN-steal+reuse,
TXN-recycle and TXN-reuse+monotonic list their stand-ins.

| Test | What it models | Result |
|------|----------------|--------|
| TXN-steal | the steal waits for the cache's readers, then the block is reused | Never |
| TXN-steal+noreload | the reader does not load the slot again within its section | Sometimes DATARACE |
| TXN-steal+nosync | the steal does not wait | Sometimes DATARACE |
| TXN-steal+reuse | the reuse is a whole second transaction on the same block | Never |
| TXN-steal+reuse+nosync | the same, and the steal does not wait | Sometimes DATARACE |
| TXN-recycle | a flavor grace period, then the batch is marked done (xchg), then the reap (acquire) | Never |
| TXN-recycle+nosync | the batch is marked done with no grace period | Sometimes DATARACE |
| TXN-recycle+once-mark | the mark is a relaxed store, read with a relaxed load | Sometimes DATARACE |
| TXN-reuse+monotonic | a reused block's selector is reset before the install | Never |
| TXN-reuse+monotonic+once-install | the install is a relaxed store | Sometimes DATARACE |

The kernel's recycle test marks the batch with a store-release. Here
the mark is an xchg(), as in urcu_txn_sw_batch_done(), which is fully
ordered.

The variants (+noreload, +nosync, +once-mark, +once-install) are error
injections into the base test above them. Each removes one thing which
the base test relies on, and herd7 then finds the bad outcome.

## TXN-cache: the counters and fences of the cache's read side

The read side of the descriptor cache (src/urcu-txn-cache.c) is a
per-CPU counter RCU, ported from libside. These tests check its fences.
They use the C11 model, because the code uses the compiler's atomic
builtins. The kernel model would hide the question: its
`atomic_fetch_add` is fully ordered, which a C11 seq_cst
read-modify-write is not. Run them with:

    herd7 -model rc11.cat <path>/TXN-cache-begin.litmus

Do not run them under linux-kernel.cfg. Its linux-kernel.def maps none
of the C11 calls they use (`atomic_*_explicit`, `atomic_thread_fence`).
herd7 then finds no execution at all ("States 0", "Never 0 0") for
every test, the base tests included. That Never is not a result.

The letters (A) to (H) name the fences of src/urcu-txn-cache.c.

| Test | What it models | Result |
|------|----------------|--------|
| TXN-cache-begin | a reader enters, loads the slot again; a writer settles, then steals: it waits, then frees | Never |
| TXN-cache-begin+nofence | no fence (A) after the "begin" increment | Sometimes |
| TXN-cache-begin+noD | no fence (D) at the start of the grace period | Sometimes |
| TXN-cache-peer | another writer retired the block; the pool lock hands it to the steal | Never |
| TXN-cache-peer+nofence | the same, with no fence (A) | Sometimes |
| TXN-cache-end | a reader leaves; the grace period loads the end count (acquire), then frees | Never |
| TXN-cache-end+noE | no fence (E); the acquire alone orders the free | Never |
| TXN-cache-end+relaxed | the end count is loaded relaxed; the fence (E) still orders the free | Never |
| TXN-cache-end+relaxed+noE | relaxed, and no fence (E) | Never DATARACE |
| TXN-cache-wakeup | a leaving reader sees a sleeping grace period, or the scan sees the reader | Never |
| TXN-cache-wakeup+nofence | no fence (F) after the "end" increment: a lost wakeup | Sometimes |

TXN-cache-begin+nofence, TXN-cache-peer+nofence and
TXN-cache-wakeup+nofence are the code as it was before commit
"urcu-txn-domain: fence the read-side counter increments".
TXN-cache-end+relaxed is the code before commit "urcu-txn-cache: load
the end counts with acquire in the grace period". It was already
race-free; the acquire is there for ThreadSanitizer, which does not
model fences. In TXN-cache-end+relaxed+noE, herd7 finds no execution
where the read sees the free. It flags a data race instead
(`Flag *undef*`), which is the bad outcome there.

A hand translation of two tests to kernel primitives maps a seq_cst
`atomic_fetch_add_explicit` to `atomic_fetch_add`, a seq_cst fence to
`smp_mb`, release and acquire to `smp_store_release` and
`smp_load_acquire`, and relaxed accesses to `READ_ONCE`, `WRITE_ONCE`
and `atomic_read`. It gives:

- TXN-cache-begin+nofence: Never. Its increment becomes
  `atomic_fetch_add`, which is fully ordered there, so the dropped
  fence (A) is not needed.
- TXN-cache-begin+noD: Sometimes, as under rc11.cat. Its dropped fence
  (D) is on the writer, between the settle and the scan of the begin
  count. The reader keeps its full barrier, so this is store buffering
  with a full barrier on the reader's side only.

Checked with herd7 7.58 on 2026-12-04: the TXN tests with the memory
model in `model/`, the TXN-cache tests with rc11.cat. Every result
matches its header.

## FM: the orderings of the fair mutex

These tests check the orderings which include/urcu/fair-mutex.h relies
on.  They run under the LKMM, with the mapping above.  Two more
primitives map too: `cmm_smp_mb` is `smp_mb`, and a release
`uatomic_store` is `smp_store_release`.

| Test | What it models | Result |
|------|----------------|--------|
| FM-served+parked | the releaser stores @served, then reads a waiter's state; the waiter announces PARKED, then reads @served | Never |
| FM-served+parked+nomb | no cmm_smp_mb() after the store of @served | Sometimes |
| FM-served+parked+relaxed-announce | the waiter announces PARKED with a relaxed cmpxchg | Sometimes |
| FM-seqfill | the walk numbers a waiter which linked with no number, then reads its state; the waiter announces PARKED, then reads its number | Never |
| FM-seqfill+nomb | no cmm_smp_mb() after the walk's store of the number | Sometimes |
| FM-grant+mb | the new holder sees GRANTED with a relaxed load, then cmm_smp_mb(), then reads the critical section's data | Never |
| FM-grant+mb+nomb | no cmm_smp_mb() in cds_fair_mutex_lock() | Sometimes |
| FM-predseq+reuse | a locker reads the number of the node before it (relaxed), then links (release); that node's thread dequeues, then reuses the node | Never |
| FM-predseq+reuse+nomb | no full barrier between the dequeue and the reuse | Sometimes |
| FM-predseq+reuse+relaxed-link | the link is a relaxed store | Sometimes |
| FM-trylock | the last holder writes, then its dequeue empties the queue (cmpxchg); a try loads the tail, takes the empty queue with a release cmpxchg, then cmm_smp_mb(), then reads the critical section's data | Never |
| FM-trylock+nomb | no cmm_smp_mb() after the try's cmpxchg | Sometimes |

The variants are error injections.  Each drops one ordering, and herd7
then finds the bad outcome.  So each of those orderings is needed, with
one exception.  FM-predseq+reuse+nomb drops every full barrier between
the dequeue and the reuse.  The unlock has two there, so it needs one of
them, not each.

FM-served+parked and FM-seqfill are store buffering.  If either full
barrier is missing, the waiter can sleep while its releaser sees no
sleeper to wake.

FM-predseq+reuse+relaxed-link shows why the read of pred->seq can be
relaxed: the release store of the link orders it.

Checked with herd7 7.58 on 2026-11-30, with the memory model of the Linux
tree.  FM-trylock and FM-trylock+nomb were checked on 2026-12-03.  Every
result matches its header.

## URCU-poll: the lock-free fast paths of the polling API

`poll_state_synchronize_rcu` takes no lock: it reads the grace-period
counter with an acquire load. The worker callback bumps the counter with
a release store. `start_poll_synchronize_rcu` starts with a full
barrier. It then takes no lock while the worker is active: it raises
`latest_target`, then checks that the worker is still active. A worker
going idle stores `active = false`, then reads `latest_target` again,
and re-queues itself if a starter raised it.

The bad outcome of URCU-poll-start+idle: a starter returns from its fast
path, and the worker goes idle without queuing the grace period which
the starter waits for. The starter's poll would then never succeed.

| Test | What it changes | Result |
|------|-----------------|--------|
| URCU-poll-start+idle | nothing: the code as it is | Never |
| URCU-poll-start+idle+nombstart | no full barrier in the starter | Sometimes |
| URCU-poll-start+idle+nombworker | no full barrier in the worker | Sometimes |
| URCU-poll-start+idle+norecheck | the worker does not read the target again | Sometimes |

This is store buffering: each side stores, then reads what the other
stores. The full barrier on each side is needed.

The bad outcome of URCU-poll-start+gp: the caller stores a mark, then
starts a poll on the fast path. A reader which does not see the mark
stores data in its read-side section. The caller's poll succeeds, and
it then does not see that data. Another starter raised `latest_target`
already, so the caller's start does no cmpxchg.

| Test | What it changes | Result |
|------|-----------------|--------|
| URCU-poll-start+gp | nothing: the code as it is | Never |
| URCU-poll-start+gp+noentrymb | no barrier at the start of the fast path | Sometimes |
| URCU-poll-start+gp+relaxed-poll | the poll reads the counter with a relaxed load | Sometimes |
| URCU-poll-start+gp+relaxed-bump | the bump to 2, after the grace period, is a relaxed store | Never |

The barrier at the start of the fast path is needed. Without it, when
the start does no cmpxchg, nothing orders the caller's update before
its load of the counter. The mutex of the slow path gave that order.

URCU-poll-start+gp+relaxed-bump still reports Never. The bump follows
the grace period, and `synchronize_rcu` ends with a full barrier. So the
release store of the bump is not needed for this guarantee. The code
keeps it because it is cheap: one release store per grace period.

Checked with herd7 7.58 on 2026-12-01, with the memory model of the
Linux tree. Every result matches its header.

## FT-rankpro: promoting an uncounted node with locks

These tests check the orderings of the promotion of
doc/design/ft-rank-stats-uncounted-hot-nodes.md (section 5.3). In a
rank-stats group, a counted node stores the number of keys below it. A
writer below it locks it and updates that count. An uncounted node
stores no count, and readers sum its children instead. The promotion
makes an uncounted node N counted again while writers run. It takes
N's lock, then the lock of each child of N. It sums the children's
counts and stores the sum as N's count. Then it releases all the
locks.

The promotion runs in the trie's escalation lane, which keeps new
writer attempts out. The lane only bounds the promotion's retries. The
orderings below do not depend on it.

A writer below N takes the lock of N's child C first. It reads N's
state only after that take. So either the writer's change is in the
count which the promotion reads from C, or the writer sees N counted
and locks N.

Two stand-ins are common to these tests:

- A node lock is taken with `cmpxchg_acquire` and released with
  `smp_store_release`. The code takes it with a fully ordered
  `uatomic_cmpxchg` (`ft_dlm_lock_now`). It releases it with a CAS
  loop (`ft_meta_lock_release`). So the model is weaker than the code.
- A writer's commit is one release store per word it changes. It comes
  before the writer releases its locks.

The bad outcome of FT-rankpro-locks: N ends counted, with a count that
misses a writer's change to C.

| Test | What it changes | Result |
|------|-----------------|--------|
| FT-rankpro-locks | nothing: the protocol as it is | Never |
| FT-rankpro-locks+readfirst | the writer reads N's state before it takes C | Sometimes |
| FT-rankpro-locks+nochildlock | the promotion does not take C's lock | Sometimes |
| FT-rankpro-locks+relaxedtake | the writer takes C with a relaxed cmpxchg | Sometimes |
| FT-rankpro-locks+relaxedrelease | the promotion releases C with a relaxed store | Sometimes |
| FT-rankpro-locks+storeafterrelease | the promotion stores N's count after it releases C | Sometimes |

The bad outcome of FT-rankpro-locks-demote: a writer demotes C (makes
it uncounted) while N is promoted, and N ends counted above an
uncounted C. The uncounted nodes must stay at the top of the trie, so a
counted node may not have an uncounted child.

| Test | What it changes | Result |
|------|-----------------|--------|
| FT-rankpro-locks-demote | nothing: the protocol as it is | Never |
| FT-rankpro-locks-demote+readfirst | the demoter reads N's state before it takes C | Sometimes |
| FT-rankpro-locks-demote+nochildlock | the promotion does not take C's lock | Sometimes |

The variants are error injections. Each changes one thing, and herd7
then finds the bad outcome. So each of these orderings is needed:

- a writer, or a demoter, reads N's state only after it holds C's lock;
- the promotion reads C's count and C's state only while it holds C's
  lock, and stores N's count before it releases C's lock;
- the writer's take of C is at least an acquire, and the promotion's
  release of C is at least a release.

Checked with herd7 7.58 on 2026-12-01, with the memory model of the
Linux tree. Every result matches its header.

## FT-lane-active: the visibility of the lane's @active

An op A which earned the escalation lane raises `lane->active`
(`ft_op_lane_publish`). Then A's take of a lock word is refused: a
writer B took the word first. B commits, and releases the word with a
`uatomic_cmpxchg` (`ft_meta_lock_release`). B's next op reads `active`
with a relaxed load in `ft_op_begin`. The bad outcome: B reads 0, so it
begins without queueing behind A.

| Test | What it changes | Result |
|------|-----------------|--------|
| FT-lane-active+refused+rebegin | a full barrier on both sides | Never |
| FT-lane-active+refused+rebegin+nomb | no full barrier after the publish (the code) | Sometimes |
| FT-lane-active+refused+rebegin+release-store | B releases with a store-release | Sometimes |
| FT-lane-active+cas-refused+rebegin | A is refused at its cmpxchg, not its load | Never |
| FT-lane-active+cas-refused+rebegin+nomb | the same, with no full barrier after the publish (the code) | Sometimes |
| FT-lane-active+proxy-refused+rebegin | A is refused on B's parked proxy; B settles, then releases | Never |
| FT-lane-active+proxy-refused+rebegin+norel | the same, with no release cmpxchg after the settle | Sometimes |

The tests show that B can miss A's publish (Sometimes) unless there is
a full barrier on both sides: after A's publish, and in B's release
(Never). A failed cmpxchg orders nothing, and the park and the settle of
a parked proxy do not order B's next load either.

The code has no barrier after the publish (`ft_op_lane_publish`), and a
commit's settle clears LOCK with a release store for a record which
masks LOCK. So B can miss `active`, and begin an op without queueing.
The code accepts this. The lane needs progress only, and relies on the
eventual visibility of `active`. The increment becomes visible in
bounded time, and a later op of B then queues. So a miss costs the lane
op a bounded number of rounds (see struct ft_lane in
src/fractal-trie/fractal-trie-internal.h). The "+nomb" tests are the
code as it is.

Checked with herd7 7.58 on 2026-12-02, with the memory model of the
Linux tree. Every result matches its header.

## FT-gate-seq: the maximum of the bulk gate's sequence pair

A bulk op which publishes a gate word (`bulk_state`, or `move_active`
for a rekey) owns a grace period. It takes
`my_seq = ++gate_seq_started` in the same section of `move_gate_lock`
as its publish. After its grace period it raises `gate_seq_done` to
`my_seq`, if that is larger (`ft_bulk_gate_seq_done`). A waiter waits
until `gate_seq_done` reaches the `gate_seq_started` it read at arrival
(`ft_bulk_gate_enter_gp` in src/fractal-trie/fractal-trie-internal.h).

Two owners can overlap. Owner k publishes, then owner k + 1 takes its
sequence and finishes its grace period first. A waiter which arrived
after both then goes on while owner k is still inside its own grace
period. Each test checks
that the grace period of owner k + 1 covers the word of owner k. The bad
outcome: a peer saw the word of owner k clear, and its accesses are not
ordered against the waiter's bulk body.

| Test | What it changes | Result |
|------|-----------------|--------|
| FT-gate-seq+max+mp | nothing: a point op reads the word, then the body's write | Never |
| FT-gate-seq+max+mp+nogp | owner k + 1 runs no grace period | Sometimes |
| FT-gate-seq+max+mp+seqfirst | owner k + 1 takes its sequence before owner k publishes | Sometimes |
| FT-gate-seq+max+sb | nothing: a point op reads the word, then writes; the body reads | Never |
| FT-gate-seq+max+sb+nogp | owner k + 1 runs no grace period | Sometimes |
| FT-gate-seq+max+sb+seqfirst | owner k + 1 takes its sequence before owner k publishes | Sometimes |

So the maximum is sound for two reasons. Each later owner runs a full
grace period. And it takes its sequence after every earlier publish,
because the publish and the sequence share one lock section. The
grace period of owner k itself is not modelled: the tests show that
the waiter does not need it.

Checked with herd7 7.58 on 2026-12-02, with the memory model of the
Linux tree. Every result matches its header.

## FT-move-count: a reader checks that no rekey committed

See THE MOVE COUNT in src/fractal-trie/fractal-trie-internal.h. A rekey
records the move count in its own
commit. A query which finds the same count twice must have seen all of its
slots on one side of the flip.

| Test | What it changes | Result |
|------|-----------------|--------|
| FT-move-count | nothing | Never |
| FT-move-count+noacquire | the first read of the count is relaxed | Sometimes |
| FT-move-count+normb | no read barrier before the second read of the count | Sometimes |
| FT-move-count+two | two commits in a row | Never |
| FT-move-count+two+normb | the same, and no read barrier before the second read of the count | Sometimes |
| FT-move-count+insert | an insert after the move, in a node which the move does not copy | Never |
| FT-move-count+insert+noacquire | the same, and the first read of the count is relaxed | Sometimes |
| FT-move-count+insert+normb | the same, and no read barrier before the second read of the count | Sometimes |

Checked with herd7 on 2026-12-22, with the memory model in `model/`. Every
result matches its header.

## FT-get-key-frozen: a key walk from a retired cell

See ft_settled_key_upwalk in src/fractal-trie/ft-iter.h.
cds_ft_node_get_key walks up from the cell of a key. A rekey retires the
cell, then another one moves the old path. The move count does not catch
this when both commit before the walk. The check of the cell does.

| Test | What it changes | Result |
|------|-----------------|--------|
| FT-get-key-frozen | nothing | Never |
| FT-get-key-frozen+nocell | no check of the cell | Sometimes |
| FT-get-key-frozen+noorder | the first read of the count is relaxed, and no read barrier between the walk and the check of the cell | Sometimes |

FT-get-key-frozen+noorder makes two changes. With only one of them, the
result is Never.

Checked with herd7 7.58 on 2026-12-23, with the memory model in `model/`.
Every result matches its header.

## FT-rekey-hold: a hold which keeps rekeys away

The code is src/fractal-trie/ft-rekey-hold.h. Section 8 of
doc/design/ft-rekey-hold.md says which ordering each test checks. The Spin model is in
doc/spin/rekey-hold.

| Test | What it changes | Result |
|------|-----------------|--------|
| FT-rekey-hold+seen | nothing: a rekey finds a slot free, then looks for holds | Never |
| FT-rekey-hold+seen+noreadermb | no barrier after the reader takes its hold | Sometimes |
| FT-rekey-hold+seen+norekeymb | no barrier before the rekey looks for holds | Sometimes |
| FT-rekey-hold+slots | nothing: a rekey counts the slots in use, then flips | Never |
| FT-rekey-hold+slots+relaxedflip | the flip is relaxed | Sometimes |
| FT-rekey-hold+slots+relaxedslot | the store which frees the slot is relaxed | Sometimes |
| FT-rekey-hold+release | nothing: a reader releases its hold, a rekey commits | Never |
| FT-rekey-hold+release+norel | the release is relaxed | Sometimes |
| FT-rekey-hold+wake | nothing: a release and a rekey which goes to sleep | Never |
| FT-rekey-hold+wake+nomb | no barrier between the release and the check for a waiter | Sometimes |
| FT-rekey-hold+usedwake | nothing: a rekey ends, and a thread which waits for its slot goes to sleep | Never |
| FT-rekey-hold+usedwake+nomb | no barrier between the end of the rekey and the check for a waiter | Sometimes |

Checked with herd7 on 2026-12-22, with the memory model of the Linux tree.
Every result matches its header.
