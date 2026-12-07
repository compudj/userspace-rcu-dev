# Litmus tests for the bounded-wait mode of the fair mutex

These herd7 tests check the memory orderings of the bounded-wait (BW)
mode of include/urcu/fair-mutex.h: the `__cds_fair_mutex_bw_*`
functions. The comments of that header name the tests. The tests of
the FIFO mode are in the parent directory. The FM-A+* tests are in this
one.

Each test writes the bad outcome in its `exists` clause. "Never" means
that herd7 finds no execution with that outcome. The `Result:` line of
each header is the expected verdict. "DATARACE" means that herd7 also
flags a data race.

There are four kinds of test:

- a base test models the code as it is, unless its header says
  otherwise;
- an error injection drops or weakens one ordering of its base test;
- a strength test runs the base test with one primitive at another
  strength;
- a fix (+fix) is the base test with the fix applied.

The bases of FM-A+post+qunlock, FM-A+post+qunlock-free,
FM-A+post+drain and C11-post+qunlock model the code before the fix of
`__cds_fair_mutex_bw_post()`: their OR of ARRIVALS is relaxed. The code
now sets ARRIVALS with release order. So their +fix variants are the
code as it is.

## How to run them

From any directory:

    ./run.sh                     # every test
    ./run.sh WPIN+relist.litmus  # some tests

run.sh prints one line per test: the name, the expected result, the
result, and "ok" or "MISMATCH". It ends with "mismatches: N", and exits
with 1 if N is not 0. It runs herd7 from `$HOME/.opam/5.2.1/bin/herd7`;
set HERD7 to use another one.

The LKMM tests run with the copy of the memory model in `../model`.
Run one by hand from this directory:

    herd7 -I ../model -conf linux-kernel.cfg FM-A+two-pinners.litmus

Set MM to a kernel's `tools/memory-model` directory to run the LKMM
tests under that model instead:

    MM=/path/to/linux/tools/memory-model ./run.sh

## The mapping to the LKMM

The tests model the weakest build: the one with
CONFIG_RCU_USE_ATOMIC_BUILTINS, and with legacy-mb off
(`--disable-legacy-mb`). The uatomic calls map to LKMM primitives:

| userspace-rcu | LKMM |
|---------------|------|
| `uatomic_load(.., CMM_RELAXED)` | `READ_ONCE()` |
| `uatomic_load(.., CMM_ACQUIRE)` | `smp_load_acquire()` |
| `uatomic_store(.., CMM_RELAXED)` | `WRITE_ONCE()` |
| `uatomic_store(.., CMM_RELEASE)` | `smp_store_release()` |
| `uatomic_add()`, `uatomic_inc()`, `uatomic_dec()`, `uatomic_or()` (relaxed by default) | `atomic_add()`, `atomic_inc()`, `atomic_dec_return_relaxed()`, `atomic_or()` |
| `uatomic_add_mo(a, -1, CMM_RELEASE)` | `atomic_add_return_release(-1, a)` |
| `uatomic_add_return()` (seq_cst) | `atomic_add_return()`, `atomic_dec_return()`: a full barrier |
| `uatomic_or_mo(.., CMM_RELEASE)` | `atomic_fetch_or_release()` |
| `uatomic_and()` (seq_cst, no fence) | `atomic_fetch_andnot_acquire()` |
| `uatomic_xchg()` | `xchg()`, a full barrier |
| `uatomic_cmpxchg()` | `cmpxchg()`: a full barrier when it succeeds, no order when it fails |
| `uatomic_cmpxchg_mo(.., CMM_SEQ_CST_FENCE, CMM_ACQUIRE)` | when it fails: `smp_load_acquire()` (see MP+reqwait+cas-fail) |
| a plain C access | a plain access |

The LKMM has no acquire-release RMW. So `atomic_fetch_andnot_acquire()`
is weaker than the C11 seq_cst AND of the code: a Never stays sound.

The wfcqueue enqueue (`_cds_wfcq_enqueue()`) is a tail exchange, then a
release store of the link:

- The exchange is a C11 seq_cst exchange. The LKMM cannot express it.
  The tests use `xchg_relaxed()`. The +xchg-acquire, +xchg-release and
  +xchg-mb strength tests check each half, and the full barrier.
- With legacy-mb on, a `cmm_smp_mb()` comes before the exchange. The
  tests leave it out.
- The CMM_CONSUME loads of the dequeue are `READ_ONCE()`, or
  `rcu_dereference()` when the field is read through the pointer. GCC
  emits CONSUME as ACQUIRE, which is stronger.
- `_cds_wfcq_node_init()` is a plain store.

This is a mapping, not an identity. Each test says what it leaves out,
under "Stand-ins and omissions".

## The C11 tests

The tests named C11-* use the C11 model RC11, not the LKMM. Each uatomic
call is at its C11 order. A CMM_SEQ_CST_FENCE call is that order, then
`atomic_thread_fence(memory_order_seq_cst)`. They check what the LKMM
cannot express:

- C11-post+qunlock and its variants are the C11 versions of
  FM-A+post+qunlock. They check the real seq_cst exchange of the
  enqueue.
- C11-reqwait+cas-fail and its variant check the failure order of a
  compare-and-swap.

run.sh runs them from herd7's own library directory
(`$HOME/.opam/5.2.1/share/herdtools7/herd`; set C11DIR to change it):

    herd7 -model rc11.cat -macros c11.def <path>/C11-post+qunlock.litmus

Do not run them under linux-kernel.cfg. It maps none of their C11
calls, and herd7 then finds no execution at all, which is not a result.

## FM-A+offer+accept+pindrop: the pin of an offered node

`__cds_fair_mutex_bw_unlock()` pins the RUN head, offers it the lock,
polls its state, may retract the offer, then drops the pin. The waiter
accepts, and may reuse its node once the pin is dropped. The bad
outcome: the releaser reads the reused node.

| Test | What it changes | Result |
|------|-----------------|--------|
| FM-A+offer+accept+pindrop | nothing: the code as it is | Never |
| FM-A+offer+accept+pindrop+pin-after-offer | the pin comes after the OFFERED store | Sometimes DATARACE |
| FM-A+offer+accept+pindrop+relaxed-offer | the OFFERED store is relaxed | Sometimes DATARACE |
| FM-A+offer+accept+pindrop+relaxed-drop | the pin drop is relaxed | Never |
| FM-A+offer+accept+pindrop+relaxed-wait | the owner's load of pinned is relaxed | Never DATARACE |
| FM-A+offer+accept+pindrop+noctrl | no control dependency (C11 view); a strengthening, not an injection | Never |
| FM-A+offer+accept+pindrop+noctrl+relaxed-drop | +noctrl, and the pin drop is relaxed | Sometimes |
| FM-A+offer+accept+pindrop+noctrl+relaxed-wait | +noctrl, and the owner's load of pinned is relaxed | Sometimes |

+relaxed-drop stays Never, and +relaxed-wait finds only a data race on
the plain store of pinned. Both rely on control dependencies, which the
LKMM honours and C11 does not. The +noctrl tests remove them: then the
release drop and the acquire wait are both needed.

## FM-A+two-pinners: two pins on one node

The promoter's pin (dropped by `__cds_fair_mutex_bw_wake()`) and an
offer's pin are up at once. The owner reuses its node when it reads
pinned == 0. The bad outcome: either pinner reads the reused node.

| Test | What it changes | Result |
|------|-----------------|--------|
| FM-A+two-pinners | nothing: the code as it is | Never |
| FM-A+two-pinners+relaxed-offer-drop | the releaser's pin drop is relaxed | Sometimes |
| FM-A+two-pinners+relaxed-wake-drop | the waker's pin drop is relaxed | Sometimes |

## MP+offer+accept: the offer publishes the critical section

The old owner writes in its critical section, then offers the lock with
a release store. The waiter loads its state with acquire and accepts
with a compare-and-swap. The bad outcome: the new owner reads stale
data.

| Test | What it changes | Result |
|------|-----------------|--------|
| MP+offer+accept | nothing: the code as it is | Never |
| MP+offer+accept+relaxed-offer | the OFFERED store is relaxed | Sometimes DATARACE |
| MP+offer+accept+relaxed-acceptload | the waiter's load is relaxed (the shape of the accept under QLOCK) | Never |
| MP+offer+accept+relaxed-acceptload+relaxed-cas | the load and the compare-and-swap are relaxed | Sometimes DATARACE |

The accepting compare-and-swap is a full barrier when it succeeds. So
the acquire load is not needed for this order.

## MP+promote+sleep: promotion as message passing

`__cds_fair_mutex_bw_promote()` writes the sleeper's flags and wake_ns,
then stores PROMOTED with release. The sleeper loads its state with
acquire, then reads those fields. The bad outcome: the sleeper sees
PROMOTED and an old field.

| Test | What it changes | Result |
|------|-----------------|--------|
| MP+promote+sleep | nothing: the code as it is | Never |
| MP+promote+sleep+relaxed-promote | the PROMOTED store is relaxed | Sometimes DATARACE |
| MP+promote+sleep+relaxed-sleepload | the sleeper's load is relaxed | Sometimes DATARACE |

## FM-A+post+qunlock: a request against the release of QLOCK

A poster counts itself in t->arriving, enqueues its node, then sets
ARRIVALS (`__cds_fair_mutex_bw_post()`). The QLOCK holder clears
ARRIVALS, reads t->arriving, and if it is zero releases QLOCK with a
compare-and-swap (`__cds_fair_mutex_bw_qunlock()`,
`__cds_fair_mutex_bw_qunlock_free()`). The bad outcome: the release
succeeds without ARRIVALS while the poster saw QLOCK held, so nobody is
bound to serve the request.

| Test | What it changes | Result |
|------|-----------------|--------|
| FM-A+post+qunlock | the code before the fix: a relaxed OR | Sometimes |
| FM-A+post+qunlock+fix | the OR has release order: the code as it is | Never |
| FM-A+post+qunlock+fix+relaxed-clear | +fix, and the AND which clears ARRIVALS is relaxed | Sometimes |
| FM-A+post+qunlock+fix+read-before-clear | +fix, and t->arriving is read before the clear | Sometimes |
| FM-A+post+qunlock+xchg-acquire | the tail exchange is xchg_acquire() | Sometimes |
| FM-A+post+qunlock+xchg-release | the tail exchange is xchg_release() | Sometimes |
| FM-A+post+qunlock+xchg-mb | the tail exchange is a full barrier (legacy-mb, x86, POWER) | Never |
| FM-A+post+qunlock-free | the same in `__cds_fair_mutex_bw_qunlock_free()`, before the fix | Sometimes |
| FM-A+post+qunlock-free+fix | the OR has release order: the code as it is | Never |

The xchg strength tests run on the code before the fix. They show that
neither half of the seq_cst exchange orders the count before the OR.
Only a full barrier does, which a legacy-mb build or x86 gives. With
the fix, the release OR and the acquire half of the AND are both
needed.

In `__cds_fair_mutex_bw_qunlock_free()` the bad outcome costs a poll
period, not a lost request. The poster re-reads the word every
POLL_CLOCK polls. It saw QLOCK held at its first load, so it has had no
QLOCK section of its own for this request. So its brake
(`__cds_fair_mutex_bw_brake()`) is not set, and it takes QLOCK when it
finds it clear, on a free lock or under a new owner.

## FM-A+post+drain: the queue seen empty after the count

A holder clears ARRIVALS, reads t->arriving as 1, then dequeues
(`__cds_fair_mutex_bw_drain()`). The bad outcome: it finds the queue
empty. This one is benign by reading: the drain stops, as it does at an
enqueuer which has not linked yet, and ARRIVALS stays set. The fix of
FM-A+post+qunlock removes it too.

| Test | What it changes | Result |
|------|-----------------|--------|
| FM-A+post+drain | the code before the fix: a relaxed OR | Sometimes |
| FM-A+post+drain+fix | the OR has release order: the code as it is | Never |

## C11-post+qunlock: FM-A+post+qunlock under RC11

| Test | What it changes | Result |
|------|-----------------|--------|
| C11-post+qunlock | the code before the fix: a relaxed OR, a seq_cst tail exchange | Sometimes |
| C11-post+qunlock+fix | the OR has release order: the code as it is | Never |
| C11-post+qunlock+legacy-mb | before the fix, with the seq_cst fence of a legacy-mb build before the exchange | Never |

## WPIN: the wake pin of a served poster

A poster which sleeps on its request takes a wake pin
(node->wake_pinned) for its server. The server links the node in its
wake list, releases QLOCK, then reads the link, wakes the poster and
drops the wake pin with an exchange (`__cds_fair_mutex_bw_req_wakes()`).
`__cds_fair_mutex_bw_unlock()` returns only when node->pinned and
node->wake_pinned both read 0.

WPIN+deferred. The bad outcome: the server reads the link, or wakes,
on a node which was reused.

| Test | What it changes | Result |
|------|-----------------|--------|
| WPIN+deferred | nothing: the code as it is | Never |
| WPIN+deferred+link-after-unpin | the link is read after the drop of the wake pin | Sometimes DATARACE |
| WPIN+deferred+pinned-wait | unlock() waits for node->pinned only | Sometimes DATARACE |

WPIN+relist. The poster sets REQ_WAIT again only when wake_pinned reads
0 (`__cds_fair_mutex_bw_req_wait()`). The bad outcome: the first server
reads the link which a second server wrote.

| Test | What it changes | Result |
|------|-----------------|--------|
| WPIN+relist | nothing: the code as it is | Never |
| WPIN+relist+nocheck | no look at wake_pinned | Sometimes DATARACE |
| WPIN+relist+pinned-check | the poster looks at node->pinned instead | Sometimes DATARACE |

WPIN+wait+futex. The poster sleeps on wake_pinned until the server's
drop (`__cds_fair_mutex_bw_wake_pin_wait()`). The bad outcome: a lost
wake-up.

| Test | What it changes | Result |
|------|-----------------|--------|
| WPIN+wait+futex | nothing: the code as it is | Never |
| WPIN+wait+futex+load-store | the server reads the flag with a load and drops with a store | Sometimes |

WPIN+wait+life. The server's second FUTEX_WAKE comes after its drop of
the wake pin. The poster takes node->pinned for it first, and the
server drops that pin last. The bad outcome: that wake addresses a node
which was reused.

| Test | What it changes | Result |
|------|-----------------|--------|
| WPIN+wait+life | nothing: the code as it is | Never |
| WPIN+wait+life+nopin | no node->pinned for the second wake | Sometimes |
| WPIN+wait+life+relaxed-unpin | the server's drop of node->pinned is relaxed | Sometimes |
| WPIN+wait+life+unpin-first | the server drops node->pinned before its wake | Sometimes |

In the WPIN tests the poster takes its pins with `atomic_fetch_add()`,
which is fully ordered. The code's `uatomic_add()` is relaxed. With
`atomic_fetch_add_relaxed()` instead, each of these tests gives the
same result.

## SB+qwait+futex: the owner sleeps until QLOCK is released

The lock owner which waits for QLOCK sets QWAIT with a compare-and-swap
and sleeps on the lock word (`__cds_fair_mutex_bw_qlock_sleep()`). The
holder releases QLOCK with a compare-and-swap, or with an exchange when
it keeps ARRIVALS. Either one reads the flag in the step which clears
it; then the holder calls FUTEX_WAKE (`__cds_fair_mutex_bw_qunlock()`).
The bad outcome: a lost wake-up.

| Test | What it changes | Result |
|------|-----------------|--------|
| SB+qwait+futex | nothing: the code as it is, the release by compare-and-swap | Never |
| SB+qwait+futex+xchg | nothing: the code as it is, the release by exchange | Never |
| SB+qwait+futex+store | the release loads the flag, then stores the word | Sometimes |

## SB+pinwait+futex: unlock() sleeps until the last pin is dropped

unlock() sets PIN_WAIT in node->pinned with a compare-and-swap and
sleeps on that word (`__cds_fair_mutex_bw_pins_wait()`). A pin holder
drops its pin with an atomic add which returns the new count. It reads
the flag in the step which brings the count to 0, and then calls
FUTEX_WAKE (`__cds_fair_mutex_bw_unpin()`). The bad outcome: a lost
wake-up.

| Test | What it changes | Result |
|------|-----------------|--------|
| SB+pinwait+futex | nothing: the code as it is | Never |
| SB+pinwait+futex+load-add | the drop reads the flag, then decrements | Sometimes |

In both families the FUTEX_WAKE comes after the release, so it may name
a word whose memory was reused. That is not a memory-ordering question:
the comment of `__cds_fair_mutex_bw_unpin()` says why it is harmless.

## C11-reqwait+cas-fail: the failure order of the request wait

A poster sets REQ_WAIT on node->req with a compare-and-swap before it
sleeps on its request (`__cds_fair_mutex_bw_req_wait()`). The
compare-and-swap fails when the server already ended the request with
an exchange. The poster then reads what the server wrote under QLOCK
before that exchange (w->pos, the lists). So the failure order is
acquire. The bad outcome: the poster reads the old w->pos.

| Test | What it changes | Result |
|------|-----------------|--------|
| C11-reqwait+cas-fail | nothing: the code as it is, under RC11 | Never |
| C11-reqwait+cas-fail+relaxed-fail | the failure order is relaxed | Sometimes |
| MP+reqwait+cas-fail | the same under the LKMM: the failing compare-and-swap is an acquire load | Never |
| MP+reqwait+cas-fail+relaxed-fail | the load is relaxed (`READ_ONCE()`) | Sometimes DATARACE |

The LKMM has no failure order for a compare-and-swap. So the MP tests
write the failing compare-and-swap as the load it is when it fails.

## Checked

On 2026-12-07, with herd7 7.58. Every result matches its header: the
LKMM tests with the copy in `../model`, the C11 tests with rc11.cat.
The LKMM tests give the same results under upstream LKMM too (the
files of Linux commit dcc5197839f2, without the change which
`../model/README.md` describes).
