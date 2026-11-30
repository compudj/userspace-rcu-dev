# Rank stats with concurrent writers: count domains -- design proposal

Status: proposal, 2026-11-27.  Nothing here is implemented.

## 1. Today

With rank stats on, every node carries `nr_keys`, the number of keys in its
subtree.  `cds_ft_count_keys` reads the root's count: O(1).
`cds_ft_lookup_nth` and `cds_ft_iter_skip_forward` / `_reverse` descend by
counts: O(depth).  Without rank stats they enumerate or iterate: O(n).

An insert or a remove changes the count of every ancestor of the key, up to
the root.  It records the new count of each ancestor in the op's own commit
(`ft_flip_txn_record_count_parent`).  So the counts change atomically with the
structure.

A rank-stats group always runs COARSE: one trie-wide writer lock
(`mw-writer-lock-escalation-model.md` §10.5, decided 2026-07-14).
`cds_ft_group_attr_set_rank_stats` turns a FINE group into a COARSE one.

## 2. Why rank stats force COARSE

There are three reasons.

1. The root count is in every write set.  Every insert and remove writes it.
   So exact counts serialize these writers at the root, whatever the locking.
   FINE would gain nothing for them.
2. A record is a blind park: it does not check the old value.  Two FINE
   writers that both record the root's `nr_keys` would both store their own
   `N + 1`.  One update is lost.  The MCAS engine compared the old value, so
   one of the two aborted.  The single-writer engine relies on locks instead.
   A FINE point op locks only {C, P}: the node it changes and its parent,
   plus GP, its grandparent, when P is compressed.  No lock covers the
   ancestors above them.
3. A relocation copies the count.  A recompaction copies `nr_keys` into the
   new body of the node.  Under FINE a peer can relocate an ancestor while
   this op's delta still targets the old body.  The delta then lands where no
   reader looks, and it is lost for good.

## 3. Proposal: count domains

The rule of 3.1 is the first decision of
`mw-writer-lock-escalation-model.md` §10: each `nr_keys` is protected by its
own node's lock.  With it, every op locks its whole path to the root, so all
writers meet at the root (§10.2).  §10.5 then replaced it with COARSE.  This
proposal keeps the rule and takes the root out of the counted part.

Keep counts only from a boundary down.  Above the boundary no node has a
count.  Each subtree whose root is at the boundary is a count domain.  The
domain root's `nr_keys` is the number of keys in the domain.  Section 4
discusses where the boundary is.

### 3.1 The rule: a count is protected by its node's lock

A node's `nr_keys` is protected by that node's own lock, like its body.  This
is the rule for every other word: a word's lock is a function of the word.

So an insert or a remove takes the lock of every counted ancestor, from the
change point up to its domain root.  Its count edges then park on words it
holds.  This answers reason 2.

A peer that recompacts a counted node holds that node's lock already.
`ft_node_recompact` locks the copied node as its C member.  So the peer cannot
copy a count this op is changing.  This answers reason 3.

The root is above the boundary and has no count.  No word is in every write
set any more.  This answers reason 1.

### 3.2 How a writer finds its domain root

An uncounted node holds a reserved value in `nr_keys` (all ones, say).  Bit 0
of the word is taken: it carries the txn proxy tag.  A reserved value needs no
layout change.

A writer climbs from the change point.  It locks each counted ancestor, and
stops below the first uncounted one.  It re-reads each count under the lock.
A node it holds cannot change from counted to uncounted, or back, while it
holds it (section 4.3).

### 3.3 What it gives

- Writers in different domains never conflict.
- Writers in one domain serialize on its root, as COARSE serializes the whole
  trie today.
- Counts inside a domain are exact and linearizable.
- A total over several domains is a sum of per-domain counts read at different
  times.  It is exact when no writer runs.  Under concurrent writers it is not
  linearizable.  Today a COARSE rank-stats trie reads one root count, so its
  total is linearizable.  The comment of `cds_ft_count_keys` already calls the
  result "an approximation when updates are in progress".  So the documented
  contract still holds, but the behaviour of today changes.
  (`step4-concurrent-engine-plan.md` §3.8 already judged rank and skip results
  "inherently fuzzy under concurrent mutation".)

### 3.4 Query cost

- `cds_ft_count_keys`: walk the uncounted top.  Add the counts of the domain
  roots, and the keys that end in the uncounted top.  O(domains), against O(1)
  with rank stats today and O(n) without.
- `cds_ft_lookup_nth` and `cds_ft_iter_skip_forward` / `_reverse`: walk the
  uncounted top in key order.  Add domain counts until the index falls inside
  one domain.  Then descend by counts as today.  O(domains + depth), against
  O(depth) today.
- `cds_ft_count_keys_prefix`, with a prefix that ends at or below the boundary:
  O(prefix length), as today.  With a prefix above the boundary, it walks the
  uncounted part under the prefix: O(domains under the prefix).

A key can end in the uncounted top: a key shorter than the boundary, or a
prefix key held by an uncounted node.  No domain counts it.  The walks of the
top count it where they meet it.

## 4. Where the boundary is

This is the hard part.

### 4.1 Fixed byte depth

A domain is all keys that share an L-byte prefix.  A node is counted when the
keys below it all share one L-byte prefix.

A bulk move (graft, merge) can change the depth of a moved subtree.  The move
can then bring some nodes into the counted part.  Each of them needs a count:
the sum of its children's counts.  The children below them are counted
already.  So the work is bounded by the moved nodes that become counted, not
by the number of keys.  Bulk ops run in the trie-wide window, so this is done
under exclusion.  (`step4-concurrent-engine-plan.md` §3.8 shelved "sharding
(depth-modulo checkpoints / split counters)" because a bulk move would force
"O(size) checkpoint re-alignment".  Here the work is bounded by the moved
nodes that change side, not by the moved keys.)

But a fixed depth fails on skewed keys.  Reversed DNS names start with `com.`.
With L = 1, or even L = 4, almost every key lands in one domain.  That is
COARSE again.

### 4.2 Size-adaptive domains

A domain root is demoted when its subtree grows past 2S keys.  An uncounted
node is promoted when its subtree falls below S/2 keys.  The gap between the
two thresholds keeps the boundary from flapping.

- Demotion is cheap.  The writer whose insert takes the domain root past 2S
  holds the root's lock already.  It stores the reserved value.  The root's
  children are counted already, so they become domain roots as they are.
- Promotion sums the children's counts of an uncounted node: O(fanout).  It
  cannot run beside the writers of those children (section 4.3).  So it is
  deferred to a moment with exclusion: compaction, or a bulk window.  That walk
  passes over the uncounted top, and it sums the domain roots there anyway, so
  it can find the nodes to promote.

This adapts to any prefix skew.  It makes the boundary move with the data,
which is where most of the new complexity would be.

### 4.3 Why demotion can run online and promotion cannot

A writer reads the counted state of the node above its domain root without
holding its lock.  Two stale reads are possible:

- It reads "counted" for a node that was just demoted.  It then locks that
  node too, and records a count into a node nobody reads.  That costs a lock
  and nothing else.
- It reads "uncounted" for a node that was just promoted.  It then stops one
  node short, and the promoted count misses its delta.

The second case is the promotion race.  Before the diagram, P is uncounted.
Its two children C1 and C2 are domain roots, with 10 and 7 keys.  A promoter
thread sums the children's counts to promote P.  It takes no lock.  A writer
inserts a key into C1.

```
  promoter (node P)                 writer (domain C1, a child of P)
  -----------------                 --------------------------------
  read C1.nr_keys = 10
                                    read P: uncounted
                                    lock C1, insert, C1.nr_keys = 11
                                    unlock C1
  read C2.nr_keys = 7
  P.nr_keys = 17                    <== should be 18
  P is counted from now on
```

From then on, writers in C1 update P's count, but the one insert above is
missing.  To run online, the promoter must hold the lock of every child domain
root while it sums.  P can have up to 256 children.  That is more than the 16
members of a sorted lock set (`FT_LOCK_ORDER_MAX`).  So promotion runs only
under exclusion, and demotion runs online.

## 5. Costs and limits

- Lock-set size.  A count-changing op locks its counted chain, not only
  {C, P, GP}.  A sorted lock set holds at most 16 members.  So the counted
  depth below a domain root must stay within that bound.  Size-adaptive
  domains help: a small subtree is shallow.  A compressed run is one node,
  whatever its length.
- A hot domain.  Its writers contend on one root lock.  Under COARSE they
  block on the trie-wide lock.  Here they would abort, retry, and be ordered by
  the escalation lane.  Whether that costs more than blocking is not measured.
- Bulk ops (graft, merge, detach) move domains wholesale.  They already run in
  the trie-wide window, so redrawing the boundary there is safe.
- Memory: unchanged.  `nr_keys` stays in the metadata.  An uncounted node holds
  the reserved value.

## 6. Measure first

Before choosing between 4.1 and 4.2, measure on the DNS benchmark keys
(`/home/efficios/git/efficios-trie-benchmark`):

1. the prefix skew: how many keys share each L-byte prefix, for L = 1 to 8;
2. the subtree sizes: how many nodes have a subtree of at most S keys, for a
   few values of S, and at what depth they sit;
3. the counted chain length below a domain root, against the 16-member bound.

## 7. Open questions

1. Does a consumer need rank stats with concurrent writers at all?  With FINE
   and rank stats off, `cds_ft_count_keys` is O(n).
2. Is "exact when no writer runs" enough for that consumer, or must the totals
   be linearizable?
3. With size-adaptive domains, promotion waits for compaction or a bulk window.
   Until it runs, the queries walk a larger uncounted top.  Is that acceptable?
