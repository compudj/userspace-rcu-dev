# Litmus tests for the Fractal Trie

These tests run under the Linux kernel memory model (LKMM), with herd7.
They model userspace-rcu code through the primitives the two share:

- `uatomic_cmpxchg` is `cmpxchg`, a full barrier when it succeeds;
- a relaxed `uatomic_load` or `uatomic_store` is `READ_ONCE` or
  `WRITE_ONCE`;
- an acquire `uatomic_load` is `smp_load_acquire`;
- the flavor's `update_synchronize_rcu` is `synchronize_rcu`;
- a read-side critical section is `rcu_read_lock` / `rcu_read_unlock`.

This is a mapping, not an identity. Each test says what it leaves out.

Run them from the `tools/memory-model` directory of a kernel tree:

    herd7 -conf linux-kernel.cfg <path>/FT-floor+gp.litmus

Each test writes the bad outcome in its `exists` clause. "Never" means
that herd7 finds no execution with that outcome. The `Result:` line of
each header is the expected verdict.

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

Checked with herd7 7.58 and the memory model of the Linux tree, on
2026-11-26. Each test takes about 25 s.
