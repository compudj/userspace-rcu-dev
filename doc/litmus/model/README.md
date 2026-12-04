<!--
SPDX-FileCopyrightText: 2026 EfficiOS Inc.

SPDX-License-Identifier: CC-BY-4.0
-->

# A copy of the Linux kernel memory model

This directory holds the files which herd7 needs to run the Linux
kernel memory model (LKMM): `linux-kernel.cfg`, `linux-kernel.cat`,
`linux-kernel.bell`, `linux-kernel.def` and `lock.cat`. `lock.cat`
also includes `cross.cat` and `cos-opt.cat`. Those come with herd7, so
they are not copied here.

## Where the files come from

They come from the rcu-txn work: a Linux tree which carries the RCU
pseudo-transaction patches. It is at
https://github.com/compudj/linux-dev, branch `rcu-txn`.
The five files are copied from its `tools/memory-model` directory, at
commit a6de24cbaf2b ("samples: Add a cache on RCU pseudo-transactions
with a lock per node"). That tree also holds commit 90aff78db146
("tools/memory-model: Let a grace period bound a plain load"). Neither
commit is upstream.

Except for one change, the five files are the same as in upstream
Linux from v6.15 to at least v7.4-rc4. Their last upstream change is
commit dcc5197839f2 ("tools/memory-model: Distinguish between syntactic
and semantic tags").

The one change is commit 90aff78db146, in `linux-kernel.cat`. It adds
`rcu-fence` to `nonrw-fence`. A plain load in an RCU read-side critical
section is then bounded by the grace period, also when another process
does the conflicting store after a release/acquire hand-off. Without it,
the LKMM reports a data race there.

Drop this copy once that change is merged upstream. The tests can then
run from the `tools/memory-model` directory of any kernel tree which
has it.

## How to run a test

From this directory:

    herd7 -conf linux-kernel.cfg ../TXN-steal.litmus

From the top of the source tree:

    herd7 -I doc/litmus/model -conf linux-kernel.cfg doc/litmus/TXN-steal.litmus

Both forms were checked with herd7 7.58.

## License

`linux-kernel.cat`, `linux-kernel.bell`, `linux-kernel.def` and
`lock.cat` are under GPL-2.0+, as their SPDX headers say.
`linux-kernel.cfg` has no header upstream. Its license is in
`linux-kernel.cfg.license`: GPL-2.0-only WITH Linux-syscall-note. The
COPYING file of the kernel applies this expression ("GPL-2.0 WITH
Linux-syscall-note") to the whole tree. `GPL-2.0` is the older SPDX
name of `GPL-2.0-only`. These files are an input of herd7. No library
or test code of userspace-rcu is built from them.
