<!--
SPDX-FileCopyrightText: 2026 EfficiOS Inc.

SPDX-License-Identifier: CC-BY-4.0
-->

# Fractal Trie: design overview

This document introduces the Fractal Trie (FT) of liburcu-cds.  It is
for developers who know C, RCU and tries, and who have not seen FT.

It says what FT is, how its parts fit together, and why each main
choice was made.  It stays at a high level.  Two other texts hold the
details:

- `include/urcu/fractal-trie.h` is the API reference and the contract
  with the caller;
- `doc/fractal-trie-locking.txt` is the locking specification.

When this document and the code disagree, the code is right.  Section
13 says where to read next for each topic.

Contents:

1. What FT is
2. Groups and tries
3. Keys
4. Node model
5. Readers
6. Writers
7. Bulk operations
8. Rank statistics
9. Memory
10. Compaction
11. Configuration
12. Debug and verification aids
13. Where to read next


## 1. What FT is

FT is an ordered map.  It maps keys, which are byte strings, to nodes
which the application owns.  It has four main properties:

- **Ordered.**  Keys are compared byte by byte, first byte first.
  This is also the order of big-endian integers.  FT answers exact
  lookups, prefix lookups, range lookups (`<`, `<=`, `>`, `>=`) and
  walks in key order.
- **Duplicates.**  Several nodes can have the same key.  They form a
  chain under that key.
- **Lock-free readers.**  A lookup or a walk runs inside an RCU
  read-side critical section.  It takes no lock and never waits for a
  writer.  One opt-in feature makes some rank queries take locks
  (section 5).
- **Concurrent writers.**  By default, inserts and removes on
  different parts of a trie run in parallel.

FT is a radix trie with 256-way nodes: each level consumes one key
byte.  A trie needs no rebalancing, so an update touches few nodes.
An update which changes few pointers is easy to publish to readers.
This is why FT is built on a trie.  The historical design note
(`doc/fractal-trie-design.txt`) gives the same reason.

### Main uses

- An ordered index with many readers and few to many writers: routing
  tables, name tables, indexes on integers or strings.
- Longest-prefix and partial matches, for example on names or paths.
- Bulk changes which readers see as one step: load a set of keys,
  replace all the keys under one prefix, remove a whole prefix.
  Section 7 describes them.

### What FT is not

- **Not a snapshot store.**  A reader sees each update as one atomic
  change, but two lookups in a row can see two different states.
- **Not a transactional store.**  The application cannot group several
  of its own updates into one atomic change.  The bulk operations of
  section 7 are the only multi-key atomic updates.
- **Not the owner of the nodes.**  The application allocates each node
  and frees it after a grace period.  FT owns only its internal
  structure.
- **Not bounded by itself.**  FT has no quota.  The application bounds
  the number of keys and the length of duplicate chains (see "Caller
  Duties" in the header).


## 2. Groups and tries

A **trie** (`struct cds_ft`) is one map.  A **group**
(`struct cds_ft_group`) is a set of tries which share two things:

- **the memory arenas.**  Every internal node of every trie of the
  group comes from the same allocator;
- **the configuration.**  The key length, the key map, the lookup
  optimization, the writer synchronization and the other group
  attributes of section 11.

An application creates a group with `cds_ft_group_create()`, then
tries in it with `cds_ft_create()`.  The group is bound to one RCU
flavor when it is created.

### Why groups exist

Groups exist mainly for the bulk operations.  They also let many small
tries share the memory floor of section 9.

A graft moves a whole subtree
from one trie to another without copying it: it changes a few pointers.
This works only if both tries agree on what a node is.  They must use
the same allocator, because the destination later frees the nodes it
received.  They must use the same key map and node encoding, because
the moved nodes are read as they are.  So a bulk operation between two
tries of different groups returns
`CDS_FT_STATUS_INVALID_ARGUMENT_ERROR`.

### Shared and exclusive tries

Each trie is in one of two modes.

| | Shared (the default) | Exclusive |
|---|---|---|
| Who may access it | RCU readers and writers, concurrently | One thread at a time, reader or writer |
| Who guarantees that | The library, with RCU and locks | The caller |
| How an update is made | Published atomically for readers | Plain stores |
| When memory is freed | After a grace period | At once |

An exclusive trie is a private trie.  The typical one is a staging
trie: the application fills it alone, then grafts it into a live trie.
Nothing can observe an exclusive trie in the middle of an update, so
the library does no synchronization there.  Section 6 gives the
details.

A trie becomes exclusive in three ways:

- by an attribute at creation (`cds_ft_attr_set_exclusive()`);
- by `cds_ft_make_exclusive()`, which waits one grace period so that
  readers leave;
- as the result of `cds_ft_detach()`, which returns the detached trie
  exclusive.

`cds_ft_make_shared()` turns it back into a shared trie.  It does not
block.

The exclusive mode is not the same as the `EXTERNAL_SYNC` writer mode
of section 6.  `EXTERNAL_SYNC` is a promise about writers only:
readers still run concurrently.  Exclusive is a promise about every
access.


## 3. Keys

A key is a sequence of bytes.  No byte value is reserved: a key may
hold any byte at any position, including zero.

### Length

A group has either variable-length keys (the default) or fixed-length
keys (`cds_ft_group_attr_set_key_len()`).

- The longest key is 256 bytes (`FT_MAX_KEY_LEN`).  A group may set a
  lower limit with `cds_ft_group_attr_set_max_key_len()`.
- The **NIL key** is the key of length 0.  It is a valid key.  In a
  variable-length group it is the smallest key.
- In a variable-length group, one key can be a prefix of another:
  "car" and "cart" are both valid.
- In a fixed-length group, every key has the group's length.

Some bulk operations need a variable-length group.  Section 7 gives
the rule for each.

For integer keys, the header provides conversions to the big-endian
form, such as `cds_ft_u64_to_key()` and `cds_ft_s64_to_key()`.  The
key order then matches the integer order.

### Key maps

By default the order of keys is the order of their byte values.  A
**key map** (`cds_ft_group_attr_set_key_map()`) changes the order of
the 256 byte values.  It is a pair of tables: from key byte to
**ordinal**, and back.  The trie stores and compares ordinals, so the
walk order follows the map.

The map must be a bijection: two byte values never share an ordinal.
The reason is the speculative lookup of section 5.  It checks its
result by comparing the stored key bytes with the searched bytes.  If
two bytes shared an ordinal, the descent would reach a node which that
comparison rejects.  An application which wants case folding
normalizes its keys before it calls FT.

### Stored keys

FT does not store the key in the node.  The key is spelled by the path
from the root to the node.  Many applications also keep the key in
their own structure, next to the `struct cds_ft_node`.  Two optional
group attributes tell the library where:

- `cds_ft_group_attr_set_speculative_key_offset()`: the offset from
  the node to the key bytes;
- `cds_ft_group_attr_set_key_len_offset()`: the offset from the node
  to the key length, a `size_t`.  It is used for variable-length keys.

With these offsets, an ordered walk copies the key of each result from
the application's structure.  Without them, it rebuilds the key from
the trie, by walking from the node up to the root.  Copying is faster.
The speculative lookup of section 5 also reads the stored key.  It
takes the offset as an argument of each call.

In return, the application keeps the stored key exact:

- the stored bytes are the bytes passed to the insert;
- they are there before the insert;
- they do not change while the node is in the trie.

A bulk operation can change the key of a node: it moves the node under
another prefix.  The library only reads the stored key.  It cannot
rewrite it, because it knows neither the layout nor the capacity of
the field.  So a trie whose stored keys do not match its positions
opts out, with `cds_ft_attr_set_speculative_keys(attr, false)`.  The
library then never reads the stored keys of that trie.  On such a
trie, look a key up with `cds_ft_eager_lookup_key()`.
`cds_ft_speculative_lookup_key()` compares the searched key with the
stored key, which does not match the key's position there.  The header
names these tries:

- a staging trie built for a graft under a non-empty prefix.  The
  application stores in each node the key it will have after the
  graft, not its key in the staging trie;
- the destination of a graft_swap, or of a merge_at which changes the
  prefix.  The application has a choice there.  It can rewrite the
  stored key of each moved node itself, and keep the speculative
  lookup.  Or it can opt the trie out;
- the result of a detach under a non-empty prefix.  The library
  creates it this way, because the detach removes the prefix from
  every key.


## 4. Node model

FT has three kinds of nodes.

| Kind | Owner | Role |
|---|---|---|
| Internal node | library | One level of the trie: up to 256 children, one per byte value |
| Compressed node | library | A run of key bytes with a single child |
| External node | application | A `struct cds_ft_node`, embedded in the application's structure |

The library also owns one **cell** per distinct key, described at the
end of this section.

### Internal nodes

An internal node maps a byte value to a child.  Its layout adapts to
the number of children, so that a sparse node stays small and a dense
node is read with one load.  There are two layout classes:

- **popcount nodes**, for few to many children.  The node holds a
  bitmap of the byte values present, then a dense array of child
  pointers;
- **the pigeon node**, for dense nodes.  It is an array of 256
  pointers, indexed by the byte value.

Each node has a power-of-two size.  On 64-bit architectures the sizes
are these (`src/fractal-trie/ft-tables.h`):

| Size | Layout | Most children |
|---|---|---|
| 32 B | popcount, two-level bitmap | 3 |
| 64 B | popcount, two-level bitmap | 6 |
| 128 B | popcount, two-level bitmap | 14 |
| 256 B | popcount, one-level bitmap | 28 |
| 512 B | popcount, one-level bitmap | 60 |
| 1024 B | popcount, one-level bitmap | 124 |
| 2048 B | pigeon | 256 |

When an insert fills a node, the node moves to the next size.  When
removes empty it, it moves to the size below.  The ranges of two
neighbour sizes overlap.  So a node which gains and loses one child in
turn does not change size each time.

### Finding a child with popcount

A descent does one child lookup per key byte.  This is the hottest
code of the library, so its shape matters.

A small trie node is often an array of key bytes next to an array of
pointers.  The Node4 and Node16 of adaptive radix trees are of this
kind.  A lookup then searches the byte array, with a loop or a chain
of compares.  The number of steps depends on the key, so the
processor cannot predict where the search ends.  Each wrong guess is a
branch misprediction.  The original FT design used such arrays
(`doc/fractal-trie-design.txt`, historical).

A popcount node has no search.  It computes the position of the child:

1. Test the bit of the byte value in the bitmap.  A clear bit means
   that the key is absent.  A set bit can lead to an empty slot, after
   a remove (section 6).  The lookup then loads NULL in step 3, with
   no extra test.
2. Clear the bits at and above that position, and count the bits
   which remain.  The count is the number of children with a smaller
   byte value.
3. Load the pointer at that index of the pointer array.

Step 2 is one population count ("popcount") of a masked word.
Processors have an instruction for it.  So a child lookup is a short
sequence of loads, shifts, masks and popcounts.  On 64-bit
architectures it has no search loop.  The number of branches does not
depend on the number of children.  The branches which remain are
these:

- before the lookup, the descent selects the code for the node's size.
  It reads the size from the tag bits of the pointer (see "Tag bits"
  below);
- the presence tests of step 1.  A lookup of a present key always
  takes them the same way, so they predict well;
- in a one-level node (below), a selection of one bitmap word out of
  four, by the top two bits of the byte value.

The bitmap has two forms, chosen so that the bitmap and the pointers
fill the node exactly:

- **One-level** (256 B to 1024 B).  The bitmap has 256 bits, in four
  64-bit words.  The index is the popcount of the words below the
  byte's word, plus the popcount of the masked word.  The four words
  are loaded at fixed offsets, whatever the byte value.  The popcounts
  of the lower words do not depend on each other, so the processor can
  run them in parallel.
- **Two-level** (32 B to 128 B).  A 256-bit bitmap is 32 bytes, which
  is the whole of the smallest node.  So the byte value is split into
  a high part and a low part.  A root bitmap says which high parts are
  present.  One small sub-bitmap per present high part says which low
  parts are present.  The lookup takes two presence tests and two
  popcounts.  In the 32-byte node, the root bitmap and the three
  sub-bitmaps fit in one 64-bit word, so one load brings them all.

The **pigeon node** does not need any of this.  A node with many
children can afford one pointer per byte value.  The lookup is one
indexed load, with no bitmap and no search.  The pigeon node still has
a bitmap.  Walks use it as a hint of which slots may be in use.  Point
lookups do not read it.

The same bitmaps serve the ordered walks and the rank queries of
section 8.  They find the neighbour of a byte value from the bitmap.
The bitmap does not give the number of children: a remove can leave a
bit set over an empty slot.  The child count is kept in the node
metadata (below).

**The build must enable the instruction.**  The code uses the
compiler's `__builtin_popcount()` family.  It is correct on every
target.  On x86, a compiler which is not told that the processor has
`popcnt` emits a software routine instead.  The two-level nodes also
use a masked popcount which needs BMI2 to be short.  The internal
header prints a compile-time warning on x86 when `-mpopcnt`, `-mbmi`
or `-mbmi2` is missing.  Its comment gives two costs: roughly 10 to
20% of lookup throughput in the project's microbenchmarks without
`-mpopcnt`, and about 10% on the project's DNS workload without
`-mbmi2`.  The check exists only on x86.  On the other architectures
the library prints no warning, whatever the compiler emits.  So build
the library with `-march=native`, or with these three options, for
example:

    CFLAGS="-O2 -march=native" ./configure

`-DCDS_FT_SUPPRESS_ISA_WARNING` silences the warning for a build which
targets an older processor on purpose.

### Tag bits

A pointer to a node carries the kind of the node in its low bits:

| Low bits | The pointer refers to |
|---|---|
| bit 0 = 0, bit 1 = 0 | an external node, or NULL |
| bit 0 = 0, bit 1 = 1 | a compressed node |
| bit 0 = 1 | an internal node; bits 1 to 3 give its size class |

The tag needs free low bits in the pointer.  This is why library nodes
are aligned on 16 bytes, and why a `struct cds_ft_node` must be
aligned on 8 bytes.

A reader therefore knows how to read a child before it loads it.  The
node needs no type field.  The first load from a node is already the
bitmap or the slot which the lookup needs.

### Compressed runs and the skip encoding

Long keys with few branches would give long chains of internal nodes
with one child each.  A **compressed node** replaces such a chain.  It
holds the bytes of the run and one child pointer.  A lookup compares
the run with the key in one step.  This is the path compression of
Patricia tries and of adaptive radix trees.

The **skip encoding** goes one step further (the code calls it
"skip-compressed").  On 64-bit
architectures, user-space pointers leave their high bits unused.  The
slot which would point to the compressed node then points directly to
that node's child, and the high bits hold the length of the run.  A
lookup which follows this pointer does not load the compressed node at
all.  It skips that many key bytes without comparing them.  Section 5
says how it stays correct.

The compressed node still exists.  The lookups which compare every key
byte, the range lookups and the writers need its bytes.  They reach it
through the parent pointer of its child (see "Node metadata" below).

The encoding is used when all of these hold:

- the group uses the `SPECULATIVE` lookup optimization (the default);
- the architecture has free high bits (7 bits on x86-64, 8 on the
  other supported 64-bit architectures);
- the process does not use address tagging, as far as the library can
  detect.

A group which uses the encoding refuses a node whose address has a bit
set in those high bits.

### External nodes and duplicate chains

An external node is a `struct cds_ft_node`: two pointers, `next` and
`prev`.  The application embeds it in its own structure and recovers
the structure with `cds_ft_entry()`.

All nodes with the same key form a **duplicate chain**.  The trie
points to the first node, the **head**.  The others follow through
`next`.  A lookup returns the head, and the application walks the
chain with `cds_ft_for_each_duplicate_rcu()`.  It never reads `next`
directly: the library keeps two tag bits in it.

A key is attached to the trie in one of two places:

- in a child slot of an internal node, or as the child of a compressed
  node, when the key ends below that node;
- in the metadata of an internal or compressed node, when the key
  ends exactly at that node.  This is how "car" is stored when "cart"
  also exists.

### Node metadata

The library keeps some data about each internal and compressed node
outside the node:

- the pointer to its parent;
- the key which ends exactly at the node, if any;
- the lock and state word, with the child count;
- the key count of section 8.

The allocator puts this metadata on other pages than the nodes.
Section 9 gives the reason.  A point lookup which ends on an external
node reads no metadata, with one exception below.  Metadata is read:

- when the key ends at an internal or compressed node;
- by the eager lookup at each slot which uses the skip encoding, to
  reach the bytes of the run;
- by the partial and longest-match lookups at each node of the path;
- by range lookups, walks and rank queries.

Every internal and compressed node has a pointer to its parent.  For
an external node, the cell holds it (below).  Walks, removes and the
key rebuild follow these pointers up.  So an iterator does not need to
record the path it came down.

### Cells

For each distinct key, the library allocates a small object, the
**cell** (32 bytes on 64-bit).  The head of the chain points to the
cell through `prev`.  The cell holds:

- a pointer to the current head of the key's chain;
- a pointer to the head's parent in the trie.  An external node has
  only two pointers, so it cannot hold its own parent pointer;
- the two links of the **ordered list**: a doubly-linked list of all
  cells of the trie, in key order.

The ordered list makes a step of an ordered walk a single pointer
load, in place of a climb and a descent in the trie.  Keeping the
links in a cell, and not in the application's node, has three reasons:

- `struct cds_ft_node` stays two pointers;
- the cell belongs to the key, not to one node.  When the head of a
  chain changes, the cell stays and only its head pointer changes;
- the library can move cells.  Compaction packs them in key order, so
  that a long walk reads memory in sequence.

A group can turn the ordered list off
(`cds_ft_group_attr_set_ordered_list()`).  The cells keep their size.
Only their links go unused.  Compaction still moves the cells, so
that their old ranges do not stay resident (section 10).  Section 11 gives the trade-off.

### Example

A variable-length trie holds the keys "car", "cart", "cat" and "dog".
Two nodes have the key "cat".

```
root (internal, 32 B)
 |
 +-- 'c' --> [compressed: "a"] --> N1 (internal, 32 B)
 |                                  |
 |                                  +-- 'r' --> N2 (internal, 32 B)
 |                                  |            |   ends here: "car"
 |                                  |            +-- 't' --> "cart"
 |                                  |
 |                                  +-- 't' --> "cat" --next--> "cat"
 |
 +-- 'd' --> [compressed: "og"] --> "dog"

ordered list of cells:   car <-> cart <-> cat <-> dog
```

- The root consumes the first byte of every key.
- "a" and "og" are compressed runs.  With the skip encoding, the root
  slot for 'c' points directly to N1 and holds the length 1.  The root
  slot for 'd' points directly to the node "dog" and holds the
  length 2.
- "car" ends at N2, which also has a child.  So it hangs on N2
  itself, not in a child slot.
- The two "cat" nodes are one duplicate chain, with one cell.


## 5. Readers

Every read runs inside an RCU read-side critical section of the
group's flavor.  The caller opens it.  The nodes a read returns stay
valid until the caller closes it.

### Why readers take no lock

The read side is the primary target of the design.  A reader which
takes no lock writes to no shared memory, so readers scale with the
number of CPUs and never wait for a writer.  The cost moves to the
writers.  They must publish every change in a form which a reader can
cross at any moment, and they must free memory only after a grace
period.

The structure also has no cycle at any moment.  So one descent, and
one step of a walk, end in bounded time whatever the writers do.  Two
limits apply.  A walk beside writers which insert keys ahead of it has
no fixed length.  And a rekey (section 7) can make a read start over.

This concerns the lookups, `cds_ft_next()`, `cds_ft_prev()`, and the
n-th and skip queries.  The trie keeps a move count, which each rekey
changes in its own commit.  While a rekey runs, a read compares this
count before and after its work.  If the count changed, the read starts
over.  So a lookup does not miss a moving key, and a query counts it
exactly once.  Inserts and removes do not change the count.  The read
never waits for the rekey.  After 3 failed tries, it takes a *hold*.
New rekeys then wait until the read ends, and at most 8 more can commit
before that.  Beside other writers, the result of a query is
approximate, as when no rekey runs (section 8).

Under `EXTERNAL_SYNC`, a trie with rekey always does this check.  Each
step of a walk then descends from the root.

There is one exception to "no lock", and it is opt-in.  With
`cds_ft_group_attr_set_rank_reader_promote()`, a count, n-th or skip
query of section 8 may take node locks for a short time.

An application can take a hold too, with `cds_ft_rekey_hold_sync()`.  A
scan under a hold sees no key move, so it returns each key once.

### Point lookups

A point lookup searches one key.  There are three forms.

| Function | What it does | Who compares the key |
|---|---|---|
| `cds_ft_eager_lookup_key()` | Compares each compressed run on the way down | the library, at each step |
| `cds_ft_lookup_candidate_key()` | Skips the runs and returns a candidate | the caller, afterwards |
| `cds_ft_speculative_lookup_key()` | The candidate lookup, then one `memcmp()` with the key stored in the node | the library, once at the end |

The speculative lookup is the recommended one.  Its idea: do not
compare the skipped bytes on the way down, and compare the whole key
once at the end.  The descent then loads fewer cache lines, mostly for
keys with long runs, such as names and paths.  The final comparison
reads the application's node, which the caller is about to use anyway.
If the comparison fails, the key is not in the trie.

This needs the key in the application's node, so the caller passes its
offset.  The eager lookup needs no stored key.

The group attribute `lookup_optimization` decides whether the trie
uses the skip encoding of section 4.  `SPECULATIVE`, the default, uses
it.  This favours the candidate and the speculative lookups.  `EAGER`
does not use it, which favours the eager lookup.  Every lookup works
in both encodings, and gives the same result.

Two more lookups search prefixes of a key:

- `cds_ft_lookup_partial_key()` returns the longest stored key which
  is a prefix of the searched key;
- `cds_ft_lookup_longest_match_key()` reports how far the searched key
  matches the trie, even where no key ends.

### Range lookups and ordered walks

`cds_ft_lookup_ge()`, `_gt()`, `_le()` and `_lt()` find the nearest
key on one side of a given key.  `cds_ft_lookup_first()` and
`cds_ft_lookup_last()` find the two ends.  `cds_ft_next()` and
`cds_ft_prev()` step to the neighbour key.

A step works in one of two ways:

- with the ordered list, it follows one link of the current cell;
- without it, it climbs to the first ancestor which has a child on the
  wanted side, then descends to the nearest key there.

Three loops are built on these:

- `cds_ft_for_each_rcu()` and its reverse visit each key through an
  iterator;
- `cds_ft_for_each_duplicate_rcu()` visits the nodes of one key;
- `cds_ft_for_each_batched_rcu()` walks the ordered list with no
  iterator.  It fetches many cells per library call, so it is the
  fastest way to scan many keys.  It needs the ordered list.

A walk can be limited to the keys under one prefix
(`cds_ft_iter_set_prefix_len()`).

### Iterators

A `struct cds_ft_iter` holds the input key of a lookup and its result:
the key, the node, the status and a **cached position**.  The cached
position is a pointer into the trie.  It lets the next operation
start from where the last one ended.

That pointer is protected by RCU, so the two cache modes differ in
what they ask of the caller:

| Mode | Behaviour | The caller must |
|---|---|---|
| `CDS_FT_ITER_CACHED` (default) | Keeps the position between operations | Stay in one read-side section from the lookup to the operation which reuses the position |
| `CDS_FT_ITER_UNCACHED` | Drops the position after each operation and copies the key into the iterator | Hold the section only during each operation and while it uses the node |

The uncached mode is for loops which block or take locks between two
steps.  Each step then descends again from the root by the saved key.

A cached iterator which must leave its read-side section between two
steps calls `cds_ft_iter_bind_key()` first.  The next step then
descends again from the root by the key.

### What a reader can observe during an update

- **Each update is one step.**  A reader sees the trie before the
  update or after it, never in between.  This holds for a point update
  and for a whole bulk operation.
- **Two reads are two moments.**  Nothing ties two lookups, or two
  steps of a walk, to the same state.  A walk beside writers is not a
  snapshot: a key inserted or removed during the walk may or may not
  be seen.
- **One lookup can span several updates.**  A range lookup, or one
  step of a walk, is not a snapshot either.  It reads each node
  without a lock, so in-place updates (section 6) can change a node
  while the lookup scans it.  The lookup can even read a node as empty
  while the node holds children.  It then climbs and goes on to the
  next key.  So it can skip a key inserted during the lookup and
  return a key further away.  It does not miss a key which was present
  during the whole lookup, except in the next case.
- **A cached position can be out of date.**  A walk is at a key, and
  another thread removes that key.  The next step can then use the
  neighbours which the key had when it was removed.  So it can miss a
  key inserted after that, and return a key which was removed before
  the step.  An iterator in the uncached mode does not do this: it
  descends again from the root at each step.  A cached iterator does
  the same for one step after `cds_ft_iter_bind_key()`.
- **A removed node stays readable.**  A reader which already holds a
  node can keep reading it, and can keep following its `next`, until
  it leaves its read-side section.  This is why the application frees
  a node only after a grace period.
- **A moving key stays visible.**  A rekey moves keys inside one trie
  (section 7).  While a rekey runs, a lookup checks if a rekey
  committed during its descent.  If one did, it starts over, so it
  does not miss a moved key.  All lookups by key do this.  So do the
  range lookups, `cds_ft_next()`, `cds_ft_prev()`, and the n-th, skip
  and count queries.  With the root split counter, `cds_ft_count_keys()`
  does not check: it adds up counters, and reads no node (section 8).
  The batch scans do not check either: they can skip keys while a rekey
  runs.  Only groups which opt in to rekey pay this cost.  The full
  list, and the rules under `CDS_FT_WRITER_EXTERNAL_SYNC`, are at
  `cds_ft_group_attr_set_rekey()`.
- **Some counts are approximate while writers run.**  Section 8 gives
  the cases.

A reader may also load a pointer which a writer is in the middle of
publishing.  The pointer then carries a tag.  The reader resolves it
through the transaction engine and gets the old or the new value.  It
does not wait.  The next section explains this.


## 6. Writers

### The point updates

The point updates change one key:

- `cds_ft_insert()` adds a node and allows duplicates;
- `cds_ft_insert_unique()` adds a node unless the key exists;
- `cds_ft_insert_replace()` and `cds_ft_replace()` put a node in the
  place of another;
- `cds_ft_remove()` removes one node;
- `cds_ft_remove_all()` removes the whole chain of a key.

A point update needs no read-side section from its caller: it opens
its own.  The exception is a node or a cached iterator which the
caller got from a lookup.  The caller must then have stayed in one
read-side section since that lookup.

### Writer synchronization modes

How writers exclude each other is a group attribute
(`cds_ft_group_attr_set_writer_sync()`).  Readers are lock-free in
every mode.

| Mode | Who excludes writers | Writers in parallel | Choose it when |
|---|---|---|---|
| `CDS_FT_WRITER_LOCK_FINE` (default) | The library, with one lock per node | Yes, when they change different nodes | Several threads write |
| `CDS_FT_WRITER_LOCK_COARSE` | The library, with one lock per trie | No | Writes are rare, or one thread writes |
| `CDS_FT_WRITER_EXTERNAL_SYNC` | The application | No | The application already has a lock, or a single writer thread |

In every mode an update is published to readers in the same way.  The
modes change only what a writer does to keep other writers out.

### How an update is built and published

Every update follows three phases: build, publish, reclaim.

1. **Build.**  The writer allocates the new nodes and fills them.  No
   reader can reach them yet, so plain stores are enough.
2. **Publish.**  The writer makes the new nodes reachable, and the old
   ones unreachable, in one atomic step.
3. **Reclaim.**  The writer hands the old nodes to `call_rcu()`.  They
   are freed after a grace period, when no reader can still hold them.

Small changes skip the build:

- an insert whose byte value is above every child of the node, and
  which finds a free slot, stores the child in place.  In a popcount
  node only the end works: the new pointer goes after the others, so
  no pointer which a reader may be loading moves.  The writer holds the
  node's lock, or
  the trie-wide lock under `COARSE`;
- a remove which does not make the node move to the size below
  (section 4) clears the slot in place.  The bit stays set in the
  bitmap, so the other pointers keep their positions.  A reader which
  comes to the slot loads NULL.

Only a node which must grow, shrink or take a child in the middle is
copied.

The hard part is the publish step.  A single pointer store is atomic
by itself.  But most updates change several words: a child slot, the
parent pointers of the children, the links of the ordered list, a
duplicate chain, the key counts.  A reader which sees only some of
them would see a trie which never existed.

### The transaction engine

FT publishes a set of words with the single-writer transaction engine
of liburcu (`include/urcu/rcu-txn-sw.h`).  A writer first **records**
each word it wants to change, with its new value.  Then it
**commits**.  A commit has three steps:

1. **Park.**  It stores a tagged pointer to a small object, the
   **proxy**, in each recorded word.  The proxy holds the old value
   and the new value of that word.
2. **Flip.**  It stores once into a selector word, which all proxies
   of the commit share.  Before this store, every proxy resolves to
   its old value.  After it, every proxy resolves to its new value.
3. **Settle.**  It replaces each proxy with the plain new value.

A reader which loads a tagged pointer resolves it through the proxy
and the selector.  The selector changes once, so all the words of one
commit switch together.  A reader never waits for the settle.

The engine is called single-writer because it does not arbitrate
between writers.  A park does not check what the word held before.
Something else must ensure that only one writer records a given word
at a time.  In FT this is the lock of the word, described below.  The
price of this choice is paid by writers, in locks.  What it buys is a
cheap commit and a read side which only tests one tag.

A commit with a single record needs no proxy: one store is already
atomic.

The descriptor which holds the proxies of a commit is freed like a
node, after a grace period.

### Node locks, in summary

This is a summary.  `doc/fractal-trie-locking.txt` is the reference.

Under `FINE`, each node has a lock bit in its state word.  The rule
is: **the lock of a word depends on the word, not on the operation.**
For example, the child slots of a node are covered by that node's
lock, and the parent pointer of a node by its parent's lock.  A writer
must hold the lock of every word it records.  The library checks this
in every build, and stops the process otherwise.

A point update works in **attempts**:

1. It descends to the key without any lock.
2. It takes the locks of the nodes it will change.  Each take is a
   single compare-and-swap which never waits.
3. It checks again, under the locks, what it read in step 1.
4. If a lock is refused or a check fails, it releases everything and
   starts a new attempt.
5. Otherwise it records its changes, commits, then releases the locks.

Because a take never waits while the writer holds another node lock,
writers cannot deadlock on node locks.  They can livelock instead: two
writers can refuse each other's locks again and again.  A per-trie
queue, the **escalation lane**, bounds this.  A writer which keeps
losing takes its turn in the lane.  From then on, another writer which
tries to take a node it needs is sent to queue on the lane.  If that
is not enough, every writer of the trie queues on the lane until the
losing update ends.  The lane is for progress only.  It protects no
data.

Under `COARSE`, every writer takes the trie-wide writer lock and no
node lock.  Under `EXTERNAL_SYNC`, the library takes neither.

### The life of one insert

The figure shows one insert of a new key on a shared `FINE` trie, when
the node which receives the key must grow.  The left column is the
writer.  The right column is what a reader can find at that time.

```
writer                                    a reader finds
----------------------------------------  ------------------------------
open a read-side section,
  check the bulk gate (section 7)
descend to the parent of the new key      the old node
lock the nodes to change, check again     the old node
allocate a larger copy of the node,       the old node
  add the new child to the copy
record: parent slot -> copy,
  parent pointers of the children,
  cell into the ordered list
commit:
  park the proxies                        the old node (through a proxy)
  flip the selector                       the copy, with the new key
  settle                                  the copy
release the locks, close the section
call_rcu(old node)                        the copy; a reader which came
                                            earlier may still be in the
                                            old node
... a grace period ends ...
the old node is freed                     the copy
```

The locking and the build are interleaved in the code.  The figure
puts them in a simple order.

### Exclusive tries

On an exclusive trie no other thread exists, reader or writer.  So
every protection above protects nothing, and the library skips all of
it:

- a record is a plain store, done at once;
- a commit parks no proxy and allocates no descriptor;
- no node lock and no trie-wide lock is taken;
- no grace period is waited for;
- a replaced node is freed at once.

The operations run the same code.  The difference sits inside the
record and commit calls.  The design note
`doc/design/ft-exclusive-plain-store.md` gives the motivation: the
build of a staging trie and the drain of a detached trie are the long
phases of a bulk replace, and they run on exclusive tries.

One consequence for the caller: on an exclusive trie, a cached
iterator position does not survive the caller's own updates.  The
memory may be freed at once.  Call `cds_ft_iter_bind_key()` before the
update.


## 7. Bulk operations

A bulk operation moves or combines whole subtrees.  Its cost does not
grow with the number of keys moved, or grows much less than one insert
per key.  Readers see the whole operation as one step.

### The operations

| Function | What it does |
|---|---|
| `cds_ft_graft()` | Attaches the whole content of a source trie under a prefix of the destination.  The destination must have nothing under that prefix.  The source ends empty. |
| `cds_ft_graft_swap()` | Exchanges the content under a prefix of the destination with the content of another trie.  Readers see the old content or the new one, never an empty prefix. |
| `cds_ft_detach()` | Removes everything under a prefix and returns it as a new trie.  The keys of the new trie are relative to the prefix. |
| `cds_ft_merge()` | Moves the keys of the source under a prefix into the destination, under the same prefix.  The destination may already hold keys there.  Chains of equal keys are joined. |
| `cds_ft_merge_at()` | The same, but the keys change prefix on the way: source prefix out, destination prefix in. |
| `cds_ft_rekey_graft()`, `cds_ft_rekey_merge()` | Move the keys under one prefix to another prefix of the same trie.  The first needs an empty destination prefix.  The second merges into it. |

Two patterns use them.

**Bulk load.**  Fill a staging trie alone, with no lock and no RCU
cost.  Make it exclusive.  Graft it into the live trie.  The graft
does not copy the keys.  A graft under a non-empty prefix holds back
only the writers at that prefix.  A graft at the root, or into a trie
with uncounted rank nodes (section 8), holds back every writer of the
trie.  With uncounted nodes, that time grows with the number of
uncounted nodes in the grafted subtree.

**Bulk removal.**  Detach a prefix.  The detach waits one grace period
and returns an exclusive trie.  The application then removes and frees
its nodes directly.  The header gives the cost as a single grace
period, with no `call_rcu()` per node.

### What each operation requires

| Operation | Source | Destination | Group |
|---|---|---|---|
| graft | another trie of the group, exclusive | nothing under the prefix | variable-length keys, unless the prefix is empty |
| graft_swap | another trie of the group, exclusive | any | variable-length keys, unless the prefix is empty |
| detach | (none) | any; returns `CDS_FT_STATUS_NOT_FOUND` if nothing is there | variable-length keys, unless the prefix is empty |
| merge, merge_at | another trie of the group, exclusive | any | with fixed-length keys, the two prefixes of merge_at have the same length |
| rekey | the same trie; the two prefixes must not overlap | empty for `rekey_graft` | opted in with `cds_ft_group_attr_set_rekey()`, else `CDS_FT_STATUS_NOT_SUPPORTED`; the trie reads no stored keys, else `CDS_FT_STATUS_INVALID_ARGUMENT_ERROR`; with fixed-length keys, the two prefixes have the same length |

**Why the source must be exclusive.**  A cross-trie operation consumes
its source.  If the source were shared, the operation would have to
exclude the writers of two tries, and two such operations in opposite
directions would need a lock order between tries.  With an exclusive
source, the operation takes only the locks of the destination.
`cds_ft_detach()` returns its result exclusive, so "detach, then graft
or merge" needs no extra step.

**Why rekey is opt-in.**  A move inside one trie cannot use an
exclusive source: readers use the source and the destination at the
same time.  To stay correct, the lookups by key, the range lookups and
the n-th and skip queries of the trie must be able to detect a move in
progress (section 5).  A trie
which never rekeys
should not carry that path.  A rekey also cannot rewrite keys stored
by the application, so the trie must not read stored keys (section
3).

### Refusals

A refused operation changes nothing in either trie.  The header lists
the status of each refusal.  `CDS_FT_STATUS_BUSY_ERROR` means that the
source is not exclusive.  Contention never causes it.

### Bulk operations and other writers

A bulk operation must not meet a point update in the middle of the
region it moves.  Under `FINE` it does not use node locks for that.
It switches the trie to another mode for its duration:

1. it raises a flag on the trie, the **bulk gate**;
2. it waits one grace period.  A point update runs inside its own
   read-side section (section 6).  So when the grace period ends, the
   point updates which were already running have ended;
3. from then on, every writer of that trie takes the trie-wide writer
   lock.

So while a bulk operation runs, the writers of that trie run one at a
time.  The caller needs no lock of its own.  The choice keeps the bulk
operations simple: inside the gate they are written as if they were
alone.  It costs the point writers their parallelism for the time of
the operation.

Two consequences for the caller:

- a bulk operation may wait for a grace period.  It must not be called
  inside a read-side section;
- bulk operations on one trie run one after the other.

One case avoids the gate.  A graft under a non-empty prefix is done as
a point update, when the trie uses none of the uncounted-node
attributes of section 8.
It takes the node locks which an insert at that prefix takes, and it
waits for no grace period.  This makes the bulk-load pattern cheap for
the other writers (`doc/design/ft-graft-point-op.md`).


## 8. Rank statistics

Some queries ask about positions in the key order:

- how many keys the trie holds, or holds under a prefix
  (`cds_ft_count_keys()`, `cds_ft_count_keys_prefix()`);
- which key is the n-th (`cds_ft_lookup_nth()`,
  `cds_ft_lookup_nth_last()`);
- move an iterator by n keys (`cds_ft_iter_skip_forward()`,
  `cds_ft_iter_skip_reverse()`).

They count distinct keys.  A chain of duplicates counts once.

Without rank statistics (the default), these queries work by walking
the keys.  With `cds_ft_group_attr_set_rank_stats()`, each node keeps
the number of keys below it.  A query then skips whole subtrees, and
its cost follows the depth of the trie, not its size.

### Why some nodes keep no count

Each insert of a new key changes the count of every node from the key
up to the root.  So does each remove of the last node of a key.  So
all such writers
change the root's count, and under `FINE` they all take the root's
lock.  Rank statistics alone therefore remove most of the writer
parallelism.

The answer is to leave the top of the trie **uncounted**.  An
uncounted node keeps no count.  Writers stop their count updates
below it and no longer meet.  A query which needs the count of an
uncounted node adds up the counts of its children, so queries become
slower.  Three attributes choose the uncounted nodes:

| Attribute | Uncounted nodes | Effect |
|---|---|---|
| `cds_ft_group_attr_set_rank_uncounted_depth()` | Every node above a fixed depth, in key bytes | A fixed trade: writers spread out, count queries slow down |
| `cds_ft_group_attr_set_rank_dynamic()` | Chosen at run time: a node on whose lock writers often collide becomes uncounted, and becomes counted again when its writes stop | Follows the workload.  Only `FINE` writers do it |
| `cds_ft_group_attr_set_rank_root_split()` | The root.  Each writer adds its change to a per-CPU counter instead | `cds_ft_count_keys()` sums the per-CPU counters, without walking |

In the dynamic mode, a node whose writes stopped stays uncounted until
something visits it.  Three things make nodes counted again:

- a writer which finds a cold uncounted node;
- a call to `cds_ft_rank_stats_recount()`, which also exists in a
  resumable form;
- a rank query (count, n-th or skip) which finds one, with
  `cds_ft_group_attr_set_rank_reader_promote()`.  This is the one case
  where a read takes locks.

A bulk operation moves nodes to another depth.  With uncounted nodes,
it decides again which of the moved nodes keep a count.  It visits the
uncounted nodes it moves, the nodes it builds, and, when the keys get
shorter, the counted nodes which move into the uncounted top.  That
costs time in the number of these nodes.

### What is exact, and when

| Configuration | With no writer running | While writers run |
|---|---|---|
| Rank statistics off | Exact | The result of a walk beside writers |
| Rank statistics, every node counted | Exact | A count read from one node is the count at one moment |
| Uncounted nodes (depth or dynamic) | Exact | Approximate.  The sum over the children is not atomic: it can count a key removed from one child and a key inserted later in another |
| Root split counter | Exact | `cds_ft_count_keys()` can be wrong, in either direction, by the inserts and removes in progress.  The other rank queries read the root as an uncounted node: approximate, as in the row above |

Point lookups and ordered walks do not use the counts.  Rank
statistics do not change their cost.


## 9. Memory

### What the library allocates

The application allocates the external nodes.  The library allocates
the rest from the group's **arenas**: internal nodes, compressed nodes
and cells.  There is one arena per node size and kind.

An arena is a list of **ranges**.  A range holds an array of nodes of
one size.  The metadata of these nodes is in another part of the
range, on other pages (section 4).  The reason is the read side.
Most lookups read only node bodies.  So the bodies are packed
together, and the metadata is kept out of the reader's cache and TLB
footprint.  One
effect follows: the resident memory of a trie is larger than the
memory its readers touch.

On 64-bit architectures a range holds 2 MiB of nodes.  By default the
library asks for transparent huge pages for it
(`CDS_FT_OPTIMIZE_THROUGHPUT`).  The cost is a floor per group: each
arena which the group touches faults a huge page.  The header records
a measurement: a group with one trie of 7 keys used 12.6 MB to 18 MB
of resident memory, and 53 KB with
`CDS_FT_OPTIMIZE_RSS`, which asks for small pages.  A program with
many small tries puts them in one group, or selects
`CDS_FT_OPTIMIZE_RSS`.  When transparent huge pages are off
system-wide, both settings behave like `RSS`.

The NUMA placement of the arenas is a group attribute too.  The
default follows the memory policy of the process when it has one.
Otherwise the library spreads its arenas over the allowed nodes, 2 MiB
at a time.  A trie is shared, and it is read at random places.
Putting it all on the node of the thread which built it would make
every other node pay.

The header also offers an allocator for the application's own nodes,
`cds_ft_external_arena_create()`.  It serves the key comparisons of
the lookups.  The fastest comparison uses wide loads which may read
past the end of a key.  A key lookup takes the number of readable
bytes which follow the caller's key (`key_readable_pad`), and uses
that comparison with 32 or more.  The external arena gives each of its
allocations at least 32 readable bytes after its end, so the same
loads are safe on a stored key.

### Freeing: call_rcu

On a shared trie, a node which an update replaces or removes may still
be in use by a reader.  The library frees it through `call_rcu()`,
after a grace period.  Two duties of the application follow:

- **let grace periods end.**  Keep read-side sections short.  Under
  QSBR, report quiescent states.  A loop which removes many keys in
  one read-side section keeps all the retired memory until it leaves
  the section;
- **run enough call_rcu workers.**  With concurrent writers, create
  per-CPU workers with `create_all_cpu_call_rcu_data()`.  One default
  worker cannot keep up.

On an exclusive trie the library frees at once.

When the last node of a range is freed, the arena gives the pages of
the range back to the system (`MADV_DONTNEED` on Linux).  It keeps a
few empty ranges mapped for reuse, and unmaps the others.  One range
is not given back while it has unused slots: the one which the arena
currently allocates from.  Otherwise a single node which comes and
goes would release and fault the range each time.

### Per-CPU slab caches

With `CDS_FT_OPTIMIZE_THROUGHPUT`, each CPU keeps a small cache of
free slots for each arena.  Without it, every allocation and every
free of every writer would take the arena's lock.  The caches do two
things:

- a CPU allocates from its cache, and frees to it, without the arena's
  lock.  A cache keeps at most 4 KiB of free slots per arena;
- a CPU gathers the slots which wait for a grace period into batches
  of up to 32, and makes one `call_rcu()` per batch.  After the grace
  period, it keeps some of these batches for its next allocations.

The cost is resident memory.  A cached free slot keeps its whole range
resident, and so does a batch which waits to be full.  With
`CDS_FT_OPTIMIZE_RSS` there is no cache.

### What the application must call

| To get this | Call |
|---|---|
| Memory freed by removes, back in the arenas | `cds_ft_group_cache_shrink()`.  It empties the per-CPU caches and batches of the group and waits for the pending frees. |
| Dense ranges after heavy churn | `cds_ft_compact()` on each trie of the group (section 10) |
| The lower resident memory after a compaction | The `rcu_barrier()` of the group's flavor, after `cds_ft_compact()` or `cds_ft_compact_end()` |
| All memory of a group returned | Empty and destroy each trie (`cds_ft_destroy()`), then `cds_ft_group_destroy()`, which waits for the pending frees |

`rcu_barrier()` alone does not empty the caches: a batch which is not
full has not started its grace period.  The library has no background
thread, so it never empties a cache on its own while the application
is idle.

None of these calls may be made inside a read-side section.


## 10. Compaction

This section gives the scheme and its reasons.
`doc/design/ft-compaction.md` goes deeper into each step.

### Why compaction exists

The allocator gives a new node the next free slot of its size.  So
the place of a node in memory depends on when it was allocated, not on
its key.  Two things then spread a trie over memory:

- **churn.**  After many inserts and removes, the nodes of one path
  sit in many ranges, and many ranges are almost empty.  A range with
  one live node stays resident as a whole;
- **grafts.**  A grafted subtree keeps the nodes of its staging trie.
  They were allocated at another time than their new neighbours.

Lookups then touch more pages for the same keys, and the process
keeps more memory than the keys need.

FT does not fight this inside updates.  Keeping nodes in a good place
at each insert and remove would make every update slower, and updates
hold locks.  The design leaves it to one separate operation, which the
application runs when it chooses.  `cds_ft_compact()` moves the
library's nodes of one trie into fresh, dense ranges.

### What a pass moves, and in which order

A **pass** visits the keys of the trie in key order.  For each key it
does two things:

1. It descends from the root along the key.  Each internal node and
   each compressed node on the path, which this pass has not moved
   yet, is copied to a fresh slot.
2. It copies the cell of the key to a fresh slot, with the ordered
   list on or off.

The fresh slots come from ranges which belong to the pass.  No other
allocation lands in them.  So the copies are packed one after the
other, in the order the pass makes them:

- **internal and compressed nodes** end up in the order of a
  depth-first descent.  The nodes of one path are neighbours in
  memory.  The comment at the top of `ft-compact.h` records that other
  orders were measured and that they all tie.  What matters is that
  the nodes are dense again.  So the code uses the simplest order;
- **cells** end up in key order.  A walk of the ordered list then
  reads memory in sequence, which the processor prefetches well;
- **external nodes are never moved.**  They belong to the
  application.

A pass handles runs behind the skip encoding too.  The compressed node
moves.  The slot above it holds a pointer to the run's child, not to
the compressed node, so that slot does not change.

### How one move is published

A move is an ordinary update of section 6: build, publish, reclaim.

1. The pass allocates the new slot and copies the node.  No reader
   can reach the copy.
2. One commit switches every pointer to the node: the slot of the
   parent, and the parent pointers of the children.  The same commit
   marks the old copy as dead.  A writer which still holds a pointer
   to the old copy finds the mark when it locks the node, and starts
   again.
3. The old copy goes to `call_rcu()` and is freed after a grace
   period.  On an exclusive trie it is freed at once.

So a reader finds the old copy or the new one, with the same content.
A reader which is inside the old copy when the commit happens finishes
there.  Its memory stays valid until the reader leaves its read-side
section.  A moved cell is switched in the ordered list in the same
way: both neighbours change together.

### How memory comes back

Old ranges give their pages back as section 9 describes.  When the
pass ends, its own ranges join the arenas as ordinary ranges.

An old range is returned only when every node in it is freed.  Nodes
of other tries of the group keep it resident.  So do nodes which
writers allocate into it during the pass.

On a shared trie the frees wait for grace periods.  So the resident
memory drops after the `rcu_barrier()` of the group's flavor, not when
the pass returns.

Memory rises first: the old copies wait for a grace period.  A step is
one read-side section, so no grace period ends during a step.  Small
steps let grace periods end often, and keep this peak low.

### The API

There are two forms.

**One call.**  `cds_ft_compact()` runs a whole pass.

**Resumable.**  The caller drives the pass in steps:

    if (cds_ft_compact_begin(ft, &state) != CDS_FT_STATUS_OK)
            return;
    do {
            status = cds_ft_compact_step(state, batch);
    } while (status == CDS_FT_COMPACT_MORE ||
             status == CDS_FT_COMPACT_BUSY);
    cds_ft_compact_end(state);

A step stops at the first key boundary where it has moved `batch`
objects or more (0 selects a default of 64).  It counts internal
nodes, compressed nodes and cells.  It remembers the key it stopped
at.  The trie is valid after every step.

A step returns `CDS_FT_COMPACT_BUSY` when writers kept changing its
key.  The next step resumes at that key.  It returns
`CDS_FT_COMPACT_OOM` when an allocation failed.  The node then stays
where it was.  The caller may free memory and step again, or end the
pass.  `cds_ft_compact_end()` keeps the work done so far.

Only one pass is open on a trie at a time.  A second
`cds_ft_compact_begin()` returns `CDS_FT_STATUS_BUSY_ERROR`.  The
header gives every status.

### What runs beside a pass

- **Readers** always run.
- **Point writers** run beside a step on a `FINE` trie.  Each move
  takes the node locks which cover the words it changes, as a point
  update does (section 6).  It first plans the move without locks,
  then checks the plan under the locks.  If a writer changed that
  part of the trie in between, the plan is stale: the step descends
  along the key again.  After several lost tries it returns
  `CDS_FT_COMPACT_BUSY`.  A key which keeps losing takes the
  escalation lane, as a point update does, so a pass completes beside
  steady writers.
- **Bulk operations** run between two steps, not during one.  Each
  step checks the bulk gate on its own, as a point update does.  A
  step which finds the gate raised waits for the bulk operation on the
  trie-wide writer lock.
- Under `COARSE`, each step takes the trie-wide writer lock.  Under
  `EXTERNAL_SYNC`, the caller excludes the other writers around each
  step.

`doc/fractal-trie-locking.txt` gives the locks of a step.

### What an open pass costs

From `cds_ft_compact_begin()` to `cds_ft_compact_end()`:

- **the slab caches of the whole group are bypassed.**  The pass first
  empties them.  Then every free in the group goes straight to its
  arena.  This covers every trie of the group and every thread, also
  while the caller pauses between two steps.  The reason: a free slot
  kept in a cache counts as live, so it would keep an old range from
  becoming empty.  The cost is the arena lock on each free;
- **each step is one read-side section.**  No grace period ends during
  a step, so a step delays reclaim for every user of the RCU flavor.
  A small batch shortens the step.  A step which meets writers can
  also wait for their locks inside that section, for about 10 ms at
  most (a bound from the header, not a measurement);
- **point writers of the trie may queue** while a key of the pass
  holds the lane.

So a pass which stays open without stepping costs every writer of the
group the slab caches, for no progress.

### When and how to run it

- Run it after the events which spread the trie: a period of heavy
  inserts and removes, or a set of grafts.  A trie which only grows by
  inserts, or which rarely changes, gains little.
- Run it on each trie of the group, to move the nodes of all of them
  out of the old ranges.
- For a large trie beside live traffic, use the resumable form with a
  small batch, and pause between steps.
- Under QSBR, `cds_ft_compact()` reports quiescent states for the
  calling thread between its steps.  With the resumable form, the
  caller reports them between steps.
- Never call it inside a read-side section, and hold no node across
  it.


## 11. Configuration

A group's attributes are set on a `struct cds_ft_group_attr` before
`cds_ft_group_create()`.  They do not change afterwards.  A NULL
attribute pointer selects the defaults.

The tables below collect the attributes which the sections above
describe.

### Group attributes

Each setter is `cds_ft_group_attr_set_<name>()`.

| Name | Default | What it buys | What it costs |
|---|---|---|---|
| `key_len` | variable | A fixed length: no length to pass or store | Graft, graft_swap and detach work only at the root |
| `max_key_len` | 256 | Smaller key buffers | Longer keys are refused |
| `key_map` | identity | A custom order of the byte values | A table lookup per key byte on the paths which convert keys |
| `lookup_optimization` | `SPECULATIVE` | The skip encoding: the fastest candidate and speculative lookups | The lookups which need the bytes of a run reach them through one more pointer; node addresses must have clear high bits.  `EAGER` favours the eager lookup |
| `speculative_key_offset` | unset | Walks copy keys from the application's nodes | The stored-key contract of section 3 |
| `key_len_offset` | unset | The same, for variable-length keys | A stored `size_t` length per node |
| `ordered_list` | on | One load per step of an ordered walk; the batched walk | Each insert or remove of a key also updates the list, and locks the neighbour keys.  Off: updates are faster and walks slower; memory use is the same |
| `rekey` | off | `cds_ft_rekey_graft()` and `cds_ft_rekey_merge()` | While a rekey runs, the lookups by key, the range lookups, and the n-th and skip queries check the move count (section 5).  Under `EXTERNAL_SYNC` this check is always on.  The trie cannot read stored keys (section 3) |
| `rank_stats` | off | Fast count, n-th and skip queries | Each key insert or remove updates counts up to the root; writers meet there |
| `rank_uncounted_depth` | 0 | Writers no longer meet at the top | Slower count queries; approximate beside writers |
| `rank_dynamic` | off | The same, where the workload needs it | The same, plus the bookkeeping |
| `rank_root_split` | off | `cds_ft_count_keys()` without the root count | One counter per possible CPU and per trie; the other rank queries add up the root's children |
| `rank_reader_promote` | off | The rank queries repair cold uncounted nodes | Those queries may take locks and write |
| `numa_policy` | `CDS_FT_NUMA_DEFAULT` | `INTERLEAVE`: even cost for readers on all nodes.  `LOCAL`: all memory near the builder | `LOCAL` makes the other nodes pay for every access |
| `optimize` | `CDS_FT_OPTIMIZE_THROUGHPUT` | Huge pages and per-CPU slab caches | A memory floor per group.  `RSS` removes it, and costs TLB misses and allocator contention |
| `writer_sync` | `CDS_FT_WRITER_LOCK_FINE` | See section 6 | See section 6 |

The rank attributes other than `rank_stats` need `rank_stats` on.
Without it, `rank_uncounted_depth` and `rank_dynamic` have no effect.
`cds_ft_group_create()` refuses `rank_root_split` without `rank_stats`.
It also refuses `rank_reader_promote` without `rank_dynamic`, or with a
writer mode other than `FINE`.

### Trie attributes

They are set on a `struct cds_ft_attr` passed to `cds_ft_create()`.

| Setter | Default | Meaning |
|---|---|---|
| `cds_ft_attr_set_exclusive()` | false | Create the trie exclusive (section 2) |
| `cds_ft_attr_set_speculative_keys()` | true | False: this trie never reads the keys stored in the application's nodes (section 3) |

### Build-time options

The options are passed in `CFLAGS` at configure time.  The first row
is about speed (section 4).  The others compile a feature out, to
reduce the size of the library or to simplify debugging.

| Option | Effect |
|---|---|
| `-march=native`, or `-mpopcnt -mbmi -mbmi2` on x86 | Hardware popcount in the node lookups.  Without it the library still works, more slowly |
| `-DNO_FEATURE_FT_COMPRESS` | No compressed nodes |
| `-DNO_FEATURE_FT_SKIP_COMPRESSED` | Compressed nodes, without the skip encoding |
| `-DNO_FEATURE_FT_MERGE` | No merge: `cds_ft_merge()`, `cds_ft_merge_at()` and `cds_ft_rekey_merge()` return `CDS_FT_STATUS_NOT_SUPPORTED` |
| `-DNO_FEATURE_FT_KEY_MAP` | Identity key map only |
| `-DNO_FEATURE_FT_INSERT_IN_PLACE`, `-DNO_FEATURE_FT_DELETE_IN_PLACE` | Every insert, or every remove, copies the node it changes |


## 12. Debug and verification aids

- **`cds_ft_verify()`** walks one trie and checks its structure: child
  counts, key counts, parent pointers, compressed nodes, and that no
  lock is left set.  `cds_ft_verify_disjoint()` also checks that
  several tries share no node.  Both need the writers excluded.
- **Verify at each update.**  A library built with
  `-DFEATURE_FT_VERIFY_AT_MUTATION` runs the verifier at the end of
  updates, at a period set per trie
  (`cds_ft_verify_at_mutation_period_set()`).
- **Debug build.**  `./configure --enable-rcu-debug` turns on the
  internal assertions of the trie and of the transaction engine.  Some
  mistakes are only detected there.  A release build can absorb them
  in a retry and go on.
- **Access validator.**  A library built with
  `-DFEATURE_FT_EXCL_VALIDATE` stops the process when the caller
  breaks its side of the contract: two writers where one is promised,
  or a reader in an exclusive trie.
- **Stale iterator check.**  A library built with
  `-DURCU_FRACTAL_TRIE_DEBUG_PATH` stops the process when a cached
  iterator position is reused after a grace period.
- **Fault injection.**  A library built with
  `-DFEATURE_FT_FAULT_INJECT` exports `cds_ft_fault_*` variables.  A
  test arms one to make a chosen allocation, lock take or commit fail
  once.  This is how the failure and retry paths are tested.
- **Feature-off builds.**  The options of section 11 give simpler
  tries.  When a bug is hard to locate, the first step is to see
  whether it still occurs without compression, then without the skip
  encoding.
- **Dump.**  `cds_ft_show()` and `cds_ft_show_stats()` print a trie
  and its statistics.
- **Tracing.**  With `-DFT_ENABLE_TRACING`, the library emits LTTng-UST
  events at the entry and exit of its operations.
- **Models.**  `doc/litmus/` holds litmus tests for the memory-ordering
  arguments, and `doc/spin/` holds Spin models of the escalation lane
  and of the bulk gate.

The tests are `tests/unit/test_urcu_ft_unit.c` (single operations and
their failure paths) and `tests/regression/test_urcu_ft_inv.c`
(invariants under concurrent readers and writers).
`tests/regression/test_urcu_ft.c` is the stress test and benchmark.


## 13. Where to read next

All source paths below are under `src/fractal-trie/` unless they
start with another directory.

| Topic | Read |
|---|---|
| The API and the caller's contract | `include/urcu/fractal-trie.h` |
| A map of the implementation | The comment at the top of `fractal-trie.c` |
| Structures, pointer tags, the skip encoding, the register of which lock covers which word | `fractal-trie-internal.h` |
| Node sizes and layouts, the popcount lookups | `ft-tables.h`, `ft-lookup-node.h` |
| The descent, point lookups | `ft-descent.h`, `ft-lookup.h` |
| Range lookups, ordered walks | `ft-inequality.h` |
| Iterators, the batched cell walk | `ft-iter.h` |
| Count, n-th and skip queries | `ft-ordered-query.h` |
| Keys and key maps | `ft-key.h` |
| Insert, replace | `ft-insert.h` |
| Remove | `ft-remove.h` |
| Node growth and shrink, building new subtrees | `ft-mutation-node.h`, `ft-cluster-build.h` |
| Duplicate chains | `ft-txn-hlist.h` |
| The ordered list of cells, node locks, the lane | `ft-mutation-helpers.h` |
| Graft, graft_swap | `ft-graft.h` |
| Detach | `ft-detach.h` |
| Merge, merge_at | `ft-merge.h` |
| Rekey | `ft-rekey.h` |
| Compaction | `doc/design/ft-compaction.md`, then `ft-compact.h` |
| Groups, tries, attributes | `ft-lifecycle.h` |
| The allocator, the slab caches | `fractal-trie-alloc.c` |
| The verifier | `ft-verify.h` |
| The transaction engine | `include/urcu/rcu-txn-sw.h`, `include/urcu/rcu-txn-cache.h`, `include/urcu/rcu-txn-sw-list.h`, `src/urcu-txn.c`; FT's view of it in `ft-txn-engine.h` |
| The fair mutex of the writer lock and the lane | `include/urcu/fair-mutex.h` |
| Locking: lock order, node locks, the bulk gate, the lane | `doc/fractal-trie-locking.txt` |
| Why exclusive tries use plain stores | `doc/design/ft-exclusive-plain-store.md` |
| Why a keyed graft is a point update | `doc/design/ft-graft-point-op.md` |
| Rank statistics with uncounted nodes | `doc/design/ft-rank-stats-count-domains.md` |
| The original design rationale (historical) | `doc/fractal-trie-design.txt` |

The notes in `doc/design/` each describe one change.  Many describe a
plan or a past state.  Check a mechanism against the code before
relying on a note.
