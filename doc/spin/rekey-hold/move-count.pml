/*
 * A rank query which checks a move count.  Design: section 7 of
 * doc/design/ft-rekey-hold.md.  Run ./run.sh for the checks and the controls.
 *
 * A rekey changes NR_SLOTS slots and the move count in one commit of
 * <urcu/rcu-txn-sw.h>: it parks a proxy in each slot, flips the selector, then
 * stores the new value in each slot.  The proxies and the selector of a commit
 * are in one block.  A later commit reuses the block, once no thread is
 * resolving a proxy.  Each slot holds a version, and one commit takes them all
 * from one version to the next.
 *
 * A try of the query reads the count, each slot, then the count again.  After
 * each slot, it may also read the count, and end early if it changed.  Checks:
 *   - a try which is accepted read every slot, and all at the same version;
 *   - if a try fails, a commit flipped during it.
 * The second one is lock freedom: a try fails only if a rekey made progress.  A
 * rekey can stop at any step, for good.  The query has no statement which waits.
 *
 * Knobs (-D): NR_SLOTS, NR_REKEYS (commits), NR_READERS, and one RED_* control:
 *   RED_AFTER	 the count changes in a store of its own, after the commit
 *   RED_BEFORE	 the same, before the commit
 *   RED_NOCHECK the query accepts each try
 *   RED_RAWEXIT the early read of the count does not resolve a proxy, and only
 *		 the last read decides
 *   RED_ODDEVEN the count is odd during a commit, and the query accepts a try
 *		 which starts and ends on the same odd count
 *
 * Sequentially consistent: the FT-move-count tests of doc/litmus cover the
 * barriers.
 */
#ifndef NR_SLOTS
#define NR_SLOTS 2
#endif
#ifndef NR_REKEYS
#define NR_REKEYS 3
#endif
#ifndef NR_READERS
#define NR_READERS 1
#endif
#define COUNT	NR_SLOTS	/* the index of the move count */
#define PROXY	100		/* PROXY + b: a proxy of block b */

byte slot[NR_SLOTS + 1];
byte old[2];			/* per block: the version before the commit */
bit sel[2];			/* per block: the selector */
byte resolvers;			/* threads in a resolve section */
byte flips;			/* ghost: the commits which flipped */

#if defined(RED_AFTER) || defined(RED_BEFORE) || defined(RED_ODDEVEN)
#define NR_REC	NR_SLOTS	/* the count is not in the commit */
#else
#define NR_REC	(NR_SLOTS + 1)
#endif

/* urcu_txn_sw_resolve() */
inline load(idx, res)
{
	res = slot[idx];
	if
	:: res >= PROXY ->
		resolvers++;
		res = slot[idx];	/* loaded again in the section */
		if
		:: res >= PROXY -> res = old[res - PROXY] + sel[res - PROXY]
		:: else -> skip
		fi;
		resolvers--
	:: else -> skip
	fi
}

active proctype rekey()
{
	byte i, v;
	bit b;

	do
	:: v < NR_REKEYS ->
		resolvers == 0;		/* the block may be reused */
		atomic { sel[b] = 0; old[b] = v };
#ifdef RED_BEFORE
		slot[COUNT] = v + 1;
#endif
#ifdef RED_ODDEVEN
		slot[COUNT] = 2 * v + 1;
#endif
		i = 0;
		do
		:: i < NR_REC -> slot[i] = PROXY + b; i++
		:: else -> break
		od;
		atomic { sel[b] = 1; flips++ };
		i = 0;
		do
		:: i < NR_REC -> slot[i] = v + 1; i++
		:: else -> break
		od;
#ifdef RED_AFTER
		slot[COUNT] = v + 1;
#endif
#ifdef RED_ODDEVEN
		slot[COUNT] = 2 * v + 2;
#endif
		v++; b = 1 - b
	:: break			/* stops here, or in any step above */
	od
}

active [NR_READERS] proctype query()
{
	byte c1, c2, r, first, i, start;
	bool torn, early;

	do
	:: start = flips;
	   load(COUNT, c1);
	   load(0, first);
	   i = 1; torn = false; early = false;
	   do
	   :: i < NR_SLOTS ->
		load(i, r);
		if :: r != first -> torn = true :: else -> skip fi;
		i++;
		if
#ifdef RED_RAWEXIT
		:: slot[COUNT] != c1 -> break
#else
		:: load(COUNT, c2);
		   if
		   :: c2 != c1 -> early = true; break
		   :: else -> skip
		   fi
#endif
		:: skip
		fi
	   :: else -> break
	   od;
	   load(COUNT, c2);
	   if
#ifdef RED_NOCHECK
	   :: true ->
#else
	   :: c1 == c2 && !early ->
#endif
		assert(!torn);
		assert(i == NR_SLOTS);
		break
	   :: else ->
		assert(flips != start)
	   fi
	od
}
