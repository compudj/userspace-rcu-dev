/*
 * A hold which readers take to keep rekeys away.  Design:
 * doc/design/ft-rekey-hold.md.  Run ./run.sh for the checks and the controls.
 *
 * Readers count their holds in entry @cur of @cnt.  A rekey needs a slot before
 * it raises the move gate.  Rekeys take their turn for a slot in FIFO order.
 * At most CAP slots are in use or granted at any time.  When holds are in the
 * way, the rekey whose turn it is waits until no slot is in use, flips @cur, and
 * waits until the old entry is empty.  It then grants CAP slots, to itself and
 * to the next rekeys.
 *
 * Knobs (-D): NR_READERS, NR_SYNCS, NR_REKEYS, CAP, LIVE for the progress
 * checks, and one RED_* control:
 *   RED_NOFLIP	 the rekey never flips
 *   RED_NOFIFO	 the turn goes to any rekey
 *   RED_ANONYMOUS the slots are granted without the turn being kept
 *   RED_NODRAIN	 the rekey does not wait for the slots in use
 *   RED_LATEDRAIN it waits for them after it saw the other entry empty
 *   RED_NOCAP	 without holds, a rekey ignores the slots in use
 *   RED_EARLYFLIP the rekey flips before the other entry is empty
 *   RED_SYNCKEEP cds_ft_rekey_hold_sync() keeps the granted slots
 *   RED_SYNCNOWAIT it does not wait for the slots in use
 * With APPLOCK, each rekey runs under a lock of the application, as with external
 * writer synchronization.  One more control:
 *   RED_LOCKUNDERHOLD a reader takes that lock while it has a hold.  The
 *		 documentation forbids it: a rekey can wait for the hold under
 *		 that lock.
 *
 * Sequentially consistent: the FT-rekey-hold tests of doc/litmus cover the
 * barriers.
 */
#ifndef NR_READERS
#define NR_READERS 2
#endif
#ifndef NR_SYNCS
#define NR_SYNCS 0
#endif
#ifndef NR_REKEYS
#define NR_REKEYS 2
#endif
#ifndef CAP
#define CAP 1
#endif
#define NR_H	(NR_READERS + NR_SYNCS)
#define NR_T	(NR_SYNCS + NR_REKEYS)	/* who takes a turn */

byte cnt[2];
bit cur;
byte used;		/* slots in use: rekeys between their turn and their end */
byte granted;		/* slots granted and not taken yet */
byte next, serving;	/* the FIFO turn, modulo NR_T */
bool turn;		/* RED_NOFIFO */
bool applock;		/* APPLOCK */
bool held[NR_H], quiet[NR_H];
byte seen[NR_H];	/* commits during the current hold */
bool want_rekey, want_sync;

#ifdef RED_NOFIFO
#define TAKE_TURN	atomic { !turn -> turn = true }
#define PASS_TURN	turn = false
#else
#define TAKE_TURN	atomic { t = next; next = (next + 1) % NR_T }; serving == t
#define PASS_TURN	serving = (serving + 1) % NR_T
#endif

/*
 * The application's lock.  RED_LOCKUNDERHOLD needs a plain one, which a reader
 * can take too.  The others take it in order.
 */
#ifdef RED_LOCKUNDERHOLD
#define TAKE_LOCK	atomic { !applock -> applock = true }
#define PASS_LOCK	applock = false
#else
byte lnext, lserving;
#define TAKE_LOCK	atomic { l = lnext; lnext = (lnext + 1) % NR_REKEYS }; lserving == l
#define PASS_LOCK	lserving = (lserving + 1) % NR_REKEYS; l = 0
#endif

/* Only the progress checks need these words: -DLIVE. */
#ifdef LIVE
#define WANT(who, word, v)	if :: who -> word = v :: else -> skip fi
#else
#define WANT(who, word, v)	skip
#endif

active [NR_READERS] proctype reader()
{
	bit i;
	byte me = _pid;

	do
	:: i = cur;		/* may be stale when the add runs */
	   atomic { cnt[i]++; seen[me] = 0; held[me] = true };
#ifdef RED_LOCKUNDERHOLD
	   atomic { !applock -> applock = true };
	   applock = false;
#else
	   skip;		/* the reads under the hold */
#endif
	   assert(seen[me] <= CAP);
	   atomic { held[me] = false; seen[me] = 0; cnt[i]--; i = 0 }
	od
}

#if NR_SYNCS
active [NR_SYNCS] proctype syncer()
{
	bit i;
	byte t, me = _pid;

	do
	:: WANT(me == NR_READERS, want_sync, true);
	   TAKE_TURN;
#ifndef RED_SYNCKEEP
	   granted = 0;
#endif
	   i = cur;
	   atomic { cnt[i]++; seen[me] = 0; held[me] = true };
	   PASS_TURN;
#ifndef RED_SYNCNOWAIT
	   used == 0;
#endif
	   atomic {
		quiet[me] = true;	/* returned: no commit until the release */
		WANT(me == NR_READERS, want_sync, false)
	   };
	   skip;
	   atomic {
		quiet[me] = false; held[me] = false; seen[me] = 0;
		cnt[i]--; i = 0; t = 0
	   }
	od
}
#endif

active [NR_REKEYS] proctype rekey()
{
	byte t, r, l, me = _pid - NR_H;

	do
	:: WANT(me == 0, want_rekey, true);
#ifdef APPLOCK
	   /* This lock is fair: one rekey cannot keep another one out. */
	   TAKE_LOCK;
#endif
again:
	   TAKE_TURN;
	   if
	   :: granted > 0 -> atomic { used++; granted-- }
	   :: else ->
#ifndef RED_NOCAP
		used < CAP;
#endif
		if
		:: cnt[0] == 0 ->
			if
			:: cnt[1] == 0 -> used++; goto go
			:: else -> skip
			fi
		:: else -> skip
		fi;
#ifdef RED_NOFLIP
		cnt[0] == 0 && cnt[1] == 0;
		used++;
#else
#if !defined(RED_NODRAIN) && !defined(RED_LATEDRAIN)
		used == 0;
#endif
#ifndef RED_EARLYFLIP
		cnt[1 - cur] == 0;
#endif
#ifdef RED_LATEDRAIN
		used == 0;
#endif
		cur = 1 - cur;
		cnt[1 - cur] == 0;
		granted = CAP;
#ifdef RED_ANONYMOUS
		PASS_TURN;
		goto again;
#endif
		atomic { used++; granted-- }
#endif
	   fi;
go:
	   PASS_TURN;
	   if			/* the gate, its grace period, the locks */
	   :: atomic {		/* the commit */
		r = 0;
		do
		:: r < NR_H ->
			assert(!quiet[r]);
			if
			:: held[r] && seen[r] <= CAP -> seen[r]++
			:: else -> skip
			fi;
			r++
		:: else -> break
		od;
		r = 0
	      }
	   :: skip		/* refused, or out of memory */
	   fi;
#ifdef APPLOCK
	   used--;
	   atomic {
		PASS_LOCK; t = 0;
		WANT(me == 0, want_rekey, false)
	   }
#else
	   atomic {
		used--; t = 0;
		WANT(me == 0, want_rekey, false)
	   }
#endif
	od
}

/* If every hold ends, a rekey ends, and so does cds_ft_rekey_hold_sync(). */
#ifdef LIVE
ltl progress { [] (want_rekey -> <> !want_rekey) }
ltl sync { [] (want_sync -> <> !want_sync) }
#endif
