/*
 * The sleep and the wake-up of the threads which wait for a count of a rekey
 * hold: ft_rekey_hold_wait() and ft_rekey_hold_wake() of
 * src/fractal-trie/ft-rekey-hold.h.  Run ./run.sh for the checks and the controls.
 *
 * rekey-hold.pml waits with guards, so it cannot lose a wake-up.  Here a waiter
 * reads its count, then sleeps on a futex word in a separate step.  The scenario is
 * one of cds_ft_rekey_hold_sync():
 *   - rekey 1 has a slot, and gives it back;
 *   - the syncer has a hold.  It waits until no slot is in use, then releases the
 *     hold;
 *   - rekey 2 waits for that hold.
 * So two threads sleep on the same word, for two different counts.  All of them
 * must end: Spin reports an invalid end state otherwise.
 *
 * Knobs (-D), one RED_* control at a time:
 *   RED_FLAG	 the word is a flag: a waiter sets it to 1, and a waker clears it
 *   RED_NOCOUNT the waiter reads the word after it checked its count
 *
 * Sequentially consistent: the FT-rekey-hold+wake tests of doc/litmus cover the
 * barriers.
 */
byte used = 1, cnt = 1;		/* the two counts */
byte word;			/* the futex word: seq, or the flag */
byte waiters;
bool asleep[3];			/* by process number */

/* futex(FUTEX_WAIT): compare the word and sleep, in one step. */
inline futex_wait(val)
{
	atomic {
		if
		:: word == val -> asleep[_pid] = true
		:: else -> skip
		fi
	};
	!asleep[_pid]
}

inline futex_wake_all()
{
	atomic { asleep[0] = false; asleep[1] = false; asleep[2] = false }
}

inline wait_zero(count)
{
#ifdef RED_FLAG
	do
	:: word = 1;
	   if
	   :: count == 0 -> break
	   :: else -> futex_wait(1)
	   fi
	od
#else
	waiters++;
	do
	::
#ifdef RED_NOCOUNT
	   if
	   :: count == 0 -> break
	   :: else -> s = word; futex_wait(s)
	   fi
#else
	   s = word;
	   if
	   :: count == 0 -> break
	   :: else -> futex_wait(s)
	   fi
#endif
	od;
	waiters--
#endif
}

inline wake()
{
#ifdef RED_FLAG
	if
	:: word != 0 -> word = 0; futex_wake_all()
	:: else -> skip
	fi
#else
	if
	:: waiters != 0 -> word++; futex_wake_all()
	:: else -> skip
	fi
#endif
}

active proctype rekey1()
{
	used--;
	wake()
}

active proctype syncer()
{
	byte s;

	wait_zero(used);
	cnt--;
	wake()
}

active proctype rekey2()
{
	byte s;

	wait_zero(cnt)
}
