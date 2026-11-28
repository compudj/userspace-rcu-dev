/*
 * ft-popcount-rank-rig.c -- a popcount_1l lookup must not count its rank
 * from bitmap words older than the word holding its bit.
 *
 * Setup: keys {P,1} to {P,15} make the node under byte P a popcount_1l
 * node.  All their bits are in bm[0].
 *
 * READER (thread): look up {P,130}.  ft_popcount_1l_scan_28() calls the
 *   rig's hook() at the point FT_IL_PC1L_SCAN, between two of its bitmap
 *   loads.  hook() parks the reader there.
 * MAIN: while the reader is parked, insert {P,70} (a bit in bm[1]).  Then
 *   insert {P,130} (a bit in bm[2]).  Both are safe-appends, done in
 *   place.  Then release the reader.
 *
 * READING:
 *   NOT_FOUND, or the node of {P,130}: correct.
 *   The node of {P,70}: wrong child.  The reader tested the new bit of
 *   {P,130}, but counted bm[1] from a load made before {P,70} was
 *   inserted.
 *
 * ft_popcount_1l_scan_28() loads bm[3] and bm[2] before the point, and
 * bm[1] and bm[0] after it.  The parked reader holds the old bm[2], so
 * this rig prints NOT_FOUND.  The scanner used to load bm[0] and bm[1]
 * before the point, and bm[2] after it.  The rig then printed the wrong
 * child.
 *
 * Exit status: 0 correct, 1 wrong child, 2 setup failure.
 *
 * Build against a tree configured with CPPFLAGS=-DFT_DEBUG_INTERLEAVE:
 *   gcc -O1 -g -I<top>/include -I<build>/include ft-popcount-rank-rig.c \
 *     -o rig -L<build>/src/.libs -lurcu-memb -lurcu-cds -lurcu-common \
 *     -lpthread -Wl,-rpath,<build>/src/.libs
 */
#define _GNU_SOURCE
#include <urcu/urcu-memb.h>
#include <urcu/fractal-trie.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

extern void (*cds_ft_dbg_interleave_hook)(int point);
/* Must match src/fractal-trie/ft-helpers.h. */
#define FT_IL_PC1L_SCAN	4

struct tnode {
	struct cds_ft_node node;
	int tag;
};

static struct cds_ft *ft;
static pthread_mutex_t mu = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t cv = PTHREAD_COND_INITIALIZER;
static int stage;
static __thread int armed;
static int hits;

static void hook(int point)
{
	if (point != FT_IL_PC1L_SCAN || !armed)
		return;
	armed = 0;
	pthread_mutex_lock(&mu);
	hits++;
	stage = 1;
	pthread_cond_broadcast(&cv);
	while (stage < 2)
		pthread_cond_wait(&cv, &mu);
	pthread_mutex_unlock(&mu);
}

static struct tnode *insert_key(uint8_t b)
{
	struct tnode *n = calloc(1, sizeof(*n));
	uint8_t k[2] = { 'P', b };
	enum cds_ft_status s;

	n->tag = b;
	cds_ft_node_init(&n->node);
	urcu_memb_read_lock();
	s = cds_ft_insert(ft, k, 2, &n->node);
	urcu_memb_read_unlock();
	if (s != CDS_FT_STATUS_OK) {
		fprintf(stderr, "insert %u: status %d\n", b, (int) s);
		exit(2);
	}
	return n;
}

static enum cds_ft_status r_status = -1;
static struct cds_ft_node *r_node;

static void *reader(void *arg)
{
	struct cds_ft_iter *it;
	uint8_t k[2] = { 'P', 130 };

	(void) arg;
	urcu_memb_register_thread();
	if (cds_ft_iter_create(ft, &it) != CDS_FT_STATUS_OK)
		exit(2);
	armed = 1;
	urcu_memb_read_lock();
	cds_ft_iter_set_key(it, k, 2);
	r_status = cds_ft_lookup(ft, it);
	if (r_status == CDS_FT_STATUS_OK)
		r_node = cds_ft_iter_node(it);
	urcu_memb_read_unlock();
	armed = 0;
	cds_ft_iter_destroy(it);
	urcu_memb_unregister_thread();
	return NULL;
}

int main(void)
{
	struct cds_ft_group *group;
	struct tnode *n70, *n130;
	pthread_t tr;
	int i, parked;

	alarm(30);
	urcu_memb_register_thread();
	if (cds_ft_group_create_flavor(NULL, &group, &urcu_memb_flavor) !=
			CDS_FT_STATUS_OK
			|| cds_ft_create(group, NULL, &ft) < 0) {
		fprintf(stderr, "create failed\n");
		return 2;
	}
	for (i = 1; i <= 15; i++)
		(void) insert_key((uint8_t) i);
	cds_ft_dbg_interleave_hook = hook;

	pthread_create(&tr, NULL, reader, NULL);
	pthread_mutex_lock(&mu);
	while (stage < 1)
		pthread_cond_wait(&cv, &mu);
	pthread_mutex_unlock(&mu);
	parked = hits;

	n70 = insert_key(70);
	n130 = insert_key(130);

	pthread_mutex_lock(&mu);
	stage = 2;
	pthread_cond_broadcast(&cv);
	pthread_mutex_unlock(&mu);
	urcu_memb_thread_offline();
	pthread_join(tr, NULL);
	urcu_memb_thread_online();

	printf("parked=%d status=%d node=%s\n", parked, (int) r_status,
		r_node == NULL ? "none" :
		r_node == &n130->node ? "{P,130} (correct)" :
		r_node == &n70->node ? "{P,70} (WRONG CHILD)" :
		"other (WRONG)");
	return r_node && r_node != &n130->node ? 1 : 0;
}
