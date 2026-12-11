/* L6_threads.c - two threads add to one counter 1,000,000 times each: three ways.
 * Uses the project's own thread layer (platform.h), so it builds on the Pi and on a PC.
 *   Pi:  gcc -std=c11 -Wall -Wextra L6_threads.c ../../../src/platform.c -I../../../src -pthread -lm
 */
#include <stdatomic.h>
#include <stdio.h>
#include "platform.h"

#define N 1000000

static volatile int g_unsafe;          /* plain shared int: a DATA RACE (volatile only stops the optimiser) */
static int g_locked;                   /* protected by g_mutex                                              */
static atomic_int g_atomic;            /* one indivisible add                                                */
static PlatMutex g_mutex;

static void worker(void *arg)
{
    (void)arg;
    for (int i = 0; i < N; i++) {
        g_unsafe++;                                /* read, add, write: three steps, can interleave */

        plat_mutex_lock(&g_mutex);
        g_locked++;                                /* only one thread at a time gets in here */
        plat_mutex_unlock(&g_mutex);

        atomic_fetch_add(&g_atomic, 1);            /* the hardware does it as ONE step */
    }
}

int main(void)
{
    plat_mutex_init(&g_mutex);
    PlatThread a, b;
    plat_thread_start(&a, worker, NULL);
    plat_thread_start(&b, worker, NULL);
    plat_thread_join(&a);
    plat_thread_join(&b);
    printf("expected:       %d\n", 2 * N);
    printf("plain int:      %d   %s\n", g_unsafe, g_unsafe == 2 * N ? "(got lucky this time)" : "<-- updates were LOST");
    printf("mutex:          %d\n", g_locked);
    printf("atomic:         %d\n", atomic_load(&g_atomic));
    plat_mutex_destroy(&g_mutex);
    return 0;
}
