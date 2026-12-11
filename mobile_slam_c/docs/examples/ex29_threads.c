/* ex29_threads.c */
#include <stdio.h>
#include <pthread.h>

static long counter = 0;
static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;

static void *worker(void *arg)
{
    (void)arg;                              /* unused parameter: silences the warning */
    for (int i = 0; i < 100000; i++) {
        pthread_mutex_lock(&lock);
        counter++;                          /* critical section: one thread at a time */
        pthread_mutex_unlock(&lock);
    }
    return NULL;
}

int main(void)
{
    pthread_t a, b;
    pthread_create(&a, NULL, worker, NULL);
    pthread_create(&b, NULL, worker, NULL);
    pthread_join(a, NULL);                  /* wait for each thread to finish */
    pthread_join(b, NULL);
    printf("counter = %ld (expected 200000)\n", counter);
    return 0;
}
