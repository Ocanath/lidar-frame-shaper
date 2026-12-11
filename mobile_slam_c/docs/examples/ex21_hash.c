/* ex21_hash.c */
#include <stdio.h>
#include <stdint.h>

#define CAP 8                        /* a power of two */
#define EMPTY (-1)

static int64_t keys[CAP];

static size_t find_slot(int64_t key)
{
    size_t i = (size_t)key & (CAP - 1);          /* "key modulo CAP" with a single AND */
    while (keys[i] != EMPTY && keys[i] != key)   /* occupied by someone else: try the next slot */
        i = (i + 1) & (CAP - 1);                 /* wrap around at the end */
    return i;
}

int main(void)
{
    for (int i = 0; i < CAP; i++) keys[i] = EMPTY;

    int64_t to_insert[] = {3, 11, 19, 5};        /* 3, 11 and 19 all want slot 3 */
    for (size_t k = 0; k < sizeof to_insert / sizeof to_insert[0]; k++) {
        size_t s = find_slot(to_insert[k]);
        keys[s] = to_insert[k];
        printf("key %2lld -> slot %zu\n", (long long)to_insert[k], s);
    }
    printf("lookup of 19 finds slot %zu; key 27 would go in slot %zu\n", find_slot(19), find_slot(27));
    return 0;
}
