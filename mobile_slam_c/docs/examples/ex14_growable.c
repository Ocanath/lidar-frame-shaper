/* ex14_growable.c */
#include <stdio.h>
#include <stdlib.h>

typedef struct { double *v; size_t n, cap; } DoubleList;   /* a growable array */

static void list_push(DoubleList *l, double x)
{
    if (l->n == l->cap) {                                  /* full: double the capacity */
        l->cap = l->cap ? l->cap * 2 : 4;
        double *bigger = (double *)realloc(l->v, l->cap * sizeof(double));
        if (!bigger) { fprintf(stderr, "out of memory\n"); exit(1); }
        l->v = bigger;
    }
    l->v[l->n++] = x;                                      /* store, then n = n + 1 */
}

int main(void)
{
    DoubleList list = {0};                                 /* v = NULL, n = 0, cap = 0 */
    for (int i = 0; i < 10; i++) {
        list_push(&list, i * 1.5);
        printf("pushed %4.1f: n=%zu cap=%zu\n", i * 1.5, list.n, list.cap);
    }
    double total = 0;
    for (size_t i = 0; i < list.n; i++) total += list.v[i];
    printf("total = %g\n", total);

    free(list.v);                                          /* every malloc/realloc needs ONE free */
    list.v = NULL;
    return 0;
}
