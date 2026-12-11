/* ex26_ownership.c */
#include <stdio.h>
#include <stdlib.h>

typedef struct { double *pts; size_t n; } Scan;                 /* a Scan OWNS pts       */
typedef struct { double *pts; size_t n, cap; } Assembler;       /* so does the Assembler, until hand-over */

static void scan_free(Scan *s) { free(s->pts); s->pts = NULL; s->n = 0; }

static void hand_over(Assembler *a, Scan *out)
{
    out->pts = a->pts;                  /* the Scan now owns the block: no copy */
    out->n = a->n;
    a->pts = NULL;                      /* the Assembler gives it up ...         */
    a->n = a->cap = 0;                  /* ... and starts again empty            */
}

int main(void)
{
    Assembler as = {0};
    as.cap = 4;
    as.pts = (double *)malloc(as.cap * sizeof(double));
    if (!as.pts) return 1;
    for (size_t i = 0; i < 3; i++) as.pts[as.n++] = i * 0.5;

    Scan scan = {0};
    hand_over(&as, &scan);
    printf("scan owns %zu points; assembler holds %s\n", scan.n, as.pts ? "a block" : "nothing");
    printf("scan.pts[2] = %g\n", scan.pts[2]);

    scan_free(&scan);
    scan_free(&scan);                   /* a second free is harmless: free(NULL) does nothing */
    free(as.pts);                       /* also harmless: it is NULL */
    printf("done: no leak and no double free\n");
    return 0;
}
