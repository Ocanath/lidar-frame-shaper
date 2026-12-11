/* ex05_loops.c */
#include <stdio.h>

int main(void)
{
    int sum = 0;
    for (int i = 0; i < 5; i++) {   /* init; condition; step */
        sum += i;
    }
    printf("sum of 0..4 = %d\n", sum);

    int n = 100, steps = 0;
    while (n > 1) {                 /* repeat while the condition holds */
        n /= 2;
        steps++;
    }
    printf("halvings from 100 to 1: %d\n", steps);

    for (int i = 0; i < 10; i++) {
        if (i % 2 == 0) continue;   /* skip to the next iteration */
        if (i > 7) break;           /* leave the loop entirely    */
        printf("%d ", i);
    }
    printf("\n");
    return 0;
}
