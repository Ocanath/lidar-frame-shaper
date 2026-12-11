/* ex09_stats.c */
#include <stdio.h>

/* Compute the mean and max of the non-zero entries.  Returns how many there were. */
static int stats(const double *values, int n, double *mean, double *max)
{
    int used = 0;
    double sum = 0.0, best = 0.0;
    for (int i = 0; i < n; i++) {
        if (!(values[i] > 0)) continue;       /* 0 means "no return": skip */
        sum += values[i];
        if (values[i] > best) best = values[i];
        used++;
    }
    *mean = used ? sum / used : 0.0;
    *max = best;
    return used;
}

int main(void)
{
    double ranges[8] = {2.0, 0.0, 3.5, 4.5, 0.0, 1.0, 0.0, 5.0};
    double mean, max;
    int used = stats(ranges, 8, &mean, &max);
    printf("%d valid of 8: mean %.3f m, max %.1f m\n", used, mean, max);
    return 0;
}
