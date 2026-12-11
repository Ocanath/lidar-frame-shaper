/* ex25_bracket.c */
#include <stdio.h>
#include <stddef.h>

/* Find lo such that hist_t[lo] <= t < hist_t[lo + 1]; t must lie inside the range. */
static size_t bracket(const double *hist_t, size_t n, double t)
{
    size_t lo = 0, hi = n - 1;
    while (hi - lo > 1) {
        size_t mid = lo + (hi - lo) / 2;
        if (hist_t[mid] <= t) lo = mid; else hi = mid;
    }
    return lo;
}

int main(void)
{
    double times[6] = {0.00, 0.01, 0.02, 0.03, 0.04, 0.05};
    double t = 0.034;
    size_t lo = bracket(times, 6, t);
    double frac = (t - times[lo]) / (times[lo + 1] - times[lo]);
    printf("t=%.3f lies between samples %zu (%.2f) and %zu (%.2f), %.0f%% of the way\n",
           t, lo, times[lo], lo + 1, times[lo + 1], frac * 100.0);
    return 0;
}
