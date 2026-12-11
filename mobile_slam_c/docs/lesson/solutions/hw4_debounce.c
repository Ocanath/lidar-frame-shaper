/* hw4_debounce.c - SOLUTION 4
 * Rule: the debounced state starts at 0 (released). It changes to the raw value only after the
 * raw value has stayed the same for at least stable_ms milliseconds. Times are whole milliseconds
 * (integers, so there are no rounding surprises).
 *   gcc -std=c11 -Wall -Wextra hw4_debounce.c -o hw4 && ./hw4
 */
#include <stdint.h>
#include <stdio.h>
#include <string.h>

static int total, passed;
#define CHECK(cond) do { total++; if (cond) passed++; else printf("  FAIL line %d: %s\n", __LINE__, #cond); } while (0)

typedef struct {
    uint32_t stable_ms;
    int state;            /* the debounced value that the rest of the program sees */
    int raw;              /* the most recent raw reading */
    uint32_t since;       /* when raw last CHANGED */
} Debounce;

void deb_init(Debounce *d, uint32_t stable_ms)
{
    d->stable_ms = stable_ms;
    d->state = 0;
    d->raw = 0;
    d->since = 0;
}

/* Feed one raw reading (0 or 1) taken at time now_ms. Return the debounced state. */
int deb_update(Debounce *d, uint32_t now_ms, int raw)
{
    if (raw != d->raw) {                       /* the reading changed: restart the stopwatch */
        d->raw = raw;
        d->since = now_ms;
    }
    if (raw != d->state && now_ms - d->since >= d->stable_ms)
        d->state = raw;                        /* it has been steady long enough: believe it */
    return d->state;
}

/* Feed one reading every 10 ms; return the debounced states as a string of 0s and 1s. */
static void run(const char *raw, uint32_t stable_ms, char *out)
{
    Debounce d;
    deb_init(&d, stable_ms);
    size_t n = strlen(raw);
    for (size_t i = 0; i < n; i++) out[i] = (char)('0' + deb_update(&d, (uint32_t)(10 * i), raw[i] - '0'));
    out[n] = 0;
}

int main(void)
{
    char out[64];

    /* press with a bounce at 40 ms, held, then released with a bounce at 170 ms */
    run("00010111111111110100000000", 30, out);
    CHECK(strcmp(out, "00000000111111111111100000") == 0);

    /* a 20 ms glitch is shorter than 30 ms: it must be ignored completely */
    run("0001100000", 30, out);
    CHECK(strcmp(out, "0000000000") == 0);

    /* with stable_ms = 0 the output just follows the input */
    run("0110100", 0, out);
    CHECK(strcmp(out, "0110100") == 0);

    if (passed == total) printf("ALL %d TESTS PASSED\n", total);
    else printf("%d of %d tests passed\n", passed, total);
    return passed == total ? 0 : 1;
}
