/* ex17_preprocessor.c */
#include <stdio.h>

#define N_BLOCKS 12
#define BLOCK_LEN 103
#define FOOTER_OFFSET (N_BLOCKS * BLOCK_LEN)    /* parenthesise! */
#define SQUARE(x) ((x) * (x))                   /* parenthesise the parameters too */

#ifdef _WIN32
#define PLATFORM "Windows"
#else
#define PLATFORM "Linux or similar"
#endif

int main(void)
{
    printf("footer offset = %d\n", FOOTER_OFFSET);
    printf("SQUARE(2 + 3) = %d\n", SQUARE(2 + 3));
    printf("built for: %s\n", PLATFORM);
    return 0;
}
