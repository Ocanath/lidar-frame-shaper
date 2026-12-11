/* ex31_snprintf.c */
#include <stdio.h>

int main(int argc, char **argv)
{
    (void)argv;
    char buf[16];
    int n = snprintf(buf, sizeof buf, "scan number %d", 100000 + argc);
    printf("wanted %d characters, the %zu-byte buffer holds \"%s\"\n", n, sizeof buf, buf);
    return 0;
}
