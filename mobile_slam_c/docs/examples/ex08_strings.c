/* ex08_strings.c */
#include <stdio.h>
#include <string.h>

int main(void)
{
    char word[] = "LASF";                     /* 5 bytes: 'L' 'A' 'S' 'F' '\0' */
    printf("sizeof word = %zu, strlen = %zu\n", sizeof word, strlen(word));

    printf("same as \"LASF\"? %s\n", strcmp(word, "LASF") == 0 ? "yes" : "no");
    printf("same as \"LAS\"?  %s\n", strcmp(word, "LAS") == 0 ? "yes" : "no");

    char buf[16];
    snprintf(buf, sizeof buf, "scan %d", 42);  /* safe formatted write */
    printf("buf = \"%s\"\n", buf);
    return 0;
}
