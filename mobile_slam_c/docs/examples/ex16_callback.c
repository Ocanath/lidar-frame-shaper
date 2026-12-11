/* ex16_callback.c */
#include <stdio.h>

typedef void (*LogFn)(const char *msg);       /* "pointer to a function taking a string, returning nothing" */

static void log_to_screen(const char *msg) { printf("[log] %s\n", msg); }

static void do_work(LogFn log)
{
    if (log) log("starting");                 /* NULL means "stay quiet" */
    if (log) log("done");
}

int main(void)
{
    do_work(log_to_screen);                   /* the name of a function is its address */
    do_work(NULL);
    return 0;
}
