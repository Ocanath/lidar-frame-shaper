/* ex04_division.c */
#include <stdio.h>

int main(void)
{
    int a = 7, b = 2;
    printf("7 / 2   = %d\n", a / b);              /* both integers: result is an integer */
    printf("7 %% 2   = %d\n", a % b);              /* remainder                            */
    printf("7.0 / 2 = %f\n", 7.0 / b);            /* one side is floating-point           */
    printf("(double)a / b = %f\n", (double)a / b);/* cast first, then divide              */
    printf("-7 / 2  = %d, -7 %% 2 = %d\n", -7 / 2, -7 % 2);
    return 0;
}
