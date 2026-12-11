/* hw6_sizes.c - HOMEWORK 6: predict, then run.
 * On paper, work out sizeof each struct and the offset of every member BEFORE you run this.
 * Rules: each member sits at an offset that is a multiple of its own size (its alignment), and
 * the whole struct is padded at the end to a multiple of its largest member's alignment.
 *   gcc -std=c11 -Wall -Wextra hw6_sizes.c -o hw6 && ./hw6
 */
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

struct A { char c; int i; char d; };
struct B { int i; char c; char d; };
struct C { char c; double d; int i; };
struct D { uint8_t a; uint16_t b; uint8_t c; uint32_t d; };

/* RxItem from rxqueue.h, and the same with a payload sized for one LiDAR packet only. */
typedef struct { int stream; double rx_s; size_t len; uint8_t data[2048]; } RxItem;
typedef struct { int stream; double rx_s; size_t len; uint8_t data[1242]; } RxItemSmall;

int main(void)
{
    printf("sizeof(struct A) = %zu\n", sizeof(struct A));
    printf("sizeof(struct B) = %zu\n", sizeof(struct B));
    printf("sizeof(struct C) = %zu\n", sizeof(struct C));
    printf("sizeof(struct D) = %zu   offsets: a=%zu b=%zu c=%zu d=%zu\n", sizeof(struct D),
           offsetof(struct D, a), offsetof(struct D, b), offsetof(struct D, c), offsetof(struct D, d));
    printf("sizeof(RxItem)      = %zu\n", sizeof(RxItem));
    printf("sizeof(RxItemSmall) = %zu\n", sizeof(RxItemSmall));
    return 0;
}
