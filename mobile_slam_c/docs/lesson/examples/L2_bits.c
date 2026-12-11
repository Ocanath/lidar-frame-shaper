/* L2_bits.c - bit masks: how three buttons and three LEDs fit in one small integer */
#include <stdint.h>
#include <stdio.h>

#define BTN_EVENT_1 0x1u
#define BTN_EVENT_2 0x2u
#define BTN_EVENT_3 0x4u

static void show(const char *what, uint32_t v)
{
    printf("%-34s %c%c%c  (= %u)\n", what, (v & 4) ? '1' : '0', (v & 2) ? '1' : '0', (v & 1) ? '1' : '0', (unsigned)v);
}

int main(void)
{
    uint32_t events = 0;
    show("nothing yet", events);

    events |= (1u << 0);                       /* set bit 0: button 1 was clicked */
    show("after button 1 click:  |= (1u<<0)", events);
    events |= (1u << 2);                       /* set bit 2: button 3 was clicked */
    show("after button 3 click:  |= (1u<<2)", events);

    printf("button 2 in there?   events & BTN_EVENT_2 -> %s\n", (events & BTN_EVENT_2) ? "yes" : "no");
    printf("button 3 in there?   events & BTN_EVENT_3 -> %s\n", (events & BTN_EVENT_3) ? "yes" : "no");

    uint32_t taken = events;                   /* "take" = copy it out, then clear it */
    events = 0;
    show("taken (handed to the main thread)", taken);
    show("what is left", events);

    /* The GPIO chip returns the 3 button pins as bits. They are pulled UP: 0 means pressed. */
    uint32_t pins = 0x5;                       /* binary 101: pin0=1 (up), pin1=0 (DOWN), pin2=1 (up) */
    int pressed[3];
    for (int i = 0; i < 3; i++) pressed[i] = ((pins >> i) & 1u) ? 0 : 1;   /* shift, mask, invert */
    show("pin levels read from the chip", pins);
    printf("so pressed[] = {%d, %d, %d}\n", pressed[0], pressed[1], pressed[2]);

    /* LEDs: build the output mask by setting bits, then clear one with &= ~mask. */
    unsigned led = 0;
    led |= 0x2u;                               /* LED 2: stopped, ready */
    led |= 0x4u;                               /* LED 3: SLAM on */
    show("LEDs lit", led);
    led &= ~0x2u;                              /* clear bit 1 only */
    show("after  &= ~0x2u (LED 2 off)", led);
    return 0;
}
