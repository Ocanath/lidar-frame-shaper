/*
 * gpio_test - check the front-panel wiring on the Pi BEFORE trusting the scanner to it.
 *
 *     ./build/gpio_test [--gpio-pins B1 B2 B3 L1 L2 L3] [--gpiochip /dev/gpiochipN]
 *
 *  1. The three LEDs light one after another (about 3 s): check each one comes on, and which colour
 *     is which. Expected order: LED 1 (green), LED 2 (blue), LED 3 (red).
 *  2. Then each button lights its own LED while you hold it, and every change is printed.
 *     Expected: button 1 -> LED 1, button 2 -> LED 2, button 3 -> LED 3.
 * Ctrl+C to quit. If a pin cannot be claimed, the message says why.
 */
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "gpio.h"
#include "platform.h"

static volatile sig_atomic_t g_stop = 0;
static void on_sig(int s) { (void)s; g_stop = 1; }

int main(int argc, char **argv) {
    GpioPins pins;
    gpio_default_pins(&pins);
    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "--gpiochip") && i + 1 < argc) pins.chip_path = argv[++i];
        else if (!strcmp(argv[i], "--gpio-pins") && i + 6 < argc) {
            for (int k = 0; k < NUM_BUTTONS; k++) pins.button_gpio[k] = atoi(argv[++i]);
            for (int k = 0; k < NUM_BUTTONS; k++) pins.led_gpio[k] = atoi(argv[++i]);
        } else { fprintf(stderr, "usage: %s [--gpio-pins B1 B2 B3 L1 L2 L3] [--gpiochip PATH]\n", argv[0]); return 2; }
    }
    char err[300] = "";
    PanelIo io = gpio_io_open(&pins, err, sizeof err);
    if (!io.read) { fprintf(stderr, "cannot open the GPIO pins: %s\n", err); return 1; }
    signal(SIGINT, on_sig);

    printf("buttons on GPIO %d %d %d, LEDs on GPIO %d %d %d\n", pins.button_gpio[0], pins.button_gpio[1],
           pins.button_gpio[2], pins.led_gpio[0], pins.led_gpio[1], pins.led_gpio[2]);
    printf("step 1: LEDs 1, 2, 3 light in turn...\n");
    for (int i = 0; i < 3 && !g_stop; i++) {
        io.write(io.ctx, 1u << i);
        printf("  LED %d on\n", i + 1);
        plat_sleep_ms(1000);
    }
    io.write(io.ctx, 0);
    printf("step 2: press the buttons (Ctrl+C to quit)\n");
    int last[NUM_BUTTONS] = {-1, -1, -1};
    while (!g_stop) {
        int pressed[NUM_BUTTONS];
        if (io.read(io.ctx, pressed) != 0) { fprintf(stderr, "read failed\n"); break; }
        unsigned leds = 0;
        for (int i = 0; i < NUM_BUTTONS; i++) {
            if (pressed[i]) leds |= 1u << i;
            if (pressed[i] != last[i]) {
                printf("  button %d %s\n", i + 1, pressed[i] ? "PRESSED" : "released");
                last[i] = pressed[i];
            }
        }
        io.write(io.ctx, leds);
        fflush(stdout);
        plat_sleep_ms(10);
    }
    io.close(io.ctx);
    return 0;
}
