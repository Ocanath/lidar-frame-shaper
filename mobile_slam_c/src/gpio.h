/*
 * gpio.h - the real front panel: Raspberry Pi GPIO pins for the 3 buttons and 3 LEDs.
 *
 * Uses the Linux GPIO character-device interface (/dev/gpiochipN, "uAPI v2", kernel 5.10+),
 * which needs only the kernel headers - no libgpiod, no wiringPi, no root (the default Pi user
 * is in the `gpio` group). On other systems gpio_io_open() returns "no back end".
 *
 * Wiring (from breakoutboard.kicad_sch; "pin" = physical pin of the 40-pin connector):
 *               button -> GPIO (BCM)        LED -> GPIO (BCM)
 *   button 1    SW1   pin  3  GPIO 2        green   pin  5  GPIO 3
 *   button 2    SW2   pin 11  GPIO 17       blue    pin 13  GPIO 27
 *   button 3    SW3   pin 29  GPIO 5        red     pin 31  GPIO 6
 * Each button connects its GPIO to GND when pressed (so the pin is pulled up and reads 0 when
 * pressed); each LED's anode is on the GPIO and its cathode on GND.
 */
#ifndef GPIO_H
#define GPIO_H

#include <stddef.h>

#include "panel.h"

typedef struct {
    int button_gpio[NUM_BUTTONS];
    int led_gpio[NUM_BUTTONS];
    const char *chip_path;      /* e.g. "/dev/gpiochip0"; NULL = find the Pi's header chip automatically */
} GpioPins;

void gpio_default_pins(GpioPins *p);
/* On failure returns an io with read == NULL and puts a human-readable reason in err. */
PanelIo gpio_io_open(const GpioPins *pins, char *err, size_t err_size);

#endif
