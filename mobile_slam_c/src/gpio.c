/* Under -std=c11 glibc hides POSIX/Linux names (O_CLOEXEC, ...) unless asked. Must come before any #include. */
#if defined(__linux__)
#define _POSIX_C_SOURCE 200809L
#define _DEFAULT_SOURCE 1
#endif

#include "gpio.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

void gpio_default_pins(GpioPins *p) {
    static const int b[NUM_BUTTONS] = {2, 17, 5};
    static const int l[NUM_BUTTONS] = {3, 27, 6};
    memcpy(p->button_gpio, b, sizeof b);
    memcpy(p->led_gpio, l, sizeof l);
    p->chip_path = NULL;
}

#if defined(__linux__)
#include <errno.h>
#include <fcntl.h>
#include <linux/gpio.h>
#include <sys/ioctl.h>
#include <unistd.h>

#ifndef GPIO_V2_GET_LINE_IOCTL
#error "linux/gpio.h is too old: need kernel headers 5.10+ for the GPIO v2 interface (sudo apt install linux-libc-dev)"
#endif

typedef struct {
    int chip_fd;
    int in_fd, out_fd;   /* line-request file descriptors for the buttons / the LEDs */
} GpioCtx;

/* Which /dev/gpiochipN holds the 40-pin header? The numbering differs between Pi models (and
 * kernel versions), so ask each chip for its label instead of hard-coding a number. */
static int chip_score(const char *label) {
    if (strstr(label, "rp1")) return 3;                                  /* Raspberry Pi 5: the RP1 I/O chip */
    if (strstr(label, "bcm2711") || strstr(label, "bcm2835") || strstr(label, "bcm2837")) return 2; /* Pi 4, 3, Zero */
    return 0;
}

static int find_chip(char *path, size_t path_size) {
    int best = 0, best_score = 0;
    for (int i = 0; i < 16; i++) {
        char p[64];
        snprintf(p, sizeof p, "/dev/gpiochip%d", i);
        int fd = open(p, O_RDONLY | O_CLOEXEC);
        if (fd < 0) continue;
        struct gpiochip_info info;
        memset(&info, 0, sizeof info);
        if (ioctl(fd, GPIO_GET_CHIPINFO_IOCTL, &info) == 0 && info.lines >= 28) {
            int s = chip_score(info.label);
            if (s > best_score) { best_score = s; best = i; }
        }
        close(fd);
    }
    if (best_score == 0) return -1;
    snprintf(path, path_size, "/dev/gpiochip%d", best);
    return 0;
}

static int gpio_read(void *c, int pressed[NUM_BUTTONS]) {
    GpioCtx *g = (GpioCtx *)c;
    struct gpio_v2_line_values v;
    memset(&v, 0, sizeof v);
    v.mask = (1u << NUM_BUTTONS) - 1;
    if (ioctl(g->in_fd, GPIO_V2_LINE_GET_VALUES_IOCTL, &v) != 0) return -1;
    for (int i = 0; i < NUM_BUTTONS; i++) pressed[i] = ((v.bits >> i) & 1u) ? 0 : 1; /* pulled up: 0 = pressed */
    return 0;
}

static void gpio_write(void *c, unsigned leds) {
    GpioCtx *g = (GpioCtx *)c;
    struct gpio_v2_line_values v;
    memset(&v, 0, sizeof v);
    v.mask = (1u << NUM_BUTTONS) - 1;
    v.bits = leds & v.mask;
    ioctl(g->out_fd, GPIO_V2_LINE_SET_VALUES_IOCTL, &v);
}

static void gpio_close(void *c) {
    GpioCtx *g = (GpioCtx *)c;
    gpio_write(g, 0);
    close(g->out_fd);
    close(g->in_fd);
    close(g->chip_fd);
    free(g);
}

static int request_lines(int chip_fd, const int pins[NUM_BUTTONS], unsigned long long flags, const char *name) {
    struct gpio_v2_line_request rq;
    memset(&rq, 0, sizeof rq);
    for (int i = 0; i < NUM_BUTTONS; i++) rq.offsets[i] = (unsigned)pins[i];
    rq.num_lines = NUM_BUTTONS;
    snprintf(rq.consumer, sizeof rq.consumer, "%s", name);
    rq.config.flags = flags;
    if (ioctl(chip_fd, GPIO_V2_GET_LINE_IOCTL, &rq) != 0) return -1;
    return rq.fd;
}

PanelIo gpio_io_open(const GpioPins *pins, char *err, size_t err_size) {
    PanelIo none = {NULL, NULL, NULL, NULL};
    char path[64];
    const char *chip = pins->chip_path;
    if (!chip) {
        if (find_chip(path, sizeof path) != 0) {
            snprintf(err, err_size, "no Raspberry Pi GPIO chip found in /dev/gpiochip* (is this a Raspberry Pi?)");
            return none;
        }
        chip = path;
    }
    int chip_fd = open(chip, O_RDWR | O_CLOEXEC);
    if (chip_fd < 0) {
        snprintf(err, err_size, "cannot open %s: %s (is your user in the 'gpio' group?)", chip, strerror(errno));
        return none;
    }
    int in_fd = request_lines(chip_fd, pins->button_gpio, GPIO_V2_LINE_FLAG_INPUT | GPIO_V2_LINE_FLAG_BIAS_PULL_UP,
                              "mobile_scan buttons");
    if (in_fd < 0) {
        snprintf(err, err_size, "cannot claim the button pins (GPIO %d, %d, %d) on %s: %s%s", pins->button_gpio[0],
                 pins->button_gpio[1], pins->button_gpio[2], chip, strerror(errno),
                 errno == EBUSY ? " - another program or the I2C overlay is using them" : "");
        close(chip_fd);
        return none;
    }
    int out_fd = request_lines(chip_fd, pins->led_gpio, GPIO_V2_LINE_FLAG_OUTPUT, "mobile_scan leds");
    if (out_fd < 0) {
        snprintf(err, err_size, "cannot claim the LED pins (GPIO %d, %d, %d) on %s: %s%s", pins->led_gpio[0],
                 pins->led_gpio[1], pins->led_gpio[2], chip, strerror(errno),
                 errno == EBUSY ? " - another program or the I2C overlay is using them" : "");
        close(in_fd);
        close(chip_fd);
        return none;
    }
    GpioCtx *g = (GpioCtx *)calloc(1, sizeof *g);
    if (!g) {
        close(out_fd); close(in_fd); close(chip_fd);
        snprintf(err, err_size, "out of memory");
        return none;
    }
    g->chip_fd = chip_fd;
    g->in_fd = in_fd;
    g->out_fd = out_fd;
    PanelIo io = {gpio_read, gpio_write, gpio_close, g};
    return io;
}

#else /* not Linux: there is no GPIO back end */

PanelIo gpio_io_open(const GpioPins *pins, char *err, size_t err_size) {
    (void)pins;
    PanelIo none = {NULL, NULL, NULL, NULL};
    snprintf(err, err_size, "GPIO is only supported when built on Linux (Raspberry Pi) with kernel 5.10+ headers");
    return none;
}

#endif
