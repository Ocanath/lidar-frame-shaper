# 14: Button and LED wiring (stand-alone scanner)

```
figure: button wiring

   Button 1 (start)   switch: black  -> pin  3 (GPIO  2)     LED: green -> pin  5 (GPIO  3)
   Button 2 (stop)    switch: white  -> pin 11 (GPIO 17)     LED: blue  -> pin 13 (GPIO 27)
   Button 3 (SLAM)    switch: yellow -> pin 29 (GPIO  5)     LED: red   -> pin 31 (GPIO  6)

   The other terminal of every switch and every LED goes to a GND pin.
```

This page is the wiring reference for `mobile_scan --device`. The three push buttons are **illuminated**: each one has a switch **and** an LED inside the same housing, so each button has **four terminals**: two for the switch and two for the LED. That is why there are six signal wires.

> **What is confirmed and what is not.** The pin numbers come from the KiCad schematic (`breakoutboard.kicad_sch`) and match the SPI pins (19, 21, 23). Nothing here has been run on a real Pi yet. Three things are still open and are listed at the end: whether the buttons' LEDs have a built-in resistor, which wire is really which colour, and the blue LED's label.

## The wiring table

| Button | What it does | Switch wire | Switch to header pin | GPIO (BCM) | LED wire | LED to header pin | GPIO (BCM) |
|---|---|---|---|---|---|---|---|
| **1** | start recording | black | 3 | 2 | green | 5 | 3 |
| **2** | stop recording | white | 11 | 17 | blue | 13 | 27 |
| **3** | SLAM on / off | yellow | 29 | 5 | red | 31 | 6 |

The wire colours are the names used in the schematic (`blackwire_switch1`, `greenwire_switch1`, and so on). Check them against your real cable before trusting them.

**The second terminals.** Each switch's other terminal and each LED's other terminal goes to ground. Any Pi GND pin works: 6, 9, 14, 20, 25, 30, 34 or 39. Several can share one ground wire.

## How the program uses each wire

| Wire | Pin mode | What the program sees |
|---|---|---|
| switch (black, white, yellow) | input with the Pi's internal pull-up on | **released = high (1), pressed = low (0)**. The program inverts it, so a press is "1" inside the code. |
| LED (green, blue, red) | output | **high = lit, low = off**, current flows from the pin through the LED to ground |

This is why the switch has no resistor of its own and why the LED must be current-limited (next section).

## The LED current question, now that the LEDs are inside the buttons

The breakout board connects each LED straight from a GPIO pin to ground: **there is no series resistor on the board.** An LED needs something to limit its current. Since the LEDs live inside the buttons, the resistor can only be in one of two places: **inside the button**, or **added by you** in the cable. You need to find out which.

| What your button is | What it means |
|---|---|
| a "3 V" or "3.3 V" LED button | probably a **bare LED with no resistor**. Add one yourself. |
| a "5 V", "12 V" or "24 V" LED button | usually has a **resistor built in**. It is safe on 3.3 V but will glow dimly. |
| no marking | measure it (below), or treat it as bare |

**How to check.**

1. **Read the part number or listing.** Look for "LED voltage" or "LED 5V / 12V".
2. **Use a multimeter on the diode-test setting.** Touch the two LED terminals on the button. A bare LED shows a forward voltage of roughly 1.8 to 3 V. A built-in resistor makes the reading higher, or the LED not light at all.
3. **If you are unsure, assume it is bare** and put a resistor in series with each LED wire.

**Choosing a resistor for a bare LED.** The Pi's pins are 3.3 V. A red or yellow LED drops about 2 V, so about 1.3 V is left across the resistor. A **330 ohm** resistor then gives roughly **4 mA**, which is bright enough and well inside what a pin can supply (the Pi's default drive is 8 mA per pin). A blue, green or white LED drops about 3 V, which leaves almost no headroom at 3.3 V: a 330 ohm resistor would give under 1 mA and it would be very dim. For those, use a smaller resistor, around 47 to 100 ohm, and check the current stays under 8 mA.

> These numbers are typical values, not measurements of your LEDs.

## Two things about GPIO 2 and 3

GPIO 2 and 3 (pins 3 and 5) are the Pi's I2C pins. Two consequences:

- **I2C must be off.** If it is enabled in `raspi-config`, the pins are busy and the program says so. (The IMU uses SPI, not I2C.)
- **LED 1 may glow faintly when idle.** On Raspberry Pi boards these two pins have fixed pull-up resistors to 3.3 V (about 1.8 kilohm). When the pin is not being driven low, a little current can flow through LED 1. A faint glow before the program starts is therefore not by itself a fault.

## Before you power it: check the header (do not skip this)

A mirrored or shifted 40-pin header puts 5 V or ground on signal pins, and that can destroy a sensor (it has happened on this project). Check **before** every power-up:

1. **Orientation.** The board's 3.3 V supply must reach a Pi 3V3 pin (1 or 17), never pin 2 or 4 (those are 5 V). The SPI pins must reach Pi pins **19 (MOSI), 21 (MISO) and 23 (SCK)**.
2. **Seating.** The female header must be fully down and in the right row, with no one-row offset.
3. **Pin 1.** It is usually marked with a square pad or a printed "1". Make sure the board's pin 1 matches the Pi's.

## Bring-up order

1. Check the header as above, then plug the board in.
2. Fit the resistors if your buttons need them.
3. On the Pi, in `mobile_slam_c`: `make tools`, then `./build/gpio_test`. It lights LED 1, 2 and 3 in turn, then lights each LED while its button is held. If an LED lights for the wrong button, the swap is the fix below.
4. Test the IMU: `sudo ./spi_diag` from the `rpi_driver` repo, then `./build/imu_check`.
5. Run `./build/mobile_scan --device --data-dir ~/scans`. Button 1 starts, button 2 stops, button 3 toggles SLAM, and all three held for about 3 seconds shuts the Pi down.

**If a button or LED is on the wrong pin,** you do not need to recompile:

```
./build/mobile_scan --device --gpio-pins B1 B2 B3 L1 L2 L3
```

Give the six BCM numbers in that order, for example `--gpio-pins 2 17 5 3 27 6`.

## Open items

| Open item | Why it matters |
|---|---|
| **LED resistors.** Are they inside your buttons? | Wrong answer can damage the LED or the Pi's pin. Check the rating or measure. |
| **Blue LED label.** The schematic names its net `BLUEWIRESWITCH1` but the component `bluewire_switch2`. Blue is assumed to be LED 2 (by elimination). | If the blue LED lights for the wrong button, use `--gpio-pins`. |
| **Real wire colours.** The table uses the schematic's names. | Your cable may differ. Trace each wire to its pin with a multimeter's continuity setting. |
| **Not run on a Pi.** The GPIO code, systemd service and shutdown have never run on real hardware. | `gpio_test` is the first check. |
