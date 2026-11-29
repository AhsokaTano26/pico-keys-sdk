#ifndef PICOKEYS_BUTTON_CONFIG_H
#define PICOKEYS_BUTTON_CONFIG_H

/* ESP32-S3 Zero + TTP223: SIG -> GPIO7, VCC -> 3.3V, GND -> GND.
 * Use momentary/direct output. Default: high while touched, low on release.
 * Set BUTTON_USE_TTP223=0 and rebuild for the native capacitive lid instead.
 * These options can also be supplied as compiler definitions.
 */
#ifndef BUTTON_USE_TTP223
#define BUTTON_USE_TTP223 1
#endif
#ifndef BUTTON_TTP223_GPIO
#define BUTTON_TTP223_GPIO 7
#endif
#ifndef BUTTON_TTP223_ACTIVE_LEVEL
#define BUTTON_TTP223_ACTIVE_LEVEL 1
#endif
#ifndef BUTTON_TTP223_STARTUP_MS
#define BUTTON_TTP223_STARTUP_MS 1000
#endif

/* Native backend only: ESP32-S3 GPIO numbers, not connector pin numbers.
 * GPIO0 stays BOOT. Add/remove entries and rebuild; an empty list disables it.
 * Only GPIO1..GPIO14 support native capacitive touch on ESP32-S3.
 * Select only connected electrodes, never LEDs or other peripherals.
 * This list is not initialized or scanned while BUTTON_USE_TTP223 is 1.
 */
#define BUTTON_TOUCH_GPIOS 7, 8, 9, 14

/* Rise above the idle baseline: press at 15%, release below 8%.
 * Tune for the actual electrode. Keep electrodes untouched during boot.
 */
#define BUTTON_TOUCH_PRESS_PERCENT 15
#define BUTTON_TOUCH_RELEASE_PERCENT 8
#define BUTTON_INPUT_DEBOUNCE_MS 30

#endif
