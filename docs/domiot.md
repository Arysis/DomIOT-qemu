# What this fork adds for domIOT

This branch (`domiot/main`) is the emulator used by [domIOT](https://github.com/Arysis/domIOT).
`picsimlab-esp32` is an exact copy of [lcgamboa's branch](https://github.com/lcgamboa/qemu/tree/picsimlab-esp32);
our series is rebased on it when it moves. Pull requests target `domiot/main`.
It adds to the `esp32c3-picsimlab` machine what a simulation of battery devices
needs. Everything below is tested by `.github/workflows/domiot.yml`.

## Deep sleep

The RTC controller (`/machine/rtccntl`) now handles the deep sleep that ESP-IDF
asks for (`RTC_CNTL_STATE0.SLEEP_EN` with `DIG_PWC.DG_WRAP_PD_EN`):

| Property | Meaning |
|---|---|
| `sleep-mode=jump` (default) | the virtual clock jumps to the wake-up time at once |
| `sleep-mode=wait` | the clock keeps running at its normal pace until the wake-up |
| `pause-on-sleep=on` | the machine pauses when the firmware goes to sleep; the orchestrator resumes it with `cont` |
| `sleep-state` (read) | `awake`, `deep-sleep` or `light-sleep` |
| `wake-deadline-ns` (read) | virtual time of the RTC alarm, or -1 |
| `wake-gpio-high`, `wake-gpio-low` (read) | wake-up pins, as a bit mask |
| `rtc-time-ns` (read) | RTC time |

Wake-up sources: the RTC timer and GPIO 0 to 5 (the ESP32-C3 has no ext1). A pin
is set with QMP: `qom-set /machine/gpio gpioN true`.

The slow clock (RC_SLOW) runs at exactly 136 054 Hz, 294 crystal cycles per
tick, so that the calibration ESP-IDF does before sleeping is exact. Before, a
truncated calibration made every sleep 60 ppm short.

**Not supported: light sleep.** A firmware that asks for light sleep gets a
warning (once) and keeps running as if it were awake. Its timings are then wrong.

## Time gate

`/machine/timegate` stops the virtual clock at a given time (`deadline-ns`), to
the nanosecond, with or without sleeps. `fired` counts the stops and `clock-ns`
reads the clock. The domIOT orchestrator uses it to step the machine in time
with the other models.

## Snapshots

The RTC state is saved with the machine (`migrate "file:…"`, then
`-incoming file:…`): a sleep in progress, its alarm and the wake-up registers
survive. The time gate is not saved: the orchestrator sets it again after a
restore.

## Trace events

`-trace "esp32c3_rtc_*"` prints every sleep and wake-up:
`esp32c3_rtc_sleep`, `esp32c3_rtc_sleep_forever`, `esp32c3_rtc_wake cause=…`.

## Other changes

- Wi-Fi: the access point's name and channel come from `DOMIOT_WIFI_SSID` and
  `DOMIOT_WIFI_CHANNEL`.
- The hardware random number generator and the RSSI noise follow `-seed`, so
  that two runs with the same seed are the same.
- PICSimLab's pin functions take the main lock before they touch the machine.
- The main loop of this fork uses its own GLib context. The qtest server and the
  incoming migration now use it too; they never ran before.
- `-accel qtest` works: the CPU no longer needs TCG to be created.
- The parts' peripherals reach the bridge on the three machines that domIOT drives
  (`esp32c3-picsimlab`, `esp32s3` and `esp32-picsimlab` without PICSimLab): I2C, LEDC,
  RMT in both directions, the ADCs, SPI, and the single-wire parts (DHT, DS18B20) on any
  GPIO. `domiot_rmt.c` models the RMT of the three chips, each with its register map;
  the ESP32-S3 uses the ESP32-C3's I2C and LEDC models, whose registers it shares, and
  `esp32s3_sens.c` for its ADCs. `domiot_mcpwm.c` reports what the MCPWM of the ESP32
  and the ESP32-S3 does to its pins (ESP32Servo uses it), as the LEDC does.
  The classic ESP32's eFuse has an ADC reference (1100 mV), as every real chip. `tests/domiot/chips_test.py` checks them all the same way.
- The cycle counters of the ESP32-S3 and the ESP32-C3 run at the frequency that the clock
  registers say, and the registers keep what the firmware writes. It read 80 MHz while they
  ran at 40 and 160: `pulseIn()` measured half of a pulse, or twice.
  On the ESP32-S3, `PLL_FREQ_SEL` is 1 for 480 MHz: the header had it the wrong way round.
- The parts that answer the pins at once (HC-SR04, HX711, matrix keypad, TM1637), a flow
  meter's pulses, a sine on an ADC channel (`logic_dev`, `domiot_logic.c`) and a microSD card
  on SPI, from an image file (`spi_dev` of type `sd`, `domiot_sdcard.c`). domIOT has the same
  two files for its own emulators, in `emulators/common`: change both.
  `tests/domiot/logic_test.py` plays them without firmware.

## Tests

- `tests/domiot/rtc_registers_test.py QEMU`: register tests with qtest, no
  firmware needed (timer, ticks, calibration, GPIO, reset, snapshot).
- The end-to-end tests run the domIOT mailbox firmware: see
  `.github/workflows/domiot.yml`.
