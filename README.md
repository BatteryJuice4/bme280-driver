# bme280-driver

A small, MCU-independent C driver for the **Bosch BME280** pressure, temperature and
humidity sensor on I²C. Written from the BME280 datasheet (BST-BME280-DS001, rev. 1.24).

- **No platform code.** You give it one I²C callback and a microsecond delay.
- **Forced mode, weather settings:** one measurement when you ask, then back to sleep
  (0.1 µA), with 1× oversampling and no filter, the datasheet's "weather monitoring"
  setting (Section 3.5.1).
- The datasheet's **integer compensation** (32-bit temperature and humidity, 64-bit
  pressure), checked against Bosch's published worked example (25.08 °C, 100 653 Pa).
- Results: centi-degrees, pascals, milli-percent humidity.
- **Blocking or not:** `bme280_measure()`, or `bme280_start()` + `bme280_fetch()`.
- No allocation, C11, MIT licence.

## Status

> ⚠️ **Untested on real hardware.** Checked against a fake chip written from the
> datasheet (and the test was itself checked by breaking the driver on purpose).

**Not included:** SPI, normal mode, other oversampling and filter settings, the BMP280
(no humidity; it answers chip id 0x58 and `bme280_init` refuses it).

## Using it

```c
#include "bme280.h"

static const bme280_bus_t bus = {NULL, my_i2c_xfer, my_delay_us};
static bme280_t bme = {.bus = &bus, .addr = BME280_ADDR_LOW};

bme280_init(&bme);
bme280_reading_t r;
if (bme280_measure(&bme, &r) == BME280_OK) {
    printf("%ld.%02ld C  %lu Pa  %ld.%03ld %%RH\n", r.temp_cdeg_c / 100,
           labs(r.temp_cdeg_c % 100), r.pressure_pa, r.rh_mpct / 1000, r.rh_mpct % 1000);
}
```

`my_i2c_xfer(ctx, addr, tx, ntx, rx, nrx)` writes `tx` if `ntx > 0`, then reads into `rx`
if `nrx > 0` (a repeated START between them is fine), then STOP; return 0, or negative.

## Building and testing

```sh
cmake -S . -B build && cmake --build build && ctest --test-dir build
```

Used by [Almanac](https://github.com/BatteryJuice4/Almanac), a handheld PDA.
