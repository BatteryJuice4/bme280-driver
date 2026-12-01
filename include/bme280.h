/*
 * bme280.h — Bosch BME280 pressure, temperature and humidity sensor, MCU-independent, on
 * I2C. https://github.com/BatteryJuice4/bme280-driver — MIT licence.
 *
 * Written from the BME280 datasheet (Bosch Sensortec BST-BME280-DS001, revision 1.24).
 * The chip sits at 0x76 (SDO to GND) or 0x77 (SDO to VDDIO), chip id 0x60 in register
 * 0xD0 (Section 5.4.1). Each chip carries its own trimming values (Table 16), read once
 * at start; the raw readings go through the datasheet's integer compensation (Section
 * 4.2.3: 32-bit temperature and humidity, 64-bit pressure).
 *
 * The driver runs the chip in **forced mode**: one measurement on request, then back to
 * sleep (0.1 µA typical, Table 1). That is the datasheet's "weather monitoring" setting
 * (Section 3.5.1): 1x oversampling of each value, filter off. A measurement then takes at
 * most 9.3 ms (Section 9.1: 1.25 + 2.3 + (2.3 + 0.575) + (2.3 + 0.575) ms).
 *
 * Results: temperature in centi-degrees (2150 = 21.50 °C), pressure in pascals (101325),
 * humidity in milli-percent (45250 = 45.25 %RH). No allocation, no platform code.
 *
 * UNTESTED ON HARDWARE: verified against the datasheet with a host unit test only.
 */
#ifndef BME280_H
#define BME280_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BME280_ADDR_LOW  0x76u /* SDO to GND */
#define BME280_ADDR_HIGH 0x77u /* SDO to VDDIO */

/* Registers (Section 5.3, Table 18). */
#define BME280_REG_CALIB00   0x88u /* ..0xA1: dig_T1..dig_H1 */
#define BME280_REG_ID        0xD0u
#define BME280_REG_RESET     0xE0u
#define BME280_REG_CALIB26   0xE1u /* ..0xE7: dig_H2..dig_H6 */
#define BME280_REG_CTRL_HUM  0xF2u
#define BME280_REG_STATUS    0xF3u
#define BME280_REG_CTRL_MEAS 0xF4u
#define BME280_REG_CONFIG    0xF5u
#define BME280_REG_DATA      0xF7u /* ..0xFE: press, temp, hum */

#define BME280_CHIP_ID       0x60u
#define BME280_RESET_WORD    0xB6u
#define BME280_STATUS_MEASURING 0x08u
#define BME280_STATUS_IM_UPDATE 0x01u

/* Worst-case measurement time with 1x oversampling of all three (Section 9.1). */
#define BME280_WAIT_US 9300u
/* Start-up time after power-on or reset (Table 1: 2 ms). */
#define BME280_STARTUP_US 2000u

enum {
    BME280_OK = 0,
    BME280_E_BUS = -1,   /* the I2C callback failed */
    BME280_E_ID = -2,    /* something answered, but it is not a BME280 */
    BME280_E_BUSY = -3,  /* the measurement has not finished */
};

typedef struct {
    void *ctx;
    /* One I2C transaction to 7-bit `addr`: write tx[0..ntx) if ntx > 0, then (repeated
     * START) read rx[0..nrx) if nrx > 0, then STOP. Register reads are a one-byte write of
     * the register address followed by the read (Section 6.2.2). Return 0 on success,
     * negative on a NACK or timeout. */
    int (*xfer)(void *ctx, uint8_t addr, const uint8_t *tx, size_t ntx, uint8_t *rx, size_t nrx);
    /* Wait at least `us` microseconds. Only bme280_init() and bme280_measure() wait. */
    void (*delay_us)(void *ctx, unsigned us);
} bme280_bus_t;

/* Trimming values (Table 16). */
typedef struct {
    uint16_t t1;
    int16_t t2, t3;
    uint16_t p1;
    int16_t p2, p3, p4, p5, p6, p7, p8, p9;
    uint8_t h1, h3;
    int16_t h2, h4, h5;
    int8_t h6;
} bme280_calib_t;

typedef struct {
    const bme280_bus_t *bus;
    uint8_t addr; /* BME280_ADDR_LOW or _HIGH */
    bme280_calib_t calib; /* filled by bme280_init() */
} bme280_t;

typedef struct {
    int32_t temp_cdeg_c; /* 2150 = 21.50 °C */
    uint32_t pressure_pa;
    int32_t rh_mpct;     /* 45250 = 45.25 %RH */
} bme280_reading_t;

/* Checks the chip id, soft-resets it, waits for its trimming values to load and reads
 * them, and sets the weather-monitoring configuration (forced mode, chip left asleep). */
int bme280_init(bme280_t *dev);

/* Split measurement, for callers that must not block: start (the chip measures once and
 * goes back to sleep), wait at least BME280_WAIT_US, then fetch (BME280_E_BUSY if it is
 * still measuring). */
int bme280_start(bme280_t *dev);
int bme280_fetch(bme280_t *dev, bme280_reading_t *out);
/* Start, wait, fetch. */
int bme280_measure(bme280_t *dev, bme280_reading_t *out);

/* Section 4.2.3 on raw readings (20-bit temperature and pressure, 16-bit humidity):
 * exposed for tests and for callers that read the registers themselves. */
void bme280_compensate(const bme280_calib_t *c, int32_t adc_t, int32_t adc_p, int32_t adc_h,
                       bme280_reading_t *out);
/* Parses the 26 + 7 trimming bytes read from 0x88..0xA1 and 0xE1..0xE7. */
void bme280_parse_calib(const uint8_t a[26], const uint8_t b[7], bme280_calib_t *c);

#ifdef __cplusplus
}
#endif

#endif
