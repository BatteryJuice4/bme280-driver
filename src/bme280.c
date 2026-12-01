/*
 * bme280.c — Bosch BME280 driver. https://github.com/BatteryJuice4/bme280-driver — MIT.
 * Section and table numbers refer to the datasheet BST-BME280-DS001, revision 1.24.
 */
#include "bme280.h"

/* ctrl_meas (Section 5.4.5): osrs_t = 1x (001), osrs_p = 1x (001), mode in bits 1:0. */
#define CTRL_MEAS_SLEEP  0x24u /* 001 001 00 */
#define CTRL_MEAS_FORCED 0x25u /* 001 001 01 */
#define CTRL_HUM_1X      0x01u /* osrs_h = 1x (Section 5.4.3) */
#define CONFIG_NO_FILTER 0x00u /* filter off, no SPI 3-wire (Section 5.4.6) */

static int rd(bme280_t *dev, uint8_t reg, uint8_t *buf, size_t n)
{
    return dev->bus->xfer(dev->bus->ctx, dev->addr, &reg, 1, buf, n) < 0 ? BME280_E_BUS
                                                                         : BME280_OK;
}

static int wr(bme280_t *dev, uint8_t reg, uint8_t v)
{
    const uint8_t tx[2] = {reg, v}; /* Section 6.2.1: register address, then data */
    return dev->bus->xfer(dev->bus->ctx, dev->addr, tx, 2, NULL, 0) < 0 ? BME280_E_BUS
                                                                        : BME280_OK;
}

void bme280_parse_calib(const uint8_t a[26], const uint8_t b[7], bme280_calib_t *c)
{
    /* Table 16: 0x88.. little-endian words, 0xA1 = dig_H1; 0xE1.. the humidity values,
     * with dig_H4/dig_H5 as 12-bit signed numbers sharing 0xE5. */
#define U16(p) ((uint16_t)((p)[0] | (p)[1] << 8))
    c->t1 = U16(a + 0);
    c->t2 = (int16_t)U16(a + 2);
    c->t3 = (int16_t)U16(a + 4);
    c->p1 = U16(a + 6);
    c->p2 = (int16_t)U16(a + 8);
    c->p3 = (int16_t)U16(a + 10);
    c->p4 = (int16_t)U16(a + 12);
    c->p5 = (int16_t)U16(a + 14);
    c->p6 = (int16_t)U16(a + 16);
    c->p7 = (int16_t)U16(a + 18);
    c->p8 = (int16_t)U16(a + 20);
    c->p9 = (int16_t)U16(a + 22);
    c->h1 = a[25]; /* 0xA1 (0xA0 is unused) */
    c->h2 = (int16_t)U16(b + 0);
    c->h3 = b[2];
    c->h4 = (int16_t)((int16_t)(int8_t)b[3] * 16 | (b[4] & 0x0F)); /* 0xE4 [11:4], 0xE5 [3:0] */
    c->h5 = (int16_t)((int16_t)(int8_t)b[5] * 16 | (b[4] >> 4));   /* 0xE6 [11:4], 0xE5 [7:4] */
    c->h6 = (int8_t)b[6];
#undef U16
}

void bme280_compensate(const bme280_calib_t *c, int32_t adc_t, int32_t adc_p, int32_t adc_h,
                       bme280_reading_t *out)
{
    /* Section 4.2.3, BME280_compensate_T_int32: 0.01 °C. */
    int32_t var1 = ((((adc_t >> 3) - ((int32_t)c->t1 << 1))) * ((int32_t)c->t2)) >> 11;
    int32_t var2 = (((((adc_t >> 4) - ((int32_t)c->t1)) * ((adc_t >> 4) - ((int32_t)c->t1))) >>
                     12) *
                    ((int32_t)c->t3)) >>
                   14;
    int32_t t_fine = var1 + var2;
    out->temp_cdeg_c = (t_fine * 5 + 128) >> 8;

    /* BME280_compensate_P_int64: Pa in Q24.8. */
    int64_t v1 = (int64_t)t_fine - 128000;
    int64_t v2 = v1 * v1 * (int64_t)c->p6;
    v2 = v2 + ((v1 * (int64_t)c->p5) * 131072); /* << 17, written as a multiply: v1 < 0 */
    v2 = v2 + ((int64_t)c->p4 * 34359738368LL); /* << 35 */
    v1 = ((v1 * v1 * (int64_t)c->p3) >> 8) + ((v1 * (int64_t)c->p2) * 4096); /* << 12 */
    v1 = ((((int64_t)1) << 47) + v1) * ((int64_t)c->p1) >> 33;
    if (v1 == 0) {
        out->pressure_pa = 0; /* the datasheet's guard against division by zero */
    } else {
        int64_t p = 1048576 - adc_p;
        p = (((p * 2147483648LL) - v2) * 3125) / v1; /* p << 31 */
        v1 = (((int64_t)c->p9) * (p >> 13) * (p >> 13)) >> 25;
        v2 = (((int64_t)c->p8) * p) >> 19;
        p = ((p + v1 + v2) >> 8) + (((int64_t)c->p7) * 16); /* << 4 */
        out->pressure_pa = (uint32_t)((p + 128) >> 8);   /* Q24.8 to Pa, rounded */
    }

    /* bme280_compensate_H_int32: %RH in Q22.10. */
    int32_t v = t_fine - ((int32_t)76800);
    v = (((((adc_h << 14) - (((int32_t)c->h4) << 20) - (((int32_t)c->h5) * v)) +
           ((int32_t)16384)) >>
          15) *
         (((((((v * ((int32_t)c->h6)) >> 10) * (((v * ((int32_t)c->h3)) >> 11) + ((int32_t)32768))) >>
             10) +
            ((int32_t)2097152)) *
               ((int32_t)c->h2) +
           8192) >>
          14));
    v = (v - (((((v >> 15) * (v >> 15)) >> 7) * ((int32_t)c->h1)) >> 4));
    v = (v < 0 ? 0 : v);
    v = (v > 419430400 ? 419430400 : v);
    uint32_t h_q10 = (uint32_t)(v >> 12);
    out->rh_mpct = (int32_t)(((uint64_t)h_q10 * 1000 + 512) >> 10);
}

int bme280_init(bme280_t *dev)
{
    uint8_t id;
    int rc = rd(dev, BME280_REG_ID, &id, 1);
    if (rc != BME280_OK) {
        return rc;
    }
    if (id != BME280_CHIP_ID) {
        return BME280_E_ID; /* a BMP280 answers 0x58: no humidity, not supported here */
    }
    if ((rc = wr(dev, BME280_REG_RESET, BME280_RESET_WORD)) != BME280_OK) {
        return rc;
    }
    dev->bus->delay_us(dev->bus->ctx, BME280_STARTUP_US);
    for (int tries = 0;; tries++) { /* im_update: the trimming values are being copied */
        uint8_t st;
        if ((rc = rd(dev, BME280_REG_STATUS, &st, 1)) != BME280_OK) {
            return rc;
        }
        if (!(st & BME280_STATUS_IM_UPDATE)) {
            break;
        }
        if (tries >= 10) {
            return BME280_E_BUSY;
        }
        dev->bus->delay_us(dev->bus->ctx, 1000);
    }
    uint8_t a[26], b[7];
    if ((rc = rd(dev, BME280_REG_CALIB00, a, sizeof(a))) != BME280_OK ||
        (rc = rd(dev, BME280_REG_CALIB26, b, sizeof(b))) != BME280_OK) {
        return rc;
    }
    bme280_parse_calib(a, b, &dev->calib);
    /* Settings are written in sleep mode (Section 5.4.6); ctrl_hum only takes effect at
     * the next ctrl_meas write (Section 5.4.3). */
    if ((rc = wr(dev, BME280_REG_CONFIG, CONFIG_NO_FILTER)) != BME280_OK ||
        (rc = wr(dev, BME280_REG_CTRL_HUM, CTRL_HUM_1X)) != BME280_OK ||
        (rc = wr(dev, BME280_REG_CTRL_MEAS, CTRL_MEAS_SLEEP)) != BME280_OK) {
        return rc;
    }
    return BME280_OK;
}

int bme280_start(bme280_t *dev)
{
    return wr(dev, BME280_REG_CTRL_MEAS, CTRL_MEAS_FORCED);
}

int bme280_fetch(bme280_t *dev, bme280_reading_t *out)
{
    uint8_t st;
    int rc = rd(dev, BME280_REG_STATUS, &st, 1);
    if (rc != BME280_OK) {
        return rc;
    }
    if (st & BME280_STATUS_MEASURING) {
        return BME280_E_BUSY;
    }
    uint8_t d[8]; /* one burst read keeps the values from one measurement (Section 4) */
    if ((rc = rd(dev, BME280_REG_DATA, d, sizeof(d))) != BME280_OK) {
        return rc;
    }
    int32_t adc_p = (int32_t)((uint32_t)d[0] << 12 | (uint32_t)d[1] << 4 | d[2] >> 4);
    int32_t adc_t = (int32_t)((uint32_t)d[3] << 12 | (uint32_t)d[4] << 4 | d[5] >> 4);
    int32_t adc_h = (int32_t)((uint32_t)d[6] << 8 | d[7]);
    bme280_compensate(&dev->calib, adc_t, adc_p, adc_h, out);
    return BME280_OK;
}

int bme280_measure(bme280_t *dev, bme280_reading_t *out)
{
    int rc = bme280_start(dev);
    if (rc != BME280_OK) {
        return rc;
    }
    dev->bus->delay_us(dev->bus->ctx, BME280_WAIT_US);
    return bme280_fetch(dev, out);
}
