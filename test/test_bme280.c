/*
 * test_bme280.c — the BME280 driver (src/bme280.c) against a fake chip.
 * https://github.com/BatteryJuice4/bme280-driver — MIT licence.
 *
 * The fake follows BST-BME280-DS001 rev 1.24: a register file with auto-incrementing
 * reads (Section 6.2.2), chip id 0x60, soft reset with the trimming copy (im_update),
 * forced mode that measures for a while ("measuring" set), then stores the data and goes
 * back to sleep (Section 3.3.3).
 *
 * Temperature and pressure are checked against Bosch's published worked example (the
 * BMP280 datasheet's compensation example, the same integer formulas: adc_T = 519888 ->
 * 25.08 °C, adc_P = 415148 -> 100653.27 Pa). Humidity is checked against the datasheet's
 * floating-point formula (Section 8.1).
 */
#include <string.h>

#include "bme280.h"
#include "test.h"

static uint8_t g_reg[256];
static uint64_t g_now_us, g_busy_until_us, g_copy_until_us;
static bool g_present = true;
static uint8_t g_id = 0x60;
static int32_t g_adc_t = 519888, g_adc_p = 415148, g_adc_h = 30000;
static int g_forced;

/* Trimming values: Bosch's example for T and P; typical-looking ones for H. */
static const bme280_calib_t CAL = {
    .t1 = 27504, .t2 = 26435, .t3 = -1000,
    .p1 = 36477, .p2 = -10685, .p3 = 3024, .p4 = 2855, .p5 = 140, .p6 = -7, .p7 = 15500,
    .p8 = -14600, .p9 = 6000,
    .h1 = 75, .h2 = 362, .h3 = 0, .h4 = 313, .h5 = 50, .h6 = 30,
};

static void put16(uint8_t *p, int v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
}

static void load_trimming(void)
{
    uint8_t *a = g_reg + 0x88;
    put16(a + 0, CAL.t1);
    put16(a + 2, CAL.t2);
    put16(a + 4, CAL.t3);
    put16(a + 6, CAL.p1);
    put16(a + 8, CAL.p2);
    put16(a + 10, CAL.p3);
    put16(a + 12, CAL.p4);
    put16(a + 14, CAL.p5);
    put16(a + 16, CAL.p6);
    put16(a + 18, CAL.p7);
    put16(a + 20, CAL.p8);
    put16(a + 22, CAL.p9);
    g_reg[0xA1] = CAL.h1;
    put16(g_reg + 0xE1, CAL.h2);
    g_reg[0xE3] = CAL.h3;
    g_reg[0xE4] = (uint8_t)(CAL.h4 >> 4);
    g_reg[0xE5] = (uint8_t)((CAL.h4 & 0x0F) | (CAL.h5 & 0x0F) << 4);
    g_reg[0xE6] = (uint8_t)(CAL.h5 >> 4);
    g_reg[0xE7] = (uint8_t)CAL.h6;
}

static void tick(void)
{
    g_reg[0xF3] = 0;
    if (g_now_us < g_copy_until_us) {
        g_reg[0xF3] |= 0x01;
    }
    if (g_now_us < g_busy_until_us) {
        g_reg[0xF3] |= 0x08;
    } else if ((g_reg[0xF4] & 3) == 1 || (g_reg[0xF4] & 3) == 2) {
        /* the forced measurement is done: data stored, back to sleep */
        g_reg[0xF7] = (uint8_t)(g_adc_p >> 12);
        g_reg[0xF8] = (uint8_t)(g_adc_p >> 4);
        g_reg[0xF9] = (uint8_t)(g_adc_p << 4);
        g_reg[0xFA] = (uint8_t)(g_adc_t >> 12);
        g_reg[0xFB] = (uint8_t)(g_adc_t >> 4);
        g_reg[0xFC] = (uint8_t)(g_adc_t << 4);
        g_reg[0xFD] = (uint8_t)(g_adc_h >> 8);
        g_reg[0xFE] = (uint8_t)g_adc_h;
        g_reg[0xF4] &= (uint8_t)~3;
    }
}

static int xfer(void *ctx, uint8_t addr, const uint8_t *tx, size_t ntx, uint8_t *rx, size_t nrx)
{
    (void)ctx;
    if (!g_present || addr != BME280_ADDR_LOW || ntx < 1) {
        return -1;
    }
    tick();
    uint8_t reg = tx[0];
    if (ntx == 2) { /* a register write */
        CHECK_EQ(nrx, 0);
        if (reg == 0xE0 && tx[1] == 0xB6) {
            memset(g_reg + 0xF2, 0, 4);
            g_copy_until_us = g_now_us + 2500;
        } else if (reg == 0xF4) {
            CHECK_EQ(g_reg[0xF4] & 3, 0); /* only from sleep */
            g_reg[0xF4] = tx[1];
            if ((tx[1] & 3) == 1) {
                CHECK_EQ(g_reg[0xF2] & 7, 1); /* humidity on, 1x */
                g_forced++;
                g_busy_until_us = g_now_us + 8000;
            }
        } else if (reg == 0xF2 || reg == 0xF5) {
            CHECK_EQ(g_reg[0xF4] & 3, 0); /* settings change in sleep mode */
            g_reg[reg] = tx[1];
        } else {
            CHECK(false); /* writes nowhere else */
        }
        tick();
        return 0;
    }
    CHECK_EQ(ntx, 1);
    for (size_t i = 0; i < nrx; i++) {
        rx[i] = reg + i == 0xD0 ? g_id : g_reg[(uint8_t)(reg + i)];
    }
    return 0;
}

static void delay_us(void *ctx, unsigned us)
{
    (void)ctx;
    g_now_us += us;
}

static const bme280_bus_t bus = {NULL, xfer, delay_us};

/* The datasheet's floating-point humidity (Section 8.1), as an independent check. */
static double humidity_double(const bme280_calib_t *c, int32_t adc_t, int32_t adc_h)
{
    double v1 = (adc_t / 16384.0 - c->t1 / 1024.0) * c->t2;
    double v2 = (adc_t / 131072.0 - c->t1 / 8192.0) * (adc_t / 131072.0 - c->t1 / 8192.0) * c->t3;
    double t_fine = (double)(int32_t)(v1 + v2);
    double h = t_fine - 76800.0;
    h = (adc_h - (c->h4 * 64.0 + c->h5 / 16384.0 * h)) *
        (c->h2 / 65536.0 * (1.0 + c->h6 / 67108864.0 * h * (1.0 + c->h3 / 67108864.0 * h)));
    h = h * (1.0 - c->h1 * h / 524288.0);
    return h > 100.0 ? 100.0 : h < 0.0 ? 0.0 : h;
}

int main(void)
{
    load_trimming();
    bme280_t dev = {.bus = &bus, .addr = BME280_ADDR_LOW};

    /* Init: id, reset, waits for the trimming copy, reads it back as written. */
    CHECK_EQ(bme280_init(&dev), BME280_OK);
    CHECK(g_now_us >= 2500);
    CHECK(memcmp(&dev.calib, &CAL, sizeof(CAL)) == 0);
    CHECK_EQ(g_reg[0xF2], 0x01);
    CHECK_EQ(g_reg[0xF4], 0x24); /* 1x, 1x, asleep */
    CHECK_EQ(g_reg[0xF5], 0x00);

    /* Signed 12-bit H4/H5, as Table 16 packs them. */
    uint8_t a[26] = {0}, b[7] = {0, 0, 0, 0xF8, 0x3A, 0xFC, 0};
    bme280_calib_t c;
    bme280_parse_calib(a, b, &c);
    CHECK_EQ(c.h4, -128 + 0xA);     /* 0xF8A = -118 */
    CHECK_EQ(c.h5, -64 + 3);        /* 0xFC3 = -61 */

    /* Bosch's worked example: 25.08 °C, 100653 Pa. */
    bme280_reading_t r;
    CHECK_EQ(bme280_measure(&dev, &r), BME280_OK);
    CHECK_EQ(g_forced, 1);
    CHECK_EQ(r.temp_cdeg_c, 2508);
    CHECK_EQ(r.pressure_pa, 100653);
    double h = humidity_double(&CAL, g_adc_t, g_adc_h);
    CHECK(r.rh_mpct > (int32_t)(h * 1000) - 20 && r.rh_mpct < (int32_t)(h * 1000) + 20);
    CHECK(r.rh_mpct > 0 && r.rh_mpct < 100000);

    /* Humidity over the range agrees with the float formula, and clips at 0 and 100. */
    for (int32_t adc_h = 0; adc_h <= 65535; adc_h += 1500) {
        bme280_compensate(&CAL, g_adc_t, g_adc_p, adc_h, &r);
        double hd = humidity_double(&CAL, g_adc_t, adc_h);
        CHECK(r.rh_mpct >= (int32_t)(hd * 1000) - 50 && r.rh_mpct <= (int32_t)(hd * 1000) + 50);
        CHECK(r.rh_mpct >= 0 && r.rh_mpct <= 100000);
    }

    /* Split: fetching while it measures is BUSY; afterwards the new values arrive. */
    g_adc_t = 530000;
    CHECK_EQ(bme280_start(&dev), BME280_OK);
    CHECK_EQ(bme280_fetch(&dev, &r), BME280_E_BUSY);
    g_now_us += BME280_WAIT_US;
    CHECK_EQ(bme280_fetch(&dev, &r), BME280_OK);
    CHECK(r.temp_cdeg_c > 2508);

    /* Not a BME280 (a BMP280 answers 0x58); nothing at all. */
    g_id = 0x58;
    CHECK_EQ(bme280_init(&dev), BME280_E_ID);
    g_id = 0x60;
    g_present = false;
    CHECK_EQ(bme280_init(&dev), BME280_E_BUS);
    CHECK_EQ(bme280_measure(&dev, &r), BME280_E_BUS);

    TEST_MAIN_END();
}
