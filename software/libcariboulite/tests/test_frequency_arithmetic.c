/* Register-level tuning regressions. Real driver code, mocked SPI, no hardware. */
#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "at86rf215/at86rf215.h"
#include "rffc507x/rffc507x.h"
#include "rffc507x/rffc507x_regs.h"

void rffc507x_calculate_freq_params(double, uint8_t, double, uint8_t,
                                  uint16_t*, uint16_t*, uint8_t*, double*);

static unsigned writes;
static uint8_t channel_bytes[5];
static uint16_t channel_address;
int io_utils_spi_transmit(io_utils_spi_st* dev, int handle,
                         const unsigned char* tx, unsigned char* rx,
                         size_t length, io_utils_spi_dir_en direction)
{
    (void)dev; (void)handle; (void)direction;
    assert(length == 3 || length == 7);
    if (rx) memset(rx, 0, length);
    if (length == 7) {
        channel_address = ((tx[0] & 0x3f) << 8) | tx[1];
        memcpy(channel_bytes, tx + 2, sizeof(channel_bytes));
    }
    ++writes;
    return 0;
}

static double modem_register_frequency(unsigned mode, unsigned divider)
{
    /* Datasheet fine-mode register equations, independent of driver return. */
    const double base[] = {0, 377000000., 754000000., 2366000000.};
    const double step[] = {0, 6500000./65536, 13000000./65536, 26000000./65536};
    return base[mode] + step[mode] * divider;
}

static void test_modem_precision(void)
{
    const struct { double hz; unsigned mode; at86rf215_rf_channel_en channel; } cases[] = {
        {389500000., 1, at86rf215_rf_channel_900mhz},
        {430100000., 1, at86rf215_rf_channel_900mhz},
        {510000000., 1, at86rf215_rf_channel_900mhz},
        {779000000., 2, at86rf215_rf_channel_900mhz},
        {915123456., 2, at86rf215_rf_channel_900mhz},
        {1020000000., 2, at86rf215_rf_channel_900mhz},
        {2400000000., 3, at86rf215_rf_channel_2400mhz},
        {2440123456., 3, at86rf215_rf_channel_2400mhz},
        {2483500000., 3, at86rf215_rf_channel_2400mhz},
        /* Existing fixed IFs: test arithmetic without endorsing their range. */
        {2385000000., 3, at86rf215_rf_channel_2400mhz},
        {2495000000., 3, at86rf215_rf_channel_2400mhz},
    };
    at86rf215_st dev = {0}; dev.initialized = 1;
    for (unsigned k = 0; k < sizeof(cases)/sizeof(*cases); ++k) {
        int c, cn;
        double returned = at86rf215_radio_get_frequency(cases[k].mode, 1, cases[k].hz, &c, &cn);
        unsigned divider = ((unsigned)c << 8) | (unsigned)cn;
        double expected = modem_register_frequency(cases[k].mode, divider);
        assert(fabs(returned - expected) < 1e-6);
        assert(returned <= cases[k].hz && cases[k].hz - returned < 397);
        double configured = at86rf215_setup_channel_exact(&dev, cases[k].channel, (uint64_t)cases[k].hz);
        assert(fabs(configured - expected) < 1e-6);
        assert(channel_address == (cases[k].channel == at86rf215_rf_channel_900mhz ? 0x104 : 0x204));
        assert(channel_bytes[0] == 1 && (channel_bytes[4] >> 6) == cases[k].mode);
        unsigned programmed = ((unsigned)channel_bytes[2] << 16) |
                              ((unsigned)channel_bytes[1] << 8) | channel_bytes[3];
        assert(programmed == divider);
        assert(fabs(at86rf215_check_freq(&dev, cases[k].channel, (uint64_t)cases[k].hz) - expected) < 1e-6);
        assert(at86rf215_setup_channel(&dev, cases[k].channel, (uint64_t)cases[k].hz) == (int64_t)expected);
    }
    int c, cn;
    assert(at86rf215_radio_get_frequency(at86rf215_radio_channel_mode_ieee, 1,
                                        2440123456., &c, &cn) == 2440100000.);
    unsigned before = writes;
    dev.initialized = 0;
    assert(at86rf215_setup_channel_exact(&dev, at86rf215_rf_channel_2400mhz, 2440000000) == -1);
    dev.initialized = 1;
    assert(at86rf215_setup_channel_exact(&dev, at86rf215_rf_channel_900mhz, 2440000000) == -1);
    assert(writes == before);
}

static void test_mixer_carries(void)
{
    const double refs[] = {26000000., 32000000.};
    const double fractions[] = {0, 0.25, 255.25, 255.75, 256.25,
                                65535.75, 16777215.25, 16777215.75};
    for (unsigned r = 0; r < 2; ++r)
    for (unsigned fb = 2; fb <= 4; fb += 2)
    for (unsigned div = 1; div <= 128; div *= 2)
    for (unsigned k = 0; k < sizeof(fractions)/sizeof(*fractions); ++k) {
        double ratio = 40 + fractions[k]/16777216.;
        double vco = ratio * fb * refs[r], returned;
        uint16_t n, ms; uint8_t ls;
        rffc507x_calculate_freq_params(refs[r], div, vco, fb, &n, &ms, &ls, &returned);
        uint64_t expected = 40ULL * 16777216 + (uint64_t)floor(fractions[k] + .5);
        assert((((uint64_t)n << 24) | ((uint64_t)ms << 8) | ls) == expected);
        double registers = refs[r] * fb / div * (n + ms/65536. + ls/16777216.);
        assert(fabs(registers - returned) < 1e-6);
        assert(fabs(returned - vco/div) <= refs[r]*fb/div/33554432. + 1e-6);
        /* Optional result must not alter any programmed divider field. */
        uint16_t n2, ms2; uint8_t ls2;
        rffc507x_calculate_freq_params(refs[r], div, vco, fb, &n2, &ms2, &ls2, NULL);
        assert(n == n2 && ms == ms2 && ls == ls2);
    }
}

static double mixer_register_frequency(rffc507x_st* dev)
{
    unsigned fb = get_RFFC507X_P2PRESC(dev) * 2;
    unsigned div = 1U << get_RFFC507X_P2LODIV(dev);
    return dev->ref_freq_hz * fb / div *
        (get_RFFC507X_P2N(dev) + get_RFFC507X_P2NMSB(dev)/65536. +
         get_RFFC507X_P2NLSB(dev)/16777216.);
}

static void test_conversion_chain(void)
{
    at86rf215_st modem = {0}; modem.initialized = 1;
    double actual_if = at86rf215_setup_channel_exact(&modem, at86rf215_rf_channel_2400mhz, 2495000000);
    assert(fabs(actual_if - 2494999847.412109375) < 1e-6);
    const double requests[] = {100e6,100.01e6,150e6,150.01e6,200e6,200.01e6,430.1e6};
    for (unsigned k = 0; k < sizeof(requests)/sizeof(*requests); ++k) {
        rffc507x_st mixer = {0}; mixer.ref_freq_hz = 32e6;
        double lo = rffc507x_set_frequency(&mixer, actual_if + requests[k]);
        double programmed = mixer_register_frequency(&mixer);
        assert(fabs(programmed - lo) < 1e-6);
        assert(fabs((programmed - actual_if) - requests[k]) <= 2.0);
    }
    actual_if = at86rf215_setup_channel_exact(&modem, at86rf215_rf_channel_2400mhz, 2385000000);
    const double high_requests[] = {2500e6, 3000e6, 5800e6};
    for (unsigned k = 0; k < sizeof(high_requests)/sizeof(*high_requests); ++k) {
        rffc507x_st mixer = {0}; mixer.ref_freq_hz = 32e6;
        double lo = rffc507x_set_frequency(&mixer, high_requests[k] - actual_if);
        double programmed = mixer_register_frequency(&mixer);
        assert(fabs(programmed - lo) < 1e-6);
        assert(fabs((programmed + actual_if) - high_requests[k]) <= 4.0);
    }
    /* Full field programming across a fractional/integer carry, not just helper. */
    rffc507x_st mixer = {0}; mixer.ref_freq_hz = 32e6;
    double lo = rffc507x_set_frequency(&mixer, (41 - .25/16777216.) * 64e6);
    assert(get_RFFC507X_P2N(&mixer) == 41);
    assert(get_RFFC507X_P2NMSB(&mixer) == 0 && get_RFFC507X_P2NLSB(&mixer) == 0);
    assert(fabs(mixer_register_frequency(&mixer) - lo) < 1e-6);
}

int main(void)
{
    test_modem_precision(); test_mixer_carries(); test_conversion_chain();
    puts("Frequency arithmetic: modem register precision, legacy ABI, mixer carries and conversion passed");
}
