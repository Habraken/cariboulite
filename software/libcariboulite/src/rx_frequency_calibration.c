#include "rx_frequency_calibration.h"
#include <glob.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <unistd.h>

static uint64_t le(const uint8_t *p, unsigned n)
{
    uint64_t v = 0;
    for (unsigned i = 0; i < n; ++i) v |= (uint64_t)p[i] << (8*i);
    return v;
}
static double real(const uint8_t *p)
{
    uint64_t bits = le(p, 8);
    double d;
    memcpy(&d, &bits, 8);
    return d;
}
/* Bit check remains valid under the library's -ffast-math flags. */
static bool finite_double(double d)
{
    uint64_t bits;
    memcpy(&bits, &d, 8);
    return (bits & UINT64_C(0x7ff0000000000000)) != UINT64_C(0x7ff0000000000000);
}
static uint16_t crc(const uint8_t *p, size_t n)
{
    uint16_t v = 0;
    while (n--) {
        v ^= *p++;
        for (int i = 0; i < 8; ++i) v = (v >> 1) ^ ((v & 1) ? 0xa001 : 0);
    }
    return v;
}
static int hex(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}
static bool identity(const char *s, uint8_t *id)
{
    if (!s || strlen(s) != 36) return false;
    unsigned j = 0;
    for (unsigned i = 0; i < 36;) {
        if (i == 8 || i == 13 || i == 18 || i == 23) {
            if (s[i++] != '-') return false;
        } else {
            int a = hex(s[i]), b = hex(s[i+1]);
            if (a < 0 || b < 0) return false;
            id[j++] = (uint8_t)(a*16+b);
            i += 2;
        }
    }
    return true;
}
static bool decode_record(const uint8_t *p, size_t n, unsigned direction,
                          const uint8_t *id, frequency_calibration_st *record)
{
    if (record->valid || n != 68 || p[8] != 1 || p[9] != 1 ||
        p[10] != direction || p[11] != 1 || memcmp(p+12, id, 16)) return false;

    /* Check serialized bits before interpreting doubles under -ffast-math. */
    const uint64_t exponent = UINT64_C(0x7ff0000000000000);
    if ((le(p+44, 8) & exponent) == exponent || (le(p+52, 8) & exponent) == exponent)
        return false;
    record->min_hz = le(p+28, 8);
    record->max_hz = le(p+36, 8);
    record->offset_hz = real(p+44);
    record->error_ppm = real(p+52);
    if (!record->min_hz || record->min_hz >= record->max_hz || record->max_hz >= 2385000000ULL ||
        record->offset_hz < -1e6 || record->offset_hz > 1e6 ||
        record->error_ppm < -1000 || record->error_ppm > 1000 ||
        le(p+60, 4) != 2495000000U || le(p+64, 4) != 32000000U) return false;
    record->valid = true;
    return true;
}
int frequency_calibrations_parse(const uint8_t *image, size_t size,
    const char *board_uuid, frequency_calibrations_st *out)
{
    uint8_t id[16];
    frequency_calibrations_st candidate = {0};
    unsigned vendors = 0;
    memset(out, 0, sizeof(*out));
    if (!identity(board_uuid, id) || size < 12 || memcmp(image, "R-Pi\1\0", 6)) return -1;
    size_t end = le(image+8, 4), pos = 12;
    unsigned count = le(image+6, 2);
    if (end < 12 || end > size) return -1;
    for (unsigned i = 0; i < count; ++i) {
        if (end-pos < 8) return -1;
        const uint8_t *a = image+pos, *p = a+8;
        size_t length = le(a+4, 4);
        if (le(a+2, 2) != i || length < 2 || length > end-pos-8) return -1;
        if (crc(a, 8+length-2) != le(a+8+length-2, 2)) return -1;
        size_t n = length-2;
        if (le(a, 2) == 1) {
            if (++vendors != 1 || n < 22 || n != (size_t)(22+p[20]+p[21])) return -1;
            for (unsigned k = 0; k < 16; ++k) if (p[k] != id[15-k]) return -1;
        }
        if (le(a, 2) == 4 && n >= 8) {
            if (!memcmp(p, "CLRXCAL\0", 8) && !decode_record(p, n, 1, id, &candidate.rx)) return -1;
            if (!memcmp(p, "CLTXCAL\0", 8) && !decode_record(p, n, 2, id, &candidate.tx)) return -1;
        }
        pos += 8+length;
    }
    if (pos != end || vendors != 1) return -1;
    *out = candidate;
    return candidate.rx.valid || candidate.tx.valid ? 1 : 0;
}
int frequency_calibrations_load(const char *board_uuid, frequency_calibrations_st *out)
{
    glob_t paths = {0};
    int result = 0;
    memset(out, 0, sizeof(*out));
    if (glob("/sys/bus/i2c/devices/*-0050/eeprom", 0, NULL, &paths)) { globfree(&paths); return 0; }
    uint8_t *image = malloc(2*131073);
    if (!image) { globfree(&paths); return -1; }
    for (size_t i = 0; i < paths.gl_pathc; ++i) {
        FILE *f = fopen(paths.gl_pathv[i], "rb");
        if (!f) continue;
        if (flock(fileno(f), LOCK_SH | LOCK_NB)) { fclose(f); continue; }
        size_t n = fread(image, 1, 131073, f);
        bool failed = ferror(f);
        if (fseek(f, 0, SEEK_SET)) failed = true;
        size_t second = fread(image+131073, 1, 131073, f);
        failed = failed || ferror(f) || second != n || memcmp(image, image+131073, n);
        fclose(f);
        frequency_calibrations_st candidate;
        if (!failed && n <= 131072 && frequency_calibrations_parse(image, n, board_uuid, &candidate) == 1) {
            if (result == 1) { result = -1; memset(out, 0, sizeof(*out)); break; }
            *out = candidate;
            result = 1;
        }
    }
    free(image); globfree(&paths);
    return result;
}
bool frequency_calibration_command(const frequency_calibration_st *cal,
    double target, uint32_t if_hz, uint32_t ref_hz, double *command)
{
    *command = target;
    if (!cal->valid || !finite_double(target) ||
        target < cal->min_hz || target > cal->max_hz ||
        if_hz != 2495000000U || ref_hz != 32000000U) return false;
    double corrected = (target-cal->offset_hz)/(1+cal->error_ppm*1e-6);
    if (corrected < 30000000 || corrected >= 2385000000.0) return false;
    *command = corrected;
    return true;
}
double frequency_calibration_actual(const frequency_calibration_st *cal, double nominal)
{
    return cal->offset_hz + nominal*(1+cal->error_ppm*1e-6);
}
