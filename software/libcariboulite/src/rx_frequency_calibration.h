#ifndef RX_FREQUENCY_CALIBRATION_H
#define RX_FREQUENCY_CALIBRATION_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef struct {
    bool valid;
    uint64_t min_hz, max_hz;
    double offset_hz, error_ppm;
} frequency_calibration_st;

typedef struct {
    frequency_calibration_st rx;
    frequency_calibration_st tx;
} frequency_calibrations_st;

/* 1: valid record, 0: absent, -1: invalid image/record. Output is cleared. */
int frequency_calibrations_parse(const uint8_t *image, size_t size,
    const char *board_uuid, frequency_calibrations_st *out);
/* Read only already-bound sysfs EEPROMs; never probes or writes hardware. */
int frequency_calibrations_load(const char *board_uuid, frequency_calibrations_st *out);
bool frequency_calibration_command(const frequency_calibration_st *cal,
    double target, uint32_t if_hz, uint32_t ref_hz, double *command);
double frequency_calibration_actual(const frequency_calibration_st *cal, double nominal);
#endif
