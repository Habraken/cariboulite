/* Exercise the real direction switch and mixer command without hardware. */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "cariboulite_internal.h"

static double mixer_command;
static unsigned mixer_tunes;
static double mixer_quantization = 1.0;

void at86rf215_set_clock_output(at86rf215_st *modem, at86rf215_drive_current_en drive,
                                at86rf215_clock_out_freq_en clock) {}
int rffc507x_setup_reference_freq(rffc507x_st *mixer, double hz) { return 0; }
void rffc507x_calibrate(rffc507x_st *mixer) {}
void rffc507x_relock(rffc507x_st *mixer) {}
void rffc507x_readback_status(rffc507x_st *mixer, rffc507x_device_id_st *id,
                             rffc507x_device_status_st *status) { status->fields.pll_lock = 1; }
void rffc507x_print_stat(rffc507x_device_status_st *status) {}
void rffc507x_output_lo(rffc507x_st *mixer, int state) {}
double rffc507x_set_frequency(rffc507x_st *mixer, double hz)
{
    mixer_tunes++;
    mixer_command = hz;
    return hz + mixer_quantization;
}
double at86rf215_setup_channel_exact(at86rf215_st *modem, at86rf215_rf_channel_en channel,
                                     uint64_t hz) { return hz; }
void at86rf215_radio_set_state(at86rf215_st *modem, at86rf215_rf_channel_en channel,
                              at86rf215_radio_state_cmd_en cmd) {}
void at86rf215_radio_get_pll_ctrl(at86rf215_st *modem, at86rf215_rf_channel_en channel,
                                 at86rf215_radio_pll_ctrl_st *pll) { pll->pll_locked = 1; }
void at86rf215_radio_get_tx_iq_calibration(at86rf215_st *modem, at86rf215_rf_channel_en channel,
                                          int *i, int *q) { *i = *q = 0; }
void at86rf215_setup_iq_if(at86rf215_st *modem, at86rf215_iq_interface_config_st *cfg) {}
void at86rf215_radio_setup_interrupt_mask(at86rf215_st *modem, at86rf215_rf_channel_en channel,
                                         at86rf215_radio_irq_st *mask) {}
void at86rf215_radio_setup_tx_ctrl(at86rf215_st *modem, at86rf215_rf_channel_en channel,
                                  at86rf215_radio_tx_ctrl_st *cfg) {}
void at86rf215_radio_set_tx_dac_input_iq(at86rf215_st *modem, at86rf215_rf_channel_en channel,
                                        int enable_i, int i, int enable_q, int q) {}
int caribou_fpga_set_io_ctrl_mode(caribou_fpga_st *fpga, uint8_t debug,
                                  caribou_fpga_io_ctrl_rfm_en mode) { return 0; }
int caribou_fpga_set_smi_channel(caribou_fpga_st *fpga, caribou_fpga_smi_channel_en channel) { return 0; }
int caribou_fpga_set_smi_ctrl_data_direction(caribou_fpga_st *fpga, uint8_t direction) { return 0; }
void caribou_smi_invert_iq(caribou_smi_st *smi, bool invert) {}
int caribou_smi_set_driver_streaming_state(caribou_smi_st *smi, smi_stream_state_en state) { return 0; }
int caribou_fpga_set_pa_enable(caribou_fpga_st *fpga, bool enabled) { return 0; }
int caribou_fpga_get_pa_enable(caribou_fpga_st *fpga, bool *enabled) { *enabled = false; return 0; }
at86rf215_radio_state_cmd_en at86rf215_radio_get_state(at86rf215_st *modem,
                                      at86rf215_rf_channel_en channel)
{ return at86rf215_radio_state_cmd_trx_off; }

int main(void)
{
    sys_st system = {0};
    system.board_info.numeric_product_id = system_type_cariboulite_full;
    system.frequency_calibrations.rx = (frequency_calibration_st) {
        .valid = true, .min_hz = 160700000, .max_hz = 1124900000,
        .offset_hz = -278.4004468204509, .error_ppm = -1.018542574236873,
    };
    system.frequency_calibrations.tx = (frequency_calibration_st) {
        .valid = true, .min_hz = 30100000, .max_hz = 1900000000,
        .offset_hz = 0, .error_ppm = -1.1005241645771606,
    };
    cariboulite_radio_state_st radio = {
        .sys = &system, .type = cariboulite_channel_hif,
        .channel_direction = cariboulite_channel_dir_rx,
        .smi_channel_id = caribou_smi_channel_2400, .tx_control_with_iq_if = true,
    };
    const double target = 430100000;
    double actual = target;
    assert(cariboulite_radio_set_frequency(&radio, true, &actual) == 0);
    const double rx_command = mixer_command;
    assert(fabs(rx_command - (2495000000.0 + target + 716.48)) < 0.01);
    assert(radio.rx_frequency_calibration_applied && !radio.tx_frequency_calibration_applied);
    assert(radio.requested_rf_frequency == target && fabs(actual - target - 1) < 0.01);

    /* An inactive transition must retain the old tune until TX activates. */
    assert(cariboulite_radio_activate_channel(&radio, cariboulite_channel_dir_tx, false) == 0);
    assert(mixer_tunes == 1);
    assert(cariboulite_radio_activate_channel(&radio, cariboulite_channel_dir_tx, true) == 0);
    assert(mixer_tunes == 2);
    assert(fabs(mixer_command - (2495000000.0 + target + 473.34)) < 0.01);
    assert(!radio.rx_frequency_calibration_applied && radio.tx_frequency_calibration_applied);
    assert(radio.requested_rf_frequency == target && fabs(radio.actual_rf_frequency - target - 1) < 0.01);
    assert(cariboulite_radio_activate_channel(&radio, cariboulite_channel_dir_tx, true) == 0);
    assert(mixer_tunes == 2);

    assert(cariboulite_radio_activate_channel(&radio, cariboulite_channel_dir_rx, true) == 0);
    assert(mixer_tunes == 3 && mixer_command == rx_command);
    assert(radio.rx_frequency_calibration_applied && !radio.tx_frequency_calibration_applied);

    assert(cariboulite_radio_activate_channel(&radio, cariboulite_channel_dir_tx, false) == 0);
    actual = 1920000000;
    assert(cariboulite_radio_set_frequency(&radio, true, &actual) == 0);
    assert(!radio.rx_frequency_calibration_applied && !radio.tx_frequency_calibration_applied);
    assert(actual == 1920000001);
    unsigned previous_tunes = mixer_tunes;
    actual = 2400000000;
    assert(cariboulite_radio_set_frequency(&radio, true, &actual) == 0);
    assert(mixer_tunes == previous_tunes && actual == 2400000000);
    assert(!radio.rx_frequency_calibration_applied && !radio.tx_frequency_calibration_applied);
    puts("PASS RX↔TX mixer retune, bounds, and bypass");
    return 0;
}
