/* Exercise the real shared PA/TX lifecycle with hardware calls mocked. */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <errno.h>
#include <time.h>
#include "cariboulite_internal.h"

static char events[512];
static unsigned count;
static bool pa, fail_assert, fail_release, fail_read, fail_stream, fail_direction, fail_pll, wrong_off;
static bool interrupt_sleep;
static void record(char event) { assert(count+1 < sizeof(events)); events[count++]=event; events[count]=0; }
int __wrap_nanosleep(const struct timespec *request, struct timespec *remaining)
{
    assert(request->tv_sec == 0 && request->tv_nsec == 25000000);
    record('D');
    if (interrupt_sleep) { interrupt_sleep=false; *remaining=*request; errno=EINTR; return -1; }
    return 0;
}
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
void rffc507x_output_lo(rffc507x_st *mixer, int state) { record(state ? 'L' : 'l'); }
double rffc507x_set_frequency(rffc507x_st *mixer, double hz)
{
    mixer_tunes++;
    mixer_command = hz;
    return hz + mixer_quantization;
}
double at86rf215_setup_channel_exact(at86rf215_st *modem, at86rf215_rf_channel_en channel,
                                     uint64_t hz) { return hz; }
void at86rf215_radio_set_state(at86rf215_st *modem, at86rf215_rf_channel_en channel,
                              at86rf215_radio_state_cmd_en cmd) { if(cmd==at86rf215_radio_state_cmd_trx_off) record('O'); if(cmd==at86rf215_radio_state_cmd_tx) record('T'); if(cmd==at86rf215_radio_state_cmd_rx) record('R'); }
void at86rf215_radio_get_pll_ctrl(at86rf215_st *modem, at86rf215_rf_channel_en channel,
                                 at86rf215_radio_pll_ctrl_st *pll) { pll->pll_locked = !fail_pll; }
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
int caribou_fpga_set_smi_ctrl_data_direction(caribou_fpga_st *fpga, uint8_t direction) { record(direction ? 'r' : 't'); return fail_direction && !direction ? -1 : 0; }
void caribou_smi_invert_iq(caribou_smi_st *smi, bool invert) {}
int caribou_smi_set_driver_streaming_state(caribou_smi_st *smi, smi_stream_state_en state) { record(state==smi_stream_idle ? 'I' : state==smi_stream_tx_channel ? 'S' : 'X'); return fail_stream && state==smi_stream_tx_channel ? -1 : 0; }
int caribou_fpga_set_pa_enable(caribou_fpga_st *fpga, bool enabled) {
    record(enabled ? 'A' : 'C');
    if (enabled && fail_assert) { pa=true; return -1; } /* write applied, verification failed */
    if (!enabled && fail_release) return -1;
    pa=enabled; return 0;
}
int caribou_fpga_get_pa_enable(caribou_fpga_st *fpga, bool *enabled) { *enabled = pa; return fail_read ? -1 : 0; }
at86rf215_radio_state_cmd_en at86rf215_radio_get_state(at86rf215_st *modem,
                                      at86rf215_rf_channel_en channel)
{ return wrong_off ? at86rf215_radio_state_cmd_tx : at86rf215_radio_state_cmd_trx_off; }

static void reset_test(cariboulite_radio_state_st *radio, sys_st *system)
{
    memset(system,0,sizeof(*system));
    system->fpga.versions.io_ctrl_mod_ver=2;
    *radio=(cariboulite_radio_state_st){.sys=system, .type=cariboulite_channel_hif,
        .smi_channel_id=caribou_smi_channel_2400, .tx_control_with_iq_if=true};
    pa=fail_assert=fail_release=fail_read=fail_stream=fail_direction=fail_pll=wrong_off=false;
    interrupt_sleep=false; count=0; events[0]=0;
}

int main(void)
{
    sys_st system;
    cariboulite_radio_state_st radio;
    reset_test(&radio,&system);
    assert(cariboulite_radio_activate_channel(&radio,cariboulite_channel_dir_tx,true)==0);
    assert(!strcmp(events,"OIADSt") && pa && radio.active);
    count=0; events[0]=0;
    assert(cariboulite_radio_activate_channel(&radio,cariboulite_channel_dir_tx,false)==0);
    assert(!strcmp(events,"OICD") && !pa && !radio.active);

    reset_test(&radio,&system); pa=true;
    assert(cariboulite_radio_activate_channel(&radio,cariboulite_channel_dir_rx,true)==0);
    assert(!strcmp(events,"OICDrRX") && !pa && radio.active);

    reset_test(&radio,&system); interrupt_sleep=true;
    assert(cariboulite_radio_activate_channel(&radio,cariboulite_channel_dir_tx,true)==0);
    assert(!strcmp(events,"OIADDSt")); /* EINTR cannot shorten the lead delay. */

    reset_test(&radio,&system); fail_assert=true;
    assert(cariboulite_radio_activate_channel(&radio,cariboulite_channel_dir_tx,true)==-1);
    assert(!strcmp(events,"OIAOICD") && !pa && !radio.active);
    reset_test(&radio,&system); fail_stream=true;
    assert(cariboulite_radio_activate_channel(&radio,cariboulite_channel_dir_tx,true)==-1);
    assert(!strcmp(events,"OIADSOICD") && !pa && !radio.active);
    reset_test(&radio,&system); fail_direction=true;
    assert(cariboulite_radio_activate_channel(&radio,cariboulite_channel_dir_tx,true)==-1);
    assert(!strcmp(events,"OIADStOICD") && !pa && !radio.active);

    reset_test(&radio,&system); pa=true; fail_release=true;
    assert(cariboulite_radio_activate_channel(&radio,cariboulite_channel_dir_rx,true)==-1);
    assert(!strcmp(events,"OICD") && pa && !radio.active);
    reset_test(&radio,&system); pa=true; wrong_off=true;
    assert(cariboulite_radio_activate_channel(&radio,cariboulite_channel_dir_rx,true)==-1);
    assert(!strcmp(events,"OICD") && !pa && !radio.active);
    reset_test(&radio,&system); pa=true; fail_read=true;
    assert(cariboulite_radio_activate_channel(&radio,cariboulite_channel_dir_rx,true)==-1);
    assert(!strcmp(events,"OICD") && !pa && !radio.active);

    reset_test(&radio,&system); fail_pll=true;
    assert(cariboulite_radio_activate_channel(&radio,cariboulite_channel_dir_tx,true)==-1);
    assert(!strchr(events,'A') && !pa && !radio.active);
    reset_test(&radio,&system); radio.tx_loopback_anabled=true;
    assert(cariboulite_radio_activate_channel(&radio,cariboulite_channel_dir_tx,true)==0);
    assert(!strcmp(events,"OISt") && !pa);
    reset_test(&radio,&system); system.fpga.versions.io_ctrl_mod_ver=1;
    assert(cariboulite_radio_activate_channel(&radio,cariboulite_channel_dir_tx,true)==0);
    assert(!strcmp(events,"OISt") && !pa);

    reset_test(&radio,&system); radio.cw_output=true;
    assert(cariboulite_radio_activate_channel(&radio,cariboulite_channel_dir_tx,true)==0);
    assert(!strcmp(events,"OIADT") && pa);
    reset_test(&radio,&system); radio.lo_output=true;
    system.board_info.numeric_product_id=system_type_cariboulite_full;
    assert(cariboulite_radio_activate_channel(&radio,cariboulite_channel_dir_tx,true)==0);
    assert(!strcmp(events,"OlIADL") && pa);
    count=0; events[0]=0;
    assert(cariboulite_radio_activate_channel(&radio,cariboulite_channel_dir_tx,false)==0);
    assert(!strcmp(events,"OlICD") && !pa);
    puts("PASS PA ordering, 25 ms delays, EINTR, RX handoff, CW/LO, legacy firmware and failed-start cleanup");
    return 0;
}
