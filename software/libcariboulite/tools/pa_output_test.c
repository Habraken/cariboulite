/* Pulse the external PA request for an oscilloscope check. No TX is started. */
#include <errno.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include "cariboulite.h"
#include "cariboulite_internal.h"

static volatile sig_atomic_t stopped;

static void stop_requested(void *context, int number, siginfo_t *info)
{
    (void)context; (void)number; (void)info;
    stopped = 1;
}

static void pause_ms(unsigned ms)
{
    struct timespec delay = {.tv_sec = ms / 1000, .tv_nsec = (ms % 1000) * 1000000L};
    while (!stopped && nanosleep(&delay, &delay) < 0 && errno == EINTR) {}
}

int main(int argc, char **argv)
{
    if (argc != 2 || strcmp(argv[1], "--pulse")) {
        fprintf(stderr, "Usage: %s --pulse\n"
                "Pulses PMOD output 0 (FPGA B24): 1 second high, 1 second low, 10 cycles.\n"
                "Loads the embedded firmware; no radio TX is started. Ctrl-C clears the output.\n",
                argv[0]);
        return argc == 2 && !strcmp(argv[1], "--help") ? 0 : 1;
    }
    if (cariboulite_init(true, cariboulite_log_level_info) < 0) return 1;
    cariboulite_register_signal_handler(stop_requested, NULL);
    cariboulite_radio_state_st *radio = cariboulite_get_radio(cariboulite_channel_hif);
    caribou_fpga_st *fpga = &radio->sys->fpga;
    int result = 0;
    if (fpga->versions.io_ctrl_mod_ver < 2) {
        fprintf(stderr, "Firmware does not provide the PA output (IO_CTRL v2 required).\n");
        result = 1;
    } else {
        for (unsigned cycle = 0; cycle < 10 && !stopped; ++cycle) {
            if (caribou_fpga_set_pa_enable(fpga, true) < 0) { result = 1; break; }
            printf("PA request high (%u/10)\n", cycle + 1); fflush(stdout);
            pause_ms(1000);
            if (caribou_fpga_set_pa_enable(fpga, false) < 0) { result = 1; break; }
            printf("PA request low\n"); fflush(stdout);
            pause_ms(1000);
        }
        if (caribou_fpga_set_pa_enable(fpga, false) < 0) result = 1;
    }
    cariboulite_close();
    return result;
}
