#define _GNU_SOURCE
#include <dlfcn.h>
#include <stdio.h>
#include <stdlib.h>
#include <time.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include "cariboulite_internal.h"
#include "at86rf215/at86rf215_regs.h"

/* Observe only when an active TX session is about to be stopped without
 * completing a DMA period. No startup SPI reads, sleeps or ordering changes. */
static int (*activate_next)(cariboulite_radio_state_st *,cariboulite_channel_dir_en,bool);
static int (*stream_next)(caribou_smi_st *,smi_stream_state_en);
static cariboulite_radio_state_st *active_radio;
__attribute__((constructor)) static void init_probe(void)
{
    activate_next=dlsym(RTLD_NEXT,"cariboulite_radio_activate_channel");
    stream_next=dlsym(RTLD_NEXT,"caribou_smi_set_driver_streaming_state");
    if(!activate_next||!stream_next) _exit(125);
}
static int reg_read(caribou_fpga_st *dev,unsigned opcode)
{
    uint8_t tx[2]={opcode,0},rx[2]={0};
    if(io_utils_spi_transmit(dev->io_spi,dev->io_spi_handle,tx,rx,2,io_utils_spi_read_write)<0) return -1;
    return rx[1];
}
int cariboulite_radio_activate_channel(cariboulite_radio_state_st *r,cariboulite_channel_dir_en d,bool a)
{
    active_radio=r;
    return activate_next(r,d,a);
}
int caribou_smi_set_driver_streaming_state(caribou_smi_st *dev,smi_stream_state_en state)
{
    if(state==smi_stream_idle && dev->state==smi_stream_tx_channel && active_radio) {
        struct smi_stream_tx_status status={0};
        if(!ioctl(dev->filedesc,SMI_STREAM_IOC_GET_TX_STATUS,&status) &&
           !status.completed_periods && status.accepted_bytes) {
            caribou_fpga_st *f=&active_radio->sys->fpga;
            at86rf215_st *m=&active_radio->sys->modem;
            struct timespec now;clock_gettime(CLOCK_REALTIME,&now);
            fprintf(stderr,"[startup_fault] %ld.%09ld accepted=%llu queued=%u flags=%u fifo=%02x signature=%02x debug=%02x gap=%02x modem_state=%02x iq0=%02x iq1=%02x\n",
                    now.tv_sec,now.tv_nsec,(unsigned long long)status.accepted_bytes,status.fifo_queued_bytes,status.flags,
                    reg_read(f,0x41),reg_read(f,0x44),reg_read(f,0x05),reg_read(f,0x06),
                    at86rf215_read_byte(m,active_radio->type==cariboulite_channel_s1g?REG_RF09_STATE:REG_RF24_STATE),
                    at86rf215_read_byte(m,REG_RF_IQIFC0),at86rf215_read_byte(m,REG_RF_IQIFC1));
            for(int sample=0;sample<6;++sample) {
                clock_gettime(CLOCK_REALTIME,&now);
                int clock=reg_read(f,0x45),flags=reg_read(f,0x46);
                fprintf(stderr,"[startup_fault] %ld.%09ld sample=%d clock=%02x flags=%02x\n",now.tv_sec,now.tv_nsec,sample,clock,flags);
                usleep(1300);
            }
        }
    }
    return stream_next(dev,state);
}
