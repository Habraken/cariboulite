#define _GNU_SOURCE
#include <dlfcn.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include "cariboulite_internal.h"

/* Scoped experiment: mode is read at the start of each TX activation.
 * The normal executable, library and FPGA image remain untouched. */
static int (*activate_next)(cariboulite_radio_state_st *,cariboulite_channel_dir_en,bool);
static int (*stream_next)(caribou_smi_st *,smi_stream_state_en);
static int (*direction_next)(caribou_fpga_st *,uint8_t);
static int (*fifo_next)(caribou_fpga_st *,caribou_fpga_smi_fifo_status_st *);
static __thread cariboulite_radio_state_st *tx_radio;
static __thread char mode[32];
static caribou_fpga_st *active_fpga;
static int diag_enabled;

__attribute__((constructor)) static void init_probe(void)
{
    activate_next=dlsym(RTLD_NEXT,"cariboulite_radio_activate_channel");
    stream_next=dlsym(RTLD_NEXT,"caribou_smi_set_driver_streaming_state");
    direction_next=dlsym(RTLD_NEXT,"caribou_fpga_set_smi_ctrl_data_direction");
    fifo_next=dlsym(RTLD_NEXT,"caribou_fpga_get_smi_ctrl_fifo_status");
    if(!activate_next||!stream_next||!direction_next||!fifo_next) _exit(125);
    diag_enabled=getenv("TX_FPGA_DIAG")!=NULL;
}
static int read_diag(caribou_fpga_st *dev,unsigned reg)
{
    uint8_t tx[2]={0x40|reg,0},rx[2]={0};
    if(io_utils_spi_transmit(dev->io_spi,dev->io_spi_handle,tx,rx,2,io_utils_spi_read_write)<0) return -1;
    return rx[1];
}
static void diagnostic(const char *event,caribou_fpga_st *dev)
{
    if(!diag_enabled || !dev || !dev->initialized) return;
    if(read_diag(dev,4)!=0xd8) {fprintf(stderr,"[fpga_diag] signature mismatch\n");return;}
    for(int repeat=0;repeat<2;++repeat) {
        struct timespec now;clock_gettime(CLOCK_REALTIME,&now);
        int clock=read_diag(dev,5),flags=read_diag(dev,6);
        fprintf(stderr,"[fpga_diag] %ld.%09ld event=%s sample=%d clock=%02x flags=%02x\n",
                now.tv_sec,now.tv_nsec,event,repeat,clock,flags);
        if(!repeat) usleep(1300);
    }
}
static void snapshot(const char *event,caribou_fpga_st *dev)
{
    caribou_fpga_smi_fifo_status_st s={0};
    int rc=fifo_next(dev,&s);
    struct timespec now;clock_gettime(CLOCK_REALTIME,&now);
    fprintf(stderr,"[startup_order] %ld.%09ld mode=%s event=%s rc=%d full=%d dir=%d\n",
            now.tv_sec,now.tv_nsec,mode,event,rc,s.tx_fifo_full,s.smi_direction);
}
int cariboulite_radio_activate_channel(cariboulite_radio_state_st *r,cariboulite_channel_dir_en d,bool a)
{
    active_fpga=&r->sys->fpga;
    if(a && d==cariboulite_channel_dir_tx && !r->cw_output) {
        strcpy(mode,"baseline");
        FILE *f=fopen("/home/pi/src/cariboulite/build/tx-start-investigation-20261128/order-mode","r");
        if(f) { if(fscanf(f,"%31s",mode)!=1) strcpy(mode,"baseline");fclose(f); }
        tx_radio=r;
    }
    int result=activate_next(r,d,a);
    if(tx_radio) {snapshot("activation-return",&r->sys->fpga);diagnostic("activation-return",&r->sys->fpga);}
    tx_radio=NULL;
    return result;
}
int caribou_smi_set_driver_streaming_state(caribou_smi_st *dev,smi_stream_state_en state)
{
    if(state==smi_stream_idle) diagnostic("before-idle",active_fpga);
    if(tx_radio && state==smi_stream_tx_channel) {
        if(!strcmp(mode,"early")) {
            int rc=direction_next(&tx_radio->sys->fpga,0);
            if(rc) return rc;
        }
        snapshot("before-stream",&tx_radio->sys->fpga);
    }
    int rc=stream_next(dev,state);
    if(tx_radio && state==smi_stream_tx_channel) snapshot("after-stream",&tx_radio->sys->fpga);
    return rc;
}
int caribou_fpga_set_smi_ctrl_data_direction(caribou_fpga_st *dev,uint8_t dir)
{
    if(tx_radio && !dir) {
        if(!strcmp(mode,"delay20")) usleep(20000);
        snapshot("before-direction",dev);
    }
    int rc=direction_next(dev,dir);
    if(tx_radio && !dir) snapshot("after-direction",dev);
    return rc;
}
