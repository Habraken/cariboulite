#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include "cw_session.h"
#include "alsa_sink.h"
#include <assert.h>
#include <errno.h>
#include <fcntl.h>
#include <linux/input.h>
#include <stdarg.h>
#include <stdatomic.h>
#include <stdio.h>
#include <string.h>
#include <sys/ioctl.h>
#include <time.h>
#include <unistd.h>

static int input_pipe[2];
static atomic_bool block_once, fatal_output;
static atomic_uint_fast64_t again_until;
static unsigned closed;

static uint64_t now_ns(void)
{
    struct timespec t;clock_gettime(CLOCK_MONOTONIC,&t);
    return (uint64_t)t.tv_sec*1000000000+t.tv_nsec;
}
static audio_sink_result_t slow_write(audio_sink_t* sink,const int16_t* pcm,size_t n)
{
    (void)sink;(void)pcm;
    if(atomic_exchange(&block_once,false)){
        usleep(250000); /* A blocking device must not stop the CW clock. */
        atomic_store(&again_until,now_ns()+250000000);
    }
    if(atomic_load(&fatal_output))return (audio_sink_result_t){0,AUDIO_SINK_ERROR,-EIO};
    if(now_ns()<atomic_load(&again_until))return (audio_sink_result_t){0,AUDIO_SINK_AGAIN,0};
    return (audio_sink_result_t){n>80?80:n,AUDIO_SINK_OK,0}; /* partial writes */
}
static void destroy_output(audio_sink_t* sink){(void)sink;++closed;}
static bool output_stats(audio_sink_t* sink,audio_sink_stats_t* stats)
{
    (void)sink;*stats=(audio_sink_stats_t){.underruns=3,.recovery_successes=3};return true;
}
static const audio_sink_ops_t output_ops={.write=slow_write,.destroy=destroy_output,.get_stats=output_stats};
audio_sink_t* alsa_sink_open_low_latency(const char* device)
{
    assert(!strcmp(device,"slow-device"));
    static audio_sink_t sink={48000,&output_ops};return &sink;
}
int __wrap_open(const char* path,int flags,...)
{
    assert(!strcmp(path,"fake-key")&&(flags&O_NONBLOCK));return dup(input_pipe[0]);
}
int __wrap_ioctl(int fd,unsigned long request,...)
{
    (void)fd;
    if(request==EVIOCGRAB)return 0;
    assert(_IOC_NR(request)==_IOC_NR(EVIOCGKEY(1)));
    va_list ap;va_start(ap,request);void* keys=va_arg(ap,void*);va_end(ap);
    memset(keys,0,_IOC_SIZE(request));return 0;
}
static void contact(bool down)
{
    struct input_event events[2]={{.type=EV_KEY,.code=KEY_LEFTBRACE,.value=down},
                                 {.type=EV_SYN,.code=SYN_REPORT}};
    assert(write(input_pipe[1],events,sizeof(events))==(ssize_t)sizeof(events));
}
static cw_status_t status(cw_session_t* s)
{cw_status_t out;cw_session_status(s,&out);return out;}

int main(void)
{
    assert(!pipe2(input_pipe,O_NONBLOCK|O_CLOEXEC));
    atomic_store(&block_once,true);
    cw_session_t* s=cw_session_create("fake-key","slow-device",false);assert(s);
    assert(!cw_session_configure(s,CW_IAMBIC,12,false,false,250,5));
    assert(!cw_session_enable(s,true));contact(true);
    uint64_t deadline=now_ns()+1000000000;
    while(!status(s).requested&&now_ns()<deadline)usleep(1000);
    assert(status(s).requested);
    float envelope[480];bool previous=false;unsigned run=0,marks=0,gaps=0;
    uint64_t start=now_ns();
    for(unsigned frame=0;frame<100;++frame){
        assert(!cw_session_render(s,envelope,480));
        for(unsigned i=0;i<480;++i){
            bool mark=envelope[i]>.5f;
            if(mark!=previous){
                if(previous){assert(run>=4799&&run<=4801);++marks;}
                else if(marks){assert(run>=4799&&run<=4801);++gaps;}
                run=0;previous=mark;
            }
            ++run;
        }
    }
    double seconds=(now_ns()-start)/1e9;
    assert(seconds>.8&&seconds<1.5);
    assert(marks>=4&&gaps>=4);
    cw_status_t snapshot=status(s);
    assert(snapshot.enabled&&!snapshot.error&&snapshot.playback_dropped_frames>0);
    assert(snapshot.playback_underruns==3&&snapshot.playback_recoveries==3);
    contact(false);
    for(unsigned frame=0;status(s).requested;++frame){
        assert(frame<100);assert(!cw_session_render(s,envelope,480));
    }
    /* Irrecoverable playback failure retains the existing disarm policy. */
    atomic_store(&fatal_output,true);deadline=now_ns()+1000000000;
    while(!status(s).error&&now_ns()<deadline)usleep(1000);
    snapshot=status(s);assert(snapshot.error==-EIO&&!snapshot.enabled&&!snapshot.requested);
    cw_session_destroy(s);assert(closed==1);close(input_pipe[0]);close(input_pipe[1]);
    puts("PASS CW: 250 ms blocked playback plus 250 ms retries preserve 100 ms RF marks/gaps; bounded sidetone drops, partial writes and fatal-error disarm");
    return 0;
}
