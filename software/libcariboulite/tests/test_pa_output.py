#!/usr/bin/env python3
"""Exercise the PA API's SPI contract, capability check and failure handling."""
from pathlib import Path
import subprocess
import tempfile

source = (Path(__file__).resolve().parents[1] / 'src/caribou_fpga/caribou_fpga.c').read_text()


def function(name):
    start = source.index(name)
    start = source.rfind('\n', 0, start) + 1
    return source[start:source.index('\n}', start) + 2]


types = source[source.index('#pragma pack(1)'):source.index('#pragma pack()') + len('#pragma pack()')]
preamble = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#define ZF_LOGE(...) ((void)0)
#define CARIBOU_FPGA_CHECK_DEV(d,f) do { if (!(d) || !(d)->initialized) return -1; } while(0)
#define CARIBOU_FPGA_CHECK_PTR_NOT_NULL(p,f,n) do { if (!(p)) return -1; } while(0)
#define IOC_IO_CTRL_PMOD_VAL 4
#define io_utils_spi_read_write 0
typedef struct { void *io_spi; int io_spi_handle, initialized;
    struct { unsigned io_ctrl_mod_ver; } versions; } caribou_fpga_st;
static uint8_t regval;
static int calls, fail_call, ignore_write;
int caribou_fpga_get_pa_enable(caribou_fpga_st *, bool *);
static int io_utils_spi_transmit(void *dev,int handle,const uint8_t *tx,uint8_t *rx,size_t len,int dir) {
    (void)dev; (void)handle; (void)dir;
    assert(len == 2 && (tx[0] == 0x24 || tx[0] == 0xa4));
    if (++calls == fail_call) return -1;
    if (tx[0] == 0xa4 && !ignore_write) regval = tx[1];
    rx[1] = regval;
    return 0;
}
'''
main = r'''
int main(void) {
    caribou_fpga_st dev = {.initialized=1, .versions={.io_ctrl_mod_ver=2}};
    bool enabled=false;
    regval=0x0a;
    assert(caribou_fpga_set_pa_enable(&dev,true)==0 && regval==0x0b && calls==3);
    assert(caribou_fpga_get_pa_enable(&dev,&enabled)==0 && enabled);
    assert(caribou_fpga_set_pa_enable(&dev,false)==0 && regval==0x0a);
    for (int fail=1; fail<=3; ++fail) {
        regval=0x0a; calls=0; fail_call=fail;
        assert(caribou_fpga_set_pa_enable(&dev,true)==-1 && calls==fail);
    }
    calls=0; fail_call=0; ignore_write=1; regval=0x0a;
    assert(caribou_fpga_set_pa_enable(&dev,true)==-1 && calls==3);
    calls=0; enabled=true; fail_call=1;
    assert(caribou_fpga_get_pa_enable(&dev,&enabled)==-1 && enabled);
    fail_call=0; calls=0; dev.versions.io_ctrl_mod_ver=1;
    assert(caribou_fpga_set_pa_enable(&dev,true)==-1 && calls==0);
    assert(caribou_fpga_get_pa_enable(&dev,&enabled)==-1 && calls==0);
    dev.versions.io_ctrl_mod_ver=2;
    assert(caribou_fpga_get_pa_enable(&dev,NULL)==-1);
    assert(caribou_fpga_set_pa_enable(NULL,true)==-1);
    dev.initialized=0;
    assert(caribou_fpga_set_pa_enable(&dev,true)==-1 && calls==0);
    return 0;
}
'''
code = preamble + types + '\n' + '\n'.join(function(name) for name in (
    'static int caribou_fpga_spi_transfer (',
    'int caribou_fpga_set_io_ctrl_pmod_val (',
    'int caribou_fpga_get_io_ctrl_pmod_val (',
    'int caribou_fpga_set_pa_enable(',
    'int caribou_fpga_get_pa_enable(',
)) + main
with tempfile.TemporaryDirectory(prefix='pa-output-api-') as directory:
    work = Path(directory)
    (work / 'test.c').write_text(code)
    subprocess.run(['cc', '-std=c11', '-Wall', '-Wextra', str(work / 'test.c'),
                    '-o', str(work / 'test')], check=True)
    subprocess.run([str(work / 'test')], check=True)
print('PASS PA SPI read/modify/write/readback, capability checks and injected failures')
