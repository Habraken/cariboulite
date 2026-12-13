#!/usr/bin/env python3
"""Check UUID firmware selection and fail-closed LED1 verification without RF."""
import hashlib
import json
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[3]
SRC = ROOT / "software/libcariboulite/src"
PACKAGE = ROOT / "firmware/variants/board4-led1-off"

manifest = json.loads((PACKAGE / "manifest.json").read_text())
image = (PACKAGE / "cariboulite-board4-led1-off.bin").read_bytes()
header = (SRC / "cariboulite_fpga_firmware_board4.h").read_text()
array = header.split("cariboulite_firmware_board4[] = {", 1)[1].split("};", 1)[0]
assert bytes(int(value, 16) for value in re.findall(r"0x([0-9a-f]{2})", array)) == image
for name, digest in manifest["outputs"].items():
    path = SRC / name if name.endswith(".h") else PACKAGE / name
    assert hashlib.sha256(path.read_bytes()).hexdigest() == digest, name
for name, digest in manifest["source_sha256"].items():
    assert hashlib.sha256((ROOT / "firmware" / name).read_bytes()).hexdigest() == digest, name

source = (SRC / "cariboulite_setup.c").read_text()
start = source.index("int cariboulite_configure_fpga (")
function = source[start:source.index("\n}", start) + 2]
harness = r'''
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <string.h>
#include <strings.h>
#include "cariboulite_fpga_firmware_board4.h"
#define ZF_LOGE(...) ((void)0)
#define ZF_LOGI(...) ((void)0)
typedef enum { cariboulite_firmware_source_file, cariboulite_firmware_source_blob } cariboulite_firmware_source_en;
typedef struct {
    struct { char product_uuid[64]; } board_info;
    bool force_fpga_reprogramming;
    int fpga, smi;
} sys_st;
static unsigned char cariboulite_firmware[] = {1, 2, 3};
static int blob_calls, file_calls, read_calls, setup_calls;
static int program_result, read_result, read_led;
static bool expected_board4, expected_force;
static int caribou_fpga_program_to_fpga(int *dev, unsigned char *data, size_t size, bool force) {
    (void)dev;
    assert(force == expected_force);
    assert(data == (expected_board4 ? cariboulite_firmware_board4 : cariboulite_firmware));
    assert(size == (expected_board4 ? sizeof(cariboulite_firmware_board4) : sizeof(cariboulite_firmware)));
    ++blob_calls;
    return program_result;
}
static int caribou_fpga_program_to_fpga_from_file(int *dev, const char *path, bool force) {
    (void)dev; assert(!strcmp(path, "custom.bin")); assert(force == expected_force);
    ++file_calls; return program_result;
}
static int caribou_fpga_get_io_ctrl_dig(int *dev, int *a, int *led, int *b, int *c) {
    (void)dev; (void)a; (void)b; (void)c;
    ++read_calls; *led = read_led; return read_result;
}
static void caribou_smi_setup_ios(int *dev) { (void)dev; ++setup_calls; }
'''
main = r'''
int main(void) {
    sys_st sys = {0};
    const char *ordinary[] = {"", "f23c0015-fd1b-47b7-8314-f5c9e7de0ea7",
        "c2440a8d-3852-4c44-b96f-1b64a962e7dd"};
    for (size_t i = 0; i < sizeof(ordinary)/sizeof(ordinary[0]); ++i) {
        strcpy(sys.board_info.product_uuid, ordinary[i]);
        for (int force = 0; force < 2; ++force) {
            expected_force = sys.force_fpga_reprogramming = force;
            assert(cariboulite_configure_fpga(&sys, cariboulite_firmware_source_blob, NULL) == 0);
            assert(cariboulite_configure_fpga(&sys, cariboulite_firmware_source_file, "custom.bin") == 0);
        }
    }
    assert(blob_calls == 6 && file_calls == 6 && read_calls == 0);
    expected_board4 = expected_force = true;
    sys.force_fpga_reprogramming = false;
    const char *special[] = {CARIBOULITE_BOARD4_UUID, "C2440A8D-3852-4C44-B96F-1B64A962E7DC"};
    for (size_t i = 0; i < 2; ++i) {
        strcpy(sys.board_info.product_uuid, special[i]);
        assert(cariboulite_configure_fpga(&sys, cariboulite_firmware_source_blob, NULL) == 0);
    }
    assert(read_calls == 2);
    read_led = 1;
    assert(cariboulite_configure_fpga(&sys, cariboulite_firmware_source_blob, NULL) < 0);
    read_led = 0; read_result = -1;
    assert(cariboulite_configure_fpga(&sys, cariboulite_firmware_source_blob, NULL) < 0);
    int before = read_calls;
    program_result = -1;
    assert(cariboulite_configure_fpga(&sys, cariboulite_firmware_source_blob, NULL) < 0);
    assert(read_calls == before);
    before = file_calls;
    assert(cariboulite_configure_fpga(&sys, cariboulite_firmware_source_file, "custom.bin") < 0);
    assert(file_calls == before);
    assert(cariboulite_configure_fpga(&sys, (cariboulite_firmware_source_en)99, NULL) < 0);
    return 0;
}
'''
with tempfile.TemporaryDirectory(prefix="board4-firmware-") as temp:
    path = Path(temp)
    (path / "test.c").write_text(harness + function + main)
    subprocess.run(["cc", "-std=c99", "-Wall", "-Wextra", "-Werror", "-I", str(SRC),
                    str(path / "test.c"), "-o", str(path / "test")], check=True)
    subprocess.run([str(path / "test")], check=True)
print("PASS: packaged image integrity, UUID selection, forced loading and LED1 failure handling")
