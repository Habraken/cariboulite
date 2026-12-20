# Independent radio applications sharing the instrumented workers with test_app.
ROOT := $(abspath $(dir $(lastword $(MAKEFILE_LIST)))/../../../..)
SRC := $(ROOT)/software/libcariboulite/src
HERE := $(ROOT)/software/libcariboulite/tools/radio_backend
FPGA_REGS_HEADER := $(SRC)/caribou_fpga/caribou_fpga_regs.h
CARRIER_SQUELCH_HEADER := $(SRC)/carrier_squelch.h
OUT ?= $(ROOT)/build/radio-backend
LIBDIR ?= $(ROOT)/build
CC ?= cc
CPPFLAGS += -D_GNU_SOURCE -D_POSIX_C_SOURCE=200809L -I$(SRC) -I$(HERE)
CFLAGS := -std=c11 -O3 -g -Wall -Wextra -Wno-unused-parameter -Wno-missing-braces
DSPFLAGS := -ffast-math -fno-math-errno -funroll-loops
BASE_NAMES := radio_profile rx_pipeline pipeline_transport pipeline_runtime nbfm_demod nbfm_demod_dsp demod_worker wbfm_demod am_demod noise_squelch carrier_squelch alsa_sink tx_pipeline tx_audio_buffer mod_worker nbfm_mod alsa_source tone_source cw_keyer cw_session
OWN_NAMES := main status_publisher command_protocol control_server
# A new object name avoids stale dependencies on the former backend-local source.
OBJECTS := $(addprefix $(OUT)/,$(addsuffix .o,$(BASE_NAMES) $(OWN_NAMES))) $(OUT)/modem_snapshot_shared.o

.PHONY: all clean test
all: $(OUT)/cariboulite_radio_backend $(OUT)/cariboulite_radio_controller $(OUT)/cariboulite_radio_monitor

$(OUT):
	mkdir -p "$@"

$(OUT)/cariboulite_radio_backend: $(OBJECTS) $(LIBDIR)/libcariboulite.so
	$(CC) $(OBJECTS) -L$(LIBDIR) -Wl,-rpath,$(LIBDIR) -lcariboulite -lasound -lpthread -lm -o "$@.tmp"
	mv "$@.tmp" "$@"

$(OUT)/cariboulite_radio_controller: $(HERE)/radio_controller.c $(HERE)/headset_ptt.c $(HERE)/headset_ptt.h $(HERE)/command_protocol.c $(HERE)/command_protocol.h $(FPGA_REGS_HEADER) $(CARRIER_SQUELCH_HEADER) $(SRC)/audio_mod.h $(SRC)/tx_dynamics.h $(SRC)/ctcss.h $(SRC)/cdcss.h | $(OUT)
	$(CC) $(CPPFLAGS) $(CFLAGS) $(HERE)/radio_controller.c $(HERE)/headset_ptt.c $(HERE)/command_protocol.c -lm -o "$@.tmp"
	mv "$@.tmp" "$@"

# Python resolves the source symlink before importing the adjacent register decoder.
$(OUT)/cariboulite_radio_monitor: $(HERE)/../cariboulite_radio_monitor.py | $(OUT)
	ln -sf "$<" "$@.tmp"
	mv "$@.tmp" "$@"

$(addprefix $(OUT)/,$(addsuffix .o,$(OWN_NAMES))): $(OUT)/%.o: $(HERE)/%.c | $(OUT)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c "$<" -o "$@"

$(addprefix $(OUT)/,$(addsuffix .o,$(BASE_NAMES))): $(OUT)/%.o: $(SRC)/%.c | $(OUT)
	$(CC) $(CPPFLAGS) $(CFLAGS) $(DSPFLAGS) -MMD -MP -c "$<" -o "$@"

$(OUT)/modem_snapshot_shared.o: $(SRC)/modem_snapshot.c | $(OUT)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c "$<" -o "$@"

clean:
	rm -f $(OBJECTS) $(OBJECTS:.o=.d) "$(OUT)/cariboulite_radio_backend" "$(OUT)/cariboulite_radio_backend.tmp" "$(OUT)/demod_worker_backend.c" "$(OUT)/test_status_publisher" "$(OUT)/test_modem_snapshot"
	rm -f "$(OUT)/cariboulite_radio_controller" "$(OUT)/cariboulite_radio_controller.tmp" "$(OUT)/cariboulite_radio_monitor" "$(OUT)/cariboulite_radio_monitor.tmp" "$(OUT)/test_command_protocol" "$(OUT)/test_control_server" "$(OUT)/test_sinad"
	rm -f "$(OUT)/cariboulite_rx_backend" "$(OUT)/cariboulite_rx_backend.tmp" "$(OUT)/cariboulite_radio_control" "$(OUT)/cariboulite_radio_control.tmp"

$(OUT)/test_status_publisher: $(HERE)/status_publisher.c $(HERE)/status_publisher.h $(HERE)/test_status_publisher.c | $(OUT)
	$(CC) $(CPPFLAGS) $(CFLAGS) -Werror $(HERE)/status_publisher.c $(HERE)/test_status_publisher.c -o "$@"

$(OUT)/test_modem_snapshot: $(SRC)/modem_snapshot.c $(SRC)/modem_snapshot.h $(SRC)/radio_profile.c $(SRC)/radio_profile.h $(HERE)/test_modem_snapshot.c | $(OUT)
	$(CC) $(CPPFLAGS) $(CFLAGS) -Werror $(SRC)/modem_snapshot.c $(SRC)/radio_profile.c $(HERE)/test_modem_snapshot.c -lpthread -lm -o "$@"

$(OUT)/test_command_protocol: $(HERE)/command_protocol.c $(HERE)/command_protocol.h $(HERE)/test_command_protocol.c $(FPGA_REGS_HEADER) $(CARRIER_SQUELCH_HEADER) $(SRC)/audio_mod.h $(SRC)/tx_dynamics.h $(SRC)/ctcss.h $(SRC)/cdcss.h | $(OUT)
	$(CC) $(CPPFLAGS) $(CFLAGS) -Werror $(HERE)/command_protocol.c $(HERE)/test_command_protocol.c -lm -o "$@"

$(OUT)/test_control_server: $(HERE)/control_server.c $(HERE)/control_server.h $(HERE)/command_protocol.c $(HERE)/status_publisher.c $(HERE)/test_control_server.c $(FPGA_REGS_HEADER) $(CARRIER_SQUELCH_HEADER) $(SRC)/audio_mod.h $(SRC)/tx_dynamics.h $(SRC)/ctcss.h $(SRC)/cdcss.h | $(OUT)
	$(CC) $(CPPFLAGS) $(CFLAGS) -Werror $(HERE)/control_server.c $(HERE)/command_protocol.c $(HERE)/status_publisher.c $(HERE)/test_control_server.c -lm -o "$@"

$(OUT)/test_sinad: $(SRC)/sinad.h $(ROOT)/software/libcariboulite/tests/test_sinad.c | $(OUT)
	$(CC) $(CPPFLAGS) $(CFLAGS) $(DSPFLAGS) -Werror $(ROOT)/software/libcariboulite/tests/test_sinad.c -lm -o "$@"

test: all $(OUT)/test_sinad $(OUT)/test_status_publisher $(OUT)/test_modem_snapshot $(OUT)/test_command_protocol $(OUT)/test_control_server
	"$(OUT)/test_sinad"
	"$(OUT)/test_status_publisher"
	"$(OUT)/test_modem_snapshot"
	"$(OUT)/test_command_protocol"
	"$(OUT)/test_control_server"
	python3 "$(ROOT)/software/libcariboulite/tests/test_smi_rx_stream.py"
	python3 "$(ROOT)/software/libcariboulite/tests/test_smi_raw_capture.py"
	python3 "$(ROOT)/software/libcariboulite/tests/test_smi_tx_wire.py"
	python3 "$(ROOT)/software/libcariboulite/tests/test_am_demod.py"
	python3 "$(ROOT)/software/libcariboulite/tests/test_ssb_demod.py"
	python3 "$(ROOT)/software/libcariboulite/tests/test_rx_audio_output.py"
	python3 "$(ROOT)/software/libcariboulite/tests/test_rx_rates.py"
	python3 "$(ROOT)/software/libcariboulite/tests/test_tx_rates.py"
	python3 "$(ROOT)/software/libcariboulite/tests/test_cdcss.py"
	python3 "$(ROOT)/software/libcariboulite/tests/test_cdcss_backend.py"
	python3 "$(ROOT)/software/libcariboulite/tests/test_ctcss.py"
	python3 "$(ROOT)/software/libcariboulite/tests/test_ctcss_sinad.py"
	python3 "$(ROOT)/software/libcariboulite/tests/test_ctcss_backend.py"
	python3 "$(ROOT)/software/libcariboulite/tests/test_tx_dynamics.py"
	python3 "$(ROOT)/software/libcariboulite/tests/test_tx_dynamics_backend.py"
	python3 "$(ROOT)/software/libcariboulite/tests/test_am_mod.py"
	python3 "$(ROOT)/software/libcariboulite/tests/test_ssb_mod.py"
	python3 "$(ROOT)/software/libcariboulite/tests/test_am_dac_shaping.py"
	python3 "$(ROOT)/software/libcariboulite/tests/test_radio_backend.py"
	python3 "$(ROOT)/software/libcariboulite/tests/test_rx_control_backend.py"
	python3 "$(ROOT)/software/libcariboulite/tests/test_radio_control.py"
	python3 "$(ROOT)/software/libcariboulite/tests/test_tx_control_backend.py"
	python3 "$(ROOT)/software/libcariboulite/tests/test_fpga_control_backend.py"

	python3 "$(ROOT)/software/libcariboulite/tests/test_cw.py"
	python3 "$(ROOT)/software/libcariboulite/tests/test_cw_session.py"
	python3 "$(ROOT)/software/libcariboulite/tests/test_cw_playback_stall.py"
	python3 "$(ROOT)/software/libcariboulite/tests/test_cw_backend.py"
	python3 "$(ROOT)/software/libcariboulite/tests/test_headset_ptt.py"
	python3 "$(ROOT)/software/libcariboulite/tests/test_headset_decoder.py"

-include $(OBJECTS:.o=.d)
