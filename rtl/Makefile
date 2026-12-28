IVERILOG ?= iverilog
VVP      ?= vvp
GTKWAVE  ?= gtkwave
VERILATOR ?= verilator
PYTHON   ?= python3

SRC_DIR   := src
TB_DIR    := tb
BUILD_DIR := build
RTL_SRCS  := $(SRC_DIR)/streaming_fifo.sv \
             $(SRC_DIR)/line_buffer_3x3.sv \
             $(SRC_DIR)/sobel_filter_3x3.sv \
             $(SRC_DIR)/edge_accel_top.sv

.PHONY: all compile sim sim-fifo sim-accel lint wave clean

all: compile

$(BUILD_DIR):
	mkdir -p $(BUILD_DIR)

compile: $(BUILD_DIR)
	$(IVERILOG) -g2012 -Wall -s edge_accel_top -o $(BUILD_DIR)/edge_accel_top.vvp $(RTL_SRCS)

sim-fifo: $(BUILD_DIR)
	$(IVERILOG) -g2012 -Wall -o $(BUILD_DIR)/tb_streaming_fifo.vvp \
		$(SRC_DIR)/streaming_fifo.sv $(TB_DIR)/tb_streaming_fifo.sv
	$(VVP) $(BUILD_DIR)/tb_streaming_fifo.vvp

sim-accel: $(BUILD_DIR)
	$(PYTHON) scripts/golden_sobel.py
	$(IVERILOG) -g2012 -Wall -o $(BUILD_DIR)/tb_edge_accel.vvp \
		$(RTL_SRCS) $(TB_DIR)/tb_edge_accel.sv
	$(VVP) $(BUILD_DIR)/tb_edge_accel.vvp

sim: sim-fifo sim-accel

lint:
	$(VERILATOR) --lint-only -Wall --assert -DUSE_SVA --top-module edge_accel_top $(RTL_SRCS)

wave:
	$(GTKWAVE) $(BUILD_DIR)/edge_accel.vcd waveforms/edge_accel.gtkw

clean:
	rm -rf $(BUILD_DIR)
