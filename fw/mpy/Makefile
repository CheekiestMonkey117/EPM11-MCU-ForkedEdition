# EPM11 FPGA bus (busv2) - MicroPython native module
#
# Builds fpga.mpy: the `fpga` module, loaded on top of a stock RP2350
# MicroPython firmware (no firmware rebuild needed).
#
# The bus driver itself (fpga.c / fpga.h) is shared with the firmware build
# in ../fpga. include/ holds small stand-ins for the Pico SDK headers it
# uses, as native modules cannot link against the SDK.
#
# Build:   make                  -> fpga.mpy
#          make MOD=fpga_dev     -> fpga_dev.mpy (same code, a name that does
#                                   not clash with a firmware that has `fpga`
#                                   built in)

# Location of top-level MicroPython directory
MPY_DIR = ../../../micropython

# Name of module, this is what `import fpga` will find
MOD ?= fpga

BUILD = build-$(MOD)

# Source files (.c or .py). fpga.c is found in ../fpga (vpath below)
SRC = fpga.c modfpga_nat.c

# Architecture to build for. The RP2350 (Cortex-M33 with FPU) runs
# armv7emsp native code.
ARCH = armv7emsp

vpath %.c ../fpga

# FPGA_STATE= : native modules cannot hold static data, so fpga.c's driver
# state is built as plain globals here.
CFLAGS += -Iinclude -I../fpga -DFPGA_STATE=

# Include to get the rules for compiling and linking the module
include $(MPY_DIR)/py/dynruntime.mk
