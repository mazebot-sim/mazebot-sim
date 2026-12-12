# Builds the robot's firmware logic and sim_api.c into one shared library,
# build/libmazefw.dylib on macOS or .so on Linux, for mazesim/firmware.py.
# Settings can be changed without touching the code: make DEFS=-DSM_APPROACH_CM=55u

CC     ?= cc
CFLAGS ?= -O2 -std=c99 -Wall -Wextra -fPIC
EXT    := $(if $(filter Darwin,$(shell uname -s)),dylib,so)
LIB    := build/libmazefw.$(EXT)
SRC    := sim_api.c $(wildcard vendor/styrmodul/*.c vendor/sensormodul/*.c vendor/protocol/*.c)
HDR    := $(wildcard vendor/*/*.h)
INC    := -Ivendor/protocol -Ivendor/styrmodul -Ivendor/sensormodul

$(LIB): $(SRC) $(HDR) Makefile
	@mkdir -p build
	$(CC) $(CFLAGS) $(DEFS) $(INC) -shared -o $@ $(SRC)

clean:
	rm -rf build

.PHONY: clean
