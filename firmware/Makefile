# Builds the robot's firmware logic, sim_api.c and the learned policy
# (policy/, our own code) into one shared library,
# build/libmazefw.dylib on macOS or .so on Linux, for mazesim/firmware.py.
# Settings can be changed without touching the code: make DEFS=-DSM_APPROACH_CM=55u
#
# The logic is built from build/src: a copy of vendor/ with patches/*.patch
# applied in order, so vendor/ stays an exact copy of the course repository.

CC      ?= cc
CFLAGS  ?= -O2 -std=c99 -Wall -Wextra -fPIC
EXT     := $(if $(filter Darwin,$(shell uname -s)),dylib,so)
LIB     := build/libmazefw.$(EXT)
VENDOR  := $(wildcard vendor/*/*.c vendor/*/*.h)
PATCHES := $(sort $(wildcard patches/*.patch))
STAMP   := build/src/.patched
SRC     := sim_api.c policy/policy.c $(patsubst vendor/%,build/src/%,$(filter %.c,$(VENDOR)))
INC     := -Ipolicy -Ibuild/src/protocol -Ibuild/src/styrmodul -Ibuild/src/sensormodul
DEFFILE := build/defs.txt   # the DEFS of the last build: other DEFS, or none, rebuild

$(LIB): $(STAMP) $(DEFFILE) sim_api.c $(wildcard policy/*.c policy/*.h) Makefile
	$(CC) $(CFLAGS) $(DEFS) $(INC) -shared -o $@ $(SRC)

$(STAMP): $(VENDOR) $(PATCHES) $(wildcard patches) Makefile   # the folder: a removed patch rebuilds too
	@rm -rf build/src && mkdir -p build/src
	@cp -R vendor/. build/src/
	@for p in $(PATCHES); do patch -s -p1 -d build/src < $$p || exit 1; done
	@touch $@

$(DEFFILE): FORCE
	@mkdir -p build
	@echo '$(DEFS)' | cmp -s - $@ || echo '$(DEFS)' > $@

clean:
	rm -rf build

FORCE:

.PHONY: clean FORCE
