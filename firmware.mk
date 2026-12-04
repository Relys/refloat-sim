# The firmware's build: Refloat, unmodified, on the virtual VESC it runs on (fw.h). Included by
# this folder's own Makefile and by a game's (the sim's Makefile).
#
# Set before including it (each has a default):
#   FW       this folder, as make sees it from where it runs
#   REFLOAT  Refloat (the refloat/ submodule), BLDC the VESC firmware files (third_party/bldc/)
#   OBJ      where objects go (build/obj natively, build/wobj for the browser), GEN the
#            generated config code
# It defines FW_OBJS (everything the firmware is), the flags, the rules, and for the browser
# (WEB_BUILD set, CC=emcc) the rule for $(FW_WEB_OUT)/refloat.mjs.

FW      ?= .
REFLOAT ?= $(FW)/refloat
BLDC    ?= $(FW)/third_party/bldc
OBJ     ?= build/obj
GEN     ?= build/gen
PYTHON  ?= python3
CC      ?= gcc

RSRC := $(REFLOAT)/src
VLIB := $(REFLOAT)/vesc_pkg_lib

# led_driver.c programs STM32 TIM/DMA registers directly -> replaced by port/led_driver_sim.c
HW_ONLY         := $(RSRC)/led_driver.c
# Files compiled from a patched copy (see the rule below); keep this list tiny.
PATCHED         := $(RSRC)/data_recorder.c
REFLOAT_SOURCES := $(filter-out $(HW_ONLY) $(PATCHED),$(wildcard $(RSRC)/*.c)) \
                   $(wildcard $(RSRC)/filters/*.c) $(wildcard $(RSRC)/lib/*.c) $(RSRC)/conf/buffer.c
GEN_SOURCES     := $(GEN)/conf/confparser.c $(GEN)/conf/confxml.c $(GEN)/conf/conftable.c \
                   $(GEN)/patched/data_recorder.c
PORT_SOURCES    := $(wildcard $(FW)/port/*.c)
FW_SRC_SOURCES  := $(wildcard $(FW)/src/*.c)

# bldc firmware code reused unmodified: the AHRS (Mahony/Madgwick) and biquad filters.
BLDC_SOURCES    := $(BLDC)/imu/ahrs.c $(BLDC)/util/digital_filter.c
BLDC_INC        := -include $(FW)/bldc_shim/bldc_rename.h -I$(FW)/bldc_shim -I$(BLDC)/imu -I$(BLDC)/util

# Refloat's src/ contains time.h, state.h etc., so it goes on the *quote* path only
# (-iquote) to avoid shadowing system headers like <time.h>.
# include/ comes before the vendor lib so our host st_types.h wins; fw.h (this folder) comes last.
COMMON_FLAGS  := -std=gnu99 -O2 -g -fPIC -DIS_VESC_LIB -fsingle-precision-constant \
                 -I$(FW)/include -I$(VLIB) -idirafter $(FW) -MMD -MP
REFLOAT_FLAGS := $(COMMON_FLAGS) -include sim_override.h -iquote $(RSRC) -I$(GEN) \
                 -iquote $(RSRC)/conf -Wall -Wno-unused-parameter -Wno-pointer-to-int-cast
FW_FLAGS      := $(COMMON_FLAGS) $(BLDC_INC) -Wall -Wextra -Wno-unused-parameter -Wno-missing-field-initializers
BLDC_FLAGS    := -std=gnu99 -O2 -g -fPIC -fsingle-precision-constant -MMD -MP $(BLDC_INC) -w

REFLOAT_OBJS := $(patsubst $(RSRC)/%.c,$(OBJ)/refloat/%.o,$(REFLOAT_SOURCES))
GEN_OBJS     := $(patsubst $(GEN)/%.c,$(OBJ)/gen/%.o,$(GEN_SOURCES))
PORT_OBJS    := $(patsubst $(FW)/port/%.c,$(OBJ)/fw/port/%.o,$(PORT_SOURCES))
FW_SRC_OBJS  := $(patsubst $(FW)/src/%.c,$(OBJ)/fw/src/%.o,$(FW_SRC_SOURCES))
BLDC_OBJS    := $(patsubst $(BLDC)/%.c,$(OBJ)/bldc/%.o,$(BLDC_SOURCES))
FW_OBJS      := $(REFLOAT_OBJS) $(GEN_OBJS) $(PORT_OBJS) $(FW_SRC_OBJS) $(BLDC_OBJS)
# (fw.h is found through -idirafter, which -MMD takes for a system header and leaves out of the .d
# files: without this, a change to the register block rebuilt only what was edited with it, and
# the two sides disagreed on its layout)
$(FW_OBJS): $(FW)/fw.h

# data_recorder.c: replace the 32-bit-only "VESC_IF + 2036" buffer lookup.
# Fails the build if upstream changes the expression, so the patch can't silently rot.
$(GEN)/patched/data_recorder.c: $(RSRC)/data_recorder.c
	@mkdir -p $(dir $@)
	grep -q '(uint8_t \*) VESC_IF + 2036' $< || (echo "data_recorder.c patch target changed upstream" && false)
	sed 's/((uint8_t \*) VESC_IF + 2036)/(sim_data_buffer_info())/' $< > $@

$(GEN)/conf/conf_general.h $(GEN)/conf/confparser.c $(GEN)/conf/confxml.c $(GEN)/conf/conftable.c &: $(FW)/tools/gen_conf.py $(RSRC)/conf/settings.xml \
        $(RSRC)/conf/conf_general.h.in $(REFLOAT)/version
	$(PYTHON) $(FW)/tools/gen_conf.py $(REFLOAT) $(GEN)

$(OBJ)/refloat/%.o: $(RSRC)/%.c $(GEN)/conf/conf_general.h
	@mkdir -p $(dir $@)
	$(CC) $(REFLOAT_FLAGS) -c $< -o $@

# leds.c on the lights' own clock; main.c's LED thread through the sim, so the lights can run on
# alone while the sim's held (include/sim_override.h, port/led_driver_sim.c)
$(OBJ)/refloat/leds.o: REFLOAT_FLAGS += -DSIM_LED_CLOCK
$(OBJ)/refloat/main.o: REFLOAT_FLAGS += -DSIM_LEDS_HOOK

$(OBJ)/gen/%.o: $(GEN)/%.c
	@mkdir -p $(dir $@)
	$(CC) $(REFLOAT_FLAGS) -c $< -o $@

$(OBJ)/fw/port/%.o: $(FW)/port/%.c $(GEN)/conf/conf_general.h
	@mkdir -p $(dir $@)
	$(CC) $(REFLOAT_FLAGS) -iquote $(FW)/src -c $< -o $@

$(OBJ)/fw/src/%.o: $(FW)/src/%.c
	@mkdir -p $(dir $@)
	$(CC) $(FW_FLAGS) -c $< -o $@

$(OBJ)/bldc/%.o: $(BLDC)/%.c
	@mkdir -p $(dir $@)
	$(CC) $(BLDC_FLAGS) -c $< -o $@

# ---------------------------------------------------------------- the browser: refloat.wasm
#
# Refloat's threads are Asyncify fibers (src/sched.c); fw_api.c is built with its exports, and the
# register block copied in and out by the page (client/fw_link.js).
FW_WEB_OUT      ?= web
FW_EXPORT_LIST  := _fw_dispatch _fw_motor_tick _fw_regs _fw_regs_size _fw_io_in _fw_io_out _fw_result _fw_out_len
fw_empty :=
fw_space := $(fw_empty) $(fw_empty)
fw_comma := ,
FW_LDFLAGS := -O2 -sMODULARIZE=1 -sEXPORT_ES6=1 -sENVIRONMENT=web,worker,node -sALLOW_MEMORY_GROWTH=1 \
              -sSTACK_SIZE=1048576 -lm -sASYNCIFY -sEXPORT_NAME=createRefloat \
              -sEXPORTED_FUNCTIONS=$(subst $(fw_space),$(fw_comma),$(strip $(FW_EXPORT_LIST))) -sEXPORTED_RUNTIME_METHODS=HEAPU8

ifdef WEB_BUILD
$(OBJ)/fw/src/fw_api.o: FW_FLAGS += -DFW_MODULE
endif

$(FW_WEB_OUT)/refloat.mjs: $(FW_OBJS) $(FW)/firmware.mk
	@mkdir -p $(FW_WEB_OUT)
	emcc $(filter %.o,$^) -o $@ $(FW_LDFLAGS)
