# The firmware on its own: Refloat, unmodified, on the virtual VESC (fw.h).
#
#   git submodule update --init   Refloat (refloat/), at the commit this is tested with
#   make web                   web/refloat.mjs + refloat.wasm (Emscripten on the PATH), for a page
#                              to load next to its game (client/fw_link.js connects them)
#   make lib                   build/libfirmware.a, for a native game to link (client: fw.h)
#
# A game builds it in its own build by including firmware.mk (see there).

FW := .
include firmware.mk

lib: build/libfirmware.a
build/libfirmware.a: $(FW_OBJS)
	@mkdir -p $(dir $@)
	rm -f $@ && ar rcs $@ $^

web:
	@$(MAKE) --no-print-directory CC=emcc OBJ=build/wobj WEB_BUILD=1 web/refloat.mjs

clean:
	rm -rf build web

-include $(shell find $(OBJ) -name '*.d' 2>/dev/null)

.PHONY: lib web clean
