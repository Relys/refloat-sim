# refloat-sim: Refloat on a virtual VESC

[Refloat](https://github.com/lukash/refloat), the balance package for self-balancing boards on
the VESC, compiled **unmodified** against a simulated VESC, so a simulator can run the real
firmware. This is the firmware half of the Rewheel simulator (https://rewheel.app): the game
(physics, rider, levels) is separate and talks to this only through `fw.h`.

An independent project: not part of, or endorsed by, the Refloat or VESC projects.

## What's in it

| Path | What it is |
|---|---|
| `fw.h` | The interface: the register block that crosses between the board and the VESC (IMU, footpads, a remote's receiver, motor telemetry and config, Refloat's motor commands) and the calls (boot, advance the clock, an IMU sample, a motor step, Refloat's config and live data) |
| `src/fake_vesc_if.c` | The ~75 `VESC_IF` functions Refloat uses |
| `src/sched.c` | A deterministic scheduler for Refloat's threads on a simulated clock (`ucontext` natively, Emscripten fibers in the browser) |
| `src/fw_imu.c` | The firmware's IMU path: bldc's `imu_read_callback`, its gravity seeding and **bldc's own AHRS** (`ahrs.c`) |
| `src/motor_model.c` | The motor controller and the motor it drives: a dq steady-state FOC model with bldc's limits (`update_override_limits`), field weakening (`foc_run_fw`), telemetry filters and command semantics, the battery and the heat |
| `src/fw_api.c` | The calls of `fw.h`, and `refloat.wasm`'s exports |
| `port/` | Refloat's LED driver captured (`led_driver_sim.c`), its config by name (`refloat_tune.c`), its live data (`refloat_rtdata.c`), a shadow of its balance filter (`refloat_probe.c`) |
| `include/`, `bldc_shim/` | Host headers and the two small shims the upstream code needs |
| `refloat/` | Refloat itself: a submodule, https://github.com/lukash/refloat at `v1.3.1`, unmodified |
| `third_party/bldc/` | The six files of the VESC firmware the IMU path compiles (its README: the commit) |
| `tools/gen_conf.py` | Stands in for `vesc_tool --xmlConfToCode`: Refloat's config code from its `settings.xml` |
| `client/` | The game's side of the interface: `fw_client.c` (the calls in the browser) and `fw_link.js` (an Emscripten JS library that connects the two modules) |

## Build

```bash
git submodule update --init   # Refloat (refloat/), at the tested commit
make web                   # web/refloat.mjs + refloat.wasm (Emscripten 7.0.1 on the PATH)
make lib                   # build/libfirmware.a, for a native game to link
```

A game can also build it as part of its own build: set `FW` (this folder), `REFLOAT`, `BLDC`,
`OBJ` and `GEN`, then `include firmware.mk`, and link `$(FW_OBJS)`.

In the browser the firmware is its own WebAssembly module. The page loads it beside the game's
and connects them (`client/fw_link.js` copies the register block across with every call):

```js
const [F, M] = await Promise.all([createRefloat(), createGame()]);
M.fwLink = { fw: F, hw: M._hw_regs(), regs: F._fw_regs(), n: F._fw_regs_size(),
             in: F._fw_io_in(), out: F._fw_io_out() };
```

## Upstream deviations (all at build time)

1. `led_driver.c` (STM32 TIM/DMA) is replaced by `port/led_driver_sim.c`, which captures the LED
   colours by strip.
2. `data_recorder.c` is compiled from a copy where `((uint8_t *) VESC_IF + 2036)` becomes
   `sim_data_buffer_info()`. The build fails if upstream changes that line.
3. bldc's `biquad_*` symbols get a `bldc_` prefix (they collide with Refloat's).
4. `tools/gen_conf.py` stands in for `vesc_tool --xmlConfToCode`; its config signature matches
   vesc_tool's.

## License

GPL-3.0-or-later (`LICENSE`), like Refloat and the VESC firmware it builds on:

| Component | License | Source |
|---|---|---|
| Refloat 1.3.1 (`refloat/`) | GPL-3.0-or-later | https://github.com/lukash/refloat |
| VESC firmware (bldc): `third_party/bldc/`, and what `src/motor_model.c` ports | GPL-3.0-or-later | https://github.com/vedderb/bldc |
| This repository's own code | GPL-3.0-or-later | here |

The interface files, `fw.h`, `client/fw_client.c` and `client/fw_link.js`, are also available
under the MIT license (`LICENSE-MIT`), so a program of any license can talk to the firmware.

Copyright (C) 2026 Syler Clayton.
