// SPDX-License-Identifier: MIT
// The one import sim.wasm (the game) has from refloat.wasm (the firmware): fw_call, linked in
// with emcc --js-library (Makefile). It copies the register block (fw.h) into refloat.wasm,
// with the call's argument, runs the call there (fw_api.c fw_dispatch), and copies the block
// back, with the result. Module.fwLink is set up by web/wasm_sim.js once both are loaded.
//
// The motor steps with every physics step (10,000 times a second), so the block's two views are
// made once and kept (made again only if either memory grows), and its step has an export of its
// own that hands its result straight back (it never switches fibers: fw_api.c fw_motor_tick).
addToLibrary({
  $fwViews: function () {
    const L = Module.fwLink, F = L.fw;
    if (!L.views || L.views.hw.buffer !== HEAPU8.buffer || L.views.fw.buffer !== F.HEAPU8.buffer) {
      L.views = { hw: HEAPU8.subarray(L.hw, L.hw + L.n), fw: F.HEAPU8.subarray(L.regs, L.regs + L.n) };
    }
    return L.views;
  },
  fw_call__deps: ["$fwViews"],
  fw_call__sig: "diddpipi",
  fw_call: function (op, a, b, inPtr, inLen, outPtr, outCap) {
    const L = Module.fwLink, F = L.fw;
    let V = fwViews();
    V.fw.set(V.hw);
    if (inLen > 0) F.HEAPU8.set(HEAPU8.subarray(inPtr, inPtr + inLen), L.in);
    F._fw_dispatch(op, a, b, inLen);
    V = fwViews();  // (the call may have grown the firmware's memory)
    V.hw.set(V.fw);
    if (outCap > 0) {
      const n = Math.min(F._fw_out_len(), outCap);
      if (n > 0) HEAPU8.set(F.HEAPU8.subarray(L.out, L.out + n), outPtr);
      // (a string's end: a result cut to fit, or one without its 0)
      if (outCap > n) HEAPU8[outPtr + n] = 0;
    }
    return F._fw_result();
  },
  fw_motor_tick__deps: ["$fwViews"],
  fw_motor_tick__sig: "fff",
  fw_motor_tick: function (omega, dt) {
    const F = Module.fwLink.fw;
    let V = fwViews();
    V.fw.set(V.hw);
    const torque = F._fw_motor_tick(omega, dt);
    V = fwViews();
    V.hw.set(V.fw);
    return torque;
  },
});
