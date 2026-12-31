// A simulated TinyFC behind a fake ST-Link, for testing app.js without hardware. Same memory layout and mailbox
// behaviour as the firmware (logger.h, mailbox.c). Every 7th READ reply gets a flipped byte (must be retried).
"use strict";
(function () {
  const Real = window.StLink;
  const FW = +(new URLSearchParams(location.search).get("fw") || 7);   // ?fw=6: no v7 fields, ?fw=5: no shadow logic, ?fw=4: no mounting
  const RAM = new Uint8Array(24 * 1024), FLASH = new Uint8Array(0x400000).fill(0xFF);
  const LOG = 0x20000100, MB = 0x20000400, UIDB = new Uint8Array(12);
  const dvR = new DataView(RAM.buffer);
  [0x007D0040, 0x53465006, 0x20353446].forEach((w, i) => new DataView(UIDB.buffer).setUint32(4 * i, w, true));
  const F = ["magic", "state", "fault", "slot", "flight", "batt_mv_boot", "vdda_mv_boot", "nonblank0", "nonblank1",
    "trig_source", "pages_written", "imu_samples", "baro_samples", "dropped_pages", "max_queue", "flash_errors",
    "imu_overruns", "max_amag_mg", "recordings", "loop_max_us", "acc_x", "acc_y", "acc_z", "gyro_x", "gyro_y", "gyro_z",
    "p_raw", "t_raw", "batt_mv_now", "live_count", "fw_version", "fw_crc", "fw_size", "uid0", "uid1", "uid2",
    "num_slots", "slot_size", "false_starts", "stop_reason", "reset_flags", "spi_timeouts", "adc_timeouts",
    "name0", "name1", "name2", "name3", "mount", "fl_state", "fl_agl_cm", "kf_h_cm", "kf_v_cms", "fl_axial_mg",
    "build_flags", "baro_bad", "imu_fifo_max"];
  const setLog = (f, v) => dvR.setInt32(LOG - 0x20000000 + 4 * F.indexOf(f), v, true);
  setLog("magic", 0x10C6E401); setLog("state", 5); setLog("batt_mv_boot", 4950); setLog("recordings", 0);
  setLog("fw_version", FW); setLog("num_slots", 1); setLog("slot_size", 0x3FF000); setLog("stop_reason", 1);   // LOG_SLOT
  setLog("acc_x", -985); setLog("acc_y", -60); setLog("acc_z", 12); setLog("p_raw", 98000 * 64); setLog("t_raw", 24.5 * 65536);
  setLog("gyro_x", 120); setLog("gyro_y", -40); setLog("gyro_z", 15); setLog("fw_crc", 0x1234ABCD | 0); setLog("fw_size", 8568);
  dvR.setUint32(MB - 0x20000000, 0x584F424D, true);
  window.FAKE = { RAM, FLASH, reads: 0, corrupt: 0, requests: 0, erased: false };
  window.FAKE_LOAD = fetch("/dev/sample.bin").then(r => r.ok ? r.arrayBuffer() : null).then(b => { if (b) FLASH.set(new Uint8Array(b), 0); });

  const mb = off => dvR.getUint32(MB - 0x20000000 + off, true);
  const setMb = (off, v) => dvR.setUint32(MB - 0x20000000 + off, v >>> 0, true);
  const crcT = new Uint32Array(256).map((_, n) => { let c = n; for (let k = 0; k < 8; k++) c = c & 1 ? 0xEDB88320 ^ (c >>> 1) : c >>> 1; return c >>> 0; });
  const crc32 = b => { let c = 0xFFFFFFFF; for (const x of b) c = crcT[(c ^ x) & 255] ^ (c >>> 8); return (c ^ 0xFFFFFFFF) >>> 0; };

  function serve() {                    // the firmware's mailbox handler, run when a new sequence number appears
    if (FAKE.stuck || FAKE.dead) return;                       // a stuck or unpowered board never answers
    if (FAKE.busyUntil && performance.now() < FAKE.busyUntil) { setTimeout(serve, 20); return; }   // the main loop is stalled
    if (mb(4) === mb(24)) return;
    const cmd = mb(8), a0 = mb(12), a1 = mb(16), key = mb(20), seq = mb(4);
    FAKE.requests++; (FAKE.log = FAKE.log || []).push([cmd, a0, a1]);
    let status = 0;
    const stt = dvR.getInt32(LOG - 0x20000000 + 4 * F.indexOf("state"), true);
    // main.c's rules: RECORD/FLUSH refuse all; PAD (ARMED): reads + trigger, BLANK refused; DONE: reads only
    if (FAKE.strict !== false && (stt === 2 || stt === 3 || stt === 0)) { if (stt === 0) { setTimeout(serve, 50); return; } setMb(28, 8); setMb(60, cmd); setMb(24, seq); return; }
    const allowErase = stt === 5, allowTrig = stt === 5 || stt === 1;
    if (FAKE.strict !== false && ((cmd === 3 && allowTrig && !allowErase) || ([4, 6, 7].includes(cmd) && !allowErase) || (cmd === 5 && !allowTrig))) {
      setMb(28, 8); setMb(60, cmd); setMb(24, seq); return; }
    setMb(32, a0); setMb(36, a1);
    if (cmd === 1) { setMb(44, 0xC84016); setMb(52, 0); }
    else if (cmd === 2) {
      const d = FLASH.slice(a0, a0 + a1);
      setMb(40, crc32(d));
      if (++FAKE.reads % 7 === 0) { d[100] ^= 0x40; FAKE.corrupt++; }   // garbled in transit
      RAM.set(d, MB - 0x20000000 + 64);
    } else if (cmd === 3) { let n = 0; for (let i = a0; i < a0 + a1; i++) if (FLASH[i] !== 0xFF) n++; setMb(44, n); }
    else if (cmd === 4) {
      if (key !== 0xE7A5E000) status = 3;
      else if (FAKE.eraseMs && !FAKE._erasing) { FAKE._erasing = true; FAKE.busyUntil = performance.now() + FAKE.eraseMs; FLASH.fill(0xFF, 0, 0x200000); setTimeout(serve, 20); return; }
      else { FAKE._erasing = false; FLASH.fill(0xFF); FAKE.erased = true; setMb(48, 4950); setMb(56, FAKE.eraseMs || 21000); }   // batt_mv, busy_ms
    } else if (cmd === 5) {
      // as main.c: the request is answered OK at once; the recording starts only if the first BLANK_CHECK bytes are
      // blank (128 KB from v7), and otherwise the board refuses silently (slot_nonblank[0] says why)
      let n = 0;                                   // stops at the first 64 bytes that aren't blank, like recorder.c
      for (let a = 0; a < (FW >= 7 ? 0x20000 : 4096) && !n; a += 64) for (let i = a; i < a + 64; i++) n += FLASH[i] !== 0xFF;
      setLog("nonblank0", n);
      if (FAKE.getLog("fault") === 3) n = 0, FAKE.refusedFault = true; else
      if (!n) { FAKE.triggered = true; FAKE.recStart = performance.now(); setLog("state", 2); setLog("trig_source", 3); setLog("stop_reason", 0); }
    }
    else if (cmd === 6) {
      if (key !== 0x4E414D45) status = 3;
      else { const n = RAM.slice(MB - 0x20000000 + 64, MB - 0x20000000 + 80); for (let i = 0; i < 4; i++) setLog("name" + i, new DataView(n.buffer).getInt32(4 * i, true)); }
    } else if (cmd === 7 && FW >= 5) {
      // SET_MOUNT, as boardname.c mount_valid: 0, or three set bytes naming x, y and z once each
      const ok = a0 === 0 || (a0 >>> 24 === 0 && [0, 1, 2].every(k => { const b = (a0 >>> 8 * k) & 255; return (b & 0x80) && (b & 0x7B) === (b & 3) && (b & 3) < 3; }) &&
        new Set([0, 1, 2].map(k => (a0 >>> 8 * k) & 3)).size === 3);
      if (key !== 0x4E414D45) status = 3; else if (!ok) status = 2; else setLog("mount", a0 | 0);
    } else status = 1;
    setMb(28, status); setMb(60, FW >= 7 ? cmd : 0); setMb(24, seq);
  }

  // a bench recording as the firmware does it: RECORDING for FAKE.recSeconds (120 s like the real one unless a test
  // shortens it), FINISHING for a second, then back to BENCH with a header page, data pages and an end page written
  function benchRecording() {
    if (!FAKE.recStart) return;
    const dur = FAKE.recSeconds || 120, el = (performance.now() - FAKE.recStart) / 1000;
    if (el < dur) { setLog("state", 2); setLog("pages_written", el * 59 | 0); setLog("imu_samples", el * 947 | 0); return; }
    if (el < dur + 1) { setLog("state", 3); return; }
    const n = dur * 59 | 0, dv = new DataView(FLASH.buffer), tTrig = 5000000;
    for (let k = 0; k < n; k++) { dv.setUint16(k * 256, 0x4654, true); FLASH[k * 256 + 2] = 1; FLASH[k * 256 + 3] = k === 0 ? 1 : k === n - 1 ? 3 : 2; dv.setUint16(k * 256 + 4, 2, true); dv.setUint16(k * 256 + 12, 0, true); }
    dv.setUint16(16 + 24, 4950, true); dv.setUint32(16 + 26, tTrig, true); FLASH[16 + 41] = 3;
    const e = (n - 1) * 256 + 16;
    dv.setUint32(e, n, true); dv.setUint32(e + 4, dur * 947, true); dv.setUint32(e + 12, 0, true); dv.setUint32(e + 28, tTrig + dur * 1e6, true); dv.setUint32(e + 32, 1130, true);
    setLog("state", 5); setLog("recordings", 1); setLog("stop_reason", 3); FAKE.recStart = null;
  }

  class Fake {
    constructor(dev) { this.device = dev; this.name = "fake ST-Link"; this.version = "fake ST-Link V2-1 J40"; this.swd = false; }
    async open() {}
    async targetVolts() { return 3.29; }
    async connect() { await new Promise(r => setTimeout(r, FAKE.slowMs || 1));
      if (FAKE.unplugged) throw new DOMException("The device was disconnected.", "NotFoundError");
      if (FAKE.wiresOff || FAKE.dead) throw new Error("no board answering over SWD (status 0x9)");
      this.swd = true; FAKE.connects = (FAKE.connects || 0) + 1; return 0x0BC11477; }
    async read(addr, len) {
      await new Promise(r => setTimeout(r, FAKE.slowMs || 1));
      if (FAKE.unplugged) throw new DOMException("Failed to execute 'transferOut' on 'USBDevice': The device was disconnected.", "NotFoundError");
      if (!this.swd) throw new Error("not connected");
      if (FAKE.wiresOff || FAKE.dead) { this.swd = false; throw new Error("SWD read at " + addr.toString(16) + " failed (status 0x14)"); }
      if (FAKE.onRead) FAKE.onRead(addr, len);
      if (addr >= 0x1FFF7550 && addr < 0x1FFF7560) return UIDB.slice(addr - 0x1FFF7550, addr - 0x1FFF7550 + len);
      if (addr >= 0x20000000) {
        benchRecording();
        // live counter changes every read, like the real board
        setLog("live_count", (performance.now() | 0)); setLog("batt_mv_now", 4950 + (Math.random() * 10 | 0));
        setLog("p_raw", (98000 + Math.random() * 2) * 64 | 0);
        // the rocket rocks 25 deg about chip y at 0.15 Hz and spins slowly about its long axis (chip x):
        // the true attitude is q0 * Rx(spin) * Ry(rock); acc = world up in chip axes, gyro = body rates
        const t = performance.now() / 1000, w = 2 * Math.PI * 0.15, A = (FAKE.still ? 0 : 25) * Math.PI / 180;   // FAKE.still: held upright
        const th = A * Math.sin(w * t), thd = A * w * Math.cos(w * t), sp = 0.3 * t;
        const qm = (a, b) => [a[0]*b[0]-a[1]*b[1]-a[2]*b[2]-a[3]*b[3], a[0]*b[1]+a[1]*b[0]+a[2]*b[3]-a[3]*b[2], a[0]*b[2]-a[1]*b[3]+a[2]*b[0]+a[3]*b[1], a[0]*b[3]+a[1]*b[2]-a[2]*b[1]+a[3]*b[0]];
        const s2 = Math.SQRT1_2, q0 = [s2, 0, s2, 0];               // chip -x up
        const q = qm(qm(q0, [Math.cos(sp / 2), Math.sin(sp / 2), 0, 0]), [Math.cos(th / 2), 0, Math.sin(th / 2), 0]);
        const c = [q[0], -q[1], -q[2], -q[3]], up = qm(qm(c, [0, 0, 0, 1]), q);
        setLog("acc_x", up[1] * 1000 | 0); setLog("acc_y", up[2] * 1000 | 0); setLog("acc_z", up[3] * 1000 | 0);
        // the shadow logic: ready after 2 s held still and upright, not ready while it rocks
        FAKE.stillSince = FAKE.still ? (FAKE.stillSince || t) : 0;
        const ready = FAKE.still && t - FAKE.stillSince > 2;
        setLog("fl_state", ready ? 1 : 0);
        setLog("kf_h_cm", ready ? Math.round(3 * Math.sin(t)) : 0); setLog("kf_v_cms", ready ? Math.round(2 * Math.cos(t)) : 0);
        // body rates: spin 0.3 rad/s about x seen through Ry(th), plus thd about y
        const gx = 0.3 * Math.cos(th), gz = 0.3 * Math.sin(th), gy = thd;
        const d = 180 / Math.PI * 1000;
        setLog("gyro_x", gx * d | 0); setLog("gyro_y", gy * d | 0); setLog("gyro_z", gz * d | 0);
        return RAM.slice(addr - 0x20000000, addr - 0x20000000 + len);
      }
      throw new Error("SWD read at " + addr.toString(16) + " failed (status 0x14)");
    }
    async write32(addr, v) {
      if (FAKE.unplugged) throw new DOMException("The device was disconnected.", "NotFoundError");
      if (!this.swd) throw new Error("not connected");
      if (FAKE.wiresOff || FAKE.dead) { this.swd = false; throw new Error("SWD write failed (status 0x14)"); }
      if (FAKE.onWrite) FAKE.onWrite(addr, v);
      dvR.setUint32(addr - 0x20000000, v >>> 0, true);
      if (addr === MB + 4) setTimeout(serve, 3);
    }
    async close() {}
  }
  // test helpers: setLog, a board reset (RAM re-initialised, mailbox counters 0), another board's ID
  FAKE.setLog = setLog; FAKE.getLog = f => dvR.getInt32(LOG - 0x20000000 + 4 * F.indexOf(f), true);
  FAKE.mb = mb; FAKE.setMb = setMb; FAKE.UIDB = UIDB; FAKE.crc32 = crc32;
  FAKE.reset = (state = 5) => { for (let i = 0; i < 16; i++) setMb(4 * i, 0); dvR.setUint32(MB - 0x20000000, 0x584F424D, true);
    setLog("state", state); FAKE.recStart = null; FAKE.busyUntil = 0; FAKE._erasing = false; };
  FAKE.setUid = words => words.forEach((w, i) => new DataView(UIDB.buffer).setUint32(4 * i, w, true));
  Fake.FILTERS = Real.FILTERS; Fake.u32 = Real.u32; Fake.hex8 = Real.hex8;
  window.StLink = Fake;
})();
