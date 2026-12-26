// Mission Control (web): status, live readings, export, erase, bench recordings, axis setup and the board's
// name, for a TinyFC logger (firmware v3 to v7) through an ST-Link, over the SWD mailbox (mailbox.h).
"use strict";
const { u32, hex8 } = StLink;

// ---- the board (see logger.h, mailbox.h)
const RAM_BASE = 0x20000000, RAM_SIZE = 24 * 1024;
const LOG_MAGIC = 0x10C6E401, MB_MAGIC = 0x584F424D, UID_ADDR = 0x1FFF7550;
const LOG_FIELDS = ["magic", "state", "fault", "slot", "flight", "batt_mv_boot", "vdda_mv_boot", "nonblank0", "nonblank1",
  "trig_source", "pages_written", "imu_samples", "baro_samples", "dropped_pages", "max_queue", "flash_errors",
  "imu_overruns", "max_amag_mg", "recordings", "loop_max_us", "acc_x", "acc_y", "acc_z", "gyro_x", "gyro_y", "gyro_z",
  "p_raw", "t_raw", "batt_mv_now", "live_count", "fw_version", "fw_crc", "fw_size", "uid0", "uid1", "uid2",
  // v4 only (on v3 these words are whatever follows the block in RAM: use them only if fw_version >= 4)
  "num_slots", "slot_size", "false_starts", "stop_reason", "reset_flags", "spi_timeouts", "adc_timeouts",
  "name0", "name1", "name2", "name3",
  "mount",                                             // v5: the mounting, kept on the board (encoding: mountWord)
  "fl_state", "fl_agl_cm", "kf_h_cm", "kf_v_cms", "fl_axial_mg",    // v6: the shadow flight logic and Kalman filter
  "build_flags", "baro_bad",                                           // v7: test build mark, rejected barometer samples
  "imu_fifo_max"];                                                     // v7 from 2026-12-25: the IMU FIFO's fullest (margin)
// how many of those words each firmware's status block has (the words after it are other variables)
function fieldCount(fw) { return fw >= 7 ? 56 : fw >= 6 ? 53 : fw >= 5 ? 48 : fw >= 4 ? 47 : 36; }
const BUILD_TEST = 2;                                  // logger.h BUILD_FLAGS: a test build, not for flying
// fields that change only on events, so two quick reads must agree on them (a bad cable can flip bits unseen)
const STABLE = ["magic", "state", "fault", "slot", "flight", "batt_mv_boot", "vdda_mv_boot", "nonblank0", "nonblank1",
  "trig_source", "recordings", "fw_version", "fw_crc", "fw_size", "num_slots", "slot_size", "false_starts", "stop_reason",
  "reset_flags", "name0", "name1", "name2", "name3", "mount", "build_flags"].map(f => LOG_FIELDS.indexOf(f));
const BOOT = 0, ARMED = 1, RECORDING = 2, FINISHING = 3, DONE = 4, BENCH = 5, FAULT = 6;
const STATE_NAMES = ["BOOT", "ARMED", "RECORDING", "FINISHING", "DONE", "BENCH", "FAULT"];   // DONE: holds a recording
const LIVE_STATES = [ARMED, RECORDING, FINISHING, DONE, BENCH];
const STOP_REASONS = { 1: "landed", 2: "flash full", 3: "timer (bench)", 4: "flush timeout" };   // 4: firmware before 2026-12-25
const FAULTS = { 1: "IMU did not configure", 2: "barometer did not configure", 3: "flash ID or protection bits wrong",
  5: "flash write error" };
const MAILBOX_STATES = [ARMED, DONE, BENCH, FAULT];
const SLOT_SIZE = 0x1FF800, NUM_SLOTS = 2;           // firmware v3; v4 says its own layout in the status block
// how much of the flash the firmware checks blank before it records (logger.h BLANK_CHECK): 128 KB from v7, 4 KB before
const blankCheck = () => S.st && S.st.fw_version >= 7 ? 0x20000 : 4096;
const v4 = () => !!(S.st && S.st.fw_version >= 4);
const v7 = () => !!(S.st && S.st.fw_version >= 7);
function layout() {                                   // [number of slots, slot size]
  const st = S.st;
  if (v4() && (st.num_slots === 1 || st.num_slots === 2) && st.slot_size > 0 && st.slot_size <= 0x400000) return [st.num_slots, st.slot_size];
  return [NUM_SLOTS, SLOT_SIZE];
}
// the name the board keeps in its own flash (v4), else the list below. While the status can't be read (a bad
// moment on the wires) the last name read from this board is kept, so the title doesn't flip to the list's.
let lastName = { uid: null, name: null };
function boardName() {
  if (!S.st && lastName.uid === S.uid) return lastName.name;
  const n = boardName1();
  if (S.st) lastName = { uid: S.uid, name: n };
  return n;
}
function boardName1() {
  if (v4()) {
    let n = "";
    for (const k of ["name0", "name1", "name2", "name3"]) for (let i = 0; i < 4; i++) {
      const c = (S.st[k] >>> (8 * i)) & 255;
      if (c >= 32 && c < 127) n += String.fromCharCode(c); else if (c) return BOARDS[S.uid] || null;
    }
    if (n) return n;
  }
  return BOARDS[S.uid] || null;
}
const WINDOW = 8192, HDR = 64;
const CMD_INFO = 1, CMD_READ = 2, CMD_BLANK = 3, CMD_ERASE = 4, CMD_TRIGGER = 5, CMD_SET_NAME = 6, CMD_SET_MOUNT = 7;
const ERASE_KEY = 0xE7A5E000, NAME_KEY = 0x4E414D45;
const MB_FIELDS = ["magic", "req_seq", "cmd", "arg0", "arg1", "key", "done_seq", "status", "r_addr", "r_len", "r_crc32",
  "r_value", "batt_mv", "flash_sr12", "busy_ms", "done_cmd"];                     // done_cmd: v7 (0 before)
const MB_STATUS = { 0: "ok", 1: "bad command", 2: "bad arguments", 3: "refused: wrong key", 4: "refused: not on USB 5 V",
  5: "refused: flash protection bits set", 6: "flash timeout", 7: "flash command failed",
  8: "refused: board busy, or not allowed in this mode" };
// board names for firmware v3 (v4 boards carry their own)
const BOARDS = {
  "007D0040-53465006-20353446": "Eagle", "002B003F-53465006-20353446": "Intrepid",
  "006C0041-53465006-20353446": "Challenger", "003B003F-53465006-20353446": "Antares",
  "00490040-53465006-20353446": "Falcon", "007E0041-53465006-20353446": "Orion",
};
const SPEEDS = [4000, 1800, 950, 480, 240, 125];  // SWD kHz; starts at 4 MHz, steps down after repeated bad blocks

const CRC_TABLE = (() => {
  const t = new Uint32Array(256);
  for (let n = 0; n < 256; n++) { let c = n; for (let k = 0; k < 8; k++) c = c & 1 ? 0xEDB88320 ^ (c >>> 1) : c >>> 1; t[n] = c >>> 0; }
  return t;
})();
function crc32(b) { let c = 0xFFFFFFFF; for (let i = 0; i < b.length; i++) c = CRC_TABLE[(c ^ b[i]) & 255] ^ (c >>> 8); return (c ^ 0xFFFFFFFF) >>> 0; }
const sleep = ms => new Promise(r => setTimeout(r, ms));
const i32 = (b, i) => u32(b, i) | 0;
const allFF = b => b.every(x => x === 0xFF);
const same = (a, b) => a.length === b.length && a.every((x, i) => x === b[i]);

// ---- app state
const S = {
  link: null, khz: SPEEDS[0], badBlocks: 0, retries: 0,
  uid: null, logAddr: null, mbAddr: null, seq: 0,
  st: null, flash: null, lastFlashState: null,
  busy: null, progress: "",
  exported: new Map(),                             // recKey() -> { now: downloaded in this session, ok: no problems found }
  partial: new Map(),                              // "uid/slot" -> bytes downloaded so far (resume after a drop)
  confirm: null,                                   // pending erase confirmation: { uid, sig }
  renaming: null,                                  // the rename form is open: { uid }
  opening: false,                                  // an ST-Link is being opened (don't start a second loop)
  zeroAlt: null,                                   // live view: altitude zero (m)
  error: "",
};

// ---- low level: SWD reads/writes that reconnect once if the session dropped
async function ensureSwd() {
  if (!S.link) throw unplugged();
  if (S.link.swd) return;
  await S.link.connect(S.khz);
  if (S.busy && !S.slowing) say("the connection to the board dropped and came back; carrying on", "warn");
  S.slowing = false;
  // a reconnect in the middle of a job: make sure it's still the same board (a moved cable must not splice
  // another board's flash into this download)
  if (S.uid) {
    const b = await S.link.read(UID_ADDR, 12), c = await S.link.read(UID_ADDR, 12);
    const uid = same(b, c) ? [0, 4, 8].map(k => hex8(u32(b, k))).join("-") : null;
    if (uid !== S.uid) { S.link.swd = false; S.logAddr = S.mbAddr = null; throw new Error("a different board (or a garbled ID) answered after reconnecting: stopped"); }
  }
}
function unplugged() { const e = new Error("the ST-Link was unplugged"); e.unplugged = true; return e; }
async function rd(addr, len) { await ensureSwd(); return S.link.read(addr, len); }   // S.link is null while a dropped
// connection's loop winds down (useDevice waits for it), so its reads fail instead of using the next ST-Link
async function wr(addr, v) { await ensureSwd(); return S.link.write32(addr, v); }

// the board ID, read so a bad cable can't give a wrong one: two reads must match and the wafer lot number
// (bytes 5-11, ASCII in ST's ID layout) must be printable. Same rule as tfc.py.
async function readUid() {
  for (let i = 0; i < 3; i++) {
    const a = await rd(UID_ADDR, 12), b = await rd(UID_ADDR, 12);
    if (same(a, b) && a.slice(5, 12).every(c => c >= 0x20 && c <= 0x7E)) return [0, 4, 8].map(k => hex8(u32(a, k))).join("-");
  }
  throw new Error("board ID read back garbled 3 times running (check the wiring)");
}

function findMagic(ram, magic) {
  for (let i = 0; i + 4 <= ram.length; i += 4) if (u32(ram, i) === magic) return RAM_BASE + i;
  return null;
}
async function locate() {
  // both blocks sit near the start of RAM: read 1 KB first, the full 24 KB only if needed
  let ram = await rd(RAM_BASE, 1024);
  if (findMagic(ram, LOG_MAGIC) === null || findMagic(ram, MB_MAGIC) === null) ram = await rd(RAM_BASE, RAM_SIZE);
  S.logAddr = findMagic(ram, LOG_MAGIC); S.mbAddr = findMagic(ram, MB_MAGIC);
  if (S.logAddr === null) throw new Error("board answers, but no TinyFC logger in its RAM (other firmware, or still starting)");
}

// one read of the status block for the live values only (the event fields keep the last checked values)
const LIVE_FIELDS = ["acc_x", "acc_y", "acc_z", "gyro_x", "gyro_y", "gyro_z", "p_raw", "t_raw", "batt_mv_now", "live_count"];
async function readLive() {
  if (S.logAddr === null || !S.st) return;
  const b = await rd(S.logAddr, 4 * LOG_FIELDS.length);
  if (u32(b, 0) !== LOG_MAGIC) return;
  for (const f of LIVE_FIELDS) S.st[f] = i32(b, 4 * LOG_FIELDS.indexOf(f));
  // this board's IMU rate (935-947 Hz), from live_count over at least 5 s: the bench timer's "of 120 s"
  const now = performance.now(), c = S.st.live_count;
  if (!S.rate || S.rate.uid !== S.uid || c < S.rate.c) S.rate = { uid: S.uid, t: now, c };
  else if (now - S.rate.t > 5000) S.imuHz = (c - S.rate.c) / ((now - S.rate.t) / 1000);
  feedAttitude();
  renderLive();
}

async function readStatus() {
  if (S.logAddr === null) await locate();
  const n = 4 * LOG_FIELDS.length;
  for (let k = 0; k < 3; k++) {
    const a = await rd(S.logAddr, n), b = await rd(S.logAddr, n);
    const have = fieldCount(u32(b, 4 * LOG_FIELDS.indexOf("fw_version")));   // compare only this firmware's own words
    if (STABLE.every(i => i >= have || u32(a, 4 * i) === u32(b, 4 * i))) {
      const st = {}; LOG_FIELDS.forEach((f, i) => st[f] = i < have ? i32(b, 4 * i) : 0);
      if (u32(b, 0) !== LOG_MAGIC) { S.logAddr = null; throw new Error("status block moved (board reset or reflashed)"); }
      return st;
    }
  }
  throw new Error("status block read differently 3 times running (check the wiring)");
}

// ---- the mailbox (mailbox.h): write the request (sequence number last), poll until the board answers
async function request(cmd, arg0 = 0, arg1 = 0, key = 0, want = 0, timeoutMs = 10000) {
  if (S.mbAddr === null) await locate();
  if (S.mbAddr === null) throw new Error("no mailbox in RAM");
  const hdr = async () => { const b = await rd(S.mbAddr, HDR); const h = {}; MB_FIELDS.forEach((f, i) => h[f] = u32(b, 4 * i)); return h; };
  let h = await hdr();
  if (h.magic !== MB_MAGIC) { S.mbAddr = null; throw new Error("mailbox moved (board reset?)"); }
  // an earlier request still pending (one that timed out, or another tool's): let it finish, never write over it
  for (const t0 = Date.now(); h.req_seq !== h.done_seq; h = await hdr()) {
    if (Date.now() - t0 > 5000) throw new Error("the board is still busy with an earlier request");
    await sleep(20);
  }
  // never reuse a sequence number, nor one a request still pending on the board uses (another tool's, say)
  const seq = S.seq = ((Math.max(h.done_seq, h.req_seq, S.seq) + 1) >>> 0) || 1;
  for (const [off, v] of [[8, cmd], [12, arg0], [16, arg1], [20, key]]) await wr(S.mbAddr + off, v);
  await wr(S.mbAddr + 4, seq);
  const t0 = Date.now();
  try {
    return await answer(hdr, seq, cmd, want, timeoutMs, t0);
  } catch (e) { e.written = true; throw e; }       // the request went out: the board may have done it
}
async function answer(hdr, seq, cmd, want, timeoutMs, t0) {
  for (;;) {
    const h = await hdr();
    if (h.magic !== MB_MAGIC) { S.mbAddr = null; throw new Error("mailbox moved (board reset?)"); }
    // the board reset meanwhile: its mailbox starts again from 0 (mbox_init), so no answer is coming
    if (h.req_seq !== seq && h.req_seq < seq) throw new Error("the board reset before answering");
    if (h.done_seq === seq) {
      // v7 says which command it answered: a different one means this isn't our answer (another tool's request)
      if (h.done_cmd && h.done_cmd !== cmd) throw new Error("the board answered a different request (" + h.done_cmd + ", not " + cmd + ")");
      // v7 always names the command; 0 means it read none: it reset between our writes, and saw only the number
      if (v7() && h.done_cmd === 0) throw new Error("the board reset during the request");
      return { h, win: want ? await rd(S.mbAddr + HDR, want) : null };
    }
    if (Date.now() - t0 > timeoutMs) {
      try { await wr(S.mbAddr + 8, 0); await wr(S.mbAddr + 20, 0); } catch (_) {}   // cancel: never let it run later
      throw new Error("board did not answer request " + seq);
    }
    await sleep(2);
  }
}
// a request that's safe to repeat (INFO, BLANK), tried up to 4 times
async function req(...args) {
  let last;
  for (let i = 0; i < 4; i++) {
    try { return await request(...args); } catch (e) { last = e; await sleep(100); }
  }
  throw last;
}

// n flash bytes at addr, CRC-checked; a bad block is retried, and repeated garbled blocks (the wiring) step the
// SWD clock down. A busy or timed-out flash, or a board reset, is retried at the same clock; another board is final.
async function flashRead(addr, n) {
  let last = "";
  for (let attempt = 1; attempt <= 8; attempt++) {
    let garbled = false;
    try {
      const { h, win } = await request(CMD_READ, addr, n, 0, n, 10000);
      // the flash busy (6, 8): try again. Any other refusal (bad arguments): a clear answer; don't retry
      if (h.status !== 0 && h.status !== 6 && h.status !== 8) {
        const e = new Error("read " + addr.toString(16) + ": " + (MB_STATUS[h.status] || h.status)); e.final = true; throw e; }
      if (h.status === 0 && h.r_addr === addr && h.r_len === n && crc32(win) === h.r_crc32) { S.badBlocks = 0; return win; }
      if (h.status === 0) { last = "CRC/address mismatch"; garbled = true; }
      else last = MB_STATUS[h.status];
    } catch (e) {
      if (e.final || e.unplugged) throw e;
      last = e.message;
      if (S.uid && await readUid().catch(() => S.uid) !== S.uid) {
        const f = new Error("a different board answered: connect again"); f.final = true; throw f; }
    }
    if (garbled) S.badBlocks++;
    if (garbled && S.badBlocks % 2 === 0) {
      const slower = SPEEDS.find(k => k < S.khz);
      if (slower) { S.khz = slower; S.link.swd = false; S.slowing = true; say("SWD clock now " + slower + " kHz", "warn"); }
    }
    S.retries++;                    // one re-read is routine; say so only when a block fails again
    if (attempt >= 2) say("block " + addr.toString(16).toUpperCase().padStart(6, "0") + ": " + last + " (try " + attempt + " of 8)", "warn");
    await sleep(50);
  }
  throw new Error("block failed 8 times (" + last + ")" + (last.startsWith("CRC") ? ": check the wiring" : ""));
}

// Whether a slot holds data, by the same test the firmware uses before it records: its first BLANK_CHECK bytes
// (128 KB since v7). Counted on the board (BLANK); armed on the pad the board refuses that, but there it has just
// passed that same check to arm, so the first page is enough.
async function slotUsed(k) {
  const base = k * layout()[1];
  if (!v4() || S.st.state === ARMED) return !allFF(await flashRead(base, 4096));
  return (await blankBytes(base, Math.min(blankCheck(), layout()[1]))) > 0;
}
async function blankBytes(addr, n) {
  const { h } = await req(CMD_BLANK, addr, n, 0, 0, 10000);
  if (h.status !== 0 || h.r_addr !== addr || h.r_len !== n) throw new Error("blank check: bad reply");
  return h.r_value;
}
async function readFlashInfo() {
  const uid = S.uid;
  const { h } = await req(CMD_INFO, 0, 0, 0, 0, 5000);
  if (h.status !== 0) throw new Error("flash info: " + (MB_STATUS[h.status] || h.status));
  const slots = [];
  for (let k = 0; k < layout()[0]; k++) slots.push(await slotUsed(k));
  const flash = { id: h.r_value, sr: h.flash_sr12, slots, rec: null };
  if (v4() && slots[0]) flash.rec = await peekRecording(0, layout()[1]);
  if (S.uid !== uid) return;                         // unplugged or another board meanwhile: this is stale
  S.flash = flash;
  restoreSummary();
}

// What "exported" and the saved summary belong to: the recording itself (its header page's CRC, which covers its
// start time and board ID), so a new recording never shows as an earlier one's. Firmware v3 (two slots): the slot.
function recKey(k) {
  const r = k === 0 && S.flash && S.flash.rec;       // only slot 0 is peeked (no firmware has two slots)
  return S.uid + "/" + (r && r.id ? r.id : "slot" + k);
}
// what's on the flash, as one string: changes if a recording appears, goes or is replaced
function flashSig() { return S.flash ? S.flash.slots.map((u, k) => u ? recKey(k) : "-").join(",") : ""; }
// the board's flash changed in a way we can't be sure of (an erase with no clear answer): forget what we knew
function forgetBoard(uid) {
  for (const key of [...S.exported.keys()]) if (key.startsWith(uid + "/")) S.exported.delete(key);
  for (const key of [...S.partial.keys()]) if (key.startsWith(uid + "/")) S.partial.delete(key);
  forgetSummary(uid); if (S.summary && S.summary.uid === uid) S.summary = null;
}

// What the recording on the flash is, from a few small reads instead of an export: page 0 (the header page: what
// started it, battery at launch, launch time) and the last written page (if it's the end page: end time, peak g,
// drops). Pages are written in order with nothing blank between them (aborted starts are erased), so the end is
// found by a binary search for the first blank page, as the firmware does when it resumes. Layout: logfmt.h.
async function peekRecording(base, size) {
  const n = Math.floor(size / 256), u16 = (b, i) => b[i] | b[i + 1] << 8;
  const first = await flashRead(base, 256);
  if (u16(first, 0) !== 0x4654 || first[3] !== 1) return { unreadable: true, id: hex8(crc32(first)) };   // still its own key
  const rec = { id: hex8(crc32(first)), flight: u16(first, 4), source: first[16 + 41], battMv: u16(first, 16 + 24),
    tTrig: u32(first, 16 + 26) };
  let lo = 0, hi = n;                                  // page lo is written, page hi is blank (or past the end)
  while (hi - lo > 1) {
    const mid = (lo + hi) >> 1;
    if (allFF(await flashRead(base + mid * 256, 16))) hi = mid; else lo = mid;
  }
  // full: the firmware stops when what its RAM queue holds (40 pages) plus a few would no longer fit, and keeps the
  // last page for the end page
  rec.pages = lo + 1; rec.full = rec.pages >= n - 48;
  const last = await flashRead(base + lo * 256, 256);
  rec.resumed = !!(u16(last, 12) & 2);
  if (!rec.resumed && last[3] === 3 && lo > 0)       // before v7 the end page didn't carry RESUMED: the page before does
    rec.resumed = !!(u16(await flashRead(base + (lo - 1) * 256, 16), 12) & 2);
  if (u16(last, 0) === 0x4654 && last[3] === 3) {
    rec.ended = true;
    rec.dropped = u32(last, 16 + 12);
    rec.peakG = u32(last, 16 + 32) / 1000;
    if (!rec.resumed) rec.seconds = ((u32(last, 16 + 28) - rec.tTrig) >>> 0) / 1e6;   // the clock restarts on a reset
  }
  return rec;
}

// ---- actions
async function doExport() {
  await readFlashInfo();                              // the flash now: the keys and summary ID must be this recording's
  const stamp = timestamp(), name = boardName() || "unnamed", uid = S.uid;
  const [nSlots, slotSize] = layout();
  let used = 0;
  S.retries = 0;
  for (let k = 0; k < nSlots; k++) {
    if (!(await slotUsed(k))) { say("slot " + (k + 1) + ": empty"); continue; }
    used++;
    const key = recKey(k), base = k * slotSize, end = base + slotSize;
    let out = S.partial.get(key) || new Uint8Array(0);
    if (out.length) {
      if (same(await flashRead(base, WINDOW), out.subarray(0, WINDOW))) say("slot " + (k + 1) + ": resuming at " + (out.length >> 10) + " KB");
      else { out = new Uint8Array(0); say("slot " + (k + 1) + ": board changed since the last try; starting over", "warn"); }
    }
    // the recording ends at the first blank page: binary search with page blank checks
    S.progress = "slot " + (k + 1) + ": finding the end of the recording";
    let lo = 0, hi = (end - base) / 256;
    while (hi - lo > 1) {
      const mid = (lo + hi) >> 1;
      if (await blankBytes(base + mid * 256, 256)) lo = mid; else hi = mid;
    }
    const recEnd = base + hi * 256;
    // read to the end plus one block that must be blank; if it isn't, the search was fooled: read on
    let stop = Math.min(end, base + (Math.ceil((recEnd - base) / WINDOW) + 1) * WINDOW);
    stop = Math.min(end, Math.max(stop, base + Math.ceil(out.length / WINDOW) * WINDOW));   // a resume may already be past it
    let buf = new Uint8Array(stop - base); buf.set(out);
    let got = out.length;
    const t0 = Date.now(), start = got;
    while (base + got < stop) {
      const n = Math.min(WINDOW, stop - base - got);
      const blk = await flashRead(base + got, n);
      buf.set(blk, got); got += n;
      S.partial.set(key, buf.subarray(0, got));   // a view, not a copy: kept for a resume
      const rate = (got - start) / 1024 / Math.max((Date.now() - t0) / 1000, 0.1);
      const total = stop - base, left = Math.max(total - got, 0) / 1024 / rate;
      S.progress = "slot " + (k + 1) + ": " + (got >> 10) + " of " + (total >> 10) + " KB (" + Math.floor(100 * got / total) +
        "%), " + rate.toFixed(0) + " KB/s, about " + Math.floor(left / 60) + ":" + String(Math.floor(left % 60)).padStart(2, "0") + " left";
      render();
      if (base + got >= stop && stop < end && !allFF(blk)) {
        stop = Math.min(end, stop + WINDOW);
        const bigger = new Uint8Array(stop - base); bigger.set(buf.subarray(0, got)); buf = bigger;
        say("slot " + (k + 1) + ": data past the expected end; reading on", "warn");
      }
    }
    const data = buf.subarray(0, got);
    const stem = stamp + "_" + name.replace(/[^A-Za-z0-9_-]/g, "_") + "_slot" + (k + 1);
    // one .zip: the .bin (the raw backup), the summary, the CSVs and a Burnout flight folder (decode.js). One
    // download, because a second automatic one makes Chrome ask "download multiple files?", and if that's missed
    // nothing is saved.
    S.progress = "slot " + (k + 1) + ": making the CSVs"; render(); await sleep(0);
    const notes = mountSource() === "default" ? ["The mounting wasn't set on the board, so the sled's (+y,-z,-x) was assumed."] : [];
    const { files, sum } = TinyDecode.exportFiles(data, stem, stamp, k + 1, boardName(), axes(), notes);
    const zip = await TinyZip.make(files, (i, n) => { S.progress = "slot " + (k + 1) + ": packing " + i + " of " + n; render(); });
    saveFile(stem + ".zip", zip, "application/zip");
    S.partial.delete(key);
    say("download started: " + stem + ".zip, " + (zip.size / 1048576).toFixed(1) + " MB (check it's in Downloads before erasing)", "ok");
    S.summary = { uid, stem, lines: sum.lines, ok: sum.ok, bench: !!sum.bench, id: S.flash && S.flash.rec ? S.flash.rec.id : null };
    saveSummary(S.summary);
    S.exported.set(key, { now: true, ok: sum.ok });
    if (!sum.ok) say("slot " + (k + 1) + ": the recording has problems (see the summary)", "warn");
  }
  if (!used) say("nothing recorded on this board");
  if (S.retries) say(S.retries + " garbled block" + (S.retries > 1 ? "s were" : " was") + " caught by the CRC and read again" +
                     (S.retries > 20 ? ": the wiring is marginal" : ""), S.retries > 20 ? "warn" : "");
  S.progress = "reading the flash"; render();
  try { await readFlashInfo(); }                     // the export itself is done: a failure here isn't an export failure
  catch (e) { if (!e.unplugged) say("couldn't re-read the flash after the export: " + e.message, "warn"); }
}

async function doErase(c) {
  const st = await readStatus(), uid = await readUid();
  if (uid !== c.uid || st.state !== BENCH) { say("erase cancelled: not the same board in BENCH as when you confirmed", "bad"); return; }
  S.st = st;
  await readFlashInfo();                             // the flash now, against what the confirmation showed
  if (flashSig() !== c.sig) { say("erase cancelled: the flash changed since you confirmed (a new recording?). Look, then erase again", "bad"); return; }
  S.progress = "erasing the whole flash (about 12 s, up to 60 s)";
  render();
  let r;
  try { r = await request(CMD_ERASE, 0, 0, ERASE_KEY, 0, 90000); }   // never retried automatically
  catch (e) {
    forgetBoard(c.uid);              // it may have erased: what was exported is no longer known to be on the board
    say("erase: no clear answer (" + e.message + "). The chip may still be erasing: wait a minute; the slots re-read when it's back", "warn");
    return;
  }
  const ok = r.h.status === 0;
  say("erase: " + (MB_STATUS[r.h.status] || r.h.status) + (ok ? ", " + r.h.busy_ms + " ms" : ""), ok ? "ok" : "bad");   // busy_ms is only set by an erase that ran
  if (ok) {
    S.progress = "blank check";
    render();
    const all = layout()[0] * layout()[1];
    forgetBoard(c.uid);
    let h;
    try { ({ h } = await req(CMD_BLANK, 0, all, 0, 0, 60000)); }
    catch (e) { say("blank check: no answer (" + e.message + "); the slots re-read when the board is back", "warn"); return; }
    const good = h.status === 0 && h.r_addr === 0 && h.r_len === all && h.r_value === 0;
    say("blank check: " + (good ? "all blank" : h.r_value + " bytes not erased"), good ? "ok" : "bad");
    if (good) say("ready to fly: unplug, then connect the battery", "ok");
  }
  S.progress = "reading the flash"; render();
  await readFlashInfo();
}

async function doTrigger(uidAtClick) {
  const st = await readStatus(), uid = await readUid();
  if (uid !== uidAtClick || st.state !== BENCH) { say("record cancelled: not the same board in BENCH", "bad"); return; }
  const { h } = await request(CMD_TRIGGER, 0, 0, 0, 0, 5000);
  if (h.status !== 0) { say("record: " + (MB_STATUS[h.status] || h.status), "bad"); return; }
  // the board answers before its own blank check, and refuses silently if the flash isn't blank: watch it start
  for (const t0 = Date.now(); Date.now() - t0 < 3000; await sleep(100)) {
    S.st = await readStatus();
    if (S.st.state === RECORDING || S.st.state === FINISHING) { say("bench recording started (120 s)", "ok"); return; }
  }
  // nonblank0: the firmware's blank check (it stops at the first 64 bytes that aren't blank, so it's not a total)
  say("record: the board didn't start" + (S.st.nonblank0 ? ": its first " + (blankCheck() >> 10) + " KB isn't blank" : "") +
      ". Export, then erase first", "bad");
}

async function doRename(uidAtConfirm, name) {
  const st = await readStatus(), uid = await readUid();
  if (uid !== uidAtConfirm || st.state !== BENCH) { say("rename cancelled: not the same board in BENCH", "bad"); return; }
  if (S.mbAddr === null) await locate();
  // a request still pending reads the window: wait it out before writing the name there (request() would too, later)
  for (const t0 = Date.now(); ; await sleep(20)) {
    const m = await rd(S.mbAddr, 28);
    if (u32(m, 4) === u32(m, 24)) break;
    if (Date.now() - t0 > 5000) { say("rename: the board is still busy with an earlier request; try again", "bad"); return; }
  }
  const b = new Uint8Array(16);
  for (let i = 0; i < name.length; i++) b[i] = name.charCodeAt(i);
  for (let i = 0; i < 16; i += 4) await wr(S.mbAddr + HDR + i, u32(b, i));          // the name goes in the window
  const back = await rd(S.mbAddr + HDR, 16);
  if (!same(back, b)) { say("rename: the name didn't write to the board's RAM cleanly (wiring?); try again", "bad"); return; }
  const { h } = await request(CMD_SET_NAME, 0, 0, NAME_KEY, 0, 5000);
  if (h.status === 0) say("named " + name, "ok");
  else say("rename: " + (h.status === 1 ? "this firmware can't store a name (v4 needed)" : MB_STATUS[h.status] || h.status), "bad");
}

// ---- mounting: which chip axis lies along each rocket axis, as ["+y", "-z", "-x"] for rocket x, y, z (z = nose).
// Firmware v5 keeps it on the board with the name (boardname.h); older firmware: in this browser, as before.
const AXES_KEY = "tinyfc-axes", SLED = ["+y", "-z", "-x"];      // Orion's sled: header strip toward the tail
const v5 = () => !!(S.st && S.st.fw_version >= 5);
const v6 = () => !!(S.st && S.st.fw_version >= 6);
// on the board: byte k = 0x80 | 0x04 if minus | chip axis (0 x, 1 y, 2 z), for rocket x, y, z
function mountWord(ax) { return ax.reduce((w, sp, k) => w | (0x80 | (sp[0] === "-" ? 4 : 0) | "xyz".indexOf(sp[1])) << (8 * k), 0) >>> 0; }
function mountAxes(w) {
  if (!w) return null;
  const ax = [0, 1, 2].map(k => (w >>> (8 * k)) & 0xFF);
  if (ax.some(b => !(b & 0x80) || (b & 3) > 2)) return null;
  return ax.map(b => (b & 4 ? "-" : "+") + "xyz"[b & 3]);
}
function mountSource() {                                 // where axes() came from: board, browser or default
  if (v5()) return mountAxes(S.st.mount) ? "board" : "default";
  try { if (JSON.parse(localStorage.getItem(AXES_KEY)).axes) return "browser"; } catch (_) {}
  return "default";
}
function axes() {
  if (v5()) return mountAxes(S.st.mount) || SLED;
  try { return JSON.parse(localStorage.getItem(AXES_KEY)).axes || SLED; } catch (_) { return SLED; }
}
// the nose direction in words: the header strip (J1/J3) is the board's +x end. y and z are given as chip axes
// (their directions on the board haven't been checked against the IMU datasheet's drawing)
function noseWords(nose) {
  if (nose === "+x") return "header strip toward the nose";
  if (nose === "-x") return "header strip toward the tail";
  return "nose along chip " + minus(nose);
}

// axis setup: stand the rocket (board in its sled) nose-up and still; the axis reading about +1 g or -1 g is the
// rocket's long axis. Same rule as tfc.py.
async function doAxes(uidAtConfirm) {
  const st = await readStatus(), a = [st.acc_x, st.acc_y, st.acc_z];
  const k = [0, 1, 2].reduce((m, i) => Math.abs(a[i]) > Math.abs(a[m]) ? i : m, 0);
  const others = [0, 1, 2].filter(i => i !== k).map(i => Math.abs(a[i]));
  if (Math.abs(a[k]) < 850 || Math.abs(a[k]) > 1150 || Math.max(...others) > 350) {
    say("axis setup: not clearly one axis up (x " + a[0] + ", y " + a[1] + ", z " + a[2] + " mg); stand it straighter", "warn");
    return;
  }
  const n = "xyz", sg = a[k] > 0 ? "+" : "-";
  const ax = ["+" + n[(k + 1) % 3], sg + n[(k + 2) % 3], sg + n[k]];
  if (st.fw_version >= 5) {
    const uid = await readUid();
    if (uid !== uidAtConfirm || st.state !== BENCH) { say("axis setup cancelled: not the same board in BENCH", "bad"); return; }
    const { h } = await request(CMD_SET_MOUNT, mountWord(ax), 0, NAME_KEY, 0, 5000);
    if (h.status !== 0) { say("axis setup: the board refused (" + (MB_STATUS[h.status] || h.status) + ")", "bad"); return; }
    S.st = await readStatus();
    if (mountAxes(S.st.mount) === null || mountAxes(S.st.mount).join() !== ax.join()) { say("axis setup: the board didn't keep it; try again", "bad"); return; }
    say("mounting saved on the board: " + noseWords(ax[2]), "ok");
  } else {
    localStorage.setItem(AXES_KEY, JSON.stringify({ axes: ax, measured_mg: a, date: timestamp().slice(0, 8) }));
    say("mounting saved in this browser (firmware v5 keeps it on the board): " + noseWords(ax[2]), "ok");
  }
  applyMounting();
}
// the view and the roll reference follow the mounting whenever it changes
let shownMount = null;
function applyMounting() {
  const ax = axes();
  if (ax.join() === shownMount) return;
  shownMount = ax.join();
  if (view) view.setMounting(ax);
  if (att.ready) att.resetHeading(...headingAxes());
}
// one chip-axis reading in rocket axes ("-x" -> minus the chip x value)
function rocketAxis(st, spec, kind) {
  const v = st[kind + "_" + spec[1]];
  return spec[0] === "-" ? -v : v;
}

// ---- connection loop: one loop does everything, so USB transfers never interleave
let jobs = [];
async function mainLoop(link) {
  while (S.link === link) {
    if (S.wantDisconnect) {           // between steps, never in the middle of a USB transfer or an action
      const link = S.link;
      await link.close();             // leaves debug mode; the board keeps running untouched
      dropDevice("disconnected: the ST-Link is free for other programs");
      return;
    }
    try {
      if (!S.link.swd || !S.uid) {
        await S.link.connect(S.khz);
        const uid = await readUid();
        if (uid !== S.uid) { S.flash = null; S.lastFlashState = null; S.logAddr = S.mbAddr = null; S.seq = 0; S.zeroAlt = null; att.reset(); S.lastLive = null;
          S.confirm = null; S.renaming = null; }       // an open Erase or Rename was for the board before
        if (uid !== S.uid) say("connected to " + uid, "ok");   // a reconnect to the same board isn't news
        S.uid = uid;
        S.lastFlashState = null;        // even the same board: it may have flown meanwhile, so read the flash again
      }
      if (jobs.length) {
        const [name, fn] = jobs.shift();
        S.busy = name; S.progress = ""; render();
        S.queued = null;
        await keepAwake(true);          // keep a phone's screen on during a job (a sleeping page stalls USB)
        try {
          // every job starts from a fresh status block (a job queued during a read error would otherwise run with
          // none, and guess the flash layout and the mounting)
          S.st = await readStatus();
          if (!MAILBOX_STATES.includes(S.st.state)) throw new Error("the board is " + (STATE_NAMES[S.st.state] || S.st.state) + " now");
          await fn(); buzz(20);
        } catch (e) {
          const gone = e.unplugged || S.link !== link || e.name === "NotFoundError" || e.name === "NetworkError";
          const maybe = e.written && name !== "export" ? ": it may have been done; check before trying again" : "";
          if (gone) say(name + " stopped: the ST-Link was unplugged" + (name === "export" ? " (press Export again after reconnecting: it resumes)" : maybe), "bad");
          else if (maybe) say(name + ": no clear answer (" + e.message + ")" + maybe, "warn");
          else { say(name + " failed: " + e.message, "bad"); if (name === "export") say("press Export again: it resumes where it stopped", "warn"); }
        }
        await keepAwake(false);
        S.busy = null; S.progress = ""; S.lastFlashState = null;
        if (S.link !== link) break;
      }
      const st = await readStatus();
      S.st = st; S.error = "";
      if (st.state !== BENCH) { S.confirm = null; S.renaming = null; }   // both need BENCH
      if (st.state !== S.lastFlashState && MAILBOX_STATES.includes(st.state)) await readFlashInfo();
      S.lastFlashState = st.state;
      applyMounting();
      feedAttitude();
      render();
      // between full status checks (two reads that must agree), the live values ~20 times a second for the 3D
      // view: one read each, nothing written. Stops as soon as a job or a disconnect is waiting.
      const until = Date.now() + 450;
      while (Date.now() < until && S.link && !jobs.length && !S.wantDisconnect) {
        await sleep(45);
        if (LIVE_STATES.includes(S.st.state)) await readLive();
      }
    } catch (e) {
      if (S.link !== link) break;
      S.error = e.message; S.st = null; S.link.swd = false; S.logAddr = S.mbAddr = null;
      S.confirm = null; S.renaming = null;          // no status: an open Erase or Rename can't be trusted any more
      S.flash = null; S.lastFlashState = null;      // nor what the flash held: read it again once the board is back
      render();
      await sleep(1000);
    }
  }
}

// One loop at a time, so USB transfers never interleave. After an unplug the old loop may still be inside a
// wait; a new ST-Link is only handed over once it has ended (S.link stays null meanwhile, so it can't use it).
async function useDevice(dev) {
  if (S.link || S.opening) return;
  S.opening = true;
  const link = new StLink(dev);
  try { await link.open(); }
  catch (e) {
    S.opening = false;
    say("could not open the ST-Link: " + e.message + (e.name === "SecurityError" || e.name === "NetworkError" ?
      " (is Mission Control or CubeProgrammer using it?)" : ""), "bad");
    return;
  }
  if (S.loop) await S.loop;
  S.opening = false;
  S.link = link; S.khz = SPEEDS[0]; S.uid = null;
  say("ST-Link found: " + link.version);
  render();
  S.loop = mainLoop(link).finally(() => { S.loop = null; });
}

function dropDevice(why) {
  if (!S.link) return;
  S.link = null; S.st = null; S.uid = null; S.flash = null; S.busy = null; S.confirm = null; S.renaming = null; jobs = [];
  S.queued = null;
  S.wantDisconnect = false; S.error = "";
  say(why || "ST-Link unplugged");
  render();
}

// the screen wake lock for a job; the browser drops it whenever the page is hidden, so it's asked for again on return
let wakeLock = null;
async function keepAwake(on) {
  if (!on) { if (wakeLock) wakeLock.release().catch(() => {}); wakeLock = null; return; }
  let lock = null;
  try { lock = navigator.wakeLock ? await navigator.wakeLock.request("screen") : null; } catch (_) {}
  if (!S.busy) { if (lock) lock.release().catch(() => {}); return; }   // the job ended while it was being granted
  if (wakeLock && wakeLock !== lock) wakeLock.release().catch(() => {});
  wakeLock = lock;
}
document.addEventListener("visibilitychange", () => { if (document.visibilityState === "visible" && S.busy) keepAwake(true); });

// ---- files
function timestamp() {
  const d = new Date(), p = n => String(n).padStart(2, "0");
  return "" + d.getFullYear() + p(d.getMonth() + 1) + p(d.getDate()) + "_" + p(d.getHours()) + p(d.getMinutes()) + p(d.getSeconds());
}
let lastUrl = null;                                   // kept until the next export: a download held behind a browser
function saveFile(name, data, type) {               // prompt must still find it, however long the prompt waits
  if (lastUrl) URL.revokeObjectURL(lastUrl);
  const url = lastUrl = URL.createObjectURL(data instanceof Blob ? data : new Blob([data], { type }));
  const a = document.createElement("a"); a.href = url; a.download = name;
  document.body.appendChild(a); a.click(); a.remove();
}

// ---- attitude and the 3D view
const att = new TinyAttitude.Attitude();
let view = null;
try { view = new TinyView.View(document.getElementById("c3d")); view.setMounting(axes()); shownMount = axes().join(); }
catch (e) { console.warn("3D view unavailable:", e); }
// chip-axes vectors of the rocket's nose (rocket z) and side (rocket x), from the mounting
function chipVec(spec) { const v = [0, 0, 0]; v["xyz".indexOf(spec[1])] = spec[0] === "-" ? -1 : 1; return v; }
function headingAxes() { const a = axes(); return [chipVec(a[0]), chipVec(a[2])]; }
function feedAttitude() {
  const st = S.st;
  if (!st || !LIVE_STATES.includes(st.state) || st.live_count === S.lastLive) return;
  const now = performance.now();
  const dt = S.lastLiveT ? (now - S.lastLiveT) / 1000 : 0;
  const first = !att.ready;
  att.update([st.acc_x, st.acc_y, st.acc_z], [st.gyro_x, st.gyro_y, st.gyro_z], dt);
  if (first && att.ready) att.resetHeading(...headingAxes());
  S.lastLive = st.live_count; S.lastLiveT = now;
  if (view && att.ready) view.setAttitude(att.q);
}

// ---- the page
const $ = id => document.getElementById(id);
function say(msg, cls) {
  const d = document.createElement("div"), t = new Date();
  const tm = document.createElement("time"), m = document.createElement("span");
  tm.textContent = t.toTimeString().slice(0, 5); tm.title = t.toTimeString().slice(0, 8); m.textContent = msg;
  d.append(tm, m); if (cls) d.className = cls;
  $("log").prepend(d);
  $("logBox").hidden = false;
  if ($("logEmpty")) $("logEmpty").hidden = true;
  if ((cls === "warn" || cls === "bad") && $("app").dataset.tab !== "log") $("badgeLog").hidden = false;
  if (cls === "bad") buzz([30, 60, 30]);
  while ($("log").childNodes.length > 80) $("log").lastChild.remove();
  const n = $("log").childNodes.length;               // the newest six show; the rest behind "Show all"
  $("logMore").hidden = n <= 6;
  if (!$("log").classList.contains("all")) $("logMore").textContent = "Show all " + n;
}
// the status and alert regions are read out when they change: write them only when the text does
function setText(el, s) { if (el.textContent !== s) el.textContent = s; }
function row(label, value, cls) { return "<div class='row'><span>" + label + "</span><span class='" + (cls || "") + "'>" + value + "</span></div>"; }
function esc(s) { return String(s).replace(/[&<>]/g, c => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;" })[c]); }

// ---- the flight summary: kept in this browser per board, and shown while that same recording is on the board
// (the same header page), so it's there after the app is closed and opened again
const SUM_KEY = "tinyfc-summaries";
function savedSummaries() { try { return JSON.parse(localStorage.getItem(SUM_KEY)) || {}; } catch (_) { return {}; } }
function saveSummary(x) { const all = savedSummaries(); all[x.uid] = x; try { localStorage.setItem(SUM_KEY, JSON.stringify(all)); } catch (_) {} }
function forgetSummary(uid) { const all = savedSummaries(); delete all[uid]; try { localStorage.setItem(SUM_KEY, JSON.stringify(all)); } catch (_) {} }
// after the flash is read: bring back this board's summary if the recording on it is still the one exported
function restoreSummary() {
  const r = S.flash && S.flash.rec, x = savedSummaries()[S.uid];
  if (!r || !r.id || !x || x.id !== r.id) { if (S.summary && (S.summary.uid !== S.uid || !r || S.summary.id !== r.id)) S.summary = null; return; }
  S.summary = x;
  if (!S.exported.has(recKey(0))) S.exported.set(recKey(0), { now: false, ok: x.ok });   // downloaded, in an earlier session
}

// a summary line "Label       value" -> a tile: the leading number (with its unit) large, the rest underneath
const UNITS = { "deg/s": "\u00B0/s" };
function tile(line) {
  const m = /^([A-Z][a-z]+(?: [a-z]+)?)\s{2,}(.*)$/.exec(line);
  if (!m) return null;
  const [, label, value] = m;
  if (label === "Board") return null;                      // shown underneath instead
  if (label === "Shadow")                                  // firmware v6: one decision per line
    return "<div class='tile wide'><div class='lab'>Flight logic (shadow)</div><div class='det'>" +
      value.split("; ").map(esc).join("<br>") + "</div></div>";
  const v = /^(>?[\d.]+(?:-[\d.]+)?)\s?(m\/s|deg\/s|m|g|s|V)\b\s*(.*)$/.exec(value) || /^(OK)\b\s*(.*)$/.exec(value);
  const warn = label === "Reset" || (label === "Log" && !/^OK\b/.test(value));
  let big = "", det = value;
  if (v && !warn) {
    big = esc(v[1]) + (v.length > 3 ? "<small>" + esc(UNITS[v[2]] || v[2]) + "</small>" : "");
    det = (v.length > 3 ? v[3] : v[2]).replace(/^,\s*/, "").replace(/^\((.*)\)$/, "$1");
  }
  const wide = !big || det.length > 34;
  return "<div class='tile" + (wide ? " wide" : "") + (warn ? " warn" : "") + "'><div class='lab'>" + esc(label) + "</div>" +
    (big ? "<div class='big'>" + big + "</div>" : "") + (det ? "<div class='det'>" + esc(det) + "</div>" : "") + "</div>";
}
function summarySection() {
  const x = S.summary;
  if (!x || x.uid !== S.uid) return "";
  const head = x.lines.filter(l => !tile(l) && !/^Board\s/.test(l));
  const board = x.lines.find(l => /^Board\s/.test(l));
  return (head.length ? "<div class='sumhead'>" + head.map(esc).join("<br>") + "</div>" : "") +
    "<div class='tiles'>" + x.lines.map(tile).filter(Boolean).join("") + "</div>" +
    "<div class='sumfoot'>" + esc(x.stem) + ".zip" + (board ? " \u00B7 " + esc(board.replace(/^Board\s+/, "")) : "") + "</div>";
}

// one readout cell: value, unit, and the marker's place on its bar (lo..hi)
function cell(id, text, unit, x, lo, hi, color) {
  $("r" + id).innerHTML = text + (unit ? "<small>" + unit + "</small>" : "");
  const m = $("b" + id);
  if (x === null || !isFinite(x)) { m.hidden = true; return; }
  m.hidden = false;
  m.style.left = Math.max(0, Math.min(100, 100 * (x - lo) / (hi - lo))) + "%";
  m.style.setProperty("--c", color);
}
const sgn = (v, d) => (v >= 0 ? "+" : "") + v.toFixed(d);

function renderLive() {
  const st = S.st, live = !!(st && LIVE_STATES.includes(st.state) && st.p_raw > 0);
  if (!live) {
    for (const id of ["Alt", "Ax", "Rot", "P", "T", "V"]) cell(id, "–", "", null);
    $("tilt").textContent = $("roll").textContent = "–";
    return;
  }
  const ax = axes(), acc = ax.map(sp => rocketAxis(st, sp, "acc"));
  const p = st.p_raw / 64, alt = 44330.77 * (1 - Math.pow(p / 101325, 0.190263));
  if (S.zeroAlt === null) S.zeroAlt = alt;
  const h = alt - S.zeroAlt, axial = acc[2] / 1000;
  const rot = Math.hypot(st.gyro_x, st.gyro_y, st.gyro_z) / 1000, temp = st.t_raw / 65536, volts = st.batt_mv_now / 1000;
  cell("Alt", sgn(h, 1), "m", h, -10, 10, "#2698ba");
  cell("Ax", sgn(axial, 2), "g", axial, -4, 4, "#e8710a");
  cell("Rot", rot.toFixed(rot < 100 ? 1 : 0), "°/s", rot, 0, 360, "#b45fd1");
  cell("P", (p / 100).toFixed(1), "hPa", p / 100, 950, 1050, "#2fa9cd");
  cell("T", temp.toFixed(1), "°C", temp, -10, 50, "#e8a33d");
  cell("V", volts.toFixed(2), "V", volts, 3.0, 5.2, volts < 3.6 ? "#ff6b78" : "#3ccf6b");
  if (att.ready) {
    const [side, nose] = headingAxes(), a = att.angles(nose, side);
    $("tilt").textContent = a.tilt.toFixed(1) + "°";
    $("roll").textContent = sgn(a.roll, 0) + "°";
  }
}

const SOURCES = { 1: "launch (acceleration)", 2: "launch (barometer climb)", 3: "bench test" };
const mv = n => (n / 1000).toFixed(2) + " V";
const minus = s => s.replace("-", "\u2212");
const JOB_TITLES = { export: "Exporting", erase: "Erasing", record: "Starting a recording", "axis setup": "Measuring the axes", rename: "Saving the name" };

// the status block: one title, one line of detail, a bar while something runs. tone: idle ok busy rec warn bad
function hero(st) {
  if (!navigator.usb) return { tone: "bad", title: "This browser can't use USB", sub: "Mission Control needs WebUSB: Chrome or Edge on a computer, or Chrome on Android." };
  if (!S.link) return { tone: "idle", title: "Not connected", sub: "Plug the ST-Link into this computer or phone (USB OTG), wire it to the board's SWD pads, and press Connect." };
  if (S.busy) {
    const p = S.progress.replace(/^slot 1: /, ""), pct = /\((\d+)%\)/.exec(p), left = /about (\S+) left/.exec(p);
    return { tone: "busy", title: JOB_TITLES[S.busy] || S.busy, pct: pct ? +pct[1] : undefined,
      sub: pct ? pct[1] + "%" + (left ? " \u00B7 " + left[1] + " left" : "") : p || "" };
  }
  if (!st) return { tone: S.error ? "bad" : "idle", title: "Looking for the board", sub: S.error ? "" : "on the SWD wires" };
  const ex = exportState();
  if (st.fault) return { tone: "bad", title: "Fault", sub: (FAULTS[st.fault] || "code " + st.fault) +
    (ex === "none" ? " \u00B7 recording not exported yet" : ""), subTone: "bad" };
  const next = S.queued ? " \u00B7 " + S.queued + " next" : "";
  switch (st.state) {
    case BOOT: return { tone: "busy", title: "Starting up", sub: "checking the flash" };
    case ARMED: return { tone: "ok", title: "Armed", sub: "recording starts at 2 g for 0.1 s, or a 10 m climb" };
    case RECORDING: {
      const sec = st.imu_samples / (S.imuHz || 941), bench = st.trig_source === 3;
      return { tone: "rec", title: "Recording", pct: bench ? Math.min(100, sec / 1.2) : undefined,
        sub: (bench ? Math.floor(sec) + " of 120 s" : Math.floor(sec) + " s") + " \u00B7 " + (st.pages_written * 256 / 1048576).toFixed(1) + " MB" };
    }
    case FINISHING: return { tone: "rec", title: "Finishing", sub: "writing the last pages" };
  }
  const f = S.flash, has = f && f.slots.some(Boolean);
  if (!f) return { tone: "ok", title: "Connected", sub: "reading the flash" + next };
  if (!has) return { tone: "ok", title: "Ready", sub: "flash is empty" + next };
  const sub = { none: "not exported yet", problems: "downloaded; the recording has problems (see the summary)",
    earlier: "downloaded in an earlier session: check the .zip is in your files", now: "downloaded: check the .zip is in your files" }[ex];
  return { tone: ex === "none" ? "warn" : "ok", title: "Recording saved", sub: sub + next, subTone: ex === "none" ? "warn" : "" };
}
// what's known about exporting what's on the flash: "none" (a recording not downloaded), "problems" (downloaded,
// the decode found problems), "earlier" (downloaded, but in an earlier session: the file may be gone), "now",
// or "" (nothing to export). Only a download started in this session counts as safe to erase.
function exportState() {
  const f = S.flash, used = f ? f.slots.map((u, k) => u ? S.exported.get(recKey(k)) : null).filter((x, k) => f.slots[k]) : [];
  if (!used.length) return "";
  if (used.some(x => !x)) return "none";
  if (used.some(x => !x.ok)) return "problems";
  return used.some(x => !x.now) ? "earlier" : "now";
}

// the mounting in words, with where it's kept underneath
function mountingRow(ax) {
  const src = mountSource();
  const where = src === "board" ? "saved on the board" : src === "browser" ? "saved in this browser" :
    "assuming the sled until Axis setup";
  return "<div class='row' title='rocket x, y, z = chip " + ax.join(", ") + "'><span>Mounting</span><span>" +
    (src === "default" ? "<span class='warn'>Not set</span>" : noseWords(ax[2])) +
    "<small>" + (src === "default" ? where : "nose = chip " + minus(ax[2]) + " · " + where) + "</small></span></div>";
}

// firmware v6: the flight logic and the Kalman filter run in shadow mode (they log what they'd do; nothing fires)
const FL_STATES = ["Not ready", "Ready", "Boost", "Coast", "Descent", "Landed", "Gave up"];
function logicRow(st) {
  const s = st.fl_state, m = v => (Math.round(v / 10) / 10 || 0).toFixed(1);   // || 0: no "-0.0"
  const sub = s === 0 ? "stand it nose-up and still for 2 s" :
    s === 6 ? "until the next power-up" :
    "Kalman " + m(st.kf_h_cm) + " m, " + (Math.round(st.kf_v_cms / 10) >= 0 ? "+" : "") + m(st.kf_v_cms) + " m/s";
  return "<div class='row'><span>Flight logic</span><span class='" + (s === 6 ? "warn" : s >= 1 ? "ok" : "") + "'>" +
    esc(FL_STATES[s] || "?") + "<small>" + esc(sub) + "</small></span></div>";
}

function boardSection(st) {
  const issues = [];
  if (S.flash) {
    if (S.flash.id !== 0xC84016) issues.push("flash chip not recognised (ID " + S.flash.id.toString(16) + ")");
    if (S.flash.sr & 0x427D) issues.push("flash is write-protected");
  }
  if (v4()) {
    if ((st.reset_flags >>> 29) & 1) issues.push("restarted by the watchdog");
    if (st.spi_timeouts) issues.push(st.spi_timeouts + " flash bus timeouts");
    if (st.adc_timeouts) issues.push(st.adc_timeouts + " voltage-reading timeouts");
    if (st.false_starts) issues.push(st.false_starts + " false start" + (st.false_starts > 1 ? "s" : "") + " erased");
    if (st.baro_bad) issues.push(st.baro_bad + " barometer reading" + (st.baro_bad > 1 ? "s" : "") + " rejected");
  }
  const ax = axes();
  return row("Health", issues.length ? issues.join("; ") : "OK", issues.length ? "warn" : "ok") +
    mountingRow(ax) + (v6() ? logicRow(st) : "") +
    row("Firmware", st.fw_size ? "v" + st.fw_version + (st.build_flags & BUILD_TEST ? " TEST BUILD" : "") +
      " <span class='mono muted'>" + hex8(st.fw_crc) + "</span>" : "old build", !st.fw_size || st.build_flags & BUILD_TEST ? "warn" : "") +
    row("Link", (S.link ? esc(S.link.version) + ", " : "") + (S.khz >= 1000 ? S.khz / 1000 + " MHz" : S.khz + " kHz"));
}

function recordingSection(st) {
  const fl = S.flash, total = layout()[0] * layout()[1];
  if (fl.slots.length !== 1 || !v4()) {              // firmware v3: two slots, used or not
    return fl.slots.map((u, k) => { const done = S.exported.has(recKey(k));   // downloaded (this session or an earlier one)
      return row("Slot " + (k + 1), u ? (done ? "saved, exported" : "saved, not exported") : "empty", u ? (done ? "ok" : "warn") : "muted"); }).join("");
  }
  const r = fl.rec;
  if (!fl.slots[0]) return "";
  if (!r || r.unreadable) return row("Contents", "not a TinyFC recording", "warn");
  let h = row("Flight", "#" + r.flight);
  h += row("Started by", (SOURCES[r.source] || "source " + r.source) + (r.resumed ? ", resumed after a reset" : ""), r.resumed ? "warn" : "");
  if (r.seconds !== undefined) h += row("Length", r.seconds.toFixed(1) + " s" + (r.source === 3 ? "" : " from the trigger"));
  let end = !r.ended ? "didn't finish (power lost?)" : r.full ? "flash full" :
    st.recordings && st.stop_reason ? STOP_REASONS[st.stop_reason] || "code " + st.stop_reason :
    r.source === 3 ? "timer (bench)" : "finished normally";
  h += row("Ended", end, r.ended ? "" : "warn");
  if (r.peakG !== undefined) h += row("Peak", r.peakG >= 31.5 ? "32 g or more (sensor limit)" : r.peakG.toFixed(1) + " g on one axis");
  if (r.source !== 3) h += row("Battery at launch", mv(r.battMv));
  if (r.dropped) h += row("Dropped pages", r.dropped, "warn");
  return h + fill(r.pages * 256, total);
}

// how much of the flash is used, as a thin bar
function fill(bytes, total) {
  const pct = 100 * bytes / total;
  return "<div class='fill'><div><i style='width:" + pct.toFixed(1) + "%'></i></div><span>" + (bytes / 1048576).toFixed(2) + " of " +
    (total / 1048576).toFixed(1) + " MB</span></div>";
}

const STATE_CLASS = { [ARMED]: "wait", [RECORDING]: "rec", [FINISHING]: "rec", [BENCH]: "ok", [FAULT]: "bad" };

function render() {
  const st = S.st, linked = !!S.link;
  // overlay: name, state, ID
  $("name").textContent = !linked ? "Mission Control" : !S.uid ? "No board found" : (boardName() || "Unnamed board");
  $("uid").textContent = S.uid ? "ID " + S.uid : linked ? S.link.version + ": no answer from a board yet" : "Connect an ST-Link with a TinyFC on it";
  $("state").hidden = !st;
  if (st) { $("state").textContent = STATE_NAMES[st.state] || st.state; $("state").className = STATE_CLASS[st.state] || ""; }
  setText($("err"), S.error || "");

  // side: the status block, the recording on the flash, the board
  const hb = hero(st);
  if ($("heroText").textContent !== hb.title) {             // a new state: fade it in
    $("hero").classList.remove("changed"); void $("hero").offsetWidth; $("hero").classList.add("changed");
  }
  $("hero").dataset.tone = hb.tone;
  setText($("heroText"), hb.title);
  setRing($("heroDot"), hb.pct);
  // phone, Live tab: the same thing as a small pill over the 3D view while a job or a recording runs
  const pill = (hb.tone === "busy" || hb.tone === "rec") && !!S.link;
  $("pill").hidden = !pill;
  if (pill) { setRing($("pill").firstChild, hb.pct === undefined ? 100 : hb.pct); $("pillText").textContent = hb.title + (hb.sub ? " \u00B7 " + hb.sub : ""); }
  $("badgeRec").hidden = hb.subTone !== "warn";
  setText($("heroSub"), hb.sub || "");
  $("heroSub").className = hb.subTone || "";
  $("heroBar").hidden = hb.pct === undefined;
  if (hb.pct !== undefined) $("heroBar").firstChild.style.width = hb.pct + "%";
  $("status").innerHTML = st ? boardSection(st) : "";
  $("boardBox").hidden = !st;
  $("logEmpty").hidden = !$("logBox").hidden;
  const f = st && S.flash && ![RECORDING, FINISHING].includes(st.state) ? recordingSection(st) : "";
  const sm = f ? summarySection() : "";
  $("summaries").innerHTML = sm;
  $("sumBox").hidden = !sm;
  $("flash").innerHTML = f;
  $("flashBox").hidden = !f;
  renderLive();

  // controls
  const ready = !!(st && MAILBOX_STATES.includes(st.state) && !S.busy && !S.queued && !S.confirm && !S.renaming);
  const blank = !!(S.flash && S.flash.slots.length && S.flash.slots.some(u => !u));
  $("connect").hidden = linked;
  $("export").hidden = !linked;
  $("disconnect").hidden = !linked;
  $("export").disabled = !ready;
  $("erase").disabled = !(ready && st.state === BENCH);
  $("record").disabled = !(ready && st.state === BENCH && blank && st.fault !== 3);   // fault 3: the board refuses
  $("axesBtn").disabled = !(ready && (v5() ? st.state === BENCH : [ARMED, DONE, BENCH].includes(st.state)));
  $("zero").disabled = !(st && LIVE_STATES.includes(st.state));
  $("rename").disabled = !(ready && st.state === BENCH && v4());
  $("rename").title = v4() ? "Name this board (kept on the board)" : "needs firmware v4";
  $("renameForm").hidden = !S.renaming;
  $("disconnect").disabled = !!(S.busy || S.wantDisconnect);
  $("disconnect").lastChild.textContent = S.wantDisconnect ? "Disconnecting..." : "Disconnect";
  $("confirm").hidden = !S.confirm;
  if (S.confirm) $("confirmText").innerHTML = S.confirm.text;
}

$("connect").onclick = async () => {
  if (!navigator.usb) { say("this browser has no WebUSB: use Chrome", "bad"); return; }
  try {
    // an ST-Link allowed before is reused without the picker (e.g. after Disconnect)
    const known = (await navigator.usb.getDevices()).find(x => StLink.FILTERS.some(f => f.productId === x.productId));
    await useDevice(known || await navigator.usb.requestDevice({ filters: StLink.FILTERS }));
  }
  catch (e) { if (e.name !== "NotFoundError") say(e.message, "bad"); }
};
$("disconnect").onclick = () => { if (S.link) { S.wantDisconnect = true; jobs = []; S.confirm = null; render(); } };
function queue(name, fn) { if (S.queued || S.busy) return; S.queued = name; jobs.push([name, fn]); buzz(10); render(); }
$("export").onclick = () => queue("export", doExport);
$("record").onclick = () => { const uid = S.uid; queue("record", () => doTrigger(uid)); };
$("axesBtn").onclick = () => { const uid = S.uid; queue("axis setup", () => doAxes(uid)); };
$("zero").onclick = () => { S.zeroAlt = null; renderLive(); };
$("resetHeading").onclick = () => { if (att.ready) { att.resetHeading(...headingAxes()); if (view) view.setAttitude(att.q); renderLive(); } };
function setView(mode) { if (view) view.setMode(mode); $("vRocket").classList.toggle("on", mode === "rocket"); $("vBoard").classList.toggle("on", mode === "board"); }
$("vRocket").onclick = () => setView("rocket");
$("vBoard").onclick = () => setView("board");
$("theme").onclick = () => {
  const t = document.documentElement.dataset.theme === "dark" ? "light" : "dark";
  document.documentElement.dataset.theme = t;
  localStorage.setItem("tinyfc-theme", t);
  if (view) view.setTheme(t);
};
$("rename").onclick = () => { S.renaming = { uid: S.uid }; $("renameInput").value = boardName() || ""; render(); $("renameInput").focus(); };
$("renameCancel").onclick = () => { S.renaming = null; render(); };
$("renameGo").onclick = () => {
  const n = $("renameInput").value.trim();
  if (!/^[ -~]{1,16}$/.test(n)) { say("names are 1 to 16 plain characters (letters, digits, spaces, punctuation)", "warn"); return; }
  if (!S.renaming) return;
  const uid = S.renaming.uid;                         // the board the form was opened for
  S.renaming = null;
  queue("rename", () => doRename(uid, n));
};
$("renameInput").onkeydown = e => { if (e.key === "Enter") $("renameGo").click(); if (e.key === "Escape") $("renameCancel").click(); };
$("erase").onclick = () => {
  const slots = S.flash ? S.flash.slots : [], one = slots.length === 1;
  const which = ks => one ? "The recording" : "Slot " + ks.join(" and ");
  const unsaved = slots.map((u, k) => u && !S.exported.has(recKey(k)) ? k + 1 : 0).filter(Boolean);
  const earlier = slots.map((u, k) => u && S.exported.has(recKey(k)) && !S.exported.get(recKey(k)).now ? k + 1 : 0).filter(Boolean);
  // the flash as shown now: doErase checks it's still the same before it erases
  S.confirm = { uid: S.uid, sig: flashSig(), text: "Everything on " + esc(boardName() || "this board") + "'s flash will be gone. " +
    (unsaved.length ? "<span class='bad'>" + which(unsaved) + " hasn't been exported.</span>" :
     earlier.length ? "<span class='bad'>" + which(earlier) + " was downloaded in an earlier session: check the .zip is still in your files.</span>" :
     "Check the exported .zip is in your Downloads first.") + " Type ERASE to go ahead." };
  $("confirmInput").value = "";
  render();
  $("confirmInput").focus();
};
$("confirmGo").onclick = () => {
  if (!S.confirm) return;
  if ($("confirmInput").value.trim() !== "ERASE") { say("erase not started: type ERASE exactly", "warn"); return; }
  const c = S.confirm; S.confirm = null;
  queue("erase", () => doErase(c));
};
// ---- app feel
// a short vibration (Android; elsewhere nothing happens)
function buzz(p) { try { if (navigator.vibrate) navigator.vibrate(p); } catch (_) {} }
// a progress ring in place of a dot (pct undefined: back to the dot)
function setRing(el, pct) {
  if (pct === undefined) { if (el.classList.contains("ring") && el.id === "heroDot") { el.classList.remove("ring"); el.innerHTML = ""; } return; }
  if (!el.querySelector("svg")) el.innerHTML = "<svg viewBox='0 0 20 20'><circle class='track' cx='10' cy='10' r='8'/><circle class='done' cx='10' cy='10' r='8'/></svg>";
  el.classList.add("ring");
  const c = 2 * Math.PI * 8, done = el.querySelector(".done");
  done.style.strokeDasharray = c; done.style.strokeDashoffset = c * (1 - Math.max(0, Math.min(100, pct)) / 100);
}
// phone tabs
function setTab(t) {
  $("app").dataset.tab = t;
  for (const b of document.querySelectorAll("#tabs button")) b.classList.toggle("on", b.dataset.tab === t);
  if (t === "log") $("badgeLog").hidden = true;
  $("side").scrollTop = 0;
  setMore(false);
}
for (const b of document.querySelectorAll("#tabs button")) b.onclick = () => { if ($("app").dataset.tab !== b.dataset.tab) { buzz(6); setTab(b.dataset.tab); } };
// Rename and Erase panels open from the Recording/Board context: nothing to switch. A long press on the 3D view
// shouldn't bring up the browser's menu.
$("c3d").addEventListener("contextmenu", e => e.preventDefault());

// phone: the More sheet. It closes after any action in it, on a tap outside, or with Escape
function setMore(open) { $("controls").classList.toggle("open", open); $("moreBtn").setAttribute("aria-expanded", open); }
$("moreBtn").onclick = e => { e.stopPropagation(); setMore(!$("controls").classList.contains("open")); };
$("more").addEventListener("click", e => { if (e.target.closest("button")) setMore(false); });
document.addEventListener("click", e => { if (!e.target.closest("#more")) setMore(false); });
document.addEventListener("keydown", e => { if (e.key === "Escape") setMore(false); });
$("logMore").onclick = () => {
  const all = $("log").classList.toggle("all");
  $("logMore").textContent = all ? "Show fewer" : "Show all " + $("log").childNodes.length;
};
$("confirmCancel").onclick = () => { S.confirm = null; say("erase cancelled"); render(); };
$("confirmInput").onkeydown = e => { if (e.key === "Enter") $("confirmGo").click(); if (e.key === "Escape") $("confirmCancel").click(); };
if (view) view.setTheme(document.documentElement.dataset.theme);

if (!navigator.usb) say("This browser has no WebUSB. Use Chrome on Android or a desktop.", "bad");
else {
  navigator.usb.addEventListener("connect", e => { if (StLink.FILTERS.some(f => f.productId === e.device.productId)) useDevice(e.device); });
  navigator.usb.addEventListener("disconnect", e => { if (S.link && e.device === S.link.dev) dropDevice(); });
  // an ST-Link allowed before is opened straight away, no picker
  navigator.usb.getDevices().then(ds => { const d = ds.find(x => StLink.FILTERS.some(f => f.productId === x.productId)); if (d) useDevice(d); });
}
if ("serviceWorker" in navigator) navigator.serviceWorker.register("sw.js").catch(() => {});
render();
