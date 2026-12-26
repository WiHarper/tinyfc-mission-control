// TinyFC log decoder and flight summary: a line-by-line port of decode(), flight_summary() and the file writers in
// tinyfc-firmware/logger/tools/decode_log.py. Keep the two in step: tinyfc-firmware/logger/tools/check_seams.py decodes
// every committed recording with both and compares what they write.
"use strict";
(function (root) {
  const PAGE = 256, HDR = 16, MAGIC = 0x4654;
  const ACC_G_PER_LSB = 0.000976, GYR_DPS_PER_LSB = 0.140;

  function crc16(d, crc) {
    for (let i = 0; i < d.length; i++) {
      crc ^= d[i] << 8;
      for (let k = 0; k < 8; k++) crc = crc & 0x8000 ? ((crc << 1) ^ 0x1021) & 0xFFFF : (crc << 1) & 0xFFFF;
    }
    return crc;
  }
  const hex8 = n => (n >>> 0).toString(16).toUpperCase().padStart(8, "0");
  const hex6 = n => n.toString(16).toUpperCase().padStart(6, "0");

  function parseHeader(dv, o, used) {
    if (used < 42) return {};                            // shorter than any version writes: read nothing from it
    const d = { fw_version: dv.getUint16(o, true), build_flags: dv.getUint16(o + 2, true), source: dv.getUint8(o + 41),
                trig_t_us: dv.getUint32(o + 26, true) };
    if (used >= 62) d.uid = [0, 4, 8].map(k => hex8(dv.getUint32(o + 46 + k, true))).join("-");
    if (used >= 66) d.mount = dv.getUint32(o + 62, true);                    // v6
    if (used >= 70) { const cm = dv.getInt32(o + 66, true); if (cm !== -(2 ** 31)) d.pad_alt_m = cm / 100; }   // v7
    return d;
  }
  const BUILD_TEST = 2;                                  // logger.h: a test build, not for flying
  const SLED_AXES = ["+y", "-z", "-x"];                  // what the firmware assumes if the mounting was never set
  // the mounting word (boardname.h) -> ["+y", "-z", "-x"]; null if never set, malformed or a mirror image
  function mountAxes(w) {
    if (!w || w >>> 24) return null;
    const ax = [];
    for (let k = 0; k < 3; k++) {
      const b = (w >>> (8 * k)) & 0xFF;
      if (!(b & 0x80) || (b & 0x7B) !== (b & 3) || (b & 3) > 2) return null;
      ax.push((b & 4 ? "-" : "+") + "xyz"[b & 3]);
    }
    return isRotation(ax) ? ax : null;
  }
  // a mirrored set of axes would flip the gyro's signs: only rotations (determinant +1)
  function isRotation(ax) {
    const m = ax.map(a => { const r = [0, 0, 0]; r["xyz".indexOf(a[a.length - 1])] = a[0] === "-" ? -1 : 1; return r; });
    if (new Set(ax.map(a => a[a.length - 1])).size !== 3) return false;
    return m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) +
           m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]) === 1;
  }
  // the mounting the recording was made with (v6+: the header has it; 0 or invalid there means the firmware used the
  // sled's), else the given one, else the sled's
  function recordingAxes(f, fallback) {
    const h = f.header || {};
    if (h.mount !== undefined) return mountAxes(h.mount) || SLED_AXES;
    return fallback || SLED_AXES;
  }
  function parseEnd(dv, o, used) {
    if (used < 36) return {};
    const k = ["pages", "imu_samples", "baro_samples", "dropped_pages", "max_queue", "flash_errors", "imu_overruns",
               "t_end_us", "max_axis_mg"], d = {};
    k.forEach((name, i) => d[name] = dv.getUint32(o + 4 * i, true));
    return d;
  }

  // one 256-byte page at offset off -> {hdr, recs}; throws on a bad magic or an unknown record
  function parsePage(b, dv, off) {
    if (dv.getUint16(off, true) !== MAGIC) throw new Error("bad magic " + dv.getUint16(off, true).toString(16).toUpperCase().padStart(4, "0"));
    const type = b[off + 3], flight = dv.getUint16(off + 4, true), seq = dv.getUint32(off + 6, true);
    const used = dv.getUint16(off + 10, true), crc = dv.getUint16(off + 14, true);
    const crc_ok = crc16(b.subarray(off + HDR, off + PAGE), crc16(b.subarray(off, off + 14), 0xFFFF)) === crc;
    const hdr = { type, flight, seq, used, crc_ok, flags: dv.getUint16(off + 12, true), offset: off }, recs = [];
    const p = off + HDR;
    if (crc_ok && type === 1) hdr.info = parseHeader(dv, p, used);
    if (crc_ok && type === 3) hdr.info = parseEnd(dv, p, used);
    if (type !== 2 || !crc_ok) return { hdr, recs };
    if (used > PAGE - HDR) throw new Error("payload length " + used + " is more than a page holds");
    const LEN = { 2: 11, 3: 16, 4: 8 };                  // record sizes (IMU: 6 + 12 per sample)
    let i = 0;
    while (i < used) {
      const t = b[p + i];
      const len = t === 1 ? (i + 1 < used ? 6 + 12 * b[p + i + 1] : 6) : LEN[t];
      if (len !== undefined && i + len > used) throw new Error("record runs past the payload at offset " + i);
      if (t === 1) {
        const n = b[p + i + 1], t_us = dv.getUint32(p + i + 2, true), s = [];
        for (let k = 0; k < n; k++) {
          const q = p + i + 6 + 12 * k, v = [];
          for (let j = 0; j < 6; j++) v.push(dv.getInt16(q + 2 * j, true));
          s.push(v);
        }
        recs.push(["imu", t_us, s]); i += 6 + 12 * n;
      } else if (t === 2) {
        const t_us = dv.getUint32(p + i + 1, true);
        const pr = b[p + i + 5] | b[p + i + 6] << 8 | b[p + i + 7] << 16;
        let tr = b[p + i + 8] | b[p + i + 9] << 8 | b[p + i + 10] << 16; if (tr & 0x800000) tr -= 1 << 24;
        recs.push(["baro", t_us, pr, tr]); i += 11;
      } else if (t === 3) {
        recs.push(["status", dv.getUint32(p + i + 1, true), dv.getUint16(p + i + 5, true), dv.getUint16(p + i + 7, true),
          dv.getUint16(p + i + 9, true), dv.getUint16(p + i + 11, true), dv.getUint16(p + i + 13, true)]); i += 16;
      } else if (t === 4) {
        recs.push(["event", dv.getUint32(p + i + 1, true), b[p + i + 5], dv.getUint16(p + i + 6, true)]); i += 8;
      } else throw new Error("unknown record type " + t + " at payload offset " + i);
    }
    return { hdr, recs };
  }

  function decode(b) {
    const dv = new DataView(b.buffer, b.byteOffset, b.byteLength);
    const flights = new Map(), problems = [];
    let last = null;
    for (let off = 0; off + PAGE <= b.length; off += PAGE) {
      let blank = true;
      for (let k = 0; k < PAGE; k++) if (b[off + k] !== 0xFF) { blank = false; break; }
      if (blank) continue;
      let r;
      try { r = parsePage(b, dv, off); }
      catch (e) { problems.push("page at 0x" + hex6(off) + ": " + e.message); continue; }
      let num = r.hdr.flight;
      if (!r.hdr.crc_ok) {
        problems.push("page at 0x" + hex6(off) + " (seq " + r.hdr.seq + "): CRC failed");
        if (last !== null) num = last;                   // its flight number can't be trusted: the one before it
      }
      last = num;
      if (!flights.has(num)) flights.set(num, { pages: [], records: [], recs: [] });
      const f = flights.get(num);
      f.pages.push(r.hdr);
      f.recs.push(r.recs);
    }
    for (const f of flights.values()) {
      dropStale(f, problems);
      // the header and end page that survived the stale check (an old one left in the slot mustn't count)
      for (const p of f.pages) if (p.info) {
        if (p.type === 1) { if (!f.header) f.header = p.info; } else f.end = p.info;
      }
      const all = []; for (const rs of f.recs) for (const x of rs) all.push(x);
      delete f.recs;
      f.records = continuousTimes(all);
    }
    return { flights, problems };
  }
  // pages left over from an older recording among this one's (drop_stale() in decode_log.py explains the rule):
  // where a sequence number repeats or goes back, the page followed by its own next number is the real one;
  // everything after the end page is old
  function dropStale(f, problems) {
    const pg = f.pages, keep = [];
    const msg = p => problems.push("page at 0x" + hex6(p.offset) + " (seq " + p.seq + "): left over from an older recording, skipped");
    const carriesOn = i => { for (let j = i + 1; j < pg.length; j++) if (pg[j].crc_ok) return pg[j].seq === pg[i].seq + 1; return true; };
    let ended = false;
    for (let i = 0; i < pg.length; i++) {
      const p = pg[i];
      if (!p.crc_ok) { keep.push(i); continue; }
      if (ended) { msg(p); continue; }
      const good = keep.filter(k => pg[k].crc_ok);
      if (good.length && p.seq <= pg[good[good.length - 1]].seq) {
        if (!carriesOn(i)) { msg(p); continue; }
        while (good.length && pg[good[good.length - 1]].seq >= p.seq) {
          const k = good.pop(); msg(pg[k]); keep.splice(keep.indexOf(k), 1);
        }
      }
      keep.push(i);
      ended = p.type === 3;
    }
    // the time backstop: a page whose time jumps over 1 s back or 10 s forward from the last one kept, with no
    // reset in between (a RESUMED event in it, a torn page just before it, or the first page flagged RESUMED), is old
    const keep2 = []; let lastT = null, prevOk = true, prevRes = false;
    for (const i of keep) {
      const p = pg[i], rs = f.recs[i];
      if (!p.crc_ok) { keep2.push(i); prevOk = false; continue; }
      let ts = rs.map(r => r[1]);
      if (!ts.length && p.type === 3 && p.info && p.info.t_end_us !== undefined) ts = [p.info.t_end_us];
      const res = (p.flags & 2) !== 0;
      if (ts.length && lastT !== null && prevOk && !(res && !prevRes) && !rs.some(r => r[0] === "event" && r[2] === EV_RESUMED)) {
        const step = ((ts[0] - lastT + 2 ** 31) % 2 ** 32 + 2 ** 32) % 2 ** 32 - 2 ** 31;
        if (step < -1000000 || step > 10000000) { msg(p); continue; }
      }
      if (ts.length) lastT = ts[ts.length - 1];
      prevOk = true; prevRes = res;
      keep2.push(i);
    }
    f.pages = keep2.map(i => pg[i]); f.recs = keep2.map(i => f.recs[i]);
  }

  // One time line in record order (see continuous_times() in decode_log.py): each step of the 32-bit microsecond
  // counter is read as a signed difference (a wrap goes forward, a record stamped a little early goes back a
  // little), and after a reset in flight (event 4, RESUMED: the counter restarted, or a step back of over a second
  // or forward of over 10 s: its RESUMED page was lost) the times carry on from the last time before it.
  const EV_RESUMED = 4;
  function continuousTimes(recs) {
    let prev = null, now = 0;
    return recs.map((r, k) => {
      const t = r[1];
      if (r[0] === "event" && r[2] === EV_RESUMED) prev = null;
      let step = prev === null ? null : ((t - prev + 2 ** 31) % 2 ** 32 + 2 ** 32) % 2 ** 32 - 2 ** 31;
      if (step !== null && (step < -1000000 || step > 10000000)) step = null;
      if (step === null) now = k ? now + t : t;
      else now += step;
      prev = t;
      const c = r.slice(); c[1] = now; return c;
    });
  }
  const sec = t => t / 1e6;      // a record's time (already continuous) in seconds

  // sample time for every IMU sample, and the rate (see imu_timeline() in decode_log.py for the method)
  // (worked out once per recording: the summary, the CSVs and the Burnout files all use it)
  function imuTimeline(f) {
    if (!f._imu) Object.defineProperty(f, "_imu", { value: imuTimelineOf(f), enumerable: false });
    return f._imu;
  }
  function imuTimelineOf(f) {
    const pts = [];
    let idx = -1;
    for (const r of f.records) if (r[0] === "imu" && r[2].length) { idx += r[2].length; pts.push([idx, sec(r[1]), r[2]]); }
    if (pts.length < 3 || pts[pts.length - 1][1] === pts[0][1]) { const out = []; for (const p of pts) for (const s of p[2]) out.push([p[1], s]); out.rate = null; return out; }
    const nominal = (pts[pts.length - 1][0] - pts[0][0]) / (pts[pts.length - 1][1] - pts[0][1]);
    const segs = []; let cur = [pts[0]];
    for (const p of pts.slice(1)) {
      const q = cur[cur.length - 1];
      if ((p[1] - q[1]) - (p[0] - q[0]) / nominal > 0.010) { segs.push(cur); cur = []; }   // only ahead: see decode_log.py
      cur.push(p);
    }
    segs.push(cur);
    // one rate for the whole recording, fitted through every segment at once, each with its own offset
    const mean = (seg, j) => { let m = 0; for (const p of seg) m += p[j]; return m / seg.length; };
    let sxx = 0, sxy = 0;
    for (const seg of segs) if (seg.length >= 2) {
      const mx = mean(seg, 0), my = mean(seg, 1);
      for (const p of seg) { sxx += (p[0] - mx) ** 2; sxy += (p[0] - mx) * (p[1] - my); }
    }
    const b = sxx ? sxy / sxx : 1 / nominal, out = [];
    for (const seg of segs) {
      let a = mean(seg, 1) - b * mean(seg, 0);
      let m = Infinity; for (const p of seg) m = Math.min(m, p[1] - (a + b * p[0]));
      a += m;                                            // down to the lower envelope
      let i = seg[0][0] - seg[0][2].length + 1;
      for (const p of seg) for (const s of p[2]) { out.push([a + b * i, s]); i++; }
    }
    out.rate = 1 / b;
    return out;
  }

  const maxOf = (arr, lo, hi) => { let m = -Infinity; for (let i = lo; i < hi; i++) if (arr[i] > m) m = arr[i]; return m; };
  const minOf = (arr, lo, hi) => { let m = Infinity; for (let i = lo; i < hi; i++) if (arr[i] < m) m = arr[i]; return m; };

  const P_MIN_RAW = 30000 * 64, P_MAX_RAW = 110000 * 64;   // main.c: barometer readings outside 30-110 kPa are bad
  const psum = (arr, lo, hi) => { let s = 0; for (let i = lo; i < hi; i++) s += arr[i]; return s; };
  // the start on the record time line, in us: the trigger event, else the header's trigger time (trigger_time())
  function triggerTime(f) {
    let t = null;
    for (const r of f.records) if (r[0] === "event" && (r[2] === 1 || r[2] === 3)) { t = r[1]; break; }
    const h = f.header || {};
    if (t === null && h.trig_t_us && f.records.length) {
      const t0 = f.records[0][1];
      t = t0 + (((h.trig_t_us - t0 + 2 ** 31) % 2 ** 32 + 2 ** 32) % 2 ** 32 - 2 ** 31);
    }
    return t;
  }
  const isBench = f => f.records.some(r => r[0] === "event" && r[2] === 3) || (f.header || {}).source === 3;
  function noNumbersWhy(f) {
    if (triggerTime(f) === null) return "No trigger in this recording.";
    if (!f.records.some(r => r[0] === "imu" && r[2].length)) return "No accelerometer data in this recording.";
    return "No usable barometer readings in this recording.";
  }
  // a time from the trigger as "T+1.2 s" / "T-0.7 s" (T() in decode_log.py)
  const T = (x, d = 1) => { const s = pyFixed(Math.abs(x), d); return "T" + (x < 0 && +s !== 0 ? "-" : "+") + s + " s"; };

  // the same numbers as flight_numbers() in decode_log.py, worked out the same way
  function flightNumbers(f) {
    const tt = triggerTime(f);
    if (tt === null) return null;
    const trig = sec(tt);
    const rows = imuTimeline(f);
    if (!rows.length) return null;
    const t = rows.map(r => r[0] - trig);
    const mag = rows.map(([, s]) => Math.sqrt(s[0] * s[0] + s[1] * s[1] + s[2] * s[2]) * ACC_G_PER_LSB);
    const nose = recordingAxes(f), sg = nose[2][0] === "-" ? -1 : 1, ix = "xyz".indexOf(nose[2][nose[2].length - 1]);
    const axial = rows.map(([, s]) => sg * s[ix] * ACC_G_PER_LSB);
    let i0 = t.findIndex(x => x >= 0); if (i0 < 0) i0 = 0;
    const nFirst = Math.min(20, axial.length - i0);
    const byAxis = psum(axial, i0, i0 + nFirst) / Math.max(1, nFirst) >= 1.5;
    let j = i0, k = i0, burnCut;
    if (byAxis) {
      while (j > 0 && axial[j - 1] >= 1.5) j--;
      while (k < t.length - 20 && psum(axial, k + 1, k + 21) / 20 >= 0) k++;
      burnCut = k >= t.length - 20;
    } else {
      while (j > 0 && mag[j - 1] >= 3.0) j--;
      while (k < t.length - 1 && (mag[k + 1] >= 3.0 || (k + 50 < t.length && maxOf(mag, k + 1, k + 50) >= 3.0))) k++;
      burnCut = k >= t.length - 1;
    }
    const br = f.records.filter(r => r[0] === "baro" && r[2] >= P_MIN_RAW && r[2] <= P_MAX_RAW);
    if (!br.length) return null;
    const tb = br.map(r => sec(r[1]) - trig);
    const alt = br.map(r => 44330.77 * (1 - Math.pow(r[2] / 64.0 / 101325, 0.190263)));
    // the ground: the pad altitude the firmware stored (v7), else the barometer before the start (a barometer
    // start fires 10 m up, so without v7's pad altitude its apogee is only "above the start point"); a stored pad
    // altitude more than 30 m from the barometer before the start isn't believed
    const h = f.header || {};
    let pad = alt.filter((a, i) => tb[i] < -0.1); if (!pad.length) pad = alt.slice(0, 20);
    let p0 = psum(pad, 0, pad.length) / pad.length, aboveStart = h.source === 2;
    if (h.pad_alt_m !== undefined && Math.abs(h.pad_alt_m - p0) <= 30.0) { p0 = h.pad_alt_m; aboveStart = false; }
    const agl = alt.map(a => a - p0), nb = agl.length;
    const med = agl.map((a, i) => i === 0 || i === nb - 1 ? a : [agl[i - 1], a, agl[i + 1]].sort((x, y) => x - y)[1]);
    let b0 = tb.findIndex(x => x >= 0); if (b0 < 0) b0 = 0;
    let b1 = nb, top = -1e30;
    for (let i = b0; i < nb - 300; i++) {
      top = Math.max(top, med[i]);
      if (tb[i] >= 1.0 && top - agl[i] > 5.0 && maxOf(agl, i, i + 300) - minOf(agl, i, i + 300) < 1.0) { b1 = i; break; }
    }
    const lo = b1 > b0 ? b0 : 0, hi = b1 > b0 ? b1 : nb;
    let ia = lo; for (let i = lo + 1; i < hi; i++) if (med[i] > med[ia]) ia = i;
    const n = { apogee: med[ia], t_apogee: tb[ia], boost_g: maxOf(mag, 0, k + 1), burn: t[k] - t[j], burn_by_axis: byAxis,
                eject_g: null, t_eject: null, clipped: false, descent: null, t_land: null, above_start: aboveStart,
                burn_cut: burnCut, climbing_at_end: b1 === nb && ia >= nb - 50,
                baro_end: t[t.length - 1] - tb[nb - 1] > 2.0 ? tb[nb - 1] : null };
    let land = null;
    if (!n.climbing_at_end)
      for (let i = ia; i < nb - 300; i++) if (maxOf(agl, i, i + 300) - minOf(agl, i, i + 300) < 1.0) { land = i; break; }
    if (land !== null && land - ia > 200) n.t_land = tb[land];
    const end = n.t_land === null ? tb[ia] + 10 : Math.min(tb[ia] + 10, n.t_land - 1.0);
    const win = []; if (!n.climbing_at_end && !burnCut) for (let i = k + 1; i < t.length; i++) if (t[i] < end) win.push(i);
    if (win.length) {
      let ie = win[0]; for (const i of win) if (mag[i] > mag[ie]) ie = i;
      if (mag[ie] >= 3.0) {
        n.eject_g = mag[ie]; n.t_eject = t[ie];
        n.clipped = win.some(i => Math.max(Math.abs(rows[i][1][0]), Math.abs(rows[i][1][1]), Math.abs(rows[i][1][2])) >= 32760);
      }
    }
    if (n.t_land !== null) {
      const t0 = n.t_eject !== null ? n.t_eject + 2.0 : tb[ia] + Math.max(1.0, 0.4 * (n.t_land - tb[ia])), xs = [], ys = [];
      for (let i = ia; i < land; i++) if (t0 <= tb[i] && tb[i] <= n.t_land - 0.5) { xs.push(tb[i]); ys.push(agl[i]); }
      if (xs.length >= 50) {
        const mx = psum(xs, 0, xs.length) / xs.length, my = psum(ys, 0, ys.length) / ys.length;
        let sxx = 0, sxy = 0;
        for (let i = 0; i < xs.length; i++) { sxx += (xs[i] - mx) ** 2; sxy += (xs[i] - mx) * (ys[i] - my); }
        n.descent = sxx ? -sxy / sxx : null;
      }
    }
    let spin = 0;
    for (let i = 0; i < rows.length; i++) if (t[i] >= 0 && t[i] <= tb[ia]) {
      const s = rows[i][1]; spin = Math.max(spin, Math.sqrt(s[3] * s[3] + s[4] * s[4] + s[5] * s[5]));
    }
    n.spin = spin * GYR_DPS_PER_LSB;
    const st = f.records.filter(r => r[0] === "status");
    // a loop, not Math.min(...list): spreading a long list (a long recording's status records) overflows the stack
    if (st.length) { let lo = Infinity, hi = -Infinity; for (const r of st) { lo = Math.min(lo, r[2]); hi = Math.max(hi, r[2]); } n.batt = [lo / 1000, hi / 1000]; }
    else n.batt = null;
    return n;
  }

  // dropped pages and IMU overruns from before each reset (the end page only counts since the last one); the
  // overrun count runs from power-up, so only its rise over the stretch counts (counts_before_resets())
  function countsBeforeResets(f) {
    let d = 0, o = 0, first = null, last = null;
    for (const r of f.records) {
      if (r[0] === "status") { if (first === null) first = r; last = r; }
      else if (r[0] === "event" && r[2] === EV_RESUMED && last !== null) {
        o += ((last[4] - first[4]) % 65536 + 65536) % 65536; d += last[5]; first = last = null;
      }
    }
    return [d, o];
  }

  function logOk(f) {
    const good = f.pages.filter(p => p.crc_ok);
    const seqs = good.map(p => p.seq), types = good.map(p => p.type), e = f.end || {};   // flash order
    const problems = [], bad = f.pages.length - good.length;
    if (bad) problems.push(bad + " page" + (bad > 1 ? "s" : "") + " failed the CRC (data missing)");
    for (let i = 1; i < seqs.length; i++) if (seqs[i] !== seqs[i - 1] + 1) { problems.push("sequence gaps"); break; }
    if (!types.includes(1)) problems.push("no header page");
    if (!types.includes(3)) problems.push("no end page (power lost?)");
    const [d0, o0] = countsBeforeResets(f);
    const d = (e.dropped_pages || 0) + d0, fe = e.flash_errors || 0, o = (e.imu_overruns || 0) + o0;
    if (d || fe || o) problems.push("dropped " + d + ", flash errors " + fe + ", overruns " + o);
    return problems;
  }

  // numbers as Python's %.Nf writes them (pyFixed, below: ties round half to even, as Python does)
  const fx = (v, d) => pyFixed(v, d);

  // firmware v6+: what the shadow flight logic and Kalman filter decided, in one line (null before v6);
  // the same text as decode_log.py's shadow_line()
  const NOFIRE_WHY = { 1: "after an unexpected reset", 2: "below 30 m", 3: "landed before the fire delay ran out" };
  const SAFE_WHY = { 1: "launch before it was ready", 2: "barometer gap in flight", 3: "a sensor failed its check at boot",
                     4: "accelerometer gap in flight", 5: "barometer stuck in flight",
                     6: "no apogee call in time (a flight below 30 m)", 7: "no burnout in time" };
  const FL_STATES = ["INIT", "PAD", "BOOST", "COAST", "DESCENT", "LANDED", "SAFE"];
  // a height event's arg in metres: int16 decimetres in v6, uint16 from v7 (logfmt.h)
  const dmM = (a, fw) => (fw >= 7 || a < 32768 ? a : a - 65536) / 10;
  function shadowLine(f) {
    const ev = f.records.filter(r => r[0] === "event").map(r => [r[1], r[2], r[3]]);
    if (!ev.some(e => e[1] >= 5)) return null;
    const fw = (f.header || {}).fw_version !== undefined ? f.header.fw_version : 7;   // no header: the newest
    const tt = triggerTime(f), t0 = tt !== null ? tt : ev[0][0];
    const Ts = t => T((t - t0) / 1e6);
    const dm = a => dmM(a, fw);
    const got = {}; for (const e of ev) if (!(e[1] in got)) got[e[1]] = [e[0], e[2]];
    for (const e of ev) if (e[1] === 8) got[8] = [e[0], e[2]];        // the last burnout: a chuff logs one before it
    const parts = [];
    if (got[5] && got[5][1] === 0 && !got[6]) parts.push("not ready at the start (it needs 2 s still and nose-up first)");
    else if (got[5] && got[5][1] === 6 && !got[13]) parts.push("had given up before the recording started (the reason wasn't kept)");
    else if (!got[7] && !got[13]) parts.push("ready, no launch seen");
    if (got[7]) parts.push("launch " + Ts(got[7][0] - got[7][1] * 1000));
    if (got[8]) parts.push("burnout " + Ts(got[8][0] - got[8][1] * 1000));
    if (got[9]) parts.push("apogee " + Ts(got[9][0]) + " at " + fx(dm(got[9][1]), 1) + " m");
    if (got[14]) parts.push("Kalman apogee " + Ts(got[14][0]) + " at " + fx(dm(got[14][1]), 1) + " m");
    if (got[10]) parts.push("would fire " + Ts(got[10][0]));
    if (got[11]) parts.push("would not fire: " + (NOFIRE_WHY[got[11][1]] || "?"));
    if (got[12]) parts.push("landed " + Ts(got[12][0]));
    if (got[13]) parts.push("gave up: " + (SAFE_WHY[got[13][1]] || "?"));
    return parts.join("; ");
  }

  function flightSummary(f, boardName) {
    const n = flightNumbers(f), problems = logOk(f), h = f.header || {}, L = [];
    const bench = isBench(f);
    const resets = f.records.filter(r => r[0] === "event" && r[2] === EV_RESUMED).map(r => [r[1], r[3]]);
    if (bench) {
      L.push("Bench recording (started from the PC), " + fx((f.records[f.records.length - 1][1] - f.records[0][1]) / 1e6, 0) + " s");
      if (n && n.batt) L.push("Battery     " + fx(n.batt[0], 2) + "-" + fx(n.batt[1], 2) + " V");
    } else if (n) {
      if (n.climbing_at_end)
        L.push("Apogee      at least " + fx(n.apogee, 1) + " m" + (n.above_start ? " above the start point" : "") +
               " (the recording ended while still climbing, " + T(n.t_apogee) + ")");
      else
        L.push("Apogee      " + fx(n.apogee, 1) + " m" + (n.above_start ? " above the start point (barometer start, about 10 m up)" : "") +
               " at " + T(n.t_apogee));
      let acc = fx(n.boost_g, 1) + " g during boost";
      if (n.eject_g) acc += ", " + (n.clipped ? ">" : "") + fx(n.eject_g, 0) + " g at ejection (" + T(n.t_eject) + ")" +
                            (n.clipped ? ", sensor limit reached" : "");
      L.push("Max accel   " + acc);
      if (n.burn_cut) L.push("Burn        at least " + fx(n.burn, 2) + " s (the recording ended during the burn)");
      else L.push("Burn        " + fx(n.burn, 2) + " s " + (n.burn_by_axis ? "until thrust ended" : "above 3 g"));
      if (n.t_land) L.push(n.descent !== null ? "Descent     " + fx(n.descent, 1) + " m/s, landed " + T(n.t_land, 0)
                                              : "Landed      " + T(n.t_land, 0));
      L.push("Max spin    " + fx(n.spin, 0) + " deg/s on the way up");
      if (n.batt) L.push("Battery     " + fx(n.batt[0], 2) + "-" + fx(n.batt[1], 2) + " V");
      if (n.baro_end !== null) L.push("Barometer   no usable readings after " + T(n.baro_end) + ": the heights above come from before that");
    } else L.push(noNumbersWhy(f));
    if (resets.length) {
      const tt = triggerTime(f), t0 = tt !== null ? tt : resets[0][0];
      // RESUMED's argument: the reset flags >> 16; bit 13 a watchdog reset (about 8 s before the board is back)
      L.push("Reset       the board reset " + resets.length + " time" + (resets.length > 1 ? "s" : "") + " during the recording and carried on: " +
             resets.map(([t, a]) => "at " + T((t - t0) / 1e6) + " (" + (a & 0x2000 ? "watchdog, about 8 s missing" : "under 1 s missing") + ")").join(", "));
    }
    const sh = shadowLine(f);
    if (sh) L.push("Shadow      " + sh);
    L.push("Log         " + (problems.length ? problems.join("; ") : "OK") + " (" + f.pages.length + " pages)");
    if ((h.build_flags || 0) & BUILD_TEST) L.push("Build       TEST BUILD (tests/flighttest.c): not flight firmware");
    L.push("Board       " + (boardName || "unnamed") + (h.uid ? " (ID " + h.uid + ")" : "") + ", firmware v" +
           (h.fw_version !== undefined ? h.fw_version : "?"));
    return L;
  }

  // the whole _summary.txt for one slot's download (one block per flight number found in it)
  function slotSummary(bytes, stamp, slot, boardName, decoded) {
    const { flights, problems } = decoded || decode(bytes);
    const out = [], nums = [...flights.keys()].sort((a, b) => a - b);
    if (!nums.length) return { text: "TinyFC recording " + stamp + ", slot " + slot + "\n\nNo readable recording in the data.\n", ok: false, lines: [] };
    let ok = nums.length === 1 && !problems.length, lines = [];
    for (const num of nums) {
      const f = flights.get(num);
      const L = flightSummary(f, boardName);
      if (logOk(f).length) ok = false;
      lines = lines.concat(L);
      out.push("TinyFC recording " + stamp + ", slot " + slot + (nums.length > 1 ? ", flight " + num : "") + "\n\n" + L.join("\n") + "\n");
    }
    if (problems.length) out.push("\nProblems:\n" + problems.slice(0, 20).join("\n") + "\n");
    const bench = [...flights.values()].some(isBench);
    return { text: out.join("\n"), ok, lines, bench, problems };
  }

  // ---- files, exactly as decode_log.py's write_csvs() and write_burnout() write them (tinyfc.py's layout)

  // Python's "%.<d>f": the exact value of the double, rounded half to even, and a minus sign kept on -0.
  // toFixed() rounds exact ties up instead; ties happen (a pressure ending in .0625 Pa at 3 decimals), so
  // they're redone digit by digit from the exact decimal expansion.
  function pyFixed(x, d) {
    if (Object.is(x, -0)) return "-" + (0).toFixed(d);
    const y = Math.abs(x) * 10 ** d;
    if (y - Math.floor(y) !== 0.5) return x.toFixed(d);
    const exact = Math.abs(x).toFixed(100), dot = exact.indexOf(".");      // every digit of this double
    const keep = exact.slice(0, dot + 1 + d), rest = exact.slice(dot + 1 + d);
    const cmp = rest[0] > "5" ? 1 : rest[0] < "5" ? -1 : /[1-9]/.test(rest.slice(1)) ? 1 : 0;
    const digits = keep.replace(".", ""), last = +digits[digits.length - 1];
    let n = BigInt(digits);
    if (cmp > 0 || (cmp === 0 && last % 2 === 1)) n += 1n;
    let t = n.toString().padStart(d + 1, "0");
    t = d ? t.slice(0, t.length - d) + "." + t.slice(t.length - d) : t;
    return (x < 0 ? "-" : "") + t;
  }
  // Python's str() of a float (shortest round trip, like JS, but "4.0" not "4")
  const pyFloat = x => Number.isInteger(x) ? x.toFixed(1) : String(x);
  const CRLF = "\r\n";                          // Python's csv module ends lines this way
  const EVENT_NAMES = { 1: "launch_trigger", 2: "end", 3: "bench_trigger", 4: "resumed",
    5: "fl_state", 6: "fl_pad", 7: "fl_launch", 8: "fl_burnout", 9: "fl_apogee", 10: "fl_fire",
    11: "fl_nofire", 12: "fl_landed", 13: "fl_safe", 14: "kf_apogee" };
  const PAGE_TYPES = { 1: "header", 2: "data", 3: "end" };

  // events.csv's decoded value (event_value() in decode_log.py)
  function eventValue(code, arg, t, fw) {
    if (code === 9 || code === 10 || code === 14) return fx(dmM(arg, fw), 1) + " m";
    if (code === 7 || code === 8) return "at t=" + pyFixed(sec(t - arg * 1000), 6) + " s";
    if (code === 11) return NOFIRE_WHY[arg] || "?";
    if (code === 13) return SAFE_WHY[arg] || "?";
    if (code === 5) return FL_STATES[arg] || "?";
    return "";
  }

  function csvFiles(f) {
    const out = {}, fw = (f.header || {}).fw_version !== undefined ? f.header.fw_version : 7;
    let L = ["t_s,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps,ax,ay,az,gx,gy,gz"];
    for (const [t, s] of imuTimeline(f))
      L.push(pyFixed(t, 6) + "," + s.slice(0, 3).map(v => pyFixed(v * ACC_G_PER_LSB, 5)).join(",") + "," +
             s.slice(3).map(v => pyFixed(v * GYR_DPS_PER_LSB, 3)).join(",") + "," + s.join(","));
    out["imu.csv"] = L.join(CRLF) + CRLF;
    L = ["t_s,pressure_pa,temp_c,p_raw,t_raw"];
    for (const r of f.records) if (r[0] === "baro")
      L.push(pyFixed(sec(r[1]), 6) + "," + pyFixed(r[2] / 64, 3) + "," + pyFixed(r[3] / 65536, 4) + "," + r[2] + "," + r[3]);
    out["baro.csv"] = L.join(CRLF) + CRLF;
    L = ["t_s,batt_v,vdda_v,imu_overruns,dropped_pages,flags"];
    for (const r of f.records) if (r[0] === "status")
      L.push(pyFixed(sec(r[1]), 6) + "," + pyFloat(r[2] / 1000) + "," + pyFloat(r[3] / 1000) + "," + r[4] + "," + r[5] + "," + r[6]);
    out["status.csv"] = L.join(CRLF) + CRLF;
    L = ["t_s,code,name,arg,value"];
    for (const r of f.records) if (r[0] === "event")
      L.push(pyFixed(sec(r[1]), 6) + "," + r[2] + "," + (EVENT_NAMES[r[2]] || "?") + "," + r[3] + "," + eventValue(r[2], r[3], r[1], fw));
    out["events.csv"] = L.join(CRLF) + CRLF;
    L = ["offset,seq,type,flags,used,crc_ok"];
    for (const p of f.pages) L.push("0x" + hex6(p.offset) + "," + p.seq + "," + (PAGE_TYPES[p.type] || p.type) + "," + p.flags + "," + p.used + "," + (p.crc_ok ? "True" : "False"));
    out["pages.csv"] = L.join(CRLF) + CRLF;
    return out;
  }

  // a Burnout (rocket-data-visualizer) flight folder: IMU in the rocket frame (+z to the nose), m/s2 and rad/s
  const G = 9.80665;
  const COSMIC_CARGO = { diameter_mm: 24.8, length_mm: 424, nose_mm: 73, payload_mm: 81, coupler_mm: 10,
    fins: 3, fin_root_mm: 70, fin_tip_mm: 35, fin_span_mm: 45, fin_sweep_mm: 35 };
  // axes: the mounting to use if the recording doesn't carry its own (before v6); one that does always uses it
  function burnoutFiles(f, axes, id, title, notes) {
    axes = recordingAxes(f, axes);
    const m = axes.map(a => [a[0] === "-" ? -1 : 1, "xyz".indexOf(a[a.length - 1])]);
    const ka = ACC_G_PER_LSB * G, kg = GYR_DPS_PER_LSB * Math.PI / 180, out = {};
    let L = ["t_s,ax,ay,az,gx,gy,gz"];
    const rows = imuTimeline(f);
    for (const [t, s] of rows)
      // (sg * raw || 0): in Python that product is an integer, so a negated 0 stays 0, never -0
      L.push(pyFixed(t, 6) + "," + m.map(([sg, i]) => pyFixed((sg * s[i] || 0) * ka, 4)).join(",") + "," + m.map(([sg, i]) => pyFixed((sg * s[3 + i] || 0) * kg, 5)).join(","));
    out["imu.csv"] = L.join("\n") + "\n";
    L = ["t_s,pressure_pa,temp_c"];
    for (const r of f.records) if (r[0] === "baro") L.push(pyFixed(sec(r[1]), 6) + "," + pyFixed(r[2] / 64, 3) + "," + pyFixed(r[3] / 65536, 3));
    out["baro.csv"] = L.join("\n") + "\n";
    L = ["t_s,event,value,gate_driven"];
    for (const r of f.records) if (r[0] === "event" && (r[2] === 1 || r[2] === 3)) L.push(pyFixed(sec(r[1]), 6) + ",launch,,");
    out["events.csv"] = L.join("\n") + "\n";
    out["meta.json"] = JSON.stringify({ id, title,
      subtitle: "TinyFC Rev A logger: IMU " + pyFixed(rows.rate || 0, 0) + " Hz (+/-32 g, +/-4000 dps), barometer 100 Hz",
      rocket: COSMIC_CARGO,
      notes: ["IMU axes mapped to the rocket frame as x,y,z = " + axes.join(",") + " (chip axes).",
              "About 0.5 s of data from before the start is kept."].concat(notes || []) }, null, 2);
    return out;
  }

  // everything Export saves for one slot, as [path, text or bytes]: the .bin, the summary, <stem>_csv/ and
  // <stem>_burnout/ (one set per flight number; more than one only if pages are corrupted)
  function exportFiles(bytes, stem, stamp, slot, boardName, axes, notes) {
    const dec = decode(bytes), { flights } = dec, sum = slotSummary(bytes, stamp, slot, boardName, dec), files = [];
    files.push([stem + ".bin", bytes], [stem + "_summary.txt", sum.text.replace(/\n/g, "\r\n")]);
    for (const [num, f] of [...flights.entries()].sort((a, b) => a[0] - b[0])) {
      const st = stem + (flights.size === 1 ? "" : "_flight" + num);
      for (const [n, t] of Object.entries(csvFiles(f))) files.push([st + "_csv/" + n, t]);
      const bid = st + "_burnout";
      // a recording that carries its mounting (v6+) uses it: the board's current one, and its note, don't apply
      const h = f.header || {}, own = h.mount !== undefined;
      const fnotes = !own ? notes : mountAxes(h.mount) ? [] :
        ["The mounting wasn't set on the board when this was recorded, so the firmware used the sled's (+y,-z,-x), and so does this."];
      for (const [n, t] of Object.entries(burnoutFiles(f, axes, bid, "TinyFC " + (boardName || "unnamed board") + ", " + stamp + ", slot " + slot, fnotes)))
        files.push([bid + "/" + n, t]);
    }
    return { files, sum };
  }

  const api = { decode, flightSummary, slotSummary, csvFiles, burnoutFiles, exportFiles, pyFixed, mountAxes };
  if (typeof module !== "undefined") module.exports = api; else root.TinyDecode = api;
})(this);
