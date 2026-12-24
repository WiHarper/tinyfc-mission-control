// TinyFC log decoder and flight summary: a line-by-line port of decode() and flight_summary() in
// firmware/logger/tools/decode_log.py. Keep the two in step; test_decode.js checks this one against the
// _summary.txt files the Python version wrote.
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
    const d = { fw_version: dv.getUint16(o, true) };
    if (used >= 62) d.uid = [0, 4, 8].map(k => hex8(dv.getUint32(o + 46 + k, true))).join("-");
    return d;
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
    let i = 0;
    while (i < used) {
      const t = b[p + i];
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
    for (let off = 0; off + PAGE <= b.length; off += PAGE) {
      let blank = true;
      for (let k = 0; k < PAGE; k++) if (b[off + k] !== 0xFF) { blank = false; break; }
      if (blank) continue;
      let r;
      try { r = parsePage(b, dv, off); }
      catch (e) { problems.push("page at 0x" + hex6(off) + ": " + e.message); continue; }
      if (!r.hdr.crc_ok) problems.push("page at 0x" + hex6(off) + " (seq " + r.hdr.seq + "): CRC failed");
      if (!flights.has(r.hdr.flight)) flights.set(r.hdr.flight, { pages: [], records: [] });
      const f = flights.get(r.hdr.flight);
      if (r.hdr.info) f[r.hdr.type === 1 ? "header" : "end"] = r.hdr.info;
      f.pages.push(r.hdr);
      for (const x of r.recs) f.records.push(x);
    }
    for (const f of flights.values()) f.records = continuousTimes(f.records);
    return { flights, problems };
  }

  // One time line in record order (see continuous_times() in decode_log.py): the 32-bit microsecond counter is
  // unwrapped once for all records together, and after a reset in flight (event 4, RESUMED: the counter restarted)
  // the times carry on from the last time before it.
  const EV_RESUMED = 4;
  function continuousTimes(recs) {
    let hi = 0, prev = null, offset = 0, last = 0;
    return recs.map(r => {
      const t = r[1];
      if (r[0] === "event" && r[2] === EV_RESUMED) { offset = last; hi = 0; prev = null; }
      if (prev !== null && t < prev && prev - t > 0x80000000) hi += 2 ** 32;
      prev = t;
      last = offset + hi + t;
      const c = r.slice(); c[1] = last; return c;
    });
  }

  function unwrap() {            // 32-bit microsecond counter -> seconds, unwrapped
    let last = null, hi = 0;
    return t => {
      if (last !== null && t < last && last - t > 0x80000000) hi += 2 ** 32;
      last = t;
      return (hi + t) / 1e6;
    };
  }

  // sample time for every IMU sample (see imu_timeline() in decode_log.py for the method)
  function imuTimeline(f) {
    const uw = unwrap(), pts = [];
    let idx = -1;
    for (const r of f.records) if (r[0] === "imu") { idx += r[2].length; pts.push([idx, uw(r[1]), r[2]]); }
    if (pts.length < 3) { const out = []; for (const p of pts) for (const s of p[2]) out.push([p[1], s]); return out; }
    const nominal = (pts[pts.length - 1][0] - pts[0][0]) / (pts[pts.length - 1][1] - pts[0][1]);
    const segs = []; let cur = [pts[0]];
    for (const p of pts.slice(1)) {
      const q = cur[cur.length - 1];
      if (Math.abs((p[1] - q[1]) - (p[0] - q[0]) / nominal) > 0.020) { segs.push(cur); cur = []; }
      cur.push(p);
    }
    segs.push(cur);
    const out = [];
    for (const seg of segs) {
      const n = seg.length; let a, b;
      if (n >= 2) {
        let mx = 0, my = 0; for (const p of seg) { mx += p[0]; my += p[1]; } mx /= n; my /= n;
        let sxx = 0, sxy = 0; for (const p of seg) { sxx += (p[0] - mx) ** 2; sxy += (p[0] - mx) * (p[1] - my); }
        b = sxx ? sxy / sxx : 1 / nominal;
        a = my - b * mx;
        let m = Infinity; for (const p of seg) m = Math.min(m, p[1] - (a + b * p[0]));
        a += m;
      } else { b = 1 / nominal; a = seg[0][1] - b * seg[0][0]; }
      let i = seg[0][0] - seg[0][2].length + 1;
      for (const p of seg) for (const s of p[2]) { out.push([a + b * i, s]); i++; }
    }
    return out;
  }

  const maxOf = (arr, lo, hi) => { let m = -Infinity; for (let i = lo; i < hi; i++) if (arr[i] > m) m = arr[i]; return m; };
  const minOf = (arr, lo, hi) => { let m = Infinity; for (let i = lo; i < hi; i++) if (arr[i] < m) m = arr[i]; return m; };

  function flightNumbers(f) {
    const uw0 = unwrap();
    let trig = null;
    for (const r of f.records) if (r[0] === "event") { const t = uw0(r[1]); if (trig === null && (r[2] === 1 || r[2] === 3)) trig = t; }
    if (trig === null) return null;
    const rows = imuTimeline(f);
    if (!rows.length) return null;
    const t = rows.map(r => r[0] - trig);
    const mag = rows.map(([, s]) => Math.sqrt(s[0] * s[0] + s[1] * s[1] + s[2] * s[2]) * ACC_G_PER_LSB);
    let i0 = t.findIndex(x => x >= 0); if (i0 < 0) i0 = 0;
    let k = i0;                    // end of boost: |a| stays below 3 g for 50 samples
    while (k < t.length - 1 && (mag[k + 1] >= 3.0 || (k + 50 < t.length && maxOf(mag, k + 1, k + 50) >= 3.0))) k++;
    const br = f.records.filter(r => r[0] === "baro");
    if (!br.length) return null;
    const uw = unwrap();
    const tb = br.map(r => uw(r[1]) - trig);
    const alt = br.map(r => 44330.77 * (1 - Math.pow(r[2] / 64.0 / 101325, 0.190263)));
    let pad = alt.filter((a, i) => tb[i] < -0.1); if (!pad.length) pad = alt.slice(0, 20);
    const p0 = pad.reduce((x, y) => x + y, 0) / pad.length;
    const agl = alt.map(a => a - p0);
    let ia = 0; for (let i = 1; i < agl.length; i++) if (agl[i] > agl[ia]) ia = i;
    const n = { apogee: agl[ia], t_apogee: tb[ia], boost_g: maxOf(mag, 0, k + 1), eject_g: null, t_eject: null,
                clipped: false, descent: null, t_land: null };
    let j = i0; while (j > 0 && mag[j - 1] >= 3.0) j--;
    n.burn = t[k] - t[j];
    const win = []; for (let i = k + 1; i < t.length; i++) if (t[i] < tb[ia] + 10) win.push(i);
    if (win.length) {
      let ie = win[0]; for (const i of win) if (mag[i] > mag[ie]) ie = i;
      n.eject_g = mag[ie]; n.t_eject = t[ie];
      n.clipped = win.some(i => Math.max(Math.abs(rows[i][1][0]), Math.abs(rows[i][1][1]), Math.abs(rows[i][1][2])) >= 32760);
    }
    let land = null;
    for (let i = ia; i < tb.length - 300; i++) if (maxOf(agl, i, i + 300) - minOf(agl, i, i + 300) < 1.0) { land = i; break; }
    if (land !== null && land - ia > 200) {
      n.t_land = tb[land];
      const a0 = ia + 100, a1 = land - 50;
      if (a1 > a0) n.descent = -(agl[a1] - agl[a0]) / (tb[a1] - tb[a0]);
    }
    let spin = 0; for (const [, s] of rows) spin = Math.max(spin, Math.abs(s[3]), Math.abs(s[4]), Math.abs(s[5]));
    n.spin = spin * GYR_DPS_PER_LSB;
    const st = f.records.filter(r => r[0] === "status");
    n.batt = st.length ? [Math.min(...st.map(r => r[2])) / 1000, Math.max(...st.map(r => r[2])) / 1000] : null;
    return n;
  }

  function logOk(f) {
    const seqs = f.pages.map(p => p.seq).sort((a, b) => a - b), types = f.pages.map(p => p.type), e = f.end || {};
    const problems = [];
    for (let i = 1; i < seqs.length; i++) if (seqs[i] !== seqs[i - 1] + 1) { problems.push("sequence gaps"); break; }
    if (!types.includes(1)) problems.push("no header page");
    if (!types.includes(3)) problems.push("no end page (power lost?)");
    if (e.pages !== undefined && (e.dropped_pages || e.flash_errors || e.imu_overruns))
      problems.push("dropped " + e.dropped_pages + ", flash errors " + e.flash_errors + ", overruns " + e.imu_overruns);
    return problems;
  }

  // Python's %.Nf rounds the exact binary value half-to-even; toFixed rounds the exact value too, so they agree
  const fx = (v, d) => v.toFixed(d);

  // firmware v6: what the shadow flight logic and Kalman filter decided, in one line (null before v6);
  // the same text as decode_log.py's shadow_line()
  const NOFIRE_WHY = { 1: "after an unexpected reset", 2: "below 30 m" };
  const SAFE_WHY = { 1: "launch before it was ready", 2: "barometer gap in flight", 3: "a sensor failed its check at boot" };
  function shadowLine(f) {
    const ev = f.records.filter(r => r[0] === "event").map(r => [r[1], r[2], r[3]]);
    if (!ev.some(e => e[1] >= 5)) return null;
    const tr = ev.find(e => e[1] === 1 || e[1] === 3), t0 = tr ? tr[0] : ev[0][0];
    const T = t => { const d = ((t - t0) | 0) / 1e6; return "T" + (d < 0 ? "-" : "+") + Math.abs(d).toFixed(1) + " s"; };
    const dm = a => (a >= 32768 ? a - 65536 : a) / 10;
    const got = {}; for (const e of ev) if (!(e[1] in got)) got[e[1]] = [e[0], e[2]];
    const parts = [];
    if (got[5] && got[5][1] === 0 && !got[6]) parts.push("not ready at the start (it needs 2 s still and nose-up first)");
    else if (!got[7] && !got[13]) parts.push("ready, no launch seen");
    if (got[7]) parts.push("launch " + T(got[7][0] - got[7][1] * 1000));
    if (got[8]) parts.push("burnout " + T(got[8][0] - got[8][1] * 1000));
    if (got[9]) parts.push("apogee " + T(got[9][0]) + " at " + dm(got[9][1]).toFixed(1) + " m");
    if (got[14]) parts.push("Kalman apogee " + T(got[14][0]) + " at " + dm(got[14][1]).toFixed(1) + " m");
    if (got[10]) parts.push("would fire " + T(got[10][0]));
    if (got[11]) parts.push("would not fire: " + (NOFIRE_WHY[got[11][1]] || "?"));
    if (got[12]) parts.push("landed " + T(got[12][0]));
    if (got[13]) parts.push("gave up: " + (SAFE_WHY[got[13][1]] || "?"));
    return parts.join("; ");
  }

  function flightSummary(f, boardName) {
    const n = flightNumbers(f), problems = logOk(f), h = f.header || {}, L = [];
    const bench = f.records.some(r => r[0] === "event" && r[2] === 3);
    const resets = f.records.filter(r => r[0] === "event" && r[2] === EV_RESUMED).map(r => r[1]);
    if (bench) {
      L.push("Bench recording (started from the PC), " + fx((f.records[f.records.length - 1][1] - f.records[0][1]) / 1e6, 0) + " s");
      if (n && n.batt) L.push("Battery     " + fx(n.batt[0], 2) + "-" + fx(n.batt[1], 2) + " V");
    } else if (n) {
      L.push("Apogee      " + fx(n.apogee, 1) + " m at T+" + fx(n.t_apogee, 1) + " s");
      let acc = fx(n.boost_g, 1) + " g during boost";
      if (n.eject_g) acc += ", " + (n.clipped ? ">" : "") + fx(n.eject_g, 0) + " g at ejection (T+" + fx(n.t_eject, 1) + " s)" +
                            (n.clipped ? ", sensor limit reached" : "");
      L.push("Max accel   " + acc);
      L.push("Burn        " + fx(n.burn, 2) + " s above 3 g");
      if (n.t_land) L.push("Descent     " + fx(n.descent || 0, 1) + " m/s, landed T+" + fx(n.t_land, 0) + " s");
      L.push("Max spin    " + fx(n.spin, 0) + " deg/s");
      if (n.batt) L.push("Battery     " + fx(n.batt[0], 2) + "-" + fx(n.batt[1], 2) + " V");
    } else L.push("No trigger in this recording.");
    if (resets.length) {
      const tr = f.records.find(r => r[0] === "event" && (r[2] === 1 || r[2] === 3));
      const t0 = tr ? tr[1] : resets[0];
      L.push("Reset       the board reset " + resets.length + " time" + (resets.length > 1 ? "s" : "") + " during the recording (at T+" +
             resets.map(t => fx((t - t0) / 1e6, 1)).join(", ") + " s) and carried on; under 1 s missing each time");
    }
    const sh = shadowLine(f);
    if (sh) L.push("Shadow      " + sh);
    L.push("Log         " + (problems.length ? problems.join("; ") : "OK") + " (" + f.pages.length + " pages)");
    L.push("Board       " + (boardName || "unnamed") + (h.uid ? " (ID " + h.uid + ")" : "") + ", firmware v" +
           (h.fw_version !== undefined ? h.fw_version : "?"));
    return L;
  }

  // the whole _summary.txt for one slot's download (one block per flight number found in it)
  function slotSummary(bytes, stamp, slot, boardName) {
    const { flights, problems } = decode(bytes);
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
    const bench = [...flights.values()].some(f => f.records.some(r => r[0] === "event" && r[2] === 3));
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

  function csvFiles(f) {
    const out = {};
    let L = ["t_s,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps,ax,ay,az,gx,gy,gz"];
    for (const [t, s] of imuTimeline(f))
      L.push(pyFixed(t, 6) + "," + s.slice(0, 3).map(v => pyFixed(v * ACC_G_PER_LSB, 5)).join(",") + "," +
             s.slice(3).map(v => pyFixed(v * GYR_DPS_PER_LSB, 3)).join(",") + "," + s.join(","));
    out["imu.csv"] = L.join(CRLF) + CRLF;
    let uw = unwrap(); L = ["t_s,pressure_pa,temp_c,p_raw,t_raw"];
    for (const r of f.records) if (r[0] === "baro")
      L.push(pyFixed(uw(r[1]), 6) + "," + pyFixed(r[2] / 64, 3) + "," + pyFixed(r[3] / 65536, 4) + "," + r[2] + "," + r[3]);
    out["baro.csv"] = L.join(CRLF) + CRLF;
    uw = unwrap(); L = ["t_s,batt_v,vdda_v,imu_overruns,dropped_pages,flags"];
    for (const r of f.records) if (r[0] === "status")
      L.push(pyFixed(uw(r[1]), 6) + "," + pyFloat(r[2] / 1000) + "," + pyFloat(r[3] / 1000) + "," + r[4] + "," + r[5] + "," + r[6]);
    out["status.csv"] = L.join(CRLF) + CRLF;
    uw = unwrap(); L = ["t_s,code,name,arg"];
    for (const r of f.records) if (r[0] === "event") L.push(pyFixed(uw(r[1]), 6) + "," + r[2] + "," + (EVENT_NAMES[r[2]] || "?") + "," + r[3]);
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
  function burnoutFiles(f, axes, id, title, notes) {
    const m = axes.map(a => [a[0] === "-" ? -1 : 1, "xyz".indexOf(a[a.length - 1])]);
    const ka = ACC_G_PER_LSB * G, kg = GYR_DPS_PER_LSB * Math.PI / 180, out = {};
    let L = ["t_s,ax,ay,az,gx,gy,gz"];
    for (const [t, s] of imuTimeline(f))
      // (sg * raw || 0): in Python that product is an integer, so a negated 0 stays 0, never -0
      L.push(pyFixed(t, 6) + "," + m.map(([sg, i]) => pyFixed((sg * s[i] || 0) * ka, 4)).join(",") + "," + m.map(([sg, i]) => pyFixed((sg * s[3 + i] || 0) * kg, 5)).join(","));
    out["imu.csv"] = L.join("\n") + "\n";
    let uw = unwrap(); L = ["t_s,pressure_pa,temp_c"];
    for (const r of f.records) if (r[0] === "baro") L.push(pyFixed(uw(r[1]), 6) + "," + pyFixed(r[2] / 64, 3) + "," + pyFixed(r[3] / 65536, 3));
    out["baro.csv"] = L.join("\n") + "\n";
    uw = unwrap(); L = ["t_s,event,value,gate_driven"];
    for (const r of f.records) if (r[0] === "event") { const t = uw(r[1]); if (r[2] === 1 || r[2] === 3) L.push(pyFixed(t, 6) + ",launch,,"); }
    out["events.csv"] = L.join("\n") + "\n";
    out["meta.json"] = JSON.stringify({ id, title,
      subtitle: "TinyFC Rev A logger: IMU ~935 Hz (+/-32 g, +/-4000 dps), barometer 100 Hz",
      rocket: COSMIC_CARGO,
      notes: ["IMU axes mapped to the rocket frame as x,y,z = " + axes.join(",") + " (chip axes).",
              "About 0.5 s of data from before the start is kept."].concat(notes || []) }, null, 2);
    return out;
  }

  // everything Export saves for one slot, as [path, text or bytes]: the .bin, the summary, <stem>_csv/ and
  // <stem>_burnout/ (one set per flight number; more than one only if pages are corrupted)
  function exportFiles(bytes, stem, stamp, slot, boardName, axes, notes) {
    const { flights } = decode(bytes), sum = slotSummary(bytes, stamp, slot, boardName), files = [];
    files.push([stem + ".bin", bytes], [stem + "_summary.txt", sum.text.replace(/\n/g, "\r\n")]);
    for (const [num, f] of [...flights.entries()].sort((a, b) => a[0] - b[0])) {
      const st = stem + (flights.size === 1 ? "" : "_flight" + num);
      for (const [n, t] of Object.entries(csvFiles(f))) files.push([st + "_csv/" + n, t]);
      const bid = st + "_burnout";
      for (const [n, t] of Object.entries(burnoutFiles(f, axes, bid, "TinyFC " + (boardName || "unnamed board") + ", " + stamp + ", slot " + slot, notes)))
        files.push([bid + "/" + n, t]);
    }
    return { files, sum };
  }

  const api = { decode, flightSummary, slotSummary, csvFiles, burnoutFiles, exportFiles, pyFixed };
  if (typeof module !== "undefined") module.exports = api; else root.TinyDecode = api;
})(this);
