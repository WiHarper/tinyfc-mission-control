// A .zip from [path, text or bytes] pairs, so Export is one download (a phone asks once per file). Files are
// compressed with the browser's own deflate (CompressionStream) where it has one, else stored as they are.
// Plain zip (no zip64): fine up to 4 GB, and the board holds 4 MB.
"use strict";
(function (root) {
  const CRC_TABLE = (() => {
    const t = new Uint32Array(256);
    for (let n = 0; n < 256; n++) { let c = n; for (let k = 0; k < 8; k++) c = c & 1 ? 0xEDB88320 ^ (c >>> 1) : c >>> 1; t[n] = c >>> 0; }
    return t;
  })();
  function crc32(b) { let c = 0xFFFFFFFF; for (let i = 0; i < b.length; i++) c = CRC_TABLE[(c ^ b[i]) & 255] ^ (c >>> 8); return (c ^ 0xFFFFFFFF) >>> 0; }

  async function deflate(bytes) {
    if (typeof CompressionStream === "undefined") return null;
    try {
      const s = new Blob([bytes]).stream().pipeThrough(new CompressionStream("deflate-raw"));
      return new Uint8Array(await new Response(s).arrayBuffer());
    } catch (_) { return null; }                       // no deflate-raw in this browser: store instead
  }

  // returns a Blob; onFile(i, n) after each file (for progress)
  async function make(files, onFile) {
    const enc = new TextEncoder(), parts = [], central = [];
    const now = new Date();
    const time = now.getHours() << 11 | now.getMinutes() << 5 | now.getSeconds() >> 1;
    const date = (now.getFullYear() - 1980) << 9 | (now.getMonth() + 1) << 5 | now.getDate();
    let offset = 0;
    for (let i = 0; i < files.length; i++) {
      const [path, content] = files[i];
      const data = typeof content === "string" ? enc.encode(content) : content;
      const name = enc.encode(path), crc = crc32(data);
      let body = await deflate(data), method = 8;
      if (!body || body.length >= data.length) { body = data; method = 0; }
      const head = (sig, extra) => {
        const h = new DataView(new ArrayBuffer(extra ? 46 : 30));
        let o = 0;
        const w16 = v => { h.setUint16(o, v, true); o += 2; }, w32 = v => { h.setUint32(o, v >>> 0, true); o += 4; };
        w32(sig);
        if (extra) w16(20);                                // version made by
        w16(20); w16(0x0800); w16(method); w16(time); w16(date);   // needed; flags: UTF-8 names
        w32(crc); w32(body.length); w32(data.length); w16(name.length); w16(0);
        if (extra) { w16(0); w16(0); w16(0); w32(0); w32(offset); }   // comment, disk, attributes, where it starts
        return new Uint8Array(h.buffer);
      };
      const local = head(0x04034B50, false);
      central.push(head(0x02014B50, true), name);
      parts.push(local, name, body);
      offset += local.length + name.length + body.length;
      if (onFile) onFile(i + 1, files.length);
    }
    const cdSize = central.reduce((n, p) => n + p.length, 0);
    const end = new DataView(new ArrayBuffer(22));
    end.setUint32(0, 0x06054B50, true);
    end.setUint16(8, files.length, true); end.setUint16(10, files.length, true);
    end.setUint32(12, cdSize, true); end.setUint32(16, offset, true);
    return new Blob([...parts, ...central, new Uint8Array(end.buffer)], { type: "application/zip" });
  }

  const api = { make, crc32 };
  if (typeof module !== "undefined") module.exports = api; else root.TinyZip = api;
})(this);
