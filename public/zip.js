// zip.js: builds a .zip from [path, text or bytes] pairs, so Export is one download. A phone asks
// once for each file.
// It compresses with the browser's own deflate (CompressionStream) where there is one. Otherwise it
// stores the files as they are. It writes plain zip (no zip64), which works up to 4 GB. The board
// holds 4 MB.
// app.js uses it.
"use strict";
(function (root) {
    const SIG_LOCAL = 0x04034B50;
    const SIG_CENTRAL = 0x02014B50;
    const SIG_END = 0x06054B50;
    const METHOD_STORE = 0;
    const METHOD_DEFLATE = 8;
    const FLAG_UTF8_NAMES = 0x0800;

    // The zlib CRC-32 table
    const CRC_TABLE = new Uint32Array(256);
    for (let n = 0; n < 256; n++) {
        let c = n;
        for (let k = 0; k < 8; k++) {
            if (c & 1) {
                c = 0xEDB88320 ^ (c >>> 1);
            } else {
                c = c >>> 1;
            }
        }
        CRC_TABLE[n] = c >>> 0;
    }

    function crc32(bytes) {
        let crc = 0xFFFFFFFF;
        for (let i = 0; i < bytes.length; i++) {
            crc = CRC_TABLE[(crc ^ bytes[i]) & 255] ^ (crc >>> 8);
        }
        return (crc ^ 0xFFFFFFFF) >>> 0;
    }

    // The bytes compressed, or null if this browser can't.
    async function deflate(bytes) {
        if (typeof CompressionStream === "undefined") {
            return null;
        }
        try {
            const stream = new Blob([bytes]).stream().pipeThrough(new CompressionStream("deflate-raw"));
            return new Uint8Array(await new Response(stream).arrayBuffer());
        } catch (_) {
            // No deflate-raw in this browser, so store the file instead.
            return null;
        }
    }

    // Returns a Blob. onFile(i, n) runs after each file, for a progress display.
    async function make(files, onFile) {
        const encoder = new TextEncoder();
        const parts = [];
        const central = [];
        const now = new Date();
        const time = (now.getHours() << 11) | (now.getMinutes() << 5) | (now.getSeconds() >> 1);
        const date = ((now.getFullYear() - 1980) << 9) | ((now.getMonth() + 1) << 5) | now.getDate();
        let offset = 0;

        for (let i = 0; i < files.length; i++) {
            const [path, content] = files[i];
            let data;
            if (typeof content === "string") {
                data = encoder.encode(content);
            } else {
                data = content;
            }
            const name = encoder.encode(path);
            const crc = crc32(data);
            let body = await deflate(data);
            let method = METHOD_DEFLATE;
            if (!body || body.length >= data.length) {
                body = data;
                method = METHOD_STORE;
            }

            // A local header (30 bytes), or a central directory entry (46 bytes)
            function header(signature, isCentral) {
                let size = 30;
                if (isCentral) {
                    size = 46;
                }
                const view = new DataView(new ArrayBuffer(size));
                let at = 0;
                function write16(value) {
                    view.setUint16(at, value, true);
                    at += 2;
                }
                function write32(value) {
                    view.setUint32(at, value >>> 0, true);
                    at += 4;
                }
                write32(signature);
                if (isCentral) {
                    write16(20);                  // version made by
                }
                write16(20);                      // version needed
                write16(FLAG_UTF8_NAMES);
                write16(method);
                write16(time);
                write16(date);
                write32(crc);
                write32(body.length);
                write32(data.length);
                write16(name.length);
                write16(0);                       // extra field length
                if (isCentral) {
                    write16(0);                   // comment length
                    write16(0);                   // disk
                    write16(0);                   // internal attributes
                    write32(0);                   // external attributes
                    write32(offset);              // where the local header starts
                }
                return new Uint8Array(view.buffer);
            }

            const local = header(SIG_LOCAL, false);
            central.push(header(SIG_CENTRAL, true), name);
            parts.push(local, name, body);
            offset += local.length + name.length + body.length;
            if (onFile) {
                onFile(i + 1, files.length);
            }
        }

        let centralSize = 0;
        for (const part of central) {
            centralSize += part.length;
        }
        const end = new DataView(new ArrayBuffer(22));
        end.setUint32(0, SIG_END, true);
        end.setUint16(8, files.length, true);
        end.setUint16(10, files.length, true);
        end.setUint32(12, centralSize, true);
        end.setUint32(16, offset, true);
        return new Blob([...parts, ...central, new Uint8Array(end.buffer)], { type: "application/zip" });
    }

    const api = { make, crc32 };
    if (typeof module !== "undefined") {
        module.exports = api;
    } else {
        root.TinyZip = api;
    }
})(this);
