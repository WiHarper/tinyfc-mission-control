// decode.js: the log decoder, the flight summary and the export files. It is a line-by-line port of
// decode(), flight_summary() and the file writers in tinyfc-firmware/logger/tools/decode_log.py.
// Keep the two in step. tinyfc-firmware/logger/tools/check_seams.py decodes every committed
// recording with both and compares the files they write.
// app.js uses it. Node can load it too, for check_seams.py.
"use strict";
(function (root) {
    const PAGE_SIZE = 256;
    const HEADER_SIZE = 16;
    const PAGE_MAGIC = 0x4654;
    const ACC_G_PER_LSB = 0.000976;
    const GYR_DPS_PER_LSB = 0.140;

    // Page types (logfmt.h)
    const PAGE_HEADER = 1;
    const PAGE_DATA = 2;
    const PAGE_END = 3;
    // Record types (logfmt.h)
    const REC_IMU = 1;
    const REC_BARO = 2;
    const REC_STATUS = 3;
    const REC_EVENT = 4;
    // Event codes (logfmt.h)
    const EV_TRIGGER = 1;
    const EV_BENCH_TRIGGER = 3;
    const EV_RESUMED = 4;
    // Trigger sources (logger.h)
    const SOURCE_BARO = 2;
    const SOURCE_PC = 3;

    const BUILD_TEST = 2;                        // logger.h: a test build, not for flying
    const SLED_AXES = ["+y", "-z", "-x"];        // the firmware's mounting when none was set
    // main.c: a barometer reading outside 30 to 110 kPa is bad.
    const P_MIN_RAW = 30000 * 64;
    const P_MAX_RAW = 110000 * 64;
    const INT32_MIN = -(2 ** 31);

    // CRC-16/CCITT-FALSE, as logfmt.c computes it
    function crc16(bytes, crc) {
        for (let i = 0; i < bytes.length; i++) {
            crc ^= bytes[i] << 8;
            for (let k = 0; k < 8; k++) {
                if (crc & 0x8000) {
                    crc = ((crc << 1) ^ 0x1021) & 0xFFFF;
                } else {
                    crc = (crc << 1) & 0xFFFF;
                }
            }
        }
        return crc;
    }

    function hex8(n) {
        return (n >>> 0).toString(16).toUpperCase().padStart(8, "0");
    }

    function hex6(n) {
        return n.toString(16).toUpperCase().padStart(6, "0");
    }

    // The signed difference a - b of two 32-bit microsecond times. A wrap of the counter reads as a
    // small step forward.
    function signedStep(a, b) {
        return ((a - b + 2 ** 31) % 2 ** 32 + 2 ** 32) % 2 ** 32 - 2 ** 31;
    }

    // A header page's payload (logfmt.h). Each version adds fields at the end.
    function parseHeader(view, at, used) {
        if (used < 42) {
            return {};    // shorter than any version writes, so read nothing from it
        }
        const header = {
            fw_version: view.getUint16(at, true),
            build_flags: view.getUint16(at + 2, true),
            source: view.getUint8(at + 41),
            trig_t_us: view.getUint32(at + 26, true),
        };
        if (used >= 62) {
            header.uid = [0, 4, 8].map(k => hex8(view.getUint32(at + 46 + k, true))).join("-");
        }
        if (used >= 66) {
            header.mount = view.getUint32(at + 62, true);    // v6
        }
        if (used >= 70) {
            const padCm = view.getInt32(at + 66, true);       // v7
            if (padCm !== INT32_MIN) {
                header.pad_alt_m = padCm / 100;
            }
        }
        return header;
    }

    // The mounting word (boardname.h) as ["+y", "-z", "-x"]. null if it was never set, is
    // malformed, or is a mirror image.
    function mountAxes(word) {
        if (!word || word >>> 24) {
            return null;
        }
        const axes = [];
        for (let k = 0; k < 3; k++) {
            const byte = (word >>> (8 * k)) & 0xFF;
            const axis = byte & 3;
            if (!(byte & 0x80) || (byte & 0x7B) !== axis || axis > 2) {
                return null;
            }
            let sign = "+";
            if (byte & 4) {
                sign = "-";
            }
            axes.push(sign + "xyz"[axis]);
        }
        if (!isRotation(axes)) {
            return null;
        }
        return axes;
    }

    // A mirrored set of axes would flip the gyro's signs. Only rotations (determinant +1) pass.
    function isRotation(axes) {
        const m = axes.map(name => {
            const row = [0, 0, 0];
            let sign = 1;
            if (name[0] === "-") {
                sign = -1;
            }
            row["xyz".indexOf(name[name.length - 1])] = sign;
            return row;
        });
        if (new Set(axes.map(name => name[name.length - 1])).size !== 3) {
            return false;
        }
        const determinant = m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
            - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
            + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
        return determinant === 1;
    }

    // The mounting the recording was made with. From v6 the header has it, and 0 or an invalid word
    // there means the firmware used the sled's. Before v6, use `fallback`, or else the sled's.
    function recordingAxes(flight, fallback) {
        const header = flight.header || {};
        if (header.mount !== undefined) {
            return mountAxes(header.mount) || SLED_AXES;
        }
        return fallback || SLED_AXES;
    }

    // An end page's payload (logfmt.h)
    function parseEnd(view, at, used) {
        if (used < 36) {
            return {};
        }
        const names = ["pages", "imu_samples", "baro_samples", "dropped_pages", "max_queue", "flash_errors",
            "imu_overruns", "t_end_us", "max_axis_mg"];
        const end = {};
        names.forEach((name, i) => {
            end[name] = view.getUint32(at + 4 * i, true);
        });
        return end;
    }

    // The length of the record that starts at payload + i, or undefined for an unknown type
    function recordLength(bytes, payload, i, used) {
        const type = bytes[payload + i];
        if (type === REC_IMU) {
            if (i + 1 < used) {
                return 6 + 12 * bytes[payload + i + 1];
            }
            return 6;
        }
        if (type === REC_BARO) {
            return 11;
        }
        if (type === REC_STATUS) {
            return 16;
        }
        if (type === REC_EVENT) {
            return 8;
        }
        return undefined;
    }

    // One 256-byte page at `offset`: {page, records}. Throws on a bad magic or an unknown record.
    function parsePage(bytes, view, offset) {
        const magic = view.getUint16(offset, true);
        if (magic !== PAGE_MAGIC) {
            throw new Error("bad magic " + magic.toString(16).toUpperCase().padStart(4, "0"));
        }
        const type = bytes[offset + 3];
        const used = view.getUint16(offset + 10, true);
        const crc = view.getUint16(offset + 14, true);
        const headerCrc = crc16(bytes.subarray(offset, offset + 14), 0xFFFF);
        const crcOk = crc16(bytes.subarray(offset + HEADER_SIZE, offset + PAGE_SIZE), headerCrc) === crc;
        const page = {
            type: type,
            flight: view.getUint16(offset + 4, true),
            seq: view.getUint32(offset + 6, true),
            used: used,
            crc_ok: crcOk,
            flags: view.getUint16(offset + 12, true),
            offset: offset,
        };
        const records = [];
        const payload = offset + HEADER_SIZE;

        if (crcOk && type === PAGE_HEADER) {
            page.info = parseHeader(view, payload, used);
        }
        if (crcOk && type === PAGE_END) {
            page.info = parseEnd(view, payload, used);
        }
        if (type !== PAGE_DATA || !crcOk) {
            return { page, records };
        }
        if (used > PAGE_SIZE - HEADER_SIZE) {
            throw new Error("payload length " + used + " is more than a page holds");
        }

        let i = 0;
        while (i < used) {
            const recordType = bytes[payload + i];
            const length = recordLength(bytes, payload, i, used);
            if (length !== undefined && i + length > used) {
                throw new Error("record runs past the payload at offset " + i);
            }
            const at = payload + i;
            if (recordType === REC_IMU) {
                const count = bytes[at + 1];
                const tUs = view.getUint32(at + 2, true);
                const samples = [];
                for (let k = 0; k < count; k++) {
                    const sampleAt = at + 6 + 12 * k;
                    const values = [];
                    for (let j = 0; j < 6; j++) {
                        values.push(view.getInt16(sampleAt + 2 * j, true));
                    }
                    samples.push(values);
                }
                records.push(["imu", tUs, samples]);
                i += 6 + 12 * count;
            } else if (recordType === REC_BARO) {
                const tUs = view.getUint32(at + 1, true);
                const pressureRaw = bytes[at + 5] | (bytes[at + 6] << 8) | (bytes[at + 7] << 16);
                let temperatureRaw = bytes[at + 8] | (bytes[at + 9] << 8) | (bytes[at + 10] << 16);
                // Make the 24-bit value signed.
                if (temperatureRaw & 0x800000) {
                    temperatureRaw -= 1 << 24;
                }
                records.push(["baro", tUs, pressureRaw, temperatureRaw]);
                i += 11;
            } else if (recordType === REC_STATUS) {
                records.push(["status",
                    view.getUint32(at + 1, true),
                    view.getUint16(at + 5, true),
                    view.getUint16(at + 7, true),
                    view.getUint16(at + 9, true),
                    view.getUint16(at + 11, true),
                    view.getUint16(at + 13, true)]);
                i += 16;
            } else if (recordType === REC_EVENT) {
                records.push(["event", view.getUint32(at + 1, true), bytes[at + 5], view.getUint16(at + 6, true)]);
                i += 8;
            } else {
                throw new Error("unknown record type " + recordType + " at payload offset " + i);
            }
        }
        return { page, records };
    }

    function decode(bytes) {
        const view = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
        const flights = new Map();
        const problems = [];
        let lastFlight = null;

        for (let offset = 0; offset + PAGE_SIZE <= bytes.length; offset += PAGE_SIZE) {
            let blank = true;
            for (let k = 0; k < PAGE_SIZE; k++) {
                if (bytes[offset + k] !== 0xFF) {
                    blank = false;
                    break;
                }
            }
            if (blank) {
                continue;
            }

            let parsed;
            try {
                parsed = parsePage(bytes, view, offset);
            } catch (e) {
                problems.push("page at 0x" + hex6(offset) + ": " + e.message);
                continue;
            }
            let number = parsed.page.flight;
            if (!parsed.page.crc_ok) {
                problems.push("page at 0x" + hex6(offset) + " (seq " + parsed.page.seq + "): CRC failed");
                // Its flight number can't be trusted, so use the one before it.
                if (lastFlight !== null) {
                    number = lastFlight;
                }
            }
            lastFlight = number;
            if (!flights.has(number)) {
                flights.set(number, { pages: [], records: [], pageRecords: [] });
            }
            const flight = flights.get(number);
            flight.pages.push(parsed.page);
            flight.pageRecords.push(parsed.records);
        }

        for (const flight of flights.values()) {
            dropStale(flight, problems);
            // The header and end page that survived the stale check. An old one left in the slot
            // mustn't count.
            for (const page of flight.pages) {
                if (!page.info) {
                    continue;
                }
                if (page.type === PAGE_HEADER) {
                    if (!flight.header) {
                        flight.header = page.info;
                    }
                } else {
                    flight.end = page.info;
                }
            }
            const all = [];
            for (const records of flight.pageRecords) {
                for (const record of records) {
                    all.push(record);
                }
            }
            delete flight.pageRecords;
            flight.records = continuousTimes(all);
        }
        return { flights, problems };
    }

    // Drop pages left over from an older recording among this one's. drop_stale() in decode_log.py
    // explains the rule. Where a sequence number repeats or goes back, the real page is the one that
    // its own next number follows. Everything after the end page is old.
    function dropStale(flight, problems) {
        const pages = flight.pages;
        const keep = [];

        function reportOld(page) {
            problems.push("page at 0x" + hex6(page.offset) + " (seq " + page.seq
                + "): left over from an older recording, skipped");
        }

        // True if the next good page after page i has the next sequence number
        function continuesFrom(i) {
            for (let j = i + 1; j < pages.length; j++) {
                if (pages[j].crc_ok) {
                    return pages[j].seq === pages[i].seq + 1;
                }
            }
            return true;
        }

        let ended = false;
        for (let i = 0; i < pages.length; i++) {
            const page = pages[i];
            if (!page.crc_ok) {
                keep.push(i);
                continue;
            }
            if (ended) {
                reportOld(page);
                continue;
            }
            const good = keep.filter(k => pages[k].crc_ok);
            if (good.length && page.seq <= pages[good[good.length - 1]].seq) {
                if (!continuesFrom(i)) {
                    reportOld(page);
                    continue;
                }
                while (good.length && pages[good[good.length - 1]].seq >= page.seq) {
                    const k = good.pop();
                    reportOld(pages[k]);
                    keep.splice(keep.indexOf(k), 1);
                }
            }
            keep.push(i);
            ended = (page.type === PAGE_END);
        }

        // The time check: a page is old if its time jumps more than 1 s back or 10 s forward from
        // the last page kept, with no reset between them. A reset shows as a RESUMED event in the
        // page, a torn page just before it, or the first page with the RESUMED flag.
        const kept = [];
        let lastTime = null;
        let previousOk = true;
        let previousResumed = false;
        for (const i of keep) {
            const page = pages[i];
            const records = flight.pageRecords[i];
            if (!page.crc_ok) {
                kept.push(i);
                previousOk = false;
                continue;
            }
            let times = records.map(record => record[1]);
            if (!times.length && page.type === PAGE_END && page.info && page.info.t_end_us !== undefined) {
                times = [page.info.t_end_us];
            }
            const resumed = (page.flags & 2) !== 0;
            const firstResumed = resumed && !previousResumed;
            const hasResumedEvent = records.some(record => record[0] === "event" && record[2] === EV_RESUMED);
            if (times.length && lastTime !== null && previousOk && !firstResumed && !hasResumedEvent) {
                const step = signedStep(times[0], lastTime);
                if (step < -1000000 || step > 10000000) {
                    reportOld(page);
                    continue;
                }
            }
            if (times.length) {
                lastTime = times[times.length - 1];
            }
            previousOk = true;
            previousResumed = resumed;
            kept.push(i);
        }
        flight.pages = kept.map(i => pages[i]);
        flight.pageRecords = kept.map(i => flight.pageRecords[i]);
    }

    // One time line in record order. continuous_times() in decode_log.py does the same.
    // Each step of the 32-bit microsecond counter is read as a signed difference. So a wrap goes
    // forward, and a record stamped a little early goes back a little. After a reset in flight, the
    // times continue from the last time before it. A reset is event 4, RESUMED, where the counter
    // started again. A step more than 1 s back or 10 s forward is one too, whose RESUMED page was lost.
    function continuousTimes(records) {
        let previous = null;
        let now = 0;
        return records.map((record, k) => {
            const t = record[1];
            if (record[0] === "event" && record[2] === EV_RESUMED) {
                previous = null;
            }
            let step = null;
            if (previous !== null) {
                step = signedStep(t, previous);
            }
            if (step !== null && (step < -1000000 || step > 10000000)) {
                step = null;
            }
            if (step === null) {
                if (k) {
                    now = now + t;
                } else {
                    now = t;
                }
            } else {
                now += step;
            }
            previous = t;
            const copy = record.slice();
            copy[1] = now;
            return copy;
        });
    }

    // A record's time, already continuous, in seconds
    function seconds(t) {
        return t / 1e6;
    }

    // The time of every IMU sample, and the rate. imu_timeline() in decode_log.py explains the
    // method. It is worked out once per recording. The summary, the CSVs and the Burnout files all
    // use it.
    function imuTimeline(flight) {
        if (!flight._imu) {
            Object.defineProperty(flight, "_imu", { value: computeImuTimeline(flight), enumerable: false });
        }
        return flight._imu;
    }

    function computeImuTimeline(flight) {
        // [index of the batch's last sample, the batch's time in s, the samples]
        const points = [];
        let index = -1;
        for (const record of flight.records) {
            if (record[0] === "imu" && record[2].length) {
                index += record[2].length;
                points.push([index, seconds(record[1]), record[2]]);
            }
        }
        const last = points[points.length - 1];
        if (points.length < 3 || last[1] === points[0][1]) {
            const rows = [];
            for (const point of points) {
                for (const sample of point[2]) {
                    rows.push([point[1], sample]);
                }
            }
            rows.rate = null;
            return rows;
        }

        const nominal = (last[0] - points[0][0]) / (last[1] - points[0][1]);
        // Split into segments where a batch's time jumps ahead. Only ahead: decode_log.py says why.
        const segments = [];
        let current = [points[0]];
        for (const point of points.slice(1)) {
            const previous = current[current.length - 1];
            if ((point[1] - previous[1]) - (point[0] - previous[0]) / nominal > 0.010) {
                segments.push(current);
                current = [];
            }
            current.push(point);
        }
        segments.push(current);

        // One rate for the whole recording, fitted through every segment at once, each with its own
        // offset
        function mean(segment, j) {
            let sum = 0;
            for (const point of segment) {
                sum += point[j];
            }
            return sum / segment.length;
        }
        let sxx = 0;
        let sxy = 0;
        for (const segment of segments) {
            if (segment.length < 2) {
                continue;
            }
            const meanX = mean(segment, 0);
            const meanY = mean(segment, 1);
            for (const point of segment) {
                sxx += (point[0] - meanX) ** 2;
                sxy += (point[0] - meanX) * (point[1] - meanY);
            }
        }
        let slope;
        if (sxx) {
            slope = sxy / sxx;
        } else {
            slope = 1 / nominal;
        }

        const rows = [];
        for (const segment of segments) {
            let offset = mean(segment, 1) - slope * mean(segment, 0);
            // Move the line down to the lowest point (the lower envelope).
            let lowest = Infinity;
            for (const point of segment) {
                lowest = Math.min(lowest, point[1] - (offset + slope * point[0]));
            }
            offset += lowest;
            let i = segment[0][0] - segment[0][2].length + 1;
            for (const point of segment) {
                for (const sample of point[2]) {
                    rows.push([offset + slope * i, sample]);
                    i++;
                }
            }
        }
        rows.rate = 1 / slope;
        return rows;
    }

    function maxOf(values, from, to) {
        let result = -Infinity;
        for (let i = from; i < to; i++) {
            if (values[i] > result) {
                result = values[i];
            }
        }
        return result;
    }

    function minOf(values, from, to) {
        let result = Infinity;
        for (let i = from; i < to; i++) {
            if (values[i] < result) {
                result = values[i];
            }
        }
        return result;
    }

    function sumOf(values, from, to) {
        let sum = 0;
        for (let i = from; i < to; i++) {
            sum += values[i];
        }
        return sum;
    }

    function isStartEvent(record) {
        return record[0] === "event" && (record[2] === EV_TRIGGER || record[2] === EV_BENCH_TRIGGER);
    }

    // The start on the record time line, in us: the trigger event, or else the header's trigger time.
    // trigger_time() in decode_log.py does the same.
    function triggerTime(flight) {
        let t = null;
        for (const record of flight.records) {
            if (isStartEvent(record)) {
                t = record[1];
                break;
            }
        }
        const header = flight.header || {};
        if (t === null && header.trig_t_us && flight.records.length) {
            const first = flight.records[0][1];
            t = first + signedStep(header.trig_t_us, first);
        }
        return t;
    }

    function isBench(flight) {
        const benchEvent = flight.records.some(record => record[0] === "event" && record[2] === EV_BENCH_TRIGGER);
        return benchEvent || (flight.header || {}).source === SOURCE_PC;
    }

    function noNumbersWhy(flight) {
        if (triggerTime(flight) === null) {
            return "No trigger in this recording.";
        }
        if (!flight.records.some(record => record[0] === "imu" && record[2].length)) {
            return "No accelerometer data in this recording.";
        }
        return "No usable barometer readings in this recording.";
    }

    // A time from the trigger, as "T+1.2 s" or "T-0.7 s". T() in decode_log.py does the same.
    function fromTrigger(x, decimals = 1) {
        const text = pyFixed(Math.abs(x), decimals);
        let sign = "+";
        if (x < 0 && Number(text) !== 0) {
            sign = "-";
        }
        return "T" + sign + text + " s";
    }

    // The same numbers as flight_numbers() in decode_log.py, worked out the same way
    function flightNumbers(flight) {
        const triggerUs = triggerTime(flight);
        if (triggerUs === null) {
            return null;
        }
        const trigger = seconds(triggerUs);
        const rows = imuTimeline(flight);
        if (!rows.length) {
            return null;
        }

        // IMU: time from the trigger, total acceleration and acceleration along the rocket, in g
        const t = rows.map(row => row[0] - trigger);
        const magnitude = rows.map(([, s]) => Math.sqrt(s[0] * s[0] + s[1] * s[1] + s[2] * s[2]) * ACC_G_PER_LSB);
        const noseAxis = recordingAxes(flight)[2];
        let noseSign = 1;
        if (noseAxis[0] === "-") {
            noseSign = -1;
        }
        const noseIndex = "xyz".indexOf(noseAxis[noseAxis.length - 1]);
        const axial = rows.map(([, s]) => noseSign * s[noseIndex] * ACC_G_PER_LSB);

        // The burn: from the last sample before the start that pushed, to the end of the push
        let start = t.findIndex(x => x >= 0);
        if (start < 0) {
            start = 0;
        }
        const firstCount = Math.min(20, axial.length - start);
        const byAxis = sumOf(axial, start, start + firstCount) / Math.max(1, firstCount) >= 1.5;
        let burnStart = start;
        let burnEnd = start;
        let burnCut;
        if (byAxis) {
            while (burnStart > 0 && axial[burnStart - 1] >= 1.5) {
                burnStart--;
            }
            while (burnEnd < t.length - 20 && sumOf(axial, burnEnd + 1, burnEnd + 21) / 20 >= 0) {
                burnEnd++;
            }
            burnCut = burnEnd >= t.length - 20;
        } else {
            while (burnStart > 0 && magnitude[burnStart - 1] >= 3.0) {
                burnStart--;
            }
            while (burnEnd < t.length - 1 && (magnitude[burnEnd + 1] >= 3.0
                || (burnEnd + 50 < t.length && maxOf(magnitude, burnEnd + 1, burnEnd + 50) >= 3.0))) {
                burnEnd++;
            }
            burnCut = burnEnd >= t.length - 1;
        }

        // The barometer: good readings only
        const baro = flight.records.filter(record => record[0] === "baro"
            && record[2] >= P_MIN_RAW && record[2] <= P_MAX_RAW);
        if (!baro.length) {
            return null;
        }
        const tb = baro.map(record => seconds(record[1]) - trigger);
        const altitude = baro.map(record => 44330.77 * (1 - Math.pow(record[2] / 64.0 / 101325, 0.190263)));

        // The ground: the pad altitude the firmware stored (v7), or else the barometer before the
        // start. A barometer start fires 10 m up, so without v7's pad altitude its apogee is only
        // "above the start point". A stored pad altitude more than 30 m from the barometer before the
        // start isn't believed.
        const header = flight.header || {};
        let pad = altitude.filter((a, i) => tb[i] < -0.1);
        if (!pad.length) {
            pad = altitude.slice(0, 20);
        }
        let ground = sumOf(pad, 0, pad.length) / pad.length;
        let aboveStart = header.source === SOURCE_BARO;
        if (header.pad_alt_m !== undefined && Math.abs(header.pad_alt_m - ground) <= 30.0) {
            ground = header.pad_alt_m;
            aboveStart = false;
        }
        const agl = altitude.map(a => a - ground);
        const count = agl.length;
        // A median of 3 removes single spikes.
        const median = agl.map((a, i) => {
            if (i === 0 || i === count - 1) {
                return a;
            }
            return [agl[i - 1], a, agl[i + 1]].sort((x, y) => x - y)[1];
        });

        // The search for apogee ends where the height stops changing (landed), at least 5 m below
        // the top.
        let baroStart = tb.findIndex(x => x >= 0);
        if (baroStart < 0) {
            baroStart = 0;
        }
        let baroStop = count;
        let top = -1e30;
        for (let i = baroStart; i < count - 300; i++) {
            top = Math.max(top, median[i]);
            if (tb[i] >= 1.0 && top - agl[i] > 5.0 && maxOf(agl, i, i + 300) - minOf(agl, i, i + 300) < 1.0) {
                baroStop = i;
                break;
            }
        }
        let from = 0;
        let to = count;
        if (baroStop > baroStart) {
            from = baroStart;
            to = baroStop;
        }
        let apogeeIndex = from;
        for (let i = from + 1; i < to; i++) {
            if (median[i] > median[apogeeIndex]) {
                apogeeIndex = i;
            }
        }

        let baroEnd = null;
        if (t[t.length - 1] - tb[count - 1] > 2.0) {
            baroEnd = tb[count - 1];
        }
        const numbers = {
            apogee: median[apogeeIndex],
            t_apogee: tb[apogeeIndex],
            boost_g: maxOf(magnitude, 0, burnEnd + 1),
            burn: t[burnEnd] - t[burnStart],
            burn_by_axis: byAxis,
            eject_g: null,
            t_eject: null,
            clipped: false,
            descent: null,
            t_land: null,
            above_start: aboveStart,
            burn_cut: burnCut,
            climbing_at_end: baroStop === count && apogeeIndex >= count - 50,
            baro_end: baroEnd,
        };

        // Landing: the first 3 s after apogee where the height changes less than 1 m
        let land = null;
        if (!numbers.climbing_at_end) {
            for (let i = apogeeIndex; i < count - 300; i++) {
                if (maxOf(agl, i, i + 300) - minOf(agl, i, i + 300) < 1.0) {
                    land = i;
                    break;
                }
            }
        }
        if (land !== null && land - apogeeIndex > 200) {
            numbers.t_land = tb[land];
        }

        // Ejection: the biggest |a| from burnout to 10 s after apogee (or 1 s before landing)
        let windowEnd;
        if (numbers.t_land === null) {
            windowEnd = tb[apogeeIndex] + 10;
        } else {
            windowEnd = Math.min(tb[apogeeIndex] + 10, numbers.t_land - 1.0);
        }
        const ejectWindow = [];
        if (!numbers.climbing_at_end && !burnCut) {
            for (let i = burnEnd + 1; i < t.length; i++) {
                if (t[i] < windowEnd) {
                    ejectWindow.push(i);
                }
            }
        }
        if (ejectWindow.length) {
            let ejectIndex = ejectWindow[0];
            for (const i of ejectWindow) {
                if (magnitude[i] > magnitude[ejectIndex]) {
                    ejectIndex = i;
                }
            }
            if (magnitude[ejectIndex] >= 3.0) {
                numbers.eject_g = magnitude[ejectIndex];
                numbers.t_eject = t[ejectIndex];
                numbers.clipped = ejectWindow.some(i => {
                    const s = rows[i][1];
                    return Math.max(Math.abs(s[0]), Math.abs(s[1]), Math.abs(s[2])) >= 32760;
                });
            }
        }

        // Descent rate: a straight line through the height under the parachute
        if (numbers.t_land !== null) {
            let fitStart;
            if (numbers.t_eject !== null) {
                fitStart = numbers.t_eject + 2.0;
            } else {
                fitStart = tb[apogeeIndex] + Math.max(1.0, 0.4 * (numbers.t_land - tb[apogeeIndex]));
            }
            const xs = [];
            const ys = [];
            for (let i = apogeeIndex; i < land; i++) {
                if (fitStart <= tb[i] && tb[i] <= numbers.t_land - 0.5) {
                    xs.push(tb[i]);
                    ys.push(agl[i]);
                }
            }
            if (xs.length >= 50) {
                const meanX = sumOf(xs, 0, xs.length) / xs.length;
                const meanY = sumOf(ys, 0, ys.length) / ys.length;
                let sxx = 0;
                let sxy = 0;
                for (let i = 0; i < xs.length; i++) {
                    sxx += (xs[i] - meanX) ** 2;
                    sxy += (xs[i] - meanX) * (ys[i] - meanY);
                }
                if (sxx) {
                    numbers.descent = -sxy / sxx;
                } else {
                    numbers.descent = null;
                }
            }
        }

        // Spin: the fastest turn from the start to apogee
        let spin = 0;
        for (let i = 0; i < rows.length; i++) {
            if (t[i] >= 0 && t[i] <= tb[apogeeIndex]) {
                const s = rows[i][1];
                spin = Math.max(spin, Math.sqrt(s[3] * s[3] + s[4] * s[4] + s[5] * s[5]));
            }
        }
        numbers.spin = spin * GYR_DPS_PER_LSB;

        // The battery range. A loop, not Math.min(...list): spreading a long recording's status
        // records overflows the stack.
        const status = flight.records.filter(record => record[0] === "status");
        if (status.length) {
            let lowest = Infinity;
            let highest = -Infinity;
            for (const record of status) {
                lowest = Math.min(lowest, record[2]);
                highest = Math.max(highest, record[2]);
            }
            numbers.batt = [lowest / 1000, highest / 1000];
        } else {
            numbers.batt = null;
        }
        return numbers;
    }

    // Dropped pages and IMU overruns from before each reset. The end page counts only since the last
    // reset. The overrun count runs from power-up, so only its rise over each stretch counts.
    // counts_before_resets() in decode_log.py does the same.
    function countsBeforeResets(flight) {
        let dropped = 0;
        let overruns = 0;
        let first = null;
        let last = null;
        for (const record of flight.records) {
            if (record[0] === "status") {
                if (first === null) {
                    first = record;
                }
                last = record;
            } else if (record[0] === "event" && record[2] === EV_RESUMED && last !== null) {
                overruns += ((last[4] - first[4]) % 65536 + 65536) % 65536;
                dropped += last[5];
                first = null;
                last = null;
            }
        }
        return [dropped, overruns];
    }

    function plural(count) {
        if (count > 1) {
            return "s";
        }
        return "";
    }

    // The problems with a recording's pages, or an empty list
    function logOk(flight) {
        const good = flight.pages.filter(page => page.crc_ok);
        const seqs = good.map(page => page.seq);       // in flash order
        const types = good.map(page => page.type);
        const end = flight.end || {};
        const problems = [];
        const bad = flight.pages.length - good.length;
        if (bad) {
            problems.push(bad + " page" + plural(bad) + " failed the CRC (data missing)");
        }
        for (let i = 1; i < seqs.length; i++) {
            if (seqs[i] !== seqs[i - 1] + 1) {
                problems.push("sequence gaps");
                break;
            }
        }
        if (!types.includes(PAGE_HEADER)) {
            problems.push("no header page");
        }
        if (!types.includes(PAGE_END)) {
            problems.push("no end page (power lost?)");
        }
        const [droppedBefore, overrunsBefore] = countsBeforeResets(flight);
        const dropped = (end.dropped_pages || 0) + droppedBefore;
        const flashErrors = end.flash_errors || 0;
        const overruns = (end.imu_overruns || 0) + overrunsBefore;
        if (dropped || flashErrors || overruns) {
            problems.push("dropped " + dropped + ", flash errors " + flashErrors + ", overruns " + overruns);
        }
        return problems;
    }

    // What the shadow flight logic and the Kalman filter decided (firmware v6 and later)
    const NOFIRE_WHY = {
        1: "after an unexpected reset",
        2: "below 30 m",
        3: "landed before the fire delay ran out",
    };
    const SAFE_WHY = {
        1: "launch before it was ready",
        2: "barometer gap in flight",
        3: "a sensor failed its check at boot",
        4: "accelerometer gap in flight",
        5: "barometer stuck in flight",
        6: "no apogee call in time (a flight below 30 m)",
        7: "no burnout in time",
    };
    const FL_STATES = ["INIT", "PAD", "BOOST", "COAST", "DESCENT", "LANDED", "SAFE"];

    // A height event's argument in metres. It is int16 decimetres in v6, and uint16 from v7
    // (logfmt.h).
    function decimetresToM(arg, fwVersion) {
        let dm = arg;
        if (fwVersion < 7 && arg >= 32768) {
            dm = arg - 65536;
        }
        return dm / 10;
    }

    // The firmware version, or 7 (the newest) when there is no header
    function firmwareVersion(flight) {
        if ((flight.header || {}).fw_version !== undefined) {
            return flight.header.fw_version;
        }
        return 7;
    }

    // The shadow logic's decisions in one line, or null before v6. shadow_line() in decode_log.py
    // writes the same text.
    function shadowLine(flight) {
        const events = flight.records.filter(record => record[0] === "event").map(record => [record[1], record[2], record[3]]);
        if (!events.some(e => e[1] >= 5)) {
            return null;
        }
        const fwVersion = firmwareVersion(flight);
        let zero = triggerTime(flight);
        if (zero === null) {
            zero = events[0][0];
        }
        function at(t) {
            return fromTrigger((t - zero) / 1e6);
        }
        function metres(arg) {
            return pyFixed(decimetresToM(arg, fwVersion), 1);
        }

        // The first event of each code, as [time, arg]
        const got = {};
        for (const e of events) {
            if (!(e[1] in got)) {
                got[e[1]] = [e[0], e[2]];
            }
        }
        // The last burnout. A chuff logs one before it.
        for (const e of events) {
            if (e[1] === 8) {
                got[8] = [e[0], e[2]];
            }
        }

        const parts = [];
        if (got[5] && got[5][1] === 0 && !got[6]) {
            parts.push("not ready at the start (it needs 2 s still and nose-up first)");
        } else if (got[5] && got[5][1] === 6 && !got[13]) {
            parts.push("had given up before the recording started (the reason wasn't kept)");
        } else if (!got[7] && !got[13]) {
            parts.push("ready, no launch seen");
        }
        if (got[7]) {
            parts.push("launch " + at(got[7][0] - got[7][1] * 1000));
        }
        if (got[8]) {
            parts.push("burnout " + at(got[8][0] - got[8][1] * 1000));
        }
        if (got[9]) {
            parts.push("apogee " + at(got[9][0]) + " at " + metres(got[9][1]) + " m");
        }
        if (got[14]) {
            parts.push("Kalman apogee " + at(got[14][0]) + " at " + metres(got[14][1]) + " m");
        }
        if (got[10]) {
            parts.push("would fire " + at(got[10][0]));
        }
        if (got[11]) {
            parts.push("would not fire: " + (NOFIRE_WHY[got[11][1]] || "?"));
        }
        if (got[12]) {
            parts.push("landed " + at(got[12][0]));
        }
        if (got[13]) {
            parts.push("gave up: " + (SAFE_WHY[got[13][1]] || "?"));
        }
        return parts.join("; ");
    }

    function flightSummary(flight, boardName) {
        const numbers = flightNumbers(flight);
        const problems = logOk(flight);
        const header = flight.header || {};
        const lines = [];
        const resets = flight.records
            .filter(record => record[0] === "event" && record[2] === EV_RESUMED)
            .map(record => [record[1], record[3]]);

        if (isBench(flight)) {
            const lengthS = (flight.records[flight.records.length - 1][1] - flight.records[0][1]) / 1e6;
            lines.push("Bench recording (started from the PC), " + pyFixed(lengthS, 0) + " s");
            if (numbers && numbers.batt) {
                lines.push("Battery     " + pyFixed(numbers.batt[0], 2) + "-" + pyFixed(numbers.batt[1], 2) + " V");
            }
        } else if (numbers) {
            if (numbers.climbing_at_end) {
                let where = "";
                if (numbers.above_start) {
                    where = " above the start point";
                }
                lines.push("Apogee      at least " + pyFixed(numbers.apogee, 1) + " m" + where
                    + " (the recording ended while still climbing, " + fromTrigger(numbers.t_apogee) + ")");
            } else {
                let where = "";
                if (numbers.above_start) {
                    where = " above the start point (barometer start, about 10 m up)";
                }
                lines.push("Apogee      " + pyFixed(numbers.apogee, 1) + " m" + where
                    + " at " + fromTrigger(numbers.t_apogee));
            }

            let accel = pyFixed(numbers.boost_g, 1) + " g during boost";
            if (numbers.eject_g) {
                let over = "";
                let limit = "";
                if (numbers.clipped) {
                    over = ">";
                    limit = ", sensor limit reached";
                }
                accel += ", " + over + pyFixed(numbers.eject_g, 0) + " g at ejection ("
                    + fromTrigger(numbers.t_eject) + ")" + limit;
            }
            lines.push("Max accel   " + accel);

            if (numbers.burn_cut) {
                lines.push("Burn        at least " + pyFixed(numbers.burn, 2) + " s (the recording ended during the burn)");
            } else {
                let how = "above 3 g";
                if (numbers.burn_by_axis) {
                    how = "until thrust ended";
                }
                lines.push("Burn        " + pyFixed(numbers.burn, 2) + " s " + how);
            }

            if (numbers.t_land) {
                if (numbers.descent !== null) {
                    lines.push("Descent     " + pyFixed(numbers.descent, 1) + " m/s, landed " + fromTrigger(numbers.t_land, 0));
                } else {
                    lines.push("Landed      " + fromTrigger(numbers.t_land, 0));
                }
            }
            lines.push("Max spin    " + pyFixed(numbers.spin, 0) + " deg/s on the way up");
            if (numbers.batt) {
                lines.push("Battery     " + pyFixed(numbers.batt[0], 2) + "-" + pyFixed(numbers.batt[1], 2) + " V");
            }
            if (numbers.baro_end !== null) {
                lines.push("Barometer   no usable readings after " + fromTrigger(numbers.baro_end)
                    + ": the heights above come from before that");
            }
        } else {
            lines.push(noNumbersWhy(flight));
        }

        if (resets.length) {
            let zero = triggerTime(flight);
            if (zero === null) {
                zero = resets[0][0];
            }
            // RESUMED's argument is the reset flags >> 16. Bit 13 is a watchdog reset, which takes
            // about 8 s before the board is back.
            const each = resets.map(([t, arg]) => {
                let missing = "under 1 s missing";
                if (arg & 0x2000) {
                    missing = "watchdog, about 8 s missing";
                }
                return "at " + fromTrigger((t - zero) / 1e6) + " (" + missing + ")";
            });
            lines.push("Reset       the board reset " + resets.length + " time" + plural(resets.length)
                + " during the recording and carried on: " + each.join(", "));
        }

        const shadow = shadowLine(flight);
        if (shadow) {
            lines.push("Shadow      " + shadow);
        }
        let log = "OK";
        if (problems.length) {
            log = problems.join("; ");
        }
        lines.push("Log         " + log + " (" + flight.pages.length + " pages)");
        if ((header.build_flags || 0) & BUILD_TEST) {
            lines.push("Build       TEST BUILD (tests/flighttest.c): not flight firmware");
        }
        let id = "";
        if (header.uid) {
            id = " (ID " + header.uid + ")";
        }
        let version = "?";
        if (header.fw_version !== undefined) {
            version = header.fw_version;
        }
        lines.push("Board       " + (boardName || "unnamed") + id + ", firmware v" + version);
        return lines;
    }

    // The whole _summary.txt for one slot's download: one block for each flight number in it
    function slotSummary(bytes, stamp, slot, boardName, decoded) {
        const { flights, problems } = decoded || decode(bytes);
        const blocks = [];
        const numbers = [...flights.keys()].sort((a, b) => a - b);
        const title = "TinyFC recording " + stamp + ", slot " + slot;
        if (!numbers.length) {
            return { text: title + "\n\nNo readable recording in the data.\n", ok: false, lines: [] };
        }
        let ok = numbers.length === 1 && !problems.length;
        let lines = [];
        for (const number of numbers) {
            const flight = flights.get(number);
            const flightLines = flightSummary(flight, boardName);
            if (logOk(flight).length) {
                ok = false;
            }
            lines = lines.concat(flightLines);
            let which = "";
            if (numbers.length > 1) {
                which = ", flight " + number;
            }
            blocks.push(title + which + "\n\n" + flightLines.join("\n") + "\n");
        }
        if (problems.length) {
            blocks.push("\nProblems:\n" + problems.slice(0, 20).join("\n") + "\n");
        }
        const bench = [...flights.values()].some(isBench);
        return { text: blocks.join("\n"), ok, lines, bench, problems };
    }

    // ---------------- files, exactly as decode_log.py's write_csvs() and write_burnout() write them

    // Python's "%.<d>f": the exact value of the double, rounded half to even, with the minus sign
    // kept on -0. toFixed() rounds exact ties up instead. Ties happen (a pressure ending in .0625 Pa
    // at 3 decimals), so this redoes them digit by digit from the exact decimal expansion.
    function pyFixed(x, decimals) {
        if (Object.is(x, -0)) {
            return "-" + (0).toFixed(decimals);
        }
        const scaled = Math.abs(x) * 10 ** decimals;
        if (scaled - Math.floor(scaled) !== 0.5) {
            return x.toFixed(decimals);
        }
        // Every digit of this double
        const exact = Math.abs(x).toFixed(100);
        const dot = exact.indexOf(".");
        const keep = exact.slice(0, dot + 1 + decimals);
        const rest = exact.slice(dot + 1 + decimals);
        // How the rest compares with one half: 1 above, -1 below, 0 equal
        let compare;
        if (rest[0] > "5") {
            compare = 1;
        } else if (rest[0] < "5") {
            compare = -1;
        } else if (/[1-9]/.test(rest.slice(1))) {
            compare = 1;
        } else {
            compare = 0;
        }
        const digits = keep.replace(".", "");
        const lastDigit = Number(digits[digits.length - 1]);
        let n = BigInt(digits);
        if (compare > 0 || (compare === 0 && lastDigit % 2 === 1)) {
            n += 1n;
        }
        let text = n.toString().padStart(decimals + 1, "0");
        if (decimals) {
            text = text.slice(0, text.length - decimals) + "." + text.slice(text.length - decimals);
        }
        if (x < 0) {
            return "-" + text;
        }
        return text;
    }

    // Python's str() of a float: the shortest round trip, like JS, but "4.0", not "4"
    function pyFloat(x) {
        if (Number.isInteger(x)) {
            return x.toFixed(1);
        }
        return String(x);
    }

    const CRLF = "\r\n";    // Python's csv module ends lines this way
    const EVENT_NAMES = { 1: "launch_trigger", 2: "end", 3: "bench_trigger", 4: "resumed",
        5: "fl_state", 6: "fl_pad", 7: "fl_launch", 8: "fl_burnout", 9: "fl_apogee", 10: "fl_fire",
        11: "fl_nofire", 12: "fl_landed", 13: "fl_safe", 14: "kf_apogee" };
    const PAGE_TYPES = { 1: "header", 2: "data", 3: "end" };

    // events.csv's decoded value. event_value() in decode_log.py does the same.
    function eventValue(code, arg, t, fwVersion) {
        if (code === 9 || code === 10 || code === 14) {
            return pyFixed(decimetresToM(arg, fwVersion), 1) + " m";
        }
        if (code === 7 || code === 8) {
            return "at t=" + pyFixed(seconds(t - arg * 1000), 6) + " s";
        }
        if (code === 11) {
            return NOFIRE_WHY[arg] || "?";
        }
        if (code === 13) {
            return SAFE_WHY[arg] || "?";
        }
        if (code === 5) {
            return FL_STATES[arg] || "?";
        }
        return "";
    }

    function csvFiles(flight) {
        const files = {};
        const fwVersion = firmwareVersion(flight);

        let lines = ["t_s,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps,ax,ay,az,gx,gy,gz"];
        for (const [t, s] of imuTimeline(flight)) {
            const accel = s.slice(0, 3).map(v => pyFixed(v * ACC_G_PER_LSB, 5)).join(",");
            const gyro = s.slice(3).map(v => pyFixed(v * GYR_DPS_PER_LSB, 3)).join(",");
            lines.push(pyFixed(t, 6) + "," + accel + "," + gyro + "," + s.join(","));
        }
        files["imu.csv"] = lines.join(CRLF) + CRLF;

        lines = ["t_s,pressure_pa,temp_c,p_raw,t_raw"];
        for (const record of flight.records) {
            if (record[0] === "baro") {
                lines.push(pyFixed(seconds(record[1]), 6) + "," + pyFixed(record[2] / 64, 3) + ","
                    + pyFixed(record[3] / 65536, 4) + "," + record[2] + "," + record[3]);
            }
        }
        files["baro.csv"] = lines.join(CRLF) + CRLF;

        lines = ["t_s,batt_v,vdda_v,imu_overruns,dropped_pages,flags"];
        for (const record of flight.records) {
            if (record[0] === "status") {
                lines.push(pyFixed(seconds(record[1]), 6) + "," + pyFloat(record[2] / 1000) + ","
                    + pyFloat(record[3] / 1000) + "," + record[4] + "," + record[5] + "," + record[6]);
            }
        }
        files["status.csv"] = lines.join(CRLF) + CRLF;

        lines = ["t_s,code,name,arg,value"];
        for (const record of flight.records) {
            if (record[0] === "event") {
                lines.push(pyFixed(seconds(record[1]), 6) + "," + record[2] + "," + (EVENT_NAMES[record[2]] || "?")
                    + "," + record[3] + "," + eventValue(record[2], record[3], record[1], fwVersion));
            }
        }
        files["events.csv"] = lines.join(CRLF) + CRLF;

        lines = ["offset,seq,type,flags,used,crc_ok"];
        for (const page of flight.pages) {
            let crcText = "False";
            if (page.crc_ok) {
                crcText = "True";
            }
            lines.push("0x" + hex6(page.offset) + "," + page.seq + "," + (PAGE_TYPES[page.type] || page.type) + ","
                + page.flags + "," + page.used + "," + crcText);
        }
        files["pages.csv"] = lines.join(CRLF) + CRLF;
        return files;
    }

    // A Burnout (rocket-data-visualizer) flight folder: the IMU in the rocket frame (+z to the
    // nose), in m/s^2 and rad/s
    const G = 9.80665;
    const COSMIC_CARGO = { diameter_mm: 24.8, length_mm: 424, nose_mm: 73, payload_mm: 81, coupler_mm: 10,
        fins: 3, fin_root_mm: 70, fin_tip_mm: 35, fin_span_mm: 45, fin_sweep_mm: 35 };

    // axes: the mounting to use if the recording doesn't carry its own (before v6). A recording that
    // carries one always uses it.
    function burnoutFiles(flight, axes, id, title, notes) {
        axes = recordingAxes(flight, axes);
        // For each rocket axis: [sign, chip axis index]
        const map = axes.map(name => {
            let sign = 1;
            if (name[0] === "-") {
                sign = -1;
            }
            return [sign, "xyz".indexOf(name[name.length - 1])];
        });
        const accelScale = ACC_G_PER_LSB * G;
        const gyroScale = GYR_DPS_PER_LSB * Math.PI / 180;
        const files = {};

        let lines = ["t_s,ax,ay,az,gx,gy,gz"];
        const rows = imuTimeline(flight);
        for (const [t, s] of rows) {
            // (sign * raw || 0): in Python that product is an integer, so a negated 0 stays 0, never -0.
            const accel = map.map(([sign, i]) => pyFixed((sign * s[i] || 0) * accelScale, 4)).join(",");
            const gyro = map.map(([sign, i]) => pyFixed((sign * s[3 + i] || 0) * gyroScale, 5)).join(",");
            lines.push(pyFixed(t, 6) + "," + accel + "," + gyro);
        }
        files["imu.csv"] = lines.join("\n") + "\n";

        lines = ["t_s,pressure_pa,temp_c"];
        for (const record of flight.records) {
            if (record[0] === "baro") {
                lines.push(pyFixed(seconds(record[1]), 6) + "," + pyFixed(record[2] / 64, 3) + ","
                    + pyFixed(record[3] / 65536, 3));
            }
        }
        files["baro.csv"] = lines.join("\n") + "\n";

        lines = ["t_s,event,value,gate_driven"];
        for (const record of flight.records) {
            if (isStartEvent(record)) {
                lines.push(pyFixed(seconds(record[1]), 6) + ",launch,,");
            }
        }
        files["events.csv"] = lines.join("\n") + "\n";

        files["meta.json"] = JSON.stringify({
            id,
            title,
            subtitle: "TinyFC Rev 1 logger: IMU " + pyFixed(rows.rate || 0, 0)
                + " Hz (+/-32 g, +/-4000 dps), barometer 100 Hz",
            rocket: COSMIC_CARGO,
            notes: ["IMU axes mapped to the rocket frame as x,y,z = " + axes.join(",") + " (chip axes).",
                "About 0.5 s of data from before the start is kept."].concat(notes || []),
        }, null, 2);
        return files;
    }

    // Everything Export saves for one slot, as [path, text or bytes]: the .bin, the summary,
    // <stem>_csv/ and <stem>_burnout/. There is one set for each flight number, and more than one
    // only if pages are corrupted.
    function exportFiles(bytes, stem, stamp, slot, boardName, axes, notes) {
        const decoded = decode(bytes);
        const flights = decoded.flights;
        const summary = slotSummary(bytes, stamp, slot, boardName, decoded);
        const files = [];
        files.push([stem + ".bin", bytes], [stem + "_summary.txt", summary.text.replace(/\n/g, "\r\n")]);

        for (const [number, flight] of [...flights.entries()].sort((a, b) => a[0] - b[0])) {
            let flightStem = stem;
            if (flights.size !== 1) {
                flightStem = stem + "_flight" + number;
            }
            for (const [name, text] of Object.entries(csvFiles(flight))) {
                files.push([flightStem + "_csv/" + name, text]);
            }
            const burnoutId = flightStem + "_burnout";
            // A recording that carries its mounting (v6 and later) uses it. Then the board's current
            // mounting, and its note, don't apply.
            const header = flight.header || {};
            let flightNotes;
            if (header.mount === undefined) {
                flightNotes = notes;
            } else if (mountAxes(header.mount)) {
                flightNotes = [];
            } else {
                flightNotes = ["The mounting wasn't set on the board when this was recorded, so the firmware used"
                    + " the sled's (+y,-z,-x), and so does this."];
            }
            const title = "TinyFC " + (boardName || "unnamed board") + ", " + stamp + ", slot " + slot;
            for (const [name, text] of Object.entries(burnoutFiles(flight, axes, burnoutId, title, flightNotes))) {
                files.push([burnoutId + "/" + name, text]);
            }
        }
        return { files, sum: summary };
    }

    const api = { decode, flightSummary, slotSummary, csvFiles, burnoutFiles, exportFiles, pyFixed, mountAxes };
    if (typeof module !== "undefined") {
        module.exports = api;
    } else {
        root.TinyDecode = api;
    }
})(this);
